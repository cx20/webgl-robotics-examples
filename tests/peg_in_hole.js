// Run from the Peg-in-Hole sample's browser console; no test framework or build is required.
export function runPegInHoleTests() {
    const results = [];
    const A = ArmModel;
    const D = ArmDynamics;
    const H = P.hole;
    const home = A.down(P.home[0], P.home[1], P.home[2]);
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function near(a, b, tolerance) {
        return Math.abs(a - b) <= tolerance;
    }
    function advance(seconds, inspect) {
        for (let i = 0; i < Math.round(seconds / TIME_STEP); i++) {
            scene._advancePhysicsEngineStep(TIME_STEP * 1000);
            if (inspect && inspect(i) === true) {
                return (i + 1) * TIME_STEP;
            }
        }
        return seconds;
    }
    // A fresh scene of a scenario, without the Auto Demo and with nothing drawn of the shapes.
    function resetFor(key) {
        scenario = key;
        setDemo(false);
        resetSimulation();
        setPhysicsShapes(false);
    }
    // A program from a fresh scene to its end: that of a scenario, or a list of steps.
    function run(program, inspect) {
        resetFor(typeof program === 'string' ? program : 'straight');
        runProgram(typeof program === 'string' ? undefined : program);
        advance(300, function () {
            // The first call of a fresh scene takes no step.
            if (inspect && control1) {
                inspect();
            }
            return task.done;
        });
        return stats.marks;
    }
    function outcome() {
        return task.state + (task.failure ? ': ' + task.failure : '');
    }
    function random(seedValue) {
        let seed = seedValue;
        return function () {
            seed = (seed * 1103515245 + 12345) % 2147483648;
            return seed / 2147483648;
        };
    }
    function randomAngles(next) {
        return A.joints.map(function (joint) { return joint.min + (joint.max - joint.min) * next(); });
    }
    function dot(a, b) {
        return a.reduce(function (sum, value, i) { return sum + value * b[i]; }, 0);
    }
    function counts() {
        return [scene.meshes.length, scene.materials.length, scene.transformNodes.length,
            scene.getPhysicsEngine().getBodies().length].concat(havok.HP_GetStatistics()[1]);
    }
    // How far along a ray Havok finds a body (m), or -1.
    function ray(from, to) {
        const result = new BABYLON.PhysicsRaycastResult();
        scene.getPhysicsEngine().raycastToRef(from, to, result);
        return result.hasHit ? result.hitDistance : -1;
    }
    // The least and the greatest distance of the side of a body from a vertical axis, by 720 rays
    // toward the axis at one height. A corner is at most 0.25 degrees from a ray, so the greatest
    // distance of a prism of 16 sides on 40 mm is found within 0.035 mm.
    function radii(x, y, z) {
        const centre = new BABYLON.Vector3(x, y, z);
        let least = Infinity;
        let greatest = 0;
        for (let i = 0; i < 720; i++) {
            const angle = (i + 0.37) * Math.PI / 360;
            const found = ray(centre.add(new BABYLON.Vector3(0.07 * Math.cos(angle), 0, 0.07 * Math.sin(angle))), centre);
            check(found >= 0, 'A ray toward a body found nothing.', [x, y, z, i]);
            least = Math.min(least, 0.07 - found);
            greatest = Math.max(greatest, 0.07 - found);
        }
        return { least: least, greatest: greatest };
    }
    // The corners of a prism of `sides` sides along Y, `radius` from its axis.
    function prism(sides, radius, length) {
        const points = [];
        for (let i = 0; i < sides; i++) {
            const angle = 2 * Math.PI * i / sides;
            points.push(radius * Math.cos(angle), -length / 2, radius * Math.sin(angle), radius * Math.cos(angle), length / 2, radius * Math.sin(angle));
        }
        return points;
    }
    // A body that stands still, away from the arm, with one shape; `use` is called with where it is.
    function withShape(shape, use) {
        const mesh = new BABYLON.Mesh('test-shape', scene);
        mesh.position.set(3, 3, 3);
        mesh.rotationQuaternion = BABYLON.Quaternion.Identity();
        const body = new BABYLON.PhysicsBody(mesh, BABYLON.PhysicsMotionType.STATIC, false, scene);
        body.shape = shape;
        const result = use(mesh.position);
        body.dispose();
        shape.dispose();
        mesh.dispose();
        return result;
    }

    engine.stopRenderLoop();
    try {
        // The model: the torques against gravity are the slope of the potential energy, the Jacobian
        // is the slope of the tool point, and the mass matrix is symmetric.
        {
            const next = random(5);
            let worstGravity = 0;
            let worstJacobian = 0;
            let worstSymmetry = 0;
            const h = 0.001;
            for (let n = 0; n < 50; n++) {
                const q = randomAngles(next);
                const g = D.gravity(q);
                const J = D.jacobian(q);
                const M = D.massMatrix(q);
                for (let i = 0; i < 6; i++) {
                    const a = q.slice();
                    const b = q.slice();
                    a[i] += h;
                    b[i] -= h;
                    worstGravity = Math.max(worstGravity, Math.abs(g[i] - (D.potential(a) - D.potential(b)) / (2 * h * DEG)));
                    const ta = A.forward(a).tool;
                    const tb = A.forward(b).tool;
                    for (let k = 0; k < 3; k++) {
                        worstJacobian = Math.max(worstJacobian, Math.abs(J[k][i] - (ta[k] - tb[k]) / (2 * h * DEG)));
                    }
                    for (let j = 0; j < 6; j++) {
                        worstSymmetry = Math.max(worstSymmetry, Math.abs(M[i][j] - M[j][i]));
                    }
                }
            }
            const gravity = D.gravity(home);
            const tool = A.forward(home).tool;
            check(worstGravity < 1e-6 && worstJacobian < 1e-6 && worstSymmetry < 1e-9,
                'The dynamics of the arm model are not consistent.', [worstGravity, worstJacobian, worstSymmetry]);
            // The tool point is the tip of the peg, 50 mm over the hole at home.
            check(near(tool[0], H.center[0], 1e-9) && near(tool[1], H.top + P.clear, 1e-9) && near(tool[2], H.center[1], 1e-9) &&
                near(A.lengths[5], 0.38 + A.chuck.length + A.peg.length, 1e-12) &&
                near(P.toolMass[0], 5.47, 0.02) && near(P.toolMass[1], 3.33, 0.02) && near(P.toolMass[2], 3.32, 0.02) &&
                near(gravity[1], -41.79, 0.05) && near(gravity[2], -44.19, 0.05) && Math.abs(gravity[0]) < 1e-9,
            'The tool point, the masses of the tool or the torques against gravity at home are not as documented.',
            [tool, P.toolMass, gravity]);
            results.push({ test: 'Arm dynamics', gravityError: worstGravity, jacobianError: worstJacobian,
                toolMass: P.toolMass, gravityAtHome: gravity });
        }

        // The programs: the spiral, the errors of a seed, and the numbers of the hole.
        {
            const pitch = 0.008;
            let worstPitch = 0;
            let worstSpeed = 0;
            for (let length = 0.02; length < 0.6; length += 0.01) {
                const a = P.spiral(length, pitch);
                const b = P.spiral(length + 1e-5, pitch);
                // A turn further the spiral is a pitch further out, and its path is as long as it is asked for.
                const turn = P.spiral(Math.pow(Math.sqrt(4 * Math.PI * length / pitch) + 2 * Math.PI, 2) * pitch / (4 * Math.PI), pitch);
                worstPitch = Math.max(worstPitch, Math.abs(turn[2] - a[2] - pitch));
                worstSpeed = Math.max(worstSpeed, Math.abs(Math.hypot(b[0] - a[0], b[1] - a[1]) / 1e-5 - 1));
            }
            const errors = P.errors(7, 200, 0.006, 1);
            const again = P.errors(7, 200, 0.006, 1);
            const other = P.errors(8, 200, 0.006, 1);
            const far = Math.max.apply(null, errors.map(function (error) { return Math.hypot(error.offset[0], error.offset[1]); }));
            const lean = Math.max.apply(null, errors.map(function (error) { return Math.abs(error.tilt); }));
            check(worstPitch < 1e-9 && worstSpeed < 0.05 && P.spiral(0, pitch)[2] === 0 &&
                JSON.stringify(errors) === JSON.stringify(again) && JSON.stringify(errors) !== JSON.stringify(other) &&
                far <= 0.006 && far > 0.0055 && lean <= 1 && lean > 0.95,
            'The spiral or the errors of a seed are wrong.', [worstPitch, worstSpeed, far, lean]);
            check(near(H.apothem - P.peg.radius, 0.0005, 1e-12) && H.chamfer === 0.008 && H.wedges === 32 && P.insertion === 0.10 &&
                H.depth > P.insertion + 0.01 && Math.max(P.speed.approach, P.speed.insert, P.speed.search) <= 0.03,
            'The hole or the speeds are not as documented.', [H, P.speed]);
            results.push({ test: 'Programs', spiralPitchError: worstPitch, greatestOffsetMeters: far, greatestLeanDegrees: lean });
        }

        // The arm of Havok is the arm of the model, and its motors are switched off.
        {
            resetFor('straight');
            const boxes = A.boxes(home);
            let worst = 0;
            arm.bodies.forEach(function (body, index) {
                worst = Math.max(worst, BABYLON.Vector3.Distance(body.mesh.position, toVector(boxes[index].center)));
            });
            check(worst < 1e-6 && BABYLON.Vector3.Distance(physicalTip(), toVector(P.home)) < 1e-6 && arm.bodies.length === 10 &&
                near(TIME_STEP, 1 / 960, 1e-12) && mode === 'impedance' && near(pegInHole().depth, -P.clear, 1e-6),
            'The arm of Havok does not start as the model has it.', [worst, physicalTip().asArray(), arm.bodies.length]);
            results.push({ test: 'Arm in Havok', bodies: arm.bodies.length, stepsPerSecond: 1 / TIME_STEP });
        }

        // The hole and the peg as Havok has them, by rays: the faces of the hole are 40.5 mm from
        // its axis and its corners 40.7 mm, its mouth is 8 mm wider, and the peg is a prism of 16
        // sides with its corners on 40 mm.
        {
            resetFor('straight');
            const axis = function (depth) {
                return new BABYLON.Vector3(H.center[0], H.top - depth, H.center[1]);
            };
            const out = function (angle) {
                return new BABYLON.Vector3(0.1 * Math.cos(angle), 0, 0.1 * Math.sin(angle));
            };
            const step = 2 * Math.PI / H.wedges;
            let worstFace = 0;
            let worstCorner = 0;
            for (let k = 0; k < H.wedges; k++) {
                for (const depth of [0.012, 0.06, 0.11]) {
                    worstFace = Math.max(worstFace, Math.abs(ray(axis(depth), axis(depth).add(out(k * step))) - H.apothem));
                    worstCorner = Math.max(worstCorner, Math.abs(ray(axis(depth), axis(depth).add(out((k + 0.49) * step))) -
                        H.apothem / Math.cos(0.49 * step)));
                }
            }
            const mouth = ray(axis(0.0001), axis(0.0001).add(out(0)));
            const half = ray(axis(0.004), axis(0.004).add(out(0)));
            const bottom = ray(axis(0), axis(0.2));
            const top = ray(new BABYLON.Vector3(H.center[0] + 0.1, H.top + 0.05, H.center[1]), new BABYLON.Vector3(H.center[0] + 0.1, H.top - 0.05, H.center[1]));
            const side = radii(arm.peg.position.x, arm.peg.position.y, arm.peg.position.z);
            check(worstFace < 1e-5 && worstCorner < 1e-5 && near(mouth, H.apothem + H.chamfer - 0.0001, 1e-5) &&
                near(half, H.apothem + 0.004, 1e-5) && near(bottom, H.depth, 1e-5) && near(top, 0.05, 1e-5),
            'The hole of Havok is not the hole of the sample.', [worstFace, worstCorner, mouth, half, bottom, top]);
            check(side.greatest < P.peg.radius + 1e-5 && side.greatest > P.peg.radius - 5e-5 &&
                near(side.least, P.peg.radius * Math.cos(Math.PI / 16), 1e-5),
                'The peg of Havok is not a prism of 16 sides on 40 mm.', side);
            results.push({ test: 'Hole and peg by rays', holeFaceError: worstFace, holeCornerError: worstCorner, mouthRadius: mouth + 0.0001,
                pegRadii: side, clearanceMeters: H.apothem - side.greatest });
        }

        // Havok keeps a convex hull of up to 18 sides as it is. One of more sides it makes simpler
        // and larger, and its cylinder is a prism of 16 sides. This is why the peg has 16 sides.
        {
            resetFor('straight');
            const measured = {};
            for (const sides of [16, 18, 20, 32, 64]) {
                measured[sides] = withShape(hullShape(prism(sides, 0.04, 0.24), scene), function (at) {
                    return radii(at.x, at.y, at.z);
                });
            }
            const cylinder = withShape(new BABYLON.PhysicsShapeCylinder(new BABYLON.Vector3(0, -0.12, 0), new BABYLON.Vector3(0, 0.12, 0), 0.04, scene),
                function (at) { return radii(at.x, at.y, at.z); });
            check(measured[16].greatest < 0.04 + 1e-5 && measured[16].greatest > 0.04 - 5e-5 &&
                near(measured[16].least, 0.04 * Math.cos(Math.PI / 16), 1e-5) &&
                measured[18].greatest < 0.04 + 1e-5 && measured[18].greatest > 0.04 - 5e-5 &&
                near(measured[18].least, 0.04 * Math.cos(Math.PI / 18), 1e-5),
            'Havok does not keep a hull of 16 or 18 sides as it is.', measured);
            check(measured[20].greatest > 0.0405 && measured[32].greatest > 0.0403 && measured[64].greatest > 0.0402,
                'Havok no longer makes a hull of 20 sides or more larger: the peg of this sample could have more sides.', measured);
            check(near(cylinder.least / cylinder.greatest, Math.cos(Math.PI / 16), 1.5e-3) && near(cylinder.greatest, 0.0401, 1e-4),
                'The cylinder of Havok is no longer a prism of 16 sides.', cylinder);
            results.push({ test: 'Convex hulls of Havok', greatestRadiusOfSides: { 16: measured[16].greatest, 18: measured[18].greatest,
                20: measured[20].greatest, 32: measured[32].greatest, 64: measured[64].greatest }, cylinder: cylinder });
        }

        // The block weighs what presses on it.
        {
            resetFor('straight');
            advance(0.5);
            const empty = block.force;
            scene.onBeforePhysicsObservable.add(function () {
                block.body.applyForce(new BABYLON.Vector3(0, -30, 0), block.body.getObjectCenterWorld());
            });
            advance(1.5);
            const sunk = H.top - block.mesh.position.y;
            check(Math.abs(empty) < 0.01 && near(block.force, 30, 0.05) && near(sunk, 30 / P.scale.stiffness, 2e-6) &&
                near(block.mesh.position.x, H.center[0], 1e-5) && near(block.mesh.position.z, H.center[1], 1e-5),
            'The block does not weigh a force of 30 N.', [empty, block.force, sunk]);
            results.push({ test: 'Block', emptyNewtons: empty, thirtyNewtons: block.force, sunkMeters: sunk });
        }

        // Stage 1, straight in: the peg goes 100 mm into the hole and touches nothing.
        {
            const marks = run('straight');
            check(outcome() === 'DONE' && marks.in.outcome === 'in' && near(marks.in.depth, P.insertion, 0.0006) &&
                near(marks.in.believedDepth, marks.in.depth, 0.0001) && stats.most < 0.05 && marks.in.aside < 0.0003 &&
                stats.saturated === 0 && stats.fastestDown < 0.15 && near(pegInHole().depth, -P.clear, 0.0005),
            'The peg does not go straight in.', [outcome(), marks.in, stats.most, stats.fastestDown]);
            results.push({ test: 'Straight in', depthMeters: marks.in.depth, mostNewtons: stats.most, seconds: task.seconds, fastestDown: stats.fastestDown });
        }

        // The room of the peg in the hole: the tip goes 0.5 mm to every side, and no further.
        {
            const steps = [{ op: 'gain', stiffness: P.stiffness, ratio: 1, turn: 'stiff', label: 'spring' },
                { op: 'insert', depth: P.insertion, speed: P.speed.insert, most: P.giveUpAt, seconds: 12, label: 'insert' }];
            [['right', 0.005, 0], ['left', -0.005, 0], ['front', 0, 0.005], ['back', 0, -0.005]].forEach(function (side) {
                steps.push({ op: 'move', to: P.at(side[1], -P.insertion, side[2]), seconds: 1, label: side[0] },
                    { op: 'wait', seconds: 1, label: side[0] }, { op: 'mark', name: side[0] });
            });
            const marks = run(steps);
            const room = [(marks.right.tip[0] - marks.left.tip[0]) / 2, (marks.front.tip[2] - marks.back.tip[2]) / 2];
            check(outcome() === 'DONE' && room[0] > 0.0005 && room[0] < 0.00058 && room[1] > 0.0005 && room[1] < 0.00058 &&
                marks.right.lean < 0.1 && marks.right.speed < 0.0005,
            'The peg does not have 0.5 mm of room in the hole.', [room, marks.right, marks.left]);
            results.push({ test: 'Room in the hole', roomMeters: room });
        }

        // Stage 2, 6 mm off: the chamfer leads the peg in, the tip gives way sideways, and the peg
        // rubs on the wall with the friction of the force that holds it there.
        let offPeak;
        {
            const rub = [];
            const marks = run('off', function () {
                const peg = pegInHole();
                if (task.step && task.step.op === 'insert' && peg.depth > 0.03 && peg.depth < 0.09) {
                    rub.push(block.raw);
                }
            });
            const drag = rub.reduce(function (sum, value) { return sum + value; }, 0) / rub.length;
            const sideways = P.stiffness * (0.006 - (marks.in.tip[0] - H.center[0]));
            offPeak = stats.most;
            check(outcome() === 'DONE' && marks.in.outcome === 'in' && marks.in.depth > P.insertion - 0.0006 &&
                marks.in.aside > 0.0005 && marks.in.aside < 0.00058 && near(marks.over.aside, 0.006, 0.0005) &&
                offPeak > 6 && offPeak < 16 && near(drag, H.friction * sideways, 0.1) && marks.in.lean < 0.1 &&
                stats.saturated === 0 && stats.fastestDown < 0.15,
            'The chamfer and the virtual spring do not take the peg in from 6 mm off.', [outcome(), marks.in, marks.over.aside, offPeak, drag, sideways, stats.saturated, stats.fastestDown]);
            results.push({ test: '6 mm off', depthMeters: marks.in.depth, mostNewtons: offPeak, dragNewtons: drag,
                frictionTimesSideways: H.friction * sideways, seconds: task.seconds,
                asideMeters: marks.in.aside, fastestDown: stats.fastestDown });
        }

        // How far off the chamfer still takes the peg in.
        {
            const reach = {};
            for (const millimetres of [8, 10]) {
                run(P.off([millimetres / 1000, 0]));
                reach[millimetres] = { outcome: outcome(), depth: pegInHole().depth, most: stats.most };
            }
            check(reach[8].outcome === 'DONE' && reach[10].outcome === 'FAILED: The peg does not go in' && reach[10].depth < 0.001,
                'The reach of the chamfer is not as documented.', reach);
            results.push({ test: 'Reach of the chamfer', at8mm: reach[8].outcome, at10mm: reach[10].outcome, newtonsAt8mm: reach[8].most });
        }

        // Stage 3, position control: the same 6 mm, and the peg is forced in with several times the force.
        {
            const rub = [];
            const marks = run('position', function () {
                const peg = pegInHole();
                if (task.step && task.step.op === 'insert' && peg.depth > 0.03 && peg.depth < 0.09) {
                    rub.push(block.raw);
                }
            });
            const drag = rub.reduce(function (sum, value) { return sum + value; }, 0) / rub.length;
            check(outcome() === 'DONE' && mode === 'position' && stats.most > 5 * offPeak && stats.most < 200 && drag > 10 * 1.6 &&
                marks.in.lean > 0.2 && marks.in.depth > 0.09,
            'Position control does not force the peg in.', [outcome(), marks.in, stats.most, drag]);
            results.push({ test: 'Position control', mostNewtons: stats.most, dragNewtons: drag, leanDegrees: marks.in.lean,
                depthMeters: marks.in.depth, believedDepthMeters: marks.in.believedDepth, seconds: task.seconds });
        }

        // Stage 4, search: the arm feels the block, goes around on a spiral and finds the hole
        // 20 mm away, from every side.
        {
            const marks = run('search');
            const touched = marks.touched;
            const seconds = task.seconds;
            const down = stats.fastestDown;
            const most = stats.most;
            check(outcome() === 'DONE' && near(touched.push, 10, 0.2) && near(touched.force, 10, 2) && Math.abs(touched.depth) < 0.0002 &&
                near(touched.believedDepth, touched.sunk, 0.0002) && near(touched.aside, 0.020, 0.0005) &&
                marks.found.depth > H.chamfer && marks.found.aside < 0.0006 && marks.in.outcome === 'in' &&
                marks.in.depth > P.insertion - 0.0006 && stats.most < 15 && stats.saturated === 0 && stats.fastestDown < 0.15,
            'The search does not find the hole.', [outcome(), touched, marks.found, marks.in, stats.most, stats.fastestDown]);
            const around = [];
            for (let k = 0; k < 5; k++) {
                const angle = 2 * Math.PI * (k + 0.3) / 5;
                run(P.search([0.02 * Math.cos(angle), 0.02 * Math.sin(angle)]));
                around.push({ outcome: outcome(), seconds: task.seconds, depth: stats.marks.in ? stats.marks.in.depth : 0, down: stats.fastestDown });
            }
            check(around.every(function (one) { return one.outcome === 'DONE' && one.depth > P.insertion - 0.0006 && one.down < 0.15; }),
                'The search does not find the hole from every side.', around);
            run(P.search([0.07, 0]));
            check(outcome() === 'FAILED: The peg found no hole' && pegInHole().depth < 0.001, 'A search far from the hole does not give up.',
                [outcome(), pegInHole()]);
            results.push({ test: 'Search', fastestDown: down, mostNewtons: most, touchedNewtons: touched.force, foundAsideMeters: marks.found.aside, seconds: seconds,
                secondsFromFiveSides: around.map(function (one) { return one.seconds; }) });
        }

        // Stage 5, leaning peg: a stiff wrist jams it where it touches the hole at two points, and a
        // soft wrist lets the hole straighten it.
        {
            let firstTouch = null;
            const marks = run('leaning', function () {
                if (firstTouch === null && task.step && task.step.op === 'insert' && block.raw > 1) {
                    firstTouch = pegInHole().depth;
                }
            });
            // Two points touch when the peg is 2 * room / lean below the chamfer.
            const theory = H.chamfer + 2 * 0.00053 / (2 * DEG);
            check(outcome() === 'DONE' && marks.stiff.outcome === 'jammed' && marks.stiff.depth > 0.04 && marks.stiff.depth < 0.07 &&
                marks.stiff.push > P.giveUpAt && near(marks.stiff.force, marks.stiff.push, 1) && near(firstTouch, theory, 0.004) &&
                near(marks['stiff-over'].lean, 2, 0.05) && marks['let-go'].force < 2 && Math.abs(marks['let-go'].push) < 1 &&
                marks.soft.outcome === 'in' && marks.soft.depth > P.insertion - 0.0006 && marks.soft.lean < 1 &&
                marks.soft.peak < 15 && stats.saturated === 0 && stats.fastestDown < 0.15,
            'A stiff wrist does not jam a leaning peg, or a soft wrist does not take it in.',
            [outcome(), marks.stiff, marks['let-go'], marks.soft, firstTouch, theory]);
            results.push({ test: 'Leaning peg', jammedAtMeters: marks.stiff.depth, jammedNewtons: marks.stiff.force,
                firstTouchMeters: firstTouch, twoPointTheory: theory, softDepthMeters: marks.soft.depth, softMostNewtons: marks.soft.peak,
                leanLeftDegrees: marks.soft.lean, stiffLeanDegrees: marks.stiff.lean, seconds: task.seconds, fastestDown: stats.fastestDown });
        }

        // Stage 6 and 20 more tries with errors by chance: every one goes in.
        {
            const marks = run('tries');
            check(outcome() === 'DONE' && [1, 2, 3].every(function (n) {
                return marks['try-' + n].outcome === 'in' && marks['try-' + n].depth > P.insertion - 0.0006;
            }) && stats.most < 20, 'The three tries of the demo do not all go in.', [outcome(), marks, stats.most]);
            const stage = { seconds: task.seconds, most: stats.most };
            const more = run(P.tries(7, 20));
            const depths = [];
            const peaks = [];
            for (let n = 1; n <= 20; n++) {
                check(more['try-' + n] && more['try-' + n].outcome === 'in', 'A try with errors by chance did not go in.', [n, outcome(), more['try-' + n]]);
                depths.push(more['try-' + n].depth);
                peaks.push(more['try-' + n].peak);
            }
            check(outcome() === 'DONE' && Math.min.apply(null, depths) > P.insertion - 0.0006 && Math.max.apply(null, peaks) < 20 &&
                stats.saturated === 0 && stats.fastestDown < 0.15,
            'The 20 tries do not all go in gently.', [outcome(), depths, peaks, stats.fastestDown]);
            results.push({ test: 'Tries', demoSeconds: stage.seconds, demoMostNewtons: stage.most, tries: 20,
                leastDepthMeters: Math.min.apply(null, depths), mostNewtons: Math.max.apply(null, peaks),
                seconds: task.seconds, fastestDown: stats.fastestDown });
        }

        // The sliders: with the Auto Demo off they set the error of the arm, the lean of the peg
        // and the spring, and the button inserts with them.
        {
            resetFor('straight');
            const set = function (id, value) {
                const input = document.getElementById(id);
                input.value = String(value);
                input.dispatchEvent(new Event('input'));
            };
            set('off-x', 4);
            set('off-z', -3);
            set('lean', 1);
            set('stiffness', 1500);
            document.getElementById('soft').click();
            updateReadouts();
            check(near(manual.offset[0], 0.004, 1e-12) && near(manual.offset[1], -0.003, 1e-12) && manual.lean === 1 &&
                gains.stiffness === 1500 && wrist === 'soft' && gains.turn === P.turn.soft &&
                near(gains.damping[1], 2 * Math.sqrt(1500 * P.toolMass[1]), 1e-9) &&
                document.getElementById('off-x-value').textContent === '4 mm' && document.getElementById('lean-value').textContent === '1.0 deg' &&
                document.getElementById('stiffness-value').textContent === '1500 N/m' && !document.getElementById('insert').disabled,
            'The sliders do not set the error, the lean and the spring.', [manual, gains.stiffness, wrist]);
            advance(2.5);
            const before = pegInHole();
            const tip = physicalTip();
            check(near(tip.x - H.center[0], 0.004, 0.0003) && near(tip.z - H.center[1], -0.003, 0.0003) && near(before.lean, 1, 0.08) &&
                near(before.depth, -P.clear, 0.0005), 'The peg does not follow the sliders.', [tip.asArray(), before]);
            document.getElementById('insert').click();
            updateReadouts();
            check(task.busy && document.getElementById('insert').disabled && document.getElementById('off-x').disabled &&
                document.getElementById('hud-stage').textContent === 'Your settings', 'The button does not start an insert.');
            advance(60, function () { return task.done; });
            updateReadouts();
            check(outcome() === 'DONE' && stats.marks.in.outcome === 'in' && stats.marks.in.depth > P.insertion - 0.0006 &&
                document.getElementById('outcome').textContent === 'in the hole', 'The insert with the sliders does not go in.',
            [outcome(), stats.marks.in]);
            setDemo(true);
            updateReadouts();
            check(document.getElementById('stiffness').disabled && document.getElementById('run').disabled &&
                document.getElementById('insert').disabled, 'The sliders are not locked while the Auto Demo runs.');
            results.push({ test: 'Sliders', depthMeters: stats.marks.in.depth, mostNewtons: stats.most });
        }

        // What is drawn: the depth and the force as numbers, the bar, and the block cut open.
        {
            const shown = function (id) { return document.getElementById(id).textContent; };
            resetFor('position');
            runProgram();
            advance(3.2);
            updateReadouts();
            const peg = pegInHole();
            const depth = (Math.max(0, peg.depth) * 1000).toFixed(0) + ' mm';
            const section = scene.getMeshByName('block-section');
            check(shown('hud-depth') === depth && display.depthSign.written === 'in the hole|' + depth + '|#1d4ed8' && peg.depth > 0.005 &&
                near(display.bar.scaling.y, block.force * GAUGE.scale, 1e-9) && block.force > 5 &&
                near(display.bar.position.y - display.bar.scaling.y / 2, H.top, 1e-9) &&
                shown('hud-force') === block.force.toFixed(1) + ' N' && shown('block-force') === block.force.toFixed(1) + ' N' &&
                BABYLON.Vector3.Distance(display.tip.position, physicalTip()) < 1e-9 &&
                BABYLON.Vector3.Distance(display.target.position, toVector(target.position)) < 1e-9 &&
                section.parent === block.mesh && shown('mode') === 'position: velocity motors' && shown('hud-stage') === 'Position control',
            'The depth and the force are not drawn as they are.', [shown('hud-depth'), depth, display.depthSign.written, shown('hud-force'),
                block.force, shown('hud-stage')]);
            // The open quarter of the block is toward the camera.
            const camera = scene.activeCamera;
            const toCamera = Math.atan2(camera.position.z - H.center[1], camera.position.x - H.center[0]);
            const positions = block.mesh.getVerticesData(BABYLON.VertexBuffer.PositionKind);
            let closest = Infinity;
            for (let i = 0; i < positions.length; i += 3) {
                if (Math.hypot(positions[i], positions[i + 2]) > 0.01) {
                    const angle = Math.atan2(positions[i + 2], positions[i]) - toCamera;
                    closest = Math.min(closest, Math.abs(Math.atan2(Math.sin(angle), Math.cos(angle))));
                }
            }
            check(near(closest, Math.PI / 4, 0.06), 'The block is not cut open toward the camera.', [closest, toCamera]);
            setDemo(true);
            updateReadouts();
            check(shown('hud-stage') === 'Stage 3 of 6: Position control' && shown('hud-say') === scenarioSettings().say &&
                shown('demo-stage') === scenarioSettings().label, 'The stage is not named over the picture.', [shown('hud-stage'), shown('hud-say')]);
            results.push({ test: 'Display', depthSign: display.depthSign.written, barMeters: display.bar.scaling.y,
                openQuarterFromCamera: closest });
        }

        // Pause and single steps.
        {
            resetFor('off');
            runProgram();
            advance(0.8);
            setPaused(true);
            const ticks = physicsTicks;
            const seconds = task.seconds;
            stepOnce();
            stepOnce();
            check(paused && !scene.physicsEnabled && physicsTicks === ticks + 2 && near(task.seconds - seconds, 2 * TIME_STEP, 1e-12),
                'A step is not one tick of the physics and of the controller.', [physicsTicks - ticks, task.seconds - seconds]);
            setPaused(false);
            results.push({ test: 'Pause and step', ticks: physicsTicks - ticks });
        }

        // The run does not depend on the frame rate of the display.
        {
            const list = [];
            for (const fps of [30, 60, 144]) {
                resetFor('off');
                runProgram();
                // Frames of the display up to 3.75 s, when the peg is on the chamfer, and single
                // steps up to the same tick: a frame of 1/60 s is 16 steps, give or take one.
                while (physicsTicks < 3600 - 40) {
                    scene._advancePhysicsEngineStep(1000 / fps);
                }
                while (physicsTicks < 3600) {
                    scene._advancePhysicsEngineStep(TIME_STEP * 1000);
                }
                list.push([physicsTicks, task.index, block.force, stats.most].concat(measuredAngles(), physicalTip().asArray()));
            }
            const frameError = Math.max.apply(null, list.map(function (values) {
                return Math.max.apply(null, values.map(function (value, index) {
                    return Math.abs(value - list[0][index]);
                }));
            }));
            check(frameError < 1e-9 && task.busy && list[0][0] === 3600 && list[0][3] > 5, 'The run depends on the render frame rate.', list);
            results.push({ test: '30 / 60 / 144 FPS', maxDifference: frameError, ticks: list[0][0], newtonsByThen: list[0][3] });
        }

        // One loop of the Auto Demo: its six stages, one after the other.
        {
            scenario = 'straight';
            setDemo(true);
            resetSimulation();
            setPhysicsShapes(false);
            const outcomes = [];
            let seconds = 0;
            for (let stage = 0; stage < SCENARIOS.length; stage++) {
                check(scenario === SCENARIOS[stage].key && autoDemo && task.state === 'IDLE',
                    'The Auto Demo is not at the stage that it should be at.', [stage, scenario, task.state]);
                seconds += advance(120, function () { return resetPending; });
                outcomes.push(outcome());
                // The page starts the next stage between two frames.
                nextStage();
                setPhysicsShapes(false);
            }
            check(outcomes.every(function (one) { return one === 'DONE'; }) && outcomes.length === 6 &&
                scenario === 'straight' && runs.done === 6 && runs.failed === 0 && physicsTicks === 0,
            'The loop of the Auto Demo did not run as it should.', [outcomes, scenario, runs, seconds]);
            results.push({ test: 'Auto Demo loop', outcomes: outcomes, loopSeconds: seconds });
        }

        // Show Physics Shapes draws every body, and Reset leaves nothing behind.
        {
            resetFor('straight');
            setPhysicsShapes(true);
            const bodies = scene.getPhysicsEngine().getBodies().length;
            check(physicsViewer._numBodies === bodies && bodies === 13, 'Not every body has a physics shape to draw.',
                [physicsViewer._numBodies, bodies]);
            setPhysicsShapes(false);
            check(physicsViewer._numBodies === 0, 'The physics shapes were not hidden.');
            // The shapes are not drawn at first. Once they are switched on, the next stage of the
            // Auto Demo draws them too.
            setDemo(true);
            resetSimulation();
            check(!shapesVisible && !document.getElementById('shapes').checked && physicsViewer._numBodies === 0,
                'The physics shapes are drawn at first.');
            document.getElementById('shapes').click();
            resetPending = true;
            nextStage();
            check(scenario === 'off' && shapesVisible && document.getElementById('shapes').checked && physicsViewer._numBodies === bodies,
                'The next stage of the Auto Demo does not keep the physics shapes.', [scenario, shapesVisible, physicsViewer._numBodies]);
            const state = {};
            for (let i = 0; i < 12; i++) {
                scenario = SCENARIOS[i % SCENARIOS.length].key;
                resetSimulation();
                setPhysicsShapes(i % 2 === 0);
                runProgram();
                advance(1);
                updateReadouts();
                setPhysicsShapes(false);
                resetSimulation();
                setPhysicsShapes(false);
                // A fresh scene always has the same objects.
                const now = JSON.stringify(counts());
                check(!state.counts || state.counts === now, 'Reset leaked objects.', [i, scenario, state.counts, now]);
                state.counts = now;
            }
            scenario = 'search';
            resetSimulation();
            setStiffness(2000, 0.5, 'soft');
            manual.offset[0] = 0.005;
            manual.lean = 2;
            setDemo(false);
            document.getElementById('reset').click();
            check(autoDemo && !paused && physicsTicks === 0 && !shapesVisible && task.state === 'IDLE' && mode === 'impedance' &&
                gains.stiffness === 1000 && ratio === 1 && wrist === 'stiff' && manual.offset[0] === 0 && manual.lean === 0 &&
                runs.done === 0 && runs.failed === 0 && document.getElementById('demo').checked &&
                !document.getElementById('shapes').checked && physicsViewer._numBodies === 0 &&
                document.getElementById('scenario').value === 'search' &&
                document.getElementById('stiffness').value === '1000' && document.getElementById('off-x').value === '0' &&
                document.getElementById('lean').value === '0' && !document.getElementById('soft').checked,
            'Reset did not restore the initial state.');
            results.push({ test: 'Physics shapes and reset', bodies: bodies });
        }
        console.table(results);
        return results;
    } finally {
        scenario = 'straight';
        setDemo(true);
        resetSimulation();
        engine.runRenderLoop(function () { scene.render(); });
    }
}
