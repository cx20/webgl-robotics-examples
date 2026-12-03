// Run from the three.js + PhysX Peg-in-Hole sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page. Points, rotations and all
// measured values are in the left-handed frame of the Babylon.js sample (LeftHanded math).
export function runPegInHoleTests() {
    const s = window.sample;
    const results = [];
    const A = ArmModel;
    const D = ArmDynamics;
    const P = s.P;
    const H = P.hole;
    const DEG = s.DEG;
    const TIME_STEP = s.TIME_STEP;
    const V = function (x, y, z) {
        return new LeftHanded.Vector3(x, y, z);
    };
    const home = A.down(P.home[0], P.home[1], P.home[2]);
    // PhysX keeps the peg on the wall, neither in it nor off it: the tip is off the axis by the
    // 0.5 mm of the geometry, to within the precision of its poses (single precision, 0.12 um at
    // 1.2 m from the origin). Havok lets the peg into the wall by 0.027 mm; the Babylon.js test asks
    // for more than 0.5 mm, this one for more than 0.499 mm.
    const least = 0.0005 - 1e-6;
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
            s.world.step();
            if (inspect && inspect(i) === true) {
                return (i + 1) * TIME_STEP;
            }
        }
        return seconds;
    }
    // A fresh scene of a scenario, without the Auto Demo and with nothing drawn of the shapes.
    function resetFor(key) {
        s.scenario = key;
        s.setDemo(false);
        s.resetSimulation();
        s.setPhysicsShapes(false);
    }
    // A program from a fresh scene to its end: that of a scenario, or a list of steps.
    function run(program, inspect) {
        resetFor(typeof program === 'string' ? program : 'straight');
        s.runProgram(typeof program === 'string' ? undefined : program);
        advance(300, function () {
            if (inspect && s.control1) {
                inspect();
            }
            return s.task.done;
        });
        return s.stats.marks;
    }
    function outcome() {
        return s.task.state + (s.task.failure ? ': ' + s.task.failure : '');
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
    function counts() {
        return s.counts();
    }
    // How far along a ray PhysX finds a shape (m), or -1.
    function ray(from, to) {
        return s.ray(from, to);
    }
    // The least and the greatest distance of the side of a body from a vertical axis, by 720 rays
    // toward the axis at one height. A corner is at most 0.25 degrees from a ray, so the greatest
    // distance of a prism of 16 sides on 40 mm is found within 0.035 mm.
    function radii(x, y, z) {
        const centre = V(x, y, z);
        let least = Infinity;
        let greatest = 0;
        for (let i = 0; i < 720; i++) {
            const angle = (i + 0.37) * Math.PI / 360;
            const found = ray(centre.add(V(0.07 * Math.cos(angle), 0, 0.07 * Math.sin(angle))), centre);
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
    // A prism of 0.04 m as a body that stands still, away from the arm, measured by rays.
    function measuredPrism(shape) {
        return s.withShape(shape, function (at) { return radii(at.x, at.y, at.z); });
    }
    function isPrism(measured, sides) {
        return measured.greatest < 0.04 + 1e-5 && measured.greatest > 0.04 - 5e-5 &&
            near(measured.least, 0.04 * Math.cos(Math.PI / sides), 1e-5);
    }

    s.stopLoop();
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

        // The arm of PhysX is the arm of the model, and its motors are switched off.
        {
            resetFor('straight');
            const boxes = A.boxes(home);
            let worst = 0;
            s.arm.bodies.forEach(function (body, index) {
                worst = Math.max(worst, LeftHanded.Vector3.Distance(body.view.position, s.toVector(boxes[index].center)));
            });
            const motors = s.arm.joints.every(function (joint) {
                return joint.record.drive.damping === 0 && joint.record.envelope.maxEffort === 0;
            });
            check(worst < 1e-6 && LeftHanded.Vector3.Distance(s.physicalTip(), s.toVector(P.home)) < 1e-6 && s.arm.bodies.length === 10 &&
                near(TIME_STEP, 1 / 960, 1e-12) && s.mode === 'impedance' && motors && near(s.pegInHole().depth, -P.clear, 1e-6),
            'The arm of PhysX does not start as the model has it.', [worst, s.physicalTip().asArray(), s.arm.bodies.length, motors]);
            results.push({ test: 'Arm in PhysX', bodies: s.arm.bodies.length, stepsPerSecond: 1 / TIME_STEP, worstBodyMeters: worst });
        }

        // The hole and the peg as PhysX has them, by rays: the faces of the hole are 40.5 mm from
        // its axis and its corners 40.7 mm, its mouth is 8 mm wider, and the peg is a prism of 16
        // sides with its corners on 40 mm.
        {
            resetFor('straight');
            const axis = function (depth) {
                return V(H.center[0], H.top - depth, H.center[1]);
            };
            const out = function (angle) {
                return V(0.1 * Math.cos(angle), 0, 0.1 * Math.sin(angle));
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
            const top = ray(V(H.center[0] + 0.1, H.top + 0.05, H.center[1]), V(H.center[0] + 0.1, H.top - 0.05, H.center[1]));
            const peg = s.arm.bodies.find(function (body) { return body.name === 'peg'; }).view.position;
            const side = radii(peg.x, peg.y, peg.z);
            check(worstFace < 1e-5 && worstCorner < 1e-5 && near(mouth, H.apothem + H.chamfer - 0.0001, 1e-5) &&
                near(half, H.apothem + 0.004, 1e-5) && near(bottom, H.depth, 1e-5) && near(top, 0.05, 1e-5),
            'The hole of PhysX is not the hole of the sample.', [worstFace, worstCorner, mouth, half, bottom, top]);
            check(side.greatest < P.peg.radius + 1e-5 && side.greatest > P.peg.radius - 5e-5 &&
                near(side.least, P.peg.radius * Math.cos(Math.PI / 16), 1e-5),
                'The peg of PhysX is not a prism of 16 sides on 40 mm.', side);
            results.push({ test: 'Hole and peg by rays', holeFaceError: worstFace, holeCornerError: worstCorner, mouthRadius: mouth + 0.0001,
                pegRadii: side, clearanceMeters: H.apothem - side.greatest });
        }

        // PhysX cooks a convex hull exactly when its plane tolerance is 0, as the sample cooks the wedges
        // of the hole and the peg: a prism of 16 to 64 sides keeps every side. With the default
        // tolerance of 0.7 mm it keeps prisms of up to 32 sides on 40 mm, and makes one of 64 sides
        // simpler and smaller. The cylinder of physx-common.js, cooked exactly, is a prism of 16 sides.
        {
            resetFor('straight');
            const exact = {};
            const simple = {};
            for (const sides of [16, 18, 20, 32, 64]) {
                exact[sides] = measuredPrism({ type: 'hull', points: prism(sides, 0.04, 0.24), exact: true });
                simple[sides] = measuredPrism({ type: 'hull', points: prism(sides, 0.04, 0.24), exact: false });
            }
            const cylinder = measuredPrism({ type: 'cylinder', radius: 0.04, height: 0.24, segments: 16, exact: true });
            check([16, 18, 20, 32, 64].every(function (sides) { return isPrism(exact[sides], sides); }),
                'PhysX does not keep a hull of 16 to 64 sides as it is when it cooks it exactly.', exact);
            check([16, 18, 20, 32].every(function (sides) { return isPrism(simple[sides], sides); }) &&
                simple[64].greatest < 0.04 + 1e-5 && simple[64].least < 0.04 * Math.cos(Math.PI / 64) - 1e-4,
            'The default cooking of PhysX no longer makes a hull of 64 sides simpler: the plane tolerance may not be needed.', simple);
            check(isPrism(cylinder, 16), 'The cylinder of physx-common.js is no longer a prism of 16 sides.', cylinder);
            results.push({ test: 'Convex hulls of PhysX', greatestRadiusOfSides: { 16: exact[16].greatest, 18: exact[18].greatest,
                20: exact[20].greatest, 32: exact[32].greatest, 64: exact[64].greatest },
            leastRadiusOf64ByDefault: simple[64].least, cylinder: cylinder });
        }

        // The block weighs what presses on it.
        {
            resetFor('straight');
            advance(0.5);
            const empty = s.block.force;
            s.world.before.push(function () {
                s.pushBlock(-30);
            });
            advance(1.5);
            const sunk = H.top - s.blockTop();
            const at = s.block.view.position;
            check(Math.abs(empty) < 0.01 && near(s.block.force, 30, 0.05) && near(sunk, 30 / P.scale.stiffness, 2e-6) &&
                near(at.x, H.center[0], 1e-5) && near(at.z, H.center[1], 1e-5),
            'The block does not weigh a force of 30 N.', [empty, s.block.force, sunk]);
            results.push({ test: 'Block', emptyNewtons: empty, thirtyNewtons: s.block.force, sunkMeters: sunk });
        }

        // Stage 1, straight in: the peg goes 100 mm into the hole and touches nothing.
        {
            const marks = run('straight');
            const stats = s.stats;
            check(outcome() === 'DONE' && marks.in.outcome === 'in' && near(marks.in.depth, P.insertion, 0.0006) &&
                near(marks.in.believedDepth, marks.in.depth, 0.0001) && stats.most < 0.05 && marks.in.aside < 0.0003 &&
                stats.saturated === 0 && stats.fastestDown < 0.15 && near(s.pegInHole().depth, -P.clear, 0.0005),
            'The peg does not go straight in.', [outcome(), marks.in, stats.most, stats.fastestDown]);
            results.push({ test: 'Straight in', depthMeters: marks.in.depth, mostNewtons: stats.most, seconds: s.task.seconds,
                fastestDown: stats.fastestDown });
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
            // The tip goes to the wall: see `least`.
            check(outcome() === 'DONE' && room[0] > least && room[0] < 0.00058 && room[1] > least && room[1] < 0.00058 &&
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
                const peg = s.pegInHole();
                if (s.task.step && s.task.step.op === 'insert' && peg.depth > 0.03 && peg.depth < 0.09) {
                    rub.push(s.block.raw);
                }
            });
            const stats = s.stats;
            const drag = rub.reduce(function (sum, value) { return sum + value; }, 0) / rub.length;
            const sideways = P.stiffness * (0.006 - (marks.in.tip[0] - H.center[0]));
            offPeak = stats.most;
            check(outcome() === 'DONE' && marks.in.outcome === 'in' && marks.in.depth > P.insertion - 0.0006 &&
                marks.in.aside > least && marks.in.aside < 0.00058 && near(marks.over.aside, 0.006, 0.0005) &&
                offPeak > 6 && offPeak < 16 && near(drag, H.friction * sideways, 0.1) && marks.in.lean < 0.1 &&
                stats.saturated === 0 && stats.fastestDown < 0.15,
            'The chamfer and the virtual spring do not take the peg in from 6 mm off.', [outcome(), marks.in, marks.over.aside, offPeak, drag,
                sideways, stats.saturated, stats.fastestDown]);
            results.push({ test: '6 mm off', depthMeters: marks.in.depth, mostNewtons: offPeak, dragNewtons: drag,
                frictionTimesSideways: H.friction * sideways, seconds: s.task.seconds,
                asideMeters: marks.in.aside, fastestDown: stats.fastestDown });
        }

        // How far off the chamfer still takes the peg in.
        {
            const reach = {};
            for (const millimetres of [8, 10]) {
                run(P.off([millimetres / 1000, 0]));
                reach[millimetres] = { outcome: outcome(), depth: s.pegInHole().depth, most: s.stats.most };
            }
            check(reach[8].outcome === 'DONE' && reach[10].outcome === 'FAILED: The peg does not go in' && reach[10].depth < 0.001,
                'The reach of the chamfer is not as documented.', reach);
            results.push({ test: 'Reach of the chamfer', at8mm: reach[8].outcome, at10mm: reach[10].outcome, newtonsAt8mm: reach[8].most });
        }

        // Stage 3, position control: the same 6 mm, and the peg is forced in with several times the force.
        {
            const rub = [];
            const marks = run('position', function () {
                const peg = s.pegInHole();
                if (s.task.step && s.task.step.op === 'insert' && peg.depth > 0.03 && peg.depth < 0.09) {
                    rub.push(s.block.raw);
                }
            });
            const stats = s.stats;
            const drag = rub.reduce(function (sum, value) { return sum + value; }, 0) / rub.length;
            check(outcome() === 'DONE' && s.mode === 'position' && stats.most > 5 * offPeak && stats.most < 200 && drag > 10 * 1.6 &&
                marks.in.lean > 0.2 && marks.in.depth > 0.09,
            'Position control does not force the peg in.', [outcome(), marks.in, stats.most, drag]);
            results.push({ test: 'Position control', mostNewtons: stats.most, dragNewtons: drag, leanDegrees: marks.in.lean,
                depthMeters: marks.in.depth, believedDepthMeters: marks.in.believedDepth, seconds: s.task.seconds });
        }

        // Stage 4, search: the arm feels the block, goes around on a spiral and finds the hole
        // 20 mm away, from every side.
        {
            const marks = run('search');
            const stats = s.stats;
            const touched = marks.touched;
            const seconds = s.task.seconds;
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
                around.push({ outcome: outcome(), seconds: s.task.seconds, depth: s.stats.marks.in ? s.stats.marks.in.depth : 0,
                    down: s.stats.fastestDown });
            }
            check(around.every(function (one) { return one.outcome === 'DONE' && one.depth > P.insertion - 0.0006 && one.down < 0.15; }),
                'The search does not find the hole from every side.', around);
            run(P.search([0.07, 0]));
            check(outcome() === 'FAILED: The peg found no hole' && s.pegInHole().depth < 0.001, 'A search far from the hole does not give up.',
                [outcome(), s.pegInHole()]);
            results.push({ test: 'Search', fastestDown: down, mostNewtons: most, touchedNewtons: touched.force, foundAsideMeters: marks.found.aside,
                seconds: seconds, secondsFromFiveSides: around.map(function (one) { return one.seconds; }) });
        }

        // Stage 5, leaning peg: a stiff wrist jams it where it touches the hole at two points, and a
        // soft wrist lets the hole straighten it.
        {
            let firstTouch = null;
            const marks = run('leaning', function () {
                if (firstTouch === null && s.task.step && s.task.step.op === 'insert' && s.block.raw > 1) {
                    firstTouch = s.pegInHole().depth;
                }
            });
            const stats = s.stats;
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
                leanLeftDegrees: marks.soft.lean, stiffLeanDegrees: marks.stiff.lean, seconds: s.task.seconds, fastestDown: stats.fastestDown });
        }

        // Stage 6 and 20 more tries with errors by chance: every one goes in.
        {
            const marks = run('tries');
            check(outcome() === 'DONE' && [1, 2, 3].every(function (n) {
                return marks['try-' + n].outcome === 'in' && marks['try-' + n].depth > P.insertion - 0.0006;
            }) && s.stats.most < 20, 'The three tries of the demo do not all go in.', [outcome(), marks, s.stats.most]);
            const stage = { seconds: s.task.seconds, most: s.stats.most };
            const more = run(P.tries(7, 20));
            const depths = [];
            const peaks = [];
            for (let n = 1; n <= 20; n++) {
                check(more['try-' + n] && more['try-' + n].outcome === 'in', 'A try with errors by chance did not go in.', [n, outcome(), more['try-' + n]]);
                depths.push(more['try-' + n].depth);
                peaks.push(more['try-' + n].peak);
            }
            const stats = s.stats;
            check(outcome() === 'DONE' && Math.min.apply(null, depths) > P.insertion - 0.0006 && Math.max.apply(null, peaks) < 20 &&
                stats.saturated === 0 && stats.fastestDown < 0.15,
            'The 20 tries do not all go in gently.', [outcome(), depths, peaks, stats.fastestDown]);
            results.push({ test: 'Tries', demoSeconds: stage.seconds, demoMostNewtons: stage.most, tries: 20,
                leastDepthMeters: Math.min.apply(null, depths), mostNewtons: Math.max.apply(null, peaks),
                seconds: s.task.seconds, fastestDown: stats.fastestDown });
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
            s.updateReadouts();
            check(near(s.manual.offset[0], 0.004, 1e-12) && near(s.manual.offset[1], -0.003, 1e-12) && s.manual.lean === 1 &&
                s.gains.stiffness === 1500 && s.wrist === 'soft' && s.gains.turn === P.turn.soft &&
                near(s.gains.damping[1], 2 * Math.sqrt(1500 * P.toolMass[1]), 1e-9) &&
                document.getElementById('off-x-value').textContent === '4 mm' && document.getElementById('lean-value').textContent === '1.0 deg' &&
                document.getElementById('stiffness-value').textContent === '1500 N/m' && !document.getElementById('insert').disabled,
            'The sliders do not set the error, the lean and the spring.', [s.manual, s.gains.stiffness, s.wrist]);
            advance(2.5);
            const before = s.pegInHole();
            const tip = s.physicalTip();
            check(near(tip.x - H.center[0], 0.004, 0.0003) && near(tip.z - H.center[1], -0.003, 0.0003) && near(before.lean, 1, 0.08) &&
                near(before.depth, -P.clear, 0.0005), 'The peg does not follow the sliders.', [tip.asArray(), before]);
            document.getElementById('insert').click();
            s.updateReadouts();
            check(s.task.busy && document.getElementById('insert').disabled && document.getElementById('off-x').disabled &&
                document.getElementById('hud-stage').textContent === 'Your settings', 'The button does not start an insert.');
            advance(60, function () { return s.task.done; });
            s.updateReadouts();
            check(outcome() === 'DONE' && s.stats.marks.in.outcome === 'in' && s.stats.marks.in.depth > P.insertion - 0.0006 &&
                document.getElementById('outcome').textContent === 'in the hole', 'The insert with the sliders does not go in.',
            [outcome(), s.stats.marks.in]);
            s.setDemo(true);
            s.updateReadouts();
            check(document.getElementById('stiffness').disabled && document.getElementById('run').disabled &&
                document.getElementById('insert').disabled, 'The sliders are not locked while the Auto Demo runs.');
            results.push({ test: 'Sliders', depthMeters: s.stats.marks.in.depth, mostNewtons: s.stats.most });
        }

        // What is drawn: the depth and the force as numbers, the bar, and the block cut open.
        {
            const shown = function (id) { return document.getElementById(id).textContent; };
            resetFor('position');
            s.runProgram();
            advance(3.2);
            s.updateReadouts();
            const display = s.display;
            const block = s.block;
            const peg = s.pegInHole();
            const depth = (Math.max(0, peg.depth) * 1000).toFixed(0) + ' mm';
            const section = s.stage.scene.getObjectByName('block-section');
            check(shown('hud-depth') === depth && display.depthSign.written === 'in the hole|' + depth + '|#1d4ed8' && peg.depth > 0.005 &&
                near(display.bar.scale.y, block.force * s.GAUGE.scale, 1e-9) && block.force > 5 &&
                near(display.bar.position.y - display.bar.scale.y / 2, H.top, 1e-9) &&
                shown('hud-force') === block.force.toFixed(1) + ' N' && shown('block-force') === block.force.toFixed(1) + ' N' &&
                LeftHanded.Vector3.Distance(s.toLeftHanded(display.tip.position), s.physicalTip()) < 1e-9 &&
                LeftHanded.Vector3.Distance(s.toLeftHanded(display.target.position), s.toVector(s.target.position)) < 1e-9 &&
                section.parent === block.mesh && shown('mode') === 'position: velocity motors' && shown('hud-stage') === 'Position control',
            'The depth and the force are not drawn as they are.', [shown('hud-depth'), depth, display.depthSign.written, shown('hud-force'),
                block.force, shown('hud-stage')]);
            // The open quarter of the block is toward the camera. The camera and the drawn block are
            // mirrored back to the left-handed frame.
            const camera = s.toLeftHanded(s.stage.camera.position);
            const toCamera = Math.atan2(camera.z - H.center[1], camera.x - H.center[0]);
            const positions = block.mesh.geometry.getAttribute('position').array;
            let closest = Infinity;
            for (let i = 0; i < positions.length; i += 3) {
                if (Math.hypot(positions[i], positions[i + 2]) > 0.01) {
                    const angle = Math.atan2(-positions[i + 2], positions[i]) - toCamera;
                    closest = Math.min(closest, Math.abs(Math.atan2(Math.sin(angle), Math.cos(angle))));
                }
            }
            check(near(closest, Math.PI / 4, 0.06), 'The block is not cut open toward the camera.', [closest, toCamera]);
            s.setDemo(true);
            s.updateReadouts();
            check(shown('hud-stage') === 'Stage 3 of 6: Position control' && shown('hud-say') === s.scenarioSettings().say &&
                shown('demo-stage') === s.scenarioSettings().label, 'The stage is not named over the picture.', [shown('hud-stage'), shown('hud-say')]);
            results.push({ test: 'Display', depthSign: display.depthSign.written, barMeters: display.bar.scale.y,
                openQuarterFromCamera: closest });
        }

        // Pause and single steps.
        {
            resetFor('off');
            s.runProgram();
            advance(0.8);
            s.setPaused(true);
            const ticks = s.physicsTicks;
            const seconds = s.task.seconds;
            s.stepOnce();
            s.stepOnce();
            check(s.paused && !s.world.enabled && s.physicsTicks === ticks + 2 && near(s.task.seconds - seconds, 2 * TIME_STEP, 1e-12),
                'A step is not one tick of the physics and of the controller.', [s.physicsTicks - ticks, s.task.seconds - seconds]);
            s.setPaused(false);
            results.push({ test: 'Pause and step', ticks: s.physicsTicks - ticks });
        }

        // The run does not depend on the frame rate of the display.
        {
            const list = [];
            for (const fps of [30, 60, 144]) {
                resetFor('off');
                s.runProgram();
                // Frames of the display up to 3.75 s, when the peg is on the chamfer, and single
                // steps up to the same tick: a frame of 1/60 s is 16 steps, give or take one.
                while (s.physicsTicks < 3600 - 40) {
                    s.advanceFrame(1000 / fps);
                }
                while (s.physicsTicks < 3600) {
                    s.world.step();
                }
                list.push([s.physicsTicks, s.task.index, s.block.force, s.stats.most].concat(s.measuredAngles(), s.physicalTip().asArray()));
            }
            const frameError = Math.max.apply(null, list.map(function (values) {
                return Math.max.apply(null, values.map(function (value, index) {
                    return Math.abs(value - list[0][index]);
                }));
            }));
            check(frameError < 1e-9 && s.task.busy && list[0][0] === 3600 && list[0][3] > 5, 'The run depends on the render frame rate.', list);
            results.push({ test: '30 / 60 / 144 FPS', maxDifference: frameError, ticks: list[0][0], newtonsByThen: list[0][3] });
        }

        // One loop of the Auto Demo: its six stages, one after the other.
        {
            s.scenario = 'straight';
            s.setDemo(true);
            s.resetSimulation();
            s.setPhysicsShapes(false);
            const outcomes = [];
            let seconds = 0;
            for (let stage = 0; stage < s.SCENARIOS.length; stage++) {
                check(s.scenario === s.SCENARIOS[stage].key && s.autoDemo && s.task.state === 'IDLE',
                    'The Auto Demo is not at the stage that it should be at.', [stage, s.scenario, s.task.state]);
                seconds += advance(120, function () { return s.resetPending; });
                outcomes.push(outcome());
                // The page starts the next stage between two frames.
                s.nextStage();
                s.setPhysicsShapes(false);
            }
            check(outcomes.every(function (one) { return one === 'DONE'; }) && outcomes.length === 6 &&
                s.scenario === 'straight' && s.runs.done === 6 && s.runs.failed === 0 && s.physicsTicks === 0,
            'The loop of the Auto Demo did not run as it should.', [outcomes, s.scenario, s.runs, seconds]);
            results.push({ test: 'Auto Demo loop', outcomes: outcomes, loopSeconds: seconds });
        }

        // Show Physics Shapes draws every body, and Reset leaves nothing behind.
        {
            resetFor('straight');
            s.setPhysicsShapes(true);
            const bodies = s.world.bodies.length;
            check(s.viewer.entries.size === bodies && bodies === 13, 'Not every body has a physics shape to draw.',
                [s.viewer.entries.size, bodies]);
            s.setPhysicsShapes(false);
            check(s.viewer.entries.size === 0, 'The physics shapes were not hidden.');
            // The shapes are not drawn at first. Once they are switched on, the next stage of the
            // Auto Demo draws them too.
            s.setDemo(true);
            s.resetSimulation();
            check(!s.shapesVisible && !document.getElementById('shapes').checked && s.viewer.entries.size === 0,
                'The physics shapes are drawn at first.');
            document.getElementById('shapes').click();
            s.resetPending = true;
            s.nextStage();
            check(s.scenario === 'off' && s.shapesVisible && document.getElementById('shapes').checked && s.viewer.entries.size === bodies,
                'The next stage of the Auto Demo does not keep the physics shapes.', [s.scenario, s.shapesVisible, s.viewer.entries.size]);
            const state = {};
            for (let i = 0; i < 12; i++) {
                s.scenario = s.SCENARIOS[i % s.SCENARIOS.length].key;
                s.resetSimulation();
                s.setPhysicsShapes(i % 2 === 0);
                s.runProgram();
                advance(1);
                s.updateReadouts();
                s.setPhysicsShapes(false);
                s.resetSimulation();
                s.setPhysicsShapes(false);
                // A fresh scene always has the same objects.
                const now = JSON.stringify(counts());
                check(!state.counts || state.counts === now, 'Reset leaked objects.', [i, s.scenario, state.counts, now]);
                state.counts = now;
            }
            s.scenario = 'search';
            s.resetSimulation();
            s.setStiffness(2000, 0.5, 'soft');
            s.manual.offset[0] = 0.005;
            s.manual.lean = 2;
            s.setDemo(false);
            document.getElementById('reset').click();
            check(s.autoDemo && !s.paused && s.physicsTicks === 0 && !s.shapesVisible && s.task.state === 'IDLE' && s.mode === 'impedance' &&
                s.gains.stiffness === 1000 && s.ratio === 1 && s.wrist === 'stiff' && s.manual.offset[0] === 0 && s.manual.lean === 0 &&
                s.runs.done === 0 && s.runs.failed === 0 && document.getElementById('demo').checked && s.world.enabled &&
                !document.getElementById('shapes').checked && s.viewer.entries.size === 0 &&
                document.getElementById('scenario').value === 'search' &&
                document.getElementById('stiffness').value === '1000' && document.getElementById('off-x').value === '0' &&
                document.getElementById('lean').value === '0' && !document.getElementById('soft').checked,
            'Reset did not restore the initial state.');
            results.push({ test: 'Physics shapes and reset', bodies: bodies, counts: JSON.parse(state.counts) });
        }
        console.table(results);
        return results;
    } finally {
        s.scenario = 'straight';
        s.setDemo(true);
        s.resetSimulation();
        s.startLoop();
    }
}
