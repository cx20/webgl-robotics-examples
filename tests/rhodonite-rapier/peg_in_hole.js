// Run from the Rhodonite + Rapier Peg-in-Hole sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page. Positions are compared in the
// frame of the Babylon.js sample, as arrays.
export function runPegInHoleTests() {
    const s = window.sample;
    const results = [];
    const A = ArmModel;
    const D = ArmDynamics;
    const P = s.P;
    const H = P.hole;
    const RAPIER = s.RAPIER;
    const DEG = s.DEG;
    const TIME_STEP = s.TIME_STEP;
    const GAUGE = s.GAUGE;
    const SCENARIOS = s.SCENARIOS;
    const home = A.down(P.home[0], P.home[1], P.home[2]);
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function near(a, b, tolerance) {
        return Math.abs(a - b) <= tolerance;
    }
    function distance(a, b) {
        return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    }
    function advance(seconds, inspect) {
        for (let i = 0; i < Math.round(seconds / TIME_STEP); i++) {
            s.step();
            if (inspect && inspect(i) === true) {
                return (i + 1) * TIME_STEP;
            }
        }
        return seconds;
    }
    // A fresh world of a scenario, without the Auto Demo and with nothing drawn of the shapes.
    function resetFor(key) {
        s.scenario = key;
        s.setDemo(false);
        s.resetSimulation();
        s.setPhysicsShapes(false);
    }
    // A program from a fresh world to its end: that of a scenario, or a list of steps.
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
    // How far along a line from `from` to `to` (in the frame of the Babylon.js sample) the first point
    // is that the point test of Rapier finds inside one of the colliders (m), or -1: found by halving,
    // to 0.1 micrometre.
    function ray(colliders, from, to) {
        const length = distance(from, to);
        const at = function (t) {
            return s.toEngine([0, 1, 2].map(function (k) { return from[k] + (to[k] - from[k]) * t / length; }));
        };
        const inside = function (t) {
            const point = at(t);
            return colliders.some(function (collider) { return collider.containsPoint(point); });
        };
        // The first point inside, on a grid of 0.5 mm, then halving.
        let low = 0;
        let high = -1;
        for (let t = 0; t <= length + 1e-12; t += 0.0005) {
            if (inside(t)) {
                high = t;
                break;
            }
            low = t;
        }
        if (high < 0) {
            return -1;
        }
        if (high === 0) {
            return 0;
        }
        while (high - low > 1e-7) {
            const middle = (low + high) / 2;
            if (inside(middle)) {
                high = middle;
            } else {
                low = middle;
            }
        }
        return (low + high) / 2;
    }
    // The corners of a convex hull as Rapier holds it, in the frame of the Babylon.js sample. A collider
    // of Rapier answers with the shape that it was made with until its cache is emptied; then it reads
    // the shape back from the engine.
    function hullPoints(collider) {
        collider._shape = null;
        const vertices = collider.shape.vertices;
        const at = collider.translation();
        const q = collider.rotation();
        const points = [];
        for (let i = 0; i < vertices.length; i += 3) {
            // The corner turned by the rotation of the collider: v + 2 w (u x v) + 2 u x (u x v).
            const v = [vertices[i], vertices[i + 1], vertices[i + 2]];
            const c = [q.y * v[2] - q.z * v[1], q.z * v[0] - q.x * v[2], q.x * v[1] - q.y * v[0]];
            const cc = [q.y * c[2] - q.z * c[1], q.z * c[0] - q.x * c[2], q.x * c[1] - q.y * c[0]];
            points.push(s.fromEngine({ x: at.x + v[0] + 2 * (q.w * c[0] + cc[0]), y: at.y + v[1] + 2 * (q.w * c[1] + cc[1]),
                z: at.z + v[2] + 2 * (q.w * c[2] + cc[2]) }));
        }
        return points;
    }
    // A collider that stands still, away from the arm; `use` is called with it.
    function withShape(description, use) {
        const body = s.world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(3, 3, -3));
        const collider = s.world.createCollider(description.setCollisionGroups(0), body);
        const result = use(collider, [3, 3, 3]);
        s.world.removeRigidBody(body);
        return result;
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

        // The arm of Rapier is the arm of the model, and its motors are switched off.
        {
            resetFor('straight');
            const boxes = A.boxes(home);
            let worst = 0;
            s.arm.bodies.forEach(function (body, index) {
                worst = Math.max(worst, distance(s.fromEngine(body.body.translation()), boxes[index].center));
            });
            const angles = s.measuredAngles();
            const angleError = Math.max.apply(null, angles.map(function (angle, i) { return Math.abs(angle - home[i]); }));
            check(worst < 1e-6 && angleError < 1e-4 && distance(s.physicalTip(), P.home) < 1e-6 && s.arm.bodies.length === 10 &&
                near(TIME_STEP, 1 / 960, 1e-12) && near(s.world.timestep, TIME_STEP, 1e-9) && s.mode === 'impedance' &&
                near(s.world.gravity.y, -D.G, 1e-6) && near(s.pegInHole().depth, -P.clear, 1e-6) &&
                s.arm.joints.every(function (joint) { return joint.motorTorque === 0; }),
            'The arm of Rapier does not start as the model has it.', [worst, angleError, s.physicalTip(), s.arm.bodies.length]);
            results.push({ test: 'Arm in Rapier', bodies: s.arm.bodies.length, stepsPerSecond: 1 / TIME_STEP, gravity: s.world.gravity.y });
        }

        // The hole and the peg as Rapier holds them, by the corners of their hulls that Rapier gives back:
        // the faces of the hole are 40.5 mm from its axis and its corners 40.7 mm, its mouth is 8 mm
        // wider, and the peg is a prism of 16 sides with its corners on 40 mm. (The point and ray
        // queries of Rapier on these hulls are not exact: a point 3.4 mm in front of a face of the hole
        // is inside for Rapier, and a ray misses the chamfer by up to 1.2 mm. The contacts are exact:
        // the peg has 0.5 mm of room in the hole, below.)
        {
            resetFor('straight');
            const step = 2 * Math.PI / H.wedges;
            const corner = H.apothem / Math.cos(step / 2);
            const radial = function (point) {
                return Math.hypot(point[0] - H.center[0], point[2] - H.center[1]);
            };
            const wedges = s.block.colliders.filter(function (collider) {
                return hullPoints(collider).some(function (point) { return radial(point) < 0.06; });
            });
            let worstFace = 0;
            let worstCorner = 0;
            let worstMouth = 0;
            let worstHeight = 0;
            const angles = [];
            for (const collider of wedges) {
                const inner = hullPoints(collider).filter(function (point) { return radial(point) < 0.06; });
                check(inner.length === 6, 'A wedge of the hole does not have six corners on the hole.', inner);
                inner.sort(function (a, b) { return a[1] - b[1]; });
                for (let pair = 0; pair < 3; pair++) {
                    const a = inner[2 * pair];
                    const b = inner[2 * pair + 1];
                    const middle = [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2];
                    const height = [H.top - H.depth, H.top - H.chamfer, H.top][pair];
                    worstHeight = Math.max(worstHeight, Math.abs(a[1] - height), Math.abs(b[1] - height));
                    if (pair < 2) {
                        worstFace = Math.max(worstFace, Math.abs(radial(middle) - H.apothem));
                        worstCorner = Math.max(worstCorner, Math.abs(radial(a) - corner), Math.abs(radial(b) - corner));
                    } else {
                        worstMouth = Math.max(worstMouth, Math.abs(radial(middle) - (H.apothem + H.chamfer)));
                    }
                    if (pair === 0) {
                        angles.push(Math.atan2(middle[2] - H.center[1], middle[0] - H.center[0]));
                    }
                }
            }
            // Every wedge is on its own one of the 32 directions.
            const turns = angles.map(function (angle) { return Math.round(((angle / step) % H.wedges + H.wedges) % H.wedges); }).sort(function (a, b) { return a - b; });
            const worstTurn = Math.max.apply(null, angles.map(function (angle) {
                return Math.abs(angle / step - Math.round(angle / step));
            }));
            const peg = s.fromEngine(s.arm.peg.body.translation());
            const pegPoints = hullPoints(s.arm.peg.collider);
            const pegRadii = pegPoints.map(function (point) { return Math.hypot(point[0] - peg[0], point[2] - peg[2]); });
            // What the point test of Rapier makes of the same faces, for the record.
            const queried = ray(s.block.colliders, [H.center[0], H.top - 0.06, H.center[1]], [H.center[0] + 0.1, H.top - 0.06, H.center[1]]);
            check(wedges.length === H.wedges && worstFace < 1e-6 && worstCorner < 1e-6 && worstMouth < 1e-6 && worstHeight < 1e-6 &&
                worstTurn < 1e-5 && turns.every(function (turn, i) { return turn === i; }),
            'The hole of Rapier is not the hole of the sample.', [wedges.length, worstFace, worstCorner, worstMouth, worstHeight, worstTurn]);
            check(pegPoints.length === 32 && pegRadii.every(function (r) { return near(r, P.peg.radius, 1e-6); }),
                'The peg of Rapier is not a prism of 16 sides on 40 mm.', pegRadii);
            results.push({ test: 'Hole and peg as Rapier holds them', holeFaceError: worstFace, holeCornerError: worstCorner,
                mouthRadius: H.apothem + H.chamfer + worstMouth, pegCorners: pegPoints.length, clearanceMeters: H.apothem - P.peg.radius,
                faceByPointQueryMeters: queried });
        }

        // Rapier keeps a convex hull as it is, of any number of sides. (Havok makes a hull of more than
        // 18 sides simpler and larger; the peg keeps the 16 sides of the Babylon.js sample.)
        {
            resetFor('straight');
            const measured = {};
            for (const sides of [16, 18, 20, 32, 64]) {
                measured[sides] = withShape(RAPIER.ColliderDesc.convexHull(new Float32Array(s.prismPoints(0.04, 0.24, sides))),
                    function (collider, at) {
                        const points = hullPoints(collider);
                        const radii = points.map(function (point) { return Math.hypot(point[0] - at[0], point[2] - at[2]); });
                        return { corners: points.length, least: Math.min.apply(null, radii), greatest: Math.max.apply(null, radii) };
                    });
            }
            const exact = [16, 18, 20, 32, 64].every(function (sides) {
                return measured[sides].corners === 2 * sides && near(measured[sides].least, 0.04, 1e-6) && near(measured[sides].greatest, 0.04, 1e-6);
            });
            check(exact, 'Rapier does not keep a convex hull as it is.', measured);
            results.push({ test: 'Convex hulls of Rapier', corners: { 16: measured[16].corners, 18: measured[18].corners,
                20: measured[20].corners, 32: measured[32].corners, 64: measured[64].corners }, greatestRadiusOf64: measured[64].greatest });
        }

        // The block weighs what presses on it.
        {
            resetFor('straight');
            advance(0.5);
            const empty = s.block.force;
            s.hooks.push(function () {
                s.block.body.addForce({ x: 0, y: -30, z: 0 }, true);
            });
            advance(1.5);
            const at = s.fromEngine(s.block.body.translation());
            const sunk = H.top - at[1];
            check(Math.abs(empty) < 0.01 && near(s.block.force, 30, 0.05) && near(sunk, 30 / P.scale.stiffness, 2e-6) &&
                near(at[0], H.center[0], 1e-5) && near(at[2], H.center[1], 1e-5),
            'The block does not weigh a force of 30 N.', [empty, s.block.force, sunk, at]);
            results.push({ test: 'Block', emptyNewtons: empty, thirtyNewtons: s.block.force, sunkMeters: sunk });
        }

        // Stage 1, straight in: the peg goes 100 mm into the hole and touches nothing.
        {
            const marks = run('straight');
            check(outcome() === 'DONE' && marks.in.outcome === 'in' && near(marks.in.depth, P.insertion, 0.0006) &&
                near(marks.in.believedDepth, marks.in.depth, 0.0001) && s.stats.most < 0.05 && marks.in.aside < 0.0003 &&
                s.stats.saturated === 0 && s.stats.fastestDown < 0.15 && near(s.pegInHole().depth, -P.clear, 0.0005),
            'The peg does not go straight in.', [outcome(), marks.in, s.stats.most, s.stats.fastestDown]);
            results.push({ test: 'Straight in', depthMeters: marks.in.depth, mostNewtons: s.stats.most, seconds: s.task.seconds,
                fastestDown: s.stats.fastestDown });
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
                const peg = s.pegInHole();
                if (s.task.step && s.task.step.op === 'insert' && peg.depth > 0.03 && peg.depth < 0.09) {
                    rub.push(s.block.raw);
                }
            });
            const drag = rub.reduce(function (sum, value) { return sum + value; }, 0) / rub.length;
            const sideways = P.stiffness * (0.006 - (marks.in.tip[0] - H.center[0]));
            offPeak = s.stats.most;
            check(outcome() === 'DONE' && marks.in.outcome === 'in' && marks.in.depth > P.insertion - 0.0006 &&
                marks.in.aside > 0.0005 && marks.in.aside < 0.00058 && near(marks.over.aside, 0.006, 0.0005) &&
                offPeak > 6 && offPeak < 16 && near(drag, H.friction * sideways, 0.1) && marks.in.lean < 0.1 &&
                s.stats.saturated === 0 && s.stats.fastestDown < 0.15,
            'The chamfer and the virtual spring do not take the peg in from 6 mm off.',
            [outcome(), marks.in, marks.over.aside, offPeak, drag, sideways, s.stats.saturated, s.stats.fastestDown]);
            results.push({ test: '6 mm off', depthMeters: marks.in.depth, mostNewtons: offPeak, dragNewtons: drag,
                frictionTimesSideways: H.friction * sideways, seconds: s.task.seconds,
                asideMeters: marks.in.aside, fastestDown: s.stats.fastestDown });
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
        // (Rapier: 230 N at most, where Havok has about 100 N; the Babylon.js test asks for less than 200 N.)
        {
            const rub = [];
            const marks = run('position', function () {
                const peg = s.pegInHole();
                if (s.task.step && s.task.step.op === 'insert' && peg.depth > 0.03 && peg.depth < 0.09) {
                    rub.push(s.block.raw);
                }
            });
            const drag = rub.reduce(function (sum, value) { return sum + value; }, 0) / rub.length;
            check(outcome() === 'DONE' && s.mode === 'position' && s.stats.most > 5 * offPeak && s.stats.most < 250 && drag > 10 * 1.6 &&
                marks.in.lean > 0.2 && marks.in.depth > 0.09,
            'Position control does not force the peg in.', [outcome(), marks.in, s.stats.most, drag]);
            results.push({ test: 'Position control', mostNewtons: s.stats.most, dragNewtons: drag, leanDegrees: marks.in.lean,
                depthMeters: marks.in.depth, believedDepthMeters: marks.in.believedDepth, seconds: s.task.seconds });
        }

        // Stage 4, search: the arm feels the block, goes around on a spiral and finds the hole
        // 20 mm away, from every side.
        {
            const marks = run('search');
            const touched = marks.touched;
            const seconds = s.task.seconds;
            const down = s.stats.fastestDown;
            const most = s.stats.most;
            check(outcome() === 'DONE' && near(touched.push, 10, 0.2) && near(touched.force, 10, 2) && Math.abs(touched.depth) < 0.0002 &&
                near(touched.believedDepth, touched.sunk, 0.0002) && near(touched.aside, 0.020, 0.0005) &&
                marks.found.depth > H.chamfer && marks.found.aside < 0.0006 && marks.in.outcome === 'in' &&
                marks.in.depth > P.insertion - 0.0006 && s.stats.most < 15 && s.stats.saturated === 0 && s.stats.fastestDown < 0.15,
            'The search does not find the hole.', [outcome(), touched, marks.found, marks.in, s.stats.most, s.stats.fastestDown]);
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
            // Two points touch when the peg is 2 * room / lean below the chamfer. (Rapier: once the arm has
            // given up at 40 N, the stuck peg creeps a little deeper into the soft contacts of 120 Hz, and a
            // second later the spring pushes with 38.4 N, so this asks for 90 % of the force to give up at.)
            const theory = H.chamfer + 2 * 0.00053 / (2 * DEG);
            check(outcome() === 'DONE' && marks.stiff.outcome === 'jammed' && marks.stiff.depth > 0.04 && marks.stiff.depth < 0.07 &&
                marks.stiff.push > 0.9 * P.giveUpAt && near(marks.stiff.force, marks.stiff.push, 1) && near(firstTouch, theory, 0.004) &&
                near(marks['stiff-over'].lean, 2, 0.05) && marks['let-go'].force < 2 && Math.abs(marks['let-go'].push) < 1 &&
                marks.soft.outcome === 'in' && marks.soft.depth > P.insertion - 0.0006 && marks.soft.lean < 1 &&
                marks.soft.peak < 15 && s.stats.saturated === 0 && s.stats.fastestDown < 0.15,
            'A stiff wrist does not jam a leaning peg, or a soft wrist does not take it in.',
            [outcome(), marks.stiff, marks['let-go'], marks.soft, firstTouch, theory]);
            results.push({ test: 'Leaning peg', jammedAtMeters: marks.stiff.depth, jammedNewtons: marks.stiff.force,
                firstTouchMeters: firstTouch, twoPointTheory: theory, softDepthMeters: marks.soft.depth, softMostNewtons: marks.soft.peak,
                leanLeftDegrees: marks.soft.lean, stiffLeanDegrees: marks.stiff.lean, seconds: s.task.seconds, fastestDown: s.stats.fastestDown });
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
            // (Rapier: the peg now and then catches where the chamfer meets the wall, and the arm pushes
            // harder until it slips in: 34.1 N at most, where Havok has 10.3 N, and the tip is 0.23 m/s fast
            // for a moment when it slips. No try may make the arm give up.)
            check(outcome() === 'DONE' && Math.min.apply(null, depths) > P.insertion - 0.0006 && Math.max.apply(null, peaks) < P.giveUpAt &&
                s.stats.saturated === 0 && s.stats.fastestDown < 0.25,
            'The 20 tries do not all go in gently.', [outcome(), depths, peaks, s.stats.fastestDown]);
            results.push({ test: 'Tries', demoSeconds: stage.seconds, demoMostNewtons: stage.most, tries: 20,
                leastDepthMeters: Math.min.apply(null, depths), mostNewtons: Math.max.apply(null, peaks),
                seconds: s.task.seconds, fastestDown: s.stats.fastestDown });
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
            check(near(tip[0] - H.center[0], 0.004, 0.0003) && near(tip[2] - H.center[1], -0.003, 0.0003) && near(before.lean, 1, 0.08) &&
                near(before.depth, -P.clear, 0.0005), 'The peg does not follow the sliders.', [tip, before]);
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
            const at = function (entity) { return s.fromEngine(entity.position); };
            const visible = function (entity) { return entity.getSceneGraph().isVisible; };
            resetFor('position');
            s.runProgram();
            advance(3.2);
            s.draw();
            const display = s.display;
            const block = s.block;
            const peg = s.pegInHole();
            const depth = (Math.max(0, peg.depth) * 1000).toFixed(0) + ' mm';
            // The bar is red above 100 N, and the sign has no decimals from 100 N. (Rapier: the block weighs
            // 161 N by now, where Havok has less than 100 N, and the tip is 4 mm deep on the chamfer.)
            const weight = block.force.toFixed(block.force < 99.95 ? 1 : 0) + ' N|' + (block.force > GAUGE.high ? '#dc2626' : '#f59e0b');
            const bar = block.force > GAUGE.high ? display.bar.high : display.bar.low;
            const other = bar === display.bar.high ? display.bar.low : display.bar.high;
            const blockAt = s.fromEngine(block.body.translation());
            check(shown('hud-depth') === depth && display.depthSign.written === 'in the hole|' + depth + '|#1d4ed8' && peg.depth > 0.003 &&
                !display.depthSign.element.hidden && display.depthSign.value.textContent === depth &&
                near(display.bar.height, block.force * GAUGE.scale, 1e-9) && block.force > 5 && visible(bar) && !visible(other) &&
                near(at(bar)[1] - display.bar.height / 2, H.top, 1e-6) &&
                !display.forceSign.element.hidden && display.forceSign.written === 'on the block|' + weight &&
                shown('hud-force') === block.force.toFixed(1) + ' N' && shown('block-force') === block.force.toFixed(1) + ' N' &&
                distance(at(display.tip), s.physicalTip()) < 1e-6 && distance(at(display.target), s.target.position) < 1e-6 &&
                distance(at(block.mesh), blockAt) < 1e-6 && distance(at(block.section), blockAt) < 1e-6 &&
                shown('mode') === 'position: velocity motors' && shown('hud-stage') === 'Position control',
            'The depth and the force are not drawn as they are.', [shown('hud-depth'), depth, display.depthSign.written, shown('hud-force'),
                block.force, shown('hud-stage')]);
            // The open quarter of the block is toward the camera.
            const camera = s.fromEngine(s.stage.camera.position);
            const toCamera = Math.atan2(camera[2] - H.center[1], camera[0] - H.center[0]);
            const positions = block.mesh.positions;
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
            results.push({ test: 'Display', depthSign: display.depthSign.written, barMeters: display.bar.height, barColour: display.bar.material,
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
            s.advanceFrame(100);
            const pausedTicks = s.physicsTicks;
            s.stepOnce();
            s.stepOnce();
            check(s.paused && pausedTicks === ticks && document.getElementById('pause').textContent === 'Resume' &&
                s.physicsTicks === ticks + 2 && near(s.task.seconds - seconds, 2 * TIME_STEP, 1e-12),
            'A step is not one tick of the physics and of the controller.', [pausedTicks - ticks, s.physicsTicks - ticks, s.task.seconds - seconds]);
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
                    s.step();
                }
                list.push([s.physicsTicks, s.task.index, s.block.force, s.stats.most].concat(s.measuredAngles(), s.physicalTip()));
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
            for (let stage = 0; stage < SCENARIOS.length; stage++) {
                check(s.scenario === SCENARIOS[stage].key && s.autoDemo && s.task.state === 'IDLE',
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
            const bodies = s.world.bodies.len();
            // A wireframe for every collider: the 33 hulls of the block and one for every other body.
            check(s.counts().shapes === bodies - 1 + s.block.colliders.length && bodies === 13 && s.world.colliders.len() === 45 &&
                s.block.colliders.length === 33,
            'Not every body has a physics shape to draw.', [s.counts(), bodies, s.world.colliders.len()]);
            s.draw();
            const worst = s.arm.bodies.reduce(function (most, body) {
                return Math.max(most, distance(s.fromEngine(body.shape.position), s.fromEngine(body.body.translation())));
            }, 0);
            check(worst < 1e-5, 'A wireframe is not where its body is.', worst);
            s.setPhysicsShapes(false);
            check(s.counts().shapes === 0, 'The physics shapes were not hidden.');
            // The shapes are not drawn at first. Once they are switched on, the next stage of the
            // Auto Demo draws them too.
            s.setDemo(true);
            s.resetSimulation();
            check(!s.shapesVisible && !document.getElementById('shapes').checked && s.counts().shapes === 0,
                'The physics shapes are drawn at first.');
            document.getElementById('shapes').click();
            s.resetPending = true;
            s.nextStage();
            check(s.scenario === 'off' && s.shapesVisible && document.getElementById('shapes').checked &&
                s.counts().shapes === bodies - 1 + s.block.colliders.length,
            'The next stage of the Auto Demo does not keep the physics shapes.', [s.scenario, s.shapesVisible, s.counts()]);
            const state = {};
            for (let i = 0; i < 12; i++) {
                s.scenario = SCENARIOS[i % SCENARIOS.length].key;
                s.resetSimulation();
                s.setPhysicsShapes(i % 2 === 0);
                s.runProgram();
                advance(1);
                s.draw();
                s.setPhysicsShapes(false);
                s.resetSimulation();
                s.setPhysicsShapes(false);
                // A fresh world always has the same objects.
                const now = JSON.stringify(s.counts());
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
                s.runs.done === 0 && s.runs.failed === 0 && document.getElementById('demo').checked &&
                !document.getElementById('shapes').checked && s.counts().shapes === 0 &&
                document.getElementById('scenario').value === 'search' &&
                document.getElementById('stiffness').value === '1000' && document.getElementById('off-x').value === '0' &&
                document.getElementById('lean').value === '0' && !document.getElementById('soft').checked,
            'Reset did not restore the initial state.');
            results.push({ test: 'Physics shapes and reset', bodies: bodies, colliders: s.world.colliders.len(), counts: state.counts });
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
