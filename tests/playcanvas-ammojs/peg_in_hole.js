// Run from the PlayCanvas + Ammo.js Peg-in-Hole sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page. Points, rotations and all
// measured values are in the left-handed frame of the Babylon.js sample unless they belong to entities
// or bodies of the scene, which is mirrored in Z.
export function runPegInHoleTests() {
    const s = window.sample;
    const results = [];
    const A = ArmModel;
    const D = ArmDynamics;
    const P = s.P;
    const H = P.hole;
    const DEG = s.DEG;
    const TIME_STEP = s.TIME_STEP;
    const home = A.down(P.home[0], P.home[1], P.home[2]);
    // Ammo keeps the peg on the wall, neither in it nor off it: on a face of the hole the tip is
    // 0.510 mm off the axis: the 0.5 mm of the geometry, and 0.0098 mm by which the margin of 0.5 mm
    // rounds the corner of the 16 sides of the peg that touches the face (0.5 mm * (1 / cos 11.25 deg - 1)). The least room allows 1 um of single precision. Havok lets the peg into
    // the wall by 0.027 mm; the Babylon.js test asks for more than 0.5 mm.
    const least = 0.0005 - 1e-6;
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
    // Where the wall of the hole is at an angle about its axis and a depth below its top (m from the
    // axis), as the collision detection of Ammo has it: from a point `inside` from the axis, 1 mm from
    // the wall, which a contact test with a sphere of 1.5 mm reaches.
    function wall(angle, depth, inside) {
        const r = inside === undefined ? H.apothem - 0.001 : inside;
        return r + s.surfaceDistance([H.center[0] + r * Math.cos(angle), H.top - depth, H.center[1] + r * Math.sin(angle)]);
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

        // The arm of Ammo is the arm of the model, and its motors are switched off.
        {
            resetFor('straight');
            const boxes = A.boxes(home);
            let worst = 0;
            s.arm.bodies.forEach(function (body, index) {
                worst = Math.max(worst, distance(s.toLeft(s.bodyPose(body.body).position), boxes[index].center));
            });
            const motors = s.arm.joints.every(function (joint) {
                return !joint.hinge.getMotorTargetVelocity || joint.hinge.getMotorTargetVelocity() === 0;
            });
            const hinges = s.arm.joints.every(function (joint, i) { return near(-joint.hinge.getHingeAngle() / DEG, home[i], 1e-4); });
            // Ammo works in units of 1 / UNIT m, with the fixed contact breaking threshold of Bullet.
            check(worst < 1e-6 && distance(s.physicalTip(), P.home) < 1e-6 && s.arm.bodies.length === 10 && hinges &&
                s.UNIT === 50 && s.dispatcherFlags() === 0 &&
                s.arm.constraints.length === 10 && near(TIME_STEP, 1 / 960, 1e-12) && s.mode === 'impedance' && motors &&
                near(s.pegInHole().depth, -P.clear, 1e-6),
            'The arm of Ammo does not start as the model has it.', [worst, s.physicalTip(), s.arm.bodies.length, motors, hinges]);
            results.push({ test: 'Arm in Ammo', bodies: s.arm.bodies.length, stepsPerSecond: 1 / TIME_STEP, worstBodyMeters: worst,
                solverIterations: s.SOLVER_ITERATIONS, unitsPerMeter: s.UNIT });
        }

        // The hole and the peg as Ammo has them, by contact tests: the faces of the hole are 40.5 mm
        // from its axis, its chamfer is at 45 degrees, its floor is 120 mm down, and the peg is a
        // prism of 16 sides with its corners on 40 mm. The slabs of the hole reach past each other,
        // so there is no groove where two faces meet. Bullet rounds the edges of a hull by its
        // margin: the corners of the peg are HULL_MARGIN * (1 / cos(PI / 16) - 1) in.
        {
            resetFor('straight');
            const step = 2 * Math.PI / H.wedges;
            let worstFace = 0;
            for (let k = 0; k < H.wedges; k++) {
                for (const depth of [0.012, 0.06, 0.11]) {
                    // The middle of each face, and a quarter of the way to the seam.
                    for (const share of [0, 0.25]) {
                        worstFace = Math.max(worstFace, Math.abs(wall((k + share) * step, depth) * Math.cos(share * step) - H.apothem));
                    }
                }
            }
            const seam = wall(0.5 * step, 0.06) * Math.cos(0.5 * step) - H.apothem;
            // On the chamfer, 4 mm below the top, the wall is 4 mm further out. The nearest point of
            // the chamfer lies along its 45-degree normal, so the horizontal gap is sqrt(2) times the
            // surface distance.
            const chamfer = H.apothem + 0.003 + Math.SQRT2 * s.surfaceDistance([H.center[0] + H.apothem + 0.003, H.top - 0.004, H.center[1]]);
            const bottom = s.surfaceDistance([H.center[0], H.top - H.depth + 0.001, H.center[1]]) - 0.001;
            const top = s.surfaceDistance([H.center[0] + 0.1, H.top + 0.001, H.center[1]]) - 0.001;
            const peg = s.toLeft(s.bodyPose(s.arm.peg.body).position);
            let smallest = Infinity;
            let greatest = 0;
            for (let i = 0; i < 720; i++) {
                const angle = (i + 0.37) * Math.PI / 360;
                const r = 0.0405;
                const found = r - s.surfaceDistance([peg[0] + r * Math.cos(angle), peg[1], peg[2] + r * Math.sin(angle)]);
                smallest = Math.min(smallest, found);
                greatest = Math.max(greatest, found);
            }
            const rounded = s.HULL_MARGIN * (1 / Math.cos(Math.PI / 16) - 1);
            check(worstFace < 1e-5 && Math.abs(seam) < 1e-5 && near(chamfer, H.apothem + 0.004, 1e-5) &&
                Math.abs(bottom) < 1e-5 && Math.abs(top) < 1e-5,
            'The hole of Ammo is not the hole of the sample.', [worstFace, seam, chamfer, bottom, top]);
            check(greatest < P.peg.radius + 1e-5 && greatest > P.peg.radius - rounded - 2e-5 &&
                near(smallest, P.peg.radius * Math.cos(Math.PI / 16), 1e-5),
            'The peg of Ammo is not a prism of 16 sides on 40 mm.', [smallest, greatest]);
            results.push({ test: 'Hole and peg by contact tests', holeFaceError: worstFace, seamError: seam,
                chamferError: chamfer - H.apothem - 0.004, pegRadii: [smallest, greatest], clearanceMeters: H.apothem - greatest });
        }

        // The block weighs what presses on it.
        {
            resetFor('straight');
            advance(0.5);
            const empty = s.block.force;
            s.before.push(function () {
                s.pushBlock(-30);
            });
            advance(1.5);
            const sunk = H.top - s.blockTop();
            const at = s.toLeft(s.bodyPose(s.block.body).position);
            check(Math.abs(empty) < 0.01 && near(s.block.force, 30, 0.05) && near(sunk, 30 / P.scale.stiffness, 2e-6) &&
                near(at[0], H.center[0], 1e-5) && near(at[2], H.center[1], 1e-5),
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
            // Ammo rocks the peg on the wall at the rate of the steps: with the 150 solver iterations
            // of the sample the 5 N on the wall goes to the contact at the lower end of the peg in one
            // step (6.1 N) and to those at its upper end in the next (1.3 N + 1.2 N), the tip moves at
            // 0.3 and 2.7 mm/s in turn, and every 0.1 to 0.5 s it leaves the wall by 0.03 to 0.09 mm
            // for a few steps (60 iterations calm it, 300 make it worse). So the tip is taken as the
            // median of the second half of each wait, and the speed as its median there, not at
            // one step; the Babylon.js test asks for less than 0.5 mm/s at the mark.
            const seen = { right: [], left: [], front: [], back: [] };
            const marks = run(steps, function () {
                const step = s.task.step;
                if (step && step.op === 'wait' && seen[step.label]) {
                    seen[step.label].push({ tip: s.physicalTip(), speed: s.control1.speed });
                }
            });
            const median = function (values) {
                const sorted = values.slice().sort(function (a, b) { return a - b; });
                return sorted[Math.floor(sorted.length / 2)];
            };
            const settled = {};
            Object.keys(seen).forEach(function (side) {
                const late = seen[side].slice(Math.floor(seen[side].length / 2));
                settled[side] = { x: median(late.map(function (one) { return one.tip[0]; })), z: median(late.map(function (one) { return one.tip[2]; })),
                    speed: median(late.map(function (one) { return one.speed; })), samples: late.length };
            });
            const room = [(settled.right.x - settled.left.x) / 2, (settled.front.z - settled.back.z) / 2];
            const speed = Math.max(settled.right.speed, settled.left.speed, settled.front.speed, settled.back.speed);
            check(outcome() === 'DONE' && room[0] > least && room[0] < 0.00058 && room[1] > least && room[1] < 0.00058 &&
                marks.right.lean < 0.1 && speed < 0.005 && settled.right.samples > 400,
            'The peg does not have 0.5 mm of room in the hole.', [room, settled, marks.right, marks.left]);
            results.push({ test: 'Room in the hole', roomMeters: room, medianSpeedOnTheWall: speed, speedAtTheMark: marks.right.speed });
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
        // The drag is 8 times that of the spring, not 10: the force of position control comes from how
        // hard the solver of Ammo pushes the joints in its iterations, and with the 150 iterations of the
        // sample the peg drags with 14.6 N (19 N with 200 iterations, which cost 80 % of real time).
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
            check(outcome() === 'DONE' && s.mode === 'position' && stats.most > 5 * offPeak && stats.most < 200 && drag > 8 * 1.6 &&
                marks.in.lean > 0.2 && marks.in.depth > 0.09,
            'Position control does not force the peg in.', [outcome(), marks.in, stats.most, drag]);
            results.push({ test: 'Position control', mostNewtons: stats.most, dragNewtons: drag, leanDegrees: marks.in.lean,
                depthMeters: marks.in.depth, believedDepthMeters: marks.in.believedDepth, seconds: s.task.seconds });
        }

        // Stage 4, search: the arm feels the block, goes around on a spiral and finds the hole
        // 20 mm away, from every side. The peg comes down on the block 0.003 mm from where it should,
        // and then creeps 0.67 mm over the top of the block while the push rises to 10 N: Ammo rocks
        // it on its contacts from one step to the next (as in the room above) and the tip moves at 2
        // to 14 mm/s on the block. So the touch is asked to be within 1 mm of 20 mm off, not 0.5 mm.
        {
            const marks = run('search');
            const stats = s.stats;
            const touched = marks.touched;
            const seconds = s.task.seconds;
            const down = stats.fastestDown;
            const most = stats.most;
            check(outcome() === 'DONE' && near(touched.push, 10, 0.2) && near(touched.force, 10, 2) && Math.abs(touched.depth) < 0.0002 &&
                near(touched.believedDepth, touched.sunk, 0.0002) && near(touched.aside, 0.020, 0.001) &&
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
            results.push({ test: 'Search', fastestDown: down, mostNewtons: most, touchedNewtons: touched.force, touchedAsideMeters: touched.aside, foundAsideMeters: marks.found.aside,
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
            resetFor('position');
            s.runProgram();
            advance(3.2);
            s.updateReadouts();
            const display = s.display;
            const block = s.block;
            const peg = s.pegInHole();
            const depth = (Math.max(0, peg.depth) * 1000).toFixed(0) + ' mm';
            const bar = display.bar.getLocalScale().y;
            check(shown('hud-depth') === depth && display.depthSign.written === 'in the hole|' + depth + '|#1d4ed8' && peg.depth > 0.005 &&
                near(bar, block.force * s.GAUGE.scale, 1e-6) && block.force > 5 &&
                near(display.bar.getPosition().y - bar / 2, H.top, 1e-6) &&
                shown('hud-force') === block.force.toFixed(1) + ' N' && shown('block-force') === block.force.toFixed(1) + ' N' &&
                distance(s.toLeft(display.tip.getPosition()), s.physicalTip()) < 1e-6 &&
                distance(s.toLeft(display.target.getPosition()), s.target.position) < 1e-6 &&
                display.target.render.layers[0] !== display.tip.render.layers[0] &&
                block.mesh.findByName('block-section') && shown('mode') === 'position: velocity motors' && shown('hud-stage') === 'Position control',
            'The depth and the force are not drawn as they are.', [shown('hud-depth'), depth, display.depthSign.written, shown('hud-force'),
                block.force, shown('hud-stage')]);
            // The open quarter of the block is toward the camera: no corner of the drawn block is
            // within 45 degrees of the camera about the axis of the hole. The camera and the corners
            // are mirrored back to the left-handed frame.
            const camera = s.toLeft(s.camera.getPosition());
            const toCamera = Math.atan2(camera[2] - H.center[1], camera[0] - H.center[0]);
            let closest = Infinity;
            const corners = [];
            block.record.meshes[0].getPositions(corners);
            for (let i = 0; i < corners.length; i += 3) {
                if (Math.hypot(corners[i], corners[i + 2]) > 0.01) {
                    const angle = Math.atan2(-corners[i + 2], corners[i]) - toCamera;
                    closest = Math.min(closest, Math.abs(Math.atan2(Math.sin(angle), Math.cos(angle))));
                }
            }
            check(near(closest, Math.PI / 4, 0.06), 'The block is not cut open toward the camera.', [closest, toCamera]);
            s.setDemo(true);
            s.updateReadouts();
            check(shown('hud-stage') === 'Stage 3 of 6: Position control' && shown('hud-say') === s.scenarioSettings().say &&
                shown('demo-stage') === s.scenarioSettings().label, 'The stage is not named over the picture.', [shown('hud-stage'), shown('hud-say')]);
            results.push({ test: 'Display', depthSign: display.depthSign.written, barMeters: bar, openQuarterFromCamera: closest });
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
            const frozen = s.physicsTicks === ticks;
            s.stepOnce();
            s.stepOnce();
            check(s.paused && frozen && s.physicsTicks === ticks + 2 && near(s.task.seconds - seconds, 2 * TIME_STEP, 1e-12),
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
            const bodies = s.counts().bodies;
            const records = s.shapeBodies();
            // Each wireframe has the triangles of the shapes of its body: the block those of its 32
            // slabs (prisms of five sides, 16 triangles) and its floor (a prism of 32 sides), the round
            // bodies those of a prism of 16 sides.
            const blockTriangles = s.block.record.overlay.shapeMesh.primitive[0].count / 3;
            const peg = s.arm.peg.overlay.shapeMesh.primitive[0].count / 3;
            check(records.length === 13 && bodies === 13 && records.every(function (record) { return record.overlay.enabled; }) &&
                s.counts().overlays === 13 && s.block.record.shapes.length === 34 && blockTriangles === 32 * 16 + 124 && peg === 60,
            'Not every body has a physics shape to draw.', [records.length, bodies, s.counts().overlays, blockTriangles, peg]);
            s.setPhysicsShapes(false);
            check(s.counts().overlays === 0, 'The physics shapes were not hidden.');
            // The shapes are not drawn at first. Once they are switched on, the next stage of the
            // Auto Demo draws them too.
            s.setDemo(true);
            s.resetSimulation();
            check(!s.shapesVisible && !document.getElementById('shapes').checked && s.counts().overlays === 0,
                'The physics shapes are drawn at first.');
            document.getElementById('shapes').click();
            s.resetPending = true;
            s.nextStage();
            check(s.scenario === 'off' && s.shapesVisible && document.getElementById('shapes').checked && s.counts().overlays === 13,
                'The next stage of the Auto Demo does not keep the physics shapes.', [s.scenario, s.shapesVisible, s.counts().overlays]);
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
                !document.getElementById('shapes').checked && s.counts().overlays === 0 &&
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
