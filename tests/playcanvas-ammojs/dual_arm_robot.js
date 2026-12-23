// Run from the PlayCanvas + Ammo.js Dual Arm Robot sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page. Poses, rotations and all
// measured values are in the left-handed frame of the Babylon.js sample (LeftHanded math).
import { runYieldingTests } from '../dual_arm_robot_yielding.js';

export function runDualArmRobotTests() {
    const s = window.sample;
    const results = [];
    const L = DualArmLayout;
    const M = CooperativeMotion;
    const DEG = s.DEG;
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function near(a, b, tolerance) {
        return Math.abs(a - b) <= tolerance;
    }
    function advance(seconds, inspect) {
        for (let i = 0; i < Math.round(seconds / s.TIME_STEP); i++) {
            s.world.step();
            if (inspect && inspect(i) === true) {
                return (i + 1) * s.TIME_STEP;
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
        advance(1);
    }
    // Runs a program to its end.
    function run(program, inspect) {
        s.task.run(program || M.programs[s.scenario]());
        advance(120, function () {
            if (inspect) {
                inspect();
            }
            return s.task.done;
        });
    }
    function vector(v) {
        return new LeftHanded.Vector3(v.x, v.y, v.z);
    }
    function quaternion(q) {
        return new LeftHanded.Quaternion(q.x, q.y, q.z, q.w);
    }
    function turned(q, v) {
        const out = new LeftHanded.Vector3();
        v.rotateByQuaternionToRef(quaternion(q), out);
        return out;
    }
    function counts() {
        return s.counts();
    }
    function horizontal(a, b) {
        return Math.hypot(a.x - b.x, a.z - b.z);
    }
    function mass(object) {
        return object.body.rigidbody.mass;
    }

    s.stopLoop();
    try {
        // The cell as numbers, and distances that can be worked out by hand.
        {
            const d = L.segmentDistance;
            const joints = L.planar(1.0, 1.4);
            const up = 1.4 - L.arm.shoulderHeight;
            // The two links end where they were asked to.
            const sh = joints.shoulder * DEG;
            const e = joints.elbow * DEG;
            const end = [L.arm.upper * Math.sin(sh) + L.arm.forearm * Math.sin(sh + e),
                L.arm.upper * Math.cos(sh) + L.arm.forearm * Math.cos(sh + e)];
            const local = L.toBase(L.bases.A, -0.6, 0.5);
            check(near(d([0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0]), 1, 1e-12) &&
                near(d([0, 0, 0], [1, 0, 0], [0.5, -1, 0.3], [0.5, 1, 0.3]), 0.3, 1e-12) &&
                near(d([0, 0, 0], [1, 0, 0], [2, 1, 0], [3, 1, 0]), Math.SQRT2, 1e-12) &&
                near(d([0, 0, 0], [0, 0, 0], [1, 2, 2], [1, 2, 2]), 3, 1e-12) &&
                near(L.armDistance([[0, 0, 0], [0, 1, 0], [1, 1, 0]], [[3, 0, 0], [3, 1, 0], [2, 1, 0]]), 1, 1e-12) &&
                near(end[0], 1.0, 1e-9) && near(end[1], up, 1e-9) &&
                // Arm A stands turned by 180 deg: what is toward +X of it is toward -X in its own frame.
                near(local.x, -1.0, 1e-9) && near(local.z, -0.5, 1e-9) &&
                near(Math.hypot(L.handover.x - L.bases.B.x, L.handover.z - L.bases.B.z), 1.8, 1e-9) &&
                near(Math.hypot(L.baton.goal.x - L.bases.B.x, L.baton.goal.z - L.bases.B.z), 1.8, 1e-9),
            'The numbers of the cell are wrong.', [joints, end, local]);
            results.push({ test: 'Layout', shoulderDegrees: joints.shoulder, elbowDegrees: joints.elbow });
        }

        // The rotations of the plan are the (left-handed) rotations of the Babylon.js sample.
        {
            const a = M.axisAngle(0, 1, 0, 0.7);
            const b = M.axisAngle(0, 0, 1, -0.4);
            const product = M.multiply(a, b);
            const reference = quaternion(a).multiply(quaternion(b));
            const v = { x: 0.3, y: -1.1, z: 0.8 };
            const rotated = M.rotate(product, v);
            const expected = turned(product, vector(v));
            let worst = 0;
            for (const pair of [[[1, 0, 0], [0, 1, 0]], [[0, 0, 1], [0, -1, 0]], [[0, 1, 0], [-1, 0, 0]],
                [[0.6, 0, 0.8], [0, -1, 0]], [[0, -1, 0], [0.6, 0, -0.8]], [[-1, 0, 0], [0, -1, 0]]]) {
                const ex = { x: pair[0][0], y: pair[0][1], z: pair[0][2] };
                const ey = { x: pair[1][0], y: pair[1][1], z: pair[1][2] };
                const q = M.fromAxes(ex, ey);
                worst = Math.max(worst, LeftHanded.Vector3.Distance(turned(q, LeftHanded.Axis.X), vector(ex)),
                    LeftHanded.Vector3.Distance(turned(q, LeftHanded.Axis.Y), vector(ey)),
                    Math.abs(Math.hypot(q.x, q.y, q.z, q.w) - 1));
            }
            const out = M.outward('B', L.handover.x, L.handover.z);
            check(near(product.x, reference.x, 1e-12) && near(product.y, reference.y, 1e-12) &&
                near(product.z, reference.z, 1e-12) && near(product.w, reference.w, 1e-12) &&
                LeftHanded.Vector3.Distance(vector(rotated), expected) < 1e-6 && worst < 1e-6 &&
                // Down means that the tool looks along -Y; from B toward the handover is -X.
                LeftHanded.Vector3.Distance(turned(M.downZ, LeftHanded.Axis.Y), new LeftHanded.Vector3(0, -1, 0)) < 1e-6 &&
                LeftHanded.Vector3.Distance(turned(M.downZ, LeftHanded.Axis.X), new LeftHanded.Vector3(0, 0, 1)) < 1e-6 &&
                LeftHanded.Vector3.Distance(turned(out.rotation, LeftHanded.Axis.Y), new LeftHanded.Vector3(-1, 0, 0)) < 1e-6 &&
                Math.abs(turned(out.rotation, LeftHanded.Axis.X).y) < 1e-6,
            'The rotations of the plan are not those of the left-handed math.',
            [product, [reference.x, reference.y, reference.z, reference.w], worst]);
            results.push({ test: 'Rotations', largestDifference: worst });
        }

        // The tool poses follow from the pose of the bar.
        {
            let worst = 0;
            let apart = 0;
            for (const values of [{}, { y: 1.3, z: 0.2 }, { yaw: 20 * DEG }, { pitch: 8 * DEG },
                { x: 0.1, y: 1.2, z: 0.4, yaw: -15 * DEG, pitch: 5 * DEG }, { stretch: 0.06 }]) {
                const pose = M.barPose(values);
                const rotation = M.barRotation(pose);
                const grasps = [-1, 1].map(function (side) {
                    const tool = M.barToolPose(pose, side);
                    // What the gripper holds is 0.25 m along the tool from the tool point.
                    const along = M.rotate(tool.rotation, { x: 0, y: L.arm.graspOffset, z: 0 });
                    const grasp = { x: tool.position.x + along.x, y: tool.position.y + along.y, z: tool.position.z + along.z };
                    const onBar = M.rotate(rotation, { x: side * (L.bar.grasp + pose.stretch / 2), y: 0, z: 0 });
                    worst = Math.max(worst, Math.hypot(grasp.x - pose.x - onBar.x, grasp.y - pose.y - onBar.y,
                        grasp.z - pose.z - onBar.z));
                    // The fingers are across the bar: the X axis of the tool is the Z axis of the bar.
                    const fingers = M.rotate(tool.rotation, { x: 1, y: 0, z: 0 });
                    const across = M.rotate(rotation, { x: 0, y: 0, z: 1 });
                    worst = Math.max(worst, Math.hypot(fingers.x - across.x, fingers.y - across.y, fingers.z - across.z));
                    return grasp;
                });
                apart = Math.hypot(grasps[1].x - grasps[0].x, grasps[1].y - grasps[0].y, grasps[1].z - grasps[0].z);
                check(near(apart, 2 * L.bar.grasp + pose.stretch, 1e-9), 'The two grasps are not their distance apart.', [values, apart]);
            }
            const from = M.barPose();
            const to = M.barPose({ y: 1.25, yaw: 20 * DEG });
            const seconds = M.barSeconds(from, to);
            let fastest = 0;
            let fastestTurn = 0;
            for (let t = 0; t < seconds; t += 0.002) {
                const a = M.barAt(from, to, seconds, t);
                const b = M.barAt(from, to, seconds, t + 0.002);
                fastest = Math.max(fastest, Math.abs(b.y - a.y) / 0.002);
                fastestTurn = Math.max(fastestTurn, Math.abs(b.yaw - a.yaw) / 0.002);
            }
            const start = M.barAt(from, to, seconds, 0);
            const finish = M.barAt(from, to, seconds, seconds);
            check(worst < 1e-9 && near(start.y, from.y, 1e-12) && near(finish.y, to.y, 1e-12) && near(finish.yaw, to.yaw, 1e-12) &&
                fastest <= M.limits.barSpeed * 1.001 && fastestTurn <= M.limits.barTurn * 1.001 &&
                near(Math.max(fastest / M.limits.barSpeed, fastestTurn / M.limits.barTurn), 1, 0.01) &&
                near(M.quinticSeconds(1, 0.5, 100), 3.75, 1e-9) && near(M.smootherstep(0.5), 0.5, 1e-12) &&
                M.smootherstep(-1) === 0 && M.smootherstep(2) === 1,
            'The plan of the bar is wrong.', [worst, seconds, fastest, fastestTurn]);
            results.push({ test: 'Plan of the bar', seconds: seconds, fastestMetersPerSecond: fastest,
                fastestTurnDegreesPerSecond: fastestTurn / DEG });
        }

        // The programs: every tool pose is in reach, from the pose before it.
        {
            const reached = {};
            for (const entry of s.SCENARIOS) {
                const starts = M.startPoses(entry.key);
                const angles = { A: s.startAngles('A', starts.A), B: s.startAngles('B', starts.B) };
                let poses = 0;
                const solve = function (key, pose) {
                    const base = { offset: new LeftHanded.Vector3(L.bases[key].x, 0, L.bases[key].z),
                        turn: LeftHanded.Quaternion.RotationAxis(LeftHanded.Axis.Y, L.bases[key].yaw * DEG) };
                    // Along the straight line to the pose, as the arm goes.
                    const fk = RobotKinematics.forward(angles[key]);
                    const from = { position: fk.position.clone(), rotation: fk.rotation.clone() };
                    const target = s.toBaseFrame(base, { position: vector(pose.position), rotation: quaternion(pose.rotation) });
                    for (let step = 1; step <= 40; step++) {
                        const result = InverseKinematics.solve(angles[key], {
                            position: LeftHanded.Vector3.Lerp(from.position, target.position, step / 40),
                            rotation: LeftHanded.Quaternion.Slerp(from.rotation, target.rotation, step / 40)
                        }, s.JOINT_SPECS, Object.assign({}, s.TRACKING_IK, { maxIterations: 60 }));
                        check(result.converged && result.withinLimits, 'A tool pose of a program is out of reach.',
                            [entry.key, key, pose.position, step]);
                        angles[key] = result.angles;
                    }
                    poses++;
                };
                let bar = M.barPose();
                const program = M.programs[entry.key]();
                for (const step of program) {
                    if (step.op === 'tool') {
                        for (const key of Object.keys(step.moves)) {
                            solve(key, step.moves[key].pose);
                        }
                    } else if (step.op === 'bar') {
                        bar = Object.assign({}, bar, step.to);
                        solve('A', M.barToolPose(bar, -1));
                        if (entry.key !== 'one-arm') {
                            solve('B', M.barToolPose(bar, 1));
                        }
                    }
                }
                check(program[program.length - 1].op === 'expect', 'A program does not end with a check.', entry.key);
                reached[entry.key] = poses;
            }
            // In the handover arm A lets go after arm B has gripped and after the check of both grips.
            const handover = M.programs.handover();
            const index = function (test) { return handover.findIndex(test); };
            const bGrips = index(function (step) { return step.op === 'grip' && step.arms[0] === 'B' && step.close; });
            const both = index(function (step) { return step.op === 'expect' && step.what === 'both hold the baton'; });
            const aOpens = index(function (step) { return step.op === 'grip' && step.arms[0] === 'A' && !step.close; });
            check(bGrips > 0 && both > bGrips && aOpens > both, 'Arm A lets go before arm B holds the baton.', [bGrips, both, aOpens]);
            results.push({ test: 'Programs in reach', poses: reached });
        }

        // The runner of programs, with handlers that only keep a record.
        {
            const log = [];
            let finished = false;
            let trouble = '';
            let refuse = '';
            const runner = new DualArmTask({
                begin: function (step) { log.push('begin ' + step.label); return step.op === 'expect' ? refuse : ''; },
                finished: function () { return finished; },
                trouble: function () { return trouble; },
                mark: function (step) { log.push('mark ' + step.name); },
                ended: function (state) { log.push(state); }
            });
            const program = [
                { op: 'tool', label: 'one' }, { op: 'mark', name: 'm' }, { op: 'wait', seconds: 0.5, label: 'wait' },
                { op: 'expect', what: 'x', label: 'check' }, { op: 'tool', label: 'two' }
            ];
            runner.run(program);
            runner.update(0.1);
            const waiting = runner.index;
            finished = true;
            runner.update(0.1);
            const atWait = runner.step.op;
            finished = false;
            for (let i = 0; i < 4; i++) {
                runner.update(0.1);
            }
            const stillWaiting = runner.step.op;
            runner.update(0.1);
            const afterWait = runner.step.label;
            finished = true;
            runner.update(0.1);
            const done = runner.state;
            // A check that does not hold, trouble, and a step that takes too long.
            refuse = 'no';
            runner.run(program);
            runner.update(0.1);
            finished = false;
            for (let i = 0; i < 6; i++) {
                runner.update(0.1);
            }
            const refused = [runner.state, runner.failure];
            refuse = '';
            runner.run(program);
            trouble = 'it broke';
            runner.update(0.1);
            const broken = [runner.state, runner.failure];
            trouble = '';
            runner.run(program);
            for (let i = 0; i < 151; i++) {
                runner.update(0.1);
            }
            const late = [runner.state, runner.failure];
            check(waiting === 0 && atWait === 'wait' && stillWaiting === 'wait' && afterWait === 'two' && done === 'DONE' &&
                log.slice(0, 5).join('|') === 'begin one|mark m|begin check|begin two|DONE' &&
                refused[0] === 'FAILED' && refused[1] === 'no' && broken[0] === 'FAILED' && broken[1] === 'it broke' &&
                late[0] === 'FAILED' && late[1] === 'This step did not come to its end: one',
            'The runner does not run its program as it should.', [waiting, atWait, stillWaiting, afterWait, done, log, refused, broken, late]);
            results.push({ test: 'Program runner', log: log.slice(0, 5) });
        }

        // The two arms at rest: where they should be, and free bodies to handle.
        {
            resetFor('handover');
            const starts = M.startPoses('handover');
            const arms = s.arms;
            const objects = s.objects;
            const errors = ['A', 'B'].map(function (key) {
                return LeftHanded.Vector3.Distance(s.physicalToolPose(arms[key]).position, vector(starts[key].pose.position));
            });
            const commands = ['A', 'B'].map(function (key) {
                return LeftHanded.Vector3.Distance(s.commandPose(arms[key]).position, vector(starts[key].pose.position));
            });
            // Free rigid bodies of Ammo.js: dynamic, and no joint holds them.
            const dynamic = [objects.baton, objects.bar].every(function (object) {
                return object.body.rigidbody.type === 'dynamic' && s.world.bodies.includes(object.body) &&
                    !s.app.root.findComponents('joint').some(function (joint) {
                        return joint.entityA === object.body || joint.entityB === object.body;
                    });
            });
            const constraints = arms.A.constraints.length + arms.B.constraints.length;
            check(errors[0] < 0.012 && errors[1] < 0.012 && commands[0] < 1e-4 && commands[1] < 1e-4 && dynamic &&
                // Each arm: 6 joints, 2 locks and 2 fingers. Nothing joins the baton or the bar to anything.
                constraints === 20 && s.world.bodies.length === 2 * 11 + 5 + 2 &&
                near(mass(objects.baton), 1, 1e-6) && near(mass(objects.bar), 3, 1e-6) &&
                s.armsTouch.count === 0 && near(s.armDistance(), s.stats.nearestArms, 0.05),
            'The cell is not as it should be at rest.', [errors, commands, dynamic, constraints, s.world.bodies.length]);
            results.push({ test: 'Cell at rest', toolErrorMillimeters: errors.map(function (e) { return e * 1000; }),
                bodies: s.world.bodies.length, joints: constraints });
        }

        // The handover: the baton goes from the tray of arm A to the tray of arm B, through the air.
        let handover;
        {
            resetFor('handover');
            let dropAtGive = 0;
            let heightAtBoth = 0;
            run(null, function () {
                const stats = s.stats;
                if (stats.marks.both && !heightAtBoth) {
                    heightAtBoth = s.objects.baton.mesh.position.y;
                }
                if (stats.marks.given && !stats.marks.down) {
                    dropAtGive = Math.max(dropAtGive, heightAtBoth - s.objects.baton.mesh.position.y);
                }
            });
            const task = s.task;
            const stats = s.stats;
            const baton = s.objects.baton.mesh.position;
            handover = { state: task.state, failure: task.failure, seconds: task.seconds,
                lowest: stats.lowestBaton - L.trayHeight, bothSeconds: stats.bothSeconds,
                slip: Object.assign({}, stats.slip), turn: Object.assign({}, stats.turn),
                placed: horizontal(baton, L.baton.goal), tilt: s.objectTilt(s.objects.baton), bottom: s.objectBottom(s.objects.baton),
                dropAtGive: dropAtGive, nearestArms: stats.nearestArms, touches: s.armsTouch.count,
                toolError: Object.assign({}, stats.toolError), final: baton.asArray() };
            check(task.state === 'DONE' && handover.seconds < 50 &&
                // Between the lift and the setting down the baton stays well above the trays.
                handover.lowest > 0.15 && handover.bothSeconds > 0.3 && handover.bothSeconds < 2 &&
                stats.marks.both.seconds < stats.marks.given.seconds &&
                handover.slip.A < 0.004 && handover.slip.B < 0.004 && handover.turn.A < 1 && handover.turn.B < 1.5 &&
                // When arm A lets go, the baton sinks by what arm B gives under its weight.
                handover.dropAtGive < 0.02 &&
                handover.placed < 0.008 && handover.tilt < 0.5 && near(handover.bottom, L.trayHeight, 0.002) &&
                handover.touches === 0 && handover.nearestArms > 0.3,
            'The handover did not go as it should.', handover);
            results.push({ test: 'Handover', seconds: handover.seconds, lowestAboveTraysMeters: handover.lowest,
                bothGripSeconds: handover.bothSeconds, slipMillimeters: { A: handover.slip.A * 1000, B: handover.slip.B * 1000 },
                turnDegrees: { A: handover.turn.A, B: handover.turn.B },
                sinkWhenGivenMillimeters: handover.dropAtGive * 1000, placedMillimeters: handover.placed * 1000,
                toolErrorMillimeters: { A: handover.toolError.A * 1000, B: handover.toolError.B * 1000 },
                nearestArmsMeters: handover.nearestArms });

            // The same program again is the same run.
            resetFor('handover');
            run();
            const again = s.objects.baton.mesh.position;
            check(near(s.task.seconds, handover.seconds, 1e-9) && LeftHanded.Vector3.Distance(again, vector({
                x: handover.final[0], y: handover.final[1], z: handover.final[2] })) < 1e-6,
            'The handover does not repeat.', [s.task.seconds, handover.seconds, again.asArray(), handover.final]);
            results.push({ test: 'Repeatable handover', seconds: s.task.seconds });
        }

        // If arm A lets go without arm B having gripped, the baton falls: nothing else holds it.
        {
            resetFor('handover');
            const program = M.programs.handover().filter(function (step) {
                return !(step.op === 'grip' && step.arms[0] === 'B' && step.close) &&
                    step.what !== 'both hold the baton';
            });
            run(program);
            const task = s.task;
            check(task.state === 'FAILED' && task.failure === 'The baton fell' && s.objects.baton.mesh.position.y < 0.5,
                'The baton did not fall when nobody held it.', [task.state, task.failure, s.objects.baton.mesh.position.asArray()]);
            results.push({ test: 'Let go too early', failure: task.failure, seconds: task.seconds });
        }

        // Carrying together: the bar follows its plan, and the grippers do not slip on it.
        let carry;
        {
            resetFor('carry');
            const reached = { yawMost: 0, yawLeast: 0, tilt: 0, height: 0, across: Infinity };
            run(null, function () {
                const bar = s.objects.bar.mesh;
                const position = bar.position;
                const along = turned(bar.rotationQuaternion, LeftHanded.Axis.X);
                const yaw = Math.atan2(-along.z, along.x) / DEG;
                reached.yawMost = Math.max(reached.yawMost, yaw);
                reached.yawLeast = Math.min(reached.yawLeast, yaw);
                reached.tilt = Math.max(reached.tilt, s.objectTilt(s.objects.bar));
                reached.height = Math.max(reached.height, position.y);
                reached.across = Math.min(reached.across, position.z);
            });
            const task = s.task;
            const stats = s.stats;
            const bar = s.objects.bar.mesh.position;
            carry = { state: task.state, failure: task.failure, seconds: task.seconds, reached: reached,
                off: Object.assign({}, stats.barOff), slip: Object.assign({}, stats.slip), turn: Object.assign({}, stats.turn),
                rest: LeftHanded.Vector3.Distance(bar, vector(L.bar.rest)), tilt: s.objectTilt(s.objects.bar),
                toolError: Object.assign({}, stats.toolError), nearestArms: stats.nearestArms, touches: s.armsTouch.count };
            check(task.state === 'DONE' && carry.seconds < 30 &&
                near(reached.yawMost, 20, 0.6) && near(reached.yawLeast, -20, 0.6) && near(reached.tilt, 8, 0.6) &&
                near(reached.height, L.bar.rest.y + 0.28, 0.012) && near(reached.across, 0.30, 0.012) &&
                carry.off.distance < 0.012 && carry.off.angle < 1 &&
                carry.slip.A < 0.004 && carry.slip.B < 0.004 && carry.turn.A < 0.6 && carry.turn.B < 0.6 &&
                carry.rest < 0.006 && carry.tilt < 0.3 && carry.touches === 0 && carry.nearestArms > 0.5,
            'The two arms did not carry the bar as planned.', carry);
            results.push({ test: 'Carry together', seconds: carry.seconds, yawDegrees: [reached.yawLeast, reached.yawMost],
                tiltDegrees: reached.tilt, offPlanMillimeters: carry.off.distance * 1000, offPlanDegrees: carry.off.angle,
                slipMillimeters: { A: carry.slip.A * 1000, B: carry.slip.B * 1000 },
                turnDegrees: { A: carry.turn.A, B: carry.turn.B }, restMillimeters: carry.rest * 1000,
                heightMeters: reached.height, acrossMeters: reached.across, nearestArmsMeters: carry.nearestArms });
        }

        // One arm alone: the bar turns in its grip.
        {
            resetFor('one-arm');
            run();
            const task = s.task;
            const tilt = s.objectTilt(s.objects.bar);
            check(task.state === 'FAILED' && task.failure === 'The bar turned in the grip of arm A' &&
                s.arms.A.grasp.turn > s.TURN_LIMIT && tilt > 5 && !s.touched(s.arms.B) &&
                // The other end is still on its stand.
                s.objects.bar.mesh.position.y < L.bar.rest.y + 0.10,
            'One arm alone did not fail as it should.', [task.state, task.failure, s.arms.A.grasp.turn, tilt]);
            results.push({ test: 'One arm alone', failure: task.failure, seconds: task.seconds,
                turnedInGripDegrees: s.arms.A.grasp.turn, barTiltDegrees: tilt });
        }

        // A grip that is too weak: the fingers slide up on the bar, and it stays where it lies.
        {
            resetFor('carry');
            s.setGripForce(5);
            run();
            const task = s.task;
            check(task.state === 'FAILED' && /^Arm [AB] lost the bar$/.test(task.failure) &&
                s.objects.bar.mesh.position.y < L.bar.rest.y + 0.10,
            'A weak grip did not lose the bar.', [task.state, task.failure, s.objects.bar.mesh.position.asArray()]);
            results.push({ test: 'Weak grip', failure: task.failure, seconds: task.seconds });
        }

        // Out of sync: the later arm B follows the plan, the more the bar slips in the grippers.
        {
            const slips = {};
            const outcomes = {};
            for (const late of [0, 0.15, 0.3, 0.45]) {
                resetFor('out-of-sync');
                s.setLag(late);
                run();
                slips[late] = Math.max(s.stats.slip.A, s.stats.slip.B);
                outcomes[late] = s.task.state + (s.task.failure ? ': ' + s.task.failure : '');
            }
            check(outcomes[0] === 'DONE' && outcomes[0.3] === 'DONE' && slips[0] < 0.004 &&
                slips[0.15] > 2 * slips[0] && slips[0.3] > 1.5 * slips[0.15] && slips[0.45] > slips[0.3] &&
                slips[0.3] > 0.012,
            'A late arm did not make the bar slip.', [slips, outcomes]);
            results.push({ test: 'Out of sync', largestSlipMillimeters: Object.fromEntries(Object.entries(slips).map(function (entry) {
                return [entry[0], entry[1] * 1000];
            })), outcomes: outcomes });
        }

        // Pull apart: the grippers are asked to be 60 mm farther apart. The arms cannot give way to
        // each other, so the fingers slide on the bar, by as much as the grippers really part.
        {
            resetFor('pull-apart');
            run();
            const task = s.task;
            const lifted = s.stats.marks.lifted;
            const pulled = s.stats.marks.pulled;
            const slid = pulled.slip.A + pulled.slip.B - lifted.slip.A - lifted.slip.B;
            const parted = pulled.grippers - lifted.grippers;
            // What is left of the 60 mm is what the two arms give under the friction of the fingers.
            const given = 0.06 - parted;
            // The bar is rigid: the fingers have slid along it by what the grippers have parted, and a
            // little across it. The parting is that of the middles of the palms, 0.31 m above the
            // bar. Under the pull the Bullet wrists tilt outward by 1.55 deg, so that the palms part by
            // 30.3 mm and the points where the fingers hold the bar by 12.7 mm; the fingers slide
            // 25.9 mm in all, along the bar and along the fingers. Hence 6 mm here instead of 4 mm.
            check(task.state === 'DONE' && slid > parted - 0.006 && slid < parted + 0.02 && parted > 0.02 && parted < 0.06 &&
                pulled.slip.A > 0.01 && pulled.slip.B > 0.01 && given > 0.005 &&
                pulled.toolError.A > 2 * lifted.toolError.A && pulled.toolError.B > 2 * lifted.toolError.B &&
                s.objectTilt(s.objects.bar) < 0.5,
            'The grippers did not slide on the bar as they were pulled apart.',
            [task.state, task.failure, lifted, pulled, slid, parted]);
            results.push({ test: 'Pull apart', askedMillimeters: 60, partedMillimeters: parted * 1000,
                slidMillimeters: { A: pulled.slip.A * 1000, B: pulled.slip.B * 1000 },
                armsGaveMillimeters: given * 1000,
                toolErrorBeforeMillimeters: { A: lifted.toolError.A * 1000, B: lifted.toolError.B * 1000 },
                toolErrorMillimeters: { A: pulled.toolError.A * 1000, B: pulled.toolError.B * 1000 }, seconds: task.seconds });
        }

        // Two tools sent to the same place: the arms touch, and the program ends.
        {
            resetFor('carry');
            run([{ op: 'tool', label: 'Both tools go to the middle', moves: {
                A: { pose: { position: { x: -0.05, y: 1.6, z: 0.3 }, rotation: M.downZ } },
                B: { pose: { position: { x: 0.05, y: 1.6, z: 0.3 }, rotation: M.downZ } } } }]);
            const touchedArms = [s.task.state, s.task.failure, s.armsTouch.count];
            // A pose that no arm reaches.
            resetFor('carry');
            run([{ op: 'tool', label: 'Arm A reaches too far', moves: {
                A: { pose: { position: { x: -4.4, y: 1.2, z: 0.6 }, rotation: M.downZ } } } }]);
            const task = s.task;
            check(touchedArms[0] === 'FAILED' && touchedArms[1] === 'The arms touched each other' && touchedArms[2] >= 1 &&
                task.state === 'FAILED' && task.failure === 'Arm A cannot reach its pose',
            'A collision of the arms or a pose out of reach was not seen.', [touchedArms, task.state, task.failure]);
            results.push({ test: 'Arms touch, and out of reach', touched: touchedArms[1], outOfReach: task.failure });
        }

        // Pause and single steps.
        {
            resetFor('carry');
            s.task.run(M.programs.carry());
            advance(2);
            s.setPaused(true);
            const ticks = s.physicsTicks;
            const seconds = s.task.seconds;
            s.stepOnce();
            s.stepOnce();
            check(s.paused && !s.world.enabled && s.physicsTicks === ticks + 2 &&
                near(s.task.seconds, seconds + 2 * s.TIME_STEP, 1e-9),
            'A step is not one tick of the physics.', [s.physicsTicks - ticks, s.task.seconds - seconds]);
            // A paused world does not advance with the frames of the display.
            s.advanceFrame(100);
            check(s.physicsTicks === ticks + 2, 'The paused physics advanced with a frame.');
            s.setPaused(false);
            check(s.world.enabled, 'Resume did not start the physics again.');
            results.push({ test: 'Pause and step', passed: true });
        }

        // The physics does not depend on the frame rate of the display.
        {
            const runs = [];
            for (const fps of [30, 60, 144]) {
                s.scenario = 'carry';
                s.setDemo(false);
                s.resetSimulation();
                s.setPhysicsShapes(false);
                s.task.run(M.programs.carry());
                for (let frame = 0; frame < fps * 12; frame++) {
                    s.advanceFrame(1000 / fps);
                }
                runs.push([s.physicsTicks, s.task.index].concat(s.objects.bar.mesh.position.asArray(),
                    s.commandAngles(s.arms.A), s.commandAngles(s.arms.B), [s.arms.A.grasp.slip, s.arms.B.grasp.slip]));
            }
            const frameError = Math.max.apply(null, runs.map(function (row) {
                return Math.max.apply(null, row.map(function (value, index) {
                    return Math.abs(value - runs[0][index]);
                }));
            }));
            check(frameError < 1e-9 && runs[0][1] > 3, 'Physics depends on the render frame rate.', runs);
            results.push({ test: '30 / 60 / 144 FPS', maxDifference: frameError });
        }

        // One loop of the Auto Demo: its eight stages, one after the other.
        {
            const stages = s.SCENARIOS.filter(function (entry) { return entry.demo !== false; });
            s.scenario = 'handover';
            s.setDemo(true);
            s.resetSimulation();
            s.setPhysicsShapes(false);
            const fresh = JSON.stringify(counts());
            const outcomes = [];
            let seconds = 0;
            let nearest = Infinity;
            let touches = 0;
            for (let stage = 0; stage < stages.length; stage++) {
                check(s.scenario === stages[stage].key && s.autoDemo && s.task.state === 'IDLE',
                    'The Auto Demo is not at the stage that it should be at.', [stage, s.scenario, s.task.state]);
                seconds += advance(120, function () { return s.resetPending; });
                outcomes.push(s.task.state + (s.task.failure ? ': ' + s.task.failure : ''));
                nearest = Math.min(nearest, s.stats.nearestArms);
                touches += s.armsTouch.count;
                // The page starts the next stage between two frames.
                s.nextStage();
                s.setPhysicsShapes(false);
            }
            check(JSON.stringify(outcomes) === JSON.stringify(['DONE', 'DONE',
                'FAILED: The bar turned in the grip of arm A', 'DONE', 'DONE', 'DONE', 'DONE', 'DONE']) &&
                s.scenario === 'handover' && s.runs.done === 7 && s.runs.failed === 1 && s.physicsTicks === 0 &&
                JSON.stringify(counts()) === fresh && touches === 0 && nearest > 0.3,
            'The loop of the Auto Demo did not run as it should.', [outcomes, s.scenario, s.runs, seconds, touches, nearest]);
            results.push({ test: 'Auto Demo loop', outcomes: outcomes, loopSeconds: seconds, nearestArmsMeters: nearest });
        }

        // Show Physics Shapes draws every body, and Reset leaves nothing behind.
        {
            resetFor('handover');
            s.setPhysicsShapes(true);
            const bodies = s.world.bodies.length;
            check(s.shapeCount() === bodies && bodies === 29, 'Not every body has a physics shape to draw.',
                [s.shapeCount(), bodies]);
            s.setPhysicsShapes(false);
            check(s.shapeCount() === 0, 'The physics shapes were not hidden.');
            const state = JSON.stringify(counts());
            for (let i = 0; i < 10; i++) {
                s.scenario = s.SCENARIOS[i % s.SCENARIOS.length].key;
                s.resetSimulation();
                s.setPhysicsShapes(i % 2 === 0);
                s.task.run(M.programs[s.scenario]());
                advance(3);
                s.draw();
                s.setPhysicsShapes(false);
                check(JSON.stringify(counts()) === state, 'Reset leaked objects.', [i, state, counts()]);
            }
            s.scenario = 'handover';
            s.setGripForce(12);
            s.setBarMass(6);
            s.setStiffness(900);
            s.setHandPush(1, -8);
            document.getElementById('reset').click();
            check(s.autoDemo && !s.paused && s.physicsTicks === 0 && s.shapesVisible && s.gripForce === 35 &&
                s.barMass === 3 && s.lag === 0 &&
                s.stiffness === 200 && s.yielding.settings.stiffness === 200 && s.handPush.every(function (v) { return v === 0; }) && s.task.state === 'IDLE' && s.runs.done === 0 && s.runs.failed === 0 &&
                near(mass(s.objects.bar), 3, 1e-6) && s.world.enabled &&
                document.getElementById('demo').checked && document.getElementById('shapes').checked &&
                document.getElementById('scenario').value === 'handover' && document.getElementById('grip-force').value === '35',
            'Reset did not restore the initial state.');
            results.push({ test: 'Physics shapes and reset', bodies: bodies, counts: JSON.parse(state) });
        }
        // The arms that give way to forces. A bar that is pushed at one end creeps in the fingers of
        // Bullet by 4 to 5 mm a second, in the plane of the finger pads, whether the arms give way or
        // not, and it creeps when it is turned. Hence more slip than in the other engines: the limits
        // are those of the measured runs with some room.
        results.push.apply(results, runYieldingTests({
            TIME_STEP: s.TIME_STEP, layout: L, motion: M, yieldingLaw: ForceYielding, page: s,
            resetFor: resetFor, run: run, advance: advance, wrist: s.wristReading,
            setLag: s.setLag, setStiffness: s.setStiffness, setBarMass: s.setBarMass, setHandPush: s.setHandPush,
            limits: { hanging: 0.001, push: 0.025, otherStiffness: 0.018, corner: 0.025, late: [0.015, 0.032], lateShare: 0.75 }
        }, check));
        console.table(results);
        return results;
    } finally {
        s.scenario = 'handover';
        s.setDemo(true);
        s.resetSimulation();
        s.startLoop();
    }
}
