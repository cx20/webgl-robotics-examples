// Run from the Dual Arm Robot sample's browser console; no test framework or build is required.
import { runYieldingTests } from './dual_arm_robot_yielding.js';

export function runDualArmRobotTests() {
    const results = [];
    const L = DualArmLayout;
    const M = CooperativeMotion;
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
        advance(1);
    }
    // Runs a program to its end.
    function run(program, inspect) {
        task.run(program || M.programs[scenario]());
        advance(120, function () {
            if (inspect) {
                inspect();
            }
            return task.done;
        });
    }
    function vector(v) {
        return new BABYLON.Vector3(v.x, v.y, v.z);
    }
    function quaternion(q) {
        return new BABYLON.Quaternion(q.x, q.y, q.z, q.w);
    }
    function turned(q, v) {
        const out = new BABYLON.Vector3();
        v.rotateByQuaternionToRef(quaternion(q), out);
        return out;
    }
    function counts() {
        return [scene.meshes.length, scene.materials.length, scene.transformNodes.length,
            scene.getPhysicsEngine().getBodies().length].concat(havok.HP_GetStatistics()[1]);
    }
    function horizontal(a, b) {
        return Math.hypot(a.x - b.x, a.z - b.z);
    }

    engine.stopRenderLoop();
    try {
        // The cell as numbers, and distances that can be worked out by hand.
        {
            const d = L.segmentDistance;
            const joints = L.planar(1.0, 1.4);
            const up = 1.4 - L.arm.shoulderHeight;
            // The two links end where they were asked to.
            const s = joints.shoulder * DEG;
            const e = joints.elbow * DEG;
            const end = [L.arm.upper * Math.sin(s) + L.arm.forearm * Math.sin(s + e),
                L.arm.upper * Math.cos(s) + L.arm.forearm * Math.cos(s + e)];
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

        // The rotations of the plan are the rotations of Babylon.js.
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
                worst = Math.max(worst, BABYLON.Vector3.Distance(turned(q, BABYLON.Axis.X), vector(ex)),
                    BABYLON.Vector3.Distance(turned(q, BABYLON.Axis.Y), vector(ey)),
                    Math.abs(Math.hypot(q.x, q.y, q.z, q.w) - 1));
            }
            const out = M.outward('B', L.handover.x, L.handover.z);
            check(near(product.x, reference.x, 1e-12) && near(product.y, reference.y, 1e-12) &&
                near(product.z, reference.z, 1e-12) && near(product.w, reference.w, 1e-12) &&
                BABYLON.Vector3.Distance(vector(rotated), expected) < 1e-6 && worst < 1e-6 &&
                // Down means that the tool looks along -Y; from B toward the handover is -X.
                BABYLON.Vector3.Distance(turned(M.downZ, BABYLON.Axis.Y), new BABYLON.Vector3(0, -1, 0)) < 1e-6 &&
                BABYLON.Vector3.Distance(turned(M.downZ, BABYLON.Axis.X), new BABYLON.Vector3(0, 0, 1)) < 1e-6 &&
                BABYLON.Vector3.Distance(turned(out.rotation, BABYLON.Axis.Y), new BABYLON.Vector3(-1, 0, 0)) < 1e-6 &&
                Math.abs(turned(out.rotation, BABYLON.Axis.X).y) < 1e-6,
            'The rotations of the plan are not those of Babylon.js.', [product, reference.asArray(), worst]);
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
            for (const entry of SCENARIOS) {
                const starts = M.startPoses(entry.key);
                const angles = { A: startAngles('A', starts.A), B: startAngles('B', starts.B) };
                let poses = 0;
                const solve = function (key, pose) {
                    const base = { offset: new BABYLON.Vector3(L.bases[key].x, 0, L.bases[key].z),
                        turn: BABYLON.Quaternion.RotationAxis(BABYLON.Axis.Y, L.bases[key].yaw * DEG) };
                    // Along the straight line to the pose, as the arm goes.
                    const fk = RobotKinematics.forward(angles[key]);
                    const from = { position: fk.position.clone(), rotation: fk.rotation.clone() };
                    const target = toBaseFrame(base, { position: vector(pose.position), rotation: quaternion(pose.rotation) });
                    for (let step = 1; step <= 40; step++) {
                        const result = InverseKinematics.solve(angles[key], {
                            position: BABYLON.Vector3.Lerp(from.position, target.position, step / 40),
                            rotation: BABYLON.Quaternion.Slerp(from.rotation, target.rotation, step / 40)
                        }, JOINT_SPECS, Object.assign({}, TRACKING_IK, { maxIterations: 60 }));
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
            const errors = ['A', 'B'].map(function (key) {
                return BABYLON.Vector3.Distance(physicalToolPose(arms[key]).position, vector(starts[key].pose.position));
            });
            const commands = ['A', 'B'].map(function (key) {
                return BABYLON.Vector3.Distance(commandPose(arms[key]).position, vector(starts[key].pose.position));
            });
            const dynamic = [objects.baton, objects.bar].every(function (object) {
                return object.aggregate.body.getMotionType() === BABYLON.PhysicsMotionType.DYNAMIC;
            });
            const constraints = arms.A.constraints.length + arms.B.constraints.length;
            check(errors[0] < 0.012 && errors[1] < 0.012 && commands[0] < 1e-4 && commands[1] < 1e-4 && dynamic &&
                // Each arm: 6 joints, 2 locks and 2 fingers. Nothing joins the baton or the bar to anything.
                constraints === 20 && scene.getPhysicsEngine().getBodies().length === 2 * 11 + 5 + 2 &&
                near(objects.baton.aggregate.body.getMassProperties().mass, 1, 1e-6) &&
                near(objects.bar.aggregate.body.getMassProperties().mass, 3, 1e-6) &&
                armsTouch.count === 0 && near(armDistance(), stats.nearestArms, 0.05),
            'The cell is not as it should be at rest.', [errors, commands, dynamic, constraints,
                scene.getPhysicsEngine().getBodies().length]);
            results.push({ test: 'Cell at rest', toolErrorMillimeters: errors.map(function (e) { return e * 1000; }),
                bodies: scene.getPhysicsEngine().getBodies().length, joints: constraints });
        }

        // The handover: the baton goes from the tray of arm A to the tray of arm B, through the air.
        let handover;
        {
            resetFor('handover');
            let dropAtGive = 0;
            let heightAtBoth = 0;
            run(null, function () {
                if (stats.marks.both && !heightAtBoth) {
                    heightAtBoth = objects.baton.mesh.position.y;
                }
                if (stats.marks.given && !stats.marks.down) {
                    dropAtGive = Math.max(dropAtGive, heightAtBoth - objects.baton.mesh.position.y);
                }
            });
            const baton = objects.baton.mesh.position;
            handover = { state: task.state, failure: task.failure, seconds: task.seconds,
                lowest: stats.lowestBaton - L.trayHeight, bothSeconds: stats.bothSeconds,
                slip: Object.assign({}, stats.slip), turn: Object.assign({}, stats.turn),
                placed: horizontal(baton, L.baton.goal), tilt: objectTilt(objects.baton), bottom: objectBottom(objects.baton),
                dropAtGive: dropAtGive, nearestArms: stats.nearestArms, touches: armsTouch.count,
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
                sinkWhenGivenMillimeters: handover.dropAtGive * 1000, placedMillimeters: handover.placed * 1000,
                toolErrorMillimeters: { A: handover.toolError.A * 1000, B: handover.toolError.B * 1000 },
                nearestArmsMeters: handover.nearestArms });

            // The same program again is the same run.
            resetFor('handover');
            run();
            const again = objects.baton.mesh.position;
            check(near(task.seconds, handover.seconds, 1e-9) && BABYLON.Vector3.Distance(again, vector({
                x: handover.final[0], y: handover.final[1], z: handover.final[2] })) < 1e-6,
            'The handover does not repeat.', [task.seconds, handover.seconds, again.asArray(), handover.final]);
            results.push({ test: 'Repeatable handover', seconds: task.seconds });
        }

        // If arm A lets go without arm B having gripped, the baton falls: nothing else holds it.
        {
            resetFor('handover');
            const program = M.programs.handover().filter(function (step) {
                return !(step.op === 'grip' && step.arms[0] === 'B' && step.close) &&
                    step.what !== 'both hold the baton';
            });
            run(program);
            check(task.state === 'FAILED' && task.failure === 'The baton fell' && objects.baton.mesh.position.y < 0.5,
                'The baton did not fall when nobody held it.', [task.state, task.failure, objects.baton.mesh.position.asArray()]);
            results.push({ test: 'Let go too early', failure: task.failure, seconds: task.seconds });
        }

        // Carrying together: the bar follows its plan, and the grippers do not slip on it.
        let carry;
        {
            resetFor('carry');
            const reached = { yawMost: 0, yawLeast: 0, tilt: 0, height: 0, across: Infinity };
            run(null, function () {
                const bar = objects.bar.mesh;
                const along = turned(bar.rotationQuaternion, BABYLON.Axis.X);
                const yaw = Math.atan2(-along.z, along.x) / DEG;
                reached.yawMost = Math.max(reached.yawMost, yaw);
                reached.yawLeast = Math.min(reached.yawLeast, yaw);
                reached.tilt = Math.max(reached.tilt, objectTilt(objects.bar));
                reached.height = Math.max(reached.height, bar.position.y);
                reached.across = Math.min(reached.across, bar.position.z);
            });
            const bar = objects.bar.mesh.position;
            carry = { state: task.state, failure: task.failure, seconds: task.seconds, reached: reached,
                off: Object.assign({}, stats.barOff), slip: Object.assign({}, stats.slip), turn: Object.assign({}, stats.turn),
                rest: BABYLON.Vector3.Distance(bar, vector(L.bar.rest)), tilt: objectTilt(objects.bar),
                toolError: Object.assign({}, stats.toolError), nearestArms: stats.nearestArms, touches: armsTouch.count };
            check(task.state === 'DONE' && carry.seconds < 30 &&
                near(reached.yawMost, 20, 0.6) && near(reached.yawLeast, -20, 0.6) && near(reached.tilt, 8, 0.6) &&
                near(reached.height, L.bar.rest.y + 0.28, 0.012) && near(reached.across, 0.30, 0.012) &&
                carry.off.distance < 0.012 && carry.off.angle < 1 &&
                carry.slip.A < 0.004 && carry.slip.B < 0.004 && carry.turn.A < 0.6 && carry.turn.B < 0.6 &&
                carry.rest < 0.006 && carry.tilt < 0.3 && carry.touches === 0 && carry.nearestArms > 0.5,
            'The two arms did not carry the bar as planned.', carry);
            results.push({ test: 'Carry together', seconds: carry.seconds, yawDegrees: [reached.yawLeast, reached.yawMost],
                tiltDegrees: reached.tilt, offPlanMillimeters: carry.off.distance * 1000, offPlanDegrees: carry.off.angle,
                slipMillimeters: { A: carry.slip.A * 1000, B: carry.slip.B * 1000 }, restMillimeters: carry.rest * 1000 });
        }

        // One arm alone: the bar turns in its grip.
        {
            resetFor('one-arm');
            run();
            const tilt = objectTilt(objects.bar);
            check(task.state === 'FAILED' && task.failure === 'The bar turned in the grip of arm A' &&
                arms.A.grasp.turn > TURN_LIMIT && tilt > 5 && !touched(arms.B) &&
                // The other end is still on its stand.
                objects.bar.mesh.position.y < L.bar.rest.y + 0.10,
            'One arm alone did not fail as it should.', [task.state, task.failure, arms.A.grasp.turn, tilt]);
            results.push({ test: 'One arm alone', failure: task.failure, seconds: task.seconds,
                turnedInGripDegrees: arms.A.grasp.turn, barTiltDegrees: tilt });
        }

        // A grip that is too weak: the fingers slide up on the bar, and it stays where it lies.
        {
            resetFor('carry');
            setGripForce(5);
            run();
            check(task.state === 'FAILED' && /^Arm [AB] lost the bar$/.test(task.failure) &&
                objects.bar.mesh.position.y < L.bar.rest.y + 0.10,
            'A weak grip did not lose the bar.', [task.state, task.failure, objects.bar.mesh.position.asArray()]);
            results.push({ test: 'Weak grip', failure: task.failure, seconds: task.seconds });
        }

        // Out of sync: the later arm B follows the plan, the more the bar slips in the grippers.
        {
            const slips = {};
            const outcomes = {};
            for (const late of [0, 0.15, 0.3, 0.45]) {
                resetFor('out-of-sync');
                setLag(late);
                run();
                slips[late] = Math.max(stats.slip.A, stats.slip.B);
                outcomes[late] = task.state + (task.failure ? ': ' + task.failure : '');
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
            const lifted = stats.marks.lifted;
            const pulled = stats.marks.pulled;
            const slid = pulled.slip.A + pulled.slip.B - lifted.slip.A - lifted.slip.B;
            const parted = pulled.grippers - lifted.grippers;
            // What is left of the 60 mm is what the two arms give under the friction of the fingers.
            const given = 0.06 - parted;
            // The bar is rigid: the fingers have slid along it by what the grippers have parted, and a
            // little across it.
            check(task.state === 'DONE' && slid > parted - 0.004 && slid < parted + 0.02 && parted > 0.02 && parted < 0.06 &&
                pulled.slip.A > 0.01 && pulled.slip.B > 0.01 && given > 0.005 &&
                pulled.toolError.A > 2 * lifted.toolError.A && pulled.toolError.B > 2 * lifted.toolError.B &&
                objectTilt(objects.bar) < 0.5,
            'The grippers did not slide on the bar as they were pulled apart.', [lifted, pulled, slid, parted]);
            results.push({ test: 'Pull apart', askedMillimeters: 60, partedMillimeters: parted * 1000,
                slidMillimeters: { A: pulled.slip.A * 1000, B: pulled.slip.B * 1000 },
                armsGaveMillimeters: given * 1000,
                toolErrorMillimeters: { A: pulled.toolError.A * 1000, B: pulled.toolError.B * 1000 }, seconds: task.seconds });
        }

        // Two tools sent to the same place: the arms touch, and the program ends.
        {
            resetFor('carry');
            run([{ op: 'tool', label: 'Both tools go to the middle', moves: {
                A: { pose: { position: { x: -0.05, y: 1.6, z: 0.3 }, rotation: M.downZ } },
                B: { pose: { position: { x: 0.05, y: 1.6, z: 0.3 }, rotation: M.downZ } } } }]);
            const touchedArms = [task.state, task.failure, armsTouch.count];
            // A pose that no arm reaches.
            resetFor('carry');
            run([{ op: 'tool', label: 'Arm A reaches too far', moves: {
                A: { pose: { position: { x: -4.4, y: 1.2, z: 0.6 }, rotation: M.downZ } } } }]);
            check(touchedArms[0] === 'FAILED' && touchedArms[1] === 'The arms touched each other' && touchedArms[2] >= 1 &&
                task.state === 'FAILED' && task.failure === 'Arm A cannot reach its pose',
            'A collision of the arms or a pose out of reach was not seen.', [touchedArms, task.state, task.failure]);
            results.push({ test: 'Arms touch, and out of reach', touched: touchedArms[1], outOfReach: task.failure });
        }

        // Pause and single steps.
        {
            resetFor('carry');
            task.run(M.programs.carry());
            advance(2);
            setPaused(true);
            const ticks = physicsTicks;
            const seconds = task.seconds;
            stepOnce();
            stepOnce();
            check(paused && !scene.physicsEnabled && physicsTicks === ticks + 2 && near(task.seconds, seconds + 2 * TIME_STEP, 1e-9),
                'A step is not one tick of the physics.', [physicsTicks - ticks, task.seconds - seconds]);
            setPaused(false);
            check(scene.physicsEnabled, 'Resume did not start the physics again.');
            results.push({ test: 'Pause and step', passed: true });
        }

        // The physics does not depend on the frame rate of the display.
        {
            const runs = [];
            for (const fps of [30, 60, 144]) {
                scenario = 'carry';
                setDemo(false);
                resetSimulation();
                setPhysicsShapes(false);
                task.run(M.programs.carry());
                for (let frame = 0; frame < fps * 12; frame++) {
                    scene._advancePhysicsEngineStep(1000 / fps);
                }
                runs.push([physicsTicks, task.index].concat(objects.bar.mesh.position.asArray(),
                    commandAngles(arms.A), commandAngles(arms.B), [arms.A.grasp.slip, arms.B.grasp.slip]));
            }
            const frameError = Math.max.apply(null, runs.map(function (run) {
                return Math.max.apply(null, run.map(function (value, index) {
                    return Math.abs(value - runs[0][index]);
                }));
            }));
            check(frameError < 1e-9 && runs[0][1] > 3, 'Physics depends on the render frame rate.', runs);
            results.push({ test: '30 / 60 / 144 FPS', maxDifference: frameError });
        }

        // One loop of the Auto Demo: its eight stages, one after the other.
        {
            const stages = SCENARIOS.filter(function (entry) { return entry.demo !== false; });
            scenario = 'handover';
            setDemo(true);
            resetSimulation();
            setPhysicsShapes(false);
            const fresh = JSON.stringify(counts());
            const outcomes = [];
            let seconds = 0;
            let nearest = Infinity;
            let touches = 0;
            for (let stage = 0; stage < stages.length; stage++) {
                check(scenario === stages[stage].key && autoDemo && task.state === 'IDLE',
                    'The Auto Demo is not at the stage that it should be at.', [stage, scenario, task.state]);
                seconds += advance(120, function () { return resetPending; });
                outcomes.push(task.state + (task.failure ? ': ' + task.failure : ''));
                nearest = Math.min(nearest, stats.nearestArms);
                touches += armsTouch.count;
                // The page starts the next stage between two frames.
                nextStage();
                setPhysicsShapes(false);
            }
            check(JSON.stringify(outcomes) === JSON.stringify(['DONE', 'DONE',
                'FAILED: The bar turned in the grip of arm A', 'DONE', 'DONE', 'DONE', 'DONE', 'DONE']) &&
                scenario === 'handover' && runs.done === 7 && runs.failed === 1 && physicsTicks === 0 &&
                JSON.stringify(counts()) === fresh && touches === 0 && nearest > 0.3,
            'The loop of the Auto Demo did not run as it should.', [outcomes, scenario, runs, seconds, touches, nearest]);
            results.push({ test: 'Auto Demo loop', outcomes: outcomes, loopSeconds: seconds, nearestArmsMeters: nearest });
        }

        // Show Physics Shapes draws every body, and Reset leaves nothing behind.
        {
            resetFor('handover');
            setPhysicsShapes(true);
            const bodies = scene.getPhysicsEngine().getBodies().length;
            check(physicsViewer._numBodies === bodies && bodies === 29, 'Not every body has a physics shape to draw.',
                [physicsViewer._numBodies, bodies]);
            setPhysicsShapes(false);
            check(physicsViewer._numBodies === 0, 'The physics shapes were not hidden.');
            const state = JSON.stringify(counts());
            for (let i = 0; i < 10; i++) {
                scenario = SCENARIOS[i % SCENARIOS.length].key;
                resetSimulation();
                setPhysicsShapes(i % 2 === 0);
                task.run(M.programs[scenario]());
                advance(3);
                setPhysicsShapes(false);
                check(JSON.stringify(counts()) === state, 'Reset leaked objects.', [i, state, counts()]);
            }
            scenario = 'handover';
            setGripForce(12);
            setBarMass(6);
            setStiffness(900);
            setHandPush(1, -8);
            document.getElementById('reset').click();
            check(autoDemo && !paused && physicsTicks === 0 && shapesVisible && gripForce === 35 && barMass === 3 && lag === 0 &&
                stiffness === 200 && yielding.settings.stiffness === 200 && handPush.every(function (v) { return v === 0; }) &&
                task.state === 'IDLE' && runs.done === 0 && runs.failed === 0 &&
                near(objects.bar.aggregate.body.getMassProperties().mass, 3, 1e-6) &&
                document.getElementById('demo').checked && document.getElementById('shapes').checked &&
                document.getElementById('scenario').value === 'handover' && document.getElementById('grip-force').value === '35',
            'Reset did not restore the initial state.');
            results.push({ test: 'Physics shapes and reset', bodies: bodies, counts: JSON.parse(state) });
        }
        // The arms that give way to forces.
        results.push.apply(results, runYieldingTests({
            TIME_STEP: TIME_STEP, layout: L, motion: M, yieldingLaw: ForceYielding,
            page: {
                get task() { return task; }, get stats() { return stats; }, get arms() { return arms; },
                get objects() { return objects; }, get yielding() { return yielding; }, get weighing() { return weighing; }
            },
            resetFor: resetFor, run: run, advance: advance, wrist: wristReading,
            setLag: setLag, setStiffness: setStiffness, setBarMass: setBarMass, setHandPush: setHandPush
        }, check));
        console.table(results);
        return results;
    } finally {
        scenario = 'handover';
        setDemo(true);
        resetSimulation();
        engine.runRenderLoop(function () { scene.render(); });
    }
}
