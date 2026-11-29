// Run from the three.js + PhysX Vacuum Gripper sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page.
export function runVacuumGripperTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details ? ' ' + JSON.stringify(details) : ''));
        }
    }
    function toolTilt(rotation) {
        const toolAxis = s.rotate(LeftHanded.Axis.Y, rotation);
        return Math.acos(Math.min(Math.max(-toolAxis.y, -1), 1)) / s.DEG;
    }
    // Steps the simulation and records how smoothly the arm carries the payload.
    function advance(seconds, inspect) {
        const stats = {
            maximumTrackingError: 0,
            maximumCommandRate: 0,
            maximumLateralSlip: 0,
            maximumPayloadTilt: 0,
            minimumCupClearance: Infinity
        };
        let previous = s.commandAngles();
        for (let i = 0; i < Math.round(seconds / s.TIME_STEP); i++) {
            s.world.step();
            const command = s.commandAngles();
            stats.maximumCommandRate = Math.max(stats.maximumCommandRate, Math.max.apply(null,
                command.map(function (angle, index) {
                    return Math.abs(angle - previous[index]) / s.TIME_STEP;
                })));
            previous = command;
            stats.maximumTrackingError = Math.max(stats.maximumTrackingError,
                LeftHanded.Vector3.Distance(
                    s.physicalToolPosition(), RobotKinematics.forward(command).position));
            const metrics = s.getVacuumMetrics();
            if (metrics.attached) {
                stats.maximumLateralSlip = Math.max(stats.maximumLateralSlip, metrics.lateral);
                stats.maximumPayloadTilt = Math.max(
                    stats.maximumPayloadTilt, metrics.alignment / s.DEG);
            }
            if (['DESCEND', 'VACUUM_OFF', 'RETREAT', 'SUCCESS'].includes(s.task.state)) {
                stats.minimumCupClearance = Math.min(stats.minimumCupClearance,
                    s.bodyBottom(s.robot.vacuum.cupBody) - s.TRAY_HEIGHT);
            }
            if (inspect && inspect() === false) {
                break;
            }
        }
        s.updateReadouts();
        return stats;
    }
    function runScenario(name, seconds) {
        s.scenario = name;
        s.resetSimulation();
        s.setDemo(true);
        const stats = advance(seconds, function () { return s.task.active; });
        const object = s.robot.vacuum.object;
        return Object.assign(stats, {
            state: s.task.state,
            failure: s.task.lastFailure,
            elapsed: s.task.elapsed,
            successes: s.task.successes,
            failures: s.task.failures,
            object: object.position.clone(),
            objectBottom: s.bodyBottom(s.robot.vacuum.objectBody),
            objectOnPlace: s.robot.vacuum.objectOnPlace,
            objectSpeed: s.bodyVelocity(s.robot.vacuum.objectBody).length(),
            cupContact: s.cupContact,
            suction: s.robot.vacuumState.state,
            maxForce: s.robot.vacuumState.maxForce,
            weight: s.robot.vacuumState.weight
        });
    }
    s.stopLoop();
    try {
        // Every task pose points the cup straight down above its tray.
        for (const angles of [s.PICK_JOINTS, s.CARRY_PICK_JOINTS, s.CARRY_PLACE_JOINTS, s.PLACE_JOINTS]) {
            const pose = RobotKinematics.forward(angles);
            check(toolTilt(pose.rotation) < 0.001 &&
                Math.abs(Math.hypot(pose.position.x, pose.position.z) - s.TASK_RADIUS) < 1e-6 &&
                angles.every(function (angle, index) {
                    return angle > s.JOINT_SPECS[index].min + 5 && angle < s.JOINT_SPECS[index].max - 5;
                }), 'Task pose is not a vertical cup inside the joint limits.', angles);
        }
        const offAnglePose = RobotKinematics.forward(s.OFF_ANGLE_PICK_JOINTS);
        check(Math.abs(toolTilt(offAnglePose.rotation) - s.OFF_ANGLE_TILT) < 0.001,
            'Off-angle pose does not tilt the cup by the configured angle.');
        results.push({ test: 'Task poses', pickJointsDegrees: s.PICK_JOINTS });

        const normal = runScenario('normal', 40);
        check(normal.state === 'SUCCESS' && normal.successes === 1,
            'Normal Vacuum Gripper task did not complete successfully.',
            { state: normal.state, failure: normal.failure });
        const placeDistance = Math.hypot(normal.object.x - s.placeObjectPose.position.x,
            normal.object.z - s.placeObjectPose.position.z);
        check(placeDistance < 0.01 && normal.objectOnPlace &&
            Math.abs(normal.objectBottom - s.TRAY_HEIGHT) < 0.005 &&
            normal.objectSpeed < 0.02 && !normal.cupContact && normal.suction === 'PLACED',
            'Object was not released and left supported by the place platform.',
            { placeDistance: placeDistance, objectBottom: normal.objectBottom });
        check(normal.minimumCupClearance >= s.OBJECT_HEIGHT - 0.01,
            'Vacuum cup pressed the object into the Place tray during release.', normal);
        check(normal.maximumTrackingError < 0.02 && normal.maximumCommandRate < 80 &&
            normal.maximumLateralSlip < 0.005 && normal.maximumPayloadTilt < 2,
            'Arm did not carry the payload smoothly under the cup.', normal);
        const theoreticalForce = s.vacuumPressureKPa * 1000 *
            Math.PI * Math.pow(s.CUP_DIAMETER / 2, 2) * s.effectiveEfficiency;
        check(Math.abs(theoreticalForce - normal.maxForce) < 0.01,
            'Theoretical suction force did not match pressure, area and efficiency.');
        results.push({
            test: 'Normal vacuum pick and place',
            cycleSeconds: normal.elapsed,
            placeDistanceMeters: placeDistance,
            maximumTrackingErrorMeters: normal.maximumTrackingError,
            maximumLateralSlipMeters: normal.maximumLateralSlip,
            maximumPayloadTiltDegrees: normal.maximumPayloadTilt,
            maxSuctionForceNewtons: normal.maxForce,
            payloadWeightNewtons: normal.weight,
            suctionState: normal.suction
        });

        const lowPressure = runScenario('low-pressure', 15);
        check(lowPressure.state === 'FAIL' &&
            lowPressure.failure === 'Insufficient suction force',
            'Low-pressure scenario did not fail at the suction capacity check.');
        results.push({
            test: 'Low pressure failure',
            failure: lowPressure.failure,
            maxSuctionForceNewtons: lowPressure.maxForce,
            payloadWeightNewtons: lowPressure.weight
        });

        const heavy = runScenario('heavy', 15);
        check(heavy.state === 'FAIL' && heavy.failure === 'Insufficient suction force',
            'Heavy object did not exceed the suction capacity.');
        check(s.objectMass === 4 && s.robot.vacuum.objectBody.actor.getMass() === 4,
            'Heavy scenario did not update physical object mass.');
        results.push({
            test: 'Heavy object failure',
            failure: heavy.failure,
            massKg: s.objectMass
        });

        const leaky = runScenario('leaky', 20);
        check(leaky.state === 'FAIL' &&
            leaky.failure === 'Vacuum leak released the payload',
            'Developing leak did not release the payload.');
        results.push({
            test: 'Developing leak failure',
            failure: leaky.failure,
            elapsedSeconds: leaky.elapsed
        });

        // The tilted cup touches the object without sealing and without moving it.
        const offAngle = runScenario('off-angle', 15);
        check(offAngle.state === 'FAIL' && offAngle.failure === 'No usable vacuum seal',
            'Off-angle approach did not fail seal validation.');
        check(offAngle.cupContact &&
            LeftHanded.Vector3.Distance(offAngle.object, s.pickObjectPose.position) < 0.002,
            'Off-angle cup did not rest on the object without disturbing it.',
            { cupContact: offAngle.cupContact, object: offAngle.object.asArray() });
        results.push({
            test: 'Off-angle seal failure',
            failure: offAngle.failure,
            elapsedSeconds: offAngle.elapsed
        });

        s.scenario = 'normal';
        s.resetSimulation();
        s.task.pause();
        const before = s.task.elapsed;
        advance(2);
        check(s.task.elapsed === before, 'Paused task advanced its state machine.');
        s.task.step();
        s.world.step();
        check(s.task.elapsed > before, 'Step Task did not advance the paused state machine.');

        // Pausing in the middle of the transfer stops the arm without shaking
        // the payload off the cup.
        s.resetSimulation();
        s.setDemo(true);
        advance(40, function () {
            return !(s.task.state === 'TRANSFER' && s.motion && s.motion.elapsed > 1.2);
        });
        s.setDemo(false);
        const paused = advance(2);
        const pausedAngle = s.robot.joints[0].command;
        check(s.task.state === 'TRANSFER' && s.motion !== null && s.toolSpeed < 0.005 &&
            Math.abs(pausedAngle) < s.TASK_YAW - 5 && paused.maximumPayloadTilt < 5 &&
            s.getVacuumMetrics().attached,
            'Pausing did not stop the arm in the middle of the transfer.',
            { state: s.task.state, toolSpeed: s.toolSpeed, yaw: pausedAngle, stats: paused });
        s.setDemo(true);
        const resumed = advance(40, function () { return s.task.active; });
        check(s.task.state === 'SUCCESS' && resumed.maximumPayloadTilt < 5,
            'Task did not resume and finish after a pause.',
            { state: s.task.state, failure: s.task.lastFailure });
        results.push({ test: 'Pause, step and resume controls', passed: true });

        // A manual target is reached with a smooth joint move.
        s.resetSimulation();
        s.applyPose('ready');
        const manual = advance(6);
        check(s.robot.joints.every(function (joint, index) {
            return Math.abs(s.getJointAngle(joint) - s.POSES.ready[index]) < 0.5;
        }) && manual.maximumCommandRate < 80 && s.toolSpeed < 0.005,
        'Manual pose preset was not reached smoothly.', manual);
        results.push({ test: 'Manual pose preset', passed: true });

        s.scenario = 'normal';
        s.resetSimulation();
        s.setDemo(true);
        let maxPosition = 0;
        advance(600, function () {
            for (const body of s.robot.bodies) {
                const pose = body.actor.getGlobalPose().p;
                const position = Math.hypot(pose.x, pose.y, pose.z);
                const turn = body.dynamic ? body.actor.getAngularVelocity() : { x: 0, y: 0, z: 0 };
                const speed = Math.hypot(turn.x, turn.y, turn.z);
                check(Number.isFinite(position) && Number.isFinite(speed),
                    'Vacuum Gripper produced a non-finite state.');
                maxPosition = Math.max(maxPosition, position);
            }
        });
        check(maxPosition < 8, 'Vacuum Gripper state diverged.');
        results.push({ test: 'Ten simulated minutes', maximumPositionMeters: maxPosition });

        s.scenario = 'normal';
        s.resetSimulation();
        const first = JSON.stringify(s.counts());
        for (let i = 0; i < 20; i++) {
            s.resetSimulation();
            s.setDemo(false);
        }
        s.scenario = 'normal';
        s.resetSimulation();
        check(JSON.stringify(s.counts()) === first, 'Reset leaked task shapes or meshes.', [first, s.counts()]);
        check(s.task.state === 'HOME' && s.task.successes === 0 && s.task.failures === 0 &&
            document.getElementById('demo').checked &&
            !s.vacuumEnabled && document.getElementById('shapes').checked && s.motionRate === 1,
            'Reset did not restore task and vacuum defaults.');
        results.push({ test: 'Twenty resets', counts: JSON.parse(first) });

        console.table(results);
        return results;
    } finally {
        s.scenario = 'normal';
        s.resetSimulation();
        s.startLoop();
    }
}
