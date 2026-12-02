// Run from the three.js + PhysX Pick and Place sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page.
export function runPickAndPlaceTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details ? ' ' + JSON.stringify(details) : ''));
        }
    }
    // Steps the simulation and records how smoothly the arm follows its command.
    function advance(seconds, inspect) {
        const stats = {
            maximumTrackingError: 0,
            maximumCommandRate: 0,
            maximumSlip: 0,
            maximumTilt: 0,
            minimumPlaceClearance: Infinity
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
            if (s.graspState === 'GRASPED') {
                stats.maximumSlip = Math.max(stats.maximumSlip, s.robot.gripper.slipDistance);
                const toolAxis = s.rotate(LeftHanded.Axis.Y, s.toolRotation());
                stats.maximumTilt = Math.max(stats.maximumTilt,
                    Math.acos(Math.min(Math.max(-toolAxis.y, -1), 1)) / s.DEG);
            }
            if (s.task.state === 'DESCEND_AND_PLACE' || s.task.state === 'RELEASE' ||
                s.task.state === 'RETREAT' || s.task.state === 'SUCCESS') {
                const gripperBodies = [s.robot.gripper.palmBody]
                    .concat(s.robot.gripper.fingers.map(function (finger) { return finger.body; }));
                for (const body of gripperBodies) {
                    stats.minimumPlaceClearance = Math.min(stats.minimumPlaceClearance,
                        s.bodyBottom(body) - s.TRAY_HEIGHT);
                }
            }
            if (inspect && inspect() === false) {
                break;
            }
        }
        s.updateReadouts();
        return stats;
    }
    function runScenario(name, seconds, onStep) {
        s.scenario = name;
        s.resetSimulation();
        s.setDemo(true);
        const stats = advance(seconds, function () {
            if (onStep) {
                onStep();
            }
            return s.task.active;
        });
        return Object.assign(stats, {
            state: s.task.state,
            failure: s.task.lastFailure,
            elapsed: s.task.elapsed,
            successes: s.task.successes,
            failures: s.task.failures,
            object: s.robot.gripper.object.position.clone(),
            objectBottom: s.bodyBottom(s.robot.gripper.objectBody),
            objectOnPlace: s.robot.gripper.objectOnPlace,
            objectSpeed: s.bodyVelocity(s.robot.gripper.objectBody).length(),
            grasp: s.graspState,
            contacts: [
                s.robot.gripper.fingers[0].contact,
                s.robot.gripper.fingers[1].contact
            ]
        });
    }
    s.stopLoop();
    try {
        // Every task pose points the gripper straight down above its tray.
        for (const angles of [s.PICK_JOINTS, s.CARRY_PICK_JOINTS, s.CARRY_PLACE_JOINTS,
            s.PRE_PLACE_JOINTS, s.PLACE_JOINTS]) {
            const pose = RobotKinematics.forward(angles);
            const toolAxis = s.rotate(LeftHanded.Axis.Y, pose.rotation);
            check(Math.abs(toolAxis.y + 1) < 1e-6 &&
                Math.abs(Math.hypot(pose.position.x, pose.position.z) - s.TASK_RADIUS) < 1e-6 &&
                angles.every(function (angle, index) {
                    return angle > s.JOINT_SPECS[index].min + 5 && angle < s.JOINT_SPECS[index].max - 5;
                }), 'Task pose is not a vertical grasp inside the joint limits.',
            { angles: angles, toolAxisY: toolAxis.y,
                radius: Math.hypot(pose.position.x, pose.position.z) });
        }
        results.push({ test: 'Vertical task poses', pickJointsDegrees: s.PICK_JOINTS });

        const normal = runScenario('normal', 40);
        check(normal.state === 'SUCCESS' && normal.successes === 1,
            'Normal task did not complete successfully.',
            { state: normal.state, failure: normal.failure });
        const placeDistance = Math.hypot(normal.object.x - s.placeObjectPose.position.x,
            normal.object.z - s.placeObjectPose.position.z);
        check(placeDistance < 0.01 && normal.objectOnPlace &&
            Math.abs(normal.objectBottom - s.TRAY_HEIGHT) < 0.005 &&
            normal.objectSpeed < 0.02 && normal.contacts.every(function (contact) { return !contact; }),
            'Object was not left supported by the place platform.',
            { placeDistance: placeDistance, objectBottom: normal.objectBottom });
        check(normal.minimumPlaceClearance >= 0.02,
            'Gripper came too close to the place tray during placement.', normal);
        check(normal.maximumTrackingError < 0.02 && normal.maximumCommandRate < 80 &&
            normal.maximumSlip < 0.005 && normal.maximumTilt < 2,
            'Arm did not carry the object smoothly with a vertical gripper.', normal);
        results.push({
            test: 'Normal pick and place',
            cycleSeconds: normal.elapsed,
            placeDistanceMeters: placeDistance,
            objectBottomMeters: normal.objectBottom,
            maximumTrackingErrorMeters: normal.maximumTrackingError,
            maximumSlipMeters: normal.maximumSlip,
            maximumTiltDegrees: normal.maximumTilt,
            minimumPlaceClearanceMeters: normal.minimumPlaceClearance,
            graspState: normal.grasp
        });

        // The fingers close on the object with 2 N and hold it while it stands.
        // Nothing works out from the force that this is too little: the arm
        // lifts, the object slips out between the fingers and stays behind.
        const lowForce = runScenario('low-force', 15);
        check(lowForce.state === 'FAIL' && lowForce.failure === 'Grip force was too low' &&
            lowForce.elapsed > 2 && !lowForce.contacts[0] && !lowForce.contacts[1] &&
            lowForce.objectBottom < 0.805 && lowForce.objectSpeed < 0.05,
        'The weak grip did not lose the object in the lift.', lowForce);
        results.push({
            test: 'Low grip force failure',
            failure: lowForce.failure,
            elapsedSeconds: lowForce.elapsed,
            objectBottomMeters: lowForce.objectBottom
        });

        const heavy = runScenario('heavy', 15);
        check(heavy.state === 'FAIL' && heavy.failure === 'Object slipped during lift' &&
            heavy.elapsed > 2 && !heavy.contacts[0] && !heavy.contacts[1] &&
            heavy.objectBottom < 0.805,
        'The heavy object did not slip out in the lift.', heavy);
        check(s.objectMass === 4 && s.robot.gripper.objectBody.actor.getMass() === 4,
            'Heavy scenario did not update physical object mass.');
        results.push({
            test: 'Heavy object failure',
            failure: heavy.failure,
            massKg: s.objectMass
        });

        // With slippery fingers the object physically slides out during the lift.
        const slippery = runScenario('normal', 15, function () {
            if (s.task.state === 'LIFT' && s.fingerFriction !== 0.1) {
                s.fingerFriction = 0.1;
                s.syncGripperControls();
            }
        });
        check(slippery.state === 'FAIL' && slippery.failure === 'Object slipped during lift',
            'Low finger friction did not fail the lift.',
            { state: slippery.state, failure: slippery.failure });
        results.push({ test: 'Low friction slip failure', failure: slippery.failure });

        s.scenario = 'normal';
        s.resetSimulation();
        s.task.pause();
        const before = s.task.elapsed;
        advance(2);
        check(s.task.elapsed === before, 'Paused task advanced its state machine.');
        s.task.step();
        s.world.step();
        check(s.task.elapsed > before, 'Step Task did not advance the paused state machine.');

        // Pausing in the middle of the transfer stops the arm on its path.
        s.resetSimulation();
        s.setDemo(true);
        advance(40, function () {
            return !(s.task.state === 'TRANSFER' && s.motion && s.motion.elapsed > 1.2);
        });
        s.setDemo(false);
        advance(1.5);
        const pausedAngle = s.robot.joints[0].command;
        check(s.task.state === 'TRANSFER' && s.motion !== null && s.toolSpeed < 0.005 &&
            Math.abs(pausedAngle) < s.TASK_YAW - 5,
            'Pausing did not stop the arm in the middle of the transfer.',
            { state: s.task.state, toolSpeed: s.toolSpeed, yaw: pausedAngle });
        s.setDemo(true);
        const resumed = advance(40, function () { return s.task.active; });
        check(s.task.state === 'SUCCESS' && resumed.maximumSlip < 0.005,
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
                    'Pick and Place produced a non-finite state.');
                maxPosition = Math.max(maxPosition, position);
            }
        });
        check(maxPosition < 8, 'Pick and Place state diverged.');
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
            s.gripperOpening === s.GRIPPER_MIN_OPENING && s.motionRate === 1,
        'Reset did not restore task and gripper defaults.');
        results.push({ test: 'Twenty resets', counts: JSON.parse(first) });

        console.table(results);
        return results;
    } finally {
        s.scenario = 'normal';
        s.resetSimulation();
        s.startLoop();
    }
}
