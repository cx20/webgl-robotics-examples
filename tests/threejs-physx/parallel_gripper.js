// Run from the three.js + PhysX Parallel Gripper sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page.
export function runParallelGripperTests() {
    const s = window.sample;
    const results = [];
    const restHeight = s.PEDESTAL_HEIGHT + s.OBJECT_HEIGHT / 2;
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details ? ' ' + JSON.stringify(details) : ''));
        }
    }
    // Steps the simulation and records how smoothly the arm follows its command.
    function advance(seconds, inspect) {
        const stats = { maximumTrackingError: 0, maximumCommandRate: 0, minimumObjectHeight: Infinity };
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
            stats.minimumObjectHeight = Math.min(
                stats.minimumObjectHeight, s.robot.gripper.object.position.y);
            if (inspect && inspect() === false) {
                break;
            }
        }
        s.updateReadouts();
        return stats;
    }
    function resetForTest() {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
        document.getElementById('continuous').checked = false;
        s.gripperOpening = s.GRIPPER_MIN_OPENING;
        s.gripForce = 35;
        s.fingerFriction = 1;
        s.objectMass = 1;
        s.syncGripperControls();
    }
    // Manual arm move to one of the demo poses, run until it has finished.
    function moveTo(angles, linear) {
        if (linear) {
            s.startLinearMove(RobotKinematics.forward(angles), s.LINEAR_SPEED, false);
        } else {
            s.startJointMove(angles, false);
        }
        const stats = advance(10, function () { return s.motion !== null; });
        advance(0.5);
        return stats;
    }
    function fingerCentre() {
        const offsets = s.fingerOffsets();
        return (offsets[0] + offsets[1]) / 2;
    }
    s.stopLoop();
    try {
        resetForTest();
        const initialOpening = s.getGripperOpening();
        check(Math.abs(initialOpening - s.GRIPPER_INITIAL_OPENING) < 0.01,
            'Fingers did not start at the configured opening.');
        check(s.robot.gripper.fingers.length === 2 &&
            s.robot.gripper.fingers.every(function (finger) {
                return finger.record.prismatic && finger.record.drive.stiffness === 0;
            }), 'Finger joints are not prismatic joints with a velocity drive.');
        results.push({ test: 'Two physical slider fingers', initialOpeningMeters: initialOpening });

        s.gripperOpening = s.GRIPPER_MAX_OPENING;
        s.syncGripperControls();
        advance(4);
        const openPositions = s.fingerOffsets();
        check(s.getGripperOpening() > s.GRIPPER_MAX_OPENING - 0.005,
            'Fingers did not open to the requested width.');
        check(Math.abs(openPositions[0] + openPositions[1]) < 0.004,
            'Open gripper fingers were not symmetric.', openPositions);
        check(s.graspState === 'OPEN' &&
            Math.abs(s.robot.gripper.object.position.y - restHeight) < 0.003,
            'Opening the gripper disturbed the object on the pedestal.');
        results.push({ test: 'Symmetric open control', positionsMeters: openPositions });

        resetForTest();
        advance(2.5);
        check(s.robot.gripper.fingers[0].contact && s.robot.gripper.fingers[1].contact,
            'Strong grip did not establish both object contacts.');
        check(s.graspState === 'GRASPED', 'Strong grip was not classified as GRASPED.');
        const lift = moveTo(s.LIFT_JOINTS, true);
        moveTo(s.SWING_JOINTS, false);
        const liftedHeight = s.robot.gripper.object.position.y;
        check(s.graspState === 'GRASPED' &&
            Math.abs(liftedHeight - restHeight - s.LIFT_HEIGHT) < 0.01 &&
            s.robot.gripper.slipDistance < 0.003 && Math.abs(fingerCentre()) < 0.003,
            'Strong grip did not hold the object centred while the arm moved.',
            { state: s.graspState, height: liftedHeight, slip: s.robot.gripper.slipDistance,
                centre: fingerCentre() });
        check(lift.maximumTrackingError < 0.02 && lift.maximumCommandRate < 80,
            'Arm did not lift the object smoothly.', lift);
        results.push({
            test: 'Strong grasp and lift',
            objectHeightMeters: liftedHeight,
            slipMeters: s.robot.gripper.slipDistance,
            maximumTrackingErrorMeters: lift.maximumTrackingError
        });

        // With no grip force the object slides down the fingers onto the pedestal.
        moveTo(s.LIFT_JOINTS, false);
        moveTo(s.HOVER_JOINTS, true);
        s.gripForce = 0;
        s.syncGripperControls();
        advance(2);
        check(s.graspState === 'SLIPPING' || s.graspState === 'DROPPED',
            'Reducing grip force did not produce slip or drop state.', { state: s.graspState });
        check(Math.abs(s.robot.gripper.slipDistance - s.HOVER_HEIGHT) < 0.01 &&
            Math.abs(s.robot.gripper.object.position.y - restHeight) < 0.005,
            'Object did not slide down the fingers onto the pedestal at zero force.',
            { slip: s.robot.gripper.slipDistance, height: s.robot.gripper.object.position.y });
        results.push({
            test: 'Grip force release',
            state: s.graspState,
            slipMeters: s.robot.gripper.slipDistance
        });

        // The same weak grip holds with grippy fingers and slips with slippery ones.
        function slipAtHover(friction) {
            resetForTest();
            advance(2.5);
            moveTo(s.HOVER_JOINTS, true);
            s.fingerFriction = friction;
            s.gripForce = 8;
            s.syncGripperControls();
            advance(3);
            return s.robot.gripper.slipDistance;
        }
        const highFrictionSlip = slipAtHover(1.4);
        const lowFrictionSlip = slipAtHover(0.2);
        check(highFrictionSlip < 0.005 && lowFrictionSlip > 0.04,
            'Finger friction did not decide whether an 8 N grip holds the object.',
            { highFrictionSlip: highFrictionSlip, lowFrictionSlip: lowFrictionSlip });
        results.push({
            test: 'Finger friction',
            lowFrictionSlipMeters: lowFrictionSlip,
            highFrictionSlipMeters: highFrictionSlip
        });

        resetForTest();
        s.objectMass = 4;
        s.syncGripperControls();
        check(s.robot.gripper.objectBody.actor.getMass() === 4,
            'Object mass did not update the physical rigid body.');
        advance(2.5);
        moveTo(s.LIFT_JOINTS, true);
        check(s.graspState === 'GRASPED' && s.robot.gripper.slipDistance < 0.005 &&
            Math.abs(s.robot.gripper.object.position.y - restHeight - s.LIFT_HEIGHT) < 0.015,
            'A 35 N grip did not lift the 4 kg object.',
            { state: s.graspState, slip: s.robot.gripper.slipDistance });
        results.push({ test: 'Object mass', massKg: 4, slipMeters: s.robot.gripper.slipDistance });

        // Two full Auto Demo cycles: every stage shows its state and the object
        // ends each cycle back on the pedestal.
        s.resetSimulation();
        const seen = [0, 1, 2, 3, 4].map(function () { return {}; });
        const stageSlip = [0, 0, 0, 0, 0];
        const stageHeight = [0, 0, 0, 0, 0];
        const demo = advance(80, function () {
            const stage = s.GRIPPER_STAGES.indexOf(document.getElementById('demo-stage').textContent);
            seen[stage][s.graspState] = true;
            stageSlip[stage] = Math.max(stageSlip[stage], s.robot.gripper.slipDistance);
            stageHeight[stage] = Math.max(stageHeight[stage], s.robot.gripper.object.position.y);
            return s.demoCycles < 2;
        });
        check(s.demoCycles === 2, 'Auto Demo did not complete two cycles.');
        check(seen[0].GRASPED && seen[1].GRASPED && !seen[1].DROPPED &&
            stageHeight[1] > restHeight + s.LIFT_HEIGHT - 0.01 &&
            seen[2].SLIPPING && seen[2].DROPPED && seen[3].GRASPED &&
            stageHeight[3] > restHeight + s.LIFT_HEIGHT - s.HOVER_HEIGHT - 0.02 && seen[4].OPEN,
            'Auto Demo stages did not show grasp, lift, slip, recovery and release.',
            { seen: seen, stageSlip: stageSlip, stageHeight: stageHeight });
        check(Math.abs(stageSlip[2] - s.HOVER_HEIGHT) < 0.01,
            'Weak grip did not let the object slide down to the pedestal.', stageSlip);
        check(demo.maximumTrackingError < 0.02 && demo.maximumCommandRate < 80 &&
            demo.minimumObjectHeight > restHeight - 0.005,
            'Auto Demo did not move smoothly or dropped the object off the pedestal.', demo);
        advance(1);
        const home = RobotKinematics.forward(s.GRASP_JOINTS).position;
        check(Math.hypot(s.robot.gripper.object.position.x - home.x,
            s.robot.gripper.object.position.z - home.z) < 0.01 &&
            Math.abs(s.robot.gripper.object.position.y - restHeight) < 0.003,
            'Object did not return to the pedestal after the Auto Demo cycles.');
        results.push({
            test: 'Auto Demo cycles',
            cycles: s.demoCycles,
            cycleSeconds: s.demoTime / s.demoCycles,
            weakGripSlipMeters: stageSlip[2],
            maximumTrackingErrorMeters: demo.maximumTrackingError
        });

        // Switching Auto Demo off stops the arm; switching it on again puts the
        // held object back on the pedestal before the loop restarts.
        s.resetSimulation();
        advance(60, function () {
            return !(s.motion && !s.motion.linear && s.motion.elapsed > 0.5);
        });
        s.setDemo(false);
        advance(1.5);
        check(s.motion !== null && s.toolSpeed < 0.005 && s.graspState === 'GRASPED',
            'Switching Auto Demo off did not stop the arm with the object held.',
            { toolSpeed: s.toolSpeed, state: s.graspState });
        s.setDemo(true);
        const restarted = advance(60, function () { return s.demoCycles < 1; });
        check(s.demoCycles === 1 && restarted.minimumObjectHeight > restHeight - 0.005,
            'Auto Demo did not restart cleanly after being switched off.', restarted);
        results.push({ test: 'Auto Demo off and on', passed: true });

        resetForTest();
        s.setDemo(true);
        let maxOpening = 0;
        let minOpening = Infinity;
        let maxPosition = 0;
        const longRun = advance(600, function () {
            const opening = s.getGripperOpening();
            maxOpening = Math.max(maxOpening, opening);
            minOpening = Math.min(minOpening, opening);
            for (const body of s.robot.bodies) {
                const pose = body.actor.getGlobalPose().p;
                const position = Math.hypot(pose.x, pose.y, pose.z);
                check(Number.isFinite(position), 'Auto Demo produced a non-finite body position.');
                maxPosition = Math.max(maxPosition, position);
            }
        });
        check(maxOpening <= s.GRIPPER_MAX_OPENING + 0.01 &&
            minOpening >= s.GRIPPER_MIN_OPENING - 0.01,
        'Finger constraints exceeded their travel range.');
        check(maxPosition < 8, 'Gripper Auto Demo diverged.');
        check(s.demoCycles >= 25 && longRun.minimumObjectHeight > restHeight - 0.005,
            'Auto Demo did not keep cycling with the object on the pedestal.',
            { cycles: s.demoCycles, minimumObjectHeight: longRun.minimumObjectHeight });
        results.push({
            test: 'Ten simulated minutes',
            cycles: s.demoCycles,
            minimumOpeningMeters: minOpening,
            maximumOpeningMeters: maxOpening,
            maximumPositionMeters: maxPosition
        });

        s.resetSimulation();
        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 20; index++) {
            resetForTest();
        }
        s.resetSimulation();
        check(JSON.stringify(s.counts()) === first, 'Reset leaked gripper or object shapes or meshes.',
            [first, s.counts()]);
        check(s.autoDemo && document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            s.objectMass === 1 && s.gripForce === 35 && s.fingerFriction === 1 && s.demoCycles === 0,
        'Reset did not restore default gripper controls.');
        results.push({ test: 'Twenty resets', counts: JSON.parse(first) });

        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
