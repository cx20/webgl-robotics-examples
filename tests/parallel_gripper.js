// Run from the Parallel Gripper sample's browser console; no test framework or build is required.
export function runParallelGripperTests() {
    const results = [];
    function check(condition, message) {
        if (!condition) {
            throw new Error(message);
        }
    }
    function advance(seconds, inspect) {
        for (let i = 0; i < Math.round(seconds / TIME_STEP); i++) {
            scene._advancePhysicsEngineStep(TIME_STEP * 1000);
            if (inspect) {
                inspect();
            }
        }
        updateReadouts();
    }
    function resetForTest() {
        resetSimulation();
        setDemo(false);
        setPhysicsShapes(false);
        document.getElementById('continuous').checked = false;
        gripperOpening = GRIPPER_MIN_OPENING;
        gripForce = 35;
        fingerFriction = 1;
        objectMass = 1;
        syncGripperControls();
    }
    engine.stopRenderLoop();
    try {
        resetForTest();
        const initialOpening = getGripperOpening();
        check(Math.abs(initialOpening - GRIPPER_INITIAL_OPENING) < 0.01,
            'Fingers did not start at the configured opening.');
        check(robot.gripper.fingers.length === 2 &&
            robot.gripper.fingers.every(function (finger) {
                return finger.constraint.getAxisMotorType(BABYLON.PhysicsConstraintAxis.LINEAR_X) ===
                    BABYLON.PhysicsConstraintMotorType.VELOCITY;
            }), 'Finger constraints are not linear velocity-motor axes.');
        results.push({ test: 'Two physical slider fingers', initialOpeningMeters: initialOpening });

        gripperOpening = GRIPPER_MAX_OPENING;
        syncGripperControls();
        advance(4);
        check(getGripperOpening() > GRIPPER_MAX_OPENING - 0.015,
            'Fingers did not open symmetrically to the requested width.');
        const openPositions = robot.gripper.fingers.map(function (finger) {
            const axis = rotate(BABYLON.Axis.X, robot.gripper.palm.rotationQuaternion).normalize();
            return finger.mesh.position.subtract(robot.gripper.palm.position).dot(axis);
        });
        check(Math.abs(openPositions[0] + openPositions[1]) < 0.015,
            'Open gripper fingers were not symmetric.');
        results.push({ test: 'Symmetric open control', positionsMeters: openPositions });

        resetForTest();
        advance(6);
        check(robot.gripper.fingers[0].contact && robot.gripper.fingers[1].contact,
            'Strong grip did not establish both object contacts.');
        check(graspState === 'GRASPED', 'Strong grip was not classified as GRASPED.');
        const heldY = robot.gripper.object.position.y;
        results.push({ test: 'Strong grasp', contacts: true, objectHeightMeters: heldY });

        gripForce = 0;
        syncGripperControls();
        advance(6);
        check(graspState === 'SLIPPING' || graspState === 'DROPPED',
            'Reducing grip force did not produce slip or drop state.');
        check(robot.gripperState.slipDistance > 0.05,
            'Object slip distance did not increase at zero force.');
        results.push({
            test: 'Grip force release',
            state: graspState,
            slipMeters: robot.gripperState.slipDistance
        });

        resetForTest();
        fingerFriction = 0.2;
        syncGripperControls();
        advance(5);
        const lowFrictionSlip = robot.gripperState.slipDistance;
        resetForTest();
        fingerFriction = 1.4;
        syncGripperControls();
        advance(5);
        const highFrictionSlip = robot.gripperState.slipDistance;
        check(lowFrictionSlip >= highFrictionSlip - 0.01,
            'Higher friction did not reduce or preserve the slip distance.');
        results.push({
            test: 'Finger friction',
            lowFrictionSlipMeters: lowFrictionSlip,
            highFrictionSlipMeters: highFrictionSlip
        });

        resetForTest();
        objectMass = 4;
        syncGripperControls();
        check(robot.gripper.objectAggregate.body.getMassProperties().mass === 4,
            'Object mass did not update the physical rigid body.');
        advance(5);
        check(Number.isFinite(robot.gripper.object.position.y),
            'Heavy object produced a non-finite state.');
        results.push({ test: 'Object mass', massKg: 4 });

        resetForTest();
        setDemo(true);
        let maxOpening = 0;
        let minOpening = Infinity;
        let maxPosition = 0;
        advance(600, function () {
            const opening = getGripperOpening();
            maxOpening = Math.max(maxOpening, opening);
            minOpening = Math.min(minOpening, opening);
            for (const aggregate of robot.aggregates) {
                const position = aggregate.transformNode.position.length();
                check(Number.isFinite(position), 'Auto Demo produced a non-finite body position.');
                maxPosition = Math.max(maxPosition, position);
            }
        });
        check(maxOpening <= GRIPPER_MAX_OPENING + 0.06 &&
            minOpening >= GRIPPER_MIN_OPENING - 0.06,
        'Finger constraints exceeded their travel range.');
        check(maxPosition < 8, 'Gripper Auto Demo diverged.');
        results.push({
            test: 'Ten simulated minutes',
            minimumOpeningMeters: minOpening,
            maximumOpeningMeters: maxOpening,
            maximumPositionMeters: maxPosition
        });

        for (let index = 0; index < 20; index++) {
            resetForTest();
        }
        resetSimulation();
        check(scene.getPhysicsEngine().getBodies().length === 13 && scene.meshes.length === 29,
            'Reset leaked gripper or object bodies/meshes.');
        check(autoDemo && document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            objectMass === 1 && gripForce === 35 && fingerFriction === 1,
        'Reset did not restore default gripper controls.');
        results.push({ test: 'Twenty resets', passed: true });
        console.table(results);
        return results;
    } finally {
        resetSimulation();
        engine.runRenderLoop(function () { scene.render(); });
    }
}
