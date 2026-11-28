// Run from the Pick and Place sample's browser console; no test framework or build is required.
export function runPickAndPlaceTests() {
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
    function runScenario(name, seconds) {
        scenario = name;
        resetSimulation();
        setDemo(true);
        let minimumPlaceClearance = Infinity;
        for (let i = 0; i < seconds * 120 && task.active; i++) {
            scene._advancePhysicsEngineStep(TIME_STEP * 1000);
            if (task.state === 'DESCEND_AND_PLACE' || task.state === 'RELEASE' ||
                task.state === 'RETREAT' || task.state === 'SUCCESS') {
                robot.gripper.palm.computeWorldMatrix(true);
                const placeTop = placeObjectPose.position.y - 0.12;
                const gripperMeshes = [robot.gripper.palm]
                    .concat(robot.gripper.fingers.map(function (finger) { return finger.mesh; }));
                for (const mesh of gripperMeshes) {
                    mesh.computeWorldMatrix(true);
                    minimumPlaceClearance = Math.min(
                        minimumPlaceClearance,
                        mesh.getBoundingInfo().boundingBox.minimumWorld.y - placeTop);
                }
            }
        }
        updateReadouts();
        robot.gripper.object.computeWorldMatrix(true);
        return {
            state: task.state,
            failure: task.lastFailure,
            elapsed: task.elapsed,
            successes: task.successes,
            failures: task.failures,
            object: robot.gripper.object.position.clone(),
            objectBottom: robot.gripper.object.getBoundingInfo().boundingBox.minimumWorld.y,
            objectOnPlace: robot.gripper.objectOnPlace,
            objectSpeed: robot.gripper.objectAggregate.body.getLinearVelocity().length(),
            grasp: graspState,
            contacts: [
                robot.gripper.fingers[0].contact,
                robot.gripper.fingers[1].contact
            ],
            minimumPlaceClearance: minimumPlaceClearance
        };
    }
    engine.stopRenderLoop();
    try {
        const normal = runScenario('normal', 35);
        check(normal.state === 'SUCCESS' && normal.successes === 1,
            'Normal task did not complete successfully.');
        const placeDistance = BABYLON.Vector2.Distance(
            new BABYLON.Vector2(normal.object.x, normal.object.z),
            new BABYLON.Vector2(placeObjectPose.position.x, placeObjectPose.position.z));
        check(placeDistance < 0.20 && normal.objectOnPlace &&
            Math.abs(normal.objectBottom - (placeObjectPose.position.y - 0.12)) < 0.03 &&
            normal.objectSpeed < 0.12 && normal.contacts.every(function (contact) { return !contact; }),
            'Object was not left supported by the place platform.');
        check(normal.minimumPlaceClearance >= -0.02,
            'Gripper penetrated the place tray during placement.');
        results.push({
            test: 'Normal pick and place',
            cycleSeconds: normal.elapsed,
            placeDistanceMeters: placeDistance,
            objectHeightMeters: normal.object.y,
            objectBottomMeters: normal.objectBottom,
            trayContact: normal.objectOnPlace,
            graspState: normal.grasp
        });

        const lowForce = runScenario('low-force', 15);
        check(lowForce.state === 'FAIL' && lowForce.failure === 'Object was not grasped',
            'Low-force scenario did not fail at grasp verification.');
        results.push({
            test: 'Low grip force failure',
            failure: lowForce.failure,
            elapsedSeconds: lowForce.elapsed
        });

        const heavy = runScenario('heavy', 15);
        check(heavy.state === 'FAIL' && heavy.failure === 'Object was not grasped',
            'Heavy-object scenario did not fail at grasp verification.');
        check(objectMass === 4 && robot.gripper.objectAggregate.body.getMassProperties().mass === 4,
            'Heavy scenario did not update physical object mass.');
        results.push({
            test: 'Heavy object failure',
            failure: heavy.failure,
            massKg: objectMass
        });

        scenario = 'normal';
        resetSimulation();
        task.pause();
        const before = task.elapsed;
        for (let i = 0; i < 240; i++) {
            scene._advancePhysicsEngineStep(TIME_STEP * 1000);
        }
        check(task.elapsed === before, 'Paused task advanced its state machine.');
        task.step();
        scene._advancePhysicsEngineStep(TIME_STEP * 1000);
        check(task.elapsed > before, 'Step Task did not advance the paused state machine.');
        results.push({ test: 'Pause and step controls', passed: true });

        scenario = 'normal';
        resetSimulation();
        setDemo(true);
        let maxPosition = 0;
        advance(600, function () {
            for (const aggregate of robot.aggregates) {
                const position = aggregate.transformNode.position.length();
                const speed = aggregate.body.getAngularVelocity().length();
                check(Number.isFinite(position) && Number.isFinite(speed),
                    'Pick and Place produced a non-finite state.');
                maxPosition = Math.max(maxPosition, position);
            }
        });
        check(maxPosition < 8, 'Pick and Place state diverged.');
        results.push({ test: 'Ten simulated minutes', maximumPositionMeters: maxPosition });

        for (let i = 0; i < 20; i++) {
            resetSimulation();
            setDemo(false);
        }
        scenario = 'normal';
        resetSimulation();
        check(scene.getPhysicsEngine().getBodies().length === 15 && scene.meshes.length === 33,
            'Reset leaked task bodies or meshes.');
        check(task.state === 'HOME' && task.successes === 0 && task.failures === 0 &&
            document.getElementById('demo').checked &&
            gripperOpening === GRIPPER_MIN_OPENING,
        'Reset did not restore task and gripper defaults.');
        results.push({ test: 'Twenty resets', passed: true });
        console.table(results);
        return results;
    } finally {
        scenario = 'normal';
        resetSimulation();
        engine.runRenderLoop(function () { scene.render(); });
    }
}
