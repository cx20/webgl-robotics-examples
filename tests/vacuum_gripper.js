// Run from the Vacuum Gripper sample's browser console; no test framework or build is required.
export function runVacuumGripperTests() {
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
        let minimumCupClearance = Infinity;
        for (let i = 0; i < seconds / TIME_STEP && task.active; i++) {
            scene._advancePhysicsEngineStep(TIME_STEP * 1000);
            if (['DESCEND', 'VACUUM_OFF', 'RETREAT', 'SUCCESS'].includes(task.state)) {
                const placeTop = placeObjectPose.position.y - 0.12;
                robot.vacuum.cup.computeWorldMatrix(true);
                minimumCupClearance = Math.min(
                    minimumCupClearance,
                    robot.vacuum.cup.getBoundingInfo().boundingBox.minimumWorld.y - placeTop);
            }
        }
        updateReadouts();
        const object = robot.vacuum.object;
        object.computeWorldMatrix(true);
        return {
            state: task.state,
            failure: task.lastFailure,
            elapsed: task.elapsed,
            successes: task.successes,
            failures: task.failures,
            object: object.position.clone(),
            objectBottom: object.getBoundingInfo().boundingBox.minimumWorld.y,
            objectOnPlace: robot.vacuum.objectOnPlace,
            objectSpeed: robot.vacuum.objectAggregate.body.getLinearVelocity().length(),
            cupContact: cupContact,
            suction: robot.vacuumState.state,
            maxForce: robot.vacuumState.maxForce,
            weight: robot.vacuumState.weight,
            minimumCupClearance: minimumCupClearance
        };
    }
    engine.stopRenderLoop();
    try {
        const normal = runScenario('normal', 35);
        check(normal.state === 'SUCCESS' && normal.successes === 1,
            'Normal Vacuum Gripper task did not complete successfully.');
        const placeDistance = BABYLON.Vector2.Distance(
            new BABYLON.Vector2(normal.object.x, normal.object.z),
            new BABYLON.Vector2(placeObjectPose.position.x, placeObjectPose.position.z));
        check(placeDistance < 0.20 && normal.objectOnPlace &&
            Math.abs(normal.objectBottom - (placeObjectPose.position.y - 0.12)) < 0.03 &&
            normal.objectSpeed < 0.12 && !normal.cupContact && normal.suction === 'PLACED',
            'Object was not released and left supported by the place platform.');
        check(normal.minimumCupClearance >= -0.02,
            'Vacuum cup penetrated the Place tray during release.');
        const theoreticalForce = vacuumPressureKPa * 1000 *
            Math.PI * Math.pow(CUP_DIAMETER / 2, 2) * effectiveEfficiency;
        check(Math.abs(theoreticalForce - normal.maxForce) < 0.01,
            'Theoretical suction force did not match pressure, area and efficiency.');
        results.push({
            test: 'Normal vacuum pick and place',
            cycleSeconds: normal.elapsed,
            placeDistanceMeters: placeDistance,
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
        check(objectMass === 4 && robot.vacuum.objectAggregate.body.getMassProperties().mass === 4,
            'Heavy scenario did not update physical object mass.');
        results.push({
            test: 'Heavy object failure',
            failure: heavy.failure,
            massKg: objectMass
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

        const offAngle = runScenario('off-angle', 15);
        check(offAngle.state === 'FAIL' && offAngle.failure === 'No usable vacuum seal',
            'Off-angle approach did not fail seal validation.');
        results.push({
            test: 'Off-angle seal failure',
            failure: offAngle.failure,
            elapsedSeconds: offAngle.elapsed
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
                    'Vacuum Gripper produced a non-finite state.');
                maxPosition = Math.max(maxPosition, position);
            }
        });
        check(maxPosition < 8, 'Vacuum Gripper state diverged.');
        results.push({ test: 'Ten simulated minutes', maximumPositionMeters: maxPosition });

        for (let i = 0; i < 20; i++) {
            resetSimulation();
            setDemo(false);
        }
        scenario = 'normal';
        resetSimulation();
        check(scene.getPhysicsEngine().getBodies().length === 13 && scene.meshes.length === 34,
            'Reset leaked task bodies or meshes.');
        check(task.state === 'HOME' && task.successes === 0 && task.failures === 0 &&
            document.getElementById('demo').checked &&
            !vacuumEnabled && document.getElementById('shapes').checked,
            'Reset did not restore task and vacuum defaults.');
        results.push({ test: 'Twenty resets', passed: true });
        console.table(results);
        return results;
    } finally {
        scenario = 'normal';
        resetSimulation();
        engine.runRenderLoop(function () { scene.render(); });
    }
}
