// Run from the Mobile Robot sample's browser console; no test framework or build is required.
export function runMobileRobotTests() {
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
    function odometryDistance() {
        return Math.hypot(
            robot.chassis.position.x - odometry.x,
            robot.chassis.position.z - odometry.z);
    }
    function runScenario(name, seconds) {
        scenario = name;
        resetSimulation();
        setDemo(true);
        let maximumSlip = 0;
        let maximumOdometryError = 0;
        for (let i = 0; i < seconds / TIME_STEP && task.active; i++) {
            scene._advancePhysicsEngineStep(TIME_STEP * 1000);
            maximumSlip = Math.max(
                maximumSlip, wheelSlip(robot.wheels[0]), wheelSlip(robot.wheels[1]));
            maximumOdometryError = Math.max(maximumOdometryError, odometryDistance());
        }
        updateReadouts();
        return {
            state: task.state,
            failure: task.lastFailure,
            elapsed: task.elapsed,
            goalsReached: goalIndex,
            position: robot.chassis.position.clone(),
            speed: robot.chassisAggregate.body.getLinearVelocity().length(),
            yaw: physicalYaw,
            odometryError: odometryDistance(),
            maximumOdometryError: maximumOdometryError,
            maximumSlip: maximumSlip,
            obstacleStopped: obstacleStopped,
            sensorDistance: sensorDistances[1]
        };
    }
    engine.stopRenderLoop();
    try {
        const drive = DifferentialDrive.wheelSpeeds(0.5, 0.6);
        const roundTrip = DifferentialDrive.twist(drive.left, drive.right);
        check(Math.abs(roundTrip.linear - 0.5) < 0.000001 &&
            Math.abs(roundTrip.angular - 0.6) < 0.000001,
            'Differential-drive equations did not round trip.');
        const equal = DifferentialDrive.wheelSpeeds(0.4, 0);
        const spinCommand = DifferentialDrive.wheelSpeeds(0, 0.8);
        check(Math.abs(equal.left - equal.right) < 0.000001 &&
            Math.abs(spinCommand.left + spinCommand.right) < 0.000001,
            'Straight or spin-in-place wheel commands are not symmetric.');
        results.push({
            test: 'Differential drive kinematics',
            straightWheelSpeedRadPerSecond: equal.left,
            spinLeftRightRadPerSecond: [spinCommand.left, spinCommand.right]
        });

        const normal = runScenario('normal', 55);
        check(normal.state === 'SUCCESS' && normal.goalsReached === 4,
            'Normal mobile course did not complete successfully.');
        check(Math.hypot(normal.position.x, normal.position.z) < 0.26 &&
            normal.speed < 0.08, 'Mobile robot did not stop near the final goal.');
        results.push({
            test: 'Normal waypoint course',
            cycleSeconds: normal.elapsed,
            finalDistanceMeters: Math.hypot(normal.position.x, normal.position.z),
            maximumOdometryErrorMeters: normal.maximumOdometryError,
            finalSpeedMetersPerSecond: normal.speed
        });

        const lowFriction = runScenario('low-friction', 65);
        check(lowFriction.state === 'SUCCESS' &&
            lowFriction.maximumOdometryError > normal.maximumOdometryError * 1.1,
            'Low-friction mode did not expose increased wheel slip.');
        results.push({
            test: 'Low-friction slip',
            friction: 0.12,
            maximumSlipRatio: lowFriction.maximumSlip,
            maximumOdometryErrorMeters: lowFriction.maximumOdometryError
        });

        const payload = runScenario('payload', 55);
        check(payload.state === 'SUCCESS' &&
            robot.chassisAggregate.body.getMassProperties().mass === CHASSIS_MASS + PAYLOAD_MASS,
            'Payload scenario did not update physical chassis mass.');
        results.push({
            test: 'Payload course',
            massKg: CHASSIS_MASS + PAYLOAD_MASS,
            cycleSeconds: payload.elapsed
        });

        const obstacle = runScenario('obstacle', 15);
        check(obstacle.state === 'SUCCESS' && obstacle.obstacleStopped &&
            obstacle.sensorDistance < 0.7 && obstacle.speed < 0.08,
            'Obstacle scenario did not stop before the static obstacle.');
        results.push({
            test: 'Obstacle safety stop',
            sensorDistanceMeters: obstacle.sensorDistance,
            finalSpeedMetersPerSecond: obstacle.speed
        });

        const spin = runScenario('spin', 15);
        check(spin.state === 'SUCCESS' &&
            Math.abs(spin.yaw) > 1.15 && Math.abs(spin.yaw) < 1.55 &&
            Math.hypot(spin.position.x, spin.position.z) < 0.45,
            'Spin-in-place did not approach the target yaw.');
        results.push({
            test: 'Spin in place',
            yawRadians: spin.yaw,
            translationMeters: Math.hypot(spin.position.x, spin.position.z)
        });

        scenario = 'normal';
        resetSimulation();
        task.pause();
        const before = task.elapsed;
        advance(2);
        check(task.elapsed === before, 'Paused task advanced its state machine.');
        task.step();
        scene._advancePhysicsEngineStep(TIME_STEP * 1000);
        check(task.elapsed > before, 'Step Task did not advance the paused state machine.');
        results.push({ test: 'Pause and step controls', passed: true });

        resetSimulation();
        setDemo(true);
        let maxPosition = 0;
        advance(600, function () {
            for (const aggregate of robot.aggregates) {
                const position = aggregate.transformNode.position.length();
                const speed = aggregate.body.getLinearVelocity().length();
                check(Number.isFinite(position) && Number.isFinite(speed),
                    'Mobile Robot produced a non-finite state.');
                maxPosition = Math.max(maxPosition, position);
            }
        });
        check(maxPosition < 8, 'Mobile Robot state diverged.');
        results.push({ test: 'Ten simulated minutes', maximumPositionMeters: maxPosition });

        for (let i = 0; i < 20; i++) {
            resetSimulation();
            setDemo(false);
        }
        resetSimulation();
        check(scene.getPhysicsEngine().getBodies().length === 5 && scene.meshes.length === 16,
            'Reset leaked mobile bodies or meshes.');
        check(task.state === 'HOME' && task.successes === 0 && task.failures === 0 &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked,
            'Reset did not restore Mobile Robot defaults.');
        results.push({ test: 'Twenty resets', passed: true });
        console.table(results);
        return results;
    } finally {
        scenario = 'normal';
        resetSimulation();
        engine.runRenderLoop(function () { scene.render(); });
    }
}
