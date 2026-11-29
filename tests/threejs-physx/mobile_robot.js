// Run from the three.js + PhysX Mobile Robot sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page.
export function runMobileRobotTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details ? ' ' + JSON.stringify(details) : ''));
        }
    }
    function advance(seconds, inspect) {
        for (let i = 0; i < Math.round(seconds / s.TIME_STEP); i++) {
            s.world.step();
            if (inspect) {
                inspect();
            }
        }
        s.updateReadouts();
    }
    // Odometry and the physical pose both describe the midpoint of the drive axle.
    function odometryDistance() {
        const pose = s.getPhysicalPose();
        return Math.hypot(pose.x - s.odometry.x, pose.z - s.odometry.z);
    }
    function runScenario(name, seconds) {
        s.scenario = name;
        s.resetSimulation();
        s.setDemo(true);
        let maximumSlip = 0;
        let maximumOdometryError = 0;
        let maximumWheelStep = 0;
        let previous = s.robot.wheels.map(function (wheel) { return wheel.targetSpeed; });
        for (let i = 0; i < seconds / s.TIME_STEP && s.task.active; i++) {
            s.world.step();
            maximumSlip = Math.max(
                maximumSlip, s.wheelSlip(s.robot.wheels[0]), s.wheelSlip(s.robot.wheels[1]));
            maximumOdometryError = Math.max(maximumOdometryError, odometryDistance());
            s.robot.wheels.forEach(function (wheel, index) {
                maximumWheelStep = Math.max(
                    maximumWheelStep, Math.abs(wheel.targetSpeed - previous[index]));
                previous[index] = wheel.targetSpeed;
            });
        }
        s.updateReadouts();
        const pose = s.getPhysicalPose();
        return {
            maximumWheelStep: maximumWheelStep,
            state: s.task.state,
            failure: s.task.lastFailure,
            elapsed: s.task.elapsed,
            goalsReached: s.goalIndex,
            position: new LeftHanded.Vector3(pose.x, 0, pose.z),
            speed: s.bodyVelocity(s.robot.chassisBody).length(),
            yaw: s.physicalYaw,
            odometryError: odometryDistance(),
            maximumOdometryError: maximumOdometryError,
            maximumSlip: maximumSlip,
            obstacleStopped: s.obstacleStopped,
            sensorDistance: s.sensorDistances[1]
        };
    }
    s.stopLoop();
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

        // Straight-line and spin calibration of the wheel encoders.
        s.scenario = 'normal';
        s.resetSimulation();
        s.setDemo(false);
        advance(1);
        s.targetLinearSpeed = 0.4;
        advance(6);
        s.targetLinearSpeed = 0;
        advance(2);
        const straight = s.getPhysicalPose();
        const straightRatio = Math.hypot(straight.x, straight.z) / s.odometry.distance;
        s.resetSimulation();
        s.setDemo(false);
        advance(1);
        let physicalTurn = 0;
        let odometryTurn = 0;
        let lastPhysical = s.physicalYaw;
        let lastOdometry = s.odometry.yaw;
        s.targetAngularSpeed = 0.6;
        advance(8, function () {
            physicalTurn += DifferentialDrive.wrapAngle(s.physicalYaw - lastPhysical);
            odometryTurn += DifferentialDrive.wrapAngle(s.odometry.yaw - lastOdometry);
            lastPhysical = s.physicalYaw;
            lastOdometry = s.odometry.yaw;
        });
        check(Math.abs(straightRatio - 1) < 0.01 &&
            Math.abs(odometryTurn / physicalTurn - 1) < 0.015,
            'Wheel odometry is not calibrated against the physical motion.',
            { straightRatio: straightRatio, turnRatio: odometryTurn / physicalTurn });
        results.push({
            test: 'Odometry calibration',
            straightDistanceRatio: straightRatio,
            turnAngleRatio: odometryTurn / physicalTurn
        });

        const normal = runScenario('normal', 55);
        check(normal.state === 'SUCCESS' && normal.goalsReached === 4,
            'Normal mobile course did not complete successfully.');
        check(Math.hypot(normal.position.x, normal.position.z) < 0.06 &&
            normal.speed < 0.08, 'Mobile robot did not stop at the final goal.', normal);
        check(normal.maximumOdometryError < 0.25 && normal.maximumWheelStep < 0.15,
            'Normal course odometry drifted or wheel commands were not smooth.', normal);
        results.push({
            test: 'Normal waypoint course',
            cycleSeconds: normal.elapsed,
            finalDistanceMeters: Math.hypot(normal.position.x, normal.position.z),
            maximumOdometryErrorMeters: normal.maximumOdometryError,
            finalSpeedMetersPerSecond: normal.speed
        });

        const lowFriction = runScenario('low-friction', 65);
        check(lowFriction.state === 'SUCCESS' &&
            lowFriction.maximumOdometryError > 0.5 &&
            lowFriction.maximumOdometryError > normal.maximumOdometryError * 3,
            'Low-friction mode did not expose increased wheel slip.', lowFriction);
        results.push({
            test: 'Low-friction slip',
            friction: 0.12,
            maximumSlipRatio: lowFriction.maximumSlip,
            maximumOdometryErrorMeters: lowFriction.maximumOdometryError
        });

        const payload = runScenario('payload', 55);
        check(payload.state === 'SUCCESS' &&
            Math.abs(s.robot.chassisBody.actor.getMass() - (s.CHASSIS_MASS + s.PAYLOAD_MASS)) < 1e-6,
            'Payload scenario did not update physical chassis mass.');
        results.push({
            test: 'Payload course',
            massKg: s.CHASSIS_MASS + s.PAYLOAD_MASS,
            cycleSeconds: payload.elapsed
        });

        const obstacle = runScenario('obstacle', 15);
        check(obstacle.state === 'SUCCESS' && obstacle.obstacleStopped &&
            Math.abs(obstacle.sensorDistance - s.OBSTACLE_STOP_DISTANCE) < 0.05 &&
            obstacle.speed < 0.08 && obstacle.maximumWheelStep < 0.15,
            'Obstacle scenario did not brake to a stop before the static obstacle.', obstacle);
        results.push({
            test: 'Obstacle safety stop',
            sensorDistanceMeters: obstacle.sensorDistance,
            finalSpeedMetersPerSecond: obstacle.speed
        });

        const spin = runScenario('spin', 15);
        check(spin.state === 'SUCCESS' &&
            Math.abs(spin.yaw - s.SPIN_TARGET_YAW) < 0.03 &&
            Math.hypot(spin.position.x, spin.position.z) < 0.03,
            'Spin-in-place did not stop on the target yaw without translating.', spin);
        results.push({
            test: 'Spin in place',
            yawRadians: spin.yaw,
            translationMeters: Math.hypot(spin.position.x, spin.position.z)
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
        results.push({ test: 'Pause and step controls', passed: true });

        s.resetSimulation();
        s.setDemo(true);
        let maxPosition = 0;
        advance(600, function () {
            for (const body of s.robot.bodies) {
                const pose = body.actor.getGlobalPose().p;
                const position = Math.hypot(pose.x, pose.y, pose.z);
                const speed = body.dynamic ? s.bodyVelocity(body).length() : 0;
                check(Number.isFinite(position) && Number.isFinite(speed),
                    'Mobile Robot produced a non-finite state.');
                maxPosition = Math.max(maxPosition, position);
            }
        });
        check(maxPosition < 8, 'Mobile Robot state diverged.');
        results.push({ test: 'Ten simulated minutes', maximumPositionMeters: maxPosition });

        s.resetSimulation();
        const first = JSON.stringify(s.counts());
        for (let i = 0; i < 20; i++) {
            s.resetSimulation();
            s.setDemo(false);
        }
        s.resetSimulation();
        check(JSON.stringify(s.counts()) === first, 'Reset leaked mobile shapes or meshes.', [first, s.counts()]);
        check(s.task.state === 'HOME' && s.task.successes === 0 && s.task.failures === 0 &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked,
            'Reset did not restore Mobile Robot defaults.');
        results.push({ test: 'Twenty resets', counts: JSON.parse(first) });

        console.table(results);
        return results;
    } finally {
        s.scenario = 'normal';
        s.resetSimulation();
        s.startLoop();
    }
}
