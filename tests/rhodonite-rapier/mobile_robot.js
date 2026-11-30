// Run from the Rhodonite + Rapier Mobile Robot sample's browser console.
export function runMobileRobotTests() {
    const s = window.sample;
    const drive = s.DifferentialDrive;
    const results = [];
    function check(condition, message, detail) {
        if (!condition) throw new Error(message +
            (detail === undefined ? '' : ' ' + JSON.stringify(detail)));
    }
    function speed(body) {
        const velocity = body.body.linvel();
        return Math.hypot(velocity.x, velocity.y, velocity.z);
    }
    function runScenario(name, seconds) {
        s.scenario = name;
        s.resetSimulation();
        s.setDemo(true);
        let maximumSlip = 0;
        let maximumOdometryError = 0;
        let maximumWheelStep = 0;
        const previous = s.robot.wheels.map(function (wheel) {
            return wheel.targetSpeed;
        });
        s.advanceFixed(seconds, function () {
            const pose = s.getPhysicalPose();
            maximumSlip = Math.max(maximumSlip,
                s.wheelSlip(s.robot.wheels[0]),
                s.wheelSlip(s.robot.wheels[1]));
            maximumOdometryError = Math.max(maximumOdometryError,
                Math.hypot(pose.x - s.odometry.x,
                    pose.z - s.odometry.z));
            s.robot.wheels.forEach(function (wheel, index) {
                maximumWheelStep = Math.max(maximumWheelStep,
                    Math.abs(wheel.targetSpeed - previous[index]));
                previous[index] = wheel.targetSpeed;
            });
            return s.task.active;
        });
        const pose = s.getPhysicalPose();
        return {
            state: s.task.state,
            failure: s.task.lastFailure,
            elapsed: s.task.elapsed,
            goals: s.goalIndex,
            pose,
            speed: speed(s.robot.chassisBody),
            odometryError: Math.hypot(
                pose.x - s.odometry.x, pose.z - s.odometry.z),
            maximumOdometryError,
            maximumSlip,
            maximumWheelStep,
            obstacleStopped: s.obstacleStopped,
            sensor: s.sensorDistances[1]
        };
    }
    s.stopLoop();
    try {
        const speeds = drive.wheelSpeeds(0.5, 0.6);
        const roundTrip = drive.twist(speeds.left, speeds.right);
        check(Math.abs(roundTrip.linear - 0.5) < 1e-6 &&
            Math.abs(roundTrip.angular - 0.6) < 1e-6,
        'Differential-drive equations did not round trip.');
        const straight = drive.wheelSpeeds(0.4, 0);
        const spin = drive.wheelSpeeds(0, 0.8);
        check(Math.abs(straight.left - straight.right) < 1e-6 &&
            Math.abs(spin.left + spin.right) < 1e-6,
        'Differential-drive commands are asymmetric.');
        results.push({ test: 'Differential-drive kinematics', passed: true });

        const normal = runScenario('normal', 50);
        check(normal.state === 'SUCCESS' && normal.goals === 4 &&
            Math.hypot(normal.pose.x, normal.pose.z) < 0.09 &&
            normal.speed < 0.09 &&
            normal.maximumOdometryError < 0.32 &&
            normal.maximumWheelStep < 0.25,
        'Normal waypoint navigation did not finish cleanly.', normal);
        results.push({ test: 'Waypoint course', result: normal });

        const lowFriction = runScenario('low-friction', 65);
        check(lowFriction.state === 'SUCCESS' &&
            lowFriction.maximumOdometryError >
                normal.maximumOdometryError * 2,
        'Low friction did not expose materially greater odometry error.', {
            normal: normal.maximumOdometryError,
            low: lowFriction.maximumOdometryError
        });
        results.push({ test: 'Low-friction slip', result: lowFriction });

        const obstacle = runScenario('obstacle', 25);
        check(obstacle.state === 'SUCCESS' &&
            obstacle.obstacleStopped &&
            Math.abs(obstacle.sensor -
                s.OBSTACLE_STOP_DISTANCE) < 0.10 &&
            obstacle.speed < 0.09,
        'Obstacle safety stop did not hold.', obstacle);
        results.push({ test: 'Obstacle safety stop', result: obstacle });

        const payload = runScenario('payload', 50);
        check(payload.state === 'SUCCESS' &&
            Math.abs(s.robot.chassisBody.rigidbody.mass -
                (s.CHASSIS_MASS + s.PAYLOAD_MASS)) < 1e-6,
        'The 4 kg payload scenario did not use physical mass.');
        results.push({ test: 'Payload course', result: payload });

        const spinTask = runScenario('spin', 18);
        check(spinTask.state === 'SUCCESS' &&
            Math.abs(spinTask.pose.yaw - s.SPIN_TARGET_YAW) < 0.10 &&
            Math.hypot(spinTask.pose.x, spinTask.pose.z) < 0.08,
        'Spin-in-place failed.', spinTask);
        results.push({ test: 'Spin in place', result: spinTask });

        s.scenario = 'normal';
        s.resetSimulation();
        s.task.pause();
        const elapsed = s.task.elapsed;
        s.advanceFixed(2);
        check(s.task.elapsed === elapsed, 'Paused task advanced.');
        s.task.step();
        s.advanceFixed(s.TIME_STEP);
        check(s.task.elapsed > elapsed, 'Step Task did not advance.');
        results.push({ test: 'Pause and step', passed: true });

        const counts = JSON.stringify(s.counts());
        for (let index = 0; index < 5; index++) {
            s.resetSimulation();
            s.setDemo(false);
        }
        s.resetSimulation();
        check(JSON.stringify(s.counts()) === counts,
            'Mobile reset leaked objects.', [counts, s.counts()]);
        check(s.task.state === 'HOME' &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            document.getElementById('status').textContent.startsWith(
                s.renderer),
        'Mobile defaults or renderer status are incorrect.');
        results.push({
            test: 'Reset cleanup and renderer',
            counts: JSON.parse(counts),
            renderer: s.renderer
        });
        console.table(results);
        return results;
    } finally {
        s.scenario = 'normal';
        s.resetSimulation();
        s.startLoop();
    }
}
