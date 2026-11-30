// Run from the Mobile Robot sample's browser console; no test framework or build is required.
export function runMobileRobotTests() {
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details ? ' ' + JSON.stringify(details) : ''));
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
    // Odometry and the physical pose both describe the midpoint of the drive axle.
    function odometryDistance() {
        const pose = getPhysicalPose();
        return Math.hypot(pose.x - odometry.x, pose.z - odometry.z);
    }
    function runScenario(name, seconds) {
        scenario = name;
        resetSimulation();
        setDemo(true);
        let maximumSlip = 0;
        let maximumOdometryError = 0;
        let maximumWheelStep = 0;
        let previous = robot.wheels.map(function (wheel) { return wheel.targetSpeed; });
        for (let i = 0; i < seconds / TIME_STEP && task.active; i++) {
            scene._advancePhysicsEngineStep(TIME_STEP * 1000);
            maximumSlip = Math.max(
                maximumSlip, wheelSlip(robot.wheels[0]), wheelSlip(robot.wheels[1]));
            maximumOdometryError = Math.max(maximumOdometryError, odometryDistance());
            robot.wheels.forEach(function (wheel, index) {
                maximumWheelStep = Math.max(
                    maximumWheelStep, Math.abs(wheel.targetSpeed - previous[index]));
                previous[index] = wheel.targetSpeed;
            });
        }
        updateReadouts();
        const pose = getPhysicalPose();
        return {
            maximumWheelStep: maximumWheelStep,
            state: task.state,
            failure: task.lastFailure,
            elapsed: task.elapsed,
            goalsReached: goalIndex,
            position: new BABYLON.Vector3(pose.x, 0, pose.z),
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

        // Straight-line and spin calibration of the wheel encoders.
        scenario = 'normal';
        resetSimulation();
        setDemo(false);
        advance(1);
        targetLinearSpeed = 0.4;
        advance(6);
        targetLinearSpeed = 0;
        advance(2);
        const straight = getPhysicalPose();
        const straightRatio = Math.hypot(straight.x, straight.z) / odometry.distance;
        resetSimulation();
        setDemo(false);
        advance(1);
        let physicalTurn = 0;
        let odometryTurn = 0;
        let lastPhysical = physicalYaw;
        let lastOdometry = odometry.yaw;
        targetAngularSpeed = 0.6;
        advance(8, function () {
            physicalTurn += DifferentialDrive.wrapAngle(physicalYaw - lastPhysical);
            odometryTurn += DifferentialDrive.wrapAngle(odometry.yaw - lastOdometry);
            lastPhysical = physicalYaw;
            lastOdometry = odometry.yaw;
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
            robot.chassisAggregate.body.getMassProperties().mass === CHASSIS_MASS + PAYLOAD_MASS,
            'Payload scenario did not update physical chassis mass.');
        results.push({
            test: 'Payload course',
            massKg: CHASSIS_MASS + PAYLOAD_MASS,
            cycleSeconds: payload.elapsed
        });

        const obstacle = runScenario('obstacle', 15);
        check(obstacle.state === 'SUCCESS' && obstacle.obstacleStopped &&
            Math.abs(obstacle.sensorDistance - OBSTACLE_STOP_DISTANCE) < 0.05 &&
            obstacle.speed < 0.08 && obstacle.maximumWheelStep < 0.15,
            'Obstacle scenario did not brake to a stop before the static obstacle.', obstacle);
        results.push({
            test: 'Obstacle safety stop',
            sensorDistanceMeters: obstacle.sensorDistance,
            finalSpeedMetersPerSecond: obstacle.speed
        });

        const spin = runScenario('spin', 15);
        check(spin.state === 'SUCCESS' &&
            Math.abs(spin.yaw - SPIN_TARGET_YAW) < 0.03 &&
            Math.hypot(spin.position.x, spin.position.z) < 0.03,
            'Spin-in-place did not stop on the target yaw without translating.', spin);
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
        // Show Trail draws the path of a point as a tube: one section for each
        // rendered frame, at the point and at right angles to its motion. A
        // TrailMesh that is not started stays at the origin, and behind a
        // marker that does not turn with the motion the tube is flat.
        {
            resetSimulation();
            const trails = [
                { trail: chassisTrail, point: function () { return physicalMarker.position; } },
                { trail: odometryTrail, point: function () { return odometryMarker.position; } }
            ];
            const RING = 9;
            const sectionCount = function (trail) {
                return trail.getVerticesData(BABYLON.VertexBuffer.PositionKind).length / 3 / RING;
            };
            const frames = Math.min.apply(null, trails.map(function (entry) {
                return sectionCount(entry.trail);
            })) - 21;
            // A robot starts from rest: the check takes the frames after the
            // first point has moved 50 mm.
            let start = trails[0].point().clone();
            for (let frame = 0, moved = 0; frame < 3600 && moved < 0.05; frame++) {
                scene._advancePhysicsEngineStep(TIME_STEP * 1000);
                updateReadouts();
                moved += BABYLON.Vector3.Distance(start, trails[0].point());
                start = trails[0].point().clone();
            }
            const paths = trails.map(function (entry) { return [entry.point().clone()]; });
            for (let frame = 0; frame < frames; frame++) {
                scene._advancePhysicsEngineStep(TIME_STEP * 1000);
                updateReadouts();
                trails.forEach(function (entry, index) { paths[index].push(entry.point().clone()); });
            }
            let shortestPath = Infinity;
            let largestError = 0;
            let largestTilt = 0;
            let turnedSections = 0;
            trails.forEach(function (entry, index) {
                const positions = entry.trail.getVerticesData(BABYLON.VertexBuffer.PositionKind);
                const first = sectionCount(entry.trail) - 1 - frames;
                const corner = function (section, side) {
                    return BABYLON.Vector3.FromArray(positions, 3 * (section * RING + side));
                };
                const center = function (section) {
                    const sum = BABYLON.Vector3.Zero();
                    for (let side = 0; side < RING - 1; side++) {
                        sum.addInPlace(corner(section, side));
                    }
                    return sum.scale(1 / (RING - 1));
                };
                let length = 0;
                for (let frame = 0; frame <= frames; frame++) {
                    const middle = center(first + frame);
                    largestError = Math.max(largestError,
                        BABYLON.Vector3.Distance(middle, paths[index][frame]));
                    if (frame === 0) {
                        continue;
                    }
                    const step = paths[index][frame].subtract(paths[index][frame - 1]);
                    length += step.length();
                    // A point that stands still has no direction.
                    if (step.length() < 0.0002) {
                        continue;
                    }
                    step.normalize();
                    turnedSections++;
                    for (let side = 0; side < RING - 1; side++) {
                        largestTilt = Math.max(largestTilt, Math.abs(
                            BABYLON.Vector3.Dot(corner(first + frame, side).subtract(middle), step)));
                    }
                }
                shortestPath = Math.min(shortestPath, length);
            });
            check(shortestPath > 0.02,
                'The point of a trail did not move: ' + shortestPath.toFixed(3) + ' m.');
            check(largestError < 0.0001, 'A trail does not follow its point: ' +
                (largestError * 1000).toFixed(2) + ' mm.');
            check(turnedSections > 50 && largestTilt < 0.0001,
                'A trail is not a tube around the path: ' + (largestTilt * 1000).toFixed(2) +
                ' mm in ' + turnedSections + ' sections.');
            results.push({
                test: 'Trail',
                trails: trails.length,
                frames: frames,
                turnedSections: turnedSections,
                shortestPathMeters: shortestPath,
                largestErrorMillimeters: largestError * 1000,
                largestTiltMillimeters: largestTilt * 1000
            });
        }
        // The physics viewer draws every body at the size of its collision
        // shape. It draws a Havok box or cylinder shape without its rounded
        // edges: a box 15 mm smaller on every side. The sample therefore
        // uses convex hulls.
        {
            let smallestRatio = 1;
            let bodies = 0;
            for (const body of scene.getPhysicsEngine().getBodies()) {
                const points = body.getGeometry().positions;
                const box = body.shape.getBoundingBox();
                ['x', 'y', 'z'].forEach(function (axis, offset) {
                    const size = box.maximum[axis] - box.minimum[axis];
                    // A flat ground has no thickness.
                    if (size < 0.001) {
                        return;
                    }
                    let low = Infinity;
                    let high = -Infinity;
                    for (let index = offset; index < points.length; index += 3) {
                        low = Math.min(low, points[index]);
                        high = Math.max(high, points[index]);
                    }
                    smallestRatio = Math.min(smallestRatio, (high - low) / size);
                });
                bodies++;
            }
            check(bodies > 0 && smallestRatio > 0.95,
                'The physics viewer draws a collision shape smaller than it is.', [bodies, smallestRatio]);
            results.push({ test: 'Size of the drawn physics shapes', bodies: bodies, smallestRatio: smallestRatio });
        }
        console.table(results);
        return results;
    } finally {
        scenario = 'normal';
        resetSimulation();
        engine.runRenderLoop(function () { scene.render(); });
    }
}
