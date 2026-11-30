// Run from the Delta Robot sample's browser console; no test framework or build is required.
export function runDeltaRobotTests() {
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details ? ' ' + JSON.stringify(details) : ''));
        }
    }
    function platformError(reference) {
        return BABYLON.Vector3.Distance(reference, robot.platform.position);
    }
    // Steps the simulation and records how well the platform follows the command.
    function advance(seconds, inspect) {
        const stats = {
            maximumTrackingError: 0,
            maximumCommandSpeed: 0,
            maximumConstraintError: 0,
            maximumOrientationError: 0
        };
        const previousCommand = commandPosition.clone();
        for (let i = 0; i < Math.round(seconds / TIME_STEP); i++) {
            scene._advancePhysicsEngineStep(TIME_STEP * 1000);
            stats.maximumTrackingError = Math.max(
                stats.maximumTrackingError, platformError(commandPosition));
            stats.maximumCommandSpeed = Math.max(stats.maximumCommandSpeed,
                BABYLON.Vector3.Distance(previousCommand, commandPosition) / TIME_STEP);
            previousCommand.copyFrom(commandPosition);
            if (i % 12 === 0) {
                stats.maximumConstraintError = Math.max(
                    stats.maximumConstraintError, constraintError());
                stats.maximumOrientationError = Math.max(stats.maximumOrientationError,
                    quaternionAngle(BABYLON.Quaternion.Identity(),
                        robot.platform.rotationQuaternion));
            }
            if (inspect && inspect(i) === false) {
                break;
            }
        }
        updateReadouts();
        return stats;
    }
    function runTarget(target, seconds) {
        setDemo(false);
        targetPosition.copyFrom(target);
        const result = solveTarget(true);
        const samples = [];
        const stats = advance(seconds, function (i) {
            if (i >= (seconds - 2) / TIME_STEP && i % 12 === 0) {
                samples.push({
                    position: robot.platform.position.clone(),
                    speed: robot.platformAggregate.body.getLinearVelocity().length(),
                    angles: robot.joints.map(getJointAngle)
                });
            }
        });
        const speedRms = Math.sqrt(samples.reduce(function (sum, sample) {
            return sum + sample.speed * sample.speed;
        }, 0) / samples.length);
        return {
            reachable: result.reachable,
            positionError: platformError(targetPosition),
            orientationError: quaternionAngle(
                BABYLON.Quaternion.Identity(), robot.platform.rotationQuaternion),
            constraintError: constraintError(),
            maximumTrackingError: stats.maximumTrackingError,
            maximumCommandSpeed: stats.maximumCommandSpeed,
            angles: robot.joints.map(getJointAngle),
            settledSpeedRms: speedRms,
            settledPositionRange: [0, 1, 2].map(function (axis) {
                const values = samples.map(function (sample) { return sample.position.asArray()[axis]; });
                return Math.max.apply(null, values) - Math.min.apply(null, values);
            }),
            settledAngleRange: [0, 1, 2].map(function (index) {
                const values = samples.map(function (sample) { return sample.angles[index]; });
                return Math.max.apply(null, values) - Math.min.apply(null, values);
            })
        };
    }
    engine.stopRenderLoop();
    try {
        const homeFK = DeltaKinematics.forward(HOME_ANGLES);
        const homeIK = DeltaKinematics.inverse(homeFK.position);
        check(homeFK.valid && homeIK.reachable &&
            homeIK.positionError < 0.001 &&
            homeIK.angles.every(function (angle, index) {
                return Math.abs(angle - HOME_ANGLES[index]) < 0.001;
            }), 'Delta IK/FK home round trip failed.');
        const offsetTarget = homeFK.position.add(new BABYLON.Vector3(0.10, 0, -0.10));
        const offsetIK = DeltaKinematics.inverse(offsetTarget);
        check(offsetIK.reachable && offsetIK.positionError < 0.001,
            'Delta IK/FK offset target round trip failed.');
        results.push({
            test: 'Delta IK and FK',
            homeAnglesDegrees: homeIK.angles,
            offsetAnglesDegrees: offsetIK.angles,
            offsetPositionErrorMeters: offsetIK.positionError
        });

        const unreachable = DeltaKinematics.inverse(new BABYLON.Vector3(2, 2, 2));
        check(!unreachable.reachable, 'Unreachable Delta target was accepted.');
        results.push({ test: 'Unreachable target rejection', passed: true });

        // Every demo path must start and stop at rest and stay continuous.
        for (const name of ['CIRCLE', 'POLYGON', 'Z_SWEEP', 'PAYLOAD']) {
            const duration = DeltaTrajectory.duration(name);
            const home = DeltaKinematics.homePosition;
            const point = function (time) { return DeltaTrajectory.position(name, home, time); };
            let maximumStep = 0;
            for (let time = 0; time < duration; time += TIME_STEP) {
                maximumStep = Math.max(maximumStep,
                    BABYLON.Vector3.Distance(point(time), point(time + TIME_STEP)));
            }
            check(duration > 0 && maximumStep / TIME_STEP < 0.2 &&
                BABYLON.Vector3.Distance(point(0), point(TIME_STEP)) / TIME_STEP < 0.002 &&
                BABYLON.Vector3.Distance(point(duration - TIME_STEP), point(duration)) /
                    TIME_STEP < 0.002 &&
                DeltaKinematics.inverse(point(duration / 3)).reachable,
                'Delta reference path ' + name + ' is not smooth.');
        }
        results.push({ test: 'Smooth reference paths', passed: true });

        resetSimulation();
        setDemo(false);
        const tracking = runTarget(offsetTarget, 4);
        check(tracking.reachable && tracking.positionError < 0.003 &&
            tracking.orientationError < 1 && tracking.constraintError < 0.003,
            'Physical Delta platform did not reach the analytic target.', tracking);
        check(tracking.maximumTrackingError < 0.005 && tracking.maximumCommandSpeed < 0.4,
            'Delta platform did not follow the point-to-point move smoothly.', tracking);
        check(tracking.settledSpeedRms < 0.005 &&
            tracking.settledPositionRange.every(function (range) { return range < 0.001; }) &&
            tracking.settledAngleRange.every(function (range) { return range < 0.2; }),
            'Delta platform did not settle without visible jitter.', tracking);
        results.push({
            test: 'Physical XYZ tracking',
            positionErrorMeters: tracking.positionError,
            maximumTrackingErrorMeters: tracking.maximumTrackingError,
            orientationErrorDegrees: tracking.orientationError,
            constraintErrorMeters: tracking.constraintError,
            settledSpeedRmsMetersPerSecond: tracking.settledSpeedRms,
            settledPositionRangeMeters: tracking.settledPositionRange,
            settledAngleRangeDegrees: tracking.settledAngleRange
        });

        const heldPosition = robot.platform.position.clone();
        targetPosition.set(2, 2, 2);
        solveTarget(true);
        advance(1);
        check(!targetReachable && platformError(heldPosition) < 0.001,
            'Unreachable manual target moved the Delta platform.');
        results.push({ test: 'Unreachable manual target holds position', passed: true });

        resetSimulation();
        setDemo(true);
        const demo = advance(60, function () { return task.active; });
        check(task.state === 'SUCCESS' && task.successes === 1,
            'Delta Auto Demo did not complete all trajectory stages.',
            { state: task.state, failure: task.lastFailure });
        check(demo.maximumTrackingError < 0.005 && demo.maximumConstraintError < 0.003 &&
            demo.maximumOrientationError < 1 && demo.maximumCommandSpeed < 0.4,
            'Delta Auto Demo did not track its reference path smoothly.', demo);
        const cycleSeconds = task.elapsed;
        advance(2);
        check(platformError(DeltaKinematics.homePosition) < 0.003 &&
            quaternionAngle(BABYLON.Quaternion.Identity(), robot.platform.rotationQuaternion) < 1,
            'Delta platform did not finish at home with a level orientation.');
        results.push({
            test: 'Full Delta Auto Demo',
            cycleSeconds: cycleSeconds,
            maximumTrackingErrorMeters: demo.maximumTrackingError,
            maximumConstraintErrorMeters: demo.maximumConstraintError,
            maximumCommandSpeedMetersPerSecond: demo.maximumCommandSpeed,
            finalPositionErrorMeters: platformError(DeltaKinematics.homePosition)
        });

        resetSimulation();
        advance(60, function () {
            return !(task.state === 'CIRCLE' && demoPhase === 'trace' && patternTime > 3);
        });
        setDemo(false);
        const before = task.elapsed;
        const pausedTime = patternTime;
        const paused = advance(2);
        check(task.elapsed === before, 'Paused Delta task advanced its state machine.');
        check(patternTime - pausedTime < 0.5 && paused.maximumTrackingError < 0.005 &&
            robot.platformAggregate.body.getLinearVelocity().length() < 0.005,
            'Pausing did not bring the Delta platform to a smooth stop.', paused);
        task.step();
        scene._advancePhysicsEngineStep(TIME_STEP * 1000);
        check(task.elapsed > before, 'Step Task did not advance the Delta state machine.');
        setDemo(true);
        const resumed = advance(60, function () { return task.active; });
        check(task.state === 'SUCCESS' && resumed.maximumTrackingError < 0.005,
            'Delta Auto Demo did not resume smoothly after a pause.', resumed);
        results.push({ test: 'Pause, step and resume controls', passed: true });

        resetSimulation();
        advance(3);
        robot.joints.forEach(function (joint) {
            joint.torque = 0;
            joint.constraint.setAxisMotorMaxForce(joint.motorAxis, 0);
        });
        advance(5);
        check(task.state === 'FAIL' && task.lastFailure === 'Platform lost the commanded path' &&
            robot.joints.every(function (joint) {
                return getJointAngle(joint) <= DeltaKinematics.geometry.maxAngle + 1;
            }), 'Torque loss was not reported as a tracking failure.',
            { state: task.state, failure: task.lastFailure });
        results.push({ test: 'Torque loss failure', failure: task.lastFailure });

        resetSimulation();
        setDemo(true);
        let maxPosition = 0;
        advance(600, function () {
            for (const aggregate of robot.aggregates) {
                const position = aggregate.transformNode.position.length();
                const angularSpeed = aggregate.body.getAngularVelocity().length();
                check(Number.isFinite(position) && Number.isFinite(angularSpeed),
                    'Delta Robot produced a non-finite state.');
                maxPosition = Math.max(maxPosition, position);
            }
        });
        check(maxPosition < 6, 'Delta Robot state diverged.');
        results.push({ test: 'Ten simulated minutes', maximumPositionMeters: maxPosition });

        for (let i = 0; i < 20; i++) {
            resetSimulation();
            setDemo(false);
        }
        resetSimulation();
        check(scene.getPhysicsEngine().getBodies().length === 12 && scene.meshes.length === 34,
            'Reset leaked Delta bodies or meshes.');
        check(task.state === 'HOME' && task.successes === 0 && task.failures === 0 &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked,
            'Reset did not restore Delta demo defaults.');
        results.push({ test: 'Twenty resets', passed: true });
        // Show Trail draws the path of a point as a tube: one section for each
        // rendered frame, at the point and at right angles to its motion. A
        // TrailMesh that is not started stays at the origin, and behind a
        // marker that does not turn with the motion the tube is flat.
        {
            resetSimulation();
            const trails = [
                { trail: physicalTrail, point: function () { return physicalMarker.position; } },
                { trail: targetTrail, point: function () { return targetMarker.position; } }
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
        resetSimulation();
        engine.runRenderLoop(function () { scene.render(); });
    }
}
