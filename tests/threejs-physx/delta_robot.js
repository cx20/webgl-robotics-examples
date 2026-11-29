// Run from the three.js + PhysX Delta Robot sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page.
export function runDeltaRobotTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details ? ' ' + JSON.stringify(details) : ''));
        }
    }
    function platformError(reference) {
        return LeftHanded.Vector3.Distance(reference, s.robot.platform.position);
    }
    // Steps the simulation and records how well the platform follows the command.
    function advance(seconds, inspect) {
        const stats = {
            maximumTrackingError: 0,
            maximumCommandSpeed: 0,
            maximumConstraintError: 0,
            maximumOrientationError: 0
        };
        const previousCommand = s.commandPosition.clone();
        for (let i = 0; i < Math.round(seconds / s.TIME_STEP); i++) {
            s.world.step();
            stats.maximumTrackingError = Math.max(
                stats.maximumTrackingError, platformError(s.commandPosition));
            stats.maximumCommandSpeed = Math.max(stats.maximumCommandSpeed,
                LeftHanded.Vector3.Distance(previousCommand, s.commandPosition) / s.TIME_STEP);
            previousCommand.copyFrom(s.commandPosition);
            if (i % 12 === 0) {
                stats.maximumConstraintError = Math.max(
                    stats.maximumConstraintError, s.constraintError());
                stats.maximumOrientationError = Math.max(stats.maximumOrientationError,
                    s.quaternionAngle(LeftHanded.Quaternion.Identity(),
                        s.robot.platform.rotationQuaternion));
            }
            if (inspect && inspect(i) === false) {
                break;
            }
        }
        s.updateReadouts();
        return stats;
    }
    function runTarget(target, seconds) {
        s.setDemo(false);
        s.targetPosition.copyFrom(target);
        const result = s.solveTarget(true);
        const samples = [];
        const stats = advance(seconds, function (i) {
            if (i >= (seconds - 2) / s.TIME_STEP && i % 12 === 0) {
                samples.push({
                    position: s.robot.platform.position.clone(),
                    speed: s.bodyVelocity(s.robot.platformBody).length(),
                    angles: s.robot.joints.map(s.getJointAngle)
                });
            }
        });
        const speedRms = Math.sqrt(samples.reduce(function (sum, sample) {
            return sum + sample.speed * sample.speed;
        }, 0) / samples.length);
        return {
            reachable: result.reachable,
            positionError: platformError(s.targetPosition),
            orientationError: s.quaternionAngle(
                LeftHanded.Quaternion.Identity(), s.robot.platform.rotationQuaternion),
            constraintError: s.constraintError(),
            maximumTrackingError: stats.maximumTrackingError,
            maximumCommandSpeed: stats.maximumCommandSpeed,
            angles: s.robot.joints.map(s.getJointAngle),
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
    s.stopLoop();
    try {
        const homeFK = DeltaKinematics.forward(s.HOME_ANGLES);
        const homeIK = DeltaKinematics.inverse(homeFK.position);
        check(homeFK.valid && homeIK.reachable &&
            homeIK.positionError < 0.001 &&
            homeIK.angles.every(function (angle, index) {
                return Math.abs(angle - s.HOME_ANGLES[index]) < 0.001;
            }), 'Delta IK/FK home round trip failed.');
        const offsetTarget = homeFK.position.add(new LeftHanded.Vector3(0.10, 0, -0.10));
        const offsetIK = DeltaKinematics.inverse(offsetTarget);
        check(offsetIK.reachable && offsetIK.positionError < 0.001,
            'Delta IK/FK offset target round trip failed.');
        results.push({
            test: 'Delta IK and FK',
            homeAnglesDegrees: homeIK.angles,
            offsetAnglesDegrees: offsetIK.angles,
            offsetPositionErrorMeters: offsetIK.positionError
        });

        const unreachable = DeltaKinematics.inverse(new LeftHanded.Vector3(2, 2, 2));
        check(!unreachable.reachable, 'Unreachable Delta target was accepted.');
        results.push({ test: 'Unreachable target rejection', passed: true });

        // Every demo path must start and stop at rest and stay continuous.
        for (const name of ['CIRCLE', 'POLYGON', 'Z_SWEEP', 'PAYLOAD']) {
            const duration = DeltaTrajectory.duration(name);
            const home = DeltaKinematics.homePosition;
            const point = function (time) { return DeltaTrajectory.position(name, home, time); };
            let maximumStep = 0;
            for (let time = 0; time < duration; time += s.TIME_STEP) {
                maximumStep = Math.max(maximumStep,
                    LeftHanded.Vector3.Distance(point(time), point(time + s.TIME_STEP)));
            }
            check(duration > 0 && maximumStep / s.TIME_STEP < 0.2 &&
                LeftHanded.Vector3.Distance(point(0), point(s.TIME_STEP)) / s.TIME_STEP < 0.002 &&
                LeftHanded.Vector3.Distance(point(duration - s.TIME_STEP), point(duration)) /
                    s.TIME_STEP < 0.002 &&
                DeltaKinematics.inverse(point(duration / 3)).reachable,
                'Delta reference path ' + name + ' is not smooth.');
        }
        results.push({ test: 'Smooth reference paths', passed: true });

        s.resetSimulation();
        s.setDemo(false);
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

        const heldPosition = s.robot.platform.position.clone();
        s.targetPosition.set(2, 2, 2);
        s.solveTarget(true);
        advance(1);
        check(!s.targetReachable && platformError(heldPosition) < 0.001,
            'Unreachable manual target moved the Delta platform.');
        results.push({ test: 'Unreachable manual target holds position', passed: true });

        s.resetSimulation();
        s.setDemo(true);
        const demo = advance(60, function () { return s.task.active; });
        check(s.task.state === 'SUCCESS' && s.task.successes === 1,
            'Delta Auto Demo did not complete all trajectory stages.',
            { state: s.task.state, failure: s.task.lastFailure });
        check(demo.maximumTrackingError < 0.005 && demo.maximumConstraintError < 0.003 &&
            demo.maximumOrientationError < 1 && demo.maximumCommandSpeed < 0.4,
            'Delta Auto Demo did not track its reference path smoothly.', demo);
        const cycleSeconds = s.task.elapsed;
        advance(2);
        check(platformError(DeltaKinematics.homePosition) < 0.003 &&
            s.quaternionAngle(LeftHanded.Quaternion.Identity(), s.robot.platform.rotationQuaternion) < 1,
            'Delta platform did not finish at home with a level orientation.');
        results.push({
            test: 'Full Delta Auto Demo',
            cycleSeconds: cycleSeconds,
            maximumTrackingErrorMeters: demo.maximumTrackingError,
            maximumConstraintErrorMeters: demo.maximumConstraintError,
            maximumCommandSpeedMetersPerSecond: demo.maximumCommandSpeed,
            finalPositionErrorMeters: platformError(DeltaKinematics.homePosition)
        });

        s.resetSimulation();
        advance(60, function () {
            return !(s.task.state === 'CIRCLE' && s.demoPhase === 'trace' && s.patternTime > 3);
        });
        s.setDemo(false);
        const before = s.task.elapsed;
        const pausedTime = s.patternTime;
        const paused = advance(2);
        check(s.task.elapsed === before, 'Paused Delta task advanced its state machine.');
        check(s.patternTime - pausedTime < 0.5 && paused.maximumTrackingError < 0.005 &&
            s.bodyVelocity(s.robot.platformBody).length() < 0.005,
            'Pausing did not bring the Delta platform to a smooth stop.', paused);
        s.task.step();
        s.world.step();
        check(s.task.elapsed > before, 'Step Task did not advance the Delta state machine.');
        s.setDemo(true);
        const resumed = advance(60, function () { return s.task.active; });
        check(s.task.state === 'SUCCESS' && resumed.maximumTrackingError < 0.005,
            'Delta Auto Demo did not resume smoothly after a pause.', resumed);
        results.push({ test: 'Pause, step and resume controls', passed: true });

        s.resetSimulation();
        advance(3);
        s.robot.joints.forEach(function (joint) {
            joint.torque = 0;
            s.Articulation.setTorque(joint.record, 0);
        });
        advance(5);
        check(s.task.state === 'FAIL' && s.task.lastFailure === 'Platform lost the commanded path' &&
            s.robot.joints.every(function (joint) {
                return s.getJointAngle(joint) <= DeltaKinematics.geometry.maxAngle + 1;
            }), 'Torque loss was not reported as a tracking failure.',
            { state: s.task.state, failure: s.task.lastFailure });
        results.push({ test: 'Torque loss failure', failure: s.task.lastFailure });

        s.resetSimulation();
        s.setDemo(true);
        let maxPosition = 0;
        advance(600, function () {
            for (const body of s.robot.bodies) {
                const pose = body.actor.getGlobalPose().p;
                const position = Math.hypot(pose.x, pose.y, pose.z);
                const turn = body.dynamic ? body.actor.getAngularVelocity() : { x: 0, y: 0, z: 0 };
                const angularSpeed = Math.hypot(turn.x, turn.y, turn.z);
                check(Number.isFinite(position) && Number.isFinite(angularSpeed),
                    'Delta Robot produced a non-finite state.');
                maxPosition = Math.max(maxPosition, position);
            }
        });
        check(maxPosition < 6, 'Delta Robot state diverged.');
        results.push({ test: 'Ten simulated minutes', maximumPositionMeters: maxPosition });

        s.resetSimulation();
        const first = JSON.stringify(s.counts());
        for (let i = 0; i < 20; i++) {
            s.resetSimulation();
            s.setDemo(false);
        }
        s.resetSimulation();
        check(JSON.stringify(s.counts()) === first, 'Reset leaked Delta shapes or meshes.', [first, s.counts()]);
        check(s.task.state === 'HOME' && s.task.successes === 0 && s.task.failures === 0 &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked,
            'Reset did not restore Delta demo defaults.');
        results.push({ test: 'Twenty resets', counts: JSON.parse(first) });

        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
