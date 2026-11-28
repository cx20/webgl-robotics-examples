// Run from the Delta Robot sample's browser console; no test framework or build is required.
export function runDeltaRobotTests() {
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
    function runTarget(target, seconds) {
        setDemo(false);
        targetPosition.copyFrom(target);
        const result = solveTarget(true);
        const samples = [];
        for (let i = 0; i < seconds / TIME_STEP; i++) {
            scene._advancePhysicsEngineStep(TIME_STEP * 1000);
            if (i >= (seconds - 2) / TIME_STEP && i % 12 === 0) {
                samples.push({
                    position: robot.platform.position.clone(),
                    speed: robot.platformAggregate.body.getLinearVelocity().length(),
                    angles: robot.joints.map(getJointAngle)
                });
            }
        }
        updateReadouts();
        const speedRms = Math.sqrt(samples.reduce(function (sum, sample) {
            return sum + sample.speed * sample.speed;
        }, 0) / samples.length);
        return {
            reachable: result.reachable,
            positionError: BABYLON.Vector3.Distance(targetPosition, robot.platform.position),
            orientationError: quaternionAngle(
                BABYLON.Quaternion.Identity(), robot.platform.rotationQuaternion),
            constraintError: constraintError(),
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

        resetSimulation();
        setDemo(false);
        const tracking = runTarget(offsetTarget, 8);
        check(tracking.reachable && tracking.positionError < 0.15 &&
            tracking.orientationError < 3 && tracking.constraintError < 0.12,
            'Physical Delta platform did not track the analytic target.');
        check(tracking.settledSpeedRms < 0.08 &&
            tracking.settledPositionRange.every(function (range) { return range < 0.03; }) &&
            tracking.settledAngleRange.every(function (range) { return range < 6; }),
            'Delta platform did not settle without visible jitter.');
        results.push({
            test: 'Physical XYZ tracking',
            positionErrorMeters: tracking.positionError,
            orientationErrorDegrees: tracking.orientationError,
            constraintErrorMeters: tracking.constraintError,
            settledSpeedRmsMetersPerSecond: tracking.settledSpeedRms,
            settledPositionRangeMeters: tracking.settledPositionRange,
            settledAngleRangeDegrees: tracking.settledAngleRange
        });

        resetSimulation();
        setDemo(true);
        for (let i = 0; i < 50 / TIME_STEP && task.active; i++) {
            scene._advancePhysicsEngineStep(TIME_STEP * 1000);
        }
        check(task.state === 'SUCCESS' && task.successes === 1,
            'Delta Auto Demo did not complete all trajectory stages.');
        check(BABYLON.Vector3.Distance(
            DeltaKinematics.homePosition, robot.platform.position) < 0.15 &&
            quaternionAngle(BABYLON.Quaternion.Identity(), robot.platform.rotationQuaternion) < 3,
            'Delta platform did not finish near home with a level orientation.');
        results.push({
            test: 'Full Delta Auto Demo',
            cycleSeconds: task.elapsed,
            finalPositionErrorMeters: BABYLON.Vector3.Distance(
                DeltaKinematics.homePosition, robot.platform.position)
        });

        resetSimulation();
        task.pause();
        const before = task.elapsed;
        advance(2);
        check(task.elapsed === before, 'Paused Delta task advanced its state machine.');
        task.step();
        scene._advancePhysicsEngineStep(TIME_STEP * 1000);
        check(task.elapsed > before, 'Step Task did not advance the Delta state machine.');
        results.push({ test: 'Pause and step controls', passed: true });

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
        console.table(results);
        return results;
    } finally {
        resetSimulation();
        engine.runRenderLoop(function () { scene.render(); });
    }
}
