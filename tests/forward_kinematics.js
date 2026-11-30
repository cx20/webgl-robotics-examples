// Run from the FK sample's browser console; no test framework or build is required.
export function runForwardKinematicsTests() {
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
    }
    function setTarget(index, value) {
        const element = document.getElementById(JOINT_SPECS[index].name + '-target');
        element.value = value;
        element.dispatchEvent(new Event('input', { bubbles: true }));
    }
    function resetForTest() {
        resetSimulation();
        setDemo(false);
        setPhysicsShapes(false);
    }
    function physicalToolPose() {
        robot.tool.computeWorldMatrix(true);
        return {
            position: robot.tool.getAbsolutePosition().add(
                rotate(new BABYLON.Vector3(0, 0.08, 0), robot.tool.rotationQuaternion)),
            rotation: robot.tool.rotationQuaternion
        };
    }
    function comparison() {
        const angles = robot.joints.map(getJointAngle);
        const fk = RobotKinematics.forward(angles);
        const physical = physicalToolPose();
        return {
            fk: fk,
            physical: physical,
            positionError: BABYLON.Vector3.Distance(fk.position, physical.position),
            orientationError: 2 * Math.acos(BABYLON.Scalar.Clamp(
                Math.abs(BABYLON.Quaternion.Dot(fk.rotation, physical.rotation)), 0, 1)) / DEG
        };
    }
    engine.stopRenderLoop();
    try {
        // Commands start and stop without a jump in speed, and the arm follows
        // the moving Auto Demo target without lag.
        {
            resetSimulation();
            setDemo(false);
            const rates = robot.joints.map(function () { return 0; });
            let maximumRateStep = 0;
            const watch = function () {
                robot.joints.forEach(function (joint, index) {
                    maximumRateStep = Math.max(
                        maximumRateStep, Math.abs(joint.commandRate - rates[index]));
                    rates[index] = joint.commandRate;
                });
            };
            const slider = document.getElementById('J1-target');
            slider.value = 120;
            slider.dispatchEvent(new Event('input', { bubbles: true }));
            advance(6, watch);
            applyPose('folded');
            advance(8, watch);
            setDemo(true);
            let maximumLag = 0;
            advance(30, function () {
                watch();
                // The arm first has to catch up with the demo target.
                if (demoTime > 6) {
                    for (const joint of robot.joints) {
                        maximumLag = Math.max(
                            maximumLag, Math.abs(joint.target - getJointAngle(joint)));
                    }
                }
            });
            check(maximumRateStep < 6 && maximumLag < 2.5,
                'Joint commands were not smooth or lagged behind the Auto Demo target: ' +
                maximumRateStep.toFixed(2) + ' deg/s per step, ' + maximumLag.toFixed(2) + ' deg.');
            results.push({
                test: 'Smooth joint commands',
                maximumRateStepDegreesPerSecond: maximumRateStep,
                maximumDemoLagDegrees: maximumLag
            });
        }

        const zero = RobotKinematics.forward([0, 0, 0, 0, 0, 0]);
        check(BABYLON.Vector3.Distance(zero.position, new BABYLON.Vector3(0, 3.7, 0)) < 1e-9,
            'FK zero pose is not the known vertical tool position.');
        check(Math.abs(BABYLON.Quaternion.Dot(zero.rotation, BABYLON.Quaternion.Identity())) > 0.999999,
            'FK zero pose is not the identity orientation.');
        check(zero.frames.length === 6, 'FK did not return all six joint frames.');
        results.push({ test: 'Known zero pose', position: zero.position.asArray() });

        const bent = RobotKinematics.forward([90, 0, 0, 0, 0, 0]);
        const vertical = RobotKinematics.forward([0, 0, 0, 0, 0, 0]);
        check(BABYLON.Vector3.Distance(bent.position, vertical.position) < 1e-9,
            'Base yaw changed the vertical tool position.');
        results.push({ test: 'Base yaw invariance', passed: true });

        for (const [index, target] of [[0, 90], [1, 45], [2, -60], [3, 100], [4, -80], [5, 135]]) {
            resetForTest();
            setTarget(index, target);
            advance(10);
            const result = comparison();
            check(result.positionError < 0.075 && result.orientationError < 3,
                'FK and physics tool poses differ beyond tolerance.');
            results.push({
                test: 'J' + (index + 1) + ' target ' + target,
                positionErrorMeters: result.positionError,
                orientationErrorDegrees: result.orientationError
            });
        }

        for (const pose of Object.keys(POSES)) {
            resetForTest();
            applyPose(pose);
            advance(12);
            const result = comparison();
            check(result.positionError < 0.075 && result.orientationError < 3,
                'FK and physics differ in pose ' + pose + '.');
            results.push({
                test: pose + ' pose',
                positionErrorMeters: result.positionError,
                orientationErrorDegrees: result.orientationError
            });
        }

        resetForTest();
        setDemo(true);
        let maxPositionError = 0;
        let maxOrientationError = 0;
        advance(600, function () {
            const result = comparison();
            maxPositionError = Math.max(maxPositionError, result.positionError);
            maxOrientationError = Math.max(maxOrientationError, result.orientationError);
            check(Number.isFinite(maxPositionError) && Number.isFinite(maxOrientationError),
                'FK comparison became non-finite.');
        });
        check(maxPositionError < 0.1 && maxOrientationError < 4,
            'FK comparison exceeded tolerance during the soak test.');
        results.push({
            test: 'Ten simulated minutes',
            maxPositionErrorMeters: maxPositionError,
            maxOrientationErrorDegrees: maxOrientationError
        });

        resetForTest();
        const sampleFK = RobotKinematics.forward([35, 0, 0, 0, 0, 0]);
        const markerError = BABYLON.Vector3.Distance(fkMarker.position, sampleFK.position);
        check(Number.isFinite(markerError), 'FK marker has no finite position.');
        const initialMarker = fkMarker;
        const initialAxes = fkAxes;
        const initialTrail = fkTrail;
        const axesToggle = document.getElementById('fk-axes');
        axesToggle.checked = false;
        axesToggle.dispatchEvent(new Event('change', { bubbles: true }));
        const trailToggle = document.getElementById('trail');
        trailToggle.checked = false;
        trailToggle.dispatchEvent(new Event('change', { bubbles: true }));
        check(!fkAxes.isEnabled() && !fkTrail.isEnabled(), 'FK visualization toggles failed.');
        for (let i = 0; i < 20; i++) {
            resetForTest();
        }
        check(scene.getPhysicsEngine().getBodies().length === 9 && scene.meshes.length === 21,
            'Reset leaked bodies, meshes or FK visualization objects.');
        check(initialMarker !== fkMarker && initialAxes !== fkAxes && initialTrail !== fkTrail,
            'Reset did not rebuild FK visualization.');
        resetSimulation();
        check(axesToggle.checked && trailToggle.checked &&
            autoDemo && document.getElementById('demo').checked &&
            document.getElementById('shapes').checked, 'Reset did not restore default controls.');
        results.push({ test: 'Twenty resets and FK controls', passed: true });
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
