// Run from the sample's browser console; no test framework or build is required.
export function runRobotArmTests() {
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
    function input(id, value) {
        const element = document.getElementById(id);
        element.value = value;
        element.dispatchEvent(new Event('input', { bubbles: true }));
    }
    function resetForTest() {
        resetSimulation();
        setDemo(false);
        setPhysicsShapes(false);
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

        const loadedHavokUrl = Array.from(document.scripts)
            .find(function (entry) { return entry.src.includes('HavokPhysics_umd.js'); }).src;
        check(RoboticsCdn.havokFile('HavokPhysics.wasm').includes(
            'havok@' + RoboticsCdn.havokVersion + '/lib/umd/'),
        'Havok WASM URL was not derived from the loaded Havok script.');
        check(loadedHavokUrl.includes('havok@' + RoboticsCdn.havokVersion + '/'),
            'Loaded Havok script version does not match the derived WASM version.');
        check(RoboticsCdn.shaderFile('glslang/glslang.js').includes(
            'Babylon.js@' + RoboticsCdn.babylonVersion + '/'),
        'WebGPU shader URL does not use the loaded Babylon.js version.');
        results.push({
            test: 'Derived CDN asset URLs',
            babylon: RoboticsCdn.babylonVersion,
            havok: RoboticsCdn.havokVersion
        });

        for (const [index, target] of [[0, 90], [0, -120], [1, 45], [2, -60]]) {
            resetForTest();
            input(JOINT_SPECS[index].name + '-target', target);
            advance(8);
            const error = Math.max(...robot.joints.map(function (joint) {
                return Math.abs(getJointAngle(joint) - joint.target);
            }));
            check(error < 0.1, 'Independent joint tracking exceeded 0.1 deg.');
            results.push({ test: JOINT_SPECS[index].name + ' target ' + target, errorDegrees: error });
        }

        let maxOvershoot = 0;
        for (let index = 0; index < 3; index++) {
            for (const sign of [-1, 1]) {
                resetForTest();
                robot.joints.forEach(function (joint) { joint.target = 0; });
                advance(5);
                const joint = robot.joints[index];
                // Override the controller, not the physical limits, to test the actual hard stops.
                const observer = scene.onBeforePhysicsObservable.add(function () {
                    joint.constraint.setAxisMotorTarget(joint.motorAxis, sign * 0.8);
                });
                advance(12, function () {
                    const angle = getJointAngle(joint);
                    maxOvershoot = Math.max(maxOvershoot, joint.spec.min - angle, angle - joint.spec.max);
                });
                scene.onBeforePhysicsObservable.remove(observer);
                const limit = sign < 0 ? joint.spec.min : joint.spec.max;
                check(Math.abs(getJointAngle(joint) - limit) < 1, 'Joint did not reach its physical stop.');
            }
        }
        check(maxOvershoot < 1, 'Physical joint limit overshoot exceeded 1 deg.');
        results.push({ test: 'Six physical stops', maxOvershootDegrees: maxOvershoot });

        const errors = [];
        for (const [gravity, torque] of [[false, 0], [true, 0], [true, 90]]) {
            resetForTest();
            const toggle = document.getElementById('gravity');
            toggle.checked = gravity;
            toggle.dispatchEvent(new Event('change', { bubbles: true }));
            input('J2-torque', torque);
            advance(2);
            errors.push(Math.abs(getJointAngle(robot.joints[1]) + 25));
        }
        check(errors[0] < 0.1 && errors[1] > 20 && errors[2] < 0.1, 'Gravity or motor output cap has no effect.');
        results.push({ test: 'Gravity and torque', errorsDegrees: errors });

        const poses = [];
        for (const fps of [30, 60, 144]) {
            resetForTest();
            setDemo(true);
            for (let frame = 0; frame < fps * 20; frame++) {
                scene._advancePhysicsEngineStep(1000 / fps);
            }
            poses.push(robot.joints.map(getJointAngle));
        }
        const frameError = Math.max(...poses.flatMap(function (pose) {
            return pose.map(function (angle, index) { return Math.abs(angle - poses[0][index]); });
        }));
        check(frameError < 0.1, 'Physics depends on the render frame rate.');
        results.push({ test: '30 / 60 / 144 FPS', maxDifferenceDegrees: frameError });

        resetForTest();
        setDemo(true);
        let maxGap = 0;
        advance(600, function () {
            for (const joint of robot.joints) {
                const angle = getJointAngle(joint);
                check(Number.isFinite(angle) && angle >= joint.spec.min - 1 && angle <= joint.spec.max + 1,
                    'Unstable or out-of-range joint.');
                const a = joint.parent.position.add(rotate(joint.constraint.options.pivotA, joint.parent.rotationQuaternion));
                const b = joint.child.position.add(rotate(joint.constraint.options.pivotB, joint.child.rotationQuaternion));
                maxGap = Math.max(maxGap, BABYLON.Vector3.Distance(a, b));
            }
            for (const aggregate of robot.aggregates) {
                const position = aggregate.transformNode.position.length();
                const speed = aggregate.body.getAngularVelocity().length();
                check(Number.isFinite(position) && position < 4 && Number.isFinite(speed) && speed < 10,
                    'Unstable body position or angular velocity.');
            }
        });
        check(maxGap < 0.01, 'Joint anchor separation exceeded 1 cm.');
        results.push({ test: 'Ten simulated minutes', maxAnchorGapMeters: maxGap });

        for (let i = 0; i < 20; i++) {
            setPhysicsShapes(true);
            resetForTest();
        }
        check(scene.getPhysicsEngine().getBodies().length === 6 && scene.meshes.length === 12,
            'Reset leaked bodies or meshes.');
        resetSimulation();
        check(autoDemo && document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            scene.getPhysicsEngine().gravity.y === -9.81 &&
            robot.joints.every(function (joint) {
                return Math.abs(getJointAngle(joint) - joint.spec.home) < 0.001 &&
                    joint.target === joint.spec.home && joint.torque === joint.spec.torque;
            }), 'Reset did not restore the initial state.');
        results.push({ test: 'Twenty resets', passed: true });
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
