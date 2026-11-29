// Run from the three.js + PhysX FK sample's browser console; no test framework or build is required.
export function runForwardKinematicsTests() {
    const s = window.sample;
    // LeftHanded and RobotKinematics are globals of the classic scripts of the page.
    const LH = LeftHanded;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function advance(seconds, inspect) {
        for (let i = 0; i < Math.round(seconds / s.TIME_STEP); i++) {
            s.world.step();
            if (inspect) {
                inspect(i);
            }
        }
    }
    function setTarget(index, value) {
        const element = document.getElementById(s.JOINT_SPECS[index].name + '-target');
        element.value = value;
        element.dispatchEvent(new Event('input', { bubbles: true }));
    }
    function toggle(id, checked) {
        const element = document.getElementById(id);
        element.checked = checked;
        element.dispatchEvent(new Event('change', { bubbles: true }));
    }
    function resetForTest() {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
    }
    // The FK of the measured joint angles against the tool of the bodies.
    function comparison() {
        s.updateReadouts();
        return s.robot.fkError;
    }
    s.stopLoop();
    try {
        // Commands start and stop without a jump in speed, and the arm follows
        // the moving Auto Demo target without lag.
        {
            s.resetSimulation();
            s.setDemo(false);
            const rates = s.robot.joints.map(function () { return 0; });
            let maximumRateStep = 0;
            const watch = function () {
                s.robot.joints.forEach(function (joint, index) {
                    maximumRateStep = Math.max(maximumRateStep, Math.abs(joint.commandRate - rates[index]));
                    rates[index] = joint.commandRate;
                });
            };
            setTarget(0, 120);
            advance(6, watch);
            s.applyPose('folded');
            advance(8, watch);
            s.setDemo(true);
            let maximumLag = 0;
            advance(30, function () {
                watch();
                if (s.demoTime > 6) {
                    for (const joint of s.robot.joints) {
                        maximumLag = Math.max(maximumLag, Math.abs(joint.target - s.getJointAngle(joint)));
                    }
                }
            });
            check(maximumRateStep < 6 && maximumLag < 2.5, 'Joint commands were not smooth or lagged.', [maximumRateStep, maximumLag]);
            results.push({ test: 'Smooth joint commands', maximumRateStepDegreesPerSecond: maximumRateStep,
                maximumDemoLagDegrees: maximumLag });
        }

        // The forward kinematics are those of the Babylon.js sample.
        {
            const zero = RobotKinematics.forward([0, 0, 0, 0, 0, 0]);
            check(LH.Vector3.Distance(zero.position, new LH.Vector3(0, 3.7, 0)) < 1e-9 &&
                Math.abs(LH.Quaternion.Dot(zero.rotation, LH.Quaternion.Identity())) > 0.999999 &&
                zero.frames.length === 6, 'FK zero pose is not the known vertical tool position.');
            const turned = RobotKinematics.forward([90, 0, 0, 0, 0, 0]);
            check(LH.Vector3.Distance(turned.position, zero.position) < 1e-9, 'Base yaw changed the vertical tool position.');
            // J2 at +90 deg leans the arm towards +X in the left-handed frame.
            const leaned = RobotKinematics.forward([0, 90, 0, 0, 0, 0]);
            check(LH.Vector3.Distance(leaned.position, new LH.Vector3(-3.1, 0.6, 0)) < 1e-9, 'J2 leans the arm the wrong way.',
                leaned.position.asArray());
            results.push({ test: 'Known FK poses', zero: zero.position.asArray(), shoulder90: leaned.position.asArray() });
        }

        for (const [index, target] of [[0, 90], [1, 45], [2, -60], [3, 100], [4, -80], [5, 135]]) {
            resetForTest();
            setTarget(index, target);
            advance(10);
            const result = comparison();
            check(result.position < 0.001 && result.orientation < 0.1, 'FK and physics tool poses differ.', result);
            results.push({ test: 'J' + (index + 1) + ' target ' + target, positionErrorMeters: result.position,
                orientationErrorDegrees: result.orientation });
        }

        for (const pose of Object.keys(s.POSES)) {
            resetForTest();
            s.applyPose(pose);
            advance(12);
            const result = comparison();
            check(result.position < 0.001 && result.orientation < 0.1, 'FK and physics differ in pose ' + pose + '.', result);
            results.push({ test: pose + ' pose', positionErrorMeters: result.position, orientationErrorDegrees: result.orientation });
        }

        // The marker shows the FK pose, converted into the mirrored scene.
        {
            resetForTest();
            s.applyPose('horizontal');
            advance(12);
            s.updateReadouts();
            const fk = RobotKinematics.forward(s.robot.joints.map(s.getJointAngle));
            const marker = s.robot.fk.marker.position;
            check(Math.abs(marker.x - fk.position.x) < 1e-9 && Math.abs(marker.y - fk.position.y) < 1e-9 &&
                Math.abs(marker.z + fk.position.z) < 1e-9, 'The FK marker is not at the FK pose.');
            results.push({ test: 'FK marker', position: [marker.x, marker.y, marker.z] });
        }

        resetForTest();
        s.setDemo(true);
        let maxPositionError = 0;
        let maxOrientationError = 0;
        advance(600, function (tick) {
            if (tick % 8 !== 0) {
                return;
            }
            const result = comparison();
            maxPositionError = Math.max(maxPositionError, result.position);
            maxOrientationError = Math.max(maxOrientationError, result.orientation);
            check(Number.isFinite(maxPositionError) && Number.isFinite(maxOrientationError), 'FK comparison became non-finite.');
        });
        check(maxPositionError < 0.001 && maxOrientationError < 0.1, 'FK comparison exceeded tolerance during the soak test.',
            [maxPositionError, maxOrientationError]);
        results.push({ test: 'Ten simulated minutes', maxPositionErrorMeters: maxPositionError,
            maxOrientationErrorDegrees: maxOrientationError });

        // Frame rates.
        {
            const poses = [];
            for (const fps of [30, 60, 144]) {
                resetForTest();
                s.setDemo(true);
                for (let frame = 0; frame < fps * 20; frame++) {
                    s.advanceFrame(1000 / fps);
                }
                poses.push(s.robot.joints.map(s.getJointAngle));
            }
            const frameError = Math.max(...poses.flatMap(function (pose) {
                return pose.map(function (value, index) { return Math.abs(value - poses[0][index]); });
            }));
            check(frameError < 1e-6, 'Physics depends on the render frame rate.', poses);
            results.push({ test: '30 / 60 / 144 FPS', maxDifferenceDegrees: frameError });
        }

        // Toggles and resets.
        resetForTest();
        s.setPhysicsShapes(true);
        const first = JSON.stringify(s.counts());
        const initialMarker = s.robot.fk.marker;
        toggle('fk-axes', false);
        toggle('trail', false);
        check(!s.robot.fk.axes.visible && !s.robot.fk.trail.line.visible, 'FK visualization toggles failed.');
        for (let i = 0; i < 20; i++) {
            s.resetSimulation();
            advance(0.1);
        }
        check(JSON.stringify(s.counts()) === first && initialMarker !== s.robot.fk.marker,
            'Reset leaked shapes or meshes, or did not rebuild the FK visualization.', [first, s.counts()]);
        check(document.getElementById('fk-axes').checked && document.getElementById('trail').checked &&
            s.robot.fk.axes.visible && s.robot.fk.trail.line.visible && s.autoDemo &&
            document.getElementById('demo').checked && document.getElementById('shapes').checked,
            'Reset did not restore default controls.');
        results.push({ test: 'Twenty resets and FK controls', counts: JSON.parse(first) });
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
