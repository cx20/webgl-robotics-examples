export function runRobotArm6DofTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function input(id, value) {
        const element = document.getElementById(id);
        element.value = value;
        element.dispatchEvent(new Event('input', { bubbles: true }));
    }
    function toggle(id, checked) {
        const element = document.getElementById(id);
        element.checked = checked;
        element.dispatchEvent(new Event('change', { bubbles: true }));
    }
    function resetManual() {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
    }
    s.stopLoop();
    try {
        const map = JSON.parse(document.querySelector('script[type="importmap"]').textContent).imports;
        check(map.playcanvas.includes('playcanvas@' + s.PLAYCANVAS_VERSION + '/') &&
            Object.values(s.AMMO_URLS).every(function (url) {
                return url.includes('/engine@' + s.PLAYCANVAS_VERSION + '/');
            }), 'PlayCanvas and Ammo are not pinned to the matching tag.');
        results.push({ test: 'Pinned PlayCanvas and Ammo assets', version: s.PLAYCANVAS_VERSION });

        for (const [index, target] of [[0, 90], [1, 45], [2, -60],
            [3, 100], [4, -80], [5, 135]]) {
            resetManual();
            input('J' + (index + 1) + '-target', target);
            s.advanceFixed(12);
            const errors = s.robot.joints.map(function (joint) {
                return Math.abs(s.getJointAngle(joint) - joint.target);
            });
            check(Math.max(...errors) < 1.25,
                'Independent target did not settle.', errors);
            results.push({ test: 'J' + (index + 1) + ' target', errorDegrees: Math.max(...errors) });
        }

        for (const pose of Object.keys(s.POSES)) {
            resetManual();
            s.applyPose(pose);
            s.advanceFixed(14);
            const error = Math.max(...s.robot.joints.map(function (joint) {
                return Math.abs(s.getJointAngle(joint) - joint.target);
            }));
            check(error < 1.25, 'Pose ' + pose + ' did not settle.', error);
        }
        results.push({ test: 'Four pose presets' });

        let largestOvershoot = 0;
        for (let jointIndex = 0; jointIndex < 6; jointIndex++) {
            for (const sign of [-1, 1]) {
                resetManual();
                toggle('gravity', false);
                s.robot.bodies.forEach(function (body) {
                    if (body.rigidbody.mass > 0) {
                        body.rigidbody.mask = 0;
                    }
                });
                const joint = s.robot.joints[jointIndex];
                const limit = sign < 0 ? joint.spec.min : joint.spec.max;
                s.advanceFixed(3);
                for (let tick = 0; tick < Math.round(12 / s.TIME_STEP); tick++) {
                    s.updateMotors(s.TIME_STEP);
                    joint.entity.joint.motorSpeed = sign * joint.spec.speed;
                    joint.entity.joint.maxMotorForce = joint.spec.torque;
                    s.app.systems.rigidbody.step(s.TIME_STEP);
                }
                const value = s.getJointAngle(joint);
                largestOvershoot = Math.max(
                    largestOvershoot, joint.spec.min - value, value - joint.spec.max);
                check(Math.abs(value - limit) < 1.5,
                    'Hinge did not reach its physical stop.', [joint.spec.name, value]);
            }
        }
        check(largestOvershoot < 1.5, 'Hinge limit overshoot was excessive.', largestOvershoot);
        results.push({ test: 'Twelve Hinge stops', maxOvershootDegrees: largestOvershoot });

        resetManual();
        toggle('gravity', false);
        input('J3-torque', 0);
        s.advanceFixed(2);
        const weightless = Math.abs(s.getJointAngle(s.robot.joints[2]) - 60);
        toggle('gravity', true);
        s.advanceFixed(3);
        const released = Math.abs(s.getJointAngle(s.robot.joints[2]) - 60);
        check(weightless < 0.2 && released > 10,
            'Gravity or torque cap did not affect the Hinge.', [weightless, released]);

        const poses = [];
        for (const fps of [30, 60, 144]) {
            resetManual();
            s.setDemo(true);
            for (let frame = 0; frame < fps * 20; frame++) {
                s.advanceFrame(1000 / fps);
            }
            poses.push(s.robot.joints.map(s.getJointAngle));
        }
        const frameError = Math.max(...poses.flatMap(function (pose) {
            return pose.map(function (value, index) {
                return Math.abs(value - poses[0][index]);
            });
        }));
        check(frameError < 0.12, 'Fixed physics depends on render frame rate.', poses);
        results.push({ test: '30 / 60 / 144 FPS', maxDifferenceDegrees: frameError });

        resetManual();
        s.setDemo(true);
        let maxGap = 0;
        s.advanceFixed(600, function (tick) {
            if (tick % 24) {
                return;
            }
            s.robot.joints.forEach(function (joint) {
                const value = s.getJointAngle(joint);
                check(Number.isFinite(value) &&
                    value >= joint.spec.min - 1.5 && value <= joint.spec.max + 1.5,
                'Joint became unstable.', [joint.spec.name, value]);
                maxGap = Math.max(maxGap, s.jointAnchorGap(joint));
            });
        });
        check(maxGap < 0.01, 'Hinge anchors separated.', maxGap);
        results.push({ test: 'Ten simulated minutes', maxAnchorGapMeters: maxGap });

        s.setPhysicsShapes(true);
        const initial = JSON.stringify(s.counts());
        for (let index = 0; index < 10; index++) {
            s.resetSimulation();
            s.advanceFixed(0.1);
        }
        check(JSON.stringify(s.counts()) === initial, 'Reset leaked physics or render objects.',
            [initial, s.counts()]);
        check(s.autoDemo && document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            document.getElementById('gravity').checked, 'Reset did not restore defaults.');
        results.push({ test: 'Ten resets', counts: JSON.parse(initial) });
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
