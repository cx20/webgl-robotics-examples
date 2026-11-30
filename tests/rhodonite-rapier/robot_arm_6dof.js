export function runRobotArm6DofTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined
                ? '' : ' ' + JSON.stringify(details)));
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
        const imports = JSON.parse(
            document.querySelector('script[type="importmap"]').textContent).imports;
        check(imports.rhodonite.includes('rhodonite@' +
            s.RHODONITE_VERSION + '/') &&
            imports.rapier3d.includes('rapier3d-compat@' +
            s.RAPIER_VERSION + '/'),
        'Rhodonite and Rapier versions are not pinned.', imports);
        results.push({
            test: 'Pinned ESM dependencies',
            rhodonite: s.RHODONITE_VERSION,
            rapier: s.RAPIER_VERSION
        });

        for (const [index, target] of [
            [0, 90], [1, 45], [2, -60],
            [3, 100], [4, -80], [5, 135]
        ]) {
            resetManual();
            input('J' + (index + 1) + '-target', target);
            s.advanceFixed(12);
            const error = Math.max(...s.robot.joints.map(function (joint) {
                return Math.abs(s.getJointAngle(joint) - joint.target);
            }));
            check(error < 0.2, 'Independent six-axis target did not settle.',
                error);
        }
        for (const pose of Object.keys(s.POSES)) {
            resetManual();
            s.applyPose(pose);
            s.advanceFixed(14);
            const error = Math.max(...s.robot.joints.map(function (joint) {
                return Math.abs(s.getJointAngle(joint) - joint.target);
            }));
            check(error < 0.2, 'Pose preset did not settle: ' + pose, error);
        }
        results.push({ test: 'Independent controls and pose presets' });

        let limitOvershoot = 0;
        for (let index = 0; index < s.robot.joints.length; index++) {
            for (const sign of [-1, 1]) {
                resetManual();
                toggle('gravity', false);
                const joint = s.robot.joints[index];
                s.advanceFixed(1);
                for (let tick = 0; tick < 10 / s.TIME_STEP; tick++) {
                    s.updateMotors(s.TIME_STEP);
                    joint.joint.configureMotorVelocity(sign * 2, 2000);
                    joint.joint.setMotorMaxForce(1000);
                    s.world.step();
                }
                const angle = s.getJointAngle(joint);
                limitOvershoot = Math.max(limitOvershoot,
                    joint.spec.min - angle, angle - joint.spec.max);
                const limit = sign < 0 ? joint.spec.min : joint.spec.max;
                check(Math.abs(angle - limit) < 0.1,
                    'Rapier revolute joint missed its physical stop.',
                    [joint.spec.name, angle, limit]);
            }
        }
        results.push({
            test: 'Twelve physical stops',
            maxOvershootDegrees: limitOvershoot
        });

        resetManual();
        toggle('gravity', false);
        input('J3-torque', 0);
        s.advanceFixed(2);
        const weightless = Math.abs(
            s.getJointAngle(s.robot.joints[2]) - 60);
        toggle('gravity', true);
        s.advanceFixed(3);
        const released = Math.abs(
            s.getJointAngle(s.robot.joints[2]) - 60);
        check(weightless < 0.2 && released > 10,
            'Gravity or the torque cap did not affect the joint.',
            [weightless, released]);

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
        check(frameError < 0.1,
            'Physics depends on render frame rate.', poses);
        results.push({
            test: '30 / 60 / 144 FPS',
            maxDifferenceDegrees: frameError
        });

        resetManual();
        s.setDemo(true);
        let maxGap = 0;
        s.advanceFixed(600, function (tick) {
            if (tick % 24) return;
            for (const joint of s.robot.joints) {
                const angle = s.getJointAngle(joint);
                check(Number.isFinite(angle) &&
                    angle >= joint.spec.min - 0.1 &&
                    angle <= joint.spec.max + 0.1,
                'Joint became unstable.', [joint.spec.name, angle]);
                maxGap = Math.max(maxGap, s.jointAnchorGap(joint));
            }
        });
        check(maxGap < 0.001, 'Impulse-joint anchors separated.', maxGap);
        results.push({
            test: 'Ten simulated minutes',
            maxAnchorGapMeters: maxGap
        });

        s.setPhysicsShapes(true);
        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 10; index++) {
            s.resetSimulation();
            s.advanceFixed(0.1);
        }
        check(JSON.stringify(s.counts()) === first,
            'Reset leaked Rhodonite entities or Rapier objects.',
            [first, s.counts()]);
        check(s.autoDemo && document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            document.getElementById('gravity').checked,
        'Reset did not restore six-axis defaults.');
        results.push({ test: 'Ten resets', counts: JSON.parse(first) });
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
