// Run from the Rhodonite + Rapier Robot Arm sample's browser console.
export function runRobotArmTests() {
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
    function resetForTest() {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
    }
    function angle(joint) {
        return s.getJointAngle(joint);
    }

    s.stopLoop();
    try {
        const imports = JSON.parse(
            document.querySelector('script[type="importmap"]').textContent).imports;
        check(imports.rhodonite.includes('rhodonite@' + s.RHODONITE_VERSION + '/') &&
            imports.rapier3d.includes('rapier3d-compat@' + s.RAPIER_VERSION + '/'),
        'Rhodonite and Rapier versions are not pinned.', imports);
        results.push({
            test: 'Pinned Rhodonite and Rapier',
            rhodonite: s.RHODONITE_VERSION,
            rapier: s.RAPIER_VERSION
        });

        s.resetSimulation();
        s.setDemo(false);
        const rates = s.robot.joints.map(function () { return 0; });
        let maximumRateStep = 0;
        const watch = function () {
            s.robot.joints.forEach(function (joint, index) {
                maximumRateStep = Math.max(
                    maximumRateStep, Math.abs(joint.commandRate - rates[index]));
                rates[index] = joint.commandRate;
            });
        };
        input('J1-target', 120);
        s.advanceFixed(6, watch);
        s.setDemo(true);
        let maximumLag = 0;
        s.advanceFixed(30, function () {
            watch();
            if (s.demoTime > 6) {
                for (const joint of s.robot.joints) {
                    maximumLag = Math.max(
                        maximumLag, Math.abs(joint.target - angle(joint)));
                }
            }
        });
        check(maximumRateStep < 6 && maximumLag < 2.5,
            'Joint commands were not smooth or lagged behind Auto Demo.',
            [maximumRateStep, maximumLag]);
        results.push({
            test: 'Smooth joint commands',
            maximumRateStepDegreesPerSecond: maximumRateStep,
            maximumDemoLagDegrees: maximumLag
        });

        for (const [index, target] of [[0, 90], [0, -120], [1, 45], [2, -60]]) {
            resetForTest();
            input(s.JOINT_SPECS[index].name + '-target', target);
            s.advanceFixed(8);
            const error = Math.max(...s.robot.joints.map(function (joint) {
                return Math.abs(angle(joint) - joint.target);
            }));
            check(error < 0.1, 'Independent joint tracking exceeded 0.1 deg.', error);
            results.push({
                test: s.JOINT_SPECS[index].name + ' target ' + target,
                errorDegrees: error
            });
        }

        let maxOvershoot = 0;
        for (let index = 0; index < 3; index++) {
            for (const sign of [-1, 1]) {
                resetForTest();
                toggle('gravity', false);
                s.advanceFixed(2);
                const joint = s.robot.joints[index];
                for (let tick = 0; tick < Math.round(12 / s.TIME_STEP); tick++) {
                    s.updateMotors(s.TIME_STEP);
                    joint.joint.configureMotorVelocity(
                        sign * joint.spec.speed * Math.PI / 180, 2000);
                    joint.joint.setMotorMaxForce(1000);
                    s.world.step();
                    const value = angle(joint);
                    maxOvershoot = Math.max(
                        maxOvershoot, joint.spec.min - value, value - joint.spec.max);
                }
                const value = angle(joint);
                check(value >= joint.spec.min - 0.1 &&
                    value <= joint.spec.max + 0.1,
                'A physical joint range was exceeded.',
                [joint.spec.name, sign, value]);
            }
        }
        check(maxOvershoot < 0.1, 'Physical joint limit overshoot exceeded 0.1 deg.',
            maxOvershoot);
        results.push({ test: 'Six physical stops', maxOvershootDegrees: maxOvershoot });

        const gravityErrors = [];
        for (const [gravity, torque] of [[false, 0], [true, 0], [true, 90]]) {
            resetForTest();
            toggle('gravity', gravity);
            input('J2-torque', torque);
            s.advanceFixed(2);
            gravityErrors.push(Math.abs(angle(s.robot.joints[1]) + 25));
        }
        check(gravityErrors[0] < 0.1 && gravityErrors[1] > 20 &&
            gravityErrors[2] < 0.1,
        'Gravity or the motor torque cap has no effect.', gravityErrors);
        results.push({ test: 'Gravity and torque cap', errorsDegrees: gravityErrors });

        const poses = [];
        for (const fps of [30, 60, 144]) {
            resetForTest();
            s.setDemo(true);
            for (let frame = 0; frame < fps * 20; frame++) {
                s.advanceFrame(1000 / fps);
            }
            poses.push(s.robot.joints.map(angle));
        }
        const frameError = Math.max(...poses.flatMap(function (pose) {
            return pose.map(function (value, index) {
                return Math.abs(value - poses[0][index]);
            });
        }));
        check(frameError < 0.1, 'Physics depends on render frame rate.', poses);
        results.push({ test: '30 / 60 / 144 FPS', maxDifferenceDegrees: frameError });

        resetForTest();
        s.setDemo(true);
        let maxGap = 0;
        let maxPosition = 0;
        let maxAngularSpeed = 0;
        s.advanceFixed(600, function (tick) {
            if (tick % 24 !== 0) return;
            for (const joint of s.robot.joints) {
                const value = angle(joint);
                check(Number.isFinite(value) &&
                    value >= joint.spec.min - 0.1 &&
                    value <= joint.spec.max + 0.1,
                'Unstable or out-of-range joint.', [joint.spec.name, value]);
                maxGap = Math.max(maxGap, s.jointAnchorGap(joint));
            }
            for (const body of s.robot.bodies) {
                const position = body.body.translation();
                const velocity = body.body.angvel();
                const distance = Math.hypot(position.x, position.y, position.z);
                const speed = Math.hypot(velocity.x, velocity.y, velocity.z);
                check(Number.isFinite(distance) && distance < 4 &&
                    Number.isFinite(speed) && speed < 10,
                'Unstable rigid-body state.', body.options.name);
                maxPosition = Math.max(maxPosition, distance);
                maxAngularSpeed = Math.max(maxAngularSpeed, speed);
            }
        });
        check(maxGap < 0.001, 'Joint anchor separation exceeded 1 mm.', maxGap);
        results.push({
            test: 'Ten simulated minutes',
            maxAnchorGapMeters: maxGap,
            maxBodyDistanceMeters: maxPosition,
            maxAngularSpeedRadiansPerSecond: maxAngularSpeed
        });

        s.resetSimulation();
        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 20; index++) {
            resetForTest();
            s.advanceFixed(0.1);
        }
        check(JSON.stringify(s.counts()) === first,
            'Reset leaked Rhodonite entities or Rapier objects.',
            [first, s.counts()]);
        s.resetSimulation();
        check(s.autoDemo && document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            document.getElementById('gravity').checked &&
            Math.abs(s.world.gravity.y - s.GRAVITY) < 1e-6 &&
            s.robot.joints.every(function (joint) {
                return Math.abs(angle(joint) - joint.spec.home) < 0.001 &&
                    joint.target === joint.spec.home &&
                    joint.torque === joint.spec.torque;
            }),
        'Reset did not restore the initial state.');
        results.push({ test: 'Twenty resets', counts: JSON.parse(first) });

        check(document.getElementById('status').textContent.startsWith(s.renderer),
            'The status does not match the active Rhodonite renderer.');
        results.push({ test: 'Graphics device', renderer: s.renderer });
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
