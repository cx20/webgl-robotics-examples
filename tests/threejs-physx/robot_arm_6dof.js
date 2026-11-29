// Run from the three.js + PhysX Robot Arm (6 DOF) sample's browser console; no test framework or build is required.
export function runRobotArm6DofTests() {
    const s = window.sample;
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
                inspect();
            }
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
            input('J1-target', 120);
            advance(6, watch);
            s.applyPose('folded');
            advance(8, watch);
            s.setDemo(true);
            let maximumLag = 0;
            advance(30, function () {
                watch();
                // The arm first has to catch up with the demo target.
                if (s.demoTime > 6) {
                    for (const joint of s.robot.joints) {
                        maximumLag = Math.max(maximumLag, Math.abs(joint.target - angle(joint)));
                    }
                }
            });
            check(maximumRateStep < 6 && maximumLag < 2.5,
                'Joint commands were not smooth or lagged behind the Auto Demo target.', [maximumRateStep, maximumLag]);
            results.push({ test: 'Smooth joint commands', maximumRateStepDegreesPerSecond: maximumRateStep,
                maximumDemoLagDegrees: maximumLag });
        }

        // The page loads the pinned versions named in its import map.
        {
            const map = JSON.parse(document.querySelector('script[type="importmap"]').textContent).imports;
            check(map.three.includes('three@0.187.0/') && map['three/addons/'].includes('three@0.187.0/') &&
                map.physx.includes('physx-js-webidl@2.9.1/') &&
                document.getElementById('status').textContent.includes('PhysX 5.'),
                'The import map does not pin the versions.', map);
            results.push({ test: 'Pinned CDN versions', three: '0.187.0', physx: 'physx-js-webidl 2.9.1' });
        }

        for (const [index, target] of [[0, 90], [1, 45], [2, -60], [3, 100], [4, -80], [5, 135]]) {
            resetForTest();
            input(s.JOINT_SPECS[index].name + '-target', target);
            advance(10);
            const error = Math.max(...s.robot.joints.map(function (joint) {
                return Math.abs(angle(joint) - joint.target);
            }));
            check(error < 0.1, 'Independent joint tracking exceeded 0.1 deg.', error);
            results.push({ test: s.JOINT_SPECS[index].name + ' target ' + target, errorDegrees: error });
        }

        // The physical stops, with the controller overridden.
        let maxOvershoot = 0;
        for (let index = 0; index < s.JOINT_SPECS.length; index++) {
            for (const sign of [-1, 1]) {
                resetForTest();
                s.robot.joints.forEach(function (joint) { joint.target = 0; });
                advance(5);
                const joint = s.robot.joints[index];
                // Runs after the controller has set its command, before the step.
                const override = function () {
                    s.Articulation.setVelocity(joint.record, sign * 0.8);
                };
                s.world.before.push(override);
                advance(12, function () {
                    const value = angle(joint);
                    maxOvershoot = Math.max(maxOvershoot, joint.spec.min - value, value - joint.spec.max);
                });
                s.world.before.splice(s.world.before.indexOf(override), 1);
                const limit = sign < 0 ? joint.spec.min : joint.spec.max;
                check(Math.abs(angle(joint) - limit) < 1, 'Joint did not reach its physical stop.', [joint.spec.name, angle(joint)]);
            }
        }
        check(maxOvershoot < 1, 'Physical joint limit overshoot exceeded 1 deg.', maxOvershoot);
        results.push({ test: 'Twelve physical stops', maxOvershootDegrees: maxOvershoot });

        const poseErrors = [];
        for (const pose of Object.keys(s.POSES)) {
            resetForTest();
            s.applyPose(pose);
            advance(12);
            const error = Math.max(...s.robot.joints.map(function (joint) {
                return Math.abs(angle(joint) - joint.target);
            }));
            check(error < 0.1, 'Pose ' + pose + ' did not settle within 0.1 deg.', error);
            poseErrors.push({ pose: pose, errorDegrees: error });
        }
        results.push({ test: 'Four pose presets', poses: poseErrors });

        // Gravity and the torque cap act on the physical elbow joint.
        const errors = [];
        for (const [gravity, torque] of [[false, 0], [true, 0], [true, 90]]) {
            resetForTest();
            toggle('gravity', gravity);
            input('J3-torque', torque);
            advance(2);
            errors.push(Math.abs(angle(s.robot.joints[2]) - s.JOINT_SPECS[2].home));
        }
        check(errors[0] < 0.1 && errors[1] > 10 && errors[2] < 0.1, 'Gravity or motor output cap has no effect.', errors);
        results.push({ test: 'Gravity and torque', errorsDegrees: errors });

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
            return pose.map(function (value, index) { return Math.abs(value - poses[0][index]); });
        }));
        check(frameError < 0.1, 'Physics depends on the render frame rate.', poses);
        results.push({ test: '30 / 60 / 144 FPS', maxDifferenceDegrees: frameError });

        resetForTest();
        s.setDemo(true);
        let maxGap = 0;
        let ticks = 0;
        advance(600, function () {
            if (ticks++ % 24 !== 0) {
                return;
            }
            for (const joint of s.robot.joints) {
                const value = angle(joint);
                check(Number.isFinite(value) && value >= joint.spec.min - 1 && value <= joint.spec.max + 1,
                    'Unstable or out-of-range joint.', [joint.spec.name, value]);
                maxGap = Math.max(maxGap, s.Articulation.gap(joint.record));
            }
            for (const body of s.robot.bodies) {
                const pose = body.actor.getGlobalPose();
                const distance = Math.hypot(pose.p.x, pose.p.y, pose.p.z);
                const speed = body.dynamic ? body.actor.getAngularVelocity() : { x: 0, y: 0, z: 0 };
                check(Number.isFinite(distance) && distance < 4 && Math.hypot(speed.x, speed.y, speed.z) < 10,
                    'Unstable body position or angular velocity.', body.name);
            }
        });
        check(maxGap < 0.0001, 'Joint anchor separation exceeded 0.1 mm.', maxGap);
        results.push({ test: 'Ten simulated minutes', maxAnchorGapMeters: maxGap });

        s.setPhysicsShapes(true);
        const first = JSON.stringify(s.counts());
        for (let i = 0; i < 20; i++) {
            s.setPhysicsShapes(true);
            resetForTest();
            advance(0.1);
        }
        s.setPhysicsShapes(true);
        check(JSON.stringify(s.counts()) === first, 'Reset leaked shapes or meshes.', [first, s.counts()]);
        s.resetSimulation();
        check(s.autoDemo && document.getElementById('demo').checked && document.getElementById('shapes').checked &&
            document.getElementById('gravity').checked && Math.abs(s.world.gravity() - s.GRAVITY) < 1e-6 &&
            s.counts().wireframes === s.robot.bodies.length &&
            s.robot.joints.every(function (joint) {
                return Math.abs(angle(joint) - joint.spec.home) < 0.001 &&
                    joint.target === joint.spec.home && joint.torque === joint.spec.torque;
            }), 'Reset did not restore the initial state.');
        results.push({ test: 'Twenty resets', counts: JSON.parse(first) });
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
