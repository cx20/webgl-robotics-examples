export function runJointMotorControlTests() {
    const s = window.sample;
    const C = s.JointControl;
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
        element.dispatchEvent(new Event(
            element.tagName === 'SELECT' ? 'change' : 'input',
            { bubbles: true }));
    }
    function toggle(id, checked) {
        const element = document.getElementById(id);
        element.checked = checked;
        element.dispatchEvent(new Event('change', { bubbles: true }));
    }
    function resetManual(profile) {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
        input('profile', profile || 'quintic');
    }
    function stand(key) {
        return s.stands.find(function (entry) {
            return entry.mode.key === key;
        });
    }

    s.stopLoop();
    try {
        for (const profile of ['quintic', 'trapezoid']) {
            const reference = new C.Reference(
                0, s.JOINT_MIN, s.JOINT_MAX);
            reference.setProfile(profile);
            reference.setGoal(80);
            let speed = 0;
            let acceleration = 0;
            let previous = 0;
            for (let tick = 0; tick < 5 / s.TIME_STEP; tick++) {
                reference.update(s.TIME_STEP);
                speed = Math.max(speed, Math.abs(reference.rate));
                acceleration = Math.max(acceleration,
                    Math.abs(reference.rate - previous) / s.TIME_STEP);
                previous = reference.rate;
            }
            check(reference.angle === 80 && reference.rate === 0 &&
                speed <= C.SPEED * 1.001 &&
                acceleration <= C.ACCELERATION * 1.001,
            'Reference profile left its limits.',
            [profile, reference.angle, speed, acceleration]);
        }
        const state = { angle: 10, rate: 30 };
        check(C.command('velocity', state, 4, 5, 200) === 30 &&
            C.command('position', state, 4, 5, 200) === 30 &&
            C.command('feedforward', state, 4, 5, 200) === 60,
        'Controller equations changed.');
        results.push({ test: 'Reference profiles and control laws' });

        resetManual('sine');
        input('gain', 6);
        s.advanceFixed(4);
        const lag = s.stands.map(function () { return 0; });
        s.advanceFixed(C.SINE_PERIOD, function () {
            s.stands.forEach(function (entry, index) {
                lag[index] = Math.max(lag[index], Math.abs(entry.error));
            });
        });
        check(lag[1] > 8 && lag[1] < 12 &&
            lag[0] < 3 && lag[2] < 1.5 && lag[3] < 1.5,
        'Sine response did not isolate B position lag.', lag);
        results.push({ test: 'Sine tracking modes', errorsDegrees: lag });

        resetManual('step');
        s.advanceFixed(1);
        input('target', 60);
        s.advanceFixed(4);
        check(Math.abs(stand('velocity').angle) < 3 &&
            ['position', 'feedforward', 'native'].every(function (key) {
                return Math.abs(stand(key).angle - 60) < 0.3;
            }),
        'Step response did not distinguish the four modes.',
        s.stands.map(function (entry) { return entry.angle; }));

        resetManual();
        input('target', -30);
        s.advanceFixed(3);
        input('load', 3);
        input('torque', 15);
        s.advanceFixed(20);
        const stall = -Math.acos(15 / s.gravityTorque(0)) * 180 / Math.PI;
        check(['position', 'feedforward', 'native'].every(function (key) {
            return Math.abs(stand(key).angle - stall) < 12 &&
                stand(key).torque > 10 &&
                stand(key).torque <= 15.1;
        }), 'Torque-limited revolute motors did not sag and saturate.',
        {
            stall,
            angles: s.stands.map(function (entry) { return entry.angle; }),
            torques: s.stands.map(function (entry) { return entry.torque; })
        });
        input('load', 0);
        input('torque', 30);
        s.advanceFixed(6);
        check(['position', 'feedforward', 'native'].every(function (key) {
            return Math.abs(stand(key).angle + 30) < 0.5;
        }), 'Position modes did not recover after overload.');
        results.push({ test: 'Step response and overload recovery' });

        resetManual('step');
        input('torque', 0);
        s.advanceFixed(5);
        const released = s.stands.map(function (entry) { return entry.angle; });
        s.resetSimulation();
        s.setDemo(false);
        toggle('gravity', false);
        s.setTorqueLimit(0);
        s.advanceFixed(3);
        const weightless = s.stands.map(function (entry) { return entry.angle; });
        check(released.every(function (angle) {
            return angle < -80;
        }) && weightless.every(function (angle) {
            return Math.abs(angle) < 0.2;
        }), 'Gravity or zero motor force failed to release the joints.',
        [released, weightless]);

        for (const sign of [-1, 1]) {
            resetManual('step');
            toggle('gravity', false);
            for (let tick = 0; tick < 7 / s.TIME_STEP; tick++) {
                stand('velocity').hinge.configureMotorVelocity(sign * 2, 2000);
                stand('velocity').hinge.setMotorMaxForce(1000);
                s.world.step();
            }
            const angle = s.getJointAngle(stand('velocity'));
            const limit = sign < 0 ? s.JOINT_MIN : s.JOINT_MAX;
            check(Math.abs(angle - limit) < 0.1,
                'Motor-control hinge missed a physical stop.',
                [sign, angle]);
        }
        results.push({ test: 'Gravity, zero torque and physical stops' });

        s.resetSimulation();
        s.advanceFixed(1);
        document.getElementById('pause').click();
        const ticks = s.physicsTicks;
        s.advanceFrame(100);
        check(s.paused && s.physicsTicks === ticks,
            'Pause advanced physics.');
        document.getElementById('step').click();
        check(s.paused && s.physicsTicks === ticks + 1,
            'Step did not advance exactly one tick.');
        s.setPhysicsShapes(true);
        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 10; index++) {
            s.resetSimulation();
            s.advanceFixed(0.1);
        }
        check(JSON.stringify(s.counts()) === first,
            'Motor-control reset leaked objects.',
            [first, s.counts()]);
        check(s.autoDemo && !s.paused && !s.homing &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked,
        'Reset did not restore motor-control defaults.');
        results.push({ test: 'Pause, step, charts and ten resets' });
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
