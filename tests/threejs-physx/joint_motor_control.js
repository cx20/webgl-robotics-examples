// Run from the three.js + PhysX Joint Motor Control sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page.
export function runJointMotorControlTests() {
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
        element.dispatchEvent(new Event(
            element.tagName === 'SELECT' ? 'change' : 'input', { bubbles: true }));
    }
    function toggle(id, checked) {
        const element = document.getElementById(id);
        element.checked = checked;
        element.dispatchEvent(new Event('change', { bubbles: true }));
    }
    function resetForTest(profile) {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
        input('profile', profile || 'quintic');
    }
    function stand(key) {
        return s.stands.find(function (entry) { return entry.mode.key === key; });
    }
    function angles() {
        return s.stands.map(function (entry) { return entry.angle; });
    }
    function speed(entry) {
        return s.speed(entry);
    }
    const DEG = Math.PI / 180;
    const holding = ['position', 'feedforward', 'native'];
    s.stopLoop();
    try {
        // Reference profiles: limits, arrival and continuity.
        {
            const profiles = {};
            for (const profile of ['quintic', 'trapezoid']) {
                const move = new JointControl.Reference(0, s.JOINT_MIN, s.JOINT_MAX);
                move.setProfile(profile);
                move.setGoal(80);
                let maximumSpeed = 0;
                let maximumAcceleration = 0;
                let overshoot = 0;
                let rate = 0;
                let seconds = 0;
                for (let i = 0; i < 5 / s.TIME_STEP; i++) {
                    move.update(s.TIME_STEP);
                    maximumSpeed = Math.max(maximumSpeed, Math.abs(move.rate));
                    maximumAcceleration = Math.max(
                        maximumAcceleration, Math.abs(move.rate - rate) / s.TIME_STEP);
                    overshoot = Math.max(overshoot, move.angle - 80);
                    rate = move.rate;
                    if (!seconds && move.settled) {
                        seconds = (i + 1) * s.TIME_STEP;
                    }
                }
                check(move.angle === 80 && move.rate === 0 && seconds > 0 && seconds < 2 &&
                    maximumSpeed <= JointControl.SPEED * 1.001 &&
                    maximumAcceleration <= JointControl.ACCELERATION * 1.001 && overshoot < 1e-6,
                    'Reference profile broke its limits or missed its goal: ' + profile,
                    [move.angle, seconds, maximumSpeed, maximumAcceleration, overshoot]);
                profiles[profile] = { seconds: seconds, maximumSpeed: maximumSpeed,
                    maximumAcceleration: maximumAcceleration };
            }
            const step = new JointControl.Reference(0, s.JOINT_MIN, s.JOINT_MAX);
            step.setProfile('step');
            step.setGoal(50);
            step.update(s.TIME_STEP);
            check(step.angle === 50 && step.rate === 0, 'Step reference did not jump without a rate.');
            // The sine keeps its amplitude inside the joint limits, and a
            // change of profile takes over without a jump of the angle.
            const wave = new JointControl.Reference(0, s.JOINT_MIN, s.JOINT_MAX);
            wave.setProfile('sine');
            wave.setGoal(90);
            let highest = -Infinity;
            let lowest = Infinity;
            let largestStep = 0;
            let previous = wave.angle;
            const watch = function () {
                wave.update(s.TIME_STEP);
                largestStep = Math.max(largestStep, Math.abs(wave.angle - previous));
                previous = wave.angle;
            };
            for (let i = 0; i < 12 / s.TIME_STEP; i++) {
                watch();
                if (i > 6 / s.TIME_STEP) {
                    highest = Math.max(highest, wave.angle);
                    lowest = Math.min(lowest, wave.angle);
                }
            }
            for (const profile of ['quintic', 'sine', 'trapezoid']) {
                wave.setProfile(profile);
                wave.setGoal(profile === 'sine' ? 20 : -40);
                for (let i = 0; i < 1.3 / s.TIME_STEP; i++) {
                    watch();
                }
            }
            check(Math.abs(highest - s.JOINT_MAX) < 0.01 &&
                Math.abs(highest - lowest - 2 * JointControl.SINE_AMPLITUDE) < 0.01 &&
                largestStep < 2.2 * JointControl.SPEED * s.TIME_STEP,
                'Sine reference left its range or a profile change made the angle jump.',
                [highest, lowest, largestStep]);
            results.push({ test: 'Reference profiles', quintic: profiles.quintic,
                trapezoid: profiles.trapezoid, largestStepDegrees: largestStep });
        }

        // Control laws.
        {
            const state = { angle: 10, rate: 30 };
            check(JointControl.command('velocity', state, 4, 5, 200) === 30 &&
                JointControl.command('position', state, 4, 5, 200) === 30 &&
                JointControl.command('feedforward', state, 4, 5, 200) === 60 &&
                JointControl.command('feedforward', state, 4, 5, 45) === 45 &&
                JointControl.command('position', state, 40, 5, 45) === -45,
                'Control laws returned an unexpected speed command.');
            results.push({ test: 'Control laws', passed: true });
        }

        const map = JSON.parse(document.querySelector('script[type="importmap"]').textContent).imports;
        check(map.three.includes('three@0.187.0/') && map.physx.includes('physx-js-webidl@2.9.1/'),
            'The import map does not pin the versions.', map);
        results.push({ test: 'Pinned CDN versions', three: '0.187.0', physx: 'physx-js-webidl 2.9.1' });

        // The joint torque that PhysX reports balances gravity at rest.
        {
            let worst = 0;
            for (const [load, goal] of [[0, 0], [2, 0], [3, -45], [1, 60]]) {
                resetForTest();
                input('load', load);
                input('target', goal);
                advance(4);
                for (const entry of s.stands) {
                    if (holding.includes(entry.mode.key)) {
                        check(Math.abs(entry.angle - goal) < 0.05, 'Joint did not hold its target.',
                            [entry.mode.key, load, goal, entry.angle]);
                    }
                    worst = Math.max(worst,
                        Math.abs(entry.torque / s.gravityTorque(entry.angle) - 1));
                }
            }
            check(worst < 0.08, 'Reported joint torque does not match the gravity torque.', worst);
            results.push({ test: 'Static joint torque', maximumRelativeError: worst });
        }

        // Sine reference: B lags as a first-order system with the position
        // gain; the other modes follow without that lag.
        {
            const rate = 2 * Math.PI / JointControl.SINE_PERIOD;
            const lags = [];
            for (const value of [4, 8]) {
                resetForTest('sine');
                input('gain', value);
                advance(4);
                const lag = s.stands.map(function () { return 0; });
                advance(JointControl.SINE_PERIOD, function () {
                    s.stands.forEach(function (entry, index) {
                        lag[index] = Math.max(lag[index], Math.abs(entry.error));
                    });
                });
                const expected = JointControl.SINE_AMPLITUDE * rate / Math.hypot(value, rate);
                check(Math.abs(lag[1] / expected - 1) < 0.06 &&
                    lag[0] < 1 && lag[2] < 1 && lag[3] < 1,
                    'Sine tracking lag is not what the control laws predict.', [value, lag, expected]);
                lags.push({ gain: value, lagDegrees: lag, firstOrderLagDegrees: expected,
                    speedOverGainDegrees: JointControl.SINE_AMPLITUDE * rate / value });
            }
            results.push({ test: 'Sine tracking', gains: lags });
        }

        // Step reference: A does not move, B and C behave identically inside
        // the speed limit, and D is faster than that limit.
        {
            resetForTest('step');
            advance(1);
            input('target', 90);
            const peak = s.stands.map(function () { return 0; });
            let difference = 0;
            advance(3, function () {
                s.stands.forEach(function (entry, index) {
                    peak[index] = Math.max(peak[index], Math.abs(speed(entry)));
                });
                difference = Math.max(difference,
                    Math.abs(stand('position').angle - stand('feedforward').angle));
            });
            check(Math.abs(stand('velocity').angle) < 1 && difference < 0.01 &&
                holding.every(function (key) { return Math.abs(stand(key).angle - 90) < 0.1; }) &&
                peak[1] < s.MAX_SPEED * 1.15 && peak[3] > s.MAX_SPEED * 1.5,
                'Step response is not what the control modes predict.', [angles(), peak, difference]);
            results.push({ test: 'Step response', peakSpeedDegreesPerSecond: peak,
                finalAngles: angles() });
        }

        // Saturation: every joint sags to the angle where gravity equals the
        // torque limit. B, C and D recover, A keeps the angle it lost, and
        // homing brings it back.
        {
            resetForTest();
            input('target', -30);
            advance(3);
            input('load', 3);
            input('torque', 15);
            advance(8);
            const stall = -Math.acos(15 / s.gravityTorque(0)) / DEG;
            const sagged = angles();
            check(holding.every(function (key) {
                return Math.abs(stand(key).angle - stall) < 2 &&
                    Math.abs(stand(key).torque - 15) < 0.15;
            }) && stand('velocity').angle < stall - 5 && Math.abs(speed(stand('velocity'))) < 0.1,
            'Saturated joints did not settle where gravity equals the torque limit.',
            [stall, sagged, s.stands.map(function (entry) { return entry.torque; })]);
            input('load', 0);
            input('torque', 30);
            advance(3);
            const recovered = angles();
            check(holding.every(function (key) { return Math.abs(stand(key).angle + 30) < 0.1; }) &&
                Math.abs(stand('velocity').error) > 20,
                'Recovery after saturation is not what the control modes predict.', recovered);
            document.getElementById('home').click();
            advance(4);
            check(!s.homing && s.reference.profile === 'quintic' &&
                s.stands.every(function (entry) { return Math.abs(entry.angle) < 0.5; }),
                'Homing did not return every joint to 0 deg.', angles());
            results.push({ test: 'Saturation, recovery and homing', stallAngleDegrees: stall,
                saggedAngles: sagged, recoveredAngles: recovered, homedAngles: angles() });
        }

        // Gravity and the torque limit act on the physical joint.
        {
            resetForTest('step');
            input('torque', 0);
            advance(6);
            const released = angles();
            resetForTest('step');
            toggle('gravity', false);
            input('torque', 0);
            advance(3);
            const weightless = angles();
            check(released.every(function (angle) { return Math.abs(angle + 90) < 2; }) &&
                weightless.every(function (angle) { return Math.abs(angle) < 0.1; }),
                'Gravity or the torque limit has no effect.', [released, weightless]);
            results.push({ test: 'Gravity and torque limit', releasedAngles: released,
                weightlessAngles: weightless });
        }

        // The arm has the rotational inertia of the bar and its tip load. Without
        // motor torque it falls from the horizontal with the angular
        // acceleration gravity torque / inertia about the joint.
        {
            const falls = [];
            for (const load of [0, 3]) {
                resetForTest('step');
                input('load', load);
                input('torque', 0);
                advance(0.05);
                const early = s.stands.map(speed);
                advance(0.05);
                const late = s.stands.map(speed);
                // About the joint: the bar, and the cube at its end.
                const size = s.loadSize(load);
                const inertia = s.ARM.mass * (s.ARM.length * s.ARM.length + s.ARM.height * s.ARM.height) / 12 +
                    s.ARM.mass * s.ARM.length * s.ARM.length / 4 + load * (size * size / 6 + s.ARM.length * s.ARM.length);
                const torque = (s.ARM.mass * s.ARM.length / 2 + load * s.ARM.length) * s.GRAVITY;
                // With the joint friction the speed is a / c x (1 - exp(-c t)). The
                // gain in speed from 0.05 s to 0.10 s is taken, which leaves out
                // the first ticks after the release.
                const expected = -torque / inertia / s.JOINT_DAMPING * Math.exp(-s.JOINT_DAMPING * 0.05) *
                    (1 - Math.exp(-s.JOINT_DAMPING * 0.05)) / DEG;
                const gains = late.map(function (value, index) { return value - early[index]; });
                check(gains.every(function (gain) { return Math.abs(gain / expected - 1) < 0.02; }),
                    'The arm does not have the inertia of the bar and its load.', [load, gains, expected]);
                falls.push({ loadKg: load, inertiaAboutJoint: inertia, expectedGainDegreesPerSecond: expected,
                    measuredGainDegreesPerSecond: gains[0] });
            }
            results.push({ test: 'Arm inertia', falls: falls });
        }

        // Physical joint stops, with the controllers overridden.
        {
            let overshoot = 0;
            for (const sign of [-1, 1]) {
                resetForTest('step');
                // Runs after the controller has set its commands, before the step.
                const observer = function () {
                    s.Articulation.setVelocity(stand('velocity').record, sign * 1.5);
                    s.Articulation.setTarget(stand('native').record, sign * 130 * DEG);
                };
                s.world.before.push(observer);
                advance(5, function () {
                    for (const key of ['velocity', 'native']) {
                        overshoot = Math.max(overshoot,
                            s.JOINT_MIN - stand(key).angle, stand(key).angle - s.JOINT_MAX);
                    }
                });
                s.world.before.splice(s.world.before.indexOf(observer), 1);
                const limit = sign < 0 ? s.JOINT_MIN : s.JOINT_MAX;
                check(Math.abs(stand('velocity').angle - limit) < 1 &&
                    Math.abs(stand('native').angle - limit) < 1,
                    'Joint did not reach its physical stop.', angles());
            }
            check(overshoot < 1, 'Physical joint limit overshoot exceeded 1 deg.', overshoot);
            results.push({ test: 'Four physical stops', maxOvershootDegrees: overshoot });
        }

        // One loop of the Auto Demo.
        {
            s.resetSimulation();
            const stages = [];
            const loopSeconds = s.DEMO_STAGES.reduce(function (sum, stage) {
                return sum + stage.seconds;
            }, 0);
            let current = null;
            let ticks = 0;
            advance(loopSeconds, function () {
                if (!current || current.index !== s.demoStage) {
                    current = { index: s.demoStage, lag: s.stands.map(function () { return 0; }) };
                    stages.push(current);
                    ticks = 0;
                }
                s.stands.forEach(function (entry, index) {
                    current.lag[index] = Math.max(current.lag[index], Math.abs(entry.error));
                });
                current.end = { errors: s.stands.map(function (entry) { return entry.error; }),
                    angles: angles() };
                // The panel shows the load and the torque limit of the stage.
                if (ticks++ === 120) {
                    s.updateReadouts();
                    current.sliders = [document.getElementById('load').value,
                        document.getElementById('torque').value];
                }
            });
            const small = function (errors, from) {
                return errors.slice(from).every(function (error) { return Math.abs(error) < 0.5; });
            };
            const stall = -Math.acos(15 / ((s.ARM.mass * s.ARM.length / 2 + 3 * s.ARM.length) * s.GRAVITY)) / DEG;
            check(stages.length === s.DEMO_STAGES.length && stages.every(function (stage, index) {
                return stage.index === index;
            }), 'Auto Demo did not run its stages in order.');
            check(stages[0].lag[1] > 9 && stages[0].lag[1] < 11 &&
                stages[0].lag[0] < 1 && stages[0].lag[2] < 1 && stages[0].lag[3] < 1,
                'Sine stage did not show the lag of B only.', stages[0].lag);
            check(stages[1].lag[1] > 10 && small(stages[1].end.errors, 0),
                'Smooth-move stage did not show B arriving late.', stages[1]);
            check(stages[2].lag[0] > 44 && small(stages[2].end.errors, 1),
                'Step stage did not leave A behind.', stages[2]);
            check(stages[4].sliders.join() === '3,15' &&
                stages[4].end.angles.slice(1).every(function (angle) {
                    return Math.abs(angle - stall) < 2;
                }) && stages[4].end.angles[0] < stall - 5,
                'Overload stage did not sag to the torque limit.', stages[4]);
            check(stages[5].sliders.join() === '0,30' && small(stages[5].end.errors, 1) &&
                Math.abs(stages[5].end.errors[0]) > 20,
                'Recovery stage did not leave A with its lost angle.', stages[5]);
            check(small(stages[6].end.errors, 0) && stages[6].end.angles.every(function (angle) {
                return Math.abs(angle) < 0.5;
            }), 'Homing stage did not return every joint to 0 deg.', stages[6]);
            advance(1);
            check(s.demoStage === 0 && !s.homing, 'Auto Demo did not start its next loop.');
            results.push({ test: 'Auto Demo loop', seconds: loopSeconds,
                sineLagDegrees: stages[0].lag, stallAngleDegrees: stages[4].end.angles,
                lostAngleOfA: stages[5].end.errors[0] });
        }

        // Charts keep the last eight seconds, and hovering reads every series.
        {
            const expected = s.CHART_SECONDS / (s.CHART_TICKS * s.TIME_STEP);
            check(Math.abs(s.charts.samples.length - expected) <= 1 &&
                s.charts.samples[s.charts.samples.length - 1].time - s.charts.samples[0].time <=
                s.CHART_SECONDS + 1e-9, 'Charts do not hold the last eight seconds.',
                s.charts.samples.length);
            const chart = document.querySelector('.chart canvas');
            const tooltip = document.querySelector('.chart-tooltip');
            const bounds = chart.getBoundingClientRect();
            chart.dispatchEvent(new PointerEvent('pointermove', {
                clientX: bounds.left + bounds.width / 2, clientY: bounds.top + bounds.height / 2
            }));
            s.charts.draw();
            const rows = tooltip.querySelectorAll('.chart-tooltip-row').length;
            const hovered = !tooltip.hidden;
            chart.dispatchEvent(new PointerEvent('pointerleave'));
            s.charts.draw();
            check(hovered && rows === s.stands.length + 1 && tooltip.hidden,
                'Chart hover did not list every series.', [hovered, rows, tooltip.hidden]);
            chart.dispatchEvent(new FocusEvent('focus'));
            chart.dispatchEvent(new KeyboardEvent('keydown', { key: 'ArrowLeft' }));
            s.charts.draw();
            const focused = !tooltip.hidden;
            chart.dispatchEvent(new FocusEvent('blur'));
            s.charts.draw();
            check(focused && tooltip.hidden, 'Chart keyboard readout did not work.');
            results.push({ test: 'Charts', samples: s.charts.samples.length, tooltipRows: rows });
        }

        // The result does not depend on the render frame rate.
        {
            const poses = [];
            for (const fps of [30, 60, 144]) {
                s.resetSimulation();
                s.setPhysicsShapes(false);
                for (let frame = 0; frame < fps * 20; frame++) {
                    s.advanceFrame(1000 / fps);
                }
                poses.push(angles());
            }
            const frameError = Math.max(...poses.flatMap(function (pose) {
                return pose.map(function (angle, index) { return Math.abs(angle - poses[0][index]); });
            }));
            check(frameError < 0.1, 'Physics depends on the render frame rate.', poses);
            results.push({ test: '30 / 60 / 144 FPS', maxDifferenceDegrees: frameError });
        }

        // Pause, single step and resume.
        {
            s.resetSimulation();
            advance(1);
            document.getElementById('pause').click();
            const before = s.physicsTicks;
            s.advanceFrame(100);
            check(s.paused && s.physicsTicks === before, 'Paused physics advanced.');
            document.getElementById('step').click();
            check(s.paused && s.physicsTicks === before + 1, 'Step did not advance one tick.');
            document.getElementById('pause').click();
            check(!s.paused && s.world.enabled, 'Resume did not restore physics.');
            results.push({ test: 'Pause, step and resume', passed: true });
        }

        // Ten simulated minutes of Auto Demo.
        {
            s.resetSimulation();
            s.setPhysicsShapes(false);
            let maxGap = 0;
            advance(600, function () {
                for (const entry of s.stands) {
                    check(Number.isFinite(entry.angle) && Number.isFinite(entry.torque) &&
                        entry.angle >= s.JOINT_MIN - 1 && entry.angle <= s.JOINT_MAX + 1,
                        'Unstable or out-of-range joint.', [entry.mode.key, entry.angle]);
                    maxGap = Math.max(maxGap, s.Articulation.gap(entry.record));

                }
            });
            check(maxGap < 0.001, 'Joint anchor separation exceeded 1 mm.', maxGap);
            results.push({ test: 'Ten simulated minutes', maxAnchorGapMeters: maxGap });
        }

        s.setPhysicsShapes(true);
        const first = JSON.stringify(s.counts());
        for (let i = 0; i < 20; i++) {
            s.resetSimulation();
            advance(0.1);
        }
        check(JSON.stringify(s.counts()) === first, 'Reset leaked shapes or meshes.', [first, s.counts()]);
        s.resetSimulation();
        check(s.autoDemo && !s.paused && !s.homing && s.demoStage === 0 &&
            document.getElementById('demo').checked && document.getElementById('shapes').checked &&
            document.getElementById('profile').value === s.DEFAULTS.profile &&
            Math.abs(s.world.gravity() + s.GRAVITY) < 1e-6 &&
            s.gain === s.DEFAULTS.gain && s.torqueLimit === s.DEFAULTS.torque && s.loadMass === s.DEFAULTS.load &&
            s.physicsTicks === 0 && s.charts.samples.length === 0 &&
            s.stands.every(function (entry) { return Math.abs(s.Articulation.angle(entry.record)) < 0.001; }),
            'Reset did not restore the initial state.');
        results.push({ test: 'Twenty resets', counts: JSON.parse(first) });
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
