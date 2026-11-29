// Run from the three.js + PhysX Conveyor Belt sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page.
export function runConveyorBeltTests() {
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
    function resetForTest(scenarioKey) {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
        input('scenario', scenarioKey || 'normal');
    }
    function mean(values) {
        return values.reduce(function (sum, value) { return sum + value; }, 0) / values.length;
    }
    // Boxes that lie on the main belt with their whole length.
    function onMainBelt() {
        return s.boxes.filter(function (box) {
            const x = box.mesh.position.x;
            return x > s.MAIN.start + s.BOX.length && x < s.MAIN_END - s.BOX.length;
        });
    }
    // Station errors of a scenario, without the stops of the first seconds.
    function stationErrors(scenarioKey, seconds) {
        resetForTest(scenarioKey);
        advance(seconds);
        return s.stats.stationErrors.slice(1);
    }
    s.stopLoop();
    try {
        // Line controller: acceleration limit, feed, and the stop on the station.
        {
            const options = { speed: 0.8, ratio: 0.5, acceleration: 2, stationDistance: 0.35,
                dwellSeconds: 1, pitch: 0.5 };
            const controller = new Conveyor.LineController(options);
            let previous = 0;
            let maximumAcceleration = 0;
            let feeds = 0;
            let travelAtSensor = 0;
            let stopTravel = 0;
            let dwellTicks = 0;
            const states = [controller.state];
            for (let i = 0; i < 8 / s.TIME_STEP; i++) {
                // The sensor is blocked for half a second, three seconds into the run.
                const blocked = i >= 3 / s.TIME_STEP && i < 3.5 / s.TIME_STEP;
                if (i === 3 / s.TIME_STEP) {
                    travelAtSensor = controller.travel;
                }
                const event = controller.update(s.TIME_STEP, blocked);
                maximumAcceleration = Math.max(
                    maximumAcceleration, Math.abs(controller.speed - previous) / s.TIME_STEP);
                previous = controller.speed;
                if (controller.feedDue) {
                    controller.fed();
                    feeds++;
                }
                if (event === 'stopped') {
                    stopTravel = controller.travel - travelAtSensor;
                }
                if (controller.state === 'DWELL') {
                    dwellTicks++;
                }
                if (controller.state !== states[states.length - 1]) {
                    states.push(controller.state);
                }
            }
            const expectedFeeds = Math.floor(controller.travel * options.ratio / options.pitch) + 1;
            check(states.join() === 'RUN,INDEX,DWELL,RUN' && controller.stops === 1 &&
                Math.abs(stopTravel - options.stationDistance) < 1e-4 &&
                maximumAcceleration <= options.acceleration * 1.001 &&
                Math.abs(dwellTicks * s.TIME_STEP - options.dwellSeconds) < 2 * s.TIME_STEP &&
                controller.speed === options.speed && feeds === expectedFeeds,
                'Line controller did not stop on the station inside its limits.',
                [states, stopTravel, maximumAcceleration, dwellTicks, feeds, expectedFeeds]);
            // A sensor that comes too late for the speed reports the overshoot.
            const late = new Conveyor.LineController(Object.assign({}, options,
                { speed: 1.5, acceleration: 1 }));
            let lateAcceleration = 0;
            previous = 0;
            for (let i = 0; i < 8 / s.TIME_STEP; i++) {
                late.update(s.TIME_STEP, i >= 4 / s.TIME_STEP);
                lateAcceleration = Math.max(lateAcceleration, Math.abs(late.speed - previous) / s.TIME_STEP);
                previous = late.speed;
            }
            const expectedOvershoot = Conveyor.stoppingDistance(1.5, 1) - options.stationDistance;
            check(late.stops === 1 && lateAcceleration <= 1.001 &&
                Math.abs(late.beltOvershoot - expectedOvershoot) < 0.01,
                'Late sensor signal was not braked at the acceleration limit.',
                [late.state, lateAcceleration, late.beltOvershoot, expectedOvershoot]);
            // Without indexing the sensor is ignored.
            const free = new Conveyor.LineController(options);
            free.indexing = false;
            for (let i = 0; i < 3 / s.TIME_STEP; i++) {
                free.update(s.TIME_STEP, i > 1 / s.TIME_STEP);
            }
            check(free.state === 'RUN' && free.speed === options.speed,
                'Line stopped although indexing was off.');
            check(Math.abs(Conveyor.slipLimit(0.6, 9.81) - 5.886) < 1e-9 &&
                Math.abs(Conveyor.stoppingDistance(0.8, 2) - 0.16) < 1e-9 &&
                Conveyor.slideDistance(0.8, 2, 0.6, 9.81) === 0 &&
                Conveyor.slideDistance(0.8, 20, 0.6, 9.81) > 0.02,
                'Friction formulas returned unexpected values.');
            results.push({ test: 'Line controller', stopTravelMeters: stopTravel,
                maximumAcceleration: maximumAcceleration, lateOvershootMeters: late.beltOvershoot });
        }

        const map = JSON.parse(document.querySelector('script[type="importmap"]').textContent).imports;
        check(map.three.includes('three@0.187.0/') && map.physx.includes('physx-js-webidl@2.9.1/'),
            'The import map does not pin the versions.', map);
        results.push({ test: 'Pinned CDN versions', three: '0.187.0', physx: 'physx-js-webidl 2.9.1' });

        // A box has the rotational inertia of a solid box: an angular impulse
        // about each axis turns it at impulse / inertia.
        {
            const impulse = 0.01;
            const turns = [];
            for (const scenarioKey of ['normal', 'heavy']) {
                resetForTest(scenarioKey);
                advance(2);
                const actor = s.boxes[0].body.actor;
                const mass = actor.getMass();
                // About X, Y and Z: the box is long in X, high in Y and wide in Z.
                const inertia = [
                    mass * (s.BOX.height * s.BOX.height + s.BOX.width * s.BOX.width) / 12,
                    mass * (s.BOX.length * s.BOX.length + s.BOX.width * s.BOX.width) / 12,
                    mass * (s.BOX.length * s.BOX.length + s.BOX.height * s.BOX.height) / 12];
                // PhysX applies an angular impulse only in the next step, so the turn
                // rate follows from the principal moments that it holds. Their axes
                // must be the axes of the box.
                const tensor = actor.getMassSpaceInertiaTensor();
                const moments = [tensor.x, tensor.y, tensor.z];
                check(Math.abs(actor.getCMassLocalPose().q.w) > 1 - 1e-6,
                    'The principal axes of a box are not its own axes.');
                const measured = moments.map(function (moment) { return impulse / moment; });
                check(mass === (scenarioKey === 'heavy' ? 10 : 2) && measured.every(function (speed, index) {
                    return Math.abs(speed * inertia[index] / impulse - 1) < 0.01;
                }), 'A box does not have the inertia of a solid box.', [scenarioKey, measured, inertia]);
                turns.push({ massKg: mass, inertia: inertia, radiansPerSecond: measured });
            }
            results.push({ test: 'Box inertia', turns: turns });
        }

        // The belts stay in place and carry the boxes at their own speed.
        {
            resetForTest();
            toggle('indexing', false);
            advance(7);
            const carried = onMainBelt();
            const speedError = Math.max(...carried.map(function (box) {
                return Math.abs(box.speed / s.line.speed - 1);
            }));
            const drift = Math.max(...s.boxes.map(function (box) {
                return Math.abs(box.mesh.position.z);
            }));
            const beltOffsets = [s.belts.infeed, s.belts.main].map(function (belt) {
                return Math.abs(s.bodyPose(belt.body).position.x -
                    (belt.spec.start + belt.spec.length / 2));
            });
            check(carried.length >= 2 && speedError < 0.005 && drift < 0.005 &&
                Math.max(...beltOffsets) < 1e-6 && s.belts.main.travel > 4 && s.stats.lost === 0,
                'Belts did not carry the boxes at the belt speed.',
                [carried.length, speedError, drift, beltOffsets, s.belts.main.travel]);
            results.push({ test: 'Belt transport', boxes: carried.length,
                relativeSpeedError: speedError, lateralDriftMeters: drift });
        }

        // Starting the belt: the box follows up to friction x gravity, whatever its mass.
        {
            const starts = [];
            for (const [acceleration, mu, mass] of [[2, 0.6, 2], [20, 0.6, 2], [20, 0.6, 10], [20, 0.15, 2]]) {
                resetForTest();
                toggle('indexing', false);
                input('friction', mu);
                input('mass', mass);
                advance(6);
                input('speed', 0.2);
                advance(2);
                // Wait for a box that has just come onto the main belt, so
                // that it stays on the belt for the whole start.
                let box = null;
                for (let i = 0; i < 20 / s.TIME_STEP && !box; i++) {
                    advance(s.TIME_STEP);
                    box = onMainBelt().find(function (entry) {
                        return entry.mesh.position.x < s.MAIN.start + s.BOX.length + 0.05;
                    });
                }
                check(Boolean(box), 'No box reached the main belt.');
                const slipBefore = box.slip;
                input('acceleration', acceleration);
                input('speed', 1.4);
                // Mean acceleration of the box over 90% of the speed change.
                let ticks = 0;
                let reached = 0;
                advance(1.2, function () {
                    ticks++;
                    if (!reached && box.speed >= 0.2 + 0.9 * 1.2) {
                        reached = ticks * s.TIME_STEP;
                    }
                });
                const boxAcceleration = 0.9 * 1.2 / reached;
                const expected = Math.min(acceleration, Conveyor.slipLimit(mu, s.GRAVITY));
                const slip = box.slip - slipBefore;
                check(Math.abs(boxAcceleration / expected - 1) < 0.08 &&
                    Math.abs(box.speed - s.line.speed) < 0.005 &&
                    (acceleration < Conveyor.slipLimit(mu, s.GRAVITY) ? slip < 0.003 : slip > 0.02),
                    'Box did not accelerate at the friction limit.',
                    [acceleration, mu, mass, boxAcceleration, expected, slip, box.speed, s.line.speed,
                        box.mesh.position.x]);
                starts.push({ beltAcceleration: acceleration, friction: mu, massKg: mass,
                    boxAcceleration: boxAcceleration, slipMeters: slip });
            }
            check(Math.abs(starts[1].boxAcceleration - starts[2].boxAcceleration) < 0.05 &&
                Math.abs(starts[1].slipMeters - starts[2].slipMeters) < 0.002,
                'Slip depends on the box mass.', starts);
            results.push({ test: 'Friction-limited start', starts: starts });
        }

        // The speed ratio of the belts sets the spacing of the boxes.
        {
            const spacings = [];
            for (const pitch of [0.5, 0.7]) {
                resetForTest();
                input('pitch', pitch);
                advance(24);
                const measured = s.stats.spacings.slice(1);
                const expected = pitch / s.SPEED_RATIO;
                check(measured.length >= 3 && measured.every(function (value) {
                    return Math.abs(value / expected - 1) < 0.01;
                }), 'Box spacing does not follow the speed ratio.', [pitch, measured]);
                spacings.push({ pitch: pitch, expectedMeters: expected, measuredMeters: measured });
            }
            results.push({ test: 'Box spacing', spacings: spacings });
        }

        // Stops on the station: exact while friction holds the box, and a
        // slide past the station when the belt brakes harder than that.
        {
            const errors = {};
            for (const entry of Conveyor.SCENARIOS) {
                errors[entry.key] = stationErrors(entry.key, 24);
                const expected = Conveyor.slideDistance(
                    s.DEFAULTS.speed, entry.acceleration, entry.friction, s.GRAVITY);
                const average = mean(errors[entry.key]);
                check(errors[entry.key].length >= 4 && s.stats.lost === 0 &&
                    (expected === 0 ? errors[entry.key].every(function (value) {
                        return Math.abs(value) < 0.005;
                    }) : Math.abs(average / expected - 1) < 0.25),
                    'Station stop is not what friction predicts: ' + entry.key,
                    [errors[entry.key], expected]);
            }
            check(Math.abs(mean(errors['hard-stop']) - mean(errors.heavy)) < 0.003,
                'Slide past the station depends on the box mass.',
                [mean(errors['hard-stop']), mean(errors.heavy)]);
            results.push({ test: 'Station stops',
                meanErrorMeters: Conveyor.SCENARIOS.map(function (entry) {
                    return { scenario: entry.key, measured: mean(errors[entry.key]),
                        predicted: Conveyor.slideDistance(
                            s.DEFAULTS.speed, entry.acceleration, entry.friction, s.GRAVITY) };
                }) });
        }

        // One loop of the Auto Demo.
        {
            s.resetSimulation();
            const loopSeconds = s.DEMO_STAGES.reduce(function (sum, stage) {
                return sum + stage.seconds;
            }, 0);
            const visited = [];
            const stageErrors = s.DEMO_STAGES.map(function () { return []; });
            let counted = 0;
            let seconds = 0;
            // A stage waits for a running stop to finish, so the loop can
            // take a little longer than the sum of its stages.
            while (seconds < loopSeconds + 6 && !(visited.length === s.DEMO_STAGES.length && s.demoStage === 0)) {
                advance(s.TIME_STEP);
                seconds += s.TIME_STEP;
                if (visited[visited.length - 1] !== s.demoStage && visited.length < s.DEMO_STAGES.length) {
                    visited.push(s.demoStage);
                    s.updateReadouts();
                    check(document.getElementById('scenario').value === s.DEMO_STAGES[s.demoStage].scenario &&
                        Number(document.getElementById('acceleration').value) === s.line.acceleration &&
                        Number(document.getElementById('friction').value) === s.friction,
                        'Panel does not show the scenario of the demo stage.');
                }
                while (counted < s.stats.stationErrors.length) {
                    stageErrors[s.demoStage].push(s.stats.stationErrors[counted++]);
                }
            }
            check(visited.join() === s.DEMO_STAGES.map(function (stage, index) { return index; }).join() &&
                s.demoStage === 0 && seconds < loopSeconds + 3 &&
                s.stats.lost === 0 && s.stats.delivered >= 14 &&
                stageErrors.every(function (list) { return list.length >= 2; }),
                'Auto Demo did not run its stages.', [visited, seconds, s.stats, stageErrors]);
            // The first stop of a stage can still belong to the previous scenario.
            const settled = stageErrors.map(function (list) { return mean(list.slice(1)); });
            check(Math.abs(settled[0]) < 0.005 && settled[1] > 0.02 && settled[2] > 0.03 &&
                Math.abs(settled[3] - settled[1]) < 0.004,
                'Auto Demo stages did not show the expected station errors.', settled);
            results.push({ test: 'Auto Demo loop', seconds: seconds, delivered: s.stats.delivered,
                meanStationErrorMeters: settled });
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
            check(hovered && rows === 2 && tooltip.hidden, 'Chart hover did not list every series.',
                [hovered, rows, tooltip.hidden]);
            chart.dispatchEvent(new FocusEvent('focus'));
            chart.dispatchEvent(new KeyboardEvent('keydown', { key: 'ArrowLeft' }));
            s.charts.draw();
            const focused = !tooltip.hidden;
            chart.dispatchEvent(new FocusEvent('blur'));
            s.charts.draw();
            check(focused && tooltip.hidden, 'Chart keyboard readout did not work.');
            results.push({ test: 'Charts', samples: Math.round(expected) + 1, tooltipRows: rows });
        }

        // The result does not depend on the render frame rate.
        {
            const runs = [];
            for (const fps of [30, 60, 144]) {
                s.resetSimulation();
                s.setPhysicsShapes(false);
                for (let frame = 0; frame < fps * 20; frame++) {
                    s.advanceFrame(1000 / fps);
                }
                runs.push(s.boxes.map(function (box) { return box.mesh.position.x; })
                    .concat(s.stats.stationErrors, [s.stats.delivered]));
            }
            const frameError = Math.max(...runs.map(function (run) {
                return run.length === runs[0].length ? Math.max(...run.map(function (value, index) {
                    return Math.abs(value - runs[0][index]);
                })) : Infinity;
            }));
            check(frameError < 1e-6, 'Physics depends on the render frame rate.', runs);
            results.push({ test: '30 / 60 / 144 FPS', maxDifferenceMeters: frameError });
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

        // Ten simulated minutes of Auto Demo: no box is lost and none piles up.
        {
            s.resetSimulation();
            s.setPhysicsShapes(false);
            let mostBoxes = 0;
            let mostBodies = 0;
            let worstStop = 0;
            let ticks = 0;
            advance(600, function () {
                mostBoxes = Math.max(mostBoxes, s.boxes.length);
                if (ticks++ % 240 === 0) {
                    mostBodies = Math.max(mostBodies, s.world.bodies.length);
                    for (const box of s.boxes) {
                        const position = box.mesh.position;
                        check(Number.isFinite(position.x + position.y + position.z) &&
                            Math.abs(position.z) < s.BELT.width / 2, 'Box left the line.',
                            [position.x, position.y, position.z]);
                    }
                }
            });
            worstStop = Math.max(...s.stats.stationErrors.map(Math.abs));
            check(s.stats.lost === 0 && s.stats.delivered > 180 && mostBoxes <= 8 &&
                mostBodies <= 8 + mostBoxes && worstStop < 0.08 &&
                s.stats.stationErrors.length >= s.stats.delivered - 2,
                'Line did not run for ten minutes without losing boxes.',
                [s.stats.lost, s.stats.delivered, mostBoxes, mostBodies, worstStop,
                    s.stats.stationErrors.length]);
            results.push({ test: 'Ten simulated minutes', delivered: s.stats.delivered,
                stationStops: s.stats.stationErrors.length, mostBoxesOnLine: mostBoxes,
                worstStationErrorMeters: worstStop });
        }

        resetForTest();
        const first = JSON.stringify(s.counts());
        for (let i = 0; i < 20; i++) {
            s.setPhysicsShapes(true);
            advance(3);
            resetForTest();
        }
        check(s.world.bodies.length === 8 && JSON.stringify(s.counts()) === first && s.boxes.length === 0,
            'Reset leaked bodies or meshes.', [first, s.counts()]);
        s.resetSimulation();
        check(s.autoDemo && !s.paused && s.demoStage === 0 && s.scenario === s.DEFAULTS.scenario &&
            document.getElementById('demo').checked && document.getElementById('shapes').checked &&
            document.getElementById('scenario').value === s.DEFAULTS.scenario &&
            Math.abs(s.world.gravity() + s.GRAVITY) < 1e-5 &&

            s.line.speedTarget === s.DEFAULTS.speed && s.line.pitch === s.DEFAULTS.pitch &&
            s.line.acceleration === 2 && s.friction === 0.6 && s.boxMass === 2 && s.line.indexing &&
            s.physicsTicks === 0 && s.charts.samples.length === 0 && s.stats.delivered === 0,
            'Reset did not restore the initial state.');
        results.push({ test: 'Twenty resets', passed: true });
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
