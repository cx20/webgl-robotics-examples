// Run from the Collision Detection sample's browser console; no test framework or build is required.
export function runCollisionDetectionTests() {
    const results = [];
    const A = ArmModel;
    const D = ArmDynamics;
    const O = CollisionObserver;
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function near(a, b, tolerance) {
        return Math.abs(a - b) <= tolerance;
    }
    function advance(seconds, inspect) {
        for (let i = 0; i < Math.round(seconds / TIME_STEP); i++) {
            scene._advancePhysicsEngineStep(TIME_STEP * 1000);
            if (inspect && inspect(i) === true) {
                return (i + 1) * TIME_STEP;
            }
        }
        return seconds;
    }
    // A fresh scene of a scenario, without the Auto Demo and with nothing drawn of the shapes.
    function resetFor(key) {
        scenario = key;
        setDemo(false);
        resetSimulation();
        setPhysicsShapes(false);
    }
    // The program of a scenario, from a fresh scene to its end.
    function runStage(key, inspect) {
        resetFor(key);
        runProgram();
        advance(60, function () {
            if (inspect && control1) {
                inspect();
            }
            return task.done;
        });
        check(task.state === 'DONE', 'The program of a scenario did not end well.', [key, task.state, task.failure]);
        return stats;
    }
    function withSettings(changes, body) {
        const before = Object.assign({}, settings);
        Object.assign(settings, changes);
        try {
            return body();
        } finally {
            settings = before;
        }
    }
    function random(seedValue) {
        let seed = seedValue;
        return function () {
            seed = (seed * 1103515245 + 12345) % 2147483648;
            return seed / 2147483648;
        };
    }
    function randomAngles(next) {
        return A.joints.map(function (joint) { return joint.min + (joint.max - joint.min) * next(); });
    }
    function counts() {
        return [scene.meshes.length, scene.materials.length, scene.transformNodes.length,
            scene.getPhysicsEngine().getBodies().length].concat(havok.HP_GetStatistics()[1]);
    }
    // The arm model itself as a rigid-body system, M q'' + C q' + g = tau + outside, stepped with
    // the controller of the sample on a move of 1.5 s. Returns the greatest residual without
    // outside torques, or the residual 1 s after `outside` starts.
    function modelRun(coriolis, outside) {
        const dt = TIME_STEP;
        let q = P.home.slice();
        let rates = [0, 0, 0, 0, 0, 0];
        let torques = [0, 0, 0, 0, 0, 0];
        const observer = O.create(P.gain, coriolis);
        const from = q.slice();
        const to = P.yawed(P.home, 60);
        to[1] += 10;
        to[2] += 15;
        let worst = 0;
        let late = null;
        for (let n = 0; n < 2.5 / dt; n++) {
            const t = n * dt;
            O.update(observer, q, rates, torques, dt);
            const x = Math.min(1, t / 1.5);
            const s = x * x * x * (x * (6 * x - 15) + 10);
            const speed = x < 1 ? 30 * x * x * (x - 1) * (x - 1) / 1.5 : 0;
            const acceleration = x < 1 ? 60 * x * (2 * x * x - 3 * x + 1) / 2.25 : 0;
            const wanted = {
                angles: from.map(function (v, i) { return v + (to[i] - v) * s; }),
                rates: from.map(function (v, i) { return (to[i] - v) * DEG * speed; }),
                accelerations: from.map(function (v, i) { return (to[i] - v) * DEG * acceleration; })
            };
            torques = O.control(q, rates, wanted, P.servo.omega, P.servo.ratio, TORQUE_LIMITS).torques;
            const extra = outside && t >= 1 ? outside : [0, 0, 0, 0, 0, 0];
            // C q' = M' q' - dT/dq, with M' q' from the momentum along the rates.
            const h = 1e-4;
            const up = O.momentum(q.map(function (v, i) { return v + rates[i] * h / DEG; }), rates);
            const down = O.momentum(q.map(function (v, i) { return v - rates[i] * h / DEG; }), rates);
            const slope = O.kineticSlope(q, rates);
            const gravity = D.gravity(q);
            const acc = D.solve(D.massMatrix(q), torques.map(function (v, i) {
                return v - gravity[i] - ((up[i] - down[i]) / (2 * h) - slope[i]) + extra[i];
            }));
            rates = rates.map(function (v, i) { return v + acc[i] * dt; });
            q = q.map(function (v, i) { return v + rates[i] * dt / DEG; });
            if (!outside) {
                worst = Math.max(worst, Math.max.apply(null, observer.residual.map(Math.abs)));
            } else if (late === null && t >= 2) {
                late = observer.residual.slice();
            }
        }
        return outside ? late : worst;
    }

    engine.stopRenderLoop();
    try {
        // The observer on the arm model: no residual without a touch, the outside torques with
        // one, and the force at a known point from the residual.
        {
            const free = modelRun(true);
            const without = modelRun(false);
            const outside = [5, -7, 3, 1, -1.5, 0.5];
            const felt = modelRun(true, outside);
            const next = random(5);
            let worstForce = 0;
            for (let n = 0; n < 30; n++) {
                const q = randomAngles(next);
                const frame = n % 6;
                const point = A.forward(q).frames[frame].position.map(function (v) { return v + next() * 0.2 - 0.1; });
                const force = [next() * 40 - 20, next() * 40 - 20, next() * 40 - 20];
                const J = O.pointJacobian(q, point, frame);
                const residual = [0, 1, 2, 3, 4, 5].map(function (i) {
                    return J[0][i] * force[0] + J[1][i] * force[1] + J[2][i] * force[2];
                });
                const found = O.forceAt(q, point, frame, residual);
                // Joints along a force feel nothing, so the force is found only where the
                // Jacobian of the point has three independent rows.
                const M = [0, 1, 2].map(function (a) {
                    return [0, 1, 2].map(function (b) {
                        return J[a].reduce(function (sum, v, i) { return sum + v * J[b][i]; }, 0);
                    });
                });
                const det = M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) +
                    M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
                if (frame >= 2 && Math.abs(det) > 1e-4) {
                    worstForce = Math.max(worstForce, Math.hypot(found[0] - force[0], found[1] - force[1], found[2] - force[2]));
                }
            }
            check(free < 0.1 && without > 3 && felt.every(function (v, i) { return near(v, outside[i], 1e-3); }) &&
                worstForce < 1e-6,
            'The observer does not do what its model says.', [free, without, felt, worstForce]);
            check(O.detects([0, 0, 6.1, 0, 0, 0], P.thresholds) && !O.detects([5.9, 7.9, 5.9, 1.9, 1.9, 0.9], P.thresholds) &&
                O.lastJoint([7, 9, 0, 0, 0, 0], P.thresholds) === 1 && O.lastJoint([0, 0, 0, 0, 0, 0], P.thresholds) === -1 &&
                O.lastJoint([0, 0, 3.1, 0, 0, 0], P.thresholds, 0.5) === 2,
            'Detection or the naming of the link is wrong on known numbers.');
            const hold = O.control(P.home, [0, 0, 0, 0, 0, 0],
                { angles: P.home, rates: [0, 0, 0, 0, 0, 0], accelerations: [0, 0, 0, 0, 0, 0] }, 20, 1, TORQUE_LIMITS);
            const cut = O.control(P.home, [0, 0, 0, 0, 0, 0],
                { angles: P.yawed(P.home, 90), rates: [0, 0, 0, 0, 0, 0], accelerations: [0, 0, 0, 0, 0, 0] }, 20, 1, TORQUE_LIMITS);
            const gravity = D.gravity(P.home);
            check(hold.torques.every(function (v, i) { return near(v, gravity[i], 1e-9); }) && !hold.saturated &&
                cut.saturated && Math.abs(cut.torques[0]) === TORQUE_LIMITS[0],
            'The joint controller is wrong at rest or at its limits.', [hold, cut]);
            results.push({ test: 'Observer on the model', freeResidual: free, withoutCoriolis: without, felt: felt, forceError: worstForce });
        }

        // The arm of Havok is the arm of the model, with joints that have no motor.
        {
            resetFor('free');
            const boxes = A.boxes(P.home);
            let worst = 0;
            arm.bodies.forEach(function (body, index) {
                worst = Math.max(worst, BABYLON.Vector3.Distance(body.mesh.position, toVector(boxes[index].center)));
            });
            const tool = A.forward(P.home).tool;
            check(worst < 1e-6 && BABYLON.Vector3.Distance(physicalTool(), toVector(tool)) < 1e-6 && arm.bodies.length === 11 &&
                near(TIME_STEP, 1 / 960, 1e-12) && mode === 'servo' && pads.length === 0,
            'The arm of Havok does not start as the model has it.', [worst, tool]);
            results.push({ test: 'Arm in Havok', bodies: arm.bodies.length, stepsPerSecond: 1 / TIME_STEP });
        }

        // Free motion: fast moves, detection on, no false alarm.
        let freePeak;
        {
            const s = runStage('free');
            freePeak = Math.max.apply(null, s.peakShare);
            check(s.events.length === 0 && freePeak < 0.25 && s.fastest > 1.5,
                'Free motion gave a false alarm, or came too near one.', [s.events, s.peakShare, s.fastest]);
            results.push({ test: 'Free motion', peakShare: s.peakShare, fastestTool: s.fastest });
        }

        // What makes false alarms: the observer without the Coriolis and centrifugal torques, and
        // thresholds below what the observer is off by.
        {
            const without = withSettings({ coriolis: false }, function () { return runStage('free'); });
            const low = withSettings({ thresholdScale: 0.08 }, function () { return runStage('free'); });
            check(without.events.length === 1 && without.events[0].pad === null && low.events.length === 1 && low.events[0].pad === null,
                'The observer without its Coriolis term, or with thresholds that are too low, did not give a false alarm.',
                [without.events, low.events]);
            results.push({ test: 'False alarms', withoutCoriolis: without.events[0].residual, lowThresholds: low.events[0].residual });
        }

        // A push: the residuals are the torques of the push, the force is found, and so is the link.
        {
            let start = null;
            const trace = [];
            const s = runStage('push', function () {
                if (control1.push && control1.push[1] === -40) {
                    if (start === null) {
                        start = physicsTicks * TIME_STEP;
                    }
                    trace.push([physicsTicks * TIME_STEP - start, observer.residual[2]]);
                }
            });
            const m = s.marks;
            const final = m.forearm.residual[2];
            const rise = trace.find(function (entry) { return entry[1] >= final * (1 - Math.exp(-1)); });
            const forearmError = Math.hypot(m.forearm.estimate[0], m.forearm.estimate[1] + 40, m.forearm.estimate[2]);
            const toolError = Math.hypot(m.tool.estimate[0] - 30, m.tool.estimate[1], m.tool.estimate[2]);
            const after = Math.max.apply(null, m['forearm-after'].residual.concat(m['tool-after'].residual).map(Math.abs));
            check(forearmError < 0.5 && toolError < 0.5 && after < 0.2,
                'The force of a push was not found from the residuals.', [m.forearm.estimate, m.tool.estimate, after]);
            check(s.events.length === 2 && s.events[0].joint === 2 && s.events[1].joint === 4,
                'The links of the pushes were not named as they should be.', s.events);
            // The residual follows a step with a lag of 1 / gain.
            check(rise && near(rise[0], 1 / P.gain[2], 0.006), 'The residual does not follow a push with the lag of its gain.', [rise, final]);
            results.push({ test: 'A push', forearmFound: m.forearm.estimate, toolFound: m.tool.estimate,
                links: s.events.map(function (e) { return e.link; }), riseSeconds: rise[0] });
        }

        // The hand turns into the post: the reactions.
        const hits = {};
        for (const reaction of ['none', 'stop', 'retract', 'float']) {
            let freed = null;
            const s = runStage('hit-' + reaction, function () {
                const event = stats.events[0];
                if (event && freed === null && physicsTicks * TIME_STEP - event.time >= 0.3) {
                    freed = pads[0].force;
                }
            });
            check(s.events.length === 1 && s.events[0].pad === 'post',
                'The collision with the post was not detected once.', [reaction, s.events]);
            hits[reaction] = { delay: s.events[0].delay, peak: s.marks.hit.pads[0].peak, end: s.marks.hit.pads[0].force,
                after: freed, saturated: s.saturated, link: s.events[0].link, speed: s.events[0].toolSpeed };
        }
        {
            const h = hits;
            check(Object.keys(h).every(function (key) { return h[key].delay < 0.01 && h[key].speed > 0.3; }),
                'A collision was found too late.', h);
            check(h.none.peak > 70 && h.none.end > 60 && h.none.saturated > 0,
                'Without a reaction the arm did not press as hard as its motors can.', h.none);
            check(h.stop.peak < 25 && h.stop.end < 1 && h.retract.peak < 25 && h.retract.after < 0.5 && h.retract.end < 0.5 &&
                h.float.peak < 25 && h.float.end < 1,
            'A reaction did not keep the force on the post small.', h);
            results.push({ test: 'Reactions', none: h.none, stop: h.stop, retract: h.retract, float: h.float });
        }

        // A faster turn hits harder: the reaction comes as soon, but the arm has more to stop.
        {
            const fast = withSettings({ sweepSeconds: 2 }, function () { return runStage('hit-stop'); });
            const slow = withSettings({ sweepSeconds: 8 }, function () { return runStage('hit-stop'); });
            const peaks = [slow.marks.hit.pads[0].peak, hits.stop.peak, fast.marks.hit.pads[0].peak];
            check(peaks[0] < peaks[1] && peaks[1] < peaks[2] && fast.events[0].delay < 0.01 && slow.events[0].delay < 0.01,
                'The force of the collision does not grow with the speed.', peaks);
            results.push({ test: 'Speed of the turn', peaks: peaks,
                speeds: [slow.events[0].toolSpeed, hits.stop.speed, fast.events[0].toolSpeed] });
        }

        // Which link: three touches, three links.
        {
            const s = runStage('which');
            const found = s.events.map(function (e) { return [e.pad, e.joint, e.link, e.delay]; });
            check(s.events.length === 3 && s.events[0].pad === 'upper-arm-pad' && s.events[0].joint === 1 &&
                s.events[1].pad === 'forearm-pad' && s.events[1].joint === 2 &&
                s.events[2].pad === 'hand-pad' && s.events[2].joint === 4 &&
                s.events.every(function (e) { return e.delay < 0.02; }) &&
                ['upper-arm', 'forearm', 'hand'].every(function (name) { return s.marks[name].pads.every(function (p) { return p.peak < 30; }); }),
            'The touches were not found on their links.', found);
            results.push({ test: 'Which link', found: found,
                peaks: s.marks.hand.pads.map(function (p) { return p.peak; }) });
        }

        // The settings: they are taken when a program starts, and locked while the Auto Demo runs.
        {
            resetFor('hit-stop');
            document.getElementById('threshold').value = '1.5';
            document.getElementById('threshold').dispatchEvent(new Event('input'));
            document.getElementById('gain').value = '60';
            document.getElementById('gain').dispatchEvent(new Event('input'));
            document.getElementById('sweep').value = '5';
            document.getElementById('sweep').dispatchEvent(new Event('input'));
            document.getElementById('coriolis').checked = false;
            document.getElementById('coriolis').dispatchEvent(new Event('change'));
            const program = scenarioSettings().program();
            const turn = program.find(function (step) { return step.hit; });
            check(near(thresholds()[0], 9, 1e-9) && observer.gain[3] === 60 && !observer.coriolis && turn.seconds === 5 &&
                document.getElementById('threshold-value').textContent === '1.50 x',
            'The settings were not taken.', [thresholds(), observer.gain, turn]);
            setDemo(true);
            updateReadouts();
            check(['threshold', 'gain', 'sweep', 'coriolis', 'run'].every(function (id) { return document.getElementById(id).disabled; }),
                'The settings are not locked while the Auto Demo runs.');
            settings = Object.assign({}, DEFAULTS);
            setDemo(false);
            results.push({ test: 'Settings', thresholds: thresholds(), gain: settings.gain });
        }

        // What is drawn: the arrows of a push, the link that was found, the force on the post.
        {
            resetFor('push');
            runProgram();
            advance(2.5);
            updateReadouts();
            const push = display.push;
            const found = display.estimate;
            const red = arm.bodies.filter(function (body) { return body.mesh.material === display.alarm; }).map(function (body) { return body.name; });
            check(push.node.isEnabled() && found.node.isEnabled() && push.sign.written.indexOf('40 N') > 0 &&
                found.sign.written.indexOf('40 N') > 0 && JSON.stringify(red) === JSON.stringify(['forearm']) &&
                document.getElementById('link').textContent === 'forearm (J3)',
            'The push, the force found or the link is not drawn.', [push.sign.written, found.sign.written, red]);
            advance(1);
            updateReadouts();
            check(!push.node.isEnabled() && !found.node.isEnabled(), 'The arrows stay after the push.');
            resetFor('hit-none');
            runProgram();
            advance(4.6);
            updateReadouts();
            const sign = display.padSigns[0].written;
            check(sign.indexOf('on the post') === 0 && Math.abs(parseFloat(sign.split('|')[1]) - pads[0].force) < 0.1 &&
                document.getElementById('hud-event').textContent.indexOf('ms') > 0,
            'The force on the post or the collision is not shown.', [sign, document.getElementById('hud-event').textContent]);
            results.push({ test: 'Display', pushSign: push.sign.written, padSign: sign, red: red });
        }

        // Pause and single steps.
        {
            resetFor('free');
            runProgram();
            advance(1.2);
            setPaused(true);
            const ticks = physicsTicks;
            const seconds = task.seconds;
            stepOnce();
            stepOnce();
            check(paused && !scene.physicsEnabled && physicsTicks === ticks + 2 && near(task.seconds - seconds, 2 * TIME_STEP, 1e-12),
                'A step is not one tick of the physics, the controller and the observer.', [physicsTicks - ticks, task.seconds - seconds]);
            setPaused(false);
            results.push({ test: 'Pause and step', ticks: physicsTicks - ticks });
        }

        // The run does not depend on the frame rate of the display.
        {
            const list = [];
            for (const fps of [30, 60, 144]) {
                resetFor('hit-stop');
                runProgram();
                while (physicsTicks < 3600 - 40) {
                    scene._advancePhysicsEngineStep(1000 / fps);
                }
                while (physicsTicks < 3600) {
                    scene._advancePhysicsEngineStep(TIME_STEP * 1000);
                }
                list.push([physicsTicks, task.index, pads[0].force, stats.events.length].concat(observer.residual, measuredAngles()));
            }
            const frameError = Math.max.apply(null, list.map(function (values) {
                return Math.max.apply(null, values.map(function (value, index) {
                    return Math.abs(value - list[0][index]);
                }));
            }));
            check(frameError < 1e-9 && task.busy && list[0][0] === 3600 && list[0][3] === 1, 'The run depends on the render frame rate.', list);
            results.push({ test: '30 / 60 / 144 FPS', maxDifference: frameError, ticks: list[0][0] });
        }

        // One loop of the Auto Demo: its six stages, one after the other.
        {
            scenario = 'free';
            setDemo(true);
            resetSimulation();
            setPhysicsShapes(false);
            const outcomes = [];
            let seconds = 0;
            for (let stage = 0; stage < DEMO_SCENARIOS.length; stage++) {
                check(scenario === DEMO_SCENARIOS[stage].key && autoDemo && task.state === 'IDLE',
                    'The Auto Demo is not at the stage that it should be at.', [stage, scenario, task.state]);
                seconds += advance(120, function () { return resetPending; });
                outcomes.push(task.state + (task.failure ? ': ' + task.failure : ''));
                // The page starts the next stage between two frames.
                nextStage();
                setPhysicsShapes(false);
            }
            check(outcomes.length === 6 && outcomes.every(function (o) { return o === 'DONE'; }) && scenario === 'free' &&
                runs.done === 6 && runs.failed === 0 && physicsTicks === 0,
            'The loop of the Auto Demo did not run as it should.', [outcomes, scenario, runs, seconds]);
            results.push({ test: 'Auto Demo loop', outcomes: outcomes, loopSeconds: seconds });
        }

        // Show Physics Shapes draws every body, and Reset leaves nothing behind.
        {
            resetFor('which');
            setPhysicsShapes(true);
            const bodies = scene.getPhysicsEngine().getBodies().length;
            check(physicsViewer._numBodies === bodies && bodies === 18, 'Not every body has a physics shape to draw.',
                [physicsViewer._numBodies, bodies]);
            setPhysicsShapes(false);
            check(physicsViewer._numBodies === 0, 'The physics shapes were not hidden.');
            const state = {};
            for (let i = 0; i < 14; i++) {
                scenario = SCENARIOS[i % SCENARIOS.length].key;
                resetSimulation();
                setPhysicsShapes(i % 2 === 0);
                runProgram();
                advance(1);
                updateReadouts();
                setPhysicsShapes(false);
                resetSimulation();
                setPhysicsShapes(false);
                // A fresh scene of a scenario always has the same objects.
                const now = JSON.stringify(counts());
                state[scenario] = state[scenario] || now;
                check(state[scenario] === now, 'Reset leaked objects.', [i, scenario, state[scenario], now]);
            }
            scenario = 'hit-stop';
            resetSimulation();
            settings.thresholdScale = 2;
            settings.gain = 10;
            settings.coriolis = false;
            setDemo(false);
            setPhysicsShapes(false);
            document.getElementById('reset').click();
            check(autoDemo && !paused && physicsTicks === 0 && shapesVisible && task.state === 'IDLE' && mode === 'servo' &&
                settings.thresholdScale === 1 && settings.gain === 40 && settings.coriolis && settings.sweepSeconds === P.sweep.seconds &&
                runs.done === 0 && runs.failed === 0 && document.getElementById('demo').checked &&
                document.getElementById('shapes').checked && document.getElementById('scenario').value === 'hit-stop' &&
                document.getElementById('threshold').value === '1' && document.getElementById('gain').value === '40' &&
                document.getElementById('coriolis').checked,
            'Reset did not restore the initial state.');
            results.push({ test: 'Physics shapes and reset', bodies: bodies });
        }
        console.table(results);
        return results;
    } finally {
        scenario = 'free';
        settings = Object.assign({}, DEFAULTS);
        setDemo(true);
        resetSimulation();
        engine.runRenderLoop(function () { scene.render(); });
    }
}
