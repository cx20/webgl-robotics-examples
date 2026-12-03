// Run from the PlayCanvas + Ammo.js Cart Pole sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page. Positions are compared in the
// left-handed frame of the Babylon.js sample; the track runs along X and the hinge turns about Z, which the
// mirror of the scene in Z keeps.
export function runCartPoleTests() {
    const s = window.sample;
    const results = [];
    const L = CartPoleLqr;
    const Model = s.Model;
    const Ctl = s.Ctl;
    const P = s.P;
    const DEG = s.DEG;
    const TIME_STEP = s.TIME_STEP;
    const SCENARIOS = s.SCENARIOS;
    const DEMO_SCENARIOS = s.DEMO_SCENARIOS;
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
            s.step();
            if (inspect && inspect(i) === true) {
                return (i + 1) * TIME_STEP;
            }
        }
        return seconds;
    }
    // A fresh world of a scenario, without the Auto Demo and with nothing drawn of the shapes.
    function resetFor(key) {
        s.scenario = key;
        s.setDemo(false);
        s.resetSimulation();
        s.setPhysicsShapes(false);
    }
    // The program of a scenario, from a fresh world to its end.
    function runStage(key, inspect) {
        resetFor(key);
        s.runProgram();
        advance(60, function () {
            if (inspect) {
                inspect();
            }
            return s.task.done;
        });
        check(s.task.state === 'DONE', 'The program of a scenario did not end well.', [key, s.task.state, s.task.failure]);
        return s.stats;
    }
    function period(start, seconds) {
        const dt = 1 / 4000;
        let state = start.slice();
        const crossings = [];
        for (let n = 0; n < seconds / dt; n++) {
            const next = Model.step(state, 0, dt);
            const before = Model.wrap(state[1] - Math.PI);
            const after = Model.wrap(next[1] - Math.PI);
            if (before < 0 && after >= 0) {
                crossings.push((n + 1) * dt - dt * after / (after - before));
            }
            state = next;
        }
        return (crossings[crossings.length - 1] - crossings[0]) / (crossings.length - 1);
    }
    function swingOf(stats) {
        const m = stats.marks.end;
        return { period: s.measuredPeriod(m.crossings), loss: 1 - m.amplitudes[m.amplitudes.length - 1] / m.amplitudes[0],
            massCenter: m.massCenter, travel: m.travel };
    }

    s.stopLoop();
    try {
        // The equations, the linear model and the LQR on numbers.
        {
            const lin = Model.linearized();
            // A and B against differences of the full equations at the top.
            let jacobianError = 0;
            const h = 1e-6;
            for (let j = 0; j < 4; j++) {
                const up = [0, 0, 0, 0];
                const down = [0, 0, 0, 0];
                up[j] = h;
                down[j] = -h;
                const a = Model.derivative(up, 0);
                const b = Model.derivative(down, 0);
                for (let i = 0; i < 4; i++) {
                    jacobianError = Math.max(jacobianError, Math.abs((a[i] - b[i]) / (2 * h) - lin.A[i][j]));
                }
            }
            const fa = Model.derivative([0, 0, 0, 0], h);
            const fb = Model.derivative([0, 0, 0, 0], -h);
            for (let i = 0; i < 4; i++) {
                jacobianError = Math.max(jacobianError, Math.abs((fa[i] - fb[i]) / (2 * h) - lin.B[i][0]));
            }
            // The discrete model against the linear equations stepped finely.
            const dt = TIME_STEP;
            const d = L.discretize(lin.A, lin.B, dt);
            let state = [0.1, 0.05, -0.2, 0.3];
            const n = 1000;
            for (let k = 0; k < n; k++) {
                const ds = lin.A.map(function (row, i) {
                    return row.reduce(function (sum, v, j) { return sum + v * state[j]; }, 0) + lin.B[i][0] * 2;
                });
                const s2 = state.map(function (v, i) { return v + ds[i] * dt / n / 2; });
                const ds2 = lin.A.map(function (row, i) {
                    return row.reduce(function (sum, v, j) { return sum + v * s2[j]; }, 0) + lin.B[i][0] * 2;
                });
                state = state.map(function (v, i) { return v + ds2[i] * dt / n; });
            }
            const start = [0.1, 0.05, -0.2, 0.3];
            const discrete = d.Ad.map(function (row, i) {
                return row.reduce(function (sum, v, j) { return sum + v * start[j]; }, 0) + d.Bd[i][0] * 2;
            });
            const discreteError = Math.max.apply(null, discrete.map(function (v, i) { return Math.abs(v - state[i]); }));
            // The Riccati equation holds for the solution.
            const g = L.gains(d.Ad, d.Bd, [10, 100, 1, 1], 0.1);
            const At = L.transpose(d.Ad);
            const PB = L.multiply(g.P, d.Bd);
            const scalar = 0.1 + L.multiply(L.transpose(d.Bd), PB)[0][0];
            const right = L.add(L.add(L.multiply(L.multiply(At, g.P), d.Ad),
                L.multiply(L.multiply(At, PB), L.multiply(L.transpose(PB), d.Ad)).map(function (row) {
                    return row.map(function (v) { return v / scalar; });
                }), -1), [[10, 0, 0, 0], [0, 100, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]);
            let riccati = 0;
            right.forEach(function (row, i) {
                row.forEach(function (v, j) { riccati = Math.max(riccati, Math.abs(v - g.P[i][j]) / (1 + Math.abs(g.P[i][j]))); });
            });
            const poles = L.poles(lin.A, lin.B, g.K);
            // (x - 1)(x + 2)(x^2 + 1) = x^4 + x^3 - x^2 + x - 2
            const known = L.roots([1, 1, -1, 1, -2]);
            const expected = [[-2, 0], [0, -1], [0, 1], [1, 0]];
            const rootError = Math.max.apply(null, expected.map(function (e) {
                return Math.min.apply(null, known.map(function (r) { return Math.hypot(r[0] - e[0], r[1] - e[1]); }));
            }));
            check(jacobianError < 1e-6 && discreteError < 1e-9 && riccati < 1e-9 && g.iterations > 0 && rootError < 1e-9 &&
                poles.every(function (p) { return p[0] < -0.5; }) && g.K[1] < -50,
            'The linear model or the LQR is wrong.', [jacobianError, discreteError, riccati, g.iterations, rootError, poles, g.K]);
            // The full equations keep the energy and the centre of mass without a force, and the
            // force for an acceleration of the cart gives it.
            let e = [0, 2.5, 0, 0];
            const energy = function (q) {
                const M = Model.cart.mass;
                const m = Model.pole.mass;
                const l = Model.half;
                return (M + m) * q[2] * q[2] / 2 + m * l * q[2] * q[3] * Math.cos(q[1]) + Model.hingeInertia * q[3] * q[3] / 2 +
                    m * Model.G * l * Math.cos(q[1]);
            };
            const e0 = energy(e);
            const c0 = Model.massCenter(e);
            for (let k = 0; k < 4000; k++) {
                e = Model.step(e, 0, 1e-3);
            }
            const forced = [0.2, 0.7, 0.4, -1.1];
            const a = Model.accelerations(forced, Model.forceFor(forced, 3.5))[0];
            const small = period([0, Math.PI - 0.01, 0, 0], 8);
            check(near(energy(e), e0, 1e-9) && near(Model.massCenter(e), c0, 1e-9) && near(a, 3.5, 1e-12) &&
                near(small, Model.hangingPeriod(true), 1e-4) && Model.hangingPeriod(true) < Model.hangingPeriod(false),
            'The equations of motion are not consistent.', [energy(e) - e0, Model.massCenter(e) - c0, a, small]);
            results.push({ test: 'Model and LQR', K: g.K, poles: poles, iterations: g.iterations, smallPeriod: small,
                fixedPeriod: Model.hangingPeriod(false) });
        }

        // The rig in Ammo is the rig of the model. This build of Ammo does not bind the getters of
        // mass and inertia, so they are measured: an impulse on the cart with the pole free, 5 degrees
        // off the top, changes the rates of the cart and the pole as the equations say for the masses
        // and the moment of inertia of the model.
        {
            resetFor('balance');
            const pose = s.bodyPose(s.rig.pole.body);
            const hinge = s.toLeft(pose.position.clone().sub(pose.rotation.transformVector(s.scenePoint(0, Model.half, 0))));
            const counts = s.counts();
            const rig = s.rig;
            check(near(hinge[0], 0, 1e-6) && near(hinge[1], Model.track.height, 1e-6) && near(hinge[2], s.POLE_OFFSET, 1e-6) &&
                near(Model.wrap(s.reading[1]), 5 * DEG, 1e-6) && rig.held && rig.cart.mass === Model.cart.mass &&
                rig.pole.mass === Model.pole.mass && near(rig.pole.inertia[2], Model.inertia, 1e-15) &&
                near(TIME_STEP, 1 / 960, 1e-12) && rig.constraints.length === 2 && counts.bodies === 8,
            'The rig of Ammo does not start as the model has it.', [hinge, s.reading, counts]);
            // The impulse, and the rates after one step against the equations.
            s.release();
            const impulse = 0.1;
            const before = s.reading.slice();
            const theta = Model.wrap(before[1]);
            const vector = new Ammo.btVector3(impulse, 0, 0);
            const zero = new Ammo.btVector3(0, 0, 0);
            rig.cart.body.applyImpulse(vector, zero);
            Ammo.destroy(vector);
            Ammo.destroy(zero);
            const M = Model.cart.mass;
            const m = Model.pole.mass;
            const ml = m * Model.half * Math.cos(theta);
            const det = (M + m) * Model.hingeInertia - ml * ml;
            const kicked = [0, theta, Model.hingeInertia * impulse / det, -ml * impulse / det];
            // The rates after 20 steps against the equations. The rates are read before a step, so
            // the 21st step reads what the first 20 did. Bullet shares the impulse out between the
            // cart and the pole over the first two steps; after that they follow the equations.
            let expected = kicked;
            for (let k = 0; k < 20; k++) {
                expected = Model.step(expected, 0, TIME_STEP);
            }
            advance(21 * TIME_STEP);
            const after = s.reading;
            const rateError = [(after[2] - expected[2]) / kicked[2], (after[3] - expected[3]) / kicked[3]];
            check(Math.abs(rateError[0]) < 0.005 && Math.abs(rateError[1]) < 0.005,
                'The masses or the moment of inertia of the rig are not those of the model.', [after, expected]);
            results.push({ test: 'Rig in Ammo', bodies: counts.bodies, stepsPerSecond: 1 / TIME_STEP,
                cartRate: [after[2], expected[2]], poleRate: [after[3], expected[3]], rateError: rateError });
        }

        // The free swing: the period of the equations, little damping, and the centre of mass
        // stays where it was. The Babylon.js test shows that Havok damps the swing without the weak
        // gravity of its world; in Ammo the weak gravity, with every body taking it a million times
        // over, changes nothing, and the sample has the gravity of the model in its world.
        {
            const swing = swingOf(runStage('free'));
            const gravity = s.app.systems.rigidbody.gravity.y;
            const before = s.gravityScale;
            let weak;
            try {
                s.gravityScale = 1e6;
                weak = swingOf(runStage('free'));
            } finally {
                s.gravityScale = before;
            }
            check(Math.abs(swing.period / s.modelPeriod() - 1) < 0.003 && swing.loss < 0.03 && swing.massCenter < 1e-4 &&
                swing.travel[1] > 0.02 && s.gravityScale === 1 && near(gravity, -Model.G, 1e-12) &&
                Math.abs(weak.period / swing.period - 1) < 1e-4 && Math.abs(weak.loss - swing.loss) < 0.001,
            'The free swing is not what the equations say.', [swing, s.modelPeriod(), weak]);
            results.push({ test: 'Free swing', period: swing.period, modelPeriod: s.modelPeriod(), amplitudeLoss: swing.loss,
                massCenterDrift: swing.massCenter, cartSwing: swing.travel[1], withWeakGravity: weak });
        }

        // Balance from 5 degrees, as the linear model has it.
        {
            const st = runStage('balance');
            const m = st.marks.end;
            check(m.gap.rms < 0.01 * DEG && m.gap.worst < 0.05 * DEG && Math.abs(m.state[1]) < 0.05 * DEG &&
                Math.abs(m.state[0]) < 0.005 && st.saturatedSeconds === 0 && st.peakForce > 3,
            'The LQR did not bring the pole up as the linear model says.', m);
            results.push({ test: 'Balance', rmsDeg: m.gap.rms / DEG, worstDeg: m.gap.worst / DEG, peakForce: st.peakForce,
                endDeg: m.state[1] / DEG, endMeters: m.state[0] });
        }

        // Pushes: three are made up for, the fourth is too big.
        {
            const st = runStage('push');
            const m = st.marks;
            const peaks = ['push-1', 'push-2', 'push-3'].map(function (name) { return m[name].peakAngle / DEG; });
            check(m['push-3'].fallen === null && peaks[0] < peaks[1] && peaks[1] < peaks[2] && peaks[2] < 30 &&
                m['push-1'].saturatedSeconds === 0 && m['push-3'].saturatedSeconds > 0 && m.end.fallen !== null &&
                st.stopHits === 0 && m['push-3'].travel[1] < Model.track.travel,
            'The pushes were not made up for as they should be.', [peaks, m['push-3'], m.end.fallen]);
            results.push({ test: 'Pushes', peaksDeg: peaks, travel3: m['push-3'].travel, fellAt: m.end.fallen.time,
                saturated: [m['push-2'].saturatedSeconds, m['push-3'].saturatedSeconds - m['push-2'].saturatedSeconds] });
        }

        // A move: the cart first goes the wrong way, by as much as the linear model says.
        {
            const st = runStage('move');
            const m = st.marks;
            const predicted = Ctl.predict(s.controller, [0, 0, 0, 0], 15, P.schedule(P.move.program));
            const low = Math.min.apply(null, predicted.slice(0, Math.round(5.5 / TIME_STEP)).map(function (v) { return v[0]; }));
            check(near(m.right.travel[0], low, 0.002) && m.right.travel[0] < -0.02 && near(m.right.state[0], 0.6, 0.01) &&
                near(m.left.state[0], -0.6, 0.01) && Math.abs(m.end.state[0]) < 0.01 && m.end.gap.rms < 0.05 * DEG,
            'The move did not go as the linear model says.', [m.right, low, m.left.state, m.end]);
            results.push({ test: 'Move', wrongWay: m.right.travel[0], predicted: low, rmsDeg: m.end.gap.rms / DEG,
                places: [m.right.state[0], m.left.state[0], m.end.state[0]] });
        }

        // The swing-up: the energy brings the pole near the top, and the LQR catches it.
        {
            const st = runStage('swing');
            const c = s.controller.caught;
            const end = st.marks.end;
            check(c && c.time < 6 && Math.abs(c.angle) < Ctl.SWING.catchAngle + 1e-9 && Math.abs(Model.wrap(end.state[1])) < 0.1 * DEG &&
                Math.abs(end.state[0]) < 0.01 && end.travel[0] > -0.8 && end.travel[1] < 0.8 && s.controller.mode === 'balance',
            'The pole was not swung up and caught.', [c, end]);
            results.push({ test: 'Swing-up', caughtAt: c.time, angleDeg: c.angle / DEG, rateDeg: c.rate / DEG, travel: end.travel });
        }

        // Delay: the longer the delay, the more the pole swings after the same push; it falls at
        // 80 ms, beyond the longest delay that the linear model stands.
        {
            const st = runStage('delay');
            const m = st.marks;
            const peaks = ['delay-20', 'delay-40', 'delay-50'].map(function (name) { return m[name].peakAngle / DEG; });
            const critical = Ctl.criticalDelay(s.controller);
            check(peaks[0] < peaks[1] && peaks[1] < peaks[2] && m['delay-50'].lastSecondPeak < 1 * DEG && m['delay-50'].fallen === null &&
                m.end.fallen !== null && critical > P.delays[2] && critical < P.tooLate,
            'The delays did not do what they should.', [peaks, m['delay-50'], critical]);
            results.push({ test: 'Delay', peaksDeg: peaks, criticalDelay: critical, fellAt: m.end.fallen.time,
                pushedAt: m['delay-50'].seconds, leftStop: Model.track.travel + m.end.travel[0] });
        }

        // The settings: taken when a program starts, and locked while the Auto Demo runs.
        {
            resetFor('balance');
            document.getElementById('limit').value = '12';
            document.getElementById('limit').dispatchEvent(new Event('input'));
            document.getElementById('weight').value = '40';
            document.getElementById('weight').dispatchEvent(new Event('input'));
            document.getElementById('lag').value = '30';
            document.getElementById('lag').dispatchEvent(new Event('input'));
            const before = s.controller.K.slice();
            s.runProgram();
            const c = s.controller;
            check(c.limit === 12 && c.delaySteps === Math.round(0.03 / TIME_STEP) && c.K[0] < before[0] &&
                document.getElementById('limit-value').textContent === '12 N' && document.getElementById('lag-value').textContent === '30 ms',
            'The settings were not taken.', [c.limit, c.delaySteps, c.K, before]);
            s.setDemo(true);
            s.updateReadouts();
            check(['limit', 'weight', 'lag', 'run'].every(function (id) { return document.getElementById(id).disabled; }) &&
                !document.getElementById('push').disabled,
            'The settings are not locked while the Auto Demo runs.');
            s.settings = Object.assign({}, s.DEFAULTS);
            s.setDemo(false);
            results.push({ test: 'Settings', K: before });
        }

        // What is drawn: the force of the motor, a push, the linear model and the wanted place.
        {
            resetFor('move');
            s.runProgram();
            advance(1.3);
            s.updateReadouts();
            const display = s.display;
            check(display.force.node.enabled && display.ghostPole.enabled && display.wanted.enabled &&
                near(s.toLeft(display.wanted.getPosition())[0], 0.6, 1e-6) &&
                near(s.toLeft(display.ghostCart.getPosition())[0], s.prediction.now[0], 1e-6) &&
                near(s.toLeft(display.ghostPole.getPosition())[2], s.POLE_OFFSET, 1e-6),
            'The force, the linear model or the wanted place is not drawn.');
            document.getElementById('model').checked = false;
            document.getElementById('model').dispatchEvent(new Event('change'));
            s.updateReadouts();
            check(!display.ghostPole.enabled, 'The linear model is drawn while it should not be.');
            document.getElementById('model').checked = true;
            document.getElementById('model').dispatchEvent(new Event('change'));
            resetFor('push');
            s.runProgram();
            advance(1.1);
            s.updateReadouts();
            check(s.display.push.node.enabled && !s.display.ghostPole.enabled, 'The push is not drawn.');
            advance(0.5);
            s.updateReadouts();
            check(!s.display.push.node.enabled, 'The push stays drawn.');
            results.push({ test: 'Display' });
        }

        // Push the Pole: a push at any time, with no program.
        {
            resetFor('free');
            advance(0.1);
            const before = s.reading[3];
            document.getElementById('push').click();
            advance(2 * TIME_STEP);
            check(Math.abs(s.reading[3] - before) > 0.2 && s.lastPush && Math.abs(s.lastPush.impulse) === s.MANUAL_PUSH &&
                s.task.state === 'IDLE' && !s.rig.held,
            'Push the Pole did not push the pole.', [before, s.reading[3], s.lastPush]);
            results.push({ test: 'Push the Pole', rateChange: s.reading[3] - before });
        }

        // Pause and single steps.
        {
            resetFor('balance');
            s.runProgram();
            advance(1.2);
            s.setPaused(true);
            const ticks = s.physicsTicks;
            const seconds = s.task.seconds;
            s.advanceFrame(100);
            const frozen = s.physicsTicks === ticks;
            s.stepOnce();
            s.stepOnce();
            check(s.paused && frozen && s.physicsTicks === ticks + 2 && near(s.task.seconds - seconds, 2 * TIME_STEP, 1e-12),
                'A step is not one tick of the physics and the controller.', [s.physicsTicks - ticks, s.task.seconds - seconds]);
            s.setPaused(false);
            results.push({ test: 'Pause and step', ticks: s.physicsTicks - ticks });
        }

        // The run does not depend on the frame rate of the display.
        {
            const list = [];
            for (const fps of [30, 60, 144]) {
                resetFor('swing');
                s.runProgram();
                while (s.physicsTicks < 3840 - 40) {
                    s.advanceFrame(1000 / fps);
                }
                while (s.physicsTicks < 3840) {
                    s.step();
                }
                list.push([s.physicsTicks, s.task.index, s.controller.force].concat(s.reading));
            }
            const frameError = Math.max.apply(null, list.map(function (values) {
                return Math.max.apply(null, values.map(function (value, index) {
                    return Math.abs(value - list[0][index]);
                }));
            }));
            check(frameError < 1e-9 && s.task.busy && list[0][0] === 3840, 'The run depends on the render frame rate.', list);
            results.push({ test: '30 / 60 / 144 FPS', maxDifference: frameError, ticks: list[0][0] });
        }

        // One loop of the Auto Demo: its six stages, one after the other.
        {
            s.scenario = 'free';
            s.setDemo(true);
            s.resetSimulation();
            s.setPhysicsShapes(false);
            const outcomes = [];
            let seconds = 0;
            for (let stage = 0; stage < DEMO_SCENARIOS.length; stage++) {
                check(s.scenario === DEMO_SCENARIOS[stage].key && s.autoDemo && s.task.state === 'IDLE',
                    'The Auto Demo is not at the stage that it should be at.', [stage, s.scenario, s.task.state]);
                seconds += advance(120, function () { return s.resetPending; });
                outcomes.push(s.task.state + (s.task.failure ? ': ' + s.task.failure : ''));
                // The page starts the next stage between two frames.
                s.nextStage();
                s.setPhysicsShapes(false);
            }
            check(outcomes.length === 6 && outcomes.every(function (o) { return o === 'DONE'; }) && s.scenario === 'free' &&
                s.runs.done === 6 && s.runs.failed === 0 && s.physicsTicks === 0,
            'The loop of the Auto Demo did not run as it should.', [outcomes, s.scenario, s.runs, seconds]);
            results.push({ test: 'Auto Demo loop', outcomes: outcomes, loopSeconds: seconds });
        }

        // Show Physics Shapes draws every body, and Reset leaves nothing behind.
        {
            resetFor('swing');
            s.setPhysicsShapes(true);
            const records = [s.rig.cart, s.rig.pole].concat(s.fixtures);
            const shown = function () {
                return records.filter(function (record) { return record.overlay.enabled; }).length;
            };
            const bodies = s.counts().bodies;
            // Each wireframe has the size of its collision shape.
            const sizeError = Math.max.apply(null, records.map(function (record) {
                const scale = record.overlay.getLocalScale();
                const half = record.entity.collision.halfExtents;
                return Math.max(Math.abs(scale.x - 2 * half.x), Math.abs(scale.y - 2 * half.y), Math.abs(scale.z - 2 * half.z));
            }));
            check(shown() === bodies && bodies === 8 && records.length === 8 && sizeError < 1e-6,
                'Not every body has a physics shape to draw.', [shown(), bodies, sizeError]);
            s.setPhysicsShapes(false);
            check(shown() === 0, 'The physics shapes were not hidden.');
            const state = {};
            for (let i = 0; i < 12; i++) {
                s.scenario = SCENARIOS[i % SCENARIOS.length].key;
                s.resetSimulation();
                s.setPhysicsShapes(i % 2 === 0);
                s.runProgram();
                advance(1.2);
                s.updateReadouts();
                s.setPhysicsShapes(false);
                s.resetSimulation();
                s.setPhysicsShapes(false);
                // A fresh world of a scenario always has the same objects.
                const now = JSON.stringify(s.counts());
                state[s.scenario] = state[s.scenario] || now;
                check(state[s.scenario] === now, 'Reset leaked objects.', [i, s.scenario, state[s.scenario], now]);
            }
            s.scenario = 'delay';
            s.resetSimulation();
            s.settings.limit = 10;
            s.settings.weight = 50;
            s.settings.delay = 0.04;
            s.modelVisible = false;
            s.setDemo(false);
            s.setPhysicsShapes(false);
            document.getElementById('reset').click();
            const settings = s.settings;
            check(s.autoDemo && !s.paused && s.physicsTicks === 0 && s.shapesVisible && s.modelVisible && s.task.state === 'IDLE' &&
                settings.limit === 20 && settings.weight === 10 && settings.delay === 0 && s.runs.done === 0 && s.runs.failed === 0 &&
                document.getElementById('demo').checked && document.getElementById('shapes').checked &&
                document.getElementById('model').checked && document.getElementById('scenario').value === 'delay' &&
                document.getElementById('limit').value === '20' && document.getElementById('lag').value === '0',
            'Reset did not restore the initial state.');
            results.push({ test: 'Physics shapes and reset', bodies: bodies, counts: JSON.parse(state.delay) });
        }
        console.table(results);
        return results;
    } finally {
        s.scenario = 'free';
        s.settings = Object.assign({}, s.DEFAULTS);
        s.gravityScale = 1;
        s.setDemo(true);
        s.resetSimulation();
        s.startLoop();
    }
}
