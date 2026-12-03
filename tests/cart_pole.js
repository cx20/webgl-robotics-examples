// Run from the Cart Pole sample's browser console; no test framework or build is required.
export function runCartPoleTests() {
    const results = [];
    const L = CartPoleLqr;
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
            if (inspect) {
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
    function counts() {
        return [scene.meshes.length, scene.materials.length, scene.transformNodes.length,
            scene.getPhysicsEngine().getBodies().length].concat(havok.HP_GetStatistics()[1]);
    }
    function period(start, seconds) {
        const dt = 1 / 4000;
        let s = start.slice();
        const crossings = [];
        for (let n = 0; n < seconds / dt; n++) {
            const next = Model.step(s, 0, dt);
            const before = Model.wrap(s[1] - Math.PI);
            const after = Model.wrap(next[1] - Math.PI);
            if (before < 0 && after >= 0) {
                crossings.push((n + 1) * dt - dt * after / (after - before));
            }
            s = next;
        }
        return (crossings[crossings.length - 1] - crossings[0]) / (crossings.length - 1);
    }

    engine.stopRenderLoop();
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
            let s = [0.1, 0.05, -0.2, 0.3];
            const n = 1000;
            for (let k = 0; k < n; k++) {
                const ds = lin.A.map(function (row, i) {
                    return row.reduce(function (sum, v, j) { return sum + v * s[j]; }, 0) + lin.B[i][0] * 2;
                });
                const s2 = s.map(function (v, i) { return v + ds[i] * dt / n / 2; });
                const ds2 = lin.A.map(function (row, i) {
                    return row.reduce(function (sum, v, j) { return sum + v * s2[j]; }, 0) + lin.B[i][0] * 2;
                });
                s = s.map(function (v, i) { return v + ds2[i] * dt / n; });
            }
            const start = [0.1, 0.05, -0.2, 0.3];
            const discrete = d.Ad.map(function (row, i) {
                return row.reduce(function (sum, v, j) { return sum + v * start[j]; }, 0) + d.Bd[i][0] * 2;
            });
            const discreteError = Math.max.apply(null, discrete.map(function (v, i) { return Math.abs(v - s[i]); }));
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

        // The rig in Havok is the rig of the model.
        {
            resetFor('balance');
            const cart = rig.cartAggregate.body.getMassProperties();
            const pole = rig.poleAggregate.body.getMassProperties();
            const hinge = rig.pole.position.subtract(rotate(new BABYLON.Vector3(0, Model.half, 0), rig.pole.rotationQuaternion));
            // Havok keeps its numbers in single precision.
            check(near(cart.mass, 1, 1e-6) && near(pole.mass, 0.2, 1e-6) && near(pole.inertia.z * pole.mass, Model.inertia, 1e-8) &&
                near(hinge.x, 0, 1e-6) && near(hinge.y, Model.track.height, 1e-6) && near(Model.wrap(reading[1]), 5 * DEG, 1e-9) &&
                near(TIME_STEP, 1 / 960, 1e-12) && rig.constraints.length === 2 && scene.getPhysicsEngine().getBodies().length === 8,
            'The rig of Havok does not start as the model has it.', [cart, pole, hinge]);
            results.push({ test: 'Rig in Havok', bodies: scene.getPhysicsEngine().getBodies().length, stepsPerSecond: 1 / TIME_STEP });
        }

        // The free swing: the period of the equations, little damping, and the centre of mass
        // stays where it was. Without the weak gravity of the world Havok damps the swing.
        {
            const s = runStage('free');
            const m = s.marks.end;
            const measured = measuredPeriod(m.crossings);
            const loss = 1 - m.amplitudes[m.amplitudes.length - 1] / m.amplitudes[0];
            const strong = gravityScale;
            let plain;
            try {
                gravityScale = 1;
                const t = runStage('free');
                plain = { period: measuredPeriod(t.marks.end.crossings),
                    loss: 1 - t.marks.end.amplitudes[t.marks.end.amplitudes.length - 1] / t.marks.end.amplitudes[0] };
            } finally {
                gravityScale = strong;
            }
            check(Math.abs(measured / modelPeriod() - 1) < 0.003 && loss < 0.03 && m.massCenter < 1e-4 && m.travel[1] > 0.02 &&
                Math.abs(plain.period / modelPeriod() - 1) > 0.03 && plain.loss > 3 * loss,
            'The free swing is not what the equations say.', [measured, modelPeriod(), loss, m.massCenter, plain]);
            results.push({ test: 'Free swing', period: measured, modelPeriod: modelPeriod(), amplitudeLoss: loss,
                massCenterDrift: m.massCenter, withoutWeakGravity: plain });
        }

        // Balance from 5 degrees, as the linear model has it.
        {
            const s = runStage('balance');
            const m = s.marks.end;
            check(m.gap.rms < 0.01 * DEG && m.gap.worst < 0.05 * DEG && Math.abs(m.state[1]) < 0.05 * DEG &&
                Math.abs(m.state[0]) < 0.005 && s.saturatedSeconds === 0 && s.peakForce > 3,
            'The LQR did not bring the pole up as the linear model says.', m);
            results.push({ test: 'Balance', rmsDeg: m.gap.rms / DEG, worstDeg: m.gap.worst / DEG, peakForce: s.peakForce });
        }

        // Pushes: three are made up for, the fourth is too big.
        {
            const s = runStage('push');
            const m = s.marks;
            const peaks = ['push-1', 'push-2', 'push-3'].map(function (name) { return m[name].peakAngle / DEG; });
            check(m['push-3'].fallen === null && peaks[0] < peaks[1] && peaks[1] < peaks[2] && peaks[2] < 30 &&
                m['push-1'].saturatedSeconds === 0 && m['push-3'].saturatedSeconds > 0 && m.end.fallen !== null &&
                s.stopHits === 0 && m['push-3'].travel[1] < Model.track.travel,
            'The pushes were not made up for as they should be.', [peaks, m['push-3'], m.end.fallen]);
            results.push({ test: 'Pushes', peaksDeg: peaks, travel3: m['push-3'].travel, fellAt: m.end.fallen.time });
        }

        // A move: the cart first goes the wrong way, by as much as the linear model says.
        {
            const s = runStage('move');
            const m = s.marks;
            const predicted = Ctl.predict(controller, [0, 0, 0, 0], 15, P.schedule(P.move.program));
            const low = Math.min.apply(null, predicted.slice(0, Math.round(5.5 / TIME_STEP)).map(function (v) { return v[0]; }));
            check(near(m.right.travel[0], low, 0.002) && m.right.travel[0] < -0.02 && near(m.right.state[0], 0.6, 0.01) &&
                near(m.left.state[0], -0.6, 0.01) && Math.abs(m.end.state[0]) < 0.01 && m.end.gap.rms < 0.05 * DEG,
            'The move did not go as the linear model says.', [m.right, low, m.left.state, m.end]);
            results.push({ test: 'Move', wrongWay: m.right.travel[0], predicted: low, rmsDeg: m.end.gap.rms / DEG });
        }

        // The swing-up: the energy brings the pole near the top, and the LQR catches it.
        {
            const s = runStage('swing');
            const c = controller.caught;
            const end = s.marks.end;
            check(c && c.time < 6 && Math.abs(c.angle) < Ctl.SWING.catchAngle + 1e-9 && Math.abs(Model.wrap(end.state[1])) < 0.1 * DEG &&
                Math.abs(end.state[0]) < 0.01 && end.travel[0] > -0.8 && end.travel[1] < 0.8 && controller.mode === 'balance',
            'The pole was not swung up and caught.', [c, end]);
            results.push({ test: 'Swing-up', caughtAt: c.time, angleDeg: c.angle / DEG, travel: end.travel });
        }

        // Delay: the longer the delay, the more the pole swings after the same push; it falls at
        // 80 ms, beyond the longest delay that the linear model stands.
        {
            const s = runStage('delay');
            const m = s.marks;
            const peaks = ['delay-20', 'delay-40', 'delay-50'].map(function (name) { return m[name].peakAngle / DEG; });
            const critical = Ctl.criticalDelay(controller);
            check(peaks[0] < peaks[1] && peaks[1] < peaks[2] && m['delay-50'].lastSecondPeak < 1 * DEG && m['delay-50'].fallen === null &&
                m.end.fallen !== null && critical > P.delays[2] && critical < P.tooLate,
            'The delays did not do what they should.', [peaks, m['delay-50'], critical]);
            results.push({ test: 'Delay', peaksDeg: peaks, criticalDelay: critical, fellAt: m.end.fallen.time });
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
            const before = controller.K.slice();
            runProgram();
            check(controller.limit === 12 && controller.delaySteps === Math.round(0.03 / TIME_STEP) && controller.K[0] < before[0] &&
                document.getElementById('limit-value').textContent === '12 N' && document.getElementById('lag-value').textContent === '30 ms',
            'The settings were not taken.', [controller.limit, controller.delaySteps, controller.K, before]);
            setDemo(true);
            updateReadouts();
            check(['limit', 'weight', 'lag', 'run'].every(function (id) { return document.getElementById(id).disabled; }) &&
                !document.getElementById('push').disabled,
            'The settings are not locked while the Auto Demo runs.');
            settings = Object.assign({}, DEFAULTS);
            setDemo(false);
            results.push({ test: 'Settings', K: before });
        }

        // What is drawn: the force of the motor, a push, the linear model and the wanted place.
        {
            resetFor('move');
            runProgram();
            advance(1.3);
            updateReadouts();
            check(display.force.node.isEnabled() && display.ghostPole.isEnabled() && display.wanted.isEnabled() &&
                near(display.wanted.position.x, 0.6, 1e-9) && near(display.ghostCart.position.x, prediction.now[0], 1e-9),
            'The force, the linear model or the wanted place is not drawn.');
            document.getElementById('model').checked = false;
            document.getElementById('model').dispatchEvent(new Event('change'));
            updateReadouts();
            check(!display.ghostPole.isEnabled(), 'The linear model is drawn while it should not be.');
            document.getElementById('model').checked = true;
            document.getElementById('model').dispatchEvent(new Event('change'));
            resetFor('push');
            runProgram();
            advance(1.1);
            updateReadouts();
            check(display.push.node.isEnabled() && !display.ghostPole.isEnabled(), 'The push is not drawn.');
            advance(0.5);
            updateReadouts();
            check(!display.push.node.isEnabled(), 'The push stays drawn.');
            results.push({ test: 'Display' });
        }

        // Push the Pole: a push at any time, with no program.
        {
            resetFor('free');
            advance(0.1);
            const before = reading[3];
            document.getElementById('push').click();
            advance(2 * TIME_STEP);
            check(Math.abs(reading[3] - before) > 0.2 && lastPush && Math.abs(lastPush.impulse) === MANUAL_PUSH && task.state === 'IDLE',
                'Push the Pole did not push the pole.', [before, reading[3], lastPush]);
            results.push({ test: 'Push the Pole', rateChange: reading[3] - before });
        }

        // Pause and single steps.
        {
            resetFor('balance');
            runProgram();
            advance(1.2);
            setPaused(true);
            const ticks = physicsTicks;
            const seconds = task.seconds;
            stepOnce();
            stepOnce();
            check(paused && !scene.physicsEnabled && physicsTicks === ticks + 2 && near(task.seconds - seconds, 2 * TIME_STEP, 1e-12),
                'A step is not one tick of the physics and the controller.', [physicsTicks - ticks, task.seconds - seconds]);
            setPaused(false);
            results.push({ test: 'Pause and step', ticks: physicsTicks - ticks });
        }

        // The run does not depend on the frame rate of the display.
        {
            const list = [];
            for (const fps of [30, 60, 144]) {
                resetFor('swing');
                runProgram();
                while (physicsTicks < 3840 - 40) {
                    scene._advancePhysicsEngineStep(1000 / fps);
                }
                while (physicsTicks < 3840) {
                    scene._advancePhysicsEngineStep(TIME_STEP * 1000);
                }
                list.push([physicsTicks, task.index, controller.force].concat(reading));
            }
            const frameError = Math.max.apply(null, list.map(function (values) {
                return Math.max.apply(null, values.map(function (value, index) {
                    return Math.abs(value - list[0][index]);
                }));
            }));
            check(frameError < 1e-9 && task.busy && list[0][0] === 3840, 'The run depends on the render frame rate.', list);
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
            resetFor('swing');
            setPhysicsShapes(true);
            const bodies = scene.getPhysicsEngine().getBodies().length;
            check(physicsViewer._numBodies === bodies && bodies === 8, 'Not every body has a physics shape to draw.',
                [physicsViewer._numBodies, bodies]);
            setPhysicsShapes(false);
            check(physicsViewer._numBodies === 0, 'The physics shapes were not hidden.');
            const state = {};
            for (let i = 0; i < 12; i++) {
                scenario = SCENARIOS[i % SCENARIOS.length].key;
                resetSimulation();
                setPhysicsShapes(i % 2 === 0);
                runProgram();
                advance(1.2);
                updateReadouts();
                setPhysicsShapes(false);
                resetSimulation();
                setPhysicsShapes(false);
                // A fresh scene of a scenario always has the same objects.
                const now = JSON.stringify(counts());
                state[scenario] = state[scenario] || now;
                check(state[scenario] === now, 'Reset leaked objects.', [i, scenario, state[scenario], now]);
            }
            scenario = 'delay';
            resetSimulation();
            settings.limit = 10;
            settings.weight = 50;
            settings.delay = 0.04;
            modelVisible = false;
            setDemo(false);
            setPhysicsShapes(false);
            document.getElementById('reset').click();
            check(autoDemo && !paused && physicsTicks === 0 && shapesVisible && modelVisible && task.state === 'IDLE' &&
                settings.limit === 20 && settings.weight === 10 && settings.delay === 0 && runs.done === 0 && runs.failed === 0 &&
                document.getElementById('demo').checked && document.getElementById('shapes').checked &&
                document.getElementById('model').checked && document.getElementById('scenario').value === 'delay' &&
                document.getElementById('limit').value === '20' && document.getElementById('lag').value === '0',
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
