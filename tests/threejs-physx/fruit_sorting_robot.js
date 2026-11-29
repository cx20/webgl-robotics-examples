// Run from the three.js + PhysX Fruit Sorting Robot sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page.
export function runFruitSortingRobotTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    // Advances the cell and watches the robot: tracking error of the platform,
    // rod joint error, and commands outside the workspace.
    const watch = { tracking: 0, rods: 0, unreachable: 0, ticks: 0 };
    function advance(seconds, inspect) {
        for (let i = 0; i < Math.round(seconds / s.TIME_STEP); i++) {
            s.world.step();
            const command = s.controller.position;
            watch.tracking = Math.max(watch.tracking, LeftHanded.Vector3.Distance(
                s.robot.platform.position, new LeftHanded.Vector3(command.x, command.y, command.z)));
            if (watch.ticks++ % 8 === 0) {
                watch.rods = Math.max(watch.rods, s.constraintError());
            }
            if (!s.commandReachable) {
                watch.unreachable++;
            }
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
    function resetForTest(scenarioKey) {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
        input('scenario', scenarioKey || 'normal');
        watch.tracking = 0;
        watch.rods = 0;
        watch.unreachable = 0;
    }
    function mean(values) {
        return values.reduce(function (sum, value) { return sum + value; }, 0) / values.length;
    }
    // Every fruit that was fed is in a bin, has left the belt, or is still in play.
    function balanced() {
        const inPlay = s.fruits.filter(function (fruit) { return !fruit.bin; }).length;
        return s.stats.fed === s.stats.correct + s.stats.wrong + s.stats.rejected + s.stats.missed +
            s.stats.dropped + inPlay;
    }
    function summary() {
        return { fed: s.stats.fed, correct: s.stats.correct, wrong: s.stats.wrong, rejected: s.stats.rejected,
            missed: s.stats.missed, failed: s.stats.failed, lost: s.stats.lost, picks: s.stats.picks };
    }
    s.stopLoop();
    try {
        // Feed, classification and suction model.
        {
            const first = Sorting.createFeed(7);
            const second = Sorting.createFeed(7);
            const counts = { apple: 0, orange: 0, lime: 0 };
            let undersized = 0;
            let widest = 0;
            for (let i = 0; i < 400; i++) {
                const fruit = first();
                const twin = second();
                check(fruit.kind === twin.kind && fruit.diameter === twin.diameter &&
                    fruit.lateral === twin.lateral, 'Fruit feed is not repeatable.');
                counts[fruit.kind]++;
                widest = Math.max(widest, Math.abs(fruit.lateral));
                if (!Sorting.classify(fruit.kind, fruit.diameter).accept) {
                    undersized++;
                }
            }
            check(Math.min(counts.apple, counts.orange, counts.lime) > 100 &&
                undersized > 70 && undersized < 130 && widest <= 0.15,
                'Fruit feed does not mix kinds and sizes as intended.', [counts, undersized, widest]);
            check(Sorting.classify('apple', 0.09).accept && !Sorting.classify('apple', 0.065).accept &&
                Sorting.classify('lime', 0.066).accept,
                'Classification by size is wrong.');
            const rest = { x: 0, y: 0, z: 0 };
            check(Math.abs(Sorting.suctionCapacity(20) - 12.723) < 0.01 &&
                Math.abs(Sorting.holdingForce(0.2, rest, 9.81) - 1.962) < 1e-9 &&
                Math.abs(Sorting.holdingForce(0.2, { x: 0, y: 10, z: 0 }, 9.81) - 3.962) < 1e-9 &&
                Math.abs(Sorting.holdingForce(0.2, { x: 4, y: 0, z: 0 }, 9.81) - 2.962) < 1e-9 &&
                Sorting.holdingForce(0.2, { x: 0, y: -20, z: 0 }, 9.81) === 0,
                'Suction model returned unexpected forces.');
            results.push({ test: 'Feed, classification and suction model', kinds: counts,
                undersized: undersized });
        }

        // Pick-and-place cycle of the controller on a belt without physics.
        {
            const cycle = function (tracking, beltSpeed, start) {
                const home = DeltaKinematics.homePosition;
                const planner = new Sorting.Controller(s.LAYOUT, { x: home.x, y: home.y, z: home.z });
                planner.tracking = tracking;
                const moving = { travel: 0, speed: beltSpeed };
                // The fruit lies at `start` when the belt travel is zero.
                const fruit = planner.detect(1, 'orange', 0.084, 0.08, s.LAYOUT.cameraX - start);
                const phases = [planner.phase];
                const events = [];
                let fastest = 0;
                let offsetAtSeal = null;
                let heightAtSeal = null;
                let release = null;
                for (let i = 0; i < 12 / s.TIME_STEP && fruit.status !== 'sorted' &&
                    fruit.status !== 'failed' && fruit.status !== 'missed'; i++) {
                    const sealing = planner.phase === 'SEAL';
                    if (sealing && offsetAtSeal === null) {
                        offsetAtSeal = planner.position.x - planner.predict(fruit, moving.travel);
                        heightAtSeal = planner.position.y;
                    }
                    moving.travel += moving.speed * s.TIME_STEP;
                    // The cup grips when it is on the fruit.
                    const gripped = planner.holding || sealing && tracking;
                    const event = planner.update(s.TIME_STEP, moving, gripped, false);
                    if (event) {
                        events.push(event);
                    }
                    if (event === 'released') {
                        release = planner.position;
                    }
                    fastest = Math.max(fastest, Math.hypot(
                        planner.velocity.x, planner.velocity.y, planner.velocity.z));
                    if (planner.phase !== phases[phases.length - 1]) {
                        phases.push(planner.phase);
                    }
                }
                return { fruit: fruit, phases: phases, events: events, fastest: fastest,
                    offsetAtSeal: offsetAtSeal, heightAtSeal: heightAtSeal, release: release,
                    seconds: planner.cycleSeconds[0] };
            };
            const tracked = cycle(true, 0.15, -0.6);
            check(tracked.phases.join() === 'WAIT,APPROACH,DESCEND,SEAL,LIFT,CARRY,RELEASE,WAIT' &&
                tracked.events.join() === 'released' && tracked.fruit.status === 'sorted' &&
                Math.abs(tracked.offsetAtSeal) < 1e-9 &&
                Math.abs(tracked.heightAtSeal - s.LAYOUT.graspHeight(0.084)) < 1e-9 &&
                Math.abs(tracked.release.x - s.LAYOUT.bins.orange.x) < 1e-9 &&
                Math.abs(tracked.release.z - s.LAYOUT.bins.orange.z) < 1e-9 &&
                tracked.fastest < 1.2 * 1.05 + 0.15 && tracked.seconds < 2.6,
                'Tracked pick-and-place cycle is wrong.', tracked);
            // Without tracking the cup is where the fruit was when the move began.
            const blind = cycle(false, 0.15, -0.6);
            check(blind.events.join() === 'failed' && blind.fruit.status === 'failed' &&
                blind.offsetAtSeal < -0.05,
                'Cycle without tracking did not miss the fruit.', blind);
            // A fruit that is already leaving the window is not started on.
            const late = cycle(true, 0.15, 0.28);
            check(late.fruit.status === 'missed' && late.phases.join() === 'WAIT',
                'Fruit beyond the pick window was not skipped.', late);
            results.push({ test: 'Controller cycle', cycleSeconds: tracked.seconds,
                peakSpeed: tracked.fastest, offsetWithoutTrackingMeters: blind.offsetAtSeal });
        }

        const map = JSON.parse(document.querySelector('script[type="importmap"]').textContent).imports;
        check(map.three.includes('three@0.187.0/') && map.physx.includes('physx-js-webidl@2.9.1/'),
            'The import map does not pin the versions.', map);
        results.push({ test: 'Pinned CDN versions', three: '0.187.0', physx: 'physx-js-webidl 2.9.1' });

        // Fruit do not roll: an angular impulse turns a fruit as if its mass
        // sat at a radius of 1 m, far more slowly than a solid sphere.
        {
            resetForTest();
            advance(0.5);
            let smallest = Infinity;
            let largest = 0;
            let ratio = Infinity;
            check(s.fruits.length >= 3, 'The belt does not start loaded.', s.fruits.length);
            for (const fruit of s.fruits) {
                // PhysX applies an angular impulse only in the next step, so the
                // inertia is read from the principal moments that it holds.
                const tensor = fruit.body.actor.getMassSpaceInertiaTensor();
                check(Math.abs(tensor.x - tensor.z) < 1e-6 && Math.abs(tensor.y - tensor.z) < 1e-6,
                    'A fruit does not turn alike about every axis.', [tensor.x, tensor.y, tensor.z]);
                const inertia = tensor.z;
                check(Math.abs(inertia / (fruit.mass * s.FRUIT_INERTIA_PER_MASS) - 1) < 0.01,
                    'A fruit does not have the intended inertia.', [fruit.kind, fruit.mass, inertia]);
                smallest = Math.min(smallest, inertia);
                largest = Math.max(largest, inertia);
                ratio = Math.min(ratio, inertia / (0.4 * fruit.mass * fruit.diameter * fruit.diameter / 4));
            }
            check(ratio > 1000, 'The inertia of a fruit is not far above that of a sphere.', ratio);
            results.push({ test: 'Fruit inertia', fruits: s.fruits.length, smallestKgM2: smallest, largestKgM2: largest,
                smallestTimesSolidSphere: ratio });
        }

        // Normal scenario: every good fruit ends in the bin of its kind.
        {
            resetForTest('normal');
            let slowest = Infinity;
            advance(60, function () {
                // Fruit on the belt travel with it.
                for (const fruit of s.fruits) {
                    if (!fruit.gripped && !fruit.bin && fruit.mesh.position.x < s.BELT_END - 0.1 &&
                        s.physicsTicks > 2 / s.TIME_STEP) {
                        slowest = Math.min(slowest, s.bodyVelocity(fruit.body).x);
                    }
                }
            });
            const cycles = s.controller.cycleSeconds;
            check(s.stats.correct >= 14 && s.stats.wrong === 0 && s.stats.missed === 0 &&
                s.stats.failed === 0 && s.stats.lost === 0 && s.stats.dropped === 0 &&
                s.stats.rejected >= 2 && balanced(),
                'Normal scenario did not sort every good fruit.', summary());
            check(Math.max(...s.stats.graspErrors) < 0.006 && mean(cycles) < 2.6 &&
                watch.tracking < 0.006 && watch.rods < 0.002 && watch.unreachable === 0 &&
                slowest > 0.145,
                'Robot or belt did not move as planned.',
                [Math.max(...s.stats.graspErrors), mean(cycles), watch, slowest]);
            results.push({ test: 'Normal scenario', result: summary(), meanCycleSeconds: mean(cycles),
                maximumCupOffsetMeters: Math.max(...s.stats.graspErrors),
                platformTrackingErrorMeters: watch.tracking, rodJointErrorMeters: watch.rods });
        }

        // The other scenarios each fail in their own way.
        {
            resetForTest('fast-belt');
            advance(40);
            const fast = summary();
            check(fast.missed >= 3 && fast.correct >= 8 && fast.wrong === 0 && fast.lost === 0 &&
                watch.unreachable === 0 && balanced(),
                'Fast belt did not let fruit pass unsorted.', [fast, watch]);
            resetForTest('no-tracking');
            advance(40);
            const blind = summary();
            check(blind.failed >= 5 && blind.picks <= 1 && blind.wrong === 0 && balanced(),
                'Missing conveyor tracking did not make the grips fail.', blind);
            resetForTest('weak-vacuum');
            advance(60);
            const weak = summary();
            check(weak.lost >= 2 && s.stats.byKind.lime.correct >= 1 && s.stats.byKind.apple.correct === 0 &&
                s.stats.byKind.orange.correct === 0 && weak.wrong === 0 && balanced(),
                'Weak vacuum did not drop the heavier fruit only.', [weak, s.stats.byKind]);
            results.push({ test: 'Failure scenarios', fastBelt: fast, noTracking: blind, weakVacuum: weak });
        }

        // Tracking follows the belt travel, so a change of belt speed does not disturb it.
        {
            resetForTest('normal');
            advance(12);
            input('belt', 0.25);
            advance(20);
            input('belt', s.BELT_SPEED_MIN);
            advance(20);
            check(s.stats.failed === 0 && s.stats.wrong === 0 && s.stats.lost === 0 &&
                s.stats.correct >= 10 && watch.unreachable === 0 &&
                Math.max(...s.stats.graspErrors) < 0.008 && balanced(),
                'Belt speed changes disturbed the tracking.',
                [summary(), Math.max(...s.stats.graspErrors), watch]);
            results.push({ test: 'Belt speed changes', result: summary(),
                maximumCupOffsetMeters: Math.max(...s.stats.graspErrors) });
        }

        // One loop of the Auto Demo.
        {
            s.resetSimulation();
            s.setPhysicsShapes(false);
            const loopSeconds = s.DEMO_STAGES.reduce(function (sum, stage) {
                return sum + stage.seconds;
            }, 0);
            const visited = [];
            const before = [];
            advance(loopSeconds, function () {
                if (visited[visited.length - 1] !== s.demoStage) {
                    visited.push(s.demoStage);
                    before.push(summary());
                    s.updateReadouts();
                    check(document.getElementById('scenario').value === s.DEMO_STAGES[s.demoStage].scenario &&
                        document.getElementById('tracking').checked === s.controller.tracking &&
                        Number(document.getElementById('vacuum').value) === s.vacuum,
                        'Panel does not show the scenario of the demo stage.');
                }
            });
            before.push(summary());
            const gained = function (stage, key) {
                return before[stage + 1][key] - before[stage][key];
            };
            check(visited.join() === s.DEMO_STAGES.map(function (stage, index) { return index; }).join() &&
                gained(0, 'correct') >= 5 && gained(0, 'failed') === 0 && gained(0, 'lost') === 0 &&
                gained(2, 'failed') >= 2 && gained(3, 'lost') >= 1 && s.stats.wrong === 0 && balanced(),
                'Auto Demo stages did not show their behaviour.', before);
            advance(1);
            check(s.demoStage === 0, 'Auto Demo did not start its next loop.');
            results.push({ test: 'Auto Demo loop', seconds: loopSeconds, result: summary() });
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
                runs.push([s.stats.fed, s.stats.correct, s.stats.picks, s.robot.platform.position.x,
                    s.robot.platform.position.y, s.robot.platform.position.z].concat(s.stats.graspErrors));
            }
            const frameError = Math.max(...runs.map(function (run) {
                return run.length === runs[0].length ? Math.max(...run.map(function (value, index) {
                    return Math.abs(value - runs[0][index]);
                })) : Infinity;
            }));
            check(frameError < 1e-6, 'Physics depends on the render frame rate.', runs);
            results.push({ test: '30 / 60 / 144 FPS', maxDifference: frameError });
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
            watch.tracking = 0;
            watch.rods = 0;
            watch.unreachable = 0;
            let mostBodies = 0;
            let ticks = 0;
            advance(600, function () {
                if (ticks++ % 240 === 0) {
                    mostBodies = Math.max(mostBodies, s.world.bodies.length);
                    check(Number.isFinite(s.robot.platform.position.length()) &&
                        s.fruits.every(function (fruit) {
                            return Number.isFinite(fruit.mesh.position.length());
                        }), 'Non-finite body state.');
                }
            });
            check(s.stats.wrong === 0 && balanced() && s.stats.correct > 100 && mostBodies <= 64 &&
                watch.tracking < 0.008 && watch.rods < 0.003 && watch.unreachable === 0,
                'Cell did not run for ten minutes as intended.', [summary(), mostBodies, watch]);
            results.push({ test: 'Ten simulated minutes', result: summary(), mostBodies: mostBodies,
                platformTrackingErrorMeters: watch.tracking, rodJointErrorMeters: watch.rods });
        }

        resetForTest();
        const first = JSON.stringify(s.counts());
        for (let i = 0; i < 20; i++) {
            s.setPhysicsShapes(true);
            advance(2);
            resetForTest();
        }
        const loaded = s.fruits.length;
        check(s.world.bodies.length === 30 + loaded && JSON.stringify(s.counts()) === first && loaded === 4,
            'Reset leaked bodies or meshes.', [first, s.counts(), loaded]);
        s.resetSimulation();
        check(s.autoDemo && !s.paused && s.demoStage === 0 && s.scenario === s.DEFAULTS.scenario &&
            document.getElementById('demo').checked && document.getElementById('shapes').checked &&
            document.getElementById('scenario').value === s.DEFAULTS.scenario &&
            Math.abs(s.world.gravity() + s.GRAVITY) < 1e-5 &&

            s.beltSpeedTarget === 0.15 && s.pitch === s.DEFAULTS.pitch && s.vacuum === 20 &&
            s.controller.tracking && s.controller.peakSpeed === s.DEFAULTS.robotSpeed &&
            s.physicsTicks === 0 && s.stats.correct === 0 && !s.held,
            'Reset did not restore the initial state.');
        results.push({ test: 'Twenty resets', passed: true });
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
