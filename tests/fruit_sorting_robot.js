// Run from the Fruit Sorting Robot sample's browser console; no test framework or build is required.
export function runFruitSortingRobotTests() {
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
        for (let i = 0; i < Math.round(seconds / TIME_STEP); i++) {
            scene._advancePhysicsEngineStep(TIME_STEP * 1000);
            const command = controller.position;
            watch.tracking = Math.max(watch.tracking, BABYLON.Vector3.Distance(
                robot.platform.position, new BABYLON.Vector3(command.x, command.y, command.z)));
            if (watch.ticks++ % 8 === 0) {
                watch.rods = Math.max(watch.rods, constraintError());
            }
            if (!commandReachable) {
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
        resetSimulation();
        setDemo(false);
        setPhysicsShapes(false);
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
        const inPlay = fruits.filter(function (fruit) { return !fruit.bin; }).length;
        return stats.fed === stats.correct + stats.wrong + stats.rejected + stats.missed +
            stats.dropped + inPlay;
    }
    function summary() {
        return { fed: stats.fed, correct: stats.correct, wrong: stats.wrong, rejected: stats.rejected,
            missed: stats.missed, failed: stats.failed, lost: stats.lost, picks: stats.picks };
    }
    engine.stopRenderLoop();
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
                const planner = new Sorting.Controller(LAYOUT, { x: home.x, y: home.y, z: home.z });
                planner.tracking = tracking;
                const moving = { travel: 0, speed: beltSpeed };
                // The fruit lies at `start` when the belt travel is zero.
                const fruit = planner.detect(1, 'orange', 0.084, 0.08, LAYOUT.cameraX - start);
                const phases = [planner.phase];
                const events = [];
                let fastest = 0;
                let offsetAtSeal = null;
                let heightAtSeal = null;
                let release = null;
                for (let i = 0; i < 12 / TIME_STEP && fruit.status !== 'sorted' &&
                    fruit.status !== 'failed' && fruit.status !== 'missed'; i++) {
                    const sealing = planner.phase === 'SEAL';
                    if (sealing && offsetAtSeal === null) {
                        offsetAtSeal = planner.position.x - planner.predict(fruit, moving.travel);
                        heightAtSeal = planner.position.y;
                    }
                    moving.travel += moving.speed * TIME_STEP;
                    // The cup grips when it is on the fruit.
                    const gripped = planner.holding || sealing && tracking;
                    const event = planner.update(TIME_STEP, moving, gripped, false);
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
                Math.abs(tracked.heightAtSeal - LAYOUT.graspHeight(0.084)) < 1e-9 &&
                Math.abs(tracked.release.x - LAYOUT.bins.orange.x) < 1e-9 &&
                Math.abs(tracked.release.z - LAYOUT.bins.orange.z) < 1e-9 &&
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

        const loadedHavokUrl = Array.from(document.scripts)
            .find(function (entry) { return entry.src.includes('HavokPhysics_umd.js'); }).src;
        check(RoboticsCdn.havokFile('HavokPhysics.wasm').includes(
            'havok@' + RoboticsCdn.havokVersion + '/lib/umd/') &&
            loadedHavokUrl.includes('havok@' + RoboticsCdn.havokVersion + '/') &&
            RoboticsCdn.shaderFile('glslang/glslang.js').includes(
                'Babylon.js@' + RoboticsCdn.babylonVersion + '/'),
            'CDN asset URLs were not derived from the loaded scripts.');
        results.push({ test: 'Derived CDN asset URLs', babylon: RoboticsCdn.babylonVersion,
            havok: RoboticsCdn.havokVersion });

        // Fruit do not roll: an angular impulse turns a fruit as if its mass
        // sat at a radius of 1 m, far more slowly than a solid sphere.
        {
            resetForTest();
            advance(0.5);
            const impulse = 0.01;
            let smallest = Infinity;
            let largest = 0;
            let ratio = Infinity;
            check(fruits.length >= 3, 'The belt does not start loaded.', fruits.length);
            for (const fruit of fruits) {
                const body = fruit.aggregate.body;
                const before = body.getAngularVelocity().clone();
                body.setAngularVelocity(BABYLON.Vector3.Zero());
                body.applyAngularImpulse(new BABYLON.Vector3(0, 0, impulse));
                const inertia = impulse / body.getAngularVelocity().z;
                body.setAngularVelocity(before);
                check(Math.abs(inertia / (fruit.mass * FRUIT_INERTIA_PER_MASS) - 1) < 0.01,
                    'A fruit does not have the intended inertia.', [fruit.kind, fruit.mass, inertia]);
                smallest = Math.min(smallest, inertia);
                largest = Math.max(largest, inertia);
                ratio = Math.min(ratio, inertia / (0.4 * fruit.mass * fruit.diameter * fruit.diameter / 4));
            }
            check(ratio > 1000, 'The inertia of a fruit is not far above that of a sphere.', ratio);
            results.push({ test: 'Fruit inertia', fruits: fruits.length, smallestKgM2: smallest, largestKgM2: largest,
                smallestTimesSolidSphere: ratio });
        }

        // Normal scenario: every good fruit ends in the bin of its kind.
        {
            resetForTest('normal');
            let slowest = Infinity;
            advance(60, function () {
                // Fruit on the belt travel with it.
                for (const fruit of fruits) {
                    if (!fruit.gripped && !fruit.bin && fruit.mesh.position.x < BELT_END - 0.1 &&
                        physicsTicks > 2 / TIME_STEP) {
                        slowest = Math.min(slowest, fruit.aggregate.body.getLinearVelocity().x);
                    }
                }
            });
            const cycles = controller.cycleSeconds;
            check(stats.correct >= 14 && stats.wrong === 0 && stats.missed === 0 &&
                stats.failed === 0 && stats.lost === 0 && stats.dropped === 0 &&
                stats.rejected >= 2 && balanced(),
                'Normal scenario did not sort every good fruit.', summary());
            check(Math.max(...stats.graspErrors) < 0.006 && mean(cycles) < 2.6 &&
                watch.tracking < 0.006 && watch.rods < 0.002 && watch.unreachable === 0 &&
                slowest > 0.145,
                'Robot or belt did not move as planned.',
                [Math.max(...stats.graspErrors), mean(cycles), watch, slowest]);
            results.push({ test: 'Normal scenario', result: summary(), meanCycleSeconds: mean(cycles),
                maximumCupOffsetMeters: Math.max(...stats.graspErrors),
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
            check(weak.lost >= 2 && stats.byKind.lime.correct >= 1 && stats.byKind.apple.correct === 0 &&
                stats.byKind.orange.correct === 0 && weak.wrong === 0 && balanced(),
                'Weak vacuum did not drop the heavier fruit only.', [weak, stats.byKind]);
            results.push({ test: 'Failure scenarios', fastBelt: fast, noTracking: blind, weakVacuum: weak });
        }

        // Tracking follows the belt travel, so a change of belt speed does not disturb it.
        {
            resetForTest('normal');
            advance(12);
            input('belt', 0.25);
            advance(20);
            input('belt', BELT_SPEED_MIN);
            advance(20);
            check(stats.failed === 0 && stats.wrong === 0 && stats.lost === 0 &&
                stats.correct >= 10 && watch.unreachable === 0 &&
                Math.max(...stats.graspErrors) < 0.008 && balanced(),
                'Belt speed changes disturbed the tracking.',
                [summary(), Math.max(...stats.graspErrors), watch]);
            results.push({ test: 'Belt speed changes', result: summary(),
                maximumCupOffsetMeters: Math.max(...stats.graspErrors) });
        }

        // One loop of the Auto Demo.
        {
            resetSimulation();
            setPhysicsShapes(false);
            const loopSeconds = DEMO_STAGES.reduce(function (sum, stage) {
                return sum + stage.seconds;
            }, 0);
            const visited = [];
            const before = [];
            advance(loopSeconds, function () {
                if (visited[visited.length - 1] !== demoStage) {
                    visited.push(demoStage);
                    before.push(summary());
                    updateReadouts();
                    check(document.getElementById('scenario').value === DEMO_STAGES[demoStage].scenario &&
                        document.getElementById('tracking').checked === controller.tracking &&
                        Number(document.getElementById('vacuum').value) === vacuum,
                        'Panel does not show the scenario of the demo stage.');
                }
            });
            before.push(summary());
            const gained = function (stage, key) {
                return before[stage + 1][key] - before[stage][key];
            };
            check(visited.join() === DEMO_STAGES.map(function (stage, index) { return index; }).join() &&
                gained(0, 'correct') >= 5 && gained(0, 'failed') === 0 && gained(0, 'lost') === 0 &&
                gained(2, 'failed') >= 2 && gained(3, 'lost') >= 1 && stats.wrong === 0 && balanced(),
                'Auto Demo stages did not show their behaviour.', before);
            advance(1);
            check(demoStage === 0, 'Auto Demo did not start its next loop.');
            results.push({ test: 'Auto Demo loop', seconds: loopSeconds, result: summary() });
        }

        // The result does not depend on the render frame rate.
        {
            const runs = [];
            for (const fps of [30, 60, 144]) {
                resetSimulation();
                setPhysicsShapes(false);
                for (let frame = 0; frame < fps * 20; frame++) {
                    scene._advancePhysicsEngineStep(1000 / fps);
                }
                runs.push([stats.fed, stats.correct, stats.picks, robot.platform.position.x,
                    robot.platform.position.y, robot.platform.position.z].concat(stats.graspErrors));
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
            resetSimulation();
            advance(1);
            document.getElementById('pause').click();
            const before = physicsTicks;
            scene.render();
            check(paused && physicsTicks === before, 'Paused physics advanced.');
            document.getElementById('step').click();
            check(paused && physicsTicks === before + 1, 'Step did not advance one tick.');
            document.getElementById('pause').click();
            check(!paused && scene.physicsEnabled, 'Resume did not restore physics.');
            results.push({ test: 'Pause, step and resume', passed: true });
        }

        // Ten simulated minutes of Auto Demo.
        {
            resetSimulation();
            setPhysicsShapes(false);
            watch.tracking = 0;
            watch.rods = 0;
            watch.unreachable = 0;
            let mostBodies = 0;
            let ticks = 0;
            advance(600, function () {
                if (ticks++ % 240 === 0) {
                    mostBodies = Math.max(mostBodies, scene.getPhysicsEngine().getBodies().length);
                    check(Number.isFinite(robot.platform.position.length()) &&
                        fruits.every(function (fruit) {
                            return Number.isFinite(fruit.mesh.position.length());
                        }), 'Non-finite body state.');
                }
            });
            check(stats.wrong === 0 && balanced() && stats.correct > 100 && mostBodies <= 64 &&
                watch.tracking < 0.008 && watch.rods < 0.003 && watch.unreachable === 0,
                'Cell did not run for ten minutes as intended.', [summary(), mostBodies, watch]);
            results.push({ test: 'Ten simulated minutes', result: summary(), mostBodies: mostBodies,
                platformTrackingErrorMeters: watch.tracking, rodJointErrorMeters: watch.rods });
        }

        for (let i = 0; i < 20; i++) {
            setPhysicsShapes(true);
            advance(2);
            resetForTest();
        }
        const loaded = fruits.length;
        check(scene.getPhysicsEngine().getBodies().length === 30 + loaded &&
            scene.meshes.length === 66 + loaded && loaded === 4,
            'Reset leaked bodies or meshes.',
            [scene.getPhysicsEngine().getBodies().length, scene.meshes.length, loaded]);
        resetSimulation();
        check(autoDemo && !paused && demoStage === 0 && scenario === DEFAULTS.scenario &&
            document.getElementById('demo').checked && document.getElementById('shapes').checked &&
            document.getElementById('scenario').value === DEFAULTS.scenario &&
            scene.getPhysicsEngine().gravity.y === -GRAVITY &&
            beltSpeedTarget === 0.15 && pitch === DEFAULTS.pitch && vacuum === 20 &&
            controller.tracking && controller.peakSpeed === DEFAULTS.robotSpeed &&
            physicsTicks === 0 && stats.correct === 0 && !held,
            'Reset did not restore the initial state.');
        results.push({ test: 'Twenty resets', passed: true });
        // The physics viewer draws every body at the size of its collision
        // shape. It draws a Havok box or cylinder shape without its rounded
        // edges: a box 15 mm smaller on every side. The sample therefore
        // uses convex hulls.
        {
            let smallestRatio = 1;
            let bodies = 0;
            for (const body of scene.getPhysicsEngine().getBodies()) {
                const points = body.getGeometry().positions;
                const box = body.shape.getBoundingBox();
                ['x', 'y', 'z'].forEach(function (axis, offset) {
                    const size = box.maximum[axis] - box.minimum[axis];
                    // A flat ground has no thickness.
                    if (size < 0.001) {
                        return;
                    }
                    let low = Infinity;
                    let high = -Infinity;
                    for (let index = offset; index < points.length; index += 3) {
                        low = Math.min(low, points[index]);
                        high = Math.max(high, points[index]);
                    }
                    smallestRatio = Math.min(smallestRatio, (high - low) / size);
                });
                bodies++;
            }
            check(bodies > 0 && smallestRatio > 0.95,
                'The physics viewer draws a collision shape smaller than it is.', [bodies, smallestRatio]);
            results.push({ test: 'Size of the drawn physics shapes', bodies: bodies, smallestRatio: smallestRatio });
        }
        console.table(results);
        return results;
    } finally {
        resetSimulation();
        engine.runRenderLoop(function () { scene.render(); });
    }
}
