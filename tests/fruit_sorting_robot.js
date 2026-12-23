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
    // A body that the test places and takes away again.
    function testBody(name, position, type, shape) {
        const mesh = new BABYLON.Mesh(name, scene);
        mesh.position.copyFrom(position);
        mesh.rotationQuaternion = BABYLON.Quaternion.Identity();
        const body = new BABYLON.PhysicsBody(mesh, type, false, scene);
        body.shape = shape;
        // A belt that starts does not wake a body that has come to rest on it.
        scene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(
            body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
        return { mesh: mesh, body: body };
    }
    function setSphereMass(body, mass, diameter) {
        const inertia = FruitGrip.inertia(1, diameter);
        body.setMassProperties({ mass: mass, centerOfMass: BABYLON.Vector3.Zero(),
            inertia: new BABYLON.Vector3(inertia, inertia, inertia),
            inertiaOrientation: BABYLON.Quaternion.Identity() });
        body.setAngularDamping(0);
    }
    function stepAlone() {
        const physics = scene.getPhysicsEngine();
        physics.getPhysicsPlugin().executeStep(TIME_STEP, physics.getBodies());
    }
    // Lays a fruit on the stopped belt and brings the belt to 0.4 m/s at the
    // acceleration of the sample. `round` uses the sphere instead of the flat faces.
    function ride(round) {
        resetForTest();
        while (fruits.length) {
            removeFruit(fruits[0]);
        }
        const diameter = 0.09;
        const shapes = createFruitShapes(diameter / 2, scene);
        const shape = shapes[round ? 2 : 0];
        if (round) {
            shape.filterMembershipMask = GROUP.fruit;
            shape.filterCollideMask = GROUP.cell;
        }
        const item = testBody('rider', new BABYLON.Vector3(-0.7, BELT.top + diameter / 2, 0),
            BABYLON.PhysicsMotionType.DYNAMIC, shape);
        setSphereMass(item.body, 0.2, diameter);
        let speed = 0;
        let travel = 0;
        for (let i = 0; i < 2 / TIME_STEP; i++) {
            // Half a second to settle, then the belt starts.
            speed = i * TIME_STEP < 0.5 ? 0 : Math.min(0.4, speed + BELT_ACCELERATION * TIME_STEP);
            travel += speed * TIME_STEP;
            belt.aggregate.body.setLinearVelocity(new BABYLON.Vector3(speed, 0, 0));
            stepAlone();
        }
        const result = { speed: item.body.getLinearVelocity().x,
            slip: Math.abs(item.mesh.position.x + 0.7 - travel) };
        item.body.dispose();
        item.mesh.dispose();
        shapes.forEach(function (entry) { entry.dispose(); });
        return result;
    }
    // Lets a cup draw up a fruit and accelerates it to `share` of the limit by
    // statics. Returns the time at which the fruit comes off, or null.
    function hold(diameter, mass, kPa, direction, share) {
        const pull = FruitGrip.capacity(kPa);
        const up = kPa ? pull / mass - GRAVITY : 0;
        const limit = direction === 'y' ? up : up * FruitGrip.LIP.radius / FruitGrip.seatHeight(diameter);
        const lipShapes = createLipShapes(0, scene);
        const fruitShapes = createFruitShapes(diameter / 2, scene);
        const cup = testBody('test-cup', new BABYLON.Vector3(0, 6, 0),
            BABYLON.PhysicsMotionType.ANIMATED, lipShapes[0]);
        const item = testBody('test-fruit', new BABYLON.Vector3(0,
            6 + FruitGrip.LIP.tube - FruitGrip.seatHeight(diameter) - 0.0005, 0),
            BABYLON.PhysicsMotionType.DYNAMIC, fruitShapes[0]);
        setSphereMass(item.body, mass, diameter);
        const fruit = { mesh: item.mesh, diameter: diameter };
        const test = new FruitGrip.Suction();
        // No belt carries the fruit here while the vacuum builds up.
        test.level = 1;
        let speed = 0;
        let lostAt = null;
        for (let i = 0; i < 2.5 / TIME_STEP && lostAt === null; i++) {
            const time = i * TIME_STEP - 0.7;
            speed += Math.max(0, Math.min(1, time / 0.3)) * limit * share * TIME_STEP;
            cup.body.setLinearVelocity(new BABYLON.Vector3(
                direction === 'x' ? speed : 0, direction === 'y' ? speed : 0, 0));
            const event = test.update(TIME_STEP, cup.mesh.position, kPa, true, [fruit],
                function (entry) { return entry.mesh.position; });
            if (event === 'broken' || time > 0 && !test.seated) {
                lostAt = time;
            } else if (test.force > 0) {
                item.body.applyForce(new BABYLON.Vector3(0, test.force, 0), item.mesh.position);
            }
            cup.body.disablePreStep = item.body.disablePreStep = i > 0;
            stepAlone();
        }
        for (const entry of [cup, item]) {
            entry.body.dispose();
            entry.mesh.dispose();
        }
        lipShapes.concat(fruitShapes).forEach(function (shape) { shape.dispose(); });
        return lostAt;
    }
    engine.stopRenderLoop();
    try {
        // Feed, classification, shape of the fruit and suction model.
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
            // The load of a sideways acceleration acts on a longer lever than the pull.
            const lever = Math.sqrt(0.0475 * 0.0475 - 0.015 * 0.015) / 0.015;
            check(Math.abs(FruitGrip.capacity(20) - 12.723) < 0.01 &&
                Math.abs(FruitGrip.needed(0.2, 0.09, rest, 9.81) - 1.962) < 1e-9 &&
                Math.abs(FruitGrip.needed(0.2, 0.09, { x: 0, y: 10, z: 0 }, 9.81) - 3.962) < 1e-9 &&
                Math.abs(FruitGrip.needed(0.2, 0.09, { x: 4, y: 0, z: 0 }, 9.81) - 1.962 - 0.8 * lever) < 1e-9 &&
                FruitGrip.needed(0.2, 0.09, { x: 0, y: -20, z: 0 }, 9.81) === 0,
                'Suction model returned unexpected forces.');
            // Every face of the fruit touches the sphere, and one lies flat below.
            const shape = FruitGrip.shape;
            const corners = shape.points.map(function (point) { return Math.hypot(...point); });
            const lowest = Math.min(...shape.points.map(function (point) { return point[1]; }));
            const flat = shape.points.filter(function (point) { return point[1] < lowest + 1e-9; }).length;
            check(shape.points.length === 80 && shape.faces.length === 42 && Math.abs(lowest + 1) < 1e-9 &&
                flat === 6 && Math.min(...corners) > 1.04 && Math.max(...corners) < 1.08,
                'The shape of a fruit is not the intended one.', [shape.points.length, shape.faces.length, lowest, flat]);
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

        // Fruit have the moment of inertia of a solid sphere.
        {
            resetForTest();
            advance(0.5);
            const impulse = 1e-5;
            let error = 0;
            check(fruits.length >= 3, 'The belt does not start loaded.', fruits.length);
            for (const fruit of fruits) {
                const before = fruit.body.getAngularVelocity().clone();
                fruit.body.setAngularVelocity(BABYLON.Vector3.Zero());
                fruit.body.applyAngularImpulse(new BABYLON.Vector3(0, 0, impulse));
                const inertia = impulse / fruit.body.getAngularVelocity().z;
                fruit.body.setAngularVelocity(before);
                error = Math.max(error, Math.abs(
                    inertia / (0.4 * fruit.mass * fruit.diameter * fruit.diameter / 4) - 1));
            }
            check(error < 0.01, 'A fruit does not have the inertia of a solid sphere.', error);
            results.push({ test: 'Fruit inertia', fruits: fruits.length, largestError: error });
        }

        // On a belt that starts, a fruit travels with the belt because it lies
        // on a flat face. A perfect sphere rolls: by mechanics it takes 2/7 of
        // the speed. In Havok it takes less, because Havok drops the small
        // changes of speed of a slow body, and here it only spins on the spot.
        {
            const flat = ride(false);
            const round = ride(true);
            check(Math.abs(flat.speed - 0.4) < 0.004 && flat.slip < 0.002 &&
                round.speed / 0.4 < 2 / 7 + 0.02,
                'Fruit do not follow the belt as intended.', [flat, round]);
            results.push({ test: 'Rolling on the belt', slipMeters: flat.slip,
                speedOfPerfectSphere: round.speed, beltSpeed: 0.4 });
        }

        // The grip fails where statics say it must: only the vacuum force and
        // the contact with the lip hold a fruit.
        {
            const cases = [];
            for (const direction of ['x', 'y']) {
                for (const [diameter, mass] of [[0.09, 0.2], [0.066, 0.11]]) {
                    const under = hold(diameter, mass, 5, direction, 0.9);
                    const over = hold(diameter, mass, 5, direction, 1.1);
                    cases.push([direction, diameter, under, over]);
                    check(under === null && over !== null,
                        'The cup does not hold a fruit up to the limit by statics.', cases[cases.length - 1]);
                }
            }
            // Without a vacuum the cup lifts nothing.
            check(hold(0.09, 0.2, 0, 'y', 0) !== null, 'A cup without vacuum held a fruit.');
            results.push({ test: 'Grip against statics', cases: cases.length, holdsAt: 0.9, failsAt: 1.1 });
        }

        // Normal scenario: every good fruit ends in the bin of its kind.
        {
            resetForTest('normal');
            let slowest = Infinity;
            advance(60, function () {
                // Fruit on the belt travel with it until the cup draws on them.
                for (const fruit of fruits) {
                    if (!fruit.gripped && !fruit.bin && fruit !== suction.fruit && fruit.mesh.position.x < BELT_END - 0.1 &&
                        physicsTicks > 2 / TIME_STEP) {
                        slowest = Math.min(slowest, fruit.body.getLinearVelocity().x);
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

        resetForTest();
        const shapeTable = scene.getPhysicsEngine().getPhysicsPlugin()._shapes;
        const shapeCount = shapeTable.size;
        for (let i = 0; i < 20; i++) {
            setPhysicsShapes(true);
            advance(2);
            resetForTest();
        }
        const loaded = fruits.length;
        check(scene.getPhysicsEngine().getBodies().length === 30 + loaded &&
            scene.meshes.length === 67 + loaded && loaded === 4 && shapeCount > 0 &&
            scene.getPhysicsEngine().getPhysicsPlugin()._shapes.size === shapeCount,
            'Reset leaked bodies, meshes or shapes.',
            [scene.getPhysicsEngine().getBodies().length, scene.meshes.length, loaded, shapeCount,
                scene.getPhysicsEngine().getPhysicsPlugin()._shapes.size]);
        resetSimulation();
        check(autoDemo && !paused && demoStage === 0 && scenario === DEFAULTS.scenario &&
            document.getElementById('demo').checked && document.getElementById('shapes').checked &&
            document.getElementById('scenario').value === DEFAULTS.scenario &&
            scene.getPhysicsEngine().gravity.y === -GRAVITY &&
            beltSpeedTarget === 0.15 && pitch === DEFAULTS.pitch && vacuum === 20 &&
            controller.tracking && controller.peakSpeed === DEFAULTS.robotSpeed &&
            physicsTicks === 0 && stats.correct === 0 && !suction.fruit,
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
