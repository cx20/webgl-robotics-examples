// Run from the Rhodonite + Rapier Fruit Sorting Robot page's browser console.
export function runFruitSortingRobotTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined
                ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function selectScenario(key) {
        const element = document.getElementById('scenario');
        element.value = key;
        element.dispatchEvent(new Event('change', { bubbles: true }));
    }
    function reset(key) {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
        selectScenario(key || 'normal');
    }
    function mean(values) {
        return values.reduce(function (sum, value) {
            return sum + value;
        }, 0) / values.length;
    }
    s.stopLoop();
    try {
        const feedA = Sorting.createFeed(7);
        const feedB = Sorting.createFeed(7);
        const kinds = { apple: 0, orange: 0, lime: 0 };
        let rejected = 0;
        for (let index = 0; index < 200; index++) {
            const a = feedA();
            const b = feedB();
            check(a.kind === b.kind && a.diameter === b.diameter &&
                a.mass === b.mass && a.lateral === b.lateral,
            'The fruit feed is not deterministic.');
            kinds[a.kind]++;
            rejected += Sorting.classify(a.kind, a.diameter).accept ? 0 : 1;
        }
        check(Math.min(kinds.apple, kinds.orange, kinds.lime) > 35 &&
            rejected >= 30 && rejected <= 70,
        'The feed did not mix accepted fruit and undersized fruit.',
        [kinds, rejected]);
        check(Sorting.suctionCapacity(20) > 12 &&
            Sorting.suctionCapacity(20) < 13 &&
            Math.abs(Sorting.holdingForce(
                0.2, pointZero(), 9.81) - 1.962) < 1e-12,
        'The suction model changed.');
        results.push({
            test: 'Feed, classification and suction',
            kinds, rejected
        });

        const imports = JSON.parse(document.querySelector(
            'script[type="importmap"]').textContent).imports;
        check(imports.rhodonite.includes(
            'rhodonite@' + s.RHODONITE_VERSION + '/') &&
            imports.rapier3d.includes(
                'rapier3d-compat@' + s.RAPIER_VERSION + '/'),
        'Rhodonite and Rapier versions are not pinned.', imports);
        results.push({
            test: 'Pinned renderer and physics',
            rhodonite: s.RHODONITE_VERSION,
            rapier: s.RAPIER_VERSION
        });

        reset('normal');
        let maximumTracking = 0;
        let maximumRods = 0;
        s.advanceFixed(40, function () {
            const platform = s.bodyPosition(s.robot.platform);
            maximumTracking = Math.max(maximumTracking, Math.hypot(
                platform.x - s.controller.position.x,
                platform.y - s.controller.position.y,
                platform.z - s.controller.position.z));
            if (s.physicsTicks % 8 === 0) {
                maximumRods = Math.max(maximumRods, s.constraintError());
            }
        });
        check(s.stats.correct >= 8 && s.stats.wrong === 0 &&
            s.stats.failed === 0 && s.stats.lost === 0 &&
            s.stats.missed === 0 && s.stats.dropped === 0 &&
            s.stats.rejected >= 2 && s.commandReachable &&
            maximumTracking < 0.025 && maximumRods < 0.003 &&
            Math.max(...s.stats.graspErrors) < 0.008 &&
            mean(s.controller.cycleSeconds) < 2.6,
        'Normal sorting did not complete with physical delta tracking.',
        {
            stats: s.stats, maximumTracking, maximumRods,
            cycles: s.controller.cycleSeconds
        });
        check(s.charts.samples.length > 100 &&
            document.querySelectorAll('#charts canvas').length === 2,
        'Sorting charts were not updated.', s.charts.samples.length);
        results.push({
            test: 'Normal delta sorting',
            correct: s.stats.correct,
            rejected: s.stats.rejected,
            meanCycleSeconds: mean(s.controller.cycleSeconds),
            platformErrorMeters: maximumTracking,
            rodErrorMeters: maximumRods
        });

        const physicalStops = [];
        for (const target of [s.DeltaKinematics.geometry.minAngle,
            s.DeltaKinematics.geometry.maxAngle]) {
            s.resetSimulation();
            s.setDemo(false);
            const joint = s.robot.joints[0];
            for (let tick = 0; tick < 8 / s.TIME_STEP; tick++) {
                joint.engine.configureMotorPosition(
                    (-90 - target) * Math.PI / 180, 5000, 300);
                joint.engine.setMotorMaxForce(1000);
                s.world.step();
            }
            const angle = s.getJointAngle(joint);
            check(angle >= s.DeltaKinematics.geometry.minAngle - 0.2 &&
                angle <= s.DeltaKinematics.geometry.maxAngle + 0.2,
            'The fruit-sorter shoulder escaped its physical delta range.',
            { target, angle });
            physicalStops.push(angle);
        }
        results.push({
            test: 'Physical delta shoulder limits',
            anglesDegrees: physicalStops
        });

        reset('weak-vacuum');
        s.advanceFixed(35);
        const weakLost = s.stats.lost;
        check(s.stats.lost >= 1 &&
            s.stats.byKind.lime.correct >= 1 && s.stats.wrong === 0,
        'Weak vacuum did not lose heavier fruit while keeping limes.',
        s.stats);
        reset('no-tracking');
        s.advanceFixed(20);
        check(s.stats.failed >= 3 && s.stats.picks <= 1,
            'No-tracking still gripped moving fruit.', s.stats);
        results.push({
            test: 'Failure scenarios',
            weakVacuumLost: weakLost,
            noTrackingFailed: s.stats.failed
        });

        reset();
        s.advanceFixed(1);
        document.getElementById('pause').click();
        const pausedAt = s.physicsTicks;
        s.advanceFrame(100);
        check(s.paused && s.physicsTicks === pausedAt,
            'Paused sorting physics advanced.');
        document.getElementById('step').click();
        check(s.paused && s.physicsTicks === pausedAt + 1,
            'Sorting Step did not advance exactly one tick.');
        results.push({ test: 'Pause and single step' });

        reset();
        const counts = JSON.stringify(s.counts());
        for (let index = 0; index < 3; index++) {
            s.setPhysicsShapes(true);
            s.advanceFixed(0.5);
            reset();
        }
        check(JSON.stringify(s.counts()) === counts,
            'Reset leaked a fruit, joint or Rhodonite entity.',
            [counts, s.counts()]);
        s.resetSimulation();
        check(s.autoDemo && !s.paused &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            s.scenario === s.DEFAULTS.scenario &&
            s.controller.tracking && !s.held &&
            s.physicsTicks === 0,
        'Reset did not restore the sorting cell defaults.');
        results.push({ test: 'Reset cleanup' });

        check(document.getElementById('status').textContent.startsWith(
            s.renderer), 'Renderer status is incorrect.');
        results.push({ test: 'Graphics device', renderer: s.renderer });
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }

    function pointZero() {
        return { x: 0, y: 0, z: 0 };
    }
}
