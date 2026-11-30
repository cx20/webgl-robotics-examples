// Run from the PlayCanvas + Ammo.js Fruit Sorting Robot page's browser console.
export function runFruitSortingRobotTests() {
    const s = window.sample;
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
    function reset(scenario) {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
        input('scenario', scenario || 'normal');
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
                'Fruit generation is not deterministic.');
            kinds[a.kind]++;
            rejected += Sorting.classify(a.kind, a.diameter).accept ? 0 : 1;
        }
        check(Math.min(kinds.apple, kinds.orange, kinds.lime) > 35 &&
            rejected >= 30 && rejected <= 70,
            'Fruit feed did not mix accepted and rejected sizes.',
            [kinds, rejected]);
        check(Sorting.suctionCapacity(20) > 12 &&
            Sorting.suctionCapacity(20) < 13 &&
            Math.abs(Sorting.holdingForce(
                0.2, { x: 0, y: 0, z: 0 }, 9.81) - 1.962) < 1e-12,
            'The suction force model changed.');
        results.push({
            test: 'Feed, classification and suction',
            kinds: kinds, undersized: rejected
        });

        const imports = JSON.parse(
            document.querySelector('script[type="importmap"]').textContent
        ).imports;
        check(imports.playcanvas.includes(
            'playcanvas@' + s.PLAYCANVAS_VERSION + '/'),
            'The PlayCanvas runtime is not pinned to 2.24.3.', imports);
        check(Object.values(s.AMMO_URLS).every(function (url) {
            return url.includes('/engine@' + s.PLAYCANVAS_VERSION + '/');
        }), 'Ammo and PlayCanvas use different asset tags.');
        results.push({
            test: 'Pinned renderer and physics',
            playcanvas: s.PLAYCANVAS_VERSION
        });

        reset('normal');
        let maximumTracking = 0;
        let maximumRods = 0;
        s.advanceFixed(60, function () {
            const platform = s.robot.platform.getPosition();
            maximumTracking = Math.max(maximumTracking, Math.hypot(
                platform.x - s.controller.position.x,
                platform.y - s.controller.position.y,
                platform.z + s.controller.position.z));
            if (s.physicsTicks % 8 === 0) {
                maximumRods = Math.max(maximumRods, s.constraintError());
            }
        });
        check(s.stats.correct >= 14 && s.stats.wrong === 0 &&
            s.stats.failed === 0 && s.stats.missed === 0 &&
            s.stats.lost === 0 && s.stats.dropped === 0 &&
            s.stats.rejected >= 2 && s.commandReachable &&
            maximumTracking < 0.025 && maximumRods < 0.003 &&
            Math.max(...s.stats.graspErrors) < 0.008 &&
            mean(s.controller.cycleSeconds) < 2.6,
            'Normal sorting did not complete with physical tracking.',
            [s.stats, maximumTracking, maximumRods]);
        results.push({
            test: 'Normal sorting',
            summary: Object.assign({}, s.stats, {
                byKind: undefined, graspErrors: undefined, releases: undefined
            }),
            meanCycleSeconds: mean(s.controller.cycleSeconds),
            platformErrorMeters: maximumTracking,
            rodErrorMeters: maximumRods
        });

        reset('weak-vacuum');
        s.advanceFixed(45);
        const weakLost = s.stats.lost;
        check(s.stats.lost >= 1 && s.stats.byKind.lime.correct >= 1 &&
            s.stats.wrong === 0,
            'Weak vacuum did not drop heavier fruit.', s.stats);
        reset('no-tracking');
        s.advanceFixed(25);
        check(s.stats.failed >= 3 && s.stats.picks <= 2,
            'Disabled conveyor tracking still gripped fruit.',
            s.stats);
        results.push({
            test: 'Failure scenarios',
            weakVacuumLost: weakLost,
            noTrackingFailed: s.stats.failed
        });

        reset();
        s.advanceFixed(1);
        document.getElementById('pause').click();
        const before = s.physicsTicks;
        s.advanceFrame(100);
        check(s.paused && s.physicsTicks === before,
            'Paused simulation advanced.');
        document.getElementById('step').click();
        check(s.physicsTicks === before + 1 && s.paused,
            'Step did not advance one physics tick.');
        results.push({ test: 'Pause and single step', passed: true });

        reset();
        const initialCounts = JSON.stringify(s.counts());
        for (let index = 0; index < 5; index++) {
            s.setPhysicsShapes(true);
            s.advanceFixed(2);
            reset();
        }
        check(JSON.stringify(s.counts()) === initialCounts,
            'Reset leaked a body, joint or render component.',
            [initialCounts, s.counts()]);
        s.resetSimulation();
        check(s.autoDemo && !s.paused &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            s.scenario === s.DEFAULTS.scenario &&
            s.controller.tracking && !s.held &&
            s.physicsTicks === 0,
            'Reset did not restore the initial sorting cell.');
        results.push({ test: 'Reset cleanup', counts: s.counts() });

        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
