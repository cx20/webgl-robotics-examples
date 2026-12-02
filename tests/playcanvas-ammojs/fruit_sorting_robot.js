import * as pc from 'playcanvas';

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

        // The fruit are carried by the friction of their contact with the
        // belt and by nothing else: on a belt without friction a fruit stays
        // where it was fed.
        const ride = function (beltFriction) {
            reset('normal');
            if (beltFriction !== undefined) {
                s.belt.body.rigidbody.friction = beltFriction;
            }
            s.advanceFixed(0.1);
            const fruit = s.fruits[s.fruits.length - 1];
            const start = fruit.entity.getPosition().clone();
            const travel = s.belt.travel;
            let maximumLag = 0;
            let ticks = 0;
            s.advanceFixed(2, function () {
                if (++ticks > 1 / s.TIME_STEP) {
                    maximumLag = Math.max(maximumLag, Math.abs(
                        s.belt.speed - fruit.entity.rigidbody.linearVelocity.x));
                }
            });
            const end = fruit.entity.getPosition();
            return {
                fruitMeters: end.x - start.x,
                beltMeters: s.belt.travel - travel,
                lateralMeters: Math.abs(end.z - start.z),
                maximumLagMetersPerSecond: maximumLag
            };
        };
        const carried = ride();
        const loose = ride(0);
        check(carried.beltMeters > 0.2 &&
            Math.abs(carried.fruitMeters - carried.beltMeters) < 0.003 &&
            carried.lateralMeters < 0.001 && carried.maximumLagMetersPerSecond < 0.002 &&
            loose.beltMeters > 0.2 && Math.abs(loose.fruitMeters) < 0.003,
            'The fruit are not carried by the friction of the contact.',
            [carried, loose]);
        results.push({
            test: 'Contact friction carries the fruit',
            withFriction: carried,
            withoutFriction: loose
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

        // Show Physics Shapes draws every collision shape as the wireframe of
        // a mesh of its size, at its place. The shapes were drawn as
        // translucent surfaces of the size of the meshes, which did not show.
        {
            s.resetSimulation();
            s.advanceFixed(0.5);
            const boundsOf = function (position, rotation, half) {
                const matrix = new pc.Mat4().setTRS(pc.Vec3.ZERO, rotation, pc.Vec3.ONE).data;
                const reach = [0, 1, 2].map(function (row) {
                    return Math.abs(matrix[row]) * half[0] + Math.abs(matrix[4 + row]) * half[1] +
                        Math.abs(matrix[8 + row]) * half[2];
                });
                return [position.x - reach[0], position.y - reach[1], position.z - reach[2],
                    position.x + reach[0], position.y + reach[1], position.z + reach[2]];
            };
            const shapes = [];
            for (const collision of s.app.root.findComponents('collision')) {
                if (!collision.enabled || !collision.entity.enabled || collision.type === 'compound') {
                    continue;
                }
                const half = collision.type === 'box'
                    ? [collision.halfExtents.x, collision.halfExtents.y, collision.halfExtents.z]
                    : [collision.radius, collision.radius, collision.radius];
                if (collision.type !== 'box' && collision.type !== 'sphere') {
                    half[collision.axis] = collision.height / 2;
                }
                // A part that is switched off keeps a shape of 1 mm.
                if (Math.max.apply(null, half) < 0.002) {
                    continue;
                }
                shapes.push({
                    name: collision.entity.name,
                    bounds: boundsOf(collision.entity.getPosition(), collision.entity.getRotation(), half)
                });
            }
            const wireframes = function () {
                const list = [];
                for (const render of s.app.root.findComponents('render')) {
                    if (render.renderStyle !== pc.RENDERSTYLE_WIREFRAME || !render.enabled ||
                        !render.entity.enabled) {
                        continue;
                    }
                    for (const instance of render.meshInstances) {
                        const center = instance.aabb.center;
                        const reach = instance.aabb.halfExtents;
                        list.push([center.x - reach.x, center.y - reach.y, center.z - reach.z,
                            center.x + reach.x, center.y + reach.y, center.z + reach.z]);
                    }
                }
                return list;
            };
            const drawn = wireframes();
            let largest = 0;
            let worst = '';
            for (const shape of shapes) {
                let nearest = Infinity;
                for (const bounds of drawn) {
                    nearest = Math.min(nearest, Math.max.apply(null, bounds.map(function (value, index) {
                        return Math.abs(value - shape.bounds[index]);
                    })));
                }
                if (nearest > largest) {
                    largest = nearest;
                    worst = shape.name;
                }
            }
            const toggle = document.getElementById('shapes');
            toggle.checked = false;
            toggle.dispatchEvent(new Event('change', { bubbles: true }));
            const hidden = wireframes().length;
            toggle.checked = true;
            toggle.dispatchEvent(new Event('change', { bubbles: true }));
            check(shapes.length > 0 && largest < 0.001 && hidden === 0 &&
                wireframes().length === drawn.length,
            'Show Physics Shapes does not draw the collision shapes.',
            { shapes: shapes.length, wireframes: drawn.length, largest: largest, worst: worst, hidden: hidden });
            results.push({
                test: 'Physics shapes',
                shapes: shapes.length,
                wireframes: drawn.length,
                largestDifferenceMillimeters: largest * 1000
            });
        }
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
