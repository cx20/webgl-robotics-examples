import * as pc from 'playcanvas';

// Run from the PlayCanvas + Ammo.js Conveyor Belt page's browser console.
export function runConveyorBeltTests() {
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
        const options = {
            speed: 0.8, ratio: 0.5, acceleration: 2,
            stationDistance: 0.35, dwellSeconds: 1, pitch: 0.5
        };
        const controller = new Conveyor.LineController(options);
        const states = [controller.state];
        let maximumAcceleration = 0;
        let previousSpeed = 0;
        let feeds = 0;
        for (let tick = 0; tick < 8 / s.TIME_STEP; tick++) {
            controller.update(
                s.TIME_STEP,
                tick >= 3 / s.TIME_STEP && tick < 3.5 / s.TIME_STEP);
            maximumAcceleration = Math.max(
                maximumAcceleration,
                Math.abs(controller.speed - previousSpeed) / s.TIME_STEP);
            previousSpeed = controller.speed;
            if (controller.feedDue) {
                controller.fed();
                feeds++;
            }
            if (controller.state !== states[states.length - 1]) {
                states.push(controller.state);
            }
        }
        check(states.join() === 'RUN,INDEX,DWELL,RUN' &&
            controller.stops === 1 &&
            maximumAcceleration <= options.acceleration * 1.001 &&
            feeds >= 5,
            'The independent line controller did not index a box.', [
                states, controller.stops, maximumAcceleration, feeds
            ]);
        results.push({
            test: 'Line controller',
            states: states,
            maximumAcceleration: maximumAcceleration
        });

        const imports = JSON.parse(
            document.querySelector('script[type="importmap"]').textContent
        ).imports;
        check(imports.playcanvas.includes(
            'playcanvas@' + s.PLAYCANVAS_VERSION + '/') &&
            Object.values(s.AMMO_URLS).every(function (url) {
                return url.includes('/engine@' + s.PLAYCANVAS_VERSION + '/');
            }),
            'PlayCanvas and Ammo assets are not pinned to one tag.');
        results.push({
            test: 'Pinned renderer and physics',
            playcanvas: s.PLAYCANVAS_VERSION
        });

        reset('normal');
        s.advanceFixed(24);
        const normalErrors = s.stats.stationErrors.slice(1);
        const normalSpacing = s.stats.spacings.slice(1);
        check(s.stats.delivered >= 4 && s.stats.lost === 0 &&
            normalErrors.length >= 3 &&
            normalSpacing.length >= 3 &&
            normalSpacing.every(function (value) {
                return Math.abs(value / (s.line.pitch / s.SPEED_RATIO) - 1) < 0.02;
            }) &&
            normalErrors.every(function (value) {
                return Math.abs(value) < 0.02;
            }),
            'The normal line did not index and deliver its boxes.',
            [s.stats, normalSpacing]);
        results.push({
            test: 'Physical belt, spacing and station',
            delivered: s.stats.delivered,
            stationErrorMeters: mean(normalErrors),
            spacingMeters: mean(normalSpacing)
        });

        const slide = {};
        for (const scenario of ['hard-stop', 'low-friction', 'heavy']) {
            reset(scenario);
            s.advanceFixed(20);
            slide[scenario] = mean(s.stats.stationErrors.slice(1));
            check(s.stats.stationErrors.length >= 3 && s.stats.lost === 0,
                'A scenario did not stop enough boxes.', scenario);
        }
        check(slide['hard-stop'] > 0.01 && slide['low-friction'] > 0.02 &&
            Math.abs(slide['hard-stop'] - slide.heavy) < 0.004,
            'Contact friction did not produce the expected scenarios.', slide);
        results.push({ test: 'Friction scenarios', stationErrorMeters: slide });

        const runs = [];
        for (const fps of [30, 60, 144]) {
            reset();
            for (let frame = 0; frame < fps * 10; frame++) {
                s.advanceFrame(1000 / fps);
            }
            runs.push([s.physicsTicks, s.stats.delivered].concat(
                s.boxes.map(function (box) {
                    return box.entity.getPosition().x;
                })));
        }
        check(runs.slice(1).every(function (run) {
            return run.length === runs[0].length &&
                run.every(function (value, index) {
                    return Math.abs(value - runs[0][index]) < 1e-5;
                });
        }), 'The fixed-step result depends on frame rate.', runs);
        results.push({ test: '30 / 60 / 144 FPS', runs: runs });

        reset();
        s.advanceFixed(1);
        document.getElementById('pause').click();
        const before = s.physicsTicks;
        s.advanceFrame(100);
        check(s.paused && s.physicsTicks === before, 'Paused physics advanced.');
        document.getElementById('step').click();
        check(s.paused && s.physicsTicks === before + 1,
            'Pause Step did not advance exactly one tick.');
        results.push({ test: 'Pause and single step', passed: true });

        reset();
        const initialCounts = JSON.stringify(s.counts());
        for (let index = 0; index < 5; index++) {
            s.setPhysicsShapes(true);
            s.advanceFixed(2);
            reset();
        }
        check(JSON.stringify(s.counts()) === initialCounts,
            'Reset leaked render or physics objects.',
            [initialCounts, s.counts()]);
        s.resetSimulation();
        check(s.autoDemo && !s.paused &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            Math.abs(s.app.systems.rigidbody.gravity.y + s.GRAVITY) < 1e-6,
            'Reset did not restore the default state.');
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
