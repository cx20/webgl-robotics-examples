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
    // Lays a fruit on the stopped belt and brings the belt to 0.4 m/s at the
    // acceleration of the sample. `round` uses the sphere instead of the flat faces.
    function start(round) {
        reset();
        const diameter = 0.09;
        const fruit = s.addFruit('rider', new pc.Vec3(-0.7, s.BELT.top + diameter / 2, 0), diameter, 0.2, null);
        s.fruits.slice().forEach(function (entry) { entry.entity.rigidbody.teleport(0, 20 + entry.id, 5); });
        s.setFruitShape(fruit, round);
        let speed = 0;
        let travel = 0;
        for (let i = 0; i < 2 / s.TIME_STEP; i++) {
            // Half a second to settle, then the belt starts.
            speed = i * s.TIME_STEP < 0.5 ? 0 : Math.min(0.4, speed + s.BELT_ACCELERATION * s.TIME_STEP);
            travel += speed * s.TIME_STEP;
            s.belt.speed = speed;
            s.stepWorld(s.TIME_STEP);
        }
        const result = { speed: fruit.entity.rigidbody.linearVelocity.x, slip: Math.abs(fruit.entity.getPosition().x + 0.7 - travel) };
        s.resetSimulation();
        return result;
    }
    // Lets a cup draw up a fruit and accelerates it to `share` of the limit by
    // statics. Returns the time at which the fruit comes off, or null.
    function hold(diameter, mass, kPa, direction, share) {
        const pull = FruitGrip.capacity(kPa);
        const up = kPa ? pull / mass - 9.81 : 0;
        const limit = direction === 'y' ? up : up * FruitGrip.LIP.radius / FruitGrip.seatHeight(diameter);
        const below = 6 + FruitGrip.LIP.tube - FruitGrip.seatHeight(diameter) - 0.0005;
        reset();
        const item = s.addFruit('test-fruit', new pc.Vec3(0, below, 0), diameter, mass, null);
        s.setFruitShape(item, true);
        const cup = new pc.Entity('test-cup');
        cup.setPosition(0, 6, 0);
        item.entity.parent.addChild(cup);
        cup.addComponent('collision', { type: 'sphere', radius: 0.001 });
        // So heavy that the fruit does not move it, and without weight.
        cup.addComponent('rigidbody', { type: 'dynamic', mass: 1000, friction: s.CUP_FRICTION,
            restitution: 0, linearDamping: 0, angularDamping: 0,
            linearFactor: pc.Vec3.ONE, angularFactor: pc.Vec3.ZERO });
        cup.rigidbody.body.setCollisionShape(s.createLipShape(0));
        cup.rigidbody.group = s.GROUP.robot;
        cup.rigidbody.mask = s.GROUP.core;
        cup.rigidbody.body.setActivationState(pc.BODYSTATE_DISABLE_DEACTIVATION);
        const test = new FruitGrip.Suction();
        // No belt carries the fruit here while the vacuum builds up.
        test.level = 1;
        const fruit = { diameter: diameter };
        let speed = 0;
        let lostAt = null;
        for (let i = 0; i < 2.5 / s.TIME_STEP && lostAt === null; i++) {
            const time = i * s.TIME_STEP - 0.7;
            speed += Math.max(0, Math.min(1, time / 0.3)) * limit * share * s.TIME_STEP;
            // One step of gravity is taken off beforehand.
            cup.rigidbody.linearVelocity = new pc.Vec3(direction === 'x' ? speed : 0,
                (direction === 'y' ? speed : 0) + 9.81 * s.TIME_STEP, 0);
            const event = test.update(s.TIME_STEP, cup.getPosition(), kPa, true, [fruit],
                function () { return item.entity.getPosition(); });
            if (event === 'broken' || time > 0 && !test.seated) {
                lostAt = time;
            } else if (test.force > 0) {
                item.entity.rigidbody.applyForce(0, test.force, 0);
            }
            s.stepWorld(s.TIME_STEP);
        }
        s.resetSimulation();
        return lostAt;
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

        // Fruit have the moment of inertia of a solid sphere: a torque turns
        // them in one step as it turns a sphere.
        {
            reset();
            s.advanceFixed(0.5);
            let error = 0;
            const torque = 1e-3;
            const fruit = s.fruits.slice();
            for (const entry of fruit) {
                entry.entity.rigidbody.teleport(0, 5 + entry.id, 0);
                entry.entity.rigidbody.angularVelocity = pc.Vec3.ZERO;
                entry.entity.rigidbody.applyTorque(0, 0, torque);
            }
            s.stepWorld(s.TIME_STEP);
            for (const entry of fruit) {
                const inertia = torque * s.TIME_STEP / entry.entity.rigidbody.angularVelocity.z;
                error = Math.max(error, Math.abs(
                    inertia / (0.4 * entry.mass * entry.diameter * entry.diameter / 4) - 1));
            }
            check(fruit.length >= 3 && error < 0.01,
                'A fruit does not have the inertia of a solid sphere.', error);
            results.push({ test: 'Fruit inertia', fruits: fruit.length, largestError: error });
        }

        // On a belt that starts, a fruit travels with the belt because it lies
        // on a flat face. A perfect sphere rolls: by mechanics it takes 2/7 of
        // the speed.
        {
            const flat = start(false);
            const round = start(true);
            check(Math.abs(flat.speed - 0.4) < 0.004 && flat.slip < 0.002 &&
                Math.abs(round.speed / 0.4 - 2 / 7) < 0.02,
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
                }
            }
            check(cases.every(function (entry) { return entry[2] === null && entry[3] !== null; }),
                'The cup does not hold a fruit up to the limit by statics.', cases);
            // Without a vacuum the cup lifts nothing.
            check(hold(0.09, 0.2, 0, 'y', 0) !== null, 'A cup without vacuum held a fruit.');
            results.push({ test: 'Grip against statics', cases: cases.length, holdsAt: 0.9, failsAt: 1.1 });
        }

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
            // The speed is not compared step by step: a fruit rocks a little on
            // its flat face, by less than a degree.
            let maximumLag = 0;
            s.advanceFixed(2, function () {
                maximumLag = Math.max(maximumLag, Math.abs(s.belt.travel - travel -
                    (fruit.entity.getPosition().x - start.x)));
            });
            const end = fruit.entity.getPosition();
            return {
                fruitMeters: end.x - start.x,
                beltMeters: s.belt.travel - travel,
                lateralMeters: Math.abs(end.z - start.z),
                maximumLagMeters: maximumLag
            };
        };
        const carried = ride();
        const loose = ride(0);
        check(carried.beltMeters > 0.2 &&
            Math.abs(carried.fruitMeters - carried.beltMeters) < 0.003 &&
            carried.lateralMeters < 0.001 && carried.maximumLagMeters < 0.003 &&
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
            s.controller.tracking && !s.suction.fruit &&
            s.physicsTicks === 0,
            'Reset did not restore the initial sorting cell.');
        // Every part of the cell has a size. The frames, the camera and the
        // crate once had none and were not drawn.
        const unsized = s.app.root.findComponents('render').filter(function (render) {
            const scale = render.entity.getLocalScale();
            return !(scale.x > 0 && scale.y > 0 && scale.z > 0);
        }).map(function (render) { return render.entity.name; });
        check(unsized.length === 0, 'Parts of the cell have no size.', unsized);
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
