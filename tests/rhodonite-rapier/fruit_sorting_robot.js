import RAPIER from 'rapier3d';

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
    function withoutFruit() {
        reset();
        while (s.fruits.length) {
            s.removeFruit(s.fruits[0]);
        }
    }
    // A fruit as a body of Rapier only, with the sphere or the flat faces.
    function addBody(description, position) {
        return s.world.createRigidBody(description.setTranslation(position[0], position[1], position[2]));
    }
    // Lays a fruit on the stopped belt and brings the belt to 0.4 m/s at the
    // acceleration of the sample. `round` uses the sphere instead of the flat faces.
    function ride(round) {
        withoutFruit();
        const diameter = 0.09;
        const body = addBody(RAPIER.RigidBodyDesc.dynamic(), [-0.7, s.BELT.top + diameter / 2, 0]);
        const ball = s.world.createCollider(RAPIER.ColliderDesc.ball(diameter / 2).setFriction(1)
            .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Min)
            .setCollisionGroups(round ? s.packGroups(s.GROUP_OBJECT, s.GROUP_WORLD) : 0), body);
        s.setSphereMass(ball, 0.2, diameter);
        if (!round) {
            s.addFruitHull(body, diameter / 2);
        }
        let speed = 0;
        let travel = 0;
        for (let i = 0; i < 2 / s.TIME_STEP; i++) {
            // Half a second to settle, then the belt starts.
            speed = i * s.TIME_STEP < 0.5 ? 0 : Math.min(0.4, speed + s.BELT_ACCELERATION * s.TIME_STEP);
            travel += speed * s.TIME_STEP;
            s.belt.body.setLinvel({ x: speed, y: 0, z: 0 }, true);
            s.world.step();
            s.restoreBeltBody();
        }
        const result = { speed: body.linvel().x, slip: Math.abs(body.translation().x + 0.7 - travel) };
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
        withoutFruit();
        const cup = addBody(RAPIER.RigidBodyDesc.kinematicVelocityBased(), [0, 6, 0]);
        s.addLipColliders(cup, 0);
        const item = addBody(RAPIER.RigidBodyDesc.dynamic(), [0, below, 0]);
        const ball = s.world.createCollider(RAPIER.ColliderDesc.ball(diameter / 2).setFriction(1)
            .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Min)
            .setCollisionGroups(s.packGroups(s.GROUP_CORE, s.GROUP_ROBOT | s.GROUP_CORE)), item);
        s.setSphereMass(ball, mass, diameter);
        const test = new FruitGrip.Suction();
        // No belt carries the fruit here while the vacuum builds up.
        test.level = 1;
        const fruit = { diameter: diameter };
        let speed = 0;
        let lostAt = null;
        for (let i = 0; i < 2.5 / s.TIME_STEP && lostAt === null; i++) {
            const time = i * s.TIME_STEP - 0.7;
            speed += Math.max(0, Math.min(1, time / 0.3)) * limit * share * s.TIME_STEP;
            cup.setLinvel({ x: direction === 'x' ? speed : 0, y: direction === 'y' ? speed : 0, z: 0 }, true);
            item.resetForces(true);
            const event = test.update(s.TIME_STEP, cup.translation(), kPa, true, [fruit],
                function () { return item.translation(); });
            if (event === 'broken' || time > 0 && !test.seated) {
                lostAt = time;
            } else if (test.force > 0) {
                item.addForce({ x: 0, y: test.force, z: 0 }, true);
            }
            s.world.step();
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
            'The fruit feed is not deterministic.');
            kinds[a.kind]++;
            rejected += Sorting.classify(a.kind, a.diameter).accept ? 0 : 1;
        }
        check(Math.min(kinds.apple, kinds.orange, kinds.lime) > 35 &&
            rejected >= 30 && rejected <= 70,
        'The feed did not mix accepted fruit and undersized fruit.',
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

        // Fruit have the moment of inertia of a solid sphere.
        {
            reset();
            s.advanceFixed(0.5);
            let error = 0;
            for (const fruit of s.fruits) {
                const inertia = fruit.body.principalInertia();
                for (const value of [inertia.x, inertia.y, inertia.z]) {
                    error = Math.max(error, Math.abs(
                        value / (0.4 * fruit.mass * fruit.diameter * fruit.diameter / 4) - 1));
                }
            }
            check(s.fruits.length >= 3 && error < 0.01,
                'A fruit does not have the inertia of a solid sphere.', error);
            results.push({ test: 'Fruit inertia', fruits: s.fruits.length, largestError: error });
        }

        // On a belt that starts, a fruit travels with the belt because it lies
        // on a flat face. A perfect sphere rolls: by mechanics it takes 2/7 of
        // the speed.
        {
            const flat = ride(false);
            const round = ride(true);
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
        const feed = Sorting.createFeed(s.DEFAULTS.seed);
        check(s.fruits.every(fruit =>
            Math.abs(fruit.body.translation().z + feed().lateral) < 1e-5),
        'Initial fruit must spawn on the mirrored side of the belt.');
        const arm = s.robot.joints[1];
        const shoulder = s.DeltaKinematics.shoulder(arm.index);
        check(Math.abs(arm.anchorA.z + shoulder.z) < 1e-5 &&
            Math.abs(arm.localAxisA.x + s.DeltaKinematics.tangent(arm.index).x) < 1e-5,
        'Delta shoulder position and axial hinge must reflect differently.');
        const perFruit = function (counts) {
            return [counts.renderEntities - 3 * counts.fruits, counts.overlays - 2 * counts.fruits].join();
        };
        const drawnBefore = perFruit(s.counts());
        let maximumTracking = 0;
        let maximumRods = 0;
        s.advanceFixed(40, function () {
            const platform = s.bodyPosition(s.robot.platform);
            maximumTracking = Math.max(maximumTracking, Math.hypot(
                platform.x - s.controller.position.x,
                platform.y - s.controller.position.y,
                platform.z + s.controller.position.z));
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
        check(perFruit(s.counts()) === drawnBefore,
            'Fruit that left the cell are still drawn.', [drawnBefore, s.counts()]);
        const sorted = s.fruits.filter(fruit => fruit.bin);
        check(sorted.length > 0 && sorted.every(fruit =>
            Math.abs(fruit.body.translation().z + s.LAYOUT.bins[fruit.kind].z) < 0.13),
        'Sorted fruit must rest in the native reflection of its assigned bin.');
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
            s.controller.tracking && !s.suction.fruit &&
            s.physicsTicks === 0,
        'Reset did not restore the sorting cell defaults.');
        results.push({ test: 'Reset cleanup' });

        check(document.getElementById('status').textContent.startsWith(
            s.renderer), 'Renderer status is incorrect.');
        results.push({ test: 'Graphics device', renderer: s.renderer });
        // Show Physics Shapes draws every Rapier collider as the wireframe of
        // a shape of its size, at its place. The shapes were drawn as
        // translucent surfaces of the size of the meshes, which did not show.
        {
            s.resetSimulation();
            s.advanceFixed(0.5);
            const Rn = s.app.Rn;
            const boundsOf = function (position, q, half) {
                const rows = [
                    [1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.z * q.w), 2 * (q.x * q.z + q.y * q.w)],
                    [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z - q.x * q.w)],
                    [2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w), 1 - 2 * (q.x * q.x + q.y * q.y)]
                ];
                const reach = rows.map(function (row) {
                    return Math.abs(row[0]) * half[0] + Math.abs(row[1]) * half[1] + Math.abs(row[2]) * half[2];
                });
                return [position.x - reach[0], position.y - reach[1], position.z - reach[2],
                    position.x + reach[0], position.y + reach[1], position.z + reach[2]];
            };
            const multiply = function (a, b) {
                return {
                    x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                    y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                    z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
                    w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z
                };
            };
            const shapes = [];
            // A body that was moved by hand takes its colliders along in the next step.
            s.world.propagateModifiedBodyPositionsToColliders();
            s.world.colliders.forEach(function (collider) {
                const position = collider.translation();
                const rotation = collider.rotation();
                // A compound shape is drawn as its parts.
                const parts = collider.shape.shapes ? collider.shape.shapes.map(function (part, index) {
                    const local = collider.shape.positions[index];
                    const offset = multiply(multiply(rotation, { x: local.x, y: local.y, z: local.z, w: 0 }),
                        { x: -rotation.x, y: -rotation.y, z: -rotation.z, w: rotation.w });
                    return {
                        shape: part,
                        position: { x: position.x + offset.x, y: position.y + offset.y, z: position.z + offset.z },
                        rotation: multiply(rotation, collider.shape.rotations[index])
                    };
                }) : [{ shape: collider.shape, position: position, rotation: rotation }];
                for (const part of parts) {
                    if (part.shape.vertices) {
                        // The box around the corners of a hull.
                        const low = [Infinity, Infinity, Infinity];
                        const high = [-Infinity, -Infinity, -Infinity];
                        for (let index = 0; index < part.shape.vertices.length; index += 3) {
                            const [x, y, z] = part.shape.vertices.slice(index, index + 3);
                            const turned = multiply(multiply(part.rotation, { x, y, z, w: 0 }), {
                                x: -part.rotation.x, y: -part.rotation.y, z: -part.rotation.z, w: part.rotation.w });
                            [turned.x + part.position.x, turned.y + part.position.y,
                                turned.z + part.position.z].forEach(function (value, axis) {
                                low[axis] = Math.min(low[axis], value);
                                high[axis] = Math.max(high[axis], value);
                            });
                        }
                        shapes.push({ handle: collider.handle, bounds: low.concat(high) });
                        continue;
                    }
                    const half = part.shape.halfExtents
                        ? [part.shape.halfExtents.x, part.shape.halfExtents.y, part.shape.halfExtents.z]
                        : [part.shape.radius,
                            part.shape.halfHeight === undefined ? part.shape.radius : part.shape.halfHeight,
                            part.shape.radius];
                    // A part that is switched off keeps a shape of 1 mm.
                    if (!collider.isEnabled() || Math.max.apply(null, half) < 0.002) {
                        continue;
                    }
                    shapes.push({
                        handle: collider.handle,
                        bounds: boundsOf(part.position, part.rotation, half)
                    });
                }
            });
            const wireframes = function () {
                const list = [];
                for (const entity of s.app.renderPass.entities) {
                    const component = entity.getMesh && entity.getMesh();
                    const primitive = component && component.mesh && component.mesh.primitives[0];
                    const node = entity.getSceneGraph();
                    if (!primitive || primitive.primitiveMode !== Rn.PrimitiveMode.Lines || !node.isVisible) {
                        continue;
                    }
                    const box = node.worldMergedAABB;
                    list.push([box.minPoint.x, box.minPoint.y, box.minPoint.z,
                        box.maxPoint.x, box.maxPoint.y, box.maxPoint.z]);
                }
                return list;
            };
            const drawn = wireframes();
            let largest = 0;
            let worst = -1;
            for (const shape of shapes) {
                let nearest = Infinity;
                for (const bounds of drawn) {
                    nearest = Math.min(nearest, Math.max.apply(null, bounds.map(function (value, index) {
                        return Math.abs(value - shape.bounds[index]);
                    })));
                }
                if (nearest > largest) {
                    largest = nearest;
                    worst = shape.handle;
                }
            }
            const toggle = document.getElementById('shapes');
            toggle.checked = false;
            toggle.dispatchEvent(new Event('change', { bubbles: true }));
            const hidden = wireframes().length;
            toggle.checked = true;
            toggle.dispatchEvent(new Event('change', { bubbles: true }));
            // A wireframe is drawn 1 mm outside its shape.
            check(shapes.length > 0 && largest < 0.002 && hidden === 0 &&
                wireframes().length === drawn.length,
            'Show Physics Shapes does not draw the colliders.',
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
