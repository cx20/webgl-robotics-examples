// Run from the Rhodonite + Rapier Conveyor Belt page's browser console.
export function runConveyorBeltTests() {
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
        const controller = new Conveyor.LineController({
            speed: 0.8, ratio: 0.5, acceleration: 2,
            stationDistance: 0.35, dwellSeconds: 1, pitch: 0.5
        });
        const states = [controller.state];
        let feeds = 0;
        let acceleration = 0;
        let previous = 0;
        for (let tick = 0; tick < 8 / s.TIME_STEP; tick++) {
            controller.update(s.TIME_STEP,
                tick >= 3 / s.TIME_STEP && tick < 3.5 / s.TIME_STEP);
            acceleration = Math.max(acceleration,
                Math.abs(controller.speed - previous) / s.TIME_STEP);
            previous = controller.speed;
            if (controller.feedDue) {
                controller.fed();
                feeds++;
            }
            if (states[states.length - 1] !== controller.state) {
                states.push(controller.state);
            }
        }
        check(states.join() === 'RUN,INDEX,DWELL,RUN' &&
            controller.stops === 1 &&
            acceleration <= 2.001 && feeds >= 5,
        'The pure line controller did not index a box.',
        [states, controller.stops, acceleration, feeds]);
        results.push({
            test: 'Line controller',
            states, maximumAcceleration: acceleration
        });

        const imports = JSON.parse(document.querySelector(
            'script[type="importmap"]').textContent).imports;
        check(imports.rhodonite.includes(
            'rhodonite@' + s.RHODONITE_VERSION + '/') &&
            imports.rapier3d.includes(
                'rapier3d-compat@' + s.RAPIER_VERSION + '/'),
        'Rhodonite and Rapier are not pinned to the requested versions.',
        imports);
        results.push({
            test: 'Pinned renderer and physics',
            rhodonite: s.RHODONITE_VERSION,
            rapier: s.RAPIER_VERSION
        });

        reset('normal');
        const guides = {};
        s.world.bodies.forEach(function (body) {
            if (body.userData) guides[body.userData.name] = body.translation().z;
        });
        check(guides['guide-near'] > 0 && guides['chute-wall-near'] > 0 &&
            guides['guide-far'] < 0 && guides['chute-wall-far'] < 0,
        'The near belt and chute guides must face native +Z.', guides);
        s.advanceFixed(24);
        const errors = s.stats.stationErrors;
        const spacing = s.stats.spacings;
        check(s.stats.delivered >= 4 && s.stats.lost === 0 &&
            errors.length >= 3 && spacing.length >= 3 &&
            errors.every(function (value) {
                return Math.abs(value) < 0.02;
            }) &&
            spacing.every(function (value) {
                return Math.abs(
                    value / (s.line.pitch / s.SPEED_RATIO) - 1) < 0.08;
            }) &&
            s.belts.main.body.isKinematic() &&
            s.belts.infeed.body.isKinematic(),
        'Kinematic belts did not carry and index boxes through contact.',
        s.stats);
        check(s.charts.samples.length > 50 &&
            document.querySelectorAll('#charts canvas').length === 2,
        'Belt charts were not updated.', s.charts.samples.length);
        results.push({
            test: 'Contact friction, spacing and station',
            delivered: s.stats.delivered,
            meanStationErrorMeters: mean(errors),
            charts: s.charts.samples.length
        });

        const slide = {};
        for (const key of ['hard-stop', 'low-friction', 'heavy']) {
            reset(key);
            s.advanceFixed(20);
            check(s.stats.stationErrors.length >= 3 &&
                s.stats.lost === 0,
            'A belt failure scenario did not stop boxes.', key);
            slide[key] = mean(s.stats.stationErrors);
        }
        check(slide['hard-stop'] > 0.015 &&
            slide['low-friction'] > 0.025 &&
            Math.abs(slide['hard-stop'] - slide.heavy) < 0.008,
        'Contact friction did not produce the expected slide modes.',
        slide);
        results.push({
            test: 'Friction failure scenarios',
            stationErrorMeters: slide
        });

        const runs = [];
        for (const fps of [30, 60, 144]) {
            reset();
            for (let frame = 0; frame < fps * 8; frame++) {
                s.advanceFrame(1000 / fps);
            }
            runs.push([s.physicsTicks, s.stats.delivered].concat(
                s.boxes.map(function (box) {
                    return box.body.translation().x;
                })));
        }
        check(runs.slice(1).every(function (run) {
            return run.length === runs[0].length &&
                run.every(function (value, index) {
                    return Math.abs(value - runs[0][index]) < 1e-5;
                });
        }), 'The 240 Hz belt result depends on render frame rate.', runs);
        results.push({ test: '30 / 60 / 144 FPS', runs });

        reset();
        s.advanceFixed(1);
        document.getElementById('pause').click();
        const pausedAt = s.physicsTicks;
        s.advanceFrame(100);
        check(s.paused && s.physicsTicks === pausedAt,
            'Paused belt physics advanced.');
        document.getElementById('step').click();
        check(s.paused && s.physicsTicks === pausedAt + 1,
            'Pause Step did not advance one Rapier tick.');
        results.push({ test: 'Pause and single step' });

        reset();
        const counts = JSON.stringify(s.counts());
        for (let index = 0; index < 3; index++) {
            s.setPhysicsShapes(true);
            s.advanceFixed(0.5);
            reset();
        }
        check(JSON.stringify(s.counts()) === counts,
            'Reset leaked Rhodonite entities or Rapier objects.',
            [counts, s.counts()]);
        s.resetSimulation();
        check(s.autoDemo && !s.paused &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            Math.abs(s.world.gravity.y - s.GRAVITY) < 1e-6,
        'Reset did not restore conveyor defaults.');
        results.push({ test: 'Reset cleanup' });

        check(document.getElementById('status').textContent.startsWith(
            s.renderer), 'Renderer status does not match the device.');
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
