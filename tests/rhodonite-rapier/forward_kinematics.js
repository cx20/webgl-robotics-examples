export function runForwardKinematicsTests() {
    const s = window.sample;
    const K = s.RobotKinematics;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined
                ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function toggle(id, checked) {
        const element = document.getElementById(id);
        element.checked = checked;
        element.dispatchEvent(new Event('change', { bubbles: true }));
    }
    function resetManual() {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
    }

    s.stopLoop();
    try {
        const zero = K.forward([0, 0, 0, 0, 0, 0]);
        check(Math.hypot(zero.position.x, zero.position.y - 3.7,
            zero.position.z) < 1e-9 &&
            zero.frames.length === 6,
        'FK did not produce the known zero pose.', zero.position);
        const yaw = K.forward([90, 0, 0, 0, 0, 0]);
        check(Math.hypot(
            zero.position.x - yaw.position.x,
            zero.position.y - yaw.position.y,
            zero.position.z - yaw.position.z) < 1e-9,
        'Base yaw changed the straight tool position.');
        results.push({ test: 'Known FK poses' });

        resetManual();
        toggle('gravity', false);
        const angles = [90, -30, 0, 0, 0, 0];
        s.robot.joints.forEach((joint, index) => { joint.target = angles[index]; });
        s.advanceFixed(14);
        s.app.engine.process([s.app.expression]);
        // The 3.10 m straight chain tilts 30 degrees towards Babylon -Z.
        // Its tool center is 0.08 m short of the tip; the blue axis points +X.
        const fk = s.robot.fk;
        const tip = fk.marker.position;
        const trail = fk.trail.points[(fk.trail.next + fk.trail.points.length - 1) %
            fk.trail.points.length].position;
        const blue = fk.axes.entries.find(entry => entry.name === 'z').entity.position;
        const displayedZ = parseFloat(document.getElementById('physics-position')
            .textContent.split(' / ')[2]);
        check(Math.abs(s.robot.tool.body.translation().z - 1.51) < 0.002 &&
            Math.abs(tip.z - 1.55) < 0.002 &&
            Math.abs(trail.z - tip.z) < 1e-6 &&
            Math.abs(blue.x - tip.x - 0.11) < 0.002 &&
            displayedZ === -1.55,
        'The physical tool, FK frame, trail and readout disagree on handedness.',
        { toolZ: s.robot.tool.body.translation().z, markerZ: tip.z,
            trailZ: trail.z, blueX: blue.x, displayedZ });
        results.push({ test: 'Native +Z tool pose and Babylon -Z readout' });

        for (const pose of Object.keys(s.POSES)) {
            resetManual();
            s.applyPose(pose);
            s.advanceFixed(14);
            s.updateReadouts();
            check(s.robot.fk.error.position < 0.002 &&
                s.robot.fk.error.orientation < 0.1,
            'FK and physical tool differ in ' + pose + '.',
            s.robot.fk.error);
        }
        results.push({ test: 'Four physical pose comparisons' });

        resetManual();
        s.setDemo(true);
        let maxPosition = 0;
        let maxOrientation = 0;
        s.advanceFixed(600, function (tick) {
            if (tick % 24) return;
            s.updateReadouts();
            maxPosition = Math.max(
                maxPosition, s.robot.fk.error.position);
            maxOrientation = Math.max(
                maxOrientation, s.robot.fk.error.orientation);
        });
        check(maxPosition < 0.003 && maxOrientation < 0.2,
            'FK comparison drifted during the soak test.',
            [maxPosition, maxOrientation]);
        results.push({
            test: 'Ten simulated minutes',
            maxPositionErrorMeters: maxPosition,
            maxOrientationErrorDegrees: maxOrientation
        });

        resetManual();
        toggle('fk-axes', false);
        toggle('trail', false);
        check(!s.robot.fk.axes.visible && !s.robot.fk.trail.visible,
            'FK visualization toggles failed.');
        s.setPhysicsShapes(true);
        const first = JSON.stringify(s.counts());
        const marker = s.robot.fk.marker;
        for (let index = 0; index < 10; index++) {
            s.resetSimulation();
            s.advanceFixed(0.1);
        }
        check(JSON.stringify(s.counts()) === first &&
            marker !== s.robot.fk.marker,
        'FK reset leaked objects or failed to rebuild visualization.',
        [first, s.counts()]);
        check(document.getElementById('fk-axes').checked &&
            document.getElementById('trail').checked &&
            s.robot.fk.axes.visible && s.robot.fk.trail.visible,
        'Reset did not restore FK visualization defaults.');
        results.push({
            test: 'Visualization controls and ten resets'
        });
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
