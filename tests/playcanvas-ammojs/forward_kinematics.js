import * as pc from 'playcanvas';

export function runForwardKinematicsTests() {
    const s = window.sample;
    const K = s.RobotKinematics;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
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
            zero.position.z) < 1e-9 && zero.frames.length === 6,
        'FK did not produce the known zero pose.', zero.position);
        const yaw = K.forward([90, 0, 0, 0, 0, 0]);
        check(Math.hypot(zero.position.x - yaw.position.x,
            zero.position.y - yaw.position.y,
            zero.position.z - yaw.position.z) < 1e-9,
        'Base yaw changed the straight vertical tool position.');
        results.push({ test: 'Known FK poses' });

        for (const poseName of Object.keys(s.POSES)) {
            resetManual();
            s.applyPose(poseName);
            s.advanceFixed(14);
            s.updateReadouts();
            const error = s.robot.fk.error;
            check(error.position < 0.05 && error.orientation < 3,
                'FK and physical tool differ in ' + poseName + '.', error);
            results.push({
                test: poseName + ' tool pose',
                positionErrorMeters: error.position,
                orientationErrorDegrees: error.orientation
            });
        }

        resetManual();
        s.setDemo(true);
        let maxPosition = 0;
        let maxOrientation = 0;
        s.advanceFixed(600, function (tick) {
            if (tick % 24) {
                return;
            }
            s.updateReadouts();
            maxPosition = Math.max(maxPosition, s.robot.fk.error.position);
            maxOrientation = Math.max(maxOrientation, s.robot.fk.error.orientation);
            check(Number.isFinite(maxPosition) && Number.isFinite(maxOrientation),
                'FK comparison became non-finite.');
        });
        check(maxPosition < 0.08 && maxOrientation < 4,
            'FK soak error exceeded tolerance.', [maxPosition, maxOrientation]);
        results.push({
            test: 'Ten simulated minutes',
            maxPositionErrorMeters: maxPosition,
            maxOrientationErrorDegrees: maxOrientation
        });

        resetManual();
        toggle('fk-axes', false);
        toggle('trail', false);
        check(!s.robot.fk.axes.enabled && !s.robot.fk.trail.visible,
            'FK visualization toggles failed.');
        s.setPhysicsShapes(true);
        const initial = JSON.stringify(s.counts());
        const marker = s.robot.fk.marker;
        for (let index = 0; index < 10; index++) {
            s.resetSimulation();
            s.advanceFixed(0.1);
        }
        check(JSON.stringify(s.counts()) === initial &&
            marker !== s.robot.fk.marker, 'FK reset leaked or failed to rebuild.');
        check(document.getElementById('fk-axes').checked &&
            document.getElementById('trail').checked &&
            s.robot.fk.axes.enabled && s.robot.fk.trail.visible,
        'Reset did not restore FK visualization controls.');
        results.push({ test: 'Visualization toggles and ten resets' });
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
