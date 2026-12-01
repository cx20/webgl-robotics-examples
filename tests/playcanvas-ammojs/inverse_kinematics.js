import * as pc from 'playcanvas';

export function runInverseKinematicsTests() {
    const s = window.sample;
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
        document.getElementById('continuous').checked = false;
    }
    s.stopLoop();
    try {
        for (const poseName of Object.keys(s.POSES)) {
            const target = s.RobotKinematics.forward(s.POSES[poseName]);
            const result = s.InverseKinematics.solve(
                s.JOINT_SPECS.map(function (spec) { return spec.home; }),
                target, s.JOINT_SPECS, { maxIterations: 140, maxStepDegrees: 5 });
            check(result.converged && result.positionError < 0.005 &&
                result.orientationError < 0.3 && result.withinLimits,
            'IK could not reconstruct ' + poseName + '.', result);
        }
        const unreachable = s.InverseKinematics.solve(
            s.POSES.home,
            { position: { x: 8, y: 8, z: 8 }, rotation: { x: 0, y: 0, z: 0, w: 1 } },
            s.JOINT_SPECS, { maxIterations: 120 });
        check(!unreachable.converged && unreachable.withinLimits &&
            unreachable.positionError > 1 && unreachable.angles.every(Number.isFinite),
        'Unreachable target did not remain finite and bounded.', unreachable);
        results.push({ test: 'Reachable and unreachable solver targets' });

        for (const poseName of Object.keys(s.POSES)) {
            resetManual();
            s.applyPose(poseName);
            s.advanceFixed(14);
            s.updateReadouts();
            check(s.ikResult.converged && s.robot.fk.error.position < 0.08 &&
                s.robot.fk.error.orientation < 4,
            'Physical arm did not track ' + poseName + '.', s.robot.fk.error);
        }
        results.push({ test: 'Four physical IK poses' });

        resetManual();
        s.setTargetFromAngles([-30, -40, 90, 0, 40, 0]);
        const result = s.solveTarget(true);
        s.advanceFixed(14);
        check(result.converged && s.robot.fk.error.position < 0.08,
            'Manual target fields were not reached.', s.robot.fk.error);
        const before = s.robot.fk.error.position;
        const torque = document.getElementById('J3-torque');
        torque.value = 0;
        torque.dispatchEvent(new Event('input', { bubbles: true }));
        s.advanceFixed(2);
        check(s.robot.fk.error.position > before + 0.01,
            'Zero Hinge torque did not release the physical joint.',
            [before, s.robot.fk.error.position]);
        results.push({ test: 'Torque-limited physical tracking' });

        resetManual();
        s.setDemo(true);
        let maxPosition = 0;
        let maxOrientation = 0;
        let unconverged = 0;
        s.advanceFixed(120, function () {
            if (s.demoTracing && !s.ikResult.converged) {
                unconverged++;
            }
            if (s.demoTracing) {
                s.updateReadouts();
                maxPosition = Math.max(maxPosition, s.robot.fk.error.position);
                maxOrientation = Math.max(maxOrientation, s.robot.fk.error.orientation);
            }
        });
        check(maxPosition < 0.05 && maxOrientation < 3 && unconverged === 0,
            'Continuous IK demo drifted or failed.', [maxPosition, maxOrientation, unconverged]);
        results.push({ test: 'Continuous Auto Demo', maxPositionErrorMeters: maxPosition,
            maxOrientationErrorDegrees: maxOrientation });

        resetManual();
        toggle('target-axes', false);
        toggle('trail', false);
        const counts = JSON.stringify(s.counts());
        for (let index = 0; index < 10; index++) {
            s.resetSimulation();
            s.advanceFixed(0.1);
        }
        check(JSON.stringify(s.counts()) === counts, 'IK reset leaked physics or renders.');
        check(document.getElementById('target-axes').checked &&
            document.getElementById('trail').checked &&
            document.getElementById('continuous').checked,
        'Reset did not restore IK controls.');
        results.push({ test: 'IK visual controls and ten resets' });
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
