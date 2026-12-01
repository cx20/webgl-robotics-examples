export function runInverseKinematicsTests() {
    const s = window.sample;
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
        document.getElementById('continuous').checked = false;
    }

    s.stopLoop();
    try {
        for (const pose of Object.keys(s.POSES)) {
            const target = s.RobotKinematics.forward(s.POSES[pose]);
            const solved = s.InverseKinematics.solve(
                s.JOINT_SPECS.map(function (spec) { return spec.home; }),
                target, s.JOINT_SPECS,
                { maxIterations: 140, maxStepDegrees: 5 });
            check(solved.converged &&
                solved.positionError < 0.005 &&
                solved.orientationError < 0.3 &&
                solved.withinLimits,
            'IK could not reconstruct ' + pose + '.', solved);
        }
        const unreachable = s.InverseKinematics.solve(
            s.POSES.home,
            {
                position: { x: 8, y: 8, z: 8 },
                rotation: { x: 0, y: 0, z: 0, w: 1 }
            },
            s.JOINT_SPECS, { maxIterations: 120 });
        check(!unreachable.converged && unreachable.withinLimits &&
            unreachable.positionError > 1 &&
            unreachable.angles.every(Number.isFinite),
        'Unreachable IK target was not finite and bounded.', unreachable);
        results.push({ test: 'Reachable and unreachable solver targets' });

        for (const pose of Object.keys(s.POSES)) {
            resetManual();
            s.applyPose(pose);
            s.advanceFixed(14);
            s.updateReadouts();
            check(s.ikResult.converged &&
                s.robot.fk.error.position < 0.01 &&
                s.robot.fk.error.orientation < 0.5,
            'Physical arm did not track pose ' + pose + '.',
            s.robot.fk.error);
        }
        results.push({ test: 'Four physical IK poses' });

        resetManual();
        s.setTargetFromAngles([-30, -40, 90, 0, 40, 0]);
        s.solveTarget(true);
        s.advanceFixed(14);
        const before = s.robot.fk.error.position;
        const torque = document.getElementById('J3-torque');
        torque.value = 0;
        torque.dispatchEvent(new Event('input', { bubbles: true }));
        s.advanceFixed(2);
        check(before < 0.01 &&
            s.robot.fk.error.position > before + 0.01,
        'Zero torque did not release the physical revolute joint.',
        [before, s.robot.fk.error.position]);
        results.push({ test: 'Manual target and torque cap' });

        resetManual();
        s.setDemo(true);
        let maxPosition = 0;
        let maxOrientation = 0;
        let unconverged = 0;
        s.advanceFixed(120, function () {
            if (s.demoTracing) {
                if (!s.ikResult.converged) unconverged++;
                s.updateReadouts();
                maxPosition = Math.max(
                    maxPosition, s.robot.fk.error.position);
                maxOrientation = Math.max(
                    maxOrientation, s.robot.fk.error.orientation);
            }
        });
        check(unconverged === 0 &&
            maxPosition < 0.02 && maxOrientation < 1,
        'Continuous IK Auto Demo drifted.',
        [unconverged, maxPosition, maxOrientation]);
        results.push({
            test: 'Continuous tracking',
            maxPositionErrorMeters: maxPosition,
            maxOrientationErrorDegrees: maxOrientation
        });

        resetManual();
        toggle('target-axes', false);
        toggle('trail', false);
        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 10; index++) {
            s.resetSimulation();
            s.advanceFixed(0.1);
        }
        check(JSON.stringify(s.counts()) === first,
            'IK reset leaked physics or render objects.',
            [first, s.counts()]);
        check(document.getElementById('target-axes').checked &&
            document.getElementById('trail').checked &&
            document.getElementById('continuous').checked,
        'Reset did not restore IK controls.');
        results.push({ test: 'Visualization and ten resets' });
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
