// Run from the Rhodonite + Rapier Delta Robot sample's browser console.
export function runDeltaRobotTests() {
    const s = window.sample;
    const k = s.DeltaKinematics;
    const t = s.DeltaTrajectory;
    const results = [];
    function check(condition, message, detail) {
        if (!condition) throw new Error(message +
            (detail === undefined ? '' : ' ' + JSON.stringify(detail)));
    }
    function distance(a, b) {
        return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
    }
    function reset() {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
    }
    s.stopLoop();
    try {
        const imports = JSON.parse(
            document.querySelector('script[type="importmap"]').textContent).imports;
        check(imports.rhodonite.includes('rhodonite@' +
            s.RHODONITE_VERSION + '/') &&
            imports.rapier3d.includes('rapier3d-compat@' +
            s.RAPIER_VERSION + '/'),
        'Rhodonite and Rapier versions are not pinned.', imports);
        results.push({
            test: 'Pinned graphics and physics versions',
            rhodonite: s.RHODONITE_VERSION,
            rapier: s.RAPIER_VERSION
        });

        const home = k.forward(s.HOME_ANGLES);
        const roundTrip = k.inverse(home.position);
        check(home.valid && roundTrip.reachable &&
            roundTrip.positionError < 0.001 &&
            roundTrip.angles.every(function (angle, index) {
                return Math.abs(angle - s.HOME_ANGLES[index]) < 0.001;
            }), 'Delta IK/FK home round trip failed.');
        const offset = home.position.clone().add(
            new k.Vec3(0.08, 0, -0.08));
        const offsetIK = k.inverse(offset);
        check(offsetIK.reachable && offsetIK.positionError < 0.001,
            'Delta offset IK/FK round trip failed.', offsetIK);
        results.push({
            test: 'Delta analytic IK/FK',
            offsetError: offsetIK.positionError
        });

        for (const name of ['CIRCLE', 'POLYGON', 'Z_SWEEP', 'PAYLOAD']) {
            let maximumSpeed = 0;
            const duration = t.duration(name);
            for (let time = 0; time < duration; time += s.TIME_STEP) {
                maximumSpeed = Math.max(maximumSpeed, distance(
                    t.position(name, k.homePosition, time),
                    t.position(name, k.homePosition,
                        time + s.TIME_STEP)) / s.TIME_STEP);
            }
            check(maximumSpeed < 0.25 &&
                k.inverse(t.position(name, k.homePosition,
                    duration / 3)).reachable,
            'A Delta trajectory is not smooth and reachable.', name);
        }
        results.push({ test: 'Smooth reachable trajectories', passed: true });

        reset();
        s.targetPosition.copy(offset);
        const solved = s.solveTarget(true);
        let maximumConstraintError = 0;
        s.advanceFixed(6, function () {
            maximumConstraintError = Math.max(
                maximumConstraintError, s.constraintError());
        });
        const finalError = distance(
            offset, s.robot.platform.getPosition());
        const nativeZ = s.robot.platform.body.translation().z;
        check(Math.abs(nativeZ + offset.z) < 0.025 &&
            Math.abs(s.robot.physical.position.z - nativeZ) < 1e-5 &&
            Math.abs(s.robot.targetMarker.position.z + offset.z) < 1e-5 &&
            Math.abs(s.robot.ideal.position.z + offset.z) < 0.001,
        'Platform, goal and IK markers do not reflect the commanded Z.', { offset, nativeZ });
        check(solved.reachable && finalError < 0.025 &&
            maximumConstraintError < 0.055,
        'The closed Delta chains did not track a physical target.', {
            solved, finalError, maximumConstraintError
        });
        check(s.robot.rods.length === 6 &&
            s.counts().bodies === 12 &&
            s.counts().joints === 16,
        'Closed-chain body or joint counts changed.', s.counts());
        results.push({
            test: 'Physical closed-chain tracking',
            finalPositionError: finalError,
            maximumConstraintError
        });

        s.resetSimulation();
        s.setDemo(true);
        let demoError = 0;
        s.advanceFixed(65, function () {
            demoError = Math.max(demoError,
                distance(s.commandPosition,
                    s.robot.platform.getPosition()));
            return s.task.active;
        });
        check(s.task.state === 'SUCCESS' &&
            demoError < 0.065,
        'The Delta task sequence did not finish cleanly.', {
            state: s.task.state,
            failure: s.task.lastFailure,
            demoError
        });
        results.push({
            test: 'Auto Demo sequence',
            elapsed: s.task.elapsed,
            maximumError: demoError
        });

        s.resetSimulation();
        s.advanceFixed(3);
        s.robot.joints.forEach(function (joint) {
            joint.torque = 0;
            joint.joint.setMotorMaxForce(0);
        });
        s.advanceFixed(5);
        check(s.task.state === 'FAIL' &&
            s.task.lastFailure === 'Platform lost the commanded path',
        'A zero-torque failure was not detected.', {
            state: s.task.state,
            failure: s.task.lastFailure
        });
        results.push({ test: 'Torque-loss failure', passed: true });

        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 5; index++) reset();
        s.resetSimulation();
        check(JSON.stringify(s.counts()) === first,
            'Delta reset leaked Rhodonite or Rapier objects.',
            [first, s.counts()]);
        check(s.task.state === 'HOME' &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            document.getElementById('status').textContent.startsWith(
                s.renderer),
        'Delta defaults or renderer status are incorrect.');
        results.push({
            test: 'Reset cleanup and renderer',
            counts: JSON.parse(first),
            renderer: s.renderer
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
