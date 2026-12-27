export function runParallelGripperTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (
                details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function reset() {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
        s.gripperOpening = s.GRIPPER_MIN_OPENING;
        s.gripForce = 35;
        s.fingerFriction = 1;
        s.objectMass = 1;
        s.syncGripperControls();
    }
    // How deep the fingers are in the object.
    function fingerSink() {
        return Math.max(...s.robot.gripper.fingers.map(finger => {
            const near = finger.body.collider.contactCollider(
                s.robot.gripper.objectBody.collider, 0);
            return near ? -near.distance : 0;
        }));
    }
    // Puts the object down at another place, in metres and radians. It is away
    // for two steps, so that no old contact stays.
    function moveObject(dx, dz, turn) {
        const body = s.robot.gripper.objectBody;
        const p = body.getPosition();
        const q = body.getRotation();
        const sin = Math.sin(turn / 2);
        const cos = Math.cos(turn / 2);
        const rotation = {
            x: cos * q.x + sin * q.z,
            y: cos * q.y + sin * q.w,
            z: cos * q.z - sin * q.x,
            w: cos * q.w - sin * q.y
        };
        const rest = { x: 0, y: 0, z: 0 };
        body.rigidbody.teleport({ x: p.x + dx, y: p.y + 1, z: p.z + dz }, rotation);
        s.advanceFixed(2 * s.TIME_STEP);
        body.rigidbody.linearVelocity = rest;
        body.rigidbody.angularVelocity = rest;
        body.rigidbody.teleport({ x: p.x + dx, y: p.y + 0.0005, z: p.z + dz }, rotation);
    }
    function objectTilt() {
        const q = s.robot.gripper.objectBody.getRotation();
        return Math.acos(Math.min(1, Math.abs(1 - 2 * (q.x * q.x + q.z * q.z)))) / s.DEG;
    }
    s.stopLoop();
    try {
        const imports = JSON.parse(document.querySelector(
            'script[type="importmap"]').textContent).imports;
        check(
            imports.rhodonite.includes(
                'rhodonite@' + s.RHODONITE_VERSION + '/') &&
            imports.rapier3d.includes(
                'rapier3d-compat@' + s.RAPIER_VERSION + '/'),
            'The renderer and physics versions are not pinned.',
            imports);
        results.push({
            test: 'Pinned Rhodonite and Rapier',
            rhodonite: s.RHODONITE_VERSION,
            rapier: s.RAPIER_VERSION
        });

        reset();
        const object = s.robot.gripper.objectBody;
        const velocity = { x: 1, y: 2, z: 3 };
        object.rigidbody.linearVelocity = velocity;
        object.rigidbody.angularVelocity = velocity;
        object.rigidbody.applyForce(1, 2, 3);
        const linear = object.body.linvel();
        const angular = object.body.angvel();
        const force = object.body.userForce();
        check(
            linear.x === 1 && linear.y === 2 && linear.z === -3 &&
            angular.x === -1 && angular.y === -2 && angular.z === 3 &&
            force.x === 1 && force.y === 2 && force.z === -3 &&
            object.rigidbody.linearVelocity.z === 3 &&
            object.rigidbody.angularVelocity.y === 2,
            'Task forces and velocities were not reflected at the Rapier boundary.');
        results.push({ test: 'Linear and angular gripper coordinates' });

        reset();
        s.gripperOpening = s.GRIPPER_MAX_OPENING;
        s.syncGripperControls();
        s.advanceFixed(3);
        const offsets = s.fingerOffsets();
        check(
            s.robot.gripper.fingers.every(finger =>
                finger.slider.joint.type() ===
                    s.RAPIER.JointType.Prismatic) &&
            s.getGripperOpening() > s.GRIPPER_MAX_OPENING - 0.005,
            'The fingers did not use physical prismatic motor joints.');
        check(
            Math.abs(offsets[0] + offsets[1]) < 0.006,
            'The motorized fingers are not symmetric.',
            offsets);
        results.push({
            test: 'Physical symmetric prismatic fingers',
            opening: s.getGripperOpening()
        });

        reset();
        s.advanceFixed(3);
        check(
            s.robot.gripper.fingers.every(finger => finger.contact) &&
            s.graspState === 'GRASPED',
            'The contact/friction grip did not close.',
            { contacts: s.robot.gripper.fingers.map(f => f.contact),
                state: s.graspState });
        let sink = fingerSink();
        s.gripForce = 60;
        s.syncGripperControls();
        s.startLinearMove(
            s.RobotKinematics.forward(s.LIFT_JOINTS),
            s.LINEAR_SPEED,
            false);
        s.advanceFixed(8, index => {
            if (index % 24 === 0) sink = Math.max(sink, fingerSink());
        });
        check(sink < 0.002, 'The fingers sink into the object.', sink);
        const restHeight = s.PEDESTAL_HEIGHT + s.OBJECT_HEIGHT / 2;
        check(
            s.robot.gripper.objectBody.getPosition().y >
                restHeight + 0.08 &&
            s.graspState === 'GRASPED',
            'The physical object was not lifted by contact friction.',
            { height: s.robot.gripper.objectBody.getPosition().y,
                slip: s.robot.gripper.slipDistance,
                state: s.graspState });
        results.push({
            test: 'Contact friction lift',
            slip: s.robot.gripper.slipDistance,
            fingerSinkMillimeters: sink * 1000
        });

        // The gripper takes an object that stands off its middle and holds it
        // upright. With stiff contacts alone one finger sank 18 mm into it and
        // tilted it by 4 degrees.
        reset();
        s.gripperOpening = s.GRIPPER_MAX_OPENING;
        s.advanceFixed(1.9);
        moveObject(0.02, 0.01, 0);
        s.advanceFixed(0.3);
        s.gripperOpening = s.GRIPPER_MIN_OPENING;
        s.advanceFixed(2.4);
        check(
            s.graspState === 'GRASPED' && fingerSink() < 0.002 &&
            objectTilt() < 1,
            'An object off the middle is not held upright.',
            { state: s.graspState, sink: fingerSink(), tilt: objectTilt() });
        results.push({
            test: 'Object off the middle',
            fingerSinkMillimeters: fingerSink() * 1000,
            tiltDegrees: objectTilt()
        });

        reset();
        s.advanceFixed(3);
        s.gripForce = 0;
        s.syncGripperControls();
        s.advanceFixed(3);
        check(
            ['SLIPPING', 'DROPPED'].includes(s.graspState),
            'Removing finger force did not release the object.',
            s.graspState);
        results.push({
            test: 'Force-limited failure',
            state: s.graspState
        });

        // A finger has contact only when it is at the object. Rapier reports a
        // contact 20 mm before and keeps it for some 50 mm.
        reset();
        s.advanceFixed(1);
        s.gripperOpening = s.GRIPPER_MAX_OPENING;
        let farthest = 0;
        let nearest = Infinity;
        const watch = function () {
            for (const finger of s.robot.gripper.fingers) {
                const near = finger.body.collider.contactCollider(s.robot.gripper.objectBody.collider, 0.2);
                const distance = near ? near.distance : 0.2;
                if (finger.contact) farthest = Math.max(farthest, distance);
                else nearest = Math.min(nearest, distance);
            }
        };
        s.advanceFixed(2, watch);
        const opened = s.robot.gripper.fingers.every(finger => !finger.contact);
        s.gripperOpening = s.GRIPPER_MIN_OPENING;
        s.advanceFixed(2, watch);
        check(
            opened && s.robot.gripper.fingers.every(finger => finger.contact) &&
            farthest < 0.005 && nearest > -0.003,
            'A finger away from the object has contact, or one at it has none.',
            { opened, farthest, nearest });
        results.push({
            test: 'Finger contacts',
            farthestContactMillimeters: farthest * 1000
        });

        s.resetSimulation();
        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 20; index++) {
            reset();
            s.advanceFixed(0.05);
        }
        s.resetSimulation();
        check(
            JSON.stringify(s.counts()) === first,
            'Reset leaked Rhodonite entities or Rapier objects.',
            [first, s.counts()]);
        check(
            s.autoDemo &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            s.gripForce === 35 &&
            s.objectMass === 1,
            'Reset did not restore defaults.');
        results.push({ test: 'Twenty clean resets', counts: s.counts() });

        check(
            document.getElementById('status').textContent.startsWith(
                s.renderer),
            'The status does not identify the active renderer.');
        results.push({ test: 'Graphics renderer', renderer: s.renderer });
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
