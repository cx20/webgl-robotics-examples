export function runPickAndPlaceTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (
                details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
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
    function runScenario(name, seconds) {
        s.scenario = name;
        s.resetSimulation();
        s.setDemo(true);
        let maximumSlip = 0;
        let minimumClearance = Infinity;
        let minimumGripperClearance = Infinity;
        let farthestContact = 0;
        let sink = 0;
        s.advanceFixed(seconds, () => {
            for (const finger of s.robot.gripper.fingers) {
                if (!finger.contact) continue;
                const near = finger.body.collider.contactCollider(
                    s.robot.gripper.objectBody.collider, 0.2);
                farthestContact = Math.max(
                    farthestContact, near ? near.distance : 0.2);
                if (near) sink = Math.max(sink, -near.distance);
            }
            maximumSlip = Math.max(
                maximumSlip, s.robot.gripper.slipDistance);
            if ([
                'DESCEND_AND_PLACE',
                'RELEASE',
                'RETREAT',
                'SUCCESS'
            ].includes(s.task.state)) {
                for (const body of [s.robot.gripper.palm]
                    .concat(s.robot.gripper.fingers.map(
                        finger => finger.body))) {
                    minimumGripperClearance = Math.min(
                        minimumGripperClearance,
                        s.bodyBottom(body) - s.TRAY_HEIGHT);
                }
            }
            minimumClearance = Math.min(
                minimumClearance,
                s.bodyBottom(s.robot.gripper.objectBody) -
                    s.TRAY_HEIGHT);
            return !s.task.active;
        });
        // A failure is reported when the first finger has lost the object.
        if (s.task.state === 'FAIL') s.advanceFixed(0.2);
        const object = s.robot.gripper.objectBody.getPosition();
        return {
            state: s.task.state,
            failure: s.task.lastFailure,
            elapsed: s.task.elapsed,
            object,
            objectBottom: s.bodyBottom(s.robot.gripper.objectBody),
            speed: Math.hypot(
                ...Object.values(s.bodyVelocity(
                    s.robot.gripper.objectBody))),
            contacts: s.robot.gripper.fingers.map(
                finger => finger.contact),
            maximumSlip,
            farthestContact,
            sink,
            minimumClearance,
            minimumGripperClearance
        };
    }
    s.stopLoop();
    try {
        for (const pose of [
            s.PICK_JOINTS,
            s.CARRY_PICK_JOINTS,
            s.CARRY_PLACE_JOINTS,
            s.PRE_PLACE_JOINTS,
            s.PLACE_JOINTS
        ]) {
            const forward = s.RobotKinematics.forward(pose);
            check(
                forward.position.y > s.TRAY_HEIGHT &&
                Math.abs(Math.hypot(
                    forward.position.x,
                    forward.position.z) - s.TASK_RADIUS) < 1e-6,
                'A task pose left the intended workspace.',
                pose);
        }
        results.push({ test: 'Task poses inside workspace' });

        const normal = runScenario('normal', 30);
        const place = s.placeObjectPose.position;
        const distance = Math.hypot(
            normal.object.x - place.x,
            normal.object.z - place.z);
        check(
            normal.state === 'SUCCESS' &&
            normal.objectBottom >= s.TRAY_HEIGHT - 0.005 &&
            distance < 0.01 &&
            normal.speed < 0.02 &&
            normal.contacts.every(contact => !contact),
            'The normal task did not leave the object on the tray.',
            normal);
        check(
            normal.minimumGripperClearance > 0.015 &&
            normal.maximumSlip < 0.02,
            'The gripper penetrated the tray or slipped excessively.',
            normal);
        // Rapier reports a contact 20 mm before two bodies touch and keeps it
        // for some 50 mm. The fingers count only what they touch.
        check(
            normal.farthestContact < 0.005,
            'A finger away from the object has contact.',
            normal.farthestContact);
        check(normal.sink < 0.002,
            'The fingers sink into the object.', normal.sink);
        results.push({
            test: 'Normal physical pick and place',
            farthestContactMillimeters: normal.farthestContact * 1000,
            fingerSinkMillimeters: normal.sink * 1000,
            elapsed: normal.elapsed,
            distance,
            clearance: normal.minimumGripperClearance,
            slip: normal.maximumSlip
        });

        // The fingers open above a moved object and do not push it before they
        // touch it. One that passed a turned object at 6 mm tilted it by 4
        // degrees, and with stiff contacts alone the task then failed.
        s.scenario = 'normal';
        document.getElementById('pick-centre').click();
        document.getElementById('pick-pad').dispatchEvent(
            new KeyboardEvent('keydown', { key: 'ArrowRight' }));
        moveObject(0.008, 0.008, 8 * s.DEG);
        let tilt = 0;
        s.advanceFixed(1, () => {
            tilt = Math.max(tilt, objectTilt());
        });
        check(tilt < 0.5 && s.robot.gripper.fingers.every(finger => !finger.contact),
            'A finger that opens pushes the object without a touch.', tilt);
        results.push({ test: 'Fingers pass the object', tiltDegrees: tilt });
        document.getElementById('pick-centre').click();

        // The fingers close on the object and hold it while it stands. Nothing
        // works out from the force that it is too little: the arm lifts, the
        // object slips out between the fingers and stays behind.
        for (const entry of [['low-force', 'Grip force was too low'], ['heavy', 'Object slipped during lift']]) {
            const name = entry[0];
            const result = runScenario(name, 12);
            check(
                result.state === 'FAIL' &&
                result.failure === entry[1] && result.elapsed > 2 &&
                result.contacts.every(contact => !contact) &&
                result.objectBottom < 0.805 && result.speed < 0.05,
                name + ' did not lose the object in the lift.',
                result);
            results.push({
                test: name + ' failure',
                failure: result.failure,
                objectBottom: result.objectBottom,
                elapsed: result.elapsed
            });
        }

        s.scenario = 'normal';
        s.resetSimulation();
        s.setDemo(true);
        s.advanceFixed(8, () => s.task.state === 'TRANSFER');
        s.setDemo(false);
        const elapsed = s.task.elapsed;
        s.advanceFixed(2);
        const command = s.commandAngles();
        s.advanceFixed(1);
        check(
            s.task.paused &&
            s.task.elapsed === elapsed &&
            Math.max(...command.map((value, index) =>
                Math.abs(value - s.commandAngles()[index]))) < 0.001,
            'Pause did not freeze the task command.');
        s.task.step();
        s.advanceFixed(s.TIME_STEP);
        check(
            s.task.elapsed > elapsed,
            'Step Task did not advance once.');
        results.push({ test: 'Pause and one-step task' });

        s.resetSimulation();
        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 20; index++) {
            s.resetSimulation();
        }
        check(
            JSON.stringify(s.counts()) === first,
            'Reset leaked scene resources.',
            [first, s.counts()]);
        check(
            s.task.state === 'HOME' &&
            s.autoDemo &&
            document.getElementById('demo').checked,
            'Reset did not restore task defaults.');
        results.push({ test: 'Twenty clean resets', counts: s.counts() });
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
        s.scenario = 'normal';
        s.resetSimulation();
        s.startLoop();
    }
}
