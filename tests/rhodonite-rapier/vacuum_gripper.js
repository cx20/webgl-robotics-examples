export function runVacuumGripperTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (
                details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function runScenario(name, seconds) {
        s.scenario = name;
        s.resetSimulation();
        s.setDemo(true);
        // The cup holds the object with a force. No joint is made for it, so
        // the number of joints stays what it is, and the object can move on
        // the cup: `offset` is how far it gets from the middle of the cup.
        const joints = s.robot.jointEntities.length;
        let sawHold = false;
        let sameJoints = true;
        let offset = 0;
        let sawContact = false;
        s.advanceFixed(seconds, () => {
            sameJoints = sameJoints && s.robot.jointEntities.length === joints;
            if (s.robot.vacuum.attached) {
                sawHold = true;
                if (['LIFT', 'TRANSFER', 'DESCEND'].includes(s.task.state)) {
                    offset = Math.max(offset, s.getVacuumMetrics().lateral);
                }
            }
            sawContact ||= s.cupContact;
            return !s.task.active;
        });
        const metrics = s.getVacuumMetrics();
        const object = s.robot.vacuum.objectBody.getPosition();
        return {
            state: s.task.state,
            failure: s.task.lastFailure,
            elapsed: s.task.elapsed,
            object,
            bottom: s.bodyBottom(s.robot.vacuum.objectBody),
            speed: s.robot.vacuum.objectBody.rigidbody.linearVelocity.length(),
            contact: sawContact,
            sawHold,
            sameJoints,
            offset,
            hold: s.robot.vacuum.attached,
            metrics
        };
    }
    s.stopLoop();
    try {
        const normal = runScenario('normal', 30);
        const expectedForce =
            s.vacuumPressureKPa * 1000 *
            Math.PI * Math.pow(s.CUP_DIAMETER / 2, 2) *
            s.effectiveEfficiency;
        const distance = Math.hypot(
            normal.object.x - s.placeObjectPose.position.x,
            normal.object.z - s.placeObjectPose.position.z);
        check(
            normal.state === 'SUCCESS' &&
            normal.sawHold &&
            normal.sameJoints &&
            !normal.hold &&
            normal.offset < 0.01 &&
            distance < 0.02 &&
            Math.abs(normal.bottom - s.TRAY_HEIGHT) < 0.005 &&
            normal.speed < 0.02,
            'Normal vacuum placement did not release on the tray.',
            normal);
        check(
            Math.abs(expectedForce - normal.metrics.maxForce) < 0.01,
            'Suction force did not equal pressure times cup area and efficiency.');
        results.push({
            test: 'Vacuum grasp by a limited force',
            distance,
            force: normal.metrics.maxForce,
            elapsed: normal.elapsed
        });

        for (const [scenario, failure] of [
            ['low-pressure', 'Insufficient suction force'],
            ['heavy', 'Insufficient suction force'],
            ['leaky', 'Vacuum leak released the payload'],
            ['off-angle', 'No usable vacuum seal']
        ]) {
            const result = runScenario(scenario, 28);
            check(
                result.state === 'FAIL' &&
                result.failure === failure,
                scenario + ' did not fail through the suction check.',
                result);
            if (scenario === 'off-angle') {
                check(
                    result.contact,
                    'The off-angle cup never contacted the payload.');
            }
            results.push({
                test: scenario + ' failure',
                failure: result.failure,
                elapsed: result.elapsed
            });
        }


        // The vacuum takes hold only when the cup touches. Rapier reports a
        // contact up to 20 mm before, and the object jumped up to the cup.
        s.scenario = 'normal';
        s.resetSimulation();
        s.setDemo(false);
        document.getElementById('continuous').checked = false;
        const pick = s.RobotKinematics.forward(s.PICK_JOINTS);
        const hover = height => {
            const position = pick.position.clone();
            position.y += height;
            s.startLinearMove(
                { position, rotation: pick.rotation }, s.LINEAR_SPEED, false);
            s.advanceFixed(2.5);
        };
        const cupDistance = () => s.robot.vacuum.cupBody.collider.contactCollider(
            s.robot.vacuum.objectBody.collider, 0.2).distance;
        hover(0.1);
        hover(0.01);
        const hovering = cupDistance();
        const restingHeight = s.robot.vacuum.objectBody.getPosition().y;
        s.vacuumEnabled = true;
        s.advanceFixed(1);
        const pulled = s.robot.vacuum.objectBody.getPosition().y - restingHeight;
        check(
            hovering > 0.003 && hovering < 0.01 && !s.cupContact &&
            !s.robot.vacuum.attached && Math.abs(pulled) < 0.0005,
            'The vacuum took hold of an object that the cup does not touch.',
            { hovering, contact: s.cupContact, pulled });
        hover(0);
        check(
            s.cupContact && s.robot.vacuum.attached,
            'The vacuum did not take hold of the object at the cup.',
            { distance: cupDistance(), contact: s.cupContact });
        results.push({
            test: 'No hold without contact',
            cupDistanceMillimeters: hovering * 1000
        });

        // Nothing but that force holds the object: with the vacuum switched
        // off on the way, the object falls.
        s.scenario = 'normal';
        s.resetSimulation();
        s.setDemo(true);
        for (let index = 0; index < 400 && s.task.state !== 'TRANSFER'; index++) {
            s.advanceFixed(0.05);
        }
        s.advanceFixed(0.3);
        const carried = s.bodyBottom(s.robot.vacuum.objectBody);
        check(s.task.state === 'TRANSFER' && s.robot.vacuum.attached && carried > s.TRAY_HEIGHT + 0.15,
            'The object was not carried in the transfer.', [s.task.state, carried]);
        s.vacuumEnabled = false;
        s.advanceFixed(0.4);
        const fallen = carried - s.bodyBottom(s.robot.vacuum.objectBody);
        check(!s.robot.vacuum.attached && fallen > 0.15, 'The object did not fall without the vacuum.', fallen);
        results.push({ test: 'Vacuum off on the way', fallenMeters: fallen });

        s.scenario = 'normal';
        s.resetSimulation();
        s.setDemo(true);
        s.advanceFixed(8, () => s.task.state === 'TRANSFER');
        s.setDemo(false);
        s.advanceFixed(0.5);
        const held = s.robot.vacuum.attached;
        const elapsed = s.task.elapsed;
        s.advanceFixed(2);
        check(
            held &&
            s.robot.vacuum.attached &&
            s.task.elapsed === elapsed,
            'Pause released the payload or advanced time.');
        s.task.step();
        s.advanceFixed(s.TIME_STEP);
        check(
            s.task.elapsed > elapsed,
            'Step Task did not advance once.');
        results.push({ test: 'Pause and step while attached' });

        s.resetSimulation();
        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 20; index++) {
            s.resetSimulation();
        }
        check(
            JSON.stringify(s.counts()) === first,
            'Reset leaked a vacuum joint or render entity.',
            [first, s.counts()]);
        check(
            s.autoDemo &&
            !s.vacuumEnabled &&
            !s.robot.vacuum.attached &&
            document.getElementById('shapes').checked,
            'Reset did not restore vacuum defaults.');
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
