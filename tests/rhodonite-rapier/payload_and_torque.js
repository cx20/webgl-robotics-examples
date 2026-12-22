export function runPayloadAndTorqueTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined
                ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function resetManual() {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
        document.getElementById('continuous').checked = false;
    }

    s.stopLoop();
    try {
        resetManual();
        s.setPayload(2, true);
        const torque2 = s.robot.joints.map(s.calculatePayloadTorque);
        s.setPayload(5, true);
        const torque5 = s.robot.joints.map(s.calculatePayloadTorque);
        check(torque5.every(function (value, index) {
            return Math.abs(value - torque2[index] * 2.5) < 1e-5;
        }) && Math.abs(s.robot.payload.body.mass() - 5) < 1e-5,
        'Physical payload mass or torque estimate is not linear.',
        [torque2, torque5, s.robot.payload.body.mass()]);
        s.world.gravity = { x: 0, y: 0, z: 0 };
        check(s.robot.joints.every(function (joint) {
            return s.calculatePayloadTorque(joint) === 0;
        }), 'Gravity OFF did not remove payload torque.');
        s.setPayload(5, false);
        check(s.robot.payload.body.mass() < 0.0011 &&
            !s.robot.payload.mesh.getSceneGraph().isVisible,
        'Payload OFF retained physical or visual presence.');
        results.push({ test: 'Mass, gravity and payload ON / OFF' });

        resetManual();
        s.setPayload(5, true);
        s.updateReadouts();
        check(s.robot.joints.some(function (joint) {
            return joint.torqueUse > 1;
        }), 'Loaded pose did not expose motor saturation.');
        s.applyPose('lift');
        s.advanceFixed(14);
        check(s.robot.joints.some(function (joint) {
            return Math.abs(
                s.getJointAngle(joint) - joint.target) > 8;
        }), 'Five-kilogram payload unexpectedly reached every target.',
        s.robot.joints.map(function (joint) {
            return Math.abs(s.getJointAngle(joint) - joint.target);
        }));

        // The arm and the payload together are what a motor has to hold. The
        // other motors are made strong, and one gets a limit a little above
        // or below the total that the page shows.
        [
            { joint: 1, pose: 'ready', mass: 5 },
            { joint: 2, pose: 'lift', mass: 5 },
            { joint: 4, pose: 'home', mass: 2 }
        ].forEach(function (entry) {
            const joint = function () { return s.robot.joints[entry.joint]; };
            const cap = function (target, torque) {
                target.torque = torque;
                target.joint.setMotorMaxForce(target.torque);
            };
            const movement = function (factor) {
                resetManual();
                s.robot.joints.forEach(function (target) { cap(target, 1000); });
                s.setPayload(entry.mass, entry.mass > 0);
                s.applyPose(entry.pose);
                s.advanceFixed(6);
                s.updateReadouts();
                const start = s.getJointAngle(joint());
                const total = Math.abs(joint().armTorque + joint().payloadTorque);
                const parts = document.getElementById(joint().spec.name + '-parts').textContent;
                const load = document.getElementById(joint().spec.name + '-load').textContent;
                check(parts.split(' / ').length === 2 && load.startsWith(total.toFixed(1) + ' N m / '),
                    'The panel does not show the parts and the total: ' + parts + ', ' + load);
                check(Math.abs(s.robot.joints[0].armTorque + s.robot.joints[0].payloadTorque) < 0.01,
                    'The vertical base joint shows a gravity torque.');
                cap(joint(), factor * total);
                s.advanceFixed(1.5);
                return { total: total, arm: joint().armTorque, degrees: Math.abs(s.getJointAngle(joint()) - start) };
            };
            const held = movement(1.05);
            const lost = movement(0.93);
            check(held.degrees < 1 && lost.degrees > 1,
                'The total torque is not what the motor has to hold: ' +
                JSON.stringify([entry, held, lost]));
            results.push({
                test: 'Holding torque ' + joint().spec.name + ' ' + entry.pose + ' ' + entry.mass + ' kg',
                totalNewtonMeters: held.total,
                movedAboveDegrees: held.degrees,
                movedBelowDegrees: lost.degrees
            });
        });
        // In the Ready pose the arm pulls the shoulder against the payload.
        resetManual();
        s.setPayload(5, true);
        s.applyPose('ready');
        s.robot.joints.forEach(function (target) { target.torque = 1000; target.joint.setMotorMaxForce(target.torque); });
        s.advanceFixed(6);
        s.updateReadouts();
        {
            const shoulder = s.robot.joints[1];
            check(shoulder.armTorque < -10 && shoulder.payloadTorque > 30 &&
                Math.abs(shoulder.torqueUse * 1000 - (shoulder.armTorque + shoulder.payloadTorque)) < 1e-6,
                'The torques of the arm and the payload were not added with their signs: ' +
                JSON.stringify([shoulder.armTorque, shoulder.payloadTorque, shoulder.torqueUse]));
            results.push({ test: 'Arm against payload', armNewtonMeters: shoulder.armTorque,
                payloadNewtonMeters: shoulder.payloadTorque });
        }

        resetManual();
        s.setPayload(0.5, true);
        s.applyPose('home');
        s.advanceFixed(10);
        const normalError = s.robot.fk.error.position;
        s.robot.joints[1].torque = 0.1;
        s.robot.joints[1].joint.setMotorMaxForce(0.1);
        s.advanceFixed(3);
        check(normalError < 0.01 &&
            s.robot.fk.error.position > normalError + 0.03,
        'Reducing the motor torque cap did not affect physical tracking.',
        [normalError, s.robot.fk.error.position]);
        results.push({ test: 'Physical motor saturation and torque cap' });

        resetManual();
        s.setDemo(true);
        const seen = new Set();
        let maxPosition = 0;
        let maxSpeed = 0;
        let maxLimit = 0;
        s.advanceFixed(120, function (tick) {
            if (tick % 24) return;
            seen.add(s.payloadMass);
            for (const body of s.robot.bodies) {
                const position = body.body.translation();
                const velocity = body.body.angvel();
                const distance = Math.hypot(
                    position.x, position.y, position.z);
                const speed = Math.hypot(
                    velocity.x, velocity.y, velocity.z);
                check(Number.isFinite(distance) &&
                    Number.isFinite(speed),
                'Payload body became non-finite.');
                maxPosition = Math.max(maxPosition, distance);
                maxSpeed = Math.max(maxSpeed, speed);
            }
            for (const joint of s.robot.joints) {
                const angle = s.getJointAngle(joint);
                maxLimit = Math.max(maxLimit,
                    joint.spec.min - angle,
                    angle - joint.spec.max, 0);
            }
        });
        check([0, 2, 5, 10].every(function (mass) {
            return seen.has(mass);
        }), 'Payload Auto Demo did not visit every mass stage.',
        [...seen]);
        check(maxLimit < 6 && maxPosition < 8 && maxSpeed < 60,
            'Payload overload simulation diverged.',
            [maxLimit, maxPosition, maxSpeed]);
        results.push({
            test: 'Payload Auto Demo stability',
            seenMasses: [...seen],
            maxPositionMeters: maxPosition,
            maxAngularSpeed: maxSpeed,
            maxLimitOvershootDegrees: maxLimit
        });

        resetManual();
        s.setPayload(2, true);
        s.setPhysicsShapes(true);
        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 10; index++) {
            s.resetSimulation();
            s.advanceFixed(0.1);
        }
        check(JSON.stringify(s.counts()) === first,
            'Payload reset leaked Rhodonite or Rapier objects.',
            [first, s.counts()]);
        check(s.autoDemo && s.payloadEnabled && s.payloadMass === 2 &&
            Math.abs(s.robot.payload.body.mass() - 2) < 1e-5 &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked,
        'Reset did not restore payload defaults.');
        results.push({ test: 'Ten resets' });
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
