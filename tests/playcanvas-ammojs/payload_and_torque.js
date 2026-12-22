import * as pc from 'playcanvas';

export function runPayloadAndTorqueTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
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
        }) && Math.abs(s.robot.payload.rigidbody.mass - 5) < 1e-6,
        'Physical payload mass or torque estimate is not linear.', [torque2, torque5]);
        s.app.systems.rigidbody.gravity.set(0, 0, 0);
        check(s.robot.joints.every(function (joint) {
            return s.calculatePayloadTorque(joint) === 0;
        }), 'Gravity OFF did not remove payload torque.');
        s.setPayload(5, false);
        check(s.robot.payload.rigidbody.mass <= 0.0011 &&
            s.robot.payload.rigidbody.gravityScale === 0 &&
            !s.robot.payload.render.enabled,
        'Payload OFF retained effective mass or visual presence.');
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
            return Math.abs(s.getJointAngle(joint) - joint.target) > 8;
        }), '5 kg payload unexpectedly reached every target without sag.',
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
                target.entity.joint.maxMotorForce = target.torque;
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
        s.robot.joints.forEach(function (target) { target.torque = 1000; target.entity.joint.maxMotorForce = target.torque; });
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
        s.robot.joints[1].entity.joint.maxMotorForce = 0.1;
        s.advanceFixed(3);
        check(normalError < 0.1 &&
            s.robot.fk.error.position > normalError + 0.03,
        'Reducing actuator torque did not change physical tracking.',
        [normalError, s.robot.fk.error.position]);
        results.push({ test: 'Physical motor saturation and torque cap' });

        resetManual();
        s.setDemo(true);
        const seen = new Set();
        let maxPosition = 0;
        let maxSpeed = 0;
        let maxLimit = 0;
        s.advanceFixed(120, function (tick) {
            if (tick % 24) {
                return;
            }
            seen.add(s.payloadMass);
            s.robot.bodies.forEach(function (body) {
                if (body === s.robot.bodies[0]) {
                    return;
                }
                const distance = body.getPosition().length();
                const speed = body.rigidbody.angularVelocity.length();
                check(Number.isFinite(distance) && Number.isFinite(speed),
                    'Payload body became non-finite.');
                maxPosition = Math.max(maxPosition, distance);
                maxSpeed = Math.max(maxSpeed, speed);
            });
            s.robot.joints.forEach(function (joint) {
                const angle = s.getJointAngle(joint);
                maxLimit = Math.max(maxLimit,
                    joint.spec.min - angle, angle - joint.spec.max, 0);
            });
        });
        check([0, 2, 5, 10].every(function (mass) { return seen.has(mass); }),
            'Payload demo did not visit every mass stage.', [...seen]);
        check(maxLimit < 6 && maxPosition < 8 && maxSpeed < 60,
            'Payload overload simulation diverged.',
            [maxLimit, maxPosition, maxSpeed]);
        results.push({ test: 'Payload Auto Demo stability', seenMasses: [...seen],
            maxPositionMeters: maxPosition, maxAngularSpeed: maxSpeed });

        resetManual();
        s.setPayload(2, true);
        s.setPhysicsShapes(true);
        const counts = JSON.stringify(s.counts());
        for (let index = 0; index < 10; index++) {
            s.resetSimulation();
            s.advanceFixed(0.1);
        }
        check(JSON.stringify(s.counts()) === counts, 'Payload reset leaked objects.',
            [counts, s.counts()]);
        check(s.autoDemo && s.payloadEnabled && s.payloadMass === 2 &&
            s.robot.payload.rigidbody.mass > 1.99 &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked,
        'Reset did not restore the payload defaults.');
        results.push({ test: 'Ten resets' });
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
