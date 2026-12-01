import * as pc from 'playcanvas';

export function runRobotArm6DofTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function input(id, value) {
        const element = document.getElementById(id);
        element.value = value;
        element.dispatchEvent(new Event('input', { bubbles: true }));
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
        const map = JSON.parse(document.querySelector('script[type="importmap"]').textContent).imports;
        check(map.playcanvas.includes('playcanvas@' + s.PLAYCANVAS_VERSION + '/') &&
            Object.values(s.AMMO_URLS).every(function (url) {
                return url.includes('/engine@' + s.PLAYCANVAS_VERSION + '/');
            }), 'PlayCanvas and Ammo are not pinned to the matching tag.');
        results.push({ test: 'Pinned PlayCanvas and Ammo assets', version: s.PLAYCANVAS_VERSION });

        for (const [index, target] of [[0, 90], [1, 45], [2, -60],
            [3, 100], [4, -80], [5, 135]]) {
            resetManual();
            input('J' + (index + 1) + '-target', target);
            s.advanceFixed(12);
            const errors = s.robot.joints.map(function (joint) {
                return Math.abs(s.getJointAngle(joint) - joint.target);
            });
            check(Math.max(...errors) < 1.25,
                'Independent target did not settle.', errors);
            results.push({ test: 'J' + (index + 1) + ' target', errorDegrees: Math.max(...errors) });
        }

        for (const pose of Object.keys(s.POSES)) {
            resetManual();
            s.applyPose(pose);
            s.advanceFixed(14);
            const error = Math.max(...s.robot.joints.map(function (joint) {
                return Math.abs(s.getJointAngle(joint) - joint.target);
            }));
            check(error < 1.25, 'Pose ' + pose + ' did not settle.', error);
        }
        results.push({ test: 'Four pose presets' });

        let largestOvershoot = 0;
        for (let jointIndex = 0; jointIndex < 6; jointIndex++) {
            for (const sign of [-1, 1]) {
                resetManual();
                toggle('gravity', false);
                s.robot.bodies.forEach(function (body) {
                    if (body.rigidbody.mass > 0) {
                        body.rigidbody.mask = 0;
                    }
                });
                const joint = s.robot.joints[jointIndex];
                const limit = sign < 0 ? joint.spec.min : joint.spec.max;
                s.advanceFixed(3);
                for (let tick = 0; tick < Math.round(12 / s.TIME_STEP); tick++) {
                    s.updateMotors(s.TIME_STEP);
                    joint.entity.joint.motorSpeed = sign * joint.spec.speed;
                    joint.entity.joint.maxMotorForce = joint.spec.torque;
                    s.app.systems.rigidbody.step(s.TIME_STEP);
                }
                const value = s.getJointAngle(joint);
                largestOvershoot = Math.max(
                    largestOvershoot, joint.spec.min - value, value - joint.spec.max);
                check(Math.abs(value - limit) < 1.5,
                    'Hinge did not reach its physical stop.', [joint.spec.name, value]);
            }
        }
        check(largestOvershoot < 1.5, 'Hinge limit overshoot was excessive.', largestOvershoot);
        results.push({ test: 'Twelve Hinge stops', maxOvershootDegrees: largestOvershoot });

        resetManual();
        toggle('gravity', false);
        input('J3-torque', 0);
        s.advanceFixed(2);
        const weightless = Math.abs(s.getJointAngle(s.robot.joints[2]) - 60);
        toggle('gravity', true);
        s.advanceFixed(3);
        const released = Math.abs(s.getJointAngle(s.robot.joints[2]) - 60);
        check(weightless < 0.2 && released > 10,
            'Gravity or torque cap did not affect the Hinge.', [weightless, released]);

        const poses = [];
        for (const fps of [30, 60, 144]) {
            resetManual();
            s.setDemo(true);
            for (let frame = 0; frame < fps * 20; frame++) {
                s.advanceFrame(1000 / fps);
            }
            poses.push(s.robot.joints.map(s.getJointAngle));
        }
        const frameError = Math.max(...poses.flatMap(function (pose) {
            return pose.map(function (value, index) {
                return Math.abs(value - poses[0][index]);
            });
        }));
        check(frameError < 0.12, 'Fixed physics depends on render frame rate.', poses);
        results.push({ test: '30 / 60 / 144 FPS', maxDifferenceDegrees: frameError });

        resetManual();
        s.setDemo(true);
        let maxGap = 0;
        s.advanceFixed(600, function (tick) {
            if (tick % 24) {
                return;
            }
            s.robot.joints.forEach(function (joint) {
                const value = s.getJointAngle(joint);
                check(Number.isFinite(value) &&
                    value >= joint.spec.min - 1.5 && value <= joint.spec.max + 1.5,
                'Joint became unstable.', [joint.spec.name, value]);
                maxGap = Math.max(maxGap, s.jointAnchorGap(joint));
            });
        });
        check(maxGap < 0.01, 'Hinge anchors separated.', maxGap);
        results.push({ test: 'Ten simulated minutes', maxAnchorGapMeters: maxGap });

        s.setPhysicsShapes(true);
        const initial = JSON.stringify(s.counts());
        for (let index = 0; index < 10; index++) {
            s.resetSimulation();
            s.advanceFixed(0.1);
        }
        check(JSON.stringify(s.counts()) === initial, 'Reset leaked physics or render objects.',
            [initial, s.counts()]);
        check(s.autoDemo && document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            document.getElementById('gravity').checked, 'Reset did not restore defaults.');
        results.push({ test: 'Ten resets', counts: JSON.parse(initial) });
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
