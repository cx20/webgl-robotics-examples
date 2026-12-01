import * as pc from 'playcanvas';

// Run from the PlayCanvas + Ammo.js Robot Arm sample's browser console.
export function runRobotArmTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined
                ? ''
                : ' ' + JSON.stringify(details)));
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
    function angle(joint) {
        return s.getJointAngle(joint);
    }
    function resetForTest() {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
    }

    s.stopLoop();
    try {
        s.resetSimulation();
        s.setDemo(false);
        const rates = s.robot.joints.map(function () { return 0; });
        let maximumRateStep = 0;
        const watch = function () {
            s.robot.joints.forEach(function (joint, index) {
                maximumRateStep = Math.max(
                    maximumRateStep, Math.abs(joint.commandRate - rates[index]));
                rates[index] = joint.commandRate;
            });
        };
        input('J1-target', 120);
        s.advanceFixed(6, watch);
        s.setDemo(true);
        let maximumLag = 0;
        s.advanceFixed(30, function () {
            watch();
            if (s.demoTime > 6) {
                for (const joint of s.robot.joints) {
                    maximumLag = Math.max(
                        maximumLag, Math.abs(joint.target - angle(joint)));
                }
            }
        });
        check(maximumRateStep < 6 && maximumLag < 2.5,
            'Joint commands were not smooth or lagged behind the Auto Demo target.',
            [maximumRateStep, maximumLag]);
        results.push({
            test: 'Smooth joint commands',
            maximumRateStepDegreesPerSecond: maximumRateStep,
            maximumDemoLagDegrees: maximumLag
        });

        const imports = JSON.parse(
            document.querySelector('script[type="importmap"]').textContent).imports;
        check(imports.playcanvas.includes('playcanvas@' +
            s.PLAYCANVAS_VERSION + '/') && Object.values(s.AMMO_URLS).every(
                function (url) { return url.includes('/engine@' + s.PLAYCANVAS_VERSION + '/'); }),
            'The page does not load PlayCanvas and Ammo assets from the same pinned tag.',
            { imports: imports, ammo: s.AMMO_URLS });
        results.push({
            test: 'Pinned PlayCanvas and Ammo assets',
            playcanvas: s.PLAYCANVAS_VERSION
        });

        for (const [index, target] of [[0, 90], [0, -120], [1, 45], [2, -60]]) {
            resetForTest();
            input(s.JOINT_SPECS[index].name + '-target', target);
            s.advanceFixed(8);
            const error = Math.max(...s.robot.joints.map(function (joint) {
                return Math.abs(angle(joint) - joint.target);
            }));
            check(error < 0.1, 'Independent joint tracking exceeded 0.1 deg.', error);
            results.push({
                test: s.JOINT_SPECS[index].name + ' target ' + target,
                errorDegrees: error
            });
        }

        let maxOvershoot = 0;
        for (let index = 0; index < 3; index++) {
            for (const sign of [-1, 1]) {
                resetForTest();
                s.robot.joints.forEach(function (joint) { joint.target = 0; });
                s.advanceFixed(3);
                const joint = s.robot.joints[index];
                for (let tick = 0; tick < Math.round(12 / s.TIME_STEP); tick++) {
                    s.updateMotors(s.TIME_STEP);
                    joint.entity.joint.motorSpeed = sign * joint.spec.speed;
                    joint.entity.joint.maxMotorForce = joint.spec.torque;
                    s.app.systems.rigidbody.step(s.TIME_STEP);
                    const value = angle(joint);
                    maxOvershoot = Math.max(
                        maxOvershoot, joint.spec.min - value, value - joint.spec.max);
                }
                const limit = sign < 0 ? joint.spec.min : joint.spec.max;
                check(Math.abs(angle(joint) - limit) < 1.1,
                    'Joint did not reach its physical stop.',
                    [joint.spec.name, sign, angle(joint)]);
            }
        }
        check(maxOvershoot < 1, 'Physical joint limit overshoot exceeded 1 deg.',
            maxOvershoot);
        results.push({ test: 'Six physical stops', maxOvershootDegrees: maxOvershoot });

        const gravityErrors = [];
        for (const [gravity, torque] of [[false, 0], [true, 0], [true, 90]]) {
            resetForTest();
            toggle('gravity', gravity);
            input('J2-torque', torque);
            s.advanceFixed(2);
            gravityErrors.push(Math.abs(angle(s.robot.joints[1]) + 25));
        }
        check(gravityErrors[0] < 0.1 && gravityErrors[1] > 20 &&
            gravityErrors[2] < 0.1,
            'Gravity or the motor torque cap has no effect.', gravityErrors);
        results.push({
            test: 'Gravity and torque cap',
            errorsDegrees: gravityErrors
        });

        const poses = [];
        for (const fps of [30, 60, 144]) {
            resetForTest();
            s.setDemo(true);
            for (let frame = 0; frame < fps * 20; frame++) {
                s.advanceFrame(1000 / fps);
            }
            poses.push(s.robot.joints.map(angle));
        }
        const frameError = Math.max(...poses.flatMap(function (pose) {
            return pose.map(function (value, index) {
                return Math.abs(value - poses[0][index]);
            });
        }));
        check(frameError < 0.1, 'Physics depends on the render frame rate.', poses);
        results.push({
            test: '30 / 60 / 144 FPS',
            maxDifferenceDegrees: frameError
        });

        resetForTest();
        s.setDemo(true);
        let maxGap = 0;
        let maxPosition = 0;
        let maxAngularSpeed = 0;
        let tick = 0;
        s.advanceFixed(600, function () {
            if (tick++ % 24 !== 0) {
                return;
            }
            for (const joint of s.robot.joints) {
                const value = angle(joint);
                check(Number.isFinite(value) &&
                    value >= joint.spec.min - 1 && value <= joint.spec.max + 1,
                    'Unstable or out-of-range joint.', [joint.spec.name, value]);
                maxGap = Math.max(maxGap, s.jointAnchorGap(joint));
            }
            for (const body of s.robot.bodies) {
                const distance = body.getPosition().length();
                const angularSpeed = body.rigidbody.angularVelocity.length();
                check(Number.isFinite(distance) && distance < 4 &&
                    Number.isFinite(angularSpeed) && angularSpeed < 10,
                    'Unstable body position or angular velocity.', body.name);
                maxPosition = Math.max(maxPosition, distance);
                maxAngularSpeed = Math.max(maxAngularSpeed, angularSpeed);
            }
        });
        check(maxGap < 0.001, 'Joint anchor separation exceeded 1 mm.', maxGap);
        results.push({
            test: 'Ten simulated minutes',
            maxAnchorGapMeters: maxGap,
            maxBodyDistanceMeters: maxPosition,
            maxAngularSpeedRadiansPerSecond: maxAngularSpeed
        });

        s.setPhysicsShapes(true);
        const firstCounts = JSON.stringify(s.counts());
        for (let index = 0; index < 20; index++) {
            s.setPhysicsShapes(true);
            resetForTest();
            s.advanceFixed(0.1);
        }
        s.setPhysicsShapes(true);
        check(JSON.stringify(s.counts()) === firstCounts,
            'Reset leaked physics objects or render components.',
            [firstCounts, s.counts()]);
        s.resetSimulation();
        check(s.autoDemo && document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            document.getElementById('gravity').checked &&
            Math.abs(s.app.systems.rigidbody.gravity.y - s.GRAVITY) < 1e-6 &&
            s.robot.joints.every(function (joint) {
                return Math.abs(angle(joint) - joint.spec.home) < 0.001 &&
                    joint.target === joint.spec.home &&
                    joint.torque === joint.spec.torque;
            }),
            'Reset did not restore the initial state.');
        results.push({ test: 'Twenty resets', counts: JSON.parse(firstCounts) });

        check(document.getElementById('status').textContent.startsWith(
            s.device.isWebGPU ? 'WebGPU' : 'WebGL 2'),
            'The status does not match the active graphics device.');
        results.push({
            test: 'Graphics device',
            renderer: s.device.isWebGPU ? 'WebGPU' : 'WebGL 2'
        });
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
