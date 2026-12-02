export function runJointMotorControlTests() {
    const s = window.sample;
    const C = s.JointControl;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined
                ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function input(id, value) {
        const element = document.getElementById(id);
        element.value = value;
        element.dispatchEvent(new Event(
            element.tagName === 'SELECT' ? 'change' : 'input',
            { bubbles: true }));
    }
    function toggle(id, checked) {
        const element = document.getElementById(id);
        element.checked = checked;
        element.dispatchEvent(new Event('change', { bubbles: true }));
    }
    function resetManual(profile) {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
        input('profile', profile || 'quintic');
    }
    function stand(key) {
        return s.stands.find(function (entry) {
            return entry.mode.key === key;
        });
    }

    s.stopLoop();
    try {
        for (const profile of ['quintic', 'trapezoid']) {
            const reference = new C.Reference(
                0, s.JOINT_MIN, s.JOINT_MAX);
            reference.setProfile(profile);
            reference.setGoal(80);
            let speed = 0;
            let acceleration = 0;
            let previous = 0;
            for (let tick = 0; tick < 5 / s.TIME_STEP; tick++) {
                reference.update(s.TIME_STEP);
                speed = Math.max(speed, Math.abs(reference.rate));
                acceleration = Math.max(acceleration,
                    Math.abs(reference.rate - previous) / s.TIME_STEP);
                previous = reference.rate;
            }
            check(reference.angle === 80 && reference.rate === 0 &&
                speed <= C.SPEED * 1.001 &&
                acceleration <= C.ACCELERATION * 1.001,
            'Reference profile left its limits.',
            [profile, reference.angle, speed, acceleration]);
        }
        const state = { angle: 10, rate: 30 };
        check(C.command('velocity', state, 4, 5, 200) === 30 &&
            C.command('position', state, 4, 5, 200) === 30 &&
            C.command('feedforward', state, 4, 5, 200) === 60,
        'Controller equations changed.');
        results.push({ test: 'Reference profiles and control laws' });

        resetManual('sine');
        const camera = s.stage.camera;
        const lens = camera.getCamera();
        const horizontalFov = 2 * Math.atan(Math.tan(lens.fovy * Math.PI / 360) * lens.aspect);
        const startZ = camera.position.z;
        document.getElementById('c').dispatchEvent(new WheelEvent('wheel', { deltaY: 100 }));
        s.app.engine.process([s.app.expression]);
        check(camera.position.z > startZ, 'Zoom did not move the orbit camera.');
        s.stage.resetCamera();
        s.app.engine.process([s.app.expression]);
        check(Math.abs(horizontalFov - 1) < 1e-5 &&
            Math.abs(camera.position.x - 0.38) < 1e-5 &&
            Math.abs(camera.position.z - 6 * Math.sin(1.42)) < 1e-5 &&
            Math.abs(camera.position.z - startZ) < 1e-5,
        'Reset did not restore the front view of the full row of stands.');
        check(s.stands.every(({ arm, post, needle }) =>
            post.mesh.position.z < arm.mesh.position.z &&
            needle.position.z > arm.mesh.position.z + arm.options.size.z / 2),
        'The reference needle must be in front of the arm and the post behind it.');
        results.push({ test: 'Front view, reference needle and camera reset' });
        input('gain', 6);
        s.advanceFixed(4);
        const lag = s.stands.map(function () { return 0; });
        s.advanceFixed(C.SINE_PERIOD, function () {
            s.stands.forEach(function (entry, index) {
                lag[index] = Math.max(lag[index], Math.abs(entry.error));
            });
        });
        check(lag[1] > 8 && lag[1] < 12 &&
            lag[0] < 3 && lag[2] < 1.5 && lag[3] < 1.5,
        'Sine response did not isolate B position lag.', lag);
        results.push({ test: 'Sine tracking modes', errorsDegrees: lag });

        resetManual('step');
        s.advanceFixed(1);
        input('target', 60);
        s.advanceFixed(4);
        check(Math.abs(stand('velocity').angle) < 3 &&
            ['position', 'feedforward', 'native'].every(function (key) {
                return Math.abs(stand(key).angle - 60) < 0.3;
            }),
        'Step response did not distinguish the four modes.',
        s.stands.map(function (entry) { return entry.angle; }));

        resetManual();
        input('target', -30);
        s.advanceFixed(3);
        input('load', 3);
        input('torque', 15);
        s.advanceFixed(20);
        const stall = -Math.acos(15 / s.gravityTorque(0)) * 180 / Math.PI;
        check(['position', 'feedforward', 'native'].every(function (key) {
            return Math.abs(stand(key).angle - stall) < 12 &&
                stand(key).torque > 10 &&
                stand(key).torque <= 15.1;
        }), 'Torque-limited revolute motors did not sag and saturate.',
        {
            stall,
            angles: s.stands.map(function (entry) { return entry.angle; }),
            torques: s.stands.map(function (entry) { return entry.torque; })
        });
        input('load', 0);
        input('torque', 30);
        s.advanceFixed(6);
        check(['position', 'feedforward', 'native'].every(function (key) {
            return Math.abs(stand(key).angle + 30) < 0.5;
        }), 'Position modes did not recover after overload.');
        results.push({ test: 'Step response and overload recovery' });

        resetManual('step');
        input('torque', 0);
        s.advanceFixed(5);
        const released = s.stands.map(function (entry) { return entry.angle; });
        s.resetSimulation();
        s.setDemo(false);
        toggle('gravity', false);
        s.setTorqueLimit(0);
        s.advanceFixed(3);
        const weightless = s.stands.map(function (entry) { return entry.angle; });
        check(released.every(function (angle) {
            return angle < -80;
        }) && weightless.every(function (angle) {
            return Math.abs(angle) < 0.2;
        }), 'Gravity or zero motor force failed to release the joints.',
        [released, weightless]);

        for (const sign of [-1, 1]) {
            resetManual('step');
            toggle('gravity', false);
            for (let tick = 0; tick < 7 / s.TIME_STEP; tick++) {
                stand('velocity').hinge.configureMotorVelocity(sign * 2, 2000);
                stand('velocity').hinge.setMotorMaxForce(1000);
                s.world.step();
            }
            const angle = s.getJointAngle(stand('velocity'));
            const limit = sign < 0 ? s.JOINT_MIN : s.JOINT_MAX;
            check(Math.abs(angle - limit) < 0.1,
                'Motor-control hinge missed a physical stop.',
                [sign, angle]);
        }
        results.push({ test: 'Gravity, zero torque and physical stops' });

        s.resetSimulation();
        s.advanceFixed(1);
        document.getElementById('pause').click();
        const ticks = s.physicsTicks;
        s.advanceFrame(100);
        check(s.paused && s.physicsTicks === ticks,
            'Pause advanced physics.');
        document.getElementById('step').click();
        check(s.paused && s.physicsTicks === ticks + 1,
            'Step did not advance exactly one tick.');
        s.setPhysicsShapes(true);
        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 10; index++) {
            s.resetSimulation();
            s.advanceFixed(0.1);
        }
        check(JSON.stringify(s.counts()) === first,
            'Motor-control reset leaked objects.',
            [first, s.counts()]);
        check(s.autoDemo && !s.paused && !s.homing &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked,
        'Reset did not restore motor-control defaults.');
        results.push({ test: 'Pause, step, charts and ten resets' });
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
