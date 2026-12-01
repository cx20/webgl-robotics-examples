import * as pc from 'playcanvas';

export function runJointMotorControlTests() {
    const s = window.sample;
    const C = s.JointControl;
    const DEG = Math.PI / 180;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function input(id, value) {
        const element = document.getElementById(id);
        element.value = value;
        element.dispatchEvent(new Event(
            element.tagName === 'SELECT' ? 'change' : 'input', { bubbles: true }));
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
        return s.stands.find(function (entry) { return entry.mode.key === key; });
    }
    s.stopLoop();
    try {
        for (const profile of ['quintic', 'trapezoid']) {
            const reference = new C.Reference(0, s.JOINT_MIN, s.JOINT_MAX);
            reference.setProfile(profile);
            reference.setGoal(80);
            let speed = 0;
            let acceleration = 0;
            for (let tick = 0; tick < 5 / s.TIME_STEP; tick++) {
                const previous = reference.rate;
                reference.update(s.TIME_STEP);
                speed = Math.max(speed, Math.abs(reference.rate));
                acceleration = Math.max(acceleration,
                    Math.abs(reference.rate - previous) / s.TIME_STEP);
            }
            check(reference.angle === 80 && reference.rate === 0 &&
                speed <= C.SPEED * 1.001 &&
                acceleration <= C.ACCELERATION * 1.001,
            'Reference profile left its limits.', [profile, reference.angle, speed, acceleration]);
        }
        const state = { angle: 10, rate: 30 };
        check(C.command('velocity', state, 4, 5, 200) === 30 &&
            C.command('position', state, 4, 5, 200) === 30 &&
            C.command('feedforward', state, 4, 5, 200) === 60,
        'Controller equations changed.');
        results.push({ test: 'Reference profiles and control laws' });

        resetManual('sine');
        input('gain', 6);
        s.advanceFixed(4);
        const lag = s.stands.map(function () { return 0; });
        s.advanceFixed(C.SINE_PERIOD, function () {
            s.stands.forEach(function (entry, index) {
                lag[index] = Math.max(lag[index], Math.abs(entry.error));
            });
        });
        check(lag[1] > 8 && lag[1] < 12 && lag[0] < 1.5 &&
            lag[2] < 1.5 && lag[3] < 1.5,
        'Sine tracking did not isolate B position lag.', lag);
        results.push({ test: 'Sine lag of B', degrees: lag });

        resetManual('step');
        s.advanceFixed(1);
        input('target', 60);
        const peak = s.stands.map(function () { return 0; });
        s.advanceFixed(4, function () {
            s.stands.forEach(function (entry, index) {
                peak[index] = Math.max(peak[index], Math.abs(s.speed(entry)));
            });
        });
        check(Math.abs(stand('velocity').angle) < 1 &&
            ['position', 'feedforward', 'native'].every(function (key) {
                return Math.abs(stand(key).angle - 60) < 0.2;
            }) && peak[3] > s.MAX_SPEED * 1.3,
        'Step response did not distinguish the four motor modes.',
        [s.stands.map(function (entry) { return entry.angle; }), peak]);

        resetManual();
        input('target', -30);
        s.advanceFixed(3);
        input('load', 3);
        input('torque', 15);
        s.advanceFixed(8);
        const stall = -Math.acos(15 / s.gravityTorque(0)) / DEG;
        check(['position', 'feedforward', 'native'].every(function (key) {
            return Math.abs(stand(key).angle - stall) < 6 &&
                stand(key).torque > 10 && stand(key).torque <= 15.1;
        }), 'Torque-limited Hinges did not sag to the stall angle.',
        [stall, s.stands.map(function (entry) { return entry.angle; }),
            s.stands.map(function (entry) { return entry.torque; })]);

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
        check(released.every(function (angle) { return angle < -80; }) &&
            weightless.every(function (angle) { return Math.abs(angle) < 0.2; }),
        'Gravity or zero motor force failed to release the Hinges.',
        [released, weightless]);
        results.push({ test: 'Saturation, gravity and torque limits' });

        s.resetSimulation();
        s.advanceFixed(1);
        document.getElementById('pause').click();
        const ticks = s.physicsTicks;
        s.advanceFrame(100);
        check(s.paused && s.physicsTicks === ticks, 'Pause advanced physics.');
        document.getElementById('step').click();
        check(s.paused && s.physicsTicks === ticks + 1, 'Step did not advance one tick.');
        document.getElementById('pause').click();
        check(!s.paused, 'Resume did not leave the paused state.');

        const sampleSeconds = s.DEMO_STAGES.reduce(function (sum, stage) {
            return sum + stage.seconds;
        }, 0);
        s.resetSimulation();
        s.advanceFixed(sampleSeconds);
        check(s.charts.samples.length > 0 &&
            Math.abs(s.charts.samples.at(-1).time -
                s.charts.samples[0].time - s.CHART_SECONDS) < 0.1,
        'Chart did not retain the last eight seconds.');
        const chart = document.querySelector('.chart canvas');
        const bounds = chart.getBoundingClientRect();
        chart.dispatchEvent(new PointerEvent('pointermove', {
            clientX: bounds.left + bounds.width / 2,
            clientY: bounds.top + bounds.height / 2
        }));
        s.charts.draw();
        check(!document.querySelector('.chart-tooltip').hidden,
            'Chart hover tooltip did not appear.');
        results.push({ test: 'Pause, step and charts' });

        s.setPhysicsShapes(true);
        const counts = JSON.stringify(s.counts());
        for (let index = 0; index < 10; index++) {
            s.resetSimulation();
            s.advanceFixed(0.1);
        }
        check(JSON.stringify(s.counts()) === counts, 'Motor-control reset leaked objects.',
            [counts, s.counts()]);
        check(s.autoDemo && !s.paused && !s.homing && s.demoStage === 0 &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            s.stands.every(function (entry) {
                return Math.abs(s.getJointAngle(entry)) < 0.02;
            }), 'Reset did not restore motor-control defaults.');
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
