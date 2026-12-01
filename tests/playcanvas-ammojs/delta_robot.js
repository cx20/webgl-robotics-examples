import * as pc from 'playcanvas';

// Run from the PlayCanvas + Ammo.js Delta Robot sample's browser console.
export function runDeltaRobotTests() {
    const s = window.sample;
    const k = s.DeltaKinematics;
    const t = s.DeltaTrajectory;
    const results = [];
    const check = function (condition, message, detail) {
        if (!condition) {
            throw new Error(message + (detail === undefined
                ? '' : ' ' + JSON.stringify(detail)));
        }
    };
    const distance = function (a, b) { return a.clone().sub(b).length(); };
    const reset = function () {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
    };
    s.stopLoop();
    try {
        const home = k.forward(s.HOME_ANGLES);
        const roundTrip = k.inverse(home.position);
        check(home.valid && roundTrip.reachable &&
            roundTrip.positionError < 0.001 &&
            roundTrip.angles.every(function (angle, index) {
                return Math.abs(angle - s.HOME_ANGLES[index]) < 0.001;
            }), 'Delta IK/FK home round trip failed.');
        const offset = home.position.clone().add({ x: 0.10, y: 0, z: -0.10 });
        const offsetIK = k.inverse(offset);
        check(offsetIK.reachable && offsetIK.positionError < 0.001,
            'Delta IK/FK offset round trip failed.');
        results.push({ test: 'Delta IK/FK', offsetError: offsetIK.positionError });

        for (const name of ['CIRCLE', 'POLYGON', 'Z_SWEEP', 'PAYLOAD']) {
            const duration = t.duration(name);
            let speed = 0;
            for (let time = 0; time < duration; time += s.TIME_STEP) {
                speed = Math.max(speed, distance(
                    t.position(name, k.homePosition, time),
                    t.position(name, k.homePosition, time + s.TIME_STEP)) /
                    s.TIME_STEP);
            }
            check(speed < 0.2 && k.inverse(
                t.position(name, k.homePosition, duration / 3)).reachable,
            'A Delta trajectory is not smooth and reachable.', name);
        }
        results.push({ test: 'Smooth Delta trajectories', passed: true });

        reset();
        s.targetPosition.copy(offset);
        const solved = s.solveTarget(true);
        let maximumPositionError = 0;
        let maximumConstraintError = 0;
        let maximumOrientationError = 0;
        s.advanceFixed(5, function () {
            maximumPositionError = Math.max(maximumPositionError,
                distance(s.commandPosition, s.robot.platform.getPosition()));
            maximumConstraintError = Math.max(
                maximumConstraintError, s.constraintError());
            maximumOrientationError = Math.max(maximumOrientationError,
                s.quaternionAngle({ x: 0, y: 0, z: 0, w: 1, dot: function (q) {
                    return q.w;
                } }, s.robot.platform.getRotation()));
        });
        const finalError = distance(offset, s.robot.platform.getPosition());
        check(solved.reachable && finalError < 0.015 &&
            maximumPositionError < 0.02 &&
            maximumConstraintError < 0.04 &&
            maximumOrientationError < 1.5,
        'The closed Delta chains did not track the physical target.', {
            finalError: finalError,
            maximumPositionError: maximumPositionError,
            maximumConstraintError: maximumConstraintError
        });
        check(s.robot.rods.length === 6 && s.counts().bodies === 12 &&
            s.counts().joints === 16,
        'Delta physical body or closed-chain constraint counts changed.',
        s.counts());
        results.push({
            test: 'Physical closed chain tracking',
            finalPositionError: finalError,
            maximumConstraintError: maximumConstraintError
        });

        s.resetSimulation();
        s.setDemo(true);
        let demoTracking = 0;
        s.advanceFixed(60, function () {
            demoTracking = Math.max(demoTracking,
                distance(s.commandPosition, s.robot.platform.getPosition()));
            return s.task.active;
        });
        check(s.task.state === 'SUCCESS' && s.task.successes === 1 &&
            demoTracking < 0.055,
        'The Delta task sequence did not complete.', {
            state: s.task.state, failure: s.task.lastFailure,
            tracking: demoTracking
        });
        results.push({ test: 'Delta Auto Demo', elapsed: s.task.elapsed,
            maximumTrackingError: demoTracking });

        s.resetSimulation();
        s.advanceFixed(3);
        s.robot.joints.forEach(function (joint) {
            joint.torque = 0;
            joint.entity.joint.maxMotorForce = 0;
        });
        s.advanceFixed(5);
        check(s.task.state === 'FAIL' &&
            s.task.lastFailure === 'Platform lost the commanded path',
        'Zero shoulder torque was not reported as a tracking failure.',
        { state: s.task.state, failure: s.task.lastFailure });
        results.push({ test: 'Delta torque-loss failure', passed: true });

        s.resetSimulation();
        s.setDemo(true);
        s.advanceFixed(60, function () {
            check([s.robot.platform, ...s.robot.joints.map(function (joint) {
                return joint.body;
            })].every(function (body) {
                const point = body.getPosition();
                return [point.x, point.y, point.z].every(Number.isFinite) &&
                    point.length() < 6;
            }), 'Delta state became non-finite.');
        });
        results.push({ test: 'Endurance stability', passed: true });

        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 10; index++) {
            s.resetSimulation();
            s.setDemo(false);
        }
        s.resetSimulation();
        check(JSON.stringify(s.counts()) === first,
            'Delta reset leaked components.', [first, s.counts()]);
        check(s.task.state === 'HOME' && document.getElementById('demo').checked &&
            document.getElementById('shapes').checked,
        'Delta reset did not restore defaults.');
        check(document.getElementById('status').textContent.startsWith(
            s.device.isWebGPU ? 'WebGPU' : 'WebGL 2'),
        'Delta graphics status is incorrect.');
        results.push({ test: 'Reset and renderer', counts: JSON.parse(first) });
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
