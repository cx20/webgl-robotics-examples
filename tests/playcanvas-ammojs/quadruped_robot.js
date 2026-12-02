import * as pc from 'playcanvas';

// Run from the PlayCanvas + Ammo.js Quadruped Robot sample's browser console.
export function runQuadrupedRobotTests() {
    const s = window.sample;
    const k = s.QuadrupedKinematics;
    const results = [];
    const check = function (condition, message, detail) {
        if (!condition) {
            throw new Error(message + (detail === undefined
                ? '' : ' ' + JSON.stringify(detail)));
        }
    };
    function runScenario(name, seconds) {
        s.scenario = name;
        s.resetSimulation();
        s.setDemo(true);
        let maximumMass = 0;
        let maximumPitch = 0;
        s.advanceFixed(seconds, function () {
            maximumMass = Math.max(maximumMass,
                s.robot.chassisBody.rigidbody.mass);
            maximumPitch = Math.max(maximumPitch,
                Math.abs(s.robot.chassisBody.getEulerAngles().x));
            return s.task.active;
        });
        return {
            state: s.task.state,
            failure: s.task.lastFailure,
            elapsed: s.task.elapsed,
            // The robot walks to -Z of the right-handed PlayCanvas world,
            // the mirror of +Z in the left-handed Babylon.js sample.
            forward: -s.robot.chassisBody.getPosition().z,
            commanded: s.gaitGenerator.state.commandedDistance,
            slip: s.slipDistance,
            height: s.robot.chassisBody.getPosition().y,
            pitch: maximumPitch,
            speed: s.robot.chassisBody.rigidbody.linearVelocity.length(),
            contacts: s.robot.legs.filter(function (leg) {
                return leg.contact;
            }).length,
            maximumMass: maximumMass
        };
    }
    s.stopLoop();
    try {
        const homePose = k.forward(k.home.hip, k.home.knee);
        const roundTrip = k.inverse(homePose.foot.z, homePose.foot.y);
        check(k.home.reachable && roundTrip.reachable &&
            Math.abs(roundTrip.hip - k.home.hip) < 0.001 &&
            Math.abs(roundTrip.knee - k.home.knee) < 0.001,
        'Quadruped leg IK did not round trip.');
        check(!k.inverse(1.5, -0.4).reachable,
            'Unreachable quadruped foot target was accepted.');
        results.push({ test: 'Two-link leg IK', passed: true });

        s.scenario = 'normal';
        s.resetSimulation();
        s.setDemo(false);
        s.gait = 'stand';
        s.advanceFixed(8);
        const standPoint = s.robot.chassisBody.getPosition();
        check(s.robot.legs.every(function (leg) { return leg.contact; }) &&
            Math.abs(standPoint.y - s.BODY_HEIGHT) < 0.025 &&
            Math.abs(standPoint.z) < 0.12 &&
            s.robot.chassisBody.rigidbody.linearVelocity.length() < 0.04,
        'Four-foot stand did not settle.', {
            point: [standPoint.x, standPoint.y, standPoint.z],
            speed: s.robot.chassisBody.rigidbody.linearVelocity.length()
        });
        results.push({ test: 'Physical stand', passed: true });

        const normal = runScenario('normal', 45);
        check(normal.state === 'SUCCESS' &&
            normal.forward > 1.8 &&
            normal.forward > 0.70 * normal.commanded &&
            normal.forward < 1.30 * normal.commanded &&
            normal.contacts === 4 &&
            normal.pitch < 2.5 &&
            normal.slip < 0.20 &&
            normal.speed < 0.08,
        'The Crawl/Trot sequence did not complete stably.', normal);
        check(s.counts().bodies === 14 && s.counts().joints === 13,
            'Quadruped physical bodies or joints changed.', s.counts());
        results.push({ test: 'Crawl and Trot', result: normal });

        const payload = runScenario('payload', 45);
        check(payload.state === 'SUCCESS' &&
            payload.maximumMass >= 9.5 &&
            payload.forward > 0.70 * payload.commanded &&
            payload.slip < 0.22,
        'Payload gait failed.', payload);
        results.push({ test: 'Payload gait', result: payload });

        const lowFriction = runScenario('low-friction', 35);
        check(lowFriction.state === 'FAIL' &&
            lowFriction.failure.indexOf('Feet slipped') === 0,
        'Low-friction mode did not report foot slip.', lowFriction);
        results.push({ test: 'Low-friction failure', result: lowFriction });

        const lowTorque = runScenario('low-torque', 12);
        check(lowTorque.state === 'FAIL' &&
            lowTorque.failure === 'Joint torque was insufficient to stand' &&
            lowTorque.height < s.BODY_HEIGHT - 0.12,
        'Low-torque mode did not collapse the quadruped.', lowTorque);
        results.push({ test: 'Low-torque failure', result: lowTorque });

        s.scenario = 'normal';
        s.resetSimulation();
        s.task.pause();
        const elapsed = s.task.elapsed;
        s.advanceFixed(2);
        check(s.task.elapsed === elapsed, 'Paused quadruped task advanced.');
        s.task.step();
        s.advanceFixed(s.TIME_STEP);
        check(s.task.elapsed > elapsed, 'Quadruped Step Task did not advance.');
        results.push({ test: 'Pause and step', passed: true });

        s.resetSimulation();
        s.setDemo(true);
        s.advanceFixed(60, function () {
            s.robot.bodies.forEach(function (body) {
                const point = body.getPosition();
                check([point.x, point.y, point.z].every(Number.isFinite) &&
                    point.length() < 10, 'Quadruped state became non-finite.');
            });
        });
        results.push({ test: 'Endurance stability', passed: true });

        const counts = JSON.stringify(s.counts());
        for (let index = 0; index < 10; index++) {
            s.resetSimulation();
            s.setDemo(false);
        }
        s.resetSimulation();
        check(JSON.stringify(s.counts()) === counts,
            'Quadruped reset leaked components.', [counts, s.counts()]);
        check(s.task.state === 'STAND' &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked,
        'Quadruped reset did not restore defaults.');
        check(document.getElementById('status').textContent.startsWith(
            s.device.isWebGPU ? 'WebGPU' : 'WebGL 2'),
        'Quadruped graphics status is incorrect.');
        results.push({ test: 'Reset and renderer', counts: JSON.parse(counts) });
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
        s.scenario = 'normal';
        s.resetSimulation();
        s.startLoop();
    }
}
