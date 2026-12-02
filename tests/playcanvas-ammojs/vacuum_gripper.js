import * as pc from 'playcanvas';

export function runVacuumGripperTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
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
        let maximumCupClearance = -Infinity;
        s.advanceFixed(seconds, () => {
            sameJoints = sameJoints && s.robot.jointEntities.length === joints;
            if (s.robot.vacuum.attached) {
                sawHold = true;
                if (['LIFT', 'TRANSFER', 'DESCEND'].includes(s.task.state)) {
                    offset = Math.max(offset, s.getVacuumMetrics().lateral);
                }
            }
            if (['DESCEND', 'VACUUM_OFF', 'RETREAT', 'SUCCESS'].includes(s.task.state)) {
                maximumCupClearance = Math.max(maximumCupClearance,
                    s.bodyBottom(s.robot.vacuum.cupBody));
            }
            return !s.task.active;
        });
        const metrics = s.getVacuumMetrics();
        return {
            state: s.task.state, failure: s.task.lastFailure, elapsed: s.task.elapsed,
            object: s.robot.vacuum.objectBody.getPosition().clone(),
            bottom: s.bodyBottom(s.robot.vacuum.objectBody),
            speed: s.robot.vacuum.objectBody.rigidbody.linearVelocity.length(),
            contact: s.cupContact, sawHold, sameJoints, offset, hold: s.robot.vacuum.attached,
            metrics, maximumCupClearance
        };
    }
    s.stopLoop();
    try {
        const normal = runScenario('normal', 30);
        const expectedForce = s.vacuumPressureKPa * 1000 *
            Math.PI * Math.pow(s.CUP_DIAMETER / 2, 2) * s.effectiveEfficiency;
        // The Place pose is in the left-handed frame of the Babylon.js
        // sample; the object is in the PlayCanvas scene, where Z is mirrored.
        const distance = Math.hypot(normal.object.x - s.placeObjectPose.position.x,
            -normal.object.z - s.placeObjectPose.position.z);
        check(normal.state === 'SUCCESS' && normal.sawHold && normal.sameJoints && !normal.hold && normal.offset < 0.01 &&
            distance < 0.02 && Math.abs(normal.bottom - s.TRAY_HEIGHT) < 0.005 &&
            normal.speed < 0.02, 'Normal vacuum placement did not release on the tray.', normal);
        check(Math.abs(expectedForce - normal.metrics.maxForce) < 0.01,
            'Suction force did not match pressure times cup area and efficiency.');
        results.push({ test: 'Normal vacuum grasp by a limited force', distance, offset: normal.offset,
            force: normal.metrics.maxForce, elapsed: normal.elapsed });

        for (const scenario of [
            ['low-pressure', 'Insufficient suction force'],
            ['heavy', 'Insufficient suction force'],
            ['leaky', 'Vacuum leak released the payload'],
            ['off-angle', 'No usable vacuum seal']
        ]) {
            const result = runScenario(scenario[0], 25);
            check(result.state === 'FAIL' && result.failure === scenario[1],
                scenario[0] + ' did not fail in the requested state.', result);
            if (scenario[0] === 'off-angle') {
                check(result.contact, 'The off-angle cup did not physically contact the payload.');
            }
            results.push({ test: scenario[0] + ' failure', failure: result.failure,
                elapsed: result.elapsed });
        }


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
        s.advanceFixed(8, () => !(s.task.state === 'TRANSFER'));
        s.setDemo(false);
        const held = s.robot.vacuum.attached;
        const elapsed = s.task.elapsed;
        s.advanceFixed(2);
        check(held && s.robot.vacuum.attached &&
            s.task.elapsed === elapsed, 'Pausing released the payload or advanced the task.');
        s.task.step();
        s.advanceFixed(s.TIME_STEP);
        check(s.task.elapsed > elapsed, 'Step Task did not advance once.');
        results.push({ test: 'Pause and step while attached' });

        s.resetSimulation();
        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 20; index++) s.resetSimulation();
        check(JSON.stringify(s.counts()) === first, 'Reset leaked the vacuum joint or meshes.',
            [first, s.counts()]);
        check(s.autoDemo && !s.vacuumEnabled && !s.robot.vacuum.attached &&
            document.getElementById('shapes').checked,
        'Reset did not restore vacuum defaults.');
        results.push({ test: 'Twenty resets', counts: s.counts() });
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
