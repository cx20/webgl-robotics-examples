import * as pc from 'playcanvas';

export function runPickAndPlaceTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
    }
    function runScenario(name, seconds) {
        s.scenario = name;
        s.resetSimulation();
        s.setDemo(true);
        let maximumSlip = 0;
        let minimumClearance = Infinity;
        s.advanceFixed(seconds, () => {
            maximumSlip = Math.max(maximumSlip, s.robot.gripper.slipDistance);
            if (['DESCEND_AND_PLACE', 'RELEASE', 'RETREAT', 'SUCCESS'].includes(s.task.state)) {
                for (const body of [s.robot.gripper.palm]
                    .concat(s.robot.gripper.fingers.map(finger => finger.body))) {
                    minimumClearance = Math.min(
                        minimumClearance, s.bodyBottom(body) - s.TRAY_HEIGHT);
                }
            }
            return !s.task.active;
        });
        return {
            state: s.task.state, failure: s.task.lastFailure, elapsed: s.task.elapsed,
            object: s.robot.gripper.object.getPosition().clone(),
            objectBottom: s.bodyBottom(s.robot.gripper.objectBody),
            speed: s.robot.gripper.objectBody.rigidbody.linearVelocity.length(),
            contacts: s.robot.gripper.fingers.map(finger => finger.contact),
            maximumSlip, minimumClearance
        };
    }
    s.stopLoop();
    try {
        for (const pose of [s.PICK_JOINTS, s.CARRY_PICK_JOINTS, s.CARRY_PLACE_JOINTS,
            s.PRE_PLACE_JOINTS, s.PLACE_JOINTS]) {
            const forward = s.RobotKinematics.forward(pose);
            check(forward.position.y > s.TRAY_HEIGHT &&
                Math.abs(Math.hypot(forward.position.x, forward.position.z) - s.TASK_RADIUS) < 1e-6,
            'A task pose left the intended workspace.', pose);
        }
        results.push({ test: 'Task poses inside workspace' });

        const normal = runScenario('normal', 30);
        const place = s.placeObjectPose.position;
        // The Place pose is in the left-handed frame of the Babylon.js
        // sample; the object is in the PlayCanvas scene, where Z is mirrored.
        const distance = Math.hypot(normal.object.x - place.x, -normal.object.z - place.z);
        check(normal.state === 'SUCCESS' && normal.objectBottom >= s.TRAY_HEIGHT - 0.005 &&
            distance < 0.005 && normal.speed < 0.02 && normal.contacts.every(contact => !contact),
        'The normal task did not leave the object on the Place tray.', normal);
        // With the friction of the fingers the object slips by 3 mm. It used
        // to slip by 18 mm, held by a force that stood in for the friction.
        check(normal.minimumClearance > 0.02 && normal.maximumSlip < 0.008,
            'Placement penetrated the tray or the grasp slipped excessively.', normal);
        results.push({ test: 'Normal pick and place', elapsed: normal.elapsed,
            distance, minimumClearance: normal.minimumClearance, slip: normal.maximumSlip });

        // The fingers close on the object and hold it while it stands. Nothing
        // works out from the force that it is too little: the arm lifts, the
        // object slips out between the fingers and stays behind.
        for (const entry of [['low-force', 'Grip force was too low'], ['heavy', 'Object slipped during lift']]) {
            const result = runScenario(entry[0], 12);
            check(result.state === 'FAIL' && result.failure === entry[1] && result.elapsed > 2 &&
                result.contacts.every(contact => !contact) && result.objectBottom < 0.805 && result.speed < 0.05,
            entry[0] + ' did not lose the object in the lift.', result);
            results.push({ test: entry[0] + ' failure', failure: result.failure, elapsed: result.elapsed,
                objectBottom: result.objectBottom });
        }

        s.scenario = 'normal';
        s.resetSimulation();
        s.setDemo(true);
        s.advanceFixed(8, () => !(s.task.state === 'TRANSFER'));
        s.setDemo(false);
        const elapsed = s.task.elapsed;
        s.advanceFixed(2);
        const command = s.commandAngles();
        s.advanceFixed(1);
        check(s.task.paused && s.task.elapsed === elapsed &&
            Math.max(...command.map((value, index) =>
                Math.abs(value - s.commandAngles()[index]))) < 0.001,
        'Pausing did not freeze the task and physical command.');
        s.task.step();
        s.advanceFixed(s.TIME_STEP);
        check(s.task.elapsed > elapsed, 'Step Task did not advance once.');
        results.push({ test: 'Pause and step task' });

        s.resetSimulation();
        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 20; index++) s.resetSimulation();
        check(JSON.stringify(s.counts()) === first, 'Reset leaked scene resources.',
            [first, s.counts()]);
        check(s.task.state === 'HOME' && s.autoDemo && document.getElementById('demo').checked,
            'Reset did not restore the task defaults.');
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
