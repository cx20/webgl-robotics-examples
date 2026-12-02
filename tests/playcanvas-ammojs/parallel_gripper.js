import * as pc from 'playcanvas';

export function runParallelGripperTests() {
    const s = window.sample;
    const results = [];
    const restHeight = s.PEDESTAL_HEIGHT + s.OBJECT_HEIGHT / 2;
    function check(condition, message, details) {
        if (!condition) throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
    }
    function reset() {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
        s.gripperOpening = s.GRIPPER_MIN_OPENING;
        s.gripForce = 35;
        s.fingerFriction = 1;
        s.objectMass = 1;
        s.syncGripperControls();
    }
    s.stopLoop();
    try {
        reset();
        s.gripperOpening = s.GRIPPER_MAX_OPENING;
        s.syncGripperControls();
        s.advanceFixed(3);
        const open = s.fingerOffsets();
        check(s.robot.gripper.fingers.every(finger => finger.slider.joint.type === 'slider') &&
            Math.abs(s.getGripperOpening() - s.GRIPPER_MAX_OPENING) < 0.005,
        'The finger constraints are not physical motorized sliders.');
        check(Math.abs(open[0] + open[1]) < 0.006,
            'The open fingers are not synchronized.', open);
        results.push({ test: 'Physical symmetric sliders', opening: s.getGripperOpening() });

        // The force of each finger on the object is the grip force: the sum
        // of the impulses of its contacts over one second. The limit of a
        // slider motor was passed unscaled, and 35 N pushed with 234 N.
        reset();
        s.advanceFixed(2);
        const pushes = [0, 0];
        const listeners = s.robot.gripper.fingers.map((finger, index) => {
            const listener = result => {
                if (result.other === s.robot.gripper.objectBody) {
                    for (const contact of result.contacts) pushes[index] += contact.impulse;
                }
            };
            finger.body.rigidbody.on('contact', listener);
            return listener;
        });
        s.advanceFixed(1);
        s.robot.gripper.fingers.forEach((finger, index) =>
            finger.body.rigidbody.off('contact', listeners[index]));
        check(s.robot.gripper.fingers.every(finger => finger.contact) &&
            s.graspState === 'GRASPED', 'The strong grip did not establish contact.');
        check(pushes.every(push => Math.abs(push - 35) < 1.5),
            'A finger does not push with the grip force.', pushes);
        const liftPose = s.RobotKinematics.forward(s.LIFT_JOINTS);
        s.gripForce = 60;
        s.syncGripperControls();
        s.startLinearMove(liftPose, s.LINEAR_SPEED, false);
        s.advanceFixed(8);
        // The object used to creep down between the fingers at about 2 cm/s
        // however hard they pressed: 165 mm in these 8 s.
        check(s.robot.gripper.objectBody.getPosition().y > restHeight + s.LIFT_HEIGHT - 0.01 &&
            s.graspState === 'GRASPED' && s.robot.gripper.slipDistance < 0.005,
        'The physical grasp did not lift and hold the object off the pedestal.',
        { height: s.robot.gripper.objectBody.getPosition().y,
            slip: s.robot.gripper.slipDistance });
        results.push({ test: 'Contact friction grasp and lift', fingerForces: pushes.slice(),
            slip: s.robot.gripper.slipDistance });

        // Friction decides what a grip can carry: the object weighs 9.8 N.
        // 8 N a finger carry it with a friction of 1.4 (22 N) and not with
        // 0.2 (3.2 N).
        const liftWith = (force, friction) => {
            reset();
            s.gripForce = force;
            s.fingerFriction = friction;
            s.syncGripperControls();
            s.advanceFixed(3);
            s.startLinearMove(liftPose, s.LINEAR_SPEED, false);
            s.advanceFixed(6);
            return { rise: s.robot.gripper.objectBody.getPosition().y - restHeight,
                slip: s.robot.gripper.slipDistance };
        };
        const held = liftWith(8, 1.4);
        const slipped = liftWith(8, 0.2);
        check(held.rise > s.LIFT_HEIGHT - 0.01 && held.slip < 0.005 && slipped.rise < 0.01,
            'The friction of the fingers does not decide what the grip carries.', { held, slipped });
        results.push({ test: 'Finger friction', held, slipped });

        reset();
        s.advanceFixed(3);
        s.gripForce = 0;
        s.syncGripperControls();
        s.advanceFixed(3);
        check(['SLIPPING', 'DROPPED'].includes(s.graspState),
            'Removing grip force did not make the object slip.', s.graspState);
        results.push({ test: 'Grip-force failure', state: s.graspState });

        // Three cycles of the Auto Demo: the strong grip lifts without slip,
        // the weak grip lets the object slide down onto the pedestal from the
        // hover height, and every cycle ends with the object back at rest.
        s.resetSimulation();
        let cycle = 0;
        let strongSlip = 0;
        let weakSlip = 0;
        const ends = [];
        for (let second = 0; second < 90 && s.demoCycles < 3; second += 0.25) {
            s.advanceFixed(0.25, () => {
                check(s.robot.bodies.every(body =>
                    Number.isFinite(body.getPosition().length())), 'A body diverged during Auto Demo.');
                const stage = document.getElementById('demo-stage').textContent;
                if (stage === s.GRIPPER_STAGES[1]) {
                    strongSlip = Math.max(strongSlip, s.robot.gripper.slipDistance);
                } else if (stage === s.GRIPPER_STAGES[2]) {
                    weakSlip = Math.max(weakSlip, s.robot.gripper.slipDistance);
                }
                if (s.demoCycles !== cycle) {
                    cycle = s.demoCycles;
                    ends.push(s.robot.gripper.objectBody.getPosition().y - restHeight);
                }
            });
        }
        check(s.demoCycles === 3 && ends.every(height => Math.abs(height) < 0.01),
            'Auto Demo did not repeat and return the object.', { cycles: s.demoCycles, ends });
        check(strongSlip < 0.005 && Math.abs(weakSlip - s.HOVER_HEIGHT) < 0.015,
            'The Auto Demo does not show a firm lift and a slip of the hover height.',
            { strongSlip, weakSlip });
        results.push({ test: 'Repeated Auto Demo', cycles: s.demoCycles,
            seconds: s.demoTime, strongSlip, weakSlip });

        const imports = JSON.parse(document.querySelector(
            'script[type="importmap"]').textContent).imports;
        check(imports.playcanvas.includes('playcanvas@' + s.PLAYCANVAS_VERSION + '/') &&
            Object.values(s.AMMO_URLS).every(url =>
                url.includes('/engine@' + s.PLAYCANVAS_VERSION + '/')),
        'PlayCanvas and Ammo are not pinned to one matching tag.', s.AMMO_URLS);
        results.push({ test: 'Pinned renderer and physics', version: s.PLAYCANVAS_VERSION });

        s.resetSimulation();
        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 20; index++) reset();
        s.resetSimulation();
        check(JSON.stringify(s.counts()) === first,
            'Reset leaked rigid bodies, constraints or render components.',
            [first, s.counts()]);
        check(s.autoDemo && document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            s.gripForce === 35 && s.objectMass === 1,
        'Reset did not restore Auto Demo and defaults.');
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
        s.resetSimulation();
        s.startLoop();
    }
}
