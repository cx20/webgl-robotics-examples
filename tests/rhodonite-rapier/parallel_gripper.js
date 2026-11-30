export function runParallelGripperTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (
                details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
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
        const imports = JSON.parse(document.querySelector(
            'script[type="importmap"]').textContent).imports;
        check(
            imports.rhodonite.includes(
                'rhodonite@' + s.RHODONITE_VERSION + '/') &&
            imports.rapier3d.includes(
                'rapier3d-compat@' + s.RAPIER_VERSION + '/'),
            'The renderer and physics versions are not pinned.',
            imports);
        results.push({
            test: 'Pinned Rhodonite and Rapier',
            rhodonite: s.RHODONITE_VERSION,
            rapier: s.RAPIER_VERSION
        });

        reset();
        s.gripperOpening = s.GRIPPER_MAX_OPENING;
        s.syncGripperControls();
        s.advanceFixed(3);
        const offsets = s.fingerOffsets();
        check(
            s.robot.gripper.fingers.every(finger =>
                finger.slider.joint.type() ===
                    s.RAPIER.JointType.Prismatic) &&
            s.getGripperOpening() > s.GRIPPER_MAX_OPENING - 0.005,
            'The fingers did not use physical prismatic motor joints.');
        check(
            Math.abs(offsets[0] + offsets[1]) < 0.006,
            'The motorized fingers are not symmetric.',
            offsets);
        results.push({
            test: 'Physical symmetric prismatic fingers',
            opening: s.getGripperOpening()
        });

        reset();
        s.advanceFixed(3);
        check(
            s.robot.gripper.fingers.every(finger => finger.contact) &&
            s.graspState === 'GRASPED',
            'The contact/friction grip did not close.',
            { contacts: s.robot.gripper.fingers.map(f => f.contact),
                state: s.graspState });
        s.gripForce = 60;
        s.syncGripperControls();
        s.startLinearMove(
            s.RobotKinematics.forward(s.LIFT_JOINTS),
            s.LINEAR_SPEED,
            false);
        s.advanceFixed(8);
        const restHeight = s.PEDESTAL_HEIGHT + s.OBJECT_HEIGHT / 2;
        check(
            s.robot.gripper.objectBody.getPosition().y >
                restHeight + 0.08 &&
            s.graspState === 'GRASPED',
            'The physical object was not lifted by contact friction.',
            { height: s.robot.gripper.objectBody.getPosition().y,
                slip: s.robot.gripper.slipDistance,
                state: s.graspState });
        results.push({
            test: 'Contact friction lift',
            slip: s.robot.gripper.slipDistance
        });

        reset();
        s.advanceFixed(3);
        s.gripForce = 0;
        s.syncGripperControls();
        s.advanceFixed(3);
        check(
            ['SLIPPING', 'DROPPED'].includes(s.graspState),
            'Removing finger force did not release the object.',
            s.graspState);
        results.push({
            test: 'Force-limited failure',
            state: s.graspState
        });

        s.resetSimulation();
        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 20; index++) {
            reset();
            s.advanceFixed(0.05);
        }
        s.resetSimulation();
        check(
            JSON.stringify(s.counts()) === first,
            'Reset leaked Rhodonite entities or Rapier objects.',
            [first, s.counts()]);
        check(
            s.autoDemo &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            s.gripForce === 35 &&
            s.objectMass === 1,
            'Reset did not restore defaults.');
        results.push({ test: 'Twenty clean resets', counts: s.counts() });

        check(
            document.getElementById('status').textContent.startsWith(
                s.renderer),
            'The status does not identify the active renderer.');
        results.push({ test: 'Graphics renderer', renderer: s.renderer });
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
