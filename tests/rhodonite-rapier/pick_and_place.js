export function runPickAndPlaceTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (
                details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function runScenario(name, seconds) {
        s.scenario = name;
        s.resetSimulation();
        s.setDemo(true);
        let maximumSlip = 0;
        let minimumClearance = Infinity;
        let minimumGripperClearance = Infinity;
        s.advanceFixed(seconds, () => {
            maximumSlip = Math.max(
                maximumSlip, s.robot.gripper.slipDistance);
            if ([
                'DESCEND_AND_PLACE',
                'RELEASE',
                'RETREAT',
                'SUCCESS'
            ].includes(s.task.state)) {
                for (const body of [s.robot.gripper.palm]
                    .concat(s.robot.gripper.fingers.map(
                        finger => finger.body))) {
                    minimumGripperClearance = Math.min(
                        minimumGripperClearance,
                        s.bodyBottom(body) - s.TRAY_HEIGHT);
                }
            }
            minimumClearance = Math.min(
                minimumClearance,
                s.bodyBottom(s.robot.gripper.objectBody) -
                    s.TRAY_HEIGHT);
            return !s.task.active;
        });
        const object = s.robot.gripper.objectBody.getPosition();
        return {
            state: s.task.state,
            failure: s.task.lastFailure,
            elapsed: s.task.elapsed,
            object,
            objectBottom: s.bodyBottom(s.robot.gripper.objectBody),
            speed: Math.hypot(
                ...Object.values(s.bodyVelocity(
                    s.robot.gripper.objectBody))),
            contacts: s.robot.gripper.fingers.map(
                finger => finger.contact),
            maximumSlip,
            minimumClearance,
            minimumGripperClearance
        };
    }
    s.stopLoop();
    try {
        for (const pose of [
            s.PICK_JOINTS,
            s.CARRY_PICK_JOINTS,
            s.CARRY_PLACE_JOINTS,
            s.PRE_PLACE_JOINTS,
            s.PLACE_JOINTS
        ]) {
            const forward = s.RobotKinematics.forward(pose);
            check(
                forward.position.y > s.TRAY_HEIGHT &&
                Math.abs(Math.hypot(
                    forward.position.x,
                    forward.position.z) - s.TASK_RADIUS) < 1e-6,
                'A task pose left the intended workspace.',
                pose);
        }
        results.push({ test: 'Task poses inside workspace' });

        const normal = runScenario('normal', 30);
        const place = s.placeObjectPose.position;
        const distance = Math.hypot(
            normal.object.x - place.x,
            normal.object.z - place.z);
        check(
            normal.state === 'SUCCESS' &&
            normal.objectBottom >= s.TRAY_HEIGHT - 0.005 &&
            distance < 0.01 &&
            normal.speed < 0.02 &&
            normal.contacts.every(contact => !contact),
            'The normal task did not leave the object on the tray.',
            normal);
        check(
            normal.minimumGripperClearance > 0.015 &&
            normal.maximumSlip < 0.02,
            'The gripper penetrated the tray or slipped excessively.',
            normal);
        results.push({
            test: 'Normal physical pick and place',
            elapsed: normal.elapsed,
            distance,
            clearance: normal.minimumGripperClearance,
            slip: normal.maximumSlip
        });

        for (const name of ['low-force', 'heavy']) {
            const result = runScenario(name, 12);
            check(
                result.state === 'FAIL' &&
                result.failure === 'Object was not grasped',
                name + ' did not fail at grasp verification.',
                result);
            results.push({
                test: name + ' failure',
                elapsed: result.elapsed
            });
        }

        s.scenario = 'normal';
        s.resetSimulation();
        s.setDemo(true);
        s.advanceFixed(8, () => s.task.state === 'TRANSFER');
        s.setDemo(false);
        const elapsed = s.task.elapsed;
        s.advanceFixed(2);
        const command = s.commandAngles();
        s.advanceFixed(1);
        check(
            s.task.paused &&
            s.task.elapsed === elapsed &&
            Math.max(...command.map((value, index) =>
                Math.abs(value - s.commandAngles()[index]))) < 0.001,
            'Pause did not freeze the task command.');
        s.task.step();
        s.advanceFixed(s.TIME_STEP);
        check(
            s.task.elapsed > elapsed,
            'Step Task did not advance once.');
        results.push({ test: 'Pause and one-step task' });

        s.resetSimulation();
        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 20; index++) {
            s.resetSimulation();
        }
        check(
            JSON.stringify(s.counts()) === first,
            'Reset leaked scene resources.',
            [first, s.counts()]);
        check(
            s.task.state === 'HOME' &&
            s.autoDemo &&
            document.getElementById('demo').checked,
            'Reset did not restore task defaults.');
        results.push({ test: 'Twenty clean resets', counts: s.counts() });
        console.table(results);
        return results;
    } finally {
        s.scenario = 'normal';
        s.resetSimulation();
        s.startLoop();
    }
}
