export function runVacuumGripperTests() {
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
        let sawFixed = false;
        let sawContact = false;
        s.advanceFixed(seconds, () => {
            if (s.robot.vacuum.holdJoint) {
                sawFixed = s.robot.vacuum.holdJoint.type() ===
                    s.RAPIER.JointType.Fixed;
            }
            sawContact ||= s.cupContact;
            return !s.task.active;
        });
        const metrics = s.getVacuumMetrics();
        const object = s.robot.vacuum.objectBody.getPosition();
        return {
            state: s.task.state,
            failure: s.task.lastFailure,
            elapsed: s.task.elapsed,
            object,
            bottom: s.bodyBottom(s.robot.vacuum.objectBody),
            speed: s.robot.vacuum.objectBody.rigidbody.linearVelocity.length(),
            contact: sawContact,
            sawFixed,
            hold: Boolean(s.robot.vacuum.holdJoint),
            metrics
        };
    }
    s.stopLoop();
    try {
        const normal = runScenario('normal', 30);
        const expectedForce =
            s.vacuumPressureKPa * 1000 *
            Math.PI * Math.pow(s.CUP_DIAMETER / 2, 2) *
            s.effectiveEfficiency;
        const distance = Math.hypot(
            normal.object.x - s.placeObjectPose.position.x,
            normal.object.z - s.placeObjectPose.position.z);
        check(
            normal.state === 'SUCCESS' &&
            normal.sawFixed &&
            !normal.hold &&
            distance < 0.02 &&
            Math.abs(normal.bottom - s.TRAY_HEIGHT) < 0.005 &&
            normal.speed < 0.02,
            'Normal vacuum placement did not release on the tray.',
            normal);
        check(
            Math.abs(expectedForce - normal.metrics.maxForce) < 0.01,
            'Suction force did not equal pressure times cup area and efficiency.');
        results.push({
            test: 'Rapier Fixed-joint vacuum grasp',
            distance,
            force: normal.metrics.maxForce,
            elapsed: normal.elapsed
        });

        for (const [scenario, failure] of [
            ['low-pressure', 'Insufficient suction force'],
            ['heavy', 'Insufficient suction force'],
            ['leaky', 'Vacuum leak released the payload'],
            ['off-angle', 'No usable vacuum seal']
        ]) {
            const result = runScenario(scenario, 28);
            check(
                result.state === 'FAIL' &&
                result.failure === failure,
                scenario + ' did not fail through the suction check.',
                result);
            if (scenario === 'off-angle') {
                check(
                    result.contact,
                    'The off-angle cup never contacted the payload.');
            }
            results.push({
                test: scenario + ' failure',
                failure: result.failure,
                elapsed: result.elapsed
            });
        }

        s.scenario = 'normal';
        s.resetSimulation();
        s.setDemo(true);
        s.advanceFixed(8, () => s.task.state === 'TRANSFER');
        s.setDemo(false);
        s.advanceFixed(0.5);
        const held = Boolean(s.robot.vacuum.holdJoint);
        const elapsed = s.task.elapsed;
        s.advanceFixed(2);
        check(
            held &&
            Boolean(s.robot.vacuum.holdJoint) &&
            s.task.elapsed === elapsed,
            'Pause released the payload or advanced time.');
        s.task.step();
        s.advanceFixed(s.TIME_STEP);
        check(
            s.task.elapsed > elapsed,
            'Step Task did not advance once.');
        results.push({ test: 'Pause and step while attached' });

        s.resetSimulation();
        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 20; index++) {
            s.resetSimulation();
        }
        check(
            JSON.stringify(s.counts()) === first,
            'Reset leaked a vacuum joint or render entity.',
            [first, s.counts()]);
        check(
            s.autoDemo &&
            !s.vacuumEnabled &&
            !s.robot.vacuum.holdJoint &&
            document.getElementById('shapes').checked,
            'Reset did not restore vacuum defaults.');
        results.push({ test: 'Twenty clean resets', counts: s.counts() });
        console.table(results);
        return results;
    } finally {
        s.scenario = 'normal';
        s.resetSimulation();
        s.startLoop();
    }
}
