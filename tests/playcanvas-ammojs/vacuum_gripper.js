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
        let sawJoint = false;
        let maximumCupClearance = -Infinity;
        s.advanceFixed(seconds, () => {
            sawJoint ||= Boolean(s.robot.vacuum.holdJoint);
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
            contact: s.cupContact, sawJoint, hold: Boolean(s.robot.vacuum.holdJoint),
            metrics, maximumCupClearance
        };
    }
    s.stopLoop();
    try {
        const normal = runScenario('normal', 30);
        const expectedForce = s.vacuumPressureKPa * 1000 *
            Math.PI * Math.pow(s.CUP_DIAMETER / 2, 2) * s.effectiveEfficiency;
        const distance = Math.hypot(normal.object.x - s.placeObjectPose.position.x,
            normal.object.z - s.placeObjectPose.position.z);
        check(normal.state === 'SUCCESS' && normal.sawJoint && !normal.hold &&
            distance < 0.02 && Math.abs(normal.bottom - s.TRAY_HEIGHT) < 0.005 &&
            normal.speed < 0.02, 'Normal vacuum placement did not release on the tray.', normal);
        check(Math.abs(expectedForce - normal.metrics.maxForce) < 0.01,
            'Suction force did not match pressure times cup area and efficiency.');
        results.push({ test: 'Normal fixed-joint vacuum grasp', distance,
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

        s.scenario = 'normal';
        s.resetSimulation();
        s.setDemo(true);
        s.advanceFixed(8, () => !(s.task.state === 'TRANSFER'));
        s.setDemo(false);
        const held = Boolean(s.robot.vacuum.holdJoint);
        const elapsed = s.task.elapsed;
        s.advanceFixed(2);
        check(held && Boolean(s.robot.vacuum.holdJoint) &&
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
        check(s.autoDemo && !s.vacuumEnabled && !s.robot.vacuum.holdJoint &&
            document.getElementById('shapes').checked,
        'Reset did not restore vacuum defaults.');
        results.push({ test: 'Twenty resets', counts: s.counts() });
        console.table(results);
        return results;
    } finally {
        s.scenario = 'normal';
        s.resetSimulation();
        s.startLoop();
    }
}
