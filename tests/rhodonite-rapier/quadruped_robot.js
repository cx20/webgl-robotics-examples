// Run from the Rhodonite + Rapier Quadruped Robot sample's browser console.
export function runQuadrupedRobotTests() {
    const s = window.sample;
    const k = s.QuadrupedKinematics;
    const results = [];
    function check(condition, message, detail) {
        if (!condition) throw new Error(message +
            (detail === undefined ? '' : ' ' + JSON.stringify(detail)));
    }
    function pitch(record) {
        const q = record.getRotation();
        return Math.atan2(
            2 * (q.w * q.x + q.y * q.z),
            1 - 2 * (q.x * q.x + q.y * q.y));
    }
    function speed(record) {
        const v = record.body.linvel();
        return Math.hypot(v.x, v.y, v.z);
    }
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
                Math.abs(pitch(s.robot.chassisBody)));
            return s.task.active;
        });
        const point = s.robot.chassisBody.getPosition();
        return {
            state: s.task.state,
            failure: s.task.lastFailure,
            elapsed: s.task.elapsed,
            forward: point.z,
            commanded: s.gaitGenerator.state.commandedDistance,
            slip: s.slipDistance,
            height: point.y,
            pitch: maximumPitch,
            speed: speed(s.robot.chassisBody),
            contacts: s.robot.legs.filter(function (leg) {
                return leg.contact;
            }).length,
            maximumMass
        };
    }
    s.stopLoop();
    try {
        const homePose = k.forward(k.home.hip, k.home.knee);
        const roundTrip = k.inverse(homePose.foot.z, homePose.foot.y);
        check(k.home.reachable && roundTrip.reachable &&
            Math.abs(roundTrip.hip - k.home.hip) < 0.001 &&
            Math.abs(roundTrip.knee - k.home.knee) < 0.001,
        'Quadruped two-link IK did not round trip.');
        check(!k.inverse(1.5, -0.4).reachable,
            'Unreachable quadruped target was accepted.');
        results.push({ test: 'Two-link leg IK', passed: true });

        s.scenario = 'normal';
        s.resetSimulation();
        s.setDemo(false);
        s.gait = 'stand';
        s.advanceFixed(8);
        const stand = s.robot.chassisBody.getPosition();
        check(s.robot.legs.every(function (leg) { return leg.contact; }) &&
            Math.abs(stand.y - s.BODY_HEIGHT) < 0.035 &&
            Math.abs(stand.z) < 0.14 &&
            speed(s.robot.chassisBody) < 0.06,
        'Four-foot physical stand did not settle.', {
            point: stand, speed: speed(s.robot.chassisBody)
        });
        results.push({ test: 'Physical four-foot stand', passed: true });

        const normal = runScenario('normal', 48);
        check(normal.state === 'SUCCESS' &&
            normal.forward > 1.6 &&
            normal.forward > 0.68 * normal.commanded &&
            normal.forward < 1.32 * normal.commanded &&
            normal.contacts === 4 &&
            normal.pitch < 0.08 &&
            normal.slip < 0.25 &&
            normal.speed < 0.10,
        'The Crawl/Trot task did not complete stably.', normal);
        check(s.counts().bodies === 14 &&
            s.counts().joints === 13,
        'Quadruped body or joint counts changed.', s.counts());
        results.push({ test: 'Crawl and Trot gait', result: normal });

        const payload = runScenario('payload', 50);
        check(payload.state === 'SUCCESS' &&
            payload.maximumMass >= 9.5 &&
            payload.forward > 0.65 * payload.commanded &&
            payload.slip < 0.28,
        'Payload gait failed.', payload);
        results.push({ test: 'Payload gait', result: payload });

        const lowFriction = runScenario('low-friction', 40);
        check(lowFriction.state === 'FAIL' &&
            lowFriction.failure.indexOf('Feet slipped') === 0,
        'Low foot friction did not report a slip failure.',
        lowFriction);
        results.push({ test: 'Low-friction failure', result: lowFriction });

        const lowTorque = runScenario('low-torque', 14);
        check(lowTorque.state === 'FAIL' &&
            lowTorque.failure === 'Joint torque was insufficient to stand' &&
            lowTorque.height < s.BODY_HEIGHT - 0.12,
        'Low joint torque did not collapse the quadruped.',
        lowTorque);
        results.push({ test: 'Low-torque failure', result: lowTorque });

        s.scenario = 'normal';
        s.resetSimulation();
        s.task.pause();
        const elapsed = s.task.elapsed;
        s.advanceFixed(2);
        check(s.task.elapsed === elapsed, 'Paused task advanced.');
        s.task.step();
        s.advanceFixed(s.TIME_STEP);
        check(s.task.elapsed > elapsed, 'Step Task did not advance.');
        results.push({ test: 'Pause and step', passed: true });

        const counts = JSON.stringify(s.counts());
        for (let index = 0; index < 5; index++) {
            s.resetSimulation();
            s.setDemo(false);
        }
        s.resetSimulation();
        check(JSON.stringify(s.counts()) === counts,
            'Quadruped reset leaked objects.', [counts, s.counts()]);
        check(s.task.state === 'STAND' &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            document.getElementById('status').textContent.startsWith(
                s.renderer),
        'Quadruped defaults or renderer status are incorrect.');
        results.push({
            test: 'Reset cleanup and renderer',
            counts: JSON.parse(counts),
            renderer: s.renderer
        });
        console.table(results);
        return results;
    } finally {
        s.scenario = 'normal';
        s.resetSimulation();
        s.startLoop();
    }
}
