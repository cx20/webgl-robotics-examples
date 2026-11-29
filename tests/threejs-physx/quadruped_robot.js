// Run from the three.js + PhysX Quadruped Robot sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page.
export function runQuadrupedRobotTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message) {
        if (!condition) {
            throw new Error(message);
        }
    }
    function advance(seconds, inspect) {
        for (let i = 0; i < Math.round(seconds / s.TIME_STEP); i++) {
            s.world.step();
            if (inspect) {
                inspect();
            }
        }
        s.updateReadouts();
    }
    function runScenario(name, seconds) {
        s.scenario = name;
        s.resetSimulation();
        s.setDemo(true);
        let maximumMass = 0;
        let maximumContacts = 0;
        let minimumContacts = 4;
        let maximumPitch = 0;
        const speedSamples = [];
        for (let i = 0; i < seconds / s.TIME_STEP && s.task.active; i++) {
            s.world.step();
            const contacts = s.robot.legs.filter(function (leg) { return leg.contact; }).length;
            maximumContacts = Math.max(maximumContacts, contacts);
            minimumContacts = Math.min(minimumContacts, contacts);
            maximumMass = Math.max(maximumMass,
                s.robot.chassisBody.actor.getMass());
            maximumPitch = Math.max(maximumPitch,
                Math.abs(s.robot.chassis.rotationQuaternion.toEulerAngles().x));
            if (i > 5 / s.TIME_STEP && i % 12 === 0) {
                speedSamples.push(s.bodyVelocity(s.robot.chassisBody).length());
            }
        }
        s.updateReadouts();
        const speedRms = speedSamples.length
            ? Math.sqrt(speedSamples.reduce(function (sum, value) {
                return sum + value * value;
            }, 0) / speedSamples.length) : 0;
        return {
            state: s.task.state,
            failure: s.task.lastFailure,
            elapsed: s.task.elapsed,
            successes: s.task.successes,
            forwardDistance: s.robot.chassis.position.z,
            commandedDistance: s.gaitGenerator.state.commandedDistance,
            slipDistance: s.slipDistance,
            maximumPitch: maximumPitch,
            bodyHeight: s.robot.chassis.position.y,
            bodySpeed: s.bodyVelocity(s.robot.chassisBody).length(),
            pitch: s.robot.chassis.rotationQuaternion.toEulerAngles().x,
            contacts: s.robot.legs.filter(function (leg) { return leg.contact; }).length,
            maximumContacts: maximumContacts,
            minimumContacts: minimumContacts,
            maximumMass: maximumMass,
            speedRms: speedRms
        };
    }
    s.stopLoop();
    try {
        const home = QuadrupedKinematics.home;
        const homePose = QuadrupedKinematics.forward(home.hip, home.knee);
        const homeIk = QuadrupedKinematics.inverse(homePose.foot.z, homePose.foot.y);
        check(home.reachable && homeIk.reachable &&
            Math.abs(homeIk.hip - home.hip) < 0.001 &&
            Math.abs(homeIk.knee - home.knee) < 0.001,
            'Quadruped 2-link foot IK did not round trip.');
        const unreachable = QuadrupedKinematics.inverse(1.5, -0.4);
        check(!unreachable.reachable, 'Unreachable foot target was accepted.');
        results.push({
            test: 'Two-link leg IK',
            homeHipKneeDegrees: [home.hip, home.knee],
            unreachableRejected: true
        });

        s.scenario = 'normal';
        s.resetSimulation();
        s.setDemo(false);
        s.gait = 'stand';
        advance(8);
        const standContacts = s.robot.legs.filter(function (leg) { return leg.contact; }).length;
        check(standContacts === 4 &&
            Math.abs(s.robot.chassis.position.y - s.BODY_HEIGHT) < 0.02 &&
            Math.abs(s.robot.chassis.position.z) < 0.02 &&
            Math.abs(s.robot.chassis.rotationQuaternion.toEulerAngles().x) < 0.02 &&
            s.bodyVelocity(s.robot.chassisBody).length() < 0.02,
            'Four-foot stand did not settle with balanced contacts.');
        results.push({
            test: 'Stable stand',
            contacts: standContacts,
            bodyHeightMeters: s.robot.chassis.position.y,
            bodySpeedMetersPerSecond:
                s.bodyVelocity(s.robot.chassisBody).length()
        });

        const normal = runScenario('normal', 45);
        check(normal.state === 'SUCCESS' &&
            normal.forwardDistance > 2.5 &&
            normal.forwardDistance > 0.8 * normal.commandedDistance &&
            normal.forwardDistance < 1.3 * normal.commandedDistance &&
            normal.contacts === 4 && normal.maximumPitch < 0.03 &&
            normal.slipDistance < 0.10 &&
            normal.bodySpeed < 0.05 && normal.speedRms < 0.15,
            'Normal Crawl/Trot sequence did not complete a stable forward walk. ' + JSON.stringify(normal));
        results.push({
            test: 'Crawl and Trot forward walk',
            cycleSeconds: normal.elapsed,
            forwardDistanceMeters: normal.forwardDistance,
            commandedDistanceMeters: normal.commandedDistance,
            stanceFootSlipMeters: normal.slipDistance,
            contacts: normal.contacts,
            maximumPitchRadians: normal.maximumPitch,
            settledBodySpeedMetersPerSecond: normal.bodySpeed,
            walkingSpeedRmsMetersPerSecond: normal.speedRms
        });

        const payload = runScenario('payload', 45);
        check(payload.state === 'SUCCESS' && payload.maximumMass >= 9.5 &&
            payload.forwardDistance > 0.8 * payload.commandedDistance,
            'Payload scenario did not walk with the 4 kg added mass. ' + JSON.stringify(payload));
        results.push({
            test: 'Payload gait',
            maximumMassKg: payload.maximumMass,
            cycleSeconds: payload.elapsed
        });

        const lowFriction = runScenario('low-friction', 35);
        check(lowFriction.state === 'FAIL' &&
            lowFriction.failure === 'Feet slipped during crawl' &&
            lowFriction.slipDistance > 0.3,
            'Low-friction scenario did not fail the crawl. ' + JSON.stringify(lowFriction));
        results.push({
            test: 'Low-friction failure',
            failure: lowFriction.failure,
            stanceFootSlipMeters: lowFriction.slipDistance,
            elapsedSeconds: lowFriction.elapsed
        });

        const lowTorque = runScenario('low-torque', 12);
        check(lowTorque.state === 'FAIL' &&
            lowTorque.failure === 'Joint torque was insufficient to stand' &&
            lowTorque.bodyHeight < s.BODY_HEIGHT - 0.15,
            'Low-torque scenario did not fail standing. ' + JSON.stringify(lowTorque));
        results.push({
            test: 'Low-torque failure',
            failure: lowTorque.failure,
            elapsedSeconds: lowTorque.elapsed
        });

        s.scenario = 'normal';
        s.resetSimulation();
        s.task.pause();
        const before = s.task.elapsed;
        advance(2);
        check(s.task.elapsed === before, 'Paused task advanced its state machine.');
        s.task.step();
        s.world.step();
        check(s.task.elapsed > before, 'Step Task did not advance the paused state machine.');
        results.push({ test: 'Pause and step controls', passed: true });

        s.resetSimulation();
        s.setDemo(true);
        let maxPosition = 0;
        advance(600, function () {
            for (const body of s.robot.bodies) {
                const pose = body.actor.getGlobalPose().p;
                const position = Math.hypot(pose.x, pose.y, pose.z);
                const turn = body.dynamic ? body.actor.getAngularVelocity() : { x: 0, y: 0, z: 0 };
                const speed = Math.hypot(turn.x, turn.y, turn.z);
                check(Number.isFinite(position) && Number.isFinite(speed),
                    'Quadruped produced a non-finite state.');
                maxPosition = Math.max(maxPosition, position);
            }
        });
        check(maxPosition < 8, 'Quadruped state diverged.');
        results.push({ test: 'Ten simulated minutes', maximumPositionMeters: maxPosition });

        s.resetSimulation();
        const first = JSON.stringify(s.counts());
        for (let i = 0; i < 20; i++) {
            s.resetSimulation();
            s.setDemo(false);
        }
        s.resetSimulation();
        check(JSON.stringify(s.counts()) === first, 'Reset leaked quadruped shapes or meshes. ' + first + ' ' + JSON.stringify(s.counts()));
        check(s.task.state === 'STAND' && s.task.successes === 0 && s.task.failures === 0 &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked,
            'Reset did not restore Quadruped defaults.');
        results.push({ test: 'Twenty resets', counts: JSON.parse(first) });

        console.table(results);
        return results;
    } finally {
        s.scenario = 'normal';
        s.resetSimulation();
        s.startLoop();
    }
}
