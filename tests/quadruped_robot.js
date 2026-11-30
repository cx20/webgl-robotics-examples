// Run from the Quadruped Robot sample's browser console; no test framework or build is required.
export function runQuadrupedRobotTests() {
    const results = [];
    function check(condition, message) {
        if (!condition) {
            throw new Error(message);
        }
    }
    function advance(seconds, inspect) {
        for (let i = 0; i < Math.round(seconds / TIME_STEP); i++) {
            scene._advancePhysicsEngineStep(TIME_STEP * 1000);
            if (inspect) {
                inspect();
            }
        }
        updateReadouts();
    }
    function runScenario(name, seconds) {
        scenario = name;
        resetSimulation();
        setDemo(true);
        let maximumMass = 0;
        let maximumContacts = 0;
        let minimumContacts = 4;
        let maximumPitch = 0;
        const speedSamples = [];
        for (let i = 0; i < seconds / TIME_STEP && task.active; i++) {
            scene._advancePhysicsEngineStep(TIME_STEP * 1000);
            const contacts = robot.legs.filter(function (leg) { return leg.contact; }).length;
            maximumContacts = Math.max(maximumContacts, contacts);
            minimumContacts = Math.min(minimumContacts, contacts);
            maximumMass = Math.max(maximumMass,
                robot.chassisAggregate.body.getMassProperties().mass);
            maximumPitch = Math.max(maximumPitch,
                Math.abs(robot.chassis.rotationQuaternion.toEulerAngles().x));
            if (i > 5 / TIME_STEP && i % 12 === 0) {
                speedSamples.push(robot.chassisAggregate.body.getLinearVelocity().length());
            }
        }
        updateReadouts();
        const speedRms = speedSamples.length
            ? Math.sqrt(speedSamples.reduce(function (sum, value) {
                return sum + value * value;
            }, 0) / speedSamples.length) : 0;
        return {
            state: task.state,
            failure: task.lastFailure,
            elapsed: task.elapsed,
            successes: task.successes,
            forwardDistance: robot.chassis.position.z,
            commandedDistance: gaitGenerator.state.commandedDistance,
            slipDistance: slipDistance,
            maximumPitch: maximumPitch,
            bodyHeight: robot.chassis.position.y,
            bodySpeed: robot.chassisAggregate.body.getLinearVelocity().length(),
            pitch: robot.chassis.rotationQuaternion.toEulerAngles().x,
            contacts: robot.legs.filter(function (leg) { return leg.contact; }).length,
            maximumContacts: maximumContacts,
            minimumContacts: minimumContacts,
            maximumMass: maximumMass,
            speedRms: speedRms
        };
    }
    engine.stopRenderLoop();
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

        scenario = 'normal';
        resetSimulation();
        setDemo(false);
        gait = 'stand';
        advance(8);
        const standContacts = robot.legs.filter(function (leg) { return leg.contact; }).length;
        check(standContacts === 4 &&
            Math.abs(robot.chassis.position.y - BODY_HEIGHT) < 0.02 &&
            Math.abs(robot.chassis.position.z) < 0.02 &&
            Math.abs(robot.chassis.rotationQuaternion.toEulerAngles().x) < 0.02 &&
            robot.chassisAggregate.body.getLinearVelocity().length() < 0.02,
            'Four-foot stand did not settle with balanced contacts.');
        results.push({
            test: 'Stable stand',
            contacts: standContacts,
            bodyHeightMeters: robot.chassis.position.y,
            bodySpeedMetersPerSecond:
                robot.chassisAggregate.body.getLinearVelocity().length()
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
            lowTorque.bodyHeight < BODY_HEIGHT - 0.15,
            'Low-torque scenario did not fail standing. ' + JSON.stringify(lowTorque));
        results.push({
            test: 'Low-torque failure',
            failure: lowTorque.failure,
            elapsedSeconds: lowTorque.elapsed
        });

        scenario = 'normal';
        resetSimulation();
        task.pause();
        const before = task.elapsed;
        advance(2);
        check(task.elapsed === before, 'Paused task advanced its state machine.');
        task.step();
        scene._advancePhysicsEngineStep(TIME_STEP * 1000);
        check(task.elapsed > before, 'Step Task did not advance the paused state machine.');
        results.push({ test: 'Pause and step controls', passed: true });

        resetSimulation();
        setDemo(true);
        let maxPosition = 0;
        advance(600, function () {
            for (const aggregate of robot.aggregates) {
                const position = aggregate.transformNode.position.length();
                const speed = aggregate.body.getAngularVelocity().length();
                check(Number.isFinite(position) && Number.isFinite(speed),
                    'Quadruped produced a non-finite state.');
                maxPosition = Math.max(maxPosition, position);
            }
        });
        check(maxPosition < 8, 'Quadruped state diverged.');
        results.push({ test: 'Ten simulated minutes', maximumPositionMeters: maxPosition });

        for (let i = 0; i < 20; i++) {
            resetSimulation();
            setDemo(false);
        }
        resetSimulation();
        check(scene.getPhysicsEngine().getBodies().length === 15 && scene.meshes.length === 26,
            'Reset leaked quadruped bodies or meshes.');
        check(task.state === 'STAND' && task.successes === 0 && task.failures === 0 &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked,
            'Reset did not restore Quadruped defaults.');
        results.push({ test: 'Twenty resets', passed: true });
        // The physics viewer draws every body at the size of its collision
        // shape. It draws a Havok box or cylinder shape without its rounded
        // edges: a box 15 mm smaller on every side. The sample therefore
        // uses convex hulls.
        {
            let smallestRatio = 1;
            let bodies = 0;
            for (const body of scene.getPhysicsEngine().getBodies()) {
                const points = body.getGeometry().positions;
                const box = body.shape.getBoundingBox();
                ['x', 'y', 'z'].forEach(function (axis, offset) {
                    const size = box.maximum[axis] - box.minimum[axis];
                    // A flat ground has no thickness.
                    if (size < 0.001) {
                        return;
                    }
                    let low = Infinity;
                    let high = -Infinity;
                    for (let index = offset; index < points.length; index += 3) {
                        low = Math.min(low, points[index]);
                        high = Math.max(high, points[index]);
                    }
                    smallestRatio = Math.min(smallestRatio, (high - low) / size);
                });
                bodies++;
            }
            check(bodies > 0 && smallestRatio > 0.95,
                'The physics viewer draws a collision shape smaller than it is.', [bodies, smallestRatio]);
            results.push({ test: 'Size of the drawn physics shapes', bodies: bodies, smallestRatio: smallestRatio });
        }
        console.table(results);
        return results;
    } finally {
        scenario = 'normal';
        resetSimulation();
        engine.runRenderLoop(function () { scene.render(); });
    }
}
