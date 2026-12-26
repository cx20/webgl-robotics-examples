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
    // Balance: 'control', 'no-steps' (without capture steps) and 'none' walk
    // without a guide, 'guide' with it.
    function choose(balance, terrain) {
        document.getElementById('balance').value = balance || 'control';
        document.getElementById('terrain').value = terrain || 'flat';
    }
    function runScenario(name, seconds, balance, terrain) {
        choose(balance, terrain);
        s.scenario = name;
        s.resetSimulation();
        s.setDemo(true);
        let maximumMass = 0;
        let maximumContacts = 0;
        let minimumContacts = 4;
        let maximumPitch = 0;
        let maximumTilt = 0;
        let maximumHeading = 0;
        let maximumOffset = 0;
        let tiltSum = 0;
        let ticks = 0;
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
            const attitude = QuadrupedBalance.attitude(s.robot.chassis.rotationQuaternion);
            maximumTilt = Math.max(maximumTilt, Math.abs(attitude.pitch), Math.abs(attitude.roll));
            maximumHeading = Math.max(maximumHeading, Math.abs(attitude.yaw));
            maximumOffset = Math.max(maximumOffset, Math.abs(s.robot.chassis.position.x));
            tiltSum += attitude.pitch * attitude.pitch + attitude.roll * attitude.roll;
            ticks++;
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
            maximumTilt: maximumTilt,
            maximumHeading: maximumHeading,
            maximumOffset: maximumOffset,
            tiltRms: Math.sqrt(tiltSum / ticks),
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

        // The shared balance control, without physics: the signs of the angles
        // and of its reactions in the frame +X right, +Y up, +Z forward.
        {
            const half = 0.05;
            const turn = function (axis) {
                const q = { x: 0, y: 0, z: 0, w: Math.cos(half) };
                q[axis] = Math.sin(half);
                return q;
            };
            check(Math.abs(QuadrupedBalance.attitude(turn('x')).pitch - 0.1) < 1e-9 &&
                Math.abs(QuadrupedBalance.attitude(turn('y')).yaw - 0.1) < 1e-9 &&
                Math.abs(QuadrupedBalance.attitude(turn('z')).roll - 0.1) < 1e-9,
            'Pitch, yaw or roll has the wrong axis or sign.');
            const react = function (rotation) {
                const controller = QuadrupedBalance.create({
                    geometry: QuadrupedKinematics.geometry, legs: QuadrupedKinematics.legs,
                    masses: { upper: 0.6, lower: 0.4, foot: 0.2 }
                });
                const pattern = QuadrupedGait.patterns.crawl;
                let targets;
                for (let i = 0; i < 480; i++) {
                    targets = [0, 1, 2, 3].map(function () { return { relativeZ: 0.05, lift: 0 }; });
                    controller.update(1 / 240, targets, { gait: 'crawl', duty: 0.8, scale: 1, settled: false, cycle: 0 },
                        pattern, 0.18, 0.5, { mass: 6, x: 0, rotation: rotation, angularVelocity: { x: 0, y: 0, z: 0 } });
                }
                return targets;
            };
            const noseDown = react(turn('x'));
            const rightUp = react(turn('z'));
            const turnedRight = react(turn('y'));
            check(noseDown[0].lift < -0.01 && noseDown[2].lift > 0.01 &&
                rightUp[0].lift < -0.01 && rightUp[1].lift > 0.01,
            'The legs on the low side do not get longer.');
            check(turnedRight[0].relativeZ < turnedRight[1].relativeZ - 0.005,
                'The steps do not turn the robot back to its heading.');
            results.push({ test: 'Signs of the balance control', passed: true });
        }

        choose();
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

        const normal = runScenario('normal', 45, 'guide');
        check(normal.state === 'SUCCESS' &&
            normal.forwardDistance > 2.5 &&
            normal.forwardDistance > 0.8 * normal.commandedDistance &&
            normal.forwardDistance < 1.3 * normal.commandedDistance &&
            normal.contacts === 4 && normal.maximumPitch < 0.03 &&
            normal.slipDistance < 0.10 &&
            normal.bodySpeed < 0.05 && normal.speedRms < 0.15,
            'Normal Crawl/Trot sequence did not complete a stable forward walk. ' + JSON.stringify(normal));
        results.push({
            test: 'Crawl and Trot forward walk on the guide',
            cycleSeconds: normal.elapsed,
            forwardDistanceMeters: normal.forwardDistance,
            commandedDistanceMeters: normal.commandedDistance,
            stanceFootSlipMeters: normal.slipDistance,
            contacts: normal.contacts,
            maximumPitchRadians: normal.maximumPitch,
            settledBodySpeedMetersPerSecond: normal.bodySpeed,
            walkingSpeedRmsMetersPerSecond: normal.speedRms
        });

        // Without a guide: the balance control walks on every terrain.
        const free = {};
        for (const terrain of ['flat', 'slope', 'step', 'rough']) {
            const walk = runScenario('normal', 45, 'control', terrain);
            check(walk.state === 'SUCCESS' && walk.contacts === 4 &&
                walk.forwardDistance > 0.8 * walk.commandedDistance &&
                walk.maximumTilt < 0.08 && walk.maximumHeading < 0.1 && walk.maximumOffset < 0.15,
            'The robot did not walk without the guide on the terrain ' + terrain + '. ' + JSON.stringify(walk));
            free[terrain] = walk;
        }
        const loose = runScenario('normal', 45, 'none');
        check(loose.tiltRms > 3 * free.flat.tiltRms && loose.slipDistance > 2 * free.flat.slipDistance,
            'The balance control does not steady the walk. ' + JSON.stringify([free.flat, loose]));
        results.push({
            test: 'Walk without a guide',
            forwardDistanceMeters: free.flat.forwardDistance,
            commandedDistanceMeters: free.flat.commandedDistance,
            stanceFootSlipMeters: free.flat.slipDistance,
            tiltRmsRadians: free.flat.tiltRms,
            tiltRmsWithoutControlRadians: loose.tiltRms,
            maximumTiltRadians: Object.values(free).map(function (walk) { return walk.maximumTilt; }),
            maximumHeadingRadians: Object.values(free).map(function (walk) { return walk.maximumHeading; }),
            maximumOffsetMeters: Object.values(free).map(function (walk) { return walk.maximumOffset; })
        });

        // Without a push the capture steps do not change the normal walk.
        const noSteps = runScenario('normal', 45, 'no-steps');
        check(noSteps.forwardDistance === free.flat.forwardDistance && noSteps.maximumTilt === free.flat.maximumTilt,
            'The capture steps change the walk without a push. ' + JSON.stringify([free.flat, noSteps]));
        results.push({ test: 'Walk without capture steps', forwardDistanceMeters: noSteps.forwardDistance });

        // Pushed back and forward during the walk. Without capture steps the
        // robot falls.
        const pushed = runScenario('pushed', 60);
        const recoveries = s.footsteps.state.recoveries;
        const pushedNoSteps = runScenario('pushed', 60, 'no-steps');
        check(pushed.state === 'SUCCESS' && pushed.maximumTilt < 0.2 && recoveries >= 2,
            'The robot did not catch itself after the pushes. ' + JSON.stringify(pushed));
        check(pushedNoSteps.failure === 'Body tipped over',
            'The pushes do not tip the robot over without capture steps. ' + JSON.stringify(pushedNoSteps));
        results.push({
            test: 'Pushed walk',
            maximumTiltRadians: pushed.maximumTilt,
            maximumHeadingRadians: pushed.maximumHeading,
            maximumOffsetMeters: pushed.maximumOffset,
            recoveries: recoveries,
            withoutCaptureSteps: pushedNoSteps.failure
        });

        // One push as from the buttons of the page.
        const push = function (balance, gaitName, strength, degrees) {
            choose(balance);
            s.scenario = 'normal';
            s.resetSimulation();
            s.setDemo(false);
            s.gait = gaitName;
            const before = gaitName === 'stand' ? 1 : 4.4;
            advance(before);
            s.pushes.push(strength * Math.sin(degrees * Math.PI / 180), strength * Math.cos(degrees * Math.PI / 180));
            const result = { tilt: 0, rise: 0, air: 0 };
            let ticks = Math.round(before / s.TIME_STEP);
            let air = 0;
            advance(8, function () {
                ticks++;
                const attitude = QuadrupedBalance.attitude(s.robot.chassis.rotationQuaternion);
                result.tilt = Math.max(result.tilt, Math.abs(attitude.pitch), Math.abs(attitude.roll));
                result.rise = Math.max(result.rise, s.robot.chassis.position.y - s.BODY_HEIGHT);
                air = s.robot.legs.some(function (leg) { return ticks - leg.lastContactTick <= 1; }) ? 0 : air + 1;
                result.air = Math.max(result.air, air * s.TIME_STEP);
            });
            result.up = result.tilt < 0.5;
            result.yaw = Math.abs(QuadrupedBalance.attitude(s.robot.chassis.rotationQuaternion).yaw);
            result.calm = result.up && !s.footsteps.state.recovering && result.yaw < 0.1;
            return result;
        };
        const caught = [];
        let noStepsUp = 0;
        for (const gaitName of ['stand', 'crawl', 'trot']) {
            for (let degrees = 0; degrees < 360; degrees += 45) {
                caught.push(push('control', gaitName, 20, degrees));
                noStepsUp += push('no-steps', gaitName, 20, degrees).up;
            }
        }
        const calm = caught.filter(function (result) { return result.calm; });
        const largest = function (name) { return Math.max(...calm.map(function (result) { return result[name]; })); };
        check(calm.length >= 22 && noStepsUp <= 20, 'The capture steps do not catch enough pushes: ' +
            calm.length + ' of 24, without them ' + noStepsUp + '.');
        check(largest('rise') < 0.14 && largest('air') < 0.3,
            'The robot jumps after a push: ' + JSON.stringify([largest('rise'), largest('air')]));
        results.push({
            test: 'Pushes of 20 N s',
            caught: calm.length + ' / 24',
            withoutCaptureSteps: noStepsUp + ' / 24',
            maximumTiltRadians: largest('tilt'),
            maximumRiseMeters: largest('rise'),
            longestTimeOffTheFloorSeconds: largest('air')
        });

        // The limit for a recovery follows the rocking of the last half cycles. A
        // push across the end of a half cycle (5 s) must not count as rocking.
        const acrossHalf = function (confirm) {
            const usual = s.footsteps.settings.confirm;
            s.footsteps.settings.confirm = confirm === undefined ? usual : confirm;
            const starts = [];
            for (const degrees of [100, 280]) {
                for (const ticks of [21, 18, 15]) {
                    choose();
                    s.scenario = 'normal';
                    s.resetSimulation();
                    s.setDemo(false);
                    s.gait = 'trot';
                    advance(5 - ticks * s.TIME_STEP);
                    s.pushes.push(20 * Math.sin(degrees * Math.PI / 180), 20 * Math.cos(degrees * Math.PI / 180));
                    let elapsed = 0;
                    let started = 1;
                    advance(0.5, function () {
                        elapsed += s.TIME_STEP;
                        if (s.footsteps.state.recovering) {
                            started = Math.min(started, elapsed);
                        }
                    });
                    starts.push(started);
                }
            }
            s.footsteps.settings.confirm = usual;
            return { latest: Math.max(...starts), late: starts.filter(function (time) { return time > 0.25; }).length, of: starts.length };
        };
        const across = acrossHalf();
        const acrossOld = acrossHalf(0);
        check(across.latest < 0.13 && acrossOld.late >= 1,
            'A push across the end of a half cycle starts no recovery in time. ' + JSON.stringify([across, acrossOld]));
        results.push({ test: 'Pushes across the end of a half cycle', latestStartSeconds: across.latest,
            lateOrNoneWithoutTheDelay: acrossOld.late + ' / ' + acrossOld.of });

        // Pushed back at the end of the crawl, the robot still completes the task:
        // the way of a recovery is no part of the walk.
        choose();
        s.scenario = 'normal';
        s.resetSimulation();
        let sent = false;
        advance(45, function () {
            if (!sent && s.task.state === 'CRAWL' && s.task.stateElapsed > 11.8) {
                sent = true;
                s.pushes.push(0, -16);
            }
        });
        check(sent && s.task.state === 'SUCCESS', 'A push between crawl and trot failed the task: ' + s.task.lastFailure);
        results.push({ test: 'Pushed between crawl and trot', state: s.task.state });

        // After a push the robot stands still again, without creeping.
        push('control', 'stand', 16, 60);
        const rest = s.robot.chassis.position;
        advance(60);
        const now = s.robot.chassis.position;
        const crept = Math.hypot(now.x - rest.x, now.y - rest.y, now.z - rest.z);
        check(crept < 0.005 && !s.footsteps.state.recovering, 'The robot creeps after a push: ' + crept);
        results.push({ test: 'Standing for a minute after a push', movedMillimeters: crept * 1000 });

        // The buttons push along the axes of the walk, and the control sees the
        // same direction.
        for (const [direction, name, sign] of [['1,0', 'x', 1], ['-1,0', 'x', -1], ['0,1', 'z', 1], ['0,-1', 'z', -1]]) {
            s.resetSimulation();
            document.querySelector('[data-push="' + direction + '"]').click();
            advance(0.1);
            check(sign * s.robot.chassis.position[name] > 0.01 && sign * s.footsteps.state.measured[name] > 0.1,
                'The push button ' + direction + ' has the wrong direction.');
        }
        results.push({ test: 'Push buttons', passed: true });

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

        // A robot without a guide can fall over; the task has to notice it.
        choose();
        s.scenario = 'normal';
        s.resetSimulation();
        s.task.update(s.TIME_STEP, { finite: true, tipped: true, contacts: 4 });
        check(s.task.state === 'FAIL' && s.task.lastFailure === 'Body tipped over',
            'A robot that has tipped over did not fail the task.');
        results.push({ test: 'Tipped robot', failure: s.task.lastFailure });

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
        choose();
        s.scenario = 'normal';
        s.resetSimulation();
        s.startLoop();
    }
}
