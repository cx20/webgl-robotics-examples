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
    // Balance: 'control' and 'none' walk without a guide, 'guide' with it.
    function choose(balance, terrain) {
        document.getElementById('balance').value = balance || 'control';
        document.getElementById('terrain').value = terrain || 'flat';
    }
    function runScenario(name, seconds, balance, terrain) {
        choose(balance, terrain);
        scenario = name;
        resetSimulation();
        setDemo(true);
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
        for (let i = 0; i < seconds / TIME_STEP && task.active; i++) {
            scene._advancePhysicsEngineStep(TIME_STEP * 1000);
            const contacts = robot.legs.filter(function (leg) { return leg.contact; }).length;
            maximumContacts = Math.max(maximumContacts, contacts);
            minimumContacts = Math.min(minimumContacts, contacts);
            maximumMass = Math.max(maximumMass,
                robot.chassisAggregate.body.getMassProperties().mass);
            maximumPitch = Math.max(maximumPitch,
                Math.abs(robot.chassis.rotationQuaternion.toEulerAngles().x));
            const attitude = QuadrupedBalance.attitude(robot.chassis.rotationQuaternion);
            maximumTilt = Math.max(maximumTilt, Math.abs(attitude.pitch), Math.abs(attitude.roll));
            maximumHeading = Math.max(maximumHeading, Math.abs(attitude.yaw));
            maximumOffset = Math.max(maximumOffset, Math.abs(robot.chassis.position.x));
            tiltSum += attitude.pitch * attitude.pitch + attitude.roll * attitude.roll;
            ticks++;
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
            maximumTilt: maximumTilt,
            maximumHeading: maximumHeading,
            maximumOffset: maximumOffset,
            tiltRms: Math.sqrt(tiltSum / ticks),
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

        // A robot without a guide can fall over; the task has to notice it.
        choose();
        scenario = 'normal';
        resetSimulation();
        task.update(TIME_STEP, { finite: true, tipped: true, contacts: 4 });
        check(task.state === 'FAIL' && task.lastFailure === 'Body tipped over',
            'A robot that has tipped over did not fail the task.');
        results.push({ test: 'Tipped robot', failure: task.lastFailure });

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
        // Show Trail draws the path of a point as a tube: one section for each
        // rendered frame, at the point and at right angles to its motion. A
        // TrailMesh that is not started stays at the origin, and behind a
        // marker that does not turn with the motion the tube is flat.
        {
            resetSimulation();
            const trails = [
                { trail: bodyTrail, point: function () { return robot.chassis.position; } }
            ];
            const RING = 9;
            const sectionCount = function (trail) {
                return trail.getVerticesData(BABYLON.VertexBuffer.PositionKind).length / 3 / RING;
            };
            const frames = Math.min.apply(null, trails.map(function (entry) {
                return sectionCount(entry.trail);
            })) - 21;
            // A robot starts from rest: the check takes the frames after the
            // first point has moved 50 mm.
            let start = trails[0].point().clone();
            for (let frame = 0, moved = 0; frame < 3600 && moved < 0.05; frame++) {
                scene._advancePhysicsEngineStep(TIME_STEP * 1000);
                updateReadouts();
                moved += BABYLON.Vector3.Distance(start, trails[0].point());
                start = trails[0].point().clone();
            }
            const paths = trails.map(function (entry) { return [entry.point().clone()]; });
            for (let frame = 0; frame < frames; frame++) {
                scene._advancePhysicsEngineStep(TIME_STEP * 1000);
                updateReadouts();
                trails.forEach(function (entry, index) { paths[index].push(entry.point().clone()); });
            }
            let shortestPath = Infinity;
            let largestError = 0;
            let largestTilt = 0;
            let turnedSections = 0;
            trails.forEach(function (entry, index) {
                const positions = entry.trail.getVerticesData(BABYLON.VertexBuffer.PositionKind);
                const first = sectionCount(entry.trail) - 1 - frames;
                const corner = function (section, side) {
                    return BABYLON.Vector3.FromArray(positions, 3 * (section * RING + side));
                };
                const center = function (section) {
                    const sum = BABYLON.Vector3.Zero();
                    for (let side = 0; side < RING - 1; side++) {
                        sum.addInPlace(corner(section, side));
                    }
                    return sum.scale(1 / (RING - 1));
                };
                let length = 0;
                for (let frame = 0; frame <= frames; frame++) {
                    const middle = center(first + frame);
                    largestError = Math.max(largestError,
                        BABYLON.Vector3.Distance(middle, paths[index][frame]));
                    if (frame === 0) {
                        continue;
                    }
                    const step = paths[index][frame].subtract(paths[index][frame - 1]);
                    length += step.length();
                    // A point that stands still has no direction.
                    if (step.length() < 0.0002) {
                        continue;
                    }
                    step.normalize();
                    turnedSections++;
                    for (let side = 0; side < RING - 1; side++) {
                        largestTilt = Math.max(largestTilt, Math.abs(
                            BABYLON.Vector3.Dot(corner(first + frame, side).subtract(middle), step)));
                    }
                }
                shortestPath = Math.min(shortestPath, length);
            });
            check(shortestPath > 0.02,
                'The point of a trail did not move: ' + shortestPath.toFixed(3) + ' m.');
            check(largestError < 0.0001, 'A trail does not follow its point: ' +
                (largestError * 1000).toFixed(2) + ' mm.');
            check(turnedSections > 50 && largestTilt < 0.0001,
                'A trail is not a tube around the path: ' + (largestTilt * 1000).toFixed(2) +
                ' mm in ' + turnedSections + ' sections.');
            results.push({
                test: 'Trail',
                trails: trails.length,
                frames: frames,
                turnedSections: turnedSections,
                shortestPathMeters: shortestPath,
                largestErrorMillimeters: largestError * 1000,
                largestTiltMillimeters: largestTilt * 1000
            });
        }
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
        choose();
        scenario = 'normal';
        resetSimulation();
        engine.runRenderLoop(function () { scene.render(); });
    }
}
