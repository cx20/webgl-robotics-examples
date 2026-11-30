// Run from the Parallel Gripper sample's browser console; no test framework or build is required.
export function runParallelGripperTests() {
    const results = [];
    const restHeight = PEDESTAL_HEIGHT + OBJECT_HEIGHT / 2;
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details ? ' ' + JSON.stringify(details) : ''));
        }
    }
    // Steps the simulation and records how smoothly the arm follows its command.
    function advance(seconds, inspect) {
        const stats = { maximumTrackingError: 0, maximumCommandRate: 0, minimumObjectHeight: Infinity };
        let previous = commandAngles();
        for (let i = 0; i < Math.round(seconds / TIME_STEP); i++) {
            scene._advancePhysicsEngineStep(TIME_STEP * 1000);
            const command = commandAngles();
            stats.maximumCommandRate = Math.max(stats.maximumCommandRate, Math.max.apply(null,
                command.map(function (angle, index) {
                    return Math.abs(angle - previous[index]) / TIME_STEP;
                })));
            previous = command;
            stats.maximumTrackingError = Math.max(stats.maximumTrackingError,
                BABYLON.Vector3.Distance(
                    physicalToolPosition(), RobotKinematics.forward(command).position));
            stats.minimumObjectHeight = Math.min(
                stats.minimumObjectHeight, robot.gripper.object.position.y);
            if (inspect && inspect() === false) {
                break;
            }
        }
        updateReadouts();
        return stats;
    }
    function resetForTest() {
        resetSimulation();
        setDemo(false);
        setPhysicsShapes(false);
        document.getElementById('continuous').checked = false;
        gripperOpening = GRIPPER_MIN_OPENING;
        gripForce = 35;
        fingerFriction = 1;
        objectMass = 1;
        syncGripperControls();
    }
    // Manual arm move to one of the demo poses, run until it has finished.
    function moveTo(angles, linear) {
        if (linear) {
            startLinearMove(RobotKinematics.forward(angles), LINEAR_SPEED, false);
        } else {
            startJointMove(angles, false);
        }
        const stats = advance(10, function () { return motion !== null; });
        advance(0.5);
        return stats;
    }
    function fingerCentre() {
        const offsets = fingerOffsets();
        return (offsets[0] + offsets[1]) / 2;
    }
    engine.stopRenderLoop();
    try {
        resetForTest();
        const initialOpening = getGripperOpening();
        check(Math.abs(initialOpening - GRIPPER_INITIAL_OPENING) < 0.01,
            'Fingers did not start at the configured opening.');
        check(robot.gripper.fingers.length === 2 &&
            robot.gripper.fingers.every(function (finger) {
                return finger.constraint.getAxisMotorType(BABYLON.PhysicsConstraintAxis.LINEAR_X) ===
                    BABYLON.PhysicsConstraintMotorType.VELOCITY;
            }), 'Finger constraints are not linear velocity-motor axes.');
        results.push({ test: 'Two physical slider fingers', initialOpeningMeters: initialOpening });

        gripperOpening = GRIPPER_MAX_OPENING;
        syncGripperControls();
        advance(4);
        const openPositions = fingerOffsets();
        check(getGripperOpening() > GRIPPER_MAX_OPENING - 0.005,
            'Fingers did not open to the requested width.');
        check(Math.abs(openPositions[0] + openPositions[1]) < 0.004,
            'Open gripper fingers were not symmetric.', openPositions);
        check(graspState === 'OPEN' &&
            Math.abs(robot.gripper.object.position.y - restHeight) < 0.003,
            'Opening the gripper disturbed the object on the pedestal.');
        results.push({ test: 'Symmetric open control', positionsMeters: openPositions });

        resetForTest();
        advance(2.5);
        check(robot.gripper.fingers[0].contact && robot.gripper.fingers[1].contact,
            'Strong grip did not establish both object contacts.');
        check(graspState === 'GRASPED', 'Strong grip was not classified as GRASPED.');
        const lift = moveTo(LIFT_JOINTS, true);
        moveTo(SWING_JOINTS, false);
        const liftedHeight = robot.gripper.object.position.y;
        check(graspState === 'GRASPED' &&
            Math.abs(liftedHeight - restHeight - LIFT_HEIGHT) < 0.01 &&
            robot.gripper.slipDistance < 0.003 && Math.abs(fingerCentre()) < 0.003,
            'Strong grip did not hold the object centred while the arm moved.',
            { state: graspState, height: liftedHeight, slip: robot.gripper.slipDistance,
                centre: fingerCentre() });
        check(lift.maximumTrackingError < 0.02 && lift.maximumCommandRate < 80,
            'Arm did not lift the object smoothly.', lift);
        results.push({
            test: 'Strong grasp and lift',
            objectHeightMeters: liftedHeight,
            slipMeters: robot.gripper.slipDistance,
            maximumTrackingErrorMeters: lift.maximumTrackingError
        });

        // With no grip force the object slides down the fingers onto the pedestal.
        moveTo(LIFT_JOINTS, false);
        moveTo(HOVER_JOINTS, true);
        gripForce = 0;
        syncGripperControls();
        advance(2);
        check(graspState === 'SLIPPING' || graspState === 'DROPPED',
            'Reducing grip force did not produce slip or drop state.', { state: graspState });
        check(Math.abs(robot.gripper.slipDistance - HOVER_HEIGHT) < 0.01 &&
            Math.abs(robot.gripper.object.position.y - restHeight) < 0.005,
            'Object did not slide down the fingers onto the pedestal at zero force.',
            { slip: robot.gripper.slipDistance, height: robot.gripper.object.position.y });
        results.push({
            test: 'Grip force release',
            state: graspState,
            slipMeters: robot.gripper.slipDistance
        });

        // The same weak grip holds with grippy fingers and slips with slippery ones.
        function slipAtHover(friction) {
            resetForTest();
            advance(2.5);
            moveTo(HOVER_JOINTS, true);
            fingerFriction = friction;
            gripForce = 8;
            syncGripperControls();
            advance(3);
            return robot.gripper.slipDistance;
        }
        const highFrictionSlip = slipAtHover(1.4);
        const lowFrictionSlip = slipAtHover(0.2);
        check(highFrictionSlip < 0.005 && lowFrictionSlip > 0.04,
            'Finger friction did not decide whether an 8 N grip holds the object.',
            { highFrictionSlip: highFrictionSlip, lowFrictionSlip: lowFrictionSlip });
        results.push({
            test: 'Finger friction',
            lowFrictionSlipMeters: lowFrictionSlip,
            highFrictionSlipMeters: highFrictionSlip
        });

        resetForTest();
        objectMass = 4;
        syncGripperControls();
        check(robot.gripper.objectAggregate.body.getMassProperties().mass === 4,
            'Object mass did not update the physical rigid body.');
        advance(2.5);
        moveTo(LIFT_JOINTS, true);
        check(graspState === 'GRASPED' && robot.gripper.slipDistance < 0.005 &&
            Math.abs(robot.gripper.object.position.y - restHeight - LIFT_HEIGHT) < 0.015,
            'A 35 N grip did not lift the 4 kg object.',
            { state: graspState, slip: robot.gripper.slipDistance });
        results.push({ test: 'Object mass', massKg: 4, slipMeters: robot.gripper.slipDistance });

        // Two full Auto Demo cycles: every stage shows its state and the object
        // ends each cycle back on the pedestal.
        resetSimulation();
        const seen = [0, 1, 2, 3, 4].map(function () { return {}; });
        const stageSlip = [0, 0, 0, 0, 0];
        const stageHeight = [0, 0, 0, 0, 0];
        const demo = advance(80, function () {
            const stage = GRIPPER_STAGES.indexOf(document.getElementById('demo-stage').textContent);
            seen[stage][graspState] = true;
            stageSlip[stage] = Math.max(stageSlip[stage], robot.gripper.slipDistance);
            stageHeight[stage] = Math.max(stageHeight[stage], robot.gripper.object.position.y);
            return demoCycles < 2;
        });
        check(demoCycles === 2, 'Auto Demo did not complete two cycles.');
        check(seen[0].GRASPED && seen[1].GRASPED && !seen[1].DROPPED &&
            stageHeight[1] > restHeight + LIFT_HEIGHT - 0.01 &&
            seen[2].SLIPPING && seen[2].DROPPED && seen[3].GRASPED &&
            stageHeight[3] > restHeight + LIFT_HEIGHT - HOVER_HEIGHT - 0.02 && seen[4].OPEN,
            'Auto Demo stages did not show grasp, lift, slip, recovery and release.',
            { seen: seen, stageSlip: stageSlip, stageHeight: stageHeight });
        check(Math.abs(stageSlip[2] - HOVER_HEIGHT) < 0.01,
            'Weak grip did not let the object slide down to the pedestal.', stageSlip);
        check(demo.maximumTrackingError < 0.02 && demo.maximumCommandRate < 80 &&
            demo.minimumObjectHeight > restHeight - 0.005,
            'Auto Demo did not move smoothly or dropped the object off the pedestal.', demo);
        advance(1);
        const home = RobotKinematics.forward(GRASP_JOINTS).position;
        check(Math.hypot(robot.gripper.object.position.x - home.x,
            robot.gripper.object.position.z - home.z) < 0.01 &&
            Math.abs(robot.gripper.object.position.y - restHeight) < 0.003,
            'Object did not return to the pedestal after the Auto Demo cycles.');
        results.push({
            test: 'Auto Demo cycles',
            cycles: demoCycles,
            cycleSeconds: demoTime / demoCycles,
            weakGripSlipMeters: stageSlip[2],
            maximumTrackingErrorMeters: demo.maximumTrackingError
        });

        // Switching Auto Demo off stops the arm; switching it on again puts the
        // held object back on the pedestal before the loop restarts.
        resetSimulation();
        advance(60, function () {
            return !(motion && !motion.linear && motion.elapsed > 0.5);
        });
        setDemo(false);
        advance(1.5);
        check(motion !== null && toolSpeed < 0.005 && graspState === 'GRASPED',
            'Switching Auto Demo off did not stop the arm with the object held.',
            { toolSpeed: toolSpeed, state: graspState });
        setDemo(true);
        const restarted = advance(60, function () { return demoCycles < 1; });
        check(demoCycles === 1 && restarted.minimumObjectHeight > restHeight - 0.005,
            'Auto Demo did not restart cleanly after being switched off.', restarted);
        results.push({ test: 'Auto Demo off and on', passed: true });

        resetForTest();
        setDemo(true);
        let maxOpening = 0;
        let minOpening = Infinity;
        let maxPosition = 0;
        const longRun = advance(600, function () {
            const opening = getGripperOpening();
            maxOpening = Math.max(maxOpening, opening);
            minOpening = Math.min(minOpening, opening);
            for (const aggregate of robot.aggregates) {
                const position = aggregate.transformNode.position.length();
                check(Number.isFinite(position), 'Auto Demo produced a non-finite body position.');
                maxPosition = Math.max(maxPosition, position);
            }
        });
        check(maxOpening <= GRIPPER_MAX_OPENING + 0.01 &&
            minOpening >= GRIPPER_MIN_OPENING - 0.01,
        'Finger constraints exceeded their travel range.');
        check(maxPosition < 8, 'Gripper Auto Demo diverged.');
        check(demoCycles >= 25 && longRun.minimumObjectHeight > restHeight - 0.005,
            'Auto Demo did not keep cycling with the object on the pedestal.',
            { cycles: demoCycles, minimumObjectHeight: longRun.minimumObjectHeight });
        results.push({
            test: 'Ten simulated minutes',
            cycles: demoCycles,
            minimumOpeningMeters: minOpening,
            maximumOpeningMeters: maxOpening,
            maximumPositionMeters: maxPosition
        });

        for (let index = 0; index < 20; index++) {
            resetForTest();
        }
        resetSimulation();
        check(scene.getPhysicsEngine().getBodies().length === 14 && scene.meshes.length === 30,
            'Reset leaked gripper or object bodies/meshes.');
        check(autoDemo && document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            objectMass === 1 && gripForce === 35 && fingerFriction === 1 && demoCycles === 0,
        'Reset did not restore default gripper controls.');
        results.push({ test: 'Twenty resets', passed: true });
        // Show Trail draws the path of a point as a tube: one section for each
        // rendered frame, at the point and at right angles to its motion. A
        // TrailMesh that is not started stays at the origin, and behind a
        // marker that does not turn with the motion the tube is flat.
        {
            resetSimulation();
            const trails = [
                { trail: fkTrail, point: function () { return fkMarker.position; } }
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
        resetSimulation();
        engine.runRenderLoop(function () { scene.render(); });
    }
}
