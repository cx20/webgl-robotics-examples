// Run from the Pick and Place sample's browser console; no test framework or build is required.
export function runPickAndPlaceTests() {
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details ? ' ' + JSON.stringify(details) : ''));
        }
    }
    // Steps the simulation and records how smoothly the arm follows its command.
    function advance(seconds, inspect) {
        const stats = {
            maximumTrackingError: 0,
            maximumCommandRate: 0,
            maximumSlip: 0,
            maximumTilt: 0,
            minimumPlaceClearance: Infinity
        };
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
            if (graspState === 'GRASPED') {
                stats.maximumSlip = Math.max(stats.maximumSlip, robot.gripper.slipDistance);
                const toolAxis = rotate(BABYLON.Axis.Y, robot.tool.rotationQuaternion);
                stats.maximumTilt = Math.max(stats.maximumTilt,
                    Math.acos(BABYLON.Scalar.Clamp(-toolAxis.y, -1, 1)) / DEG);
            }
            if (task.state === 'DESCEND_AND_PLACE' || task.state === 'RELEASE' ||
                task.state === 'RETREAT' || task.state === 'SUCCESS') {
                const gripperMeshes = [robot.gripper.palm]
                    .concat(robot.gripper.fingers.map(function (finger) { return finger.mesh; }));
                for (const mesh of gripperMeshes) {
                    mesh.computeWorldMatrix(true);
                    stats.minimumPlaceClearance = Math.min(stats.minimumPlaceClearance,
                        mesh.getBoundingInfo().boundingBox.minimumWorld.y - TRAY_HEIGHT);
                }
            }
            if (inspect && inspect() === false) {
                break;
            }
        }
        updateReadouts();
        return stats;
    }
    function runScenario(name, seconds, onStep) {
        scenario = name;
        resetSimulation();
        setDemo(true);
        const stats = advance(seconds, function () {
            if (onStep) {
                onStep();
            }
            return task.active;
        });
        robot.gripper.object.computeWorldMatrix(true);
        return Object.assign(stats, {
            state: task.state,
            failure: task.lastFailure,
            elapsed: task.elapsed,
            successes: task.successes,
            failures: task.failures,
            object: robot.gripper.object.position.clone(),
            objectBottom: robot.gripper.object.getBoundingInfo().boundingBox.minimumWorld.y,
            objectOnPlace: robot.gripper.objectOnPlace,
            objectSpeed: robot.gripper.objectAggregate.body.getLinearVelocity().length(),
            grasp: graspState,
            contacts: [
                robot.gripper.fingers[0].contact,
                robot.gripper.fingers[1].contact
            ]
        });
    }
    engine.stopRenderLoop();
    try {
        // Every task pose points the gripper straight down above its tray.
        for (const angles of [PICK_JOINTS, CARRY_PICK_JOINTS, CARRY_PLACE_JOINTS,
            PRE_PLACE_JOINTS, PLACE_JOINTS]) {
            const pose = RobotKinematics.forward(angles);
            const toolAxis = rotate(BABYLON.Axis.Y, pose.rotation);
            check(Math.abs(toolAxis.y + 1) < 1e-6 &&
                Math.abs(Math.hypot(pose.position.x, pose.position.z) - TASK_RADIUS) < 1e-6 &&
                angles.every(function (angle, index) {
                    return angle > JOINT_SPECS[index].min + 5 && angle < JOINT_SPECS[index].max - 5;
                }), 'Task pose is not a vertical grasp inside the joint limits.',
            { angles: angles, toolAxisY: toolAxis.y,
                radius: Math.hypot(pose.position.x, pose.position.z) });
        }
        results.push({ test: 'Vertical task poses', pickJointsDegrees: PICK_JOINTS });

        const normal = runScenario('normal', 40);
        check(normal.state === 'SUCCESS' && normal.successes === 1,
            'Normal task did not complete successfully.',
            { state: normal.state, failure: normal.failure });
        const placeDistance = BABYLON.Vector2.Distance(
            new BABYLON.Vector2(normal.object.x, normal.object.z),
            new BABYLON.Vector2(placeObjectPose.position.x, placeObjectPose.position.z));
        check(placeDistance < 0.01 && normal.objectOnPlace &&
            Math.abs(normal.objectBottom - TRAY_HEIGHT) < 0.005 &&
            normal.objectSpeed < 0.02 && normal.contacts.every(function (contact) { return !contact; }),
            'Object was not left supported by the place platform.',
            { placeDistance: placeDistance, objectBottom: normal.objectBottom });
        check(normal.minimumPlaceClearance >= 0.02,
            'Gripper came too close to the place tray during placement.', normal);
        check(normal.maximumTrackingError < 0.02 && normal.maximumCommandRate < 80 &&
            normal.maximumSlip < 0.005 && normal.maximumTilt < 2,
            'Arm did not carry the object smoothly with a vertical gripper.', normal);
        results.push({
            test: 'Normal pick and place',
            cycleSeconds: normal.elapsed,
            placeDistanceMeters: placeDistance,
            objectBottomMeters: normal.objectBottom,
            maximumTrackingErrorMeters: normal.maximumTrackingError,
            maximumSlipMeters: normal.maximumSlip,
            maximumTiltDegrees: normal.maximumTilt,
            minimumPlaceClearanceMeters: normal.minimumPlaceClearance,
            graspState: normal.grasp
        });

        // The fingers close on the object with 2 N and hold it while it stands.
        // Nothing works out from the force that this is too little: the arm
        // lifts, the object slips out between the fingers and stays behind.
        const lowForce = runScenario('low-force', 15);
        check(lowForce.state === 'FAIL' && lowForce.failure === 'Grip force was too low' &&
            lowForce.elapsed > 2 && !lowForce.contacts[0] && !lowForce.contacts[1] &&
            lowForce.objectBottom < TRAY_HEIGHT + 0.005 && lowForce.objectSpeed < 0.05,
        'The weak grip did not lose the object in the lift.', lowForce);
        results.push({
            test: 'Low grip force failure',
            failure: lowForce.failure,
            elapsedSeconds: lowForce.elapsed,
            objectBottomMeters: lowForce.objectBottom
        });

        const heavy = runScenario('heavy', 15);
        check(heavy.state === 'FAIL' && heavy.failure === 'Object slipped during lift' &&
            heavy.elapsed > 2 && !heavy.contacts[0] && !heavy.contacts[1] &&
            heavy.objectBottom < TRAY_HEIGHT + 0.005,
        'The heavy object did not slip out in the lift.', heavy);
        check(objectMass === 4 && robot.gripper.objectAggregate.body.getMassProperties().mass === 4,
            'Heavy scenario did not update physical object mass.');
        results.push({
            test: 'Heavy object failure',
            failure: heavy.failure,
            massKg: objectMass
        });

        // With slippery fingers the object physically slides out during the lift.
        const slippery = runScenario('normal', 15, function () {
            if (task.state === 'LIFT' && fingerFriction !== 0.1) {
                fingerFriction = 0.1;
                syncGripperControls();
            }
        });
        check(slippery.state === 'FAIL' && slippery.failure === 'Object slipped during lift',
            'Low finger friction did not fail the lift.',
            { state: slippery.state, failure: slippery.failure });
        results.push({ test: 'Low friction slip failure', failure: slippery.failure });

        scenario = 'normal';
        resetSimulation();
        task.pause();
        const before = task.elapsed;
        advance(2);
        check(task.elapsed === before, 'Paused task advanced its state machine.');
        task.step();
        scene._advancePhysicsEngineStep(TIME_STEP * 1000);
        check(task.elapsed > before, 'Step Task did not advance the paused state machine.');

        // Pausing in the middle of the transfer stops the arm on its path.
        resetSimulation();
        setDemo(true);
        advance(40, function () {
            return !(task.state === 'TRANSFER' && motion && motion.elapsed > 1.2);
        });
        setDemo(false);
        advance(1.5);
        const pausedAngle = robot.joints[0].command;
        check(task.state === 'TRANSFER' && motion !== null && toolSpeed < 0.005 &&
            Math.abs(pausedAngle) < TASK_YAW - 5,
            'Pausing did not stop the arm in the middle of the transfer.',
            { state: task.state, toolSpeed: toolSpeed, yaw: pausedAngle });
        setDemo(true);
        const resumed = advance(40, function () { return task.active; });
        check(task.state === 'SUCCESS' && resumed.maximumSlip < 0.005,
            'Task did not resume and finish after a pause.',
            { state: task.state, failure: task.lastFailure });
        results.push({ test: 'Pause, step and resume controls', passed: true });

        // A manual target is reached with a smooth joint move.
        resetSimulation();
        applyPose('ready');
        const manual = advance(6);
        check(robot.joints.every(function (joint, index) {
            return Math.abs(getJointAngle(joint) - POSES.ready[index]) < 0.5;
        }) && manual.maximumCommandRate < 80 && toolSpeed < 0.005,
        'Manual pose preset was not reached smoothly.', manual);
        results.push({ test: 'Manual pose preset', passed: true });

        scenario = 'normal';
        resetSimulation();
        setDemo(true);
        let maxPosition = 0;
        advance(600, function () {
            for (const aggregate of robot.aggregates) {
                const position = aggregate.transformNode.position.length();
                const speed = aggregate.body.getAngularVelocity().length();
                check(Number.isFinite(position) && Number.isFinite(speed),
                    'Pick and Place produced a non-finite state.');
                maxPosition = Math.max(maxPosition, position);
            }
        });
        check(maxPosition < 8, 'Pick and Place state diverged.');
        results.push({ test: 'Ten simulated minutes', maximumPositionMeters: maxPosition });

        for (let i = 0; i < 20; i++) {
            resetSimulation();
            setDemo(false);
        }
        scenario = 'normal';
        resetSimulation();
        check(scene.getPhysicsEngine().getBodies().length === 15 && scene.meshes.length === 33,
            'Reset leaked task bodies or meshes.');
        check(task.state === 'HOME' && task.successes === 0 && task.failures === 0 &&
            document.getElementById('demo').checked &&
            gripperOpening === GRIPPER_MIN_OPENING && motionRate === 1,
        'Reset did not restore task and gripper defaults.');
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
        scenario = 'normal';
        resetSimulation();
        engine.runRenderLoop(function () { scene.render(); });
    }
}
