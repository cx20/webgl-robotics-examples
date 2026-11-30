// Run from the IK sample's browser console; no test framework or build is required.
export function runInverseKinematicsTests() {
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
    }
    function physicalToolPose() {
        robot.tool.computeWorldMatrix(true);
        return {
            position: robot.tool.getAbsolutePosition().add(
                rotate(new BABYLON.Vector3(0, 0.08, 0), robot.tool.rotationQuaternion)),
            rotation: robot.tool.rotationQuaternion
        };
    }
    function resetForTest() {
        resetSimulation();
        setDemo(false);
        setPhysicsShapes(false);
        document.getElementById('continuous').checked = false;
    }
    function physicalTargetError() {
        const physical = physicalToolPose();
        return {
            position: BABYLON.Vector3.Distance(physical.position, targetPose.position),
            orientation: quaternionAngle(physical.rotation, targetPose.rotation)
        };
    }
    engine.stopRenderLoop();
    try {
        // The Auto Demo target is followed by the IK without a jump in the joint
        // solution, and manual moves start and stop at rest.
        {
            resetSimulation();
            const rates = robot.joints.map(function () { return 0; });
            let maximumRateStep = 0;
            const watch = function () {
                robot.joints.forEach(function (joint, index) {
                    maximumRateStep = Math.max(
                        maximumRateStep, Math.abs(joint.commandRate - rates[index]));
                    rates[index] = joint.commandRate;
                });
            };
            let unconverged = 0;
            let maximumLag = 0;
            advance(40, function () {
                watch();
                if (demoTracing) {
                    if (!ikResult.converged) {
                        unconverged++;
                    }
                    for (const joint of robot.joints) {
                        maximumLag = Math.max(
                            maximumLag, Math.abs(joint.command - getJointAngle(joint)));
                    }
                }
            });
            setDemo(false);
            advance(1, watch);
            applyPose('folded');
            advance(8, watch);
            check(maximumRateStep < 2 && unconverged === 0 && maximumLag < 1,
                'IK Auto Demo or manual move was not smooth.');
            results.push({
                test: 'Smooth IK tracking',
                maximumRateStepDegreesPerSecond: maximumRateStep,
                maximumServoLagDegrees: maximumLag,
                unconvergedSteps: unconverged
            });
        }

        const solverResults = [];
        for (const poseName of Object.keys(POSES)) {
            const target = RobotKinematics.forward(POSES[poseName]);
            const result = InverseKinematics.solve(
                JOINT_SPECS.map(function (spec) { return spec.home; }),
                target, JOINT_SPECS,
                { maxIterations: 120, maxStepDegrees: 5 });
            check(result.converged, 'IK did not reconstruct reachable pose ' + poseName + '.');
            check(result.positionError < 0.005 && result.orientationError < 0.3,
                'IK reconstruction error is too large for ' + poseName + '.');
            check(result.withinLimits && result.angles.every(Number.isFinite),
                'IK returned invalid or out-of-range angles.');
            solverResults.push({
                pose: poseName,
                positionError: result.positionError,
                orientationError: result.orientationError,
                iterations: result.iterations,
                restarts: result.restarts
            });
        }
        results.push({ test: 'Four reachable targets', targets: solverResults });

        const unreachable = InverseKinematics.solve(
            POSES.home, {
                position: new BABYLON.Vector3(8, 8, 8),
                rotation: BABYLON.Quaternion.Identity()
            }, JOINT_SPECS,
            { maxIterations: 120 });
        check(!unreachable.converged && unreachable.withinLimits &&
            unreachable.angles.every(Number.isFinite), 'Unreachable IK target did not remain finite and bounded.');
        check(unreachable.positionError > 1, 'Unreachable target was incorrectly reported as solved.');
        results.push({
            test: 'Unreachable target',
            positionErrorMeters: unreachable.positionError,
            status: unreachable.status
        });

        for (const poseName of Object.keys(POSES)) {
            resetForTest();
            applyPose(poseName);
            advance(12);
            const error = physicalTargetError();
            check(error.position < 0.08 && error.orientation < 4,
                'Physical arm did not track IK pose ' + poseName + '.');
            check(ikResult.converged, 'Physical pose ' + poseName + ' did not use a solved target.');
            results.push({
                test: 'Physical ' + poseName,
                positionErrorMeters: error.position,
                orientationErrorDegrees: error.orientation
            });
        }

        resetForTest();
        const targetAngles = [-20, -45, 90, 25, 20, 45];
        setTargetFromAngles(targetAngles);
        solveTarget(true);
        advance(12);
        const before = physicalTargetError();
        const torqueInput = document.getElementById('J3-torque');
        torqueInput.value = 0;
        torqueInput.dispatchEvent(new Event('input', { bubbles: true }));
        advance(2);
        const released = physicalTargetError();
        check(before.position < 0.08 && released.position > before.position + 0.02,
            'IK motor torque limit did not affect physical tracking.');
        results.push({
            test: 'Torque-limited physical tracking',
            beforeMeters: before.position,
            releasedMeters: released.position
        });

        resetForTest();
        setDemo(true);
        let maxPositionError = 0;
        let maxOrientationError = 0;
        let unconverged = 0;
        advance(600, function () {
            if (!ikResult.converged) {
                unconverged++;
            }
            for (const joint of robot.joints) {
                const angle = getJointAngle(joint);
                check(Number.isFinite(angle) &&
                    angle >= joint.spec.min - 1 && angle <= joint.spec.max + 1,
                'Auto Demo violated a joint limit or became non-finite.');
            }
            // The error is measured once the arm has reached the demo path.
            if (demoTracing) {
                const error = physicalTargetError();
                maxPositionError = Math.max(maxPositionError, error.position);
                maxOrientationError = Math.max(maxOrientationError, error.orientation);
            }
        });
        check(Number.isFinite(maxPositionError) && maxPositionError < 0.03,
            'Physical IK Auto Demo position error diverged.');
        check(Number.isFinite(maxOrientationError) && maxOrientationError < 2,
            'Physical IK Auto Demo orientation error diverged.');
        check(unconverged === 0, 'IK Auto Demo had unconverged updates.');
        results.push({
            test: 'Ten simulated minutes',
            maxPositionErrorMeters: maxPositionError,
            maxOrientationErrorDegrees: maxOrientationError,
            unconvergedSteps: unconverged
        });

        resetForTest();
        const initialTargetMarker = targetMarker;
        const initialTrail = fkTrail;
        const targetAxesToggle = document.getElementById('target-axes');
        targetAxesToggle.checked = false;
        targetAxesToggle.dispatchEvent(new Event('change', { bubbles: true }));
        check(!targetAxes.isEnabled(), 'Target axis toggle failed.');
        const trailToggle = document.getElementById('trail');
        trailToggle.checked = false;
        trailToggle.dispatchEvent(new Event('change', { bubbles: true }));
        check(!fkTrail.isEnabled(), 'Trail toggle failed.');
        for (let index = 0; index < 20; index++) {
            resetForTest();
        }
        check(scene.getPhysicsEngine().getBodies().length === 9 && scene.meshes.length === 25,
            'Reset leaked bodies, meshes or visualization objects.');
        check(initialTargetMarker !== targetMarker && initialTrail !== fkTrail,
            'Reset did not rebuild IK visualizations.');
        resetSimulation();
        check(targetAxesToggle.checked && trailToggle.checked &&
            document.getElementById('continuous').checked &&
            autoDemo && document.getElementById('demo').checked &&
            document.getElementById('shapes').checked, 'Reset did not restore IK defaults.');
        results.push({ test: 'Twenty resets and visualization controls', passed: true });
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
