// Run from the three.js + PhysX IK sample's browser console; no test framework or build is required.
export function runInverseKinematicsTests() {
    const s = window.sample;
    // LeftHanded, RobotKinematics and InverseKinematics are globals of the classic scripts of the page.
    const LH = LeftHanded;
    const DEG = Math.PI / 180;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function advance(seconds, inspect) {
        for (let i = 0; i < Math.round(seconds / s.TIME_STEP); i++) {
            s.world.step();
            if (inspect) {
                inspect(i);
            }
        }
    }
    function toggle(id, checked) {
        const element = document.getElementById(id);
        element.checked = checked;
        element.dispatchEvent(new Event('change', { bubbles: true }));
    }
    function resetForTest() {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
        document.getElementById('continuous').checked = false;
    }
    function physicalTargetError() {
        s.updateReadouts();
        return s.robot.ikError;
    }
    s.stopLoop();
    try {
        // The Auto Demo target is followed by the IK without a jump in the joint
        // solution, and manual moves start and stop at rest.
        {
            s.resetSimulation();
            const rates = s.robot.joints.map(function () { return 0; });
            let maximumRateStep = 0;
            const watch = function () {
                s.robot.joints.forEach(function (joint, index) {
                    maximumRateStep = Math.max(maximumRateStep, Math.abs(joint.commandRate - rates[index]));
                    rates[index] = joint.commandRate;
                });
            };
            let unconverged = 0;
            let maximumLag = 0;
            advance(40, function () {
                watch();
                if (s.demoTracing) {
                    if (!s.ikResult.converged) {
                        unconverged++;
                    }
                    for (const joint of s.robot.joints) {
                        maximumLag = Math.max(maximumLag, Math.abs(joint.command - s.getJointAngle(joint)));
                    }
                }
            });
            s.setDemo(false);
            advance(1, watch);
            s.applyPose('folded');
            advance(8, watch);
            check(maximumRateStep < 2 && unconverged === 0 && maximumLag < 1, 'IK Auto Demo or manual move was not smooth.',
                [maximumRateStep, unconverged, maximumLag]);
            results.push({ test: 'Smooth IK tracking', maximumRateStepDegreesPerSecond: maximumRateStep,
                maximumServoLagDegrees: maximumLag, unconvergedSteps: unconverged });
        }

        // The solver of the Babylon.js sample, on the left-handed math.
        {
            const solverResults = [];
            for (const poseName of Object.keys(s.POSES)) {
                const target = RobotKinematics.forward(s.POSES[poseName]);
                const result = InverseKinematics.solve(s.JOINT_SPECS.map(function (spec) { return spec.home; }),
                    target, s.JOINT_SPECS, { maxIterations: 120, maxStepDegrees: 5 });
                check(result.converged && result.positionError < 0.005 && result.orientationError < 0.3 &&
                    result.withinLimits && result.angles.every(Number.isFinite),
                    'IK did not reconstruct reachable pose ' + poseName + '.', result.status);
                solverResults.push({ pose: poseName, positionError: result.positionError,
                    orientationError: result.orientationError, iterations: result.iterations, restarts: result.restarts });
            }
            results.push({ test: 'Four reachable targets', targets: solverResults });
            const unreachable = InverseKinematics.solve(s.POSES.home,
                { position: new LH.Vector3(8, 8, 8), rotation: LH.Quaternion.Identity() }, s.JOINT_SPECS, { maxIterations: 120 });
            check(!unreachable.converged && unreachable.withinLimits && unreachable.angles.every(Number.isFinite) &&
                unreachable.positionError > 1, 'Unreachable IK target did not remain finite and bounded.');
            results.push({ test: 'Unreachable target', positionErrorMeters: unreachable.positionError, status: unreachable.status });
        }

        for (const poseName of Object.keys(s.POSES)) {
            resetForTest();
            s.applyPose(poseName);
            advance(12);
            const error = physicalTargetError();
            check(error.position < 0.005 && error.orientation < 0.1 && s.ikResult.converged,
                'Physical arm did not track IK pose ' + poseName + '.', error);
            results.push({ test: 'Physical ' + poseName, positionErrorMeters: error.position,
                orientationErrorDegrees: error.orientation });
        }

        // The target fields take the left-handed numbers of the Babylon.js
        // sample, and the tool reaches it on the other side of Z in the mirrored scene.
        {
            resetForTest();
            const goal = RobotKinematics.forward([-30, -40, 90, 0, 40, 0]);
            const euler = goal.rotation.toEulerAngles();
            const fields = { 'target-x': goal.position.x, 'target-y': goal.position.y, 'target-z': goal.position.z,
                'target-pitch': euler.x / DEG, 'target-yaw': euler.y / DEG, 'target-roll': euler.z / DEG };
            for (const id of Object.keys(fields)) {
                document.getElementById(id).value = fields[id];
            }
            document.getElementById('target-z').dispatchEvent(new Event('change', { bubbles: true }));
            advance(12);
            const error = physicalTargetError();
            const tool = s.robot.links.tool.actor.getGlobalPose().p;
            check(Math.abs(goal.position.z) > 0.3 && s.ikResult.converged && error.position < 0.005 &&
                error.orientation < 0.1 && tool.z * goal.position.z < 0, 'A target from the fields was not reached on the mirrored side.', [error, goal.position.z, tool.z]);
            results.push({ test: 'Target fields', targetZ: goal.position.z, sceneToolZ: tool.z, positionErrorMeters: error.position });
        }

        {
            resetForTest();
            s.setTargetFromAngles([-20, -45, 90, 25, 20, 45]);
            s.solveTarget(true);
            advance(12);
            const before = physicalTargetError().position;
            const torqueInput = document.getElementById('J3-torque');
            torqueInput.value = 0;
            torqueInput.dispatchEvent(new Event('input', { bubbles: true }));
            advance(2);
            const released = physicalTargetError().position;
            check(before < 0.005 && released > before + 0.02, 'IK motor torque limit did not affect physical tracking.',
                [before, released]);
            results.push({ test: 'Torque-limited physical tracking', beforeMeters: before, releasedMeters: released });
        }

        {
            resetForTest();
            s.setDemo(true);
            let maxPositionError = 0;
            let maxOrientationError = 0;
            let unconverged = 0;
            advance(600, function (tick) {
                if (!s.ikResult.converged) {
                    unconverged++;
                }
                if (tick % 8 !== 0) {
                    return;
                }
                for (const joint of s.robot.joints) {
                    const angle = s.getJointAngle(joint);
                    check(Number.isFinite(angle) && angle >= joint.spec.min - 1 && angle <= joint.spec.max + 1,
                        'Auto Demo violated a joint limit or became non-finite.');
                }
                if (s.demoTracing) {
                    const error = physicalTargetError();
                    maxPositionError = Math.max(maxPositionError, error.position);
                    maxOrientationError = Math.max(maxOrientationError, error.orientation);
                }
            });
            check(maxPositionError < 0.03 && maxOrientationError < 2 && unconverged === 0,
                'Physical IK Auto Demo error diverged.', [maxPositionError, maxOrientationError, unconverged]);
            results.push({ test: 'Ten simulated minutes', maxPositionErrorMeters: maxPositionError,
                maxOrientationErrorDegrees: maxOrientationError, unconvergedSteps: unconverged });
        }

        {
            const poses = [];
            for (const fps of [30, 60, 144]) {
                s.resetSimulation();
                s.setPhysicsShapes(false);
                for (let frame = 0; frame < fps * 20; frame++) {
                    s.advanceFrame(1000 / fps);
                }
                poses.push(s.robot.joints.map(s.getJointAngle));
            }
            const frameError = Math.max(...poses.flatMap(function (pose) {
                return pose.map(function (value, index) { return Math.abs(value - poses[0][index]); });
            }));
            check(frameError < 1e-6, 'Physics depends on the render frame rate.', poses);
            results.push({ test: '30 / 60 / 144 FPS', maxDifferenceDegrees: frameError });
        }

        resetForTest();
        s.setPhysicsShapes(true);
        const first = JSON.stringify(s.counts());
        const initialMarker = s.robot.view.targetMarker;
        toggle('target-axes', false);
        toggle('trail', false);
        check(!s.robot.view.targetAxes.visible && !s.robot.view.trail.line.visible, 'Visualization toggles failed.');
        for (let index = 0; index < 20; index++) {
            s.resetSimulation();
            advance(0.1);
        }
        check(JSON.stringify(s.counts()) === first && initialMarker !== s.robot.view.targetMarker,
            'Reset leaked shapes or meshes, or did not rebuild the visualization.', [first, s.counts()]);
        check(document.getElementById('target-axes').checked && document.getElementById('trail').checked &&
            document.getElementById('continuous').checked && s.autoDemo && document.getElementById('demo').checked &&
            document.getElementById('shapes').checked, 'Reset did not restore IK defaults.');
        results.push({ test: 'Twenty resets and visualization controls', counts: JSON.parse(first) });
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
