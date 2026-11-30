export function runInverseKinematicsTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function toggle(id, checked) {
        const element = document.getElementById(id);
        element.checked = checked;
        element.dispatchEvent(new Event('change', { bubbles: true }));
    }
    function resetManual() {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
        document.getElementById('continuous').checked = false;
    }
    s.stopLoop();
    try {
        for (const poseName of Object.keys(s.POSES)) {
            const target = s.RobotKinematics.forward(s.POSES[poseName]);
            const result = s.InverseKinematics.solve(
                s.JOINT_SPECS.map(function (spec) { return spec.home; }),
                target, s.JOINT_SPECS, { maxIterations: 140, maxStepDegrees: 5 });
            check(result.converged && result.positionError < 0.005 &&
                result.orientationError < 0.3 && result.withinLimits,
            'IK could not reconstruct ' + poseName + '.', result);
        }
        const unreachable = s.InverseKinematics.solve(
            s.POSES.home,
            { position: { x: 8, y: 8, z: 8 }, rotation: { x: 0, y: 0, z: 0, w: 1 } },
            s.JOINT_SPECS, { maxIterations: 120 });
        check(!unreachable.converged && unreachable.withinLimits &&
            unreachable.positionError > 1 && unreachable.angles.every(Number.isFinite),
        'Unreachable target did not remain finite and bounded.', unreachable);
        results.push({ test: 'Reachable and unreachable solver targets' });

        for (const poseName of Object.keys(s.POSES)) {
            resetManual();
            s.applyPose(poseName);
            s.advanceFixed(14);
            s.updateReadouts();
            check(s.ikResult.converged && s.robot.fk.error.position < 0.08 &&
                s.robot.fk.error.orientation < 4,
            'Physical arm did not track ' + poseName + '.', s.robot.fk.error);
        }
        results.push({ test: 'Four physical IK poses' });

        resetManual();
        s.setTargetFromAngles([-30, -40, 90, 0, 40, 0]);
        const result = s.solveTarget(true);
        s.advanceFixed(14);
        check(result.converged && s.robot.fk.error.position < 0.08,
            'Manual target fields were not reached.', s.robot.fk.error);
        const before = s.robot.fk.error.position;
        const torque = document.getElementById('J3-torque');
        torque.value = 0;
        torque.dispatchEvent(new Event('input', { bubbles: true }));
        s.advanceFixed(2);
        check(s.robot.fk.error.position > before + 0.01,
            'Zero Hinge torque did not release the physical joint.',
            [before, s.robot.fk.error.position]);
        results.push({ test: 'Torque-limited physical tracking' });

        resetManual();
        s.setDemo(true);
        let maxPosition = 0;
        let maxOrientation = 0;
        let unconverged = 0;
        s.advanceFixed(120, function () {
            if (s.demoTracing && !s.ikResult.converged) {
                unconverged++;
            }
            if (s.demoTracing) {
                s.updateReadouts();
                maxPosition = Math.max(maxPosition, s.robot.fk.error.position);
                maxOrientation = Math.max(maxOrientation, s.robot.fk.error.orientation);
            }
        });
        check(maxPosition < 0.05 && maxOrientation < 3 && unconverged === 0,
            'Continuous IK demo drifted or failed.', [maxPosition, maxOrientation, unconverged]);
        results.push({ test: 'Continuous Auto Demo', maxPositionErrorMeters: maxPosition,
            maxOrientationErrorDegrees: maxOrientation });

        resetManual();
        toggle('target-axes', false);
        toggle('trail', false);
        const counts = JSON.stringify(s.counts());
        for (let index = 0; index < 10; index++) {
            s.resetSimulation();
            s.advanceFixed(0.1);
        }
        check(JSON.stringify(s.counts()) === counts, 'IK reset leaked physics or renders.');
        check(document.getElementById('target-axes').checked &&
            document.getElementById('trail').checked &&
            document.getElementById('continuous').checked,
        'Reset did not restore IK controls.');
        results.push({ test: 'IK visual controls and ten resets' });
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
