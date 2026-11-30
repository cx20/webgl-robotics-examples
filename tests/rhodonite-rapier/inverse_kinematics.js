export function runInverseKinematicsTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined
                ? '' : ' ' + JSON.stringify(details)));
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
        for (const pose of Object.keys(s.POSES)) {
            const target = s.RobotKinematics.forward(s.POSES[pose]);
            const solved = s.InverseKinematics.solve(
                s.JOINT_SPECS.map(function (spec) { return spec.home; }),
                target, s.JOINT_SPECS,
                { maxIterations: 140, maxStepDegrees: 5 });
            check(solved.converged &&
                solved.positionError < 0.005 &&
                solved.orientationError < 0.3 &&
                solved.withinLimits,
            'IK could not reconstruct ' + pose + '.', solved);
        }
        const unreachable = s.InverseKinematics.solve(
            s.POSES.home,
            {
                position: { x: 8, y: 8, z: 8 },
                rotation: { x: 0, y: 0, z: 0, w: 1 }
            },
            s.JOINT_SPECS, { maxIterations: 120 });
        check(!unreachable.converged && unreachable.withinLimits &&
            unreachable.positionError > 1 &&
            unreachable.angles.every(Number.isFinite),
        'Unreachable IK target was not finite and bounded.', unreachable);
        results.push({ test: 'Reachable and unreachable solver targets' });

        for (const pose of Object.keys(s.POSES)) {
            resetManual();
            s.applyPose(pose);
            s.advanceFixed(14);
            s.updateReadouts();
            check(s.ikResult.converged &&
                s.robot.fk.error.position < 0.01 &&
                s.robot.fk.error.orientation < 0.5,
            'Physical arm did not track pose ' + pose + '.',
            s.robot.fk.error);
        }
        results.push({ test: 'Four physical IK poses' });

        resetManual();
        s.setTargetFromAngles([-30, -40, 90, 0, 40, 0]);
        s.solveTarget(true);
        s.advanceFixed(14);
        const before = s.robot.fk.error.position;
        const torque = document.getElementById('J3-torque');
        torque.value = 0;
        torque.dispatchEvent(new Event('input', { bubbles: true }));
        s.advanceFixed(2);
        check(before < 0.01 &&
            s.robot.fk.error.position > before + 0.01,
        'Zero torque did not release the physical revolute joint.',
        [before, s.robot.fk.error.position]);
        results.push({ test: 'Manual target and torque cap' });

        resetManual();
        s.setDemo(true);
        let maxPosition = 0;
        let maxOrientation = 0;
        let unconverged = 0;
        s.advanceFixed(120, function () {
            if (s.demoTracing) {
                if (!s.ikResult.converged) unconverged++;
                s.updateReadouts();
                maxPosition = Math.max(
                    maxPosition, s.robot.fk.error.position);
                maxOrientation = Math.max(
                    maxOrientation, s.robot.fk.error.orientation);
            }
        });
        check(unconverged === 0 &&
            maxPosition < 0.02 && maxOrientation < 1,
        'Continuous IK Auto Demo drifted.',
        [unconverged, maxPosition, maxOrientation]);
        results.push({
            test: 'Continuous tracking',
            maxPositionErrorMeters: maxPosition,
            maxOrientationErrorDegrees: maxOrientation
        });

        resetManual();
        toggle('target-axes', false);
        toggle('trail', false);
        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 10; index++) {
            s.resetSimulation();
            s.advanceFixed(0.1);
        }
        check(JSON.stringify(s.counts()) === first,
            'IK reset leaked physics or render objects.',
            [first, s.counts()]);
        check(document.getElementById('target-axes').checked &&
            document.getElementById('trail').checked &&
            document.getElementById('continuous').checked,
        'Reset did not restore IK controls.');
        results.push({ test: 'Visualization and ten resets' });
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
