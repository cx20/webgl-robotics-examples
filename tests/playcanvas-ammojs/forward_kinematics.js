export function runForwardKinematicsTests() {
    const s = window.sample;
    const K = s.RobotKinematics;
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
    }
    s.stopLoop();
    try {
        const zero = K.forward([0, 0, 0, 0, 0, 0]);
        check(Math.hypot(zero.position.x, zero.position.y - 3.7,
            zero.position.z) < 1e-9 && zero.frames.length === 6,
        'FK did not produce the known zero pose.', zero.position);
        const yaw = K.forward([90, 0, 0, 0, 0, 0]);
        check(Math.hypot(zero.position.x - yaw.position.x,
            zero.position.y - yaw.position.y,
            zero.position.z - yaw.position.z) < 1e-9,
        'Base yaw changed the straight vertical tool position.');
        results.push({ test: 'Known FK poses' });

        for (const poseName of Object.keys(s.POSES)) {
            resetManual();
            s.applyPose(poseName);
            s.advanceFixed(14);
            s.updateReadouts();
            const error = s.robot.fk.error;
            check(error.position < 0.05 && error.orientation < 3,
                'FK and physical tool differ in ' + poseName + '.', error);
            results.push({
                test: poseName + ' tool pose',
                positionErrorMeters: error.position,
                orientationErrorDegrees: error.orientation
            });
        }

        resetManual();
        s.setDemo(true);
        let maxPosition = 0;
        let maxOrientation = 0;
        s.advanceFixed(600, function (tick) {
            if (tick % 24) {
                return;
            }
            s.updateReadouts();
            maxPosition = Math.max(maxPosition, s.robot.fk.error.position);
            maxOrientation = Math.max(maxOrientation, s.robot.fk.error.orientation);
            check(Number.isFinite(maxPosition) && Number.isFinite(maxOrientation),
                'FK comparison became non-finite.');
        });
        check(maxPosition < 0.08 && maxOrientation < 4,
            'FK soak error exceeded tolerance.', [maxPosition, maxOrientation]);
        results.push({
            test: 'Ten simulated minutes',
            maxPositionErrorMeters: maxPosition,
            maxOrientationErrorDegrees: maxOrientation
        });

        resetManual();
        toggle('fk-axes', false);
        toggle('trail', false);
        check(!s.robot.fk.axes.enabled && !s.robot.fk.trail.visible,
            'FK visualization toggles failed.');
        s.setPhysicsShapes(true);
        const initial = JSON.stringify(s.counts());
        const marker = s.robot.fk.marker;
        for (let index = 0; index < 10; index++) {
            s.resetSimulation();
            s.advanceFixed(0.1);
        }
        check(JSON.stringify(s.counts()) === initial &&
            marker !== s.robot.fk.marker, 'FK reset leaked or failed to rebuild.');
        check(document.getElementById('fk-axes').checked &&
            document.getElementById('trail').checked &&
            s.robot.fk.axes.enabled && s.robot.fk.trail.visible,
        'Reset did not restore FK visualization controls.');
        results.push({ test: 'Visualization toggles and ten resets' });
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
