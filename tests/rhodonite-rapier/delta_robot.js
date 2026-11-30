// Run from the Rhodonite + Rapier Delta Robot sample's browser console.
export function runDeltaRobotTests() {
    const s = window.sample;
    const k = s.DeltaKinematics;
    const t = s.DeltaTrajectory;
    const results = [];
    function check(condition, message, detail) {
        if (!condition) throw new Error(message +
            (detail === undefined ? '' : ' ' + JSON.stringify(detail)));
    }
    function distance(a, b) {
        return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
    }
    function reset() {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
    }
    s.stopLoop();
    try {
        const imports = JSON.parse(
            document.querySelector('script[type="importmap"]').textContent).imports;
        check(imports.rhodonite.includes('rhodonite@' +
            s.RHODONITE_VERSION + '/') &&
            imports.rapier3d.includes('rapier3d-compat@' +
            s.RAPIER_VERSION + '/'),
        'Rhodonite and Rapier versions are not pinned.', imports);
        results.push({
            test: 'Pinned graphics and physics versions',
            rhodonite: s.RHODONITE_VERSION,
            rapier: s.RAPIER_VERSION
        });

        const home = k.forward(s.HOME_ANGLES);
        const roundTrip = k.inverse(home.position);
        check(home.valid && roundTrip.reachable &&
            roundTrip.positionError < 0.001 &&
            roundTrip.angles.every(function (angle, index) {
                return Math.abs(angle - s.HOME_ANGLES[index]) < 0.001;
            }), 'Delta IK/FK home round trip failed.');
        const offset = home.position.clone().add(
            new k.Vec3(0.08, 0, -0.08));
        const offsetIK = k.inverse(offset);
        check(offsetIK.reachable && offsetIK.positionError < 0.001,
            'Delta offset IK/FK round trip failed.', offsetIK);
        results.push({
            test: 'Delta analytic IK/FK',
            offsetError: offsetIK.positionError
        });

        for (const name of ['CIRCLE', 'POLYGON', 'Z_SWEEP', 'PAYLOAD']) {
            let maximumSpeed = 0;
            const duration = t.duration(name);
            for (let time = 0; time < duration; time += s.TIME_STEP) {
                maximumSpeed = Math.max(maximumSpeed, distance(
                    t.position(name, k.homePosition, time),
                    t.position(name, k.homePosition,
                        time + s.TIME_STEP)) / s.TIME_STEP);
            }
            check(maximumSpeed < 0.25 &&
                k.inverse(t.position(name, k.homePosition,
                    duration / 3)).reachable,
            'A Delta trajectory is not smooth and reachable.', name);
        }
        results.push({ test: 'Smooth reachable trajectories', passed: true });

        reset();
        s.targetPosition.copy(offset);
        const solved = s.solveTarget(true);
        let maximumConstraintError = 0;
        s.advanceFixed(6, function () {
            maximumConstraintError = Math.max(
                maximumConstraintError, s.constraintError());
        });
        const finalError = distance(
            offset, s.robot.platform.getPosition());
        check(solved.reachable && finalError < 0.025 &&
            maximumConstraintError < 0.055,
        'The closed Delta chains did not track a physical target.', {
            solved, finalError, maximumConstraintError
        });
        check(s.robot.rods.length === 6 &&
            s.counts().bodies === 12 &&
            s.counts().joints === 16,
        'Closed-chain body or joint counts changed.', s.counts());
        results.push({
            test: 'Physical closed-chain tracking',
            finalPositionError: finalError,
            maximumConstraintError
        });

        s.resetSimulation();
        s.setDemo(true);
        let demoError = 0;
        s.advanceFixed(65, function () {
            demoError = Math.max(demoError,
                distance(s.commandPosition,
                    s.robot.platform.getPosition()));
            return s.task.active;
        });
        check(s.task.state === 'SUCCESS' &&
            demoError < 0.065,
        'The Delta task sequence did not finish cleanly.', {
            state: s.task.state,
            failure: s.task.lastFailure,
            demoError
        });
        results.push({
            test: 'Auto Demo sequence',
            elapsed: s.task.elapsed,
            maximumError: demoError
        });

        s.resetSimulation();
        s.advanceFixed(3);
        s.robot.joints.forEach(function (joint) {
            joint.torque = 0;
            joint.joint.setMotorMaxForce(0);
        });
        s.advanceFixed(5);
        check(s.task.state === 'FAIL' &&
            s.task.lastFailure === 'Platform lost the commanded path',
        'A zero-torque failure was not detected.', {
            state: s.task.state,
            failure: s.task.lastFailure
        });
        results.push({ test: 'Torque-loss failure', passed: true });

        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 5; index++) reset();
        s.resetSimulation();
        check(JSON.stringify(s.counts()) === first,
            'Delta reset leaked Rhodonite or Rapier objects.',
            [first, s.counts()]);
        check(s.task.state === 'HOME' &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            document.getElementById('status').textContent.startsWith(
                s.renderer),
        'Delta defaults or renderer status are incorrect.');
        results.push({
            test: 'Reset cleanup and renderer',
            counts: JSON.parse(first),
            renderer: s.renderer
        });
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
