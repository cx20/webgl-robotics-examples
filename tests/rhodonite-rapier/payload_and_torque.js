export function runPayloadAndTorqueTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined
                ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function resetManual() {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
        document.getElementById('continuous').checked = false;
    }

    s.stopLoop();
    try {
        resetManual();
        s.setPayload(2, true);
        const torque2 = s.robot.joints.map(s.calculatePayloadTorque);
        s.setPayload(5, true);
        const torque5 = s.robot.joints.map(s.calculatePayloadTorque);
        check(torque5.every(function (value, index) {
            return Math.abs(value - torque2[index] * 2.5) < 1e-5;
        }) && Math.abs(s.robot.payload.body.mass() - 5) < 1e-5,
        'Physical payload mass or torque estimate is not linear.',
        [torque2, torque5, s.robot.payload.body.mass()]);
        s.world.gravity = { x: 0, y: 0, z: 0 };
        check(s.robot.joints.every(function (joint) {
            return s.calculatePayloadTorque(joint) === 0;
        }), 'Gravity OFF did not remove payload torque.');
        s.setPayload(5, false);
        check(s.robot.payload.body.mass() < 0.0011 &&
            !s.robot.payload.mesh.getSceneGraph().isVisible,
        'Payload OFF retained physical or visual presence.');
        results.push({ test: 'Mass, gravity and payload ON / OFF' });

        resetManual();
        s.setPayload(5, true);
        s.updateReadouts();
        check(s.robot.joints.some(function (joint) {
            return joint.torqueUse > 1;
        }), 'Loaded pose did not expose motor saturation.');
        s.applyPose('lift');
        s.advanceFixed(14);
        check(s.robot.joints.some(function (joint) {
            return Math.abs(
                s.getJointAngle(joint) - joint.target) > 8;
        }), 'Five-kilogram payload unexpectedly reached every target.',
        s.robot.joints.map(function (joint) {
            return Math.abs(s.getJointAngle(joint) - joint.target);
        }));

        resetManual();
        s.setPayload(0.5, true);
        s.applyPose('home');
        s.advanceFixed(10);
        const normalError = s.robot.fk.error.position;
        s.robot.joints[1].torque = 0.1;
        s.robot.joints[1].joint.setMotorMaxForce(0.1);
        s.advanceFixed(3);
        check(normalError < 0.01 &&
            s.robot.fk.error.position > normalError + 0.03,
        'Reducing the motor torque cap did not affect physical tracking.',
        [normalError, s.robot.fk.error.position]);
        results.push({ test: 'Physical motor saturation and torque cap' });

        resetManual();
        s.setDemo(true);
        const seen = new Set();
        let maxPosition = 0;
        let maxSpeed = 0;
        let maxLimit = 0;
        s.advanceFixed(120, function (tick) {
            if (tick % 24) return;
            seen.add(s.payloadMass);
            for (const body of s.robot.bodies) {
                const position = body.body.translation();
                const velocity = body.body.angvel();
                const distance = Math.hypot(
                    position.x, position.y, position.z);
                const speed = Math.hypot(
                    velocity.x, velocity.y, velocity.z);
                check(Number.isFinite(distance) &&
                    Number.isFinite(speed),
                'Payload body became non-finite.');
                maxPosition = Math.max(maxPosition, distance);
                maxSpeed = Math.max(maxSpeed, speed);
            }
            for (const joint of s.robot.joints) {
                const angle = s.getJointAngle(joint);
                maxLimit = Math.max(maxLimit,
                    joint.spec.min - angle,
                    angle - joint.spec.max, 0);
            }
        });
        check([0, 2, 5, 10].every(function (mass) {
            return seen.has(mass);
        }), 'Payload Auto Demo did not visit every mass stage.',
        [...seen]);
        check(maxLimit < 6 && maxPosition < 8 && maxSpeed < 60,
            'Payload overload simulation diverged.',
            [maxLimit, maxPosition, maxSpeed]);
        results.push({
            test: 'Payload Auto Demo stability',
            seenMasses: [...seen],
            maxPositionMeters: maxPosition,
            maxAngularSpeed: maxSpeed,
            maxLimitOvershootDegrees: maxLimit
        });

        resetManual();
        s.setPayload(2, true);
        s.setPhysicsShapes(true);
        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 10; index++) {
            s.resetSimulation();
            s.advanceFixed(0.1);
        }
        check(JSON.stringify(s.counts()) === first,
            'Payload reset leaked Rhodonite or Rapier objects.',
            [first, s.counts()]);
        check(s.autoDemo && s.payloadEnabled && s.payloadMass === 2 &&
            Math.abs(s.robot.payload.body.mass() - 2) < 1e-5 &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked,
        'Reset did not restore payload defaults.');
        results.push({ test: 'Ten resets' });
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
