// Run from the three.js + PhysX Payload and Torque sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page.
export function runPayloadAndTorqueTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message) {
        if (!condition) {
            throw new Error(message);
        }
    }
    function advance(seconds, inspect) {
        for (let i = 0; i < Math.round(seconds / s.TIME_STEP); i++) {
            s.world.step();
            if (inspect) {
                inspect();
            }
        }
        s.updateReadouts();
    }
    function resetForTest() {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
        document.getElementById('continuous').checked = false;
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
                    maximumRateStep = Math.max(
                        maximumRateStep, Math.abs(joint.commandRate - rates[index]));
                    rates[index] = joint.commandRate;
                });
            };
            let unconverged = 0;
            let maximumLag = 0;
            // Servo lag with the light payload, under overload and at the end
            // of the stage without payload.
            let lightLag = 0;
            let overloadLag = 0;
            let recoveredLag = 0;
            advance(40, function () {
                watch();
                if (s.demoTracing) {
                    if (!s.ikResult.converged) {
                        unconverged++;
                    }
                    let lag = 0;
                    for (const joint of s.robot.joints) {
                        lag = Math.max(lag, Math.abs(joint.command - s.getJointAngle(joint)));
                    }
                    maximumLag = Math.max(maximumLag, lag);
                    if (s.demoTime < 6) {
                        lightLag = Math.max(lightLag, lag);
                    } else if (s.demoTime >= 12 && s.demoTime < 18) {
                        overloadLag = Math.max(overloadLag, lag);
                    } else if (s.demoTime >= 34 && s.demoTime < 36) {
                        recoveredLag = Math.max(recoveredLag, lag);
                    }
                }
            });
            check(lightLag < 2 && overloadLag > 30 && recoveredLag < 2,
                'Auto Demo did not hold 2 kg, lose 10 kg and recover without payload: ' +
                JSON.stringify([lightLag, overloadLag, recoveredLag]));
            s.setDemo(false);
            advance(1, watch);
            s.applyPose('folded');
            advance(8, watch);
            check(maximumRateStep < 2 && unconverged === 0,
                'IK Auto Demo or manual move was not smooth.');
            results.push({
                test: 'Smooth IK tracking',
                maximumRateStepDegreesPerSecond: maximumRateStep,
                maximumServoLagDegrees: maximumLag,
                lightPayloadLagDegrees: lightLag,
                overloadLagDegrees: overloadLag,
                recoveredLagDegrees: recoveredLag,
                unconvergedSteps: unconverged
            });
        }

        resetForTest();
        s.setPayload(2, true);
        const torque2 = s.robot.joints.map(function (joint) {
            return s.calculatePayloadTorque(joint);
        });
        s.setPayload(5, true);
        const torque5 = s.robot.joints.map(function (joint) {
            return s.calculatePayloadTorque(joint);
        });
        const ratios = torque5.map(function (value, index) {
            return Math.abs(torque2[index]) > 1e-10 ? value / torque2[index] : 0;
        });
        check(torque5.every(function (value, index) {
            return Math.abs(value - torque2[index] * 2.5) < 1e-5;
        }),
            'Estimated gravity torque is not linear in payload mass.');
        check(Math.abs(s.robot.links.payload.actor.getMass() - 5) < 1e-6,
            'Changing payload mass did not update the physical body.');
        results.push({ test: 'Mass-proportional gravity torque', ratios: ratios });

        s.world.setGravity(0);
        const zeroGravity = s.robot.joints.map(function (joint) {
            return s.calculatePayloadTorque(joint);
        });
        check(zeroGravity.every(function (value) { return value === 0; }),
            'Gravity OFF did not remove estimated payload torque.');
        s.setPayload(5, false);
        check(s.robot.links.payload.actor.getMass() <= 0.0011,
            'Payload OFF did not remove effective mass.');
        check(s.robot.payloadMesh.material.opacity === 0 && !s.robot.payloadMesh.visible,
            'Payload OFF did not hide the visual payload.');
        results.push({ test: 'Gravity and payload OFF', passed: true });

        resetForTest();
        s.setPayload(5, true);
        s.updateReadouts();
        const estimated = Math.max(...s.robot.joints.map(function (joint) {
            return joint.torqueUse;
        }));
        check(estimated > 1, 'Loaded home pose did not expose motor saturation.');
        s.applyPose('lift');
        advance(12);
        check(s.robot.joints.some(function (joint) {
            return Math.abs(s.getJointAngle(joint) - joint.target) > 10;
        }), 'Saturated physical arm unexpectedly reached every target without load error.');
        results.push({
            test: 'Physical motor saturation',
            maximumTorqueUse: estimated,
            physicalErrorMeters: s.robot.ikError.position
        });

        // The arm and the payload together are what a motor has to hold. The
        // other motors are made strong, and one gets a limit a little above
        // or below the total that the page shows.
        [
            { joint: 1, pose: 'ready', mass: 5 },
            { joint: 2, pose: 'lift', mass: 5 },
            { joint: 4, pose: 'home', mass: 2 }
        ].forEach(function (entry) {
            const joint = function () { return s.robot.joints[entry.joint]; };
            const cap = function (target, torque) {
                target.torque = torque;
                s.Articulation.setTorque(target.record, target.torque);
            };
            const movement = function (factor) {
                resetForTest();
                s.robot.joints.forEach(function (target) { cap(target, 1000); });
                s.setPayload(entry.mass, entry.mass > 0);
                s.applyPose(entry.pose);
                advance(6);
                s.updateReadouts();
                const start = s.getJointAngle(joint());
                const total = Math.abs(joint().armTorque + joint().payloadTorque);
                const parts = document.getElementById(joint().spec.name + '-parts').textContent;
                const load = document.getElementById(joint().spec.name + '-load').textContent;
                check(parts.split(' / ').length === 2 && load.startsWith(total.toFixed(1) + ' N m / '),
                    'The panel does not show the parts and the total: ' + parts + ', ' + load);
                check(Math.abs(s.robot.joints[0].armTorque + s.robot.joints[0].payloadTorque) < 0.01,
                    'The vertical base joint shows a gravity torque.');
                cap(joint(), factor * total);
                advance(1.5);
                return { total: total, arm: joint().armTorque, degrees: Math.abs(s.getJointAngle(joint()) - start) };
            };
            const held = movement(1.05);
            const lost = movement(0.93);
            check(held.degrees < 1 && lost.degrees > 1,
                'The total torque is not what the motor has to hold: ' +
                JSON.stringify([entry, held, lost]));
            results.push({
                test: 'Holding torque ' + joint().spec.name + ' ' + entry.pose + ' ' + entry.mass + ' kg',
                totalNewtonMeters: held.total,
                movedAboveDegrees: held.degrees,
                movedBelowDegrees: lost.degrees
            });
        });
        // In the Ready pose the arm pulls the shoulder against the payload.
        resetForTest();
        s.setPayload(5, true);
        s.applyPose('ready');
        s.robot.joints.forEach(function (target) { target.torque = 1000; s.Articulation.setTorque(target.record, target.torque); });
        advance(6);
        s.updateReadouts();
        {
            const shoulder = s.robot.joints[1];
            check(shoulder.armTorque < -10 && shoulder.payloadTorque > 30 &&
                Math.abs(shoulder.torqueUse * 1000 - (shoulder.armTorque + shoulder.payloadTorque)) < 1e-6,
                'The torques of the arm and the payload were not added with their signs: ' +
                JSON.stringify([shoulder.armTorque, shoulder.payloadTorque, shoulder.torqueUse]));
            results.push({ test: 'Arm against payload', armNewtonMeters: shoulder.armTorque,
                payloadNewtonMeters: shoulder.payloadTorque });
        }

        resetForTest();
        s.setPayload(0.5, true);
        s.applyPose('home');
        advance(8);
        const normalError = s.robot.ikError.position;
        const shoulder = s.robot.joints[1];
        shoulder.torque = 0.1;
        s.Articulation.setTorque(shoulder.record, shoulder.torque);
        advance(3);
        const lowTorqueError = s.robot.ikError.position;
        check(normalError < 0.1 && lowTorqueError > normalError + 0.05,
            'Reducing actuator torque did not increase physical tracking error.');
        results.push({
            test: 'Torque cap affects physical tracking',
            normalErrorMeters: normalError,
            lowTorqueErrorMeters: lowTorqueError
        });

        resetForTest();
        s.setDemo(true);
        let maxPosition = 0;
        let maxSpeed = 0;
        let maxLimitOvershoot = 0;
        let saw2Kg = false;
        let saw5Kg = false;
        let saw10Kg = false;
        advance(600, function () {
            saw2Kg = saw2Kg || s.payloadEnabled && s.payloadMass === 2;
            saw5Kg = saw5Kg || s.payloadEnabled && s.payloadMass === 5;
            saw10Kg = saw10Kg || s.payloadEnabled && s.payloadMass === 10;
            for (const body of s.robot.articulation.links.slice(1)) {
                const pose = body.actor.getGlobalPose().p;
                const position = Math.hypot(pose.x, pose.y, pose.z);
                const turn = body.actor.getAngularVelocity();
                const speed = Math.hypot(turn.x, turn.y, turn.z);
                check(Number.isFinite(position) && Number.isFinite(speed),
                    'Payload Auto Demo produced a non-finite body state.');
                maxPosition = Math.max(maxPosition, position);
                maxSpeed = Math.max(maxSpeed, speed);
            }
            for (const joint of s.robot.joints) {
                const angle = s.getJointAngle(joint);
                check(Number.isFinite(angle), 'Payload Auto Demo produced a non-finite joint angle.');
                maxLimitOvershoot = Math.max(maxLimitOvershoot,
                    joint.spec.min - angle, angle - joint.spec.max, 0);
            }
        });
        check(saw2Kg && saw5Kg && saw10Kg,
            'Payload Auto Demo did not visit its 2, 5 and 10 kg stages.');
        check(maxLimitOvershoot < 6,
            'Payload Auto Demo exceeded physical joint limits by more than the solver tolerance.');
        // An overloaded arm drops onto its joint stops. The 0.3 kg tool flange
        // between the wrist and the payload briefly spins at about 40 rad/s then.
        check(maxPosition < 8 && maxSpeed < 60,
            'Payload Auto Demo diverged: ' + JSON.stringify([maxPosition, maxSpeed]));
        results.push({
            test: 'Ten simulated minutes',
            maxPositionMeters: maxPosition,
            maxAngularSpeed: maxSpeed,
            maxLimitOvershootDegrees: maxLimitOvershoot
        });

        resetForTest();
        s.setPhysicsShapes(true);
        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 20; index++) {
            s.resetSimulation();
            advance(0.1);
        }
        check(JSON.stringify(s.counts()) === first, 'Reset leaked payload shapes or meshes.');
        check(s.autoDemo && document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            s.payloadMass === 2 && s.payloadEnabled &&
            s.robot.links.payload.actor.getMass() > 1.99,

        'Reset did not restore default payload, demo and shape controls.');
        results.push({ test: 'Twenty resets', passed: true });
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
