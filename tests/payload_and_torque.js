// Run from the Payload and Torque sample's browser console; no test framework or build is required.
export function runPayloadAndTorqueTests() {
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
        updateReadouts();
    }
    function resetForTest() {
        resetSimulation();
        setDemo(false);
        setPhysicsShapes(false);
        document.getElementById('continuous').checked = false;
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
            // Servo lag with the light payload, under overload and at the end
            // of the stage without payload.
            let lightLag = 0;
            let overloadLag = 0;
            let recoveredLag = 0;
            advance(40, function () {
                watch();
                if (demoTracing) {
                    if (!ikResult.converged) {
                        unconverged++;
                    }
                    let lag = 0;
                    for (const joint of robot.joints) {
                        lag = Math.max(lag, Math.abs(joint.command - getJointAngle(joint)));
                    }
                    maximumLag = Math.max(maximumLag, lag);
                    if (demoTime < 6) {
                        lightLag = Math.max(lightLag, lag);
                    } else if (demoTime >= 12 && demoTime < 18) {
                        overloadLag = Math.max(overloadLag, lag);
                    } else if (demoTime >= 34 && demoTime < 36) {
                        recoveredLag = Math.max(recoveredLag, lag);
                    }
                }
            });
            check(lightLag < 2 && overloadLag > 30 && recoveredLag < 2,
                'Auto Demo did not hold 2 kg, lose 10 kg and recover without payload: ' +
                JSON.stringify([lightLag, overloadLag, recoveredLag]));
            setDemo(false);
            advance(1, watch);
            applyPose('folded');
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
        setPayload(2, true);
        const torque2 = robot.joints.map(function (joint) {
            return calculatePayloadTorque(joint);
        });
        setPayload(5, true);
        const torque5 = robot.joints.map(function (joint) {
            return calculatePayloadTorque(joint);
        });
        const ratios = torque5.map(function (value, index) {
            return torque2[index] > 1e-10 ? value / torque2[index] : 0;
        });
        check(torque5.every(function (value, index) {
            return Math.abs(value - torque2[index] * 2.5) < 1e-5;
        }),
            'Estimated gravity torque is not linear in payload mass.');
        check(robot.payloadAggregate.body.getMassProperties().mass === 5,
            'Changing payload mass did not update the physical body.');
        results.push({ test: 'Mass-proportional gravity torque', ratios: ratios });

        scene.getPhysicsEngine().setGravity(new BABYLON.Vector3(0, 0, 0));
        const zeroGravity = robot.joints.map(function (joint) {
            return calculatePayloadTorque(joint);
        });
        check(zeroGravity.every(function (value) { return value === 0; }),
            'Gravity OFF did not remove estimated payload torque.');
        setPayload(5, false);
        check(robot.payloadAggregate.body.getMassProperties().mass <= 0.0011,
            'Payload OFF did not remove effective mass.');
        check(robot.payload.material.alpha === 0,
            'Payload OFF did not hide the visual payload.');
        results.push({ test: 'Gravity and payload OFF', passed: true });

        resetForTest();
        setPayload(5, true);
        updateReadouts();
        const estimated = Math.max(...robot.joints.map(function (joint) {
            return joint.torqueUse;
        }));
        check(estimated > 1, 'Loaded home pose did not expose motor saturation.');
        applyPose('lift');
        advance(12);
        check(robot.joints.some(function (joint) {
            return Math.abs(getJointAngle(joint) - joint.target) > 10;
        }), 'Saturated physical arm unexpectedly reached every target without load error.');
        results.push({
            test: 'Physical motor saturation',
            maximumTorqueUse: estimated,
            physicalErrorMeters: robot.ikError.position
        });

        resetForTest();
        setPayload(0.5, true);
        applyPose('home');
        advance(8);
        const normalError = robot.ikError.position;
        const shoulder = robot.joints[1];
        shoulder.torque = 0.1;
        shoulder.constraint.setAxisMotorMaxForce(shoulder.motorAxis, shoulder.torque);
        advance(3);
        const lowTorqueError = robot.ikError.position;
        check(normalError < 0.1 && lowTorqueError > normalError + 0.05,
            'Reducing actuator torque did not increase physical tracking error.');
        results.push({
            test: 'Torque cap affects physical tracking',
            normalErrorMeters: normalError,
            lowTorqueErrorMeters: lowTorqueError
        });

        resetForTest();
        setDemo(true);
        let maxPosition = 0;
        let maxSpeed = 0;
        let maxLimitOvershoot = 0;
        let saw2Kg = false;
        let saw5Kg = false;
        let saw10Kg = false;
        advance(600, function () {
            saw2Kg = saw2Kg || payloadEnabled && payloadMass === 2;
            saw5Kg = saw5Kg || payloadEnabled && payloadMass === 5;
            saw10Kg = saw10Kg || payloadEnabled && payloadMass === 10;
            for (const aggregate of robot.aggregates) {
                const position = aggregate.transformNode.position.length();
                const speed = aggregate.body.getAngularVelocity().length();
                check(Number.isFinite(position) && Number.isFinite(speed),
                    'Payload Auto Demo produced a non-finite body state.');
                maxPosition = Math.max(maxPosition, position);
                maxSpeed = Math.max(maxSpeed, speed);
            }
            for (const joint of robot.joints) {
                const angle = getJointAngle(joint);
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

        for (let index = 0; index < 20; index++) {
            resetForTest();
        }
        resetSimulation();
        check(scene.getPhysicsEngine().getBodies().length === 10 && scene.meshes.length === 26,
            'Reset leaked payload bodies or meshes.');
        check(autoDemo && document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            payloadMass === 2 && payloadEnabled &&
            robot.payloadAggregate.body.getMassProperties().mass > 1.99,
        'Reset did not restore default payload, demo and shape controls.');
        results.push({ test: 'Twenty resets', passed: true });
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
