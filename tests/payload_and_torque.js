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
            return Math.abs(torque2[index]) > 1e-10 ? value / torque2[index] : 0;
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

        // The arm and the payload together are what a motor has to hold. The
        // other motors are made strong, and one gets a limit a little above
        // or below the total that the page shows.
        // Havok keeps to this with light loads; the page of the sample has more.
        [
            { joint: 2, pose: 'home', mass: 2 },
            { joint: 4, pose: 'home', mass: 2 }
        ].forEach(function (entry) {
            const joint = function () { return robot.joints[entry.joint]; };
            const cap = function (target, torque) {
                target.torque = torque;
                target.constraint.setAxisMotorMaxForce(target.motorAxis, target.torque);
            };
            const movement = function (factor) {
                resetForTest();
                robot.joints.forEach(function (target) { cap(target, 1000); });
                setPayload(entry.mass, entry.mass > 0);
                applyPose(entry.pose);
                advance(6);
                updateReadouts();
                const start = getJointAngle(joint());
                const total = Math.abs(joint().armTorque + joint().payloadTorque);
                const parts = document.getElementById(joint().spec.name + '-parts').textContent;
                const load = document.getElementById(joint().spec.name + '-load').textContent;
                check(parts.split(' / ').length === 2 && load.startsWith(total.toFixed(1) + ' N m / '),
                    'The panel does not show the parts and the total: ' + parts + ', ' + load);
                check(Math.abs(robot.joints[0].armTorque + robot.joints[0].payloadTorque) < 0.01,
                    'The vertical base joint shows a gravity torque.');
                cap(joint(), factor * total);
                advance(1.5);
                return { total: total, arm: joint().armTorque, degrees: Math.abs(getJointAngle(joint()) - start) };
            };
            const held = movement(1.1);
            const lost = movement(0.85);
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
        setPayload(5, true);
        applyPose('ready');
        robot.joints.forEach(function (target) { target.torque = 1000; target.constraint.setAxisMotorMaxForce(target.motorAxis, target.torque); });
        advance(6);
        updateReadouts();
        {
            const shoulder = robot.joints[1];
            check(shoulder.armTorque < -10 && shoulder.payloadTorque > 30 &&
                Math.abs(shoulder.torqueUse * 1000 - (shoulder.armTorque + shoulder.payloadTorque)) < 1e-6,
                'The torques of the arm and the payload were not added with their signs: ' +
                JSON.stringify([shoulder.armTorque, shoulder.payloadTorque, shoulder.torqueUse]));
            results.push({ test: 'Arm against payload', armNewtonMeters: shoulder.armTorque,
                payloadNewtonMeters: shoulder.payloadTorque });
        }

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
