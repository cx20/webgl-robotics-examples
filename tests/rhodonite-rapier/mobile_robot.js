// Run from the Rhodonite + Rapier Mobile Robot sample's browser console.
export function runMobileRobotTests() {
    const s = window.sample;
    const drive = s.DifferentialDrive;
    const results = [];
    function check(condition, message, detail) {
        if (!condition) throw new Error(message +
            (detail === undefined ? '' : ' ' + JSON.stringify(detail)));
    }
    function speed(body) {
        const velocity = body.body.linvel();
        return Math.hypot(velocity.x, velocity.y, velocity.z);
    }
    function runScenario(name, seconds) {
        s.scenario = name;
        s.resetSimulation();
        s.setDemo(true);
        let maximumSlip = 0;
        let maximumOdometryError = 0;
        let maximumWheelStep = 0;
        const previous = s.robot.wheels.map(function (wheel) {
            return wheel.targetSpeed;
        });
        s.advanceFixed(seconds, function () {
            const pose = s.getPhysicalPose();
            maximumSlip = Math.max(maximumSlip,
                s.wheelSlip(s.robot.wheels[0]),
                s.wheelSlip(s.robot.wheels[1]));
            maximumOdometryError = Math.max(maximumOdometryError,
                Math.hypot(pose.x - s.odometry.x,
                    pose.z - s.odometry.z));
            s.robot.wheels.forEach(function (wheel, index) {
                maximumWheelStep = Math.max(maximumWheelStep,
                    Math.abs(wheel.targetSpeed - previous[index]));
                previous[index] = wheel.targetSpeed;
            });
            return s.task.active;
        });
        const pose = s.getPhysicalPose();
        return {
            state: s.task.state,
            failure: s.task.lastFailure,
            elapsed: s.task.elapsed,
            goals: s.goalIndex,
            pose,
            speed: speed(s.robot.chassisBody),
            odometryError: Math.hypot(
                pose.x - s.odometry.x, pose.z - s.odometry.z),
            maximumOdometryError,
            maximumSlip,
            maximumWheelStep,
            obstacleStopped: s.obstacleStopped,
            sensor: s.sensorDistances[1]
        };
    }
    s.stopLoop();
    try {
        const speeds = drive.wheelSpeeds(0.5, 0.6);
        const roundTrip = drive.twist(speeds.left, speeds.right);
        check(Math.abs(roundTrip.linear - 0.5) < 1e-6 &&
            Math.abs(roundTrip.angular - 0.6) < 1e-6,
        'Differential-drive equations did not round trip.');
        const straight = drive.wheelSpeeds(0.4, 0);
        const spin = drive.wheelSpeeds(0, 0.8);
        check(Math.abs(straight.left - straight.right) < 1e-6 &&
            Math.abs(spin.left + spin.right) < 1e-6,
        'Differential-drive commands are asymmetric.');
        results.push({ test: 'Differential-drive kinematics', passed: true });

        s.scenario = 'obstacle';
        s.resetSimulation();
        const axleZ = s.robot.wheels[0].body.getPosition().z;
        const chassisZ = s.robot.chassisBody.getPosition().z;
        const casterZ = s.robot.caster.getPosition().z;
        const wheelQ = s.robot.wheels[0].body.getRotation();
        check(Math.abs(chassisZ - axleZ - 0.28) < 1e-5 &&
            Math.abs(casterZ - chassisZ - 0.46) < 1e-5 &&
            2 * (wheelQ.x * wheelQ.y - wheelQ.w * wheelQ.z) > 0.999,
        'The caster and chassis must be ahead of the axle, with wheel +Y along native +X.');
        const rays = s.robot.view.sensorRays;
        check(Math.abs(s.sensorDistances[1] - (2.6 - 0.225 - chassisZ - 0.62)) < 0.005 &&
            Math.abs(rays[1].position.z - s.sensorDistances[1] / 2 -
            chassisZ - 0.62) < 0.005 &&
            rays[0].position.x > 0 && rays[2].position.x < 0,
        'Sensor rays must start at the chassis nose and fan out in task yaw order.');
        s.setDemo(false);
        s.targetLinearSpeed = 0.3;
        s.advanceFixed(1);
        check(s.robot.wheels[0].body.getPosition().z > 0.1 &&
            s.getPhysicalPose().z < -0.1 && s.odometry.z < -0.1,
        'Forward motion must increase native Z but decrease the displayed task Z.');
        results.push({ test: 'Native axle, sensors and forward drive', passed: true });

        // The wheel encoders must be calibrated against the motion on Rapier.
        const turnRatios = [0.6, -0.6].map(function (rate) {
            s.scenario = 'normal';
            s.resetSimulation();
            s.setDemo(false);
            s.advanceFixed(1);
            let physicalTurn = 0;
            let odometryTurn = 0;
            let lastPhysical = s.physicalYaw;
            let lastOdometry = s.odometry.yaw;
            s.targetAngularSpeed = rate;
            s.advanceFixed(8, function () {
                physicalTurn += drive.wrapAngle(s.physicalYaw - lastPhysical);
                odometryTurn += drive.wrapAngle(s.odometry.yaw - lastOdometry);
                lastPhysical = s.physicalYaw;
                lastOdometry = s.odometry.yaw;
                return true;
            });
            return odometryTurn / physicalTurn;
        });
        check(turnRatios.every(function (ratio) { return Math.abs(ratio - 1) < 0.005; }),
            'Wheel odometry is not calibrated for turning.', turnRatios);
        results.push({ test: 'Odometry calibration', turnAngleRatios: turnRatios });

        const normal = runScenario('normal', 50);
        check(normal.state === 'SUCCESS' && normal.goals === 4 &&
            Math.hypot(normal.pose.x, normal.pose.z) < 0.09 &&
            normal.speed < 0.09 &&
            normal.maximumOdometryError < 0.32 &&
            normal.maximumWheelStep < 0.25,
        'Normal waypoint navigation did not finish cleanly.', normal);
        results.push({ test: 'Waypoint course', result: normal });

        const lowFriction = runScenario('low-friction', 65);
        check(lowFriction.state === 'SUCCESS' &&
            lowFriction.maximumOdometryError >
                normal.maximumOdometryError * 2,
        'Low friction did not expose materially greater odometry error.', {
            normal: normal.maximumOdometryError,
            low: lowFriction.maximumOdometryError
        });
        results.push({ test: 'Low-friction slip', result: lowFriction });

        const obstacle = runScenario('obstacle', 25);
        check(obstacle.state === 'SUCCESS' &&
            obstacle.obstacleStopped &&
            Math.abs(obstacle.sensor -
                s.OBSTACLE_STOP_DISTANCE) < 0.10 &&
            obstacle.speed < 0.09,
        'Obstacle safety stop did not hold.', obstacle);
        results.push({ test: 'Obstacle safety stop', result: obstacle });

        const payload = runScenario('payload', 50);
        check(payload.state === 'SUCCESS' &&
            Math.abs(s.robot.chassisBody.rigidbody.mass -
                (s.CHASSIS_MASS + s.PAYLOAD_MASS)) < 1e-6,
        'The 4 kg payload scenario did not use physical mass.');
        results.push({ test: 'Payload course', result: payload });

        const spinTask = runScenario('spin', 18);
        const q = s.robot.chassisBody.getRotation();
        const forwardX = 2 * (q.x * q.z + q.w * q.y);
        check(spinTask.state === 'SUCCESS' &&
            Math.abs(spinTask.pose.yaw - s.SPIN_TARGET_YAW) < 0.10 &&
            forwardX < -0.9 &&
            Math.hypot(spinTask.pose.x, spinTask.pose.z) < 0.08,
        'Spin-in-place failed.', spinTask);
        results.push({ test: 'Spin in place', result: spinTask });

        // The controller steers by what the wheel encoders add up to. On a floor
        // that grips it still ends near the goal; on a slippery one it believes
        // it has arrived, and the task reports the miss.
        {
            const select = document.getElementById('pose-source');
            check(s.poseSource === 'physical' && select.value === 'physical',
                'The controller does not start on the true pose.');
            select.value = 'odometry';
            select.dispatchEvent(new Event('change'));
            check(s.poseSource === 'odometry' && s.task.state === 'HOME',
                'The selection did not restart the task on odometry.');
            const steered = ['normal', 'low-friction', 'spin'].map(function (name) {
                const run = runScenario(name, 65);
                return {
                    scenario: name,
                    state: run.state,
                    failure: run.failure,
                    seconds: run.elapsed,
                    believed: s.finalGoalError(s.getControlPose()).text,
                    actual: s.finalGoalError(s.getPhysicalPose()).text
                };
            });
            check(steered[0].state === 'SUCCESS' && parseFloat(steered[0].believed) < 0.06 &&
                parseFloat(steered[0].actual) < 0.35,
                'Steering by odometry missed the goal on a floor that grips.', steered[0]);
            check(steered[1].state === 'FAIL' && parseFloat(steered[1].believed) < 0.1 &&
                parseFloat(steered[1].actual) > 1 &&
                steered[1].failure === 'Stopped ' + steered[1].actual + ' from the goal',
                'Steering by odometry on low friction did not report the miss.', steered[1]);
            check(steered[2].state === 'SUCCESS' && parseFloat(steered[2].actual) < 3,
                'The spin by odometry missed its heading.', steered[2]);
            check(select.value === 'odometry', 'Reset changed the selected pose.');
            select.value = 'physical';
            select.dispatchEvent(new Event('change'));
            results.push({ test: 'Steering by odometry', runs: JSON.stringify(steered) });
        }

        // The whole course stays in the trails after the robot has stopped.
        {
            s.scenario = 'normal';
            s.resetSimulation();
            s.setDemo(true);
            for (let tick = 0; tick < 7800 && s.task.active; tick++) {
                s.advanceFixed(s.TIME_STEP);
                s.syncVisuals();
            }
            for (let frame = 0; frame < 1000; frame++) {
                s.syncVisuals();
            }
            const oldest = [s.robot.view.chassisTrail, s.robot.view.odometryTrail].map(function (trail) {
                const point = trail.dots[0].position;
                return trail.dots[0].getSceneGraph().isVisible
                    ? Math.hypot(point.x, point.z) : Infinity;
            });
            check(s.task.state === 'SUCCESS' && Math.max.apply(null, oldest) < 0.1,
                'The trail lost the start of the course.', oldest);
            results.push({ test: 'Trail of the whole course', oldestPointMeters: oldest });
        }

        s.scenario = 'normal';
        s.resetSimulation();
        s.task.pause();
        const elapsed = s.task.elapsed;
        s.advanceFixed(2);
        check(s.task.elapsed === elapsed, 'Paused task advanced.');
        s.task.step();
        s.advanceFixed(s.TIME_STEP);
        check(s.task.elapsed > elapsed, 'Step Task did not advance.');
        results.push({ test: 'Pause and step', passed: true });

        const counts = JSON.stringify(s.counts());
        for (let index = 0; index < 5; index++) {
            s.resetSimulation();
            s.setDemo(false);
        }
        s.resetSimulation();
        check(JSON.stringify(s.counts()) === counts,
            'Mobile reset leaked objects.', [counts, s.counts()]);
        check(s.task.state === 'HOME' &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            document.getElementById('status').textContent.startsWith(
                s.renderer),
        'Mobile defaults or renderer status are incorrect.');
        results.push({
            test: 'Reset cleanup and renderer',
            counts: JSON.parse(counts),
            renderer: s.renderer
        });
        // Show Physics Shapes draws every Rapier collider as the wireframe of
        // a shape of its size, at its place. The shapes were drawn as
        // translucent surfaces of the size of the meshes, which did not show.
        {
            s.resetSimulation();
            s.advanceFixed(0.5);
            const Rn = s.app.Rn;
            const boundsOf = function (position, q, half) {
                const rows = [
                    [1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.z * q.w), 2 * (q.x * q.z + q.y * q.w)],
                    [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z - q.x * q.w)],
                    [2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w), 1 - 2 * (q.x * q.x + q.y * q.y)]
                ];
                const reach = rows.map(function (row) {
                    return Math.abs(row[0]) * half[0] + Math.abs(row[1]) * half[1] + Math.abs(row[2]) * half[2];
                });
                return [position.x - reach[0], position.y - reach[1], position.z - reach[2],
                    position.x + reach[0], position.y + reach[1], position.z + reach[2]];
            };
            const multiply = function (a, b) {
                return {
                    x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                    y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                    z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
                    w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z
                };
            };
            const shapes = [];
            // A body that was moved by hand takes its colliders along in the next step.
            s.world.propagateModifiedBodyPositionsToColliders();
            s.world.colliders.forEach(function (collider) {
                const position = collider.translation();
                const rotation = collider.rotation();
                // A compound shape is drawn as its parts.
                const parts = collider.shape.shapes ? collider.shape.shapes.map(function (part, index) {
                    const local = collider.shape.positions[index];
                    const offset = multiply(multiply(rotation, { x: local.x, y: local.y, z: local.z, w: 0 }),
                        { x: -rotation.x, y: -rotation.y, z: -rotation.z, w: rotation.w });
                    return {
                        shape: part,
                        position: { x: position.x + offset.x, y: position.y + offset.y, z: position.z + offset.z },
                        rotation: multiply(rotation, collider.shape.rotations[index])
                    };
                }) : [{ shape: collider.shape, position: position, rotation: rotation }];
                for (const part of parts) {
                    const half = part.shape.halfExtents
                        ? [part.shape.halfExtents.x, part.shape.halfExtents.y, part.shape.halfExtents.z]
                        : [part.shape.radius,
                            part.shape.halfHeight === undefined ? part.shape.radius : part.shape.halfHeight,
                            part.shape.radius];
                    // A part that is switched off keeps a shape of 1 mm.
                    if (!collider.isEnabled() || Math.max.apply(null, half) < 0.002) {
                        continue;
                    }
                    shapes.push({
                        handle: collider.handle,
                        bounds: boundsOf(part.position, part.rotation, half)
                    });
                }
            });
            const wireframes = function () {
                const list = [];
                for (const entity of s.app.renderPass.entities) {
                    const component = entity.getMesh && entity.getMesh();
                    const primitive = component && component.mesh && component.mesh.primitives[0];
                    const node = entity.getSceneGraph();
                    if (!primitive || primitive.primitiveMode !== Rn.PrimitiveMode.Lines || !node.isVisible) {
                        continue;
                    }
                    const box = node.worldMergedAABB;
                    list.push([box.minPoint.x, box.minPoint.y, box.minPoint.z,
                        box.maxPoint.x, box.maxPoint.y, box.maxPoint.z]);
                }
                return list;
            };
            const drawn = wireframes();
            let largest = 0;
            let worst = -1;
            for (const shape of shapes) {
                let nearest = Infinity;
                for (const bounds of drawn) {
                    nearest = Math.min(nearest, Math.max.apply(null, bounds.map(function (value, index) {
                        return Math.abs(value - shape.bounds[index]);
                    })));
                }
                if (nearest > largest) {
                    largest = nearest;
                    worst = shape.handle;
                }
            }
            const toggle = document.getElementById('shapes');
            toggle.checked = false;
            toggle.dispatchEvent(new Event('change', { bubbles: true }));
            const hidden = wireframes().length;
            toggle.checked = true;
            toggle.dispatchEvent(new Event('change', { bubbles: true }));
            // A wireframe is drawn 1 mm outside its shape.
            check(shapes.length > 0 && largest < 0.002 && hidden === 0 &&
                wireframes().length === drawn.length,
            'Show Physics Shapes does not draw the colliders.',
            { shapes: shapes.length, wireframes: drawn.length, largest: largest, worst: worst, hidden: hidden });
            results.push({
                test: 'Physics shapes',
                shapes: shapes.length,
                wireframes: drawn.length,
                largestDifferenceMillimeters: largest * 1000
            });
        }
        console.table(results);
        return results;
    } finally {
        s.poseSource = 'physical';
        s.scenario = 'normal';
        s.resetSimulation();
        s.startLoop();
    }
}
