import * as pc from 'playcanvas';

// Run from the PlayCanvas + Ammo.js Mobile Robot sample's browser console.
export function runMobileRobotTests() {
    const s = window.sample;
    const drive = s.DifferentialDrive;
    const results = [];
    const check = function (condition, message, detail) {
        if (!condition) {
            throw new Error(message + (detail === undefined
                ? '' : ' ' + JSON.stringify(detail)));
        }
    };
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
                Math.hypot(pose.x - s.odometry.x, pose.z - s.odometry.z));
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
            pose: pose,
            speed: s.robot.chassisBody.rigidbody.linearVelocity.length(),
            odometryError: Math.hypot(pose.x - s.odometry.x,
                pose.z - s.odometry.z),
            maximumOdometryError: maximumOdometryError,
            maximumSlip: maximumSlip,
            maximumWheelStep: maximumWheelStep,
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
        'Wheel commands are not symmetric.');
        results.push({ test: 'Differential-drive kinematics', passed: true });

        const normal = runScenario('normal', 45);
        check(normal.state === 'SUCCESS' && normal.goals === 4 &&
            Math.hypot(normal.pose.x, normal.pose.z) < 0.08 &&
            normal.speed < 0.08 &&
            normal.maximumOdometryError < 0.28 &&
            normal.maximumWheelStep < 0.20,
        'The normal waypoint course did not finish cleanly.', normal);
        results.push({ test: 'Waypoint task', result: normal });

        const lowFriction = runScenario('low-friction', 60);
        check(lowFriction.state === 'SUCCESS' &&
            lowFriction.maximumOdometryError >
                normal.maximumOdometryError * 2.5,
        'Low-friction mode did not expose wheel slip.', {
            normal: normal.maximumOdometryError,
            low: lowFriction.maximumOdometryError
        });
        results.push({ test: 'Low-friction slip', result: lowFriction });

        const obstacle = runScenario('obstacle', 20);
        check(obstacle.state === 'SUCCESS' && obstacle.obstacleStopped &&
            Math.abs(obstacle.sensor - s.OBSTACLE_STOP_DISTANCE) < 0.08 &&
            obstacle.speed < 0.08,
        'The obstacle safety stop did not hold.', obstacle);
        results.push({ test: 'Obstacle stop', result: obstacle });

        const payload = runScenario('payload', 45);
        check(payload.state === 'SUCCESS' &&
            Math.abs(s.robot.chassisBody.rigidbody.mass -
                (s.CHASSIS_MASS + s.PAYLOAD_MASS)) < 1e-6,
        'The payload course did not use the physical chassis mass.');
        results.push({ test: 'Payload course', result: payload });

        const spinTask = runScenario('spin', 15);
        check(spinTask.state === 'SUCCESS' &&
            Math.abs(spinTask.pose.yaw - s.SPIN_TARGET_YAW) < 0.08 &&
            Math.hypot(spinTask.pose.x, spinTask.pose.z) < 0.06,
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
                const point = trail.dots[0].getPosition();
                return trail.dots[0].enabled ? Math.hypot(point.x, point.z) : Infinity;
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

        s.resetSimulation();
        s.setDemo(true);
        s.advanceFixed(60, function () {
            s.robot.bodies.forEach(function (body) {
                const point = body.getPosition();
                check([point.x, point.y, point.z].every(Number.isFinite) &&
                    point.length() < 10, 'Mobile state became non-finite.');
            });
        });
        results.push({ test: 'Endurance stability', passed: true });

        const counts = JSON.stringify(s.counts());
        for (let index = 0; index < 10; index++) {
            s.resetSimulation();
            s.setDemo(false);
        }
        s.resetSimulation();
        check(JSON.stringify(s.counts()) === counts,
            'Mobile reset leaked components.', [counts, s.counts()]);
        check(s.task.state === 'HOME' &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked,
        'Mobile reset did not restore defaults.');
        check(document.getElementById('status').textContent.startsWith(
            s.device.isWebGPU ? 'WebGPU' : 'WebGL 2'),
        'Mobile graphics status is incorrect.');
        results.push({ test: 'Reset and renderer', counts: JSON.parse(counts) });
        // Show Physics Shapes draws every collision shape as the wireframe of
        // a mesh of its size, at its place. The shapes were drawn as
        // translucent surfaces of the size of the meshes, which did not show.
        {
            s.resetSimulation();
            s.advanceFixed(0.5);
            const boundsOf = function (position, rotation, half) {
                const matrix = new pc.Mat4().setTRS(pc.Vec3.ZERO, rotation, pc.Vec3.ONE).data;
                const reach = [0, 1, 2].map(function (row) {
                    return Math.abs(matrix[row]) * half[0] + Math.abs(matrix[4 + row]) * half[1] +
                        Math.abs(matrix[8 + row]) * half[2];
                });
                return [position.x - reach[0], position.y - reach[1], position.z - reach[2],
                    position.x + reach[0], position.y + reach[1], position.z + reach[2]];
            };
            const shapes = [];
            for (const collision of s.app.root.findComponents('collision')) {
                if (!collision.enabled || !collision.entity.enabled || collision.type === 'compound') {
                    continue;
                }
                const half = collision.type === 'box'
                    ? [collision.halfExtents.x, collision.halfExtents.y, collision.halfExtents.z]
                    : [collision.radius, collision.radius, collision.radius];
                if (collision.type !== 'box' && collision.type !== 'sphere') {
                    half[collision.axis] = collision.height / 2;
                }
                // A part that is switched off keeps a shape of 1 mm.
                if (Math.max.apply(null, half) < 0.002) {
                    continue;
                }
                shapes.push({
                    name: collision.entity.name,
                    bounds: boundsOf(collision.entity.getPosition(), collision.entity.getRotation(), half)
                });
            }
            const wireframes = function () {
                const list = [];
                for (const render of s.app.root.findComponents('render')) {
                    if (render.renderStyle !== pc.RENDERSTYLE_WIREFRAME || !render.enabled ||
                        !render.entity.enabled) {
                        continue;
                    }
                    for (const instance of render.meshInstances) {
                        const center = instance.aabb.center;
                        const reach = instance.aabb.halfExtents;
                        list.push([center.x - reach.x, center.y - reach.y, center.z - reach.z,
                            center.x + reach.x, center.y + reach.y, center.z + reach.z]);
                    }
                }
                return list;
            };
            const drawn = wireframes();
            let largest = 0;
            let worst = '';
            for (const shape of shapes) {
                let nearest = Infinity;
                for (const bounds of drawn) {
                    nearest = Math.min(nearest, Math.max.apply(null, bounds.map(function (value, index) {
                        return Math.abs(value - shape.bounds[index]);
                    })));
                }
                if (nearest > largest) {
                    largest = nearest;
                    worst = shape.name;
                }
            }
            const toggle = document.getElementById('shapes');
            toggle.checked = false;
            toggle.dispatchEvent(new Event('change', { bubbles: true }));
            const hidden = wireframes().length;
            toggle.checked = true;
            toggle.dispatchEvent(new Event('change', { bubbles: true }));
            check(shapes.length > 0 && largest < 0.001 && hidden === 0 &&
                wireframes().length === drawn.length,
            'Show Physics Shapes does not draw the collision shapes.',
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
