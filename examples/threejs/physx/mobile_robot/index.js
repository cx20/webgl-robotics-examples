import { THREE, DEG, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage, ShapeViewer,
    material, syncObject, disposeObject, objectCount, leftHandedView, setBodyMass, setFriction, bodyVelocity,
    pointFromLeftHanded, pointToLeftHanded, rotationFromLeftHanded, Trail } from '../physx-common.js';

const TIME_STEP = 1 / 120;
const WHEEL_TORQUE_DEFAULT = 30;
const CHASSIS_MASS = 3;
const PAYLOAD_MASS = 4;
const SENSOR_LENGTH = 3;
// Distance at which the robot turns toward the next waypoint, and at which
// the final goal counts as reached.
const GOAL_TOLERANCE = 0.22;
const FINAL_TOLERANCE = 0.04;
// A trail gets a new point when its marker has moved this far, not on every
// frame: a robot that stands still does not push the course out of its trail.
// The longest course is about 10 m.
const TRAIL_STEP = 0.02;
const TRAIL_POINTS = 600;
// A robot that has stopped farther than this from the final goal, or turned
// this far from the wanted heading, has missed it, whatever its controller
// believes. Half a metre is about half the track: the goal is no longer under
// the robot.
const MISS_DISTANCE = 0.5;
const MISS_ANGLE = 5 * DEG;
// The drive axle sits this far behind the chassis centre. Its midpoint is the
// point that differential-drive kinematics describes, so it is the origin of
// the robot pose.
const AXLE_OFFSET = 0.28;
// Speed and acceleration limits of the commanded motion (m/s, rad/s and per
// second). Commands are slewed, so the wheels never get a step in speed.
const MAX_LINEAR_SPEED = 0.55;
const MAX_ANGULAR_SPEED = 1.0;
const LINEAR_ACCELERATION = 0.6;
const ANGULAR_ACCELERATION = 2.5;
// Planned stops use this share of the acceleration limits.
const BRAKING_SHARE = 0.7;
const OBSTACLE_STOP_DISTANCE = 0.55;
const SPIN_TARGET_YAW = 1.35;
// Solver iterations (position, velocity) of the robot.
const SOLVER_ITERATIONS = [16, 4];
// A PhysX cylinder is a convex hull; with this many sides the wheel rolls
// without a noticeable bump.
const WHEEL_SEGMENTS = 64;
const GRAVITY = -9.81;

const canvas = document.getElementById('c');
let stage;
let world;
let group;
let robot;
let viewer;
let task;
let autoDemo = true;
let scenario = 'normal';
// The pose that the waypoint controller steers by: 'physical' is the true pose
// of the simulator, 'odometry' is what the wheel encoders add up to.
let poseSource = 'physical';
let targetLinearSpeed = 0;
let targetAngularSpeed = 0;
let commandLinear = 0;
let commandAngular = 0;
let actualWheelSpeedLeft = 0;
let actualWheelSpeedRight = 0;
let wheelFriction = 0.95;
let payloadMass = 0;
let goals = [];
let goalIndex = 0;
let obstacleStopped = false;
let allGoalsReached = false;
let physicalYaw = 0;
let odometry = { x: 0, z: 0, yaw: 0, distance: 0 };
let sensorDistances = [SENSOR_LENGTH, SENSOR_LENGTH, SENSOR_LENGTH];
let physicsTicks = 0;
let running = false;
let lastFrame = null;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    running = false;
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

function rotate(vector, quaternion) {
    const result = new LeftHanded.Vector3();
    vector.rotateByQuaternionToRef(quaternion, result);
    return result;
}

// Angular velocity of a body in the left-handed frame: a mirrored axial
// vector, so X and Y change sign.
function angularVelocity(body) {
    const w = body.actor.getAngularVelocity();
    return new LeftHanded.Vector3(-w.x, -w.y, w.z);
}

function addMesh(body, geometry, color) {
    const mesh = new THREE.Mesh(geometry, material(color));
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    group.add(mesh);
    robot.meshes.push({ body: body, mesh: mesh });
    return mesh;
}

// The chassis is the root of a floating articulation. Each drive wheel turns
// on a revolute joint without limits whose velocity drive is torque limited,
// and the caster ball hangs on a ball joint. The wheels and the caster touch
// only the ground and the obstacle (collision groups as in the Babylon.js
// sample: 1 chassis, 2 ground, 4 obstacle, 8 wheels).
function createRobot() {
    robot = { meshes: [], wheels: [] };
    const articulation = new Articulation(world, SOLVER_ITERATIONS, true);
    const chassis = articulation.addLink('robot-chassis', null,
        pointFromLeftHanded(new LeftHanded.Vector3(0, 0.42, -AXLE_OFFSET)), new THREE.Quaternion(), CHASSIS_MASS + payloadMass,
        [{ type: 'box', size: [0.82, 0.30, 1.12], friction: 0.75, group: 1, mask: 2 | 4 }], [0.08, 0.3]);
    addMesh(chassis, new THREE.BoxGeometry(0.82, 0.30, 1.12), '#387ace');
    const wheelMaterial = world.ownMaterial(wheelFriction);
    const wheelTurn = rotationFromLeftHanded(LeftHanded.Quaternion.RotationAxis(LeftHanded.Axis.Z, -Math.PI / 2));
    const radius = DifferentialDrive.constants.wheelRadius;
    for (const entry of [{ name: 'left-wheel', side: -1, color: '#f2c94c' }, { name: 'right-wheel', side: 1, color: '#41b6c4' }]) {
        const center = pointFromLeftHanded(new LeftHanded.Vector3(entry.side * DifferentialDrive.constants.wheelSeparation / 2, radius, 0));
        const body = articulation.addLink(entry.name, chassis, center, wheelTurn, 0.45,
            [{ type: 'cylinder', radius: radius, height: 0.12, segments: WHEEL_SEGMENTS, material: wheelMaterial, group: 8, mask: 2 | 4 }],
            [0.02, 0.08]);
        // A positive turn about +X rolls the wheel toward +Z of the scene,
        // which is forward (-Z) in the left-handed frame.
        const record = articulation.revoluteFromBuild(body, center, new THREE.Vector3(1, 0, 0),
            { min: null, max: null, torque: WHEEL_TORQUE_DEFAULT });
        const mesh = addMesh(body, new THREE.CylinderGeometry(radius, radius, 0.12, 40), entry.color);
        const axis = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(0, -0.24, 0), new THREE.Vector3(0, 0.24, 0)]),
            new THREE.LineBasicMaterial({ color: new THREE.Color(entry.color) }));
        mesh.add(axis);
        robot.wheels.push({ name: entry.name, side: entry.side, body: body, mesh: leftHandedView(body), record: record,
            targetSpeed: 0, torque: WHEEL_TORQUE_DEFAULT, axis: axis });
    }
    const casterCenter = pointFromLeftHanded(new LeftHanded.Vector3(0, 0.12, -0.46 - AXLE_OFFSET));
    const caster = articulation.addLink('caster-wheel', chassis, casterCenter, new THREE.Quaternion(), 0.25,
        [{ type: 'sphere', radius: 0.12, friction: 0.3, group: 8, mask: 2 | 4 }]);
    articulation.spherical(caster, casterCenter);
    addMesh(caster, new THREE.SphereGeometry(0.12, 24, 16), '#64748b');
    articulation.finish();
    robot.articulation = articulation;
    robot.chassisBody = chassis;
    robot.chassis = leftHandedView(chassis);
    robot.wheelMaterial = wheelMaterial;
    robot.bodies = articulation.links.slice();
}

function createWorld() {
    world = new PhysicsWorld(GRAVITY, TIME_STEP);
    group = new THREE.Group();
    stage.scene.add(group);
    createRobot();
    robot.bodies.push(world.addStatic('ground', new THREE.Vector3(0, -0.05, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [18, 0.10, 18], friction: wheelFriction, group: 2, mask: 1 | 8 }]));
    robot.obstacles = [];
    if (scenario === 'obstacle') {
        const obstacle = world.addStatic('obstacle', pointFromLeftHanded(new LeftHanded.Vector3(0, 0.375, -2.6)), new THREE.Quaternion(),
            [{ type: 'box', size: [1.10, 0.75, 0.45], friction: 0.8, group: 4, mask: 1 | 8 }]);
        robot.obstacles.push(obstacle);
        robot.bodies.push(obstacle);
        addMesh(obstacle, new THREE.BoxGeometry(1.10, 0.75, 0.45), '#ef6b4a');
    }
    const goalMarker = new THREE.Mesh(new THREE.TorusGeometry(0.22, 0.0125, 12, 40), material('#8b5cf6'));
    goalMarker.rotation.x = Math.PI / 2;
    goalMarker.position.y = 0.04;
    const odometryMarker = new THREE.Mesh(new THREE.CircleGeometry(0.16, 32), material('#10b981'));
    odometryMarker.rotation.x = -Math.PI / 2;
    odometryMarker.position.y = 0.008;
    const physicalMarker = new THREE.Mesh(new THREE.CircleGeometry(0.12, 32), material('#ef4444'));
    physicalMarker.rotation.x = -Math.PI / 2;
    physicalMarker.position.y = 0.012;
    group.add(goalMarker, odometryMarker, physicalMarker);
    const sensorRays = [0, 1, 2].map(function () {
        const ray = new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.004, 1, 8),
            new THREE.MeshBasicMaterial({ color: new THREE.Color('#22c55e') }));
        group.add(ray);
        return ray;
    });
    robot.view = { goalMarker: goalMarker, odometryMarker: odometryMarker, physicalMarker: physicalMarker, sensorRays: sensorRays,
        chassisTrail: new Trail(group, '#2563eb', TRAIL_POINTS), odometryTrail: new Trail(group, '#10b981', TRAIL_POINTS) };
    initializeGoals();
    task = new MobileTask({ enter: enterTaskState });
    task.reset(scenario);
    viewer = new ShapeViewer(stage.scene);
    world.before.push(updatePhysics);
}

function initializeGoals() {
    goalIndex = 0;
    allGoalsReached = false;
    obstacleStopped = false;
    if (scenario === 'obstacle') {
        goals = [new LeftHanded.Vector3(0, 0, -4)];
    } else if (scenario === 'spin') {
        goals = [new LeftHanded.Vector3(0, 0, 0)];
    } else {
        goals = [
            new LeftHanded.Vector3(0, 0, -2.2),
            new LeftHanded.Vector3(1.8, 0, -3.0),
            new LeftHanded.Vector3(1.8, 0, -0.9),
            new LeftHanded.Vector3(0, 0, 0)
        ];
    }
}

function getPhysicalYaw() {
    return DifferentialDrive.wrapAngle(robot.chassis.rotationQuaternion.toEulerAngles().y);
}

function forwardDirection() {
    return rotate(new LeftHanded.Vector3(0, 0, -1), robot.chassis.rotationQuaternion).normalize();
}

// Three range sensors on the front of the chassis; they see only obstacles.
function updateSensors() {
    const forward = forwardDirection();
    const origin = robot.chassis.position.add(forward.scale(0.62));
    origin.y = 0.32;
    const angles = [-25 * DEG, 0, 25 * DEG];
    sensorDistances = angles.map(function (angle, index) {
        const direction = rotate(forward, LeftHanded.Quaternion.RotationAxis(LeftHanded.Axis.Y, angle)).normalize();
        const hit = world.raycast(pointFromLeftHanded(origin), pointFromLeftHanded(origin.add(direction.scale(SENSOR_LENGTH))),
            function (body) { return robot.obstacles.includes(body); });
        const distance = hit ? hit.distance : SENSOR_LENGTH;
        const start = pointFromLeftHanded(origin);
        const aim = pointFromLeftHanded(direction);
        const segment = robot.view.sensorRays[index];
        segment.position.copy(start).addScaledVector(aim, distance / 2);
        segment.scale.y = distance;
        segment.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), aim);
        segment.material.color.set(distance < 0.65 ? '#ef4444' : distance < 1.4 ? '#f59e0b' : '#22c55e');
        return distance;
    });
}

// Wheel encoders: the spin of each wheel relative to the chassis, about the
// axle. Positive speed drives the robot forward.
function updateOdometry(dt) {
    const axle = rotate(LeftHanded.Axis.X, robot.chassis.rotationQuaternion);
    const chassisRate = angularVelocity(robot.chassisBody).dot(axle);
    actualWheelSpeedLeft = chassisRate - angularVelocity(robot.wheels[0].body).dot(axle);
    actualWheelSpeedRight = chassisRate - angularVelocity(robot.wheels[1].body).dot(axle);
    const twist = DifferentialDrive.twist(actualWheelSpeedLeft, actualWheelSpeedRight);
    // Integrate along the heading at the middle of the step.
    const heading = odometry.yaw + twist.angular * dt / 2;
    odometry.x += -Math.sin(heading) * twist.linear * dt;
    odometry.z += -Math.cos(heading) * twist.linear * dt;
    odometry.yaw = DifferentialDrive.wrapAngle(odometry.yaw + twist.angular * dt);
    odometry.distance += Math.abs(twist.linear * dt);
}

// Highest speed from which a stop within `distance` is still possible.
function brakingSpeed(distance, acceleration) {
    return Math.sqrt(2 * BRAKING_SHARE * acceleration * Math.max(0, distance));
}

// Desired forward and turning speed of the waypoint controller.
function controllerCommand() {
    if (!task || task.state !== 'DRIVE') {
        return { linear: 0, angular: 0 };
    }
    const pose = getControlPose();
    if (scenario === 'spin') {
        const error = DifferentialDrive.wrapAngle(SPIN_TARGET_YAW - pose.yaw);
        if (Math.abs(error) < 0.01 && Math.abs(commandAngular) < 0.03) {
            allGoalsReached = true;
        }
        return {
            linear: 0,
            angular: allGoalsReached ? 0 : Math.sign(error) * Math.min(0.55, brakingSpeed(Math.abs(error), ANGULAR_ACCELERATION))
        };
    }
    if (goalIndex >= goals.length) {
        allGoalsReached = true;
        return { linear: 0, angular: 0 };
    }
    const goal = goals[goalIndex];
    const dx = goal.x - pose.x;
    const dz = goal.z - pose.z;
    const distance = Math.hypot(dx, dz);
    const last = goalIndex === goals.length - 1;
    if (distance < (last ? FINAL_TOLERANCE : GOAL_TOLERANCE)) {
        goalIndex++;
        return controllerCommand();
    }
    // Keep the speed through the waypoints and brake only for the final goal.
    let remaining = distance;
    for (let index = goalIndex; index < goals.length - 1; index++) {
        remaining += LeftHanded.Vector3.Distance(goals[index], goals[index + 1]);
    }
    const headingError = DifferentialDrive.wrapAngle(Math.atan2(-dx, -dz) - pose.yaw);
    let linear = Math.min(MAX_LINEAR_SPEED, brakingSpeed(remaining, LINEAR_ACCELERATION)) * Math.max(0.1, Math.cos(headingError));
    if (scenario === 'obstacle') {
        // Brake so that the robot comes to rest at the stop distance.
        const clearance = sensorDistances[1] - OBSTACLE_STOP_DISTANCE;
        linear = Math.min(linear, brakingSpeed(clearance, LINEAR_ACCELERATION));
        if (clearance < 0.03 && commandLinear < 0.03) {
            obstacleStopped = true;
        }
    }
    // Close to the goal the bearing is ill-defined, so the turn is faded out.
    const angular = clamp(headingError * 1.8, -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED) * Math.min(1, distance / 0.15);
    return { linear: obstacleStopped ? 0 : linear, angular: obstacleStopped ? 0 : angular };
}

function updateWheelMotors(dt) {
    const desired = autoDemo ? controllerCommand() : { linear: targetLinearSpeed, angular: targetAngularSpeed };
    commandLinear += clamp(desired.linear - commandLinear, -LINEAR_ACCELERATION * dt, LINEAR_ACCELERATION * dt);
    commandAngular += clamp(desired.angular - commandAngular, -ANGULAR_ACCELERATION * dt, ANGULAR_ACCELERATION * dt);
    const speeds = DifferentialDrive.wheelSpeeds(commandLinear, commandAngular);
    robot.wheels[0].targetSpeed = clamp(speeds.left, -8, 8);
    robot.wheels[1].targetSpeed = clamp(speeds.right, -8, 8);
    robot.wheels.forEach(function (wheel) {
        Articulation.setTorque(wheel.record, wheel.torque);
        Articulation.setVelocity(wheel.record, wheel.targetSpeed);
    });
}

function updatePhysics(dt) {
    physicalYaw = getPhysicalYaw();
    updateSensors();
    updateOdometry(dt);
    updateWheelMotors(dt);
    if (task && (autoDemo || !task.paused)) {
        task.update(dt, {
            speed: bodyVelocity(robot.chassisBody).length(),
            obstacleStopped: obstacleStopped,
            allGoalsReached: allGoalsReached,
            missedGoal: missedGoal()
        });
    }
    physicsTicks++;
}

function enterTaskState(state) {
    if (state === 'HOME' || state === 'STOP') {
        // The slewed command brings the wheels to rest.
        targetLinearSpeed = 0;
        targetAngularSpeed = 0;
    }
    document.getElementById('task-state').textContent = state;
}

// Slip ratio: how much the speed of the wheel surface differs from the speed
// of the wheel centre over the ground.
function wheelSlip(wheel) {
    const speed = wheel.side < 0 ? actualWheelSpeedLeft : actualWheelSpeedRight;
    const rolling = speed * DifferentialDrive.constants.rollingRadius;
    const ground = pointToLeftHanded(bodyVelocity(wheel.body)).dot(forwardDirection());
    return clamp(Math.abs(rolling - ground) / Math.max(0.15, Math.abs(rolling), Math.abs(ground)), 0, 1);
}

// The robot pose is the midpoint of the drive axle and the chassis heading.
function getPhysicalPose() {
    const left = robot.wheels[0].mesh.position;
    const right = robot.wheels[1].mesh.position;
    return { x: (left.x + right.x) / 2, z: (left.z + right.z) / 2, yaw: physicalYaw };
}

// The pose that the waypoint controller works with.
function getControlPose() {
    return poseSource === 'odometry' ? odometry : getPhysicalPose();
}

// How far a pose is from the end of the course: metres to the last waypoint,
// or the angle to the wanted heading of the spin.
function finalGoalError(pose) {
    if (scenario === 'spin') {
        const angle = Math.abs(DifferentialDrive.wrapAngle(SPIN_TARGET_YAW - pose.yaw));
        return { missed: angle > MISS_ANGLE, text: (angle / DEG).toFixed(1) + ' deg' };
    }
    const goal = goals[goals.length - 1];
    const distance = Math.hypot(goal.x - pose.x, goal.z - pose.z);
    return { missed: distance > MISS_DISTANCE, text: distance.toFixed(2) + ' m' };
}

// The controller cannot see that it stopped in the wrong place; the simulator
// can. A stop in front of the obstacle is meant to be short of the goal.
function missedGoal() {
    if (obstacleStopped) {
        return '';
    }
    const error = finalGoalError(getPhysicalPose());
    return error.missed ? 'Stopped ' + error.text + ' from the goal' : '';
}

function updateReadouts() {
    const physical = getPhysicalPose();
    const target = goalIndex < goals.length ? goals[goalIndex] : goals[goals.length - 1];
    const view = robot.view;
    view.goalMarker.position.set(target.x, 0.04, -target.z);
    view.odometryMarker.position.set(odometry.x, 0.008, -odometry.z);
    view.physicalMarker.position.set(physical.x, 0.012, -physical.z);
    document.getElementById('physical-pose').textContent =
        physical.x.toFixed(2) + ' / ' + physical.z.toFixed(2) + ' m, ' + (physical.yaw / DEG).toFixed(1) + ' deg';
    document.getElementById('odometry-pose').textContent =
        odometry.x.toFixed(2) + ' / ' + odometry.z.toFixed(2) + ' m, ' + (odometry.yaw / DEG).toFixed(1) + ' deg';
    document.getElementById('pose-error').textContent =
        (Math.hypot(physical.x - odometry.x, physical.z - odometry.z) * 1000).toFixed(1) + ' mm / ' +
        (DifferentialDrive.wrapAngle(physical.yaw - odometry.yaw) / DEG).toFixed(1) + ' deg';
    document.getElementById('goal-error').textContent =
        finalGoalError(getControlPose()).text + ' / ' + finalGoalError(physical).text;
    document.getElementById('left-wheel-speed').textContent =
        actualWheelSpeedLeft.toFixed(2) + ' / ' + robot.wheels[0].targetSpeed.toFixed(2) + ' rad/s';
    document.getElementById('right-wheel-speed').textContent =
        actualWheelSpeedRight.toFixed(2) + ' / ' + robot.wheels[1].targetSpeed.toFixed(2) + ' rad/s';
    document.getElementById('wheel-slip').textContent =
        (wheelSlip(robot.wheels[0]) * 100).toFixed(0) + ' / ' + (wheelSlip(robot.wheels[1]) * 100).toFixed(0) + ' %';
    document.getElementById('chassis-speed').textContent =
        bodyVelocity(robot.chassisBody).length().toFixed(2) + ' m/s / ' + angularVelocity(robot.chassisBody).y.toFixed(2) + ' rad/s';
    document.getElementById('sensor-distance').textContent =
        sensorDistances.map(function (distance) { return distance.toFixed(2); }).join(' / ') + ' m';
    document.getElementById('goal-progress').textContent = Math.min(goalIndex, goals.length) + ' / ' + goals.length;
    document.getElementById('collision-state').textContent = obstacleStopped ? 'STOPPED / obstacle' : 'clear';
    if (task) {
        document.getElementById('task-state').textContent = task.state;
        document.getElementById('cycle-time').textContent = task.elapsed.toFixed(1) + ' s';
        document.getElementById('task-counts').textContent = task.successes + ' / ' + task.failures;
        document.getElementById('task-failure').textContent = task.lastFailure || '--';
    }
}

function setDemo(enabled) {
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    for (const id of ['linear-speed', 'angular-speed']) {
        document.getElementById(id).disabled = enabled;
    }
    if (task) {
        if (enabled) {
            task.start();
        } else {
            task.pause();
        }
    }
}

function setPhysicsShapes(visible) {
    for (const body of robot.bodies) {
        if (visible) {
            viewer.show(body);
        } else {
            viewer.hide(body);
        }
    }
}

// Adds the position of a marker to its trail when it has moved far enough.
function extendTrail(trail, point) {
    const last = (trail.size - 1) * 3;
    if (trail.size > 0 && Math.hypot(point.x - trail.positions[last],
        point.z - trail.positions[last + 2]) < TRAIL_STEP) {
        return;
    }
    trail.add(point);
}

function draw() {
    for (const entry of robot.meshes) {
        syncObject(entry.body.actor, entry.mesh);
    }
    viewer.update();
    updateReadouts();
    extendTrail(robot.view.chassisTrail, robot.view.physicalMarker.position);
    extendTrail(robot.view.odometryTrail, robot.view.odometryMarker.position);
    stage.render();
}

function frame(time) {
    if (!running) {
        return;
    }
    try {
        world.advance(lastFrame === null ? 0 : time - lastFrame);
        lastFrame = time;
        draw();
        requestAnimationFrame(frame);
    } catch (error) {
        reportError(error);
    }
}

function startLoop() {
    if (!running) {
        running = true;
        lastFrame = null;
        requestAnimationFrame(frame);
    }
}

function stopLoop() {
    running = false;
}

function resetSimulation() {
    viewer.dispose();
    robot.view.chassisTrail.dispose();
    robot.view.odometryTrail.dispose();
    stage.scene.remove(group);
    disposeObject(group);
    world.release();
    odometry = { x: 0, z: 0, yaw: 0, distance: 0 };
    actualWheelSpeedLeft = 0;
    actualWheelSpeedRight = 0;
    physicalYaw = 0;
    physicsTicks = 0;
    targetLinearSpeed = 0;
    targetAngularSpeed = 0;
    commandLinear = 0;
    commandAngular = 0;
    wheelFriction = scenario === 'low-friction' ? 0.12 : 0.95;
    payloadMass = scenario === 'payload' ? PAYLOAD_MASS : 0;
    createWorld();
    syncControls();
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('pose-source').value = poseSource;
    document.getElementById('gravity').checked = true;
    document.getElementById('axes').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('odometry-display').checked = true;
    document.getElementById('sensor-display').checked = true;
    document.getElementById('trail').checked = true;
    document.getElementById('linear-speed').value = targetLinearSpeed;
    document.getElementById('linear-speed-value').textContent = targetLinearSpeed.toFixed(2) + ' m/s';
    document.getElementById('angular-speed').value = targetAngularSpeed;
    document.getElementById('angular-speed-value').textContent = targetAngularSpeed.toFixed(2) + ' rad/s';
    document.getElementById('friction').value = wheelFriction;
    document.getElementById('friction-value').textContent = wheelFriction.toFixed(2);
    document.getElementById('payload').value = payloadMass;
    document.getElementById('payload-value').textContent = payloadMass.toFixed(1) + ' kg';
    for (const wheel of robot.wheels) {
        document.getElementById(wheel.name + '-torque').value = wheel.torque;
        document.getElementById(wheel.name + '-torque-value').textContent = wheel.torque.toFixed(0) + ' N m';
    }
    setDemo(true);
    setPhysicsShapes(true);
    draw();
}

function setupControls() {
    document.getElementById('demo').addEventListener('change', function (event) { setDemo(event.target.checked); });
    document.getElementById('gravity').addEventListener('change', function (event) {
        world.setGravity(event.target.checked ? GRAVITY : 0);
    });
    document.getElementById('axes').addEventListener('change', function (event) {
        robot.wheels.forEach(function (wheel) { wheel.axis.visible = event.target.checked; });
    });
    document.getElementById('shapes').addEventListener('change', function (event) { setPhysicsShapes(event.target.checked); });
    document.getElementById('odometry-display').addEventListener('change', function (event) {
        robot.view.odometryMarker.visible = event.target.checked;
        robot.view.physicalMarker.visible = event.target.checked;
        robot.view.odometryTrail.line.visible = event.target.checked;
    });
    document.getElementById('sensor-display').addEventListener('change', function (event) {
        robot.view.sensorRays.forEach(function (ray) { ray.visible = event.target.checked; });
    });
    document.getElementById('trail').addEventListener('change', function (event) {
        robot.view.chassisTrail.line.visible = event.target.checked;
    });
    document.getElementById('reset').addEventListener('click', resetSimulation);
    document.getElementById('linear-speed').addEventListener('input', function (event) {
        targetLinearSpeed = Number(event.target.value);
        document.getElementById('linear-speed-value').textContent = targetLinearSpeed.toFixed(2) + ' m/s';
    });
    document.getElementById('angular-speed').addEventListener('input', function (event) {
        targetAngularSpeed = Number(event.target.value);
        document.getElementById('angular-speed-value').textContent = targetAngularSpeed.toFixed(2) + ' rad/s';
    });
    document.getElementById('friction').addEventListener('input', function (event) {
        wheelFriction = Number(event.target.value);
        document.getElementById('friction-value').textContent = wheelFriction.toFixed(2);
        setFriction(robot.wheelMaterial, wheelFriction);
    });
    document.getElementById('payload').addEventListener('input', function (event) {
        payloadMass = Number(event.target.value);
        setBodyMass(robot.chassisBody, CHASSIS_MASS + payloadMass);
        document.getElementById('payload-value').textContent = payloadMass.toFixed(1) + ' kg';
    });
    ['left-wheel', 'right-wheel'].forEach(function (name, index) {
        document.getElementById(name + '-torque').addEventListener('input', function (event) {
            const wheel = robot.wheels[index];
            wheel.torque = Number(event.target.value);
            Articulation.setTorque(wheel.record, wheel.torque);
            document.getElementById(name + '-torque-value').textContent = wheel.torque.toFixed(0) + ' N m';
        });
    });
    document.getElementById('scenario').addEventListener('change', function (event) {
        scenario = event.target.value;
        resetSimulation();
    });
    document.getElementById('pose-source').addEventListener('change', function (event) {
        poseSource = event.target.value;
        resetSimulation();
    });
    document.getElementById('start-task').addEventListener('click', function () {
        setDemo(true);
        task.start();
    });
    document.getElementById('pause-task').addEventListener('click', function () {
        setDemo(false);
        task.pause();
    });
    document.getElementById('step-task').addEventListener('click', function () { task.step(); });
    syncControls();
}

// The state and functions that tests/threejs-physx/mobile_robot.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    GRAVITY: GRAVITY,
    CHASSIS_MASS: CHASSIS_MASS,
    PAYLOAD_MASS: PAYLOAD_MASS,
    OBSTACLE_STOP_DISTANCE: OBSTACLE_STOP_DISTANCE,
    SPIN_TARGET_YAW: SPIN_TARGET_YAW,
    get robot() { return robot; },
    get world() { return world; },
    get task() { return task; },
    get odometry() { return odometry; },
    get physicalYaw() { return physicalYaw; },
    get goalIndex() { return goalIndex; },
    get obstacleStopped() { return obstacleStopped; },
    get sensorDistances() { return sensorDistances; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get poseSource() { return poseSource; },
    set poseSource(value) { poseSource = value; },
    getControlPose: getControlPose,
    finalGoalError: finalGoalError,
    get targetLinearSpeed() { return targetLinearSpeed; },
    set targetLinearSpeed(value) { targetLinearSpeed = value; },
    get targetAngularSpeed() { return targetAngularSpeed; },
    set targetAngularSpeed(value) { targetAngularSpeed = value; },
    bodyVelocity: bodyVelocity,
    getPhysicalPose: getPhysicalPose,
    wheelSlip: wheelSlip,
    setDemo: setDemo,
    setPhysicsShapes: setPhysicsShapes,
    resetSimulation: resetSimulation,
    updateReadouts: updateReadouts,
    startLoop: startLoop,
    stopLoop: stopLoop,
    advanceFrame: function (milliseconds) { world.advance(milliseconds); },
    draw: draw,
    get stage() { return stage; },
    counts: function () {
        return { shapes: shapeCount(), bodies: robot.bodies.length, objects: objectCount(stage.scene),
            wireframes: viewer.entries.size };
    }
};

async function init() {
    stage = createStage(canvas, { alpha: -Math.PI / 2.3, beta: Math.PI / 3, radius: 7.5, minDistance: 3, maxDistance: 15,
        target: pointFromLeftHanded(new LeftHanded.Vector3(0, 0.5, -1.2)) });
    await loadPhysX();
    const gl = stage.renderer.getContext();
    document.getElementById('status').textContent = (gl instanceof WebGL2RenderingContext ? 'WebGL 2' : 'WebGL 1') +
        ' | PhysX ' + physxVersion() + ' | Physics: 120 Hz';
    createWorld();
    setupControls();
    document.getElementById('controls').disabled = false;
    startLoop();
}

init().catch(reportError);
