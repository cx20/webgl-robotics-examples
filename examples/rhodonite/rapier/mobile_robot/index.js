import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    DEG, GRAVITY, RHODONITE_VERSION, RAPIER_VERSION, RAPIER_URL,
    FixedStepLoop, createApp, createMaterial, createMesh,
    createRigidBody, createStage, disposeEntities, loadRapier, localAxis,
    localPoint, mirrorPoint, quaternionFromAxis, refreshEntities, render, rotateVector,
    setEntityPose
} from '../rhodonite-rapier-common.js?v=20261211a';
import * as DifferentialDrive from './differential_drive.js?v=20261201a';
import { MobileTask } from './task_state_machine.js?v=20261222a';

const TIME_STEP = 1 / 120;
const WHEEL_TORQUE_DEFAULT = 30;
const CHASSIS_MASS = 3;
const PAYLOAD_MASS = 4;
const SENSOR_LENGTH = 3;
const GOAL_TOLERANCE = 0.22;
const FINAL_TOLERANCE = 0.04;
// A trail gets a new point when its marker has moved this far, not on every
// frame: a robot that stands still does not push the course out of its trail.
// The longest course is about 10 m.
const TRAIL_STEP = 0.08;
const TRAIL_POINTS = 130;
// A robot that has stopped farther than this from the final goal, or turned
// this far from the wanted heading, has missed it, whatever its controller
// believes. Half a metre is about half the track: the goal is no longer under
// the robot.
const MISS_DISTANCE = 0.5;
const MISS_ANGLE = 5 * DEG;
const AXLE_OFFSET = 0.28;
const MAX_LINEAR_SPEED = 0.55;
const MAX_ANGULAR_SPEED = 1.0;
const LINEAR_ACCELERATION = 0.6;
const ANGULAR_ACCELERATION = 2.5;
const BRAKING_SHARE = 0.7;
const OBSTACLE_STOP_DISTANCE = 0.55;
const SPIN_TARGET_YAW = 1.35;
const GROUP_CHASSIS = 1;
const GROUP_GROUND = 2;
const GROUP_OBSTACLE = 4;
const GROUP_WHEEL = 8;
const IDENTITY = { x: 0, y: 0, z: 0, w: 1 };
const canvas = document.getElementById('c');

let app;
let stage;
let materials;
let world;
let robot;
let task;
let loop;
let manualMode = false;
let lastFrameTime = 0;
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
let wheelFriction = 1.5;
let payloadMass = 0;
let goals = [];
let goalIndex = 0;
let obstacleStopped = false;
let allGoalsReached = false;
let physicalYaw = 0;
let odometry = { x: 0, z: 0, yaw: 0, distance: 0 };
let sensorDistances = [SENSOR_LENGTH, SENSOR_LENGTH, SENSOR_LENGTH];
let physicsTicks = 0;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent =
        'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    loop?.stop();
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

function point(x, y, z) { return { x, y, z }; }

function vectorLength(value) {
    return Math.hypot(value.x, value.y, value.z);
}

function distance(a, b) {
    return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

function midpoint(a, b) {
    return point((a.x + b.x) * 0.5, (a.y + b.y) * 0.5,
        (a.z + b.z) * 0.5);
}

function alignFromY(direction) {
    const normalizedLength = vectorLength(direction);
    const normalized = {
        x: direction.x / normalizedLength,
        y: direction.y / normalizedLength,
        z: direction.z / normalizedLength
    };
    const axis = { x: normalized.z, y: 0, z: -normalized.x };
    const length = vectorLength(axis);
    if (length < 1e-6) {
        return quaternionFromAxis(point(1, 0, 0),
            normalized.y < 0 ? 180 : 0);
    }
    return quaternionFromAxis(point(
        axis.x / length, axis.y / length, axis.z / length),
    Math.acos(clamp(normalized.y, -1, 1)) / DEG);
}

function createMaterials() {
    materials = {
        ground: createMaterial(app.engine, '#e2e8f0', { shadow: true }),
        chassis: createMaterial(app.engine, '#387ace'),
        left: createMaterial(app.engine, '#f2c94c'),
        right: createMaterial(app.engine, '#41b6c4'),
        caster: createMaterial(app.engine, '#64748b'),
        obstacle: createMaterial(app.engine, '#ef6b4a'),
        goal: createMaterial(app.engine, '#8b5cf6'),
        odometry: createMaterial(app.engine, '#10b981'),
        physical: createMaterial(app.engine, '#ef4444'),
        sensor: createMaterial(app.engine, '#22c55e'),
        warning: createMaterial(app.engine, '#f59e0b'),
        danger: createMaterial(app.engine, '#ef4444'),
        shape: createMaterial(app.engine, '#ff2bd6', { wireframe: true }),
        grid: createMaterial(app.engine, '#bdc9d8', { lighting: false })
    };
}

function makeBody(options) {
    const physical = createRigidBody(world, options);
    const mesh = createMesh(app.engine, {
        type: options.type,
        size: options.size,
        radius: options.radius,
        height: options.height,
        position: options.position,
        rotation: options.rotation,
        material: options.material
    });
    setEntityPose(mesh, physical.body);
    const record = {
        ...physical,
        mesh,
        options,
        name: options.name,
        getPosition() { return this.body.translation(); },
        getRotation() { return this.body.rotation(); }
    };
    const adapter = {};
    Object.defineProperties(adapter, {
        mass: {
            get() { return record.mass; },
            set(value) {
                record.mass = Number(value);
                record.collider.setMass(record.mass);
            }
        },
        linearVelocity: { get() { return record.body.linvel(); } },
        angularVelocity: { get() { return record.body.angvel(); } }
    });
    record.rigidbody = adapter;
    return record;
}

function box(name, size, position, mass, material, extra = {}) {
    return makeBody({
        name, type: 'box', size, position,
        rotation: extra.rotation || IDENTITY,
        mass, material, friction: extra.friction ?? 0.5,
        linearDamping: extra.linearDamping,
        angularDamping: extra.angularDamping,
        group: extra.group, mask: extra.mask
    });
}

function cylinder(name, radius, height, position, rotation, mass,
    material, extra = {}) {
    return makeBody({
        name, type: 'cylinder', radius, height, position,
        rotation, mass, material, friction: extra.friction ?? 0.5,
        linearDamping: extra.linearDamping,
        angularDamping: extra.angularDamping,
        group: extra.group, mask: extra.mask
    });
}

function sphere(name, radius, position, mass, material, extra = {}) {
    return makeBody({
        name, type: 'sphere', radius, position,
        rotation: extra.rotation || IDENTITY,
        mass, material, friction: extra.friction ?? 0.5,
        linearDamping: extra.linearDamping,
        angularDamping: extra.angularDamping,
        group: extra.group, mask: extra.mask
    });
}

function createHinge(parent, child, position, axis) {
    const joint = world.createImpulseJoint(
        RAPIER.JointData.revoluteWithAxes(
            localPoint(parent.body, position),
            localPoint(child.body, position),
            localAxis(parent.body, axis),
            localAxis(child.body, axis)),
        parent.body, child.body, true);
    joint.setContactsEnabled(false);
    joint.configureMotorModel(RAPIER.MotorModel.ForceBased);
    return joint;
}

function createBall(parent, child, position) {
    const joint = world.createImpulseJoint(
        RAPIER.JointData.spherical(
            localPoint(parent.body, position),
            localPoint(child.body, position)),
        parent.body, child.body, true);
    joint.setContactsEnabled(false);
    return joint;
}

function createOverlay(record) {
    const entity = createMesh(app.engine, {
        type: record.options.type,
        size: record.options.size,
        radius: record.options.radius,
        height: record.options.height,
        material: materials.shape
    });
    return { entity, source: record };
}

function marker(name, radius, material) {
    return createMesh(app.engine, {
        type: 'cylinder', radius, height: 0.012, material
    });
}

function trail(name, material) {
    const dots = [];
    for (let index = 0; index < TRAIL_POINTS; index++) {
        const dot = createMesh(app.engine, {
            type: 'sphere', radius: 0.012, material
        });
        dot.getSceneGraph().isVisible = false;
        dots.push(dot);
    }
    let cursor = 0;
    let shown = true;
    let last = null;
    return {
        dots,
        // Adds a dot when the point has moved far enough.
        add(position) {
            if (last && Math.hypot(position.x - last.x,
                position.z - last.z) < TRAIL_STEP) return;
            last = { x: position.x, z: position.z };
            const dot = dots[cursor++ % dots.length];
            dot.position = Rn.Vector3.fromCopy3(
                position.x, 0.014, position.z);
            dot.getSceneGraph().isVisible = shown;
        },
        setVisible(visible) {
            shown = visible;
            dots.forEach(function (dot, index) {
                dot.getSceneGraph().isVisible = visible && index < cursor;
            });
        }
    };
}

function setVisible(items, visible) {
    for (const item of items) {
        const entity = item.entity || item;
        entity.getSceneGraph().isVisible = visible;
    }
}

function initializeGoals() {
    goalIndex = 0;
    allGoalsReached = false;
    obstacleStopped = false;
    if (scenario === 'obstacle') {
        goals = [point(0, 0, -4)];
    } else if (scenario === 'spin') {
        goals = [point(0, 0, 0)];
    } else {
        goals = [
            point(0, 0, -2.2),
            point(1.8, 0, -3.0),
            point(1.8, 0, -0.9),
            point(0, 0, 0)
        ];
    }
}

function addGrid() {
    for (let index = -9; index <= 9; index++) {
        robot.visualEntities.push(createMesh(app.engine, {
            type: 'box', size: point(0.008, 0.004, 18),
            position: point(index, 0.003, 0), material: materials.grid
        }));
        robot.visualEntities.push(createMesh(app.engine, {
            type: 'box', size: point(18, 0.004, 0.008),
            position: point(0, 0.003, index), material: materials.grid
        }));
    }
}

function createWorld() {
    robot = {
        bodies: [],
        wheels: [],
        axes: [],
        overlays: [],
        obstacles: [],
        visualEntities: [],
        impulseJoints: [],
        view: {}
    };
    const groundMask = GROUP_CHASSIS | GROUP_WHEEL | GROUP_OBSTACLE;
    const ground = box('ground', point(18, 0.10, 18),
        point(0, -0.05, 0), 0, materials.ground, {
            friction: wheelFriction,
            group: GROUP_GROUND, mask: groundMask
        });
    robot.bodies.push(ground);
    robot.visualEntities.push(ground.mesh);
    robot.ground = ground;
    addGrid();

    if (scenario === 'obstacle') {
        const obstacle = box('obstacle', point(1.10, 0.75, 0.45),
            point(0, 0.375, 2.6), 0, materials.obstacle, {
                friction: 0.8,
                group: GROUP_OBSTACLE,
                mask: GROUP_CHASSIS | GROUP_WHEEL
            });
        robot.obstacles.push(obstacle);
        robot.bodies.push(obstacle);
        robot.visualEntities.push(obstacle.mesh);
    }

    const chassis = box('robot-chassis', point(0.82, 0.30, 1.12),
        mirrorPoint(point(0, 0.42, -AXLE_OFFSET)),
        CHASSIS_MASS + payloadMass, materials.chassis, {
            friction: 0.75, linearDamping: 0.08,
            angularDamping: 0.30,
            group: GROUP_CHASSIS,
            mask: GROUP_GROUND | GROUP_OBSTACLE
        });
    robot.chassisBody = chassis;
    robot.bodies.push(chassis);
    robot.visualEntities.push(chassis.mesh);

    // Rotation about Z is unchanged by reflection. The native +X hinge
    // rolls forward (+Z here, -Z in the task) at positive motor speed.
    const wheelRotation = quaternionFromAxis(point(0, 0, 1), -90);
    for (const spec of [
        { name: 'left-wheel', side: -1, material: materials.left },
        { name: 'right-wheel', side: 1, material: materials.right }
    ]) {
        const radius = DifferentialDrive.constants.wheelRadius;
        const center = point(
            spec.side * DifferentialDrive.constants.wheelSeparation * 0.5,
            radius, 0);
        const wheel = cylinder(spec.name, radius, 0.12,
            center, wheelRotation, 0.45, spec.material, {
                friction: wheelFriction,
                linearDamping: 0.02, angularDamping: 0.08,
                group: GROUP_WHEEL,
                mask: GROUP_GROUND | GROUP_OBSTACLE
            });
        const hinge = createHinge(chassis, wheel,
            center, point(1, 0, 0));
        hinge.setMotorMaxForce(WHEEL_TORQUE_DEFAULT);
        const axis = createMesh(app.engine, {
            type: 'cylinder', radius: 0.009, height: 0.50,
            position: center, rotation: wheelRotation,
            material: spec.material
        });
        const record = {
            name: spec.name, side: spec.side, body: wheel,
            joint: hinge, targetSpeed: 0,
            torque: WHEEL_TORQUE_DEFAULT
        };
        robot.bodies.push(wheel);
        robot.visualEntities.push(wheel.mesh, axis);
        robot.wheels.push(record);
        robot.impulseJoints.push(hinge);
        robot.axes.push({ entity: axis, body: wheel });
    }

    const casterPosition = mirrorPoint(point(0, 0.12, -0.46 - AXLE_OFFSET));
    const caster = sphere('caster-wheel', 0.12, casterPosition,
        0.25, materials.caster, {
            friction: 0.3, group: GROUP_WHEEL,
            mask: GROUP_GROUND | GROUP_OBSTACLE
        });
    const casterJoint = createBall(chassis, caster, casterPosition);
    robot.bodies.push(caster);
    robot.visualEntities.push(caster.mesh);
    robot.impulseJoints.push(casterJoint);
    robot.caster = caster;

    initializeGoals();
    robot.view.goal = marker('goal-marker', 0.20, materials.goal);
    robot.view.odometry = marker(
        'odometry-marker', 0.14, materials.odometry);
    robot.view.physical = marker(
        'physical-marker', 0.10, materials.physical);
    robot.view.sensorRays = [];
    for (let index = 0; index < 3; index++) {
        const ray = createMesh(app.engine, {
            type: 'cylinder', radius: 0.005, height: 1,
            material: materials.sensor
        });
        robot.view.sensorRays.push(ray);
        robot.visualEntities.push(ray);
    }
    robot.visualEntities.push(
        robot.view.goal, robot.view.odometry, robot.view.physical);
    robot.view.chassisTrail = trail('chassis-trail', materials.physical);
    robot.view.odometryTrail = trail('odometry-trail', materials.odometry);
    robot.visualEntities.push(
        ...robot.view.chassisTrail.dots,
        ...robot.view.odometryTrail.dots);
    for (const body of robot.bodies) {
        const shape = createOverlay(body);
        robot.overlays.push(shape);
        robot.visualEntities.push(shape.entity);
    }
    physicalYaw = getPhysicalYaw();
    task = new MobileTask({ enter: enterTaskState });
    task.reset(scenario);
    return robot;
}

function forwardDirection() {
    return rotateVector(
        point(0, 0, 1), robot.chassisBody.body.rotation());
}

function axleDirection() {
    return rotateVector(
        point(1, 0, 0), robot.chassisBody.body.rotation());
}

function getPhysicalYaw() {
    const forward = forwardDirection();
    return DifferentialDrive.wrapAngle(Math.atan2(-forward.x, forward.z));
}

function getPhysicalPoseVector() {
    return midpoint(robot.wheels[0].body.body.translation(),
        robot.wheels[1].body.body.translation());
}

function getPhysicalPose() {
    const value = mirrorPoint(getPhysicalPoseVector());
    return { x: value.x, z: value.z, yaw: physicalYaw };
}

function updateSensors() {
    const forward = forwardDirection();
    const pose = robot.chassisBody.body.translation();
    const origin = {
        x: pose.x + forward.x * 0.62,
        y: 0.32,
        z: pose.z + forward.z * 0.62
    };
    sensorDistances = [-25, 0, 25].map(function (degrees, index) {
        const direction = rotateVector(forward,
            quaternionFromAxis(point(0, 1, 0), -degrees));
        let value = SENSOR_LENGTH;
        const ray = new RAPIER.Ray(origin, direction);
        for (const obstacle of robot.obstacles) {
            const hit = obstacle.collider.castRay(ray, value, true);
            if (hit >= 0) value = hit;
        }
        const entity = robot.view.sensorRays[index];
        const center = {
            x: origin.x + direction.x * value * 0.5,
            y: origin.y + direction.y * value * 0.5,
            z: origin.z + direction.z * value * 0.5
        };
        entity.position = Rn.Vector3.fromCopy3(center.x, center.y, center.z);
        const rotation = alignFromY(direction);
        entity.rotation = Rn.Quaternion.fromCopy4(
            rotation.x, rotation.y, rotation.z, rotation.w);
        entity.scale = Rn.Vector3.fromCopy3(1, value, 1);
        return value;
    });
}

function updateOdometry(dt) {
    const axle = axleDirection();
    const chassisRate = robot.chassisBody.body.angvel();
    const chassisComponent =
        chassisRate.x * axle.x + chassisRate.y * axle.y +
        chassisRate.z * axle.z;
    actualWheelSpeedLeft = robot.wheels.map(function (wheel) {
        const rate = wheel.body.body.angvel();
        return rate.x * axle.x + rate.y * axle.y +
            rate.z * axle.z - chassisComponent;
    })[0];
    actualWheelSpeedRight = robot.wheels.map(function (wheel) {
        const rate = wheel.body.body.angvel();
        return rate.x * axle.x + rate.y * axle.y +
            rate.z * axle.z - chassisComponent;
    })[1];
    const calculated = DifferentialDrive.twist(
        actualWheelSpeedLeft, actualWheelSpeedRight);
    const heading = odometry.yaw + calculated.angular * dt * 0.5;
    odometry.x -= Math.sin(heading) * calculated.linear * dt;
    odometry.z -= Math.cos(heading) * calculated.linear * dt;
    odometry.yaw = DifferentialDrive.wrapAngle(
        odometry.yaw + calculated.angular * dt);
    odometry.distance += Math.abs(calculated.linear * dt);
}

function brakingSpeed(distance, acceleration) {
    return Math.sqrt(2 * BRAKING_SHARE * acceleration *
        Math.max(0, distance));
}

function controllerCommand() {
    if (!task || task.state !== 'DRIVE') return {
        linear: 0, angular: 0
    };
    const pose = getControlPose();
    if (scenario === 'spin') {
        const error = DifferentialDrive.wrapAngle(
            SPIN_TARGET_YAW - pose.yaw);
        if (Math.abs(error) < 0.01 && Math.abs(commandAngular) < 0.03) {
            allGoalsReached = true;
        }
        return {
            linear: 0,
            angular: allGoalsReached ? 0 : Math.sign(error) *
                Math.min(0.55, brakingSpeed(
                    Math.abs(error), ANGULAR_ACCELERATION))
        };
    }
    if (goalIndex >= goals.length) {
        allGoalsReached = true;
        return { linear: 0, angular: 0 };
    }
    const goal = goals[goalIndex];
    const dx = goal.x - pose.x;
    const dz = goal.z - pose.z;
    const goalDistance = Math.hypot(dx, dz);
    const final = goalIndex === goals.length - 1;
    if (goalDistance < (final ? FINAL_TOLERANCE : GOAL_TOLERANCE)) {
        goalIndex++;
        return controllerCommand();
    }
    let remaining = goalDistance;
    for (let index = goalIndex; index < goals.length - 1; index++) {
        remaining += Math.hypot(
            goals[index + 1].x - goals[index].x,
            goals[index + 1].z - goals[index].z);
    }
    const headingError = DifferentialDrive.wrapAngle(
        Math.atan2(-dx, -dz) - pose.yaw);
    let linear = Math.min(MAX_LINEAR_SPEED,
        brakingSpeed(remaining, LINEAR_ACCELERATION)) *
        Math.max(0.1, Math.cos(headingError));
    if (scenario === 'obstacle') {
        const clearance = sensorDistances[1] - OBSTACLE_STOP_DISTANCE;
        linear = Math.min(linear,
            brakingSpeed(clearance, LINEAR_ACCELERATION));
        if (clearance < 0.03 && Math.abs(commandLinear) < 0.03) {
            obstacleStopped = true;
        }
    }
    const angular = clamp(headingError * 1.8,
        -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED) *
        Math.min(1, goalDistance / 0.15);
    return {
        linear: obstacleStopped ? 0 : linear,
        angular: obstacleStopped ? 0 : angular
    };
}

function updateWheelMotors(dt) {
    const desired = autoDemo ? controllerCommand() : {
        linear: targetLinearSpeed,
        angular: targetAngularSpeed
    };
    commandLinear += clamp(desired.linear - commandLinear,
        -LINEAR_ACCELERATION * dt, LINEAR_ACCELERATION * dt);
    commandAngular += clamp(desired.angular - commandAngular,
        -ANGULAR_ACCELERATION * dt, ANGULAR_ACCELERATION * dt);
    const speeds = DifferentialDrive.wheelSpeeds(
        commandLinear, commandAngular);
    robot.wheels[0].targetSpeed = clamp(speeds.left, -8, 8);
    robot.wheels[1].targetSpeed = clamp(speeds.right, -8, 8);
    robot.wheels.forEach(function (wheel) {
        wheel.joint.configureMotorVelocity(wheel.targetSpeed, 18);
        wheel.joint.setMotorMaxForce(wheel.torque);
        wheel.body.body.wakeUp();
    });
}

function stepPhysics(dt) {
    physicalYaw = getPhysicalYaw();
    updateSensors();
    updateOdometry(dt);
    updateWheelMotors(dt);
    task.update(dt, {
        speed: vectorLength(robot.chassisBody.body.linvel()),
        obstacleStopped,
        allGoalsReached,
        missedGoal: missedGoal()
    });
    world.step();
    physicalYaw = getPhysicalYaw();
    physicsTicks++;
}

function wheelSlip(wheel) {
    const rolling = (wheel.side < 0
        ? actualWheelSpeedLeft : actualWheelSpeedRight) *
        DifferentialDrive.constants.rollingRadius;
    const forward = forwardDirection();
    const velocity = wheel.body.body.linvel();
    const ground = velocity.x * forward.x + velocity.y * forward.y +
        velocity.z * forward.z;
    return clamp(Math.abs(rolling - ground) /
        Math.max(0.15, Math.abs(rolling), Math.abs(ground)), 0, 1);
}

function enterTaskState(state) {
    if (state === 'HOME' || state === 'STOP') {
        targetLinearSpeed = 0;
        targetAngularSpeed = 0;
    }
    const element = document.getElementById('task-state');
    if (element) element.textContent = state;
}

function setTaskMarker(entity, pose, height) {
    entity.position = Rn.Vector3.fromCopy3(pose.x, height, -pose.z);
}

function syncVisuals() {
    if (!robot) return;
    for (const body of robot.bodies) setEntityPose(body.mesh, body.body);
    for (const overlay of robot.overlays) {
        setEntityPose(overlay.entity, overlay.source.body);
    }
    for (const axis of robot.axes) {
        setEntityPose(axis.entity, axis.body.body);
    }
    const physical = getPhysicalPose();
    const goal = goals[Math.min(goalIndex, goals.length - 1)];
    setTaskMarker(robot.view.goal, goal, 0.03);
    setTaskMarker(robot.view.odometry, odometry, 0.012);
    setTaskMarker(robot.view.physical, physical, 0.015);
    if (document.getElementById('trail').checked) {
        robot.view.chassisTrail.add(robot.view.physical.position);
        robot.view.odometryTrail.add(robot.view.odometry.position);
    }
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
    const pose = getPhysicalPose();
    document.getElementById('physical-pose').textContent =
        pose.x.toFixed(2) + ' / ' + pose.z.toFixed(2) + ' m, ' +
        (pose.yaw / DEG).toFixed(1) + ' deg';
    document.getElementById('odometry-pose').textContent =
        odometry.x.toFixed(2) + ' / ' + odometry.z.toFixed(2) + ' m, ' +
        (odometry.yaw / DEG).toFixed(1) + ' deg';
    document.getElementById('pose-error').textContent =
        (Math.hypot(pose.x - odometry.x, pose.z - odometry.z) * 1000)
            .toFixed(1) + ' mm / ' +
        (DifferentialDrive.wrapAngle(pose.yaw - odometry.yaw) / DEG)
            .toFixed(1) + ' deg';
    document.getElementById('goal-error').textContent =
        finalGoalError(getControlPose()).text + ' / ' + finalGoalError(pose).text;
    document.getElementById('left-wheel-speed').textContent =
        actualWheelSpeedLeft.toFixed(2) + ' / ' +
        robot.wheels[0].targetSpeed.toFixed(2) + ' rad/s';
    document.getElementById('right-wheel-speed').textContent =
        actualWheelSpeedRight.toFixed(2) + ' / ' +
        robot.wheels[1].targetSpeed.toFixed(2) + ' rad/s';
    document.getElementById('wheel-slip').textContent =
        (wheelSlip(robot.wheels[0]) * 100).toFixed(0) + ' / ' +
        (wheelSlip(robot.wheels[1]) * 100).toFixed(0) + ' %';
    document.getElementById('chassis-speed').textContent =
        vectorLength(robot.chassisBody.body.linvel()).toFixed(2) + ' m/s / ' +
        (-robot.chassisBody.body.angvel().y).toFixed(2) + ' rad/s';
    document.getElementById('sensor-distance').textContent =
        sensorDistances.map(function (value) {
            return value.toFixed(2);
        }).join(' / ') + ' m';
    document.getElementById('goal-progress').textContent =
        Math.min(goalIndex, goals.length) + ' / ' + goals.length;
    document.getElementById('collision-state').textContent =
        obstacleStopped ? 'STOPPED / obstacle' : 'clear';
    document.getElementById('task-state').textContent = task.state;
    document.getElementById('cycle-time').textContent =
        task.elapsed.toFixed(1) + ' s';
    document.getElementById('task-counts').textContent =
        task.successes + ' / ' + task.failures;
    document.getElementById('task-failure').textContent =
        task.lastFailure || '--';
}

function setDemo(enabled) {
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    for (const id of ['linear-speed', 'angular-speed']) {
        document.getElementById(id).disabled = enabled;
    }
    if (enabled) task.start();
    else task.pause();
}

function setPhysicsShapes(visible) {
    setVisible(robot.overlays, visible);
    document.getElementById('shapes').checked = visible;
}

function resetSimulation() {
    app.renderPass.clearEntities();
    disposeEntities(app.engine, robot?.visualEntities || []);
    world?.free();
    world = new RAPIER.World(point(0, GRAVITY, 0));
    world.timestep = TIME_STEP;
    world.integrationParameters.numSolverIterations = 24;
    world.integrationParameters.numInternalPgsIterations = 2;
    odometry = { x: 0, z: 0, yaw: 0, distance: 0 };
    actualWheelSpeedLeft = 0;
    actualWheelSpeedRight = 0;
    physicalYaw = 0;
    physicsTicks = 0;
    targetLinearSpeed = 0;
    targetAngularSpeed = 0;
    commandLinear = 0;
    commandAngular = 0;
    // At the slider minimum the driven wheels slip substantially but can
    // still recover the final waypoint with the caster ahead of the axle.
    wheelFriction = scenario === 'low-friction' ? 0.1 : 1.5;
    payloadMass = scenario === 'payload' ? PAYLOAD_MASS : 0;
    loop?.reset();
    createWorld();
    updateSensors();
    refreshEntities(app, robot.visualEntities);
    syncControls();
    syncVisuals();
    updateReadouts();
    stage.resetCamera();
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('pose-source').value = poseSource;
    document.getElementById('gravity').checked = true;
    world.gravity = point(0, GRAVITY, 0);
    document.getElementById('axes').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('odometry-display').checked = true;
    document.getElementById('sensor-display').checked = true;
    document.getElementById('trail').checked = true;
    document.getElementById('linear-speed').value = targetLinearSpeed;
    document.getElementById('linear-speed-value').textContent =
        targetLinearSpeed.toFixed(2) + ' m/s';
    document.getElementById('angular-speed').value = targetAngularSpeed;
    document.getElementById('angular-speed-value').textContent =
        targetAngularSpeed.toFixed(2) + ' rad/s';
    document.getElementById('friction').value = wheelFriction;
    document.getElementById('friction-value').textContent =
        wheelFriction.toFixed(2);
    document.getElementById('payload').value = payloadMass;
    document.getElementById('payload-value').textContent =
        payloadMass.toFixed(1) + ' kg';
    robot.wheels.forEach(function (wheel) {
        document.getElementById(wheel.name + '-torque').value = wheel.torque;
        document.getElementById(wheel.name + '-torque-value').textContent =
            wheel.torque.toFixed(0) + ' N m';
    });
    setVisible(robot.axes, true);
    setVisible(robot.view.sensorRays, true);
    setDemo(true);
    setPhysicsShapes(true);
}

function setupControls() {
    document.getElementById('demo').addEventListener(
        'change', function (event) { setDemo(event.target.checked); });
    document.getElementById('gravity').addEventListener(
        'change', function (event) {
            world.gravity = point(
                0, event.target.checked ? GRAVITY : 0, 0);
        });
    document.getElementById('axes').addEventListener(
        'change', function (event) {
            setVisible(robot.axes, event.target.checked);
        });
    document.getElementById('shapes').addEventListener(
        'change', function (event) {
            setPhysicsShapes(event.target.checked);
        });
    document.getElementById('odometry-display').addEventListener(
        'change', function (event) {
            setVisible([robot.view.odometry, robot.view.physical],
                event.target.checked);
        });
    document.getElementById('sensor-display').addEventListener(
        'change', function (event) {
            setVisible(robot.view.sensorRays, event.target.checked);
        });
    document.getElementById('trail').addEventListener(
        'change', function (event) {
            robot.view.chassisTrail.setVisible(event.target.checked);
            robot.view.odometryTrail.setVisible(event.target.checked);
        });
    document.getElementById('linear-speed').addEventListener(
        'input', function (event) {
            targetLinearSpeed = Number(event.target.value);
            document.getElementById('linear-speed-value').textContent =
                targetLinearSpeed.toFixed(2) + ' m/s';
        });
    document.getElementById('angular-speed').addEventListener(
        'input', function (event) {
            targetAngularSpeed = Number(event.target.value);
            document.getElementById('angular-speed-value').textContent =
                targetAngularSpeed.toFixed(2) + ' rad/s';
        });
    document.getElementById('friction').addEventListener(
        'input', function (event) {
            wheelFriction = Number(event.target.value);
            robot.wheels.forEach(function (wheel) {
                wheel.body.collider.setFriction(wheelFriction);
            });
            robot.ground.collider.setFriction(wheelFriction);
            document.getElementById('friction-value').textContent =
                wheelFriction.toFixed(2);
        });
    document.getElementById('payload').addEventListener(
        'input', function (event) {
            payloadMass = Number(event.target.value);
            robot.chassisBody.rigidbody.mass = CHASSIS_MASS + payloadMass;
            document.getElementById('payload-value').textContent =
                payloadMass.toFixed(1) + ' kg';
        });
    robot.wheels.forEach(function (wheel) {
        document.getElementById(wheel.name + '-torque').addEventListener(
            'input', function (event) {
                wheel.torque = Number(event.target.value);
                wheel.joint.setMotorMaxForce(wheel.torque);
                document.getElementById(wheel.name + '-torque-value')
                    .textContent = wheel.torque.toFixed(0) + ' N m';
            });
    });
    document.getElementById('scenario').addEventListener(
        'change', function (event) {
            scenario = event.target.value;
            resetSimulation();
        });
    document.getElementById('pose-source').addEventListener('change', function (event) {
        poseSource = event.target.value;
        resetSimulation();
    });
    document.getElementById('start-task').addEventListener(
        'click', function () { setDemo(true); task.start(); });
    document.getElementById('pause-task').addEventListener(
        'click', function () { setDemo(false); task.pause(); });
    document.getElementById('step-task').addEventListener(
        'click', function () { task.step(); });
    document.getElementById('reset').addEventListener(
        'click', resetSimulation);
    syncControls();
}

function counts() {
    return {
        bodies: world.bodies.len(),
        colliders: world.colliders.len(),
        joints: world.impulseJoints.len(),
        renderEntities: robot.visualEntities.length
    };
}

window.sample = {
    TIME_STEP, GRAVITY, CHASSIS_MASS, PAYLOAD_MASS,
    OBSTACLE_STOP_DISTANCE, SPIN_TARGET_YAW,
    RAPIER_URL, RHODONITE_VERSION, RAPIER_VERSION,
    DifferentialDrive, Rn,
    get app() { return app; },
    get world() { return world; },
    get robot() { return robot; },
    get task() { return task; },
    get renderer() { return app.renderer; },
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
    syncVisuals: syncVisuals,
    finalGoalError: finalGoalError,
    get targetLinearSpeed() { return targetLinearSpeed; },
    set targetLinearSpeed(value) { targetLinearSpeed = value; },
    get targetAngularSpeed() { return targetAngularSpeed; },
    set targetAngularSpeed(value) { targetAngularSpeed = value; },
    getPhysicalPose, wheelSlip, setDemo, setPhysicsShapes,
    resetSimulation,
    stopLoop() { manualMode = true; loop.stop(); },
    startLoop() { manualMode = false; loop.start(); },
    advanceFrame(milliseconds) {
        const running = loop.running;
        loop.start();
        loop.advance(milliseconds / 1000);
        if (!running) loop.stop();
        syncVisuals();
        updateReadouts();
    },
    advanceFixed(seconds, inspect) {
        for (let index = 0; index < Math.round(seconds / TIME_STEP); index++) {
            stepPhysics(TIME_STEP);
            if (inspect && inspect(index) === false) break;
        }
        syncVisuals();
        updateReadouts();
    },
    counts
};

async function init() {
    await loadRapier();
    app = await createApp(canvas,
        new URLSearchParams(location.search).get('renderer') || 'auto');
    stage = createStage(app, canvas, {
        alpha: -Math.PI / 2.3, beta: Math.PI / 3, radius: 7.5, target: [0, 0.5, -1.2],
        nearest: 3, farthest: 15
    });
    createMaterials();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    resetSimulation();
    setupControls();
    app.engine.startRenderLoop(function (time) {
        if (!lastFrameTime) lastFrameTime = time;
        const delta = Math.min((time - lastFrameTime) / 1000, 0.1);
        lastFrameTime = time;
        if (!manualMode) loop.advance(delta);
        syncVisuals();
        updateReadouts();
        render(app);
    });
    document.getElementById('status').textContent =
        app.renderer + ' | Rhodonite ' + RHODONITE_VERSION +
        ' | Rapier ' + RAPIER_VERSION + ' | Physics: 120 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
