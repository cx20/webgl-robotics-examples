import * as pc from 'playcanvas';
import {
    AMMO_URLS, PLAYCANVAS_VERSION, FixedStepLoop, alignFromY, configurePhysics,
    createApp, destroyEntity, destroyMaterial, loadAmmo, material
} from '../ammo-common.js?v=20261201w';
import * as DifferentialDrive from './differential_drive.js?v=20261130d';
import { MobileTask } from './task_state_machine.js?v=20261222a';

const TIME_STEP = 1 / 120;
const DEG = Math.PI / 180;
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
const GRAVITY = -9.81;
const GROUP_CHASSIS = 1;
const GROUP_GROUND = 2;
const GROUP_OBSTACLE = 4;
const GROUP_WHEEL = 8;
// The Babylon.js sample is left-handed: the robot drives along -Z, and a
// positive yaw turns it about +Y. PlayCanvas is right-handed, so this scene is
// the Babylon.js scene mirrored in Z, and the robot drives along +Z. The goals,
// the pose, the yaw, odometry and the readouts keep the left-handed numbers of
// the Babylon.js sample; points cross to the scene with Z negated, and a turn
// about +Y there is the same turn about -Y here.
const FORWARD = new pc.Vec3(0, 0, 1);
// The Babylon.js ArcRotateCamera (alpha -PI / 2.3, beta PI / 3, radius 7.5,
// target (0, 0.5, -1.2)) as the yaw and elevation of the mirrored orbit.
const CAMERA_ALPHA = -Math.PI / 2.3;
const CAMERA_BETA = Math.PI / 3;
const CAMERA_YAW = Math.atan2(Math.cos(CAMERA_ALPHA), -Math.sin(CAMERA_ALPHA)) / DEG;
const CAMERA_ELEVATION = 90 - CAMERA_BETA / DEG;
const canvas = document.getElementById('c');
const materials = {};
let app;
let device;
let camera;
let orbitCamera;
let robot;
let task;
let loop;
let manualMode = false;
let resizeObserver;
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

function rotate(vector, rotation) {
    return rotation.clone().transformVector(vector.clone());
}

// A left-handed point of the Babylon.js sample in the mirrored scene.
function scenePoint(x, y, z) {
    return new pc.Vec3(x, y, -z);
}

function addBody(root, options) {
    const entity = new pc.Entity(options.name);
    entity.setPosition(options.position);
    if (options.rotation) {
        entity.setRotation(options.rotation);
    }
    entity.setLocalScale(options.scale);
    entity.addComponent('render', {
        type: options.type,
        material: options.material
    });
    if (options.type === 'box') {
        entity.addComponent('collision', {
            type: 'box',
            halfExtents: options.size.clone().mulScalar(0.5)
        });
    } else if (options.type === 'cylinder') {
        entity.addComponent('collision', {
            type: 'cylinder',
            radius: options.radius,
            height: options.height,
            axis: 1
        });
    } else {
        entity.addComponent('collision', {
            type: 'sphere',
            radius: options.radius
        });
    }
    entity.addComponent('rigidbody', {
        type: options.mass > 0 ? 'dynamic' : 'static',
        mass: options.mass,
        friction: options.friction ?? 0.5,
        restitution: options.restitution ?? 0,
        linearDamping: options.linearDamping ?? 0.05,
        angularDamping: options.angularDamping ?? 0.15,
        group: options.group,
        mask: options.mask
    });
    entity.render.castShadows = options.castShadows ?? true;
    entity.render.receiveShadows = options.receiveShadows ?? true;
    root.addChild(entity);
    return entity;
}

function boxBody(root, name, size, position, mass, mat, options) {
    return addBody(root, Object.assign({
        name: name,
        type: 'box',
        size: size,
        scale: size,
        position: position,
        mass: mass,
        material: mat
    }, options));
}

function cylinderBody(root, name, radius, height, position, rotation,
    mass, mat, options) {
    return addBody(root, Object.assign({
        name: name,
        type: 'cylinder',
        radius: radius,
        height: height,
        scale: new pc.Vec3(radius * 2, height, radius * 2),
        position: position,
        rotation: rotation,
        mass: mass,
        material: mat
    }, options));
}

function sphereBody(root, name, radius, position, mass, mat, options) {
    return addBody(root, Object.assign({
        name: name,
        type: 'sphere',
        radius: radius,
        scale: new pc.Vec3(radius * 2, radius * 2, radius * 2),
        position: position,
        mass: mass,
        material: mat
    }, options));
}

function createJoint(root, name, type, pivot, options) {
    const entity = new pc.Entity(name);
    entity.setPosition(pivot);
    entity.setRotation(options.rotation || new pc.Quat());
    root.addChild(entity);
    entity.addComponent('joint', Object.assign({
        type: type,
        entityA: options.entityA,
        entityB: options.entityB,
        enableCollision: false
    }, options.properties || {}));
    return entity;
}

function createMaterials() {
    materials.ground = material(device, '#8c96a3');
    materials.chassis = material(device, '#387ace');
    materials.left = material(device, '#f2c94c');
    materials.right = material(device, '#41b6c4');
    materials.caster = material(device, '#64748b');
    materials.obstacle = material(device, '#ef6b4a');
    materials.goal = material(device, '#8b5cf6');
    materials.odometry = material(device, '#10b981');
    materials.physical = material(device, '#ef4444');
    materials.sensor = material(device, '#22c55e');
    materials.sensorWarning = material(device, '#f59e0b');
    materials.sensorDanger = material(device, '#ef4444');
    materials.shape = material(device, '#ffffff', { wireframe: true });
    materials.grid = material(device, '#bdc9d8');
}

function createOrbitCamera(target, radius) {
    let yaw = CAMERA_YAW;
    let elevation = CAMERA_ELEVATION;
    let distance = radius;
    let dragging = false;
    let x = 0;
    let y = 0;
    const update = function () {
        camera.setPosition(
            target.x + distance * Math.sin(yaw * DEG) * Math.cos(elevation * DEG),
            target.y + distance * Math.sin(elevation * DEG),
            target.z + distance * Math.cos(yaw * DEG) * Math.cos(elevation * DEG));
        camera.lookAt(target);
    };
    canvas.addEventListener('pointerdown', function (event) {
        dragging = true;
        x = event.clientX;
        y = event.clientY;
        canvas.setPointerCapture(event.pointerId);
    });
    canvas.addEventListener('pointermove', function (event) {
        if (!dragging) {
            return;
        }
        yaw -= (event.clientX - x) * 0.35;
        elevation = clamp(elevation + (event.clientY - y) * 0.2, -5, 80);
        x = event.clientX;
        y = event.clientY;
        update();
    });
    canvas.addEventListener('pointerup', function () { dragging = false; });
    canvas.addEventListener('pointercancel', function () { dragging = false; });
    canvas.addEventListener('wheel', function (event) {
        event.preventDefault();
        distance = clamp(distance * Math.exp(event.deltaY * 0.001), 3, 15);
        update();
    }, { passive: false });
    update();
    return {
        reset: function () {
            yaw = CAMERA_YAW;
            elevation = CAMERA_ELEVATION;
            distance = radius;
            update();
        }
    };
}

function createStage() {
    app.scene.ambientLight = new pc.Color(0.5, 0.5, 0.5);
    const sun = new pc.Entity('sun');
    sun.addComponent('light', {
        type: 'directional',
        color: new pc.Color(1, 1, 1),
        intensity: 0.9,
        castShadows: true,
        shadowBias: 0.2,
        shadowDistance: 15,
        shadowResolution: 1024
    });
    sun.setEulerAngles(45, 30, 0);
    app.root.addChild(sun);
    camera = new pc.Entity('camera');
    camera.addComponent('camera', {
        clearColor: new pc.Color(0.97, 0.98, 0.99, 1),
        farClip: 100
    });
    app.root.addChild(camera);
    orbitCamera = createOrbitCamera(scenePoint(0, 0.5, -1.2), 7.5);
}

function createMarker(root, name, mat, radius, height) {
    const marker = new pc.Entity(name);
    marker.addComponent('render', { type: 'cylinder', material: mat });
    marker.setLocalScale(radius * 2, height, radius * 2);
    root.addChild(marker);
    return marker;
}

function createTrail(root, name, mat) {
    const dots = [];
    for (let index = 0; index < TRAIL_POINTS; index++) {
        const dot = new pc.Entity(name + '-' + index);
        dot.addComponent('render', { type: 'sphere', material: mat });
        dot.setLocalScale(0.018, 0.008, 0.018);
        dot.enabled = false;
        root.addChild(dot);
        dots.push(dot);
    }
    let cursor = 0;
    let shown = true;
    let last = null;
    return {
        dots: dots,
        // Adds a dot when the point has moved far enough.
        add: function (point) {
            if (last && last.distance(point) < TRAIL_STEP) {
                return;
            }
            last = point.clone();
            const dot = dots[cursor++ % dots.length];
            dot.setPosition(point);
            dot.enabled = shown;
        },
        setVisible: function (visible) {
            shown = visible;
            dots.forEach(function (dot, index) {
                dot.enabled = visible && index < cursor;
            });
        }
    };
}

function createWorld() {
    const root = new pc.Entity('mobile-world');
    app.root.addChild(root);
    robot = {
        root: root,
        bodies: [],
        wheels: [],
        axes: [],
        overlays: [],
        obstacles: [],
        view: {}
    };
    const ground = boxBody(root, 'ground', new pc.Vec3(18, 0.1, 18),
        new pc.Vec3(0, -0.05, 0), 0, materials.ground, {
            friction: wheelFriction,
            group: GROUP_GROUND,
            mask: GROUP_CHASSIS | GROUP_WHEEL,
            castShadows: false
        });
    robot.bodies.push(ground);
    const grid = new pc.Entity('grid');
    root.addChild(grid);
    for (let index = -9; index <= 9; index++) {
        const xLine = new pc.Entity('grid-x-' + index);
        xLine.addComponent('render', { type: 'box', material: materials.grid });
        xLine.setLocalScale(0.008, 0.004, 18);
        xLine.setPosition(index, 0.003, 0);
        grid.addChild(xLine);
        const zLine = new pc.Entity('grid-z-' + index);
        zLine.addComponent('render', { type: 'box', material: materials.grid });
        zLine.setLocalScale(18, 0.004, 0.008);
        zLine.setPosition(0, 0.003, index);
        grid.addChild(zLine);
    }
    if (scenario === 'obstacle') {
        const obstacle = boxBody(root, 'obstacle',
            new pc.Vec3(1.10, 0.75, 0.45),
            scenePoint(0, 0.375, -2.6), 0, materials.obstacle, {
                friction: 0.8,
                group: GROUP_OBSTACLE,
                mask: GROUP_CHASSIS | GROUP_WHEEL
            });
        robot.obstacles.push(obstacle);
        robot.bodies.push(obstacle);
    }
    const chassis = boxBody(root, 'robot-chassis',
        new pc.Vec3(0.82, 0.30, 1.12),
        scenePoint(0, 0.42, -AXLE_OFFSET),
        CHASSIS_MASS + payloadMass, materials.chassis, {
            friction: 0.75,
            linearDamping: 0.08,
            angularDamping: 0.30,
            group: GROUP_CHASSIS,
            mask: GROUP_GROUND | GROUP_OBSTACLE
        });
    robot.chassisBody = chassis;
    robot.bodies.push(chassis);
    // The turn of the wheels about Z by -90 degrees of the Babylon.js sample:
    // a turn about Z keeps its axis and angle in the mirrored scene.
    const wheelRotation = new pc.Quat().setFromEulerAngles(0, 0, -90);
    for (const spec of [
        { name: 'left-wheel', side: -1, mat: materials.left },
        { name: 'right-wheel', side: 1, mat: materials.right }
    ]) {
        const radius = DifferentialDrive.constants.wheelRadius;
        const center = scenePoint(
            spec.side * DifferentialDrive.constants.wheelSeparation * 0.5,
            radius, 0);
        const wheel = cylinderBody(root, spec.name, radius, 0.12,
            center, wheelRotation, 0.45, spec.mat, {
                friction: wheelFriction,
                linearDamping: 0.02,
                angularDamping: 0.08,
                group: GROUP_WHEEL,
                mask: GROUP_GROUND | GROUP_OBSTACLE
            });
        // The hinge turns about +X of the scene. A positive motor speed rolls
        // the wheel toward +Z of the scene, which is forward (-Z in the
        // Babylon.js sample), as a positive wheel speed does there.
        const hinge = createJoint(root, spec.name + '-hinge',
            pc.JOINTTYPE_HINGE, center, {
                entityA: wheel,
                entityB: chassis,
                properties: {
                    enableLimits: false,
                    motorSpeed: 0,
                    maxMotorForce: WHEEL_TORQUE_DEFAULT
                }
            });
        const axis = new pc.Entity(spec.name + '-axis');
        axis.addComponent('render', { type: 'cylinder', material: spec.mat });
        axis.setLocalScale(0.018, 0.50, 0.018);
        axis.setRotation(wheelRotation);
        root.addChild(axis);
        robot.axes.push({
            entity: axis,
            body: wheel,
            rotation: wheelRotation.clone()
        });
        robot.wheels.push({
            name: spec.name,
            side: spec.side,
            body: wheel,
            entity: hinge,
            targetSpeed: 0,
            torque: WHEEL_TORQUE_DEFAULT
        });
        robot.bodies.push(wheel);
    }
    const casterPoint = scenePoint(0, 0.12, -0.46 - AXLE_OFFSET);
    const caster = sphereBody(root, 'caster-wheel', 0.12,
        casterPoint, 0.25, materials.caster, {
            friction: 0.3,
            group: GROUP_WHEEL,
            mask: GROUP_GROUND | GROUP_OBSTACLE
        });
    createJoint(root, 'caster-ball', pc.JOINTTYPE_BALL, casterPoint, {
        entityA: caster,
        entityB: chassis,
        properties: { enableLimits: false }
    });
    robot.bodies.push(caster);
    robot.ground = ground;
    initializeGoals();
    robot.view.goalMarker = createMarker(
        root, 'goal-marker', materials.goal, 0.22, 0.012);
    robot.view.odometryMarker = createMarker(
        root, 'odometry-marker', materials.odometry, 0.16, 0.008);
    robot.view.physicalMarker = createMarker(
        root, 'physical-marker', materials.physical, 0.12, 0.009);
    robot.view.goalMarker.setLocalPosition(goals[0].x, 0.03, -goals[0].z);
    robot.view.sensorRays = [];
    for (let index = 0; index < 3; index++) {
        const ray = new pc.Entity('sensor-ray-' + index);
        ray.addComponent('render', { type: 'cylinder', material: materials.sensor });
        ray.setLocalScale(0.008, 1, 0.008);
        root.addChild(ray);
        robot.view.sensorRays.push(ray);
    }
    robot.view.chassisTrail = createTrail(root, 'chassis-trail', materials.physical);
    robot.view.odometryTrail = createTrail(root, 'odometry-trail', materials.odometry);
    for (const body of robot.bodies) {
        const size = body.getLocalScale().clone();
        const overlay = new pc.Entity(body.name + '-shape');
        overlay.addComponent('render', {
            type: body.collision.type,
            material: materials.shape
        });
        overlay.render.renderStyle = pc.RENDERSTYLE_WIREFRAME;
        overlay.render.castShadows = false;
        overlay.render.receiveShadows = false;
        overlay.setLocalScale(size);
        root.addChild(overlay);
        robot.overlays.push({ entity: overlay, body: body });
    }
    physicalYaw = getPhysicalYaw();
    task = new MobileTask({ enter: enterTaskState });
    task.reset(scenario);
}

function initializeGoals() {
    goalIndex = 0;
    allGoalsReached = false;
    obstacleStopped = false;
    // Left-handed points, as in the Babylon.js sample.
    if (scenario === 'obstacle') {
        goals = [new pc.Vec3(0, 0, -4)];
    } else if (scenario === 'spin') {
        goals = [new pc.Vec3(0, 0, 0)];
    } else {
        goals = [
            new pc.Vec3(0, 0, -2.2),
            new pc.Vec3(1.8, 0, -3.0),
            new pc.Vec3(1.8, 0, -0.9),
            new pc.Vec3(0, 0, 0)
        ];
    }
}

// The left-handed yaw: forward is (-sin(yaw), 0, -cos(yaw)) in the Babylon.js
// sample, so (-sin(yaw), 0, cos(yaw)) in the mirrored scene.
function getPhysicalYaw() {
    const forward = forwardDirection();
    return DifferentialDrive.wrapAngle(Math.atan2(-forward.x, forward.z));
}

function forwardDirection() {
    return rotate(FORWARD, robot.chassisBody.getRotation()).normalize();
}

// Three range sensors on the front of the chassis, as in the Babylon.js
// sample: rays at -25, 0 and 25 degrees of left-handed yaw from forward, which
// are turns about -Y in the mirrored scene.
function updateSensors() {
    const forward = forwardDirection();
    const origin = robot.chassisBody.getPosition().clone()
        .add(forward.clone().mulScalar(0.62));
    origin.y = 0.32;
    const angles = [-25 * DEG, 0, 25 * DEG];
    sensorDistances = angles.map(function (angle, index) {
        const direction = new pc.Quat().setFromAxisAngle(
            pc.Vec3.UP, -angle / DEG).transformVector(forward.clone()).normalize();
        const end = origin.clone().add(direction.clone().mulScalar(SENSOR_LENGTH));
        const hit = app.systems.rigidbody.raycastFirst(origin, end, {
            filterCallback: function (entity) {
                return robot.obstacles.includes(entity);
            }
        });
        const distance = hit ? origin.distance(hit.point) : SENSOR_LENGTH;
        const ray = robot.view.sensorRays[index];
        ray.setPosition(origin.clone().add(direction.clone().mulScalar(distance * 0.5)));
        ray.setRotation(alignFromY(direction));
        ray.setLocalScale(0.008, Math.max(0.01, distance), 0.008);
        ray.render.material = distance < 0.65
            ? materials.sensorDanger
            : distance < 1.4 ? materials.sensorWarning : materials.sensor;
        return distance;
    });
}

// Wheel encoders: the spin of each wheel relative to the chassis, about the
// axle (+X of the chassis). Positive speed drives the robot forward, and a
// faster right wheel turns it to a larger left-handed yaw, as in the
// Babylon.js sample.
function updateOdometry(dt) {
    const axle = rotate(pc.Vec3.RIGHT, robot.chassisBody.getRotation());
    const chassisRate = robot.chassisBody.rigidbody.angularVelocity.dot(axle);
    actualWheelSpeedLeft =
        robot.wheels[0].body.rigidbody.angularVelocity.dot(axle) - chassisRate;
    actualWheelSpeedRight =
        robot.wheels[1].body.rigidbody.angularVelocity.dot(axle) - chassisRate;
    const calculated = DifferentialDrive.twist(
        actualWheelSpeedLeft, actualWheelSpeedRight);
    // Integrate along the heading at the middle of the step, in the
    // left-handed frame.
    const heading = odometry.yaw + calculated.angular * dt * 0.5;
    odometry.x += -Math.sin(heading) * calculated.linear * dt;
    odometry.z += -Math.cos(heading) * calculated.linear * dt;
    odometry.yaw = DifferentialDrive.wrapAngle(
        odometry.yaw + calculated.angular * dt);
    odometry.distance += Math.abs(calculated.linear * dt);
}

function brakingSpeed(distance, acceleration) {
    return Math.sqrt(2 * BRAKING_SHARE * acceleration *
        Math.max(0, distance));
}

function getPhysicalPoseVector() {
    const left = robot.wheels[0].body.getPosition();
    const right = robot.wheels[1].body.getPosition();
    return left.clone().add(right).mulScalar(0.5);
}

// The robot pose in the left-handed frame: the midpoint of the drive axle and
// the chassis heading.
function getPhysicalPose() {
    const point = getPhysicalPoseVector();
    return { x: point.x, z: -point.z, yaw: physicalYaw };
}

function controllerCommand() {
    if (!task || task.state !== 'DRIVE') {
        return { linear: 0, angular: 0 };
    }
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
    const distance = Math.hypot(dx, dz);
    const final = goalIndex === goals.length - 1;
    if (distance < (final ? FINAL_TOLERANCE : GOAL_TOLERANCE)) {
        goalIndex++;
        return controllerCommand();
    }
    let remaining = distance;
    for (let index = goalIndex; index < goals.length - 1; index++) {
        remaining += goals[index].distance(goals[index + 1]);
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
        Math.min(1, distance / 0.15);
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
        wheel.entity.joint.motorSpeed = wheel.targetSpeed / DEG;
        wheel.entity.joint.maxMotorForce = wheel.torque;
        wheel.body.rigidbody.activate();
    });
}

function stepPhysics(dt) {
    physicalYaw = getPhysicalYaw();
    updateSensors();
    updateOdometry(dt);
    updateWheelMotors(dt);
    task.update(dt, {
        speed: robot.chassisBody.rigidbody.linearVelocity.length(),
        obstacleStopped: obstacleStopped,
        allGoalsReached: allGoalsReached,
        missedGoal: missedGoal()
    });
    app.systems.rigidbody.step(dt);
    physicsTicks++;
}

function wheelSlip(wheel) {
    const speed = wheel.side < 0
        ? actualWheelSpeedLeft : actualWheelSpeedRight;
    const rolling = speed * DifferentialDrive.constants.rollingRadius;
    const ground = wheel.body.rigidbody.linearVelocity.dot(forwardDirection());
    return clamp(Math.abs(rolling - ground) /
        Math.max(0.15, Math.abs(rolling), Math.abs(ground)), 0, 1);
}

function enterTaskState(state) {
    if (state === 'HOME' || state === 'STOP') {
        targetLinearSpeed = 0;
        targetAngularSpeed = 0;
    }
    document.getElementById('task-state').textContent = state;
}

function syncVisuals() {
    robot.overlays.forEach(function (overlay) {
        overlay.entity.setPosition(overlay.body.getPosition());
        overlay.entity.setRotation(overlay.body.getRotation());
    });
    robot.axes.forEach(function (axis) {
        axis.entity.setPosition(axis.body.getPosition());
        axis.entity.setRotation(robot.chassisBody.getRotation().clone()
            .mul(axis.rotation));
    });
    const physical = getPhysicalPose();
    const target = goalIndex < goals.length
        ? goals[goalIndex] : goals[goals.length - 1];
    robot.view.goalMarker.setPosition(target.x, 0.03, -target.z);
    robot.view.odometryMarker.setPosition(odometry.x, 0.008, -odometry.z);
    robot.view.physicalMarker.setPosition(physical.x, 0.012, -physical.z);
    if (document.getElementById('trail').checked) {
        robot.view.chassisTrail.add(robot.view.physicalMarker.getPosition());
        robot.view.odometryTrail.add(robot.view.odometryMarker.getPosition());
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
    const physical = getPhysicalPose();
    document.getElementById('physical-pose').textContent =
        physical.x.toFixed(2) + ' / ' + physical.z.toFixed(2) + ' m, ' +
        (physical.yaw / DEG).toFixed(1) + ' deg';
    document.getElementById('odometry-pose').textContent =
        odometry.x.toFixed(2) + ' / ' + odometry.z.toFixed(2) + ' m, ' +
        (odometry.yaw / DEG).toFixed(1) + ' deg';
    document.getElementById('pose-error').textContent =
        (Math.hypot(physical.x - odometry.x, physical.z - odometry.z) *
            1000).toFixed(1) + ' mm / ' +
        (DifferentialDrive.wrapAngle(physical.yaw - odometry.yaw) /
            DEG).toFixed(1) + ' deg';
    document.getElementById('goal-error').textContent =
        finalGoalError(getControlPose()).text + ' / ' + finalGoalError(physical).text;
    document.getElementById('left-wheel-speed').textContent =
        actualWheelSpeedLeft.toFixed(2) + ' / ' +
        robot.wheels[0].targetSpeed.toFixed(2) + ' rad/s';
    document.getElementById('right-wheel-speed').textContent =
        actualWheelSpeedRight.toFixed(2) + ' / ' +
        robot.wheels[1].targetSpeed.toFixed(2) + ' rad/s';
    document.getElementById('wheel-slip').textContent =
        (wheelSlip(robot.wheels[0]) * 100).toFixed(0) + ' / ' +
        (wheelSlip(robot.wheels[1]) * 100).toFixed(0) + ' %';
    // The left-handed yaw rate: an axial vector, so its Y changes sign.
    document.getElementById('chassis-speed').textContent =
        robot.chassisBody.rigidbody.linearVelocity.length().toFixed(2) +
        ' m/s / ' + (-robot.chassisBody.rigidbody.angularVelocity.y)
            .toFixed(2) + ' rad/s';
    document.getElementById('sensor-distance').textContent =
        sensorDistances.map(function (distance) {
            return distance.toFixed(2);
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
    if (enabled) {
        task.start();
    } else {
        task.pause();
    }
}

function setPhysicsShapes(visible) {
    robot.overlays.forEach(function (overlay) {
        overlay.entity.enabled = visible;
    });
    document.getElementById('shapes').checked = visible;
}

function resetSimulation() {
    destroyEntity(robot?.root);
    odometry = { x: 0, z: 0, yaw: 0, distance: 0 };
    actualWheelSpeedLeft = 0;
    actualWheelSpeedRight = 0;
    physicalYaw = 0;
    physicsTicks = 0;
    targetLinearSpeed = 0;
    targetAngularSpeed = 0;
    commandLinear = 0;
    commandAngular = 0;
    wheelFriction = scenario === 'low-friction' ? 0.30 : 1.5;
    payloadMass = scenario === 'payload' ? PAYLOAD_MASS : 0;
    loop?.reset();
    createWorld();
    syncControls();
    syncVisuals();
    updateReadouts();
    orbitCamera.reset();
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('pose-source').value = poseSource;
    document.getElementById('gravity').checked = true;
    app.systems.rigidbody.gravity.set(0, GRAVITY, 0);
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
    robot.axes.forEach(function (axis) { axis.entity.enabled = true; });
    robot.view.sensorRays.forEach(function (ray) { ray.enabled = true; });
    setDemo(true);
    setPhysicsShapes(true);
}

function setupControls() {
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
    });
    document.getElementById('gravity').addEventListener('change', function (event) {
        app.systems.rigidbody.gravity.set(0, event.target.checked ? GRAVITY : 0, 0);
    });
    document.getElementById('axes').addEventListener('change', function (event) {
        robot.axes.forEach(function (axis) {
            axis.entity.enabled = event.target.checked;
        });
    });
    document.getElementById('shapes').addEventListener('change', function (event) {
        setPhysicsShapes(event.target.checked);
    });
    document.getElementById('odometry-display').addEventListener('change', function (event) {
        robot.view.odometryMarker.enabled = event.target.checked;
        robot.view.physicalMarker.enabled = event.target.checked;
        robot.view.odometryTrail.setVisible(event.target.checked);
    });
    document.getElementById('sensor-display').addEventListener('change', function (event) {
        robot.view.sensorRays.forEach(function (ray) {
            ray.enabled = event.target.checked;
        });
    });
    document.getElementById('trail').addEventListener('change', function (event) {
        robot.view.chassisTrail.setVisible(event.target.checked);
        robot.view.odometryTrail.setVisible(event.target.checked);
    });
    document.getElementById('linear-speed').addEventListener('input', function (event) {
        targetLinearSpeed = Number(event.target.value);
        document.getElementById('linear-speed-value').textContent =
            targetLinearSpeed.toFixed(2) + ' m/s';
    });
    document.getElementById('angular-speed').addEventListener('input', function (event) {
        targetAngularSpeed = Number(event.target.value);
        document.getElementById('angular-speed-value').textContent =
            targetAngularSpeed.toFixed(2) + ' rad/s';
    });
    document.getElementById('friction').addEventListener('input', function (event) {
        wheelFriction = Number(event.target.value);
        robot.wheels.forEach(function (wheel) {
            wheel.body.rigidbody.friction = wheelFriction;
        });
        robot.ground.rigidbody.friction = wheelFriction;
        document.getElementById('friction-value').textContent =
            wheelFriction.toFixed(2);
    });
    document.getElementById('payload').addEventListener('input', function (event) {
        payloadMass = Number(event.target.value);
        robot.chassisBody.rigidbody.mass = CHASSIS_MASS + payloadMass;
        document.getElementById('payload-value').textContent =
            payloadMass.toFixed(1) + ' kg';
    });
    robot.wheels.forEach(function (wheel, index) {
        document.getElementById(wheel.name + '-torque')
            .addEventListener('input', function (event) {
                const current = robot.wheels[index];
                current.torque = Number(event.target.value);
                current.entity.joint.maxMotorForce = current.torque;
                document.getElementById(current.name + '-torque-value')
                    .textContent = current.torque.toFixed(0) + ' N m';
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
    document.getElementById('step-task').addEventListener('click', function () {
        task.step();
    });
    document.getElementById('reset').addEventListener('click', resetSimulation);
    syncControls();
}

function resizeCanvas() {
    const bounds = canvas.parentElement.getBoundingClientRect();
    app.resizeCanvas(Math.round(bounds.width), Math.round(bounds.height));
}

function counts() {
    return {
        bodies: Object.keys(app.systems.rigidbody.store).length,
        collisions: Object.keys(app.systems.collision.store).length,
        joints: Object.keys(app.systems.joint.store).length,
        renderComponents: app.root.findComponents('render').length
    };
}

window.sample = {
    TIME_STEP: TIME_STEP,
    GRAVITY: GRAVITY,
    CHASSIS_MASS: CHASSIS_MASS,
    PAYLOAD_MASS: PAYLOAD_MASS,
    OBSTACLE_STOP_DISTANCE: OBSTACLE_STOP_DISTANCE,
    SPIN_TARGET_YAW: SPIN_TARGET_YAW,
    AMMO_URLS: AMMO_URLS,
    PLAYCANVAS_VERSION: PLAYCANVAS_VERSION,
    DifferentialDrive: DifferentialDrive,
    get app() { return app; },
    get robot() { return robot; },
    get task() { return task; },
    get device() { return device; },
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
    getPhysicalPose: getPhysicalPose,
    wheelSlip: wheelSlip,
    setDemo: setDemo,
    setPhysicsShapes: setPhysicsShapes,
    resetSimulation: resetSimulation,
    updateReadouts: updateReadouts,
    stopLoop: function () { manualMode = true; loop.stop(); },
    startLoop: function () { manualMode = false; loop.start(); },
    advanceFrame: function (milliseconds) {
        loop.advance(milliseconds / 1000);
        syncVisuals();
        updateReadouts();
    },
    advanceFixed: function (seconds, inspect) {
        for (let index = 0; index < Math.round(seconds / TIME_STEP); index++) {
            stepPhysics(TIME_STEP);
            if (inspect && inspect(index) === false) {
                break;
            }
        }
        syncVisuals();
        updateReadouts();
    },
    counts: counts
};

async function init() {
    await loadAmmo();
    const renderer = new URLSearchParams(location.search).get('renderer') || 'auto';
    const graphics = await createApp(canvas, renderer);
    app = graphics.app;
    device = graphics.device;
    app.start();
    configurePhysics(app, TIME_STEP);
    createMaterials();
    createStage();
    wheelFriction = 1.5;
    payloadMass = 0;
    createWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    app.on('update', function (dt) {
        if (!manualMode) {
            loop.advance(dt);
        }
        syncVisuals();
        updateReadouts();
    });
    resizeCanvas();
    resizeObserver = new ResizeObserver(resizeCanvas);
    resizeObserver.observe(canvas.parentElement);
    setupControls();
    document.getElementById('status').textContent =
        (device.isWebGPU ? 'WebGPU' : 'WebGL 2') +
        ' | PlayCanvas ' + PLAYCANVAS_VERSION +
        ' | Ammo.js | Physics: 120 Hz';
    document.getElementById('controls').disabled = false;
    app.on('destroy', function () {
        resizeObserver?.disconnect();
        for (const value of Object.values(materials)) {
            destroyMaterial(value);
        }
    });
}

init().catch(reportError);
