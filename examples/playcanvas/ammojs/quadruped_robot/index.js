import * as pc from 'playcanvas';
import {
    AMMO_URLS, PLAYCANVAS_VERSION, FixedStepLoop, alignFromY, configurePhysics,
    createApp, destroyEntity, destroyMaterial, loadAmmo, material
} from '../ammo-common.js?v=20261201w';
import * as QuadrupedKinematics from './quadruped_kinematics.js?v=20261202a';
import * as QuadrupedGait from './gait_controller.js?v=20261225a';
import { QuadrupedTask } from './task_state_machine.js?v=20261223a';

const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const HIP_TORQUE_DEFAULT = 90;
const KNEE_TORQUE_DEFAULT = 70;
const HIP_TORQUE_LOW = 4;
const KNEE_TORQUE_LOW = 3;
const BODY_MASS = 6;
const UPPER_MASS = 0.6;
const LOWER_MASS = 0.4;
const FOOT_MASS = 0.2;
const FRICTION_DEFAULT = 1.5;
const FRICTION_LOW = 0.001;
const BODY_HEIGHT = 1.05;
const FOOT_RADIUS = 0.06;
const NORMAL_GAIT = { stride: 0.18, frequency: 0.50 };
const SLOW_GAIT = { stride: 0.12, frequency: 0.35 };
const STEP_HEIGHT_DEFAULT = 0.10;
const JOINT_GAIN = 2;
const JOINT_MAX_SPEED = 8;
const CONTACT_HOLD_TICKS = 4;
const SLIP_SPEED_THRESHOLD = 0.03;
const GRAVITY = -9.81;
const GROUP_BODY = 1;
const GROUP_LEG = 2;
const GROUP_FOOT = 8;
const GROUP_GROUND = 16;
const COLORS = ['#387ace', '#e89538', '#20a69a', '#d14f7f'];
// The hinges turn about -X, the X axis of the Babylon.js sample mirrored, so
// their angles, limits and motor speeds keep the signs of that sample.
const HINGE_FRAME = new pc.Quat().setFromEulerAngles(0, 180, 0);
// The Babylon.js ArcRotateCamera (alpha -PI / 5, beta PI / 2.6), mirrored.
const CAMERA_YAW = 90 - 180 / 5;
const CAMERA_ELEVATION = 90 - 180 / 2.6;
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
let scenario = 'normal';
let gait = 'stand';
const gaitGenerator = QuadrupedGait.create();
// Balance without a guide; see quadruped-balance.js.
const balance = QuadrupedBalance.create({
    geometry: QuadrupedKinematics.geometry,
    legs: QuadrupedKinematics.legs,
    masses: { upper: UPPER_MASS, lower: LOWER_MASS, foot: FOOT_MASS }
});
// Capture steps and recovery after a push; see quadruped-footsteps.js. The hips
// have no sideways axis, so the feet step forward and back only.
const footsteps = QuadrupedFootsteps.create({
    geometry: QuadrupedKinematics.geometry,
    legs: QuadrupedKinematics.legs,
    settings: { aside: false, confirm: 0.2 }
});
const pushes = QuadrupedPushes.create();
// Scenario "pushed" (N s): back during the crawl and forward during the trot.
// Without capture steps the robot falls at the first push. The steps do not
// help against a push to the side; that takes the sideways hips of the
// Babylon.js sample.
const PLANNED_PUSHES = [
    { state: 'CRAWL', time: 5.3, x: 0, z: -20 },
    { state: 'TROT', time: 5.7, x: 0, z: 20 }
];
// 'control' (no guide), 'no-steps' (the same without capture steps), 'none' (no
// guide, no control) or 'guide'.
let balanceMode = document.getElementById('balance').value;
let stride = NORMAL_GAIT.stride;
let stepHeight = STEP_HEIGHT_DEFAULT;
let gaitFrequency = NORMAL_GAIT.frequency;
let slipDistance = 0;
let payloadMass = 0;
let autoDemo = true;
let physicsTicks = 0;
// Way (m) along +Z during recoveries. It is no part of the walk.
let pushedDistance = 0;
let lastForward = 0;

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

// QuadrupedKinematics, the gait, the task and the numbers in the panel keep
// the left-handed frame of the Babylon.js sample (forward +Z, left -X).
// PlayCanvas is right-handed, so Z is mirrored where they meet the scene.
function scenePoint(point) {
    return new pc.Vec3(point.x, point.y, -point.z);
}

function leftPoint(point) {
    return new pc.Vec3(point.x, point.y, -point.z);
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
        restitution: 0,
        linearDamping: options.linearDamping ?? 0.08,
        angularDamping: options.angularDamping ?? 0.18,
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

function cylinderBetween(root, name, start, end, radius, mass, mat, options) {
    const direction = end.clone().sub(start);
    return addBody(root, Object.assign({
        name: name,
        type: 'cylinder',
        radius: radius,
        height: direction.length(),
        scale: new pc.Vec3(radius * 2, direction.length(), radius * 2),
        position: start.clone().add(end).mulScalar(0.5),
        rotation: alignFromY(direction),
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
    materials.terrain = material(device, '#408582');
    materials.ground = material(device, '#8c96a3');
    materials.body = material(device, '#48576b');
    materials.frontLeft = material(device, COLORS[0]);
    materials.frontRight = material(device, COLORS[1]);
    materials.rearLeft = material(device, COLORS[2]);
    materials.rearRight = material(device, COLORS[3]);
    materials.foot = material(device, '#f2c94c');
    materials.target = material(device, '#8b5cf6');
    materials.capture = material(device, '#facc15');
    materials.shape = material(device, '#ffffff', { wireframe: true });
    materials.grid = material(device, '#bdc9d8');
}

function createTrail(root, name, mat) {
    const dots = [];
    for (let index = 0; index < 48; index++) {
        const dot = new pc.Entity(name + '-' + index);
        dot.addComponent('render', { type: 'sphere', material: mat });
        dot.setLocalScale(0.018, 0.008, 0.018);
        dot.enabled = false;
        root.addChild(dot);
        dots.push(dot);
    }
    let cursor = 0;
    return {
        add: function (point) {
            const dot = dots[cursor++ % dots.length];
            dot.setPosition(point);
            dot._trailUsed = true;
            dot.enabled = true;
        },
        setVisible: function (visible) {
            dots.forEach(function (dot) {
                dot.enabled = visible && dot._trailUsed === true;
            });
        }
    };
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
        distance = clamp(distance * Math.exp(event.deltaY * 0.001), 2.5, 12);
        update();
    }, { passive: false });
    update();
    return {
        reset: function () {
            target.set(0, 0.6, 0);
            yaw = CAMERA_YAW;
            elevation = CAMERA_ELEVATION;
            distance = radius;
            update();
        },
        follow: function (point) {
            target.x += (point.x - target.x) * 0.05;
            target.z += (point.z - target.z) * 0.05;
            update();
        }
    };
}

function createStage() {
    app.scene.ambientLight = new pc.Color(0.48, 0.48, 0.48);
    const sun = new pc.Entity('sun');
    sun.addComponent('light', {
        type: 'directional',
        color: new pc.Color(1, 1, 1),
        intensity: 0.9,
        castShadows: true,
        shadowBias: 0.2,
        shadowDistance: 12,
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
    orbitCamera = createOrbitCamera(new pc.Vec3(0, 0.6, 0), 4.4);
}

function createQuadruped() {
    const root = new pc.Entity('quadruped-world');
    app.root.addChild(root);
    robot = {
        root: root,
        bodies: [],
        legs: [],
        jointAxes: [],
        overlays: [],
        targetMarkers: []
    };
    const chassis = boxBody(root, 'quadruped-body',
        new pc.Vec3(0.86, 0.24, 1.10),
        new pc.Vec3(0, BODY_HEIGHT, 0),
        BODY_MASS + payloadMass, materials.body, {
            friction: 0.6,
            linearDamping: 0.12,
            angularDamping: 0.35,
            group: GROUP_BODY,
            mask: GROUP_GROUND
        });
    robot.chassisBody = chassis;
    robot.bodies.push(chassis);
    const footFriction = scenario === 'low-friction'
        ? FRICTION_LOW : FRICTION_DEFAULT;
    const lowTorque = scenario === 'low-torque';
    const ground = boxBody(root, 'ground', new pc.Vec3(16, 0.5, 16),
        new pc.Vec3(0, -0.25, 0), 0, materials.ground, {
            friction: footFriction,
            group: GROUP_GROUND,
            mask: GROUP_BODY | GROUP_FOOT,
            castShadows: false
        });
    robot.ground = ground;
    robot.bodies.push(ground);
    const surfaces = new Set([ground]);
    for (const b of walkingTerrain()) {
        const tile = boxBody(root, b.name, new pc.Vec3(b.width, b.height, b.length),
            new pc.Vec3(0, b.y, -b.z), 0, materials.terrain, {
                rotation: new pc.Quat().setFromEulerAngles(-b.angle * 180 / Math.PI, 0, 0),
                group: GROUP_GROUND, mask: GROUP_BODY | GROUP_FOOT, friction: footFriction
            });
        surfaces.add(tile);
        robot.bodies.push(tile);
    }
    const grid = new pc.Entity('grid');
    root.addChild(grid);
    for (let index = -8; index <= 8; index++) {
        const lineX = new pc.Entity('grid-x-' + index);
        lineX.addComponent('render', { type: 'box', material: materials.grid });
        lineX.setLocalScale(0.008, 0.004, 16);
        lineX.setPosition(index, 0.003, 0);
        grid.addChild(lineX);
        const lineZ = new pc.Entity('grid-z-' + index);
        lineZ.addComponent('render', { type: 'box', material: materials.grid });
        lineZ.setLocalScale(16, 0.004, 0.008);
        lineZ.setPosition(0, 0.003, index);
        grid.addChild(lineZ);
    }
    const home = QuadrupedKinematics.home;
    const homePose = QuadrupedKinematics.forward(home.hip, home.knee);
    QuadrupedKinematics.legs.forEach(function (spec, index) {
        const hipLeft = new pc.Vec3(
            spec.x * QuadrupedKinematics.geometry.hipX,
            QuadrupedKinematics.geometry.hipHeight,
            spec.z * QuadrupedKinematics.geometry.hipZ);
        const hipPoint = scenePoint(hipLeft);
        const kneePoint = scenePoint(hipLeft.clone().add(homePose.knee));
        const footPoint = scenePoint(hipLeft.clone().add(homePose.foot));
        const legMaterial = [
            materials.frontLeft, materials.frontRight,
            materials.rearLeft, materials.rearRight
        ][index];
        const slug = spec.name.toLowerCase().replace(' ', '-');
        const upper = cylinderBetween(root, slug + '-upper',
            hipPoint, kneePoint, 0.055, UPPER_MASS, legMaterial, {
                group: GROUP_LEG,
                mask: 0
            });
        const lower = cylinderBetween(root, slug + '-lower',
            kneePoint, footPoint, 0.045, LOWER_MASS, legMaterial, {
                group: GROUP_LEG,
                mask: 0
            });
        robot.bodies.push(upper, lower);
        const hipLimits = [
            -(-75 - home.hip), -(35 - home.hip)
        ];
        const kneeLimits = [
            -(10 - home.knee), -(145 - home.knee)
        ];
        const hipEntity = createJoint(root, slug + '-hip',
            pc.JOINTTYPE_HINGE, hipPoint, {
                entityA: upper,
                entityB: chassis,
                rotation: HINGE_FRAME,
                properties: {
                    enableLimits: true,
                    limits: new pc.Vec2(
                        Math.min(...hipLimits), Math.max(...hipLimits)),
                    motorSpeed: 0,
                    maxMotorForce: lowTorque
                        ? HIP_TORQUE_LOW : HIP_TORQUE_DEFAULT
                }
            });
        const kneeEntity = createJoint(root, slug + '-knee',
            pc.JOINTTYPE_HINGE, kneePoint, {
                entityA: lower,
                entityB: upper,
                rotation: HINGE_FRAME,
                properties: {
                    enableLimits: true,
                    limits: new pc.Vec2(
                        Math.min(...kneeLimits), Math.max(...kneeLimits)),
                    motorSpeed: 0,
                    maxMotorForce: lowTorque
                        ? KNEE_TORQUE_LOW : KNEE_TORQUE_DEFAULT
                }
            });
        const foot = sphereBody(root, slug + '-foot', FOOT_RADIUS,
            footPoint, FOOT_MASS, materials.foot, {
                friction: footFriction,
                group: GROUP_FOOT,
                mask: GROUP_GROUND,
                linearDamping: 0.02,
                angularDamping: 0.08
            });
        createJoint(root, slug + '-foot-fixed',
            pc.JOINTTYPE_FIXED, footPoint, {
                entityA: foot,
                entityB: lower
            });
        robot.bodies.push(foot);
        const hipAxis = new pc.Entity(slug + '-hip-axis');
        hipAxis.addComponent('render', { type: 'cylinder', material: legMaterial });
        hipAxis.setLocalScale(0.014, 0.32, 0.014);
        hipAxis.setPosition(hipPoint);
        hipAxis.setEulerAngles(0, 0, 90);
        root.addChild(hipAxis);
        robot.jointAxes.push(hipAxis);
        const targetMarker = new pc.Entity(slug + '-target');
        targetMarker.addComponent('render', {
            type: 'sphere',
            material: materials.target
        });
        targetMarker.setLocalScale(0.07, 0.07, 0.07);
        targetMarker.setPosition(footPoint);
        root.addChild(targetMarker);
        robot.targetMarkers.push(targetMarker);
        const leg = {
            index: index,
            spec: spec,
            upper: upper,
            lower: lower,
            footBody: foot,
            foot: foot,
            hipMotor: {
                entity: hipEntity,
                home: home.hip,
                minAngle: -75,
                maxAngle: 35,
                torque: lowTorque ? HIP_TORQUE_LOW : HIP_TORQUE_DEFAULT,
                lastTarget: home.hip
            },
            kneeMotor: {
                entity: kneeEntity,
                home: home.knee,
                minAngle: 10,
                maxAngle: 145,
                torque: lowTorque ? KNEE_TORQUE_LOW : KNEE_TORQUE_DEFAULT,
                lastTarget: home.knee
            },
            contact: false,
            lastContactTick: -10000,
            targetMarker: targetMarker,
            targetFoot: leftPoint(footPoint),
            targetHip: home.hip,
            targetKnee: home.knee,
            phase: 0,
            contactExpected: true
        };
        foot.rigidbody.on('contact', function (result) {
            if (surfaces.has(result.other)) {
                leg.lastContactTick = physicsTicks;
            }
        });
        robot.legs.push(leg);
    });
    // Planar training rail, only for the balance mode 'guide'.
    if (balanceMode === 'guide') {
        createJoint(root, 'sagittal-guide', pc.JOINTTYPE_6DOF,
            new pc.Vec3(0, BODY_HEIGHT, 0), {
                entityA: chassis,
                entityB: ground,
                properties: {
                    linearMotionX: pc.MOTION_LOCKED,
                    linearMotionY: pc.MOTION_FREE,
                    linearMotionZ: pc.MOTION_FREE,
                    angularMotionX: pc.MOTION_FREE,
                    angularMotionY: pc.MOTION_LOCKED,
                    angularMotionZ: pc.MOTION_LOCKED
                }
            });
    }
    for (const body of robot.bodies) {
        const overlay = new pc.Entity(body.name + '-shape');
        overlay.addComponent('render', {
            type: body.collision.type,
            material: materials.shape
        });
        overlay.render.renderStyle = pc.RENDERSTYLE_WIREFRAME;
        overlay.render.castShadows = false;
        overlay.render.receiveShadows = false;
        overlay.setLocalScale(body.getLocalScale());
        root.addChild(overlay);
        robot.overlays.push({ entity: overlay, body: body });
    }
    robot.bodyMarker = new pc.Entity('body-projection');
    robot.bodyMarker.addComponent('render', {
        type: 'sphere',
        material: materials.target
    });
    robot.bodyMarker.setLocalScale(0.13, 0.13, 0.13);
    root.addChild(robot.bodyMarker);
    robot.captureMarker = new pc.Entity('capture-point');
    robot.captureMarker.addComponent('render', {
        type: 'sphere',
        material: materials.capture
    });
    robot.captureMarker.setLocalScale(0.09, 0.09, 0.09);
    robot.captureMarker.enabled = balanceMode === 'control';
    root.addChild(robot.captureMarker);
    robot.bodyTrail = createTrail(
        root, 'body-trail', materials.target);
    task = new QuadrupedTask({ enter: enterTaskState });
    task.reset(scenario);
}

// A positive angle swings a link forward, to +Z of the left-handed frame.
function getJointAngle(leg, type) {
    if (type === 'hip') {
        const direction = leftPoint(rotate(pc.Vec3.UP, leg.upper.getRotation()));
        return Math.atan2(direction.z, -direction.y) / DEG;
    }
    const upperDirection = leftPoint(rotate(pc.Vec3.UP, leg.upper.getRotation()));
    const lowerDirection = leftPoint(rotate(pc.Vec3.UP, leg.lower.getRotation()));
    const upperAngle = Math.atan2(upperDirection.z, -upperDirection.y);
    const lowerAngle = Math.atan2(lowerDirection.z, -lowerDirection.y);
    return (lowerAngle - upperAngle) / DEG;
}

function wrapDegrees(value) {
    return Math.atan2(Math.sin(value * DEG), Math.cos(value * DEG)) / DEG;
}

function setJointTarget(motor, measured, target, dt) {
    const clamped = clamp(target, motor.minAngle, motor.maxAngle);
    const feedForward = wrapDegrees(clamped - motor.lastTarget) * DEG / dt;
    motor.lastTarget = clamped;
    const error = wrapDegrees(clamped - measured) * DEG;
    motor.entity.joint.motorSpeed = -clamp(
        feedForward + JOINT_GAIN * error,
        -JOINT_MAX_SPEED, JOINT_MAX_SPEED) / DEG;
    motor.entity.joint.maxMotorForce = motor.torque;
}

// State of the body in the left-handed frame of the gait: Z is mirrored, so
// the turns about X and Y change their sign.
function bodyState() {
    const rotation = robot.chassisBody.getRotation();
    const spin = robot.chassisBody.rigidbody.angularVelocity;
    return {
        mass: BODY_MASS + payloadMass,
        x: robot.chassisBody.getPosition().x,
        rotation: { x: -rotation.x, y: -rotation.y, z: rotation.z, w: rotation.w },
        angularVelocity: { x: -spin.x, y: -spin.y, z: spin.z }
    };
}

// An impulse (N s) on the centre of the body, along the axes of the left-handed
// frame.
function pushBody(x, z) {
    robot.chassisBody.rigidbody.applyImpulse(x, 0, -z);
}

function updateFootTargets(dt) {
    const stepping = balanceMode === 'control';
    const balanced = stepping || balanceMode === 'no-steps';
    if (stepping && footsteps.state.restart) {
        gaitGenerator.rest();
        balance.rest();
    }
    const targets = gaitGenerator.update(stepping ? dt * footsteps.state.rate : dt, {
        gait: gait,
        stride: stride,
        lift: stepHeight,
        frequency: gaitFrequency,
        trotDuty: balanced
            ? balance.trotDuty(QuadrupedGait.patterns.trot, gaitFrequency) : undefined
    });
    if (balanced) {
        // The balance control steers the walk. While the robot recovers, its gait
        // stands still and the capture steps turn it back.
        const recovering = stepping && footsteps.state.recovering;
        const pattern = QuadrupedGait.patterns[gaitGenerator.state.gait];
        const body = bodyState();
        footsteps.settings.course = recovering;
        balance.settings.steer = recovering ? 0 : QuadrupedBalance.defaults.steer;
        balance.update(dt, targets, gaitGenerator.state, pattern, stride, gaitFrequency,
            Object.assign({ level: recovering ? 1 : 0 }, body));
        if (stepping) {
            footsteps.update(dt, targets, gaitGenerator.state, pattern, gaitFrequency, balance.state, {
                x: body.x,
                attitude: QuadrupedBalance.attitude(body.rotation),
                turnRate: body.angularVelocity.y,
                contacts: robot.legs.map(function (leg) { return physicsTicks - leg.lastContactTick <= 1; }),
                centre: centerOfMassMotion()
            });
        }
    }
    const geometry = QuadrupedKinematics.geometry;
    const bodyPosition = robot.chassisBody.getPosition();
    const bodyRotation = robot.chassisBody.getRotation();
    robot.legs.forEach(function (leg, index) {
        const target = targets[index];
        const relativeY = geometry.footHeight -
            geometry.hipHeight + target.lift;
        const ik = QuadrupedKinematics.inverse(target.relativeZ, relativeY);
        if (ik.reachable) {
            leg.targetHip = ik.hip;
            leg.targetKnee = ik.knee;
        }
        leg.phase = target.phase;
        leg.contactExpected = target.contactExpected;
        const hipWorld = bodyPosition.clone().add(rotate(scenePoint(new pc.Vec3(
            leg.spec.x * geometry.hipX,
            geometry.hipHeight - BODY_HEIGHT,
            leg.spec.z * geometry.hipZ)), bodyRotation));
        const targetFoot = hipWorld.clone().add(rotate(
            scenePoint(new pc.Vec3(0, relativeY, target.relativeZ)), bodyRotation));
        leg.targetFoot = leftPoint(targetFoot);
        leg.targetMarker.setPosition(targetFoot);
    });
}

function stepPhysics(dt) {
    robot.legs.forEach(function (leg) {
        leg.contact =
            physicsTicks - leg.lastContactTick <= CONTACT_HOLD_TICKS;
    });
    const position = leftPoint(robot.chassisBody.getPosition());
    const bodySpeed = robot.chassisBody.rigidbody.linearVelocity.length();
    const attitude = QuadrupedBalance.attitude(bodyState().rotation);
    if (footsteps.state.recovering) {
        pushedDistance += position.z - lastForward;
    }
    lastForward = position.z;
    task.update(dt, {
        contacts: robot.legs.filter(function (leg) {
            return leg.contact;
        }).length,
        bodySpeed: bodySpeed,
        forwardDistance: position.z - pushedDistance,
        commandedDistance: gaitGenerator.state.commandedDistance,
        slipDistance: slipDistance,
        gaitSettled: gaitGenerator.state.gait === 'stand' &&
            gaitGenerator.state.settled,
        standing: Math.abs(position.y - BODY_HEIGHT) < 0.05 &&
            bodySpeed < 0.02,
        collapsed: position.y < BODY_HEIGHT - 0.20,
        tipped: Math.max(Math.abs(attitude.pitch), Math.abs(attitude.roll)) > 0.5,
        finite: [position.x, position.y, position.z].every(Number.isFinite)
    });
    const push = pushes.impulse(dt, task, scenario === 'pushed' ? PLANNED_PUSHES : null);
    updateFootTargets(dt);
    if (push) {
        pushBody(push.x, push.z);
    }
    robot.legs.forEach(function (leg) {
        setJointTarget(leg.hipMotor, getJointAngle(leg, 'hip'),
            leg.targetHip, dt);
        setJointTarget(leg.kneeMotor, getJointAngle(leg, 'knee'),
            leg.targetKnee, dt);
        leg.upper.rigidbody.activate();
        leg.lower.rigidbody.activate();
        if (leg.contact && leg.contactExpected) {
            const velocity = leg.foot.rigidbody.linearVelocity;
            const speed = Math.hypot(velocity.x, velocity.z);
            if (speed > SLIP_SPEED_THRESHOLD) {
                slipDistance += speed * dt;
            }
        }
    });
    app.systems.rigidbody.step(dt);
    physicsTicks++;
}

function enterTaskState(state) {
    gait = state === 'CRAWL' ? 'crawl' :
        state === 'TROT' ? 'trot' : 'stand';
    document.getElementById('task-state').textContent = state;
    const select = document.getElementById('gait');
    if (select) {
        select.value = gait;
    }
}

// Centre of mass of the whole robot. The bent knees point backwards, so it
// lies about 40 mm behind the middle of the body.
function centerOfMass() {
    const parts = [[leftPoint(robot.chassisBody.getPosition()), BODY_MASS + payloadMass]];
    for (const leg of robot.legs) {
        parts.push([leftPoint(leg.upper.getPosition()), UPPER_MASS], [leftPoint(leg.lower.getPosition()), LOWER_MASS], [leftPoint(leg.foot.getPosition()), FOOT_MASS]);
    }
    const center = { x: 0, z: 0 };
    let total = 0;
    for (const [position, mass] of parts) {
        center.x += position.x * mass;
        center.z += position.z * mass;
        total += mass;
    }
    center.x /= total;
    center.z /= total;
    return center;
}

// Centre of mass seen from the middle of the body, and its velocity, along the
// axes of the left-handed frame.
function centerOfMassMotion() {
    const center = centerOfMass();
    const middle = leftPoint(robot.chassisBody.getPosition());
    const result = { x: center.x - middle.x, z: center.z - middle.z, vx: 0, vz: 0 };
    let total = 0;
    function add(body, mass) {
        const velocity = body.rigidbody.linearVelocity;
        result.vx += velocity.x * mass;
        result.vz -= velocity.z * mass;
        total += mass;
    }
    add(robot.chassisBody, BODY_MASS + payloadMass);
    for (const leg of robot.legs) {
        add(leg.upper, UPPER_MASS);
        add(leg.lower, LOWER_MASS);
        add(leg.foot, FOOT_MASS);
    }
    result.vx /= total;
    result.vz /= total;
    return result;
}

function supportMargin() {
    const feet = robot.legs.filter(function (leg) {
        return leg.contact;
    }).map(function (leg) {
        const point = leftPoint(leg.foot.getPosition());
        return { x: point.x, z: point.z };
    });
    if (feet.length < 2) {
        return NaN;
    }
    const body = centerOfMass();
    if (feet.length === 2) {
        const edgeX = feet[1].x - feet[0].x;
        const edgeZ = feet[1].z - feet[0].z;
        const cross = edgeX * (body.z - feet[0].z) -
            edgeZ * (body.x - feet[0].x);
        return -Math.abs(cross) / Math.max(0.01, Math.hypot(edgeX, edgeZ));
    }
    const center = feet.reduce(function (value, foot) {
        value.x += foot.x / feet.length;
        value.z += foot.z / feet.length;
        return value;
    }, { x: 0, z: 0 });
    feet.sort(function (a, b) {
        return Math.atan2(a.z - center.z, a.x - center.x) -
            Math.atan2(b.z - center.z, b.x - center.x);
    });
    let margin = Infinity;
    feet.forEach(function (a, index) {
        const b = feet[(index + 1) % feet.length];
        const edgeX = b.x - a.x;
        const edgeZ = b.z - a.z;
        const cross = edgeX * (body.z - a.z) -
            edgeZ * (body.x - a.x);
        margin = Math.min(margin, cross /
            Math.max(0.01, Math.hypot(edgeX, edgeZ)));
    });
    return margin;
}

function syncVisuals() {
    robot.overlays.forEach(function (overlay) {
        overlay.entity.setPosition(overlay.body.getPosition());
        overlay.entity.setRotation(overlay.body.getRotation());
    });
    robot.legs.forEach(function (leg) {
        const hip = scenePoint(new pc.Vec3(
            leg.spec.x * QuadrupedKinematics.geometry.hipX,
            QuadrupedKinematics.geometry.hipHeight - BODY_HEIGHT,
            leg.spec.z * QuadrupedKinematics.geometry.hipZ));
        robot.jointAxes[leg.index].setPosition(
            robot.chassisBody.getPosition().clone().add(
                rotate(hip, robot.chassisBody.getRotation())));
    });
    const body = robot.chassisBody.getPosition();
    const center = centerOfMass();
    robot.bodyMarker.setPosition(center.x, 0.03, -center.z);
    robot.captureMarker.setPosition(body.x + footsteps.state.capture.x, 0.03,
        body.z - footsteps.state.capture.z);
    if (document.getElementById('trail').checked && physicsTicks % 12 === 0) {
        robot.bodyTrail.add(new pc.Vec3(body.x, 0.03, body.z));
    }
    orbitCamera.follow(body);
}

function updateReadouts() {
    const body = leftPoint(robot.chassisBody.getPosition());
    const euler = robot.chassisBody.getEulerAngles();
    const contacts = robot.legs.filter(function (leg) {
        return leg.contact;
    }).length;
    document.getElementById('body-pose').textContent =
        [body.x, body.y, body.z].map(function (value) {
            return value.toFixed(2);
        }).join(' / ') + ' m';
    // Mirrored, a turn about X changes sign and a turn about Z does not.
    document.getElementById('body-angles').textContent =
        (-euler.x).toFixed(1) + ' / ' + euler.z.toFixed(1) + ' deg';
    const attitude = QuadrupedBalance.attitude(bodyState().rotation);
    document.getElementById('body-course').textContent =
        (attitude.yaw / DEG).toFixed(1) + ' deg / ' + (body.x * 1000).toFixed(0) + ' mm';
    document.getElementById('body-speed').textContent =
        robot.chassisBody.rigidbody.linearVelocity.length().toFixed(2) + ' m/s';
    document.getElementById('contact-count').textContent =
        contacts + ' / 4';
    const margin = supportMargin();
    document.getElementById('support-margin').textContent =
        Number.isFinite(margin) ? (margin * 1000).toFixed(0) + ' mm' : '--';
    const steps = footsteps.state;
    const stepping = balanceMode === 'control';
    document.getElementById('capture-error').textContent = stepping
        ? (steps.error.x * 1000).toFixed(0) + ' / ' + (steps.error.z * 1000).toFixed(0) + ' mm' : '--';
    document.getElementById('recovery').textContent = stepping
        ? (steps.recovering ? 'STEPPING / ' : 'calm / ') + steps.recoveries : '--';
    document.getElementById('foot-slip').textContent =
        (slipDistance * 1000).toFixed(0) + ' mm';
    document.getElementById('payload-value').textContent =
        payloadMass.toFixed(1) + ' kg';
    document.getElementById('hip-torque-value').textContent =
        robot.legs[0].hipMotor.torque.toFixed(0) + ' N m';
    document.getElementById('knee-torque-value').textContent =
        robot.legs[0].kneeMotor.torque.toFixed(0) + ' N m';
    document.getElementById('gait-phase').textContent =
        ((gaitGenerator.state.cycle * 360) % 360).toFixed(0) + ' deg';
    robot.legs.forEach(function (leg) {
        document.getElementById('leg-' + leg.index + '-phase').textContent =
            (leg.phase * 100).toFixed(0) + ' % / ' +
            (leg.contactExpected ? 'stance' : 'swing');
        document.getElementById('leg-' + leg.index + '-contact').textContent =
            leg.contact ? 'STANCE' :
                leg.contactExpected ? 'NO CONTACT' : 'SWING';
        document.getElementById('leg-' + leg.index + '-angles').textContent =
            getJointAngle(leg, 'hip').toFixed(1) + ' / ' +
            getJointAngle(leg, 'knee').toFixed(1) + ' deg';
    });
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
    document.getElementById('gait').disabled = enabled;
    if (enabled) {
        task.start();
        enterTaskState(task.active ? task.state : 'STOP');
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
    gait = 'stand';
    gaitGenerator.reset();
    balance.reset();
    footsteps.reset();
    pushes.reset();
    balanceMode = document.getElementById('balance').value;
    const defaults = ['normal', 'pushed'].includes(scenario) ? NORMAL_GAIT : SLOW_GAIT;
    stride = defaults.stride;
    stepHeight = STEP_HEIGHT_DEFAULT;
    gaitFrequency = defaults.frequency;
    payloadMass = scenario === 'payload' ? 4 : 0;
    slipDistance = 0;
    physicsTicks = 0;
    pushedDistance = 0;
    lastForward = 0;
    loop?.reset();
    createQuadruped();
    syncControls();
    syncVisuals();
    updateReadouts();
    orbitCamera.reset();
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('gait').value = gait;
    document.getElementById('gravity').checked = true;
    app.systems.rigidbody.gravity.set(0, GRAVITY, 0);
    document.getElementById('axes').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('targets').checked = true;
    document.getElementById('trail').checked = true;
    document.getElementById('stride').value = stride;
    document.getElementById('stride-value').textContent =
        (stride * 1000).toFixed(0) + ' mm';
    document.getElementById('step-height').value = stepHeight;
    document.getElementById('step-height-value').textContent =
        (stepHeight * 1000).toFixed(0) + ' mm';
    document.getElementById('gait-frequency').value = gaitFrequency;
    document.getElementById('gait-frequency-value').textContent =
        gaitFrequency.toFixed(2) + ' Hz';
    document.getElementById('payload').value = payloadMass;
    document.getElementById('hip-torque').value =
        robot.legs[0].hipMotor.torque;
    document.getElementById('knee-torque').value =
        robot.legs[0].kneeMotor.torque;
    setDemo(true);
    setPhysicsShapes(true);
    robot.targetMarkers.forEach(function (marker) { marker.enabled = true; });
    robot.jointAxes.forEach(function (axis) { axis.enabled = true; });
}

function setupControls() {
    document.getElementById('terrain').addEventListener('change', resetSimulation);
    document.getElementById('balance').addEventListener('change', resetSimulation);
    const container = document.getElementById('legs');
    robot.legs.forEach(function (leg) {
        const section = document.createElement('section');
        section.className = 'leg';
        section.innerHTML =
            '<h2 style="color:' + COLORS[leg.index] + '">' +
            leg.spec.name + '</h2>' +
            '<div class="metric"><span>Phase / mode</span><output id="leg-' +
            leg.index + '-phase"></output></div>' +
            '<div class="metric"><span>Hip / knee</span><output id="leg-' +
            leg.index + '-angles"></output></div>' +
            '<div class="metric"><strong>Contact</strong><output id="leg-' +
            leg.index + '-contact"></output></div>';
        container.appendChild(section);
    });
    QuadrupedPushes.setup(pushes);
    document.getElementById('gait').addEventListener('change', function (event) {
        gait = event.target.value;
    });
    document.getElementById('stride').addEventListener('input', function (event) {
        stride = Number(event.target.value);
        document.getElementById('stride-value').textContent =
            (stride * 1000).toFixed(0) + ' mm';
    });
    document.getElementById('step-height').addEventListener('input', function (event) {
        stepHeight = Number(event.target.value);
        document.getElementById('step-height-value').textContent =
            (stepHeight * 1000).toFixed(0) + ' mm';
    });
    document.getElementById('gait-frequency').addEventListener('input', function (event) {
        gaitFrequency = Number(event.target.value);
        document.getElementById('gait-frequency-value').textContent =
            gaitFrequency.toFixed(2) + ' Hz';
    });
    document.getElementById('payload').addEventListener('input', function (event) {
        payloadMass = Number(event.target.value);
        robot.chassisBody.rigidbody.mass = BODY_MASS + payloadMass;
    });
    for (const type of ['hip', 'knee']) {
        document.getElementById(type + '-torque')
            .addEventListener('input', function (event) {
                const torque = Number(event.target.value);
                robot.legs.forEach(function (leg) {
                    const motor = type === 'hip'
                        ? leg.hipMotor : leg.kneeMotor;
                    motor.torque = torque;
                    motor.entity.joint.maxMotorForce = torque;
                });
                document.getElementById(type + '-torque-value').textContent =
                    torque.toFixed(0) + ' N m';
            });
    }
    document.getElementById('gravity').addEventListener('change', function (event) {
        app.systems.rigidbody.gravity.set(0, event.target.checked ? GRAVITY : 0, 0);
    });
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
    });
    document.getElementById('axes').addEventListener('change', function (event) {
        robot.jointAxes.forEach(function (axis) {
            axis.enabled = event.target.checked;
        });
    });
    document.getElementById('shapes').addEventListener('change', function (event) {
        setPhysicsShapes(event.target.checked);
    });
    document.getElementById('targets').addEventListener('change', function (event) {
        robot.targetMarkers.forEach(function (marker) {
            marker.enabled = event.target.checked;
        });
    });
    document.getElementById('trail').addEventListener('change', function (event) {
        robot.bodyTrail.setVisible(event.target.checked);
    });
    document.getElementById('scenario').addEventListener('change', function (event) {
        scenario = event.target.value;
        resetSimulation();
    });
    document.getElementById('reset').addEventListener('click', resetSimulation);
    document.getElementById('start-task').addEventListener('click', function () {
        setDemo(true);
        task.start();
    });
    document.getElementById('pause-task').addEventListener('click', function () {
        setDemo(false);
        gait = 'stand';
        document.getElementById('gait').value = gait;
    });
    document.getElementById('step-task').addEventListener(
        'click', function () { task.step(); });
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
    BODY_HEIGHT: BODY_HEIGHT,
    AMMO_URLS: AMMO_URLS,
    PLAYCANVAS_VERSION: PLAYCANVAS_VERSION,
    QuadrupedKinematics: QuadrupedKinematics,
    gaitGenerator: gaitGenerator,
    balance: balance,
    footsteps: footsteps,
    pushes: pushes,
    get balanceMode() { return balanceMode; },
    get app() { return app; },
    get robot() { return robot; },
    get task() { return task; },
    get device() { return device; },
    get slipDistance() { return slipDistance; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get gait() { return gait; },
    set gait(value) { gait = value; },
    getJointAngle: getJointAngle,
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
    const solver = app.systems.rigidbody.dynamicsWorld.getSolverInfo();
    solver?.set_m_numIterations?.(150);
    createMaterials();
    createStage();
    createQuadruped();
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
        ' | Ammo.js | Physics: 240 Hz';
    document.getElementById('controls').disabled = false;
    app.on('destroy', function () {
        resizeObserver?.disconnect();
        for (const value of Object.values(materials)) {
            destroyMaterial(value);
        }
    });
}

init().catch(reportError);
