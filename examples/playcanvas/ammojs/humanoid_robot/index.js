import * as pc from 'playcanvas';
import {
    AMMO_URLS, PLAYCANVAS_VERSION, FixedStepLoop, configurePhysics,
    createApp, destroyEntity, destroyMaterial, loadAmmo, material
} from '../ammo-common.js?v=20261201w';
import {
    HIP_TO_ANKLE, LINK_LENGTH, SHIFT_SECONDS, STEP_COUNT, SWING_SECONDS,
    WalkingTask, legAngles
} from './walking_task.js?v=20261223c';

const DT = 1 / 240;
const DEG = Math.PI / 180;
const ANKLE_HEIGHT = 0.045;
const HIP_HEIGHT = HIP_TO_ANKLE + ANKLE_HEIGHT;
const TORSO_HEIGHT = HIP_HEIGHT + 0.22;
const SOLE_LENGTH = 0.40;
const SOLE_WIDTH = 0.15;
// Distance of a hip from the middle of the torso.
const HIP_SIDE = 0.135;
const JOINT_HUB_DIAMETER = 0.105;
const JOINT_HUB_LENGTH = 0.18;
const JOINT_GAIN = 3;
// Scenarios without the planar guide.
const UNGUIDED = ['free-walk', 'pushed-walk', 'locked-roll', 'free'];
// The walk without the guide has roll joints in the hips and ankles. A bracket
// between the two axes joins them; its mass (kg) comes out of the thigh or the
// shin. Range (rad) and torque (N m) of the roll joints.
const BRACKET_SIZE = 0.09;
const BRACKET_MASS = 0.15;
// The brackets are light compared with what they carry, and the joints of
// Bullet yield then. This factor stands in for the reflected inertia of the
// geared drives, and the walk without the guide takes more solver iterations.
const BRACKET_INERTIA_SCALE = 40;
const SOLVER_ITERATIONS = 48;
const FREE_WALK_ITERATIONS = 200;
const ROLL_LIMITS = [-0.5, 0.5];
const HIP_ROLL_TORQUE = 90;
const ANKLE_ROLL_TORQUE = 65;
const MASSES = { torso: 5, hip: BRACKET_MASS, thigh: 0.75, shin: 0.5, ankle: BRACKET_MASS, sole: 0.55 };
const GRAVITY = -9.81;
const CONTACT_OFFSET = 0.002;
const GROUP_TORSO = 1;
const GROUP_LEG = 2;
const GROUP_FOOT = 4;
const GROUP_GROUND = 8;
// Every hinge and link turns about -X, the X axis of the left-handed
// Babylon.js sample mirrored, so joint angles keep the signs of that sample.
const HINGE_AXIS = new pc.Vec3(-1, 0, 0);
const HINGE_FRAME = new pc.Quat().setFromEulerAngles(0, 180, 0);
// The roll joints turn about +Z, which is the same turn in both frames.
const ROLL_FRAME = new pc.Quat().setFromEulerAngles(0, -90, 0);
// The Babylon.js ArcRotateCamera (alpha 0.34, beta 1.33), mirrored.
const CAMERA_YAW = 90 + 0.34 / DEG;
const CAMERA_ELEVATION = 90 - 1.33 / DEG;
const materials = {};
const canvas = document.getElementById('c');
const element = function (id) { return document.getElementById(id); };
let app;
let device;
let camera;
let orbitCamera;
let robot;
let torso;
let legs;
let task;
let loop;
let manualMode = false;
let resizeObserver;
let scenario = 'free-walk';
// Balance control of the walk without the guide, null in the other scenarios.
let balance = null;
let paused = false;
let ticks = 0;
let slip = 0;
let speed = 0;

function reportError(error) {
    console.error(error);
    element('error').textContent = 'Simulation error: ' + error.message;
    element('error').hidden = false;
    element('controls').disabled = true;
    loop?.stop();
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

function rotate(vector, rotation) {
    return rotation.clone().transformVector(vector.clone());
}

// The walking task, the leg angles and the numbers in the panel keep the
// left-handed frame of the Babylon.js sample, where the robot walks to +Z.
// PlayCanvas is right-handed, so Z is mirrored where they meet the scene.
function scenePoint(point) {
    return new pc.Vec3(point.x, point.y, -point.z);
}

function leftPoint(point) {
    return new pc.Vec3(point.x, point.y, -point.z);
}

// Mirrored, a turn about X or Y changes sign.
function leftRotation(rotation) {
    return { x: -rotation.x, y: -rotation.y, z: rotation.z, w: rotation.w };
}

function addBody(root, options) {
    const entity = new pc.Entity(options.name);
    entity.setPosition(options.position);
    if (options.rotation) {
        entity.setRotation(options.rotation);
    }
    entity.setLocalScale(options.scale);
    entity.addComponent('render', {
        type: 'box',
        material: options.material
    });
    entity.addComponent('collision', {
        type: 'box',
        halfExtents: options.size.clone().mulScalar(0.5)
    });
    entity.addComponent('rigidbody', {
        type: options.mass > 0 ? 'dynamic' : 'static',
        mass: options.mass,
        friction: options.friction ?? 0.9,
        restitution: 0,
        linearDamping: options.linearDamping ?? 0,
        angularDamping: options.angularDamping ?? 0,
        group: options.group,
        mask: options.mask
    });
    entity.render.castShadows = options.castShadows ?? true;
    entity.render.receiveShadows = options.receiveShadows ?? true;
    root.addChild(entity);
    return entity;
}

function boxBody(root, name, size, position, rotation, mass, mat, options) {
    return addBody(root, Object.assign({
        name: name,
        size: size,
        scale: size,
        position: position,
        rotation: rotation,
        mass: mass,
        material: mat
    }, options));
}

function createJoint(root, name, pivot, entityA, entityB, options) {
    const entity = new pc.Entity(name);
    entity.setPosition(pivot);
    if (options.rotation) {
        entity.setRotation(options.rotation);
    }
    root.addChild(entity);
    entity.addComponent('joint', Object.assign({
        type: options.type || pc.JOINTTYPE_HINGE,
        entityA: entityA,
        entityB: entityB,
        enableCollision: false
    }, options.properties || {}));
    return entity;
}

function createMaterials() {
    materials.floor = material(device, '#8c96a3');
    materials.shell = material(device, '#294258');
    materials.trim = material(device, '#e6eff4');
    materials.left = material(device, '#327ca0');
    materials.right = material(device, '#dc8550');
    materials.support = material(device, '#27836f');
    materials.com = material(device, '#ac287b');
    materials.capture = material(device, '#f2b500');
    materials.interval = material(device, '#167856');
    // Keep the floor diagnostics visible through the soles and legs: they are
    // drawn after the opaque meshes and without a depth test.
    for (const mark of [materials.interval, materials.com, materials.capture]) {
        mark.depthTest = false;
        mark.blendType = pc.BLEND_NORMAL;
        mark.update();
    }
    materials.grid = material(device, '#a3b1c2');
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
        elevation = clamp(elevation + (event.clientY - y) * 0.2, -5, 70);
        x = event.clientX;
        y = event.clientY;
        update();
    });
    canvas.addEventListener('pointerup', function () { dragging = false; });
    canvas.addEventListener('pointercancel', function () { dragging = false; });
    canvas.addEventListener('wheel', function (event) {
        event.preventDefault();
        distance = clamp(distance * Math.exp(event.deltaY * 0.001), 1.8, 7);
        update();
    }, { passive: false });
    update();
    return {
        reset: function () {
            target.set(0, 0.72, -0.35);
            yaw = CAMERA_YAW;
            elevation = CAMERA_ELEVATION;
            distance = radius;
            update();
        },
        target: target,
        update: update
    };
}

function createStage() {
    app.scene.ambientLight = new pc.Color(0.46, 0.50, 0.54);
    const sun = new pc.Entity('sun');
    sun.addComponent('light', {
        type: 'directional',
        color: new pc.Color(1, 0.98, 0.92),
        intensity: 0.72,
        castShadows: true,
        shadowBias: 0.18,
        shadowDistance: 8,
        shadowResolution: 1024
    });
    sun.setEulerAngles(45, 35, 0);
    app.root.addChild(sun);
    camera = new pc.Entity('camera');
    camera.addComponent('camera', {
        clearColor: new pc.Color(0.93, 0.95, 0.97, 1),
        farClip: 100
    });
    app.root.addChild(camera);
    orbitCamera = createOrbitCamera(new pc.Vec3(0, 0.72, -0.35), 3.2);
}

// Gives a bracket the inertia of its box times BRACKET_INERTIA_SCALE.
function scaleBracketInertia(bracket) {
    const moment = BRACKET_INERTIA_SCALE * BRACKET_MASS * BRACKET_SIZE ** 2 / 6;
    const inertia = new Ammo.btVector3(moment, moment, moment);
    const native = bracket.rigidbody.body;
    native.setMassProps(BRACKET_MASS, inertia);
    native.updateInertiaTensor();
    Ammo.destroy(inertia);
}

function createCover(root, name, size, offset, mat, source) {
    const entity = new pc.Entity(name);
    entity.addComponent('render', { type: 'box', material: mat });
    entity.setLocalScale(size);
    root.addChild(entity);
    source.push({
        entity: entity,
        parent: torso,
        offset: scenePoint(new pc.Vec3(...offset))
    });
}

function createJointHub(root, name, parent, pivot, roll) {
    const entity = new pc.Entity(name);
    entity.addComponent('render', {
        type: 'cylinder',
        material: materials.shell
    });
    entity.setLocalScale(
        JOINT_HUB_DIAMETER, JOINT_HUB_LENGTH, JOINT_HUB_DIAMETER);
    entity.setLocalEulerAngles(roll ? 90 : 0, 0, roll ? 0 : 90);
    root.addChild(entity);
    return {
        entity: entity,
        parent: parent,
        pivotLocal: parent.getRotation().clone().invert().transformVector(
            pivot.clone().sub(parent.getPosition()))
    };
}

function createLeg(root, name, x, legMaterial) {
    const home = legAngles(0, 0);
    const hip = new pc.Vec3(x, HIP_HEIGHT, 0);
    const joints = [];
    const lowFriction = scenario === 'low-friction';

    function link(part, parent, top, angle, width, mass) {
        const rotation = new pc.Quat().setFromAxisAngle(
            HINGE_AXIS, angle / DEG);
        const offset = rotate(new pc.Vec3(0, -LINK_LENGTH, 0), rotation);
        const entity = boxBody(root, name + part,
            new pc.Vec3(width, LINK_LENGTH, width),
            top.clone().add(offset.clone().mulScalar(0.5)),
            rotation, mass, legMaterial, {
                friction: 0.9,
                group: GROUP_LEG,
                mask: 0
            });
        robot.bodies.push({ entity: entity, mass: mass });
        return { entity: entity, end: top.clone().add(offset) };
    }

    function bracket(part, position) {
        const entity = boxBody(root, name + part,
            new pc.Vec3(BRACKET_SIZE, BRACKET_SIZE, BRACKET_SIZE),
            position.clone(), new pc.Quat(), BRACKET_MASS, legMaterial, {
                friction: 0.9,
                group: GROUP_LEG,
                mask: 0
            });
        scaleBracketInertia(entity);
        robot.bodies.push({ entity: entity, mass: BRACKET_MASS });
        return { entity: entity };
    }

    function joint(kind, child, parent, pivot, homeAngle, limits, torque, roll = false) {
        const minimum = (limits[0] - homeAngle) / DEG;
        const maximum = (limits[1] - homeAngle) / DEG;
        const entity = createJoint(
            root, child.entity.name + '-joint', pivot,
            child.entity, parent, {
                rotation: roll ? ROLL_FRAME : HINGE_FRAME,
                properties: {
                    enableLimits: true,
                    limits: new pc.Vec2(
                        Math.min(minimum, maximum),
                        Math.max(minimum, maximum)),
                    motorSpeed: 0,
                    maxMotorForce: scenario === 'low-torque' ? 1 : torque
                }
            });
        const hub = createJointHub(
            root, child.entity.name + '-joint-hub',
            child.entity, pivot, roll);
        joints.push({
            kind: kind,
            torque: scenario === 'low-torque' ? 1 : torque,
            entity: entity,
            home: homeAngle,
            previous: homeAngle,
            child: child.entity,
            hub: hub
        });
    }

    let hipParent = torso;
    if (balance) {
        const hipBracket = bracket(' hip bracket', hip);
        joint('hipRoll', hipBracket, torso, hip, 0, ROLL_LIMITS, HIP_ROLL_TORQUE, true);
        hipParent = hipBracket.entity;
    }
    const thigh = link(' thigh', hipParent, hip, home[0], 0.115,
        balance ? MASSES.thigh : 0.9);
    joint('hip', thigh, hipParent, hip, home[0], [-1.55, 0.8], 90);
    const shin = link(
        ' shin', thigh.entity, thigh.end, home[0] + home[1], 0.095,
        balance ? MASSES.shin : 0.65);
    joint('knee', shin, thigh.entity, thigh.end, home[1], [0, 2.5], 80);
    const sole = boxBody(root, name + ' sole',
        new pc.Vec3(SOLE_WIDTH, 2 * ANKLE_HEIGHT, SOLE_LENGTH),
        shin.end, new pc.Quat(), 0.55, legMaterial, {
            friction: lowFriction ? 0.003 : 1.5,
            group: GROUP_FOOT,
            mask: GROUP_GROUND
        });
    robot.bodies.push({ entity: sole, mass: 0.55 });
    if (balance) {
        const ankleBracket = bracket(' ankle bracket', shin.end);
        joint('ankle', ankleBracket, shin.entity, shin.end,
            home[2], [-1.55, 1.2], 65);
        joint('ankleRoll', { entity: sole }, ankleBracket.entity, shin.end,
            0, ROLL_LIMITS, ANKLE_ROLL_TORQUE, true);
    } else {
        joint('ankle', { entity: sole }, shin.entity, shin.end,
            home[2], [-1.55, 1.2], 65);
    }
    const result = {
        name: name,
        foot: sole,
        material: legMaterial,
        contact: false,
        lastContact: -100,
        joints: joints
    };
    sole.rigidbody.on('contact', function (contact) {
        if (contact.other === robot.floor) {
            result.lastContact = ticks;
        }
    });
    return result;
}

function createWorld() {
    balance = ['free-walk', 'pushed-walk'].includes(scenario) ? HumanoidBalance.create({
        hipToAnkle: HIP_TO_ANKLE, link: LINK_LENGTH, hipSide: HIP_SIDE, sole: { x: SOLE_WIDTH / 2, z: SOLE_LENGTH / 2 },
        ankleHeight: ANKLE_HEIGHT, torsoHeight: TORSO_HEIGHT, masses: MASSES
    }, { steps: STEP_COUNT, swing: SWING_SECONDS, shift: SHIFT_SECONDS },
    scenario === 'pushed-walk' ? { pushes: HumanoidBalance.pushedWalk } : {}) : null;
    HumanoidBalance.setupPushes(balance);
    const solver = app.systems.rigidbody.dynamicsWorld.getSolverInfo();
    solver?.set_m_numIterations?.(balance ? FREE_WALK_ITERATIONS : SOLVER_ITERATIONS);
    const root = new pc.Entity('humanoid-world');
    app.root.addChild(root);
    robot = {
        root: root,
        bodies: [],
        covers: [],
        floor: null,
        comMarker: null,
        captureMarker: null,
        supportBar: null
    };
    const floorFriction = scenario === 'low-friction' ? 0.003 : 1.5;
    const floor = boxBody(root, 'floor', new pc.Vec3(8, 0.2, 10),
        new pc.Vec3(0, -0.1, 0), new pc.Quat(), 0, materials.floor, {
            friction: floorFriction,
            group: GROUP_GROUND,
            mask: GROUP_TORSO | GROUP_FOOT,
            castShadows: false
        });
    robot.floor = floor;
    const grid = new pc.Entity('half-meter-grid');
    root.addChild(grid);
    for (let index = -8; index <= 8; index++) {
        const xLine = new pc.Entity('grid-x-' + index);
        xLine.addComponent('render', { type: 'box', material: materials.grid });
        xLine.setLocalScale(6, 0.004, 0.008);
        xLine.setPosition(0, 0.003, index * 0.5);
        grid.addChild(xLine);
        const zLine = new pc.Entity('grid-z-' + index);
        zLine.addComponent('render', { type: 'box', material: materials.grid });
        zLine.setLocalScale(0.008, 0.004, 8);
        zLine.setPosition(index * 0.5, 0.003, 0);
        grid.addChild(zLine);
    }
    torso = boxBody(root, 'torso', new pc.Vec3(0.43, 0.48, 0.23),
        new pc.Vec3(0, TORSO_HEIGHT, 0), new pc.Quat(),
        5, materials.shell, {
            friction: 0.9,
            group: GROUP_TORSO,
            mask: GROUP_GROUND
        });
    robot.torso = torso;
    robot.bodies.push({ entity: torso, mass: 5 });
    createCover(root, 'head', new pc.Vec3(0.24, 0.20, 0.22),
        [0, 0.36, 0], materials.trim, robot.covers);
    createCover(root, 'visor', new pc.Vec3(0.20, 0.075, 0.03),
        [0, 0.37, 0.109], materials.shell, robot.covers);
    createCover(root, 'left-arm', new pc.Vec3(0.105, 0.35, 0.13),
        [-0.28, 0.015, 0], materials.trim, robot.covers);
    createCover(root, 'right-arm', new pc.Vec3(0.105, 0.35, 0.13),
        [0.28, 0.015, 0], materials.trim, robot.covers);
    if (!UNGUIDED.includes(scenario)) {
        createJoint(root, 'sagittal-guide',
            new pc.Vec3(0, TORSO_HEIGHT, 0), torso, floor, {
                type: pc.JOINTTYPE_6DOF,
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
    legs = [
        createLeg(root, 'Left', -HIP_SIDE, materials.left),
        createLeg(root, 'Right', HIP_SIDE, materials.right)
    ];
    robot.legs = legs;
    robot.comMarker = new pc.Entity('projected-center-of-mass');
    robot.comMarker.addComponent('render', {
        type: 'sphere',
        material: materials.com
    });
    robot.comMarker.setLocalScale(0.058, 0.058, 0.058);
    root.addChild(robot.comMarker);
    robot.captureMarker = new pc.Entity('capture-point');
    robot.captureMarker.addComponent('render', {
        type: 'sphere',
        material: materials.capture
    });
    robot.captureMarker.setLocalScale(0.044, 0.044, 0.044);
    root.addChild(robot.captureMarker);
    robot.supportBar = new pc.Entity('support-interval');
    robot.supportBar.addComponent('render', {
        type: 'box',
        material: materials.interval
    });
    robot.supportBar.setLocalScale(0.032, 0.012, 1);
    root.addChild(robot.supportBar);
    ticks = 0;
    slip = 0;
    speed = 0;
    paused = false;
    task = new WalkingTask(scenario, TORSO_HEIGHT);
    if (balance) {
        task.leanSeconds = balance.settings.leanSeconds;
    }
    setupBalanceTrial(task, scenario === 'free');
}

function control(dt) {
    for (const leg of legs) {
        leg.contact = ticks - leg.lastContact <= 3;
        if (leg.contact) {
            const velocity = leg.foot.rigidbody.linearVelocity;
            // Only a robot without the guide can slip sideways.
            const sliding = UNGUIDED.includes(scenario)
                ? Math.hypot(velocity.x, velocity.z) : Math.abs(velocity.z);
            if (sliding > 0.035) {
                slip += sliding * dt;
            }
        }
    }
    speed = torso.rigidbody.linearVelocity.length();
    const pose = leftPoint(torso.getPosition());
    // Mirrored, a turn about X changes sign.
    const eulerX = -torso.getEulerAngles().x;
    const pitch = Math.atan2(
        Math.sin(eulerX * DEG), Math.cos(eulerX * DEG));
    if (scenario === 'free') {
        balanceStep(task, dt, pose, torso.getEulerAngles().z * DEG, impulse => {
            torso.rigidbody.applyImpulse(impulse, 0, 0);
        });
    } else {
        if (UNGUIDED.includes(scenario)) {
            task.tilt = HumanoidBalance.attitude(leftRotation(torso.getRotation())).roll;
        }
        task.update(dt, legs, { position: pose, pitch: pitch }, speed, slip);
    }
    if (balance) {
        driveFreeWalk(dt);
        ticks++;
        return;
    }
    const pitchRate = -torso.rigidbody.angularVelocity.x;
    legs.forEach(function (leg, legIndex) {
        const target = task.targets[legIndex];
        const angles = legAngles(target.z, target.lift);
        leg.joints.forEach(function (motor, jointIndex) {
            const constraint = motor.entity.joint.constraint;
            const measured = constraint
                ? motor.home + constraint.getHingeAngle()
                : motor.home;
            let rate = (angles[jointIndex] - motor.previous) / dt +
                JOINT_GAIN * (angles[jointIndex] - measured);
            if (jointIndex === 2 && leg.contact) {
                rate += 3 * pitch + 0.7 * pitchRate;
            }
            motor.previous = angles[jointIndex];
            motor.entity.joint.motorSpeed =
                clamp(rate, -8, 8) / DEG;
            motor.entity.joint.maxMotorForce =
                scenario === 'low-torque'
                    ? 1 : [90, 80, 65][jointIndex];
        });
    });
    ticks++;
}

// Joint speeds of the walk without the guide.
function driveFreeWalk(dt) {
    const push = balance.impulse(dt, task);
    if (push) {
        torso.rigidbody.applyImpulse(push.x, 0, -push.z);
    }
    const spin = torso.rigidbody.angularVelocity;
    const levels = balance.update(dt, task, {
        bodies: robot.bodies.map(function (body) {
            return {
                mass: body.mass,
                position: leftPoint(body.entity.getPosition()),
                velocity: leftPoint(body.entity.rigidbody.linearVelocity)
            };
        }),
        feet: legs.map(function (leg) {
            return { position: leftPoint(leg.foot.getPosition()), contact: leg.contact };
        }),
        rotation: leftRotation(torso.getRotation()),
        spin: { x: -spin.x, y: -spin.y, z: spin.z }
    });
    legs.forEach(function (leg, legIndex) {
        const joints = balance.joints(legIndex, dt, levels, leg.contact, legAngles);
        leg.joints.forEach(function (motor) {
            const joint = joints[motor.kind];
            const constraint = motor.entity.joint.constraint;
            const measured = constraint
                ? motor.home + constraint.getHingeAngle()
                : motor.home;
            const rate = joint.speed + JOINT_GAIN * (joint.angle - measured);
            motor.entity.joint.motorSpeed = clamp(rate, -8, 8) / DEG;
            motor.entity.joint.maxMotorForce = motor.torque;
        });
    });
}

function stepPhysics(dt) {
    control(dt);
    app.systems.rigidbody.step(dt);
}

function syncVisuals() {
    const torsoPosition = torso.getPosition();
    const torsoRotation = torso.getRotation();
    robot.covers.forEach(function (cover) {
        cover.entity.setPosition(
            torsoPosition.clone().add(rotate(cover.offset, torsoRotation)));
        cover.entity.setRotation(torsoRotation);
    });
    legs.forEach(function (leg) {
        leg.joints.forEach(function (joint) {
            const hub = joint.hub;
            const position = hub.parent.getPosition().clone().add(
                rotate(hub.pivotLocal, hub.parent.getRotation()));
            hub.entity.setPosition(position);
        });
    });
    let mass = 0;
    let x = 0;
    let z = 0;
    robot.bodies.forEach(function (body) {
        const point = body.entity.getPosition();
        mass += body.mass;
        x += body.mass * point.x;
        z += body.mass * point.z;
    });
    robot.comMarker.setPosition(x / mass, 0.032, z / mass);
    robot.captureMarker.enabled = Boolean(balance) && task.phase !== 'Failed';
    if (balance) {
        robot.captureMarker.setPosition(balance.state.capture.x, 0.036, -balance.state.capture.z);
    }
    let back = Infinity;
    let front = -Infinity;
    legs.forEach(function (leg) {
        leg.foot.render.material = leg.contact
            ? materials.support : leg.material;
        if (!leg.contact) {
            return;
        }
        const point = leg.foot.getPosition();
        const rotation = leg.foot.getRotation();
        for (const end of [-1, 1]) {
            const sole = rotate(new pc.Vec3(
                0, -ANKLE_HEIGHT, end * SOLE_LENGTH / 2), rotation);
            back = Math.min(back, point.z + sole.z);
            front = Math.max(front, point.z + sole.z);
        }
    });
    robot.supportBar.enabled = front >= back;
    if (front >= back) {
        robot.supportBar.setPosition(x / mass, 0.012, (front + back) / 2);
        robot.supportBar.setLocalScale(
            0.032, 0.012, front - back);
    }
}

function updateView() {
    showBalanceTrial(task);
    const torsoPosition = leftPoint(torso.getPosition());
    element('phase').textContent =
        paused ? task.phase + ' (paused)' : task.phase;
    element('contacts').textContent = legs
        .filter(function (leg) { return leg.contact; })
        .map(function (leg) { return leg.name; })
        .join(' + ') || 'Airborne';
    element('count-label').textContent =
        task.balance ? 'Support holds' : 'Steps landed';
    element('count').textContent = task.count + ' / ' +
        (task.balance ? 2 : STEP_COUNT);
    element('time').textContent = task.time.toFixed(2) + ' s';
    element('travel').textContent = torsoPosition.z.toFixed(2) + ' m';
    element('speed').textContent =
        forwardSpeed().toFixed(2) + ' m/s';
    const lean = HumanoidBalance.attitude(leftRotation(torso.getRotation()));
    element('roll').textContent = (lean.roll / DEG).toFixed(1) + '°';
    element('course').textContent = (lean.yaw / DEG).toFixed(1) + '° / ' + (torsoPosition.x * 1000).toFixed(0) + ' mm';
    HumanoidBalance.showPushes(balance);
    element('slip').textContent = (slip * 1000).toFixed(0) + ' mm';
    element('reason').textContent = task.reason;
}

// Forward speed of the torso (m/s, +Z of the left-handed frame).
function forwardSpeed() {
    return -torso.rigidbody.linearVelocity.z;
}

function resetSimulation() {
    destroyEntity(robot?.root);
    createWorld();
    element('pause').textContent = 'Pause';
    element('scenario').value = scenario;
    loop?.reset();
    syncVisuals();
    updateView();
    orbitCamera.reset();
}

function ghostFoot(index) {
    legs[index].foot.rigidbody.mask = 0;
    legs[index].foot.rigidbody.activate();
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
    DT: DT,
    LINK_LENGTH: LINK_LENGTH,
    GRAVITY: GRAVITY,
    TORSO_HEIGHT: TORSO_HEIGHT,
    AMMO_URLS: AMMO_URLS,
    PLAYCANVAS_VERSION: PLAYCANVAS_VERSION,
    legAngles: legAngles,
    el: element,
    get app() { return app; },
    get world() {
        return {
            step: function () { stepPhysics(DT); },
            get enabled() { return !paused; }
        };
    },
    get task() { return task; },
    get balance() { return balance; },
    get legs() { return legs; },
    get torso() { return torso; },
    get bodies() {
        return robot.bodies.map(function (body) {
            return { body: body.entity, mesh: body.entity, mass: body.mass };
        });
    },
    get ticks() { return ticks; },
    get slip() { return slip; },
    get speed() { return speed; },
    get paused() { return paused; },
    get device() { return device; },
    forwardSpeed: forwardSpeed,
    ghostFoot: ghostFoot,
    resetSimulation: resetSimulation,
    stopLoop: function () { manualMode = true; loop.stop(); },
    startLoop: function () { manualMode = false; loop.start(); },
    advanceFrame: function (milliseconds) {
        if (!paused) {
            loop.advance(milliseconds / 1000);
        }
        syncVisuals();
        updateView();
    },
    advanceFixed: function (seconds, inspect) {
        for (let index = 0; index < Math.round(seconds / DT); index++) {
            stepPhysics(DT);
            if (inspect && inspect(index) === false) {
                break;
            }
        }
        syncVisuals();
        updateView();
    },
    counts: counts
};

function setupControls() {
    element('scenario').addEventListener('change', function (event) {
        scenario = event.target.value;
        resetSimulation();
    });
    element('reset').addEventListener('click', resetSimulation);
    element('pause').addEventListener('click', function () {
        paused = !paused;
        element('pause').textContent = paused ? 'Resume' : 'Pause';
    });
    element('step').addEventListener('click', function () {
        if (!paused) {
            paused = true;
            element('pause').textContent = 'Resume';
        }
        stepPhysics(DT);
        syncVisuals();
        updateView();
    });
}

async function init() {
    await loadAmmo();
    const renderer = new URLSearchParams(location.search).get('renderer') || 'auto';
    const graphics = await createApp(canvas, renderer);
    app = graphics.app;
    device = graphics.device;
    app.start();
    configurePhysics(app, DT);
    createMaterials();
    createStage();
    createWorld();
    loop = new FixedStepLoop(DT, stepPhysics);
    app.on('update', function (dt) {
        if (!manualMode && !paused) {
            loop.advance(dt);
        }
        syncVisuals();
        updateView();
    });
    resizeCanvas();
    resizeObserver = new ResizeObserver(resizeCanvas);
    resizeObserver.observe(canvas.parentElement);
    setupControls();
    updateView();
    element('status').textContent =
        (device.isWebGPU ? 'WebGPU' : 'WebGL 2') +
        ' | PlayCanvas ' + PLAYCANVAS_VERSION +
        ' | Ammo.js | Physics: 240 Hz';
    element('controls').disabled = false;
    app.on('destroy', function () {
        resizeObserver?.disconnect();
        for (const value of Object.values(materials)) {
            destroyMaterial(value);
        }
    });
}

init().catch(reportError);
