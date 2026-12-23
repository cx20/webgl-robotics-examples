import * as pc from 'playcanvas';
import {
    PLAYCANVAS_VERSION, alignFromY, configurePhysics, createApp, createBoxBody, createCylinderBody, createFixed,
    createHinge, createShapeOverlay, destroyEntity, destroyMaterial, FixedJointSensor, FixedStepLoop, loadAmmo, material,
    sliderForceLimit, useTwoFrictionDirections
} from '../ammo-common.js?v=20261224a';

const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const L = DualArmLayout;
const M = CooperativeMotion;
// The joints of both arms: the arm of the Pick and Place sample.
const JOINT_SPECS = [
    { name: 'J1', min: -150, max: 150, torque: 160, speed: 45, color: '#387ace', axis: 'y' },
    { name: 'J2', min: -80, max: 80, torque: 320, speed: 40, color: '#e89538', axis: 'z' },
    { name: 'J3', min: -135, max: 135, torque: 300, speed: 45, color: '#20a69a', axis: 'z' },
    { name: 'J4', min: -170, max: 170, torque: 60, speed: 60, color: '#7356c5', axis: 'y' },
    { name: 'J5', min: -120, max: 120, torque: 80, speed: 60, color: '#d14f7f', axis: 'z' },
    { name: 'J6', min: -170, max: 170, torque: 30, speed: 75, color: '#c77f16', axis: 'y' }
];
const GRIPPER_MIN_OPENING = 0.20;
const GRIPPER_MAX_OPENING = 0.58;
// Fastest opening change, speed of one finger, and how quickly the opening
// command follows a new target (critically damped, rad/s).
const GRIPPER_OPENING_SPEED = 0.24;
const GRIPPER_FINGER_SPEED = 0.12;
const GRIPPER_RESPONSE = 12;
const FINGER_GAIN = 10;
// Virtual spring-damper that keeps a squeezed object centred between the
// fingers, like the synchronising mechanism of a real parallel gripper.
const CENTER_STIFFNESS = 3000;
const CENTER_DAMPING = 40;
const CONTACT_HOLD_TICKS = 4;
// A thing slips while it moves between the fingers faster than this (m/s).
// The speed is smoothed with the time constant SLIP_FILTER (s).
const SLIP_SPEED = 0.02;
const SLIP_FILTER = 0.05;
// A grip counts as taken when both fingers have touched the thing for this
// long without it slipping (s), and as lost when a finger has not touched it
// for LOST_SECONDS.
const STEADY_SECONDS = 0.25;
const LOST_SECONDS = 0.2;
// A thing that has turned between the fingers by more than this (deg) is no
// longer held as it was grasped.
const TURN_LIMIT = 8;
// The bar is weighed for this long (s).
const WEIGH_SECONDS = 0.5;
// Joint servo: velocity command = command rate + gain * angle error, executed
// by the torque-limited motor of the Bullet hinge (deg/s in PlayCanvas).
const JOINT_GAIN = 6;
const JOINT_MAX_SPEED = 2.5;
const LINEAR_ACCELERATION = 1.0;
const ANGULAR_SPEED = 60;
const MOVE_MIN_SECONDS = 0.4;
// A tool has arrived when it is this close to its command and this slow.
const ARRIVED = { distance: 0.025, speed: 0.02 };
// IK settings for following a tool path from the previous command.
const TRACKING_IK = {
    maxIterations: 12,
    damping: 0.05,
    maxStepDegrees: 5,
    positionTolerance: 0.00002,
    orientationTolerance: 0.002 * DEG,
    multiStart: false
};
const START_IK = {
    maxIterations: 200,
    damping: 0.05,
    maxStepDegrees: 10,
    positionTolerance: 0.00001,
    orientationTolerance: 0.001 * DEG,
    multiStart: false
};
const GROUP = { world: 1, armA: 2, armB: 4, fingersA: 8, fingersB: 16, object: 32 };
// The lines of the collision shapes are drawn at this share of their colour.
const SHAPE_ALPHA = 0.3;
const DEMO_START_SECONDS = 1;
const DEMO_PAUSE_SECONDS = 3;
// A contact point of Bullet counts as a touch when the two bodies are closer
// than this (m). Bullet keeps the points of a contact until they are 2 cm
// apart; Havok reports a touch only for bodies that meet.
const CONTACT_DISTANCE = 0.002;
// Iterations of the Bullet solver for each step (20 by default in the shared
// module). Each arm is a chain of six hinges with light bodies at its end, and
// the grip of two fingers on a bar that both arms carry adds many contacts.
// Bullet does not solve such a chain fully within a step, and the arms hang
// low by what is left over: at rest in the handover the tools were 61 / 35 mm
// low with 25 iterations, 13.3 / 7.5 mm with 100, 5.5 / 3.2 mm with 200 and
// The arrow of a push is this long for every newton (m), and never shorter
// than `least` (m).
const ARROW = { scale: 0.02, least: 0.18, head: 0.1 };
const FACING = new pc.Quat().setFromAxisAngle(pc.Vec3.RIGHT, 90);
// 3.1 / 1.8 mm with 300 (Havok: 8.9 / 3.5 mm). A step takes about as long with
// 200 as with 100.
const SOLVER_ITERATIONS = 200;
// The camera of the Babylon.js sample: an ArcRotateCamera with these angles,
// distance and target in its left-handed frame, and a vertical field of view.
const VIEW = { alpha: -Math.PI / 2 - 0.4, beta: 1.15, radius: 6.6, target: { x: 0, y: 1.05, z: -0.3 },
    fov: 0.8, minRadius: 2, maxRadius: 16, maxBeta: Math.PI / 2.02 };
const SCENARIOS = [
    { key: 'handover', name: 'Handover', lag: 0,
        label: 'Stage 1: handover. Arm A gives the baton to arm B in the air.' },
    { key: 'carry', name: 'Carry together', lag: 0,
        label: 'Stage 2: carry together. Both arms lift, carry, turn and tilt the bar.' },
    { key: 'one-arm', name: 'One arm alone', lag: 0,
        label: 'Stage 3: one arm alone. Arm A lifts one end, and the bar turns in its grip.' },
    { key: 'out-of-sync', name: 'Out of sync', lag: 0.3,
        label: 'Stage 4: out of sync. Arm B follows the plan 0.3 s late.' },
    { key: 'pull-apart', name: 'Pull apart', lag: 0,
        label: 'Stage 5: pull apart. The grippers are asked to be 60 mm farther apart than their grasps.' },
    { key: 'pull-yield', name: 'Pull apart, giving way', lag: 0,
        label: 'Stage 6: pull apart, giving way. The hands feel the pull and give way to it.' },
    { key: 'late-yield', name: 'Out of sync, giving way', lag: 0.3,
        label: 'Stage 7: out of sync, giving way. Arm B is 0.3 s late, and the hands give way to each other.' },
    { key: 'push', name: 'Push the bar', lag: 0,
        label: 'Stage 8: push the bar. The arms feel the push and give way like a spring.' },
    // Not in the Auto Demo.
    { key: 'hand', name: 'Push it yourself', lag: 0, demo: false,
        label: 'Push it yourself: the arms hold the bar for 60 s and give way to the push of the sliders.' }
];

const canvas = document.getElementById('c');
let app;
let device;
let loop;
let camera;
let orbit;
let overlayLayers;
let physicsUsed = false;
// The entity of one world: its bodies, joints and the lines of their shapes.
let worldRoot = null;
// Every body of the world, with the wireframe of its physics shape.
let bodies = [];
// Materials by colour, made once and kept from world to world.
const materials = new Map();
let manualMode = false;
let arms;
let objects;
let fixtures;
let task;
let scenario = 'handover';
let autoDemo = true;
let paused = false;
let shapesVisible = true;
let physicsTicks = 0;
let demoWait = 0;
let resetPending = false;
// Programs of the Auto Demo that ended well and badly, since the last Reset.
let runs = { done: 0, failed: 0 };
let gripForce = 35;
let barMass = L.bar.mass;
let lag = 0;
// Of the spring that the bar as a whole hangs on, when it gives way (N/m).
let stiffness = 200;
// The pose that the plan has for the bar, and its move to the next one.
let barPlan;
let barMotion;
let armsTouch;
let stats;
// How the arms give way to forces, the push on the bar ({ force, along }: how
// far from the middle of the bar), and the readings while the bar is weighed.
let yielding;
let push = null;
let programPush = null;
let weighing;
// The push that the sliders ask for (N).
let handPush = [0, 0, 0];
// The force sensors of the two wrists, and what is drawn of the forces; both
// stay from world to world.
const wristSensors = {};
let display;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    manualMode = true;
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

function rotate(vector, quaternion) {
    const result = new LeftHanded.Vector3();
    vector.rotateByQuaternionToRef(quaternion, result);
    return result;
}

function axisVector(axis) {
    return { x: LeftHanded.Axis.X, y: LeftHanded.Axis.Y, z: LeftHanded.Axis.Z }[axis].clone();
}

function toVector(point) {
    return new LeftHanded.Vector3(point.x, point.y, point.z);
}

function toQuaternion(rotation) {
    return new LeftHanded.Quaternion(rotation.x, rotation.y, rotation.z, rotation.w);
}

// A pose of plain numbers as a pose of the left-handed math.
function toPose(pose) {
    return { position: toVector(pose.position), rotation: toQuaternion(pose.rotation) };
}

function quaternionAngle(a, b) {
    const dot = Math.abs(LeftHanded.Quaternion.Dot(a, b));
    return 2 * Math.acos(Math.min(1, dot)) / DEG;
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

// The kinematics, the plan and the numbers of the panel keep the left-handed
// frame of the Babylon.js sample. PlayCanvas and Ammo.js are right-handed, so
// Z is mirrored where values meet them: a point or a direction (x, y, z) is
// (x, y, -z) there, a turn about a left-handed axis is the same turn about
// the axis (-x, -y, z), and a rotation (x, y, z, w) is (-x, -y, z, w).
function toPcVector(value) {
    return new pc.Vec3(value.x, value.y, -value.z);
}

function toPcQuaternion(value) {
    return new pc.Quat(-value.x, -value.y, value.z, value.w);
}

function toPcAxis(value) {
    return new pc.Vec3(-value.x, -value.y, value.z);
}

function fromPcVector(value) {
    return new LeftHanded.Vector3(value.x, value.y, -value.z);
}

function fromPcQuaternion(value) {
    return new LeftHanded.Quaternion(-value.x, -value.y, value.z, value.w);
}

// A body of PlayCanvas as the Babylon.js sample sees a mesh: its position
// and rotation in the left-handed frame.
function leftHandedView(entity) {
    return {
        get position() { return fromPcVector(entity.getPosition()); },
        get rotationQuaternion() { return fromPcQuaternion(entity.getRotation()); }
    };
}

// The rotation that turns the X axis onto `direction`: the frame of a hinge
// or a slider of PlayCanvas, which turns or slides along its X axis.
function alignX(direction) {
    const axis = direction.clone().normalize();
    const source = new pc.Vec3(1, 0, 0);
    const cross = new pc.Vec3().cross(source, axis);
    if (cross.lengthSq() < 1e-8) {
        return axis.x > 0 ? new pc.Quat() : new pc.Quat().setFromAxisAngle(new pc.Vec3(0, 1, 0), 180);
    }
    cross.normalize();
    return new pc.Quat().setFromAxisAngle(cross, Math.acos(clamp(source.dot(axis), -1, 1)) / DEG);
}

function createSlider(options) {
    const entity = new pc.Entity(options.name);
    entity.setPosition(options.position);
    entity.setRotation(options.rotation);
    worldRoot.addChild(entity);
    entity.addComponent('joint', {
        type: pc.JOINTTYPE_SLIDER,
        entityA: options.entityA,
        entityB: options.entityB,
        enableCollision: false,
        enableLimits: true,
        limits: new pc.Vec2(options.limitMin, options.limitMax),
        motorSpeed: 0,
        maxMotorForce: options.maxMotorForce
    });
    return entity;
}

function surface(hex, options) {
    const key = hex + (options ? JSON.stringify(options) : '');
    if (!materials.has(key)) {
        materials.set(key, material(device, hex, options));
    }
    return materials.get(key);
}

// Principal moments of inertia of a solid box or cylinder (axis Y) of mass 1,
// as the Babylon.js sample gives them to Havok.
function unitInertia(shape) {
    if (shape.type === 'cylinder') {
        const r = shape.radius * shape.radius;
        const h = shape.height * shape.height;
        return [(3 * r + h) / 12, r / 2, (3 * r + h) / 12];
    }
    const [x, y, z] = shape.size.map(function (value) { return value * value; });
    return [(y + z) / 12, (x + z) / 12, (x + y) / 12];
}

// Mass and moments of inertia of a dynamic body. The body never sleeps:
// PlayCanvas moves an entity only while its body is awake.
function setMassProperties(entity, mass, inertia) {
    const body = entity.rigidbody.body;
    const moments = new Ammo.btVector3(mass * inertia[0], mass * inertia[1], mass * inertia[2]);
    body.setMassProps(mass, moments);
    body.updateInertiaTensor();
    Ammo.destroy(moments);
    body.setActivationState(4);
}

// A body of Ammo.js with its mesh, at a pose of the left-handed frame. Only
// the floor takes shadows, as in the Babylon.js sample.
function addBody(name, shape, position, rotation, mass, color, options) {
    const settings = Object.assign({
        name: name, position: toPcVector(position), rotation: toPcQuaternion(rotation), mass: mass,
        material: surface(color), friction: 0.6, restitution: 0, linearDamping: 0, angularDamping: 0.05,
        castShadows: true, receiveShadows: false
    }, options);
    const entity = shape.type === 'cylinder'
        ? createCylinderBody(app, worldRoot, Object.assign(settings, { radius: shape.radius, height: shape.height }))
        : createBoxBody(app, worldRoot, Object.assign(settings,
            { size: new pc.Vec3(shape.size[0], shape.size[1], shape.size[2]) }));
    entity.rigidbody.group = shape.group;
    entity.rigidbody.mask = shape.mask;
    if (mass > 0) {
        setMassProperties(entity, mass, unitInertia(shape));
    }
    const overlay = createShapeOverlay(app, worldRoot, {
        name: name + '-shape', type: shape.type, material: surface('#ffffff', { wireframe: true, opacity: SHAPE_ALPHA }),
        scale: shape.type === 'cylinder'
            ? new pc.Vec3(2 * shape.radius, shape.height, 2 * shape.radius)
            : new pc.Vec3(shape.size[0], shape.size[1], shape.size[2])
    });
    bodies.push({ entity: entity, overlay: overlay, shape: shape });
    return entity;
}

// Whether a contact of PlayCanvas is a touch: one of its points has the two
// bodies closer than CONTACT_DISTANCE.
function touching(result) {
    return result.contacts.some(function (contact) {
        const gap = contact.point.clone().sub(contact.pointOther).dot(contact.normal);
        return gap < CONTACT_DISTANCE;
    });
}

// Started and continued contacts refresh a tick stamp. The contact flags are
// derived from it once per physics step, with a short hold so that solver
// noise cannot make them chatter.
function onContact(entity, result) {
    if (!touching(result)) {
        return;
    }
    const other = result.other;
    if (entity.finger && objects) {
        for (const name of ['baton', 'bar']) {
            if (other === objects[name].body) {
                entity.finger.touch[name] = physicsTicks;
            }
        }
    }
    // The two arms must not touch.
    if (other.arm && other.arm !== entity.arm) {
        if (physicsTicks - armsTouch.tick > 60) {
            armsTouch.count++;
        }
        armsTouch.tick = physicsTicks;
    }
}

function freshGrasp() {
    return {
        state: 'OPEN', contacts: [false, false], anchor: null, last: null, smoothSlip: 0,
        slip: 0, turn: 0, maximumSlip: 0, maximumTurn: 0, steady: 0, lost: 0
    };
}

// One arm with its gripper, at the joint angles `angles` and with the fingers
// `opening` apart. `key` is 'A' or 'B'. The links are rigid bodies of Ammo.js
// on a static base: six motorized hinges, the tool flange and the palm fixed
// to the last link, and the two fingers on motorized sliders. Poses are
// worked out in the left-handed frame of the Babylon.js sample and mirrored
// for PlayCanvas.
function createArm(key, angles, opening) {
    const offset = new LeftHanded.Vector3(L.bases[key].x, 0, L.bases[key].z);
    // The base stands turned about Y.
    const turn = LeftHanded.Quaternion.RotationAxis(LeftHanded.Axis.Y, L.bases[key].yaw * DEG);
    const fk = RobotKinematics.forward(angles);
    const rotations = fk.frames.map(function (frame) { return turn.multiply(frame.rotation); });
    const pivots = fk.frames.map(function (frame) { return rotate(frame.position, turn).add(offset); });
    const toolEnd = pivots[5].add(rotate(new LeftHanded.Vector3(0, 0.22, 0), rotations[5]));
    const other = key === 'A' ? GROUP.armB | GROUP.fingersB : GROUP.armA | GROUP.fingersA;
    const own = key === 'A' ? GROUP.armA : GROUP.armB;
    const ownFingers = key === 'A' ? GROUP.fingersA : GROUP.fingersB;
    const links = [];
    const constraints = [];

    // A link touches the other arm and what the arms handle, and nothing of
    // its own arm. Every link reports its contacts, so that a touch of the two
    // arms is seen.
    function link(name, shape, position, rotation, mass, color, filter, friction) {
        Object.assign(shape, filter || { group: own, mask: other | GROUP.object | GROUP.world });
        const entity = addBody(key + '-' + name, shape, position, rotation, mass, color,
            { friction: friction || 0.6, linearDamping: 0.06, angularDamping: 0.18 });
        entity.arm = key;
        entity.rigidbody.on('contact', function (result) { onContact(entity, result); });
        links.push(entity);
        return entity;
    }
    function centeredLink(name, shape, start, length, rotation, mass, color) {
        return link(name, shape, start.add(rotate(new LeftHanded.Vector3(0, length / 2, 0), rotation)),
            rotation, mass, color);
    }
    function box(width, height, depth) {
        return { type: 'box', size: [width, height, depth] };
    }
    function cylinder(diameter, height) {
        return { type: 'cylinder', radius: diameter / 2, height: height };
    }
    const base = link('base', box(0.85, 0.30, 0.85),
        offset.add(new LeftHanded.Vector3(0, 0.15, 0)), turn, 0, key === 'A' ? '#48576b' : '#5b4f6e');
    const turntable = link('rotating-base', cylinder(0.56, 0.24),
        offset.add(new LeftHanded.Vector3(0, 0.42, 0)), rotations[0], 3, JOINT_SPECS[0].color);
    const upper = centeredLink('upper-arm', box(0.20, 1.20, 0.24),
        pivots[1], 1.20, rotations[1], 2.2, JOINT_SPECS[1].color);
    const fore = centeredLink('forearm', box(0.16, 1.00, 0.20),
        pivots[2], 1.00, rotations[2], 1.6, JOINT_SPECS[2].color);
    const wristYaw = centeredLink('wrist-yaw-link', cylinder(0.24, 0.28),
        pivots[3], 0.28, rotations[3], 0.9, JOINT_SPECS[3].color);
    const wristPitch = centeredLink('wrist-pitch-link', box(0.22, 0.24, 0.22),
        pivots[4], 0.24, rotations[4], 0.7, JOINT_SPECS[4].color);
    const wristRoll = centeredLink('wrist-roll-link', cylinder(0.22, 0.22),
        pivots[5], 0.22, rotations[5], 0.5, JOINT_SPECS[5].color);
    const tool = link('tool-flange', box(0.30, 0.16, 0.25),
        toolEnd.add(rotate(new LeftHanded.Vector3(0, 0.08, 0), rotations[5])), rotations[5], 0.3, '#65758c');
    const palmCenter = toolEnd.add(rotate(new LeftHanded.Vector3(0, 0.10, 0), rotations[5]));
    // The palm touches the other arm, and not what its own fingers hold.
    const palm = link('gripper-palm', box(0.52, 0.10, 0.24), palmCenter, rotations[5], 0.3,
        key === 'A' ? '#f0b429' : '#c9a227', { group: ownFingers, mask: other });
    const fingerBodies = [-1, 1].map(function (side) {
        return link(side < 0 ? 'finger-left' : 'finger-right', box(0.08, 0.24, 0.18),
            palmCenter.add(rotate(new LeftHanded.Vector3(side * opening / 2, 0.28, 0), rotations[5])),
            rotations[5], 0.15, side < 0 ? '#f2c94c' : '#41b6c4',
            { group: ownFingers, mask: other | GROUP.object | GROUP.world }, 1.0);
    });

    // Each joint turns about its axis in the frame of its parent link. A
    // hinge of Bullet counts its angle from the pose in which it was made, so
    // its limits are those of the joint less the start angle.
    const parents = [base, turntable, upper, fore, wristYaw, wristPitch];
    const parentRotations = [turn].concat(rotations.slice(0, 5));
    const children = [turntable, upper, fore, wristYaw, wristPitch, wristRoll];
    const joints = JOINT_SPECS.map(function (spec, index) {
        const axis = rotate(axisVector(spec.axis), parentRotations[index]);
        const hinge = createHinge(worldRoot, {
            name: key + '-' + spec.name, position: toPcVector(pivots[index]), rotation: alignX(toPcAxis(axis)),
            entityA: children[index], entityB: parents[index],
            limitMin: spec.min - angles[index], limitMax: spec.max - angles[index], maxMotorForce: spec.torque
        });
        constraints.push(hinge);
        return { spec: spec, index: index, hinge: hinge, parent: leftHandedView(parents[index]),
            child: leftHandedView(children[index]), parentBody: parents[index], childBody: children[index],
            axis: axisVector(spec.axis), command: angles[index], commandRate: 0 };
    });
    const wrist = createFixed(worldRoot, { name: key + '-tool-lock', position: toPcVector(toolEnd),
        rotation: toPcQuaternion(rotations[5]), entityA: tool, entityB: wristRoll });
    constraints.push(wrist);
    constraints.push(createFixed(worldRoot, { name: key + '-palm-lock', position: toPcVector(palmCenter),
        rotation: toPcQuaternion(rotations[5]), entityA: palm, entityB: tool }));
    // A finger slides along the X axis of the palm. Its motor drives it with a
    // velocity and pushes with at most the grip force. A slider of Bullet
    // counts its position from the pose in which it was made.
    const xAxis = toPcVector(rotate(LeftHanded.Axis.X, rotations[5]));
    const fingers = fingerBodies.map(function (entity, index) {
        const side = index === 0 ? -1 : 1;
        const minRelative = side * (GRIPPER_MIN_OPENING - opening) / 2;
        const maxRelative = side * (GRIPPER_MAX_OPENING - opening) / 2;
        const slider = createSlider({
            name: entity.name + '-slider', position: entity.getPosition().clone(), rotation: alignX(xAxis),
            entityA: palm, entityB: entity,
            limitMin: Math.min(minRelative, maxRelative), limitMax: Math.max(minRelative, maxRelative),
            maxMotorForce: sliderForceLimit(gripForce, TIME_STEP)
        });
        constraints.push(slider);
        const finger = { side: side, body: entity, mesh: leftHandedView(entity), slider: slider,
            touch: { baton: -100000, bar: -100000 } };
        entity.finger = finger;
        return finger;
    });

    return {
        key: key, side: key === 'A' ? -1 : 1, offset: offset, turn: turn,
        joints: joints, links: links, constraints: constraints, wrist: wrist,
        toolBody: tool, palmBody: palm, tool: leftHandedView(tool), palm: leftHandedView(palm), fingers: fingers,
        bodies: new Set(links),
        opening: opening, gripperCommand: opening, gripperRate: 0, gripperCenter: 0,
        motion: null, follows: false, followDone: true, lag: 0, trackingLost: false,
        target: null, holding: false, grasp: freshGrasp(),
        lastTool: null, toolSpeed: 0, toolError: 0
    };
}

// A thing that the arms handle: a box that is a free body of Ammo.js.
function createObject(name, size, position, mass, color) {
    const shape = { type: 'box', size: [size.x, size.y, size.z], group: GROUP.object, mask: 0xffff };
    const entity = addBody(name, shape, position, LeftHanded.Quaternion.Identity(), mass, color, { friction: 1.0 });
    return { name: name, body: entity, mesh: leftHandedView(entity), size: size, start: position.clone() };
}

function createFixture(name, size, position, color, options) {
    const shape = { type: 'box', size: [size.x, size.y, size.z], group: GROUP.world, mask: 0xffff };
    return addBody(name, shape, position, LeftHanded.Quaternion.Identity(), 0, color,
        Object.assign({ friction: 0.8 }, options));
}

// The joint angles that put the tool of an arm on a pose, found from a seed
// near them.
function startAngles(key, start) {
    const p = start.pose.position;
    const seed = start.grip === 'outward' ? L.outwardSeed(key, p.x, p.y, p.z) : L.downSeed(key, p.x, p.y, p.z);
    const turn = LeftHanded.Quaternion.RotationAxis(LeftHanded.Axis.Y, L.bases[key].yaw * DEG);
    const result = InverseKinematics.solve(seed, toBaseFrame({
        offset: new LeftHanded.Vector3(L.bases[key].x, 0, L.bases[key].z), turn: turn
    }, toPose(start.pose)), JOINT_SPECS, START_IK);
    if (!result.converged) {
        throw new Error('Arm ' + key + ' cannot reach its start pose.');
    }
    return result.angles;
}

function freshStats() {
    return {
        marks: {}, bothSeconds: 0, lowestBaton: Infinity,
        barOff: { distance: 0, angle: 0 }, nearestArms: Infinity,
        toolError: { A: 0, B: 0 }, slip: { A: 0, B: 0 }, turn: { A: 0, B: 0 },
        // The largest force that the two hands put on the bar against each other.
        between: 0
    };
}

// A world of Bullet of its own for every world of the sample. Bullet keeps
// the order in which it found the pairs of bodies that are close, and with it
// the order of its contact rows, from one set of bodies to the next: a run
// after Reset would then depend on what had happened before the Reset.
function renewPhysics() {
    const system = app.systems.rigidbody;
    const used = system.physicsWorld;
    if (physicsUsed) {
        // setPhysicsWorld() listens for the updates of the application again.
        app.systems.off('update', system.onUpdate, system);
        system.setPhysicsWorld(new pc.AmmoPhysicsWorld());
        used.destroy();
    }
    physicsUsed = true;
    system.dynamicsWorld.getSolverInfo().set_m_numIterations(SOLVER_ITERATIONS);
    // The fingers hold the baton and the bar by friction, which has to resist
    // sliding in every direction of a contact.
    useTwoFrictionDirections(app);
    // Bullet starts the impulses of a contact from 85% of those of the step
    // before (warm starting) and has to build the rest up again within the
    // iterations of the step. What it does not build up lets a held thing
    // creep in its grip: the baton crept 0.5 mm/s in the fingers of arm A,
    // 5.2 mm over the handover with 200 iterations (11.1 mm with 100). Started
    // from the whole impulses of the step before it creeps 2.2 mm. The factor
    // is word 15 of the solver settings, which useTwoFrictionDirections() has
    // found at its place; this build of Ammo does not bind it.
    const info = system.dynamicsWorld.getSolverInfo();
    const words = Ammo.getPointer(info) >> 2;
    if (Math.abs(Ammo.HEAPF32[words + 15] - 0.85) > 1e-6) {
        throw new Error('The solver settings of this build of Ammo are not where the sample expects them.');
    }
    Ammo.HEAPF32[words + 15] = 1;
    // PlayCanvas learns the length of a step from a step, and the motors that
    // are made before the first one need it for their largest impulse.
    system.step(0);
}

function createWorld() {
    renewPhysics();
    worldRoot = new pc.Entity('dual-arm-world');
    app.root.addChild(worldRoot);
    bodies = [];
    lag = scenarioSettings().lag;
    barPlan = M.barPose();
    barMotion = null;
    armsTouch = { tick: -100000, count: 0 };
    stats = freshStats();
    yielding = new ForceYielding.Yielding({ stiffness: stiffness });
    push = null;
    programPush = null;
    weighing = null;
    arms = null;
    objects = null;

    // The floor is darker than a light floor would be under the two lights,
    // and only the floor takes shadows.
    const floor = createFixture('floor', { x: 10, y: 0.10, z: 10 }, new LeftHanded.Vector3(0, -0.05, 0), '#8c96a3',
        { castShadows: false, receiveShadows: true });
    const tray = L.trayHeight;
    fixtures = [floor];
    for (const entry of [['tray-a', L.baton.start, '#2f8f5b'], ['tray-b', L.baton.goal, '#2f6fb5']]) {
        fixtures.push(createFixture(entry[0], { x: 0.40, y: tray, z: 0.40 },
            new LeftHanded.Vector3(entry[1].x, tray / 2, entry[1].z), entry[2]));
    }
    for (const side of [-1, 1]) {
        fixtures.push(createFixture('stand-' + (side < 0 ? 'a' : 'b'),
            { x: L.stands.width, y: L.stands.height, z: L.stands.depth },
            new LeftHanded.Vector3(side * L.stands.x, L.stands.height / 2, L.stands.z), '#5f6b7a'));
    }
    objects = {
        baton: createObject('baton', { x: L.baton.width, y: L.baton.height, z: L.baton.width },
            new LeftHanded.Vector3(L.baton.start.x, tray + L.baton.height / 2, L.baton.start.z),
            L.baton.mass, '#d64b4b'),
        bar: createObject('bar', { x: L.bar.length, y: L.bar.height, z: L.bar.width },
            new LeftHanded.Vector3(L.bar.rest.x, L.bar.rest.y, L.bar.rest.z), barMass, '#e0a52c')
    };
    const starts = M.startPoses(scenario);
    arms = {
        A: createArm('A', startAngles('A', starts.A), M.OPEN),
        B: createArm('B', startAngles('B', starts.B), M.OPEN)
    };
    // The joint between the last link and the hand is the sensor of the wrist.
    for (const arm of [arms.A, arms.B]) {
        wristSensors[arm.key] = wristSensors[arm.key] || new FixedJointSensor();
        wristSensors[arm.key].connect(arm.wrist);
    }
    task = new DualArmTask({ begin: beginStep, finished: stepFinished, trouble: stepTrouble,
        mark: markStep, ended: programEnded });
}

// One tick: the controller, then one step of Ammo.js.
function stepPhysics() {
    control(TIME_STEP);
    app.systems.rigidbody.step(TIME_STEP);
}

// The angle of a joint from the rotations of its two links, as in the
// Babylon.js sample.
function getJointAngle(joint) {
    const relative = joint.parent.rotationQuaternion.conjugate().multiply(joint.child.rotationQuaternion);
    const projection = relative.x * joint.axis.x + relative.y * joint.axis.y + relative.z * joint.axis.z;
    const angle = 2 * Math.atan2(projection, relative.w);
    return Math.atan2(Math.sin(angle), Math.cos(angle)) / DEG;
}

function commandAngles(arm) {
    return arm.joints.map(function (joint) { return joint.command; });
}

// A pose of the scene in the frame of the base of an arm, for its kinematics.
function toBaseFrame(arm, pose) {
    const inverse = arm.turn.conjugate();
    return {
        position: rotate(pose.position.subtract(arm.offset), inverse),
        rotation: inverse.multiply(pose.rotation)
    };
}

// The tool pose that the commands of an arm ask for, in the scene, and the
// points of its joints.
function commandPose(arm) {
    return poseAt(arm, commandAngles(arm));
}

// The same for any joint angles.
function poseAt(arm, angles) {
    const fk = RobotKinematics.forward(angles);
    return {
        position: rotate(fk.position, arm.turn).add(arm.offset),
        rotation: arm.turn.multiply(fk.rotation),
        points: fk.frames.map(function (frame) { return rotate(frame.position, arm.turn).add(arm.offset); })
    };
}

// The tool pose that Ammo.js has.
function physicalToolPose(arm) {
    const rotation = arm.tool.rotationQuaternion;
    return {
        position: arm.tool.position.add(rotate(new LeftHanded.Vector3(0, 0.08, 0), rotation)),
        rotation: rotation
    };
}

// What the wrist of an arm puts on its hand: the force (N) and the moment
// about the sensor (N m) of the last step, in the left-handed frame. Bullet
// gives the force of the fixed joint between the last link and the hand, with
// the moment about the middle of the tool flange. The sensor of
// force_yielding.js is at the end of the last link, 0.08 m before it.
function wristReading(arm) {
    const wrench = wristSensors[arm.key].read();
    const force = fromPcVector(wrench.force);
    const lever = rotate(new LeftHanded.Vector3(0, 0.08, 0), arm.tool.rotationQuaternion);
    // A moment is mirrored like the axis of a turn.
    const moment = new LeftHanded.Vector3(-wrench.moment.x, -wrench.moment.y, wrench.moment.z).add(lever.cross(force));
    return { force: force.asArray(), moment: moment.asArray() };
}

function plannedTools() {
    return [arms.A, arms.B].map(function (arm) { return M.barToolPose(plannedBar(arm.lag), arm.side); });
}

// The arms feel the forces on the bar and give way to them.
function updateYielding(dt) {
    if (holders().length < 2) {
        return;
    }
    const plans = plannedTools();
    yielding.sense([arms.A, arms.B].map(function (arm, index) {
        const reading = wristReading(arm);
        return { force: reading.force, moment: reading.moment, plan: plans[index],
            tool: poseAt(arm, arm.joints.map(getJointAngle)) };
    }), dt);
    if (weighing) {
        weighing.sum += yielding.carried[1] * dt;
        weighing.seconds += dt;
    }
    if (stats.marks.lifted && !stats.marks.down) {
        stats.between = Math.max(stats.between, Math.hypot.apply(null, yielding.between.force));
    }
    yielding.update(dt);
}

// The push of the program, or that of the sliders. The sliders push only while
// the bar hangs on its spring: earlier they would move it off its stands or
// spoil its weighing.
function pushNow() {
    if (programPush) {
        return programPush;
    }
    return yielding.whole && Math.hypot(handPush[0], handPush[1], handPush[2]) > 0 ? { force: handPush, along: 0 } : null;
}

// A push on the bar from outside.
function applyPush() {
    push = pushNow();
    if (push) {
        const bar = objects.bar;
        const at = rotate(new LeftHanded.Vector3(push.along, 0, 0), bar.mesh.rotationQuaternion);
        bar.body.rigidbody.applyForce(toPcVector(new LeftHanded.Vector3(push.force[0], push.force[1], push.force[2])), toPcVector(at));
    }
}

// A straight tool line to a pose, with a quintic time law. The IK tracks it
// from the last command.
function startToolMove(arm, pose, speed) {
    const from = commandPose(arm);
    arm.follows = false;
    arm.motion = {
        from: { position: from.position, rotation: from.rotation.clone() },
        to: pose,
        duration: Math.max(MOVE_MIN_SECONDS,
            M.quinticSeconds(LeftHanded.Vector3.Distance(from.position, pose.position), speed, LINEAR_ACCELERATION),
            M.quinticSeconds(quaternionAngle(from.rotation, pose.rotation), ANGULAR_SPEED, ANGULAR_SPEED * 2)),
        elapsed: 0
    };
}

// The pose that the plan has for the bar now, for an arm that is `late`
// seconds behind it.
function plannedBar(late) {
    if (!barMotion) {
        return barPlan;
    }
    return M.barAt(barMotion.from, barMotion.to, barMotion.duration,
        Math.max(0, Math.min(barMotion.duration, barMotion.elapsed - late)));
}

// Advances the command of an arm by one step: along its own tool line, or to
// the tool pose that the plan of the bar gives it.
function updateCommand(arm, dt) {
    const previous = commandAngles(arm);
    let pose = null;
    if (arm.follows) {
        pose = toPose(yielding.active ? yielding.pose(plannedTools(), arm.key === 'A' ? 0 : 1)
            : M.barToolPose(plannedBar(arm.lag), arm.side));
        arm.followDone = !barMotion || barMotion.elapsed - arm.lag >= barMotion.duration;
    } else if (arm.motion) {
        const motion = arm.motion;
        motion.elapsed = Math.min(motion.duration, motion.elapsed + dt);
        const blend = M.smootherstep(motion.elapsed / motion.duration);
        pose = {
            position: LeftHanded.Vector3.Lerp(motion.from.position, motion.to.position, blend),
            rotation: LeftHanded.Quaternion.Slerp(motion.from.rotation, motion.to.rotation, blend)
        };
        if (motion.elapsed >= motion.duration) {
            arm.motion = null;
        }
    }
    if (pose) {
        const result = InverseKinematics.solve(previous, toBaseFrame(arm, pose), JOINT_SPECS, TRACKING_IK);
        // If the pose is out of reach the command holds its last pose.
        arm.trackingLost = !result.converged;
        if (result.converged) {
            arm.joints.forEach(function (joint, index) {
                joint.command = clamp(result.angles[index], joint.spec.min, joint.spec.max);
            });
        }
    }
    arm.joints.forEach(function (joint, index) {
        joint.commandRate = (joint.command - previous[index]) / dt;
    });
}

function updateServo(arm) {
    for (const joint of arm.joints) {
        const error = (joint.command - getJointAngle(joint)) * DEG;
        const velocity = clamp(joint.commandRate * DEG + JOINT_GAIN * error, -JOINT_MAX_SPEED, JOINT_MAX_SPEED);
        const motor = joint.hinge.joint;
        motor.motorSpeed = velocity / DEG;
        motor.maxMotorForce = joint.spec.torque;
    }
}

// Finger positions along the palm X axis, relative to the palm centre.
function fingerOffsets(arm) {
    const palm = arm.palm.position;
    const xAxis = rotate(LeftHanded.Axis.X, arm.palm.rotationQuaternion);
    return arm.fingers.map(function (finger) { return finger.mesh.position.subtract(palm).dot(xAxis); });
}

function gripperOpening(arm) {
    const offsets = fingerOffsets(arm);
    return offsets[1] - offsets[0];
}

function updateGripper(arm, dt) {
    // The opening command follows its target as a critically damped,
    // rate-limited second-order system, so the fingers start and stop smoothly.
    const acceleration = GRIPPER_RESPONSE * GRIPPER_RESPONSE * (arm.opening - arm.gripperCommand) -
        2 * GRIPPER_RESPONSE * arm.gripperRate;
    arm.gripperRate = clamp(
        arm.gripperRate + acceleration * dt, -GRIPPER_OPENING_SPEED, GRIPPER_OPENING_SPEED);
    arm.gripperCommand += arm.gripperRate * dt;
    const offsets = fingerOffsets(arm);
    const center = (offsets[0] + offsets[1]) / 2;
    const centerRate = (center - arm.gripperCenter) / dt;
    arm.gripperCenter = center;
    // While squeezing, both finger motors sit at their force limit. Biasing
    // the two limits adds a net centring force without changing the mean grip
    // force.
    const squeezing = offsets[1] - offsets[0] > arm.gripperCommand + 0.005;
    const bias = squeezing ? clamp(
        CENTER_STIFFNESS * center + CENTER_DAMPING * centerRate, -0.8 * gripForce, 0.8 * gripForce) : 0;
    arm.fingers.forEach(function (finger, index) {
        const target = finger.side * arm.gripperCommand / 2;
        const velocity = clamp(
            finger.side * arm.gripperRate / 2 + FINGER_GAIN * (target - offsets[index]),
            -GRIPPER_FINGER_SPEED, GRIPPER_FINGER_SPEED);
        const slider = finger.slider.joint;
        slider.maxMotorForce = sliderForceLimit(Math.max(0, gripForce + finger.side * bias / 2), TIME_STEP);
        slider.motorSpeed = velocity;
    });
}

// What the gripper of an arm has of its thing, measured once per physics
// step: whether both fingers touch it, how fast it moves between them, and
// how far it has moved and turned since they took it.
function updateGrasp(arm, dt) {
    const grasp = arm.grasp;
    const object = arm.target ? objects[arm.target] : null;
    grasp.contacts = arm.fingers.map(function (finger) {
        return Boolean(object) && physicsTicks - finger.touch[arm.target] <= CONTACT_HOLD_TICKS;
    });
    const both = grasp.contacts[0] && grasp.contacts[1];
    if (!object) {
        grasp.state = 'OPEN';
        grasp.steady = 0;
        return;
    }
    const inverse = arm.palm.rotationQuaternion.conjugate();
    const relative = {
        position: rotate(object.mesh.position.subtract(arm.palm.position), inverse),
        rotation: inverse.multiply(object.mesh.rotationQuaternion)
    };
    const slipSpeed = grasp.last ? LeftHanded.Vector3.Distance(relative.position, grasp.last) / dt : 0;
    grasp.last = relative.position;
    grasp.smoothSlip += (slipSpeed - grasp.smoothSlip) * Math.min(1, dt / SLIP_FILTER);
    const closing = arm.opening < 0.3;
    if (both && closing) {
        if (!grasp.anchor) {
            grasp.anchor = { position: relative.position.clone(), rotation: relative.rotation.clone() };
        }
        // Whether the grasp holds is measured: the thing slips while it moves
        // between the fingers.
        const slipping = grasp.smoothSlip > SLIP_SPEED;
        grasp.state = slipping ? 'SLIPPING' : 'GRASPED';
        grasp.steady = slipping ? 0 : grasp.steady + dt;
        grasp.lost = 0;
        grasp.slip = LeftHanded.Vector3.Distance(grasp.anchor.position, relative.position);
        grasp.turn = quaternionAngle(grasp.anchor.rotation, relative.rotation);
        grasp.maximumSlip = Math.max(grasp.maximumSlip, grasp.slip);
        grasp.maximumTurn = Math.max(grasp.maximumTurn, grasp.turn);
    } else {
        grasp.state = closing ? 'SEARCHING' : 'OPEN';
        grasp.steady = 0;
        grasp.lost += dt;
    }
}

function objectTilt(object) {
    const up = rotate(LeftHanded.Axis.Y, object.mesh.rotationQuaternion);
    return Math.acos(clamp(up.y, -1, 1)) / DEG;
}

// The lowest point of the box of a thing, from its pose.
function objectBottom(object) {
    const rotation = object.mesh.rotationQuaternion;
    const size = object.size;
    let extent = 0;
    for (const corner of [[1, 1, 1], [1, 1, -1], [1, -1, 1], [1, -1, -1]]) {
        const point = new LeftHanded.Vector3(corner[0] * size.x / 2, corner[1] * size.y / 2, corner[2] * size.z / 2);
        extent = Math.max(extent, Math.abs(rotate(point, rotation).y));
    }
    return object.mesh.position.y - extent;
}

function touched(arm) {
    return arm.grasp.contacts[0] || arm.grasp.contacts[1];
}

function arrived(arm) {
    return arm.toolSpeed < ARRIVED.speed && arm.toolError < ARRIVED.distance;
}

function holders() {
    return [arms.A, arms.B].filter(function (arm) { return arm.holding && arm.target === 'bar'; });
}

// The task asks for a step to be started.
function beginStep(step) {
    if (step.op === 'tool') {
        for (const key of Object.keys(step.moves)) {
            startToolMove(arms[key], toPose(step.moves[key].pose), step.moves[key].speed || M.limits.toolSpeed);
        }
    } else if (step.op === 'grip') {
        for (const key of step.arms) {
            const arm = arms[key];
            arm.target = step.on;
            arm.holding = false;
            arm.follows = false;
            arm.opening = step.close ? GRIPPER_MIN_OPENING : M.OPEN;
            if (step.close) {
                arm.grasp = freshGrasp();
            }
        }
    } else if (step.op === 'bar') {
        const holding = holders();
        if (!holding.length) {
            return 'No arm holds the bar';
        }
        const to = Object.assign({}, barPlan, step.to);
        barMotion = { from: Object.assign({}, barPlan), to: to, duration: M.barSeconds(barPlan, to), elapsed: 0 };
        for (const arm of holding) {
            arm.follows = true;
            arm.followDone = false;
            arm.motion = null;
            // Arm B is the one that can be late.
            arm.lag = arm.key === 'B' ? lag : 0;
        }
    } else if (step.op === 'yield') {
        const holding = holders();
        if (holding.length < 2) {
            return 'The bar is not held by both arms';
        }
        for (const arm of holding) {
            arm.follows = true;
        }
        if (step.what === 'inner') {
            yielding.startInner();
        } else if (step.what === 'whole') {
            yielding.startWhole(weighing.mass);
        } else {
            yielding.stopWhole(1);
        }
    } else if (step.op === 'weigh') {
        weighing = { sum: 0, seconds: 0, mass: 0 };
    } else if (step.op === 'push') {
        programPush = step.force ? { force: step.force, along: step.along } : null;
    } else if (step.op === 'expect') {
        return expectation(step.what);
    }
    return '';
}

function stepFinished(step) {
    if (step.op === 'tool') {
        return Object.keys(step.moves).every(function (key) {
            return !arms[key].motion && arrived(arms[key]);
        });
    }
    if (step.op === 'grip') {
        const ready = step.arms.every(function (key) {
            const arm = arms[key];
            return step.close ? arm.grasp.steady >= STEADY_SECONDS
                : gripperOpening(arm) > M.OPEN - 0.02 && !touched(arm);
        });
        if (ready) {
            for (const key of step.arms) {
                arms[key].holding = step.close;
                if (!step.close) {
                    arms[key].target = null;
                }
            }
        }
        return ready;
    }
    if (step.op === 'weigh') {
        if (weighing.seconds < WEIGH_SECONDS) {
            return false;
        }
        weighing.mass = weighing.sum / weighing.seconds / 9.81;
        return true;
    }
    if (step.op === 'bar') {
        const holding = holders();
        return !barMotion && holding.every(function (arm) { return arm.followDone && arrived(arm); });
    }
    return true;
}

// What has gone wrong, as far as it can be sensed.
function stepTrouble() {
    if (physicsTicks - armsTouch.tick <= 2) {
        return 'The arms touched each other';
    }
    for (const name of ['baton', 'bar']) {
        if (objects[name].mesh.position.y < 0.5) {
            return 'The ' + name + ' fell';
        }
    }
    for (const arm of [arms.A, arms.B]) {
        if (arm.trackingLost) {
            return 'Arm ' + arm.key + ' cannot reach its pose';
        }
        if (arm.holding) {
            if (arm.grasp.lost > LOST_SECONDS) {
                return 'Arm ' + arm.key + ' lost the ' + arm.target;
            }
            if (arm.grasp.turn > TURN_LIMIT) {
                return 'The ' + arm.target + ' turned in the grip of arm ' + arm.key;
            }
        }
    }
    return '';
}

// A check of the program: '' or what is not as it should be.
function expectation(what) {
    const baton = objects.baton;
    const bar = objects.bar;
    const held = function (arm) { return arm.grasp.state === 'GRASPED' || arm.grasp.state === 'SLIPPING'; };
    const inAir = objectBottom(baton) > L.trayHeight + 0.10;
    if (what === 'A holds the baton in the air') {
        return held(arms.A) && inAir ? '' : 'Arm A does not hold the baton in the air';
    }
    if (what === 'both hold the baton') {
        return held(arms.A) && held(arms.B) ? '' : 'The baton is not held by both arms';
    }
    if (what === 'B holds the baton in the air') {
        return held(arms.B) && !touched(arms.A) && inAir ? '' : 'Arm B does not hold the baton alone in the air';
    }
    if (what === 'the baton stands on the tray of B') {
        const position = baton.mesh.position;
        const off = Math.hypot(position.x - L.baton.goal.x, position.z - L.baton.goal.z);
        return off < 0.03 && Math.abs(objectBottom(baton) - L.trayHeight) < 0.006 && objectTilt(baton) < 3
            ? '' : 'The baton does not stand on the tray of arm B';
    }
    if (what === 'the bar lies on its stands') {
        const rest = L.bar.rest;
        const off = LeftHanded.Vector3.Distance(bar.mesh.position, new LeftHanded.Vector3(rest.x, rest.y, rest.z));
        return off < 0.03 && objectTilt(bar) < 2 ? '' : 'The bar does not lie on its stands';
    }
    if (what === 'the bar is level') {
        return objectTilt(bar) < 3 ? '' : 'The bar hangs at ' + objectTilt(bar).toFixed(0) + ' deg';
    }
    return 'Unknown check: ' + what;
}

function markStep(step) {
    const turned = objects.bar.mesh.rotationQuaternion;
    stats.marks[step.name] = {
        seconds: task.seconds,
        slip: { A: arms.A.grasp.slip, B: arms.B.grasp.slip },
        turn: { A: arms.A.grasp.turn, B: arms.B.grasp.turn },
        // How far the two grippers are apart, as Ammo.js has them.
        grippers: LeftHanded.Vector3.Distance(arms.A.palm.position, arms.B.palm.position),
        toolError: { A: arms.A.toolError, B: arms.B.toolError },
        // How far the arms have given way, and what they feel of the bar.
        shift: yielding.off.shift.slice(), barTurn: yielding.off.turn.slice(),
        outside: yielding.outside.force.slice(), outsideMoment: yielding.outside.moment.slice(),
        between: yielding.between.force.slice(),
        barRotation: [turned.x, turned.y, turned.z, turned.w],
        baton: objects.baton.mesh.position.asArray(),
        bar: objects.bar.mesh.position.asArray()
    };
}

function programEnded(state) {
    if (autoDemo) {
        if (state === 'DONE') {
            runs.done++;
        } else {
            runs.failed++;
        }
    }
    // The arms stay where they are, and nobody pushes any more.
    programPush = null;
    yielding.whole = false;
    for (const arm of [arms.A, arms.B]) {
        arm.motion = null;
        arm.follows = false;
    }
    barMotion = null;
}

function runProgram() {
    task.run(M.programs[scenario]());
}

// What the sample keeps of a run, for its readouts and its tests.
function measure(dt) {
    const marks = stats.marks;
    for (const arm of [arms.A, arms.B]) {
        stats.toolError[arm.key] = Math.max(stats.toolError[arm.key], arm.toolError);
        stats.slip[arm.key] = Math.max(stats.slip[arm.key], arm.grasp.maximumSlip);
        stats.turn[arm.key] = Math.max(stats.turn[arm.key], arm.grasp.maximumTurn);
    }
    const bothBaton = arms.A.target === 'baton' && arms.B.target === 'baton' &&
        arms.A.grasp.contacts.every(Boolean) && arms.B.grasp.contacts.every(Boolean);
    if (bothBaton) {
        stats.bothSeconds += dt;
    }
    if (marks.lifted && !marks.down) {
        if (scenario === 'handover') {
            stats.lowestBaton = Math.min(stats.lowestBaton, objectBottom(objects.baton));
        } else if (holders().length === 2) {
            // How far the bar is from where the plan has it.
            const plan = plannedBar(0);
            const bar = objects.bar.mesh;
            const position = bar.position;
            stats.barOff.distance = Math.max(stats.barOff.distance,
                Math.hypot(position.x - plan.x, position.y - plan.y, position.z - plan.z));
            stats.barOff.angle = Math.max(stats.barOff.angle,
                quaternionAngle(bar.rotationQuaternion, toQuaternion(M.barRotation(plan))));
        }
    }
    stats.nearestArms = Math.min(stats.nearestArms, armDistance());
}

// The distance between the centre lines of the two arms, from their commands.
function armDistance() {
    const points = function (arm) {
        const pose = commandPose(arm);
        return pose.points.slice(1).concat([pose.position]).map(function (point) { return point.asArray(); });
    };
    return L.armDistance(points(arms.A), points(arms.B));
}

// One step of the controller, before each step of Ammo.js.
function control(dt) {
    for (const arm of [arms.A, arms.B]) {
        const tool = physicalToolPose(arm);
        arm.toolSpeed = arm.lastTool ? LeftHanded.Vector3.Distance(tool.position, arm.lastTool) / dt : 0;
        arm.lastTool = tool.position.clone();
        arm.toolError = LeftHanded.Vector3.Distance(tool.position, commandPose(arm).position);
        updateGrasp(arm, dt);
    }
    if (autoDemo && task.state === 'IDLE' && physicsTicks * TIME_STEP >= DEMO_START_SECONDS) {
        runProgram();
    }
    task.update(dt);
    measure(dt);
    if (barMotion) {
        barMotion.elapsed += dt;
        // The move of the bar ends when the arm that is late has ended it too.
        if (barMotion.elapsed >= barMotion.duration + lag) {
            barPlan = barMotion.to;
            for (const arm of holders()) {
                updateCommand(arm, dt);
            }
            barMotion = null;
        }
    }
    updateYielding(dt);
    for (const arm of [arms.A, arms.B]) {
        updateCommand(arm, dt);
        updateServo(arm);
        updateGripper(arm, dt);
    }
    if (autoDemo && task.done) {
        demoWait += dt;
        if (demoWait > DEMO_PAUSE_SECONDS && !resetPending) {
            // The next stage needs a new world, which cannot be made in the
            // middle of a step.
            resetPending = true;
            setTimeout(nextStage, 0);
        }
    }
    applyPush();
    physicsTicks++;
}

function nextStage() {
    if (!resetPending) {
        return;
    }
    const stages = SCENARIOS.filter(function (entry) { return entry.demo !== false; });
    const index = stages.findIndex(function (entry) { return entry.key === scenario; });
    scenario = stages[(index + 1) % stages.length].key;
    resetSimulation(true);
}

// A sign that turns to the camera, for a number in the scene.
function createSign(name) {
    const element = document.createElement('canvas');
    element.width = 256;
    element.height = 112;
    const texture = new pc.Texture(device, {
        width: 256, height: 112, format: pc.PIXELFORMAT_SRGBA8, mipmaps: false, name: name + '-texture'
    });
    texture.minFilter = pc.FILTER_LINEAR;
    texture.magFilter = pc.FILTER_LINEAR;
    texture.addressU = pc.ADDRESS_CLAMP_TO_EDGE;
    texture.addressV = pc.ADDRESS_CLAMP_TO_EDGE;
    const look = new pc.StandardMaterial();
    look.diffuse = new pc.Color(0, 0, 0);
    look.specular = new pc.Color(0, 0, 0);
    look.emissive = new pc.Color(1, 1, 1);
    look.emissiveMap = texture;
    look.useLighting = false;
    look.cull = pc.CULLFACE_NONE;
    look.update();
    // A plane of PlayCanvas lies in XZ and shows the top row of its texture
    // at -Z; it is turned to the camera in updateDisplay().
    const mesh = drawn(name, 'plane', look, overlayLayers[1]);
    mesh.setLocalScale(0.56, 1, 0.245);
    mesh.enabled = false;
    app.root.addChild(mesh);
    return { mesh: mesh, texture: texture, canvas: element, context: element.getContext('2d'), written: '' };
}

// A mesh that is only drawn, in one of the layers over the scene or in it.
function drawn(name, type, look, layer) {
    const entity = new pc.Entity(name);
    const options = { type: type, material: look, castShadows: false, receiveShadows: false };
    if (layer) {
        options.layers = [layer.id];
    }
    entity.addComponent('render', options);
    return entity;
}

// Writes a sign: a small line that says what the number is, and the number.
function writeSign(sign, caption, value, colour) {
    const written = caption + '|' + value + '|' + colour;
    if (sign.written === written) {
        return;
    }
    sign.written = written;
    const context = sign.context;
    context.fillStyle = '#ffffff';
    context.fillRect(0, 0, 256, 112);
    context.fillStyle = colour;
    context.fillRect(0, 0, 14, 112);
    context.fillStyle = '#44546a';
    context.textBaseline = 'middle';
    context.font = '26px system-ui, sans-serif';
    context.fillText(caption, 30, 24);
    context.fillStyle = '#191919';
    context.font = 'bold 58px system-ui, sans-serif';
    context.fillText(value, 30, 74);
    sign.texture.setSource(sign.canvas);
}

// What is drawn to show the forces on the bar. None of it is a body of Ammo.js:
// the arrow of a push, where the plan has the bar, and two signs. The arrow
// and the signs are drawn over everything else. All of it is made once and
// stays from world to world.
function createDisplay() {
    // Without lighting, like the lines of the physics shapes.
    const blue = surface('#1d4ed8', { wireframe: true });
    // The arrow ends on the bar and points along +Y of its node.
    const node = new pc.Entity('push-arrow');
    const head = drawn('push-head', 'cone', blue, overlayLayers[0]);
    head.setLocalScale(0.09, ARROW.head, 0.09);
    head.setLocalPosition(0, -ARROW.head / 2, 0);
    node.addChild(head);
    const shaft = drawn('push-shaft', 'cylinder', blue, overlayLayers[0]);
    node.addChild(shaft);
    node.enabled = false;
    app.root.addChild(node);
    const ghost = drawn('planned-bar', 'box', surface('#1d4ed8', { opacity: 0.22 }));
    ghost.setLocalScale(L.bar.length, L.bar.height, L.bar.width);
    ghost.enabled = false;
    app.root.addChild(ghost);
    return { arrow: node, shaft: shaft, ghost: ghost, pushSign: createSign('push-sign'), betweenSign: createSign('between-sign') };
}

function updateDisplay() {
    const bar = objects.bar.mesh;
    display.arrow.enabled = Boolean(push);
    display.pushSign.mesh.enabled = Boolean(push);
    if (push) {
        const force = new LeftHanded.Vector3(push.force[0], push.force[1], push.force[2]);
        const size = force.length();
        const direction = force.scale(1 / size);
        const length = Math.max(ARROW.least, size * ARROW.scale);
        // The arrow ends on the face of the bar that is pushed.
        const local = rotate(direction, bar.rotationQuaternion.conjugate());
        const half = [L.bar.length / 2, L.bar.height / 2, L.bar.width / 2];
        const reach = Math.min.apply(null, local.asArray().map(function (v, k) {
            return Math.abs(v) < 1e-6 ? Infinity : half[k] / Math.abs(v);
        }));
        const tip = bar.position.add(rotate(new LeftHanded.Vector3(push.along, 0, 0), bar.rotationQuaternion))
            .subtract(direction.scale(reach));
        display.arrow.setPosition(toPcVector(tip));
        display.arrow.setRotation(alignFromY(toPcVector(direction)));
        display.shaft.setLocalScale(0.035, length - ARROW.head, 0.035);
        display.shaft.setLocalPosition(0, -(length + ARROW.head) / 2, 0);
        const start = toPcVector(tip.subtract(direction.scale(length)));
        display.pushSign.mesh.setPosition(start.x, start.y + 0.26, start.z);
        writeSign(display.pushSign, 'push', size.toFixed(0) + ' N', '#1d4ed8');
    }
    display.ghost.enabled = yielding.whole;
    if (yielding.whole) {
        const plan = plannedBar(0);
        display.ghost.setPosition(toPcVector(plan));
        display.ghost.setRotation(toPcQuaternion(M.barRotation(plan)));
    }
    const shown = holders().length === 2 && scenario !== 'carry' && scenario !== 'push' && scenario !== 'hand';
    display.betweenSign.mesh.enabled = shown;
    if (shown) {
        const at = toPcVector(bar.position);
        display.betweenSign.mesh.setPosition(at.x, at.y + 0.34, at.z);
        const size = Math.hypot.apply(null, yielding.between.force);
        writeSign(display.betweenSign, 'hands pull', size.toFixed(0) + ' N', size > 10 ? '#dc2626' : '#16a34a');
    }
    // The signs turn to the camera: a plane shows its face along its +Y.
    for (const sign of [display.pushSign, display.betweenSign]) {
        sign.mesh.setRotation(new pc.Quat().mul2(camera.getRotation(), FACING));
    }
}

function millimetres(value) {
    return (value * 1000).toFixed(1) + ' mm';
}

function updateReadouts() {
    updateDisplay();
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    text('demo-stage', autoDemo ? scenarioSettings().label : 'Auto Demo is off: choose a scenario and run its program.');
    text('program-step', task.step ? (task.index + 1) + ' / ' + task.program.length + ': ' + task.step.label
        : task.state === 'DONE' ? 'done' : task.state === 'FAILED' ? 'failed' : '--');
    text('result', task.state === 'FAILED' ? 'FAILED: ' + task.failure
        : task.state === 'DONE' ? 'Done in ' + task.seconds.toFixed(1) + ' s' : task.busy ? 'running' : '--');
    text('counts', runs.done + ' / ' + runs.failed);
    for (const arm of [arms.A, arms.B]) {
        const id = 'arm-' + arm.key.toLowerCase();
        text(id + '-grasp', arm.grasp.state + (arm.target ? ' (' + arm.target + ')' : ''));
        text(id + '-slip', arm.grasp.anchor
            ? millimetres(arm.grasp.slip) + ' / ' + arm.grasp.turn.toFixed(1) + ' deg' : '--');
        text(id + '-error', millimetres(arm.toolError));
    }
    const bar = objects.bar.mesh;
    const position = bar.position;
    const plan = plannedBar(0);
    text('bar-off', holders().length === 2
        ? millimetres(Math.hypot(position.x - plan.x, position.y - plan.y, position.z - plan.z)) + ' / ' +
            quaternionAngle(bar.rotationQuaternion, toQuaternion(M.barRotation(plan))).toFixed(1) + ' deg' : '--');
    const both = holders().length === 2;
    const newtons = function (v) { return (Math.abs(v) < 0.05 ? 0 : v).toFixed(1); };
    text('yield-state', yielding.whole ? 'to each other and to a push' : yielding.inner ? 'to each other' : 'no');
    text('weighed', weighing && weighing.mass ? weighing.mass.toFixed(2) + ' kg' : '--');
    text('felt', yielding.whole && both ? yielding.outside.force.map(newtons).join(' / ') + ' N' : '--');
    text('given', yielding.whole && both ? yielding.off.shift.map(function (v) { return newtons(v * 1000); }).join(' / ') + ' mm' : '--');
    text('between', both ? newtons(Math.hypot.apply(null, yielding.between.force)) + ' N (most ' + newtons(stats.between) + ' N)' : '--');
    text('bar-tilt', objectTilt(objects.bar).toFixed(1) + ' deg');
    text('baton-bottom', (objectBottom(objects.baton) - L.trayHeight).toFixed(3) + ' m');
    text('both-seconds', stats.bothSeconds.toFixed(2) + ' s');
    text('arm-distance', isFinite(stats.nearestArms)
        ? armDistance().toFixed(2) + ' m (least ' + stats.nearestArms.toFixed(2) + ' m)' : '--');
    text('time', (physicsTicks * TIME_STEP).toFixed(1) + ' s');
    document.getElementById('run').disabled = autoDemo || task.busy;
}

function setDemo(enabled) {
    autoDemo = enabled;
    demoWait = 0;
    resetPending = false;
    document.getElementById('demo').checked = enabled;
}

function setPaused(value) {
    paused = value;
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

// Advances the simulation by one physics tick while paused.
function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    stepPhysics();
    draw();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const entry of bodies) {
        entry.overlay.enabled = visible;
    }
    syncShapes();
}

// The lines of the physics shapes follow their bodies.
function syncShapes() {
    if (!shapesVisible) {
        return;
    }
    for (const entry of bodies) {
        entry.overlay.setPosition(entry.entity.getPosition());
        entry.overlay.setRotation(entry.entity.getRotation());
    }
}

function shapeCount() {
    return bodies.filter(function (entry) { return entry.overlay.enabled; }).length;
}

function setGripForce(value) {
    gripForce = value;
}

// PlayCanvas sets the mass with the moments of inertia of its shape; the
// sample gives the body those of a solid box again.
function setBarMass(value) {
    barMass = value;
    const bar = objects.bar.body;
    bar.rigidbody.mass = value;
    setMassProperties(bar, value, unitInertia(bodies.find(function (entry) { return entry.entity === bar; }).shape));
}

function setStiffness(value) {
    stiffness = value;
    yielding.settings.stiffness = value;
}

function setHandPush(axis, value) {
    handPush[axis] = value;
}

function setLag(value) {
    lag = value;
}

function draw() {
    syncShapes();
    updateReadouts();
}

function startLoop() {
    manualMode = false;
    loop.reset();
}

function stopLoop() {
    manualMode = true;
}

// A new world. The Auto Demo keeps its count of programs from stage to stage.
// The camera returns to its start, as the new scene of the Babylon.js sample
// has a new camera.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
    }
    destroyEntity(worldRoot);
    worldRoot = null;
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
    gripForce = 35;
    barMass = L.bar.mass;
    stiffness = ForceYielding.defaults.stiffness;
    handPush = [0, 0, 0];
    loop.reset();
    orbit.reset();
    createWorld();
    syncControls();
}

function syncSliders() {
    const set = function (id, value, label) {
        document.getElementById(id).value = value;
        document.getElementById(id + '-value').textContent = label;
    };
    set('grip-force', gripForce, gripForce.toFixed(0) + ' N');
    set('bar-mass', barMass, barMass.toFixed(1) + ' kg');
    set('lag', lag, lag.toFixed(2) + ' s');
    set('stiffness', stiffness, stiffness.toFixed(0) + ' N/m');
    ['x', 'y', 'z'].forEach(function (axis, index) {
        set('push-' + axis, handPush[index], handPush[index].toFixed(0) + ' N');
    });
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('shapes').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    syncSliders();
    setDemo(autoDemo);
    setPhysicsShapes(true);
    updateReadouts();
}

function setupControls() {
    const select = document.getElementById('scenario');
    for (const entry of SCENARIOS) {
        const option = document.createElement('option');
        option.value = entry.key;
        option.textContent = entry.name;
        select.appendChild(option);
    }
    select.addEventListener('change', function (event) {
        scenario = event.target.value;
        resetSimulation();
    });
    document.getElementById('run').addEventListener('click', function () {
        if (task.state !== 'IDLE') {
            resetSimulation();
        }
        runProgram();
    });
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
    });
    document.getElementById('grip-force').addEventListener('input', function (event) {
        setGripForce(Number(event.target.value));
        syncSliders();
    });
    document.getElementById('bar-mass').addEventListener('input', function (event) {
        setBarMass(Number(event.target.value));
        syncSliders();
    });
    document.getElementById('lag').addEventListener('input', function (event) {
        setLag(Number(event.target.value));
        syncSliders();
    });
    document.getElementById('stiffness').addEventListener('input', function (event) {
        setStiffness(Number(event.target.value));
        syncSliders();
    });
    ['x', 'y', 'z'].forEach(function (axis, index) {
        document.getElementById('push-' + axis).addEventListener('input', function (event) {
            setHandPush(index, Number(event.target.value));
            syncSliders();
        });
    });
    document.getElementById('shapes').addEventListener('change', function (event) {
        setPhysicsShapes(event.target.checked);
    });
    document.getElementById('pause').addEventListener('click', function () {
        setPaused(!paused);
    });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', function () {
        autoDemo = true;
        resetSimulation();
    });
    syncControls();
}

function counts() {
    return {
        bodies: Object.keys(app.systems.rigidbody.store).length,
        collisions: Object.keys(app.systems.collision.store).length,
        joints: Object.keys(app.systems.joint.store).length,
        renderComponents: app.root.findComponents('render').length,
        entities: worldRoot ? worldRoot.children.length : 0,
        materials: materials.size,
        shapes: shapeCount()
    };
}

// The state and functions that tests/playcanvas-ammojs/dual_arm_robot.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    JOINT_SPECS: JOINT_SPECS,
    SCENARIOS: SCENARIOS,
    TURN_LIMIT: TURN_LIMIT,
    TRACKING_IK: TRACKING_IK,
    PLAYCANVAS_VERSION: PLAYCANVAS_VERSION,
    get app() { return app; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get autoDemo() { return autoDemo; },
    get paused() { return paused; },
    get physicsTicks() { return physicsTicks; },
    get task() { return task; },
    get arms() { return arms; },
    get objects() { return objects; },
    get fixtures() { return fixtures; },
    get stats() { return stats; },
    get armsTouch() { return armsTouch; },
    get runs() { return runs; },
    get gripForce() { return gripForce; },
    get barMass() { return barMass; },
    get lag() { return lag; },
    get stiffness() { return stiffness; },
    get handPush() { return handPush; },
    get yielding() { return yielding; },
    get weighing() { return weighing; },
    get shapesVisible() { return shapesVisible; },
    get resetPending() { return resetPending; },
    // One tick of the controller and of Ammo.js, and whether the frames of
    // the display advance the physics.
    world: {
        step: stepPhysics,
        get enabled() { return !paused; },
        get bodies() { return bodies.map(function (entry) { return entry.entity; }); }
    },
    setDemo: setDemo,
    resetSimulation: resetSimulation,
    setPhysicsShapes: setPhysicsShapes,
    shapeCount: shapeCount,
    startAngles: startAngles,
    toBaseFrame: toBaseFrame,
    commandPose: commandPose,
    physicalToolPose: physicalToolPose,
    commandAngles: commandAngles,
    getJointAngle: getJointAngle,
    objectTilt: objectTilt,
    objectBottom: objectBottom,
    touched: touched,
    armDistance: armDistance,
    setPaused: setPaused,
    stepOnce: stepOnce,
    setGripForce: setGripForce,
    setBarMass: setBarMass,
    setLag: setLag,
    setStiffness: setStiffness,
    setHandPush: setHandPush,
    wristReading: wristReading,
    nextStage: nextStage,
    updateReadouts: updateReadouts,
    startLoop: startLoop,
    stopLoop: stopLoop,
    // A frame of the display of `milliseconds`: the physics advances by whole
    // ticks of 1/240 s unless it is paused.
    advanceFrame: function (milliseconds) {
        if (!paused) {
            loop.advance(milliseconds / 1000);
        }
    },
    draw: draw,
    counts: counts
};

// The ArcRotateCamera of the Babylon.js sample: the angles alpha and beta and
// the distance are those of its left-handed frame, and the position is
// mirrored for PlayCanvas. Dragging turns the view as in Babylon.js.
function setupOrbitCamera() {
    let alpha = VIEW.alpha;
    let beta = VIEW.beta;
    let radius = VIEW.radius;
    let dragging = false;
    let previousX = 0;
    let previousY = 0;
    const target = toPcVector(VIEW.target);
    const update = function () {
        camera.setPosition(toPcVector(new LeftHanded.Vector3(
            VIEW.target.x + radius * Math.cos(alpha) * Math.sin(beta),
            VIEW.target.y + radius * Math.cos(beta),
            VIEW.target.z + radius * Math.sin(alpha) * Math.sin(beta))));
        camera.lookAt(target);
    };
    canvas.addEventListener('pointerdown', function (event) {
        dragging = true;
        previousX = event.clientX;
        previousY = event.clientY;
        canvas.setPointerCapture(event.pointerId);
    });
    canvas.addEventListener('pointermove', function (event) {
        if (!dragging) {
            return;
        }
        alpha -= (event.clientX - previousX) * 0.006;
        beta = clamp(beta - (event.clientY - previousY) * 0.006, 0.01, VIEW.maxBeta);
        previousX = event.clientX;
        previousY = event.clientY;
        update();
    });
    const stop = function () { dragging = false; };
    canvas.addEventListener('pointerup', stop);
    canvas.addEventListener('pointercancel', stop);
    canvas.addEventListener('wheel', function (event) {
        event.preventDefault();
        radius = clamp(radius * Math.exp(event.deltaY * 0.001), VIEW.minRadius, VIEW.maxRadius);
        update();
    }, { passive: false });
    update();
    return {
        reset: function () {
            alpha = VIEW.alpha;
            beta = VIEW.beta;
            radius = VIEW.radius;
            update();
        }
    };
}

// The camera, the two lights and the grid of 1 m; they stay from world to
// world.
function createStage() {
    // Two layers over the scene, each over the one before: the arrow of a push
    // and the signs.
    overlayLayers = ['Arrow', 'Signs'].map(function (name) {
        const layer = new pc.Layer({ name: name, clearDepthBuffer: true });
        app.scene.layers.push(layer);
        return layer;
    });
    const layers = app.scene.layers;
    camera = new pc.Entity('camera');
    camera.addComponent('camera', {
        clearColor: new pc.Color(0.97, 0.98, 0.99), fov: VIEW.fov / DEG, nearClip: 0.05, farClip: 100,
        layers: [layers.getLayerByName('World').id, layers.getLayerByName('Skybox').id].concat(
            overlayLayers.map(function (layer) { return layer.id; }))
    });
    app.root.addChild(camera);
    // The hemispheric light of the Babylon.js sample (0.7, ground 0.4) as an
    // ambient light, and its sun along (0.4, -1, 0.5).
    app.scene.ambientLight = new pc.Color(0.5, 0.5, 0.5);
    const sun = new pc.Entity('sun');
    sun.addComponent('light', {
        type: 'directional', color: pc.Color.WHITE, intensity: 0.8,
        castShadows: true, shadowBias: 0.2, shadowDistance: 16,
        normalOffsetBias: 0.03, shadowResolution: 2048
    });
    // A directional light of PlayCanvas shines along its -Y axis.
    sun.setRotation(alignFromY(toPcVector(new LeftHanded.Vector3(-0.4, 1, -0.5))));
    app.root.addChild(sun);
    const grid = new pc.Entity('grid-1m');
    const lineMaterial = surface('#a3b1c2');
    for (let i = -5; i <= 5; i++) {
        for (const along of ['x', 'z']) {
            const line = new pc.Entity('grid-' + along + '-' + i);
            line.addComponent('render', { type: 'box', material: lineMaterial, castShadows: false, receiveShadows: false });
            line.setLocalScale(along === 'x' ? 10 : 0.006, 0.002, along === 'x' ? 0.006 : 10);
            line.setPosition(along === 'x' ? 0 : i, 0.002, along === 'x' ? i : 0);
            grid.addChild(line);
        }
    }
    app.root.addChild(grid);
    orbit = setupOrbitCamera();
    display = createDisplay();
}

function resizeCanvas() {
    const bounds = canvas.parentElement.getBoundingClientRect();
    app.resizeCanvas(Math.round(bounds.width), Math.round(bounds.height));
}

async function init() {
    await loadAmmo();
    const graphics = await createApp(canvas, new URLSearchParams(location.search).get('renderer') || 'auto');
    app = graphics.app;
    device = graphics.device;
    app.start();
    configurePhysics(app, TIME_STEP);
    createStage();
    createWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    app.on('update', function (dt) {
        try {
            if (!manualMode && !paused) {
                loop.advance(dt);
            }
            draw();
        } catch (error) {
            manualMode = true;
            reportError(error);
        }
    });
    resizeCanvas();
    new ResizeObserver(resizeCanvas).observe(canvas.parentElement);
    window.addEventListener('resize', resizeCanvas);
    app.on('destroy', function () {
        materials.forEach(destroyMaterial);
    });
    setupControls();
    document.getElementById('status').textContent = (device.isWebGPU ? 'WebGPU' : 'WebGL 2') +
        ' | PlayCanvas ' + PLAYCANVAS_VERSION + ' | Ammo.js | Physics: 240 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
