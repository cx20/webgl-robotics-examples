import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    DEG, FixedStepLoop, RAPIER_VERSION, RHODONITE_VERSION, createApp, createFixed, createHinge,
    createMaterial, createMesh, createStage, disposeEntities, loadRapier, localPoint, mirrorPoint,
    mirrorRotation, quaternionInverse, quaternionMultiply, refreshEntities, render, rotateVector, setEntityPose
} from '../rhodonite-rapier-common.js?v=20261211a';

// The controller and Rapier step 960 times a second, four times as often as
// in the other samples: a torque controller has to be faster than the spring
// that it makes.
const TIME_STEP = 1 / 960;
const JOINT_SPECS = ArmModel.joints;
const TORQUE_LIMITS = JOINT_SPECS.map(function (spec) { return spec.torque; });
const P = ImpedancePrograms;
// Position control, as in the other samples: velocity command = command
// rate + gain * angle error, executed by the velocity motor of the joint.
const JOINT_GAIN = 6;
const JOINT_MAX_SPEED = 2.5;
// The damping of the velocity motor of Rapier in position control (N m s/rad):
// a stiff motor that pushes with at most the torque limit of the joint.
const MOTOR_DAMPING = 1e5;
// The natural frequency of the contacts of Rapier (Hz). A contact of Rapier
// is a spring whose stiffness is the mass of the body times the square of
// this frequency. With the 30 Hz of Rapier a finger of 0.15 kg sank 4.6 mm
// into the plate under 71 N, and the plate weighed 71 N where the spring of
// the tool pressed with 82 N.
const CONTACT_FREQUENCY = 240;
// The iterations of the solver of Rapier: 4 with 16 passes over the
// constraints in each, where Rapier has 4 with 1. With 1 pass the motors of
// the chain of joints give way under load: in position control (Stage 5) the
// plate weighed 84 N, with 16 passes 267 N. 16 iterations with 4 passes did as
// well and took three times as long.
const SOLVER = { iterations: 4, pgs: 16 };
// The arm shakes when its tool is faster than this (m/s), when a joint turns
// faster than this (rad/s), or when the torques of a program have been at
// their limits for longer than this (s).
const SHAKING = { tool: 3, joint: 20, saturated: 0.2 };
// The reading of the plate is smoothed with this time constant (s).
const PLATE_FILTER = 0.05;
// The joint rates are smoothed with this time constant (s).
const RATE_FILTER = 0.004;
const OBSTACLE_GROUP = 64;
// The lines of the collision shapes are drawn at this share of their colour.
const SHAPE_ALPHA = 0.3;
// The arrow of a push is this long for every newton (m), and never shorter
// than `least`; `head` is the length of its head.
const ARROW = { scale: 0.02, least: 0.18, head: 0.1 };
// The spring that is drawn between the tool and its target: a coil of this
// radius with this many turns, hidden when it is shorter than `least` (m).
const COIL = { radius: 0.036, wire: 0.0035, turns: 5, points: 120, least: 0.004 };
// The bar beside the plate that shows what the plate weighs: it stands on a
// post as high as the plate and is `scale` m high for every newton. Above
// `high` newtons it is red.
const GAUGE = { x: -1.48, z: -0.56, width: 0.09, scale: 0.0025, least: 0.004, high: 100 };
// A sign is 0.4 m wide in the scene, as the signs of the Babylon.js sample.
const SIGN = { width: 0.4, pixels: 256 };
const DEMO_START_SECONDS = 0.5;
const DEMO_PAUSE_SECONDS = 2.5;
const DEFAULTS = { stiffness: 400, ratio: 1 };
const SCENARIOS = [
    { key: 'float', name: 'Float', program: P.float,
        say: 'No spring: a push moves the tool, and it stays where it is left.',
        label: 'Stage 1: float. The torques hold the arm against gravity, and a damper of 40 N s/m slows the tool. A push of 4 N moves it at 0.1 m/s, and it stays where it is left.' },
    { key: 'spring', name: 'Spring', program: P.spring,
        say: 'A push of 20 N: a soft spring gives way by 100 mm, a stiff one by 10 mm.',
        label: 'Stage 2: spring. A push of 20 N moves the tool by 20 N / stiffness: 100 mm with 200 N/m along X, along Z and down, 10 mm with 2000 N/m.' },
    { key: 'touch', name: 'Touch', program: P.touch,
        say: 'On the plate the spring sets the force: 15 N when it is soft, 82 N when it is stiff.',
        label: 'Stage 3: touch. The target goes 30 mm into the plate. The tool stops on the plate, and the plate weighs stiffness x the distance to the target.' },
    { key: 'wipe', name: 'Wipe', program: P.wipe,
        say: 'The tool keeps its force of 28 N while it wipes across the plate.',
        label: 'Stage 4: wipe. The target is 20 mm inside the plate, so the tool presses with 28 N while it is drawn 0.3 m across.' },
    { key: 'position', name: 'Position control', program: P.position,
        say: 'Without the spring: position control presses as hard as the motors can.',
        label: 'Stage 5: position control. The same 30 mm with the joints driven in position: the arm presses as hard as its motors can.' },
    { key: 'too-stiff', name: 'Too stiff', program: function () { return P.tooStiff(TOO_STIFF); },
        say: 'A spring that is too stiff makes the arm shake.',
        label: 'Stage 6: too stiff. A spring of 500000 N/m asks for a damping of 2500 N s/m across the arm. Above about 150000 N/m the joints of Rapier no longer follow the controller, and the arm shakes.' }
];
// The stiffness of the last stage (N/m). The Babylon.js sample has 20000 N/m,
// which shakes Havok's chain of joints. The chain of Rapier holds 150000 N/m
// and shakes at 200000 N/m after 1.9 s, at 500000 N/m after 0.35 s.
const TOO_STIFF = 500000;

const canvas = document.getElementById('c');
const signs = { push: document.getElementById('push-sign'), plate: document.getElementById('plate-sign') };
// Entities that stay from world to world: the floor, its shape and the grid.
const staticEntities = [];
let app;
let stage;
let materials;
let floorShape;
let loop;
// The render passes over the scene: the spring, the target and the push are
// drawn over the arm, and the tool point over those.
let overlayPasses;
let world;
// Entities of the world, for each render pass.
let entities;
let shapes;
let arm;
let plate;
let fixtures;
let task;
let scenario = 'float';
let autoDemo = true;
let paused = false;
let shapesVisible = true;
let physicsTicks = 0;
let demoWait = 0;
let resetPending = false;
// Programs of the Auto Demo that ended well and badly, since the last Reset.
let runs = { done: 0, failed: 0 };
let mode;
let gains;
let ratio;
let target;
let move;
let push;
let manual;
let command;
let control1;
let stats;
let display;
// Functions that tests run after the controller, before each step of Rapier.
let hooks = [];
let manualMode = false;
let lastFrameTime = 0;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    loop?.stop();
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

// A point or a force of the arm model (the frame of the Babylon.js sample)
// in Rapier and Rhodonite, and back.
function toEngine(point) {
    return mirrorPoint({ x: point[0], y: point[1], z: point[2] });
}

function fromEngine(vector) {
    return [vector.x, vector.y, -vector.z];
}

function scale(vector, factor) {
    return { x: vector.x * factor, y: vector.y * factor, z: vector.z * factor };
}

function distance(a, b) {
    return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

// A rotation of the arm model, nine numbers row by row, as a quaternion.
function toQuaternion(r) {
    const m11 = r[0], m12 = r[1], m13 = r[2];
    const m21 = r[3], m22 = r[4], m23 = r[5];
    const m31 = r[6], m32 = r[7], m33 = r[8];
    const trace = m11 + m22 + m33;
    let s;
    if (trace > 0) {
        s = 0.5 / Math.sqrt(trace + 1);
        return { x: (m32 - m23) * s, y: (m13 - m31) * s, z: (m21 - m12) * s, w: 0.25 / s };
    }
    if (m11 > m22 && m11 > m33) {
        s = 2 * Math.sqrt(1 + m11 - m22 - m33);
        return { x: 0.25 * s, y: (m12 + m21) / s, z: (m13 + m31) / s, w: (m32 - m23) / s };
    }
    if (m22 > m33) {
        s = 2 * Math.sqrt(1 + m22 - m11 - m33);
        return { x: (m12 + m21) / s, y: 0.25 * s, z: (m23 + m32) / s, w: (m13 - m31) / s };
    }
    s = 2 * Math.sqrt(1 + m33 - m11 - m22);
    return { x: (m13 + m31) / s, y: (m23 + m32) / s, z: 0.25 * s, w: (m21 - m12) / s };
}

// The rotation that turns +Y onto a direction of unit length.
function alignFromY(direction) {
    if (direction.y < -0.999999) {
        return { x: 1, y: 0, z: 0, w: 0 };
    }
    const q = { x: direction.z, y: 0, z: -direction.x, w: 1 + direction.y };
    const length = Math.hypot(q.x, q.z, q.w);
    return { x: q.x / length, y: 0, z: q.z / length, w: q.w / length };
}

function setPose(entity, position, rotation) {
    entity.position = Rn.Vector3.fromCopy3(position.x, position.y, position.z);
    if (rotation) {
        entity.rotation = Rn.Quaternion.fromCopy4(rotation.x, rotation.y, rotation.z, rotation.w);
    }
}

function setScale(entity, x, y, z) {
    entity.scale = Rn.Vector3.fromCopy3(x, y, z);
}

function setVisible(entity, visible) {
    entity.getSceneGraph().isVisible = visible;
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

function createMaterials() {
    const engine = app.engine;
    materials = {
        floor: createMaterial(engine, '#8c96a3', { shadow: true }),
        grid: createMaterial(engine, '#a3b1c2', { lighting: false }),
        shape: createMaterial(engine, '#ff2bd6', { wireframe: true, opacity: SHAPE_ALPHA }),
        stand: createMaterial(engine, '#5f6b7a'),
        plate: createMaterial(engine, '#2f8f5b'),
        rose: createMaterial(engine, '#e11d48', { lighting: false }),
        blue: createMaterial(engine, '#1d4ed8', { lighting: false }),
        toolMarker: createMaterial(engine, '#111827', { lighting: false }),
        barLow: createMaterial(engine, '#f59e0b', { lighting: false }),
        barHigh: createMaterial(engine, '#dc2626', { lighting: false })
    };
    for (const body of ArmModel.bodies) {
        materials[body.name] = createMaterial(engine, body.color);
    }
}

// The lines of a wireframe, as pairs of points, as one entity.
function linesEntity(lines, material) {
    const primitive = Rn.Primitive.createPrimitive(app.engine, {
        attributes: [new Float32Array(lines)],
        attributeSemantics: [Rn.VertexAttribute.Position.XYZ],
        primitiveMode: Rn.PrimitiveMode.Lines,
        material: material
    });
    return Rn.MeshHelper.createShape(app.engine, primitive);
}

// The corners of a prism of `sides` sides along Y whose corners are `radius`
// from its axis, as the convex hulls of the Babylon.js sample.
function prismPoints(radius, height, sides) {
    const points = [];
    for (let i = 0; i < sides; i++) {
        const angle = i / sides * 2 * Math.PI;
        for (const y of [-height / 2, height / 2]) {
            points.push(radius * Math.cos(angle), y, radius * Math.sin(angle));
        }
    }
    return points;
}

// The wireframe of a prism: its two rims and its edges, 1 mm outside it, as
// the wireframes of rhodonite-rapier-common.js.
function prismLines(radius, height, sides) {
    const r = radius + 0.001 / Math.cos(Math.PI / sides);
    const y = height / 2 + 0.001;
    const lines = [];
    for (let i = 0; i < sides; i++) {
        const a = i / sides * 2 * Math.PI;
        const b = (i + 1) / sides * 2 * Math.PI;
        for (const side of [-y, y]) {
            lines.push(r * Math.cos(a), side, r * Math.sin(a), r * Math.cos(b), side, r * Math.sin(b));
        }
        lines.push(r * Math.cos(a), -y, r * Math.sin(a), r * Math.cos(a), y, r * Math.sin(a));
    }
    return lines;
}

// A body of Rapier with its mesh and the wireframe of its collision shape.
// `position` and `rotation` are in the frame of the arm model. A box is a
// cuboid; a round body is a convex hull of 16 sides, as in the Babylon.js
// sample, and keeps the mass properties of the cylinder. The bodies have no
// damping and do not fall asleep: what slows the arm is what the controller
// asks for.
function createBody(options) {
    const size = options.size;
    const position = toEngine(options.position);
    const rotation = mirrorRotation(options.rotation || { x: 0, y: 0, z: 0, w: 1 });
    const description = (options.mass > 0 ? RAPIER.RigidBodyDesc.dynamic() : RAPIER.RigidBodyDesc.fixed())
        .setTranslation(position.x, position.y, position.z)
        .setRotation(rotation)
        .setCanSleep(false)
        .setLinearDamping(0)
        .setAngularDamping(0);
    const body = world.createRigidBody(description);
    const collider = options.round
        ? RAPIER.ColliderDesc.convexHull(new Float32Array(prismPoints(size[0] / 2, size[1], 16)))
        : RAPIER.ColliderDesc.cuboid(size[0] / 2, size[1] / 2, size[2] / 2);
    collider.setFriction(options.friction).setRestitution(0)
        .setCollisionGroups(((options.group & 0xffff) << 16) | (options.mask & 0xffff));
    if (options.mass > 0) {
        const x = size[0] * size[0];
        const y = size[1] * size[1];
        const z = size[2] * size[2];
        const inertia = options.round
            ? [(3 * x / 4 + y) / 12, x / 8, (3 * x / 4 + y) / 12]
            : [(y + z) / 12, (x + z) / 12, (x + y) / 12];
        collider.setMassProperties(options.mass, { x: 0, y: 0, z: 0 },
            { x: inertia[0] * options.mass, y: inertia[1] * options.mass, z: inertia[2] * options.mass },
            { x: 0, y: 0, z: 0, w: 1 });
    }
    world.createCollider(collider, body);
    const mesh = options.round
        ? Rn.MeshHelper.createCylinder(app.engine, {
            radiusBottom: size[0] / 2, radiusTop: size[0] / 2, height: size[1], radialSegments: 48,
            material: options.material
        })
        : createMesh(app.engine, { type: 'box', size: { x: size[0], y: size[1], z: size[2] }, material: options.material });
    setEntityPose(mesh, body);
    entities[0].push(mesh);
    const shape = options.round
        ? linesEntity(prismLines(size[0] / 2, size[1], 16), materials.shape)
        : createMesh(app.engine, { type: 'box', size: { x: size[0], y: size[1], z: size[2] }, material: materials.shape });
    setEntityPose(shape, body);
    entities[0].push(shape);
    shapes.push({ entity: shape, body: body });
    return { name: options.name, body: body, mesh: mesh, shape: shape, mass: options.mass };
}

// The arm at the joint angles `angles`: a Rapier body for every body of the
// arm model, revolute impulse joints between the links and fixed joints in
// the hand. In impedance control the motors of the joints are switched off
// (setMode), and the joints pass on the torques of the controller.
function createArm(angles) {
    const boxes = ArmModel.boxes(angles);
    const frames = ArmModel.forward(angles).frames;
    const bodies = ArmModel.bodies.map(function (body, index) {
        const record = createBody({
            name: body.name, size: body.size, round: body.round, mass: body.mass, friction: 0.5,
            position: boxes[index].center, rotation: toQuaternion(boxes[index].rotation), material: materials[body.name],
            group: 1 << body.group,
            mask: OBSTACLE_GROUP | ArmModel.touches[body.group].reduce(function (mask, group) {
                return mask | 1 << group;
            }, 0)
        });
        record.group = body.group;
        return record;
    });
    const byName = function (name) {
        return bodies.find(function (body) { return body.name === name; });
    };
    const chain = ['base', 'rotating-base', 'upper-arm', 'forearm', 'wrist-yaw-link', 'wrist-pitch-link',
        'wrist-roll-link'].map(byName);
    const joints = JOINT_SPECS.map(function (spec, index) {
        const parent = chain[index];
        const child = chain[index + 1];
        const r = frames[index].rotation;
        // The axis of the joint is Y or Z of the frame of the joint. An axis
        // mirrors as a rotation axis does, so the angle of the Rapier joint
        // is the joint angle of the arm model.
        const axis = spec.axis === 'y' ? [r[1], r[4], r[7]] : [r[2], r[5], r[8]];
        const hinge = createHinge(world, {
            bodyA: parent.body, bodyB: child.body,
            position: toEngine(frames[index].position),
            axis: { x: -axis[0], y: -axis[1], z: axis[2] },
            limitMin: spec.min, limitMax: spec.max
        });
        return {
            spec: spec, joint: hinge.joint, parent: parent, child: child, torque: 0,
            // The axis in the frame of the parent body.
            axis: rotateVector({ x: -axis[0], y: -axis[1], z: axis[2] }, quaternionInverse(parent.body.rotation()))
        };
    });
    const fixed = [];
    const lock = function (parentName, childName) {
        const parent = byName(parentName);
        const child = byName(childName);
        fixed.push(createFixed(world, { bodyA: parent.body, bodyB: child.body, position: child.body.translation() }));
    };
    lock('wrist-roll-link', 'tool-flange');
    lock('tool-flange', 'gripper-palm');
    lock('gripper-palm', 'finger-left');
    lock('gripper-palm', 'finger-right');
    return { bodies: bodies, joints: joints, fixed: fixed, tool: byName('tool-flange') };
}

// The plate that weighs what presses on it. It is a body that slides up and
// down on a prismatic joint. A spring carries it: a force of stiffness * how
// far it is pressed down, less a damping, which control() puts on the body in
// every step. What presses on the plate is the force of that spring less the
// weight of the plate.
function createPlate() {
    const size = P.plate.size;
    const center = P.plate.center;
    const standHeight = center[1] - 0.06;
    const stand = createBody({
        name: 'plate-stand', size: [size[0] * 0.5, standHeight, size[2] * 0.5], mass: 0, friction: 0.5,
        position: [center[0], standHeight / 2, center[2]], material: materials.stand, group: OBSTACLE_GROUP, mask: 0x3f
    });
    const body = createBody({
        name: 'plate', size: size, mass: P.plate.mass, friction: 0.4, position: center, material: materials.plate,
        group: OBSTACLE_GROUP, mask: 0x3f
    });
    const anchor = toEngine(center);
    const data = RAPIER.JointData.prismatic(localPoint(stand.body, anchor), { x: 0, y: 0, z: 0 }, { x: 0, y: 1, z: 0 });
    data.limitsEnabled = true;
    data.limits = [-P.plate.travel, P.plate.travel];
    const slide = world.createImpulseJoint(data, stand.body, body.body, true);
    slide.setLimits(-P.plate.travel, P.plate.travel);
    slide.setContactsEnabled(false);
    return { record: body, body: body.body, mesh: body.mesh, stand: stand, slide: slide, force: 0, raw: 0 };
}

function freshStats() {
    return { marks: {}, watch: null, watched: {}, torqueShare: 0, saturated: 0, fastest: 0 };
}

function createWorld() {
    // The world has the gravity of the arm model. Rapier keeps the speed of a
    // slow body in a joint, so the weak gravity of the Babylon.js sample, which
    // every body took a million times over, is not needed.
    world = new RAPIER.World({ x: 0, y: -ArmDynamics.G, z: 0 });
    world.timestep = TIME_STEP;
    world.integrationParameters.contact_natural_frequency = CONTACT_FREQUENCY;
    world.integrationParameters.numSolverIterations = SOLVER.iterations;
    world.integrationParameters.numInternalPgsIterations = SOLVER.pgs;
    entities = [[], [], []];
    shapes = [];
    hooks = [];
    const floorBody = world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(0, -0.05, 0));
    world.createCollider(RAPIER.ColliderDesc.cuboid(5, 0.05, 5).setFriction(0.8).setRestitution(0)
        .setCollisionGroups((OBSTACLE_GROUP << 16) | 0x3f), floorBody);
    shapes.push({ entity: floorShape, body: floorBody });

    mode = 'impedance';
    ratio = DEFAULTS.ratio;
    gains = { stiffness: DEFAULTS.stiffness, damping: dampingFor(DEFAULTS.stiffness, DEFAULTS.ratio), turn: P.turn };
    target = { position: P.home.slice(), rotation: ArmModel.forward(ArmModel.down(P.home[0], P.home[1], P.home[2])).rotation,
        velocity: [0, 0, 0] };
    move = null;
    push = [0, 0, 0];
    manual = { push: [0, 0, 0], height: 0 };
    command = null;
    control1 = null;
    stats = freshStats();
    arm = createArm(ArmModel.down(P.home[0], P.home[1], P.home[2]));
    plate = createPlate();
    fixtures = [floorBody, plate.stand.body, plate.body];
    setMode('impedance');

    display = createDisplay();

    task = new ImpedanceTask({ begin: beginStep, finish: finishStep, trouble: stepTrouble, mark: markStep, ended: programEnded });
    refreshEntities(app, staticEntities.concat(entities[0]));
    overlayPasses.forEach(function (pass, index) {
        pass.clearEntities();
        pass.addEntities(entities[index + 1]);
    });
}

function getJointAngle(joint) {
    const relative = quaternionMultiply(quaternionInverse(joint.parent.body.rotation()), joint.child.body.rotation());
    const projection = relative.x * joint.axis.x + relative.y * joint.axis.y + relative.z * joint.axis.z;
    const angle = 2 * Math.atan2(projection, relative.w);
    return Math.atan2(Math.sin(angle), Math.cos(angle)) / DEG;
}

function measuredAngles() {
    return arm.joints.map(getJointAngle);
}

// The axis of a joint in Rapier.
function jointAxis(joint) {
    return rotateVector(joint.axis, joint.parent.body.rotation());
}

// What the controller reads of the joints, as encoders give it: the angles,
// and the rates (rad/s) as the change of the angles from step to step, behind
// a low-pass filter. The impulse joints of Rapier, like those of Havok, do not
// pass a torque on to the whole arm in one step: in the step after a torque on
// the base joint the rotating base turns 1.5 times as fast as the whole arm
// would, after one on the wrist pitch joint its link 2.1 times, after one on
// the elbow the forearm a quarter as fast, and the rest follows over the next
// steps. The filter leaves the damping the motion of the arm as a whole.
function readJoints(dt) {
    const now = measuredAngles();
    const last = arm.angles || now;
    const share = Math.min(1, dt / RATE_FILTER);
    arm.rates = now.map(function (angle, i) {
        const turned = Math.atan2(Math.sin((angle - last[i]) * DEG), Math.cos((angle - last[i]) * DEG));
        const before = arm.rates ? arm.rates[i] : 0;
        return before + (turned / dt - before) * share;
    });
    arm.angles = now;
    return { angles: now, rates: arm.rates };
}

// The tool point that Rapier has, in the frame of the arm model.
function physicalTool() {
    const body = arm.tool.body;
    const t = body.translation();
    const offset = rotateVector({ x: 0, y: 0.08, z: 0 }, body.rotation());
    return fromEngine({ x: t.x + offset.x, y: t.y + offset.y, z: t.z + offset.z });
}

// A torque on a joint for the next step: it turns the body beyond the joint
// one way and the body before it the other way. A force or a torque that is
// added to a body of Rapier stays until it is taken away; control() takes
// them all away before each step.
function addJointTorque(joint, torque) {
    const vector = scale(jointAxis(joint), torque);
    joint.child.body.addTorque(vector, true);
    if (joint.parent.mass > 0) {
        joint.parent.body.addTorque(scale(vector, -1), true);
    }
}

function applyTorque(joint, torque) {
    addJointTorque(joint, torque);
    joint.torque = torque;
}

function setMode(value) {
    mode = value;
    for (const joint of arm.joints) {
        // In impedance control the motors of Rapier are switched off.
        joint.joint.configureMotorVelocity(0, value === 'position' ? MOTOR_DAMPING : 0);
        joint.motorTorque = value === 'position' ? joint.spec.torque : 0;
        joint.joint.setMotorMaxForce(joint.motorTorque);
        joint.torque = 0;
    }
    command = value === 'position' ? measuredAngles() : null;
}

// The damping along X, Y and Z that gives a spring a damping ratio.
function dampingFor(stiffness, dampingRatio) {
    return P.toolMass.map(function (mass) {
        return ImpedanceController.damping(stiffness, dampingRatio, mass);
    });
}

function setStiffness(stiffness, dampingRatio, damping) {
    ratio = dampingRatio === undefined ? ratio : dampingRatio;
    gains.stiffness = stiffness;
    gains.damping = damping !== undefined ? damping.slice() : dampingFor(stiffness, ratio);
}

// The task asks for a step to be started.
function beginStep(step) {
    if (step.op === 'gain') {
        setStiffness(step.stiffness, step.ratio, step.damping);
    } else if (step.op === 'mode') {
        setMode(step.mode);
    } else if (step.op === 'move') {
        move = { from: target.position.slice(), to: step.to.slice(), seconds: step.seconds, elapsed: 0 };
    } else if (step.op === 'push') {
        push = step.force.slice();
    }
    if (step.watch) {
        stats.watch = { least: Infinity, most: -Infinity, sum: 0, count: 0, drag: 0 };
    }
}

function finishStep(step) {
    if (step.op === 'push') {
        push = [0, 0, 0];
    }
    if (step.watch && stats.watch) {
        stats.watched = Object.assign({ mean: stats.watch.sum / Math.max(1, stats.watch.count) }, stats.watch);
        stats.watch = null;
    }
}

function stepTrouble() {
    return control1 && (control1.speed > SHAKING.tool || control1.rate > SHAKING.joint ||
        stats.saturated * TIME_STEP > SHAKING.saturated) ? 'The arm shakes' : '';
}

// What is measured at a mark of the program.
function markStep(step) {
    stats.marks[step.name] = {
        seconds: task.seconds,
        stiffness: gains.stiffness,
        damping: gains.damping.slice(),
        target: target.position.slice(),
        tool: physicalTool(),
        // How far the tool is from its target, as the joints have it.
        offset: control1.offset.slice(),
        speed: control1.speed,
        plateForce: plate.force,
        plateRaw: plate.raw,
        torques: arm.joints.map(function (joint) { return joint.torque; })
    };
}

function programEnded(state) {
    push = [0, 0, 0];
    move = null;
    if (autoDemo) {
        runs[state === 'DONE' ? 'done' : 'failed']++;
    }
}

function runProgram() {
    stats = freshStats();
    task.run(scenarioSettings().program());
}

function smootherstep(value) {
    const x = clamp(value, 0, 1);
    return x * x * x * (x * (6 * x - 15) + 10);
}

// The spring of the plate, and what the plate weighs.
function updatePlate(dt) {
    const pressed = P.plate.center[1] - plate.body.translation().y;
    // The speed of the plate from where it was a step ago, as in the
    // Babylon.js sample.
    const speed = plate.pressed === undefined ? 0 : -(pressed - plate.pressed) / dt;
    plate.pressed = pressed;
    plate.body.addForce({ x: 0, y: P.plate.stiffness * pressed - P.plate.damping * speed, z: 0 }, true);
    plate.raw = P.plate.stiffness * pressed - P.plate.mass * ArmDynamics.G;
    plate.force += (plate.raw - plate.force) * Math.min(1, dt / PLATE_FILTER);
}

// One step of the controller, before each step of Rapier.
function control(dt) {
    // The forces and torques of the step before are taken away.
    for (const body of arm.bodies.concat([plate.record])) {
        if (body.mass > 0) {
            body.body.resetForces(true);
            body.body.resetTorques(true);
        }
    }
    const joints = readJoints(dt);
    const angles = joints.angles;
    const rates = joints.rates;
    const state = ImpedanceController.toolState(angles, rates);
    if (autoDemo && task.state === 'IDLE' && physicsTicks * TIME_STEP >= DEMO_START_SECONDS) {
        runProgram();
    }
    task.update(dt);
    // The target: on its line while a move is on, and where the sliders
    // put it when no program runs.
    const before = target.position.slice();
    if (move) {
        move.elapsed = Math.min(move.seconds, move.elapsed + dt);
        const blend = smootherstep(move.elapsed / move.seconds);
        target.position = move.from.map(function (value, k) { return value + (move.to[k] - value) * blend; });
        if (move.elapsed >= move.seconds) {
            move = null;
        }
    } else if (!task.busy && !autoDemo) {
        target.position = [P.home[0], P.home[1] + manual.height, P.home[2]];
    }
    target.velocity = target.position.map(function (value, k) { return (value - before[k]) / dt; });
    const force = task.busy ? push : autoDemo ? [0, 0, 0] : manual.push;
    if (force[0] || force[1] || force[2]) {
        arm.tool.body.addForceAtPoint(toEngine(force), toEngine(physicalTool()), true);
    }
    let wrench = [0, 0, 0, 0, 0, 0];
    let result = null;
    if (mode === 'impedance') {
        wrench = ImpedanceController.wrench(state, target, gains);
        result = ImpedanceController.torques(angles, wrench, TORQUE_LIMITS);
        arm.joints.forEach(function (joint, i) { applyTorque(joint, result.torques[i]); });
    } else {
        // Position control: the joint angles of the target pose are commanded.
        const wanted = ArmModel.down(target.position[0], target.position[1], target.position[2]);
        arm.joints.forEach(function (joint, i) {
            const rate = (wanted[i] - command[i]) / dt;
            command[i] = wanted[i];
            const velocity = clamp(rate * DEG + JOINT_GAIN * (command[i] - angles[i]) * DEG,
                -JOINT_MAX_SPEED, JOINT_MAX_SPEED);
            joint.joint.configureMotorVelocity(velocity, MOTOR_DAMPING);
        });
    }
    updatePlate(dt);
    const offset = state.position.map(function (value, k) { return value - target.position[k]; });
    control1 = {
        state: state, wrench: wrench, offset: offset, push: force,
        distance: Math.hypot(offset[0], offset[1], offset[2]),
        speed: Math.hypot(state.velocity[0], state.velocity[1], state.velocity[2]),
        rate: Math.max.apply(null, rates.map(Math.abs)),
        gravity: result ? result.gravity : ArmDynamics.gravity(angles),
        saturated: Boolean(result && result.saturated)
    };
    stats.fastest = Math.max(stats.fastest, control1.speed);
    if (result) {
        stats.torqueShare = Math.max(stats.torqueShare, Math.max.apply(null, result.torques.map(function (torque, i) {
            return Math.abs(torque) / TORQUE_LIMITS[i];
        })));
        stats.saturated += result.saturated ? 1 : 0;
    }
    if (stats.watch) {
        stats.watch.least = Math.min(stats.watch.least, plate.force);
        stats.watch.most = Math.max(stats.watch.most, plate.force);
        stats.watch.sum += plate.force;
        stats.watch.count++;
        stats.watch.drag = Math.max(stats.watch.drag, Math.hypot(offset[0], offset[2]));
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
    physicsTicks++;
}

// One tick: the controller, then a step of Rapier.
function stepPhysics(dt) {
    control(dt);
    for (const hook of hooks) {
        hook();
    }
    world.step();
}

function nextStage() {
    if (!resetPending) {
        return;
    }
    const index = SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    scenario = SCENARIOS[(index + 1) % SCENARIOS.length].key;
    resetSimulation(true);
}

// A sign for a number in the scene: an HTML label over the canvas that is
// 0.4 m wide where it stands, as the signs of the Babylon.js sample, which
// turn to the camera.
function createSign(element) {
    element.hidden = true;
    return { element: element, caption: element.querySelector('span'), value: element.querySelector('b'),
        position: null, visible: false, written: '' };
}

// Writes a sign: a small line that says what the number is, and the number.
function writeSign(sign, caption, value, colour) {
    const written = caption + '|' + value + '|' + colour;
    if (sign.written === written) {
        return;
    }
    sign.written = written;
    sign.caption.textContent = caption;
    sign.value.textContent = value;
    sign.element.style.borderLeftColor = colour;
}

// Where a point of the scene (in Rhodonite) is on the canvas, in pixels, and
// how many pixels a metre is there; null behind the camera.
function project(point) {
    const camera = stage.camera.getCamera();
    const eye = stage.camera.position;
    const forward = camera.direction;
    const length = Math.hypot(forward.x, forward.y, forward.z);
    const f = { x: forward.x / length, y: forward.y / length, z: forward.z / length };
    let right = { x: f.y * 0 - f.z * 1, y: f.z * 0 - f.x * 0, z: f.x * 1 - f.y * 0 };
    const rightLength = Math.hypot(right.x, right.y, right.z);
    right = { x: right.x / rightLength, y: right.y / rightLength, z: right.z / rightLength };
    const up = { x: right.y * f.z - right.z * f.y, y: right.z * f.x - right.x * f.z, z: right.x * f.y - right.y * f.x };
    const d = { x: point.x - eye.x, y: point.y - eye.y, z: point.z - eye.z };
    const depth = d.x * f.x + d.y * f.y + d.z * f.z;
    if (depth < 0.05) {
        return null;
    }
    const bounds = canvas.getBoundingClientRect();
    const half = Math.tan(camera.fovy * DEG / 2) * depth;
    const pixels = bounds.height / 2 / half;
    return {
        x: bounds.width / 2 + (d.x * right.x + d.y * right.y + d.z * right.z) * pixels,
        y: bounds.height / 2 - (d.x * up.x + d.y * up.y + d.z * up.z) * pixels,
        pixels: pixels
    };
}

function placeSign(sign) {
    const at = sign.visible && sign.position ? project(toEngine(sign.position)) : null;
    sign.element.hidden = !at;
    if (at) {
        const factor = SIGN.width * at.pixels / SIGN.pixels;
        sign.element.style.transform = 'translate(' + at.x.toFixed(1) + 'px, ' + at.y.toFixed(1) + 'px) scale(' +
            factor.toFixed(4) + ') translate(-50%, -50%)';
    }
}

// The points of a coil spring from one point to another, in the frame of the
// arm model. Its ends run out on the line between the two points.
function coilPoints(from, to) {
    const along = [to[0] - from[0], to[1] - from[1], to[2] - from[2]];
    const length = Math.hypot(along[0], along[1], along[2]);
    if (length > 1e-9) {
        along[0] /= length;
        along[1] /= length;
        along[2] /= length;
    } else {
        along[0] = 0;
        along[1] = 1;
        along[2] = 0;
    }
    const cross = function (a, b) {
        return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    };
    let side = cross(along, Math.abs(along[1]) > 0.9 ? [1, 0, 0] : [0, 1, 0]);
    const sideLength = Math.hypot(side[0], side[1], side[2]);
    side = side.map(function (value) { return value / sideLength; });
    const other = cross(along, side);
    const points = [];
    for (let i = 0; i <= COIL.points; i++) {
        const share = i / COIL.points;
        const radius = COIL.radius * Math.min(1, share / 0.08, (1 - share) / 0.08);
        const angle = share * COIL.turns * 2 * Math.PI;
        points.push([0, 1, 2].map(function (k) {
            return from[k] + along[k] * length * share + side[k] * radius * Math.cos(angle) + other[k] * radius * Math.sin(angle);
        }));
    }
    return points;
}

// What is drawn to show the spring and the forces. None of it is a body of
// Rapier. The tool point is inside the hand, so the spring, the target and the
// push are drawn over the arm, and the tool point and the signs over those.
function createDisplay() {
    const result = {};
    result.target = createMesh(app.engine, { type: 'sphere', radius: 0.023, widthSegments: 16, heightSegments: 12, material: materials.rose });
    entities[1].push(result.target);
    result.tool = createMesh(app.engine, { type: 'sphere', radius: 0.017, widthSegments: 16, heightSegments: 12, material: materials.toolMarker });
    entities[2].push(result.tool);
    // The spring between the tool point and its target: a short cylinder for
    // each piece of the coil.
    result.spring = { visible: false, pieces: [] };
    for (let i = 0; i < COIL.points; i++) {
        const piece = createMesh(app.engine, { type: 'cylinder', radius: COIL.wire, height: 1, radialSegments: 6, material: materials.rose });
        setVisible(piece, false);
        entities[1].push(piece);
        result.spring.pieces.push(piece);
    }
    // The arrow of a push: it starts on the tool point and points along the
    // push, away from the spring that holds against it.
    const shaft = createMesh(app.engine, { type: 'cylinder', radius: 0.0175, height: 1, radialSegments: 16, material: materials.blue });
    const head = Rn.MeshHelper.createCylinder(app.engine, {
        radiusBottom: 0.045, radiusTop: 0.0001, height: ARROW.head, radialSegments: 24, material: materials.blue
    });
    entities[1].push(shaft, head);
    result.push = { visible: false, shaft: shaft, head: head, start: null, direction: null, length: 0 };
    result.pushSign = createSign(signs.push);
    // What the plate weighs: a bar on a post beside the plate.
    const top = P.plate.center[1] + P.plate.size[1] / 2;
    const post = createMesh(app.engine, {
        type: 'box', size: { x: GAUGE.width * 0.4, y: top, z: GAUGE.width * 0.4 },
        position: toEngine([GAUGE.x, top / 2, GAUGE.z]), material: materials.stand
    });
    const foot = createMesh(app.engine, {
        type: 'box', size: { x: GAUGE.width * 1.6, y: 0.012, z: GAUGE.width * 1.6 },
        position: toEngine([GAUGE.x, top - 0.006, GAUGE.z]), material: materials.stand
    });
    // The bar is one of two boxes, orange or red, with the height of the bar.
    const low = createMesh(app.engine, { type: 'box', size: { x: GAUGE.width, y: 1, z: GAUGE.width }, material: materials.barLow });
    const high = createMesh(app.engine, { type: 'box', size: { x: GAUGE.width, y: 1, z: GAUGE.width }, material: materials.barHigh });
    entities[0].push(post, foot, low, high);
    result.bar = { low: low, high: high, height: GAUGE.least, bottom: top, material: 'low' };
    result.barBase = top;
    result.plateSign = createSign(signs.plate);
    return result;
}

// The spring, the push and what the plate weighs, as they are now.
function updateDisplay(tool) {
    const goal = target.position;
    setPose(display.target, toEngine(goal));
    setPose(display.tool, toEngine(tool));
    // In position control there is no spring to draw.
    const stretched = mode === 'impedance' && gains.stiffness > 0 && distance(tool, goal) > COIL.least;
    display.spring.visible = stretched;
    const points = stretched ? coilPoints(tool, goal).map(toEngine) : null;
    display.spring.pieces.forEach(function (piece, i) {
        setVisible(piece, stretched);
        if (stretched) {
            const a = points[i];
            const b = points[i + 1];
            const d = { x: b.x - a.x, y: b.y - a.y, z: b.z - a.z };
            const length = Math.max(1e-6, Math.hypot(d.x, d.y, d.z));
            setPose(piece, { x: (a.x + b.x) / 2, y: (a.y + b.y) / 2, z: (a.z + b.z) / 2 },
                alignFromY(scale(d, 1 / length)));
            setScale(piece, 1, length + COIL.wire, 1);
        }
    });
    const force = control1 ? control1.push : [0, 0, 0];
    const size = Math.hypot(force[0], force[1], force[2]);
    const pushing = size > 1e-9;
    display.push.visible = pushing;
    display.pushSign.visible = pushing;
    setVisible(display.push.shaft, pushing);
    setVisible(display.push.head, pushing);
    if (pushing) {
        const direction = force.map(function (value) { return value / size; });
        const length = Math.max(ARROW.least, size * ARROW.scale);
        const along = function (metres) {
            return toEngine(tool.map(function (value, k) { return value + direction[k] * metres; }));
        };
        const turn = alignFromY(toEngine(direction));
        display.push.start = tool.slice();
        display.push.direction = direction;
        display.push.length = length;
        setPose(display.push.shaft, along((length - ARROW.head) / 2), turn);
        setScale(display.push.shaft, 1, length - ARROW.head, 1);
        setPose(display.push.head, along(length - ARROW.head / 2), turn);
        display.pushSign.position = tool.map(function (value, k) { return value + direction[k] * (length + 0.16); });
        writeSign(display.pushSign, 'push', size.toFixed(0) + ' N', '#1d4ed8');
    }
    const weight = Math.max(0, plate.force);
    const height = Math.max(GAUGE.least, weight * GAUGE.scale);
    const red = weight > GAUGE.high;
    display.bar.height = height;
    display.bar.material = red ? 'high' : 'low';
    for (const box of [display.bar.low, display.bar.high]) {
        setVisible(box, (box === display.bar.high) === red);
        setPose(box, toEngine([GAUGE.x, display.barBase + height / 2, GAUGE.z]));
        setScale(box, 1, height, 1);
    }
    display.plateSign.visible = true;
    display.plateSign.position = [GAUGE.x, display.barBase + height + 0.13, GAUGE.z];
    writeSign(display.plateSign, 'on the plate', weight.toFixed(weight < 99.95 ? 1 : 0) + ' N', red ? '#dc2626' : '#f59e0b');
}

function updateReadouts() {
    const tool = physicalTool();
    updateDisplay(tool);
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    // A number with one digit after the point, and no "-0.0".
    const fixed = function (value) {
        return (Math.abs(value) < 0.05 ? 0 : value).toFixed(1);
    };
    text('demo-stage', autoDemo ? scenarioSettings().label : 'Auto Demo is off: move the sliders, or run the program of a scenario.');
    text('program-step', task.step ? (task.index + 1) + ' / ' + task.program.length + ': ' + task.step.label
        : task.state === 'DONE' ? 'done' : task.state === 'FAILED' ? 'failed' : '--');
    text('result', task.state === 'FAILED' ? 'FAILED: ' + task.failure
        : task.state === 'DONE' ? 'Done in ' + task.seconds.toFixed(1) + ' s' : task.busy ? 'running' : '--');
    text('counts', runs.done + ' / ' + runs.failed);
    text('mode', mode === 'impedance' ? 'impedance: torques' : 'position: velocity motors');
    text('gains', mode === 'impedance'
        ? gains.stiffness.toFixed(0) + ' N/m, ' + gains.damping.map(function (value) {
            return value.toFixed(0);
        }).join(' / ') + ' N s/m' : '--');
    if (control1) {
        const offset = control1.offset;
        text('offset', (control1.distance * 1000).toFixed(1) + ' mm (' + offset.map(function (value) {
            return fixed(value * 1000);
        }).join(' / ') + ')');
        text('spring-force', mode === 'impedance'
            ? Math.hypot(control1.wrench[0], control1.wrench[1], control1.wrench[2]).toFixed(1) + ' N' : '--');
        text('push-force', control1.push.map(function (value) { return value.toFixed(0); }).join(' / ') + ' N');
        text('gravity', control1.gravity.map(fixed).join(' / ') + ' N m');
        text('torques', mode === 'impedance'
            ? arm.joints.map(function (joint) { return fixed(joint.torque); }).join(' / ') + ' N m' +
                (control1.saturated ? ' (at a limit)' : '') : '--');
    }
    text('plate-force', fixed(plate.force) + ' N');
    // The same in large, over the picture.
    const index = SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    text('hud-stage', autoDemo ? 'Stage ' + (index + 1) + ' of ' + SCENARIOS.length + ': ' + scenarioSettings().name
        : task.busy ? scenarioSettings().name : 'Your settings');
    text('hud-say', task.state === 'FAILED' ? 'Failed: ' + task.failure + '.'
        : autoDemo || task.busy ? scenarioSettings().say : 'Push the tool with the sliders, or lower the target onto the plate.');
    text('hud-offset', control1 ? (control1.distance * 1000).toFixed(0) + ' mm' : '--');
    text('hud-force', fixed(Math.max(0, plate.force)) + ' N');
    text('time', (physicsTicks * TIME_STEP).toFixed(1) + ' s');
    document.getElementById('run').disabled = autoDemo || task.busy;
    for (const id of ['stiffness', 'ratio', 'push-x', 'push-y', 'push-z', 'height']) {
        document.getElementById(id).disabled = autoDemo || task.busy;
    }
}

// The meshes and wireframes where Rapier has the bodies, the readouts and the
// signs, and a frame.
function draw() {
    for (const body of arm.bodies) {
        setEntityPose(body.mesh, body.body);
    }
    setEntityPose(plate.mesh, plate.body);
    for (const shape of shapes) {
        setEntityPose(shape.entity, shape.body);
    }
    updateReadouts();
    placeSign(display.pushSign);
    placeSign(display.plateSign);
    render(app);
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
    stepPhysics(TIME_STEP);
    draw();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const shape of shapes) {
        setVisible(shape.entity, visible);
    }
}

// A new world. The Auto Demo keeps its count of programs from stage to stage.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
    }
    app.renderPass.clearEntities();
    overlayPasses.forEach(function (pass) { pass.clearEntities(); });
    entities.forEach(function (list) { disposeEntities(app.engine, list); });
    world.free();
    loop.reset();
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
    createWorld();
    syncControls();
}

function syncSliders() {
    const set = function (id, value, label) {
        document.getElementById(id).value = value;
        document.getElementById(id + '-value').textContent = label;
    };
    set('stiffness', gains.stiffness, gains.stiffness.toFixed(0) + ' N/m');
    set('ratio', ratio, ratio.toFixed(2));
    set('push-x', manual.push[0], manual.push[0].toFixed(0) + ' N');
    set('push-y', manual.push[1], manual.push[1].toFixed(0) + ' N');
    set('push-z', manual.push[2], manual.push[2].toFixed(0) + ' N');
    set('height', manual.height * 1000, (manual.height * 1000).toFixed(0) + ' mm');
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('shapes').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    syncSliders();
    setDemo(autoDemo);
    setPhysicsShapes(true);
    draw();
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
    document.getElementById('stiffness').addEventListener('input', function (event) {
        setStiffness(Number(event.target.value));
        syncSliders();
    });
    document.getElementById('ratio').addEventListener('input', function (event) {
        setStiffness(gains.stiffness, Number(event.target.value));
        syncSliders();
    });
    ['push-x', 'push-y', 'push-z'].forEach(function (id, k) {
        document.getElementById(id).addEventListener('input', function (event) {
            manual.push[k] = Number(event.target.value);
            syncSliders();
        });
    });
    document.getElementById('height').addEventListener('input', function (event) {
        manual.height = Number(event.target.value) / 1000;
        syncSliders();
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
        stage.resetCamera();
        resetSimulation();
    });
    syncControls();
}

function createStaticScene() {
    const floor = createMesh(app.engine, {
        type: 'box', size: { x: 10, y: 0.10, z: 10 }, position: { x: 0, y: -0.05, z: 0 }, material: materials.floor
    });
    staticEntities.push(floor);
    // The floor is a physics shape too.
    floorShape = createMesh(app.engine, {
        type: 'box', size: { x: 10, y: 0.10, z: 10 }, position: { x: 0, y: -0.05, z: 0 }, material: materials.shape
    });
    staticEntities.push(floorShape);
    for (let i = -5; i <= 5; i++) {
        staticEntities.push(createMesh(app.engine, {
            type: 'box', size: { x: 0.008, y: 0.004, z: 10 }, position: { x: i, y: 0.002, z: 0 }, material: materials.grid
        }));
        staticEntities.push(createMesh(app.engine, {
            type: 'box', size: { x: 10, y: 0.004, z: 0.008 }, position: { x: 0, y: 0.002, z: i }, material: materials.grid
        }));
    }
}

function counts() {
    return {
        bodies: world.bodies.len(),
        colliders: world.colliders.len(),
        impulseJoints: world.impulseJoints.len(),
        entities: staticEntities.length + entities.reduce(function (sum, list) { return sum + list.length; }, 0),
        shapes: shapes.filter(function (shape) { return shape.entity.getSceneGraph().isVisible; }).length
    };
}

// The state and functions that tests/rhodonite-rapier/impedance_control.js
// uses. Positions, forces and offsets are in the frame of the Babylon.js
// sample, as arrays, unless they belong to Rapier or Rhodonite.
window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    ARROW: ARROW,
    COIL: COIL,
    GAUGE: GAUGE,
    SCENARIOS: SCENARIOS,
    TORQUE_LIMITS: TORQUE_LIMITS,
    TOO_STIFF: TOO_STIFF,
    MOTOR_DAMPING: MOTOR_DAMPING,
    CONTACT_FREQUENCY: CONTACT_FREQUENCY,
    SOLVER: SOLVER,
    P: P,
    RAPIER: RAPIER,
    Rn: Rn,
    RHODONITE_VERSION: RHODONITE_VERSION,
    RAPIER_VERSION: RAPIER_VERSION,
    get app() { return app; },
    get world() { return world; },
    get stage() { return stage; },
    get arm() { return arm; },
    get plate() { return plate; },
    get fixtures() { return fixtures; },
    get task() { return task; },
    get stats() { return stats; },
    set stats(value) { stats = value; },
    get control1() { return control1; },
    get gains() { return gains; },
    get manual() { return manual; },
    get target() { return target; },
    get mode() { return mode; },
    get ratio() { return ratio; },
    get runs() { return runs; },
    get physicsTicks() { return physicsTicks; },
    get paused() { return paused; },
    get shapesVisible() { return shapesVisible; },
    get autoDemo() { return autoDemo; },
    get resetPending() { return resetPending; },
    get display() { return display; },
    get hooks() { return hooks; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get renderer() { return app.renderer; },
    toEngine: toEngine,
    fromEngine: fromEngine,
    project: project,
    step: function () { stepPhysics(TIME_STEP); },
    setDemo: setDemo,
    resetSimulation: resetSimulation,
    setPhysicsShapes: setPhysicsShapes,
    runProgram: runProgram,
    freshStats: freshStats,
    measuredAngles: measuredAngles,
    physicalTool: physicalTool,
    jointAxis: jointAxis,
    addJointTorque: addJointTorque,
    setStiffness: setStiffness,
    updateReadouts: updateReadouts,
    coilPoints: coilPoints,
    setPaused: setPaused,
    stepOnce: stepOnce,
    nextStage: nextStage,
    scenarioSettings: scenarioSettings,
    draw: draw,
    counts: counts,
    advanceFrame: function (milliseconds) {
        const wasRunning = loop.running;
        loop.start();
        if (!paused) {
            loop.advance(milliseconds / 1000);
        }
        if (!wasRunning) {
            loop.stop();
        }
    },
    stopLoop: function () {
        manualMode = true;
        loop.stop();
    },
    startLoop: function () {
        manualMode = false;
        loop.start();
    }
};

async function init() {
    await loadRapier();
    app = await createApp(canvas, new URLSearchParams(location.search).get('renderer') || 'auto');
    // The camera of the Babylon.js sample: alpha -1.3, beta 1.22, radius 3
    // around (-1.0, 0.95, 0), 2 to 16 m away.
    stage = createStage(app, canvas, { alpha: -1.3, beta: 1.22, radius: 3.0, target: [-1.0, 0.95, 0], fov: 0.8,
        nearest: 2, farthest: 16 });
    overlayPasses = [0, 1].map(function () {
        const pass = new Rn.RenderPass(app.engine);
        pass.toClearColorBuffer = false;
        pass.toClearDepthBuffer = true;
        return pass;
    });
    app.expression.addRenderPasses(overlayPasses);
    createMaterials();
    createStaticScene();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    createWorld();
    setupControls();
    document.getElementById('status').textContent = app.renderer + ' | Rhodonite ' + RHODONITE_VERSION +
        ' | Rapier ' + RAPIER_VERSION + ' | Physics: 960 Hz';
    document.getElementById('controls').disabled = false;
    app.engine.startRenderLoop(function (time) {
        try {
            if (lastFrameTime === 0) {
                lastFrameTime = time;
            }
            const delta = Math.min((time - lastFrameTime) / 1000, 0.1);
            lastFrameTime = time;
            if (!manualMode && !paused) {
                loop.advance(delta);
            }
            draw();
        } catch (error) {
            reportError(error);
        }
    });
}

init().catch(reportError);
