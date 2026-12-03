import * as pc from 'playcanvas';
import {
    FixedStepLoop, PLAYCANVAS_VERSION, alignFromY, configurePhysics, createApp, destroyEntity, destroyMaterial,
    loadAmmo, material
} from '../ammo-common.js?v=20261202b';

// The controller and Ammo step 960 times a second, four times as often as
// in the other samples: a torque controller has to be faster than the spring
// that it makes.
const TIME_STEP = 1 / 960;
const DEG = Math.PI / 180;
const JOINT_SPECS = ArmModel.joints;
const TORQUE_LIMITS = JOINT_SPECS.map(function (spec) { return spec.torque; });
const P = ImpedancePrograms;
// Iterations of the Bullet solver. The arm is a chain of six hinges and four
// fixed joints, and Bullet solves them one after the other in every
// iteration: with fewer iterations a torque reaches the far end of the chain
// later (see SOLVER_ITERATIONS in the report of the tests).
const SOLVER_ITERATIONS = 50;
// Position control, as in the other samples: velocity command = command
// rate + gain * angle error, executed by the velocity motor of the hinge.
const JOINT_GAIN = 6;
const JOINT_MAX_SPEED = 2.5;
// The arm shakes when its tool is faster than this (m/s), when a joint turns
// faster than this (rad/s), or when the torques of a program have been at
// their limits for longer than this (s).
const SHAKING = { tool: 3, joint: 20, saturated: 0.2 };
// The reading of the plate is smoothed with this time constant (s).
const PLATE_FILTER = 0.05;
// The joint rates are smoothed with this time constant (s).
const RATE_FILTER = 0.004;
const OBSTACLE_GROUP = 64;
// Bullet multiplies the frictions of two bodies where Havok takes the smaller
// one. The plate has the friction of the contact, 0.4, and the bodies of the
// arm 1.
const FRICTION = { arm: 1, plate: 0.4, stand: 0.5, floor: 0.8 };
// The bodies are the boxes and cylinders of Ammo. The Babylon.js sample has
// convex hulls of them, which Havok needs; in Ammo a hull with its margin has
// rounded edges, and the force on the plate wavered by 1.3 N while the tool
// wiped across it, where on boxes it wavers by 0.3 N.
//
// Where the fingers press on the plate, the tool trembles in Ammo: each
// finger has four contact points on the plate, and the solver moves the load
// between them from step to step. The fingers move at up to 50 mm/s for
// single steps, the tool wanders by about 0.5 mm, and the speed that the
// controller reads is about 5 mm/s on the mean, where Havok holds the tool
// within 1 mm/s. Hulls, more solver iterations, other ERP and CFM, split
// impulse, a full warm start and a plate that does not move all tremble the
// same; a plate without friction trembles half as much.
// The lines of the collision shapes are drawn at this share of their colour.
const SHAPE_ALPHA = 0.3;
// The arrow of a push is this long for every newton (m), and never shorter
// than `least`; `head` is the length of its head.
const ARROW = { scale: 0.02, least: 0.18, head: 0.1 };
// The spring that is drawn between the tool and its target: a coil of this
// radius with this many turns, hidden when it is shorter than `least` (m).
const COIL = { radius: 0.036, wire: 0.0035, turns: 5, points: 120, least: 0.004, sides: 8 };
// The bar beside the plate that shows what the plate weighs: it stands on a
// post as high as the plate and is `scale` m high for every newton. Above
// `high` newtons it is red.
const GAUGE = { x: -1.48, z: -0.56, width: 0.09, scale: 0.0025, least: 0.004, high: 100 };
const DEMO_START_SECONDS = 0.5;
const DEMO_PAUSE_SECONDS = 2.5;
const DEFAULTS = { stiffness: 400, ratio: 1 };
// The stiffness of the last stage (N/m). The Babylon.js sample has 20000 N/m,
// which shakes Havok's chain of joints. The hinges of Ammo hold 1000000 N/m
// and shake with 1500000 N/m: there, only the step of the controller and the
// filter of the joint rates limit the spring, as in the three.js + PhysX port.
const TOO_STIFF = 5000000;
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
        label: 'Stage 6: too stiff. A spring of 5000000 N/m would swing the tool 200 times a second. Above about 1000000 N/m the swing is too fast for a controller that reads the joints 960 times a second, and the arm shakes.' }
];
// The camera of the Babylon.js sample: an ArcRotateCamera around `target`
// (alpha and beta in rad) with a vertical field of view of 0.8 rad.
const VIEW = { alpha: -1.3, beta: 1.22, radius: 3.0, target: [-1.0, 0.95, 0], fov: 0.8,
    radiusLimits: [2, 16], betaLimits: [0.01, Math.PI / 2.02] };
// The body of the arm before each body that a fixed joint holds.
const LOCKS = [['wrist-roll-link', 'tool-flange'], ['tool-flange', 'gripper-palm'], ['gripper-palm', 'finger-left'],
    ['gripper-palm', 'finger-right']];

const canvas = document.getElementById('c');
let app;
let device;
let camera;
let orbit;
let loop;
let manualMode = false;
let resizeObserver;
const materials = {};
// What is drawn over the scene: the spring, the target and the push over the
// arm, and the tool point and the signs over those.
let overlayLayers;
let worldRoot;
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
// Functions that the tests run after the controller, before each step.
const before = [];
// Scratch objects of Ammo, made once.
let scratch = null;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    if (loop) {
        loop.stop();
    }
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

// The arm model, the programs and every number of the panel keep the
// left-handed frame of the Babylon.js sample. PlayCanvas and Ammo are
// right-handed, so the scene is the Babylon.js scene mirrored in Z: a point,
// a force or a velocity (x, y, z) there is (x, y, -z) here. A turn about the
// axis (x, y, z) there is a turn about (-x, -y, z) here by the same angle, so
// the joint angles and the joint torques are those of the Babylon.js sample.
function scenePoint(x, y, z) {
    return new pc.Vec3(x, y, -z);
}

function toScene(point) {
    return new pc.Vec3(point[0], point[1], -point[2]);
}

function toLeft(vector) {
    return [vector.x, vector.y, -vector.z];
}

// A rotation of the arm model, nine numbers row by row, in the scene: the
// mirrored matrix M r M with M = diag(1, 1, -1), as a quaternion.
function sceneRotation(r) {
    const m11 = r[0], m12 = r[1], m13 = -r[2];
    const m21 = r[3], m22 = r[4], m23 = -r[5];
    const m31 = -r[6], m32 = -r[7], m33 = r[8];
    const trace = m11 + m22 + m33;
    let s;
    if (trace > 0) {
        s = 0.5 / Math.sqrt(trace + 1);
        return new pc.Quat((m32 - m23) * s, (m13 - m31) * s, (m21 - m12) * s, 0.25 / s).normalize();
    }
    if (m11 > m22 && m11 > m33) {
        s = 2 * Math.sqrt(1 + m11 - m22 - m33);
        return new pc.Quat(0.25 * s, (m12 + m21) / s, (m13 + m31) / s, (m32 - m23) / s).normalize();
    }
    if (m22 > m33) {
        s = 2 * Math.sqrt(1 + m22 - m11 - m33);
        return new pc.Quat((m12 + m21) / s, 0.25 * s, (m23 + m32) / s, (m13 - m31) / s).normalize();
    }
    s = 2 * Math.sqrt(1 + m33 - m11 - m22);
    return new pc.Quat((m13 + m31) / s, (m23 + m32) / s, 0.25 * s, (m21 - m12) / s).normalize();
}

// The axis of a joint in the frame of the body before it, in the scene: Y of
// the Babylon.js sample is -Y here, Z stays Z.
function localAxis(spec) {
    return spec.axis === 'y' ? new pc.Vec3(0, -1, 0) : new pc.Vec3(0, 0, 1);
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

function colorMaterial(hex) {
    if (!materials[hex]) {
        materials[hex] = material(device, hex);
    }
    return materials[hex];
}

// A material without lighting, for what is only drawn.
function unlit(hex) {
    const key = 'unlit' + hex;
    if (!materials[key]) {
        const result = new pc.StandardMaterial();
        result.diffuse = new pc.Color(0, 0, 0);
        result.specular = new pc.Color(0, 0, 0);
        const value = colorMaterial(hex).diffuse;
        result.emissive = new pc.Color(value.r, value.g, value.b);
        result.useLighting = false;
        result.update();
        materials[key] = result;
    }
    return materials[key];
}

// The place and rotation of a body as Bullet has it.
function bodyPose(body) {
    const transform = body.getWorldTransform();
    const origin = transform.getOrigin();
    const rotation = transform.getRotation();
    return {
        position: new pc.Vec3(origin.x(), origin.y(), origin.z()),
        rotation: new pc.Quat(rotation.x(), rotation.y(), rotation.z(), rotation.w())
    };
}

function btVector(vector) {
    return new Ammo.btVector3(vector.x, vector.y, vector.z);
}

// A frame of a joint in the frame of a body: `point` and `rotation` in the
// scene.
function bodyFrame(pose, point, rotation) {
    const inverse = pose.rotation.clone().invert();
    const local = inverse.transformVector(point.clone().sub(pose.position));
    const turn = new pc.Quat().mul2(inverse, rotation);
    const frame = new Ammo.btTransform();
    frame.setIdentity();
    const origin = btVector(local);
    const quaternion = new Ammo.btQuaternion(turn.x, turn.y, turn.z, turn.w);
    frame.setOrigin(origin);
    frame.setRotation(quaternion);
    Ammo.destroy(origin);
    Ammo.destroy(quaternion);
    return frame;
}

// A body: an entity with a collision shape and a rigid body of Ammo, a mesh
// and the wireframe of its shape. `inertia` (kg m^2) replaces the moments
// that Ammo works out from the shape. A body of mass 0 does not move.
function createBody(options) {
    const size = options.size;
    const entity = new pc.Entity(options.name);
    entity.setPosition(options.position);
    entity.setRotation(options.rotation || new pc.Quat());
    entity.addComponent('collision', options.round
        ? { type: 'cylinder', radius: size[0] / 2, height: size[1], axis: 1 }
        : { type: 'box', halfExtents: new pc.Vec3(size[0] / 2, size[1] / 2, size[2] / 2) });
    const scale = new pc.Vec3(size[0], size[1], options.round ? size[0] : size[2]);
    const type = options.round ? 'cylinder' : 'box';
    const mesh = new pc.Entity(options.name + '-mesh');
    mesh.addComponent('render', { type: type, material: colorMaterial(options.color) });
    mesh.setLocalScale(scale);
    mesh.render.castShadows = options.castShadows !== false;
    mesh.render.receiveShadows = Boolean(options.receiveShadows);
    entity.addChild(mesh);
    const overlay = new pc.Entity(options.name + '-shape');
    overlay.addComponent('render', { type: type, material: materials.shape });
    overlay.setLocalScale(scale);
    overlay.render.renderStyle = pc.RENDERSTYLE_WIREFRAME;
    overlay.render.castShadows = false;
    overlay.render.receiveShadows = false;
    overlay.enabled = shapesVisible;
    entity.addChild(overlay);
    worldRoot.addChild(entity);
    entity.addComponent('rigidbody', {
        type: options.mass > 0 ? 'dynamic' : 'static', mass: options.mass, friction: options.friction,
        restitution: 0, linearDamping: 0, angularDamping: 0
    });
    entity.rigidbody.group = options.group;
    entity.rigidbody.mask = options.mask;
    const body = entity.rigidbody.body;
    if (options.mass > 0) {
        const x = size[0] * size[0];
        const y = size[1] * size[1];
        const z = size[2] * size[2];
        // The moments of inertia of the box or the cylinder, which the model
        // of the controller (ArmDynamics) has too.
        const moments = options.round
            ? [(3 * x / 4 + y) / 12, x / 8, (3 * x / 4 + y) / 12]
            : [(y + z) / 12, (x + z) / 12, (x + y) / 12];
        const inertia = new Ammo.btVector3(options.mass * moments[0], options.mass * moments[1], options.mass * moments[2]);
        body.setMassProps(options.mass, inertia);
        body.updateInertiaTensor();
        Ammo.destroy(inertia);
        body.setDamping(0, 0);
        body.setActivationState(pc.BODYSTATE_DISABLE_DEACTIVATION);
    }
    return { name: options.name, entity: entity, body: body, overlay: overlay, mass: options.mass };
}

function addConstraint(constraint, list) {
    app.systems.rigidbody.dynamicsWorld.addConstraint(constraint, true);
    list.push(constraint);
    return constraint;
}

// The arm at the joint angles `angles`: a body of Ammo for every body of the
// arm model, a hinge for every joint and a fixed joint for each body of the
// hand. The bodies have no damping of their own: what slows the arm is what
// the controller asks for. In impedance control the motors of the hinges are
// off, and the joints take the torques of the controller.
function createArm(angles) {
    const boxes = ArmModel.boxes(angles);
    const frames = ArmModel.forward(angles).frames;
    const constraints = [];
    const bodies = ArmModel.bodies.map(function (body, index) {
        const record = createBody({
            name: body.name, size: body.size, round: body.round, mass: body.mass, color: body.color,
            position: toScene(boxes[index].center), rotation: sceneRotation(boxes[index].rotation),
            friction: FRICTION.arm, group: 1 << body.group,
            mask: OBSTACLE_GROUP | ArmModel.touches[body.group].reduce(function (mask, group) { return mask | 1 << group; }, 0)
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
        const pivot = toScene(frames[index].position);
        const parentPose = bodyPose(parent.body);
        const childPose = bodyPose(child.body);
        const axis = localAxis(spec);
        // The frame of the hinge has its Z along the joint axis. In the
        // child it is the frame of the parent at a joint angle of 0, so the
        // angle of the hinge is the joint angle (with the sign of Bullet).
        const turn = spec.axis === 'y' ? new pc.Quat().setFromAxisAngle(pc.Vec3.RIGHT, 90) : new pc.Quat();
        const frameA = bodyFrame(parentPose, pivot, new pc.Quat().mul2(parentPose.rotation, turn));
        const frameB = bodyFrame(childPose, pivot, new pc.Quat().mul2(childPose.rotation, turn));
        const hinge = new Ammo.btHingeConstraint(parent.body, child.body, frameA, frameB, false);
        Ammo.destroy(frameA);
        Ammo.destroy(frameB);
        // Bullet counts the angle of a hinge the other way round.
        hinge.setLimit(-spec.max * DEG, -spec.min * DEG, 0.9, 0.3, 1);
        hinge.enableAngularMotor(false, 0, 0);
        addConstraint(hinge, constraints);
        return { spec: spec, hinge: hinge, parent: parent, child: child, axis: axis, torque: 0 };
    });
    for (const pair of LOCKS) {
        const parent = byName(pair[0]);
        const child = byName(pair[1]);
        const childPose = bodyPose(child.body);
        const frameA = bodyFrame(bodyPose(parent.body), childPose.position, new pc.Quat());
        const frameB = bodyFrame(childPose, childPose.position, new pc.Quat());
        addConstraint(new Ammo.btFixedConstraint(parent.body, child.body, frameA, frameB), constraints);
        Ammo.destroy(frameA);
        Ammo.destroy(frameB);
    }
    return { bodies: bodies, joints: joints, constraints: constraints, tool: byName('tool-flange') };
}

// The plate that weighs what presses on it. It is a body that slides up and
// down on a joint. A spring carries it: a force of stiffness * how far it is
// pressed down, less a damping, which control() puts on the body in every
// step. What presses on the plate is the force of that spring less the
// weight of the plate.
function createPlate(constraints) {
    const size = P.plate.size;
    const center = toScene(P.plate.center);
    const standHeight = P.plate.center[1] - 0.06;
    const stand = createBody({
        name: 'plate-stand', size: [size[0] * 0.5, standHeight, size[2] * 0.5], mass: 0, color: '#5f6b7a',
        position: new pc.Vec3(center.x, standHeight / 2, center.z), friction: FRICTION.stand,
        group: OBSTACLE_GROUP, mask: 0x3f
    });
    const record = createBody({
        name: 'plate', size: size, mass: P.plate.mass, color: '#2f8f5b', position: center,
        friction: FRICTION.plate, group: OBSTACLE_GROUP, mask: 0x3f
    });
    const frameA = bodyFrame(bodyPose(stand.body), center, new pc.Quat());
    const frameB = bodyFrame(bodyPose(record.body), center, new pc.Quat());
    const slide = new Ammo.btGeneric6DofSpringConstraint(stand.body, record.body, frameA, frameB, true);
    Ammo.destroy(frameA);
    Ammo.destroy(frameB);
    const limit = new Ammo.btVector3(0, -P.plate.travel, 0);
    slide.setLinearLowerLimit(limit);
    limit.setValue(0, P.plate.travel, 0);
    slide.setLinearUpperLimit(limit);
    limit.setValue(0, 0, 0);
    slide.setAngularLowerLimit(limit);
    slide.setAngularUpperLimit(limit);
    Ammo.destroy(limit);
    addConstraint(slide, constraints);
    return { record: record, body: record.body, entity: record.entity, stand: stand, slide: slide, force: 0, raw: 0 };
}

function freshStats() {
    return { marks: {}, watch: null, watched: {}, torqueShare: 0, saturated: 0, fastest: 0 };
}

function createWorld() {
    worldRoot = new pc.Entity('world');
    app.root.addChild(worldRoot);
    const floor = createBody({
        name: 'floor', size: [10, 0.10, 10], mass: 0, color: '#8c96a3', position: new pc.Vec3(0, -0.05, 0),
        friction: FRICTION.floor, group: OBSTACLE_GROUP, mask: 0x3f, castShadows: false, receiveShadows: true
    });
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
    plate = createPlate(arm.constraints);
    fixtures = [floor, plate.stand, plate.record];
    display = createDisplay();
    task = new ImpedanceTask({ begin: beginStep, finish: finishStep, trouble: stepTrouble, mark: markStep, ended: programEnded });
}

function disposeWorld() {
    // The joints go first: a joint of Ammo must not outlive its bodies.
    const world = app.systems.rigidbody.dynamicsWorld;
    for (const constraint of arm.constraints) {
        world.removeConstraint(constraint);
        Ammo.destroy(constraint);
    }
    arm.constraints.length = 0;
    destroyEntity(worldRoot);
    for (const sign of [display.pushSign, display.plateSign]) {
        sign.texture.destroy();
        sign.material.destroy();
    }
}

// The angle of a joint (deg) from the rotations of its two bodies, as the
// Babylon.js sample measures it.
function getJointAngle(joint) {
    const parent = bodyPose(joint.parent.body).rotation;
    const child = bodyPose(joint.child.body).rotation;
    const relative = parent.invert().mul(child);
    const projection = relative.x * joint.axis.x + relative.y * joint.axis.y + relative.z * joint.axis.z;
    const angle = 2 * Math.atan2(projection, relative.w);
    return Math.atan2(Math.sin(angle), Math.cos(angle)) / DEG;
}

function measuredAngles() {
    return arm.joints.map(getJointAngle);
}

// The axis of a joint in the scene.
function jointAxis(joint) {
    return bodyPose(joint.parent.body).rotation.transformVector(joint.axis);
}

// What the controller reads of the joints, as encoders give it: the angles,
// and the rates (rad/s) as the change of the angles from step to step, behind
// a low-pass filter, as in the Babylon.js sample.
function readJoints(dt) {
    const now = measuredAngles();
    const last = arm.angles || now;
    const share = Math.min(1, dt / RATE_FILTER);
    arm.rates = now.map(function (angle, i) {
        const turned = Math.atan2(Math.sin((angle - last[i]) * DEG), Math.cos((angle - last[i]) * DEG));
        const old = arm.rates ? arm.rates[i] : 0;
        return old + (turned / dt - old) * share;
    });
    arm.angles = now;
    return { angles: now, rates: arm.rates };
}

// The tool point that Ammo has, in the scene.
function physicalToolScene() {
    const pose = bodyPose(arm.tool.body);
    return pose.position.add(pose.rotation.transformVector(new pc.Vec3(0, 0.08, 0)));
}

// The tool point that Ammo has, in the left-handed frame: [x, y, z].
function physicalTool() {
    return toLeft(physicalToolScene());
}

// A force on a body at a point of the scene, for the next step.
function applyForce(body, force, point) {
    const center = bodyPose(body).position;
    scratch.force.setValue(force.x, force.y, force.z);
    scratch.point.setValue(point.x - center.x, point.y - center.y, point.z - center.z);
    body.applyForce(scratch.force, scratch.point);
}

// A torque on a joint for the next step: it turns the body beyond the joint
// one way and the body before it the other way, as the Babylon.js sample
// does with angular impulses. Bullet adds the torque * step to the angular
// momentum of each body before it solves the joints.
function addJointTorque(joint, torque) {
    const axis = jointAxis(joint);
    scratch.torque.setValue(axis.x * torque, axis.y * torque, axis.z * torque);
    joint.child.body.applyTorque(scratch.torque);
    if (joint.parent.mass > 0) {
        scratch.torque.setValue(-axis.x * torque, -axis.y * torque, -axis.z * torque);
        joint.parent.body.applyTorque(scratch.torque);
    }
}

function applyTorque(joint, torque) {
    addJointTorque(joint, torque);
    joint.torque = torque;
}

// The velocity motor of a hinge (rad/s of the joint angle), with at most the
// torque of the joint. Bullet counts the hinge angle the other way round, and
// takes the most that the motor may give in a step as an impulse.
function setMotor(joint, on, velocity) {
    joint.hinge.enableAngularMotor(on, -velocity, on ? joint.spec.torque * TIME_STEP : 0);
}

function setMode(value) {
    mode = value;
    for (const joint of arm.joints) {
        // In impedance control the motors of the hinges are switched off.
        setMotor(joint, value === 'position', 0);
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
    const position = bodyPose(plate.body).position;
    const pressed = P.plate.center[1] - position.y;
    // The speed of the plate from where it was a step ago, as in the
    // Babylon.js sample.
    const speed = plate.pressed === undefined ? 0 : -(pressed - plate.pressed) / dt;
    plate.pressed = pressed;
    scratch.force.setValue(0, P.plate.stiffness * pressed - P.plate.damping * speed, 0);
    plate.body.applyCentralForce(scratch.force);
    plate.raw = P.plate.stiffness * pressed - P.plate.mass * ArmDynamics.G;
    plate.force += (plate.raw - plate.force) * Math.min(1, dt / PLATE_FILTER);
}

// One step of the controller, before each step of Ammo.
function control(dt) {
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
    const old = target.position.slice();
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
    target.velocity = target.position.map(function (value, k) { return (value - old[k]) / dt; });
    const force = task.busy ? push : autoDemo ? [0, 0, 0] : manual.push;
    if (force[0] || force[1] || force[2]) {
        // A force mirrors as a point does.
        applyForce(arm.tool.body, toScene(force), physicalToolScene());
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
            setMotor(joint, true, velocity);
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

// One step of 1/960 s: the controller, then the step of Bullet.
function tick() {
    control(TIME_STEP);
    for (const action of before) {
        action();
    }
    app.systems.rigidbody.step(TIME_STEP);
    syncBodies();
}

function stepPhysics() {
    if (!paused) {
        tick();
    }
}

// The entities take the transforms of the bodies as the step left them:
// PlayCanvas would show them as Bullet interpolates them, a step behind.
const syncPosition = new pc.Vec3();
const syncRotation = new pc.Quat();
function syncBodies() {
    for (const record of arm.bodies.concat([plate.record])) {
        if (record.mass <= 0) {
            continue;
        }
        const transform = record.body.getWorldTransform();
        const origin = transform.getOrigin();
        const rotation = transform.getRotation();
        syncPosition.set(origin.x(), origin.y(), origin.z());
        syncRotation.set(rotation.x(), rotation.y(), rotation.z(), rotation.w());
        record.entity.setPositionAndRotation(syncPosition, syncRotation);
    }
}

function nextStage() {
    if (!resetPending) {
        return;
    }
    const index = SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    scenario = SCENARIOS[(index + 1) % SCENARIOS.length].key;
    resetSimulation(true);
}

// A sign that turns to the camera, for a number in the scene.
function createSign(name, layer) {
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
    const mesh = new pc.Entity(name);
    mesh.addComponent('render', { type: 'plane', material: look, layers: [layer.id], castShadows: false, receiveShadows: false });
    mesh.setLocalScale(0.4, 1, 0.175);
    worldRoot.addChild(mesh);
    return { mesh: mesh, texture: texture, material: look, canvas: element, context: element.getContext('2d'), written: '' };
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

// The points of a coil spring from one point to another, in the left-handed
// frame ([x, y, z]). Its ends run out on the line between the two points.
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
    const cross = ArmDynamics.cross;
    const sideRaw = cross(along, Math.abs(along[1]) > 0.9 ? [1, 0, 0] : [0, 1, 0]);
    const sideLength = Math.hypot(sideRaw[0], sideRaw[1], sideRaw[2]);
    const side = sideRaw.map(function (value) { return value / sideLength; });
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

// The vertices and normals of a tube of the radius of the wire through
// left-handed points, drawn in the mirrored scene. The rings follow the path
// without twisting.
function tubeVertices(points) {
    const positions = [];
    const normals = [];
    const path = points.map(toScene);
    let normal = null;
    for (let i = 0; i < path.length; i++) {
        const a = path[Math.max(0, i - 1)];
        const b = path[Math.min(path.length - 1, i + 1)];
        const tangent = b.clone().sub(a);
        if (tangent.lengthSq() < 1e-18) {
            tangent.set(0, 1, 0);
        }
        tangent.normalize();
        if (!normal) {
            normal = new pc.Vec3().cross(tangent, Math.abs(tangent.y) > 0.9 ? pc.Vec3.RIGHT : pc.Vec3.UP);
        }
        // The normal of the ring before, without its part along the tangent.
        normal.sub(tangent.clone().mulScalar(normal.dot(tangent)));
        if (normal.lengthSq() < 1e-18) {
            normal = new pc.Vec3().cross(tangent, Math.abs(tangent.y) > 0.9 ? pc.Vec3.RIGHT : pc.Vec3.UP);
        }
        normal.normalize();
        const binormal = new pc.Vec3().cross(tangent, normal);
        for (let k = 0; k < COIL.sides; k++) {
            const angle = k / COIL.sides * 2 * Math.PI;
            const nx = normal.x * Math.cos(angle) + binormal.x * Math.sin(angle);
            const ny = normal.y * Math.cos(angle) + binormal.y * Math.sin(angle);
            const nz = normal.z * Math.cos(angle) + binormal.z * Math.sin(angle);
            positions.push(path[i].x + nx * COIL.wire, path[i].y + ny * COIL.wire, path[i].z + nz * COIL.wire);
            normals.push(nx, ny, nz);
        }
    }
    return { positions: positions, normals: normals };
}

function createCoil(layer) {
    const mesh = new pc.Mesh(device);
    const tube = tubeVertices(coilPoints([0, 0, 0], [0, 0.1, 0]));
    const indices = [];
    for (let i = 0; i < COIL.points; i++) {
        for (let k = 0; k < COIL.sides; k++) {
            const a = i * COIL.sides + k;
            const b = i * COIL.sides + (k + 1) % COIL.sides;
            const c = a + COIL.sides;
            const d = b + COIL.sides;
            indices.push(a, c, b, b, c, d);
        }
    }
    mesh.setPositions(tube.positions);
    mesh.setNormals(tube.normals);
    mesh.setIndices(indices);
    mesh.update(pc.PRIMITIVE_TRIANGLES);
    const entity = new pc.Entity('spring-coil');
    entity.addComponent('render', {
        meshInstances: [new pc.MeshInstance(mesh, unlit('#e11d48'))], layers: [layer.id], castShadows: false, receiveShadows: false
    });
    worldRoot.addChild(entity);
    return { entity: entity, mesh: mesh };
}

function updateCoil(coil, from, to) {
    const tube = tubeVertices(coilPoints(from, to));
    coil.mesh.setPositions(tube.positions);
    coil.mesh.setNormals(tube.normals);
    coil.mesh.update(pc.PRIMITIVE_TRIANGLES);
}

// A shape that is only drawn, on a layer.
function drawn(name, type, hex, layer, scale) {
    const entity = new pc.Entity(name);
    entity.addComponent('render', { type: type, material: unlit(hex), layers: [layer.id], castShadows: false, receiveShadows: false });
    entity.setLocalScale(scale);
    return entity;
}

// What is drawn to show the spring and the forces. None of it is a body of
// Ammo. The tool point is inside the hand, so the spring, the target and the
// push are drawn over the arm, and the tool point and the signs over those.
function createDisplay() {
    const result = {};
    const first = overlayLayers[0];
    const second = overlayLayers[1];
    result.target = drawn('target-marker', 'sphere', '#e11d48', first, new pc.Vec3(0.046, 0.046, 0.046));
    worldRoot.addChild(result.target);
    result.tool = drawn('tool-marker', 'sphere', '#111827', second, new pc.Vec3(0.034, 0.034, 0.034));
    worldRoot.addChild(result.tool);
    // The spring between the tool point and its target.
    result.spring = createCoil(first);
    // The arrow of a push: it starts on the tool point and points along +Y of
    // its node, away from the spring that holds against it.
    const node = new pc.Entity('push-arrow');
    const head = drawn('push-head', 'cone', '#1d4ed8', first, new pc.Vec3(0.09, ARROW.head, 0.09));
    node.addChild(head);
    const shaft = drawn('push-shaft', 'cylinder', '#1d4ed8', first, new pc.Vec3(0.035, 1, 0.035));
    node.addChild(shaft);
    worldRoot.addChild(node);
    result.push = { node: node, shaft: shaft, head: head };
    result.pushSign = createSign('push-sign', second);
    // What the plate weighs: a bar on a post beside the plate.
    const top = P.plate.center[1] + P.plate.size[1] / 2;
    const at = scenePoint(GAUGE.x, top, GAUGE.z);
    const post = new pc.Entity('gauge-post');
    post.addComponent('render', { type: 'box', material: colorMaterial('#5f6b7a'), receiveShadows: false });
    post.setLocalScale(GAUGE.width * 0.4, top, GAUGE.width * 0.4);
    post.setPosition(at.x, top / 2, at.z);
    worldRoot.addChild(post);
    const foot = new pc.Entity('gauge-foot');
    foot.addComponent('render', { type: 'box', material: colorMaterial('#5f6b7a'), receiveShadows: false });
    foot.setLocalScale(GAUGE.width * 1.6, 0.012, GAUGE.width * 1.6);
    foot.setPosition(at.x, top - 0.006, at.z);
    worldRoot.addChild(foot);
    result.barLow = unlit('#f59e0b');
    result.barHigh = unlit('#dc2626');
    result.bar = new pc.Entity('gauge-bar');
    result.bar.addComponent('render', { type: 'box', material: result.barLow, receiveShadows: false });
    result.bar.setLocalScale(GAUGE.width, 1, GAUGE.width);
    result.bar.setPosition(at);
    worldRoot.addChild(result.bar);
    result.barBase = top;
    result.plateSign = createSign('plate-sign', second);
    result.plateSign.mesh.setPosition(at);
    return result;
}

// Turns a sign to the camera: the plane shows its face along its +Y.
const facing = new pc.Quat().setFromAxisAngle(pc.Vec3.RIGHT, 90);
function faceCamera(sign) {
    sign.mesh.setRotation(new pc.Quat().mul2(camera.getRotation(), facing));
}

// The spring, the push and what the plate weighs, as they are now. `tool` is
// in the left-handed frame.
function updateDisplay(tool) {
    const goal = target.position;
    display.target.setPosition(toScene(goal));
    display.tool.setPosition(toScene(tool));
    // In position control there is no spring to draw.
    const stretched = mode === 'impedance' && gains.stiffness > 0 &&
        Math.hypot(tool[0] - goal[0], tool[1] - goal[1], tool[2] - goal[2]) > COIL.least;
    display.spring.entity.enabled = stretched;
    if (stretched) {
        updateCoil(display.spring, tool, goal);
    }
    const force = control1 ? control1.push : [0, 0, 0];
    const size = Math.hypot(force[0], force[1], force[2]);
    display.push.node.enabled = size > 1e-9;
    display.pushSign.mesh.enabled = size > 1e-9;
    if (size > 1e-9) {
        const direction = toScene(force).mulScalar(1 / size);
        const length = Math.max(ARROW.least, size * ARROW.scale);
        display.push.node.setPosition(toScene(tool));
        display.push.node.setRotation(alignFromY(direction));
        display.push.shaft.setLocalScale(0.035, length - ARROW.head, 0.035);
        display.push.shaft.setLocalPosition(0, (length - ARROW.head) / 2, 0);
        display.push.head.setLocalPosition(0, length - ARROW.head / 2, 0);
        display.pushSign.mesh.setPosition(toScene(tool).add(direction.clone().mulScalar(length + 0.16)));
        writeSign(display.pushSign, 'push', size.toFixed(0) + ' N', '#1d4ed8');
        faceCamera(display.pushSign);
    }
    const weight = Math.max(0, plate.force);
    const height = Math.max(GAUGE.least, weight * GAUGE.scale);
    const bar = display.bar;
    bar.setLocalScale(GAUGE.width, height, GAUGE.width);
    const place = bar.getPosition();
    bar.setPosition(place.x, display.barBase + height / 2, place.z);
    bar.render.material = weight > GAUGE.high ? display.barHigh : display.barLow;
    const sign = display.plateSign.mesh.getPosition();
    display.plateSign.mesh.setPosition(sign.x, display.barBase + height + 0.13, sign.z);
    writeSign(display.plateSign, 'on the plate', weight.toFixed(weight < 99.95 ? 1 : 0) + ' N', weight > GAUGE.high ? '#dc2626' : '#f59e0b');
    faceCamera(display.plateSign);
}

function updateReadouts() {
    if (!arm) {
        return;
    }
    const tool = physicalTool();
    if (!Number.isFinite(tool[0] + tool[1] + tool[2])) {
        reportError(new Error('Non-finite physics state. Reload the page to restart.'));
        return;
    }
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
    tick();
    updateReadouts();
}

function shapeBodies() {
    return arm.bodies.concat(fixtures);
}

// Every collision shape has a wireframe of its size, drawn at SHAPE_ALPHA.
function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const record of shapeBodies()) {
        record.overlay.enabled = visible;
    }
    document.getElementById('shapes').checked = visible;
}

// A new world. The Auto Demo keeps its count of programs from stage to stage.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
    }
    disposeWorld();
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
    before.length = 0;
    loop.reset();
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
        orbit.reset();
        resetSimulation();
    });
    syncControls();
}

function createMaterials() {
    const shape = material(device, '#ffffff', { wireframe: true });
    // The lines of the collision shapes at SHAPE_ALPHA of their colour.
    shape.emissive = new pc.Color(SHAPE_ALPHA, SHAPE_ALPHA, SHAPE_ALPHA);
    shape.update();
    materials.shape = shape;
}

// The lights, the camera, the grid and the layers stay when the world is
// rebuilt.
function setupStage() {
    app.scene.ambientLight = new pc.Color(0.42, 0.42, 0.42);
    const sun = new pc.Entity('sun');
    sun.addComponent('light', {
        type: 'directional', color: pc.Color.WHITE, intensity: 0.9,
        castShadows: true, shadowBias: 0.2, shadowDistance: 8,
        normalOffsetBias: 0.04, shadowResolution: 2048
    });
    // The light shines along (-0.3, -1, 0.5) of the Babylon.js sample; a
    // directional light of PlayCanvas shines along -Y of its entity.
    sun.setRotation(alignFromY(scenePoint(-0.3, -1, 0.5).mulScalar(-1)));
    app.root.addChild(sun);
    // Two layers over the scene, each over the one before, as the rendering
    // groups of the Babylon.js sample.
    overlayLayers = ['Spring', 'Signs'].map(function (name) {
        const layer = new pc.Layer({ name: name, clearDepthBuffer: true });
        app.scene.layers.push(layer);
        return layer;
    });
    const layers = app.scene.layers;
    camera = new pc.Entity('camera');
    camera.addComponent('camera', {
        clearColor: new pc.Color(0.97, 0.98, 0.99, 1), fov: VIEW.fov / DEG, nearClip: 0.05, farClip: 100,
        layers: [layers.getLayerByName('World').id, layers.getLayerByName('Skybox').id].concat(
            overlayLayers.map(function (layer) { return layer.id; }))
    });
    app.root.addChild(camera);
    const grid = new pc.Entity('grid-1m');
    const lines = colorMaterial('#a3b1c2');
    for (let i = -5; i <= 5; i++) {
        const along = new pc.Entity('grid-x-' + i);
        along.addComponent('render', { type: 'box', material: lines, castShadows: false, receiveShadows: false });
        along.setLocalScale(0.006, 0.001, 10);
        along.setPosition(i, 0.002, 0);
        grid.addChild(along);
        const across = new pc.Entity('grid-z-' + i);
        across.addComponent('render', { type: 'box', material: lines, castShadows: false, receiveShadows: false });
        across.setLocalScale(10, 0.001, 0.006);
        across.setPosition(0, 0.002, i);
        grid.addChild(across);
    }
    app.root.addChild(grid);
    orbit = setupOrbitCamera();
}

// The ArcRotateCamera of the Babylon.js sample, mirrored in Z with the scene.
// Dragging turns alpha and beta as Babylon.js does, so the view moves the
// same way.
function setupOrbitCamera() {
    let alpha = VIEW.alpha;
    let beta = VIEW.beta;
    let radius = VIEW.radius;
    let dragging = false;
    let lastX = 0;
    let lastY = 0;
    const center = VIEW.target;
    function update() {
        camera.setPosition(scenePoint(
            center[0] + radius * Math.cos(alpha) * Math.sin(beta),
            center[1] + radius * Math.cos(beta),
            center[2] + radius * Math.sin(alpha) * Math.sin(beta)));
        camera.lookAt(scenePoint(center[0], center[1], center[2]));
    }
    canvas.addEventListener('pointerdown', function (event) {
        dragging = true;
        lastX = event.clientX;
        lastY = event.clientY;
        canvas.setPointerCapture(event.pointerId);
    });
    canvas.addEventListener('pointermove', function (event) {
        if (!dragging) {
            return;
        }
        alpha -= (event.clientX - lastX) * 0.006;
        beta = clamp(beta - (event.clientY - lastY) * 0.006, VIEW.betaLimits[0], VIEW.betaLimits[1]);
        lastX = event.clientX;
        lastY = event.clientY;
        update();
    });
    function stop() {
        dragging = false;
    }
    canvas.addEventListener('pointerup', stop);
    canvas.addEventListener('pointercancel', stop);
    canvas.addEventListener('wheel', function (event) {
        event.preventDefault();
        radius = clamp(radius * Math.exp(event.deltaY * 0.001), VIEW.radiusLimits[0], VIEW.radiusLimits[1]);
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

function resizeCanvas() {
    const bounds = canvas.parentElement.getBoundingClientRect();
    app.resizeCanvas(Math.round(bounds.width), Math.round(bounds.height));
}

// What PlayCanvas and Ammo hold: a reset must bring these numbers back.
function counts() {
    const world = app.systems.rigidbody.dynamicsWorld;
    return {
        bodies: Object.keys(app.systems.rigidbody.store).length,
        collisions: Object.keys(app.systems.collision.store).length,
        collisionObjects: typeof world.getCollisionObjectArray === 'function' ? world.getCollisionObjectArray().size() : -1,
        constraints: typeof world.getNumConstraints === 'function' ? world.getNumConstraints() : -1,
        renderComponents: app.root.findComponents('render').length,
        entities: app.root.find(function () { return true; }).length,
        materials: Object.keys(materials).length,
        textures: device.textures ? (device.textures.size !== undefined ? device.textures.size : device.textures.length) : 0
    };
}

// The state and functions that tests/playcanvas-ammojs/impedance_control.js
// uses. Positions, forces and offsets are in the left-handed frame of the
// Babylon.js sample unless they belong to entities or bodies of the scene.
window.sample = {
    TIME_STEP, DEG, ARROW, COIL, GAUGE, SCENARIOS, TORQUE_LIMITS, TOO_STIFF, SOLVER_ITERATIONS, FRICTION, P, VIEW,
    get app() { return app; },
    get camera() { return camera; },
    get arm() { return arm; },
    get plate() { return plate; },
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
    get fixtures() { return fixtures; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    before,
    scenePoint, toScene, toLeft, sceneRotation, bodyPose, applyForce, setDemo, resetSimulation, setPhysicsShapes,
    runProgram, freshStats, measuredAngles, physicalTool, physicalToolScene, jointAxis, addJointTorque, setStiffness,
    updateReadouts, coilPoints, setPaused, stepOnce, nextStage, scenarioSettings, counts,
    // One tick of the controller and the physics.
    step: tick,
    advanceFrame(milliseconds) {
        loop.advance(milliseconds / 1000);
    },
    stopLoop() { manualMode = true; loop.stop(); },
    startLoop() { manualMode = false; loop.start(); }
};

async function init() {
    await loadAmmo();
    const graphics = await createApp(canvas, new URLSearchParams(location.search).get('renderer') || 'auto');
    app = graphics.app;
    device = graphics.device;
    app.start();
    configurePhysics(app, TIME_STEP);
    app.systems.rigidbody.dynamicsWorld.getSolverInfo().set_m_numIterations(SOLVER_ITERATIONS);
    // The world has the gravity of the arm model. Bullet keeps the speed of
    // a body that moves slowly in a joint, so the Babylon.js sample's weak
    // gravity, which every body took a million times over, is not needed.
    app.systems.rigidbody.gravity.set(0, -ArmDynamics.G, 0);
    scratch = { force: new Ammo.btVector3(0, 0, 0), point: new Ammo.btVector3(0, 0, 0), torque: new Ammo.btVector3(0, 0, 0) };
    createMaterials();
    setupStage();
    createWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    app.on('update', function (dt) {
        if (!manualMode && loop.running) {
            loop.advance(dt);
        }
        updateReadouts();
    });
    resizeCanvas();
    resizeObserver = new ResizeObserver(resizeCanvas);
    resizeObserver.observe(canvas.parentElement);
    window.addEventListener('resize', resizeCanvas);
    app.on('destroy', function () {
        resizeObserver.disconnect();
        window.removeEventListener('resize', resizeCanvas);
        Object.values(materials).forEach(destroyMaterial);
    });
    setupControls();
    document.getElementById('status').textContent =
        (device.isWebGPU ? 'WebGPU' : 'WebGL 2') + ' | PlayCanvas ' + PLAYCANVAS_VERSION + ' | Ammo.js | Physics: 960 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
