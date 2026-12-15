import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    FixedStepLoop, GRAVITY, RAPIER_VERSION, RHODONITE_VERSION, createApp, createMaterial, createMesh,
    createStage, disposeEntities, loadRapier, localAxis, localPoint, mirrorAxis, mirrorPoint, mirrorRotation,
    normalizeVector, quaternionInverse, quaternionMultiply, refreshEntities, render, rotateVector, setEntityPose
} from '../rhodonite-rapier-common.js?v=20261211a';
import { DEG, LeftHanded, RobotKinematics } from './kinematics.js';
import { InverseKinematics } from './inverse_kinematics.js';

const TIME_STEP = 1 / 240;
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
// Joint servo: velocity command = command rate + gain * angle error, executed
// by the torque-limited velocity motor of the Rapier joint.
const JOINT_GAIN = 6;
const JOINT_MAX_SPEED = 2.5;
// A velocity motor of Rapier (force based) pushes with damping * velocity
// error, up to the torque limit of the joint. Each joint reaches its torque
// limit at this velocity error (rad/s), so a steady load T holds the joint
// T / (JOINT_GAIN * damping) rad off its command: the arm gives way under
// load, as the velocity motor of Havok does. The chain of impulse joints of
// Rapier gives way by itself as well (its solver does not converge fully), so
// the motors are ten times stiffer than in the three.js + PhysX port: the arms
// then sag 3.2 mm at rest (Havok 8.9 mm) and give 17 mm in all when the
// grippers are pulled apart.
const JOINT_GIVE_SPEED = [0.02, 0.008, 0.008, 0.02, 0.02, 0.02];
// Damping of the velocity motor of a finger (N s/m): a finger that is held
// back by 0.12 m/s pushes with 240 N, more than any grip force.
const FINGER_MOTOR_DAMPING = 2000;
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
// Substeps of the Rapier solver, and Gauss-Seidel iterations in each. Fewer
// leave the arms soft: 12 x 12 sag 7.3 mm at rest and cannot reach the pull
// apart; 24 x 12 cost about 2 ms per step.
// At 32 x 12, the shared carry slips 11.3 mm instead of 15.2 mm.
const SOLVER_ITERATIONS = 32;
const PGS_ITERATIONS = 12;
// Natural frequency of the contacts (Hz). With the default 30 Hz the fingers
// sink about 10 mm each into a thing they squeeze with 35 N; with 120 Hz,
// about 1.5 mm in all.
const CONTACT_FREQUENCY = 120;
const DEMO_START_SECONDS = 1;
const DEMO_PAUSE_SECONDS = 3;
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
        label: 'Stage 5: pull apart. The grippers are asked to be 60 mm farther apart than their grasps.' }
];

const canvas = document.getElementById('c');
const staticEntities = [];
const materials = {};
let app;
let stage;
let loop;
let world;
// Rhodonite entities of the world: meshes that follow the bodies, and the
// wireframes of the collision shapes.
let worldEntities = [];
let visuals = [];
let shapes = [];
let bodies = [];
let arms;
let objects;
let fixtures;
let task;
let scenario = 'handover';
let autoDemo = true;
let paused = false;
let manualMode = false;
let lastFrameTime = 0;
let shapesVisible = true;
let physicsTicks = 0;
let demoWait = 0;
let resetPending = false;
// Programs of the Auto Demo that ended well and badly, since the last Reset.
let runs = { done: 0, failed: 0 };
let gripForce = 35;
let barMass = L.bar.mass;
let lag = 0;
// The pose that the plan has for the bar, and its move to the next one.
let barPlan;
let barMotion;
let armsTouch;
let stats;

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

function materialFor(hex) {
    if (!materials[hex]) {
        materials[hex] = createMaterial(app.engine, hex);
    }
    return materials[hex];
}

// The pose of a Rapier body in the frame of the Babylon.js sample: the
// position and rotation of a mesh, as the code after the Babylon.js sample
// reads them.
function leftHandedView(body) {
    return {
        get position() {
            const p = body.translation();
            return new LeftHanded.Vector3(p.x, p.y, -p.z);
        },
        get rotationQuaternion() {
            const q = body.rotation();
            return new LeftHanded.Quaternion(-q.x, -q.y, q.z, q.w);
        }
    };
}

// A body of Rapier with one box or cylinder collider, its mesh and the
// wireframe of its collision shape. Position and rotation are in the frame of
// the Babylon.js sample and are mirrored for Rapier and Rhodonite. A body of
// mass 0 is fixed. The collider has the mass of the body, so Rapier gives it
// the inertia of a solid box or cylinder, as the Babylon.js sample gives it to
// Havok. Frictions combine to the smaller one, as in Havok.
function addBody(name, shape, position, rotation, mass, color, options) {
    const p = mirrorPoint(position);
    const description = mass > 0 ? RAPIER.RigidBodyDesc.dynamic() : RAPIER.RigidBodyDesc.fixed();
    description.setTranslation(p.x, p.y, p.z).setRotation(mirrorRotation(rotation));
    if (mass > 0) {
        description.setLinearDamping(options.linearDamping).setAngularDamping(options.angularDamping)
            .setCanSleep(false);
    }
    const body = world.createRigidBody(description);
    const colliderDescription = shape.type === 'cylinder'
        ? RAPIER.ColliderDesc.cylinder(shape.height / 2, shape.radius)
        : RAPIER.ColliderDesc.cuboid(shape.size.x / 2, shape.size.y / 2, shape.size.z / 2);
    colliderDescription.setFriction(options.friction).setRestitution(0)
        .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Min)
        .setCollisionGroups(((options.group & 0xffff) << 16) | (options.mask & 0xffff));
    if (mass > 0) {
        colliderDescription.setMass(mass);
    }
    const collider = world.createCollider(colliderDescription, body);
    const meshOptions = { type: shape.type, size: shape.size, radius: shape.radius, height: shape.height,
        radialSegments: shape.visualSegments };
    const entity = createMesh(app.engine, Object.assign({ material: options.material || materialFor(color) },
        meshOptions));
    const wireframe = createMesh(app.engine, Object.assign({}, meshOptions, { material: materials.shape }));
    setEntityPose(entity, body);
    setEntityPose(wireframe, body);
    wireframe.getSceneGraph().isVisible = shapesVisible;
    worldEntities.push(entity, wireframe);
    visuals.push({ entity: entity, body: body });
    shapes.push({ entity: wireframe, body: body });
    const record = { name: name, body: body, collider: collider, shape: shape, mass: mass,
        mesh: leftHandedView(body), entity: entity };
    bodies.push(record);
    return record;
}

// The rotation whose X axis is `x` and whose Y axis is `reference` made
// perpendicular to it.
function quaternionFromBasis(x, reference) {
    const unitX = normalizeVector(x);
    const projection = reference.x * unitX.x + reference.y * unitX.y + reference.z * unitX.z;
    const unitY = normalizeVector({
        x: reference.x - unitX.x * projection,
        y: reference.y - unitX.y * projection,
        z: reference.z - unitX.z * projection
    });
    const unitZ = {
        x: unitX.y * unitY.z - unitX.z * unitY.y,
        y: unitX.z * unitY.x - unitX.x * unitY.z,
        z: unitX.x * unitY.y - unitX.y * unitY.x
    };
    const m = [unitX.x, unitY.x, unitZ.x, unitX.y, unitY.y, unitZ.y, unitX.z, unitY.z, unitZ.z];
    const trace = m[0] + m[4] + m[8];
    let q;
    if (trace > 0) {
        const s = Math.sqrt(trace + 1) * 2;
        q = { x: (m[7] - m[5]) / s, y: (m[2] - m[6]) / s, z: (m[3] - m[1]) / s, w: s / 4 };
    } else if (m[0] > m[4] && m[0] > m[8]) {
        const s = Math.sqrt(1 + m[0] - m[4] - m[8]) * 2;
        q = { x: s / 4, y: (m[1] + m[3]) / s, z: (m[2] + m[6]) / s, w: (m[7] - m[5]) / s };
    } else if (m[4] > m[8]) {
        const s = Math.sqrt(1 + m[4] - m[0] - m[8]) * 2;
        q = { x: (m[1] + m[3]) / s, y: s / 4, z: (m[5] + m[7]) / s, w: (m[2] - m[6]) / s };
    } else {
        const s = Math.sqrt(1 + m[8] - m[0] - m[4]) * 2;
        q = { x: (m[2] + m[6]) / s, y: (m[5] + m[7]) / s, z: s / 4, w: (m[3] - m[1]) / s };
    }
    const length = Math.hypot(q.x, q.y, q.z, q.w);
    return { x: q.x / length, y: q.y / length, z: q.z / length, w: q.w / length };
}

// A revolute impulse joint of Rapier at `pivot` about `axis` (the frame of
// the Babylon.js sample). Both joint frames are the same frame in the world
// now, so the joint angle is 0 in the pose in which the arm is made, and its
// limits are given from there.
function createRevolute(bodyA, bodyB, pivot, axis, reference, limitMin, limitMax) {
    const position = mirrorPoint(pivot);
    const worldAxis = mirrorAxis(axis);
    const anchorA = localPoint(bodyA, position);
    const anchorB = localPoint(bodyB, position);
    const joint = world.createImpulseJoint(RAPIER.JointData.revoluteWithAxes(anchorA, anchorB,
        localAxis(bodyA, worldAxis), localAxis(bodyB, worldAxis)), bodyA, bodyB, true);
    const frame = quaternionFromBasis(worldAxis, mirrorAxis(reference));
    joint.setLocalFrame1(anchorA, quaternionMultiply(quaternionInverse(bodyA.rotation()), frame));
    joint.setLocalFrame2(anchorB, quaternionMultiply(quaternionInverse(bodyB.rotation()), frame));
    joint.setLimits(limitMin * DEG, limitMax * DEG);
    joint.setContactsEnabled(false);
    joint.configureMotorModel(RAPIER.MotorModel.ForceBased);
    return joint;
}

// A fixed impulse joint that keeps two bodies as they are now.
function createLock(bodyA, bodyB, point) {
    const position = mirrorPoint(point);
    const frame = bodyA.rotation();
    const joint = world.createImpulseJoint(RAPIER.JointData.fixed(
        localPoint(bodyA, position), quaternionMultiply(quaternionInverse(bodyA.rotation()), frame),
        localPoint(bodyB, position), quaternionMultiply(quaternionInverse(bodyB.rotation()), frame)),
    bodyA, bodyB, true);
    joint.setContactsEnabled(false);
    return joint;
}

// A prismatic impulse joint along `axis` (a direction in the frame of the
// Babylon.js sample), with limits from the pose in which it is made.
function createSlider(bodyA, bodyB, point, axis, limitMin, limitMax, force) {
    const position = mirrorPoint(point);
    const joint = world.createImpulseJoint(RAPIER.JointData.prismatic(
        localPoint(bodyA, position), localPoint(bodyB, position), localAxis(bodyA, mirrorPoint(axis))),
    bodyA, bodyB, true);
    joint.setLimits(limitMin, limitMax);
    joint.setContactsEnabled(false);
    joint.configureMotorModel(RAPIER.MotorModel.ForceBased);
    joint.setMotorMaxForce(force);
    return joint;
}

function freshGrasp() {
    return {
        state: 'OPEN', contacts: [false, false], anchor: null, last: null, smoothSlip: 0,
        slip: 0, turn: 0, maximumSlip: 0, maximumTurn: 0, steady: 0, lost: 0
    };
}

// One arm with its gripper, at the joint angles `angles` and with the fingers
// `opening` apart. `key` is 'A' or 'B'. Each link is a body of Rapier; the
// six revolute joints, the two locks of the tool flange and the palm and the
// two prismatic joints of the fingers are impulse joints, as the joints of
// the Babylon.js sample are constraints of Havok.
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
    // its own arm.
    function link(name, shape, position, rotation, mass, color, filter, friction) {
        const record = addBody(key + '-' + name, shape, position, rotation, mass, color, Object.assign({
            group: own, mask: other | GROUP.object | GROUP.world
        }, filter, { friction: friction || 0.6, linearDamping: 0.06, angularDamping: 0.18 }));
        record.arm = key;
        links.push(record);
        return record;
    }
    function centeredLink(name, shape, start, length, rotation, mass, color) {
        return link(name, shape, start.add(rotate(new LeftHanded.Vector3(0, length / 2, 0), rotation)),
            rotation, mass, color);
    }
    function box(width, height, depth) {
        return { type: 'box', size: { x: width, y: height, z: depth } };
    }
    function cylinder(diameter, height, visualSegments) {
        return { type: 'cylinder', radius: diameter / 2, height: height, visualSegments: visualSegments };
    }
    const base = link('base', box(0.85, 0.30, 0.85),
        offset.add(new LeftHanded.Vector3(0, 0.15, 0)), turn, 0, key === 'A' ? '#48576b' : '#5b4f6e');
    const turntable = link('rotating-base', cylinder(0.56, 0.24, 48),
        offset.add(new LeftHanded.Vector3(0, 0.42, 0)), rotations[0], 3, JOINT_SPECS[0].color);
    const upper = centeredLink('upper-arm', box(0.20, 1.20, 0.24),
        pivots[1], 1.20, rotations[1], 2.2, JOINT_SPECS[1].color);
    const fore = centeredLink('forearm', box(0.16, 1.00, 0.20),
        pivots[2], 1.00, rotations[2], 1.6, JOINT_SPECS[2].color);
    const wristYaw = centeredLink('wrist-yaw-link', cylinder(0.24, 0.28, 32),
        pivots[3], 0.28, rotations[3], 0.9, JOINT_SPECS[3].color);
    const wristPitch = centeredLink('wrist-pitch-link', box(0.22, 0.24, 0.22),
        pivots[4], 0.24, rotations[4], 0.7, JOINT_SPECS[4].color);
    const wristRoll = centeredLink('wrist-roll-link', cylinder(0.22, 0.22, 32),
        pivots[5], 0.22, rotations[5], 0.5, JOINT_SPECS[5].color);
    const tool = link('tool-flange', box(0.30, 0.16, 0.25),
        toolEnd.add(rotate(new LeftHanded.Vector3(0, 0.08, 0), rotations[5])), rotations[5], 0.3, '#65758c');
    const palmCenter = toolEnd.add(rotate(new LeftHanded.Vector3(0, 0.10, 0), rotations[5]));
    // The palm touches the other arm, and not what its own fingers hold.
    const palm = link('gripper-palm', box(0.52, 0.10, 0.24), palmCenter, rotations[5], 0.3,
        key === 'A' ? '#f0b429' : '#c9a227', { group: ownFingers, mask: other });
    const fingerLinks = [-1, 1].map(function (side) {
        return link(side < 0 ? 'finger-left' : 'finger-right', box(0.08, 0.24, 0.18),
            palmCenter.add(rotate(new LeftHanded.Vector3(side * opening / 2, 0.28, 0), rotations[5])),
            rotations[5], 0.15, side < 0 ? '#f2c94c' : '#41b6c4',
            { group: ownFingers, mask: other | GROUP.object | GROUP.world }, 1.0);
    });

    // Each joint turns about its axis in the frame of its parent link.
    const parents = [turn].concat(rotations.slice(0, 5));
    const parentLinks = [base, turntable, upper, fore, wristYaw, wristPitch];
    const childLinks = [turntable, upper, fore, wristYaw, wristPitch, wristRoll];
    const joints = JOINT_SPECS.map(function (spec, index) {
        const axis = rotate(axisVector(spec.axis), parents[index]);
        const reference = rotate(spec.axis === 'y' ? LeftHanded.Axis.X : LeftHanded.Axis.Y, parents[index]);
        const joint = createRevolute(parentLinks[index].body, childLinks[index].body, pivots[index], axis,
            reference, spec.min - angles[index], spec.max - angles[index]);
        joint.setMotorMaxForce(spec.torque);
        constraints.push(joint);
        return { spec: spec, joint: joint, parent: parentLinks[index].mesh, child: childLinks[index].mesh,
            axis: axisVector(spec.axis), damping: spec.torque / JOINT_GIVE_SPEED[index],
            command: angles[index], commandRate: 0 };
    });
    constraints.push(createLock(wristRoll.body, tool.body, toolEnd));
    constraints.push(createLock(tool.body, palm.body, palmCenter));

    // A finger slides along the X axis of the palm; its velocity motor
    // pushes with at most the grip force.
    const xAxis = rotate(LeftHanded.Axis.X, rotations[5]);
    const fingers = fingerLinks.map(function (record, index) {
        const side = index === 0 ? -1 : 1;
        const minRelative = side * (GRIPPER_MIN_OPENING - opening) / 2;
        const maxRelative = side * (GRIPPER_MAX_OPENING - opening) / 2;
        const joint = createSlider(palm.body, record.body, record.mesh.position, xAxis,
            Math.min(minRelative, maxRelative), Math.max(minRelative, maxRelative), gripForce);
        constraints.push(joint);
        return { side: side, record: record, mesh: record.mesh, joint: joint,
            touch: { baton: -100000, bar: -100000 } };
    });

    return {
        key: key, side: key === 'A' ? -1 : 1, offset: offset, turn: turn,
        joints: joints, links: links, constraints: constraints,
        toolBody: tool, palmBody: palm, tool: tool.mesh, palm: palm.mesh, fingers: fingers,
        colliders: new Set(links.map(function (record) { return record.collider.handle; })),
        opening: opening, gripperCommand: opening, gripperRate: 0, gripperCenter: 0,
        motion: null, follows: false, followDone: true, lag: 0, trackingLost: false,
        target: null, holding: false, grasp: freshGrasp(),
        lastTool: null, toolSpeed: 0, toolError: 0
    };
}

// A thing that the arms handle: a box that is a free body of Rapier.
function createObject(name, size, position, mass, color) {
    const record = addBody(name, { type: 'box', size: size }, position, LeftHanded.Quaternion.Identity(), mass, color,
        { group: GROUP.object, mask: 0xffff, friction: 1.0, linearDamping: 0, angularDamping: 0.1 });
    return Object.assign(record, { size: size, start: position.clone() });
}

function createFixture(name, size, position, color) {
    return addBody(name, { type: 'box', size: size }, position, LeftHanded.Quaternion.Identity(), 0, color,
        { group: GROUP.world, mask: 0xffff, friction: 0.8 });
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
        toolError: { A: 0, B: 0 }, slip: { A: 0, B: 0 }, turn: { A: 0, B: 0 }
    };
}

function createMaterials() {
    materials.shape = createMaterial(app.engine, '#ff2bd6', { wireframe: true });
    materials.floor = createMaterial(app.engine, '#8c96a3', { shadow: true });
    materials.grid = createMaterial(app.engine, '#a3b1c2', { lighting: false });
}

// The grid of 1 m on the floor, which stays from world to world.
function createStaticScene() {
    for (let i = -5; i <= 5; i++) {
        staticEntities.push(
            createMesh(app.engine, { type: 'box', size: { x: 0.008, y: 0.004, z: 10 },
                position: { x: i, y: 0.002, z: 0 }, material: materials.grid }),
            createMesh(app.engine, { type: 'box', size: { x: 10, y: 0.004, z: 0.008 },
                position: { x: 0, y: 0.002, z: i }, material: materials.grid }));
    }
}

function createWorld() {
    world = new RAPIER.World({ x: 0, y: GRAVITY, z: 0 });
    world.timestep = TIME_STEP;
    world.integrationParameters.numSolverIterations = SOLVER_ITERATIONS;
    world.integrationParameters.numInternalPgsIterations = PGS_ITERATIONS;
    world.integrationParameters.contact_natural_frequency = CONTACT_FREQUENCY;
    worldEntities = [];
    visuals = [];
    shapes = [];
    bodies = [];
    lag = scenarioSettings().lag;
    barPlan = M.barPose();
    barMotion = null;
    armsTouch = { tick: -100000, count: 0 };
    stats = freshStats();
    arms = null;
    objects = null;

    // The floor is darker than a light floor would be under the two lights,
    // as in the Babylon.js sample.
    const floor = addBody('floor', { type: 'box', size: { x: 10, y: 0.10, z: 10 } },
        new LeftHanded.Vector3(0, -0.05, 0), LeftHanded.Quaternion.Identity(), 0, '#8c96a3',
        { group: GROUP.world, mask: 0xffff, friction: 0.8, material: materials.floor });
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
    task = new DualArmTask({ begin: beginStep, finished: stepFinished, trouble: stepTrouble,
        mark: markStep, ended: programEnded });
    refreshEntities(app, staticEntities.concat(worldEntities));
}

// Whether two colliders touch: they pushed on each other in the last step of
// Rapier.
function touching(first, second) {
    let found = false;
    world.contactPair(first, second, function (manifold) {
        for (let index = 0; index < manifold.numContacts(); index++) {
            if (manifold.contactImpulse(index) > 0) {
                found = true;
            }
        }
    });
    return found;
}

// The contacts of the last step refresh a tick stamp. The contact flags are
// derived from it once per physics step, with a short hold so that solver
// noise cannot make them chatter.
function senseContacts() {
    for (const arm of [arms.A, arms.B]) {
        for (const finger of arm.fingers) {
            for (const name of ['baton', 'bar']) {
                if (touching(finger.record.collider, objects[name].collider)) {
                    finger.touch[name] = physicsTicks;
                }
            }
        }
    }
    // The two arms must not touch.
    let touch = false;
    for (const record of arms.A.links) {
        world.contactPairsWith(record.collider, function (other) {
            if (!touch && arms.B.colliders.has(other.handle) && touching(record.collider, other)) {
                touch = true;
            }
        });
    }
    if (touch) {
        if (physicsTicks - armsTouch.tick > 60) {
            armsTouch.count++;
        }
        armsTouch.tick = physicsTicks;
    }
}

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
    const fk = RobotKinematics.forward(commandAngles(arm));
    return {
        position: rotate(fk.position, arm.turn).add(arm.offset),
        rotation: arm.turn.multiply(fk.rotation),
        points: fk.frames.map(function (frame) { return rotate(frame.position, arm.turn).add(arm.offset); })
    };
}

// The tool pose that Rapier has.
function physicalToolPose(arm) {
    const rotation = arm.tool.rotationQuaternion;
    return {
        position: arm.tool.position.add(rotate(new LeftHanded.Vector3(0, 0.08, 0), rotation)),
        rotation: rotation
    };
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
        pose = toPose(M.barToolPose(plannedBar(arm.lag), arm.side));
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
        joint.joint.configureMotorVelocity(velocity, joint.damping);
    }
}

// Finger positions along the palm X axis, relative to the palm centre.
function fingerOffsets(arm) {
    const palmPosition = arm.palm.position;
    const xAxis = rotate(LeftHanded.Axis.X, arm.palm.rotationQuaternion);
    return arm.fingers.map(function (finger) {
        return finger.mesh.position.subtract(palmPosition).dot(xAxis);
    });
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
        finger.joint.setMotorMaxForce(Math.max(0, gripForce + finger.side * bias / 2));
        finger.joint.configureMotorVelocity(velocity, FINGER_MOTOR_DAMPING);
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

// The lowest point of a box, from its corners.
function objectBottom(object) {
    const rotation = object.body.rotation();
    const half = object.shape.size;
    let extent = 0;
    for (const x of [-1, 1]) {
        for (const y of [-1, 1]) {
            for (const z of [-1, 1]) {
                const corner = rotateVector({ x: x * half.x / 2, y: y * half.y / 2, z: z * half.z / 2 }, rotation);
                extent = Math.max(extent, Math.abs(corner.y));
            }
        }
    }
    return object.body.translation().y - extent;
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
    stats.marks[step.name] = {
        seconds: task.seconds,
        slip: { A: arms.A.grasp.slip, B: arms.B.grasp.slip },
        turn: { A: arms.A.grasp.turn, B: arms.B.grasp.turn },
        // How far the two grippers are apart, as Rapier has them.
        grippers: LeftHanded.Vector3.Distance(arms.A.palm.position, arms.B.palm.position),
        toolError: { A: arms.A.toolError, B: arms.B.toolError },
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
    // The arms stay where they are.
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

// One step of the controller, before each step of Rapier.
function control(dt) {
    senseContacts();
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
    physicsTicks++;
}

// One physics tick: the controller, then Rapier.
function physicsStep(dt) {
    control(dt);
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

function millimetres(value) {
    return (value * 1000).toFixed(1) + ' mm';
}

function updateReadouts() {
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
    physicsStep(TIME_STEP);
    draw();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const shape of shapes) {
        shape.entity.getSceneGraph().isVisible = visible;
    }
}

function setGripForce(value) {
    gripForce = value;
}

function setBarMass(value) {
    barMass = value;
    objects.bar.collider.setMass(value);
}

function setLag(value) {
    lag = value;
}

// Meshes and wireframes take the poses of their bodies.
function syncVisuals() {
    for (const visual of visuals) {
        setEntityPose(visual.entity, visual.body);
    }
    if (shapesVisible) {
        for (const shape of shapes) {
            setEntityPose(shape.entity, shape.body);
        }
    }
}

function draw() {
    syncVisuals();
    updateReadouts();
}

function disposeWorld() {
    disposeEntities(app.engine, worldEntities);
    world.free();
    world = null;
}

// A new world. The Auto Demo keeps its count of programs from stage to stage.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
    }
    disposeWorld();
    loop.reset();
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
    gripForce = 35;
    barMass = L.bar.mass;
    shapesVisible = true;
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
        bodies: world.bodies.len(),
        colliders: world.colliders.len(),
        joints: world.impulseJoints.len(),
        renderEntities: staticEntities.length + worldEntities.length,
        shapes: shapes.length
    };
}

// The state and functions that tests/rhodonite-rapier/dual_arm_robot.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    JOINT_SPECS: JOINT_SPECS,
    SCENARIOS: SCENARIOS,
    TURN_LIMIT: TURN_LIMIT,
    TRACKING_IK: TRACKING_IK,
    RHODONITE_VERSION: RHODONITE_VERSION,
    RAPIER_VERSION: RAPIER_VERSION,
    RAPIER: RAPIER,
    Rn: Rn,
    LeftHanded: LeftHanded,
    RobotKinematics: RobotKinematics,
    InverseKinematics: InverseKinematics,
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get autoDemo() { return autoDemo; },
    get paused() { return paused; },
    get physicsTicks() { return physicsTicks; },
    get task() { return task; },
    get arms() { return arms; },
    get objects() { return objects; },
    get fixtures() { return fixtures; },
    get bodies() { return bodies; },
    get stats() { return stats; },
    get armsTouch() { return armsTouch; },
    get runs() { return runs; },
    get gripForce() { return gripForce; },
    get barMass() { return barMass; },
    get lag() { return lag; },
    get shapesVisible() { return shapesVisible; },
    get resetPending() { return resetPending; },
    get world() { return world; },
    get app() { return app; },
    get loop() { return loop; },
    get renderer() { return app.renderer; },
    visibleShapes: function () {
        return shapes.filter(function (shape) { return shape.entity.getSceneGraph().isVisible; }).length;
    },
    tick: function () { physicsStep(TIME_STEP); },
    setDemo: setDemo,
    resetSimulation: resetSimulation,
    setPhysicsShapes: setPhysicsShapes,
    startAngles: startAngles,
    toBaseFrame: toBaseFrame,
    commandPose: commandPose,
    physicalToolPose: physicalToolPose,
    commandAngles: commandAngles,
    getJointAngle: getJointAngle,
    gripperOpening: gripperOpening,
    objectTilt: objectTilt,
    objectBottom: objectBottom,
    touched: touched,
    armDistance: armDistance,
    setPaused: setPaused,
    stepOnce: stepOnce,
    setGripForce: setGripForce,
    setBarMass: setBarMass,
    setLag: setLag,
    nextStage: nextStage,
    updateReadouts: updateReadouts,
    counts: counts,
    draw: draw,
    // A frame of the display: the physics that the fixed-step loop owes it,
    // unless the physics is paused.
    advanceFrame: function (milliseconds) {
        if (!paused) {
            const wasRunning = loop.running;
            loop.start();
            loop.advance(milliseconds / 1000);
            if (!wasRunning) {
                loop.stop();
            }
        }
        draw();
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
    // The camera stands on the side of the trays, with arm A on the left: the
    // ArcRotateCamera of the Babylon.js sample, mirrored.
    stage = createStage(app, canvas, {
        alpha: -Math.PI / 2 - 0.4, beta: 1.15, radius: 6.6, target: [0, 1.05, -0.3],
        fov: 0.8, nearest: 2, farthest: 16
    });
    createMaterials();
    createStaticScene();
    createWorld();
    loop = new FixedStepLoop(TIME_STEP, physicsStep);
    setupControls();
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
            render(app);
        } catch (error) {
            reportError(error);
        }
    });
    document.getElementById('status').textContent = app.renderer + ' | Rhodonite ' + RHODONITE_VERSION +
        ' | Rapier ' + RAPIER_VERSION + ' | Physics: 240 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
