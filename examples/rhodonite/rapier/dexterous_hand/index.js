import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    DEG, FixedStepLoop, RAPIER_VERSION, RHODONITE_VERSION, createApp, createMaterial, createMesh,
    disposeEntities, loadRapier, refreshEntities, render, resizeApp
} from '../rhodonite-rapier-common.js?v=20261211a';

// Rapier and the controller of the fingers step 960 times a second: the hand
// is small and light, and its fingers are driven by torques.
const TIME_STEP = 1 / 960;
const G = 9.81;
const P = GraspPrograms;
const K = FingerKinematics;
const U = HandModel.unit;
// Where the centre of the wrist is in the scene.
const WRIST_AT = [0, 300 * U, 0];
// The wrist is driven as the joints of the other samples are: velocity
// motors that take the joint to an angle.
const WRIST_GAIN = 12;
const WRIST_MAX_SPEED = 3;
// Who collides with whom: the floor and the stand, the palm, what the hand
// holds, and for every finger its knuckle with the first link and its two
// outer links.
const GROUP = { world: 1, palm: 2, thing: 4, inner: 8, outer: 256 };
const ALL_FINGERS = 0x1ff8;
const RATE = { steps: 2 };
// The pad of a fingertip is the round end of the last link, drawn out by this
// much to either side, across the finger: a short capsule. Across the finger,
// the pad lies along a roller that the fingers roll, and touches it at two
// points, which keep the roller from leaning.
const PAD = 4 * U;
// The fingers bring what they roll back to its place by no more than this.
const CENTRE = { most: 6 * U };
// A wrap has ended when no joint has moved faster than this (rad/s) for this
// long (s), and a finger presses when its spring has been at its cap for
// this long.
const STALL = { rate: 0.12, seconds: 0.25, least: 0.3 };
const PRESS = { speed: 30 * U, seconds: 0.1 };
// The hand shakes when a joint turns faster than this (rad/s).
const SHAKING = 80;
// What the hand holds has begun to slip when it has gone down this far in
// the hand, and it is lost when it has gone down this far.
const SLIP = 0.3 * U;
const LOST = 5 * U;
// A program has failed when what the hand holds has gone this far in the hand.
const GONE = 20 * U;
// The camera, as the angles of the arc camera of the Babylon.js sample (rad),
// its distance and target (m) and its field of view (rad).
const CAMERA = { alpha: -1.15, beta: 1.05, radius: 340 * U, target: [100 * U, 290 * U, -50 * U], fov: 0.8,
    nearest: 250 * U, farthest: 4000 * U, lowest: Math.PI / 2.02 };
// The lights: angles about X and Y (deg), colour and intensity.
const LIGHTS = [
    { angles: [-52, -40], color: [1, 0.98, 0.94], intensity: 3.0 },
    { angles: [-20, 50], color: [0.7, 0.8, 1], intensity: 1.2 },
    { angles: [-25, 160], color: [0.7, 0.8, 1], intensity: 1.0 }
];
// The stand is smooth: what stands on it has to slide a little when the
// fingers close on it.
const STAND_FRICTION = 0.2;
const DEMO_START_SECONDS = 0.5;
const DEMO_PAUSE_SECONDS = 2.5;
// The solver of Rapier: substeps of a step, passes over the joints and
// contacts in each, the natural frequency of a contact (Hz), and the unit of
// length that its tolerances are measured in (m). A velocity motor of Rapier
// is a damper toward its target velocity (N m s/rad), with a largest torque.
//
// Rapier does not carry the impulses of joint motors over from one step to
// the next. A motor that a contact holds still pushes with what the passes of
// one step build up: a link of 8 g on a motor of 0.15 N m presses with 0.25 N
// after 1 pass, 0.97 N after 4, 3.6 N after 16 and its full 7 N only after 32.
// Eight passes in each of four substeps give the contacts and motors of the
// hand that many passes, and cost less than sixteen substeps of one pass.
const SOLVER = { iterations: 4, pgsIterations: 8, contactFrequency: 240, lengthUnit: 1, motorDamping: 1000 };
const SCENARIOS = [
    {
        key: 'power', name: 'A can in the whole hand', object: 'can', grip: null,
        label: 'Stage 1: a can in the whole hand. The fingers close until they lie on the can; nothing tells them its shape. The stand goes away, and the wrist turns the can over.',
        say: 'The fingers close until they stop. Then the stand goes away and the wrist turns.',
        program: function () { return P.programs.power(); }
    },
    {
        key: 'pinch', name: 'A cube between two fingertips', object: 'cube', grip: 'pinch',
        label: 'Stage 2: a cube between the thumb and the index. The index presses with 3 N; friction alone carries the cube.',
        say: 'Thumb and index hold the cube by friction alone.',
        program: function () { return P.programs.pinch(manual.force); }
    },
    {
        key: 'tripod', name: 'A ball between three fingertips', object: 'ball', grip: 'tripod',
        label: 'Stage 3: a ball between the thumb, the index and the middle finger. The wrist turns, and the ball stays.',
        say: 'Three fingertips hold the ball while the wrist turns.',
        program: function () { return P.programs.tripod(manual.force); }
    },
    {
        key: 'limit', name: 'How little force holds the cube', object: 'block', grip: 'hold',
        label: 'Stage 4: the thumb holds the cube against two fingers, which press less and less. The friction on both sides has to carry the cube: with a friction of 0.8 that takes 0.18 N from each side.',
        say: 'Two fingers press less and less against the thumb, until the cube is lost.',
        program: function () { return P.programs.limit(manual.force); }
    },
    {
        key: 'roll', name: 'A roller rolled between the fingertips', object: 'roller', grip: 'roller',
        label: 'Stage 5: a roller between the thumb and three fingers. The fingertips go around the roller, and the roller rolls on them: one way, the other way, and back.',
        say: 'The fingertips go around the roller, and the roller rolls on them.',
        program: function () { return P.programs.roll(manual.force); }
    },
    {
        key: 'turn', name: 'A whole turn, grasp by grasp', object: 'roller', grip: 'roller',
        label: 'Stage 6: a whole turn of the roller. The fingers roll it as far as they reach, the stand takes it, and the fingers take it again from where they began.',
        say: 'The fingers roll the roller as far as they reach, let go on the stand, and take it again.',
        program: function () { return P.programs.turn(manual.force); }
    }
];

const canvas = document.getElementById('c');
const staticEntities = [];
const materials = {};
let app;
let stage;
let world;
let loop;
let floorOverlay;
// The entities of the hand, the thing and the stand: a reset makes them again.
let worldEntities = [];
let visuals = [];
let overlays = [];
let hand;
let thing;
let stand;
let ground;
let task;
let display;
let scenario = 'power';
let autoDemo = true;
let paused = false;
// The collision shapes are not drawn at first in this sample: the hand alone
// has 23 bodies.
let shapesVisible = false;
let physicsTicks = 0;
let demoWait = 0;
let resetPending = false;
let runs = { done: 0, failed: 0 };
let manual = { force: 0, mass: 0, friction: 0 };
let skill;
let stats;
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

function smootherstep(value) {
    const x = clamp(value, 0, 1);
    return x * x * x * (x * (6 * x - 15) + 10);
}

// --- The two frames
//
// The numbers of this sample are those of the Babylon.js sample, whose frame
// is left-handed: X to the right, Y up and Z away from the viewer. Points are
// lists of three numbers and rotations quaternions { x, y, z, w } in that
// frame, and the kinematics and the controller work in it. Rhodonite and
// Rapier are right-handed: at the boundary a point (x, y, z) becomes
// (x, y, -z), a rotation axis or a torque (-x, -y, z), and a quaternion
// (-x, -y, z, w). The viewer then sees the picture of the Babylon.js sample,
// and not its mirror image.
function add(a, b, s) {
    const k = s === undefined ? 1 : s;
    return [a[0] + b[0] * k, a[1] + b[1] * k, a[2] + b[2] * k];
}

function sub(a, b) {
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

function scale(a, s) {
    return [a[0] * s, a[1] * s, a[2] * s];
}

function dot(a, b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

function cross(a, b) {
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

function distance(a, b) {
    return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

function multiply(a, b) {
    return {
        x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z
    };
}

function conjugate(q) {
    return { x: -q.x, y: -q.y, z: -q.z, w: q.w };
}

function identity() {
    return { x: 0, y: 0, z: 0, w: 1 };
}

// A vector turned by a quaternion.
function rotate(v, q) {
    const tx = 2 * (q.y * v[2] - q.z * v[1]);
    const ty = 2 * (q.z * v[0] - q.x * v[2]);
    const tz = 2 * (q.x * v[1] - q.y * v[0]);
    return [v[0] + q.w * tx + q.y * tz - q.z * ty, v[1] + q.w * ty + q.z * tx - q.x * tz, v[2] + q.w * tz + q.x * ty - q.y * tx];
}

// A rotation as nine numbers row by row (its columns are the images of the
// axes), as a quaternion.
function toQuaternion(r) {
    const trace = r[0] + r[4] + r[8];
    let q;
    if (trace > 0) {
        const s = 0.5 / Math.sqrt(trace + 1);
        q = { x: (r[7] - r[5]) * s, y: (r[2] - r[6]) * s, z: (r[3] - r[1]) * s, w: 0.25 / s };
    } else if (r[0] > r[4] && r[0] > r[8]) {
        const s = 2 * Math.sqrt(1 + r[0] - r[4] - r[8]);
        q = { x: 0.25 * s, y: (r[1] + r[3]) / s, z: (r[2] + r[6]) / s, w: (r[7] - r[5]) / s };
    } else if (r[4] > r[8]) {
        const s = 2 * Math.sqrt(1 + r[4] - r[0] - r[8]);
        q = { x: (r[1] + r[3]) / s, y: 0.25 * s, z: (r[5] + r[7]) / s, w: (r[2] - r[6]) / s };
    } else {
        const s = 2 * Math.sqrt(1 + r[8] - r[0] - r[4]);
        q = { x: (r[2] + r[6]) / s, y: (r[5] + r[7]) / s, z: 0.25 * s, w: (r[3] - r[1]) / s };
    }
    const length = Math.hypot(q.x, q.y, q.z, q.w);
    return { x: q.x / length, y: q.y / length, z: q.z / length, w: q.w / length };
}

// The rotation whose X and Y axes are these two unit vectors.
function fromAxes(x, y) {
    const z = cross(x, y);
    return toQuaternion([x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]]);
}

function toRapier(point) {
    return { x: point[0], y: point[1], z: -point[2] };
}

function fromRapier(vector) {
    return [vector.x, vector.y, -vector.z];
}

function axisToRapier(axis) {
    return { x: -axis[0], y: -axis[1], z: axis[2] };
}

function rotationToRapier(q) {
    return { x: -q.x, y: -q.y, z: q.z, w: q.w };
}

// A point of the palm in the scene, for the rotation r of the palm.
function sceneAt(r, point) {
    return add(WRIST_AT, HandModel.toScene(r, point));
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

// The friction of the hand and of what it holds. Where two things touch,
// Rapier is told to take the smaller of their two frictions, as Havok does
// in the Babylon.js sample, so both have it.
function fingerFriction() {
    return manual.friction || P.friction;
}

// The force of one finger in the grasp of this stage (N), or null when the
// grasp has none to set.
function gripForce() {
    const grip = scenarioSettings().grip;
    return grip ? manual.force || P.grip[grip] : null;
}

// The least force from each side that holds the thing between two sides by
// friction (N): the friction of both sides carries its weight.
function leastForce() {
    return thing.mass * G / (2 * thing.friction);
}

// --- Bodies, collision shapes and what is drawn
//
// A body is kept with its pose in the frame of the Babylon.js sample, which
// is read from Rapier after every step.

// A body of Rapier at a place and rotation of the left-handed frame. A
// dynamic body is given its mass, centre of mass (in the body) and principal
// moments of inertia, or takes them from its colliders; it has no damping and
// never sleeps, like the always active bodies of the Babylon.js sample.
function createBody(name, kind, position, rotation, mass) {
    const description = kind === 'dynamic' ? RAPIER.RigidBodyDesc.dynamic()
        : kind === 'kinematic' ? RAPIER.RigidBodyDesc.kinematicPositionBased() : RAPIER.RigidBodyDesc.fixed();
    const at = toRapier(position);
    description.setTranslation(at.x, at.y, at.z).setRotation(rotationToRapier(rotation));
    if (kind === 'dynamic') {
        description.setLinearDamping(0).setAngularDamping(0).setCanSleep(false);
        if (mass) {
            description.setAdditionalMassProperties(mass.mass, toRapier(mass.center),
                { x: mass.inertia[0], y: mass.inertia[1], z: mass.inertia[2] }, identity());
        }
    }
    return { name: name, body: world.createRigidBody(description), position: position.slice(), rotation: Object.assign({}, rotation),
        colliders: [], torque: [0, 0, 0] };
}

// A collider on a body, at a place and rotation in the body. A collider
// with a density gives the body its mass; the others have none.
function addCollider(entry, description, options) {
    const at = toRapier(options.at || [0, 0, 0]);
    description.setTranslation(at.x, at.y, at.z)
        .setRotation(rotationToRapier(options.rotation || identity()))
        .setDensity(options.density || 0)
        .setFriction(options.friction)
        .setRestitution(0)
        .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Min)
        .setCollisionGroups(((options.group & 0xffff) << 16) | (options.collide & 0xffff));
    const collider = world.createCollider(description, entry.body);
    entry.colliders.push(collider);
    addOverlay(entry, collider, options.wire);
    return collider;
}

// The wireframe of a collider: a box, a ball, a cylinder, or a capsule as a
// cylinder with a ball at either end. Its pose is that of the collider in
// Rapier, which is the pose that Rhodonite takes.
function addOverlay(entry, collider, wire) {
    const parts = [];
    const make = function (options, offset) {
        const entity = createMesh(app.engine, Object.assign({ material: materials.shape }, options));
        worldEntities.push(entity);
        parts.push({ entity: entity, offset: offset || { x: 0, y: 0, z: 0 } });
    };
    if (wire.box) {
        make({ type: 'box', size: { x: wire.box[0], y: wire.box[1], z: wire.box[2] } });
    } else if (wire.ball) {
        make({ type: 'sphere', radius: wire.ball });
    } else if (wire.cylinder) {
        make({ type: 'cylinder', radius: wire.cylinder[0], height: wire.cylinder[1] });
    } else {
        const half = wire.capsule[1] / 2;
        make({ type: 'cylinder', radius: wire.capsule[0], height: 2 * half });
        make({ type: 'sphere', radius: wire.capsule[0] }, { x: 0, y: half, z: 0 });
        make({ type: 'sphere', radius: wire.capsule[0] }, { x: 0, y: -half, z: 0 });
    }
    overlays.push({ entry: entry, collider: collider, parts: parts });
}

// Draws an entity at a place and rotation in a body (left-handed frame).
function draw(entry, entity, offset, rotation) {
    visuals.push({ entry: entry, entity: entity, offset: toRapier(offset || [0, 0, 0]),
        rotation: rotationToRapier(rotation || identity()) });
    worldEntities.push(entity);
    return entity;
}

function mesh(options) {
    return createMesh(app.engine, options);
}

// A capsule from a to b in a body, with its radius: a collider of Rapier,
// which stands along Y, turned to lie from a to b.
function capsuleCollider(entry, a, b, radius, options) {
    const line = sub(b, a);
    const length = Math.hypot(line[0], line[1], line[2]);
    const along = scale(line, 1 / length);
    // The turn that takes Y to `along`.
    const axis = cross([0, 1, 0], along);
    const sine = Math.hypot(axis[0], axis[1], axis[2]);
    const angle = Math.atan2(sine, along[1]);
    const rotation = sine < 1e-9 ? identity() : {
        x: axis[0] / sine * Math.sin(angle / 2), y: axis[1] / sine * Math.sin(angle / 2),
        z: axis[2] / sine * Math.sin(angle / 2), w: Math.cos(angle / 2)
    };
    return addCollider(entry, RAPIER.ColliderDesc.capsule(length / 2, radius), Object.assign({
        at: add(a, line, 0.5), rotation: rotation, wire: { capsule: [radius, length] }
    }, options));
}

// A quarter turn about Z: it lays a cylinder, which stands along Y, along X.
const ABOUT_Z = { x: 0, y: 0, z: Math.SQRT1_2, w: Math.SQRT1_2 };

// A joint with one axis: the child turns about `axis` of the parent. Its
// angle is how far `perpChild` of the child is turned from `perpParent` of
// the parent, and Rapier counts it so too: the frame of the joint has its X
// along the axis and its Y along the perpendicular, in either body. The
// motor of the joint is a velocity motor, off at first.
function hinge(parent, child, pivotA, pivotB, axisA, axisB, perpA, perpB, limits) {
    const anchor1 = toRapier(pivotA);
    const anchor2 = toRapier(pivotB);
    const frame = function (axis, perp) {
        const x = axisToRapier(axis);
        const y = toRapier(perp);
        return fromAxes([x.x, x.y, x.z], [y.x, y.y, y.z]);
    };
    const data = RAPIER.JointData.revolute(anchor1, anchor2, axisToRapier(axisA));
    data.limitsEnabled = true;
    data.limits = [limits[0], limits[1]];
    const joint = world.createImpulseJoint(data, parent.body, child.body, true);
    joint.setLocalFrame1(anchor1, frame(axisA, perpA));
    joint.setLocalFrame2(anchor2, frame(axisB, perpB));
    joint.setLimits(limits[0], limits[1]);
    joint.setContactsEnabled(false);
    joint.configureMotorModel(RAPIER.MotorModel.ForceBased);
    joint.configureMotorVelocity(0, SOLVER.motorDamping);
    joint.setMotorMaxForce(0);
    return { joint: joint, parent: parent, child: child, axis: axisA, perpParent: perpA, perpChild: perpB, limits: limits, torque: 0,
        motorForce: 0 };
}

// A box of HandModel as a body: a box collider at its centre.
function boxBody(name, box, kind, position, rotation, mass, group, collide, friction, look) {
    const entry = createBody(name, kind, position, rotation, mass && mass.inertia ? mass : null);
    addCollider(entry, RAPIER.ColliderDesc.cuboid(box.size[0] / 2, box.size[1] / 2, box.size[2] / 2), {
        at: box.center, friction: friction, group: group, collide: collide,
        density: mass && !mass.inertia ? mass.mass / (box.size[0] * box.size[1] * box.size[2]) : 0,
        wire: { box: box.size }
    });
    draw(entry, mesh({ type: 'box', size: { x: box.size[0], y: box.size[1], z: box.size[2] }, material: look }), box.center);
    return entry;
}

// The hand with the wrist at `wristAngles` and every finger at its angles
// of `fingerAngles`: a Rapier body for the forearm, the link of the wrist,
// the palm, and for every finger its knuckle and its three links.
function createHand(wristAngles, fingerAngles) {
    const constraints = [];
    const bodies = [];
    const keep = function (entry) {
        bodies.push(entry);
        return entry;
    };
    const rPalm = HandModel.palmRotation(wristAngles[0], wristAngles[1]);
    const rLink = HandModel.palmRotation(wristAngles[0], 0);
    const qPalm = toQuaternion(rPalm);
    const wristMask = GROUP.world | GROUP.thing;
    const X = [1, 0, 0];
    const Y = [0, 1, 0];
    const zero = [0, 0, 0];

    const forearm = keep(boxBody('forearm', HandModel.forearm, 'fixed', WRIST_AT, toQuaternion(HandModel.mount), null,
        GROUP.palm, wristMask, 0.5, materials.forearm));
    const link = HandModel.wristLink;
    // The link of the wrist has a moment of inertia of its own: see
    // hand_model.js.
    const wristLink = keep(boxBody('wrist-link', link, 'dynamic', WRIST_AT, toQuaternion(rLink),
        { mass: link.mass, center: link.center, inertia: [link.inertia, link.inertia, link.inertia] },
        GROUP.palm, wristMask, 0.5, materials.knuckle));
    const palm = keep(boxBody('palm', HandModel.palm, 'dynamic', sceneAt(rPalm, zero), qPalm, { mass: HandModel.palm.mass },
        GROUP.palm, wristMask | (ALL_FINGERS & ~0xf8), fingerFriction(), materials.palm));

    const wrist = [
        hinge(forearm, wristLink, zero, zero, Y, Y, X, X, HandModel.wrist.limits[0]),
        hinge(wristLink, palm, zero, zero, X, X, Y, Y, HandModel.wrist.limits[1])
    ];
    wrist.forEach(function (joint) {
        joint.joint.setMotorMaxForce(HandModel.wrist.torque);
        constraints.push(joint.joint);
    });

    const fingers = HandModel.fingers.map(function (finger, i) {
        const q = fingerAngles[i];
        const f = K.frame(finger, q);
        const own = (GROUP.inner << i) | (GROUP.outer << i);
        const others = ALL_FINGERS & ~own;
        const innerMask = GROUP.world | GROUP.thing | others;
        const outerMask = innerMask | GROUP.palm;
        const radius = finger.radius;
        // The knuckle: a ball that turns with joint 0. See hand_model.js
        // for why it is not left with the moments of inertia of its ball.
        const rKnuckle = HandModel.multiply(rPalm, [f.bend[0], f.forward[0], finger.Z[0], f.bend[1], f.forward[1], finger.Z[1], f.bend[2], f.forward[2], finger.Z[2]]);
        const knuckle = keep(createBody(finger.name + '-knuckle', 'dynamic', sceneAt(rPalm, finger.base), toQuaternion(rKnuckle),
            { mass: finger.masses[0], center: zero, inertia: [finger.knuckleInertia, finger.knuckleInertia, finger.knuckleInertia] }));
        addCollider(knuckle, RAPIER.ColliderDesc.ball(radius), {
            friction: fingerFriction(), group: GROUP.inner << i, collide: innerMask, wire: { ball: radius }
        });
        draw(knuckle, mesh({ type: 'sphere', radius: radius, widthSegments: 20, heightSegments: 14, material: materials.knuckle }));
        const links = [0, 1, 2].map(function (k) {
            const length = finger.lengths[k];
            const along = f.along[k];
            const pad = f.pad[k];
            const rLinkK = HandModel.multiply(rPalm, [f.bend[0], along[0], pad[0], f.bend[1], along[1], pad[1], f.bend[2], along[2], pad[2]]);
            const inertia = K.capsule(finger.masses[k + 1], length, radius);
            const entry = keep(createBody(finger.name + '-link-' + (k + 1), 'dynamic', sceneAt(rPalm, f.joints[k]), toQuaternion(rLinkK),
                { mass: finger.masses[k + 1], center: [0, length / 2, 0], inertia: [inertia.across, inertia.axial, inertia.across] }));
            const membership = (k === 0 ? GROUP.inner : GROUP.outer) << i;
            const collide = k === 0 ? innerMask : outerMask;
            const options = { friction: fingerFriction(), group: membership, collide: collide };
            // A link is a rod with round ends, and so is its collision
            // shape. It is drawn as a tube, with one ball at each joint and
            // one at the tip.
            draw(entry, mesh({ type: 'cylinder', radius: radius, height: length, radialSegments: 24,
                material: k === 2 ? materials.pad : materials.link }), [0, length / 2, 0]);
            if (k > 0) {
                draw(entry, mesh({ type: 'sphere', radius: radius, widthSegments: 20, heightSegments: 14, material: materials.knuckle }));
            }
            if (k === 2) {
                // The last link is two shapes: the rod up to its round end,
                // and the pad of the fingertip, which is that round end
                // drawn out by PAD to either side. See PAD.
                capsuleCollider(entry, zero, [0, length - radius, 0], radius, options);
                entry.parts = [capsuleCollider(entry, [-PAD, length, 0], [PAD, length, 0], radius, options)];
                draw(entry, mesh({ type: 'cylinder', radius: radius, height: 2 * PAD, radialSegments: 24, material: materials.pad }),
                    [0, length, 0], ABOUT_Z);
                for (const side of [-1, 1]) {
                    draw(entry, mesh({ type: 'sphere', radius: radius, widthSegments: 20, heightSegments: 14, material: materials.pad }),
                        [side * PAD, length, 0]);
                }
            } else {
                capsuleCollider(entry, zero, [0, length, 0], radius, options);
            }
            return entry;
        });
        const joints = [
            hinge(palm, knuckle, finger.base, zero, f.turn, [0, 0, -1], finger.Y, Y, finger.limits[0]),
            hinge(knuckle, links[0], zero, zero, X, X, Y, Y, finger.limits[1]),
            hinge(links[0], links[1], [0, finger.lengths[0], 0], zero, X, X, Y, Y, finger.limits[2]),
            hinge(links[1], links[2], [0, finger.lengths[1], 0], zero, X, X, Y, Y, finger.limits[3])
        ];
        joints.forEach(function (joint) {
            constraints.push(joint.joint);
        });
        // The knuckle is the cross of a joint with two axes, and it is very
        // light. The motors of both axes sit in the palm and turn the first
        // link: the torque of joint 0 and of joint 1 is put on that link and
        // taken from the palm, and the knuckle only guides.
        joints[0].driven = links[0];
        joints[0].carrier = palm;
        joints[1].driven = links[0];
        joints[1].carrier = palm;
        return {
            model: finger, knuckle: knuckle, links: links, joints: joints,
            command: { mode: 'joints', angles: q.slice() }, motion: null, q: q.slice(), rates: [0, 0, 0, 0], result: null
        };
    });
    return {
        bodies: bodies, constraints: constraints, forearm: forearm, wristLink: wristLink, palm: palm, wrist: wrist, fingers: fingers,
        wristTarget: wristAngles.slice(), wristMotion: null, wristAngles: wristAngles.slice()
    };
}

// What the hand holds, on its stand.
function createThing() {
    const object = P.objects[scenarioSettings().object];
    const mass = manual.mass || object.mass;
    const friction = fingerFriction();
    const center = sceneAt(HandModel.mount, object.at);
    const options = { friction: friction, group: GROUP.thing, collide: GROUP.world | GROUP.palm | GROUP.thing | ALL_FINGERS };
    let entry;
    if (object.shape === 'prism') {
        // A prism of 16 sides, as in the Babylon.js sample: a convex hull,
        // with the moments of inertia of a cylinder.
        const d = 4 * object.radius * object.radius;
        const h = object.length * object.length;
        entry = createBody('thing', 'dynamic', center, identity(),
            { mass: mass, center: [0, 0, 0], inertia: [mass * (3 * d / 4 + h) / 12, mass * d / 8, mass * (3 * d / 4 + h) / 12] });
        const points = [];
        for (let k = 0; k < 16; k++) {
            const angle = 2 * Math.PI * k / 16;
            for (const side of [-1, 1]) {
                points.push(object.radius * Math.cos(angle), side * object.length / 2, object.radius * Math.sin(angle));
            }
        }
        addCollider(entry, RAPIER.ColliderDesc.convexHull(new Float32Array(points)),
            Object.assign({ wire: { cylinder: [object.radius, object.length] } }, options));
        draw(entry, mesh({ type: 'cylinder', radius: object.radius, height: object.length, radialSegments: 16,
            material: object.radius > 0.02 ? materials.can : materials.roller }));
        // A line along it shows how it has turned. It is drawn only.
        draw(entry, mesh({ type: 'box', size: { x: object.radius * 0.3, y: object.length * 1.004, z: object.radius * 0.1 }, material: materials.marker }),
            [0, 0, -object.radius * 0.97]);
    } else if (object.shape === 'box') {
        entry = createBody('thing', 'dynamic', center, identity(), null);
        const size = object.size;
        addCollider(entry, RAPIER.ColliderDesc.cuboid(size / 2, size / 2, size / 2),
            Object.assign({ density: mass / (size * size * size), wire: { box: [size, size, size] } }, options));
        draw(entry, mesh({ type: 'box', size: { x: size, y: size, z: size }, material: materials.cube }));
    } else {
        entry = createBody('thing', 'dynamic', center, identity(), null);
        const r = object.radius;
        addCollider(entry, RAPIER.ColliderDesc.ball(r),
            Object.assign({ density: mass / (4 / 3 * Math.PI * r * r * r), wire: { ball: r } }, options));
        draw(entry, mesh({ type: 'sphere', radius: r, widthSegments: 32, heightSegments: 20, material: materials.ball }));
        // A band around it shows how it has turned. It is drawn only.
        draw(entry, mesh({ type: 'cylinder', radius: r * 1.04, height: r * 0.08, radialSegments: 32, material: materials.marker }));
    }

    // The stand: a pillar that goes down into the floor. Rapier moves it as
    // a kinematic body, to where it has to be in every step.
    const top = center[1] - P.halfHeight(object);
    const height = 0.5;
    const pillar = createBody('stand', 'kinematic', [center[0], top - height / 2, center[2]], identity(), null);
    addCollider(pillar, RAPIER.ColliderDesc.cuboid(object.stand / 2, height / 2, object.stand / 2), {
        friction: STAND_FRICTION, group: GROUP.world, collide: GROUP.palm | GROUP.thing | ALL_FINGERS,
        wire: { box: [object.stand, height, object.stand] }
    });
    draw(pillar, mesh({ type: 'box', size: { x: object.stand, y: height, z: object.stand }, material: materials.stand }));
    stand = { entry: pillar, top: top, height: height, down: 0, motion: null };
    return { object: object, entry: entry, body: entry.body, mass: mass, friction: friction, start: center.slice(),
        position: entry.position, rotation: entry.rotation };
}

function freshStats() {
    return {
        marks: {}, reference: null, slip: 0, slipForce: null, lostForce: null, fastest: 0,
        spin: 0, lastSpin: null, expected: 0, lastSay: null, centred: 0
    };
}

// Every body of the scene whose pose is kept.
function allBodies() {
    return hand.bodies.concat([thing.entry, stand.entry]);
}

// The poses of the bodies in the left-handed frame, as Rapier has them.
function readPoses() {
    for (const entry of allBodies()) {
        entry.position = fromRapier(entry.body.translation());
        entry.rotation = rotationToRapier(entry.body.rotation());
    }
    thing.position = thing.entry.position;
    thing.rotation = thing.entry.rotation;
}

function createWorld() {
    world = new RAPIER.World({ x: 0, y: -G, z: 0 });
    world.timestep = TIME_STEP;
    world.lengthUnit = SOLVER.lengthUnit;
    world.integrationParameters.numSolverIterations = SOLVER.iterations;
    world.integrationParameters.numInternalPgsIterations = SOLVER.pgsIterations;
    world.integrationParameters.contact_natural_frequency = SOLVER.contactFrequency;
    worldEntities = [];
    visuals = [];
    overlays = [];
    // The floor.
    ground = createBody('floor', 'fixed', [0, -50 * U, 0], identity(), null);
    addCollider(ground, RAPIER.ColliderDesc.cuboid(2000 * U, 50 * U, 2000 * U), {
        friction: 0.8, group: GROUP.world, collide: GROUP.palm | GROUP.thing | ALL_FINGERS, wire: { box: [4000 * U, 100 * U, 4000 * U] }
    });
    skill = null;
    stats = freshStats();
    hand = createHand([0, 0], HandModel.fingers.map(function (finger) { return finger.open; }));
    thing = createThing();
    task = new GraspTask({ begin: beginStep, guard: guardStep, late: lateStep, finish: finishStep, trouble: stepTrouble,
        mark: markStep, ended: programEnded }, ['wrap', 'press']);
    readPoses();
    refreshEntities(app, staticEntities.concat(worldEntities));
}

// The angle of a joint (rad), as an encoder gives it.
function jointAngle(joint) {
    const a = rotate(joint.perpParent, joint.parent.rotation);
    const b = rotate(joint.perpChild, joint.child.rotation);
    const axis = rotate(joint.axis, joint.parent.rotation);
    return Math.atan2(dot(cross(a, b), axis), dot(a, b));
}

// What the controller reads of the hand: the angles of its joints, and how
// fast they change, as the mean over the last RATE.steps steps.
function readJoints(dt) {
    hand.wristAngles = hand.wrist.map(jointAngle);
    hand.fingers.forEach(function (finger) {
        const now = finger.joints.map(jointAngle);
        finger.history = finger.history || [];
        finger.history.push(now);
        if (finger.history.length > RATE.steps + 1) {
            finger.history.shift();
        }
        const first = finger.history[0];
        const steps = finger.history.length - 1;
        finger.rates = steps > 0 ? now.map(function (angle, k) { return (angle - first[k]) / (steps * dt); }) : [0, 0, 0, 0];
        finger.q = now;
    });
}

// A torque on a joint: it turns the body beyond the joint one way and the
// body before it the other way. The torques of a step are summed for each
// body and given to Rapier as forces of that step.
function applyTorque(joint, torque) {
    const axis = rotate(joint.axis, joint.parent.rotation);
    const driven = joint.driven || joint.child;
    const carrier = joint.carrier || joint.parent;
    driven.torque = add(driven.torque, axis, torque);
    carrier.torque = add(carrier.torque, axis, -torque);
    joint.torque = torque;
}

// A force that is added to a Rapier body stays until it is removed: every
// step puts the torques of that step in place of those of the step before.
function giveTorques() {
    for (const entry of hand.bodies) {
        if (entry.body.isDynamic()) {
            entry.body.resetTorques(false);
            entry.body.addTorque(axisToRapier(entry.torque), false);
        }
        entry.torque = [0, 0, 0];
    }
}

function fingerByName(name) {
    return hand.fingers.find(function (finger) { return finger.model.name === name; });
}

// A finger goes over to its virtual spring: the spring starts at the tip.
function tipCommand(finger, stiffness) {
    if (finger.command.mode !== 'tip') {
        finger.command = { mode: 'tip', target: K.tip(finger.model, finger.q), stiffness: stiffness, press: null, posture: finger.q.slice() };
    }
    finger.command.stiffness = stiffness;
    return finger.command;
}

// The task asks for a step to be started.
function beginStep(step) {
    if (step.op === 'shape') {
        Object.keys(step.fingers).forEach(function (name) {
            const finger = fingerByName(name);
            const from = finger.command.mode === 'joints' ? finger.command.angles.slice() : finger.q.slice();
            finger.command = { mode: 'joints', angles: from };
            finger.motion = { kind: 'angles', from: from, to: step.fingers[name], seconds: step.seconds, elapsed: 0 };
        });
    } else if (step.op === 'wrap') {
        Object.keys(step.fingers).forEach(function (name) {
            const finger = fingerByName(name);
            finger.command = { mode: 'motor', angles: step.fingers[name], limit: step.limit, speed: step.speed };
            finger.motion = null;
        });
        skill = { op: 'wrap', still: 0 };
    } else if (step.op === 'reach') {
        Object.keys(step.tips).forEach(function (name) {
            const finger = fingerByName(name);
            const command = tipCommand(finger, step.stiffness || (name === 'thumb' ? P.stiffness.thumb : P.stiffness.tip));
            command.posture = K.solve(finger.model, step.tips[name]) || command.posture;
            finger.motion = { kind: 'target', from: command.target.slice(), to: step.tips[name], seconds: step.seconds, elapsed: 0 };
        });
    } else if (step.op === 'press') {
        Object.keys(step.tips).forEach(function (name) {
            const finger = fingerByName(name);
            const command = tipCommand(finger, P.stiffness.tip);
            const line = K.sub(step.tips[name].to, command.target);
            const length = Math.hypot(line[0], line[1], line[2]);
            command.press = { axis: line.map(function (v) { return v / length; }), force: step.tips[name].force, to: step.tips[name].to, left: length, held: 0 };
            finger.motion = null;
        });
        skill = { op: 'press' };
    } else if (step.op === 'force') {
        Object.keys(step.tips).forEach(function (name) {
            const press = fingerByName(name).command.press;
            press.ramp = { from: press.force, to: step.tips[name], seconds: step.seconds, elapsed: 0 };
        });
    } else if (step.op === 'brace') {
        const finger = fingerByName(step.finger);
        const from = finger.command.target.slice();
        let to = from;
        step.against.forEach(function (name) {
            const press = fingerByName(name).command.press;
            to = K.add(to, press.axis, -press.force / finger.command.stiffness);
        });
        finger.motion = { kind: 'target', from: from, to: to, seconds: step.seconds, elapsed: 0 };
    } else if (step.op === 'spring') {
        step.fingers.forEach(function (name) {
            const finger = fingerByName(name);
            const command = finger.command;
            command.target = K.add(K.tip(finger.model, finger.q), command.press.axis, command.press.force / command.stiffness);
            command.press = null;
        });
    } else if (step.op === 'slide') {
        Object.keys(step.tips).forEach(function (name) {
            const finger = fingerByName(name);
            const from = finger.command.target.slice();
            finger.motion = { kind: 'target', from: from, to: from.map(function (v, k) { return v + step.tips[name][k]; }), seconds: step.seconds, elapsed: 0 };
        });
    } else if (step.op === 'orbit') {
        Object.keys(step.tips).forEach(function (name) {
            const finger = fingerByName(name);
            const press = finger.command.press;
            finger.motion = {
                kind: 'orbit', about: step.about, by: step.tips[name], from: finger.command.target.slice(),
                axis: press ? press.axis.slice() : null, seconds: step.seconds, elapsed: 0
            };
        });
    } else if (step.op === 'centre') {
        // Where the axis of the round thing is, as the fingers feel it: the
        // point that is as far from each tip as the two radii say, or as
        // near to that as can be (least squares, Gauss-Newton).
        const fingers = step.fingers.map(fingerByName);
        let c = step.about.slice();
        for (let pass = 0; pass < 5; pass++) {
            let a = 0;
            let b = 0;
            let d = 0;
            let gy = 0;
            let gz = 0;
            fingers.forEach(function (finger) {
                const tip = K.tip(finger.model, finger.q);
                const y = tip[1] - c[0];
                const z = tip[2] - c[1];
                const length = Math.hypot(y, z);
                const off = length - step.radius - finger.model.radius;
                a += y * y / (length * length);
                b += y * z / (length * length);
                d += z * z / (length * length);
                gy += off * y / length;
                gz += off * z / length;
            });
            const det = a * d - b * b;
            c = [c[0] + (d * gy - b * gz) / det, c[1] + (a * gz - b * gy) / det];
        }
        // The whole grasp goes back by as much, and the thing with it.
        const back = [0, step.about[0] - c[0], step.about[1] - c[1]];
        const far = Math.hypot(back[1], back[2]);
        stats.centred = far;
        fingers.forEach(function (finger) {
            const from = finger.command.target.slice();
            finger.motion = { kind: 'target', from: from, to: K.add(from, back, far > CENTRE.most ? CENTRE.most / far : 1), seconds: step.seconds, elapsed: 0 };
        });
    } else if (step.op === 'open') {
        step.fingers.forEach(function (name) {
            const finger = fingerByName(name);
            const from = K.tip(finger.model, finger.q);
            const away = [0, from[1] - step.about[0], from[2] - step.about[1]];
            const length = Math.hypot(away[1], away[2]);
            finger.command = { mode: 'tip', target: from.slice(), stiffness: name === 'thumb' ? P.stiffness.thumb : P.stiffness.tip, press: null, posture: finger.q.slice() };
            finger.motion = { kind: 'target', from: from, to: K.add(from, away, 8 * U / length), seconds: step.seconds, elapsed: 0 };
        });
    } else if (step.op === 'let') {
        step.fingers.forEach(function (name) {
            const finger = fingerByName(name);
            finger.command.press = null;
            finger.command.target = K.tip(finger.model, finger.q);
            finger.motion = null;
        });
    } else if (step.op === 'stand') {
        stand.motion = { from: stand.down, to: step.to, seconds: step.seconds, elapsed: 0 };
    } else if (step.op === 'wrist') {
        hand.wristMotion = { from: hand.wristTarget.slice(), to: [step.roll, step.bend], seconds: step.seconds, elapsed: 0 };
    }
}

// A step that ends on a condition: null while it goes on, true when it has
// ended, or what has gone wrong.
function guardStep(step, seconds) {
    if (step.op === 'wrap') {
        if (seconds > STALL.least && skill.still > STALL.seconds) {
            // Fingers that came to where they were sent have closed on nothing.
            const empty = Object.keys(step.fingers).every(function (name) {
                return fingerByName(name).q.every(function (angle, k) { return Math.abs(angle - step.fingers[name][k]) < 3 * DEG; });
            });
            return empty ? 'The fingers closed on nothing' : true;
        }
        return null;
    }
    if (step.op === 'press') {
        return Object.keys(step.tips).every(function (name) {
            return fingerByName(name).command.press.held > PRESS.seconds;
        }) ? true : null;
    }
    return null;
}

function lateStep(step) {
    return step.op === 'wrap' ? 'The fingers did not come to rest' : 'The fingers found nothing';
}

function finishStep(step) {
    if (step.op === 'press') {
        // From now on the target is far behind what the tip presses on: the
        // spring stays at its cap, whatever gives way.
        Object.keys(step.tips).forEach(function (name) {
            const finger = fingerByName(name);
            const command = finger.command;
            if (step.tips[name].spring) {
                // Or the finger stays a spring: its target stops where the
                // spring pushes with the force of the step.
                command.target = K.add(K.tip(finger.model, finger.q), command.press.axis, command.press.force / command.stiffness);
                command.press = null;
            } else {
                // Across the line of the press the spring starts anew, where
                // the tip is: a round tip rolls on what it presses on, and
                // the spring would pull it back sideways.
                const off = K.sub(K.tip(finger.model, finger.q), command.press.to);
                command.target = K.add(command.press.to, K.add(off, command.press.axis, -K.dot(off, command.press.axis)), 1);
                command.press.left = 0;
            }
        });
    }
    if (step.op === 'wrap' || step.op === 'press') {
        skill = null;
    }
}

function stepTrouble() {
    if (stats.fastest > SHAKING) {
        return 'The hand shakes';
    }
    // In the stage that looks for the least force the thing is to be lost.
    return scenario !== 'limit' && movedInHand().distance > GONE ? 'The hand has lost what it held' : '';
}

// Where the thing is in the hand, as Rapier has it: its centre in the frame
// of the palm, and its rotation there.
function thingInHand() {
    const inverse = conjugate(hand.palm.rotation);
    return {
        position: rotate(sub(thing.position, hand.palm.position), inverse),
        rotation: multiply(inverse, thing.rotation)
    };
}

// How far the thing has moved in the hand since the reference (m), and how
// far it has turned there (deg).
function movedInHand() {
    if (!stats.reference) {
        return { distance: 0, turned: 0, drop: 0 };
    }
    const now = thingInHand();
    const turn = multiply(conjugate(stats.reference.rotation), now.rotation);
    return {
        distance: distance(now.position, stats.reference.position),
        // Down, while the wrist is at zero.
        drop: stats.reference.position[0] - now.position[0],
        turned: 2 * Math.acos(Math.min(1, Math.abs(turn.w))) / DEG
    };
}

// The force with which the fingers press, as the controller has it: for
// every finger that is on its virtual spring the force of the spring.
function tipForces() {
    const result = {};
    hand.fingers.forEach(function (finger) {
        if (finger.command.mode === 'tip' && finger.result) {
            result[finger.model.name] = Math.hypot(finger.result.force[0], finger.result.force[1], finger.result.force[2]);
        }
    });
    return result;
}

// The force with which the fingers press against the thumb, as they are
// told to: the sum of the caps of their springs. Null when no finger has one.
function pressForce() {
    let total = null;
    hand.fingers.forEach(function (finger) {
        if (finger.command.mode === 'tip' && finger.command.press) {
            total = (total || 0) + finger.command.press.force;
        }
    });
    return total;
}

// What is measured at a mark of the program.
function markStep(step) {
    const moved = movedInHand();
    stats.marks[step.name] = {
        seconds: task.seconds,
        position: thingInHand().position,
        height: thing.position[1],
        moved: moved.distance,
        turned: moved.turned,
        slip: stats.slip,
        slipForce: stats.slipForce,
        lostForce: stats.lostForce,
        spin: stats.spin,
        expected: stats.expected,
        centred: stats.centred,
        forces: tipForces(),
        wrist: hand.wristAngles.slice(),
        angles: hand.fingers.map(function (finger) { return finger.q.slice(); }),
        torques: hand.fingers.map(function (finger) { return finger.joints.map(function (joint) { return joint.torque; }); }),
        standDown: stand.down
    };
    if (step.name === 'grasped' || step.name === 'held') {
        // What the thing does in the hand is measured from here.
        stats.reference = thingInHand();
        stats.slip = 0;
        stats.slipForce = null;
        stats.lostForce = null;
    }
}

function programEnded(state) {
    if (autoDemo) {
        runs[state === 'DONE' ? 'done' : 'failed']++;
    }
}

function runProgram(program) {
    stats = freshStats();
    task.run(program || scenarioSettings().program());
}

// Moves what a step has set going.
function advance(dt) {
    const step = task.step;
    hand.fingers.forEach(function (finger) {
        const command = finger.command;
        if (finger.motion) {
            const motion = finger.motion;
            motion.elapsed = Math.min(motion.seconds, motion.elapsed + dt);
            const blend = smootherstep(motion.elapsed / motion.seconds);
            let value;
            if (motion.kind === 'orbit') {
                // Around the line along x of the palm through `about`.
                const c = Math.cos(motion.by * blend);
                const s = Math.sin(motion.by * blend);
                const y = motion.from[1] - motion.about[0];
                const z = motion.from[2] - motion.about[1];
                value = [motion.from[0], motion.about[0] + c * y - s * z, motion.about[1] + s * y + c * z];
                if (motion.axis) {
                    command.press.axis = [motion.axis[0], c * motion.axis[1] - s * motion.axis[2], s * motion.axis[1] + c * motion.axis[2]];
                }
            } else {
                value = motion.from.map(function (from, k) { return from + (motion.to[k] - from) * blend; });
            }
            if (motion.kind === 'angles') {
                command.angles = value;
            } else {
                command.target = value;
            }
            if (motion.elapsed >= motion.seconds) {
                finger.motion = null;
            }
        }
        if (command.mode === 'tip' && command.press) {
            const press = command.press;
            if (press.left > 0) {
                // The target goes on toward where the finger presses to.
                const by = Math.min(press.left, PRESS.speed * dt);
                command.target = K.add(command.target, press.axis, by);
                press.left -= by;
            }
            if (press.ramp) {
                press.ramp.elapsed = Math.min(press.ramp.seconds, press.ramp.elapsed + dt);
                press.force = press.ramp.from + (press.ramp.to - press.ramp.from) * press.ramp.elapsed / press.ramp.seconds;
                if (press.ramp.elapsed >= press.ramp.seconds) {
                    press.ramp = null;
                }
            }
        }
    });
    if (skill && skill.op === 'wrap' && step && step.op === 'wrap') {
        const moving = Object.keys(step.fingers).some(function (name) {
            return fingerByName(name).rates.some(function (rate) { return Math.abs(rate) > STALL.rate; });
        });
        skill.still = moving ? 0 : skill.still + dt;
    }
    if (hand.wristMotion) {
        const motion = hand.wristMotion;
        motion.elapsed = Math.min(motion.seconds, motion.elapsed + dt);
        const blend = smootherstep(motion.elapsed / motion.seconds);
        hand.wristTarget = motion.from.map(function (from, k) { return from + (motion.to[k] - from) * blend; });
        if (motion.elapsed >= motion.seconds) {
            hand.wristMotion = null;
        }
    }
    if (stand.motion) {
        const motion = stand.motion;
        motion.elapsed = Math.min(motion.seconds, motion.elapsed + dt);
        stand.down = motion.from + (motion.to - motion.from) * smootherstep(motion.elapsed / motion.seconds);
        if (motion.elapsed >= motion.seconds) {
            stand.motion = null;
        }
    }
}

function setMotorForce(joint, force) {
    if (joint.motorForce !== force) {
        joint.joint.setMotorMaxForce(force);
        joint.motorForce = force;
    }
}

// One step of the controller, before each step of Rapier.
function control(dt) {
    readJoints(dt);
    if (autoDemo && task.state === 'IDLE' && physicsTicks * TIME_STEP >= DEMO_START_SECONDS) {
        runProgram();
    }
    task.update(dt);
    advance(dt);
    // Gravity as the palm has it: the hand knows the angles of its wrist.
    const palm = HandModel.palmRotation(hand.wristAngles[0], hand.wristAngles[1]);
    const g = HandModel.toPalm(palm, [0, -G, 0]);
    hand.fingers.forEach(function (finger) {
        finger.result = FingerController.torques(finger.model, finger.q, finger.rates, finger.command, g);
        const motor = finger.command.mode === 'motor';
        finger.joints.forEach(function (joint, k) {
            // A finger that wraps is closed by the motors of its joints: each
            // goes toward its angle at the speed of the step, with no more
            // than its torque of the step.
            //
            // Rapier starts the impulse of a joint motor from zero in every
            // step, so a motor that a contact holds still gives only as much
            // torque as the passes of the solver build up in one step: with
            // these light links, less than its largest torque. See SOLVER.
            setMotorForce(joint, motor ? finger.command.limit[k] : 0);
            if (motor) {
                joint.joint.configureMotorVelocity(
                    clamp(WRIST_GAIN * (finger.command.angles[k] - finger.q[k]), -finger.command.speed, finger.command.speed), SOLVER.motorDamping);
            }
            applyTorque(joint, finger.result.torques[k]);
        });
        const press = finger.command.press;
        if (press) {
            press.held = finger.result.pressing ? press.held + dt : 0;
        }
        stats.fastest = Math.max(stats.fastest, Math.max.apply(null, finger.rates.map(Math.abs)));
    });
    hand.wrist.forEach(function (joint, k) {
        joint.joint.configureMotorVelocity(
            clamp(WRIST_GAIN * (hand.wristTarget[k] - hand.wristAngles[k]), -WRIST_MAX_SPEED, WRIST_MAX_SPEED), SOLVER.motorDamping);
    });
    stand.entry.body.setNextKinematicTranslation(toRapier([stand.entry.position[0], stand.top - stand.down - stand.height / 2, stand.entry.position[2]]));
    // What the thing does in the hand, as Rapier has it.
    const moved = movedInHand();
    stats.slip = Math.max(stats.slip, moved.distance);
    // How far the thing has turned about its own axis since the program
    // began (rad), step by step, so that it counts whole turns.
    const rotation = thing.rotation;
    if (stats.lastSpin) {
        const turn = multiply(conjugate(stats.lastSpin), rotation);
        let angle = 2 * Math.atan2(turn.y, turn.w);
        if (angle > Math.PI) {
            angle -= 2 * Math.PI;
        } else if (angle < -Math.PI) {
            angle += 2 * Math.PI;
        }
        stats.spin += angle;
    }
    stats.lastSpin = Object.assign({}, rotation);
    // How far the fingers say that the roller has turned (rad), from their
    // own joints: see `rolled` in grasp_programs.js.
    if (task.step && task.step.op === 'orbit') {
        const about = task.step.about;
        const say = ['index', 'middle', 'ring'].map(function (name) {
            const finger = fingerByName(name);
            const tip = K.tip(finger.model, finger.q);
            return [Math.atan2(tip[2] - about[1], tip[1] - about[0]), finger.q[1] + finger.q[2] + finger.q[3], finger.model.radius / thing.object.radius];
        });
        if (stats.lastSay) {
            let total = 0;
            say.forEach(function (now, k) {
                total += (1 + now[2]) * (now[0] - stats.lastSay[k][0]) - now[2] * (now[1] - stats.lastSay[k][1]);
            });
            stats.expected += total / say.length;
        }
        stats.lastSay = say;
    } else {
        stats.lastSay = null;
    }
    if (stats.slipForce === null && moved.drop > SLIP) {
        stats.slipForce = pressForce();
    }
    if (stats.lostForce === null && moved.drop > LOST) {
        stats.lostForce = pressForce();
    }
    if (autoDemo && task.done) {
        demoWait += dt;
        if (demoWait > DEMO_PAUSE_SECONDS && !resetPending) {
            // The next stage needs a new scene, which cannot be made in the
            // middle of a step.
            resetPending = true;
            setTimeout(nextStage, 0);
        }
    }
    physicsTicks++;
}

// One step of Rapier, after the controller.
function stepWorld() {
    giveTorques();
    world.step();
    readPoses();
}

function stepPhysics(dt) {
    if (paused) {
        return;
    }
    control(dt);
    stepWorld();
}

function nextStage() {
    if (!resetPending) {
        return;
    }
    const index = SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    scenario = SCENARIOS[(index + 1) % SCENARIOS.length].key;
    manual = { force: 0, mass: 0, friction: 0 };
    resetSimulation(true);
}

// --- What is drawn

// A material of a colour. The colours of this sample are those that the
// screen shows in the Babylon.js sample; Rhodonite takes the colour of a
// material as linear light and would show them pale.
function paint(hex, options) {
    const result = createMaterial(app.engine, hex, options);
    const value = Number.parseInt(hex.replace('#', ''), 16);
    const linear = [value >> 16, value >> 8, value].map(function (part) {
        const level = (part & 255) / 255;
        return level <= 0.04045 ? level / 12.92 : Math.pow((level + 0.055) / 1.055, 2.4);
    });
    result.setParameter('baseColorFactor', Rn.Vector4.fromCopy4(linear[0], linear[1], linear[2], 1));
    return result;
}

function createMaterials() {
    Object.assign(materials, {
        floor: paint('#8c96a3'),
        grid: paint('#a3b1c2', { lighting: false }),
        // The wireframes of the physics shapes, as in the other samples of
        // this stack.
        shape: createMaterial(app.engine, '#ff2bd6', { wireframe: true }),
        forearm: paint('#5f6b7a'),
        knuckle: paint('#3d4a5c'),
        palm: paint('#dfe5ec'),
        link: paint('#c3ccd8'),
        pad: paint('#2f3b4c'),
        can: paint('#d97706'),
        roller: paint('#0f766e'),
        cube: paint('#2563eb'),
        ball: paint('#dc2626'),
        marker: paint('#1f2937'),
        stand: paint('#7b8798'),
        target: paint('#e11d48', { lighting: false })
    });
}

// The lights and the camera. The camera turns about the hand, as the arc
// camera of the Babylon.js sample does.
function createStage() {
    // A light of Rhodonite shines along -Z; its angles turn it about X, then
    // about Y.
    const lights = LIGHTS.map(function (entry) {
        const light = Rn.createLightEntity(app.engine);
        light.getLight().type = Rn.LightType.Directional;
        light.getLight().color = Rn.Vector3.fromCopy3(entry.color[0], entry.color[1], entry.color[2]);
        light.getLight().intensity = entry.intensity;
        light.eulerAngles = Rn.Vector3.fromCopy3(entry.angles[0] * DEG, entry.angles[1] * DEG, 0);
        return light;
    });
    const camera = Rn.createCameraEntity(app.engine, true);
    camera.getCamera().zNear = 20 * U;
    camera.getCamera().zFar = 20;
    camera.getCamera().setFovyAndChangeFocalLength(CAMERA.fov / DEG);
    const target = toRapier(CAMERA.target);
    let alpha = CAMERA.alpha;
    let beta = CAMERA.beta;
    let radius = CAMERA.radius;
    let dragging = false;
    let previousX = 0;
    let previousY = 0;
    function updateCamera() {
        // The angles are those of the left-handed frame.
        const offset = toRapier([radius * Math.cos(alpha) * Math.sin(beta), radius * Math.cos(beta), radius * Math.sin(alpha) * Math.sin(beta)]);
        camera.position = Rn.Vector3.fromCopy3(target.x + offset.x, target.y + offset.y, target.z + offset.z);
        camera.getCamera().direction = Rn.Vector3.fromCopy3(-offset.x / radius, -offset.y / radius, -offset.z / radius);
        camera.getCamera().up = Rn.Vector3.fromCopy3(0, 1, 0);
    }
    function resize() {
        resizeApp(app, canvas);
        const bounds = canvas.parentElement.getBoundingClientRect();
        camera.getCamera().aspect = Math.max(0.1, bounds.width / Math.max(1, bounds.height));
    }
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
        beta = clamp(beta - (event.clientY - previousY) * 0.004, 0.05, CAMERA.lowest);
        previousX = event.clientX;
        previousY = event.clientY;
        updateCamera();
    });
    canvas.addEventListener('pointerup', function () { dragging = false; });
    canvas.addEventListener('pointercancel', function () { dragging = false; });
    canvas.addEventListener('wheel', function (event) {
        event.preventDefault();
        radius = clamp(radius * Math.exp(event.deltaY * 0.001), CAMERA.nearest, CAMERA.farthest);
        updateCamera();
    }, { passive: false });
    const observer = new ResizeObserver(resize);
    observer.observe(canvas.parentElement);
    updateCamera();
    resize();
    return {
        lights: lights, camera: camera, observer: observer,
        resetCamera: function () {
            alpha = CAMERA.alpha;
            beta = CAMERA.beta;
            radius = CAMERA.radius;
            updateCamera();
        }
    };
}

// The floor, its grid of 100 mm and the targets of the fingertips are drawn
// once. The floor is a collision shape, so it has a wireframe too.
function createStaticScene() {
    const floor = mesh({ type: 'box', size: { x: 4000 * U, y: 100 * U, z: 4000 * U }, material: materials.floor });
    floorOverlay = mesh({ type: 'box', size: { x: 4000 * U, y: 100 * U, z: 4000 * U }, material: materials.shape });
    for (const entity of [floor, floorOverlay]) {
        entity.position = Rn.Vector3.fromCopy3(0, -50 * U, 0);
        staticEntities.push(entity);
    }
    for (let i = -10; i <= 10; i++) {
        const along = mesh({ type: 'box', size: { x: 1 * U, y: 1 * U, z: 2000 * U }, material: materials.grid });
        along.position = Rn.Vector3.fromCopy3(i * 100 * U, 2 * U, 0);
        const across = mesh({ type: 'box', size: { x: 2000 * U, y: 1 * U, z: 1 * U }, material: materials.grid });
        across.position = Rn.Vector3.fromCopy3(0, 2 * U, i * 100 * U);
        staticEntities.push(along, across);
    }
    // The targets of the tips: what is drawn to show the task. None of it is
    // a body of Rapier.
    display = {
        targets: HandModel.fingers.map(function () {
            const entity = mesh({ type: 'sphere', radius: 2.5 * U, widthSegments: 10, heightSegments: 8, material: materials.target });
            entity.getSceneGraph().isVisible = false;
            staticEntities.push(entity);
            return entity;
        })
    };
}

function setPose(entity, position, rotation) {
    entity.position = Rn.Vector3.fromCopy3(position.x, position.y, position.z);
    entity.rotation = Rn.Quaternion.fromCopy4(rotation.x, rotation.y, rotation.z, rotation.w);
}

// A vector of Rapier turned by a quaternion of Rapier.
function turnRapier(v, q) {
    const r = rotate([v.x, v.y, v.z], q);
    return { x: r[0], y: r[1], z: r[2] };
}

function multiplyRapier(a, b) {
    return multiply(a, b);
}

function syncVisuals() {
    if (!hand) {
        return;
    }
    for (const visual of visuals) {
        const t = visual.entry.body.translation();
        const q = visual.entry.body.rotation();
        const offset = turnRapier(visual.offset, q);
        setPose(visual.entity, { x: t.x + offset.x, y: t.y + offset.y, z: t.z + offset.z }, multiplyRapier(q, visual.rotation));
    }
    if (shapesVisible) {
        for (const overlay of overlays) {
            const t = overlay.collider.translation();
            const q = overlay.collider.rotation();
            for (const part of overlay.parts) {
                const offset = turnRapier(part.offset, q);
                setPose(part.entity, { x: t.x + offset.x, y: t.y + offset.y, z: t.z + offset.z }, q);
            }
        }
    }
    updateDisplay();
}

function updateDisplay() {
    const palm = hand.palm.rotation;
    hand.fingers.forEach(function (finger, i) {
        const entity = display.targets[i];
        const shown = finger.command.mode === 'tip' && !(finger.command.press && finger.command.press.left === 0);
        entity.getSceneGraph().isVisible = shown;
        if (shown) {
            const at = toRapier(add(hand.palm.position, rotate(finger.command.target, palm)));
            entity.position = Rn.Vector3.fromCopy3(at.x, at.y, at.z);
        }
    });
}

// --- The panel

// The two lines of numbers over the picture: what this stage is about.
function hudRows(moved, forces) {
    const held = stats.reference ? (moved.distance * 1000).toFixed(1) + ' mm' : '--';
    const wrist = (Math.round(hand.wristAngles[0] / DEG) || 0) + ' deg';
    if (scenario === 'power') {
        return [['The wrist has turned', wrist], ['The can has moved in the hand', held]];
    }
    if (scenario === 'pinch') {
        return [['The index presses with', forces.index !== undefined ? forces.index.toFixed(1) + ' N' : '--'], ['The cube has moved in the hand', held]];
    }
    if (scenario === 'tripod') {
        return [['The wrist has turned', wrist], ['The ball has turned in the hand', stats.reference ? moved.turned.toFixed(0) + ' deg' : '--']];
    }
    if (scenario === 'limit') {
        const press = pressForce();
        return [
            stats.lostForce !== null ? ['The cube was lost at', stats.lostForce.toFixed(2) + ' N'] : ['Two fingers press with', press === null ? '--' : press.toFixed(2) + ' N'],
            ['Friction needs', leastForce().toFixed(2) + ' N']
        ];
    }
    return [['The roller has turned', (Math.round(stats.spin / DEG) || 0) + ' deg'], ['The fingers say', (Math.round(stats.expected / DEG) || 0) + ' deg']];
}

function updateReadouts() {
    if (!hand) {
        return;
    }
    if (!Number.isFinite(thing.position[0] + hand.palm.position[0] + hand.fingers[0].q[0])) {
        reportError(new Error('Non-finite physics state. Reload the page to restart.'));
        return;
    }
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    const moved = movedInHand();
    const forces = tipForces();
    const stage = SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    text('demo-stage', autoDemo ? scenarioSettings().label : 'Auto Demo is off: choose a grasp and run it.');
    text('program-step', task.step ? (task.index + 1) + ' / ' + task.program.length + ': ' + task.step.label
        : task.state === 'DONE' ? 'done' : task.state === 'FAILED' ? 'failed' : '--');
    text('result', task.state === 'FAILED' ? 'FAILED: ' + task.failure
        : task.state === 'DONE' ? 'Done in ' + task.seconds.toFixed(1) + ' s' : task.busy ? 'running' : '--');
    text('counts', runs.done + ' / ' + runs.failed);
    text('forces', Object.keys(forces).length ? Object.keys(forces).map(function (name) { return name + ' ' + forces[name].toFixed(2); }).join(', ') + ' N' : '--');
    text('moved', stats.reference ? (moved.distance * 1000).toFixed(2) + ' mm, ' + moved.turned.toFixed(1) + ' deg' : '--');
    text('wrist', (hand.wristAngles[0] / DEG).toFixed(1) + ' / ' + (hand.wristAngles[1] / DEG).toFixed(1) + ' deg');
    text('hud-stage', autoDemo ? 'Stage ' + (stage + 1) + ' of ' + SCENARIOS.length + ': ' + scenarioSettings().name : scenarioSettings().name);
    text('hud-say', task.state === 'FAILED' ? 'Failed: ' + task.failure + '.' : scenarioSettings().say);
    const rows = hudRows(moved, forces);
    text('hud-first-label', rows[0][0]);
    text('hud-force', rows[0][1]);
    text('hud-second-label', rows[1][0]);
    text('hud-moved', rows[1][1]);
    text('spin', (stats.spin / DEG).toFixed(1) + ' / ' + (stats.expected / DEG).toFixed(1) + ' deg');
    text('least', scenario === 'limit' ? leastForce().toFixed(2) + ' N / ' + (stats.lostForce !== null ? stats.lostForce.toFixed(2) + ' N' : '--') : '--');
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
    control(TIME_STEP);
    stepWorld();
    syncVisuals();
    updateReadouts();
}

// The bodies whose collision shapes are drawn: those of the hand, the floor,
// the stand and the thing.
function shapeBodies() {
    return hand.bodies.concat([ground, stand.entry, thing.entry]);
}

// How many bodies have their collision shapes drawn.
function drawnShapeBodies() {
    if (!shapesVisible) {
        return 0;
    }
    const drawn = new Set();
    for (const overlay of overlays) {
        if (overlay.parts.every(function (part) { return part.entity.getSceneGraph().isVisible; })) {
            drawn.add(overlay.entry);
        }
    }
    if (floorOverlay.getSceneGraph().isVisible) {
        drawn.add(ground);
    }
    return drawn.size;
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const overlay of overlays) {
        for (const part of overlay.parts) {
            part.entity.getSceneGraph().isVisible = visible;
        }
    }
    floorOverlay.getSceneGraph().isVisible = visible;
    syncVisuals();
}

function disposeWorld() {
    disposeEntities(app.engine, worldEntities);
    visuals = [];
    overlays = [];
    world?.free();
    world = null;
    hand = null;
    thing = null;
    stand = null;
}

// A new scene. The Auto Demo keeps its count of programs from stage to stage,
// and whether the collision shapes are drawn.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
        shapesVisible = false;
    }
    disposeWorld();
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
    loop.reset();
    stage.resetCamera();
    createWorld();
    syncControls();
}

// The sliders show what the grasp is run with: what the stage has, until
// they are moved.
function showSliders(values) {
    const force = gripForce();
    const mass = manual.mass || P.objects[scenarioSettings().object].mass;
    document.getElementById('force').disabled = force === null;
    document.getElementById('force-value').textContent = force === null ? 'the fingers close until they stop' : force.toFixed(1) + ' N';
    document.getElementById('mass-value').textContent = (mass * 1000).toFixed(0) + ' g';
    document.getElementById('friction-value').textContent = fingerFriction().toFixed(2);
    if (values) {
        document.getElementById('force').value = force === null ? 0 : force;
        document.getElementById('mass').value = mass * 1000;
        document.getElementById('friction').value = fingerFriction();
    }
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    showSliders(true);
    document.getElementById('shapes').checked = shapesVisible;
    document.getElementById('pause').textContent = 'Pause';
    setDemo(autoDemo);
    setPhysicsShapes(shapesVisible);
    updateReadouts();
}

function setupControls() {
    const select = document.getElementById('scenario');
    for (const entry of SCENARIOS) {
        select.add(new Option(entry.name, entry.key));
    }
    select.addEventListener('change', function (event) {
        scenario = event.target.value;
        manual = { force: 0, mass: 0, friction: 0 };
        resetSimulation();
    });
    // A slider that is moved turns the Auto Demo off, and the grasp is run
    // with what the sliders say.
    [['force', 1], ['mass', 0.001], ['friction', 1]].forEach(function (entry) {
        const input = document.getElementById(entry[0]);
        input.addEventListener('input', function () {
            manual[entry[0]] = Number(input.value) * entry[1];
            showSliders(false);
        });
        input.addEventListener('change', function () {
            autoDemo = false;
            resetSimulation(true);
        });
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
    document.getElementById('shapes').addEventListener('change', function (event) {
        setPhysicsShapes(event.target.checked);
    });
    document.getElementById('pause').addEventListener('click', function () {
        setPaused(!paused);
    });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', function () {
        autoDemo = true;
        scenario = SCENARIOS[0].key;
        manual = { force: 0, mass: 0, friction: 0 };
        resetSimulation();
    });
    syncControls();
}

// What Rapier and the render pass of Rhodonite hold.
function counts() {
    return {
        bodies: world.bodies.len(),
        colliders: world.colliders.len(),
        joints: world.impulseJoints.len(),
        renderEntities: app.renderPass.entities.length,
        entities: staticEntities.length + worldEntities.length
    };
}

// For the tests and the browser console.
window.sample = {
    TIME_STEP, DEG, G, U, P, K, GROUP, PAD, SOLVER, SCENARIOS, CAMERA, STAND_FRICTION, RAPIER, Rn,
    RHODONITE_VERSION, RAPIER_VERSION,
    get app() { return app; },
    get world() { return world; },
    get hand() { return hand; },
    get thing() { return thing; },
    get stand() { return stand; },
    get task() { return task; },
    get stats() { return stats; },
    get runs() { return runs; },
    get physicsTicks() { return physicsTicks; },
    get autoDemo() { return autoDemo; },
    get paused() { return paused; },
    get shapesVisible() { return shapesVisible; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get manual() { return manual; },
    set manual(value) { manual = value; },
    get renderer() { return app.renderer; },
    add, sub, scale, dot, cross, multiply, conjugate, rotate, toRapier, fromRapier, rotationToRapier,
    jointAngle, thingInHand, movedInHand, tipForces, pressForce, leastForce, gripForce, fingerByName, runProgram,
    shapeBodies, drawnShapeBodies, setDemo, setPaused, setPhysicsShapes, resetSimulation, updateReadouts, syncVisuals, counts, stepOnce,
    advanceFixed(seconds, inspect) {
        for (let index = 0; index < Math.round(seconds / TIME_STEP); index++) {
            stepPhysics(TIME_STEP);
            if (inspect && inspect(index) === true) {
                break;
            }
        }
        syncVisuals();
        updateReadouts();
    },
    // Draws a frame now. Rhodonite places its entities when it draws.
    draw() {
        syncVisuals();
        updateReadouts();
        render(app);
    },
    stopLoop() {
        manualMode = true;
        loop.stop();
    },
    startLoop() {
        manualMode = false;
        loop.start();
    }
};

async function init() {
    await loadRapier();
    app = await createApp(canvas, new URLSearchParams(location.search).get('renderer') || 'auto');
    stage = createStage();
    createMaterials();
    createStaticScene();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    createWorld();
    setupControls();
    app.engine.startRenderLoop(function (time) {
        if (lastFrameTime === 0) {
            lastFrameTime = time;
        }
        const delta = Math.min((time - lastFrameTime) / 1000, 0.1);
        lastFrameTime = time;
        if (!manualMode) {
            loop.advance(delta);
        }
        syncVisuals();
        updateReadouts();
        render(app);
    });
    document.getElementById('status').textContent = app.renderer + ' | Rhodonite ' + RHODONITE_VERSION +
        ' | Rapier ' + RAPIER_VERSION + ' | Physics: 960 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
