import * as pc from 'playcanvas';
import {
    AMMO_URLS, PLAYCANVAS_VERSION, FixedStepLoop, alignFromY, configurePhysics, createApp, createShapeOverlay,
    destroyEntity, destroyMaterial, hasTwoFrictionDirections, loadAmmo, material, useTwoFrictionDirections
} from '../ammo-common.js?v=20261202b';

// Ammo and the controller of the fingers step 960 times a second: the hand
// is small and light, and its fingers are driven by torques.
const TIME_STEP = 1 / 960;
const DEG = Math.PI / 180;
const G = 9.81;
const P = GraspPrograms;
const K = FingerKinematics;
const U = HandModel.unit;
const V3 = LeftHanded.Vector3;
const Q = LeftHanded.Quaternion;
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
const SHAPE_ALPHA = 0.3;
const RATE = { steps: 2 };
// The pad of a fingertip is the round end of the last link, drawn out by this
// much to either side, across the finger: a short capsule. Across the finger,
// the pad lies along a roller that the fingers roll, and it touches the
// roller at two points: they keep the roller from leaning. Havok keeps a
// point at each end of a capsule even when one end is in the air; Bullet
// keeps the points that touch, and a pad that is not quite flat touches at
// one end only. The force at that end turns the finger about its own length,
// which the springs of the joint angles hold only weakly.
const PAD = 4 * U;
// The fingers bring what they roll back to its place by no more than this.
const CENTRE = { most: 6 * U };
// A wrap has ended when no joint has moved faster than this (rad/s) for this
// long (s), and a finger presses when its spring has been at its cap for
// this long. Bullet leaves the joints of fingers that press on the can
// trembling by up to 0.07 degrees from one step to the next, with no motion
// in the mean: over two steps that is a rate of up to 1.2 rad/s. So a joint
// is still while it stays within rate x seconds of where it was.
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
// The stand is smooth: what stands on it has to slide a little when the
// fingers close on it.
const STAND_FRICTION = 0.2;
const DEMO_START_SECONDS = 0.5;
const DEMO_PAUSE_SECONDS = 2.5;
// The iterations of the Bullet solver in a step. Bullet solves the 22 joints
// of the hand one after the other, and the links are light. 200 or 400
// iterations hold the roller more firmly, but take 1.4 and 2.0 ms for a step
// of 1/960 s, where 100 take 0.6 ms.
const SOLVER = { iterations: 100 };
// A can and the roller are prisms of 16 sides, as in the Babylon.js sample.
// Bullet finds the contact of two boxes at up to four points at once, and
// that of a convex hull at one point in a step; a prism is therefore made of
// 8 boxes, each from one side to the opposite one (as the disks of the Cube
// Solver Hand).
const PRISM_SIDES = 16;
// The ArcRotateCamera of the Babylon.js sample (alpha, beta, radius, target,
// limits), as the yaw and elevation of the orbit camera, mirrored like the
// scene.
const CAMERA = { alpha: -1.15, beta: 1.05, radius: 340 * U, target: [100 * U, 290 * U, -50 * U], fov: 0.8,
    minRadius: 250 * U, maxRadius: 4000 * U, nearClip: 20 * U };
const VIEW = {
    yaw: Math.atan2(Math.cos(CAMERA.alpha), -Math.sin(CAMERA.alpha)) / DEG,
    elevation: 90 - CAMERA.beta / DEG,
    // The upper beta limit of the Babylon.js camera, PI / 2.02, as the lowest
    // elevation, and its lower limit of 0.01 as the highest.
    lowest: 90 - 90 / 1.01,
    highest: 90 - 0.01 / DEG
};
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
const materials = {};
// The meshes that are made once and kept: those of the pads, the prisms and
// the band of the ball.
const meshes = {};
let app;
let device;
let camera;
let orbit;
let loop;
let resizeObserver;
let physicsUsed = false;
// The page does not step the physics by itself: after an error, and while a
// test steps it.
let manualMode = false;
let worldRoot;
let torqueVector;
let hand;
let thing;
let stand;
let ground;
let task;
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
let display;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    // The physics stops.
    manualMode = true;
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

// --- The two frames
//
// The kinematics, the programs and the numbers of the panel are those of the
// Babylon.js sample, in its left-handed frame (left-handed-math.js).
// PlayCanvas and Ammo are right-handed, so Z is mirrored where they meet the
// scene: a point (x, y, z) is (x, y, -z) in the scene, a turn about a
// left-handed axis (x, y, z) is the same turn about the axis (-x, -y, z), and
// a quaternion (x, y, z, w) is (-x, -y, z, w). The moments of inertia about
// the axes of a body are the same in both frames.

function rotate(vector, quaternion) {
    const result = new V3();
    vector.rotateByQuaternionToRef(quaternion, result);
    return result;
}

function toVector(point) {
    return new V3(point[0], point[1], point[2]);
}

function toPc(vector) {
    return new pc.Vec3(vector.x, vector.y, -vector.z);
}

function toPcAxis(vector) {
    return new pc.Vec3(-vector.x, -vector.y, vector.z);
}

function toPcQuat(quaternion) {
    return new pc.Quat(-quaternion.x, -quaternion.y, quaternion.z, quaternion.w);
}

// A rotation as nine numbers row by row, as a left-handed quaternion.
function toQuaternion(r) {
    const trace = r[0] + r[4] + r[8];
    let s;
    if (trace > 0) {
        s = 0.5 / Math.sqrt(trace + 1);
        return new Q((r[7] - r[5]) * s, (r[2] - r[6]) * s, (r[3] - r[1]) * s, 0.25 / s);
    }
    if (r[0] > r[4] && r[0] > r[8]) {
        s = 2 * Math.sqrt(1 + r[0] - r[4] - r[8]);
        return new Q(0.25 * s, (r[1] + r[3]) / s, (r[2] + r[6]) / s, (r[7] - r[5]) / s);
    }
    if (r[4] > r[8]) {
        s = 2 * Math.sqrt(1 + r[4] - r[0] - r[8]);
        return new Q((r[1] + r[3]) / s, 0.25 * s, (r[5] + r[7]) / s, (r[2] - r[6]) / s);
    }
    s = 2 * Math.sqrt(1 + r[8] - r[0] - r[4]);
    return new Q((r[2] + r[6]) / s, (r[5] + r[7]) / s, 0.25 * s, (r[3] - r[1]) / s);
}

// A point of the palm in the scene, for the rotation r of the palm.
function sceneAt(r, point) {
    const v = HandModel.toScene(r, point);
    return new V3(WRIST_AT[0] + v[0], WRIST_AT[1] + v[1], WRIST_AT[2] + v[2]);
}

// The rotation that takes the X axis to a direction. PlayCanvas takes the X
// axis of the entity of a joint as the axis of the joint.
function alignX(direction) {
    return new pc.Quat().setFromDirections(pc.Vec3.RIGHT, direction.clone().normalize());
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

// The friction of the hand and of what it holds.
function fingerFriction() {
    return manual.friction || P.friction;
}

// The friction that a body of the scene is given, for a friction of
// `wanted` where it touches what the hand holds. Havok takes the smaller of
// the frictions of two bodies, and Bullet their product: what the hand holds
// has the friction of the fingers, and the hand has 1, so that a contact of
// the two has that friction in both engines. The stand, the floor, the
// forearm and the wrist have the smaller of their friction of the Babylon.js
// sample and that of the thing, divided by the latter.
function frictionFor(wanted) {
    return Math.min(wanted, fingerFriction()) / fingerFriction();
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

// --- Bodies and joints

// A body as the Babylon.js sample sees its mesh: its position and
// rotationQuaternion in the left-handed frame, read from Bullet. Bullet puts
// the origin of a body at its centre of mass; `center` is where that is in
// the frame of the body of the Babylon.js sample, whose origin is at a joint.
function bodyView(entity, center) {
    return {
        entity: entity,
        get rotationQuaternion() {
            const r = entity.rigidbody.body.getWorldTransform().getRotation();
            return new Q(-r.x(), -r.y(), r.z(), r.w());
        },
        get position() {
            const transform = entity.rigidbody.body.getWorldTransform();
            const o = transform.getOrigin();
            const at = new V3(o.x(), o.y(), -o.z());
            if (!center) {
                return at;
            }
            const r = transform.getRotation();
            return at.subtract(rotate(center, new Q(-r.x(), -r.y(), r.z(), r.w())));
        }
    };
}

// A mesh on a body, for the eye only: a primitive of a size, or a mesh.
function decorate(parent, name, type, look, position, size, rotation) {
    const entity = new pc.Entity(name);
    entity.addComponent('render', typeof type === 'string'
        ? { type: type, material: look, receiveShadows: false }
        : { meshInstances: [new pc.MeshInstance(type, look)], receiveShadows: false });
    entity.setLocalPosition(position || pc.Vec3.ZERO);
    if (size) {
        entity.setLocalScale(size);
    }
    if (rotation) {
        entity.setLocalRotation(rotation);
    }
    parent.addChild(entity);
    return entity;
}

// A body: an entity at `center` with `rotation` (both left-handed), with its
// collision shapes. A shape is { type: 'box', size } or { type: 'sphere',
// radius } or { type: 'capsule', radius, length (from end to end), axis 0 or
// 1 }, at `at` and turned by `turn` in the frame of the body (left-handed).
// Every shape has a white wireframe of its size. `inertia` holds the moments
// of inertia (kg m^2) about the axes of the body; Bullet would take those of
// a body of several shapes from a box around them. A dynamic body never
// sleeps: PlayCanvas moves an entity only while its body is awake.
function createBody(options) {
    const entity = new pc.Entity(options.name);
    entity.setPosition(toPc(options.center));
    entity.setRotation(toPcQuat(options.rotation));
    entity.overlays = [];
    worldRoot.addChild(entity);
    // A body of one shape at its origin has that shape; any other body has
    // a compound shape. Bullet finds the contacts of a compound shape child
    // by child, which takes longer.
    const single = options.shapes.length === 1 && !options.shapes[0].at && !options.shapes[0].turn;
    options.shapes.forEach(function (shape, k) {
        let child = entity;
        if (!single) {
            child = new pc.Entity(options.name + '-shape-' + k);
            child.setLocalPosition(shape.at ? toPc(shape.at) : pc.Vec3.ZERO);
            if (shape.turn) {
                child.setLocalRotation(toPcQuat(shape.turn));
            }
        }
        let overlay;
        if (shape.type === 'box') {
            child.addComponent('collision', { type: 'box', halfExtents: new pc.Vec3(shape.size[0] / 2, shape.size[1] / 2, shape.size[2] / 2) });
            overlay = { type: 'box', scale: new pc.Vec3(shape.size[0], shape.size[1], shape.size[2]) };
        } else if (shape.type === 'sphere') {
            child.addComponent('collision', { type: 'sphere', radius: shape.radius });
            overlay = { type: 'sphere', scale: new pc.Vec3(2 * shape.radius, 2 * shape.radius, 2 * shape.radius) };
        } else {
            child.addComponent('collision', { type: 'capsule', radius: shape.radius, height: shape.length, axis: shape.axis });
            overlay = { type: 'capsule', radius: shape.radius, height: shape.length };
        }
        if (!single) {
            entity.addChild(child);
        }
        const wire = createShapeOverlay(app, child, Object.assign({ name: options.name + '-wire-' + k, material: materials.shape }, overlay));
        if (shape.type === 'capsule' && shape.axis === 0) {
            wire.setLocalEulerAngles(0, 0, 90);
        }
        wire.enabled = shapesVisible;
        entity.overlays.push(wire);
    });
    if (!single) {
        entity.addComponent('collision', { type: 'compound' });
    }
    entity.addComponent('rigidbody', {
        type: options.type || (options.mass > 0 ? 'dynamic' : 'static'),
        mass: options.mass || 0, friction: options.friction, restitution: 0,
        linearDamping: 0, angularDamping: 0, group: options.group, mask: options.mask
    });
    if (options.mass > 0) {
        const body = entity.rigidbody.body;
        const moments = new Ammo.btVector3(options.inertia[0], options.inertia[1], options.inertia[2]);
        body.setMassProps(options.mass, moments);
        body.updateInertiaTensor();
        Ammo.destroy(moments);
        body.setActivationState(4);
    }
    entity.view = bodyView(entity, options.originAt);
    return entity;
}

function boxInertia(mass, size) {
    return [mass * (size[1] * size[1] + size[2] * size[2]) / 12, mass * (size[0] * size[0] + size[2] * size[2]) / 12,
        mass * (size[0] * size[0] + size[1] * size[1]) / 12];
}

// The mesh of a capsule of a radius and a length from end to end, along X.
function capsuleMesh(radius, length) {
    const key = 'capsule-' + radius + '-' + length;
    if (!meshes[key]) {
        meshes[key] = pc.Mesh.fromGeometry(device, new pc.CapsuleGeometry({
            radius: radius, height: length, sides: 24, heightSegments: 1, capSegments: 8
        }));
        // A mesh is destroyed with the last entity that shows it; this count
        // keeps it for the next scene.
        meshes[key].incRefCount();
    }
    return meshes[key];
}

// The mesh of a prism of PRISM_SIDES sides along Y, flat-shaded, with its
// corners at `radius` from the axis.
function prismMesh(radius, length) {
    const key = 'prism-' + radius + '-' + length;
    if (meshes[key]) {
        return meshes[key];
    }
    const positions = [];
    const normals = [];
    const indices = [];
    const half = length / 2;
    const corner = function (k) {
        const angle = 2 * Math.PI * k / PRISM_SIDES;
        return [radius * Math.cos(angle), radius * Math.sin(angle)];
    };
    for (let k = 0; k < PRISM_SIDES; k++) {
        const a = corner(k);
        const b = corner(k + 1);
        const middle = 2 * Math.PI * (k + 0.5) / PRISM_SIDES;
        const first = positions.length / 3;
        positions.push(a[0], -half, a[1], b[0], -half, b[1], b[0], half, b[1], a[0], half, a[1]);
        for (let n = 0; n < 4; n++) {
            normals.push(Math.cos(middle), 0, Math.sin(middle));
        }
        indices.push(first, first + 2, first + 1, first, first + 3, first + 2);
    }
    [1, -1].forEach(function (side) {
        const first = positions.length / 3;
        positions.push(0, side * half, 0);
        normals.push(0, side, 0);
        for (let k = 0; k < PRISM_SIDES; k++) {
            const a = corner(k);
            positions.push(a[0], side * half, a[1]);
            normals.push(0, side, 0);
        }
        for (let k = 0; k < PRISM_SIDES; k++) {
            const a = first + 1 + k;
            const b = first + 1 + (k + 1) % PRISM_SIDES;
            if (side > 0) {
                indices.push(first, b, a);
            } else {
                indices.push(first, a, b);
            }
        }
    });
    const mesh = new pc.Mesh(device);
    mesh.setPositions(positions);
    mesh.setNormals(normals);
    mesh.setIndices(indices);
    mesh.update();
    mesh.incRefCount();
    meshes[key] = mesh;
    return mesh;
}

function torusMesh(ringRadius, tubeRadius) {
    const key = 'torus-' + ringRadius + '-' + tubeRadius;
    if (!meshes[key]) {
        meshes[key] = pc.Mesh.fromGeometry(device, new pc.TorusGeometry({
            ringRadius: ringRadius, tubeRadius: tubeRadius, segments: 32, sides: 12
        }));
        meshes[key].incRefCount();
    }
    return meshes[key];
}

// A joint with one axis: the child turns about `axis` of the parent (both
// in the frames of the Babylon.js sample). Its angle is how far `perpChild`
// of the child is turned from `perpParent` of the parent. It is a hinge of
// Bullet, made with the bodies where they are, at the angle `build`: the
// angle of the hinge of Bullet is the joint angle less `build`, and its
// limits are those of the joint less `build`.
function hinge(name, parent, child, pivot, axis, perpParent, perpChild, limits, build) {
    const entity = new pc.Entity(name);
    entity.setPosition(toPc(pivot));
    entity.setRotation(alignX(toPcAxis(rotate(axis, parent.build))));
    worldRoot.addChild(entity);
    entity.addComponent('joint', {
        type: pc.JOINTTYPE_HINGE, entityA: child.entity, entityB: parent.entity, enableCollision: false,
        enableLimits: true, limits: new pc.Vec2((limits[0] - build) / DEG, (limits[1] - build) / DEG),
        motorSpeed: 0, maxMotorForce: 0
    });
    return {
        entity: entity, parent: parent.view, child: child.view, axis: axis, perpParent: perpParent, perpChild: perpChild,
        limits: limits, torque: 0, motorForce: 0
    };
}

// The motor of a hinge: a speed (rad/s) and the largest torque (N m).
// PlayCanvas takes the speed in deg/s, and it turns the torque into the
// largest impulse of a step.
function driveHinge(joint, speed, torque) {
    if (joint.motorForce !== torque) {
        joint.entity.joint.maxMotorForce = torque;
        joint.motorForce = torque;
    }
    joint.entity.joint.motorSpeed = speed / DEG;
}

// The hand with the wrist at `wristAngles` and every finger at its angles
// of `fingerAngles`: a body for the forearm, the link of the wrist, the
// palm, and for every finger its knuckle and its three links. The bodies
// have no damping of their own.
function createHand(wristAngles, fingerAngles) {
    const constraints = [];
    const bodies = [];
    const keep = function (entity, name, build) {
        const entry = { name: name, entity: entity, view: entity.view, build: build, overlays: entity.overlays };
        bodies.push(entry);
        return entry;
    };
    const X = new V3(1, 0, 0);
    const Y = new V3(0, 1, 0);
    const zero = new V3(0, 0, 0);
    const rPalm = HandModel.palmRotation(wristAngles[0], wristAngles[1]);
    const rLink = HandModel.palmRotation(wristAngles[0], 0);
    const qPalm = toQuaternion(rPalm);
    const qLink = toQuaternion(rLink);
    const qMount = toQuaternion(HandModel.mount);
    const wristMask = GROUP.world | GROUP.thing;
    const at = function (r, point) { return toVector(HandModel.toScene(r, point)); };

    const forearmEntity = createBody({
        name: 'forearm', center: toVector(WRIST_AT), rotation: qMount, mass: 0,
        shapes: [{ type: 'box', size: HandModel.forearm.size, at: toVector(HandModel.forearm.center) }],
        friction: frictionFor(0.5), group: GROUP.palm, mask: wristMask
    });
    decorate(forearmEntity, 'forearm-mesh', 'box', materials.forearm, toPc(toVector(HandModel.forearm.center)), new pc.Vec3(...HandModel.forearm.size));
    const forearm = keep(forearmEntity, 'forearm', qMount);

    // The link of the wrist and the palm have their centres of mass at the
    // centres of their boxes.
    const wristEntity = createBody({
        name: 'wrist-link', center: toVector(WRIST_AT).add(at(rLink, HandModel.wristLink.center)), rotation: qLink,
        originAt: toVector(HandModel.wristLink.center), mass: HandModel.wristLink.mass,
        inertia: [HandModel.wristLink.inertia, HandModel.wristLink.inertia, HandModel.wristLink.inertia],
        shapes: [{ type: 'box', size: HandModel.wristLink.size }],
        friction: frictionFor(0.5), group: GROUP.palm, mask: wristMask
    });
    decorate(wristEntity, 'wrist-link-mesh', 'box', materials.wrist, null, new pc.Vec3(...HandModel.wristLink.size));
    const wristLink = keep(wristEntity, 'wrist-link', qLink);
    const palmEntity = createBody({
        name: 'palm', center: sceneAt(rPalm, HandModel.palm.center), rotation: qPalm,
        originAt: toVector(HandModel.palm.center), mass: HandModel.palm.mass, inertia: boxInertia(HandModel.palm.mass, HandModel.palm.size),
        shapes: [{ type: 'box', size: HandModel.palm.size }],
        friction: 1, group: GROUP.palm, mask: wristMask | (ALL_FINGERS & ~0xf8)
    });
    decorate(palmEntity, 'palm-mesh', 'box', materials.palm, null, new pc.Vec3(...HandModel.palm.size));
    const palm = keep(palmEntity, 'palm', qPalm);

    const wristCentre = toVector(WRIST_AT);
    const wrist = [
        hinge('wrist-turn', forearm, wristLink, wristCentre, Y, X, X, HandModel.wrist.limits[0], wristAngles[0]),
        hinge('wrist-bend', wristLink, palm, wristCentre, X, Y, Y, HandModel.wrist.limits[1], wristAngles[1])
    ];
    wrist.forEach(function (joint) {
        driveHinge(joint, 0, HandModel.wrist.torque);
        constraints.push(joint);
    });

    const fingers = HandModel.fingers.map(function (finger, i) {
        const q = fingerAngles[i];
        const f = K.frame(finger, q);
        const own = (GROUP.inner << i) | (GROUP.outer << i);
        const others = ALL_FINGERS & ~own;
        const innerMask = GROUP.world | GROUP.thing | others;
        const outerMask = innerMask | GROUP.palm;
        const radius = finger.radius;
        // The knuckle: a ball that turns with joint 0. See hand_model.js for
        // why it is not left with the moments of inertia of its ball.
        const rKnuckle = HandModel.multiply(rPalm, [f.bend[0], f.forward[0], finger.Z[0], f.bend[1], f.forward[1], finger.Z[1], f.bend[2], f.forward[2], finger.Z[2]]);
        const qKnuckle = toQuaternion(rKnuckle);
        const knuckleEntity = createBody({
            name: finger.name + '-knuckle', center: sceneAt(rPalm, finger.base), rotation: qKnuckle,
            mass: finger.masses[0], inertia: [finger.knuckleInertia, finger.knuckleInertia, finger.knuckleInertia],
            shapes: [{ type: 'sphere', radius: radius }],
            friction: 1, group: GROUP.inner << i, mask: innerMask
        });
        decorate(knuckleEntity, finger.name + '-knuckle-mesh', 'sphere', materials.knuckle, null, new pc.Vec3(2 * radius, 2 * radius, 2 * radius));
        const knuckle = keep(knuckleEntity, finger.name + '-knuckle', qKnuckle);
        const links = [0, 1, 2].map(function (k) {
            const length = finger.lengths[k];
            const along = f.along[k];
            const pad = f.pad[k];
            const qLinkK = toQuaternion(HandModel.multiply(rPalm, [f.bend[0], along[0], pad[0], f.bend[1], along[1], pad[1], f.bend[2], along[2], pad[2]]));
            const membership = (k === 0 ? GROUP.inner : GROUP.outer) << i;
            const collide = k === 0 ? innerMask : outerMask;
            // A link is a rod with round ends, and so is its collision shape.
            // Its body has its origin at its centre of mass, half way along.
            let shapes;
            if (k === 2) {
                // The last link is two shapes: the rod up to its round end,
                // and the pad of the fingertip, which is that round end drawn
                // out by PAD to either side. See PAD.
                // Bullet finds one contact point of a capsule at a time, where
                // Havok finds one at each end: a ball of the radius of the
                // capsule at each end of the pad lets Bullet find a point at
                // each end too, when the pad lies flat on what it touches. The
                // balls lie within the capsule and add nothing to its shape.
                const rod = length - radius;
                shapes = [
                    { type: 'capsule', radius: radius, length: rod + 2 * radius, axis: 1, at: new V3(0, rod / 2 - length / 2, 0) },
                    { type: 'capsule', radius: radius, length: 2 * PAD + 2 * radius, axis: 0, at: new V3(0, length / 2, 0) },
                    { type: 'sphere', radius: radius, at: new V3(-PAD, length / 2, 0) },
                    { type: 'sphere', radius: radius, at: new V3(PAD, length / 2, 0) }
                ];
            } else {
                shapes = [{ type: 'capsule', radius: radius, length: length + 2 * radius, axis: 1 }];
            }
            const inertia = K.capsule(finger.masses[k + 1], length, radius);
            const entity = createBody({
                name: finger.name + '-link-' + (k + 1), center: sceneAt(rPalm, K.add(f.joints[k], along, length / 2)), rotation: qLinkK,
                originAt: new V3(0, length / 2, 0), mass: finger.masses[k + 1], inertia: [inertia.across, inertia.axial, inertia.across],
                shapes: shapes, friction: 1, group: membership, mask: collide
            });
            // It is drawn as a tube, with one ball at each joint and one at
            // the tip: two links that each drew their round ends would draw
            // the same ball twice at a joint.
            decorate(entity, entity.name + '-mesh', 'cylinder', k === 2 ? materials.pad : materials.link, null, new pc.Vec3(2 * radius, length, 2 * radius));
            if (k > 0) {
                decorate(entity, entity.name + '-ball', 'sphere', materials.knuckle, new pc.Vec3(0, -length / 2, 0), new pc.Vec3(2 * radius, 2 * radius, 2 * radius));
            }
            if (k === 2) {
                decorate(entity, entity.name + '-pad', capsuleMesh(radius, 2 * (PAD + radius)), materials.pad, new pc.Vec3(0, length / 2, 0), null,
                    new pc.Quat().setFromEulerAngles(0, 0, 90));
            }
            return keep(entity, entity.name, qLinkK);
        });
        const joints = [
            hinge(finger.name + '-joint-0', palm, knuckle, sceneAt(rPalm, finger.base), toVector(f.turn), toVector(finger.Y), Y, finger.limits[0], q[0]),
            hinge(finger.name + '-joint-1', knuckle, links[0], sceneAt(rPalm, finger.base), X, Y, Y, finger.limits[1], q[1]),
            hinge(finger.name + '-joint-2', links[0], links[1], sceneAt(rPalm, f.joints[1]), X, Y, Y, finger.limits[2], q[2]),
            hinge(finger.name + '-joint-3', links[1], links[2], sceneAt(rPalm, f.joints[2]), X, Y, Y, finger.limits[3], q[3])
        ];
        joints.forEach(function (joint) {
            // A motor on every joint, which is off unless the finger wraps.
            constraints.push(joint);
        });
        // The knuckle is the cross of a joint with two axes, and it is very
        // light. The motors of both axes sit in the palm and turn the first
        // link: the torque of joint 0 and of joint 1 is put on that link and
        // taken from the palm, and the knuckle only guides.
        joints[0].driven = links[0].view;
        joints[0].carrier = palm.view;
        joints[1].driven = links[0].view;
        joints[1].carrier = palm.view;
        return {
            model: finger, knuckle: knuckle.view, links: links.map(function (entry) { return entry.view; }), joints: joints,
            command: { mode: 'joints', angles: q.slice() }, motion: null, q: q.slice(), rates: [0, 0, 0, 0], result: null
        };
    });
    return {
        bodies: bodies, constraints: constraints, forearm: forearm.view, wristLink: wristLink.view, palm: palm.view, wrist: wrist, fingers: fingers,
        wristTarget: wristAngles.slice(), wristMotion: null, wristAngles: wristAngles.slice()
    };
}

// What the hand holds, on its stand.
function createThing() {
    const object = P.objects[scenarioSettings().object];
    const mass = manual.mass || object.mass;
    const friction = fingerFriction();
    const center = sceneAt(HandModel.mount, object.at);
    const surface = { group: GROUP.thing, mask: GROUP.world | GROUP.palm | GROUP.thing | ALL_FINGERS, friction: friction };
    let entity;
    if (object.shape === 'prism') {
        const across = [2 * object.radius * Math.cos(Math.PI / PRISM_SIDES), object.length, 2 * object.radius * Math.sin(Math.PI / PRISM_SIDES)];
        const shapes = [];
        for (let k = 0; k < PRISM_SIDES / 2; k++) {
            shapes.push({ type: 'box', size: across, turn: Q.RotationAxis(new V3(0, 1, 0), -(k + 0.5) * 2 * Math.PI / PRISM_SIDES) });
        }
        const d = 4 * object.radius * object.radius;
        const h = object.length * object.length;
        entity = createBody(Object.assign({
            name: 'thing', center: center, rotation: Q.Identity(), mass: mass, shapes: shapes,
            inertia: [mass * (3 * d / 4 + h) / 12, mass * d / 8, mass * (3 * d / 4 + h) / 12]
        }, surface));
        decorate(entity, 'thing-mesh', prismMesh(object.radius, object.length), object.radius > 0.02 ? materials.can : materials.roller);
        // A line along it shows how it has turned. It is drawn only.
        decorate(entity, 'thing-stripe', 'box', materials.marker, toPc(new V3(0, 0, -object.radius * 0.97)),
            new pc.Vec3(object.radius * 0.3, object.length * 1.004, object.radius * 0.1));
    } else if (object.shape === 'box') {
        const size = [object.size, object.size, object.size];
        entity = createBody(Object.assign({
            name: 'thing', center: center, rotation: Q.Identity(), mass: mass, shapes: [{ type: 'box', size: size }],
            inertia: boxInertia(mass, size)
        }, surface));
        decorate(entity, 'thing-mesh', 'box', materials.cube, null, new pc.Vec3(...size));
    } else {
        const moment = 0.4 * mass * object.radius * object.radius;
        entity = createBody(Object.assign({
            name: 'thing', center: center, rotation: Q.Identity(), mass: mass, shapes: [{ type: 'sphere', radius: object.radius }],
            inertia: [moment, moment, moment]
        }, surface));
        decorate(entity, 'thing-mesh', 'sphere', materials.ball, null, new pc.Vec3(2 * object.radius, 2 * object.radius, 2 * object.radius));
        decorate(entity, 'thing-band', torusMesh(object.radius, object.radius * 0.04), materials.marker);
    }
    entity.children.forEach(function (child) {
        if (child.render) {
            child.render.castShadows = true;
        }
    });

    // The stand: a pillar that goes down into the floor. It is a kinematic
    // body of Bullet, put where it has to be before every step.
    const top = center.y - P.halfHeight(object);
    const height = 0.5;
    const pillar = createBody({
        name: 'stand', center: new V3(center.x, top - height / 2, center.z), rotation: Q.Identity(), type: 'kinematic',
        shapes: [{ type: 'box', size: [object.stand, height, object.stand] }],
        friction: frictionFor(STAND_FRICTION), group: GROUP.world, mask: GROUP.palm | GROUP.thing | ALL_FINGERS
    });
    decorate(pillar, 'stand-mesh', 'box', materials.stand, null, new pc.Vec3(object.stand, height, object.stand));
    stand = { entity: pillar, view: pillar.view, x: center.x, z: center.z, top: top, height: height, down: 0, motion: null };
    return { object: object, entity: entity, view: entity.view, mass: mass, friction: friction, start: center.clone() };
}

function freshStats() {
    return {
        marks: {}, reference: null, slip: 0, slipForce: null, lostForce: null, fastest: 0,
        spin: 0, lastSpin: null, expected: 0, lastSay: null, centred: 0
    };
}

// The settings of the Bullet solver, for every new world: its iterations,
// and friction along both directions of a contact (see ammo-common.js). With
// the friction along one direction only, that of the slip, what two fingers
// held crept down.
function configureSolver() {
    app.systems.rigidbody.dynamicsWorld.getSolverInfo().set_m_numIterations(SOLVER.iterations);
    useTwoFrictionDirections(app);
    exactCapsules(app.systems.rigidbody.physicsWorld);
}

// A capsule of Bullet is a segment with a core sphere around it, and a
// margin around the core. In this build of Ammo.js a capsule gets a margin
// of 0.04 m whatever its radius, and the radius of its core is the radius
// less the margin: for a finger of 8 mm that core has a radius of -32 mm,
// and the contacts that Bullet found from it were wrong by up to 12 mm (the
// can sank 11.7 mm into the thumb of the open hand, which in fact stays
// 0.4 mm away from it). setMargin() of a capsule keeps the outside of the
// core plus its margin, so it changes the radius: the capsule is made with
// a radius and a half-height shifted by the change, and gets a margin as
// large as its radius. Its core is then the segment, exactly, as that of a
// sphere is its centre.
function exactCapsules(world) {
    if (world.exactCapsules) {
        return;
    }
    const make = world.createShape.bind(world);
    world.exactCapsules = true;
    world.createShape = function (desc) {
        if (desc.type !== 'capsule') {
            return make(desc);
        }
        const radius = desc.radius;
        const half = Math.max(desc.height / 2 - radius, 0);
        const Shape = desc.axis === 0 ? Ammo.btCapsuleShapeX : desc.axis === 2 ? Ammo.btCapsuleShapeZ : Ammo.btCapsuleShape;
        const plain = new Shape(radius, 2 * half);
        const shift = plain.getMargin() - radius;
        Ammo.destroy(plain);
        const shape = new Shape(radius - shift, 2 * (half - shift));
        shape.setMargin(radius);
        if (Math.abs(shape.getRadius() - radius) > 1e-6 || Math.abs(shape.getHalfHeight() - half) > 1e-6) {
            throw new Error('A capsule of Bullet did not get its size: ' + shape.getRadius() + ' / ' + shape.getHalfHeight());
        }
        shape._shapeType = 'capsule';
        return shape;
    };
}

// A world of Bullet of its own for every scene of the sample. Bullet keeps
// the order in which it found the pairs of bodies that are close, and with it
// the order of its contact rows, from one set of bodies to the next: a run
// after a new scene would depend on what had happened before it.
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
    configureSolver();
    // PlayCanvas learns the length of a step from a step, and the motors
    // that are made before the first one need it for their largest impulse.
    system.step(0);
}

function createWorld() {
    renewPhysics();
    worldRoot = new pc.Entity('dexterous-hand-world');
    app.root.addChild(worldRoot);
    const floor = createBody({
        name: 'floor', center: new V3(0, -50 * U, 0), rotation: Q.Identity(), mass: 0,
        shapes: [{ type: 'box', size: [4000 * U, 100 * U, 4000 * U] }],
        friction: frictionFor(0.8), group: GROUP.world, mask: GROUP.palm | GROUP.thing | ALL_FINGERS
    });
    // Only the floor takes shadows: a body that took them was shaded by itself.
    decorate(floor, 'floor-mesh', 'box', materials.floor, null, new pc.Vec3(4000 * U, 100 * U, 4000 * U)).render.receiveShadows = true;
    ground = { entity: floor, view: floor.view, overlays: floor.overlays };
    const lines = [];
    for (let i = -10; i <= 10; i++) {
        lines.push(i * 100 * U, 2 * U, -1000 * U, i * 100 * U, 2 * U, 1000 * U);
        lines.push(-1000 * U, 2 * U, i * 100 * U, 1000 * U, 2 * U, i * 100 * U);
    }
    const gridMesh = new pc.Mesh(device);
    gridMesh.setPositions(lines);
    gridMesh.update(pc.PRIMITIVE_LINES);
    const grid = new pc.Entity('grid-100mm');
    grid.addComponent('render', { meshInstances: [new pc.MeshInstance(gridMesh, materials.grid)], castShadows: false, receiveShadows: false });
    worldRoot.addChild(grid);

    skill = null;
    stats = freshStats();
    hand = createHand([0, 0], HandModel.fingers.map(function (finger) { return finger.open; }));
    hand.bodies.forEach(function (entry) {
        entry.entity.children.forEach(function (child) {
            if (child.render) {
                child.render.castShadows = true;
            }
        });
    });
    thing = createThing();
    display = createDisplay();
    task = new GraspTask({ begin: beginStep, guard: guardStep, late: lateStep, finish: finishStep, trouble: stepTrouble,
        mark: markStep, ended: programEnded }, ['wrap', 'press']);
}

// The angle of a joint (rad), as an encoder gives it.
function jointAngle(joint) {
    const parent = joint.parent.rotationQuaternion;
    const a = rotate(joint.perpParent, parent);
    const b = rotate(joint.perpChild, joint.child.rotationQuaternion);
    const axis = rotate(joint.axis, parent);
    return Math.atan2(V3.Dot(a.cross(b), axis), V3.Dot(a, b));
}

// What the controller reads of the hand: the angles of its joints, and how
// fast they change, as the mean over the last RATE.steps steps, as in the
// Babylon.js sample.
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
// body before it the other way, as an angular impulse of torque * step on
// each. Bullet changes the speed of a body by such an impulse at once.
function applyTorque(joint, torque, dt) {
    const impulse = rotate(joint.axis, joint.parent.rotationQuaternion).scale(torque * dt);
    torqueVector.setValue(-impulse.x, -impulse.y, impulse.z);
    (joint.driven || joint.child).entity.rigidbody.body.applyTorqueImpulse(torqueVector);
    torqueVector.setValue(impulse.x, impulse.y, -impulse.z);
    (joint.carrier || joint.parent).entity.rigidbody.body.applyTorqueImpulse(torqueVector);
    joint.torque = torque;
}

function smootherstep(value) {
    const x = clamp(value, 0, 1);
    return x * x * x * (x * (6 * x - 15) + 10);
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

// Where the thing is in the hand, as Bullet has it: its centre in the frame
// of the palm, and its rotation there.
function thingInHand() {
    const inverse = hand.palm.rotationQuaternion.conjugate();
    return {
        position: rotate(thing.view.position.subtract(hand.palm.position), inverse),
        rotation: inverse.multiply(thing.view.rotationQuaternion)
    };
}

// How far the thing has moved in the hand since the reference (m), and how
// far it has turned there (deg).
function movedInHand() {
    if (!stats.reference) {
        return { distance: 0, turned: 0, drop: 0 };
    }
    const now = thingInHand();
    const turn = stats.reference.rotation.conjugate().multiply(now.rotation);
    return {
        distance: V3.Distance(now.position, stats.reference.position),
        // Down, while the wrist is at zero.
        drop: stats.reference.position.x - now.position.x,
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
        position: thingInHand().position.asArray(),
        height: thing.view.position.y,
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
        const names = Object.keys(step.fingers);
        const moving = !skill.from || names.some(function (name) {
            return fingerByName(name).q.some(function (angle, k) { return Math.abs(angle - skill.from[name][k]) > STALL.rate * STALL.seconds; });
        });
        if (moving) {
            skill.from = {};
            names.forEach(function (name) { skill.from[name] = fingerByName(name).q.slice(); });
        }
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

// One step of the controller, before each step of Bullet.
function control(dt) {
    readJoints(dt);
    if (!Number.isFinite(hand.wristAngles[0] + hand.fingers[0].q[0])) {
        reportError(new Error('Non-finite physics state. Reload the page to restart.'));
        return;
    }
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
            applyTorque(joint, finger.result.torques[k], dt);
            // A finger that wraps is closed by the motors of its joints: each
            // goes toward its angle at the speed of the step, with no more
            // than its torque of the step.
            if (motor) {
                driveHinge(joint, clamp(WRIST_GAIN * (finger.command.angles[k] - finger.q[k]), -finger.command.speed, finger.command.speed),
                    finger.command.limit[k]);
            } else if (joint.motorForce !== 0) {
                driveHinge(joint, 0, 0);
            }
        });
        const press = finger.command.press;
        if (press) {
            press.held = finger.result.pressing ? press.held + dt : 0;
        }
        stats.fastest = Math.max(stats.fastest, Math.max.apply(null, finger.rates.map(Math.abs)));
    });
    hand.wrist.forEach(function (joint, k) {
        driveHinge(joint, clamp(WRIST_GAIN * (hand.wristTarget[k] - hand.wristAngles[k]), -WRIST_MAX_SPEED, WRIST_MAX_SPEED), HandModel.wrist.torque);
    });
    // The stand is where it has to be at the end of the step: Bullet takes
    // its speed from where it was before.
    stand.entity.setPosition(stand.x, stand.top - stand.down - stand.height / 2, -stand.z);
    // What the thing does in the hand, as Bullet has it.
    const moved = movedInHand();
    stats.slip = Math.max(stats.slip, moved.distance);
    // How far the thing has turned about its own axis since the program
    // began (rad), step by step, so that it counts whole turns.
    const rotation = thing.view.rotationQuaternion;
    if (stats.lastSpin) {
        const step = stats.lastSpin.conjugate().multiply(rotation);
        let angle = 2 * Math.atan2(step.y, step.w);
        if (angle > Math.PI) {
            angle -= 2 * Math.PI;
        } else if (angle < -Math.PI) {
            angle += 2 * Math.PI;
        }
        stats.spin += angle;
    }
    stats.lastSpin = rotation;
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

// One step of 1/960 s: the controller, then the step of Bullet.
function stepPhysics(dt) {
    if (paused) {
        return;
    }
    control(dt);
    app.systems.rigidbody.step(dt);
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

// What is drawn to show the task. None of it is a body of Bullet.
function createDisplay() {
    const targets = hand.fingers.map(function (finger) {
        const entity = decorate(worldRoot, finger.model.name + '-target', 'sphere', materials.target, null, new pc.Vec3(5 * U, 5 * U, 5 * U));
        entity.render.castShadows = false;
        entity.enabled = false;
        return entity;
    });
    return { targets: targets };
}

function updateDisplay() {
    const palm = hand.palm.rotationQuaternion;
    const origin = hand.palm.position;
    hand.fingers.forEach(function (finger, i) {
        const entity = display.targets[i];
        const shown = finger.command.mode === 'tip' && !(finger.command.press && finger.command.press.left === 0);
        entity.enabled = shown;
        if (shown) {
            entity.setPosition(toPc(origin.add(rotate(toVector(finger.command.target), palm))));
        }
    });
}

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
    if (!hand || !task) {
        return;
    }
    updateDisplay();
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
    app.systems.rigidbody.step(TIME_STEP);
    updateReadouts();
}

// The bodies whose collision shapes are drawn: those of the hand, the floor,
// the stand and the thing.
function shapeBodies() {
    return hand.bodies.concat([ground, stand.entity, thing.entity]);
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const body of shapeBodies()) {
        for (const wire of body.overlays) {
            wire.enabled = visible;
        }
    }
}

// How many bodies have their collision shapes drawn.
function drawnBodies() {
    return shapeBodies().filter(function (body) {
        return body.overlays.length > 0 && body.overlays.every(function (wire) { return wire.enabled; });
    }).length;
}

// A new scene. The Auto Demo keeps its count of programs from stage to stage,
// and whether the collision shapes are drawn.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
        shapesVisible = false;
    }
    destroyEntity(worldRoot);
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
    loop.reset();
    // The Babylon.js sample makes a new camera with every scene.
    orbit.reset();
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
        const option = document.createElement('option');
        option.value = entry.key;
        option.textContent = entry.name;
        select.appendChild(option);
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

// --- The stage

function createMaterials() {
    Object.assign(materials, {
        floor: material(device, '#8c96a3'),
        grid: material(device, '#a3b1c2', { wireframe: true }),
        forearm: material(device, '#5f6b7a'),
        wrist: material(device, '#3d4a5c'),
        palm: material(device, '#dfe5ec'),
        pad: material(device, '#2f3b4c'),
        link: material(device, '#c3ccd8'),
        knuckle: material(device, '#3d4a5c'),
        can: material(device, '#d97706'),
        roller: material(device, '#0f766e'),
        cube: material(device, '#2563eb'),
        ball: material(device, '#dc2626'),
        marker: material(device, '#1f2937'),
        stand: material(device, '#7b8798'),
        // The targets of the fingertips: red, without light, over everything.
        target: material(device, '#e11d48', { wireframe: true }),
        shape: material(device, '#ffffff', { wireframe: true, opacity: SHAPE_ALPHA })
    });
    materials.target.depthTest = false;
    materials.target.blendType = pc.BLEND_NORMAL;
    materials.target.update();
}

function setupStage() {
    // The hemispheric light of the Babylon.js sample as an ambient light, and
    // its sun.
    app.scene.ambientLight = new pc.Color(0.5, 0.5, 0.5);
    const light = new pc.Entity('sun');
    light.addComponent('light', {
        type: 'directional', color: pc.Color.WHITE, intensity: 0.8,
        castShadows: true, shadowBias: 0.2, shadowDistance: 1.2,
        normalOffsetBias: 0.02, shadowResolution: 2048
    });
    // The light shines along (-0.3, -1, 0.5) of the Babylon.js sample.
    light.setRotation(alignFromY(toPc(new V3(0.3, 1, -0.5))));
    app.root.addChild(light);
    camera = new pc.Entity('camera');
    camera.addComponent('camera', {
        clearColor: new pc.Color(0.97, 0.98, 0.99), fov: CAMERA.fov / DEG, nearClip: CAMERA.nearClip, farClip: 100
    });
    app.root.addChild(camera);
    orbit = setupOrbitCamera();
}

function setupOrbitCamera() {
    const target = toPc(toVector(CAMERA.target));
    let yaw = VIEW.yaw;
    let elevation = VIEW.elevation;
    let distance = CAMERA.radius;
    let dragging = false;
    let lastX = 0;
    let lastY = 0;
    function update() {
        const azimuth = yaw * DEG;
        const pitch = elevation * DEG;
        camera.setPosition(
            target.x + distance * Math.sin(azimuth) * Math.cos(pitch),
            target.y + distance * Math.sin(pitch),
            target.z + distance * Math.cos(azimuth) * Math.cos(pitch));
        camera.lookAt(target);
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
        yaw -= (event.clientX - lastX) * 0.35;
        elevation = clamp(elevation + (event.clientY - lastY) * 0.2, VIEW.lowest, VIEW.highest);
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
        distance = clamp(distance * Math.exp(event.deltaY * 0.001), CAMERA.minRadius, CAMERA.maxRadius);
        update();
    }, { passive: false });
    update();
    return {
        reset: function () {
            yaw = VIEW.yaw;
            elevation = VIEW.elevation;
            distance = CAMERA.radius;
            update();
        }
    };
}

function resizeCanvas() {
    const bounds = canvas.parentElement.getBoundingClientRect();
    app.resizeCanvas(Math.round(bounds.width), Math.round(bounds.height));
}

// What PlayCanvas holds: a new scene must bring these numbers back.
function counts() {
    return [
        Object.keys(app.systems.rigidbody.store).length,
        Object.keys(app.systems.collision.store).length,
        Object.keys(app.systems.joint.store).length,
        app.root.findComponents('render').length,
        app.root.find(function () { return true; }).length
    ];
}

// The tests of this stack use the page through this object.
window.sample = {
    TIME_STEP, DEG, G, U, K, P, PAD, GROUP, SOLVER, SCENARIOS, PRISM_SIDES, CAMERA, VIEW, PLAYCANVAS_VERSION, AMMO_URLS,
    get app() { return app; },
    get device() { return device; },
    get camera() { return camera; },
    get hand() { return hand; },
    get thing() { return thing; },
    get stand() { return stand; },
    get ground() { return ground; },
    get task() { return task; },
    get stats() { return stats; },
    get runs() { return runs; },
    get autoDemo() { return autoDemo; },
    get paused() { return paused; },
    get shapesVisible() { return shapesVisible; },
    get physicsTicks() { return physicsTicks; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get manual() { return manual; },
    set manual(value) { manual = value; },
    rotate, toPc, toPcAxis, toPcQuat, jointAngle, thingInHand, movedInHand, tipForces, pressForce, leastForce, gripForce,
    fingerFriction, frictionFor, runProgram, setDemo, setPaused, stepOnce, setPhysicsShapes, shapeBodies, drawnBodies,
    resetSimulation, updateReadouts, counts,
    hasTwoFrictionDirections: function () { return hasTwoFrictionDirections(app); },
    advanceFixed(seconds, inspect) {
        const steps = Math.round(seconds / TIME_STEP);
        for (let index = 0; index < steps; index++) {
            stepPhysics(TIME_STEP);
            if (inspect && inspect(index) === true) {
                return (index + 1) * TIME_STEP;
            }
        }
        return seconds;
    },
    advanceFrame(milliseconds) {
        loop.advance(milliseconds / 1000);
    },
    stopLoop() { manualMode = true; loop.stop(); },
    startLoop() { manualMode = false; loop.start(); }
};

async function init() {
    await loadAmmo();
    const graphics = await createApp(
        canvas, new URLSearchParams(location.search).get('renderer') || 'auto');
    app = graphics.app;
    device = graphics.device;
    app.start();
    configurePhysics(app, TIME_STEP);
    torqueVector = new Ammo.btVector3(0, 0, 0);
    createMaterials();
    setupStage();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    createWorld();
    app.on('update', function (dt) {
        if (!manualMode) {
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
        (device.isWebGPU ? 'WebGPU' : 'WebGL 2') + ' | PlayCanvas ' +
        PLAYCANVAS_VERSION + ' | Ammo.js | Physics: 960 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
