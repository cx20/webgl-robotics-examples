import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    DEG, FixedStepLoop, RAPIER_VERSION, RHODONITE_VERSION, createApp, createFixed, createHinge,
    createMaterial, createMesh, createStage, disposeEntities, loadRapier, localPoint, mirrorPoint,
    mirrorRotation, quaternionInverse, quaternionMultiply, refreshEntities, render, rotateVector, setEntityPose
} from '../rhodonite-rapier-common.js?v=20261211a';

// The controller and Rapier step 960 times a second, as in the Impedance
// Control sample: a torque controller has to be faster than the spring that
// it makes.
const TIME_STEP = 1 / 960;
const JOINT_SPECS = ArmModel.joints;
const TORQUE_LIMITS = JOINT_SPECS.map(function (spec) { return spec.torque; });
const P = InsertionPrograms;
// Position control, as in the other samples: velocity command = command
// rate + gain * angle error, executed by the velocity motor of the joint.
const JOINT_GAIN = 6;
const JOINT_MAX_SPEED = 2.5;
// The damping of the velocity motor of Rapier in position control (N m s/rad):
// a stiff motor that pushes with at most the torque limit of the joint.
const MOTOR_DAMPING = 1e5;
// The natural frequency of the contacts of Rapier (Hz). With the 30 Hz of
// Rapier a contact is a soft spring: the peg sinks 0.16 mm into the wall, a
// peg 10 mm off pushes its way over the edge of the chamfer, and a leaning peg
// jams only 91 mm deep, with 13 N. With 240 Hz, as in the Impedance Control
// sample, the peg now and then catches where the chamfer meets the wall and
// stays there: 1 of 20 tries with errors by chance at 160 Hz and at 240 Hz.
// With 120 Hz every stage does what it should and all 20 tries go in.
const CONTACT_FREQUENCY = 120;
// The iterations of the solver of Rapier, as in the Impedance Control sample:
// with the 4 of Rapier the motors of a chain of joints give way under load.
const SOLVER = { iterations: 4, pgs: 16 };
// How far apart two shapes may be for Rapier to give them contacts (m): the
// 0.02 m of Rapier. With 0.5 mm, as much as the peg has of room, a step in the
// hole takes 0.4 ms instead of 0.9 ms, but the peg slides down the chamfer in
// jerks: it took 27 N to bring it in from 6 mm off instead of 12 N, and a peg
// 8 mm off did not go in. 2 mm was not as bad, and still worse than 0.02 m.
const PREDICTION = 0.02;
// The arm shakes when the tip is faster than this (m/s), when a joint turns
// faster than this (rad/s), or when the torques of a program have been at
// their limits for longer than this (s).
const SHAKING = { tool: 3, joint: 20, saturated: 0.2 };
// The reading of the block is smoothed with this time constant (s).
const SCALE_FILTER = 0.05;
// The joint rates are smoothed with this time constant (s).
const RATE_FILTER = 0.004;
const OBSTACLE_GROUP = 64;
// The lines of the collision shapes are drawn at this share of their colour.
const SHAPE_ALPHA = 0.3;
// The bar beside the block that shows what the block weighs: it is `scale` m
// high for every newton. Above `high` newtons it is red.
const GAUGE = { x: -1.54, z: -0.10, width: 0.07, scale: 0.0025, least: 0.004, high: 100 };
// A sign is 0.26 m wide in the scene, as the signs of the Babylon.js sample.
const SIGN = { width: 0.26, pixels: 256 };
// An insert has reached its depth when the tip is within this of it (m), the
// target goes this far past it, and the spring has to push harder than the
// most of a step for this long before the arm gives up (s).
const INSERT = { reached: 0.0005, lead: 0.004, patience: 0.2, stuck: 1.5 };
// Where the camera starts: close to the peg and the hole.
const VIEW = { alpha: -1.7, beta: 1.25, radius: 1.2, target: [-1.2, 0.62, 0] };
// The block is drawn with this share of its ring, so that the hole is seen
// from the side. The lathe leaves out the last quarter of a turn, which is
// turned to where the camera starts, as nearly as the corners of the hole
// allow: the lathe starts at one of them.
const CUT = { arc: 0.75, turn: (Math.round((1.75 * Math.PI - VIEW.alpha) * P.hole.wedges / (2 * Math.PI) - 0.5) + 0.5) * 2 * Math.PI / P.hole.wedges };
const DEMO_START_SECONDS = 0.5;
const DEMO_PAUSE_SECONDS = 2.5;
const DEFAULTS = { stiffness: P.stiffness, ratio: 1, wrist: 'stiff' };
// The errors of the stages: how far the arm is off the hole (m), and how far
// the peg leans (deg).
const OFF = [0.006, 0];
const FAR = [0.016, 0.012];
const LEAN = 2;
const TRIES = { seed: 1, count: 3 };
const SCENARIOS = [
    { key: 'straight', name: 'Straight in', program: P.straight,
        say: 'The peg is right over the hole and goes straight in.',
        label: 'Stage 1: straight in. The peg has 0.5 mm of room on every side. The arm is right over the hole, and the peg goes 100 mm in without touching.' },
    { key: 'off', name: '6 mm off', program: function () { return P.off(OFF); },
        say: 'The arm is 6 mm off. Its virtual spring gives way, and the chamfer leads the peg in.',
        label: 'Stage 2: 6 mm off. The arm aims 6 mm beside the hole. The tip meets the chamfer, the virtual spring of 1000 N/m gives way sideways, and the peg goes in.' },
    { key: 'position', name: 'Position control', program: function () { return P.position(OFF); },
        say: 'The same 6 mm with the joints driven in position: the arm does not give way, and forces the peg in.',
        label: 'Stage 3: position control. The same 6 mm with the joints driven in position. The arm does not give way: it forces the peg in, with about 200 N on the chamfer instead of 13 N.' },
    { key: 'search', name: 'Search', program: function () { return P.search(FAR); },
        say: 'The arm is 20 mm off, too far for the chamfer. It feels for the block, goes around on a spiral and finds the hole.',
        label: 'Stage 4: search. The arm is 20 mm off. It comes down until the spring pushes with 10 N, goes around on a spiral, and lets the tip go sideways when it drops.' },
    { key: 'leaning', name: 'Leaning peg', program: function () { return P.leaning(LEAN); },
        say: 'The peg leans by 2 degrees. A stiff wrist jams it, a soft wrist lets the hole straighten it.',
        label: 'Stage 5: leaning peg. The peg leans by 2 degrees. With a stiff wrist it jams halfway down. With a soft wrist the hole straightens it, and it goes in.' },
    { key: 'tries', name: 'Three tries', program: function () { return P.tries(TRIES.seed, TRIES.count); },
        say: 'Three tries with errors by chance: up to 6 mm off, leaning by up to 1 degree.',
        label: 'Stage 6: three tries. The arm is off by up to 6 mm and the peg leans by up to 1 degree, by chance. A soft wrist and a virtual spring take the peg in.' }
];

const canvas = document.getElementById('c');
const signs = { depth: document.getElementById('depth-sign'), block: document.getElementById('block-sign') };
// Entities that stay from world to world: the floor, its shape and the grid.
const staticEntities = [];
let app;
let stage;
let materials;
let floorShape;
let loop;
// The render passes over the scene: the target of the tip and the axis of
// the hole are drawn over the block, and the tip over those.
let overlayPasses;
let world;
// Entities of the world, for each render pass.
let entities;
let shapes;
let arm;
let block;
let fixtures;
let task;
let scenario = 'straight';
let autoDemo = true;
let paused = false;
// The collision shapes are not drawn at first: the block alone has 33 of them.
let shapesVisible = false;
let physicsTicks = 0;
let demoWait = 0;
let resetPending = false;
// Programs of the Auto Demo that ended well and badly, since the last Reset.
let runs = { done: 0, failed: 0 };
let mode;
let gains;
let ratio;
let wrist;
let target;
let upright;
let lean;
let move;
let skill;
let sensed;
let manual = { offset: [0, 0], lean: 0 };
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
        block: createMaterial(engine, '#2f8f5b'),
        section: createMaterial(engine, '#a7dcc0'),
        rose: createMaterial(engine, '#e11d48', { lighting: false }),
        blue: createMaterial(engine, '#1d4ed8', { lighting: false }),
        tipMarker: createMaterial(engine, '#111827', { lighting: false }),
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

// Triangles with flat normals, seen from both sides, as one entity. `points`
// are the corners in Rapier and Rhodonite, three for each triangle.
function trianglesEntity(points, material) {
    const positions = [];
    const normals = [];
    for (let i = 0; i < points.length; i += 3) {
        const a = points[i];
        const b = points[i + 1];
        const c = points[i + 2];
        const u = [b.x - a.x, b.y - a.y, b.z - a.z];
        const v = [c.x - a.x, c.y - a.y, c.z - a.z];
        const n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        const length = Math.hypot(n[0], n[1], n[2]);
        if (length < 1e-12) {
            continue;
        }
        for (const side of [1, -1]) {
            const corners = side > 0 ? [a, b, c] : [a, c, b];
            for (const corner of corners) {
                positions.push(corner.x, corner.y, corner.z);
                normals.push(side * n[0] / length, side * n[1] / length, side * n[2] / length);
            }
        }
    }
    const primitive = Rn.Primitive.createPrimitive(app.engine, {
        attributes: [new Float32Array(positions), new Float32Array(normals)],
        attributeSemantics: [Rn.VertexAttribute.Position.XYZ, Rn.VertexAttribute.Normal.XYZ],
        primitiveMode: Rn.PrimitiveMode.Triangles,
        material: material
    });
    const entity = Rn.MeshHelper.createShape(app.engine, primitive);
    entity.positions = positions;
    return entity;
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
// arm model, revolute impulse joints between the links and fixed joints from
// the wrist to the peg. In impedance control the motors of the joints are
// switched off (setMode), and the joints pass on the torques of the
// controller.
function createArm(angles) {
    const boxes = ArmModel.boxes(angles);
    const frames = ArmModel.forward(angles).frames;
    const bodies = ArmModel.bodies.map(function (body, index) {
        // The peg has the friction of the hole.
        const record = createBody({
            name: body.name, size: body.size, round: body.round, mass: body.mass,
            friction: body.name === 'peg' ? P.hole.friction : 0.5,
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
    lock('tool-flange', 'chuck');
    lock('chuck', 'peg');
    const peg = byName('peg');
    peg.collider = peg.body.collider(0);
    peg.collisionShape = peg.collider.shape;
    return { bodies: bodies, joints: joints, fixed: fixed, peg: peg };
}

// The profile of the ring of the block, [radius, height] below its top, and
// of its floor.
function ringProfile() {
    const H = P.hole;
    return [[H.apothem, -H.depth], [H.apothem, -H.chamfer], [H.apothem + H.chamfer, 0], [H.outer, 0], [H.outer, -H.depth]];
}

function floorProfile() {
    const H = P.hole;
    return [[0, -H.depth], [H.outer, -H.depth], [H.outer, -H.depth - H.floor], [0, -H.depth - H.floor]];
}

// A point of the block as it is drawn, [radius, height] at an angle about the
// axis of the hole, in the frame of the arm model, with the cut turned as in
// the Babylon.js sample, and then in Rapier and Rhodonite.
function drawnPoint(point, angle) {
    const outward = 1 / Math.cos(Math.PI / P.hole.wedges);
    const turned = angle - CUT.turn;
    return toEngine([point[0] * outward * Math.cos(turned), point[1], point[0] * outward * Math.sin(turned)]);
}

// The triangles of the block as it is drawn: a profile turned about the axis
// of the hole through the share CUT.arc of a turn, with flat faces.
function latheTriangles(profile) {
    const steps = Math.round(P.hole.wedges * CUT.arc);
    const shape = profile.concat([profile[0]]);
    const points = [];
    for (let i = 0; i < steps; i++) {
        const a = i * 2 * Math.PI * CUT.arc / steps;
        const b = (i + 1) * 2 * Math.PI * CUT.arc / steps;
        for (let p = 0; p < shape.length - 1; p++) {
            const corners = [drawnPoint(shape[p], a), drawnPoint(shape[p + 1], a), drawnPoint(shape[p + 1], b), drawnPoint(shape[p], b)];
            points.push(corners[0], corners[1], corners[2], corners[0], corners[2], corners[3]);
        }
    }
    return points;
}

// The two faces where the block is cut open: its section from the axis of
// the hole outward, at both ends of the lathe.
function sectionTriangles() {
    const H = P.hole;
    const height = H.depth + H.floor;
    const section = [[0, -H.depth], [H.outer, -H.depth], [H.outer, -height], [0, -height],
        [H.apothem, -H.depth], [H.apothem, -H.chamfer], [H.apothem + H.chamfer, 0], [H.outer, 0], [H.outer, -H.depth]];
    const triangles = [0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7, 4, 7, 8];
    const points = [];
    for (const angle of [0, 2 * Math.PI * CUT.arc]) {
        for (const index of triangles) {
            points.push(drawnPoint(section[index], angle));
        }
    }
    return points;
}

// The convex hulls of the block, as in the Babylon.js sample: a wedge of the
// ring for each side of the hole, and the floor under them. Points in the
// frame of the body, in Rapier: [x, y, z, x, y, z, ...], and the lines of
// their wireframes.
function blockHulls() {
    const H = P.hole;
    const height = H.depth + H.floor;
    const half = Math.PI / H.wedges;
    const profile = ringProfile();
    const turn = function (x, y, z, angle) {
        const c = Math.cos(angle);
        const s = Math.sin(angle);
        return toEngine([x * c - z * s, y, x * s + z * c]);
    };
    const hulls = [];
    const under = [];
    const underLines = [];
    for (let k = 0; k < H.wedges; k++) {
        const corners = [];
        for (const point of profile) {
            for (const side of [-1, 1]) {
                corners.push(turn(point[0], point[1], side * point[0] * Math.tan(half), 2 * half * k));
            }
        }
        const lines = [];
        const line = function (a, b) { lines.push(a.x, a.y, a.z, b.x, b.y, b.z); };
        for (let p = 0; p < profile.length; p++) {
            const q = (p + 1) % profile.length;
            line(corners[2 * p], corners[2 * q]);
            line(corners[2 * p + 1], corners[2 * q + 1]);
            line(corners[2 * p], corners[2 * p + 1]);
        }
        hulls.push({ points: corners.flatMap(function (c) { return [c.x, c.y, c.z]; }), lines: lines });
        const top = turn(H.outer, -H.depth, H.outer * Math.tan(half), 2 * half * k);
        const bottom = turn(H.outer, -height, H.outer * Math.tan(half), 2 * half * k);
        const nextTop = turn(H.outer, -H.depth, H.outer * Math.tan(half), 2 * half * (k + 1));
        const nextBottom = turn(H.outer, -height, H.outer * Math.tan(half), 2 * half * (k + 1));
        under.push(top.x, top.y, top.z, bottom.x, bottom.y, bottom.z);
        underLines.push(top.x, top.y, top.z, bottom.x, bottom.y, bottom.z,
            top.x, top.y, top.z, nextTop.x, nextTop.y, nextTop.z,
            bottom.x, bottom.y, bottom.z, nextBottom.x, nextBottom.y, nextBottom.z);
    }
    hulls.push({ points: under, lines: underLines });
    return hulls;
}

// The block with the hole. It is a body that slides up and down on a
// prismatic joint, and it weighs what presses on it: a spring carries it, a
// force of stiffness * how far it is pressed down, plus its weight, less a
// damping, which control() puts on the body in every step. What presses on
// the block is the force of that spring.
//
// Its collision shape is a ring of wedges around the hole, each a convex
// hull, and a floor under them. The faces of the hole are P.hole.apothem from
// its axis. The block is drawn with a quarter of the ring cut away.
function createBlock() {
    const H = P.hole;
    const height = H.depth + H.floor;
    const top = [H.center[0], H.top, H.center[1]];
    const standHeight = H.top - height - P.scale.gap;
    const stand = createBody({
        name: 'block-stand', size: [0.36, standHeight, 0.36], mass: 0, friction: 0.5,
        position: [top[0], standHeight / 2, top[2]], material: materials.stand, group: OBSTACLE_GROUP, mask: 0x3f
    });
    const anchor = toEngine(top);
    const body = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(anchor.x, anchor.y, anchor.z)
        .setCanSleep(false)
        .setLinearDamping(0)
        .setAngularDamping(0));
    const colliders = [];
    const hullShapes = [];
    for (const hull of blockHulls()) {
        const description = RAPIER.ColliderDesc.convexHull(new Float32Array(hull.points));
        description.setFriction(H.friction).setRestitution(0).setDensity(0)
            .setCollisionGroups((OBSTACLE_GROUP << 16) | 0x3f);
        colliders.push(world.createCollider(description, body));
        const shape = linesEntity(hull.lines, materials.shape);
        setEntityPose(shape, body);
        entities[0].push(shape);
        shapes.push({ entity: shape, body: body });
        hullShapes.push(shape);
    }
    // The mass of the block is that of a cylinder as wide as the block.
    const square = H.outer * H.outer;
    const mass = P.scale.mass;
    body.setAdditionalMassProperties(mass, { x: 0, y: -height / 2, z: 0 },
        { x: mass * (3 * square + height * height) / 12, y: mass * square / 2, z: mass * (3 * square + height * height) / 12 },
        { x: 0, y: 0, z: 0, w: 1 }, true);
    const mesh = trianglesEntity(latheTriangles(ringProfile()).concat(latheTriangles(floorProfile())), materials.block);
    // Where the block is cut open it is drawn in a lighter colour.
    const section = trianglesEntity(sectionTriangles(), materials.section);
    setEntityPose(mesh, body);
    setEntityPose(section, body);
    entities[0].push(mesh, section);
    const data = RAPIER.JointData.prismatic(localPoint(stand.body, anchor), { x: 0, y: 0, z: 0 }, { x: 0, y: 1, z: 0 });
    data.limitsEnabled = true;
    data.limits = [-P.scale.travel, P.scale.travel];
    const slide = world.createImpulseJoint(data, stand.body, body, true);
    slide.setLimits(-P.scale.travel, P.scale.travel);
    slide.setContactsEnabled(false);
    return { body: body, mesh: mesh, section: section, colliders: colliders, shapes: hullShapes, stand: stand, slide: slide,
        force: 0, raw: 0 };
}

function freshStats() {
    return { marks: {}, peak: 0, most: 0, torqueShare: 0, saturated: 0, fastest: 0, fastestDown: 0, outcome: '', surface: null, found: null };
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
    world.integrationParameters.normalizedPredictionDistance = PREDICTION;
    entities = [[], [], []];
    shapes = [];
    hooks = [];
    const floorBody = world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(0, -0.05, 0));
    world.createCollider(RAPIER.ColliderDesc.cuboid(5, 0.05, 5).setFriction(0.8).setRestitution(0)
        .setCollisionGroups((OBSTACLE_GROUP << 16) | 0x3f), floorBody);
    shapes.push({ entity: floorShape, body: floorBody });

    const homeAngles = ArmModel.down(P.home[0], P.home[1], P.home[2]);
    mode = 'impedance';
    ratio = DEFAULTS.ratio;
    wrist = DEFAULTS.wrist;
    gains = { stiffness: DEFAULTS.stiffness, damping: dampingFor(DEFAULTS.stiffness, DEFAULTS.ratio), turn: P.turn[wrist] };
    upright = ArmModel.forward(homeAngles).rotation;
    target = { position: P.home.slice(), rotation: upright, velocity: [0, 0, 0] };
    lean = { now: 0, from: 0, to: 0, seconds: 0, elapsed: 0 };
    move = null;
    skill = null;
    sensed = { position: P.home.slice(), push: 0 };
    command = null;
    control1 = null;
    stats = freshStats();
    arm = createArm(homeAngles);
    block = createBlock();
    fixtures = [floorBody, block.stand.body, block.body];
    setMode('impedance');

    display = createDisplay();

    task = new InsertionTask({ begin: beginStep, guard: guardStep, late: lateStep, finish: finishStep, trouble: stepTrouble,
        mark: markStep, ended: programEnded }, ['touch', 'search', 'settle', 'insert']);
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
// a low-pass filter, as in the Impedance Control sample.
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

// The tip of the peg that Rapier has, in the frame of the arm model.
function physicalTip() {
    const body = arm.peg.body;
    const t = body.translation();
    const offset = rotateVector({ x: 0, y: P.peg.length / 2, z: 0 }, body.rotation());
    return fromEngine({ x: t.x + offset.x, y: t.y + offset.y, z: t.z + offset.z });
}

// The height of the top of the block that Rapier has.
function blockTop() {
    return block.body.translation().y;
}

// The peg in the hole, as Rapier has it: how deep its tip is below the top of
// the block (m), how far the tip is from the axis of the hole (m), and how
// far the peg leans from upright (deg).
function pegInHole() {
    const tip = physicalTip();
    const along = rotateVector({ x: 0, y: 1, z: 0 }, arm.peg.body.rotation());
    return {
        depth: blockTop() - tip[1],
        aside: Math.hypot(tip[0] - P.hole.center[0], tip[2] - P.hole.center[1]),
        lean: Math.acos(Math.min(1, Math.abs(along.y))) / DEG
    };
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

function setStiffness(stiffness, dampingRatio, wristKind) {
    ratio = dampingRatio === undefined ? ratio : dampingRatio;
    wrist = wristKind === undefined ? wrist : wristKind;
    gains.stiffness = stiffness;
    gains.damping = dampingFor(stiffness, ratio);
    gains.turn = P.turn[wrist];
}

// How far the tip is below the top of the block, as the arm has it from its
// joints and from the height of the block that it was told.
function believedDepth() {
    return P.hole.top - sensed.position[1];
}

// The task asks for a step to be started.
function beginStep(step) {
    if (step.op === 'gain') {
        setStiffness(step.stiffness, step.ratio, step.turn);
    } else if (step.op === 'mode') {
        setMode(step.mode);
    } else if (step.op === 'tilt') {
        lean = { now: lean.now, from: lean.now, to: step.degrees, seconds: step.seconds, elapsed: 0 };
    } else if (step.op === 'move') {
        const to = step.to === 'up' ? [target.position[0], P.hole.top + P.clear, target.position[2]]
            : step.to === 'tip' ? [target.position[0], sensed.position[1], target.position[2]] : step.to;
        move = { from: target.position.slice(), to: to.slice(), seconds: step.seconds, elapsed: 0 };
        if (step.tilt !== undefined) {
            lean = { now: lean.now, from: lean.now, to: step.tilt, seconds: step.seconds, elapsed: 0 };
        }
    } else if (step.op === 'touch') {
        skill = { op: 'touch', from: target.position[1] };
    } else if (step.op === 'search') {
        skill = { op: 'search', origin: [target.position[0], target.position[2]], length: 0, radius: 0 };
    } else if (step.op === 'settle') {
        skill = { op: 'settle' };
    } else if (step.op === 'insert') {
        skill = { op: 'insert', end: P.hole.top - step.depth - INSERT.lead, over: 0, arrived: 0 };
        stats.outcome = '';
    }
}

// A step that ends on a condition: null while it goes on, true when it has
// ended, or what has gone wrong.
function guardStep(step) {
    if (step.op === 'touch') {
        if (sensed.push >= step.force) {
            // The tip is on something: this is the height of the surface.
            stats.surface = sensed.position[1];
            return true;
        }
        return skill.from - target.position[1] >= step.limit ? 'The peg found no surface' : null;
    }
    if (step.op === 'search') {
        if (sensed.position[1] < stats.surface - step.drop) {
            return true;
        }
        return skill.radius > step.most ? 'The peg found no hole' : null;
    }
    if (step.op === 'settle') {
        if (sensed.position[1] < stats.surface - step.depth) {
            stats.found = [sensed.position[0], sensed.position[2]];
            return true;
        }
        return null;
    }
    if (step.op === 'insert') {
        if (believedDepth() >= step.depth - INSERT.reached) {
            stats.outcome = 'in';
            return true;
        }
        skill.over = step.most && sensed.push > step.most ? skill.over + TIME_STEP : 0;
        skill.arrived = target.position[1] <= skill.end + 1e-9 ? skill.arrived + TIME_STEP : 0;
        if (skill.over > INSERT.patience || skill.arrived > INSERT.stuck) {
            return jammed(step);
        }
    }
    return null;
}

// The peg does not go on. A step that expects this goes on to the next step;
// any other fails the program.
function jammed(step) {
    stats.outcome = 'jammed';
    return step.giveUp ? true : 'The peg does not go in';
}

function lateStep(step) {
    if (step.op === 'touch') {
        return 'The peg found no surface';
    }
    if (step.op === 'search') {
        return 'The peg found no hole';
    }
    if (step.op === 'settle') {
        return 'The peg did not drop into the hole';
    }
    return jammed(step);
}

function finishStep(step) {
    if (step.op === 'touch' || step.op === 'search' || step.op === 'settle' || step.op === 'insert') {
        skill = null;
    }
}

function stepTrouble() {
    return control1 && (control1.speed > SHAKING.tool || control1.rate > SHAKING.joint ||
        stats.saturated * TIME_STEP > SHAKING.saturated) ? 'The arm shakes' : '';
}

// What is measured at a mark of the program.
function markStep(step) {
    const peg = pegInHole();
    stats.marks[step.name] = {
        seconds: task.seconds,
        mode: mode,
        stiffness: gains.stiffness,
        target: target.position.slice(),
        tip: physicalTip(),
        // As Rapier has the peg, and as the arm has it from its joints.
        depth: peg.depth,
        aside: peg.aside,
        lean: peg.lean,
        believedDepth: believedDepth(),
        // The force of the virtual spring down the hole, what the block weighs
        // now, and the most that it weighed since the mark before.
        push: sensed.push,
        force: block.force,
        peak: stats.peak,
        sunk: P.hole.top - blockTop(),
        outcome: stats.outcome,
        surface: stats.surface,
        found: stats.found ? stats.found.slice() : null,
        speed: control1.speed,
        torques: arm.joints.map(function (joint) { return joint.torque; })
    };
    stats.peak = 0;
}

function programEnded(state) {
    move = null;
    skill = null;
    if (autoDemo) {
        runs[state === 'DONE' ? 'done' : 'failed']++;
    }
}

function runProgram(program) {
    stats = freshStats();
    task.run(program || scenarioSettings().program());
}

function smootherstep(value) {
    const x = clamp(value, 0, 1);
    return x * x * x * (x * (6 * x - 15) + 10);
}

// The spring of the block, and what the block weighs.
function updateScale(dt) {
    const pressed = P.hole.top - blockTop();
    // The speed of the block from where it was a step ago, as in the
    // Babylon.js sample.
    const speed = block.pressed === undefined ? 0 : -(pressed - block.pressed) / dt;
    block.pressed = pressed;
    block.body.addForce({ x: 0, y: P.scale.stiffness * pressed + P.scale.mass * ArmDynamics.G - P.scale.damping * speed, z: 0 }, true);
    block.raw = P.scale.stiffness * pressed;
    block.force += (block.raw - block.force) * Math.min(1, dt / SCALE_FILTER);
}

// Where the steps that feel their way put the target, in every tick.
function advanceSkill(step, state, dt) {
    if (skill.op === 'touch') {
        target.position[1] = Math.max(skill.from - step.limit, target.position[1] - step.speed * dt);
    } else if (skill.op === 'search') {
        skill.length += step.speed * dt;
        const point = P.spiral(skill.length, step.pitch);
        skill.radius = point[2];
        target.position[0] = skill.origin[0] + point[0];
        target.position[2] = skill.origin[1] + point[1];
    } else if (skill.op === 'settle') {
        // The tip is let go sideways: its target is where it is. Down it is
        // pressed with the force of the step.
        target.position[0] = state.position[0];
        target.position[2] = state.position[2];
        target.position[1] = state.position[1] - step.force / gains.stiffness;
    } else if (skill.op === 'insert') {
        target.position[1] = Math.max(skill.end, target.position[1] - step.speed * dt);
    }
}

// One step of the controller, before each step of Rapier.
function control(dt) {
    // The forces and torques of the step before are taken away.
    for (const body of arm.bodies) {
        if (body.mass > 0) {
            body.body.resetForces(true);
            body.body.resetTorques(true);
        }
    }
    block.body.resetForces(true);
    block.body.resetTorques(true);
    const joints = readJoints(dt);
    const angles = joints.angles;
    const rates = joints.rates;
    const state = ImpedanceController.toolState(angles, rates);
    // What the arm feels: where its joints put the tip, and how hard its
    // virtual spring pushes the tip down. It measures no force.
    sensed = { position: state.position, push: mode === 'impedance' ? gains.stiffness * (state.position[1] - target.position[1]) : 0 };
    if (autoDemo && task.state === 'IDLE' && physicsTicks * TIME_STEP >= DEMO_START_SECONDS) {
        runProgram();
    }
    task.update(dt);
    // The target: on its line while a move is on, where a step that feels its
    // way puts it, and where the sliders put it when no program runs.
    const before = target.position.slice();
    // A target that follows the tip, or that a slider has put somewhere
    // else, has no speed of its own.
    let still = false;
    if (move) {
        move.elapsed = Math.min(move.seconds, move.elapsed + dt);
        const blend = smootherstep(move.elapsed / move.seconds);
        target.position = move.from.map(function (value, k) { return value + (move.to[k] - value) * blend; });
        if (move.elapsed >= move.seconds) {
            move = null;
        }
    } else if (skill && task.step) {
        advanceSkill(task.step, state, dt);
        still = skill.op === 'settle';
    } else if (!task.busy && !autoDemo) {
        still = true;
        target.position = [P.home[0] + manual.offset[0], P.home[1], P.home[2] + manual.offset[1]];
        lean.to = manual.lean;
        lean.now = manual.lean;
        lean.seconds = 0;
    }
    if (lean.seconds > 0 && lean.elapsed < lean.seconds) {
        lean.elapsed = Math.min(lean.seconds, lean.elapsed + dt);
        lean.now = lean.from + (lean.to - lean.from) * smootherstep(lean.elapsed / lean.seconds);
    }
    // The peg leans about the Z axis of the scene.
    target.rotation = lean.now ? ArmModel.multiply(ArmModel.turn('z', lean.now), upright) : upright;
    target.velocity = target.position.map(function (value, k) {
        return still ? 0 : (value - before[k]) / dt;
    });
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
    updateScale(dt);
    const offset = state.position.map(function (value, k) { return value - target.position[k]; });
    control1 = {
        state: state, wrench: wrench, offset: offset,
        distance: Math.hypot(offset[0], offset[1], offset[2]),
        speed: Math.hypot(state.velocity[0], state.velocity[1], state.velocity[2]),
        rate: Math.max.apply(null, rates.map(Math.abs)),
        gravity: result ? result.gravity : ArmDynamics.gravity(angles),
        saturated: Boolean(result && result.saturated)
    };
    stats.fastest = Math.max(stats.fastest, control1.speed);
    // How fast the tip comes down, at the block and over it.
    stats.fastestDown = Math.max(stats.fastestDown, -state.velocity[1]);
    stats.peak = Math.max(stats.peak, block.force);
    stats.most = Math.max(stats.most, block.force);
    if (result) {
        stats.torqueShare = Math.max(stats.torqueShare, Math.max.apply(null, result.torques.map(function (torque, i) {
            return Math.abs(torque) / TORQUE_LIMITS[i];
        })));
        stats.saturated += result.saturated ? 1 : 0;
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
//
// Rapier keeps the contact points of two shapes from step to step while they
// move only a little against each other, and only moves them along their old
// normal. A peg that slid down past the edge of the chamfer kept a contact
// whose normal pointed up from that edge, and it rested on it, clear of the
// wall, even in a hole with 5 mm of room (and a box beside a wall 5 mm away
// stopped the same way). Giving the peg its shape again makes Rapier find the
// contacts of the peg anew in every step.
function stepPhysics(dt) {
    control(dt);
    for (const hook of hooks) {
        hook();
    }
    arm.peg.collider.setShape(arm.peg.collisionShape);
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
// 0.26 m wide where it stands, as the signs of the Babylon.js sample, which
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
    let right = { x: -f.z, y: 0, z: f.x };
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

// What is drawn to show the task. None of it is a body of Rapier. The target
// of the tip, the axis of the hole and the tip are drawn over the block, so
// that they are seen in the hole.
function createDisplay() {
    const result = {};
    result.target = createMesh(app.engine, { type: 'sphere', radius: 0.013, widthSegments: 16, heightSegments: 12, material: materials.rose });
    entities[1].push(result.target);
    result.tip = createMesh(app.engine, { type: 'sphere', radius: 0.009, widthSegments: 16, heightSegments: 12, material: materials.tipMarker });
    entities[2].push(result.tip);
    // The axis of the hole.
    const H = P.hole;
    const bottom = toEngine([H.center[0], H.top - H.depth, H.center[1]]);
    const top = toEngine([H.center[0], H.top + 0.12, H.center[1]]);
    result.axis = linesEntity([bottom.x, bottom.y, bottom.z, top.x, top.y, top.z], materials.blue);
    entities[1].push(result.axis);
    // How deep the tip is in the hole.
    result.depthSign = createSign(signs.depth);
    result.depthSign.position = [H.center[0] + 0.33, H.top + 0.10, H.center[1] - 0.10];
    result.depthSign.visible = true;
    // What the block weighs: a bar on a post beside the block.
    const post = createMesh(app.engine, {
        type: 'box', size: { x: GAUGE.width * 0.4, y: H.top, z: GAUGE.width * 0.4 },
        position: toEngine([GAUGE.x, H.top / 2, GAUGE.z]), material: materials.stand
    });
    const foot = createMesh(app.engine, {
        type: 'box', size: { x: GAUGE.width * 1.6, y: 0.012, z: GAUGE.width * 1.6 },
        position: toEngine([GAUGE.x, H.top - 0.006, GAUGE.z]), material: materials.stand
    });
    // The bar is one of two boxes, orange or red, with the height of the bar.
    const low = createMesh(app.engine, { type: 'box', size: { x: GAUGE.width, y: 1, z: GAUGE.width }, material: materials.barLow });
    const high = createMesh(app.engine, { type: 'box', size: { x: GAUGE.width, y: 1, z: GAUGE.width }, material: materials.barHigh });
    entities[0].push(post, foot, low, high);
    result.bar = { low: low, high: high, height: GAUGE.least, material: 'low' };
    result.barBase = H.top;
    result.forceSign = createSign(signs.block);
    result.forceSign.visible = true;
    return result;
}

// The target, the tip, the depth and what the block weighs, as they are now.
function updateDisplay() {
    const peg = pegInHole();
    setPose(display.target, toEngine(target.position));
    setPose(display.tip, toEngine(physicalTip()));
    const depth = Math.max(0, peg.depth);
    writeSign(display.depthSign, 'in the hole', (depth * 1000).toFixed(0) + ' mm', '#1d4ed8');
    const weight = Math.max(0, block.force);
    const height = Math.max(GAUGE.least, weight * GAUGE.scale);
    const red = weight > GAUGE.high;
    display.bar.height = height;
    display.bar.material = red ? 'high' : 'low';
    for (const box of [display.bar.low, display.bar.high]) {
        setVisible(box, (box === display.bar.high) === red);
        setPose(box, toEngine([GAUGE.x, display.barBase + height / 2, GAUGE.z]));
        setScale(box, 1, height, 1);
    }
    display.forceSign.position = [GAUGE.x, display.barBase + height + 0.09, GAUGE.z];
    writeSign(display.forceSign, 'on the block', weight.toFixed(weight < 99.95 ? 1 : 0) + ' N', red ? '#dc2626' : '#f59e0b');
}

function updateReadouts() {
    updateDisplay();
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    // A number with one digit after the point, and no "-0.0".
    const fixed = function (value) {
        return (Math.abs(value) < 0.05 ? 0 : value).toFixed(1);
    };
    const peg = pegInHole();
    text('demo-stage', autoDemo ? scenarioSettings().label : 'Auto Demo is off: move the sliders and insert, or run the program of a scenario.');
    text('program-step', task.step ? (task.index + 1) + ' / ' + task.program.length + ': ' + task.step.label
        : task.state === 'DONE' ? 'done' : task.state === 'FAILED' ? 'failed' : '--');
    text('result', task.state === 'FAILED' ? 'FAILED: ' + task.failure
        : task.state === 'DONE' ? 'Done in ' + task.seconds.toFixed(1) + ' s' : task.busy ? 'running' : '--');
    text('counts', runs.done + ' / ' + runs.failed);
    text('mode', mode === 'impedance' ? 'impedance: torques' : 'position: velocity motors');
    text('gains', mode === 'impedance'
        ? gains.stiffness.toFixed(0) + ' N/m, ' + gains.turn.cross.stiffness.toFixed(0) + ' N m/rad (' + wrist + ' wrist)' : '--');
    text('aim', (Math.hypot(target.position[0] - P.hole.center[0], target.position[2] - P.hole.center[1]) * 1000).toFixed(1) + ' mm, ' +
        fixed(lean.now) + ' deg');
    text('depth', fixed(peg.depth * 1000) + ' mm');
    text('aside', (peg.aside * 1000).toFixed(1) + ' mm, ' + peg.lean.toFixed(1) + ' deg');
    text('push', mode === 'impedance' ? fixed(sensed.push) + ' N' : '--');
    text('block-force', fixed(block.force) + ' N');
    text('peak', fixed(stats.most) + ' N');
    text('outcome', stats.outcome ? (stats.outcome === 'in' ? 'in the hole' : 'stuck') : '--');
    if (control1) {
        text('gravity', control1.gravity.map(fixed).join(' / ') + ' N m');
        text('torques', mode === 'impedance'
            ? arm.joints.map(function (joint) { return fixed(joint.torque); }).join(' / ') + ' N m' +
                (control1.saturated ? ' (at a limit)' : '') : '--');
    }
    // The same in large, over the picture.
    const index = SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    text('hud-stage', autoDemo ? 'Stage ' + (index + 1) + ' of ' + SCENARIOS.length + ': ' + scenarioSettings().name
        : task.busy ? (task.program.manual ? 'Your settings' : scenarioSettings().name) : 'Your settings');
    text('hud-say', task.state === 'FAILED' ? 'Failed: ' + task.failure + '.'
        : autoDemo || (task.busy && !task.program.manual) ? scenarioSettings().say
            : 'Set how far the arm is off and how far the peg leans, then insert.');
    text('hud-depth', (Math.max(0, peg.depth) * 1000).toFixed(0) + ' mm');
    text('hud-force', fixed(block.force) + ' N');
    text('time', (physicsTicks * TIME_STEP).toFixed(1) + ' s');
    document.getElementById('run').disabled = autoDemo || task.busy;
    document.getElementById('insert').disabled = autoDemo || task.busy;
    for (const id of ['stiffness', 'soft', 'off-x', 'off-z', 'lean']) {
        document.getElementById(id).disabled = autoDemo || task.busy;
    }
}

// The meshes and wireframes where Rapier has the bodies, the readouts and the
// signs, and a frame.
function draw() {
    for (const body of arm.bodies) {
        setEntityPose(body.mesh, body.body);
    }
    setEntityPose(block.mesh, block.body);
    setEntityPose(block.section, block.body);
    for (const shape of shapes) {
        setEntityPose(shape.entity, shape.body);
    }
    updateReadouts();
    placeSign(display.depthSign);
    placeSign(display.forceSign);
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

// A new world. The Auto Demo keeps its count of programs from stage to stage,
// and whether the collision shapes are drawn.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
        manual = { offset: [0, 0], lean: 0 };
        shapesVisible = false;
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
    set('off-x', manual.offset[0] * 1000, (manual.offset[0] * 1000).toFixed(0) + ' mm');
    set('off-z', manual.offset[1] * 1000, (manual.offset[1] * 1000).toFixed(0) + ' mm');
    set('lean', manual.lean, manual.lean.toFixed(1) + ' deg');
    document.getElementById('soft').checked = wrist === 'soft';
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('shapes').checked = shapesVisible;
    document.getElementById('pause').textContent = 'Pause';
    syncSliders();
    setDemo(autoDemo);
    setPhysicsShapes(shapesVisible);
    draw();
}

// An insert with what the sliders say.
function insertWithSettings() {
    const program = P.settings(manual.offset, manual.lean, gains.stiffness, wrist);
    program.manual = true;
    runProgram(program);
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
    document.getElementById('insert').addEventListener('click', insertWithSettings);
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
    });
    document.getElementById('stiffness').addEventListener('input', function (event) {
        setStiffness(Number(event.target.value));
        syncSliders();
    });
    document.getElementById('soft').addEventListener('change', function (event) {
        setStiffness(gains.stiffness, undefined, event.target.checked ? 'soft' : 'stiff');
        syncSliders();
    });
    ['off-x', 'off-z'].forEach(function (id, k) {
        document.getElementById(id).addEventListener('input', function (event) {
            manual.offset[k] = Number(event.target.value) / 1000;
            syncSliders();
        });
    });
    document.getElementById('lean').addEventListener('input', function (event) {
        manual.lean = Number(event.target.value);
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

// The state and functions that tests/rhodonite-rapier/peg_in_hole.js uses.
// Positions are in the frame of the Babylon.js sample, as arrays, unless they
// belong to Rapier or Rhodonite.
window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    GAUGE: GAUGE,
    SCENARIOS: SCENARIOS,
    TORQUE_LIMITS: TORQUE_LIMITS,
    CONTACT_FREQUENCY: CONTACT_FREQUENCY,
    SOLVER: SOLVER,
    PREDICTION: PREDICTION,
    VIEW: VIEW,
    CUT: CUT,
    P: P,
    RAPIER: RAPIER,
    Rn: Rn,
    RHODONITE_VERSION: RHODONITE_VERSION,
    RAPIER_VERSION: RAPIER_VERSION,
    get app() { return app; },
    get world() { return world; },
    get stage() { return stage; },
    get arm() { return arm; },
    get block() { return block; },
    get fixtures() { return fixtures; },
    get task() { return task; },
    get stats() { return stats; },
    get control1() { return control1; },
    get gains() { return gains; },
    get manual() { return manual; },
    get target() { return target; },
    get mode() { return mode; },
    get ratio() { return ratio; },
    get wrist() { return wrist; },
    get runs() { return runs; },
    get physicsTicks() { return physicsTicks; },
    get paused() { return paused; },
    get shapesVisible() { return shapesVisible; },
    get autoDemo() { return autoDemo; },
    get resetPending() { return resetPending; },
    set resetPending(value) { resetPending = value; },
    get display() { return display; },
    get hooks() { return hooks; },
    get shapes() { return shapes; },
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
    physicalTip: physicalTip,
    pegInHole: pegInHole,
    setStiffness: setStiffness,
    updateReadouts: updateReadouts,
    setPaused: setPaused,
    stepOnce: stepOnce,
    nextStage: nextStage,
    scenarioSettings: scenarioSettings,
    prismPoints: prismPoints,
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
    // The camera of the Babylon.js sample: close to the peg and the hole,
    // 0.8 to 16 m away.
    stage = createStage(app, canvas, { alpha: VIEW.alpha, beta: VIEW.beta, radius: VIEW.radius, target: VIEW.target, fov: 0.8,
        nearest: 0.8, farthest: 16 });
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
