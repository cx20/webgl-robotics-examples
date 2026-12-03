import * as pc from 'playcanvas';
import {
    FixedStepLoop, PLAYCANVAS_VERSION, alignFromY, configurePhysics, createApp, destroyEntity, loadAmmo,
    useTwoFrictionDirections
} from '../ammo-common.js?v=20261202b';

// The glTF Physics Robot Arm sample: the page reads
// assets/models/gltf/robot_arm.gltf with GltfPhysics, builds Ammo.js
// (Bullet) bodies, shapes and constraints from its KHR_physics_rigid_bodies
// and KHR_implicit_shapes extensions,
// applies the joint drives of the file in every step, and runs programs that
// measure what Ammo does against what the numbers of the file say.
//
// The drives and Ammo step 960 times a second, as in the Babylon.js sample:
// the drives are springs and dampers worked out in each step, and the wrist
// and fingers are light. See STEP_NOTE in init().
const TIME_STEP = 1 / 960;
const DEG = Math.PI / 180;
const G = 9.81;
const GP = GltfPhysics;
const JS = GltfJointSpace;
const K = ArmKinematics;
const P = ArmPrograms;
const V = GP.V;
const Q = GP.Q;
// The file is shared by the samples of every stack; its buffer is found
// relative to it.
const FILE = '../../../../assets/models/gltf/robot_arm.gltf?v=20261204b';
// Every body takes gravity G times its gravityFactor, set on the body itself.
// The Babylon.js sample gives its world a millionth of gravity and every body
// a gravity factor of a million, because Havok slows slow bodies in joints.
// Bullet does not: with real gravity, J2 sags 0.816 degrees where gravity
// torque / stiffness is 0.816, and the wrist rests at 2.043 rad on its soft
// limit, as its two springs say.
// Shapes without a physics material in the file get the defaults of the
// specification.
const DEFAULT_MATERIAL = { staticFriction: 0.6, dynamicFriction: 0.6, restitution: 0 };
const UNFILTERED = { membership: 1, collide: 0xFFFFFFFF };
// A plane of KHR_implicit_shapes becomes a box this thick below it, and this
// wide where the plane has no size.
const PLANE = { thickness: 0.1, size: 200 };
// Mass from shapes without a mass in the file: kg/m^3.
const DENSITY = 1000;
// The collision margin of boxes and cylinders (m), which Bullet keeps inside
// their size.
const MARGIN = 0.001;
// The collision margin of a convex hull (m), which Bullet adds outside it.
const HULL_MARGIN = 0.0002;
// Iterations of the Bullet solver (see init()).
const SOLVER_ITERATIONS = 50;
let multiSphereCentres = 0;
const SHAPE_ALPHA = 0.3;
const DEMO_START_SECONDS = 0.5;
const DEMO_PAUSE_SECONDS = 2.5;
// The ArcRotateCamera of the Babylon.js sample: alpha, beta, radius and the
// target, in its right-handed scene, which this one is too.
const VIEW = { alpha: 0.95, beta: 1.1, radius: 1.45, target: [-0.08, 0.12, -0.03], fov: 0.8,
    radiusLimits: [0.5, 6], betaLimits: [0.01, Math.PI / 2.02] };
const SCENARIOS = [
    { key: 'load', name: 'Load the file', program: function () { return P.load; },
        say: 'Bodies, shapes and joints from the file; the drives hold and move the arm.',
        label: 'Stage 1: load. The page has read the glTF file and built 11 bodies, 18 colliders, a trigger and 6 joints in Ammo.js. It checks their masses and inertias against the file, and every joint follows its drive.' },
    { key: 'drive', name: 'Drives', program: function () { return P.drive; },
        say: 'A drive is a spring and a damper: a jump of its target rings as theory says.',
        label: 'Stage 2: drives. The target of the base joint jumps by 0.2 rad, and later by 1.2 rad, where the drive is at its maxForce at first. Each response is compared with one degree of freedom with the stiffness, damping and maxForce of the file and the inertia of the arm.' },
    { key: 'gravity', name: 'Gravity', program: function () { return P.gravity; },
        say: 'Straight out, gravity bends each drive spring by torque / stiffness.',
        label: 'Stage 3: gravity. The arm reaches straight out. Each drive is a spring, so the arm sags by the gravity torque over the stiffness of the file. With the targets moved by that much, it reaches the pose.' },
    { key: 'limits', name: 'Limits', program: function () { return P.limits; },
        say: 'The elbow stops at its hard limit; the wrist pushes into a soft one.',
        label: 'Stage 4: limits. The elbow is driven past its limit of 2.0 rad and stops there. The wrist is driven past its soft limit of 1.7 rad, where a spring of the file pushes back: it stops where the two springs balance.' },
    { key: 'pick', name: 'Pick and place', program: function () { return pickProgram(); },
        say: 'The fingers hold the block by friction; the trigger in the tray sees it arrive.',
        label: 'Stage 5: pick and place. The fingers are slider joints with drives in acceleration mode; their targets lie 3.5 mm inside the block, so their springs press it, keep it between them, and lift it by friction. The trigger in the tray reports the block, and its filter ignores the fingers.' },
    { key: 'bounce', name: 'Materials and filters', program: function () { return P.bounce; },
        say: 'Restitution 0.9, 0.6 and 0.3: bounces of e squared. The white ball is filtered out of the plate.',
        label: 'Stage 6: materials and filters. Three balls fall 0.40 m onto a plate; their physics materials have a restitution of 0.9, 0.6 and 0.3, and each bounces to e squared of its drop. The white ball has a collision filter that does not collide with the plate, and falls through it.' }
];
// Bullet flags and states.
const CF_STATIC_OBJECT = 1;
const CF_KINEMATIC_OBJECT = 2;
const CF_NO_CONTACT_RESPONSE = 4;
const CF_CUSTOM_MATERIAL_CALLBACK = 8;
const DISABLE_DEACTIVATION = 4;
const BT_DISABLE_WORLD_GRAVITY = 1;
// Every body gets this friction and restitution in Bullet. Bullet multiplies
// those of two bodies, and the contact callback replaces the products by the
// values of the specification; the products show the callback where the two
// numbers are in a contact point (findContactLayout()).
const PLACEHOLDER = 0.5;

const canvas = document.getElementById('c');
let app;
let device;
let dynamicsWorld;
let camera;
let orbit;
let loop;
let manualMode = false;
let resizeObserver;
let overlayLayer;
let worldRoot;
let description;
let arm;
let world;
let task;
let scenario = 'load';
let autoDemo = true;
let paused = false;
let shapesVisible = true;
let physicsTicks = 0;
let demoWait = 0;
let resetPending = false;
// Programs of the Auto Demo that ended well and badly, since the last Reset.
let runs = { done: 0, failed: 0 };
let manual = { q: [0, 0, 0, 0], grip: false, comp: false };
let command;
let stats;
let display;
const materials = {};
// Scratch objects of Ammo, made once.
let scratch = null;
// Objects of Ammo that the page made and has not destroyed yet.
let ammoLive = 0;
// Where m_combinedFriction and m_combinedRestitution are in a btManifoldPoint
// of this build (byte offsets), once the first contact has shown it.
let contactLayout = null;
let contactError = null;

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

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

// ---- Small math: 3x3 matrices as rows ----

function matrixOf(q) {
    const c = [Q.rotate(q, [1, 0, 0]), Q.rotate(q, [0, 1, 0]), Q.rotate(q, [0, 0, 1])];
    return [[c[0][0], c[1][0], c[2][0]], [c[0][1], c[1][1], c[2][1]], [c[0][2], c[1][2], c[2][2]]];
}

function mul3(a, b) {
    return [0, 1, 2].map(function (i) {
        return [0, 1, 2].map(function (j) { return a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j]; });
    });
}

function transpose3(a) {
    return [[a[0][0], a[1][0], a[2][0]], [a[0][1], a[1][1], a[2][1]], [a[0][2], a[1][2], a[2][2]]];
}

function add3(a, b, k) {
    return a.map(function (row, i) { return row.map(function (v, j) { return v + (k === undefined ? 1 : k) * b[i][j]; }); });
}

function diag3(d) {
    return [[d[0], 0, 0], [0, d[1], 0], [0, 0, d[2]]];
}

// The tensor that moves a moment of inertia about a centre to a point `d`
// away (per unit mass): |d|^2 I - d d^T.
function shift3(d) {
    const s = V.dot(d, d);
    return [[s - d[0] * d[0], -d[0] * d[1], -d[0] * d[2]], [-d[1] * d[0], s - d[1] * d[1], -d[1] * d[2]], [-d[2] * d[0], -d[2] * d[1], s - d[2] * d[2]]];
}

// Principal moments and axes of a symmetric 3x3 tensor (Jacobi), as moments
// and a quaternion whose columns are the axes. A tensor that is diagonal
// already keeps the axes of its frame.
function principal(tensor) {
    const a = tensor.map(function (row) { return row.slice(); });
    let v = diag3([1, 1, 1]);
    const scale = Math.abs(a[0][0]) + Math.abs(a[1][1]) + Math.abs(a[2][2]);
    for (let sweep = 0; sweep < 50; sweep++) {
        const off = Math.abs(a[0][1]) + Math.abs(a[0][2]) + Math.abs(a[1][2]);
        if (off <= 1e-12 * scale) {
            break;
        }
        for (const [p, q] of [[0, 1], [0, 2], [1, 2]]) {
            if (Math.abs(a[p][q]) <= 1e-15 * scale) {
                continue;
            }
            const theta = (a[q][q] - a[p][p]) / (2 * a[p][q]);
            const t = Math.sign(theta || 1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
            const c = 1 / Math.sqrt(t * t + 1);
            const s = t * c;
            const r = diag3([1, 1, 1]);
            r[p][p] = c;
            r[q][q] = c;
            r[p][q] = s;
            r[q][p] = -s;
            const next = mul3(transpose3(r), mul3(a, r));
            for (let i = 0; i < 3; i++) {
                for (let j = 0; j < 3; j++) {
                    a[i][j] = next[i][j];
                }
            }
            v = mul3(v, r);
        }
    }
    let columns = [0, 1, 2].map(function (k) { return [v[0][k], v[1][k], v[2][k]]; });
    if (V.dot(V.cross(columns[0], columns[1]), columns[2]) < 0) {
        columns[2] = V.scale(columns[2], -1);
    }
    return { moments: [a[0][0], a[1][1], a[2][2]], orientation: Q.fromColumns(columns[0], columns[1], columns[2]) };
}

function inversePose(pose) {
    return GP.M.rigidInverse(pose.t, pose.r);
}

const IDENTITY = { t: [0, 0, 0], r: [0, 0, 0, 1] };

// ---- Convex hulls ----

// The convex hull of points (incremental): { points, faces } with faces as
// triangles of indices into points, counter-clockwise from outside.
function convexHull(input) {
    const points = input.map(function (p) { return p.slice(); });
    let size = 0;
    for (let k = 0; k < 3; k++) {
        const values = points.map(function (p) { return p[k]; });
        size = Math.max(size, Math.max.apply(null, values) - Math.min.apply(null, values));
    }
    const eps = 1e-9 * Math.max(size, 1e-9);
    const sub = V.sub, cross = V.cross, dot = V.dot;
    // A first tetrahedron.
    let i0 = 0, i1 = 0;
    for (let i = 1; i < points.length; i++) {
        if (points[i][0] < points[i0][0]) i0 = i;
        if (points[i][0] > points[i1][0]) i1 = i;
    }
    if (i0 === i1) {
        for (let i = 0; i < points.length; i++) {
            if (V.length(sub(points[i], points[i0])) > V.length(sub(points[i1], points[i0]))) i1 = i;
        }
    }
    let i2 = -1, best = eps;
    for (let i = 0; i < points.length; i++) {
        const d = V.length(cross(sub(points[i1], points[i0]), sub(points[i], points[i0])));
        if (d > best) { best = d; i2 = i; }
    }
    if (i2 < 0) {
        throw new Error('A convex hull needs points that are not on one line.');
    }
    const n0 = cross(sub(points[i1], points[i0]), sub(points[i2], points[i0]));
    let i3 = -1;
    best = eps * V.length(n0);
    for (let i = 0; i < points.length; i++) {
        const d = Math.abs(dot(n0, sub(points[i], points[i0])));
        if (d > best) { best = d; i3 = i; }
    }
    if (i3 < 0) {
        throw new Error('A convex hull needs points that are not in one plane.');
    }
    const faces = [];
    const centre = V.scale(V.add(V.add(points[i0], points[i1]), V.add(points[i2], points[i3])), 0.25);
    const makeFace = function (a, b, c) {
        let n = cross(sub(points[b], points[a]), sub(points[c], points[a]));
        const l = V.length(n);
        n = V.scale(n, 1 / l);
        return { v: [a, b, c], n: n, d: dot(n, points[a]), alive: true };
    };
    for (const [a, b, c] of [[i0, i1, i2], [i0, i1, i3], [i0, i2, i3], [i1, i2, i3]]) {
        let f = makeFace(a, b, c);
        if (dot(f.n, centre) - f.d > 0) {
            f = makeFace(a, c, b);
        }
        faces.push(f);
    }
    for (let p = 0; p < points.length; p++) {
        if (p === i0 || p === i1 || p === i2 || p === i3) {
            continue;
        }
        const visible = faces.filter(function (f) { return f.alive && dot(f.n, points[p]) - f.d > eps; });
        if (!visible.length) {
            continue;
        }
        const edges = new Set();
        for (const f of visible) {
            for (let e = 0; e < 3; e++) {
                edges.add(f.v[e] + ',' + f.v[(e + 1) % 3]);
            }
        }
        for (const f of visible) {
            f.alive = false;
        }
        for (const f of visible) {
            for (let e = 0; e < 3; e++) {
                const a = f.v[e], b = f.v[(e + 1) % 3];
                if (!edges.has(b + ',' + a)) {
                    faces.push(makeFace(a, b, p));
                }
            }
        }
    }
    const used = new Map();
    const out = [];
    const list = [];
    for (const f of faces) {
        if (!f.alive) {
            continue;
        }
        list.push(f.v.map(function (i) {
            if (!used.has(i)) {
                used.set(i, out.length);
                out.push(points[i]);
            }
            return used.get(i);
        }));
    }
    return { points: out, faces: list };
}

// Volume, centroid and inertia (per unit density, about the centroid) of a
// closed mesh of triangles, counter-clockwise from outside.
function solidOf(points, triangles) {
    let volume = 0;
    let first = [0, 0, 0];
    let second = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
    for (const t of triangles) {
        const a = points[t[0]], b = points[t[1]], c = points[t[2]];
        const det = V.dot(a, V.cross(b, c));
        volume += det / 6;
        const s = V.add(V.add(a, b), c);
        first = V.add(first, V.scale(s, det / 24));
        for (let i = 0; i < 3; i++) {
            for (let j = 0; j < 3; j++) {
                second[i][j] += det / 120 * (a[i] * a[j] + b[i] * b[j] + c[i] * c[j] + s[i] * s[j]);
            }
        }
    }
    const centre = V.scale(first, 1 / volume);
    const trace = second[0][0] + second[1][1] + second[2][2];
    let tensor = add3(diag3([trace, trace, trace]), second, -1);
    tensor = add3(tensor, shift3(centre), -volume);
    return { volume: volume, centre: centre, tensor: tensor };
}

// ---- Shapes ----

// Points around a cylinder (32 around each end) or a capsule with different
// radii at its ends, as in the Babylon.js sample.
function taperedPoints(shape) {
    const points = [];
    const sides = 32;
    const h = shape.height / 2;
    for (let i = 0; i < sides; i++) {
        const a = 2 * Math.PI * i / sides;
        const c = Math.cos(a), s = Math.sin(a);
        if (shape.type === 'cylinder') {
            points.push([shape.radiusBottom * c, -h, shape.radiusBottom * s], [shape.radiusTop * c, h, shape.radiusTop * s]);
        } else {
            for (let j = 0; j <= 8; j++) {
                const lat = Math.PI / 2 * j / 8;
                points.push([shape.radiusTop * Math.cos(lat) * c, h + shape.radiusTop * Math.sin(lat), shape.radiusTop * Math.cos(lat) * s]);
                points.push([shape.radiusBottom * Math.cos(lat) * c, -h - shape.radiusBottom * Math.sin(lat), shape.radiusBottom * Math.cos(lat) * s]);
            }
        }
    }
    return points;
}

// The corners of a box of `size` around `centre`.
function boxPoints(size, centre) {
    const points = [];
    for (let i = 0; i < 8; i++) {
        points.push([0, 1, 2].map(function (k) { return centre[k] + ((i >> k) & 1 ? 0.5 : -0.5) * size[k]; }));
    }
    return points;
}

// A sphere (or the round ends of a capsule) as triangles, for drawing.
function roundMesh(radius, half, segments) {
    const positions = [];
    const indices = [];
    const rings = segments;
    for (let r = 0; r <= rings; r++) {
        const lat = -Math.PI / 2 + Math.PI * r / rings;
        const y = radius * Math.sin(lat) + (lat < 0 ? -half : lat > 0 ? half : 0);
        for (let s = 0; s <= segments * 2; s++) {
            const a = Math.PI * s / segments;
            positions.push([radius * Math.cos(lat) * Math.cos(a), y, -radius * Math.cos(lat) * Math.sin(a)]);
        }
    }
    const row = segments * 2 + 1;
    for (let r = 0; r < rings; r++) {
        for (let s = 0; s < segments * 2; s++) {
            const a = r * row + s, b = a + row;
            indices.push([a, a + 1, b + 1], [a, b + 1, b]);
        }
    }
    if (half > 0) {
        // The side of a capsule between its two halves.
        const mid = rings / 2;
        for (let s = 0; s < segments * 2; s++) {
            const a = (mid - 1) * row + s;
            indices.push([a, a + 1, a + 1 + row], [a, a + 1 + row, a + row]);
        }
    }
    return { points: positions, faces: indices };
}

// The triangles of a mesh of the file, scaled.
function meshTriangles(meshIndex, scale) {
    const points = [];
    const faces = [];
    for (const p of description.meshes[meshIndex].primitives) {
        if (!p.triangles) {
            continue;
        }
        const start = points.length;
        for (let i = 0; i < p.positions.length; i += 3) {
            points.push([p.positions[i] * scale[0], p.positions[i + 1] * scale[1], p.positions[i + 2] * scale[2]]);
        }
        for (let i = 0; i < p.triangles.length; i += 3) {
            faces.push([start + p.triangles[i], start + p.triangles[i + 1], start + p.triangles[i + 2]]);
        }
    }
    return { points: points, faces: faces };
}

function meshPoints(meshIndex, scale) {
    const points = [];
    for (const p of description.meshes[meshIndex].primitives) {
        for (let i = 0; i < p.positions.length; i += 3) {
            points.push([p.positions[i] * scale[0], p.positions[i + 1] * scale[1], p.positions[i + 2] * scale[2]]);
        }
    }
    return points;
}

function own(object) {
    world.ammo.push(object);
    ammoLive++;
    return object;
}

function setVector(vector, a) {
    vector.setValue(a[0], a[1], a[2]);
    return vector;
}

function setTransform(transform, pose) {
    transform.setIdentity();
    transform.setOrigin(setVector(scratch.v, pose.t));
    scratch.q.setValue(pose.r[0], pose.r[1], pose.r[2], pose.r[3]);
    transform.setRotation(scratch.q);
    return transform;
}

function newTransform(pose) {
    return setTransform(new Ammo.btTransform(), pose);
}

function hullShape(points, margin) {
    const shape = own(new Ammo.btConvexHullShape());
    for (const p of points) {
        shape.addPoint(setVector(scratch.v, p), false);
    }
    // The margin first: the box that Bullet keeps of a hull includes it.
    shape.setMargin(margin);
    shape.recalcLocalAabb();
    return shape;
}

// A Bullet shape for a collider or trigger of the description, in the space
// of its node (scale included), with what is needed besides it:
//   shape    the Ammo shape, centred on `offset` in the space of the node
//   offset   the pose of the shape in the space of the node (a plane is a
//            box below its node)
//   solid    volume, centre and inertia per unit density, in the node space
//   draw     points and triangles of the shape, for its wireframe
// Boxes, cylinders, spheres and capsules are shapes of Bullet; a box and a
// cylinder keep their size with the margin inside. A capsule with two radii
// is a multi-sphere shape (the hull of its two spheres). Boxes and convex
// hulls have polyhedral features, so that Bullet clips the faces of two of
// them against each other for their contacts: with one point from GJK, the
// fingers stopped 0.3 mm short of the block and pressed 3.06 N, not 2.81 N.
function convexShape(entry, notes, staticBody) {
    const shape = entry.shape;
    const out = { offset: IDENTITY };
    if (shape.type === 'box' || shape.type === 'plane') {
        let size = shape.size;
        if (shape.type === 'plane') {
            notes.push(entry.name + ': a plane is a box ' + PLANE.thickness + ' m thick below it' + (shape.doubleSided ? ', so only its top side collides' : '') + '.');
            size = [shape.sizeX || PLANE.size, PLANE.thickness, shape.sizeZ || PLANE.size];
            out.offset = { t: [0, -PLANE.thickness / 2, 0], r: [0, 0, 0, 1] };
        }
        out.shape = own(new Ammo.btBoxShape(setVector(scratch.v, V.scale(size, 0.5))));
        out.shape.setMargin(Math.min(MARGIN, Math.min.apply(null, size) / 4));
        // Contacts of polyhedra: Bullet clips the faces against each other
        // instead of taking one point from GJK (see convexShape()). The
        // binding has the call on the hull only; it is a method of every
        // polyhedral shape.
        Ammo.btConvexHullShape.prototype.initializePolyhedralFeatures.call(out.shape);
        const volume = size[0] * size[1] * size[2];
        out.solid = { volume: volume, centre: out.offset.t, tensor: diag3([
            volume * (size[1] * size[1] + size[2] * size[2]) / 12, volume * (size[0] * size[0] + size[2] * size[2]) / 12,
            volume * (size[0] * size[0] + size[1] * size[1]) / 12]) };
        const corners = boxPoints(size, out.offset.t);
        out.draw = convexHull(corners);
    } else if (shape.type === 'sphere') {
        out.shape = own(new Ammo.btSphereShape(shape.radius));
        const volume = 4 / 3 * Math.PI * Math.pow(shape.radius, 3);
        const moment = 0.4 * volume * shape.radius * shape.radius;
        out.solid = { volume: volume, centre: [0, 0, 0], tensor: diag3([moment, moment, moment]) };
        out.draw = roundMesh(shape.radius, 0, 12);
    } else if (shape.type === 'capsule' && Math.abs(shape.radiusTop - shape.radiusBottom) < 1e-9) {
        const r = shape.radiusTop, h = shape.height;
        out.shape = own(new Ammo.btCapsuleShape(r, h));
        const cylinder = Math.PI * r * r * h, ends = 4 / 3 * Math.PI * r * r * r;
        const across = cylinder * (3 * r * r + h * h) / 12 + ends * (0.4 * r * r + h * h / 4 + 3 * h * r / 8);
        const along = cylinder * r * r / 2 + ends * 0.4 * r * r;
        out.solid = { volume: cylinder + ends, centre: [0, 0, 0], tensor: diag3([across, along, across]) };
        out.draw = roundMesh(r, h / 2, 12);
    } else if (shape.type === 'cylinder' && Math.abs(shape.radiusTop - shape.radiusBottom) < 1e-9) {
        const r = shape.radiusTop, h = shape.height;
        out.shape = own(new Ammo.btCylinderShape(setVector(scratch.v, [r, h / 2, r])));
        out.shape.setMargin(Math.min(MARGIN, r / 4, h / 4));
        const volume = Math.PI * r * r * h;
        out.solid = { volume: volume, centre: [0, 0, 0], tensor: diag3([volume * (3 * r * r + h * h) / 12, volume * r * r / 2, volume * (3 * r * r + h * h) / 12]) };
        out.draw = convexHull(taperedPoints(shape));
    } else if (shape.type === 'capsule') {
        notes.push(entry.name + ': a capsule with two radii is a multi-sphere shape, the convex hull of its two end spheres.');
        const h = shape.height / 2;
        // Two btVector3 in the heap of Ammo, which the shape copies. This
        // build has no _free, so the page takes the memory once and keeps it.
        if (!multiSphereCentres) {
            multiSphereCentres = Ammo._malloc(32);
        }
        Ammo.HEAPF32.set([0, h, 0, 0, 0, -h, 0, 0], multiSphereCentres >> 2);
        const radii = [shape.radiusTop, shape.radiusBottom];
        out.shape = own(new Ammo.btMultiSphereShape(Ammo.wrapPointer(multiSphereCentres, Ammo.btVector3), radii, 2));
        out.shape.setMargin(Math.min(MARGIN, Math.max(1e-4, Math.min(radii[0], radii[1]) / 2)));
        const hull = convexHull(taperedPoints(shape));
        out.solid = solidOf(hull.points, hull.faces);
        out.draw = hull;
    } else if (shape.type === 'cylinder' || shape.type === 'hull' || (shape.type === 'mesh' && !staticBody)) {
        if (shape.type === 'mesh') {
            notes.push(entry.name + ': a triangle mesh on a moving body is its convex hull, as Bullet collides triangle meshes only on static bodies.');
        }
        const hull = convexHull(shape.type === 'cylinder' ? taperedPoints(shape) : meshPoints(entry.mesh, shape.scale));
        out.shape = hullShape(hull.points, HULL_MARGIN);
        out.shape.initializePolyhedralFeatures();
        out.solid = solidOf(hull.points, hull.faces);
        out.draw = hull;
    } else if (shape.type === 'mesh') {
        const tris = meshTriangles(entry.mesh, shape.scale);
        const mesh = own(new Ammo.btTriangleMesh());
        const a = new Ammo.btVector3(), b = new Ammo.btVector3(), c = new Ammo.btVector3();
        for (const f of tris.faces) {
            mesh.addTriangle(setVector(a, tris.points[f[0]]), setVector(b, tris.points[f[1]]), setVector(c, tris.points[f[2]]), false);
        }
        Ammo.destroy(a);
        Ammo.destroy(b);
        Ammo.destroy(c);
        out.shape = own(new Ammo.btBvhTriangleMeshShape(mesh, true, true));
        out.solid = solidOf(tris.points, tris.faces);
        out.draw = tris;
    } else {
        throw new Error('Unknown shape type ' + shape.type);
    }
    return out;
}

function materialOf(entry) {
    return entry.material === undefined ? DEFAULT_MATERIAL : description.physicsMaterials[entry.material];
}

function filterOf(entry) {
    return entry.filter === undefined ? UNFILTERED : description.filters[entry.filter];
}

// A rigid body of Bullet for `shape` with mass `mass` (0: static or
// kinematic) and principal moments `inertia`, at the pose `pose` of its frame.
// Every body has the placeholder friction and restitution, asks for the
// contact callback, never sleeps, and has no damping of its own.
function createRigidBody(shape, mass, inertia, pose, flags) {
    const transform = newTransform(pose);
    const motion = own(new Ammo.btDefaultMotionState(transform));
    Ammo.destroy(transform);
    const moments = setVector(scratch.v, inertia);
    const info = new Ammo.btRigidBodyConstructionInfo(mass, motion, shape, moments);
    const body = own(new Ammo.btRigidBody(info));
    Ammo.destroy(info);
    body.setFriction(PLACEHOLDER);
    body.setRestitution(PLACEHOLDER);
    body.setCollisionFlags(body.getCollisionFlags() | CF_CUSTOM_MATERIAL_CALLBACK | (flags || 0));
    body.setActivationState(DISABLE_DEACTIVATION);
    body.setDamping(0, 0);
    return { body: body, motion: motion };
}

function addBody(record, filter) {
    // Bullet keeps the group and the mask of a body in 16 bits in some
    // builds; the file uses 7 bits.
    dynamicsWorld.addRigidBody(record.body, filter.membership & 0xFFFF, filter.collide & 0xFFFF);
}

// ---- Building PlayCanvas and Ammo objects from the description ----

// A material of the glTF file. The base colour of glTF is linear; the
// standard material of PlayCanvas takes it in gamma space.
function lookOf(index) {
    if (index === undefined || !description.materials[index]) {
        index = -1;
    }
    if (!world.looks.has(index)) {
        const m = index >= 0 ? description.materials[index] : { color: [0.8, 0.8, 0.8, 1], metallic: 0, roughness: 1, name: 'default' };
        const result = new pc.StandardMaterial();
        const gamma = function (v) { return Math.pow(v, 1 / 2.2); };
        result.diffuse = new pc.Color(gamma(m.color[0]), gamma(m.color[1]), gamma(m.color[2]));
        const shine = 0.08 + 0.3 * (1 - m.roughness);
        result.specular = new pc.Color(shine, shine, shine);
        result.gloss = 0.4;
        if (m.color[3] < 1) {
            result.opacity = m.color[3];
            result.blendType = pc.BLEND_NORMAL;
            result.depthWrite = false;
        }
        result.cull = m.doubleSided ? pc.CULLFACE_NONE : pc.CULLFACE_BACK;
        // A surface is drawn a little deeper, so the lines of a physics shape
        // of the same size are not hidden by it.
        result.depthBias = 1;
        result.slopeDepthBias = 1;
        result.update();
        world.looks.set(index, result);
    }
    return world.looks.get(index);
}

// A PlayCanvas mesh of one primitive of a glTF mesh, scaled by `scale`.
function primitiveMesh(primitive, scale) {
    const positions = Float32Array.from(primitive.positions);
    for (let i = 0; i < positions.length; i += 3) {
        positions[i] *= scale[0];
        positions[i + 1] *= scale[1];
        positions[i + 2] *= scale[2];
    }
    const indices = Array.from(primitive.triangles);
    const mesh = new pc.Mesh(device);
    mesh.setPositions(positions);
    if (primitive.normals && scale[0] === scale[1] && scale[1] === scale[2]) {
        mesh.setNormals(primitive.normals);
    } else {
        mesh.setNormals(pc.calculateNormals(Array.from(positions), indices));
    }
    mesh.setIndices(indices);
    mesh.update(pc.PRIMITIVE_TRIANGLES);
    return mesh;
}

// A mesh of triangles { points, faces }, each list of a part placed by its
// pose, for a wireframe.
function wireMesh(parts) {
    const positions = [];
    const indices = [];
    for (const part of parts) {
        const start = positions.length / 3;
        for (const p of part.draw.points) {
            const q = V.add(part.pose.t, Q.rotate(part.pose.r, p));
            positions.push(q[0], q[1], q[2]);
        }
        for (const f of part.draw.faces) {
            indices.push(start + f[0], start + f[1], start + f[2]);
        }
    }
    const mesh = new pc.Mesh(device);
    mesh.setPositions(positions);
    mesh.setIndices(indices);
    mesh.update(pc.PRIMITIVE_TRIANGLES);
    return mesh;
}

// The wireframe of the shapes of a body, a child of its entity.
function overlayOf(name, parts, parent) {
    const overlay = new pc.Entity(name + '-shape');
    overlay.addComponent('render', { meshInstances: [new pc.MeshInstance(wireMesh(parts), materials.shape)], castShadows: false, receiveShadows: false });
    overlay.render.renderStyle = pc.RENDERSTYLE_WIREFRAME;
    overlay.enabled = shapesVisible;
    parent.addChild(overlay);
    return overlay;
}

function poseEntity(name, pose, parent) {
    const entity = new pc.Entity(name);
    entity.setLocalPosition(pose.t[0], pose.t[1], pose.t[2]);
    entity.setLocalRotation(new pc.Quat(pose.r[0], pose.r[1], pose.r[2], pose.r[3]));
    parent.addChild(entity);
    return entity;
}

// Mass properties of a body from its colliders (density 1000 kg/m^3, or
// the mass of the file spread over their volume): volume, centre of mass
// and inertia about it in the space of its node.
function solidOfBody(parts) {
    let volume = 0;
    let first = [0, 0, 0];
    let tensor = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
    for (const part of parts) {
        const s = part.made.solid;
        const r = matrixOf(part.entry.local.r);
        const c = V.add(part.entry.local.t, Q.rotate(part.entry.local.r, s.centre));
        volume += s.volume;
        first = V.add(first, V.scale(c, s.volume));
        tensor = add3(tensor, mul3(r, mul3(s.tensor, transpose3(r))));
        tensor = add3(tensor, shift3(c), s.volume);
    }
    const centre = volume > 0 ? V.scale(first, 1 / volume) : [0, 0, 0];
    tensor = add3(tensor, shift3(centre), -volume);
    return { volume: volume, centre: centre, tensor: tensor };
}

// The bodies, static colliders, triggers, joints and meshes of the
// description.
function buildWorld() {
    const notes = [];
    const result = {
        bodies: [], statics: [], triggers: [], constraints: [], joints: [], anchor: null, massProps: [], notes: notes,
        bodyOf: new Map(), triggerOf: new Map(), staticOf: new Map(), shapeEntry: new Map(), objectEntry: new Map(),
        jointState: [], ammo: [], looks: new Map(), overlap: new Map(), pairs: new Map()
    };
    world = result;
    if (description.filters.length && Object.keys(description.filterBits).length > 15) {
        notes.push('More than 15 collision systems: Bullet keeps 16 bits of a filter in this build, and the rest are lost.');
    }
    const record = function (name, pose) {
        return { name: name, entity: poseEntity(name, pose, worldRoot) };
    };
    // Moving bodies.
    description.bodies.forEach(function (desc) {
        const item = record(desc.name, desc.pose);
        const kinematic = desc.kinematic || desc.mass === Infinity;
        if (desc.mass === Infinity && !desc.kinematic) {
            notes.push(desc.name + ': an infinite mass makes a body that Ammo moves only by its velocity.');
        }
        const entries = desc.colliders.map(function (i) { return description.colliders[i]; });
        const parts = entries.map(function (entry) { return { entry: entry, made: convexShape(entry, notes, false) }; });
        // Mass properties: those of the file where it has them, the rest from
        // the shapes (with a density of 1000 kg/m^3).
        const solid = solidOfBody(parts);
        const mass = desc.mass !== undefined && isFinite(desc.mass) ? desc.mass : DENSITY * solid.volume;
        const density = solid.volume > 0 ? mass / solid.volume : 0;
        let centre = solid.centre;
        let tensor = solid.tensor.map(function (row) { return row.map(function (v) { return v * density; }); });
        if (desc.centerOfMass) {
            tensor = add3(tensor, shift3(V.sub(desc.centerOfMass, centre)), mass);
            centre = desc.centerOfMass.slice();
        }
        let moments, orientation;
        if (desc.inertiaDiagonal) {
            moments = desc.inertiaDiagonal.slice();
            orientation = desc.inertiaOrientation ? desc.inertiaOrientation.slice() : [0, 0, 0, 1];
        } else if (solid.volume > 0) {
            const axes = principal(tensor);
            moments = axes.moments;
            orientation = axes.orientation;
        } else {
            moments = [mass * 0.01, mass * 0.01, mass * 0.01];
            orientation = [0, 0, 0, 1];
        }
        // The frame of a Bullet body is its centre of mass on its principal
        // axes; the shapes are placed relative to it.
        const offset = { t: centre, r: orientation };
        let shape;
        if (parts.length) {
            shape = own(new Ammo.btCompoundShape());
            for (const part of parts) {
                const child = newTransform(GP.relativePose(offset, GP.composePose(part.entry.local, part.made.offset)));
                shape.addChildShape(child, part.made.shape);
                Ammo.destroy(child);
                result.shapeEntry.set(Ammo.getPointer(part.made.shape), part.entry);
            }
        } else {
            shape = own(new Ammo.btEmptyShape());
        }
        // Infinite moments are 0 for Bullet, which then turns the body not
        // at all about that axis.
        const made = createRigidBody(shape, kinematic ? 0 : mass, kinematic ? [0, 0, 0] : moments.map(function (v) { return isFinite(v) ? v : 0; }),
            GP.composePose(desc.pose, offset), kinematic ? CF_KINEMATIC_OBJECT : 0);
        const body = made.body;
        item.body = body;
        item.motion = made.motion;
        item.offset = offset;
        item.inverseOffset = inversePose(offset);
        item.kinematic = kinematic;
        item.index = desc.index;
        if (!kinematic) {
            body.setFlags(body.getFlags() | BT_DISABLE_WORLD_GRAVITY);
        }
        const filterEntry = entries[0] || {};
        const filters = new Set(entries.map(function (e) { return e.filter; }));
        if (filters.size > 1) {
            notes.push(desc.name + ': its colliders have different filters; the body takes the filter of ' + entries[0].name + '.');
        }
        addBody(item, filterOf(filterEntry));
        if (!kinematic) {
            body.setGravity(setVector(scratch.v, [0, -G * desc.gravityFactor, 0]));
        }
        body.setLinearVelocity(setVector(scratch.v, desc.linearVelocity));
        body.setAngularVelocity(setVector(scratch.v, desc.angularVelocity));
        // A kinematic body moves by its velocity: the page moves it one step
        // ahead before each step (moveKinematic()).
        item.kinematicPose = { t: desc.pose.t.slice(), r: desc.pose.r.slice() };
        item.linearVelocity = desc.linearVelocity.slice();
        item.angularVelocity = desc.angularVelocity.slice();
        if (entries.length) {
            result.objectEntry.set(Ammo.getPointer(body), entries[0]);
        }
        item.overlay = overlayOf(desc.name, parts.map(function (p) { return { draw: p.made.draw, pose: GP.composePose(p.entry.local, IDENTITY) }; }), item.entity);
        result.bodies.push(item);
        result.massProps.push({
            mass: kinematic ? Infinity : mass, centerOfMass: centre.slice(),
            inertia: kinematic ? [Infinity, Infinity, Infinity] : moments.slice(),
            inertiaOrientation: orientation.slice()
        });
        result.bodyOf.set(Ammo.getPointer(body), desc.index);
    });
    // Static colliders and triggers: one static body each, at the pose of
    // its node.
    const staticBody = function (entry, list, trigger) {
        const item = record(entry.name, entry.local);
        const made = convexShape(entry, notes, true);
        const created = createRigidBody(made.shape, 0, [0, 0, 0], GP.composePose(entry.local, made.offset),
            CF_STATIC_OBJECT | (trigger ? CF_NO_CONTACT_RESPONSE : 0));
        item.body = created.body;
        item.motion = created.motion;
        item.offset = made.offset;
        item.inverseOffset = inversePose(made.offset);
        item.entry = entry;
        addBody(item, filterOf(entry));
        result.shapeEntry.set(Ammo.getPointer(made.shape), entry);
        result.objectEntry.set(Ammo.getPointer(item.body), entry);
        item.overlay = overlayOf(entry.name, [{ draw: made.draw, pose: IDENTITY }], item.entity);
        list.push(item);
        return item;
    };
    description.colliders.filter(function (c) { return c.body === -1; }).forEach(function (entry) {
        result.staticOf.set(entry.index, staticBody(entry, result.statics, false));
    });
    description.triggers.forEach(function (entry) {
        if (entry.compound) {
            return;
        }
        let item;
        if (entry.body === -1) {
            item = staticBody(entry, result.triggers, true);
        } else {
            // A trigger on a moving body is a body of its own without contact
            // response that the page puts where the body is before each step.
            notes.push(entry.name + ': a trigger on a moving body follows it as a body of its own.');
            item = staticBody(entry, result.triggers, true);
            item.follows = entry.body;
            item.body.setCollisionFlags((item.body.getCollisionFlags() & ~CF_STATIC_OBJECT) | CF_KINEMATIC_OBJECT);
        }
        result.triggerOf.set(Ammo.getPointer(item.body), GP.triggerOwner(description, entry.index));
    });
    // Joints.
    description.joints.forEach(function (joint) {
        const made = buildJoint(joint, result, notes);
        result.constraints.push(made.constraint);
        result.joints.push(made);
        result.jointState.push(null);
    });
    // Meshes of the nodes, on their bodies.
    description.meshNodes.forEach(function (entry) {
        const mesh = description.meshes[entry.mesh];
        mesh.primitives.forEach(function (primitive, i) {
            if (!primitive.triangles) {
                return;
            }
            const parent = entry.body >= 0 ? result.bodies[entry.body].entity : worldRoot;
            const item = poseEntity(description.nodes[entry.node].name + (i ? ' ' + i : ''), entry.local, parent);
            // Moving bodies cast shadows; everything takes them.
            item.addComponent('render', {
                meshInstances: [new pc.MeshInstance(primitiveMesh(primitive, entry.local.s), lookOf(primitive.material))],
                castShadows: entry.body >= 0, receiveShadows: true
            });
        });
    });
    return result;
}

// A static body at the origin of the world, for joints to the world. It
// collides with nothing.
function worldAnchor(target) {
    if (!target.anchor) {
        const shape = own(new Ammo.btEmptyShape());
        const made = createRigidBody(shape, 0, [0, 0, 0], IDENTITY, CF_STATIC_OBJECT);
        target.anchor = { name: 'world anchor', body: made.body, motion: made.motion, offset: IDENTITY, inverseOffset: IDENTITY };
        dynamicsWorld.addRigidBody(made.body, 0, 0);
    }
    return target.anchor;
}

// A btGeneric6DofSpringConstraint of Bullet for a joint of the description,
// with a limit on each axis. Bullet measures the angles of its frames as
// Euler angles X, Y, Z, with the range of Y within 90 degrees, so the frame
// axis of a joint that turns about one axis becomes X; the axes of the limits
// move with it. A soft limit (with stiffness) leaves its axis free in Bullet,
// and the page pushes back with its spring and damper beyond it, as it does
// for the drives (applyDrives()).
function buildJoint(joint, target, notes) {
    const locked = function (kind, i) {
        return joint.limits.some(function (l) {
            return l.kind === kind && l.axes.indexOf(i) >= 0 && l.min === 0 && l.max === 0 && l.stiffness === undefined;
        });
    };
    const free = [0, 1, 2].filter(function (i) { return !locked('angular', i); });
    const k = free.length === 1 ? free[0] : 0;
    const unit = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    const turn = Q.fromColumns(unit[k], unit[(k + 1) % 3], unit[(k + 2) % 3]);
    const index = function (i) { return (i - k + 3) % 3; };
    // Lower above upper: the axis is free.
    const lower = { linear: [1, 1, 1], angular: [1, 1, 1] };
    const upper = { linear: [-1, -1, -1], angular: [-1, -1, -1] };
    const soft = [];
    const seen = new Set();
    const set = function (kind, i, min, max, limit) {
        const key = kind + i;
        if (seen.has(key)) {
            notes.push(joint.name + ': an axis has two limits; the last one counts.');
        }
        seen.add(key);
        for (let s = soft.length - 1; s >= 0; s--) {
            if (soft[s].kind === kind && soft[s].axis === i) {
                soft.splice(s, 1);
            }
        }
        if (limit.stiffness !== undefined) {
            soft.push({ kind: kind, axis: i, min: min, max: max, stiffness: limit.stiffness, damping: limit.damping });
            lower[kind][index(i)] = 1;
            upper[kind][index(i)] = -1;
            return;
        }
        const reach = kind === 'angular' ? Math.PI : 1e6;
        let low = min === undefined ? -reach : min;
        let high = max === undefined ? reach : max;
        if (kind === 'angular' && index(i) === 1 && (low < -Math.PI / 2 || high > Math.PI / 2)) {
            notes.push(joint.name + ': Bullet limits the middle angular axis of a 6DoF joint to 90 degrees each way.');
            low = Math.max(low, -Math.PI / 2 + 1e-3);
            high = Math.min(high, Math.PI / 2 - 1e-3);
        }
        lower[kind][index(i)] = low;
        upper[kind][index(i)] = high;
    };
    for (const limit of joint.limits) {
        const zero = limit.max === 0 && (limit.min === undefined || limit.min === 0);
        if (limit.axes.length === 1) {
            set(limit.kind, limit.axes[0], limit.min, limit.max, limit);
        } else if (zero) {
            for (const i of limit.axes) {
                set(limit.kind, i, 0, 0, limit);
            }
        } else {
            notes.push(joint.name + ': a ' + limit.axes.length + 'D ' + limit.kind + ' limit is a range on each axis (a box, not a ' +
                (limit.kind === 'linear' ? (limit.axes.length === 3 ? 'sphere' : 'cylinder') : 'cone') + ').');
            const reach = Math.max(Math.abs(limit.min || 0), Math.abs(limit.max === undefined ? 0 : limit.max));
            for (const i of limit.axes) {
                set(limit.kind, i, limit.max === undefined ? undefined : -reach, limit.max === undefined ? undefined : reach, limit);
            }
        }
    }
    // A side without a body is the static body of the piece its frame is
    // on, so that enableCollision false keeps the joint from rubbing on it;
    // without static colliders it is an anchor in the world. (With an anchor
    // for J1, the turret rubbed on the pedestal and swung past a step of
    // 0.2 rad by 1.2%, late, where the model says 3.8%.)
    const side = function (body, pieces, frame) {
        if (body >= 0) {
            return { item: target.bodies[body], frame: frame };
        }
        if (pieces.length) {
            const piece = target.staticOf.get(pieces[0]);
            if (pieces.length > 1 && !joint.enableCollision) {
                notes.push(joint.name + ': its frame is on ' + pieces.length + ' static colliders; it does not collide with ' + piece.entry.name + ' only.');
            }
            return { item: piece, frame: GP.relativePose(piece.entry.local, frame) };
        }
        return { item: worldAnchor(target), frame: frame };
    };
    const a = side(joint.bodyA, joint.staticA, joint.frameA);
    const b = side(joint.bodyB, joint.staticB, joint.frameB);
    // The frames in the space of the Bullet bodies, X along the turning axis.
    const frameA = newTransform(GP.composePose(a.item.inverseOffset, GP.composePose(a.frame, { t: [0, 0, 0], r: turn })));
    const frameB = newTransform(GP.composePose(b.item.inverseOffset, GP.composePose(b.frame, { t: [0, 0, 0], r: turn })));
    const constraint = own(new Ammo.btGeneric6DofSpringConstraint(a.item.body, b.item.body, frameA, frameB, true));
    Ammo.destroy(frameA);
    Ammo.destroy(frameB);
    constraint.setLinearLowerLimit(setVector(scratch.v, lower.linear));
    constraint.setLinearUpperLimit(setVector(scratch.v, upper.linear));
    // Bullet's Euler angles of frame B relative to frame A turn the other
    // way from the angles of the joint space (those of the file): a range
    // [min, max] there is [-max, -min] here. A free axis stays free.
    constraint.setAngularLowerLimit(setVector(scratch.v, [0, 1, 2].map(function (i) { return lower.angular[i] > upper.angular[i] ? 1 : -upper.angular[i]; })));
    constraint.setAngularUpperLimit(setVector(scratch.v, [0, 1, 2].map(function (i) { return lower.angular[i] > upper.angular[i] ? -1 : -lower.angular[i]; })));
    dynamicsWorld.addConstraint(constraint, !joint.enableCollision);
    return { constraint: constraint, soft: soft, axis: k, a: a.item, b: b.item };
}

// ---- Contacts: the materials of the specification ----

// Bullet multiplies the frictions and the restitutions of two bodies. Every
// body asks for the contact-added callback, which puts the values of the
// specification for the two colliders (GP.contactValues) into each new or
// renewed contact point. Bullet has one friction for sticking and sliding: it
// gets the static friction of the specification. The two numbers are fields
// of btManifoldPoint that this build does not bind; findContactLayout() finds
// them by the products of the placeholders before anything is written.
function findContactLayout(point) {
    const f32 = Ammo.HEAPF32;
    const base = point >> 2;
    const product = PLACEHOLDER * PLACEHOLDER;
    const at = function (offset) { return f32[base + offset / 4]; };
    const normal = Ammo.getPointer(Ammo.wrapPointer(point, Ammo.btManifoldPoint).get_m_normalWorldOnB()) - point;
    const distance = Ammo.wrapPointer(point, Ammo.btManifoldPoint).getDistance();
    if (normal !== 64 || at(80) !== Math.fround(distance) || Math.abs(at(84) - product) > 1e-7) {
        return null;
    }
    // Bullet 2.83 and later have the spinning friction (0 here) between the
    // rolling friction and the restitution.
    if (Math.abs(at(96) - product) < 1e-7 && at(88) === 0 && at(92) === 0) {
        return { friction: 84, restitution: 96 };
    }
    if (Math.abs(at(92) - product) < 1e-7 && at(88) === 0) {
        return { friction: 84, restitution: 92 };
    }
    return null;
}

function colliderAt(wrapperPointer) {
    const wrapper = Ammo.wrapPointer(wrapperPointer, Ammo.btCollisionObjectWrapper);
    const entry = world.shapeEntry.get(Ammo.getPointer(wrapper.getCollisionShape()));
    // The triangles of a mesh come as shapes of their own: the collider is
    // that of the body.
    return entry || world.objectEntry.get(Ammo.getPointer(wrapper.getCollisionObject()));
}

function onContactAdded(point, wrapper0, part0, index0, wrapper1, part1, index1) {
    try {
        if (!world || contactError) {
            return 0;
        }
        if (!contactLayout) {
            contactLayout = findContactLayout(point);
            if (!contactLayout) {
                contactError = new Error('The contact points of this build of Ammo are not laid out as the sample expects.');
                return 0;
            }
        }
        const a = colliderAt(wrapper0);
        const b = colliderAt(wrapper1);
        if (!a || !b) {
            return 0;
        }
        const key = (a.trigger ? 't' : 'c') + a.index + ':' + (b.trigger ? 't' : 'c') + b.index;
        let values = world.pairs.get(key);
        if (!values) {
            const c = GP.contactValues(Object.assign({}, DEFAULT_MATERIAL, materialOf(a)), Object.assign({}, DEFAULT_MATERIAL, materialOf(b)));
            values = { friction: c.staticFriction, restitution: c.restitution, a: a.name, b: b.name };
            world.pairs.set(key, values);
        }
        Ammo.HEAPF32[(point + contactLayout.friction) >> 2] = values.friction;
        Ammo.HEAPF32[(point + contactLayout.restitution) >> 2] = values.restitution;
    } catch (error) {
        contactError = error;
    }
    return 0;
}

// ---- Drives ----

function nodePose(item) {
    const transform = item.body.getWorldTransform();
    const o = transform.getOrigin();
    const r = transform.getRotation();
    return GP.composePose({ t: [o.x(), o.y(), o.z()], r: [r.x(), r.y(), r.z(), r.w()] }, item.inverseOffset);
}

function bodyPoses() {
    return world.bodies.map(nodePose);
}

function bodyVelocities() {
    return world.bodies.map(function (b) {
        const v = b.body.getLinearVelocity(), w = b.body.getAngularVelocity();
        return { linear: [v.x(), v.y(), v.z()], angular: [w.x(), w.y(), w.z()] };
    });
}

// A force along or a torque about `axis` (world) on the two bodies of a
// joint for one step, as impulses: on the connected body along (or about) the
// axis at its frame, and the opposite on the body of the joint frame.
function pushJoint(joint, angular, axis, force, dt, frames, poses) {
    const impulse = V.scale(axis, force * dt);
    const a = joint.bodyA < 0 ? null : world.bodies[joint.bodyA];
    const b = joint.bodyB < 0 ? null : world.bodies[joint.bodyB];
    const apply = function (item, body, sign, point) {
        if (!item || item.kinematic) {
            return;
        }
        setVector(scratch.v, V.scale(impulse, sign));
        if (angular) {
            item.body.applyTorqueImpulse(scratch.v);
        } else {
            const centre = V.add(poses[body].t, Q.rotate(poses[body].r, world.massProps[body].centerOfMass));
            item.body.applyImpulse(scratch.v, setVector(scratch.w, V.sub(point, centre)));
        }
    };
    apply(b, joint.bodyB, 1, frames.b.t);
    apply(a, joint.bodyA, -1, frames.a.t);
}

// The force of every drive from the state before the step, applied as
// impulses for the step; then the springs of the soft limits beyond them.
function applyDrives(dt) {
    const poses = bodyPoses();
    const velocities = bodyVelocities();
    description.joints.forEach(function (joint, j) {
        const positions = JS.positions(joint, poses);
        const rates = JS.rates(joint, poses, world.massProps, velocities);
        const frames = JS.frames(joint, poses);
        const axes = JS.axes(frames.a);
        const forces = [];
        for (const drive of joint.drives) {
            const angular = drive.type === 'angular';
            const position = angular ? positions.angular[drive.axis] : positions.linear[drive.axis];
            const rate = angular ? rates.angular[drive.axis] : rates.linear[drive.axis];
            const mass = drive.mode === 'acceleration' ? JS.effectiveMass(joint, drive, poses, world.massProps) : 1;
            const out = JS.driveForce(drive, position, rate, mass);
            out.position = position;
            out.rate = rate;
            out.mass = mass;
            forces.push(out);
            pushJoint(joint, angular, axes[drive.axis], out.force, dt, frames, poses);
        }
        const springs = [];
        for (const limit of world.joints[j].soft) {
            const angular = limit.kind === 'angular';
            const position = angular ? positions.angular[limit.axis] : positions.linear[limit.axis];
            const rate = angular ? rates.angular[limit.axis] : rates.linear[limit.axis];
            let force = 0;
            if (limit.max !== undefined && position > limit.max) {
                force = -limit.stiffness * (position - limit.max) - limit.damping * rate;
            } else if (limit.min !== undefined && position < limit.min) {
                force = limit.stiffness * (limit.min - position) - limit.damping * rate;
            }
            springs.push(force);
            if (force !== 0) {
                pushJoint(joint, angular, axes[limit.axis], force, dt, frames, poses);
            }
        }
        world.jointState[j] = { positions: positions, rates: rates, forces: forces, springs: springs };
    });
}

// A kinematic body moves by its velocity: Bullet takes the velocity of a
// kinematic body from where it is put before a step, so it is put one step
// ahead. A trigger on a moving body is put where the body is.
function moveKinematic(dt) {
    for (const item of world.bodies) {
        if (!item.kinematic) {
            continue;
        }
        const pose = item.kinematicPose;
        pose.t = V.add(pose.t, V.scale(item.linearVelocity, dt));
        const w = V.length(item.angularVelocity);
        if (w > 0) {
            pose.r = Q.normalize(Q.multiply(Q.axisAngle(V.scale(item.angularVelocity, 1 / w), w * dt), pose.r));
        }
        setTransform(scratch.t, GP.composePose(pose, item.offset));
        item.motion.setWorldTransform(scratch.t);
    }
    for (const item of world.triggers) {
        if (item.follows !== undefined) {
            const host = world.bodies[item.follows];
            setTransform(scratch.t, GP.composePose(GP.composePose(nodePose(host), item.entry.local), item.offset));
            item.motion.setWorldTransform(scratch.t);
            item.body.setWorldTransform(scratch.t);
        }
    }
}

// The bodies in each trigger after a step, from the contact manifolds of
// Bullet: a body is inside while one of its contact points with the trigger
// lies within it.
function updateTriggers() {
    const now = new Map();
    const dispatcher = dynamicsWorld.getDispatcher();
    const count = dispatcher.getNumManifolds();
    for (let i = 0; i < count; i++) {
        const manifold = dispatcher.getManifoldByIndexInternal(i);
        const p0 = Ammo.getPointer(manifold.getBody0());
        const p1 = Ammo.getPointer(manifold.getBody1());
        const t0 = world.triggerOf.get(p0);
        const t1 = world.triggerOf.get(p1);
        if (t0 === undefined && t1 === undefined) {
            continue;
        }
        let touching = false;
        for (let c = 0; c < manifold.getNumContacts() && !touching; c++) {
            touching = manifold.getContactPoint(c).getDistance() < 0;
        }
        if (!touching) {
            continue;
        }
        const trigger = t0 !== undefined ? t0 : t1;
        const other = t0 !== undefined ? p1 : p0;
        const body = world.bodyOf.has(other) ? world.bodyOf.get(other) : -1;
        if (!now.has(trigger)) {
            now.set(trigger, new Set());
        }
        now.get(trigger).add(body);
    }
    const triggers = new Set(Array.from(now.keys()).concat(Array.from(world.overlap.keys())));
    for (const trigger of triggers) {
        const before = world.overlap.get(trigger) || new Set();
        const after = now.get(trigger) || new Set();
        for (const body of after) {
            if (!before.has(body)) {
                onTrigger('TRIGGER_ENTERED', trigger, body);
            }
        }
        for (const body of before) {
            if (!after.has(body)) {
                onTrigger('TRIGGER_EXITED', trigger, body);
            }
        }
    }
    world.overlap = now;
}

function onTrigger(type, trigger, body) {
    stats.events.push({ type: type, trigger: trigger, body: body, time: physicsTicks * TIME_STEP });
    const inside = stats.inside.get(trigger) || new Set();
    if (type === 'TRIGGER_ENTERED') {
        inside.add(body);
    } else {
        inside.delete(body);
    }
    stats.inside.set(trigger, inside);
}

// The mass and the moments of inertia that Ammo has for a body, measured:
// an impulse through the centre of mass and torque impulses about the
// principal axes of the file change the velocities by impulse / mass and
// torque / moment, read back at once and then undone. Nothing steps between.
function measuredMassProps(i) {
    const item = world.bodies[i];
    const props = world.massProps[i];
    const body = item.body;
    const v0 = bodyVelocities()[i];
    const pose = bodyPoses()[i];
    const impulse = isFinite(props.mass) ? props.mass : 1;
    body.applyCentralImpulse(setVector(scratch.v, [impulse, 0, 0]));
    const mass = impulse / (body.getLinearVelocity().x() - v0.linear[0]);
    body.setLinearVelocity(setVector(scratch.v, v0.linear));
    const frame = Q.multiply(pose.r, props.inertiaOrientation);
    const inertia = [0, 1, 2].map(function (k) {
        const axis = Q.rotate(frame, [[1, 0, 0], [0, 1, 0], [0, 0, 1]][k]);
        const torque = isFinite(props.inertia[k]) ? props.inertia[k] : 1;
        body.applyTorqueImpulse(setVector(scratch.v, V.scale(axis, torque)));
        const w = body.getAngularVelocity();
        const change = V.dot(axis, V.sub([w.x(), w.y(), w.z()], v0.angular));
        body.setAngularVelocity(setVector(scratch.v, v0.angular));
        return torque / change;
    });
    return { mass: mass, inertia: inertia };
}

// ---- The arm program ----

function armJoint(i) {
    return description.joints[arm.joints[i]];
}

// The gravity torque about joint i on the bodies beyond it (and the block
// while it is carried), over the stiffness of its drive: how far the drive
// spring gives.
function gravitySag(i, poses) {
    const joint = armJoint(i);
    const drive = joint.drives[0];
    const bodies = JS.distalBodies(description.joints, arm.joints[i]);
    if (command.carry && stats.block >= 0) {
        bodies.push(stats.block);
    }
    const axis = JS.driveAxis(joint, drive, poses);
    const torque = JS.gravityTorque(bodies, poses, world.massProps, axis.point, axis.axis, [0, -G, 0]);
    return { torque: torque, sag: torque / drive.stiffness };
}

function freshCommand() {
    return { q: manual.q.slice(), qd: [0, 0, 0, 0], grip: manual.grip, comp: manual.comp, carry: false, move: null, tcp: null, offsets: [0, 0, 0, 0] };
}

// Starts a smooth move of the drive targets.
function startMove(step) {
    const from = command.q.slice();
    let to = step.q ? step.q.slice() : null;
    let line = null;
    if (step.tcp) {
        if (step.line) {
            line = { from: K.forward(arm, from).tcp, to: step.tcp.slice() };
        }
        to = K.inverse(arm, step.tcp, P.DOWN);
        if (!to) {
            task.fail('The arm cannot reach ' + step.tcp.map(function (v) { return v.toFixed(3); }).join(', '));
            return;
        }
    }
    command.move = { from: from, to: to, line: line, seconds: step.seconds, elapsed: 0 };
}

function lerp(a, b, s) {
    return a.map(function (v, i) { return v + (b[i] - v) * s; });
}

// The drive targets for this step: the move, then gravity compensation.
function updateTargets(dt, poses) {
    const move = command.move;
    if (move) {
        move.elapsed += dt;
        const s = K.smooth(move.elapsed / move.seconds);
        if (move.line) {
            const p = lerp(move.line.from, move.line.to, s.value);
            const next = lerp(move.line.from, move.line.to, K.smooth((move.elapsed + dt) / move.seconds).value);
            const q = K.inverse(arm, p, P.DOWN);
            const qn = K.inverse(arm, next, P.DOWN);
            if (q && qn) {
                command.q = q;
                command.qd = q.map(function (v, i) { return (qn[i] - v) / dt; });
            }
            command.tcp = move.line.to;
        } else {
            command.q = lerp(move.from, move.to, s.value);
            command.qd = move.from.map(function (v, i) { return (move.to[i] - v) * s.rate / move.seconds; });
            command.tcp = null;
        }
        if (move.elapsed >= move.seconds - 1e-9) {
            command.q = move.to.slice();
            command.qd = [0, 0, 0, 0];
            command.move = null;
        }
    }
    for (let i = 0; i < 4; i++) {
        const drive = armJoint(i).drives[0];
        command.offsets[i] = command.comp ? -gravitySag(i, poses).sag : 0;
        drive.positionTarget = command.q[i] + command.offsets[i];
        drive.velocityTarget = command.qd[i];
    }
    for (const index of arm.fingers) {
        const drive = description.joints[index].drives[0];
        drive.positionTarget = typeof command.grip === 'number' ? command.grip : command.grip ? arm.fingerTravel : 0;
        drive.velocityTarget = 0;
    }
}

// How far each finger closes before it touches the block, from the file:
// the gap between the finger pads when open, less the width of the block
// across its flats (along Z of its mesh, the axis of the grip).
function gripContact() {
    const pads = arm.fingers.map(function (index) {
        const body = description.bodies[description.joints[index].bodyB];
        const collider = description.colliders[body.colliders[0]];
        return { centre: GP.composePose(body.pose, collider.local).t, thickness: collider.shape.size[2] };
    });
    const gap = V.length(V.sub(pads[0].centre, pads[1].centre)) - (pads[0].thickness + pads[1].thickness) / 2;
    return (gap - blockExtent(2)) / 2;
}

function pickProgram() {
    const block = description.bodies[stats.block];
    const tray = description.triggers[0];
    return P.pick(block.pose.t, tray.local.t, blockExtent(1));
}

// The size of the block mesh along one of its axes.
function blockExtent(axis) {
    const mesh = description.meshes[description.meshNodes.find(function (m) { return m.body === stats.block; }).mesh];
    let low = Infinity, high = -Infinity;
    for (const p of mesh.primitives) {
        for (let i = axis; i < p.positions.length; i += 3) {
            low = Math.min(low, p.positions[i]);
            high = Math.max(high, p.positions[i]);
        }
    }
    return high - low;
}

function freshStats() {
    const named = function (name) { return description.bodies.findIndex(function (b) { return b.name === name; }); };
    const balls = description.bodies.filter(function (b) { return /ball/.test(b.name); }).map(function (b) {
        const collider = description.colliders[b.colliders[0]];
        const material = collider.material === undefined ? DEFAULT_MATERIAL : description.physicsMaterials[collider.material];
        return { body: b.index, name: b.name, restitution: material.restitution, filtered: collider.filter !== undefined && description.filters[collider.filter].notCollideWith !== null,
            radius: collider.shape.radius, start: b.pose.t[1], vy: 0, falling: false, impacts: 0, apex: null, lowest: Infinity };
    });
    return {
        marks: {}, results: [], block: named('block'), balls: balls, events: [], inside: new Map(),
        j1: [], peakForce: [0, 0, 0, 0], saturated: [0, 0, 0, 0], start: null
    };
}

function result(line) {
    stats.results.push(line);
}

function snapshot() {
    const poses = bodyPoses();
    const angles = arm.joints.map(function (j) { return world.jointState[j] ? world.jointState[j].positions.angular[description.joints[j].drives[0].axis] : 0; });
    const fingers = arm.fingers.map(function (j) { return world.jointState[j] ? world.jointState[j].positions.linear[2] : 0; });
    const fingerForces = arm.fingers.map(function (j) { return world.jointState[j] ? world.jointState[j].forces[0] : null; });
    const hand = description.joints[arm.joints[3]].bodyB;
    return {
        seconds: task.seconds, time: physicsTicks * TIME_STEP, poses: poses, angles: angles, wanted: command.q.slice(), offsets: command.offsets.slice(),
        fingers: fingers, fingerForces: fingerForces,
        blockInHand: stats.block >= 0 ? GP.relativePose(poses[hand], poses[stats.block]) : null,
        forces: arm.joints.map(function (j) { return world.jointState[j] ? world.jointState[j].forces[0].force : 0; })
    };
}

function beginStep(step) {
    if (step.op === 'move') {
        startMove(step);
    } else if (step.op === 'step') {
        command.move = null;
        command.q[step.joint] = step.angle;
        command.qd = [0, 0, 0, 0];
        stats.stepStart = { tick: physicsTicks, joint: step.joint, from: snapshot().angles[step.joint], target: step.angle };
        stats.j1 = [];
    } else if (step.op === 'grip') {
        command.grip = step.closed && step.squeeze !== undefined ? gripContact() + step.squeeze : step.closed;
    } else if (step.op === 'comp') {
        command.comp = step.on;
    } else if (step.op === 'carry') {
        command.carry = step.on;
    } else if (step.op === 'check') {
        const problem = CHECKS[step.what]();
        if (problem) {
            task.fail(problem);
        }
    }
}

function stepTrouble() {
    return '';
}

function markStep(step) {
    stats.marks[step.name] = snapshot();
    if (step.name === 'small' || step.name === 'big') {
        stats.marks[step.name].response = stats.j1.slice();
        stats.marks[step.name].start = stats.stepStart;
    }
}

function programEnded(state) {
    if (autoDemo) {
        runs[state === 'DONE' ? 'done' : 'failed']++;
    }
}

// The balls and the trigger are watched from the start of the scene; the
// rest is measured from the start of the program.
function runProgram() {
    const before = stats;
    stats = freshStats();
    stats.balls = before.balls;
    stats.events = before.events;
    stats.inside = before.inside;
    const q = command.q.slice();
    command = freshCommand();
    command.q = q;
    task.run(scenarioSettings().program());
}

// ---- Checks of the stages: each returns '' or what is wrong ----

// One degree of freedom with a drive: inertia I, from angle theta0 at rest
// to `target`, the angle before each of `ticks` steps of the sample, as
// Bullet integrates (velocity first, then position).
function driveModel(drive, inertia, theta0, target, ticks) {
    let theta = theta0, omega = 0;
    const out = [];
    for (let n = 0; n < ticks; n++) {
        out.push(theta);
        const tau = Math.max(-drive.maxForce, Math.min(drive.maxForce, drive.stiffness * (target - theta) - drive.damping * omega));
        omega += tau / inertia * TIME_STEP;
        theta += omega * TIME_STEP;
    }
    return out;
}

function responseFacts(series, from, target) {
    let peak = -Infinity, peakIndex = 0;
    series.forEach(function (v, i) {
        if ((v - from) * Math.sign(target - from) > peak) {
            peak = (v - from) * Math.sign(target - from);
            peakIndex = i;
        }
    });
    const span = Math.abs(target - from);
    return { overshoot: (peak - span) / span, peakTime: (peakIndex + 1) * TIME_STEP };
}

const CHECKS = {
    file: function () {
        const problems = [];
        const counts = [description.bodies.length, description.colliders.length, description.triggers.length, description.joints.length];
        result('Built ' + counts[0] + ' bodies, ' + counts[1] + ' colliders, ' + counts[2] + ' trigger and ' + counts[3] + ' joints; ' +
            world.statics.length + ' static colliders are bodies of their own.');
        let worstMass = 0, worstInertia = 0;
        const measured = description.bodies.map(function (desc, i) {
            return world.bodies[i].kinematic ? null : measuredMassProps(i);
        });
        stats.massProps = measured;
        description.bodies.forEach(function (desc, i) {
            const ammo = measured[i];
            if (!ammo) {
                return;
            }
            if (desc.mass !== undefined && isFinite(desc.mass)) {
                worstMass = Math.max(worstMass, Math.abs(ammo.mass - desc.mass) / desc.mass);
            }
            if (desc.inertiaDiagonal) {
                ammo.inertia.forEach(function (v, k) {
                    worstInertia = Math.max(worstInertia, Math.abs(v - desc.inertiaDiagonal[k]) / desc.inertiaDiagonal[k]);
                });
            }
        });
        result('Mass and inertia in Ammo.js against the file, measured by impulses: largest difference ' + (worstMass * 100).toExponential(1) + '% and ' + (worstInertia * 100).toExponential(1) + '%.');
        if (worstMass > 1e-5 || worstInertia > 1e-5) {
            problems.push('Mass properties in Ammo.js differ from the file');
        }
        // The block has no mass in the file: the page takes 1000 kg/m3 times
        // the volume of its hull. Its mesh is closed and convex, so the hull
        // is the mesh, and its volume follows from the triangles.
        if (stats.block >= 0) {
            const mesh = description.meshes[description.colliders[description.bodies[stats.block].colliders[0]].mesh];
            let volume = 0;
            for (const p of mesh.primitives) {
                const v = p.positions, t = p.triangles;
                for (let i = 0; i < t.length; i += 3) {
                    const a = [v[3 * t[i]], v[3 * t[i] + 1], v[3 * t[i] + 2]], b = [v[3 * t[i + 1]], v[3 * t[i + 1] + 1], v[3 * t[i + 1] + 2]], c = [v[3 * t[i + 2]], v[3 * t[i + 2] + 1], v[3 * t[i + 2] + 2]];
                    volume += GP.V.dot(a, GP.V.cross(b, c)) / 6;
                }
            }
            const mass = measured[stats.block].mass;
            result('Block without mass in the file: Ammo.js has ' + (mass * 1000).toFixed(2) + ' g (the volume of its hull); 1000 kg/m3 times the volume of its mesh is ' + (volume * 1e6).toFixed(2) + ' g.');
            if (Math.abs(mass - 1000 * volume) / (1000 * volume) > 0.01) {
                problems.push('The block mass is not that of its volume');
            }
        }
        // The balls have a mass but no inertia: that of a sphere, 2/5 m r^2.
        const ball = stats.balls[0];
        if (ball) {
            const props = measured[ball.body];
            const expected = 0.4 * props.mass * ball.radius * ball.radius;
            result('Ball with a mass but no inertia: ' + props.inertia[0].toExponential(3) + ' kg m2; 2/5 m r2 = ' + expected.toExponential(3) + '.');
            if (Math.abs(props.inertia[0] - expected) / expected > 1e-4) {
                problems.push('The inertia of a ball is not that of a sphere');
            }
        }
        return problems.join('; ');
    },
    drive: function () {
        const problems = [];
        const drive = armJoint(0).drives[0];
        for (const name of ['small', 'big']) {
            const mark = stats.marks[name];
            const start = mark.start;
            const response = mark.response.map(function (entry) { return entry[1]; });
            const model = driveModel(drive, start.inertia, start.from, start.target, response.length);
            const measured = responseFacts(response, start.from, start.target);
            const theory = responseFacts(model, start.from, start.target);
            let rms = 0;
            response.forEach(function (v, i) { rms += (v - model[i]) * (v - model[i]); });
            rms = Math.sqrt(rms / response.length);
            const saturated = mark.response.filter(function (entry) { return entry[3]; }).length * TIME_STEP;
            const modelSaturated = (function () {
                let theta = start.from, omega = 0, count = 0;
                for (let n = 0; n < response.length; n++) {
                    const wanted = drive.stiffness * (start.target - theta) - drive.damping * omega;
                    if (Math.abs(wanted) > drive.maxForce) count++;
                    const tau = Math.max(-drive.maxForce, Math.min(drive.maxForce, wanted));
                    omega += tau / start.inertia * TIME_STEP;
                    theta += omega * TIME_STEP;
                }
                return count * TIME_STEP;
            })();
            mark.facts = { measured: measured, theory: theory, rms: rms, saturated: saturated, modelSaturated: modelSaturated, inertia: start.inertia };
            result((name === 'small' ? 'Step of 0.2 rad' : 'Step of 1.2 rad') + ': overshoot ' + (measured.overshoot * 100).toFixed(1) + '% at ' + measured.peakTime.toFixed(3) +
                ' s; model ' + (theory.overshoot * 100).toFixed(1) + '% at ' + theory.peakTime.toFixed(3) + ' s; RMS gap ' + (rms / DEG).toFixed(2) + ' deg' +
                (name === 'big' ? '; at maxForce ' + saturated.toFixed(3) + ' s (model ' + modelSaturated.toFixed(3) + ' s)' : '') + '.');
            // Ammo.js keeps the energy of the chain, so the arm swings past
            // as the model says. On the big step the arm turns at 15 rad/s,
            // and J2 and J3 give way on their springs to the centrifugal
            // load: the arm reaches out a little and swings past by up to
            // 1 point more (0.2 point with drives 10 times as stiff).
            const slack = name === 'small' ? 0.003 : 0.01;
            if (measured.overshoot <= 0 || measured.overshoot > theory.overshoot + slack || Math.abs(measured.peakTime - theory.peakTime) > 0.1 * theory.peakTime ||
                rms > 0.01 * Math.abs(start.target - start.from) + 0.002) {
                problems.push('The ' + name + ' step does not follow the model');
            }
        }
        result('Inertia about J1 from the mass properties: ' + stats.marks.small.start.inertia.toFixed(4) + ' kg m2.');
        return problems.join('; ');
    },
    gravity: function () {
        const problems = [];
        const droop = stats.marks.droop;
        const held = stats.marks.held;
        for (const i of [1, 2]) {
            const sag = gravitySag(i, droop.poses);
            const measured = droop.angles[i] - droop.wanted[i];
            result(K.JOINTS[i] + ': sags ' + (measured / DEG).toFixed(3) + ' deg; gravity torque ' + sag.torque.toFixed(3) + ' N m / ' +
                armJoint(i).drives[0].stiffness + ' N m/rad = ' + (sag.sag / DEG).toFixed(3) + ' deg. Compensated: ' + ((held.angles[i] - held.wanted[i]) / DEG).toFixed(3) + ' deg.');
            if (Math.abs(measured - sag.sag) > 0.05 * Math.abs(sag.sag) + 0.0005) {
                problems.push(K.JOINTS[i] + ' does not sag by torque / stiffness');
            }
            if (Math.abs(held.angles[i] - held.wanted[i]) > 0.1 * Math.abs(sag.sag) + 0.0005) {
                problems.push(K.JOINTS[i] + ' is not at its pose with compensation');
            }
        }
        const tipNow = K.forward(arm, droop.angles).tcp, tipWanted = K.forward(arm, droop.wanted).tcp;
        const tipHeld = K.forward(arm, held.angles).tcp;
        result('Grasp point: ' + (GP.V.length(GP.V.sub(tipNow, tipWanted)) * 1000).toFixed(1) + ' mm low without compensation, ' +
            (GP.V.length(GP.V.sub(tipHeld, tipWanted)) * 1000).toFixed(1) + ' mm with it.');
        return problems.join('; ');
    },
    limits: function () {
        const problems = [];
        const elbow = stats.marks.elbow;
        const elbowLimit = arm.limits[2][1];
        result('Elbow driven to ' + P.ELBOW_PAST.toFixed(1) + ' rad: stops at ' + elbow.angles[2].toFixed(4) + ' rad, limit ' + elbowLimit.toFixed(1) +
            ' rad; the drive pushes with ' + Math.abs(elbow.forces[2]).toFixed(1) + ' N m (maxForce ' + armJoint(2).drives[0].maxForce + ').');
        if (Math.abs(elbow.angles[2] - elbowLimit) > 0.01) {
            problems.push('The elbow did not stop at its limit');
        }
        const wrist = stats.marks.wrist;
        const joint = armJoint(3);
        const soft = joint.limits.find(function (l) { return l.kind === 'angular' && l.axes.length === 1; });
        const kd = joint.drives[0].stiffness;
        const expected = (kd * P.WRIST_PAST + soft.stiffness * soft.max) / (kd + soft.stiffness);
        result('Wrist driven to ' + P.WRIST_PAST.toFixed(1) + ' rad past its soft limit of ' + soft.max.toFixed(1) + ' rad: stops at ' + wrist.angles[3].toFixed(3) +
            ' rad; drive spring ' + kd + ' and limit spring ' + soft.stiffness + ' N m/rad balance at ' + expected.toFixed(3) + ' rad.');
        if (Math.abs(wrist.angles[3] - expected) > 0.02) {
            problems.push('The wrist did not stop where the springs balance');
        }
        return problems.join('; ');
    },
    grasp: function () {
        const now = snapshot();
        const travel = arm.fingerTravel;
        const forces = now.fingerForces.map(function (f) { return f ? f.force : 0; });
        const finger = description.joints[arm.fingers[0]];
        const drive = finger.drives[0];
        const max = drive.maxForce;
        const contact = gripContact();
        const squeeze = command.grip - contact;
        const mass = JS.effectiveMass(finger, drive, now.poses, world.massProps);
        const spring = mass * drive.stiffness * squeeze;
        result('Fingers closed by ' + now.fingers.map(function (v) { return (v * 1000).toFixed(1); }).join(' and ') + ' mm of ' + (travel * 1000).toFixed(0) +
            ' mm; the file puts the block ' + (contact * 1000).toFixed(1) + ' mm in.');
        result('They press ' + forces.map(function (v) { return v.toFixed(2); }).join(' and ') + ' N: acceleration mode, effective mass ' + mass.toFixed(4) + ' kg x ' +
            drive.stiffness + ' 1/s2 x ' + (squeeze * 1000).toFixed(1) + ' mm = ' + spring.toFixed(2) + ' N, under the maxForce of ' + max + ' N.');
        if (now.fingers.some(function (v) { return Math.abs(v - contact) > 0.001; })) {
            return 'A finger did not stop at the block';
        }
        if (forces.some(function (v) { return Math.abs(v - spring) > 0.05 * spring || v >= max; })) {
            return 'A finger does not press with its drive spring';
        }
        const pads = GP.contactValues(description.physicsMaterials[description.colliders[description.bodies[finger.bodyB].colliders[0]].material],
            description.physicsMaterials[description.colliders[description.bodies[stats.block].colliders[0]].material]);
        const weight = world.massProps[stats.block].mass * G;
        const hold = pads.staticFriction * (forces[0] + forces[1]);
        result('Friction ' + pads.staticFriction.toFixed(2) + ' (average of the two materials): the fingers can hold ' + hold.toFixed(2) +
            ' N; the block weighs ' + weight.toFixed(2) + ' N.');
        if (hold < 2 * weight) {
            return 'The fingers cannot hold the block';
        }
        return '';
    },
    placed: function () {
        const problems = [];
        const carried = stats.marks.carried;
        const grasped = stats.marks.grasped;
        const slip = GP.V.length(GP.V.sub(carried.blockInHand.t, grasped.blockInHand.t));
        result('The block moved ' + (slip * 1000).toFixed(2) + ' mm in the hand while it was carried.');
        const blockEvents = stats.events.filter(function (e) { return e.body === stats.block; });
        const others = stats.events.filter(function (e) { return e.body !== stats.block; });
        result('Trigger events: ' + blockEvents.map(function (e) { return e.type.replace('TRIGGER_', '').toLowerCase() + ' at ' + e.time.toFixed(2) + ' s'; }).join(', ') +
            ' for the block; ' + others.length + ' for other bodies.');
        if (slip > 0.003) {
            problems.push('The block slipped in the hand');
        }
        if (!blockEvents.length || blockEvents[blockEvents.length - 1].type !== 'TRIGGER_ENTERED') {
            problems.push('The trigger did not see the block arrive');
        }
        if (others.length) {
            problems.push('The trigger saw a body that its filter excludes');
        }
        const zone = description.triggers[0];
        const local = GP.relativePose(zone.local, bodyPoses()[stats.block]).t;
        result('The block rests ' + (Math.hypot(local[0], local[2]) * 1000).toFixed(1) + ' mm from the middle of the tray.');
        if (Math.abs(local[0]) > zone.shape.size[0] / 2 || Math.abs(local[2]) > zone.shape.size[2] / 2) {
            problems.push('The block is not in the tray');
        }
        return problems.join('; ');
    },
    bounce: function () {
        const problems = [];
        const plate = description.colliders.find(function (c) { return c.name === 'bounce plate'; });
        const plateMaterial = description.physicsMaterials[plate.material];
        const plateTop = plate.local.t[1] + plate.shape.size[1] / 2;
        for (const ball of stats.balls) {
            const drop = ball.start - ball.radius - plateTop;
            if (ball.filtered) {
                const y = bodyPoses()[ball.body].t[1];
                result(ball.name + ': filtered out of the plate, it fell through and lies on the floor at ' + (y * 1000).toFixed(1) + ' mm.');
                if (Math.abs(y - ball.radius) > 0.002) {
                    problems.push('The probe ball did not fall through the plate');
                }
                continue;
            }
            const ballMaterial = { restitution: ball.restitution, restitutionCombine: description.physicsMaterials[description.colliders[description.bodies[ball.body].colliders[0]].material].restitutionCombine };
            const e = GP.contactValues(Object.assign({}, DEFAULT_MATERIAL, plateMaterial), Object.assign({}, DEFAULT_MATERIAL, ballMaterial)).restitution;
            const ratio = ball.apex === null ? 0 : (ball.apex - ball.radius - plateTop) / drop;
            ball.ratio = ratio;
            ball.expected = e * e;
            result(ball.name + ': bounced to ' + (ratio * 100).toFixed(1) + '% of its drop; e = ' + e.toFixed(2) + ' gives e squared = ' + (e * e * 100).toFixed(1) + '%.');
            if (Math.abs(ratio - e * e) > 0.03) {
                problems.push(ball.name + ' did not bounce to e squared');
            }
        }
        return problems.join('; ');
    }
};

// ---- Each step ----

function measure() {
    const now = physicsTicks * TIME_STEP;
    if (stats.stepStart && stats.stepStart.inertia === undefined) {
        const poses = bodyPoses();
        const joint = armJoint(stats.stepStart.joint);
        const axis = JS.driveAxis(joint, joint.drives[0], poses);
        stats.stepStart.inertia = JS.inertiaAbout(JS.distalBodies(description.joints, arm.joints[stats.stepStart.joint]), poses, world.massProps, axis.point, axis.axis);
    }
    if (arm && world.jointState[arm.joints[0]]) {
        const state = world.jointState[arm.joints[0]];
        const f = state.forces[0];
        stats.j1.push([now, f.position, f.force, f.saturated]);
        if (stats.j1.length > 4000) {
            stats.j1.shift();
        }
    }
    const poses = bodyPoses();
    const velocities = bodyVelocities();
    for (const ball of stats.balls) {
        const vy = velocities[ball.body].linear[1];
        const y = poses[ball.body].t[1];
        ball.lowest = Math.min(ball.lowest, y);
        // An impact is falling first and rising later.
        if (vy < -0.05) {
            ball.falling = true;
        } else if (vy > 0.05 && ball.falling) {
            ball.falling = false;
            ball.impacts++;
        }
        if (ball.impacts === 1 && ball.vy > 0 && vy <= 0 && ball.apex === null) {
            ball.apex = y;
        }
        ball.vy = vy;
    }
}

// One step of the drives and the program, before each step of Ammo.
function control(dt) {
    if (arm) {
        if (autoDemo && task.state === 'IDLE' && physicsTicks * TIME_STEP >= DEMO_START_SECONDS) {
            runProgram();
        }
        task.update(dt);
        updateTargets(dt, bodyPoses());
    }
    applyDrives(dt);
    if (arm) {
        measure();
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

// One step of 1/960 s: the drives and the program, then the step of Bullet.
function tick() {
    control(TIME_STEP);
    moveKinematic(TIME_STEP);
    app.systems.rigidbody.step(TIME_STEP);
    if (contactError) {
        const error = contactError;
        contactError = null;
        loop.stop();
        throw error;
    }
    updateTriggers();
}

function stepPhysics() {
    if (!paused) {
        tick();
    }
}

// The entities take the poses of the bodies as the last step left them.
function syncEntities() {
    for (const item of world.bodies) {
        const pose = nodePose(item);
        item.entity.setLocalPosition(pose.t[0], pose.t[1], pose.t[2]);
        item.entity.setLocalRotation(pose.r[0], pose.r[1], pose.r[2], pose.r[3]);
    }
    for (const item of world.triggers) {
        if (item.follows !== undefined) {
            const pose = nodePose(item);
            item.entity.setLocalPosition(pose.t[0], pose.t[1], pose.t[2]);
            item.entity.setLocalRotation(pose.r[0], pose.r[1], pose.r[2], pose.r[3]);
        }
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

function createWorld() {
    worldRoot = new pc.Entity('world');
    app.root.addChild(worldRoot);
    app.systems.rigidbody.gravity.set(0, -G, 0);
    world = buildWorld();
    try {
        arm = K.create(description);
    } catch (error) {
        arm = null;
    }
    stats = freshStats();
    command = freshCommand();
    display = createDisplay();
    task = new ArmTask({ begin: beginStep, finish: function () {}, trouble: stepTrouble, mark: markStep, ended: programEnded });
    syncEntities();
}

// What is drawn besides the file: where the program wants the grasp point,
// and the trigger, green while a part is inside. Neither is a body.
function createDisplay() {
    const result = {};
    result.target = new pc.Entity('tcp-target');
    result.target.addComponent('render', { type: 'sphere', material: materials.target, castShadows: false, receiveShadows: false, layers: [overlayLayer.id] });
    result.target.setLocalScale(0.016, 0.016, 0.016);
    result.target.enabled = false;
    worldRoot.addChild(result.target);
    result.zones = world.triggers.filter(function (t) { return t.entry.shape && t.entry.shape.type === 'box'; }).map(function (t) {
        const size = t.entry.shape.size;
        const look = new pc.StandardMaterial();
        look.diffuse = new pc.Color(0.58, 0.64, 0.72);
        look.opacity = 0.25;
        look.blendType = pc.BLEND_NORMAL;
        look.depthWrite = false;
        look.update();
        world.looks.set('trigger-' + t.entry.index, look);
        const box = new pc.Entity('trigger-' + t.entry.name);
        box.addComponent('render', { type: 'box', material: look, castShadows: false, receiveShadows: false });
        box.setLocalScale(size[0], size[1], size[2]);
        t.entity.addChild(box);
        return { entity: box, look: look, trigger: GP.triggerOwner(description, t.entry.index), full: false };
    });
    return result;
}

function updateDisplay() {
    display.target.enabled = Boolean(command.tcp) && task.busy;
    if (command.tcp) {
        display.target.setPosition(command.tcp[0], command.tcp[1], command.tcp[2]);
    }
    for (const zone of display.zones) {
        const inside = stats.inside.get(zone.trigger);
        const full = Boolean(inside && inside.size > 0);
        if (full !== zone.full) {
            zone.full = full;
            zone.look.diffuse = full ? new pc.Color(0.09, 0.64, 0.29) : new pc.Color(0.58, 0.64, 0.72);
            zone.look.opacity = full ? 0.4 : 0.25;
            zone.look.update();
        }
    }
}

function fixed(value, digits) {
    const d = digits === undefined ? 1 : digits;
    return (Math.abs(value) < 0.5 * Math.pow(10, -d) ? 0 : value).toFixed(d);
}

function hudValues() {
    const s = snapshot();
    const key = scenario;
    if (key === 'drive') return [['J1 angle / target', fixed(s.angles[0] / DEG) + ' / ' + fixed(command.q[0] / DEG) + ' deg'], ['J1 torque', fixed(s.forces[0], 2) + ' N m']];
    if (key === 'gravity') return [['Shoulder off its pose', fixed((s.angles[1] - s.wanted[1]) / DEG, 2) + ' deg'], ['Elbow off its pose', fixed((s.angles[2] - s.wanted[2]) / DEG, 2) + ' deg']];
    if (key === 'limits') return [['Elbow (limit 114.6)', fixed(s.angles[2] / DEG) + ' deg'], ['Wrist (soft limit 97.4)', fixed(s.angles[3] / DEG) + ' deg']];
    if (key === 'pick') return [['Finger force', s.fingerForces.map(function (f) { return f ? fixed(f.force, 2) : '0'; }).join(' / ') + ' N'], ['Trigger events', String(stats.events.length)]];
    if (key === 'bounce') {
        const top = stats.balls.filter(function (b) { return !b.filtered; }).map(function (b) { return b.ratio !== undefined ? fixed(b.ratio * 100, 0) + '%' : '--'; });
        return [['Bounce / drop', top.join(' / ')], ['White ball', bodyPoses()[stats.balls[stats.balls.length - 1].body].t[1] < 0.04 ? 'on the floor' : 'falling']];
    }
    return [['Bodies / joints', description.bodies.length + ' / ' + description.joints.length], ['Grasp point', K.forward(arm, s.angles).tcp.map(function (v) { return fixed(v, 3); }).join(', ') + ' m']];
}

function updateReadouts() {
    syncEntities();
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    text('time', (physicsTicks * TIME_STEP).toFixed(1) + ' s');
    if (!arm) {
        text('demo-stage', 'The file has no robot arm: its bodies move by physics only.');
        return;
    }
    updateDisplay();
    text('demo-stage', autoDemo ? scenarioSettings().label : 'Auto Demo is off: move the joints with the sliders, or run the program of a scenario.');
    text('program-step', task.step ? (task.index + 1) + ' / ' + task.program.length + ': ' + task.step.label
        : task.state === 'DONE' ? 'done' : task.state === 'FAILED' ? 'failed' : '--');
    text('result', task.state === 'FAILED' ? 'FAILED: ' + task.failure
        : task.state === 'DONE' ? 'Done in ' + task.seconds.toFixed(1) + ' s' : task.busy ? 'running' : '--');
    text('counts', runs.done + ' / ' + runs.failed);
    const list = document.getElementById('results');
    if (list.childElementCount !== stats.results.length) {
        list.replaceChildren.apply(list, stats.results.map(function (line) {
            const item = document.createElement('li');
            item.textContent = line;
            return item;
        }));
    }
    const s = snapshot();
    for (let i = 0; i < 4; i++) {
        text('joint-' + i, fixed(s.angles[i] / DEG) + ' / ' + fixed(command.q[i] / DEG) + ' deg / ' + fixed(s.forces[i], 2) + ' N m');
    }
    text('fingers', s.fingers.map(function (v) { return fixed(v * 1000, 1); }).join(', ') + ' mm / ' +
        s.fingerForces.map(function (f) { return f ? fixed(f.force, 2) : '0'; }).join(', ') + ' N');
    text('comp', command.comp ? 'on: ' + command.offsets.map(function (v) { return fixed(v / DEG, 2); }).join(', ') + ' deg' : 'off');
    const inside = stats.inside.get(0);
    text('trigger', inside && inside.size ? Array.from(inside).map(function (b) { return b >= 0 ? description.bodies[b].name : '?'; }).join(', ') + ' inside' : 'empty');
    const index = SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    text('hud-stage', autoDemo ? 'Stage ' + (index + 1) + ' of ' + SCENARIOS.length + ': ' + scenarioSettings().name
        : task.busy ? scenarioSettings().name : 'Your settings');
    text('hud-say', task.state === 'FAILED' ? 'Failed: ' + task.failure + '.'
        : autoDemo || task.busy ? scenarioSettings().say : 'Move the joints with the sliders, or run the program of a scenario.');
    const values = hudValues();
    text('hud-label-1', values[0][0]);
    text('hud-value-1', values[0][1]);
    text('hud-label-2', values[1][0]);
    text('hud-value-2', values[1][1]);
    document.getElementById('run').disabled = autoDemo || task.busy;
    for (let i = 0; i < 4; i++) {
        document.getElementById('target-' + i).disabled = autoDemo || task.busy;
    }
    document.getElementById('grip').disabled = autoDemo || task.busy;
    document.getElementById('gravity-comp').disabled = autoDemo || task.busy;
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

// Every body that has a collision shape: the moving bodies, the static
// colliders and the trigger.
function shapeBodies() {
    return world.bodies.concat(world.statics, world.triggers.filter(function (t) { return t.follows === undefined; }));
}

// Every collision shape has a wireframe of its size, drawn at SHAPE_ALPHA.
function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const item of world.bodies.concat(world.statics, world.triggers)) {
        item.overlay.enabled = visible;
    }
    document.getElementById('shapes').checked = visible;
}

function disposeWorld() {
    // The joints go first: a joint of Ammo must not outlive its bodies.
    for (const constraint of world.constraints) {
        dynamicsWorld.removeConstraint(constraint);
    }
    const all = world.bodies.concat(world.statics, world.triggers, world.anchor ? [world.anchor] : []);
    for (const item of all) {
        dynamicsWorld.removeRigidBody(item.body);
    }
    // Then everything of Ammo in the reverse order of its making: bodies
    // before their motion states and shapes, compounds before their children,
    // a triangle mesh shape before its triangles.
    for (let i = world.ammo.length - 1; i >= 0; i--) {
        Ammo.destroy(world.ammo[i]);
        ammoLive--;
    }
    world.ammo.length = 0;
    destroyEntity(worldRoot);
    for (const look of world.looks.values()) {
        look.destroy();
    }
    world.looks.clear();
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
    loop.reset();
    createWorld();
    syncControls();
}

// Builds the world from another description (tests use it with small
// files); the arm program needs the arm of robot_arm.gltf.
function useDescription(next) {
    description = next;
    resetSimulation();
}

function syncSliders() {
    for (let i = 0; i < 4; i++) {
        document.getElementById('target-' + i).value = Math.round(manual.q[i] / DEG);
        document.getElementById('target-' + i + '-value').textContent = Math.round(manual.q[i] / DEG) + ' deg';
    }
    document.getElementById('grip').checked = manual.grip;
    document.getElementById('gravity-comp').checked = manual.comp;
}

// The physics of a node of the file, as the file has it, with what it
// refers to.
function inspectText(index) {
    const node = description.json.nodes[index];
    const ext = node.extensions.KHR_physics_rigid_bodies;
    const root = description.json.extensions || {};
    const rb = root.KHR_physics_rigid_bodies || {};
    const shapes = (root.KHR_implicit_shapes || {}).shapes || [];
    const out = { node: node.name, KHR_physics_rigid_bodies: ext };
    for (const key of ['collider', 'trigger']) {
        const entry = ext[key];
        if (entry && entry.geometry && entry.geometry.shape !== undefined) {
            out['shape ' + entry.geometry.shape] = shapes[entry.geometry.shape];
        }
        if (entry && entry.physicsMaterial !== undefined) {
            out['physicsMaterial ' + entry.physicsMaterial] = rb.physicsMaterials[entry.physicsMaterial];
        }
        if (entry && entry.collisionFilter !== undefined) {
            out['collisionFilter ' + entry.collisionFilter] = rb.collisionFilters[entry.collisionFilter];
        }
    }
    if (ext.joint) {
        out['physicsJoint ' + ext.joint.joint] = rb.physicsJoints[ext.joint.joint];
    }
    return JSON.stringify(out, null, 1).replace(/\[\s+([-\d.e,\s]+?)\s+\]/g, function (all, inner) {
        return '[' + inner.split(/,\s*/).map(function (s) { return s.trim(); }).join(', ') + ']';
    });
}

function syncFile() {
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    const json = description.json;
    text('file-name', (description.url || 'from a test').replace(/\?.*$/, ''));
    text('file-nodes', (json.nodes || []).length + ' / ' + (json.meshes || []).length);
    text('file-physics', description.bodies.length + ' / ' + description.colliders.length + ' / ' + description.triggers.length + ' / ' + description.joints.length);
    text('file-tables', description.physicsMaterials.length + ' / ' + description.filters.length + ' / ' + description.shapes.length);
    const notes = description.warnings.map(function (w) { return w.path + ': ' + w.message; }).concat(world.notes);
    text('file-warnings', notes.length ? notes.join(' ') : 'none');
    const select = document.getElementById('inspect');
    const keep = select.value;
    select.replaceChildren();
    (json.nodes || []).forEach(function (node, i) {
        const ext = node.extensions && node.extensions.KHR_physics_rigid_bodies;
        if (!ext) {
            return;
        }
        const option = document.createElement('option');
        option.value = String(i);
        option.textContent = i + ': ' + (node.name || 'node') + ' (' + Object.keys(ext).join(', ') + ')';
        select.appendChild(option);
    });
    if (keep && Array.from(select.options).some(function (o) { return o.value === keep; })) {
        select.value = keep;
    }
    document.getElementById('inspect-json').textContent = select.value ? inspectText(Number(select.value)) : '';
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('pause').textContent = 'Pause';
    syncSliders();
    syncFile();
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
        resetSimulation();
    });
    document.getElementById('run').addEventListener('click', function () {
        if (task.state !== 'IDLE') {
            resetSimulation();
        }
        runProgram();
    });
    for (let i = 0; i < 4; i++) {
        document.getElementById('target-' + i).addEventListener('input', function (event) {
            manual.q[i] = Number(event.target.value) * DEG;
            if (!task.busy) {
                command.move = null;
                command.q[i] = manual.q[i];
                command.qd = [0, 0, 0, 0];
            }
            syncSliders();
        });
    }
    document.getElementById('grip').addEventListener('change', function (event) {
        manual.grip = event.target.checked;
        if (!task.busy) {
            command.grip = manual.grip;
        }
    });
    document.getElementById('gravity-comp').addEventListener('change', function (event) {
        manual.comp = event.target.checked;
        if (!task.busy) {
            command.comp = manual.comp;
        }
    });
    document.getElementById('inspect').addEventListener('change', function (event) {
        document.getElementById('inspect-json').textContent = inspectText(Number(event.target.value));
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
        shapesVisible = true;
        manual = { q: [0, 0, 0, 0], grip: false, comp: false };
        orbit.reset();
        resetSimulation();
    });
    syncControls();
}

function createMaterials() {
    const shape = new pc.StandardMaterial();
    // The lines of the collision shapes: white at SHAPE_ALPHA, without
    // lighting.
    shape.diffuse = new pc.Color(0, 0, 0);
    shape.specular = new pc.Color(0, 0, 0);
    shape.emissive = new pc.Color(SHAPE_ALPHA, SHAPE_ALPHA, SHAPE_ALPHA);
    shape.useLighting = false;
    shape.update();
    materials.shape = shape;
    const target = new pc.StandardMaterial();
    target.diffuse = new pc.Color(0, 0, 0);
    target.specular = new pc.Color(0, 0, 0);
    target.emissive = new pc.Color(0.09, 0.64, 0.29);
    target.useLighting = false;
    target.update();
    materials.target = target;
    const grid = new pc.StandardMaterial();
    grid.diffuse = new pc.Color(0.49, 0.55, 0.63);
    grid.update();
    materials.grid = grid;
}

// The lights, the camera, the grid and the layer of the target stay when the
// world is rebuilt.
function setupStage() {
    app.scene.ambientLight = new pc.Color(0.5, 0.5, 0.52);
    const sun = new pc.Entity('sun');
    sun.addComponent('light', {
        type: 'directional', color: pc.Color.WHITE, intensity: 0.85,
        castShadows: true, shadowBias: 0.2, shadowDistance: 3,
        normalOffsetBias: 0.03, shadowResolution: 2048
    });
    // The light shines along (-0.4, -1, -0.3), as in the Babylon.js sample;
    // a directional light of PlayCanvas shines along -Y of its entity.
    sun.setRotation(alignFromY(new pc.Vec3(0.4, 1, 0.3)));
    app.root.addChild(sun);
    // A layer over the scene for the target, as the rendering group of the
    // Babylon.js sample.
    overlayLayer = new pc.Layer({ name: 'Target', clearDepthBuffer: true });
    app.scene.layers.push(overlayLayer);
    const layers = app.scene.layers;
    camera = new pc.Entity('camera');
    camera.addComponent('camera', {
        clearColor: new pc.Color(0.97, 0.98, 0.99, 1), fov: VIEW.fov / DEG, nearClip: 0.02, farClip: 50,
        layers: [layers.getLayerByName('World').id, layers.getLayerByName('Skybox').id, overlayLayer.id]
    });
    app.root.addChild(camera);
    // Lines every 10 cm on the floor.
    const grid = new pc.Entity('grid-10cm');
    for (let i = -10; i <= 10; i++) {
        const along = new pc.Entity('grid-x');
        along.addComponent('render', { type: 'box', material: materials.grid, castShadows: false, receiveShadows: false });
        along.setLocalScale(0.0015, 0.0004, 2);
        along.setPosition(i / 10, 0.001, 0);
        grid.addChild(along);
        const across = new pc.Entity('grid-z');
        across.addComponent('render', { type: 'box', material: materials.grid, castShadows: false, receiveShadows: false });
        across.setLocalScale(2, 0.0004, 0.0015);
        across.setPosition(0, 0.001, i / 10);
        grid.addChild(across);
    }
    app.root.addChild(grid);
    orbit = setupOrbitCamera();
}

// The ArcRotateCamera of the Babylon.js sample, in the same right-handed
// frame. Dragging turns alpha and beta as Babylon.js does.
function setupOrbitCamera() {
    let alpha = VIEW.alpha;
    let beta = VIEW.beta;
    let radius = VIEW.radius;
    let dragging = false;
    let lastX = 0;
    let lastY = 0;
    const center = VIEW.target;
    function update() {
        camera.setPosition(
            center[0] + radius * Math.cos(alpha) * Math.sin(beta),
            center[1] + radius * Math.cos(beta),
            center[2] + radius * Math.sin(alpha) * Math.sin(beta));
        camera.lookAt(center[0], center[1], center[2]);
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
        alpha += (event.clientX - lastX) * 0.006;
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
    return {
        ammoObjects: ammoLive,
        constraints: world.constraints.length,
        manifolds: dynamicsWorld.getDispatcher().getNumManifolds(),
        pairs: dynamicsWorld.getPairCache().getNumOverlappingPairs(),
        renderComponents: app.root.findComponents('render').length,
        entities: app.root.find(function () { return true; }).length,
        materials: Object.keys(materials).length + world.looks.size,
        // A Set in this version of PlayCanvas, an array in others.
        buffers: device.buffers ? (device.buffers.size !== undefined ? device.buffers.size : device.buffers.length) : -1,
        contactPairs: world.pairs.size
    };
}

// The state and functions that tests/playcanvas-ammojs/gltf_physics_robot_arm.js
// uses. Positions are those of the glTF file and of the scene, which are the
// same right-handed frame.
window.sample = {
    TIME_STEP, DEG, SCENARIOS, DEMO_START_SECONDS, DEFAULT_MATERIAL, GP, JS, K, P,
    get app() { return app; },
    get dynamicsWorld() { return dynamicsWorld; },
    get description() { return description; },
    set description(value) { description = value; },
    get world() { return world; },
    get arm() { return arm; },
    get task() { return task; },
    get stats() { return stats; },
    get command() { return command; },
    get manual() { return manual; },
    set manual(value) { manual = value; },
    get runs() { return runs; },
    get physicsTicks() { return physicsTicks; },
    get paused() { return paused; },
    get shapesVisible() { return shapesVisible; },
    get autoDemo() { return autoDemo; },
    get resetPending() { return resetPending; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get contactLayout() { return contactLayout; },
    setDemo, resetSimulation, setPhysicsShapes, useDescription, runProgram, snapshot, bodyPoses, bodyVelocities, nodePose,
    setPaused, stepOnce, nextStage, updateReadouts, shapeBodies, counts, scenarioSettings, measuredMassProps,
    // One tick of the drives, the program and the physics.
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
    // STEP_NOTE. The sample keeps the 960 Hz of the Babylon.js sample: the
    // drives are springs worked out before each step, the fingers have an
    // effective mass of 20 g against 40000 1/s^2, and the numbers of the
    // stages are those of the Babylon.js sample. The bodies never sleep.
    configurePhysics(app, TIME_STEP);
    dynamicsWorld = app.systems.rigidbody.dynamicsWorld;
    // Friction in both directions of a contact, and split impulse for every
    // overlap (see ammo-common.js); a held block crept down without them.
    useTwoFrictionDirections(app);
    dynamicsWorld.getSolverInfo().set_m_numIterations(SOLVER_ITERATIONS);
    scratch = {
        v: new Ammo.btVector3(0, 0, 0), w: new Ammo.btVector3(0, 0, 0), q: new Ammo.btQuaternion(0, 0, 0, 1), t: new Ammo.btTransform()
    };
    dynamicsWorld.setContactAddedCallback(Ammo.addFunction(onContactAdded, 'iiiiiiii'));
    description = await GP.load(FILE);
    if (description.errors.length) {
        throw new Error('The glTF file has errors:\n' + description.errors.map(function (e) { return e.path + ': ' + e.message; }).join('\n'));
    }
    createMaterials();
    setupStage();
    createWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    app.on('update', function (dt) {
        try {
            if (!manualMode && loop.running) {
                loop.advance(dt);
            }
            updateReadouts();
        } catch (error) {
            reportError(error);
        }
    });
    resizeCanvas();
    resizeObserver = new ResizeObserver(resizeCanvas);
    resizeObserver.observe(canvas.parentElement);
    window.addEventListener('resize', resizeCanvas);
    setupControls();
    document.getElementById('status').textContent =
        (device.isWebGPU ? 'WebGPU' : 'WebGL 2') + ' | PlayCanvas ' + PLAYCANVAS_VERSION + ' | Ammo.js | Physics: 960 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
