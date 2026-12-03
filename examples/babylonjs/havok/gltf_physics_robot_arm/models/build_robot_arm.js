// Writes robot_arm.gltf and robot_arm.bin, the scene of the glTF Physics
// Robot Arm sample: a robot arm with a two-finger gripper, a hexagonal block
// to pick up, a tray to put it in, and balls that fall on a plate. The
// physics is in the KHR_physics_rigid_bodies and KHR_implicit_shapes
// extensions; viewers without them show the scene as it stands.
//
// Run it with Node.js from any folder:  node build_robot_arm.js
//
// Units are those of glTF: metres, kilograms, seconds, radians. Y is up, and
// the arm reaches along +X when all its joints are at zero.
'use strict';
const fs = require('fs');
const path = require('path');

const PI = Math.PI;

// ---- Small vector and quaternion helpers ([x, y, z], [x, y, z, w]) ----
function qAxis(axis, angle) {
    const s = Math.sin(angle / 2);
    return [axis[0] * s, axis[1] * s, axis[2] * s, Math.cos(angle / 2)];
}
function round(value, digits) {
    const k = Math.pow(10, digits === undefined ? 6 : digits);
    const r = Math.round(value * k) / k;
    return Object.is(r, -0) ? 0 : r;
}
function roundAll(list, digits) {
    return list.map(function (v) { return round(v, digits); });
}

// ---- Mesh generation: flat-shaded triangle lists with normals ----
function meshBuilder() {
    const positions = [];
    const normals = [];
    const indices = [];
    function vertex(p, n) {
        positions.push(p[0], p[1], p[2]);
        normals.push(n[0], n[1], n[2]);
        return positions.length / 3 - 1;
    }
    function quad(a, b, c, d, n) {
        const i = vertex(a, n), j = vertex(b, n), k = vertex(c, n), l = vertex(d, n);
        indices.push(i, j, k, i, k, l);
    }
    return { positions: positions, normals: normals, indices: indices, vertex: vertex, quad: quad };
}

// A box of size s centred at c (a list of boxes may share one mesh).
function addBox(m, s, c) {
    const x = s[0] / 2, y = s[1] / 2, z = s[2] / 2;
    const o = c || [0, 0, 0];
    const p = function (a, b, d) { return [o[0] + a, o[1] + b, o[2] + d]; };
    m.quad(p(x, -y, -z), p(x, y, -z), p(x, y, z), p(x, -y, z), [1, 0, 0]);
    m.quad(p(-x, -y, z), p(-x, y, z), p(-x, y, -z), p(-x, -y, -z), [-1, 0, 0]);
    m.quad(p(-x, y, -z), p(-x, y, z), p(x, y, z), p(x, y, -z), [0, 1, 0]);
    m.quad(p(-x, -y, z), p(-x, -y, -z), p(x, -y, -z), p(x, -y, z), [0, -1, 0]);
    m.quad(p(-x, -y, z), p(x, -y, z), p(x, y, z), p(-x, y, z), [0, 0, 1]);
    m.quad(p(x, -y, -z), p(-x, -y, -z), p(-x, y, -z), p(x, y, -z), [0, 0, -1]);
}

// A cylinder along Y, centred at the origin, with `sides` flat sides around
// it and smooth normals on its side.
function addCylinder(m, radius, height, sides) {
    const h = height / 2;
    for (let i = 0; i < sides; i++) {
        const a0 = 2 * PI * i / sides, a1 = 2 * PI * (i + 1) / sides;
        const c0 = Math.cos(a0), s0 = Math.sin(a0), c1 = Math.cos(a1), s1 = Math.sin(a1);
        const v0 = m.vertex([radius * c0, -h, radius * s0], [c0, 0, s0]);
        const v1 = m.vertex([radius * c1, -h, radius * s1], [c1, 0, s1]);
        const v2 = m.vertex([radius * c1, h, radius * s1], [c1, 0, s1]);
        const v3 = m.vertex([radius * c0, h, radius * s0], [c0, 0, s0]);
        m.indices.push(v0, v2, v1, v0, v3, v2);
        const top = m.vertex([0, h, 0], [0, 1, 0]);
        const t0 = m.vertex([radius * c0, h, radius * s0], [0, 1, 0]);
        const t1 = m.vertex([radius * c1, h, radius * s1], [0, 1, 0]);
        m.indices.push(top, t1, t0);
        const bottom = m.vertex([0, -h, 0], [0, -1, 0]);
        const b0 = m.vertex([radius * c0, -h, radius * s0], [0, -1, 0]);
        const b1 = m.vertex([radius * c1, -h, radius * s1], [0, -1, 0]);
        m.indices.push(bottom, b0, b1);
    }
}

// A capsule along Y: two half spheres whose centres are `height` apart.
function addCapsule(m, radius, height, sides, rings) {
    const h = height / 2;
    // Latitude from -90 to +90 degrees; the upper half is shifted up by h,
    // the lower half down, and the band between them is the cylinder.
    const rows = [];
    for (let j = 0; j <= rings; j++) {
        const lat = -PI / 2 + PI * j / rings;
        rows.push(lat);
    }
    const ring = function (lat, shift) {
        const out = [];
        for (let i = 0; i <= sides; i++) {
            const a = 2 * PI * i / sides;
            const n = [Math.cos(lat) * Math.cos(a), Math.sin(lat), Math.cos(lat) * Math.sin(a)];
            out.push(m.vertex([radius * n[0], radius * n[1] + shift, radius * n[2]], n));
        }
        return out;
    };
    let previous = null;
    for (let j = 0; j <= rings; j++) {
        const lat = rows[j];
        const shifts = lat < 0 ? [-h] : lat > 0 ? [h] : [-h, h];
        for (const shift of shifts) {
            const current = ring(lat, shift);
            if (previous) {
                for (let i = 0; i < sides; i++) {
                    m.indices.push(previous[i], current[i + 1], previous[i + 1], previous[i], current[i], current[i + 1]);
                }
            }
            previous = current;
        }
    }
}

function addSphere(m, radius, sides, rings) {
    addCapsule(m, radius, 0, sides, rings);
}

// A hexagonal prism along Y with `flats` across its flat sides; two flat
// sides face +Z and -Z, and two corners point along +X and -X.
function addHexPrism(m, flats, height) {
    const r = flats / Math.sqrt(3);
    const h = height / 2;
    const corner = function (i, y) {
        const a = PI / 3 * i;
        return [r * Math.cos(a), y, r * Math.sin(a)];
    };
    for (let i = 0; i < 6; i++) {
        const a = corner(i, -h), b = corner(i + 1, -h), c = corner(i + 1, h), d = corner(i, h);
        const mid = PI / 3 * i + PI / 6;
        m.quad(a, d, c, b, [Math.cos(mid), 0, Math.sin(mid)]);
    }
    const top = m.vertex([0, h, 0], [0, 1, 0]);
    const bottom = m.vertex([0, -h, 0], [0, -1, 0]);
    for (let i = 0; i < 6; i++) {
        const t0 = m.vertex(corner(i, h), [0, 1, 0]), t1 = m.vertex(corner(i + 1, h), [0, 1, 0]);
        m.indices.push(top, t1, t0);
        const b0 = m.vertex(corner(i, -h), [0, -1, 0]), b1 = m.vertex(corner(i + 1, -h), [0, -1, 0]);
        m.indices.push(bottom, b0, b1);
    }
}

function transformMesh(m, rotate, offset) {
    for (let i = 0; i < m.positions.length; i += 3) {
        const p = rotate([m.positions[i], m.positions[i + 1], m.positions[i + 2]]);
        const n = rotate([m.normals[i], m.normals[i + 1], m.normals[i + 2]]);
        m.positions[i] = p[0] + offset[0]; m.positions[i + 1] = p[1] + offset[1]; m.positions[i + 2] = p[2] + offset[2];
        m.normals[i] = n[0]; m.normals[i + 1] = n[1]; m.normals[i + 2] = n[2];
    }
}
// Rotates a vector of Y onto Z: a cylinder along Y becomes one along Z.
function yToZ(v) {
    return [v[0], -v[2], v[1]];
}

function merge(parts) {
    const m = meshBuilder();
    for (const part of parts) {
        const base = m.positions.length / 3;
        m.positions.push.apply(m.positions, part.positions);
        m.normals.push.apply(m.normals, part.normals);
        m.indices.push.apply(m.indices, part.indices.map(function (i) { return i + base; }));
    }
    return m;
}

function make(fn) {
    const m = meshBuilder();
    fn(m);
    return m;
}

// ---- Mass properties of the shapes (solid, uniform density) ----
// Each returns { volume, center, inertia: [Ixx, Iyy, Izz] per unit mass
// about the centre, in the axes of the shape }.
function boxMass(s) {
    return { volume: s[0] * s[1] * s[2], inertia: [(s[1] * s[1] + s[2] * s[2]) / 12, (s[0] * s[0] + s[2] * s[2]) / 12, (s[0] * s[0] + s[1] * s[1]) / 12] };
}
function cylinderMass(r, h) {
    const side = (3 * r * r + h * h) / 12;
    return { volume: PI * r * r * h, inertia: [side, r * r / 2, side] };
}
function capsuleMass(r, h) {
    const vc = PI * r * r * h;
    const vs = 4 / 3 * PI * r * r * r;
    const mc = vc / (vc + vs), ms = vs / (vc + vs);
    const axial = mc * r * r / 2 + ms * 2 * r * r / 5;
    const side = mc * (r * r / 4 + h * h / 12) + ms * (2 * r * r / 5 + h * h / 4 + 3 * h * r / 8);
    return { volume: vc + vs, inertia: [side, axial, side] };
}
// Combines parts { mass properties, offset, swapYZ } of one body with
// `mass` spread in proportion to volume. Returns centre of mass and the
// diagonal of the inertia about it (all parts here have axes along the
// body axes, so the tensor stays diagonal).
function combine(mass, parts) {
    const volume = parts.reduce(function (sum, p) { return sum + p.m.volume; }, 0);
    const center = [0, 0, 0];
    for (const p of parts) {
        const k = p.m.volume / volume;
        for (let i = 0; i < 3; i++) center[i] += k * p.offset[i];
    }
    const inertia = [0, 0, 0];
    for (const p of parts) {
        const part = mass * p.m.volume / volume;
        const own = p.swapYZ ? [p.m.inertia[0], p.m.inertia[2], p.m.inertia[1]] : p.m.inertia;
        const d = [p.offset[0] - center[0], p.offset[1] - center[1], p.offset[2] - center[2]];
        inertia[0] += part * (own[0] + d[1] * d[1] + d[2] * d[2]);
        inertia[1] += part * (own[1] + d[0] * d[0] + d[2] * d[2]);
        inertia[2] += part * (own[2] + d[0] * d[0] + d[1] * d[1]);
    }
    return { center: roundAll(center, 7), inertia: roundAll(inertia, 9) };
}

// ---- The scene ----
const SIDES = 32;
const ARM = {
    pedestal: { radius: 0.09, height: 0.10 },
    turret: { radius: 0.075, height: 0.08, bracket: [0.08, 0.07, 0.11], mass: 1.5 },
    shoulder: 0.22,           // height of the shoulder axis
    upper: { length: 0.30, radius: 0.03, mass: 0.9 },
    fore: { length: 0.28, size: [0.28, 0.045, 0.045], housing: { radius: 0.035, length: 0.07 }, mass: 0.6 },
    hand: { housing: { radius: 0.028, length: 0.06 }, palm: [0.05, 0.04, 0.10], palmY: -0.035, mass: 0.3 },
    finger: { size: [0.018, 0.06, 0.012], y: -0.085, open: 0.040, travel: 0.03, mass: 0.03 },
    tcp: -0.095               // grasp point below the wrist axis
};
const BLOCK = { flats: 0.045, height: 0.05, place: [0.40 * Math.cos(20 * PI / 180), 0, -0.40 * Math.sin(20 * PI / 180)] };
const TRAY = { yaw: -55 * PI / 180, radius: 0.40, inner: 0.11, wall: 0.008, height: 0.03, floor: 0.008 };
const PLATE = { size: [0.56, 0.04, 0.18], center: [-0.72, 0.02, 0] };
const BALL = { radius: 0.03, drop: 0.40, mass: 0.05, xs: [-0.93, -0.79, -0.65, -0.51], restitution: [0.9, 0.6, 0.3] };

const doc = {
    asset: { version: '2.0', generator: 'webgl-robotics-examples build_robot_arm.js' },
    extensionsUsed: ['KHR_physics_rigid_bodies', 'KHR_implicit_shapes'],
    scene: 0,
    scenes: [{ name: 'glTF Physics Robot Arm', nodes: [] }],
    nodes: [],
    meshes: [],
    materials: [],
    accessors: [],
    bufferViews: [],
    buffers: [],
    extensions: {
        KHR_implicit_shapes: { shapes: [] },
        KHR_physics_rigid_bodies: { physicsMaterials: [], collisionFilters: [], physicsJoints: [] }
    }
};
const binary = [];
let binaryLength = 0;

function pushData(typed, target) {
    while (binaryLength % 4 !== 0) {
        binary.push(Buffer.from([0]));
        binaryLength++;
    }
    const bytes = Buffer.from(typed.buffer, typed.byteOffset, typed.byteLength);
    const view = { buffer: 0, byteOffset: binaryLength, byteLength: bytes.length, target: target };
    binary.push(bytes);
    binaryLength += bytes.length;
    doc.bufferViews.push(view);
    return doc.bufferViews.length - 1;
}

function addMesh(name, m, material) {
    const positions = new Float32Array(m.positions);
    const normals = new Float32Array(m.normals);
    const indices = positions.length / 3 > 65535 ? new Uint32Array(m.indices) : new Uint16Array(m.indices);
    const min = [Infinity, Infinity, Infinity], max = [-Infinity, -Infinity, -Infinity];
    for (let i = 0; i < positions.length; i += 3) {
        for (let k = 0; k < 3; k++) {
            min[k] = Math.min(min[k], positions[i + k]);
            max[k] = Math.max(max[k], positions[i + k]);
        }
    }
    const pv = pushData(positions, 34962);
    doc.accessors.push({ bufferView: pv, componentType: 5126, count: positions.length / 3, type: 'VEC3', min: roundAll(min, 6), max: roundAll(max, 6) });
    const nv = pushData(normals, 34962);
    doc.accessors.push({ bufferView: nv, componentType: 5126, count: normals.length / 3, type: 'VEC3' });
    const iv = pushData(indices, 34963);
    doc.accessors.push({ bufferView: iv, componentType: indices instanceof Uint32Array ? 5125 : 5123, count: indices.length, type: 'SCALAR' });
    const a = doc.accessors.length;
    doc.meshes.push({ name: name, primitives: [{ attributes: { POSITION: a - 3, NORMAL: a - 2 }, indices: a - 1, material: material }] });
    return doc.meshes.length - 1;
}

function addMaterial(name, hex, metallic, roughness) {
    const c = [0, 2, 4].map(function (i) { return Math.pow(parseInt(hex.substr(i, 2), 16) / 255, 2.2); });
    doc.materials.push({ name: name, pbrMetallicRoughness: { baseColorFactor: roundAll(c.concat([1]), 4), metallicFactor: metallic, roughnessFactor: roughness } });
    return doc.materials.length - 1;
}

function addShape(shape) {
    doc.extensions.KHR_implicit_shapes.shapes.push(shape);
    return doc.extensions.KHR_implicit_shapes.shapes.length - 1;
}

function physicsMaterial(entry) {
    doc.extensions.KHR_physics_rigid_bodies.physicsMaterials.push(entry);
    return doc.extensions.KHR_physics_rigid_bodies.physicsMaterials.length - 1;
}

function collisionFilter(entry) {
    doc.extensions.KHR_physics_rigid_bodies.collisionFilters.push(entry);
    return doc.extensions.KHR_physics_rigid_bodies.collisionFilters.length - 1;
}

function physicsJoint(entry) {
    doc.extensions.KHR_physics_rigid_bodies.physicsJoints.push(entry);
    return doc.extensions.KHR_physics_rigid_bodies.physicsJoints.length - 1;
}

// A node; `parent` is a node index or null for a root of the scene.
function node(parent, fields) {
    const entry = Object.assign({}, fields);
    for (const key of ['translation', 'rotation']) {
        if (entry[key]) {
            entry[key] = roundAll(entry[key], 7);
        }
    }
    doc.nodes.push(entry);
    const index = doc.nodes.length - 1;
    if (parent === null) {
        doc.scenes[0].nodes.push(index);
    } else {
        doc.nodes[parent].children = (doc.nodes[parent].children || []).concat([index]);
    }
    return index;
}

function physics(index, ext) {
    doc.nodes[index].extensions = { KHR_physics_rigid_bodies: ext };
}

// A child node with a collider of `shape` at `translation` / `rotation`.
function colliderNode(parent, name, shape, material, filter, translation, rotation) {
    const fields = { name: name };
    if (translation) fields.translation = translation;
    if (rotation) fields.rotation = rotation;
    const index = node(parent, fields);
    const collider = { geometry: { shape: shape } };
    if (material !== undefined) collider.physicsMaterial = material;
    if (filter !== undefined) collider.collisionFilter = filter;
    physics(index, { collider: collider });
    return index;
}

// ---- Materials, look and physics ----
const look = {
    floor: addMaterial('floor', '8c96a3', 0, 0.9),
    pedestal: addMaterial('pedestal', '475569', 0.2, 0.6),
    arm: addMaterial('arm orange', 'e08a1e', 0.1, 0.5),
    joint: addMaterial('joint housing', '334155', 0.3, 0.5),
    finger: addMaterial('finger pad', '1f2937', 0, 0.8),
    block: addMaterial('block', '2f6fb3', 0, 0.5),
    tray: addMaterial('tray', '16a34a', 0, 0.6),
    plate: addMaterial('plate', '64748b', 0.4, 0.4),
    ball: [addMaterial('ball 0.9', 'dc2626', 0, 0.4), addMaterial('ball 0.6', 'f59e0b', 0, 0.4), addMaterial('ball 0.3', '7c3aed', 0, 0.4)],
    probe: addMaterial('probe ball', 'e2e8f0', 0, 0.4)
};
const pm = {
    floor: physicsMaterial({ staticFriction: 0.8, dynamicFriction: 0.7, restitution: 0, frictionCombine: 'average', restitutionCombine: 'minimum' }),
    steel: physicsMaterial({ staticFriction: 0.4, dynamicFriction: 0.35, restitution: 0, frictionCombine: 'average', restitutionCombine: 'minimum' }),
    rubber: physicsMaterial({ staticFriction: 1.0, dynamicFriction: 0.9, restitution: 0, frictionCombine: 'average', restitutionCombine: 'minimum' }),
    plastic: physicsMaterial({ staticFriction: 0.6, dynamicFriction: 0.5, restitution: 0, frictionCombine: 'average', restitutionCombine: 'minimum' }),
    plate: physicsMaterial({ staticFriction: 0.5, dynamicFriction: 0.4, restitution: 1.0, frictionCombine: 'average', restitutionCombine: 'minimum' }),
    balls: BALL.restitution.map(function (e) {
        return physicsMaterial({ staticFriction: 0.5, dynamicFriction: 0.4, restitution: e, frictionCombine: 'average', restitutionCombine: 'minimum' });
    })
};
const filter = {
    arm: collisionFilter({ collisionSystems: ['arm'] }),
    part: collisionFilter({ collisionSystems: ['part'] }),
    sensor: collisionFilter({ collisionSystems: ['sensor'], collideWithSystems: ['part'] }),
    plate: collisionFilter({ collisionSystems: ['plate'] }),
    ball: collisionFilter({ collisionSystems: ['ball'] }),
    probe: collisionFilter({ collisionSystems: ['probe'], notCollideWithSystems: ['plate'] })
};

// ---- Joints ----
// A revolute joint about axis `axis` of its frames, with limits [min, max]
// and a drive of force mode.
function revolute(name, axis, min, max, drive, soft) {
    const others = [0, 1, 2].filter(function (i) { return i !== axis; });
    const free = { angularAxes: [axis], min: min, max: max };
    if (soft) {
        free.stiffness = soft.stiffness;
        free.damping = soft.damping;
    }
    return physicsJoint({
        name: name,
        limits: [
            { linearAxes: [0, 1, 2], min: 0, max: 0 },
            { angularAxes: others, min: 0, max: 0 },
            free
        ],
        drives: [Object.assign({ type: 'angular', mode: 'force', axis: axis, positionTarget: 0, velocityTarget: 0 }, drive)]
    });
}
const joints = {
    yaw: revolute('base yaw', 1, -2.9, 2.9, { stiffness: 60, damping: 2.3, maxForce: 20 }),
    shoulder: revolute('shoulder', 2, -2.0, 1.2, { stiffness: 400, damping: 11, maxForce: 40 }),
    elbow: revolute('elbow', 2, -2.2, 2.0, { stiffness: 200, damping: 4, maxForce: 25 }),
    // The wrist has soft limits: past them a spring of 6 N m/rad pushes back.
    wrist: revolute('wrist', 2, -1.7, 1.7, { stiffness: 8, damping: 0.11, maxForce: 3 }, { stiffness: 6, damping: 0.1 }),
    // The two fingers share one description: each slides along Z of its
    // frames, which points toward the other finger, from 0 (open) to the
    // travel. The drive works in acceleration mode: 40000 1/s2 and 280 1/s
    // give 200 rad/s with a damping ratio of 0.7 whatever the mass, and a
    // finger stopped by the block 18 mm short of its target asks for more
    // than its maxForce.
    finger: physicsJoint({
        name: 'finger slide',
        limits: [
            { linearAxes: [0, 1], min: 0, max: 0 },
            { linearAxes: [2], min: 0, max: ARM.finger.travel },
            { angularAxes: [0, 1, 2], min: 0, max: 0 }
        ],
        drives: [{ type: 'linear', mode: 'acceleration', axis: 2, positionTarget: 0, velocityTarget: 0, stiffness: 40000, damping: 280, maxForce: 4 }]
    })
};

// A joint between a frame node `frame` (child of the parent body) and
// `connected` (child of the child body), placed at the same pose.
function joint(frame, connected, description) {
    physics(frame, { joint: { connectedNode: connected, joint: description, enableCollision: false } });
}

// ---- Static scene ----
const floorMesh = addMesh('floor', make(function (m) { addBox(m, [3, 0.1, 3]); }), look.floor);
const floor = node(null, { name: 'floor', mesh: floorMesh, translation: [0, -0.05, 0] });
physics(floor, { collider: { geometry: { shape: addShape({ type: 'box', box: { size: [3, 0.1, 3] } }) }, physicsMaterial: pm.floor } });

const pedestalMesh = addMesh('pedestal', make(function (m) { addCylinder(m, ARM.pedestal.radius, ARM.pedestal.height, SIDES); }), look.pedestal);
const pedestal = node(null, { name: 'pedestal', mesh: pedestalMesh, translation: [0, ARM.pedestal.height / 2, 0] });
physics(pedestal, { collider: { geometry: { shape: addShape({ type: 'cylinder', cylinder: { height: ARM.pedestal.height, radiusTop: ARM.pedestal.radius, radiusBottom: ARM.pedestal.radius } }) }, physicsMaterial: pm.steel } });

// The tray is a triangle mesh: its floor and four walls in one mesh, which
// is also its collision geometry (concave, so not a convex hull).
const trayMesh = addMesh('tray', make(function (m) {
    const t = TRAY, o = t.inner / 2 + t.wall / 2, full = t.inner + 2 * t.wall;
    addBox(m, [full, t.floor, full], [0, t.floor / 2, 0]);
    addBox(m, [t.wall, t.height, full], [o, t.height / 2, 0]);
    addBox(m, [t.wall, t.height, full], [-o, t.height / 2, 0]);
    addBox(m, [t.inner, t.height, t.wall], [0, t.height / 2, o]);
    addBox(m, [t.inner, t.height, t.wall], [0, t.height / 2, -o]);
}), look.tray);
const trayAt = [TRAY.radius * Math.cos(TRAY.yaw), 0, -TRAY.radius * Math.sin(TRAY.yaw)];
const tray = node(null, { name: 'tray', mesh: trayMesh, translation: trayAt, rotation: qAxis([0, 1, 0], TRAY.yaw) });
physics(tray, { collider: { geometry: { mesh: trayMesh }, physicsMaterial: pm.plastic } });
// A trigger inside the tray. Its filter lets only parts ('part') set it
// off, not the fingers ('arm').
const zone = node(tray, { name: 'tray zone', translation: [0, TRAY.floor + 0.02, 0] });
physics(zone, { trigger: { geometry: { shape: addShape({ type: 'box', box: { size: [TRAY.inner - 0.01, 0.04, TRAY.inner - 0.01] } }) }, collisionFilter: filter.sensor } });

const plateMesh = addMesh('plate', make(function (m) { addBox(m, PLATE.size); }), look.plate);
const plate = node(null, { name: 'bounce plate', mesh: plateMesh, translation: PLATE.center });
physics(plate, { collider: { geometry: { shape: addShape({ type: 'box', box: { size: PLATE.size } }) }, physicsMaterial: pm.plate, collisionFilter: filter.plate } });

// ---- The arm ----
// Every link node has its origin on the axis of the joint before it.
const turretMesh = addMesh('turret', merge([
    make(function (m) { addCylinder(m, ARM.turret.radius, ARM.turret.height, SIDES); transformMesh(m, function (v) { return v; }, [0, ARM.turret.height / 2, 0]); }),
    make(function (m) { addBox(m, ARM.turret.bracket, [0, ARM.shoulder - ARM.pedestal.height, 0]); })
]), look.joint);
// The links hang in the node tree like the arm: each link is a child of the
// link before it, and each has its own motion, so each is a body of its own.
const turret = node(pedestal, { name: 'turret', mesh: turretMesh, translation: [0, ARM.pedestal.height / 2, 0] });
{
    const bracketY = ARM.shoulder - ARM.pedestal.height;
    const props = combine(ARM.turret.mass, [
        { m: cylinderMass(ARM.turret.radius, ARM.turret.height), offset: [0, ARM.turret.height / 2, 0] },
        { m: boxMass(ARM.turret.bracket), offset: [0, bracketY, 0] }
    ]);
    physics(turret, { motion: { mass: ARM.turret.mass, centerOfMass: props.center, inertiaDiagonal: props.inertia } });
    colliderNode(turret, 'turret collider', addShape({ type: 'cylinder', cylinder: { height: ARM.turret.height, radiusTop: ARM.turret.radius, radiusBottom: ARM.turret.radius } }), pm.steel, filter.arm, [0, ARM.turret.height / 2, 0]);
    colliderNode(turret, 'bracket collider', addShape({ type: 'box', box: { size: ARM.turret.bracket } }), pm.steel, filter.arm, [0, bracketY, 0]);
}
const yawFrame = node(pedestal, { name: 'J1 base yaw', translation: [0, ARM.pedestal.height / 2, 0] });
joint(yawFrame, node(turret, { name: 'J1 on turret' }), joints.yaw);

const upperMesh = addMesh('upper arm', merge([
    make(function (m) { addCapsule(m, ARM.upper.radius, ARM.upper.length, SIDES, 12); transformMesh(m, function (v) { return v; }, [0, ARM.upper.length / 2, 0]); }),
    make(function (m) { addCylinder(m, 0.036, 0.075, SIDES); transformMesh(m, yToZ, [0, 0, 0]); })
]), look.arm);
const upper = node(turret, { name: 'upper arm', mesh: upperMesh, translation: [0, ARM.shoulder - ARM.pedestal.height, 0] });
{
    const props = combine(ARM.upper.mass, [{ m: capsuleMass(ARM.upper.radius, ARM.upper.length), offset: [0, ARM.upper.length / 2, 0] }]);
    physics(upper, { motion: { mass: ARM.upper.mass, centerOfMass: props.center, inertiaDiagonal: props.inertia } });
    colliderNode(upper, 'upper arm collider', addShape({ type: 'capsule', capsule: { height: ARM.upper.length, radiusTop: ARM.upper.radius, radiusBottom: ARM.upper.radius } }), pm.steel, filter.arm, [0, ARM.upper.length / 2, 0]);
}
const shoulderFrame = node(turret, { name: 'J2 shoulder', translation: [0, ARM.shoulder - ARM.pedestal.height, 0] });
joint(shoulderFrame, node(upper, { name: 'J2 on upper arm' }), joints.shoulder);

const foreMesh = addMesh('forearm', merge([
    make(function (m) { addBox(m, ARM.fore.size, [ARM.fore.length / 2, 0, 0]); }),
    make(function (m) { addCylinder(m, ARM.fore.housing.radius, ARM.fore.housing.length, SIDES); transformMesh(m, yToZ, [0, 0, 0]); })
]), look.arm);
const fore = node(upper, { name: 'forearm', mesh: foreMesh, translation: [0, ARM.upper.length, 0] });
{
    const h = ARM.fore.housing;
    const props = combine(ARM.fore.mass, [
        { m: boxMass(ARM.fore.size), offset: [ARM.fore.length / 2, 0, 0] },
        { m: cylinderMass(h.radius, h.length), offset: [0, 0, 0], swapYZ: true }
    ]);
    physics(fore, { motion: { mass: ARM.fore.mass, centerOfMass: props.center, inertiaDiagonal: props.inertia } });
    colliderNode(fore, 'forearm collider', addShape({ type: 'box', box: { size: ARM.fore.size } }), pm.steel, filter.arm, [ARM.fore.length / 2, 0, 0]);
    // A cylinder along Z: the shape is along Y, so its node is turned by 90
    // degrees about X.
    colliderNode(fore, 'elbow housing collider', addShape({ type: 'cylinder', cylinder: { height: h.length, radiusTop: h.radius, radiusBottom: h.radius } }), pm.steel, filter.arm, null, qAxis([1, 0, 0], PI / 2));
}
const elbowFrame = node(upper, { name: 'J3 elbow', translation: [0, ARM.upper.length, 0] });
joint(elbowFrame, node(fore, { name: 'J3 on forearm' }), joints.elbow);

const handMesh = addMesh('hand', merge([
    make(function (m) { addBox(m, ARM.hand.palm, [0, ARM.hand.palmY, 0]); }),
    make(function (m) { addCylinder(m, ARM.hand.housing.radius, ARM.hand.housing.length, SIDES); transformMesh(m, yToZ, [0, 0, 0]); })
]), look.joint);
const hand = node(fore, { name: 'hand', mesh: handMesh, translation: [ARM.fore.length, 0, 0] });
{
    const h = ARM.hand.housing;
    const props = combine(ARM.hand.mass, [
        { m: boxMass(ARM.hand.palm), offset: [0, ARM.hand.palmY, 0] },
        { m: cylinderMass(h.radius, h.length), offset: [0, 0, 0], swapYZ: true }
    ]);
    physics(hand, { motion: { mass: ARM.hand.mass, centerOfMass: props.center, inertiaDiagonal: props.inertia } });
    colliderNode(hand, 'palm collider', addShape({ type: 'box', box: { size: ARM.hand.palm } }), pm.steel, filter.arm, [0, ARM.hand.palmY, 0]);
    colliderNode(hand, 'wrist housing collider', addShape({ type: 'cylinder', cylinder: { height: h.length, radiusTop: h.radius, radiusBottom: h.radius } }), pm.steel, filter.arm, null, qAxis([1, 0, 0], PI / 2));
    // The grasp point, for the program: no physics.
    node(hand, { name: 'tcp', translation: [0, ARM.tcp, 0] });
}
const wristFrame = node(fore, { name: 'J4 wrist', translation: [ARM.fore.length, 0, 0] });
joint(wristFrame, node(hand, { name: 'J4 on hand' }), joints.wrist);

const fingerMesh = addMesh('finger', make(function (m) { addBox(m, ARM.finger.size); }), look.finger);
const fingerProps = combine(ARM.finger.mass, [{ m: boxMass(ARM.finger.size), offset: [0, 0, 0] }]);
for (const side of [1, -1]) {
    const name = side > 0 ? 'left finger' : 'right finger';
    const finger = node(hand, { name: name, mesh: fingerMesh, translation: [0, ARM.finger.y, side * ARM.finger.open] });
    physics(finger, {
        motion: { mass: ARM.finger.mass, centerOfMass: fingerProps.center, inertiaDiagonal: fingerProps.inertia },
        collider: { geometry: { shape: addShape({ type: 'box', box: { size: ARM.finger.size } }) }, physicsMaterial: pm.rubber, collisionFilter: filter.arm }
    });
    // Z of both frames points to the other finger: the left frame is
    // turned half a turn about Y.
    const turn = side > 0 ? qAxis([0, 1, 0], PI) : undefined;
    const frameFields = { name: 'slide of the ' + name, translation: [0, ARM.finger.y, side * ARM.finger.open] };
    const onFingerFields = { name: 'slide on the ' + name };
    if (turn) {
        frameFields.rotation = turn;
        onFingerFields.rotation = turn;
    }
    joint(node(hand, frameFields), node(finger, onFingerFields), joints.finger);
}

// ---- The block to pick up: its collider is the convex hull of its mesh,
// and it has no mass properties, so the engine works them out from the hull.
const blockMesh = addMesh('hexagonal block', make(function (m) { addHexPrism(m, BLOCK.flats, BLOCK.height); }), look.block);
const block = node(null, { name: 'block', mesh: blockMesh, translation: [BLOCK.place[0], BLOCK.height / 2, BLOCK.place[2]], rotation: qAxis([0, 1, 0], 20 * PI / 180) });
physics(block, {
    motion: {},
    collider: { geometry: { mesh: blockMesh, convexHull: true }, physicsMaterial: pm.plastic, collisionFilter: filter.part }
});

// ---- Balls that fall on the plate: a mass, but no inertia, so the engine
// works out the inertia from the sphere. The last ball is filtered so that it
// does not touch the plate.
const ballShape = addShape({ type: 'sphere', sphere: { radius: BALL.radius } });
const plateTop = PLATE.center[1] + PLATE.size[1] / 2;
BALL.xs.forEach(function (x, i) {
    const probe = i === BALL.restitution.length;
    const mesh = addMesh(probe ? 'probe ball' : 'ball ' + BALL.restitution[i], make(function (m) { addSphere(m, BALL.radius, 24, 16); }), probe ? look.probe : look.ball[i]);
    const ball = node(null, { name: probe ? 'probe ball' : 'ball ' + BALL.restitution[i], mesh: mesh, translation: [x, plateTop + BALL.drop + BALL.radius, 0] });
    physics(ball, {
        motion: { mass: BALL.mass },
        collider: { geometry: { shape: ballShape }, physicsMaterial: probe ? pm.balls[1] : pm.balls[i], collisionFilter: probe ? filter.probe : filter.ball }
    });
});

// ---- Write ----
const bin = Buffer.concat(binary);
doc.buffers.push({ byteLength: bin.length, uri: 'robot_arm.bin' });
const json = JSON.stringify(doc, function (key, value) {
    return typeof value === 'number' && !Number.isInteger(value) ? round(value, 9) : value;
}, 1);
const dir = __dirname;
fs.writeFileSync(path.join(dir, 'robot_arm.gltf'), compact(json).replace(/\n/g, '\r\n') + '\r\n');
fs.writeFileSync(path.join(dir, 'robot_arm.bin'), bin);
console.log('robot_arm.gltf: ' + doc.nodes.length + ' nodes, ' + doc.meshes.length + ' meshes; robot_arm.bin: ' + bin.length + ' bytes');

// Puts short arrays of numbers on one line, so that the file stays readable.
function compact(text) {
    return text.replace(/\[\s+([-\d.e,\s]+?)\s+\]/g, function (all, inner) {
        return '[' + inner.split(/,\s*/).map(function (s) { return s.trim(); }).join(', ') + ']';
    });
}
