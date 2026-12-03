import { THREE, loadPhysX, physxVersion, shapeCount, PhysicsWorld, createStage, disposeObject, objectCount } from '../physx-common.js';
import { ConvexGeometry } from 'three/addons/geometries/ConvexGeometry.js';

// The glTF Physics Robot Arm sample: the page reads models/robot_arm.gltf
// with GltfPhysics, builds PhysX rigid bodies, shapes and D6 joints from its
// KHR_physics_rigid_bodies and KHR_implicit_shapes extensions, applies the
// joint drives of the file in every step, and runs programs that measure
// what PhysX does against what the numbers of the file say.
//
// glTF is right-handed with Y up, and so is three.js: the numbers of the
// file are used as they are, with nothing mirrored.
//
// The drives and PhysX step 960 times a second, as in the Babylon.js sample:
// the drives are springs and dampers worked out in each step, and the wrist
// and fingers are light. See createWorld for the gravity of the world.
const TIME_STEP = 1 / 960;
const DEG = Math.PI / 180;
const G = 9.81;
const GP = GltfPhysics;
const JS = GltfJointSpace;
const K = ArmKinematics;
const P = ArmPrograms;
// The file is shared by the samples of every stack; its buffer is found
// relative to it.
const FILE = '../../../../assets/models/gltf/robot_arm.gltf?v=20261204t';
// Shapes without a physics material in the file get the defaults of the
// specification.
const DEFAULT_MATERIAL = { staticFriction: 0.6, dynamicFriction: 0.6, restitution: 0 };
const UNFILTERED = { membership: 1, collide: 0xFFFFFFFF };
// A plane of KHR_implicit_shapes becomes a box this thick below it, and this
// wide where the plane has no size.
const PLANE = { thickness: 0.1, size: 200 };
// The moving bodies take this many position and velocity iterations of the
// solver. The joints of the arm are D6 joints between rigid bodies; with the
// default 4 and 1 the arm swung past a step of J1 by 4.3% where one body
// would by 3.8%, with 8 and 2 by 4.0%, and with 32 and 8 by 3.9%.
const ITERATIONS = [8, 2];
const SHAPE_ALPHA = 0.3;
const DEMO_START_SECONDS = 0.5;
const DEMO_PAUSE_SECONDS = 2.5;
// The camera of the Babylon.js sample: alpha, beta, radius and its target.
const CAMERA = [0.95, 1.1, 1.45, -0.08, 0.12, -0.03];
// The combine modes of the specification and of PhysX. PhysX takes, of two
// different modes, the one later in its list (max over multiply over min
// over average); the specification takes the one first in its own list.
const SPEC_COMBINES = ['average', 'minimum', 'maximum', 'multiply'];
const SCENARIOS = [
    { key: 'load', name: 'Load the file', program: function () { return P.load; },
        say: 'Bodies, shapes and joints from the file; the drives hold and move the arm.',
        label: 'Stage 1: load. The page has read the glTF file and built 11 bodies, 18 colliders, a trigger and 6 joints in PhysX. It checks their masses and inertias against the file, and every joint follows its drive.' },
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

const canvas = document.getElementById('c');
let PhysX = null;
let physics = null;
let stage;
let physicsWorld;
let root;
let viewer;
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
let running = false;
let lastFrame = null;
// Cooking parameters of PhysX that keep every side of a hull, made once.
let cooking = null;
// Scratch vectors of PhysX for the impulses of the drives, made once.
const scratch = { a: null, b: null };

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    running = false;
}

function v3(a) {
    return new THREE.Vector3(a[0], a[1], a[2]);
}

function q4(a) {
    return new THREE.Quaternion(a[0], a[1], a[2], a[3]);
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

// ---- PhysX helpers ----

function setVector(target, a) {
    target.x = a[0];
    target.y = a[1];
    target.z = a[2];
    return target;
}

// Calls use(PxTransform) with a pose { t, r } and destroys the transform.
function withPose(pose, use) {
    const p = new PhysX.PxVec3(pose.t[0], pose.t[1], pose.t[2]);
    const q = new PhysX.PxQuat(pose.r[0], pose.r[1], pose.r[2], pose.r[3]);
    const transform = new PhysX.PxTransform(p, q);
    PhysX.destroy(p);
    PhysX.destroy(q);
    try {
        return use(transform);
    } finally {
        PhysX.destroy(transform);
    }
}

// The pose of an actor; getGlobalPose() returns an object that the next
// call overwrites, so it is copied at once.
function actorPose(actor) {
    const pose = actor.getGlobalPose();
    return { t: [pose.p.x, pose.p.y, pose.p.z], r: [pose.q.x, pose.q.y, pose.q.z, pose.q.w] };
}

// The words of PhysX filter data for each collision filter of the file (and
// for colliders without one, -1). The filter shader of physx-js-webidl lets
// two shapes collide when the word0 of either meets the word1 of the other;
// it drops a pair only when neither does. So word0 is one bit for the
// filter, and word1 the bits of every filter that it collides with by the
// rule of the specification (GltfPhysics.filtersCollide): two shapes collide
// exactly when that rule says so. Past 31 filters the bit masks of the reader
// are used, with a note.
function filterWords(target) {
    const count = description.filters.length + 1;
    const words = [];
    if (count > 32) {
        target.notes.push('More than 31 collision filters: PhysX uses the bit masks of the reader, which collide when either side lets them.');
        for (let i = -1; i < description.filters.length; i++) {
            const f = i < 0 ? UNFILTERED : description.filters[i];
            words.push({ word0: f.membership >>> 0, word1: f.collide >>> 0 });
        }
        return words;
    }
    for (let i = -1; i < description.filters.length; i++) {
        let word1 = 0;
        for (let j = -1; j < description.filters.length; j++) {
            if (GP.filtersCollide(description, i, j)) {
                word1 = (word1 | (1 << (j + 1))) >>> 0;
            }
        }
        words.push({ word0: (1 << (i + 1)) >>> 0, word1: word1 });
    }
    return words;
}

function filterData(shape, words) {
    const data = new PhysX.PxFilterData(words.word0, words.word1, 0, 0);
    shape.setSimulationFilterData(data);
    PhysX.destroy(data);
}

// Whether the filter shader of PhysX lets two shapes with these words meet.
function wordsMeet(a, b) {
    return ((a.word0 & b.word1) >>> 0) !== 0 || ((b.word0 & a.word1) >>> 0) !== 0;
}

// ---- Building three.js and PhysX objects from the description ----

// A material of the glTF file, with the look of the Babylon.js sample. The
// base colour of glTF is linear, as the working colour space of three.js.
function lookOf(index, cache) {
    if (index === undefined || !description.materials[index]) {
        index = -1;
    }
    if (!cache.has(index)) {
        const m = index >= 0 ? description.materials[index] : { color: [0.8, 0.8, 0.8, 1], metallic: 0, roughness: 1, name: 'default' };
        const shine = 0.08 + 0.3 * (1 - m.roughness);
        const result = new THREE.MeshPhongMaterial({
            color: new THREE.Color().setRGB(m.color[0], m.color[1], m.color[2], THREE.LinearSRGBColorSpace),
            specular: new THREE.Color(shine, shine, shine), shininess: 48,
            transparent: m.color[3] < 1, opacity: m.color[3],
            side: m.doubleSided ? THREE.DoubleSide : THREE.FrontSide,
            // Pushed back a little in depth, so the physics shapes on the
            // surfaces stay visible.
            polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1
        });
        cache.set(index, result);
    }
    return cache.get(index);
}

// A three.js geometry of one primitive of a glTF mesh, scaled by `scale`.
function primitiveGeometry(primitive, scale) {
    const positions = Float32Array.from(primitive.positions);
    for (let i = 0; i < positions.length; i += 3) {
        positions[i] *= scale[0];
        positions[i + 1] *= scale[1];
        positions[i + 2] *= scale[2];
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geometry.setIndex(new THREE.BufferAttribute(Uint32Array.from(primitive.triangles), 1));
    if (primitive.normals && scale[0] === scale[1] && scale[1] === scale[2]) {
        geometry.setAttribute('normal', new THREE.BufferAttribute(Float32Array.from(primitive.normals), 3));
    } else {
        geometry.computeVertexNormals();
    }
    return geometry;
}

// The points of a mesh collider, scaled, and its triangles.
function meshData(meshIndex, scale) {
    const points = [];
    const triangles = [];
    for (const p of description.meshes[meshIndex].primitives) {
        const base = points.length;
        for (let i = 0; i < p.positions.length; i += 3) {
            points.push([p.positions[i] * scale[0], p.positions[i + 1] * scale[1], p.positions[i + 2] * scale[2]]);
        }
        if (p.triangles) {
            for (const index of p.triangles) {
                triangles.push(base + index);
            }
        }
    }
    return { points: points, triangles: triangles };
}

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

function cookingParams() {
    if (!cooking) {
        cooking = new PhysX.PxCookingParams(new PhysX.PxTolerancesScale());
        // Every side of a hull is kept: by default PhysX merges the sides
        // that lie within 0.7 mm of one plane.
        cooking.planeTolerance = 0;
    }
    return cooking;
}

// A convex mesh of PhysX: the convex hull of `points`.
function convexMesh(points) {
    const array = new PhysX.PxArray_PxVec3();
    const point = new PhysX.PxVec3(0, 0, 0);
    for (const p of points) {
        array.pushBack(setVector(point, p));
    }
    const desc = new PhysX.PxConvexMeshDesc();
    desc.points.count = array.size();
    desc.points.stride = 12;
    desc.points.data = array.begin();
    // PxConvexFlag::eCOMPUTE_CONVEX
    const flags = new PhysX.PxConvexFlags(1 << 1);
    desc.flags = flags;
    const mesh = PhysX.PxTopLevelFunctions.prototype.CreateConvexMesh(cookingParams(), desc);
    PhysX.destroy(flags);
    PhysX.destroy(desc);
    PhysX.destroy(array);
    PhysX.destroy(point);
    if (!mesh) {
        throw new Error('PhysX could not cook a convex hull of ' + points.length + ' points.');
    }
    return mesh;
}

// A triangle mesh of PhysX.
function triangleMesh(points, triangles) {
    const array = new PhysX.PxArray_PxVec3();
    const point = new PhysX.PxVec3(0, 0, 0);
    for (const p of points) {
        array.pushBack(setVector(point, p));
    }
    const indices = new PhysX.PxArray_PxU32();
    for (const index of triangles) {
        indices.pushBack(index);
    }
    const desc = new PhysX.PxTriangleMeshDesc();
    desc.points.count = array.size();
    desc.points.stride = 12;
    desc.points.data = array.begin();
    desc.triangles.count = triangles.length / 3;
    desc.triangles.stride = 12;
    desc.triangles.data = indices.begin();
    const mesh = PhysX.PxTopLevelFunctions.prototype.CreateTriangleMesh(cookingParams(), desc);
    PhysX.destroy(desc);
    PhysX.destroy(array);
    PhysX.destroy(indices);
    PhysX.destroy(point);
    if (!mesh) {
        throw new Error('PhysX could not cook a triangle mesh of ' + triangles.length / 3 + ' triangles.');
    }
    return mesh;
}

// The geometry of PhysX for a collider or trigger of the description, in
// the space of its node (scale included), and what the physics viewer draws.
// Boxes, spheres and capsules are the shapes of PhysX itself, exact to their
// size. PhysX has no cylinder: a cylinder, and a capsule with two radii, are
// convex hulls of points around them. A PhysX capsule lies along X, and is
// turned onto Y. A mesh on a moving body is its convex hull: PhysX does not
// simulate a triangle mesh on a dynamic body.
function physxGeometry(entry, moving, notes) {
    const shape = entry.shape;
    if (shape.type === 'box') {
        return { geometry: new PhysX.PxBoxGeometry(shape.size[0] / 2, shape.size[1] / 2, shape.size[2] / 2), draw: { type: 'box', size: shape.size } };
    }
    if (shape.type === 'sphere') {
        return { geometry: new PhysX.PxSphereGeometry(shape.radius), draw: { type: 'sphere', radius: shape.radius } };
    }
    if (shape.type === 'capsule' && Math.abs(shape.radiusTop - shape.radiusBottom) < 1e-9) {
        return { geometry: new PhysX.PxCapsuleGeometry(shape.radiusTop, shape.height / 2), turn: [0, 0, Math.SQRT1_2, Math.SQRT1_2],
            draw: { type: 'capsule', radius: shape.radiusTop, height: shape.height } };
    }
    if (shape.type === 'capsule' || shape.type === 'cylinder') {
        notes.push(entry.name + ': ' + (shape.type === 'capsule' ? 'a capsule with two radii' : 'a cylinder') + ' is the convex hull of points around ' +
            (shape.type === 'capsule' ? 'its two ends' : 'it') + ' (PhysX has no ' + (shape.type === 'capsule' ? 'tapered capsule' : 'cylinder') + ').');
        const points = taperedPoints(shape);
        const mesh = convexMesh(points);
        return { geometry: new PhysX.PxConvexMeshGeometry(mesh), mesh: mesh, draw: { type: 'hull', points: points } };
    }
    if (shape.type === 'plane') {
        notes.push(entry.name + ': a plane is a box ' + PLANE.thickness + ' m thick below it' + (shape.doubleSided ? ', so only its top side collides' : '') + '.');
        const size = [shape.sizeX || PLANE.size, PLANE.thickness, shape.sizeZ || PLANE.size];
        return { geometry: new PhysX.PxBoxGeometry(size[0] / 2, size[1] / 2, size[2] / 2), offset: [0, -PLANE.thickness / 2, 0], draw: { type: 'box', size: size } };
    }
    if (shape.type === 'hull' || shape.type === 'mesh') {
        const data = meshData(entry.mesh, shape.scale);
        if (shape.type === 'mesh' && !moving) {
            const mesh = triangleMesh(data.points, data.triangles);
            return { geometry: new PhysX.PxTriangleMeshGeometry(mesh), mesh: mesh, draw: { type: 'mesh', points: data.points, triangles: data.triangles } };
        }
        if (shape.type === 'mesh') {
            notes.push(entry.name + ': a triangle mesh on a moving body is its convex hull in PhysX.');
        }
        const mesh = convexMesh(data.points);
        return { geometry: new PhysX.PxConvexMeshGeometry(mesh), mesh: mesh, draw: { type: 'hull', points: data.points } };
    }
    throw new Error('Unknown shape type ' + shape.type);
}

function physxCombine(name) {
    // A material without a combine mode leaves it to the other: average is
    // the first mode of PhysX, which any other mode overrides.
    const C = PhysX.PxCombineModeEnum;
    return { average: C.eAVERAGE, minimum: C.eMIN, maximum: C.eMAX, multiply: C.eMULTIPLY }[name || 'average'];
}

// A PhysX material for a physics material of the file (or the defaults),
// shared by the colliders that use it.
function materialOf(entry, target) {
    const key = entry.material === undefined ? -1 : entry.material;
    if (!target.materials.has(key)) {
        const m = key < 0 ? DEFAULT_MATERIAL : description.physicsMaterials[key];
        const result = physics.createMaterial(m.staticFriction, m.dynamicFriction, m.restitution);
        result.setFrictionCombineMode(physxCombine(m.frictionCombine));
        result.setRestitutionCombineMode(physxCombine(m.restitutionCombine));
        physicsWorld.ownMaterials.push(result);
        target.materials.set(key, result);
    }
    return target.materials.get(key);
}

// A shape of PhysX for a collider or trigger, attached to `actor` at the
// pose `local` of its node in the actor. Returns what the viewer draws.
function addShape(actor, entry, local, owner, target, moving) {
    const built = physxGeometry(entry, moving, target.notes);
    const flags = entry.trigger ? new PhysX.PxShapeFlags(PhysX.PxShapeFlagEnum.eTRIGGER_SHAPE | PhysX.PxShapeFlagEnum.eVISUALIZATION) : null;
    const shape = flags ? physics.createShape(built.geometry, materialOf(entry, target), true, flags)
        : physics.createShape(built.geometry, materialOf(entry, target), true);
    if (flags) {
        PhysX.destroy(flags);
    }
    let pose = local;
    if (built.offset) {
        pose = GP.composePose(pose, { t: built.offset, r: [0, 0, 0, 1] });
    }
    const shapePose = built.turn ? GP.composePose(pose, { t: [0, 0, 0], r: built.turn }) : pose;
    withPose(shapePose, function (transform) { shape.setLocalPose(transform); });
    const filter = entry.filter === undefined ? -1 : entry.filter;
    filterData(shape, target.filterWords[filter + 1]);
    actor.attachShape(shape);
    // The actor holds the shape now, and the shape holds its mesh.
    shape.release();
    if (built.mesh) {
        built.mesh.release();
    }
    PhysX.destroy(built.geometry);
    target.shapeInfo.set(shape.ptr, { owner: owner, filter: filter, entry: entry });
    return { shape: shape, draw: built.draw, pose: pose, entry: entry };
}

// The bodies, static colliders, triggers, joints and meshes of the
// description.
function buildWorld() {
    const notes = [];
    const looks = new Map();
    const result = {
        bodies: [], statics: [], triggers: [], joints: [], massProps: [], meshes: [], notes: notes,
        triggerOf: new Map(), staticOf: new Map(), shapeInfo: new Map(), materials: new Map(), jointState: [],
        // Bodies with a gravity factor other than 1, which PhysX does not have.
        weighted: [], kinematic: [], combine: null, pageFiltered: 0, filterWords: null
    };
    result.filterWords = filterWords(result);
    // Moving bodies.
    description.bodies.forEach(function (desc) {
        const kinematic = desc.kinematic || desc.mass === Infinity;
        if (desc.mass === Infinity && !desc.kinematic) {
            notes.push(desc.name + ': an infinite mass makes a body that PhysX moves only by its velocity (kinematic).');
        }
        const actor = withPose(desc.pose, function (transform) { return physics.createRigidDynamic(transform); });
        if (kinematic) {
            actor.setRigidBodyFlag(PhysX.PxRigidBodyFlagEnum.eKINEMATIC, true);
        }
        const node = new THREE.Group();
        node.name = desc.name;
        root.add(node);
        const record = { name: desc.name, actor: actor, node: node, kinematic: kinematic, shapes: [], index: desc.index };
        const entries = desc.colliders.map(function (i) { return description.colliders[i]; })
            .concat(description.triggers.filter(function (t) { return t.body === desc.index && t.shape; }));
        for (const entry of entries) {
            record.shapes.push(addShape(actor, entry, entry.local, desc.index, result, !kinematic));
            if (entry.trigger) {
                result.triggerOf.set(record.shapes[record.shapes.length - 1].shape.ptr, GP.triggerOwner(description, entry.index));
            }
        }
        physicsWorld.scene.addActor(actor);
        physicsWorld.owned.push(actor);
        // Mass properties: those of the file where it has them, the rest from
        // the shapes as PhysX works them out (with a density of 1000 kg/m3).
        // PhysX takes an inertia in kg m2, and 0 for an infinite moment.
        let computed = { mass: 1, centerOfMass: [0, 0, 0], inertia: [1, 1, 1], inertiaOrientation: [0, 0, 0, 1] };
        if (record.shapes.some(function (s) { return !s.entry.trigger; })) {
            PhysX.PxRigidBodyExt.prototype.updateMassAndInertia(actor, 1000);
            computed = massPropertiesOf(actor);
        }
        const mass = desc.mass !== undefined && isFinite(desc.mass) ? desc.mass : computed.mass;
        let inertia = computed.inertia.map(function (v) { return v * mass / computed.mass; });
        let orientation = computed.inertiaOrientation;
        if (desc.inertiaDiagonal) {
            inertia = desc.inertiaDiagonal.slice();
            orientation = desc.inertiaOrientation ? desc.inertiaOrientation.slice() : [0, 0, 0, 1];
        }
        const centerOfMass = desc.centerOfMass ? desc.centerOfMass.slice() : computed.centerOfMass;
        if (!kinematic) {
            actor.setMass(mass);
            const moments = new PhysX.PxVec3(0, 0, 0);
            actor.setMassSpaceInertiaTensor(setVector(moments, inertia.map(function (v) { return isFinite(v) ? v : 0; })));
            PhysX.destroy(moments);
            withPose({ t: centerOfMass, r: orientation }, function (transform) { actor.setCMassLocalPose(transform); });
            actor.setLinearDamping(0);
            actor.setAngularDamping(0);
            // It never sleeps, as the Havok bodies of the Babylon.js sample.
            actor.setSleepThreshold(0);
            actor.setSolverIterationCounts(ITERATIONS[0], ITERATIONS[1]);
            if (desc.gravityFactor !== 1) {
                actor.setActorFlag(PhysX.PxActorFlagEnum.eDISABLE_GRAVITY, true);
                result.weighted.push({ actor: actor, factor: desc.gravityFactor });
            }
            const v = new PhysX.PxVec3(0, 0, 0);
            actor.setLinearVelocity(setVector(v, desc.linearVelocity));
            actor.setAngularVelocity(setVector(v, desc.angularVelocity));
            PhysX.destroy(v);
        } else {
            // A kinematic body moves by its velocity: before every step it
            // is sent to where that velocity takes it (see moveKinematic).
            result.kinematic.push({ actor: actor, linear: desc.linearVelocity.slice(), angular: desc.angularVelocity.slice(), pose: { t: desc.pose.t.slice(), r: desc.pose.r.slice() } });
        }
        record.computed = computed;
        result.bodies.push(record);
        result.massProps.push(kinematic
            ? { mass: Infinity, centerOfMass: centerOfMass, inertia: [Infinity, Infinity, Infinity], inertiaOrientation: orientation }
            : massPropertiesOf(actor));
    });
    // Static colliders and triggers: one static actor each, at the pose of
    // its node.
    const staticActor = function (entry, list) {
        const actor = withPose(entry.local, function (transform) { return physics.createRigidStatic(transform); });
        const node = new THREE.Group();
        node.name = entry.name;
        root.add(node);
        const record = { name: entry.name, actor: actor, node: node, shapes: [], entry: entry };
        record.shapes.push(addShape(actor, entry, { t: [0, 0, 0], r: [0, 0, 0, 1] }, -1, result, false));
        physicsWorld.scene.addActor(actor);
        physicsWorld.owned.push(actor);
        list.push(record);
        return record;
    };
    description.colliders.filter(function (c) { return c.body === -1; }).forEach(function (entry) {
        result.staticOf.set(entry.index, { actor: staticActor(entry, result.statics).actor, entry: entry });
    });
    description.triggers.forEach(function (entry) {
        if (entry.compound) {
            return;
        }
        if (entry.body === -1) {
            const record = staticActor(entry, result.triggers);
            result.triggerOf.set(record.shapes[0].shape.ptr, GP.triggerOwner(description, entry.index));
        } else {
            result.triggers.push({ node: result.bodies[entry.body].node, actor: result.bodies[entry.body].actor, entry: entry, shapes: [] });
        }
    });
    // Joints, after the actors, so that they are released first.
    description.joints.forEach(function (joint) {
        result.joints.push(buildJoint(joint, result, notes));
        result.jointState.push(null);
    });
    // Meshes of the nodes, on their bodies.
    description.meshNodes.forEach(function (entry) {
        const mesh = description.meshes[entry.mesh];
        mesh.primitives.forEach(function (primitive, i) {
            if (!primitive.triangles) {
                return;
            }
            const m = new THREE.Mesh(primitiveGeometry(primitive, entry.local.s), lookOf(primitive.material, looks));
            m.name = description.nodes[entry.node].name + (i ? ' ' + i : '');
            m.position.copy(v3(entry.local.t));
            m.quaternion.copy(q4(entry.local.r));
            // Moving bodies cast shadows; everything takes them.
            m.castShadow = entry.body >= 0;
            m.receiveShadow = true;
            (entry.body >= 0 ? result.bodies[entry.body].node : root).add(m);
            result.meshes.push(m);
        });
    });
    result.combine = combineReport(result);
    for (const line of result.combine.notes) {
        notes.push(line);
    }
    return result;
}

// Mass, centre of mass, principal moments (kg m2; Infinity where PhysX has
// 0) and the orientation of the principal axes of an actor, as PhysX has them.
function massPropertiesOf(actor) {
    const mass = actor.getMass();
    const frame = actor.getCMassLocalPose();
    const centerOfMass = [frame.p.x, frame.p.y, frame.p.z];
    const inertiaOrientation = [frame.q.x, frame.q.y, frame.q.z, frame.q.w];
    const moments = actor.getMassSpaceInertiaTensor();
    const inertia = [moments.x, moments.y, moments.z].map(function (v) { return v > 0 ? v : Infinity; });
    return { mass: mass, centerOfMass: centerOfMass, inertia: inertia, inertiaOrientation: inertiaOrientation };
}

// What PhysX gives every pair of colliders that can touch, against the rule
// of the specification. PhysX combines two materials by one mode: of two
// different modes, the one later in its list (average, min, multiply, max).
// The specification takes the one first in its own list (average, minimum,
// maximum, multiply). The page gives each material its own mode, and a
// material without one the first mode of PhysX, so that the other decides;
// a pair whose two materials name different modes would differ, and is named.
function combineReport(target) {
    const physxMode = function (a, b) { return Math.max(physxCombine(a), physxCombine(b)); };
    const physxValue = function (mode, a, b) {
        const C = PhysX.PxCombineModeEnum;
        if (mode === C.eMIN) return Math.min(a, b);
        if (mode === C.eMAX) return Math.max(a, b);
        if (mode === C.eMULTIPLY) return a * b;
        return (a + b) / 2;
    };
    const entries = description.colliders;
    const out = { pairs: 0, mismatches: [], notes: [] };
    for (let i = 0; i < entries.length; i++) {
        for (let j = i + 1; j < entries.length; j++) {
            const a = entries[i], b = entries[j];
            if ((a.body === b.body) || !GP.filtersCollide(description, a.filter === undefined ? -1 : a.filter, b.filter === undefined ? -1 : b.filter)) {
                continue;
            }
            const ma = a.material === undefined ? DEFAULT_MATERIAL : description.physicsMaterials[a.material];
            const mb = b.material === undefined ? DEFAULT_MATERIAL : description.physicsMaterials[b.material];
            const spec = GP.contactValues(Object.assign({}, DEFAULT_MATERIAL, ma), Object.assign({}, DEFAULT_MATERIAL, mb));
            const fm = physxMode(ma.frictionCombine, mb.frictionCombine);
            const rm = physxMode(ma.restitutionCombine, mb.restitutionCombine);
            const got = {
                staticFriction: physxValue(fm, ma.staticFriction, mb.staticFriction),
                dynamicFriction: physxValue(fm, ma.dynamicFriction, mb.dynamicFriction),
                restitution: physxValue(rm, ma.restitution, mb.restitution)
            };
            out.pairs++;
            const off = ['staticFriction', 'dynamicFriction', 'restitution'].filter(function (key) { return Math.abs(got[key] - spec[key]) > 1e-9; });
            if (off.length) {
                out.mismatches.push({ a: a.name, b: b.name, keys: off, spec: spec, physx: got });
            }
        }
    }
    if (out.mismatches.length) {
        out.notes.push(out.mismatches.length + ' pairs of colliders combine their materials differently in PhysX than by the specification, such as ' +
            out.mismatches[0].a + ' and ' + out.mismatches[0].b + ' (' + out.mismatches[0].keys.join(', ') + ').');
    }
    // The frictions and restitutions that PhysX has for each material, read back.
    target.materials.forEach(function (m, key) {
        const file = key < 0 ? DEFAULT_MATERIAL : description.physicsMaterials[key];
        if (Math.abs(m.getStaticFriction() - file.staticFriction) > 1e-6 || Math.abs(m.getRestitution() - file.restitution) > 1e-6 ||
            m.getFrictionCombineMode() !== physxCombine(file.frictionCombine) || m.getRestitutionCombineMode() !== physxCombine(file.restitutionCombine)) {
            out.mismatches.push({ material: key });
        }
    });
    return out;
}

// A PhysX D6 joint for a joint of the description. PhysX measures the twist
// about the X axis of its frames, over the widest range, so the frame axis of
// a joint that turns about one axis becomes X; the axes of the limits move
// with it (Y and Z are the two swing axes), as in the Babylon.js sample.
function buildJoint(joint, target, notes) {
    const A = PhysX.PxD6AxisEnum;
    const M = PhysX.PxD6MotionEnum;
    const locked = function (kind, i) {
        return joint.limits.some(function (l) {
            return l.kind === kind && l.axes.indexOf(i) >= 0 && l.min === 0 && l.max === 0 && l.stiffness === undefined;
        });
    };
    const free = [0, 1, 2].filter(function (i) { return !locked('angular', i); });
    const k = free.length === 1 ? free[0] : 0;
    const unit = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    // The rotation that takes the X, Y and Z axes of PhysX to the axes k,
    // k + 1 and k + 2 of the frame.
    const turn = GP.Q.fromColumns(unit[k], unit[(k + 1) % 3], unit[(k + 2) % 3]);
    const physxAxis = function (kind, i) {
        const j = (i - k + 3) % 3;
        return kind === 'linear' ? [A.eX, A.eY, A.eZ][j] : [A.eTWIST, A.eSWING1, A.eSWING2][j];
    };
    // What each axis of PhysX gets: free, locked, or limited with a range
    // and a spring.
    const axes = new Map();
    let distance = null;
    const add = function (axis, min, max, limit) {
        if (axes.has(axis)) {
            notes.push(joint.name + ': an axis has two limits; the last one counts.');
        }
        let lower = min === undefined ? -Infinity : min;
        let upper = max === undefined ? Infinity : max;
        if (lower === 0 && upper === 0 && limit.stiffness === undefined) {
            axes.set(axis, { motion: 'locked' });
            return;
        }
        // A soft limit at zero keeps a small range, so it stays soft.
        if (lower === 0 && upper === 0) {
            lower = -1e-6;
            upper = 1e-6;
        }
        axes.set(axis, { motion: 'limited', lower: lower, upper: upper, stiffness: limit.stiffness || 0, damping: limit.stiffness === undefined ? 0 : limit.damping });
    };
    for (const limit of joint.limits) {
        const zero = limit.max === 0 && (limit.min === undefined || limit.min === 0);
        if (limit.axes.length === 1) {
            add(physxAxis(limit.kind, limit.axes[0]), limit.min, limit.max, limit);
        } else if (limit.kind === 'linear' && limit.axes.length === 3 && !zero) {
            // A distance: PhysX limits the distance from above only.
            if (limit.min > 0) {
                notes.push(joint.name + ': a distance limit of PhysX has no minimum; ' + limit.min + ' m is ignored.');
            }
            distance = { max: limit.max === undefined ? Infinity : limit.max, stiffness: limit.stiffness || 0, damping: limit.stiffness === undefined ? 0 : limit.damping };
        } else if (zero) {
            for (const i of limit.axes) {
                add(physxAxis(limit.kind, i), 0, 0, limit);
            }
        } else {
            notes.push(joint.name + ': a ' + limit.axes.length + 'D ' + limit.kind + ' limit is a range on each axis (a box, not a ' +
                (limit.kind === 'linear' ? 'cylinder' : 'cone') + ').');
            const reach = Math.max(Math.abs(limit.min || 0), Math.abs(limit.max === undefined ? 0 : limit.max));
            for (const i of limit.axes) {
                add(physxAxis(limit.kind, i), limit.max === undefined ? undefined : -reach, limit.max === undefined ? undefined : reach, limit);
            }
        }
    }
    // A side without a body is the static actor of the piece its frame is
    // on, so that enableCollision false keeps the joint from rubbing on it;
    // without static colliders it is the world (no actor).
    const side = function (body, pieces, frame) {
        if (body >= 0) {
            return { actor: target.bodies[body].actor, frame: frame };
        }
        if (pieces.length) {
            const piece = target.staticOf.get(pieces[0]);
            if (pieces.length > 1 && !joint.enableCollision) {
                notes.push(joint.name + ': its frame is on ' + pieces.length + ' static colliders; it does not collide with ' + piece.entry.name + ' only.');
            }
            return { actor: piece.actor, frame: GP.relativePose(piece.entry.local, frame) };
        }
        return { actor: null, frame: frame };
    };
    const a = side(joint.bodyA, joint.staticA, joint.frameA);
    const b = side(joint.bodyB, joint.staticB, joint.frameB);
    const turned = function (frame) { return { t: frame.t, r: GP.Q.multiply(frame.r, turn) }; };
    const d6 = withPose(turned(a.frame), function (poseA) {
        return withPose(turned(b.frame), function (poseB) {
            return PhysX.PxTopLevelFunctions.prototype.D6JointCreate(physics, a.actor, poseA, b.actor, poseB);
        });
    });
    // PhysX joints do not collide their two actors unless asked to.
    d6.setConstraintFlag(PhysX.PxConstraintFlagEnum.eCOLLISION_ENABLED, joint.enableCollision);
    const BIG = 1e10;
    const spring = function (entry) { return new PhysX.PxSpring(entry.stiffness, entry.damping); };
    const swing = { y: null, z: null };
    for (const name of ['eX', 'eY', 'eZ', 'eTWIST', 'eSWING1', 'eSWING2']) {
        const axis = A[name];
        const entry = axes.get(axis);
        const motion = !entry ? M.eFREE : entry.motion === 'locked' ? M.eLOCKED : M.eLIMITED;
        d6.setMotion(axis, motion);
        if (!entry || entry.motion !== 'limited') {
            continue;
        }
        const s = spring(entry);
        if (name === 'eX' || name === 'eY' || name === 'eZ') {
            const pair = new PhysX.PxJointLinearLimitPair(Math.max(entry.lower, -BIG), Math.min(entry.upper, BIG), s);
            d6.setLinearLimit(axis, pair);
            PhysX.destroy(pair);
        } else if (name === 'eTWIST') {
            const pair = new PhysX.PxJointAngularLimitPair(Math.max(entry.lower, -2 * Math.PI + 1e-3), Math.min(entry.upper, 2 * Math.PI - 1e-3), s);
            d6.setTwistLimit(pair);
            PhysX.destroy(pair);
        } else {
            swing[name === 'eSWING1' ? 'y' : 'z'] = entry;
        }
        PhysX.destroy(s);
    }
    if (swing.y || swing.z) {
        // Each swing axis has its own range: the pyramid limit of PhysX.
        const range = function (entry) { return entry ? [Math.max(entry.lower, -Math.PI + 1e-3), Math.min(entry.upper, Math.PI - 1e-3)] : [-Math.PI + 1e-3, Math.PI - 1e-3]; };
        const y = range(swing.y), z = range(swing.z);
        const s = spring(swing.y || swing.z);
        const pyramid = new PhysX.PxJointLimitPyramid(y[0], y[1], z[0], z[1], s);
        d6.setPyramidSwingLimit(pyramid);
        PhysX.destroy(pyramid);
        PhysX.destroy(s);
    }
    if (distance) {
        for (const axis of [A.eX, A.eY, A.eZ]) {
            d6.setMotion(axis, M.eLIMITED);
        }
        const s = spring(distance);
        const limit = new PhysX.PxJointLinearLimit(Math.min(distance.max, BIG), s);
        d6.setDistanceLimit(limit);
        PhysX.destroy(limit);
        PhysX.destroy(s);
    }
    physicsWorld.owned.push(d6);
    return d6;
}

// ---- Drives ----

function bodyPoses() {
    return world.bodies.map(function (b) { return actorPose(b.actor); });
}

// Velocities of the centres of mass, as PhysX has them.
function bodyVelocities() {
    return world.bodies.map(function (b) {
        const v = b.actor.getLinearVelocity();
        const linear = [v.x, v.y, v.z];
        const w = b.actor.getAngularVelocity();
        return { linear: linear, angular: [w.x, w.y, w.z] };
    });
}

// The force of every drive from the state before the step, applied as
// impulses for the step: on the connected body along (or about) the drive
// axis, and the opposite on the body of the joint frame.
function applyDrives(dt) {
    const poses = bodyPoses();
    const velocities = bodyVelocities();
    const impulseMode = PhysX.PxForceModeEnum.eIMPULSE;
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
            const impulse = GP.V.scale(axes[drive.axis], out.force * dt);
            const a = joint.bodyA < 0 ? null : world.bodies[joint.bodyA];
            const b = joint.bodyB < 0 ? null : world.bodies[joint.bodyB];
            for (const [body, sign, point] of [[b, 1, frames.b.t], [a, -1, frames.a.t]]) {
                if (!body || body.kinematic) {
                    continue;
                }
                setVector(scratch.a, GP.V.scale(impulse, sign));
                if (angular) {
                    body.actor.addTorque(scratch.a, impulseMode, true);
                } else {
                    PhysX.PxRigidBodyExt.prototype.addForceAtPos(body.actor, scratch.a, setVector(scratch.b, point), impulseMode, true);
                }
            }
        }
        world.jointState[j] = { positions: positions, rates: rates, forces: forces };
    });
}

// Kinematic bodies go where their velocity takes them in the step, and
// bodies with a gravity factor take their own gravity.
function moveBodies(dt) {
    for (const body of world.kinematic) {
        const w = body.angular;
        const speed = GP.V.length(w);
        body.pose.t = GP.V.add(body.pose.t, GP.V.scale(body.linear, dt));
        if (speed > 0) {
            body.pose.r = GP.Q.normalize(GP.Q.multiply(GP.Q.axisAngle(GP.V.scale(w, 1 / speed), speed * dt), body.pose.r));
        }
        withPose(body.pose, function (transform) { body.actor.setKinematicTarget(transform); });
    }
    for (const body of world.weighted) {
        setVector(scratch.a, [0, -G * body.factor, 0]);
        body.actor.addForce(scratch.a, PhysX.PxForceModeEnum.eACCELERATION, true);
    }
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
    const gap = GP.V.length(GP.V.sub(pads[0].centre, pads[1].centre)) - (pads[0].thickness + pads[1].thickness) / 2;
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
            radius: collider.shape.radius, start: b.pose.t[1], vy: 0, falling: false, impacts: 0, apex: null, lowest: Infinity, impactSpeeds: [] };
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
// PhysX integrates (velocity first, then position).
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
            world.statics.length + ' static colliders are static actors of their own.');
        let worstMass = 0, worstInertia = 0;
        description.bodies.forEach(function (desc, i) {
            if (world.bodies[i].kinematic) {
                return;
            }
            const props = massPropertiesOf(world.bodies[i].actor);
            if (desc.mass !== undefined && isFinite(desc.mass)) {
                worstMass = Math.max(worstMass, Math.abs(props.mass - desc.mass) / desc.mass);
            }
            if (desc.inertiaDiagonal) {
                props.inertia.forEach(function (v, k) {
                    worstInertia = Math.max(worstInertia, Math.abs(v - desc.inertiaDiagonal[k]) / desc.inertiaDiagonal[k]);
                });
            }
        });
        result('Mass and inertia in PhysX against the file: largest difference ' + (worstMass * 100).toExponential(1) + '% and ' + (worstInertia * 100).toExponential(1) + '%.');
        if (worstMass > 1e-5 || worstInertia > 1e-5) {
            problems.push('Mass properties in PhysX differ from the file');
        }
        // The block has no mass in the file: PhysX takes 1000 kg/m3 times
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
            const mass = world.massProps[stats.block].mass;
            result('Block without mass in the file: PhysX gives ' + (mass * 1000).toFixed(2) + ' g; 1000 kg/m3 times the volume of its mesh is ' + (volume * 1e6).toFixed(2) + ' g.');
            if (Math.abs(mass - 1000 * volume) / (1000 * volume) > 0.01) {
                problems.push('The block mass is not that of its volume');
            }
        }
        // The balls have a mass but no inertia: PhysX scales the inertia of
        // a sphere, 2/5 m r^2.
        const ball = stats.balls[0];
        if (ball) {
            const props = world.massProps[ball.body];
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
            // PhysX does not take energy out of the chain of joints, as Havok
            // does: the arm swings past by about as much as one body would.
            if (Math.abs(measured.overshoot - theory.overshoot) > 0.01 || Math.abs(measured.peakTime - theory.peakTime) > 0.1 * theory.peakTime ||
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
        // An impact is falling first and rising later. PhysX gives a ball
        // the velocity of its bounce in the step of the impact; Havok stops
        // it there and gives that velocity in the next step.
        if (vy < -0.05) {
            ball.falling = true;
        } else if (vy > 0.05 && ball.falling) {
            ball.falling = false;
            ball.impacts++;
            ball.impactSpeeds.push([ball.vy, vy]);
        }
        if (ball.impacts === 1 && ball.vy > 0 && vy <= 0 && ball.apex === null) {
            ball.apex = y;
        }
        ball.vy = vy;
    }
}

// One step of the drives and the program, before each step of PhysX.
function control(dt) {
    if (arm) {
        if (autoDemo && task.state === 'IDLE' && physicsTicks * TIME_STEP >= DEMO_START_SECONDS) {
            runProgram();
        }
        task.update(dt);
        updateTargets(dt, bodyPoses());
    }
    applyDrives(dt);
    moveBodies(dt);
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

// Trigger events of PhysX: a pair is reported when a shape starts and stops
// overlapping a trigger shape, after the filter shader, with the filter of
// the trigger (see filterWords). The page checks the rule of the
// specification again and counts what it would have to drop (pageFiltered:
// none).
function onTrigger(pairsPointer, count) {
    const helpers = PhysX.NativeArrayHelpers.prototype;
    for (let i = 0; i < count; i++) {
        const pair = helpers.getTriggerPairAt(pairsPointer, i);
        if (pair.flags.isSet(PhysX.PxTriggerPairFlagEnum.eREMOVED_SHAPE_TRIGGER) || pair.flags.isSet(PhysX.PxTriggerPairFlagEnum.eREMOVED_SHAPE_OTHER)) {
            continue;
        }
        const triggerPtr = pair.triggerShape.ptr;
        const trigger = world.triggerOf.get(triggerPtr);
        const self = world.shapeInfo.get(triggerPtr);
        const other = world.shapeInfo.get(pair.otherShape.ptr);
        if (trigger === undefined || !other) {
            continue;
        }
        if (!GP.filtersCollide(description, self.filter, other.filter)) {
            world.pageFiltered++;
            continue;
        }
        const status = pair.status;
        const type = status === PhysX.PxPairFlagEnum.eNOTIFY_TOUCH_FOUND ? 'TRIGGER_ENTERED' : status === PhysX.PxPairFlagEnum.eNOTIFY_TOUCH_LOST ? 'TRIGGER_EXITED' : null;
        if (!type) {
            continue;
        }
        const body = other.owner;
        stats.events.push({ type: type, trigger: trigger, body: body, time: physicsTicks * TIME_STEP });
        const inside = stats.inside.get(trigger) || new Set();
        if (type === 'TRIGGER_ENTERED') {
            inside.add(body);
        } else {
            inside.delete(body);
        }
        stats.inside.set(trigger, inside);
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
    // The world has the gravity of the Earth, and every body takes it once.
    // The Babylon.js sample needs a millionth of gravity in its world, which
    // every body takes a million times over, because Havok slows bodies in
    // joints that move slowly. PhysX does not: with gravity in the world the
    // arm sags as gravity torque / stiffness says (see Stage 3), and a
    // released arm swings freely.
    physicsWorld = new PhysicsWorld(-G, TIME_STEP);
    physicsWorld.eventCallback.onTrigger = onTrigger;
    root = new THREE.Group();
    stage.scene.add(root);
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
    viewer = createViewer();
    physicsWorld.before.push(control);
}

// What is drawn besides the file: where the program wants the grasp point,
// and the trigger, green while a part is inside. Neither is a body.
function createDisplay() {
    const result = {};
    result.target = new THREE.Mesh(new THREE.SphereGeometry(0.008, 12, 8), new THREE.MeshBasicMaterial({ color: new THREE.Color('#16a34a'), depthTest: false }));
    result.target.renderOrder = 10;
    result.target.visible = false;
    root.add(result.target);
    result.zones = world.triggers.filter(function (t) { return t.entry.shape && t.entry.shape.type === 'box'; }).map(function (t) {
        const size = t.entry.shape.size;
        const look = new THREE.MeshPhongMaterial({ color: new THREE.Color('#94a3b8'), transparent: true, opacity: 0.25, depthWrite: false });
        const box = new THREE.Mesh(new THREE.BoxGeometry(size[0], size[1], size[2]), look);
        box.name = 'trigger-' + t.entry.name;
        if (t.entry.body >= 0) {
            box.position.copy(v3(t.entry.local.t));
            box.quaternion.copy(q4(t.entry.local.r));
            t.node.add(box);
        } else {
            box.position.copy(v3(t.entry.local.t));
            box.quaternion.copy(q4(t.entry.local.r));
            root.add(box);
        }
        return { mesh: box, look: look, trigger: GP.triggerOwner(description, t.entry.index) };
    });
    // A grid of 10 cm on the floor.
    const points = [];
    for (let i = -10; i <= 10; i++) {
        points.push(i / 10, 0.001, -1, i / 10, 0.001, 1, -1, 0.001, i / 10, 1, 0.001, i / 10);
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.Float32BufferAttribute(points, 3));
    root.add(new THREE.LineSegments(geometry, new THREE.LineBasicMaterial({ color: new THREE.Color('#7d8da1') })));
    return result;
}

function updateDisplay() {
    display.target.visible = Boolean(command.tcp) && task.busy;
    if (command.tcp) {
        display.target.position.copy(v3(command.tcp));
    }
    for (const zone of display.zones) {
        const inside = stats.inside.get(zone.trigger);
        const full = inside && inside.size > 0;
        zone.look.color.set(full ? '#16a34a' : '#94a3b8');
        zone.look.opacity = full ? 0.4 : 0.25;
    }
}

// ---- The physics viewer: the collision shapes of every body ----

function shapeGeometry(draw) {
    if (draw.type === 'box') {
        return new THREE.BoxGeometry(draw.size[0], draw.size[1], draw.size[2]);
    }
    if (draw.type === 'sphere') {
        return new THREE.SphereGeometry(draw.radius, 16, 12);
    }
    if (draw.type === 'capsule') {
        return new THREE.CapsuleGeometry(draw.radius, draw.height, 4, 16);
    }
    if (draw.type === 'hull') {
        return new ConvexGeometry(draw.points.map(v3));
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.Float32BufferAttribute(draw.points.flat(), 3));
    geometry.setIndex(draw.triangles);
    return geometry;
}

function createViewer() {
    return {
        material: new THREE.MeshBasicMaterial({ color: 0xffffff, wireframe: true, transparent: true, opacity: SHAPE_ALPHA, depthWrite: false }),
        entries: new Map()
    };
}

function showShapes(record) {
    if (viewer.entries.has(record)) {
        return;
    }
    const group = new THREE.Group();
    for (const s of record.shapes) {
        const mesh = new THREE.Mesh(shapeGeometry(s.draw), viewer.material);
        mesh.position.copy(v3(s.pose.t));
        mesh.quaternion.copy(q4(s.pose.r));
        group.add(mesh);
    }
    stage.scene.add(group);
    viewer.entries.set(record, group);
    syncNode(record.actor, group);
}

function hideShapes(record) {
    const group = viewer.entries.get(record);
    if (group) {
        stage.scene.remove(group);
        group.traverse(function (child) {
            if (child.geometry) {
                child.geometry.dispose();
            }
        });
        viewer.entries.delete(record);
    }
}

function disposeViewer(target) {
    for (const record of Array.from(target.entries.keys())) {
        const group = target.entries.get(record);
        stage.scene.remove(group);
        group.traverse(function (child) {
            if (child.geometry) {
                child.geometry.dispose();
            }
        });
    }
    target.entries.clear();
    target.material.dispose();
}

function syncNode(actor, node) {
    const pose = actor.getGlobalPose();
    node.position.set(pose.p.x, pose.p.y, pose.p.z);
    node.quaternion.set(pose.q.x, pose.q.y, pose.q.z, pose.q.w);
}

// The world bounds of the shapes of a body, from PhysX and as the viewer
// draws them: [min x, min y, min z, max x, max y, max z] each.
function shapeBounds(record) {
    const physx = [Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity];
    for (const s of record.shapes) {
        const bounds = PhysX.PxShapeExt.prototype.getWorldBounds(s.shape, record.actor, 1);
        const low = [bounds.minimum.x, bounds.minimum.y, bounds.minimum.z];
        const high = [bounds.maximum.x, bounds.maximum.y, bounds.maximum.z];
        for (let k = 0; k < 3; k++) {
            physx[k] = Math.min(physx[k], low[k]);
            physx[k + 3] = Math.max(physx[k + 3], high[k]);
        }
    }
    let drawn = null;
    const group = viewer.entries.get(record);
    if (group) {
        syncNode(record.actor, group);
        group.updateMatrixWorld(true);
        const box = new THREE.Box3().setFromObject(group, true);
        drawn = [box.min.x, box.min.y, box.min.z, box.max.x, box.max.y, box.max.z];
    }
    return { physx: physx, drawn: drawn };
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
    updateDisplay();
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    text('time', (physicsTicks * TIME_STEP).toFixed(1) + ' s');
    if (!arm) {
        text('demo-stage', 'The file has no robot arm: its bodies move by physics only.');
        return;
    }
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

function draw() {
    for (const body of world.bodies) {
        syncNode(body.actor, body.node);
    }
    for (const [record, group] of viewer.entries) {
        syncNode(record.actor, group);
    }
    updateReadouts();
    stage.render();
}

function frame(time) {
    if (!running) {
        return;
    }
    try {
        physicsWorld.advance(lastFrame === null ? 0 : time - lastFrame);
        lastFrame = time;
        draw();
        requestAnimationFrame(frame);
    } catch (error) {
        reportError(error);
    }
}

function startLoop() {
    if (!running) {
        running = true;
        lastFrame = null;
        requestAnimationFrame(frame);
    }
}

function stopLoop() {
    running = false;
}

function setDemo(enabled) {
    autoDemo = enabled;
    demoWait = 0;
    resetPending = false;
    document.getElementById('demo').checked = enabled;
}

function setPaused(value) {
    paused = value;
    physicsWorld.enabled = !paused;
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

// Advances the simulation by one physics tick while paused.
function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    physicsWorld.step();
    draw();
}

// Every body that has collision shapes: the moving bodies, the static
// colliders and the static trigger.
function shapeBodies() {
    return world.bodies.concat(world.statics).concat(world.triggers.filter(function (t) { return t.entry.body === -1; }));
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const record of shapeBodies()) {
        if (visible) {
            showShapes(record);
        } else {
            hideShapes(record);
        }
    }
}

// A new world. The Auto Demo keeps its count of programs from stage to stage.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
    }
    const old = { physicsWorld: physicsWorld, root: root, viewer: viewer };
    stage.scene.remove(root);
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
    createWorld();
    syncControls();
    // The old world goes after the new one has been drawn: its materials
    // keep the shader programs of three.js, which the new ones share, so they
    // are not compiled again.
    disposeViewer(old.viewer);
    old.physicsWorld.release();
    disposeObject(old.root);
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
    const rootExt = description.json.extensions || {};
    const rb = rootExt.KHR_physics_rigid_bodies || {};
    const shapes = (rootExt.KHR_implicit_shapes || {}).shapes || [];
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
    document.getElementById('shapes').checked = shapesVisible;
    document.getElementById('pause').textContent = 'Pause';
    syncSliders();
    syncFile();
    setDemo(autoDemo);
    setPhysicsShapes(shapesVisible);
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
        resetSimulation();
    });
    syncControls();
}

// The state and functions that tests/threejs-physx/gltf_physics_robot_arm.js
// uses. The scene is in the frame of the file, as in the Babylon.js sample.
window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    G: G,
    GP: GP,
    JS: JS,
    K: K,
    P: P,
    SCENARIOS: SCENARIOS,
    DEMO_START_SECONDS: DEMO_START_SECONDS,
    ITERATIONS: ITERATIONS,
    THREE: THREE,
    get PhysX() { return PhysX; },
    get physicsWorld() { return physicsWorld; },
    get world() { return world; },
    get stage() { return stage; },
    get viewer() { return viewer; },
    get description() { return description; },
    set description(value) { description = value; },
    get arm() { return arm; },
    get task() { return task; },
    get stats() { return stats; },
    get command() { return command; },
    get display() { return display; },
    get runs() { return runs; },
    get manual() { return manual; },
    set manual(value) { manual = value; },
    get physicsTicks() { return physicsTicks; },
    get paused() { return paused; },
    get shapesVisible() { return shapesVisible; },
    get autoDemo() { return autoDemo; },
    get resetPending() { return resetPending; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    bodyPoses: bodyPoses,
    bodyVelocities: bodyVelocities,
    massPropertiesOf: massPropertiesOf,
    wordsMeet: wordsMeet,
    snapshot: snapshot,
    setDemo: setDemo,
    resetSimulation: resetSimulation,
    useDescription: useDescription,
    setPhysicsShapes: setPhysicsShapes,
    shapeBodies: shapeBodies,
    shapeBounds: shapeBounds,
    runProgram: runProgram,
    updateReadouts: updateReadouts,
    setPaused: setPaused,
    stepOnce: stepOnce,
    nextStage: nextStage,
    scenarioSettings: scenarioSettings,
    startLoop: startLoop,
    stopLoop: stopLoop,
    advanceFrame: function (milliseconds) { physicsWorld.advance(milliseconds); },
    draw: draw,
    counts: function () {
        const memory = stage.renderer.info.memory;
        // PxActorTypeFlag::eRIGID_STATIC | eRIGID_DYNAMIC
        const types = new PhysX.PxActorTypeFlags(3);
        const actors = physicsWorld.scene.getNbActors(types);
        PhysX.destroy(types);
        return { shapes: shapeCount(), objects: objectCount(stage.scene), wireframes: viewer.entries.size,
            geometries: memory.geometries, textures: memory.textures, owned: physicsWorld.owned.length,
            materials: physicsWorld.ownMaterials.length, actors: actors, constraints: physicsWorld.scene.getNbConstraints() };
    }
};

async function init() {
    stage = createStage(canvas, { alpha: -CAMERA[0], beta: CAMERA[1], radius: CAMERA[2],
        target: v3([CAMERA[3], CAMERA[4], CAMERA[5]]), minDistance: 0.5, maxDistance: 6 });
    stage.camera.near = 0.02;
    stage.camera.updateProjectionMatrix();
    // The file has its own floor; the floor and the 1 m grid of the stage go.
    for (const child of stage.scene.children.slice()) {
        if ((child.isMesh && child.receiveShadow) || child.isLineSegments) {
            stage.scene.remove(child);
            disposeObject(child);
        }
    }
    // Shadows over the scene of the file, about 2 m across.
    const shadow = stage.sun.shadow;
    shadow.mapSize.set(2048, 2048);
    shadow.camera.left = -1.5;
    shadow.camera.right = 1.5;
    shadow.camera.top = 1.5;
    shadow.camera.bottom = -1.5;
    shadow.camera.updateProjectionMatrix();
    shadow.bias = -0.0002;
    const loaded = await loadPhysX();
    PhysX = loaded.PhysX;
    physics = loaded.physics;
    scratch.a = new PhysX.PxVec3(0, 0, 0);
    scratch.b = new PhysX.PxVec3(0, 0, 0);
    description = await GP.load(FILE);
    if (description.errors.length) {
        throw new Error('The glTF file has errors:\n' + description.errors.map(function (e) { return e.path + ': ' + e.message; }).join('\n'));
    }
    const gl = stage.renderer.getContext();
    document.getElementById('status').textContent = (gl instanceof WebGL2RenderingContext ? 'WebGL 2' : 'WebGL 1') +
        ' | PhysX ' + physxVersion() + ' | Physics: 960 Hz';
    createWorld();
    setupControls();
    document.getElementById('controls').disabled = false;
    startLoop();
}

init().catch(reportError);
