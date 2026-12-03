// The glTF Physics Robot Arm sample for Rhodonite + Rapier: the page reads
// models/robot_arm.gltf with GltfPhysics, builds Rapier bodies, colliders and
// joints from its KHR_physics_rigid_bodies and KHR_implicit_shapes
// extensions, draws the meshes of the file with Rhodonite, applies the joint
// drives of the file in every step, and runs programs that measure what
// Rapier does against what the numbers of the file say.
//
// glTF is right-handed with Y up, and so are Rhodonite and Rapier: the
// numbers of the file are used as they are, with nothing mirrored (the other
// samples of this stack mirror Z to match left-handed Babylon.js scenes; the
// Babylon.js page of this sample is right-handed).
//
// The drives and Rapier step 960 times a second, as in the Babylon.js
// sample: the drives are springs and dampers worked out in each step, and the
// wrist and fingers are light.
import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    FixedStepLoop, RAPIER_VERSION, RHODONITE_VERSION, createApp, createMaterial, createMesh, createStage,
    disposeEntities, loadRapier, refreshEntities, render
} from '../rhodonite-rapier-common.js?v=20261202b';

const TIME_STEP = 1 / 960;
const DEG = Math.PI / 180;
const G = 9.81;
const GP = GltfPhysics;
const JS = GltfJointSpace;
const K = ArmKinematics;
const P = ArmPrograms;
// The file is shared by the samples of every stack; GltfPhysics.load finds
// its buffer next to it.
const FILE = '../../../../assets/models/gltf/robot_arm.gltf?v=20261204a';
// Rapier does not slow slow bodies in joints, so the world has real gravity
// and every body takes it once, times its gravityFactor. The Babylon.js page
// has a world with a millionth of gravity and bodies that take it a million
// times over, because Havok slows slow bodies in joints; with that trick
// Rapier gives the same sag to 0.001 degrees (the test sets 1e6 to show it).
let gravityScale = 1;
// Rapier computes mass properties from a density; the specification says
// 1000 kg/m3 where the file gives none (Rapier's own default is 1).
const DENSITY = 1000;
// Shapes without a physics material in the file get the defaults of the
// specification.
const DEFAULT_MATERIAL = { staticFriction: 0.6, dynamicFriction: 0.6, restitution: 0 };
const UNFILTERED = { membership: 1, collide: 0xFFFFFFFF };
// A plane of KHR_implicit_shapes becomes a box this thick below it, and this
// wide where the plane has no size.
const PLANE = { thickness: 0.1, size: 200 };
// The solver: 4 substeps of 4 passes, and contacts stiffer than Rapier's
// default of 30 Hz (at 30 Hz the fingers sank into the block, at 120 Hz they
// pressed 5% short of their spring).
const SOLVER = { iterations: 4, pgs: 4, contactFrequency: 240 };
// The drives push as forces that last the whole step, so that they act in
// every substep. As impulses they act in the first substep alone: the arm
// lost energy (2.0% swing past for 3.8%), and the fingers held the block only
// in that substep, so it slid out of the hand.
let driveAs = 'force';
// The lines of the collision shapes are drawn at this share of their colour,
// this far outside the shape (m) so that a mesh of the same size does not
// hide them.
const SHAPE_ALPHA = 0.3;
const WIREFRAME_MARGIN = 0.001;
const DEMO_START_SECONDS = 0.5;
const DEMO_PAUSE_SECONDS = 2.5;
// The camera of the Babylon.js sample: alpha, beta, radius and target.
const CAMERA = [0.95, 1.1, 1.45, -0.08, 0.12, -0.03];
const SCENARIOS = [
    { key: 'load', name: 'Load the file', program: function () { return P.load; },
        say: 'Bodies, shapes and joints from the file; the drives hold and move the arm.',
        label: 'Stage 1: load. The page has read the glTF file and built 11 bodies, 18 colliders, a trigger and 6 joints in Rapier. It checks their masses and inertias against the file, and every joint follows its drive.' },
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
// Entities that stay from world to world: the grid.
const staticEntities = [];
// Rhodonite materials of the glTF materials, made once for each colour:
// Rhodonite keeps every material it has made.
const looks = new Map();
let app;
let stage;
let materials;
let overlayPass;
let loop;
// The Rapier world, and its event queue.
let physics;
let eventQueue;
let description;
let arm;
// What the page has built from the description: bodies, colliders, joints
// and the entities that draw them.
let world;
// Entities of the world: [0] the main pass, [1] drawn over the bodies.
let entities = [[], []];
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
// Functions that tests run after the drives, before each step of Rapier.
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

function vec(a) {
    return { x: a[0], y: a[1], z: a[2] };
}

function quat(a) {
    return { x: a[0], y: a[1], z: a[2], w: a[3] };
}

function arr(v) {
    return [v.x, v.y, v.z];
}

function arrQ(q) {
    return [q.x, q.y, q.z, q.w];
}

function setPose(entity, pose) {
    entity.position = Rn.Vector3.fromCopy3(pose.t[0], pose.t[1], pose.t[2]);
    entity.rotation = Rn.Quaternion.fromCopy4(pose.r[0], pose.r[1], pose.r[2], pose.r[3]);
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
        shape: createMaterial(engine, '#ff2bd6', { wireframe: true, opacity: SHAPE_ALPHA }),
        grid: createMaterial(engine, '#7d8da1', { lighting: false }),
        target: createMaterial(engine, '#16a34a', { lighting: false }),
        zone: createMaterial(engine, '#94a3b8', { opacity: 0.25 })
    };
}

// ---- Building Rapier objects and Rhodonite entities from the description ----

// A material of the glTF file. The base colour of glTF is linear, as the
// physically based material of Rhodonite takes it.
function lookOf(index) {
    const m = index !== undefined && description.materials[index] ? description.materials[index]
        : { color: [0.8, 0.8, 0.8, 1], metallic: 0, roughness: 1, doubleSided: false };
    const key = m.color.join(',') + '|' + m.metallic + '|' + m.roughness + '|' + m.doubleSided;
    if (!looks.has(key)) {
        const material = Rn.MaterialHelper.createPbrUberMaterial(app.engine, { isLighting: true, isShadow: true });
        material.setParameter('baseColorFactor', Rn.Vector4.fromCopy4(m.color[0], m.color[1], m.color[2], m.color[3]));
        material.setParameter('metallicRoughnessFactor', Rn.Vector2.fromCopy2(m.metallic, m.roughness));
        if (m.color[3] < 1) {
            material.alphaMode = Rn.AlphaMode.Blend;
            material.zWriteWhenBlend = false;
        }
        if (m.doubleSided) {
            material.cullFace = false;
        }
        looks.set(key, material);
    }
    return looks.get(key);
}

// A Rhodonite mesh of one primitive of a glTF mesh, scaled by `scale`.
function primitiveEntity(primitive, scale, material) {
    const positions = Float32Array.from(primitive.positions);
    for (let i = 0; i < positions.length; i += 3) {
        positions[i] *= scale[0];
        positions[i + 1] *= scale[1];
        positions[i + 2] *= scale[2];
    }
    let normals = primitive.normals;
    if (!normals || scale[0] !== scale[1] || scale[1] !== scale[2]) {
        normals = new Float32Array(positions.length);
        const t = primitive.triangles;
        for (let i = 0; i < t.length; i += 3) {
            const a = [positions[3 * t[i]], positions[3 * t[i] + 1], positions[3 * t[i] + 2]];
            const b = [positions[3 * t[i + 1]], positions[3 * t[i + 1] + 1], positions[3 * t[i + 1] + 2]];
            const c = [positions[3 * t[i + 2]], positions[3 * t[i + 2] + 1], positions[3 * t[i + 2] + 2]];
            const n = GP.V.cross(GP.V.sub(b, a), GP.V.sub(c, a));
            for (const k of [t[i], t[i + 1], t[i + 2]]) {
                normals[3 * k] += n[0];
                normals[3 * k + 1] += n[1];
                normals[3 * k + 2] += n[2];
            }
        }
        for (let i = 0; i < normals.length; i += 3) {
            const length = Math.hypot(normals[i], normals[i + 1], normals[i + 2]) || 1;
            normals[i] /= length;
            normals[i + 1] /= length;
            normals[i + 2] /= length;
        }
    }
    const primitiveData = Rn.Primitive.createPrimitive(app.engine, {
        attributes: [positions, Float32Array.from(normals)],
        attributeSemantics: [Rn.VertexAttribute.Position.XYZ, Rn.VertexAttribute.Normal.XYZ],
        primitiveMode: Rn.PrimitiveMode.Triangles,
        indices: Uint32Array.from(primitive.triangles),
        material: material
    });
    return Rn.MeshHelper.createShape(app.engine, primitiveData);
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

// The points of the triangles of a glTF mesh, scaled, and the triangles.
function meshGeometry(meshIndex, scale) {
    const parts = description.meshes[meshIndex].primitives.filter(function (p) { return p.triangles; });
    const points = [];
    const triangles = [];
    for (const p of parts) {
        const base = points.length / 3;
        for (let i = 0; i < p.positions.length; i += 3) {
            points.push(p.positions[i] * scale[0], p.positions[i + 1] * scale[1], p.positions[i + 2] * scale[2]);
        }
        for (const index of p.triangles) {
            triangles.push(base + index);
        }
    }
    return { points: new Float32Array(points), triangles: new Uint32Array(triangles) };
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
            points.push(shape.radiusBottom * c, -h, shape.radiusBottom * s, shape.radiusTop * c, h, shape.radiusTop * s);
        } else {
            for (let j = 0; j <= 8; j++) {
                const lat = Math.PI / 2 * j / 8;
                points.push(shape.radiusTop * Math.cos(lat) * c, h + shape.radiusTop * Math.sin(lat), shape.radiusTop * Math.cos(lat) * s);
                points.push(shape.radiusBottom * Math.cos(lat) * c, -h - shape.radiusBottom * Math.sin(lat), shape.radiusBottom * Math.cos(lat) * s);
            }
        }
    }
    return new Float32Array(points);
}

function hullDesc(points, name) {
    const desc = RAPIER.ColliderDesc.convexHull(points);
    if (!desc) {
        throw new Error('Rapier could not make a convex hull for ' + name + '.');
    }
    return desc;
}

// A Rapier collider description for a collider or trigger of the
// description, and the pose of the shape in the space of its node (not the
// identity only for a plane). Boxes, spheres, capsules and cylinders are
// Rapier's own exact shapes; a cylinder or capsule with two radii is a convex
// hull, as in the Babylon.js sample.
function colliderShape(entry, notes) {
    const shape = entry.shape;
    const none = { t: [0, 0, 0], r: [0, 0, 0, 1] };
    if (shape.type === 'box') {
        return { desc: RAPIER.ColliderDesc.cuboid(shape.size[0] / 2, shape.size[1] / 2, shape.size[2] / 2), offset: none };
    }
    if (shape.type === 'sphere') {
        return { desc: RAPIER.ColliderDesc.ball(shape.radius), offset: none };
    }
    const equal = Math.abs(shape.radiusTop - shape.radiusBottom) < 1e-9;
    if (shape.type === 'capsule' && equal) {
        return { desc: RAPIER.ColliderDesc.capsule(shape.height / 2, shape.radiusTop), offset: none };
    }
    if (shape.type === 'cylinder' && equal) {
        return { desc: RAPIER.ColliderDesc.cylinder(shape.height / 2, shape.radiusTop), offset: none };
    }
    if (shape.type === 'capsule' || shape.type === 'cylinder') {
        if (shape.type === 'capsule') {
            notes.push(entry.name + ': a capsule with two radii is the convex hull of points around its two ends.');
        }
        return { desc: hullDesc(taperedPoints(shape), entry.name), offset: none };
    }
    if (shape.type === 'plane') {
        notes.push(entry.name + ': a plane is a box ' + PLANE.thickness + ' m thick below it' + (shape.doubleSided ? ', so only its top side collides' : '') + '.');
        const size = [shape.sizeX || PLANE.size, PLANE.thickness, shape.sizeZ || PLANE.size];
        return { desc: RAPIER.ColliderDesc.cuboid(size[0] / 2, size[1] / 2, size[2] / 2), offset: { t: [0, -PLANE.thickness / 2, 0], r: [0, 0, 0, 1] } };
    }
    if (shape.type === 'hull' || shape.type === 'mesh') {
        const geometry = meshGeometry(entry.mesh, shape.scale);
        if (shape.type === 'hull') {
            return { desc: hullDesc(geometry.points, entry.name), offset: none };
        }
        return { desc: RAPIER.ColliderDesc.trimesh(geometry.points, geometry.triangles), offset: none };
    }
    throw new Error('Unknown shape type ' + shape.type);
}

// The combine rules of Rapier. When two colliders have different rules,
// Rapier takes the one higher in this order: Max, Multiply, Min, Average. A
// material that says nothing leaves the choice to the other, so it is
// Average, the lowest.
function combineRule(name) {
    const C = RAPIER.CoefficientCombineRule;
    return { average: C.Average, minimum: C.Min, maximum: C.Max, multiply: C.Multiply }[name || 'average'];
}

// The friction and restitution that Rapier gives a contact of two
// materials: the coefficient is the dynamic friction of the file (Rapier has
// one friction coefficient).
function rapierContact(a, b) {
    const C = RAPIER.CoefficientCombineRule;
    const value = function (ruleA, ruleB, x, y) {
        const rule = Math.max(combineRule(ruleA), combineRule(ruleB));
        return rule === C.Max ? Math.max(x, y) : rule === C.Multiply ? x * y : rule === C.Min ? Math.min(x, y) : (x + y) / 2;
    };
    return {
        friction: value(a.frictionCombine, b.frictionCombine, a.dynamicFriction, b.dynamicFriction),
        restitution: value(a.restitutionCombine, b.restitutionCombine, a.restitution, b.restitution)
    };
}

function materialOf(entry) {
    return entry.material === undefined ? DEFAULT_MATERIAL : description.physicsMaterials[entry.material];
}

function filterOf(entry) {
    return entry.filter === undefined ? UNFILTERED : description.filters[entry.filter];
}

// The collision groups of Rapier for a filter of the description: 16 bits of
// membership and 16 of what it collides with. The reader gives bit 0 to
// colliders without a filter and one bit to each system.
function groupsOf(filter) {
    return (((filter.membership & 0xFFFF) << 16) | (filter.collide & 0xFFFF)) >>> 0;
}

// Whether two colliders with these collision groups touch in Rapier.
function groupsInteract(a, b) {
    return ((a >>> 16) & (b & 0xFFFF)) !== 0 && ((b >>> 16) & (a & 0xFFFF)) !== 0;
}

// A Rapier collider for a collider or trigger of the description on `body`,
// at `pose` in the space of the body, with its physics material and filter.
function addCollider(entry, body, pose, target, notes) {
    const made = colliderShape(entry, notes);
    const local = GP.composePose(pose, made.offset);
    const m = materialOf(entry);
    const desc = made.desc
        .setTranslation(local.t[0], local.t[1], local.t[2])
        .setRotation(quat(local.r))
        .setFriction(m.dynamicFriction)
        .setRestitution(m.restitution)
        .setFrictionCombineRule(combineRule(m.frictionCombine))
        .setRestitutionCombineRule(combineRule(m.restitutionCombine))
        .setCollisionGroups(groupsOf(filterOf(entry)));
    if (entry.trigger) {
        // A trigger has no mass. It reports moving and kinematic bodies.
        desc.setSensor(true).setDensity(0)
            .setActiveEvents(RAPIER.ActiveEvents.COLLISION_EVENTS)
            .setActiveCollisionTypes(RAPIER.ActiveCollisionTypes.DEFAULT | RAPIER.ActiveCollisionTypes.KINEMATIC_FIXED);
    } else {
        desc.setDensity(DENSITY);
    }
    const collider = physics.createCollider(desc, body);
    target.colliders.push({ collider: collider, entry: entry, body: body });
    return collider;
}

// The mass properties of a Rapier body: the mass, the centre of mass in the
// space of the body, the principal moments and their frame.
function massOf(body) {
    return {
        mass: body.mass(), centerOfMass: arr(body.localCom()), inertia: arr(body.principalInertia()),
        inertiaOrientation: arrQ(body.principalInertiaLocalFrame())
    };
}

// The bodies, static colliders, triggers, joints and meshes of the
// description.
function buildWorld() {
    const notes = [];
    const result = {
        bodies: [], statics: [], triggers: [], joints: [], anchor: null, massProps: [], notes: notes, colliders: [],
        bodyOf: new Map(), triggerOf: new Map(), staticOf: new Map(), jointState: [], softLimits: [], meshes: [], shapes: [],
        combineMismatches: [], filterMismatches: []
    };
    // Moving bodies. A body that does not move by forces is kinematic and
    // moves at its velocity.
    description.bodies.forEach(function (desc) {
        const kinematic = desc.kinematic || desc.mass === Infinity;
        if (desc.mass === Infinity && !desc.kinematic) {
            notes.push(desc.name + ': an infinite mass makes a body that Rapier moves only by its velocity.');
        }
        const bodyDesc = (kinematic ? RAPIER.RigidBodyDesc.kinematicVelocityBased() : RAPIER.RigidBodyDesc.dynamic())
            .setTranslation(desc.pose.t[0], desc.pose.t[1], desc.pose.t[2])
            .setRotation(quat(desc.pose.r))
            .setCanSleep(false)
            .setLinearDamping(0)
            .setAngularDamping(0)
            .setGravityScale(desc.gravityFactor * gravityScale);
        const body = physics.createRigidBody(bodyDesc);
        const entries = desc.colliders.map(function (i) { return description.colliders[i]; })
            .concat(description.triggers.filter(function (t) { return t.body === desc.index && t.shape; }));
        const colliders = entries.map(function (entry) { return addCollider(entry, body, entry.local, result, notes); });
        // Mass properties: those of the file where it has them, the rest from
        // the shapes as Rapier works them out at 1000 kg/m3. The colliders
        // then have no mass, and the body has the result as its own.
        let computed = null;
        if (!kinematic) {
            body.recomputeMassPropertiesFromColliders();
            computed = massOf(body);
            let mass = desc.mass !== undefined && isFinite(desc.mass) ? desc.mass : computed.mass;
            if (!(mass > 0)) {
                notes.push(desc.name + ': no mass in the file and no volume: it takes 1 kg.');
                mass = 1;
            }
            let inertia;
            let orientation;
            if (desc.inertiaDiagonal) {
                inertia = desc.inertiaDiagonal.map(function (v) { return isFinite(v) ? v : 1e12; });
                orientation = desc.inertiaOrientation || [0, 0, 0, 1];
            } else {
                const scale = computed.mass > 0 ? mass / computed.mass : 0;
                inertia = computed.mass > 0 ? computed.inertia.map(function (v) { return v * scale; }) : [mass, mass, mass];
                orientation = computed.inertiaOrientation;
            }
            const centerOfMass = desc.centerOfMass || computed.centerOfMass;
            colliders.forEach(function (collider) { collider.setDensity(0); });
            body.setAdditionalMassProperties(mass, vec(centerOfMass), vec(inertia), quat(orientation), true);
            body.recomputeMassPropertiesFromColliders();
        }
        body.setLinvel(vec(desc.linearVelocity), true);
        body.setAngvel(vec(desc.angularVelocity), true);
        result.bodies.push({ body: body, colliders: colliders, computed: computed, kinematic: kinematic, desc: desc });
        // The mass properties as Rapier has them, for the drives and checks.
        result.massProps.push(kinematic
            ? { mass: Infinity, centerOfMass: [0, 0, 0], inertia: [Infinity, Infinity, Infinity], inertiaOrientation: [0, 0, 0, 1] }
            : massOf(body));
        colliders.forEach(function (collider) { result.bodyOf.set(collider.handle, desc.index); });
    });
    // Static colliders and triggers: one fixed body each, at the pose of its
    // node.
    const fixedBody = function (entry, list) {
        const body = physics.createRigidBody(RAPIER.RigidBodyDesc.fixed()
            .setTranslation(entry.local.t[0], entry.local.t[1], entry.local.t[2])
            .setRotation(quat(entry.local.r)));
        const collider = addCollider(entry, body, { t: [0, 0, 0], r: [0, 0, 0, 1] }, result, notes);
        list.push({ body: body, collider: collider, entry: entry });
        return { body: body, collider: collider };
    };
    description.colliders.filter(function (c) { return c.body === -1; }).forEach(function (entry) {
        result.staticOf.set(entry.index, { body: fixedBody(entry, result.statics).body, entry: entry });
    });
    description.triggers.forEach(function (entry) {
        if (entry.compound) {
            return;
        }
        let collider;
        if (entry.body === -1) {
            collider = fixedBody(entry, result.triggers).collider;
        } else {
            const owner = result.bodies[entry.body];
            collider = owner.colliders[description.bodies[entry.body].colliders.length +
                description.triggers.filter(function (t) { return t.body === entry.body && t.shape && t.index < entry.index; }).length];
            result.triggers.push({ body: owner.body, collider: collider, entry: entry });
        }
        result.triggerOf.set(collider.handle, GP.triggerOwner(description, entry.index));
    });
    // Rapier collision groups have 16 bits: one for colliders without a
    // filter and one for each system leaves room for 15 systems.
    const highest = Math.max.apply(null, [0].concat(Object.keys(description.filterBits).map(function (name) { return description.filterBits[name]; })));
    if (highest > 0x8000) {
        notes.push('The file has more than 15 collision systems; Rapier has 16 bits of collision groups, and the systems past the 15th are lost.');
    }
    // Every pair of filters (and no filter, -1) as Rapier sees it, against
    // the rule of the specification.
    for (let a = -1; a < description.filters.length; a++) {
        for (let b = a; b < description.filters.length; b++) {
            const ga = groupsOf(a < 0 ? UNFILTERED : description.filters[a]);
            const gb = groupsOf(b < 0 ? UNFILTERED : description.filters[b]);
            if (groupsInteract(ga, gb) !== GP.filtersCollide(description, a, b)) {
                result.filterMismatches.push([a, b]);
            }
        }
    }
    if (result.filterMismatches.length) {
        notes.push(result.filterMismatches.length + ' pairs of filters collide differently in Rapier than by the rule of the specification.');
    }
    // Every pair of colliders on different bodies: Rapier picks one combine
    // rule for a pair by its own order, which is not that of the
    // specification. Pairs that come out differently are named.
    const solid = result.colliders.filter(function (c) { return !c.entry.trigger; });
    for (let i = 0; i < solid.length; i++) {
        for (let j = i + 1; j < solid.length; j++) {
            if (solid[i].body === solid[j].body) {
                continue;
            }
            const ma = materialOf(solid[i].entry), mb = materialOf(solid[j].entry);
            const spec = GP.contactValues(ma, mb);
            const engine = rapierContact(ma, mb);
            if (Math.abs(spec.dynamicFriction - engine.friction) > 1e-9 || Math.abs(spec.restitution - engine.restitution) > 1e-9) {
                result.combineMismatches.push([solid[i].entry.name, solid[j].entry.name, spec, engine]);
            }
        }
    }
    if (result.combineMismatches.length) {
        notes.push(result.combineMismatches.length + ' pairs of colliders combine friction or restitution differently in Rapier than by the rule of the specification, for example ' +
            result.combineMismatches[0][0] + ' and ' + result.combineMismatches[0][1] + '.');
    }
    // Joints.
    description.joints.forEach(function (joint) {
        result.joints.push(buildJoint(joint, result, notes));
        result.jointState.push(null);
    });
    return result;
}

// A fixed body at the origin of the world, for joints to the world.
function worldAnchor(target) {
    if (!target.anchor) {
        target.anchor = physics.createRigidBody(RAPIER.RigidBodyDesc.fixed());
    }
    return target.anchor;
}

// A generic impulse joint of Rapier for a joint of the description, on the
// two frames of the file: an axis whose limit is zero on both sides is
// locked, a range is a hard limit of Rapier, and a soft limit (with a
// stiffness) is the page's own spring outside its range, worked out with the
// drives, because the limits of Rapier are hard.
function buildJoint(joint, target, notes) {
    const AXES = {
        linear: [RAPIER.JointAxis.LinX, RAPIER.JointAxis.LinY, RAPIER.JointAxis.LinZ],
        angular: [RAPIER.JointAxis.AngX, RAPIER.JointAxis.AngY, RAPIER.JointAxis.AngZ]
    };
    const MASKS = {
        linear: [RAPIER.JointAxesMask.LinX, RAPIER.JointAxesMask.LinY, RAPIER.JointAxesMask.LinZ],
        angular: [RAPIER.JointAxesMask.AngX, RAPIER.JointAxesMask.AngY, RAPIER.JointAxesMask.AngZ]
    };
    const axes = new Map();
    const add = function (kind, i, min, max, limit) {
        const key = kind + i;
        if (axes.has(key)) {
            notes.push(joint.name + ': an axis has two limits; the last one counts.');
        }
        axes.set(key, { kind: kind, axis: i, min: min, max: max, stiffness: limit.stiffness, damping: limit.damping || 0 });
    };
    for (const limit of joint.limits) {
        const zero = limit.max === 0 && (limit.min === undefined || limit.min === 0);
        if (limit.axes.length === 1) {
            add(limit.kind, limit.axes[0], limit.min, limit.max, limit);
        } else if (zero) {
            for (const i of limit.axes) {
                add(limit.kind, i, 0, 0, limit);
            }
        } else {
            notes.push(joint.name + ': a ' + limit.axes.length + 'D ' + limit.kind + ' limit is a range on each axis (a box, not a ' +
                (limit.kind === 'linear' ? (limit.axes.length === 3 ? 'sphere' : 'cylinder') : 'cone') + ').');
            const reach = Math.max(Math.abs(limit.min || 0), Math.abs(limit.max === undefined ? 0 : limit.max));
            for (const i of limit.axes) {
                add(limit.kind, i, limit.max === undefined ? undefined : -reach, limit.max === undefined ? undefined : reach, limit);
            }
        }
    }
    let mask = 0;
    const hard = [];
    const soft = [];
    for (const entry of axes.values()) {
        if (entry.stiffness !== undefined) {
            soft.push(entry);
        } else if (entry.min === 0 && entry.max === 0) {
            mask |= MASKS[entry.kind][entry.axis];
        } else {
            hard.push(entry);
        }
    }
    // A side without a body is the fixed body of the piece its frame is on,
    // so that enableCollision false keeps the joint from rubbing on it;
    // without static colliders it is an anchor in the world.
    const side = function (body, pieces, frame) {
        if (body >= 0) {
            return { body: target.bodies[body].body, frame: frame };
        }
        if (pieces.length) {
            const piece = target.staticOf.get(pieces[0]);
            if (pieces.length > 1 && !joint.enableCollision) {
                notes.push(joint.name + ': its frame is on ' + pieces.length + ' static colliders; it does not collide with ' + piece.entry.name + ' only.');
            }
            return { body: piece.body, frame: GP.relativePose(piece.entry.local, frame) };
        }
        return { body: worldAnchor(target), frame: frame };
    };
    const a = side(joint.bodyA, joint.staticA, joint.frameA);
    const b = side(joint.bodyB, joint.staticB, joint.frameB);
    const data = RAPIER.JointData.generic(vec(a.frame.t), vec(b.frame.t), { x: 1, y: 0, z: 0 }, mask);
    const constraint = physics.createImpulseJoint(data, a.body, b.body, true);
    constraint.setLocalFrame1(vec(a.frame.t), quat(a.frame.r));
    constraint.setLocalFrame2(vec(b.frame.t), quat(b.frame.r));
    constraint.setContactsEnabled(joint.enableCollision);
    for (const entry of hard) {
        const open = entry.kind === 'angular' ? Math.PI : 1e6;
        constraint.rawSet.jointSetLimits(constraint.handle, AXES[entry.kind][entry.axis],
            entry.min === undefined ? -open : entry.min, entry.max === undefined ? open : entry.max);
    }
    target.softLimits.push(soft);
    return { constraint: constraint, mask: mask, hard: hard, soft: soft, bodyA: a.body, bodyB: b.body };
}

// The meshes of the nodes, and a wireframe of every collider and trigger.
function buildEntities() {
    description.meshNodes.forEach(function (entry) {
        const mesh = description.meshes[entry.mesh];
        mesh.primitives.forEach(function (primitive) {
            if (!primitive.triangles) {
                return;
            }
            const entity = primitiveEntity(primitive, entry.local.s, lookOf(primitive.material));
            entities[0].push(entity);
            world.meshes.push({ entity: entity, body: entry.body, local: { t: entry.local.t, r: entry.local.r } });
            if (entry.body < 0) {
                setPose(entity, entry.local);
            }
        });
    });
    for (const record of world.colliders) {
        const entity = linesEntity(shapeLines(record.collider), materials.shape);
        entities[0].push(entity);
        world.shapes.push({ entity: entity, collider: record.collider, entry: record.entry });
    }
}

// The lines of the wireframe of a Rapier collider, from the shape that Rapier
// has, in the space of the collider.
function shapeLines(collider) {
    const T = RAPIER.ShapeType;
    const type = collider.shapeType();
    const lines = [];
    const add = function (a, b) { lines.push(a[0], a[1], a[2], b[0], b[1], b[2]); };
    const arc = function (radius, from, to, place) {
        const segments = 24;
        for (let i = 0; i < segments; i++) {
            const u = from + (to - from) * i / segments, w = from + (to - from) * (i + 1) / segments;
            add(place(radius * Math.cos(u), radius * Math.sin(u)), place(radius * Math.cos(w), radius * Math.sin(w)));
        }
    };
    const m = WIREFRAME_MARGIN;
    if (type === T.Cuboid) {
        const h = collider.halfExtents();
        const x = h.x + m, y = h.y + m, z = h.z + m;
        for (const s of [-1, 1]) {
            for (const t of [-1, 1]) {
                add([-x, s * y, t * z], [x, s * y, t * z]);
                add([s * x, -y, t * z], [s * x, y, t * z]);
                add([s * x, t * y, -z], [s * x, t * y, z]);
            }
            add([s * x, -y, -z], [s * x, y, z]);
            add([-x, s * y, -z], [x, s * y, z]);
            add([-x, -y, s * z], [x, y, s * z]);
        }
    } else if (type === T.Ball) {
        const r = collider.radius() + m;
        for (let i = 0; i < 4; i++) {
            const angle = i / 4 * Math.PI;
            arc(r, 0, 2 * Math.PI, function (u, v) { return [u * Math.cos(angle), v, u * Math.sin(angle)]; });
        }
        for (const lat of [-Math.PI / 4, 0, Math.PI / 4]) {
            arc(r * Math.cos(lat), 0, 2 * Math.PI, function (u, v) { return [u, r * Math.sin(lat), v]; });
        }
    } else if (type === T.Capsule || type === T.Cylinder || type === T.Cone) {
        const r = collider.radius() + m;
        const h = collider.halfHeight() + (type === T.Capsule ? 0 : m);
        if (type === T.Cone) {
            arc(r, 0, 2 * Math.PI, function (u, v) { return [u, -h, v]; });
            for (let i = 0; i < 12; i++) {
                const angle = 2 * Math.PI * i / 12;
                add([r * Math.cos(angle), -h, r * Math.sin(angle)], [0, h, 0]);
            }
        } else {
            for (const side of [-1, 1]) {
                arc(r, 0, 2 * Math.PI, function (u, v) { return [u, side * h, v]; });
            }
            for (let i = 0; i < 12; i++) {
                const angle = 2 * Math.PI * i / 12;
                add([r * Math.cos(angle), -h, r * Math.sin(angle)], [r * Math.cos(angle), h, r * Math.sin(angle)]);
            }
            if (type === T.Capsule) {
                for (let i = 0; i < 4; i++) {
                    const angle = i / 4 * Math.PI;
                    arc(r, 0, Math.PI, function (u, v) { return [u * Math.cos(angle), h + v, u * Math.sin(angle)]; });
                    arc(r, Math.PI, 2 * Math.PI, function (u, v) { return [u * Math.cos(angle), -h + v, u * Math.sin(angle)]; });
                }
                arc(r, 0, 2 * Math.PI, function (u, v) { return [u, h + r * 0.7071, v]; });
                arc(r, 0, 2 * Math.PI, function (u, v) { return [u, -h - r * 0.7071, v]; });
            }
        }
    } else if (type === T.ConvexPolyhedron || type === T.TriMesh) {
        const v = collider.vertices();
        const index = collider.indices();
        if (!v || !index) {
            throw new Error('Rapier gave no points or triangles for a collider.');
        }
        const count = v.length / 3;
        const centre = [0, 0, 0];
        for (let i = 0; i < count; i++) {
            centre[0] += v[3 * i] / count;
            centre[1] += v[3 * i + 1] / count;
            centre[2] += v[3 * i + 2] / count;
        }
        const point = function (i) {
            const p = [v[3 * i], v[3 * i + 1], v[3 * i + 2]];
            if (type === T.TriMesh) {
                return p;
            }
            const d = GP.V.sub(p, centre);
            const length = GP.V.length(d) || 1;
            return GP.V.add(p, GP.V.scale(d, m / length));
        };
        const seen = new Set();
        for (let i = 0; i < index.length; i += 3) {
            for (const [p, q] of [[index[i], index[i + 1]], [index[i + 1], index[i + 2]], [index[i + 2], index[i]]]) {
                const key = Math.min(p, q) + ':' + Math.max(p, q);
                if (!seen.has(key)) {
                    seen.add(key);
                    add(point(p), point(q));
                }
            }
        }
    } else {
        throw new Error('No wireframe for the Rapier shape type ' + type + '.');
    }
    return lines;
}

// ---- Drives ----

function bodyPoses() {
    return world.bodies.map(function (b) {
        return { t: arr(b.body.translation()), r: arrQ(b.body.rotation()) };
    });
}

function bodyVelocities() {
    return world.bodies.map(function (b) {
        return { linear: arr(b.body.linvel()), angular: arr(b.body.angvel()) };
    });
}

// A force (or torque) on the connected body of a joint, along or about a
// world vector, and the opposite on the body of the joint frame; as an
// impulse of force * step with driveAs 'impulse'.
function pushJoint(joint, angular, force, frames) {
    const a = joint.bodyA < 0 ? null : world.bodies[joint.bodyA];
    const b = joint.bodyB < 0 ? null : world.bodies[joint.bodyB];
    const back = GP.V.scale(force, -1);
    if (driveAs === 'impulse') {
        const dt = TIME_STEP;
        if (angular) {
            if (b && !b.kinematic) b.body.applyTorqueImpulse(vec(GP.V.scale(force, dt)), true);
            if (a && !a.kinematic) a.body.applyTorqueImpulse(vec(GP.V.scale(back, dt)), true);
        } else {
            if (b && !b.kinematic) b.body.applyImpulseAtPoint(vec(GP.V.scale(force, dt)), vec(frames.b.t), true);
            if (a && !a.kinematic) a.body.applyImpulseAtPoint(vec(GP.V.scale(back, dt)), vec(frames.a.t), true);
        }
    } else if (angular) {
        if (b && !b.kinematic) b.body.addTorque(vec(force), true);
        if (a && !a.kinematic) a.body.addTorque(vec(back), true);
    } else {
        if (b && !b.kinematic) b.body.addForceAtPoint(vec(force), vec(frames.b.t), true);
        if (a && !a.kinematic) a.body.addForceAtPoint(vec(back), vec(frames.a.t), true);
    }
}

// The force of every drive from the state before the step, applied as a
// force for the step: on the connected body along (or about) the drive
// axis, and the opposite on the body of the joint frame. Rapier keeps a force
// until it is reset, so the forces of the step before are reset first. A
// soft limit is a spring and damper of the same kind that pushes back outside
// its range.
function applyDrives(dt) {
    const poses = bodyPoses();
    const velocities = bodyVelocities();
    for (const b of world.bodies) {
        if (!b.kinematic) {
            b.body.resetForces(false);
            b.body.resetTorques(false);
        }
    }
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
            pushJoint(joint, angular, GP.V.scale(axes[drive.axis], out.force), frames);
        }
        const springs = [];
        for (const limit of world.softLimits[j]) {
            const angular = limit.kind === 'angular';
            const position = angular ? positions.angular[limit.axis] : positions.linear[limit.axis];
            const rate = angular ? rates.angular[limit.axis] : rates.linear[limit.axis];
            let edge = null;
            if (limit.max !== undefined && position > limit.max) {
                edge = limit.max;
            } else if (limit.min !== undefined && position < limit.min) {
                edge = limit.min;
            }
            const force = edge === null ? 0 : -limit.stiffness * (position - edge) - limit.damping * rate;
            if (force !== 0) {
                pushJoint(joint, angular, GP.V.scale(axes[limit.axis], force), frames);
            }
            springs.push({ kind: limit.kind, axis: limit.axis, position: position, force: force });
        }
        world.jointState[j] = { positions: positions, rates: rates, forces: forces, springs: springs };
    });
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
        const material = materialOf(collider);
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

// A pose of a body relative to another.
function relativeTo(base, pose) {
    return GP.relativePose(base, pose);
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
        blockInHand: stats.block >= 0 ? relativeTo(poses[hand], poses[stats.block]) : null,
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
        if (stats.stepStart) {
            stats.stepStart.marked = true;
        }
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
// Rapier integrates a force that lasts the step: in `substeps` substeps,
// velocity first, then position. `saturated` is the time at maxForce.
function driveModel(drive, inertia, theta0, target, ticks, substeps) {
    let theta = theta0, omega = 0, count = 0;
    const out = [];
    const h = TIME_STEP / substeps;
    for (let n = 0; n < ticks; n++) {
        out.push(theta);
        const wanted = drive.stiffness * (target - theta) - drive.damping * omega;
        if (Math.abs(wanted) > drive.maxForce) {
            count++;
        }
        const tau = Math.max(-drive.maxForce, Math.min(drive.maxForce, wanted));
        for (let k = 0; k < substeps; k++) {
            omega += tau / inertia * h;
            theta += omega * h;
        }
    }
    out.saturated = count * TIME_STEP;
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

// The inertia tensor (rows) of principal moments in a frame.
function inertiaTensor(moments, orientation) {
    const axes = [GP.Q.rotate(orientation, [1, 0, 0]), GP.Q.rotate(orientation, [0, 1, 0]), GP.Q.rotate(orientation, [0, 0, 1])];
    const m = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
    for (let k = 0; k < 3; k++) {
        for (let i = 0; i < 3; i++) {
            for (let j = 0; j < 3; j++) {
                m[i][j] += moments[k] * axes[k][i] * axes[k][j];
            }
        }
    }
    return m;
}

const CHECKS = {
    file: function () {
        const problems = [];
        const counts = [description.bodies.length, description.colliders.length, description.triggers.length, description.joints.length];
        result('Built ' + counts[0] + ' bodies, ' + counts[1] + ' colliders, ' + counts[2] + ' trigger and ' + counts[3] + ' joints; ' +
            world.statics.length + ' static colliders are bodies of their own.');
        // Rapier keeps the principal moments and their frame; the tensors are
        // compared, as Rapier may order the axes in its own way.
        let worstMass = 0, worstInertia = 0, worstCenter = 0;
        description.bodies.forEach(function (desc, i) {
            if (world.bodies[i].kinematic) {
                return;
            }
            const props = massOf(world.bodies[i].body);
            if (desc.mass !== undefined && isFinite(desc.mass)) {
                worstMass = Math.max(worstMass, Math.abs(props.mass - desc.mass) / desc.mass);
            }
            if (desc.centerOfMass) {
                worstCenter = Math.max(worstCenter, GP.V.length(GP.V.sub(props.centerOfMass, desc.centerOfMass)));
            }
            if (desc.inertiaDiagonal) {
                const engine = inertiaTensor(props.inertia, props.inertiaOrientation);
                const file = inertiaTensor(desc.inertiaDiagonal, desc.inertiaOrientation || [0, 0, 0, 1]);
                const largest = Math.max.apply(null, desc.inertiaDiagonal);
                for (let r = 0; r < 3; r++) {
                    for (let c = 0; c < 3; c++) {
                        worstInertia = Math.max(worstInertia, Math.abs(engine[r][c] - file[r][c]) / largest);
                    }
                }
            }
        });
        result('Mass and inertia in Rapier against the file: largest difference ' + (worstMass * 100).toExponential(1) + '% and ' + (worstInertia * 100).toExponential(1) +
            '%; centres of mass within ' + (worstCenter * 1000).toExponential(1) + ' mm.');
        if (worstMass > 1e-5 || worstInertia > 1e-5 || worstCenter > 1e-6) {
            problems.push('Mass properties in Rapier differ from the file');
        }
        // The block has no mass in the file: Rapier takes 1000 kg/m3 times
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
            result('Block without mass in the file: Rapier gives ' + (mass * 1000).toFixed(2) + ' g; 1000 kg/m3 times the volume of its mesh is ' + (volume * 1e6).toFixed(2) + ' g.');
            if (Math.abs(mass - 1000 * volume) / (1000 * volume) > 0.01) {
                problems.push('The block mass is not that of its volume');
            }
        }
        // The balls have a mass but no inertia: the inertia of the sphere of
        // Rapier, scaled to the mass, 2/5 m r^2.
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
            const model = driveModel(drive, start.inertia, start.from, start.target, response.length, SOLVER.iterations);
            const measured = responseFacts(response, start.from, start.target);
            const theory = responseFacts(model, start.from, start.target);
            let rms = 0;
            response.forEach(function (v, i) { rms += (v - model[i]) * (v - model[i]); });
            rms = Math.sqrt(rms / response.length);
            const saturated = mark.response.filter(function (entry) { return entry[3]; }).length * TIME_STEP;
            const modelSaturated = model.saturated;
            mark.facts = { measured: measured, theory: theory, rms: rms, saturated: saturated, modelSaturated: modelSaturated, inertia: start.inertia, largestInertia: start.largestInertia };
            result((name === 'small' ? 'Step of 0.2 rad' : 'Step of 1.2 rad') + ': overshoot ' + (measured.overshoot * 100).toFixed(1) + '% at ' + measured.peakTime.toFixed(3) +
                ' s; model ' + (theory.overshoot * 100).toFixed(1) + '% at ' + theory.peakTime.toFixed(3) + ' s; RMS gap ' + (rms / DEG).toFixed(2) + ' deg' +
                (name === 'big' ? '; at maxForce ' + saturated.toFixed(3) + ' s (model ' + modelSaturated.toFixed(3) + ' s); inertia about J1 up to ' + start.largestInertia.toFixed(4) + ' kg m2' : '') + '.');
            if (measured.overshoot <= 0 || Math.abs(measured.overshoot - theory.overshoot) > DRIVE_OVERSHOOT_GAP[name] || Math.abs(measured.peakTime - theory.peakTime) > 0.1 * theory.peakTime ||
                rms > 0.01 * Math.abs(start.target - start.from) + 0.002) {
                problems.push('The ' + name + ' step does not follow the model');
            }
        }
        result('Inertia about J1 from the mass properties: ' + stats.marks.small.start.inertia.toFixed(4) + ' kg m2. Rapier keeps the energy of the chain of joints; on the big step the arm bends out and swings past by more than one rigid body.');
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
        const padMaterial = description.physicsMaterials[description.colliders[description.bodies[finger.bodyB].colliders[0]].material];
        const blockMaterial = description.physicsMaterials[description.colliders[description.bodies[stats.block].colliders[0]].material];
        const pads = GP.contactValues(padMaterial, blockMaterial);
        const engine = rapierContact(padMaterial, blockMaterial);
        const weight = world.massProps[stats.block].mass * G;
        const hold = engine.friction * (forces[0] + forces[1]);
        result('Friction ' + pads.staticFriction.toFixed(2) + ' static and ' + pads.dynamicFriction.toFixed(2) + ' dynamic (average of the two materials); Rapier has one coefficient, the dynamic one: the fingers can hold ' +
            hold.toFixed(2) + ' N; the block weighs ' + weight.toFixed(2) + ' N.');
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
        const local = relativeTo(zone.local, bodyPoses()[stats.block]).t;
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
// How far the overshoot of a step of J1 may be from that of one body with
// the inertia of the arm, either way. On the step of 0.2 rad Rapier is 0.07%
// from the model. On the step of 1.2 rad J1 turns at up to 18 rad/s, the arm
// bends out by up to 7.4 degrees at J2 to J4, and its inertia about J1 grows
// from 0.0437 to 0.0471 kg m^2: the arm swings past by 0.8% more than one
// rigid body (with the larger inertia throughout, the model gives 4.8%).
const DRIVE_OVERSHOOT_GAP = { small: 0.003, big: 0.01 };

// ---- Each step ----

function measure() {
    const now = physicsTicks * TIME_STEP;
    // The inertia about the stepped joint, at the start and at its largest:
    // the arm bends out as it turns fast.
    if (stats.stepStart && !stats.stepStart.marked) {
        const poses = bodyPoses();
        const joint = armJoint(stats.stepStart.joint);
        const axis = JS.driveAxis(joint, joint.drives[0], poses);
        const inertia = JS.inertiaAbout(JS.distalBodies(description.joints, arm.joints[stats.stepStart.joint]), poses, world.massProps, axis.point, axis.axis);
        if (stats.stepStart.inertia === undefined) {
            stats.stepStart.inertia = inertia;
        }
        stats.stepStart.largestInertia = Math.max(stats.stepStart.largestInertia || 0, inertia);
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
        // An impact is falling first and rising later (Havok has a step at
        // rest between them; Rapier does not).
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

// One step of the drives and the program, before each step of Rapier.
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

// Trigger events of the step: Rapier reports when a collider starts and
// stops touching a sensor.
function readTriggers() {
    eventQueue.drainCollisionEvents(function (first, second, started) {
        const trigger = world.triggerOf.has(first) ? world.triggerOf.get(first) : world.triggerOf.get(second);
        if (trigger === undefined) {
            return;
        }
        const other = world.triggerOf.has(first) ? second : first;
        const body = world.bodyOf.has(other) ? world.bodyOf.get(other) : -1;
        const type = started ? 'TRIGGER_ENTERED' : 'TRIGGER_EXITED';
        stats.events.push({ type: type, trigger: trigger, body: body, time: physicsTicks * TIME_STEP });
        const inside = stats.inside.get(trigger) || new Set();
        if (started) {
            inside.add(body);
        } else {
            inside.delete(body);
        }
        stats.inside.set(trigger, inside);
    });
}

// One tick: the drives and the program, then a step of Rapier.
function stepPhysics(dt) {
    control(dt);
    for (const hook of hooks) {
        hook();
    }
    physics.step(eventQueue);
    readTriggers();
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
    physics = new RAPIER.World({ x: 0, y: -G / gravityScale, z: 0 });
    physics.timestep = TIME_STEP;
    physics.integrationParameters.numSolverIterations = SOLVER.iterations;
    physics.integrationParameters.numInternalPgsIterations = SOLVER.pgs;
    physics.integrationParameters.contact_natural_frequency = SOLVER.contactFrequency;
    eventQueue = new RAPIER.EventQueue(true);
    entities = [[], []];
    hooks = [];
    world = buildWorld();
    try {
        arm = K.create(description);
    } catch (error) {
        arm = null;
    }
    stats = freshStats();
    command = freshCommand();
    buildEntities();
    display = createDisplay();
    task = new ArmTask({ begin: beginStep, finish: function () {}, trouble: stepTrouble, mark: markStep, ended: programEnded });
    refreshEntities(app, staticEntities.concat(entities[0]));
    overlayPass.clearEntities();
    overlayPass.addEntities(entities[1]);
}

// What is drawn besides the file: where the program wants the grasp point,
// and the trigger, green while a part is inside. Neither is a body.
function createDisplay() {
    const result = {};
    result.target = createMesh(app.engine, { type: 'sphere', radius: 0.008, widthSegments: 12, heightSegments: 8, material: materials.target });
    result.targetVisible = false;
    setVisible(result.target, false);
    entities[1].push(result.target);
    result.zones = world.triggers.filter(function (t) { return t.entry.shape && t.entry.shape.type === 'box'; }).map(function (t) {
        const size = t.entry.shape.size;
        const box = createMesh(app.engine, { type: 'box', size: { x: size[0], y: size[1], z: size[2] }, material: materials.zone });
        setPose(box, t.entry.body === -1 ? t.entry.local : GP.composePose(bodyPoses()[t.entry.body], t.entry.local));
        entities[0].push(box);
        return { entity: box, entry: t.entry, trigger: GP.triggerOwner(description, t.entry.index), full: null };
    });
    return result;
}

function updateDisplay() {
    const visible = Boolean(command.tcp) && task.busy;
    display.targetVisible = visible;
    setVisible(display.target, visible);
    if (command.tcp) {
        setPose(display.target, { t: command.tcp, r: [0, 0, 0, 1] });
    }
    for (const zone of display.zones) {
        const inside = stats.inside.get(zone.trigger);
        const full = Boolean(inside && inside.size > 0);
        if (zone.entry.body >= 0) {
            setPose(zone.entity, GP.composePose(bodyPoses()[zone.entry.body], zone.entry.local));
        }
        if (zone.full !== full) {
            // The zone material is shared by every zone; this file has one.
            materials.zone.setParameter('baseColorFactor', full ? Rn.Vector4.fromCopy4(0x16 / 255, 0xa3 / 255, 0x4a / 255, 0.4)
                : Rn.Vector4.fromCopy4(0x94 / 255, 0xa3 / 255, 0xb8 / 255, 0.25));
            zone.full = full;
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

// The meshes and wireframes where Rapier has the bodies, the readouts, and a
// frame.
function draw() {
    const poses = bodyPoses();
    for (const mesh of world.meshes) {
        if (mesh.body >= 0) {
            setPose(mesh.entity, GP.composePose(poses[mesh.body], mesh.local));
        }
    }
    for (const shape of world.shapes) {
        setPose(shape.entity, { t: arr(shape.collider.translation()), r: arrQ(shape.collider.rotation()) });
    }
    updateReadouts();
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
    for (const shape of world.shapes) {
        setVisible(shape.entity, visible);
    }
}

// A new world. The Auto Demo keeps its count of programs from stage to stage.
// The Rapier world frees every body, collider and joint in it; the event
// queue is freed on its own.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
    }
    app.renderPass.clearEntities();
    overlayPass.clearEntities();
    entities.forEach(function (list) { disposeEntities(app.engine, list); });
    eventQueue.free();
    physics.free();
    loop.reset();
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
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
        stage.resetCamera();
        resetSimulation();
    });
    syncControls();
}

// A grid of 10 cm on the floor, as in the Babylon.js sample.
function createStaticScene() {
    const lines = [];
    for (let i = -10; i <= 10; i++) {
        lines.push(i / 10, 0.001, -1, i / 10, 0.001, 1);
        lines.push(-1, 0.001, i / 10, 1, 0.001, i / 10);
    }
    staticEntities.push(linesEntity(lines, materials.grid));
}

// Counts of what a world is made of, to see that Reset leaves nothing
// behind.
function counts() {
    return {
        bodies: physics.bodies.len(),
        colliders: physics.colliders.len(),
        impulseJoints: physics.impulseJoints.len(),
        entities: app.engine.entityRepository.getEntitiesNumber(),
        pageEntities: staticEntities.length + entities.reduce(function (sum, list) { return sum + list.length; }, 0),
        materials: looks.size,
        shapes: world.shapes.filter(function (shape) { return shape.entity.getSceneGraph().isVisible; }).length
    };
}

// The size of the wireframe of each collider in the space of the collider,
// against the size of its shape in the file.
function shapeSizes() {
    return world.shapes.map(function (shape) {
        const lines = shapeLines(shape.collider);
        const low = [Infinity, Infinity, Infinity], high = [-Infinity, -Infinity, -Infinity];
        for (let i = 0; i < lines.length; i += 3) {
            for (let k = 0; k < 3; k++) {
                low[k] = Math.min(low[k], lines[i + k]);
                high[k] = Math.max(high[k], lines[i + k]);
            }
        }
        const s = shape.entry.shape;
        let size;
        if (s.type === 'box') {
            size = s.size;
        } else if (s.type === 'sphere') {
            size = [2 * s.radius, 2 * s.radius, 2 * s.radius];
        } else if (s.type === 'capsule') {
            const r = Math.max(s.radiusTop, s.radiusBottom);
            size = [2 * r, s.height + s.radiusTop + s.radiusBottom, 2 * r];
        } else if (s.type === 'cylinder') {
            const r = Math.max(s.radiusTop, s.radiusBottom);
            size = [2 * r, s.height, 2 * r];
        } else if (s.type === 'plane') {
            size = [s.sizeX || PLANE.size, PLANE.thickness, s.sizeZ || PLANE.size];
        } else {
            const geometry = meshGeometry(shape.entry.mesh, s.scale);
            const a = [Infinity, Infinity, Infinity], b = [-Infinity, -Infinity, -Infinity];
            for (let i = 0; i < geometry.points.length; i += 3) {
                for (let k = 0; k < 3; k++) {
                    a[k] = Math.min(a[k], geometry.points[i + k]);
                    b[k] = Math.max(b[k], geometry.points[i + k]);
                }
            }
            size = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        }
        return { name: shape.entry.name, drawn: [high[0] - low[0], high[1] - low[1], high[2] - low[2]], size: size };
    });
}

// The state and functions that tests/rhodonite-rapier/gltf_physics_robot_arm.js
// uses. Positions are in the frame of the glTF file, as arrays, unless they
// belong to Rapier or Rhodonite.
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
    DEFAULT_MATERIAL: DEFAULT_MATERIAL,
    SOLVER: SOLVER,
    RAPIER: RAPIER,
    Rn: Rn,
    RHODONITE_VERSION: RHODONITE_VERSION,
    RAPIER_VERSION: RAPIER_VERSION,
    get app() { return app; },
    get physics() { return physics; },
    get world() { return world; },
    get stage() { return stage; },
    get description() { return description; },
    set description(value) { description = value; },
    get arm() { return arm; },
    get task() { return task; },
    get stats() { return stats; },
    get command() { return command; },
    get display() { return display; },
    get runs() { return runs; },
    get physicsTicks() { return physicsTicks; },
    get paused() { return paused; },
    get shapesVisible() { return shapesVisible; },
    get autoDemo() { return autoDemo; },
    get resetPending() { return resetPending; },
    get hooks() { return hooks; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get manual() { return manual; },
    set manual(value) { manual = value; },
    get gravityScale() { return gravityScale; },
    set gravityScale(value) { gravityScale = value; },
    get driveAs() { return driveAs; },
    set driveAs(value) { driveAs = value; },
    get renderer() { return app.renderer; },
    step: function () { stepPhysics(TIME_STEP); },
    setDemo: setDemo,
    resetSimulation: resetSimulation,
    useDescription: useDescription,
    setPhysicsShapes: setPhysicsShapes,
    runProgram: runProgram,
    updateReadouts: updateReadouts,
    setPaused: setPaused,
    stepOnce: stepOnce,
    nextStage: nextStage,
    scenarioSettings: scenarioSettings,
    snapshot: snapshot,
    bodyPoses: bodyPoses,
    massOf: massOf,
    groupsOf: groupsOf,
    groupsInteract: groupsInteract,
    rapierContact: rapierContact,
    shapeSizes: shapeSizes,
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
    // The camera of the Babylon.js sample. Its scene is right-handed, as is
    // Rhodonite, and createStage mirrors the Babylon.js frame of the other
    // samples in Z, so alpha and the Z of the target are given mirrored.
    stage = createStage(app, canvas, { alpha: -CAMERA[0], beta: CAMERA[1], radius: CAMERA[2], target: [CAMERA[3], CAMERA[4], -CAMERA[5]], fov: 0.8,
        nearest: 0.5, farthest: 6 });
    overlayPass = new Rn.RenderPass(app.engine);
    overlayPass.toClearColorBuffer = false;
    overlayPass.toClearDepthBuffer = true;
    app.expression.addRenderPasses([overlayPass]);
    createMaterials();
    createStaticScene();
    description = await GP.load(FILE);
    if (description.errors.length) {
        throw new Error('The glTF file has errors:\n' + description.errors.map(function (e) { return e.path + ': ' + e.message; }).join('\n'));
    }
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
