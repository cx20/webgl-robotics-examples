// The glTF Physics Robot Arm sample: the page reads robot_arm.gltf
// with GltfPhysics, builds Havok bodies, shapes and constraints from its
// KHR_physics_rigid_bodies and KHR_implicit_shapes extensions, applies the
// joint drives of the file in every step, and runs programs that measure
// what Havok does against what the numbers of the file say.
//
// The drives and Havok step 960 times a second: the drives are springs and
// dampers worked out in each step, and the wrist and fingers are light.
const TIME_STEP = 1 / 960;
const DEG = Math.PI / 180;
const G = 9.81;
const GP = GltfPhysics;
const JS = GltfJointSpace;
const K = ArmKinematics;
const P = ArmPrograms;
// The file is shared by the four stacks, in assets/models/gltf/ of the repository.
const FILE = '../../../../assets/models/gltf/robot_arm.gltf?v=20261204c';
// The gravity of the Havok world is this many times weaker than gravity, and
// every body takes it this many times over (see createScene).
let gravityScale = 1e6;
// Shapes without a physics material in the file get the defaults of the
// specification.
const DEFAULT_MATERIAL = { staticFriction: 0.6, dynamicFriction: 0.6, restitution: 0 };
const UNFILTERED = { membership: 1, collide: 0xFFFFFFFF };
// A plane of KHR_implicit_shapes becomes a box this thick below it, and this
// wide where the plane has no size.
const PLANE = { thickness: 0.1, size: 200 };
const SHAPE_ALPHA = 0.3;
const DEMO_START_SECONDS = 0.5;
const DEMO_PAUSE_SECONDS = 2.5;
const CAMERA = [0.95, 1.1, 1.45, -0.08, 0.12, -0.03];
const SCENARIOS = [
    { key: 'load', name: 'Load the file', program: function () { return P.load; },
        say: 'Bodies, shapes and joints from the file; the drives hold and move the arm.',
        label: 'Stage 1: load. The page has read the glTF file and built 11 bodies, 18 colliders, a trigger and 6 joints in Havok. It checks their masses and inertias against the file, and every joint follows its drive.' },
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

let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let physicsViewer;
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

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    if (engine) {
        engine.stopRenderLoop();
    }
}

async function createEngine() {
    const requested = new URLSearchParams(location.search).get('renderer') || 'auto';
    if (!['auto', 'webgl', 'webgpu'].includes(requested)) {
        throw new Error('Unknown renderer. Use auto, webgl or webgpu.');
    }
    let fallback = '';
    if (requested !== 'webgl') {
        let gpuEngine;
        try {
            if (await BABYLON.WebGPUEngine.IsSupportedAsync) {
                gpuEngine = new BABYLON.WebGPUEngine(canvas, { antialias: true });
                await gpuEngine.initAsync({
                    jsPath: RoboticsCdn.shaderFile('glslang/glslang.js'),
                    wasmPath: RoboticsCdn.shaderFile('glslang/glslang.wasm')
                }, {
                    jsPath: RoboticsCdn.shaderFile('twgsl/twgsl.js'),
                    wasmPath: RoboticsCdn.shaderFile('twgsl/twgsl.wasm')
                });
                document.getElementById('status').textContent = 'WebGPU | Havok | Physics: 960 Hz';
                return gpuEngine;
            }
            fallback = 'WebGPU unavailable';
        } catch (error) {
            console.warn('WebGPU initialization failed; falling back to WebGL.', error);
            fallback = 'WebGPU initialization failed: ' + error.message;
            if (gpuEngine) {
                try {
                    gpuEngine.dispose();
                } catch (disposeError) {
                    console.warn('Could not fully dispose the partially initialized WebGPU engine.', disposeError);
                }
            }
            const replacement = canvas.cloneNode(false);
            canvas.replaceWith(replacement);
            canvas = replacement;
        }
    }
    const glEngine = new BABYLON.Engine(canvas, true);
    document.getElementById('status').textContent = 'WebGL ' + glEngine.webGLVersion +
        ' | Havok | Physics: 960 Hz' + (fallback ? ' | ' + fallback + '; using WebGL.' : '');
    return glEngine;
}

function v3(a) {
    return new BABYLON.Vector3(a[0], a[1], a[2]);
}

function q4(a) {
    return new BABYLON.Quaternion(a[0], a[1], a[2], a[3]);
}

function arr(v) {
    return [v.x, v.y, v.z];
}

function unlit(name, hex, currentScene) {
    const result = new BABYLON.StandardMaterial(name, currentScene);
    result.diffuseColor = BABYLON.Color3.FromHexString(hex);
    result.emissiveColor = result.diffuseColor;
    result.disableLighting = true;
    return result;
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

// ---- Building Babylon.js and Havok objects from the description ----

// A material of the glTF file. The base colour of glTF is linear; the
// standard material of Babylon.js takes it in gamma space.
function lookOf(index, currentScene, cache) {
    if (index === undefined || !description.materials[index]) {
        index = -1;
    }
    if (!cache.has(index)) {
        const result = new BABYLON.StandardMaterial('gltf-material-' + index, currentScene);
        const m = index >= 0 ? description.materials[index] : { color: [0.8, 0.8, 0.8, 1], metallic: 0, roughness: 1, name: 'default' };
        result.diffuseColor = new BABYLON.Color3(m.color[0], m.color[1], m.color[2]).toGammaSpace();
        result.alpha = m.color[3];
        const shine = 0.08 + 0.3 * (1 - m.roughness);
        result.specularColor.set(shine, shine, shine);
        result.backFaceCulling = !m.doubleSided;
        // Front faces of glTF are counter-clockwise.
        result.sideOrientation = BABYLON.Material.CounterClockWiseSideOrientation;
        cache.set(index, result);
    }
    return cache.get(index);
}

// A Babylon.js mesh of one primitive of a glTF mesh, scaled by `scale`.
function primitiveMesh(name, primitive, scale, currentScene) {
    const positions = Float32Array.from(primitive.positions);
    for (let i = 0; i < positions.length; i += 3) {
        positions[i] *= scale[0];
        positions[i + 1] *= scale[1];
        positions[i + 2] *= scale[2];
    }
    const data = new BABYLON.VertexData();
    data.positions = positions;
    data.indices = primitive.triangles;
    if (primitive.normals && scale[0] === scale[1] && scale[1] === scale[2]) {
        data.normals = primitive.normals;
    } else {
        const normals = [];
        BABYLON.VertexData.ComputeNormals(positions, primitive.triangles, normals);
        data.normals = normals;
    }
    const mesh = new BABYLON.Mesh(name, currentScene);
    data.applyToMesh(mesh);
    return mesh;
}

// A mesh that only gives Havok the points or triangles of a collider: it is
// disposed once the shape is made.
function geometryMesh(meshIndex, scale, currentScene) {
    const parts = description.meshes[meshIndex].primitives.filter(function (p) { return p.triangles; });
    const meshes = parts.map(function (p, i) { return primitiveMesh('collider-geometry-' + i, p, scale, currentScene); });
    const mesh = meshes.length === 1 ? meshes[0] : BABYLON.Mesh.MergeMeshes(meshes, true, true);
    mesh.isVisible = false;
    mesh.isPickable = false;
    return mesh;
}

// A mesh of points, for a convex hull.
function pointsMesh(points, currentScene) {
    const mesh = new BABYLON.Mesh('collider-points', currentScene);
    const data = new BABYLON.VertexData();
    data.positions = points.flat();
    const indices = [];
    for (let i = 2; i < points.length; i++) {
        indices.push(0, i - 1, i);
    }
    data.indices = indices;
    data.applyToMesh(mesh);
    mesh.isVisible = false;
    mesh.isPickable = false;
    return mesh;
}

// Points around a cylinder (32 around each end) or a capsule with different
// radii at its ends.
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

function hullOf(points, currentScene) {
    const mesh = pointsMesh(points, currentScene);
    const hull = new BABYLON.PhysicsShapeConvexHull(mesh, currentScene);
    mesh.dispose();
    return hull;
}

// A Havok shape for a collider or trigger of the description, in the space
// of its node (scale included). Boxes and cylinders are convex hulls, as in
// every Babylon.js + Havok sample: Havok rounds the edges of its own box and
// cylinder shapes, and the physics viewer draws only their core, 15 mm
// smaller on every side for a box.
function havokShape(entry, currentScene, notes) {
    const shape = entry.shape;
    const zero = BABYLON.Vector3.Zero();
    if (shape.type === 'box') {
        return hullOf(boxPoints(shape.size, [0, 0, 0]), currentScene);
    }
    if (shape.type === 'sphere') {
        return new BABYLON.PhysicsShapeSphere(zero, shape.radius, currentScene);
    }
    if (shape.type === 'capsule' && Math.abs(shape.radiusTop - shape.radiusBottom) < 1e-9) {
        const h = shape.height / 2;
        return new BABYLON.PhysicsShapeCapsule(new BABYLON.Vector3(0, -h, 0), new BABYLON.Vector3(0, h, 0), shape.radiusTop, currentScene);
    }
    if (shape.type === 'capsule' || shape.type === 'cylinder') {
        if (shape.type === 'capsule') {
            notes.push(entry.name + ': a capsule with two radii is the convex hull of points around its two ends.');
        }
        return hullOf(taperedPoints(shape), currentScene);
    }
    if (shape.type === 'plane') {
        notes.push(entry.name + ': a plane is a box ' + PLANE.thickness + ' m thick below it' + (shape.doubleSided ? ', so only its top side collides' : '') + '.');
        const size = [shape.sizeX || PLANE.size, PLANE.thickness, shape.sizeZ || PLANE.size];
        return hullOf(boxPoints(size, [0, -PLANE.thickness / 2, 0]), currentScene);
    }
    if (shape.type === 'hull' || shape.type === 'mesh') {
        const mesh = geometryMesh(entry.mesh, shape.scale, currentScene);
        const result = shape.type === 'hull'
            ? new BABYLON.PhysicsShapeConvexHull(mesh, currentScene)
            : new BABYLON.PhysicsShapeMesh(mesh, currentScene);
        mesh.dispose();
        return result;
    }
    throw new Error('Unknown shape type ' + shape.type);
}

function combineMode(name) {
    const C = BABYLON.PhysicsMaterialCombineMode;
    return { average: C.ARITHMETIC_MEAN, minimum: C.MINIMUM, maximum: C.MAXIMUM, multiply: C.MULTIPLY }[name || 'average'];
}

// The physics material and filter of a collider on its Havok shape.
function dress(shape, entry) {
    const m = entry.material === undefined ? DEFAULT_MATERIAL : description.physicsMaterials[entry.material];
    shape.material = {
        staticFriction: m.staticFriction, friction: m.dynamicFriction, restitution: m.restitution,
        frictionCombine: combineMode(m.frictionCombine), restitutionCombine: combineMode(m.restitutionCombine)
    };
    const filter = entry.filter === undefined ? UNFILTERED : description.filters[entry.filter];
    shape.filterMembershipMask = filter.membership;
    shape.filterCollideMask = filter.collide;
    if (entry.trigger) {
        shape.isTrigger = true;
    }
}

function isIdentity(local) {
    return Math.hypot(local.t[0], local.t[1], local.t[2]) < 1e-9 && Math.abs(Math.abs(local.r[3]) - 1) < 1e-9;
}

// One Havok shape for several colliders (and triggers) of a body: a
// container when they are more than one or not at the origin of the body.
// Havok uses the filter of the outer shape only, so a body takes the filter
// of its first collider.
function bodyShape(entries, name, currentScene, notes, shapes) {
    if (entries.length === 1 && isIdentity(entries[0].local)) {
        const shape = havokShape(entries[0], currentScene, notes);
        dress(shape, entries[0]);
        return shape;
    }
    const container = new BABYLON.PhysicsShapeContainer(currentScene);
    for (const entry of entries) {
        const child = havokShape(entry, currentScene, notes);
        dress(child, entry);
        container.addChild(child, v3(entry.local.t), q4(entry.local.r));
        // Disposing a container leaves its children: they are disposed too.
        shapes.push(child);
    }
    const first = entries.find(function (e) { return !e.trigger; }) || entries[0];
    const filters = new Set(entries.map(function (e) { return e.filter; }));
    if (filters.size > 1) {
        notes.push(name + ': its colliders have different filters; the body takes the filter of ' + first.name + '.');
    }
    const filter = first.filter === undefined ? UNFILTERED : description.filters[first.filter];
    container.filterMembershipMask = filter.membership;
    container.filterCollideMask = filter.collide;
    return container;
}

function poseNode(name, pose, currentScene) {
    const node = new BABYLON.TransformNode(name, currentScene);
    node.position = v3(pose.t);
    node.rotationQuaternion = q4(pose.r);
    return node;
}

// The bodies, static colliders, triggers, joints and meshes of the
// description.
function buildWorld(currentScene, shadow) {
    const notes = [];
    const looks = new Map();
    const plugin = currentScene.getPhysicsEngine().getPhysicsPlugin();
    const result = {
        bodies: [], statics: [], triggers: [], constraints: [], anchor: null, massProps: [], meshes: [], notes: notes,
        bodyOf: new Map(), triggerOf: new Map(), staticOf: new Map(), shapes: [], jointState: []
    };
    // Moving bodies.
    description.bodies.forEach(function (desc) {
        const node = poseNode(desc.name, desc.pose, currentScene);
        const kinematic = desc.kinematic || desc.mass === Infinity;
        if (desc.mass === Infinity && !desc.kinematic) {
            notes.push(desc.name + ': an infinite mass makes a body that Havok moves only by its velocity.');
        }
        const body = new BABYLON.PhysicsBody(node, kinematic ? BABYLON.PhysicsMotionType.ANIMATED : BABYLON.PhysicsMotionType.DYNAMIC, false, currentScene);
        const entries = desc.colliders.map(function (i) { return description.colliders[i]; })
            .concat(description.triggers.filter(function (t) { return t.body === desc.index && t.shape; }));
        let shape = null;
        if (entries.length) {
            shape = bodyShape(entries, desc.name, currentScene, notes, result.shapes);
            body.shape = shape;
            result.shapes.push(shape);
        }
        // Mass properties: those of the file where it has them, the rest from
        // the shapes as Havok works them out (with a density of 1000 kg/m3).
        // Havok takes the moments of inertia for a mass of 1.
        const computed = body.getMassProperties();
        const mass = desc.mass !== undefined && isFinite(desc.mass) ? desc.mass : computed.mass;
        let unitInertia = computed.inertia.clone();
        let orientation = computed.inertiaOrientation.clone();
        if (desc.inertiaDiagonal) {
            unitInertia = v3(desc.inertiaDiagonal.map(function (v) { return isFinite(v) ? v / mass : 1e12; }));
            orientation = desc.inertiaOrientation ? q4(desc.inertiaOrientation) : BABYLON.Quaternion.Identity();
        }
        const props = {
            mass: mass, centerOfMass: desc.centerOfMass ? v3(desc.centerOfMass) : computed.centerOfMass.clone(),
            inertia: unitInertia, inertiaOrientation: orientation
        };
        if (!kinematic) {
            body.setMassProperties(props);
            body.setLinearDamping(0);
            body.setAngularDamping(0);
            body.setGravityFactor(desc.gravityFactor * gravityScale);
            plugin.setActivationControl(body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
        }
        body.setLinearVelocity(v3(desc.linearVelocity));
        body.setAngularVelocity(v3(desc.angularVelocity));
        result.bodies.push({ node: node, body: body, shape: shape, computed: computed, kinematic: kinematic });
        result.massProps.push({
            mass: kinematic ? Infinity : mass, centerOfMass: arr(props.centerOfMass),
            inertia: kinematic ? [Infinity, Infinity, Infinity] : arr(props.inertia).map(function (v) { return v * mass; }),
            inertiaOrientation: [props.inertiaOrientation.x, props.inertiaOrientation.y, props.inertiaOrientation.z, props.inertiaOrientation.w]
        });
        result.bodyOf.set(body, desc.index);
    });
    // Static colliders and triggers: one static body each, at the pose of
    // its node.
    const staticBody = function (entry, list) {
        const node = poseNode(entry.name, entry.local, currentScene);
        const body = new BABYLON.PhysicsBody(node, BABYLON.PhysicsMotionType.STATIC, false, currentScene);
        const shape = havokShape(entry, currentScene, notes);
        dress(shape, entry);
        body.shape = shape;
        result.shapes.push(shape);
        list.push({ node: node, body: body, shape: shape, entry: entry });
        return body;
    };
    description.colliders.filter(function (c) { return c.body === -1; }).forEach(function (entry) {
        result.staticOf.set(entry.index, { body: staticBody(entry, result.statics), entry: entry });
    });
    description.triggers.forEach(function (entry) {
        if (entry.compound) {
            return;
        }
        let body;
        if (entry.body === -1) {
            body = staticBody(entry, result.triggers);
        } else {
            body = result.bodies[entry.body].body;
            result.triggers.push({ node: result.bodies[entry.body].node, body: body, entry: entry });
        }
        result.triggerOf.set(body, GP.triggerOwner(description, entry.index));
    });
    // Joints.
    description.joints.forEach(function (joint) {
        result.constraints.push(buildJoint(joint, result, currentScene, notes));
        result.jointState.push(null);
    });
    // Meshes of the nodes, on their bodies.
    description.meshNodes.forEach(function (entry) {
        const mesh = description.meshes[entry.mesh];
        mesh.primitives.forEach(function (primitive, i) {
            if (!primitive.triangles) {
                return;
            }
            const m = primitiveMesh(description.nodes[entry.node].name + (i ? ' ' + i : ''), primitive, entry.local.s, currentScene);
            m.material = lookOf(primitive.material, currentScene, looks);
            m.position = v3(entry.local.t);
            m.rotationQuaternion = q4(entry.local.r);
            if (entry.body >= 0) {
                m.parent = result.bodies[entry.body].node;
            }
            m.isPickable = false;
            // Moving bodies cast shadows; everything takes them.
            if (entry.body >= 0) {
                shadow.addShadowCaster(m);
            }
            m.receiveShadows = true;
            result.meshes.push(m);
        });
    });
    return result;
}

// A static body at the origin of the world, for joints to the world.
function worldAnchor(target, currentScene) {
    if (!target.anchor) {
        const node = new BABYLON.TransformNode('world anchor', currentScene);
        node.rotationQuaternion = BABYLON.Quaternion.Identity();
        target.anchor = new BABYLON.PhysicsBody(node, BABYLON.PhysicsMotionType.STATIC, false, currentScene);
    }
    return target.anchor;
}

// A Havok 6DoF constraint for a joint of the description. Havok measures
// angles about the X axis of its frames over the full turn, so the frame
// axis of a joint that turns about one axis becomes X; the axes of the
// limits move with it.
function buildJoint(joint, target, currentScene, notes) {
    const A = BABYLON.PhysicsConstraintAxis;
    const locked = function (kind, i) {
        return joint.limits.some(function (l) {
            return l.kind === kind && l.axes.indexOf(i) >= 0 && l.min === 0 && l.max === 0 && l.stiffness === undefined;
        });
    };
    const free = [0, 1, 2].filter(function (i) { return !locked('angular', i); });
    const k = free.length === 1 ? free[0] : 0;
    const unit = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    const axisIn = function (frame, i) { return v3(GP.Q.rotate(frame.r, unit[i])); };
    const havokAxis = function (kind, i) {
        const j = (i - k + 3) % 3;
        return kind === 'linear' ? [A.LINEAR_X, A.LINEAR_Y, A.LINEAR_Z][j] : [A.ANGULAR_X, A.ANGULAR_Y, A.ANGULAR_Z][j];
    };
    const limits = [];
    const seen = new Set();
    const add = function (axis, min, max, limit) {
        if (seen.has(axis)) {
            notes.push(joint.name + ': an axis has two limits; the last one counts.');
        }
        seen.add(axis);
        const entry = { axis: axis };
        if (min !== undefined) entry.minLimit = min;
        if (max !== undefined) entry.maxLimit = max;
        if (limit.stiffness !== undefined) {
            // Babylon.js locks an axis whose limits are both zero, which
            // would lose the softness.
            if (entry.minLimit === 0 && entry.maxLimit === 0) {
                entry.minLimit = -1e-6;
                entry.maxLimit = 1e-6;
            }
            entry.stiffness = limit.stiffness;
            entry.damping = limit.damping;
        }
        for (let i = limits.length - 1; i >= 0; i--) {
            if (limits[i].axis === axis) {
                limits.splice(i, 1);
            }
        }
        limits.push(entry);
    };
    for (const limit of joint.limits) {
        const zero = limit.max === 0 && (limit.min === undefined || limit.min === 0);
        if (limit.axes.length === 1) {
            add(havokAxis(limit.kind, limit.axes[0]), limit.min, limit.max, limit);
        } else if (limit.kind === 'linear' && limit.axes.length === 3 && !zero) {
            add(A.LINEAR_DISTANCE, limit.min, limit.max, limit);
        } else if (zero) {
            for (const i of limit.axes) {
                add(havokAxis(limit.kind, i), 0, 0, limit);
            }
        } else {
            notes.push(joint.name + ': a ' + limit.axes.length + 'D ' + limit.kind + ' limit is a range on each axis (a box, not a ' +
                (limit.kind === 'linear' ? 'cylinder' : 'cone') + ').');
            const reach = Math.max(Math.abs(limit.min || 0), Math.abs(limit.max === undefined ? 0 : limit.max));
            for (const i of limit.axes) {
                add(havokAxis(limit.kind, i), limit.max === undefined ? undefined : -reach, limit.max === undefined ? undefined : reach, limit);
            }
        }
    }
    // A side without a body is the static body of the piece its frame is
    // on, so that enableCollision false keeps the joint from rubbing on it;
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
        return { body: worldAnchor(target, currentScene), frame: frame };
    };
    const a = side(joint.bodyA, joint.staticA, joint.frameA);
    const b = side(joint.bodyB, joint.staticB, joint.frameB);
    const constraint = new BABYLON.Physics6DoFConstraint({
        pivotA: v3(a.frame.t), pivotB: v3(b.frame.t),
        axisA: axisIn(a.frame, k), axisB: axisIn(b.frame, k),
        perpAxisA: axisIn(a.frame, (k + 1) % 3), perpAxisB: axisIn(b.frame, (k + 1) % 3),
        collision: joint.enableCollision
    }, limits, currentScene);
    a.body.addConstraint(b.body, constraint);
    return constraint;
}

// ---- Drives ----

function bodyPoses() {
    return world.bodies.map(function (b) {
        const p = b.node.position, r = b.node.rotationQuaternion;
        return { t: [p.x, p.y, p.z], r: [r.x, r.y, r.z, r.w] };
    });
}

function bodyVelocities() {
    return world.bodies.map(function (b) {
        return { linear: arr(b.body.getLinearVelocity()), angular: arr(b.body.getAngularVelocity()) };
    });
}

// The force of every drive from the state before the step, applied as
// impulses for the step: on the connected body along (or about) the drive
// axis, and the opposite on the body of the joint frame.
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
            const impulse = v3(GP.V.scale(axes[drive.axis], out.force * dt));
            const a = joint.bodyA < 0 ? null : world.bodies[joint.bodyA];
            const b = joint.bodyB < 0 ? null : world.bodies[joint.bodyB];
            if (angular) {
                if (b && !b.kinematic) b.body.applyAngularImpulse(impulse);
                if (a && !a.kinematic) a.body.applyAngularImpulse(impulse.negate());
            } else {
                if (b && !b.kinematic) b.body.applyImpulse(impulse, v3(frames.b.t));
                if (a && !a.kinematic) a.body.applyImpulse(impulse.negate(), v3(frames.a.t));
            }
        }
        world.jointState[j] = { positions: positions, rates: rates, forces: forces };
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
            to = K.inverse(arm, step.tcp, P.DOWN);
        } else {
            to = K.inverse(arm, step.tcp, P.DOWN);
        }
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
// Havok integrates (velocity first, then position).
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
        description.bodies.forEach(function (desc, i) {
            const havokProps = world.bodies[i].body.getMassProperties();
            if (desc.mass !== undefined && isFinite(desc.mass)) {
                worstMass = Math.max(worstMass, Math.abs(havokProps.mass - desc.mass) / desc.mass);
            }
            if (desc.inertiaDiagonal) {
                arr(havokProps.inertia).forEach(function (v, k) {
                    worstInertia = Math.max(worstInertia, Math.abs(v * havokProps.mass - desc.inertiaDiagonal[k]) / desc.inertiaDiagonal[k]);
                });
            }
        });
        result('Mass and inertia in Havok against the file: largest difference ' + (worstMass * 100).toExponential(1) + '% and ' + (worstInertia * 100).toExponential(1) + '%.');
        if (worstMass > 1e-5 || worstInertia > 1e-5) {
            problems.push('Mass properties in Havok differ from the file');
        }
        // The block has no mass in the file: Havok takes 1000 kg/m3 times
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
            result('Block without mass in the file: Havok gives ' + (mass * 1000).toFixed(2) + ' g; 1000 kg/m3 times the volume of its mesh is ' + (volume * 1e6).toFixed(2) + ' g.');
            if (Math.abs(mass - 1000 * volume) / (1000 * volume) > 0.01) {
                problems.push('The block mass is not that of its volume');
            }
        }
        // The balls have a mass but no inertia: Havok scales the inertia of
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
            // Havok takes energy out of a chain of joints in each step, so the
            // arm swings past its target by less than one body would: it has
            // to swing past, by no more than the model.
            if (measured.overshoot <= 0 || measured.overshoot > theory.overshoot + 0.003 || Math.abs(measured.peakTime - theory.peakTime) > 0.1 * theory.peakTime ||
                rms > 0.01 * Math.abs(start.target - start.from) + 0.002) {
                problems.push('The ' + name + ' step does not follow the model');
            }
        }
        result('Inertia about J1 from the mass properties: ' + stats.marks.small.start.inertia.toFixed(4) + ' kg m2. The arm swings past by less than the model: Havok takes energy out of a chain of joints at each step (less at shorter steps).');
        return problems.join('; ');
    },
    gravity: function () {
        const problems = [];
        const droop = stats.marks.droop;
        const held = stats.marks.held;
        for (const i of [1, 2]) {
            const sag = gravitySagAt(i, droop.poses);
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

function gravitySagAt(i, poses) {
    return gravitySag(i, poses);
}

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
        // Havok stops a ball in the step of the impact and gives it the
        // velocity of the bounce in the next one, so an impact is falling
        // first and rising later, with a step at rest between them.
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

// One step of the drives and the program, before each step of Havok.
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
            // The next stage needs a new scene, which cannot be made in the
            // middle of a step.
            resetPending = true;
            setTimeout(nextStage, 0);
        }
    }
    physicsTicks++;
}

function onTrigger(event) {
    const trigger = world.triggerOf.has(event.collidedAgainst) ? world.triggerOf.get(event.collidedAgainst) : world.triggerOf.get(event.collider);
    const other = world.triggerOf.has(event.collidedAgainst) ? event.collider : event.collidedAgainst;
    if (trigger === undefined) {
        return;
    }
    const body = world.bodyOf.has(other) ? world.bodyOf.get(other) : -1;
    stats.events.push({ type: event.type, trigger: trigger, body: body, time: physicsTicks * TIME_STEP });
    const inside = stats.inside.get(trigger) || new Set();
    if (event.type === 'TRIGGER_ENTERED') {
        inside.add(body);
    } else {
        inside.delete(body);
    }
    stats.inside.set(trigger, inside);
}

function nextStage() {
    if (!resetPending) {
        return;
    }
    const index = SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    scenario = SCENARIOS[(index + 1) % SCENARIOS.length].key;
    resetSimulation(true);
}

function createScene() {
    const currentScene = new BABYLON.Scene(engine);
    // glTF is right-handed with Y up: so is this scene, and the numbers of
    // the file are used as they are.
    currentScene.useRightHandedSystem = true;
    currentScene.clearColor = new BABYLON.Color4(0.97, 0.98, 0.99, 1);
    // Havok slows every body that hangs in a joint and moves slower than
    // about 0.1 m/s, in proportion to the gravity of its world (see the
    // Impedance Control sample): an arm that holds still on its drives is
    // such a body. So the world of this sample has a millionth of gravity,
    // and every body takes it a million times over (buildWorld).
    currentScene.enablePhysics(new BABYLON.Vector3(0, -G / gravityScale, 0), new BABYLON.HavokPlugin(false, havok));
    currentScene.getPhysicsEngine().setTimeStep(TIME_STEP);
    currentScene.getPhysicsEngine().setSubTimeStep(TIME_STEP * 1000);
    const camera = new BABYLON.ArcRotateCamera('camera', CAMERA[0], CAMERA[1], CAMERA[2],
        new BABYLON.Vector3(CAMERA[3], CAMERA[4], CAMERA[5]), currentScene);
    camera.attachControl(canvas, true);
    camera.lowerRadiusLimit = 0.5;
    camera.upperRadiusLimit = 6;
    camera.upperBetaLimit = Math.PI / 2.02;
    camera.minZ = 0.02;
    camera.wheelDeltaPercentage = 0.01;
    const hemi = new BABYLON.HemisphericLight('hemi', new BABYLON.Vector3(0, 1, 0), currentScene);
    hemi.intensity = 0.7;
    hemi.groundColor = new BABYLON.Color3(0.4, 0.4, 0.4);
    const sun = new BABYLON.DirectionalLight('sun', new BABYLON.Vector3(-0.4, -1, -0.3), currentScene);
    sun.position.set(1.5, 4, 1.2);
    sun.intensity = 0.7;
    const shadow = new BABYLON.ShadowGenerator(2048, sun);
    shadow.useBlurExponentialShadowMap = true;
    shadow.blurKernel = 16;
    const lines = [];
    for (let i = -10; i <= 10; i++) {
        lines.push([new BABYLON.Vector3(i / 10, 0.001, -1), new BABYLON.Vector3(i / 10, 0.001, 1)]);
        lines.push([new BABYLON.Vector3(-1, 0.001, i / 10), new BABYLON.Vector3(1, 0.001, i / 10)]);
    }
    const grid = BABYLON.MeshBuilder.CreateLineSystem('grid-10cm', { lines: lines }, currentScene);
    grid.color = BABYLON.Color3.FromHexString('#7d8da1');
    grid.isPickable = false;

    world = buildWorld(currentScene, shadow);
    try {
        arm = K.create(description);
    } catch (error) {
        arm = null;
    }
    stats = freshStats();
    command = freshCommand();
    display = createDisplay(currentScene);
    task = new ArmTask({ begin: beginStep, finish: function () {}, trouble: stepTrouble, mark: markStep, ended: programEnded });
    physicsViewer = new BABYLON.Debug.PhysicsViewer(currentScene);
    currentScene.getPhysicsEngine().getPhysicsPlugin().onTriggerCollisionObservable.add(onTrigger);
    currentScene.onBeforePhysicsObservable.add(function () { control(TIME_STEP); });
    currentScene.onAfterRenderObservable.add(updateReadouts);
    return currentScene;
}

// What is drawn besides the file: where the program wants the grasp point,
// and the trigger, green while a part is inside. Neither is a body.
function createDisplay(currentScene) {
    const result = {};
    result.target = BABYLON.MeshBuilder.CreateSphere('tcp-target', { diameter: 0.016, segments: 12 }, currentScene);
    result.target.material = unlit('tcp-target-material', '#16a34a', currentScene);
    result.target.isPickable = false;
    result.target.renderingGroupId = 1;
    result.target.setEnabled(false);
    result.zones = world.triggers.filter(function (t) { return t.entry.shape && t.entry.shape.type === 'box'; }).map(function (t) {
        const size = t.entry.shape.size;
        const box = BABYLON.MeshBuilder.CreateBox('trigger-' + t.entry.name, { width: size[0], height: size[1], depth: size[2] }, currentScene);
        box.position = v3(t.entry.local.t);
        box.rotationQuaternion = q4(t.entry.local.r);
        const look = new BABYLON.StandardMaterial('trigger-material', currentScene);
        look.diffuseColor = BABYLON.Color3.FromHexString('#94a3b8');
        look.alpha = 0.25;
        box.material = look;
        box.isPickable = false;
        return { mesh: box, look: look, trigger: GP.triggerOwner(description, t.entry.index) };
    });
    return result;
}

function updateDisplay() {
    display.target.setEnabled(Boolean(command.tcp) && task.busy);
    if (command.tcp) {
        display.target.position = v3(command.tcp);
    }
    for (const zone of display.zones) {
        const inside = stats.inside.get(zone.trigger);
        const full = inside && inside.size > 0;
        zone.look.diffuseColor = BABYLON.Color3.FromHexString(full ? '#16a34a' : '#94a3b8');
        zone.look.alpha = full ? 0.4 : 0.25;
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

function setDemo(enabled) {
    autoDemo = enabled;
    demoWait = 0;
    resetPending = false;
    document.getElementById('demo').checked = enabled;
}

function setPaused(value) {
    paused = value;
    scene.physicsEnabled = !paused;
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

// Advances the simulation by one physics tick while paused.
function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    control(TIME_STEP);
    const physics = scene.getPhysicsEngine();
    physics.getPhysicsPlugin().executeStep(TIME_STEP, physics.getBodies());
    updateReadouts();
}

function shapeBodies() {
    return world.bodies.map(function (b) { return b.body; })
        .concat(world.statics.map(function (b) { return b.body; }))
        .concat(world.triggers.filter(function (t) { return t.entry.body === -1; }).map(function (t) { return t.body; }));
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const body of shapeBodies()) {
        if (visible) {
            const mesh = physicsViewer.showBody(body);
            if (mesh && mesh.material) {
                mesh.material.alpha = SHAPE_ALPHA;
            }
        } else {
            physicsViewer.hideBody(body);
        }
    }
}

function disposeWorld() {
    physicsViewer.dispose();
    world.constraints.forEach(function (constraint) { constraint.dispose(); });
    shapeBodies().forEach(function (body) { body.dispose(); });
    if (world.anchor) {
        world.anchor.dispose();
    }
    // Containers before their children.
    world.shapes.slice().reverse().forEach(function (shape) { shape.dispose(); });
}

// A new scene. The Auto Demo keeps its count of programs from stage to stage.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
    }
    disposeWorld();
    scene.dispose();
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
    scene = createScene();
    syncControls();
}

// Builds the scene from another description (tests use it with small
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
        resetSimulation();
    });
    syncControls();
}

async function init() {
    engine = await createEngine();
    engine.renderEvenInBackground = false;
    havok = await HavokPhysics({ locateFile: RoboticsCdn.havokFile });
    description = await GP.load(FILE);
    if (description.errors.length) {
        throw new Error('The glTF file has errors:\n' + description.errors.map(function (e) { return e.path + ': ' + e.message; }).join('\n'));
    }
    scene = createScene();
    setupControls();
    document.getElementById('controls').disabled = false;
    engine.runRenderLoop(function () { scene.render(); });
    new ResizeObserver(function () { engine.resize(); }).observe(canvas);
    window.addEventListener('resize', function () { engine.resize(); });
}

init().catch(reportError);
