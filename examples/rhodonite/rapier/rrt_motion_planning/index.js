import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    DEG, FixedStepLoop, GRAVITY, RAPIER_URL, RAPIER_VERSION, RHODONITE_VERSION,
    createApp, createFixed, createHinge, createMaterial, createMesh, createStage,
    disposeEntities, loadRapier, mirrorAxis, mirrorPoint, mirrorRotation,
    quaternionInverse, quaternionMultiply, refreshEntities, render, rotateVector,
    setEntityPose
} from '../rhodonite-rapier-common.js?v=20261211a';

const TIME_STEP = 1 / 240;
const JOINT_SPECS = ArmModel.joints;
// Joint servo: velocity command = command rate + gain * angle error, executed
// by the torque-limited velocity motor of the Rapier joint.
const JOINT_GAIN = 6;
const JOINT_MAX_SPEED = 2.5;
// The velocity motor of a Rapier joint (force-based) is a damper with a
// torque limit: it pulls the joint toward its velocity with this many N m per
// rad/s, until the torque limit is reached.
const MOTOR_DAMPING = 1e5;
// Under load the motor falls short of its velocity: with gravity alone the
// shoulder stood 0.54 deg below its command, the elbow 0.13 deg and the wrist
// pitch 0.25 deg. Ten times the torque limit changed nothing, the damping
// little (0.69 deg at 2e3, 0.54 deg at 1e5 and at 1e7), and more solver
// iterations made it smaller (4.4 deg with 4 x 1, 0.13 deg with 50 x 4).
// What a motor fell short by is therefore added up and asked for in
// addition: how fast the make-up follows the shortfall (1/s), and its
// largest value (rad/s).
const MAKE_UP_RATE = 20;
const MAKE_UP_LIMIT = 0.5;
// Substeps and inner iterations of the Rapier solver, as in the Robot Arm
// (6 DOF) sample.
const SOLVER_ITERATIONS = 20;
const INTERNAL_PGS_ITERATIONS = 2;
// Acceleration limit of a joint as a multiple of its speed per second.
const JOINT_ACCELERATION = 2.5;
// The planner works while the physics runs: this many turns of the planner,
// and this many tries of the shortening, in a tick of 1/240 s.
const PLAN_TURNS_PER_TICK = 8;
const SHORTCUTS_PER_TICK = 2;
// The arm has arrived when every joint is this close to the end of its path
// (deg), and it has left its path when a joint is farther than OFF_PATH from
// its command for OFF_SECONDS.
const ARRIVED_DEGREES = 0.5;
const OFF_PATH = { degrees: 6, seconds: 0.3 };
// Collision groups: one bit for each group of bodies of the arm, and one for
// what stands around it.
const OBSTACLE_GROUP = 64;
// How far around a body the distance to the obstacles is asked of Rapier (m).
const PROXIMITY_RANGE = 1.0;
const PROXIMITY_TICKS = 4;
// Nearer than this, two bodies touch (m).
const TOUCH_DISTANCE = 0.001;
// A round body is a prism of this many sides, as in the Babylon.js sample.
const ROUND_SIDES = 16;
// A wireframe is drawn this much outside its shape (m), as in the shared module.
const WIREFRAME_MARGIN = 0.001;
// The lines of a tree are kept in meshes of this many lines each.
const TREE_CHUNK = 4096;
const DEMO_START_SECONDS = 0.5;
const DEMO_PAUSE_SECONDS = 3;
const COLORS = { startTree: '#2563eb', goalTree: '#ea580c', raw: '#475569', path: '#16a34a' };
const SCENARIOS = [
    { key: 'wall', name: 'Over a wall',
        label: 'Stage 1: a wall. Two trees grow from the start and from the goal until they meet. The path is shortened, and the arm follows it.' },
    { key: 'window', name: 'Through a window',
        label: 'Stage 2: a window. The hand has to go through an opening of 1.0 m by 0.9 m, which takes thousands of turns.' },
    { key: 'shelf', name: 'Into a shelf',
        label: 'Stage 3: a shelf. The goal lies under a board, and the hand has to come in from the front.' },
    { key: 'no-planner', name: 'No planner',
        label: 'Stage 4: no planner. Every joint goes straight to its goal angle, and the arm hits the wall.' },
    { key: 'no-way', name: 'No way',
        label: 'Stage 5: no way. The window is too small for the hand. The planner gives up after 6000 turns.' }
];
const IDENTITY = { x: 0, y: 0, z: 0, w: 1 };

const canvas = document.getElementById('c');
const staticEntities = [];
let sceneEntities = [];
let app;
let stage;
let materials;
let world;
let eventQueue;
let contacts;
let loop;
let arm;
let obstacles;
let task;
let model;
let planner;
let shortcut;
let law;
let pathSeconds = 0;
let scenario = 'wall';
let seed = 1;
let margin = PlanningWorld.planning.margin;
let autoDemo = true;
let paused = false;
let shapesVisible = true;
let treeVisible = true;
let physicsTicks = 0;
let demoWait = 0;
let resetPending = false;
// Runs of the Auto Demo that ended well and badly, since the last Reset.
let runs = { done: 0, failed: 0 };
let bumper;
let offSeconds = 0;
let stats;
let display;
let manualMode = false;
let stopped = false;
let lastFrameTime = 0;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    stopped = true;
    loop?.stop();
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

// Vectors and rotations of the Babylon.js sample, in its left-handed frame.
// mirrorPoint and mirrorRotation take them to Rhodonite and Rapier and back.
function vector(point) {
    return { x: point[0], y: point[1], z: point[2] };
}

function add(a, b) {
    return { x: a.x + b.x, y: a.y + b.y, z: a.z + b.z };
}

function distance(a, b) {
    return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

function asArray(v) {
    return [v.x, v.y, v.z];
}

function rotate(v, q) {
    return rotateVector(v, q);
}

// A rotation of the arm model, nine numbers row by row, as a quaternion, as
// Quaternion.FromRotationMatrix of Babylon.js makes it.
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

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

// What stands around the arm in the current scenario, and where it starts
// and is to go (the world() of the Babylon.js sample).
function planningWorld() {
    return PlanningWorld.scenarios[scenario];
}

function packGroups(membership, filter) {
    return ((membership & 0xffff) << 16) | (filter & 0xffff);
}

// The corners of a prism along Y, as the Babylon.js sample makes a round
// body: a convex hull of a cylinder of 16 sides, with a corner on +X.
function prismPoints(radius, height, sides) {
    const values = [];
    for (let k = 0; k < sides; k++) {
        const angle = 2 * Math.PI * k / sides;
        for (const y of [-height / 2, height / 2]) {
            values.push(radius * Math.cos(angle), y, radius * Math.sin(angle));
        }
    }
    return new Float32Array(values);
}

// A mesh of lines: pairs of points in the frame of Rhodonite.
function linesMesh(values, material) {
    const primitive = Rn.Primitive.createPrimitive(app.engine, {
        attributes: [values],
        attributeSemantics: [Rn.VertexAttribute.Position.XYZ],
        primitiveMode: Rn.PrimitiveMode.Lines,
        material: material
    });
    return { entity: Rn.MeshHelper.createShape(app.engine, primitive), primitive: primitive };
}

// The wireframe of a prism shape: its rims, its edges and spokes to the
// middle of its ends, like the cylinders of the shared module.
function prismWireframe(radius, height, sides) {
    const r = radius + WIREFRAME_MARGIN;
    const h = height / 2 + WIREFRAME_MARGIN;
    const values = [];
    const corner = function (k, y) {
        const angle = 2 * Math.PI * k / sides;
        return [r * Math.cos(angle), y, r * Math.sin(angle)];
    };
    for (let k = 0; k < sides; k++) {
        for (const y of [-h, h]) {
            values.push(...corner(k, y), ...corner(k + 1, y));
            values.push(0, y, 0, ...corner(k, y));
        }
        values.push(...corner(k, -h), ...corner(k, h));
    }
    return linesMesh(new Float32Array(values), materials.shape).entity;
}

function addEntity(entity) {
    sceneEntities.push(entity);
    refreshEntities(app, staticEntities.concat(sceneEntities));
    return entity;
}

function setVisible(entity, visible) {
    entity.getSceneGraph().isVisible = visible;
}

function bodyMaterial(hex) {
    if (!materials.bodies[hex]) {
        materials.bodies[hex] = createMaterial(app.engine, hex);
    }
    return materials.bodies[hex];
}

function createMaterials() {
    materials = {
        bodies: {},
        floor: createMaterial(app.engine, '#8c96a3', { shadow: true }),
        wall: createMaterial(app.engine, '#7b8aa0'),
        shelf: createMaterial(app.engine, '#b0854a'),
        shape: createMaterial(app.engine, '#ff2bd6', { wireframe: true }),
        grid: createMaterial(app.engine, '#a3b1c2', { lighting: false }),
        startTree: createMaterial(app.engine, COLORS.startTree, { lighting: false }),
        goalTree: createMaterial(app.engine, COLORS.goalTree, { lighting: false }),
        raw: createMaterial(app.engine, COLORS.raw, { lighting: false }),
        path: createMaterial(app.engine, COLORS.path, { lighting: false })
    };
}

// The grid of 1 m on the floor, as in the Babylon.js sample.
function createStaticScene() {
    const values = [];
    for (let i = -6; i <= 6; i++) {
        values.push(i, 0.002, -6, i, 0.002, 6);
        values.push(-6, 0.002, i, 6, 0.002, i);
    }
    staticEntities.push(linesMesh(new Float32Array(values), materials.grid).entity);
}

// The arm at the joint angles `angles`: a Rapier body for every body of the
// arm model, joined by six revolute joints with velocity motors. The gripper
// is closed, and its fingers are fixed to the palm.
function createArm(angles) {
    const boxes = ArmModel.boxes(angles);
    const frames = ArmModel.forward(angles).frames;
    const own = new Map();
    const bodies = ArmModel.bodies.map(function (body, index) {
        const size = body.size;
        const position = vector(boxes[index].center);
        const rotation = toQuaternion(boxes[index].rotation);
        const where = mirrorPoint(position);
        const description = body.mass > 0 ? RAPIER.RigidBodyDesc.dynamic() : RAPIER.RigidBodyDesc.fixed();
        description.setTranslation(where.x, where.y, where.z);
        description.setRotation(mirrorRotation(rotation));
        if (body.mass > 0) {
            description.setLinearDamping(0.06);
            description.setAngularDamping(0.18);
            description.setCanSleep(false);
        }
        const rigidBody = world.createRigidBody(description);
        // A round body is a convex hull of a prism, as in the Babylon.js sample.
        const points = body.round ? prismPoints(size[0] / 2, size[1], ROUND_SIDES) : null;
        const colliderDescription = body.round
            ? RAPIER.ColliderDesc.convexHull(points)
            : RAPIER.ColliderDesc.cuboid(size[0] / 2, size[1] / 2, size[2] / 2);
        colliderDescription.setFriction(0.6).setRestitution(0);
        // A body touches the obstacles and the bodies of the arm that the
        // model lists for its group.
        colliderDescription.setCollisionGroups(packGroups(1 << body.group,
            OBSTACLE_GROUP | ArmModel.touches[body.group].reduce(function (mask, group) {
                return mask | 1 << group;
            }, 0)));
        if (body.mass > 0) {
            const x = size[0] * size[0];
            const y = size[1] * size[1];
            const z = size[2] * size[2];
            // The moments of inertia of the Babylon.js sample, which gives
            // them to Havok for a mass of 1. A reflection keeps them.
            const inertia = body.round
                ? { x: (3 * x / 4 + y) / 12, y: x / 8, z: (3 * x / 4 + y) / 12 }
                : { x: (y + z) / 12, y: (x + z) / 12, z: (x + y) / 12 };
            colliderDescription.setMassProperties(body.mass, { x: 0, y: 0, z: 0 },
                { x: inertia.x * body.mass, y: inertia.y * body.mass, z: inertia.z * body.mass }, IDENTITY);
            // The base stands on the floor; Havok reported nothing between
            // its static base and the static floor.
            colliderDescription.setActiveEvents(RAPIER.ActiveEvents.COLLISION_EVENTS);
        }
        const collider = world.createCollider(colliderDescription, rigidBody);
        const mesh = addEntity(createMesh(app.engine, body.round
            ? { type: 'cylinder', radius: size[0] / 2, height: size[1], radialSegments: 48, material: bodyMaterial(body.color) }
            : { type: 'box', size: vector(size), material: bodyMaterial(body.color) }));
        const overlay = addEntity(body.round
            ? prismWireframe(size[0] / 2, size[1], ROUND_SIDES)
            : createMesh(app.engine, { type: 'box', size: vector(size), material: materials.shape }));
        const record = {
            name: body.name, group: body.group, round: Boolean(body.round), size: size.slice(),
            body: rigidBody, collider: collider, mesh: mesh, overlay: overlay,
            // The same shape again, to ask Rapier how far the body is from
            // the obstacles.
            probe: body.round ? new RAPIER.ConvexPolyhedron(points, null)
                : new RAPIER.Cuboid(size[0] / 2, size[1] / 2, size[2] / 2),
            points: points,
            // The pose as the Babylon.js sample has it, in its left-handed frame.
            get position() { return mirrorPoint(rigidBody.translation()); },
            get rotation() { return mirrorRotation(rigidBody.rotation()); }
        };
        own.set(collider.handle, record);
        return record;
    });
    const byName = function (name) {
        return bodies.find(function (body) { return body.name === name; });
    };
    const constraints = [];
    const chain = ['base', 'rotating-base', 'upper-arm', 'forearm', 'wrist-yaw-link', 'wrist-pitch-link',
        'wrist-roll-link'].map(byName);
    const joints = JOINT_SPECS.map(function (spec, index) {
        const parent = chain[index];
        const child = chain[index + 1];
        // The axis of the joint is Y or Z of the parent body.
        const axis = spec.axis === 'y' ? { x: 0, y: 1, z: 0 } : { x: 0, y: 0, z: 1 };
        const hinge = createHinge(world, {
            bodyA: parent.body, bodyB: child.body,
            position: mirrorPoint(vector(frames[index].position)),
            axis: mirrorAxis(rotate(axis, parent.rotation)),
            limitMin: spec.min, limitMax: spec.max
        });
        hinge.joint.setMotorMaxForce(spec.torque);
        hinge.joint.configureMotorVelocity(0, MOTOR_DAMPING);
        constraints.push(hinge.joint);
        return { spec: spec, joint: hinge.joint, parent: parent, child: child, axis: axis,
            command: angles[index], commandRate: 0,
            // The make-up of the motor: what it was asked for in the last
            // step, the angle before that step, and the velocity added.
            asked: 0, before: angles[index], makeUp: 0 };
    });
    const lock = function (parentName, childName) {
        const parent = byName(parentName);
        const child = byName(childName);
        constraints.push(createFixed(world, {
            bodyA: parent.body, bodyB: child.body, position: child.body.translation(),
            rotationA: IDENTITY,
            rotationB: quaternionMultiply(quaternionInverse(child.body.rotation()), parent.body.rotation())
        }));
    };
    lock('wrist-roll-link', 'tool-flange');
    lock('tool-flange', 'gripper-palm');
    lock('gripper-palm', 'finger-left');
    lock('gripper-palm', 'finger-right');
    return { bodies: bodies, joints: joints, constraints: constraints, own: own, tool: byName('tool-flange') };
}

// What stands around the arm: a fixed Rapier body for every obstacle.
function createObstacles() {
    const list = [];
    const names = new Map();
    for (const obstacle of planningWorld().obstacles) {
        const kind = obstacle.name.split('-')[0];
        const center = mirrorPoint(vector(obstacle.center));
        const body = world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(center.x, center.y, center.z));
        const collider = world.createCollider(RAPIER.ColliderDesc.cuboid(
            obstacle.size[0] / 2, obstacle.size[1] / 2, obstacle.size[2] / 2)
            .setFriction(0.8).setRestitution(0)
            .setCollisionGroups(packGroups(OBSTACLE_GROUP, 0xffff)), body);
        const mesh = addEntity(createMesh(app.engine, {
            type: 'box', size: vector(obstacle.size), position: center, material: materials[kind]
        }));
        const overlay = addEntity(createMesh(app.engine, {
            type: 'box', size: vector(obstacle.size), position: center, material: materials.shape
        }));
        names.set(collider.handle, 'the ' + kind);
        list.push({ name: obstacle.name, body: body, collider: collider, mesh: mesh, overlay: overlay });
    }
    return { list: list, names: names };
}

function freshStats() {
    return {
        planner: { turns: 0, nodes: 0, checks: 0, milliseconds: 0 },
        raw: null, short: null, seconds: 0,
        clearance: { distance: Infinity, body: '', obstacle: '' },
        jointError: 0, toolError: 0, goalError: null
    };
}

function createScene() {
    world = new RAPIER.World({ x: 0, y: GRAVITY, z: 0 });
    world.timestep = TIME_STEP;
    world.integrationParameters.numSolverIterations = SOLVER_ITERATIONS;
    world.integrationParameters.numInternalPgsIterations = INTERNAL_PGS_ITERATIONS;
    eventQueue = new RAPIER.EventQueue(true);
    contacts = new Map();
    sceneEntities = [];

    bumper = { name: '', body: '', tick: -100000, count: 0, events: 0, early: 0, earliest: 0, hint: null };
    stats = freshStats();
    planner = null;
    shortcut = null;
    law = null;
    pathSeconds = 0;
    offSeconds = 0;
    obstacles = null;
    model = CollisionModel.create(planningWorld().obstacles, margin);
    obstacles = createObstacles();
    arm = createArm(planningWorld().start);

    display = { trees: [[], []], drawn: [0, 0], points: [[], []], raw: null, path: null };
    for (const entry of [[planningWorld().start, materials.startTree], [planningWorld().goal, materials.goalTree]]) {
        addEntity(createMesh(app.engine, {
            type: 'sphere', radius: 0.045, widthSegments: 32, heightSegments: 16,
            position: toolPoint(entry[0]), material: entry[1]
        }));
    }
    task = new PlanningTask({ enter: enterState });
    syncVisuals();
}

function getJointAngle(joint) {
    const relative = quaternionMultiply(quaternionInverse(joint.parent.rotation), joint.child.rotation);
    const projection = relative.x * joint.axis.x + relative.y * joint.axis.y + relative.z * joint.axis.z;
    const angle = 2 * Math.atan2(projection, relative.w);
    return Math.atan2(Math.sin(angle), Math.cos(angle)) / DEG;
}

function commandAngles() {
    return arm.joints.map(function (joint) { return joint.command; });
}

function measuredAngles() {
    return arm.joints.map(getJointAngle);
}

// The tool point that Rapier has.
function physicalTool() {
    const tool = arm.tool;
    return add(tool.position, rotate({ x: 0, y: 0.08, z: 0 }, tool.rotation));
}

// How far the bodies of the arm are from the obstacles, asked of Rapier (the
// contact query of Rapier: GJK, and EPA with a negative distance for bodies
// that overlap): the nearest pair. `poses` gives a position and a rotation
// for every body, and the query is made with the probe shape of each body;
// left out, the bodies are where Rapier has them, and the query is made with
// their colliders.
function rapierClearance(poses) {
    const result = { distance: Infinity, body: '', obstacle: '' };
    arm.bodies.forEach(function (body, index) {
        if (body.group === 0) {
            return;
        }
        const position = poses ? mirrorPoint(poses[index].position) : null;
        const rotation = poses ? mirrorRotation(poses[index].rotation) : null;
        for (const obstacle of obstacles.list) {
            const hit = poses ? obstacle.collider.contactShape(body.probe, position, rotation, PROXIMITY_RANGE)
                : obstacle.collider.contactCollider(body.collider, PROXIMITY_RANGE);
            if (hit && hit.distance < result.distance) {
                result.distance = hit.distance;
                result.body = body.name;
                result.obstacle = obstacle.name;
            }
        }
    });
    return result;
}

// Where the model puts the bodies of the arm for joint angles.
function modelPoses(angles) {
    return ArmModel.boxes(angles).map(function (box) {
        return { position: vector(box.center), rotation: toQuaternion(box.rotation) };
    });
}

// The length of a path: in degrees, as the planner weighs the joints, and in
// metres of the way of the tool point.
function pathLengths(path) {
    let tool = 0;
    for (let i = 0; i + 1 < path.length; i++) {
        const a = ArmModel.forward(path[i]).tool;
        const b = ArmModel.forward(path[i + 1]).tool;
        tool += Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    }
    return { points: path.length, degrees: PathProcessing.length(path, PlanningWorld.planning.weights), meters: tool };
}

// The curve that the arm follows for a path, and its time law. The curve
// rounds the corners of the path, so it is checked again; where it is not
// free, the path is cut into shorter segments, which the curve follows more
// closely.
function prepareMove(path) {
    const settings = PlanningWorld.planning;
    const samples = Math.max(200, Math.ceil(PathProcessing.length(path, settings.weights) / (settings.resolution / 2)));
    let control = PathProcessing.resample(path, settings.weights, settings.longestSegment);
    let curve = PathProcessing.spline(control, samples);
    for (let attempt = 0; attempt < 5 && !planningWorld().straight && !PathProcessing.free(curve, model.collides); attempt++) {
        control = PathProcessing.resample(control, settings.weights, settings.longestSegment / Math.pow(2, attempt + 1));
        curve = PathProcessing.spline(control, samples);
    }
    stats.curve = pathLengths(curve);
    law = PathProcessing.timeLaw(curve,
        JOINT_SPECS.map(function (spec) { return spec.speed; }),
        JOINT_SPECS.map(function (spec) { return spec.speed * JOINT_ACCELERATION; }));
    stats.seconds = law.duration;
    pathSeconds = 0;
    drawPath(curve);
}

// The task has entered a state.
function enterState(state) {
    const settings = PlanningWorld.planning;
    if (state === 'PLAN') {
        model.checks = 0;
        planner = RrtPlanner.create({
            start: planningWorld().start, goal: planningWorld().goal,
            limits: JOINT_SPECS, weights: settings.weights, step: settings.step, resolution: settings.resolution,
            collides: model.collides, random: RrtPlanner.random(seed), maxIterations: planningWorld().maxIterations
        });
    } else if (state === 'SHORTEN') {
        stats.raw = pathLengths(planner.path);
        drawRaw(planner.path);
        shortcut = PathProcessing.shortcutter(planner.path, settings.weights, planner.edgeFree,
            RrtPlanner.random(seed + 1000));
    } else if (state === 'MOVE') {
        if (task.straight) {
            prepareMove([planningWorld().start, planningWorld().goal]);
        } else {
            stats.short = pathLengths(shortcut.path);
            stats.short.taken = shortcut.taken;
            prepareMove(shortcut.path);
        }
    } else if (state === 'DONE' || state === 'FAILED') {
        if (state === 'DONE') {
            const goal = vector(ArmModel.forward(planningWorld().goal).tool);
            stats.goalError = distance(physicalTool(), goal);
        }
        if (autoDemo) {
            runs[state === 'DONE' ? 'done' : 'failed']++;
        }
    }
}

// The tool point of the arm for joint angles, in the frame of Rhodonite.
function toolPoint(q) {
    return mirrorPoint(vector(ArmModel.forward(q).tool));
}

// A mesh for TREE_CHUNK lines of a tree. Its lines start at the root of the
// tree and have no length until the tree grows into them.
function addTreeChunk(index, root) {
    const values = new Float32Array(TREE_CHUNK * 6);
    for (let i = 0; i < TREE_CHUNK * 2; i++) {
        values[i * 3] = root.x;
        values[i * 3 + 1] = root.y;
        values[i * 3 + 2] = root.z;
    }
    const mesh = linesMesh(values, index === 0 ? materials.startTree : materials.goalTree);
    setVisible(mesh.entity, treeVisible);
    addEntity(mesh.entity);
    display.trees[index].push({ entity: mesh.entity, accessor: mesh.primitive.attributeAccessors[0] });
}

// The trees, drawn by the way of the tool point from node to node. A tree
// only grows, so only its new lines are written.
function drawTrees() {
    if (!planner) {
        return;
    }
    planner.trees.forEach(function (tree, index) {
        if (display.drawn[index] === tree.length) {
            return;
        }
        const points = display.points[index];
        for (let i = points.length; i < tree.length; i++) {
            points.push(toolPoint(tree[i].q));
        }
        for (let i = Math.max(1, display.drawn[index]); i < tree.length; i++) {
            const line = i - 1;
            const chunk = Math.floor(line / TREE_CHUNK);
            while (display.trees[index].length <= chunk) {
                addTreeChunk(index, points[0]);
            }
            const accessor = display.trees[index][chunk].accessor;
            const slot = line % TREE_CHUNK;
            const a = points[tree[i].parent];
            const b = points[i];
            accessor.setVec3(2 * slot, a.x, a.y, a.z, {});
            accessor.setVec3(2 * slot + 1, b.x, b.y, b.z, {});
        }
        display.drawn[index] = tree.length;
    });
}

function toolLine(path) {
    return path.map(toolPoint);
}

function drawRaw(path) {
    const points = toolLine(path);
    const values = new Float32Array(Math.max(1, points.length - 1) * 6);
    for (let i = 0; i + 1 < points.length; i++) {
        values.set([points[i].x, points[i].y, points[i].z, points[i + 1].x, points[i + 1].y, points[i + 1].z], i * 6);
    }
    display.raw = linesMesh(values, materials.raw).entity;
    setVisible(display.raw, treeVisible);
    addEntity(display.raw);
}

// A tube of 8 sides and a radius of 12 mm along points, as CreateTube of
// Babylon.js makes it. The rings are turned along the line by parallel
// transport, and the triangles face outward.
function tubeMesh(points, radius, sides, material) {
    const n = points.length;
    const positions = new Float32Array(n * sides * 3);
    const normals = new Float32Array(n * sides * 3);
    let normal = null;
    for (let i = 0; i < n; i++) {
        const before = points[Math.max(0, i - 1)];
        const after = points[Math.min(n - 1, i + 1)];
        let t = { x: after.x - before.x, y: after.y - before.y, z: after.z - before.z };
        const tLength = Math.hypot(t.x, t.y, t.z);
        t = { x: t.x / tLength, y: t.y / tLength, z: t.z / tLength };
        if (!normal) {
            normal = Math.abs(t.y) < 0.9 ? { x: 0, y: 1, z: 0 } : { x: 1, y: 0, z: 0 };
        }
        const along = normal.x * t.x + normal.y * t.y + normal.z * t.z;
        normal = { x: normal.x - along * t.x, y: normal.y - along * t.y, z: normal.z - along * t.z };
        const nLength = Math.hypot(normal.x, normal.y, normal.z);
        normal = { x: normal.x / nLength, y: normal.y / nLength, z: normal.z / nLength };
        const binormal = {
            x: t.y * normal.z - t.z * normal.y,
            y: t.z * normal.x - t.x * normal.z,
            z: t.x * normal.y - t.y * normal.x
        };
        for (let k = 0; k < sides; k++) {
            const angle = 2 * Math.PI * k / sides;
            const c = Math.cos(angle);
            const s = Math.sin(angle);
            const d = { x: normal.x * c + binormal.x * s, y: normal.y * c + binormal.y * s, z: normal.z * c + binormal.z * s };
            const at = (i * sides + k) * 3;
            positions[at] = points[i].x + d.x * radius;
            positions[at + 1] = points[i].y + d.y * radius;
            positions[at + 2] = points[i].z + d.z * radius;
            normals[at] = d.x;
            normals[at + 1] = d.y;
            normals[at + 2] = d.z;
        }
    }
    const indices = n * sides > 65535 ? new Uint32Array((n - 1) * sides * 6) : new Uint16Array((n - 1) * sides * 6);
    let at = 0;
    for (let i = 0; i + 1 < n; i++) {
        for (let k = 0; k < sides; k++) {
            const a = i * sides + k;
            const b = i * sides + (k + 1) % sides;
            const c = a + sides;
            const d = b + sides;
            indices.set([a, b, c, b, d, c], at);
            at += 6;
        }
    }
    const primitive = Rn.Primitive.createPrimitive(app.engine, {
        attributes: [positions, normals],
        attributeSemantics: [Rn.VertexAttribute.Position.XYZ, Rn.VertexAttribute.Normal.XYZ],
        primitiveMode: Rn.PrimitiveMode.Triangles,
        indices: indices,
        material: material
    });
    return Rn.MeshHelper.createShape(app.engine, primitive);
}

function drawPath(curve) {
    const points = toolLine(curve).filter(function (point, index, list) {
        return index === 0 || distance(point, list[index - 1]) > 1e-4;
    });
    if (points.length < 2) {
        return;
    }
    display.path = addEntity(tubeMesh(points, 0.012, 8, materials.path));
}

// The bumper. After a collision event of Rapier the distance is asked for:
// the arm has touched an obstacle when a body is within TOUCH_DISTANCE of
// it, and itself when two of its bodies are that near in the model.
function updateBumper(measured) {
    const hint = bumper.hint;
    if (!hint || physicsTicks - hint.tick > 1) {
        return;
    }
    bumper.hint = null;
    const gap = hint.name === 'itself' ? model.gaps(measured).self : rapierClearance().distance;
    if (gap > TOUCH_DISTANCE) {
        bumper.early++;
        bumper.earliest = Math.max(bumper.earliest, gap);
        return;
    }
    if (physicsTicks - bumper.tick > 60) {
        bumper.count++;
    }
    bumper.name = hint.name;
    bumper.body = hint.body;
    bumper.tick = physicsTicks;
}

// The collision events of a step of Rapier. Rapier tells when a pair of
// colliders starts and stops to have contacts; Havok tells it in every step
// while it lasts. A pair that has contacts is therefore a hint in every step,
// as an event of Havok is. Rapier makes contacts for colliders that are up
// to its prediction distance (2 cm) apart, before they touch, so a hint is
// only a hint, and control() asks for the distance.
function readContacts() {
    eventQueue.drainCollisionEvents(function (first, second, started) {
        const key = Math.min(first, second) + ':' + Math.max(first, second);
        if (started) {
            contacts.set(key, [first, second]);
        } else {
            contacts.delete(key);
        }
    });
    for (const pair of contacts.values()) {
        for (const [a, b] of [[pair[0], pair[1]], [pair[1], pair[0]]]) {
            const body = arm.own.get(a);
            const name = body && (obstacles.names.get(b) || (arm.own.has(b) ? 'itself' : ''));
            if (name) {
                bumper.hint = { name: name, body: body.name, tick: physicsTicks };
                bumper.events++;
                break;
            }
        }
    }
}

// One step of the controller, before each step of Rapier.
function control(dt) {
    const measured = measuredAngles();
    const error = Math.max.apply(null, arm.joints.map(function (joint, index) {
        return Math.abs(joint.command - measured[index]);
    }));
    const speed = arm.bodies.reduce(function (most, body) {
        const v = body.body.linvel();
        return Math.max(most, Math.hypot(v.x, v.y, v.z));
    }, 0);
    if (autoDemo && task.state === 'IDLE' && physicsTicks * TIME_STEP >= DEMO_START_SECONDS) {
        task.start(planningWorld().straight);
    }
    // The planner and the shortening work in the ticks of the physics, so a
    // run is the same at any frame rate.
    if (task.state === 'PLAN' && planner.state === 'RUNNING') {
        const before = performance.now();
        planner.step(PLAN_TURNS_PER_TICK);
        stats.planner.milliseconds += performance.now() - before;
        stats.planner.turns = planner.iterations;
        stats.planner.nodes = planner.nodes();
        stats.planner.checks = model.checks;
    } else if (task.state === 'SHORTEN' && shortcut.attempts < PlanningWorld.planning.shortcuts) {
        const before = performance.now();
        shortcut.step(SHORTCUTS_PER_TICK);
        stats.planner.milliseconds += performance.now() - before;
    }
    updateBumper(measured);
    const previous = commandAngles();
    let arrived = false;
    if (task.state === 'MOVE') {
        pathSeconds = Math.min(law.duration, pathSeconds + dt);
        const target = law.at(pathSeconds);
        arm.joints.forEach(function (joint, index) {
            joint.command = clamp(target[index], joint.spec.min, joint.spec.max);
        });
        arrived = pathSeconds >= law.duration && error < ARRIVED_DEGREES && speed < 0.02;
        offSeconds = error > OFF_PATH.degrees ? offSeconds + dt : 0;
        stats.jointError = Math.max(stats.jointError, error);
        stats.toolError = Math.max(stats.toolError,
            distance(physicalTool(), vector(ArmModel.forward(previous).tool)));
        if (physicsTicks % PROXIMITY_TICKS === 0) {
            const clearance = rapierClearance();
            if (clearance.distance < stats.clearance.distance) {
                stats.clearance = clearance;
            }
        }
    }
    task.update(dt, {
        atRest: speed < 0.02,
        planner: planner ? planner.state : 'RUNNING',
        plannerFailure: planner ? planner.failure : '',
        shortened: Boolean(shortcut) && shortcut.attempts >= PlanningWorld.planning.shortcuts,
        arrived: arrived,
        touched: physicsTicks - bumper.tick <= 2 ? bumper.name : '',
        offPath: offSeconds > OFF_PATH.seconds
    });
    for (let index = 0; index < arm.joints.length; index++) {
        const joint = arm.joints[index];
        joint.commandRate = (joint.command - previous[index]) / dt;
        const velocity = clamp(
            joint.commandRate * DEG + JOINT_GAIN * (joint.command - measured[index]) * DEG,
            -JOINT_MAX_SPEED, JOINT_MAX_SPEED);
        // The motor of Rapier falls short of the velocity that it is asked
        // for, the more so the more it carries: what it fell short by in the
        // last step is added up, and asked for in addition.
        const reached = (measured[index] - joint.before) * DEG / dt;
        joint.makeUp = clamp(joint.makeUp + MAKE_UP_RATE * (joint.asked - reached) * dt, -MAKE_UP_LIMIT, MAKE_UP_LIMIT);
        joint.before = measured[index];
        joint.asked = velocity;
        joint.joint.configureMotorVelocity(clamp(velocity + joint.makeUp, -JOINT_MAX_SPEED, JOINT_MAX_SPEED),
            MOTOR_DAMPING);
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

// One tick: the controller, a step of Rapier and its collision events.
function stepPhysics(dt) {
    control(dt);
    world.step(eventQueue);
    readContacts();
}

function nextStage() {
    if (!resetPending) {
        return;
    }
    const index = SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    scenario = SCENARIOS[(index + 1) % SCENARIOS.length].key;
    resetSimulation(true);
}

function updateReadouts() {
    if (task.state === 'PLAN' || display.drawn[0] + display.drawn[1] === 0) {
        drawTrees();
    } else if (planner && display.drawn[0] + display.drawn[1] !== planner.nodes()) {
        drawTrees();
    }
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    const names = { IDLE: 'waiting', HOME: 'at the start', PLAN: 'planning', SHORTEN: 'shortening the path',
        MOVE: 'moving', DONE: 'done', FAILED: 'failed' };
    text('demo-stage', autoDemo ? scenarioSettings().label : 'Auto Demo is off: choose a scenario and a seed, and plan.');
    text('state', names[task.state]);
    text('result', task.state === 'FAILED' ? 'FAILED: ' + task.failure
        : task.state === 'DONE' ? 'At the goal after ' + task.seconds.toFixed(1) + ' s' : '--');
    text('counts', runs.done + ' / ' + runs.failed);
    const plan = stats.planner;
    text('plan-turns', planner ? plan.turns + ' of ' + planningWorld().maxIterations + ' at most' : '--');
    text('plan-nodes', planner ? planner.trees[0].length + ' + ' + planner.trees[1].length : '--');
    text('plan-checks', planner ? String(plan.checks) : '--');
    text('plan-time', planner ? plan.milliseconds.toFixed(0) + ' ms' : '--');
    const lengths = function (entry) {
        return entry ? entry.degrees.toFixed(0) + ' deg, ' + entry.meters.toFixed(2) + ' m' : '--';
    };
    text('path-raw', lengths(stats.raw));
    text('path-short', lengths(stats.short));
    text('path-seconds', law ? pathSeconds.toFixed(1) + ' / ' + law.duration.toFixed(1) + ' s' : '--');
    const now = rapierClearance();
    text('clearance', isFinite(now.distance) ? (now.distance * 1000).toFixed(0) + ' mm (' + now.body + ')' : 'more than 1 m');
    text('clearance-least', isFinite(stats.clearance.distance)
        ? (stats.clearance.distance * 1000).toFixed(0) + ' mm, ' + stats.clearance.body + ' to ' + stats.clearance.obstacle : '--');
    text('joint-error', stats.jointError.toFixed(2) + ' deg / ' + (stats.toolError * 1000).toFixed(1) + ' mm');
    text('bumper', bumper.count + (bumper.name ? ' (' + bumper.name + ')' : '') +
        (bumper.early ? ', ' + bumper.early + ' events without a touch' : ''));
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
    stepPhysics(TIME_STEP);
    syncVisuals();
    updateReadouts();
}

function shapeEntities() {
    return arm.bodies.map(function (body) { return body.overlay; }).concat(
        obstacles.list.map(function (entry) { return entry.overlay; }));
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const entity of shapeEntities()) {
        setVisible(entity, visible);
    }
}

function setTree(visible) {
    treeVisible = visible;
    for (const chunk of display.trees[0].concat(display.trees[1])) {
        setVisible(chunk.entity, visible);
    }
    if (display.raw) {
        setVisible(display.raw, visible);
    }
}

function setSeed(value) {
    seed = Math.max(1, Math.round(value) || 1);
}

function setMargin(value) {
    margin = value;
    model.margin = value;
}

// The meshes of the arm and their physics shapes follow the bodies of Rapier.
function syncVisuals() {
    for (const body of arm.bodies) {
        setEntityPose(body.mesh, body.body);
        setEntityPose(body.overlay, body.body);
    }
}

function draw() {
    syncVisuals();
    updateReadouts();
    render(app);
}

// A new world. The Auto Demo keeps its count of runs from stage to stage.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
    }
    app.renderPass.clearEntities();
    disposeEntities(app.engine, sceneEntities);
    eventQueue.free();
    world.free();
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
    loop.reset();
    createScene();
    // The Babylon.js sample makes a new scene, and with it a new camera.
    stage.resetCamera();
    syncControls();
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('seed').value = seed;
    document.getElementById('margin').value = margin * 1000;
    document.getElementById('margin-value').textContent = (margin * 1000).toFixed(0) + ' mm';
    document.getElementById('shapes').checked = true;
    document.getElementById('tree').checked = treeVisible;
    document.getElementById('pause').textContent = 'Pause';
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
    document.getElementById('seed').addEventListener('change', function (event) {
        setSeed(Number(event.target.value));
        event.target.value = seed;
    });
    document.getElementById('margin').addEventListener('input', function (event) {
        setMargin(Number(event.target.value) / 1000);
        document.getElementById('margin-value').textContent = (margin * 1000).toFixed(0) + ' mm';
    });
    document.getElementById('run').addEventListener('click', function () {
        if (task.state !== 'IDLE') {
            resetSimulation();
        }
        task.start(planningWorld().straight);
    });
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
    });
    document.getElementById('tree').addEventListener('change', function (event) {
        setTree(event.target.checked);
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
        seed = 1;
        margin = PlanningWorld.planning.margin;
        treeVisible = true;
        resetSimulation();
    });
    syncControls();
}

// The state and functions that tests/rhodonite-rapier/rrt_motion_planning.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    OBSTACLE_GROUP: OBSTACLE_GROUP,
    TOUCH_DISTANCE: TOUCH_DISTANCE,
    PLAN_TURNS_PER_TICK: PLAN_TURNS_PER_TICK,
    JOINT_ACCELERATION: JOINT_ACCELERATION,
    MOTOR_DAMPING: MOTOR_DAMPING,
    SOLVER_ITERATIONS: SOLVER_ITERATIONS,
    SCENARIOS: SCENARIOS,
    RHODONITE_VERSION: RHODONITE_VERSION,
    RAPIER_VERSION: RAPIER_VERSION,
    RAPIER_URL: RAPIER_URL,
    Rn: Rn,
    RAPIER: RAPIER,
    get app() { return app; },
    get world() { return world; },
    get stage() { return stage; },
    get arm() { return arm; },
    get obstacles() { return obstacles; },
    get task() { return task; },
    get model() { return model; },
    get planner() { return planner; },
    get law() { return law; },
    get stats() { return stats; },
    get bumper() { return bumper; },
    get display() { return display; },
    get pathSeconds() { return pathSeconds; },
    get physicsTicks() { return physicsTicks; },
    get paused() { return paused; },
    get physicsEnabled() { return !paused; },
    get resetPending() { return resetPending; },
    get runs() { return runs; },
    get autoDemo() { return autoDemo; },
    get shapesVisible() { return shapesVisible; },
    get treeVisible() { return treeVisible; },
    get seed() { return seed; },
    get margin() { return margin; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    planningWorld: planningWorld,
    toQuaternion: toQuaternion,
    rotate: rotate,
    vector: vector,
    asArray: asArray,
    distance: distance,
    getJointAngle: getJointAngle,
    commandAngles: commandAngles,
    measuredAngles: measuredAngles,
    physicalTool: physicalTool,
    rapierClearance: rapierClearance,
    modelPoses: modelPoses,
    stepPhysics: stepPhysics,
    setDemo: setDemo,
    setPaused: setPaused,
    stepOnce: stepOnce,
    nextStage: nextStage,
    setPhysicsShapes: setPhysicsShapes,
    setTree: setTree,
    setSeed: setSeed,
    setMargin: setMargin,
    resetSimulation: resetSimulation,
    updateReadouts: updateReadouts,
    syncVisuals: syncVisuals,
    draw: draw,
    // The physics shapes that are drawn.
    shownShapes() {
        return shapeEntities().filter(function (entity) { return entity.getSceneGraph().isVisible; }).length;
    },
    counts() {
        return {
            bodies: world.bodies.len(), colliders: world.colliders.len(), impulseJoints: world.impulseJoints.len(),
            sceneEntities: sceneEntities.length, renderEntities: staticEntities.length + sceneEntities.length,
            entities: app.engine.entityRepository.getEntitiesNumber()
        };
    },
    advanceFrame(milliseconds) {
        const wasRunning = loop.running;
        loop.start();
        if (!paused) {
            loop.advance(milliseconds / 1000);
        }
        if (!wasRunning) loop.stop();
        syncVisuals();
        updateReadouts();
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
    const renderer = new URLSearchParams(location.search).get('renderer') || 'auto';
    app = await createApp(canvas, renderer);
    // The camera of the Babylon.js sample: alpha -1.3, beta 1.1, radius 8
    // around (-0.4, 1.1, 0.4), with its field of view of 0.8 rad.
    stage = createStage(app, canvas, { alpha: -1.3, beta: 1.1, radius: 8, target: [-0.4, 1.1, 0.4],
        fov: 0.8, nearest: 2, farthest: 18 });
    createMaterials();
    createStaticScene();
    createScene();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    setupControls();
    document.getElementById('status').textContent =
        app.renderer + ' | Rhodonite ' + RHODONITE_VERSION + ' | Rapier ' + RAPIER_VERSION + ' | Physics: 240 Hz';
    document.getElementById('controls').disabled = false;
    app.engine.startRenderLoop(function (time) {
        if (stopped) {
            return;
        }
        try {
            if (lastFrameTime === 0) lastFrameTime = time;
            const delta = Math.min((time - lastFrameTime) / 1000, 0.1);
            lastFrameTime = time;
            if (!manualMode && !paused) loop.advance(delta);
            draw();
        } catch (error) {
            reportError(error);
        }
    });
}

init().catch(reportError);
