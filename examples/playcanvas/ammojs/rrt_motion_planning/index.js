import * as pc from 'playcanvas';
import {
    AMMO_URLS, FixedStepLoop, PLAYCANVAS_VERSION, alignFromY, configurePhysics, createApp,
    destroyEntity, destroyMaterial, loadAmmo, material
} from '../ammo-common.js?v=20261202b';

const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const GRAVITY = 9.81;
const JOINT_SPECS = ArmModel.joints;
// Iterations of the Bullet solver. The solver does not converge on the chain
// of the arm: the hinge motors reach less than their speed, and the arm hangs
// below its command at rest, J2 by 1.5 deg with the 20 iterations of the
// common setup, 0.23 deg with 100, 0.09 deg with 200 and 0.03 deg with 400.
// In the shelf run with 100 the tool ended 13 mm from the goal; with 200 it
// ends 5 mm from it, with 0.17 deg of joint error on the way.
const SOLVER_ITERATIONS = 200;
// Joint servo: velocity command = command rate + gain * angle error, executed
// by the torque-limited motor of the Bullet hinge.
const JOINT_GAIN = 6;
const JOINT_MAX_SPEED = 2.5;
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
// How far around a body the distance to the obstacles is asked of Ammo (m).
const PROXIMITY_RANGE = 1.0;
const PROXIMITY_TICKS = 4;
// The margin of the hulls of those queries (m): Bullet gives the exact
// distance up to two margins and 2 cm (see createQuery).
const PROBE_MARGIN = 0.5;
// Nearer than this, two bodies touch (m).
const TOUCH_DISTANCE = 0.001;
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
// The joint axes in the frame of the body before the joint. The scene mirrors
// Z against the left-handed Babylon.js sample, so a turn about -Y here is the
// turn about +Y there, and the arm takes the same pose at the same angles.
const AXES = { y: new pc.Vec3(0, -1, 0), z: new pc.Vec3(0, 0, 1) };
// The ArcRotateCamera of the Babylon.js sample: alpha and beta in rad, around
// `target`, with a vertical field of view of 0.8 rad.
const VIEW = { alpha: -1.3, beta: 1.1, radius: 8, target: [-0.4, 1.1, 0.4], fov: 0.8,
    radiusLimits: [2, 18], betaLimits: [0.01, Math.PI / 2.02] };

const canvas = document.getElementById('c');
const materials = {};
let app;
let device;
let camera;
let orbit;
let loop;
let manualMode = false;
let resizeObserver;
let physicsUsed = false;
let worldRoot;
let query;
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

// The arm model, the planner and every number of the panel keep the
// left-handed frame of the Babylon.js sample. PlayCanvas and Ammo are
// right-handed, so the scene is the Babylon.js scene mirrored in Z: a point
// (x, y, z) of the model is (x, y, -z) here.
function scenePoint(point) {
    return new pc.Vec3(point[0], point[1], -point[2]);
}

function modelPoint(vector) {
    return [vector.x, vector.y, -vector.z];
}

// A rotation of the arm model, nine numbers row by row, as a quaternion of
// the mirrored scene: M R M with M = diag(1, 1, -1).
function sceneRotation(r) {
    const m00 = r[0], m01 = r[1], m02 = -r[2];
    const m10 = r[3], m11 = r[4], m12 = -r[5];
    const m20 = -r[6], m21 = -r[7], m22 = r[8];
    const trace = m00 + m11 + m22;
    let s;
    if (trace > 0) {
        s = 0.5 / Math.sqrt(trace + 1);
        return new pc.Quat((m21 - m12) * s, (m02 - m20) * s, (m10 - m01) * s, 0.25 / s);
    }
    if (m00 > m11 && m00 > m22) {
        s = 2 * Math.sqrt(1 + m00 - m11 - m22);
        return new pc.Quat(0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s);
    }
    if (m11 > m22) {
        s = 2 * Math.sqrt(1 + m11 - m00 - m22);
        return new pc.Quat((m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s);
    }
    s = 2 * Math.sqrt(1 + m22 - m00 - m11);
    return new pc.Quat((m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s);
}

// The rotation that turns +X into `direction`: a hinge of PlayCanvas turns
// about the X axis of its entity.
function alignX(direction) {
    const unit = direction.clone().normalize();
    const axis = new pc.Vec3().cross(pc.Vec3.RIGHT, unit);
    if (axis.lengthSq() < 1e-12) {
        return new pc.Quat().setFromAxisAngle(pc.Vec3.UP, unit.x < 0 ? 180 : 0);
    }
    return new pc.Quat().setFromAxisAngle(axis.normalize(), Math.acos(clamp(unit.x, -1, 1)) / DEG);
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

// What stands around the arm in the current scenario, and where it starts
// and is to go (the world() of the Babylon.js sample).
function planningWorld() {
    return PlanningWorld.scenarios[scenario];
}

function colorMaterial(hex) {
    if (!materials[hex]) {
        materials[hex] = material(device, hex);
    }
    return materials[hex];
}

// A colour without lighting, for the trees, the path and the markers.
function unlitMaterial(hex) {
    const key = 'unlit' + hex;
    if (!materials[key]) {
        const result = new pc.StandardMaterial();
        result.diffuse = new pc.Color(0, 0, 0);
        result.specular = new pc.Color(0, 0, 0);
        const value = colorMaterial(hex).diffuse;
        result.emissive = new pc.Color(value.r, value.g, value.b);
        result.useLighting = false;
        result.cull = pc.CULLFACE_NONE;
        result.update();
        materials[key] = result;
    }
    return materials[key];
}

// The wireframe of a collision shape, for Show Physics Shapes.
function shapeOverlay(parent, name, type, scale) {
    const overlay = new pc.Entity(name);
    overlay.addComponent('render', { type: type, material: materials.shape, castShadows: false, receiveShadows: false });
    overlay.render.renderStyle = pc.RENDERSTYLE_WIREFRAME;
    overlay.setLocalScale(scale);
    overlay.enabled = shapesVisible;
    parent.addChild(overlay);
    return overlay;
}

// A convex hull for the distance queries (see createQuery): the box of a
// body, or the prism of 16 sides of a round body, as the Babylon.js sample
// has it. A collision object that is not in the world is a ghost object, as
// this build of Ammo cannot make a plain btCollisionObject.
function probeShape(size, round) {
    const shape = new Ammo.btConvexHullShape();
    const point = new Ammo.btVector3();
    const add = function (x, y, z) {
        point.setValue(x, y, z);
        shape.addPoint(point, false);
    };
    if (round) {
        for (let k = 0; k < 16; k++) {
            const angle = 2 * Math.PI * k / 16;
            for (const y of [-size[1] / 2, size[1] / 2]) {
                add(size[0] / 2 * Math.cos(angle), y, size[0] / 2 * Math.sin(angle));
            }
        }
    } else {
        for (const x of [-1, 1]) {
            for (const y of [-1, 1]) {
                for (const z of [-1, 1]) {
                    add(x * size[0] / 2, y * size[1] / 2, z * size[2] / 2);
                }
            }
        }
    }
    shape.recalcLocalAabb();
    shape.setMargin(PROBE_MARGIN);
    Ammo.destroy(point);
    const object = new Ammo.btGhostObject();
    object.setCollisionShape(shape);
    query.owned.push(object, shape);
    return object;
}

function placeProbe(object, position, rotation) {
    query.vector.setValue(position.x, position.y, position.z);
    query.quaternion.setValue(rotation.x, rotation.y, rotation.z, rotation.w);
    query.transform.setOrigin(query.vector);
    query.transform.setRotation(query.quaternion);
    object.setWorldTransform(query.transform);
}

// The distance queries of Ammo: btCollisionWorld::contactPairTest reports
// the closest points of two convex shapes, found by GJK, with a negative
// distance for shapes that overlap. This build of Bullet has no distance
// threshold for the query. Its GJK stops as soon as it has shown that the
// cores of the two shapes are farther apart than the sum of their margins and
// 2 cm, and then reports a distance that is too large, or none. So the hulls
// of the probes have a margin of PROBE_MARGIN, and the distance of their
// cores, which are the boxes and prisms of the bodies, is the distance that
// Bullet reports plus both margins. Measured with the forearm, a finger and
// the wrist yaw prism beside the wall, 0.3 to 1.0 m from it, it is right to
// 0.001 mm; with a margin of 0.26 m it was right up to 0.5 to 0.6 m only,
// and 0.05 to 0.15 m too large beyond. With two cubes of 1 m overlapping by
// 0.01, 0.1 and 0.5 m it was right too; with no margin, the overlaps came out
// as 1/sqrt(3) of what they were. Only distances up to PROXIMITY_RANGE are
// taken.
function createQuery() {
    const callback = new Ammo.ConcreteContactResultCallback();
    const result = { callback: callback, best: Infinity, owned: [], transform: new Ammo.btTransform(),
        vector: new Ammo.btVector3(), quaternion: new Ammo.btQuaternion(0, 0, 0, 1) };
    callback.addSingleResult = function (point) {
        result.best = Math.min(result.best, Ammo.wrapPointer(point, Ammo.btManifoldPoint).getDistance() + 2 * PROBE_MARGIN);
        return 0;
    };
    return result;
}

function releaseProbes() {
    for (const entry of query.owned) {
        Ammo.destroy(entry);
    }
    query.owned = [];
}

// The arm at the joint angles `angles`: a Bullet body for every body of the
// arm model, joined by six hinges with motors. The gripper is closed, and
// its fingers are fixed to the palm.
//
// A hinge counts its angle from where its bodies stand when it is made, so
// the arm is made with every joint at 0, as the angles and limits of the arm
// model count, and its bodies are then put where the joint angles `angles`
// have them, before the first step.
function createArm(angles) {
    const zero = [0, 0, 0, 0, 0, 0];
    const zeroBoxes = ArmModel.boxes(zero);
    const zeroFrames = ArmModel.forward(zero).frames;
    const boxes = ArmModel.boxes(angles);
    const constraints = [];
    const bodies = ArmModel.bodies.map(function (body, index) {
        const size = body.size;
        const entity = new pc.Entity(body.name);
        entity.setPosition(scenePoint(zeroBoxes[index].center));
        entity.setRotation(sceneRotation(zeroBoxes[index].rotation));
        worldRoot.addChild(entity);
        const mesh = new pc.Entity(body.name + '-mesh');
        mesh.addComponent('render', { type: body.round ? 'cylinder' : 'box', material: colorMaterial(body.color) });
        mesh.render.castShadows = true;
        mesh.render.receiveShadows = false;
        mesh.setLocalScale(size[0], size[1], body.round ? size[0] : size[2]);
        entity.addChild(mesh);
        entity.addComponent('collision', body.round
            ? { type: 'cylinder', radius: size[0] / 2, height: size[1], axis: 1 }
            : { type: 'box', halfExtents: new pc.Vec3(size[0] / 2, size[1] / 2, size[2] / 2) });
        entity.addComponent('rigidbody', {
            type: body.mass > 0 ? 'dynamic' : 'static', mass: body.mass, friction: 0.6, restitution: 0,
            linearDamping: 0.06, angularDamping: 0.18
        });
        // A body touches the obstacles and the bodies of the arm that the
        // model lists for its group.
        entity.rigidbody.group = 1 << body.group;
        entity.rigidbody.mask = OBSTACLE_GROUP | ArmModel.touches[body.group].reduce(function (mask, group) {
            return mask | 1 << group;
        }, 0);
        if (body.mass > 0) {
            const x = size[0] * size[0];
            const y = size[1] * size[1];
            const z = size[2] * size[2];
            // The moments of inertia of the Babylon.js sample, which gives
            // them to Havok for a mass of 1.
            const inertia = body.round
                ? [(3 * x / 4 + y) / 12, x / 8, (3 * x / 4 + y) / 12]
                : [(y + z) / 12, (x + z) / 12, (x + y) / 12];
            const moments = new Ammo.btVector3(inertia[0] * body.mass, inertia[1] * body.mass, inertia[2] * body.mass);
            entity.rigidbody.body.setMassProps(body.mass, moments);
            entity.rigidbody.body.updateInertiaTensor();
            Ammo.destroy(moments);
            entity.rigidbody.body.setActivationState(pc.BODYSTATE_DISABLE_DEACTIVATION);
        }
        const overlay = shapeOverlay(entity, body.name + '-shape', body.round ? 'cylinder' : 'box',
            new pc.Vec3(size[0], size[1], body.round ? size[0] : size[2]));
        return {
            name: body.name, group: body.group, mass: body.mass, round: Boolean(body.round), size: size,
            entity: entity, mesh: mesh, overlay: overlay,
            // The same shape again, to ask Ammo how far the body is from the
            // obstacles. The base and the turntable are not asked, as in the
            // Babylon.js sample.
            probe: body.group === 0 ? null : probeShape(size, body.round)
        };
    });
    const byName = function (name) {
        return bodies.find(function (body) { return body.name === name; });
    };
    const chain = ['base', 'rotating-base', 'upper-arm', 'forearm', 'wrist-yaw-link', 'wrist-pitch-link',
        'wrist-roll-link'].map(byName);
    const joints = JOINT_SPECS.map(function (spec, index) {
        const parent = chain[index];
        const child = chain[index + 1];
        const axis = AXES[spec.axis].clone();
        const entity = new pc.Entity(spec.name + '-hinge');
        entity.setPosition(scenePoint(zeroFrames[index].position));
        entity.setRotation(alignX(parent.entity.getRotation().transformVector(axis)));
        worldRoot.addChild(entity);
        entity.addComponent('joint', {
            type: pc.JOINTTYPE_HINGE,
            entityA: child.entity,
            entityB: parent.entity,
            enableCollision: false,
            enableLimits: true,
            limits: new pc.Vec2(spec.min, spec.max),
            motorSpeed: 0,
            maxMotorForce: spec.torque
        });
        constraints.push(entity);
        return { spec: spec, entity: entity, joint: entity.joint, parent: parent.entity, child: child.entity, axis: axis,
            command: angles[index], commandRate: 0 };
    });
    const lock = function (parentName, childName) {
        const parent = byName(parentName).entity;
        const child = byName(childName).entity;
        const entity = new pc.Entity(childName + '-fixed');
        entity.setPosition(child.getPosition());
        entity.setRotation(child.getRotation());
        worldRoot.addChild(entity);
        entity.addComponent('joint', {
            type: pc.JOINTTYPE_FIXED, entityA: child, entityB: parent, enableCollision: false
        });
        constraints.push(entity);
    };
    lock('wrist-roll-link', 'tool-flange');
    lock('tool-flange', 'gripper-palm');
    lock('gripper-palm', 'finger-left');
    lock('gripper-palm', 'finger-right');
    // The pose of the joint angles `angles`.
    bodies.forEach(function (body, index) {
        if (body.mass > 0) {
            body.entity.rigidbody.teleport(scenePoint(boxes[index].center), sceneRotation(boxes[index].rotation));
        }
    });
    return { bodies: bodies, joints: joints, constraints: constraints, tool: byName('tool-flange').entity,
        byEntity: new Map(bodies.map(function (body) { return [body.entity, body]; })) };
}

// What stands around the arm: a static Bullet body for every obstacle.
function createObstacles() {
    const colors = { floor: '#8c96a3', wall: '#7b8aa0', shelf: '#b0854a' };
    const list = [];
    const names = new Map();
    for (const obstacle of planningWorld().obstacles) {
        const kind = obstacle.name.split('-')[0];
        const size = obstacle.size;
        const entity = new pc.Entity(obstacle.name);
        entity.setPosition(scenePoint(obstacle.center));
        worldRoot.addChild(entity);
        const mesh = new pc.Entity(obstacle.name + '-mesh');
        mesh.addComponent('render', { type: 'box', material: colorMaterial(colors[kind]) });
        // Only the floor takes shadows, as in the Babylon.js sample.
        mesh.render.castShadows = kind !== 'floor';
        mesh.render.receiveShadows = kind === 'floor';
        mesh.setLocalScale(size[0], size[1], size[2]);
        entity.addChild(mesh);
        entity.addComponent('collision', { type: 'box', halfExtents: new pc.Vec3(size[0] / 2, size[1] / 2, size[2] / 2) });
        entity.addComponent('rigidbody', { type: 'static', mass: 0, friction: 0.8, restitution: 0 });
        entity.rigidbody.group = OBSTACLE_GROUP;
        entity.rigidbody.mask = 0xffff;
        const overlay = shapeOverlay(entity, obstacle.name + '-shape', 'box', new pc.Vec3(size[0], size[1], size[2]));
        const probe = probeShape(size, false);
        placeProbe(probe, entity.getPosition(), entity.getRotation());
        names.set(entity, 'the ' + kind);
        list.push({ name: obstacle.name, entity: entity, mesh: mesh, overlay: overlay, probe: probe });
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

// A world of Bullet of its own for every scene, as a new scene of the
// Babylon.js sample has a new Havok world: Bullet keeps the order in which it
// found pairs of bodies from one set of bodies to the next (see the Cube
// Solver Hand).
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
    system.dynamicsWorld.getSolverInfo().set_m_numIterations(SOLVER_ITERATIONS);
    // PlayCanvas learns the length of a step from a step, and the motors
    // that are made before the first one need it for their largest impulse.
    system.step(0);
}

function createWorld() {
    renewPhysics();
    worldRoot = new pc.Entity('rrt-world');
    app.root.addChild(worldRoot);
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

    display = { trees: [null, null], drawn: [0, 0], points: [[], []], raw: null, path: null };
    for (const entry of [['start-marker', planningWorld().start, COLORS.startTree], ['goal-marker', planningWorld().goal, COLORS.goalTree]]) {
        const marker = new pc.Entity(entry[0]);
        marker.addComponent('render', { type: 'sphere', material: unlitMaterial(entry[2]), castShadows: false, receiveShadows: false });
        marker.setLocalScale(0.09, 0.09, 0.09);
        marker.setPosition(scenePoint(ArmModel.forward(entry[1]).tool));
        worldRoot.addChild(marker);
    }
    task = new PlanningTask({ enter: enterState });
}

function disposeWorld() {
    // The joints go first: a joint of Ammo must not outlive its bodies.
    arm.constraints.forEach(destroyEntity);
    destroyEntity(worldRoot);
    releaseProbes();
}

function getJointAngle(joint) {
    const relative = joint.parent.getRotation().clone().invert().mul(joint.child.getRotation());
    const projection = relative.x * joint.axis.x + relative.y * joint.axis.y + relative.z * joint.axis.z;
    const angle = 2 * Math.atan2(projection, relative.w);
    return Math.atan2(Math.sin(angle), Math.cos(angle)) / DEG;
}

// The angle of a hinge as Bullet counts it (deg), for the tests.
function hingeAngle(joint) {
    return joint.joint.constraint.getHingeAngle() / DEG;
}

function commandAngles() {
    return arm.joints.map(function (joint) { return joint.command; });
}

function measuredAngles() {
    return arm.joints.map(getJointAngle);
}

// The tool point that Ammo has, in the frame of the model.
function physicalTool() {
    return modelPoint(arm.tool.getPosition().clone().add(arm.tool.getRotation().transformVector(new pc.Vec3(0, 0.08, 0))));
}

function distance3(a, b) {
    return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

// How far the bodies of the arm are from the obstacles, asked of Ammo: the
// nearest pair. `poses` gives a position and a rotation in the scene for
// every body; left out, the bodies are where Ammo has them.
function ammoClearance(poses) {
    const world = app.systems.rigidbody.dynamicsWorld;
    const result = { distance: Infinity, body: '', obstacle: '' };
    arm.bodies.forEach(function (body, index) {
        if (!body.probe) {
            return;
        }
        placeProbe(body.probe, poses ? poses[index].position : body.entity.getPosition(),
            poses ? poses[index].rotation : body.entity.getRotation());
        for (const target of obstacles.list) {
            query.best = Infinity;
            world.contactPairTest(body.probe, target.probe, query.callback);
            if (query.best <= PROXIMITY_RANGE && query.best < result.distance) {
                result.distance = query.best;
                result.body = body.name;
                result.obstacle = target.name;
            }
        }
    });
    return result;
}

// Where the model puts the bodies of the arm for joint angles, in the scene.
function modelPoses(angles) {
    return ArmModel.boxes(angles).map(function (box) {
        return { position: scenePoint(box.center), rotation: sceneRotation(box.rotation) };
    });
}

// The length of a path: in degrees, as the planner weighs the joints, and in
// metres of the way of the tool point.
function pathLengths(path) {
    let tool = 0;
    for (let i = 0; i + 1 < path.length; i++) {
        tool += distance3(ArmModel.forward(path[i]).tool, ArmModel.forward(path[i + 1]).tool);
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
            stats.goalError = distance3(physicalTool(), ArmModel.forward(planningWorld().goal).tool);
        }
        if (autoDemo) {
            runs[state === 'DONE' ? 'done' : 'failed']++;
        }
    }
}

// Lines through pairs of points of the scene, drawn in one colour.
function lineEntity(name, values, hex) {
    const mesh = new pc.Mesh(device);
    mesh.setPositions(values);
    mesh.update(pc.PRIMITIVE_LINES);
    const entity = new pc.Entity(name);
    entity.addComponent('render', {
        meshInstances: [new pc.MeshInstance(mesh, unlitMaterial(hex))], castShadows: false, receiveShadows: false
    });
    worldRoot.addChild(entity);
    return entity;
}

// The tool point of the arm for joint angles, in the scene.
function toolPoint(q) {
    return scenePoint(ArmModel.forward(q).tool);
}

// The trees, drawn by the way of the tool point from node to node. The tool
// point of a node is kept, since a tree only grows.
function drawTrees() {
    if (!planner) {
        return;
    }
    planner.trees.forEach(function (tree, index) {
        if (display.drawn[index] === tree.length) {
            return;
        }
        destroyEntity(display.trees[index]);
        display.trees[index] = null;
        const points = display.points[index];
        for (let i = points.length; i < tree.length; i++) {
            points.push(toolPoint(tree[i].q));
        }
        display.drawn[index] = tree.length;
        if (tree.length < 2) {
            return;
        }
        const values = new Float32Array((tree.length - 1) * 6);
        for (let i = 1; i < tree.length; i++) {
            const a = points[tree[i].parent];
            const b = points[i];
            values.set([a.x, a.y, a.z, b.x, b.y, b.z], (i - 1) * 6);
        }
        const lines = lineEntity('tree-' + index, values, index === 0 ? COLORS.startTree : COLORS.goalTree);
        lines.enabled = treeVisible;
        display.trees[index] = lines;
    });
}

function drawRaw(path) {
    const points = path.map(toolPoint);
    const values = new Float32Array(Math.max(0, points.length - 1) * 6);
    for (let i = 1; i < points.length; i++) {
        const a = points[i - 1];
        const b = points[i];
        values.set([a.x, a.y, a.z, b.x, b.y, b.z], (i - 1) * 6);
    }
    display.raw = lineEntity('raw-path', values, COLORS.raw);
    display.raw.enabled = treeVisible;
}

// A tube of `radius` with `sides` sides along points of the scene, as
// CreateTube of Babylon.js makes it: a ring of vertices at every point, turned
// along the line without twisting.
function tubeMesh(points, radius, sides) {
    const count = points.length;
    const positions = new Float32Array(count * sides * 3);
    const normals = new Float32Array(count * sides * 3);
    const indices = [];
    let normal = null;
    const tangent = new pc.Vec3();
    const binormal = new pc.Vec3();
    for (let i = 0; i < count; i++) {
        tangent.sub2(points[Math.min(i + 1, count - 1)], points[Math.max(i - 1, 0)]).normalize();
        if (!normal || Math.abs(normal.dot(tangent)) > 0.999) {
            const helper = Math.abs(tangent.y) < 0.9 ? pc.Vec3.UP : pc.Vec3.RIGHT;
            normal = new pc.Vec3().cross(tangent, helper).normalize();
        }
        normal.sub(tangent.clone().mulScalar(normal.dot(tangent))).normalize();
        binormal.cross(tangent, normal);
        for (let k = 0; k < sides; k++) {
            const angle = 2 * Math.PI * k / sides;
            const nx = normal.x * Math.cos(angle) + binormal.x * Math.sin(angle);
            const ny = normal.y * Math.cos(angle) + binormal.y * Math.sin(angle);
            const nz = normal.z * Math.cos(angle) + binormal.z * Math.sin(angle);
            const at = (i * sides + k) * 3;
            positions[at] = points[i].x + radius * nx;
            positions[at + 1] = points[i].y + radius * ny;
            positions[at + 2] = points[i].z + radius * nz;
            normals[at] = nx;
            normals[at + 1] = ny;
            normals[at + 2] = nz;
        }
        if (i > 0) {
            for (let k = 0; k < sides; k++) {
                const a = (i - 1) * sides + k;
                const b = (i - 1) * sides + (k + 1) % sides;
                indices.push(a, b, a + sides, b, b + sides, a + sides);
            }
        }
    }
    const mesh = new pc.Mesh(device);
    mesh.setPositions(positions);
    mesh.setNormals(normals);
    mesh.setIndices(count * sides > 65535 ? new Uint32Array(indices) : new Uint16Array(indices));
    mesh.update(pc.PRIMITIVE_TRIANGLES);
    return mesh;
}

function drawPath(curve) {
    const points = curve.map(toolPoint).filter(function (point, index, list) {
        return index === 0 || point.distance(list[index - 1]) > 1e-4;
    });
    if (points.length < 2) {
        return;
    }
    const entity = new pc.Entity('final-path');
    entity.addComponent('render', {
        meshInstances: [new pc.MeshInstance(tubeMesh(points, 0.012, 8), unlitMaterial(COLORS.path))],
        castShadows: false, receiveShadows: false
    });
    worldRoot.addChild(entity);
    display.path = entity;
}

// The bumper. After a contact of Bullet the distance is asked for: the arm
// has touched an obstacle when a body is within TOUCH_DISTANCE of it, and
// itself when two of its bodies are that near in the model.
function updateBumper(measured) {
    const hint = bumper.hint;
    if (!hint || physicsTicks - hint.tick > 1) {
        return;
    }
    bumper.hint = null;
    const distance = hint.name === 'itself' ? model.gaps(measured).self : ammoClearance().distance;
    if (distance > TOUCH_DISTANCE) {
        bumper.early++;
        bumper.earliest = Math.max(bumper.earliest, distance);
        return;
    }
    if (physicsTicks - bumper.tick > 60) {
        bumper.count++;
    }
    bumper.name = hint.name;
    bumper.body = hint.body;
    bumper.tick = physicsTicks;
}

// The contacts of the last step: a pair of bodies of which one is of the arm
// and the other an obstacle or a body of the arm, with a contact point in
// its manifold. Bullet keeps a point while its bodies are within 2 cm of
// each other, so a contact is only a hint, as a collision event of Havok is.
// Bullet also makes contacts between two static bodies, as PlayCanvas keeps
// every static body active: the base on the floor had one in every step.
// Havok reports nothing between them, so such a pair is left out.
function collectContacts() {
    const dispatcher = app.systems.rigidbody.dynamicsWorld.getDispatcher();
    const count = dispatcher.getNumManifolds();
    for (let i = 0; i < count; i++) {
        const manifold = dispatcher.getManifoldByIndexInternal(i);
        if (manifold.getNumContacts() === 0) {
            continue;
        }
        const a = Ammo.castObject(manifold.getBody0(), Ammo.btRigidBody).entity;
        const b = Ammo.castObject(manifold.getBody1(), Ammo.btRigidBody).entity;
        for (const pair of [[a, b], [b, a]]) {
            const body = arm.byEntity.get(pair[0]);
            if (!body || body.mass === 0 && pair[1].rigidbody.type === pc.BODYTYPE_STATIC) {
                continue;
            }
            const name = obstacles.names.get(pair[1]) || (arm.byEntity.has(pair[1]) ? 'itself' : '');
            if (name) {
                bumper.hint = { name: name, body: body.name, tick: physicsTicks };
                bumper.events++;
            }
        }
    }
}

function bodySpeed(body) {
    const velocity = body.entity.rigidbody.body.getLinearVelocity();
    return Math.hypot(velocity.x(), velocity.y(), velocity.z());
}

// One step of the controller, before each step of Bullet.
function control(dt) {
    const measured = measuredAngles();
    const error = Math.max.apply(null, arm.joints.map(function (joint, index) {
        return Math.abs(joint.command - measured[index]);
    }));
    const speed = arm.bodies.reduce(function (most, body) {
        return Math.max(most, body.mass > 0 ? bodySpeed(body) : 0);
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
        stats.toolError = Math.max(stats.toolError, distance3(physicalTool(), ArmModel.forward(previous).tool));
        if (physicsTicks % PROXIMITY_TICKS === 0) {
            const clearance = ammoClearance();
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
        // PlayCanvas takes the speed of a hinge motor in deg/s.
        joint.joint.motorSpeed = velocity / DEG;
    }
    if (autoDemo && task.done) {
        demoWait += dt;
        if (demoWait > DEMO_PAUSE_SECONDS && !resetPending) {
            // The next stage needs a new world, which is not made in the
            // middle of a step.
            resetPending = true;
            setTimeout(nextStage, 0);
        }
    }
    physicsTicks++;
}

// PlayCanvas moves an entity to the transform of the motion state of its
// body, which Bullet interpolates one fixed step behind the solved body. The
// entities take the transforms of the bodies as the step left them, as the
// Babylon.js sample measures them (see the Cartesian Robot).
const syncPosition = new pc.Vec3();
const syncRotation = new pc.Quat();
function syncBodies() {
    for (const body of arm.bodies) {
        if (body.mass === 0) {
            continue;
        }
        const transform = body.entity.rigidbody.body.getWorldTransform();
        const origin = transform.getOrigin();
        const rotation = transform.getRotation();
        syncPosition.set(origin.x(), origin.y(), origin.z());
        syncRotation.set(rotation.x(), rotation.y(), rotation.z(), rotation.w());
        body.entity.setPositionAndRotation(syncPosition, syncRotation);
    }
}

// One tick of 1/240 s: the controller, then the step of Bullet.
function physicsTick(dt) {
    control(dt);
    app.systems.rigidbody.step(dt);
    syncBodies();
    collectContacts();
}

function stepPhysics(dt) {
    if (paused) {
        return;
    }
    physicsTick(dt);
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
    if (!arm) {
        return;
    }
    if (task.state === 'PLAN' || display.drawn[0] + display.drawn[1] === 0) {
        drawTrees();
    } else if (planner && display.drawn[0] + display.drawn[1] !== planner.nodes()) {
        drawTrees();
    }
    const tool = physicalTool();
    if (!Number.isFinite(tool[0] + tool[1] + tool[2])) {
        reportError(new Error('Non-finite physics state. Reload the page to restart.'));
        return;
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
    const now = ammoClearance();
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
    app.systems.rigidbody.enabled = !paused;
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

// Advances the simulation by one physics tick while paused.
function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    physicsTick(TIME_STEP);
    updateReadouts();
}

// Every collision shape has a white wireframe of its size.
function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const entry of arm.bodies.concat(obstacles.list)) {
        entry.overlay.enabled = visible;
    }
    document.getElementById('shapes').checked = visible;
}

function setTree(visible) {
    treeVisible = visible;
    for (const entity of display.trees.concat([display.raw])) {
        if (entity) {
            entity.enabled = visible;
        }
    }
}

function setSeed(value) {
    seed = Math.max(1, Math.round(value) || 1);
}

function setMargin(value) {
    margin = value;
    model.margin = value;
}

// A new world. The Auto Demo keeps its count of runs from stage to stage.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
    }
    disposeWorld();
    physicsTicks = 0;
    paused = false;
    app.systems.rigidbody.enabled = true;
    demoWait = 0;
    resetPending = false;
    loop.reset();
    orbit.reset();
    createWorld();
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

function createMaterials() {
    materials.shape = material(device, '#ffffff', { wireframe: true });
}

// The grid, the lights and the camera stay when the world is rebuilt. The
// floor is an obstacle of the scenarios.
function setupStage() {
    app.scene.ambientLight = new pc.Color(0.62, 0.62, 0.62);
    const sun = new pc.Entity('sun');
    sun.addComponent('light', {
        type: 'directional', color: pc.Color.WHITE, intensity: 1.0,
        castShadows: true, shadowBias: 0.2, shadowDistance: 16,
        normalOffsetBias: 0.03, shadowResolution: 2048
    });
    // The light shines along (-0.3, -1, 0.5) of the Babylon.js sample; a
    // directional light of PlayCanvas shines along -Y of its entity.
    sun.setRotation(alignFromY(scenePoint([-0.3, -1, 0.5]).mulScalar(-1)));
    app.root.addChild(sun);
    camera = new pc.Entity('camera');
    camera.addComponent('camera', {
        clearColor: new pc.Color(0.97, 0.98, 0.99, 1), fov: VIEW.fov / DEG, nearClip: 0.05, farClip: 100
    });
    app.root.addChild(camera);
    // The grid of 1 m of the Babylon.js sample, 2 mm above the floor.
    const values = [];
    for (let i = -6; i <= 6; i++) {
        values.push(i, 0.002, -6, i, 0.002, 6, -6, 0.002, i, 6, 0.002, i);
    }
    const mesh = new pc.Mesh(device);
    mesh.setPositions(new Float32Array(values));
    mesh.update(pc.PRIMITIVE_LINES);
    const grid = new pc.Entity('grid-1m');
    grid.addComponent('render', {
        meshInstances: [new pc.MeshInstance(mesh, unlitMaterial('#a3b1c2'))], castShadows: false, receiveShadows: false
    });
    app.root.addChild(grid);
    orbit = setupOrbitCamera();
}

// The ArcRotateCamera of the Babylon.js sample, mirrored in Z with the scene.
// Dragging turns alpha and beta as Babylon.js does, so the view moves the
// same way.
function setupOrbitCamera() {
    let alpha = VIEW.alpha;
    let beta = VIEW.beta;
    let radius = VIEW.radius;
    let dragging = false;
    let lastX = 0;
    let lastY = 0;
    const target = VIEW.target;
    function update() {
        camera.setPosition(scenePoint([
            target[0] + radius * Math.cos(alpha) * Math.sin(beta),
            target[1] + radius * Math.cos(beta),
            target[2] + radius * Math.sin(alpha) * Math.sin(beta)]));
        camera.lookAt(scenePoint(target));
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
        alpha -= (event.clientX - lastX) * 0.006;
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

// The number of entries of a list or a set of the graphics device.
function sizeOf(collection) {
    if (!collection) {
        return 0;
    }
    return collection.size !== undefined ? collection.size : collection.length;
}

// What PlayCanvas holds: a fresh world of a scenario always has these numbers.
function counts() {
    return {
        bodies: Object.keys(app.systems.rigidbody.store).length,
        collisions: Object.keys(app.systems.collision.store).length,
        joints: Object.keys(app.systems.joint.store).length,
        renderComponents: app.root.findComponents('render').length,
        entities: app.root.find(function () { return true; }).length,
        materials: Object.keys(materials).length,
        buffers: sizeOf(device.buffers),
        probes: query.owned.length,
        overlays: arm.bodies.concat(obstacles.list).filter(function (entry) { return entry.overlay.enabled; }).length
    };
}

// The tests of this stack use the page through this object.
window.sample = {
    TIME_STEP, DEG, GRAVITY, SOLVER_ITERATIONS, OBSTACLE_GROUP, TOUCH_DISTANCE, PROXIMITY_RANGE, PROBE_MARGIN, PLAN_TURNS_PER_TICK,
    JOINT_ACCELERATION, SCENARIOS, AXES, PLAYCANVAS_VERSION, AMMO_URLS,
    get app() { return app; },
    get device() { return device; },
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
    get resetPending() { return resetPending; },
    get runs() { return runs; },
    get autoDemo() { return autoDemo; },
    get shapesVisible() { return shapesVisible; },
    get treeVisible() { return treeVisible; },
    get seed() { return seed; },
    get margin() { return margin; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    planningWorld, scenePoint, modelPoint, sceneRotation, getJointAngle, hingeAngle, commandAngles, measuredAngles,
    physicalTool, ammoClearance, modelPoses, setDemo, setPaused, stepOnce, nextStage, setPhysicsShapes, setTree,
    setSeed, setMargin, resetSimulation, updateReadouts, counts,
    // One tick of the physics, as the loop makes it.
    step() { stepPhysics(TIME_STEP); },
    // Steps the physics. `inspect` ends the run when it returns true. Returns
    // the simulated seconds.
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
    // One rendered frame of `milliseconds` for the fixed-step loop.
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
    configurePhysics(app, TIME_STEP);
    app.systems.rigidbody.gravity.set(0, -GRAVITY, 0);
    query = createQuery();
    createMaterials();
    setupStage();
    createWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    app.on('update', function (dt) {
        if (!manualMode && loop.running) {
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
        PLAYCANVAS_VERSION + ' | Ammo.js | Physics: 240 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
