import { THREE, TIME_STEP, DEG, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage,
    ShapeViewer, material, syncObject, disposeObject, objectCount, setMassProperties, bodyPose, bodyVelocity,
    pointFromLeftHanded, rotationFromLeftHanded, axisFromLeftHanded, pointToLeftHanded,
    rotationToLeftHanded } from '../physx-common.js';

const JOINT_SPECS = ArmModel.joints;
// Joint servo: velocity command = command rate + gain * angle error, executed
// by the torque-limited velocity drive of the PhysX articulation.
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
// How far around a body the distance to the obstacles is asked of PhysX (m).
const PROXIMITY_RANGE = 1.0;
const PROXIMITY_TICKS = 4;
// Nearer than this, two bodies touch (m).
const TOUCH_DISTANCE = 0.001;
// The lines of the collision shapes are drawn at this share of their colour.
const SHAPE_ALPHA = 0.3;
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
// The link of the articulation that each body of the arm hangs from.
const PARENTS = {
    'rotating-base': 'base', 'upper-arm': 'rotating-base', forearm: 'upper-arm', 'wrist-yaw-link': 'forearm',
    'wrist-pitch-link': 'wrist-yaw-link', 'wrist-roll-link': 'wrist-pitch-link', 'tool-flange': 'wrist-roll-link',
    'gripper-palm': 'tool-flange', 'finger-left': 'gripper-palm', 'finger-right': 'gripper-palm'
};
// Position and velocity iterations of the solver for the articulation.
const ARM_ITERATIONS = [4, 1];

const canvas = document.getElementById('c');
let PhysX = null;
let stage;
let world;
let viewer;
let root;
let queries;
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
let running = false;
let lastFrame = null;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    running = false;
}

function unlit(hex) {
    return new THREE.MeshBasicMaterial({ color: new THREE.Color(hex) });
}

function rotate(vector, quaternion) {
    const result = new LeftHanded.Vector3();
    vector.rotateByQuaternionToRef(quaternion, result);
    return result;
}

function toVector(point) {
    return new LeftHanded.Vector3(point[0], point[1], point[2]);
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
        return new LeftHanded.Quaternion((m32 - m23) * s, (m13 - m31) * s, (m21 - m12) * s, 0.25 / s);
    }
    if (m11 > m22 && m11 > m33) {
        s = 2 * Math.sqrt(1 + m11 - m22 - m33);
        return new LeftHanded.Quaternion(0.25 * s, (m12 + m21) / s, (m13 + m31) / s, (m32 - m23) / s);
    }
    if (m22 > m33) {
        s = 2 * Math.sqrt(1 + m22 - m11 - m33);
        return new LeftHanded.Quaternion((m12 + m21) / s, 0.25 * s, (m23 + m32) / s, (m13 - m31) / s);
    }
    s = 2 * Math.sqrt(1 + m33 - m11 - m22);
    return new LeftHanded.Quaternion((m13 + m31) / s, (m23 + m32) / s, 0.25 * s, (m21 - m12) / s);
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

// What stands around the arm in the current scenario, and where it starts
// and is to go (the world() of the Babylon.js sample).
function planningWorld() {
    return PlanningWorld.scenarios[scenario];
}

// A PxTransform of a pose in the left-handed frame; the caller destroys it.
function physxPose(position, rotation) {
    const p = pointFromLeftHanded(position);
    const q = rotationFromLeftHanded(rotation);
    const vector = new PhysX.PxVec3(p.x, p.y, p.z);
    const quaternion = new PhysX.PxQuat(q.x, q.y, q.z, q.w);
    const result = new PhysX.PxTransform(vector, quaternion);
    PhysX.destroy(vector);
    PhysX.destroy(quaternion);
    return result;
}

// The support function of a shape for the GJK distance queries of PhysX.
// It reads the geometry of the shape, and the shape keeps its convex mesh.
function shapeSupport(record) {
    const support = new PhysX.ConvexGeomSupport(record.shape.getGeometry(), 0);
    queries.owned.push(support);
    return support;
}

// The arm at the joint angles `angles`: an articulation with a link for every
// body of the arm model and six revolute joints, each driven by a velocity
// drive with the torque limit of its joint. The gripper is closed, and its
// palm, its fingers and the tool flange are fixed links.
function createArm(angles) {
    const boxes = ArmModel.boxes(angles);
    const frames = ArmModel.forward(angles).frames;
    const articulation = new Articulation(world, ARM_ITERATIONS);
    const bodies = [];
    ArmModel.bodies.forEach(function (body, index) {
        const size = body.size;
        const position = pointFromLeftHanded(toVector(boxes[index].center));
        const rotation = rotationFromLeftHanded(toQuaternion(boxes[index].rotation));
        // A body touches the obstacles and the bodies of the arm that the
        // model lists for its group. A round body is a hull of 16 sides, as
        // in the Babylon.js sample.
        const shape = Object.assign(body.round
            ? { type: 'cylinder', radius: size[0] / 2, height: size[1], segments: 16 }
            : { type: 'box', size: size.slice() }, {
            friction: 0.6,
            group: 1 << body.group,
            mask: OBSTACLE_GROUP | ArmModel.touches[body.group].reduce(function (mask, group) {
                return mask | 1 << group;
            }, 0),
            // The base stands on the floor; Havok reported nothing between
            // its static base and the static floor.
            report: body.mass > 0
        });
        const parent = PARENTS[body.name] ? bodies.find(function (entry) {
            return entry.name === PARENTS[body.name];
        }).link : null;
        const link = articulation.addLink(body.name, parent, position, rotation, null, [shape], [0.06, 0.18]);
        if (body.mass > 0) {
            const x = size[0] * size[0];
            const y = size[1] * size[1];
            const z = size[2] * size[2];
            // The moments of inertia of the Babylon.js sample, which gives
            // them to Havok for a mass of 1.
            const inertia = body.round
                ? new THREE.Vector3((3 * x / 4 + y) / 12, x / 8, (3 * x / 4 + y) / 12)
                : new THREE.Vector3((y + z) / 12, (x + z) / 12, (x + y) / 12);
            setMassProperties(link, body.mass, inertia.multiplyScalar(body.mass));
        }
        const geometry = body.round
            ? new THREE.CylinderGeometry(size[0] / 2, size[0] / 2, size[1], 48)
            : new THREE.BoxGeometry(size[0], size[1], size[2]);
        const mesh = new THREE.Mesh(geometry, material(body.color));
        mesh.castShadow = true;
        mesh.position.copy(position);
        mesh.quaternion.copy(rotation);
        root.add(mesh);
        bodies.push({
            name: body.name, group: body.group, mesh: mesh, link: link, shape: link.shapes[0],
            // The same shape again, to ask PhysX how far the body is from
            // the obstacles: a query takes the bodies in the mask of its probe.
            probe: { support: body.group === 0 ? null : shapeSupport(link.shapes[0]), mask: OBSTACLE_GROUP },
            // The pose as the Babylon.js sample has it, in its left-handed frame.
            get position() { return pointToLeftHanded(bodyPose(link).position); },
            get rotation() { return rotationToLeftHanded(bodyPose(link).rotation); }
        });
    });
    const byName = function (name) {
        return bodies.find(function (body) { return body.name === name; });
    };
    const chain = ['base', 'rotating-base', 'upper-arm', 'forearm', 'wrist-yaw-link', 'wrist-pitch-link',
        'wrist-roll-link'].map(byName);
    const joints = JOINT_SPECS.map(function (spec, index) {
        const parent = chain[index];
        const child = chain[index + 1];
        // The axis of the joint is Y or Z of the parent body.
        const axis = axisFromLeftHanded(spec.axis === 'y' ? LeftHanded.Axis.Y : LeftHanded.Axis.Z)
            .applyQuaternion(parent.link.rotation);
        const record = articulation.revolute(child.link, pointFromLeftHanded(toVector(frames[index].position)), axis,
            { min: spec.min, max: spec.max, torque: spec.torque }, angles[index]);
        return { spec: spec, record: record, parent: parent, child: child, command: angles[index], commandRate: 0 };
    });
    for (const name of ['tool-flange', 'gripper-palm', 'finger-left', 'finger-right']) {
        articulation.fixed(byName(name).link);
    }
    articulation.finish();
    // The joints of PhysX: the inbound joint of every link but the base.
    const constraints = articulation.links.slice(1).map(function (link) { return link.actor.getInboundJoint(); });

    const own = new Map(bodies.map(function (body) { return [body.link, body]; }));
    // A contact event of PhysX comes for shapes within the sum of their
    // contact offsets (2 cm each), before they touch. An event is therefore
    // only a hint, and control() asks for the distance before it calls it a
    // touch.
    world.onContact(function (a, b, events) {
        const body = own.get(a);
        if (!body || !(events.found || events.persists)) {
            return;
        }
        const name = obstacles && obstacles.names.get(b) || (own.has(b) ? 'itself' : '');
        if (name) {
            bumper.hint = { name: name, body: body.name, tick: physicsTicks };
            bumper.events++;
        }
    });
    return { articulation: articulation, bodies: bodies, joints: joints, constraints: constraints, tool: byName('tool-flange') };
}

// What stands around the arm: a static PhysX body for every obstacle.
function createObstacles() {
    const colors = { floor: '#8c96a3', wall: '#7b8aa0', shelf: '#b0854a' };
    const list = [];
    const names = new Map();
    for (const obstacle of planningWorld().obstacles) {
        const kind = obstacle.name.split('-')[0];
        const center = toVector(obstacle.center);
        const body = world.addStatic(obstacle.name, pointFromLeftHanded(center), new THREE.Quaternion(),
            [{ type: 'box', size: obstacle.size.slice(), friction: 0.8, group: OBSTACLE_GROUP, mask: 0xffff }]);
        const mesh = new THREE.Mesh(new THREE.BoxGeometry(obstacle.size[0], obstacle.size[1], obstacle.size[2]),
            material(colors[kind]));
        mesh.position.copy(pointFromLeftHanded(center));
        if (kind === 'floor') {
            // Only the floor takes shadows, as in the Babylon.js sample.
            mesh.receiveShadow = true;
        } else {
            mesh.castShadow = true;
        }
        root.add(mesh);
        names.set(body, 'the ' + kind);
        const pose = physxPose(center, LeftHanded.Quaternion.Identity());
        queries.owned.push(pose);
        list.push({ name: obstacle.name, mesh: mesh, body: body, group: OBSTACLE_GROUP,
            support: shapeSupport(body.shapes[0]), pose: pose });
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

function createWorld() {
    world = new PhysicsWorld(-9.81);
    root = new THREE.Group();
    stage.scene.add(root);
    queries = { owned: [], result: new PhysX.PxGjkQueryProximityInfoResult() };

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
    for (const entry of [[planningWorld().start, COLORS.startTree], [planningWorld().goal, COLORS.goalTree]]) {
        const marker = new THREE.Mesh(new THREE.SphereGeometry(0.045, 32, 16), unlit(entry[1]));
        marker.position.copy(pointFromLeftHanded(toVector(ArmModel.forward(entry[0]).tool)));
        root.add(marker);
    }
    task = new PlanningTask({ enter: enterState });
    viewer = new ShapeViewer(stage.scene);
    viewer.material.transparent = true;
    viewer.material.opacity = SHAPE_ALPHA;
    world.before.push(control);
}

function releaseQueries() {
    for (const entry of queries.owned) {
        PhysX.destroy(entry);
    }
    PhysX.destroy(queries.result);
    queries = null;
}

function getJointAngle(joint) {
    return Articulation.angle(joint.record);
}

function commandAngles() {
    return arm.joints.map(function (joint) { return joint.command; });
}

function measuredAngles() {
    return arm.joints.map(getJointAngle);
}

// The tool point that PhysX has.
function physicalTool() {
    const tool = arm.tool;
    return tool.position.add(rotate(new LeftHanded.Vector3(0, 0.08, 0), tool.rotation));
}

// How far the bodies of the arm are from the obstacles, asked of PhysX (GJK,
// and EPA for bodies that overlap, with a negative distance): the nearest
// pair. `poses` gives a position and a rotation for every body; left out,
// the bodies are where PhysX has them.
function physxClearance(poses) {
    const query = PhysX.PxGjkQuery.prototype;
    const hit = queries.result;
    const result = { distance: Infinity, body: '', obstacle: '' };
    arm.bodies.forEach(function (body, index) {
        if (body.group === 0) {
            return;
        }
        const pose = poses ? physxPose(poses[index].position, poses[index].rotation)
            : physxPose(body.position, body.rotation);
        for (const target of obstacles.list) {
            if ((target.group & body.probe.mask) === 0) {
                continue;
            }
            if (query.proximityInfo(body.probe.support, target.support, pose, target.pose, PROXIMITY_RANGE, 1, hit) &&
                hit.separation <= PROXIMITY_RANGE && hit.separation < result.distance) {
                result.distance = hit.separation;
                result.body = body.name;
                result.obstacle = target.name;
            }
        }
        PhysX.destroy(pose);
    });
    return result;
}

// Where the model puts the bodies of the arm for joint angles.
function modelPoses(angles) {
    return ArmModel.boxes(angles).map(function (box) {
        return { position: toVector(box.center), rotation: toQuaternion(box.rotation) };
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
            const goal = toVector(ArmModel.forward(planningWorld().goal).tool);
            stats.goalError = LeftHanded.Vector3.Distance(physicalTool(), goal);
        }
        if (autoDemo) {
            runs[state === 'DONE' ? 'done' : 'failed']++;
        }
    }
}

// The tool point of the arm for joint angles, in the frame of three.js.
function toolPoint(q) {
    return pointFromLeftHanded(toVector(ArmModel.forward(q).tool));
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
        if (display.trees[index]) {
            root.remove(display.trees[index]);
            display.trees[index].geometry.dispose();
            display.trees[index].material.dispose();
        }
        const points = display.points[index];
        for (let i = points.length; i < tree.length; i++) {
            points.push(toolPoint(tree[i].q));
        }
        display.drawn[index] = tree.length;
        if (tree.length < 2) {
            display.trees[index] = null;
            return;
        }
        const values = new Float32Array((tree.length - 1) * 6);
        for (let i = 1; i < tree.length; i++) {
            const a = points[tree[i].parent];
            const b = points[i];
            values.set([a.x, a.y, a.z, b.x, b.y, b.z], (i - 1) * 6);
        }
        const geometry = new THREE.BufferGeometry();
        geometry.setAttribute('position', new THREE.BufferAttribute(values, 3));
        const lines = new THREE.LineSegments(geometry,
            new THREE.LineBasicMaterial({ color: new THREE.Color(index === 0 ? COLORS.startTree : COLORS.goalTree) }));
        lines.visible = treeVisible;
        root.add(lines);
        display.trees[index] = lines;
    });
}

function toolLine(path) {
    return path.map(toolPoint);
}

function drawRaw(path) {
    display.raw = new THREE.Line(new THREE.BufferGeometry().setFromPoints(toolLine(path)),
        new THREE.LineBasicMaterial({ color: new THREE.Color(COLORS.raw) }));
    display.raw.visible = treeVisible;
    root.add(display.raw);
}

// A line through points, with its parameter along its length, for a tube
// that follows the points as CreateTube of Babylon.js does.
class Polyline extends THREE.Curve {
    constructor(points) {
        super();
        this.points = points;
        this.lengths = [0];
        for (let i = 1; i < points.length; i++) {
            this.lengths.push(this.lengths[i - 1] + points[i].distanceTo(points[i - 1]));
        }
    }

    getPoint(t, target) {
        const result = target || new THREE.Vector3();
        const total = this.lengths[this.lengths.length - 1];
        const at = Math.min(Math.max(t, 0), 1) * total;
        let i = 1;
        while (i < this.lengths.length - 1 && this.lengths[i] < at) {
            i++;
        }
        const span = this.lengths[i] - this.lengths[i - 1];
        return result.lerpVectors(this.points[i - 1], this.points[i], span > 0 ? (at - this.lengths[i - 1]) / span : 0);
    }
}

function drawPath(curve) {
    const points = toolLine(curve).filter(function (point, index, list) {
        return index === 0 || point.distanceTo(list[index - 1]) > 1e-4;
    });
    if (points.length < 2) {
        return;
    }
    display.path = new THREE.Mesh(new THREE.TubeGeometry(new Polyline(points), points.length - 1, 0.012, 8, false),
        unlit(COLORS.path));
    root.add(display.path);
}

// The bumper. After a contact event of PhysX the distance is asked for: the
// arm has touched an obstacle when a body is within TOUCH_DISTANCE of it,
// and itself when two of its bodies are that near in the model.
function updateBumper(measured) {
    const hint = bumper.hint;
    if (!hint || physicsTicks - hint.tick > 1) {
        return;
    }
    bumper.hint = null;
    const distance = hint.name === 'itself' ? model.gaps(measured).self : physxClearance().distance;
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

// One step of the controller, before each step of PhysX.
function control(dt) {
    const measured = measuredAngles();
    const error = Math.max.apply(null, arm.joints.map(function (joint, index) {
        return Math.abs(joint.command - measured[index]);
    }));
    const speed = arm.bodies.reduce(function (most, body) {
        return Math.max(most, bodyVelocity(body.link).length());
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
            joint.command = LeftHanded.Scalar.Clamp(target[index], joint.spec.min, joint.spec.max);
        });
        arrived = pathSeconds >= law.duration && error < ARRIVED_DEGREES && speed < 0.02;
        offSeconds = error > OFF_PATH.degrees ? offSeconds + dt : 0;
        stats.jointError = Math.max(stats.jointError, error);
        stats.toolError = Math.max(stats.toolError,
            LeftHanded.Vector3.Distance(physicalTool(), toVector(ArmModel.forward(previous).tool)));
        if (physicsTicks % PROXIMITY_TICKS === 0) {
            const clearance = physxClearance();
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
        const velocity = LeftHanded.Scalar.Clamp(
            joint.commandRate * DEG + JOINT_GAIN * (joint.command - measured[index]) * DEG,
            -JOINT_MAX_SPEED, JOINT_MAX_SPEED);
        Articulation.setVelocity(joint.record, velocity);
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
    const now = physxClearance();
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
    world.enabled = !paused;
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

// Advances the simulation by one physics tick while paused: the controller
// and one step of PhysX.
function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    world.step();
    updateReadouts();
}

function shapeBodies() {
    return arm.bodies.map(function (body) { return body.link; }).concat(
        obstacles.list.map(function (entry) { return entry.body; }));
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const body of shapeBodies()) {
        if (visible) {
            viewer.show(body);
        } else {
            viewer.hide(body);
        }
    }
}

function setTree(visible) {
    treeVisible = visible;
    for (const object of display.trees.concat([display.raw])) {
        if (object) {
            object.visible = visible;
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

function draw() {
    for (const body of arm.bodies) {
        syncObject(body.link.actor, body.mesh);
    }
    viewer.update();
    updateReadouts();
    stage.render();
}

function frame(time) {
    if (!running) {
        return;
    }
    try {
        world.advance(lastFrame === null ? 0 : time - lastFrame);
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

// A new world. The Auto Demo keeps its count of runs from stage to stage.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
    }
    viewer.dispose();
    releaseQueries();
    world.release();
    stage.scene.remove(root);
    disposeObject(root);
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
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

// The state and functions that tests/threejs-physx/rrt_motion_planning.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    OBSTACLE_GROUP: OBSTACLE_GROUP,
    TOUCH_DISTANCE: TOUCH_DISTANCE,
    PLAN_TURNS_PER_TICK: PLAN_TURNS_PER_TICK,
    JOINT_ACCELERATION: JOINT_ACCELERATION,
    SCENARIOS: SCENARIOS,
    get world() { return world; },
    get stage() { return stage; },
    get viewer() { return viewer; },
    get arm() { return arm; },
    get obstacles() { return obstacles; },
    get task() { return task; },
    get model() { return model; },
    get planner() { return planner; },
    get law() { return law; },
    get stats() { return stats; },
    get bumper() { return bumper; },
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
    planningWorld: planningWorld,
    toQuaternion: toQuaternion,
    rotate: rotate,
    getJointAngle: getJointAngle,
    commandAngles: commandAngles,
    measuredAngles: measuredAngles,
    physicalTool: physicalTool,
    physxClearance: physxClearance,
    modelPoses: modelPoses,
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
    startLoop: startLoop,
    stopLoop: stopLoop,
    advanceFrame: function (milliseconds) { world.advance(milliseconds); },
    draw: draw,
    counts: function () {
        return { shapes: shapeCount(), bodies: world.bodies.length, objects: objectCount(stage.scene),
            wireframes: viewer.entries.size };
    }
};

async function init() {
    // The camera of the Babylon.js sample: alpha -1.3, beta 1.1, radius 8
    // around (-0.4, 1.1, 0.4), mirrored.
    stage = createStage(canvas, { alpha: -1.3, beta: 1.1, radius: 8,
        target: pointFromLeftHanded(new LeftHanded.Vector3(-0.4, 1.1, 0.4)), minDistance: 2, maxDistance: 18 });
    // The floor is an obstacle of the scenarios, so the floor of the stage
    // is not drawn; the grid gets the colour of the Babylon.js sample.
    for (const child of stage.scene.children) {
        if (child.isMesh) {
            child.visible = false;
        } else if (child.isLineSegments) {
            child.material.color.set('#a3b1c2');
        }
    }
    PhysX = (await loadPhysX()).PhysX;
    const gl = stage.renderer.getContext();
    document.getElementById('status').textContent = (gl instanceof WebGL2RenderingContext ? 'WebGL 2' : 'WebGL 1') +
        ' | PhysX ' + physxVersion() + ' | Physics: 240 Hz';
    createWorld();
    setupControls();
    document.getElementById('controls').disabled = false;
    startLoop();
}

init().catch(reportError);
