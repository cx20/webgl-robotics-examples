import { THREE, TIME_STEP, DEG, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage,
    ShapeViewer, material, syncObject, disposeObject, objectCount, pointFromLeftHanded, rotationFromLeftHanded,
    axisFromLeftHanded, leftHandedView, setBodyMass, setMassProperties, bodyBottom,
    applyForce, pointToLeftHanded } from '../physx-common.js?v=20261224b';

const L = DualArmLayout;
const M = CooperativeMotion;
// The joints of both arms: the arm of the Pick and Place sample.
const JOINT_SPECS = [
    { name: 'J1', min: -150, max: 150, torque: 160, speed: 45, color: '#387ace', axis: 'y' },
    { name: 'J2', min: -80, max: 80, torque: 320, speed: 40, color: '#e89538', axis: 'z' },
    { name: 'J3', min: -135, max: 135, torque: 300, speed: 45, color: '#20a69a', axis: 'z' },
    { name: 'J4', min: -170, max: 170, torque: 60, speed: 60, color: '#7356c5', axis: 'y' },
    { name: 'J5', min: -120, max: 120, torque: 80, speed: 60, color: '#d14f7f', axis: 'z' },
    { name: 'J6', min: -170, max: 170, torque: 30, speed: 75, color: '#c77f16', axis: 'y' }
];
const GRIPPER_MIN_OPENING = 0.20;
const GRIPPER_MAX_OPENING = 0.58;
// Fastest opening change, speed of one finger, and how quickly the opening
// command follows a new target (critically damped, rad/s).
const GRIPPER_OPENING_SPEED = 0.24;
const GRIPPER_FINGER_SPEED = 0.12;
const GRIPPER_RESPONSE = 12;
const FINGER_GAIN = 10;
// Virtual spring-damper that keeps a squeezed object centred between the
// fingers, like the synchronising mechanism of a real parallel gripper.
const CENTER_STIFFNESS = 3000;
const CENTER_DAMPING = 40;
const CONTACT_HOLD_TICKS = 4;
// A thing slips while it moves between the fingers faster than this (m/s).
// The speed is smoothed with the time constant SLIP_FILTER (s).
const SLIP_SPEED = 0.02;
const SLIP_FILTER = 0.05;
// A grip counts as taken when both fingers have touched the thing for this
// long without it slipping (s), and as lost when a finger has not touched it
// for LOST_SECONDS.
const STEADY_SECONDS = 0.25;
const LOST_SECONDS = 0.2;
// A thing that has turned between the fingers by more than this (deg) is no
// longer held as it was grasped.
const TURN_LIMIT = 8;
// The bar is weighed for this long (s).
const WEIGH_SECONDS = 0.5;
// Joint servo: velocity command = command rate + gain * angle error, executed
// by the torque-limited velocity drive of the articulation joint.
const JOINT_GAIN = 6;
const JOINT_MAX_SPEED = 2.5;
// A velocity motor of Havok gives way under load; the velocity drive of PhysX
// (damping 1e7) does not. Each drive gets a finite damping instead: its torque
// grows with the velocity error and reaches the torque limit of the joint at
// this error (rad/s). A steady load T then holds the joint T / (6 * damping)
// rad off its command. The shoulder and elbow (J2, J3) hold the arm up and
// give least; the base and the wrist give more, which lets both grippers
// slide alike when they are pulled apart. Calibrated on the Havok sample: the
// tool of arm B sits 8 mm off its command at rest (Havok 8.9 mm), and each
// arm gives 18 mm when the grippers are pulled 60 mm apart (Havok 15 mm).
const JOINT_GIVE_SPEED = [0.2, 0.08, 0.08, 0.2, 0.2, 0.2];
const LINEAR_ACCELERATION = 1.0;
const ANGULAR_SPEED = 60;
const MOVE_MIN_SECONDS = 0.4;
// A tool has arrived when it is this close to its command and this slow.
const ARRIVED = { distance: 0.025, speed: 0.02 };
// IK settings for following a tool path from the previous command.
const TRACKING_IK = {
    maxIterations: 12,
    damping: 0.05,
    maxStepDegrees: 5,
    positionTolerance: 0.00002,
    orientationTolerance: 0.002 * DEG,
    multiStart: false
};
const START_IK = {
    maxIterations: 200,
    damping: 0.05,
    maxStepDegrees: 10,
    positionTolerance: 0.00001,
    orientationTolerance: 0.001 * DEG,
    multiStart: false
};
const GROUP = { world: 1, armA: 2, armB: 4, fingersA: 8, fingersB: 16, object: 32 };
// The lines of the collision shapes are drawn at this share of their colour.
const SHAPE_ALPHA = 0.3;
const DEMO_START_SECONDS = 1;
const DEMO_PAUSE_SECONDS = 3;
// The arrow of a push is this long for every newton (m), and never shorter
// than `least` (m).
const ARROW = { scale: 0.02, least: 0.18, head: 0.1 };
const GRAVITY = -9.81;
// Contact offset (m) of the arms, the fingers and the things they handle: a
// touch is reported within the sum of two offsets (2 cm each by default).
const CONTACT_OFFSET = 0.002;
// Position and velocity iterations of the solver for the baton and the bar.
// PhysX solves touching bodies with the largest count among them, so a held
// thing and the two arms are solved with these.
const OBJECT_ITERATIONS = [32, 8];
const SCENARIOS = [
    { key: 'handover', name: 'Handover', lag: 0,
        label: 'Stage 1: handover. Arm A gives the baton to arm B in the air.' },
    { key: 'carry', name: 'Carry together', lag: 0,
        label: 'Stage 2: carry together. Both arms lift, carry, turn and tilt the bar.' },
    { key: 'one-arm', name: 'One arm alone', lag: 0,
        label: 'Stage 3: one arm alone. Arm A lifts one end, and the bar turns in its grip.' },
    { key: 'out-of-sync', name: 'Out of sync', lag: 0.3,
        label: 'Stage 4: out of sync. Arm B follows the plan 0.3 s late.' },
    { key: 'pull-apart', name: 'Pull apart', lag: 0,
        label: 'Stage 5: pull apart. The grippers are asked to be 60 mm farther apart than their grasps.' },
    { key: 'pull-yield', name: 'Pull apart, giving way', lag: 0,
        label: 'Stage 6: pull apart, giving way. The hands feel the pull and give way to it.' },
    { key: 'late-yield', name: 'Out of sync, giving way', lag: 0.3,
        label: 'Stage 7: out of sync, giving way. Arm B is 0.3 s late, and the hands give way to each other.' },
    { key: 'push', name: 'Push the bar', lag: 0,
        label: 'Stage 8: push the bar. The arms feel the push and give way like a spring.' },
    // Not in the Auto Demo.
    { key: 'hand', name: 'Push it yourself', lag: 0, demo: false,
        label: 'Push it yourself: the arms hold the bar for 60 s and give way to the push of the sliders.' }
];

const canvas = document.getElementById('c');
let stage;
let world;
let viewer;
let group;
// Meshes that follow the bodies of PhysX.
let meshes = [];
let arms;
let objects;
let fixtures;
let task;
let scenario = 'handover';
let autoDemo = true;
let paused = false;
let shapesVisible = true;
let physicsTicks = 0;
let demoWait = 0;
let resetPending = false;
// Programs of the Auto Demo that ended well and badly, since the last Reset.
let runs = { done: 0, failed: 0 };
let gripForce = 35;
let barMass = L.bar.mass;
let lag = 0;
// Of the spring that the bar as a whole hangs on, when it gives way (N/m).
let stiffness = 200;
// The pose that the plan has for the bar, and its move to the next one.
let barPlan;
let barMotion;
let armsTouch;
let stats;
// How the arms give way to forces, the push on the bar ({ force, along }: how
// far from the middle of the bar), and the readings while the bar is weighed.
let yielding;
let push = null;
let programPush = null;
let weighing;
// The push that the sliders ask for (N).
let handPush = [0, 0, 0];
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

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

function rotate(vector, quaternion) {
    const result = new LeftHanded.Vector3();
    vector.rotateByQuaternionToRef(quaternion, result);
    return result;
}

function axisVector(axis) {
    return { x: LeftHanded.Axis.X, y: LeftHanded.Axis.Y, z: LeftHanded.Axis.Z }[axis].clone();
}

function toVector(point) {
    return new LeftHanded.Vector3(point.x, point.y, point.z);
}

function toQuaternion(rotation) {
    return new LeftHanded.Quaternion(rotation.x, rotation.y, rotation.z, rotation.w);
}

// A pose of plain numbers as a pose of the left-handed math.
function toPose(pose) {
    return { position: toVector(pose.position), rotation: toQuaternion(pose.rotation) };
}

function quaternionAngle(a, b) {
    const dot = Math.abs(LeftHanded.Quaternion.Dot(a, b));
    return 2 * Math.acos(Math.min(1, dot)) / DEG;
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

// Principal moments of inertia of a solid box or cylinder (axis Y) of mass
// `mass`, as the Babylon.js sample gives them to Havok.
function inertiaOf(shape, mass) {
    if (shape.type === 'cylinder') {
        const r = shape.radius * shape.radius;
        const h = shape.height * shape.height;
        return new THREE.Vector3(mass * (3 * r + h) / 12, mass * r / 2, mass * (3 * r + h) / 12);
    }
    const [x, y, z] = shape.size.map(function (value) { return value * value; });
    return new THREE.Vector3(mass * (y + z) / 12, mass * (x + z) / 12, mass * (x + y) / 12);
}

function addMesh(body, shape, color, visualSegments) {
    const geometry = shape.type === 'cylinder'
        ? new THREE.CylinderGeometry(shape.radius, shape.radius, shape.height, visualSegments || 32)
        : new THREE.BoxGeometry(shape.size[0], shape.size[1], shape.size[2]);
    const mesh = new THREE.Mesh(geometry, material(color));
    // Only the floor takes shadows.
    mesh.castShadow = true;
    group.add(mesh);
    meshes.push({ body: body, mesh: mesh });
    syncObject(body.actor, mesh);
    return mesh;
}

function freshGrasp() {
    return {
        state: 'OPEN', contacts: [false, false], anchor: null, last: null, smoothSlip: 0,
        slip: 0, turn: 0, maximumSlip: 0, maximumTurn: 0, steady: 0, lost: 0
    };
}

// One arm with its gripper, at the joint angles `angles` and with the fingers
// `opening` apart. `key` is 'A' or 'B'. The arm is one PhysX articulation on
// a fixed base: the six revolute joints, the tool flange and the palm fixed to
// the last link, and the two fingers on prismatic joints. Poses are worked out
// in the left-handed frame of the Babylon.js sample and mirrored for PhysX.
function createArm(key, angles, opening) {
    const offset = new LeftHanded.Vector3(L.bases[key].x, 0, L.bases[key].z);
    // The base stands turned about Y.
    const turn = LeftHanded.Quaternion.RotationAxis(LeftHanded.Axis.Y, L.bases[key].yaw * DEG);
    const fk = RobotKinematics.forward(angles);
    const rotations = fk.frames.map(function (frame) { return turn.multiply(frame.rotation); });
    const pivots = fk.frames.map(function (frame) { return rotate(frame.position, turn).add(offset); });
    const toolEnd = pivots[5].add(rotate(new LeftHanded.Vector3(0, 0.22, 0), rotations[5]));
    const other = key === 'A' ? GROUP.armB | GROUP.fingersB : GROUP.armA | GROUP.fingersA;
    const own = key === 'A' ? GROUP.armA : GROUP.armB;
    const ownFingers = key === 'A' ? GROUP.fingersA : GROUP.fingersB;
    const articulation = new Articulation(world);
    const links = [];
    const constraints = [];

    // A link touches the other arm and what the arms handle, and nothing of
    // its own arm. Every link reports its contacts, so that a touch of the two
    // arms is seen.
    function link(name, parent, shape, position, rotation, mass, color, filter) {
        Object.assign(shape, filter || { group: own, mask: other | GROUP.object | GROUP.world },
            { report: true, contactOffset: CONTACT_OFFSET });
        const body = articulation.addLink(key + '-' + name, parent, pointFromLeftHanded(position),
            rotationFromLeftHanded(rotation), null, [shape], [0.06, 0.18]);
        setMassProperties(body, mass, inertiaOf(shape, mass));
        body.arm = key;
        addMesh(body, shape, color, shape.visualSegments);
        links.push(body);
        return body;
    }
    function centeredLink(name, parent, shape, start, length, rotation, mass, color) {
        return link(name, parent, shape, start.add(rotate(new LeftHanded.Vector3(0, length / 2, 0), rotation)),
            rotation, mass, color);
    }
    function box(width, height, depth) {
        return { type: 'box', size: [width, height, depth] };
    }
    // The collision shape of a cylinder is a hull of 16 sides, as in the
    // Babylon.js sample; the mesh is rounder.
    function cylinder(diameter, height, visualSegments) {
        return { type: 'cylinder', radius: diameter / 2, height: height, segments: 16, visualSegments: visualSegments };
    }
    const base = link('base', null, box(0.85, 0.30, 0.85),
        offset.add(new LeftHanded.Vector3(0, 0.15, 0)), turn, 20, key === 'A' ? '#48576b' : '#5b4f6e');
    const turntable = link('rotating-base', base, cylinder(0.56, 0.24, 48),
        offset.add(new LeftHanded.Vector3(0, 0.42, 0)), rotations[0], 3, JOINT_SPECS[0].color);
    const upper = centeredLink('upper-arm', turntable, box(0.20, 1.20, 0.24),
        pivots[1], 1.20, rotations[1], 2.2, JOINT_SPECS[1].color);
    const fore = centeredLink('forearm', upper, box(0.16, 1.00, 0.20),
        pivots[2], 1.00, rotations[2], 1.6, JOINT_SPECS[2].color);
    const wristYaw = centeredLink('wrist-yaw-link', fore, cylinder(0.24, 0.28, 32),
        pivots[3], 0.28, rotations[3], 0.9, JOINT_SPECS[3].color);
    const wristPitch = centeredLink('wrist-pitch-link', wristYaw, box(0.22, 0.24, 0.22),
        pivots[4], 0.24, rotations[4], 0.7, JOINT_SPECS[4].color);
    const wristRoll = centeredLink('wrist-roll-link', wristPitch, cylinder(0.22, 0.22, 32),
        pivots[5], 0.22, rotations[5], 0.5, JOINT_SPECS[5].color);
    const tool = link('tool-flange', wristRoll, box(0.30, 0.16, 0.25),
        toolEnd.add(rotate(new LeftHanded.Vector3(0, 0.08, 0), rotations[5])), rotations[5], 0.3, '#65758c');
    const palmCenter = toolEnd.add(rotate(new LeftHanded.Vector3(0, 0.10, 0), rotations[5]));
    // The palm touches the other arm, and not what its own fingers hold.
    const palm = link('gripper-palm', tool, box(0.52, 0.10, 0.24), palmCenter, rotations[5], 0.3,
        key === 'A' ? '#f0b429' : '#c9a227', { group: ownFingers, mask: other });
    const fingerMaterial = world.ownMaterial(1.0);
    const fingerLinks = [-1, 1].map(function (side) {
        const shape = box(0.08, 0.24, 0.18);
        shape.material = fingerMaterial;
        return link(side < 0 ? 'finger-left' : 'finger-right', palm, shape,
            palmCenter.add(rotate(new LeftHanded.Vector3(side * opening / 2, 0.28, 0), rotations[5])),
            rotations[5], 0.15, side < 0 ? '#f2c94c' : '#41b6c4',
            { group: ownFingers, mask: other | GROUP.object | GROUP.world });
    });

    // Each joint turns about its axis in the frame of its parent link.
    const parents = [turn].concat(rotations.slice(0, 5));
    const children = [turntable, upper, fore, wristYaw, wristPitch, wristRoll];
    const joints = JOINT_SPECS.map(function (spec, index) {
        const axis = rotate(axisVector(spec.axis), parents[index]);
        const record = articulation.revolute(children[index], pointFromLeftHanded(pivots[index]),
            axisFromLeftHanded(axis), spec, angles[index]);
        Articulation.setPositionDrive(record, 0, spec.torque / JOINT_GIVE_SPEED[index]);
        constraints.push(record);
        return { spec: spec, record: record, command: angles[index], commandRate: 0 };
    });
    articulation.fixed(tool);
    constraints.push({ fixed: tool });
    articulation.fixed(palm);
    constraints.push({ fixed: palm });
    // A finger slides along the X axis of the palm; its joint position is its
    // offset from the palm centre, and its velocity drive pushes with at most
    // the grip force.
    const xAxis = pointFromLeftHanded(rotate(LeftHanded.Axis.X, rotations[5]));
    const fingers = fingerLinks.map(function (body, index) {
        const side = index === 0 ? -1 : 1;
        const limits = [side * GRIPPER_MIN_OPENING / 2, side * GRIPPER_MAX_OPENING / 2];
        const record = articulation.prismatic(body, xAxis,
            { min: Math.min(limits[0], limits[1]), max: Math.max(limits[0], limits[1]), force: gripForce },
            side * opening / 2);
        constraints.push(record);
        const finger = { side: side, body: body, mesh: leftHandedView(body), record: record,
            touch: { baton: -100000, bar: -100000 } };
        body.finger = finger;
        return finger;
    });
    articulation.finish();

    return {
        key: key, side: key === 'A' ? -1 : 1, offset: offset, turn: turn,
        articulation: articulation, joints: joints, links: links, constraints: constraints,
        toolBody: tool, palmBody: palm, tool: leftHandedView(tool), palm: leftHandedView(palm), fingers: fingers,
        bodies: new Set(links),
        opening: opening, gripperCommand: opening, gripperRate: 0, gripperCenter: 0,
        motion: null, follows: false, followDone: true, lag: 0, trackingLost: false,
        target: null, holding: false, grasp: freshGrasp(),
        lastTool: null, toolSpeed: 0, toolError: 0
    };
}

// A thing that the arms handle: a box that is a free body of PhysX.
function createObject(name, size, position, mass, color) {
    const shape = { type: 'box', size: [size.x, size.y, size.z], friction: 1.0, group: GROUP.object, mask: 0xffff,
        report: true, contactOffset: CONTACT_OFFSET };
    const body = world.addDynamic(name, pointFromLeftHanded(position), new THREE.Quaternion(), mass, [shape]);
    // With the default 4 position iterations a squeezed thing jitters in the
    // grip; with 32 it stays still, as with Havok.
    body.actor.setSolverIterationCounts(OBJECT_ITERATIONS[0], OBJECT_ITERATIONS[1]);
    addMesh(body, shape, color);
    return { name: name, body: body, mesh: leftHandedView(body), size: size, start: position.clone() };
}

function createFixture(name, size, position, color) {
    const shape = { type: 'box', size: [size.x, size.y, size.z], friction: 0.8, group: GROUP.world, mask: 0xffff };
    const body = world.addStatic(name, pointFromLeftHanded(position), new THREE.Quaternion(), [shape]);
    addMesh(body, shape, color);
    return body;
}

// The joint angles that put the tool of an arm on a pose, found from a seed
// near them.
function startAngles(key, start) {
    const p = start.pose.position;
    const seed = start.grip === 'outward' ? L.outwardSeed(key, p.x, p.y, p.z) : L.downSeed(key, p.x, p.y, p.z);
    const turn = LeftHanded.Quaternion.RotationAxis(LeftHanded.Axis.Y, L.bases[key].yaw * DEG);
    const result = InverseKinematics.solve(seed, toBaseFrame({
        offset: new LeftHanded.Vector3(L.bases[key].x, 0, L.bases[key].z), turn: turn
    }, toPose(start.pose)), JOINT_SPECS, START_IK);
    if (!result.converged) {
        throw new Error('Arm ' + key + ' cannot reach its start pose.');
    }
    return result.angles;
}

function freshStats() {
    return {
        marks: {}, bothSeconds: 0, lowestBaton: Infinity,
        barOff: { distance: 0, angle: 0 }, nearestArms: Infinity,
        toolError: { A: 0, B: 0 }, slip: { A: 0, B: 0 }, turn: { A: 0, B: 0 },
        // The largest force that the two hands put on the bar against each other.
        between: 0
    };
}

function createWorld() {
    world = new PhysicsWorld(GRAVITY);
    group = new THREE.Group();
    stage.scene.add(group);
    meshes = [];
    lag = scenarioSettings().lag;
    barPlan = M.barPose();
    barMotion = null;
    armsTouch = { tick: -100000, count: 0 };
    stats = freshStats();
    yielding = new ForceYielding.Yielding({ stiffness: stiffness });
    push = null;
    programPush = null;
    weighing = null;
    arms = null;
    objects = null;

    const floor = world.addStatic('floor', new THREE.Vector3(0, -0.05, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [10, 0.10, 10], friction: 0.8, group: GROUP.world, mask: 0xffff }]);
    const tray = L.trayHeight;
    fixtures = [floor];
    for (const entry of [['tray-a', L.baton.start, '#2f8f5b'], ['tray-b', L.baton.goal, '#2f6fb5']]) {
        fixtures.push(createFixture(entry[0], { x: 0.40, y: tray, z: 0.40 },
            new LeftHanded.Vector3(entry[1].x, tray / 2, entry[1].z), entry[2]));
    }
    for (const side of [-1, 1]) {
        fixtures.push(createFixture('stand-' + (side < 0 ? 'a' : 'b'),
            { x: L.stands.width, y: L.stands.height, z: L.stands.depth },
            new LeftHanded.Vector3(side * L.stands.x, L.stands.height / 2, L.stands.z), '#5f6b7a'));
    }
    objects = {
        baton: createObject('baton', { x: L.baton.width, y: L.baton.height, z: L.baton.width },
            new LeftHanded.Vector3(L.baton.start.x, tray + L.baton.height / 2, L.baton.start.z),
            L.baton.mass, '#d64b4b'),
        bar: createObject('bar', { x: L.bar.length, y: L.bar.height, z: L.bar.width },
            new LeftHanded.Vector3(L.bar.rest.x, L.bar.rest.y, L.bar.rest.z), barMass, '#e0a52c')
    };
    const starts = M.startPoses(scenario);
    arms = {
        A: createArm('A', startAngles('A', starts.A), M.OPEN),
        B: createArm('B', startAngles('B', starts.B), M.OPEN)
    };
    // Started and continued contacts refresh a tick stamp. The contact flags
    // are derived from it once per physics step, with a short hold so that
    // solver noise cannot make them chatter.
    world.onContact(function (body, other, events) {
        if (!events.found && !events.persists) {
            return;
        }
        if (body.finger) {
            for (const name of ['baton', 'bar']) {
                if (other === objects[name].body) {
                    body.finger.touch[name] = physicsTicks;
                }
            }
        }
        // The two arms must not touch.
        if (body.arm && other.arm && body.arm !== other.arm) {
            if (physicsTicks - armsTouch.tick > 60) {
                armsTouch.count++;
            }
            armsTouch.tick = physicsTicks;
        }
    });
    display = createDisplay();
    task = new DualArmTask({ begin: beginStep, finished: stepFinished, trouble: stepTrouble,
        mark: markStep, ended: programEnded });
    viewer = new ShapeViewer(stage.scene);
    viewer.material.transparent = true;
    viewer.material.opacity = SHAPE_ALPHA;
    world.before.push(control);
}

function getJointAngle(joint) {
    return Articulation.angle(joint.record);
}

function commandAngles(arm) {
    return arm.joints.map(function (joint) { return joint.command; });
}

// A pose of the scene in the frame of the base of an arm, for its kinematics.
function toBaseFrame(arm, pose) {
    const inverse = arm.turn.conjugate();
    return {
        position: rotate(pose.position.subtract(arm.offset), inverse),
        rotation: inverse.multiply(pose.rotation)
    };
}

// The tool pose that the commands of an arm ask for, in the scene, and the
// points of its joints.
function commandPose(arm) {
    return poseAt(arm, commandAngles(arm));
}

// The same for any joint angles.
function poseAt(arm, angles) {
    const fk = RobotKinematics.forward(angles);
    return {
        position: rotate(fk.position, arm.turn).add(arm.offset),
        rotation: arm.turn.multiply(fk.rotation),
        points: fk.frames.map(function (frame) { return rotate(frame.position, arm.turn).add(arm.offset); })
    };
}

// The tool pose that PhysX has.
function physicalToolPose(arm) {
    const rotation = arm.tool.rotationQuaternion;
    return {
        position: arm.tool.position.add(rotate(new LeftHanded.Vector3(0, 0.08, 0), rotation)),
        rotation: rotation
    };
}

// What the wrist of an arm puts on its hand: the force (N) and the moment
// about the sensor (N m) of the last step, in the left-handed frame. PhysX
// gives the force of the fixed joint between the last link and the hand, with
// the moment about the middle of the tool flange. The sensor of
// force_yielding.js is at the end of the last link, 0.08 m before it.
function wristReading(arm) {
    const wrench = arm.articulation.incomingWrench(arm.toolBody);
    const force = pointToLeftHanded(wrench.force);
    const lever = rotate(new LeftHanded.Vector3(0, 0.08, 0), arm.tool.rotationQuaternion);
    // A moment is mirrored like the axis of a turn.
    const moment = new LeftHanded.Vector3(-wrench.moment.x, -wrench.moment.y, wrench.moment.z).add(lever.cross(force));
    return { force: force.asArray(), moment: moment.asArray() };
}

function plannedTools() {
    return [arms.A, arms.B].map(function (arm) { return M.barToolPose(plannedBar(arm.lag), arm.side); });
}

// The arms feel the forces on the bar and give way to them.
function updateYielding(dt) {
    if (holders().length < 2) {
        return;
    }
    const plans = plannedTools();
    yielding.sense([arms.A, arms.B].map(function (arm, index) {
        const reading = wristReading(arm);
        return { force: reading.force, moment: reading.moment, plan: plans[index],
            tool: poseAt(arm, arm.joints.map(getJointAngle)) };
    }), dt);
    if (weighing) {
        weighing.sum += yielding.carried[1] * dt;
        weighing.seconds += dt;
    }
    if (stats.marks.lifted && !stats.marks.down) {
        stats.between = Math.max(stats.between, Math.hypot.apply(null, yielding.between.force));
    }
    yielding.update(dt);
}

// The push of the program, or that of the sliders. The sliders push only while
// the bar hangs on its spring: earlier they would move it off its stands or
// spoil its weighing.
function pushNow() {
    if (programPush) {
        return programPush;
    }
    return yielding.whole && Math.hypot(handPush[0], handPush[1], handPush[2]) > 0 ? { force: handPush, along: 0 } : null;
}

// A push on the bar from outside.
function applyPush() {
    push = pushNow();
    if (push) {
        const bar = objects.bar;
        const at = bar.mesh.position.add(rotate(new LeftHanded.Vector3(push.along, 0, 0), bar.mesh.rotationQuaternion));
        applyForce(bar.body, pointFromLeftHanded(new LeftHanded.Vector3(push.force[0], push.force[1], push.force[2])), pointFromLeftHanded(at));
    }
}

// A straight tool line to a pose, with a quintic time law. The IK tracks it
// from the last command.
function startToolMove(arm, pose, speed) {
    const from = commandPose(arm);
    arm.follows = false;
    arm.motion = {
        from: { position: from.position, rotation: from.rotation.clone() },
        to: pose,
        duration: Math.max(MOVE_MIN_SECONDS,
            M.quinticSeconds(LeftHanded.Vector3.Distance(from.position, pose.position), speed, LINEAR_ACCELERATION),
            M.quinticSeconds(quaternionAngle(from.rotation, pose.rotation), ANGULAR_SPEED, ANGULAR_SPEED * 2)),
        elapsed: 0
    };
}

// The pose that the plan has for the bar now, for an arm that is `late`
// seconds behind it.
function plannedBar(late) {
    if (!barMotion) {
        return barPlan;
    }
    return M.barAt(barMotion.from, barMotion.to, barMotion.duration,
        Math.max(0, Math.min(barMotion.duration, barMotion.elapsed - late)));
}

// Advances the command of an arm by one step: along its own tool line, or to
// the tool pose that the plan of the bar gives it.
function updateCommand(arm, dt) {
    const previous = commandAngles(arm);
    let pose = null;
    if (arm.follows) {
        pose = toPose(yielding.active ? yielding.pose(plannedTools(), arm.key === 'A' ? 0 : 1)
            : M.barToolPose(plannedBar(arm.lag), arm.side));
        arm.followDone = !barMotion || barMotion.elapsed - arm.lag >= barMotion.duration;
    } else if (arm.motion) {
        const motion = arm.motion;
        motion.elapsed = Math.min(motion.duration, motion.elapsed + dt);
        const blend = M.smootherstep(motion.elapsed / motion.duration);
        pose = {
            position: LeftHanded.Vector3.Lerp(motion.from.position, motion.to.position, blend),
            rotation: LeftHanded.Quaternion.Slerp(motion.from.rotation, motion.to.rotation, blend)
        };
        if (motion.elapsed >= motion.duration) {
            arm.motion = null;
        }
    }
    if (pose) {
        const result = InverseKinematics.solve(previous, toBaseFrame(arm, pose), JOINT_SPECS, TRACKING_IK);
        // If the pose is out of reach the command holds its last pose.
        arm.trackingLost = !result.converged;
        if (result.converged) {
            arm.joints.forEach(function (joint, index) {
                joint.command = clamp(result.angles[index], joint.spec.min, joint.spec.max);
            });
        }
    }
    arm.joints.forEach(function (joint, index) {
        joint.commandRate = (joint.command - previous[index]) / dt;
    });
}

function updateServo(arm) {
    for (const joint of arm.joints) {
        const error = (joint.command - getJointAngle(joint)) * DEG;
        Articulation.setVelocity(joint.record, clamp(
            joint.commandRate * DEG + JOINT_GAIN * error, -JOINT_MAX_SPEED, JOINT_MAX_SPEED));
    }
}

// Finger positions along the palm X axis, relative to the palm centre: the
// positions of the prismatic joints.
function fingerOffsets(arm) {
    return arm.fingers.map(function (finger) { return Articulation.position(finger.record); });
}

function gripperOpening(arm) {
    const offsets = fingerOffsets(arm);
    return offsets[1] - offsets[0];
}

function updateGripper(arm, dt) {
    // The opening command follows its target as a critically damped,
    // rate-limited second-order system, so the fingers start and stop smoothly.
    const acceleration = GRIPPER_RESPONSE * GRIPPER_RESPONSE * (arm.opening - arm.gripperCommand) -
        2 * GRIPPER_RESPONSE * arm.gripperRate;
    arm.gripperRate = clamp(
        arm.gripperRate + acceleration * dt, -GRIPPER_OPENING_SPEED, GRIPPER_OPENING_SPEED);
    arm.gripperCommand += arm.gripperRate * dt;
    const offsets = fingerOffsets(arm);
    const center = (offsets[0] + offsets[1]) / 2;
    const centerRate = (center - arm.gripperCenter) / dt;
    arm.gripperCenter = center;
    // While squeezing, both finger motors sit at their force limit. Biasing
    // the two limits adds a net centring force without changing the mean grip
    // force.
    const squeezing = offsets[1] - offsets[0] > arm.gripperCommand + 0.005;
    const bias = squeezing ? clamp(
        CENTER_STIFFNESS * center + CENTER_DAMPING * centerRate, -0.8 * gripForce, 0.8 * gripForce) : 0;
    arm.fingers.forEach(function (finger, index) {
        const target = finger.side * arm.gripperCommand / 2;
        const velocity = clamp(
            finger.side * arm.gripperRate / 2 + FINGER_GAIN * (target - offsets[index]),
            -GRIPPER_FINGER_SPEED, GRIPPER_FINGER_SPEED);
        Articulation.setTorque(finger.record, gripForce + finger.side * bias / 2);
        Articulation.setVelocity(finger.record, velocity);
    });
}

// What the gripper of an arm has of its thing, measured once per physics
// step: whether both fingers touch it, how fast it moves between them, and
// how far it has moved and turned since they took it.
function updateGrasp(arm, dt) {
    const grasp = arm.grasp;
    const object = arm.target ? objects[arm.target] : null;
    grasp.contacts = arm.fingers.map(function (finger) {
        return Boolean(object) && physicsTicks - finger.touch[arm.target] <= CONTACT_HOLD_TICKS;
    });
    const both = grasp.contacts[0] && grasp.contacts[1];
    if (!object) {
        grasp.state = 'OPEN';
        grasp.steady = 0;
        return;
    }
    const inverse = arm.palm.rotationQuaternion.conjugate();
    const relative = {
        position: rotate(object.mesh.position.subtract(arm.palm.position), inverse),
        rotation: inverse.multiply(object.mesh.rotationQuaternion)
    };
    const slipSpeed = grasp.last ? LeftHanded.Vector3.Distance(relative.position, grasp.last) / dt : 0;
    grasp.last = relative.position;
    grasp.smoothSlip += (slipSpeed - grasp.smoothSlip) * Math.min(1, dt / SLIP_FILTER);
    const closing = arm.opening < 0.3;
    if (both && closing) {
        if (!grasp.anchor) {
            grasp.anchor = { position: relative.position.clone(), rotation: relative.rotation.clone() };
        }
        // Whether the grasp holds is measured: the thing slips while it moves
        // between the fingers.
        const slipping = grasp.smoothSlip > SLIP_SPEED;
        grasp.state = slipping ? 'SLIPPING' : 'GRASPED';
        grasp.steady = slipping ? 0 : grasp.steady + dt;
        grasp.lost = 0;
        grasp.slip = LeftHanded.Vector3.Distance(grasp.anchor.position, relative.position);
        grasp.turn = quaternionAngle(grasp.anchor.rotation, relative.rotation);
        grasp.maximumSlip = Math.max(grasp.maximumSlip, grasp.slip);
        grasp.maximumTurn = Math.max(grasp.maximumTurn, grasp.turn);
    } else {
        grasp.state = closing ? 'SEARCHING' : 'OPEN';
        grasp.steady = 0;
        grasp.lost += dt;
    }
}

function objectTilt(object) {
    const up = rotate(LeftHanded.Axis.Y, object.mesh.rotationQuaternion);
    return Math.acos(clamp(up.y, -1, 1)) / DEG;
}

function objectBottom(object) {
    return bodyBottom(object.body);
}

function touched(arm) {
    return arm.grasp.contacts[0] || arm.grasp.contacts[1];
}

function arrived(arm) {
    return arm.toolSpeed < ARRIVED.speed && arm.toolError < ARRIVED.distance;
}

function holders() {
    return [arms.A, arms.B].filter(function (arm) { return arm.holding && arm.target === 'bar'; });
}

// The task asks for a step to be started.
function beginStep(step) {
    if (step.op === 'tool') {
        for (const key of Object.keys(step.moves)) {
            startToolMove(arms[key], toPose(step.moves[key].pose), step.moves[key].speed || M.limits.toolSpeed);
        }
    } else if (step.op === 'grip') {
        for (const key of step.arms) {
            const arm = arms[key];
            arm.target = step.on;
            arm.holding = false;
            arm.follows = false;
            arm.opening = step.close ? GRIPPER_MIN_OPENING : M.OPEN;
            if (step.close) {
                arm.grasp = freshGrasp();
            }
        }
    } else if (step.op === 'bar') {
        const holding = holders();
        if (!holding.length) {
            return 'No arm holds the bar';
        }
        const to = Object.assign({}, barPlan, step.to);
        barMotion = { from: Object.assign({}, barPlan), to: to, duration: M.barSeconds(barPlan, to), elapsed: 0 };
        for (const arm of holding) {
            arm.follows = true;
            arm.followDone = false;
            arm.motion = null;
            // Arm B is the one that can be late.
            arm.lag = arm.key === 'B' ? lag : 0;
        }
    } else if (step.op === 'yield') {
        const holding = holders();
        if (holding.length < 2) {
            return 'The bar is not held by both arms';
        }
        for (const arm of holding) {
            arm.follows = true;
        }
        if (step.what === 'inner') {
            yielding.startInner();
        } else if (step.what === 'whole') {
            yielding.startWhole(weighing.mass);
        } else {
            yielding.stopWhole(1);
        }
    } else if (step.op === 'weigh') {
        weighing = { sum: 0, seconds: 0, mass: 0 };
    } else if (step.op === 'push') {
        programPush = step.force ? { force: step.force, along: step.along } : null;
    } else if (step.op === 'expect') {
        return expectation(step.what);
    }
    return '';
}

function stepFinished(step) {
    if (step.op === 'tool') {
        return Object.keys(step.moves).every(function (key) {
            return !arms[key].motion && arrived(arms[key]);
        });
    }
    if (step.op === 'grip') {
        const ready = step.arms.every(function (key) {
            const arm = arms[key];
            return step.close ? arm.grasp.steady >= STEADY_SECONDS
                : gripperOpening(arm) > M.OPEN - 0.02 && !touched(arm);
        });
        if (ready) {
            for (const key of step.arms) {
                arms[key].holding = step.close;
                if (!step.close) {
                    arms[key].target = null;
                }
            }
        }
        return ready;
    }
    if (step.op === 'weigh') {
        if (weighing.seconds < WEIGH_SECONDS) {
            return false;
        }
        weighing.mass = weighing.sum / weighing.seconds / 9.81;
        return true;
    }
    if (step.op === 'bar') {
        const holding = holders();
        return !barMotion && holding.every(function (arm) { return arm.followDone && arrived(arm); });
    }
    return true;
}

// What has gone wrong, as far as it can be sensed.
function stepTrouble() {
    if (physicsTicks - armsTouch.tick <= 2) {
        return 'The arms touched each other';
    }
    for (const name of ['baton', 'bar']) {
        if (objects[name].mesh.position.y < 0.5) {
            return 'The ' + name + ' fell';
        }
    }
    for (const arm of [arms.A, arms.B]) {
        if (arm.trackingLost) {
            return 'Arm ' + arm.key + ' cannot reach its pose';
        }
        if (arm.holding) {
            if (arm.grasp.lost > LOST_SECONDS) {
                return 'Arm ' + arm.key + ' lost the ' + arm.target;
            }
            if (arm.grasp.turn > TURN_LIMIT) {
                return 'The ' + arm.target + ' turned in the grip of arm ' + arm.key;
            }
        }
    }
    return '';
}

// A check of the program: '' or what is not as it should be.
function expectation(what) {
    const baton = objects.baton;
    const bar = objects.bar;
    const held = function (arm) { return arm.grasp.state === 'GRASPED' || arm.grasp.state === 'SLIPPING'; };
    const inAir = objectBottom(baton) > L.trayHeight + 0.10;
    if (what === 'A holds the baton in the air') {
        return held(arms.A) && inAir ? '' : 'Arm A does not hold the baton in the air';
    }
    if (what === 'both hold the baton') {
        return held(arms.A) && held(arms.B) ? '' : 'The baton is not held by both arms';
    }
    if (what === 'B holds the baton in the air') {
        return held(arms.B) && !touched(arms.A) && inAir ? '' : 'Arm B does not hold the baton alone in the air';
    }
    if (what === 'the baton stands on the tray of B') {
        const position = baton.mesh.position;
        const off = Math.hypot(position.x - L.baton.goal.x, position.z - L.baton.goal.z);
        return off < 0.03 && Math.abs(objectBottom(baton) - L.trayHeight) < 0.006 && objectTilt(baton) < 3
            ? '' : 'The baton does not stand on the tray of arm B';
    }
    if (what === 'the bar lies on its stands') {
        const rest = L.bar.rest;
        const off = LeftHanded.Vector3.Distance(bar.mesh.position, new LeftHanded.Vector3(rest.x, rest.y, rest.z));
        return off < 0.03 && objectTilt(bar) < 2 ? '' : 'The bar does not lie on its stands';
    }
    if (what === 'the bar is level') {
        return objectTilt(bar) < 3 ? '' : 'The bar hangs at ' + objectTilt(bar).toFixed(0) + ' deg';
    }
    return 'Unknown check: ' + what;
}

function markStep(step) {
    const turned = objects.bar.mesh.rotationQuaternion;
    stats.marks[step.name] = {
        seconds: task.seconds,
        slip: { A: arms.A.grasp.slip, B: arms.B.grasp.slip },
        turn: { A: arms.A.grasp.turn, B: arms.B.grasp.turn },
        // How far the two grippers are apart, as PhysX has them.
        grippers: LeftHanded.Vector3.Distance(arms.A.palm.position, arms.B.palm.position),
        toolError: { A: arms.A.toolError, B: arms.B.toolError },
        // How far the arms have given way, and what they feel of the bar.
        shift: yielding.off.shift.slice(), barTurn: yielding.off.turn.slice(),
        outside: yielding.outside.force.slice(), outsideMoment: yielding.outside.moment.slice(),
        between: yielding.between.force.slice(),
        barRotation: [turned.x, turned.y, turned.z, turned.w],
        baton: objects.baton.mesh.position.asArray(),
        bar: objects.bar.mesh.position.asArray()
    };
}

function programEnded(state) {
    if (autoDemo) {
        if (state === 'DONE') {
            runs.done++;
        } else {
            runs.failed++;
        }
    }
    // The arms stay where they are, and nobody pushes any more.
    programPush = null;
    yielding.whole = false;
    for (const arm of [arms.A, arms.B]) {
        arm.motion = null;
        arm.follows = false;
    }
    barMotion = null;
}

function runProgram() {
    task.run(M.programs[scenario]());
}

// What the sample keeps of a run, for its readouts and its tests.
function measure(dt) {
    const marks = stats.marks;
    for (const arm of [arms.A, arms.B]) {
        stats.toolError[arm.key] = Math.max(stats.toolError[arm.key], arm.toolError);
        stats.slip[arm.key] = Math.max(stats.slip[arm.key], arm.grasp.maximumSlip);
        stats.turn[arm.key] = Math.max(stats.turn[arm.key], arm.grasp.maximumTurn);
    }
    const bothBaton = arms.A.target === 'baton' && arms.B.target === 'baton' &&
        arms.A.grasp.contacts.every(Boolean) && arms.B.grasp.contacts.every(Boolean);
    if (bothBaton) {
        stats.bothSeconds += dt;
    }
    if (marks.lifted && !marks.down) {
        if (scenario === 'handover') {
            stats.lowestBaton = Math.min(stats.lowestBaton, objectBottom(objects.baton));
        } else if (holders().length === 2) {
            // How far the bar is from where the plan has it.
            const plan = plannedBar(0);
            const bar = objects.bar.mesh;
            const position = bar.position;
            stats.barOff.distance = Math.max(stats.barOff.distance,
                Math.hypot(position.x - plan.x, position.y - plan.y, position.z - plan.z));
            stats.barOff.angle = Math.max(stats.barOff.angle,
                quaternionAngle(bar.rotationQuaternion, toQuaternion(M.barRotation(plan))));
        }
    }
    stats.nearestArms = Math.min(stats.nearestArms, armDistance());
}

// The distance between the centre lines of the two arms, from their commands.
function armDistance() {
    const points = function (arm) {
        const pose = commandPose(arm);
        return pose.points.slice(1).concat([pose.position]).map(function (point) { return point.asArray(); });
    };
    return L.armDistance(points(arms.A), points(arms.B));
}

// One step of the controller, before each step of PhysX.
function control(dt) {
    for (const arm of [arms.A, arms.B]) {
        const tool = physicalToolPose(arm);
        arm.toolSpeed = arm.lastTool ? LeftHanded.Vector3.Distance(tool.position, arm.lastTool) / dt : 0;
        arm.lastTool = tool.position.clone();
        arm.toolError = LeftHanded.Vector3.Distance(tool.position, commandPose(arm).position);
        updateGrasp(arm, dt);
    }
    if (autoDemo && task.state === 'IDLE' && physicsTicks * TIME_STEP >= DEMO_START_SECONDS) {
        runProgram();
    }
    task.update(dt);
    measure(dt);
    if (barMotion) {
        barMotion.elapsed += dt;
        // The move of the bar ends when the arm that is late has ended it too.
        if (barMotion.elapsed >= barMotion.duration + lag) {
            barPlan = barMotion.to;
            for (const arm of holders()) {
                updateCommand(arm, dt);
            }
            barMotion = null;
        }
    }
    updateYielding(dt);
    for (const arm of [arms.A, arms.B]) {
        updateCommand(arm, dt);
        updateServo(arm);
        updateGripper(arm, dt);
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
    applyPush();
    physicsTicks++;
}

function nextStage() {
    if (!resetPending) {
        return;
    }
    const stages = SCENARIOS.filter(function (entry) { return entry.demo !== false; });
    const index = stages.findIndex(function (entry) { return entry.key === scenario; });
    scenario = stages[(index + 1) % stages.length].key;
    resetSimulation(true);
}

// A sign that turns to the camera, for a number in the scene.
function createSign() {
    const element = document.createElement('canvas');
    element.width = 256;
    element.height = 112;
    const texture = new THREE.CanvasTexture(element);
    texture.colorSpace = THREE.SRGBColorSpace;
    const mesh = new THREE.Mesh(new THREE.PlaneGeometry(0.56, 0.245),
        new THREE.MeshBasicMaterial({ map: texture, transparent: true, depthTest: false }));
    mesh.renderOrder = 3;
    mesh.visible = false;
    group.add(mesh);
    return { mesh: mesh, texture: texture, context: element.getContext('2d'), written: '' };
}

// Writes a sign: a small line that says what the number is, and the number.
function writeSign(sign, caption, value, colour) {
    const written = caption + '|' + value + '|' + colour;
    if (sign.written === written) {
        return;
    }
    sign.written = written;
    const context = sign.context;
    context.fillStyle = '#ffffff';
    context.fillRect(0, 0, 256, 112);
    context.fillStyle = colour;
    context.fillRect(0, 0, 14, 112);
    context.fillStyle = '#44546a';
    context.textBaseline = 'middle';
    context.font = '26px system-ui, sans-serif';
    context.fillText(caption, 30, 24);
    context.fillStyle = '#191919';
    context.font = 'bold 58px system-ui, sans-serif';
    context.fillText(value, 30, 74);
    sign.texture.needsUpdate = true;
}

// What is drawn to show the forces on the bar. None of it is a body of PhysX:
// the arrow of a push, where the plan has the bar, and two signs. The arrow
// and the signs are drawn over everything else.
function createDisplay() {
    const blue = new THREE.MeshBasicMaterial({ color: '#1d4ed8', transparent: true, depthTest: false });
    // The arrow ends on the bar and points along +Y of its node.
    const node = new THREE.Group();
    const head = new THREE.Mesh(new THREE.ConeGeometry(0.045, ARROW.head, 24), blue);
    const shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.0175, 0.0175, 1, 16), blue);
    head.position.y = -ARROW.head / 2;
    for (const mesh of [head, shaft]) {
        mesh.renderOrder = 2;
        node.add(mesh);
    }
    node.visible = false;
    group.add(node);
    const ghost = new THREE.Mesh(new THREE.BoxGeometry(L.bar.length, L.bar.height, L.bar.width),
        new THREE.MeshBasicMaterial({ color: '#1d4ed8', transparent: true, opacity: 0.22, depthWrite: false }));
    ghost.visible = false;
    group.add(ghost);
    return { arrow: node, shaft: shaft, ghost: ghost, pushSign: createSign(), betweenSign: createSign() };
}

function updateDisplay() {
    const bar = objects.bar.mesh;
    display.arrow.visible = Boolean(push);
    display.pushSign.mesh.visible = Boolean(push);
    if (push) {
        const force = new LeftHanded.Vector3(push.force[0], push.force[1], push.force[2]);
        const size = force.length();
        const direction = force.scale(1 / size);
        const length = Math.max(ARROW.least, size * ARROW.scale);
        // The arrow ends on the face of the bar that is pushed.
        const local = rotate(direction, bar.rotationQuaternion.conjugate());
        const half = [L.bar.length / 2, L.bar.height / 2, L.bar.width / 2];
        const reach = Math.min.apply(null, local.asArray().map(function (v, k) {
            return Math.abs(v) < 1e-6 ? Infinity : half[k] / Math.abs(v);
        }));
        const tip = bar.position.add(rotate(new LeftHanded.Vector3(push.along, 0, 0), bar.rotationQuaternion))
            .subtract(direction.scale(reach));
        display.arrow.position.copy(pointFromLeftHanded(tip));
        display.arrow.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), pointFromLeftHanded(direction));
        display.shaft.scale.y = length - ARROW.head;
        display.shaft.position.y = -(length + ARROW.head) / 2;
        display.pushSign.mesh.position.copy(pointFromLeftHanded(tip.subtract(direction.scale(length)))).y += 0.26;
        writeSign(display.pushSign, 'push', size.toFixed(0) + ' N', '#1d4ed8');
    }
    display.ghost.visible = yielding.whole;
    if (yielding.whole) {
        const plan = plannedBar(0);
        display.ghost.position.copy(pointFromLeftHanded(toVector(plan)));
        display.ghost.quaternion.copy(rotationFromLeftHanded(toQuaternion(M.barRotation(plan))));
    }
    const shown = holders().length === 2 && scenario !== 'carry' && scenario !== 'push' && scenario !== 'hand';
    display.betweenSign.mesh.visible = shown;
    if (shown) {
        display.betweenSign.mesh.position.copy(pointFromLeftHanded(bar.position)).y += 0.34;
        const size = Math.hypot.apply(null, yielding.between.force);
        writeSign(display.betweenSign, 'hands pull', size.toFixed(0) + ' N', size > 10 ? '#dc2626' : '#16a34a');
    }
    // The signs turn to the camera.
    for (const sign of [display.pushSign, display.betweenSign]) {
        sign.mesh.quaternion.copy(stage.camera.quaternion);
    }
}

function millimetres(value) {
    return (value * 1000).toFixed(1) + ' mm';
}

function updateReadouts() {
    updateDisplay();
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    text('demo-stage', autoDemo ? scenarioSettings().label : 'Auto Demo is off: choose a scenario and run its program.');
    text('program-step', task.step ? (task.index + 1) + ' / ' + task.program.length + ': ' + task.step.label
        : task.state === 'DONE' ? 'done' : task.state === 'FAILED' ? 'failed' : '--');
    text('result', task.state === 'FAILED' ? 'FAILED: ' + task.failure
        : task.state === 'DONE' ? 'Done in ' + task.seconds.toFixed(1) + ' s' : task.busy ? 'running' : '--');
    text('counts', runs.done + ' / ' + runs.failed);
    for (const arm of [arms.A, arms.B]) {
        const id = 'arm-' + arm.key.toLowerCase();
        text(id + '-grasp', arm.grasp.state + (arm.target ? ' (' + arm.target + ')' : ''));
        text(id + '-slip', arm.grasp.anchor
            ? millimetres(arm.grasp.slip) + ' / ' + arm.grasp.turn.toFixed(1) + ' deg' : '--');
        text(id + '-error', millimetres(arm.toolError));
    }
    const bar = objects.bar.mesh;
    const position = bar.position;
    const plan = plannedBar(0);
    text('bar-off', holders().length === 2
        ? millimetres(Math.hypot(position.x - plan.x, position.y - plan.y, position.z - plan.z)) + ' / ' +
            quaternionAngle(bar.rotationQuaternion, toQuaternion(M.barRotation(plan))).toFixed(1) + ' deg' : '--');
    const both = holders().length === 2;
    const newtons = function (v) { return (Math.abs(v) < 0.05 ? 0 : v).toFixed(1); };
    text('yield-state', yielding.whole ? 'to each other and to a push' : yielding.inner ? 'to each other' : 'no');
    text('weighed', weighing && weighing.mass ? weighing.mass.toFixed(2) + ' kg' : '--');
    text('felt', yielding.whole && both ? yielding.outside.force.map(newtons).join(' / ') + ' N' : '--');
    text('given', yielding.whole && both ? yielding.off.shift.map(function (v) { return newtons(v * 1000); }).join(' / ') + ' mm' : '--');
    text('between', both ? newtons(Math.hypot.apply(null, yielding.between.force)) + ' N (most ' + newtons(stats.between) + ' N)' : '--');
    text('bar-tilt', objectTilt(objects.bar).toFixed(1) + ' deg');
    text('baton-bottom', (objectBottom(objects.baton) - L.trayHeight).toFixed(3) + ' m');
    text('both-seconds', stats.bothSeconds.toFixed(2) + ' s');
    text('arm-distance', isFinite(stats.nearestArms)
        ? armDistance().toFixed(2) + ' m (least ' + stats.nearestArms.toFixed(2) + ' m)' : '--');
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

// Advances the simulation by one physics tick while paused.
function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    world.step();
    updateReadouts();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const body of world.bodies) {
        if (visible) {
            viewer.show(body);
        } else {
            viewer.hide(body);
        }
    }
}

function setGripForce(value) {
    gripForce = value;
}

function setBarMass(value) {
    barMass = value;
    setBodyMass(objects.bar.body, value);
}

function setStiffness(value) {
    stiffness = value;
    yielding.settings.stiffness = value;
}

function setHandPush(axis, value) {
    handPush[axis] = value;
}

function setLag(value) {
    lag = value;
}

function draw() {
    for (const entry of meshes) {
        syncObject(entry.body.actor, entry.mesh);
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

// A new world. The Auto Demo keeps its count of programs from stage to stage.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
    }
    viewer.dispose();
    stage.scene.remove(group);
    disposeObject(group);
    world.release();
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
    gripForce = 35;
    barMass = L.bar.mass;
    stiffness = ForceYielding.defaults.stiffness;
    handPush = [0, 0, 0];
    createWorld();
    syncControls();
}

function syncSliders() {
    const set = function (id, value, label) {
        document.getElementById(id).value = value;
        document.getElementById(id + '-value').textContent = label;
    };
    set('grip-force', gripForce, gripForce.toFixed(0) + ' N');
    set('bar-mass', barMass, barMass.toFixed(1) + ' kg');
    set('lag', lag, lag.toFixed(2) + ' s');
    set('stiffness', stiffness, stiffness.toFixed(0) + ' N/m');
    ['x', 'y', 'z'].forEach(function (axis, index) {
        set('push-' + axis, handPush[index], handPush[index].toFixed(0) + ' N');
    });
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('shapes').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    syncSliders();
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
    document.getElementById('run').addEventListener('click', function () {
        if (task.state !== 'IDLE') {
            resetSimulation();
        }
        runProgram();
    });
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
    });
    document.getElementById('grip-force').addEventListener('input', function (event) {
        setGripForce(Number(event.target.value));
        syncSliders();
    });
    document.getElementById('bar-mass').addEventListener('input', function (event) {
        setBarMass(Number(event.target.value));
        syncSliders();
    });
    document.getElementById('lag').addEventListener('input', function (event) {
        setLag(Number(event.target.value));
        syncSliders();
    });
    document.getElementById('stiffness').addEventListener('input', function (event) {
        setStiffness(Number(event.target.value));
        syncSliders();
    });
    ['x', 'y', 'z'].forEach(function (axis, index) {
        document.getElementById('push-' + axis).addEventListener('input', function (event) {
            setHandPush(index, Number(event.target.value));
            syncSliders();
        });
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
        resetSimulation();
    });
    syncControls();
}

// The state and functions that tests/threejs-physx/dual_arm_robot.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    JOINT_SPECS: JOINT_SPECS,
    SCENARIOS: SCENARIOS,
    TURN_LIMIT: TURN_LIMIT,
    TRACKING_IK: TRACKING_IK,
    Articulation: Articulation,
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get autoDemo() { return autoDemo; },
    get paused() { return paused; },
    get physicsTicks() { return physicsTicks; },
    get task() { return task; },
    get arms() { return arms; },
    get objects() { return objects; },
    get fixtures() { return fixtures; },
    get stats() { return stats; },
    get armsTouch() { return armsTouch; },
    get runs() { return runs; },
    get gripForce() { return gripForce; },
    get barMass() { return barMass; },
    get lag() { return lag; },
    get stiffness() { return stiffness; },
    get handPush() { return handPush; },
    get yielding() { return yielding; },
    get weighing() { return weighing; },
    get shapesVisible() { return shapesVisible; },
    get resetPending() { return resetPending; },
    get world() { return world; },
    get stage() { return stage; },
    get viewer() { return viewer; },
    setDemo: setDemo,
    resetSimulation: resetSimulation,
    setPhysicsShapes: setPhysicsShapes,
    startAngles: startAngles,
    toBaseFrame: toBaseFrame,
    commandPose: commandPose,
    physicalToolPose: physicalToolPose,
    commandAngles: commandAngles,
    getJointAngle: getJointAngle,
    objectTilt: objectTilt,
    objectBottom: objectBottom,
    touched: touched,
    armDistance: armDistance,
    setPaused: setPaused,
    stepOnce: stepOnce,
    setGripForce: setGripForce,
    setBarMass: setBarMass,
    setLag: setLag,
    setStiffness: setStiffness,
    setHandPush: setHandPush,
    wristReading: wristReading,
    nextStage: nextStage,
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
    // The camera stands on the side of the trays, with arm A on the left: the
    // ArcRotateCamera of the Babylon.js sample, mirrored.
    stage = createStage(canvas, { alpha: -Math.PI / 2 - 0.4, beta: 1.15, radius: 6.6, minDistance: 2, maxDistance: 16,
        target: pointFromLeftHanded(new LeftHanded.Vector3(0, 1.05, -0.3)) });
    // The floor is darker than a light floor would be under the two lights,
    // as in the Babylon.js sample.
    for (const child of stage.scene.children) {
        if (child.isMesh && child.receiveShadow) {
            child.material.color.set('#8c96a3');
        } else if (child.isLineSegments) {
            child.material.color.set('#a3b1c2');
        }
    }
    await loadPhysX();
    const gl = stage.renderer.getContext();
    document.getElementById('status').textContent = (gl instanceof WebGL2RenderingContext ? 'WebGL 2' : 'WebGL 1') +
        ' | PhysX ' + physxVersion() + ' | Physics: 240 Hz';
    createWorld();
    setupControls();
    document.getElementById('controls').disabled = false;
    startLoop();
}

init().catch(reportError);
