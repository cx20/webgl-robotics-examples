import { THREE, TIME_STEP, DEG, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage,
    ShapeViewer, material, syncObject, disposeObject, objectCount, buildSixAxisArm, leftHandedView,
    setMassProperties, bodyVelocity, shiftBody, pointFromLeftHanded, pointToLeftHanded } from '../physx-common.js';

const GRAVITY = 9.81;
// The arm of the Pick and Place sample, with the same joint limits.
const JOINT_SPECS = [
    { name: 'J1', label: 'Base yaw', min: -150, max: 150, torque: 160, speed: 45, color: '#387ace', axis: 'y' },
    { name: 'J2', label: 'Shoulder pitch', min: -80, max: 80, torque: 320, speed: 40, color: '#e89538', axis: 'z' },
    { name: 'J3', label: 'Elbow pitch', min: -135, max: 135, torque: 300, speed: 45, color: '#20a69a', axis: 'z' },
    { name: 'J4', label: 'Wrist yaw', min: -170, max: 170, torque: 60, speed: 60, color: '#7356c5', axis: 'y' },
    { name: 'J5', label: 'Wrist pitch', min: -120, max: 120, torque: 80, speed: 60, color: '#d14f7f', axis: 'z' },
    { name: 'J6', label: 'Wrist roll', min: -170, max: 170, torque: 30, speed: 75, color: '#c77f16', axis: 'y' }
];
// Joint servo: velocity command = command rate + gain * angle error, executed
// by the torque-limited PhysX velocity drive.
const JOINT_GAIN = 6;
const JOINT_MAX_SPEED = 2.5;
// Straight tool moves follow a quintic time law inside these limits (m/s,
// m/s^2). The slow speed is for the last centimetres onto a stack.
const TRAVEL_SPEED = 0.85;
const VERTICAL_SPEED = 0.6;
const PLACE_SPEED = 0.10;
const LINEAR_ACCELERATION = 2.0;
const MOVE_MIN_SECONDS = 0.25;
// IK settings for following a straight line from the previous command.
const TRACKING_IK = {
    maxIterations: 12,
    damping: 0.05,
    maxStepDegrees: 5,
    positionTolerance: 0.00002,
    orientationTolerance: 0.002 * DEG,
    multiStart: false
};
// Tool error (m) and speed (m/s) that count as having arrived.
const READY_POSITION = 0.015;
const READY_SPEED = 0.03;

// The puzzle stands on a table in front of the robot. The pegs are in a row
// along X, named A, B and C; the tower starts on A and goes to C.
const TABLE = { z: -1.30, width: 2.05, depth: 0.72, height: 0.50 };
const PEG = { radius: 0.03, height: 0.36 };
const PEG_X = [-0.64, 0, 0.64];
const PEG_NAMES = ['A', 'B', 'C'];
const TARGET_PEG = 2;
// A disk is a ring. Its collision shape is a ring of boxes, which leaves the
// hole open for the peg. The smallest disk has the outer radius `smallest`,
// and every larger one adds `step`.
const DISK = { thickness: 0.06, hole: 0.065, smallest: 0.12, step: 0.035, density: 84, segments: 24, friction: 0.8 };
const DISK_COLORS = ['#d64b4b', '#e89538', '#d8b52a', '#20a69a', '#387ace'];
const MIN_DISKS = 3;
const MAX_DISKS = 5;

// The gripper points straight down. Its fingers slide toward each other along
// Z, across the row of pegs, so an open gripper never reaches a neighbouring
// tower. The gap is the distance between the two finger pads.
const FINGER = { width: 0.06, length: 0.30, depth: 0.16, mass: 0.15, friction: 1.0 };
const GRIPPER_MIN_GAP = 0.18;
const GRIPPER_MAX_GAP = 0.60;
// Fastest change of the gap, speed of one finger, and how quickly the gap
// command follows a new target (critically damped, rad/s).
const GRIPPER_GAP_SPEED = 0.5;
const GRIPPER_FINGER_SPEED = 0.25;
const GRIPPER_RESPONSE = 12;
const FINGER_GAIN = 10;
// Virtual spring-damper that keeps a squeezed disk centred between the
// fingers, like the synchronising mechanism of a real parallel gripper.
const CENTER_STIFFNESS = 3000;
const CENTER_DAMPING = 40;
const CONTACT_HOLD_TICKS = 4;
// Contact offset (m) of the fingers and the disks: a touch is reported
// within the sum of two offsets.
const CONTACT_OFFSET = 0.002;
// Position and velocity iterations of the solver for a disk. PhysX solves
// touching bodies with the largest count among them; with the default 4
// position iterations a squeezed disk jitters in the grasp.
const DISK_ITERATIONS = [32, 8];
// Force of one finger (N) while it holds a disk, and while it opens.
const GRIP_FORCE = 35;
const OPEN_FORCE = 15;
// The gripper opens this much wider than the disk before it comes down.
const APPROACH_MARGIN = 0.06;
// From the tool point down to the fingertips, and the height of the
// fingertips above the bottom of the disk that they grip. The fingers then
// stay clear of the disk underneath.
const FINGER_TIP = 0.10 + FINGER.length;
const TIP_CLEARANCE = 0.015;
// Height of the tool point above the centre of the gripped disk.
const GRASP_OFFSET = FINGER_TIP - (DISK.thickness / 2 - TIP_CLEARANCE);
// A carried disk passes this far above the peg tops.
const TRAVEL_CLEARANCE = 0.05;
const TRAVEL_HEIGHT = TABLE.height + PEG.height + TRAVEL_CLEARANCE + DISK.thickness / 2 + GRASP_OFFSET;
// The disk is lowered fast to this height above its place, slowly from there,
// and released just above the stack.
const PRE_PLACE_HEIGHT = 0.05;
const RELEASE_CLEARANCE = 0.004;
// A placed disk counts as resting on its peg inside these limits (m, m/s).
const SETTLE = { axis: 0.03, height: 0.012, speed: 0.03 };
// Collision groups.
const GROUP = { world: 1, table: 2, disk: 4, finger: 8, arm: 16 };
const SCENARIOS = [
    { key: 'normal', name: 'Normal', gripForce: GRIP_FORCE },
    // 1.5 N on each side carry 2 x 0.8 x 1.5 N = 2.4 N: the smallest disk
    // (1.6 N), and no larger one.
    { key: 'weak-grip', name: 'Weak grip (1.5 N)', gripForce: 1.5 }
];
const DEFAULTS = { disks: 3, scenario: 'normal' };
// Auto Demo shows the solved tower, or a failure, for this long.
const DEMO_HOLD_SECONDS = 3;

const canvas = document.getElementById('c');
let stage;
let world;
let group;
let viewer;
let robot;
let table;
let disks;
let diskCount = DEFAULTS.disks;
let scenario = DEFAULTS.scenario;
// The towers as the robot knows them (see hanoi_solver.js).
let towers;
let task;
// The move in progress: pegs, disk and tool heights.
let move = null;
// True while the solver chooses the next move by itself.
let solving = false;
let stats;
let physicsTicks = 0;
let autoDemo = false;
let paused = false;
let shapesVisible = true;
let demoWait = 0;
let message = '';
let motion = null;
let trackingLost = false;
let targetPose;
let lastToolPosition = null;
let toolSpeed = 0;
let gripperGap = GRIPPER_MAX_GAP;
let gripperCommand = GRIPPER_MAX_GAP;
let gripperRate = 0;
let gripperCenter = 0;
let gripForce = OPEN_FORCE;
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

// Joint angles (deg) that hold the tool point at (x, height, z) with the
// gripper pointing straight down and its fingers sliding along Z. Closed
// form: the base yaw turns the arm to the point, shoulder and elbow form a
// planar pair, the wrist pitch cancels their sum, and the wrist roll takes
// the base yaw back out of the gripper. Coordinates are the left-handed ones
// of the Babylon.js sample.
function toolJoints(x, z, height) {
    const links = RobotKinematics.linkOffsets;
    const upper = links[1].y;
    const forearm = links[2].y + links[3].y;
    const radius = Math.hypot(x, z);
    const rise = height + links[4].y + links[5].y - (RobotKinematics.base.y + links[0].y);
    const cosine = (radius * radius + rise * rise - upper * upper - forearm * forearm) / (2 * upper * forearm);
    if (Math.abs(cosine) > 1) {
        throw new Error('The tool cannot reach (' + x.toFixed(2) + ', ' + height.toFixed(2) + ', ' + z.toFixed(2) + ').');
    }
    const elbow = Math.acos(cosine);
    const shoulder = Math.atan2(radius, rise) - Math.atan2(forearm * Math.sin(elbow), upper + forearm * Math.cos(elbow));
    const yaw = Math.atan2(z, -x) / DEG;
    return [yaw, shoulder / DEG, elbow / DEG, 0, 180 - (shoulder + elbow) / DEG, yaw + 90];
}

// Tool pose with the tool point at (x, height, z).
function toolPose(x, z, height) {
    const pose = RobotKinematics.forward(toolJoints(x, z, height));
    return { position: pose.position.clone(), rotation: pose.rotation.clone() };
}

function diskRadius(size) {
    return DISK.smallest + DISK.step * size;
}

// Height of the centre of a disk that lies on `level` other disks.
function diskHeight(level) {
    return TABLE.height + DISK.thickness / 2 + level * DISK.thickness;
}

// The palm carries the fingers and has no collisions of its own. A finger
// slides on a prismatic joint of the articulation along the X axis of the
// palm, inside the range of the gap; its joint position is its offset from
// the palm centre, and its velocity drive pushes with at most the grip force.
function addGripper(parts) {
    const rotation = parts.rotation;
    const along = function (x, y) { return new THREE.Vector3(x, y, 0).applyQuaternion(rotation); };
    const palmCenter = parts.toolEnd.clone().add(along(0, 0.10));
    const palm = parts.link('gripper-palm', parts.links.tool,
        { type: 'box', size: [GRIPPER_MAX_GAP + 2 * FINGER.width + 0.04, 0.10, 0.20], group: GROUP.finger, mask: 0 },
        palmCenter, rotation, 0.3, '#f0b429');
    parts.articulation.fixed(palm);
    const fingerOffset = (gripperCommand + FINGER.width) / 2;
    // The fingers start 0.10 m below the tool point, at the end of the flange.
    const fingerDrop = 0.06 + 0.10 + FINGER.length / 2;
    const xAxis = along(1, 0).normalize();
    const fingers = [-1, 1].map(function (side) {
        const body = parts.link(side < 0 ? 'finger-near' : 'finger-far', palm,
            { type: 'box', size: [FINGER.width, FINGER.length, FINGER.depth], friction: FINGER.friction,
                group: GROUP.finger, mask: GROUP.table | GROUP.disk, report: true, contactOffset: CONTACT_OFFSET },
            palmCenter.clone().add(along(side * fingerOffset, fingerDrop)), rotation, FINGER.mass,
            side < 0 ? '#f2c94c' : '#41b6c4');
        const reach = [GRIPPER_MIN_GAP, GRIPPER_MAX_GAP].map(function (gap) { return side * (gap + FINGER.width) / 2; });
        const record = parts.articulation.prismatic(body, xAxis,
            { min: Math.min(reach[0], reach[1]), max: Math.max(reach[0], reach[1]), force: gripForce }, side * fingerOffset);
        return { side: side, body: body, mesh: leftHandedView(body), record: record, contact: false, lastContactTick: -100000 };
    });
    return { palmBody: palm, palm: leftHandedView(palm), fingers: fingers };
}

function createRobot() {
    let gripper;
    const arm = buildSixAxisArm(world, group, JOINT_SPECS, toolJoints(PEG_X[1], TABLE.z, TRAVEL_HEIGHT), {
        filter: function (name) {
            return name === 'base' || name === 'rotating-base'
                ? { group: GROUP.arm, mask: GROUP.disk }
                : { group: GROUP.arm, mask: GROUP.world | GROUP.table | GROUP.disk };
        },
        extraLinks: function (parts) { gripper = addGripper(parts); }
    });
    arm.toolBody = arm.links.tool;
    arm.tool = leftHandedView(arm.links.tool);
    arm.palm = gripper.palm;
    arm.palmBody = gripper.palmBody;
    arm.fingers = gripper.fingers;
    return arm;
}

// A static body with its mesh.
function staticPart(name, position, shape, geometry, color) {
    const body = world.addStatic(name, position, new THREE.Quaternion(), [shape]);
    const mesh = new THREE.Mesh(geometry, material(color));
    mesh.position.copy(position);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    group.add(mesh);
    return body;
}

// The table with its three pegs, and the letters of the pegs on its front.
function createTable() {
    const bodies = [];
    const front = -TABLE.z;
    bodies.push(staticPart('table', new THREE.Vector3(0, TABLE.height / 2, front),
        { type: 'box', size: [TABLE.width, TABLE.height, TABLE.depth], friction: 0.8,
            group: GROUP.table, mask: GROUP.disk | GROUP.finger | GROUP.arm },
        new THREE.BoxGeometry(TABLE.width, TABLE.height, TABLE.depth), '#b9c4d2'));
    PEG_X.forEach(function (x, index) {
        // A capsule: the round top lets a disk that is a little off slide on.
        bodies.push(staticPart('peg-' + PEG_NAMES[index], new THREE.Vector3(x, TABLE.height + (PEG.height - PEG.radius) / 2, front),
            { type: 'capsule', radius: PEG.radius, height: PEG.height - PEG.radius, friction: 0.3,
                group: GROUP.table, mask: GROUP.disk | GROUP.finger | GROUP.arm },
            new THREE.CapsuleGeometry(PEG.radius, PEG.height - PEG.radius, 8, 24), '#5b6b80'));
        const label = document.createElement('canvas');
        label.width = 128;
        label.height = 128;
        const context = label.getContext('2d');
        context.fillStyle = '#233247';
        context.font = 'bold 96px system-ui, sans-serif';
        context.textAlign = 'center';
        context.fillText(PEG_NAMES[index], 64, 98);
        const texture = new THREE.CanvasTexture(label);
        texture.colorSpace = THREE.SRGBColorSpace;
        const plane = new THREE.Mesh(new THREE.PlaneGeometry(0.22, 0.22),
            new THREE.MeshBasicMaterial({ map: texture, transparent: true }));
        // The front of the table faces the camera: +Z in the mirrored scene.
        plane.position.set(x, TABLE.height - 0.16, front + TABLE.depth / 2 + 0.002);
        group.add(plane);
    });
    return { bodies: bodies };
}

// One disk: a ring mesh, a ring of boxes as its collision shape, and the mass
// properties of a solid ring.
function createDisk(size, level) {
    const outer = diskRadius(size);
    const half = DISK.thickness / 2;
    const bevel = 0.008;
    const profile = [
        [DISK.hole, -half + bevel], [DISK.hole + bevel, -half], [outer - bevel, -half], [outer, -half + bevel],
        [outer, half - bevel], [outer - bevel, half], [DISK.hole + bevel, half], [DISK.hole, half - bevel],
        [DISK.hole, -half + bevel]].map(function (point) { return new THREE.Vector2(point[0], point[1]); });
    const look = material(DISK_COLORS[size]);
    look.side = THREE.DoubleSide;
    const mesh = new THREE.Mesh(new THREE.LatheGeometry(profile, 48), look);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    group.add(mesh);
    // The corners of the boxes lie on the outer circle, and their inner
    // faces touch the circle of the hole.
    const angle = Math.PI / DISK.segments;
    const reach = outer * Math.cos(angle);
    const shapes = [];
    for (let k = 0; k < DISK.segments; k++) {
        const turn = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), 2 * angle * k);
        shapes.push({ type: 'box', size: [reach - DISK.hole, DISK.thickness, 2 * outer * Math.sin(angle)],
            offset: new THREE.Vector3((DISK.hole + reach) / 2, 0, 0).applyQuaternion(turn), rotation: turn,
            friction: DISK.friction, group: GROUP.disk,
            mask: GROUP.world | GROUP.table | GROUP.disk | GROUP.finger | GROUP.arm,
            report: true, contactOffset: CONTACT_OFFSET });
    }
    const mass = DISK.density * Math.PI * (outer * outer - DISK.hole * DISK.hole) * DISK.thickness;
    const body = world.addDynamic('disk-' + size, pointFromLeftHanded(new LeftHanded.Vector3(PEG_X[0], diskHeight(level), TABLE.z)),
        new THREE.Quaternion(), mass, shapes, [0.05, 0.3]);
    const square = outer * outer + DISK.hole * DISK.hole;
    setMassProperties(body, mass, new THREE.Vector3(
        mass * (3 * square + DISK.thickness * DISK.thickness) / 12, mass * square / 2,
        mass * (3 * square + DISK.thickness * DISK.thickness) / 12));
    body.actor.setSolverIterationCounts(DISK_ITERATIONS[0], DISK_ITERATIONS[1]);
    return { size: size, radius: outer, mass: mass, mesh: leftHandedView(body), body: body, object: mesh };
}

function disposeDisks() {
    for (const disk of disks || []) {
        viewer.hide(disk.body);
        world.removeBody(disk.body);
        group.remove(disk.object);
        disposeObject(disk.object);
    }
    disks = [];
}

// Builds the tower of `count` disks on peg A and forgets the game so far.
function resetPuzzle(count) {
    disposeDisks();
    diskCount = count;
    towers = Hanoi.start(count, 0);
    for (let size = count - 1; size >= 0; size--) {
        disks[size] = createDisk(size, count - 1 - size);
        if (shapesVisible) {
            viewer.show(disks[size].body);
        }
    }
    move = null;
    task = new HanoiTask({ enter: enterPhase });
    stats = { moves: 0, failures: stats ? stats.failures : 0, solved: stats ? stats.solved : 0,
        placementErrors: [], largestSlip: 0, largestToolError: 0 };
    message = '';
    gripperGap = GRIPPER_MAX_GAP;
    gripForce = OPEN_FORCE;
}

function createWorld() {
    world = new PhysicsWorld(-GRAVITY);
    group = new THREE.Group();
    stage.scene.add(group);
    motion = null;
    trackingLost = false;
    lastToolPosition = null;
    toolSpeed = 0;
    gripperGap = GRIPPER_MAX_GAP;
    gripperCommand = GRIPPER_MAX_GAP;
    gripperRate = 0;
    gripperCenter = 0;
    gripForce = OPEN_FORCE;
    robot = createRobot();
    table = createTable();
    table.bodies.push(world.addStatic('floor', new THREE.Vector3(0, -0.05, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [12, 0.10, 12], friction: 0.8, group: GROUP.world, mask: GROUP.disk | GROUP.arm }]));
    targetPose = toolPose(PEG_X[1], TABLE.z, TRAVEL_HEIGHT);
    viewer = new ShapeViewer(stage.scene);
    disks = [];
    stats = null;
    // Contact events with the disk of the current move refresh a tick stamp.
    // The contact flag follows from it once per physics step, with a short
    // hold so that solver noise cannot make it chatter.
    world.onContact(function (body, other, events) {
        if (!move || other !== move.disk.body || (!events.found && !events.persists)) {
            return;
        }
        for (const finger of robot.fingers) {
            if (body === finger.body) {
                finger.lastContactTick = physicsTicks;
            }
        }
    });
    world.before.push(control);
    world.after.push(function () { physicsTicks++; });
}

function getJointAngle(joint) {
    return Articulation.angle(joint.record);
}

function smootherstep(value) {
    const x = clamp(value, 0, 1);
    return x * x * x * (x * (6 * x - 15) + 10);
}

// Shortest time for a rest-to-rest quintic move within a speed and an
// acceleration limit (peak speed 1.875 d / T, peak acceleration 5.774 d / T^2).
function quinticSeconds(distance, speed, acceleration) {
    return Math.max(1.875 * distance / speed, Math.sqrt(5.774 * distance / acceleration));
}

function commandAngles() {
    return robot.joints.map(function (joint) { return joint.command; });
}

// Starts a straight move of the tool point to the height `height` over the
// point `over` ({ x, z }) of the table. The gripper keeps pointing down.
function moveTool(over, height, speed) {
    const from = RobotKinematics.forward(commandAngles());
    targetPose = toolPose(over.x, over.z, height);
    motion = {
        from: from.position.clone(),
        rotation: targetPose.rotation.clone(),
        to: targetPose.position.clone(),
        duration: Math.max(MOVE_MIN_SECONDS, quinticSeconds(
            LeftHanded.Vector3.Distance(from.position, targetPose.position), speed, LINEAR_ACCELERATION)),
        elapsed: 0
    };
}

// Advances the active move by one step: the IK follows the line from the
// last command.
function updateCommand(dt) {
    const previous = commandAngles();
    if (motion) {
        motion.elapsed = Math.min(motion.duration, motion.elapsed + dt);
        const progress = motion.elapsed / motion.duration;
        const result = InverseKinematics.solve(previous, {
            position: LeftHanded.Vector3.Lerp(motion.from, motion.to, smootherstep(progress)),
            rotation: motion.rotation
        }, JOINT_SPECS, TRACKING_IK);
        // If the line leaves the workspace the command holds its last pose.
        trackingLost = !result.converged;
        if (result.converged) {
            robot.joints.forEach(function (joint, index) {
                joint.command = clamp(result.angles[index], joint.spec.min, joint.spec.max);
            });
        }
        if (progress >= 1) {
            motion = null;
        }
    }
    robot.joints.forEach(function (joint, index) {
        joint.commandRate = (joint.command - previous[index]) / dt;
    });
}

function physicalToolPosition() {
    return robot.tool.position.add(rotate(new LeftHanded.Vector3(0, 0.08, 0), robot.tool.rotationQuaternion));
}

// Finger positions along the X axis of the palm, from the palm centre: the
// positions of the prismatic joints.
function fingerOffsets() {
    return robot.fingers.map(function (finger) { return Articulation.position(finger.record); });
}

// Distance between the two finger pads.
function getGripperGap() {
    const offsets = fingerOffsets();
    return offsets[1] - offsets[0] - FINGER.width;
}

function updateGripperMotors(dt) {
    // The gap command follows its target as a critically damped, rate-limited
    // second-order system, so the fingers start and stop smoothly.
    const acceleration = GRIPPER_RESPONSE * GRIPPER_RESPONSE * (gripperGap - gripperCommand) -
        2 * GRIPPER_RESPONSE * gripperRate;
    gripperRate = clamp(gripperRate + acceleration * dt, -GRIPPER_GAP_SPEED, GRIPPER_GAP_SPEED);
    gripperCommand += gripperRate * dt;
    const offsets = fingerOffsets();
    const center = (offsets[0] + offsets[1]) / 2;
    const centerRate = (center - gripperCenter) / dt;
    gripperCenter = center;
    // While squeezing, both finger motors sit at their force limit and the
    // disk could drift sideways with them. Biasing the two limits adds a net
    // centring force without changing the mean grip force.
    const squeezing = offsets[1] - offsets[0] - FINGER.width > gripperCommand + 0.005;
    const bias = squeezing ? clamp(CENTER_STIFFNESS * center + CENTER_DAMPING * centerRate,
        -0.8 * gripForce, 0.8 * gripForce) : 0;
    robot.fingers.forEach(function (finger, index) {
        const target = finger.side * (gripperCommand + FINGER.width) / 2;
        const velocity = clamp(finger.side * gripperRate / 2 + FINGER_GAIN * (target - offsets[index]),
            -GRIPPER_FINGER_SPEED, GRIPPER_FINGER_SPEED);
        Articulation.setTorque(finger.record, gripForce + finger.side * bias / 2);
        Articulation.setVelocity(finger.record, velocity);
    });
}

// Where the centre of a gripped disk belongs: straight under the tool point.
function gripPoint() {
    return physicalToolPosition().add(rotate(new LeftHanded.Vector3(0, GRASP_OFFSET, 0), robot.tool.rotationQuaternion));
}

// Where a disk is on the table. The robot uses this as a camera would give
// it: to grip a disk where it lies, and to put it down on the axis of a peg.
function diskPosition(disk) {
    const position = disk.mesh.position;
    return { x: position.x, z: position.z };
}

// Horizontal distance of a disk from the axis of a peg.
function axisOffset(disk, peg) {
    const position = disk.mesh.position;
    return Math.hypot(position.x - PEG_X[peg], position.z - TABLE.z);
}

// Distance of the tool point from where the joint commands put it.
function toolError() {
    return LeftHanded.Vector3.Distance(RobotKinematics.forward(commandAngles()).position, physicalToolPosition());
}

// Position of a disk in the frame of the palm.
function inPalm(disk) {
    return rotate(disk.mesh.position.subtract(robot.palm.position), robot.palm.rotationQuaternion.conjugate());
}

function taskContext() {
    const context = {
        ready: !motion && toolSpeed < READY_SPEED &&
            LeftHanded.Vector3.Distance(targetPose.position, physicalToolPosition()) < READY_POSITION,
        trackingLost: trackingLost,
        leftContact: robot.fingers[0].contact,
        rightContact: robot.fingers[1].contact,
        gripError: 0,
        slip: 0,
        settled: false
    };
    if (move) {
        const disk = move.disk;
        const position = disk.mesh.position;
        context.gripError = LeftHanded.Vector3.Distance(position, gripPoint());
        context.slip = move.anchor ? LeftHanded.Vector3.Distance(inPalm(disk), move.anchor) : 0;
        context.settled = axisOffset(disk, move.to) < SETTLE.axis &&
            Math.abs(position.y - move.restHeight) < SETTLE.height &&
            bodyVelocity(disk.body).length() < SETTLE.speed;
    }
    return context;
}

// Starts the motion of a phase of the current move.
function enterPhase(phase) {
    const disk = move.disk;
    if (phase === 'CLEAR') {
        // Straight up from wherever the tool is, before it travels.
        moveTool(move.start, TRAVEL_HEIGHT, VERTICAL_SPEED);
    } else if (phase === 'APPROACH') {
        gripperGap = 2 * disk.radius + APPROACH_MARGIN;
        gripForce = OPEN_FORCE;
        moveTool(move.pick, TRAVEL_HEIGHT, TRAVEL_SPEED);
    } else if (phase === 'DESCEND') {
        moveTool(move.pick, move.pickHeight, VERTICAL_SPEED);
    } else if (phase === 'CLOSE') {
        gripperGap = GRIPPER_MIN_GAP;
        gripForce = SCENARIOS.find(function (entry) { return entry.key === scenario; }).gripForce;
    } else if (phase === 'LIFT') {
        // From here on the disk should keep its place between the fingers.
        move.anchor = inPalm(disk);
        moveTool(move.pick, TRAVEL_HEIGHT, VERTICAL_SPEED);
    } else if (phase === 'TRANSFER') {
        moveTool(move.place, TRAVEL_HEIGHT, TRAVEL_SPEED);
    } else if (phase === 'ALIGN') {
        // The disk hangs a little beside the peg: the fingers do not centre
        // it along the row, and the arm yields. The tool moves by what the
        // disk is off.
        const seen = diskPosition(disk);
        move.place = { x: move.place.x + PEG_X[move.to] - seen.x, z: move.place.z + TABLE.z - seen.z };
        moveTool(move.place, TRAVEL_HEIGHT, PLACE_SPEED);
    } else if (phase === 'LOWER') {
        moveTool(move.place, move.placeHeight + PRE_PLACE_HEIGHT, VERTICAL_SPEED);
    } else if (phase === 'PLACE') {
        moveTool(move.place, move.placeHeight, PLACE_SPEED);
    } else if (phase === 'RELEASE') {
        gripperGap = 2 * disk.radius + APPROACH_MARGIN;
        gripForce = OPEN_FORCE;
    } else if (phase === 'RETREAT') {
        // The disk rests on its peg: the move counts.
        towers = Hanoi.move(towers, move.from, move.to);
        stats.moves++;
        stats.placementErrors.push(axisOffset(disk, move.to));
        stats.largestSlip = Math.max(stats.largestSlip, task.largestSlip);
        moveTool(move.place, TRAVEL_HEIGHT, VERTICAL_SPEED);
    } else if (phase === 'DONE') {
        finishMove();
    } else if (phase === 'FAILED') {
        solving = false;
        stats.failures++;
        message = 'Failed: ' + task.failure + '.';
        gripperGap = GRIPPER_MAX_GAP;
        gripForce = OPEN_FORCE;
        motion = null;
        demoWait = DEMO_HOLD_SECONDS;
    }
}

// Starts the move of the top disk of `from` to `to`. Returns false for a
// move that the puzzle does not allow, or while another move runs.
function beginMove(from, to) {
    if (task.busy || task.phase === 'FAILED' || !Hanoi.legal(towers, from, to)) {
        return false;
    }
    const tool = RobotKinematics.forward(commandAngles()).position;
    const disk = disks[Hanoi.top(towers, from)];
    move = {
        from: from,
        to: to,
        disk: disk,
        anchor: null,
        // Where the tool is now, to rise from there if it is low.
        start: { x: tool.x, z: tool.z },
        // The gripper comes down around the disk where it lies, not where
        // the peg is.
        pick: diskPosition(disk),
        place: { x: PEG_X[to], z: TABLE.z },
        pickHeight: diskHeight(towers[from].length - 1) + GRASP_OFFSET,
        placeHeight: diskHeight(towers[to].length) + GRASP_OFFSET + RELEASE_CLEARANCE,
        restHeight: diskHeight(towers[to].length)
    };
    message = '';
    task.begin(tool.y < TRAVEL_HEIGHT - 0.01);
    return true;
}

// The next move of the shortest solution from the present towers.
function solveNext() {
    const plan = Hanoi.solve(towers, TARGET_PEG);
    return plan.length > 0 && beginMove(plan[0][0], plan[0][1]);
}

function finishMove() {
    if (Hanoi.solved(towers, TARGET_PEG)) {
        solving = false;
        stats.solved++;
        message = 'Solved in ' + stats.moves + ' moves (minimum ' + Hanoi.minimumMoves(diskCount) + ').';
        demoWait = DEMO_HOLD_SECONDS;
    } else if (solving) {
        solveNext();
    }
}

function control(dt) {
    for (const finger of robot.fingers) {
        finger.contact = physicsTicks - finger.lastContactTick <= CONTACT_HOLD_TICKS;
    }
    const toolPosition = physicalToolPosition();
    toolSpeed = lastToolPosition ? LeftHanded.Vector3.Distance(toolPosition, lastToolPosition) / dt : 0;
    lastToolPosition = toolPosition;
    if (task.busy) {
        stats.largestToolError = Math.max(stats.largestToolError, toolError());
        task.update(dt, taskContext());
    } else if (autoDemo) {
        // Auto Demo solves the puzzle, shows the result and starts again.
        demoWait -= dt;
        if (demoWait <= 0) {
            if (stats.moves > 0 || task.phase === 'FAILED') {
                resetPuzzle(DEFAULTS.disks);
            }
            solving = true;
            solveNext();
        }
    }
    updateCommand(dt);
    for (const joint of robot.joints) {
        const error = (joint.command - getJointAngle(joint)) * DEG;
        Articulation.setVelocity(joint.record, clamp(
            joint.commandRate * DEG + JOINT_GAIN * error, -JOINT_MAX_SPEED, JOINT_MAX_SPEED));
    }
    updateGripperMotors(dt);
}

const PHASE_NAMES = {
    IDLE: 'Waiting', CLEAR: 'Rising', APPROACH: 'To the source peg', DESCEND: 'Down around the disk',
    CLOSE: 'Closing the fingers', LIFT: 'Lifting the disk', TRANSFER: 'To the target peg',
    ALIGN: 'Aligning the disk with the peg', LOWER: 'Down over the peg', PLACE: 'Placing', RELEASE: 'Releasing', RETREAT: 'Rising',
    DONE: 'Move finished', FAILED: 'Failed'
};

function towersText() {
    return towers.map(function (peg, index) {
        return PEG_NAMES[index] + ': ' + (peg.length ? peg.map(function (size) { return size + 1; }).join(' ') : '–');
    }).join('   ');
}

function updateReadouts() {
    if (!robot || !stats) {
        return;
    }
    if (!Number.isFinite(robot.tool.position.x + getJointAngle(robot.joints[0]))) {
        reportError(new Error('Non-finite physics state. Reload the page to restart.'));
        return;
    }
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    const errors = stats.placementErrors;
    text('demo-stage', autoDemo ? 'Solving ' + diskCount + ' disks, then starting again' : 'Manual');
    text('moves', stats.moves + ' of at least ' + Hanoi.minimumMoves(diskCount));
    text('towers', towersText());
    text('current-move', move && task.busy
        ? 'Disk ' + (move.disk.size + 1) + ': ' + PEG_NAMES[move.from] + ' to ' + PEG_NAMES[move.to] : '–');
    text('phase', PHASE_NAMES[task.phase]);
    text('result', message || '–');
    text('counts', stats.solved + ' / ' + stats.failures);
    text('gap', (getGripperGap() * 1000).toFixed(0) + ' mm');
    text('contacts', robot.fingers.map(function (finger) { return finger.contact ? 'contact' : 'none'; }).join(' / '));
    text('grip-error', (task.largestSlip * 1000).toFixed(1) + ' mm');
    text('tool-error', (toolError() * 1000).toFixed(1) + ' mm');
    text('placement', errors.length ? (errors[errors.length - 1] * 1000).toFixed(1) + ' mm' : '–');
    text('time', (physicsTicks * TIME_STEP).toFixed(2) + ' s' + (paused ? ' (paused)' : ''));
    syncButtons();
}

// The buttons of the manual mode work while no move is running.
function syncButtons() {
    const idle = !autoDemo && !task.busy && task.phase !== 'FAILED';
    const unsolved = !Hanoi.solved(towers, TARGET_PEG);
    document.getElementById('solve').disabled = !idle || !unsolved || solving;
    document.getElementById('next').disabled = !idle || !unsolved;
    document.getElementById('move').disabled = !idle ||
        !Hanoi.legal(towers, Number(document.getElementById('from').value), Number(document.getElementById('to').value));
    document.getElementById('restart').disabled = autoDemo;
    for (const id of ['disks', 'scenario', 'from', 'to']) {
        document.getElementById(id).disabled = autoDemo;
    }
}

function setDemo(enabled) {
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    if (enabled) {
        // The demo starts over with its own puzzle.
        scenario = DEFAULTS.scenario;
        document.getElementById('scenario').value = scenario;
        document.getElementById('disks').value = DEFAULTS.disks;
        resetPuzzle(DEFAULTS.disks);
        demoWait = 0.5;
    }
    // Without the demo the running move still ends, and nothing follows it.
    solving = false;
    syncButtons();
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

function physicsBodies() {
    return robot.bodies.concat(table.bodies, disks.map(function (disk) { return disk.body; }));
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const body of physicsBodies()) {
        if (visible) {
            viewer.show(body);
        } else {
            viewer.hide(body);
        }
    }
}

function draw() {
    for (const entry of robot.meshes) {
        syncObject(entry.body.actor, entry.mesh);
    }
    for (const disk of disks) {
        syncObject(disk.body.actor, disk.object);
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

function resetSimulation() {
    disposeDisks();
    viewer.dispose();
    stage.scene.remove(group);
    disposeObject(group);
    world.release();
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    createWorld();
    syncControls();
}

function syncControls() {
    document.getElementById('shapes').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    document.getElementById('from').value = 0;
    document.getElementById('to').value = 2;
    shapesVisible = true;
    setDemo(true);
    setPhysicsShapes(true);
    draw();
}

function setupControls() {
    const count = document.getElementById('disks');
    for (let number = MIN_DISKS; number <= MAX_DISKS; number++) {
        count.add(new Option(number + ' disks (' + Hanoi.minimumMoves(number) + ' moves)', number));
    }
    count.addEventListener('change', function () { resetPuzzle(Number(count.value)); });
    const scenarios = document.getElementById('scenario');
    for (const entry of SCENARIOS) {
        scenarios.add(new Option(entry.name, entry.key));
    }
    scenarios.addEventListener('change', function () { scenario = scenarios.value; });
    for (const id of ['from', 'to']) {
        PEG_NAMES.forEach(function (name, index) {
            document.getElementById(id).add(new Option('Peg ' + name, index));
        });
        document.getElementById(id).addEventListener('change', syncButtons);
    }
    document.getElementById('move').addEventListener('click', function () {
        solving = false;
        beginMove(Number(document.getElementById('from').value), Number(document.getElementById('to').value));
    });
    document.getElementById('next').addEventListener('click', function () {
        solving = false;
        solveNext();
    });
    document.getElementById('solve').addEventListener('click', function () {
        solving = true;
        solveNext();
    });
    document.getElementById('restart').addEventListener('click', function () { resetPuzzle(diskCount); });
    document.getElementById('demo').addEventListener('change', function (event) { setDemo(event.target.checked); });
    document.getElementById('shapes').addEventListener('change', function (event) { setPhysicsShapes(event.target.checked); });
    document.getElementById('pause').addEventListener('click', function () { setPaused(!paused); });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', resetSimulation);
    syncControls();
}

// The state and functions that tests/threejs-physx/tower_of_hanoi.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    GRAVITY: GRAVITY,
    JOINT_SPECS: JOINT_SPECS,
    TABLE: TABLE,
    PEG: PEG,
    PEG_X: PEG_X,
    DISK: DISK,
    MAX_DISKS: MAX_DISKS,
    FINGER_TIP: FINGER_TIP,
    GRASP_OFFSET: GRASP_OFFSET,
    TRAVEL_HEIGHT: TRAVEL_HEIGHT,
    GRIPPER_MIN_GAP: GRIPPER_MIN_GAP,
    GRIPPER_MAX_GAP: GRIPPER_MAX_GAP,
    APPROACH_MARGIN: APPROACH_MARGIN,
    TARGET_PEG: TARGET_PEG,
    DEFAULTS: DEFAULTS,
    DEMO_HOLD_SECONDS: DEMO_HOLD_SECONDS,
    Articulation: Articulation,
    get robot() { return robot; },
    get world() { return world; },
    get task() { return task; },
    get towers() { return towers; },
    get disks() { return disks; },
    get stats() { return stats; },
    get solving() { return solving; },
    get autoDemo() { return autoDemo; },
    get paused() { return paused; },
    get message() { return message; },
    get physicsTicks() { return physicsTicks; },
    get diskCount() { return diskCount; },
    get scenario() { return scenario; },
    get shapesVisible() { return shapesVisible; },
    rotate: rotate,
    toolJoints: toolJoints,
    diskHeight: diskHeight,
    diskRadius: diskRadius,
    axisOffset: axisOffset,
    beginMove: beginMove,
    setDemo: setDemo,
    setPhysicsShapes: setPhysicsShapes,
    resetSimulation: resetSimulation,
    updateReadouts: updateReadouts,
    startLoop: startLoop,
    stopLoop: stopLoop,
    advanceFrame: function (milliseconds) { world.advance(milliseconds); },
    draw: draw,
    get stage() { return stage; },
    // The moment of inertia of a disk about its axis (kg m^2) as PhysX holds
    // it, and the turn of its principal axes (identity for a ring).
    diskInertia: function (disk) {
        const moments = disk.body.actor.getMassSpaceInertiaTensor();
        const pose = disk.body.actor.getCMassLocalPose();
        return { axis: moments.y, rotationW: pose.q.w };
    },
    // Moves a disk by (dx, dz) in the left-handed frame of the Babylon.js sample.
    shiftDisk: function (disk, dx, dz) {
        shiftBody(disk.body, pointFromLeftHanded(new LeftHanded.Vector3(dx, 0, dz)));
    },
    // The closest hit of a ray between two left-handed points, or null.
    raycast: function (from, to) {
        const hit = world.raycast(pointFromLeftHanded(from), pointFromLeftHanded(to));
        return hit ? pointToLeftHanded(hit.point) : null;
    },
    counts: function () {
        return [shapeCount(), physicsBodies().length, objectCount(stage.scene), viewer.entries.size];
    }
};

async function init() {
    // The camera stands in front of the table, with the robot behind it.
    stage = createStage(canvas, { alpha: -Math.PI / 2 - 0.85, beta: 1.18, radius: 5.0, maxDistance: 14,
        target: pointFromLeftHanded(new LeftHanded.Vector3(0, 1.0, -0.85)) });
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
