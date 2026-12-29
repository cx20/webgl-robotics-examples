import * as pc from 'playcanvas';
import {
    AMMO_URLS, PLAYCANVAS_VERSION, FixedStepLoop, configurePhysics, createApp,
    createBoxBody, createFixed, createShapeOverlay, destroyEntity, destroyMaterial, loadAmmo,
    material, sliderForceLimit,
    useTwoFrictionDirections
} from '../ammo-common.js?v=20261202b';
import { DEG, LeftHanded, RobotKinematics, rotateVector } from './kinematics.js';
import { InverseKinematics } from './inverse_kinematics.js';
import { Hanoi } from './hanoi_solver.js';
import { HanoiTask } from './hanoi_task.js?v=20261130o';
import {
    GROUP, alignX, clamp, createArm, createBox, createCylinder, createSlider,
    driveRobotMotors, fromPcQuaternion, fromPcVector, getJointAngle,
    physicalToolPose, setFilter, syncArmVisuals, toPcVector
} from './arm.js?v=20261202b';

const TIME_STEP = 1 / 240;
const GRAVITY = -9.81;
const JOINT_SPECS = [
    { name: 'J1', label: 'Base yaw', min: -150, max: 150, home: 0, torque: 160, speed: 45, color: '#387ace', axis: 'y' },
    { name: 'J2', label: 'Shoulder pitch', min: -80, max: 80, home: -25, torque: 320, speed: 40, color: '#e89538', axis: 'z' },
    { name: 'J3', label: 'Elbow pitch', min: -135, max: 135, home: 60, torque: 300, speed: 45, color: '#20a69a', axis: 'z' },
    { name: 'J4', label: 'Wrist yaw', min: -170, max: 170, home: 20, torque: 60, speed: 60, color: '#7356c5', axis: 'y' },
    { name: 'J5', label: 'Wrist pitch', min: -120, max: 120, home: 25, torque: 80, speed: 60, color: '#d14f7f', axis: 'z' },
    { name: 'J6', label: 'Wrist roll', min: -170, max: 170, home: 0, torque: 30, speed: 75, color: '#c77f16', axis: 'y' }
];
const JOINT_GAIN = 16;
const JOINT_MAX_SPEED = 2.5;
const TRAVEL_SPEED = 0.85;
const VERTICAL_SPEED = 0.6;
const PLACE_SPEED = 0.10;
const LINEAR_ACCELERATION = 2.0;
const MOVE_MIN_SECONDS = 0.25;
const TRACKING_IK = {
    maxIterations: 12, damping: 0.05, maxStepDegrees: 5,
    positionTolerance: 0.00002, orientationTolerance: 0.002 * DEG, multiStart: false
};
const READY_POSITION = 0.055;
const READY_SPEED = 0.03;
const TABLE = { z: -1.30, width: 2.05, depth: 0.72, height: 0.50 };
const PEG = { radius: 0.03, height: 0.36 };
const PEG_X = [-0.64, 0, 0.64];
const PEG_NAMES = ['A', 'B', 'C'];
const TARGET_PEG = 2;
const DISK = {
    thickness: 0.06, hole: 0.065, smallest: 0.12, step: 0.035,
    density: 84, segments: 24, friction: 0.8
};
const DISK_COLORS = ['#d64b4b', '#e89538', '#d8b52a', '#20a69a', '#387ace'];
const MIN_DISKS = 3;
const MAX_DISKS = 3;
const FINGER = { width: 0.06, length: 0.30, depth: 0.16, mass: 0.15, friction: 1.0 };
const GRIPPER_MIN_GAP = 0.18;
const GRIPPER_MAX_GAP = 0.60;
const GRIPPER_GAP_SPEED = 0.5;
const GRIPPER_FINGER_SPEED = 0.25;
const GRIPPER_RESPONSE = 12;
const FINGER_GAIN = 10;
const CENTER_STIFFNESS = 3000;
const CENTER_DAMPING = 40;
const CONTACT_HOLD_TICKS = 120;
const GRIP_FORCE = 35;
const OPEN_FORCE = 35;
const APPROACH_MARGIN = 0.06;
const FINGER_TIP = 0.10 + FINGER.length;
const TIP_CLEARANCE = 0.015;
const GRASP_OFFSET = FINGER_TIP - (DISK.thickness / 2 - TIP_CLEARANCE);
const TRAVEL_CLEARANCE = 0.05;
const TRAVEL_HEIGHT = TABLE.height + PEG.height + TRAVEL_CLEARANCE +
    DISK.thickness / 2 + GRASP_OFFSET;
const PRE_PLACE_HEIGHT = 0.05;
const RELEASE_CLEARANCE = 0.004;
const SETTLE = { axis: 0.03, height: 0.012, speed: 0.03 };
const SCENARIOS = [
    { key: 'normal', name: 'Normal', gripForce: GRIP_FORCE },
    { key: 'weak-grip', name: 'Weak grip (1.5 N)', gripForce: 1.5 }
];
const DEFAULTS = { disks: 3, scenario: 'normal' };
const DEMO_HOLD_SECONDS = 3;
const PHASE_NAMES = {
    IDLE: 'Waiting', CLEAR: 'Rising', APPROACH: 'To the source peg',
    DESCEND: 'Down around the disk', CLOSE: 'Closing the fingers',
    LIFT: 'Lifting the disk', TRANSFER: 'To the target peg',
    ALIGN: 'Aligning the disk with the peg', LOWER: 'Down over the peg',
    PLACE: 'Placing', RELEASE: 'Releasing', RETREAT: 'Rising',
    DONE: 'Move finished', FAILED: 'Failed'
};

const canvas = document.getElementById('c');
const materials = {};
let app;
let device;
let camera;
let floor;
let worldRoot;
let robot;
let table;
let disks = [];
let diskCount = DEFAULTS.disks;
let scenario = DEFAULTS.scenario;
let towers = [];
let task;
let move = null;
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
let loop;
let manualMode = false;
let resizeObserver;

function reportError(error) {
    console.error(error);
    const element = document.getElementById('error');
    element.textContent = 'Simulation error: ' + error.message;
    element.hidden = false;
    document.getElementById('controls').disabled = true;
    loop?.stop();
}

function createMaterials() {
    Object.assign(materials, {
        floor: material(device, '#8c96a3'),
        base: material(device, '#48576b'),
        j1: material(device, '#387ace'),
        j2: material(device, '#e89538'),
        j3: material(device, '#20a69a'),
        j4: material(device, '#7356c5'),
        j5: material(device, '#d14f7f'),
        j6: material(device, '#c77f16'),
        tool: material(device, '#65758c'),
        shape: material(device, '#ffffff', { wireframe: true }),
        table: material(device, '#b9c4d2'),
        peg: material(device, '#5b6b80'),
        palm: material(device, '#f0b429'),
        left: material(device, '#f2c94c'),
        right: material(device, '#41b6c4')
    });
    DISK_COLORS.forEach((value, index) => {
        materials['disk' + index] = material(device, value);
    });
}

function setupStage() {
    app.scene.ambientLight = new pc.Color(0.42, 0.42, 0.42);
    const light = new pc.Entity('sun');
    light.addComponent('light', {
        type: 'directional', color: pc.Color.WHITE, intensity: 0.95,
        castShadows: true, shadowBias: 0.2, shadowDistance: 14,
        normalOffsetBias: 0.03, shadowResolution: 1024
    });
    light.setEulerAngles(45, 35, 0);
    app.root.addChild(light);
    camera = new pc.Entity('camera');
    camera.addComponent('camera', {
        clearColor: new pc.Color(0.97, 0.98, 0.99), farClip: 100
    });
    app.root.addChild(camera);
    floor = createBoxBody(app, app.root, {
        name: 'floor', size: new pc.Vec3(12, 0.1, 12),
        position: new pc.Vec3(0, -0.05, 0), mass: 0, friction: 0.8,
        material: materials.floor, castShadows: false
    });
    setFilter(floor, GROUP.world, GROUP.object | GROUP.gripper | GROUP.arm);
    // The ArcRotateCamera of the Babylon.js sample (alpha -PI / 2 - 0.85,
    // beta 1.18, radius 5, target (0, 1, -0.85)) with Z mirrored: the camera
    // stands in front of the table, with the robot behind it.
    const target = toPcVector(new LeftHanded.Vector3(0, 1.0, -0.85));
    let yaw = -0.85 / DEG, elevation = 90 - 1.18 / DEG, distance = 5.0;
    let dragging = false, lastX = 0, lastY = 0;
    const update = () => {
        const azimuth = yaw * DEG, pitch = elevation * DEG;
        camera.setPosition(
            target.x + distance * Math.sin(azimuth) * Math.cos(pitch),
            target.y + distance * Math.sin(pitch),
            target.z + distance * Math.cos(azimuth) * Math.cos(pitch));
        camera.lookAt(target);
    };
    canvas.addEventListener('pointerdown', event => {
        dragging = true; lastX = event.clientX; lastY = event.clientY;
        canvas.setPointerCapture(event.pointerId);
    });
    canvas.addEventListener('pointermove', event => {
        if (!dragging) return;
        yaw -= (event.clientX - lastX) * 0.35;
        elevation = clamp(elevation + (event.clientY - lastY) * 0.2, -5, 80);
        lastX = event.clientX; lastY = event.clientY; update();
    });
    const stop = () => { dragging = false; };
    canvas.addEventListener('pointerup', stop);
    canvas.addEventListener('pointercancel', stop);
    canvas.addEventListener('wheel', event => {
        event.preventDefault();
        distance = clamp(distance * Math.exp(event.deltaY * 0.001), 2.5, 14);
        update();
    }, { passive: false });
    update();
}

function toolJoints(x, z, height) {
    const links = RobotKinematics.linkOffsets;
    const upper = links[1].y;
    const forearm = links[2].y + links[3].y;
    const radius = Math.hypot(x, z);
    const rise = height + links[4].y + links[5].y -
        (RobotKinematics.base.y + links[0].y);
    const cosine = (radius * radius + rise * rise - upper * upper - forearm * forearm) /
        (2 * upper * forearm);
    if (Math.abs(cosine) > 1) throw new Error('The tool cannot reach the peg.');
    const elbow = Math.acos(cosine);
    const shoulder = Math.atan2(radius, rise) -
        Math.atan2(forearm * Math.sin(elbow), upper + forearm * Math.cos(elbow));
    const yaw = Math.atan2(z, -x) / DEG;
    return [yaw, shoulder / DEG, elbow / DEG, 0,
        180 - (shoulder + elbow) / DEG, yaw + 90];
}

function toolPose(x, z, height) {
    return RobotKinematics.forward(toolJoints(x, z, height));
}

function diskRadius(size) {
    return DISK.smallest + DISK.step * size;
}

function diskHeight(level) {
    return TABLE.height + DISK.thickness / 2 + level * DISK.thickness;
}

// The wireframe of the collision shape of a body. It follows the body with
// the wireframes of the arm.
function addShape(body, type, size) {
    const overlay = createShapeOverlay(app, worldRoot, Object.assign({
        name: body.name + '-shape', type: type, material: materials.shape
    }, type === 'capsule' ? size : { scale: size }));
    robot.overlays.push({ entity: overlay, source: body });
}

function addGripper() {
    const toolRotation = robot.tool.getRotation().clone();
    const palmCenter = robot.toolEnd.clone().add(
        toolRotation.transformVector(new pc.Vec3(0, 0.10, 0)));
    const palm = createBox(worldRoot, 'gripper-palm',
        new pc.Vec3(GRIPPER_MAX_GAP + 2 * FINGER.width + 0.04, 0.10, 0.20),
        palmCenter, toolRotation, 0.3, { app, material: materials.palm });
    setFilter(palm, GROUP.gripper, 0);
    const palmFixed = createFixed(worldRoot, {
        name: 'palm-fixed', position: robot.toolEnd, rotation: toolRotation,
        entityA: palm, entityB: robot.tool
    });
    const axis = toolRotation.transformVector(new pc.Vec3(1, 0, 0));
    const fingerOffset = (gripperCommand + FINGER.width) / 2;
    const fingerDrop = 0.06 + 0.10 + FINGER.length / 2;
    const fingers = [-1, 1].map(side => {
        const offset = side * fingerOffset;
        const position = palmCenter.clone().add(
            toolRotation.transformVector(new pc.Vec3(offset, fingerDrop, 0)));
        const body = createBox(worldRoot, side < 0 ? 'finger-near' : 'finger-far',
            new pc.Vec3(FINGER.width, FINGER.length, FINGER.depth),
            position, toolRotation, FINGER.mass, {
                app, material: side < 0 ? materials.left : materials.right,
                friction: FINGER.friction
            });
        setFilter(body, GROUP.gripper, GROUP.table | GROUP.object);
        const reach = [GRIPPER_MIN_GAP, GRIPPER_MAX_GAP].map(
            gap => side * (gap + FINGER.width) / 2);
        const slider = createSlider(worldRoot, {
            name: body.name + '-slider', position, rotation: alignX(axis),
            entityA: palm, entityB: body,
            limitMin: Math.min(...reach) - offset,
            limitMax: Math.max(...reach) - offset,
            maxMotorForce: sliderForceLimit(gripForce, TIME_STEP)
        });
        return { side, body, slider, contact: false, lastContactTick: -100000 };
    });
    robot.bodies.push(palm, ...fingers.map(finger => finger.body));
    addShape(palm, 'box', new pc.Vec3(GRIPPER_MAX_GAP + 2 * FINGER.width + 0.04, 0.10, 0.20));
    for (const finger of fingers) {
        addShape(finger.body, 'box', new pc.Vec3(FINGER.width, FINGER.length, FINGER.depth));
    }
    robot.jointEntities.push(palmFixed, ...fingers.map(finger => finger.slider));
    return { palm, palmBody: palm, fingers };
}

function createRobot() {
    robot = createArm({
        app, root: worldRoot,
        specs: JOINT_SPECS,
        angles: toolJoints(PEG_X[1], TABLE.z, TRAVEL_HEIGHT),
        materials, toolMass: 0.3,
        filter(name, body) {
            setFilter(body, GROUP.arm, GROUP.world | GROUP.table | GROUP.object);
        }
    });
    robot.gripper = addGripper();
    return robot;
}

function createStaticBox(name, size, position, mat, filter) {
    const body = createBox(worldRoot, name, size, position, new pc.Quat(), 0,
        { app, material: mat, friction: 0.8 });
    setFilter(body, filter.group, filter.mask);
    return body;
}

function createTable() {
    const bodies = [];
    bodies.push(createStaticBox('table',
        new pc.Vec3(TABLE.width, TABLE.height, TABLE.depth),
        toPcVector(new LeftHanded.Vector3(0, TABLE.height / 2, TABLE.z)), materials.table,
        { group: GROUP.table, mask: GROUP.object | GROUP.gripper | GROUP.arm }));
    addShape(bodies[0], 'box', new pc.Vec3(TABLE.width, TABLE.height, TABLE.depth));
    for (let index = 0; index < PEG_X.length; index++) {
        const peg = new pc.Entity('peg-' + PEG_NAMES[index]);
        peg.setPosition(toPcVector(new LeftHanded.Vector3(
            PEG_X[index], TABLE.height + PEG.height / 2, TABLE.z)));
        peg.addComponent('render', { type: 'cylinder', material: materials.peg });
        peg.setLocalScale(PEG.radius * 2, PEG.height, PEG.radius * 2);
        peg.addComponent('collision', {
            type: 'capsule', radius: PEG.radius, height: PEG.height, axis: 1
        });
        peg.addComponent('rigidbody', { type: 'static', friction: 0.3 });
        worldRoot.addChild(peg);
        setFilter(peg, GROUP.table, GROUP.object | GROUP.gripper | GROUP.arm);
        bodies.push(peg);
        addShape(peg, 'capsule', { radius: PEG.radius, height: PEG.height });
    }
    return { bodies };
}

function createDisk(size, level) {
    const outer = diskRadius(size);
    const halfStep = Math.PI / DISK.segments;
    const reach = outer * Math.cos(halfStep);
    const body = new pc.Entity('disk-' + size);
    body.setPosition(toPcVector(new LeftHanded.Vector3(PEG_X[0], diskHeight(level), TABLE.z)));
    worldRoot.addChild(body);
    const overlays = [];
    for (let index = 0; index < DISK.segments; index++) {
        const angle = 2 * halfStep * index;
        const radial = (DISK.hole + reach) / 2;
        const sizeVector = new pc.Vec3(
            reach - DISK.hole, DISK.thickness, 2 * outer * Math.sin(halfStep));
        // A turn about +Y takes +X to (cos, 0, -sin): the piece lies along
        // its radius.
        const rotation = new pc.Quat().setFromAxisAngle(pc.Vec3.UP, angle / DEG);
        const position = rotation.transformVector(new pc.Vec3(radial, 0, 0));
        const piece = new pc.Entity('disk-' + size + '-piece-' + index);
        piece.setLocalPosition(position);
        piece.setLocalRotation(rotation);
        piece.setLocalScale(sizeVector);
        piece.addComponent('render', {
            type: 'box', material: materials['disk' + size]
        });
        piece.addComponent('collision', {
            type: 'box',
            halfExtents: new pc.Vec3(sizeVector.x / 2, sizeVector.y / 2, sizeVector.z / 2)
        });
        body.addChild(piece);
        const overlay = new pc.Entity('disk-' + size + '-shape-' + index);
        overlay.setLocalPosition(position);
        overlay.setLocalRotation(rotation);
        overlay.setLocalScale(sizeVector);
        overlay.addComponent('render', { type: 'box', material: materials.shape });
        overlay.render.renderStyle = pc.RENDERSTYLE_WIREFRAME;
        overlay.render.castShadows = false;
        overlay.render.receiveShadows = false;
        body.addChild(overlay);
        overlays.push(overlay);
    }
    const mass = DISK.density * Math.PI *
        (outer * outer - DISK.hole * DISK.hole) * DISK.thickness;
    body.addComponent('collision', { type: 'compound' });
    body.addComponent('rigidbody', {
        type: 'dynamic', mass, friction: DISK.friction, restitution: 0,
        linearDamping: 0.06, angularDamping: 0.3
    });
    setFilter(body, GROUP.object, GROUP.world | GROUP.table | GROUP.object |
        GROUP.gripper | GROUP.arm);
    body.rigidbody.on('contact', result => {
        if (move && move.disk.body === body) {
            for (const finger of robot.gripper.fingers) {
                if (result.other === finger.body) finger.lastContactTick = physicsTicks;
            }
        }
    });
    return { size, radius: outer, mass, body, overlays };
}

function disposeDisks() {
    for (const disk of disks) destroyEntity(disk.body);
    disks = [];
}

function resetPuzzle(count) {
    disposeDisks();
    diskCount = count;
    towers = Hanoi.start(count, 0);
    for (let size = count - 1; size >= 0; size--) {
        disks[size] = createDisk(size, count - 1 - size);
    }
    move = null;
    shareContactForces(false);
    task = new HanoiTask({ enter: enterPhase });
    stats = {
        moves: 0, failures: stats ? stats.failures : 0,
        solved: stats ? stats.solved : 0, placementErrors: [],
        largestSlip: 0, largestToolError: 0
    };
    message = '';
    gripperGap = GRIPPER_MAX_GAP;
    gripperCommand = GRIPPER_MAX_GAP;
    gripperRate = 0;
    gripperCenter = 0;
    gripForce = OPEN_FORCE;
    setPhysicsShapes(shapesVisible);
}

// A finger touches the flat side of a disk at four corners, and nothing says
// how its force is shared between them. Bullet starts each step from the forces
// of the last one and always solves the contacts in the same order, so the
// force could stay on one corner of each finger. The disk then swung about
// these two points as on a hinge, and in the weak grip the first disk fell in
// some runs, depending on what had happened before. Without that start and
// with a random order the corners share the force. This is on only while a
// disk hangs in the gripper: with a whole tower awake it takes too long. The
// word that holds the solver mode is checked in useTwoFrictionDirections().
const SOLVER_RANDOM_ORDER = 1;
const SOLVER_WARM_STARTING = 4;
const HANGING_PHASES = ['LIFT', 'TRANSFER', 'ALIGN', 'LOWER', 'PLACE'];

function shareContactForces(on) {
    const mode = (Ammo.getPointer(app.systems.rigidbody.dynamicsWorld.getSolverInfo()) >> 2) + 16;
    Ammo.HEAP32[mode] = on
        ? Ammo.HEAP32[mode] & ~SOLVER_WARM_STARTING | SOLVER_RANDOM_ORDER
        : Ammo.HEAP32[mode] & ~SOLVER_RANDOM_ORDER | SOLVER_WARM_STARTING;
}

function createWorld() {
    worldRoot = new pc.Entity('tower-of-hanoi-world');
    app.root.addChild(worldRoot);
    motion = null;
    trackingLost = false;
    lastToolPosition = null;
    toolSpeed = 0;
    // The fingers are built at this opening. Without it they start where the
    // last run left them.
    gripperGap = GRIPPER_MAX_GAP;
    gripperCommand = GRIPPER_MAX_GAP;
    gripperRate = 0;
    gripperCenter = 0;
    gripForce = OPEN_FORCE;
    robot = createRobot();
    addShape(floor, 'box', new pc.Vec3(12, 0.1, 12));
    table = createTable();
    stats = null;
    resetPuzzle(diskCount);
    targetPose = toolPose(PEG_X[1], TABLE.z, TRAVEL_HEIGHT);
    lastToolPosition = physicalToolPosition();
    solving = false;
}

function smootherstep(value) {
    const x = clamp(value, 0, 1);
    return x * x * x * (x * (6 * x - 15) + 10);
}

function quinticSeconds(distance, speed, acceleration) {
    return Math.max(1.875 * distance / speed, Math.sqrt(5.774 * distance / acceleration));
}

function commandAngles() {
    return robot.joints.map(joint => joint.command);
}

function moveTool(over, height, speed) {
    const from = RobotKinematics.forward(commandAngles());
    targetPose = toolPose(over.x, over.z, height);
    motion = {
        from: from.position.clone(),
        rotation: targetPose.rotation.clone(),
        to: targetPose.position.clone(),
        duration: Math.max(MOVE_MIN_SECONDS,
            quinticSeconds(LeftHanded.Vector3.Distance(from.position, targetPose.position),
                speed, LINEAR_ACCELERATION)),
        elapsed: 0
    };
}

function updateCommand(dt) {
    const previous = commandAngles();
    if (motion) {
        motion.elapsed = Math.min(motion.duration, motion.elapsed + dt);
        const progress = motion.elapsed / motion.duration;
        const result = InverseKinematics.solve(previous, {
            position: LeftHanded.Vector3.Lerp(motion.from, motion.to, smootherstep(progress)),
            rotation: motion.rotation
        }, JOINT_SPECS, TRACKING_IK);
        trackingLost = !result.converged;
        if (result.converged) {
            robot.joints.forEach((joint, index) => {
                joint.command = clamp(result.angles[index], joint.spec.min, joint.spec.max);
            });
        }
        if (progress >= 1) motion = null;
    }
    robot.joints.forEach((joint, index) => {
        joint.commandRate = (joint.command - previous[index]) / dt;
    });
}

function physicalToolPosition() {
    return physicalToolPose(robot.tool).position;
}

function fingerOffsets() {
    const palm = robot.gripper.palm.getPosition();
    const axis = robot.gripper.palm.getRotation().transformVector(new pc.Vec3(1, 0, 0));
    return robot.gripper.fingers.map(finger =>
        finger.body.getPosition().clone().sub(palm).dot(axis));
}

function getGripperGap() {
    const offsets = fingerOffsets();
    return offsets[1] - offsets[0] - FINGER.width;
}

function updateGripperMotors(dt) {
    const acceleration = GRIPPER_RESPONSE * GRIPPER_RESPONSE * (gripperGap - gripperCommand) -
        2 * GRIPPER_RESPONSE * gripperRate;
    gripperRate = clamp(gripperRate + acceleration * dt,
        -GRIPPER_GAP_SPEED, GRIPPER_GAP_SPEED);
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
    robot.gripper.fingers.forEach((finger, index) => {
        const target = finger.side * (gripperCommand + FINGER.width) / 2;
        finger.slider.joint.motorSpeed = clamp(
            finger.side * gripperRate / 2 + FINGER_GAIN * (target - offsets[index]),
            -GRIPPER_FINGER_SPEED, GRIPPER_FINGER_SPEED);
        finger.slider.joint.maxMotorForce = sliderForceLimit(Math.max(
            0, gripForce + finger.side * bias / 2), TIME_STEP);
    });
}

function gripPoint() {
    return physicalToolPosition().add(rotateVector(
        new LeftHanded.Vector3(0, GRASP_OFFSET, 0),
        physicalToolPose(robot.tool).rotation));
}

function diskPosition(disk) {
    const position = fromPcVector(disk.body.getPosition());
    return { x: position.x, z: position.z };
}

function axisOffset(disk, peg) {
    const position = fromPcVector(disk.body.getPosition());
    return Math.hypot(position.x - PEG_X[peg], position.z - TABLE.z);
}

function toolError() {
    return LeftHanded.Vector3.Distance(
        RobotKinematics.forward(commandAngles()).position, physicalToolPosition());
}

function inPalm(disk) {
    const rotation = fromPcQuaternion(robot.gripper.palm.getRotation());
    return rotateVector(fromPcVector(disk.body.getPosition()).subtract(
        fromPcVector(robot.gripper.palm.getPosition())), rotation.conjugate());
}

function alignDiskWithPeg() {
    const position = diskPosition(move.disk);
    move.place.x += PEG_X[move.to] - position.x;
    move.place.z += TABLE.z - position.z;
}

function taskContext() {
    const context = {
        ready: !motion && toolSpeed < READY_SPEED &&
            LeftHanded.Vector3.Distance(targetPose.position, physicalToolPosition()) < READY_POSITION,
        trackingLost,
        leftContact: robot.gripper.fingers[0].contact,
        rightContact: robot.gripper.fingers[1].contact,
        gripError: 0,
        slip: 0,
        settled: false
    };
    if (move) {
        const disk = move.disk;
        const position = disk.body.getPosition();
        context.gripError = LeftHanded.Vector3.Distance(
            fromPcVector(position), gripPoint());
        context.slip = move.anchor
            ? LeftHanded.Vector3.Distance(inPalm(disk), move.anchor) : 0;
        context.settled = axisOffset(disk, move.to) < SETTLE.axis &&
            Math.abs(position.y - move.restHeight) < SETTLE.height &&
            disk.body.rigidbody.linearVelocity.length() < SETTLE.speed;
        if (task.phase === 'RELEASE' && getGripperGap() >= 2 * disk.radius - 0.012) {
            context.leftContact = false;
            context.rightContact = false;
        }
    }
    return context;
}

function enterPhase(phase) {
    const disk = move?.disk;
    shareContactForces(HANGING_PHASES.includes(phase));
    if (phase === 'CLEAR') {
        moveTool(move.start, TRAVEL_HEIGHT, VERTICAL_SPEED);
    } else if (phase === 'APPROACH') {
        gripperGap = clamp(2 * disk.radius + APPROACH_MARGIN,
            GRIPPER_MIN_GAP, GRIPPER_MAX_GAP);
        gripForce = OPEN_FORCE;
        moveTool(move.pick, TRAVEL_HEIGHT, TRAVEL_SPEED);
    } else if (phase === 'DESCEND') {
        moveTool(move.pick, move.pickHeight, VERTICAL_SPEED);
    } else if (phase === 'CLOSE') {
        gripperGap = GRIPPER_MIN_GAP;
        gripForce = SCENARIOS.find(entry => entry.key === scenario).gripForce;
    } else if (phase === 'LIFT') {
        move.anchor = inPalm(disk);
        moveTool(move.pick, TRAVEL_HEIGHT, VERTICAL_SPEED);
    } else if (phase === 'TRANSFER') {
        moveTool(move.place, TRAVEL_HEIGHT, TRAVEL_SPEED);
    } else if (phase === 'ALIGN') {
        alignDiskWithPeg();
        moveTool(move.place, TRAVEL_HEIGHT, PLACE_SPEED);
    } else if (phase === 'LOWER') {
        moveTool(move.place, move.placeHeight + PRE_PLACE_HEIGHT, VERTICAL_SPEED);
    } else if (phase === 'PLACE') {
        moveTool(move.place, move.placeHeight, PLACE_SPEED);
    } else if (phase === 'RELEASE') {
        gripperGap = clamp(2 * disk.radius + APPROACH_MARGIN,
            GRIPPER_MIN_GAP, GRIPPER_MAX_GAP);
        gripForce = OPEN_FORCE;
    } else if (phase === 'RETREAT') {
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

function beginMove(from, to) {
    if (task.busy || task.phase === 'FAILED' || !Hanoi.legal(towers, from, to)) {
        return false;
    }
    const command = RobotKinematics.forward(commandAngles()).position;
    const disk = disks[Hanoi.top(towers, from)];
    move = {
        from, to, disk, anchor: null,
        start: { x: command.x, z: command.z },
        pick: diskPosition(disk),
        place: { x: PEG_X[to], z: TABLE.z },
        pickHeight: diskHeight(towers[from].length - 1) + GRASP_OFFSET,
        placeHeight: diskHeight(towers[to].length) + GRASP_OFFSET + RELEASE_CLEARANCE,
        restHeight: diskHeight(towers[to].length)
    };
    message = '';
    task.begin(command.y < TRAVEL_HEIGHT - 0.01);
    return true;
}

function solveNext() {
    const plan = Hanoi.solve(towers, TARGET_PEG);
    return plan.length > 0 && beginMove(plan[0][0], plan[0][1]);
}

function finishMove() {
    if (Hanoi.solved(towers, TARGET_PEG)) {
        solving = false;
        stats.solved++;
        message = 'Solved in ' + stats.moves + ' moves (minimum ' +
            Hanoi.minimumMoves(diskCount) + ').';
        demoWait = DEMO_HOLD_SECONDS;
    } else if (solving) {
        solveNext();
    }
}

function control(dt) {
    for (const finger of robot.gripper.fingers) {
        finger.contact = physicsTicks - finger.lastContactTick <= CONTACT_HOLD_TICKS;
    }
    const position = physicalToolPosition();
    toolSpeed = lastToolPosition
        ? LeftHanded.Vector3.Distance(position, lastToolPosition) / dt : 0;
    lastToolPosition = position;
    if (task.busy) {
        stats.largestToolError = Math.max(stats.largestToolError, toolError());
        task.update(dt, taskContext());
    } else if (autoDemo) {
        demoWait -= dt;
        if (demoWait <= 0) {
            if (stats.moves > 0 || task.phase === 'FAILED') resetPuzzle(DEFAULTS.disks);
            solving = true;
            solveNext();
        }
    }
    updateCommand(dt);
    driveRobotMotors(robot, JOINT_GAIN, JOINT_MAX_SPEED);
    updateGripperMotors(dt);
}

function stepPhysics(dt) {
    if (paused) return;
    control(dt);
    app.systems.rigidbody.step(dt);
    physicsTicks++;
}

function towersText() {
    return towers.map((peg, index) =>
        PEG_NAMES[index] + ': ' + (peg.length
            ? peg.map(size => size + 1).join(' ') : '–')).join('   ');
}

function updateReadouts() {
    if (!robot || !stats) return;
    const text = (id, value) => { document.getElementById(id).textContent = value; };
    const errors = stats.placementErrors;
    text('demo-stage', autoDemo ? 'Solving ' + diskCount + ' disks, then starting again' : 'Manual');
    text('moves', stats.moves + ' of at least ' + Hanoi.minimumMoves(diskCount));
    text('towers', towersText());
    text('current-move', move && task.busy
        ? 'Disk ' + (move.disk.size + 1) + ': ' + PEG_NAMES[move.from] +
            ' to ' + PEG_NAMES[move.to] : '–');
    text('phase', PHASE_NAMES[task.phase]);
    text('result', message || '–');
    text('counts', stats.solved + ' / ' + stats.failures);
    text('gap', (getGripperGap() * 1000).toFixed(0) + ' mm');
    text('contacts', robot.gripper.fingers.map(
        finger => finger.contact ? 'contact' : 'none').join(' / '));
    text('grip-error', (task.largestSlip * 1000).toFixed(1) + ' mm');
    text('tool-error', (toolError() * 1000).toFixed(1) + ' mm');
    text('placement', errors.length
        ? (errors[errors.length - 1] * 1000).toFixed(1) + ' mm' : '–');
    text('time', (physicsTicks * TIME_STEP).toFixed(2) + ' s' +
        (paused ? ' (paused)' : ''));
    syncButtons();
}

function syncButtons() {
    const idle = !autoDemo && !task.busy && task.phase !== 'FAILED';
    const unsolved = !Hanoi.solved(towers, TARGET_PEG);
    document.getElementById('solve').disabled = !idle || !unsolved || solving;
    document.getElementById('next').disabled = !idle || !unsolved;
    document.getElementById('move').disabled = !idle || !Hanoi.legal(
        towers, Number(document.getElementById('from').value),
        Number(document.getElementById('to').value));
    document.getElementById('restart').disabled = autoDemo;
    ['disks', 'scenario', 'from', 'to'].forEach(
        id => { document.getElementById(id).disabled = autoDemo; });
}

function setDemo(enabled) {
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    if (enabled) {
        scenario = DEFAULTS.scenario;
        diskCount = DEFAULTS.disks;
        document.getElementById('scenario').value = scenario;
        document.getElementById('disks').value = diskCount;
        resetPuzzle(diskCount);
        demoWait = 0.5;
    }
    solving = false;
    syncButtons();
}

function setPaused(value) {
    paused = value;
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

function stepOnce() {
    if (!paused) setPaused(true);
    control(TIME_STEP);
    app.systems.rigidbody.step(TIME_STEP);
    physicsTicks++;
    updateReadouts();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const disk of disks) disk.overlays.forEach(overlay => { overlay.enabled = visible; });
    for (const overlay of robot.overlays) overlay.entity.enabled = visible;
    document.getElementById('shapes').checked = visible;
}

function resetSimulation() {
    destroyEntity(worldRoot);
    physicsTicks = 0;
    paused = false;
    autoDemo = false;
    solving = false;
    demoWait = 0;
    loop.reset();
    createWorld();
    syncControls();
}

function syncControls() {
    document.getElementById('pause').textContent = 'Pause';
    document.getElementById('from').value = 0;
    document.getElementById('to').value = 2;
    document.getElementById('scenario').value = scenario;
    document.getElementById('disks').value = diskCount;
    shapesVisible = true;
    setPhysicsShapes(true);
    setDemo(true);
    updateReadouts();
}

function setupControls() {
    const count = document.getElementById('disks');
    for (let value = MIN_DISKS; value <= MAX_DISKS; value++) {
        count.add(new Option(value + ' disks (' + Hanoi.minimumMoves(value) + ' moves)', value));
    }
    count.addEventListener('change', () => {
        diskCount = Number(count.value);
        resetPuzzle(diskCount);
    });
    const scenarios = document.getElementById('scenario');
    SCENARIOS.forEach(entry => scenarios.add(new Option(entry.name, entry.key)));
    scenarios.addEventListener('change', () => { scenario = scenarios.value; });
    ['from', 'to'].forEach(id => {
        PEG_NAMES.forEach((name, index) => {
            document.getElementById(id).add(new Option('Peg ' + name, index));
        });
        document.getElementById(id).addEventListener('change', syncButtons);
    });
    document.getElementById('move').addEventListener('click', () => {
        solving = false;
        beginMove(Number(document.getElementById('from').value),
            Number(document.getElementById('to').value));
    });
    document.getElementById('next').addEventListener('click', () => {
        solving = false;
        solveNext();
    });
    document.getElementById('solve').addEventListener('click', () => {
        solving = true;
        solveNext();
    });
    document.getElementById('restart').addEventListener('click', () => resetPuzzle(diskCount));
    document.getElementById('demo').addEventListener('change', event => setDemo(event.target.checked));
    document.getElementById('shapes').addEventListener('change', event =>
        setPhysicsShapes(event.target.checked));
    document.getElementById('pause').addEventListener('click', () => setPaused(!paused));
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', resetSimulation);
    syncControls();
}

function resizeCanvas() {
    const bounds = canvas.parentElement.getBoundingClientRect();
    app.resizeCanvas(Math.round(bounds.width), Math.round(bounds.height));
}

function counts() {
    return {
        bodies: Object.keys(app.systems.rigidbody.store).length,
        collisions: Object.keys(app.systems.collision.store).length,
        joints: Object.keys(app.systems.joint.store).length,
        renderComponents: app.root.findComponents('render').length,
        disks: disks.length
    };
}

window.sample = {
    TIME_STEP, DEG, GRAVITY, JOINT_SPECS, TABLE, PEG, PEG_X, DISK,
    MAX_DISKS, FINGER_TIP, GRASP_OFFSET, TRAVEL_HEIGHT,
    GRIPPER_MIN_GAP, GRIPPER_MAX_GAP, APPROACH_MARGIN, TARGET_PEG,
    DEFAULTS, DEMO_HOLD_SECONDS, PLAYCANVAS_VERSION, AMMO_URLS,
    RobotKinematics, InverseKinematics, Hanoi, HanoiTask,
    get app() { return app; },
    get robot() { return robot; },
    get world() { return { step: () => { if (!paused) stepPhysics(TIME_STEP); } }; },
    get task() { return task; },
    get move() { return move; },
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
    set scenario(value) { scenario = value; },
    get gripForce() { return gripForce; },
    set gripForce(value) { gripForce = value; },
    get gripperGap() { return gripperGap; },
    set gripperGap(value) { gripperGap = value; },
    get shapesVisible() { return shapesVisible; },
    get device() { return device; },
    rotate: rotateVector,
    toolJoints, toolPose, diskHeight, diskRadius, axisOffset,
    beginMove, solveNext, getGripperGap, fingerOffsets, commandAngles,
    physicalToolPosition, getJointAngle, taskContext,
    setDemo, setPhysicsShapes, resetSimulation, updateReadouts,
    shiftDisk(disk, dx, dz) {
        const position = disk.body.getPosition().clone().add(
            toPcVector(new LeftHanded.Vector3(dx, 0, dz)));
        disk.body.rigidbody.teleport(position);
        disk.body.rigidbody.linearVelocity = new pc.Vec3();
        disk.body.rigidbody.angularVelocity = new pc.Vec3();
    },
    raycast(from, to) {
        const result = app.systems.rigidbody.raycastFirst(toPcVector(from), toPcVector(to));
        return result ? fromPcVector(result.point) : null;
    },
    counts,
    advanceFixed(seconds, inspect) {
        for (let index = 0; index < Math.round(seconds / TIME_STEP); index++) {
            stepPhysics(TIME_STEP);
            if (inspect && inspect(index)) break;
        }
        syncArmVisuals(robot);
        updateReadouts();
    },
    stepOnce,
    advanceFrame(milliseconds) {
        loop.advance(milliseconds / 1000);
        syncArmVisuals(robot);
        updateReadouts();
    },
    draw() { syncArmVisuals(robot); updateReadouts(); },
    stopLoop() { manualMode = true; loop.stop(); },
    startLoop() { manualMode = false; loop.start(); }
};

async function init() {
    await loadAmmo();
    const graphics = await createApp(
        canvas, new URLSearchParams(location.search).get('renderer') || 'auto');
    app = graphics.app;
    device = graphics.device;
    app.start();
    configurePhysics(app, TIME_STEP);
    const solver = app.systems.rigidbody.dynamicsWorld.getSolverInfo();
    if (solver && typeof solver.set_m_numIterations === 'function') {
        solver.set_m_numIterations(100);
    }
    // The friction of the fingers has to hold what they carry.
    useTwoFrictionDirections(app);
    createMaterials();
    setupStage();
    createWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    app.on('update', dt => {
        if (!manualMode) loop.advance(dt);
        syncArmVisuals(robot);
        updateReadouts();
    });
    resizeCanvas();
    resizeObserver = new ResizeObserver(resizeCanvas);
    resizeObserver.observe(canvas.parentElement);
    window.addEventListener('resize', resizeCanvas);
    app.on('destroy', () => {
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
