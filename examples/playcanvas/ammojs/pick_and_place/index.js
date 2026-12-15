import * as pc from 'playcanvas';
import {
    AMMO_URLS, PLAYCANVAS_VERSION, FixedStepLoop, configurePhysics, createApp,
    createBoxBody, createFixed, createShapeOverlay, destroyEntity, destroyMaterial,
    loadAmmo, material, sliderForceLimit,
    useTwoFrictionDirections
} from '../ammo-common.js?v=20261202b';
import {
    DEG, LeftHanded, RobotKinematics, rotateVector
} from './kinematics.js';
import { InverseKinematics } from './inverse_kinematics.js';
import { PickAndPlaceTask } from './task_state_machine.js';
import {
    GROUP, alignX, bodyBottom, clamp, createArm, createBox, createFrame, createSlider,
    createTrail, driveRobotMotors, formatVector, fromPcQuaternion, fromPcVector,
    getJointAngle, jointAnchorGap, physicalToolPose, quaternionAngle, setFilter,
    syncArmVisuals, toPcQuaternion, toPcVector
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
const POSES = {
    home: [0, -25, 60, 20, 25, 0],
    ready: [0, -55, 105, 0, 35, 0],
    horizontal: [35, 0, 0, 0, 0, 0],
    folded: [-75, -70, 130, 90, -100, 135]
};
const GRIPPER_MIN_OPENING = 0.20;
const GRIPPER_MAX_OPENING = 0.58;
const GRIPPER_INITIAL_OPENING = 0.26;
const GRIPPER_OPENING_SPEED = 0.24;
const GRIPPER_FINGER_SPEED = 0.12;
const GRIPPER_RESPONSE = 12;
const FINGER_GAIN = 10;
const CENTER_STIFFNESS = 3000;
const CENTER_DAMPING = 40;
const CONTACT_HOLD_TICKS = 4;
const TRAY_HEIGHT = 0.80;
const TASK_RADIUS = 1.15;
const TASK_YAW = 35;
const OBJECT_HEIGHT = 0.24;
const GRASP_OFFSET = 0.25;
const GRASP_FROM_PALM = GRASP_OFFSET + 0.06;
const LIFT_HEIGHT = 0.25;
const LIFT_TASK_HEIGHT = 0.35;
const PRE_PLACE_HEIGHT = 0.08;
const RELEASE_CLEARANCE = 0.004;
const SLIP_SPEED = 0.02;
// The slip speed is smoothed with this time constant (s).
const SLIP_FILTER = 0.05;
const GRASP_TOOL_HEIGHT = TRAY_HEIGHT + OBJECT_HEIGHT / 2 + GRASP_OFFSET;
const JOINT_GAIN = 16;
const JOINT_MAX_SPEED = 2.5;
const JOINT_ACCELERATION = 2.5;
const LINEAR_SPEED = 0.35;
const LINEAR_SLOW_SPEED = 0.10;
const LINEAR_ACCELERATION = 1.0;
const ANGULAR_SPEED = 60;
const MOVE_MIN_SECONDS = 0.4;
const PAUSE_RAMP_SECONDS = 0.4;
const TRACKING_IK = {
    maxIterations: 12, damping: 0.05, maxStepDegrees: 5,
    positionTolerance: 0.00002, orientationTolerance: 0.002 * DEG, multiStart: false
};
// The initial view is the Babylon.js ArcRotateCamera (alpha -PI / 2.5,
// beta PI / 2.9) with Z mirrored: yaw = atan2(cos alpha, -sin alpha) and
// elevation = 90 deg - beta.
const CAMERA_TARGET = new pc.Vec3(0, 1.15, 0);
const CAMERA_RADIUS = 5.4;
const CAMERA_YAW = 18;
const CAMERA_ELEVATION = 90 - 180 / 2.9;

function graspJoints(yawDegrees, toolHeight, radius = TASK_RADIUS) {
    const links = RobotKinematics.linkOffsets;
    const upper = links[1].y;
    const forearm = links[2].y + links[3].y;
    const height = toolHeight + links[4].y + links[5].y -
        (RobotKinematics.base.y + links[0].y);
    const cosine = (radius * radius + height * height -
        upper * upper - forearm * forearm) / (2 * upper * forearm);
    const elbow = Math.acos(clamp(cosine, -1, 1));
    const shoulder = Math.atan2(radius, height) -
        Math.atan2(forearm * Math.sin(elbow), upper + forearm * Math.cos(elbow));
    return [yawDegrees, shoulder / DEG, elbow / DEG, 0, 180 - (shoulder + elbow) / DEG, 90];
}

const PICK_JOINTS = graspJoints(-TASK_YAW, GRASP_TOOL_HEIGHT);
const CARRY_PICK_JOINTS = graspJoints(-TASK_YAW, GRASP_TOOL_HEIGHT + LIFT_TASK_HEIGHT);
const CARRY_PLACE_JOINTS = graspJoints(TASK_YAW, GRASP_TOOL_HEIGHT + LIFT_TASK_HEIGHT);
const PRE_PLACE_JOINTS = graspJoints(TASK_YAW, GRASP_TOOL_HEIGHT + PRE_PLACE_HEIGHT);
const PLACE_JOINTS = graspJoints(TASK_YAW, GRASP_TOOL_HEIGHT + RELEASE_CLEARANCE);
const PLACE_REST_JOINTS = graspJoints(TASK_YAW, GRASP_TOOL_HEIGHT);
const TRAY_CENTRE = gripperObjectPose(RobotKinematics.forward(PICK_JOINTS));
let approachHeight = 0;
const INITIAL_JOINTS = PICK_JOINTS.slice();

function positionObject(dx, dz) {
    const x = TRAY_CENTRE.position.x + dx, z = TRAY_CENTRE.position.z + dz;
    const moved = dx !== 0 || dz !== 0;
    const radius = moved ? Math.hypot(x, z) : TASK_RADIUS;
    const yaw = moved ? Math.atan2(z, -x) / DEG : -TASK_YAW;
    // Leave the standard demo unchanged. For a moved block start above the
    // block and approach it with the fingers open before closing by contact.
    approachHeight = moved ? 0.28 : 0;
    const pose = height => graspJoints(yaw, GRASP_TOOL_HEIGHT + height, radius);
    PICK_JOINTS.splice(0, 6, ...pose(0));
    CARRY_PICK_JOINTS.splice(0, 6, ...pose(LIFT_TASK_HEIGHT));
    INITIAL_JOINTS.splice(0, 6, ...pose(approachHeight));
    resetSimulation();
    setDemo(true);
}

const canvas = document.getElementById('c');
const materials = {};
let app;
let device;
let camera;
let worldRoot;
let robot;
let floor;
let floorOverlay;
let loop;
let manualMode = false;
let resizeObserver;
let orbit;
let autoDemo = false;
let demoTime = 0;
let targetPose;
let ikResult;
let physicsTicks = 0;
let gripperOpening = GRIPPER_MIN_OPENING;
let gripperCommand = GRIPPER_INITIAL_OPENING;
let gripperRate = 0;
let gripperCenter = 0;
let motion = null;
let motionRate = 1;
let trackingLost = false;
let manualGoal = false;
let lastToolPosition = null;
let toolSpeed = 0;
let gripForce = 35;
let fingerFriction = 1.0;
let objectMass = 1.0;
let graspState = 'SEARCHING';
let everGrasped = false;
let graspAnchorLocal = null;
let lastObjectLocal = null;
let smoothSlipSpeed = 0;
let physicsShapesVisible = true;
let task;
let taskMotion = null;
let pickPose;
let pickObjectPose;
let placeObjectPose;
let pickStation;
let placeStation;
let scenario = 'normal';

function reportError(error) {
    console.error(error);
    const element = document.getElementById('error');
    element.textContent = 'Simulation error: ' + error.message;
    element.hidden = false;
    document.getElementById('controls').disabled = true;
    loop?.stop();
}

function rotateLocal(vector, quaternion) {
    return new LeftHanded.Vector3().set(vector.x, vector.y, vector.z)
        .rotateByQuaternionToRef(quaternion, new LeftHanded.Vector3());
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
        grid: material(device, '#a3b1c2'),
        palm: material(device, '#f0b429'),
        left: material(device, '#f2c94c'),
        right: material(device, '#41b6c4'),
        object: material(device, '#d64b4b'),
        pickTray: material(device, '#35a76f'),
        placeTray: material(device, '#397fd1'),
        axisRed: material(device, '#e23b3b'),
        axisGreen: material(device, '#29a65b'),
        axisBlue: material(device, '#3276d2'),
        target: material(device, '#139b64'),
        marker: material(device, '#d32955'),
        trail: material(device, '#d32955')
    });
}

function createStage() {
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
        name: 'floor', size: new pc.Vec3(12, 0.10, 12),
        position: new pc.Vec3(0, -0.05, 0), mass: 0,
        friction: 0.8, material: materials.floor, castShadows: false
    });
    setFilter(floor, GROUP.world, GROUP.object | GROUP.gripper | GROUP.arm);
    floorOverlay = createShapeOverlay(app, app.root, {
        name: 'floor-shape', type: 'box', material: materials.shape,
        scale: new pc.Vec3(12, 0.10, 12)
    });
    floorOverlay.setPosition(0, -0.05, 0);
    const grid = new pc.Entity('grid');
    for (let index = -6; index <= 6; index++) {
        const xLine = new pc.Entity('grid-x-' + index);
        xLine.addComponent('render', { type: 'box', material: materials.grid });
        xLine.setLocalScale(0.006, 0.004, 12);
        xLine.setPosition(index, 0.002, 0);
        grid.addChild(xLine);
        const zLine = new pc.Entity('grid-z-' + index);
        zLine.addComponent('render', { type: 'box', material: materials.grid });
        zLine.setLocalScale(12, 0.004, 0.006);
        zLine.setPosition(0, 0.002, index);
        grid.addChild(zLine);
    }
    app.root.addChild(grid);
    orbit = setupOrbitCamera(CAMERA_TARGET, CAMERA_RADIUS);
}

function setupOrbitCamera(target, radius) {
    let yaw = CAMERA_YAW;
    let elevation = CAMERA_ELEVATION;
    let distance = radius;
    let dragging = false;
    let previousX = 0;
    let previousY = 0;
    const update = () => {
        const azimuth = yaw * DEG;
        const pitch = elevation * DEG;
        camera.setPosition(
            target.x + distance * Math.sin(azimuth) * Math.cos(pitch),
            target.y + distance * Math.sin(pitch),
            target.z + distance * Math.cos(azimuth) * Math.cos(pitch));
        camera.lookAt(target);
    };
    canvas.addEventListener('pointerdown', event => {
        dragging = true;
        previousX = event.clientX;
        previousY = event.clientY;
        canvas.setPointerCapture(event.pointerId);
    });
    canvas.addEventListener('pointermove', event => {
        if (!dragging) return;
        yaw -= (event.clientX - previousX) * 0.35;
        elevation = clamp(elevation + (event.clientY - previousY) * 0.2, -5, 80);
        previousX = event.clientX;
        previousY = event.clientY;
        update();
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
    return {
        reset() { yaw = CAMERA_YAW; elevation = CAMERA_ELEVATION; distance = radius; update(); }
    };
}

// The wireframes follow their bodies: those of the arm, and those of the
// gripper and the objects of the task.
function syncVisuals() {
    syncArmVisuals(robot);
    for (const overlay of robot.extraOverlays) {
        overlay.entity.setPosition(overlay.source.getPosition());
        overlay.entity.setRotation(overlay.source.getRotation());
    }
}

function addOverlay(body, name, type, scale) {
    const overlay = createShapeOverlay(app, worldRoot, {
        name, type, scale, material: materials.shape
    });
    robot.extraOverlays.push({ entity: overlay, source: body });
    return overlay;
}

function createGripper() {
    const toolRotation = robot.tool.getRotation().clone();
    const toolEnd = robot.toolEnd.clone();
    const palmCenter = toolEnd.clone().add(
        toolRotation.transformVector(new pc.Vec3(0, 0.10, 0)));
    const palm = createBox(worldRoot, 'gripper-palm', new pc.Vec3(0.52, 0.10, 0.24),
        palmCenter, toolRotation, 0.3, { app, material: materials.palm });
    setFilter(palm, GROUP.gripper, 0);
    const palmFixed = createFixed(worldRoot, {
        name: 'palm-fixed', position: toolEnd, rotation: toolRotation,
        entityA: palm, entityB: robot.tool
    });
    const axis = toolRotation.transformVector(new pc.Vec3(1, 0, 0));
    const fingers = [-1, 1].map(side => {
        const initialOffset = side * GRIPPER_INITIAL_OPENING / 2;
        const position = palmCenter.clone().add(
            toolRotation.transformVector(new pc.Vec3(initialOffset, 0.28, 0)));
        const body = createBox(worldRoot, side < 0 ? 'finger-left' : 'finger-right',
            new pc.Vec3(0.08, 0.24, 0.18), position, toolRotation, 0.15,
            { app, material: side < 0 ? materials.left : materials.right, friction: fingerFriction });
        setFilter(body, GROUP.gripper, GROUP.table | GROUP.object);
        const limits = [side * GRIPPER_MIN_OPENING / 2, side * GRIPPER_MAX_OPENING / 2];
        const lower = Math.min(...limits);
        const upper = Math.max(...limits);
        const slider = createSlider(worldRoot, {
            name: body.name + '-slider', position, rotation: alignX(axis),
            entityA: palm, entityB: body,
            limitMin: lower - initialOffset,
            limitMax: upper - initialOffset,
            maxMotorForce: sliderForceLimit(gripForce, TIME_STEP)
        });
        return { side, body, slider, initialOffset, contact: false, lastContactTick: -100000 };
    });
    addOverlay(palm, 'palm-shape', 'box', new pc.Vec3(0.52, 0.10, 0.24));
    fingers.forEach(finger => addOverlay(
        finger.body, finger.body.name + '-shape', 'box', new pc.Vec3(0.08, 0.24, 0.18)));
    robot.jointEntities.push(palmFixed, ...fingers.map(finger => finger.slider));
    robot.bodies.push(palm, ...fingers.map(finger => finger.body));
    return { palm, palmCenter, fingers, slipDistance: 0, lastPlaceTick: -100000 };
}

function createWorld() {
    worldRoot = new pc.Entity('pick-and-place-world');
    app.root.addChild(worldRoot);
    robot = createArm({
        app, root: worldRoot, specs: JOINT_SPECS, angles: INITIAL_JOINTS,
        materials, toolMass: 0.3,
        filter(name, body) { setFilter(body, GROUP.arm, GROUP.world | GROUP.object); }
    });
    robot.extraOverlays = [];
    robot.gripper = createGripper();
    pickPose = RobotKinematics.forward(PICK_JOINTS);
    pickObjectPose = gripperObjectPose(pickPose);
    placeObjectPose = gripperObjectPose(RobotKinematics.forward(PLACE_REST_JOINTS));
    const createStation = (name, pose, mat) => {
        const center = toPcVector(pose.position);
        const body = createBox(worldRoot, name,
            new pc.Vec3(0.72, TRAY_HEIGHT, 0.72),
            new pc.Vec3(center.x, TRAY_HEIGHT / 2, center.z), new pc.Quat(), 0,
            { app, material: mat, friction: 0.9 });
        setFilter(body, GROUP.table, GROUP.object | GROUP.gripper);
        addOverlay(body, name + '-shape', 'box', new pc.Vec3(0.72, TRAY_HEIGHT, 0.72));
        return body;
    };
    pickStation = createStation('pick-tray', TRAY_CENTRE, materials.pickTray);
    placeStation = createStation('place-tray', placeObjectPose, materials.placeTray);
    const objectRotation = robot.tool.getRotation().clone();
    const objectPosition = robot.gripper.palmCenter.clone().add(
        objectRotation.transformVector(new pc.Vec3(0, GRASP_FROM_PALM + approachHeight, 0)));
    const object = createBox(worldRoot, 'grasp-object', new pc.Vec3(0.18, OBJECT_HEIGHT, 0.18),
        objectPosition, objectRotation, objectMass,
        { app, material: materials.object, friction: 1 });
    setFilter(object, GROUP.object, GROUP.world | GROUP.table | GROUP.gripper);
    robot.gripper.objectBody = object;
    robot.gripper.object = object;
    robot.gripper.objectOnPlace = false;
    robot.bodies.push(pickStation, placeStation, object);
    addOverlay(object, 'object-shape', 'box', new pc.Vec3(0.18, OBJECT_HEIGHT, 0.18));
    for (const finger of robot.gripper.fingers) {
        finger.body.rigidbody.on('contact', result => {
            if (result.other === object) finger.lastContactTick = physicsTicks;
        });
    }
    object.rigidbody.on('contact', result => {
        if (result.other === placeStation) robot.gripper.lastPlaceTick = physicsTicks;
    });
    robot.view = createVisualization();
    targetPose = RobotKinematics.forward(JOINT_SPECS.map(spec => spec.home));
    ikResult = null;
    lastToolPosition = physicalToolPosition();
    physicsTicks = 0;
    task = new PickAndPlaceTask({ enter: enterTaskState });
    task.reset(scenario);
}

function gripperObjectPose(toolPose) {
    return {
        position: toolPose.position.add(rotateVector(
            new LeftHanded.Vector3(0, GRASP_OFFSET, 0), toolPose.rotation)),
        rotation: toolPose.rotation.clone()
    };
}

function createVisualization() {
    const marker = new pc.Entity('command-tool-marker');
    marker.addComponent('render', { type: 'sphere', material: materials.marker });
    marker.setLocalScale(0.075, 0.075, 0.075);
    worldRoot.addChild(marker);
    const targetMarker = new pc.Entity('target-marker');
    targetMarker.addComponent('render', { type: 'sphere', material: materials.target });
    targetMarker.setLocalScale(0.10, 0.10, 0.10);
    worldRoot.addChild(targetMarker);
    const axes = createFrame(worldRoot, materials, 'tool-axes', 0.22);
    const targetAxes = createFrame(worldRoot, materials, 'target-axes', 0.30, true);
    const trail = createTrail(worldRoot, materials.trail);
    return { marker, axes, targetMarker, targetAxes, trail };
}

function startJointMove(angles, forTask) {
    let duration = MOVE_MIN_SECONDS;
    robot.joints.forEach((joint, index) => {
        duration = Math.max(duration, quinticSeconds(
            Math.abs(angles[index] - joint.command), joint.spec.speed,
            joint.spec.speed * JOINT_ACCELERATION));
    });
    motion = {
        linear: false, task: Boolean(forTask), from: commandAngles(),
        velocity: robot.joints.map(joint => joint.commandRate),
        to: angles.slice(), duration, elapsed: 0
    };
}

function startLinearMove(pose, speed, forTask) {
    const from = RobotKinematics.forward(commandAngles());
    motion = {
        linear: true, task: Boolean(forTask),
        fromPose: { position: from.position.clone(), rotation: from.rotation.clone() },
        toPose: { position: pose.position.clone(), rotation: pose.rotation.clone() },
        duration: Math.max(MOVE_MIN_SECONDS,
            quinticSeconds(LeftHanded.Vector3.Distance(from.position, pose.position),
                speed, LINEAR_ACCELERATION),
            quinticSeconds(quaternionAngle(from.rotation, pose.rotation),
                ANGULAR_SPEED, ANGULAR_SPEED * 2)),
        elapsed: 0
    };
}

function updateCommand(dt) {
    const hold = Boolean(motion && motion.task && (!autoDemo || task.paused));
    motionRate = clamp(motionRate + (hold ? -dt : dt) / PAUSE_RAMP_SECONDS, 0, 1);
    const previous = commandAngles();
    if (motion) {
        motion.elapsed = Math.min(motion.duration, motion.elapsed + dt * motionRate);
        const progress = motion.elapsed / motion.duration;
        const blend = smootherstep(progress);
        let angles = previous;
        if (motion.linear) {
            const result = InverseKinematics.solve(previous, {
                position: LeftHanded.Vector3.Lerp(
                    motion.fromPose.position, motion.toPose.position, blend),
                rotation: LeftHanded.Quaternion.Slerp(
                    motion.fromPose.rotation, motion.toPose.rotation, blend)
            }, JOINT_SPECS, TRACKING_IK);
            trackingLost = !result.converged;
            if (result.converged) angles = result.angles;
        } else {
            const coast = motion.elapsed * (1 - progress / 2);
            angles = motion.to.map((target, index) => {
                const from = motion.from[index] + motion.velocity[index] * coast;
                return from + (target - from) * blend;
            });
        }
        robot.joints.forEach((joint, index) => {
            joint.command = clamp(angles[index], joint.spec.min, joint.spec.max);
        });
        if (progress >= 1) {
            if (motion.task && taskMotion) taskMotion.done = true;
            motion = null;
        }
    }
    robot.joints.forEach((joint, index) => {
        joint.commandRate = (joint.command - previous[index]) / dt;
    });
}

function physicalToolPosition() {
    return physicalToolPose(robot.tool).position;
}

function fingerOffsets() {
    const palmPosition = robot.gripper.palm.getPosition();
    const axis = robot.gripper.palm.getRotation().transformVector(new pc.Vec3(1, 0, 0));
    return robot.gripper.fingers.map(finger =>
        finger.body.getPosition().clone().sub(palmPosition).dot(axis));
}

function getGripperOpening() {
    const offsets = fingerOffsets();
    return offsets[1] - offsets[0];
}

function updateGripperMotors(dt) {
    const acceleration = GRIPPER_RESPONSE * GRIPPER_RESPONSE * (gripperOpening - gripperCommand) -
        2 * GRIPPER_RESPONSE * gripperRate;
    gripperRate = clamp(gripperRate + acceleration * dt,
        -GRIPPER_OPENING_SPEED, GRIPPER_OPENING_SPEED);
    gripperCommand += gripperRate * dt;
    const offsets = fingerOffsets();
    const center = (offsets[0] + offsets[1]) / 2;
    const centerRate = (center - gripperCenter) / dt;
    gripperCenter = center;
    // While squeezing, both finger motors sit at their force limit and the
    // object could drift sideways with them. Biasing the two limits adds a
    // net centring force without changing the mean grip force.
    const squeezing = offsets[1] - offsets[0] > gripperCommand + 0.005;
    const bias = squeezing ? clamp(CENTER_STIFFNESS * center + CENTER_DAMPING * centerRate,
        -0.8 * gripForce, 0.8 * gripForce) : 0;
    robot.gripper.fingers.forEach((finger, index) => {
        const target = finger.side * gripperCommand / 2;
        finger.slider.joint.motorSpeed = clamp(
            finger.side * gripperRate / 2 + FINGER_GAIN * (target - offsets[index]),
            -GRIPPER_FINGER_SPEED, GRIPPER_FINGER_SPEED);
        finger.slider.joint.maxMotorForce = sliderForceLimit(
            Math.max(0, gripForce + finger.side * bias / 2), TIME_STEP);
    });
}

function updateGraspState(dt) {
    const gripper = robot.gripper;
    for (const finger of gripper.fingers) {
        finger.contact = physicsTicks - finger.lastContactTick <= CONTACT_HOLD_TICKS;
    }
    gripper.objectOnPlace =
        physicsTicks - gripper.lastPlaceTick <= CONTACT_HOLD_TICKS;
    const objectPosition = fromPcVector(gripper.objectBody.getPosition());
    const palmPosition = fromPcVector(gripper.palm.getPosition());
    const palmRotation = fromPcQuaternion(gripper.palm.getRotation());
    const relative = rotateLocal(objectPosition.subtract(palmPosition), palmRotation.conjugate());
    const slipSpeed = lastObjectLocal
        ? LeftHanded.Vector3.Distance(relative, lastObjectLocal) / dt : 0;
    lastObjectLocal = relative.clone();
    smoothSlipSpeed += (slipSpeed - smoothSlipSpeed) * Math.min(1, dt / SLIP_FILTER);
    const inGripWindow = Math.abs(relative.x) < gripperOpening * 0.55 &&
        Math.abs(relative.y - GRASP_FROM_PALM) < 0.18;
    const bothContacts = gripper.fingers[0].contact && gripper.fingers[1].contact;
    const closed = gripperOpening <= 0.38;
    if (bothContacts && inGripWindow) {
        if (!everGrasped) {
            graspAnchorLocal = relative.clone();
            everGrasped = true;
        }
        gripper.slipDistance = LeftHanded.Vector3.Distance(graspAnchorLocal, relative);
        // Whether the grasp holds is measured, not worked out from the grip
        // force: the object slips while it moves between the fingers.
        graspState = smoothSlipSpeed > SLIP_SPEED ? 'SLIPPING' : 'GRASPED';
    } else if (everGrasped && closed) {
        graspState = objectPosition.y < TRAY_HEIGHT
            ? 'DROPPED' : 'SLIPPING';
    } else if (gripper.objectOnPlace && !gripper.fingers.some(finger => finger.contact)) {
        graspState = 'PLACED';
    } else {
        graspState = closed ? 'SEARCHING' : 'OPEN';
        if (!closed && !bothContacts) {
            everGrasped = false;
            graspAnchorLocal = null;
        }
    }
}

function getTaskContext() {
    const physical = physicalToolPose(robot.tool);
    const object = robot.gripper.objectBody;
    const position = fromPcVector(object.getPosition());
    const objectBottom = bodyBottom(object);
    const speed = object.rigidbody.linearVelocity.length();
    const objectAtPlace = robot.gripper.objectOnPlace &&
        Math.hypot(position.x - placeObjectPose.position.x,
            position.z - placeObjectPose.position.z) < 0.05 &&
        Math.abs(objectBottom - TRAY_HEIGHT) < 0.02 && speed < 0.05;
    return {
        positionError: LeftHanded.Vector3.Distance(targetPose.position, physical.position),
        orientationError: quaternionAngle(targetPose.rotation, physical.rotation),
        toolSpeed,
        motionDone: !taskMotion || taskMotion.done,
        trackingLost,
        opening: getGripperOpening(),
        graspState,
        leftContact: robot.gripper.fingers[0].contact,
        rightContact: robot.gripper.fingers[1].contact,
        objectAbovePick: position.y > pickObjectPose.position.y + 0.22,
        objectAtPlace
    };
}

function setTaskMove(angles, linear, speed) {
    setTargetFromAngles(angles);
    ikResult = InverseKinematics.solve(angles, targetPose, JOINT_SPECS, TRACKING_IK);
    robot.joints.forEach((joint, index) => { joint.target = angles[index]; });
    if (document.getElementById('J1-target')) syncTargetControls();
    taskMotion = { angles: angles.slice(), linear: Boolean(linear), speed, done: false };
    if (linear) startLinearMove(targetPose, speed || LINEAR_SPEED, true);
    else startJointMove(angles, true);
}

function resumeTaskMotion() {
    if (!taskMotion || (motion && motion.task)) return;
    const displaced = robot.joints.some((joint, index) =>
        Math.abs(joint.command - taskMotion.angles[index]) > 0.01);
    if (!taskMotion.done || displaced) {
        setTaskMove(taskMotion.angles, false);
    }
}

function enterTaskState(state) {
    if (state === 'HOME') {
        setTaskMove(PICK_JOINTS, false);
        gripperOpening = approachHeight ? 0.38 : GRIPPER_MIN_OPENING;
        gripForce = scenario === 'low-force' ? 2 : 35;
    } else if (state === 'CLOSE_GRIPPER') {
        gripperOpening = GRIPPER_MIN_OPENING;
        gripForce = scenario === 'low-force' ? 2 : scenario === 'heavy' ? 8 : 35;
    } else if (state === 'LIFT') {
        setTaskMove(CARRY_PICK_JOINTS, true);
    } else if (state === 'TRANSFER') {
        setTaskMove(CARRY_PLACE_JOINTS, false);
    } else if (state === 'APPROACH_PLACE') {
        setTaskMove(PRE_PLACE_JOINTS, true);
    } else if (state === 'DESCEND_AND_PLACE') {
        setTaskMove(PLACE_JOINTS, true, LINEAR_SLOW_SPEED);
    } else if (state === 'RELEASE') {
        gripperOpening = GRIPPER_MAX_OPENING;
        gripForce = 15;
    } else if (state === 'RETREAT') {
        setTaskMove(CARRY_PLACE_JOINTS, true);
    }
    if (scenario === 'heavy') objectMass = 4;
    document.getElementById('task-state').textContent = state;
    syncGripperControls();
    if (document.getElementById('J1-current')) {
        updateReadouts();
    }
}

function stepPhysics(dt) {
    updateGraspState(dt);
    const toolPosition = physicalToolPosition();
    toolSpeed = lastToolPosition
        ? LeftHanded.Vector3.Distance(toolPosition, lastToolPosition) / dt : 0;
    lastToolPosition = toolPosition;
    if (autoDemo) {
        demoTime += dt;
    }
    if (task && (autoDemo || !task.paused)) task.update(dt, getTaskContext());
    if (!autoDemo && manualGoal && document.getElementById('continuous').checked &&
        physicsTicks % 10 === 0) solveTarget(false);
    updateCommand(dt);
    driveRobotMotors(robot, JOINT_GAIN, JOINT_MAX_SPEED);
    updateGripperMotors(dt);
    app.systems.rigidbody.step(dt);
    physicsTicks++;
}

function solveTarget(force, seedAngles) {
    const seed = seedAngles || robot.joints.map(joint => joint.target);
    if (force) manualGoal = true;
    const result = InverseKinematics.solve(seed, targetPose, JOINT_SPECS, {
        maxIterations: force ? 120 : 36, damping: 0.08, maxStepDegrees: 5,
        positionTolerance: 0.0005, orientationTolerance: 0.05 * DEG
    });
    if (!result.angles.every(Number.isFinite) || !result.withinLimits) {
        throw new Error('IK produced invalid joint values.');
    }
    ikResult = result;
    robot.joints.forEach((joint, index) => { joint.target = result.angles[index]; });
    const heading = motion && !motion.linear && !motion.task ? motion.to : commandAngles();
    if (result.angles.some((angle, index) => Math.abs(angle - heading[index]) > 0.01)) {
        startJointMove(result.angles, false);
    }
    syncTargetControls();
    return result;
}

function readTargetControls() {
    targetPose = {
        position: new LeftHanded.Vector3(
            Number(document.getElementById('target-x').value),
            Number(document.getElementById('target-y').value),
            Number(document.getElementById('target-z').value)),
        rotation: LeftHanded.Quaternion.FromEulerAngles(
            Number(document.getElementById('target-pitch').value) * DEG,
            Number(document.getElementById('target-yaw').value) * DEG,
            Number(document.getElementById('target-roll').value) * DEG)
    };
    if (!targetPose.position.asArray().every(Number.isFinite)) {
        throw new Error('Target position must contain finite numbers.');
    }
    document.getElementById('pose').value = '';
    solveTarget(true);
    updateReadouts();
}

function setTargetFromAngles(angles, syncControls = true) {
    const pose = RobotKinematics.forward(angles);
    targetPose = { position: pose.position.clone(), rotation: pose.rotation.clone() };
    if (syncControls) syncTargetPoseControls();
}

function syncTargetPoseControls() {
    const euler = targetPose.rotation.toEulerAngles();
    document.getElementById('target-x').value = targetPose.position.x.toFixed(3);
    document.getElementById('target-y').value = targetPose.position.y.toFixed(3);
    document.getElementById('target-z').value = targetPose.position.z.toFixed(3);
    document.getElementById('target-pitch').value = (euler.x / DEG).toFixed(1);
    document.getElementById('target-yaw').value = (euler.y / DEG).toFixed(1);
    document.getElementById('target-roll').value = (euler.z / DEG).toFixed(1);
}

function applyPose(name) {
    const pose = POSES[name];
    if (!pose) throw new Error('Unknown pose preset: ' + name);
    setDemo(false);
    setTargetFromAngles(pose);
    document.getElementById('pose').value = name;
    solveTarget(true, pose);
}

function updateReadouts() {
    for (const joint of robot.joints) {
        const angle = getJointAngle(joint);
        if (!Number.isFinite(angle)) {
            reportError(new Error('Non-finite physics state. Reload the page to restart.'));
            return;
        }
        document.getElementById(joint.spec.name + '-current').textContent =
            angle.toFixed(1) + ' deg';
        document.getElementById(joint.spec.name + '-target-value').textContent =
            joint.target.toFixed(1) + ' deg';
    }
    const current = RobotKinematics.forward(robot.joints.map(getJointAngle));
    const physical = physicalToolPose(robot.tool);
    const view = robot.view;
    view.marker.setPosition(toPcVector(current.position));
    view.marker.setRotation(toPcQuaternion(current.rotation));
    view.axes.entity.setPosition(toPcVector(current.position));
    view.axes.entity.setRotation(toPcQuaternion(current.rotation));
    view.targetMarker.setPosition(toPcVector(targetPose.position));
    view.targetMarker.setRotation(toPcQuaternion(targetPose.rotation));
    view.targetAxes.entity.setPosition(toPcVector(targetPose.position));
    view.targetAxes.entity.setRotation(toPcQuaternion(targetPose.rotation));
    if (document.getElementById('trail').checked) {
        view.trail.add(toPcVector(physical.position));
    }
    if (autoDemo) syncTargetPoseControls();
    const physicalPositionError = LeftHanded.Vector3.Distance(
        targetPose.position, physical.position);
    const physicalOrientationError = quaternionAngle(targetPose.rotation, physical.rotation);
    document.getElementById('ik-position').textContent =
        ikResult ? formatVector(ikResult.pose.position) : 'Not solved';
    document.getElementById('physics-position').textContent = formatVector(physical.position);
    document.getElementById('position-error').textContent = ikResult
        ? (ikResult.positionError * 1000).toFixed(2) + ' mm' : '--';
    document.getElementById('orientation-error').textContent = ikResult
        ? ikResult.orientationError.toFixed(2) + ' deg' : '--';
    document.getElementById('physical-error').textContent =
        (physicalPositionError * 1000).toFixed(1) + ' mm / ' +
        physicalOrientationError.toFixed(2) + ' deg';
    document.getElementById('iterations').textContent = ikResult
        ? ikResult.iterations + ' / ' + ikResult.manipulability.toExponential(1) : '--';
    document.getElementById('ik-status').textContent = ikResult ? ikResult.status : 'Ready';
    robot.ikError = { position: physicalPositionError, orientation: physicalOrientationError };
    updateGripperReadouts();
    document.getElementById('task-state').textContent = task.state + (task.paused ? ' (paused)' : '');
    document.getElementById('cycle-time').textContent = task.elapsed.toFixed(2) + ' s';
    document.getElementById('task-counts').textContent =
        task.successes + ' / ' + task.failures;
    document.getElementById('task-failure').textContent = task.lastFailure || '–';
}

function updateGripperReadouts() {
    const offsets = fingerOffsets();
    const left = robot.gripper.fingers[0];
    const right = robot.gripper.fingers[1];
    document.getElementById('gripper-opening').textContent =
        (getGripperOpening() * 1000).toFixed(0) + ' mm / ' +
        (offsets[0] * 1000).toFixed(0) + ', ' + (offsets[1] * 1000).toFixed(0) + ' mm';
    document.getElementById('gripper-contacts').textContent =
        (left.contact ? 'contact' : 'none') + ' / ' +
        (right.contact ? 'contact' : 'none');
    document.getElementById('gripper-slip').textContent =
        (robot.gripper.slipDistance * 1000).toFixed(0) + ' mm';
    const state = document.getElementById('grasp-state');
    state.textContent = graspState;
    state.className = graspState === 'GRASPED' ? 'grasped' :
        (graspState === 'SLIPPING' ? 'slipping' : graspState === 'DROPPED' ? 'dropped' : '');
}

function setDemo(enabled) {
    autoDemo = enabled;
    manualGoal = false;
    demoTime = 0;
    if (enabled) {
        task.start();
        resumeTaskMotion();
    } else {
        task.pause();
    }
    document.getElementById('demo').checked = enabled;
    document.getElementById('pose').disabled = enabled;
    document.getElementById('solve').disabled = enabled;
    ['target-x', 'target-y', 'target-z', 'target-pitch', 'target-yaw', 'target-roll',
        'opening', 'grip-force', 'friction', 'object-mass', 'open-gripper', 'close-gripper']
        .forEach(id => { document.getElementById(id).disabled = enabled; });
    document.getElementById('scenario').disabled = enabled;
}

function setPhysicsShapes(visible) {
    physicsShapesVisible = visible;
    robot.overlays.concat(robot.extraOverlays).forEach(
        overlay => { overlay.entity.enabled = visible; });
    floorOverlay.enabled = visible;
    document.getElementById('shapes').checked = visible;
}

function setAxes(visible) {
    robot.axes.forEach(axis => { axis.entity.enabled = visible; });
    document.getElementById('axes').checked = visible;
}

function syncTargetControls() {
    for (const joint of robot.joints) {
        document.getElementById(joint.spec.name + '-target').value = joint.target;
        document.getElementById(joint.spec.name + '-target-value').textContent =
            joint.target.toFixed(1) + ' deg';
    }
}

function syncGripperControls() {
    gripperOpening = clamp(gripperOpening, GRIPPER_MIN_OPENING, GRIPPER_MAX_OPENING);
    gripForce = clamp(gripForce, 0, 80);
    fingerFriction = clamp(fingerFriction, 0.1, 1.5);
    objectMass = clamp(objectMass, 0.2, 5);
    document.getElementById('opening').value = gripperOpening;
    document.getElementById('opening-value').textContent =
        (gripperOpening * 1000).toFixed(0) + ' mm';
    document.getElementById('grip-force').value = gripForce;
    document.getElementById('grip-force-value').textContent = gripForce.toFixed(0) + ' N';
    document.getElementById('friction').value = fingerFriction;
    document.getElementById('friction-value').textContent = fingerFriction.toFixed(2);
    document.getElementById('object-mass').value = objectMass;
    document.getElementById('object-mass-value').textContent = objectMass.toFixed(1) + ' kg';
    if (robot?.gripper) {
        robot.gripper.objectBody.rigidbody.mass = objectMass;
        robot.gripper.fingers.forEach(finger => {
            finger.body.rigidbody.friction = fingerFriction;
        });
    }
}

function resetSimulation() {
    destroyEntity(worldRoot);
    loop.reset();
    orbit.reset();
    autoDemo = false;
    demoTime = 0;
    physicsTicks = 0;
    motion = null;
    motionRate = 1;
    trackingLost = false;
    manualGoal = false;
    lastToolPosition = null;
    toolSpeed = 0;
    taskMotion = null;
    gripperOpening = GRIPPER_MIN_OPENING;
    gripperCommand = GRIPPER_INITIAL_OPENING;
    gripperRate = 0;
    gripperCenter = 0;
    gripForce = 35;
    fingerFriction = 1;
    objectMass = 1;
    graspState = 'SEARCHING';
    everGrasped = false;
    graspAnchorLocal = null;
    lastObjectLocal = null;
    smoothSlipSpeed = 0;
    createWorld();
    syncControls();
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    app.systems.rigidbody.gravity.set(0, GRAVITY, 0);
    document.getElementById('pose').value = 'home';
    document.getElementById('continuous').checked = true;
    document.getElementById('scenario').value = scenario;
    document.getElementById('target-axes').checked = true;
    document.getElementById('trail').checked = true;
    robot.view.targetAxes.entity.enabled = true;
    robot.view.trail.setVisible(true);
    setAxes(true);
    setPhysicsShapes(true);
    setDemo(true);
    syncGripperControls();
    robot.joints.forEach(joint => {
        document.getElementById(joint.spec.name + '-torque').value = joint.torque;
        document.getElementById(joint.spec.name + '-torque-value').textContent =
            joint.torque + ' N m';
    });
    syncTargetControls();
    syncTargetPoseControls();
    updateReadouts();
}

function setupControls() {
    const container = document.getElementById('joints');
    for (const spec of JOINT_SPECS) {
        const section = document.createElement('section');
        section.className = 'joint';
        section.innerHTML = '<h2 style="color:' + spec.color + '">' + spec.name + ' / ' +
            spec.label + '</h2><label for="' + spec.name + '-target">' +
            spec.name + ' IK solution angle<output id="' + spec.name +
            '-target-value"></output></label><input id="' + spec.name +
            '-target" type="range" min="' + spec.min + '" max="' + spec.max +
            '" step="1" disabled><div class="reading">Current angle <output id="' +
            spec.name + '-current"></output></div><label for="' + spec.name +
            '-torque">' + spec.name + ' max torque<output id="' + spec.name +
            '-torque-value"></output></label><input id="' + spec.name +
            '-torque" type="range" min="0" max="300" step="1">';
        container.appendChild(section);
        document.getElementById(spec.name + '-torque').addEventListener('input', event => {
            const joint = robot.joints.find(item => item.spec.name === spec.name);
            joint.torque = Number(event.target.value);
            document.getElementById(spec.name + '-torque-value').textContent =
                joint.torque + ' N m';
        });
    }
    document.getElementById('pose').addEventListener('change', event => {
        if (event.target.value) applyPose(event.target.value);
    });
    document.getElementById('solve').addEventListener('click', () => {
        solveTarget(true);
        updateReadouts();
    });
    ['target-x', 'target-y', 'target-z', 'target-pitch', 'target-yaw', 'target-roll']
        .forEach(id => document.getElementById(id).addEventListener('change', readTargetControls));
    document.getElementById('opening').addEventListener('input', event => {
        gripperOpening = Number(event.target.value);
        syncGripperControls();
    });
    document.getElementById('grip-force').addEventListener('input', event => {
        gripForce = Number(event.target.value);
        syncGripperControls();
    });
    document.getElementById('friction').addEventListener('input', event => {
        fingerFriction = Number(event.target.value);
        syncGripperControls();
    });
    document.getElementById('object-mass').addEventListener('input', event => {
        objectMass = Number(event.target.value);
        syncGripperControls();
    });
    document.getElementById('open-gripper').addEventListener('click', () => {
        gripperOpening = GRIPPER_MAX_OPENING;
        syncGripperControls();
    });
    document.getElementById('close-gripper').addEventListener('click', () => {
        gripperOpening = GRIPPER_MIN_OPENING;
        syncGripperControls();
    });
    document.getElementById('gravity').addEventListener('change', event => {
        app.systems.rigidbody.gravity.set(0, event.target.checked ? GRAVITY : 0, 0);
    });
    document.getElementById('demo').addEventListener('change', event => {
        setDemo(event.target.checked);
    });
    document.getElementById('axes').addEventListener('change', event => setAxes(event.target.checked));
    document.getElementById('shapes').addEventListener('change', event => setPhysicsShapes(event.target.checked));
    document.getElementById('target-axes').addEventListener('change', event => {
        robot.view.targetAxes.entity.enabled = event.target.checked;
    });
    document.getElementById('trail').addEventListener('change', event => {
        robot.view.trail.setVisible(event.target.checked);
    });
    document.getElementById('scenario').addEventListener('change', event => {
        scenario = event.target.value;
        resetSimulation();
    });
    setupPickTray(positionObject);
    document.getElementById('start-task').addEventListener('click', () => {
        document.getElementById('demo').checked = true;
        setDemo(true);
        task.start();
    });
    document.getElementById('pause-task').addEventListener('click', () => {
        document.getElementById('demo').checked = false;
        setDemo(false);
    });
    document.getElementById('step-task').addEventListener('click', () => {
        task.step();
    });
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
        overlays: robot.overlays.length + robot.extraOverlays.length + 1,
        renderComponents: app.root.findComponents('render').length
    };
}

window.sample = {
    TIME_STEP, DEG, GRAVITY, JOINT_SPECS, TRAY_HEIGHT, TASK_RADIUS, TASK_YAW,
    OBJECT_HEIGHT, POSES,
    GRIPPER_MIN_OPENING, GRIPPER_MAX_OPENING, GRIPPER_INITIAL_OPENING,
    LIFT_HEIGHT: LIFT_TASK_HEIGHT, LINEAR_SPEED,
    PICK_JOINTS, CARRY_PICK_JOINTS, CARRY_PLACE_JOINTS, PRE_PLACE_JOINTS,
    PLACE_JOINTS, PLACE_REST_JOINTS,
    PLAYCANVAS_VERSION, AMMO_URLS, RobotKinematics, InverseKinematics,
    get app() { return app; },
    get robot() { return robot; },
    get world() {
        return {
            step: () => stepPhysics(TIME_STEP),
            advance: milliseconds => {
                for (let index = 0; index < Math.round(milliseconds / (1000 * TIME_STEP)); index++) {
                    stepPhysics(TIME_STEP);
                }
            }
        };
    },
    get autoDemo() { return autoDemo; },
    get demoTime() { return demoTime; },
    get demoCycles() { return task.cycles; },
    get motion() { return motion; },
    get toolSpeed() { return toolSpeed; },
    get graspState() { return graspState; },
    get task() { return task; },
    get placeObjectPose() { return placeObjectPose; },
    get pickObjectPose() { return pickObjectPose; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get gripperOpening() { return gripperOpening; },
    set gripperOpening(value) { gripperOpening = value; },
    get gripForce() { return gripForce; },
    set gripForce(value) { gripForce = value; },
    get fingerFriction() { return fingerFriction; },
    set fingerFriction(value) { fingerFriction = value; },
    get objectMass() { return objectMass; },
    set objectMass(value) { objectMass = value; },
    get device() { return device; },
    rotate: rotateLocal,
    getJointAngle,
    commandAngles,
    physicalToolPosition,
    fingerOffsets,
    getGripperOpening,
    jointAnchorGap,
    startJointMove,
    startLinearMove,
    syncGripperControls,
    applyPose,
    solveTarget,
    setDemo,
    setPhysicsShapes,
    resetSimulation,
    updateReadouts,
    counts,
    bodyBottom,
    bodyVelocity(entity) { return entity.rigidbody.linearVelocity; },
    advanceFrame(milliseconds) { loop.advance(milliseconds / 1000); syncVisuals(); updateReadouts(); },
    advanceFixed(seconds, inspect) {
        for (let index = 0; index < Math.round(seconds / TIME_STEP); index++) {
            stepPhysics(TIME_STEP);
            if (inspect) inspect(index);
        }
        syncVisuals();
        updateReadouts();
    },
    draw() { syncVisuals(); updateReadouts(); },
    stopLoop() { manualMode = true; loop.stop(); },
    startLoop() { manualMode = false; loop.start(); }
};

async function init() {
    await loadAmmo();
    const graphics = await createApp(canvas,
        new URLSearchParams(location.search).get('renderer') || 'auto');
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
    createStage();
    createWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    app.on('update', dt => {
        if (!manualMode) loop.advance(dt);
        syncVisuals();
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
