import * as pc from 'playcanvas';
import {
    AMMO_URLS, PLAYCANVAS_VERSION, FixedStepLoop, alignFromY, configurePhysics, createApp,
    createBoxBody, createFixed, createShapeOverlay, destroyEntity, destroyMaterial,
    loadAmmo, material, useTwoFrictionDirections
} from '../ammo-common.js?v=20261202b';
import {
    DEG, LeftHanded, RobotKinematics, rotateVector
} from './kinematics.js';
import { InverseKinematics } from './inverse_kinematics.js';
import { VacuumGripperTask } from './task_state_machine.js';
import {
    GROUP, alignX, bodyBottom, clamp, createArm, createBox, createFrame, createSlider,
    createTrail, driveRobotMotors, formatVector, fromPcQuaternion, fromPcVector,
    getJointAngle, jointAnchorGap, physicalToolPose, quaternionAngle, setFilter,
    syncArmVisuals, toPcQuaternion, toPcVector
} from './arm.js?v=20261202c';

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
const CUP_DIAMETER = 0.08;
const CUP_HEIGHT = 0.06;
const CUP_CONTACT_OFFSET = 0.15;
const VACUUM_PRESSURE_MIN = 0;
const VACUUM_PRESSURE_MAX = 15;
const VACUUM_SEAL_GAP = 0.025;
const VACUUM_SEAL_TILT = 10 * DEG;
const CONTACT_HOLD_TICKS = 4;
const TRAY_HEIGHT = 0.80;
const TASK_RADIUS = 1.15;
const TASK_YAW = 35;
const OBJECT_HEIGHT = 0.24;
const LIFT_TASK_HEIGHT = 0.35;
const RELEASE_CLEARANCE = 0.004;
const OBJECT_CLEARANCE = 0.006;
const OFF_ANGLE_TILT = 12;
const PICK_TOOL_HEIGHT = TRAY_HEIGHT + OBJECT_HEIGHT / 2 + CUP_CONTACT_OFFSET;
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

function graspJoints(yawDegrees, toolHeight, tiltDegrees = 0) {
    const links = RobotKinematics.linkOffsets;
    const upper = links[1].y;
    const forearm = links[2].y + links[3].y;
    const hand = links[4].y + links[5].y;
    const pitch = (180 - tiltDegrees) * DEG;
    const radius = TASK_RADIUS - hand * Math.sin(pitch);
    const height = toolHeight - hand * Math.cos(pitch) -
        (RobotKinematics.base.y + links[0].y);
    const cosine = (radius * radius + height * height -
        upper * upper - forearm * forearm) / (2 * upper * forearm);
    const elbow = Math.acos(clamp(cosine, -1, 1));
    const shoulder = Math.atan2(radius, height) -
        Math.atan2(forearm * Math.sin(elbow), upper + forearm * Math.cos(elbow));
    return [yawDegrees, shoulder / DEG, elbow / DEG, 0,
        (pitch - shoulder - elbow) / DEG, 90];
}

const PICK_JOINTS = graspJoints(-TASK_YAW, PICK_TOOL_HEIGHT);
const CARRY_PICK_JOINTS = graspJoints(-TASK_YAW, PICK_TOOL_HEIGHT + LIFT_TASK_HEIGHT);
const CARRY_PLACE_JOINTS = graspJoints(TASK_YAW, PICK_TOOL_HEIGHT + LIFT_TASK_HEIGHT);
const PLACE_JOINTS = graspJoints(TASK_YAW, PICK_TOOL_HEIGHT + OBJECT_CLEARANCE);
const PLACE_REST_JOINTS = graspJoints(TASK_YAW, PICK_TOOL_HEIGHT);
const OFF_ANGLE_PICK_JOINTS = graspJoints(-TASK_YAW,
    TRAY_HEIGHT + OBJECT_HEIGHT - 0.0005 +
    CUP_DIAMETER / 2 * Math.sin(OFF_ANGLE_TILT * DEG) +
    CUP_HEIGHT / 2 * Math.cos(OFF_ANGLE_TILT * DEG), OFF_ANGLE_TILT);
function initialTaskJoints() {
    return scenario === 'off-angle' ? OFF_ANGLE_PICK_JOINTS : PICK_JOINTS;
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
let motion = null;
let motionRate = 1;
let trackingLost = false;
let manualGoal = false;
let lastToolPosition = null;
let toolSpeed = 0;
let objectMass = 1.0;
let physicsShapesVisible = true;
let task;
let taskMotion = null;
let pickPose;
let pickObjectPose;
let placeObjectPose;
let pickStation;
let placeStation;
let scenario = 'normal';
let vacuumEnabled = false;
let vacuumPressureKPa = 5;
let sealEfficiency = 0.95;
let effectiveEfficiency = 0.95;
let suctionState = 'SEARCHING';
let suctionForce = 0;
let cupContact = false;
let everAttached = false;
let leakStartTime = 0;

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
        cup: material(device, '#1f9d8a'),
        bellows: material(device, '#64748b'),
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

function createCup() {
    const toolRotation = robot.tool.getRotation().clone();
    const toolEnd = robot.toolEnd.clone();
    const cupCenter = toolEnd.clone().add(
        toolRotation.transformVector(new pc.Vec3(0, 0.16, 0)));
    const cup = new pc.Entity('vacuum-cup');
    cup.setPosition(cupCenter);
    cup.setRotation(toolRotation);
    cup.setLocalScale(CUP_DIAMETER, CUP_HEIGHT, CUP_DIAMETER);
    cup.addComponent('render', { type: 'cylinder', material: materials.cup });
    cup.addComponent('collision', {
        type: 'cylinder', radius: CUP_DIAMETER / 2, height: CUP_HEIGHT, axis: 1
    });
    cup.addComponent('rigidbody', {
        type: 'dynamic', mass: 0.35, friction: 0.9, restitution: 0
    });
    cup.rigidbody.linearDamping = 0.08;
    cup.rigidbody.angularDamping = 0.25;
    worldRoot.addChild(cup);
    setFilter(cup, GROUP.gripper, GROUP.table | GROUP.object);
    const fixed = createFixed(worldRoot, {
        name: 'cup-fixed', position: toolEnd, rotation: toolRotation,
        entityA: cup, entityB: robot.tool
    });
    addOverlay(cup, 'cup-shape', 'cylinder',
        new pc.Vec3(CUP_DIAMETER, CUP_HEIGHT, CUP_DIAMETER));
    robot.jointEntities.push(fixed);
    robot.bodies.push(cup);
    return { cup, cupBody: cup, attached: false, lastPlaceTick: -100000 };
}

function createWorld() {
    worldRoot = new pc.Entity('vacuum-gripper-world');
    app.root.addChild(worldRoot);
    robot = createArm({
        app, root: worldRoot, specs: JOINT_SPECS, angles: initialTaskJoints(),
        materials, toolMass: 0.3,
        filter(name, body) { setFilter(body, GROUP.arm, GROUP.world | GROUP.object); }
    });
    robot.extraOverlays = [];
    robot.vacuum = createCup();
    pickPose = RobotKinematics.forward(PICK_JOINTS);
    pickObjectPose = vacuumObjectPose(pickPose);
    placeObjectPose = vacuumObjectPose(RobotKinematics.forward(PLACE_REST_JOINTS));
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
    pickStation = createStation('pick-tray', pickObjectPose, materials.pickTray);
    placeStation = createStation('place-tray', placeObjectPose, materials.placeTray);
    // The object always stands flat on the pick tray, whatever the arm pose.
    // It used to take the rotation of the tool, and in the off-angle scenario
    // it began tilted by 12 deg, inside the tray.
    const objectRotation = toPcQuaternion(pickObjectPose.rotation);
    const objectPosition = toPcVector(pickObjectPose.position);
    const object = createBox(worldRoot, 'grasp-object', new pc.Vec3(0.18, OBJECT_HEIGHT, 0.18),
        objectPosition, objectRotation, objectMass,
        { app, material: materials.object, friction: 1 });
    setFilter(object, GROUP.object, GROUP.world | GROUP.table | GROUP.gripper);
    robot.vacuum.objectBody = object;
    robot.vacuum.object = object;
    robot.vacuum.objectOnPlace = false;
    robot.vacuum.lastContactTick = -100000;
    robot.bodies.push(pickStation, placeStation, object);
    addOverlay(object, 'object-shape', 'box', new pc.Vec3(0.18, OBJECT_HEIGHT, 0.18));
    robot.vacuum.cupBody.rigidbody.on('contact', result => {
        if (result.other === object) robot.vacuum.lastContactTick = physicsTicks;
    });
    object.rigidbody.on('contact', result => {
        if (result.other === placeStation) robot.vacuum.lastPlaceTick = physicsTicks;
    });
    robot.view = createVisualization();
    targetPose = RobotKinematics.forward(JOINT_SPECS.map(spec => spec.home));
    ikResult = null;
    lastToolPosition = physicalToolPosition();
    physicsTicks = 0;
    task = new VacuumGripperTask({ enter: enterTaskState });
    task.reset(scenario);
}

function vacuumObjectPose(toolPose) {
    return {
        position: toolPose.position.add(rotateVector(
            new LeftHanded.Vector3(0, CUP_CONTACT_OFFSET, 0), toolPose.rotation)),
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
    const forceArrow = new pc.Entity('suction-force-arrow');
    forceArrow.addComponent('render', { type: 'cylinder', material: materials.marker });
    forceArrow.setLocalScale(0.035, 0.35, 0.035);
    worldRoot.addChild(forceArrow);
    return { marker, axes, targetMarker, targetAxes, trail, forceArrow };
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

function getVacuumMetrics() {
    const vacuum = robot.vacuum;
    const cupPosition = fromPcVector(vacuum.cupBody.getPosition());
    const objectPosition = fromPcVector(vacuum.objectBody.getPosition());
    const cupRotation = fromPcQuaternion(vacuum.cupBody.getRotation());
    const objectRotation = fromPcQuaternion(vacuum.objectBody.getRotation());
    const cupAxis = rotateVector(LeftHanded.Axis.Y, cupRotation).normalize();
    const objectAxis = rotateVector(LeftHanded.Axis.Y, objectRotation).normalize();
    const cupFace = cupPosition.add(cupAxis.scale(CUP_HEIGHT / 2));
    const objectFace = objectPosition.subtract(objectAxis.scale(OBJECT_HEIGHT / 2));
    const faceDelta = objectFace.subtract(cupFace);
    const gap = faceDelta.dot(cupAxis);
    const lateral = faceDelta.subtract(cupAxis.scale(gap)).length();
    const alignment = Math.acos(clamp(cupAxis.dot(objectAxis), -1, 1));
    const area = Math.PI * Math.pow(CUP_DIAMETER / 2, 2);
    const maxForce = vacuumPressureKPa * 1000 * area * effectiveEfficiency;
    const weight = objectMass * 9.81;
    const sealEligible = cupContact && Math.abs(gap) < VACUUM_SEAL_GAP &&
        lateral < 0.06 && alignment < VACUUM_SEAL_TILT;
    const retaining = everAttached && Math.abs(gap) < 0.18 &&
        lateral < 0.18 && alignment < 45 * DEG && maxForce > weight * 1.05;
    return {
        gap, lateral, alignment, area, maxForce, weight, sealEligible,
        attached: vacuumEnabled && maxForce > weight * 1.05 && (sealEligible || retaining),
        cupFace, pullDirection: cupPosition.subtract(objectPosition).normalize()
    };
}

// The vacuum pulls the object against the cup with a limited force, and the
// cup toward the object, for the step that follows. No joint holds the two
// together: the arm carries the object through the cup, and the object stays
// behind or falls when the force is too small.
function applySuction(metrics) {
    // A vacuum does not know what it carries: it pulls with pressure * area *
    // efficiency, whatever the weight of the object.
    suctionForce = metrics.maxForce;
    const pull = toPcVector(metrics.pullDirection.scale(suctionForce));
    robot.vacuum.objectBody.rigidbody.applyForce(pull.x, pull.y, pull.z);
    robot.vacuum.cupBody.rigidbody.applyForce(-pull.x, -pull.y, -pull.z);
    robot.vacuum.attached = true;
    everAttached = true;
}

function releaseSuction() {
    robot.vacuum.attached = false;
    suctionForce = 0;
}

function updateVacuumConstraint() {
    if (scenario === 'leaky' && ['LIFT', 'TRANSFER', 'DESCEND', 'FAIL'].includes(task?.state)) {
        effectiveEfficiency = Math.max(0.12,
            sealEfficiency - Math.max(0, task.elapsed - leakStartTime) * 0.35);
    } else {
        effectiveEfficiency = sealEfficiency;
    }
    cupContact = physicsTicks - robot.vacuum.lastContactTick <= CONTACT_HOLD_TICKS;
    robot.vacuum.objectOnPlace =
        physicsTicks - robot.vacuum.lastPlaceTick <= CONTACT_HOLD_TICKS;
    const metrics = getVacuumMetrics();
    if (metrics.attached) {
        applySuction(metrics);
        suctionState = scenario === 'leaky' && effectiveEfficiency < 0.6
            ? 'LEAKING' : 'SEALED';
    } else {
        releaseSuction();
        suctionState = robot.vacuum.objectOnPlace && !vacuumEnabled ? 'PLACED' :
            (vacuumEnabled ? 'INSUFFICIENT' : 'SEARCHING');
    }
    return metrics;
}

function getTaskContext() {
    const physical = physicalToolPose(robot.tool);
    const object = robot.vacuum.objectBody;
    const position = fromPcVector(object.getPosition());
    const objectBottom = bodyBottom(object);
    const speed = object.rigidbody.linearVelocity.length();
    const metrics = getVacuumMetrics();
    const objectAtPlace = robot.vacuum.objectOnPlace &&
        Math.hypot(position.x - placeObjectPose.position.x,
            position.z - placeObjectPose.position.z) < 0.05 &&
        Math.abs(objectBottom - TRAY_HEIGHT) < 0.02 && speed < 0.05;
    return {
        positionError: LeftHanded.Vector3.Distance(targetPose.position, physical.position),
        orientationError: quaternionAngle(targetPose.rotation, physical.rotation),
        toolSpeed,
        motionDone: !taskMotion || taskMotion.done,
        sealEligible: metrics.sealEligible,
        attached: robot.vacuum.attached,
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
        setTaskMove(initialTaskJoints(), false);
        vacuumEnabled = false;
        vacuumPressureKPa = scenario === 'low-pressure' ? 1 : 5;
    } else if (state === 'CONTACT') {
        vacuumEnabled = false;
    } else if (state === 'VACUUM_ON') {
        vacuumEnabled = true;
    } else if (state === 'LIFT') {
        setTaskMove(CARRY_PICK_JOINTS, true);
        vacuumEnabled = true;
        if (scenario === 'leaky') leakStartTime = task.elapsed;
    } else if (state === 'TRANSFER') {
        setTaskMove(CARRY_PLACE_JOINTS, false);
        vacuumEnabled = true;
    } else if (state === 'DESCEND') {
        setTaskMove(PLACE_JOINTS, true);
        vacuumEnabled = true;
    } else if (state === 'VACUUM_OFF') {
        vacuumEnabled = false;
        releaseSuction();
    } else if (state === 'RETREAT') {
        setTaskMove(CARRY_PLACE_JOINTS, true);
        vacuumEnabled = false;
    }
    if (scenario === 'heavy') objectMass = 4;
    document.getElementById('task-state').textContent = state;
    syncVacuumControls();
    if (document.getElementById('J1-current')) {
        updateReadouts();
    }
}

function stepPhysics(dt) {
    updateVacuumConstraint();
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
    const metrics = getVacuumMetrics();
    const cupPosition = robot.vacuum.cupBody.getPosition();
    const objectPosition = robot.vacuum.objectBody.getPosition();
    const forceDirection = cupPosition.clone().sub(objectPosition);
    const forceLength = forceDirection.length();
    if (forceLength > 1e-5) {
        forceDirection.normalize();
        view.forceArrow.setLocalScale(0.035, forceLength, 0.035);
        view.forceArrow.setPosition(objectPosition.clone().add(cupPosition).mulScalar(0.5));
        view.forceArrow.setRotation(alignFromY(forceDirection));
    }
    view.forceArrow.enabled = document.getElementById('force-arrow').checked &&
        robot.vacuum.attached;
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
    updateVacuumReadouts();
    document.getElementById('task-state').textContent = task.state + (task.paused ? ' (paused)' : '');
    document.getElementById('cycle-time').textContent = task.elapsed.toFixed(2) + ' s';
    document.getElementById('task-counts').textContent =
        task.successes + ' / ' + task.failures;
    document.getElementById('task-failure').textContent = task.lastFailure || '–';
}

function updateVacuumReadouts() {
    const metrics = getVacuumMetrics();
    document.getElementById('cup-diameter').textContent =
        (CUP_DIAMETER * 1000).toFixed(0) + ' mm';
    document.getElementById('vacuum-pressure-reading').textContent =
        vacuumPressureKPa.toFixed(1) + ' kPa';
    document.getElementById('cup-contact').textContent = cupContact ? 'contact' : 'none';
    document.getElementById('seal-gap').textContent =
        (metrics.gap * 1000).toFixed(1) + ' mm / ' +
        (metrics.alignment / DEG).toFixed(1) + ' deg';
    document.getElementById('seal-efficiency-reading').textContent =
        (effectiveEfficiency * 100).toFixed(0) + ' %';
    document.getElementById('suction-force').textContent =
        metrics.maxForce.toFixed(1) + ' / ' + suctionForce.toFixed(1) + ' N';
    document.getElementById('force-margin').textContent =
        (metrics.maxForce - metrics.weight).toFixed(1) + ' N';
    const state = document.getElementById('suction-state');
    state.textContent = suctionState;
    state.className = suctionState === 'SEALED' || suctionState === 'PLACED'
        ? 'sealed' : (suctionState === 'INSUFFICIENT' || suctionState === 'LEAKING' ? 'warning' : '');
    robot.vacuumState = {
        state: suctionState, maxForce: metrics.maxForce, weight: metrics.weight,
        appliedForce: suctionForce, attached: robot.vacuum.attached
    };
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
        'vacuum-enabled', 'vacuum-pressure', 'seal-efficiency', 'object-mass']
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

function syncVacuumControls() {
    vacuumPressureKPa = clamp(vacuumPressureKPa, VACUUM_PRESSURE_MIN, VACUUM_PRESSURE_MAX);
    sealEfficiency = clamp(sealEfficiency, 0.05, 1);
    objectMass = clamp(objectMass, 0.2, 5);
    document.getElementById('vacuum-enabled').checked = vacuumEnabled;
    document.getElementById('vacuum-pressure').value = vacuumPressureKPa;
    document.getElementById('vacuum-pressure-value').textContent =
        vacuumPressureKPa.toFixed(1) + ' kPa';
    document.getElementById('seal-efficiency').value = sealEfficiency;
    document.getElementById('seal-efficiency-value').textContent =
        (sealEfficiency * 100).toFixed(0) + ' %';
    document.getElementById('object-mass').value = objectMass;
    document.getElementById('object-mass-value').textContent = objectMass.toFixed(1) + ' kg';
    if (robot?.vacuum) {
        robot.vacuum.objectBody.rigidbody.mass = objectMass;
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
    objectMass = 1;
    vacuumEnabled = false;
    vacuumPressureKPa = 5;
    sealEfficiency = 0.95;
    effectiveEfficiency = 0.95;
    suctionState = 'SEARCHING';
    suctionForce = 0;
    cupContact = false;
    everAttached = false;
    leakStartTime = 0;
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
    document.getElementById('force-arrow').checked = true;
    robot.view.targetAxes.entity.enabled = true;
    robot.view.trail.setVisible(true);
    setAxes(true);
    setPhysicsShapes(true);
    setDemo(true);
    syncVacuumControls();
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
    document.getElementById('vacuum-enabled').addEventListener('change', event => {
        vacuumEnabled = event.target.checked;
        if (!vacuumEnabled) releaseSuction();
        syncVacuumControls();
    });
    document.getElementById('vacuum-pressure').addEventListener('input', event => {
        vacuumPressureKPa = Number(event.target.value);
        syncVacuumControls();
    });
    document.getElementById('seal-efficiency').addEventListener('input', event => {
        sealEfficiency = Number(event.target.value);
        syncVacuumControls();
    });
    document.getElementById('object-mass').addEventListener('input', event => {
        objectMass = Number(event.target.value);
        syncVacuumControls();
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
    document.getElementById('force-arrow').addEventListener('change', event => {
        robot.view.forceArrow.enabled = event.target.checked && robot.vacuum.attached;
    });
    document.getElementById('scenario').addEventListener('change', event => {
        scenario = event.target.value;
        resetSimulation();
    });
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
    OBJECT_HEIGHT, CUP_DIAMETER, CUP_HEIGHT, OFF_ANGLE_TILT, POSES,
    LIFT_HEIGHT: LIFT_TASK_HEIGHT, LINEAR_SPEED,
    PICK_JOINTS, CARRY_PICK_JOINTS, CARRY_PLACE_JOINTS,
    PLACE_JOINTS, PLACE_REST_JOINTS, OFF_ANGLE_PICK_JOINTS,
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
    get task() { return task; },
    get placeObjectPose() { return placeObjectPose; },
    get pickObjectPose() { return pickObjectPose; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get vacuumEnabled() { return vacuumEnabled; },
    set vacuumEnabled(value) { vacuumEnabled = value; },
    get vacuumPressureKPa() { return vacuumPressureKPa; },
    set vacuumPressureKPa(value) { vacuumPressureKPa = value; },
    get sealEfficiency() { return sealEfficiency; },
    set sealEfficiency(value) { sealEfficiency = value; },
    get effectiveEfficiency() { return effectiveEfficiency; },
    get cupContact() { return cupContact; },
    get vacuumState() { return robot.vacuumState; },
    get objectMass() { return objectMass; },
    set objectMass(value) { objectMass = value; },
    get device() { return device; },
    rotate: rotateLocal,
    getJointAngle,
    commandAngles,
    physicalToolPosition,
    toolRotation() { return physicalToolPose(robot.tool).rotation; },
    getVacuumMetrics,
    jointAnchorGap,
    startJointMove,
    startLinearMove,
    syncVacuumControls,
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
    // The object hangs on the cup by friction alone. With friction along one
    // direction of a contact it crept 43 mm across the cup on the way.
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
