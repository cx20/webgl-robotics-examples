import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    FixedStepLoop, GRAVITY, RAPIER_URL, RAPIER_VERSION, RHODONITE_VERSION,
    addVector, createApp, createMaterial, createMesh, createStage,
    disposeEntities, loadRapier, refreshEntities, render, rotateVector,
    setEntityPose
} from '../rhodonite-rapier-common.js?v=20261211a';
import {
    DEG, LeftHanded, RobotKinematics, rotateVector as rotateKinematic
} from './kinematics.js';
import { InverseKinematics } from './inverse_kinematics.js';
import { PickAndPlaceTask } from './task_state_machine.js';
import {
    GROUP, bodyBottom, clamp, collidersTouch, createArm, createBody,
    createFixedJoint, createFrame, createPrismaticJoint, createStaticWorldBody,
    createTrail, driveRobotMotors, formatVector, getJointAngle, jointAnchorGap,
    physicalToolPose, quaternionAngle, rotateKinematicLocal, syncArmVisuals,
    setKinematicPose, syncFrame
} from './arm.js?v=20261226a';

const TIME_STEP = 1 / 240;
// Rapier's default contacts are soft (30 Hz): the fingers sank 14 mm into the
// object.
const CONTACT_FREQUENCY = 240;
// Rapier 0.21 also uses the contact points of two shapes again until they have
// moved some way. A finger that opened 6 mm away from a turned object then
// pushed it and tilted it by 4 degrees. The distance goes with the length unit
// (m).
const LENGTH_UNIT = 0.05;
// A contact starts 20 mm before two shapes touch, as with a length unit of 1 m.
const CONTACT_PREDICTION = 0.02;
const JOINT_SPECS = [
    { name: 'J1', label: 'Base yaw', min: -150, max: 150, home: 0, torque: 160, speed: 45, color: '#387ace', axis: 'y' },
    { name: 'J2', label: 'Shoulder pitch', min: -80, max: 80, home: -25, torque: 240, speed: 40, color: '#e89538', axis: 'z' },
    { name: 'J3', label: 'Elbow pitch', min: -135, max: 135, home: 60, torque: 180, speed: 45, color: '#20a69a', axis: 'z' },
    { name: 'J4', label: 'Wrist yaw', min: -170, max: 170, home: 20, torque: 60, speed: 60, color: '#7356c5', axis: 'y' },
    { name: 'J5', label: 'Wrist pitch', min: -120, max: 120, home: 25, torque: 50, speed: 60, color: '#d14f7f', axis: 'z' },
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
const CENTER_STIFFNESS = 12000;
const CENTER_DAMPING = 160;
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
    maxIterations: 12,
    damping: 0.05,
    maxStepDegrees: 5,
    positionTolerance: 0.00002,
    orientationTolerance: 0.002 * DEG,
    multiStart: false
};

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
        Math.atan2(forearm * Math.sin(elbow),
            upper + forearm * Math.cos(elbow));
    return [
        yawDegrees, shoulder / DEG, elbow / DEG, 0,
        180 - (shoulder + elbow) / DEG, 0
    ];
}

const PICK_JOINTS = graspJoints(-TASK_YAW, GRASP_TOOL_HEIGHT);
const CARRY_PICK_JOINTS = graspJoints(
    -TASK_YAW, GRASP_TOOL_HEIGHT + LIFT_TASK_HEIGHT);
const CARRY_PLACE_JOINTS = graspJoints(
    TASK_YAW, GRASP_TOOL_HEIGHT + LIFT_TASK_HEIGHT);
const PRE_PLACE_JOINTS = graspJoints(
    TASK_YAW, GRASP_TOOL_HEIGHT + PRE_PLACE_HEIGHT);
const PLACE_JOINTS = graspJoints(
    TASK_YAW, GRASP_TOOL_HEIGHT + RELEASE_CLEARANCE);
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
const staticEntities = [];
const materials = {};
let app;
let stage;
let world;
let floorBody;
let floorOverlay;
let robot;
let loop;
let manualMode = false;
let lastFrameTime = 0;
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
let fingerFriction = 1;
let objectMass = 1;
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
    document.getElementById('error').textContent =
        'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    loop?.stop();
}

function plain(x, y, z) {
    return { x, y, z };
}

function identity() {
    return { x: 0, y: 0, z: 0, w: 1 };
}

function smootherstep(value) {
    const x = clamp(value, 0, 1);
    return x * x * x * (x * (6 * x - 15) + 10);
}

function quinticSeconds(distance, speed, acceleration) {
    return Math.max(
        1.875 * distance / speed,
        Math.sqrt(5.774 * distance / acceleration));
}

function commandAngles() {
    return robot.joints.map(joint => joint.command);
}

function createMaterials() {
    Object.assign(materials, {
        floor: createMaterial(app.engine, '#e2e8f0', { shadow: true }),
        base: createMaterial(app.engine, '#48576b'),
        j1: createMaterial(app.engine, '#387ace'),
        j2: createMaterial(app.engine, '#e89538'),
        j3: createMaterial(app.engine, '#20a69a'),
        j4: createMaterial(app.engine, '#7356c5'),
        j5: createMaterial(app.engine, '#d14f7f'),
        j6: createMaterial(app.engine, '#c77f16'),
        tool: createMaterial(app.engine, '#65758c'),
        shape: createMaterial(app.engine, '#ff2bd6', { wireframe: true }),
        grid: createMaterial(app.engine, '#bac7d8', { lighting: false }),
        palm: createMaterial(app.engine, '#f0b429'),
        left: createMaterial(app.engine, '#f2c94c'),
        right: createMaterial(app.engine, '#41b6c4'),
        object: createMaterial(app.engine, '#d64b4b'),
        pickTray: createMaterial(app.engine, '#35a76f'),
        placeTray: createMaterial(app.engine, '#397fd1'),
        axisRed: createMaterial(app.engine, '#e23b3b', { lighting: false }),
        axisGreen: createMaterial(app.engine, '#29a65b', { lighting: false }),
        axisBlue: createMaterial(app.engine, '#3276d2', { lighting: false }),
        target: createMaterial(app.engine, '#139b64'),
        marker: createMaterial(app.engine, '#d32955'),
        trail: createMaterial(app.engine, '#d32955')
    });
}

function createStaticScene() {
    const floor = createMesh(app.engine, {
        type: 'box',
        size: plain(12, 0.10, 12),
        position: plain(0, -0.05, 0),
        material: materials.floor
    });
    floorOverlay = createMesh(app.engine, {
        type: 'box',
        size: plain(12, 0.10, 12),
        position: plain(0, -0.05, 0),
        material: materials.shape
    });
    staticEntities.push(floor, floorOverlay);
    for (let index = -6; index <= 6; index++) {
        staticEntities.push(
            createMesh(app.engine, {
                type: 'box', size: plain(0.008, 0.004, 12),
                position: plain(index, 0.002, 0), material: materials.grid
            }),
            createMesh(app.engine, {
                type: 'box', size: plain(12, 0.004, 0.008),
                position: plain(0, 0.002, index), material: materials.grid
            }));
    }
}

function addOverlay(record, name, type, size) {
    const entity = createMesh(app.engine, {
        type,
        size: type === 'box' ? size : undefined,
        radius: type === 'cylinder' ? size.x * 0.5 : undefined,
        height: type === 'cylinder' ? size.y : undefined,
        material: materials.shape
    });
    const overlay = { entity, source: record, name };
    robot.extraOverlays.push(overlay);
    robot.visualEntities.push(entity);
    return overlay;
}

function registerBody(record) {
    robot.bodies.push(record);
    robot.visualEntities.push(record.mesh);
    return record;
}

function createGripper() {
    const toolRotation = robot.tool.getRotation();
    const toolEnd = robot.toolEnd;
    const palmCenter = toolEnd.add(
        rotateKinematic(new LeftHanded.Vector3(0, 0.10, 0), toolRotation));
    const palm = registerBody(createBody(app, world, {
        name: 'gripper-palm',
        type: 'box',
        size: plain(0.52, 0.10, 0.24),
        position: palmCenter,
        rotation: toolRotation,
        mass: 0.3,
        material: materials.palm,
        group: GROUP.gripper,
        mask: 0
    }));
    const palmFixed = createFixedJoint(world, {
        bodyA: palm.body,
        bodyB: robot.tool.body,
        position: toolEnd,
        rotation: toolRotation,
        contactsEnabled: false
    });
    const axis = rotateKinematic(
        new LeftHanded.Vector3(1, 0, 0), toolRotation);
    const fingers = [-1, 1].map(side => {
        const initialOffset = side * GRIPPER_INITIAL_OPENING / 2;
        const position = palmCenter.add(rotateKinematic(
            new LeftHanded.Vector3(initialOffset, 0.28, 0), toolRotation));
        const body = registerBody(createBody(app, world, {
            name: side < 0 ? 'finger-left' : 'finger-right',
            type: 'box',
            size: plain(0.08, 0.24, 0.18),
            position,
            rotation: toolRotation,
            mass: 0.15,
            friction: fingerFriction,
            material: side < 0 ? materials.left : materials.right,
            group: GROUP.gripper,
            mask: GROUP.table | GROUP.object
        }));
        const limits = [
            side * GRIPPER_MIN_OPENING / 2,
            side * GRIPPER_MAX_OPENING / 2
        ];
        const joint = createPrismaticJoint(world, {
            bodyA: palm.body,
            bodyB: body.body,
            position,
            axis,
            limitMin: Math.min(...limits) - initialOffset,
            limitMax: Math.max(...limits) - initialOffset,
            maxMotorForce: gripForce
        });
        return {
            side,
            body,
            initialOffset,
            slider: { joint, type: 'slider' },
            contact: false,
            lastContactTick: -100000
        };
    });
    robot.jointEntities.push(palmFixed, ...fingers.map(finger =>
        finger.slider.joint));
    addOverlay(palm, 'palm-shape', 'box', plain(0.52, 0.10, 0.24));
    for (const finger of fingers) {
        addOverlay(finger.body, finger.body.name + '-shape', 'box',
            plain(0.08, 0.24, 0.18));
    }
    return {
        palm,
        palmCenter,
        fingers,
        slipDistance: 0,
        lastPlaceTick: -100000,
        objectOnPlace: false
    };
}

function createVisualization() {
    const marker = createMesh(app.engine, {
        type: 'sphere', radius: 0.0375, material: materials.marker
    });
    const targetMarker = createMesh(app.engine, {
        type: 'sphere', radius: 0.05, material: materials.target
    });
    const axes = createFrame(app, materials, 0.22);
    const targetAxes = createFrame(app, materials, 0.30, true);
    const trail = createTrail(app, materials.trail);
    robot.visualEntities.push(
        marker, targetMarker, ...axes.entities, ...targetAxes.entities,
        ...trail.entities);
    return { marker, targetMarker, axes, targetAxes, trail };
}

function createPhysicsWorld() {
    world = new RAPIER.World({ x: 0, y: GRAVITY, z: 0 });
    world.timestep = TIME_STEP;
    world.numSolverIterations = 48;
    world.numInternalPgsIterations = 2;
    world.lengthUnit = LENGTH_UNIT;
    world.integrationParameters.normalizedPredictionDistance =
        CONTACT_PREDICTION / LENGTH_UNIT;
    world.integrationParameters.contact_natural_frequency = CONTACT_FREQUENCY;
    floorBody = createStaticWorldBody(world, {
        type: 'box',
        size: plain(12, 0.10, 12),
        position: plain(0, -0.05, 0),
        rotation: identity(),
        mass: 0,
        friction: 0.8,
        group: GROUP.world,
        mask: GROUP.object | GROUP.gripper | GROUP.arm
    });
    robot = createArm({
        app,
        world,
        specs: JOINT_SPECS,
        angles: INITIAL_JOINTS,
        materials,
        toolMass: 0.3,
        armMask: GROUP.world | GROUP.table
    });
    robot.gripper = createGripper();
    pickPose = RobotKinematics.forward(PICK_JOINTS);
    pickObjectPose = gripperObjectPose(pickPose);
    placeObjectPose = gripperObjectPose(
        RobotKinematics.forward(PLACE_REST_JOINTS));
    function station(name, pose, material) {
        const body = registerBody(createBody(app, world, {
            name,
            type: 'box',
            size: plain(0.72, TRAY_HEIGHT, 0.72),
            position: plain(pose.position.x, TRAY_HEIGHT / 2, pose.position.z),
            rotation: identity(),
            mass: 0,
            friction: 0.9,
            material,
            group: GROUP.table,
            mask: GROUP.object | GROUP.gripper
        }));
        addOverlay(body, name + '-shape', 'box',
            plain(0.72, TRAY_HEIGHT, 0.72));
        return body;
    }
    pickStation = station('pick-tray', TRAY_CENTRE, materials.pickTray);
    placeStation = station('place-tray', placeObjectPose, materials.placeTray);
    const object = registerBody(createBody(app, world, {
        name: 'grasp-object',
        type: 'box',
        size: plain(0.18, OBJECT_HEIGHT, 0.18),
        position: robot.gripper.palmCenter.add(rotateKinematic(
            new LeftHanded.Vector3(0, GRASP_FROM_PALM + approachHeight, 0),
            robot.tool.getRotation())),
        rotation: robot.tool.getRotation(),
        mass: objectMass,
        friction: 1,
        material: materials.object,
        group: GROUP.object,
        mask: GROUP.world | GROUP.table | GROUP.gripper
    }));
    robot.gripper.objectBody = object;
    robot.gripper.object = object;
    addOverlay(object, 'object-shape', 'box',
        plain(0.18, OBJECT_HEIGHT, 0.18));
    robot.view = createVisualization();
    targetPose = RobotKinematics.forward(JOINT_SPECS.map(spec => spec.home));
    ikResult = null;
    lastToolPosition = physicalToolPosition();
    physicsTicks = 0;
    task = new PickAndPlaceTask({ enter: enterTaskState });
    task.reset(scenario);
    refreshEntities(app, staticEntities.concat(robot.visualEntities));
    syncVisuals();
}

function gripperObjectPose(toolPose) {
    return {
        position: toolPose.position.add(rotateKinematic(
            new LeftHanded.Vector3(0, GRASP_OFFSET, 0),
            toolPose.rotation)),
        rotation: toolPose.rotation.clone()
    };
}

function startJointMove(angles, forTask) {
    let duration = MOVE_MIN_SECONDS;
    robot.joints.forEach((joint, index) => {
        duration = Math.max(duration, quinticSeconds(
            Math.abs(angles[index] - joint.command),
            joint.spec.speed,
            joint.spec.speed * JOINT_ACCELERATION));
    });
    motion = {
        linear: false,
        task: Boolean(forTask),
        from: commandAngles(),
        velocity: robot.joints.map(joint => joint.commandRate),
        to: angles.slice(),
        duration,
        elapsed: 0
    };
}

function startLinearMove(pose, speed, forTask) {
    const from = RobotKinematics.forward(commandAngles());
    motion = {
        linear: true,
        task: Boolean(forTask),
        fromPose: {
            position: from.position.clone(),
            rotation: from.rotation.clone()
        },
        toPose: {
            position: pose.position.clone(),
            rotation: pose.rotation.clone()
        },
        duration: Math.max(
            MOVE_MIN_SECONDS,
            quinticSeconds(
                LeftHanded.Vector3.Distance(from.position, pose.position),
                speed, LINEAR_ACCELERATION),
            quinticSeconds(
                quaternionAngle(from.rotation, pose.rotation),
                ANGULAR_SPEED, ANGULAR_SPEED * 2)),
        elapsed: 0
    };
}

function updateCommand(dt) {
    const hold = Boolean(
        motion && motion.task && (!autoDemo || task.paused));
    motionRate = clamp(
        motionRate + (hold ? -dt : dt) / PAUSE_RAMP_SECONDS, 0, 1);
    const previous = commandAngles();
    if (motion) {
        motion.elapsed = Math.min(
            motion.duration, motion.elapsed + dt * motionRate);
        const progress = motion.elapsed / motion.duration;
        const blend = smootherstep(progress);
        let angles = previous;
        if (motion.linear) {
            const result = InverseKinematics.solve(previous, {
                position: LeftHanded.Vector3.Lerp(
                    motion.fromPose.position,
                    motion.toPose.position, blend),
                rotation: LeftHanded.Quaternion.Slerp(
                    motion.fromPose.rotation,
                    motion.toPose.rotation, blend)
            }, JOINT_SPECS, TRACKING_IK);
            trackingLost = !result.converged;
            if (result.converged) angles = result.angles;
        } else {
            const coast = motion.elapsed * (1 - progress / 2);
            angles = motion.to.map((target, index) => {
                const from = motion.from[index] +
                    motion.velocity[index] * coast;
                return from + (target - from) * blend;
            });
        }
        robot.joints.forEach((joint, index) => {
            joint.command = clamp(
                angles[index], joint.spec.min, joint.spec.max);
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
    const axis = rotateKinematic(
        new LeftHanded.Vector3(1, 0, 0),
        robot.gripper.palm.getRotation());
    return robot.gripper.fingers.map(finger =>
        finger.body.getPosition().subtract(palmPosition).dot(axis));
}

function getGripperOpening() {
    const offsets = fingerOffsets();
    return offsets[1] - offsets[0];
}

function updateGripperMotors(dt) {
    const acceleration =
        GRIPPER_RESPONSE * GRIPPER_RESPONSE *
            (gripperOpening - gripperCommand) -
        2 * GRIPPER_RESPONSE * gripperRate;
    gripperRate = clamp(
        gripperRate + acceleration * dt,
        -GRIPPER_OPENING_SPEED, GRIPPER_OPENING_SPEED);
    gripperCommand += gripperRate * dt;
    const offsets = fingerOffsets();
    const center = (offsets[0] + offsets[1]) / 2;
    const centerRate = (center - gripperCenter) / dt;
    gripperCenter = center;
    const squeezing = offsets[1] - offsets[0] > gripperCommand + 0.005;
    const bias = squeezing
        ? clamp(CENTER_STIFFNESS * center + CENTER_DAMPING * centerRate,
            -0.8 * gripForce, 0.8 * gripForce)
        : 0;
    robot.gripper.fingers.forEach((finger, index) => {
        const target = finger.side * gripperCommand / 2;
        const velocity = clamp(
            finger.side * gripperRate / 2 +
                FINGER_GAIN * (target - offsets[index]),
            -GRIPPER_FINGER_SPEED, GRIPPER_FINGER_SPEED);
        finger.slider.joint.configureMotorVelocity(velocity, 2000);
        finger.slider.joint.setMotorMaxForce(
            Math.max(0, gripForce + finger.side * bias / 2));
    });
}

function updateGraspState(dt) {
    const gripper = robot.gripper;
    for (const finger of gripper.fingers) {
        if (collidersTouch(
            finger.body.collider, gripper.objectBody.collider)) {
            finger.lastContactTick = physicsTicks;
        }
        finger.contact =
            physicsTicks - finger.lastContactTick <= CONTACT_HOLD_TICKS;
    }
    if (collidersTouch(
        gripper.objectBody.collider, placeStation.collider)) {
        gripper.lastPlaceTick = physicsTicks;
    }
    gripper.objectOnPlace =
        physicsTicks - gripper.lastPlaceTick <= CONTACT_HOLD_TICKS;
    const objectPosition = gripper.objectBody.getPosition();
    const palmPosition = gripper.palm.getPosition();
    const relative = rotateKinematic(
        objectPosition.subtract(palmPosition),
        gripper.palm.getRotation().conjugate());
    const slipSpeed = lastObjectLocal
        ? LeftHanded.Vector3.Distance(relative, lastObjectLocal) / dt
        : 0;
    lastObjectLocal = relative.clone();
    smoothSlipSpeed += (slipSpeed - smoothSlipSpeed) * Math.min(1, dt / SLIP_FILTER);
    const inGripWindow =
        Math.abs(relative.x) < gripperOpening * 0.55 &&
        Math.abs(relative.y - GRASP_FROM_PALM) < 0.18;
    const bothContacts =
        gripper.fingers[0].contact && gripper.fingers[1].contact;
    const closed = gripperOpening <= 0.38;
    if (bothContacts && inGripWindow) {
        if (!everGrasped) {
            graspAnchorLocal = relative.clone();
            everGrasped = true;
        }
        gripper.slipDistance =
            LeftHanded.Vector3.Distance(graspAnchorLocal, relative);
        // Whether the grasp holds is measured, not worked out from the grip
        // force: the object slips while it moves between the fingers.
        graspState = smoothSlipSpeed > SLIP_SPEED ? 'SLIPPING' : 'GRASPED';
    } else if (everGrasped && closed) {
        graspState =
            objectPosition.y < TRAY_HEIGHT
                ? 'DROPPED'
                : 'SLIPPING';
    } else if (gripper.objectOnPlace &&
        !gripper.fingers.some(finger => finger.contact)) {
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
    const position = robot.gripper.objectBody.getPosition();
    const objectBottom = bodyBottom(robot.gripper.objectBody);
    const speed = robot.gripper.objectBody.rigidbody.linearVelocity.length();
    return {
        positionError: LeftHanded.Vector3.Distance(
            targetPose.position, physical.position),
        orientationError: quaternionAngle(
            targetPose.rotation, physical.rotation),
        toolSpeed,
        motionDone: !taskMotion || taskMotion.done,
        opening: getGripperOpening(),
        graspState,
        leftContact: robot.gripper.fingers[0].contact,
        rightContact: robot.gripper.fingers[1].contact,
        objectAbovePick: position.y >
            pickObjectPose.position.y + 0.22,
        objectAtPlace: robot.gripper.objectOnPlace &&
            Math.hypot(
                position.x - placeObjectPose.position.x,
                position.z - placeObjectPose.position.z) < 0.05 &&
            Math.abs(objectBottom - TRAY_HEIGHT) < 0.02 &&
            speed < 0.05
    };
}

function setTaskMove(angles, linear, speed) {
    setTargetFromAngles(angles);
    ikResult = InverseKinematics.solve(
        angles, targetPose, JOINT_SPECS, TRACKING_IK);
    robot.joints.forEach((joint, index) => {
        joint.target = angles[index];
    });
    if (document.getElementById('J1-target')) syncTargetControls();
    taskMotion = {
        angles: angles.slice(),
        linear: Boolean(linear),
        speed,
        done: false
    };
    if (linear) {
        startLinearMove(targetPose, speed || LINEAR_SPEED, true);
    } else {
        startJointMove(angles, true);
    }
}

function resumeTaskMotion() {
    if (!taskMotion || (motion && motion.task)) return;
    if (!taskMotion.done ||
        robot.joints.some((joint, index) =>
            Math.abs(joint.command - taskMotion.angles[index]) > 0.01)) {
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
        gripForce = scenario === 'low-force'
            ? 2
            : scenario === 'heavy' ? 8 : 35;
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
        ? LeftHanded.Vector3.Distance(toolPosition, lastToolPosition) / dt
        : 0;
    lastToolPosition = toolPosition;
    if (autoDemo) {
        demoTime += dt;
    }
    if (task && (autoDemo || !task.paused)) {
        task.update(dt, getTaskContext());
    }
    if (!autoDemo && manualGoal &&
        document.getElementById('continuous').checked &&
        physicsTicks % 10 === 0) solveTarget(false);
    updateCommand(dt);
    driveRobotMotors(robot, JOINT_GAIN, JOINT_MAX_SPEED);
    updateGripperMotors(dt);
    world.step();
    physicsTicks++;
}

function solveTarget(force, seedAngles) {
    const seed = seedAngles || robot.joints.map(joint => joint.target);
    if (force) manualGoal = true;
    const result = InverseKinematics.solve(seed, targetPose, JOINT_SPECS, {
        maxIterations: force ? 120 : 36,
        damping: 0.08,
        maxStepDegrees: 5,
        positionTolerance: 0.0005,
        orientationTolerance: 0.05 * DEG
    });
    if (!result.angles.every(Number.isFinite) || !result.withinLimits) {
        throw new Error('IK produced invalid joint values.');
    }
    ikResult = result;
    robot.joints.forEach((joint, index) => {
        joint.target = result.angles[index];
    });
    const heading = motion && !motion.linear && !motion.task
        ? motion.to
        : commandAngles();
    if (result.angles.some((angle, index) =>
        Math.abs(angle - heading[index]) > 0.01)) {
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
    targetPose = {
        position: pose.position.clone(),
        rotation: pose.rotation.clone()
    };
    if (syncControls) syncTargetPoseControls();
}

function syncTargetPoseControls() {
    const euler = targetPose.rotation.toEulerAngles();
    document.getElementById('target-x').value =
        targetPose.position.x.toFixed(3);
    document.getElementById('target-y').value =
        targetPose.position.y.toFixed(3);
    document.getElementById('target-z').value =
        targetPose.position.z.toFixed(3);
    document.getElementById('target-pitch').value =
        (euler.x / DEG).toFixed(1);
    document.getElementById('target-yaw').value =
        (euler.y / DEG).toFixed(1);
    document.getElementById('target-roll').value =
        (euler.z / DEG).toFixed(1);
}

function applyPose(name) {
    const pose = POSES[name];
    if (!pose) throw new Error('Unknown pose preset: ' + name);
    setDemo(false);
    setTargetFromAngles(pose);
    document.getElementById('pose').value = name;
    solveTarget(true, pose);
}

function syncVisuals() {
    if (!robot) return;
    syncArmVisuals(robot);
    const view = robot.view;
    const current = RobotKinematics.forward(
        robot.joints.map(getJointAngle));
    setKinematicPose(
        view.marker, current.position, current.rotation);
    syncFrame(
        view.axes, current.position, current.rotation);
    setKinematicPose(
        view.targetMarker, targetPose.position, targetPose.rotation);
    syncFrame(
        view.targetAxes, targetPose.position, targetPose.rotation);
}

function updateReadouts() {
    if (!robot) return;
    for (const joint of robot.joints) {
        const angle = getJointAngle(joint);
        if (!Number.isFinite(angle)) {
            reportError(new Error(
                'Non-finite physics state. Reload the page to restart.'));
            return;
        }
        document.getElementById(joint.spec.name + '-current').textContent =
            angle.toFixed(1) + ' deg';
        document.getElementById(joint.spec.name + '-target-value').textContent =
            joint.target.toFixed(1) + ' deg';
    }
    const current = RobotKinematics.forward(
        robot.joints.map(getJointAngle));
    const physical = physicalToolPose(robot.tool);
    const view = robot.view;
    setKinematicPose(
        view.marker, current.position, current.rotation);
    syncFrame(view.axes, current.position, current.rotation);
    setKinematicPose(
        view.targetMarker, targetPose.position, targetPose.rotation);
    syncFrame(
        view.targetAxes, targetPose.position, targetPose.rotation);
    if (document.getElementById('trail').checked) {
        view.trail.add(physical.position);
    }
    if (autoDemo) syncTargetPoseControls();
    const physicalPositionError = LeftHanded.Vector3.Distance(
        targetPose.position, physical.position);
    const physicalOrientationError = quaternionAngle(
        targetPose.rotation, physical.rotation);
    document.getElementById('ik-position').textContent = ikResult
        ? formatVector(ikResult.pose.position) : 'Not solved';
    document.getElementById('physics-position').textContent =
        formatVector(physical.position);
    document.getElementById('position-error').textContent = ikResult
        ? (ikResult.positionError * 1000).toFixed(2) + ' mm' : '--';
    document.getElementById('orientation-error').textContent = ikResult
        ? ikResult.orientationError.toFixed(2) + ' deg' : '--';
    document.getElementById('physical-error').textContent =
        (physicalPositionError * 1000).toFixed(1) + ' mm / ' +
        physicalOrientationError.toFixed(2) + ' deg';
    document.getElementById('iterations').textContent = ikResult
        ? ikResult.iterations + ' / ' +
            ikResult.manipulability.toExponential(1)
        : '--';
    document.getElementById('ik-status').textContent =
        ikResult ? ikResult.status : 'Ready';
    robot.ikError = {
        position: physicalPositionError,
        orientation: physicalOrientationError
    };
    updateGripperReadouts();
    document.getElementById('task-state').textContent =
        task.state + (task.paused ? ' (paused)' : '');
    document.getElementById('cycle-time').textContent =
        task.elapsed.toFixed(2) + ' s';
    document.getElementById('task-counts').textContent =
        task.successes + ' / ' + task.failures;
    document.getElementById('task-failure').textContent =
        task.lastFailure || '–';
}

function updateGripperReadouts() {
    const offsets = fingerOffsets();
    const [left, right] = robot.gripper.fingers;
    document.getElementById('gripper-opening').textContent =
        (getGripperOpening() * 1000).toFixed(0) + ' mm / ' +
        (offsets[0] * 1000).toFixed(0) + ', ' +
        (offsets[1] * 1000).toFixed(0) + ' mm';
    document.getElementById('gripper-contacts').textContent =
        (left.contact ? 'contact' : 'none') + ' / ' +
        (right.contact ? 'contact' : 'none');
    document.getElementById('gripper-slip').textContent =
        (robot.gripper.slipDistance * 1000).toFixed(0) + ' mm';
    const state = document.getElementById('grasp-state');
    state.textContent = graspState;
    state.className = graspState === 'GRASPED'
        ? 'grasped'
        : graspState === 'SLIPPING'
            ? 'slipping'
            : graspState === 'DROPPED' ? 'dropped' : '';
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
    [
        'target-x', 'target-y', 'target-z', 'target-pitch',
        'target-yaw', 'target-roll', 'opening', 'grip-force',
        'friction', 'object-mass', 'open-gripper', 'close-gripper'
    ].forEach(id => {
        document.getElementById(id).disabled = enabled;
    });
    document.getElementById('scenario').disabled = enabled;
}

function setPhysicsShapes(visible) {
    physicsShapesVisible = visible;
    for (const overlay of robot.overlays.concat(robot.extraOverlays)) {
        overlay.entity.getSceneGraph().isVisible = visible;
    }
    floorOverlay.getSceneGraph().isVisible = visible;
    document.getElementById('shapes').checked = visible;
}

function setAxes(visible) {
    for (const axis of robot.axes) {
        axis.entity.getSceneGraph().isVisible = visible;
    }
    document.getElementById('axes').checked = visible;
}

function syncTargetControls() {
    for (const joint of robot.joints) {
        document.getElementById(joint.spec.name + '-target').value =
            joint.target;
        document.getElementById(
            joint.spec.name + '-target-value').textContent =
            joint.target.toFixed(1) + ' deg';
    }
}

function syncGripperControls() {
    gripperOpening = clamp(
        gripperOpening, GRIPPER_MIN_OPENING, GRIPPER_MAX_OPENING);
    gripForce = clamp(gripForce, 0, 80);
    fingerFriction = clamp(fingerFriction, 0.1, 1.5);
    objectMass = clamp(objectMass, 0.2, 5);
    document.getElementById('opening').value = gripperOpening;
    document.getElementById('opening-value').textContent =
        (gripperOpening * 1000).toFixed(0) + ' mm';
    document.getElementById('grip-force').value = gripForce;
    document.getElementById('grip-force-value').textContent =
        gripForce.toFixed(0) + ' N';
    document.getElementById('friction').value = fingerFriction;
    document.getElementById('friction-value').textContent =
        fingerFriction.toFixed(2);
    document.getElementById('object-mass').value = objectMass;
    document.getElementById('object-mass-value').textContent =
        objectMass.toFixed(1) + ' kg';
    if (robot?.gripper) {
        robot.gripper.objectBody.collider.setMass(objectMass);
        for (const finger of robot.gripper.fingers) {
            finger.body.collider.setFriction(fingerFriction);
        }
    }
}

function disposeWorld() {
    if (robot) disposeEntities(app.engine, robot.visualEntities);
    world?.free();
}

function resetSimulation() {
    disposeWorld();
    loop.reset();
    stage.resetCamera();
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
    createPhysicsWorld();
    syncControls();
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    world.gravity = { x: 0, y: GRAVITY, z: 0 };
    document.getElementById('pose').value = 'home';
    document.getElementById('continuous').checked = true;
    document.getElementById('scenario').value = scenario;
    document.getElementById('target-axes').checked = true;
    document.getElementById('trail').checked = true;
    for (const entity of robot.view.targetAxes.entities) {
        entity.getSceneGraph().isVisible = true;
    }
    robot.view.trail.setVisible(true);
    setAxes(true);
    setPhysicsShapes(true);
    setDemo(true);
    syncGripperControls();
    for (const joint of robot.joints) {
        document.getElementById(joint.spec.name + '-torque').value =
            joint.torque;
        document.getElementById(
            joint.spec.name + '-torque-value').textContent =
            joint.torque + ' N m';
    }
    syncTargetControls();
    syncTargetPoseControls();
    updateReadouts();
}

function setupControls() {
    const container = document.getElementById('joints');
    for (const spec of JOINT_SPECS) {
        const section = document.createElement('section');
        section.className = 'joint';
        section.innerHTML =
            '<h2 style="color:' + spec.color + '">' + spec.name +
            ' / ' + spec.label + '</h2>' +
            '<label for="' + spec.name + '-target">' +
            spec.name + ' IK solution angle<output id="' +
            spec.name + '-target-value"></output></label>' +
            '<input id="' + spec.name + '-target" type="range" min="' +
            spec.min + '" max="' + spec.max +
            '" step="1" disabled>' +
            '<div class="reading">Current angle <output id="' +
            spec.name + '-current"></output></div>' +
            '<label for="' + spec.name + '-torque">' +
            spec.name + ' max torque<output id="' +
            spec.name + '-torque-value"></output></label>' +
            '<input id="' + spec.name +
            '-torque" type="range" min="0" max="300" step="1">';
        container.appendChild(section);
        document.getElementById(spec.name + '-torque').addEventListener(
            'input', event => {
                const joint = robot.joints.find(item =>
                    item.spec.name === spec.name);
                joint.torque = Number(event.target.value);
                document.getElementById(
                    spec.name + '-torque-value').textContent =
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
    [
        'target-x', 'target-y', 'target-z',
        'target-pitch', 'target-yaw', 'target-roll'
    ].forEach(id => document.getElementById(id)
        .addEventListener('change', readTargetControls));
    document.getElementById('opening').addEventListener('input', event => {
        gripperOpening = Number(event.target.value);
        syncGripperControls();
    });
    document.getElementById('grip-force').addEventListener(
        'input', event => {
            gripForce = Number(event.target.value);
            syncGripperControls();
        });
    document.getElementById('friction').addEventListener(
        'input', event => {
            fingerFriction = Number(event.target.value);
            syncGripperControls();
        });
    document.getElementById('object-mass').addEventListener(
        'input', event => {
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
        world.gravity = { x: 0, y: event.target.checked ? GRAVITY : 0, z: 0 };
    });
    document.getElementById('demo').addEventListener('change', event => {
        setDemo(event.target.checked);
    });
    document.getElementById('axes').addEventListener('change', event => {
        setAxes(event.target.checked);
    });
    document.getElementById('shapes').addEventListener('change', event => {
        setPhysicsShapes(event.target.checked);
    });
    document.getElementById('target-axes').addEventListener(
        'change', event => {
            for (const entity of robot.view.targetAxes.entities) {
                entity.getSceneGraph().isVisible = event.target.checked;
            }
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
        setDemo(true);
        task.start();
    });
    document.getElementById('pause-task').addEventListener('click', () => {
        setDemo(false);
    });
    document.getElementById('step-task').addEventListener('click', () => {
        task.step();
    });
    document.getElementById('reset').addEventListener(
        'click', resetSimulation);
    syncControls();
}

function counts() {
    return {
        bodies: world.bodies.len(),
        colliders: world.colliders.len(),
        joints: robot.jointEntities.length,
        renderEntities: staticEntities.length + robot.visualEntities.length
    };
}

window.sample = {
    TIME_STEP,
    DEG,
    GRAVITY,
    JOINT_SPECS,
    TRAY_HEIGHT,
    TASK_RADIUS,
    TASK_YAW,
    OBJECT_HEIGHT,
    POSES,
    GRIPPER_MIN_OPENING,
    GRIPPER_MAX_OPENING,
    GRIPPER_INITIAL_OPENING,
    LIFT_HEIGHT: LIFT_TASK_HEIGHT,
    LINEAR_SPEED,
    PICK_JOINTS,
    CARRY_PICK_JOINTS,
    CARRY_PLACE_JOINTS,
    PRE_PLACE_JOINTS,
    PLACE_JOINTS,
    PLACE_REST_JOINTS,
    RHODONITE_VERSION,
    RAPIER_VERSION,
    RAPIER_URL,
    RAPIER,
    Rn,
    RobotKinematics,
    InverseKinematics,
    get app() { return app; },
    get world() { return world; },
    get robot() { return robot; },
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
    get renderer() { return app.renderer; },
    rotate: rotateKinematic,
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
    bodyVelocity(record) { return record.rigidbody.linearVelocity; },
    advanceFrame(milliseconds) {
        const wasRunning = loop.running;
        loop.start();
        loop.advance(milliseconds / 1000);
        if (!wasRunning) loop.stop();
        syncVisuals();
        updateReadouts();
    },
    advanceFixed(seconds, inspect) {
        for (let index = 0;
            index < Math.round(seconds / TIME_STEP); index++) {
            stepPhysics(TIME_STEP);
            if (inspect && inspect(index) === true) break;
        }
        syncVisuals();
        updateReadouts();
    },
    draw() {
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
    app = await createApp(
        canvas,
        new URLSearchParams(location.search).get('renderer') || 'auto');
    stage = createStage(app, canvas, { radius: 5.4, target: [0, 1.15, 0] });
    createMaterials();
    createStaticScene();
    createPhysicsWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    setupControls();
    app.engine.startRenderLoop(time => {
        if (lastFrameTime === 0) lastFrameTime = time;
        const delta = Math.min((time - lastFrameTime) / 1000, 0.1);
        lastFrameTime = time;
        if (!manualMode) loop.advance(delta);
        syncVisuals();
        updateReadouts();
        render(app);
    });
    document.getElementById('status').textContent =
        app.renderer + ' | Rhodonite ' + RHODONITE_VERSION +
        ' | Rapier ' + RAPIER_VERSION + ' | Physics: 240 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
