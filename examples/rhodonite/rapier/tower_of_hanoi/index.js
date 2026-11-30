import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    FixedStepLoop, GRAVITY, RAPIER_URL, RAPIER_VERSION, RHODONITE_VERSION,
    addVector, createApp, createMaterial, createMesh, createStage,
    disposeEntities, loadRapier, quaternionMultiply, refreshEntities, render,
    rotateVector, setEntityPose
} from '../rhodonite-rapier-common.js?v=20261201j';
import {
    DEG, LeftHanded, RobotKinematics, rotateVector as rotateKinematic
} from './kinematics.js';
import { InverseKinematics } from './inverse_kinematics.js';
import { Hanoi } from './hanoi_solver.js';
import { HanoiTask } from './hanoi_task.js';
import {
    GROUP, clamp, collidersTouch, createArm, createBody, createCompoundBody,
    createFixedJoint, createPrismaticJoint, createStaticWorldBody,
    driveRobotMotors, getJointAngle, physicalToolPose, syncArmVisuals
} from './arm.js';

const TIME_STEP = 1 / 240;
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
    maxIterations: 12,
    damping: 0.05,
    maxStepDegrees: 5,
    positionTolerance: 0.00002,
    orientationTolerance: 0.002 * DEG,
    multiStart: false
};
const READY_POSITION = 0.055;
const READY_SPEED = 0.03;
const TABLE = {
    z: -1.30,
    width: 2.05,
    depth: 0.72,
    height: 0.50
};
const PEG = { radius: 0.03, height: 0.36 };
const PEG_X = [-0.64, 0, 0.64];
const PEG_NAMES = ['A', 'B', 'C'];
const TARGET_PEG = 2;
const DISK = {
    thickness: 0.06,
    hole: 0.065,
    smallest: 0.12,
    step: 0.035,
    density: 84,
    segments: 24,
    friction: 0.8
};
const DISK_COLORS = [
    '#d64b4b', '#e89538', '#d8b52a', '#20a69a', '#387ace'
];
const MIN_DISKS = 3;
const MAX_DISKS = 3;
const SOLVER_MAX_DISKS = 5;
const FINGER = {
    width: 0.06,
    length: 0.30,
    depth: 0.16,
    mass: 0.15,
    friction: 1
};
const GRIPPER_MIN_GAP = 0.18;
const GRIPPER_MAX_GAP = 0.60;
const GRIPPER_GAP_SPEED = 0.5;
const GRIPPER_FINGER_SPEED = 0.25;
const GRIPPER_RESPONSE = 12;
const FINGER_GAIN = 10;
const CENTER_STIFFNESS = 9000;
const CENTER_DAMPING = 120;
const CONTACT_HOLD_TICKS = 120;
const GRIP_FORCE = 35;
const OPEN_FORCE = 35;
const APPROACH_MARGIN = 0.06;
const FINGER_TIP = 0.10 + FINGER.length;
const TIP_CLEARANCE = 0.015;
const GRASP_OFFSET =
    FINGER_TIP - (DISK.thickness / 2 - TIP_CLEARANCE);
const TRAVEL_CLEARANCE = 0.05;
const TRAVEL_HEIGHT =
    TABLE.height + PEG.height + TRAVEL_CLEARANCE +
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
    IDLE: 'Waiting',
    CLEAR: 'Rising',
    APPROACH: 'To the source peg',
    DESCEND: 'Down around the disk',
    CLOSE: 'Closing the fingers',
    LIFT: 'Lifting the disk',
    TRANSFER: 'To the target peg',
    ALIGN: 'Aligning the disk with the peg',
    LOWER: 'Down over the peg',
    PLACE: 'Placing',
    RELEASE: 'Releasing',
    RETREAT: 'Rising',
    DONE: 'Move finished',
    FAILED: 'Failed'
};

const canvas = document.getElementById('c');
const staticEntities = [];
const materials = {};
let app;
let stage;
let world;
let floorBody;
let floorOverlay;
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
let lastFrameTime = 0;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent =
        'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    loop?.stop();
}

function point(x, y, z) {
    return { x, y, z };
}

function identity() {
    return { x: 0, y: 0, z: 0, w: 1 };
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
        shape: createMaterial(app.engine, '#2563a6', { opacity: 0.24 }),
        grid: createMaterial(app.engine, '#bac7d8', { lighting: false }),
        table: createMaterial(app.engine, '#b9c4d2'),
        peg: createMaterial(app.engine, '#5b6b80'),
        palm: createMaterial(app.engine, '#f0b429'),
        left: createMaterial(app.engine, '#f2c94c'),
        right: createMaterial(app.engine, '#41b6c4')
    });
    DISK_COLORS.forEach((color, index) => {
        materials['disk' + index] =
            createMaterial(app.engine, color);
    });
}

function createStaticScene() {
    const floor = createMesh(app.engine, {
        type: 'box',
        size: point(12, 0.10, 12),
        position: point(0, -0.05, 0),
        material: materials.floor
    });
    floorOverlay = createMesh(app.engine, {
        type: 'box',
        size: point(12.01, 0.101, 12.01),
        position: point(0, -0.05, 0),
        material: materials.shape
    });
    staticEntities.push(floor, floorOverlay);
    for (let index = -6; index <= 6; index++) {
        staticEntities.push(
            createMesh(app.engine, {
                type: 'box',
                size: point(0.008, 0.004, 12),
                position: point(index, 0.002, 0),
                material: materials.grid
            }),
            createMesh(app.engine, {
                type: 'box',
                size: point(12, 0.004, 0.008),
                position: point(0, 0.002, index),
                material: materials.grid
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

function toolJoints(x, z, height) {
    const links = RobotKinematics.linkOffsets;
    const upper = links[1].y;
    const forearm = links[2].y + links[3].y;
    const radius = Math.hypot(x, z);
    const rise =
        height + links[4].y + links[5].y -
        (RobotKinematics.base.y + links[0].y);
    const cosine =
        (radius * radius + rise * rise - upper * upper -
            forearm * forearm) /
        (2 * upper * forearm);
    if (Math.abs(cosine) > 1) {
        throw new Error('The tool cannot reach the peg.');
    }
    const elbow = Math.acos(cosine);
    const shoulder = Math.atan2(radius, rise) -
        Math.atan2(
            forearm * Math.sin(elbow),
            upper + forearm * Math.cos(elbow));
    const yaw = Math.atan2(z, -x) / DEG;
    return [
        yaw,
        shoulder / DEG,
        elbow / DEG,
        0,
        180 - (shoulder + elbow) / DEG,
        yaw + 90
    ];
}

function toolPose(x, z, height) {
    return RobotKinematics.forward(toolJoints(x, z, height));
}

function diskRadius(size) {
    return DISK.smallest + DISK.step * size;
}

function diskHeight(level) {
    return TABLE.height +
        DISK.thickness / 2 +
        level * DISK.thickness;
}

function addGripper() {
    const rotation = robot.tool.getRotation();
    const palmCenter = robot.toolEnd.add(
        rotateKinematic(
            new LeftHanded.Vector3(0, 0.10, 0), rotation));
    const palm = registerBody(createBody(app, world, {
        name: 'gripper-palm',
        type: 'box',
        size: point(
            GRIPPER_MAX_GAP + 2 * FINGER.width + 0.04,
            0.10,
            0.20),
        position: palmCenter,
        rotation,
        mass: 0.3,
        material: materials.palm,
        group: GROUP.gripper,
        mask: 0
    }));
    const palmFixed = createFixedJoint(world, {
        bodyA: palm.body,
        bodyB: robot.tool.body,
        position: robot.toolEnd,
        rotation,
        contactsEnabled: false
    });
    const axis = rotateKinematic(
        new LeftHanded.Vector3(1, 0, 0), rotation);
    const fingerOffset = (gripperCommand + FINGER.width) / 2;
    const fingerDrop = 0.06 + 0.10 + FINGER.length / 2;
    const fingers = [-1, 1].map(side => {
        const offset = side * fingerOffset;
        const position = palmCenter.add(rotateKinematic(
            new LeftHanded.Vector3(offset, fingerDrop, 0),
            rotation));
        const body = registerBody(createBody(app, world, {
            name: side < 0 ? 'finger-near' : 'finger-far',
            type: 'box',
            size: point(FINGER.width, FINGER.length, FINGER.depth),
            position,
            rotation,
            mass: FINGER.mass,
            friction: FINGER.friction,
            material: side < 0 ? materials.left : materials.right,
            group: GROUP.gripper,
            mask: GROUP.table | GROUP.object
        }));
        const reach = [GRIPPER_MIN_GAP, GRIPPER_MAX_GAP]
            .map(gap => side * (gap + FINGER.width) / 2);
        const joint = createPrismaticJoint(world, {
            bodyA: palm.body,
            bodyB: body.body,
            position,
            axis,
            limitMin: Math.min(...reach) - offset,
            limitMax: Math.max(...reach) - offset,
            maxMotorForce: gripForce
        });
        return {
            side,
            body,
            slider: { joint, type: 'slider' },
            contact: false,
            lastContactTick: -100000
        };
    });
    robot.jointEntities.push(
        palmFixed, ...fingers.map(finger => finger.slider.joint));
    addOverlay(
        palm, 'palm-shape', 'box',
        point(
            GRIPPER_MAX_GAP + 2 * FINGER.width + 0.04,
            0.10, 0.20));
    fingers.forEach(finger => addOverlay(
        finger.body,
        finger.body.name + '-shape',
        'box',
        point(FINGER.width, FINGER.length, FINGER.depth)));
    return { palm, palmBody: palm, fingers };
}

function createStaticTableBody(name, type, dimensions, position, material) {
    const record = registerBody(createBody(app, world, {
        name,
        type,
        ...dimensions,
        position,
        rotation: identity(),
        mass: 0,
        friction: type === 'cylinder' ? 0.3 : 0.8,
        material,
        group: GROUP.table,
        mask: GROUP.object | GROUP.gripper | GROUP.arm
    }));
    addOverlay(
        record,
        name + '-shape',
        type,
        type === 'box'
            ? dimensions.size
            : point(dimensions.radius * 2,
                dimensions.height,
                dimensions.radius * 2));
    return record;
}

function createTable() {
    const bodies = [];
    bodies.push(createStaticTableBody(
        'table',
        'box',
        { size: point(TABLE.width, TABLE.height, TABLE.depth) },
        point(0, TABLE.height / 2, TABLE.z),
        materials.table));
    for (let index = 0; index < PEG_X.length; index++) {
        bodies.push(createStaticTableBody(
            'peg-' + PEG_NAMES[index],
            'cylinder',
            { radius: PEG.radius, height: PEG.height },
            point(
                PEG_X[index],
                TABLE.height + PEG.height / 2,
                TABLE.z),
            materials.peg));
    }
    return { bodies };
}

function decorateBody(record) {
    record.getPosition = () =>
        new LeftHanded.Vector3(
            record.body.translation().x,
            record.body.translation().y,
            record.body.translation().z);
    record.getRotation = () =>
        new LeftHanded.Quaternion(
            record.body.rotation().x,
            record.body.rotation().y,
            record.body.rotation().z,
            record.body.rotation().w);
    Object.defineProperty(record, 'rigidbody', {
        value: {
            get linearVelocity() {
                const value = record.body.linvel();
                return new LeftHanded.Vector3(
                    value.x, value.y, value.z);
            },
            set linearVelocity(value) {
                record.body.setLinvel(value, true);
            },
            get angularVelocity() {
                const value = record.body.angvel();
                return new LeftHanded.Vector3(
                    value.x, value.y, value.z);
            },
            set angularVelocity(value) {
                record.body.setAngvel(value, true);
            },
            teleport(position, rotation) {
                record.body.setTranslation(position, true);
                if (rotation) record.body.setRotation(rotation, true);
            }
        }
    });
    return record;
}

function syncLocalEntity(entity, body, localPosition, localRotation) {
    const position = addVector(
        body.translation(),
        rotateVector(localPosition, body.rotation()));
    const rotation = quaternionMultiply(
        body.rotation(), localRotation);
    entity.position = Rn.Vector3.fromCopy3(
        position.x, position.y, position.z);
    entity.rotation = Rn.Quaternion.fromCopy4(
        rotation.x, rotation.y, rotation.z, rotation.w);
}

function createDisk(size, level) {
    const outer = diskRadius(size);
    const halfStep = Math.PI / DISK.segments;
    const reach = outer * Math.cos(halfStep);
    const radialWidth = reach - DISK.hole;
    const tangentialWidth = 2 * outer * Math.sin(halfStep);
    const shapes = [];
    const positions = [];
    const rotations = [];
    const pieces = [];
    const overlays = [];
    for (let index = 0; index < DISK.segments; index++) {
        const angle = 2 * halfStep * index;
        const radial = (DISK.hole + reach) / 2;
        const local = point(
            radial * Math.cos(angle),
            0,
            radial * Math.sin(angle));
        const rotation = LeftHanded.Quaternion.RotationAxis(
            LeftHanded.Axis.Y, -angle);
        shapes.push(new RAPIER.Cuboid(
            radialWidth / 2,
            DISK.thickness / 2,
            tangentialWidth / 2));
        positions.push(local);
        rotations.push(rotation);
        const visual = Rn.MeshHelper.createCube(app.engine, {
            widthVector: Rn.Vector3.fromCopy3(
                radialWidth, DISK.thickness, tangentialWidth),
            material: materials['disk' + size]
        });
        pieces.push({
            entity: visual,
            local,
            rotation,
            sidewall: true
        });
        robot.visualEntities.push(visual);
    }
    const ringRadius = (outer + DISK.hole) / 2;
    const ringThickness = (outer - DISK.hole) / 2;
    const overlay = Rn.MeshHelper.createRing(app.engine, {
        radius: ringRadius,
        thickness: ringThickness,
        segments: DISK.segments,
        axis: 'y',
        material: materials.shape
    });
    overlays.push({
        entity: overlay,
        local: point(0, DISK.thickness / 2 + 0.0005, 0),
        rotation: identity()
    });
    robot.visualEntities.push(overlay);
    const mass = DISK.density * Math.PI *
        (outer * outer - DISK.hole * DISK.hole) *
        DISK.thickness;
    const body = decorateBody(createCompoundBody(world, {
        name: 'disk-' + size,
        position: point(PEG_X[0], diskHeight(level), TABLE.z),
        rotation: identity(),
        shapes,
        positions,
        rotations,
        mass,
        angularDamping: 2,
        friction: DISK.friction,
        restitution: 0,
        group: GROUP.object,
        mask:
            GROUP.world |
            GROUP.table |
            GROUP.object |
            GROUP.gripper |
            GROUP.arm,
        halfExtents: [
            outer, DISK.thickness / 2, outer
        ]
    }));
    return {
        size,
        radius: outer,
        mass,
        body,
        pieces,
        overlays,
        compoundSegments: DISK.segments
    };
}

function disposeDisks() {
    for (const disk of disks) {
        if (!disk) continue;
        const entities = disk.pieces.map(piece => piece.entity)
            .concat(disk.overlays.map(overlay => overlay.entity));
        const removed = new Set(entities);
        disposeEntities(app.engine, entities);
        world.removeRigidBody(disk.body.body);
        robot.visualEntities = robot.visualEntities.filter(
            entity => !removed.has(entity));
    }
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
    task = new HanoiTask({ enter: enterPhase });
    stats = {
        moves: 0,
        failures: stats ? stats.failures : 0,
        solved: stats ? stats.solved : 0,
        placementErrors: [],
        largestSlip: 0,
        largestToolError: 0
    };
    message = '';
    gripperGap = GRIPPER_MAX_GAP;
    gripperCommand = GRIPPER_MAX_GAP;
    gripperRate = 0;
    gripperCenter = 0;
    gripForce = OPEN_FORCE;
    setPhysicsShapes(shapesVisible);
    refreshEntities(app, staticEntities.concat(robot.visualEntities));
    syncVisuals();
}

function createPhysicsWorld() {
    world = new RAPIER.World({ x: 0, y: GRAVITY, z: 0 });
    world.timestep = TIME_STEP;
    world.numSolverIterations = 64;
    world.numInternalPgsIterations = 2;
    floorBody = createStaticWorldBody(world, {
        type: 'box',
        size: point(12, 0.10, 12),
        position: point(0, -0.05, 0),
        rotation: identity(),
        mass: 0,
        friction: 0.8,
        group: GROUP.world,
        mask: GROUP.object | GROUP.gripper | GROUP.arm
    });
    motion = null;
    trackingLost = false;
    robot = createArm({
        app,
        world,
        specs: JOINT_SPECS,
        angles: toolJoints(PEG_X[1], TABLE.z, TRAVEL_HEIGHT),
        materials,
        toolMass: 0.3,
        armMask: GROUP.world | GROUP.table | GROUP.object
    });
    robot.gripper = addGripper();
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
    return Math.max(
        1.875 * distance / speed,
        Math.sqrt(5.774 * distance / acceleration));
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
        duration: Math.max(
            MOVE_MIN_SECONDS,
            quinticSeconds(
                LeftHanded.Vector3.Distance(
                    from.position, targetPose.position),
                speed, LINEAR_ACCELERATION)),
        elapsed: 0
    };
}

function updateCommand(dt) {
    const previous = commandAngles();
    if (motion) {
        motion.elapsed = Math.min(
            motion.duration, motion.elapsed + dt);
        const progress = motion.elapsed / motion.duration;
        const result = InverseKinematics.solve(previous, {
            position: LeftHanded.Vector3.Lerp(
                motion.from, motion.to, smootherstep(progress)),
            rotation: motion.rotation
        }, JOINT_SPECS, TRACKING_IK);
        trackingLost = !result.converged;
        if (result.converged) {
            robot.joints.forEach((joint, index) => {
                joint.command = clamp(
                    result.angles[index],
                    joint.spec.min,
                    joint.spec.max);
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
    const axis = rotateKinematic(
        new LeftHanded.Vector3(1, 0, 0),
        robot.gripper.palm.getRotation());
    return robot.gripper.fingers.map(finger =>
        finger.body.getPosition().subtract(palm).dot(axis));
}

function getGripperGap() {
    const offsets = fingerOffsets();
    return offsets[1] - offsets[0] - FINGER.width;
}

function updateGripperMotors(dt) {
    const acceleration =
        GRIPPER_RESPONSE * GRIPPER_RESPONSE *
            (gripperGap - gripperCommand) -
        2 * GRIPPER_RESPONSE * gripperRate;
    gripperRate = clamp(
        gripperRate + acceleration * dt,
        -GRIPPER_GAP_SPEED, GRIPPER_GAP_SPEED);
    gripperCommand += gripperRate * dt;
    const offsets = fingerOffsets();
    const center = (offsets[0] + offsets[1]) / 2;
    const centerRate = (center - gripperCenter) / dt;
    gripperCenter = center;
    const squeezing =
        offsets[1] - offsets[0] - FINGER.width >
        gripperCommand + 0.005;
    const bias = squeezing
        ? clamp(
            CENTER_STIFFNESS * center +
                CENTER_DAMPING * centerRate,
            -1.6 * gripForce, 1.6 * gripForce)
        : 0;
    const centerTarget = squeezing
        ? clamp(
            -1.8 * center - 0.08 * centerRate,
            -0.06, 0.06)
        : 0;
    robot.gripper.fingers.forEach((finger, index) => {
        const target =
            finger.side *
                (gripperCommand + FINGER.width) / 2 +
            centerTarget;
        const velocity = clamp(
            finger.side * gripperRate / 2 +
                FINGER_GAIN * (target - offsets[index]),
            -GRIPPER_FINGER_SPEED, GRIPPER_FINGER_SPEED);
        finger.slider.joint.configureMotorVelocity(velocity, 2000);
        finger.slider.joint.setMotorMaxForce(
            Math.max(0, gripForce + finger.side * bias / 2));
    });
}

function gripPoint() {
    return physicalToolPosition().add(
        rotateKinematic(
            new LeftHanded.Vector3(0, GRASP_OFFSET, 0),
            physicalToolPose(robot.tool).rotation));
}

function diskPosition(disk) {
    const position = disk.body.body.translation();
    return { x: position.x, z: position.z };
}

function axisOffset(disk, peg) {
    const position = disk.body.body.translation();
    return Math.hypot(
        position.x - PEG_X[peg],
        position.z - TABLE.z);
}

function toolError() {
    return LeftHanded.Vector3.Distance(
        RobotKinematics.forward(commandAngles()).position,
        physicalToolPosition());
}

function inPalm(disk) {
    return rotateKinematic(
        disk.body.getPosition().subtract(
            robot.gripper.palm.getPosition()),
        robot.gripper.palm.getRotation().conjugate());
}

function alignDiskWithPeg() {
    const position = diskPosition(move.disk);
    move.place.x += PEG_X[move.to] - position.x;
    move.place.z += TABLE.z - position.z;
}

function taskContext() {
    const context = {
        ready:
            !motion &&
            toolSpeed < READY_SPEED &&
            LeftHanded.Vector3.Distance(
                targetPose.position,
                physicalToolPosition()) < READY_POSITION,
        trackingLost,
        leftContact: robot.gripper.fingers[0].contact,
        rightContact: robot.gripper.fingers[1].contact,
        gripError: 0,
        slip: 0,
        settled: false
    };
    if (move) {
        const disk = move.disk;
        const position = disk.body.body.translation();
        context.gripError = LeftHanded.Vector3.Distance(
            disk.body.getPosition(), gripPoint());
        context.slip = move.anchor
            ? LeftHanded.Vector3.Distance(
                inPalm(disk), move.anchor)
            : 0;
        context.settled =
            axisOffset(disk, move.to) < SETTLE.axis &&
            Math.abs(position.y - move.restHeight) < SETTLE.height &&
            disk.body.rigidbody.linearVelocity.length() <
                SETTLE.speed;
        if (task.phase === 'RELEASE' &&
            getGripperGap() >= 2 * disk.radius - 0.012) {
            context.leftContact = false;
            context.rightContact = false;
        }
    }
    return context;
}

function enterPhase(phase) {
    const disk = move?.disk;
    if (phase === 'CLEAR') {
        moveTool(move.start, TRAVEL_HEIGHT, VERTICAL_SPEED);
    } else if (phase === 'APPROACH') {
        gripperGap = clamp(
            2 * disk.radius + APPROACH_MARGIN,
            GRIPPER_MIN_GAP,
            GRIPPER_MAX_GAP);
        gripForce = OPEN_FORCE;
        moveTool(move.pick, TRAVEL_HEIGHT, TRAVEL_SPEED);
    } else if (phase === 'DESCEND') {
        moveTool(move.pick, move.pickHeight, VERTICAL_SPEED);
    } else if (phase === 'CLOSE') {
        gripperGap = GRIPPER_MIN_GAP;
        gripForce = OPEN_FORCE;
    } else if (phase === 'LIFT') {
        move.anchor = inPalm(disk);
        gripForce = SCENARIOS.find(
            entry => entry.key === scenario).gripForce;
        moveTool(move.pick, TRAVEL_HEIGHT, VERTICAL_SPEED);
    } else if (phase === 'TRANSFER') {
        moveTool(move.place, TRAVEL_HEIGHT, TRAVEL_SPEED);
    } else if (phase === 'ALIGN') {
        alignDiskWithPeg();
        moveTool(move.place, TRAVEL_HEIGHT, PLACE_SPEED);
    } else if (phase === 'LOWER') {
        moveTool(
            move.place,
            move.placeHeight + PRE_PLACE_HEIGHT,
            VERTICAL_SPEED);
    } else if (phase === 'PLACE') {
        moveTool(move.place, move.placeHeight, PLACE_SPEED);
    } else if (phase === 'RELEASE') {
        gripperGap = clamp(
            2 * disk.radius + APPROACH_MARGIN,
            GRIPPER_MIN_GAP,
            GRIPPER_MAX_GAP);
        gripForce = OPEN_FORCE;
    } else if (phase === 'RETREAT') {
        towers = Hanoi.move(towers, move.from, move.to);
        stats.moves++;
        stats.placementErrors.push(
            axisOffset(disk, move.to));
        stats.largestSlip = Math.max(
            stats.largestSlip, task.largestSlip);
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
    if (task.busy ||
        task.phase === 'FAILED' ||
        !Hanoi.legal(towers, from, to)) {
        return false;
    }
    const command = RobotKinematics.forward(commandAngles()).position;
    const disk = disks[Hanoi.top(towers, from)];
    move = {
        from,
        to,
        disk,
        anchor: null,
        start: { x: command.x, z: command.z },
        pick: diskPosition(disk),
        place: { x: PEG_X[to], z: TABLE.z },
        pickHeight:
            diskHeight(towers[from].length - 1) + GRASP_OFFSET,
        placeHeight:
            diskHeight(towers[to].length) +
            GRASP_OFFSET + RELEASE_CLEARANCE,
        restHeight: diskHeight(towers[to].length)
    };
    message = '';
    task.begin(command.y < TRAVEL_HEIGHT - 0.01);
    return true;
}

function solveNext() {
    const plan = Hanoi.solve(towers, TARGET_PEG);
    return plan.length > 0 &&
        beginMove(plan[0][0], plan[0][1]);
}

function finishMove() {
    if (Hanoi.solved(towers, TARGET_PEG)) {
        solving = false;
        stats.solved++;
        message =
            'Solved in ' + stats.moves + ' moves (minimum ' +
            Hanoi.minimumMoves(diskCount) + ').';
        demoWait = DEMO_HOLD_SECONDS;
    } else if (solving) {
        solveNext();
    }
}

function updateContacts() {
    if (!move) {
        for (const finger of robot.gripper.fingers) {
            finger.contact = false;
        }
        return;
    }
    for (const finger of robot.gripper.fingers) {
        if (collidersTouch(
            world, finger.body.collider, move.disk.body.collider)) {
            finger.lastContactTick = physicsTicks;
        }
        finger.contact =
            physicsTicks - finger.lastContactTick <=
            CONTACT_HOLD_TICKS;
    }
}

function control(dt) {
    updateContacts();
    const position = physicalToolPosition();
    toolSpeed = lastToolPosition
        ? LeftHanded.Vector3.Distance(
            position, lastToolPosition) / dt
        : 0;
    lastToolPosition = position;
    if (task.busy) {
        stats.largestToolError = Math.max(
            stats.largestToolError, toolError());
        task.update(dt, taskContext());
    } else if (autoDemo) {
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
    driveRobotMotors(robot, JOINT_GAIN, JOINT_MAX_SPEED);
    updateGripperMotors(dt);
}

function stepPhysics(dt) {
    if (paused) return;
    control(dt);
    world.step();
    physicsTicks++;
}

function syncDiskVisuals() {
    for (const disk of disks) {
        if (!disk) continue;
        for (const piece of disk.pieces) {
            syncLocalEntity(
                piece.entity,
                disk.body.body,
                piece.local,
                piece.rotation);
        }
        for (const overlay of disk.overlays) {
            syncLocalEntity(
                overlay.entity,
                disk.body.body,
                overlay.local,
                overlay.rotation);
        }
    }
}

function syncVisuals() {
    if (!robot) return;
    syncArmVisuals(robot);
    syncDiskVisuals();
}

function towersText() {
    return towers.map((peg, index) =>
        PEG_NAMES[index] + ': ' +
        (peg.length
            ? peg.map(size => size + 1).join(' ')
            : '–')).join('   ');
}

function updateReadouts() {
    if (!robot || !stats) return;
    const text = (id, value) => {
        document.getElementById(id).textContent = value;
    };
    text(
        'demo-stage',
        autoDemo
            ? 'Solving ' + diskCount + ' disks, then starting again'
            : 'Manual');
    text(
        'moves',
        stats.moves + ' of at least ' + Hanoi.minimumMoves(diskCount));
    text('towers', towersText());
    text(
        'current-move',
        move && task.busy
            ? 'Disk ' + (move.disk.size + 1) +
                ': ' + PEG_NAMES[move.from] +
                ' to ' + PEG_NAMES[move.to]
            : '–');
    text('phase', PHASE_NAMES[task.phase]);
    text('result', message || '–');
    text('counts', stats.solved + ' / ' + stats.failures);
    text('gap', (getGripperGap() * 1000).toFixed(0) + ' mm');
    text(
        'contacts',
        robot.gripper.fingers
            .map(finger => finger.contact ? 'contact' : 'none')
            .join(' / '));
    text(
        'grip-error',
        (task.largestSlip * 1000).toFixed(1) + ' mm');
    text('tool-error', (toolError() * 1000).toFixed(1) + ' mm');
    const errors = stats.placementErrors;
    text(
        'placement',
        errors.length
            ? (errors[errors.length - 1] * 1000).toFixed(1) + ' mm'
            : '–');
    text(
        'time',
        (physicsTicks * TIME_STEP).toFixed(2) + ' s' +
            (paused ? ' (paused)' : ''));
    syncButtons();
}

function syncButtons() {
    const idle =
        !autoDemo &&
        !task.busy &&
        task.phase !== 'FAILED';
    const unsolved = !Hanoi.solved(towers, TARGET_PEG);
    document.getElementById('solve').disabled =
        !idle || !unsolved || solving;
    document.getElementById('next').disabled =
        !idle || !unsolved;
    document.getElementById('move').disabled =
        !idle || !Hanoi.legal(
            towers,
            Number(document.getElementById('from').value),
            Number(document.getElementById('to').value));
    document.getElementById('restart').disabled = autoDemo;
    for (const id of ['disks', 'scenario', 'from', 'to']) {
        document.getElementById(id).disabled = autoDemo;
    }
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
    document.getElementById('pause').textContent =
        paused ? 'Resume' : 'Pause';
}

function stepOnce() {
    if (!paused) setPaused(true);
    control(TIME_STEP);
    world.step();
    physicsTicks++;
    syncVisuals();
    updateReadouts();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const overlay of robot.overlays.concat(robot.extraOverlays)) {
        overlay.entity.getSceneGraph().isVisible = visible;
    }
    for (const disk of disks) {
        if (!disk) continue;
        for (const overlay of disk.overlays) {
            overlay.entity.getSceneGraph().isVisible = visible;
        }
    }
    floorOverlay.getSceneGraph().isVisible = visible;
    document.getElementById('shapes').checked = visible;
}

function disposeWorld() {
    if (robot) disposeEntities(app.engine, robot.visualEntities);
    world?.free();
    disks = [];
    table = null;
    move = null;
}

function resetSimulation() {
    disposeWorld();
    physicsTicks = 0;
    paused = false;
    autoDemo = false;
    solving = false;
    demoWait = 0;
    loop.reset();
    stage.resetCamera();
    createPhysicsWorld();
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
        count.add(new Option(
            value + ' disks (' +
                Hanoi.minimumMoves(value) + ' moves)',
            value));
    }
    count.addEventListener('change', () => {
        diskCount = Number(count.value);
        resetPuzzle(diskCount);
    });
    const scenarios = document.getElementById('scenario');
    for (const entry of SCENARIOS) {
        scenarios.add(new Option(entry.name, entry.key));
    }
    scenarios.addEventListener('change', () => {
        scenario = scenarios.value;
    });
    for (const id of ['from', 'to']) {
        PEG_NAMES.forEach((name, index) => {
            document.getElementById(id).add(
                new Option('Peg ' + name, index));
        });
        document.getElementById(id)
            .addEventListener('change', syncButtons);
    }
    document.getElementById('move').addEventListener('click', () => {
        solving = false;
        beginMove(
            Number(document.getElementById('from').value),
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
    document.getElementById('restart').addEventListener('click', () => {
        resetPuzzle(diskCount);
    });
    document.getElementById('demo').addEventListener('change', event => {
        setDemo(event.target.checked);
    });
    document.getElementById('shapes').addEventListener('change', event => {
        setPhysicsShapes(event.target.checked);
    });
    document.getElementById('pause').addEventListener('click', () => {
        setPaused(!paused);
    });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener(
        'click', resetSimulation);
    syncControls();
}

function counts() {
    return {
        bodies: world.bodies.len(),
        colliders: world.colliders.len(),
        joints: robot.jointEntities.length,
        renderEntities:
            staticEntities.length + robot.visualEntities.length,
        disks: disks.length
    };
}

function shiftDisk(disk, dx, dz) {
    const position = disk.body.body.translation();
    disk.body.body.setTranslation({
        x: position.x + dx,
        y: position.y,
        z: position.z + dz
    }, true);
    disk.body.body.setLinvel({ x: 0, y: 0, z: 0 }, true);
    disk.body.body.setAngvel({ x: 0, y: 0, z: 0 }, true);
}

function raycast(from, to) {
    const dx = to.x - from.x;
    const dy = to.y - from.y;
    const dz = to.z - from.z;
    const length = Math.hypot(dx, dy, dz);
    const result = world.castRay(
        new RAPIER.Ray(from, {
            x: dx / length,
            y: dy / length,
            z: dz / length
        }),
        length,
        true);
    if (!result) return null;
    return new LeftHanded.Vector3(
        from.x + dx / length * result.timeOfImpact,
        from.y + dy / length * result.timeOfImpact,
        from.z + dz / length * result.timeOfImpact);
}

window.sample = {
    TIME_STEP,
    DEG,
    GRAVITY,
    JOINT_SPECS,
    TABLE,
    PEG,
    PEG_X,
    DISK,
    MAX_DISKS,
    SOLVER_MAX_DISKS,
    FINGER_TIP,
    GRASP_OFFSET,
    TRAVEL_HEIGHT,
    GRIPPER_MIN_GAP,
    GRIPPER_MAX_GAP,
    APPROACH_MARGIN,
    TARGET_PEG,
    DEFAULTS,
    DEMO_HOLD_SECONDS,
    RHODONITE_VERSION,
    RAPIER_VERSION,
    RAPIER_URL,
    RAPIER,
    Rn,
    RobotKinematics,
    InverseKinematics,
    Hanoi,
    HanoiTask,
    get app() { return app; },
    get world() { return world; },
    get robot() { return robot; },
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
    set scenario(value) { scenario = value; },
    get gripForce() { return gripForce; },
    set gripForce(value) { gripForce = value; },
    get gripperGap() { return gripperGap; },
    set gripperGap(value) { gripperGap = value; },
    get shapesVisible() { return shapesVisible; },
    get renderer() { return app.renderer; },
    rotate: rotateKinematic,
    toolJoints,
    toolPose,
    diskHeight,
    diskRadius,
    axisOffset,
    beginMove,
    solveNext,
    getGripperGap,
    fingerOffsets,
    commandAngles,
    physicalToolPosition,
    getJointAngle,
    taskContext,
    setDemo,
    setPhysicsShapes,
    resetSimulation,
    updateReadouts,
    shiftDisk,
    raycast,
    counts,
    advanceFixed(seconds, inspect) {
        for (let index = 0;
            index < Math.round(seconds / TIME_STEP); index++) {
            stepPhysics(TIME_STEP);
            if (inspect && inspect(index) === true) break;
        }
        syncVisuals();
        updateReadouts();
    },
    stepOnce,
    advanceFrame(milliseconds) {
        const wasRunning = loop.running;
        loop.start();
        loop.advance(milliseconds / 1000);
        if (!wasRunning) loop.stop();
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
    stage = createStage(app, canvas);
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
        app.renderer + ' | Rhodonite ' +
        RHODONITE_VERSION + ' | Rapier ' +
        RAPIER_VERSION + ' | Physics: 240 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
