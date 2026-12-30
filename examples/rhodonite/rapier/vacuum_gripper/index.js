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
import { VacuumGripperTask } from './task_state_machine.js';
import {
    GROUP, alignFromY, bodyBottom, clamp, collidersTouch, createArm, createBody,
    createFixedJoint, createFrame, createPrismaticJoint, createStaticWorldBody,
    createTrail, driveRobotMotors, formatVector, getJointAngle, jointAnchorGap,
    physicalToolPose, quaternionAngle, rotateKinematicLocal, syncArmVisuals,
    setKinematicPose, syncFrame
} from './arm.js?v=20261229a';

const TIME_STEP = 1 / 240;
// With the contacts of 30 Hz that Rapier takes by default the cup sank 2.9 mm
// into the object. Rapier 0.21 also uses the contact points of two shapes again
// until they have moved some way, and starts them 20 mm before the touch: with
// 240 Hz alone a cup that passed 4 to 8 mm beside the object tipped it by up to
// 5 degrees without a touch. The JavaScript version has no switch for this, but
// the distance goes with the length unit (m). The start of a contact stays at
// 20 mm.
const CONTACT_FREQUENCY = 240;
const LENGTH_UNIT = 0.05;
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
const PICK_TOOL_HEIGHT =
    TRAY_HEIGHT + OBJECT_HEIGHT / 2 + CUP_CONTACT_OFFSET;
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
        Math.atan2(forearm * Math.sin(elbow),
            upper + forearm * Math.cos(elbow));
    return [
        yawDegrees, shoulder / DEG, elbow / DEG, 0,
        (pitch - shoulder - elbow) / DEG, 90
    ];
}

const PICK_JOINTS = graspJoints(-TASK_YAW, PICK_TOOL_HEIGHT);
const CARRY_PICK_JOINTS = graspJoints(
    -TASK_YAW, PICK_TOOL_HEIGHT + LIFT_TASK_HEIGHT);
const CARRY_PLACE_JOINTS = graspJoints(
    TASK_YAW, PICK_TOOL_HEIGHT + LIFT_TASK_HEIGHT);
const PLACE_JOINTS = graspJoints(
    TASK_YAW, PICK_TOOL_HEIGHT + OBJECT_CLEARANCE);
const PLACE_REST_JOINTS = graspJoints(TASK_YAW, PICK_TOOL_HEIGHT);
const OFF_ANGLE_PICK_JOINTS = graspJoints(
    -TASK_YAW,
    TRAY_HEIGHT + OBJECT_HEIGHT - 0.0005 +
        CUP_DIAMETER / 2 * Math.sin(OFF_ANGLE_TILT * DEG) +
        CUP_HEIGHT / 2 * Math.cos(OFF_ANGLE_TILT * DEG),
    OFF_ANGLE_TILT);
function initialTaskJoints() {
    return scenario === 'off-angle' ? OFF_ANGLE_PICK_JOINTS : PICK_JOINTS;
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
let motion = null;
let motionRate = 1;
let trackingLost = false;
let manualGoal = false;
let lastToolPosition = null;
let toolSpeed = 0;
let objectMass = 1;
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
        cup: createMaterial(app.engine, '#1f9d8a'),
        bellows: createMaterial(app.engine, '#64748b'),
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

function createCup() {
    const toolRotation = robot.tool.getRotation();
    const toolEnd = robot.toolEnd;
    const cupCenter = toolEnd.add(
        rotateKinematic(new LeftHanded.Vector3(0, 0.16, 0), toolRotation));
    const cup = registerBody(createBody(app, world, {
        name: 'vacuum-cup',
        type: 'cylinder',
        radius: CUP_DIAMETER / 2,
        height: CUP_HEIGHT,
        position: cupCenter,
        rotation: toolRotation,
        mass: 0.35,
        friction: 0.9,
        material: materials.cup,
        group: GROUP.gripper,
        mask: GROUP.table | GROUP.object
    }));
    const fixed = createFixedJoint(world, {
        bodyA: cup.body,
        bodyB: robot.tool.body,
        position: toolEnd,
        rotation: toolRotation,
        contactsEnabled: false
    });
    robot.jointEntities.push(fixed);
    addOverlay(cup, 'cup-shape', 'cylinder',
        plain(CUP_DIAMETER, CUP_HEIGHT, CUP_DIAMETER));
    return {
        cup,
        cupBody: cup,
        attached: false,
        lastPlaceTick: -100000,
        lastContactTick: -100000,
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
    const forceArrow = createMesh(app.engine, {
        type: 'cylinder',
        radius: 0.0175,
        height: 0.35,
        material: materials.marker
    });
    robot.visualEntities.push(
        marker, targetMarker, ...axes.entities, ...targetAxes.entities,
        ...trail.entities, forceArrow);
    return { marker, targetMarker, axes, targetAxes, trail, forceArrow };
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
        angles: initialTaskJoints(),
        materials,
        toolMass: 0.3,
        armMask: GROUP.world | GROUP.table
    });
    robot.vacuum = createCup();
    pickPose = RobotKinematics.forward(PICK_JOINTS);
    pickObjectPose = vacuumObjectPose(pickPose);
    placeObjectPose = vacuumObjectPose(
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
    pickStation = station('pick-tray', pickObjectPose, materials.pickTray);
    placeStation = station('place-tray', placeObjectPose, materials.placeTray);
    const object = registerBody(createBody(app, world, {
        name: 'grasp-object',
        type: 'box',
        size: plain(0.18, OBJECT_HEIGHT, 0.18),
        position: pickObjectPose.position,
        // The object always stands flat on the pick tray, whatever the arm
        // pose. It used to take the rotation of the tool.
        rotation: pickObjectPose.rotation,
        mass: objectMass,
        friction: 1,
        material: materials.object,
        group: GROUP.object,
        mask: GROUP.world | GROUP.table | GROUP.gripper
    }));
    robot.vacuum.objectBody = object;
    robot.vacuum.object = object;
    addOverlay(object, 'object-shape', 'box',
        plain(0.18, OBJECT_HEIGHT, 0.18));
    robot.view = createVisualization();
    targetPose = RobotKinematics.forward(JOINT_SPECS.map(spec => spec.home));
    ikResult = null;
    lastToolPosition = physicalToolPosition();
    physicsTicks = 0;
    task = new VacuumGripperTask({ enter: enterTaskState });
    task.reset(scenario);
    refreshEntities(app, staticEntities.concat(robot.visualEntities));
    syncVisuals();
}

function vacuumObjectPose(toolPose) {
    return {
        position: toolPose.position.add(rotateKinematic(
            new LeftHanded.Vector3(0, CUP_CONTACT_OFFSET, 0),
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

function getVacuumMetrics() {
    const vacuum = robot.vacuum;
    const cupPosition = vacuum.cupBody.getPosition();
    const objectPosition = vacuum.objectBody.getPosition();
    const cupRotation = vacuum.cupBody.getRotation();
    const objectRotation = vacuum.objectBody.getRotation();
    const cupAxis = rotateKinematic(
        new LeftHanded.Vector3(0, 1, 0), cupRotation).normalize();
    const objectAxis = rotateKinematic(
        new LeftHanded.Vector3(0, 1, 0), objectRotation).normalize();
    const cupFace = cupPosition.add(cupAxis.scale(CUP_HEIGHT / 2));
    const objectFace = objectPosition.subtract(
        objectAxis.scale(OBJECT_HEIGHT / 2));
    const faceDelta = objectFace.subtract(cupFace);
    const gap = faceDelta.dot(cupAxis);
    const lateral = faceDelta.subtract(cupAxis.scale(gap)).length();
    const alignment = Math.acos(clamp(
        cupAxis.dot(objectAxis), -1, 1));
    const area = Math.PI * Math.pow(CUP_DIAMETER / 2, 2);
    const maxForce =
        vacuumPressureKPa * 1000 * area * effectiveEfficiency;
    const weight = objectMass * 9.81;
    const sealEligible = cupContact &&
        Math.abs(gap) < VACUUM_SEAL_GAP &&
        lateral < 0.06 &&
        alignment < VACUUM_SEAL_TILT;
    const retaining = everAttached &&
        Math.abs(gap) < 0.18 &&
        lateral < 0.18 &&
        alignment < 45 * DEG &&
        maxForce > weight * 1.05;
    return {
        gap,
        lateral,
        alignment,
        area,
        maxForce,
        weight,
        sealEligible,
        attached: vacuumEnabled &&
            maxForce > weight * 1.05 &&
            (sealEligible || retaining),
        cupFace,
        pullDirection: cupPosition.subtract(objectPosition).normalize()
    };
}

// The vacuum pulls the object against the cup with a limited force, and the
// cup toward the object, for the step that follows. No joint holds the two
// together: the arm carries the object through the cup, and the object stays
// behind or falls when the force is too small. A force of Rapier acts through
// the whole step, and it stays until it is reset, so every step resets it and
// gives it anew. Rapier divides a step into substeps: an impulse of force *
// step pressed the object against the cup only in the first one, and the
// object slipped 10 mm under the cup on the way.
function applySuction(metrics) {
    // A vacuum does not know what it carries: it pulls with pressure * area *
    // efficiency, whatever the weight of the object.
    suctionForce = metrics.maxForce;
    const pull = metrics.pullDirection.scale(suctionForce);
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
    robot.vacuum.objectBody.body.resetForces(false);
    robot.vacuum.cupBody.body.resetForces(false);
    if (scenario === 'leaky' &&
        ['LIFT', 'TRANSFER', 'DESCEND', 'FAIL'].includes(task?.state)) {
        effectiveEfficiency = Math.max(
            0.12,
            sealEfficiency -
                Math.max(0, task.elapsed - leakStartTime) * 0.35);
    } else {
        effectiveEfficiency = sealEfficiency;
    }
    if (collidersTouch(
        robot.vacuum.cupBody.collider,
        robot.vacuum.objectBody.collider)) {
        robot.vacuum.lastContactTick = physicsTicks;
    }
    cupContact =
        physicsTicks - robot.vacuum.lastContactTick <= CONTACT_HOLD_TICKS;
    if (collidersTouch(
        robot.vacuum.objectBody.collider, placeStation.collider)) {
        robot.vacuum.lastPlaceTick = physicsTicks;
    }
    robot.vacuum.objectOnPlace =
        physicsTicks - robot.vacuum.lastPlaceTick <= CONTACT_HOLD_TICKS;
    const metrics = getVacuumMetrics();
    if (metrics.attached) {
        applySuction(metrics);
        suctionState = scenario === 'leaky' &&
            effectiveEfficiency < 0.6
            ? 'LEAKING'
            : 'SEALED';
    } else {
        releaseSuction();
        suctionState = robot.vacuum.objectOnPlace && !vacuumEnabled
            ? 'PLACED'
            : vacuumEnabled ? 'INSUFFICIENT' : 'SEARCHING';
    }
    return metrics;
}

function getTaskContext() {
    const physical = physicalToolPose(robot.tool);
    const position = robot.vacuum.objectBody.getPosition();
    const objectBottom = bodyBottom(robot.vacuum.objectBody);
    const speed = robot.vacuum.objectBody.rigidbody.linearVelocity.length();
    const metrics = getVacuumMetrics();
    return {
        positionError: LeftHanded.Vector3.Distance(
            targetPose.position, physical.position),
        orientationError: quaternionAngle(
            targetPose.rotation, physical.rotation),
        toolSpeed,
        motionDone: !taskMotion || taskMotion.done,
        sealEligible: metrics.sealEligible,
        attached: robot.vacuum.attached,
        objectAbovePick: position.y >
            pickObjectPose.position.y + 0.22,
        objectAtPlace: robot.vacuum.objectOnPlace &&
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
    const metrics = getVacuumMetrics();
    const forceDirection = robot.vacuum.cupBody.getPosition()
        .subtract(robot.vacuum.objectBody.getPosition());
    const forceLength = forceDirection.length();
    if (forceLength > 1e-5) {
        const midpoint = robot.vacuum.cupBody.getPosition()
            .add(robot.vacuum.objectBody.getPosition()).scale(0.5);
        setKinematicPose(
            robot.view.forceArrow,
            midpoint,
            alignFromY(forceDirection.scale(1 / forceLength)));
        robot.view.forceArrow.scale = Rn.Vector3.fromCopy3(
            1, Math.max(0.05, forceLength / 0.35), 1);
    }
    robot.view.forceArrow.getSceneGraph().isVisible =
        document.getElementById('force-arrow').checked &&
        robot.vacuum.attached;
    updateVacuumReadouts();
    document.getElementById('task-state').textContent =
        task.state + (task.paused ? ' (paused)' : '');
    document.getElementById('cycle-time').textContent =
        task.elapsed.toFixed(2) + ' s';
    document.getElementById('task-counts').textContent =
        task.successes + ' / ' + task.failures;
    document.getElementById('task-failure').textContent =
        task.lastFailure || '–';
}

function updateVacuumReadouts() {
    const metrics = getVacuumMetrics();
    document.getElementById('cup-diameter').textContent =
        (CUP_DIAMETER * 1000).toFixed(0) + ' mm';
    document.getElementById('vacuum-pressure-reading').textContent =
        vacuumPressureKPa.toFixed(1) + ' kPa';
    document.getElementById('cup-contact').textContent =
        cupContact ? 'contact' : 'none';
    document.getElementById('seal-gap').textContent =
        (metrics.gap * 1000).toFixed(1) + ' mm / ' +
        (metrics.alignment / DEG).toFixed(1) + ' deg';
    document.getElementById('seal-efficiency-reading').textContent =
        (effectiveEfficiency * 100).toFixed(0) + ' %';
    document.getElementById('suction-force').textContent =
        metrics.maxForce.toFixed(1) + ' / ' +
        suctionForce.toFixed(1) + ' N';
    document.getElementById('force-margin').textContent =
        (metrics.maxForce - metrics.weight).toFixed(1) + ' N';
    const state = document.getElementById('suction-state');
    state.textContent = suctionState;
    state.className =
        suctionState === 'SEALED' || suctionState === 'PLACED'
            ? 'sealed'
            : suctionState === 'INSUFFICIENT' ||
                suctionState === 'LEAKING'
                ? 'warning'
                : '';
    robot.vacuumState = {
        state: suctionState,
        maxForce: metrics.maxForce,
        weight: metrics.weight,
        appliedForce: suctionForce,
        attached: robot.vacuum.attached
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
    [
        'target-x', 'target-y', 'target-z', 'target-pitch',
        'target-yaw', 'target-roll', 'vacuum-enabled',
        'vacuum-pressure', 'seal-efficiency', 'object-mass'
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

function syncVacuumControls() {
    vacuumPressureKPa = clamp(
        vacuumPressureKPa, VACUUM_PRESSURE_MIN, VACUUM_PRESSURE_MAX);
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
    document.getElementById('object-mass-value').textContent =
        objectMass.toFixed(1) + ' kg';
    if (robot?.vacuum) {
        robot.vacuum.objectBody.collider.setMass(objectMass);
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
    document.getElementById('force-arrow').checked = true;
    for (const entity of robot.view.targetAxes.entities) {
        entity.getSceneGraph().isVisible = true;
    }
    robot.view.trail.setVisible(true);
    setAxes(true);
    setPhysicsShapes(true);
    setDemo(true);
    syncVacuumControls();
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
    document.getElementById('vacuum-enabled').addEventListener(
        'change', event => {
            vacuumEnabled = event.target.checked;
            if (!vacuumEnabled) releaseSuction();
            syncVacuumControls();
        });
    document.getElementById('vacuum-pressure').addEventListener(
        'input', event => {
            vacuumPressureKPa = Number(event.target.value);
            syncVacuumControls();
        });
    document.getElementById('seal-efficiency').addEventListener(
        'input', event => {
            sealEfficiency = Number(event.target.value);
            syncVacuumControls();
        });
    document.getElementById('object-mass').addEventListener(
        'input', event => {
            objectMass = Number(event.target.value);
            syncVacuumControls();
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
    document.getElementById('force-arrow').addEventListener(
        'change', event => {
            robot.view.forceArrow.getSceneGraph().isVisible =
                event.target.checked && robot.vacuum.attached;
        });
    document.getElementById('scenario').addEventListener('change', event => {
        scenario = event.target.value;
        resetSimulation();
    });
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
    CUP_DIAMETER,
    CUP_HEIGHT,
    OFF_ANGLE_TILT,
    POSES,
    LIFT_HEIGHT: LIFT_TASK_HEIGHT,
    LINEAR_SPEED,
    PICK_JOINTS,
    CARRY_PICK_JOINTS,
    CARRY_PLACE_JOINTS,
    PLACE_JOINTS,
    PLACE_REST_JOINTS,
    OFF_ANGLE_PICK_JOINTS,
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
    get renderer() { return app.renderer; },
    rotate: rotateKinematic,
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
