import { THREE, TIME_STEP, DEG, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage,
    ShapeViewer, material, syncObject, disposeObject, objectCount, buildSixAxisArm, pointFromLeftHanded,
    rotationFromLeftHanded, toolPointLeftHanded, Trail, createFrameAxes, leftHandedView,
    setBodyMass, bodyBottom, bodyVelocity, applyForce } from '../physx-common.js';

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
// Contact offset (m) of the cup, the object and the trays: a touch is
// reported within the sum of two offsets.
const CONTACT_OFFSET = 0.002;
// Position and velocity iterations of the solver for the object.
const OBJECT_ITERATIONS = [32, 8];

// Task layout in cylindrical coordinates around the base axis. The cup points
// straight down in every task pose.
const TRAY_HEIGHT = 0.80;
const TASK_RADIUS = 1.15;
const TASK_YAW = 35;
const LIFT_HEIGHT = 0.35;
const RELEASE_CLEARANCE = 0.006;
const OBJECT_HEIGHT = 0.24;
// Cup tilt of the off-angle scenario (deg); too much to seal.
const OFF_ANGLE_TILT = 12;
// Height of the tool point (the cup centre) with the cup resting on an object
// that stands on a tray.
const PICK_TOOL_HEIGHT = TRAY_HEIGHT + OBJECT_HEIGHT / 2 + CUP_CONTACT_OFFSET;
const GRAVITY = -9.81;

// Joint angles that hold the tool point at the given yaw, radius and height
// with the cup pointing straight down, or tilted outward by `tiltDegrees`
// (closed form for the planar shoulder / elbow pair; the wrist pitch sets the
// tool direction).
function graspJoints(yawDegrees, toolHeight, tiltDegrees) {
    const links = RobotKinematics.linkOffsets;
    const upper = links[1].y;
    const forearm = links[2].y + links[3].y;
    const hand = links[4].y + links[5].y;
    const pitch = (180 - (tiltDegrees || 0)) * DEG;
    const radius = TASK_RADIUS - hand * Math.sin(pitch);
    const height = toolHeight - hand * Math.cos(pitch) -
        (RobotKinematics.base.y + links[0].y);
    const cosine = (radius * radius + height * height -
        upper * upper - forearm * forearm) / (2 * upper * forearm);
    const elbow = Math.acos(Math.max(-1, Math.min(1, cosine)));
    const shoulder = Math.atan2(radius, height) -
        Math.atan2(forearm * Math.sin(elbow), upper + forearm * Math.cos(elbow));
    return [yawDegrees, shoulder / DEG, elbow / DEG, 0, (pitch - shoulder - elbow) / DEG, 90];
}

const PICK_JOINTS = graspJoints(-TASK_YAW, PICK_TOOL_HEIGHT);
const CARRY_PICK_JOINTS = graspJoints(-TASK_YAW, PICK_TOOL_HEIGHT + LIFT_HEIGHT);
const CARRY_PLACE_JOINTS = graspJoints(TASK_YAW, PICK_TOOL_HEIGHT + LIFT_HEIGHT);
const PLACE_JOINTS = graspJoints(TASK_YAW, PICK_TOOL_HEIGHT + RELEASE_CLEARANCE);
const PLACE_REST_JOINTS = graspJoints(TASK_YAW, PICK_TOOL_HEIGHT);
// Off-angle approach: the cup is tilted and its lower rim just touches the
// object, so there is contact but the faces are not parallel.
const OFF_ANGLE_PICK_JOINTS = graspJoints(-TASK_YAW,
    TRAY_HEIGHT + OBJECT_HEIGHT - 0.0005 +
    CUP_DIAMETER / 2 * Math.sin(OFF_ANGLE_TILT * DEG) +
    CUP_HEIGHT / 2 * Math.cos(OFF_ANGLE_TILT * DEG), OFF_ANGLE_TILT);

// The arm starts on the object: flat, or tilted in the off-angle scenario.
function initialTaskJoints() {
    return scenario === 'off-angle' ? OFF_ANGLE_PICK_JOINTS : PICK_JOINTS;
}

// Joint servo: velocity command = command rate + gain * angle error, executed
// by the torque-limited PhysX velocity drive. The command rate (feed-forward)
// does the tracking; the gain only removes the remaining error.
const JOINT_GAIN = 6;
const JOINT_MAX_SPEED = 2.5;
// Joint moves: acceleration limit as a multiple of the joint speed per second.
const JOINT_ACCELERATION = 2.5;
// Straight-line tool moves (m/s, m/s^2, deg/s).
const LINEAR_SPEED = 0.35;
const LINEAR_ACCELERATION = 1.0;
const ANGULAR_SPEED = 60;
const MOVE_MIN_SECONDS = 0.4;
// Time to stop on / accelerate along a task move when it is paused / resumed.
// Slow enough that the payload does not swing on the small cup.
const PAUSE_RAMP_SECONDS = 0.8;
// IK settings for following a straight-line move from the previous command.
const TRACKING_IK = {
    maxIterations: 12,
    damping: 0.05,
    maxStepDegrees: 5,
    positionTolerance: 0.00002,
    orientationTolerance: 0.002 * DEG,
    multiStart: false
};

const canvas = document.getElementById('c');
let stage;
let world;
let robot;
let viewer;
let demoTime = 0;
let autoDemo = false;
let targetPose;
let ikResult;
let physicsTicks = 0;
let motion = null;
let motionRate = 1;
let taskMotion = null;
let trackingLost = false;
// True once the user has set a target by hand; continuous tracking then keeps
// solving for it. Pausing the task does not count, so the arm simply stops.
let manualGoal = false;
let lastToolPosition = null;
let toolSpeed = 0;
let objectMass = 1.0;
let vacuumEnabled = false;
let vacuumPressureKPa = 5;
let sealEfficiency = 0.95;
let effectiveEfficiency = 0.95;
let suctionState = 'SEARCHING';
let suctionForce = 0;
let cupContact = false;
let everAttached = false;
let leakStartTime = 0;
let task;
let pickPose;
let pickObjectPose;
let placeObjectPose;
let pickStation;
let placeStation;
let scenario = 'normal';
let suctionArrow;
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

function addMesh(group, body, geometry, color) {
    const mesh = new THREE.Mesh(geometry, material(color));
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    group.add(mesh);
    robot.meshes.push({ body: body, mesh: mesh });
    return mesh;
}

// The cup is fixed to the tool flange; its contacts with the object decide
// whether a seal is possible. Collision groups as in the Babylon.js sample:
// 2 trays, 4 object, 8 cup.
function addCup(parts) {
    const rotation = parts.rotation;
    const cupCenter = parts.toolEnd.clone().add(new THREE.Vector3(0, 0.16, 0).applyQuaternion(rotation));
    const cup = parts.link('vacuum-cup', parts.links.tool, { type: 'cylinder', radius: CUP_DIAMETER / 2,
        height: CUP_HEIGHT, segments: 48, friction: 0.9, group: 8, mask: 2 | 4, report: true, contactOffset: CONTACT_OFFSET },
    cupCenter, rotation, 0.35, '#1f9d8a');
    parts.articulation.fixed(cup);
    return { cupBody: cup, cup: leftHandedView(cup) };
}

function createVisualization(group) {
    const marker = new THREE.Mesh(new THREE.SphereGeometry(0.0375, 12, 12), material('#d32955'));
    group.add(marker);
    const axes = createFrameAxes(0.22);
    group.add(axes);
    const trail = new Trail(group, '#d32955', 240);
    const targetMarker = new THREE.Mesh(new THREE.SphereGeometry(0.06, 16, 16), material('#139b64'));
    group.add(targetMarker);
    const targetAxes = createFrameAxes(0.30);
    group.add(targetAxes);
    return { marker: marker, axes: axes, trail: trail, targetMarker: targetMarker, targetAxes: targetAxes };
}

function createWorld() {
    world = new PhysicsWorld(GRAVITY);
    const group = new THREE.Group();
    stage.scene.add(group);
    let vacuum;
    robot = buildSixAxisArm(world, group, JOINT_SPECS, initialTaskJoints(), {
        extraLinks: function (parts) { vacuum = addCup(parts); }
    });
    robot.group = group;
    robot.tool = robot.links.tool;
    robot.bodies.push(world.addStatic('floor', new THREE.Vector3(0, -0.05, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [12, 0.10, 12], friction: 0.8 }]));
    // The bellows behind the cup and the seal ring on its face.
    const cupMesh = robot.meshes.find(function (entry) { return entry.body === vacuum.cupBody; }).mesh;
    const bellows = new THREE.Mesh(new THREE.CylinderGeometry(0.065, 0.065, 0.14, 32), material('#64748b'));
    bellows.position.y = -0.10;
    bellows.castShadow = true;
    cupMesh.add(bellows);
    const sealRing = new THREE.Mesh(new THREE.TorusGeometry((CUP_DIAMETER - 0.008) / 2, 0.0035, 12, 48), material('#f59e0b'));
    sealRing.rotation.x = Math.PI / 2;
    sealRing.position.y = CUP_HEIGHT / 2 + 0.004;
    cupMesh.add(sealRing);
    vacuum.sealRing = sealRing;
    suctionArrow = new THREE.Mesh(new THREE.CylinderGeometry(0.009, 0.009, 1, 12), material('#10b981'));
    group.add(suctionArrow);
    pickPose = RobotKinematics.forward(PICK_JOINTS);
    pickObjectPose = vacuumObjectPose(pickPose);
    placeObjectPose = vacuumObjectPose(RobotKinematics.forward(PLACE_REST_JOINTS));
    function station(name, pose, color) {
        const top = TRAY_HEIGHT;
        const center = pointFromLeftHanded(pose.position);
        const body = world.addStatic(name, new THREE.Vector3(center.x, top / 2, center.z), new THREE.Quaternion(),
            [{ type: 'box', size: [0.72, top, 0.72], friction: 0.9, group: 2, mask: 4 | 8, contactOffset: CONTACT_OFFSET }]);
        robot.bodies.push(body);
        addMesh(group, body, new THREE.BoxGeometry(0.72, top, 0.72), color);
        const ring = new THREE.Mesh(new THREE.TorusGeometry(0.24, 0.009, 12, 32), material(color));
        ring.rotation.x = Math.PI / 2;
        ring.position.set(center.x, top + 0.006, center.z);
        group.add(ring);
        return body;
    }
    pickStation = station('pick-tray', pickObjectPose, '#35a76f');
    placeStation = station('place-tray', placeObjectPose, '#397fd1');
    // The object always stands flat on the pick tray, whatever the arm pose.
    const objectBody = world.addDynamic('grasp-object', pointFromLeftHanded(pickObjectPose.position),
        rotationFromLeftHanded(pickObjectPose.rotation), objectMass,
        [{ type: 'box', size: [0.36, OBJECT_HEIGHT, 0.30], friction: 1.0, group: 4, mask: 1 | 2 | 8, report: true,
            contactOffset: CONTACT_OFFSET }], [0.06, 0.18]);
    objectBody.actor.setSolverIterationCounts(OBJECT_ITERATIONS[0], OBJECT_ITERATIONS[1]);
    robot.bodies.push(objectBody);
    addMesh(group, objectBody, new THREE.BoxGeometry(0.36, OBJECT_HEIGHT, 0.30), '#d64b4b');
    vacuum.objectBody = objectBody;
    vacuum.object = leftHandedView(objectBody);
    vacuum.lastContactTick = -100000;
    vacuum.lastPlaceTick = -100000;
    vacuum.objectOnPlace = false;
    robot.vacuum = vacuum;
    // Started and continued contacts refresh a tick stamp. The contact flags
    // are derived from it once per physics step, with a short hold so that
    // solver noise cannot make them chatter.
    world.onContact(function (body, other, events) {
        if (!events.found && !events.persists) {
            return;
        }
        if (body === vacuum.cupBody && other === objectBody) {
            vacuum.lastContactTick = physicsTicks;
        }
        if (body === objectBody && other === placeStation) {
            vacuum.lastPlaceTick = physicsTicks;
        }
    });
    robot.view = createVisualization(group);
    targetPose = RobotKinematics.forward(JOINT_SPECS.map(function (spec) { return spec.home; }));
    ikResult = null;
    physicsTicks = 0;
    task = new VacuumGripperTask({ enter: enterTaskState });
    task.reset(scenario);
    viewer = new ShapeViewer(stage.scene);
    world.before.push(updateMotors);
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

// Joint-space move: every joint follows the same quintic time law, so all
// joints start and stop together. The current command rate is blended out,
// which lets a new move start while another one is still running.
function startJointMove(angles, forTask) {
    let duration = MOVE_MIN_SECONDS;
    robot.joints.forEach(function (joint, index) {
        duration = Math.max(duration, quinticSeconds(
            Math.abs(angles[index] - joint.command),
            joint.spec.speed, joint.spec.speed * JOINT_ACCELERATION));
    });
    motion = {
        linear: false,
        task: Boolean(forTask),
        from: commandAngles(),
        velocity: robot.joints.map(function (joint) { return joint.commandRate; }),
        to: angles.slice(),
        duration: duration,
        elapsed: 0
    };
}

// Straight-line move: the tool point follows a line (and the orientation a
// slerp) with a quintic time law, and the IK tracks it from the last command.
function startLinearMove(pose, speed, forTask) {
    const from = RobotKinematics.forward(commandAngles());
    motion = {
        linear: true,
        task: Boolean(forTask),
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

// Advances the active move by one step and writes the joint commands.
function updateCommand(dt) {
    // A paused task move slows to a stop on its path instead of freezing.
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
                position: LeftHanded.Vector3.Lerp(motion.fromPose.position, motion.toPose.position, blend),
                rotation: LeftHanded.Quaternion.Slerp(motion.fromPose.rotation, motion.toPose.rotation, blend)
            }, JOINT_SPECS, TRACKING_IK);
            // If the line leaves the workspace the command holds its last pose.
            trackingLost = !result.converged;
            if (result.converged) {
                angles = result.angles;
            }
        } else {
            // The initial command rate decays linearly to zero over the move.
            const coast = motion.elapsed * (1 - progress / 2);
            angles = motion.to.map(function (to, index) {
                const from = motion.from[index] + motion.velocity[index] * coast;
                return from + (to - from) * blend;
            });
        }
        robot.joints.forEach(function (joint, index) {
            joint.command = clamp(angles[index], joint.spec.min, joint.spec.max);
        });
        if (progress >= 1) {
            if (motion.task && taskMotion) {
                taskMotion.done = true;
            }
            motion = null;
        }
    }
    robot.joints.forEach(function (joint, index) {
        joint.commandRate = (joint.command - previous[index]) / dt;
    });
}

function updateMotors(dt) {
    if (autoDemo) {
        demoTime += dt;
    }
    cupContact = physicsTicks - robot.vacuum.lastContactTick <= CONTACT_HOLD_TICKS;
    robot.vacuum.objectOnPlace =
        physicsTicks - robot.vacuum.lastPlaceTick <= CONTACT_HOLD_TICKS;
    updateVacuumForce();
    const toolPosition = physicalToolPosition();
    toolSpeed = lastToolPosition ? LeftHanded.Vector3.Distance(toolPosition, lastToolPosition) / dt : 0;
    lastToolPosition = toolPosition;
    if (task && (autoDemo || !task.paused)) {
        task.update(dt, getTaskContext());
    }
    physicsTicks++;
    if (!autoDemo && manualGoal && document.getElementById('continuous').checked && physicsTicks % 10 === 0) {
        solveTarget(false);
    }
    updateCommand(dt);
    for (const joint of robot.joints) {
        const error = (joint.command - getJointAngle(joint)) * DEG;
        Articulation.setVelocity(joint.record, clamp(
            joint.commandRate * DEG + JOINT_GAIN * error, -JOINT_MAX_SPEED, JOINT_MAX_SPEED));
    }
}

function getVacuumMetrics() {
    const vacuum = robot.vacuum;
    const cupPosition = vacuum.cup.position;
    const objectPosition = vacuum.object.position;
    const cupAxis = rotate(LeftHanded.Axis.Y, vacuum.cup.rotationQuaternion).normalize();
    const objectAxis = rotate(LeftHanded.Axis.Y, vacuum.object.rotationQuaternion).normalize();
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
    const retaining = everAttached && vacuumEnabled && Math.abs(gap) < 0.18 &&
        lateral < 0.18 && alignment < 45 * DEG && maxForce > weight * 1.05;
    const attached = vacuumEnabled && maxForce > weight * 1.05 &&
        (sealEligible || retaining);
    return {
        gap: gap,
        lateral: lateral,
        alignment: alignment,
        area: area,
        maxForce: maxForce,
        weight: weight,
        sealEligible: sealEligible,
        attached: attached,
        cupFace: cupFace,
        pullDirection: cupPosition.subtract(objectPosition).normalize()
    };
}

function updateVacuumForce() {
    if (scenario === 'leaky' && ['LIFT', 'TRANSFER', 'DESCEND'].includes(task ? task.state : '')) {
        effectiveEfficiency = Math.max(0.12,
            sealEfficiency - Math.max(0, task.elapsed - leakStartTime) * 0.35);
    } else {
        effectiveEfficiency = sealEfficiency;
    }
    const metrics = getVacuumMetrics();
    suctionForce = 0;
    if (metrics.attached) {
        const desiredForce = metrics.weight + objectMass * 6 +
            Math.abs(metrics.gap) * 500 + metrics.lateral * 400;
        suctionForce = Math.min(metrics.maxForce, desiredForce);
        // The pull and the points, mirrored into the three.js scene.
        const pull = pointFromLeftHanded(metrics.pullDirection.scale(suctionForce));
        applyForce(robot.vacuum.objectBody, pull, pointFromLeftHanded(robot.vacuum.object.position));
        // The cup takes the opposite force, so the arm carries the payload.
        applyForce(robot.vacuum.cupBody, pull.clone().negate(), pointFromLeftHanded(robot.vacuum.cup.position));
    }
    if (metrics.attached) {
        everAttached = true;
    }
}

function physicalToolPosition() {
    return toolPointLeftHanded(robot.tool).position;
}

function toolRotation() {
    return toolPointLeftHanded(robot.tool).rotation;
}

function getTaskContext() {
    const physicalPosition = physicalToolPosition();
    const positionError = LeftHanded.Vector3.Distance(targetPose.position, physicalPosition);
    const orientationError = quaternionAngle(targetPose.rotation, toolRotation());
    const vacuum = robot.vacuum;
    const metrics = getVacuumMetrics();
    const objectVelocity = bodyVelocity(vacuum.objectBody);
    const objectBottom = bodyBottom(vacuum.objectBody);
    const objectPosition = vacuum.object.position;
    const objectAtPlace = vacuum.objectOnPlace &&
        Math.hypot(objectPosition.x - placeObjectPose.position.x, objectPosition.z - placeObjectPose.position.z) < 0.05 &&
        Math.abs(objectBottom - TRAY_HEIGHT) < 0.02 &&
        objectVelocity.length() < 0.05;
    return {
        positionError: positionError,
        orientationError: orientationError,
        toolSpeed: toolSpeed,
        motionDone: !taskMotion || taskMotion.done,
        sealEligible: metrics.sealEligible,
        attached: metrics.attached,
        objectAbovePick: vacuum.object.position.y > pickObjectPose.position.y + 0.22,
        objectAtPlace: objectAtPlace
    };
}

function vacuumObjectPose(toolPose) {
    return {
        position: toolPose.position.add(
            rotate(new LeftHanded.Vector3(0, CUP_CONTACT_OFFSET, 0), toolPose.rotation)),
        rotation: toolPose.rotation.clone()
    };
}

// Sends the arm to a task pose given by its joint angles: a joint move, or a
// straight tool line when `linear` is set. The angles are the IK solution of
// the pose, so the diagnostics show a converged result.
function setTaskMove(angles, linear, speed) {
    setTargetFromAngles(angles);
    ikResult = InverseKinematics.solve(angles, targetPose, JOINT_SPECS, TRACKING_IK);
    robot.joints.forEach(function (joint, index) { joint.target = angles[index]; });
    syncTargetControls();
    taskMotion = { angles: angles.slice(), linear: Boolean(linear), speed: speed, done: false };
    if (linear) {
        startLinearMove(targetPose, speed || LINEAR_SPEED, true);
    } else {
        startJointMove(angles, true);
    }
}

// Continues the task move after a pause. If a manual move took the arm away
// in the meantime, it returns with a joint move.
function resumeTaskMotion() {
    if (!taskMotion || motion && motion.task) {
        return;
    }
    const displaced = robot.joints.some(function (joint, index) {
        return Math.abs(joint.command - taskMotion.angles[index]) > 0.01;
    });
    if (!taskMotion.done || displaced) {
        setTaskMove(taskMotion.angles, false);
    }
}

function enterTaskState(state) {
    if (state === 'HOME') {
        setTaskMove(initialTaskJoints(), false);
        vacuumEnabled = false;
    } else if (state === 'CONTACT') {
        vacuumEnabled = false;
    } else if (state === 'VACUUM_ON') {
        vacuumEnabled = true;
    } else if (state === 'LIFT') {
        setTaskMove(CARRY_PICK_JOINTS, true);
        vacuumEnabled = true;
        if (scenario === 'leaky') {
            leakStartTime = task.elapsed;
        }
    } else if (state === 'TRANSFER') {
        setTaskMove(CARRY_PLACE_JOINTS, false);
        vacuumEnabled = true;
    } else if (state === 'DESCEND') {
        setTaskMove(PLACE_JOINTS, true);
        vacuumEnabled = true;
    } else if (state === 'VACUUM_OFF') {
        vacuumEnabled = false;
    } else if (state === 'RETREAT') {
        setTaskMove(CARRY_PLACE_JOINTS, true);
        vacuumEnabled = false;
    }
    if (scenario === 'heavy') {
        objectMass = 4;
    }
    document.getElementById('task-state').textContent = state;
    syncVacuumControls();
    if (document.getElementById('J1-current')) {
        updateReadouts();
    }
}

function updateReadouts() {
    for (const joint of robot.joints) {
        const name = joint.spec.name;
        const angle = getJointAngle(joint);
        if (!Number.isFinite(angle)) {
            reportError(new Error('Non-finite physics state. Reload the page to restart.'));
            return;
        }
        document.getElementById(name + '-current').textContent = angle.toFixed(1) + ' deg';
        document.getElementById(name + '-target-value').textContent = joint.target.toFixed(1) + ' deg';
    }
    const fk = RobotKinematics.forward(robot.joints.map(getJointAngle));
    const view = robot.view;
    view.marker.position.copy(pointFromLeftHanded(fk.position));
    view.axes.position.copy(view.marker.position);
    view.axes.quaternion.copy(rotationFromLeftHanded(fk.rotation));
    view.targetMarker.position.copy(pointFromLeftHanded(targetPose.position));
    view.targetAxes.position.copy(view.targetMarker.position);
    view.targetAxes.quaternion.copy(rotationFromLeftHanded(targetPose.rotation));
    if (autoDemo) {
        syncTargetPoseControls();
    }
    const physical = toolPointLeftHanded(robot.tool);
    const physicalPositionError = LeftHanded.Vector3.Distance(targetPose.position, physical.position);
    const physicalOrientationError = quaternionAngle(targetPose.rotation, physical.rotation);
    const result = ikResult;
    document.getElementById('ik-position').textContent = result ? formatVector(result.pose.position) : 'Not solved';
    document.getElementById('physics-position').textContent = formatVector(physical.position);
    document.getElementById('position-error').textContent = result ? (result.positionError * 1000).toFixed(2) + ' mm' : '--';
    document.getElementById('orientation-error').textContent = result ? result.orientationError.toFixed(2) + ' deg' : '--';
    document.getElementById('physical-error').textContent =
        (physicalPositionError * 1000).toFixed(1) + ' mm / ' + physicalOrientationError.toFixed(2) + ' deg';
    document.getElementById('iterations').textContent = result
        ? result.iterations + ' / ' + result.manipulability.toExponential(1) : '--';
    document.getElementById('ik-status').textContent = result ? result.status : 'Ready';
    robot.ikError = { position: physicalPositionError, orientation: physicalOrientationError };
    updateVacuumReadouts();
}

function updateVacuumReadouts() {
    const metrics = getVacuumMetrics();
    if (metrics.attached) {
        suctionState = 'SEALED';
    } else if (robot.vacuum.objectOnPlace && !vacuumEnabled) {
        suctionState = 'PLACED';
    } else if (vacuumEnabled && metrics.sealEligible) {
        suctionState = effectiveEfficiency < sealEfficiency * 0.6 ? 'LEAKING' : 'INSUFFICIENT';
    } else if (everAttached && vacuumEnabled) {
        suctionState = robot.vacuum.object.position.y < 0.25 ? 'DROPPED' : 'LOST SEAL';
    } else {
        suctionState = 'SEARCHING';
    }
    document.getElementById('vacuum-pressure-reading').textContent =
        vacuumPressureKPa.toFixed(1) + ' kPa';
    document.getElementById('cup-contact').textContent =
        cupContact ? 'contact' : 'none';
    document.getElementById('seal-gap').textContent =
        (metrics.gap * 1000).toFixed(1) + ' mm / ' + (metrics.alignment / DEG).toFixed(1) + ' deg';
    document.getElementById('suction-force').textContent =
        metrics.maxForce.toFixed(1) + ' N / ' + suctionForce.toFixed(1) + ' N';
    document.getElementById('force-margin').textContent =
        (metrics.maxForce - metrics.weight).toFixed(1) + ' N';
    document.getElementById('seal-efficiency-reading').textContent =
        (effectiveEfficiency * 100).toFixed(0) + ' %';
    const state = document.getElementById('suction-state');
    state.textContent = suctionState;
    state.className = metrics.attached || suctionState === 'PLACED' ? 'sealed' :
        (suctionState === 'SEARCHING' ? '' : 'warning');
    robot.vacuum.sealRing.material.color.set(metrics.attached ? '#10b981' : vacuumEnabled ? '#ef4444' : '#f59e0b');
    // The arrow from the cup face along the force on the cup, in the scene.
    const arrowDirection = pointFromLeftHanded(metrics.pullDirection.scale(-1)).normalize();
    const arrowLength = suctionForce > 0 ? 0.15 + suctionForce / metrics.maxForce * 0.35 : 0.15;
    suctionArrow.position.copy(pointFromLeftHanded(metrics.cupFace)).addScaledVector(arrowDirection, arrowLength / 2);
    suctionArrow.scale.y = arrowLength;
    suctionArrow.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), arrowDirection);
    suctionArrow.visible = document.getElementById('force-arrow').checked && suctionForce > 0;
    robot.vacuumState = {
        pressureKPa: vacuumPressureKPa,
        cupDiameter: CUP_DIAMETER,
        sealEfficiency: effectiveEfficiency,
        maxForce: metrics.maxForce,
        appliedForce: suctionForce,
        weight: metrics.weight,
        sealGap: metrics.gap,
        sealTilt: metrics.alignment / DEG,
        contact: cupContact,
        attached: metrics.attached,
        state: suctionState
    };
    if (task) {
        document.getElementById('task-state').textContent = task.state;
        document.getElementById('cycle-time').textContent = task.elapsed.toFixed(1) + ' s';
        document.getElementById('task-counts').textContent =
            task.successes + ' / ' + task.failures;
        document.getElementById('task-failure').textContent = task.lastFailure || '--';
    }
}

function quaternionAngle(a, b) {
    return 2 * Math.acos(clamp(Math.abs(LeftHanded.Quaternion.Dot(a, b)), 0, 1)) / DEG;
}

function formatVector(vector) {
    return [vector.x, vector.y, vector.z].map(function (value) { return value.toFixed(2); }).join(' / ') + ' m';
}

// Solves the IK for targetPose and starts a joint move to the solution. The
// previous solution is the seed, so solving the same pose again changes nothing.
function solveTarget(force, seedAngles) {
    const seed = seedAngles || robot.joints.map(function (joint) { return joint.target; });
    if (force) {
        manualGoal = true;
    }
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
    robot.joints.forEach(function (joint, index) { joint.target = result.angles[index]; });
    const heading = motion && !motion.linear && !motion.task ? motion.to : commandAngles();
    if (result.angles.some(function (angle, index) { return Math.abs(angle - heading[index]) > 0.01; })) {
        startJointMove(result.angles, false);
    }
    syncTargetControls();
    return result;
}

// The target fields hold the left-handed numbers of the Babylon.js sample.
function readTargetControls() {
    const position = new LeftHanded.Vector3(
        Number(document.getElementById('target-x').value),
        Number(document.getElementById('target-y').value),
        Number(document.getElementById('target-z').value));
    if (!position.asArray().every(Number.isFinite)) {
        throw new Error('Target position must contain finite numbers.');
    }
    const pitch = Number(document.getElementById('target-pitch').value) * DEG;
    const yaw = Number(document.getElementById('target-yaw').value) * DEG;
    const roll = Number(document.getElementById('target-roll').value) * DEG;
    targetPose = { position: position, rotation: LeftHanded.Quaternion.FromEulerAngles(pitch, yaw, roll) };
    document.getElementById('pose').value = '';
    solveTarget(true);
    updateReadouts();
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

function setTargetFromAngles(angles, syncControls) {
    const pose = RobotKinematics.forward(angles);
    targetPose = { position: pose.position.clone(), rotation: pose.rotation.clone() };
    if (syncControls !== false) {
        syncTargetPoseControls();
    }
}

function applyPose(name) {
    const pose = POSES[name];
    if (!pose) {
        throw new Error('Unknown pose preset: ' + name);
    }
    setDemo(false);
    setTargetFromAngles(pose);
    document.getElementById('pose').value = name;
    solveTarget(true, pose);
}

function setDemo(enabled) {
    autoDemo = enabled;
    manualGoal = false;
    demoTime = 0;
    document.getElementById('demo').checked = enabled;
    document.getElementById('pose').disabled = enabled;
    document.getElementById('solve').disabled = enabled;
    for (const id of ['target-x', 'target-y', 'target-z', 'target-pitch', 'target-yaw', 'target-roll']) {
        document.getElementById(id).disabled = enabled;
    }
    for (const id of ['vacuum-enabled', 'vacuum-pressure', 'seal-efficiency', 'object-mass']) {
        document.getElementById(id).disabled = enabled;
    }
    if (task) {
        if (enabled) {
            task.start();
            resumeTaskMotion();
        } else {
            task.pause();
        }
    }
}

function setPhysicsShapes(visible) {
    for (const body of robot.bodies) {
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
    viewer.update();
    updateReadouts();
    robot.view.trail.add(robot.view.marker.position);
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
    viewer.dispose();
    robot.view.trail.dispose();
    stage.scene.remove(robot.group);
    disposeObject(robot.group);
    world.release();
    demoTime = 0;
    autoDemo = false;
    physicsTicks = 0;
    motion = null;
    motionRate = 1;
    taskMotion = null;
    trackingLost = false;
    manualGoal = false;
    lastToolPosition = null;
    toolSpeed = 0;
    objectMass = scenario === 'heavy' ? 4 : 1;
    vacuumPressureKPa = scenario === 'low-pressure' ? 1.2 : 5;
    sealEfficiency = 0.95;
    effectiveEfficiency = sealEfficiency;
    vacuumEnabled = false;
    suctionState = 'SEARCHING';
    suctionForce = 0;
    cupContact = false;
    everAttached = false;
    leakStartTime = 0;
    createWorld();
    syncControls();
}

function syncTargetControls() {
    for (const joint of robot.joints) {
        const name = joint.spec.name;
        if (!document.getElementById(name + '-target')) {
            continue;
        }
        document.getElementById(name + '-target').value = joint.target;
        document.getElementById(name + '-target-value').textContent = joint.target.toFixed(1) + ' deg';
    }
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    document.getElementById('axes').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('target-axes').checked = true;
    document.getElementById('trail').checked = true;
    document.getElementById('pose').value = 'home';
    document.getElementById('scenario').value = scenario;
    document.getElementById('continuous').checked = true;
    setDemo(true);
    setPhysicsShapes(true);
    syncVacuumControls();
    for (const joint of robot.joints) {
        const name = joint.spec.name;
        document.getElementById(name + '-torque').value = joint.torque;
        document.getElementById(name + '-torque-value').textContent = joint.torque + ' N m';
    }
    syncTargetControls();
    solveTarget(true);
    draw();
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
    document.getElementById('cup-diameter').textContent =
        (CUP_DIAMETER * 1000).toFixed(0) + ' mm';
    document.getElementById('seal-efficiency').value = sealEfficiency;
    document.getElementById('seal-efficiency-value').textContent =
        (sealEfficiency * 100).toFixed(0) + ' %';
    document.getElementById('object-mass').value = objectMass;
    document.getElementById('object-mass-value').textContent = objectMass.toFixed(1) + ' kg';
    if (robot && robot.vacuum) {
        setBodyMass(robot.vacuum.objectBody, objectMass);
    }
}

function setupControls() {
    const container = document.getElementById('joints');
    for (const spec of JOINT_SPECS) {
        const section = document.createElement('section');
        section.className = 'joint';
        section.innerHTML = '<h2 style="color:' + spec.color + '">' + spec.name + ' / ' + spec.label + '</h2>' +
            '<label for="' + spec.name + '-target">' + spec.name + ' IK solution angle' +
            '<output id="' + spec.name + '-target-value"></output></label>' +
            '<input id="' + spec.name + '-target" type="range" min="' + spec.min + '" max="' + spec.max + '" step="1" disabled>' +
            '<div class="reading">Current angle <output id="' + spec.name + '-current"></output></div>' +
            '<label for="' + spec.name + '-torque">' + spec.name + ' max torque' +
            '<output id="' + spec.name + '-torque-value"></output></label>' +
            '<input id="' + spec.name + '-torque" type="range" min="0" max="400" step="1">';
        container.appendChild(section);
        document.getElementById(spec.name + '-torque').addEventListener('input', function (event) {
            const joint = robot.joints.find(function (entry) { return entry.spec.name === spec.name; });
            joint.torque = Number(event.target.value);
            Articulation.setTorque(joint.record, joint.torque);
            document.getElementById(spec.name + '-torque-value').textContent = joint.torque + ' N m';
        });
    }
    document.getElementById('pose').addEventListener('change', function (event) {
        if (event.target.value) {
            applyPose(event.target.value);
        }
    });
    document.getElementById('gravity').addEventListener('change', function (event) {
        world.setGravity(event.target.checked ? GRAVITY : 0);
    });
    document.getElementById('demo').addEventListener('change', function (event) { setDemo(event.target.checked); });
    document.getElementById('axes').addEventListener('change', function (event) {
        robot.axes.forEach(function (axis) { axis.visible = event.target.checked; });
    });
    document.getElementById('shapes').addEventListener('change', function (event) { setPhysicsShapes(event.target.checked); });
    document.getElementById('target-axes').addEventListener('change', function (event) {
        robot.view.targetAxes.visible = event.target.checked;
    });
    document.getElementById('trail').addEventListener('change', function (event) {
        robot.view.trail.line.visible = event.target.checked;
    });
    document.getElementById('reset').addEventListener('click', resetSimulation);
    document.getElementById('solve').addEventListener('click', function () { solveTarget(true); updateReadouts(); });
    for (const id of ['target-x', 'target-y', 'target-z', 'target-pitch', 'target-yaw', 'target-roll']) {
        document.getElementById(id).addEventListener('change', readTargetControls);
    }
    document.getElementById('vacuum-enabled').addEventListener('change', function (event) {
        vacuumEnabled = event.target.checked;
        syncVacuumControls();
    });
    document.getElementById('vacuum-pressure').addEventListener('input', function (event) {
        vacuumPressureKPa = Number(event.target.value);
        syncVacuumControls();
    });
    document.getElementById('seal-efficiency').addEventListener('input', function (event) {
        sealEfficiency = Number(event.target.value);
        syncVacuumControls();
    });
    document.getElementById('object-mass').addEventListener('input', function (event) {
        objectMass = Number(event.target.value);
        syncVacuumControls();
    });
    document.getElementById('scenario').addEventListener('change', function (event) {
        scenario = event.target.value;
        resetSimulation();
    });
    document.getElementById('start-task').addEventListener('click', function () {
        document.getElementById('demo').checked = true;
        setDemo(true);
        task.start();
    });
    document.getElementById('pause-task').addEventListener('click', function () {
        document.getElementById('demo').checked = false;
        setDemo(false);
    });
    document.getElementById('step-task').addEventListener('click', function () {
        task.step();
    });
    syncControls();
}

// The state and functions that tests/threejs-physx/vacuum_gripper.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    GRAVITY: GRAVITY,
    JOINT_SPECS: JOINT_SPECS,
    POSES: POSES,
    TRAY_HEIGHT: TRAY_HEIGHT,
    TASK_RADIUS: TASK_RADIUS,
    TASK_YAW: TASK_YAW,
    OBJECT_HEIGHT: OBJECT_HEIGHT,
    CUP_DIAMETER: CUP_DIAMETER,
    OFF_ANGLE_TILT: OFF_ANGLE_TILT,
    PICK_JOINTS: PICK_JOINTS,
    CARRY_PICK_JOINTS: CARRY_PICK_JOINTS,
    CARRY_PLACE_JOINTS: CARRY_PLACE_JOINTS,
    PLACE_JOINTS: PLACE_JOINTS,
    OFF_ANGLE_PICK_JOINTS: OFF_ANGLE_PICK_JOINTS,
    Articulation: Articulation,
    get robot() { return robot; },
    get world() { return world; },
    get task() { return task; },
    get autoDemo() { return autoDemo; },
    get motion() { return motion; },
    get motionRate() { return motionRate; },
    get toolSpeed() { return toolSpeed; },
    get cupContact() { return cupContact; },
    get vacuumEnabled() { return vacuumEnabled; },
    get vacuumPressureKPa() { return vacuumPressureKPa; },
    get effectiveEfficiency() { return effectiveEfficiency; },
    get pickObjectPose() { return pickObjectPose; },
    get placeObjectPose() { return placeObjectPose; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get objectMass() { return objectMass; },
    set objectMass(value) { objectMass = value; },
    rotate: rotate,
    bodyBottom: bodyBottom,
    bodyVelocity: bodyVelocity,
    getVacuumMetrics: getVacuumMetrics,
    getJointAngle: getJointAngle,
    commandAngles: commandAngles,
    physicalToolPosition: physicalToolPosition,
    applyPose: applyPose,
    solveTarget: solveTarget,
    setDemo: setDemo,
    setPhysicsShapes: setPhysicsShapes,
    resetSimulation: resetSimulation,
    updateReadouts: updateReadouts,
    startLoop: startLoop,
    stopLoop: stopLoop,
    advanceFrame: function (milliseconds) { world.advance(milliseconds); },
    draw: draw,
    get stage() { return stage; },
    counts: function () {
        return { shapes: shapeCount(), bodies: robot.bodies.length, objects: objectCount(stage.scene),
            wireframes: viewer.entries.size };
    }
};

async function init() {
    stage = createStage(canvas, { alpha: -Math.PI / 2.5, beta: Math.PI / 2.9, radius: 5.4,
        target: new THREE.Vector3(0, 1.15, 0) });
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
