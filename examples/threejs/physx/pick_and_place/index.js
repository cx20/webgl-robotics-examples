import { THREE, TIME_STEP, DEG, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage,
    ShapeViewer, material, syncObject, disposeObject, objectCount, buildSixAxisArm, pointFromLeftHanded,
    rotationFromLeftHanded, toolPointLeftHanded, Trail, createFrameAxes, leftHandedView, setFriction,
    setBodyMass, bodyBottom, bodyVelocity } from '../physx-common.js';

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
// The object slips while it moves between the fingers faster than this
// (m/s). The speed is smoothed with the time constant SLIP_FILTER (s).
const SLIP_SPEED = 0.02;
const SLIP_FILTER = 0.05;
// Contact offset (m) of the fingers, the object and the pedestal: a touch is
// reported within the sum of two offsets.
const CONTACT_OFFSET = 0.002;
// Position and velocity iterations of the solver for the object.
const OBJECT_ITERATIONS = [32, 8];

// Task layout in cylindrical coordinates around the base axis. The gripper
// points straight down in every task pose.
const TRAY_HEIGHT = 0.80;
const TASK_RADIUS = 1.15;
const TASK_YAW = 35;
const LIFT_HEIGHT = 0.35;
const PRE_PLACE_HEIGHT = 0.08;
const RELEASE_CLEARANCE = 0.003;
const OBJECT_HEIGHT = 0.24;
// Distance from the tool point to the centre of a grasped object. The object
// reaches 3 cm past the fingertips, so the fingers never touch a tray.
const GRASP_OFFSET = 0.25;
// The same distance measured from the palm centre.
const GRASP_FROM_PALM = GRASP_OFFSET + 0.06;
const GRASP_TOOL_HEIGHT = TRAY_HEIGHT + OBJECT_HEIGHT / 2 + GRASP_OFFSET;
const GRAVITY = -9.81;

// Joint angles that hold the tool point at the given yaw, radius and height
// with the gripper pointing straight down (closed form for the planar
// shoulder / elbow pair; the wrist pitch cancels their sum).
function graspJoints(yawDegrees, toolHeight, radius = TASK_RADIUS) {
    const links = RobotKinematics.linkOffsets;
    const upper = links[1].y;
    const forearm = links[2].y + links[3].y;
    const height = toolHeight + links[4].y + links[5].y -
        (RobotKinematics.base.y + links[0].y);
    const cosine = (radius * radius + height * height -
        upper * upper - forearm * forearm) / (2 * upper * forearm);
    const elbow = Math.acos(Math.max(-1, Math.min(1, cosine)));
    const shoulder = Math.atan2(radius, height) -
        Math.atan2(forearm * Math.sin(elbow), upper + forearm * Math.cos(elbow));
    return [yawDegrees, shoulder / DEG, elbow / DEG, 0, 180 - (shoulder + elbow) / DEG, 90];
}

const PICK_JOINTS = graspJoints(-TASK_YAW, GRASP_TOOL_HEIGHT);
const CARRY_PICK_JOINTS = graspJoints(-TASK_YAW, GRASP_TOOL_HEIGHT + LIFT_HEIGHT);
const CARRY_PLACE_JOINTS = graspJoints(TASK_YAW, GRASP_TOOL_HEIGHT + LIFT_HEIGHT);
const PRE_PLACE_JOINTS = graspJoints(TASK_YAW, GRASP_TOOL_HEIGHT + PRE_PLACE_HEIGHT);
const PLACE_JOINTS = graspJoints(TASK_YAW, GRASP_TOOL_HEIGHT + RELEASE_CLEARANCE);
const PLACE_REST_JOINTS = graspJoints(TASK_YAW, GRASP_TOOL_HEIGHT);
const TRAY_CENTRE = gripperObjectPose(RobotKinematics.forward(PICK_JOINTS));
let approachHeight = 0;
const INITIAL_TASK_JOINTS = PICK_JOINTS.slice();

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
    CARRY_PICK_JOINTS.splice(0, 6, ...pose(LIFT_HEIGHT));
    INITIAL_TASK_JOINTS.splice(0, 6, ...pose(approachHeight));
    resetSimulation();
    setDemo(true);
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
const LINEAR_SLOW_SPEED = 0.10;
const LINEAR_ACCELERATION = 1.0;
const ANGULAR_SPEED = 60;
const MOVE_MIN_SECONDS = 0.4;
// Time to stop on / accelerate along a task move when it is paused / resumed.
const PAUSE_RAMP_SECONDS = 0.4;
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
let gripperOpening = 0.20;
let gripperCommand = GRIPPER_INITIAL_OPENING;
let gripperRate = 0;
let gripperCenter = 0;
let motion = null;
let motionRate = 1;
let taskMotion = null;
let trackingLost = false;
// True once the user has set a target by hand; continuous tracking then keeps
// solving for it. Pausing the task does not count, so the arm simply stops.
let manualGoal = false;
let gripForce = 35;
let fingerFriction = 1.0;
let objectMass = 1.0;
let task;
let pickPose;
let pickObjectPose;
let placeObjectPose;
let lastToolPosition = null;
let toolSpeed = 0;
let pickStation;
let placeStation;
let scenario = 'normal';
let graspState = 'SEARCHING';
let everGrasped = false;
let graspAnchorLocal = null;
let lastObjectLocal = null;
let smoothSlipSpeed = 0;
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

// The palm is fixed to the tool flange and collides with nothing. Each
// finger slides on a prismatic joint of the articulation along the X axis of
// the palm; its joint position is its offset from the palm centre, and its
// velocity drive pushes with at most the grip force. Collision groups as in
// the Babylon.js sample: 2 trays, 4 object, 8 gripper.
function addGripper(parts) {
    const rotation = parts.rotation;
    const along = function (x, y) { return new THREE.Vector3(x, y, 0).applyQuaternion(rotation); };
    const palmCenter = parts.toolEnd.clone().add(along(0, 0.10));
    const palm = parts.link('gripper-palm', parts.links.tool, { type: 'box', size: [0.52, 0.10, 0.24], group: 8, mask: 0 },
        palmCenter, rotation, 0.3, '#f0b429');
    parts.articulation.fixed(palm);
    const fingerMaterial = parts.articulation.world.ownMaterial(fingerFriction);
    const xAxis = along(1, 0).normalize();
    const fingers = [-1, 1].map(function (side) {
        const offset = side * GRIPPER_INITIAL_OPENING / 2;
        const body = parts.link(side < 0 ? 'finger-left' : 'finger-right', palm,
            { type: 'box', size: [0.08, 0.24, 0.18], material: fingerMaterial, group: 8, mask: 2 | 4, report: true,
                contactOffset: CONTACT_OFFSET },
            palmCenter.clone().add(along(offset, 0.28)), rotation, 0.15, side < 0 ? '#f2c94c' : '#41b6c4');
        const limits = [side * GRIPPER_MIN_OPENING / 2, side * GRIPPER_MAX_OPENING / 2];
        const record = parts.articulation.prismatic(body, xAxis,
            { min: Math.min(limits[0], limits[1]), max: Math.max(limits[0], limits[1]), force: gripForce }, offset);
        return { side: side, body: body, mesh: leftHandedView(body), record: record,
            contact: false, lastContactTick: -100000 };
    });
    return { palmBody: palm, palm: leftHandedView(palm), palmCenter: palmCenter, fingers: fingers,
        fingerMaterial: fingerMaterial };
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
    let gripper;
    robot = buildSixAxisArm(world, group, JOINT_SPECS, INITIAL_TASK_JOINTS, {
        extraLinks: function (parts) { gripper = addGripper(parts); }
    });
    robot.group = group;
    robot.tool = robot.links.tool;
    robot.bodies.push(world.addStatic('floor', new THREE.Vector3(0, -0.05, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [12, 0.10, 12], friction: 0.8 }]));
    pickPose = RobotKinematics.forward(PICK_JOINTS);
    pickObjectPose = gripperObjectPose(pickPose);
    placeObjectPose = gripperObjectPose(RobotKinematics.forward(PLACE_REST_JOINTS));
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
    pickStation = station('pick-tray', TRAY_CENTRE, '#35a76f');
    placeStation = station('place-tray', placeObjectPose, '#397fd1');
    const rotation = robot.links.tool.rotation;
    const objectCenter = gripper.palmCenter.clone().add(new THREE.Vector3(0, GRASP_FROM_PALM + approachHeight, 0).applyQuaternion(rotation));
    const objectBody = world.addDynamic('grasp-object', objectCenter, rotation, objectMass,
        [{ type: 'box', size: [0.18, OBJECT_HEIGHT, 0.18], friction: 1.0, group: 4, mask: 1 | 2 | 8, report: true,
            contactOffset: CONTACT_OFFSET }], [0.06, 0.18]);
    // PhysX solves touching bodies with the largest iteration count among
    // them. With the default 4 position iterations a squeezed object jitters
    // in the grasp; with 32 it stays still, as with Havok.
    objectBody.actor.setSolverIterationCounts(OBJECT_ITERATIONS[0], OBJECT_ITERATIONS[1]);
    robot.bodies.push(objectBody);
    addMesh(group, objectBody, new THREE.BoxGeometry(0.18, OBJECT_HEIGHT, 0.18), '#d64b4b');
    gripper.objectBody = objectBody;
    gripper.object = leftHandedView(objectBody);
    gripper.objectOnPlace = false;
    gripper.lastPlaceTick = -100000;
    gripper.slipDistance = 0;
    robot.gripper = gripper;
    // Started and continued contacts refresh a tick stamp. The contact flags
    // are derived from it once per physics step, with a short hold so that
    // solver noise cannot make them chatter.
    world.onContact(function (body, other, events) {
        if (!events.found && !events.persists) {
            return;
        }
        for (const finger of gripper.fingers) {
            if (body === finger.body && other === objectBody) {
                finger.lastContactTick = physicsTicks;
            }
        }
        if (body === objectBody && other === placeStation) {
            gripper.lastPlaceTick = physicsTicks;
        }
    });
    robot.view = createVisualization(group);
    targetPose = RobotKinematics.forward(JOINT_SPECS.map(function (spec) { return spec.home; }));
    ikResult = null;
    physicsTicks = 0;
    task = new PickAndPlaceTask({ enter: enterTaskState });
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
    updateGraspState();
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
    updateGripperMotors(dt);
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
    const gripper = robot.gripper;
    const objectVelocity = bodyVelocity(gripper.objectBody);
    const objectBottom = bodyBottom(gripper.objectBody);
    const objectPosition = gripper.object.position;
    const objectAtPlace = gripper.objectOnPlace &&
        Math.hypot(objectPosition.x - placeObjectPose.position.x, objectPosition.z - placeObjectPose.position.z) < 0.05 &&
        Math.abs(objectBottom - TRAY_HEIGHT) < 0.02 &&
        objectVelocity.length() < 0.05;
    return {
        positionError: positionError,
        orientationError: orientationError,
        toolSpeed: toolSpeed,
        motionDone: !taskMotion || taskMotion.done,
        trackingLost: trackingLost,
        opening: getGripperOpening(),
        graspState: graspState,
        leftContact: gripper.fingers[0].contact,
        rightContact: gripper.fingers[1].contact,
        objectAbovePick: gripper.object.position.y > pickObjectPose.position.y + 0.22,
        objectAtPlace: objectAtPlace
    };
}

function gripperObjectPose(toolPose) {
    return {
        position: toolPose.position.add(
            rotate(new LeftHanded.Vector3(0, GRASP_OFFSET, 0), toolPose.rotation)),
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
    if (scenario === 'heavy') {
        objectMass = 4;
    }
    document.getElementById('task-state').textContent = state;
    syncGripperControls();
    if (document.getElementById('J1-current')) {
        updateReadouts();
    }
}

// Finger positions along the palm X axis, relative to the palm centre: the
// positions of the prismatic joints.
function fingerOffsets() {
    return robot.gripper.fingers.map(function (finger) { return Articulation.position(finger.record); });
}

function getGripperOpening() {
    const offsets = fingerOffsets();
    return offsets[1] - offsets[0];
}

function updateGripperMotors(dt) {
    // The opening command follows its target as a critically damped,
    // rate-limited second-order system, so the fingers start and stop smoothly.
    const acceleration = GRIPPER_RESPONSE * GRIPPER_RESPONSE * (gripperOpening - gripperCommand) -
        2 * GRIPPER_RESPONSE * gripperRate;
    gripperRate = clamp(gripperRate + acceleration * dt, -GRIPPER_OPENING_SPEED, GRIPPER_OPENING_SPEED);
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
    robot.gripper.fingers.forEach(function (finger, index) {
        const target = finger.side * gripperCommand / 2;
        const velocity = clamp(finger.side * gripperRate / 2 + FINGER_GAIN * (target - offsets[index]),
            -GRIPPER_FINGER_SPEED, GRIPPER_FINGER_SPEED);
        Articulation.setTorque(finger.record, gripForce + finger.side * bias / 2);
        Articulation.setVelocity(finger.record, velocity);
    });
}

// Classifies the grasp once per physics step, so the task state machine sees
// the same result with or without rendering.
function updateGraspState() {
    const gripper = robot.gripper;
    const left = gripper.fingers[0];
    const right = gripper.fingers[1];
    for (const finger of gripper.fingers) {
        finger.contact = physicsTicks - finger.lastContactTick <= CONTACT_HOLD_TICKS;
    }
    gripper.objectOnPlace = physicsTicks - gripper.lastPlaceTick <= CONTACT_HOLD_TICKS;
    const objectPoint = gripper.object.position;
    const relative = rotate(objectPoint.subtract(gripper.palm.position), gripper.palm.rotationQuaternion.conjugate());
    // The speed at which the object moves between the fingers, smoothed.
    const slipSpeed = lastObjectLocal ? LeftHanded.Vector3.Distance(relative, lastObjectLocal) / TIME_STEP : 0;
    lastObjectLocal = relative;
    smoothSlipSpeed += (slipSpeed - smoothSlipSpeed) * Math.min(1, TIME_STEP / SLIP_FILTER);
    const inGripWindow = Math.abs(relative.x) < gripperOpening * 0.55 &&
        Math.abs(relative.y - GRASP_FROM_PALM) < 0.18;
    const bothContacts = left.contact && right.contact;
    if (bothContacts && inGripWindow) {
        if (!everGrasped) {
            graspAnchorLocal = relative.clone();
            everGrasped = true;
        }
        // Whether the grasp holds is measured, not worked out from the grip
        // force: the object slips while it moves between the fingers.
        graspState = smoothSlipSpeed > SLIP_SPEED ? 'SLIPPING' : 'GRASPED';
    } else if (objectPoint.y < 0.25 && everGrasped) {
        graspState = 'DROPPED';
    } else if (gripper.objectOnPlace && !left.contact && !right.contact) {
        graspState = 'PLACED';
    } else if (everGrasped && !bothContacts) {
        graspState = objectPoint.y < TRAY_HEIGHT ? 'DROPPED' : 'SLIPPING';
    } else {
        graspState = gripperOpening > 0.38 ? 'OPEN' : 'SEARCHING';
    }
    // Slip is the drift of the object inside the grasp, so it is only
    // measured while both fingers hold it.
    if (bothContacts && graspAnchorLocal) {
        gripper.slipDistance = LeftHanded.Vector3.Distance(graspAnchorLocal, relative);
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
    updateGripperReadouts();
}

function updateGripperReadouts() {
    const offsets = fingerOffsets();
    const opening = offsets[1] - offsets[0];
    const left = robot.gripper.fingers[0];
    const right = robot.gripper.fingers[1];
    document.getElementById('gripper-opening').textContent =
        (opening * 1000).toFixed(0) + ' mm / ' + (offsets[0] * 1000).toFixed(0) + ', ' + (offsets[1] * 1000).toFixed(0) + ' mm';
    document.getElementById('gripper-contacts').textContent =
        (left.contact ? 'contact' : 'none') + ' / ' + (right.contact ? 'contact' : 'none');
    const slipDistance = robot.gripper.slipDistance;
    document.getElementById('gripper-slip').textContent = (slipDistance * 1000).toFixed(0) + ' mm';
    const state = document.getElementById('grasp-state');
    state.textContent = graspState;
    state.className = graspState === 'GRASPED' || graspState === 'PLACED' ? 'grasped' :
        (graspState === 'SLIPPING' ? 'slipping' : graspState === 'DROPPED' ? 'dropped' : '');
    robot.gripperState = {
        opening: opening,
        targetOpening: gripperOpening,
        force: gripForce,
        friction: fingerFriction,
        objectMass: objectMass,
        leftContact: left.contact,
        rightContact: right.contact,
        slipDistance: slipDistance,
        state: graspState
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
    for (const id of ['opening', 'grip-force', 'friction', 'object-mass']) {
        document.getElementById(id).disabled = enabled;
    }
    document.getElementById('open-gripper').disabled = enabled;
    document.getElementById('close-gripper').disabled = enabled;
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
    gripperOpening = 0.20;
    gripperCommand = GRIPPER_INITIAL_OPENING;
    gripperRate = 0;
    gripperCenter = 0;
    gripForce = 35;
    fingerFriction = 1.0;
    objectMass = scenario === 'heavy' ? 4 : 1;
    graspState = 'SEARCHING';
    everGrasped = false;
    graspAnchorLocal = null;
    lastObjectLocal = null;
    smoothSlipSpeed = 0;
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
    syncGripperControls();
    for (const joint of robot.joints) {
        const name = joint.spec.name;
        document.getElementById(name + '-torque').value = joint.torque;
        document.getElementById(name + '-torque-value').textContent = joint.torque + ' N m';
    }
    syncTargetControls();
    solveTarget(true);
    draw();
}

function syncGripperControls() {
    gripperOpening = clamp(gripperOpening, GRIPPER_MIN_OPENING, GRIPPER_MAX_OPENING);
    gripForce = clamp(gripForce, 0, 80);
    fingerFriction = clamp(fingerFriction, 0.1, 1.5);
    objectMass = clamp(objectMass, 0.2, 5);
    document.getElementById('opening').value = gripperOpening;
    document.getElementById('opening-value').textContent = (gripperOpening * 1000).toFixed(0) + ' mm';
    document.getElementById('grip-force').value = gripForce;
    document.getElementById('grip-force-value').textContent = gripForce.toFixed(0) + ' N';
    document.getElementById('friction').value = fingerFriction;
    document.getElementById('friction-value').textContent = fingerFriction.toFixed(2);
    document.getElementById('object-mass').value = objectMass;
    document.getElementById('object-mass-value').textContent = objectMass.toFixed(1) + ' kg';
    if (robot && robot.gripper) {
        setBodyMass(robot.gripper.objectBody, objectMass);
        setFriction(robot.gripper.fingerMaterial, fingerFriction);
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
            '<input id="' + spec.name + '-torque" type="range" min="0" max="300" step="1">';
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
    document.getElementById('opening').addEventListener('input', function (event) {
        gripperOpening = Number(event.target.value);
        syncGripperControls();
    });
    document.getElementById('grip-force').addEventListener('input', function (event) {
        gripForce = Number(event.target.value);
        syncGripperControls();
    });
    document.getElementById('friction').addEventListener('input', function (event) {
        fingerFriction = Number(event.target.value);
        syncGripperControls();
    });
    document.getElementById('object-mass').addEventListener('input', function (event) {
        objectMass = Number(event.target.value);
        syncGripperControls();
    });
    document.getElementById('open-gripper').addEventListener('click', function () {
        gripperOpening = GRIPPER_MAX_OPENING;
        syncGripperControls();
    });
    document.getElementById('close-gripper').addEventListener('click', function () {
        gripperOpening = GRIPPER_MIN_OPENING;
        syncGripperControls();
    });
    document.getElementById('scenario').addEventListener('change', function (event) {
        scenario = event.target.value;
        resetSimulation();
    });
    setupPickTray(positionObject);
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

// The state and functions that tests/threejs-physx/pick_and_place.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    GRAVITY: GRAVITY,
    JOINT_SPECS: JOINT_SPECS,
    POSES: POSES,
    TRAY_HEIGHT: TRAY_HEIGHT,
    TASK_RADIUS: TASK_RADIUS,
    TASK_YAW: TASK_YAW,
    GRIPPER_MIN_OPENING: GRIPPER_MIN_OPENING,
    PICK_JOINTS: PICK_JOINTS,
    CARRY_PICK_JOINTS: CARRY_PICK_JOINTS,
    CARRY_PLACE_JOINTS: CARRY_PLACE_JOINTS,
    PRE_PLACE_JOINTS: PRE_PLACE_JOINTS,
    PLACE_JOINTS: PLACE_JOINTS,
    Articulation: Articulation,
    get robot() { return robot; },
    get world() { return world; },
    get task() { return task; },
    get autoDemo() { return autoDemo; },
    get motion() { return motion; },
    get motionRate() { return motionRate; },
    get toolSpeed() { return toolSpeed; },
    get graspState() { return graspState; },
    get placeObjectPose() { return placeObjectPose; },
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
    rotate: rotate,
    bodyBottom: bodyBottom,
    bodyVelocity: bodyVelocity,
    toolRotation: toolRotation,
    getJointAngle: getJointAngle,
    commandAngles: commandAngles,
    physicalToolPosition: physicalToolPosition,
    getGripperOpening: getGripperOpening,
    syncGripperControls: syncGripperControls,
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
