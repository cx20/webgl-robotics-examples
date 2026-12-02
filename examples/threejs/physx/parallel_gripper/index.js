import { THREE, TIME_STEP, DEG, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage,
    ShapeViewer, material, syncObject, disposeObject, objectCount, buildSixAxisArm, pointFromLeftHanded,
    rotationFromLeftHanded, toolPointLeftHanded, Trail, createFrameAxes, leftHandedView, setFriction,
    setBodyMass } from '../physx-common.js';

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
// Contact offset (m) of the fingers, the object and the pedestal: a touch is
// reported within the sum of two offsets.
const CONTACT_OFFSET = 0.002;
// Position and velocity iterations of the solver for the object.
const OBJECT_ITERATIONS = [32, 8];

// Demo layout: the gripper points straight down over a pedestal that is narrow
// enough to fit between the fingers, so the long fingers can reach past the
// object while it stands on the pedestal.
const PEDESTAL_HEIGHT = 0.80;
const PEDESTAL_WIDTH = 0.12;
const TASK_RADIUS = 1.15;
const OBJECT_HEIGHT = 0.24;
// Distance from the tool point / the palm centre to the centre of the object
// when it is grasped on the pedestal.
const GRASP_OFFSET = 0.22;
const GRASP_FROM_PALM = GRASP_OFFSET + 0.06;
const LIFT_HEIGHT = 0.25;
// Height above the pedestal at which the grip is weakened. The object can
// slide this far down the fingers before the pedestal catches it.
const HOVER_HEIGHT = 0.06;
const RELEASE_CLEARANCE = 0.004;
const SWING_YAW = 25;
const SLIP_SPEED = 0.02;
// The slip speed is smoothed with this time constant (s).
const SLIP_FILTER = 0.05;
const GRASP_TOOL_HEIGHT = PEDESTAL_HEIGHT + OBJECT_HEIGHT / 2 + GRASP_OFFSET;
const GRAVITY = -9.81;

// Joint angles that hold the tool point at the given yaw and height above the
// pedestal radius with the gripper pointing straight down and the fingers
// closing along the radial direction (closed form for the planar shoulder /
// elbow pair; the wrist pitch cancels their sum).
function graspJoints(yawDegrees, toolHeight) {
    const links = RobotKinematics.linkOffsets;
    const upper = links[1].y;
    const forearm = links[2].y + links[3].y;
    const height = toolHeight + links[4].y + links[5].y -
        (RobotKinematics.base.y + links[0].y);
    const cosine = (TASK_RADIUS * TASK_RADIUS + height * height -
        upper * upper - forearm * forearm) / (2 * upper * forearm);
    const elbow = Math.acos(Math.max(-1, Math.min(1, cosine)));
    const shoulder = Math.atan2(TASK_RADIUS, height) -
        Math.atan2(forearm * Math.sin(elbow), upper + forearm * Math.cos(elbow));
    return [yawDegrees, shoulder / DEG, elbow / DEG, 0, 180 - (shoulder + elbow) / DEG, 0];
}

const GRASP_JOINTS = graspJoints(0, GRASP_TOOL_HEIGHT);
const HOVER_JOINTS = graspJoints(0, GRASP_TOOL_HEIGHT + HOVER_HEIGHT);
const RELEASE_JOINTS = graspJoints(0, GRASP_TOOL_HEIGHT + HOVER_HEIGHT + RELEASE_CLEARANCE);
const LIFT_JOINTS = graspJoints(0, GRASP_TOOL_HEIGHT + LIFT_HEIGHT);
const SWING_JOINTS = graspJoints(SWING_YAW, GRASP_TOOL_HEIGHT + LIFT_HEIGHT);
const INITIAL_JOINTS = GRASP_JOINTS;

const GRIPPER_STAGES = [
    'Stage 1: grasp the 1 kg object',
    'Stage 2: lift with a strong grip',
    'Stage 3: weak grip - watch for slip',
    'Stage 4: recover the grasp',
    'Stage 5: release'
];
// Auto Demo steps, repeated as a loop. A step may set the stage label, the
// gripper opening and force (or ramp the force), start an arm move and wait.
const DEMO_LOOP = [
    { stage: 0, opening: GRIPPER_MIN_OPENING, force: 35, wait: 2.5 },
    { stage: 1, force: 60, move: LIFT_JOINTS, linear: true },
    { move: SWING_JOINTS },
    { move: LIFT_JOINTS },
    { move: HOVER_JOINTS, linear: true },
    { wait: 0.5 },
    { stage: 2, forceRamp: { to: 2, seconds: 4 }, wait: 5.5 },
    { stage: 3, force: 50, wait: 1.5 },
    { move: LIFT_JOINTS, linear: true },
    { wait: 1 },
    { move: RELEASE_JOINTS, linear: true },
    { wait: 0.5 },
    { stage: 4, opening: 0.50, force: 20, wait: 2 },
    { move: GRASP_JOINTS, linear: true },
    { wait: 1 }
];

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
// Time to stop on a demo move when Auto Demo is switched off.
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
let trackingLost = false;
// True once the user has set a target by hand; continuous tracking then keeps
// solving for it.
let manualGoal = false;
let lastToolPosition = null;
let toolSpeed = 0;
// Auto Demo progress: the list of steps being run (the loop, or a one-off
// list that first returns to the pedestal) and the index in it.
let demoSteps = DEMO_LOOP;
let demoStep = -1;
let demoStepElapsed = 0;
let demoMoveDone = true;
let demoCycles = 0;
let forceRamp = null;
let gripForce = 35;
let fingerFriction = 1.0;
let objectMass = 1.0;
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

// The palm is fixed to the tool flange. Each finger slides on a prismatic
// joint of the articulation along the X axis of the palm; its joint position
// is its offset from the palm centre, and its velocity drive pushes with at
// most the grip force.
function addGripper(parts) {
    const rotation = parts.rotation;
    const along = function (x, y) { return new THREE.Vector3(x, y, 0).applyQuaternion(rotation); };
    const palmCenter = parts.toolEnd.clone().add(along(0, 0.10));
    const palm = parts.link('gripper-palm', parts.links.tool, { type: 'box', size: [0.52, 0.10, 0.24] },
        palmCenter, rotation, 0.3, '#f0b429');
    parts.articulation.fixed(palm);
    const fingerMaterial = parts.articulation.world.ownMaterial(fingerFriction);
    const xAxis = along(1, 0).normalize();
    const fingers = [-1, 1].map(function (side) {
        const offset = side * GRIPPER_INITIAL_OPENING / 2;
        const body = parts.link(side < 0 ? 'finger-left' : 'finger-right', palm,
            { type: 'box', size: [0.08, 0.38, 0.18], material: fingerMaterial, report: true, contactOffset: CONTACT_OFFSET },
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
    robot = buildSixAxisArm(world, group, JOINT_SPECS, INITIAL_JOINTS, {
        extraLinks: function (parts) { gripper = addGripper(parts); }
    });
    robot.group = group;
    robot.tool = robot.links.tool;
    robot.bodies.push(world.addStatic('floor', new THREE.Vector3(0, -0.05, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [12, 0.10, 12], friction: 0.8 }]));
    // The object stands on a pedestal that is narrow along the finger axis.
    const pedestal = world.addStatic('pedestal', new THREE.Vector3(-TASK_RADIUS, PEDESTAL_HEIGHT / 2, 0),
        new THREE.Quaternion(), [{ type: 'box', size: [PEDESTAL_WIDTH, PEDESTAL_HEIGHT, 0.40], friction: 0.9,
            contactOffset: CONTACT_OFFSET }]);
    robot.bodies.push(pedestal);
    addMesh(group, pedestal, new THREE.BoxGeometry(PEDESTAL_WIDTH, PEDESTAL_HEIGHT, 0.40), '#35a76f');
    const rotation = robot.links.tool.rotation;
    const objectCenter = gripper.palmCenter.clone().add(new THREE.Vector3(0, GRASP_FROM_PALM, 0).applyQuaternion(rotation));
    const objectBody = world.addDynamic('grasp-object', objectCenter, rotation, objectMass,
        [{ type: 'box', size: [0.18, OBJECT_HEIGHT, 0.18], friction: 1.0, report: true, contactOffset: CONTACT_OFFSET }],
        [0.06, 0.18]);
    // PhysX solves touching bodies with the largest iteration count among
    // them. With the default 4 position iterations the squeezed object
    // jitters by 0.1 mm per step, and with 16 still while the arm moves; with
    // 32 it stays still in the grasp, as with Havok.
    objectBody.actor.setSolverIterationCounts(OBJECT_ITERATIONS[0], OBJECT_ITERATIONS[1]);
    robot.bodies.push(objectBody);
    addMesh(group, objectBody, new THREE.BoxGeometry(0.18, OBJECT_HEIGHT, 0.18), '#d64b4b');
    gripper.objectBody = objectBody;
    gripper.object = leftHandedView(objectBody);
    gripper.pedestal = pedestal;
    gripper.objectOnPedestal = false;
    gripper.lastPedestalTick = -100000;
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
        if (body === objectBody && other === pedestal) {
            gripper.lastPedestalTick = physicsTicks;
        }
    });
    robot.view = createVisualization(group);
    setTargetFromAngles(INITIAL_JOINTS, false);
    ikResult = InverseKinematics.solve(INITIAL_JOINTS, targetPose, JOINT_SPECS, TRACKING_IK);
    physicsTicks = 0;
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
    // A demo move slows to a stop on its path when Auto Demo is switched off.
    const hold = Boolean(motion && motion.task && !autoDemo);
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
            if (motion.task) {
                demoMoveDone = true;
            }
            motion = null;
        }
    }
    robot.joints.forEach(function (joint, index) {
        joint.commandRate = (joint.command - previous[index]) / dt;
    });
}

function updateMotors(dt) {
    updateGraspState(dt);
    const toolPosition = physicalToolPosition();
    toolSpeed = lastToolPosition ? LeftHanded.Vector3.Distance(toolPosition, lastToolPosition) / dt : 0;
    lastToolPosition = toolPosition;
    if (autoDemo) {
        demoTime += dt;
        updateDemo(dt);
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

// Sends the arm to a demo pose given by its joint angles: a joint move, or a
// straight tool line when `linear` is set.
function setDemoMove(angles, linear) {
    setTargetFromAngles(angles);
    ikResult = InverseKinematics.solve(angles, targetPose, JOINT_SPECS, TRACKING_IK);
    robot.joints.forEach(function (joint, index) { joint.target = angles[index]; });
    syncTargetControls();
    demoMoveDone = false;
    if (linear) {
        startLinearMove(targetPose, LINEAR_SPEED, true);
    } else {
        startJointMove(angles, true);
    }
}

function enterDemoStep(index) {
    const step = demoSteps[index];
    demoStep = index;
    demoStepElapsed = 0;
    demoMoveDone = true;
    if (step.stage !== undefined) {
        document.getElementById('demo-stage').textContent = GRIPPER_STAGES[step.stage];
    }
    if (step.opening !== undefined) {
        gripperOpening = step.opening;
    }
    if (step.force !== undefined) {
        gripForce = step.force;
        forceRamp = null;
    }
    if (step.forceRamp) {
        forceRamp = {
            to: step.forceRamp.to,
            rate: Math.abs(step.forceRamp.to - gripForce) / step.forceRamp.seconds
        };
    }
    if (step.move) {
        setDemoMove(step.move, step.linear);
    }
    syncGripperControls();
}

// Steps that bring the arm back to the pedestal when Auto Demo is switched on
// again. A held object is first put down, using its measured position in the
// grasp, so it is not dropped from wherever the arm happens to be.
function returnSteps() {
    const gripper = robot.gripper;
    const steps = [{ move: LIFT_JOINTS }];
    if (gripper.fingers[0].contact && gripper.fingers[1].contact) {
        const relative = rotate(gripper.object.position.subtract(gripper.palm.position),
            gripper.palm.rotationQuaternion.conjugate());
        steps.push({
            move: graspJoints(0, PEDESTAL_HEIGHT + OBJECT_HEIGHT / 2 + RELEASE_CLEARANCE +
                relative.y - (GRASP_FROM_PALM - GRASP_OFFSET)),
            linear: true
        }, { wait: 0.5 });
    }
    steps.push({ stage: 4, opening: 0.50, force: 20, wait: 2 },
        { move: GRASP_JOINTS, linear: true }, { wait: 1 });
    return steps;
}

// Runs the Auto Demo: a step ends when its move has finished and its wait time
// has passed. After the last step the loop starts again.
function updateDemo(dt) {
    if (demoStep < 0) {
        enterDemoStep(0);
    }
    demoStepElapsed += dt;
    if (forceRamp) {
        const change = forceRamp.rate * dt;
        gripForce += clamp(forceRamp.to - gripForce, -change, change);
        if (physicsTicks % 12 === 0) {
            document.getElementById('grip-force').value = gripForce;
            document.getElementById('grip-force-value').textContent = gripForce.toFixed(0) + ' N';
        }
    }
    if (demoMoveDone && demoStepElapsed >= (demoSteps[demoStep].wait || 0)) {
        if (demoStep + 1 < demoSteps.length) {
            enterDemoStep(demoStep + 1);
        } else {
            if (demoSteps === DEMO_LOOP) {
                demoCycles++;
            }
            demoSteps = DEMO_LOOP;
            enterDemoStep(0);
        }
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

// Classifies the grasp once per physics step, so the readout is the same with
// or without rendering.
function updateGraspState(dt) {
    const gripper = robot.gripper;
    const left = gripper.fingers[0];
    const right = gripper.fingers[1];
    for (const finger of gripper.fingers) {
        finger.contact = physicsTicks - finger.lastContactTick <= CONTACT_HOLD_TICKS;
    }
    gripper.objectOnPedestal = physicsTicks - gripper.lastPedestalTick <= CONTACT_HOLD_TICKS;
    const objectPoint = gripper.object.position;
    const relative = rotate(objectPoint.subtract(gripper.palm.position), gripper.palm.rotationQuaternion.conjugate());
    const slipSpeed = lastObjectLocal ? LeftHanded.Vector3.Distance(relative, lastObjectLocal) / dt : 0;
    lastObjectLocal = relative;
    smoothSlipSpeed += (slipSpeed - smoothSlipSpeed) * Math.min(1, dt / SLIP_FILTER);
    const inGripWindow = Math.abs(relative.x) < gripperOpening * 0.55 &&
        Math.abs(relative.y - GRASP_FROM_PALM) < 0.18;
    const bothContacts = left.contact && right.contact;
    const closed = gripperOpening <= 0.38;
    if (bothContacts && inGripWindow) {
        if (!everGrasped) {
            graspAnchorLocal = relative.clone();
            everGrasped = true;
        }
        // Slip is the drift of the object inside the grasp.
        gripper.slipDistance = LeftHanded.Vector3.Distance(graspAnchorLocal, relative);
        // Whether the grasp holds is measured, not worked out from the grip
        // force: the object slips while it moves between the fingers.
        if (gripper.objectOnPedestal && gripper.slipDistance > 0.02) {
            // It slid down the fingers until the pedestal caught it.
            graspState = 'DROPPED';
        } else {
            graspState = smoothSlipSpeed > SLIP_SPEED ? 'SLIPPING' : 'GRASPED';
        }
    } else if (everGrasped && closed) {
        graspState = objectPoint.y < PEDESTAL_HEIGHT || gripper.objectOnPedestal ? 'DROPPED' : 'SLIPPING';
    } else {
        graspState = closed ? 'SEARCHING' : 'OPEN';
        if (!closed && !left.contact && !right.contact) {
            // Released: the next grasp measures slip from a new anchor.
            everGrasped = false;
            graspAnchorLocal = null;
        }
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
    state.className = graspState === 'GRASPED' ? 'grasped' :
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
    forceRamp = null;
    if (enabled) {
        // On a fresh scene the loop starts directly; later the arm first
        // returns to the pedestal.
        demoSteps = physicsTicks === 0 ? DEMO_LOOP : returnSteps();
        demoStep = -1;
    }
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
    trackingLost = false;
    manualGoal = false;
    lastToolPosition = null;
    toolSpeed = 0;
    demoSteps = DEMO_LOOP;
    demoStep = -1;
    demoStepElapsed = 0;
    demoMoveDone = true;
    demoCycles = 0;
    forceRamp = null;
    gripperOpening = 0.20;
    gripperCommand = GRIPPER_INITIAL_OPENING;
    gripperRate = 0;
    gripperCenter = 0;
    gripForce = 35;
    fingerFriction = 1.0;
    objectMass = 1.0;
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
    document.getElementById('continuous').checked = true;
    setDemo(true);
    setPhysicsShapes(true);
    syncGripperControls();
    document.getElementById('demo-stage').textContent = GRIPPER_STAGES[0];
    for (const joint of robot.joints) {
        const name = joint.spec.name;
        document.getElementById(name + '-torque').value = joint.torque;
        document.getElementById(name + '-torque-value').textContent = joint.torque + ' N m';
    }
    syncTargetControls();
    syncTargetPoseControls();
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
    syncControls();
}

// The state and functions that tests/threejs-physx/parallel_gripper.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    GRAVITY: GRAVITY,
    JOINT_SPECS: JOINT_SPECS,
    PEDESTAL_HEIGHT: PEDESTAL_HEIGHT,
    OBJECT_HEIGHT: OBJECT_HEIGHT,
    GRIPPER_MIN_OPENING: GRIPPER_MIN_OPENING,
    GRIPPER_MAX_OPENING: GRIPPER_MAX_OPENING,
    GRIPPER_INITIAL_OPENING: GRIPPER_INITIAL_OPENING,
    GRIPPER_STAGES: GRIPPER_STAGES,
    LIFT_HEIGHT: LIFT_HEIGHT,
    HOVER_HEIGHT: HOVER_HEIGHT,
    LINEAR_SPEED: LINEAR_SPEED,
    GRASP_JOINTS: GRASP_JOINTS,
    HOVER_JOINTS: HOVER_JOINTS,
    LIFT_JOINTS: LIFT_JOINTS,
    SWING_JOINTS: SWING_JOINTS,
    Articulation: Articulation,
    get robot() { return robot; },
    get world() { return world; },
    get autoDemo() { return autoDemo; },
    get demoTime() { return demoTime; },
    get demoCycles() { return demoCycles; },
    get motion() { return motion; },
    get toolSpeed() { return toolSpeed; },
    get graspState() { return graspState; },
    get gripperOpening() { return gripperOpening; },
    set gripperOpening(value) { gripperOpening = value; },
    get gripForce() { return gripForce; },
    set gripForce(value) { gripForce = value; },
    get fingerFriction() { return fingerFriction; },
    set fingerFriction(value) { fingerFriction = value; },
    get objectMass() { return objectMass; },
    set objectMass(value) { objectMass = value; },
    getJointAngle: getJointAngle,
    commandAngles: commandAngles,
    physicalToolPosition: physicalToolPosition,
    fingerOffsets: fingerOffsets,
    getGripperOpening: getGripperOpening,
    startJointMove: startJointMove,
    startLinearMove: startLinearMove,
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
    stage = createStage(canvas, { alpha: -Math.PI / 2.5, beta: Math.PI / 2.9, radius: 4.4,
        target: new THREE.Vector3(-0.45, 1.05, 0) });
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
