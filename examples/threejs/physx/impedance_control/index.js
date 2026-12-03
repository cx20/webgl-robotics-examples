import { THREE, DEG, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage, ShapeViewer,
    material, syncObject, disposeObject, objectCount, setMassProperties, bodyPose, applyForce,
    pointFromLeftHanded, rotationFromLeftHanded, axisFromLeftHanded, pointToLeftHanded } from '../physx-common.js';

// The controller and PhysX step 960 times a second, four times as often as
// in the other samples: a torque controller has to be faster than the spring
// that it makes.
const TIME_STEP = 1 / 960;
const JOINT_SPECS = ArmModel.joints;
const TORQUE_LIMITS = JOINT_SPECS.map(function (spec) { return spec.torque; });
const P = ImpedancePrograms;
// Position control, as in the other samples: velocity command = command
// rate + gain * angle error, executed by the velocity drive of the
// articulation.
const JOINT_GAIN = 6;
const JOINT_MAX_SPEED = 2.5;
// The damping of the velocity drive (N m s/rad) in position control, as in
// physx-common.js: a stiff drive that pushes with at most the torque limit.
const DRIVE_DAMPING = 1e7;
// The arm shakes when its tool is faster than this (m/s), when a joint turns
// faster than this (rad/s), or when the torques of a program have been at
// their limits for longer than this (s).
const SHAKING = { tool: 3, joint: 20, saturated: 0.2 };
// The reading of the plate is smoothed with this time constant (s).
const PLATE_FILTER = 0.05;
// The joint rates are smoothed with this time constant (s).
const RATE_FILTER = 0.004;
const OBSTACLE_GROUP = 64;
// The lines of the collision shapes are drawn at this share of their colour.
const SHAPE_ALPHA = 0.3;
// The arrow of a push is this long for every newton (m), and never shorter
// than `least`; `head` is the length of its head.
const ARROW = { scale: 0.02, least: 0.18, head: 0.1 };
// The spring that is drawn between the tool and its target: a coil of this
// radius with this many turns, hidden when it is shorter than `least` (m).
const COIL = { radius: 0.036, wire: 0.0035, turns: 5, points: 120, least: 0.004 };
// The bar beside the plate that shows what the plate weighs: it stands on a
// post as high as the plate and is `scale` m high for every newton. Above
// `high` newtons it is red.
const GAUGE = { x: -1.48, z: -0.56, width: 0.09, scale: 0.0025, least: 0.004, high: 100 };
const DEMO_START_SECONDS = 0.5;
const DEMO_PAUSE_SECONDS = 2.5;
const DEFAULTS = { stiffness: 400, ratio: 1 };
const SCENARIOS = [
    { key: 'float', name: 'Float', program: P.float,
        say: 'No spring: a push moves the tool, and it stays where it is left.',
        label: 'Stage 1: float. The torques hold the arm against gravity, and a damper of 40 N s/m slows the tool. A push of 4 N moves it at 0.1 m/s, and it stays where it is left.' },
    { key: 'spring', name: 'Spring', program: P.spring,
        say: 'A push of 20 N: a soft spring gives way by 100 mm, a stiff one by 10 mm.',
        label: 'Stage 2: spring. A push of 20 N moves the tool by 20 N / stiffness: 100 mm with 200 N/m along X, along Z and down, 10 mm with 2000 N/m.' },
    { key: 'touch', name: 'Touch', program: P.touch,
        say: 'On the plate the spring sets the force: 15 N when it is soft, 82 N when it is stiff.',
        label: 'Stage 3: touch. The target goes 30 mm into the plate. The tool stops on the plate, and the plate weighs stiffness x the distance to the target.' },
    { key: 'wipe', name: 'Wipe', program: P.wipe,
        say: 'The tool keeps its force of 28 N while it wipes across the plate.',
        label: 'Stage 4: wipe. The target is 20 mm inside the plate, so the tool presses with 28 N while it is drawn 0.3 m across.' },
    { key: 'position', name: 'Position control', program: P.position,
        say: 'Without the spring: position control presses as hard as the motors can.',
        label: 'Stage 5: position control. The same 30 mm with the joints driven in position: the arm presses as hard as its motors can.' },
    { key: 'too-stiff', name: 'Too stiff', program: function () { return P.tooStiff(TOO_STIFF); },
        say: 'A spring that is too stiff makes the arm shake.',
        label: 'Stage 6: too stiff. A spring of 5000000 N/m would swing the tool 200 times a second. Above about 2000000 N/m the swing is too fast for a controller that reads the joints 960 times a second, and the arm shakes.' }
];
// The stiffness of the last stage (N/m). The Babylon.js sample has 20000 N/m,
// which shakes Havok's chain of joints. The articulation of PhysX holds up to
// about 2000000 N/m: there, only the step of the controller and the filter of
// the joint rates limit the spring.
const TOO_STIFF = 5000000;
// The link of the articulation that each body of the arm hangs from.
const PARENTS = {
    'rotating-base': 'base', 'upper-arm': 'rotating-base', forearm: 'upper-arm', 'wrist-yaw-link': 'forearm',
    'wrist-pitch-link': 'wrist-yaw-link', 'wrist-roll-link': 'wrist-pitch-link', 'tool-flange': 'wrist-roll-link',
    'gripper-palm': 'tool-flange', 'finger-left': 'gripper-palm', 'finger-right': 'gripper-palm'
};
// Position and velocity iterations of the solver for the arm and the plate:
// they solve the contacts of the fingers with the plate and the slide of the
// plate.
const SOLVER_ITERATIONS = [8, 2];

const canvas = document.getElementById('c');
let PhysX = null;
let stage;
// What is drawn over the scene: the spring, the target and the push over the
// arm, and the tool point and the signs over those.
let overlays;
let world;
let root;
let layers;
let viewer;
let arm;
let plate;
let fixtures;
let task;
let scenario = 'float';
let autoDemo = true;
let paused = false;
let shapesVisible = true;
let physicsTicks = 0;
let demoWait = 0;
let resetPending = false;
// Programs of the Auto Demo that ended well and badly, since the last Reset.
let runs = { done: 0, failed: 0 };
let mode;
let gains;
let ratio;
let target;
let move;
let push;
let manual;
let command;
let control1;
let stats;
let display;
let running = false;
let lastFrame = null;
// Scratch objects for the joint torques, made once.
const scratch = { turn: new THREE.Quaternion(), axis: new THREE.Vector3(), torque: null };

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    running = false;
}

function unlit(hex) {
    return new THREE.MeshBasicMaterial({ color: new THREE.Color(hex) });
}

function rotate(vector, quaternion) {
    const result = new LeftHanded.Vector3();
    vector.rotateByQuaternionToRef(quaternion, result);
    return result;
}

function toVector(point) {
    return new LeftHanded.Vector3(point[0], point[1], point[2]);
}

// A rotation of the arm model, nine numbers row by row, as a quaternion, as
// Quaternion.FromRotationMatrix of Babylon.js makes it.
function toQuaternion(r) {
    const m11 = r[0], m12 = r[1], m13 = r[2];
    const m21 = r[3], m22 = r[4], m23 = r[5];
    const m31 = r[6], m32 = r[7], m33 = r[8];
    const trace = m11 + m22 + m33;
    let s;
    if (trace > 0) {
        s = 0.5 / Math.sqrt(trace + 1);
        return new LeftHanded.Quaternion((m32 - m23) * s, (m13 - m31) * s, (m21 - m12) * s, 0.25 / s);
    }
    if (m11 > m22 && m11 > m33) {
        s = 2 * Math.sqrt(1 + m11 - m22 - m33);
        return new LeftHanded.Quaternion(0.25 * s, (m12 + m21) / s, (m13 + m31) / s, (m32 - m23) / s);
    }
    if (m22 > m33) {
        s = 2 * Math.sqrt(1 + m22 - m11 - m33);
        return new LeftHanded.Quaternion((m12 + m21) / s, 0.25 * s, (m23 + m32) / s, (m13 - m31) / s);
    }
    s = 2 * Math.sqrt(1 + m33 - m11 - m22);
    return new LeftHanded.Quaternion((m13 + m31) / s, (m23 + m32) / s, 0.25 * s, (m21 - m12) / s);
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

// The arm at the joint angles `angles`: an articulation of PhysX with a link
// for every body of the arm model. The links have no damping of their own and
// the joints no friction: what slows the arm is what the controller asks
// for. In impedance control the velocity drives of the joints are switched
// off (setMode), and the joints take the torques of the controller.
function createArm(angles) {
    const boxes = ArmModel.boxes(angles);
    const frames = ArmModel.forward(angles).frames;
    const articulation = new Articulation(world, SOLVER_ITERATIONS);
    const bodies = [];
    const byName = function (name) {
        return bodies.find(function (body) { return body.name === name; });
    };
    ArmModel.bodies.forEach(function (body, index) {
        const size = body.size;
        const position = pointFromLeftHanded(toVector(boxes[index].center));
        const rotation = rotationFromLeftHanded(toQuaternion(boxes[index].rotation));
        // A round body is a hull of 16 sides, as in the Babylon.js sample.
        const shape = Object.assign(body.round
            ? { type: 'cylinder', radius: size[0] / 2, height: size[1], segments: 16 }
            : { type: 'box', size: size.slice() }, {
            friction: 0.5,
            group: 1 << body.group,
            mask: OBSTACLE_GROUP | ArmModel.touches[body.group].reduce(function (mask, group) {
                return mask | 1 << group;
            }, 0)
        });
        const parent = PARENTS[body.name] ? byName(PARENTS[body.name]).link : null;
        const link = articulation.addLink(body.name, parent, position, rotation, null, [shape], [0, 0]);
        if (body.mass > 0) {
            const x = size[0] * size[0];
            const y = size[1] * size[1];
            const z = size[2] * size[2];
            // The moments of inertia of the box or the cylinder, which the
            // model of the controller (ArmDynamics) has too.
            const inertia = body.round
                ? new THREE.Vector3((3 * x / 4 + y) / 12, x / 8, (3 * x / 4 + y) / 12)
                : new THREE.Vector3((y + z) / 12, (x + z) / 12, (x + y) / 12);
            setMassProperties(link, body.mass, inertia.multiplyScalar(body.mass));
        }
        const geometry = body.round
            ? new THREE.CylinderGeometry(size[0] / 2, size[0] / 2, size[1], 48)
            : new THREE.BoxGeometry(size[0], size[1], size[2]);
        const mesh = new THREE.Mesh(geometry, material(body.color));
        mesh.castShadow = true;
        mesh.position.copy(position);
        mesh.quaternion.copy(rotation);
        root.add(mesh);
        bodies.push({ name: body.name, group: body.group, mesh: mesh, link: link });
    });
    const chain = ['base', 'rotating-base', 'upper-arm', 'forearm', 'wrist-yaw-link', 'wrist-pitch-link',
        'wrist-roll-link'].map(byName);
    const joints = JOINT_SPECS.map(function (spec, index) {
        const parent = chain[index];
        const child = chain[index + 1];
        // The axis of the joint is Y or Z of the parent body. A turn about a
        // left-handed axis is the same turn about the mirrored axis, so the
        // joint position of PhysX is the joint angle of the Babylon.js sample.
        const axis = axisFromLeftHanded(spec.axis === 'y' ? LeftHanded.Axis.Y : LeftHanded.Axis.Z)
            .applyQuaternion(parent.link.rotation);
        const record = articulation.revolute(child.link, pointFromLeftHanded(toVector(frames[index].position)), axis,
            { min: spec.min, max: spec.max, torque: 0 }, angles[index]);
        const friction = new PhysX.PxJointFrictionParams(0, 0, 0);
        record.joint.setFrictionParams(record.axis, friction);
        PhysX.destroy(friction);
        return { spec: spec, record: record, parent: parent, child: child, torque: 0 };
    });
    for (const name of ['tool-flange', 'gripper-palm', 'finger-left', 'finger-right']) {
        articulation.fixed(byName(name).link);
    }
    articulation.finish();
    return { articulation: articulation, bodies: bodies, joints: joints, tool: byName('tool-flange') };
}

// The plate that weighs what presses on it. It is a body that slides up and
// down on a D6 joint of PhysX. A spring carries it: a force of stiffness * how
// far it is pressed down, less a damping, which control() puts on the body in
// every step. What presses on the plate is the force of that spring less the
// weight of the plate.
function createPlate() {
    const size = P.plate.size;
    const center = toVector(P.plate.center);
    const identity = new THREE.Quaternion();
    const standHeight = center.y - 0.06;
    const standSize = [size[0] * 0.5, standHeight, size[2] * 0.5];
    const standCenter = pointFromLeftHanded(new LeftHanded.Vector3(center.x, standHeight / 2, center.z));
    const stand = world.addStatic('plate-stand', standCenter, identity,
        [{ type: 'box', size: standSize, friction: 0.5, group: OBSTACLE_GROUP, mask: 0x3f }]);
    const standMesh = new THREE.Mesh(new THREE.BoxGeometry(standSize[0], standSize[1], standSize[2]), material('#5f6b7a'));
    standMesh.position.copy(standCenter);
    standMesh.castShadow = true;
    root.add(standMesh);
    const body = world.addDynamic('plate', pointFromLeftHanded(center), identity, P.plate.mass,
        [{ type: 'box', size: size.slice(), friction: 0.4, group: OBSTACLE_GROUP, mask: 0x3f }], [0, 0]);
    body.actor.setSolverIterationCounts(SOLVER_ITERATIONS[0], SOLVER_ITERATIONS[1]);
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(size[0], size[1], size[2]), material('#2f8f5b'));
    mesh.castShadow = true;
    mesh.position.copy(pointFromLeftHanded(center));
    root.add(mesh);
    const slide = world.addD6Joint(stand, body, pointFromLeftHanded(center), identity, ['eY']);
    slide.setMotion(PhysX.PxD6AxisEnum.eY, PhysX.PxD6MotionEnum.eLIMITED);
    const spring = new PhysX.PxSpring(0, 0);
    const limit = new PhysX.PxJointLinearLimitPair(-P.plate.travel, P.plate.travel, spring);
    slide.setLinearLimit(PhysX.PxD6AxisEnum.eY, limit);
    PhysX.destroy(limit);
    PhysX.destroy(spring);
    return { body: body, mesh: mesh, stand: stand, slide: slide, force: 0, raw: 0 };
}

function freshStats() {
    return { marks: {}, watch: null, watched: {}, torqueShare: 0, saturated: 0, fastest: 0 };
}

function createWorld() {
    // The world has the gravity of the arm model. The bodies of PhysX keep
    // their speed when they move slowly, so the Babylon.js sample's weak
    // gravity, which every body took a million times over, is not needed.
    world = new PhysicsWorld(-ArmDynamics.G, TIME_STEP);
    root = new THREE.Group();
    stage.scene.add(root);
    layers = overlays.map(function (scene) {
        const group = new THREE.Group();
        scene.add(group);
        return group;
    });
    const floor = world.addStatic('floor', new THREE.Vector3(0, -0.05, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [10, 0.10, 10], friction: 0.8, group: OBSTACLE_GROUP, mask: 0x3f }]);

    mode = 'impedance';
    ratio = DEFAULTS.ratio;
    gains = { stiffness: DEFAULTS.stiffness, damping: dampingFor(DEFAULTS.stiffness, DEFAULTS.ratio), turn: P.turn };
    target = { position: P.home.slice(), rotation: ArmModel.forward(ArmModel.down(P.home[0], P.home[1], P.home[2])).rotation,
        velocity: [0, 0, 0] };
    move = null;
    push = [0, 0, 0];
    manual = { push: [0, 0, 0], height: 0 };
    command = null;
    control1 = null;
    stats = freshStats();
    arm = createArm(ArmModel.down(P.home[0], P.home[1], P.home[2]));
    plate = createPlate();
    fixtures = [floor, plate.stand, plate.body];
    for (const joint of arm.joints) {
        setDrive(joint, false);
    }

    display = createDisplay();

    task = new ImpedanceTask({ begin: beginStep, finish: finishStep, trouble: stepTrouble, mark: markStep, ended: programEnded });
    viewer = new ShapeViewer(stage.scene);
    viewer.material.transparent = true;
    viewer.material.opacity = SHAPE_ALPHA;
    world.before.push(control);
}

function getJointAngle(joint) {
    const angle = Articulation.angle(joint.record) * DEG;
    return Math.atan2(Math.sin(angle), Math.cos(angle)) / DEG;
}

function measuredAngles() {
    return arm.joints.map(getJointAngle);
}

// The axis of a joint in the scene, in the left-handed frame of the
// Babylon.js sample.
function jointAxis(joint) {
    const axis = Articulation.pivotAndAxis(joint.record).axis;
    return new LeftHanded.Vector3(-axis.x, -axis.y, axis.z);
}

// What the controller reads of the joints, as encoders give it: the angles,
// and the rates (rad/s) as the change of the angles from step to step, behind
// a low-pass filter. The joint positions of the articulation are exact, so
// the change from step to step is the joint velocity of PhysX. The filter is
// the one of the Babylon.js sample, so the controller damps the arm with the
// same delay: it sets how stiff a spring the arm can take (Stage 6).
function readJoints(dt) {
    const now = measuredAngles();
    const last = arm.angles || now;
    const share = Math.min(1, dt / RATE_FILTER);
    arm.rates = now.map(function (angle, i) {
        const turned = Math.atan2(Math.sin((angle - last[i]) * DEG), Math.cos((angle - last[i]) * DEG));
        const before = arm.rates ? arm.rates[i] : 0;
        return before + (turned / dt - before) * share;
    });
    arm.angles = now;
    return { angles: now, rates: arm.rates };
}

// The tool point that PhysX has, in the left-handed frame.
function physicalTool() {
    const pose = bodyPose(arm.tool.link);
    return pointToLeftHanded(new THREE.Vector3(0, 0.08, 0).applyQuaternion(pose.rotation).add(pose.position));
}

// A torque on a joint for the next step: it turns the link beyond the joint
// one way and the link before it the other way. Two opposite torques on the
// two links of a joint are exactly a torque of that joint in the reduced
// coordinates of the articulation. The torque is about the mirrored joint
// axis, which turns the arm as the left-handed axis does in Babylon.js.
function addJointTorque(joint, torque) {
    const pose = joint.parent.link.actor.getGlobalPose();
    scratch.turn.set(pose.q.x, pose.q.y, pose.q.z, pose.q.w);
    const axis = scratch.axis.copy(joint.record.parentAxis).applyQuaternion(scratch.turn).multiplyScalar(torque);
    const vector = scratch.torque;
    vector.x = axis.x;
    vector.y = axis.y;
    vector.z = axis.z;
    joint.child.link.actor.addTorque(vector, PhysX.PxForceModeEnum.eFORCE, true);
    // The base of the arm is fixed.
    if (joint.parent.name !== 'base') {
        vector.x = -axis.x;
        vector.y = -axis.y;
        vector.z = -axis.z;
        joint.parent.link.actor.addTorque(vector, PhysX.PxForceModeEnum.eFORCE, true);
    }
}

function applyTorque(joint, torque) {
    addJointTorque(joint, torque);
    joint.torque = torque;
}

// The velocity drive of a joint: on in position control, with the torque
// limit of the joint, and off in impedance control.
function setDrive(joint, on) {
    const record = joint.record;
    record.drive.damping = on ? DRIVE_DAMPING : 0;
    record.envelope.maxEffort = on ? joint.spec.torque : 0;
    record.drive.envelope = record.envelope;
    record.joint.setDriveParams(record.axis, record.drive);
    Articulation.setVelocity(record, 0);
}

function setMode(value) {
    mode = value;
    for (const joint of arm.joints) {
        // In impedance control the drives of PhysX are switched off.
        setDrive(joint, value === 'position');
        joint.torque = 0;
    }
    command = value === 'position' ? measuredAngles() : null;
}

// The damping along X, Y and Z that gives a spring a damping ratio.
function dampingFor(stiffness, dampingRatio) {
    return P.toolMass.map(function (mass) {
        return ImpedanceController.damping(stiffness, dampingRatio, mass);
    });
}

function setStiffness(stiffness, dampingRatio, damping) {
    ratio = dampingRatio === undefined ? ratio : dampingRatio;
    gains.stiffness = stiffness;
    gains.damping = damping !== undefined ? damping.slice() : dampingFor(stiffness, ratio);
}

// The task asks for a step to be started.
function beginStep(step) {
    if (step.op === 'gain') {
        setStiffness(step.stiffness, step.ratio, step.damping);
    } else if (step.op === 'mode') {
        setMode(step.mode);
    } else if (step.op === 'move') {
        move = { from: target.position.slice(), to: step.to.slice(), seconds: step.seconds, elapsed: 0 };
    } else if (step.op === 'push') {
        push = step.force.slice();
    }
    if (step.watch) {
        stats.watch = { least: Infinity, most: -Infinity, sum: 0, count: 0, drag: 0 };
    }
}

function finishStep(step) {
    if (step.op === 'push') {
        push = [0, 0, 0];
    }
    if (step.watch && stats.watch) {
        stats.watched = Object.assign({ mean: stats.watch.sum / Math.max(1, stats.watch.count) }, stats.watch);
        stats.watch = null;
    }
}

function stepTrouble() {
    return control1 && (control1.speed > SHAKING.tool || control1.rate > SHAKING.joint ||
        stats.saturated * TIME_STEP > SHAKING.saturated) ? 'The arm shakes' : '';
}

// What is measured at a mark of the program.
function markStep(step) {
    const tool = physicalTool();
    stats.marks[step.name] = {
        seconds: task.seconds,
        stiffness: gains.stiffness,
        damping: gains.damping.slice(),
        target: target.position.slice(),
        tool: tool.asArray(),
        // How far the tool is from its target, as the joints have it.
        offset: control1.offset.slice(),
        speed: control1.speed,
        plateForce: plate.force,
        plateRaw: plate.raw,
        torques: arm.joints.map(function (joint) { return joint.torque; })
    };
}

function programEnded(state) {
    push = [0, 0, 0];
    move = null;
    if (autoDemo) {
        runs[state === 'DONE' ? 'done' : 'failed']++;
    }
}

function runProgram() {
    stats = freshStats();
    task.run(scenarioSettings().program());
}

function smootherstep(value) {
    const x = LeftHanded.Scalar.Clamp(value, 0, 1);
    return x * x * x * (x * (6 * x - 15) + 10);
}

// The spring of the plate, and what the plate weighs.
function updatePlate(dt) {
    const position = bodyPose(plate.body).position;
    const pressed = P.plate.center[1] - position.y;
    // The speed of the plate from where it was a step ago, as in the
    // Babylon.js sample.
    const speed = plate.pressed === undefined ? 0 : -(pressed - plate.pressed) / dt;
    plate.pressed = pressed;
    applyForce(plate.body, new THREE.Vector3(0, P.plate.stiffness * pressed - P.plate.damping * speed, 0), position);
    plate.raw = P.plate.stiffness * pressed - P.plate.mass * ArmDynamics.G;
    plate.force += (plate.raw - plate.force) * Math.min(1, dt / PLATE_FILTER);
}

// One step of the controller, before each step of PhysX.
function control(dt) {
    const joints = readJoints(dt);
    const angles = joints.angles;
    const rates = joints.rates;
    const state = ImpedanceController.toolState(angles, rates);
    if (autoDemo && task.state === 'IDLE' && physicsTicks * TIME_STEP >= DEMO_START_SECONDS) {
        runProgram();
    }
    task.update(dt);
    // The target: on its line while a move is on, and where the sliders
    // put it when no program runs.
    const before = target.position.slice();
    if (move) {
        move.elapsed = Math.min(move.seconds, move.elapsed + dt);
        const blend = smootherstep(move.elapsed / move.seconds);
        target.position = move.from.map(function (value, k) { return value + (move.to[k] - value) * blend; });
        if (move.elapsed >= move.seconds) {
            move = null;
        }
    } else if (!task.busy && !autoDemo) {
        target.position = [P.home[0], P.home[1] + manual.height, P.home[2]];
    }
    target.velocity = target.position.map(function (value, k) { return (value - before[k]) / dt; });
    const force = task.busy ? push : autoDemo ? [0, 0, 0] : manual.push;
    if (force[0] || force[1] || force[2]) {
        // A force mirrors as a point does.
        applyForce(arm.tool.link, pointFromLeftHanded(toVector(force)), pointFromLeftHanded(physicalTool()));
    }
    let wrench = [0, 0, 0, 0, 0, 0];
    let result = null;
    if (mode === 'impedance') {
        wrench = ImpedanceController.wrench(state, target, gains);
        result = ImpedanceController.torques(angles, wrench, TORQUE_LIMITS);
        arm.joints.forEach(function (joint, i) { applyTorque(joint, result.torques[i]); });
    } else {
        // Position control: the joint angles of the target pose are commanded.
        const wanted = ArmModel.down(target.position[0], target.position[1], target.position[2]);
        arm.joints.forEach(function (joint, i) {
            const rate = (wanted[i] - command[i]) / dt;
            command[i] = wanted[i];
            const velocity = LeftHanded.Scalar.Clamp(rate * DEG + JOINT_GAIN * (command[i] - angles[i]) * DEG,
                -JOINT_MAX_SPEED, JOINT_MAX_SPEED);
            Articulation.setVelocity(joint.record, velocity);
        });
    }
    updatePlate(dt);
    const offset = state.position.map(function (value, k) { return value - target.position[k]; });
    control1 = {
        state: state, wrench: wrench, offset: offset, push: force,
        distance: Math.hypot(offset[0], offset[1], offset[2]),
        speed: Math.hypot(state.velocity[0], state.velocity[1], state.velocity[2]),
        rate: Math.max.apply(null, rates.map(Math.abs)),
        gravity: result ? result.gravity : ArmDynamics.gravity(angles),
        saturated: Boolean(result && result.saturated)
    };
    stats.fastest = Math.max(stats.fastest, control1.speed);
    if (result) {
        stats.torqueShare = Math.max(stats.torqueShare, Math.max.apply(null, result.torques.map(function (torque, i) {
            return Math.abs(torque) / TORQUE_LIMITS[i];
        })));
        stats.saturated += result.saturated ? 1 : 0;
    }
    if (stats.watch) {
        stats.watch.least = Math.min(stats.watch.least, plate.force);
        stats.watch.most = Math.max(stats.watch.most, plate.force);
        stats.watch.sum += plate.force;
        stats.watch.count++;
        stats.watch.drag = Math.max(stats.watch.drag, Math.hypot(offset[0], offset[2]));
    }
    if (autoDemo && task.done) {
        demoWait += dt;
        if (demoWait > DEMO_PAUSE_SECONDS && !resetPending) {
            // The next stage needs a new world, which cannot be made in the
            // middle of a step.
            resetPending = true;
            setTimeout(nextStage, 0);
        }
    }
    physicsTicks++;
}

function nextStage() {
    if (!resetPending) {
        return;
    }
    const index = SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    scenario = SCENARIOS[(index + 1) % SCENARIOS.length].key;
    resetSimulation(true);
}

// A sign that turns to the camera, for a number in the scene.
function createSign(layer) {
    const element = document.createElement('canvas');
    element.width = 256;
    element.height = 112;
    const texture = new THREE.CanvasTexture(element);
    texture.colorSpace = THREE.SRGBColorSpace;
    const mesh = new THREE.Mesh(new THREE.PlaneGeometry(0.4, 0.175), new THREE.MeshBasicMaterial({ map: texture }));
    layer.add(mesh);
    return { mesh: mesh, texture: texture, context: element.getContext('2d'), written: '' };
}

// Writes a sign: a small line that says what the number is, and the number.
function writeSign(sign, caption, value, colour) {
    const written = caption + '|' + value + '|' + colour;
    if (sign.written === written) {
        return;
    }
    sign.written = written;
    const context = sign.context;
    context.fillStyle = '#ffffff';
    context.fillRect(0, 0, 256, 112);
    context.fillStyle = colour;
    context.fillRect(0, 0, 14, 112);
    context.fillStyle = '#44546a';
    context.textBaseline = 'middle';
    context.font = '26px system-ui, sans-serif';
    context.fillText(caption, 30, 24);
    context.fillStyle = '#191919';
    context.font = 'bold 58px system-ui, sans-serif';
    context.fillText(value, 30, 74);
    sign.texture.needsUpdate = true;
}

// The points of a coil spring from one point to another, in the left-handed
// frame. Its ends run out on the line between the two points.
function coilPoints(from, to) {
    const along = to.subtract(from);
    const length = along.length();
    if (length > 1e-9) {
        along.scaleInPlace(1 / length);
    } else {
        along.copyFrom(LeftHanded.Axis.Y);
    }
    const side = along.cross(Math.abs(along.y) > 0.9 ? LeftHanded.Axis.X : LeftHanded.Axis.Y).normalize();
    const other = along.cross(side);
    const points = [];
    for (let i = 0; i <= COIL.points; i++) {
        const share = i / COIL.points;
        const radius = COIL.radius * Math.min(1, share / 0.08, (1 - share) / 0.08);
        const angle = share * COIL.turns * 2 * Math.PI;
        points.push(from.add(along.scale(length * share)).add(side.scale(radius * Math.cos(angle)))
            .add(other.scale(radius * Math.sin(angle))));
    }
    return points;
}

// The tube of a coil through left-handed points, drawn in the mirrored scene.
function coilGeometry(points) {
    const curve = new THREE.CatmullRomCurve3(points.map(pointFromLeftHanded));
    return new THREE.TubeGeometry(curve, COIL.points, COIL.wire, 8, false);
}

// What is drawn to show the spring and the forces. None of it is a body of
// PhysX. The tool point is inside the hand, so the spring, the target and the
// push are drawn over the arm, and the tool point and the signs over those.
function createDisplay() {
    const result = {};
    const rose = unlit('#e11d48');
    const blue = unlit('#1d4ed8');
    result.target = new THREE.Mesh(new THREE.SphereGeometry(0.023, 16, 12), rose);
    layers[0].add(result.target);
    result.tool = new THREE.Mesh(new THREE.SphereGeometry(0.017, 16, 12), unlit('#111827'));
    layers[1].add(result.tool);
    // The spring between the tool point and its target.
    result.spring = new THREE.Mesh(coilGeometry(coilPoints(LeftHanded.Vector3.Zero(), new LeftHanded.Vector3(0, 0.1, 0))), rose);
    result.spring.frustumCulled = false;
    layers[0].add(result.spring);
    // The arrow of a push: it starts on the tool point and points along +Y of
    // its node, away from the spring that holds against it.
    const node = new THREE.Group();
    const head = new THREE.Mesh(new THREE.ConeGeometry(0.045, ARROW.head, 24), blue);
    node.add(head);
    const shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.0175, 0.0175, 1, 16), blue);
    node.add(shaft);
    layers[0].add(node);
    result.push = { node: node, shaft: shaft, head: head };
    result.pushSign = createSign(layers[1]);
    // What the plate weighs: a bar on a post beside the plate.
    const top = P.plate.center[1] + P.plate.size[1] / 2;
    const at = pointFromLeftHanded(new LeftHanded.Vector3(GAUGE.x, top, GAUGE.z));
    const postMaterial = material('#5f6b7a');
    const post = new THREE.Mesh(new THREE.BoxGeometry(GAUGE.width * 0.4, top, GAUGE.width * 0.4), postMaterial);
    post.position.set(at.x, top / 2, at.z);
    root.add(post);
    const foot = new THREE.Mesh(new THREE.BoxGeometry(GAUGE.width * 1.6, 0.012, GAUGE.width * 1.6), postMaterial);
    foot.position.set(at.x, top - 0.006, at.z);
    root.add(foot);
    result.barLow = unlit('#f59e0b');
    result.barHigh = unlit('#dc2626');
    result.bar = new THREE.Mesh(new THREE.BoxGeometry(GAUGE.width, 1, GAUGE.width), result.barLow);
    result.bar.position.copy(at);
    root.add(result.bar);
    result.barBase = top;
    result.plateSign = createSign(layers[1]);
    result.plateSign.mesh.position.copy(at);
    return result;
}

// The spring, the push and what the plate weighs, as they are now. `tool` is
// in the left-handed frame.
function updateDisplay(tool) {
    const goal = toVector(target.position);
    display.target.position.copy(pointFromLeftHanded(goal));
    display.tool.position.copy(pointFromLeftHanded(tool));
    // In position control there is no spring to draw.
    const stretched = mode === 'impedance' && gains.stiffness > 0 && LeftHanded.Vector3.Distance(tool, goal) > COIL.least;
    display.spring.visible = stretched;
    if (stretched) {
        display.spring.geometry.dispose();
        display.spring.geometry = coilGeometry(coilPoints(tool, goal));
    }
    const force = control1 ? control1.push : [0, 0, 0];
    const size = Math.hypot(force[0], force[1], force[2]);
    display.push.node.visible = size > 1e-9;
    display.pushSign.mesh.visible = size > 1e-9;
    if (size > 1e-9) {
        const direction = toVector(force).scale(1 / size);
        const length = Math.max(ARROW.least, size * ARROW.scale);
        display.push.node.position.copy(pointFromLeftHanded(tool));
        display.push.node.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), pointFromLeftHanded(direction));
        display.push.shaft.scale.y = length - ARROW.head;
        display.push.shaft.position.y = (length - ARROW.head) / 2;
        display.push.head.position.y = length - ARROW.head / 2;
        display.pushSign.mesh.position.copy(pointFromLeftHanded(tool.add(direction.scale(length + 0.16))));
        writeSign(display.pushSign, 'push', size.toFixed(0) + ' N', '#1d4ed8');
    }
    const weight = Math.max(0, plate.force);
    const height = Math.max(GAUGE.least, weight * GAUGE.scale);
    display.bar.scale.y = height;
    display.bar.position.y = display.barBase + height / 2;
    display.bar.material = weight > GAUGE.high ? display.barHigh : display.barLow;
    display.plateSign.mesh.position.y = display.barBase + height + 0.13;
    writeSign(display.plateSign, 'on the plate', weight.toFixed(weight < 99.95 ? 1 : 0) + ' N', weight > GAUGE.high ? '#dc2626' : '#f59e0b');
}

function updateReadouts() {
    const tool = physicalTool();
    updateDisplay(tool);
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    // A number with one digit after the point, and no "-0.0".
    const fixed = function (value) {
        return (Math.abs(value) < 0.05 ? 0 : value).toFixed(1);
    };
    text('demo-stage', autoDemo ? scenarioSettings().label : 'Auto Demo is off: move the sliders, or run the program of a scenario.');
    text('program-step', task.step ? (task.index + 1) + ' / ' + task.program.length + ': ' + task.step.label
        : task.state === 'DONE' ? 'done' : task.state === 'FAILED' ? 'failed' : '--');
    text('result', task.state === 'FAILED' ? 'FAILED: ' + task.failure
        : task.state === 'DONE' ? 'Done in ' + task.seconds.toFixed(1) + ' s' : task.busy ? 'running' : '--');
    text('counts', runs.done + ' / ' + runs.failed);
    text('mode', mode === 'impedance' ? 'impedance: torques' : 'position: velocity motors');
    text('gains', mode === 'impedance'
        ? gains.stiffness.toFixed(0) + ' N/m, ' + gains.damping.map(function (value) {
            return value.toFixed(0);
        }).join(' / ') + ' N s/m' : '--');
    if (control1) {
        const offset = control1.offset;
        text('offset', (control1.distance * 1000).toFixed(1) + ' mm (' + offset.map(function (value) {
            return fixed(value * 1000);
        }).join(' / ') + ')');
        text('spring-force', mode === 'impedance'
            ? Math.hypot(control1.wrench[0], control1.wrench[1], control1.wrench[2]).toFixed(1) + ' N' : '--');
        text('push-force', control1.push.map(function (value) { return value.toFixed(0); }).join(' / ') + ' N');
        text('gravity', control1.gravity.map(fixed).join(' / ') + ' N m');
        text('torques', mode === 'impedance'
            ? arm.joints.map(function (joint) { return fixed(joint.torque); }).join(' / ') + ' N m' +
                (control1.saturated ? ' (at a limit)' : '') : '--');
    }
    text('plate-force', fixed(plate.force) + ' N');
    // The same in large, over the picture.
    const index = SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    text('hud-stage', autoDemo ? 'Stage ' + (index + 1) + ' of ' + SCENARIOS.length + ': ' + scenarioSettings().name
        : task.busy ? scenarioSettings().name : 'Your settings');
    text('hud-say', task.state === 'FAILED' ? 'Failed: ' + task.failure + '.'
        : autoDemo || task.busy ? scenarioSettings().say : 'Push the tool with the sliders, or lower the target onto the plate.');
    text('hud-offset', control1 ? (control1.distance * 1000).toFixed(0) + ' mm' : '--');
    text('hud-force', fixed(Math.max(0, plate.force)) + ' N');
    text('time', (physicsTicks * TIME_STEP).toFixed(1) + ' s');
    document.getElementById('run').disabled = autoDemo || task.busy;
    for (const id of ['stiffness', 'ratio', 'push-x', 'push-y', 'push-z', 'height']) {
        document.getElementById(id).disabled = autoDemo || task.busy;
    }
}

function draw() {
    for (const body of arm.bodies) {
        syncObject(body.link.actor, body.mesh);
    }
    syncObject(plate.body.actor, plate.mesh);
    viewer.update();
    updateReadouts();
    for (const sign of [display.pushSign, display.plateSign]) {
        sign.mesh.quaternion.copy(stage.camera.quaternion);
    }
    stage.render();
    // The layers over the scene, each over the one before, as the rendering
    // groups of the Babylon.js sample.
    const renderer = stage.renderer;
    renderer.autoClear = false;
    for (const scene of overlays) {
        renderer.clearDepth();
        renderer.render(scene, stage.camera);
    }
    renderer.autoClear = true;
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

function setDemo(enabled) {
    autoDemo = enabled;
    demoWait = 0;
    resetPending = false;
    document.getElementById('demo').checked = enabled;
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
    draw();
}

function shapeBodies() {
    return arm.bodies.map(function (body) { return body.link; }).concat(fixtures);
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const body of shapeBodies()) {
        if (visible) {
            viewer.show(body);
        } else {
            viewer.hide(body);
        }
    }
}

// A new world. The Auto Demo keeps its count of programs from stage to stage.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
    }
    viewer.dispose();
    world.release();
    stage.scene.remove(root);
    disposeObject(root);
    // The bar has one of its two materials.
    display.barLow.dispose();
    display.barHigh.dispose();
    overlays.forEach(function (scene, index) {
        scene.remove(layers[index]);
        disposeObject(layers[index]);
    });
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
    createWorld();
    syncControls();
}

function syncSliders() {
    const set = function (id, value, label) {
        document.getElementById(id).value = value;
        document.getElementById(id + '-value').textContent = label;
    };
    set('stiffness', gains.stiffness, gains.stiffness.toFixed(0) + ' N/m');
    set('ratio', ratio, ratio.toFixed(2));
    set('push-x', manual.push[0], manual.push[0].toFixed(0) + ' N');
    set('push-y', manual.push[1], manual.push[1].toFixed(0) + ' N');
    set('push-z', manual.push[2], manual.push[2].toFixed(0) + ' N');
    set('height', manual.height * 1000, (manual.height * 1000).toFixed(0) + ' mm');
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('shapes').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    syncSliders();
    setDemo(autoDemo);
    setPhysicsShapes(true);
    draw();
}

function setupControls() {
    const select = document.getElementById('scenario');
    for (const entry of SCENARIOS) {
        const option = document.createElement('option');
        option.value = entry.key;
        option.textContent = entry.name;
        select.appendChild(option);
    }
    select.addEventListener('change', function (event) {
        scenario = event.target.value;
        resetSimulation();
    });
    document.getElementById('run').addEventListener('click', function () {
        if (task.state !== 'IDLE') {
            resetSimulation();
        }
        runProgram();
    });
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
    });
    document.getElementById('stiffness').addEventListener('input', function (event) {
        setStiffness(Number(event.target.value));
        syncSliders();
    });
    document.getElementById('ratio').addEventListener('input', function (event) {
        setStiffness(gains.stiffness, Number(event.target.value));
        syncSliders();
    });
    ['push-x', 'push-y', 'push-z'].forEach(function (id, k) {
        document.getElementById(id).addEventListener('input', function (event) {
            manual.push[k] = Number(event.target.value);
            syncSliders();
        });
    });
    document.getElementById('height').addEventListener('input', function (event) {
        manual.height = Number(event.target.value) / 1000;
        syncSliders();
    });
    document.getElementById('shapes').addEventListener('change', function (event) {
        setPhysicsShapes(event.target.checked);
    });
    document.getElementById('pause').addEventListener('click', function () {
        setPaused(!paused);
    });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', function () {
        autoDemo = true;
        resetSimulation();
    });
    syncControls();
}

// The state and functions that tests/threejs-physx/impedance_control.js uses.
// Positions, forces and joint axes are in the left-handed frame of the
// Babylon.js sample unless they belong to three.js objects.
window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    ARROW: ARROW,
    COIL: COIL,
    GAUGE: GAUGE,
    SCENARIOS: SCENARIOS,
    TORQUE_LIMITS: TORQUE_LIMITS,
    TOO_STIFF: TOO_STIFF,
    SOLVER_ITERATIONS: SOLVER_ITERATIONS,
    P: P,
    THREE: THREE,
    get PhysX() { return PhysX; },
    get world() { return world; },
    get stage() { return stage; },
    get overlays() { return overlays; },
    get viewer() { return viewer; },
    get arm() { return arm; },
    get plate() { return plate; },
    get task() { return task; },
    get stats() { return stats; },
    set stats(value) { stats = value; },
    get control1() { return control1; },
    get gains() { return gains; },
    get manual() { return manual; },
    get target() { return target; },
    get mode() { return mode; },
    get ratio() { return ratio; },
    get runs() { return runs; },
    get physicsTicks() { return physicsTicks; },
    get paused() { return paused; },
    get shapesVisible() { return shapesVisible; },
    get autoDemo() { return autoDemo; },
    get resetPending() { return resetPending; },
    get display() { return display; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    toVector: toVector,
    rotate: rotate,
    pointFromLeftHanded: pointFromLeftHanded,
    pointToLeftHanded: pointToLeftHanded,
    bodyPose: bodyPose,
    applyForce: applyForce,
    setDemo: setDemo,
    resetSimulation: resetSimulation,
    setPhysicsShapes: setPhysicsShapes,
    runProgram: runProgram,
    freshStats: freshStats,
    measuredAngles: measuredAngles,
    physicalTool: physicalTool,
    jointAxis: jointAxis,
    addJointTorque: addJointTorque,
    setStiffness: setStiffness,
    updateReadouts: updateReadouts,
    coilPoints: coilPoints,
    setPaused: setPaused,
    stepOnce: stepOnce,
    nextStage: nextStage,
    scenarioSettings: scenarioSettings,
    startLoop: startLoop,
    stopLoop: stopLoop,
    advanceFrame: function (milliseconds) { world.advance(milliseconds); },
    draw: draw,
    counts: function () {
        const memory = stage.renderer.info.memory;
        return { shapes: shapeCount(), bodies: world.bodies.length,
            objects: objectCount(stage.scene) + overlays.reduce(function (sum, scene) { return sum + objectCount(scene); }, 0),
            wireframes: viewer.entries.size, geometries: memory.geometries, textures: memory.textures };
    }
};

async function init() {
    // The camera of the Babylon.js sample: alpha -1.3, beta 1.22, radius 3
    // around (-1.0, 0.95, 0), mirrored.
    stage = createStage(canvas, { alpha: -1.3, beta: 1.22, radius: 3.0,
        target: pointFromLeftHanded(new LeftHanded.Vector3(-1.0, 0.95, 0)), minDistance: 2, maxDistance: 16 });
    // The floor and the grid in the colours of the Babylon.js sample.
    for (const child of stage.scene.children) {
        if (child.isMesh && child.receiveShadow) {
            child.material.color.set('#8c96a3');
        } else if (child.isLineSegments) {
            child.material.color.set('#a3b1c2');
        }
    }
    overlays = [new THREE.Scene(), new THREE.Scene()];
    PhysX = (await loadPhysX()).PhysX;
    scratch.torque = new PhysX.PxVec3(0, 0, 0);
    const gl = stage.renderer.getContext();
    document.getElementById('status').textContent = (gl instanceof WebGL2RenderingContext ? 'WebGL 2' : 'WebGL 1') +
        ' | PhysX ' + physxVersion() + ' | Physics: 960 Hz';
    createWorld();
    setupControls();
    document.getElementById('controls').disabled = false;
    startLoop();
}

init().catch(reportError);
