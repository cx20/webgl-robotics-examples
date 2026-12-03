import { THREE, DEG, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage, ShapeViewer,
    material, syncObject, disposeObject, objectCount, setMassProperties, bodyPose, applyForce,
    pointFromLeftHanded, rotationFromLeftHanded, axisFromLeftHanded, pointToLeftHanded } from '../physx-common.js';

// The controller, the observer and PhysX step 960 times a second, as in the
// Impedance Control sample: the arm is driven by joint torques.
const TIME_STEP = 1 / 960;
const JOINT_SPECS = ArmModel.joints;
const TORQUE_LIMITS = JOINT_SPECS.map(function (spec) { return spec.torque; });
const P = CollisionPrograms;
// The joint rates are smoothed with this time constant (s).
const RATE_FILTER = 0.004;
const OBSTACLE_GROUP = 64;
// The lines of the collision shapes are drawn at this share of their colour.
const SHAPE_ALPHA = 0.3;
// A pad counts as touched when its spring takes more than this (N).
const TOUCH_FORCE = 0.5;
// The link is named from the residuals of this long after a detection (s):
// the last joint whose residual went beyond `ISOLATION_SHARE` of its threshold.
const ISOLATION_SECONDS = 0.1;
const ISOLATION_SHARE = 0.5;
// On a retract the arm goes back to where it was wanted this long before the
// detection (s), in `RETRACT_SECONDS`.
const RETRACT_BACK = 0.4;
const RETRACT_SECONDS = 0.5;
// The arm shakes when a joint turns faster than this (rad/s).
const SHAKING = 20;
// The arrow of a push is this long for every newton (m), and never shorter
// than `least`; `head` is the length of its head.
const ARROW = { scale: 0.012, least: 0.18, head: 0.08 };
// The sign of a pad stands this far from the middle of its stand, toward
// the camera (m).
const SIGN_DISTANCE = 0.3;
const DEMO_START_SECONDS = 0.5;
const DEMO_PAUSE_SECONDS = 2.5;
// What a joint moves: the touch is on this link or on one beyond it.
const LINKS = ['rotating base', 'upper arm', 'forearm', 'wrist', 'wrist', 'hand'];
// The camera of a scenario: alpha, beta, radius and its target, as the
// ArcRotateCamera of the Babylon.js sample has them. The collisions are seen
// from in front of the arm, a little from above.
const CAMERAS = {
    side: [-1.25, 1.2, 4.6, -0.7, 1.0, 0],
    front: [2.3, 0.95, 4.6, -0.6, 0.95, 0.15]
};
const DEFAULTS = { thresholdScale: 1, gain: 40, sweepSeconds: P.sweep.seconds, coriolis: true };
const SCENARIOS = [
    { key: 'free', name: 'Free motion', program: P.free, pads: [], camera: CAMERAS.side,
        say: 'Fast moves with nothing in the way: the residuals stay under their thresholds.',
        label: 'Stage 1: free motion. The arm turns and reaches as fast as its program asks, with detection on. The observer knows the torques and the dynamics of the arm, so its residuals stay well under their thresholds.' },
    { key: 'push', name: 'A push', program: P.push, pads: [], camera: CAMERAS.side,
        say: 'A push on the forearm, then on the tool: the observer feels each one and finds the link.',
        label: 'Stage 2: a push. 40 N down on the forearm, then 30 N on the tool. The residuals are the torques of the push on the joints, and from them the observer works out the force: the red arrow beside the blue one.' },
    { key: 'hit-none', name: 'No reaction', program: function () { return P.hit('none', settings.sweepSeconds); }, pads: ['sweep'], camera: CAMERAS.front,
        say: 'The collision is detected, but the arm goes on: it presses on the post as hard as its motors can.',
        label: 'Stage 3: no reaction. The hand turns into a post on a spring. Detection reports the collision, but the arm keeps to its program and presses until the motor of joint 4 is at its limit and the wrist gives way.' },
    { key: 'hit-stop', name: 'Stop', program: function () { return P.hit('stop', settings.sweepSeconds); }, pads: ['sweep'], camera: CAMERAS.front,
        say: 'On detection the arm holds where it is.',
        label: 'Stage 4: stop. The same turn. When the residuals go beyond their thresholds the arm holds the pose that it has, and the force on the post stays small.' },
    { key: 'hit-retract', name: 'Retract', program: function () { return P.hit('retract', settings.sweepSeconds); }, pads: ['sweep'], camera: CAMERAS.front,
        say: 'On detection the arm goes back along its path and lets go of the post.',
        label: 'Stage 5: retract. The same turn. On detection the arm goes back to where it was 0.4 s before, and the post is free again.' },
    { key: 'which', name: 'Which link', program: P.which, pads: ['upper-arm', 'forearm', 'hand'], camera: CAMERAS.front,
        say: 'Three touches in the plane of the arm: the last joint that feels a touch names the link.',
        label: 'Stage 6: which link. The upper arm, the forearm and the hand each touch a pad. A force on a link turns only the joints before it, so the last joint whose residual rises names the link.' },
    { key: 'hit-float', name: 'Float', demo: false, program: function () { return P.hit('float', settings.sweepSeconds); }, pads: ['sweep'], camera: CAMERAS.front,
        say: 'On detection the arm only holds against gravity, and the post pushes it away.',
        label: 'Float: the same turn. On detection the arm keeps only the torques against gravity; it gives way, and the spring of the post pushes it back.' }
];
const DEMO_SCENARIOS = SCENARIOS.filter(function (entry) { return entry.demo !== false; });
// The link of the articulation that each body of the arm hangs from.
const PARENTS = {
    'rotating-base': 'base', 'upper-arm': 'rotating-base', forearm: 'upper-arm', 'wrist-yaw-link': 'forearm',
    'wrist-pitch-link': 'wrist-yaw-link', 'wrist-roll-link': 'wrist-pitch-link', 'tool-flange': 'wrist-roll-link',
    'gripper-palm': 'tool-flange', 'finger-left': 'gripper-palm', 'finger-right': 'gripper-palm'
};
// Position and velocity iterations of the solver for the arm and the pads, as
// in the Impedance Control sample.
const SOLVER_ITERATIONS = [8, 2];

const canvas = document.getElementById('c');
let PhysX = null;
let stage;
// What is drawn over the scene: the arrows over the arm, and the signs over
// those.
let overlays;
let world;
let root;
let layers;
let viewer;
let arm;
let pads;
let task;
let scenario = 'free';
let autoDemo = true;
let paused = false;
let shapesVisible = true;
let physicsTicks = 0;
let demoWait = 0;
let resetPending = false;
// Programs of the Auto Demo that ended well and badly, since the last Reset.
let runs = { done: 0, failed: 0 };
let settings = Object.assign({}, DEFAULTS);
let observer;
let mode;
let wanted;
let move;
let history;
let push;
let watch;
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

// The moments of inertia of a box of `mass` (kg m^2).
function boxInertia(size, mass) {
    const x = size[0] * size[0];
    const y = size[1] * size[1];
    const z = size[2] * size[2];
    return new THREE.Vector3((y + z) / 12, (x + z) / 12, (x + y) / 12).multiplyScalar(mass);
}

// The arm at the joint angles `angles`: an articulation of PhysX with a link
// for every body of the arm model, as in the Impedance Control sample. The
// links have no damping of their own and the joints no friction, and the
// velocity drives of the joints are switched off: the joints take the
// torques of the controller.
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
            // The moments of inertia of the box or the cylinder, which the
            // model of the controller and the observer (ArmDynamics) has too.
            const inertia = body.round
                ? new THREE.Vector3((3 * x / 4 + y) / 12, x / 8, (3 * x / 4 + y) / 12).multiplyScalar(body.mass)
                : boxInertia(size, body.mass);
            setMassProperties(link, body.mass, inertia);
        }
        const geometry = body.round
            ? new THREE.CylinderGeometry(size[0] / 2, size[0] / 2, size[1], 48)
            : new THREE.BoxGeometry(size[0], size[1], size[2]);
        const mesh = new THREE.Mesh(geometry, material(body.color));
        mesh.castShadow = true;
        mesh.position.copy(position);
        mesh.quaternion.copy(rotation);
        root.add(mesh);
        bodies.push({ name: body.name, frame: body.frame, group: body.group, mesh: mesh, link: link, original: mesh.material });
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
        // No drive: the joint takes only the torques of the controller.
        record.drive.damping = 0;
        record.envelope.maxEffort = 0;
        record.drive.envelope = record.envelope;
        record.joint.setDriveParams(record.axis, record.drive);
        return { spec: spec, record: record, parent: parent, child: child, torque: 0 };
    });
    for (const name of ['tool-flange', 'gripper-palm', 'finger-left', 'finger-right']) {
        articulation.fixed(byName(name).link);
    }
    articulation.finish();
    return { articulation: articulation, bodies: bodies, joints: joints, tool: byName('tool-flange'), torques: [0, 0, 0, 0, 0, 0] };
}

function padSpec(key) {
    if (key === 'sweep') {
        return P.sweepPost(P.sweep.post);
    }
    if (key === 'upper-arm') {
        return P.upperArmPad(-60);
    }
    return key === 'forearm' ? P.forearmPad(0) : P.handPad(60);
}

// A pad that the arm can run into. It is a body that slides along its axis
// on a D6 joint of PhysX to a fixed stand. A spring holds it in place: a
// force of stiffness * how far it is pushed, less a damping, which control()
// puts on the body in every step. What the spring takes is the force on the
// pad. A pad that slides up and down is also held against its weight.
function createPad(spec) {
    const turn = rotationFromLeftHanded(spec.yaw === undefined ? LeftHanded.Quaternion.Identity()
        : LeftHanded.Quaternion.RotationAxis(LeftHanded.Axis.Y, Math.PI + spec.yaw * DEG));
    const mesh = function (center, size, hex) {
        const result = new THREE.Mesh(new THREE.BoxGeometry(size[0], size[1], size[2]), material(hex));
        result.position.copy(center);
        result.quaternion.copy(turn);
        result.castShadow = true;
        root.add(result);
        return result;
    };
    const standCenter = pointFromLeftHanded(toVector(spec.stand.center));
    const stand = world.addStatic(spec.name + '-stand', standCenter, turn,
        [{ type: 'box', size: spec.stand.size.slice(), friction: 0.5, group: OBSTACLE_GROUP, mask: 0x3f }]);
    mesh(standCenter, spec.stand.size, '#5f6b7a');
    const center = pointFromLeftHanded(toVector(spec.center));
    const body = world.addDynamic(spec.name, center, turn, P.spring.mass,
        [{ type: 'box', size: spec.size.slice(), friction: 0.4, group: OBSTACLE_GROUP, mask: 0x3f }], [0, 0]);
    setMassProperties(body, P.spring.mass, boxInertia(spec.size, P.spring.mass));
    body.actor.setSolverIterationCounts(SOLVER_ITERATIONS[0], SOLVER_ITERATIONS[1]);
    const padMesh = mesh(center, spec.size, '#e0a526');
    // A direction mirrors as a point does.
    const axis = pointFromLeftHanded(toVector(spec.axis)).normalize();
    // The slide: X of the frame of the joint along the axis of the pad.
    const frame = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(1, 0, 0), axis);
    const slide = world.addD6Joint(stand, body, center, frame, ['eX']);
    slide.setMotion(PhysX.PxD6AxisEnum.eX, PhysX.PxD6MotionEnum.eLIMITED);
    const spring = new PhysX.PxSpring(0, 0);
    const limit = new PhysX.PxJointLinearLimitPair(-P.spring.travel, P.spring.travel, spring);
    slide.setLinearLimit(PhysX.PxD6AxisEnum.eX, limit);
    PhysX.destroy(limit);
    PhysX.destroy(spring);
    return {
        spec: spec, name: spec.name, link: spec.link, body: body, mesh: padMesh, stand: stand, slide: slide,
        axis: axis, rest: center, shift: 0, force: 0, peak: 0, touched: null
    };
}

function freshStats() {
    return { marks: {}, events: [], peakShare: [0, 0, 0, 0, 0, 0], fastest: 0, saturated: 0 };
}

// The camera of a scenario, as the ArcRotateCamera of the Babylon.js sample
// places it, mirrored.
function setView(view) {
    const target = pointFromLeftHanded(new LeftHanded.Vector3(view[3], view[4], view[5]));
    stage.camera.position.set(
        target.x + view[2] * Math.cos(view[0]) * Math.sin(view[1]),
        target.y + view[2] * Math.cos(view[1]),
        target.z - view[2] * Math.sin(view[0]) * Math.sin(view[1]));
    stage.controls.target.copy(target);
    stage.controls.update();
}

function createWorld() {
    // The world has the gravity of the arm model, and every body takes it
    // once. PhysX does not slow slow bodies in joints, so the weak gravity of
    // the Babylon.js sample is not needed (see the Impedance Control sample).
    world = new PhysicsWorld(-ArmDynamics.G, TIME_STEP);
    root = new THREE.Group();
    stage.scene.add(root);
    layers = overlays.map(function (scene) {
        const group = new THREE.Group();
        scene.add(group);
        return group;
    });
    setView(scenarioSettings().camera);
    world.addStatic('floor', new THREE.Vector3(0, -0.05, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [10, 0.10, 10], friction: 0.8, group: OBSTACLE_GROUP, mask: 0x3f }]);

    mode = 'servo';
    wanted = { angles: P.home.slice(), rates: [0, 0, 0, 0, 0, 0], accelerations: [0, 0, 0, 0, 0, 0] };
    move = null;
    history = [];
    push = null;
    watch = null;
    control1 = null;
    stats = freshStats();
    observer = CollisionObserver.create(P.gain.map(function () { return settings.gain; }), settings.coriolis);
    arm = createArm(P.home);
    pads = scenarioSettings().pads.map(function (key) { return createPad(padSpec(key)); });

    display = createDisplay();

    task = new CollisionTask({ begin: beginStep, finish: finishStep, trouble: stepTrouble, mark: markStep, ended: programEnded });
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

// What the controller and the observer read of the joints, as encoders give
// it: the angles, and the rates (rad/s) as the change of the angles from step
// to step, behind a low-pass filter of 4 ms, as in the Babylon.js sample. The
// joint positions of the articulation are exact, so the change from step to
// step is the joint velocity of PhysX.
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

// A point of a body, given in the frame of the body as the Babylon.js sample
// has it, in the left-handed frame.
function bodyPoint(body, at) {
    const pose = bodyPose(body.link);
    return pointToLeftHanded(pointFromLeftHanded(at).applyQuaternion(pose.rotation).add(pose.position));
}

// The tool point that PhysX has, in the left-handed frame.
function physicalTool() {
    return bodyPoint(arm.tool, new LeftHanded.Vector3(0, 0.08, 0));
}

function armBody(name) {
    return arm.bodies.find(function (body) { return body.name === name; });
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

function thresholds() {
    return P.thresholds.map(function (value) { return value * settings.thresholdScale; });
}

// The arm holds where it is now.
function holdHere(angles) {
    wanted = { angles: angles.slice(), rates: [0, 0, 0, 0, 0, 0], accelerations: [0, 0, 0, 0, 0, 0] };
    move = null;
}

// The task asks for a step to be started.
function beginStep(step) {
    if (step.op === 'watch') {
        watch = { reaction: step.reaction, armed: true, event: null };
    } else if (step.op === 'release') {
        mode = 'servo';
        holdHere(measuredAngles());
        watch = null;
    } else if (step.op === 'move') {
        if (!(watch && watch.event && watch.reaction !== 'none')) {
            move = { from: wanted.angles.slice(), to: step.to.slice(), seconds: step.seconds, elapsed: 0, hit: Boolean(step.hit) };
        }
    } else if (step.op === 'push') {
        const body = armBody(step.body);
        push = { body: body, at: toVector(step.at), force: toVector(step.force) };
    }
}

function finishStep(step) {
    if (step.op === 'push') {
        push = null;
    }
}

function stepTrouble() {
    return control1 && control1.rate > SHAKING ? 'The arm shakes' : '';
}

// What is measured at a mark of the program.
function markStep(step) {
    const c = control1;
    stats.marks[step.name] = {
        seconds: task.seconds,
        residual: observer.residual.slice(),
        shares: CollisionObserver.shares(observer.residual, thresholds()),
        torques: arm.torques.slice(),
        angles: arm.angles.slice(),
        estimate: c && c.estimate ? c.estimate.slice() : null,
        push: c && c.push ? c.push.slice() : null,
        pads: pads.map(function (pad) { return { name: pad.name, force: pad.force, peak: pad.peak, shift: pad.shift }; }),
        event: watch && watch.event ? Object.assign({}, watch.event) : null
    };
}

function programEnded(state) {
    push = null;
    if (autoDemo) {
        runs[state === 'DONE' ? 'done' : 'failed']++;
    }
}

function runProgram() {
    stats = freshStats();
    task.run(scenarioSettings().program());
}

function smootherstep(x) {
    return x * x * x * (x * (6 * x - 15) + 10);
}

// The wanted angles, rates and accelerations on a move: a smooth start and
// stop, the same share of the way for every joint.
function followMove(dt) {
    move.elapsed = Math.min(move.seconds, move.elapsed + dt);
    const T = move.seconds;
    const x = move.elapsed / T;
    const s = smootherstep(x);
    const speed = x < 1 ? 30 * x * x * (x - 1) * (x - 1) / T : 0;
    const acceleration = x < 1 ? 60 * x * (2 * x * x - 3 * x + 1) / (T * T) : 0;
    wanted = {
        angles: move.from.map(function (value, i) { return value + (move.to[i] - value) * s; }),
        rates: move.from.map(function (value, i) { return (move.to[i] - value) * DEG * speed; }),
        accelerations: move.from.map(function (value, i) { return (move.to[i] - value) * DEG * acceleration; })
    };
    if (move.elapsed >= move.seconds) {
        move = null;
    }
}

// The springs of the pads, and the force on each.
function updatePads(dt) {
    for (const pad of pads) {
        const position = bodyPose(pad.body).position;
        const shift = position.clone().sub(pad.rest).dot(pad.axis);
        // The speed from where the pad was a step ago, as in the Babylon.js
        // sample.
        const speed = (shift - pad.shift) / dt;
        pad.shift = shift;
        const force = pad.axis.clone().multiplyScalar(-P.spring.stiffness * shift - P.spring.damping * speed);
        // A pad that slides up and down is held against its weight.
        force.y += P.spring.mass * ArmDynamics.G * Math.abs(pad.axis.y);
        applyForce(pad.body, force, position);
        pad.force = P.spring.stiffness * Math.abs(shift);
        pad.peak = Math.max(pad.peak, pad.force);
        if (pad.force > TOUCH_FORCE && pad.touched === null) {
            pad.touched = physicsTicks * TIME_STEP;
        }
    }
}

// A detection: the residuals are beyond their thresholds. What the arm does
// is the reaction of the program.
function detect(angles) {
    const now = physicsTicks * TIME_STEP;
    const touched = pads.filter(function (pad) { return pad.touched !== null; })
        .sort(function (a, b) { return b.touched - a.touched; })[0];
    const tool = control1 ? control1.speed : 0;
    watch.event = {
        time: now, pad: touched ? touched.name : null, touchTime: touched ? touched.touched : null,
        delay: touched ? now - touched.touched : null, residual: observer.residual.slice(),
        shares: CollisionObserver.shares(observer.residual, thresholds()), peaks: [0, 0, 0, 0, 0, 0],
        joint: -1, link: '', forceAtDetection: touched ? touched.force : 0, toolSpeed: tool, reaction: watch.reaction
    };
    stats.events.push(watch.event);
    if (watch.reaction === 'stop') {
        holdHere(angles);
    } else if (watch.reaction === 'float') {
        mode = 'float';
        move = null;
    } else if (watch.reaction === 'retract') {
        const back = history.find(function (entry) { return entry.time >= now - RETRACT_BACK; }) || history[0];
        move = { from: angles.slice(), to: back.angles.slice(), seconds: RETRACT_SECONDS, elapsed: 0, hit: false };
    }
}

// One step of the controller and the observer, before each step of PhysX.
function control(dt) {
    const joints = readJoints(dt);
    const angles = joints.angles;
    const rates = joints.rates;
    // The observer: the torques of the step before, and the joints now.
    CollisionObserver.update(observer, angles, rates, arm.torques, dt);
    // The springs of the pads read the same state as the observer, before a
    // detection. The Babylon.js sample does this after the detection, which
    // there costs nothing: its touches build up over a few steps. In PhysX the
    // contact is stiff, and the residuals and the spring of the post rise in
    // the same step; read after the detection, the touch would be missed. The
    // forces on the pads are the same either way, as they act in the next
    // step of PhysX.
    updatePads(dt);
    if (autoDemo && task.state === 'IDLE' && physicsTicks * TIME_STEP >= DEMO_START_SECONDS) {
        runProgram();
    }
    task.update(dt);
    const now = physicsTicks * TIME_STEP;
    const limits = thresholds();
    const shares = CollisionObserver.shares(observer.residual, limits);
    if (watch && watch.armed) {
        stats.peakShare = stats.peakShare.map(function (value, i) { return Math.max(value, shares[i]); });
    }
    if (watch && watch.armed && !watch.event && CollisionObserver.detects(observer.residual, limits)) {
        detect(angles);
    }
    if (watch && watch.event && now - watch.event.time <= ISOLATION_SECONDS + 1e-9) {
        // The link: from the residuals just after the detection.
        watch.event.peaks = watch.event.peaks.map(function (value, i) { return Math.max(value, shares[i]); });
        watch.event.joint = CollisionObserver.lastJoint(watch.event.peaks, [1, 1, 1, 1, 1, 1], ISOLATION_SHARE);
        watch.event.link = watch.event.joint >= 0 ? LINKS[watch.event.joint] : '';
    }
    if (move) {
        followMove(dt);
    }
    history.push({ time: now, angles: wanted.angles.slice() });
    while (history.length > 2 && history[1].time < now - 1) {
        history.shift();
    }
    let point = null;
    let force = null;
    let estimate = null;
    if (push) {
        point = bodyPoint(push.body, push.at);
        // A force mirrors as a point does.
        applyForce(push.body.link, pointFromLeftHanded(push.force), pointFromLeftHanded(point));
        force = push.force.asArray();
        estimate = CollisionObserver.forceAt(angles, point.asArray(), push.body.frame, observer.residual);
    }
    const result = mode === 'float' ? CollisionObserver.float(angles, TORQUE_LIMITS)
        : CollisionObserver.control(angles, rates, wanted, P.servo.omega, P.servo.ratio, TORQUE_LIMITS);
    arm.joints.forEach(function (joint, i) { applyTorque(joint, result.torques[i]); });
    arm.torques = result.torques.slice();
    const toolAt = physicalTool();
    const speedOfTool = control1 ? LeftHanded.Vector3.Distance(toolAt, control1.toolAt) / dt : 0;
    control1 = {
        rates: rates, shares: shares, saturated: result.saturated, push: force, point: point, estimate: estimate,
        rate: Math.max.apply(null, rates.map(Math.abs)), toolAt: toolAt, speed: speedOfTool,
        error: angles.map(function (angle, i) { return wanted.angles[i] - angle; })
    };
    stats.fastest = Math.max(stats.fastest, control1.speed);
    stats.saturated += result.saturated ? 1 : 0;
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
    const index = DEMO_SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    scenario = DEMO_SCENARIOS[(index + 1) % DEMO_SCENARIOS.length].key;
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

// An arrow that starts on a point and points along +Y of its node, drawn over
// the arm, with its sign over the arrows.
function createArrow(hex) {
    const look = unlit(hex);
    const node = new THREE.Group();
    const head = new THREE.Mesh(new THREE.ConeGeometry(0.0375, ARROW.head, 24), look);
    const shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.015, 0.015, 1, 16), look);
    node.add(head);
    node.add(shaft);
    node.visible = false;
    layers[0].add(node);
    const sign = createSign(layers[1]);
    sign.mesh.visible = false;
    return { node: node, head: head, shaft: shaft, sign: sign, hex: hex };
}

// Shows an arrow for a force at a point, or hides it. `side` moves its sign;
// `aside` moves the arrow off the point, across its direction (m). The point,
// the force and `side` are in the left-handed frame.
function showArrow(arrow, point, force, caption, side, aside) {
    const size = force ? Math.hypot(force[0], force[1], force[2]) : 0;
    arrow.node.visible = size > 1e-6;
    arrow.sign.mesh.visible = size > 1e-6;
    if (size <= 1e-6) {
        return;
    }
    const direction = toVector(force).scale(1 / size);
    const length = Math.max(ARROW.least, size * ARROW.scale);
    const across = direction.cross(Math.abs(direction.y) > 0.9 ? LeftHanded.Axis.X : LeftHanded.Axis.Y).normalize();
    // The arrow ends on the point, as a push does.
    arrow.node.position.copy(pointFromLeftHanded(point.subtract(direction.scale(length)).add(across.scale(aside || 0))));
    arrow.node.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), pointFromLeftHanded(direction));
    arrow.shaft.scale.y = length - ARROW.head;
    arrow.shaft.position.y = (length - ARROW.head) / 2;
    arrow.head.position.y = length - ARROW.head / 2;
    arrow.sign.mesh.position.copy(pointFromLeftHanded(point.subtract(direction.scale(length + 0.12)).add(side)));
    writeSign(arrow.sign, caption, size.toFixed(0) + ' N', arrow.hex);
}

// What is drawn to show the forces and the link that was found. None of it
// is a body of PhysX.
function createDisplay() {
    const result = {};
    result.push = createArrow('#1d4ed8');
    result.estimate = createArrow('#dc2626');
    result.padSigns = pads.map(function () { return createSign(layers[1]); });
    result.alarm = unlit('#ef4444');
    result.highlighted = null;
    return result;
}

// The link that the observer found is drawn red until the reaction ends.
function highlight(joint) {
    if (display.highlighted === joint) {
        return;
    }
    display.highlighted = joint;
    for (const body of arm.bodies) {
        body.mesh.material = joint >= 0 && body.frame === joint ? display.alarm : body.original;
    }
}

function updateDisplay() {
    const c = control1;
    const zero = LeftHanded.Vector3.Zero();
    showArrow(display.push, c && c.point ? c.point : zero, c ? c.push : null, 'push', new LeftHanded.Vector3(0, 0.12, 0));
    // The force that the observer finds is drawn beside the push.
    showArrow(display.estimate, c && c.point ? c.point : zero, c ? c.estimate : null, 'found',
        new LeftHanded.Vector3(0, -0.12, 0), 0.07);
    const camera = pointToLeftHanded(stage.camera.position);
    pads.forEach(function (pad, i) {
        const sign = display.padSigns[i];
        // Beside the stand, on the side of the camera, where the arm does not cover it.
        const stand = toVector(pad.spec.stand.center);
        const toCamera = camera.subtract(stand);
        toCamera.y = 0;
        sign.mesh.position.copy(pointFromLeftHanded(stand.add(toCamera.normalize().scale(SIGN_DISTANCE))));
        writeSign(sign, 'on the ' + (pad.name === 'post' ? 'post' : 'pad'), pad.force.toFixed(pad.force < 99.5 ? 1 : 0) + ' N',
            pad.force > 50 ? '#dc2626' : '#e0a526');
    });
    highlight(watch && watch.event && watch.event.joint >= 0 ? watch.event.joint : -1);
}

function updateReadouts() {
    updateDisplay();
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    const fixed = function (value, digits) {
        return (Math.abs(value) < 0.5 * Math.pow(10, -(digits || 1)) ? 0 : value).toFixed(digits || 1);
    };
    const event = watch && watch.event ? watch.event : stats.events[stats.events.length - 1];
    text('demo-stage', autoDemo ? scenarioSettings().label : 'Auto Demo is off: change the settings, or run the program of a scenario.');
    text('program-step', task.step ? (task.index + 1) + ' / ' + task.program.length + ': ' + task.step.label
        : task.state === 'DONE' ? 'done' : task.state === 'FAILED' ? 'failed' : '--');
    text('result', task.state === 'FAILED' ? 'FAILED: ' + task.failure
        : task.state === 'DONE' ? 'Done in ' + task.seconds.toFixed(1) + ' s' : task.busy ? 'running' : '--');
    text('counts', runs.done + ' / ' + runs.failed);
    text('reaction', watch ? watch.reaction + (watch.event ? ' (fired)' : ' (armed)') : 'off');
    text('residual', observer.residual.map(function (value) { return fixed(value); }).join(' / ') + ' N m');
    text('thresholds', thresholds().map(function (value) { return fixed(value); }).join(' / ') + ' N m');
    const shares = control1 ? control1.shares : [0, 0, 0, 0, 0, 0];
    const most = Math.max.apply(null, shares);
    text('share', (most * 100).toFixed(0) + '% (J' + (shares.indexOf(most) + 1) + ')');
    text('event', event ? (event.time.toFixed(2) + ' s' + (event.delay !== null ? ', ' + (event.delay * 1000).toFixed(0) + ' ms after the touch' : ', no touch')) : '--');
    text('link', event && event.link ? event.link + ' (J' + (event.joint + 1) + ')' : '--');
    text('torques', arm.torques.map(function (value) { return fixed(value); }).join(' / ') + ' N m' +
        (control1 && control1.saturated ? ' (at a limit)' : ''));
    const padText = pads.map(function (pad) { return pad.force.toFixed(1) + ' N (peak ' + pad.peak.toFixed(0) + ')'; }).join(', ');
    text('pad-force', padText || '--');
    text('push-force', control1 && control1.push ? control1.push.map(function (v) { return fixed(v, 0); }).join(' / ') + ' N' : '--');
    text('estimate', control1 && control1.estimate ? control1.estimate.map(function (v) { return fixed(v); }).join(' / ') + ' N' : '--');
    const index = DEMO_SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    text('hud-stage', autoDemo ? 'Stage ' + (index + 1) + ' of ' + DEMO_SCENARIOS.length + ': ' + scenarioSettings().name
        : task.busy ? scenarioSettings().name : 'Your settings');
    text('hud-say', task.state === 'FAILED' ? 'Failed: ' + task.failure + '.'
        : autoDemo || task.busy ? scenarioSettings().say : 'Choose a scenario and run its program.');
    text('hud-share', (most * 100).toFixed(0) + '%');
    text('hud-event', event ? (event.link ? event.link : 'collision') + (event.delay !== null ? ', ' + (event.delay * 1000).toFixed(0) + ' ms' : '') : 'none');
    const strongest = pads.reduce(function (best, pad) { return Math.max(best, pad.force); }, 0);
    text('hud-force', pads.length ? strongest.toFixed(strongest < 99.5 ? 1 : 0) + ' N' : '--');
    text('time', (physicsTicks * TIME_STEP).toFixed(1) + ' s');
    document.getElementById('run').disabled = autoDemo || task.busy;
    for (const id of ['threshold', 'gain', 'sweep', 'coriolis']) {
        document.getElementById(id).disabled = autoDemo || task.busy;
    }
}

function draw() {
    for (const body of arm.bodies) {
        syncObject(body.link.actor, body.mesh);
    }
    for (const pad of pads) {
        syncObject(pad.body.actor, pad.mesh);
    }
    viewer.update();
    updateReadouts();
    for (const sign of [display.push.sign, display.estimate.sign].concat(display.padSigns)) {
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

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const body of world.bodies) {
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
    // The arm gets its own materials back from a link that is drawn red.
    highlight(-1);
    const old = { world: world, root: root, layers: layers, viewer: viewer, alarm: display.alarm };
    stage.scene.remove(root);
    overlays.forEach(function (scene, index) { scene.remove(layers[index]); });
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
    createWorld();
    syncControls();
    // The old world goes after the new one has been drawn: its materials
    // keep the shader programs of three.js, which the new ones share, so they
    // are not compiled again.
    old.viewer.dispose();
    old.world.release();
    old.alarm.dispose();
    disposeObject(old.root);
    old.layers.forEach(disposeObject);
}

function syncSliders() {
    const set = function (id, value, label) {
        document.getElementById(id).value = value;
        document.getElementById(id + '-value').textContent = label;
    };
    set('threshold', settings.thresholdScale, settings.thresholdScale.toFixed(2) + ' x');
    set('gain', settings.gain, settings.gain.toFixed(0) + ' 1/s');
    set('sweep', settings.sweepSeconds, settings.sweepSeconds.toFixed(1) + ' s');
    document.getElementById('coriolis').checked = settings.coriolis;
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('shapes').checked = shapesVisible;
    document.getElementById('pause').textContent = 'Pause';
    syncSliders();
    setDemo(autoDemo);
    setPhysicsShapes(shapesVisible);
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
    // The observer and the program take the settings when the world is made.
    document.getElementById('threshold').addEventListener('input', function (event) {
        settings.thresholdScale = Number(event.target.value);
        syncSliders();
    });
    document.getElementById('gain').addEventListener('input', function (event) {
        settings.gain = Number(event.target.value);
        observer.gain = observer.gain.map(function () { return settings.gain; });
        syncSliders();
    });
    document.getElementById('sweep').addEventListener('input', function (event) {
        settings.sweepSeconds = Number(event.target.value);
        syncSliders();
    });
    document.getElementById('coriolis').addEventListener('change', function (event) {
        settings.coriolis = event.target.checked;
        observer.coriolis = settings.coriolis;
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
        shapesVisible = true;
        settings = Object.assign({}, DEFAULTS);
        resetSimulation();
    });
    syncControls();
}

// The state and functions that tests/threejs-physx/collision_detection.js
// uses. Positions, forces and joint axes are in the left-handed frame of the
// Babylon.js sample unless they belong to three.js objects.
window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    ARROW: ARROW,
    SCENARIOS: SCENARIOS,
    DEMO_SCENARIOS: DEMO_SCENARIOS,
    DEFAULTS: DEFAULTS,
    TORQUE_LIMITS: TORQUE_LIMITS,
    SOLVER_ITERATIONS: SOLVER_ITERATIONS,
    P: P,
    THREE: THREE,
    get PhysX() { return PhysX; },
    get world() { return world; },
    get stage() { return stage; },
    get viewer() { return viewer; },
    get arm() { return arm; },
    get pads() { return pads; },
    get task() { return task; },
    get stats() { return stats; },
    get observer() { return observer; },
    get control1() { return control1; },
    get mode() { return mode; },
    get settings() { return settings; },
    set settings(value) { settings = value; },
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
    setDemo: setDemo,
    resetSimulation: resetSimulation,
    setPhysicsShapes: setPhysicsShapes,
    runProgram: runProgram,
    thresholds: thresholds,
    measuredAngles: measuredAngles,
    physicalTool: physicalTool,
    jointAxis: jointAxis,
    updateReadouts: updateReadouts,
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
    const view = scenarioSettings().camera;
    stage = createStage(canvas, { alpha: view[0], beta: view[1], radius: view[2],
        target: pointFromLeftHanded(new LeftHanded.Vector3(view[3], view[4], view[5])), minDistance: 2, maxDistance: 16 });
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
