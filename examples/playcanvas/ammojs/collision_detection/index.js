import * as pc from 'playcanvas';
import {
    FixedStepLoop, PLAYCANVAS_VERSION, alignFromY, configurePhysics, createApp, destroyEntity, destroyMaterial,
    loadAmmo, material
} from '../ammo-common.js?v=20261202b';

// The controller, the observer and Ammo step 960 times a second, as in the
// Impedance Control sample: the arm is driven by joint torques.
const TIME_STEP = 1 / 960;
const DEG = Math.PI / 180;
const JOINT_SPECS = ArmModel.joints;
const TORQUE_LIMITS = JOINT_SPECS.map(function (spec) { return spec.torque; });
const P = CollisionPrograms;
// Iterations of the Bullet solver, as in the Impedance Control sample: the
// arm is a chain of six hinges and four fixed joints, and with fewer
// iterations a torque reaches the far end of the chain later.
const SOLVER_ITERATIONS = 50;
// The joint rates are smoothed with this time constant (s).
const RATE_FILTER = 0.004;
const OBSTACLE_GROUP = 64;
// Bullet multiplies the frictions of two bodies where Havok takes the smaller
// one. The bodies of the arm have 1, so a contact with a pad has the friction
// of the pad, 0.4, as in the Babylon.js sample.
const FRICTION = { arm: 1, pad: 0.4, stand: 0.5, floor: 0.8 };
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
// The camera of a scenario, as the ArcRotateCamera of the Babylon.js sample:
// alpha, beta, radius and its target. The collisions are seen from in front
// of the arm, a little from above.
const CAMERAS = {
    side: [-1.25, 1.2, 4.6, -0.7, 1.0, 0],
    front: [2.3, 0.95, 4.6, -0.6, 0.95, 0.15]
};
// The field of view (rad) and the limits of the camera.
const VIEW = { fov: 0.8, radiusLimits: [2, 16], betaLimits: [0.01, Math.PI / 2.02] };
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
// The body of the arm before each body that a fixed joint holds.
const LOCKS = [['wrist-roll-link', 'tool-flange'], ['tool-flange', 'gripper-palm'], ['gripper-palm', 'finger-left'],
    ['gripper-palm', 'finger-right']];

const canvas = document.getElementById('c');
let app;
let device;
let camera;
let orbit;
let loop;
let manualMode = false;
let resizeObserver;
const materials = {};
// What is drawn over the scene: the arrows over the arm, and the signs over
// those.
let overlayLayers;
let worldRoot;
let arm;
let pads;
let fixtures;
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
// Scratch objects of Ammo, made once.
let scratch = null;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    if (loop) {
        loop.stop();
    }
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

// The arm model, the programs and every number of the panel keep the
// left-handed frame of the Babylon.js sample. PlayCanvas and Ammo are
// right-handed, so the scene is the Babylon.js scene mirrored in Z: a point,
// a force or a velocity (x, y, z) there is (x, y, -z) here. A turn about the
// axis (x, y, z) there is a turn about (-x, -y, z) here by the same angle, so
// the joint angles and the joint torques are those of the Babylon.js sample.
function scenePoint(x, y, z) {
    return new pc.Vec3(x, y, -z);
}

function toScene(point) {
    return new pc.Vec3(point[0], point[1], -point[2]);
}

function toLeft(vector) {
    return [vector.x, vector.y, -vector.z];
}

// A rotation of the arm model, nine numbers row by row, in the scene: the
// mirrored matrix M r M with M = diag(1, 1, -1), as a quaternion.
function sceneRotation(r) {
    const m11 = r[0], m12 = r[1], m13 = -r[2];
    const m21 = r[3], m22 = r[4], m23 = -r[5];
    const m31 = -r[6], m32 = -r[7], m33 = r[8];
    const trace = m11 + m22 + m33;
    let s;
    if (trace > 0) {
        s = 0.5 / Math.sqrt(trace + 1);
        return new pc.Quat((m32 - m23) * s, (m13 - m31) * s, (m21 - m12) * s, 0.25 / s).normalize();
    }
    if (m11 > m22 && m11 > m33) {
        s = 2 * Math.sqrt(1 + m11 - m22 - m33);
        return new pc.Quat(0.25 * s, (m12 + m21) / s, (m13 + m31) / s, (m32 - m23) / s).normalize();
    }
    if (m22 > m33) {
        s = 2 * Math.sqrt(1 + m22 - m11 - m33);
        return new pc.Quat((m12 + m21) / s, 0.25 * s, (m23 + m32) / s, (m13 - m31) / s).normalize();
    }
    s = 2 * Math.sqrt(1 + m33 - m11 - m22);
    return new pc.Quat((m13 + m31) / s, (m23 + m32) / s, 0.25 * s, (m21 - m12) / s).normalize();
}

// The axis of a joint in the frame of the body before it, in the scene: Y of
// the Babylon.js sample is -Y here, Z stays Z.
function localAxis(spec) {
    return spec.axis === 'y' ? new pc.Vec3(0, -1, 0) : new pc.Vec3(0, 0, 1);
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

function colorMaterial(hex) {
    if (!materials[hex]) {
        materials[hex] = material(device, hex);
    }
    return materials[hex];
}

// A material without lighting, for what is only drawn.
function unlit(hex) {
    const key = 'unlit' + hex;
    if (!materials[key]) {
        const result = new pc.StandardMaterial();
        result.diffuse = new pc.Color(0, 0, 0);
        result.specular = new pc.Color(0, 0, 0);
        const value = colorMaterial(hex).diffuse;
        result.emissive = new pc.Color(value.r, value.g, value.b);
        result.useLighting = false;
        result.update();
        materials[key] = result;
    }
    return materials[key];
}

// The place and rotation of a body as Bullet has it after its last step.
function bodyPose(body) {
    const transform = body.getWorldTransform();
    const origin = transform.getOrigin();
    const rotation = transform.getRotation();
    return {
        position: new pc.Vec3(origin.x(), origin.y(), origin.z()),
        rotation: new pc.Quat(rotation.x(), rotation.y(), rotation.z(), rotation.w())
    };
}

function btVector(vector) {
    return new Ammo.btVector3(vector.x, vector.y, vector.z);
}

// A frame of a joint in the frame of a body: `point` and `rotation` in the
// scene.
function bodyFrame(pose, point, rotation) {
    const inverse = pose.rotation.clone().invert();
    const local = inverse.transformVector(point.clone().sub(pose.position));
    const turn = new pc.Quat().mul2(inverse, rotation);
    const frame = new Ammo.btTransform();
    frame.setIdentity();
    const origin = btVector(local);
    const quaternion = new Ammo.btQuaternion(turn.x, turn.y, turn.z, turn.w);
    frame.setOrigin(origin);
    frame.setRotation(quaternion);
    Ammo.destroy(origin);
    Ammo.destroy(quaternion);
    return frame;
}

// A body: an entity with a collision shape and a rigid body of Ammo, a mesh
// and the wireframe of its shape. The moments of inertia are those of the
// box or the cylinder. A body of mass 0 does not move. The Babylon.js sample
// has convex hulls of the boxes and cylinders, which Havok needs; Ammo has
// boxes and cylinders of its own (see the Impedance Control sample).
function createBody(options) {
    const size = options.size;
    const entity = new pc.Entity(options.name);
    entity.setPosition(options.position);
    entity.setRotation(options.rotation || new pc.Quat());
    entity.addComponent('collision', options.round
        ? { type: 'cylinder', radius: size[0] / 2, height: size[1], axis: 1 }
        : { type: 'box', halfExtents: new pc.Vec3(size[0] / 2, size[1] / 2, size[2] / 2) });
    const scale = new pc.Vec3(size[0], size[1], options.round ? size[0] : size[2]);
    const type = options.round ? 'cylinder' : 'box';
    const mesh = new pc.Entity(options.name + '-mesh');
    mesh.addComponent('render', { type: type, material: colorMaterial(options.color) });
    mesh.setLocalScale(scale);
    mesh.render.castShadows = options.castShadows !== false;
    mesh.render.receiveShadows = Boolean(options.receiveShadows);
    entity.addChild(mesh);
    const overlay = new pc.Entity(options.name + '-shape');
    overlay.addComponent('render', { type: type, material: materials.shape });
    overlay.setLocalScale(scale);
    overlay.render.renderStyle = pc.RENDERSTYLE_WIREFRAME;
    overlay.render.castShadows = false;
    overlay.render.receiveShadows = false;
    overlay.enabled = shapesVisible;
    entity.addChild(overlay);
    worldRoot.addChild(entity);
    entity.addComponent('rigidbody', {
        type: options.mass > 0 ? 'dynamic' : 'static', mass: options.mass, friction: options.friction,
        restitution: 0, linearDamping: 0, angularDamping: 0
    });
    entity.rigidbody.group = options.group;
    entity.rigidbody.mask = options.mask;
    const body = entity.rigidbody.body;
    if (options.mass > 0) {
        const x = size[0] * size[0];
        const y = size[1] * size[1];
        const z = size[2] * size[2];
        const moments = options.round
            ? [(3 * x / 4 + y) / 12, x / 8, (3 * x / 4 + y) / 12]
            : [(y + z) / 12, (x + z) / 12, (x + y) / 12];
        const inertia = new Ammo.btVector3(options.mass * moments[0], options.mass * moments[1], options.mass * moments[2]);
        body.setMassProps(options.mass, inertia);
        body.updateInertiaTensor();
        Ammo.destroy(inertia);
        body.setDamping(0, 0);
        body.setActivationState(pc.BODYSTATE_DISABLE_DEACTIVATION);
    }
    return { name: options.name, entity: entity, body: body, mesh: mesh, overlay: overlay, mass: options.mass };
}

function addConstraint(constraint, list) {
    app.systems.rigidbody.dynamicsWorld.addConstraint(constraint, true);
    list.push(constraint);
    return constraint;
}

// The arm at the joint angles `angles`: a body of Ammo for every body of the
// arm model, a hinge without a motor for every joint and a fixed joint for
// each body of the hand. The bodies have no damping of their own.
function createArm(angles) {
    const boxes = ArmModel.boxes(angles);
    const frames = ArmModel.forward(angles).frames;
    const constraints = [];
    const bodies = ArmModel.bodies.map(function (body, index) {
        const record = createBody({
            name: body.name, size: body.size, round: body.round, mass: body.mass, color: body.color,
            position: toScene(boxes[index].center), rotation: sceneRotation(boxes[index].rotation),
            friction: FRICTION.arm, group: 1 << body.group,
            mask: OBSTACLE_GROUP | ArmModel.touches[body.group].reduce(function (mask, group) { return mask | 1 << group; }, 0)
        });
        record.group = body.group;
        record.frame = body.frame;
        return record;
    });
    const byName = function (name) {
        return bodies.find(function (body) { return body.name === name; });
    };
    const chain = ['base', 'rotating-base', 'upper-arm', 'forearm', 'wrist-yaw-link', 'wrist-pitch-link',
        'wrist-roll-link'].map(byName);
    const joints = JOINT_SPECS.map(function (spec, index) {
        const parent = chain[index];
        const child = chain[index + 1];
        const pivot = toScene(frames[index].position);
        const parentPose = bodyPose(parent.body);
        const childPose = bodyPose(child.body);
        const axis = localAxis(spec);
        // The frame of the hinge has its Z along the joint axis. In the
        // child it is the frame of the parent at a joint angle of 0, so the
        // angle of the hinge is the joint angle (with the sign of Bullet).
        const turn = spec.axis === 'y' ? new pc.Quat().setFromAxisAngle(pc.Vec3.RIGHT, 90) : new pc.Quat();
        const frameA = bodyFrame(parentPose, pivot, new pc.Quat().mul2(parentPose.rotation, turn));
        const frameB = bodyFrame(childPose, pivot, new pc.Quat().mul2(childPose.rotation, turn));
        const hinge = new Ammo.btHingeConstraint(parent.body, child.body, frameA, frameB, false);
        Ammo.destroy(frameA);
        Ammo.destroy(frameB);
        // Bullet counts the angle of a hinge the other way round.
        hinge.setLimit(-spec.max * DEG, -spec.min * DEG, 0.9, 0.3, 1);
        hinge.enableAngularMotor(false, 0, 0);
        addConstraint(hinge, constraints);
        return { spec: spec, hinge: hinge, parent: parent, child: child, axis: axis, torque: 0 };
    });
    for (const pair of LOCKS) {
        const parent = byName(pair[0]);
        const child = byName(pair[1]);
        const childPose = bodyPose(child.body);
        const frameA = bodyFrame(bodyPose(parent.body), childPose.position, new pc.Quat());
        const frameB = bodyFrame(childPose, childPose.position, new pc.Quat());
        addConstraint(new Ammo.btFixedConstraint(parent.body, child.body, frameA, frameB), constraints);
        Ammo.destroy(frameA);
        Ammo.destroy(frameB);
    }
    return { bodies: bodies, joints: joints, constraints: constraints, tool: byName('tool-flange'), torques: [0, 0, 0, 0, 0, 0] };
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
// on a joint of a fixed stand. A spring holds it in place: a force of
// stiffness * how far it is pushed, less a damping, which control() puts on
// the body in every step. What the spring takes is the force on the pad. A
// pad that slides up and down is also held against its weight.
function createPad(spec, constraints) {
    // The Babylon.js sample turns a pad by pi + yaw about Y; mirrored, that
    // is the same turn the other way.
    const turn = spec.yaw === undefined ? new pc.Quat() : new pc.Quat().setFromAxisAngle(pc.Vec3.UP, -(180 + spec.yaw));
    const box = function (name, center, size, hex, mass, friction) {
        return createBody({
            name: name, size: size, mass: mass, color: hex, position: toScene(center), rotation: turn.clone(),
            friction: friction, group: OBSTACLE_GROUP, mask: 0x3f
        });
    };
    const stand = box(spec.name + '-stand', spec.stand.center, spec.stand.size, '#5f6b7a', 0, FRICTION.stand);
    const record = box(spec.name, spec.center, spec.size, '#e0a526', P.spring.mass, FRICTION.pad);
    // The joint slides along X of its frames, which is the axis of the pad.
    const axis = toScene(spec.axis).normalize();
    const along = new pc.Quat();
    const cross = new pc.Vec3().cross(pc.Vec3.RIGHT, axis);
    if (cross.length() < 1e-9) {
        along.setFromAxisAngle(pc.Vec3.UP, axis.x > 0 ? 0 : 180);
    } else {
        along.setFromAxisAngle(cross.normalize(), Math.acos(clamp(axis.x, -1, 1)) / DEG);
    }
    const center = toScene(spec.center);
    const frameA = bodyFrame(bodyPose(stand.body), center, along);
    const frameB = bodyFrame(bodyPose(record.body), center, along);
    const slide = new Ammo.btGeneric6DofSpringConstraint(stand.body, record.body, frameA, frameB, true);
    Ammo.destroy(frameA);
    Ammo.destroy(frameB);
    const limit = new Ammo.btVector3(-P.spring.travel, 0, 0);
    slide.setLinearLowerLimit(limit);
    limit.setValue(P.spring.travel, 0, 0);
    slide.setLinearUpperLimit(limit);
    limit.setValue(0, 0, 0);
    slide.setAngularLowerLimit(limit);
    slide.setAngularUpperLimit(limit);
    Ammo.destroy(limit);
    addConstraint(slide, constraints);
    return {
        spec: spec, name: spec.name, link: spec.link, record: record, body: record.body, stand: stand, slide: slide,
        axis: axis, rest: center, shift: 0, force: 0, peak: 0, touched: null
    };
}

function freshStats() {
    return { marks: {}, events: [], peakShare: [0, 0, 0, 0, 0, 0], fastest: 0, saturated: 0 };
}

function createWorld() {
    worldRoot = new pc.Entity('world');
    app.root.addChild(worldRoot);
    const floor = createBody({
        name: 'floor', size: [10, 0.10, 10], mass: 0, color: '#8c96a3', position: new pc.Vec3(0, -0.05, 0),
        friction: FRICTION.floor, group: OBSTACLE_GROUP, mask: 0x3f, castShadows: false, receiveShadows: true
    });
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
    pads = scenarioSettings().pads.map(function (key) { return createPad(padSpec(key), arm.constraints); });
    fixtures = [floor];
    pads.forEach(function (pad) { fixtures.push(pad.stand, pad.record); });
    display = createDisplay();
    orbit.set(scenarioSettings().camera);
    task = new CollisionTask({ begin: beginStep, finish: finishStep, trouble: stepTrouble, mark: markStep, ended: programEnded });
}

function disposeWorld() {
    // The joints go first: a joint of Ammo must not outlive its bodies.
    const world = app.systems.rigidbody.dynamicsWorld;
    for (const constraint of arm.constraints) {
        world.removeConstraint(constraint);
        Ammo.destroy(constraint);
    }
    arm.constraints.length = 0;
    destroyEntity(worldRoot);
    for (const sign of [display.push.sign, display.estimate.sign].concat(display.padSigns)) {
        sign.texture.destroy();
        sign.material.destroy();
    }
}

// The angle of a joint (deg) from the rotations of its two bodies, as the
// Babylon.js sample measures it.
function getJointAngle(joint) {
    const parent = bodyPose(joint.parent.body).rotation;
    const child = bodyPose(joint.child.body).rotation;
    const relative = parent.invert().mul(child);
    const projection = relative.x * joint.axis.x + relative.y * joint.axis.y + relative.z * joint.axis.z;
    const angle = 2 * Math.atan2(projection, relative.w);
    return Math.atan2(Math.sin(angle), Math.cos(angle)) / DEG;
}

function measuredAngles() {
    return arm.joints.map(getJointAngle);
}

// The axis of a joint in the scene.
function jointAxis(joint) {
    return bodyPose(joint.parent.body).rotation.transformVector(joint.axis);
}

// What the controller and the observer read of the joints, as encoders give
// it: the angles, and the rates (rad/s) as the change of the angles from step
// to step, behind a low-pass filter of 4 ms, as in the Babylon.js sample. The
// angular velocity that Ammo has for a body is not used.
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

// The tool point that Ammo has, in the scene.
function physicalToolScene() {
    const pose = bodyPose(arm.tool.body);
    return pose.position.add(pose.rotation.transformVector(new pc.Vec3(0, 0.08, 0)));
}

// The tool point that Ammo has, in the left-handed frame: [x, y, z].
function physicalTool() {
    return toLeft(physicalToolScene());
}

function armBody(name) {
    return arm.bodies.find(function (body) { return body.name === name; });
}

// A force on a body at a point of the scene, for the next step.
function applyForce(body, force, point) {
    const center = bodyPose(body).position;
    scratch.force.setValue(force.x, force.y, force.z);
    scratch.point.setValue(point.x - center.x, point.y - center.y, point.z - center.z);
    body.applyForce(scratch.force, scratch.point);
}

// A torque on a joint for the next step: it turns the body beyond the joint
// one way and the body before it the other way, as the Babylon.js sample
// does with angular impulses. Bullet adds the torque * step to the angular
// momentum of each body before it solves the joints.
function applyTorque(joint, torque) {
    const axis = jointAxis(joint);
    scratch.torque.setValue(axis.x * torque, axis.y * torque, axis.z * torque);
    joint.child.body.applyTorque(scratch.torque);
    if (joint.parent.mass > 0) {
        scratch.torque.setValue(-axis.x * torque, -axis.y * torque, -axis.z * torque);
        joint.parent.body.applyTorque(scratch.torque);
    }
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
        // The point and the force in the left-handed frame; `at` is in the
        // frame of the body.
        push = { body: armBody(step.body), at: step.at.slice(), force: step.force.slice() };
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
        const along = -P.spring.stiffness * shift - P.spring.damping * speed;
        // A pad that slides up and down is held against its weight.
        scratch.force.setValue(pad.axis.x * along, pad.axis.y * along + P.spring.mass * ArmDynamics.G * Math.abs(pad.axis.y),
            pad.axis.z * along);
        pad.body.applyCentralForce(scratch.force);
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

// One step of the controller and the observer, before each step of Ammo.
function control(dt) {
    const joints = readJoints(dt);
    const angles = joints.angles;
    const rates = joints.rates;
    // The observer: the torques of the step before, and the joints now.
    CollisionObserver.update(observer, angles, rates, arm.torques, dt);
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
        // The point of the push on its body, in the scene and in the
        // left-handed frame; a force mirrors as a point does.
        const pose = bodyPose(push.body.body);
        const at = pose.position.add(pose.rotation.transformVector(toScene(push.at)));
        applyForce(push.body.body, toScene(push.force), at);
        point = toLeft(at);
        force = push.force.slice();
        estimate = CollisionObserver.forceAt(angles, point, push.body.frame, observer.residual);
    }
    const result = mode === 'float' ? CollisionObserver.float(angles, TORQUE_LIMITS)
        : CollisionObserver.control(angles, rates, wanted, P.servo.omega, P.servo.ratio, TORQUE_LIMITS);
    arm.joints.forEach(function (joint, i) { applyTorque(joint, result.torques[i]); });
    arm.torques = result.torques.slice();
    updatePads(dt);
    const tool = physicalTool();
    const speedOfTool = control1 ? Math.hypot(tool[0] - control1.toolAt[0], tool[1] - control1.toolAt[1], tool[2] - control1.toolAt[2]) / dt : 0;
    control1 = {
        rates: rates, shares: shares, saturated: result.saturated, push: force, point: point, estimate: estimate,
        rate: Math.max.apply(null, rates.map(Math.abs)), toolAt: tool, speed: speedOfTool,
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

// One step of 1/960 s: the controller and the observer, then the step of
// Bullet.
function tick() {
    control(TIME_STEP);
    app.systems.rigidbody.step(TIME_STEP);
    syncBodies();
}

function stepPhysics() {
    if (!paused) {
        tick();
    }
}

// The entities take the transforms of the bodies as the step left them:
// PlayCanvas would show them as Bullet interpolates them, a step behind.
const syncPosition = new pc.Vec3();
const syncRotation = new pc.Quat();
function syncBodies() {
    for (const record of arm.bodies.concat(pads.map(function (pad) { return pad.record; }))) {
        if (record.mass <= 0) {
            continue;
        }
        const transform = record.body.getWorldTransform();
        const origin = transform.getOrigin();
        const rotation = transform.getRotation();
        syncPosition.set(origin.x(), origin.y(), origin.z());
        syncRotation.set(rotation.x(), rotation.y(), rotation.z(), rotation.w());
        record.entity.setPositionAndRotation(syncPosition, syncRotation);
    }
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
function createSign(name, layer) {
    const element = document.createElement('canvas');
    element.width = 256;
    element.height = 112;
    const texture = new pc.Texture(device, {
        width: 256, height: 112, format: pc.PIXELFORMAT_SRGBA8, mipmaps: false, name: name + '-texture'
    });
    texture.minFilter = pc.FILTER_LINEAR;
    texture.magFilter = pc.FILTER_LINEAR;
    texture.addressU = pc.ADDRESS_CLAMP_TO_EDGE;
    texture.addressV = pc.ADDRESS_CLAMP_TO_EDGE;
    const look = new pc.StandardMaterial();
    look.diffuse = new pc.Color(0, 0, 0);
    look.specular = new pc.Color(0, 0, 0);
    look.emissive = new pc.Color(1, 1, 1);
    look.emissiveMap = texture;
    look.useLighting = false;
    look.cull = pc.CULLFACE_NONE;
    look.update();
    // A plane of PlayCanvas lies in XZ and shows the top row of its texture
    // at -Z; it is turned to the camera in faceCamera().
    const mesh = new pc.Entity(name);
    mesh.addComponent('render', { type: 'plane', material: look, layers: [layer.id], castShadows: false, receiveShadows: false });
    mesh.setLocalScale(0.4, 1, 0.175);
    worldRoot.addChild(mesh);
    return { mesh: mesh, texture: texture, material: look, canvas: element, context: element.getContext('2d'), written: '' };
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
    sign.texture.setSource(sign.canvas);
}

// Turns a sign to the camera: the plane shows its face along its +Y.
const facing = new pc.Quat().setFromAxisAngle(pc.Vec3.RIGHT, 90);
function faceCamera(sign) {
    sign.mesh.setRotation(new pc.Quat().mul2(camera.getRotation(), facing));
}

// A shape that is only drawn, on a layer.
function drawn(name, type, hex, layer, scale) {
    const entity = new pc.Entity(name);
    entity.addComponent('render', { type: type, material: unlit(hex), layers: [layer.id], castShadows: false, receiveShadows: false });
    entity.setLocalScale(scale);
    return entity;
}

// An arrow that ends on a point and points along +Y of its node.
function createArrow(name, hex) {
    const node = new pc.Entity(name);
    const head = drawn(name + '-head', 'cone', hex, overlayLayers[0], new pc.Vec3(0.075, ARROW.head, 0.075));
    node.addChild(head);
    const shaft = drawn(name + '-shaft', 'cylinder', hex, overlayLayers[0], new pc.Vec3(0.03, 1, 0.03));
    node.addChild(shaft);
    node.enabled = false;
    worldRoot.addChild(node);
    const sign = createSign(name + '-sign', overlayLayers[1]);
    sign.mesh.enabled = false;
    return { node: node, head: head, shaft: shaft, sign: sign, hex: hex };
}

// Shows an arrow for a force at a point, or hides it. The point, the force
// and `side`, which moves the sign, are in the left-handed frame; `aside`
// moves the arrow off the point, across its direction (m).
function showArrow(arrow, point, force, caption, side, aside) {
    const size = force ? Math.hypot(force[0], force[1], force[2]) : 0;
    arrow.node.enabled = size > 1e-6;
    arrow.sign.mesh.enabled = size > 1e-6;
    if (size <= 1e-6) {
        return;
    }
    const direction = force.map(function (value) { return value / size; });
    const length = Math.max(ARROW.least, size * ARROW.scale);
    const crossed = ArmDynamics.cross(direction, Math.abs(direction[1]) > 0.9 ? [1, 0, 0] : [0, 1, 0]);
    const norm = Math.hypot(crossed[0], crossed[1], crossed[2]);
    const across = crossed.map(function (value) { return value / norm; });
    // The arrow ends on the point, as a push does.
    const start = [0, 1, 2].map(function (k) { return point[k] - direction[k] * length + across[k] * (aside || 0); });
    arrow.node.setPosition(toScene(start));
    arrow.node.setRotation(alignFromY(toScene(direction)));
    arrow.shaft.setLocalScale(0.03, length - ARROW.head, 0.03);
    arrow.shaft.setLocalPosition(0, (length - ARROW.head) / 2, 0);
    arrow.head.setLocalPosition(0, length - ARROW.head / 2, 0);
    arrow.sign.mesh.setPosition(toScene([0, 1, 2].map(function (k) { return point[k] - direction[k] * (length + 0.12) + side[k]; })));
    writeSign(arrow.sign, caption, size.toFixed(0) + ' N', arrow.hex);
    faceCamera(arrow.sign);
}

// What is drawn to show the forces and the link that was found. None of it
// is a body of Ammo.
function createDisplay() {
    const result = {};
    result.push = createArrow('push-arrow', '#1d4ed8');
    result.estimate = createArrow('estimate-arrow', '#dc2626');
    result.padSigns = pads.map(function (pad) { return createSign(pad.name + '-sign', overlayLayers[1]); });
    result.alarm = unlit('#ef4444');
    result.highlighted = null;
    return result;
}

// The link that the observer found is drawn red until the reaction ends.
function highlight(joint) {
    if (display.highlighted === joint) {
        return;
    }
    for (const body of arm.bodies) {
        if (body.originalMaterial) {
            body.mesh.render.material = body.originalMaterial;
            body.originalMaterial = null;
        }
    }
    display.highlighted = joint;
    if (joint < 0) {
        return;
    }
    for (const body of arm.bodies) {
        if (body.frame === joint) {
            body.originalMaterial = body.mesh.render.material;
            body.mesh.render.material = display.alarm;
        }
    }
}

function updateDisplay() {
    const c = control1;
    showArrow(display.push, c && c.point ? c.point : [0, 0, 0], c ? c.push : null, 'push', [0, 0.12, 0]);
    // The force that the observer finds is drawn beside the push.
    showArrow(display.estimate, c && c.point ? c.point : [0, 0, 0], c ? c.estimate : null, 'found', [0, -0.12, 0], 0.07);
    const eye = camera.getPosition();
    pads.forEach(function (pad, i) {
        const sign = display.padSigns[i];
        // Beside the stand, on the side of the camera, where the arm does not
        // cover it.
        const stand = toScene(pad.spec.stand.center);
        const toCamera = eye.clone().sub(stand);
        toCamera.y = 0;
        sign.mesh.setPosition(stand.add(toCamera.normalize().mulScalar(SIGN_DISTANCE)));
        writeSign(sign, 'on the ' + (pad.name === 'post' ? 'post' : 'pad'), pad.force.toFixed(pad.force < 99.5 ? 1 : 0) + ' N',
            pad.force > 50 ? '#dc2626' : '#e0a526');
        faceCamera(sign);
    });
    highlight(watch && watch.event && watch.event.joint >= 0 ? watch.event.joint : -1);
}

function updateReadouts() {
    if (!arm) {
        return;
    }
    const tool = physicalTool();
    if (!Number.isFinite(tool[0] + tool[1] + tool[2])) {
        reportError(new Error('Non-finite physics state. Reload the page to restart.'));
        return;
    }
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

function setDemo(enabled) {
    autoDemo = enabled;
    demoWait = 0;
    resetPending = false;
    document.getElementById('demo').checked = enabled;
}

function setPaused(value) {
    paused = value;
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

// Advances the simulation by one physics tick while paused.
function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    tick();
    updateReadouts();
}

function shapeBodies() {
    return arm.bodies.concat(fixtures);
}

// Every collision shape has a wireframe of its size, drawn at SHAPE_ALPHA.
function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const record of shapeBodies()) {
        record.overlay.enabled = visible;
    }
    document.getElementById('shapes').checked = visible;
}

// A new world. The Auto Demo keeps its count of programs from stage to stage.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
    }
    disposeWorld();
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
    loop.reset();
    createWorld();
    syncControls();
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
    document.getElementById('pause').textContent = 'Pause';
    syncSliders();
    setDemo(autoDemo);
    setPhysicsShapes(shapesVisible);
    updateReadouts();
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

function createMaterials() {
    const shape = material(device, '#ffffff', { wireframe: true });
    // The lines of the collision shapes at SHAPE_ALPHA of their colour.
    shape.emissive = new pc.Color(SHAPE_ALPHA, SHAPE_ALPHA, SHAPE_ALPHA);
    shape.update();
    materials.shape = shape;
}

// The lights, the camera, the grid and the layers stay when the world is
// rebuilt.
function setupStage() {
    app.scene.ambientLight = new pc.Color(0.42, 0.42, 0.42);
    const sun = new pc.Entity('sun');
    sun.addComponent('light', {
        type: 'directional', color: pc.Color.WHITE, intensity: 0.9,
        castShadows: true, shadowBias: 0.2, shadowDistance: 8,
        normalOffsetBias: 0.04, shadowResolution: 2048
    });
    // The light shines along (-0.3, -1, 0.5) of the Babylon.js sample; a
    // directional light of PlayCanvas shines along -Y of its entity.
    sun.setRotation(alignFromY(scenePoint(-0.3, -1, 0.5).mulScalar(-1)));
    app.root.addChild(sun);
    // Two layers over the scene, each over the one before, as the rendering
    // groups of the Babylon.js sample.
    overlayLayers = ['Arrows', 'Signs'].map(function (name) {
        const layer = new pc.Layer({ name: name, clearDepthBuffer: true });
        app.scene.layers.push(layer);
        return layer;
    });
    const layers = app.scene.layers;
    camera = new pc.Entity('camera');
    camera.addComponent('camera', {
        clearColor: new pc.Color(0.97, 0.98, 0.99, 1), fov: VIEW.fov / DEG, nearClip: 0.05, farClip: 100,
        layers: [layers.getLayerByName('World').id, layers.getLayerByName('Skybox').id].concat(
            overlayLayers.map(function (layer) { return layer.id; }))
    });
    app.root.addChild(camera);
    const grid = new pc.Entity('grid-1m');
    const lines = colorMaterial('#a3b1c2');
    for (let i = -5; i <= 5; i++) {
        const along = new pc.Entity('grid-x-' + i);
        along.addComponent('render', { type: 'box', material: lines, castShadows: false, receiveShadows: false });
        along.setLocalScale(0.006, 0.001, 10);
        along.setPosition(i, 0.002, 0);
        grid.addChild(along);
        const across = new pc.Entity('grid-z-' + i);
        across.addComponent('render', { type: 'box', material: lines, castShadows: false, receiveShadows: false });
        across.setLocalScale(10, 0.001, 0.006);
        across.setPosition(0, 0.002, i);
        grid.addChild(across);
    }
    app.root.addChild(grid);
    orbit = setupOrbitCamera();
}

// The ArcRotateCamera of the Babylon.js sample, mirrored in Z with the scene.
// Dragging turns alpha and beta as Babylon.js does, so the view moves the
// same way. Each scenario sets the view of its camera when its world is made.
function setupOrbitCamera() {
    let alpha = 0;
    let beta = 1;
    let radius = 4;
    let center = [0, 0, 0];
    let dragging = false;
    let lastX = 0;
    let lastY = 0;
    function update() {
        camera.setPosition(scenePoint(
            center[0] + radius * Math.cos(alpha) * Math.sin(beta),
            center[1] + radius * Math.cos(beta),
            center[2] + radius * Math.sin(alpha) * Math.sin(beta)));
        camera.lookAt(scenePoint(center[0], center[1], center[2]));
    }
    canvas.addEventListener('pointerdown', function (event) {
        dragging = true;
        lastX = event.clientX;
        lastY = event.clientY;
        canvas.setPointerCapture(event.pointerId);
    });
    canvas.addEventListener('pointermove', function (event) {
        if (!dragging) {
            return;
        }
        alpha -= (event.clientX - lastX) * 0.006;
        beta = clamp(beta - (event.clientY - lastY) * 0.006, VIEW.betaLimits[0], VIEW.betaLimits[1]);
        lastX = event.clientX;
        lastY = event.clientY;
        update();
    });
    function stop() {
        dragging = false;
    }
    canvas.addEventListener('pointerup', stop);
    canvas.addEventListener('pointercancel', stop);
    canvas.addEventListener('wheel', function (event) {
        event.preventDefault();
        radius = clamp(radius * Math.exp(event.deltaY * 0.001), VIEW.radiusLimits[0], VIEW.radiusLimits[1]);
        update();
    }, { passive: false });
    return {
        set: function (view) {
            alpha = view[0];
            beta = view[1];
            radius = view[2];
            center = [view[3], view[4], view[5]];
            update();
        }
    };
}

function resizeCanvas() {
    const bounds = canvas.parentElement.getBoundingClientRect();
    app.resizeCanvas(Math.round(bounds.width), Math.round(bounds.height));
}

// What PlayCanvas and Ammo hold: a reset must bring these numbers back.
function counts() {
    const world = app.systems.rigidbody.dynamicsWorld;
    return {
        bodies: Object.keys(app.systems.rigidbody.store).length,
        collisions: Object.keys(app.systems.collision.store).length,
        collisionObjects: typeof world.getCollisionObjectArray === 'function' ? world.getCollisionObjectArray().size() : -1,
        constraints: typeof world.getNumConstraints === 'function' ? world.getNumConstraints() : -1,
        renderComponents: app.root.findComponents('render').length,
        entities: app.root.find(function () { return true; }).length,
        materials: Object.keys(materials).length,
        textures: device.textures ? (device.textures.size !== undefined ? device.textures.size : device.textures.length) : 0
    };
}

// The state and functions that tests/playcanvas-ammojs/collision_detection.js
// uses. Positions, forces and estimates are in the left-handed frame of the
// Babylon.js sample unless they belong to entities or bodies of the scene.
window.sample = {
    TIME_STEP, DEG, ARROW, SCENARIOS, DEMO_SCENARIOS, DEFAULTS, TORQUE_LIMITS, SOLVER_ITERATIONS, FRICTION, P, CAMERAS,
    get app() { return app; },
    get camera() { return camera; },
    get arm() { return arm; },
    get pads() { return pads; },
    get task() { return task; },
    get stats() { return stats; },
    get observer() { return observer; },
    get control1() { return control1; },
    get mode() { return mode; },
    get watch() { return watch; },
    get runs() { return runs; },
    get physicsTicks() { return physicsTicks; },
    get paused() { return paused; },
    get shapesVisible() { return shapesVisible; },
    get autoDemo() { return autoDemo; },
    get resetPending() { return resetPending; },
    get display() { return display; },
    get fixtures() { return fixtures; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get settings() { return settings; },
    set settings(value) { settings = value; },
    scenePoint, toScene, toLeft, sceneRotation, bodyPose, applyForce, setDemo, resetSimulation, setPhysicsShapes,
    runProgram, freshStats, measuredAngles, physicalTool, physicalToolScene, jointAxis, thresholds, updateReadouts,
    setPaused, stepOnce, nextStage, scenarioSettings, counts,
    // One tick of the controller, the observer and the physics.
    step: tick,
    advanceFrame(milliseconds) {
        loop.advance(milliseconds / 1000);
    },
    stopLoop() { manualMode = true; loop.stop(); },
    startLoop() { manualMode = false; loop.start(); }
};

async function init() {
    await loadAmmo();
    const graphics = await createApp(canvas, new URLSearchParams(location.search).get('renderer') || 'auto');
    app = graphics.app;
    device = graphics.device;
    app.start();
    configurePhysics(app, TIME_STEP);
    app.systems.rigidbody.dynamicsWorld.getSolverInfo().set_m_numIterations(SOLVER_ITERATIONS);
    // The world has the gravity of the arm model. Bullet keeps the speed of
    // a body that moves slowly in a joint, so the Babylon.js sample's weak
    // gravity, which every body took a million times over, is not needed
    // (see the Impedance Control sample).
    app.systems.rigidbody.gravity.set(0, -ArmDynamics.G, 0);
    scratch = { force: new Ammo.btVector3(0, 0, 0), point: new Ammo.btVector3(0, 0, 0), torque: new Ammo.btVector3(0, 0, 0) };
    createMaterials();
    setupStage();
    createWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    app.on('update', function (dt) {
        if (!manualMode && loop.running) {
            loop.advance(dt);
        }
        updateReadouts();
    });
    resizeCanvas();
    resizeObserver = new ResizeObserver(resizeCanvas);
    resizeObserver.observe(canvas.parentElement);
    window.addEventListener('resize', resizeCanvas);
    app.on('destroy', function () {
        resizeObserver.disconnect();
        window.removeEventListener('resize', resizeCanvas);
        Object.values(materials).forEach(destroyMaterial);
    });
    setupControls();
    document.getElementById('status').textContent =
        (device.isWebGPU ? 'WebGPU' : 'WebGL 2') + ' | PlayCanvas ' + PLAYCANVAS_VERSION + ' | Ammo.js | Physics: 960 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
