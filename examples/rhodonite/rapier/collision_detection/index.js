import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    DEG, FixedStepLoop, RAPIER_VERSION, RHODONITE_VERSION, createApp, createFixed, createHinge, createMaterial,
    createMesh, disposeEntities, loadRapier, localPoint, mirrorPoint, mirrorRotation, quaternionInverse,
    quaternionMultiply, refreshEntities, render, resizeApp, rotateVector, setEntityPose
} from '../rhodonite-rapier-common.js?v=20261202b';

// The controller, the observer and Rapier step 960 times a second, as in the
// Impedance Control sample: the arm is driven by joint torques.
const TIME_STEP = 1 / 960;
const JOINT_SPECS = ArmModel.joints;
const TORQUE_LIMITS = JOINT_SPECS.map(function (spec) { return spec.torque; });
const P = CollisionPrograms;
// The joint rates are smoothed with this time constant (s).
const RATE_FILTER = 0.004;
const OBSTACLE_GROUP = 64;
// The natural frequency of the contacts of Rapier (Hz) and the iterations of
// its solver, as in the Impedance Control sample of this stack: 4 iterations
// of 16 passes over the constraints, where Rapier has 4 of 1.
const CONTACT_FREQUENCY = 240;
const SOLVER = { iterations: 4, pgs: 16 };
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
// A sign is 0.4 m wide in the scene, as the signs of the Babylon.js sample.
const SIGN = { width: 0.4, pixels: 256 };
const DEMO_START_SECONDS = 0.5;
const DEMO_PAUSE_SECONDS = 2.5;
// What a joint moves: the touch is on this link or on one beyond it.
const LINKS = ['rotating base', 'upper arm', 'forearm', 'wrist', 'wrist', 'hand'];
// The camera of a scenario: alpha, beta, radius and its target, as for the
// camera of the Babylon.js sample. The collisions are seen from in front of
// the arm, a little from above.
const CAMERAS = {
    side: [-1.25, 1.2, 4.6, -0.7, 1.0, 0],
    front: [2.3, 0.95, 4.6, -0.6, 0.95, 0.15]
};
const ALARM_COLOUR = '#ef4444';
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

const canvas = document.getElementById('c');
// Entities that stay from world to world: the floor, its shape and the grid.
const staticEntities = [];
let app;
let stage;
let materials;
let floorShape;
let loop;
// The render pass of the arrows, which are drawn over the arm.
let overlayPass;
let world;
// Entities of the world: [0] the main pass, [1] the arrows.
let entities;
let shapes;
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
// Functions that tests run after the controller, before each step of Rapier.
let hooks = [];
let manualMode = false;
let lastFrameTime = 0;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    loop?.stop();
}

// A point or a force of the arm model (the frame of the Babylon.js sample)
// in Rapier and Rhodonite, and back.
function toEngine(point) {
    return mirrorPoint({ x: point[0], y: point[1], z: point[2] });
}

function fromEngine(vector) {
    return [vector.x, vector.y, -vector.z];
}

function scale(vector, factor) {
    return { x: vector.x * factor, y: vector.y * factor, z: vector.z * factor };
}

function cross(a, b) {
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

function unit(a) {
    const length = Math.hypot(a[0], a[1], a[2]);
    return [a[0] / length, a[1] / length, a[2] / length];
}

// A rotation of the arm model, nine numbers row by row, as a quaternion.
function toQuaternion(r) {
    const m11 = r[0], m12 = r[1], m13 = r[2];
    const m21 = r[3], m22 = r[4], m23 = r[5];
    const m31 = r[6], m32 = r[7], m33 = r[8];
    const trace = m11 + m22 + m33;
    let s;
    if (trace > 0) {
        s = 0.5 / Math.sqrt(trace + 1);
        return { x: (m32 - m23) * s, y: (m13 - m31) * s, z: (m21 - m12) * s, w: 0.25 / s };
    }
    if (m11 > m22 && m11 > m33) {
        s = 2 * Math.sqrt(1 + m11 - m22 - m33);
        return { x: 0.25 * s, y: (m12 + m21) / s, z: (m13 + m31) / s, w: (m32 - m23) / s };
    }
    if (m22 > m33) {
        s = 2 * Math.sqrt(1 + m22 - m11 - m33);
        return { x: (m12 + m21) / s, y: 0.25 * s, z: (m23 + m32) / s, w: (m13 - m31) / s };
    }
    s = 2 * Math.sqrt(1 + m33 - m11 - m22);
    return { x: (m13 + m31) / s, y: (m23 + m32) / s, z: 0.25 * s, w: (m21 - m12) / s };
}

// The rotation that turns +Y onto a direction of unit length (in Rapier).
function alignFromY(direction) {
    if (direction.y < -0.999999) {
        return { x: 1, y: 0, z: 0, w: 0 };
    }
    const q = { x: direction.z, y: 0, z: -direction.x, w: 1 + direction.y };
    const length = Math.hypot(q.x, q.z, q.w);
    return { x: q.x / length, y: 0, z: q.z / length, w: q.w / length };
}

function setPose(entity, position, rotation) {
    entity.position = Rn.Vector3.fromCopy3(position.x, position.y, position.z);
    if (rotation) {
        entity.rotation = Rn.Quaternion.fromCopy4(rotation.x, rotation.y, rotation.z, rotation.w);
    }
}

function setScale(entity, x, y, z) {
    entity.scale = Rn.Vector3.fromCopy3(x, y, z);
}

function setVisible(entity, visible) {
    entity.getSceneGraph().isVisible = visible;
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

// Gives a material a colour, as createMaterial does.
function paint(material, hex) {
    const value = Number.parseInt(hex.replace('#', ''), 16);
    material.setParameter('baseColorFactor', Rn.Vector4.fromCopy4(((value >> 16) & 255) / 255, ((value >> 8) & 255) / 255,
        (value & 255) / 255, 1));
}

function createMaterials() {
    const engine = app.engine;
    materials = {
        floor: createMaterial(engine, '#8c96a3', { shadow: true }),
        grid: createMaterial(engine, '#a3b1c2', { lighting: false }),
        shape: createMaterial(engine, '#ff2bd6', { wireframe: true, opacity: SHAPE_ALPHA }),
        stand: createMaterial(engine, '#5f6b7a'),
        pad: createMaterial(engine, '#e0a526'),
        blue: createMaterial(engine, '#1d4ed8', { lighting: false }),
        red: createMaterial(engine, '#dc2626', { lighting: false })
    };
    // Each body of the arm has a material of its own, so that the link that
    // the observer names can be drawn red.
    for (const body of ArmModel.bodies) {
        materials[body.name] = createMaterial(engine, body.color);
    }
}

// The lights and the orbit camera, as createStage of
// rhodonite-rapier-common.js, with `setView`: the Babylon.js sample has a
// camera for each scenario.
function createOrbitStage(view) {
    const target = Rn.createGroupEntity(app.engine);
    const light = Rn.createLightEntity(app.engine);
    light.getLight().type = Rn.LightType.Directional;
    light.getLight().color = Rn.Vector3.fromCopy3(1, 0.98, 0.94);
    light.getLight().intensity = 3.0;
    light.getLight().range = 20;
    light.getLight().castShadow = true;
    light.eulerAngles = Rn.Vector3.fromCopy3(45 * DEG, 30 * DEG, 0);
    const fill = Rn.createLightEntity(app.engine);
    fill.getLight().type = Rn.LightType.Directional;
    fill.getLight().color = Rn.Vector3.fromCopy3(0.55, 0.68, 0.9);
    fill.getLight().intensity = 0.8;
    fill.eulerAngles = Rn.Vector3.fromCopy3(-30 * DEG, -110 * DEG, 0);
    const camera = Rn.createCameraEntity(app.engine, true);
    camera.getCamera().zNear = 0.05;
    camera.getCamera().zFar = 100;
    let alpha;
    let beta;
    let radius;
    let tx;
    let ty;
    let tz;
    let dragging = false;
    let previousX = 0;
    let previousY = 0;
    function updateCamera() {
        const x = Math.cos(alpha) * Math.sin(beta);
        const y = Math.cos(beta);
        const z = -Math.sin(alpha) * Math.sin(beta);
        camera.position = Rn.Vector3.fromCopy3(tx + radius * x, ty + radius * y, -tz + radius * z);
        camera.getCamera().direction = Rn.Vector3.fromCopy3(-x, -y, -z);
        camera.getCamera().up = Rn.Vector3.fromCopy3(0, 1, 0);
    }
    function setView(next) {
        alpha = next[0];
        beta = next[1];
        radius = next[2];
        tx = next[3];
        ty = next[4];
        tz = next[5];
        target.position = Rn.Vector3.fromCopy3(tx, ty, -tz);
        updateCamera();
    }
    function resize() {
        resizeApp(app, canvas);
        const bounds = canvas.parentElement.getBoundingClientRect();
        camera.getCamera().aspect = Math.max(0.1, bounds.width / Math.max(1, bounds.height));
        camera.getCamera().setFovyAndChangeFocalLength(0.8 / DEG);
    }
    canvas.addEventListener('pointerdown', function (event) {
        dragging = true;
        previousX = event.clientX;
        previousY = event.clientY;
        canvas.setPointerCapture(event.pointerId);
    });
    canvas.addEventListener('pointermove', function (event) {
        if (!dragging) return;
        alpha -= (event.clientX - previousX) * 0.35 * DEG;
        beta = Math.min(Math.PI / 2.02, Math.max(10 * DEG, beta - (event.clientY - previousY) * 0.2 * DEG));
        previousX = event.clientX;
        previousY = event.clientY;
        updateCamera();
    });
    canvas.addEventListener('pointerup', function () { dragging = false; });
    canvas.addEventListener('pointercancel', function () { dragging = false; });
    canvas.addEventListener('wheel', function (event) {
        event.preventDefault();
        radius = Math.min(16, Math.max(2, radius * Math.exp(event.deltaY * 0.001)));
        updateCamera();
    }, { passive: false });
    const observer = new ResizeObserver(resize);
    observer.observe(canvas.parentElement);
    setView(view);
    resize();
    return { target: target, light: light, fill: fill, camera: camera, observer: observer, setView: setView };
}

// The lines of a wireframe, as pairs of points, as one entity.
function linesEntity(lines, material) {
    const primitive = Rn.Primitive.createPrimitive(app.engine, {
        attributes: [new Float32Array(lines)],
        attributeSemantics: [Rn.VertexAttribute.Position.XYZ],
        primitiveMode: Rn.PrimitiveMode.Lines,
        material: material
    });
    return Rn.MeshHelper.createShape(app.engine, primitive);
}

// The corners of a prism of `sides` sides along Y whose corners are `radius`
// from its axis, as the convex hulls of the Babylon.js sample.
function prismPoints(radius, height, sides) {
    const points = [];
    for (let i = 0; i < sides; i++) {
        const angle = i / sides * 2 * Math.PI;
        for (const y of [-height / 2, height / 2]) {
            points.push(radius * Math.cos(angle), y, radius * Math.sin(angle));
        }
    }
    return points;
}

// The wireframe of a prism: its two rims and its edges, 1 mm outside it, as
// the wireframes of rhodonite-rapier-common.js.
function prismLines(radius, height, sides) {
    const r = radius + 0.001 / Math.cos(Math.PI / sides);
    const y = height / 2 + 0.001;
    const lines = [];
    for (let i = 0; i < sides; i++) {
        const a = i / sides * 2 * Math.PI;
        const b = (i + 1) / sides * 2 * Math.PI;
        for (const side of [-y, y]) {
            lines.push(r * Math.cos(a), side, r * Math.sin(a), r * Math.cos(b), side, r * Math.sin(b));
        }
        lines.push(r * Math.cos(a), -y, r * Math.sin(a), r * Math.cos(a), y, r * Math.sin(a));
    }
    return lines;
}

// A body of Rapier with its mesh and the wireframe of its collision shape.
// `position` is in the frame of the arm model, `rotation` in Rapier. A box is
// a cuboid; a round body is a convex hull of 16 sides, as in the Babylon.js
// sample, and keeps the mass properties of the cylinder. The bodies have no
// damping and do not fall asleep.
function createBody(options) {
    const size = options.size;
    const position = toEngine(options.position);
    const description = (options.mass > 0 ? RAPIER.RigidBodyDesc.dynamic() : RAPIER.RigidBodyDesc.fixed())
        .setTranslation(position.x, position.y, position.z)
        .setRotation(options.rotation || { x: 0, y: 0, z: 0, w: 1 })
        .setCanSleep(false)
        .setLinearDamping(0)
        .setAngularDamping(0);
    const body = world.createRigidBody(description);
    const collider = options.round
        ? RAPIER.ColliderDesc.convexHull(new Float32Array(prismPoints(size[0] / 2, size[1], 16)))
        : RAPIER.ColliderDesc.cuboid(size[0] / 2, size[1] / 2, size[2] / 2);
    collider.setFriction(options.friction).setRestitution(0)
        .setCollisionGroups(((options.group & 0xffff) << 16) | (options.mask & 0xffff));
    if (options.mass > 0) {
        const x = size[0] * size[0];
        const y = size[1] * size[1];
        const z = size[2] * size[2];
        const inertia = options.round
            ? [(3 * x / 4 + y) / 12, x / 8, (3 * x / 4 + y) / 12]
            : [(y + z) / 12, (x + z) / 12, (x + y) / 12];
        collider.setMassProperties(options.mass, { x: 0, y: 0, z: 0 },
            { x: inertia[0] * options.mass, y: inertia[1] * options.mass, z: inertia[2] * options.mass },
            { x: 0, y: 0, z: 0, w: 1 });
    }
    world.createCollider(collider, body);
    const mesh = options.round
        ? Rn.MeshHelper.createCylinder(app.engine, {
            radiusBottom: size[0] / 2, radiusTop: size[0] / 2, height: size[1], radialSegments: 48,
            material: options.material
        })
        : createMesh(app.engine, { type: 'box', size: { x: size[0], y: size[1], z: size[2] }, material: options.material });
    setEntityPose(mesh, body);
    entities[0].push(mesh);
    const shape = options.round
        ? linesEntity(prismLines(size[0] / 2, size[1], 16), materials.shape)
        : createMesh(app.engine, { type: 'box', size: { x: size[0], y: size[1], z: size[2] }, material: materials.shape });
    setEntityPose(shape, body);
    entities[0].push(shape);
    shapes.push({ entity: shape, body: body });
    return { name: options.name, body: body, mesh: mesh, shape: shape, mass: options.mass };
}

// The arm at the joint angles `angles`: a Rapier body for every body of the
// arm model, revolute impulse joints without a motor between the links, and
// fixed joints in the hand, as in the Impedance Control sample.
function createArm(angles) {
    const boxes = ArmModel.boxes(angles);
    const frames = ArmModel.forward(angles).frames;
    const bodies = ArmModel.bodies.map(function (body, index) {
        const record = createBody({
            name: body.name, size: body.size, round: body.round, mass: body.mass, friction: 0.5,
            position: boxes[index].center, rotation: mirrorRotation(toQuaternion(boxes[index].rotation)),
            material: materials[body.name], group: 1 << body.group,
            mask: OBSTACLE_GROUP | ArmModel.touches[body.group].reduce(function (mask, group) {
                return mask | 1 << group;
            }, 0)
        });
        record.group = body.group;
        record.frame = body.frame;
        record.colour = body.color;
        record.alarm = false;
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
        const r = frames[index].rotation;
        // The axis of the joint is Y or Z of the frame of the joint. An axis
        // mirrors as a rotation axis does, so the angle of the Rapier joint
        // is the joint angle of the arm model.
        const axis = spec.axis === 'y' ? [r[1], r[4], r[7]] : [r[2], r[5], r[8]];
        const hinge = createHinge(world, {
            bodyA: parent.body, bodyB: child.body,
            position: toEngine(frames[index].position),
            axis: { x: -axis[0], y: -axis[1], z: axis[2] },
            limitMin: spec.min, limitMax: spec.max
        });
        // No motor: the joint passes on the torques of the controller.
        hinge.joint.configureMotorVelocity(0, 0);
        hinge.joint.setMotorMaxForce(0);
        return {
            spec: spec, joint: hinge.joint, parent: parent, child: child, torque: 0,
            // The axis in the frame of the parent body.
            axis: rotateVector({ x: -axis[0], y: -axis[1], z: axis[2] }, quaternionInverse(parent.body.rotation()))
        };
    });
    const fixed = [];
    const lock = function (parentName, childName) {
        const parent = byName(parentName);
        const child = byName(childName);
        fixed.push(createFixed(world, { bodyA: parent.body, bodyB: child.body, position: child.body.translation() }));
    };
    lock('wrist-roll-link', 'tool-flange');
    lock('tool-flange', 'gripper-palm');
    lock('gripper-palm', 'finger-left');
    lock('gripper-palm', 'finger-right');
    return { bodies: bodies, joints: joints, fixed: fixed, tool: byName('tool-flange'), torques: [0, 0, 0, 0, 0, 0] };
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
// on a prismatic joint of a fixed stand. A spring holds it in place: a force
// of stiffness * how far it is pushed, less a damping, which control() puts
// on the body in every step. What the spring takes is the force on the pad.
// A pad that slides up and down is also held against its weight. The stand
// and the pad are turned alike, so the axis of the joint, which Rapier takes
// in the frames of both bodies, is the same in both.
function createPad(spec) {
    const yaw = spec.yaw === undefined ? null : Math.PI + spec.yaw * DEG;
    const turn = yaw === null ? { x: 0, y: 0, z: 0, w: 1 }
        : mirrorRotation({ x: 0, y: Math.sin(yaw / 2), z: 0, w: Math.cos(yaw / 2) });
    const stand = createBody({
        name: spec.name + '-stand', size: spec.stand.size, mass: 0, friction: 0.5, position: spec.stand.center, rotation: turn,
        material: materials.stand, group: OBSTACLE_GROUP, mask: 0x3f
    });
    const record = createBody({
        name: spec.name, size: spec.size, mass: P.spring.mass, friction: 0.4, position: spec.center, rotation: turn,
        material: materials.pad, group: OBSTACLE_GROUP, mask: 0x3f
    });
    const local = rotateVector(toEngine(spec.axis), quaternionInverse(turn));
    const data = RAPIER.JointData.prismatic(localPoint(stand.body, toEngine(spec.center)), { x: 0, y: 0, z: 0 }, local);
    data.limitsEnabled = true;
    data.limits = [-P.spring.travel, P.spring.travel];
    const slide = world.createImpulseJoint(data, stand.body, record.body, true);
    slide.setLimits(-P.spring.travel, P.spring.travel);
    slide.setContactsEnabled(false);
    return {
        spec: spec, name: spec.name, link: spec.link, record: record, body: record.body, mesh: record.mesh, stand: stand, slide: slide,
        axis: spec.axis.slice(), rest: spec.center.slice(), shift: 0, speed: 0, force: 0, peak: 0, touched: null
    };
}

function freshStats() {
    return { marks: {}, events: [], peakShare: [0, 0, 0, 0, 0, 0], fastest: 0, saturated: 0 };
}

function createWorld() {
    // The world has the gravity of the arm model. Rapier keeps the speed of a
    // slow body in a joint, so the weak gravity of the Babylon.js sample, which
    // every body took a million times over, is not needed (see the Impedance
    // Control sample of this stack).
    world = new RAPIER.World({ x: 0, y: -ArmDynamics.G, z: 0 });
    world.timestep = TIME_STEP;
    world.integrationParameters.contact_natural_frequency = CONTACT_FREQUENCY;
    world.integrationParameters.numSolverIterations = SOLVER.iterations;
    world.integrationParameters.numInternalPgsIterations = SOLVER.pgs;
    entities = [[], []];
    shapes = [];
    hooks = [];
    const floorBody = world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(0, -0.05, 0));
    world.createCollider(RAPIER.ColliderDesc.cuboid(5, 0.05, 5).setFriction(0.8).setRestitution(0)
        .setCollisionGroups((OBSTACLE_GROUP << 16) | 0x3f), floorBody);
    shapes.push({ entity: floorShape, body: floorBody });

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
    fixtures = [floorBody];
    pads.forEach(function (pad) { fixtures.push(pad.stand.body, pad.body); });

    display = createDisplay();

    task = new CollisionTask({ begin: beginStep, finish: finishStep, trouble: stepTrouble, mark: markStep, ended: programEnded });
    stage.setView(scenarioSettings().camera);
    refreshEntities(app, staticEntities.concat(entities[0]));
    overlayPass.clearEntities();
    overlayPass.addEntities(entities[1]);
}

function getJointAngle(joint) {
    const relative = quaternionMultiply(quaternionInverse(joint.parent.body.rotation()), joint.child.body.rotation());
    const projection = relative.x * joint.axis.x + relative.y * joint.axis.y + relative.z * joint.axis.z;
    const angle = 2 * Math.atan2(projection, relative.w);
    return Math.atan2(Math.sin(angle), Math.cos(angle)) / DEG;
}

function measuredAngles() {
    return arm.joints.map(getJointAngle);
}

// The axis of a joint in Rapier.
function jointAxis(joint) {
    return rotateVector(joint.axis, joint.parent.body.rotation());
}

// What the controller and the observer read of the joints, as encoders give
// it: the angles, and the rates (rad/s) as the change of the angles from step
// to step, behind a low-pass filter of 4 ms. As in the Impedance Control
// sample, the angular velocity that Rapier has for a body is not used, and the
// filter leaves the motion of the arm as a whole: the impulse joints of
// Rapier pass a torque on to the arm over a few steps.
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

// The tool point that Rapier has, in the frame of the arm model.
function physicalTool() {
    const body = arm.tool.body;
    const t = body.translation();
    const offset = rotateVector({ x: 0, y: 0.08, z: 0 }, body.rotation());
    return fromEngine({ x: t.x + offset.x, y: t.y + offset.y, z: t.z + offset.z });
}

// A point given in the frame of a body of the arm (Babylon.js frame), where
// Rapier has it now, in the frame of the arm model.
function bodyPoint(record, at) {
    const t = record.body.translation();
    const offset = rotateVector(toEngine(at), record.body.rotation());
    return fromEngine({ x: t.x + offset.x, y: t.y + offset.y, z: t.z + offset.z });
}

function armBody(name) {
    return arm.bodies.find(function (body) { return body.name === name; });
}

// A torque on a joint for the next step: it turns the body beyond the joint
// one way and the body before it the other way. A force or a torque that is
// added to a body of Rapier stays until it is taken away; control() takes
// them all away before each step.
function addJointTorque(joint, torque) {
    const vector = scale(jointAxis(joint), torque);
    joint.child.body.addTorque(vector, true);
    if (joint.parent.mass > 0) {
        joint.parent.body.addTorque(scale(vector, -1), true);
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

// Where the pads are, and the force on each: how far its spring is pushed.
// The pads are read with the joints, before the detection, so a touch and its
// detection that the same step of Rapier brings are both seen in that tick.
// The Babylon.js sample reads the pads after the detection, which made no
// difference with Havok, where the post took two steps to move; in Rapier the
// hand hits the post within one step (0.34 mm in the first, at 0.78 m/s),
// and the residuals jump in the same step.
function readPads(dt) {
    for (const pad of pads) {
        const at = fromEngine(pad.body.translation());
        const shift = (at[0] - pad.rest[0]) * pad.axis[0] + (at[1] - pad.rest[1]) * pad.axis[1] + (at[2] - pad.rest[2]) * pad.axis[2];
        // The speed from where the pad was a step ago, as in the Babylon.js
        // sample.
        pad.speed = (shift - pad.shift) / dt;
        pad.shift = shift;
        pad.force = P.spring.stiffness * Math.abs(shift);
        pad.peak = Math.max(pad.peak, pad.force);
        if (pad.force > TOUCH_FORCE && pad.touched === null) {
            pad.touched = physicsTicks * TIME_STEP;
        }
    }
}

// The springs of the pads: a force of stiffness * how far each is pushed,
// less a damping. A pad that slides up and down is held against its weight.
function pushPads() {
    for (const pad of pads) {
        const along = -P.spring.stiffness * pad.shift - P.spring.damping * pad.speed;
        const force = [pad.axis[0] * along, pad.axis[1] * along + P.spring.mass * ArmDynamics.G * Math.abs(pad.axis[1]), pad.axis[2] * along];
        pad.body.addForce(toEngine(force), true);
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

// One step of the controller and the observer, before each step of Rapier.
function control(dt) {
    // The forces and torques of the step before are taken away.
    for (const body of arm.bodies) {
        if (body.mass > 0) {
            body.body.resetForces(true);
            body.body.resetTorques(true);
        }
    }
    for (const pad of pads) {
        pad.body.resetForces(true);
        pad.body.resetTorques(true);
    }
    const joints = readJoints(dt);
    const angles = joints.angles;
    const rates = joints.rates;
    readPads(dt);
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
        point = bodyPoint(push.body, push.at);
        push.body.body.addForceAtPoint(toEngine(push.force), toEngine(point), true);
        force = push.force.slice();
        estimate = CollisionObserver.forceAt(angles, point, push.body.frame, observer.residual);
    }
    const result = mode === 'float' ? CollisionObserver.float(angles, TORQUE_LIMITS)
        : CollisionObserver.control(angles, rates, wanted, P.servo.omega, P.servo.ratio, TORQUE_LIMITS);
    arm.joints.forEach(function (joint, i) { applyTorque(joint, result.torques[i]); });
    arm.torques = result.torques.slice();
    pushPads();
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

// One tick: the controller and the observer, then a step of Rapier.
function stepPhysics(dt) {
    control(dt);
    for (const hook of hooks) {
        hook();
    }
    world.step();
}

function nextStage() {
    if (!resetPending) {
        return;
    }
    const index = DEMO_SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    scenario = DEMO_SCENARIOS[(index + 1) % DEMO_SCENARIOS.length].key;
    resetSimulation(true);
}

// A sign for a number in the scene: an HTML label over the canvas that is
// 0.4 m wide where it stands, as the signs of the Babylon.js sample, which
// turn to the camera.
function createSign(element) {
    element.hidden = true;
    return { element: element, caption: element.querySelector('span'), value: element.querySelector('b'),
        position: null, visible: false, written: '' };
}

// Writes a sign: a small line that says what the number is, and the number.
function writeSign(sign, caption, value, colour) {
    const written = caption + '|' + value + '|' + colour;
    if (sign.written === written) {
        return;
    }
    sign.written = written;
    sign.caption.textContent = caption;
    sign.value.textContent = value;
    sign.element.style.borderLeftColor = colour;
}

// Where a point of the scene (in Rhodonite) is on the canvas, in pixels, and
// how many pixels a metre is there; null behind the camera.
function project(point) {
    const camera = stage.camera.getCamera();
    const eye = stage.camera.position;
    const forward = camera.direction;
    const length = Math.hypot(forward.x, forward.y, forward.z);
    const f = { x: forward.x / length, y: forward.y / length, z: forward.z / length };
    let right = { x: -f.z, y: 0, z: f.x };
    const rightLength = Math.hypot(right.x, right.y, right.z);
    right = { x: right.x / rightLength, y: right.y / rightLength, z: right.z / rightLength };
    const up = { x: right.y * f.z - right.z * f.y, y: right.z * f.x - right.x * f.z, z: right.x * f.y - right.y * f.x };
    const d = { x: point.x - eye.x, y: point.y - eye.y, z: point.z - eye.z };
    const depth = d.x * f.x + d.y * f.y + d.z * f.z;
    if (depth < 0.05) {
        return null;
    }
    const bounds = canvas.getBoundingClientRect();
    const half = Math.tan(camera.fovy * DEG / 2) * depth;
    const pixels = bounds.height / 2 / half;
    return {
        x: bounds.width / 2 + (d.x * right.x + d.y * right.y + d.z * right.z) * pixels,
        y: bounds.height / 2 - (d.x * up.x + d.y * up.y + d.z * up.z) * pixels,
        pixels: pixels
    };
}

function placeSign(sign) {
    const at = sign.visible && sign.position ? project(toEngine(sign.position)) : null;
    sign.element.hidden = !at;
    if (at) {
        const factor = SIGN.width * at.pixels / SIGN.pixels;
        sign.element.style.transform = 'translate(' + at.x.toFixed(1) + 'px, ' + at.y.toFixed(1) + 'px) scale(' +
            factor.toFixed(4) + ') translate(-50%, -50%)';
    }
}

// An arrow that ends on a point, drawn over the arm, with a sign.
function createArrow(material, element, hex) {
    const shaft = createMesh(app.engine, { type: 'cylinder', radius: 0.015, height: 1, radialSegments: 16, material: material });
    const head = Rn.MeshHelper.createCylinder(app.engine, {
        radiusBottom: 0.0375, radiusTop: 0.0001, height: ARROW.head, radialSegments: 24, material: material
    });
    entities[1].push(shaft, head);
    setVisible(shaft, false);
    setVisible(head, false);
    return { shaft: shaft, head: head, visible: false, sign: createSign(element), hex: hex, point: null, direction: null, length: 0 };
}

// Shows an arrow for a force at a point (frame of the arm model), or hides
// it. `side` moves its sign; `aside` moves the arrow off the point, across
// its direction (m).
function showArrow(arrow, point, force, caption, side, aside) {
    const size = force ? Math.hypot(force[0], force[1], force[2]) : 0;
    const visible = size > 1e-6;
    arrow.visible = visible;
    arrow.sign.visible = visible;
    setVisible(arrow.shaft, visible);
    setVisible(arrow.head, visible);
    if (!visible) {
        return;
    }
    const direction = force.map(function (value) { return value / size; });
    const length = Math.max(ARROW.least, size * ARROW.scale);
    const across = unit(cross(direction, Math.abs(direction[1]) > 0.9 ? [1, 0, 0] : [0, 1, 0]));
    // The arrow ends on the point, as a push does.
    const start = point.map(function (value, k) { return value - direction[k] * length + across[k] * (aside || 0); });
    const along = function (metres) {
        return toEngine(start.map(function (value, k) { return value + direction[k] * metres; }));
    };
    const turn = alignFromY(toEngine(direction));
    arrow.point = point.slice();
    arrow.direction = direction;
    arrow.length = length;
    setPose(arrow.shaft, along((length - ARROW.head) / 2), turn);
    setScale(arrow.shaft, 1, length - ARROW.head, 1);
    setPose(arrow.head, along(length - ARROW.head / 2), turn);
    arrow.sign.position = point.map(function (value, k) { return value - direction[k] * (length + 0.12) + side[k]; });
    writeSign(arrow.sign, caption, size.toFixed(0) + ' N', arrow.hex);
}

// What is drawn to show the forces and the link that was found. None of it
// is a body of Rapier.
function createDisplay() {
    const result = {};
    result.push = createArrow(materials.blue, document.getElementById('push-sign'), '#1d4ed8');
    result.estimate = createArrow(materials.red, document.getElementById('estimate-sign'), '#dc2626');
    result.padSigns = [0, 1, 2].map(function (i) { return createSign(document.getElementById('pad-sign-' + i)); });
    result.padSigns.forEach(function (sign, i) { sign.visible = i < pads.length; });
    result.highlighted = null;
    highlight(-1, result);
    return result;
}

// The link that the observer found is drawn red until the reaction ends.
function highlight(joint, target) {
    const view = target || display;
    if (view.highlighted === joint) {
        return;
    }
    view.highlighted = joint;
    for (const body of arm.bodies) {
        body.alarm = joint >= 0 && body.frame === joint;
        paint(materials[body.name], body.alarm ? ALARM_COLOUR : body.colour);
    }
}

function updateDisplay() {
    const c = control1;
    showArrow(display.push, c && c.point ? c.point : [0, 0, 0], c ? c.push : null, 'push', [0, 0.12, 0]);
    // The force that the observer finds is drawn beside the push.
    showArrow(display.estimate, c && c.point ? c.point : [0, 0, 0], c ? c.estimate : null, 'found', [0, -0.12, 0], 0.07);
    const eye = fromEngine(stage.camera.position);
    pads.forEach(function (pad, i) {
        const sign = display.padSigns[i];
        // Beside the stand, on the side of the camera, where the arm does not cover it.
        const stand = pad.spec.stand.center;
        const toCamera = unit([eye[0] - stand[0], 0, eye[2] - stand[2]]);
        sign.position = [stand[0] + toCamera[0] * SIGN_DISTANCE, stand[1], stand[2] + toCamera[2] * SIGN_DISTANCE];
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

// The meshes and wireframes where Rapier has the bodies, the readouts and the
// signs, and a frame.
function draw() {
    for (const body of arm.bodies) {
        setEntityPose(body.mesh, body.body);
    }
    for (const pad of pads) {
        setEntityPose(pad.mesh, pad.body);
    }
    for (const shape of shapes) {
        setEntityPose(shape.entity, shape.body);
    }
    updateReadouts();
    placeSign(display.push.sign);
    placeSign(display.estimate.sign);
    display.padSigns.forEach(placeSign);
    render(app);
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
    stepPhysics(TIME_STEP);
    draw();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const shape of shapes) {
        setVisible(shape.entity, visible);
    }
}

// A new world. The Auto Demo keeps its count of programs from stage to stage.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
    }
    app.renderPass.clearEntities();
    overlayPass.clearEntities();
    entities.forEach(function (list) { disposeEntities(app.engine, list); });
    world.free();
    loop.reset();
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

function createStaticScene() {
    staticEntities.push(createMesh(app.engine, {
        type: 'box', size: { x: 10, y: 0.10, z: 10 }, position: { x: 0, y: -0.05, z: 0 }, material: materials.floor
    }));
    // The floor is a physics shape too.
    floorShape = createMesh(app.engine, {
        type: 'box', size: { x: 10, y: 0.10, z: 10 }, position: { x: 0, y: -0.05, z: 0 }, material: materials.shape
    });
    staticEntities.push(floorShape);
    for (let i = -5; i <= 5; i++) {
        staticEntities.push(createMesh(app.engine, {
            type: 'box', size: { x: 0.008, y: 0.004, z: 10 }, position: { x: i, y: 0.002, z: 0 }, material: materials.grid
        }));
        staticEntities.push(createMesh(app.engine, {
            type: 'box', size: { x: 10, y: 0.004, z: 0.008 }, position: { x: 0, y: 0.002, z: i }, material: materials.grid
        }));
    }
}

function counts() {
    return {
        bodies: world.bodies.len(),
        colliders: world.colliders.len(),
        impulseJoints: world.impulseJoints.len(),
        entities: staticEntities.length + entities.reduce(function (sum, list) { return sum + list.length; }, 0),
        shapes: shapes.filter(function (shape) { return shape.entity.getSceneGraph().isVisible; }).length
    };
}

// The state and functions that tests/rhodonite-rapier/collision_detection.js
// uses. Positions, forces and points are in the frame of the Babylon.js
// sample, as arrays, unless they belong to Rapier or Rhodonite.
window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    ARROW: ARROW,
    DEFAULTS: DEFAULTS,
    SCENARIOS: SCENARIOS,
    DEMO_SCENARIOS: DEMO_SCENARIOS,
    TORQUE_LIMITS: TORQUE_LIMITS,
    CONTACT_FREQUENCY: CONTACT_FREQUENCY,
    SOLVER: SOLVER,
    P: P,
    RAPIER: RAPIER,
    Rn: Rn,
    RHODONITE_VERSION: RHODONITE_VERSION,
    RAPIER_VERSION: RAPIER_VERSION,
    get app() { return app; },
    get world() { return world; },
    get stage() { return stage; },
    get arm() { return arm; },
    get pads() { return pads; },
    get fixtures() { return fixtures; },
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
    get hooks() { return hooks; },
    get settings() { return settings; },
    set settings(value) { settings = value; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get renderer() { return app.renderer; },
    toEngine: toEngine,
    fromEngine: fromEngine,
    project: project,
    step: function () { stepPhysics(TIME_STEP); },
    setDemo: setDemo,
    resetSimulation: resetSimulation,
    setPhysicsShapes: setPhysicsShapes,
    runProgram: runProgram,
    freshStats: freshStats,
    thresholds: thresholds,
    measuredAngles: measuredAngles,
    physicalTool: physicalTool,
    jointAxis: jointAxis,
    addJointTorque: addJointTorque,
    updateReadouts: updateReadouts,
    setPaused: setPaused,
    stepOnce: stepOnce,
    nextStage: nextStage,
    scenarioSettings: scenarioSettings,
    draw: draw,
    counts: counts,
    advanceFrame: function (milliseconds) {
        const wasRunning = loop.running;
        loop.start();
        if (!paused) {
            loop.advance(milliseconds / 1000);
        }
        if (!wasRunning) {
            loop.stop();
        }
    },
    stopLoop: function () {
        manualMode = true;
        loop.stop();
    },
    startLoop: function () {
        manualMode = false;
        loop.start();
    }
};

async function init() {
    await loadRapier();
    app = await createApp(canvas, new URLSearchParams(location.search).get('renderer') || 'auto');
    stage = createOrbitStage(scenarioSettings().camera);
    overlayPass = new Rn.RenderPass(app.engine);
    overlayPass.toClearColorBuffer = false;
    overlayPass.toClearDepthBuffer = true;
    app.expression.addRenderPasses([overlayPass]);
    createMaterials();
    createStaticScene();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    createWorld();
    setupControls();
    document.getElementById('status').textContent = app.renderer + ' | Rhodonite ' + RHODONITE_VERSION +
        ' | Rapier ' + RAPIER_VERSION + ' | Physics: 960 Hz';
    document.getElementById('controls').disabled = false;
    app.engine.startRenderLoop(function (time) {
        try {
            if (lastFrameTime === 0) {
                lastFrameTime = time;
            }
            const delta = Math.min((time - lastFrameTime) / 1000, 0.1);
            lastFrameTime = time;
            if (!manualMode && !paused) {
                loop.advance(delta);
            }
            draw();
        } catch (error) {
            reportError(error);
        }
    });
}

init().catch(reportError);
