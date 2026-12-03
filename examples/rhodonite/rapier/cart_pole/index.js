import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    DEG, FixedStepLoop, RAPIER_VERSION, RHODONITE_VERSION, createApp, createMaterial, createMesh, createStage,
    disposeEntities, loadRapier, localPoint, mirrorPoint, refreshEntities, render, rotateVector, setEntityPose
} from '../rhodonite-rapier-common.js?v=20261202b';

// The controller and Rapier step 960 times a second, as in the Babylon.js
// sample, so that the LQR (made for one step) and the delays (counted in
// steps) are those of that sample. Rapier itself would not need it: the free
// swing of 15 degrees loses 0.021 degrees in 6 s at 240 steps a second, 0.007
// at 480 and none at 960 (it gains 0.002), and its period is within 6e-6 of
// the equations at each rate. Havok loses 1.15, 0.59 and 0.30 degrees.
const TIME_STEP = 1 / 960;
const Model = CartPoleModel;
const Ctl = CartPoleController;
const P = CartPolePrograms;
// Rapier does not slow slow bodies in joints, so the world has the gravity of
// the model and every body takes it once. The Babylon.js sample has a world
// with a millionth of gravity and bodies that take it a million times over,
// because Havok slows slow bodies in joints. With that trick the free swing
// of Rapier has the same period to 1e-6 s and the same swing to 0.0001
// degrees, and a pole let go 0.1 degrees from the top falls to 30 degrees in 1.2115 s
// either way, as the equations say. The test sets this to 1e6 to show it.
let gravityScale = 1;
// The weights of the LQR on the angle of the pole and on the rates, and on
// the force. The weight on the cart position is a setting.
const ANGLE_WEIGHT = 100;
const RATE_WEIGHTS = [1, 1];
const FORCE_WEIGHT = 0.1;
// Push the Pole gives a push of this much across the top of the pole (N s).
const MANUAL_PUSH = 0.1;
// The pole is this far in front of the cart (m): from the middle of the cart
// to the middle of the pole, toward the camera (in the frame of the
// Babylon.js sample).
const POLE_OFFSET = -0.1;
const CART_GROUP = 1;
const STOP_GROUP = 2;
const POLE_GROUP = 4;
// The lines of the collision shapes are drawn at this share of their colour.
const SHAPE_ALPHA = 0.3;
// The arrow of the motor is this long for every newton (m), and a push is
// drawn for this long (s).
const ARROW = { scale: 0.02, head: 0.07, pushSeconds: 0.35, pushLength: 0.35 };
const DEMO_START_SECONDS = 0.5;
const DEMO_PAUSE_SECONDS = 2.5;
const DEFAULTS = { limit: Model.forceLimit, weight: 10, delay: 0 };
const SCENARIOS = [
    { key: 'free', name: 'Free swing', plan: P.free,
        say: 'No motor: the pole swings, and the cart swings the other way.',
        label: 'Stage 1: free swing. The motor is off and the pole hangs 15 degrees off. The cart is free on its track, so it moves against the pole, and the swing is quicker than with a fixed hinge.' },
    { key: 'balance', name: 'Balance', plan: P.balance, ghost: true,
        say: 'From 5 degrees the LQR stands the pole up. The grey pole is the linear model.',
        label: 'Stage 2: balance. The pole starts 5 degrees off the top. The LQR drives the cart under it and brings it up, as the linear model (grey) says it should.' },
    { key: 'push', name: 'Pushes', plan: P.push,
        say: 'Pushes on the top of the pole: the cart runs under it. The last push is too big.',
        label: 'Stage 3: pushes. Pushes of 0.05, 0.10 and 0.14 N s on the top of the pole: the cart runs under it, and the motor reaches its limit. A push of 0.3 N s is more than 20 N can make up for, and the pole falls.' },
    { key: 'move', name: 'Move', plan: P.move, ghost: true,
        say: 'To go right with the pole up, the cart first has to go left.',
        label: 'Stage 4: move. The cart goes to +0.6 m, to -0.6 m and back with the pole up. Each time it first goes the wrong way, so that the pole leans the way it is going.' },
    { key: 'swing', name: 'Swing-up', plan: P.swing,
        say: 'From hanging down: the cart pumps energy into the pole, and the LQR catches it at the top.',
        label: 'Stage 5: swing-up. The pole hangs straight down. The cart moves with the swing to give the pole the energy it needs to reach the top, and the LQR catches it there.' },
    { key: 'delay', name: 'Delay', plan: P.delay,
        say: 'The controller sees the pole later and later. At 80 ms it cannot hold it.',
        label: 'Stage 6: delay. The controller sees the state 20, 40, 50 and 80 ms late, with the same small push each time. The longer the delay, the longer the pole rings; the linear model stands no more than about 60 ms, and at 80 ms the pole falls.' }
];
const DEMO_SCENARIOS = SCENARIOS;

const canvas = document.getElementById('c');
// Entities that stay from world to world: the floor, its shape and the grid.
const staticEntities = [];
let app;
let stage;
let materials;
let floorShape;
let loop;
// The render pass of the arrows, which are drawn over the bodies.
let overlayPass;
let world;
// Entities of the world: [0] the main pass, [1] the arrows.
let entities;
let shapes;
let rig;
let fixtures;
let controller;
let task;
let scenario = 'free';
let autoDemo = true;
let paused = false;
let shapesVisible = true;
let modelVisible = true;
let physicsTicks = 0;
let demoWait = 0;
let resetPending = false;
// Programs of the Auto Demo that ended well and badly, since the last Reset.
let runs = { done: 0, failed: 0 };
let settings = Object.assign({}, DEFAULTS);
let pendingPush = 0;
let lastPush;
let prediction;
let stats;
let display;
let reading;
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

// A point of the frame of the Babylon.js sample in Rapier and Rhodonite, and
// back.
function toEngine(point) {
    return mirrorPoint({ x: point[0], y: point[1], z: point[2] });
}

function fromEngine(vector) {
    return [vector.x, vector.y, -vector.z];
}

// A turn by `angle` (rad) about -Z of the Babylon.js frame, the way the pole
// leans to +X, in Rapier. Mirrored in Z, a turn about Z stays a turn about Z.
function leanRotation(angle) {
    return { x: 0, y: 0, z: Math.sin(-angle / 2), w: Math.cos(angle / 2) };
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

function createMaterials() {
    const engine = app.engine;
    materials = {
        floor: createMaterial(engine, '#8c96a3', { shadow: true }),
        grid: createMaterial(engine, '#a3b1c2', { lighting: false }),
        shape: createMaterial(engine, '#ff2bd6', { wireframe: true, opacity: SHAPE_ALPHA }),
        rail: createMaterial(engine, '#7b8794'),
        post: createMaterial(engine, '#5f6b7a'),
        stop: createMaterial(engine, '#c2410c'),
        cart: createMaterial(engine, '#2f6fb3'),
        pole: createMaterial(engine, '#e08a1e'),
        wheel: createMaterial(engine, '#334155'),
        marks: createMaterial(engine, '#334155', { lighting: false }),
        force: createMaterial(engine, '#1d4ed8', { lighting: false }),
        push: createMaterial(engine, '#dc2626', { lighting: false }),
        wanted: createMaterial(engine, '#16a34a', { lighting: false }),
        ghost: createMaterial(engine, '#475569', { opacity: 0.35 })
    };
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

// The bodies and joints of the rig in a Rapier world `target`, with the pole
// `start` degrees from straight up: the track, its end stops, the cart on a
// prismatic joint and the pole on a revolute joint, both impulse joints as in
// the other samples of this stack (the multibody joints of rapier.js have no
// motor, and these two joints need none, but the rig is the same as the
// Havok rig this way). A moving body has no damping of its own and takes
// gravity `gravityScale` times over. It does not fall asleep: with sleeping
// allowed, a pole that swung 1 degree under the track (0.09 rad/s at most)
// went to sleep after 0.5 s and stayed 0.88 degrees off. Its moments of inertia
// are those of its box. The pole is held where it starts (kinematic) unless
// `options.held` is false. `options` may also give `gravityScale` and
// `canSleep`; the page does not, the measurements of the engine notes do.
function buildRig(target, start, options) {
    const choice = options || {};
    const factor = choice.gravityScale === undefined ? gravityScale : choice.gravityScale;
    const height = Model.track.height;
    const cartSize = Model.cart.size;
    const railLength = 2 * (Model.track.travel + cartSize[0] / 2) + 0.5;
    const parts = [];
    const add = function (name, size, center, mass, group, mask, material, rotation) {
        const position = toEngine(center);
        const description = (mass > 0 ? RAPIER.RigidBodyDesc.dynamic() : RAPIER.RigidBodyDesc.fixed())
            .setTranslation(position.x, position.y, position.z)
            .setRotation(rotation || { x: 0, y: 0, z: 0, w: 1 })
            .setCanSleep(Boolean(choice.canSleep))
            .setLinearDamping(0)
            .setAngularDamping(0)
            .setGravityScale(factor);
        const body = target.createRigidBody(description);
        const collider = RAPIER.ColliderDesc.cuboid(size[0] / 2, size[1] / 2, size[2] / 2)
            .setFriction(0.4).setRestitution(0)
            .setCollisionGroups(((group & 0xffff) << 16) | (mask & 0xffff));
        if (mass > 0) {
            const x = size[0] * size[0];
            const y = size[1] * size[1];
            const z = size[2] * size[2];
            collider.setMassProperties(mass, { x: 0, y: 0, z: 0 },
                { x: mass * (y + z) / 12, y: mass * (x + z) / 12, z: mass * (x + y) / 12 }, { x: 0, y: 0, z: 0, w: 1 });
        }
        target.createCollider(collider, body);
        const part = { name: name, body: body, size: size, mass: mass, material: material };
        parts.push(part);
        return part;
    };
    const rail = add('rail', [railLength, 0.04, 0.06], [0, height - cartSize[1] / 2 - 0.02, 0], 0, STOP_GROUP, 0, 'rail');
    const statics = [rail];
    for (const side of [-1, 1]) {
        statics.push(add('post', [0.06, height - 0.08, 0.06], [side * (railLength / 2 - 0.04), (height - 0.08) / 2, 0.05],
            0, STOP_GROUP, 0, 'post'));
        // An end stop on the track: the cart runs into it.
        statics.push(add('stop', [0.06, 0.14, 0.18], [side * (Model.track.travel + cartSize[0] / 2 + 0.03), height, 0],
            0, STOP_GROUP, CART_GROUP, 'stop'));
    }
    const cart = add('cart', cartSize, [0, height, 0], Model.cart.mass, CART_GROUP, STOP_GROUP, 'cart');
    // The slider: the cart moves along X on the rail and cannot turn. Its
    // limits are wider than the end stops, which are what stops the cart.
    const slideData = RAPIER.JointData.prismatic(localPoint(rail.body, toEngine([0, height, 0])), { x: 0, y: 0, z: 0 },
        { x: 1, y: 0, z: 0 });
    slideData.limitsEnabled = true;
    slideData.limits = [-railLength / 2, railLength / 2];
    const slide = target.createImpulseJoint(slideData, rail.body, cart.body, true);
    slide.setLimits(-railLength / 2, railLength / 2);
    slide.setContactsEnabled(false);
    const theta = start * DEG;
    const hinge = [0, height, POLE_OFFSET];
    const half = Model.half;
    // The pole touches nothing.
    const pole = add('pole', [Model.pole.width, Model.pole.length, Model.pole.width],
        [half * Math.sin(theta), height + half * Math.cos(theta), POLE_OFFSET], Model.pole.mass, POLE_GROUP, 0, 'pole',
        leanRotation(theta));
    // The hinge: the pole turns freely about Z on the front of the cart. Z is
    // Z in the frames of both bodies, as the pole is turned about Z.
    const turnData = RAPIER.JointData.revolute(localPoint(cart.body, toEngine(hinge)), localPoint(pole.body, toEngine(hinge)),
        { x: 0, y: 0, z: 1 });
    const turn = target.createImpulseJoint(turnData, cart.body, pole.body, true);
    turn.setContactsEnabled(false);
    const result = {
        cart: cart, pole: pole, statics: statics, parts: parts, joints: [slide, turn], slide: slide, turn: turn,
        theta: theta, raw: theta, x: 0, rates: [0, 0], first: true, held: false
    };
    if (choice.held !== false) {
        // The pole is held where it starts until a program starts or it is
        // pushed (release): a body that Rapier does not move.
        pole.body.setBodyType(RAPIER.RigidBodyType.KinematicPositionBased, true);
        result.held = true;
    }
    return result;
}

// The rig of the page: the bodies of buildRig with their meshes and the
// wireframes of their shapes, and the wheels and the pin of the hinge, drawn
// only.
function createRig(start) {
    const result = buildRig(world, start);
    for (const part of result.parts) {
        const size = { x: part.size[0], y: part.size[1], z: part.size[2] };
        part.mesh = createMesh(app.engine, { type: 'box', size: size, material: materials[part.material] });
        setEntityPose(part.mesh, part.body);
        entities[0].push(part.mesh);
        const shape = createMesh(app.engine, { type: 'box', size: size, material: materials.shape });
        setEntityPose(shape, part.body);
        entities[0].push(shape);
        shapes.push({ entity: shape, body: part.body });
    }
    const cartSize = Model.cart.size;
    // A wheel turned onto Z, and where it is on the cart (Babylon.js frame).
    result.trim = [];
    const across = { x: Math.SQRT1_2, y: 0, z: 0, w: Math.SQRT1_2 };
    for (const x of [-0.1, 0.1]) {
        for (const z of [-0.05, 0.05]) {
            const wheel = Rn.MeshHelper.createCylinder(app.engine, {
                radiusBottom: 0.025, radiusTop: 0.025, height: 0.02, radialSegments: 20, material: materials.wheel
            });
            entities[0].push(wheel);
            result.trim.push({ entity: wheel, offset: [x, -cartSize[1] / 2 + 0.005, z * 1.7], rotation: across });
        }
    }
    const pin = Rn.MeshHelper.createCylinder(app.engine, {
        radiusBottom: 0.015, radiusTop: 0.015, height: Math.abs(POLE_OFFSET) - 0.005, radialSegments: 20, material: materials.wheel
    });
    entities[0].push(pin);
    result.trim.push({ entity: pin, offset: [0, 0, POLE_OFFSET / 2 - 0.005], rotation: across });
    return result;
}

// Lets go of the pole: from now on Rapier moves it, from rest.
function release() {
    if (!rig.held) {
        return;
    }
    const body = rig.pole.body;
    body.setBodyType(RAPIER.RigidBodyType.Dynamic, true);
    body.setLinvel({ x: 0, y: 0, z: 0 }, true);
    body.setAngvel({ x: 0, y: 0, z: 0 }, true);
    rig.held = false;
}

function freshStats() {
    return {
        marks: {}, crossings: [], peakForce: 0, saturatedSeconds: 0, stopHits: 0, firstStop: null,
        segment: { peakAngle: 0, low: 0, high: 0 }, recent: [], gap: { sum: 0, count: 0, worst: 0 },
        massCenter: { start: null, worst: 0 }, amplitudes: []
    };
}

function newController() {
    return Ctl.create({
        dt: TIME_STEP, q: [settings.weight, ANGLE_WEIGHT, RATE_WEIGHTS[0], RATE_WEIGHTS[1]], r: FORCE_WEIGHT,
        limit: settings.limit, delay: settings.delay
    });
}

function createWorld() {
    world = new RAPIER.World({ x: 0, y: -Model.G / gravityScale, z: 0 });
    world.timestep = TIME_STEP;
    entities = [[], []];
    shapes = [];
    hooks = [];
    const floorBody = world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(0, -0.05, 0));
    world.createCollider(RAPIER.ColliderDesc.cuboid(5, 0.05, 5).setFriction(0.8).setRestitution(0)
        .setCollisionGroups((STOP_GROUP << 16) | 0), floorBody);
    shapes.push({ entity: floorShape, body: floorBody });

    stats = freshStats();
    pendingPush = 0;
    lastPush = null;
    prediction = null;
    reading = null;
    rig = createRig(scenarioSettings().plan.start);
    // The cart and the pole start at rest.
    reading = [0, rig.theta, 0, 0];
    fixtures = [floorBody].concat(rig.statics.map(function (part) { return part.body; }));
    controller = newController();
    display = createDisplay();

    task = new CartPoleTask({ begin: beginStep, finish: function () {}, trouble: stepTrouble, mark: markStep, ended: programEnded });
    refreshEntities(app, staticEntities.concat(entities[0]));
    overlayPass.clearEntities();
    overlayPass.addEntities(entities[1]);
}

// What the controller reads, as encoders give it: where the cart is, and the
// angle of the pole from straight up, counted on through whole turns. The
// rates are the change from step to step; the velocities that Rapier has for
// the bodies are not used. Mirrored in Z, the X and Y of the axis of the pole
// are those of the Babylon.js frame.
function readState(dt) {
    const up = rotateVector({ x: 0, y: 1, z: 0 }, rig.pole.body.rotation());
    const raw = Math.atan2(up.x, up.y);
    const theta = rig.theta + Model.wrap(raw - rig.raw);
    const x = rig.cart.body.translation().x;
    if (rig.first) {
        rig.first = false;
    } else {
        rig.rates = [(x - rig.x) / dt, (theta - rig.theta) / dt];
    }
    rig.raw = raw;
    rig.theta = theta;
    rig.x = x;
    return [x, theta, rig.rates[0], rig.rates[1]];
}

// The top of the pole, in the frame of the Babylon.js sample.
function poleTip() {
    const body = rig.pole.body;
    const t = body.translation();
    const offset = rotateVector({ x: 0, y: Model.pole.length / 2, z: 0 }, body.rotation());
    return fromEngine({ x: t.x + offset.x, y: t.y + offset.y, z: t.z + offset.z });
}

function beginStep(step) {
    if (step.op === 'mode') {
        Ctl.setMode(controller, step.mode);
    } else if (step.op === 'wanted') {
        controller.wanted = step.x;
    } else if (step.op === 'delay') {
        Ctl.setDelay(controller, step.seconds);
    } else if (step.op === 'push') {
        pendingPush += step.impulse;
        stats.segment = { peakAngle: 0, low: reading ? reading[0] : 0, high: reading ? reading[0] : 0 };
    } else if (step.op === 'check') {
        if (step.fallen && !controller.fallen) {
            task.fail('The pole did not fall');
        } else if (step.caught && !controller.caught) {
            task.fail('The pole was not caught at the top');
        }
    }
}

function stepTrouble(step) {
    if (controller.fallen && !step.fall && step.op !== 'check') {
        return 'The pole fell';
    }
    if (stats.stopHits > 0 && !step.fall) {
        return 'The cart ran into an end stop';
    }
    return '';
}

// What is measured at a mark of the program.
function markStep(step) {
    const recent = stats.recent.map(function (entry) { return entry[1]; });
    stats.marks[step.name] = {
        seconds: task.seconds,
        state: reading ? reading.slice() : null,
        force: controller.force,
        peakAngle: stats.segment.peakAngle,
        lastSecondPeak: recent.length ? Math.max.apply(null, recent) : 0,
        travel: [stats.segment.low, stats.segment.high],
        peakForce: stats.peakForce,
        saturatedSeconds: stats.saturatedSeconds,
        fallen: controller.fallen ? Object.assign({}, controller.fallen) : null,
        caught: controller.caught ? Object.assign({}, controller.caught) : null,
        gap: stats.gap.count ? { rms: Math.sqrt(stats.gap.sum / stats.gap.count), worst: stats.gap.worst } : null,
        crossings: stats.crossings.slice(),
        massCenter: stats.massCenter.worst,
        amplitudes: stats.amplitudes.slice()
    };
    stats.segment = { peakAngle: 0, low: reading ? reading[0] : 0, high: reading ? reading[0] : 0 };
}

function programEnded(state) {
    if (autoDemo) {
        runs[state === 'DONE' ? 'done' : 'failed']++;
    }
}

function runProgram() {
    release();
    stats = freshStats();
    controller = newController();
    const plan = scenarioSettings().plan;
    task.run(plan.program);
    // The linear model from the state now, with the same gains, limit and
    // delay, and the same places to go: what should happen in theory.
    if (scenarioSettings().ghost) {
        let seconds = 0;
        plan.program.forEach(function (step) { seconds += step.seconds || 0; });
        prediction = { start: physicsTicks, states: Ctl.predict(controller, reading, seconds + 1, P.schedule(plan.program)) };
    } else {
        prediction = null;
    }
}

// The measurements of each step.
function measure(state, dt) {
    const angle = Model.wrap(state[1]);
    stats.peakForce = Math.max(stats.peakForce, Math.abs(controller.force));
    stats.saturatedSeconds += controller.saturated ? dt : 0;
    stats.segment.peakAngle = Math.max(stats.segment.peakAngle, Math.abs(angle));
    stats.segment.low = Math.min(stats.segment.low, state[0]);
    stats.segment.high = Math.max(stats.segment.high, state[0]);
    const now = physicsTicks * TIME_STEP;
    stats.recent.push([now, Math.abs(angle)]);
    while (stats.recent.length && stats.recent[0][0] < now - 1) {
        stats.recent.shift();
    }
    if (Math.abs(state[0]) > Model.track.travel + 0.002) {
        stats.stopHits++;
        stats.firstStop = stats.firstStop === null ? now : stats.firstStop;
    }
    // The centre of mass of cart and pole along the track: no outer force
    // moves it while the motor is off.
    const center = Model.massCenter(state);
    if (task.busy && controller.mode === 'off') {
        if (stats.massCenter.start === null) {
            stats.massCenter.start = center;
        }
        stats.massCenter.worst = Math.max(stats.massCenter.worst, Math.abs(center - stats.massCenter.start));
    }
    // The hanging swing: the times when it passes the bottom going right, and
    // how far it swings to either side.
    const fromBottom = Model.wrap(state[1] - Math.PI);
    if (reading) {
        const before = Model.wrap(reading[1] - Math.PI);
        if (before < 0 && fromBottom >= 0 && Math.abs(fromBottom - before) < 0.5) {
            stats.crossings.push(now - TIME_STEP * fromBottom / (fromBottom - before));
        }
        if (Math.abs(fromBottom) < 1) {
            if (state[3] * reading[3] < 0 || (state[3] === 0 && reading[3] !== 0)) {
                stats.amplitudes.push(Math.abs(fromBottom));
            }
        }
    }
    if (prediction) {
        const index = physicsTicks - prediction.start;
        const model = prediction.states[index];
        if (model) {
            const gap = Math.abs(angle - model[1]);
            stats.gap.sum += gap * gap;
            stats.gap.count++;
            stats.gap.worst = Math.max(stats.gap.worst, gap);
            prediction.now = model;
        } else {
            prediction.now = null;
        }
    }
}

// One step of the controller, before each step of Rapier. A force that is
// added to a body of Rapier stays until it is taken away, so the force of the
// step before is taken away first.
function control(dt) {
    rig.cart.body.resetForces(true);
    rig.pole.body.resetForces(true);
    const state = readState(dt);
    if (autoDemo && task.state === 'IDLE' && physicsTicks * TIME_STEP >= DEMO_START_SECONDS) {
        reading = state;
        runProgram();
    }
    task.update(dt);
    measure(state, dt);
    reading = state;
    const force = Ctl.update(controller, state, dt);
    rig.cart.body.addForce({ x: force, y: 0, z: 0 }, true);
    if (pendingPush !== 0) {
        rig.pole.body.applyImpulseAtPoint({ x: pendingPush, y: 0, z: 0 }, toEngine(poleTip()), true);
        lastPush = { impulse: pendingPush, time: physicsTicks * TIME_STEP };
        pendingPush = 0;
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

// One tick: the controller, then a step of Rapier.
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

// An arrow from a point along a direction: a shaft and a head, drawn over
// the bodies.
function createArrow(material) {
    const shaft = createMesh(app.engine, { type: 'cylinder', radius: 0.011, height: 1, radialSegments: 16, material: material });
    const head = Rn.MeshHelper.createCylinder(app.engine, {
        radiusBottom: 0.03, radiusTop: 0.0001, height: ARROW.head, radialSegments: 24, material: material
    });
    entities[1].push(shaft, head);
    const arrow = { shaft: shaft, head: head, visible: true, start: null, direction: null, length: 0 };
    showArrow(arrow, [0, 0, 0], [1, 0, 0], 0);
    return arrow;
}

// Shows an arrow of `length` from `start` along `direction` (Babylon.js
// frame), or hides it.
function showArrow(arrow, start, direction, length) {
    const visible = length > 0.01;
    arrow.visible = visible;
    setVisible(arrow.shaft, visible);
    setVisible(arrow.head, visible);
    if (!visible) {
        return;
    }
    arrow.start = start.slice();
    arrow.direction = direction.slice();
    arrow.length = length;
    const turn = alignFromY(toEngine(direction));
    const along = function (metres) {
        return toEngine(start.map(function (value, k) { return value + direction[k] * metres; }));
    };
    const shaft = Math.max(0.001, length - ARROW.head);
    setPose(arrow.shaft, along(shaft / 2), turn);
    setScale(arrow.shaft, 1, shaft, 1);
    setPose(arrow.head, along(shaft + ARROW.head / 2), turn);
}

// What is drawn besides the bodies: the arrows, the place where the cart is
// wanted, marks on the track every 0.1 m, and the cart and the pole of the
// linear model. None of it is a body of Rapier.
function createDisplay() {
    const result = {};
    result.force = createArrow(materials.force);
    result.push = createArrow(materials.push);
    const height = Model.track.height;
    const front = -0.031;
    const lines = [];
    for (let i = -10; i <= 10; i++) {
        const tall = i % 5 === 0 ? 0.03 : 0.015;
        const y = height - Model.cart.size[1] / 2 - 0.04;
        const a = toEngine([i / 10, y, front]);
        const b = toEngine([i / 10, y - tall, front]);
        lines.push(a.x, a.y, a.z, b.x, b.y, b.z);
    }
    result.marks = linesEntity(lines, materials.marks);
    entities[0].push(result.marks);
    // A three-sided cone that points down.
    result.wanted = Rn.MeshHelper.createCylinder(app.engine, {
        radiusBottom: 0.0001, radiusTop: 0.03, height: 0.07, radialSegments: 3, material: materials.wanted
    });
    result.wantedVisible = false;
    setVisible(result.wanted, false);
    result.ghostCart = createMesh(app.engine, {
        type: 'box', size: { x: Model.cart.size[0] * 1.02, y: Model.cart.size[1] * 1.02, z: Model.cart.size[2] * 1.02 },
        material: materials.ghost
    });
    result.ghostPole = createMesh(app.engine, {
        type: 'box', size: { x: Model.pole.width * 1.6, y: Model.pole.length, z: Model.pole.width * 1.6 }, material: materials.ghost
    });
    result.ghostVisible = false;
    setVisible(result.ghostCart, false);
    setVisible(result.ghostPole, false);
    entities[0].push(result.wanted, result.ghostCart, result.ghostPole);
    return result;
}

function updateDisplay() {
    const force = controller.force;
    const cart = fromEngine(rig.cart.body.translation());
    const top = [cart[0], cart[1] + Model.cart.size[1] / 2 + 0.06, cart[2] + 0.06];
    // A force of less than half a newton is not drawn; a small one is drawn
    // long enough to show its shaft.
    showArrow(display.force, top, [Math.sign(force) || 1, 0, 0],
        Math.abs(force) < 0.5 ? 0 : Math.max(ARROW.head + 0.04, Math.abs(force) * ARROW.scale));
    const now = physicsTicks * TIME_STEP;
    if (lastPush && now - lastPush.time < ARROW.pushSeconds) {
        const direction = [Math.sign(lastPush.impulse), 0, 0];
        const tip = poleTip();
        showArrow(display.push, [tip[0] - direction[0] * ARROW.pushLength, tip[1], tip[2]], direction, ARROW.pushLength);
    } else {
        showArrow(display.push, [0, 0, 0], [1, 0, 0], 0);
    }
    const balancing = controller.mode === 'balance';
    display.wantedVisible = balancing;
    setVisible(display.wanted, balancing);
    setPose(display.wanted, toEngine([controller.wanted, Model.track.height + Model.cart.size[1] / 2 + 0.2, POLE_OFFSET]));
    const model = prediction && prediction.now && modelVisible && task.busy ? prediction.now : null;
    display.ghostVisible = Boolean(model);
    setVisible(display.ghostCart, Boolean(model));
    setVisible(display.ghostPole, Boolean(model));
    if (model) {
        setPose(display.ghostCart, toEngine([model[0], Model.track.height, 0]));
        setPose(display.ghostPole, toEngine([model[0] + Model.half * Math.sin(model[1]),
            Model.track.height + Model.half * Math.cos(model[1]), POLE_OFFSET]), leanRotation(model[1]));
    }
}

// The swing period that Rapier gives: the mean time between passes of the
// bottom.
function measuredPeriod(crossings) {
    if (crossings.length < 2) {
        return null;
    }
    return (crossings[crossings.length - 1] - crossings[0]) / (crossings.length - 1);
}

// The period of the same swing on the equations of motion, from 15 degrees.
let modelPeriodValue = null;
function modelPeriod() {
    if (modelPeriodValue === null) {
        const dt = 1 / 4000;
        let s = [0, P.free.start * DEG, 0, 0];
        const crossings = [];
        for (let n = 0; n < 8 / dt; n++) {
            const next = Model.step(s, 0, dt);
            const before = Model.wrap(s[1] - Math.PI);
            const after = Model.wrap(next[1] - Math.PI);
            if (before < 0 && after >= 0) {
                crossings.push((n + 1) * dt - dt * after / (after - before));
            }
            s = next;
        }
        modelPeriodValue = measuredPeriod(crossings);
    }
    return modelPeriodValue;
}

function updateReadouts() {
    updateDisplay();
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    const fixed = function (value, digits) {
        return (Math.abs(value) < 0.5 * Math.pow(10, -(digits === undefined ? 1 : digits)) ? 0 : value).toFixed(digits === undefined ? 1 : digits);
    };
    const state = reading || [0, rig.theta, 0, 0];
    const angle = Model.wrap(state[1]);
    text('demo-stage', autoDemo ? scenarioSettings().label : 'Auto Demo is off: change the settings, or run the program of a scenario.');
    text('program-step', task.step ? (task.index + 1) + ' / ' + task.program.length + ': ' + task.step.label
        : task.state === 'DONE' ? 'done' : task.state === 'FAILED' ? 'failed' : '--');
    text('result', task.state === 'FAILED' ? 'FAILED: ' + task.failure
        : task.state === 'DONE' ? 'Done in ' + task.seconds.toFixed(1) + ' s' : task.busy ? 'running' : '--');
    text('counts', runs.done + ' / ' + runs.failed);
    text('angle', fixed(angle / DEG) + ' deg / ' + fixed(state[3] / DEG, 0) + ' deg/s');
    text('cart', fixed(state[0], 3) + ' m / ' + fixed(state[2], 2) + ' m/s');
    text('force', fixed(controller.force) + ' N' + (controller.saturated ? ' (at the limit)' : ''));
    text('energy', fixed(Model.energy(state[1], state[3]), 3) + ' J');
    text('model-gap', prediction && prediction.now && stats.gap.count
        ? fixed(Math.abs(angle - prediction.now[1]) / DEG, 2) + ' deg now, ' + fixed(Math.sqrt(stats.gap.sum / stats.gap.count) / DEG, 2) + ' deg RMS'
        : '--');
    text('mode', controller.mode + (controller.mode === 'balance' ? ', cart wanted at ' + fixed(controller.wanted, 2) + ' m' : ''));
    text('gains', controller.K.map(function (value) { return fixed(value); }).join(' / '));
    text('poles', controller.poles.map(function (p) {
        return fixed(p[0], 2) + (Math.abs(p[1]) > 1e-6 ? (p[1] > 0 ? '+' : '-') + fixed(Math.abs(p[1]), 2) + 'i' : '');
    }).join(', '));
    const critical = controller.critical === undefined ? (controller.critical = Ctl.criticalDelay(controller)) : controller.critical;
    text('delay', (controller.delaySteps * TIME_STEP * 1000).toFixed(0) + ' ms / ' + (critical * 1000).toFixed(0) + ' ms');
    const period = measuredPeriod(stats.crossings);
    text('period', (period ? period.toFixed(3) : '--') + ' / ' + modelPeriod().toFixed(3) + ' s');
    const caught = controller.caught;
    const fallen = controller.fallen;
    text('events', (caught ? 'caught at ' + fixed(caught.angle / DEG) + ' deg' : 'no catch') + ' / ' +
        (fallen ? 'fell at ' + fixed(fallen.time) + ' s' : 'standing'));
    const index = DEMO_SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    text('hud-stage', autoDemo ? 'Stage ' + (index + 1) + ' of ' + DEMO_SCENARIOS.length + ': ' + scenarioSettings().name
        : task.busy ? scenarioSettings().name : 'Your settings');
    text('hud-say', task.state === 'FAILED' ? 'Failed: ' + task.failure + '.'
        : autoDemo || task.busy ? scenarioSettings().say : 'Choose a scenario and run its program, or push the pole.');
    text('hud-angle', fixed(angle / DEG) + ' deg');
    text('hud-cart', fixed(state[0], 2) + ' m');
    text('hud-force', fixed(controller.force) + ' N');
    text('time', (physicsTicks * TIME_STEP).toFixed(1) + ' s');
    document.getElementById('run').disabled = autoDemo || task.busy;
    for (const id of ['limit', 'weight', 'lag']) {
        document.getElementById(id).disabled = autoDemo || task.busy;
    }
}

// The meshes and wireframes where Rapier has the bodies, the readouts, and a
// frame.
function draw() {
    for (const part of rig.parts) {
        setEntityPose(part.mesh, part.body);
    }
    const cart = rig.cart.body.translation();
    for (const piece of rig.trim) {
        const at = toEngine(piece.offset);
        setPose(piece.entity, { x: cart.x + at.x, y: cart.y + at.y, z: cart.z + at.z }, piece.rotation);
    }
    for (const shape of shapes) {
        setEntityPose(shape.entity, shape.body);
    }
    updateReadouts();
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
    set('limit', settings.limit, settings.limit.toFixed(0) + ' N');
    set('weight', settings.weight, settings.weight.toFixed(0));
    set('lag', settings.delay * 1000, (settings.delay * 1000).toFixed(0) + ' ms');
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('shapes').checked = shapesVisible;
    document.getElementById('model').checked = modelVisible;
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
    document.getElementById('push').addEventListener('click', function () {
        release();
        pendingPush += MANUAL_PUSH * (Math.random() < 0.5 ? -1 : 1);
    });
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
    });
    // The controller takes the settings when a program starts.
    document.getElementById('limit').addEventListener('input', function (event) {
        settings.limit = Number(event.target.value);
        syncSliders();
    });
    document.getElementById('weight').addEventListener('input', function (event) {
        settings.weight = Number(event.target.value);
        syncSliders();
    });
    document.getElementById('lag').addEventListener('input', function (event) {
        settings.delay = Number(event.target.value) / 1000;
        syncSliders();
    });
    document.getElementById('model').addEventListener('change', function (event) {
        modelVisible = event.target.checked;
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
        modelVisible = true;
        settings = Object.assign({}, DEFAULTS);
        stage.resetCamera();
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

// The state and functions that tests/rhodonite-rapier/cart_pole.js uses.
// Positions are in the frame of the Babylon.js sample, as arrays, unless they
// belong to Rapier or Rhodonite.
window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    ARROW: ARROW,
    DEFAULTS: DEFAULTS,
    MANUAL_PUSH: MANUAL_PUSH,
    SCENARIOS: SCENARIOS,
    DEMO_SCENARIOS: DEMO_SCENARIOS,
    POLE_OFFSET: POLE_OFFSET,
    Model: Model,
    Ctl: Ctl,
    P: P,
    RAPIER: RAPIER,
    Rn: Rn,
    RHODONITE_VERSION: RHODONITE_VERSION,
    RAPIER_VERSION: RAPIER_VERSION,
    get app() { return app; },
    get world() { return world; },
    get stage() { return stage; },
    get rig() { return rig; },
    get fixtures() { return fixtures; },
    get controller() { return controller; },
    get task() { return task; },
    get stats() { return stats; },
    get reading() { return reading; },
    get prediction() { return prediction; },
    get lastPush() { return lastPush; },
    get display() { return display; },
    get runs() { return runs; },
    get physicsTicks() { return physicsTicks; },
    get paused() { return paused; },
    get shapesVisible() { return shapesVisible; },
    get modelVisible() { return modelVisible; },
    set modelVisible(value) { modelVisible = value; },
    get autoDemo() { return autoDemo; },
    get resetPending() { return resetPending; },
    get hooks() { return hooks; },
    get settings() { return settings; },
    set settings(value) { settings = value; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get gravityScale() { return gravityScale; },
    set gravityScale(value) { gravityScale = value; },
    get renderer() { return app.renderer; },
    toEngine: toEngine,
    fromEngine: fromEngine,
    buildRig: buildRig,
    poleTip: poleTip,
    step: function () { stepPhysics(TIME_STEP); },
    setDemo: setDemo,
    resetSimulation: resetSimulation,
    setPhysicsShapes: setPhysicsShapes,
    runProgram: runProgram,
    release: release,
    measuredPeriod: measuredPeriod,
    modelPeriod: modelPeriod,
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

// Rhodonite builds the shaders of a material the first time it draws it, and
// the arrows, the wanted place and the model, all hidden until Balance, held
// that stage up by 0.8 s in the Auto Demo. They are drawn once here, hidden
// again before anyone sees them.
function warmUp() {
    const hidden = [display.force.shaft, display.force.head, display.push.shaft, display.push.head,
        display.wanted, display.ghostCart, display.ghostPole];
    for (const entity of hidden) {
        setVisible(entity, true);
    }
    render(app);
    for (const entity of hidden) {
        setVisible(entity, false);
    }
}

async function init() {
    await loadRapier();
    app = await createApp(canvas, new URLSearchParams(location.search).get('renderer') || 'auto');
    // The camera of the Babylon.js sample: alpha -pi/2 - 0.22, beta 1.38,
    // radius 3.4 around (0, 0.92, 0), 1.5 to 12 m away.
    stage = createStage(app, canvas, { alpha: -Math.PI / 2 - 0.22, beta: 1.38, radius: 3.4, target: [0, 0.92, 0], fov: 0.8,
        nearest: 1.5, farthest: 12 });
    overlayPass = new Rn.RenderPass(app.engine);
    overlayPass.toClearColorBuffer = false;
    overlayPass.toClearDepthBuffer = true;
    app.expression.addRenderPasses([overlayPass]);
    createMaterials();
    createStaticScene();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    createWorld();
    warmUp();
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
