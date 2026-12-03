import * as pc from 'playcanvas';
import {
    FixedStepLoop, PLAYCANVAS_VERSION, alignFromY, configurePhysics, createApp, destroyEntity, destroyMaterial,
    loadAmmo, material
} from '../ammo-common.js?v=20261202b';

// The controller and Ammo step 960 times a second, as in the Babylon.js
// sample. See STEP_NOTE in init() for what the step rate does in Ammo.
const TIME_STEP = 1 / 960;
const DEG = Math.PI / 180;
const Model = CartPoleModel;
const Ctl = CartPoleController;
const P = CartPolePrograms;
// The world has the gravity of the model, and every body takes it once. The
// Babylon.js sample has a millionth of gravity in its world and gives every
// body a gravity factor of a million, because Havok slows slow bodies in
// joints by an amount that grows with the gravity of the world. Bullet does
// not (see init()). The tests set this to 1e6 to compare.
let gravityScale = 1;
// The weights of the LQR on the angle of the pole and on the rates, and on
// the force. The weight on the cart position is a setting.
const ANGLE_WEIGHT = 100;
const RATE_WEIGHTS = [1, 1];
const FORCE_WEIGHT = 0.1;
// Push the Pole gives a push of this much across the top of the pole (N s).
const MANUAL_PUSH = 0.1;
// The pole is this far in front of the cart (m): from the middle of the cart
// to the middle of the pole, toward the camera (in the left-handed frame of
// the Babylon.js sample).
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
// The camera of the Babylon.js sample: an ArcRotateCamera around `target`
// (alpha and beta in rad) with a vertical field of view of 0.8 rad.
const VIEW = { alpha: -Math.PI / 2 - 0.22, beta: 1.38, radius: 3.4, target: [0, 0.92, 0], fov: 0.8,
    radiusLimits: [1.5, 12], betaLimits: [0.01, Math.PI / 2.02] };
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
let app;
let device;
let camera;
let orbit;
let loop;
let manualMode = false;
let resizeObserver;
const materials = {};
// The arrows are drawn over the scene.
let overlayLayer;
let worldRoot;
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

// The model, the programs and every number of the panel keep the left-handed
// frame of the Babylon.js sample. PlayCanvas and Ammo are right-handed, so
// the scene is the Babylon.js scene mirrored in Z: a point (x, y, z) there is
// (x, y, -z) here. The track runs along X and the hinge of the pole turns
// about Z, which the mirror keeps: a turn about Z by an angle there is the
// same turn here, so the angle of the pole is that of the Babylon.js sample.
function scenePoint(x, y, z) {
    return new pc.Vec3(x, y, -z);
}

function toLeft(vector) {
    return [vector.x, vector.y, -vector.z];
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

// The moments of inertia of a box of `size` and `mass`.
function boxInertia(size, mass) {
    const x = size[0] * size[0];
    const y = size[1] * size[1];
    const z = size[2] * size[2];
    return [mass * (y + z) / 12, mass * (x + z) / 12, mass * (x + y) / 12];
}

// A box body: an entity with a collision shape and a rigid body of Ammo, a
// mesh and the wireframe of its shape. A moving body has no damping of its
// own, is never put to sleep, and has the moments of inertia of its box. A
// body of mass 0 does not move.
function createBody(options) {
    const size = options.size;
    const entity = new pc.Entity(options.name);
    entity.setPosition(options.position);
    entity.setRotation(options.rotation || new pc.Quat());
    entity.addComponent('collision', { type: 'box', halfExtents: new pc.Vec3(size[0] / 2, size[1] / 2, size[2] / 2) });
    const scale = new pc.Vec3(size[0], size[1], size[2]);
    const mesh = new pc.Entity(options.name + '-mesh');
    mesh.addComponent('render', { type: 'box', material: colorMaterial(options.color) });
    mesh.setLocalScale(scale);
    mesh.render.castShadows = options.castShadows !== false;
    mesh.render.receiveShadows = Boolean(options.receiveShadows);
    entity.addChild(mesh);
    const overlay = new pc.Entity(options.name + '-shape');
    overlay.addComponent('render', { type: 'box', material: materials.shape });
    overlay.setLocalScale(scale);
    overlay.render.renderStyle = pc.RENDERSTYLE_WIREFRAME;
    overlay.render.castShadows = false;
    overlay.render.receiveShadows = false;
    overlay.enabled = shapesVisible;
    entity.addChild(overlay);
    worldRoot.addChild(entity);
    entity.addComponent('rigidbody', {
        type: options.mass > 0 ? 'dynamic' : 'static', mass: options.mass, friction: 0.4,
        restitution: 0, linearDamping: 0, angularDamping: 0
    });
    entity.rigidbody.group = options.group;
    entity.rigidbody.mask = options.mask;
    const body = entity.rigidbody.body;
    let inertia = null;
    if (options.mass > 0) {
        inertia = boxInertia(size, options.mass);
        setMass(body, options.mass, inertia);
        body.setDamping(0, 0);
        body.setActivationState(pc.BODYSTATE_DISABLE_DEACTIVATION);
        entity.rigidbody.gravityScale = gravityScale;
    }
    return { name: options.name, entity: entity, body: body, overlay: overlay, mass: options.mass, inertia: inertia };
}

function setMass(body, mass, inertia) {
    const moments = new Ammo.btVector3(inertia[0], inertia[1], inertia[2]);
    body.setMassProps(mass, moments);
    body.updateInertiaTensor();
    Ammo.destroy(moments);
}

// A body that is only drawn, a child of `parent`.
function drawn(name, type, hex, parent, scale, layer) {
    const entity = new pc.Entity(name);
    const options = { type: type, material: layer ? unlit(hex) : colorMaterial(hex), castShadows: false, receiveShadows: false };
    if (layer) {
        options.layers = [layer.id];
    }
    entity.addComponent('render', options);
    entity.setLocalScale(scale);
    parent.addChild(entity);
    return entity;
}

function addConstraint(constraint, list) {
    app.systems.rigidbody.dynamicsWorld.addConstraint(constraint, true);
    list.push(constraint);
    return constraint;
}

// The track, its end stops, the cart on a slider joint and the pole on a
// hinge joint, with the pole `start` degrees from straight up.
function createRig(start) {
    const height = Model.track.height;
    const cartSize = Model.cart.size;
    const railLength = 2 * (Model.track.travel + cartSize[0] / 2) + 0.5;
    const constraints = [];
    const rail = createBody({
        name: 'rail', size: [railLength, 0.04, 0.06], mass: 0, color: '#7b8794',
        position: scenePoint(0, height - cartSize[1] / 2 - 0.02, 0), group: STOP_GROUP, mask: 0
    });
    const statics = [rail];
    for (const side of [-1, 1]) {
        const name = side < 0 ? 'left' : 'right';
        statics.push(createBody({
            name: 'post-' + name, size: [0.06, height - 0.08, 0.06], mass: 0, color: '#5f6b7a',
            position: scenePoint(side * (railLength / 2 - 0.04), (height - 0.08) / 2, 0.05), group: STOP_GROUP, mask: 0
        }));
        // An end stop on the track: the cart runs into it.
        statics.push(createBody({
            name: 'stop-' + name, size: [0.06, 0.14, 0.18], mass: 0, color: '#c2410c',
            position: scenePoint(side * (Model.track.travel + cartSize[0] / 2 + 0.03), height, 0), group: STOP_GROUP, mask: CART_GROUP
        }));
    }
    const cart = createBody({
        name: 'cart', size: cartSize, mass: Model.cart.mass, color: '#2f6fb3', position: scenePoint(0, height, 0),
        group: CART_GROUP, mask: STOP_GROUP
    });
    // The slider: the cart moves along X on the rail and cannot turn. Its
    // limits are wider than the end stops, which are what stops the cart.
    const cartPose = bodyPose(cart.body);
    const slideA = bodyFrame(bodyPose(rail.body), cartPose.position, new pc.Quat());
    const slideB = bodyFrame(cartPose, cartPose.position, new pc.Quat());
    const slide = new Ammo.btGeneric6DofSpringConstraint(rail.body, cart.body, slideA, slideB, true);
    Ammo.destroy(slideA);
    Ammo.destroy(slideB);
    const limit = new Ammo.btVector3(-railLength / 2, 0, 0);
    slide.setLinearLowerLimit(limit);
    limit.setValue(railLength / 2, 0, 0);
    slide.setLinearUpperLimit(limit);
    limit.setValue(0, 0, 0);
    slide.setAngularLowerLimit(limit);
    slide.setAngularUpperLimit(limit);
    Ammo.destroy(limit);
    addConstraint(slide, constraints);
    // Wheels and the pin of the hinge, drawn only.
    const wheelTurn = new pc.Quat().setFromAxisAngle(pc.Vec3.RIGHT, 90);
    for (const x of [-0.1, 0.1]) {
        for (const z of [-0.05, 0.05]) {
            const wheel = drawn('wheel', 'cylinder', '#334155', cart.entity, new pc.Vec3(0.05, 0.02, 0.05));
            wheel.setLocalRotation(wheelTurn);
            wheel.setLocalPosition(scenePoint(x, -cartSize[1] / 2 + 0.005, z * 1.7));
        }
    }
    const pin = drawn('pin', 'cylinder', '#334155', cart.entity, new pc.Vec3(0.03, Math.abs(POLE_OFFSET) - 0.005, 0.03));
    pin.setLocalRotation(wheelTurn);
    pin.setLocalPosition(scenePoint(0, 0, POLE_OFFSET / 2 - 0.005));

    const theta = start * DEG;
    const hinge = scenePoint(0, height, POLE_OFFSET);
    const half = Model.half;
    // The pole leans by theta toward +X: a turn of -theta about Z.
    const pole = createBody({
        name: 'pole', size: [Model.pole.width, Model.pole.length, Model.pole.width], mass: Model.pole.mass, color: '#e08a1e',
        position: hinge.clone().add(new pc.Vec3(half * Math.sin(theta), half * Math.cos(theta), 0)),
        rotation: new pc.Quat().setFromAxisAngle(pc.Vec3.BACK, -theta / DEG),
        group: POLE_GROUP, mask: 0
    });
    // The hinge: the pole turns freely about Z on the front of the cart. A
    // hinge of Bullet turns about Z of its frames, and has no limit and no
    // motor unless it is given them.
    const turnA = bodyFrame(bodyPose(cart.body), hinge, new pc.Quat());
    const turnB = bodyFrame(bodyPose(pole.body), hinge, new pc.Quat());
    const turn = new Ammo.btHingeConstraint(cart.body, pole.body, turnA, turnB, false);
    Ammo.destroy(turnA);
    Ammo.destroy(turnB);
    addConstraint(turn, constraints);
    const result = {
        cart: cart, pole: pole, rail: rail, statics: statics, constraints: constraints, slide: slide, hinge: turn,
        theta: theta, raw: theta, x: 0, rates: [0, 0], first: true, held: false
    };
    hold(result);
    return result;
}

// The pole is held where it starts until a program starts or it is pushed:
// with no mass, Bullet does not move it, and it holds the cart through the
// hinge. The Babylon.js sample makes it a body that Havok does not move.
function hold(target) {
    const zero = new Ammo.btVector3(0, 0, 0);
    target.pole.body.setMassProps(0, zero);
    target.pole.body.setLinearVelocity(zero);
    target.pole.body.setAngularVelocity(zero);
    Ammo.destroy(zero);
    target.held = true;
}

// Lets go of the pole: from now on Ammo moves it, from rest.
function release() {
    if (!rig.held) {
        return;
    }
    const body = rig.pole.body;
    setMass(body, rig.pole.mass, rig.pole.inertia);
    scratch.force.setValue(0, 0, 0);
    body.setLinearVelocity(scratch.force);
    body.setAngularVelocity(scratch.force);
    body.activate();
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
    worldRoot = new pc.Entity('world');
    app.root.addChild(worldRoot);
    // The gravity of the world, which each moving body takes gravityScale
    // times over (createBody).
    app.systems.rigidbody.gravity.set(0, -Model.G / gravityScale, 0);
    const floor = createBody({
        name: 'floor', size: [10, 0.10, 10], mass: 0, color: '#8c96a3', position: new pc.Vec3(0, -0.05, 0),
        group: STOP_GROUP, mask: 0, castShadows: false, receiveShadows: true
    });
    stats = freshStats();
    pendingPush = 0;
    lastPush = null;
    prediction = null;
    reading = null;
    rig = createRig(scenarioSettings().plan.start);
    // The cart and the pole start at rest.
    reading = [0, rig.theta, 0, 0];
    fixtures = [floor].concat(rig.statics);
    controller = newController();
    display = createDisplay();
    task = new CartPoleTask({ begin: beginStep, finish: function () {}, trouble: stepTrouble, mark: markStep, ended: programEnded });
}

function disposeWorld() {
    // The joints go first: a joint of Ammo must not outlive its bodies.
    const world = app.systems.rigidbody.dynamicsWorld;
    for (const constraint of rig.constraints) {
        world.removeConstraint(constraint);
        Ammo.destroy(constraint);
    }
    rig.constraints.length = 0;
    destroyEntity(worldRoot);
}

// What the controller reads, as encoders give it: where the cart is, and the
// angle of the pole from straight up, counted on through whole turns. The
// rates are the change from step to step; the velocities that Ammo has for
// the bodies are not used.
function readState(dt) {
    const up = bodyPose(rig.pole.body).rotation.transformVector(pc.Vec3.UP);
    const raw = Math.atan2(up.x, up.y);
    const theta = rig.theta + Model.wrap(raw - rig.raw);
    const x = bodyPose(rig.cart.body).position.x;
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

// The top of the pole in the scene.
function poleTip() {
    const pose = bodyPose(rig.pole.body);
    return pose.position.add(pose.rotation.transformVector(new pc.Vec3(0, Model.pole.length / 2, 0)));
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

// One step of the controller, before each step of Ammo.
function control(dt) {
    const state = readState(dt);
    if (autoDemo && task.state === 'IDLE' && physicsTicks * TIME_STEP >= DEMO_START_SECONDS) {
        reading = state;
        runProgram();
    }
    task.update(dt);
    measure(state, dt);
    reading = state;
    const force = Ctl.update(controller, state, dt);
    scratch.force.setValue(force, 0, 0);
    rig.cart.body.applyCentralForce(scratch.force);
    if (pendingPush !== 0) {
        // An impulse across the top of the pole, in this step.
        const tip = poleTip();
        const center = bodyPose(rig.pole.body).position;
        scratch.force.setValue(pendingPush, 0, 0);
        scratch.point.setValue(tip.x - center.x, tip.y - center.y, tip.z - center.z);
        rig.pole.body.applyImpulse(scratch.force, scratch.point);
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

// One step of 1/960 s: the controller, then the step of Bullet.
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
    for (const record of [rig.cart, rig.pole]) {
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

// An arrow that starts on a point and points along +Y of its node.
function createArrow(name, hex) {
    const node = new pc.Entity(name);
    const head = drawn(name + '-head', 'cone', hex, node, new pc.Vec3(0.06, ARROW.head, 0.06), overlayLayer);
    const shaft = drawn(name + '-shaft', 'cylinder', hex, node, new pc.Vec3(0.022, 1, 0.022), overlayLayer);
    node.enabled = false;
    worldRoot.addChild(node);
    return { node: node, head: head, shaft: shaft };
}

// Shows an arrow of `length` from `start` along `direction` (in the scene),
// or hides it.
function showArrow(arrow, start, direction, length) {
    arrow.node.enabled = length > 0.01;
    if (length <= 0.01) {
        return;
    }
    arrow.node.setPosition(start);
    arrow.node.setRotation(alignFromY(direction));
    const shaft = Math.max(0.001, length - ARROW.head);
    arrow.shaft.setLocalScale(0.022, shaft, 0.022);
    arrow.shaft.setLocalPosition(0, shaft / 2, 0);
    arrow.head.setLocalPosition(0, shaft + ARROW.head / 2, 0);
}

// What is drawn besides the bodies: the arrows, the place where the cart is
// wanted, marks on the track every 0.1 m, and the cart and the pole of the
// linear model. None of it is a body of Ammo.
function createDisplay() {
    const result = {};
    result.force = createArrow('force-arrow', '#1d4ed8');
    result.push = createArrow('push-arrow', '#dc2626');
    const height = Model.track.height;
    const front = -0.031;
    const marks = new pc.Entity('track-marks');
    for (let i = -10; i <= 10; i++) {
        const tall = i % 5 === 0 ? 0.03 : 0.015;
        const y = height - Model.cart.size[1] / 2 - 0.04;
        const mark = drawn('track-mark', 'box', '#334155', marks, new pc.Vec3(0.003, tall, 0.002));
        mark.setLocalPosition(scenePoint(i / 10, y - tall / 2, front));
    }
    worldRoot.addChild(marks);
    // A cone that points down at the place where the cart is wanted.
    result.wanted = drawn('wanted-mark', 'cone', '#16a34a', worldRoot, new pc.Vec3(0.06, 0.07, 0.06), overlayLayer);
    result.wanted.setRotation(new pc.Quat().setFromAxisAngle(pc.Vec3.BACK, 180));
    result.ghostLook = materials.ghost;
    result.ghostCart = new pc.Entity('ghost-cart');
    result.ghostCart.addComponent('render', { type: 'box', material: result.ghostLook, castShadows: false, receiveShadows: false });
    result.ghostCart.setLocalScale(Model.cart.size[0] * 1.02, Model.cart.size[1] * 1.02, Model.cart.size[2] * 1.02);
    result.ghostPole = new pc.Entity('ghost-pole');
    result.ghostPole.addComponent('render', { type: 'box', material: result.ghostLook, castShadows: false, receiveShadows: false });
    result.ghostPole.setLocalScale(Model.pole.width * 1.6, Model.pole.length, Model.pole.width * 1.6);
    for (const entity of [result.ghostCart, result.ghostPole]) {
        entity.enabled = false;
        worldRoot.addChild(entity);
    }
    return result;
}

function updateDisplay() {
    const force = controller.force;
    const cart = bodyPose(rig.cart.body).position;
    const top = cart.clone().add(scenePoint(0, Model.cart.size[1] / 2 + 0.06, 0.06));
    // A force of less than half a newton is not drawn; a small one is drawn
    // long enough to show its shaft.
    showArrow(display.force, top, new pc.Vec3(Math.sign(force) || 1, 0, 0),
        Math.abs(force) < 0.5 ? 0 : Math.max(ARROW.head + 0.04, Math.abs(force) * ARROW.scale));
    const now = physicsTicks * TIME_STEP;
    if (lastPush && now - lastPush.time < ARROW.pushSeconds) {
        const direction = new pc.Vec3(Math.sign(lastPush.impulse), 0, 0);
        showArrow(display.push, poleTip().sub(direction.clone().mulScalar(ARROW.pushLength)), direction, ARROW.pushLength);
    } else {
        showArrow(display.push, new pc.Vec3(), pc.Vec3.RIGHT, 0);
    }
    const balancing = controller.mode === 'balance';
    display.wanted.enabled = balancing;
    display.wanted.setPosition(scenePoint(controller.wanted, Model.track.height + Model.cart.size[1] / 2 + 0.2, POLE_OFFSET));
    const model = prediction && prediction.now && modelVisible && task.busy ? prediction.now : null;
    display.ghostCart.enabled = Boolean(model);
    display.ghostPole.enabled = Boolean(model);
    if (model) {
        display.ghostCart.setPosition(scenePoint(model[0], Model.track.height, 0));
        display.ghostPole.setPosition(scenePoint(model[0] + Model.half * Math.sin(model[1]),
            Model.track.height + Model.half * Math.cos(model[1]), POLE_OFFSET));
        display.ghostPole.setRotation(new pc.Quat().setFromAxisAngle(pc.Vec3.BACK, -model[1] / DEG));
    }
}

// The swing period that Ammo gives: the mean time between passes of the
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
    if (!rig) {
        return;
    }
    const tip = poleTip();
    if (!Number.isFinite(tip.x + tip.y + tip.z)) {
        reportError(new Error('Non-finite physics state. Reload the page to restart.'));
        return;
    }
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
    return [rig.cart, rig.pole].concat(fixtures);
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
    set('limit', settings.limit, settings.limit.toFixed(0) + ' N');
    set('weight', settings.weight, settings.weight.toFixed(0));
    set('lag', settings.delay * 1000, (settings.delay * 1000).toFixed(0) + ' ms');
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('model').checked = modelVisible;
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
        orbit.reset();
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
    // The cart and the pole of the linear model.
    materials.ghost = material(device, '#475569', { opacity: 0.35 });
}

// The lights, the camera, the grid and the layer of the arrows stay when the
// world is rebuilt.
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
    // A layer over the scene for the arrows and the mark, as the rendering
    // group of the Babylon.js sample.
    overlayLayer = new pc.Layer({ name: 'Arrows', clearDepthBuffer: true });
    app.scene.layers.push(overlayLayer);
    const layers = app.scene.layers;
    camera = new pc.Entity('camera');
    camera.addComponent('camera', {
        clearColor: new pc.Color(0.97, 0.98, 0.99, 1), fov: VIEW.fov / DEG, nearClip: 0.05, farClip: 100,
        layers: [layers.getLayerByName('World').id, layers.getLayerByName('Skybox').id, overlayLayer.id]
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
// same way.
function setupOrbitCamera() {
    let alpha = VIEW.alpha;
    let beta = VIEW.beta;
    let radius = VIEW.radius;
    let dragging = false;
    let lastX = 0;
    let lastY = 0;
    const center = VIEW.target;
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
    update();
    return {
        reset: function () {
            alpha = VIEW.alpha;
            beta = VIEW.beta;
            radius = VIEW.radius;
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

// The state and functions that tests/playcanvas-ammojs/cart_pole.js uses.
// Positions are in the left-handed frame of the Babylon.js sample unless
// they belong to entities or bodies of the scene.
window.sample = {
    TIME_STEP, DEG, ARROW, SCENARIOS, DEMO_SCENARIOS, DEFAULTS, MANUAL_PUSH, POLE_OFFSET, VIEW, Model, Ctl, P,
    get app() { return app; },
    get rig() { return rig; },
    get controller() { return controller; },
    get task() { return task; },
    get stats() { return stats; },
    get reading() { return reading; },
    get prediction() { return prediction; },
    get lastPush() { return lastPush; },
    get display() { return display; },
    get fixtures() { return fixtures; },
    get runs() { return runs; },
    get physicsTicks() { return physicsTicks; },
    get paused() { return paused; },
    get shapesVisible() { return shapesVisible; },
    get modelVisible() { return modelVisible; },
    set modelVisible(value) { modelVisible = value; },
    get autoDemo() { return autoDemo; },
    get resetPending() { return resetPending; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get settings() { return settings; },
    set settings(value) { settings = value; },
    get gravityScale() { return gravityScale; },
    set gravityScale(value) { gravityScale = value; },
    scenePoint, toLeft, bodyPose, poleTip, setDemo, resetSimulation, setPhysicsShapes, runProgram, freshStats, release,
    measuredPeriod, modelPeriod, updateReadouts, setPaused, stepOnce, nextStage, scenarioSettings, counts,
    // One tick of the controller and the physics.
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
    // STEP_NOTE. The free swing of 15 degrees for 6 s, measured in Ammo
    // against the period of the equations (1.19507 s):
    //   240 Hz: period off by 1.9e-5, 0.006 degrees of the swing lost
    //   480 Hz: period off by 5.3e-6, 0.0016 degrees lost
    //   960 Hz: period off by 1.4e-6, 0.0003 degrees lost
    // and the same with the weak gravity of the Babylon.js sample (Havok at
    // 960 Hz: 0.30 degrees lost, 15.9% without its weak gravity). Ammo does
    // not need 960 Hz for the swing; the sample keeps it so that the LQR, which
    // is computed for this step, the 1 ms steps of the delay and the numbers of
    // the stages are those of the Babylon.js sample. A step takes about
    // 0.02 ms. The cart and the pole never sleep (DISABLE_DEACTIVATION in
    // createBody): with sleeping allowed, Bullet stops the balanced pole in
    // the middle of the balance stage, 0.23 degrees off the top, with the motor
    // still pushing.
    configurePhysics(app, TIME_STEP);
    scratch = { force: new Ammo.btVector3(0, 0, 0), point: new Ammo.btVector3(0, 0, 0) };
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
