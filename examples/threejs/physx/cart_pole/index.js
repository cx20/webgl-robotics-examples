import { THREE, DEG, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage, ShapeViewer,
    material, syncObject, disposeObject, objectCount, setMassProperties, bodyPose, applyForce,
    pointFromLeftHanded } from '../physx-common.js';

// The controller and PhysX step 960 times a second, as in the Babylon.js
// sample. PhysX does not need it for the swing: a free swing of 15 degrees
// keeps its period and loses 0.014 degrees in 6 s at 240 steps a second
// (see createWorld). The controller needs it: the LQR, the linear model
// that the page draws, the delays of Stage 6 (whole steps of 1/960 s) and the
// longest delay of the loop are those of the Babylon.js sample.
const TIME_STEP = 1 / 960;
const Model = CartPoleModel;
const Ctl = CartPoleController;
const P = CartPolePrograms;
// The weights of the LQR on the angle of the pole and on the rates, and on
// the force. The weight on the cart position is a setting.
const ANGLE_WEIGHT = 100;
const RATE_WEIGHTS = [1, 1];
const FORCE_WEIGHT = 0.1;
// Push the Pole gives a push of this much across the top of the pole (N s).
const MANUAL_PUSH = 0.1;
// The pole is this far in front of the cart (m): from the middle of the cart
// to the middle of the pole, toward the camera, in the left-handed frame of
// the Babylon.js sample (-Z there is +Z here).
const POLE_OFFSET = -0.1;
const CART_GROUP = 1;
const STOP_GROUP = 2;
const POLE_GROUP = 4;
// Until it is let go, the hinge of the pole is held by a velocity drive of
// PhysX at speed 0, with this torque at most (N m): more than the 0.59 N m
// that gravity can put on the pole.
const HOLD_TORQUE = 10;
// The lines of the collision shapes are drawn at this share of their colour.
const SHAPE_ALPHA = 0.3;
// The arrow of the motor is this long for every newton (m), and a push is
// drawn for this long (s).
const ARROW = { scale: 0.02, head: 0.07, pushSeconds: 0.35, pushLength: 0.35 };
const DEMO_START_SECONDS = 0.5;
const DEMO_PAUSE_SECONDS = 2.5;
// The camera of the Babylon.js sample: alpha, beta, radius and its target.
const CAMERA = [-Math.PI / 2 - 0.22, 1.38, 3.4, 0, 0.92, 0];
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
let PhysX = null;
let stage;
// What is drawn over the scene: the arrows.
let overlay;
let world;
let root;
let layer;
let viewer;
let rig;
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
let running = false;
let lastFrame = null;
// Scratch vectors of PhysX for the force of the motor and a push, made once.
const scratch = { force: null, point: null };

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

// A point of the left-handed frame of the Babylon.js sample in this scene.
function point(x, y, z) {
    return pointFromLeftHanded(new LeftHanded.Vector3(x, y, z));
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

// A mesh of a box at `center` (THREE.Vector3) that casts a shadow.
function boxMesh(size, center, hex) {
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(size[0], size[1], size[2]), material(hex));
    mesh.position.copy(center);
    mesh.castShadow = true;
    root.add(mesh);
    return mesh;
}

// The moments of inertia of a box of `mass` (kg m^2).
function boxInertia(size, mass) {
    const x = size[0] * size[0];
    const y = size[1] * size[1];
    const z = size[2] * size[2];
    return new THREE.Vector3((y + z) / 12, (x + z) / 12, (x + y) / 12).multiplyScalar(mass);
}

// A joint of the articulation without friction.
function frictionless(record) {
    const friction = new PhysX.PxJointFrictionParams(0, 0, 0);
    record.joint.setFrictionParams(record.axis, friction);
    PhysX.destroy(friction);
}

// The track, its end stops, the cart on a slider joint and the pole on a
// hinge joint, with the pole `start` degrees from straight up. The rail, the
// cart and the pole are an articulation of PhysX: the rail is its fixed root,
// the cart slides on a prismatic joint and the pole turns on a revolute joint
// that is free. The links have no damping of their own and the joints no
// friction.
function createRig(start) {
    const height = Model.track.height;
    const cartSize = Model.cart.size;
    const railLength = 2 * (Model.track.travel + cartSize[0] / 2) + 0.5;
    const identity = new THREE.Quaternion();
    const articulation = new Articulation(world);
    const railCenter = point(0, height - cartSize[1] / 2 - 0.02, 0);
    const railSize = [railLength, 0.04, 0.06];
    const rail = articulation.addLink('rail', null, railCenter, identity, null,
        [{ type: 'box', size: railSize, friction: 0.4, group: STOP_GROUP, mask: 0 }], [0, 0]);
    // The root is fixed; it still needs a mass.
    setMassProperties(rail, 10, boxInertia(railSize, 10));
    const meshes = [{ body: rail, mesh: boxMesh(railSize, railCenter, '#7b8794') }];
    for (const side of [-1, 1]) {
        const postSize = [0.06, height - 0.08, 0.06];
        const postCenter = point(side * (railLength / 2 - 0.04), (height - 0.08) / 2, 0.05);
        const post = world.addStatic('post-' + (side < 0 ? 'left' : 'right'), postCenter, identity,
            [{ type: 'box', size: postSize, friction: 0.4, group: STOP_GROUP, mask: 0 }]);
        meshes.push({ body: post, mesh: boxMesh(postSize, postCenter, '#5f6b7a') });
        // An end stop on the track: the cart runs into it.
        const stopSize = [0.06, 0.14, 0.18];
        const stopCenter = point(side * (Model.track.travel + cartSize[0] / 2 + 0.03), height, 0);
        const stop = world.addStatic('stop-' + (side < 0 ? 'left' : 'right'), stopCenter, identity,
            [{ type: 'box', size: stopSize, friction: 0.4, group: STOP_GROUP, mask: CART_GROUP }]);
        meshes.push({ body: stop, mesh: boxMesh(stopSize, stopCenter, '#c2410c') });
    }
    const cartCenter = point(0, height, 0);
    const cart = articulation.addLink('cart', rail, cartCenter, identity, null,
        [{ type: 'box', size: cartSize.slice(), friction: 0.4, group: CART_GROUP, mask: STOP_GROUP }], [0, 0]);
    setMassProperties(cart, Model.cart.mass, boxInertia(cartSize, Model.cart.mass));
    const cartMesh = boxMesh(cartSize, cartCenter, '#2f6fb3');
    meshes.push({ body: cart, mesh: cartMesh });
    // The slider: the cart moves along X on the rail and cannot turn. Its
    // limits are wider than the end stops, which are what stops the cart.
    const slide = articulation.prismatic(cart, new THREE.Vector3(1, 0, 0),
        { min: -railLength / 2, max: railLength / 2, force: null }, 0);
    frictionless(slide);
    // Wheels and the pin of the hinge, drawn only.
    const dark = material('#334155');
    for (const x of [-0.1, 0.1]) {
        for (const z of [-0.05, 0.05]) {
            const wheel = new THREE.Mesh(new THREE.CylinderGeometry(0.025, 0.025, 0.02, 20), dark);
            wheel.rotation.x = Math.PI / 2;
            wheel.position.copy(point(x, -cartSize[1] / 2 + 0.005, z * 1.7));
            cartMesh.add(wheel);
        }
    }
    const pin = new THREE.Mesh(new THREE.CylinderGeometry(0.015, 0.015, Math.abs(POLE_OFFSET) - 0.005, 20), dark);
    pin.rotation.x = Math.PI / 2;
    pin.position.copy(point(0, 0, POLE_OFFSET / 2 - 0.005));
    cartMesh.add(pin);

    const theta = start * DEG;
    const hinge = point(0, height, POLE_OFFSET);
    const half = Model.half;
    const poleSize = [Model.pole.width, Model.pole.length, Model.pole.width];
    const poleCenter = hinge.clone().add(new THREE.Vector3(half * Math.sin(theta), half * Math.cos(theta), 0));
    // A turn about -Z of the left-handed frame by theta is a turn about +Z
    // here by -theta: the top of the pole leans to +X.
    const poleRotation = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), -theta);
    // The pole touches nothing.
    const pole = articulation.addLink('pole', cart, poleCenter, poleRotation, null,
        [{ type: 'box', size: poleSize, friction: 0.4, group: POLE_GROUP, mask: 0 }], [0, 0]);
    setMassProperties(pole, Model.pole.mass, boxInertia(poleSize, Model.pole.mass));
    const poleMesh = boxMesh(poleSize, poleCenter, '#e08a1e');
    poleMesh.quaternion.copy(poleRotation);
    meshes.push({ body: pole, mesh: poleMesh });
    // The hinge: the pole turns freely about Z on the front of the cart. Its
    // position is 0 where the pole starts.
    const turn = articulation.revoluteFromBuild(pole, hinge, new THREE.Vector3(0, 0, 1),
        { min: null, max: null, torque: HOLD_TORQUE });
    frictionless(turn);
    articulation.finish();
    return {
        articulation: articulation, rail: rail, cart: cart, pole: pole, slide: slide, turn: turn, meshes: meshes,
        theta: theta, raw: theta, x: 0, rates: [0, 0], first: true, held: true
    };
}

// Lets go of the pole: from now on PhysX moves it, from rest. The drive that
// held its hinge is switched off.
function release() {
    if (!rig.held) {
        return;
    }
    const record = rig.turn;
    record.drive.damping = 0;
    record.envelope.maxEffort = 0;
    record.drive.envelope = record.envelope;
    record.joint.setDriveParams(record.axis, record.drive);
    for (const joint of [rig.slide, rig.turn]) {
        joint.joint.setJointVelocity(joint.axis, 0);
    }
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
    // The world has the gravity of the model, and every body takes it once.
    // The Babylon.js sample needs a millionth of gravity in its world, which
    // every body takes a million times over, because Havok slows bodies in
    // joints that move slowly. PhysX does not: in this world a free swing of
    // 15 degrees keeps its period (1.1951 s on the equations, 1.1950 s at 240
    // steps a second) and loses 0.014, 0.007 and 0.003 degrees in 6 s at 240,
    // 480 and 960 steps a second (Havok: 1.15, 0.59 and 0.30), the same to
    // the last digit with gravity put on the bodies as a force in a world
    // without it. The articulation lets the centre of mass of the cart and the
    // pole drift along the rail by 0.21, 0.10 and 0.05 mm in that time, where
    // nothing pushes it; 960 steps a second keep this smallest too.
    world = new PhysicsWorld(-Model.G, TIME_STEP);
    root = new THREE.Group();
    stage.scene.add(root);
    layer = new THREE.Group();
    overlay.add(layer);
    world.addStatic('floor', new THREE.Vector3(0, -0.05, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [10, 0.10, 10], friction: 0.8, group: STOP_GROUP, mask: 0 }]);

    stats = freshStats();
    pendingPush = 0;
    lastPush = null;
    prediction = null;
    reading = null;
    rig = createRig(scenarioSettings().plan.start);
    // The cart and the pole start at rest.
    reading = [0, rig.theta, 0, 0];
    controller = newController();
    display = createDisplay();

    task = new CartPoleTask({ begin: beginStep, finish: function () {}, trouble: stepTrouble, mark: markStep, ended: programEnded });
    viewer = new ShapeViewer(stage.scene);
    viewer.material.transparent = true;
    viewer.material.opacity = SHAPE_ALPHA;
    world.before.push(control);
}

// What the controller reads, as encoders give it: where the cart is, and the
// angle of the pole from straight up, counted on through whole turns. The
// rates are the change from step to step; the velocities that PhysX has for
// the bodies are not used.
function readState(dt) {
    const pose = bodyPose(rig.pole);
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(pose.rotation);
    const raw = Math.atan2(up.x, up.y);
    const theta = rig.theta + Model.wrap(raw - rig.raw);
    const x = bodyPose(rig.cart).position.x;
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
    const pose = bodyPose(rig.pole);
    return new THREE.Vector3(0, Model.pole.length / 2, 0).applyQuaternion(pose.rotation).add(pose.position);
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

// A force (N) or an impulse (N s) along X on a body at a point of the scene.
function pushAlongX(body, value, at, mode) {
    scratch.force.x = value;
    scratch.force.y = 0;
    scratch.force.z = 0;
    scratch.point.x = at.x;
    scratch.point.y = at.y;
    scratch.point.z = at.z;
    PhysX.PxRigidBodyExt.prototype.addForceAtPos(body.actor, scratch.force, scratch.point, mode, true);
}

// One step of the controller, before each step of PhysX.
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
    pushAlongX(rig.cart, force, bodyPose(rig.cart).position, PhysX.PxForceModeEnum.eFORCE);
    if (pendingPush !== 0) {
        pushAlongX(rig.pole, pendingPush, poleTip(), PhysX.PxForceModeEnum.eIMPULSE);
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

function nextStage() {
    if (!resetPending) {
        return;
    }
    const index = DEMO_SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    scenario = DEMO_SCENARIOS[(index + 1) % DEMO_SCENARIOS.length].key;
    resetSimulation(true);
}

// An arrow that starts on a point and points along +Y of its node.
function createArrow(hex) {
    const look = unlit(hex);
    const node = new THREE.Group();
    const head = new THREE.Mesh(new THREE.ConeGeometry(0.03, ARROW.head, 24), look);
    const shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.011, 0.011, 1, 16), look);
    node.add(head);
    node.add(shaft);
    node.visible = false;
    layer.add(node);
    return { node: node, head: head, shaft: shaft };
}

// Shows an arrow of `length` from `start` along `direction` (THREE.Vector3
// of this scene), or hides it.
function showArrow(arrow, start, direction, length) {
    arrow.node.visible = length > 0.01;
    if (length <= 0.01) {
        return;
    }
    arrow.node.position.copy(start);
    arrow.node.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), direction);
    const shaft = Math.max(0.001, length - ARROW.head);
    arrow.shaft.scale.y = shaft;
    arrow.shaft.position.y = shaft / 2;
    arrow.head.position.y = shaft + ARROW.head / 2;
}

// What is drawn besides the bodies: the arrows, the place where the cart is
// wanted, marks on the track every 0.1 m, and the cart and the pole of the
// linear model. None of it is a body of PhysX.
function createDisplay() {
    const result = {};
    result.force = createArrow('#1d4ed8');
    result.push = createArrow('#dc2626');
    const height = Model.track.height;
    const front = -0.031;
    const ticks = [];
    for (let i = -10; i <= 10; i++) {
        const tall = i % 5 === 0 ? 0.03 : 0.015;
        const y = height - Model.cart.size[1] / 2 - 0.04;
        const top = point(i / 10, y, front);
        const bottom = point(i / 10, y - tall, front);
        ticks.push(top.x, top.y, top.z, bottom.x, bottom.y, bottom.z);
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.Float32BufferAttribute(ticks, 3));
    root.add(new THREE.LineSegments(geometry, new THREE.LineBasicMaterial({ color: 0x334155 })));
    // A cone of three sides that points down.
    result.wanted = new THREE.Mesh(new THREE.ConeGeometry(0.03, 0.07, 3), unlit('#16a34a'));
    result.wanted.rotation.z = Math.PI;
    root.add(result.wanted);
    const ghostLook = new THREE.MeshPhongMaterial({ color: new THREE.Color('#475569'), transparent: true, opacity: 0.35,
        depthWrite: false });
    result.ghostCart = new THREE.Mesh(new THREE.BoxGeometry(Model.cart.size[0] * 1.02, Model.cart.size[1] * 1.02,
        Model.cart.size[2] * 1.02), ghostLook);
    result.ghostPole = new THREE.Mesh(new THREE.BoxGeometry(Model.pole.width * 1.6, Model.pole.length, Model.pole.width * 1.6),
        ghostLook);
    for (const mesh of [result.ghostCart, result.ghostPole]) {
        mesh.visible = false;
        root.add(mesh);
    }
    return result;
}

function updateDisplay() {
    const force = controller.force;
    const top = bodyPose(rig.cart).position.add(point(0, Model.cart.size[1] / 2 + 0.06, 0.06));
    // A force of less than half a newton is not drawn; a small one is drawn
    // long enough to show its shaft.
    showArrow(display.force, top, new THREE.Vector3(Math.sign(force) || 1, 0, 0),
        Math.abs(force) < 0.5 ? 0 : Math.max(ARROW.head + 0.04, Math.abs(force) * ARROW.scale));
    const now = physicsTicks * TIME_STEP;
    if (lastPush && now - lastPush.time < ARROW.pushSeconds) {
        const direction = new THREE.Vector3(Math.sign(lastPush.impulse), 0, 0);
        showArrow(display.push, poleTip().sub(direction.clone().multiplyScalar(ARROW.pushLength)), direction, ARROW.pushLength);
    } else {
        showArrow(display.push, new THREE.Vector3(), new THREE.Vector3(1, 0, 0), 0);
    }
    const balancing = controller.mode === 'balance';
    display.wanted.visible = balancing;
    display.wanted.position.copy(point(controller.wanted, Model.track.height + Model.cart.size[1] / 2 + 0.2, POLE_OFFSET));
    const model = prediction && prediction.now && modelVisible && task.busy ? prediction.now : null;
    display.ghostCart.visible = Boolean(model);
    display.ghostPole.visible = Boolean(model);
    if (model) {
        display.ghostCart.position.copy(point(model[0], Model.track.height, 0));
        display.ghostPole.position.copy(point(model[0] + Model.half * Math.sin(model[1]),
            Model.track.height + Model.half * Math.cos(model[1]), POLE_OFFSET));
        display.ghostPole.quaternion.setFromAxisAngle(new THREE.Vector3(0, 0, 1), -model[1]);
    }
}

// The swing period that PhysX gives: the mean time between passes of the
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

function draw() {
    for (const entry of rig.meshes) {
        syncObject(entry.body.actor, entry.mesh);
    }
    viewer.update();
    updateReadouts();
    stage.render();
    // The arrows are drawn over the scene, as the rendering group of the
    // Babylon.js sample draws them.
    const renderer = stage.renderer;
    renderer.autoClear = false;
    renderer.clearDepth();
    renderer.render(overlay, stage.camera);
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
    const old = { world: world, root: root, layer: layer, viewer: viewer };
    stage.scene.remove(root);
    overlay.remove(layer);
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
    disposeObject(old.root);
    disposeObject(old.layer);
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
        resetSimulation();
    });
    syncControls();
}

// The state and functions that tests/threejs-physx/cart_pole.js uses. The
// state of the cart and the pole is the same in the left-handed frame of the
// Babylon.js sample and here: the mirror of Z changes neither X nor the angle
// of the pole in the plane of X and Y.
window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    MANUAL_PUSH: MANUAL_PUSH,
    HOLD_TORQUE: HOLD_TORQUE,
    DEFAULTS: DEFAULTS,
    SCENARIOS: SCENARIOS,
    DEMO_SCENARIOS: DEMO_SCENARIOS,
    Model: Model,
    Ctl: Ctl,
    P: P,
    THREE: THREE,
    get PhysX() { return PhysX; },
    get world() { return world; },
    get stage() { return stage; },
    get viewer() { return viewer; },
    get rig() { return rig; },
    get controller() { return controller; },
    get task() { return task; },
    get stats() { return stats; },
    get reading() { return reading; },
    get prediction() { return prediction; },
    get lastPush() { return lastPush; },
    get display() { return display; },
    get settings() { return settings; },
    set settings(value) { settings = value; },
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
    bodyPose: bodyPose,
    applyForce: applyForce,
    poleTip: poleTip,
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
    startLoop: startLoop,
    stopLoop: stopLoop,
    advanceFrame: function (milliseconds) { world.advance(milliseconds); },
    draw: draw,
    counts: function () {
        const memory = stage.renderer.info.memory;
        return { shapes: shapeCount(), bodies: world.bodies.length,
            objects: objectCount(stage.scene) + objectCount(overlay),
            wireframes: viewer.entries.size, geometries: memory.geometries, textures: memory.textures };
    }
};

async function init() {
    stage = createStage(canvas, { alpha: CAMERA[0], beta: CAMERA[1], radius: CAMERA[2],
        target: point(CAMERA[3], CAMERA[4], CAMERA[5]), minDistance: 1.5, maxDistance: 12 });
    // The floor and the grid in the colours of the Babylon.js sample.
    for (const child of stage.scene.children) {
        if (child.isMesh && child.receiveShadow) {
            child.material.color.set('#8c96a3');
        } else if (child.isLineSegments) {
            child.material.color.set('#a3b1c2');
        }
    }
    overlay = new THREE.Scene();
    PhysX = (await loadPhysX()).PhysX;
    scratch.force = new PhysX.PxVec3(0, 0, 0);
    scratch.point = new PhysX.PxVec3(0, 0, 0);
    const gl = stage.renderer.getContext();
    document.getElementById('status').textContent = (gl instanceof WebGL2RenderingContext ? 'WebGL 2' : 'WebGL 1') +
        ' | PhysX ' + physxVersion() + ' | Physics: 960 Hz';
    createWorld();
    setupControls();
    document.getElementById('controls').disabled = false;
    startLoop();
}

init().catch(reportError);
