// The controller and Havok step 960 times a second: Havok damps a swing a
// little in every step (see createScene), and less with shorter steps.
const TIME_STEP = 1 / 960;
const DEG = Math.PI / 180;
const Model = CartPoleModel;
const Ctl = CartPoleController;
const P = CartPolePrograms;
// The gravity of the Havok world is this many times weaker than gravity, and
// every body takes it this many times over (see createScene).
let gravityScale = 1e6;
// The weights of the LQR on the angle of the pole and on the rates, and on
// the force. The weight on the cart position is a setting.
const ANGLE_WEIGHT = 100;
const RATE_WEIGHTS = [1, 1];
const FORCE_WEIGHT = 0.1;
// Push the Pole gives a push of this much across the top of the pole (N s).
const MANUAL_PUSH = 0.1;
// The pole is this far in front of the cart (m): from the middle of the cart
// to the middle of the pole, toward the camera.
const POLE_OFFSET = -0.1;
const CART_GROUP = 1;
const STOP_GROUP = 2;
// The lines of the collision shapes are drawn at this share of their colour.
const SHAPE_ALPHA = 0.3;
// The arrow of the motor is this long for every newton (m), and a push is
// drawn for this long (s).
const ARROW = { scale: 0.02, head: 0.07, pushSeconds: 0.35, pushLength: 0.35 };
const DEMO_START_SECONDS = 0.5;
const DEMO_PAUSE_SECONDS = 2.5;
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

let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let physicsViewer;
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

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    if (engine) {
        engine.stopRenderLoop();
    }
}

async function createEngine() {
    const requested = new URLSearchParams(location.search).get('renderer') || 'auto';
    if (!['auto', 'webgl', 'webgpu'].includes(requested)) {
        throw new Error('Unknown renderer. Use auto, webgl or webgpu.');
    }
    let fallback = '';
    if (requested !== 'webgl') {
        let gpuEngine;
        try {
            if (await BABYLON.WebGPUEngine.IsSupportedAsync) {
                gpuEngine = new BABYLON.WebGPUEngine(canvas, { antialias: true });
                await gpuEngine.initAsync({
                    jsPath: RoboticsCdn.shaderFile('glslang/glslang.js'),
                    wasmPath: RoboticsCdn.shaderFile('glslang/glslang.wasm')
                }, {
                    jsPath: RoboticsCdn.shaderFile('twgsl/twgsl.js'),
                    wasmPath: RoboticsCdn.shaderFile('twgsl/twgsl.wasm')
                });
                document.getElementById('status').textContent = 'WebGPU | Havok | Physics: 960 Hz';
                return gpuEngine;
            }
            fallback = 'WebGPU unavailable';
        } catch (error) {
            console.warn('WebGPU initialization failed; falling back to WebGL.', error);
            fallback = 'WebGPU initialization failed: ' + error.message;
            if (gpuEngine) {
                try {
                    gpuEngine.dispose();
                } catch (disposeError) {
                    console.warn('Could not fully dispose the partially initialized WebGPU engine.', disposeError);
                }
            }
            const replacement = canvas.cloneNode(false);
            canvas.replaceWith(replacement);
            canvas = replacement;
        }
    }
    const glEngine = new BABYLON.Engine(canvas, true);
    document.getElementById('status').textContent = 'WebGL ' + glEngine.webGLVersion +
        ' | Havok | Physics: 960 Hz' + (fallback ? ' | ' + fallback + '; using WebGL.' : '');
    return glEngine;
}

function material(name, hex, currentScene) {
    const result = new BABYLON.StandardMaterial(name, currentScene);
    result.diffuseColor = BABYLON.Color3.FromHexString(hex);
    result.specularColor.set(0.18, 0.18, 0.18);
    return result;
}

function unlit(name, hex, currentScene) {
    const result = material(name, hex, currentScene);
    result.emissiveColor = result.diffuseColor;
    result.disableLighting = true;
    return result;
}

function rotate(vector, quaternion) {
    const result = new BABYLON.Vector3();
    vector.rotateByQuaternionToRef(quaternion, result);
    return result;
}

function localPoint(mesh, worldPoint) {
    return rotate(worldPoint.subtract(mesh.position), mesh.rotationQuaternion.conjugate());
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

function box(name, size, center, hex, currentScene, shadow) {
    const mesh = BABYLON.MeshBuilder.CreateBox(name, { width: size[0], height: size[1], depth: size[2] }, currentScene);
    mesh.position.copyFrom(center);
    mesh.rotationQuaternion = BABYLON.Quaternion.Identity();
    mesh.material = material(name + '-material', hex, currentScene);
    if (shadow) {
        shadow.addShadowCaster(mesh);
    }
    return mesh;
}

// A body of Havok for a box mesh. A moving body has no damping of its own,
// is never put to sleep, and takes the weak gravity of the world
// `gravityScale` times over; its moments of inertia are those of the box.
function boxBody(mesh, mass, membership, collide, currentScene) {
    const aggregate = new BABYLON.PhysicsAggregate(mesh, BABYLON.PhysicsShapeType.BOX,
        { mass: mass, friction: 0.4, restitution: 0 }, currentScene);
    aggregate.shape.filterMembershipMask = membership;
    aggregate.shape.filterCollideMask = collide;
    if (mass > 0) {
        const size = mesh.getBoundingInfo().boundingBox.extendSize.scale(2);
        const x = size.x * size.x;
        const y = size.y * size.y;
        const z = size.z * size.z;
        aggregate.body.setGravityFactor(gravityScale);
        aggregate.body.setLinearDamping(0);
        aggregate.body.setAngularDamping(0);
        // Havok takes the moments of inertia for a mass of 1.
        aggregate.body.setMassProperties({
            mass: mass,
            centerOfMass: BABYLON.Vector3.Zero(),
            inertia: new BABYLON.Vector3((y + z) / 12, (x + z) / 12, (x + y) / 12),
            inertiaOrientation: BABYLON.Quaternion.Identity()
        });
        currentScene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(aggregate.body,
            BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
    }
    return aggregate;
}

// The track, its end stops, the cart on a slider joint and the pole on a
// hinge joint, with the pole `start` degrees from straight up.
function createRig(currentScene, shadow, start) {
    const A = BABYLON.PhysicsConstraintAxis;
    const height = Model.track.height;
    const cartSize = Model.cart.size;
    const railLength = 2 * (Model.track.travel + cartSize[0] / 2) + 0.5;
    const rail = box('rail', [railLength, 0.04, 0.06], new BABYLON.Vector3(0, height - cartSize[1] / 2 - 0.02, 0),
        '#7b8794', currentScene, shadow);
    const railAggregate = boxBody(rail, 0, STOP_GROUP, 0, currentScene);
    const statics = [railAggregate];
    for (const side of [-1, 1]) {
        const post = box('post-' + (side < 0 ? 'left' : 'right'), [0.06, height - 0.08, 0.06],
            new BABYLON.Vector3(side * (railLength / 2 - 0.04), (height - 0.08) / 2, 0.05), '#5f6b7a', currentScene, shadow);
        statics.push(boxBody(post, 0, STOP_GROUP, 0, currentScene));
        // An end stop on the track: the cart runs into it.
        const stop = box('stop-' + (side < 0 ? 'left' : 'right'), [0.06, 0.14, 0.18],
            new BABYLON.Vector3(side * (Model.track.travel + cartSize[0] / 2 + 0.03), height, 0), '#c2410c', currentScene, shadow);
        statics.push(boxBody(stop, 0, STOP_GROUP, CART_GROUP, currentScene));
    }
    const cart = box('cart', cartSize, new BABYLON.Vector3(0, height, 0), '#2f6fb3', currentScene, shadow);
    const cartAggregate = boxBody(cart, Model.cart.mass, CART_GROUP, STOP_GROUP, currentScene);
    // The slider: the cart moves along X on the rail and cannot turn. Its
    // limits are wider than the end stops, which are what stops the cart.
    const slide = new BABYLON.Physics6DoFConstraint({
        pivotA: localPoint(rail, cart.position), pivotB: BABYLON.Vector3.Zero(),
        axisA: BABYLON.Axis.X, axisB: BABYLON.Axis.X, perpAxisA: BABYLON.Axis.Y, perpAxisB: BABYLON.Axis.Y, collision: false
    }, [
        { axis: A.LINEAR_X, minLimit: -railLength / 2, maxLimit: railLength / 2 },
        { axis: A.LINEAR_Y, minLimit: 0, maxLimit: 0 },
        { axis: A.LINEAR_Z, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_X, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
    ], currentScene);
    railAggregate.body.addConstraint(cartAggregate.body, slide);
    // Wheels and the pin of the hinge, drawn only.
    const dark = material('wheel-material', '#334155', currentScene);
    for (const x of [-0.1, 0.1]) {
        for (const z of [-0.05, 0.05]) {
            const wheel = BABYLON.MeshBuilder.CreateCylinder('wheel', { diameter: 0.05, height: 0.02, tessellation: 20 }, currentScene);
            wheel.rotation.x = Math.PI / 2;
            wheel.position.set(x, -cartSize[1] / 2 + 0.005, z * 1.7);
            wheel.material = dark;
            wheel.parent = cart;
            wheel.isPickable = false;
        }
    }
    const pin = BABYLON.MeshBuilder.CreateCylinder('pin', { diameter: 0.03, height: Math.abs(POLE_OFFSET) - 0.005, tessellation: 20 }, currentScene);
    pin.rotation.x = Math.PI / 2;
    pin.position.set(0, 0, POLE_OFFSET / 2 - 0.005);
    pin.material = dark;
    pin.parent = cart;
    pin.isPickable = false;

    const theta = start * DEG;
    const hinge = new BABYLON.Vector3(0, height, POLE_OFFSET);
    const half = Model.half;
    const pole = box('pole', [Model.pole.width, Model.pole.length, Model.pole.width],
        hinge.add(new BABYLON.Vector3(half * Math.sin(theta), half * Math.cos(theta), 0)), '#e08a1e', currentScene, shadow);
    pole.rotationQuaternion = BABYLON.Quaternion.RotationAxis(BABYLON.Axis.Z, -theta);
    // The pole touches nothing.
    const poleAggregate = boxBody(pole, Model.pole.mass, 4, 0, currentScene);
    // The hinge: the pole turns freely about Z on the front of the cart.
    const turn = new BABYLON.Physics6DoFConstraint({
        pivotA: localPoint(cart, hinge), pivotB: localPoint(pole, hinge),
        axisA: BABYLON.Axis.Z, axisB: BABYLON.Axis.Z, perpAxisA: BABYLON.Axis.X,
        perpAxisB: rotate(BABYLON.Axis.X, pole.rotationQuaternion.conjugate()), collision: false
    }, [
        { axis: A.LINEAR_X, minLimit: 0, maxLimit: 0 },
        { axis: A.LINEAR_Y, minLimit: 0, maxLimit: 0 },
        { axis: A.LINEAR_Z, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
    ], currentScene);
    cartAggregate.body.addConstraint(poleAggregate.body, turn);
    // The pole is held where it starts until a program starts or it is
    // pushed (release): it moves only with its hinge as a body that Havok
    // does not move.
    poleAggregate.body.setMotionType(BABYLON.PhysicsMotionType.ANIMATED);
    return {
        cart: cart, pole: pole, cartAggregate: cartAggregate, poleAggregate: poleAggregate, statics: statics,
        constraints: [slide, turn], theta: theta, raw: theta, x: 0, rates: [0, 0], first: true, held: true,
        poleMass: poleAggregate.body.getMassProperties()
    };
}

// Lets go of the pole: from now on Havok moves it, from rest.
function release() {
    if (!rig.held) {
        return;
    }
    const body = rig.poleAggregate.body;
    body.setMotionType(BABYLON.PhysicsMotionType.DYNAMIC);
    body.setMassProperties(rig.poleMass);
    body.setLinearVelocity(BABYLON.Vector3.Zero());
    body.setAngularVelocity(BABYLON.Vector3.Zero());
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

function createScene() {
    const currentScene = new BABYLON.Scene(engine);
    currentScene.clearColor = new BABYLON.Color4(0.97, 0.98, 0.99, 1);
    // Havok slows every body that hangs in a joint and moves slower than
    // about 0.1 m/s, in proportion to the gravity of its world (see the
    // Impedance Control sample). A pole that stands nearly still at the top
    // is such a body. So the world of this sample has a millionth of
    // gravity, and every body takes it a million times over (boxBody): the
    // bodies weigh what they should.
    // Havok also takes a little energy out of a swing in every step: a free
    // swing of 15 degrees loses 1.2 degrees in 6 s at 240 steps a second,
    // and 0.3 degrees at 960 steps a second. Hence the 960 steps.
    currentScene.enablePhysics(new BABYLON.Vector3(0, -Model.G / gravityScale, 0), new BABYLON.HavokPlugin(false, havok));
    currentScene.getPhysicsEngine().setTimeStep(TIME_STEP);
    currentScene.getPhysicsEngine().setSubTimeStep(TIME_STEP * 1000);
    const camera = new BABYLON.ArcRotateCamera('camera', CAMERA[0], CAMERA[1], CAMERA[2],
        new BABYLON.Vector3(CAMERA[3], CAMERA[4], CAMERA[5]), currentScene);
    camera.attachControl(canvas, true);
    camera.lowerRadiusLimit = 1.5;
    camera.upperRadiusLimit = 12;
    camera.upperBetaLimit = Math.PI / 2.02;
    camera.wheelDeltaPercentage = 0.01;
    const hemi = new BABYLON.HemisphericLight('hemi', new BABYLON.Vector3(0, 1, 0), currentScene);
    hemi.intensity = 0.7;
    hemi.groundColor = new BABYLON.Color3(0.4, 0.4, 0.4);
    const sun = new BABYLON.DirectionalLight('sun', new BABYLON.Vector3(-0.3, -1, 0.5), currentScene);
    sun.position.set(2, 7, -4);
    sun.intensity = 0.7;
    const shadow = new BABYLON.ShadowGenerator(2048, sun);
    shadow.useBlurExponentialShadowMap = true;
    shadow.blurKernel = 16;
    const ground = BABYLON.MeshBuilder.CreateBox('floor', { width: 10, height: 0.10, depth: 10 }, currentScene);
    ground.position.y = -0.05;
    ground.rotationQuaternion = BABYLON.Quaternion.Identity();
    // Only the floor takes shadows.
    ground.material = material('floor-material', '#636b76', currentScene);
    ground.receiveShadows = true;
    const groundAggregate = new BABYLON.PhysicsAggregate(ground, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: 0.8, restitution: 0 }, currentScene);
    groundAggregate.shape.filterMembershipMask = STOP_GROUP;
    groundAggregate.shape.filterCollideMask = 0;
    const lines = [];
    for (let i = -5; i <= 5; i++) {
        lines.push([new BABYLON.Vector3(i, 0.002, -5), new BABYLON.Vector3(i, 0.002, 5)]);
        lines.push([new BABYLON.Vector3(-5, 0.002, i), new BABYLON.Vector3(5, 0.002, i)]);
    }
    const grid = BABYLON.MeshBuilder.CreateLineSystem('grid-1m', { lines: lines }, currentScene);
    grid.color = BABYLON.Color3.FromHexString('#a3b1c2');
    grid.isPickable = false;

    stats = freshStats();
    pendingPush = 0;
    lastPush = null;
    prediction = null;
    reading = null;
    rig = createRig(currentScene, shadow, scenarioSettings().plan.start);
    // The cart and the pole start at rest.
    reading = [0, rig.theta, 0, 0];
    fixtures = [groundAggregate].concat(rig.statics);
    controller = newController();
    display = createDisplay(currentScene);

    task = new CartPoleTask({ begin: beginStep, finish: function () {}, trouble: stepTrouble, mark: markStep, ended: programEnded });
    physicsViewer = new BABYLON.Debug.PhysicsViewer(currentScene);
    currentScene.onBeforePhysicsObservable.add(function () { control(TIME_STEP); });
    currentScene.onAfterRenderObservable.add(updateReadouts);
    return currentScene;
}

// What the controller reads, as encoders give it: where the cart is, and the
// angle of the pole from straight up, counted on through whole turns. The
// rates are the change from step to step; the velocities that Havok has for
// the bodies are not used.
function readState(dt) {
    const up = rotate(BABYLON.Axis.Y, rig.pole.rotationQuaternion);
    const raw = Math.atan2(up.x, up.y);
    const theta = rig.theta + Model.wrap(raw - rig.raw);
    const x = rig.cart.position.x;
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
    return rig.pole.position.add(rotate(new BABYLON.Vector3(0, Model.pole.length / 2, 0), rig.pole.rotationQuaternion));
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

// One step of the controller, before each step of Havok.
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
    rig.cartAggregate.body.applyForce(new BABYLON.Vector3(force, 0, 0), rig.cart.position);
    if (pendingPush !== 0) {
        const tip = poleTip();
        rig.poleAggregate.body.applyImpulse(new BABYLON.Vector3(pendingPush, 0, 0), tip);
        lastPush = { impulse: pendingPush, time: physicsTicks * TIME_STEP };
        pendingPush = 0;
    }
    if (autoDemo && task.done) {
        demoWait += dt;
        if (demoWait > DEMO_PAUSE_SECONDS && !resetPending) {
            // The next stage needs a new scene, which cannot be made in the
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
function createArrow(name, hex, currentScene) {
    const look = unlit(name + '-material', hex, currentScene);
    const node = new BABYLON.TransformNode(name, currentScene);
    node.rotationQuaternion = BABYLON.Quaternion.Identity();
    const head = BABYLON.MeshBuilder.CreateCylinder(name + '-head',
        { height: ARROW.head, diameterTop: 0, diameterBottom: 0.06, tessellation: 24 }, currentScene);
    const shaft = BABYLON.MeshBuilder.CreateCylinder(name + '-shaft', { height: 1, diameter: 0.022, tessellation: 16 }, currentScene);
    for (const mesh of [head, shaft]) {
        mesh.material = look;
        mesh.parent = node;
        mesh.isPickable = false;
        mesh.renderingGroupId = 1;
    }
    node.setEnabled(false);
    return { node: node, head: head, shaft: shaft };
}

// Shows an arrow of `length` from `start` along `direction`, or hides it.
function showArrow(arrow, start, direction, length) {
    arrow.node.setEnabled(length > 0.01);
    if (length <= 0.01) {
        return;
    }
    arrow.node.position.copyFrom(start);
    BABYLON.Quaternion.FromUnitVectorsToRef(BABYLON.Axis.Y, direction, arrow.node.rotationQuaternion);
    const shaft = Math.max(0.001, length - ARROW.head);
    arrow.shaft.scaling.y = shaft;
    arrow.shaft.position.y = shaft / 2;
    arrow.head.position.y = shaft + ARROW.head / 2;
}

// What is drawn besides the bodies: the arrows, the place where the cart is
// wanted, marks on the track every 0.1 m, and the cart and the pole of the
// linear model. None of it is a body of Havok.
function createDisplay(currentScene) {
    const result = {};
    result.force = createArrow('force-arrow', '#1d4ed8', currentScene);
    result.push = createArrow('push-arrow', '#dc2626', currentScene);
    const height = Model.track.height;
    const front = -0.031;
    const ticks = [];
    for (let i = -10; i <= 10; i++) {
        const tall = i % 5 === 0 ? 0.03 : 0.015;
        const y = height - Model.cart.size[1] / 2 - 0.04;
        ticks.push([new BABYLON.Vector3(i / 10, y, front), new BABYLON.Vector3(i / 10, y - tall, front)]);
    }
    const scale = BABYLON.MeshBuilder.CreateLineSystem('track-marks', { lines: ticks }, currentScene);
    scale.color = BABYLON.Color3.FromHexString('#334155');
    scale.isPickable = false;
    result.wanted = BABYLON.MeshBuilder.CreateCylinder('wanted-mark',
        { height: 0.07, diameterTop: 0, diameterBottom: 0.06, tessellation: 3 }, currentScene);
    result.wanted.rotation.z = Math.PI;
    result.wanted.material = unlit('wanted-material', '#16a34a', currentScene);
    result.wanted.isPickable = false;
    const ghostLook = material('ghost-material', '#475569', currentScene);
    ghostLook.alpha = 0.35;
    result.ghostCart = BABYLON.MeshBuilder.CreateBox('ghost-cart',
        { width: Model.cart.size[0] * 1.02, height: Model.cart.size[1] * 1.02, depth: Model.cart.size[2] * 1.02 }, currentScene);
    result.ghostPole = BABYLON.MeshBuilder.CreateBox('ghost-pole',
        { width: Model.pole.width * 1.6, height: Model.pole.length, depth: Model.pole.width * 1.6 }, currentScene);
    result.ghostPole.rotationQuaternion = BABYLON.Quaternion.Identity();
    for (const mesh of [result.ghostCart, result.ghostPole]) {
        mesh.material = ghostLook;
        mesh.isPickable = false;
        mesh.setEnabled(false);
    }
    return result;
}

function updateDisplay() {
    const force = controller.force;
    const top = rig.cart.position.add(new BABYLON.Vector3(0, Model.cart.size[1] / 2 + 0.06, 0.06));
    // A force of less than half a newton is not drawn; a small one is drawn
    // long enough to show its shaft.
    showArrow(display.force, top, new BABYLON.Vector3(Math.sign(force) || 1, 0, 0),
        Math.abs(force) < 0.5 ? 0 : Math.max(ARROW.head + 0.04, Math.abs(force) * ARROW.scale));
    const now = physicsTicks * TIME_STEP;
    if (lastPush && now - lastPush.time < ARROW.pushSeconds) {
        const direction = new BABYLON.Vector3(Math.sign(lastPush.impulse), 0, 0);
        showArrow(display.push, poleTip().subtract(direction.scale(ARROW.pushLength)), direction, ARROW.pushLength);
    } else {
        showArrow(display.push, BABYLON.Vector3.Zero(), BABYLON.Axis.X, 0);
    }
    const balancing = controller.mode === 'balance';
    display.wanted.setEnabled(balancing);
    display.wanted.position.set(controller.wanted, Model.track.height + Model.cart.size[1] / 2 + 0.2, POLE_OFFSET);
    const model = prediction && prediction.now && modelVisible && task.busy ? prediction.now : null;
    display.ghostCart.setEnabled(Boolean(model));
    display.ghostPole.setEnabled(Boolean(model));
    if (model) {
        display.ghostCart.position.set(model[0], Model.track.height, 0);
        display.ghostPole.position.set(model[0] + Model.half * Math.sin(model[1]),
            Model.track.height + Model.half * Math.cos(model[1]), POLE_OFFSET);
        BABYLON.Quaternion.RotationAxisToRef(BABYLON.Axis.Z, -model[1], display.ghostPole.rotationQuaternion);
    }
}

// The swing period that Havok gives: the mean time between passes of the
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

function setDemo(enabled) {
    autoDemo = enabled;
    demoWait = 0;
    resetPending = false;
    document.getElementById('demo').checked = enabled;
}

function setPaused(value) {
    paused = value;
    scene.physicsEnabled = !paused;
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

// Advances the simulation by one physics tick while paused.
function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    control(TIME_STEP);
    const physics = scene.getPhysicsEngine();
    physics.getPhysicsPlugin().executeStep(TIME_STEP, physics.getBodies());
    updateReadouts();
}

function shapeBodies() {
    return [rig.cartAggregate, rig.poleAggregate].concat(fixtures);
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const aggregate of shapeBodies()) {
        if (visible) {
            const mesh = physicsViewer.showBody(aggregate.body);
            if (mesh && mesh.material) {
                mesh.material.alpha = SHAPE_ALPHA;
            }
        } else {
            physicsViewer.hideBody(aggregate.body);
        }
    }
}

// A new scene. The Auto Demo keeps its count of programs from stage to stage.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
    }
    physicsViewer.dispose();
    rig.constraints.forEach(function (constraint) { constraint.dispose(); });
    shapeBodies().forEach(function (aggregate) { aggregate.dispose(); });
    scene.dispose();
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
    scene = createScene();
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
        resetSimulation();
    });
    syncControls();
}

async function init() {
    engine = await createEngine();
    engine.renderEvenInBackground = false;
    havok = await HavokPhysics({ locateFile: RoboticsCdn.havokFile });
    scene = createScene();
    setupControls();
    document.getElementById('controls').disabled = false;
    engine.runRenderLoop(function () { scene.render(); });
    new ResizeObserver(function () { engine.resize(); }).observe(canvas);
    window.addEventListener('resize', function () { engine.resize(); });
}

init().catch(reportError);
