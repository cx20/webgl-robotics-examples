const TIME_STEP = 1 / 240;
const GRAVITY = 9.81;
// The line runs along +X. The slow infeed belt hands its boxes to the faster
// main belt, which stops each box at the station and then drops it into the chute.
const BELT = { top: 0.8, width: 0.5, thickness: 0.06 };
const INFEED = { start: -2.3, length: 1.6 };
const MAIN = { start: -0.69, length: 2.6 };
const MAIN_END = MAIN.start + MAIN.length;
// The infeed belt runs at this share of the main belt speed.
const SPEED_RATIO = 0.5;
// Low boxes: they slide before they could tip over.
const BOX = { length: 0.30, height: 0.20, width: 0.24 };
// Centre of a new box on the infeed belt.
const FEED_X = INFEED.start + 0.25;
// The photo-eye looks across the main belt. A box is stopped with its leading
// edge on the station line, this far behind the sensor.
const SENSOR_X = 0.75;
const STATION_DISTANCE = 0.35;
const STATION_X = SENSOR_X + STATION_DISTANCE;
const DWELL_SECONDS = 1;
const CHUTE = { length: 0.95, slope: 28 * Math.PI / 180, friction: 0.2 };
const GUIDE_FRICTION = 0.05;
// Distance between the transverse marks on the belts.
const MARK_PITCH = 0.2;
const DEFAULTS = { speed: 0.8, pitch: 0.5, scenario: 'normal' };
// Chart colors. The box whose speed is charted is tinted in its color.
const COLORS = { belt: '#666666', box: '#257de0' };
const CHART_SECONDS = 8;
// A chart sample is recorded on every fourth physics tick (60 Hz).
const CHART_TICKS = 4;
const DEMO_STAGES = [
    { scenario: 'normal', seconds: 14,
        label: 'Stage 1: normal. The speed ratio spaces the boxes, and each one stops on the station.' },
    { scenario: 'hard-stop', seconds: 10,
        label: 'Stage 2: hard stop. The belt brakes harder than friction can hold, and the boxes slide past the station.' },
    { scenario: 'low-friction', seconds: 12,
        label: 'Stage 3: low friction. The boxes slip whenever the belt starts or stops.' },
    { scenario: 'heavy', seconds: 10,
        label: 'Stage 4: 10 kg boxes with the hard stop. They slide as far as the 2 kg boxes.' }
];
let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let shadow;
let physicsViewer;
let charts;
// Fixed parts of the line, and the two belts.
let aggregates;
let belts;
let beam;
let materials;
let line;
let boxes;
let nextBoxId;
let sensor;
let indexBox;
let pendingStop;
let tracked;
let stats;
let physicsTicks = 0;
let autoDemo = false;
let paused = false;
let shapesVisible = true;
let demoStage = 0;
let demoTicks = 0;
let scenario = DEFAULTS.scenario;
let friction = 0.6;
let boxMass = 2;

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
                document.getElementById('status').textContent = 'WebGPU | Havok | Physics: 240 Hz';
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
            // A canvas already bound to WebGPU cannot be rebound to WebGL.
            const replacement = canvas.cloneNode(false);
            canvas.replaceWith(replacement);
            canvas = replacement;
        }
    }
    const glEngine = new BABYLON.Engine(canvas, true);
    document.getElementById('status').textContent = 'WebGL ' + glEngine.webGLVersion +
        ' | Havok | Physics: 240 Hz' + (fallback ? ' | ' + fallback + '; using WebGL.' : '');
    return glEngine;
}

function material(name, hex, currentScene) {
    const result = new BABYLON.StandardMaterial(name, currentScene);
    result.diffuseColor = BABYLON.Color3.FromHexString(hex);
    result.specularColor.set(0.15, 0.15, 0.15);
    return result;
}

function surfaceMaterial(value) {
    return { friction: value, staticFriction: value, restitution: 0 };
}

// A box mesh without physics, for the frame of the line.
function decoration(name, dimensions, position, look, currentScene) {
    const mesh = BABYLON.MeshBuilder.CreateBox(name, dimensions, currentScene);
    mesh.position.copyFrom(position);
    mesh.material = look;
    mesh.isPickable = false;
    shadow.addShadowCaster(mesh);
    return mesh;
}

// Havok rounds the edges of a box or cylinder shape, and the physics viewer
// draws only the core of the shape, smaller by the radius of the edges on
// every side: 15 mm for a box and 5% of its smallest dimension for a
// cylinder. A convex hull has a radius of 1.5% of its smallest dimension, so
// the boxes and cylinders of this sample are convex hulls. A cylinder shape
// of Havok is a prism with 16 sides, and so is its hull here. The body keeps
// the mass properties of the box or the cylinder.
function hullAggregate(mesh, shapeType, options, currentScene) {
    const size = mesh.getBoundingInfo().boundingBox.extendSize.scale(2);
    const round = shapeType === BABYLON.PhysicsShapeType.CYLINDER;
    const source = round
        ? BABYLON.MeshBuilder.CreateCylinder('hull-source',
            { diameter: size.x, height: size.y, tessellation: 16 }, currentScene)
        : mesh;
    const aggregate = new BABYLON.PhysicsAggregate(mesh, BABYLON.PhysicsShapeType.CONVEX_HULL,
        Object.assign({}, options, { mesh: source }), currentScene);
    if (round) {
        source.dispose();
    }
    if (options.mass > 0) {
        const x = size.x * size.x;
        const y = size.y * size.y;
        const z = size.z * size.z;
        // Havok takes the moments of inertia for a mass of 1.
        aggregate.body.setMassProperties({
            mass: options.mass,
            centerOfMass: BABYLON.Vector3.Zero(),
            inertia: round
                ? new BABYLON.Vector3((3 * x / 4 + y) / 12, x / 8, (3 * x / 4 + y) / 12)
                : new BABYLON.Vector3((y + z) / 12, (x + z) / 12, (x + y) / 12),
            inertiaOrientation: BABYLON.Quaternion.Identity()
        });
    }
    return aggregate;
}

// A static part of the line.
function fixture(name, dimensions, position, rotation, surface, look, currentScene) {
    const mesh = BABYLON.MeshBuilder.CreateBox(name, dimensions, currentScene);
    mesh.position.copyFrom(position);
    mesh.rotationQuaternion = rotation.clone();
    mesh.material = look;
    shadow.addShadowCaster(mesh);
    const aggregate = hullAggregate(mesh, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: surface, restitution: 0 }, currentScene);
    aggregate.shape.material = surfaceMaterial(surface);
    aggregates.push(aggregate);
    return mesh;
}

// A belt is one body that stays in place and carries the belt speed as its
// velocity: the pose is restored before every physics step, so only the
// friction of the moving surface acts on the boxes.
function createBelt(name, spec, currentScene) {
    const mesh = BABYLON.MeshBuilder.CreateBox(name,
        { width: spec.length, height: BELT.thickness, depth: BELT.width }, currentScene);
    mesh.position.set(spec.start + spec.length / 2, BELT.top - BELT.thickness / 2, 0);
    mesh.rotationQuaternion = BABYLON.Quaternion.Identity();
    mesh.material = materials.belt;
    mesh.receiveShadows = true;
    const aggregate = hullAggregate(mesh, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: friction, restitution: 0 }, currentScene);
    aggregate.shape.material = surfaceMaterial(friction);
    aggregate.body.setMotionType(BABYLON.PhysicsMotionType.ANIMATED);
    aggregate.body.setPrestepType(BABYLON.PhysicsPrestepType.TELEPORT);
    aggregate.body.disableSync = true;
    aggregates.push(aggregate);

    // Transverse marks that travel with the belt show its motion.
    const texture = new BABYLON.DynamicTexture(name + '-marks', { width: 128, height: 32 }, currentScene, true);
    const context = texture.getContext();
    context.fillStyle = '#2f3947';
    context.fillRect(0, 0, 128, 32);
    context.fillStyle = '#56647b';
    context.fillRect(0, 0, 8, 32);
    texture.update();
    texture.wrapU = BABYLON.Texture.WRAP_ADDRESSMODE;
    texture.uScale = spec.length / MARK_PITCH;
    const surface = BABYLON.MeshBuilder.CreateGround(name + '-surface',
        { width: spec.length, height: BELT.width }, currentScene);
    surface.position.set(mesh.position.x, BELT.top + 0.001, 0);
    const look = new BABYLON.StandardMaterial(name + '-surface-material', currentScene);
    look.diffuseTexture = texture;
    look.specularColor.set(0.05, 0.05, 0.05);
    surface.material = look;
    surface.receiveShadows = true;
    surface.isPickable = false;
    return { spec: spec, aggregate: aggregate, texture: texture, speed: 0, travel: 0 };
}

function createLine(currentScene) {
    const identity = BABYLON.Quaternion.Identity();
    const V = BABYLON.Vector3;
    belts = {
        infeed: createBelt('infeed-belt', INFEED, currentScene),
        main: createBelt('main-belt', MAIN, currentScene)
    };
    // Side guides keep the boxes on the belts.
    const guideLength = MAIN_END - INFEED.start;
    for (const side of [-1, 1]) {
        fixture('guide-' + (side < 0 ? 'near' : 'far'), { width: guideLength, height: 0.10, depth: 0.02 },
            new V(INFEED.start + guideLength / 2, BELT.top + 0.03, side * (BELT.width / 2 + 0.012)),
            identity, GUIDE_FRICTION, materials.frame, currentScene);
    }
    // The chute starts just below the end of the main belt.
    const slope = BABYLON.Quaternion.RotationAxis(BABYLON.Axis.Z, -CHUTE.slope);
    const along = new V(Math.cos(CHUTE.slope), -Math.sin(CHUTE.slope), 0);
    const normal = new V(Math.sin(CHUTE.slope), Math.cos(CHUTE.slope), 0);
    const top = new V(MAIN_END + 0.02, BELT.top - 0.02, 0);
    fixture('chute', { width: CHUTE.length, height: 0.03, depth: BELT.width + 0.06 },
        top.add(along.scale(CHUTE.length / 2)).subtract(normal.scale(0.015)),
        slope, CHUTE.friction, materials.chute, currentScene);
    for (const side of [-1, 1]) {
        fixture('chute-wall-' + (side < 0 ? 'near' : 'far'), { width: CHUTE.length, height: 0.10, depth: 0.02 },
            top.add(along.scale(CHUTE.length / 2)).add(normal.scale(0.035))
                .add(new V(0, 0, side * (BELT.width / 2 + 0.04))),
            slope, GUIDE_FRICTION, materials.frame, currentScene);
    }
    // Legs, the collection bin and the sensor posts are drawn only.
    for (const x of [INFEED.start + 0.15, INFEED.start + INFEED.length - 0.15,
        MAIN.start + 0.15, (MAIN.start + MAIN_END) / 2, MAIN_END - 0.15]) {
        for (const side of [-1, 1]) {
            decoration('leg', { width: 0.06, height: BELT.top - BELT.thickness, depth: 0.06 },
                new V(x, (BELT.top - BELT.thickness) / 2, side * (BELT.width / 2 - 0.02)),
                materials.frame, currentScene);
        }
    }
    const binX = MAIN_END + 0.02 + CHUTE.length * Math.cos(CHUTE.slope) + 0.28;
    decoration('bin-floor', { width: 0.8, height: 0.03, depth: 0.7 }, new V(binX, 0.015, 0),
        materials.frame, currentScene);
    for (const [dx, dz, width, depth] of [[-0.4, 0, 0.03, 0.7], [0.4, 0, 0.03, 0.7],
        [0, -0.35, 0.8, 0.03], [0, 0.35, 0.8, 0.03]]) {
        decoration('bin-wall', { width: width, height: 0.26, depth: depth },
            new V(binX + dx, 0.13, dz), materials.frame, currentScene);
    }
    for (const side of [-1, 1]) {
        decoration('sensor-post', { width: 0.04, height: 0.22, depth: 0.04 },
            new V(SENSOR_X, BELT.top + 0.11, side * (BELT.width / 2 + 0.06)), materials.sensor, currentScene);
        decoration('station-post', { width: 0.03, height: 0.34, depth: 0.03 },
            new V(STATION_X, BELT.top + 0.17, side * (BELT.width / 2 + 0.06)), materials.station, currentScene);
    }
    decoration('station-bar', { width: 0.03, height: 0.03, depth: BELT.width + 0.15 },
        new V(STATION_X, BELT.top + 0.34, 0), materials.station, currentScene);
    beam = BABYLON.MeshBuilder.CreateLines('sensor-beam', {
        points: [new V(SENSOR_X, sensorHeight(), -BELT.width / 2 - 0.06),
            new V(SENSOR_X, sensorHeight(), BELT.width / 2 + 0.06)],
        updatable: false
    }, currentScene);
    beam.isPickable = false;
}

function sensorHeight() {
    return BELT.top + 0.13;
}

function createScene() {
    const currentScene = new BABYLON.Scene(engine);
    currentScene.clearColor = new BABYLON.Color4(0.97, 0.98, 0.99, 1);
    const plugin = new BABYLON.HavokPlugin(false, havok);
    currentScene.enablePhysics(new BABYLON.Vector3(0, -GRAVITY, 0), plugin);
    currentScene.getPhysicsEngine().setTimeStep(TIME_STEP);
    currentScene.getPhysicsEngine().setSubTimeStep(TIME_STEP * 1000);

    // The camera looks along +Z from the near side, so the boxes travel to the right.
    const camera = new BABYLON.ArcRotateCamera('camera', -Math.PI / 2 - 0.35, 1.08,
        6.4, new BABYLON.Vector3(0.25, 0.62, 0), currentScene);
    // The line is long, so the view keeps its width on any canvas shape.
    camera.fovMode = BABYLON.Camera.FOVMODE_HORIZONTAL_FIXED;
    camera.fov = 0.95;
    camera.attachControl(canvas, true);
    camera.lowerRadiusLimit = 2.5;
    camera.upperRadiusLimit = 14;
    camera.upperBetaLimit = Math.PI / 2.02;
    camera.wheelDeltaPercentage = 0.01;
    camera.minZ = 0.05;
    const hemi = new BABYLON.HemisphericLight('hemi', new BABYLON.Vector3(0, 1, 0), currentScene);
    hemi.intensity = 0.8;
    const sun = new BABYLON.DirectionalLight('sun', new BABYLON.Vector3(0.4, -1, 0.6), currentScene);
    sun.position.set(-3, 6, -5);
    sun.intensity = 0.8;
    shadow = new BABYLON.ShadowGenerator(1024, sun);
    shadow.useBlurExponentialShadowMap = true;
    shadow.blurKernel = 16;
    materials = {
        belt: material('belt-material', '#2f3947', currentScene),
        frame: material('frame-material', '#8695a8', currentScene),
        chute: material('chute-material', '#a9b4c2', currentScene),
        sensor: material('sensor-material', '#b3261e', currentScene),
        station: material('station-material', '#1f7a4d', currentScene),
        box: material('box-material', '#c79a5f', currentScene),
        tracked: material('tracked-box-material', COLORS.box, currentScene)
    };
    aggregates = [];
    const ground = BABYLON.MeshBuilder.CreateBox('floor', { width: 14, height: 0.10, depth: 12 }, currentScene);
    ground.position.y = -0.05;
    ground.material = material('floor-material', '#636b76', currentScene);
    ground.receiveShadows = true;
    aggregates.push(hullAggregate(ground, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: 0.8, restitution: 0 }, currentScene));
    const lines = [];
    for (let i = -7; i <= 7; i++) {
        lines.push([new BABYLON.Vector3(i, 0.002, -6), new BABYLON.Vector3(i, 0.002, 6)]);
    }
    for (let i = -6; i <= 6; i++) {
        lines.push([new BABYLON.Vector3(-7, 0.002, i), new BABYLON.Vector3(7, 0.002, i)]);
    }
    const grid = BABYLON.MeshBuilder.CreateLineSystem('grid-1m', { lines: lines }, currentScene);
    grid.color = BABYLON.Color3.FromHexString('#a3b1c2');
    grid.isPickable = false;

    createLine(currentScene);
    const settings = Conveyor.SCENARIOS.find(function (entry) { return entry.key === scenario; });
    line = new Conveyor.LineController({
        speed: DEFAULTS.speed,
        ratio: SPEED_RATIO,
        acceleration: settings.acceleration,
        stationDistance: STATION_DISTANCE,
        dwellSeconds: DWELL_SECONDS,
        pitch: DEFAULTS.pitch
    });
    boxes = [];
    nextBoxId = 0;
    sensor = { blocked: false, box: null };
    indexBox = null;
    pendingStop = null;
    tracked = null;
    stats = { delivered: 0, lost: 0, stationErrors: [], spacings: [], maximumSlipSpeed: 0 };
    physicsViewer = new BABYLON.Debug.PhysicsViewer(currentScene);
    currentScene.onBeforePhysicsObservable.add(function () {
        control(TIME_STEP, currentScene);
    });
    currentScene.onAfterPhysicsObservable.add(function () {
        measure(currentScene);
    });
    currentScene.onAfterRenderObservable.add(updateReadouts);
    return currentScene;
}

// Mass properties of a solid box of the given mass. Havok takes the moments
// of inertia for a mass of 1: those of a box are (b^2 + c^2) / 12.
function boxMassProperties(mass) {
    const square = function (value) { return value * value; };
    return {
        mass: mass,
        centerOfMass: BABYLON.Vector3.Zero(),
        inertia: new BABYLON.Vector3(
            (square(BOX.height) + square(BOX.width)) / 12,
            (square(BOX.length) + square(BOX.width)) / 12,
            (square(BOX.length) + square(BOX.height)) / 12),
        inertiaOrientation: BABYLON.Quaternion.Identity()
    };
}

// Places a new box on the infeed belt, moving with the belt.
function feedBox(currentScene) {
    const mesh = BABYLON.MeshBuilder.CreateBox('box-' + nextBoxId,
        { width: BOX.length, height: BOX.height, depth: BOX.width }, currentScene);
    mesh.position.set(FEED_X, BELT.top + BOX.height / 2 + 0.002, 0);
    mesh.rotationQuaternion = BABYLON.Quaternion.Identity();
    mesh.material = materials.box;
    shadow.addShadowCaster(mesh);
    const aggregate = hullAggregate(mesh, BABYLON.PhysicsShapeType.BOX,
        { mass: boxMass, friction: friction, restitution: 0 }, currentScene);
    aggregate.shape.material = surfaceMaterial(friction);
    aggregate.body.setMassProperties(boxMassProperties(boxMass));
    aggregate.body.setLinearVelocity(new BABYLON.Vector3(line.infeedSpeed, 0, 0));
    currentScene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(
        aggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
    if (shapesVisible) {
        physicsViewer.showBody(aggregate.body);
    }
    boxes.push({ id: nextBoxId++, mesh: mesh, aggregate: aggregate,
        speed: line.infeedSpeed, slipSpeed: 0, slip: 0 });
}

function removeBox(box) {
    physicsViewer.hideBody(box.aggregate.body);
    box.aggregate.dispose();
    box.mesh.dispose();
    boxes.splice(boxes.indexOf(box), 1);
    if (indexBox === box) {
        indexBox = null;
    }
    if (tracked === box) {
        tracked = null;
    }
}

// True when no box is in the way of a new one.
function feedClear() {
    return boxes.every(function (box) {
        return Math.abs(box.mesh.position.x - FEED_X) > BOX.length + 0.05;
    });
}

function setSpeed(value) {
    line.speedTarget = BABYLON.Scalar.Clamp(Number(value), 0, 1.5);
}

function setAcceleration(value) {
    line.acceleration = BABYLON.Scalar.Clamp(Number(value), 0.5, 20);
}

function setPitch(value) {
    line.pitch = BABYLON.Scalar.Clamp(Number(value), 0.4, 1);
}

// The same friction coefficient is given to the belts and to the boxes.
function setFriction(value) {
    friction = BABYLON.Scalar.Clamp(Number(value), 0.05, 1);
    belts.infeed.aggregate.shape.material = surfaceMaterial(friction);
    belts.main.aggregate.shape.material = surfaceMaterial(friction);
    for (const box of boxes) {
        box.aggregate.shape.material = surfaceMaterial(friction);
    }
}

function setBoxMass(value) {
    boxMass = BABYLON.Scalar.Clamp(Number(value), 0.5, 10);
    for (const box of boxes) {
        box.aggregate.body.setMassProperties(boxMassProperties(boxMass));
    }
}

function applyScenario(key) {
    const settings = Conveyor.SCENARIOS.find(function (entry) { return entry.key === key; });
    scenario = key;
    setAcceleration(settings.acceleration);
    setFriction(settings.friction);
    setBoxMass(settings.mass);
}

function updateDemo() {
    // A stage does not end while a box is being stopped: a new acceleration
    // limit in the middle of a stop would make the belt miss the station.
    if (demoTicks >= Math.round(DEMO_STAGES[demoStage].seconds / TIME_STEP) &&
        line.state !== 'INDEX') {
        demoStage = (demoStage + 1) % DEMO_STAGES.length;
        demoTicks = 0;
        applyScenario(DEMO_STAGES[demoStage].scenario);
    }
    demoTicks++;
}

// Runs before every physics step: run the line controller and drive the belts.
function control(dt, currentScene) {
    if (autoDemo) {
        updateDemo();
    }
    const state = line.state;
    const event = line.update(dt, sensor.blocked);
    if (state === 'RUN' && line.state === 'INDEX') {
        // The spacing is measured between the boxes that reach the sensor.
        if (indexBox && sensor.box) {
            stats.spacings.push(indexBox.mesh.position.x - sensor.box.mesh.position.x);
        }
        indexBox = sensor.box;
    }
    if (event === 'stopped') {
        pendingStop = { box: indexBox, ticks: 0 };
    }
    belts.infeed.speed = line.infeedSpeed;
    belts.main.speed = line.speed;
    for (const belt of [belts.infeed, belts.main]) {
        belt.aggregate.body.setLinearVelocity(new BABYLON.Vector3(belt.speed, 0, 0));
        belt.travel += belt.speed * dt;
    }
    if (line.feedDue && feedClear()) {
        feedBox(currentScene);
        line.fed();
    }
}

// The photo-eye: a ray across the main belt, above the side guides.
function readSensor(currentScene) {
    const result = new BABYLON.PhysicsRaycastResult();
    currentScene.getPhysicsEngine().raycastToRef(
        new BABYLON.Vector3(SENSOR_X, sensorHeight(), -BELT.width / 2 - 0.06),
        new BABYLON.Vector3(SENSOR_X, sensorHeight(), BELT.width / 2 + 0.06), result);
    const box = result.hasHit ? boxes.find(function (entry) {
        return entry.aggregate.body === result.body;
    }) : null;
    return { blocked: Boolean(box), box: box || null };
}

// Runs after every physics step: read the sensor, follow the boxes and record the charts.
function measure(currentScene) {
    physicsTicks++;
    sensor = readSensor(currentScene);
    for (const box of boxes.slice()) {
        const position = box.mesh.position;
        if (position.y < 0.24) {
            // Boxes that left over the chute are delivered; any other is lost.
            if (position.x > MAIN_END) {
                stats.delivered++;
            } else {
                stats.lost++;
            }
            removeBox(box);
            continue;
        }
        box.speed = box.aggregate.body.getLinearVelocity().x;
        // Slip against the belt under the centre of the box.
        const onBelt = position.x < MAIN_END && position.y < BELT.top + BOX.height;
        const belt = position.x < MAIN.start ? belts.infeed : belts.main;
        box.slipSpeed = onBelt ? belt.speed - box.speed : 0;
        box.slip += Math.abs(box.slipSpeed) * TIME_STEP;
        stats.maximumSlipSpeed = Math.max(stats.maximumSlipSpeed, Math.abs(box.slipSpeed));
    }
    // Station error: where the leading edge of the stopped box came to rest.
    if (pendingStop) {
        pendingStop.ticks++;
        const box = pendingStop.box;
        if (!box || !boxes.includes(box)) {
            pendingStop = null;
        } else if (Math.abs(box.speed) < 0.002 || pendingStop.ticks > 0.6 / TIME_STEP) {
            stats.stationErrors.push(box.mesh.position.x + BOX.length / 2 - STATION_X);
            pendingStop = null;
        }
    }
    updateTracked();
    if (physicsTicks % CHART_TICKS === 0) {
        charts.push({
            time: physicsTicks * TIME_STEP,
            speed: [line.speed, tracked ? tracked.speed : null],
            slip: [null, tracked ? tracked.slipSpeed : null]
        });
    }
}

// The charted box: the one closest to the station that has not left it yet,
// or else the first box on the infeed belt.
function updateTracked() {
    let next = null;
    for (const box of boxes) {
        const x = box.mesh.position.x;
        if (x <= STATION_X + 0.45 && (!next || x > next.mesh.position.x)) {
            next = box;
        }
    }
    if (next !== tracked) {
        if (tracked) {
            tracked.mesh.material = materials.box;
        }
        if (next) {
            next.mesh.material = materials.tracked;
        }
        tracked = next;
    }
}

function millimetres(value) {
    return (value * 1000).toFixed(0) + ' mm';
}

function updateReadouts() {
    if (boxes.some(function (box) { return !Number.isFinite(box.mesh.position.x); })) {
        reportError(new Error('Non-finite physics state. Reload the page to restart.'));
        return;
    }
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    const last = function (values) {
        return values.length ? values[values.length - 1] : null;
    };
    const states = { RUN: 'Running', INDEX: 'Stopping at the station', DWELL: 'Box at the station' };
    text('demo-stage', autoDemo ? DEMO_STAGES[demoStage].label : 'Manual');
    text('line-state', states[line.state]);
    text('belt-speed', line.speed.toFixed(2) + ' / ' + line.infeedSpeed.toFixed(2) + ' m/s');
    text('box-speed', tracked ? tracked.speed.toFixed(2) + ' m/s' : 'no box');
    text('box-slip', tracked ? millimetres(tracked.slip) : 'no box');
    text('slip-limit', Conveyor.slipLimit(friction, GRAVITY).toFixed(2) + ' m/s^2');
    text('stopping-distance',
        millimetres(Conveyor.brakingDistance(line.speedTarget, line.acceleration)));
    text('expected-slide', millimetres(
        Conveyor.slideDistance(line.speedTarget, line.acceleration, friction, GRAVITY)));
    const error = last(stats.stationErrors);
    text('station-error', error === null ? 'no stop yet' : millimetres(error));
    const spacing = last(stats.spacings);
    text('spacing', (spacing === null ? 'no pair yet' : millimetres(spacing)) +
        ' / ' + millimetres(line.pitch / SPEED_RATIO));
    text('counts', boxes.length + ' / ' + stats.delivered + ' / ' + stats.lost);
    text('time', (physicsTicks * TIME_STEP).toFixed(2) + ' s' + (paused ? ' (paused)' : ''));
    beam.color = BABYLON.Color3.FromHexString(sensor.blocked ? '#f2a600' : '#dc3c3d');
    for (const belt of [belts.infeed, belts.main]) {
        belt.texture.uOffset = -(belt.travel / MARK_PITCH) % 1;
    }
    if (autoDemo) {
        syncSliders();
    }
    charts.draw();
}

// Shows the values that the demo or a scenario has set.
function syncSliders() {
    const set = function (id, value, label) {
        document.getElementById(id).value = value;
        document.getElementById(id + '-value').textContent = label;
    };
    document.getElementById('scenario').value = scenario;
    set('speed', line.speedTarget, line.speedTarget.toFixed(2) + ' m/s');
    set('acceleration', line.acceleration, line.acceleration.toFixed(1) + ' m/s^2');
    set('friction', friction, friction.toFixed(2));
    set('mass', boxMass, boxMass.toFixed(1) + ' kg');
    set('pitch', line.pitch, line.pitch.toFixed(2) + ' m');
    document.getElementById('indexing').checked = line.indexing;
}

function setDemo(enabled) {
    if (enabled && !autoDemo) {
        demoStage = 0;
        demoTicks = 0;
        applyScenario(DEMO_STAGES[0].scenario);
        setSpeed(DEFAULTS.speed);
        setPitch(DEFAULTS.pitch);
        line.indexing = true;
    }
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    for (const id of ['scenario', 'speed', 'acceleration', 'friction', 'mass', 'pitch', 'indexing']) {
        document.getElementById(id).disabled = enabled;
    }
    syncSliders();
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
    control(TIME_STEP, scene);
    const physics = scene.getPhysicsEngine();
    physics.getPhysicsPlugin().executeStep(TIME_STEP, physics.getBodies());
    measure(scene);
    updateReadouts();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    const bodies = aggregates.concat(boxes.map(function (box) { return box.aggregate; }));
    for (const aggregate of bodies) {
        if (visible) {
            physicsViewer.showBody(aggregate.body);
        } else {
            physicsViewer.hideBody(aggregate.body);
        }
    }
}

function resetSimulation() {
    physicsViewer.dispose();
    boxes.forEach(function (box) { box.aggregate.dispose(); });
    aggregates.forEach(function (aggregate) { aggregate.dispose(); });
    scene.dispose();
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    scenario = DEFAULTS.scenario;
    const settings = Conveyor.SCENARIOS.find(function (entry) { return entry.key === scenario; });
    friction = settings.friction;
    boxMass = settings.mass;
    charts.clear();
    scene = createScene();
    syncControls();
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    document.getElementById('beam').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    setDemo(true);
    setPhysicsShapes(true);
    updateReadouts();
}

function setupControls() {
    const select = document.getElementById('scenario');
    for (const entry of Conveyor.SCENARIOS) {
        select.add(new Option(entry.name, entry.key));
    }
    select.addEventListener('change', function (event) {
        applyScenario(event.target.value);
        syncSliders();
    });
    const sliders = { speed: setSpeed, acceleration: setAcceleration, friction: setFriction,
        mass: setBoxMass, pitch: setPitch };
    for (const id of Object.keys(sliders)) {
        document.getElementById(id).addEventListener('input', function (event) {
            sliders[id](event.target.value);
            syncSliders();
        });
    }
    document.getElementById('indexing').addEventListener('change', function (event) {
        line.indexing = event.target.checked;
    });
    document.getElementById('gravity').addEventListener('change', function (event) {
        scene.getPhysicsEngine().setGravity(
            new BABYLON.Vector3(0, event.target.checked ? -GRAVITY : 0, 0));
    });
    document.getElementById('demo').addEventListener('change', function (event) { setDemo(event.target.checked); });
    document.getElementById('beam').addEventListener('change', function (event) { beam.setEnabled(event.target.checked); });
    document.getElementById('shapes').addEventListener('change', function (event) { setPhysicsShapes(event.target.checked); });
    document.getElementById('pause').addEventListener('click', function () { setPaused(!paused); });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', resetSimulation);
    syncControls();
}

function createCharts() {
    return TimeCharts.create(document.getElementById('charts'), {
        seconds: CHART_SECONDS,
        series: [
            { label: 'Belt', name: 'Main belt', color: COLORS.belt },
            { label: 'Box', name: 'Blue box', color: COLORS.box }
        ],
        charts: [
            { key: 'speed', title: 'Speed', unit: 'm/s', range: [-0.1, 1.6],
                ticks: [0, 0.5, 1, 1.5], series: [0, 1] },
            { key: 'slip', title: 'Slip of the blue box on its belt', unit: 'm/s',
                scales: [0.1, 0.2, 0.5, 1, 2], series: [1] }
        ]
    });
}

async function init() {
    engine = await createEngine();
    engine.renderEvenInBackground = false;
    havok = await HavokPhysics({
        locateFile: RoboticsCdn.havokFile
    });
    charts = createCharts();
    scene = createScene();
    setupControls();
    document.getElementById('controls').disabled = false;
    engine.runRenderLoop(function () { scene.render(); });
    new ResizeObserver(function () { engine.resize(); }).observe(canvas);
    window.addEventListener('resize', function () { engine.resize(); });
}

init().catch(reportError);
