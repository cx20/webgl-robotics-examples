import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    DEG, GRAVITY, RHODONITE_VERSION, RAPIER_VERSION, RAPIER_URL, FixedStepLoop,
    createApp, createMaterial, createMesh, createStage, disposeEntities,
    loadRapier, mirrorPoint, quaternionFromAxis, refreshEntities, render, setEntityPose
} from '../rhodonite-rapier-common.js?v=20261202b';

const TIME_STEP = 1 / 240;
const BELT = { top: 0.8, width: 0.5, thickness: 0.06 };
const INFEED = { start: -2.3, length: 1.6 };
const MAIN = { start: -0.69, length: 2.6 };
const MAIN_END = MAIN.start + MAIN.length;
const SPEED_RATIO = 0.5;
const BOX = { length: 0.30, height: 0.20, width: 0.24 };
const FEED_X = INFEED.start + 0.25;
const SENSOR_X = 0.75;
const STATION_DISTANCE = 0.35;
const STATION_X = SENSOR_X + STATION_DISTANCE;
const DWELL_SECONDS = 1;
const CHUTE = { length: 0.95, slope: 28 * DEG, friction: 0.2 };
const GUIDE_FRICTION = 0.05;
const MARK_PITCH = 0.2;
const DEFAULTS = { speed: 0.8, pitch: 0.5, scenario: 'normal' };
const COLORS = { belt: '#666666', box: '#257de0' };
const GROUP_WORLD = 1;
const GROUP_OBJECT = 4;
const CHART_SECONDS = 8;
const CHART_TICKS = 4;
const DEMO_STAGES = [
    {
        scenario: 'normal', seconds: 14,
        label: 'Stage 1: normal. Contact friction carries boxes and the station indexes them.'
    },
    {
        scenario: 'hard-stop', seconds: 10,
        label: 'Stage 2: hard stop. The boxes slide when the belt brakes faster than μg.'
    },
    {
        scenario: 'low-friction', seconds: 12,
        label: 'Stage 3: low friction. Boxes slip at both acceleration and braking.'
    },
    {
        scenario: 'heavy', seconds: 10,
        label: 'Stage 4: 10 kg boxes. Coulomb slide distance remains independent of mass.'
    }
];
const canvas = document.getElementById('c');
const staticEntities = [];
const materials = {};
let app;
let stage;
let world;
let entities = [];
let belts;
let boxes;
let overlays;
let floorOverlay;
let beam;
let line;
let sensor;
let indexBox;
let pendingStop;
let tracked;
let stats;
let charts;
let nextBoxId = 0;
let physicsTicks = 0;
let autoDemo = false;
let paused = false;
let shapesVisible = true;
let manualMode = false;
let demoStage = 0;
let demoTicks = 0;
let scenario = DEFAULTS.scenario;
let friction = 0.6;
let boxMass = 2;
let loop;
let lastFrameTime = 0;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent =
        'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    loop?.stop();
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

function point(x, y, z) {
    return { x, y, z };
}

function packGroups(group, mask) {
    return ((group & 0xffff) << 16) | (mask & 0xffff);
}

function setVisible(entity, visible) {
    entity.getSceneGraph().isVisible = visible;
}

function createMaterials() {
    materials.floor = createMaterial(app.engine, '#e2e8f0', { shadow: true });
    materials.belt = createMaterial(app.engine, '#2f3947');
    materials.frame = createMaterial(app.engine, '#8695a8');
    materials.chute = createMaterial(app.engine, '#a9b4c2');
    materials.sensor = createMaterial(app.engine, '#b3261e');
    materials.station = createMaterial(app.engine, '#1f7a4d');
    materials.box = createMaterial(app.engine, '#c79a5f');
    materials.tracked = createMaterial(app.engine, COLORS.box);
    materials.grid = createMaterial(app.engine, '#bac7d8', { lighting: false });
    materials.shape = createMaterial(app.engine, '#ff2bd6', { wireframe: true });
    materials.beam = createMaterial(app.engine, '#dc3c3d', { opacity: 0.65 });
}

function createStaticScene() {
    staticEntities.push(createMesh(app.engine, {
        type: 'box', size: point(14, 0.1, 12),
        position: point(0, -0.05, 0), material: materials.floor
    }));
    // The floor is a physics shape too. It stays when the scene is rebuilt.
    floorOverlay = createMesh(app.engine, {
        type: 'box', size: point(14, 0.1, 12),
        position: point(0, -0.05, 0), material: materials.shape
    });
    staticEntities.push(floorOverlay);
    for (let index = -7; index <= 7; index++) {
        staticEntities.push(
            createMesh(app.engine, {
                type: 'box', size: point(0.006, 0.004, 12),
                position: point(index, 0.003, 0), material: materials.grid
            }),
            createMesh(app.engine, {
                type: 'box', size: point(14, 0.004, 0.006),
                position: point(0, 0.003, index), material: materials.grid
            }));
    }
}

function addMesh(name, type, options) {
    const entity = createMesh(app.engine, {
        type, material: options.material,
        size: options.size, radius: options.radius, height: options.height,
        position: options.position, rotation: options.rotation
    });
    entities.push(entity);
    return entity;
}

function createColliderDescription(type, options) {
    if (type === 'box') {
        return RAPIER.ColliderDesc.cuboid(
            options.size.x * 0.5,
            options.size.y * 0.5,
            options.size.z * 0.5);
    }
    throw new Error('Unsupported conveyor collider: ' + type);
}

function bodyRecord(options) {
    const type = options.bodyType ||
        (options.mass > 0 ? 'dynamic' : 'fixed');
    let description;
    if (type === 'dynamic') {
        description = RAPIER.RigidBodyDesc.dynamic();
    } else if (type === 'kinematic') {
        description = RAPIER.RigidBodyDesc.kinematicVelocityBased();
    } else {
        description = RAPIER.RigidBodyDesc.fixed();
    }
    description
        .setTranslation(options.position.x, options.position.y,
            options.position.z)
        .setRotation(options.rotation || { x: 0, y: 0, z: 0, w: 1 })
        .setLinearDamping(options.linearDamping ?? 0.01)
        .setAngularDamping(options.angularDamping ?? 0.08);
    const body = world.createRigidBody(description);
    body.userData = { name: options.name };
    if (type === 'dynamic') body.setCanSleep?.(false);
    body.setAdditionalSolverIterations(4);
    const colliderDescription = createColliderDescription(
        options.type || 'box', options)
        .setFriction(options.friction ?? 0.6)
        .setRestitution(options.restitution ?? 0)
        .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Min)
        .setCollisionGroups(packGroups(
            options.group ?? GROUP_WORLD,
            options.mask ?? (GROUP_WORLD | GROUP_OBJECT)));
    if (type === 'dynamic') {
        const volume = options.size.x * options.size.y * options.size.z;
        colliderDescription.setDensity(options.mass / volume);
    } else {
        colliderDescription.setDensity(0);
    }
    const collider = world.createCollider(colliderDescription, body);
    const entity = addMesh(options.name, options.type || 'box', {
        size: options.size, material: options.material,
        position: options.position, rotation: options.rotation
    });
    let overlay = null;
    if (options.overlay !== false) {
        overlay = addMesh(options.name + '-shape', options.type || 'box', {
            size: options.size,
            material: materials.shape,
            position: options.position, rotation: options.rotation
        });
        setVisible(overlay, shapesVisible);
        overlays.push(overlay);
    }
    return {
        name: options.name, body, collider, entity, overlay,
        anchor: { ...options.position }, size: options.size,
        type, mass: options.mass || 0
    };
}

// The line layout is in Babylon coordinates: the near guide (-Z) is at +Z
// in the native scene. The chute's rotation about Z is unchanged.
function decoration(name, size, position, material, rotation) {
    return addMesh(name, 'box', {
        size, position: mirrorPoint(position), rotation, material
    });
}

function fixture(name, size, position, rotation, surface, material) {
    return bodyRecord({
        name, type: 'box', size, position: mirrorPoint(position), rotation,
        material, bodyType: 'fixed', friction: surface,
        group: GROUP_WORLD, mask: GROUP_OBJECT
    });
}

function createBelt(name, spec) {
    const center = point(
        spec.start + spec.length / 2,
        BELT.top - BELT.thickness / 2,
        0);
    const body = bodyRecord({
        name, size: point(spec.length, BELT.thickness, BELT.width),
        position: center, material: materials.belt,
        bodyType: 'kinematic', friction,
        group: GROUP_WORLD, mask: GROUP_OBJECT
    });
    const marks = [];
    const count = Math.ceil(spec.length / MARK_PITCH) + 1;
    for (let index = 0; index < count; index++) {
        const mark = decoration(name + '-mark-' + index,
            point(0.015, 0.003, BELT.width * 0.96),
            point(spec.start, BELT.top + 0.003, 0),
            materials.frame);
        marks.push(mark);
    }
    return {
        spec, ...body, speed: 0, travel: 0, marks
    };
}

function sensorHeight() {
    return BELT.top + 0.13;
}

function createLine() {
    belts = {
        infeed: createBelt('infeed-belt', INFEED),
        main: createBelt('main-belt', MAIN)
    };
    const guideLength = MAIN_END - INFEED.start;
    for (const side of [-1, 1]) {
        fixture('guide-' + (side < 0 ? 'near' : 'far'),
            point(guideLength, 0.10, 0.02),
            point(INFEED.start + guideLength / 2,
                BELT.top + 0.03,
                side * (BELT.width / 2 + 0.012)),
            undefined, GUIDE_FRICTION, materials.frame);
    }
    const rotation = quaternionFromAxis(point(0, 0, 1), -CHUTE.slope / DEG);
    const along = {
        x: Math.cos(CHUTE.slope), y: -Math.sin(CHUTE.slope), z: 0
    };
    const normal = {
        x: Math.sin(CHUTE.slope), y: Math.cos(CHUTE.slope), z: 0
    };
    const top = point(MAIN_END + 0.02, BELT.top - 0.02, 0);
    const middle = point(
        top.x + along.x * CHUTE.length / 2,
        top.y + along.y * CHUTE.length / 2,
        0);
    fixture('chute',
        point(CHUTE.length, 0.03, BELT.width + 0.06),
        point(middle.x - normal.x * 0.015,
            middle.y - normal.y * 0.015, 0),
        rotation, CHUTE.friction, materials.chute);
    for (const side of [-1, 1]) {
        fixture('chute-wall-' + (side < 0 ? 'near' : 'far'),
            point(CHUTE.length, 0.10, 0.02),
            point(middle.x + normal.x * 0.035,
                middle.y + normal.y * 0.035,
                side * (BELT.width / 2 + 0.04)),
            rotation, GUIDE_FRICTION, materials.frame);
    }
    const legs = [
        INFEED.start + 0.15, INFEED.start + INFEED.length - 0.15,
        MAIN.start + 0.15, (MAIN.start + MAIN_END) / 2, MAIN_END - 0.15
    ];
    for (const x of legs) {
        for (const side of [-1, 1]) {
            decoration('leg', point(0.06, BELT.top - BELT.thickness, 0.06),
                point(x, (BELT.top - BELT.thickness) / 2,
                    side * (BELT.width / 2 - 0.02)),
                materials.frame);
        }
    }
    const binX = MAIN_END + 0.02 +
        CHUTE.length * Math.cos(CHUTE.slope) + 0.28;
    decoration('bin-floor', point(0.8, 0.03, 0.7),
        point(binX, 0.015, 0), materials.frame);
    for (const [dx, dz, width, depth] of [
        [-0.4, 0, 0.03, 0.7], [0.4, 0, 0.03, 0.7],
        [0, -0.35, 0.8, 0.03], [0, 0.35, 0.8, 0.03]
    ]) {
        decoration('bin-wall', point(width, 0.26, depth),
            point(binX + dx, 0.13, dz), materials.frame);
    }
    for (const side of [-1, 1]) {
        decoration('sensor-post', point(0.04, 0.22, 0.04),
            point(SENSOR_X, BELT.top + 0.11,
                side * (BELT.width / 2 + 0.06)),
            materials.sensor);
        decoration('station-post', point(0.03, 0.34, 0.03),
            point(STATION_X, BELT.top + 0.17,
                side * (BELT.width / 2 + 0.06)),
            materials.station);
    }
    decoration('station-bar', point(0.03, 0.03, BELT.width + 0.15),
        point(STATION_X, BELT.top + 0.34, 0), materials.station);
    beam = decoration('sensor-beam',
        point(0.006, 0.006, BELT.width + 0.12),
        point(SENSOR_X, sensorHeight(), 0), materials.beam);
}

function createWorld() {
    world = new RAPIER.World({ x: 0, y: GRAVITY, z: 0 });
    world.timestep = TIME_STEP;
    world.integrationParameters.numSolverIterations = 16;
    world.integrationParameters.numInternalPgsIterations = 2;
    const floor = world.createRigidBody(
        RAPIER.RigidBodyDesc.fixed().setTranslation(0, -0.05, 0));
    world.createCollider(
        RAPIER.ColliderDesc.cuboid(7, 0.05, 6)
            .setFriction(0.8)
            .setCollisionGroups(packGroups(GROUP_WORLD, GROUP_OBJECT)),
        floor);
    entities = [];
    overlays = [];
    createLine();
    const settings = Conveyor.SCENARIOS.find(function (entry) {
        return entry.key === scenario;
    });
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
    stats = {
        delivered: 0, lost: 0, stationErrors: [],
        spacings: [], maximumSlipSpeed: 0
    };
    refreshEntities(app, staticEntities.concat(entities));
}

function feedBox() {
    const record = bodyRecord({
        name: 'box-' + nextBoxId,
        size: point(BOX.length, BOX.height, BOX.width),
        position: point(
            FEED_X, BELT.top + BOX.height / 2 + 0.002, 0),
        material: materials.box, bodyType: 'dynamic',
        mass: boxMass, friction: 1,
        group: GROUP_OBJECT, mask: GROUP_WORLD | GROUP_OBJECT
    });
    record.body.setLinvel({ x: line.infeedSpeed, y: 0, z: 0 }, true);
    boxes.push({
        id: nextBoxId++, ...record,
        position: point(
            FEED_X, BELT.top + BOX.height / 2 + 0.002, 0),
        speed: line.infeedSpeed, slipSpeed: 0, slip: 0
    });
    refreshEntities(app, staticEntities.concat(entities));
}

function removeBox(box) {
    const index = boxes.indexOf(box);
    if (index >= 0) boxes.splice(index, 1);
    world.removeRigidBody(box.body);
    const removed = [box.entity];
    if (box.overlay) removed.push(box.overlay);
    disposeEntities(app.engine, removed);
    entities = entities.filter(function (entity) {
        return !removed.includes(entity);
    });
    overlays = overlays.filter(function (entity) {
        return !removed.includes(entity);
    });
    if (indexBox === box) indexBox = null;
    if (tracked === box) tracked = null;
    refreshEntities(app, staticEntities.concat(entities));
}

function feedClear() {
    return boxes.every(function (box) {
        return Math.abs(box.position.x - FEED_X) >
            BOX.length + 0.05;
    });
}

function setSpeed(value) {
    line.speedTarget = clamp(Number(value), 0.2, 1.5);
}

function setAcceleration(value) {
    line.acceleration = clamp(Number(value), 0.5, 20);
}

function setPitch(value) {
    line.pitch = clamp(Number(value), 0.4, 1);
}

function setFriction(value) {
    friction = clamp(Number(value), 0.05, 1);
    belts.infeed.collider.setFriction(friction);
    belts.main.collider.setFriction(friction);
}

function setBoxMass(value) {
    boxMass = clamp(Number(value), 0.5, 10);
    for (const box of boxes) box.collider.setMass(boxMass);
}

function applyScenario(key) {
    const settings = Conveyor.SCENARIOS.find(function (entry) {
        return entry.key === key;
    });
    scenario = key;
    setAcceleration(settings.acceleration);
    setFriction(settings.friction);
    setBoxMass(settings.mass);
}

function updateDemo() {
    if (demoTicks >= Math.round(
        DEMO_STAGES[demoStage].seconds / TIME_STEP) &&
        line.state !== 'INDEX') {
        demoStage = (demoStage + 1) % DEMO_STAGES.length;
        demoTicks = 0;
        applyScenario(DEMO_STAGES[demoStage].scenario);
    }
    demoTicks++;
}

function readSensor() {
    let best = null;
    for (const box of boxes) {
        const position = box.body.translation();
        if (Math.abs(position.x - SENSOR_X) <= BOX.length / 2 &&
            Math.abs(position.z) <= BELT.width / 2 &&
            position.y > BELT.top &&
            position.y < sensorHeight() + BOX.height / 2) {
            if (!best || position.x > best.position.x) best = box;
        }
    }
    return { blocked: Boolean(best), box: best };
}

function control(dt) {
    if (autoDemo) updateDemo();
    const previous = line.state;
    const event = line.update(dt, sensor.blocked);
    if (previous === 'RUN' && line.state === 'INDEX') {
        if (indexBox && sensor.box) {
            stats.spacings.push(
                indexBox.position.x - sensor.box.position.x);
        }
        indexBox = sensor.box;
    }
    if (event === 'stopped') pendingStop = { box: indexBox, ticks: 0 };
    belts.infeed.speed = line.infeedSpeed;
    belts.main.speed = line.speed;
    for (const belt of [belts.infeed, belts.main]) {
        belt.travel += belt.speed * dt;
        belt.body.setLinvel({ x: belt.speed, y: 0, z: 0 }, true);
    }
    if (line.feedDue && feedClear()) {
        feedBox();
        line.fed();
    }
}

function restoreBeltBodies() {
    for (const belt of [belts.infeed, belts.main]) {
        belt.body.setTranslation(belt.anchor, true);
    }
}

function measure() {
    physicsTicks++;
    sensor = readSensor();
    for (const box of boxes.slice()) {
        const position = box.body.translation();
        const velocity = box.body.linvel();
        box.position = { x: position.x, y: position.y, z: position.z };
        if (position.y < 0.24) {
            if (position.x > MAIN_END) stats.delivered++;
            else stats.lost++;
            removeBox(box);
            continue;
        }
        box.speed = velocity.x;
        const onBelt = position.x < MAIN_END &&
            position.y < BELT.top + BOX.height;
        const belt = position.x < MAIN.start
            ? belts.infeed : belts.main;
        box.slipSpeed = onBelt ? belt.speed - box.speed : 0;
        box.slip += Math.abs(box.slipSpeed) * TIME_STEP;
        stats.maximumSlipSpeed = Math.max(
            stats.maximumSlipSpeed, Math.abs(box.slipSpeed));
    }
    if (pendingStop) {
        pendingStop.ticks++;
        const box = pendingStop.box;
        if (!box || !boxes.includes(box)) {
            pendingStop = null;
        } else if (Math.abs(box.speed) < 0.002 ||
            pendingStop.ticks > 0.6 / TIME_STEP) {
            stats.stationErrors.push(
                box.position.x + BOX.length / 2 - STATION_X);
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

function updateTracked() {
    let next = null;
    for (const box of boxes) {
        if (box.position.x <= STATION_X + 0.45 &&
            (!next || box.position.x > next.position.x)) next = box;
    }
    if (next !== tracked) {
        tracked = next;
    }
}

function syncVisuals() {
    for (const box of boxes) {
        setEntityPose(box.entity, box.body);
        if (box.overlay) setEntityPose(box.overlay, box.body);
    }
}

function millimetres(value) {
    return (value * 1000).toFixed(0) + ' mm';
}

function updateReadouts() {
    if (boxes.some(function (box) {
        return !Number.isFinite(box.position.x);
    })) {
        reportError(new Error('Non-finite physics state. Reload to restart.'));
        return;
    }
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    const states = {
        RUN: 'Running',
        INDEX: 'Stopping at the station',
        DWELL: 'Box at the station'
    };
    text('demo-stage', autoDemo ? DEMO_STAGES[demoStage].label : 'Manual');
    text('line-state', states[line.state]);
    text('belt-speed', line.speed.toFixed(2) + ' / ' +
        line.infeedSpeed.toFixed(2) + ' m/s');
    text('box-speed', tracked ? tracked.speed.toFixed(2) + ' m/s' : 'no box');
    text('box-slip', tracked ? millimetres(tracked.slip) : 'no box');
    text('slip-limit', Conveyor.slipLimit(friction, -GRAVITY)
        .toFixed(2) + ' m/s²');
    text('stopping-distance', millimetres(
        Conveyor.brakingDistance(line.speedTarget, line.acceleration)));
    text('expected-slide', millimetres(Conveyor.slideDistance(
        line.speedTarget, line.acceleration, friction, -GRAVITY)));
    const error = stats.stationErrors.length
        ? stats.stationErrors[stats.stationErrors.length - 1] : null;
    text('station-error',
        error === null ? 'no stop yet' : millimetres(error));
    const spacing = stats.spacings.length
        ? stats.spacings[stats.spacings.length - 1] : null;
    text('spacing',
        (spacing === null ? 'no pair yet' : millimetres(spacing)) +
        ' / ' + millimetres(line.pitch / SPEED_RATIO));
    text('counts', boxes.length + ' / ' +
        stats.delivered + ' / ' + stats.lost);
    text('time', (physicsTicks * TIME_STEP).toFixed(2) +
        ' s' + (paused ? ' (paused)' : ''));
    setVisible(beam, document.getElementById('beam').checked);
    for (const belt of [belts.infeed, belts.main]) {
        for (let index = 0; index < belt.marks.length; index++) {
            const offset = (index * MARK_PITCH + belt.travel) %
                belt.spec.length;
            belt.marks[index].position = Rn.Vector3.fromCopy3(
                belt.spec.start + offset, BELT.top + 0.003, 0);
        }
    }
    if (autoDemo) syncSliders();
    charts.draw();
}

function syncSliders() {
    const set = function (id, value, label) {
        document.getElementById(id).value = value;
        document.getElementById(id + '-value').textContent = label;
    };
    document.getElementById('scenario').value = scenario;
    set('speed', line.speedTarget,
        line.speedTarget.toFixed(2) + ' m/s');
    set('acceleration', line.acceleration,
        line.acceleration.toFixed(1) + ' m/s²');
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
    for (const id of ['scenario', 'speed', 'acceleration', 'friction',
        'mass', 'pitch', 'indexing']) {
        document.getElementById(id).disabled = enabled;
    }
    syncSliders();
}

function setPaused(value) {
    paused = value;
    document.getElementById('pause').textContent =
        paused ? 'Resume' : 'Pause';
}

function stepPhysics(dt) {
    if (paused) return;
    control(dt);
    world.step();
    restoreBeltBodies();
    measure();
}

function stepOnce() {
    if (!paused) setPaused(true);
    control(TIME_STEP);
    world.step();
    restoreBeltBodies();
    measure();
    syncVisuals();
    updateReadouts();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const overlay of overlays) setVisible(overlay, visible);
    setVisible(floorOverlay, visible);
    document.getElementById('shapes').checked = visible;
}

function disposeWorld() {
    app.renderPass.clearEntities();
    disposeEntities(app.engine, entities);
    entities = [];
    world?.free();
    world = null;
}

function resetSimulation() {
    disposeWorld();
    physicsTicks = 0;
    paused = false;
    autoDemo = false;
    scenario = DEFAULTS.scenario;
    const settings = Conveyor.SCENARIOS.find(function (entry) {
        return entry.key === scenario;
    });
    friction = settings.friction;
    boxMass = settings.mass;
    shapesVisible = true;
    charts.clear();
    loop?.reset();
    stage.resetCamera();
    createWorld();
    world.gravity = { x: 0, y: GRAVITY, z: 0 };
    document.getElementById('gravity').checked = true;
    document.getElementById('beam').checked = true;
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
    const sliders = {
        speed: setSpeed,
        acceleration: setAcceleration,
        friction: setFriction,
        mass: setBoxMass,
        pitch: setPitch
    };
    for (const id of Object.keys(sliders)) {
        document.getElementById(id).addEventListener(
            'input', function (event) {
                sliders[id](event.target.value);
                syncSliders();
            });
    }
    document.getElementById('indexing').addEventListener(
        'change', function (event) {
            line.indexing = event.target.checked;
        });
    document.getElementById('gravity').addEventListener(
        'change', function (event) {
            world.gravity = {
                x: 0, y: event.target.checked ? GRAVITY : 0, z: 0
            };
        });
    document.getElementById('demo').addEventListener(
        'change', function (event) { setDemo(event.target.checked); });
    document.getElementById('beam').addEventListener(
        'change', function (event) { setVisible(beam, event.target.checked); });
    document.getElementById('shapes').addEventListener(
        'change', function (event) {
            setPhysicsShapes(event.target.checked);
        });
    document.getElementById('pause').addEventListener(
        'click', function () { setPaused(!paused); });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener(
        'click', resetSimulation);
    document.getElementById('beam').checked = true;
    world.gravity = { x: 0, y: GRAVITY, z: 0 };
    setDemo(true);
    setPhysicsShapes(true);
}

function counts() {
    return {
        bodies: world.bodies.len(),
        colliders: world.colliders.len(),
        renderEntities: staticEntities.length + entities.length,
        boxes: boxes.length,
        overlays: overlays.length,
        joints: world.impulseJoints.len()
    };
}

window.sample = {
    TIME_STEP, GRAVITY, BELT, MAIN, MAIN_END, BOX, SPEED_RATIO,
    DEFAULTS, DEMO_STAGES, CHART_SECONDS, CHART_TICKS,
    RHODONITE_VERSION, RAPIER_VERSION, RAPIER_URL,
    get app() { return app; },
    get stage() { return stage; },
    get world() { return world; },
    get boxes() { return boxes; },
    get belts() { return belts; },
    get line() { return line; },
    get stats() { return stats; },
    get charts() { return charts; },
    get demoStage() { return demoStage; },
    get physicsTicks() { return physicsTicks; },
    get paused() { return paused; },
    get autoDemo() { return autoDemo; },
    get scenario() { return scenario; },
    get friction() { return friction; },
    get boxMass() { return boxMass; },
    get renderer() { return app.renderer; },
    bodyPose(record) {
        return { position: record.body.translation(),
            rotation: record.body.rotation() };
    },
    bodyVelocity(record) { return record.body.linvel(); },
    setDemo,
    setPhysicsShapes,
    resetSimulation,
    updateReadouts,
    counts,
    advanceFrame(milliseconds) {
        const wasRunning = loop.running;
        loop.start();
        loop.advance(milliseconds / 1000);
        if (!wasRunning) loop.stop();
        syncVisuals();
        updateReadouts();
    },
    advanceFixed(seconds, inspect) {
        for (let index = 0;
            index < Math.round(seconds / TIME_STEP); index++) {
            stepPhysics(TIME_STEP);
            if (inspect) inspect(index);
        }
        syncVisuals();
        updateReadouts();
    },
    stopLoop() {
        manualMode = true;
        loop.stop();
    },
    startLoop() {
        manualMode = false;
        loop.start();
    }
};

async function init() {
    await loadRapier();
    const renderer = new URLSearchParams(location.search).get('renderer') ||
        'auto';
    app = await createApp(canvas, renderer);
    stage = createStage(app, canvas, {
        alpha: -Math.PI / 2 - 0.35, beta: 1.08, radius: 6.4, target: [0.25, 0.62, 0],
        horizontalFov: 0.95, farthest: 14
    });
    createMaterials();
    createStaticScene();
    charts = TimeCharts.create(document.getElementById('charts'), {
        seconds: CHART_SECONDS,
        series: [
            { label: 'Belt', name: 'Main belt', color: COLORS.belt },
            { label: 'Box', name: 'Blue box', color: COLORS.box }
        ],
        charts: [
            { key: 'speed', title: 'Speed', unit: 'm/s',
                range: [-0.1, 1.6], ticks: [0, 0.5, 1, 1.5],
                series: [0, 1] },
            { key: 'slip', title: 'Slip on the belt', unit: 'm/s',
                scales: [0.1, 0.2, 0.5, 1, 2], series: [1] }
        ]
    });
    createWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    setupControls();
    app.engine.startRenderLoop(function (time) {
        if (!lastFrameTime) lastFrameTime = time;
        const delta = Math.min((time - lastFrameTime) / 1000, 0.1);
        lastFrameTime = time;
        if (!manualMode) loop.advance(delta);
        syncVisuals();
        updateReadouts();
        render(app);
    });
    document.getElementById('status').textContent =
        app.renderer + ' | Rhodonite ' + RHODONITE_VERSION +
        ' | Rapier ' + RAPIER_VERSION + ' | Physics: 240 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
