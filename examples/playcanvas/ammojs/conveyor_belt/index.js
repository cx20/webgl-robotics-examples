import * as pc from 'playcanvas';
import {
    AMMO_URLS, PLAYCANVAS_VERSION, FixedStepLoop, configurePhysics, createApp,
    destroyEntity, destroyMaterial, loadAmmo, material, useTwoFrictionDirections
} from '../ammo-common.js?v=20261202b';

const TIME_STEP = 1 / 240;
const GRAVITY = 9.81;
const BELT = { top: 0.8, width: 0.5, thickness: 0.06 };
// The infeed belt lies 2 mm above the main belt. With the two belts level,
// Bullet shares the weight of a box that lies on both in a different way for
// each box: the boxes left the infeed belt at 0.40 to 0.69 m/s, turned by up
// to 5 deg, and their spacing varied by 5%. With the step a box lies on the
// infeed belt alone until its centre of mass has passed the end of it, and
// then on that end and on its own front edge, which leaves nothing to share
// out: the infeed belt holds the larger part of the weight and carries the
// box until its rear end has left the belt.
const TRANSFER_STEP = 0.002;
const INFEED = { start: -2.3, length: 1.6, rise: TRANSFER_STEP };
const MAIN = { start: -0.69, length: 2.6, rise: 0 };
const INFEED_END = INFEED.start + INFEED.length;
const MAIN_END = MAIN.start + MAIN.length;
const SPEED_RATIO = 0.5;
const BOX = { length: 0.30, height: 0.20, width: 0.24 };
const FEED_X = INFEED.start + 0.25;
const SENSOR_X = 0.75;
const STATION_DISTANCE = 0.35;
const STATION_X = SENSOR_X + STATION_DISTANCE;
const DWELL_SECONDS = 1;
const CHUTE = { length: 0.95, slope: 28 * Math.PI / 180, friction: 0.2 };
const GUIDE_FRICTION = 0.05;
const MARK_PITCH = 0.2;
const DEFAULTS = { speed: 0.8, pitch: 0.5, scenario: 'normal' };
const COLORS = { belt: '#666666', box: '#257de0' };
const CHART_SECONDS = 8;
const CHART_TICKS = 4;
// The Babylon.js ArcRotateCamera (alpha -PI / 2 - 0.35, beta 1.08, radius
// 6.4, target (0.25, 0.62, 0)) as the yaw and elevation of the mirrored orbit.
const CAMERA_ALPHA = -Math.PI / 2 - 0.35;
const CAMERA_BETA = 1.08;
const CAMERA_YAW = Math.atan2(Math.cos(CAMERA_ALPHA), -Math.sin(CAMERA_ALPHA)) * 180 / Math.PI;
const CAMERA_ELEVATION = 90 - CAMERA_BETA * 180 / Math.PI;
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
const canvas = document.getElementById('c');
let app;
let device;
let orbitCamera;
let worldRoot;
let materials = {};
let belts;
let boxes;
let fixedBodies;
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
let loop;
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
let resizeObserver;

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

// The layout keeps the left-handed numbers of the Babylon.js sample, where the
// camera looks along +Z from the near side (-Z). PlayCanvas is right-handed,
// so the scene is the Babylon.js scene mirrored in Z: the near side is +Z, and
// the camera looks along -Z.
function scenePoint(x, y, z) {
    return new pc.Vec3(x, y, -z);
}

function quatFromZ(radians) {
    return new pc.Quat().setFromAxisAngle(
        pc.Vec3.FORWARD, radians * 180 / Math.PI);
}

function createMaterials() {
    materials.floor = material(device, '#8c96a3');
    materials.belt = material(device, '#2f3947');
    materials.frame = material(device, '#8695a8');
    materials.chute = material(device, '#a9b4c2');
    materials.sensor = material(device, '#b3261e');
    materials.station = material(device, '#1f7a4d');
    materials.box = material(device, '#c79a5f');
    materials.tracked = material(device, COLORS.box);
    materials.grid = material(device, '#a3b1c2');
    materials.window = material(device, '#1f7a4d');
    materials.shape = material(device, '#ffffff', { wireframe: true });
    materials.beam = material(device, '#dc3c3d');
}

function addRender(root, name, type, scale, position, look, rotation) {
    const entity = new pc.Entity(name);
    entity.addComponent('render', { type: type, material: look });
    entity.setLocalScale(scale);
    entity.setPosition(position);
    if (rotation) {
        entity.setRotation(rotation);
    }
    entity.render.castShadows = true;
    entity.render.receiveShadows = true;
    root.addChild(entity);
    return entity;
}

function addOverlay(body, type, scale) {
    const overlay = addRender(body, body.name + '-shape', type, scale,
        pc.Vec3.ZERO, materials.shape);
    overlay.render.renderStyle = pc.RENDERSTYLE_WIREFRAME;
    overlay.render.castShadows = false;
    overlay.render.receiveShadows = false;
    overlay.enabled = shapesVisible;
    overlays.push(overlay);
    return overlay;
}

function boxBody(name, size, position, options) {
    const entity = new pc.Entity(name);
    entity.setPosition(position);
    if (options.rotation) {
        entity.setRotation(options.rotation);
    }
    entity.setLocalScale(size);
    entity.addComponent('render', { type: 'box', material: options.material });
    entity.addComponent('collision', {
        type: 'box',
        halfExtents: size.clone().mulScalar(0.5)
    });
    entity.addComponent('rigidbody', {
        type: options.type || (options.mass > 0 ? 'dynamic' : 'static'),
        mass: options.mass || 0,
        friction: options.friction ?? 0.6,
        restitution: 0,
        linearDamping: 0.01,
        angularDamping: 0.08
    });
    entity.render.castShadows = options.castShadows ?? true;
    entity.render.receiveShadows = options.receiveShadows ?? true;
    worldRoot.addChild(entity);
    if (options.overlay !== false) {
        addOverlay(entity, 'box', new pc.Vec3(1, 1, 1));
    }
    if (options.type === 'static' || !options.mass) {
        fixedBodies.push(entity);
    }
    return entity;
}

function decoration(name, size, position, look, rotation) {
    return addRender(worldRoot, name, 'box', size, position, look, rotation);
}

function fixture(name, size, position, rotation, surface, look) {
    return boxBody(name, size, position, {
        rotation: rotation,
        type: 'static',
        mass: 0,
        friction: surface,
        material: look
    });
}

function createBelt(name, spec) {
    const center = new pc.Vec3(
        spec.start + spec.length / 2, BELT.top + spec.rise - BELT.thickness / 2, 0);
    const body = boxBody(name,
        new pc.Vec3(spec.length, BELT.thickness, BELT.width), center, {
        type: 'kinematic',
        mass: 0,
        friction: friction,
        material: materials.belt
    });
    const marks = [];
    const count = Math.ceil(spec.length / MARK_PITCH) + 1;
    for (let index = 0; index < count; index++) {
        const mark = addRender(worldRoot, name + '-mark-' + index, 'box',
            new pc.Vec3(0.015, 0.003, BELT.width * 0.96),
            new pc.Vec3(spec.start, BELT.top + spec.rise + 0.002, 0), materials.frame);
        mark.render.castShadows = false;
        mark.render.receiveShadows = false;
        marks.push(mark);
    }
    return {
        spec: spec,
        body: body,
        home: center,
        speed: 0,
        travel: 0,
        marks: marks
    };
}

// One step of Bullet with the belts running. A belt is a body that stays in
// place and has the speed of its surface, so that the friction of the contact
// carries the boxes. Bullet takes the velocity of a kinematic body from where
// the body was one step ago: before the step a belt is put one step of travel
// ahead and told that it comes from its place, and after the step it is put
// back.
let beltTransform = null;
let beltOrigin = null;
function stepWorld(dt) {
    if (!beltTransform) {
        beltTransform = new Ammo.btTransform();
        beltOrigin = new Ammo.btVector3(0, 0, 0);
    }
    for (const belt of [belts.infeed, belts.main]) {
        belt.body.setPosition(belt.home.x + belt.speed * dt, belt.home.y, belt.home.z);
        beltOrigin.setValue(belt.home.x, belt.home.y, belt.home.z);
        beltTransform.setIdentity();
        beltTransform.setOrigin(beltOrigin);
        belt.body.rigidbody.body.setInterpolationWorldTransform(beltTransform);
    }
    app.systems.rigidbody.step(dt);
    for (const belt of [belts.infeed, belts.main]) {
        belt.body.setPosition(belt.home);
    }
}

function createStage() {
    app.scene.ambientLight = new pc.Color(0.48, 0.48, 0.48);
    const sun = new pc.Entity('sun');
    sun.addComponent('light', {
        type: 'directional', intensity: 0.95, castShadows: true,
        color: new pc.Color(1, 1, 1), shadowResolution: 1024,
        shadowDistance: 18, shadowBias: 0.2, normalOffsetBias: 0.03
    });
    sun.setEulerAngles(45, 30, 0);
    app.root.addChild(sun);
    const camera = new pc.Entity('camera');
    camera.addComponent('camera', {
        clearColor: new pc.Color(0.97, 0.98, 0.99, 1),
        farClip: 100
    });
    app.root.addChild(camera);
    orbitCamera = setupOrbitCamera(camera, scenePoint(0.25, 0.62, 0), 6.4);
    const floor = new pc.Entity('floor');
    floor.setPosition(0, -0.05, 0);
    floor.setLocalScale(14, 0.1, 12);
    floor.addComponent('render', { type: 'box', material: materials.floor });
    floor.addComponent('collision', {
        type: 'box', halfExtents: new pc.Vec3(7, 0.05, 6)
    });
    floor.addComponent('rigidbody', {
        type: 'static', mass: 0, friction: 0.8, restitution: 0
    });
    floor.render.receiveShadows = true;
    app.root.addChild(floor);
    // The floor stays when the scene is rebuilt, and so does its wireframe.
    floorOverlay = addRender(floor, 'floor-shape', 'box', new pc.Vec3(1, 1, 1),
        pc.Vec3.ZERO, materials.shape);
    floorOverlay.render.renderStyle = pc.RENDERSTYLE_WIREFRAME;
    floorOverlay.render.castShadows = false;
    floorOverlay.render.receiveShadows = false;
    const grid = new pc.Entity('grid');
    for (let index = -7; index <= 7; index++) {
        addRender(grid, 'grid-x-' + index, 'box', new pc.Vec3(0.006, 0.004, 12),
            new pc.Vec3(index, 0.003, 0), materials.grid);
        addRender(grid, 'grid-z-' + index, 'box', new pc.Vec3(14, 0.004, 0.006),
            new pc.Vec3(0, 0.003, index), materials.grid);
    }
    app.root.addChild(grid);
}

function setupOrbitCamera(camera, target, radius) {
    let yaw = CAMERA_YAW;
    let elevation = CAMERA_ELEVATION;
    let distance = radius;
    let dragging = false;
    let x = 0;
    let y = 0;
    const update = function () {
        const azimuth = yaw * Math.PI / 180;
        const pitch = elevation * Math.PI / 180;
        camera.setPosition(
            target.x + distance * Math.sin(azimuth) * Math.cos(pitch),
            target.y + distance * Math.sin(pitch),
            target.z + distance * Math.cos(azimuth) * Math.cos(pitch));
        camera.lookAt(target);
    };
    canvas.addEventListener('pointerdown', function (event) {
        dragging = true;
        x = event.clientX;
        y = event.clientY;
        canvas.setPointerCapture(event.pointerId);
    });
    canvas.addEventListener('pointermove', function (event) {
        if (!dragging) {
            return;
        }
        yaw -= (event.clientX - x) * 0.35;
        elevation = clamp(elevation + (event.clientY - y) * 0.2, 5, 80);
        x = event.clientX;
        y = event.clientY;
        update();
    });
    canvas.addEventListener('pointerup', function () { dragging = false; });
    canvas.addEventListener('pointercancel', function () { dragging = false; });
    canvas.addEventListener('wheel', function (event) {
        event.preventDefault();
        distance = clamp(distance * Math.exp(event.deltaY * 0.001), 2.5, 14);
        update();
    }, { passive: false });
    update();
    return {
        reset: function () {
            yaw = CAMERA_YAW;
            elevation = CAMERA_ELEVATION;
            distance = radius;
            update();
        }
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
    const identity = new pc.Quat();
    const guideLength = MAIN_END - INFEED.start;
    for (const side of [-1, 1]) {
        fixture('guide-' + (side < 0 ? 'near' : 'far'),
            new pc.Vec3(guideLength, 0.10, 0.02),
            scenePoint(INFEED.start + guideLength / 2, BELT.top + 0.03,
                side * (BELT.width / 2 + 0.012)),
            identity, GUIDE_FRICTION, materials.frame);
    }
    const slope = quatFromZ(CHUTE.slope);
    const along = new pc.Vec3(Math.cos(CHUTE.slope), -Math.sin(CHUTE.slope), 0);
    const normal = new pc.Vec3(Math.sin(CHUTE.slope), Math.cos(CHUTE.slope), 0);
    const top = new pc.Vec3(MAIN_END + 0.02, BELT.top - 0.02, 0);
    const middle = top.clone().add(along.clone().mulScalar(CHUTE.length / 2));
    fixture('chute', new pc.Vec3(CHUTE.length, 0.03, BELT.width + 0.06),
        middle.clone().sub(normal.clone().mulScalar(0.015)), slope,
        CHUTE.friction, materials.chute);
    for (const side of [-1, 1]) {
        fixture('chute-wall-' + (side < 0 ? 'near' : 'far'),
            new pc.Vec3(CHUTE.length, 0.10, 0.02),
            middle.clone().add(normal.clone().mulScalar(0.035))
                .add(scenePoint(0, 0, side * (BELT.width / 2 + 0.04))),
            slope, GUIDE_FRICTION, materials.frame);
    }
    for (const x of [INFEED.start + 0.15, INFEED.start + INFEED.length - 0.15,
        MAIN.start + 0.15, (MAIN.start + MAIN_END) / 2, MAIN_END - 0.15]) {
        for (const side of [-1, 1]) {
            decoration('leg', new pc.Vec3(0.06, BELT.top - BELT.thickness, 0.06),
                scenePoint(x, (BELT.top - BELT.thickness) / 2,
                    side * (BELT.width / 2 - 0.02)), materials.frame);
        }
    }
    const binX = MAIN_END + 0.02 + CHUTE.length * Math.cos(CHUTE.slope) + 0.28;
    decoration('bin-floor', new pc.Vec3(0.8, 0.03, 0.7),
        new pc.Vec3(binX, 0.015, 0), materials.frame);
    for (const [dx, dz, width, depth] of [[-0.4, 0, 0.03, 0.7], [0.4, 0, 0.03, 0.7],
        [0, -0.35, 0.8, 0.03], [0, 0.35, 0.8, 0.03]]) {
        decoration('bin-wall', new pc.Vec3(width, 0.26, depth),
            scenePoint(binX + dx, 0.13, dz), materials.frame);
    }
    for (const side of [-1, 1]) {
        decoration('sensor-post', new pc.Vec3(0.04, 0.22, 0.04),
            scenePoint(SENSOR_X, BELT.top + 0.11,
                side * (BELT.width / 2 + 0.06)), materials.sensor);
        decoration('station-post', new pc.Vec3(0.03, 0.34, 0.03),
            scenePoint(STATION_X, BELT.top + 0.17,
                side * (BELT.width / 2 + 0.06)), materials.station);
    }
    decoration('station-bar', new pc.Vec3(0.03, 0.03, BELT.width + 0.15),
        new pc.Vec3(STATION_X, BELT.top + 0.34, 0), materials.station);
    beam = decoration('sensor-beam',
        new pc.Vec3(0.006, 0.006, BELT.width + 0.12),
        new pc.Vec3(SENSOR_X, sensorHeight(), 0), materials.beam);
    beam.render.castShadows = false;
}

function createWorld() {
    worldRoot = new pc.Entity('conveyor-world');
    app.root.addChild(worldRoot);
    fixedBodies = [];
    overlays = [floorOverlay];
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
        delivered: 0, lost: 0, stationErrors: [], spacings: [],
        maximumSlipSpeed: 0
    };
    setPhysicsShapes(shapesVisible);
}

function feedBox() {
    const entity = boxBody('box-' + nextBoxId,
        new pc.Vec3(BOX.length, BOX.height, BOX.width),
        new pc.Vec3(FEED_X, BELT.top + INFEED.rise + BOX.height / 2 + 0.002, 0), {
            mass: boxMass,
            // Bullet multiplies the friction of the two bodies of a contact:
            // the belt has the friction of the line, and a box has 1.
            friction: 1,
            material: materials.box
        });
    // A box that has come to rest on a stopped belt must not fall asleep: a
    // belt that starts again does not wake it.
    entity.rigidbody.body.setActivationState(pc.BODYSTATE_DISABLE_DEACTIVATION);
    entity.rigidbody.linearVelocity = new pc.Vec3(line.infeedSpeed, 0, 0);
    const record = {
        id: nextBoxId++, entity: entity, body: entity,
        mesh: entity, position: entity.getPosition(),
        speed: line.infeedSpeed, slipSpeed: 0, slip: 0
    };
    entity.tags.add('conveyor-box');
    boxes.push(record);
}

function removeBox(box) {
    const overlay = box.entity.children.find(function (child) {
        return child.name.endsWith('-shape');
    });
    if (overlay) {
        overlays.splice(overlays.indexOf(overlay), 1);
    }
    boxes.splice(boxes.indexOf(box), 1);
    destroyEntity(box.entity);
    if (indexBox === box) {
        indexBox = null;
    }
    if (tracked === box) {
        tracked = null;
    }
}

function feedClear() {
    return boxes.every(function (box) {
        return Math.abs(box.position.x - FEED_X) > BOX.length + 0.05;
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
    belts.infeed.body.rigidbody.friction = friction;
    belts.main.body.rigidbody.friction = friction;
    for (const box of boxes) {
        box.entity.rigidbody.friction = 1;
    }
}

function setBoxMass(value) {
    boxMass = clamp(Number(value), 0.5, 10);
    for (const box of boxes) {
        box.entity.rigidbody.mass = boxMass;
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
    if (demoTicks >= Math.round(DEMO_STAGES[demoStage].seconds / TIME_STEP) &&
        line.state !== 'INDEX') {
        demoStage = (demoStage + 1) % DEMO_STAGES.length;
        demoTicks = 0;
        applyScenario(DEMO_STAGES[demoStage].scenario);
    }
    demoTicks++;
}

function control(dt) {
    if (autoDemo) {
        updateDemo();
    }
    const previous = line.state;
    const event = line.update(dt, sensor.blocked);
    if (previous === 'RUN' && line.state === 'INDEX') {
        if (indexBox && sensor.box) {
            stats.spacings.push(indexBox.position.x - sensor.box.position.x);
        }
        indexBox = sensor.box;
    }
    if (event === 'stopped') {
        pendingStop = { box: indexBox, ticks: 0 };
    }
    belts.infeed.speed = line.infeedSpeed;
    belts.main.speed = line.speed;
    for (const belt of [belts.infeed, belts.main]) {
        belt.travel += belt.speed * dt;
    }
    if (line.feedDue && feedClear()) {
        feedBox();
        line.fed();
    }
}

function readSensor() {
    const hits = app.systems.rigidbody.raycastAll(
        scenePoint(SENSOR_X, sensorHeight(), -BELT.width / 2 - 0.06),
        scenePoint(SENSOR_X, sensorHeight(), BELT.width / 2 + 0.06),
        { sort: true });
    const hit = hits.find(function (result) {
        return result.entity && result.entity.tags.has('conveyor-box');
    });
    const box = hit ? boxes.find(function (entry) { return entry.entity === hit.entity; }) : null;
    return { blocked: Boolean(box), box: box || null };
}

function measure() {
    physicsTicks++;
    sensor = readSensor();
    for (const box of boxes.slice()) {
        const position = box.entity.getPosition();
        box.position = position;
        if (position.y < 0.24) {
            if (position.x > MAIN_END) {
                stats.delivered++;
            } else {
                stats.lost++;
            }
            removeBox(box);
            continue;
        }
        box.speed = box.entity.rigidbody.linearVelocity.x;
        const onBelt = position.x < MAIN_END &&
            position.y < BELT.top + BOX.height;
        // The infeed belt carries a box until the rear end of the box has
        // left it (see TRANSFER_STEP).
        const belt = position.x - BOX.length / 2 < INFEED_END ? belts.infeed : belts.main;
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
        const x = box.position.x;
        if (x <= STATION_X + 0.45 &&
            (!next || x > next.position.x)) {
            next = box;
        }
    }
    if (next !== tracked) {
        if (tracked && tracked.entity.render) {
            tracked.entity.render.material = materials.box;
        }
        if (next) {
            next.entity.render.material = materials.tracked;
        }
        tracked = next;
    }
}

function millimetres(value) {
    return (value * 1000).toFixed(0) + ' mm';
}

function updateReadouts() {
    if (boxes.some(function (box) {
        return !Number.isFinite(box.position.x);
    })) {
        reportError(new Error('Non-finite physics state. Reload the page to restart.'));
        return;
    }
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    const last = function (values) {
        return values.length ? values[values.length - 1] : null;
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
    text('time', (physicsTicks * TIME_STEP).toFixed(2) + ' s' +
        (paused ? ' (paused)' : ''));
    materials.beam.diffuse = materialColor(sensor.blocked ? '#f2a600' : '#dc3c3d');
    materials.beam.update();
    const showBeam = document.getElementById('beam').checked;
    beam.enabled = showBeam;
    for (const belt of [belts.infeed, belts.main]) {
        for (let index = 0; index < belt.marks.length; index++) {
            const offset = (index * MARK_PITCH + belt.travel) % belt.spec.length;
            belt.marks[index].setPosition(
                belt.spec.start + offset, BELT.top + belt.spec.rise + 0.002, 0);
        }
    }
    if (autoDemo) {
        syncSliders();
    }
    charts.draw();
}

function materialColor(hex) {
    const value = Number.parseInt(hex.slice(1), 16);
    return new pc.Color(
        ((value >> 16) & 255) / 255,
        ((value >> 8) & 255) / 255,
        (value & 255) / 255);
}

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
    for (const id of ['scenario', 'speed', 'acceleration', 'friction',
        'mass', 'pitch', 'indexing']) {
        document.getElementById(id).disabled = enabled;
    }
    syncSliders();
}

function setPaused(value) {
    paused = value;
    app.systems.rigidbody.enabled = !paused;
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

function stepPhysics(dt) {
    if (paused) {
        return;
    }
    control(dt);
    stepWorld(dt);
    measure();
}

function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    control(TIME_STEP);
    stepWorld(TIME_STEP);
    measure();
    updateReadouts();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const overlay of overlays) {
        if (!overlay.destroyed) {
            overlay.enabled = visible;
        }
    }
    document.getElementById('shapes').checked = visible;
}

function resetSimulation() {
    destroyEntity(worldRoot);
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    scenario = DEFAULTS.scenario;
    const settings = Conveyor.SCENARIOS.find(function (entry) {
        return entry.key === scenario;
    });
    friction = settings.friction;
    boxMass = settings.mass;
    shapesVisible = true;
    charts.clear();
    loop.reset();
    orbitCamera.reset();
    createWorld();
    syncControls();
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    document.getElementById('beam').checked = true;
    app.systems.rigidbody.gravity.set(0, -GRAVITY, 0);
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
        document.getElementById(id).addEventListener('input', function (event) {
            sliders[id](event.target.value);
            syncSliders();
        });
    }
    document.getElementById('indexing').addEventListener('change', function (event) {
        line.indexing = event.target.checked;
    });
    document.getElementById('gravity').addEventListener('change', function (event) {
        app.systems.rigidbody.gravity.set(0, event.target.checked ? -GRAVITY : 0, 0);
    });
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
    });
    document.getElementById('beam').addEventListener('change', function (event) {
        beam.enabled = event.target.checked;
    });
    document.getElementById('shapes').addEventListener('change', function (event) {
        setPhysicsShapes(event.target.checked);
    });
    document.getElementById('pause').addEventListener('click', function () {
        setPaused(!paused);
    });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', resetSimulation);
    syncControls();
}

function resizeCanvas() {
    const bounds = canvas.parentElement.getBoundingClientRect();
    app.resizeCanvas(Math.round(bounds.width), Math.round(bounds.height));
}

function counts() {
    return {
        bodies: Object.keys(app.systems.rigidbody.store).length,
        collisions: Object.keys(app.systems.collision.store).length,
        renders: app.root.findComponents('render').length,
        boxes: boxes.length,
        overlays: overlays.filter(function (entry) { return !entry.destroyed; }).length
    };
}

function bodyVelocity(body) {
    return body.rigidbody.linearVelocity.clone();
}

function bodyPose(body) {
    return { position: body.getPosition().clone(), rotation: body.getRotation().clone() };
}

window.sample = {
    TIME_STEP: TIME_STEP,
    GRAVITY: GRAVITY,
    BELT: BELT,
    MAIN: MAIN,
    MAIN_END: MAIN_END,
    INFEED_END: INFEED_END,
    TRANSFER_STEP: TRANSFER_STEP,
    BOX: BOX,
    SPEED_RATIO: SPEED_RATIO,
    DEFAULTS: DEFAULTS,
    DEMO_STAGES: DEMO_STAGES,
    CHART_SECONDS: CHART_SECONDS,
    CHART_TICKS: CHART_TICKS,
    AMMO_URLS: AMMO_URLS,
    PLAYCANVAS_VERSION: PLAYCANVAS_VERSION,
    get app() { return app; },
    get device() { return device; },
    get world() { return app.systems.rigidbody; },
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
    bodyPose: bodyPose,
    bodyVelocity: bodyVelocity,
    setDemo: setDemo,
    setPhysicsShapes: setPhysicsShapes,
    resetSimulation: resetSimulation,
    updateReadouts: updateReadouts,
    advanceFrame: function (milliseconds) {
        loop.advance(milliseconds / 1000);
        updateReadouts();
    },
    advanceFixed: function (seconds, inspect) {
        for (let index = 0; index < Math.round(seconds / TIME_STEP); index++) {
            control(TIME_STEP);
            stepWorld(TIME_STEP);
            measure();
            if (inspect) {
                inspect();
            }
        }
        updateReadouts();
    },
    stopLoop: function () {
        manualMode = true;
        loop.stop();
    },
    startLoop: function () {
        manualMode = false;
        loop.start();
    },
    counts: counts
};

async function init() {
    await loadAmmo();
    const renderer = new URLSearchParams(location.search).get('renderer') || 'auto';
    const graphics = await createApp(canvas, renderer);
    app = graphics.app;
    device = graphics.device;
    app.start();
    configurePhysics(app, TIME_STEP);
    // A box that lies on two belts at once is rubbed two ways. With friction
    // along one direction of a contact it drifted 32 mm to the side, and one
    // box in six crossed to the main belt 0.15 m late.
    useTwoFrictionDirections(app);
    createMaterials();
    createStage();
    charts = TimeCharts.create(document.getElementById('charts'), {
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
    createWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    app.on('update', function (dt) {
        if (!manualMode) {
            loop.advance(dt);
        }
        updateReadouts();
    });
    setupControls();
    resizeCanvas();
    resizeObserver = new ResizeObserver(resizeCanvas);
    resizeObserver.observe(canvas.parentElement);
    app.on('destroy', function () {
        resizeObserver.disconnect();
        for (const value of Object.values(materials)) {
            destroyMaterial(value);
        }
    });
    document.getElementById('status').textContent =
        (device.isWebGPU ? 'WebGPU' : 'WebGL 2') +
        ' | PlayCanvas ' + PLAYCANVAS_VERSION +
        ' | Ammo.js | Physics: 240 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
