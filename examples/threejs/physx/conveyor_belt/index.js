import { THREE, loadPhysX, physxVersion, shapeCount, PhysicsWorld, createStage, ShapeViewer, material, syncObject,
    disposeObject, objectCount, leftHandedView, setFriction, setMassProperties, setBodyVelocity, bodyVelocity, bodyPose,
    rotationFromLeftHanded } from '../physx-common.js';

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
const canvas = document.getElementById('c');
let stage;
let world;
let group;
let viewer;
let charts;
// Fixed parts of the line, and the two belts.
let fixedBodies;
let belts;
let beam;
let materials;
let boxGeometry;
// One material of PhysX for the belts and the boxes: they share the friction.
let frictionMaterial;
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
let running = false;
let lastFrame = null;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    running = false;
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

// A box mesh without physics, for the frame of the line.
function decoration(dimensions, position, look) {
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(dimensions[0], dimensions[1], dimensions[2]), look);
    mesh.position.copy(position);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    group.add(mesh);
    return mesh;
}

// A static part of the line.
function fixture(name, dimensions, position, rotation, surface, look) {
    const body = world.addStatic(name, position, rotation, [{ type: 'box', size: dimensions, friction: surface }]);
    const mesh = decoration(dimensions, position, look);
    mesh.quaternion.copy(rotation);
    fixedBodies.push(body);
    return body;
}

// A belt is one body that stays in place while its surface moves at the belt
// speed (PhysicsWorld.addMovingSurface), so only the friction of the moving
// surface acts on the boxes.
function createBelt(name, spec) {
    const center = new THREE.Vector3(spec.start + spec.length / 2, BELT.top - BELT.thickness / 2, 0);
    const body = world.addMovingSurface(name, center, new THREE.Quaternion(),
        [{ type: 'box', size: [spec.length, BELT.thickness, BELT.width], material: frictionMaterial }]);
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(spec.length, BELT.thickness, BELT.width), materials.belt);
    mesh.position.copy(center);
    mesh.receiveShadow = true;
    group.add(mesh);
    fixedBodies.push(body);

    // Transverse marks that travel with the belt show its motion.
    const marks = document.createElement('canvas');
    marks.width = 128;
    marks.height = 32;
    const context = marks.getContext('2d');
    context.fillStyle = '#2f3947';
    context.fillRect(0, 0, 128, 32);
    context.fillStyle = '#56647b';
    context.fillRect(0, 0, 8, 32);
    const texture = new THREE.CanvasTexture(marks);
    texture.colorSpace = THREE.SRGBColorSpace;
    texture.wrapS = THREE.RepeatWrapping;
    texture.repeat.set(spec.length / MARK_PITCH, 1);
    const look = new THREE.MeshPhongMaterial({ map: texture, specular: new THREE.Color(0.05, 0.05, 0.05), shininess: 32 });
    const surface = new THREE.Mesh(new THREE.PlaneGeometry(spec.length, BELT.width), look);
    surface.rotation.x = -Math.PI / 2;
    surface.position.set(center.x, BELT.top + 0.001, 0);
    surface.receiveShadow = true;
    group.add(surface);
    return { spec: spec, body: body, texture: texture, speed: 0, travel: 0 };
}

function createLine() {
    const identity = new THREE.Quaternion();
    const V = THREE.Vector3;
    belts = {
        infeed: createBelt('infeed-belt', INFEED),
        main: createBelt('main-belt', MAIN)
    };
    // Side guides keep the boxes on the belts.
    const guideLength = MAIN_END - INFEED.start;
    for (const side of [-1, 1]) {
        fixture('guide-' + (side < 0 ? 'near' : 'far'), [guideLength, 0.10, 0.02],
            new V(INFEED.start + guideLength / 2, BELT.top + 0.03, side * (BELT.width / 2 + 0.012)),
            identity, GUIDE_FRICTION, materials.frame);
    }
    // The chute starts just below the end of the main belt.
    const slope = rotationFromLeftHanded(LeftHanded.Quaternion.RotationAxis(LeftHanded.Axis.Z, -CHUTE.slope));
    const along = new V(Math.cos(CHUTE.slope), -Math.sin(CHUTE.slope), 0);
    const normal = new V(Math.sin(CHUTE.slope), Math.cos(CHUTE.slope), 0);
    const top = new V(MAIN_END + 0.02, BELT.top - 0.02, 0);
    const middle = top.clone().addScaledVector(along, CHUTE.length / 2);
    fixture('chute', [CHUTE.length, 0.03, BELT.width + 0.06], middle.clone().addScaledVector(normal, -0.015),
        slope, CHUTE.friction, materials.chute);
    for (const side of [-1, 1]) {
        fixture('chute-wall-' + (side < 0 ? 'near' : 'far'), [CHUTE.length, 0.10, 0.02],
            middle.clone().addScaledVector(normal, 0.035).add(new V(0, 0, side * (BELT.width / 2 + 0.04))),
            slope, GUIDE_FRICTION, materials.frame);
    }
    // Legs, the collection bin and the sensor posts are drawn only.
    for (const x of [INFEED.start + 0.15, INFEED.start + INFEED.length - 0.15,
        MAIN.start + 0.15, (MAIN.start + MAIN_END) / 2, MAIN_END - 0.15]) {
        for (const side of [-1, 1]) {
            decoration([0.06, BELT.top - BELT.thickness, 0.06],
                new V(x, (BELT.top - BELT.thickness) / 2, side * (BELT.width / 2 - 0.02)), materials.frame);
        }
    }
    const binX = MAIN_END + 0.02 + CHUTE.length * Math.cos(CHUTE.slope) + 0.28;
    decoration([0.8, 0.03, 0.7], new V(binX, 0.015, 0), materials.frame);
    for (const [dx, dz, width, depth] of [[-0.4, 0, 0.03, 0.7], [0.4, 0, 0.03, 0.7],
        [0, -0.35, 0.8, 0.03], [0, 0.35, 0.8, 0.03]]) {
        decoration([width, 0.26, depth], new V(binX + dx, 0.13, dz), materials.frame);
    }
    for (const side of [-1, 1]) {
        decoration([0.04, 0.22, 0.04], new V(SENSOR_X, BELT.top + 0.11, side * (BELT.width / 2 + 0.06)), materials.sensor);
        decoration([0.03, 0.34, 0.03], new V(STATION_X, BELT.top + 0.17, side * (BELT.width / 2 + 0.06)), materials.station);
    }
    decoration([0.03, 0.03, BELT.width + 0.15], new V(STATION_X, BELT.top + 0.34, 0), materials.station);
    beam = new THREE.Line(new THREE.BufferGeometry().setFromPoints([
        new V(SENSOR_X, sensorHeight(), -BELT.width / 2 - 0.06), new V(SENSOR_X, sensorHeight(), BELT.width / 2 + 0.06)]),
    new THREE.LineBasicMaterial({ color: new THREE.Color('#dc3c3d') }));
    group.add(beam);
}

function sensorHeight() {
    return BELT.top + 0.13;
}

function createWorld() {
    world = new PhysicsWorld(-GRAVITY, TIME_STEP);
    group = new THREE.Group();
    stage.scene.add(group);
    materials = {
        belt: material('#2f3947'),
        frame: material('#8695a8'),
        chute: material('#a9b4c2'),
        sensor: material('#b3261e'),
        station: material('#1f7a4d'),
        box: material('#c79a5f'),
        tracked: material(COLORS.box)
    };
    boxGeometry = new THREE.BoxGeometry(BOX.length, BOX.height, BOX.width);
    frictionMaterial = world.ownMaterial(friction);
    fixedBodies = [];
    fixedBodies.push(world.addStatic('floor', new THREE.Vector3(0, -0.05, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [14, 0.10, 12], friction: 0.8 }]));
    createLine();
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
    viewer = new ShapeViewer(stage.scene);
    world.before.push(function (dt) { control(dt); });
    world.after.push(measure);
}

// Mass properties of a solid box of the given mass: the moments of inertia
// of a box are m (b^2 + c^2) / 12.
function boxInertia(mass) {
    const square = function (value) { return value * value; };
    return new THREE.Vector3(
        mass * (square(BOX.height) + square(BOX.width)) / 12,
        mass * (square(BOX.length) + square(BOX.width)) / 12,
        mass * (square(BOX.length) + square(BOX.height)) / 12);
}

// Places a new box on the infeed belt, moving with the belt.
function feedBox() {
    const body = world.addDynamic('box-' + nextBoxId, new THREE.Vector3(FEED_X, BELT.top + BOX.height / 2 + 0.002, 0),
        new THREE.Quaternion(), boxMass, [{ type: 'box', size: [BOX.length, BOX.height, BOX.width], material: frictionMaterial }]);
    setMassProperties(body, boxMass, boxInertia(boxMass));
    setBodyVelocity(body, new THREE.Vector3(line.infeedSpeed, 0, 0));
    const object = new THREE.Mesh(boxGeometry, materials.box);
    object.castShadow = true;
    object.receiveShadow = true;
    syncObject(body.actor, object);
    group.add(object);
    if (shapesVisible) {
        viewer.show(body);
    }
    boxes.push({ id: nextBoxId++, body: body, object: object, mesh: leftHandedView(body),
        position: bodyPose(body).position, speed: line.infeedSpeed, slipSpeed: 0, slip: 0 });
}

function removeBox(box) {
    viewer.hide(box.body);
    world.removeBody(box.body);
    group.remove(box.object);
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
        return Math.abs(box.position.x - FEED_X) > BOX.length + 0.05;
    });
}

function setSpeed(value) {
    line.speedTarget = clamp(Number(value), 0, 1.5);
}

function setAcceleration(value) {
    line.acceleration = clamp(Number(value), 0.5, 20);
}

function setPitch(value) {
    line.pitch = clamp(Number(value), 0.4, 1);
}

// The same friction coefficient is given to the belts and to the boxes.
function setBoxFriction(value) {
    friction = clamp(Number(value), 0.05, 1);
    setFriction(frictionMaterial, friction);
}

function setBoxMass(value) {
    boxMass = clamp(Number(value), 0.5, 10);
    for (const box of boxes) {
        setMassProperties(box.body, boxMass, boxInertia(boxMass));
    }
}

function applyScenario(key) {
    const settings = Conveyor.SCENARIOS.find(function (entry) { return entry.key === key; });
    scenario = key;
    setAcceleration(settings.acceleration);
    setBoxFriction(settings.friction);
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
function control(dt) {
    if (autoDemo) {
        updateDemo();
    }
    const state = line.state;
    const event = line.update(dt, sensor.blocked);
    if (state === 'RUN' && line.state === 'INDEX') {
        // The spacing is measured between the boxes that reach the sensor.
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
        belt.body.velocity.set(belt.speed, 0, 0);
        belt.travel += belt.speed * dt;
    }
    if (line.feedDue && feedClear()) {
        feedBox();
        line.fed();
    }
}

// The photo-eye: a ray across the main belt, above the side guides.
function readSensor() {
    const hit = world.raycast(new THREE.Vector3(SENSOR_X, sensorHeight(), -BELT.width / 2 - 0.06),
        new THREE.Vector3(SENSOR_X, sensorHeight(), BELT.width / 2 + 0.06));
    const box = hit ? boxes.find(function (entry) { return entry.body === hit.body; }) : null;
    return { blocked: Boolean(box), box: box || null };
}

// Runs after every physics step: read the sensor, follow the boxes and record the charts.
function measure() {
    physicsTicks++;
    sensor = readSensor();
    for (const box of boxes.slice()) {
        box.position = bodyPose(box.body).position;
        const position = box.position;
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
        box.speed = bodyVelocity(box.body).x;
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
            stats.stationErrors.push(box.position.x + BOX.length / 2 - STATION_X);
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
        const x = box.position.x;
        if (x <= STATION_X + 0.45 && (!next || x > next.position.x)) {
            next = box;
        }
    }
    if (next !== tracked) {
        if (tracked) {
            tracked.object.material = materials.box;
        }
        if (next) {
            next.object.material = materials.tracked;
        }
        tracked = next;
    }
}

function millimetres(value) {
    return (value * 1000).toFixed(0) + ' mm';
}

function updateReadouts() {
    if (boxes.some(function (box) { return !Number.isFinite(box.position.x); })) {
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
    beam.material.color.set(sensor.blocked ? '#f2a600' : '#dc3c3d');
    for (const belt of [belts.infeed, belts.main]) {
        belt.texture.offset.x = -(belt.travel / MARK_PITCH) % 1;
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
    const bodies = fixedBodies.concat(boxes.map(function (box) { return box.body; }));
    for (const body of bodies) {
        if (visible) {
            viewer.show(body);
        } else {
            viewer.hide(body);
        }
    }
}

function draw() {
    for (const box of boxes) {
        syncObject(box.body.actor, box.object);
    }
    viewer.update();
    updateReadouts();
    stage.render();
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

function resetSimulation() {
    viewer.dispose();
    stage.scene.remove(group);
    disposeObject(group);
    for (const look of Object.values(materials)) {
        look.dispose();
    }
    boxGeometry.dispose();
    world.release();
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    scenario = DEFAULTS.scenario;
    const settings = Conveyor.SCENARIOS.find(function (entry) { return entry.key === scenario; });
    friction = settings.friction;
    boxMass = settings.mass;
    charts.clear();
    createWorld();
    syncControls();
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    document.getElementById('beam').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    setDemo(true);
    setPhysicsShapes(true);
    draw();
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
    const sliders = { speed: setSpeed, acceleration: setAcceleration, friction: setBoxFriction,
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
        world.setGravity(event.target.checked ? -GRAVITY : 0);
    });
    document.getElementById('demo').addEventListener('change', function (event) { setDemo(event.target.checked); });
    document.getElementById('beam').addEventListener('change', function (event) { beam.visible = event.target.checked; });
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

// The state and functions that tests/threejs-physx/conveyor_belt.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    GRAVITY: GRAVITY,
    BELT: BELT,
    MAIN: MAIN,
    MAIN_END: MAIN_END,
    BOX: BOX,
    SPEED_RATIO: SPEED_RATIO,
    DEFAULTS: DEFAULTS,
    DEMO_STAGES: DEMO_STAGES,
    CHART_SECONDS: CHART_SECONDS,
    CHART_TICKS: CHART_TICKS,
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
    bodyPose: bodyPose,
    setDemo: setDemo,
    setPhysicsShapes: setPhysicsShapes,
    resetSimulation: resetSimulation,
    updateReadouts: updateReadouts,
    startLoop: startLoop,
    stopLoop: stopLoop,
    advanceFrame: function (milliseconds) { world.advance(milliseconds); },
    draw: draw,
    get stage() { return stage; },
    counts: function () {
        return { shapes: shapeCount(), bodies: world.bodies.length, objects: objectCount(stage.scene),
            wireframes: viewer.entries.size };
    }
};

async function init() {
    // The camera looks along +Z from the near side, so the boxes travel to the right.
    // The line is long, so the view keeps its width on any canvas shape.
    stage = createStage(canvas, { alpha: -Math.PI / 2 - 0.35, beta: 1.08, radius: 6.4, minDistance: 2.5, maxDistance: 14,
        horizontalFov: 0.95, target: new THREE.Vector3(0.25, 0.62, 0) });
    await loadPhysX();
    const gl = stage.renderer.getContext();
    document.getElementById('status').textContent = (gl instanceof WebGL2RenderingContext ? 'WebGL 2' : 'WebGL 1') +
        ' | PhysX ' + physxVersion() + ' | Physics: 240 Hz';
    charts = createCharts();
    createWorld();
    setupControls();
    document.getElementById('controls').disabled = false;
    startLoop();
}

init().catch(reportError);
