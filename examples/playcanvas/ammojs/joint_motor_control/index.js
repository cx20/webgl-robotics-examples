import * as pc from 'playcanvas';
import {
    AMMO_URLS, PLAYCANVAS_VERSION, FixedStepLoop, configurePhysics, createApp,
    createBoxBody, createFixed, createHinge, createShapeOverlay, destroyEntity,
    destroyMaterial, loadAmmo, material
} from '../ammo-common.js';
import { JointControl } from './joint_controller.js';
import { TimeCharts } from './time_chart.js';

const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const GRAVITY = 9.81;
const STAND_SPACING = 1.3;
const PIVOT_HEIGHT = 1.35;
const ARM = { length: 0.8, height: 0.10, depth: 0.08, mass: 1 };
const JOINT_MIN = -100;
const JOINT_MAX = 100;
const MAX_SPEED = 120;
const SERVO_MAX_SPEED = 480;
const DEFAULTS = { gain: 6, torque: 30, load: 0, profile: 'sine' };
const JOINT_DAMPING = 0.05;
const HINGE_WINDOW = 80;
const HINGE_REBASE = 68;
const COLORS = {
    reference: '#666666',
    velocity: '#257de0',
    position: '#f47230',
    feedforward: '#00b894',
    native: '#f2a600'
};
const CHART_SECONDS = 8;
const CHART_TICKS = 4;
const HOMING_SECONDS = 6;
const DEMO_STAGES = [
    { label: 'Stage 1: sine reference. B lags by speed / gain.',
        seconds: 10, profile: 'sine', goals: [[0, 0]] },
    { label: 'Stage 2: smooth moves. B arrives late.',
        seconds: 9, profile: 'quintic', goals: [[0, 60], [3, -30], [6, 0]] },
    { label: 'Stage 3: steps. A has no speed to follow and stays. D ignores the standard speed limit.',
        seconds: 6, profile: 'step', goals: [[0, 45], [3, 0]] },
    { label: 'Stage 4: the arms move to -30 deg.',
        seconds: 3, profile: 'quintic', goals: [[0, -30]] },
    { label: 'Stage 5: 3 kg load and a 15 N m limit. The Hinge motors saturate and the arms sag.',
        seconds: 6, profile: 'quintic', load: 3, torque: 15 },
    { label: 'Stage 6: load removed. B, C and D return, A keeps the angle it lost.',
        seconds: 6, profile: 'quintic', goals: [[3, 0]] },
    { label: 'Homing: every joint returns to 0 deg under position control.',
        seconds: 3, home: true }
];

const canvas = document.getElementById('c');
const materials = {};
let app;
let device;
let camera;
let orbitCamera;
let robotRoot;
let floor;
let floorOverlay;
let stands = [];
let reference;
let charts;
let loop;
let resizeObserver;
let ticks = 0;
let autoDemo = false;
let paused = false;
let homing = false;
let homingTicks = 0;
let demoStage = 0;
let demoTicks = 0;
let demoGoal = 0;
let selectedProfile = DEFAULTS.profile;
let gain = DEFAULTS.gain;
let torqueLimit = DEFAULTS.torque;
let loadMass = DEFAULTS.load;
let manualMode = false;
let initialized = false;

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

function add(a, b) {
    return new pc.Vec3(a.x + b.x, a.y + b.y, a.z + b.z);
}

function loadSize(mass) {
    return 0.11 * Math.cbrt(mass);
}

function gravityTorque(angle) {
    return (ARM.mass * ARM.length / 2 + loadMass * ARM.length) *
        GRAVITY * Math.cos(angle * DEG);
}

function createMaterials() {
    materials.floor = material(device, '#e2e8f0');
    materials.post = material(device, '#48576b');
    materials.reference = material(device, '#1f2733');
    materials.hub = material(device, '#d4dce6');
    materials.load = material(device, '#3f4a5a');
    materials.shape = material(device, '#2563a6', { opacity: 0.22 });
    materials.grid = material(device, '#bac7d8');
    JointControl.MODES.forEach(function (mode) {
        materials[mode.key] = material(device, COLORS[mode.key]);
    });
}

function createGrid() {
    const grid = new pc.Entity('grid');
    app.root.addChild(grid);
    for (let index = -6; index <= 6; index++) {
        const x = new pc.Entity('grid-x-' + index);
        x.addComponent('render', { type: 'box', material: materials.grid });
        x.setLocalScale(0.008, 0.004, 12);
        x.setPosition(index, 0.002, 0);
        grid.addChild(x);
        const z = new pc.Entity('grid-z-' + index);
        z.addComponent('render', { type: 'box', material: materials.grid });
        z.setLocalScale(12, 0.004, 0.008);
        z.setPosition(0, 0.002, index);
        grid.addChild(z);
    }
}

function setupOrbitCamera() {
    const target = new pc.Vec3(0.38, 1.0, 0);
    let yaw = 0;
    let elevation = 8;
    let radius = 6;
    let dragging = false;
    let lastX = 0;
    let lastY = 0;
    const update = function () {
        const azimuth = yaw * DEG;
        const pitch = elevation * DEG;
        camera.setPosition(
            target.x + radius * Math.sin(azimuth) * Math.cos(pitch),
            target.y + radius * Math.sin(pitch),
            target.z + radius * Math.cos(azimuth) * Math.cos(pitch));
        camera.lookAt(target);
    };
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
        yaw -= (event.clientX - lastX) * 0.35;
        elevation = clamp(elevation + (event.clientY - lastY) * 0.2, -5, 75);
        lastX = event.clientX;
        lastY = event.clientY;
        update();
    });
    canvas.addEventListener('pointerup', function () { dragging = false; });
    canvas.addEventListener('pointercancel', function () { dragging = false; });
    canvas.addEventListener('wheel', function (event) {
        event.preventDefault();
        radius = clamp(radius * Math.exp(event.deltaY * 0.001), 3, 12);
        update();
    }, { passive: false });
    update();
    return {
        reset: function () {
            yaw = 0;
            elevation = 8;
            radius = 6;
            update();
        }
    };
}

function createStage() {
    app.scene.ambientLight = new pc.Color(0.48, 0.48, 0.48);
    const light = new pc.Entity('sun');
    light.addComponent('light', {
        type: 'directional',
        color: new pc.Color(1, 1, 1),
        intensity: 0.9,
        castShadows: true,
        shadowBias: 0.2,
        shadowDistance: 16,
        shadowResolution: 1024
    });
    light.setEulerAngles(45, 30, 0);
    app.root.addChild(light);
    camera = new pc.Entity('camera');
    camera.addComponent('camera', {
        clearColor: new pc.Color(0.97, 0.98, 0.99, 1),
        farClip: 100,
        fov: 42
    });
    app.root.addChild(camera);
    orbitCamera = setupOrbitCamera();
    floor = createBoxBody(app, app.root, {
        name: 'floor',
        size: new pc.Vec3(12, 0.10, 12),
        position: new pc.Vec3(0, -0.05, 0),
        mass: 0,
        friction: 0.8,
        material: materials.floor,
        castShadows: false
    });
    floorOverlay = createShapeOverlay(app, app.root, {
        name: 'floor-shape',
        type: 'box',
        material: materials.shape,
        scale: new pc.Vec3(12.01, 0.101, 12.01)
    });
    floorOverlay.setPosition(0, -0.05, 0);
    createGrid();
}

function createOverlay(root, body, type, scale) {
    const overlay = createShapeOverlay(app, root, {
        name: body.name + '-shape',
        type,
        material: materials.shape,
        scale
    });
    return { entity: overlay, source: body };
}

function createStand(mode, x) {
    const pivot = new pc.Vec3(x, PIVOT_HEIGHT, 0);
    const postHeight = PIVOT_HEIGHT + 0.12;
    const post = createBoxBody(app, robotRoot, {
        name: 'post-' + mode.key,
        size: new pc.Vec3(0.14, postHeight, 0.14),
        position: new pc.Vec3(x, postHeight / 2, -0.13),
        mass: 0,
        material: materials.post,
        friction: 0.6
    });
    const foot = new pc.Entity('foot-' + mode.key);
    foot.addComponent('render', { type: 'box', material: materials.post });
    foot.setLocalScale(0.5, 0.04, 0.44);
    foot.setPosition(x, 0.02, -0.13);
    robotRoot.addChild(foot);
    const plate = new pc.Entity('plate-' + mode.key);
    plate.addComponent('render', { type: 'box', material: materials[mode.key] });
    plate.setLocalScale(0.12, 0.18, 0.04);
    plate.setPosition(x, 0.13, 0.17);
    robotRoot.addChild(plate);
    const arm = createBoxBody(app, robotRoot, {
        name: 'arm-' + mode.key,
        size: new pc.Vec3(ARM.length, ARM.height, ARM.depth),
        position: new pc.Vec3(x + ARM.length / 2, PIVOT_HEIGHT, 0),
        mass: ARM.mass,
        material: materials[mode.key],
        linearDamping: JOINT_DAMPING,
        angularDamping: JOINT_DAMPING
    });
    const hub = new pc.Entity('hub-' + mode.key);
    hub.addComponent('render', { type: 'cylinder', material: materials.hub });
    hub.setLocalScale(0.17, 0.13, 0.17);
    hub.setPosition(pivot);
    hub.setEulerAngles(90, 0, 0);
    robotRoot.addChild(hub);
    const load = createBoxBody(app, robotRoot, {
        name: 'load-' + mode.key,
        size: new pc.Vec3(0.001, 0.001, 0.001),
        position: new pc.Vec3(x + ARM.length, PIVOT_HEIGHT, 0),
        mass: 0.001,
        material: materials.load,
        linearDamping: 0.05,
        angularDamping: 0.1
    });
    load.rigidbody.mask = 0;
    load.rigidbody.group = 1;
    load.rigidbody.gravityScale = 0;
    load.render.enabled = false;
    const hinge = createHinge(robotRoot, {
        name: 'hinge-' + mode.key,
        position: pivot,
        rotation: new pc.Quat().setFromEulerAngles(0, -90, 0),
        entityA: arm,
        entityB: post,
        limitMin: -HINGE_WINDOW,
        limitMax: HINGE_WINDOW,
        maxMotorForce: torqueLimit
    });
    const fixed = createFixed(robotRoot, {
        name: 'load-fixed-' + mode.key,
        position: new pc.Vec3(x + ARM.length, PIVOT_HEIGHT, 0),
        rotation: new pc.Quat(),
        entityA: load,
        entityB: arm
    });
    const constraint = hinge.joint.constraint;
    if (constraint && typeof constraint.enableFeedback === 'function') {
        constraint.enableFeedback(true);
    }
    const needle = new pc.Entity('needle-' + mode.key);
    const pointer = new pc.Entity('needle-pointer-' + mode.key);
    pointer.addComponent('render', { type: 'box', material: materials.reference });
    pointer.setLocalScale(ARM.length + 0.12, 0.016, 0.006);
    pointer.setLocalPosition((ARM.length + 0.12) / 2, 0, ARM.depth / 2 + 0.01);
    needle.addChild(pointer);
    needle.setPosition(pivot);
    robotRoot.addChild(needle);
    return {
        mode,
        post,
        arm,
        load,
        hinge,
        fixed,
        zeroAngle: 0,
        needle,
        angle: 0,
        error: 0,
        torque: 0,
        previousSpeed: 0,
        overlays: [
            createOverlay(robotRoot, post, 'box',
                new pc.Vec3(0.14, postHeight, 0.14)),
            createOverlay(robotRoot, arm, 'box',
                new pc.Vec3(ARM.length, ARM.height, ARM.depth)),
            createOverlay(robotRoot, load, 'box', new pc.Vec3(0.001, 0.001, 0.001))
        ]
    };
}

function createWorld() {
    robotRoot = new pc.Entity('motor-test-stands');
    app.root.addChild(robotRoot);
    reference = new JointControl.Reference(0, JOINT_MIN, JOINT_MAX);
    reference.setProfile(selectedProfile);
    stands = JointControl.MODES.map(function (mode, index) {
        const x = (index - (JointControl.MODES.length - 1) / 2) * STAND_SPACING;
        const stand = createStand(mode, x);
        applyLoad(stand);
        return stand;
    });
    ticks = 0;
    syncVisuals();
}

function getJointAngle(stand) {
    const constraint = stand.hinge.joint.constraint;
    return stand.zeroAngle + (constraint ? constraint.getHingeAngle() / DEG : 0);
}

function rebaseHinge(stand) {
    // Ammo's Hinge accumulator becomes singular near 90 degrees. Only the
    // constraint frame is reframed; the arm continues to be physics-driven.
    const constraint = stand.hinge.joint.constraint;
    if (!constraint) {
        return;
    }
    const relative = constraint.getHingeAngle() / DEG;
    if (Math.abs(relative) < HINGE_REBASE) {
        return;
    }
    stand.zeroAngle = getJointAngle(stand);
    stand.hinge.setRotation(new pc.Quat().setFromEulerAngles(0, -90, 0));
    stand.hinge.joint.limits = new pc.Vec2(
        Math.max(JOINT_MIN - stand.zeroAngle, -HINGE_WINDOW),
        Math.min(JOINT_MAX - stand.zeroAngle, HINGE_WINDOW));
    stand.hinge.joint.refreshFrames();
}

function applyLoad(stand) {
    const active = loadMass > 0;
    const size = active ? loadSize(loadMass) : 0.001;
    stand.load.rigidbody.mass = active ? loadMass : 0.001;
    stand.load.rigidbody.gravityScale = active ? 1 : 0;
    stand.load.setLocalScale(size, size, size);
    stand.load.render.enabled = active;
    stand.overlays[2].entity.setLocalScale(size * 1.01, size * 1.01, size * 1.01);
    stand.overlays[2].entity.enabled = active &&
        document.getElementById('shapes').checked;
}

function setLoad(value) {
    loadMass = clamp(Number(value), 0, 3);
    stands.forEach(applyLoad);
}

function setTorqueLimit(value) {
    torqueLimit = clamp(Number(value), 0, 40);
    stands.forEach(function (stand) {
        stand.hinge.joint.maxMotorForce = torqueLimit;
    });
}

function setGain(value) {
    gain = clamp(Number(value), 1, 30);
}

function setProfile(value) {
    selectedProfile = value;
    if (!homing) {
        reference.setProfile(value);
    }
}

function startHoming() {
    homing = true;
    homingTicks = 0;
    reference.setProfile('quintic');
    reference.setGoal(0);
}

function finishHoming() {
    homing = false;
    reference.setProfile(selectedProfile);
}

function needsHoming() {
    return Math.abs(reference.angle) > 0.5 || stands.some(function (stand) {
        return Math.abs(getJointAngle(stand)) > 0.5;
    });
}

function enterDemoStage(index) {
    const entry = DEMO_STAGES[index];
    demoStage = index;
    demoTicks = 0;
    demoGoal = 0;
    setLoad(entry.load ?? DEFAULTS.load);
    setTorqueLimit(entry.torque ?? DEFAULTS.torque);
    if (entry.home) {
        startHoming();
    } else {
        homing = false;
        selectedProfile = entry.profile;
        reference.setProfile(entry.profile);
    }
}

function updateDemo() {
    let entry = DEMO_STAGES[demoStage];
    if (demoTicks >= Math.round(entry.seconds / TIME_STEP)) {
        enterDemoStage((demoStage + 1) % DEMO_STAGES.length);
        entry = DEMO_STAGES[demoStage];
    }
    const goals = entry.goals || [];
    while (demoGoal < goals.length &&
        demoTicks >= Math.round(goals[demoGoal][0] / TIME_STEP)) {
        reference.setGoal(goals[demoGoal][1]);
        demoGoal++;
    }
    demoTicks++;
}

function control(dt) {
    if (autoDemo) {
        updateDemo();
    } else if (homing) {
        homingTicks++;
        const arrived = reference.settled && stands.every(function (stand) {
            return Math.abs(reference.angle - getJointAngle(stand)) < 0.05;
        });
        if (arrived || homingTicks > HOMING_SECONDS / TIME_STEP) {
            finishHoming();
        }
    }
    reference.update(dt);
    stands.forEach(function (stand) {
        rebaseHinge(stand);
        let speed;
        if (stand.mode.key === 'native') {
            speed = clamp(reference.rate +
                gain * 5 * (reference.angle - getJointAngle(stand)),
                -SERVO_MAX_SPEED, SERVO_MAX_SPEED);
        } else {
            speed = JointControl.command(
                homing ? 'feedforward' : stand.mode.key,
                reference, getJointAngle(stand), gain, MAX_SPEED);
        }
        stand.hinge.joint.motorSpeed = speed;
        stand.hinge.joint.maxMotorForce = torqueLimit;
    });
}

function measuredTorque(stand) {
    const angularSpeed = stand.arm.rigidbody.angularVelocity.z;
    const acceleration = (angularSpeed - stand.previousSpeed) / TIME_STEP;
    stand.previousSpeed = angularSpeed;
    const size = loadSize(loadMass);
    const inertia = ARM.mass * (ARM.length * ARM.length + ARM.height * ARM.height) / 12 +
        ARM.mass * ARM.length * ARM.length / 4 +
        loadMass * (ARM.length * ARM.length + size * size / 6);
    return clamp(gravityTorque(stand.angle) + inertia * acceleration,
        -torqueLimit, torqueLimit);
}

function measure() {
    stands.forEach(function (stand) {
        stand.angle = getJointAngle(stand);
        stand.error = reference.angle - stand.angle;
        stand.torque = measuredTorque(stand);
        stand.needle.setEulerAngles(0, 0, reference.angle);
    });
    if (ticks % CHART_TICKS === 0) {
        charts.push({
            time: ticks * TIME_STEP,
            angle: [reference.angle].concat(stands.map(function (stand) { return stand.angle; })),
            error: [0].concat(stands.map(function (stand) { return stand.error; })),
            torque: [0].concat(stands.map(function (stand) { return stand.torque; }))
        });
    }
}

function stepPhysics(dt) {
    control(dt);
    app.systems.rigidbody.step(dt);
    ticks++;
    measure();
}

function syncVisuals() {
    stands.forEach(function (stand) {
        stand.overlays.forEach(function (overlay) {
            overlay.entity.setPosition(overlay.source.getPosition());
            overlay.entity.setRotation(overlay.source.getRotation());
        });
    });
}

function setDemo(enabled) {
    if (enabled && !autoDemo) {
        enterDemoStage(needsHoming() ? DEMO_STAGES.length - 1 : 0);
    }
    if (!enabled && homing) {
        finishHoming();
    }
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    ['profile', 'target', 'torque', 'load', 'home'].forEach(function (id) {
        document.getElementById(id).disabled = enabled;
    });
    syncSliders();
}

function setPaused(value) {
    paused = value;
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    stepPhysics(TIME_STEP);
    syncVisuals();
    updateReadouts();
}

function setPhysicsShapes(visible) {
    floorOverlay.enabled = visible;
    stands.forEach(function (stand) {
        stand.overlays[0].entity.enabled = visible;
        stand.overlays[1].entity.enabled = visible;
        stand.overlays[2].entity.enabled = visible && loadMass > 0;
    });
    document.getElementById('shapes').checked = visible;
}

function setNeedles(visible) {
    stands.forEach(function (stand) { stand.needle.enabled = visible; });
}

function syncSliders() {
    document.getElementById('profile').value = homing ? 'quintic' : selectedProfile;
    document.getElementById('target').value = reference.goal;
    document.getElementById('target-value').textContent =
        reference.goal.toFixed(0) + ' deg';
    document.getElementById('gain').value = gain;
    document.getElementById('gain-value').textContent = gain.toFixed(0) + ' /s';
    document.getElementById('torque').value = torqueLimit;
    document.getElementById('torque-value').textContent =
        torqueLimit.toFixed(0) + ' N m';
    document.getElementById('load').value = loadMass;
    document.getElementById('load-value').textContent = loadMass.toFixed(1) + ' kg';
}

function updateReadouts() {
    stands.forEach(function (stand) {
        if (!Number.isFinite(stand.angle)) {
            reportError(new Error('Non-finite physics state. Reload the page to restart.'));
            return;
        }
        const key = stand.mode.key;
        document.getElementById(key + '-angle').textContent = stand.angle.toFixed(1);
        document.getElementById(key + '-error').textContent = stand.error.toFixed(1);
        document.getElementById(key + '-torque').textContent = stand.torque.toFixed(1);
    });
    document.getElementById('reference-angle').textContent = reference.angle.toFixed(1);
    document.getElementById('reference-speed').textContent =
        reference.rate.toFixed(1) + ' deg/s';
    document.getElementById('predicted-lag').textContent =
        Math.abs(reference.rate / gain).toFixed(1) + ' deg';
    document.getElementById('gravity-torque').textContent =
        gravityTorque(0).toFixed(1) + ' N m';
    document.getElementById('demo-stage').textContent = autoDemo
        ? DEMO_STAGES[demoStage].label
        : (homing ? 'Manual: homing' : 'Manual');
    document.getElementById('time').textContent =
        (ticks * TIME_STEP).toFixed(2) + ' s' + (paused ? ' (paused)' : '');
    if (autoDemo || homing) {
        syncSliders();
    }
    charts.draw();
}

function resetSimulation() {
    destroyEntity(robotRoot);
    autoDemo = false;
    paused = false;
    homing = false;
    demoStage = 0;
    selectedProfile = DEFAULTS.profile;
    gain = DEFAULTS.gain;
    torqueLimit = DEFAULTS.torque;
    loadMass = DEFAULTS.load;
    charts.clear();
    loop.reset();
    orbitCamera.reset();
    createWorld();
    syncControls();
}

function syncControls() {
    app.systems.rigidbody.gravity.set(0, -GRAVITY, 0);
    document.getElementById('gravity').checked = true;
    document.getElementById('needles').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    setNeedles(true);
    setDemo(true);
    setPhysicsShapes(true);
    updateReadouts();
}

function setupControls() {
    const table = document.getElementById('readout');
    [{ key: 'reference', name: 'Reference' }].concat(JointControl.MODES.map(function (mode) {
        return { key: mode.key, name: mode.label + ' ' + mode.name };
    })).forEach(function (row) {
        const line = table.insertRow();
        const name = line.insertCell();
        const stroke = document.createElement('i');
        stroke.style.background = COLORS[row.key];
        const text = document.createElement('span');
        text.textContent = row.name;
        name.append(stroke, text);
        ['angle', 'error', 'torque'].forEach(function (column) {
            const cell = line.insertCell();
            if (row.key !== 'reference' || column === 'angle') {
                const output = document.createElement('output');
                output.id = row.key + '-' + column;
                cell.appendChild(output);
            }
        });
    });
    const profile = document.getElementById('profile');
    JointControl.PROFILES.forEach(function (entry) {
        profile.add(new Option(entry.name, entry.key));
    });
    profile.addEventListener('change', function (event) {
        setProfile(event.target.value);
    });
    document.getElementById('target').addEventListener('input', function (event) {
        reference.setGoal(Number(event.target.value));
        syncSliders();
    });
    document.getElementById('gain').addEventListener('input', function (event) {
        setGain(event.target.value);
        syncSliders();
    });
    document.getElementById('torque').addEventListener('input', function (event) {
        setTorqueLimit(event.target.value);
        syncSliders();
    });
    document.getElementById('load').addEventListener('input', function (event) {
        setLoad(event.target.value);
        syncSliders();
    });
    document.getElementById('gravity').addEventListener('change', function (event) {
        app.systems.rigidbody.gravity.set(0, event.target.checked ? -GRAVITY : 0, 0);
    });
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
    });
    document.getElementById('needles').addEventListener('change', function (event) {
        setNeedles(event.target.checked);
    });
    document.getElementById('shapes').addEventListener('change', function (event) {
        setPhysicsShapes(event.target.checked);
    });
    document.getElementById('home').addEventListener('click', startHoming);
    document.getElementById('pause').addEventListener('click', function () {
        setPaused(!paused);
    });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', resetSimulation);
    syncControls();
}

function createCharts() {
    const series = [{ label: 'Ref', name: 'Reference', color: COLORS.reference }].concat(
        JointControl.MODES.map(function (mode) {
            return {
                label: mode.label,
                name: mode.label + ' ' + mode.name,
                color: COLORS[mode.key]
            };
        }));
    return TimeCharts.create(document.getElementById('charts'), {
        seconds: CHART_SECONDS,
        series,
        charts: [
            { key: 'angle', title: 'Angle', unit: 'deg', range: [-110, 110],
                ticks: [-90, 0, 90], series: [0, 1, 2, 3, 4] },
            { key: 'error', title: 'Tracking error', unit: 'deg',
                scales: [2, 5, 10, 20, 50, 100, 200], series: [1, 2, 3, 4] },
            { key: 'torque', title: 'Joint torque', unit: 'N m', range: [-40, 40],
                ticks: [-40, -20, 0, 20, 40], series: [1, 2, 3, 4],
                limit: function () { return torqueLimit; } }
        ]
    });
}

function resizeCanvas() {
    const bounds = canvas.parentElement.getBoundingClientRect();
    app.resizeCanvas(Math.round(bounds.width), Math.round(bounds.height));
}

function counts() {
    return {
        bodies: Object.keys(app.systems.rigidbody.store).length,
        collisions: Object.keys(app.systems.collision.store).length,
        joints: Object.keys(app.systems.joint.store).length,
        renders: app.root.findComponents('render').length
    };
}

window.sample = {
    TIME_STEP,
    GRAVITY,
    ARM,
    JOINT_MIN,
    JOINT_MAX,
    MAX_SPEED,
    DEFAULTS,
    DEMO_STAGES,
    CHART_SECONDS,
    CHART_TICKS,
    AMMO_URLS,
    PLAYCANVAS_VERSION,
    JointControl,
    get app() { return app; },
    get device() { return device; },
    get stands() { return stands; },
    get reference() { return reference; },
    get charts() { return charts; },
    get homing() { return homing; },
    get demoStage() { return demoStage; },
    get paused() { return paused; },
    get physicsTicks() { return ticks; },
    get autoDemo() { return autoDemo; },
    get gain() { return gain; },
    get torqueLimit() { return torqueLimit; },
    get loadMass() { return loadMass; },
    get initialized() { return initialized; },
    loadSize,
    gravityTorque,
    getJointAngle,
    speed: function (stand) {
        return stand.arm.rigidbody.angularVelocity.z / DEG;
    },
    setLoad,
    setTorqueLimit,
    setGain,
    setProfile,
    resetSimulation,
    setDemo,
    setPhysicsShapes,
    setNeedles,
    setPaused,
    stepOnce,
    updateReadouts,
    counts,
    advanceFixed: function (seconds, inspect) {
        const steps = Math.round(seconds / TIME_STEP);
        for (let index = 0; index < steps; index++) {
            stepPhysics(TIME_STEP);
            if (inspect) {
                inspect(index);
            }
        }
        syncVisuals();
        updateReadouts();
    },
    advanceFrame: function (milliseconds) {
        if (!paused) {
            loop.advance(milliseconds / 1000);
        }
        syncVisuals();
        updateReadouts();
    },
    stopLoop: function () { manualMode = true; loop.stop(); },
    startLoop: function () { manualMode = false; loop.start(); }
};

async function init() {
    await loadAmmo();
    const renderer = new URLSearchParams(location.search).get('renderer') || 'auto';
    const graphics = await createApp(canvas, renderer);
    app = graphics.app;
    device = graphics.device;
    app.start();
    configurePhysics(app, TIME_STEP);
    const solverInfo = app.systems.rigidbody.dynamicsWorld.getSolverInfo();
    solverInfo.set_m_numIterations(100);
    createMaterials();
    createStage();
    charts = createCharts();
    createWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    app.on('update', function (dt) {
        if (!manualMode && !paused) {
            loop.advance(dt);
        }
        syncVisuals();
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
    initialized = true;
    document.getElementById('status').textContent =
        (device.isWebGPU ? 'WebGPU' : 'WebGL 2') + ' | PlayCanvas ' +
        PLAYCANVAS_VERSION + ' | Ammo.js | Physics: 240 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
