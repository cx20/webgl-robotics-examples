import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    DEG, FixedStepLoop, RAPIER_URL, RAPIER_VERSION, RHODONITE_VERSION,
    addVector, createApp, createFixed, createHinge, createMaterial, createMesh,
    createRigidBody, createStage, disposeEntities, jointAngle, loadRapier,
    localAxis, localPoint, normalizeVector, quaternionFromAxis,
    refreshEntities, render, rotateVector, setEntityPose
} from '../rhodonite-rapier-common.js?v=20261211a';
import { JointControl } from './joint_controller.js';
import { TimeCharts } from './time_chart.js';

const TIME_STEP = 1 / 240;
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
const MOTOR_DAMPING = 10000;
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
    { label: 'Stage 3: steps. A has no position correction and stays.',
        seconds: 6, profile: 'step', goals: [[0, 45], [3, 0]] },
    { label: 'Stage 4: the arms move to -30 deg.',
        seconds: 3, profile: 'quintic', goals: [[0, -30]] },
    { label: 'Stage 5: 3 kg load and 15 N m. Motors saturate and sag.',
        seconds: 6, profile: 'quintic', load: 3, torque: 15 },
    { label: 'Stage 6: load removed. B, C and D recover; A keeps its loss.',
        seconds: 6, profile: 'quintic', goals: [[3, 0]] },
    { label: 'Homing: every joint returns to 0 deg.',
        seconds: 3, home: true }
];
const canvas = document.getElementById('c');
const staticEntities = [];
let floorOverlay;
let app;
let stage;
let materials;
let world;
let floorBody;
let robot;
let stands = [];
let reference;
let charts;
let loop;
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
let lastFrameTime = 0;
let initialized = false;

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

function loadSize(mass) {
    return 0.11 * Math.cbrt(mass);
}

function gravityTorque(angle) {
    return (ARM.mass * ARM.length / 2 + loadMass * ARM.length) *
        GRAVITY * Math.cos(angle * DEG);
}

function quaternionAlignFromY(direction) {
    const normalized = normalizeVector(direction);
    const axis = { x: normalized.z, y: 0, z: -normalized.x };
    const length = Math.hypot(axis.x, axis.y, axis.z);
    if (length < 1e-6) {
        return quaternionFromAxis(point(1, 0, 0),
            normalized.y < 0 ? 180 : 0);
    }
    return quaternionFromAxis({
        x: axis.x / length,
        y: axis.y / length,
        z: axis.z / length
    }, Math.acos(clamp(normalized.y, -1, 1)) / DEG);
}

function createMaterials() {
    materials = {
        floor: createMaterial(app.engine, '#e2e8f0', { shadow: true }),
        post: createMaterial(app.engine, '#48576b'),
        reference: createMaterial(app.engine, '#1f2733'),
        hub: createMaterial(app.engine, '#d4dce6'),
        load: createMaterial(app.engine, '#3f4a5a'),
        shape: createMaterial(app.engine, '#ff2bd6', { wireframe: true }),
        grid: createMaterial(app.engine, '#bac7d8', { lighting: false })
    };
    for (const mode of JointControl.MODES) {
        materials[mode.key] = createMaterial(app.engine, COLORS[mode.key]);
    }
}

function createStaticScene() {
    staticEntities.push(createMesh(app.engine, {
        type: 'box', size: point(12, 0.10, 12),
        position: point(0, -0.05, 0), material: materials.floor
    }));
    // The floor is a physics shape too.
    floorOverlay = createMesh(app.engine, {
        type: 'box', size: point(12, 0.10, 12),
        position: point(0, -0.05, 0), material: materials.shape
    });
    staticEntities.push(floorOverlay);
    for (let index = -6; index <= 6; index++) {
        staticEntities.push(createMesh(app.engine, {
            type: 'box', size: point(0.008, 0.004, 12),
            position: point(index, 0.002, 0), material: materials.grid
        }));
        staticEntities.push(createMesh(app.engine, {
            type: 'box', size: point(12, 0.004, 0.008),
            position: point(0, 0.002, index), material: materials.grid
        }));
    }
}

function createBody(options) {
    const physical = createRigidBody(world, options);
    const mesh = createMesh(app.engine, {
        type: options.type,
        size: options.size,
        radius: options.radius,
        height: options.height,
        position: options.position,
        rotation: options.rotation,
        material: options.material
    });
    setEntityPose(mesh, physical.body);
    return { ...physical, mesh, options };
}

function createOverlay(source, type, scale) {
    return {
        source,
        entity: createMesh(app.engine, {
            type,
            size: type === 'box' ? scale : undefined,
            radius: type === 'cylinder' ? scale.x * 0.5 : undefined,
            height: type === 'cylinder' ? scale.y : undefined,
            material: materials.shape
        })
    };
}

function syncEntity(entity, position, rotation) {
    entity.position = Rn.Vector3.fromCopy3(position.x, position.y, position.z);
    entity.rotation = Rn.Quaternion.fromCopy4(
        rotation.x, rotation.y, rotation.z, rotation.w);
}

function setEntityVisible(entity, visible) {
    entity.getSceneGraph().isVisible = visible;
}

function setBodyMass(record, mass) {
    record.collider.setMass(mass);
    record.body.recomputeMassPropertiesFromColliders();
}

function createStand(mode, x, visualEntities) {
    const pivot = point(x, PIVOT_HEIGHT, 0);
    const identity = { x: 0, y: 0, z: 0, w: 1 };
    const postHeight = PIVOT_HEIGHT + 0.12;
    const post = createBody({
        name: 'post-' + mode.key,
        type: 'box', size: point(0.14, postHeight, 0.14),
        position: point(x, postHeight / 2, -0.13),
        rotation: identity, mass: 0, material: materials.post,
        friction: 0.6, group: 1, mask: 0xffff
    });
    const arm = createBody({
        name: 'arm-' + mode.key,
        type: 'box', size: point(ARM.length, ARM.height, ARM.depth),
        position: point(x + ARM.length / 2, PIVOT_HEIGHT, 0),
        rotation: identity, mass: ARM.mass, material: materials[mode.key],
        friction: 0.6, linearDamping: JOINT_DAMPING,
        angularDamping: JOINT_DAMPING, group: 2, mask: 1
    });
    const load = createBody({
        name: 'load-' + mode.key,
        type: 'box', size: point(0.001, 0.001, 0.001),
        position: point(x + ARM.length, PIVOT_HEIGHT, 0),
        rotation: identity, mass: 0.001, material: materials.load,
        friction: 0.6, linearDamping: 0.05, angularDamping: 0.1,
        group: 2, mask: 1
    });
    const hinge = createHinge(world, {
        bodyA: post.body,
        bodyB: arm.body,
        position: pivot,
        axis: point(0, 0, 1),
        limitMin: JOINT_MIN,
        limitMax: JOINT_MAX
    });
    const fixed = createFixed(world, {
        bodyA: arm.body,
        bodyB: load.body,
        position: point(x + ARM.length, PIVOT_HEIGHT, 0)
    });
    visualEntities.push(post.mesh, arm.mesh, load.mesh);
    const foot = createMesh(app.engine, {
        type: 'box', size: point(0.5, 0.04, 0.44),
        position: point(x, 0.02, -0.13), material: materials.post
    });
    const plate = createMesh(app.engine, {
        type: 'box', size: point(0.12, 0.18, 0.04),
        position: point(x, 0.13, 0.17), material: materials[mode.key]
    });
    const hub = createMesh(app.engine, {
        type: 'cylinder', radius: 0.085, height: 0.13,
        position: pivot, material: materials.hub,
        rotation: quaternionFromAxis(point(1, 0, 0), 90)
    });
    const needle = createMesh(app.engine, {
        type: 'box', size: point(ARM.length + 0.12, 0.016, 0.006),
        material: materials.reference
    });
    const axis = createMesh(app.engine, {
        type: 'cylinder', radius: 0.006, height: 0.36,
        position: pivot, material: materials[mode.key],
        rotation: quaternionFromAxis(point(1, 0, 0), 90)
    });
    visualEntities.push(foot, plate, hub, needle, axis);
    const overlays = [
        createOverlay(post, 'box', point(0.14, postHeight, 0.14)),
        createOverlay(arm, 'box', point(ARM.length, ARM.height, ARM.depth)),
        createOverlay(load, 'box', point(0.001, 0.001, 0.001))
    ];
    overlays.forEach(function (overlay) {
        visualEntities.push(overlay.entity);
    });
    const stand = {
        mode, post, arm, load, hinge: hinge.joint, fixed, pivot,
        parent: post, child: arm,
        localAxis: localAxis(post.body, point(0, 0, 1)),
        anchorA: localPoint(arm.body, pivot),
        anchorB: localPoint(post.body, pivot),
        needle, axis, overlays,
        angle: 0, error: 0, torque: 0, previousSpeed: 0
    };
    applyLoad(stand);
    return stand;
}

function createPhysicsWorld() {
    world = new RAPIER.World({ x: 0, y: -GRAVITY, z: 0 });
    world.timestep = TIME_STEP;
    world.integrationParameters.numSolverIterations = 24;
    world.integrationParameters.numInternalPgsIterations = 2;
    floorBody = createRigidBody(world, {
        type: 'box', size: point(12, 0.10, 12),
        position: point(0, -0.05, 0),
        rotation: { x: 0, y: 0, z: 0, w: 1 },
        mass: 0, friction: 0.8, group: 1, mask: 0xffff
    });
    const visualEntities = [];
    reference = new JointControl.Reference(0, JOINT_MIN, JOINT_MAX);
    reference.setProfile(selectedProfile);
    stands = JointControl.MODES.map(function (mode, index) {
        const x = (index - (JointControl.MODES.length - 1) / 2) *
            STAND_SPACING;
        return createStand(mode, x, visualEntities);
    });
    robot = { visualEntities, stands };
    ticks = 0;
    refreshEntities(app, staticEntities.concat(visualEntities));
    syncVisuals();
}

function getJointAngle(stand) {
    return jointAngle(stand);
}

function applyLoad(stand) {
    const active = loadMass > 0;
    const mass = active ? loadMass : 0.001;
    setBodyMass(stand.load, mass);
    stand.load.body.setGravityScale(active ? 1 : 0);
    setEntityVisible(stand.load.mesh, active);
    const size = active ? loadSize(loadMass) : 0.001;
    const factor = size / 0.001;
    stand.load.mesh.scale = Rn.Vector3.fromCopy3(factor, factor, factor);
    stand.overlays[2].entity.scale =
        Rn.Vector3.fromCopy3(factor, factor, factor);
    setEntityVisible(stand.overlays[2].entity,
        active && document.getElementById('shapes').checked);
}

function setLoad(value) {
    loadMass = clamp(Number(value), 0, 3);
    stands.forEach(applyLoad);
}

function setTorqueLimit(value) {
    torqueLimit = clamp(Number(value), 0, 40);
    stands.forEach(function (stand) {
        stand.hinge.setMotorMaxForce(torqueLimit);
    });
}

function setGain(value) {
    gain = clamp(Number(value), 1, 30);
}

function setProfile(value) {
    selectedProfile = value;
    if (!homing) reference.setProfile(value);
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
    for (const stand of stands) {
        let speed;
        if (stand.mode.key === 'native') {
            speed = clamp(
                reference.rate +
                    gain * 5 * (reference.angle - getJointAngle(stand)),
                -SERVO_MAX_SPEED, SERVO_MAX_SPEED);
        } else {
            speed = JointControl.command(
                homing ? 'feedforward' : stand.mode.key,
                reference, getJointAngle(stand), gain, MAX_SPEED);
        }
        stand.hinge.configureMotorVelocity(speed * DEG, MOTOR_DAMPING);
        stand.hinge.setMotorMaxForce(torqueLimit);
    }
}

function measuredTorque(stand) {
    const angularSpeed = stand.arm.body.angvel().z;
    const acceleration =
        (angularSpeed - stand.previousSpeed) / TIME_STEP;
    stand.previousSpeed = angularSpeed;
    const size = loadSize(loadMass);
    const inertia =
        ARM.mass * (ARM.length * ARM.length + ARM.height * ARM.height) / 12 +
        ARM.mass * ARM.length * ARM.length / 4 +
        loadMass * (ARM.length * ARM.length + size * size / 6);
    return clamp(gravityTorque(stand.angle) +
        inertia * acceleration, -torqueLimit, torqueLimit);
}

function measure() {
    for (const stand of stands) {
        stand.angle = getJointAngle(stand);
        stand.error = reference.angle - stand.angle;
        stand.torque = measuredTorque(stand);
    }
    if (ticks % CHART_TICKS === 0) {
        charts.push({
            time: ticks * TIME_STEP,
            angle: [reference.angle].concat(
                stands.map(function (stand) { return stand.angle; })),
            error: [0].concat(
                stands.map(function (stand) { return stand.error; })),
            torque: [0].concat(
                stands.map(function (stand) { return stand.torque; }))
        });
    }
}

function stepPhysics(dt) {
    control(dt);
    world.step();
    ticks++;
    measure();
}

function syncVisuals() {
    if (!robot) return;
    for (const stand of stands) {
        setEntityPose(stand.post.mesh, stand.post.body);
        setEntityPose(stand.arm.mesh, stand.arm.body);
        setEntityPose(stand.load.mesh, stand.load.body);
        for (const overlay of stand.overlays) {
            setEntityPose(overlay.entity, overlay.source.body);
        }
        syncEntity(stand.needle,
            addVector(stand.pivot,
                rotateVector(point((ARM.length + 0.12) / 2, 0, ARM.depth / 2 + 0.01),
                    quaternionFromAxis(point(0, 0, 1), reference.angle))),
            quaternionFromAxis(point(0, 0, 1), reference.angle));
    }
}

function setDemo(enabled) {
    if (enabled && !autoDemo) {
        enterDemoStage(needsHoming() ?
            DEMO_STAGES.length - 1 : 0);
    }
    if (!enabled && homing) finishHoming();
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    ['profile', 'target', 'torque', 'load', 'home'].forEach(
        function (id) { document.getElementById(id).disabled = enabled; });
    syncSliders();
}

function setPaused(value) {
    paused = value;
    document.getElementById('pause').textContent =
        paused ? 'Resume' : 'Pause';
}

function stepOnce() {
    if (!paused) setPaused(true);
    stepPhysics(TIME_STEP);
    syncVisuals();
    updateReadouts();
}

function setPhysicsShapes(visible) {
    stands.forEach(function (stand) {
        setEntityVisible(stand.overlays[0].entity, visible);
        setEntityVisible(stand.overlays[1].entity, visible);
        setEntityVisible(stand.overlays[2].entity,
            visible && loadMass > 0);
    });
    floorOverlay.getSceneGraph().isVisible = visible;
    document.getElementById('shapes').checked = visible;
}

function setNeedles(visible) {
    stands.forEach(function (stand) {
        setEntityVisible(stand.needle, visible);
    });
}

function setAxes(visible) {
    stands.forEach(function (stand) {
        setEntityVisible(stand.axis, visible);
    });
    document.getElementById('axes').checked = visible;
}

function syncSliders() {
    document.getElementById('profile').value =
        homing ? 'quintic' : selectedProfile;
    document.getElementById('target').value = reference.goal;
    document.getElementById('target-value').textContent =
        reference.goal.toFixed(0) + ' deg';
    document.getElementById('gain').value = gain;
    document.getElementById('gain-value').textContent =
        gain.toFixed(0) + ' /s';
    document.getElementById('torque').value = torqueLimit;
    document.getElementById('torque-value').textContent =
        torqueLimit.toFixed(0) + ' N m';
    document.getElementById('load').value = loadMass;
    document.getElementById('load-value').textContent =
        loadMass.toFixed(1) + ' kg';
}

function updateReadouts() {
    for (const stand of stands) {
        if (!Number.isFinite(stand.angle)) {
            reportError(new Error(
                'Non-finite physics state. Reload the page to restart.'));
            return;
        }
        document.getElementById(stand.mode.key + '-angle').textContent =
            stand.angle.toFixed(1);
        document.getElementById(stand.mode.key + '-error').textContent =
            stand.error.toFixed(1);
        document.getElementById(stand.mode.key + '-torque').textContent =
            stand.torque.toFixed(1);
    }
    document.getElementById('reference-angle').textContent =
        reference.angle.toFixed(1);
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
        (ticks * TIME_STEP).toFixed(2) + ' s' +
        (paused ? ' (paused)' : '');
    if (autoDemo || homing) syncSliders();
    charts.draw();
}

function resetSimulation() {
    app.renderPass.clearEntities();
    disposeEntities(app.engine, robot?.visualEntities || []);
    world?.free();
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
    createPhysicsWorld();
    syncControls();
    stage.resetCamera();
}

function syncControls() {
    world.gravity = { x: 0, y: -GRAVITY, z: 0 };
    document.getElementById('gravity').checked = true;
    document.getElementById('needles').checked = true;
    document.getElementById('axes').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    setNeedles(true);
    setAxes(true);
    setDemo(true);
    setPhysicsShapes(true);
    updateReadouts();
}

function setupControls() {
    const table = document.getElementById('readout');
    [{ key: 'reference', name: 'Reference' }].concat(
        JointControl.MODES.map(function (mode) {
            return { key: mode.key, name: mode.label + ' ' + mode.name };
        })).forEach(function (row) {
        const line = table.insertRow();
        const name = line.insertCell();
        const stroke = document.createElement('i');
        stroke.style.background = COLORS[row.key];
        name.append(stroke, document.createTextNode(row.name));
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
    document.getElementById('target').addEventListener(
        'input', function (event) {
            reference.setGoal(Number(event.target.value));
            syncSliders();
        });
    document.getElementById('gain').addEventListener(
        'input', function (event) {
            setGain(event.target.value);
            syncSliders();
        });
    document.getElementById('torque').addEventListener(
        'input', function (event) {
            setTorqueLimit(event.target.value);
            syncSliders();
        });
    document.getElementById('load').addEventListener(
        'input', function (event) {
            setLoad(event.target.value);
            syncSliders();
        });
    document.getElementById('gravity').addEventListener(
        'change', function (event) {
            world.gravity = {
                x: 0, y: event.target.checked ? -GRAVITY : 0, z: 0
            };
        });
    document.getElementById('demo').addEventListener(
        'change', function (event) { setDemo(event.target.checked); });
    document.getElementById('needles').addEventListener(
        'change', function (event) { setNeedles(event.target.checked); });
    document.getElementById('axes').addEventListener(
        'change', function (event) { setAxes(event.target.checked); });
    document.getElementById('shapes').addEventListener(
        'change', function (event) {
            setPhysicsShapes(event.target.checked);
        });
    document.getElementById('home').addEventListener('click', startHoming);
    document.getElementById('pause').addEventListener('click', function () {
        setPaused(!paused);
    });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener(
        'click', resetSimulation);
    syncControls();
}

function createCharts() {
    const series = [
        { label: 'Ref', name: 'Reference', color: COLORS.reference }
    ].concat(JointControl.MODES.map(function (mode) {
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
            { key: 'angle', title: 'Angle', unit: 'deg',
                range: [-110, 110], ticks: [-90, 0, 90],
                series: [0, 1, 2, 3, 4] },
            { key: 'error', title: 'Tracking error', unit: 'deg',
                scales: [2, 5, 10, 20, 50, 100, 200],
                series: [1, 2, 3, 4] },
            { key: 'torque', title: 'Joint torque', unit: 'N m',
                range: [-40, 40], ticks: [-40, -20, 0, 20, 40],
                series: [1, 2, 3, 4],
                limit: function () { return torqueLimit; } }
        ]
    });
}

function counts() {
    return {
        bodies: world.bodies.len(),
        colliders: world.colliders.len(),
        impulseJoints: world.impulseJoints.len(),
        renderEntities: staticEntities.length + robot.visualEntities.length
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
    RHODONITE_VERSION,
    RAPIER_VERSION,
    RAPIER_URL,
    Rn,
    JointControl,
    get app() { return app; },
    get stage() { return stage; },
    get world() { return world; },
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
    get renderer() { return app.renderer; },
    loadSize,
    gravityTorque,
    getJointAngle,
    speed(stand) { return stand.arm.body.angvel().z / DEG; },
    setLoad,
    setTorqueLimit,
    setGain,
    setProfile,
    resetSimulation,
    setDemo,
    setPhysicsShapes,
    setNeedles,
    setAxes,
    setPaused,
    stepOnce,
    updateReadouts,
    counts,
    advanceFixed(seconds, inspect) {
        for (let index = 0;
            index < Math.round(seconds / TIME_STEP); index++) {
            stepPhysics(TIME_STEP);
            if (inspect) inspect(index);
        }
        syncVisuals();
        updateReadouts();
    },
    advanceFrame(milliseconds) {
        if (!paused) {
            const wasRunning = loop.running;
            loop.start();
            loop.advance(milliseconds / 1000);
            if (!wasRunning) loop.stop();
        }
        syncVisuals();
        updateReadouts();
    },
    stopLoop() { manualMode = true; loop.stop(); },
    startLoop() { manualMode = false; loop.start(); }
};

async function init() {
    await loadRapier();
    const renderer = new URLSearchParams(location.search).get('renderer') ||
        'auto';
    app = await createApp(canvas, renderer);
    stage = createStage(app, canvas, {
        alpha: -Math.PI / 2, beta: 1.42, radius: 6, target: [0.38, 1, 0], horizontalFov: 1
    });
    createMaterials();
    createStaticScene();
    charts = createCharts();
    createPhysicsWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    setupControls();
    initialized = true;
    app.engine.startRenderLoop(function (time) {
        if (lastFrameTime === 0) lastFrameTime = time;
        const delta = Math.min((time - lastFrameTime) / 1000, 0.1);
        lastFrameTime = time;
        if (!manualMode && !paused) loop.advance(delta);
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
