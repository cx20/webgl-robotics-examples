import { THREE, TIME_STEP, DEG, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage,
    ShapeViewer, material, syncObject, disposeObject, objectCount } from '../physx-common.js';

const GRAVITY = 9.81;
// One test stand per control mode, side by side along X.
const STAND_SPACING = 1.3;
const PIVOT_HEIGHT = 1.35;
// The arm is a uniform bar that turns about one end. The joint angle is
// zero when the arm is horizontal, where gravity loads the motor most.
const ARM = { length: 0.8, height: 0.10, depth: 0.08, mass: 1 };
const JOINT_MIN = -100;
const JOINT_MAX = 100;
// Highest motor speed command (deg/s). It is above the speed limit of the
// reference, so a joint that has fallen behind can catch up.
const MAX_SPEED = 120;
const DEFAULTS = { gain: 6, torque: 30, load: 0, profile: 'sine' };
// Viscous friction of the joint (1/s): equal linear and angular damping of
// the arm, as in the Babylon.js sample. Without it a saturated motor pushes
// with a constant torque and the arm swings for long.
const JOINT_DAMPING = 1;
// D: the position drive of PhysX, a stiff spring towards the reference angle
// within the torque limit. At 3 kg and 45 deg it holds within 0.01 deg.
const NATIVE_STIFFNESS = 2e5;
const NATIVE_DAMPING = 2e3;
// Chart colors of the reference and of the four control modes. The arms
// use the same colors.
const COLORS = {
    reference: '#666666',
    velocity: '#257de0',
    position: '#f47230',
    feedforward: '#00b894',
    native: '#f2a600'
};
const CHART_SECONDS = 8;
// A chart sample is recorded on every fourth physics tick (60 Hz).
const CHART_TICKS = 4;
// A manual homing move gives up after this time, for example when the
// torque limit is too low to lift the arm.
const HOMING_SECONDS = 6;
// Auto Demo: each stage sets the reference profile, the tip load (kg) and
// the torque limit (N m), and issues goals (deg) at the listed times (s).
const DEMO_STAGES = [
    { label: 'Stage 1: sine reference. B lags by speed / gain.',
        seconds: 10, profile: 'sine', goals: [[0, 0]] },
    { label: 'Stage 2: smooth moves. B arrives late.',
        seconds: 9, profile: 'quintic', goals: [[0, 60], [3, -30], [6, 0]] },
    { label: 'Stage 3: steps. A has no speed to follow and stays. D ignores the speed limit.',
        seconds: 6, profile: 'step', goals: [[0, 45], [3, 0]] },
    { label: 'Stage 4: the arms move to -30 deg.',
        seconds: 3, profile: 'quintic', goals: [[0, -30]] },
    { label: 'Stage 5: 3 kg load and a 15 N m limit. The motors saturate and the arms sag.',
        seconds: 6, profile: 'quintic', load: 3, torque: 15 },
    { label: 'Stage 6: load removed. B, C and D return, A keeps the angle it lost.',
        seconds: 6, profile: 'quintic', goals: [[3, 0]] },
    { label: 'Homing: every joint returns to 0 deg under position control.',
        seconds: 3, home: true }
];
// The joint axis. Z keeps its sense under the mirror of the scene, so a
// positive angle lifts the arm as in the Babylon.js sample.
const AXIS = new THREE.Vector3(0, 0, 1);

const canvas = document.getElementById('c');
let stage;
let world;
let stands;
let bodies;
let group;
let viewer;
let reference;
let charts;
let autoDemo = false;
let paused = false;
// While homing, every joint uses position control with feed-forward.
let homing = false;
let homingTicks = 0;
let demoStage = 0;
let demoTicks = 0;
let demoGoal = 0;
let selectedProfile = DEFAULTS.profile;
let gain = DEFAULTS.gain;
let torqueLimit = DEFAULTS.torque;
let loadMass = DEFAULTS.load;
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

// Edge length of the cube that shows the tip load.
function loadSize(mass) {
    return 0.11 * Math.cbrt(mass);
}

// Torque that holds the arm and its tip load against gravity at an angle.
function gravityTorque(angle) {
    return (ARM.mass * ARM.length / 2 + loadMass * ARM.length) * GRAVITY * Math.cos(angle * DEG);
}

// A small sign in front of a stand that names its control mode.
function createSign(mode, x) {
    const canvasElement = document.createElement('canvas');
    canvasElement.width = 640;
    canvasElement.height = 112;
    const context = canvasElement.getContext('2d');
    context.fillStyle = '#ffffff';
    context.fillRect(0, 0, 640, 112);
    context.fillStyle = COLORS[mode.key];
    context.fillRect(0, 0, 20, 112);
    context.fillStyle = '#191919';
    context.font = 'bold 52px system-ui, sans-serif';
    context.textBaseline = 'middle';
    context.fillText(mode.label, 44, 58);
    context.font = '40px system-ui, sans-serif';
    context.fillText(mode.name, 104, 58);
    const texture = new THREE.CanvasTexture(canvasElement);
    texture.colorSpace = THREE.SRGBColorSpace;
    const sign = new THREE.Mesh(new THREE.PlaneGeometry(1.2, 0.21), new THREE.MeshBasicMaterial({ map: texture }));
    sign.position.set(x + 0.36, 0.13, 0.42);
    sign.rotation.x = -0.45;
    group.add(sign);
}

function box(sizeX, sizeY, sizeZ, color) {
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(sizeX, sizeY, sizeZ), material(color));
    // The stands cast shadows on the floor but do not receive any, so the
    // arms keep the colors of their chart lines.
    mesh.castShadow = true;
    group.add(mesh);
    return mesh;
}

function createStand(mode, x) {
    const pivot = new THREE.Vector3(x, PIVOT_HEIGHT, 0);
    const identity = new THREE.Quaternion();
    const articulation = new Articulation(world);
    // The post stands behind the arm, so the arm can swing past it.
    const postHeight = PIVOT_HEIGHT + 0.12;
    const postCenter = new THREE.Vector3(x, postHeight / 2, -0.13);
    const post = articulation.addLink('post-' + mode.key, null, postCenter, identity, 10,
        [{ type: 'box', size: [0.14, postHeight, 0.14] }]);
    const postMesh = box(0.14, postHeight, 0.14, '#48576b');
    const foot = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.04, 0.44), postMesh.material);
    foot.position.y = 0.02 - postHeight / 2;
    foot.castShadow = true;
    postMesh.add(foot);
    const arm = articulation.addLink('arm-' + mode.key, post, pivot.clone().add(new THREE.Vector3(ARM.length / 2, 0, 0)),
        identity, ARM.mass, [{ type: 'box', size: [ARM.length, ARM.height, ARM.depth] }], [JOINT_DAMPING, JOINT_DAMPING]);
    const armMesh = box(ARM.length, ARM.height, ARM.depth, COLORS[mode.key]);
    const hub = new THREE.Mesh(new THREE.CylinderGeometry(0.085, 0.085, 0.13, 32), material('#d4dce6'));
    hub.position.x = -ARM.length / 2;
    hub.rotation.x = Math.PI / 2;
    hub.castShadow = true;
    armMesh.add(hub);
    // The tip load is part of the arm body: it changes the mass, the centre
    // of mass and the inertia of the arm, and has no collision shape.
    const load = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), material('#3f4a5a'));
    load.position.x = ARM.length / 2;
    load.castShadow = true;
    armMesh.add(load);
    // The needle shows the reference angle in front of the arm.
    const needle = new THREE.Group();
    needle.position.copy(pivot);
    const pointer = new THREE.Mesh(new THREE.BoxGeometry(ARM.length + 0.12, 0.016, 0.006), material('#1f2733'));
    pointer.position.set((ARM.length + 0.12) / 2, 0, ARM.depth / 2 + 0.01);
    needle.add(pointer);
    group.add(needle);
    const record = articulation.revolute(arm, pivot, AXIS, { min: JOINT_MIN, max: JOINT_MAX, torque: torqueLimit }, 0);
    if (mode.key === 'native') {
        Articulation.setPositionDrive(record, NATIVE_STIFFNESS, NATIVE_DAMPING);
    }
    articulation.finish();
    createSign(mode, x);
    bodies.push(post, arm);
    return { mode: mode, articulation: articulation, record: record, post: post, arm: arm,
        postMesh: postMesh, armMesh: armMesh, load: load, needle: needle, angle: 0, error: 0, torque: 0 };
}

// Moments of inertia (kg m^2) of the arm bar with a cube of `loadMass` at its
// tip, about their common centre of mass, and the place of that centre along
// the bar.
function armInertia() {
    const mass = ARM.mass + loadMass;
    const centre = loadMass * (ARM.length / 2) / mass;
    const tip = ARM.length / 2 - centre;
    const size = loadSize(loadMass);
    const cube = loadMass * size * size / 6;
    const across = ARM.mass * centre * centre + loadMass * tip * tip + cube;
    return { mass: mass, centre: centre, moments: [
        ARM.mass * (ARM.height * ARM.height + ARM.depth * ARM.depth) / 12 + cube,
        ARM.mass * (ARM.length * ARM.length + ARM.depth * ARM.depth) / 12 + across,
        ARM.mass * (ARM.length * ARM.length + ARM.height * ARM.height) / 12 + across] };
}

// Mass properties of the arm with its tip load. PhysX takes the moments of
// inertia in kg m^2.
function applyLoad(stand) {
    const PhysX = world.PhysX;
    const body = armInertia();
    const link = stand.arm.actor;
    link.setMass(body.mass);
    const centre = new PhysX.PxVec3(body.centre, 0, 0);
    const turn = new PhysX.PxQuat(0, 0, 0, 1);
    const pose = new PhysX.PxTransform(centre, turn);
    link.setCMassLocalPose(pose);
    const moments = new PhysX.PxVec3(body.moments[0], body.moments[1], body.moments[2]);
    link.setMassSpaceInertiaTensor(moments);
    [centre, turn, pose, moments].forEach(function (value) { PhysX.destroy(value); });
    stand.load.visible = loadMass > 0;
    stand.load.scale.setScalar(Math.max(loadSize(loadMass), 0.001));
}

function createWorld() {
    world = new PhysicsWorld(-GRAVITY);
    group = new THREE.Group();
    stage.scene.add(group);
    bodies = [world.addStatic('floor', new THREE.Vector3(0, -0.05, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [12, 0.10, 12], friction: 0.8 }])];
    reference = new JointControl.Reference(0, JOINT_MIN, JOINT_MAX);
    reference.setProfile(selectedProfile);
    stands = JointControl.MODES.map(function (mode, index) {
        const stand = createStand(mode, (index - (JointControl.MODES.length - 1) / 2) * STAND_SPACING);
        applyLoad(stand);
        return stand;
    });
    viewer = new ShapeViewer(stage.scene);
    world.before.push(control);
    world.after.push(measure);
}

function getJointAngle(stand) {
    return Articulation.angle(stand.record);
}

function setLoad(mass) {
    loadMass = clamp(Number(mass), 0, 3);
    stands.forEach(applyLoad);
}

function setTorqueLimit(torque) {
    torqueLimit = clamp(Number(torque), 0, 40);
    for (const stand of stands) {
        Articulation.setTorque(stand.record, torqueLimit);
    }
}

function setGain(value) {
    gain = clamp(Number(value), 1, 30);
}

function setProfile(profile) {
    selectedProfile = profile;
    if (!homing) {
        reference.setProfile(profile);
    }
}

// Brings every joint back to 0 deg. Joint A cannot do that on its own,
// because velocity control does not know its angle.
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
    setLoad(entry.load || DEFAULTS.load);
    setTorqueLimit(entry.torque || DEFAULTS.torque);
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
    while (demoGoal < goals.length && demoTicks >= Math.round(goals[demoGoal][0] / TIME_STEP)) {
        reference.setGoal(goals[demoGoal][1]);
        demoGoal++;
    }
    demoTicks++;
}

// Runs before every physics step: advance the reference and command the drives.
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
        if (stand.mode.key === 'native') {
            // The position drive of the engine takes the reference angle itself.
            Articulation.setTarget(stand.record, reference.angle * DEG);
            continue;
        }
        const mode = homing ? 'feedforward' : stand.mode.key;
        const speed = JointControl.command(mode, reference, getJointAngle(stand), gain, MAX_SPEED);
        Articulation.setVelocity(stand.record, speed * DEG);
    }
}

// Runs after every physics step: measure the joints and record the charts.
function measure() {
    const turn = new THREE.Quaternion().setFromAxisAngle(AXIS, reference.angle * DEG);
    for (const stand of stands) {
        stand.angle = getJointAngle(stand);
        stand.error = reference.angle - stand.angle;
        stand.torque = stand.articulation.jointTorques()[0];
        stand.needle.quaternion.copy(turn);
    }
    if (world.ticks % CHART_TICKS === 0) {
        charts.push({
            time: world.ticks * TIME_STEP,
            angle: [reference.angle].concat(stands.map(function (stand) { return stand.angle; })),
            error: [0].concat(stands.map(function (stand) { return stand.error; })),
            torque: [0].concat(stands.map(function (stand) { return stand.torque; }))
        });
    }
}

function updateReadouts() {
    for (const stand of stands) {
        if (!Number.isFinite(stand.angle)) {
            reportError(new Error('Non-finite physics state. Reload the page to restart.'));
            return;
        }
        const key = stand.mode.key;
        document.getElementById(key + '-angle').textContent = stand.angle.toFixed(1);
        document.getElementById(key + '-error').textContent = stand.error.toFixed(1);
        document.getElementById(key + '-torque').textContent = stand.torque.toFixed(1);
    }
    document.getElementById('reference-angle').textContent = reference.angle.toFixed(1);
    document.getElementById('reference-speed').textContent = reference.rate.toFixed(1) + ' deg/s';
    document.getElementById('predicted-lag').textContent = Math.abs(reference.rate / gain).toFixed(1) + ' deg';
    document.getElementById('gravity-torque').textContent = gravityTorque(0).toFixed(1) + ' N m';
    document.getElementById('demo-stage').textContent = autoDemo ? DEMO_STAGES[demoStage].label
        : homing ? 'Manual: homing' : 'Manual';
    document.getElementById('time').textContent = (world.ticks * TIME_STEP).toFixed(2) + ' s' +
        (paused ? ' (paused)' : '');
    if (autoDemo || homing) {
        syncSliders();
    }
    charts.draw();
}

// Shows the values that the demo or a homing move has set.
function syncSliders() {
    document.getElementById('profile').value = homing ? 'quintic' : selectedProfile;
    document.getElementById('target').value = reference.goal;
    document.getElementById('target-value').textContent = reference.goal.toFixed(0) + ' deg';
    document.getElementById('gain').value = gain;
    document.getElementById('gain-value').textContent = gain.toFixed(0) + ' /s';
    document.getElementById('torque').value = torqueLimit;
    document.getElementById('torque-value').textContent = torqueLimit.toFixed(0) + ' N m';
    document.getElementById('load').value = loadMass;
    document.getElementById('load-value').textContent = loadMass.toFixed(1) + ' kg';
}

function draw() {
    for (const stand of stands) {
        syncObject(stand.post.actor, stand.postMesh);
        syncObject(stand.arm.actor, stand.armMesh);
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

function setDemo(enabled) {
    if (enabled && !autoDemo) {
        // Joint A may have lost its angle, so the demo homes the joints first.
        enterDemoStage(needsHoming() ? DEMO_STAGES.length - 1 : 0);
    }
    if (!enabled && homing) {
        finishHoming();
    }
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    for (const id of ['profile', 'target', 'torque', 'load', 'home']) {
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
    for (const body of bodies) {
        if (visible) {
            viewer.show(body);
        } else {
            viewer.hide(body);
        }
    }
}

function setNeedles(visible) {
    for (const stand of stands) {
        stand.needle.visible = visible;
    }
}

function resetSimulation() {
    viewer.dispose();
    stage.scene.remove(group);
    group.traverse(function (child) {
        if (child.material && child.material.map) {
            child.material.map.dispose();
        }
    });
    disposeObject(group);
    world.release();
    autoDemo = false;
    paused = false;
    homing = false;
    selectedProfile = DEFAULTS.profile;
    gain = DEFAULTS.gain;
    torqueLimit = DEFAULTS.torque;
    loadMass = DEFAULTS.load;
    charts.clear();
    createWorld();
    syncControls();
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    document.getElementById('needles').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    setDemo(true);
    setPhysicsShapes(true);
    draw();
}

function setupControls() {
    const table = document.getElementById('readout');
    const rows = [{ key: 'reference', name: 'Reference' }].concat(JointControl.MODES.map(function (mode) {
        return { key: mode.key, name: mode.label + ' ' + mode.name };
    }));
    for (const row of rows) {
        const line = table.insertRow();
        const name = line.insertCell();
        const stroke = document.createElement('i');
        stroke.style.background = COLORS[row.key];
        const text = document.createElement('span');
        text.textContent = row.name;
        name.append(stroke, text);
        for (const column of ['angle', 'error', 'torque']) {
            const cell = line.insertCell();
            if (row.key !== 'reference' || column === 'angle') {
                const output = document.createElement('output');
                output.id = row.key + '-' + column;
                cell.appendChild(output);
            }
        }
    }
    const profile = document.getElementById('profile');
    for (const entry of JointControl.PROFILES) {
        profile.add(new Option(entry.name, entry.key));
    }
    profile.addEventListener('change', function (event) { setProfile(event.target.value); });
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
        world.setGravity(event.target.checked ? -GRAVITY : 0);
    });
    document.getElementById('demo').addEventListener('change', function (event) { setDemo(event.target.checked); });
    document.getElementById('needles').addEventListener('change', function (event) { setNeedles(event.target.checked); });
    document.getElementById('shapes').addEventListener('change', function (event) { setPhysicsShapes(event.target.checked); });
    document.getElementById('home').addEventListener('click', startHoming);
    document.getElementById('pause').addEventListener('click', function () { setPaused(!paused); });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', resetSimulation);
    syncControls();
}

function createCharts() {
    const series = [{ label: 'Ref', name: 'Reference', color: COLORS.reference }].concat(
        JointControl.MODES.map(function (mode) {
            return { label: mode.label, name: mode.label + ' ' + mode.name, color: COLORS[mode.key] };
        }));
    return TimeCharts.create(document.getElementById('charts'), {
        seconds: CHART_SECONDS,
        series: series,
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

// The state and functions that tests/threejs-physx/joint_motor_control.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    GRAVITY: GRAVITY,
    ARM: ARM,
    JOINT_MIN: JOINT_MIN,
    JOINT_MAX: JOINT_MAX,
    MAX_SPEED: MAX_SPEED,
    JOINT_DAMPING: JOINT_DAMPING,
    DEFAULTS: DEFAULTS,
    DEMO_STAGES: DEMO_STAGES,
    CHART_SECONDS: CHART_SECONDS,
    CHART_TICKS: CHART_TICKS,
    Articulation: Articulation,
    get world() { return world; },
    get stands() { return stands; },
    get reference() { return reference; },
    get charts() { return charts; },
    get homing() { return homing; },
    get demoStage() { return demoStage; },
    get paused() { return paused; },
    get physicsTicks() { return world.ticks; },
    get autoDemo() { return autoDemo; },
    get gain() { return gain; },
    get torqueLimit() { return torqueLimit; },
    get loadMass() { return loadMass; },
    loadSize: loadSize,
    gravityTorque: gravityTorque,
    // Angular speed (deg/s) of an arm about the joint axis.
    speed: function (stand) { return stand.arm.actor.getAngularVelocity().z / DEG; },
    resetSimulation: resetSimulation,
    setDemo: setDemo,
    setPhysicsShapes: setPhysicsShapes,
    updateReadouts: updateReadouts,
    startLoop: startLoop,
    stopLoop: stopLoop,
    advanceFrame: function (milliseconds) { world.advance(milliseconds); },
    draw: draw,
    get stage() { return stage; },
    counts: function () {
        return { shapes: shapeCount(), bodies: bodies.length, objects: objectCount(stage.scene),
            wireframes: viewer.entries.size };
    }
};

async function init() {
    // The camera looks along -Z, so +X is to the right and the arms turn in
    // the plane of the screen. The row of stands is wide: the field of view is
    // set so that the row fits on a wide canvas, as in the Babylon.js sample.
    stage = createStage(canvas, { alpha: -Math.PI / 2, beta: 1.42, radius: 6.0,
        target: new THREE.Vector3(0.38, 1.0, 0), horizontalFov: 1.0 });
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
