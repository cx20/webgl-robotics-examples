const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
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
// Viscous friction of the joint (1/s): it takes a torque of this factor times
// the arm inertia about the joint times the joint speed. Without it a
// saturated motor pushes with a constant torque and the arm swings for long.
const JOINT_DAMPING = 1;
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
let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let stands;
let aggregates;
let constraints;
let reference;
let physicsViewer;
let charts;
let physicsTicks = 0;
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
    result.specularColor.set(0.2, 0.2, 0.2);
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

// Edge length of the cube that shows the tip load.
function loadSize(mass) {
    return 0.11 * Math.cbrt(mass);
}

// Torque that holds the arm and its tip load against gravity at an angle.
function gravityTorque(angle) {
    return (ARM.mass * ARM.length / 2 + loadMass * ARM.length) * GRAVITY * Math.cos(angle * DEG);
}

// A small sign in front of a stand that names its control mode.
function createSign(currentScene, mode, x) {
    const texture = new BABYLON.DynamicTexture('sign-' + mode.key,
        { width: 640, height: 112 }, currentScene, true);
    const context = texture.getContext();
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
    texture.update();
    const sign = BABYLON.MeshBuilder.CreatePlane('sign-' + mode.key,
        { width: 1.2, height: 0.21 }, currentScene);
    sign.position.set(x + 0.36, 0.13, -0.42);
    sign.rotation.x = 0.45;
    const signMaterial = new BABYLON.StandardMaterial('sign-material-' + mode.key, currentScene);
    signMaterial.emissiveTexture = texture;
    signMaterial.disableLighting = true;
    sign.material = signMaterial;
    sign.isPickable = false;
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

function createStand(currentScene, shadow, mode, x) {
    const pivot = new BABYLON.Vector3(x, PIVOT_HEIGHT, 0);
    const identity = BABYLON.Quaternion.Identity();

    function box(name, dimensions, position, mass, color) {
        const mesh = BABYLON.MeshBuilder.CreateBox(name, dimensions, currentScene);
        mesh.position.copyFrom(position);
        mesh.rotationQuaternion = identity.clone();
        mesh.material = material(name + '-material', color, currentScene);
        // The stands cast shadows on the floor but do not receive any, so
        // the arms keep the colors of their chart lines.
        shadow.addShadowCaster(mesh);
        const aggregate = hullAggregate(mesh, BABYLON.PhysicsShapeType.BOX,
            { mass: mass, friction: 0.6, restitution: 0 }, currentScene);
        if (mass > 0) {
            // Equal linear and angular damping act as viscous friction
            // about the joint.
            aggregate.body.setLinearDamping(JOINT_DAMPING);
            aggregate.body.setAngularDamping(JOINT_DAMPING);
            currentScene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(
                aggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
        }
        aggregates.push(aggregate);
        return mesh;
    }

    // The post stands behind the arm, so the arm can swing past it.
    const postHeight = PIVOT_HEIGHT + 0.12;
    const post = box('post-' + mode.key, { width: 0.14, height: postHeight, depth: 0.14 },
        new BABYLON.Vector3(x, postHeight / 2, 0.13), 0, '#48576b');
    const foot = BABYLON.MeshBuilder.CreateBox('foot-' + mode.key,
        { width: 0.5, height: 0.04, depth: 0.44 }, currentScene);
    foot.parent = post;
    foot.position.y = 0.02 - postHeight / 2;
    foot.material = post.material;
    const arm = box('arm-' + mode.key,
        { width: ARM.length, height: ARM.height, depth: ARM.depth },
        pivot.add(new BABYLON.Vector3(ARM.length / 2, 0, 0)), ARM.mass, COLORS[mode.key]);
    const hub = BABYLON.MeshBuilder.CreateCylinder('hub-' + mode.key,
        { diameter: 0.17, height: 0.13, tessellation: 32 }, currentScene);
    hub.parent = arm;
    hub.position.x = -ARM.length / 2;
    hub.rotation.x = Math.PI / 2;
    hub.material = material('hub-material-' + mode.key, '#d4dce6', currentScene);
    shadow.addShadowCaster(hub);
    // The tip load is part of the arm body: it changes the mass, the centre
    // of mass and the inertia of the arm, and has no collision shape.
    const load = BABYLON.MeshBuilder.CreateBox('load-' + mode.key, { size: 1 }, currentScene);
    load.parent = arm;
    load.position.x = ARM.length / 2;
    load.material = material('load-material-' + mode.key, '#3f4a5a', currentScene);
    shadow.addShadowCaster(load);

    // The needle shows the reference angle in front of the arm.
    const needle = new BABYLON.TransformNode('needle-' + mode.key, currentScene);
    needle.position.copyFrom(pivot);
    needle.rotationQuaternion = identity.clone();
    const pointer = BABYLON.MeshBuilder.CreateBox('needle-pointer-' + mode.key,
        { width: ARM.length + 0.12, height: 0.016, depth: 0.006 }, currentScene);
    pointer.parent = needle;
    pointer.position.set((ARM.length + 0.12) / 2, 0, -ARM.depth / 2 - 0.01);
    pointer.material = material('needle-material-' + mode.key, '#1f2733', currentScene);
    pointer.isPickable = false;

    const A = BABYLON.PhysicsConstraintAxis;
    const constraint = new BABYLON.Physics6DoFConstraint({
        pivotA: localPoint(post, pivot),
        pivotB: localPoint(arm, pivot),
        axisA: BABYLON.Axis.Z, axisB: BABYLON.Axis.Z,
        perpAxisA: BABYLON.Axis.Y, perpAxisB: BABYLON.Axis.Y,
        collision: false
    }, [
        { axis: A.LINEAR_X, minLimit: 0, maxLimit: 0 },
        { axis: A.LINEAR_Y, minLimit: 0, maxLimit: 0 },
        { axis: A.LINEAR_Z, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_X, minLimit: JOINT_MIN * DEG, maxLimit: JOINT_MAX * DEG },
        { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
    ], currentScene);
    post.physicsBody.addConstraint(arm.physicsBody, constraint);
    // The Havok motor holds a speed, or for D an angle, with at most the
    // torque limit.
    constraint.setAxisMotorType(A.ANGULAR_X, mode.key === 'native'
        ? BABYLON.PhysicsConstraintMotorType.POSITION
        : BABYLON.PhysicsConstraintMotorType.VELOCITY);
    constraint.setAxisMotorMaxForce(A.ANGULAR_X, torqueLimit);
    constraint.setAxisMotorTarget(A.ANGULAR_X, 0);
    constraints.push(constraint);
    createSign(currentScene, mode, x);
    return { mode: mode, post: post, arm: arm, load: load, needle: needle,
        constraint: constraint, angle: 0, error: 0, torque: 0 };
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

// Mass properties of the arm with its tip load. Havok takes the moments of
// inertia for a mass of 1, so the moments in kg m^2 are divided by the mass.
function applyLoad(stand) {
    const body = armInertia();
    const size = loadSize(loadMass);
    stand.arm.physicsBody.setMassProperties({
        mass: body.mass,
        centerOfMass: new BABYLON.Vector3(body.centre, 0, 0),
        inertia: new BABYLON.Vector3(body.moments[0] / body.mass, body.moments[1] / body.mass,
            body.moments[2] / body.mass),
        inertiaOrientation: BABYLON.Quaternion.Identity()
    });
    stand.load.setEnabled(loadMass > 0);
    stand.load.scaling.setAll(Math.max(size, 0.001));
}

function createScene() {
    const currentScene = new BABYLON.Scene(engine);
    currentScene.clearColor = new BABYLON.Color4(0.97, 0.98, 0.99, 1);
    const plugin = new BABYLON.HavokPlugin(false, havok);
    currentScene.enablePhysics(new BABYLON.Vector3(0, -GRAVITY, 0), plugin);
    currentScene.getPhysicsEngine().setTimeStep(TIME_STEP);
    currentScene.getPhysicsEngine().setSubTimeStep(TIME_STEP * 1000);

    // The camera looks along +Z, so +X is to the right and the arms turn
    // in the plane of the screen.
    const camera = new BABYLON.ArcRotateCamera('camera', -Math.PI / 2, 1.42,
        6.0, new BABYLON.Vector3(0.38, 1.0, 0), currentScene);
    // The row of stands is wide, so the view keeps its width on any canvas shape.
    camera.fovMode = BABYLON.Camera.FOVMODE_HORIZONTAL_FIXED;
    camera.fov = 1.0;
    camera.attachControl(canvas, true);
    camera.lowerRadiusLimit = 2.5;
    camera.upperRadiusLimit = 12;
    camera.upperBetaLimit = Math.PI / 2.02;
    camera.wheelDeltaPercentage = 0.01;
    camera.minZ = 0.05;
    const hemi = new BABYLON.HemisphericLight('hemi', new BABYLON.Vector3(0, 1, 0), currentScene);
    hemi.intensity = 0.75;
    const sun = new BABYLON.DirectionalLight('sun', new BABYLON.Vector3(0.5, -1, 0.7), currentScene);
    sun.position.set(-3, 6, -5);
    sun.intensity = 0.85;
    const shadow = new BABYLON.ShadowGenerator(1024, sun);
    shadow.useBlurExponentialShadowMap = true;
    shadow.blurKernel = 16;
    aggregates = [];
    constraints = [];
    const ground = BABYLON.MeshBuilder.CreateBox('floor', { width: 12, height: 0.10, depth: 12 }, currentScene);
    ground.position.y = -0.05;
    ground.material = material('floor-material', '#636b76', currentScene);
    ground.receiveShadows = true;
    aggregates.push(hullAggregate(ground, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: 0.8, restitution: 0 }, currentScene));
    const lines = [];
    for (let i = -6; i <= 6; i++) {
        lines.push([new BABYLON.Vector3(i, 0.002, -6), new BABYLON.Vector3(i, 0.002, 6)]);
        lines.push([new BABYLON.Vector3(-6, 0.002, i), new BABYLON.Vector3(6, 0.002, i)]);
    }
    const grid = BABYLON.MeshBuilder.CreateLineSystem('grid-1m', { lines: lines }, currentScene);
    grid.color = BABYLON.Color3.FromHexString('#a3b1c2');
    grid.isPickable = false;

    reference = new JointControl.Reference(0, JOINT_MIN, JOINT_MAX);
    reference.setProfile(selectedProfile);
    stands = JointControl.MODES.map(function (mode, index) {
        const stand = createStand(currentScene, shadow, mode,
            (index - (JointControl.MODES.length - 1) / 2) * STAND_SPACING);
        applyLoad(stand);
        return stand;
    });
    physicsViewer = new BABYLON.Debug.PhysicsViewer(currentScene);
    currentScene.onBeforePhysicsObservable.add(function () {
        control(TIME_STEP);
    });
    currentScene.onAfterPhysicsObservable.add(function () {
        measure(currentScene);
    });
    currentScene.onAfterRenderObservable.add(updateReadouts);
    return currentScene;
}

function getJointAngle(stand) {
    const relative = stand.post.rotationQuaternion.conjugate().multiply(stand.arm.rotationQuaternion);
    const angle = 2 * Math.atan2(relative.z, relative.w);
    return Math.atan2(Math.sin(angle), Math.cos(angle)) / DEG;
}

// Torque that the joint applied to the arm about its axis during the last
// physics step. Babylon.js does not expose the impulses of a constraint, so
// they are read from Havok. The value includes the limit stop when the arm
// rests on it.
function jointTorque(stand, currentScene) {
    const plugin = currentScene.getPhysicsEngine().getPhysicsPlugin();
    const impulses = plugin._hknp.HP_Constraint_GetAppliedImpulses(stand.constraint._pluginData[0]);
    return impulses[2][2] / TIME_STEP;
}

function setLoad(mass) {
    loadMass = BABYLON.Scalar.Clamp(Number(mass), 0, 3);
    stands.forEach(applyLoad);
}

function setTorqueLimit(torque) {
    torqueLimit = BABYLON.Scalar.Clamp(Number(torque), 0, 40);
    for (const stand of stands) {
        stand.constraint.setAxisMotorMaxForce(BABYLON.PhysicsConstraintAxis.ANGULAR_X, torqueLimit);
    }
}

function setGain(value) {
    gain = BABYLON.Scalar.Clamp(Number(value), 1, 30);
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
    const stage = DEMO_STAGES[index];
    demoStage = index;
    demoTicks = 0;
    demoGoal = 0;
    setLoad(stage.load || DEFAULTS.load);
    setTorqueLimit(stage.torque || DEFAULTS.torque);
    if (stage.home) {
        startHoming();
    } else {
        homing = false;
        selectedProfile = stage.profile;
        reference.setProfile(stage.profile);
    }
}

function updateDemo() {
    let stage = DEMO_STAGES[demoStage];
    if (demoTicks >= Math.round(stage.seconds / TIME_STEP)) {
        enterDemoStage((demoStage + 1) % DEMO_STAGES.length);
        stage = DEMO_STAGES[demoStage];
    }
    const goals = stage.goals || [];
    while (demoGoal < goals.length && demoTicks >= Math.round(goals[demoGoal][0] / TIME_STEP)) {
        reference.setGoal(goals[demoGoal][1]);
        demoGoal++;
    }
    demoTicks++;
}

// Runs before every physics step: advance the reference and command the motors.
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
            // The position motor of the engine takes the reference angle itself.
            stand.constraint.setAxisMotorTarget(
                BABYLON.PhysicsConstraintAxis.ANGULAR_X, reference.angle * DEG);
            continue;
        }
        const mode = homing ? 'feedforward' : stand.mode.key;
        const speed = JointControl.command(mode, reference, getJointAngle(stand), gain, MAX_SPEED);
        stand.constraint.setAxisMotorTarget(BABYLON.PhysicsConstraintAxis.ANGULAR_X, speed * DEG);
    }
}

// Runs after every physics step: measure the joints and record the charts.
function measure(currentScene) {
    physicsTicks++;
    const rotation = BABYLON.Quaternion.RotationAxis(BABYLON.Axis.Z, reference.angle * DEG);
    for (const stand of stands) {
        stand.angle = getJointAngle(stand);
        stand.error = reference.angle - stand.angle;
        stand.torque = jointTorque(stand, currentScene);
        stand.needle.rotationQuaternion.copyFrom(rotation);
    }
    if (physicsTicks % CHART_TICKS === 0) {
        charts.push({
            time: physicsTicks * TIME_STEP,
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
    document.getElementById('predicted-lag').textContent =
        Math.abs(reference.rate / gain).toFixed(1) + ' deg';
    document.getElementById('gravity-torque').textContent = gravityTorque(0).toFixed(1) + ' N m';
    document.getElementById('demo-stage').textContent = autoDemo ? DEMO_STAGES[demoStage].label
        : homing ? 'Manual: homing' : 'Manual';
    document.getElementById('time').textContent = (physicsTicks * TIME_STEP).toFixed(2) + ' s' +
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
    measure(scene);
    updateReadouts();
}

function setPhysicsShapes(visible) {
    for (const aggregate of aggregates) {
        if (visible) {
            physicsViewer.showBody(aggregate.body);
        } else {
            physicsViewer.hideBody(aggregate.body);
        }
    }
}

function setNeedles(visible) {
    for (const stand of stands) {
        stand.needle.setEnabled(visible);
    }
}

function resetSimulation() {
    physicsViewer.dispose();
    constraints.forEach(function (constraint) { constraint.dispose(); });
    aggregates.forEach(function (aggregate) { aggregate.dispose(); });
    scene.dispose();
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    homing = false;
    selectedProfile = DEFAULTS.profile;
    gain = DEFAULTS.gain;
    torqueLimit = DEFAULTS.torque;
    loadMass = DEFAULTS.load;
    charts.clear();
    scene = createScene();
    syncControls();
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    document.getElementById('needles').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    setDemo(true);
    setPhysicsShapes(true);
    updateReadouts();
}

function setupControls() {
    const table = document.getElementById('readout');
    const rows = [{ key: 'reference', name: 'Reference' }].concat(
        JointControl.MODES.map(function (mode) {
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
        scene.getPhysicsEngine().setGravity(
            new BABYLON.Vector3(0, event.target.checked ? -GRAVITY : 0, 0));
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
