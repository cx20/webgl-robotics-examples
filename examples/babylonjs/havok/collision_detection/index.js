// The controller, the observer and Havok step 960 times a second, as in the
// Impedance Control sample: the arm is driven by joint torques.
const TIME_STEP = 1 / 960;
const DEG = Math.PI / 180;
const JOINT_SPECS = ArmModel.joints;
const TORQUE_LIMITS = JOINT_SPECS.map(function (spec) { return spec.torque; });
const P = CollisionPrograms;
// The joint rates are smoothed with this time constant (s).
const RATE_FILTER = 0.004;
const OBSTACLE_GROUP = 64;
// The gravity of the Havok world is this many times weaker than gravity, and
// every body takes it this many times over (see createScene).
const GRAVITY_SCALE = 1e6;
// The lines of the collision shapes are drawn at this share of their colour.
const SHAPE_ALPHA = 0.3;
// A pad counts as touched when its spring takes more than this (N).
const TOUCH_FORCE = 0.5;
// The link is named from the residuals of this long after a detection (s):
// the last joint whose residual went beyond `ISOLATION_SHARE` of its threshold.
const ISOLATION_SECONDS = 0.1;
const ISOLATION_SHARE = 0.5;
// On a retract the arm goes back to where it was wanted this long before the
// detection (s), in `RETRACT_SECONDS`.
const RETRACT_BACK = 0.4;
const RETRACT_SECONDS = 0.5;
// The arm shakes when a joint turns faster than this (rad/s).
const SHAKING = 20;
// The arrow of a push is this long for every newton (m), and never shorter
// than `least`; `head` is the length of its head.
const ARROW = { scale: 0.012, least: 0.18, head: 0.08 };
// The sign of a pad stands this far from the middle of its stand, toward
// the camera (m).
const SIGN_DISTANCE = 0.3;
const DEMO_START_SECONDS = 0.5;
const DEMO_PAUSE_SECONDS = 2.5;
// What a joint moves: the touch is on this link or on one beyond it.
const LINKS = ['rotating base', 'upper arm', 'forearm', 'wrist', 'wrist', 'hand'];
// The camera of a scenario: alpha, beta, radius and its target. The
// collisions are seen from in front of the arm, a little from above.
const CAMERAS = {
    side: [-1.25, 1.2, 4.6, -0.7, 1.0, 0],
    front: [2.3, 0.95, 4.6, -0.6, 0.95, 0.15]
};
const DEFAULTS = { thresholdScale: 1, gain: 40, sweepSeconds: P.sweep.seconds, coriolis: true };
const SCENARIOS = [
    { key: 'free', name: 'Free motion', program: P.free, pads: [], camera: CAMERAS.side,
        say: 'Fast moves with nothing in the way: the residuals stay under their thresholds.',
        label: 'Stage 1: free motion. The arm turns and reaches as fast as its program asks, with detection on. The observer knows the torques and the dynamics of the arm, so its residuals stay well under their thresholds.' },
    { key: 'push', name: 'A push', program: P.push, pads: [], camera: CAMERAS.side,
        say: 'A push on the forearm, then on the tool: the observer feels each one and finds the link.',
        label: 'Stage 2: a push. 40 N down on the forearm, then 30 N on the tool. The residuals are the torques of the push on the joints, and from them the observer works out the force: the red arrow beside the blue one.' },
    { key: 'hit-none', name: 'No reaction', program: function () { return P.hit('none', settings.sweepSeconds); }, pads: ['sweep'], camera: CAMERAS.front,
        say: 'The collision is detected, but the arm goes on: it presses on the post as hard as its motors can.',
        label: 'Stage 3: no reaction. The hand turns into a post on a spring. Detection reports the collision, but the arm keeps to its program and presses until the motor of joint 4 is at its limit and the wrist gives way.' },
    { key: 'hit-stop', name: 'Stop', program: function () { return P.hit('stop', settings.sweepSeconds); }, pads: ['sweep'], camera: CAMERAS.front,
        say: 'On detection the arm holds where it is.',
        label: 'Stage 4: stop. The same turn. When the residuals go beyond their thresholds the arm holds the pose that it has, and the force on the post stays small.' },
    { key: 'hit-retract', name: 'Retract', program: function () { return P.hit('retract', settings.sweepSeconds); }, pads: ['sweep'], camera: CAMERAS.front,
        say: 'On detection the arm goes back along its path and lets go of the post.',
        label: 'Stage 5: retract. The same turn. On detection the arm goes back to where it was 0.4 s before, and the post is free again.' },
    { key: 'which', name: 'Which link', program: P.which, pads: ['upper-arm', 'forearm', 'hand'], camera: CAMERAS.front,
        say: 'Three touches in the plane of the arm: the last joint that feels a touch names the link.',
        label: 'Stage 6: which link. The upper arm, the forearm and the hand each touch a pad. A force on a link turns only the joints before it, so the last joint whose residual rises names the link.' },
    { key: 'hit-float', name: 'Float', demo: false, program: function () { return P.hit('float', settings.sweepSeconds); }, pads: ['sweep'], camera: CAMERAS.front,
        say: 'On detection the arm only holds against gravity, and the post pushes it away.',
        label: 'Float: the same turn. On detection the arm keeps only the torques against gravity; it gives way, and the spring of the post pushes it back.' }
];
const DEMO_SCENARIOS = SCENARIOS.filter(function (entry) { return entry.demo !== false; });

let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let physicsViewer;
let arm;
let pads;
let fixtures;
let task;
let scenario = 'free';
let autoDemo = true;
let paused = false;
let shapesVisible = true;
let physicsTicks = 0;
let demoWait = 0;
let resetPending = false;
// Programs of the Auto Demo that ended well and badly, since the last Reset.
let runs = { done: 0, failed: 0 };
let settings = Object.assign({}, DEFAULTS);
let observer;
let mode;
let wanted;
let move;
let history;
let push;
let watch;
let control1;
let stats;
let display;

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

function toVector(point) {
    return new BABYLON.Vector3(point[0], point[1], point[2]);
}

// A rotation of the arm model, nine numbers row by row, as a quaternion. A
// matrix of Babylon.js has the images of the axes in its rows.
function toQuaternion(r) {
    return BABYLON.Quaternion.FromRotationMatrix(BABYLON.Matrix.FromValues(
        r[0], r[3], r[6], 0, r[1], r[4], r[7], 0, r[2], r[5], r[8], 0, 0, 0, 0, 1));
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

// The boxes and cylinders of this sample are convex hulls, as in the
// Impedance Control sample; a cylinder is a prism of 16 sides. The body keeps
// the mass properties of the box or the cylinder.
function hullAggregate(mesh, round, options, currentScene) {
    const size = mesh.getBoundingInfo().boundingBox.extendSize.scale(2);
    const source = round
        ? BABYLON.MeshBuilder.CreateCylinder('hull-source', { diameter: size.x, height: size.y, tessellation: 16 }, currentScene)
        : mesh;
    const aggregate = new BABYLON.PhysicsAggregate(mesh, BABYLON.PhysicsShapeType.CONVEX_HULL,
        Object.assign({}, options, { mesh: source }), currentScene);
    if (round) {
        source.dispose();
    }
    if (options.mass > 0) {
        aggregate.body.setGravityFactor(GRAVITY_SCALE);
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

// The arm at the joint angles `angles`: a Havok body for every body of the
// arm model, and a joint without a motor for every joint. The bodies have no
// damping of their own.
function createArm(currentScene, shadow, angles) {
    const plugin = currentScene.getPhysicsEngine().getPhysicsPlugin();
    const boxes = ArmModel.boxes(angles);
    const frames = ArmModel.forward(angles).frames;
    const constraints = [];
    const bodies = ArmModel.bodies.map(function (body, index) {
        const size = body.size;
        const mesh = body.round
            ? BABYLON.MeshBuilder.CreateCylinder(body.name, { diameter: size[0], height: size[1], tessellation: 48 }, currentScene)
            : BABYLON.MeshBuilder.CreateBox(body.name, { width: size[0], height: size[1], depth: size[2] }, currentScene);
        mesh.position.copyFrom(toVector(boxes[index].center));
        mesh.rotationQuaternion = toQuaternion(boxes[index].rotation);
        mesh.material = material(body.name + '-material', body.color, currentScene);
        shadow.addShadowCaster(mesh);
        const aggregate = hullAggregate(mesh, body.round, { mass: body.mass, friction: 0.5, restitution: 0 }, currentScene);
        if (body.mass > 0) {
            aggregate.body.setLinearDamping(0);
            aggregate.body.setAngularDamping(0);
            plugin.setActivationControl(aggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
        }
        aggregate.shape.filterMembershipMask = 1 << body.group;
        aggregate.shape.filterCollideMask = OBSTACLE_GROUP | ArmModel.touches[body.group].reduce(function (mask, group) {
            return mask | 1 << group;
        }, 0);
        return { name: body.name, frame: body.frame, group: body.group, mesh: mesh, aggregate: aggregate };
    });
    const byName = function (name) {
        return bodies.find(function (body) { return body.name === name; }).mesh;
    };
    const chain = ['base', 'rotating-base', 'upper-arm', 'forearm', 'wrist-yaw-link', 'wrist-pitch-link',
        'wrist-roll-link'].map(byName);
    const joints = JOINT_SPECS.map(function (spec, index) {
        const parent = chain[index];
        const child = chain[index + 1];
        const pivot = toVector(frames[index].position);
        const A = BABYLON.PhysicsConstraintAxis;
        const axis = spec.axis === 'y' ? BABYLON.Axis.Y.clone() : BABYLON.Axis.Z.clone();
        const perpendicular = spec.axis === 'y' ? BABYLON.Axis.X : BABYLON.Axis.Y;
        const constraint = new BABYLON.Physics6DoFConstraint({
            pivotA: localPoint(parent, pivot),
            pivotB: localPoint(child, pivot),
            axisA: axis, axisB: axis,
            perpAxisA: perpendicular, perpAxisB: perpendicular,
            collision: false
        }, [
            { axis: A.LINEAR_X, minLimit: 0, maxLimit: 0 },
            { axis: A.LINEAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.LINEAR_Z, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_X, minLimit: spec.min * DEG, maxLimit: spec.max * DEG },
            { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
        ], currentScene);
        parent.physicsBody.addConstraint(child.physicsBody, constraint);
        constraints.push(constraint);
        return { spec, constraint, parent, child, axis, torque: 0 };
    });
    const lock = function (parentName, childName) {
        const parent = byName(parentName);
        const child = byName(childName);
        const fixed = new BABYLON.LockConstraint(localPoint(parent, child.position),
            localPoint(child, child.position), BABYLON.Axis.X, BABYLON.Axis.X, currentScene);
        parent.physicsBody.addConstraint(child.physicsBody, fixed);
        fixed.isCollisionsEnabled = false;
        constraints.push(fixed);
    };
    lock('wrist-roll-link', 'tool-flange');
    lock('tool-flange', 'gripper-palm');
    lock('gripper-palm', 'finger-left');
    lock('gripper-palm', 'finger-right');
    return { bodies: bodies, joints: joints, constraints: constraints, tool: byName('tool-flange'), torques: [0, 0, 0, 0, 0, 0] };
}

function padSpec(key) {
    if (key === 'sweep') {
        return P.sweepPost(P.sweep.post);
    }
    if (key === 'upper-arm') {
        return P.upperArmPad(-60);
    }
    return key === 'forearm' ? P.forearmPad(0) : P.handPad(60);
}

// A pad that the arm can run into. It is a body that slides along its axis
// on a joint of a fixed stand. A spring holds it in place: a force of
// stiffness * how far it is pushed, less a damping, which control() puts on
// the body in every step. What the spring takes is the force on the pad. A
// pad that slides up and down is also held against its weight.
function createPad(spec, currentScene, shadow) {
    const A = BABYLON.PhysicsConstraintAxis;
    const turn = spec.yaw === undefined ? BABYLON.Quaternion.Identity()
        : BABYLON.Quaternion.RotationAxis(BABYLON.Axis.Y, Math.PI + spec.yaw * DEG);
    const box = function (name, center, size, hex, mass, friction) {
        const mesh = BABYLON.MeshBuilder.CreateBox(name, { width: size[0], height: size[1], depth: size[2] }, currentScene);
        mesh.position.copyFrom(toVector(center));
        mesh.rotationQuaternion = turn.clone();
        mesh.material = material(name + '-material', hex, currentScene);
        shadow.addShadowCaster(mesh);
        const aggregate = hullAggregate(mesh, false, { mass: mass, friction: friction, restitution: 0 }, currentScene);
        aggregate.shape.filterMembershipMask = OBSTACLE_GROUP;
        aggregate.shape.filterCollideMask = 0x3f;
        return aggregate;
    };
    const stand = box(spec.name + '-stand', spec.stand.center, spec.stand.size, '#5f6b7a', 0, 0.5);
    const aggregate = box(spec.name, spec.center, spec.size, '#e0a526', P.spring.mass, 0.4);
    aggregate.body.setLinearDamping(0);
    aggregate.body.setAngularDamping(0);
    currentScene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(aggregate.body,
        BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
    const axis = toVector(spec.axis);
    const local = rotate(axis, turn.conjugate());
    const other = Math.abs(local.y) > 0.9 ? BABYLON.Axis.X : BABYLON.Axis.Y;
    const perpendicular = BABYLON.Vector3.Cross(local, other).normalize();
    const center = toVector(spec.center);
    const slide = new BABYLON.Physics6DoFConstraint({
        pivotA: localPoint(stand.transformNode, center), pivotB: BABYLON.Vector3.Zero(),
        axisA: local, axisB: local, perpAxisA: perpendicular, perpAxisB: perpendicular, collision: false
    }, [
        { axis: A.LINEAR_X, minLimit: -P.spring.travel, maxLimit: P.spring.travel },
        { axis: A.LINEAR_Y, minLimit: 0, maxLimit: 0 },
        { axis: A.LINEAR_Z, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_X, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
    ], currentScene);
    stand.body.addConstraint(aggregate.body, slide);
    return {
        spec: spec, name: spec.name, link: spec.link, mesh: aggregate.transformNode, aggregate: aggregate, stand: stand, slide: slide,
        axis: axis, rest: center, shift: 0, force: 0, peak: 0, touched: null
    };
}

function freshStats() {
    return { marks: {}, events: [], peakShare: [0, 0, 0, 0, 0, 0], fastest: 0, saturated: 0 };
}

function createScene() {
    const currentScene = new BABYLON.Scene(engine);
    currentScene.clearColor = new BABYLON.Color4(0.97, 0.98, 0.99, 1);
    // Havok slows every body that hangs in a joint and moves slower than
    // about 0.1 m/s, in proportion to the gravity of its world (see the
    // Impedance Control sample). So the world of this sample has a millionth
    // of gravity, and every body takes it a million times over
    // (hullAggregate): the bodies weigh what they did.
    currentScene.enablePhysics(new BABYLON.Vector3(0, -ArmDynamics.G / GRAVITY_SCALE, 0), new BABYLON.HavokPlugin(false, havok));
    currentScene.getPhysicsEngine().setTimeStep(TIME_STEP);
    currentScene.getPhysicsEngine().setSubTimeStep(TIME_STEP * 1000);
    const view = scenarioSettings().camera;
    const camera = new BABYLON.ArcRotateCamera('camera', view[0], view[1],
        view[2], new BABYLON.Vector3(view[3], view[4], view[5]), currentScene);
    camera.attachControl(canvas, true);
    camera.lowerRadiusLimit = 2;
    camera.upperRadiusLimit = 16;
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
    // Only the floor takes shadows: a body that took them was shaded by itself.
    ground.material = material('floor-material', '#8c96a3', currentScene);
    ground.receiveShadows = true;
    const groundAggregate = new BABYLON.PhysicsAggregate(ground, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: 0.8, restitution: 0 }, currentScene);
    groundAggregate.shape.filterMembershipMask = OBSTACLE_GROUP;
    groundAggregate.shape.filterCollideMask = 0x3f;
    const lines = [];
    for (let i = -5; i <= 5; i++) {
        lines.push([new BABYLON.Vector3(i, 0.002, -5), new BABYLON.Vector3(i, 0.002, 5)]);
        lines.push([new BABYLON.Vector3(-5, 0.002, i), new BABYLON.Vector3(5, 0.002, i)]);
    }
    const grid = BABYLON.MeshBuilder.CreateLineSystem('grid-1m', { lines: lines }, currentScene);
    grid.color = BABYLON.Color3.FromHexString('#a3b1c2');
    grid.isPickable = false;

    mode = 'servo';
    wanted = { angles: P.home.slice(), rates: [0, 0, 0, 0, 0, 0], accelerations: [0, 0, 0, 0, 0, 0] };
    move = null;
    history = [];
    push = null;
    watch = null;
    control1 = null;
    stats = freshStats();
    observer = CollisionObserver.create(P.gain.map(function () { return settings.gain; }), settings.coriolis);
    arm = createArm(currentScene, shadow, P.home);
    pads = scenarioSettings().pads.map(function (key) { return createPad(padSpec(key), currentScene, shadow); });
    fixtures = [groundAggregate];
    pads.forEach(function (pad) { fixtures.push(pad.stand, pad.aggregate); });

    display = createDisplay(currentScene);

    task = new CollisionTask({ begin: beginStep, finish: finishStep, trouble: stepTrouble, mark: markStep, ended: programEnded });
    physicsViewer = new BABYLON.Debug.PhysicsViewer(currentScene);
    currentScene.onBeforePhysicsObservable.add(function () { control(TIME_STEP); });
    currentScene.onAfterRenderObservable.add(updateReadouts);
    return currentScene;
}

function getJointAngle(joint) {
    const relative = joint.parent.rotationQuaternion.conjugate().multiply(joint.child.rotationQuaternion);
    const projection = relative.x * joint.axis.x + relative.y * joint.axis.y + relative.z * joint.axis.z;
    const angle = 2 * Math.atan2(projection, relative.w);
    return Math.atan2(Math.sin(angle), Math.cos(angle)) / DEG;
}

function measuredAngles() {
    return arm.joints.map(getJointAngle);
}

// The axis of a joint in the scene.
function jointAxis(joint) {
    return rotate(joint.axis, joint.parent.rotationQuaternion);
}

// What the controller and the observer read of the joints, as encoders give
// it: the angles, and the rates (rad/s) as the change of the angles from step
// to step, behind a low-pass filter of 4 ms. As in the Impedance Control
// sample, the angular velocity that Havok has for a body is not used, and the
// filter leaves the motion of the arm as a whole: the joints of Havok pass a
// torque on to the arm over a few steps.
function readJoints(dt) {
    const now = measuredAngles();
    const last = arm.angles || now;
    const share = Math.min(1, dt / RATE_FILTER);
    arm.rates = now.map(function (angle, i) {
        const turned = Math.atan2(Math.sin((angle - last[i]) * DEG), Math.cos((angle - last[i]) * DEG));
        const before = arm.rates ? arm.rates[i] : 0;
        return before + (turned / dt - before) * share;
    });
    arm.angles = now;
    return { angles: now, rates: arm.rates };
}

// The tool point that Havok has.
function physicalTool() {
    return arm.tool.position.add(rotate(new BABYLON.Vector3(0, 0.08, 0), arm.tool.rotationQuaternion));
}

function armBody(name) {
    return arm.bodies.find(function (body) { return body.name === name; });
}

// A torque on a joint: it turns the body beyond the joint one way and the
// body before it the other way, as an angular impulse of torque * step on
// each.
function applyTorque(joint, torque, dt) {
    const impulse = jointAxis(joint).scale(torque * dt);
    joint.child.physicsBody.applyAngularImpulse(impulse);
    if (joint.parent.physicsBody.getMotionType() === BABYLON.PhysicsMotionType.DYNAMIC) {
        joint.parent.physicsBody.applyAngularImpulse(impulse.scale(-1));
    }
    joint.torque = torque;
}

function thresholds() {
    return P.thresholds.map(function (value) { return value * settings.thresholdScale; });
}

// The arm holds where it is now.
function holdHere(angles) {
    wanted = { angles: angles.slice(), rates: [0, 0, 0, 0, 0, 0], accelerations: [0, 0, 0, 0, 0, 0] };
    move = null;
}

// The task asks for a step to be started.
function beginStep(step) {
    if (step.op === 'watch') {
        watch = { reaction: step.reaction, armed: true, event: null };
    } else if (step.op === 'release') {
        mode = 'servo';
        holdHere(measuredAngles());
        watch = null;
    } else if (step.op === 'move') {
        if (!(watch && watch.event && watch.reaction !== 'none')) {
            move = { from: wanted.angles.slice(), to: step.to.slice(), seconds: step.seconds, elapsed: 0, hit: Boolean(step.hit) };
        }
    } else if (step.op === 'push') {
        const body = armBody(step.body);
        push = { body: body, at: toVector(step.at), force: toVector(step.force) };
    }
}

function finishStep(step) {
    if (step.op === 'push') {
        push = null;
    }
}

function stepTrouble() {
    return control1 && control1.rate > SHAKING ? 'The arm shakes' : '';
}

// What is measured at a mark of the program.
function markStep(step) {
    const c = control1;
    stats.marks[step.name] = {
        seconds: task.seconds,
        residual: observer.residual.slice(),
        shares: CollisionObserver.shares(observer.residual, thresholds()),
        torques: arm.torques.slice(),
        angles: arm.angles.slice(),
        estimate: c && c.estimate ? c.estimate.slice() : null,
        push: c && c.push ? c.push.slice() : null,
        pads: pads.map(function (pad) { return { name: pad.name, force: pad.force, peak: pad.peak, shift: pad.shift }; }),
        event: watch && watch.event ? Object.assign({}, watch.event) : null
    };
}

function programEnded(state) {
    push = null;
    if (autoDemo) {
        runs[state === 'DONE' ? 'done' : 'failed']++;
    }
}

function runProgram() {
    stats = freshStats();
    task.run(scenarioSettings().program());
}

function smootherstep(x) {
    return x * x * x * (x * (6 * x - 15) + 10);
}

// The wanted angles, rates and accelerations on a move: a smooth start and
// stop, the same share of the way for every joint.
function followMove(dt) {
    move.elapsed = Math.min(move.seconds, move.elapsed + dt);
    const T = move.seconds;
    const x = move.elapsed / T;
    const s = smootherstep(x);
    const speed = x < 1 ? 30 * x * x * (x - 1) * (x - 1) / T : 0;
    const acceleration = x < 1 ? 60 * x * (2 * x * x - 3 * x + 1) / (T * T) : 0;
    wanted = {
        angles: move.from.map(function (value, i) { return value + (move.to[i] - value) * s; }),
        rates: move.from.map(function (value, i) { return (move.to[i] - value) * DEG * speed; }),
        accelerations: move.from.map(function (value, i) { return (move.to[i] - value) * DEG * acceleration; })
    };
    if (move.elapsed >= move.seconds) {
        move = null;
    }
}

// The springs of the pads, and the force on each.
function updatePads(dt) {
    for (const pad of pads) {
        const body = pad.aggregate.body;
        const shift = BABYLON.Vector3.Dot(pad.mesh.position.subtract(pad.rest), pad.axis);
        // The speed from where the pad was a step ago: the velocity that Havok
        // has for a body in a joint is not zero while it rests.
        const speed = (shift - pad.shift) / dt;
        pad.shift = shift;
        let force = pad.axis.scale(-P.spring.stiffness * shift - P.spring.damping * speed);
        // A pad that slides up and down is held against its weight.
        force = force.add(new BABYLON.Vector3(0, P.spring.mass * ArmDynamics.G * Math.abs(pad.axis.y), 0));
        body.applyForce(force, pad.mesh.position);
        pad.force = P.spring.stiffness * Math.abs(shift);
        pad.peak = Math.max(pad.peak, pad.force);
        if (pad.force > TOUCH_FORCE && pad.touched === null) {
            pad.touched = physicsTicks * TIME_STEP;
        }
    }
}

// A detection: the residuals are beyond their thresholds. What the arm does
// is the reaction of the program.
function detect(angles) {
    const now = physicsTicks * TIME_STEP;
    const touched = pads.filter(function (pad) { return pad.touched !== null; })
        .sort(function (a, b) { return b.touched - a.touched; })[0];
    const tool = control1 ? control1.speed : 0;
    watch.event = {
        time: now, pad: touched ? touched.name : null, touchTime: touched ? touched.touched : null,
        delay: touched ? now - touched.touched : null, residual: observer.residual.slice(),
        shares: CollisionObserver.shares(observer.residual, thresholds()), peaks: [0, 0, 0, 0, 0, 0],
        joint: -1, link: '', forceAtDetection: touched ? touched.force : 0, toolSpeed: tool, reaction: watch.reaction
    };
    stats.events.push(watch.event);
    if (watch.reaction === 'stop') {
        holdHere(angles);
    } else if (watch.reaction === 'float') {
        mode = 'float';
        move = null;
    } else if (watch.reaction === 'retract') {
        const back = history.find(function (entry) { return entry.time >= now - RETRACT_BACK; }) || history[0];
        move = { from: angles.slice(), to: back.angles.slice(), seconds: RETRACT_SECONDS, elapsed: 0, hit: false };
    }
}

// One step of the controller and the observer, before each step of Havok.
function control(dt) {
    const joints = readJoints(dt);
    const angles = joints.angles;
    const rates = joints.rates;
    // The observer: the torques of the step before, and the joints now.
    CollisionObserver.update(observer, angles, rates, arm.torques, dt);
    if (autoDemo && task.state === 'IDLE' && physicsTicks * TIME_STEP >= DEMO_START_SECONDS) {
        runProgram();
    }
    task.update(dt);
    const now = physicsTicks * TIME_STEP;
    const limits = thresholds();
    const shares = CollisionObserver.shares(observer.residual, limits);
    if (watch && watch.armed) {
        stats.peakShare = stats.peakShare.map(function (value, i) { return Math.max(value, shares[i]); });
    }
    if (watch && watch.armed && !watch.event && CollisionObserver.detects(observer.residual, limits)) {
        detect(angles);
    }
    if (watch && watch.event && now - watch.event.time <= ISOLATION_SECONDS + 1e-9) {
        // The link: from the residuals just after the detection.
        watch.event.peaks = watch.event.peaks.map(function (value, i) { return Math.max(value, shares[i]); });
        watch.event.joint = CollisionObserver.lastJoint(watch.event.peaks, [1, 1, 1, 1, 1, 1], ISOLATION_SHARE);
        watch.event.link = watch.event.joint >= 0 ? LINKS[watch.event.joint] : '';
    }
    if (move) {
        followMove(dt);
    }
    history.push({ time: now, angles: wanted.angles.slice() });
    while (history.length > 2 && history[1].time < now - 1) {
        history.shift();
    }
    let point = null;
    let force = null;
    let estimate = null;
    if (push) {
        point = push.body.mesh.position.add(rotate(push.at, push.body.mesh.rotationQuaternion));
        push.body.aggregate.body.applyForce(push.force, point);
        force = push.force.asArray();
        estimate = CollisionObserver.forceAt(angles, point.asArray(), push.body.frame, observer.residual);
    }
    const result = mode === 'float' ? CollisionObserver.float(angles, TORQUE_LIMITS)
        : CollisionObserver.control(angles, rates, wanted, P.servo.omega, P.servo.ratio, TORQUE_LIMITS);
    arm.joints.forEach(function (joint, i) { applyTorque(joint, result.torques[i], dt); });
    arm.torques = result.torques.slice();
    updatePads(dt);
    const speedOfTool = control1 ? Math.hypot.apply(null, physicalTool().subtract(control1.toolAt).asArray()) / dt : 0;
    control1 = {
        rates: rates, shares: shares, saturated: result.saturated, push: force, point: point, estimate: estimate,
        rate: Math.max.apply(null, rates.map(Math.abs)), toolAt: physicalTool(), speed: speedOfTool,
        error: angles.map(function (angle, i) { return wanted.angles[i] - angle; })
    };
    stats.fastest = Math.max(stats.fastest, control1.speed);
    stats.saturated += result.saturated ? 1 : 0;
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

// A sign that turns to the camera, for a number in the scene.
function createSign(name, currentScene) {
    const texture = new BABYLON.DynamicTexture(name + '-texture', { width: 256, height: 112 }, currentScene, true);
    const mesh = BABYLON.MeshBuilder.CreatePlane(name, { width: 0.4, height: 0.175 }, currentScene);
    const look = new BABYLON.StandardMaterial(name + '-material', currentScene);
    look.emissiveTexture = texture;
    look.disableLighting = true;
    mesh.material = look;
    mesh.billboardMode = BABYLON.Mesh.BILLBOARDMODE_ALL;
    mesh.isPickable = false;
    mesh.renderingGroupId = 2;
    return { mesh: mesh, texture: texture, written: '' };
}

// Writes a sign: a small line that says what the number is, and the number.
function writeSign(sign, caption, value, colour) {
    const written = caption + '|' + value + '|' + colour;
    if (sign.written === written) {
        return;
    }
    sign.written = written;
    const context = sign.texture.getContext();
    context.fillStyle = '#ffffff';
    context.fillRect(0, 0, 256, 112);
    context.fillStyle = colour;
    context.fillRect(0, 0, 14, 112);
    context.fillStyle = '#44546a';
    context.textBaseline = 'middle';
    context.font = '26px system-ui, sans-serif';
    context.fillText(caption, 30, 24);
    context.fillStyle = '#191919';
    context.font = 'bold 58px system-ui, sans-serif';
    context.fillText(value, 30, 74);
    sign.texture.update();
}

// An arrow that starts on a point and points along +Y of its node.
function createArrow(name, hex, currentScene) {
    const look = unlit(name + '-material', hex, currentScene);
    const node = new BABYLON.TransformNode(name, currentScene);
    node.rotationQuaternion = BABYLON.Quaternion.Identity();
    const head = BABYLON.MeshBuilder.CreateCylinder(name + '-head',
        { height: ARROW.head, diameterTop: 0, diameterBottom: 0.075, tessellation: 24 }, currentScene);
    const shaft = BABYLON.MeshBuilder.CreateCylinder(name + '-shaft', { height: 1, diameter: 0.03, tessellation: 16 }, currentScene);
    for (const mesh of [head, shaft]) {
        mesh.material = look;
        mesh.parent = node;
        mesh.isPickable = false;
        mesh.renderingGroupId = 1;
    }
    node.setEnabled(false);
    return { node: node, head: head, shaft: shaft, sign: createSign(name + '-sign', currentScene), hex: hex };
}

// Shows an arrow for a force at a point, or hides it. `side` moves its sign;
// `aside` moves the arrow off the point, across its direction (m).
function showArrow(arrow, point, force, caption, side, aside) {
    const size = force ? Math.hypot(force[0], force[1], force[2]) : 0;
    arrow.node.setEnabled(size > 1e-6);
    arrow.sign.mesh.setEnabled(size > 1e-6);
    if (size <= 1e-6) {
        return;
    }
    const direction = toVector(force).scale(1 / size);
    const length = Math.max(ARROW.least, size * ARROW.scale);
    const across = BABYLON.Vector3.Cross(direction, Math.abs(direction.y) > 0.9 ? BABYLON.Axis.X : BABYLON.Axis.Y).normalize();
    // The arrow ends on the point, as a push does.
    arrow.node.position.copyFrom(point.subtract(direction.scale(length)).add(across.scale(aside || 0)));
    BABYLON.Quaternion.FromUnitVectorsToRef(BABYLON.Axis.Y, direction, arrow.node.rotationQuaternion);
    arrow.shaft.scaling.y = length - ARROW.head;
    arrow.shaft.position.y = (length - ARROW.head) / 2;
    arrow.head.position.y = length - ARROW.head / 2;
    arrow.sign.mesh.position.copyFrom(point.subtract(direction.scale(length + 0.12)).add(side));
    writeSign(arrow.sign, caption, size.toFixed(0) + ' N', arrow.hex);
}

// What is drawn to show the forces and the link that was found. None of it
// is a body of Havok.
function createDisplay(currentScene) {
    const result = {};
    result.push = createArrow('push-arrow', '#1d4ed8', currentScene);
    result.estimate = createArrow('estimate-arrow', '#dc2626', currentScene);
    result.padSigns = pads.map(function (pad) { return createSign(pad.name + '-sign', currentScene); });
    result.alarm = unlit('alarm-material', '#ef4444', currentScene);
    result.highlighted = null;
    return result;
}

// The link that the observer found is drawn red until the reaction ends.
function highlight(joint) {
    if (display.highlighted === joint) {
        return;
    }
    for (const body of arm.bodies) {
        if (body.mesh.originalMaterial) {
            body.mesh.material = body.mesh.originalMaterial;
            body.mesh.originalMaterial = null;
        }
    }
    display.highlighted = joint;
    if (joint < 0) {
        return;
    }
    for (const body of arm.bodies) {
        if (body.frame === joint) {
            body.mesh.originalMaterial = body.mesh.material;
            body.mesh.material = display.alarm;
        }
    }
}

function updateDisplay() {
    const c = control1;
    showArrow(display.push, c && c.point ? c.point : BABYLON.Vector3.Zero(), c ? c.push : null, 'push', new BABYLON.Vector3(0, 0.12, 0));
    // The force that the observer finds is drawn beside the push.
    showArrow(display.estimate, c && c.point ? c.point : BABYLON.Vector3.Zero(), c ? c.estimate : null, 'found',
        new BABYLON.Vector3(0, -0.12, 0), 0.07);
    pads.forEach(function (pad, i) {
        const sign = display.padSigns[i];
        // Beside the stand, on the side of the camera, where the arm does not cover it.
        const stand = toVector(pad.spec.stand.center);
        const toCamera = scene.activeCamera.position.subtract(stand);
        toCamera.y = 0;
        sign.mesh.position.copyFrom(stand.add(toCamera.normalize().scale(SIGN_DISTANCE)));
        writeSign(sign, 'on the ' + (pad.name === 'post' ? 'post' : 'pad'), pad.force.toFixed(pad.force < 99.5 ? 1 : 0) + ' N',
            pad.force > 50 ? '#dc2626' : '#e0a526');
    });
    highlight(watch && watch.event && watch.event.joint >= 0 ? watch.event.joint : -1);
}

function updateReadouts() {
    updateDisplay();
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    const fixed = function (value, digits) {
        return (Math.abs(value) < 0.5 * Math.pow(10, -(digits || 1)) ? 0 : value).toFixed(digits || 1);
    };
    const event = watch && watch.event ? watch.event : stats.events[stats.events.length - 1];
    text('demo-stage', autoDemo ? scenarioSettings().label : 'Auto Demo is off: change the settings, or run the program of a scenario.');
    text('program-step', task.step ? (task.index + 1) + ' / ' + task.program.length + ': ' + task.step.label
        : task.state === 'DONE' ? 'done' : task.state === 'FAILED' ? 'failed' : '--');
    text('result', task.state === 'FAILED' ? 'FAILED: ' + task.failure
        : task.state === 'DONE' ? 'Done in ' + task.seconds.toFixed(1) + ' s' : task.busy ? 'running' : '--');
    text('counts', runs.done + ' / ' + runs.failed);
    text('reaction', watch ? watch.reaction + (watch.event ? ' (fired)' : ' (armed)') : 'off');
    text('residual', observer.residual.map(function (value) { return fixed(value); }).join(' / ') + ' N m');
    text('thresholds', thresholds().map(function (value) { return fixed(value); }).join(' / ') + ' N m');
    const shares = control1 ? control1.shares : [0, 0, 0, 0, 0, 0];
    const most = Math.max.apply(null, shares);
    text('share', (most * 100).toFixed(0) + '% (J' + (shares.indexOf(most) + 1) + ')');
    text('event', event ? (event.time.toFixed(2) + ' s' + (event.delay !== null ? ', ' + (event.delay * 1000).toFixed(0) + ' ms after the touch' : ', no touch')) : '--');
    text('link', event && event.link ? event.link + ' (J' + (event.joint + 1) + ')' : '--');
    text('torques', arm.torques.map(function (value) { return fixed(value); }).join(' / ') + ' N m' +
        (control1 && control1.saturated ? ' (at a limit)' : ''));
    const padText = pads.map(function (pad) { return pad.force.toFixed(1) + ' N (peak ' + pad.peak.toFixed(0) + ')'; }).join(', ');
    text('pad-force', padText || '--');
    text('push-force', control1 && control1.push ? control1.push.map(function (v) { return fixed(v, 0); }).join(' / ') + ' N' : '--');
    text('estimate', control1 && control1.estimate ? control1.estimate.map(function (v) { return fixed(v); }).join(' / ') + ' N' : '--');
    const index = DEMO_SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    text('hud-stage', autoDemo ? 'Stage ' + (index + 1) + ' of ' + DEMO_SCENARIOS.length + ': ' + scenarioSettings().name
        : task.busy ? scenarioSettings().name : 'Your settings');
    text('hud-say', task.state === 'FAILED' ? 'Failed: ' + task.failure + '.'
        : autoDemo || task.busy ? scenarioSettings().say : 'Choose a scenario and run its program.');
    text('hud-share', (most * 100).toFixed(0) + '%');
    text('hud-event', event ? (event.link ? event.link : 'collision') + (event.delay !== null ? ', ' + (event.delay * 1000).toFixed(0) + ' ms' : '') : 'none');
    const strongest = pads.reduce(function (best, pad) { return Math.max(best, pad.force); }, 0);
    text('hud-force', pads.length ? strongest.toFixed(strongest < 99.5 ? 1 : 0) + ' N' : '--');
    text('time', (physicsTicks * TIME_STEP).toFixed(1) + ' s');
    document.getElementById('run').disabled = autoDemo || task.busy;
    for (const id of ['threshold', 'gain', 'sweep', 'coriolis']) {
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
    return arm.bodies.map(function (body) { return body.aggregate; }).concat(fixtures);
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
    arm.constraints.forEach(function (constraint) { constraint.dispose(); });
    pads.forEach(function (pad) { pad.slide.dispose(); });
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
    set('threshold', settings.thresholdScale, settings.thresholdScale.toFixed(2) + ' x');
    set('gain', settings.gain, settings.gain.toFixed(0) + ' 1/s');
    set('sweep', settings.sweepSeconds, settings.sweepSeconds.toFixed(1) + ' s');
    document.getElementById('coriolis').checked = settings.coriolis;
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('shapes').checked = shapesVisible;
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
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
    });
    // The observer and the program take the settings when the scene is made.
    document.getElementById('threshold').addEventListener('input', function (event) {
        settings.thresholdScale = Number(event.target.value);
        syncSliders();
    });
    document.getElementById('gain').addEventListener('input', function (event) {
        settings.gain = Number(event.target.value);
        observer.gain = observer.gain.map(function () { return settings.gain; });
        syncSliders();
    });
    document.getElementById('sweep').addEventListener('input', function (event) {
        settings.sweepSeconds = Number(event.target.value);
        syncSliders();
    });
    document.getElementById('coriolis').addEventListener('change', function (event) {
        settings.coriolis = event.target.checked;
        observer.coriolis = settings.coriolis;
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
