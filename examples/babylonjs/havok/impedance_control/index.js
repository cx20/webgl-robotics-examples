// The controller and Havok step 960 times a second, four times as often as
// in the other samples: a torque controller has to be faster than the spring
// that it makes.
const TIME_STEP = 1 / 960;
const DEG = Math.PI / 180;
const JOINT_SPECS = ArmModel.joints;
const TORQUE_LIMITS = JOINT_SPECS.map(function (spec) { return spec.torque; });
const P = ImpedancePrograms;
// Position control, as in the other samples: velocity command = command
// rate + gain * angle error, executed by the velocity motor of Havok.
const JOINT_GAIN = 6;
const JOINT_MAX_SPEED = 2.5;
// The arm shakes when its tool is faster than this (m/s), when a joint turns
// faster than this (rad/s), or when the torques of a program have been at
// their limits for longer than this (s).
const SHAKING = { tool: 3, joint: 20, saturated: 0.2 };
// The reading of the plate is smoothed with this time constant (s).
const PLATE_FILTER = 0.05;
// The joint rates are smoothed with this time constant (s).
const RATE_FILTER = 0.004;
const OBSTACLE_GROUP = 64;
// The gravity of the Havok world is this many times weaker than gravity, and
// every body takes it this many times over (see createScene).
const GRAVITY_SCALE = 1e6;
// The lines of the collision shapes are drawn at this share of their colour.
const SHAPE_ALPHA = 0.3;
// The arrow of a push is this long for every newton (m), and never shorter
// than `least`; `head` is the length of its head.
const ARROW = { scale: 0.02, least: 0.18, head: 0.1 };
// The spring that is drawn between the tool and its target: a coil of this
// radius with this many turns, hidden when it is shorter than `least` (m).
const COIL = { radius: 0.036, wire: 0.0035, turns: 5, points: 120, least: 0.004 };
// The bar beside the plate that shows what the plate weighs: it stands on a
// post as high as the plate and is `scale` m high for every newton. Above
// `high` newtons it is red.
const GAUGE = { x: -1.48, z: -0.56, width: 0.09, scale: 0.0025, least: 0.004, high: 100 };
const DEMO_START_SECONDS = 0.5;
const DEMO_PAUSE_SECONDS = 2.5;
const DEFAULTS = { stiffness: 400, ratio: 1 };
const SCENARIOS = [
    { key: 'float', name: 'Float', program: P.float,
        say: 'No spring: a push moves the tool, and it stays where it is left.',
        label: 'Stage 1: float. The torques hold the arm against gravity, and a damper of 40 N s/m slows the tool. A push of 4 N moves it at 0.1 m/s, and it stays where it is left.' },
    { key: 'spring', name: 'Spring', program: P.spring,
        say: 'A push of 20 N: a soft spring gives way by 100 mm, a stiff one by 10 mm.',
        label: 'Stage 2: spring. A push of 20 N moves the tool by 20 N / stiffness: 100 mm with 200 N/m along X, along Z and down, 10 mm with 2000 N/m.' },
    { key: 'touch', name: 'Touch', program: P.touch,
        say: 'On the plate the spring sets the force: 15 N when it is soft, 82 N when it is stiff.',
        label: 'Stage 3: touch. The target goes 30 mm into the plate. The tool stops on the plate, and the plate weighs stiffness x the distance to the target.' },
    { key: 'wipe', name: 'Wipe', program: P.wipe,
        say: 'The tool keeps its force of 28 N while it wipes across the plate.',
        label: 'Stage 4: wipe. The target is 20 mm inside the plate, so the tool presses with 28 N while it is drawn 0.3 m across.' },
    { key: 'position', name: 'Position control', program: P.position,
        say: 'Without the spring: position control presses as hard as the motors can.',
        label: 'Stage 5: position control. The same 30 mm with the joints driven in position: the arm presses as hard as its motors can.' },
    { key: 'too-stiff', name: 'Too stiff', program: function () { return P.tooStiff(TOO_STIFF); },
        say: 'A spring that is too stiff makes the arm shake.',
        label: 'Stage 6: too stiff. A spring of 20000 N/m asks for a damping of 500 N s/m across the arm. Above about 300 N s/m the joints of Havok no longer follow, and the arm shakes.' }
];
// The stiffness of the last stage (N/m).
const TOO_STIFF = 20000;

let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let physicsViewer;
let arm;
let plate;
let fixtures;
let task;
let scenario = 'float';
let autoDemo = true;
let paused = false;
let shapesVisible = true;
let physicsTicks = 0;
let demoWait = 0;
let resetPending = false;
// Programs of the Auto Demo that ended well and badly, since the last Reset.
let runs = { done: 0, failed: 0 };
let mode;
let gains;
let ratio;
let target;
let move;
let push;
let manual;
let command;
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

// The boxes and cylinders of this sample are convex hulls, as in the Pick
// and Place sample; a cylinder is a prism of 16 sides. The body keeps the
// mass properties of the box or the cylinder.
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
// arm model. The bodies have no damping of their own: what slows the arm is
// what the controller asks for.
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
        return { name: body.name, group: body.group, mesh: mesh, aggregate: aggregate };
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
        constraint.setAxisMotorType(A.ANGULAR_X, BABYLON.PhysicsConstraintMotorType.VELOCITY);
        constraint.setAxisMotorMaxForce(A.ANGULAR_X, 0);
        constraint.setAxisMotorTarget(A.ANGULAR_X, 0);
        constraints.push(constraint);
        return { spec, constraint, parent, child, axis, motorAxis: A.ANGULAR_X, torque: 0 };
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
    return { bodies: bodies, joints: joints, constraints: constraints, tool: byName('tool-flange') };
}

// The plate that weighs what presses on it. It is a body that slides up and
// down on a joint. A spring carries it: a force of stiffness * how far it is
// pressed down, less a damping, which control() puts on the body in every
// step. What presses on the plate is the force of that spring less the
// weight of the plate.
function createPlate(currentScene, shadow) {
    const A = BABYLON.PhysicsConstraintAxis;
    const size = P.plate.size;
    const center = toVector(P.plate.center);
    const stand = BABYLON.MeshBuilder.CreateBox('plate-stand', { width: size[0] * 0.5, height: center.y - 0.06, depth: size[2] * 0.5 }, currentScene);
    stand.position.set(center.x, (center.y - 0.06) / 2, center.z);
    stand.rotationQuaternion = BABYLON.Quaternion.Identity();
    stand.material = material('plate-stand-material', '#5f6b7a', currentScene);
    shadow.addShadowCaster(stand);
    const standAggregate = hullAggregate(stand, false, { mass: 0, friction: 0.5, restitution: 0 }, currentScene);
    standAggregate.shape.filterMembershipMask = OBSTACLE_GROUP;
    standAggregate.shape.filterCollideMask = 0x3f;
    const mesh = BABYLON.MeshBuilder.CreateBox('plate', { width: size[0], height: size[1], depth: size[2] }, currentScene);
    mesh.position.copyFrom(center);
    mesh.rotationQuaternion = BABYLON.Quaternion.Identity();
    mesh.material = material('plate-material', '#2f8f5b', currentScene);
    shadow.addShadowCaster(mesh);
    const aggregate = hullAggregate(mesh, false, { mass: P.plate.mass, friction: 0.4, restitution: 0 }, currentScene);
    aggregate.shape.filterMembershipMask = OBSTACLE_GROUP;
    aggregate.shape.filterCollideMask = 0x3f;
    aggregate.body.setLinearDamping(0);
    currentScene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(aggregate.body,
        BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
    const slide = new BABYLON.Physics6DoFConstraint({
        pivotA: localPoint(stand, center), pivotB: BABYLON.Vector3.Zero(),
        axisA: BABYLON.Axis.X, axisB: BABYLON.Axis.X, perpAxisA: BABYLON.Axis.Y, perpAxisB: BABYLON.Axis.Y, collision: false
    }, [
        { axis: A.LINEAR_X, minLimit: 0, maxLimit: 0 },
        { axis: A.LINEAR_Y, minLimit: -P.plate.travel, maxLimit: P.plate.travel },
        { axis: A.LINEAR_Z, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_X, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
    ], currentScene);
    stand.physicsBody.addConstraint(mesh.physicsBody, slide);
    return { mesh: mesh, aggregate: aggregate, stand: standAggregate, slide: slide, force: 0, raw: 0 };
}

function freshStats() {
    return { marks: {}, watch: null, watched: {}, torqueShare: 0, saturated: 0, fastest: 0 };
}

function createScene() {
    const currentScene = new BABYLON.Scene(engine);
    currentScene.clearColor = new BABYLON.Color4(0.97, 0.98, 0.99, 1);
    // Havok slows every body that hangs in a joint and moves slower than
    // about 0.1 m/s: step by step it takes 0.021 of the gravity of its world
    // from the speed of the body, until the body stands. A box that turns at
    // 0.1 rad/s on a hinge 0.3 m from its centre stands within 0.2 s, and an
    // arm that is driven by torques sticks as if its joints had friction. So
    // the world of this sample has a millionth of gravity, and every body
    // takes it a million times over (hullAggregate): the bodies weigh what
    // they did, and what Havok takes from their speed is a millionth.
    currentScene.enablePhysics(new BABYLON.Vector3(0, -ArmDynamics.G / GRAVITY_SCALE, 0), new BABYLON.HavokPlugin(false, havok));
    currentScene.getPhysicsEngine().setTimeStep(TIME_STEP);
    currentScene.getPhysicsEngine().setSubTimeStep(TIME_STEP * 1000);
    const camera = new BABYLON.ArcRotateCamera('camera', -1.3, 1.22,
        3.0, new BABYLON.Vector3(-1.0, 0.95, 0), currentScene);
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
    ground.material = material('floor-material', '#636b76', currentScene);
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

    mode = 'impedance';
    ratio = DEFAULTS.ratio;
    gains = { stiffness: DEFAULTS.stiffness, damping: dampingFor(DEFAULTS.stiffness, DEFAULTS.ratio), turn: P.turn };
    target = { position: P.home.slice(), rotation: ArmModel.forward(ArmModel.down(P.home[0], P.home[1], P.home[2])).rotation,
        velocity: [0, 0, 0] };
    move = null;
    push = [0, 0, 0];
    manual = { push: [0, 0, 0], height: 0 };
    command = null;
    control1 = null;
    stats = freshStats();
    arm = createArm(currentScene, shadow, ArmModel.down(P.home[0], P.home[1], P.home[2]));
    plate = createPlate(currentScene, shadow);
    fixtures = [groundAggregate, plate.stand, plate.aggregate];

    display = createDisplay(currentScene);

    task = new ImpedanceTask({ begin: beginStep, finish: finishStep, trouble: stepTrouble, mark: markStep, ended: programEnded });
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

// What the controller reads of the joints, as encoders give it: the angles,
// and the rates (rad/s) as the change of the angles from step to step, behind
// a low-pass filter.
//
// Two things of Havok stand behind this. The angular velocity that Havok has
// for a body cannot be used for the rate: a body that hangs in a joint under
// load has one while it is at rest (0.07 rad/s for the wrist yaw link of this
// arm), because each step corrects what the joint gave in the step before.
// And the joints of Havok do not pass a torque on to the whole arm in a step:
// in the step after a torque on the base joint only the rotating base turns,
// 14 times as fast as the whole arm would, and the rest follows over the
// next five steps. A damping that answers the rate of single steps works
// against that light body alone and makes the arm shake; the filter leaves
// it the motion of the arm as a whole.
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

function setMode(value) {
    mode = value;
    const A = BABYLON.PhysicsConstraintAxis;
    for (const joint of arm.joints) {
        // In impedance control the motors of Havok are switched off.
        joint.constraint.setAxisMotorMaxForce(A.ANGULAR_X, value === 'position' ? joint.spec.torque : 0);
        joint.constraint.setAxisMotorTarget(A.ANGULAR_X, 0);
        joint.torque = 0;
    }
    command = value === 'position' ? measuredAngles() : null;
}

// The damping along X, Y and Z that gives a spring a damping ratio.
function dampingFor(stiffness, dampingRatio) {
    return P.toolMass.map(function (mass) {
        return ImpedanceController.damping(stiffness, dampingRatio, mass);
    });
}

function setStiffness(stiffness, dampingRatio, damping) {
    ratio = dampingRatio === undefined ? ratio : dampingRatio;
    gains.stiffness = stiffness;
    gains.damping = damping !== undefined ? damping.slice() : dampingFor(stiffness, ratio);
}

// The task asks for a step to be started.
function beginStep(step) {
    if (step.op === 'gain') {
        setStiffness(step.stiffness, step.ratio, step.damping);
    } else if (step.op === 'mode') {
        setMode(step.mode);
    } else if (step.op === 'move') {
        move = { from: target.position.slice(), to: step.to.slice(), seconds: step.seconds, elapsed: 0 };
    } else if (step.op === 'push') {
        push = step.force.slice();
    }
    if (step.watch) {
        stats.watch = { least: Infinity, most: -Infinity, sum: 0, count: 0, drag: 0 };
    }
}

function finishStep(step) {
    if (step.op === 'push') {
        push = [0, 0, 0];
    }
    if (step.watch && stats.watch) {
        stats.watched = Object.assign({ mean: stats.watch.sum / Math.max(1, stats.watch.count) }, stats.watch);
        stats.watch = null;
    }
}

function stepTrouble() {
    return control1 && (control1.speed > SHAKING.tool || control1.rate > SHAKING.joint ||
        stats.saturated * TIME_STEP > SHAKING.saturated) ? 'The arm shakes' : '';
}

// What is measured at a mark of the program.
function markStep(step) {
    const tool = physicalTool();
    stats.marks[step.name] = {
        seconds: task.seconds,
        stiffness: gains.stiffness,
        damping: gains.damping.slice(),
        target: target.position.slice(),
        tool: tool.asArray(),
        // How far the tool is from its target, as the joints have it.
        offset: control1.offset.slice(),
        speed: control1.speed,
        plateForce: plate.force,
        plateRaw: plate.raw,
        torques: arm.joints.map(function (joint) { return joint.torque; })
    };
}

function programEnded(state) {
    push = [0, 0, 0];
    move = null;
    if (autoDemo) {
        runs[state === 'DONE' ? 'done' : 'failed']++;
    }
}

function runProgram() {
    stats = freshStats();
    task.run(scenarioSettings().program());
}

function smootherstep(value) {
    const x = BABYLON.Scalar.Clamp(value, 0, 1);
    return x * x * x * (x * (6 * x - 15) + 10);
}

// The spring of the plate, and what the plate weighs.
function updatePlate(dt) {
    const body = plate.aggregate.body;
    const pressed = P.plate.center[1] - plate.mesh.position.y;
    // The speed of the plate from where it was a step ago: the velocity that
    // Havok has for it is not zero while it rests (3.8 mm/s downward).
    const speed = plate.pressed === undefined ? 0 : -(pressed - plate.pressed) / dt;
    plate.pressed = pressed;
    body.applyForce(new BABYLON.Vector3(0, P.plate.stiffness * pressed - P.plate.damping * speed, 0), plate.mesh.position);
    plate.raw = P.plate.stiffness * pressed - P.plate.mass * ArmDynamics.G;
    plate.force += (plate.raw - plate.force) * Math.min(1, dt / PLATE_FILTER);
}

// One step of the controller, before each step of Havok.
function control(dt) {
    const joints = readJoints(dt);
    const angles = joints.angles;
    const rates = joints.rates;
    const state = ImpedanceController.toolState(angles, rates);
    if (autoDemo && task.state === 'IDLE' && physicsTicks * TIME_STEP >= DEMO_START_SECONDS) {
        runProgram();
    }
    task.update(dt);
    // The target: on its line while a move is on, and where the sliders
    // put it when no program runs.
    const before = target.position.slice();
    if (move) {
        move.elapsed = Math.min(move.seconds, move.elapsed + dt);
        const blend = smootherstep(move.elapsed / move.seconds);
        target.position = move.from.map(function (value, k) { return value + (move.to[k] - value) * blend; });
        if (move.elapsed >= move.seconds) {
            move = null;
        }
    } else if (!task.busy && !autoDemo) {
        target.position = [P.home[0], P.home[1] + manual.height, P.home[2]];
    }
    target.velocity = target.position.map(function (value, k) { return (value - before[k]) / dt; });
    const force = task.busy ? push : autoDemo ? [0, 0, 0] : manual.push;
    if (force[0] || force[1] || force[2]) {
        arm.tool.physicsBody.applyForce(toVector(force), physicalTool());
    }
    let wrench = [0, 0, 0, 0, 0, 0];
    let result = null;
    if (mode === 'impedance') {
        wrench = ImpedanceController.wrench(state, target, gains);
        result = ImpedanceController.torques(angles, wrench, TORQUE_LIMITS);
        arm.joints.forEach(function (joint, i) { applyTorque(joint, result.torques[i], dt); });
    } else {
        // Position control: the joint angles of the target pose are commanded.
        const wanted = ArmModel.down(target.position[0], target.position[1], target.position[2]);
        arm.joints.forEach(function (joint, i) {
            const rate = (wanted[i] - command[i]) / dt;
            command[i] = wanted[i];
            const velocity = BABYLON.Scalar.Clamp(rate * DEG + JOINT_GAIN * (command[i] - angles[i]) * DEG,
                -JOINT_MAX_SPEED, JOINT_MAX_SPEED);
            joint.constraint.setAxisMotorTarget(joint.motorAxis, velocity);
        });
    }
    updatePlate(dt);
    const offset = state.position.map(function (value, k) { return value - target.position[k]; });
    control1 = {
        state: state, wrench: wrench, offset: offset, push: force,
        distance: Math.hypot(offset[0], offset[1], offset[2]),
        speed: Math.hypot(state.velocity[0], state.velocity[1], state.velocity[2]),
        rate: Math.max.apply(null, rates.map(Math.abs)),
        gravity: result ? result.gravity : ArmDynamics.gravity(angles),
        saturated: Boolean(result && result.saturated)
    };
    stats.fastest = Math.max(stats.fastest, control1.speed);
    if (result) {
        stats.torqueShare = Math.max(stats.torqueShare, Math.max.apply(null, result.torques.map(function (torque, i) {
            return Math.abs(torque) / TORQUE_LIMITS[i];
        })));
        stats.saturated += result.saturated ? 1 : 0;
    }
    if (stats.watch) {
        stats.watch.least = Math.min(stats.watch.least, plate.force);
        stats.watch.most = Math.max(stats.watch.most, plate.force);
        stats.watch.sum += plate.force;
        stats.watch.count++;
        stats.watch.drag = Math.max(stats.watch.drag, Math.hypot(offset[0], offset[2]));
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
    const index = SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    scenario = SCENARIOS[(index + 1) % SCENARIOS.length].key;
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

// The points of a coil spring from one point to another. Its ends run out
// on the line between the two points.
function coilPoints(from, to) {
    const along = to.subtract(from);
    const length = along.length();
    if (length > 1e-9) {
        along.scaleInPlace(1 / length);
    } else {
        along.copyFrom(BABYLON.Axis.Y);
    }
    const side = BABYLON.Vector3.Cross(along, Math.abs(along.y) > 0.9 ? BABYLON.Axis.X : BABYLON.Axis.Y).normalize();
    const other = BABYLON.Vector3.Cross(along, side);
    const points = [];
    for (let i = 0; i <= COIL.points; i++) {
        const share = i / COIL.points;
        const radius = COIL.radius * Math.min(1, share / 0.08, (1 - share) / 0.08);
        const angle = share * COIL.turns * 2 * Math.PI;
        points.push(from.add(along.scale(length * share)).add(side.scale(radius * Math.cos(angle)))
            .add(other.scale(radius * Math.sin(angle))));
    }
    return points;
}

// What is drawn to show the spring and the forces. None of it is a body of
// Havok. The tool point is inside the hand, so the spring, the target and the
// push are drawn over the arm, and the tool point and the signs over those.
function createDisplay(currentScene) {
    const result = {};
    const drawn = function (mesh, group) {
        mesh.isPickable = false;
        mesh.renderingGroupId = group;
        return mesh;
    };
    const rose = unlit('spring-material', '#e11d48', currentScene);
    const blue = unlit('push-material', '#1d4ed8', currentScene);
    result.target = drawn(BABYLON.MeshBuilder.CreateSphere('target-marker', { diameter: 0.046, segments: 16 }, currentScene), 1);
    result.target.material = rose;
    result.tool = drawn(BABYLON.MeshBuilder.CreateSphere('tool-marker', { diameter: 0.034, segments: 16 }, currentScene), 2);
    result.tool.material = unlit('tool-marker-material', '#111827', currentScene);
    // The spring between the tool point and its target.
    result.spring = drawn(BABYLON.MeshBuilder.CreateTube('spring-coil', {
        path: coilPoints(BABYLON.Vector3.Zero(), new BABYLON.Vector3(0, 0.1, 0)), radius: COIL.wire, tessellation: 8,
        cap: BABYLON.Mesh.CAP_ALL, updatable: true
    }, currentScene), 1);
    result.spring.material = rose;
    result.spring.alwaysSelectAsActiveMesh = true;
    // The arrow of a push: it starts on the tool point and points along +Y of
    // its node, away from the spring that holds against it.
    const node = new BABYLON.TransformNode('push-arrow', currentScene);
    node.rotationQuaternion = BABYLON.Quaternion.Identity();
    const head = drawn(BABYLON.MeshBuilder.CreateCylinder('push-head',
        { height: ARROW.head, diameterTop: 0, diameterBottom: 0.09, tessellation: 24 }, currentScene), 1);
    head.material = blue;
    head.parent = node;
    const shaft = drawn(BABYLON.MeshBuilder.CreateCylinder('push-shaft', { height: 1, diameter: 0.035, tessellation: 16 }, currentScene), 1);
    shaft.material = blue;
    shaft.parent = node;
    result.push = { node: node, shaft: shaft, head: head };
    result.pushSign = createSign('push-sign', currentScene);
    // What the plate weighs: a bar on a post beside the plate.
    const top = P.plate.center[1] + P.plate.size[1] / 2;
    const post = BABYLON.MeshBuilder.CreateBox('gauge-post', { width: GAUGE.width * 0.4, height: top, depth: GAUGE.width * 0.4 }, currentScene);
    post.position.set(GAUGE.x, top / 2, GAUGE.z);
    post.material = material('gauge-post-material', '#5f6b7a', currentScene);
    post.isPickable = false;
    const foot = BABYLON.MeshBuilder.CreateBox('gauge-foot', { width: GAUGE.width * 1.6, height: 0.012, depth: GAUGE.width * 1.6 }, currentScene);
    foot.position.set(GAUGE.x, top - 0.006, GAUGE.z);
    foot.material = post.material;
    foot.isPickable = false;
    result.bar = BABYLON.MeshBuilder.CreateBox('gauge-bar', { width: GAUGE.width, height: 1, depth: GAUGE.width }, currentScene);
    result.bar.isPickable = false;
    result.bar.position.set(GAUGE.x, top, GAUGE.z);
    result.barLow = unlit('gauge-low-material', '#f59e0b', currentScene);
    result.barHigh = unlit('gauge-high-material', '#dc2626', currentScene);
    result.barBase = top;
    result.plateSign = createSign('plate-sign', currentScene);
    result.plateSign.mesh.position.set(GAUGE.x, top, GAUGE.z);
    return result;
}

// The spring, the push and what the plate weighs, as they are now.
function updateDisplay(tool) {
    const goal = toVector(target.position);
    display.target.position.copyFrom(goal);
    display.tool.position.copyFrom(tool);
    // In position control there is no spring to draw.
    const stretched = mode === 'impedance' && gains.stiffness > 0 && BABYLON.Vector3.Distance(tool, goal) > COIL.least;
    display.spring.setEnabled(stretched);
    if (stretched) {
        BABYLON.MeshBuilder.CreateTube('spring-coil', { path: coilPoints(tool, goal), radius: COIL.wire, instance: display.spring });
    }
    const force = control1 ? control1.push : [0, 0, 0];
    const size = Math.hypot(force[0], force[1], force[2]);
    display.push.node.setEnabled(size > 1e-9);
    display.pushSign.mesh.setEnabled(size > 1e-9);
    if (size > 1e-9) {
        const direction = toVector(force).scale(1 / size);
        const length = Math.max(ARROW.least, size * ARROW.scale);
        display.push.node.position.copyFrom(tool);
        BABYLON.Quaternion.FromUnitVectorsToRef(BABYLON.Axis.Y, direction, display.push.node.rotationQuaternion);
        display.push.shaft.scaling.y = length - ARROW.head;
        display.push.shaft.position.y = (length - ARROW.head) / 2;
        display.push.head.position.y = length - ARROW.head / 2;
        display.pushSign.mesh.position.copyFrom(tool.add(direction.scale(length + 0.16)));
        writeSign(display.pushSign, 'push', size.toFixed(0) + ' N', '#1d4ed8');
    }
    const weight = Math.max(0, plate.force);
    const height = Math.max(GAUGE.least, weight * GAUGE.scale);
    display.bar.scaling.y = height;
    display.bar.position.y = display.barBase + height / 2;
    display.bar.material = weight > GAUGE.high ? display.barHigh : display.barLow;
    display.plateSign.mesh.position.y = display.barBase + height + 0.13;
    writeSign(display.plateSign, 'on the plate', weight.toFixed(weight < 99.95 ? 1 : 0) + ' N', weight > GAUGE.high ? '#dc2626' : '#f59e0b');
}

function updateReadouts() {
    const tool = physicalTool();
    updateDisplay(tool);
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    // A number with one digit after the point, and no "-0.0".
    const fixed = function (value) {
        return (Math.abs(value) < 0.05 ? 0 : value).toFixed(1);
    };
    text('demo-stage', autoDemo ? scenarioSettings().label : 'Auto Demo is off: move the sliders, or run the program of a scenario.');
    text('program-step', task.step ? (task.index + 1) + ' / ' + task.program.length + ': ' + task.step.label
        : task.state === 'DONE' ? 'done' : task.state === 'FAILED' ? 'failed' : '--');
    text('result', task.state === 'FAILED' ? 'FAILED: ' + task.failure
        : task.state === 'DONE' ? 'Done in ' + task.seconds.toFixed(1) + ' s' : task.busy ? 'running' : '--');
    text('counts', runs.done + ' / ' + runs.failed);
    text('mode', mode === 'impedance' ? 'impedance: torques' : 'position: velocity motors');
    text('gains', mode === 'impedance'
        ? gains.stiffness.toFixed(0) + ' N/m, ' + gains.damping.map(function (value) {
            return value.toFixed(0);
        }).join(' / ') + ' N s/m' : '--');
    if (control1) {
        const offset = control1.offset;
        text('offset', (control1.distance * 1000).toFixed(1) + ' mm (' + offset.map(function (value) {
            return fixed(value * 1000);
        }).join(' / ') + ')');
        text('spring-force', mode === 'impedance'
            ? Math.hypot(control1.wrench[0], control1.wrench[1], control1.wrench[2]).toFixed(1) + ' N' : '--');
        text('push-force', control1.push.map(function (value) { return value.toFixed(0); }).join(' / ') + ' N');
        text('gravity', control1.gravity.map(fixed).join(' / ') + ' N m');
        text('torques', mode === 'impedance'
            ? arm.joints.map(function (joint) { return fixed(joint.torque); }).join(' / ') + ' N m' +
                (control1.saturated ? ' (at a limit)' : '') : '--');
    }
    text('plate-force', fixed(plate.force) + ' N');
    // The same in large, over the picture.
    const stage = SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    text('hud-stage', autoDemo ? 'Stage ' + (stage + 1) + ' of ' + SCENARIOS.length + ': ' + scenarioSettings().name
        : task.busy ? scenarioSettings().name : 'Your settings');
    text('hud-say', task.state === 'FAILED' ? 'Failed: ' + task.failure + '.'
        : autoDemo || task.busy ? scenarioSettings().say : 'Push the tool with the sliders, or lower the target onto the plate.');
    text('hud-offset', control1 ? (control1.distance * 1000).toFixed(0) + ' mm' : '--');
    text('hud-force', fixed(Math.max(0, plate.force)) + ' N');
    text('time', (physicsTicks * TIME_STEP).toFixed(1) + ' s');
    document.getElementById('run').disabled = autoDemo || task.busy;
    for (const id of ['stiffness', 'ratio', 'push-x', 'push-y', 'push-z', 'height']) {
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
    plate.slide.dispose();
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
    set('stiffness', gains.stiffness, gains.stiffness.toFixed(0) + ' N/m');
    set('ratio', ratio, ratio.toFixed(2));
    set('push-x', manual.push[0], manual.push[0].toFixed(0) + ' N');
    set('push-y', manual.push[1], manual.push[1].toFixed(0) + ' N');
    set('push-z', manual.push[2], manual.push[2].toFixed(0) + ' N');
    set('height', manual.height * 1000, (manual.height * 1000).toFixed(0) + ' mm');
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('shapes').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    syncSliders();
    setDemo(autoDemo);
    setPhysicsShapes(true);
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
    document.getElementById('stiffness').addEventListener('input', function (event) {
        setStiffness(Number(event.target.value));
        syncSliders();
    });
    document.getElementById('ratio').addEventListener('input', function (event) {
        setStiffness(gains.stiffness, Number(event.target.value));
        syncSliders();
    });
    ['push-x', 'push-y', 'push-z'].forEach(function (id, k) {
        document.getElementById(id).addEventListener('input', function (event) {
            manual.push[k] = Number(event.target.value);
            syncSliders();
        });
    });
    document.getElementById('height').addEventListener('input', function (event) {
        manual.height = Number(event.target.value) / 1000;
        syncSliders();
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
