const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const L = DualArmLayout;
const M = CooperativeMotion;
// The joints of both arms: the arm of the Pick and Place sample.
const JOINT_SPECS = [
    { name: 'J1', min: -150, max: 150, torque: 160, speed: 45, color: '#387ace', axis: 'y' },
    { name: 'J2', min: -80, max: 80, torque: 320, speed: 40, color: '#e89538', axis: 'z' },
    { name: 'J3', min: -135, max: 135, torque: 300, speed: 45, color: '#20a69a', axis: 'z' },
    { name: 'J4', min: -170, max: 170, torque: 60, speed: 60, color: '#7356c5', axis: 'y' },
    { name: 'J5', min: -120, max: 120, torque: 80, speed: 60, color: '#d14f7f', axis: 'z' },
    { name: 'J6', min: -170, max: 170, torque: 30, speed: 75, color: '#c77f16', axis: 'y' }
];
const GRIPPER_MIN_OPENING = 0.20;
const GRIPPER_MAX_OPENING = 0.58;
// Fastest opening change, speed of one finger, and how quickly the opening
// command follows a new target (critically damped, rad/s).
const GRIPPER_OPENING_SPEED = 0.24;
const GRIPPER_FINGER_SPEED = 0.12;
const GRIPPER_RESPONSE = 12;
const FINGER_GAIN = 10;
// Virtual spring-damper that keeps a squeezed object centred between the
// fingers, like the synchronising mechanism of a real parallel gripper.
const CENTER_STIFFNESS = 3000;
const CENTER_DAMPING = 40;
const CONTACT_HOLD_TICKS = 4;
// A thing slips while it moves between the fingers faster than this (m/s).
// The speed is smoothed with the time constant SLIP_FILTER (s).
const SLIP_SPEED = 0.02;
const SLIP_FILTER = 0.05;
// A grip counts as taken when both fingers have touched the thing for this
// long without it slipping (s), and as lost when a finger has not touched it
// for LOST_SECONDS.
const STEADY_SECONDS = 0.25;
const LOST_SECONDS = 0.2;
// A thing that has turned between the fingers by more than this (deg) is no
// longer held as it was grasped.
const TURN_LIMIT = 8;
// The bar is weighed for this long (s).
const WEIGH_SECONDS = 0.5;
// Joint servo: velocity command = command rate + gain * angle error, executed
// by the torque-limited Havok velocity motor.
const JOINT_GAIN = 6;
const JOINT_MAX_SPEED = 2.5;
const LINEAR_ACCELERATION = 1.0;
const ANGULAR_SPEED = 60;
const MOVE_MIN_SECONDS = 0.4;
// A tool has arrived when it is this close to its command and this slow.
const ARRIVED = { distance: 0.025, speed: 0.02 };
// IK settings for following a tool path from the previous command.
const TRACKING_IK = {
    maxIterations: 12,
    damping: 0.05,
    maxStepDegrees: 5,
    positionTolerance: 0.00002,
    orientationTolerance: 0.002 * DEG,
    multiStart: false
};
const START_IK = {
    maxIterations: 200,
    damping: 0.05,
    maxStepDegrees: 10,
    positionTolerance: 0.00001,
    orientationTolerance: 0.001 * DEG,
    multiStart: false
};
const GROUP = { world: 1, armA: 2, armB: 4, fingersA: 8, fingersB: 16, object: 32 };
// The lines of the collision shapes are drawn at this share of their colour.
const SHAPE_ALPHA = 0.3;
const DEMO_START_SECONDS = 1;
const DEMO_PAUSE_SECONDS = 3;
// Havok takes speed from what moves slowly in a joint or a contact, in
// proportion to the gravity of its world: a push has to overcome that before
// the bar moves. In the scenarios where the arms give way, the gravity of the
// world is this many times weaker, and every body takes it as many times over,
// as in the Impedance Control sample. The weights stay what they are.
const GRAVITY_SCALE = 1e6;
// The arrow of a push is this long for every newton (m), and never shorter
// than `least` (m).
const ARROW = { scale: 0.02, least: 0.18, head: 0.1 };
const SCENARIOS = [
    { key: 'handover', name: 'Handover', lag: 0,
        label: 'Stage 1: handover. Arm A gives the baton to arm B in the air.' },
    { key: 'carry', name: 'Carry together', lag: 0,
        label: 'Stage 2: carry together. Both arms lift, carry, turn and tilt the bar.' },
    { key: 'one-arm', name: 'One arm alone', lag: 0,
        label: 'Stage 3: one arm alone. Arm A lifts one end, and the bar turns in its grip.' },
    { key: 'out-of-sync', name: 'Out of sync', lag: 0.3,
        label: 'Stage 4: out of sync. Arm B follows the plan 0.3 s late.' },
    { key: 'pull-apart', name: 'Pull apart', lag: 0,
        label: 'Stage 5: pull apart. The grippers are asked to be 60 mm farther apart than their grasps.' },
    { key: 'pull-yield', name: 'Pull apart, giving way', lag: 0, yields: true,
        label: 'Stage 6: pull apart, giving way. The hands feel the pull and give way to it.' },
    { key: 'late-yield', name: 'Out of sync, giving way', lag: 0.3, yields: true,
        label: 'Stage 7: out of sync, giving way. Arm B is 0.3 s late, and the hands give way to each other.' },
    { key: 'push', name: 'Push the bar', lag: 0, yields: true,
        label: 'Stage 8: push the bar. The arms feel the push and give way like a spring.' },
    // Not in the Auto Demo.
    { key: 'hand', name: 'Push it yourself', lag: 0, yields: true, demo: false,
        label: 'Push it yourself: the arms hold the bar for 60 s and give way to the push of the sliders.' }
];

let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let physicsViewer;
let arms;
let objects;
let fixtures;
let task;
let scenario = 'handover';
let autoDemo = true;
let paused = false;
let shapesVisible = true;
let physicsTicks = 0;
let demoWait = 0;
let resetPending = false;
// Programs of the Auto Demo that ended well and badly, since the last Reset.
let runs = { done: 0, failed: 0 };
let gripForce = 35;
let barMass = L.bar.mass;
let lag = 0;
// Of the spring that the bar as a whole hangs on, when it gives way (N/m).
let stiffness = 200;
// The pose that the plan has for the bar, and its move to the next one.
let barPlan;
let barMotion;
let armsTouch;
let stats;
// How the arms give way to forces, the push on the bar ({ force, along }: how
// far from the middle of the bar), and the readings while the bar is weighed.
let yielding;
let push = null;
let programPush = null;
let weighing;
// The push that the sliders ask for (N).
let handPush = [0, 0, 0];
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
    result.specularColor.set(0.18, 0.18, 0.18);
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

function axisVector(axis) {
    return { x: BABYLON.Axis.X, y: BABYLON.Axis.Y, z: BABYLON.Axis.Z }[axis].clone();
}

function toVector(point) {
    return new BABYLON.Vector3(point.x, point.y, point.z);
}

function toQuaternion(rotation) {
    return new BABYLON.Quaternion(rotation.x, rotation.y, rotation.z, rotation.w);
}

// A pose of plain numbers as a pose of Babylon.js.
function toPose(pose) {
    return { position: toVector(pose.position), rotation: toQuaternion(pose.rotation) };
}

function quaternionAngle(a, b) {
    const dot = Math.abs(BABYLON.Quaternion.Dot(a, b));
    return 2 * Math.acos(Math.min(1, dot)) / DEG;
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

// Havok rounds the edges of a box or cylinder shape, and the physics viewer
// draws only the core of the shape. A convex hull has a radius of 1.5% of its
// smallest dimension, so the boxes and cylinders of this sample are convex
// hulls, as in the Pick and Place sample. The body keeps the mass properties
// of the box or the cylinder.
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

function setFilter(aggregate, membership, collideWith) {
    aggregate.shape.filterMembershipMask = membership;
    aggregate.shape.filterCollideMask = collideWith;
}

function freshGrasp() {
    return {
        state: 'OPEN', contacts: [false, false], anchor: null, last: null, smoothSlip: 0,
        slip: 0, turn: 0, maximumSlip: 0, maximumTurn: 0, steady: 0, lost: 0
    };
}

// One arm with its gripper, at the joint angles `angles` and with the fingers
// `opening` apart. `key` is 'A' or 'B'.
function createArm(key, currentScene, shadow, angles, opening) {
    const aggregates = [];
    const constraints = [];
    const plugin = currentScene.getPhysicsEngine().getPhysicsPlugin();
    const offset = new BABYLON.Vector3(L.bases[key].x, 0, L.bases[key].z);
    // The base stands turned about Y.
    const turn = BABYLON.Quaternion.RotationAxis(BABYLON.Axis.Y, L.bases[key].yaw * DEG);
    const fk = RobotKinematics.forward(angles);
    const rotations = fk.frames.map(function (frame) { return turn.multiply(frame.rotation); });
    const pivots = fk.frames.map(function (frame) { return rotate(frame.position, turn).add(offset); });
    const toolEnd = pivots[5].add(rotate(new BABYLON.Vector3(0, 0.22, 0), rotations[5]));
    const other = key === 'A' ? GROUP.armB | GROUP.fingersB : GROUP.armA | GROUP.fingersA;
    const own = key === 'A' ? GROUP.armA : GROUP.armB;
    const ownFingers = key === 'A' ? GROUP.fingersA : GROUP.fingersB;

    function link(name, dimensions, position, rotation, mass, color, shapeType) {
        const mesh = shapeType === BABYLON.PhysicsShapeType.CYLINDER
            ? BABYLON.MeshBuilder.CreateCylinder(key + '-' + name, dimensions, currentScene)
            : BABYLON.MeshBuilder.CreateBox(key + '-' + name, dimensions, currentScene);
        mesh.position.copyFrom(position);
        mesh.rotationQuaternion = rotation.clone();
        mesh.material = material(key + '-' + name + '-material', color, currentScene);
        shadow.addShadowCaster(mesh);
        const aggregate = hullAggregate(mesh, shapeType,
            { mass: mass, friction: 0.6, restitution: 0 }, currentScene);
        if (mass > 0) {
            aggregate.body.setLinearDamping(0.06);
            aggregate.body.setAngularDamping(0.18);
            plugin.setActivationControl(aggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
        }
        // A link touches the other arm and what the arms handle, and nothing
        // of its own arm.
        setFilter(aggregate, own, other | GROUP.object | GROUP.world);
        aggregates.push(aggregate);
        return mesh;
    }
    function centeredLink(name, dimensions, start, length, rotation, mass, color, shapeType) {
        return link(name, dimensions,
            start.add(rotate(new BABYLON.Vector3(0, length / 2, 0), rotation)),
            rotation, mass, color, shapeType);
    }
    const BOX = BABYLON.PhysicsShapeType.BOX;
    const CYLINDER = BABYLON.PhysicsShapeType.CYLINDER;
    const base = link('base', { width: 0.85, height: 0.30, depth: 0.85 },
        offset.add(new BABYLON.Vector3(0, 0.15, 0)), turn, 0, key === 'A' ? '#48576b' : '#5b4f6e', BOX);
    const turntable = link('rotating-base', { diameter: 0.56, height: 0.24, tessellation: 48 },
        offset.add(new BABYLON.Vector3(0, 0.42, 0)), rotations[0], 3, JOINT_SPECS[0].color, CYLINDER);
    const upper = centeredLink('upper-arm', { width: 0.20, height: 1.20, depth: 0.24 },
        pivots[1], 1.20, rotations[1], 2.2, JOINT_SPECS[1].color, BOX);
    const fore = centeredLink('forearm', { width: 0.16, height: 1.00, depth: 0.20 },
        pivots[2], 1.00, rotations[2], 1.6, JOINT_SPECS[2].color, BOX);
    const wristYaw = centeredLink('wrist-yaw-link', { diameter: 0.24, height: 0.28, tessellation: 32 },
        pivots[3], 0.28, rotations[3], 0.9, JOINT_SPECS[3].color, CYLINDER);
    const wristPitch = centeredLink('wrist-pitch-link', { width: 0.22, height: 0.24, depth: 0.22 },
        pivots[4], 0.24, rotations[4], 0.7, JOINT_SPECS[4].color, BOX);
    const wristRoll = centeredLink('wrist-roll-link', { diameter: 0.22, height: 0.22, tessellation: 32 },
        pivots[5], 0.22, rotations[5], 0.5, JOINT_SPECS[5].color, CYLINDER);
    const tool = link('tool-flange', { width: 0.30, height: 0.16, depth: 0.25 },
        toolEnd.add(rotate(new BABYLON.Vector3(0, 0.08, 0), rotations[5])),
        rotations[5], 0.3, '#65758c', BOX);
    const palmCenter = toolEnd.add(rotate(new BABYLON.Vector3(0, 0.10, 0), rotations[5]));
    const palm = link('gripper-palm', { width: 0.52, height: 0.10, depth: 0.24 },
        palmCenter, rotations[5], 0.3, key === 'A' ? '#f0b429' : '#c9a227', BOX);
    const fingerMeshes = [-1, 1].map(function (side) {
        return link(side < 0 ? 'finger-left' : 'finger-right', { width: 0.08, height: 0.24, depth: 0.18 },
            palmCenter.add(rotate(new BABYLON.Vector3(side * opening / 2, 0.28, 0), rotations[5])),
            rotations[5], 0.15, side < 0 ? '#f2c94c' : '#41b6c4', BOX);
    });

    function joint(index, parent, child) {
        const spec = JOINT_SPECS[index];
        const A = BABYLON.PhysicsConstraintAxis;
        const axis = axisVector(spec.axis);
        const perpendicular = spec.axis === 'y' ? BABYLON.Axis.X : BABYLON.Axis.Y;
        const constraint = new BABYLON.Physics6DoFConstraint({
            pivotA: localPoint(parent, pivots[index]),
            pivotB: localPoint(child, pivots[index]),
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
        constraint.setAxisMotorMaxForce(A.ANGULAR_X, spec.torque);
        constraint.setAxisMotorTarget(A.ANGULAR_X, 0);
        constraints.push(constraint);
        return { spec, constraint, parent, child, axis, motorAxis: A.ANGULAR_X,
            command: angles[index], commandRate: 0 };
    }
    const joints = [
        joint(0, base, turntable),
        joint(1, turntable, upper),
        joint(2, upper, fore),
        joint(3, fore, wristYaw),
        joint(4, wristYaw, wristPitch),
        joint(5, wristPitch, wristRoll)
    ];
    function lock(parent, child, point) {
        const fixed = new BABYLON.LockConstraint(localPoint(parent, point),
            localPoint(child, point), BABYLON.Axis.X, BABYLON.Axis.X, currentScene);
        parent.physicsBody.addConstraint(child.physicsBody, fixed);
        fixed.isCollisionsEnabled = false;
        constraints.push(fixed);
        return fixed;
    }
    // This joint is the force sensor of the wrist too.
    const sensor = lock(wristRoll, tool, toolEnd);
    lock(tool, palm, palmCenter);

    const fingers = fingerMeshes.map(function (mesh, index) {
        const side = index === 0 ? -1 : 1;
        const center = mesh.position.clone();
        const A = BABYLON.PhysicsConstraintAxis;
        const minRelative = side * (GRIPPER_MIN_OPENING - opening) / 2;
        const maxRelative = side * (GRIPPER_MAX_OPENING - opening) / 2;
        const constraint = new BABYLON.Physics6DoFConstraint({
            pivotA: localPoint(palm, center),
            pivotB: localPoint(mesh, center),
            axisA: BABYLON.Axis.X,
            axisB: BABYLON.Axis.X,
            perpAxisA: BABYLON.Axis.Y,
            perpAxisB: BABYLON.Axis.Y,
            collision: false
        }, [
            { axis: A.LINEAR_X, minLimit: Math.min(minRelative, maxRelative), maxLimit: Math.max(minRelative, maxRelative) },
            { axis: A.LINEAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.LINEAR_Z, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_X, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
        ], currentScene);
        palm.physicsBody.addConstraint(mesh.physicsBody, constraint);
        constraint.setAxisMotorType(A.LINEAR_X, BABYLON.PhysicsConstraintMotorType.VELOCITY);
        constraint.setAxisMotorMaxForce(A.LINEAR_X, gripForce);
        constraint.setAxisMotorTarget(A.LINEAR_X, 0);
        constraints.push(constraint);
        const aggregate = aggregates.find(function (entry) { return entry.transformNode === mesh; });
        aggregate.shape.material = { friction: 1.0, staticFriction: 1.0, restitution: 0 };
        setFilter(aggregate, ownFingers, other | GROUP.object | GROUP.world);
        return { side, mesh, constraint, aggregate, touch: { baton: -100000, bar: -100000 } };
    });
    // The palm touches the other arm, and not what its own fingers hold.
    setFilter(aggregates.find(function (entry) { return entry.transformNode === palm; }), ownFingers, other);

    const arm = {
        key: key, side: key === 'A' ? -1 : 1, offset: offset, turn: turn,
        joints, aggregates, constraints, sensor, tool, palm, fingers,
        bodies: new Set(aggregates.map(function (aggregate) { return aggregate.body; })),
        opening: opening, gripperCommand: opening, gripperRate: 0, gripperCenter: 0,
        motion: null, follows: false, followDone: true, lag: 0, trackingLost: false,
        target: null, holding: false, grasp: freshGrasp(),
        lastTool: null, toolSpeed: 0, toolError: 0
    };
    // Started and continued contact events refresh a tick stamp. The contact
    // flags are derived from it once per physics step, with a short hold so
    // that solver noise cannot make them chatter.
    for (const aggregate of aggregates) {
        aggregate.body.setCollisionCallbackEnabled(true);
        const finger = fingers.find(function (entry) { return entry.aggregate === aggregate; });
        aggregate.body.getCollisionObservable().add(function (event) {
            if (finger) {
                for (const name of ['baton', 'bar']) {
                    if (objects && event.collidedAgainst === objects[name].aggregate.body) {
                        finger.touch[name] = physicsTicks;
                    }
                }
            }
            // The two arms must not touch.
            const otherArm = arms && arms[key === 'A' ? 'B' : 'A'];
            if (otherArm && otherArm.bodies.has(event.collidedAgainst)) {
                if (physicsTicks - armsTouch.tick > 60) {
                    armsTouch.count++;
                }
                armsTouch.tick = physicsTicks;
            }
        });
    }
    return arm;
}

// A thing that the arms handle: a box that is a free body of Havok.
function createObject(name, size, position, mass, color, currentScene, shadow) {
    const mesh = BABYLON.MeshBuilder.CreateBox(name, { width: size.x, height: size.y, depth: size.z }, currentScene);
    mesh.position.copyFrom(position);
    mesh.rotationQuaternion = BABYLON.Quaternion.Identity();
    mesh.material = material(name + '-material', color, currentScene);
    shadow.addShadowCaster(mesh);
    const aggregate = hullAggregate(mesh, BABYLON.PhysicsShapeType.BOX,
        { mass: mass, friction: 1.0, restitution: 0 }, currentScene);
    aggregate.shape.material = { friction: 1.0, staticFriction: 1.0, restitution: 0 };
    setFilter(aggregate, GROUP.object, 0xffff);
    return { name: name, mesh: mesh, aggregate: aggregate, size: size, start: position.clone() };
}

function createFixture(name, size, position, color, currentScene, shadow) {
    const mesh = BABYLON.MeshBuilder.CreateBox(name, { width: size.x, height: size.y, depth: size.z }, currentScene);
    mesh.position.copyFrom(position);
    mesh.rotationQuaternion = BABYLON.Quaternion.Identity();
    mesh.material = material(name + '-material', color, currentScene);
    shadow.addShadowCaster(mesh);
    const aggregate = hullAggregate(mesh, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: 0.8, restitution: 0 }, currentScene);
    setFilter(aggregate, GROUP.world, 0xffff);
    return aggregate;
}

// The joint angles that put the tool of an arm on a pose, found from a seed
// near them.
function startAngles(key, start) {
    const p = start.pose.position;
    const seed = start.grip === 'outward' ? L.outwardSeed(key, p.x, p.y, p.z) : L.downSeed(key, p.x, p.y, p.z);
    const turn = BABYLON.Quaternion.RotationAxis(BABYLON.Axis.Y, L.bases[key].yaw * DEG);
    const result = InverseKinematics.solve(seed, toBaseFrame({
        offset: new BABYLON.Vector3(L.bases[key].x, 0, L.bases[key].z), turn: turn
    }, toPose(start.pose)), JOINT_SPECS, START_IK);
    if (!result.converged) {
        throw new Error('Arm ' + key + ' cannot reach its start pose.');
    }
    return result.angles;
}

function freshStats() {
    return {
        marks: {}, bothSeconds: 0, lowestBaton: Infinity,
        barOff: { distance: 0, angle: 0 }, nearestArms: Infinity,
        toolError: { A: 0, B: 0 }, slip: { A: 0, B: 0 }, turn: { A: 0, B: 0 },
        // The largest force that the two hands put on the bar against each other.
        between: 0
    };
}

function createScene() {
    const currentScene = new BABYLON.Scene(engine);
    currentScene.clearColor = new BABYLON.Color4(0.97, 0.98, 0.99, 1);
    const gravityScale = scenarioSettings().yields ? GRAVITY_SCALE : 1;
    currentScene.enablePhysics(new BABYLON.Vector3(0, -9.81 / gravityScale, 0), new BABYLON.HavokPlugin(false, havok));
    currentScene.getPhysicsEngine().setTimeStep(TIME_STEP);
    currentScene.getPhysicsEngine().setSubTimeStep(TIME_STEP * 1000);
    // The camera stands on the side of the trays, with arm A on the left.
    const camera = new BABYLON.ArcRotateCamera('camera', -Math.PI / 2 - 0.4, 1.15,
        6.6, new BABYLON.Vector3(0, 1.05, -0.3), currentScene);
    camera.attachControl(canvas, true);
    camera.lowerRadiusLimit = 2;
    camera.upperRadiusLimit = 16;
    camera.upperBetaLimit = Math.PI / 2.02;
    camera.wheelDeltaPercentage = 0.01;
    const hemi = new BABYLON.HemisphericLight('hemi', new BABYLON.Vector3(0, 1, 0), currentScene);
    hemi.intensity = 0.7;
    hemi.groundColor = new BABYLON.Color3(0.4, 0.4, 0.4);
    const sun = new BABYLON.DirectionalLight('sun', new BABYLON.Vector3(0.4, -1, 0.5), currentScene);
    sun.position.set(-3, 7, -4);
    sun.intensity = 0.7;
    const shadow = new BABYLON.ShadowGenerator(2048, sun);
    shadow.useBlurExponentialShadowMap = true;
    shadow.blurKernel = 16;
    const ground = BABYLON.MeshBuilder.CreateBox('floor', { width: 10, height: 0.10, depth: 10 }, currentScene);
    ground.position.y = -0.05;
    // The floor is darker than a light floor would be under the two lights,
    // and only the floor takes shadows: a body that took them was shaded by
    // itself.
    ground.material = material('floor-material', '#636b76', currentScene);
    ground.receiveShadows = true;
    const groundAggregate = new BABYLON.PhysicsAggregate(ground, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: 0.8, restitution: 0 }, currentScene);
    setFilter(groundAggregate, GROUP.world, 0xffff);
    const lines = [];
    for (let i = -5; i <= 5; i++) {
        lines.push([new BABYLON.Vector3(i, 0.002, -5), new BABYLON.Vector3(i, 0.002, 5)]);
        lines.push([new BABYLON.Vector3(-5, 0.002, i), new BABYLON.Vector3(5, 0.002, i)]);
    }
    const grid = BABYLON.MeshBuilder.CreateLineSystem('grid-1m', { lines: lines }, currentScene);
    grid.color = BABYLON.Color3.FromHexString('#a3b1c2');
    grid.isPickable = false;

    lag = scenarioSettings().lag;
    barPlan = M.barPose();
    barMotion = null;
    armsTouch = { tick: -100000, count: 0 };
    stats = freshStats();
    yielding = new ForceYielding.Yielding({ stiffness: stiffness });
    push = null;
    programPush = null;
    weighing = null;
    arms = null;
    objects = null;

    const tray = L.trayHeight;
    fixtures = [groundAggregate];
    for (const entry of [['tray-a', L.baton.start, '#2f8f5b'], ['tray-b', L.baton.goal, '#2f6fb5']]) {
        fixtures.push(createFixture(entry[0], { x: 0.40, y: tray, z: 0.40 },
            new BABYLON.Vector3(entry[1].x, tray / 2, entry[1].z), entry[2], currentScene, shadow));
    }
    for (const side of [-1, 1]) {
        fixtures.push(createFixture('stand-' + (side < 0 ? 'a' : 'b'),
            { x: L.stands.width, y: L.stands.height, z: L.stands.depth },
            new BABYLON.Vector3(side * L.stands.x, L.stands.height / 2, L.stands.z), '#5f6b7a', currentScene, shadow));
    }
    objects = {
        baton: createObject('baton', { x: L.baton.width, y: L.baton.height, z: L.baton.width },
            new BABYLON.Vector3(L.baton.start.x, tray + L.baton.height / 2, L.baton.start.z),
            L.baton.mass, '#d64b4b', currentScene, shadow),
        bar: createObject('bar', { x: L.bar.length, y: L.bar.height, z: L.bar.width },
            new BABYLON.Vector3(L.bar.rest.x, L.bar.rest.y, L.bar.rest.z),
            barMass, '#e0a52c', currentScene, shadow)
    };
    const starts = M.startPoses(scenario);
    arms = {
        A: createArm('A', currentScene, shadow, startAngles('A', starts.A), M.OPEN),
        B: createArm('B', currentScene, shadow, startAngles('B', starts.B), M.OPEN)
    };
    if (gravityScale !== 1) {
        for (const aggregate of arms.A.aggregates.concat(arms.B.aggregates, [objects.baton.aggregate, objects.bar.aggregate])) {
            aggregate.body.setGravityFactor(gravityScale);
        }
    }
    display = createDisplay(currentScene);
    task = new DualArmTask({ begin: beginStep, finished: stepFinished, trouble: stepTrouble,
        mark: markStep, ended: programEnded });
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

function commandAngles(arm) {
    return arm.joints.map(function (joint) { return joint.command; });
}

// A pose of the scene in the frame of the base of an arm, for its kinematics.
function toBaseFrame(arm, pose) {
    const inverse = arm.turn.conjugate();
    return {
        position: rotate(pose.position.subtract(arm.offset), inverse),
        rotation: inverse.multiply(pose.rotation)
    };
}

// The tool pose that the commands of an arm ask for, in the scene, and the
// points of its joints.
function commandPose(arm) {
    return poseAt(arm, commandAngles(arm));
}

// The same for any joint angles.
function poseAt(arm, angles) {
    const fk = RobotKinematics.forward(angles);
    return {
        position: rotate(fk.position, arm.turn).add(arm.offset),
        rotation: arm.turn.multiply(fk.rotation),
        points: fk.frames.map(function (frame) { return rotate(frame.position, arm.turn).add(arm.offset); })
    };
}

// The tool pose that Havok has.
function physicalToolPose(arm) {
    return {
        position: arm.tool.position.add(rotate(new BABYLON.Vector3(0, 0.08, 0), arm.tool.rotationQuaternion)),
        rotation: arm.tool.rotationQuaternion
    };
}

// What the wrist of an arm puts on its hand: the force (N) and the moment
// about the sensor (N m) of the last step, in the scene. Babylon.js does not
// give the impulses of a joint, so they are read from Havok.
function wristReading(arm) {
    const plugin = scene.getPhysicsEngine().getPhysicsPlugin();
    const impulses = plugin._hknp.HP_Constraint_GetAppliedImpulses(arm.sensor._pluginData[0]);
    const rate = function (impulse) { return Array.from(impulse, function (v) { return v / TIME_STEP; }); };
    return { force: rate(impulses[1]), moment: rate(impulses[2]) };
}

function plannedTools() {
    return [arms.A, arms.B].map(function (arm) { return M.barToolPose(plannedBar(arm.lag), arm.side); });
}

// The arms feel the forces on the bar and give way to them.
function updateYielding(dt) {
    if (holders().length < 2) {
        return;
    }
    const plans = plannedTools();
    yielding.sense([arms.A, arms.B].map(function (arm, index) {
        const reading = wristReading(arm);
        return { force: reading.force, moment: reading.moment, plan: plans[index],
            tool: poseAt(arm, arm.joints.map(getJointAngle)) };
    }), dt);
    if (weighing) {
        weighing.sum += yielding.carried[1] * dt;
        weighing.seconds += dt;
    }
    if (stats.marks.lifted && !stats.marks.down) {
        stats.between = Math.max(stats.between, Math.hypot.apply(null, yielding.between.force));
    }
    yielding.update(dt);
}

// The push of the program, or that of the sliders. The sliders push only while
// the bar hangs on its spring: earlier they would move it off its stands or
// spoil its weighing.
function pushNow() {
    if (programPush) {
        return programPush;
    }
    return yielding.whole && Math.hypot(handPush[0], handPush[1], handPush[2]) > 0 ? { force: handPush, along: 0 } : null;
}

// A push on the bar from outside.
function applyPush() {
    push = pushNow();
    if (push) {
        const bar = objects.bar;
        bar.aggregate.body.applyForce(BABYLON.Vector3.FromArray(push.force),
            bar.mesh.position.add(rotate(new BABYLON.Vector3(push.along, 0, 0), bar.mesh.rotationQuaternion)));
    }
}

// A straight tool line to a pose, with a quintic time law. The IK tracks it
// from the last command.
function startToolMove(arm, pose, speed) {
    const from = commandPose(arm);
    arm.follows = false;
    arm.motion = {
        from: { position: from.position, rotation: from.rotation.clone() },
        to: pose,
        duration: Math.max(MOVE_MIN_SECONDS,
            M.quinticSeconds(BABYLON.Vector3.Distance(from.position, pose.position), speed, LINEAR_ACCELERATION),
            M.quinticSeconds(quaternionAngle(from.rotation, pose.rotation), ANGULAR_SPEED, ANGULAR_SPEED * 2)),
        elapsed: 0
    };
}

// The pose that the plan has for the bar now, for an arm that is `late`
// seconds behind it.
function plannedBar(late) {
    if (!barMotion) {
        return barPlan;
    }
    return M.barAt(barMotion.from, barMotion.to, barMotion.duration,
        Math.max(0, Math.min(barMotion.duration, barMotion.elapsed - late)));
}

// Advances the command of an arm by one step: along its own tool line, or to
// the tool pose that the plan of the bar gives it.
function updateCommand(arm, dt) {
    const previous = commandAngles(arm);
    let pose = null;
    if (arm.follows) {
        pose = toPose(yielding.active ? yielding.pose(plannedTools(), arm.key === 'A' ? 0 : 1)
            : M.barToolPose(plannedBar(arm.lag), arm.side));
        arm.followDone = !barMotion || barMotion.elapsed - arm.lag >= barMotion.duration;
    } else if (arm.motion) {
        const motion = arm.motion;
        motion.elapsed = Math.min(motion.duration, motion.elapsed + dt);
        const blend = M.smootherstep(motion.elapsed / motion.duration);
        pose = {
            position: BABYLON.Vector3.Lerp(motion.from.position, motion.to.position, blend),
            rotation: BABYLON.Quaternion.Slerp(motion.from.rotation, motion.to.rotation, blend)
        };
        if (motion.elapsed >= motion.duration) {
            arm.motion = null;
        }
    }
    if (pose) {
        const result = InverseKinematics.solve(previous, toBaseFrame(arm, pose), JOINT_SPECS, TRACKING_IK);
        // If the pose is out of reach the command holds its last pose.
        arm.trackingLost = !result.converged;
        if (result.converged) {
            arm.joints.forEach(function (joint, index) {
                joint.command = BABYLON.Scalar.Clamp(result.angles[index], joint.spec.min, joint.spec.max);
            });
        }
    }
    arm.joints.forEach(function (joint, index) {
        joint.commandRate = (joint.command - previous[index]) / dt;
    });
}

function updateServo(arm) {
    for (const joint of arm.joints) {
        const error = (joint.command - getJointAngle(joint)) * DEG;
        const velocity = BABYLON.Scalar.Clamp(
            joint.commandRate * DEG + JOINT_GAIN * error, -JOINT_MAX_SPEED, JOINT_MAX_SPEED);
        joint.constraint.setAxisMotorTarget(joint.motorAxis, velocity);
    }
}

// Finger positions along the palm X axis, relative to the palm centre.
function fingerOffsets(arm) {
    const xAxis = rotate(BABYLON.Axis.X, arm.palm.rotationQuaternion);
    return arm.fingers.map(function (finger) {
        return finger.mesh.position.subtract(arm.palm.position).dot(xAxis);
    });
}

function gripperOpening(arm) {
    const offsets = fingerOffsets(arm);
    return offsets[1] - offsets[0];
}

function updateGripper(arm, dt) {
    const X = BABYLON.PhysicsConstraintAxis.LINEAR_X;
    // The opening command follows its target as a critically damped,
    // rate-limited second-order system, so the fingers start and stop smoothly.
    const acceleration = GRIPPER_RESPONSE * GRIPPER_RESPONSE * (arm.opening - arm.gripperCommand) -
        2 * GRIPPER_RESPONSE * arm.gripperRate;
    arm.gripperRate = BABYLON.Scalar.Clamp(
        arm.gripperRate + acceleration * dt, -GRIPPER_OPENING_SPEED, GRIPPER_OPENING_SPEED);
    arm.gripperCommand += arm.gripperRate * dt;
    const offsets = fingerOffsets(arm);
    const center = (offsets[0] + offsets[1]) / 2;
    const centerRate = (center - arm.gripperCenter) / dt;
    arm.gripperCenter = center;
    // While squeezing, both finger motors sit at their force limit. Biasing
    // the two limits adds a net centring force without changing the mean grip
    // force.
    const squeezing = offsets[1] - offsets[0] > arm.gripperCommand + 0.005;
    const bias = squeezing ? BABYLON.Scalar.Clamp(
        CENTER_STIFFNESS * center + CENTER_DAMPING * centerRate, -0.8 * gripForce, 0.8 * gripForce) : 0;
    arm.fingers.forEach(function (finger, index) {
        const target = finger.side * arm.gripperCommand / 2;
        const velocity = BABYLON.Scalar.Clamp(
            finger.side * arm.gripperRate / 2 + FINGER_GAIN * (target - offsets[index]),
            -GRIPPER_FINGER_SPEED, GRIPPER_FINGER_SPEED);
        finger.constraint.setAxisMotorMaxForce(X, gripForce + finger.side * bias / 2);
        finger.constraint.setAxisMotorTarget(X, velocity);
    });
}

// What the gripper of an arm has of its thing, measured once per physics
// step: whether both fingers touch it, how fast it moves between them, and
// how far it has moved and turned since they took it.
function updateGrasp(arm, dt) {
    const grasp = arm.grasp;
    const object = arm.target ? objects[arm.target] : null;
    grasp.contacts = arm.fingers.map(function (finger) {
        return Boolean(object) && physicsTicks - finger.touch[arm.target] <= CONTACT_HOLD_TICKS;
    });
    const both = grasp.contacts[0] && grasp.contacts[1];
    if (!object) {
        grasp.state = 'OPEN';
        grasp.steady = 0;
        return;
    }
    const inverse = arm.palm.rotationQuaternion.conjugate();
    const relative = {
        position: rotate(object.mesh.position.subtract(arm.palm.position), inverse),
        rotation: inverse.multiply(object.mesh.rotationQuaternion)
    };
    const slipSpeed = grasp.last ? BABYLON.Vector3.Distance(relative.position, grasp.last) / dt : 0;
    grasp.last = relative.position;
    grasp.smoothSlip += (slipSpeed - grasp.smoothSlip) * Math.min(1, dt / SLIP_FILTER);
    const closing = arm.opening < 0.3;
    if (both && closing) {
        if (!grasp.anchor) {
            grasp.anchor = { position: relative.position.clone(), rotation: relative.rotation.clone() };
        }
        // Whether the grasp holds is measured: the thing slips while it moves
        // between the fingers.
        const slipping = grasp.smoothSlip > SLIP_SPEED;
        grasp.state = slipping ? 'SLIPPING' : 'GRASPED';
        grasp.steady = slipping ? 0 : grasp.steady + dt;
        grasp.lost = 0;
        grasp.slip = BABYLON.Vector3.Distance(grasp.anchor.position, relative.position);
        grasp.turn = quaternionAngle(grasp.anchor.rotation, relative.rotation);
        grasp.maximumSlip = Math.max(grasp.maximumSlip, grasp.slip);
        grasp.maximumTurn = Math.max(grasp.maximumTurn, grasp.turn);
    } else {
        grasp.state = closing ? 'SEARCHING' : 'OPEN';
        grasp.steady = 0;
        grasp.lost += dt;
    }
}

function objectTilt(object) {
    const up = rotate(BABYLON.Axis.Y, object.mesh.rotationQuaternion);
    return Math.acos(BABYLON.Scalar.Clamp(up.y, -1, 1)) / DEG;
}

function objectBottom(object) {
    object.mesh.computeWorldMatrix(true);
    return object.mesh.getBoundingInfo().boundingBox.minimumWorld.y;
}

function touched(arm) {
    return arm.grasp.contacts[0] || arm.grasp.contacts[1];
}

function arrived(arm) {
    return arm.toolSpeed < ARRIVED.speed && arm.toolError < ARRIVED.distance;
}

function holders() {
    return [arms.A, arms.B].filter(function (arm) { return arm.holding && arm.target === 'bar'; });
}

// The task asks for a step to be started.
function beginStep(step) {
    if (step.op === 'tool') {
        for (const key of Object.keys(step.moves)) {
            startToolMove(arms[key], toPose(step.moves[key].pose), step.moves[key].speed || M.limits.toolSpeed);
        }
    } else if (step.op === 'grip') {
        for (const key of step.arms) {
            const arm = arms[key];
            arm.target = step.on;
            arm.holding = false;
            arm.follows = false;
            arm.opening = step.close ? GRIPPER_MIN_OPENING : M.OPEN;
            if (step.close) {
                arm.grasp = freshGrasp();
            }
        }
    } else if (step.op === 'bar') {
        const holding = holders();
        if (!holding.length) {
            return 'No arm holds the bar';
        }
        const to = Object.assign({}, barPlan, step.to);
        barMotion = { from: Object.assign({}, barPlan), to: to, duration: M.barSeconds(barPlan, to), elapsed: 0 };
        for (const arm of holding) {
            arm.follows = true;
            arm.followDone = false;
            arm.motion = null;
            // Arm B is the one that can be late.
            arm.lag = arm.key === 'B' ? lag : 0;
        }
    } else if (step.op === 'yield') {
        const holding = holders();
        if (holding.length < 2) {
            return 'The bar is not held by both arms';
        }
        for (const arm of holding) {
            arm.follows = true;
        }
        if (step.what === 'inner') {
            yielding.startInner();
        } else if (step.what === 'whole') {
            yielding.startWhole(weighing.mass);
        } else {
            yielding.stopWhole(1);
        }
    } else if (step.op === 'weigh') {
        weighing = { sum: 0, seconds: 0, mass: 0 };
    } else if (step.op === 'push') {
        programPush = step.force ? { force: step.force, along: step.along } : null;
    } else if (step.op === 'expect') {
        return expectation(step.what);
    }
    return '';
}

function stepFinished(step) {
    if (step.op === 'tool') {
        return Object.keys(step.moves).every(function (key) {
            return !arms[key].motion && arrived(arms[key]);
        });
    }
    if (step.op === 'grip') {
        const ready = step.arms.every(function (key) {
            const arm = arms[key];
            return step.close ? arm.grasp.steady >= STEADY_SECONDS
                : gripperOpening(arm) > M.OPEN - 0.02 && !touched(arm);
        });
        if (ready) {
            for (const key of step.arms) {
                arms[key].holding = step.close;
                if (!step.close) {
                    arms[key].target = null;
                }
            }
        }
        return ready;
    }
    if (step.op === 'weigh') {
        if (weighing.seconds < WEIGH_SECONDS) {
            return false;
        }
        weighing.mass = weighing.sum / weighing.seconds / 9.81;
        return true;
    }
    if (step.op === 'bar') {
        const holding = holders();
        return !barMotion && holding.every(function (arm) { return arm.followDone && arrived(arm); });
    }
    return true;
}

// What has gone wrong, as far as it can be sensed.
function stepTrouble() {
    if (physicsTicks - armsTouch.tick <= 2) {
        return 'The arms touched each other';
    }
    for (const name of ['baton', 'bar']) {
        if (objects[name].mesh.position.y < 0.5) {
            return 'The ' + name + ' fell';
        }
    }
    for (const arm of [arms.A, arms.B]) {
        if (arm.trackingLost) {
            return 'Arm ' + arm.key + ' cannot reach its pose';
        }
        if (arm.holding) {
            if (arm.grasp.lost > LOST_SECONDS) {
                return 'Arm ' + arm.key + ' lost the ' + arm.target;
            }
            if (arm.grasp.turn > TURN_LIMIT) {
                return 'The ' + arm.target + ' turned in the grip of arm ' + arm.key;
            }
        }
    }
    return '';
}

// A check of the program: '' or what is not as it should be.
function expectation(what) {
    const baton = objects.baton;
    const bar = objects.bar;
    const held = function (arm) { return arm.grasp.state === 'GRASPED' || arm.grasp.state === 'SLIPPING'; };
    const inAir = objectBottom(baton) > L.trayHeight + 0.10;
    if (what === 'A holds the baton in the air') {
        return held(arms.A) && inAir ? '' : 'Arm A does not hold the baton in the air';
    }
    if (what === 'both hold the baton') {
        return held(arms.A) && held(arms.B) ? '' : 'The baton is not held by both arms';
    }
    if (what === 'B holds the baton in the air') {
        return held(arms.B) && !touched(arms.A) && inAir ? '' : 'Arm B does not hold the baton alone in the air';
    }
    if (what === 'the baton stands on the tray of B') {
        const off = Math.hypot(baton.mesh.position.x - L.baton.goal.x, baton.mesh.position.z - L.baton.goal.z);
        return off < 0.03 && Math.abs(objectBottom(baton) - L.trayHeight) < 0.006 && objectTilt(baton) < 3
            ? '' : 'The baton does not stand on the tray of arm B';
    }
    if (what === 'the bar lies on its stands') {
        const rest = L.bar.rest;
        const off = BABYLON.Vector3.Distance(bar.mesh.position, new BABYLON.Vector3(rest.x, rest.y, rest.z));
        return off < 0.03 && objectTilt(bar) < 2 ? '' : 'The bar does not lie on its stands';
    }
    if (what === 'the bar is level') {
        return objectTilt(bar) < 3 ? '' : 'The bar hangs at ' + objectTilt(bar).toFixed(0) + ' deg';
    }
    return 'Unknown check: ' + what;
}

function markStep(step) {
    stats.marks[step.name] = {
        seconds: task.seconds,
        slip: { A: arms.A.grasp.slip, B: arms.B.grasp.slip },
        turn: { A: arms.A.grasp.turn, B: arms.B.grasp.turn },
        // How far the two grippers are apart, as Havok has them.
        grippers: BABYLON.Vector3.Distance(arms.A.palm.position, arms.B.palm.position),
        toolError: { A: arms.A.toolError, B: arms.B.toolError },
        // How far the arms have given way, and what they feel of the bar.
        shift: yielding.off.shift.slice(), barTurn: yielding.off.turn.slice(),
        outside: yielding.outside.force.slice(), outsideMoment: yielding.outside.moment.slice(),
        between: yielding.between.force.slice(),
        barRotation: objects.bar.mesh.rotationQuaternion.asArray(),
        baton: objects.baton.mesh.position.asArray(),
        bar: objects.bar.mesh.position.asArray()
    };
}

function programEnded(state) {
    if (autoDemo) {
        if (state === 'DONE') {
            runs.done++;
        } else {
            runs.failed++;
        }
    }
    // The arms stay where they are, and nobody pushes any more.
    programPush = null;
    yielding.whole = false;
    for (const arm of [arms.A, arms.B]) {
        arm.motion = null;
        arm.follows = false;
    }
    barMotion = null;
}

function runProgram() {
    task.run(M.programs[scenario]());
}

// What the sample keeps of a run, for its readouts and its tests.
function measure(dt) {
    const marks = stats.marks;
    for (const arm of [arms.A, arms.B]) {
        stats.toolError[arm.key] = Math.max(stats.toolError[arm.key], arm.toolError);
        stats.slip[arm.key] = Math.max(stats.slip[arm.key], arm.grasp.maximumSlip);
        stats.turn[arm.key] = Math.max(stats.turn[arm.key], arm.grasp.maximumTurn);
    }
    const bothBaton = arms.A.target === 'baton' && arms.B.target === 'baton' &&
        arms.A.grasp.contacts.every(Boolean) && arms.B.grasp.contacts.every(Boolean);
    if (bothBaton) {
        stats.bothSeconds += dt;
    }
    if (marks.lifted && !marks.down) {
        if (scenario === 'handover') {
            stats.lowestBaton = Math.min(stats.lowestBaton, objectBottom(objects.baton));
        } else if (holders().length === 2) {
            // How far the bar is from where the plan has it.
            const plan = plannedBar(0);
            const bar = objects.bar.mesh;
            stats.barOff.distance = Math.max(stats.barOff.distance,
                Math.hypot(bar.position.x - plan.x, bar.position.y - plan.y, bar.position.z - plan.z));
            stats.barOff.angle = Math.max(stats.barOff.angle,
                quaternionAngle(bar.rotationQuaternion, toQuaternion(M.barRotation(plan))));
        }
    }
    stats.nearestArms = Math.min(stats.nearestArms, armDistance());
}

// The distance between the centre lines of the two arms, from their commands.
function armDistance() {
    const points = function (arm) {
        const pose = commandPose(arm);
        return pose.points.slice(1).concat([pose.position]).map(function (point) { return point.asArray(); });
    };
    return L.armDistance(points(arms.A), points(arms.B));
}

// One step of the controller, before each step of Havok.
function control(dt) {
    for (const arm of [arms.A, arms.B]) {
        const tool = physicalToolPose(arm);
        arm.toolSpeed = arm.lastTool ? BABYLON.Vector3.Distance(tool.position, arm.lastTool) / dt : 0;
        arm.lastTool = tool.position.clone();
        arm.toolError = BABYLON.Vector3.Distance(tool.position, commandPose(arm).position);
        updateGrasp(arm, dt);
    }
    if (autoDemo && task.state === 'IDLE' && physicsTicks * TIME_STEP >= DEMO_START_SECONDS) {
        runProgram();
    }
    task.update(dt);
    measure(dt);
    if (barMotion) {
        barMotion.elapsed += dt;
        // The move of the bar ends when the arm that is late has ended it too.
        if (barMotion.elapsed >= barMotion.duration + lag) {
            barPlan = barMotion.to;
            for (const arm of holders()) {
                updateCommand(arm, dt);
            }
            barMotion = null;
        }
    }
    updateYielding(dt);
    for (const arm of [arms.A, arms.B]) {
        updateCommand(arm, dt);
        updateServo(arm);
        updateGripper(arm, dt);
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
    applyPush();
    physicsTicks++;
}

function nextStage() {
    if (!resetPending) {
        return;
    }
    const stages = SCENARIOS.filter(function (entry) { return entry.demo !== false; });
    const index = stages.findIndex(function (entry) { return entry.key === scenario; });
    scenario = stages[(index + 1) % stages.length].key;
    resetSimulation(true);
}

// A sign that turns to the camera, for a number in the scene.
function createSign(name, currentScene) {
    const texture = new BABYLON.DynamicTexture(name + '-texture', { width: 256, height: 112 }, currentScene, true);
    const mesh = BABYLON.MeshBuilder.CreatePlane(name, { width: 0.56, height: 0.245 }, currentScene);
    const look = new BABYLON.StandardMaterial(name + '-material', currentScene);
    look.emissiveTexture = texture;
    look.disableLighting = true;
    mesh.material = look;
    mesh.billboardMode = BABYLON.Mesh.BILLBOARDMODE_ALL;
    mesh.isPickable = false;
    mesh.renderingGroupId = 2;
    mesh.setEnabled(false);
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

// What is drawn to show the forces on the bar. None of it is a body of Havok:
// the arrow of a push, where the plan has the bar, and two signs.
function createDisplay(currentScene) {
    const flat = function (name, hex) {
        const result = new BABYLON.StandardMaterial(name, currentScene);
        result.emissiveColor = BABYLON.Color3.FromHexString(hex);
        result.disableLighting = true;
        return result;
    };
    const drawn = function (mesh, look) {
        mesh.isPickable = false;
        mesh.material = look;
        return mesh;
    };
    const blue = flat('push-material', '#1d4ed8');
    // The arrow ends on the bar and points along +Y of its node.
    const node = new BABYLON.TransformNode('push-arrow', currentScene);
    node.rotationQuaternion = BABYLON.Quaternion.Identity();
    const head = drawn(BABYLON.MeshBuilder.CreateCylinder('push-head',
        { height: ARROW.head, diameterTop: 0, diameterBottom: 0.09, tessellation: 24 }, currentScene), blue);
    const shaft = drawn(BABYLON.MeshBuilder.CreateCylinder('push-shaft',
        { height: 1, diameter: 0.035, tessellation: 16 }, currentScene), blue);
    for (const mesh of [head, shaft]) {
        mesh.parent = node;
        mesh.renderingGroupId = 1;
    }
    head.position.y = -ARROW.head / 2;
    node.setEnabled(false);
    const ghost = drawn(BABYLON.MeshBuilder.CreateBox('planned-bar',
        { width: L.bar.length, height: L.bar.height, depth: L.bar.width }, currentScene), flat('planned-bar-material', '#1d4ed8'));
    ghost.material.alpha = 0.22;
    ghost.rotationQuaternion = BABYLON.Quaternion.Identity();
    ghost.setEnabled(false);
    return { arrow: node, shaft: shaft, ghost: ghost, pushSign: createSign('push-sign', currentScene),
        betweenSign: createSign('between-sign', currentScene) };
}

function updateDisplay() {
    const bar = objects.bar.mesh;
    display.arrow.setEnabled(Boolean(push));
    display.pushSign.mesh.setEnabled(Boolean(push));
    if (push) {
        const force = BABYLON.Vector3.FromArray(push.force);
        const size = force.length();
        const direction = force.scale(1 / size);
        const length = Math.max(ARROW.least, size * ARROW.scale);
        // The arrow ends on the face of the bar that is pushed.
        const local = rotate(direction, bar.rotationQuaternion.conjugate());
        const half = [L.bar.length / 2, L.bar.height / 2, L.bar.width / 2];
        const reach = Math.min.apply(null, local.asArray().map(function (v, k) {
            return Math.abs(v) < 1e-6 ? Infinity : half[k] / Math.abs(v);
        }));
        const tip = bar.position.add(rotate(new BABYLON.Vector3(push.along, 0, 0), bar.rotationQuaternion))
            .subtract(direction.scale(reach));
        display.arrow.position.copyFrom(tip);
        BABYLON.Quaternion.FromUnitVectorsToRef(BABYLON.Axis.Y, direction, display.arrow.rotationQuaternion);
        display.shaft.scaling.y = length - ARROW.head;
        display.shaft.position.y = -(length + ARROW.head) / 2;
        display.pushSign.mesh.position.copyFrom(tip.subtract(direction.scale(length)))
            .addInPlaceFromFloats(0, 0.26, 0);
        writeSign(display.pushSign, 'push', size.toFixed(0) + ' N', '#1d4ed8');
    }
    display.ghost.setEnabled(yielding.whole);
    if (yielding.whole) {
        const plan = plannedBar(0);
        display.ghost.position.copyFrom(toVector(plan));
        display.ghost.rotationQuaternion.copyFrom(toQuaternion(M.barRotation(plan)));
    }
    const shown = holders().length === 2 && scenario !== 'carry' && scenario !== 'push' && scenario !== 'hand';
    display.betweenSign.mesh.setEnabled(shown);
    if (shown) {
        display.betweenSign.mesh.position.copyFrom(bar.position).addInPlaceFromFloats(0, 0.34, 0);
        const size = Math.hypot.apply(null, yielding.between.force);
        writeSign(display.betweenSign, 'hands pull', size.toFixed(0) + ' N', size > 10 ? '#dc2626' : '#16a34a');
    }
}

function millimetres(value) {
    return (value * 1000).toFixed(1) + ' mm';
}

function updateReadouts() {
    updateDisplay();
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    text('demo-stage', autoDemo ? scenarioSettings().label : 'Auto Demo is off: choose a scenario and run its program.');
    text('program-step', task.step ? (task.index + 1) + ' / ' + task.program.length + ': ' + task.step.label
        : task.state === 'DONE' ? 'done' : task.state === 'FAILED' ? 'failed' : '--');
    text('result', task.state === 'FAILED' ? 'FAILED: ' + task.failure
        : task.state === 'DONE' ? 'Done in ' + task.seconds.toFixed(1) + ' s' : task.busy ? 'running' : '--');
    text('counts', runs.done + ' / ' + runs.failed);
    for (const arm of [arms.A, arms.B]) {
        const id = 'arm-' + arm.key.toLowerCase();
        text(id + '-grasp', arm.grasp.state + (arm.target ? ' (' + arm.target + ')' : ''));
        text(id + '-slip', arm.grasp.anchor
            ? millimetres(arm.grasp.slip) + ' / ' + arm.grasp.turn.toFixed(1) + ' deg' : '--');
        text(id + '-error', millimetres(arm.toolError));
    }
    const bar = objects.bar.mesh;
    const plan = plannedBar(0);
    text('bar-off', holders().length === 2
        ? millimetres(Math.hypot(bar.position.x - plan.x, bar.position.y - plan.y, bar.position.z - plan.z)) + ' / ' +
            quaternionAngle(bar.rotationQuaternion, toQuaternion(M.barRotation(plan))).toFixed(1) + ' deg' : '--');
    const both = holders().length === 2;
    const newtons = function (v) { return (Math.abs(v) < 0.05 ? 0 : v).toFixed(1); };
    text('yield-state', yielding.whole ? 'to each other and to a push' : yielding.inner ? 'to each other' : 'no');
    text('weighed', weighing && weighing.mass ? weighing.mass.toFixed(2) + ' kg' : '--');
    text('felt', yielding.whole && both ? yielding.outside.force.map(newtons).join(' / ') + ' N' : '--');
    text('given', yielding.whole && both ? yielding.off.shift.map(function (v) { return newtons(v * 1000); }).join(' / ') + ' mm' : '--');
    text('between', both ? newtons(Math.hypot.apply(null, yielding.between.force)) + ' N (most ' + newtons(stats.between) + ' N)' : '--');
    text('bar-tilt', objectTilt(objects.bar).toFixed(1) + ' deg');
    text('baton-bottom', (objectBottom(objects.baton) - L.trayHeight).toFixed(3) + ' m');
    text('both-seconds', stats.bothSeconds.toFixed(2) + ' s');
    text('arm-distance', isFinite(stats.nearestArms)
        ? armDistance().toFixed(2) + ' m (least ' + stats.nearestArms.toFixed(2) + ' m)' : '--');
    text('time', (physicsTicks * TIME_STEP).toFixed(1) + ' s');
    document.getElementById('run').disabled = autoDemo || task.busy;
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
    return arms.A.aggregates.concat(arms.B.aggregates, fixtures,
        [objects.baton.aggregate, objects.bar.aggregate]);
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

function setGripForce(value) {
    gripForce = value;
}

function setBarMass(value) {
    barMass = value;
    const properties = objects.bar.aggregate.body.getMassProperties();
    properties.mass = value;
    objects.bar.aggregate.body.setMassProperties(properties);
}

function setStiffness(value) {
    stiffness = value;
    yielding.settings.stiffness = value;
}

function setHandPush(axis, value) {
    handPush[axis] = value;
}

function setLag(value) {
    lag = value;
}

// A new scene. The Auto Demo keeps its count of programs from stage to stage.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
    }
    physicsViewer.dispose();
    for (const arm of [arms.A, arms.B]) {
        arm.constraints.forEach(function (constraint) { constraint.dispose(); });
    }
    shapeBodies().forEach(function (aggregate) { aggregate.dispose(); });
    scene.dispose();
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
    gripForce = 35;
    barMass = L.bar.mass;
    stiffness = ForceYielding.defaults.stiffness;
    handPush = [0, 0, 0];
    scene = createScene();
    syncControls();
}

function syncSliders() {
    const set = function (id, value, label) {
        document.getElementById(id).value = value;
        document.getElementById(id + '-value').textContent = label;
    };
    set('grip-force', gripForce, gripForce.toFixed(0) + ' N');
    set('bar-mass', barMass, barMass.toFixed(1) + ' kg');
    set('lag', lag, lag.toFixed(2) + ' s');
    set('stiffness', stiffness, stiffness.toFixed(0) + ' N/m');
    ['x', 'y', 'z'].forEach(function (axis, index) {
        set('push-' + axis, handPush[index], handPush[index].toFixed(0) + ' N');
    });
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
    document.getElementById('grip-force').addEventListener('input', function (event) {
        setGripForce(Number(event.target.value));
        syncSliders();
    });
    document.getElementById('bar-mass').addEventListener('input', function (event) {
        setBarMass(Number(event.target.value));
        syncSliders();
    });
    document.getElementById('lag').addEventListener('input', function (event) {
        setLag(Number(event.target.value));
        syncSliders();
    });
    document.getElementById('stiffness').addEventListener('input', function (event) {
        setStiffness(Number(event.target.value));
        syncSliders();
    });
    ['x', 'y', 'z'].forEach(function (axis, index) {
        document.getElementById('push-' + axis).addEventListener('input', function (event) {
            setHandPush(index, Number(event.target.value));
            syncSliders();
        });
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
