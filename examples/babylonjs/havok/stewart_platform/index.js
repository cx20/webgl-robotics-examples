const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const GRAVITY = 9.81;
const MM = 0.001;
// The base in the scene (m): a disc on the floor, with the joints of the
// legs at the height `joints`. This point over the middle of the disc is the
// origin of the frame of the base.
const BASE = { radius: 0.66, height: 0.06, joints: 0.12 };
// A leg is a tube with a rod that slides in it. Both are as long as `length`.
const LOWER = { length: 0.50, radius: 0.035, mass: 1.0 };
const UPPER = { length: 0.50, radius: 0.022, mass: 0.5 };
// The load is drawn as a cylinder on the plate.
const LOAD = { radius: 0.13, height: 0.13 };
// A motor may run this fast (m/s).
const LEG_SPEED = 0.6;
// The plate has arrived when its motion has ended, every leg is this near
// (m) to its command and the plate is this slow (m/s).
const READY = { length: 0.0006, speed: 0.01 };
// The plate is "off its command" beyond these distances (m, deg).
const OFF = { distance: 0.025, angle: 4 };
// Stop Program slows the plate down on its way in this time (s).
const STOP_SECONDS = 0.3;
// The ball lies still at its target inside these limits (m, m/s) for this
// long (s).
const REST = { distance: 0.012, speed: 0.02, seconds: 0.4 };
// The speed of the ball on the plate is smoothed with this time constant (s).
const BALL_FILTER = 0.03;
// The forward kinematics are solved on every tenth physics tick.
const FORWARD_TICKS = 10;
const LEG_COLORS = ['#d64b4b', '#e89538', '#d8b52a', '#20a69a', '#387ace', '#7356c5'];
// Auto Demo waits this long after a stage, and after a failure.
const DEMO_PAUSE_SECONDS = 1;
const DEMO_FAILURE_SECONDS = 3;
// After a load or a ball is taken away, it waits this long.
const DEMO_CLEAR_SECONDS = 0.6;
// Collision groups.
const GROUP = { world: 1, plate: 2, ball: 4, leg: 8 };
// The physics viewer draws the shapes as white lines. At full strength they
// would hide the thin legs and the ball, so they are drawn this strong.
const SHAPE_ALPHA = 0.3;

let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let shadow;
let physicsViewer;
let robot;
let ball;
let task;
let stats;
let physicsTicks = 0;
let autoDemo = false;
let paused = false;
let shapesVisible = true;
// The stage of the Auto Demo that runs or ran last, and the time to the next.
let demoStage = -1;
let demoWait = 0;
let programName = '';
let message = '';
// The motion in progress: a move, a pattern or the balance of the ball.
let motion = null;
// Share of its speed at which the motion runs: 1, or less while it is stopped.
let pace = 1;
let halting = false;
// The six numbers of the commanded pose.
let commandCoords;
let loadMass = 0;
// Which leg lacks force in the commanded pose, as a part of a failure message.
let overload = '';
let lastPlatePosition = null;
let plateSpeed = 0;
let marks;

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

function worldPoint(mesh, local) {
    return mesh.position.add(rotate(local, mesh.rotationQuaternion));
}

// A point of the frame of the base ([x, y, z]) in the scene. Both have Y up,
// and the rotations of StewartKinematics are those of the scene.
function toScene(point) {
    return new BABYLON.Vector3(point[0], point[1] + BASE.joints, point[2]);
}

// Havok rounds the edges of a box or cylinder shape, and the physics viewer
// draws only the core of the shape, smaller by the radius of the edges on
// every side: 15 mm for a box and 5% of its smallest dimension for a
// cylinder. A convex hull has a radius of 1.5% of its smallest dimension, so
// the cylinders of this sample are convex hulls. A cylinder shape of Havok is
// a prism with 16 sides, and so is its hull here. The legs touch nothing, so
// a prism of 8 sides stands for them: it has half the lines to draw. The body
// keeps the mass properties of the cylinder.
function hullCylinder(mesh, options, currentScene) {
    const size = mesh.getBoundingInfo().boundingBox.extendSize.scale(2);
    const source = BABYLON.MeshBuilder.CreateCylinder('hull-source',
        { diameter: size.x, height: size.y, tessellation: options.sides || 16 }, currentScene);
    const aggregate = new BABYLON.PhysicsAggregate(mesh, BABYLON.PhysicsShapeType.CONVEX_HULL,
        { mass: options.mass, friction: options.friction, restitution: options.restitution, mesh: source }, currentScene);
    source.dispose();
    if (options.mass > 0) {
        const x = size.x * size.x;
        const y = size.y * size.y;
        // Havok takes the moments of inertia for a mass of 1.
        aggregate.body.setMassProperties({
            mass: options.mass,
            centerOfMass: BABYLON.Vector3.Zero(),
            inertia: new BABYLON.Vector3((3 * x / 4 + y) / 12, x / 8, (3 * x / 4 + y) / 12),
            inertiaOrientation: BABYLON.Quaternion.Identity()
        });
        aggregate.body.setLinearDamping(0.02);
        aggregate.body.setAngularDamping(0.05);
        currentScene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(
            aggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
    }
    return aggregate;
}

function createRobot(currentScene) {
    const aggregates = [];
    const constraints = [];
    const A = BABYLON.PhysicsConstraintAxis;
    const PLATE = StewartMotion.PLATE;
    const geometry = StewartKinematics.geometry;
    const home = StewartKinematics.pose(StewartKinematics.home);
    const start = StewartKinematics.legs(home);

    function cylinder(name, diameter, height, position, rotation, mass, color, membership, collide, sides) {
        const mesh = BABYLON.MeshBuilder.CreateCylinder(name, { diameter: diameter, height: height, tessellation: 32 }, currentScene);
        mesh.position.copyFrom(position);
        mesh.rotationQuaternion = rotation.clone();
        mesh.material = material(name + '-material', color, currentScene);
        if (mass > 0) {
            shadow.addShadowCaster(mesh);
        } else {
            mesh.receiveShadows = true;
        }
        const aggregate = hullCylinder(mesh, { mass: mass, friction: 0.6, restitution: 0, sides: sides }, currentScene);
        aggregate.shape.filterMembershipMask = membership;
        aggregate.shape.filterCollideMask = collide;
        aggregates.push(aggregate);
        return mesh;
    }

    const identity = BABYLON.Quaternion.Identity();
    const base = cylinder('base', 2 * BASE.radius, BASE.height, new BABYLON.Vector3(0, BASE.height / 2, 0), identity, 0,
        '#48576b', GROUP.world, GROUP.ball);
    const plate = cylinder('plate', 2 * PLATE.radius, PLATE.thickness, toScene(home.position), identity, PLATE.mass,
        '#34465e', GROUP.plate, GROUP.ball);
    plate.physicsBody.shape.material = { friction: 0.6, staticFriction: 0.6, restitution: 0 };
    // The load: drawn on the plate, and part of its mass.
    const load = BABYLON.MeshBuilder.CreateCylinder('load', { diameter: 2 * LOAD.radius, height: LOAD.height, tessellation: 32 }, currentScene);
    load.parent = plate;
    load.position.y = PLATE.thickness / 2 + LOAD.height / 2;
    load.material = material('load-material', '#c2410c', currentScene);
    load.isPickable = false;
    load.setEnabled(false);
    shadow.addShadowCaster(load);
    // A line on the plate shows where its X axis points.
    const arrow = BABYLON.MeshBuilder.CreateBox('plate-mark', { width: 0.16, height: 0.002, depth: 0.012 }, currentScene);
    arrow.parent = plate;
    arrow.position.set(PLATE.radius - 0.10, PLATE.thickness / 2 + 0.001, 0);
    arrow.material = material('plate-mark-material', '#f2c94c', currentScene);
    arrow.isPickable = false;
    // The circle on which the ball is led, and a mark where the ball should be.
    const circle = [];
    for (let index = 0; index <= 72; index++) {
        const angle = 2 * Math.PI * index / 72;
        circle.push(new BABYLON.Vector3(StewartMotion.CIRCLE.radius * Math.cos(angle), PLATE.thickness / 2 + 0.001,
            StewartMotion.CIRCLE.radius * Math.sin(angle)));
    }
    const ring = BABYLON.MeshBuilder.CreateLines('ball-circle', { points: circle }, currentScene);
    ring.parent = plate;
    ring.color = BABYLON.Color3.FromHexString('#dbe4ee');
    ring.isPickable = false;
    const target = BABYLON.MeshBuilder.CreateCylinder('ball-target', { diameter: 0.03, height: 0.002, tessellation: 24 }, currentScene);
    target.parent = plate;
    target.position.y = PLATE.thickness / 2 + 0.001;
    target.material = material('ball-target-material', '#f2c94c', currentScene);
    target.material.emissiveColor = BABYLON.Color3.FromHexString('#8a6d1a');
    target.isPickable = false;
    target.setEnabled(false);

    const mountMaterial = material('mount-material', '#8f9cad', currentScene);
    const legs = start.directions.map(function (direction, index) {
        const from = toScene(StewartKinematics.base[index]);
        const to = toScene(start.anchors[index]);
        const along = BABYLON.Vector3.FromArray(direction);
        const rotation = new BABYLON.Quaternion();
        BABYLON.Quaternion.FromUnitVectorsToRef(BABYLON.Axis.Y, along, rotation);
        const mount = BABYLON.MeshBuilder.CreateCylinder('mount-' + (index + 1),
            { diameter: 0.09, height: BASE.joints - BASE.height, tessellation: 24 }, currentScene);
        mount.position.set(from.x, (BASE.joints + BASE.height) / 2, from.z);
        mount.material = mountMaterial;
        mount.isPickable = false;
        const lower = cylinder('leg-tube-' + (index + 1), 2 * LOWER.radius, LOWER.length,
            from.add(along.scale(LOWER.length / 2)), rotation, LOWER.mass, LEG_COLORS[index], GROUP.leg, 0, 8);
        const upper = cylinder('leg-rod-' + (index + 1), 2 * UPPER.radius, UPPER.length,
            to.subtract(along.scale(UPPER.length / 2)), rotation, UPPER.mass, '#56677c', GROUP.leg, 0, 8);
        const foot = new BABYLON.Vector3(0, -LOWER.length / 2, 0);
        const head = new BABYLON.Vector3(0, UPPER.length / 2, 0);
        // On the base: a joint that tilts in two directions and does not let
        // the leg turn about its own axis.
        const across = BABYLON.Vector3.Cross(along, Math.abs(along.x) < 0.9 ? BABYLON.Axis.X : BABYLON.Axis.Z).normalize();
        const universal = new BABYLON.Physics6DoFConstraint({
            pivotA: localPoint(base, from), pivotB: foot,
            axisA: along, axisB: BABYLON.Axis.Y.clone(),
            perpAxisA: across, perpAxisB: rotate(across, rotation.conjugate()),
            collision: false
        }, [
            { axis: A.LINEAR_X, minLimit: 0, maxLimit: 0 },
            { axis: A.LINEAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.LINEAR_Z, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_X, minLimit: 0, maxLimit: 0 }
        ], currentScene);
        base.physicsBody.addConstraint(lower.physicsBody, universal);
        // In the leg: the rod slides in the tube, driven by the motor. The
        // position of this joint is the length of the leg.
        const slider = new BABYLON.Physics6DoFConstraint({
            pivotA: foot.clone(), pivotB: head.clone(),
            axisA: BABYLON.Axis.Y.clone(), axisB: BABYLON.Axis.Y.clone(),
            perpAxisA: BABYLON.Axis.X.clone(), perpAxisB: BABYLON.Axis.X.clone(),
            collision: false
        }, [
            { axis: A.LINEAR_X, minLimit: geometry.minLength, maxLimit: geometry.maxLength },
            { axis: A.LINEAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.LINEAR_Z, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_X, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
        ], currentScene);
        lower.physicsBody.addConstraint(upper.physicsBody, slider);
        slider.setAxisMotorType(A.LINEAR_X, BABYLON.PhysicsConstraintMotorType.VELOCITY);
        slider.setAxisMotorMaxForce(A.LINEAR_X, StewartMotion.LEG.force);
        slider.setAxisMotorTarget(A.LINEAR_X, 0);
        // On the plate: a ball joint.
        const socket = new BABYLON.BallAndSocketConstraint(head.clone(), localPoint(plate, to),
            BABYLON.Axis.Y.clone(), rotate(along, plate.rotationQuaternion.conjugate()), currentScene);
        upper.physicsBody.addConstraint(plate.physicsBody, socket);
        socket.isCollisionsEnabled = false;
        constraints.push(universal, slider, socket);
        return { index: index, lower: lower, upper: upper, slider: slider, foot: foot, head: head,
            command: start.lengths[index], feedRate: 0 };
    });
    return { base: base, plate: plate, load: load, target: target, legs: legs, aggregates: aggregates, constraints: constraints,
        following: [0, 0, 0, 0, 0, 0] };
}

function freshStats() {
    return { loops: 0, failures: 0, stages: {}, poses: [], largestDistance: 0, largestAngle: 0,
        forward: null, largestForward: { distance: 0, angle: 0, iterations: 0 }, ball: {}, load: {} };
}

function createScene() {
    const currentScene = new BABYLON.Scene(engine);
    currentScene.clearColor = new BABYLON.Color4(0.97, 0.98, 0.99, 1);
    currentScene.enablePhysics(new BABYLON.Vector3(0, -GRAVITY, 0), new BABYLON.HavokPlugin(false, havok));
    currentScene.getPhysicsEngine().setTimeStep(TIME_STEP);
    currentScene.getPhysicsEngine().setSubTimeStep(TIME_STEP * 1000);
    // The camera looks down on the plate, so that the ball is in view.
    const camera = new BABYLON.ArcRotateCamera('camera', -Math.PI / 2 - 0.6, 0.95,
        2.5, new BABYLON.Vector3(0, 0.38, 0), currentScene);
    camera.attachControl(canvas, true);
    camera.lowerRadiusLimit = 1.2;
    camera.upperRadiusLimit = 10;
    camera.upperBetaLimit = Math.PI / 2.02;
    camera.wheelDeltaPercentage = 0.01;
    camera.minZ = 0.03;
    const hemi = new BABYLON.HemisphericLight('hemi', new BABYLON.Vector3(0, 1, 0), currentScene);
    hemi.intensity = 0.8;
    hemi.groundColor = new BABYLON.Color3(0.4, 0.4, 0.4);
    const sun = new BABYLON.DirectionalLight('sun', new BABYLON.Vector3(0.4, -1, 0.5), currentScene);
    sun.position.set(-2, 5, -2.5);
    sun.intensity = 0.8;
    shadow = new BABYLON.ShadowGenerator(2048, sun);
    shadow.useBlurExponentialShadowMap = true;
    shadow.blurKernel = 16;
    const ground = BABYLON.MeshBuilder.CreateBox('floor', { width: 8, height: 0.10, depth: 8 }, currentScene);
    ground.position.y = -0.05;
    // The two lights together are brighter than 1 on a face that looks up: a
    // floor in a light colour would be plain white, and the pale parts of
    // the scene would not stand out from it.
    ground.material = material('floor-material', '#8c96a3', currentScene);
    ground.receiveShadows = true;
    const groundAggregate = new BABYLON.PhysicsAggregate(ground, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: 0.8, restitution: 0 }, currentScene);
    groundAggregate.shape.filterMembershipMask = GROUP.world;
    groundAggregate.shape.filterCollideMask = GROUP.ball;
    const lines = [];
    for (let i = -4; i <= 4; i++) {
        lines.push([new BABYLON.Vector3(i, 0.002, -4), new BABYLON.Vector3(i, 0.002, 4)]);
        lines.push([new BABYLON.Vector3(-4, 0.002, i), new BABYLON.Vector3(4, 0.002, i)]);
    }
    const grid = BABYLON.MeshBuilder.CreateLineSystem('grid-1m', { lines: lines }, currentScene);
    grid.color = BABYLON.Color3.FromHexString('#a3b1c2');
    grid.isPickable = false;

    motion = null;
    pace = 1;
    halting = false;
    overload = '';
    commandCoords = StewartMotion.at({});
    loadMass = 0;
    lastPlatePosition = null;
    plateSpeed = 0;
    ball = null;
    marks = { begin: 0 };
    robot = createRobot(currentScene);
    robot.ground = groundAggregate;
    physicsViewer = new BABYLON.Debug.PhysicsViewer(currentScene);
    task = new StewartTask({ move: startMove, pattern: startPattern, ball: setBall, balance: startBalance, push: pushBall,
        load: function (step) { setLoad(step.mass); }, mark: mark, failed: programFailed });
    stats = freshStats();
    currentScene.onBeforePhysicsObservable.add(function () { control(TIME_STEP); });
    currentScene.onAfterPhysicsObservable.add(function () { physicsTicks++; });
    currentScene.onAfterRenderObservable.add(updateReadouts);
    return currentScene;
}

// Length of a leg as its bodies have it (m).
function measureLeg(leg) {
    const offset = worldPoint(leg.upper, leg.head).subtract(worldPoint(leg.lower, leg.foot));
    return BABYLON.Vector3.Dot(offset, rotate(BABYLON.Axis.Y, leg.lower.rotationQuaternion));
}

function measuredLengths() {
    return robot.legs.map(measureLeg);
}

// The pose of the plate as its body has it.
function physicalPose() {
    const position = robot.plate.position;
    const rotation = robot.plate.rotationQuaternion;
    return { position: [position.x, position.y - BASE.joints, position.z],
        rotation: [rotation.x, rotation.y, rotation.z, rotation.w] };
}

function commandPose() {
    return StewartKinematics.pose(commandCoords);
}

// How far the plate is from its command: { distance (m), angle (deg) }.
function poseError() {
    const command = commandPose();
    const physical = physicalPose();
    return {
        distance: Math.hypot(command.position[0] - physical.position[0], command.position[1] - physical.position[1],
            command.position[2] - physical.position[2]),
        angle: StewartKinematics.angleBetween(command.rotation, physical.rotation)
    };
}

// The weights that the legs carry.
function loads() {
    const list = [{ mass: StewartMotion.PLATE.mass + 6 * UPPER.mass, at: [0, 0, 0] }];
    if (loadMass > 0) {
        list.push({ mass: loadMass, at: [0, StewartMotion.PLATE.loadHeight, 0] });
    }
    return list;
}

// The largest force that a leg needs to hold the plate at rest in the
// commanded pose: { force (N), leg }.
function largestLegForce() {
    const forces = StewartKinematics.legForces(commandPose(), loads(), GRAVITY);
    let result = { force: 0, leg: 0 };
    (forces || []).forEach(function (force, index) {
        if (Math.abs(force) > result.force) {
            result = { force: Math.abs(force), leg: index + 1 };
        }
    });
    return result;
}

// Puts a load of `mass` kg on the plate, or takes it away with 0.
function setLoad(mass) {
    const PLATE = StewartMotion.PLATE;
    loadMass = mass;
    robot.load.setEnabled(mass > 0);
    const total = PLATE.mass + mass;
    const center = mass * PLATE.loadHeight / total;
    const radius = PLATE.radius * PLATE.radius;
    const loadRadius = LOAD.radius * LOAD.radius;
    // Moments of inertia of two cylinders about their common centre, for a mass of 1.
    const side = (PLATE.mass * ((3 * radius + PLATE.thickness * PLATE.thickness) / 12 + center * center) +
        mass * ((3 * loadRadius + LOAD.height * LOAD.height) / 12 + Math.pow(PLATE.loadHeight - center, 2))) / total;
    const turn = (PLATE.mass * radius / 2 + mass * loadRadius / 2) / total;
    robot.plate.physicsBody.setMassProperties({ mass: total, centerOfMass: new BABYLON.Vector3(0, center, 0),
        inertia: new BABYLON.Vector3(side, turn, side), inertiaOrientation: BABYLON.Quaternion.Identity() });
    document.getElementById('load').value = mass;
    document.getElementById('load-value').textContent = mass.toFixed(0) + ' kg';
}

function removeBall() {
    if (ball) {
        physicsViewer.hideBody(ball.aggregate.body);
        ball.aggregate.dispose();
        ball.texture.dispose();
        ball.mesh.material.dispose();
        ball.mesh.dispose();
        ball = null;
    }
}

// A step of a program: puts a ball on the plate at step.drop ([x, z] on the
// plate), or takes the ball away.
function setBall(step) {
    removeBall();
    if (!step.drop) {
        return;
    }
    const BALL = StewartMotion.BALL;
    const mesh = BABYLON.MeshBuilder.CreateSphere('ball', { diameter: 2 * BALL.radius, segments: 24 }, scene);
    mesh.position.copyFrom(worldPoint(robot.plate,
        new BABYLON.Vector3(step.drop[0], StewartMotion.PLATE.thickness / 2 + BALL.radius + 0.002, step.drop[1])));
    mesh.rotationQuaternion = BABYLON.Quaternion.Identity();
    const look = material('ball-material', '#d64b4b', scene);
    // Two colours show that the ball rolls.
    const texture = new BABYLON.DynamicTexture('ball-texture', { width: 64, height: 32 }, scene, false);
    const context = texture.getContext();
    context.fillStyle = '#d64b4b';
    context.fillRect(0, 0, 64, 32);
    context.fillStyle = '#f4f6f9';
    context.fillRect(0, 0, 16, 32);
    context.fillRect(32, 0, 16, 32);
    texture.update();
    look.diffuseTexture = texture;
    look.diffuseColor.set(1, 1, 1);
    mesh.material = look;
    shadow.addShadowCaster(mesh);
    const aggregate = new BABYLON.PhysicsAggregate(mesh, BABYLON.PhysicsShapeType.SPHERE,
        { mass: BALL.mass, friction: 0.6, restitution: 0 }, scene);
    aggregate.shape.filterMembershipMask = GROUP.ball;
    aggregate.shape.filterCollideMask = GROUP.world | GROUP.plate;
    aggregate.body.setLinearDamping(0);
    aggregate.body.setAngularDamping(0.02);
    scene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(
        aggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
    if (shapesVisible) {
        showShape(aggregate.body);
    }
    ball = { mesh: mesh, aggregate: aggregate, texture: texture, position: [step.drop[0], step.drop[1]], velocity: [0, 0],
        height: 0, restSeconds: 0, target: [0, 0], distance: 0, seconds: 0 };
    stats.ball = { largestOnCircle: 0 };
}

// A step of a program: the ball gets a push from outside, as a finger would
// give it. This is the only time that anything but the plate and gravity acts
// on the ball.
function pushBall(step) {
    if (!ball) {
        return;
    }
    ball.aggregate.body.applyImpulse(new BABYLON.Vector3(step.impulse[0], 0, step.impulse[1]), ball.mesh.position);
    stats.ball.pushedAt = ball.seconds;
    stats.ball.pushExcursion = 0;
}

// Where the ball is on the plate, as a camera over the plate would see it.
function senseBall(dt) {
    const local = localPoint(robot.plate, ball.mesh.position);
    const share = Math.min(1, dt / BALL_FILTER);
    ball.velocity = [ball.velocity[0] + ((local.x - ball.position[0]) / dt - ball.velocity[0]) * share,
        ball.velocity[1] + ((local.z - ball.position[1]) / dt - ball.velocity[1]) * share];
    ball.position = [local.x, local.z];
    ball.height = local.y;
    ball.seconds += dt;
}

function ballLost() {
    return !!ball && (Math.hypot(ball.position[0], ball.position[1]) > StewartMotion.PLATE.radius ||
        ball.height < -0.05);
}

// Starts the move of a program step. Returns '' or the reason why a pose on
// the way cannot be reached.
function startMove(step) {
    const from = Object.assign({}, commandCoords);
    for (let index = 1; index <= 20; index++) {
        const result = StewartKinematics.inverse(StewartKinematics.pose(StewartMotion.blend(from, step.pose, index / 20)));
        if (!result.reachable) {
            return result.reason;
        }
    }
    motion = { kind: 'move', from: from, to: Object.assign({}, step.pose), seconds: step.seconds, elapsed: 0 };
    pace = 1;
    halting = false;
    return '';
}

function startPattern(step) {
    motion = { kind: 'pattern', name: step.name, seconds: step.seconds, elapsed: 0 };
    pace = 1;
    halting = false;
}

function startBalance(step) {
    motion = { kind: 'balance', target: step.target, elapsed: 0, push: [0, 0],
        tilt: { roll: commandCoords.roll, pitch: commandCoords.pitch } };
}

// The pose that the motion asks for after `elapsed` s.
function motionCoords(elapsed) {
    return motion.kind === 'move' ? StewartMotion.moving(motion.from, motion.to, elapsed, motion.seconds)
        : StewartMotion.ride(Math.min(elapsed, motion.seconds));
}

// Advances the motion by one step and gives the legs their commands.
function updateCommand(dt) {
    const previous = robot.legs.map(function (leg) { return leg.command; });
    let next = null;
    if (motion && motion.kind === 'balance') {
        motion.elapsed += dt;
        let wanted = { roll: 0, pitch: 0 };
        if (ball) {
            const target = motion.target === 'circle' ? StewartMotion.circleTarget(motion.elapsed)
                : { position: [0, 0], velocity: [0, 0], acceleration: null };
            ball.target = target.position;
            wanted = StewartMotion.ballTilt(
                [target.position[0] - ball.position[0], target.position[1] - ball.position[1]],
                [target.velocity[0] - ball.velocity[0], target.velocity[1] - ball.velocity[1]], target.acceleration,
                motion, Math.hypot(ball.velocity[0], ball.velocity[1]), dt);
        }
        const share = Math.min(1, dt / StewartMotion.CONTROL.lag);
        motion.tilt.roll += (wanted.roll - motion.tilt.roll) * share;
        motion.tilt.pitch += (wanted.pitch - motion.tilt.pitch) * share;
        commandCoords = StewartMotion.at({ roll: motion.tilt.roll, pitch: motion.tilt.pitch });
    } else if (motion) {
        if (halting) {
            pace = Math.max(0, pace - dt / STOP_SECONDS);
        }
        motion.elapsed = Math.min(motion.seconds, motion.elapsed + dt * pace);
        commandCoords = motionCoords(motion.elapsed);
        if (motion.elapsed >= motion.seconds || pace <= 0) {
            motion = null;
        } else {
            next = motionCoords(motion.elapsed + dt * pace);
        }
    }
    if (!motion) {
        pace = 1;
        halting = false;
    }
    const now = StewartKinematics.inverse(commandPose());
    // The feed-forward of a leg is the speed that the motion plans for the
    // step that begins now. While the ball is led there is no plan, and it
    // is the speed of the last step.
    const ahead = next ? StewartKinematics.inverse(StewartKinematics.pose(next)).lengths : null;
    robot.legs.forEach(function (leg, index) {
        leg.command = Math.min(StewartKinematics.geometry.maxLength,
            Math.max(StewartKinematics.geometry.minLength, now.lengths[index]));
        leg.feedRate = ahead ? (ahead[index] - now.lengths[index]) / dt : (leg.command - previous[index]) / dt;
    });
}

// A mark of the running program.
function mark(name, data) {
    if (name === 'begin') {
        marks.begin = task.seconds;
        stats.largestDistance = 0;
        stats.largestAngle = 0;
        stats.poses = [];
    } else if (name === 'pose') {
        const error = poseError();
        stats.poses.push({ key: data.key, distance: error.distance, angle: error.angle });
    } else if (name === 'centered' && ball) {
        stats.ball.centerSeconds = ball.seconds;
        stats.ball.centerDistance = ball.distance;
    } else if (name === 'recovered' && ball) {
        stats.ball.recoverSeconds = ball.seconds - stats.ball.pushedAt;
    } else if (name === 'circled') {
        stats.ball.circled = true;
    } else if (name === 'held') {
        const error = poseError();
        stats.load = { mass: loadMass, distance: error.distance, angle: error.angle, force: largestLegForce() };
    }
}

// After a failure the plate holds where it is: its command is its pose.
function programFailed() {
    motion = null;
    pace = 1;
    halting = false;
    const physical = physicalPose();
    commandCoords = StewartKinematics.coordinates(physical);
    robot.legs.forEach(function (leg) { leg.feedRate = 0; });
}

function taskContext() {
    const error = poseError();
    return {
        ready: (!motion || motion.kind === 'balance') && plateSpeed < READY.speed &&
            robot.following.every(function (value) { return Math.abs(value) < READY.length; }),
        off: error.distance > OFF.distance || error.angle > OFF.angle,
        ballLost: ballLost(),
        ballAtRest: !!ball && ball.restSeconds >= REST.seconds
    };
}

// Starts a program. `name` is the key of a stage, or 'manual'.
function runProgram(name, program) {
    programName = name;
    message = '';
    // A load that the legs cannot hold pushes the plate away from its
    // command. A program starts from where the plate is.
    const error = poseError();
    if (!motion && (error.distance > 0.001 || error.angle > 0.2)) {
        commandCoords = StewartKinematics.coordinates(physicalPose());
    }
    task.run(program);
    if (!task.busy) {
        programEnded();
    }
}

function runStage(index) {
    const stage = StewartMotion.stages[index];
    runProgram(stage.key, stage.program());
}

// Records how the program ended, and sets the time to the next stage.
function programEnded() {
    const stage = StewartMotion.stages.find(function (entry) { return entry.key === programName; });
    const failed = task.state === 'FAILED';
    if (stage) {
        stats.stages[stage.key] = { seconds: task.seconds - marks.begin, failed: failed, failure: task.failure,
            distance: stats.largestDistance, angle: stats.largestAngle };
    }
    if (failed) {
        const expected = stage && stage.fails;
        message = (expected ? 'Failed, as it should: ' : 'Failed: ') + task.failure +
            (task.failure === 'The plate does not follow its command' ? overload : '') + '.';
        if (!expected) {
            stats.failures++;
        }
    } else if (task.state === 'DONE') {
        message = stage ? stage.name + ': done in ' + (task.seconds - marks.begin).toFixed(1) + ' s.' : 'Done.';
    }
    demoWait = failed ? DEMO_FAILURE_SECONDS : DEMO_PAUSE_SECONDS;
}

// Auto Demo: the stages one after the other, each loop without ball and
// load. After a failure that should not happen it starts over.
function updateDemo(dt) {
    if (task.busy) {
        return;
    }
    demoWait -= dt;
    if (demoWait > 0) {
        return;
    }
    if (ball || loadMass > 0) {
        // The plate is cleared first, and comes to rest without its load.
        removeBall();
        setLoad(0);
        demoWait = DEMO_CLEAR_SECONDS;
        return;
    }
    const stages = StewartMotion.stages;
    const last = stages[demoStage];
    const unexpected = last && task.state === 'FAILED' && !last.fails;
    demoStage = unexpected ? 0 : (demoStage + 1) % stages.length;
    if (demoStage === 0 && last && !unexpected) {
        stats.loops++;
    }
    runStage(demoStage);
}

function control(dt) {
    const measured = measuredLengths();
    const position = robot.plate.position;
    plateSpeed = lastPlatePosition ? BABYLON.Vector3.Distance(position, lastPlatePosition) / dt : 0;
    lastPlatePosition = position.clone();
    robot.following = robot.legs.map(function (leg, index) { return leg.command - measured[index]; });
    if (ball) {
        senseBall(dt);
        ball.distance = Math.hypot(ball.position[0] - ball.target[0], ball.position[1] - ball.target[1]);
        const still = ball.distance < REST.distance && Math.hypot(ball.velocity[0], ball.velocity[1]) < REST.speed;
        ball.restSeconds = still ? ball.restSeconds + dt : 0;
        if (motion && motion.kind === 'balance' && motion.target === 'circle') {
            stats.ball.largestOnCircle = Math.max(stats.ball.largestOnCircle, ball.distance);
        }
        if (stats.ball.pushedAt !== undefined && stats.ball.recoverSeconds === undefined) {
            stats.ball.pushExcursion = Math.max(stats.ball.pushExcursion, ball.distance);
        }
    }
    const wasBusy = task.busy;
    if (wasBusy) {
        // What the legs need in the pose that is asked for now, in case the
        // program fails in this step: after that the command is another.
        const need = largestLegForce();
        overload = need.force > StewartMotion.LEG.force
            ? '. Leg ' + need.leg + ' needs ' + need.force.toFixed(0) + ' N to hold the plate there, and its motor has ' +
                StewartMotion.LEG.force + ' N' : '';
    }
    task.update(dt, taskContext());
    if (wasBusy && !task.busy) {
        programEnded();
    }
    if (autoDemo) {
        updateDemo(dt);
    }
    updateCommand(dt);
    robot.legs.forEach(function (leg, index) {
        const velocity = Math.min(LEG_SPEED, Math.max(-LEG_SPEED,
            leg.feedRate + StewartMotion.LEG.gain * (leg.command - measured[index])));
        leg.slider.setAxisMotorTarget(BABYLON.PhysicsConstraintAxis.LINEAR_X, velocity);
    });
    if (task.busy) {
        const error = poseError();
        stats.largestDistance = Math.max(stats.largestDistance, error.distance);
        stats.largestAngle = Math.max(stats.largestAngle, error.angle);
    }
    if (physicsTicks % FORWARD_TICKS === 0) {
        updateForward(measured);
    }
}

// Forward kinematics: the pose from the six measured leg lengths, and how far
// it is from the pose of the body of the plate.
function updateForward(measured) {
    const result = StewartKinematics.forward(measured, stats.forward && stats.forward.converged ? stats.forward.pose : null);
    const physical = physicalPose();
    result.distance = Math.hypot(result.pose.position[0] - physical.position[0], result.pose.position[1] - physical.position[1],
        result.pose.position[2] - physical.position[2]);
    result.angle = StewartKinematics.angleBetween(result.pose.rotation, physical.rotation);
    stats.forward = result;
    if (result.converged) {
        stats.largestForward.distance = Math.max(stats.largestForward.distance, result.distance);
        stats.largestForward.angle = Math.max(stats.largestForward.angle, result.angle);
        stats.largestForward.iterations = Math.max(stats.largestForward.iterations, result.iterations);
    }
}

function updateReadouts() {
    if (!robot || !stats) {
        return;
    }
    const measured = measuredLengths();
    const physical = physicalPose();
    if (!Number.isFinite(physical.position[0] + physical.position[1] + physical.rotation[3] + measured[0])) {
        reportError(new Error('Non-finite physics state. Reload the page to restart.'));
        return;
    }
    robot.target.setEnabled(!!ball);
    if (ball) {
        robot.target.position.x = ball.target[0];
        robot.target.position.z = ball.target[1];
    }
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    const stages = StewartMotion.stages;
    const stage = stages.find(function (entry) { return entry.key === programName; });
    const coords = StewartKinematics.coordinates(physical);
    const error = poseError();
    text('demo-stage', autoDemo
        ? (demoStage < 0 ? 'Starting' : (demoStage + 1) + ' of ' + stages.length + ': ' + stages[demoStage].name)
        : (stage && task.busy ? stage.name : 'Manual'));
    text('program-step', task.step ? task.step.label : '–');
    text('result', message || '–');
    // One digit, and no "-0.0".
    const fixed = function (value) { return (Math.round(value * 10) / 10 + 0).toFixed(1); };
    text('pose-position', fixed(coords.x / MM) + ' / ' + fixed(coords.z / MM) + ' / ' + fixed(coords.y / MM) + ' mm');
    text('pose-angles', fixed(coords.roll) + ' / ' + fixed(coords.pitch) + ' / ' + fixed(coords.yaw) + ' deg');
    text('pose-error', (error.distance / MM).toFixed(1) + ' mm, ' + error.angle.toFixed(2) + ' deg');
    text('pose-worst', (stats.largestDistance / MM).toFixed(1) + ' mm, ' + stats.largestAngle.toFixed(2) + ' deg');
    text('legs', measured.map(function (value) { return (value / MM).toFixed(0); }).join(' / ') + ' mm');
    const need = largestLegForce();
    text('leg-force', need.force.toFixed(0) + ' N of ' + StewartMotion.LEG.force + ' N, leg ' + need.leg);
    const forward = stats.forward;
    text('forward', !forward ? '–' : !forward.converged ? 'no answer'
        : forward.iterations + (forward.iterations === 1 ? ' step, ' : ' steps, ') + (forward.distance / MM).toFixed(2) + ' mm and ' +
            forward.angle.toFixed(3) + ' deg from the body');
    text('ball', ball ? (ball.distance / MM).toFixed(0) + ' mm from its target' : '–');
    // A ball that rolls without slipping moves as fast as its spin times its radius.
    text('ball-rolling', ball ? (ball.aggregate.body.getLinearVelocity().length() / MM).toFixed(0) + ' / ' +
        (ball.aggregate.body.getAngularVelocity().length() * StewartMotion.BALL.radius / MM).toFixed(0) + ' mm/s' : '–');
    text('ball-push', stats.ball.recoverSeconds !== undefined
        ? (stats.ball.pushExcursion / MM).toFixed(0) + ' mm away, back after ' + stats.ball.recoverSeconds.toFixed(1) + ' s' : '–');
    text('ball-circle', stats.ball.circled ? 'within ' + (stats.ball.largestOnCircle / MM).toFixed(0) + ' mm of its target' : '–');
    text('counts', stats.loops + ' / ' + stats.failures);
    text('time', (physicsTicks * TIME_STEP).toFixed(2) + ' s' + (paused ? ' (paused)' : ''));
    syncButtons();
}

// The pose in the target fields.
function targetFromControls() {
    const value = function (id) { return Number(document.getElementById(id).value); };
    return { x: value('target-x') * MM, y: value('target-y') * MM, z: value('target-z') * MM,
        roll: value('target-roll'), pitch: value('target-pitch'), yaw: value('target-yaw') };
}

function updateReach() {
    const target = targetFromControls();
    const output = document.getElementById('reach');
    if (!Object.values(target).every(Number.isFinite)) {
        output.textContent = 'Not a number';
        return;
    }
    const result = StewartKinematics.inverse(StewartKinematics.pose(target));
    output.textContent = result.reachable ? 'Reachable' : 'Out of reach. ' + result.reason + '.';
}

// The manual controls work while no program runs.
function syncButtons() {
    const idle = !autoDemo && !task.busy && !halting;
    document.getElementById('run').textContent = !autoDemo && task.busy ? 'Stop Program' : 'Run Program';
    document.getElementById('run').disabled = autoDemo;
    for (const id of ['program', 'move', 'home', 'load', 'target-x', 'target-y', 'target-z', 'target-roll', 'target-pitch',
        'target-yaw']) {
        document.getElementById(id).disabled = !idle;
    }
}

// Ends the program. A move or a pattern slows down on its way and stops; the
// ball is taken away.
function stopProgram() {
    task.stop();
    if (motion && motion.kind === 'balance') {
        motion = null;
    } else if (motion) {
        halting = true;
    }
    removeBall();
    message = 'Stopped.';
}

function setDemo(enabled) {
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    if (task.busy) {
        stopProgram();
    }
    if (enabled) {
        message = '';
        demoStage = -1;
        demoWait = 0.5;
    }
    syncButtons();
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
    physicsTicks++;
    updateReadouts();
}

// Shows the collision shape of a body.
function showShape(body) {
    const mesh = physicsViewer.showBody(body);
    if (mesh && mesh.material) {
        mesh.material.alpha = SHAPE_ALPHA;
    }
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    const bodies = robot.aggregates.map(function (aggregate) { return aggregate.body; })
        .concat(ball ? [ball.aggregate.body] : []);
    for (const body of bodies) {
        if (visible) {
            showShape(body);
        } else {
            physicsViewer.hideBody(body);
        }
    }
}

function resetSimulation() {
    removeBall();
    physicsViewer.dispose();
    robot.constraints.forEach(function (constraint) { constraint.dispose(); });
    robot.aggregates.forEach(function (aggregate) { aggregate.dispose(); });
    robot.ground.dispose();
    scene.dispose();
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    programName = '';
    message = '';
    scene = createScene();
    syncControls();
}

function syncControls() {
    document.getElementById('shapes').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    document.getElementById('program').value = StewartMotion.stages[0].key;
    const home = StewartKinematics.home;
    document.getElementById('target-x').value = (home.x / MM).toFixed(0);
    document.getElementById('target-y').value = (home.y / MM).toFixed(0);
    document.getElementById('target-z').value = (home.z / MM).toFixed(0);
    document.getElementById('target-roll').value = home.roll;
    document.getElementById('target-pitch').value = home.pitch;
    document.getElementById('target-yaw').value = home.yaw;
    shapesVisible = true;
    setLoad(0);
    setDemo(true);
    setPhysicsShapes(true);
    updateReach();
    updateReadouts();
}

// Time of a manual move (s): no faster than 0.15 m/s and 25 deg/s.
function moveSeconds(from, to) {
    const distance = Math.hypot(to.x - from.x, to.y - from.y, to.z - from.z);
    const angle = Math.max(Math.abs(to.roll - from.roll), Math.abs(to.pitch - from.pitch), Math.abs(to.yaw - from.yaw));
    return Math.max(0.6, 1.875 * distance / 0.15, 1.875 * angle / 25);
}

function setupControls() {
    const program = document.getElementById('program');
    StewartMotion.stages.forEach(function (stage, index) {
        program.add(new Option((index + 1) + '. ' + stage.name, stage.key));
    });
    document.getElementById('run').addEventListener('click', function () {
        if (task.busy) {
            stopProgram();
        } else {
            removeBall();
            runStage(StewartMotion.stages.findIndex(function (stage) { return stage.key === program.value; }));
        }
    });
    for (const id of ['target-x', 'target-y', 'target-z', 'target-roll', 'target-pitch', 'target-yaw']) {
        document.getElementById(id).addEventListener('input', updateReach);
        document.getElementById(id).addEventListener('change', updateReach);
    }
    document.getElementById('move').addEventListener('click', function () {
        const target = targetFromControls();
        if (!Object.values(target).every(Number.isFinite)) {
            message = 'The target is not a number.';
            return;
        }
        runProgram('manual', [{ op: 'move', pose: target, seconds: moveSeconds(commandCoords, target), label: 'To the target pose' }]);
    });
    document.getElementById('home').addEventListener('click', function () {
        const target = StewartMotion.at({});
        runProgram('manual', [{ op: 'move', pose: target, seconds: moveSeconds(commandCoords, target), label: 'Home' }]);
    });
    const load = document.getElementById('load');
    load.addEventListener('input', function () { setLoad(Number(load.value)); });
    document.getElementById('demo').addEventListener('change', function (event) { setDemo(event.target.checked); });
    document.getElementById('shapes').addEventListener('change', function (event) { setPhysicsShapes(event.target.checked); });
    document.getElementById('pause').addEventListener('click', function () { setPaused(!paused); });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', resetSimulation);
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
