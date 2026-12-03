import * as pc from 'playcanvas';
import {
    AMMO_URLS, PLAYCANVAS_VERSION, FixedStepLoop, alignFromY, color, configurePhysics, createApp,
    createShapeOverlay, destroyEntity, destroyMaterial, hasTwoFrictionDirections, loadAmmo, material,
    sliderForceLimit, useTwoFrictionDirections
} from '../ammo-common.js?v=20261202b';

// StewartKinematics, StewartMotion and StewartTask come from the classic
// scripts of the page, as in the Babylon.js sample.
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
// The wireframes of the shapes are white lines. At full strength they would
// hide the thin legs and the ball, so they are drawn this strong.
const SHAPE_ALPHA = 0.3;
// The iterations of the Bullet solver in a step. The six legs and the plate
// are a closed chain of 18 joints, and Bullet solves the joints one after the
// other: with the 20 iterations of PlayCanvas the joints of a leg stood
// apart by tenths of a millimetre under the weight of the plate.
// `warmStarting` is the share of the impulses of a contact from the last step
// that Bullet applies first (0.85 in Ammo). On a fixed slope the ball rolled
// as the theory says up to 0.4 m/s and then slipped for a step every few
// steps: its speed ran ahead of its spin times its radius by up to 0.17 m/s
// on 8 deg, and on 6 deg it gained 1.6 % more speed and 2.7 % more energy
// than it should. The impulse from the last step acts at a point of the ball
// that has turned away since; without it the ball rolls within 0.1 mm/s of
// its speed. Bullet does not warm-start its joints, so only the contacts
// change.
const SOLVER = { iterations: 100, warmStarting: 0 };
// Friction. Havok takes the smaller of the frictions of two bodies in
// contact, and Bullet their product: the ball has the friction 0.6 of the
// Babylon.js sample, and what it touches has 1, so that a contact of the ball
// has 0.6 in both engines.
const BALL_FRICTION = 0.6;
const SURFACE_FRICTION = 1.0;
// The ArcRotateCamera of the Babylon.js sample (alpha, beta, radius, target),
// as the yaw and elevation of the orbit camera, mirrored like the scene.
const CAMERA = { alpha: -Math.PI / 2 - 0.6, beta: 0.95, radius: 2.5, target: [0, 0.38, 0], fov: 0.8,
    minRadius: 1.2, maxRadius: 10, nearClip: 0.03 };
const VIEW = {
    yaw: Math.atan2(Math.cos(CAMERA.alpha), -Math.sin(CAMERA.alpha)) / DEG,
    elevation: 90 - CAMERA.beta / DEG,
    // The upper beta limit of the Babylon.js camera, PI / 2.02, as the lowest
    // elevation, and its lower limit of 0.01 as the highest.
    lowest: 90 - 90 / 1.01,
    highest: 90 - 0.01 / DEG
};

const canvas = document.getElementById('c');
const materials = {};
let app;
let device;
let camera;
let orbit;
let loop;
let manualMode = false;
let resizeObserver;
let physicsUsed = false;
let worldRoot;
let ballTexture;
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
    // The physics stops.
    manualMode = true;
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

// --- The left-handed frame of the sample and the right-handed scene
//
// The kinematics, the programs and the numbers in the panel keep the
// left-handed frame of the Babylon.js sample. PlayCanvas and Bullet are
// right-handed, so Z is mirrored where they meet the scene: a point or a
// velocity (x, y, z) is (x, y, -z) in the scene, a turn about a left-handed
// axis is the same turn about the axis (-x, -y, z), and a quaternion
// (x, y, z, w) is (-x, -y, z, w).

function toPcVector(list) {
    return new pc.Vec3(list[0], list[1], -list[2]);
}

function fromPcVector(vector) {
    return [vector.x, vector.y, -vector.z];
}

function toPcAxis(list) {
    return new pc.Vec3(-list[0], -list[1], list[2]);
}

function fromPcAxis(vector) {
    return [-vector.x, -vector.y, vector.z];
}

function toPcQuat(list) {
    return new pc.Quat(-list[0], -list[1], list[2], list[3]);
}

function fromPcQuat(quaternion) {
    return [-quaternion.x, -quaternion.y, quaternion.z, quaternion.w];
}

function rotate(vector, quaternion) {
    return quaternion.transformVector(vector, new pc.Vec3());
}

function localPoint(entity, point) {
    return rotate(new pc.Vec3().sub2(point, entity.getPosition()), entity.getRotation().clone().invert());
}

function worldPoint(entity, local) {
    return new pc.Vec3().add2(entity.getPosition(), rotate(local, entity.getRotation()));
}

// A point of the frame of the base ([x, y, z]) in the scene. Both have Y up,
// and the rotations of StewartKinematics are those of the Babylon.js scene.
function toScene(point) {
    return new pc.Vec3(point[0], point[1] + BASE.joints, -point[2]);
}

// The rotation that takes the X axis to a direction. PlayCanvas takes the X
// axis of the entity of a joint as the axis of the joint.
function alignFromX(direction) {
    return new pc.Quat().setFromDirections(pc.Vec3.RIGHT, direction.clone().normalize());
}

// --- Bodies and joints

// Gives a body its mass and its moments of inertia about its own axes:
// `inertia` for a mass of 1. The mass is not set through the rigid body
// component: PlayCanvas would take the body out of the world and put it back,
// and the joints of the body would be made again from where the bodies are.
// The body never sleeps: PlayCanvas moves an entity only while its body is
// awake.
function setMassProperties(entity, mass, inertia) {
    const body = entity.rigidbody.body;
    const moments = new Ammo.btVector3(mass * inertia.x, mass * inertia.y, mass * inertia.z);
    body.setMassProps(mass, moments);
    body.updateInertiaTensor();
    Ammo.destroy(moments);
    body.setActivationState(4);
    entity.bodyMass = mass;
}

// Moments of inertia of a cylinder along Y, for a mass of 1.
function cylinderInertia(radius, height) {
    const across = (3 * radius * radius + height * height) / 12;
    return new pc.Vec3(across, radius * radius / 2, across);
}

// A rigid body with one collision shape: a 'cylinder' along Y, a 'sphere' or
// a 'box'. The entity of the body keeps the scale 1: its mesh, the white
// wireframe of its shape and what stands on it are children of their own
// size, and the joints take their frames from it.
function addBody(options) {
    const entity = new pc.Entity(options.name);
    entity.setPosition(options.position);
    if (options.rotation) {
        entity.setRotation(options.rotation);
    }
    let size;
    if (options.shape === 'cylinder') {
        size = new pc.Vec3(2 * options.radius, options.height, 2 * options.radius);
        entity.addComponent('collision', { type: 'cylinder', radius: options.radius, height: options.height, axis: 1 });
    } else if (options.shape === 'sphere') {
        size = new pc.Vec3(2 * options.radius, 2 * options.radius, 2 * options.radius);
        entity.addComponent('collision', { type: 'sphere', radius: options.radius });
    } else {
        size = options.size.clone();
        entity.addComponent('collision', { type: 'box', halfExtents: size.clone().mulScalar(0.5) });
    }
    entity.addComponent('rigidbody', {
        type: options.mass > 0 ? 'dynamic' : 'static',
        mass: options.mass,
        friction: options.friction,
        restitution: 0,
        linearDamping: options.linearDamping ?? 0.02,
        angularDamping: options.angularDamping ?? 0.05,
        group: options.group,
        mask: options.mask
    });
    const mesh = new pc.Entity(options.name + '-mesh');
    mesh.addComponent('render', {
        type: options.shape,
        material: options.material,
        castShadows: options.mass > 0,
        receiveShadows: true
    });
    mesh.setLocalScale(size);
    entity.addChild(mesh);
    entity.mesh = mesh;
    if (options.overlay !== false) {
        entity.shape = createShapeOverlay(app, entity, {
            name: options.name + '-shape', type: options.shape, scale: size, material: materials.shape
        });
        entity.shape.enabled = shapesVisible;
    }
    worldRoot.addChild(entity);
    if (options.mass > 0) {
        setMassProperties(entity, options.mass, options.inertia ||
            cylinderInertia(options.radius, options.height));
    } else {
        entity.bodyMass = 0;
    }
    return entity;
}

// A joint at a point of the scene, whose X axis is `frame` applied to the
// X axis. The joint takes the frames of its two bodies from where they are.
function createJoint(name, type, position, frame, entityA, entityB, properties) {
    const entity = new pc.Entity(name);
    entity.setPosition(position);
    entity.setRotation(frame);
    worldRoot.addChild(entity);
    entity.addComponent('joint', Object.assign({
        type: type,
        entityA: entityA,
        entityB: entityB,
        enableCollision: false
    }, properties));
    return entity;
}

// A mesh of lines through `points` ([x, y, z, x, y, z, ...]), for the eye only.
function lineEntity(name, points, look, strip) {
    const mesh = new pc.Mesh(device);
    mesh.setPositions(points);
    mesh.update(strip ? pc.PRIMITIVE_LINESTRIP : pc.PRIMITIVE_LINES);
    const entity = new pc.Entity(name);
    entity.addComponent('render', {
        meshInstances: [new pc.MeshInstance(mesh, look)], castShadows: false, receiveShadows: false
    });
    return entity;
}

// A mesh on a body, for the eye only.
function decorate(parent, name, type, look, position, size) {
    const entity = new pc.Entity(name);
    entity.addComponent('render', { type: type, material: look });
    entity.setLocalPosition(position);
    entity.setLocalScale(size);
    parent.addChild(entity);
    return entity;
}

function createRobot() {
    const PLATE = StewartMotion.PLATE;
    const geometry = StewartKinematics.geometry;
    const home = StewartKinematics.pose(StewartKinematics.home);
    const start = StewartKinematics.legs(home);
    const bodies = [];
    const joints = [];

    const base = addBody({ name: 'base', shape: 'cylinder', radius: BASE.radius, height: BASE.height,
        position: new pc.Vec3(0, BASE.height / 2, 0), mass: 0, material: materials.base, friction: SURFACE_FRICTION,
        group: GROUP.world, mask: GROUP.ball });
    const plate = addBody({ name: 'plate', shape: 'cylinder', radius: PLATE.radius, height: PLATE.thickness,
        position: toScene(home.position), mass: PLATE.mass, material: materials.plate, friction: SURFACE_FRICTION,
        group: GROUP.plate, mask: GROUP.ball });
    bodies.push(base, plate);
    // The load: drawn on the plate, and part of its mass.
    const load = decorate(plate, 'load', 'cylinder', materials.load,
        new pc.Vec3(0, PLATE.thickness / 2 + LOAD.height / 2, 0), new pc.Vec3(2 * LOAD.radius, LOAD.height, 2 * LOAD.radius));
    load.render.castShadows = true;
    load.enabled = false;
    // A line on the plate shows where its X axis points.
    decorate(plate, 'plate-mark', 'box', materials.mark,
        new pc.Vec3(PLATE.radius - 0.10, PLATE.thickness / 2 + 0.001, 0), new pc.Vec3(0.16, 0.002, 0.012));
    // The circle on which the ball is led, and a mark where the ball should be.
    const circle = [];
    for (let index = 0; index <= 72; index++) {
        const angle = 2 * Math.PI * index / 72;
        circle.push(StewartMotion.CIRCLE.radius * Math.cos(angle), PLATE.thickness / 2 + 0.001,
            -StewartMotion.CIRCLE.radius * Math.sin(angle));
    }
    plate.addChild(lineEntity('ball-circle', circle, materials.ring, true));
    const target = decorate(plate, 'ball-target', 'cylinder', materials.target,
        new pc.Vec3(0, PLATE.thickness / 2 + 0.001, 0), new pc.Vec3(0.03, 0.002, 0.03));
    target.enabled = false;

    const legs = start.directions.map(function (direction, index) {
        const from = toScene(StewartKinematics.base[index]);
        const to = toScene(start.anchors[index]);
        const along = toPcVector(direction);
        const rotation = alignFromY(along);
        const mount = new pc.Entity('mount-' + (index + 1));
        mount.addComponent('render', { type: 'cylinder', material: materials.mount, castShadows: false });
        mount.setPosition(from.x, (BASE.joints + BASE.height) / 2, from.z);
        mount.setLocalScale(0.09, BASE.joints - BASE.height, 0.09);
        worldRoot.addChild(mount);
        const lower = addBody({ name: 'leg-tube-' + (index + 1), shape: 'cylinder', radius: LOWER.radius,
            height: LOWER.length, position: new pc.Vec3().add2(from, along.clone().mulScalar(LOWER.length / 2)),
            rotation: rotation, mass: LOWER.mass, material: materials['leg' + index], friction: 0.6,
            group: GROUP.leg, mask: 0 });
        const upper = addBody({ name: 'leg-rod-' + (index + 1), shape: 'cylinder', radius: UPPER.radius,
            height: UPPER.length, position: new pc.Vec3().sub2(to, along.clone().mulScalar(UPPER.length / 2)),
            rotation: rotation, mass: UPPER.mass, material: materials.rod, friction: 0.6,
            group: GROUP.leg, mask: 0 });
        bodies.push(lower, upper);
        const foot = new pc.Vec3(0, -LOWER.length / 2, 0);
        const head = new pc.Vec3(0, UPPER.length / 2, 0);
        const frame = alignFromX(along);
        // On the base: a joint that tilts in two directions and does not let
        // the leg turn about its own axis. Bullet measures the turn of a 6DOF
        // joint as three angles, about X of the leg, about Z of the base and
        // about the line across both: with the first one locked it is a
        // universal joint.
        const universal = createJoint('universal-' + (index + 1), pc.JOINTTYPE_6DOF, from, frame, base, lower, {
            linearMotionX: pc.MOTION_LOCKED, linearMotionY: pc.MOTION_LOCKED, linearMotionZ: pc.MOTION_LOCKED,
            angularMotionX: pc.MOTION_LOCKED, angularMotionY: pc.MOTION_FREE, angularMotionZ: pc.MOTION_FREE
        });
        // In the leg: the rod slides in the tube, driven by the motor. Bullet
        // counts the position of a slider from where it was made, so the
        // limits of the length of a leg are taken from its length at home.
        const slider = createJoint('slider-' + (index + 1), pc.JOINTTYPE_SLIDER, from, frame, lower, upper, {
            enableLimits: true,
            limits: new pc.Vec2(geometry.minLength - start.lengths[index], geometry.maxLength - start.lengths[index]),
            motorSpeed: 0,
            maxMotorForce: sliderForceLimit(StewartMotion.LEG.force, TIME_STEP)
        });
        // On the plate: a ball joint.
        const socket = createJoint('socket-' + (index + 1), pc.JOINTTYPE_BALL, to, frame, upper, plate, {
            enableLimits: false
        });
        joints.push(universal, slider, socket);
        return { index: index, lower: lower, upper: upper, slider: slider, foot: foot, head: head,
            command: start.lengths[index], feedRate: 0 };
    });
    return { base: base, plate: plate, load: load, target: target, legs: legs, bodies: bodies, joints: joints,
        following: [0, 0, 0, 0, 0, 0] };
}

function freshStats() {
    return { loops: 0, failures: 0, stages: {}, poses: [], largestDistance: 0, largestAngle: 0,
        forward: null, largestForward: { distance: 0, angle: 0, iterations: 0 }, ball: {}, load: {} };
}

// --- The stage and the world

function createMaterials() {
    Object.assign(materials, {
        floor: material(device, '#8c96a3'),
        grid: material(device, '#a3b1c2', { wireframe: true }),
        base: material(device, '#48576b'),
        plate: material(device, '#34465e'),
        load: material(device, '#c2410c'),
        mark: material(device, '#f2c94c'),
        ring: material(device, '#dbe4ee', { wireframe: true }),
        target: material(device, '#f2c94c'),
        mount: material(device, '#8f9cad'),
        rod: material(device, '#56677c'),
        ball: material(device, '#ffffff'),
        shape: material(device, '#ffffff', { wireframe: true, opacity: SHAPE_ALPHA })
    });
    materials.target.emissive = color('#8a6d1a');
    materials.target.update();
    LEG_COLORS.forEach(function (hex, index) {
        materials['leg' + index] = material(device, hex);
    });
    // Two colours show that the ball rolls.
    const picture = document.createElement('canvas');
    picture.width = 64;
    picture.height = 32;
    const context = picture.getContext('2d');
    context.fillStyle = '#d64b4b';
    context.fillRect(0, 0, 64, 32);
    context.fillStyle = '#f4f6f9';
    context.fillRect(0, 0, 16, 32);
    context.fillRect(32, 0, 16, 32);
    ballTexture = new pc.Texture(device, {
        name: 'ball-texture', width: 64, height: 32, format: pc.PIXELFORMAT_SRGBA8, mipmaps: true
    });
    ballTexture.setSource(picture);
    materials.ball.diffuseMap = ballTexture;
    materials.ball.update();
}

function setupStage() {
    // The hemispheric light of the Babylon.js sample as an ambient light, and
    // its sun.
    app.scene.ambientLight = new pc.Color(0.45, 0.45, 0.45);
    const light = new pc.Entity('sun');
    light.addComponent('light', {
        type: 'directional', color: pc.Color.WHITE, intensity: 0.9,
        castShadows: true, shadowBias: 0.2, shadowDistance: 4,
        normalOffsetBias: 0.03, shadowResolution: 2048
    });
    // The light shines along (0.4, -1, 0.5) of the Babylon.js sample.
    light.setRotation(alignFromY(toPcVector([-0.4, 1, -0.5])));
    app.root.addChild(light);
    camera = new pc.Entity('camera');
    camera.addComponent('camera', {
        clearColor: new pc.Color(0.97, 0.98, 0.99), fov: CAMERA.fov / DEG, nearClip: CAMERA.nearClip, farClip: 100
    });
    app.root.addChild(camera);
    const lines = [];
    for (let i = -4; i <= 4; i++) {
        lines.push(i, 0.002, -4, i, 0.002, 4);
        lines.push(-4, 0.002, i, 4, 0.002, i);
    }
    app.root.addChild(lineEntity('grid-1m', lines, materials.grid, false));
    orbit = setupOrbitCamera();
}

function setupOrbitCamera() {
    const target = toPcVector(CAMERA.target);
    let yaw = VIEW.yaw;
    let elevation = VIEW.elevation;
    let distance = CAMERA.radius;
    let dragging = false;
    let lastX = 0;
    let lastY = 0;
    function update() {
        const azimuth = yaw * DEG;
        const pitch = elevation * DEG;
        camera.setPosition(
            target.x + distance * Math.sin(azimuth) * Math.cos(pitch),
            target.y + distance * Math.sin(pitch),
            target.z + distance * Math.cos(azimuth) * Math.cos(pitch));
        camera.lookAt(target);
    }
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
        elevation = clamp(elevation + (event.clientY - lastY) * 0.2, VIEW.lowest, VIEW.highest);
        lastX = event.clientX;
        lastY = event.clientY;
        update();
    });
    function stop() {
        dragging = false;
    }
    canvas.addEventListener('pointerup', stop);
    canvas.addEventListener('pointercancel', stop);
    canvas.addEventListener('wheel', function (event) {
        event.preventDefault();
        distance = clamp(distance * Math.exp(event.deltaY * 0.001), CAMERA.minRadius, CAMERA.maxRadius);
        update();
    }, { passive: false });
    update();
    return {
        reset: function () {
            yaw = VIEW.yaw;
            elevation = VIEW.elevation;
            distance = CAMERA.radius;
            update();
        }
    };
}

// The settings of the Bullet solver, for every new world: its iterations,
// and friction along both directions of a contact (see ammo-common.js). With
// the friction along one direction only, that of the slip, a ball that rolls
// on a plate that tilts got its friction along a line that turned with the
// noise of the solver.
function configureSolver() {
    const info = app.systems.rigidbody.dynamicsWorld.getSolverInfo();
    info.set_m_numIterations(SOLVER.iterations);
    useTwoFrictionDirections(app);
    const words = Ammo.getPointer(info) >> 2;
    if (Math.abs(Ammo.HEAPF32[words + 15] - 0.85) > 1e-6) {
        throw new Error('The solver settings of this build of Ammo are not where the sample expects them.');
    }
    Ammo.HEAPF32[words + 15] = SOLVER.warmStarting;
}

// A world of Bullet of its own for every world of the sample. Bullet keeps
// the order in which it found the pairs of bodies that are close, and with
// it the order of its contact rows, from one set of bodies to the next: a run
// after Reset would depend on what had happened before the Reset.
function renewPhysics() {
    const system = app.systems.rigidbody;
    const used = system.physicsWorld;
    if (physicsUsed) {
        // setPhysicsWorld() listens for the updates of the application again.
        app.systems.off('update', system.onUpdate, system);
        system.setPhysicsWorld(new pc.AmmoPhysicsWorld());
        used.destroy();
    }
    physicsUsed = true;
    configureSolver();
    system.step(0);
}

function createWorld() {
    renewPhysics();
    worldRoot = new pc.Entity('stewart-platform-world');
    app.root.addChild(worldRoot);
    const floor = addBody({ name: 'floor', shape: 'box', size: new pc.Vec3(8, 0.10, 8),
        position: new pc.Vec3(0, -0.05, 0), mass: 0, material: materials.floor, friction: SURFACE_FRICTION,
        group: GROUP.world, mask: GROUP.ball, overlay: false });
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
    robot = createRobot();
    robot.floor = floor;
    task = new StewartTask({ move: startMove, pattern: startPattern, ball: setBall, balance: startBalance, push: pushBall,
        load: function (step) { setLoad(step.mass); }, mark: mark, failed: programFailed });
    stats = freshStats();
}

// --- The plate, its legs and its load

// Length of a leg as its bodies have it (m).
function measureLeg(leg) {
    const offset = new pc.Vec3().sub2(worldPoint(leg.upper, leg.head), worldPoint(leg.lower, leg.foot));
    return offset.dot(leg.lower.up);
}

function measuredLengths() {
    return robot.legs.map(measureLeg);
}

// The pose of the plate as its body has it, in the frame of the base.
function physicalPose() {
    const position = fromPcVector(robot.plate.getPosition());
    return { position: [position[0], position[1] - BASE.joints, position[2]],
        rotation: fromPcQuat(robot.plate.getRotation()) };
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

// Puts a load of `mass` kg on the plate, or takes it away with 0. Bullet
// keeps the centre of mass of a body at its origin, the middle of the plate:
// the body of the plate gets the mass of both and their moments of inertia
// about that point, and the weight of the load, which acts higher up, adds
// its torque in every step (applyLoadWeight).
function setLoad(mass) {
    const PLATE = StewartMotion.PLATE;
    loadMass = mass;
    robot.load.enabled = mass > 0;
    const total = PLATE.mass + mass;
    const radius = PLATE.radius * PLATE.radius;
    const loadRadius = LOAD.radius * LOAD.radius;
    // Moments of inertia of two cylinders about the middle of the plate, for a mass of 1.
    const side = (PLATE.mass * (3 * radius + PLATE.thickness * PLATE.thickness) / 12 +
        mass * ((3 * loadRadius + LOAD.height * LOAD.height) / 12 + PLATE.loadHeight * PLATE.loadHeight)) / total;
    const turn = (PLATE.mass * radius / 2 + mass * loadRadius / 2) / total;
    setMassProperties(robot.plate, total, new pc.Vec3(side, turn, side));
    document.getElementById('load').value = mass;
    document.getElementById('load-value').textContent = mass.toFixed(0) + ' kg';
}

// The weight of the load acts at the height of its centre over the plate.
// Gravity pulls the body of the plate, with the load, at its origin; this
// adds the torque of the weight of the load about that point.
function applyLoadWeight() {
    if (loadMass <= 0) {
        return;
    }
    const up = robot.plate.up;
    const moment = loadMass * GRAVITY * StewartMotion.PLATE.loadHeight;
    const torque = new Ammo.btVector3(moment * up.z, 0, -moment * up.x);
    robot.plate.rigidbody.body.applyTorque(torque);
    Ammo.destroy(torque);
}

// --- The ball

function removeBall() {
    if (ball) {
        destroyEntity(ball.entity);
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
    const position = worldPoint(robot.plate,
        toPcVector([step.drop[0], StewartMotion.PLATE.thickness / 2 + BALL.radius + 0.002, step.drop[1]]));
    const share = 2 * BALL.radius * BALL.radius / 5;
    const entity = addBody({ name: 'ball', shape: 'sphere', radius: BALL.radius, position: position, mass: BALL.mass,
        material: materials.ball, friction: BALL_FRICTION, linearDamping: 0, angularDamping: 0.02,
        group: GROUP.ball, mask: GROUP.world | GROUP.plate, inertia: new pc.Vec3(share, share, share) });
    ball = { entity: entity, position: [step.drop[0], step.drop[1]], velocity: [0, 0],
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
    const impulse = toPcVector([step.impulse[0], 0, step.impulse[1]]);
    const vector = new Ammo.btVector3(impulse.x, impulse.y, impulse.z);
    ball.entity.rigidbody.body.applyCentralImpulse(vector);
    Ammo.destroy(vector);
    stats.ball.pushedAt = ball.seconds;
    stats.ball.pushExcursion = 0;
}

// The velocity (m/s) and the spin (rad/s) of the ball in the left-handed frame.
function ballVelocity() {
    const value = ball.entity.rigidbody.body.getLinearVelocity();
    return fromPcVector(new pc.Vec3(value.x(), value.y(), value.z()));
}

function ballSpin() {
    const value = ball.entity.rigidbody.body.getAngularVelocity();
    return fromPcAxis(new pc.Vec3(value.x(), value.y(), value.z()));
}

function setBallMotion(velocity, spin) {
    const body = ball.entity.rigidbody.body;
    const linear = toPcVector(velocity);
    const angular = toPcAxis(spin);
    const vector = new Ammo.btVector3(linear.x, linear.y, linear.z);
    body.setLinearVelocity(vector);
    vector.setValue(angular.x, angular.y, angular.z);
    body.setAngularVelocity(vector);
    Ammo.destroy(vector);
}

// Where the ball is on the plate, as a camera over the plate would see it.
function senseBall(dt) {
    const local = fromPcVector(localPoint(robot.plate, ball.entity.getPosition()));
    const share = Math.min(1, dt / BALL_FILTER);
    ball.velocity = [ball.velocity[0] + ((local[0] - ball.position[0]) / dt - ball.velocity[0]) * share,
        ball.velocity[1] + ((local[2] - ball.position[1]) / dt - ball.velocity[1]) * share];
    ball.position = [local[0], local[2]];
    ball.height = local[1];
    ball.seconds += dt;
}

function ballLost() {
    return !!ball && (Math.hypot(ball.position[0], ball.position[1]) > StewartMotion.PLATE.radius ||
        ball.height < -0.05);
}

// --- Motions and programs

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

// The control of one physics tick, before the step of Bullet.
function control(dt) {
    const measured = measuredLengths();
    const position = robot.plate.getPosition();
    plateSpeed = lastPlatePosition ? position.distance(lastPlatePosition) / dt : 0;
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
        leg.slider.joint.motorSpeed = velocity;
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

// One physics tick: the control, the weight of the load, and the step of
// Bullet.
function physicsTick(dt) {
    control(dt);
    applyLoadWeight();
    app.systems.rigidbody.step(dt);
    syncPoses();
    physicsTicks++;
}

// PlayCanvas gives an entity the pose of the motion state of its body, and
// Bullet keeps that one step behind the body (its latency interpolation of
// motion states, which Ammo does not let us turn off). The sample measures
// the legs, the plate and the ball from the entities, so its servo saw them
// one step late: a leg that ran at the speed asked for in one step showed it
// in the next, and at the start of the ball stage the plate lagged its
// command by 1.62 deg in Auto Demo (Havok 1.19 deg). After each step the
// entities get the poses that Bullet has just computed: 1.11 deg.
function syncPoses() {
    const entities = ball ? robot.bodies.concat([ball.entity]) : robot.bodies;
    for (const entity of entities) {
        if (entity.rigidbody.type !== 'dynamic') {
            continue;
        }
        const transform = entity.rigidbody.body.getWorldTransform();
        const origin = transform.getOrigin();
        const rotation = transform.getRotation();
        entity.setPosition(origin.x(), origin.y(), origin.z());
        entity.setRotation(rotation.x(), rotation.y(), rotation.z(), rotation.w());
    }
}

function stepPhysics(dt) {
    if (paused) {
        return;
    }
    physicsTick(dt);
}

// --- The panel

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
    robot.target.enabled = !!ball;
    if (ball) {
        robot.target.setLocalPosition(ball.target[0], StewartMotion.PLATE.thickness / 2 + 0.001, -ball.target[1]);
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
    text('program-step', task.step ? task.step.label : '\u2013');
    text('result', message || '\u2013');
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
    text('forward', !forward ? '\u2013' : !forward.converged ? 'no answer'
        : forward.iterations + (forward.iterations === 1 ? ' step, ' : ' steps, ') + (forward.distance / MM).toFixed(2) + ' mm and ' +
            forward.angle.toFixed(3) + ' deg from the body');
    text('ball', ball ? (ball.distance / MM).toFixed(0) + ' mm from its target' : '\u2013');
    // A ball that rolls without slipping moves as fast as its spin times its radius.
    const length = function (list) { return Math.hypot(list[0], list[1], list[2]); };
    text('ball-rolling', ball ? (length(ballVelocity()) / MM).toFixed(0) + ' / ' +
        (length(ballSpin()) * StewartMotion.BALL.radius / MM).toFixed(0) + ' mm/s' : '\u2013');
    text('ball-push', stats.ball.recoverSeconds !== undefined
        ? (stats.ball.pushExcursion / MM).toFixed(0) + ' mm away, back after ' + stats.ball.recoverSeconds.toFixed(1) + ' s' : '\u2013');
    text('ball-circle', stats.ball.circled ? 'within ' + (stats.ball.largestOnCircle / MM).toFixed(0) + ' mm of its target' : '\u2013');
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
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

// Advances the simulation by one physics tick while paused.
function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    physicsTick(TIME_STEP);
    updateReadouts();
}

// The bodies that have a collision shape to draw: those of the platform and
// the ball.
function shapeBodies() {
    return robot.bodies.concat(ball ? [ball.entity] : []);
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const body of shapeBodies()) {
        body.shape.enabled = visible;
    }
}

function resetSimulation() {
    removeBall();
    destroyEntity(worldRoot);
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    programName = '';
    message = '';
    loop.reset();
    orbit.reset();
    createWorld();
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

function resizeCanvas() {
    const bounds = canvas.parentElement.getBoundingClientRect();
    app.resizeCanvas(Math.round(bounds.width), Math.round(bounds.height));
}

// What PlayCanvas holds: a reset, and the end of a stage with a ball, must
// bring these numbers back.
function counts() {
    return {
        bodies: Object.keys(app.systems.rigidbody.store).length,
        collisions: Object.keys(app.systems.collision.store).length,
        joints: Object.keys(app.systems.joint.store).length,
        renderComponents: app.root.findComponents('render').length,
        entities: app.root.find(function () { return true; }).length,
        textures: device.textures.length
    };
}

// The bounds of the collision shape of a body as Bullet has them, in the scene.
function shapeBounds(entity) {
    const low = new Ammo.btVector3(0, 0, 0);
    const high = new Ammo.btVector3(0, 0, 0);
    entity.rigidbody.body.getAabb(low, high);
    const result = { min: new pc.Vec3(low.x(), low.y(), low.z()), max: new pc.Vec3(high.x(), high.y(), high.z()) };
    Ammo.destroy(low);
    Ammo.destroy(high);
    return result;
}

// The tests of this stack use the page through this object.
window.sample = {
    TIME_STEP, DEG, GRAVITY, MM, BASE, LOWER, UPPER, LOAD, LEG_SPEED, READY, OFF, STOP_SECONDS, REST, GROUP, SOLVER,
    BALL_FRICTION, SURFACE_FRICTION, VIEW, CAMERA, PLAYCANVAS_VERSION, AMMO_URLS,
    K: StewartKinematics, M: StewartMotion, StewartTask: StewartTask,
    get app() { return app; },
    get device() { return device; },
    get camera() { return camera; },
    get robot() { return robot; },
    get ball() { return ball; },
    get task() { return task; },
    get motion() { return motion; },
    get stats() { return stats; },
    get autoDemo() { return autoDemo; },
    get paused() { return paused; },
    get shapesVisible() { return shapesVisible; },
    get demoStage() { return demoStage; },
    get programName() { return programName; },
    get message() { return message; },
    get commandCoords() { return commandCoords; },
    get loadMass() { return loadMass; },
    get plateSpeed() { return plateSpeed; },
    get physicsTicks() { return physicsTicks; },
    toPcVector, fromPcVector, toPcAxis, fromPcAxis, toPcQuat, fromPcQuat, toScene, worldPoint, localPoint,
    measuredLengths, physicalPose, commandPose, poseError, loads, largestLegForce, setLoad, setBall, removeBall,
    pushBall, ballLost, ballVelocity, ballSpin, setBallMotion, runProgram, runStage, setDemo, setPaused, stepOnce,
    setPhysicsShapes, resetSimulation, updateReadouts, counts, shapeBodies, shapeBounds,
    hasTwoFrictionDirections: function () { return hasTwoFrictionDirections(app); },
    massOf: function (entity) { return entity.bodyMass; },
    advanceFixed(seconds, inspect) {
        const steps = Math.round(seconds / TIME_STEP);
        for (let index = 0; index < steps; index++) {
            stepPhysics(TIME_STEP);
            if (inspect && inspect(index) === true) {
                return (index + 1) * TIME_STEP;
            }
        }
        return seconds;
    },
    advanceFrame(milliseconds) {
        loop.advance(milliseconds / 1000);
    },
    stopLoop() { manualMode = true; loop.stop(); },
    startLoop() { manualMode = false; loop.start(); }
};

async function init() {
    await loadAmmo();
    const graphics = await createApp(
        canvas, new URLSearchParams(location.search).get('renderer') || 'auto');
    app = graphics.app;
    device = graphics.device;
    app.start();
    configurePhysics(app, TIME_STEP);
    createMaterials();
    setupStage();
    createWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    app.on('update', function (dt) {
        try {
            if (!manualMode) {
                loop.advance(dt);
            }
            updateReadouts();
        } catch (error) {
            manualMode = true;
            reportError(error);
        }
    });
    resizeCanvas();
    resizeObserver = new ResizeObserver(resizeCanvas);
    resizeObserver.observe(canvas.parentElement);
    window.addEventListener('resize', resizeCanvas);
    app.on('destroy', function () {
        resizeObserver.disconnect();
        window.removeEventListener('resize', resizeCanvas);
        Object.values(materials).forEach(destroyMaterial);
        if (ballTexture) {
            ballTexture.destroy();
        }
    });
    setupControls();
    document.getElementById('status').textContent =
        (device.isWebGPU ? 'WebGPU' : 'WebGL 2') + ' | PlayCanvas ' +
        PLAYCANVAS_VERSION + ' | Ammo.js | Physics: 240 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
