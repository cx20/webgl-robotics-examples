import * as pc from 'playcanvas';
import {
    AMMO_URLS, PLAYCANVAS_VERSION, FixedStepLoop, alignFromY, configurePhysics,
    createApp, destroyEntity, destroyMaterial, loadAmmo, material, useTwoFrictionDirections
} from '../ammo-common.js?v=20261202b';

const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const GRAVITY = 9.81;
const JOINT_TORQUE = 180;
const UPPER_MASS = 0.45;
const ROD_MASS = 0.09;
const PLATFORM_MASS = 0.9;
const JOINT_GAIN = 20;
const JOINT_MAX_SPEED = 12;
// With the 10 iterations that Bullet does by default, the joints of the rods
// give, and the cup is 4 mm away from where it should be at the grip.
const SOLVER_ITERATIONS = 60;
const HOME_ANGLES = [
    DeltaKinematics.geometry.homeAngle,
    DeltaKinematics.geometry.homeAngle,
    DeltaKinematics.geometry.homeAngle
];
const BELT = { start: -1.9, length: 3.2, top: 1.02, width: 0.5, thickness: 0.06 };
const BELT_END = BELT.start + BELT.length;
const BELT_ACCELERATION = 0.3;
const BELT_FRICTION = 0.6;
const BELT_SPEED_MIN = 0.12;
const MARK_PITCH = 0.2;
const FEED_X = BELT.start + 0.12;
const CAMERA_X = -1.05;
const TOOL_LENGTH = 0.16;
const BIN = { width: 0.36, depth: 0.26, rim: 1.06, floor: 0.80, capacity: 6 };
const LAYOUT = {
    ready: { x: -0.12, y: 1.42, z: 0 },
    windowStart: -0.30,
    windowEnd: 0.24,
    overrun: 0.04,
    cameraX: CAMERA_X,
    hover: 0.10,
    travelHeight: 1.42,
    graspHeight: function (diameter) {
        return BELT.top + FruitGrip.graspHeight(diameter) + TOOL_LENGTH;
    },
    bins: {
        apple: { x: -0.20, z: 0.40 },
        orange: { x: 0.20, z: 0.40 },
        lime: { x: 0, z: -0.40 }
    }
};
// Bullet filters collisions by body and not by shape, so a fruit has one shape
// at a time: the ball with flat faces on the belt (the default group), and the
// sphere inside it, in the group `core`, from the moment the cup takes it.
const GROUP = { fruit: pc.BODYGROUP_DYNAMIC, robot: 256, core: 512 };
// Bullet multiplies the friction of the two bodies of a contact; a fruit has 1.
const CUP_FRICTION = 0.8;
// Margin (m) of the convex hulls. The contacts of two flat faces do not use it.
const HULL_MARGIN = 0.001;
const DEFAULTS = {
    scenario: 'normal', pitch: 0.4, robotSpeed: 1.2, seed: 20261129
};
const DEMO_STAGES = [
    { scenario: 'normal', seconds: 24,
        label: 'Stage 1: normal. The robot follows each fruit on the belt and sorts it by kind.' },
    { scenario: 'fast-belt', seconds: 18,
        label: 'Stage 2: fast belt. Fruit arrive faster than the robot can cycle, and some pass unsorted.' },
    { scenario: 'no-tracking', seconds: 16,
        label: 'Stage 3: no conveyor tracking. The cup arrives where the fruit was, not where it is.' },
    { scenario: 'weak-vacuum', seconds: 18,
        label: 'Stage 4: weak vacuum. The cup loses the heavier fruit when the tool accelerates.' }
];
const canvas = document.getElementById('c');
let app;
let device;
let orbitCamera;
let worldRoot;
let materials = {};
let fixedBodies;
let overlays;
let floorOverlay;
let robot;
let belt;
let ring;
let controller;
let feed;
let fruits;
let bins;
let suction;
let fruitMesh = null;
const ammoShapes = new Set();
let stats;
let loop;
let nextFruitId = 0;
let physicsTicks = 0;
let autoDemo = false;
let paused = false;
let shapesVisible = true;
let manualMode = false;
let demoStage = 0;
let demoTicks = 0;
let scenario = DEFAULTS.scenario;
let beltSpeedTarget = 0.15;
let pitch = DEFAULTS.pitch;
let vacuum = 20;
let sinceFeed = 0;
let previousAngles = HOME_ANGLES.slice();
let commandReachable = true;
let resizeObserver;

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

function scenePoint(point) {
    return new pc.Vec3(point.x, point.y, -point.z);
}

function leftPoint(point) {
    return new LeftHanded.Vector3(point.x, point.y, -point.z);
}

function alignX(direction) {
    const target = direction.clone().normalize();
    const from = pc.Vec3.RIGHT;
    const axis = new pc.Vec3().cross(from, target);
    if (axis.lengthSq() < 1e-9) {
        return new pc.Quat().setFromAxisAngle(
            pc.Vec3.UP, from.dot(target) < 0 ? 180 : 0);
    }
    axis.normalize();
    return new pc.Quat().setFromAxisAngle(
        axis, Math.acos(clamp(from.dot(target), -1, 1)) * 180 / Math.PI);
}

function createMaterials() {
    materials.floor = material(device, '#8c96a3');
    materials.belt = material(device, '#2f3947');
    materials.frame = material(device, '#8695a8');
    materials.base = material(device, '#8695a8', { opacity: 0.25 });
    materials.platform = material(device, '#48576b');
    materials.arm = material(device, '#5f7896');
    materials.cup = material(device, '#1f2733');
    materials.camera = material(device, '#2f4a6b');
    materials.window = material(device, '#1f7a4d');
    materials.grid = material(device, '#a3b1c2');
    materials.ring = material(device, '#ffffff');
    materials.shape = material(device, '#ffffff', { wireframe: true });
    materials.fruit = {};
    materials.bins = {};
    for (const kind of Sorting.KINDS) {
        materials.fruit[kind.key] = material(device, kind.color);
        const color = Number.parseInt(kind.color.slice(1), 16);
        const mixed = [
            (((color >> 16) & 255) + 255) / 2,
            (((color >> 8) & 255) + 255) / 2,
            ((color & 255) + 255) / 2
        ];
        materials.bins[kind.key] = material(device,
            '#' + mixed.map(function (value) {
                return Math.round(value).toString(16).padStart(2, '0');
            }).join(''));
    }
}

function addRender(root, name, type, scale, position, look, rotation) {
    const entity = new pc.Entity(name);
    entity.addComponent('render', { type: type, material: look });
    entity.setLocalScale(scale);
    entity.setPosition(position);
    if (rotation) {
        entity.setRotation(rotation);
    }
    entity.render.castShadows = true;
    entity.render.receiveShadows = true;
    root.addChild(entity);
    return entity;
}

function addOverlay(body, type, scale, position) {
    const entity = addRender(body, body.name + '-shape', type, scale,
        position || pc.Vec3.ZERO, materials.shape);
    entity.render.renderStyle = pc.RENDERSTYLE_WIREFRAME;
    entity.render.castShadows = false;
    entity.render.receiveShadows = false;
    entity.enabled = shapesVisible;
    overlays.push(entity);
    return entity;
}

function makeBox(name, size, position, options) {
    const entity = new pc.Entity(name);
    entity.setPosition(position);
    if (options.rotation) {
        entity.setRotation(options.rotation);
    }
    entity.setLocalScale(size);
    entity.addComponent('render', { type: 'box', material: options.material });
    entity.addComponent('collision', {
        type: 'box', halfExtents: size.clone().mulScalar(0.5)
    });
    entity.addComponent('rigidbody', {
        type: options.type || (options.mass > 0 ? 'dynamic' : 'static'),
        mass: options.mass || 0,
        friction: options.friction ?? 0.6,
        restitution: options.restitution ?? 0,
        linearDamping: options.linearDamping ?? 0.01,
        angularDamping: options.angularDamping ?? 0.08
    });
    worldRoot.addChild(entity);
    if (options.overlay !== false) {
        addOverlay(entity, 'box', new pc.Vec3(1, 1, 1));
    }
    return entity;
}

function makeCylinder(name, radius, height, position, rotation, options) {
    const entity = new pc.Entity(name);
    entity.setPosition(position);
    entity.setRotation(rotation || new pc.Quat());
    entity.setLocalScale(radius * 2, height, radius * 2);
    entity.addComponent('render', { type: 'cylinder', material: options.material });
    entity.addComponent('collision', {
        type: 'cylinder', radius: radius, height: height, axis: 1
    });
    entity.addComponent('rigidbody', {
        type: options.type || (options.mass > 0 ? 'dynamic' : 'static'),
        mass: options.mass || 0,
        friction: options.friction ?? 0.5,
        restitution: options.restitution ?? 0,
        linearDamping: options.linearDamping ?? 0.01,
        angularDamping: options.angularDamping ?? 0.08
    });
    worldRoot.addChild(entity);
    if (options.overlay !== false) {
        addOverlay(entity, 'cylinder', new pc.Vec3(1, 1, 1));
    }
    return entity;
}

function makeJoint(name, type, a, b, position, rotation, options) {
    const entity = new pc.Entity(name);
    entity.setPosition(position);
    entity.setRotation(rotation);
    worldRoot.addChild(entity);
    entity.addComponent('joint', Object.assign({
        type: type,
        entityA: a,
        entityB: b,
        enableCollision: false
    }, options || {}));
    return entity;
}

function decoration(name, size, position, look) {
    return addRender(worldRoot, name, 'box', new pc.Vec3(size[0], size[1], size[2]),
        scenePoint(position), look);
}

function fixture(name, size, position, friction, look) {
    const body = makeBox(name, new pc.Vec3(size[0], size[1], size[2]),
        scenePoint(position), {
            type: 'static', mass: 0, friction: friction, material: look
        });
    fixedBodies.push(body);
    useFaceContacts(body.collision.shape);
    return body;
}

// Bullet then clips the faces of two shapes against each other for their
// contacts. By default it takes one point at a time, and a fruit that lies on a
// flat face rocks on the belt by 2 degrees. The binding has the call on the
// hull only; it is a method of every shape with flat faces.
function useFaceContacts(shape) {
    Ammo.btConvexHullShape.prototype.initializePolyhedralFeatures.call(shape);
}

function setNoRobotCollision(entity) {
    entity.rigidbody.group = GROUP.robot;
    entity.rigidbody.mask = 0;
}

function cylinderPose(start, end) {
    const a = scenePoint(start);
    const b = scenePoint(end);
    const direction = b.clone().sub(a);
    return {
        position: a.clone().add(b).mulScalar(0.5),
        length: direction.length(),
        rotation: alignFromY(direction)
    };
}

function createDeltaRobot() {
    robot = { joints: [], rods: [], meshes: [], jointEntities: [] };
    const pose = DeltaKinematics.forward(HOME_ANGLES);
    const base = makeCylinder('delta-base', 0.81, 0.12,
        scenePoint(new LeftHanded.Vector3(
            0, DeltaKinematics.geometry.baseHeight + 0.10, 0)),
        new pc.Quat(), { type: 'static', mass: 0, material: materials.base });
    robot.base = base;
    const links = [];
    for (let index = 0; index < 3; index++) {
        const shoulder = DeltaKinematics.shoulder(index);
        const elbow = pose.elbows[index];
        const upperPose = cylinderPose(shoulder, elbow);
        const upper = makeCylinder('upper-arm-' + (index + 1),
            0.055, upperPose.length, upperPose.position,
            upperPose.rotation, {
                mass: UPPER_MASS, material: materials.arm, friction: 0.5
            });
        setNoRobotCollision(upper);
        robot.meshes.push(upper);
        const tangentScene = scenePoint(DeltaKinematics.tangent(index));
        const hinge = makeJoint('shoulder-' + (index + 1),
            pc.JOINTTYPE_HINGE, upper, base, scenePoint(shoulder),
            alignX(tangentScene), {
                enableLimits: true,
                limits: new pc.Vec2(
                    DeltaKinematics.geometry.minAngle - HOME_ANGLES[index],
                    DeltaKinematics.geometry.maxAngle - HOME_ANGLES[index]),
                motorSpeed: 0,
                maxMotorForce: JOINT_TORQUE
            });
        robot.jointEntities.push(hinge);
        robot.joints.push({
            index: index,
            entity: hinge,
            child: upper,
            command: HOME_ANGLES[index]
        });
        for (const side of [-1, 1]) {
            const offset = DeltaKinematics.tangent(index).scale(
                side * DeltaKinematics.geometry.rodOffset);
            const upperPoint = elbow.add(offset);
            const platformPoint = pose.platformAttachments[index].add(offset);
            const rodPose = cylinderPose(upperPoint, platformPoint);
            const rod = makeCylinder(
                'lower-rod-' + (index + 1) + (side < 0 ? 'a' : 'b'),
                0.0225, rodPose.length, rodPose.position,
                rodPose.rotation, {
                    mass: ROD_MASS, material: materials.arm, friction: 0.5
                });
            setNoRobotCollision(rod);
            robot.meshes.push(rod);
            const upperJoint = makeJoint('rod-upper-' + index + '-' + side,
                pc.JOINTTYPE_BALL, rod, upper, scenePoint(upperPoint),
                new pc.Quat());
            robot.jointEntities.push(upperJoint);
            links.push({
                rod: rod,
                platformPoint: platformPoint,
                offset: offset,
                index: index,
                side: side
            });
            robot.rods.push({
                index: index,
                side: side,
                entity: rod,
                length: LeftHanded.Vector3.Distance(upperPoint, platformPoint)
            });
        }
    }
    const platform = makeCylinder('moving-platform', 0.29, 0.08,
        scenePoint(pose.position), new pc.Quat(), {
            mass: PLATFORM_MASS, material: materials.platform,
            friction: CUP_FRICTION
        });
    addCupLip(platform);
    robot.platform = platform;
    robot.platformBody = platform;
    robot.meshes.push(platform);
    for (const entry of links) {
        robot.jointEntities.push(makeJoint(
            'rod-platform-' + entry.index + '-' + entry.side,
            pc.JOINTTYPE_BALL, entry.rod, platform,
            scenePoint(entry.platformPoint), new pc.Quat()));
    }
    robot.jointEntities.push(makeJoint(
        'platform-level-guide', pc.JOINTTYPE_6DOF,
        platform, null, scenePoint(pose.position), new pc.Quat(), {
            linearMotionX: pc.MOTION_FREE,
            linearMotionY: pc.MOTION_FREE,
            linearMotionZ: pc.MOTION_FREE,
            angularMotionX: pc.MOTION_LOCKED,
            angularMotionY: pc.MOTION_LOCKED,
            angularMotionZ: pc.MOTION_LOCKED
        }));
    robot.bodies = [base].concat(robot.meshes);
    robot.collisionBodies = robot.bodies.filter(function (body) {
        return body.rigidbody.type !== 'static' || body === base;
    });
}

// The suction cup below the platform. The stem and the neck are drawn only. The
// lip, a ring of small balls that a fruit seats in, is a part of the body.
function addCupLip(platform) {
    const lip = FruitGrip.LIP;
    // The platform is a scaled cylinder; its tool is not scaled with it.
    const tool = new pc.Entity('tool');
    const scale = platform.getLocalScale();
    tool.setLocalScale(1 / scale.x, 1 / scale.y, 1 / scale.z);
    platform.addChild(tool);
    addRender(tool, 'suction-stem', 'cylinder',
        new pc.Vec3(0.03, TOOL_LENGTH - 0.06, 0.03),
        new pc.Vec3(0, -0.04 - (TOOL_LENGTH - 0.06) / 2, 0),
        materials.frame);
    addRender(tool, 'suction-cup', 'cylinder',
        new pc.Vec3(0.022, 0.02 - lip.tube, 0.022),
        new pc.Vec3(0, -TOOL_LENGTH + (0.02 + lip.tube) / 2, 0), materials.cup);
    addRender(tool, 'suction-lip', 'cylinder',
        new pc.Vec3(2 * (lip.radius + lip.tube), 2 * lip.tube,
            2 * (lip.radius + lip.tube)),
        new pc.Vec3(0, -TOOL_LENGTH + lip.tube, 0), materials.cup);
    for (const ball of FruitGrip.lipBalls) {
        addOverlay(tool, 'sphere',
            new pc.Vec3(2 * lip.tube, 2 * lip.tube, 2 * lip.tube),
            new pc.Vec3(ball.x, ball.y - TOOL_LENGTH, ball.z));
    }
    platform.rigidbody.body.setCollisionShape(
        createLipShape(-TOOL_LENGTH, platform.collision.shape));
    platform.rigidbody.group = GROUP.robot;
    platform.rigidbody.mask = GROUP.core;
}

// A compound shape of Ammo with the lip balls, and `plate` if there is one.
// `bottom` is the height of the lowest point of the lip in the body.
function createLipShape(bottom, plate) {
    const compound = new Ammo.btCompoundShape();
    ammoShapes.add(compound);
    const place = new Ammo.btTransform();
    const origin = new Ammo.btVector3(0, 0, 0);
    place.setIdentity();
    if (plate) {
        compound.addChildShape(place, plate);
    }
    for (const ball of FruitGrip.lipBalls) {
        const shape = new Ammo.btSphereShape(FruitGrip.LIP.tube);
        ammoShapes.add(shape);
        origin.setValue(ball.x, ball.y + bottom, ball.z);
        place.setOrigin(origin);
        compound.addChildShape(place, shape);
    }
    Ammo.destroy(origin);
    Ammo.destroy(place);
    return compound;
}

// PlayCanvas destroys the shapes of its components only.
function destroyShape(shape) {
    ammoShapes.delete(shape);
    Ammo.destroy(shape);
}

function createBelt() {
    const center = new pc.Vec3(
        BELT.start + BELT.length / 2,
        BELT.top - BELT.thickness / 2, 0);
    const body = makeBox('belt',
        new pc.Vec3(BELT.length, BELT.thickness, BELT.width),
        center, {
            type: 'kinematic', mass: 0, friction: BELT_FRICTION,
            material: materials.belt
        });
    fixedBodies.push(body);
    useFaceContacts(body.collision.shape);
    const marks = [];
    const count = Math.ceil(BELT.length / MARK_PITCH) + 1;
    for (let index = 0; index < count; index++) {
        marks.push(addRender(worldRoot, 'belt-mark-' + index, 'box',
            new pc.Vec3(0.015, 0.003, BELT.width * 0.96),
            new pc.Vec3(BELT.start, BELT.top + 0.003, 0), materials.frame));
    }
    return {
        body: body,
        home: center,
        marks: marks,
        speed: 0,
        travel: 0
    };
}

function createCell() {
    const V = LeftHanded.Vector3;
    belt = createBelt();
    for (const side of [-1, 1]) {
        fixture('guide-' + (side < 0 ? 'near' : 'far'),
            [BELT.length, 0.10, 0.02],
            new V(BELT.start + BELT.length / 2, BELT.top + 0.01,
                side * (BELT.width / 2 + 0.012)),
            0.05, materials.frame);
    }
    bins = Sorting.KINDS.map(function (kind) {
        const centre = LAYOUT.bins[kind.key];
        const look = materials.bins[kind.key];
        const height = BIN.rim - BIN.floor;
        fixture('bin-floor-' + kind.key, [BIN.width, 0.02, BIN.depth],
            new V(centre.x, BIN.floor - 0.01, centre.z), 0.6, look);
        for (const [dx, dz, width, depth] of [
            [-BIN.width / 2, 0, 0.012, BIN.depth],
            [BIN.width / 2, 0, 0.012, BIN.depth],
            [0, -BIN.depth / 2, BIN.width, 0.012],
            [0, BIN.depth / 2, BIN.width, 0.012]
        ]) {
            fixture('bin-wall-' + kind.key, [width, height, depth],
                new V(centre.x + dx, BIN.floor + height / 2, centre.z + dz),
                0.3, look);
        }
        decoration('bin-leg', [0.06, BIN.floor - 0.02, 0.06],
            new V(centre.x, (BIN.floor - 0.02) / 2, centre.z), materials.frame);
        return { kind: kind.key, x: centre.x, z: centre.z, fruits: [] };
    });
    for (const x of [BELT.start + 0.15, BELT.start + BELT.length / 3,
        BELT.start + 2 * BELT.length / 3, BELT_END - 0.15]) {
        for (const side of [-1, 1]) {
            decoration('belt-leg',
                [0.06, BELT.top - BELT.thickness, 0.06],
                new V(x, (BELT.top - BELT.thickness) / 2,
                    side * (BELT.width / 2 - 0.02)), materials.frame);
        }
    }
    const baseHeight = DeltaKinematics.geometry.baseHeight + 0.04;
    for (const [x, z] of [[-0.9, -0.9], [-0.9, 0.9],
        [0.9, -0.9], [0.9, 0.9]]) {
        decoration('robot-post', [0.08, baseHeight, 0.08],
            new V(x, baseHeight / 2, z), materials.frame);
    }
    for (const z of [-0.9, 0.9]) {
        decoration('robot-crossbar', [1.88, 0.08, 0.08],
            new V(0, baseHeight, z), materials.frame);
    }
    for (const x of [-0.9, 0.9]) {
        decoration('robot-crossbar', [0.08, 0.08, 1.88],
            new V(x, baseHeight, 0), materials.frame);
    }
    for (const side of [-1, 1]) {
        decoration('camera-post', [0.04, 0.50, 0.04],
            new V(CAMERA_X, BELT.top + 0.25,
                side * (BELT.width / 2 + 0.06)), materials.camera);
    }
    decoration('camera-bar', [0.04, 0.04, BELT.width + 0.16],
        new V(CAMERA_X, BELT.top + 0.50, 0), materials.camera);
    decoration('camera', [0.10, 0.08, 0.10],
        new V(CAMERA_X, BELT.top + 0.45, 0), materials.camera);
    decoration('camera-scan', [0.008, 0.008, BELT.width],
        new V(CAMERA_X, BELT.top + 0.004, 0), materialColorMaterial('#38bdf8'));
    decoration('pick-window',
        [LAYOUT.windowEnd - LAYOUT.windowStart, 0.012, 0.024],
        new V((LAYOUT.windowStart + LAYOUT.windowEnd) / 2,
            BELT.top + 0.066, -(BELT.width / 2 + 0.012)),
        materials.window);
    const crateX = BELT_END + 0.24;
    decoration('crate-floor', [0.5, 0.03, 0.6],
        new V(crateX, 0.515, 0), materials.frame);
    for (const [dx, dz, width, depth] of [
        [-0.25, 0, 0.03, 0.6], [0.25, 0, 0.03, 0.6],
        [0, -0.3, 0.5, 0.03], [0, 0.3, 0.5, 0.03]
    ]) {
        decoration('crate-wall', [width, 0.3, depth],
            new V(crateX + dx, 0.65, dz), materials.frame);
    }
    decoration('crate-leg', [0.08, 0.5, 0.08],
        new V(crateX, 0.25, 0), materials.frame);
    ring = addRender(worldRoot, 'predicted-fruit', 'cylinder',
        new pc.Vec3(0.13, 0.006, 0.13), pc.Vec3.ZERO, materials.ring);
    ring.render.castShadows = false;
    ring.enabled = false;
}

function materialColorMaterial(hex) {
    const key = 'extra-' + hex;
    if (!materials[key]) {
        materials[key] = material(device, hex);
    }
    return materials[key];
}

function createStage() {
    app.scene.ambientLight = new pc.Color(0.48, 0.48, 0.48);
    const sun = new pc.Entity('sun');
    sun.addComponent('light', {
        type: 'directional', intensity: 0.95, castShadows: true,
        color: new pc.Color(1, 1, 1), shadowResolution: 1024,
        shadowDistance: 18, shadowBias: 0.2, normalOffsetBias: 0.03
    });
    sun.setEulerAngles(45, 30, 0);
    app.root.addChild(sun);
    const camera = new pc.Entity('camera');
    camera.addComponent('camera', {
        clearColor: new pc.Color(0.97, 0.98, 0.99, 1),
        farClip: 100
    });
    app.root.addChild(camera);
    orbitCamera = setupOrbitCamera(camera, new pc.Vec3(-0.1, 1.2, 0), 6);
    const floor = new pc.Entity('floor');
    floor.setPosition(0, -0.05, 0);
    floor.setLocalScale(14, 0.10, 12);
    floor.addComponent('render', { type: 'box', material: materials.floor });
    floor.addComponent('collision', {
        type: 'box', halfExtents: new pc.Vec3(7, 0.05, 6)
    });
    floor.addComponent('rigidbody', {
        type: 'static', mass: 0, friction: 0.8, restitution: 0
    });
    app.root.addChild(floor);
    // The floor stays when the scene is rebuilt, and so does its wireframe.
    floorOverlay = addRender(floor, 'floor-shape', 'box', new pc.Vec3(1, 1, 1),
        pc.Vec3.ZERO, materials.shape);
    floorOverlay.render.renderStyle = pc.RENDERSTYLE_WIREFRAME;
    floorOverlay.render.castShadows = false;
    floorOverlay.render.receiveShadows = false;
    const grid = new pc.Entity('grid');
    for (let index = -7; index <= 7; index++) {
        addRender(grid, 'grid-x-' + index, 'box',
            new pc.Vec3(0.006, 0.004, 12),
            new pc.Vec3(index, 0.003, 0), materials.grid);
        addRender(grid, 'grid-z-' + index, 'box',
            new pc.Vec3(14, 0.004, 0.006),
            new pc.Vec3(0, 0.003, index), materials.grid);
    }
    app.root.addChild(grid);
}

function setupOrbitCamera(camera, target, radius) {
    let yaw = -12;
    let elevation = 25;
    let distance = radius;
    let dragging = false;
    let x = 0;
    let y = 0;
    const update = function () {
        const a = yaw * DEG;
        const e = elevation * DEG;
        camera.setPosition(
            target.x + distance * Math.sin(a) * Math.cos(e),
            target.y + distance * Math.sin(e),
            target.z + distance * Math.cos(a) * Math.cos(e));
        camera.lookAt(target);
    };
    canvas.addEventListener('pointerdown', function (event) {
        dragging = true;
        x = event.clientX;
        y = event.clientY;
        canvas.setPointerCapture(event.pointerId);
    });
    canvas.addEventListener('pointermove', function (event) {
        if (!dragging) {
            return;
        }
        yaw -= (event.clientX - x) * 0.35;
        elevation = clamp(elevation + (event.clientY - y) * 0.2, 5, 80);
        x = event.clientX;
        y = event.clientY;
        update();
    });
    canvas.addEventListener('pointerup', function () { dragging = false; });
    canvas.addEventListener('pointercancel', function () { dragging = false; });
    canvas.addEventListener('wheel', function (event) {
        event.preventDefault();
        distance = clamp(distance * Math.exp(event.deltaY * 0.001), 2.5, 14);
        update();
    }, { passive: false });
    update();
    return {
        reset: function () {
            yaw = -12;
            elevation = 25;
            distance = radius;
            update();
        }
    };
}

function createWorld() {
    worldRoot = new pc.Entity('sorting-world');
    app.root.addChild(worldRoot);
    fixedBodies = [];
    overlays = [floorOverlay];
    createCell();
    createDeltaRobot();
    const settings = Sorting.SCENARIOS.find(function (entry) {
        return entry.key === scenario;
    });
    controller = new Sorting.Controller(LAYOUT, {
        x: DeltaKinematics.homePosition.x,
        y: DeltaKinematics.homePosition.y,
        z: DeltaKinematics.homePosition.z
    });
    controller.tracking = settings.tracking;
    controller.peakSpeed = DEFAULTS.robotSpeed;
    beltSpeedTarget = settings.beltSpeed;
    vacuum = settings.vacuum;
    feed = Sorting.createFeed(DEFAULTS.seed);
    fruits = [];
    suction = new FruitGrip.Suction();
    nextFruitId = 0;
    sinceFeed = 0;
    previousAngles = HOME_ANGLES.slice();
    commandReachable = true;
    stats = {
        fed: 0, correct: 0, wrong: 0, rejected: 0, missed: 0,
        dropped: 0, failed: 0, lost: 0, picks: 0,
        graspErrors: [], releases: [], byKind: {}
    };
    for (const kind of Sorting.KINDS) {
        stats.byKind[kind.key] = { correct: 0, wrong: 0 };
    }
    const loaded = Math.floor((LAYOUT.windowStart - 0.1 - FEED_X) / pitch);
    for (let index = loaded; index >= 0; index--) {
        feedFruit(FEED_X + index * pitch);
    }
}

function getJointAngle(joint) {
    const constraint = joint.entity.joint.constraint;
    return HOME_ANGLES[joint.index] +
        (constraint && typeof constraint.getHingeAngle === 'function'
            ? constraint.getHingeAngle() / DEG : 0);
}

function constraintError() {
    let maximum = 0;
    for (const rod of robot.rods) {
        const joint = robot.joints[rod.index];
        const offset = DeltaKinematics.tangent(rod.index).scale(
            rod.side * DeltaKinematics.geometry.rodOffset);
        const upperAxis = joint.child.getRotation().transformVector(pc.Vec3.UP);
        const upperEnd = joint.child.getPosition().clone()
            .add(upperAxis.mulScalar(
                DeltaKinematics.geometry.upperLength / 2))
            .add(scenePoint(offset));
        const radial = scenePoint(DeltaKinematics.radial(rod.index));
        const platformEnd = robot.platform.getPosition().clone()
            .add(robot.platform.getRotation().transformVector(radial)
                .mulScalar(DeltaKinematics.geometry.platformRadius))
            .add(robot.platform.getRotation().transformVector(scenePoint(offset)));
        const rodAxis = rod.entity.getRotation().transformVector(pc.Vec3.UP);
        const rodUpper = rod.entity.getPosition().clone()
            .sub(rodAxis.clone().mulScalar(rod.length / 2));
        const rodPlatform = rod.entity.getPosition().clone()
            .add(rodAxis.clone().mulScalar(rod.length / 2));
        maximum = Math.max(maximum,
            rodUpper.distance(upperEnd),
            rodPlatform.distance(platformEnd));
    }
    return maximum;
}

// One step of Bullet with the belt running. The belt is a body that stays in
// place and has the speed of its surface, so that the friction of the contact
// carries the fruit. Bullet takes the velocity of a kinematic body from where
// the body was one step ago: before the step the belt is put one step of
// travel ahead and told that it comes from its place, and after the step it is
// put back.
let beltTransform = null;
let beltOrigin = null;
function stepWorld(dt) {
    if (!beltTransform) {
        beltTransform = new Ammo.btTransform();
        beltOrigin = new Ammo.btVector3(0, 0, 0);
    }
    belt.body.setPosition(belt.home.x + belt.speed * dt, belt.home.y, belt.home.z);
    beltOrigin.setValue(belt.home.x, belt.home.y, belt.home.z);
    beltTransform.setIdentity();
    beltTransform.setOrigin(beltOrigin);
    belt.body.rigidbody.body.setInterpolationWorldTransform(beltTransform);
    app.systems.rigidbody.step(dt);
    belt.body.setPosition(belt.home);
}

function setInertia(entity, inertia) {
    const value = new Ammo.btVector3(inertia, inertia, inertia);
    entity.rigidbody.body.setMassProps(entity.rigidbody.mass, value);
    entity.rigidbody.body.updateInertiaTensor();
    Ammo.destroy(value);
}

// The ball with flat faces as a hull of Ammo.
function createFruitHull(radius) {
    const shape = new Ammo.btConvexHullShape();
    ammoShapes.add(shape);
    const point = new Ammo.btVector3(0, 0, 0);
    for (const corner of FruitGrip.shape.points) {
        point.setValue(...corner.map(function (value) {
            return value * radius;
        }));
        shape.addPoint(point, false);
    }
    Ammo.destroy(point);
    shape.setMargin(HULL_MARGIN);
    shape.recalcLocalAabb();
    useFaceContacts(shape);
    return shape;
}

// The wireframe of that ball in a fruit, which is a mesh of diameter 1 in an
// entity of the scale of the fruit.
function addHullOverlay(entity) {
    if (!fruitMesh) {
        fruitMesh = new pc.Mesh(device);
        fruitMesh.setPositions(FruitGrip.shape.points.flat().map(
            function (value) { return value / 2; }));
        fruitMesh.setIndices(FruitGrip.shape.faces.flatMap(function (face) {
            return face.slice(2).flatMap(function (corner, index) {
                return [face[0], face[index + 1], corner];
            });
        }));
        fruitMesh.update(pc.PRIMITIVE_TRIANGLES);
        // The mesh is kept when the fruit that use it are destroyed.
        fruitMesh.incRefCount();
    }
    const overlay = new pc.Entity(entity.name + '-hull-shape');
    overlay.addComponent('render', {
        meshInstances: [new pc.MeshInstance(fruitMesh, materials.shape)],
        castShadows: false, receiveShadows: false
    });
    overlay.render.renderStyle = pc.RENDERSTYLE_WIREFRAME;
    entity.addChild(overlay);
    overlays.push(overlay);
    return overlay;
}

// Gives a fruit the sphere or the ball with flat faces. The change of group
// takes the body out of the world and puts it back, which also drops the
// contacts that Bullet has found with the old shape.
function setFruitShape(fruit, round) {
    const rigidbody = fruit.entity.rigidbody;
    rigidbody.body.setCollisionShape(
        round ? fruit.entity.collision.shape : fruit.hull);
    rigidbody.group = round ? GROUP.core : GROUP.fruit;
    rigidbody.body.setActivationState(pc.BODYSTATE_DISABLE_DEACTIVATION);
    fruit.wires.sphere.unused = !round;
    fruit.wires.hull.unused = round;
    for (const wire of [fruit.wires.sphere, fruit.wires.hull]) {
        wire.enabled = shapesVisible && !wire.unused;
    }
}

// A fruit with the mass and the moment of inertia of a solid sphere.
function addFruit(name, position, diameter, mass, look) {
    const radius = diameter / 2;
    const entity = new pc.Entity(name);
    entity.setPosition(position);
    entity.setLocalScale(diameter, diameter, diameter);
    entity.addComponent('render', { type: 'sphere', material: look });
    entity.addComponent('collision', { type: 'sphere', radius: radius });
    entity.addComponent('rigidbody', {
        // Bullet multiplies the friction of the two bodies of a contact: the
        // belt has 0.6, and a fruit has 1.
        type: 'dynamic', mass: mass, friction: 1,
        restitution: 0, linearDamping: 0.02, angularDamping: 0
    });
    // A fruit that has come to rest on a stopped belt must not fall asleep: a
    // belt that starts again does not wake it.
    entity.rigidbody.body.setActivationState(pc.BODYSTATE_DISABLE_DEACTIVATION);
    entity.render.castShadows = true;
    entity.render.receiveShadows = true;
    worldRoot.addChild(entity);
    setInertia(entity, FruitGrip.inertia(mass, diameter));
    const record = {
        diameter: diameter, mass: mass,
        entity: entity, body: entity, mesh: entity,
        hull: createFruitHull(radius),
        wires: {
            sphere: addOverlay(entity, 'sphere', new pc.Vec3(1, 1, 1)),
            hull: addHullOverlay(entity)
        }
    };
    setFruitShape(record, false);
    return record;
}

function feedFruit(x) {
    const spec = feed();
    const record = addFruit('fruit-' + nextFruitId,
        new pc.Vec3(x, BELT.top + spec.diameter / 2 + 0.0005, -spec.lateral),
        spec.diameter, spec.mass, materials.fruit[spec.kind]);
    record.entity.rigidbody.linearVelocity = new pc.Vec3(belt.speed, 0, 0);
    fruits.push(Object.assign(record, {
        id: nextFruitId++, kind: spec.kind,
        accept: Sorting.classify(spec.kind, spec.diameter).accept,
        seen: false, gripped: false, bin: null
    }));
    stats.fed++;
}

function removeFruit(fruit) {
    if (suction.fruit === fruit) {
        suction.release();
    }
    for (const wire of [fruit.wires.sphere, fruit.wires.hull]) {
        overlays.splice(overlays.indexOf(wire), 1);
    }
    fruits.splice(fruits.indexOf(fruit), 1);
    destroyEntity(fruit.entity);
    destroyShape(fruit.hull);
}

function cupLip() {
    return robot.platform.getPosition().clone().sub(
        new pc.Vec3(0, TOOL_LENGTH, 0));
}

// The vacuum pulls the fruit up against the lip, and the robot down with the
// same force along the same line. Only the contact with the lip holds the fruit.
// Returns whether a fruit has come off the cup.
function updateSuction(dt) {
    const lip = cupLip();
    const before = suction.fruit;
    const wasSeated = suction.seated;
    const loose = fruits.filter(function (fruit) { return !fruit.bin; });
    const event = suction.update(dt, lip, vacuum, controller.vacuum, loose,
        function (fruit) { return fruit.entity.getPosition(); });
    if (suction.fruit !== before) {
        // The cup touches spheres only. A fruit that is let go over a bin
        // stays a sphere, because fruit with flat faces stand on each other.
        // One that is lost or left on the belt gets its flat faces back.
        if (suction.fruit) {
            setFruitShape(suction.fruit, true);
        } else {
            setFruitShape(before, wasSeated && !controller.vacuum);
        }
    }
    if (event === 'seated') {
        const centre = suction.fruit.entity.getPosition();
        suction.fruit.gripped = true;
        stats.picks++;
        stats.graspErrors.push(Math.hypot(centre.x - lip.x, centre.z - lip.z));
    }
    if (suction.force > 0) {
        const pull = new pc.Vec3(0, suction.force, 0);
        const arm = suction.fruit.entity.getPosition().clone()
            .sub(robot.platform.getPosition());
        suction.fruit.entity.rigidbody.applyForce(pull);
        robot.platform.rigidbody.applyForce(pull.clone().mulScalar(-1), arm);
    }
    return event === 'broken';
}

function setBeltSpeed(value) {
    beltSpeedTarget = clamp(Number(value), BELT_SPEED_MIN, 0.5);
}

function setPitch(value) {
    pitch = clamp(Number(value), 0.25, 0.8);
}

function setVacuum(value) {
    vacuum = clamp(Number(value), 2, 40);
}

function setRobotSpeed(value) {
    controller.peakSpeed = clamp(Number(value), 0.5, 2);
}

function applyScenario(key) {
    const settings = Sorting.SCENARIOS.find(function (entry) {
        return entry.key === key;
    });
    scenario = key;
    setBeltSpeed(settings.beltSpeed);
    setVacuum(settings.vacuum);
    controller.tracking = settings.tracking;
}

function updateDemo() {
    if (demoTicks >= Math.round(DEMO_STAGES[demoStage].seconds / TIME_STEP)) {
        demoStage = (demoStage + 1) % DEMO_STAGES.length;
        demoTicks = 0;
        applyScenario(DEMO_STAGES[demoStage].scenario);
    }
    demoTicks++;
}

function control(dt) {
    if (autoDemo) {
        updateDemo();
    }
    belt.speed += clamp(
        beltSpeedTarget - belt.speed, -BELT_ACCELERATION * dt,
        BELT_ACCELERATION * dt);
    belt.travel += belt.speed * dt;
    sinceFeed += belt.speed * dt;
    if (sinceFeed >= pitch) {
        sinceFeed -= pitch;
        feedFruit(FEED_X);
    }
    const lost = updateSuction(dt);
    const event = controller.update(dt, belt, suction.holding, lost);
    if (event === 'failed') {
        stats.failed++;
    } else if (event === 'dropped') {
        stats.lost++;
    } else if (event === 'released') {
        stats.releases.push(physicsTicks * TIME_STEP);
    }

    const command = new LeftHanded.Vector3(
        controller.position.x, controller.position.y, controller.position.z);
    const result = DeltaKinematics.inverse(command, previousAngles);
    commandReachable = result.reachable &&
        result.positionError < 0.025;
    if (commandReachable) {
        previousAngles = result.angles.slice();
    }
    for (const joint of robot.joints) {
        const target = previousAngles[joint.index];
        const feedForward = (target - joint.command) * DEG / dt;
        joint.command = target;
        const error = (target - getJointAngle(joint)) * DEG;
        joint.entity.joint.motorSpeed = clamp(
            feedForward + JOINT_GAIN * error,
            -JOINT_MAX_SPEED, JOINT_MAX_SPEED) / DEG;
        joint.entity.joint.maxMotorForce = JOINT_TORQUE;
    }
}

function measure() {
    physicsTicks++;
    for (const fruit of fruits.slice()) {
        if (suction.seated && suction.fruit === fruit || fruit.bin) {
            continue;
        }
        const position = leftPoint(fruit.entity.getPosition());
        if (!fruit.seen && position.x >= CAMERA_X) {
            fruit.seen = true;
            controller.detect(fruit.id, fruit.kind, fruit.diameter,
                position.z, belt.travel - (position.x - CAMERA_X));
        }
        const bin = bins.find(function (entry) {
            return Math.abs(position.x - entry.x) < BIN.width / 2 &&
                Math.abs(position.z - entry.z) < BIN.depth / 2 &&
                position.y < BIN.rim - 0.03;
        });
        if (bin) {
            const correct = fruit.accept && bin.kind === fruit.kind;
            stats[correct ? 'correct' : 'wrong']++;
            stats.byKind[bin.kind][correct ? 'correct' : 'wrong']++;
            fruit.bin = bin;
            bin.fruits.push(fruit);
            if (bin.fruits.length > BIN.capacity) {
                removeFruit(bin.fruits.shift());
            }
        } else if (position.y < BELT.top - 0.12) {
            if (!fruit.accept && !fruit.gripped) {
                stats.rejected++;
            } else if (fruit.gripped) {
                stats.dropped++;
            } else {
                stats.missed++;
            }
            removeFruit(fruit);
        }
    }
}

function updateReadouts() {
    if (!Number.isFinite(robot.platform.getPosition().length())) {
        reportError(new Error('Non-finite physics state. Reload the page to restart.'));
        return;
    }
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    const phases = {
        WAIT: 'Waiting for fruit',
        APPROACH: 'Following the fruit',
        DESCEND: 'Lowering the cup',
        SEAL: 'Gripping',
        LIFT: 'Lifting',
        CARRY: 'Carrying to the bin',
        RELEASE: 'Releasing'
    };
    const now = physicsTicks * TIME_STEP;
    const recent = stats.releases.filter(function (time) {
        return now - time <= 30;
    }).length;
    const cycles = controller.cycleSeconds;
    const grasps = stats.graspErrors;
    text('demo-stage', autoDemo ? DEMO_STAGES[demoStage].label : 'Manual');
    text('robot-state', phases[controller.phase] +
        (controller.target ? ' (' +
            Sorting.kind(controller.target.kind).name.toLowerCase() + ')' : ''));
    text('belt-speed', belt.speed.toFixed(2) + ' m/s');
    text('cycle', cycles.length
        ? cycles[cycles.length - 1].toFixed(2) + ' s' : 'no cycle yet');
    text('rate', recent * 2 + ' per min');
    text('grasp-error', grasps.length
        ? (grasps[grasps.length - 1] * 1000).toFixed(1) + ' mm'
        : 'no grip yet');
    text('suction', suction.force.toFixed(1) + ' / ' +
        FruitGrip.capacity(vacuum).toFixed(1) + ' N');
    text('holding', suction.seated
        ? FruitGrip.needed(suction.fruit.mass, suction.fruit.diameter,
            controller.acceleration, GRAVITY).toFixed(1) + ' N'
        : 'no fruit');
    for (const kind of Sorting.KINDS) {
        const count = stats.byKind[kind.key];
        text('bin-' + kind.key, count.correct + ' / ' + count.wrong);
    }
    text('rejected', String(stats.rejected));
    text('missed', String(stats.missed));
    text('failed', String(stats.failed));
    text('dropped', String(stats.lost));
    text('time', now.toFixed(2) + ' s' + (paused ? ' (paused)' : ''));
    for (let index = 0; index < belt.marks.length; index++) {
        const offset = (index * MARK_PITCH + belt.travel) % BELT.length;
        belt.marks[index].setPosition(
            BELT.start + offset, BELT.top + 0.003, 0);
    }
    const target = controller.target;
    ring.enabled = Boolean(target) && !suction.seated &&
        document.getElementById('ring').checked;
    if (target) {
        ring.setPosition(scenePoint(new LeftHanded.Vector3(
            controller.predict(target, belt.travel),
            BELT.top + 0.006, target.lateral)));
    }
    if (autoDemo) {
        syncSliders();
    }
}

function syncSliders() {
    const set = function (id, value, label) {
        document.getElementById(id).value = value;
        document.getElementById(id + '-value').textContent = label;
    };
    document.getElementById('scenario').value = scenario;
    set('belt', beltSpeedTarget, beltSpeedTarget.toFixed(2) + ' m/s');
    set('pitch', pitch, pitch.toFixed(2) + ' m');
    set('vacuum', vacuum, vacuum.toFixed(0) + ' kPa');
    set('robot-speed', controller.peakSpeed,
        controller.peakSpeed.toFixed(1) + ' m/s');
    document.getElementById('tracking').checked = controller.tracking;
}

function setDemo(enabled) {
    if (enabled && !autoDemo) {
        demoStage = 0;
        demoTicks = 0;
        applyScenario(DEMO_STAGES[0].scenario);
        setPitch(DEFAULTS.pitch);
        setRobotSpeed(DEFAULTS.robotSpeed);
    }
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    for (const id of ['scenario', 'belt', 'pitch', 'vacuum',
        'robot-speed', 'tracking']) {
        document.getElementById(id).disabled = enabled;
    }
    syncSliders();
}

function setPaused(value) {
    paused = value;
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

function stepPhysics(dt) {
    if (paused) {
        return;
    }
    control(dt);
    stepWorld(dt);
    measure();
}

function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    control(TIME_STEP);
    stepWorld(TIME_STEP);
    measure();
    updateReadouts();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const overlay of overlays) {
        if (!overlay.destroyed) {
            overlay.enabled = visible && !overlay.unused;
        }
    }
    document.getElementById('shapes').checked = visible;
}

function resetSimulation() {
    destroyEntity(worldRoot);
    Array.from(ammoShapes).forEach(destroyShape);
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    scenario = DEFAULTS.scenario;
    pitch = DEFAULTS.pitch;
    shapesVisible = true;
    loop.reset();
    orbitCamera.reset();
    createWorld();
    syncControls();
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    document.getElementById('ring').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    app.systems.rigidbody.gravity.set(0, -GRAVITY, 0);
    setDemo(true);
    setPhysicsShapes(true);
    updateReadouts();
}

function setupControls() {
    const select = document.getElementById('scenario');
    for (const entry of Sorting.SCENARIOS) {
        select.add(new Option(entry.name, entry.key));
    }
    select.addEventListener('change', function (event) {
        applyScenario(event.target.value);
        syncSliders();
    });
    const sliders = {
        belt: setBeltSpeed,
        pitch: setPitch,
        vacuum: setVacuum,
        'robot-speed': setRobotSpeed
    };
    for (const id of Object.keys(sliders)) {
        document.getElementById(id).addEventListener('input', function (event) {
            sliders[id](event.target.value);
            syncSliders();
        });
    }
    document.getElementById('tracking').addEventListener('change', function (event) {
        controller.tracking = event.target.checked;
    });
    document.getElementById('gravity').addEventListener('change', function (event) {
        app.systems.rigidbody.gravity.set(
            0, event.target.checked ? -GRAVITY : 0, 0);
    });
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
    });
    document.getElementById('shapes').addEventListener('change', function (event) {
        setPhysicsShapes(event.target.checked);
    });
    document.getElementById('pause').addEventListener('click', function () {
        setPaused(!paused);
    });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', resetSimulation);
    syncControls();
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
        renders: app.root.findComponents('render').length,
        fruits: fruits.length,
        ammoShapes: ammoShapes.size,
        overlays: overlays.filter(function (entry) {
            return !entry.destroyed;
        }).length
    };
}

function bodyVelocity(body) {
    return body.rigidbody.linearVelocity.clone();
}

window.sample = {
    TIME_STEP: TIME_STEP,
    GRAVITY: GRAVITY,
    LAYOUT: LAYOUT,
    BELT_END: BELT_END,
    BELT_SPEED_MIN: BELT_SPEED_MIN,
    BELT: BELT,
    BELT_ACCELERATION: BELT_ACCELERATION,
    CUP_FRICTION: CUP_FRICTION,
    GROUP: GROUP,
    DEFAULTS: DEFAULTS,
    DEMO_STAGES: DEMO_STAGES,
    AMMO_URLS: AMMO_URLS,
    PLAYCANVAS_VERSION: PLAYCANVAS_VERSION,
    get app() { return app; },
    get device() { return device; },
    get world() { return app.systems.rigidbody; },
    get robot() { return robot; },
    get controller() { return controller; },
    get fruits() { return fruits; },
    get stats() { return stats; },
    get suction() { return suction; },
    get commandReachable() { return commandReachable; },
    get demoStage() { return demoStage; },
    get physicsTicks() { return physicsTicks; },
    get paused() { return paused; },
    get autoDemo() { return autoDemo; },
    get scenario() { return scenario; },
    get beltSpeedTarget() { return beltSpeedTarget; },
    get belt() { return belt; },
    get pitch() { return pitch; },
    get vacuum() { return vacuum; },
    bodyVelocity: bodyVelocity,
    createLipShape: createLipShape,
    addFruit: addFruit,
    setFruitShape: setFruitShape,
    stepWorld: stepWorld,
    constraintError: constraintError,
    setDemo: setDemo,
    setPhysicsShapes: setPhysicsShapes,
    resetSimulation: resetSimulation,
    updateReadouts: updateReadouts,
    advanceFrame: function (milliseconds) {
        loop.advance(milliseconds / 1000);
        updateReadouts();
    },
    advanceFixed: function (seconds, inspect) {
        for (let index = 0; index < Math.round(seconds / TIME_STEP); index++) {
            control(TIME_STEP);
            stepWorld(TIME_STEP);
            measure();
            if (inspect) {
                inspect();
            }
        }
        updateReadouts();
    },
    stopLoop: function () {
        manualMode = true;
        loop.stop();
    },
    startLoop: function () {
        manualMode = false;
        loop.start();
    },
    counts: counts
};

async function init() {
    await loadAmmo();
    const renderer = new URLSearchParams(location.search).get('renderer') || 'auto';
    const graphics = await createApp(canvas, renderer);
    app = graphics.app;
    device = graphics.device;
    app.start();
    configurePhysics(app, TIME_STEP);
    // The belt rubs a fruit along its travel, and the guides and the cup rub
    // it across. By default Bullet solves the friction of a contact along one
    // direction only.
    useTwoFrictionDirections(app);
    app.systems.rigidbody.dynamicsWorld.getSolverInfo().set_m_numIterations(SOLVER_ITERATIONS);
    createMaterials();
    createStage();
    createWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    app.on('update', function (dt) {
        if (!manualMode) {
            loop.advance(dt);
        }
        updateReadouts();
    });
    setupControls();
    resizeCanvas();
    resizeObserver = new ResizeObserver(resizeCanvas);
    resizeObserver.observe(canvas.parentElement);
    app.on('destroy', function () {
        resizeObserver.disconnect();
        for (const value of Object.values(materials)) {
            if (value && typeof value.destroy === 'function') {
                destroyMaterial(value);
            }
        }
    });
    document.getElementById('status').textContent =
        (device.isWebGPU ? 'WebGPU' : 'WebGL 2') +
        ' | PlayCanvas ' + PLAYCANVAS_VERSION +
        ' | Ammo.js | Physics: 240 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
