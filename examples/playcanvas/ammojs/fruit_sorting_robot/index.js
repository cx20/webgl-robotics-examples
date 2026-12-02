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
const JOINT_GAIN = 5;
const JOINT_MAX_SPEED = 12;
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
        return BELT.top + diameter + TOOL_LENGTH;
    },
    bins: {
        apple: { x: -0.20, z: 0.40 },
        orange: { x: 0.20, z: 0.40 },
        lime: { x: 0, z: -0.40 }
    }
};
const SEAL = { lateral: 0.015, above: 0.008, below: 0.012 };
const FRUIT_INERTIA_PER_MASS = 1;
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
let held;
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
    materials.floor = material(device, '#e2e8f0');
    materials.belt = material(device, '#2f3947');
    materials.frame = material(device, '#8695a8');
    materials.base = material(device, '#8695a8', { opacity: 0.25 });
    materials.platform = material(device, '#48576b');
    materials.arm = material(device, '#5f7896');
    materials.cup = material(device, '#1f2733');
    materials.camera = material(device, '#2f4a6b');
    materials.window = material(device, '#1f7a4d');
    materials.grid = material(device, '#bac7d8');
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

function addOverlay(body, type, scale) {
    const entity = addRender(body, body.name + '-shape', type, scale,
        pc.Vec3.ZERO, materials.shape);
    entity.render.renderStyle = pc.RENDERSTYLE_WIREFRAME;
    entity.render.castShadows = false;
    entity.render.receiveShadows = false;
    entity.enabled = shapesVisible;
    overlays.push(entity);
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
    return addRender(worldRoot, name, 'box', size,
        scenePoint(position), look);
}

function fixture(name, size, position, friction, look) {
    const body = makeBox(name, new pc.Vec3(size[0], size[1], size[2]),
        scenePoint(position), {
            type: 'static', mass: 0, friction: friction, material: look
        });
    fixedBodies.push(body);
    return body;
}

function setNoRobotCollision(entity) {
    entity.rigidbody.group = 256;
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
            mass: PLATFORM_MASS, material: materials.platform, friction: 0.5
        });
    setNoRobotCollision(platform);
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
    addRender(platform, 'suction-stem', 'cylinder',
        new pc.Vec3(0.03, TOOL_LENGTH - 0.06, 0.03),
        new pc.Vec3(0, -0.04 - (TOOL_LENGTH - 0.06) / 2, 0),
        materials.frame);
    addRender(platform, 'suction-cup', 'cylinder',
        new pc.Vec3(0.05, 0.02, 0.03),
        new pc.Vec3(0, -TOOL_LENGTH + 0.01, 0), materials.cup);
    robot.bodies = [base].concat(robot.meshes);
    robot.collisionBodies = robot.bodies.filter(function (body) {
        return body.rigidbody.type !== 'static' || body === base;
    });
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
    held = null;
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

function feedFruit(x) {
    const spec = feed();
    const radius = spec.diameter / 2;
    const entity = new pc.Entity('fruit-' + nextFruitId);
    entity.setPosition(x, BELT.top + radius + 0.002, -spec.lateral);
    entity.setLocalScale(spec.diameter, spec.diameter, spec.diameter);
    entity.addComponent('render', {
        type: 'sphere', material: materials.fruit[spec.kind]
    });
    entity.addComponent('collision', { type: 'sphere', radius: radius });
    entity.addComponent('rigidbody', {
        // Bullet multiplies the friction of the two bodies of a contact: the
        // belt has 0.6, and a fruit has 1.
        type: 'dynamic', mass: spec.mass, friction: 1,
        restitution: 0, linearDamping: 0.02, angularDamping: 0.05
    });
    // A fruit that has come to rest on a stopped belt must not fall asleep: a
    // belt that starts again does not wake it.
    entity.rigidbody.body.setActivationState(pc.BODYSTATE_DISABLE_DEACTIVATION);
    entity.render.castShadows = true;
    entity.render.receiveShadows = true;
    worldRoot.addChild(entity);
    entity.rigidbody.linearVelocity = new pc.Vec3(belt.speed, 0, 0);
    setInertia(entity, spec.mass * FRUIT_INERTIA_PER_MASS);
    addOverlay(entity, 'sphere', new pc.Vec3(1, 1, 1));
    const record = {
        id: nextFruitId++, kind: spec.kind, diameter: spec.diameter,
        mass: spec.mass, accept: Sorting.classify(spec.kind, spec.diameter).accept,
        entity: entity, body: entity, mesh: entity,
        seen: false, gripped: false, bin: null
    };
    fruits.push(record);
    stats.fed++;
}

function removeFruit(fruit) {
    const overlay = fruit.entity.children.find(function (child) {
        return child.name.endsWith('-shape');
    });
    if (overlay) {
        overlays.splice(overlays.indexOf(overlay), 1);
    }
    fruits.splice(fruits.indexOf(fruit), 1);
    destroyEntity(fruit.entity);
}

function cupLip() {
    return robot.platform.getPosition().clone().sub(
        new pc.Vec3(0, TOOL_LENGTH, 0));
}

function fruitUnderCup() {
    const lip = cupLip();
    let best = null;
    let bestOffset = SEAL.lateral;
    for (const fruit of fruits) {
        if (fruit.bin) {
            continue;
        }
        const position = fruit.entity.getPosition();
        const offset = Math.hypot(position.x - lip.x, position.z - lip.z);
        const gap = lip.y - (position.y + fruit.diameter / 2);
        if (offset < bestOffset && gap < SEAL.above &&
            gap > -SEAL.below) {
            best = fruit;
            bestOffset = offset;
        }
    }
    return best ? { fruit: best, offset: bestOffset } : null;
}

function grip(fruit) {
    const joint = makeJoint('suction-' + fruit.id,
        pc.JOINTTYPE_FIXED, fruit.entity, robot.platform,
        cupLip(), new pc.Quat());
    fruit.gripped = true;
    held = { fruit: fruit, joint: joint };
    stats.picks++;
}

function letGo() {
    if (held) {
        destroyEntity(held.joint);
        held = null;
    }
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
    let lost = false;
    if (held) {
        if (!controller.vacuum) {
            letGo();
        } else if (Sorting.holdingForce(
            held.fruit.mass, controller.acceleration, GRAVITY) >
            Sorting.suctionCapacity(vacuum)) {
            letGo();
            lost = true;
        }
    } else if (controller.vacuum && controller.phase === 'SEAL') {
        const under = fruitUnderCup();
        if (under) {
            grip(under.fruit);
            stats.graspErrors.push(under.offset);
        }
    }
    const event = controller.update(dt, belt, Boolean(held), lost);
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
        if (held && held.fruit === fruit || fruit.bin) {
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
    text('suction', Sorting.suctionCapacity(vacuum).toFixed(1) + ' N');
    text('holding', held
        ? Sorting.holdingForce(
            held.fruit.mass, controller.acceleration, GRAVITY).toFixed(1) + ' N'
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
    ring.enabled = Boolean(target) && !held &&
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
            overlay.enabled = visible;
        }
    }
    document.getElementById('shapes').checked = visible;
}

function resetSimulation() {
    destroyEntity(worldRoot);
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
    FRUIT_INERTIA_PER_MASS: FRUIT_INERTIA_PER_MASS,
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
    get held() { return held; },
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
