import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    DEG, GRAVITY, RHODONITE_VERSION, RAPIER_VERSION, RAPIER_URL, FixedStepLoop,
    addVector, createApp, createMaterial, createMesh, createStage, disposeEntities,
    loadRapier, mirrorAxis, mirrorPoint, normalizeVector, quaternionFromAxis, quaternionInverse,
    refreshEntities, render, rotateVector, setEntityPose,
    subtractVector
} from '../rhodonite-rapier-common.js?v=20261211a';

const TIME_STEP = 1 / 240;
const JOINT_TORQUE = 180;
const JOINT_FRAME_OFFSET = 90;
const JOINT_POSITION_GAIN = 5000;
const JOINT_RATE_GAIN = 200;
const UPPER_MASS = 0.45;
const ROD_MASS = 0.09;
const PLATFORM_MASS = 0.9;
const JOINT_GAIN = 18;
const JOINT_MAX_SPEED = 12;
const HOME_ANGLES = [50, 50, 50];
const BELT = {
    start: -1.9, length: 3.2, top: 1.02, width: 0.5, thickness: 0.06
};
const BELT_END = BELT.start + BELT.length;
const BELT_ACCELERATION = 0.3;
const BELT_SPEED_MIN = 0.12;
const MARK_PITCH = 0.2;
const FEED_X = BELT.start + 0.12;
const CAMERA_X = -1.05;
const TOOL_LENGTH = 0.16;
const BIN = {
    width: 0.36, depth: 0.26, rim: 1.06, floor: 0.80, capacity: 6
};
const LAYOUT = {
    ready: { x: -0.12, y: 1.42, z: 0 },
    windowStart: -0.30,
    windowEnd: 0.24,
    overrun: 0.04,
    cameraX: CAMERA_X,
    hover: 0.10,
    travelHeight: 1.42,
    graspHeight(diameter) {
        return BELT.top + FruitGrip.graspHeight(diameter) + TOOL_LENGTH;
    },
    bins: {
        apple: { x: -0.20, z: 0.40 },
        orange: { x: 0.20, z: 0.40 },
        lime: { x: 0, z: -0.40 }
    }
};
// A fruit has two colliders: a ball with flat faces (GROUP_OBJECT) that touches
// the belt and the bins, and the sphere inside it (GROUP_CORE) that touches the
// cup and the other fruit. The links of the robot touch nothing.
const GROUP_WORLD = 1;
const GROUP_ROBOT = 2;
const GROUP_OBJECT = 4;
const GROUP_CORE = 8;
// The smaller friction of a contact counts; a fruit has 1.
const CUP_FRICTION = 0.8;
const DEFAULTS = {
    scenario: 'normal', pitch: 0.4, robotSpeed: 1.2, seed: 20261201
};
const CHART_SECONDS = 8;
const CHART_TICKS = 4;
const DEMO_STAGES = [
    {
        scenario: 'normal', seconds: 24,
        label: 'Stage 1: normal. The delta robot tracks and sorts each accepted fruit.'
    },
    {
        scenario: 'fast-belt', seconds: 18,
        label: 'Stage 2: fast belt. Cycle time limits let some accepted fruit pass.'
    },
    {
        scenario: 'no-tracking', seconds: 16,
        label: 'Stage 3: no conveyor tracking. The cup seals at the old camera position.'
    },
    {
        scenario: 'weak-vacuum', seconds: 18,
        label: 'Stage 4: weak vacuum. Acceleration tears heavier fruit from the cup.'
    }
];
const canvas = document.getElementById('c');
const staticEntities = [];
const materials = {};
let app;
let stage;
let world;
let entities = [];
let overlays = [];
let floorOverlay;
let robot;
let belt;
let ring;
let controller;
let feed;
let fruits;
let bins;
let suction;
let stats;
let charts;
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
let loop;
let lastFrameTime = 0;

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

function distance(a, b) {
    return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

function dot(a, b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

function packGroups(group, mask) {
    return ((group & 0xffff) << 16) | (mask & 0xffff);
}

function setVisible(entity, visible) {
    entity.getSceneGraph().isVisible = visible;
}

function quaternionAlign(from, to) {
    const a = normalizeVector(from);
    const b = normalizeVector(to);
    const axis = {
        x: a.y * b.z - a.z * b.y,
        y: a.z * b.x - a.x * b.z,
        z: a.x * b.y - a.y * b.x
    };
    const size = Math.hypot(axis.x, axis.y, axis.z);
    if (size < 1e-8) {
        return quaternionFromAxis(
            Math.abs(a.y) < 0.9 ? point(0, 1, 0) : point(1, 0, 0),
            dot(a, b) < 0 ? 180 : 0);
    }
    return quaternionFromAxis(
        point(axis.x / size, axis.y / size, axis.z / size),
        Math.acos(clamp(dot(a, b), -1, 1)) / DEG);
}

function localPoint(body, worldPoint) {
    return rotateVector(
        subtractVector(worldPoint, body.translation()),
        quaternionInverse(body.rotation()));
}

function localAxis(body, worldAxis) {
    return rotateVector(worldAxis, quaternionInverse(body.rotation()));
}

function worldAnchor(body, local) {
    return addVector(body.translation(),
        rotateVector(local, body.rotation()));
}

function createMaterials() {
    materials.floor = createMaterial(app.engine, '#e2e8f0', { shadow: true });
    materials.belt = createMaterial(app.engine, '#2f3947');
    materials.frame = createMaterial(app.engine, '#8695a8');
    materials.base = createMaterial(app.engine, '#8695a8', { opacity: 0.3 });
    materials.platform = createMaterial(app.engine, '#48576b');
    materials.arm = createMaterial(app.engine, '#5f7896');
    materials.cup = createMaterial(app.engine, '#1f2733');
    materials.camera = createMaterial(app.engine, '#2f4a6b');
    materials.window = createMaterial(app.engine, '#1f7a4d');
    materials.grid = createMaterial(app.engine, '#bac7d8', { lighting: false });
    materials.ring = createMaterial(app.engine, '#ffffff', { opacity: 0.9 });
    materials.shape = createMaterial(app.engine, '#ff2bd6', { wireframe: true });
    materials.fruit = {};
    materials.bins = {};
    for (const kind of Sorting.KINDS) {
        materials.fruit[kind.key] = createMaterial(app.engine, kind.color);
        const value = Number.parseInt(kind.color.slice(1), 16);
        const mixed = [
            ((value >> 16) & 255) + 255,
            ((value >> 8) & 255) + 255,
            (value & 255) + 255
        ].map(function (channel) {
            return Math.round(channel * 0.5)
                .toString(16).padStart(2, '0');
        });
        materials.bins[kind.key] = createMaterial(
            app.engine, '#' + mixed.join(''));
    }
}

function createStaticScene() {
    staticEntities.push(createMesh(app.engine, {
        type: 'box', size: point(14, 0.1, 12),
        position: point(0, -0.05, 0), material: materials.floor
    }));
    // The floor is a physics shape too. It stays when the scene is rebuilt.
    floorOverlay = createMesh(app.engine, {
        type: 'box', size: point(14, 0.1, 12),
        position: point(0, -0.05, 0), material: materials.shape
    });
    staticEntities.push(floorOverlay);
    for (let index = -7; index <= 7; index++) {
        staticEntities.push(
            createMesh(app.engine, {
                type: 'box', size: point(0.006, 0.004, 12),
                position: point(index, 0.003, 0), material: materials.grid
            }),
            createMesh(app.engine, {
                type: 'box', size: point(14, 0.004, 0.006),
                position: point(0, 0.003, index), material: materials.grid
            }));
    }
}

function addMesh(type, options) {
    const entity = createMesh(app.engine, {
        type, material: options.material,
        size: options.size, radius: options.radius, height: options.height,
        position: options.position, rotation: options.rotation
    });
    entities.push(entity);
    return entity;
}

function bodyRecord(type, dimensions, position, options) {
    let description;
    const bodyType = options.bodyType ||
        (options.mass > 0 ? 'dynamic' : 'fixed');
    if (bodyType === 'dynamic') description = RAPIER.RigidBodyDesc.dynamic();
    else if (bodyType === 'kinematic') {
        description = RAPIER.RigidBodyDesc.kinematicVelocityBased();
    } else {
        description = RAPIER.RigidBodyDesc.fixed();
    }
    description
        .setTranslation(position.x, position.y, position.z)
        .setRotation(options.rotation || { x: 0, y: 0, z: 0, w: 1 })
        .setLinearDamping(options.linearDamping ?? 0.01)
        .setAngularDamping(options.angularDamping ?? 0.08);
    const body = world.createRigidBody(description);
    body.setAdditionalSolverIterations(5);
    let colliderDescription;
    if (type === 'box') {
        colliderDescription = RAPIER.ColliderDesc.cuboid(
            dimensions.x * 0.5, dimensions.y * 0.5, dimensions.z * 0.5);
    } else if (type === 'cylinder') {
        colliderDescription = RAPIER.ColliderDesc.cylinder(
            dimensions.height * 0.5, dimensions.radius);
    } else {
        colliderDescription = RAPIER.ColliderDesc.ball(dimensions.radius);
    }
    colliderDescription
        .setFriction(options.friction ?? 0.6)
        .setRestitution(options.restitution ?? 0)
        .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Min)
        .setCollisionGroups(packGroups(
            options.group ?? GROUP_WORLD,
            options.mask ?? (GROUP_WORLD | GROUP_OBJECT)));
    if (bodyType === 'dynamic') {
        let volume;
        if (type === 'box') {
            volume = dimensions.x * dimensions.y * dimensions.z;
        } else if (type === 'cylinder') {
            volume = Math.PI * dimensions.radius *
                dimensions.radius * dimensions.height;
        } else {
            volume = Math.PI * dimensions.radius *
                dimensions.radius * dimensions.radius * 4 / 3;
        }
        colliderDescription.setDensity(options.mass / volume);
    } else {
        colliderDescription.setDensity(0);
    }
    const collider = world.createCollider(colliderDescription, body);
    const entity = addMesh(type, {
        size: type === 'box' ? dimensions : undefined,
        radius: type === 'cylinder' || type === 'sphere'
            ? dimensions.radius : undefined,
        height: type === 'cylinder' ? dimensions.height : undefined,
        material: options.material,
        position, rotation: options.rotation
    });
    let overlay = null;
    if (options.overlay !== false) {
        overlay = addMesh(type, {
            size: type === 'box' ? dimensions : undefined,
            radius: type === 'cylinder' || type === 'sphere'
                ? dimensions.radius : undefined,
            height: type === 'cylinder' ? dimensions.height : undefined,
            material: materials.shape,
            position, rotation: options.rotation
        });
        setVisible(overlay, shapesVisible);
        overlays.push(overlay);
    }
    return {
        name: options.name || type, body, collider, entity, overlay,
        type: bodyType, dimensions, anchor: { ...position }
    };
}

function decorationBox(size, position, material, rotation) {
    return addMesh('box', { size, position: mirrorPoint(position), material, rotation });
}

function fixture(size, position, friction, material, rotation) {
    return bodyRecord('box', size, mirrorPoint(position), {
        material, friction, rotation, bodyType: 'fixed',
        group: GROUP_WORLD, mask: GROUP_OBJECT
    });
}

function cylinderBetween(start, end, radius, options) {
    const direction = subtractVector(end, start);
    const length = Math.hypot(direction.x, direction.y, direction.z);
    const center = point(
        (start.x + end.x) * 0.5,
        (start.y + end.y) * 0.5,
        (start.z + end.z) * 0.5);
    return bodyRecord('cylinder', { radius, height: length }, center, {
        material: options.material,
        mass: options.mass,
        friction: options.friction,
        rotation: quaternionAlign(point(0, 1, 0), direction),
        group: GROUP_ROBOT, mask: 0
    });
}

function addSpherical(bodyA, bodyB, anchorWorld, name) {
    const joint = world.createImpulseJoint(
        RAPIER.JointData.spherical(
            localPoint(bodyA, anchorWorld),
            localPoint(bodyB, anchorWorld)),
        bodyA, bodyB, true);
    joint.setContactsEnabled(false);
    return {
        name, joint, bodyA, bodyB,
        anchorA: localPoint(bodyA, anchorWorld),
        anchorB: localPoint(bodyB, anchorWorld)
    };
}

function createDeltaRobot() {
    const pose = DeltaKinematics.forward(HOME_ANGLES);
    const base = bodyRecord('cylinder',
        { radius: 0.81, height: 0.12 },
        point(0, DeltaKinematics.geometry.baseHeight + 0.10, 0), {
            name: 'delta-base', material: materials.base,
            bodyType: 'fixed', mass: 0,
            group: GROUP_ROBOT, mask: 0, friction: 0.5
        });
    const joints = [];
    const uppers = [];
    const rods = [];
    const jointRecords = [];
    const bodies = [base];
    for (let index = 0; index < 3; index++) {
        const shoulder = mirrorPoint(DeltaKinematics.shoulder(index));
        const elbow = mirrorPoint(pose.elbows[index]);
        const upper = cylinderBetween(
            shoulder, elbow, 0.055, {
                material: materials.arm, mass: UPPER_MASS, friction: 0.5
            });
        bodies.push(upper);
        uppers.push(upper);
        // The hinge tangent is a rotation axis. The rod spacing along
        // the same tangent below is a displacement, not a rotation axis.
        const axisWorld = mirrorAxis(DeltaKinematics.tangent(index));
        const anchorA = localPoint(base.body, shoulder);
        const anchorB = localPoint(upper.body, shoulder);
        const axisA = localAxis(base.body, axisWorld);
        const axisB = localAxis(upper.body, axisWorld);
        const hinge = world.createImpulseJoint(
            RAPIER.JointData.revoluteWithAxes(
                anchorA, anchorB, axisA, axisB),
            base.body, upper.body, true);
        const home = HOME_ANGLES[index];
        hinge.setLimits(
            (-JOINT_FRAME_OFFSET - DeltaKinematics.geometry.maxAngle) * DEG,
            (-JOINT_FRAME_OFFSET - DeltaKinematics.geometry.minAngle) * DEG);
        hinge.setContactsEnabled(false);
        hinge.configureMotorModel(RAPIER.MotorModel.ForceBased);
        hinge.setMotorMaxForce(JOINT_TORQUE);
        const reference = normalizeVector(
            subtractVector(elbow, shoulder));
        joints.push({
            index, engine: hinge, child: upper, parent: base,
            home, command: home,
            anchorA, anchorB,
            localAxisA: axisA,
            referenceA: localAxis(base.body, reference),
            referenceB: localAxis(upper.body, reference)
        });
        jointRecords.push(hinge);
    }
    const platform = bodyRecord('cylinder',
        { radius: 0.29, height: 0.08 }, mirrorPoint(pose.position), {
            name: 'moving-platform', material: materials.platform,
            mass: PLATFORM_MASS, friction: 0.5,
            group: GROUP_ROBOT, mask: 0
        });
    platform.body.lockRotations(true, true);
    bodies.push(platform);
    const rodJoints = [];
    for (let index = 0; index < 3; index++) {
        const elbow = mirrorPoint(pose.elbows[index]);
        const platformPoint = mirrorPoint(pose.platformAttachments[index]);
        const tangent = mirrorPoint(DeltaKinematics.tangent(index));
        for (const side of [-1, 1]) {
            const offset = {
                x: tangent.x * side * DeltaKinematics.geometry.rodOffset,
                y: 0,
                z: tangent.z * side * DeltaKinematics.geometry.rodOffset
            };
            const start = addVector(elbow, offset);
            const end = addVector(platformPoint, offset);
            const rod = cylinderBetween(start, end, 0.0225, {
                material: materials.arm, mass: ROD_MASS, friction: 0.5
            });
            bodies.push(rod);
            const upperJoint = addSpherical(
                rod.body, uppers[index].body, start,
                'rod-upper-' + index + '-' + side);
            const platformJoint = addSpherical(
                rod.body, platform.body, end,
                'rod-platform-' + index + '-' + side);
            rodJoints.push(upperJoint, platformJoint);
            jointRecords.push(upperJoint.joint, platformJoint.joint);
            rods.push({
                index, side, ...rod,
                start, end, length: distance(start, end),
                upperJoint, platformJoint
            });
        }
    }
    // The stem and the neck of the suction cup are drawn only. The lip, a ring
    // of small balls that a fruit seats in, is a part of the platform.
    const lip = FruitGrip.LIP;
    const attachments = [
        {
            entity: addMesh('cylinder', {
                radius: 0.015, height: TOOL_LENGTH - 0.06,
                material: materials.frame,
                position: point(0, -0.04 -
                    (TOOL_LENGTH - 0.06) / 2, 0)
            }),
            local: point(0, -0.04 -
                (TOOL_LENGTH - 0.06) / 2, 0)
        },
        {
            entity: addMesh('cylinder', {
                radius: 0.011, height: 0.02 - lip.tube,
                material: materials.cup,
                position: point(0, -TOOL_LENGTH + (0.02 + lip.tube) / 2, 0)
            }),
            local: point(0, -TOOL_LENGTH + (0.02 + lip.tube) / 2, 0)
        },
        {
            entity: addMesh('cylinder', {
                radius: lip.radius + lip.tube, height: 2 * lip.tube,
                material: materials.cup,
                position: point(0, -TOOL_LENGTH + lip.tube, 0)
            }),
            local: point(0, -TOOL_LENGTH + lip.tube, 0)
        }
    ];
    addLipColliders(platform.body, -TOOL_LENGTH);
    for (const ball of FruitGrip.lipBalls) {
        const local = point(ball.x, ball.y - TOOL_LENGTH, ball.z);
        const wire = addMesh('sphere', {
            radius: lip.tube, material: materials.shape, position: local
        });
        setVisible(wire, shapesVisible);
        overlays.push(wire);
        attachments.push({ entity: wire, local });
    }
    robot = {
        base, platform, joints, rods, bodies, jointRecords,
        rodJoints, attachments,
        collisionBodies: bodies
    };
}

// The balls of the lip as colliders without mass. `bottom` is the height of the
// lowest point of the lip in the body.
function addLipColliders(body, bottom) {
    for (const ball of FruitGrip.lipBalls) {
        world.createCollider(RAPIER.ColliderDesc.ball(FruitGrip.LIP.tube)
            .setTranslation(ball.x, ball.y + bottom, ball.z)
            .setDensity(0)
            .setFriction(CUP_FRICTION)
            .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Min)
            .setRestitution(0)
            .setCollisionGroups(packGroups(GROUP_ROBOT, GROUP_CORE)), body);
    }
}

function createBelt() {
    const center = point(
        BELT.start + BELT.length / 2,
        BELT.top - BELT.thickness / 2,
        0);
    const body = bodyRecord('box',
        point(BELT.length, BELT.thickness, BELT.width), center, {
            name: 'belt', material: materials.belt,
            bodyType: 'kinematic', friction: 0.6,
            group: GROUP_WORLD, mask: GROUP_OBJECT
        });
    const marks = [];
    const count = Math.ceil(BELT.length / MARK_PITCH) + 1;
    for (let index = 0; index < count; index++) {
        marks.push(decorationBox(
            point(0.015, 0.003, BELT.width * 0.96),
            point(BELT.start, BELT.top + 0.003, 0),
            materials.frame));
    }
    return { ...body, marks, speed: 0, travel: 0 };
}

function createCell() {
    belt = createBelt();
    for (const side of [-1, 1]) {
        fixture(point(BELT.length, 0.10, 0.02),
            point(BELT.start + BELT.length / 2,
                BELT.top + 0.01,
                side * (BELT.width / 2 + 0.012)),
            0.05, materials.frame);
    }
    bins = Sorting.KINDS.map(function (kind) {
        const center = LAYOUT.bins[kind.key];
        const look = materials.bins[kind.key];
        const height = BIN.rim - BIN.floor;
        fixture(point(BIN.width, 0.02, BIN.depth),
            point(center.x, BIN.floor - 0.01, center.z),
            0.6, look);
        for (const [dx, dz, width, depth] of [
            [-BIN.width / 2, 0, 0.012, BIN.depth],
            [BIN.width / 2, 0, 0.012, BIN.depth],
            [0, -BIN.depth / 2, BIN.width, 0.012],
            [0, BIN.depth / 2, BIN.width, 0.012]
        ]) {
            fixture(point(width, height, depth),
                point(center.x + dx, BIN.floor + height / 2,
                    center.z + dz), 0.3, look);
        }
        decorationBox(point(0.06, BIN.floor - 0.02, 0.06),
            point(center.x, (BIN.floor - 0.02) / 2, center.z),
            materials.frame);
        return { kind: kind.key, x: center.x, z: center.z, fruits: [] };
    });
    for (const x of [
        BELT.start + 0.15, BELT.start + BELT.length / 3,
        BELT.start + 2 * BELT.length / 3, BELT_END - 0.15
    ]) {
        for (const side of [-1, 1]) {
            decorationBox(
                point(0.06, BELT.top - BELT.thickness, 0.06),
                point(x, (BELT.top - BELT.thickness) / 2,
                    side * (BELT.width / 2 - 0.02)),
                materials.frame);
        }
    }
    const postHeight = DeltaKinematics.geometry.baseHeight + 0.04;
    for (const [x, z] of [
        [-0.9, -0.9], [-0.9, 0.9], [0.9, -0.9], [0.9, 0.9]
    ]) {
        decorationBox(point(0.08, postHeight, 0.08),
            point(x, postHeight / 2, z), materials.frame);
    }
    for (const z of [-0.9, 0.9]) {
        decorationBox(point(1.88, 0.08, 0.08),
            point(0, postHeight, z), materials.frame);
    }
    for (const x of [-0.9, 0.9]) {
        decorationBox(point(0.08, 0.08, 1.88),
            point(x, postHeight, 0), materials.frame);
    }
    for (const side of [-1, 1]) {
        decorationBox(point(0.04, 0.50, 0.04),
            point(CAMERA_X, BELT.top + 0.25,
                side * (BELT.width / 2 + 0.06)),
            materials.camera);
    }
    decorationBox(point(0.04, 0.04, BELT.width + 0.16),
        point(CAMERA_X, BELT.top + 0.50, 0), materials.camera);
    decorationBox(point(0.10, 0.08, 0.10),
        point(CAMERA_X, BELT.top + 0.45, 0), materials.camera);
    decorationBox(point(0.008, 0.008, BELT.width),
        point(CAMERA_X, BELT.top + 0.004, 0), materials.camera);
    decorationBox(point(
        LAYOUT.windowEnd - LAYOUT.windowStart, 0.012, 0.024),
        point((LAYOUT.windowStart + LAYOUT.windowEnd) / 2,
            BELT.top + 0.066, -(BELT.width / 2 + 0.012)),
        materials.window);
    const crateX = BELT_END + 0.24;
    decorationBox(point(0.5, 0.03, 0.6),
        point(crateX, 0.515, 0), materials.frame);
    for (const [dx, dz, width, depth] of [
        [-0.25, 0, 0.03, 0.6], [0.25, 0, 0.03, 0.6],
        [0, -0.3, 0.5, 0.03], [0, 0.3, 0.5, 0.03]
    ]) {
        decorationBox(point(width, 0.3, depth),
            point(crateX + dx, 0.65, dz), materials.frame);
    }
    ring = addMesh('cylinder', {
        radius: 0.065, height: 0.006,
        position: point(0, 0, 0), material: materials.ring
    });
    setVisible(ring, false);
}

function createWorld() {
    world = new RAPIER.World({ x: 0, y: GRAVITY, z: 0 });
    world.timestep = TIME_STEP;
    world.integrationParameters.numSolverIterations = 24;
    world.integrationParameters.numInternalPgsIterations = 3;
    const floor = world.createRigidBody(
        RAPIER.RigidBodyDesc.fixed().setTranslation(0, -0.05, 0));
    world.createCollider(
        RAPIER.ColliderDesc.cuboid(7, 0.05, 6)
            .setFriction(0.8)
            .setCollisionGroups(packGroups(GROUP_WORLD, GROUP_OBJECT)),
        floor);
    entities = [];
    overlays = [];
    createCell();
    createDeltaRobot();
    const settings = Sorting.SCENARIOS.find(function (entry) {
        return entry.key === scenario;
    });
    controller = new Sorting.Controller(
        LAYOUT, DeltaKinematics.homePosition);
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
    refreshEntities(app, staticEntities.concat(entities));
}

function getJointAngle(joint) {
    const direction = rotateVector(
        point(0, 1, 0), joint.child.body.rotation());
    const radial = mirrorPoint(DeltaKinematics.radial(joint.index));
    return Math.atan2(-direction.y,
        direction.x * radial.x + direction.z * radial.z) / DEG;
}

function constraintError() {
    let maximum = 0;
    for (const joint of robot.rodJoints) {
        maximum = Math.max(maximum,
            distance(
                worldAnchor(joint.bodyA, joint.anchorA),
                worldAnchor(joint.bodyB, joint.anchorB)));
    }
    return maximum;
}

// The ball with flat faces of a fruit, as a collider without mass.
function addFruitHull(body, radius) {
    const points = FruitGrip.shape.points.flat().map(function (value) {
        return value * radius;
    });
    return world.createCollider(
        RAPIER.ColliderDesc.convexHull(new Float32Array(points))
            .setDensity(0)
            .setFriction(1)
            .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Min)
            .setRestitution(0)
            .setCollisionGroups(packGroups(GROUP_OBJECT, GROUP_WORLD)), body);
}

// The edges of that ball, drawn 1 mm outside it like the other wireframes.
function addHullWireframe(radius) {
    const lines = [];
    for (const face of FruitGrip.shape.faces) {
        face.forEach(function (corner, index) {
            const next = face[(index + 1) % face.length];
            // Every edge belongs to two faces.
            if (corner < next) {
                for (const end of [corner, next]) {
                    lines.push(...FruitGrip.shape.points[end].map(
                        function (value) { return value * (radius + 0.001); }));
                }
            }
        });
    }
    const primitive = Rn.Primitive.createPrimitive(app.engine, {
        attributes: [new Float32Array(lines)],
        attributeSemantics: [Rn.VertexAttribute.Position.XYZ],
        primitiveMode: Rn.PrimitiveMode.Lines,
        material: materials.shape
    });
    const entity = Rn.MeshHelper.createShape(app.engine, primitive);
    entities.push(entity);
    setVisible(entity, shapesVisible);
    overlays.push(entity);
    return entity;
}

// Mass and moment of inertia of a solid sphere.
function setSphereMass(collider, mass, diameter) {
    const inertia = FruitGrip.inertia(mass, diameter);
    collider.setMassProperties(mass, point(0, 0, 0),
        point(inertia, inertia, inertia), { x: 0, y: 0, z: 0, w: 1 });
}

function feedFruit(x) {
    const spec = feed();
    const radius = spec.diameter / 2;
    const record = bodyRecord('sphere', { radius },
        point(x, BELT.top + radius + 0.0005, -spec.lateral), {
            name: 'fruit-' + nextFruitId,
            material: materials.fruit[spec.kind],
            bodyType: 'dynamic', mass: spec.mass,
            friction: 1, restitution: 0,
            group: GROUP_CORE, mask: GROUP_ROBOT | GROUP_CORE,
            linearDamping: 0.02, angularDamping: 0
        });
    setSphereMass(record.collider, spec.mass, spec.diameter);
    addFruitHull(record.body, radius);
    record.body.setLinvel({ x: belt.speed, y: 0, z: 0 }, true);
    fruits.push({
        id: nextFruitId++, kind: spec.kind,
        diameter: spec.diameter, mass: spec.mass,
        accept: Sorting.classify(spec.kind, spec.diameter).accept,
        ...record, hullOverlay: addHullWireframe(radius), seen: false, gripped: false, bin: null
    });
    stats.fed++;
    refreshEntities(app, staticEntities.concat(entities));
}

function removeFruit(fruit) {
    if (suction.fruit === fruit) suction.release();
    const removed = [fruit.entity, fruit.overlay, fruit.hullOverlay];
    world.removeRigidBody(fruit.body);
    // disposeEntities() empties the list that it gets.
    disposeEntities(app.engine, removed.slice());
    entities = entities.filter(function (entity) {
        return !removed.includes(entity);
    });
    overlays = overlays.filter(function (entity) {
        return !removed.includes(entity);
    });
    fruits.splice(fruits.indexOf(fruit), 1);
    refreshEntities(app, staticEntities.concat(entities));
}

function cupLip() {
    const position = robot.platform.body.translation();
    return point(position.x, position.y - TOOL_LENGTH, position.z);
}

// The vacuum pulls the fruit up against the lip, and the robot down with the
// same force along the same line. Only the contact with the lip holds the fruit.
// Returns whether a fruit has come off the cup.
function updateSuction(dt) {
    const lip = cupLip();
    const platform = robot.platform.body;
    // Rapier keeps the force and the torque of a body until they are taken off.
    platform.resetForces(true);
    platform.resetTorques(true);
    suction.fruit?.body.resetForces(true);
    const loose = fruits.filter(function (fruit) { return !fruit.bin; });
    const event = suction.update(dt, lip, vacuum, controller.vacuum, loose,
        function (fruit) { return fruit.body.translation(); });
    if (event === 'seated') {
        const centre = suction.fruit.body.translation();
        suction.fruit.gripped = true;
        stats.picks++;
        stats.graspErrors.push(Math.hypot(centre.x - lip.x, centre.z - lip.z));
    }
    if (suction.force > 0) {
        const centre = suction.fruit.body.translation();
        suction.fruit.body.addForce(point(0, suction.force, 0), true);
        platform.addForceAtPoint(point(0, -suction.force, 0), centre, true);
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
    if (demoTicks >= Math.round(
        DEMO_STAGES[demoStage].seconds / TIME_STEP)) {
        demoStage = (demoStage + 1) % DEMO_STAGES.length;
        demoTicks = 0;
        applyScenario(DEMO_STAGES[demoStage].scenario);
    }
    demoTicks++;
}

function control(dt) {
    if (autoDemo) updateDemo();
    belt.speed += clamp(
        beltSpeedTarget - belt.speed,
        -BELT_ACCELERATION * dt, BELT_ACCELERATION * dt);
    belt.travel += belt.speed * dt;
    belt.body.setLinvel({ x: belt.speed, y: 0, z: 0 }, true);
    sinceFeed += belt.speed * dt;
    if (sinceFeed >= pitch) {
        sinceFeed -= pitch;
        feedFruit(FEED_X);
    }

    const lost = updateSuction(dt);
    const event = controller.update(dt, belt, suction.holding, lost);
    if (event === 'failed') stats.failed++;
    else if (event === 'dropped') stats.lost++;
    else if (event === 'released') {
        stats.releases.push(physicsTicks * TIME_STEP);
    }

    const result = DeltaKinematics.inverse(
        controller.position, previousAngles);
    commandReachable = result.reachable &&
        result.positionError < 0.025;
    if (commandReachable) previousAngles = result.angles.slice();
    for (const joint of robot.joints) {
        const target = previousAngles[joint.index];
        const feedForward = (target - joint.command) * DEG / dt;
        joint.command = target;
        const error = (target - getJointAngle(joint)) * DEG;
        joint.engine.configureMotor(
            (-JOINT_FRAME_OFFSET - target) * DEG,
            -clamp(feedForward + JOINT_GAIN * error,
                -JOINT_MAX_SPEED, JOINT_MAX_SPEED),
            JOINT_POSITION_GAIN, JOINT_RATE_GAIN);
        joint.engine.setMotorMaxForce(JOINT_TORQUE);
    }
}

function restoreBeltBody() {
    belt.body.setTranslation(belt.anchor, true);
}

function measure() {
    physicsTicks++;
    for (const fruit of fruits.slice()) {
        if (suction.seated && suction.fruit === fruit) continue;
        if (fruit.bin) continue;
        const position = mirrorPoint(fruit.body.translation());
        if (!fruit.seen && position.x >= CAMERA_X) {
            fruit.seen = true;
            controller.detect(
                fruit.id, fruit.kind, fruit.diameter, position.z,
                belt.travel - (position.x - CAMERA_X));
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
            if (!fruit.accept && !fruit.gripped) stats.rejected++;
            else if (fruit.gripped) stats.dropped++;
            else stats.missed++;
            removeFruit(fruit);
        }
    }
    if (physicsTicks % CHART_TICKS === 0) {
        const platform = robot.platform.body.linvel();
        charts.push({
            time: physicsTicks * TIME_STEP,
            speed: [belt.speed, controller.velocity.x, platform.x],
            force: [
                null, null, null,
                suction.seated ? FruitGrip.needed(
                    suction.fruit.mass, suction.fruit.diameter,
                    controller.acceleration, -GRAVITY) : 0,
                suction.force
            ]
        });
    }
}

function syncVisuals() {
    for (const record of robot.bodies) {
        setEntityPose(record.entity, record.body);
        if (record.overlay) setEntityPose(record.overlay, record.body);
    }
    for (const attachment of robot.attachments) {
        attachment.entity.position = Rn.Vector3.fromCopy3(
            robot.platform.body.translation().x + attachment.local.x,
            robot.platform.body.translation().y + attachment.local.y,
            robot.platform.body.translation().z + attachment.local.z);
        attachment.entity.rotation =
            Rn.Quaternion.fromCopy4(0, 0, 0, 1);
    }
    for (const fruit of fruits) {
        setEntityPose(fruit.entity, fruit.body);
        setEntityPose(fruit.overlay, fruit.body);
        setEntityPose(fruit.hullOverlay, fruit.body);
    }
    for (let index = 0; index < belt.marks.length; index++) {
        const offset = (index * MARK_PITCH + belt.travel) % BELT.length;
        belt.marks[index].position = Rn.Vector3.fromCopy3(
            BELT.start + offset, BELT.top + 0.003, 0);
    }
}

function updateReadouts() {
    if (!Number.isFinite(robot.platform.body.translation().x)) {
        reportError(new Error('Non-finite physics state. Reload to restart.'));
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
    text('demo-stage', autoDemo
        ? DEMO_STAGES[demoStage].label : 'Manual');
    text('robot-state', phases[controller.phase] +
        (controller.target
            ? ' (' + Sorting.kind(controller.target.kind)
                .name.toLowerCase() + ')' : ''));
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
            controller.acceleration, -GRAVITY).toFixed(1) + ' N'
        : 'no fruit');
    for (const kind of Sorting.KINDS) {
        const count = stats.byKind[kind.key];
        text('bin-' + kind.key, count.correct + ' / ' + count.wrong);
    }
    text('rejected', String(stats.rejected));
    text('missed', String(stats.missed));
    text('failed', String(stats.failed));
    text('dropped', String(stats.lost));
    text('time', now.toFixed(2) + ' s' +
        (paused ? ' (paused)' : ''));
    const target = controller.target;
    const showRing = Boolean(target) && !suction.seated &&
        document.getElementById('ring').checked;
    setVisible(ring, showRing);
    if (showRing) {
        ring.position = Rn.Vector3.fromCopy3(
            controller.predict(target, belt.travel),
            BELT.top + 0.007,
            -target.lateral);
    }
    if (autoDemo) syncSliders();
    charts.draw();
}

function syncSliders() {
    const set = function (id, value, label) {
        document.getElementById(id).value = value;
        document.getElementById(id + '-value').textContent = label;
    };
    document.getElementById('scenario').value = scenario;
    set('belt', beltSpeedTarget,
        beltSpeedTarget.toFixed(2) + ' m/s');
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
    document.getElementById('pause').textContent =
        paused ? 'Resume' : 'Pause';
}

function stepPhysics(dt) {
    if (paused) return;
    control(dt);
    world.step();
    restoreBeltBody();
    measure();
}

function stepOnce() {
    if (!paused) setPaused(true);
    control(TIME_STEP);
    world.step();
    restoreBeltBody();
    measure();
    syncVisuals();
    updateReadouts();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const overlay of overlays) setVisible(overlay, visible);
    setVisible(floorOverlay, visible);
    document.getElementById('shapes').checked = visible;
}

function disposeWorld() {
    app.renderPass.clearEntities();
    disposeEntities(app.engine, entities);
    entities = [];
    world?.free();
    world = null;
}

function resetSimulation() {
    disposeWorld();
    physicsTicks = 0;
    paused = false;
    autoDemo = false;
    scenario = DEFAULTS.scenario;
    pitch = DEFAULTS.pitch;
    shapesVisible = true;
    demoStage = 0;
    demoTicks = 0;
    charts.clear();
    loop?.reset();
    stage.resetCamera();
    createWorld();
    world.gravity = { x: 0, y: GRAVITY, z: 0 };
    document.getElementById('gravity').checked = true;
    document.getElementById('ring').checked = true;
    document.getElementById('pause').textContent = 'Pause';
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
        document.getElementById(id).addEventListener(
            'input', function (event) {
                sliders[id](event.target.value);
                syncSliders();
            });
    }
    document.getElementById('tracking').addEventListener(
        'change', function (event) {
            controller.tracking = event.target.checked;
        });
    document.getElementById('gravity').addEventListener(
        'change', function (event) {
            world.gravity = {
                x: 0, y: event.target.checked ? GRAVITY : 0, z: 0
            };
        });
    document.getElementById('demo').addEventListener(
        'change', function (event) { setDemo(event.target.checked); });
    document.getElementById('shapes').addEventListener(
        'change', function (event) {
            setPhysicsShapes(event.target.checked);
        });
    document.getElementById('pause').addEventListener(
        'click', function () { setPaused(!paused); });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener(
        'click', resetSimulation);
    world.gravity = { x: 0, y: GRAVITY, z: 0 };
    document.getElementById('ring').checked = true;
    setDemo(true);
    setPhysicsShapes(true);
}

function counts() {
    return {
        bodies: world.bodies.len(),
        colliders: world.colliders.len(),
        joints: world.impulseJoints.len(),
        renderEntities: staticEntities.length + entities.length,
        fruits: fruits.length,
        overlays: overlays.length
    };
}

window.sample = {
    TIME_STEP, GRAVITY, LAYOUT, BELT_END, BELT_SPEED_MIN,
    BELT, BELT_ACCELERATION,
    GROUP_WORLD, GROUP_ROBOT, GROUP_OBJECT, GROUP_CORE,
    DEFAULTS, DEMO_STAGES,
    CHART_SECONDS, CHART_TICKS,
    RHODONITE_VERSION, RAPIER_VERSION, RAPIER_URL,
    DeltaKinematics,
    get app() { return app; },
    get stage() { return stage; },
    get world() { return world; },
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
    get pitch() { return pitch; },
    get vacuum() { return vacuum; },
    get belt() { return belt; },
    get charts() { return charts; },
    get renderer() { return app.renderer; },
    bodyVelocity(record) { return record.body.linvel(); },
    bodyPosition(record) { return record.body.translation(); },
    constraintError,
    getJointAngle,
    packGroups,
    addLipColliders,
    addFruitHull,
    setSphereMass,
    removeFruit,
    restoreBeltBody,
    setDemo,
    setPhysicsShapes,
    resetSimulation,
    updateReadouts,
    counts,
    advanceFrame(milliseconds) {
        const wasRunning = loop.running;
        loop.start();
        loop.advance(milliseconds / 1000);
        if (!wasRunning) loop.stop();
        syncVisuals();
        updateReadouts();
    },
    advanceFixed(seconds, inspect) {
        for (let index = 0;
            index < Math.round(seconds / TIME_STEP); index++) {
            stepPhysics(TIME_STEP);
            if (inspect) inspect(index);
        }
        syncVisuals();
        updateReadouts();
    },
    stopLoop() {
        manualMode = true;
        loop.stop();
    },
    startLoop() {
        manualMode = false;
        loop.start();
    }
};

async function init() {
    await loadRapier();
    const renderer = new URLSearchParams(location.search).get('renderer') ||
        'auto';
    app = await createApp(canvas, renderer);
    stage = createStage(app, canvas, {
        alpha: -Math.PI / 2 - 0.2, beta: 1.02, radius: 6, target: [-0.1, 1.2, 0],
        horizontalFov: 0.8, farthest: 14
    });
    createMaterials();
    createStaticScene();
    charts = TimeCharts.create(document.getElementById('charts'), {
        seconds: CHART_SECONDS,
        series: [
            { label: 'Belt', name: 'Belt speed', color: '#666666' },
            { label: 'Cmd', name: 'Command X speed', color: '#257de0' },
            { label: 'Tool', name: 'Platform X speed', color: '#7c3aed' },
            { label: 'Need', name: 'Suction needed (statics)', color: '#e23b3b' },
            { label: 'Cup', name: 'Suction force', color: '#1f7a4d' }
        ],
        charts: [
            {
                key: 'speed', title: 'Belt and robot speed', unit: 'm/s',
                scales: [0.1, 0.2, 0.5, 1, 2], series: [0, 1, 2]
            },
            {
                key: 'force', title: 'Suction force', unit: 'N',
                scales: [1, 2, 5, 10, 20], series: [3, 4]
            }
        ]
    });
    createWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    setupControls();
    app.engine.startRenderLoop(function (time) {
        if (!lastFrameTime) lastFrameTime = time;
        const delta = Math.min((time - lastFrameTime) / 1000, 0.1);
        lastFrameTime = time;
        if (!manualMode) loop.advance(delta);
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
