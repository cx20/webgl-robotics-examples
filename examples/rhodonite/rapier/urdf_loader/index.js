import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    DEG, GRAVITY, RHODONITE_VERSION, RAPIER_VERSION, RAPIER_URL, FixedStepLoop,
    addVector, createApp, createMaterial, createMesh, createStage, disposeEntities,
    loadRapier, normalizeVector, quaternionFromAxis, quaternionInverse,
    quaternionMultiply, refreshEntities, render, rotateVector, subtractVector
} from '../rhodonite-rapier-common.js?v=20261223a';

const TIME_STEP = 1 / 240;
const JOINT_GAIN = 12;
// A mimic joint takes over the commanded speed of the joint that it follows,
// corrected by the measured speed over this time (s).
const MIMIC_SLIP_SECONDS = 0.1;
const FOLLOW_RATE = 4;
const FOLLOW_ACCELERATION = 9;
const SPIN_ACCELERATION = 4;
const MOTOR_DAMPING = 180;
const SLIDER_STIFFNESS = 6000;
// The motor of a brake holds the speed 0 with this damping (N m s/rad or
// N s/m) up to its torque limit.
const BRAKE_DAMPING = 1e5;
const DEMO_BLEND_SECONDS = 4;
const DEFAULT_FRICTION = 0.8;
const FLOOR_CLEARANCE = 0.002;
const GROUP_WORLD = 1;
const GROUP_ROBOT = 2;
const HIGHLIGHT_LIMIT = 300000;
const INK_TOUCH = 0.0015;
const INK_LIFT = 0.0025;
// The ink is a row of spheres, one for each INK_STEP of the pen: at 2 mm,
// spheres of 3 mm radius make a line without gaps. "hello" is 1.62 m of line
// and takes about 740 spheres. When all INK_MAX_POINTS spheres are on the
// paper the oldest one moves to the pen, so the pen never runs out of ink.
const INK_STEP = 0.002;
const INK_RADIUS = 0.003;
const INK_MAX_POINTS = 1200;
const WRITING = {
    height: 0.20, speed: 0.12, acceleration: 0.5,
    travelSpeed: 0.3, lift: 0.025, press: 0,
    penSeconds: 0.3, corner: 40 * DEG, approach: 2.5,
    elbow: -1, yaw: -Math.PI / 2,
    parkOffset: [-0.19, 0.27], parkLift: 0.06
};
const WRITING_HOLD_SECONDS = 2.5;
const MODEL_VERSION = '20261223a';
const MODELS = [
    {
        key: 'arm', name: '6-axis arm', file: '../../../../assets/models/urdf/arm_6dof.urdf', seconds: 20,
        stage: '6-axis arm: six revolute joints and explicit fixed tool joints',
        demo: {
            shoulder_pan: { wave: [0, 50 * DEG, 10] },
            shoulder_lift: { wave: [-15 * DEG, 20 * DEG, 8] },
            elbow: { wave: [40 * DEG, 25 * DEG, 7] },
            wrist_yaw: { wave: [0, 40 * DEG, 5.5] },
            wrist_pitch: { wave: [20 * DEG, 25 * DEG, 4.5] },
            wrist_roll: { wave: [0, 35 * DEG, 4] }
        }
    },
    {
        key: 'scara', name: 'SCARA arm with a pen', file: '../../../../assets/models/urdf/scara.urdf',
        seconds: 0, stage: 'SCARA arm: writes “hello” with a prismatic pen stroke',
        demo: { write: 'hello' }
    },
    {
        key: 'cart', name: 'Cart', file: '../../../../assets/models/urdf/cart.urdf', seconds: 18,
        stage: 'Cart: a free root link and continuous wheel joints',
        demo: {
            left_wheel_joint: { steps: [[0, 2.61], [9, 5.17]] },
            right_wheel_joint: { steps: [[0, 5.17], [9, 2.61]] }
        }
    },
    // `view` replaces the camera of the stage: target in the URDF frame,
    // shortest distance, half the width that the view has to show, and the
    // angles of the camera around the vertical axis and from the vertical.
    // One joint is commanded; the others follow it through <mimic>.
    { key: 'gripper', name: 'Gripper with mimic joints', file: '../../../../assets/models/urdf/gripper.urdf', seconds: 12,
        stage: 'Gripper: one joint is driven, and four joints follow it through <mimic>',
        demo: { left_knuckle: { wave: [0.33, 0.5, 4] } },
        view: { target: [-0.02, 0, 0.57], radius: 0.86, across: 0.30, alpha: 0.5, beta: 1.2 } },
    // No joint has a motor: the pendulums swing from their start position.
    { key: 'pendulums', name: 'Pendulums with joint damping and friction', file: '../../../../assets/models/urdf/pendulums.urdf', seconds: 14,
        stage: 'Pendulums: <dynamics> gives one joint nothing, one damping and one friction',
        demo: {},
        view: { target: [0, 0, 0.48], radius: 1.55, across: 0.98, alpha: 0.12, beta: 1.4 } }
];
const DEFAULT_MODEL = 'arm';
const JOINT_COLORS = {
    revolute: '#257de0',
    continuous: '#00b894',
    prismatic: '#f47230',
    fixed: '#7c63b6'
};
const DEFAULT_COLOR = [0.56, 0.64, 0.72, 1];
const canvas = document.getElementById('c');
const materialCache = {};
const staticEntities = [];
let app;
let stage;
let world;
let robot = null;
let floor;
let floorOverlay;
let source = { key: DEFAULT_MODEL, text: '' };
let customText = null;
let fixRoot = false;
let physicsTicks = 0;
let autoDemo = false;
let paused = false;
let shapesVisible = true;
let demoIndex = 0;
let demoTicks = 0;
let loop;
let manualMode = false;
let lastFrameTime = 0;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent =
        'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    document.getElementById('source-controls').disabled = true;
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

function normalizeQuaternion(q) {
    const length = Math.hypot(q.x, q.y, q.z, q.w) || 1;
    return { x: q.x / length, y: q.y / length,
        z: q.z / length, w: q.w / length };
}

function scenePoint(value) {
    return { x: value[0], y: value[2], z: -value[1] };
}

// The URDF frame is right-handed, Z-up. Rhodonite/Rapier use a Y-up scene.
// Applying the coordinate swap to the quaternion axis also changes its sense.
function sceneRotation(value) {
    return normalizeQuaternion({
        x: value[0], y: value[2], z: -value[1], w: value[3]
    });
}

function sceneTransform(transform) {
    return {
        position: scenePoint(transform.position),
        rotation: sceneRotation(transform.rotation)
    };
}

function composePose(a, b) {
    return {
        position: addVector(a.position, rotateVector(b.position, a.rotation)),
        rotation: normalizeQuaternion(
            quaternionMultiply(a.rotation, b.rotation))
    };
}

function inversePose(pose) {
    const rotation = quaternionInverse(pose.rotation);
    return {
        position: rotateVector(
            { x: -pose.position.x, y: -pose.position.y,
                z: -pose.position.z }, rotation),
        rotation
    };
}

function relativePose(parent, child) {
    const inverse = inversePose(parent);
    return composePose(inverse, child);
}

function quaternionAlign(from, to) {
    const a = normalizeVector(from);
    const b = normalizeVector(to);
    const axis = {
        x: a.y * b.z - a.z * b.y,
        y: a.z * b.x - a.x * b.z,
        z: a.x * b.y - a.y * b.x
    };
    const length = Math.hypot(axis.x, axis.y, axis.z);
    if (length < 1e-8) {
        return quaternionFromAxis(
            Math.abs(a.y) < 0.9 ? point(0, 1, 0) : point(1, 0, 0),
            a.x * b.x + a.y * b.y + a.z * b.z < 0 ? 180 : 0);
    }
    return quaternionFromAxis(
        { x: axis.x / length, y: axis.y / length, z: axis.z / length },
        Math.acos(clamp(a.x * b.x + a.y * b.y + a.z * b.z,
            -1, 1)) / DEG);
}

function quaternionDot(a, b) {
    return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
}

function rgbaMaterial(color, opacityOverride) {
    const rgba = color || DEFAULT_COLOR;
    const key = rgba.map(String).join(',') +
        ':' + (opacityOverride === undefined ? '' : opacityOverride);
    if (!materialCache[key]) {
        const alpha = opacityOverride === undefined ? rgba[3] : opacityOverride;
        const hex = '#' + rgba.slice(0, 3).map(function (value) {
            return Math.round(clamp(value, 0, 1) * 255)
                .toString(16).padStart(2, '0');
        }).join('');
        materialCache[key] = createMaterial(app.engine, hex, { opacity: alpha });
    }
    return materialCache[key];
}

function materialForHex(hex, options) {
    const key = hex + ':' + JSON.stringify(options || {});
    if (!materialCache[key]) {
        materialCache[key] = createMaterial(app.engine, hex, options);
    }
    return materialCache[key];
}

function createStaticScene() {
    staticEntities.push(createMesh(app.engine, {
        type: 'box', size: point(12, 0.1, 12),
        position: point(0, -0.05, 0),
        material: materialForHex('#e2e8f0', { shadow: true })
    }));
    // The floor is a physics shape too. It stays when a robot is loaded.
    floorOverlay = createMesh(app.engine, {
        type: 'box', size: point(12, 0.1, 12),
        position: point(0, -0.05, 0),
        material: materialForHex('#ff2bd6', { wireframe: true })
    });
    staticEntities.push(floorOverlay);
    const gridMaterial = materialForHex('#bac7d8', { lighting: false });
    for (let index = -6; index <= 6; index++) {
        staticEntities.push(
            createMesh(app.engine, {
                type: 'box', size: point(0.008, 0.004, 12),
                position: point(index, 0.002, 0), material: gridMaterial
            }),
            createMesh(app.engine, {
                type: 'box', size: point(12, 0.004, 0.008),
                position: point(0, 0.002, index), material: gridMaterial
            }));
    }
}

function packGroups(group, mask) {
    return ((group & 0xffff) << 16) | (mask & 0xffff);
}

function createPrimitive(geometry) {
    if (geometry.type === 'box') {
        return RAPIER.ColliderDesc.cuboid(
            geometry.size[0] * 0.5,
            geometry.size[2] * 0.5,
            geometry.size[1] * 0.5);
    }
    if (geometry.type === 'cylinder') {
        return RAPIER.ColliderDesc.cylinder(
            geometry.length * 0.5, geometry.radius);
    }
    return RAPIER.ColliderDesc.ball(geometry.radius);
}

function createShapeMesh(geometry, material) {
    if (geometry.type === 'box') {
        return createMesh(app.engine, {
            type: 'box',
            size: point(geometry.size[0], geometry.size[2], geometry.size[1]),
            material
        });
    }
    if (geometry.type === 'cylinder') {
        return createMesh(app.engine, {
            type: 'cylinder',
            radius: geometry.radius,
            height: geometry.length,
            material
        });
    }
    return createMesh(app.engine, {
        type: 'sphere', radius: geometry.radius, material
    });
}

function localTransform(bodyRecord, worldTransformValue) {
    return relativePose(bodyRecord.initialPose, worldTransformValue);
}

function poseAtBody(bodyRecord, local, body) {
    const position = body ? body.translation() : bodyRecord.body.translation();
    const rotation = body ? body.rotation() : bodyRecord.body.rotation();
    return {
        position: addVector(position, rotateVector(local.position, rotation)),
        rotation: normalizeQuaternion(
            quaternionMultiply(rotation, local.rotation))
    };
}

function setPose(entity, pose) {
    entity.position = Rn.Vector3.fromCopy3(
        pose.position.x, pose.position.y, pose.position.z);
    entity.rotation = Rn.Quaternion.fromCopy4(
        pose.rotation.x, pose.rotation.y, pose.rotation.z, pose.rotation.w);
}

function buildWorldBody(bodyModel, poses, base) {
    const linkPose = sceneTransform(poses[bodyModel.name]);
    const linkWorld = composePose(sceneTransform(base), linkPose);
    const principal = bodyModel.fixed
        ? { moments: [0, 0, 0], rotation: [0, 0, 0, 1] }
        : UrdfBodies.principalAxes(bodyModel.inertia);
    const principalRotation = sceneRotation(principal.rotation);
    const center = scenePoint(bodyModel.centerOfMass);
    const initialPose = {
        position: addVector(linkWorld.position,
            rotateVector(center, linkWorld.rotation)),
        rotation: linkWorld.rotation
    };
    const description = bodyModel.fixed
        ? RAPIER.RigidBodyDesc.fixed()
        : RAPIER.RigidBodyDesc.dynamic();
    description
        .setTranslation(
            initialPose.position.x, initialPose.position.y, initialPose.position.z)
        .setRotation(initialPose.rotation)
        .setLinearDamping(0)
        .setAngularDamping(0)
        .setCanSleep(false);
    const body = world.createRigidBody(description);
    body.setAdditionalSolverIterations(8);
    const shapes = [];
    const shapePositions = [];
    const shapeRotations = [];
    const overlays = [];
    const record = {
        model: bodyModel,
        body,
        initialPose,
        visuals: [],
        overlays,
        linkLocal: relativePose(initialPose, linkWorld),
        principalInertia: principal.moments.slice()
    };
    for (const [index, visual] of bodyModel.visuals.entries()) {
        const shapePose = composePose(
            sceneTransform(poses[bodyModel.name]),
            sceneTransform(visual.transform));
        const worldShape = composePose(sceneTransform(base), shapePose);
        const local = localTransform(record, worldShape);
        const entity = createShapeMesh(
            visual.geometry, rgbaMaterial(visual.color));
        record.visuals.push({
            entity, local, name: 'urdf-visual-' +
                visual.link + '-' + index
        });
    }
    const frictions = [];
    for (const collision of bodyModel.collisions) {
        const shapePose = composePose(
            sceneTransform(poses[bodyModel.name]),
            sceneTransform(collision.transform));
        const worldShape = composePose(sceneTransform(base), shapePose);
        const local = localTransform(record, worldShape);
        const primitive = createPrimitive(collision.geometry);
        shapes.push(primitive.shape);
        shapePositions.push(local.position);
        shapeRotations.push(local.rotation);
        frictions.push(collision.friction === null
            ? DEFAULT_FRICTION : collision.friction);
        const overlay = createShapeMesh(
            collision.geometry,
            materialForHex('#ff2bd6', { wireframe: true }));
        record.overlays.push({ entity: overlay, local,
            name: 'urdf-collision-' + record.overlays.length });
    }
    if (!shapes.length) {
        const primitive = RAPIER.ColliderDesc.ball(0.001);
        shapes.push(primitive.shape);
        shapePositions.push(point(0, 0, 0));
        shapeRotations.push({ x: 0, y: 0, z: 0, w: 1 });
        frictions.push(DEFAULT_FRICTION);
    }
    const compound = RAPIER.ColliderDesc.compound(
        shapes, shapePositions, shapeRotations);
    compound
        .setRestitution(0)
        .setFriction(frictions.reduce(function (sum, value) {
            return sum + value;
        }, 0) / frictions.length)
        .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Min)
        .setCollisionGroups(packGroups(GROUP_ROBOT, GROUP_WORLD));
    if (bodyModel.fixed) {
        compound.setDensity(0);
    } else {
        compound.setMassProperties(
            bodyModel.mass, point(0, 0, 0),
            point(principal.moments[0], principal.moments[1],
                principal.moments[2]),
            principalRotation);
    }
    record.collider = world.createCollider(compound, body);
    record.compound = shapes.length > 1;
    record.visualEntities = record.visuals
        .map(function (visual) { return visual.entity; })
        .concat(record.overlays.map(function (overlay) {
            return overlay.entity;
        }));
    return record;
}

function createMarker(bodyRecord, pivotWorld, directionWorld, name, material,
    length) {
    const entity = createMesh(app.engine, {
        type: 'cylinder', radius: 0.006, height: length, material
    });
    const pose = relativePose(bodyRecord.initialPose, {
        position: pivotWorld,
        rotation: quaternionAlign(point(0, 1, 0), directionWorld)
    });
    return {
        entity, body: bodyRecord, local: pose, name
    };
}

function createFrame(bodyRecord, linkWorld, size, name) {
    const axes = [
        { direction: point(1, 0, 0), color: '#e23b3b' },
        { direction: point(0, 1, 0), color: '#29a65b' },
        { direction: point(0, 0, 1), color: '#3276d2' }
    ];
    return axes.map(function (axis, index) {
        const direction = rotateVector(axis.direction, linkWorld.rotation);
        const pivot = addVector(
            linkWorld.position,
            rotateVector({ x: axis.direction.x * size * 0.5,
                y: axis.direction.y * size * 0.5,
                z: axis.direction.z * size * 0.5 }, linkWorld.rotation));
        return createMarker(
            bodyRecord, pivot, direction, name + '-' + index,
            materialForHex(axis.color), size);
    });
}

function referenceVector(axis) {
    const candidate = Math.abs(axis.y) < 0.8
        ? point(0, 1, 0) : point(1, 0, 0);
    const projection = subtractVector(candidate,
        { x: axis.x * (
            axis.x * candidate.x + axis.y * candidate.y + axis.z * candidate.z),
        y: axis.y * (
            axis.x * candidate.x + axis.y * candidate.y + axis.z * candidate.z),
        z: axis.z * (
            axis.x * candidate.x + axis.y * candidate.y + axis.z * candidate.z) });
    return normalizeVector(projection);
}

function localVector(body, worldVector) {
    return rotateVector(worldVector, quaternionInverse(body.rotation()));
}

function localPointAt(body, worldPoint) {
    return rotateVector(subtractVector(
        worldPoint, body.translation()), quaternionInverse(body.rotation()));
}

function makeImpulseJoint(entry, bodies, poses, base, model, rest) {
    const spec = entry.joint;
    const parent = bodies[entry.parentBody];
    const child = bodies[entry.childBody];
    // entry.frame is given in the body of the parent, whose frame is that of
    // its first link.
    const parentWorld = composePose(
        sceneTransform(base), sceneTransform(poses[parent.model.name]));
    const jointWorld = composePose(
        parentWorld, sceneTransform(entry.frame));
    const axisWorld = rotateVector(
        scenePoint(spec.axis), jointWorld.rotation);
    const anchor1 = localPointAt(parent.body, jointWorld.position);
    const anchor2 = localPointAt(child.body, jointWorld.position);
    let data;
    let impulse;
    if (spec.type === 'fixed') {
        data = RAPIER.JointData.fixed(
            anchor1,
            normalizeQuaternion(quaternionMultiply(
                quaternionInverse(parent.body.rotation()), jointWorld.rotation)),
            anchor2,
            normalizeQuaternion(quaternionMultiply(
                quaternionInverse(child.body.rotation()), jointWorld.rotation)));
        impulse = world.createImpulseJoint(data, parent.body, child.body, true);
    } else if (spec.type === 'prismatic') {
        const axisA = localVector(parent.body, axisWorld);
        const axisB = localVector(child.body, axisWorld);
        data = RAPIER.JointData.prismatic(
            anchor1, anchor2, axisA);
        impulse = world.createImpulseJoint(data, parent.body, child.body, true);
        impulse.setLocalFrame1(
            anchor1, quaternionAlign(point(1, 0, 0), axisA));
        impulse.setLocalFrame2(
            anchor2, quaternionAlign(point(1, 0, 0), axisB));
        impulse.setLimits(spec.limit.lower - rest, spec.limit.upper - rest);
    } else {
        data = RAPIER.JointData.revoluteWithAxes(
            anchor1, anchor2,
            localVector(parent.body, axisWorld),
            localVector(child.body, axisWorld));
        impulse = world.createImpulseJoint(data, parent.body, child.body, true);
        if (spec.type !== 'continuous') {
            impulse.setLimits(spec.limit.lower - rest, spec.limit.upper - rest);
        }
    }
    impulse.setContactsEnabled(false);
    // Damping and friction act beside the motor of the joint, so they are the
    // motor of a second joint in the same place. It holds the speed 0 with the
    // torque that UrdfDynamics calculates.
    const resistance = UrdfDynamics.create(model.model, entry);
    let brake = null;
    if (resistance) {
        brake = world.createImpulseJoint(data, parent.body, child.body, true);
        if (spec.type === 'prismatic') {
            const align = function (body) {
                return quaternionAlign(point(1, 0, 0), localVector(body, axisWorld));
            };
            brake.setLocalFrame1(anchor1, align(parent.body));
            brake.setLocalFrame2(anchor2, align(child.body));
        }
        brake.setContactsEnabled(false);
        brake.configureMotorModel(RAPIER.MotorModel.ForceBased);
        brake.configureMotorVelocity(0, BRAKE_DAMPING);
        brake.setMotorMaxForce(resistance.friction);
    }
    if (spec.type !== 'fixed') {
        impulse.configureMotorModel(RAPIER.MotorModel.ForceBased);
        impulse.setMotorMaxForce(spec.limit ? spec.limit.effort : 0);
    }
    const reference = referenceVector(axisWorld);
    const reach = clamp(
        UrdfKinematics.length(UrdfKinematics.subtract(
            model.bounds.max, model.bounds.min)) * 0.07, 0.05, 0.35);
    const marker = createMarker(
        parent, jointWorld.position, axisWorld,
        'urdf-joint-axis-' + spec.name,
        materialForHex(JOINT_COLORS[spec.type]), reach * 2);
    const localReferenceA = localVector(parent.body, reference);
    const localReferenceB = localVector(child.body, reference);
    return {
        name: spec.name,
        type: spec.type,
        spec,
        engine: impulse,
        brake,
        resistance,
        // The joint that this one follows; set in createRobot. A joint without
        // a motor cannot follow.
        source: null,
        parent,
        child,
        anchorA: anchor1,
        anchorB: anchor2,
        localAxisA: localVector(parent.body, axisWorld),
        localReferenceA,
        localReferenceB,
        marker,
        lower: spec.limit ? spec.limit.lower : 0,
        upper: spec.limit ? spec.limit.upper : 0,
        effort: spec.limit ? spec.limit.effort : 0,
        speed: spec.limit ? spec.limit.velocity : 0,
        rest,
        position: rest,
        velocity: 0,
        shownSpeed: 0,
        slip: 0,
        target: spec.type === 'continuous' ? 0 : rest,
        targetRate: 0,
        command: rest,
        commandRate: 0,
        passive: spec.type !== 'fixed' &&
            !(spec.limit && spec.limit.effort > 0 && spec.limit.velocity > 0),
        commanded: !spec.mimic && Boolean(spec.limit &&
            spec.limit.effort > 0 && spec.limit.velocity > 0)
    };
}

function createInk(description, model, bodies) {
    const penLink = description.linkByName.pen_tip;
    const paperLink = description.linkByName.paper;
    const sheet = paperLink && paperLink.visuals.find(function (visual) {
        return visual.geometry.type === 'box';
    });
    if (!penLink || !sheet) return null;
    const penPlaced = model.linkBody.pen_tip;
    const paperPlaced = model.linkBody.paper;
    const paperBody = bodies[paperPlaced.body];
    const penBody = bodies[penPlaced.body];
    const topPoseUrdf = UrdfKinematics.compose(
        UrdfKinematics.compose(paperPlaced.transform,
            UrdfKinematics.fromOrigin(sheet.origin)),
        { position: [0, 0, sheet.geometry.size[2] / 2 + 0.0004],
            rotation: [0, 0, 0, 1] });
    const penLinkLocal = composePose(
        penBody.linkLocal, sceneTransform(penPlaced.transform));
    const topLocal = composePose(
        paperBody.linkLocal, sceneTransform(topPoseUrdf));
    return {
        pen: { record: penBody, local: penLinkLocal },
        paper: paperBody,
        paperTop: topLocal,
        down: false,
        height: Infinity,
        last: null,
        points: [],
        pointEntities: [],
        next: 0,
        strokes: 0,
        lastRefresh: 0
    };
}

function createRobot(description) {
    const model = UrdfBodies.build(description, { fixedBase: fixRoot });
    const rest = UrdfKinematics.restPositions(description);
    const poses = UrdfKinematics.forward(description, rest);
    const bounds = UrdfBodies.bounds(model, poses, false) ||
        { min: [-0.2, -0.2, 0], max: [0.2, 0.2, 0.4] };
    const contact = UrdfBodies.bounds(model, poses, true);
    const fixed = model.bodies[0].fixed;
    const lift = fixed || !contact ? 0 : FLOOR_CLEARANCE - contact.min[2];
    const base = {
        position: [0, 0, lift],
        rotation: [0, 0, 0, 1]
    };
    const bodies = model.bodies.map(function (body) {
        return buildWorldBody(body, poses, base);
    });
    const allJoints = model.joints.map(function (entry) {
        return makeImpulseJoint(entry, bodies, poses, base, {
            bounds, model
        }, rest[entry.name] ?? 0);
    });
    for (const joint of allJoints) {
        if (joint.spec.mimic && !joint.passive) {
            joint.source = allJoints.find(function (entry) { return entry.name === joint.spec.mimic.joint; });
        }
    }
    const movable = allJoints.filter(function (joint) {
        return joint.type !== 'fixed';
    });
    const frames = [];
    const size = UrdfKinematics.length(
        UrdfKinematics.subtract(bounds.max, bounds.min));
    const frameSize = clamp(size * 0.07, 0.05, 0.3);
    const links = description.links.map(function (link) {
        const placed = model.linkBody[link.name];
        const body = bodies[placed.body];
        const linkWorld = composePose(
            sceneTransform(base), sceneTransform(poses[link.name]));
        const markers = createFrame(
            body, linkWorld, frameSize, 'urdf-frame-' + link.name);
        frames.push(...markers);
        return {
            name: link.name, record: body,
            local: relativePose(body.initialPose, linkWorld)
        };
    });
    const visualEntities = [];
    for (const body of bodies) visualEntities.push(...body.visualEntities);
    for (const joint of allJoints) visualEntities.push(joint.marker.entity);
    for (const frame of frames) visualEntities.push(frame.entity);
    const result = {
        description, model, bodies, joints: movable, allJoints,
        links, frames, visualEntities, fixed, bounds, base, lift,
        error: { position: 0, orientation: 0 }, ink: null, program: null
    };
    result.ink = createInk(description, model, bodies);
    return result;
}

function createPhysicsWorld() {
    world = new RAPIER.World({ x: 0, y: GRAVITY, z: 0 });
    world.timestep = TIME_STEP;
    world.integrationParameters.numSolverIterations = 20;
    // The motor and the resistance of a joint work against each other, and the
    // solver needs these rounds to find the balance.
    world.integrationParameters.numInternalPgsIterations = 8;
    floor = world.createRigidBody(
        RAPIER.RigidBodyDesc.fixed().setTranslation(0, -0.05, 0));
    world.createCollider(
        RAPIER.ColliderDesc.cuboid(6, 0.05, 6)
            .setFriction(DEFAULT_FRICTION)
            .setCollisionGroups(packGroups(GROUP_WORLD, GROUP_ROBOT)),
        floor);
}

function disposeRobot() {
    if (!robot) return;
    app.renderPass.clearEntities();
    disposeEntities(app.engine, robot.visualEntities);
    world?.free();
    robot = null;
}

function syncEntityRecord(bodyRecord, record) {
    const pose = poseAtBody(bodyRecord, record.local);
    setPose(record.entity, pose);
}

function syncVisuals() {
    if (!robot) return;
    for (const body of robot.bodies) {
        for (const visual of body.visuals) syncEntityRecord(body, visual);
        for (const overlay of body.overlays) syncEntityRecord(body, overlay);
    }
    for (const joint of robot.allJoints) {
        const direction = rotateVector(
            joint.localAxisA, joint.parent.body.rotation());
        const anchor = addVector(
            joint.parent.body.translation(),
            rotateVector(joint.anchorA, joint.parent.body.rotation()));
        const pose = {
            position: anchor,
            rotation: quaternionAlign(point(0, 1, 0), direction)
        };
        setPose(joint.marker.entity, pose);
    }
    for (const frame of robot.frames) {
        setPose(frame.entity, poseAtBody(frame.body, frame.local));
    }
}

function jointPosition(joint) {
    if (joint.type === 'prismatic') {
        const a = addVector(joint.parent.body.translation(), rotateVector(
            joint.anchorA, joint.parent.body.rotation()));
        const b = addVector(joint.child.body.translation(), rotateVector(
            joint.anchorB, joint.child.body.rotation()));
        const axis = rotateVector(
            joint.localAxisA, joint.parent.body.rotation());
        const delta = subtractVector(b, a);
        return joint.rest + delta.x * axis.x +
            delta.y * axis.y + delta.z * axis.z;
    }
    const a = rotateVector(
        joint.localReferenceA, joint.parent.body.rotation());
    const b = rotateVector(
        joint.localReferenceB, joint.child.body.rotation());
    const axis = normalizeVector(rotateVector(
        joint.localAxisA, joint.parent.body.rotation()));
    const cross = {
        x: a.y * b.z - a.z * b.y,
        y: a.z * b.x - a.x * b.z,
        z: a.x * b.y - a.y * b.x
    };
    let angle = Math.atan2(
        cross.x * axis.x + cross.y * axis.y + cross.z * axis.z,
        a.x * b.x + a.y * b.y + a.z * b.z);
    if (joint.type === 'continuous') {
        angle = Math.atan2(Math.sin(angle), Math.cos(angle));
    }
    return joint.rest + angle;
}

function measure(dt) {
    physicsTicks++;
    if (!robot) return;
    for (const joint of robot.joints) {
        let value = jointPosition(joint);
        if (joint.type !== 'prismatic') {
            const delta = value - joint.position;
            value = joint.position +
                Math.atan2(Math.sin(delta), Math.cos(delta));
        }
        joint.velocity = (value - joint.position) / dt;
        joint.position = value;
        joint.shownSpeed += (joint.velocity - joint.shownSpeed) *
            Math.min(1, dt / 0.1);
        // How much faster or slower than its command the joint moves, smoothed.
        joint.slip += (joint.velocity - joint.commandRate - joint.slip) * Math.min(1, dt / MIMIC_SLIP_SECONDS);
    }
    updateInk(dt);
}

function followTarget(joint, dt) {
    const acceleration = clamp(
        FOLLOW_RATE * FOLLOW_RATE * (joint.target - joint.command) +
        2 * FOLLOW_RATE * (joint.targetRate - joint.commandRate),
        -FOLLOW_ACCELERATION * joint.speed,
        FOLLOW_ACCELERATION * joint.speed);
    joint.commandRate = clamp(
        joint.commandRate + acceleration * dt,
        -joint.speed, joint.speed);
    joint.command = clamp(
        joint.command + joint.commandRate * dt,
        joint.lower, joint.upper);
}

// Command of a mimic joint: it follows the measured position of its source,
// not the command of the source. So it also follows a source that a load
// holds back, or one that has no motor. The speed is the commanded speed of
// the source, corrected by its measured speed (see measure).
function followSource(joint) {
    const source = joint.source;
    const mimic = joint.spec.mimic;
    const rate = source.passive ? source.velocity : source.commandRate + source.slip;
    joint.command = UrdfKinematics.mimicPosition(joint.spec, source.position);
    // At a limit of its own range the joint stands.
    joint.commandRate = joint.command === mimic.multiplier * source.position + mimic.offset ? mimic.multiplier * rate : 0;
    joint.target = joint.command;
}

function updateMotors(dt) {
    if (!robot) return;
    for (const joint of robot.joints) {
        if (joint.brake) {
            joint.brake.setMotorMaxForce(
                UrdfDynamics.limit(joint.resistance, joint.velocity, dt));
        }
        if (joint.passive) {
            joint.engine.setMotorMaxForce(0);
            continue;
        }
        if (joint.source) {
            followSource(joint);
            if (joint.type === 'prismatic') {
                // As a driven slider: a motor for the speed alone sinks by
                // 1 mm under the weight of the rack.
                joint.engine.configureMotor(joint.command - joint.rest,
                    clamp(joint.commandRate, -joint.speed, joint.speed),
                    SLIDER_STIFFNESS, MOTOR_DAMPING);
            } else {
                joint.engine.configureMotorVelocity(clamp(joint.commandRate +
                    JOINT_GAIN * (joint.command - joint.position),
                -joint.speed, joint.speed), MOTOR_DAMPING);
            }
        } else if (joint.type === 'continuous') {
            joint.target = clamp(joint.target, -joint.speed, joint.speed);
            const change = SPIN_ACCELERATION * joint.speed * dt;
            joint.commandRate += clamp(
                joint.target - joint.commandRate, -change, change);
            joint.engine.configureMotorVelocity(
                joint.commandRate, MOTOR_DAMPING);
        } else {
            joint.target = clamp(joint.target, joint.lower, joint.upper);
            if (autoDemo) {
                joint.command = joint.target;
                joint.commandRate = joint.targetRate;
            } else {
                followTarget(joint, dt);
            }
            const velocity = clamp(joint.commandRate, -joint.speed, joint.speed);
            const stiffness = joint.type === 'prismatic' ? SLIDER_STIFFNESS : 1600;
            const motorSign = 1;
            joint.engine.configureMotor(
                motorSign * (joint.command - joint.rest),
                motorSign * velocity,
                stiffness, MOTOR_DAMPING);
        }
        joint.engine.setMotorMaxForce(joint.effort);
    }
}

function demoValue(motion, time, rest) {
    if (motion.wave) {
        const rate = 2 * Math.PI / motion.wave[2];
        const offset = motion.wave[0] +
            motion.wave[1] * Math.sin(rate * time) - rest;
        const x = clamp(time / DEMO_BLEND_SECONDS, 0, 1);
        const blend = x * x * x * (x * (6 * x - 15) + 10);
        const blendRate = 30 * x * x *
            (x - 1) * (x - 1) / DEMO_BLEND_SECONDS;
        return {
            value: rest + offset * blend,
            rate: motion.wave[1] * rate * Math.cos(rate * time) *
                blend + offset * blendRate
        };
    }
    let value = motion.steps[0][1];
    for (const step of motion.steps) {
        if (time >= step[0]) value = step[1];
    }
    return { value, rate: 0 };
}

function updateDemo() {
    if (demoTicks * TIME_STEP >= MODELS[demoIndex].seconds) {
        demoIndex = (demoIndex + 1) % MODELS.length;
        demoTicks = 0;
        showModel(MODELS[demoIndex].key);
    }
    const motions = MODELS[demoIndex].demo;
    const time = demoTicks * TIME_STEP;
    if (motions.write) {
        robot.program = robot.program ||
            ScaraWriting.program(robot.description, motions.write, WRITING);
        const now = robot.program.joints(time);
        const next = robot.program.joints(time + TIME_STEP);
        for (const joint of robot.joints) {
            joint.target = now[joint.name] ?? joint.target;
            if (now[joint.name] !== undefined) {
                joint.targetRate =
                    ((next[joint.name] ?? now[joint.name]) -
                        now[joint.name]) / TIME_STEP;
            }
        }
    } else {
        for (const joint of robot.joints) {
            if (motions[joint.name]) {
                const value = demoValue(
                    motions[joint.name], time, joint.rest);
                joint.target = value.value;
                joint.targetRate = value.rate;
            }
        }
    }
    demoTicks++;
}

function control(dt) {
    if (!robot) return;
    if (autoDemo) updateDemo();
    updateMotors(dt);
}

function updateInk(dt) {
    const ink = robot?.ink;
    if (!ink) return;
    const pen = poseAtBody(ink.pen.record, ink.pen.local);
    const top = poseAtBody(ink.paper, ink.paperTop);
    const inverse = quaternionInverse(top.rotation);
    const local = rotateVector(
        subtractVector(pen.position, top.position), inverse);
    ink.height = local.y;
    const touching = Math.abs(local.x) <= 0.5 &&
        Math.abs(local.z) <= 0.5 &&
        local.y > -0.025 && local.y <=
            (ink.down ? INK_LIFT : INK_TOUCH);
    if (touching) {
        if (!ink.down) {
            ink.strokes++;
            ink.last = null;
        }
        if (!ink.last || Math.hypot(
            local.x - ink.last.x, local.z - ink.last.z) >= INK_STEP) {
            const position = addVector(pen.position, point(0, 0.0004, 0));
            if (ink.pointEntities.length < INK_MAX_POINTS) {
                const entity = createMesh(app.engine, {
                    type: 'sphere', radius: INK_RADIUS,
                    widthSegments: 12, heightSegments: 8,
                    material: materialForHex('#1d3f8f'),
                    position: position
                });
                ink.pointEntities.push(entity);
                robot.visualEntities.push(entity);
            } else {
                ink.pointEntities[ink.next].position = Rn.Vector3.fromCopy3(
                    position.x, position.y, position.z);
            }
            ink.points[ink.next] = [pen.position.x, pen.position.z];
            ink.next = (ink.next + 1) % INK_MAX_POINTS;
            ink.last = local;
        }
    } else {
        ink.last = null;
    }
    ink.down = touching;
    ink.lastRefresh += dt;
    if (ink.lastRefresh >= 1 / 30 && ink.pointEntities.length) {
        refreshEntities(app, staticEntities.concat(robot.visualEntities));
        ink.lastRefresh = 0;
    }
}

function kinematicsError() {
    if (!robot) return { position: 0, orientation: 0 };
    const positions = {};
    for (const joint of robot.joints) positions[joint.name] = joint.position;
    const poses = UrdfKinematics.forward(robot.description, positions);
    const root = robot.links.find(function (link) {
        return link.name === robot.description.root;
    });
    const rootActual = poseAtBody(root.record, root.local);
    const error = { position: 0, orientation: 0 };
    for (const link of robot.links) {
        const expected = composePose(
            rootActual, sceneTransform(poses[link.name]));
        const actual = poseAtBody(link.record, link.local);
        error.position = Math.max(
            error.position, distance(expected.position, actual.position));
        error.orientation = Math.max(error.orientation,
            2 * Math.acos(clamp(
                Math.abs(quaternionDot(expected.rotation, actual.rotation)),
                0, 1)));
    }
    robot.error = error;
    return error;
}

function formatPosition(joint, value) {
    return joint.type === 'prismatic'
        ? value.toFixed(3) + ' m'
        : (value / DEG).toFixed(1) + ' deg';
}

function formatSpeed(joint, value) {
    return joint.type === 'prismatic'
        ? value.toFixed(2) + ' m/s'
        : (value / DEG).toFixed(0) + ' deg/s';
}

function formatNumber(value) {
    return String(Number(value.toFixed(4)));
}

function formatDegrees(radians) {
    return String(Number((radians / DEG).toFixed(1)));
}

function sliderStep(range) {
    const size = Math.pow(10, Math.floor(Math.log10(range)));
    return Number((size / 100).toPrecision(2));
}

function updateReadouts() {
    if (!robot) return;
    robot.joints.forEach(function (joint, index) {
        const target = document.getElementById('joint-' + index + '-target');
        if (target && autoDemo) {
            target.value = joint.target /
                (joint.type === 'prismatic' ? 1 : DEG);
        }
        document.getElementById('joint-' + index + '-current').textContent =
            joint.type === 'continuous' && !joint.source
                ? formatSpeed(joint, joint.shownSpeed)
                : formatPosition(joint, joint.position);
        const goal = document.getElementById('joint-' + index + '-goal');
        if (goal) goal.textContent = formatPosition(joint, joint.command);
        const output = document.getElementById(
            'joint-' + index + '-target-value');
        if (output) {
            output.textContent = joint.type === 'continuous'
                ? formatSpeed(joint, joint.target)
                : formatPosition(joint, joint.target);
        }
    });
    const error = kinematicsError();
    document.getElementById('position-error').textContent =
        (error.position * 1000).toFixed(2) + ' mm';
    document.getElementById('orientation-error').textContent =
        (error.orientation / DEG).toFixed(2) + ' deg';
    document.getElementById('time').textContent =
        (physicsTicks * TIME_STEP).toFixed(2) + ' s' +
        (paused ? ' (paused)' : '');
    document.getElementById('demo-stage').textContent = autoDemo
        ? MODELS[demoIndex].stage : 'Manual';
}

function describeJoint(joint) {
    const parts = ['axis ' + joint.spec.axis.map(formatNumber).join(' ')];
    if (joint.type === 'continuous') {
        parts.push('no range');
    } else if (joint.type === 'prismatic') {
        parts.push(formatNumber(joint.lower) + ' to ' +
            formatNumber(joint.upper) + ' m');
    } else {
        parts.push(formatDegrees(joint.lower) + ' to ' +
            formatDegrees(joint.upper) + ' deg');
    }
    if (joint.passive) {
        parts.push('no motor');
    } else {
        parts.push(formatNumber(joint.effort) +
            (joint.type === 'prismatic' ? ' N' : ' N m'));
        parts.push(joint.type === 'prismatic'
            ? formatNumber(joint.speed) + ' m/s'
            : formatDegrees(joint.speed) + ' deg/s');
    }
    // These two keep the units of the URDF.
    const dynamics = joint.spec.dynamics;
    if (dynamics.damping > 0) {
        parts.push('damping ' + formatNumber(dynamics.damping) +
            (joint.type === 'prismatic' ? ' N s/m' : ' N m s/rad'));
    }
    if (dynamics.friction > 0) {
        parts.push('friction ' + formatNumber(dynamics.friction) +
            (joint.type === 'prismatic' ? ' N' : ' N m'));
    }
    return parts.join(' \u00b7 ');
}

// The rule of a mimic joint, with the numbers of the URDF: the offset is in
// rad or m, and so is the multiplier for each rad or m of the other joint.
function describeMimic(joint) {
    const mimic = joint.spec.mimic;
    return 'Follows ' + mimic.joint + ' \u00d7 ' + formatNumber(mimic.multiplier) + (mimic.offset === 0 ? ''
        : (mimic.offset < 0 ? ' \u2212 ' : ' + ') + formatNumber(Math.abs(mimic.offset)) +
            (joint.type === 'prismatic' ? ' m' : ' rad'));
}

function node(tag, properties, children) {
    const result = Object.assign(document.createElement(tag), properties || {});
    for (const child of children || []) result.append(child);
    return result;
}

function buildPanel() {
    const container = document.getElementById('joints');
    container.textContent = '';
    robot.joints.forEach(function (joint, index) {
        const id = 'joint-' + index;
        const continuous = joint.type === 'continuous' && !joint.source;
        const swatch = node('i');
        swatch.style.background = JOINT_COLORS[joint.type];
        const section = node('section', { className: 'joint' }, [
            node('h3', {}, [swatch, joint.name,
                node('small', { textContent: joint.type })])
        ]);
        if (joint.source) {
            section.append(
                node('p', { id: id + '-mimic', className: 'spec', textContent: describeMimic(joint) }),
                node('div', { className: 'metric' },
                    [node('span', { textContent: 'Target' }), node('output', { id: id + '-goal' })]));
        } else if (joint.commanded) {
            const scale = joint.type === 'prismatic' ? 1 : DEG;
            const minimum = (continuous ? -joint.speed : joint.lower) / scale;
            const maximum = (continuous ? joint.speed : joint.upper) / scale;
            const step = sliderStep(maximum - minimum);
            const slider = node('input', {
                id: id + '-target', type: 'range',
                min: Number((Math.floor(minimum / step + 1e-3) * step)
                    .toPrecision(12)),
                max: Number((Math.ceil(maximum / step - 1e-3) * step)
                    .toPrecision(12)),
                step, value: joint.target / scale
            });
            slider.addEventListener('input', function () {
                joint.target = clamp(
                    Number(slider.value), minimum, maximum) * scale;
                joint.targetRate = 0;
            });
            section.append(
                node('label', { htmlFor: id + '-target' }, [
                    continuous ? 'Target speed ' : 'Target ',
                    node('output', { id: id + '-target-value' })
                ]),
                slider);
        }
        section.append(
            node('div', { className: 'metric' }, [
                node('span', { textContent: continuous
                    ? 'Current speed' : 'Current' }),
                node('output', { id: id + '-current' })
            ]),
            node('p', { className: 'spec',
                textContent: describeJoint(joint) }));
        container.append(section);
    });
    const counts = {};
    for (const joint of robot.description.joints) {
        counts[joint.type] = (counts[joint.type] || 0) + 1;
    }
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    text('robot-name', robot.description.name);
    text('link-count', robot.description.links.length + ' links, ' +
        robot.bodies.length + ' rigid bodies');
    text('joint-count', ['revolute', 'continuous', 'prismatic', 'fixed']
        .filter(function (type) { return counts[type]; })
        .map(function (type) { return counts[type] + ' ' + type; })
        .join(', ') || 'none');
    text('total-mass', robot.model.totalMass.toFixed(2) + ' kg');
    text('root-state', robot.description.root +
        (robot.fixed ? ': fixed to the world' : ': free, on the floor'));
    const rows = document.getElementById('links');
    rows.textContent = '';
    for (const link of robot.description.links) {
        const bodyIndex = robot.model.linkBody[link.name].body;
        rows.append(node('tr', {}, [
            node('td', { textContent: link.name }),
            node('td', { textContent: link.inertial
                ? formatNumber(link.inertial.mass) : '–' }),
            node('td', { textContent: String(bodyIndex + 1) +
                (robot.bodies[bodyIndex].model.fixed ? ' (fixed)' : '') })
        ]));
    }
    text('link-summary', 'Links (' + robot.description.links.length + ')');
    const fix = document.getElementById('fix-root');
    fix.checked = robot.fixed;
    fix.disabled = autoDemo || robot.description.root === 'world' ||
        robot.model.bodies[0].mass === 0;
}

function showMessages(result, loaded) {
    const list = document.getElementById('messages');
    list.textContent = '';
    const add = function (kind, label, entry) {
        const content = [
            node('strong', { textContent: label }),
            ' ' + (entry.line ? 'Line ' + entry.line + ': ' : '') +
            entry.message
        ];
        const item = node('li', { className: kind });
        if (entry.line) {
            const button = node('button', { type: 'button',
                title: 'Show line ' + entry.line }, content);
            button.addEventListener('click', function () {
                selectLine(entry.line);
            });
            item.append(button);
        } else {
            item.append(node('span', {}, content));
        }
        list.append(item);
    };
    for (const entry of result.errors) add('error', 'Error', entry);
    for (const entry of result.warnings) add('warning', 'Warning', entry);
    if (loaded && !result.warnings.length) {
        add('ok', 'Loaded', { message: 'No errors or warnings.' });
    }
}

function selectLine(line) {
    const editor = document.getElementById('urdf');
    const lines = editor.value.split('\n');
    const start = lines.slice(0, line - 1).join('\n').length +
        (line > 1 ? 1 : 0);
    editor.focus();
    editor.setSelectionRange(
        start, start + (lines[line - 1] || '').length);
    const lineHeight = parseFloat(getComputedStyle(editor).lineHeight) || 17;
    editor.scrollTop = Math.max(0, (line - 4) * lineHeight);
    scrollEditor();
}

function setSourceStatus(text) {
    document.getElementById('source-status').textContent = text;
}

function selectModel(key) {
    const select = document.getElementById('model');
    if (key === 'custom' &&
        !select.querySelector('option[value="custom"]')) {
        select.add(new Option('Custom (edited or opened)', 'custom'));
    }
    select.value = key;
}

function paintEditor() {
    const editor = document.getElementById('urdf');
    const plain = editor.value.length > HIGHLIGHT_LIMIT;
    document.getElementById('editor').classList.toggle('plain', plain);
    document.querySelector('#urdf-colors code').innerHTML = plain
        ? '' : XmlHighlight.html(editor.value);
    scrollEditor();
}

function scrollEditor() {
    const editor = document.getElementById('urdf');
    document.querySelector('#urdf-colors code').style.transform =
        'translate(' + -editor.scrollLeft + 'px, ' +
        -editor.scrollTop + 'px)';
}

function showSource(key, text) {
    selectModel(key);
    document.getElementById('urdf').value = text;
    paintEditor();
}

// Points the camera at the robot: the view of a built-in model, if it has
// one, and the view of the stage otherwise.
function frameCamera() {
    const view = MODELS.find(function (model) { return model.key === source.key; })?.view;
    if (!view) {
        stage.resetCamera();
        return;
    }
    const camera = stage.camera.getCamera();
    const horizontal = Math.tan(camera.fovy * DEG / 2) * camera.aspect;
    const radius = Math.max(view.radius, view.across / horizontal);
    // The stage takes the target in the left-handed frame of Babylon.js.
    stage.resetCamera({ alpha: view.alpha, beta: view.beta, radius, nearest: radius * 0.4,
        target: UrdfKinematics.leftHandedYUp.point(view.target) });
}

function loadSource(key, text, reframe) {
    const result = UrdfParser.parse(text);
    if (!result.robot) {
        showMessages(result, false);
        setSourceStatus('Not loaded: ' + result.errors.length +
            (result.errors.length === 1 ? ' error' : ' errors') +
            (robot ? '. The scene still shows "' +
                robot.description.name + '".' : '.'));
        return false;
    }
    disposeRobot();
    createPhysicsWorld();
    source = { key, text };
    robot = createRobot(result.robot);
    buildPanel();
    refreshEntities(app, staticEntities.concat(robot.visualEntities));
    syncVisuals();
    setPhysicsShapes(shapesVisible);
    setFrames(document.getElementById('frames').checked);
    setAxes(document.getElementById('axes').checked);
    showMessages(result, true);
    setSourceStatus('Loaded "' + result.robot.name + '"' +
        (result.warnings.length
            ? ' with ' + result.warnings.length + ' warning(s).' : '.'));
    setControlsForDemo();
    updateReadouts();
    if (reframe) frameCamera();
    return true;
}

function modelText(key) {
    const model = MODELS.find(function (entry) { return entry.key === key; });
    return model ? model.text : customText || '';
}

function showModel(key) {
    fixRoot = false;
    const text = modelText(key);
    showSource(key, text);
    return loadSource(key, text, true);
}

function setControlsForDemo() {
    document.getElementById('model').disabled = autoDemo;
    document.getElementById('open').disabled = autoDemo;
    document.getElementById('load').disabled = autoDemo;
    document.getElementById('urdf').readOnly = autoDemo;
    document.getElementById('editor').classList.toggle('locked', autoDemo);
    document.getElementById('demo-hint').hidden = !autoDemo;
    const anchored = robot.description.root === 'world' ||
        robot.model.bodies[0].mass === 0;
    document.getElementById('fix-root').disabled = autoDemo || anchored;
    robot.joints.forEach(function (_, index) {
        const slider = document.getElementById('joint-' + index + '-target');
        if (slider) slider.disabled = autoDemo;
    });
}

function setDemo(enabled) {
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    if (enabled) {
        demoIndex = 0;
        demoTicks = 0;
        showModel(MODELS[0].key);
    } else if (robot) {
        for (const joint of robot.joints) {
            joint.target = joint.type === 'continuous' ? 0 : joint.command;
            joint.targetRate = 0;
        }
    }
    setControlsForDemo();
}

function setPaused(value) {
    paused = value;
    document.getElementById('pause').textContent =
        paused ? 'Resume' : 'Pause';
}

function stepPhysics(dt) {
    if (paused || !robot) return;
    control(dt);
    world.step();
    measure(dt);
}

function stepOnce() {
    if (!paused) setPaused(true);
    control(TIME_STEP);
    world.step();
    measure(TIME_STEP);
    syncVisuals();
    updateReadouts();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const body of robot?.bodies || []) {
        for (const overlay of body.overlays) {
            overlay.entity.getSceneGraph().isVisible = visible;
        }
    }
    floorOverlay.getSceneGraph().isVisible = visible;
    document.getElementById('shapes').checked = visible;
}

function setFrames(visible) {
    for (const frame of robot?.frames || []) {
        frame.entity.getSceneGraph().isVisible = visible;
    }
    document.getElementById('frames').checked = visible;
}

function setAxes(visible) {
    for (const joint of robot?.allJoints || []) {
        joint.marker.entity.getSceneGraph().isVisible = visible;
    }
    document.getElementById('axes').checked = visible;
}

function resetSimulation() {
    disposeRobot();
    physicsTicks = 0;
    paused = false;
    demoIndex = 0;
    demoTicks = 0;
    loop?.reset();
    fixRoot = false;
    createPhysicsWorld();
    robot = createRobot(UrdfParser.parse(
        source.text || MODELS[0].text).robot);
    refreshEntities(app, staticEntities.concat(robot.visualEntities));
    buildPanel();
    shapesVisible = true;
    world.gravity = { x: 0, y: GRAVITY, z: 0 };
    document.getElementById('gravity').checked = true;
    document.getElementById('frames').checked = true;
    document.getElementById('axes').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    setPhysicsShapes(true);
    setFrames(true);
    setAxes(true);
    setDemo(true);
    frameCamera();
    updateReadouts();
}

function setupControls() {
    const select = document.getElementById('model');
    for (const model of MODELS) select.add(new Option(model.name, model.key));
    select.addEventListener('change', function () {
        showModel(select.value);
    });
    const editor = document.getElementById('urdf');
    editor.addEventListener('input', function () {
        customText = editor.value;
        selectModel('custom');
        paintEditor();
        setSourceStatus('Edited. Press Load to build this robot.');
    });
    editor.addEventListener('scroll', scrollEditor);
    document.getElementById('load').addEventListener('click', function () {
        if (select.value === 'custom') customText = editor.value;
        loadSource(select.value, editor.value);
    });
    const file = document.getElementById('file');
    document.getElementById('open').addEventListener('click', function () {
        file.click();
    });
    file.addEventListener('change', function () {
        if (!file.files.length) return;
        file.files[0].text().then(function (text) {
            customText = text;
            fixRoot = false;
            showSource('custom', text);
            loadSource('custom', text, true);
            file.value = '';
        }).catch(reportError);
    });
    document.getElementById('fix-root').addEventListener(
        'change', function (event) {
            fixRoot = event.target.checked;
            loadSource(source.key, source.text);
        });
    document.getElementById('gravity').addEventListener(
        'change', function (event) {
            world.gravity = {
                x: 0, y: event.target.checked ? GRAVITY : 0, z: 0
            };
        });
    document.getElementById('demo').addEventListener(
        'change', function (event) { setDemo(event.target.checked); });
    document.getElementById('frames').addEventListener(
        'change', function (event) { setFrames(event.target.checked); });
    document.getElementById('axes').addEventListener(
        'change', function (event) { setAxes(event.target.checked); });
    document.getElementById('shapes').addEventListener(
        'change', function (event) {
            setPhysicsShapes(event.target.checked);
        });
    document.getElementById('pause').addEventListener(
        'click', function () { setPaused(!paused); });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener(
        'click', resetSimulation);
    document.getElementById('shapes').checked = true;
    document.getElementById('frames').checked = true;
    document.getElementById('axes').checked = true;
    setDemo(true);
}

function counts() {
    return {
        bodies: world?.bodies.len() || 0,
        colliders: world?.colliders.len() || 0,
        joints: world?.impulseJoints.len() || 0,
        robotBodies: robot?.bodies.length || 0,
        fixedJoints: robot?.allJoints.filter(function (joint) {
            return joint.type === 'fixed';
        }).length || 0,
        renderEntities: staticEntities.length +
            (robot?.visualEntities.length || 0),
        inkPoints: robot?.ink?.pointEntities.length || 0
    };
}

async function loadModels() {
    await Promise.all(MODELS.map(async function (model) {
        const response = await fetch(model.file + '?v=' + MODEL_VERSION);
        if (!response.ok) {
            throw new Error('Could not load ' + model.file +
                ' (HTTP ' + response.status + ').');
        }
        model.text = (await response.text()).replace(/\r\n/g, '\n');
    }));
    for (const model of MODELS) {
        if (model.demo.write) {
            const program = ScaraWriting.program(
                UrdfParser.parse(model.text).robot,
                model.demo.write, WRITING);
            model.seconds = Math.ceil(
                program.duration + WRITING_HOLD_SECONDS);
        }
    }
}

window.sample = {
    TIME_STEP, GRAVITY, DEG, MODELS, WRITING, WRITING_HOLD_SECONDS,
    HIGHLIGHT_LIMIT, DEFAULT_MODEL, RHODONITE_VERSION, RAPIER_VERSION,
    RAPIER_URL, INK_TOUCH, INK_STEP, INK_RADIUS, INK_MAX_POINTS,
    get app() { return app; },
    get stage() { return stage; },
    get world() { return world; },
    get robot() { return robot; },
    get source() { return source; },
    get customText() { return customText; },
    set customText(value) { customText = value; },
    get fixRoot() { return fixRoot; },
    get autoDemo() { return autoDemo; },
    get paused() { return paused; },
    get shapesVisible() { return shapesVisible; },
    get demoIndex() { return demoIndex; },
    set demoIndex(value) { demoIndex = value; },
    get demoTicks() { return demoTicks; },
    set demoTicks(value) { demoTicks = value; },
    get physicsTicks() { return physicsTicks; },
    get renderer() { return app.renderer; },
    scenePoint,
    sceneRotation,
    kinematicsError,
    loadSource,
    showModel,
    scrollEditor,
    setDemo,
    setPhysicsShapes,
    resetSimulation,
    updateReadouts,
    counts,
    advanceFixed(seconds, inspect) {
        for (let index = 0;
            index < Math.round(seconds / TIME_STEP); index++) {
            stepPhysics(TIME_STEP);
            if (inspect) inspect(index);
        }
        syncVisuals();
        updateReadouts();
    },
    advanceFrame(milliseconds) {
        const wasRunning = loop.running;
        loop.start();
        loop.advance(milliseconds / 1000);
        if (!wasRunning) loop.stop();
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
    stage = createStage(app, canvas);
    createStaticScene();
    await loadModels();
    source = { key: DEFAULT_MODEL, text: MODELS[0].text };
    createPhysicsWorld();
    robot = createRobot(UrdfParser.parse(source.text).robot);
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    refreshEntities(app, staticEntities.concat(robot.visualEntities));
    setupControls();
    syncVisuals();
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
    document.getElementById('source-controls').disabled = false;
}

init().catch(reportError);
