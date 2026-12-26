import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    DEG, GRAVITY, RHODONITE_VERSION, RAPIER_VERSION, RAPIER_URL,
    FixedStepLoop, addVector, createApp, createMaterial, createMesh,
    createRigidBody, createStage, disposeEntities, loadRapier, localAxis,
    localPoint, mirrorAxis, mirrorPoint, mirrorRotation, normalizeVector,
    quaternionFromAxis, quaternionInverse, refreshEntities, render,
    rotateVector, setEntityPose
} from '../rhodonite-rapier-common.js?v=20261211a';
import * as QuadrupedKinematics from
    './quadruped_kinematics.js?v=20261201a';
import * as QuadrupedGait from './gait_controller.js?v=20261226a';
import { QuadrupedTask } from './task_state_machine.js?v=20261223a';

const TIME_STEP = 1 / 240;
const HIP_TORQUE_DEFAULT = 90;
const KNEE_TORQUE_DEFAULT = 70;
const HIP_TORQUE_LOW = 4;
const KNEE_TORQUE_LOW = 3;
const BODY_MASS = 6;
const UPPER_MASS = 0.6;
const LOWER_MASS = 0.4;
const FOOT_MASS = 0.2;
const FRICTION_DEFAULT = 1.5;
const FRICTION_LOW = 0.001;
const BODY_HEIGHT = 1.05;
const FOOT_RADIUS = 0.06;
const NORMAL_GAIT = { stride: 0.18, frequency: 0.50 };
const SLOW_GAIT = { stride: 0.12, frequency: 0.35 };
const STEP_HEIGHT_DEFAULT = 0.10;
const JOINT_GAIN = 2;
const JOINT_MAX_SPEED = 8;
// N m s/rad. The motors hold a speed and no position, as in the other three
// stacks. With a stiff position spring (5000 N m/rad) the steps after a push
// could drive the robot faster and faster until it fell.
const JOINT_DAMPING = 1000;
const CONTACT_HOLD_TICKS = 4;
const SLIP_SPEED_THRESHOLD = 0.03;
const GROUP_BODY = 1;
const GROUP_LEG = 2;
const GROUP_FOOT = 8;
const GROUP_GROUND = 16;
const IDENTITY = { x: 0, y: 0, z: 0, w: 1 };
const COLORS = ['#387ace', '#e89538', '#20a69a', '#d14f7f'];
const canvas = document.getElementById('c');

let app;
let stage;
let materials;
let world;
let robot;
let task;
let loop;
let manualMode = false;
let lastFrameTime = 0;
let scenario = 'normal';
let gait = 'stand';
const gaitGenerator = QuadrupedGait.create();
// Balance without a guide; see quadruped-balance.js.
const balance = QuadrupedBalance.create({
    geometry: QuadrupedKinematics.geometry,
    legs: QuadrupedKinematics.legs,
    masses: { upper: UPPER_MASS, lower: LOWER_MASS, foot: FOOT_MASS }
});
// Capture steps and recovery after a push; see quadruped-footsteps.js. The hips
// have no sideways axis, so the feet step forward and back only.
const footsteps = QuadrupedFootsteps.create({
    geometry: QuadrupedKinematics.geometry,
    legs: QuadrupedKinematics.legs,
    settings: { aside: false }
});
const pushes = QuadrupedPushes.create();
// Scenario "pushed" (N s): back during the crawl and forward during the trot.
// Without capture steps the robot falls at the first push.
const PLANNED_PUSHES = [
    { state: 'CRAWL', time: 5.2, x: 0, z: -20 },
    { state: 'TROT', time: 5.4, x: 0, z: 20 }
];
// 'control' (no guide), 'no-steps' (the same without capture steps), 'none' (no
// guide, no control) or 'guide'.
let balanceMode = document.getElementById('balance').value;
let stride = NORMAL_GAIT.stride;
let stepHeight = STEP_HEIGHT_DEFAULT;
let gaitFrequency = NORMAL_GAIT.frequency;
let slipDistance = 0;
let payloadMass = 0;
let autoDemo = true;
let physicsTicks = 0;
// Way (m) along +Z during recoveries. It is no part of the walk.
let pushedDistance = 0;
let lastForward = 0;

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

function point(x, y, z) { return { x, y, z }; }

function alignFromY(direction) {
    const normalized = normalizeVector(direction);
    const axis = { x: normalized.z, y: 0, z: -normalized.x };
    const length = Math.hypot(axis.x, axis.y, axis.z);
    if (length < 1e-6) {
        return quaternionFromAxis(point(1, 0, 0),
            normalized.y < 0 ? 180 : 0);
    }
    return quaternionFromAxis(point(
        axis.x / length, axis.y / length, axis.z / length),
    Math.acos(clamp(normalized.y, -1, 1)) / DEG);
}

function createMaterials() {
    materials = {
        terrain: createMaterial(app.engine, '#408582'),
        ground: createMaterial(app.engine, '#e2e8f0', { shadow: true }),
        body: createMaterial(app.engine, '#48576b'),
        frontLeft: createMaterial(app.engine, COLORS[0]),
        frontRight: createMaterial(app.engine, COLORS[1]),
        rearLeft: createMaterial(app.engine, COLORS[2]),
        rearRight: createMaterial(app.engine, COLORS[3]),
        foot: createMaterial(app.engine, '#f2c94c'),
        target: createMaterial(app.engine, '#8b5cf6'),
        capture: createMaterial(app.engine, '#facc15', { lighting: false }),
        shape: createMaterial(app.engine, '#ff2bd6', { wireframe: true }),
        grid: createMaterial(app.engine, '#bdc9d8', { lighting: false })
    };
}

function makeBody(options) {
    // The gait and body adapter use Babylon coordinates; the mesh and
    // Rapier body both use native coordinates, with forward along -Z.
    const native = { ...options, position: mirrorPoint(options.position),
        rotation: mirrorRotation(options.rotation) };
    const physical = createRigidBody(world, native);
    const mesh = createMesh(app.engine, native);
    const record = {
        ...physical,
        mesh,
        options,
        name: options.name,
        getPosition() { return mirrorPoint(this.body.translation()); },
        getRotation() { return mirrorRotation(this.body.rotation()); }
    };
    const adapter = {};
    Object.defineProperties(adapter, {
        mass: {
            get() { return record.mass; },
            set(value) {
                record.mass = Number(value);
                record.collider.setMass(record.mass);
            }
        },
        linearVelocity: { get() { return mirrorPoint(record.body.linvel()); } },
        angularVelocity: { get() { return mirrorAxis(record.body.angvel()); } }
    });
    record.rigidbody = adapter;
    return record;
}

function box(name, size, position, mass, material, extra = {}) {
    return makeBody({
        name, type: 'box', size, position,
        rotation: extra.rotation || IDENTITY,
        mass, material, friction: extra.friction ?? 0.5,
        linearDamping: extra.linearDamping,
        angularDamping: extra.angularDamping,
        group: extra.group, mask: extra.mask
    });
}

function cylinderBetween(name, start, end, radius, mass,
    material, extra = {}) {
    const direction = {
        x: end.x - start.x, y: end.y - start.y, z: end.z - start.z
    };
    return makeBody({
        name, type: 'cylinder', radius,
        height: Math.hypot(direction.x, direction.y, direction.z),
        position: {
            x: (start.x + end.x) * 0.5,
            y: (start.y + end.y) * 0.5,
            z: (start.z + end.z) * 0.5
        },
        rotation: alignFromY(direction),
        mass, material, friction: extra.friction ?? 0.5,
        linearDamping: extra.linearDamping,
        angularDamping: extra.angularDamping,
        group: extra.group, mask: extra.mask
    });
}

function sphere(name, radius, position, mass, material, extra = {}) {
    return makeBody({
        name, type: 'sphere', radius, position, rotation: IDENTITY,
        mass, material, friction: extra.friction ?? 0.5,
        linearDamping: extra.linearDamping,
        angularDamping: extra.angularDamping,
        group: extra.group, mask: extra.mask
    });
}

function createHinge(parent, child, pivot, axis,
    minimum, maximum, torque) {
    const nativePivot = mirrorPoint(pivot);
    const nativeAxis = mirrorAxis(axis);
    const data = RAPIER.JointData.revoluteWithAxes(
        localPoint(parent.body, nativePivot),
        localPoint(child.body, nativePivot),
        localAxis(parent.body, nativeAxis),
        localAxis(child.body, nativeAxis));
    data.limitsEnabled = true;
    data.limits = [minimum * DEG, maximum * DEG];
    const joint = world.createImpulseJoint(
        data, parent.body, child.body, true);
    joint.setLimits(minimum * DEG, maximum * DEG);
    joint.setContactsEnabled(false);
    joint.configureMotorModel(RAPIER.MotorModel.ForceBased);
    joint.setMotorMaxForce(torque);
    return joint;
}

function createFixed(parent, child, pivot) {
    const nativePivot = mirrorPoint(pivot);
    const joint = world.createImpulseJoint(
        RAPIER.JointData.fixed(
            localPoint(parent.body, nativePivot),
            quaternionInverse(parent.body.rotation()),
            localPoint(child.body, nativePivot),
            quaternionInverse(child.body.rotation())),
        parent.body, child.body, true);
    joint.setContactsEnabled(false);
    return joint;
}

function createPlanarGuide(chassis, ground, pivot) {
    const nativePivot = mirrorPoint(pivot);
    const lock = RAPIER.JointAxesMask.LinX |
        RAPIER.JointAxesMask.AngY | RAPIER.JointAxesMask.AngZ;
    const joint = world.createImpulseJoint(
        RAPIER.JointData.generic(
            localPoint(chassis.body, nativePivot),
            localPoint(ground.body, nativePivot),
            localAxis(chassis.body, point(1, 0, 0)), lock),
        chassis.body, ground.body, true);
    joint.setContactsEnabled(false);
    return joint;
}

function overlay(record) {
    const entity = createMesh(app.engine, {
        type: record.options.type,
        size: record.options.size,
        radius: record.options.radius,
        height: record.options.height,
        material: materials.shape
    });
    return { entity, source: record };
}

function marker(name, material, radius) {
    return createMesh(app.engine, {
        type: 'sphere', radius, material
    });
}

function trail(material) {
    const dots = [];
    for (let index = 0; index < 48; index++) {
        const dot = marker('trail', material, 0.012);
        dot.getSceneGraph().isVisible = false;
        dots.push(dot);
    }
    let cursor = 0;
    return {
        dots,
        add(position) {
            const dot = dots[cursor++ % dots.length];
            setPose(dot, point(position.x, 0.014, position.z));
            dot.getSceneGraph().isVisible = true;
        },
        setVisible(visible) {
            dots.forEach(function (dot) {
                dot.getSceneGraph().isVisible = visible;
            });
        }
    };
}

// A foot stands when its contact pushes. Rapier reports the points of a contact
// already up to 20 mm before the foot touches.
function hasContact(record, ground) {
    let contact = false;
    world.contactPair(record.collider, ground.collider, function (manifold) {
        for (let index = 0; index < manifold.numContacts(); index++) {
            if (manifold.contactImpulse(index) > 0) contact = true;
        }
    });
    return contact;
}

function setVisible(items, visible) {
    for (const item of items) {
        const entity = item.entity || item;
        entity.getSceneGraph().isVisible = visible;
    }
}

function setPose(entity, position, rotation) {
    const p = mirrorPoint(position);
    entity.position = Rn.Vector3.fromCopy3(
        p.x, p.y, p.z);
    if (rotation) {
        const q = mirrorRotation(rotation);
        entity.rotation = Rn.Quaternion.fromCopy4(
            q.x, q.y, q.z, q.w);
    }
}

function addGround() {
    const footFriction = scenario === 'low-friction'
        ? FRICTION_LOW : FRICTION_DEFAULT;
    const ground = box('ground', point(16, 0.50, 16),
        point(0, -0.25, 0), 0, materials.ground, {
            friction: footFriction,
            group: GROUP_GROUND,
            mask: GROUP_BODY | GROUP_FOOT
        });
    robot.ground = ground;
    robot.bodies.push(ground);
    robot.visualEntities.push(ground.mesh);
    robot.surfaces = [ground];
    for (const b of walkingTerrain()) {
        const tile = box(b.name, point(b.width, b.height, b.length), point(0, b.y, b.z), 0,
            materials.terrain, { rotation: quaternionFromAxis(point(1, 0, 0), b.angle * 180 / Math.PI),
                group: GROUP_GROUND, mask: GROUP_BODY | GROUP_FOOT, friction: footFriction });
        robot.bodies.push(tile);
        robot.surfaces.push(tile);
        robot.visualEntities.push(tile.mesh);
    }
    for (let index = -8; index <= 8; index++) {
        robot.visualEntities.push(createMesh(app.engine, {
            type: 'box', size: point(0.008, 0.004, 16),
            position: point(index, 0.003, 0), material: materials.grid
        }));
        robot.visualEntities.push(createMesh(app.engine, {
            type: 'box', size: point(16, 0.004, 0.008),
            position: point(0, 0.003, index), material: materials.grid
        }));
    }
}

function createQuadruped() {
    robot = {
        bodies: [], visualEntities: [], legs: [],
        jointAxes: [], overlays: [], targetMarkers: [],
        impulseJoints: []
    };
    const chassis = box('quadruped-body', point(0.86, 0.24, 1.10),
        point(0, BODY_HEIGHT, 0), BODY_MASS + payloadMass,
        materials.body, {
            friction: 0.6, linearDamping: 0.12,
            angularDamping: 0.35,
            group: GROUP_BODY, mask: GROUP_GROUND
        });
    robot.chassisBody = chassis;
    robot.bodies.push(chassis);
    robot.visualEntities.push(chassis.mesh);
    addGround();
    const home = QuadrupedKinematics.home;
    const homePose = QuadrupedKinematics.forward(home.hip, home.knee);
    const lowTorque = scenario === 'low-torque';
    const footFriction = scenario === 'low-friction'
        ? FRICTION_LOW : FRICTION_DEFAULT;

    QuadrupedKinematics.legs.forEach(function (spec, index) {
        const hipPoint = point(
            spec.x * QuadrupedKinematics.geometry.hipX,
            QuadrupedKinematics.geometry.hipHeight,
            spec.z * QuadrupedKinematics.geometry.hipZ);
        const kneePoint = addVector(hipPoint, homePose.knee);
        const footPoint = addVector(hipPoint, homePose.foot);
        const material = [
            materials.frontLeft, materials.frontRight,
            materials.rearLeft, materials.rearRight
        ][index];
        const slug = spec.name.toLowerCase().replace(' ', '-');
        const upper = cylinderBetween(slug + '-upper',
            hipPoint, kneePoint, 0.055, UPPER_MASS, material, {
                group: GROUP_LEG, mask: 0,
                linearDamping: 0.05, angularDamping: 0.1
            });
        const lower = cylinderBetween(slug + '-lower',
            kneePoint, footPoint, 0.045, LOWER_MASS, material, {
                group: GROUP_LEG, mask: 0,
                linearDamping: 0.05, angularDamping: 0.1
            });
        robot.bodies.push(upper, lower);
        robot.visualEntities.push(upper.mesh, lower.mesh);
        const hipJoint = createHinge(
            chassis, upper, hipPoint, point(1, 0, 0),
            180 - 35, 180 - (-75),
            lowTorque ? HIP_TORQUE_LOW : HIP_TORQUE_DEFAULT);
        const kneeJoint = createHinge(
            upper, lower, kneePoint, point(1, 0, 0),
            -145, -10,
            lowTorque ? KNEE_TORQUE_LOW : KNEE_TORQUE_DEFAULT);
        const foot = sphere(slug + '-foot', FOOT_RADIUS, footPoint,
            FOOT_MASS, materials.foot, {
                friction: footFriction,
                group: GROUP_FOOT, mask: GROUP_GROUND,
                linearDamping: 0.02, angularDamping: 0.08
            });
        const footFixed = createFixed(lower, foot, footPoint);
        robot.bodies.push(foot);
        robot.visualEntities.push(foot.mesh);
        robot.impulseJoints.push(hipJoint, kneeJoint, footFixed);
        const axis = createMesh(app.engine, {
            type: 'cylinder', radius: 0.007, height: 0.32,
            position: mirrorPoint(hipPoint),
            rotation: quaternionFromAxis(point(0, 0, 1), 90),
            material
        });
        const target = marker(slug + '-target', materials.target, 0.035);
        setPose(target, footPoint);
        robot.visualEntities.push(axis, target);
        robot.jointAxes.push(axis);
        robot.targetMarkers.push(target);
        robot.legs.push({
            index, spec, upper, lower, footBody: foot, foot,
            hipMotor: {
                type: 'hip',
                joint: hipJoint, home: home.hip,
                minAngle: -75, maxAngle: 35,
                torque: lowTorque
                    ? HIP_TORQUE_LOW : HIP_TORQUE_DEFAULT,
                lastTarget: home.hip
            },
            kneeMotor: {
                type: 'knee',
                joint: kneeJoint, home: home.knee,
                minAngle: 10, maxAngle: 145,
                torque: lowTorque
                    ? KNEE_TORQUE_LOW : KNEE_TORQUE_DEFAULT,
                lastTarget: home.knee
            },
            contact: false,
            target,
            targetFoot: footPoint,
            targetHip: home.hip,
            targetKnee: home.knee,
            phase: 0,
            contactExpected: true,
            lastContactTick: -10000
        });
    });
    // Planar training rail, only for the balance mode 'guide'.
    if (balanceMode === 'guide') {
        const guide = createPlanarGuide(
            chassis, robot.ground, point(0, BODY_HEIGHT, 0));
        robot.planarGuide = guide;
        robot.impulseJoints.push(guide);
    }
    for (const body of robot.bodies) {
        const shape = overlay(body);
        robot.overlays.push(shape);
        robot.visualEntities.push(shape.entity);
    }
    robot.bodyMarker = marker(
        'body-projection', materials.target, 0.065);
    robot.captureMarker = marker(
        'capture-point', materials.capture, 0.045);
    robot.captureMarker.getSceneGraph().isVisible =
        balanceMode === 'control';
    robot.bodyTrail = trail(materials.target);
    robot.visualEntities.push(robot.bodyMarker, robot.captureMarker,
        ...robot.bodyTrail.dots);
    task = new QuadrupedTask({ enter: enterTaskState });
    task.reset(scenario);
    return robot;
}

function linkAngle(record, inverseChassisRotation) {
    const direction = rotateVector(rotateVector(point(0, 1, 0),
        record.getRotation()), inverseChassisRotation);
    return Math.atan2(direction.z, -direction.y) / DEG;
}

function getJointAngle(leg, type) {
    const inverseChassis = quaternionInverse(robot.chassisBody.getRotation());
    const hip = linkAngle(leg.upper, inverseChassis);
    if (type === 'hip') return hip;
    return wrapDegrees(linkAngle(leg.lower, inverseChassis) - hip);
}

function wrapDegrees(value) {
    return Math.atan2(
        Math.sin(value * DEG), Math.cos(value * DEG)) / DEG;
}

function setJointTarget(motor, measured, target, dt) {
    const clamped = clamp(target, motor.minAngle, motor.maxAngle);
    const feedForward = wrapDegrees(clamped - motor.lastTarget) *
        DEG / dt;
    motor.lastTarget = clamped;
    const error = wrapDegrees(clamped - measured) * DEG;
    const velocity = clamp(feedForward + JOINT_GAIN * error,
        -JOINT_MAX_SPEED, JOINT_MAX_SPEED);
    motor.joint.configureMotorVelocity(-velocity, JOINT_DAMPING);
    motor.joint.setMotorMaxForce(motor.torque);
}

// An impulse (N s) on the centre of the body during this step, along the axes
// of the gait. As a force it acts during the whole step; an impulse would act
// only in the first of the solver's substeps.
function pushBody(impulse, dt) {
    const body = robot.chassisBody.body;
    body.resetForces(false);
    if (impulse) {
        body.addForce(mirrorPoint(point(impulse.x / dt, 0, impulse.z / dt)), true);
    }
}

function updateFootTargets(dt) {
    const stepping = balanceMode === 'control';
    const balanced = stepping || balanceMode === 'no-steps';
    if (stepping && footsteps.state.restart) {
        gaitGenerator.rest();
        balance.rest();
    }
    const targets = gaitGenerator.update(stepping ? dt * footsteps.state.rate : dt, {
        gait, stride, lift: stepHeight, frequency: gaitFrequency,
        trotDuty: balanced
            ? balance.trotDuty(QuadrupedGait.patterns.trot, gaitFrequency) : undefined
    });
    if (balanced) {
        // The balance control steers the walk. While the robot recovers, its gait
        // stands still and the capture steps turn it back.
        const recovering = stepping && footsteps.state.recovering;
        const pattern = QuadrupedGait.patterns[gaitGenerator.state.gait];
        const x = robot.chassisBody.getPosition().x;
        const rotation = robot.chassisBody.getRotation();
        const angularVelocity = robot.chassisBody.rigidbody.angularVelocity;
        footsteps.settings.course = recovering;
        balance.settings.steer = recovering ? 0 : QuadrupedBalance.defaults.steer;
        balance.update(dt, targets, gaitGenerator.state, pattern, stride, gaitFrequency, {
            mass: BODY_MASS + payloadMass, x, rotation, angularVelocity,
            level: recovering ? 1 : 0
        });
        if (stepping) {
            footsteps.update(dt, targets, gaitGenerator.state, pattern, gaitFrequency, balance.state, {
                x,
                attitude: QuadrupedBalance.attitude(rotation),
                turnRate: angularVelocity.y,
                contacts: robot.legs.map(function (leg) {
                    return leg.lastContactTick === physicsTicks;
                }),
                centre: centerOfMassMotion()
            });
        }
    }
    const geometry = QuadrupedKinematics.geometry;
    const bodyPosition = robot.chassisBody.getPosition();
    const bodyRotation = robot.chassisBody.getRotation();
    robot.legs.forEach(function (leg, index) {
        const target = targets[index];
        const relativeY = geometry.footHeight -
            geometry.hipHeight + target.lift;
        const ik = QuadrupedKinematics.inverse(
            target.relativeZ, relativeY);
        if (ik.reachable) {
            leg.targetHip = ik.hip;
            leg.targetKnee = ik.knee;
        }
        leg.phase = target.phase;
        leg.contactExpected = target.contactExpected;
        const hipWorld = addVector(bodyPosition, rotateVector(point(
            leg.spec.x * geometry.hipX,
            geometry.hipHeight - BODY_HEIGHT,
            leg.spec.z * geometry.hipZ), bodyRotation));
        leg.targetFoot = addVector(hipWorld, rotateVector(point(
            0, relativeY, target.relativeZ), bodyRotation));
        setPose(leg.target, leg.targetFoot);
    });
}

function stepPhysics(dt) {
    robot.legs.forEach(function (leg) {
        leg.contact = robot.surfaces.some(surface => hasContact(leg.foot, surface));
        if (leg.contact) leg.lastContactTick = physicsTicks;
        leg.contact = physicsTicks - leg.lastContactTick <=
            CONTACT_HOLD_TICKS;
    });
    const position = robot.chassisBody.getPosition();
    const velocity = robot.chassisBody.body.linvel();
    const bodySpeed = Math.hypot(velocity.x, velocity.y, velocity.z);
    const attitude = QuadrupedBalance.attitude(robot.chassisBody.getRotation());
    if (footsteps.state.recovering) {
        pushedDistance += position.z - lastForward;
    }
    lastForward = position.z;
    task.update(dt, {
        contacts: robot.legs.filter(function (leg) {
            return leg.contact;
        }).length,
        bodySpeed,
        forwardDistance: position.z - pushedDistance,
        commandedDistance: gaitGenerator.state.commandedDistance,
        slipDistance,
        gaitSettled: gaitGenerator.state.gait === 'stand' &&
            gaitGenerator.state.settled,
        standing: Math.abs(position.y - BODY_HEIGHT) < 0.05 &&
            bodySpeed < 0.04,
        collapsed: position.y < BODY_HEIGHT - 0.20,
        tipped: Math.max(Math.abs(attitude.pitch), Math.abs(attitude.roll)) > 0.5,
        finite: [position.x, position.y, position.z].every(Number.isFinite)
    });
    const push = pushes.impulse(dt, task, scenario === 'pushed' ? PLANNED_PUSHES : null);
    updateFootTargets(dt);
    pushBody(push, dt);
    robot.legs.forEach(function (leg) {
        setJointTarget(leg.hipMotor, getJointAngle(leg, 'hip'),
            leg.targetHip, dt);
        setJointTarget(leg.kneeMotor, getJointAngle(leg, 'knee'),
            leg.targetKnee, dt);
        leg.upper.body.wakeUp();
        leg.lower.body.wakeUp();
        if (leg.contact && leg.contactExpected) {
            const footVelocity = leg.foot.body.linvel();
            const speed = Math.hypot(footVelocity.x, footVelocity.z);
            if (speed > SLIP_SPEED_THRESHOLD) slipDistance += speed * dt;
        }
    });
    world.step();
    physicsTicks++;
}

function enterTaskState(state) {
    gait = state === 'CRAWL' ? 'crawl' :
        state === 'TROT' ? 'trot' : 'stand';
    const taskState = document.getElementById('task-state');
    if (taskState) taskState.textContent = state;
    const select = document.getElementById('gait');
    if (select) select.value = gait;
}

// Centre of mass of the whole robot. The bent knees point backwards, so it
// lies about 40 mm behind the middle of the body.
function centerOfMass() {
    const parts = [[robot.chassisBody.getPosition(), BODY_MASS + payloadMass]];
    for (const leg of robot.legs) {
        parts.push([leg.upper.getPosition(), UPPER_MASS], [leg.lower.getPosition(), LOWER_MASS], [leg.foot.getPosition(), FOOT_MASS]);
    }
    const center = { x: 0, z: 0 };
    let total = 0;
    for (const [position, mass] of parts) {
        center.x += position.x * mass;
        center.z += position.z * mass;
        total += mass;
    }
    center.x /= total;
    center.z /= total;
    return center;
}

// Centre of mass seen from the middle of the body, and its velocity.
function centerOfMassMotion() {
    const center = centerOfMass();
    const middle = robot.chassisBody.getPosition();
    const result = { x: center.x - middle.x, z: center.z - middle.z, vx: 0, vz: 0 };
    let total = 0;
    function add(record, mass) {
        const velocity = record.rigidbody.linearVelocity;
        result.vx += velocity.x * mass;
        result.vz += velocity.z * mass;
        total += mass;
    }
    add(robot.chassisBody, BODY_MASS + payloadMass);
    for (const leg of robot.legs) {
        add(leg.upper, UPPER_MASS);
        add(leg.lower, LOWER_MASS);
        add(leg.foot, FOOT_MASS);
    }
    result.vx /= total;
    result.vz /= total;
    return result;
}

function supportMargin() {
    const feet = robot.legs.filter(function (leg) {
        return leg.contact;
    }).map(function (leg) {
        const position = leg.foot.getPosition();
        return { x: position.x, z: position.z };
    });
    if (feet.length < 2) return NaN;
    const body = centerOfMass();
    if (feet.length === 2) {
        const a = feet[0];
        const b = feet[1];
        const cross = (b.x - a.x) * (body.z - a.z) -
            (b.z - a.z) * (body.x - a.x);
        return -Math.abs(cross) /
            Math.max(0.01, Math.hypot(b.x - a.x, b.z - a.z));
    }
    const center = feet.reduce(function (sum, foot) {
        return {
            x: sum.x + foot.x / feet.length,
            z: sum.z + foot.z / feet.length
        };
    }, point(0, 0, 0));
    feet.sort(function (a, b) {
        return Math.atan2(a.z - center.z, a.x - center.x) -
            Math.atan2(b.z - center.z, b.x - center.x);
    });
    let margin = Infinity;
    feet.forEach(function (a, index) {
        const b = feet[(index + 1) % feet.length];
        const edgeX = b.x - a.x;
        const edgeZ = b.z - a.z;
        margin = Math.min(margin,
            (edgeX * (body.z - a.z) - edgeZ * (body.x - a.x)) /
            Math.max(0.01, Math.hypot(edgeX, edgeZ)));
    });
    return margin;
}

function syncVisuals() {
    if (!robot) return;
    for (const body of robot.bodies) setEntityPose(body.mesh, body.body);
    for (const shape of robot.overlays) {
        setEntityPose(shape.entity, shape.source.body);
    }
    const chassis = robot.chassisBody.getPosition();
    robot.legs.forEach(function (leg) {
        const localHip = point(
            leg.spec.x * QuadrupedKinematics.geometry.hipX,
            QuadrupedKinematics.geometry.hipHeight - BODY_HEIGHT,
            leg.spec.z * QuadrupedKinematics.geometry.hipZ);
        const hip = addVector(chassis, rotateVector(
            localHip, robot.chassisBody.getRotation()));
        setPose(robot.jointAxes[leg.index], hip,
            quaternionFromAxis(point(0, 0, 1), 90));
    });
    const center = centerOfMass();
    setPose(robot.bodyMarker, point(center.x, 0.03, center.z));
    setPose(robot.captureMarker, point(
        chassis.x + footsteps.state.capture.x, 0.03,
        chassis.z + footsteps.state.capture.z));
    if (document.getElementById('trail').checked &&
        physicsTicks % 12 === 0) {
        robot.bodyTrail.add(chassis);
    }
}

function quaternionEulerX(rotation) {
    const value = rotation;
    return Math.atan2(
        2 * (value.w * value.x + value.y * value.z),
        1 - 2 * (value.x * value.x + value.y * value.y)) / DEG;
}

function quaternionEulerZ(rotation) {
    const value = rotation;
    return Math.atan2(
        2 * (value.w * value.z + value.x * value.y),
        1 - 2 * (value.y * value.y + value.z * value.z)) / DEG;
}

function updateReadouts() {
    if (!document.getElementById('leg-0-phase')) return;
    const body = robot.chassisBody.getPosition();
    const rotation = robot.chassisBody.getRotation();
    const velocity = robot.chassisBody.body.linvel();
    document.getElementById('body-pose').textContent =
        [body.x, body.y, body.z].map(function (value) {
            return value.toFixed(2);
        }).join(' / ') + ' m';
    document.getElementById('body-angles').textContent =
        quaternionEulerX(rotation).toFixed(1) + ' / ' +
        quaternionEulerZ(rotation).toFixed(1) + ' deg';
    const attitude = QuadrupedBalance.attitude(rotation);
    document.getElementById('body-course').textContent =
        (attitude.yaw / DEG).toFixed(1) + ' deg / ' + (body.x * 1000).toFixed(0) + ' mm';
    document.getElementById('body-speed').textContent =
        Math.hypot(velocity.x, velocity.y, velocity.z).toFixed(2) + ' m/s';
    document.getElementById('contact-count').textContent =
        robot.legs.filter(function (leg) { return leg.contact; }).length +
        ' / 4';
    const margin = supportMargin();
    document.getElementById('support-margin').textContent =
        Number.isFinite(margin) ? (margin * 1000).toFixed(0) + ' mm' : '--';
    const steps = footsteps.state;
    const stepping = balanceMode === 'control';
    document.getElementById('capture-error').textContent = stepping
        ? (steps.error.x * 1000).toFixed(0) + ' / ' + (steps.error.z * 1000).toFixed(0) + ' mm' : '--';
    document.getElementById('recovery').textContent = stepping
        ? (steps.recovering ? 'STEPPING / ' : 'calm / ') + steps.recoveries : '--';
    document.getElementById('foot-slip').textContent =
        (slipDistance * 1000).toFixed(0) + ' mm';
    document.getElementById('payload-value').textContent =
        payloadMass.toFixed(1) + ' kg';
    document.getElementById('hip-torque-value').textContent =
        robot.legs[0].hipMotor.torque.toFixed(0) + ' N m';
    document.getElementById('knee-torque-value').textContent =
        robot.legs[0].kneeMotor.torque.toFixed(0) + ' N m';
    document.getElementById('gait-phase').textContent =
        ((gaitGenerator.state.cycle * 360) % 360).toFixed(0) + ' deg';
    robot.legs.forEach(function (leg) {
        document.getElementById('leg-' + leg.index + '-phase').textContent =
            (leg.phase * 100).toFixed(0) + ' % / ' +
            (leg.contactExpected ? 'stance' : 'swing');
        document.getElementById('leg-' + leg.index + '-contact').textContent =
            leg.contact ? 'STANCE' :
                leg.contactExpected ? 'NO CONTACT' : 'SWING';
        document.getElementById('leg-' + leg.index + '-angles').textContent =
            getJointAngle(leg, 'hip').toFixed(1) + ' / ' +
            getJointAngle(leg, 'knee').toFixed(1) + ' deg';
    });
    document.getElementById('task-state').textContent = task.state;
    document.getElementById('cycle-time').textContent =
        task.elapsed.toFixed(1) + ' s';
    document.getElementById('task-counts').textContent =
        task.successes + ' / ' + task.failures;
    document.getElementById('task-failure').textContent =
        task.lastFailure || '--';
}

function setDemo(enabled) {
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    document.getElementById('gait').disabled = enabled;
    if (enabled) {
        task.start();
        enterTaskState(task.active ? task.state : 'STOP');
    } else task.pause();
}

function setPhysicsShapes(visible) {
    setVisible(robot.overlays, visible);
    document.getElementById('shapes').checked = visible;
}

function resetSimulation() {
    app.renderPass.clearEntities();
    disposeEntities(app.engine, robot?.visualEntities || []);
    world?.free();
    world = new RAPIER.World(point(0, GRAVITY, 0));
    world.timestep = TIME_STEP;
    world.integrationParameters.numSolverIterations = 150;
    world.integrationParameters.numInternalPgsIterations = 4;
    gait = 'stand';
    gaitGenerator.reset();
    balance.reset();
    footsteps.reset();
    pushes.reset();
    balanceMode = document.getElementById('balance').value;
    const defaults = ['normal', 'pushed'].includes(scenario) ? NORMAL_GAIT : SLOW_GAIT;
    stride = defaults.stride;
    stepHeight = STEP_HEIGHT_DEFAULT;
    gaitFrequency = defaults.frequency;
    payloadMass = scenario === 'payload' ? 4 : 0;
    slipDistance = 0;
    physicsTicks = 0;
    pushedDistance = 0;
    lastForward = 0;
    loop?.reset();
    createQuadruped();
    refreshEntities(app, robot.visualEntities);
    syncControls();
    syncVisuals();
    updateReadouts();
    stage.resetCamera();
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('gait').value = gait;
    document.getElementById('gravity').checked = true;
    world.gravity = point(0, GRAVITY, 0);
    document.getElementById('axes').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('targets').checked = true;
    document.getElementById('trail').checked = true;
    document.getElementById('stride').value = stride;
    document.getElementById('stride-value').textContent =
        (stride * 1000).toFixed(0) + ' mm';
    document.getElementById('step-height').value = stepHeight;
    document.getElementById('step-height-value').textContent =
        (stepHeight * 1000).toFixed(0) + ' mm';
    document.getElementById('gait-frequency').value = gaitFrequency;
    document.getElementById('gait-frequency-value').textContent =
        gaitFrequency.toFixed(2) + ' Hz';
    document.getElementById('payload').value = payloadMass;
    document.getElementById('hip-torque').value =
        robot.legs[0].hipMotor.torque;
    document.getElementById('knee-torque').value =
        robot.legs[0].kneeMotor.torque;
    setDemo(true);
    setPhysicsShapes(true);
    setVisible(robot.jointAxes, true);
    setVisible(robot.targetMarkers, true);
}

function setupControls() {
    document.getElementById('terrain').addEventListener('change', resetSimulation);
    document.getElementById('balance').addEventListener('change', resetSimulation);
    const container = document.getElementById('legs');
    robot.legs.forEach(function (leg) {
        const section = document.createElement('section');
        section.className = 'leg';
        section.innerHTML =
            '<h2 style="color:' + COLORS[leg.index] + '">' +
            leg.spec.name + '</h2>' +
            '<div class="metric"><span>Phase / mode</span><output id="leg-' +
            leg.index + '-phase"></output></div>' +
            '<div class="metric"><span>Hip / knee</span><output id="leg-' +
            leg.index + '-angles"></output></div>' +
            '<div class="metric"><strong>Contact</strong><output id="leg-' +
            leg.index + '-contact"></output></div>';
        container.appendChild(section);
    });
    QuadrupedPushes.setup(pushes);
    document.getElementById('gait').addEventListener(
        'change', function (event) { gait = event.target.value; });
    document.getElementById('stride').addEventListener(
        'input', function (event) {
            stride = Number(event.target.value);
            document.getElementById('stride-value').textContent =
                (stride * 1000).toFixed(0) + ' mm';
        });
    document.getElementById('step-height').addEventListener(
        'input', function (event) {
            stepHeight = Number(event.target.value);
            document.getElementById('step-height-value').textContent =
                (stepHeight * 1000).toFixed(0) + ' mm';
        });
    document.getElementById('gait-frequency').addEventListener(
        'input', function (event) {
            gaitFrequency = Number(event.target.value);
            document.getElementById('gait-frequency-value').textContent =
                gaitFrequency.toFixed(2) + ' Hz';
        });
    document.getElementById('payload').addEventListener(
        'input', function (event) {
            payloadMass = Number(event.target.value);
            robot.chassisBody.rigidbody.mass = BODY_MASS + payloadMass;
        });
    for (const type of ['hip', 'knee']) {
        document.getElementById(type + '-torque').addEventListener(
            'input', function (event) {
                const torque = Number(event.target.value);
                robot.legs.forEach(function (leg) {
                    const motor = type === 'hip'
                        ? leg.hipMotor : leg.kneeMotor;
                    motor.torque = torque;
                    motor.joint.setMotorMaxForce(torque);
                });
            });
    }
    document.getElementById('gravity').addEventListener(
        'change', function (event) {
            world.gravity = point(
                0, event.target.checked ? GRAVITY : 0, 0);
        });
    document.getElementById('demo').addEventListener(
        'change', function (event) { setDemo(event.target.checked); });
    document.getElementById('axes').addEventListener(
        'change', function (event) {
            setVisible(robot.jointAxes, event.target.checked);
        });
    document.getElementById('shapes').addEventListener(
        'change', function (event) {
            setPhysicsShapes(event.target.checked);
        });
    document.getElementById('targets').addEventListener(
        'change', function (event) {
            setVisible(robot.targetMarkers, event.target.checked);
        });
    document.getElementById('trail').addEventListener(
        'change', function (event) {
            if (!event.target.checked) robot.bodyTrail.setVisible(false);
        });
    document.getElementById('scenario').addEventListener(
        'change', function (event) {
            scenario = event.target.value;
            resetSimulation();
        });
    document.getElementById('reset').addEventListener(
        'click', resetSimulation);
    document.getElementById('start-task').addEventListener(
        'click', function () { setDemo(true); task.start(); });
    document.getElementById('pause-task').addEventListener(
        'click', function () {
            setDemo(false);
            gait = 'stand';
            document.getElementById('gait').value = gait;
        });
    document.getElementById('step-task').addEventListener(
        'click', function () { task.step(); });
    syncControls();
}

function counts() {
    return {
        bodies: world.bodies.len(),
        colliders: world.colliders.len(),
        joints: world.impulseJoints.len(),
        renderEntities: robot.visualEntities.length
    };
}

window.sample = {
    TIME_STEP, GRAVITY, BODY_HEIGHT,
    RAPIER_URL, RHODONITE_VERSION, RAPIER_VERSION,
    QuadrupedKinematics, gaitGenerator, balance, footsteps, pushes, Rn,
    get balanceMode() { return balanceMode; },
    get app() { return app; },
    get world() { return world; },
    get robot() { return robot; },
    get task() { return task; },
    get renderer() { return app.renderer; },
    get slipDistance() { return slipDistance; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get gait() { return gait; },
    set gait(value) { gait = value; },
    getJointAngle, setDemo, setPhysicsShapes, resetSimulation,
    stopLoop() { manualMode = true; loop.stop(); },
    startLoop() { manualMode = false; loop.start(); },
    advanceFrame(milliseconds) {
        const running = loop.running;
        loop.start();
        loop.advance(milliseconds / 1000);
        if (!running) loop.stop();
        syncVisuals();
        updateReadouts();
    },
    advanceFixed(seconds, inspect) {
        for (let index = 0; index < Math.round(seconds / TIME_STEP); index++) {
            stepPhysics(TIME_STEP);
            if (inspect && inspect(index) === false) break;
        }
        syncVisuals();
        updateReadouts();
    },
    counts
};

async function init() {
    await loadRapier();
    app = await createApp(canvas,
        new URLSearchParams(location.search).get('renderer') || 'auto');
    stage = createStage(app, canvas, {
        alpha: -Math.PI / 5, beta: Math.PI / 2.6, radius: 4.4, target: [0, 0.6, 0]
    });
    createMaterials();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    resetSimulation();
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
