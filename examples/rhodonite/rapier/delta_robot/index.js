import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    DEG, GRAVITY, RHODONITE_VERSION, RAPIER_VERSION, RAPIER_URL,
    FixedStepLoop, addVector, createApp, createMaterial, createMesh,
    createRigidBody, createStage, disposeEntities, loadRapier, localAxis,
    localPoint, mirrorAxis, mirrorPoint, mirrorRotation, normalizeVector,
    quaternionFromAxis, refreshEntities, render, rotateVector, setEntityPose
} from '../rhodonite-rapier-common.js?v=20261202b';
import * as DeltaKinematics from './delta_kinematics.js?v=20261201a';
import * as DeltaTrajectory from './delta_trajectory.js?v=20261201a';
import { DeltaTask } from './task_state_machine.js?v=20261201a';

const TIME_STEP = 1 / 240;
const JOINT_TORQUE_DEFAULT = 180;
const UPPER_MASS = 0.45;
const ROD_MASS = 0.09;
const PLATFORM_MASS = 0.9;
const JOINT_GAIN = 3;
const JOINT_MAX_SPEED = 6;
const JOINT_POSITION_GAIN = 5000;
const JOINT_RATE_GAIN = 200;
const JOINT_FRAME_OFFSET = 90;
const MOVE_PEAK_SPEED = 0.25;
const MOVE_MIN_SECONDS = 0.6;
const TRACE_RAMP_SECONDS = 0.4;
const SPEED_SMOOTHING_SECONDS = 0.3;
const HOME_ANGLES = [50, 50, 50];
const COLORS = ['#387ace', '#e89538', '#20a69a'];
const GROUP_ROBOT = 1;
const GROUP_GROUND = 2;
const IDENTITY = { x: 0, y: 0, z: 0, w: 1 };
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
let autoDemo = true;
let demoPattern = 'circle';
let demoSpeed = 1;
let demoSpeedSmoothed = 1;
let payloadMass = 0;
let physicsTicks = 0;
let targetPosition = DeltaKinematics.homePosition.clone();
let commandPosition = DeltaKinematics.homePosition.clone();
let commandVelocity = new DeltaKinematics.Vec3();
let idealPosition = DeltaKinematics.homePosition.clone();
let motion = null;
let activePattern = 'HOME';
let demoPhase = 'done';
let patternTime = 0;
let traceRate = 0;
let targetAngles = HOME_ANGLES.slice();
let previousTargetAngles = HOME_ANGLES.slice();
let goalReachable = true;
let commandReachable = true;
let targetReachable = true;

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
    const axis = {
        x: normalized.z,
        y: 0,
        z: -normalized.x
    };
    const length = Math.hypot(axis.x, axis.y, axis.z);
    if (length < 1e-6) {
        return quaternionFromAxis(point(1, 0, 0),
            normalized.y < 0 ? 180 : 0);
    }
    return quaternionFromAxis(
        point(axis.x / length, axis.y / length, axis.z / length),
        Math.acos(clamp(normalized.y, -1, 1)) / DEG);
}

function createMaterials() {
    materials = {
        floor: createMaterial(app.engine, '#e2e8f0', { shadow: true }),
        base: createMaterial(app.engine, '#48576b'),
        blue: createMaterial(app.engine, COLORS[0]),
        orange: createMaterial(app.engine, COLORS[1]),
        teal: createMaterial(app.engine, COLORS[2]),
        platform: createMaterial(app.engine, '#d64b4b'),
        tool: createMaterial(app.engine, '#f59e0b'),
        shape: createMaterial(app.engine, '#ff2bd6', { wireframe: true }),
        grid: createMaterial(app.engine, '#bac7d8', { lighting: false }),
        ideal: createMaterial(app.engine, '#139b64'),
        physical: createMaterial(app.engine, '#2563eb'),
        target: createMaterial(app.engine, '#d32955')
    };
}

function rigidAdapter(record) {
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
    return adapter;
}

function makeBody(options) {
    // Keep analytic FK/IK, trajectories and readouts in Babylon coordinates.
    // Both native engines receive the same reflected pose.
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
    record.rigidbody = rigidAdapter(record);
    return record;
}

function box(name, size, position, mass, material, extra = {}) {
    return makeBody({
        name, type: 'box', size, position,
        rotation: extra.rotation || IDENTITY,
        mass, material, friction: extra.friction ?? 0.5,
        group: extra.group, mask: extra.mask
    });
}

function cylinder(name, radius, height, position, rotation, mass,
    material, extra = {}) {
    return makeBody({
        name, type: 'cylinder', radius, height, position,
        rotation, mass, material, friction: extra.friction ?? 0.5,
        linearDamping: extra.linearDamping,
        angularDamping: extra.angularDamping,
        group: extra.group, mask: extra.mask
    });
}

function cylinderBetween(name, start, end, radius, mass, material) {
    const direction = {
        x: end.x - start.x, y: end.y - start.y, z: end.z - start.z
    };
    return cylinder(name, radius, Math.hypot(
        direction.x, direction.y, direction.z),
    point((start.x + end.x) * 0.5,
        (start.y + end.y) * 0.5,
        (start.z + end.z) * 0.5),
    alignFromY(direction), mass, material, {
        linearDamping: 0.08, angularDamping: 0.18,
        group: GROUP_ROBOT, mask: GROUP_GROUND
    });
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

function createHingeRecord(parent, child, pivot, axis,
    minimum, maximum, torque) {
    const nativePivot = mirrorPoint(pivot);
    const nativeAxis = mirrorAxis(axis);
    const axisA = localAxis(parent.body, nativeAxis);
    const axisB = localAxis(child.body, nativeAxis);
    const data = RAPIER.JointData.revoluteWithAxes(
        localPoint(parent.body, nativePivot),
        localPoint(child.body, nativePivot), axisA, axisB);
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

function createSpherical(parent, child, pivot) {
    const nativePivot = mirrorPoint(pivot);
    const joint = world.createImpulseJoint(
        RAPIER.JointData.spherical(
            localPoint(parent.body, nativePivot),
            localPoint(child.body, nativePivot)),
        parent.body, child.body, true);
    joint.setContactsEnabled(false);
    return joint;
}

function createOrientationGuide(base, platform, pivot) {
    const nativePivot = mirrorPoint(pivot);
    const lock = RAPIER.JointAxesMask.AngX |
        RAPIER.JointAxesMask.AngY | RAPIER.JointAxesMask.AngZ;
    const joint = world.createImpulseJoint(
        RAPIER.JointData.generic(
            localPoint(base.body, nativePivot),
            localPoint(platform.body, nativePivot),
            localAxis(base.body, point(1, 0, 0)), lock),
        base.body, platform.body, true);
    joint.setContactsEnabled(false);
    return joint;
}

function createMarker(name, material, radius = 0.055) {
    return createMesh(app.engine, {
        type: 'sphere', radius, material
    });
}

function createTrail(name, material) {
    const dots = [];
    for (let index = 0; index < 48; index++) {
        const dot = createMarker(name + '-' + index, material, 0.012);
        dot.getSceneGraph().isVisible = false;
        dots.push(dot);
    }
    let next = 0;
    return {
        dots,
        add(position) {
            const entity = dots[next++ % dots.length];
            entity.position = Rn.Vector3.fromCopy3(
                position.x, position.y, position.z);
            entity.getSceneGraph().isVisible = true;
        },
        setVisible(visible) {
            dots.forEach(function (dot) {
                dot.getSceneGraph().isVisible = visible;
            });
        },
        reset() {
            next = 0;
            dots.forEach(function (dot) {
                dot.getSceneGraph().isVisible = false;
            });
        }
    };
}

function addGround() {
    const ground = box('ground', point(10, 0.10, 10),
        point(0, -0.05, 0), 0, materials.floor, {
            friction: 0.8, group: GROUP_GROUND, mask: 0xffff
        });
    robot.bodies.push(ground);
    robot.visualEntities.push(ground.mesh);
    for (let index = -5; index <= 5; index++) {
        robot.visualEntities.push(createMesh(app.engine, {
            type: 'box', size: point(0.008, 0.004, 10),
            position: point(index, 0.002, 0), material: materials.grid
        }));
        robot.visualEntities.push(createMesh(app.engine, {
            type: 'box', size: point(10, 0.004, 0.008),
            position: point(0, 0.002, index), material: materials.grid
        }));
    }
    robot.ground = ground;
}

function createDeltaRobot() {
    robot = {
        bodies: [],
        visualEntities: [],
        joints: [],
        rods: [],
        impulseJoints: [],
        overlays: [],
        axes: [],
        rodAxes: []
    };
    addGround();
    const base = cylinder('delta-base', 0.81, 0.12,
        DeltaKinematics.shoulder(0).set(0, 2.41, 0),
        IDENTITY, 0, materials.base, {
            friction: 0.8, group: GROUP_ROBOT, mask: 0
        });
    robot.bodies.push(base);
    robot.visualEntities.push(base.mesh);
    robot.base = base;

    const initial = DeltaKinematics.forward(HOME_ANGLES);
    if (!initial.valid) throw new Error(
        'Delta home geometry is not reachable.');
    const platform = cylinder('moving-platform', 0.29, 0.08,
        initial.position, IDENTITY,
        PLATFORM_MASS + payloadMass, materials.platform, {
            angularDamping: 0.25, group: GROUP_ROBOT, mask: 0
        });
    robot.bodies.push(platform);
    robot.visualEntities.push(platform.mesh);
    robot.platform = platform;

    HOME_ANGLES.forEach(function (home, index) {
        const shoulderPoint = DeltaKinematics.shoulder(index);
        const elbowPoint = initial.elbows[index];
        const material = [materials.blue, materials.orange, materials.teal][index];
        const upper = cylinderBetween('upper-arm-' + (index + 1),
            shoulderPoint, elbowPoint, 0.055, UPPER_MASS, material);
        robot.bodies.push(upper);
        robot.visualEntities.push(upper.mesh);
        const joint = createHingeRecord(
            base, upper, shoulderPoint, DeltaKinematics.tangent(index),
            -JOINT_FRAME_OFFSET - DeltaKinematics.geometry.maxAngle,
            -JOINT_FRAME_OFFSET - DeltaKinematics.geometry.minAngle,
            JOINT_TORQUE_DEFAULT);
        const record = {
            index, body: upper, joint, target: home, command: home,
            torque: JOINT_TORQUE_DEFAULT, shoulder: shoulderPoint,
            parent: base, child: upper
        };
        robot.joints.push(record);
        robot.impulseJoints.push(joint);
        const axis = createMesh(app.engine, {
            type: 'cylinder', radius: 0.018, height: 0.48,
            position: mirrorPoint(shoulderPoint),
            rotation: alignFromY(mirrorAxis(DeltaKinematics.tangent(index))),
            material
        });
        robot.axes.push(axis);
        robot.visualEntities.push(axis);

        for (const side of [-1, 1]) {
            const tangentOffset = DeltaKinematics.tangent(index)
                .mulScalar(side * DeltaKinematics.geometry.rodOffset);
            const upperPoint = elbowPoint.clone().add(tangentOffset);
            const platformPoint = initial.platformAttachments[index]
                .clone().add(tangentOffset);
            const rod = cylinderBetween(
                'lower-rod-' + (index + 1) + '-' +
                (side < 0 ? 'a' : 'b'),
                upperPoint, platformPoint, 0.0225, ROD_MASS, material);
            robot.bodies.push(rod);
            robot.visualEntities.push(rod.mesh);
            const upperBall = createSpherical(upper, rod, upperPoint);
            const platformBall = createSpherical(
                platform, rod, platformPoint);
            robot.impulseJoints.push(upperBall, platformBall);
            const length = upperPoint.distance(platformPoint);
            const direction = platformPoint.clone().sub(upperPoint);
            const rodAxis = createMesh(app.engine, {
                type: 'cylinder', radius: 0.007, height: length * 0.5,
                rotation: mirrorRotation(alignFromY(direction)), material
            });
            robot.visualEntities.push(rodAxis);
            robot.rodAxes.push(rodAxis);
            robot.rods.push({
                index, side, body: rod, length,
                upperAnchor: localPoint(upper.body, mirrorPoint(upperPoint)),
                platformAnchor: localPoint(platform.body, mirrorPoint(platformPoint)),
                rodUpperAnchor: localPoint(rod.body, mirrorPoint(upperPoint)),
                rodPlatformAnchor: localPoint(rod.body, mirrorPoint(platformPoint)),
                axis: rodAxis
            });
        }
    });
    robot.orientationGuide = createOrientationGuide(
        base, platform, initial.position);
    robot.impulseJoints.push(robot.orientationGuide);

    const tool = createMesh(app.engine, {
        type: 'cylinder', radius: 0.05, height: 0.12,
        material: materials.tool
    });
    robot.visualEntities.push(tool);
    robot.tool = tool;
    for (const record of robot.bodies) {
        const shape = overlay(record);
        robot.overlays.push(shape);
        robot.visualEntities.push(shape.entity);
    }
    robot.ideal = createMarker('ideal-position', materials.ideal);
    robot.physical = createMarker('physical-position', materials.physical);
    robot.targetMarker = createMarker('target-position',
        materials.target, 0.045);
    robot.visualEntities.push(
        robot.ideal, robot.physical, robot.targetMarker);
    robot.physicalTrail = createTrail('physical-trail', materials.physical);
    robot.targetTrail = createTrail('target-trail', materials.target);
    robot.visualEntities.push(
        ...robot.physicalTrail.dots, ...robot.targetTrail.dots);
    return robot;
}

function getJointAngle(joint) {
    const direction = rotateVector(
        point(0, 1, 0), joint.body.getRotation());
    const radial = DeltaKinematics.radial(joint.index);
    return Math.atan2(-direction.y,
        direction.x * radial.x + direction.z * radial.z) / DEG;
}

function worldPoint(record, local) {
    return addVector(record.body.translation(),
        rotateVector(local, record.body.rotation()));
}

function quaternionAngle(a, b) {
    return 2 * Math.acos(clamp(Math.abs(
        a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w), 0, 1)) / DEG;
}

function constraintError() {
    let maximum = 0;
    for (const rod of robot.rods) {
        const upperActual = worldPoint(rod.body, rod.rodUpperAnchor);
        const upperExpected = worldPoint(
            robot.joints[rod.index].body, rod.upperAnchor);
        const platformActual = worldPoint(rod.body, rod.rodPlatformAnchor);
        const platformExpected = worldPoint(
            robot.platform, rod.platformAnchor);
        maximum = Math.max(maximum,
            Math.hypot(upperActual.x - upperExpected.x,
                upperActual.y - upperExpected.y,
                upperActual.z - upperExpected.z),
            Math.hypot(platformActual.x - platformExpected.x,
                platformActual.y - platformExpected.y,
                platformActual.z - platformExpected.z));
    }
    return maximum;
}

function getContext() {
    const position = robot.platform.getPosition();
    return {
        positionError: targetReachable
            ? commandPosition.distance(position) : Infinity,
        orientationError: quaternionAngle(
            { x: 0, y: 0, z: 0, w: 1 },
            robot.platform.body.rotation()),
        reachable: targetReachable,
        trajectoryDone: demoPhase === 'done'
    };
}

function startMove(goal) {
    motion = {
        from: commandPosition.clone(),
        velocity: commandVelocity.clone(),
        goal: goal.clone(),
        duration: Math.max(MOVE_MIN_SECONDS,
            1.5 * commandPosition.distance(goal) / MOVE_PEAK_SPEED),
        elapsed: 0
    };
}

function beginStage(state) {
    activePattern = state;
    if (state === 'CIRCLE' && demoPattern === 'polygon') {
        activePattern = 'POLYGON';
    } else if (state === 'CIRCLE' && demoPattern === 'z-sweep') {
        activePattern = 'Z_SWEEP';
    }
    patternTime = 0;
    if (state === 'HOME') {
        demoPhase = 'done';
        motion = null;
        commandPosition.copy(DeltaKinematics.homePosition);
        return;
    }
    demoPhase = 'approach';
    startMove(DeltaTrajectory.position(
        activePattern, DeltaKinematics.homePosition, 0));
}

function resumeStage() {
    if (demoPhase === 'done') return;
    const desired = DeltaTrajectory.position(
        activePattern, DeltaKinematics.homePosition, patternTime);
    if (!motion && commandPosition.distance(desired) < 0.0001) return;
    demoPhase = 'approach';
    startMove(desired);
}

function updateCommand(dt) {
    const previous = commandPosition.clone();
    const tracing = autoDemo && task.active && !task.paused;
    demoSpeedSmoothed += (demoSpeed - demoSpeedSmoothed) *
        Math.min(1, dt / SPEED_SMOOTHING_SECONDS);
    if (motion) {
        motion.elapsed = Math.min(
            motion.duration, motion.elapsed + dt);
        const progress = motion.elapsed / motion.duration;
        const smooth = DeltaTrajectory.smoothstep(progress);
        const coast = motion.elapsed * (1 - progress * 0.5);
        const coasting = motion.from.clone().add(
            motion.velocity.clone().mulScalar(coast));
        commandPosition.set(
            coasting.x + (motion.goal.x - coasting.x) * smooth,
            coasting.y + (motion.goal.y - coasting.y) * smooth,
            coasting.z + (motion.goal.z - coasting.z) * smooth);
        if (progress >= 1) motion = null;
    } else if (demoPhase === 'approach' && tracing) {
        demoPhase = 'trace';
    } else if (demoPhase === 'trace') {
        traceRate = clamp(traceRate +
            (tracing ? dt : -dt) / TRACE_RAMP_SECONDS, 0, 1);
        patternTime = Math.min(DeltaTrajectory.duration(activePattern),
            patternTime + dt * demoSpeedSmoothed * traceRate);
        commandPosition.copy(DeltaTrajectory.position(
            activePattern, DeltaKinematics.homePosition, patternTime));
        if (patternTime >= DeltaTrajectory.duration(activePattern) &&
            tracing) {
            demoPhase = 'done';
        }
    }
    if (demoPhase !== 'trace') traceRate = 0;
    commandVelocity = commandPosition.clone().sub(previous).mulScalar(1 / dt);
    if (autoDemo) targetPosition.copy(commandPosition);
}

function applyCommand() {
    const result = DeltaKinematics.inverse(
        commandPosition, previousTargetAngles);
    commandReachable = result.reachable && result.positionError < 0.025;
    if (commandReachable) {
        targetAngles = result.angles;
        previousTargetAngles = result.angles.slice();
        robot.joints.forEach(function (joint, index) {
            joint.target = targetAngles[index];
        });
        idealPosition.copy(result.position);
    }
    targetReachable = goalReachable && commandReachable;
}

function solveTarget(force) {
    const result = DeltaKinematics.inverse(
        targetPosition, previousTargetAngles);
    goalReachable = result.reachable && result.positionError < 0.025;
    if (goalReachable) startMove(targetPosition);
    targetReachable = goalReachable && commandReachable;
    if (force) syncTargetControls();
    return result;
}

function updateMotors(dt) {
    updateCommand(dt);
    applyCommand();
    if (task) task.update(dt, getContext());
    robot.joints.forEach(function (joint) {
        const target = clamp(joint.target,
            DeltaKinematics.geometry.minAngle,
            DeltaKinematics.geometry.maxAngle);
        const feedForward = (target - joint.command) * DEG / dt;
        joint.command = target;
        const error = (target - getJointAngle(joint)) * DEG;
        joint.joint.configureMotor(
            (-JOINT_FRAME_OFFSET - target) * DEG,
            -clamp(feedForward + JOINT_GAIN * error,
                -JOINT_MAX_SPEED, JOINT_MAX_SPEED),
            JOINT_POSITION_GAIN, JOINT_RATE_GAIN);
        joint.joint.setMotorMaxForce(joint.torque);
        joint.body.body.wakeUp();
    });
    robot.platform.rigidbody.mass = PLATFORM_MASS + payloadMass;
    physicsTicks++;
    if (physicsTicks % 10 === 0 && autoDemo) syncTargetControls();
}

function stepPhysics(dt) {
    updateMotors(dt);
    world.step();
}

function enterTaskState(state) {
    payloadMass = state === 'PAYLOAD' ? 1.5 : 0;
    if (robot?.platform) {
        robot.platform.rigidbody.mass = PLATFORM_MASS + payloadMass;
    }
    goalReachable = true;
    beginStage(state);
    const taskState = document.getElementById('task-state');
    if (taskState) taskState.textContent = state;
    const payload = document.getElementById('payload');
    if (payload) {
        payload.value = payloadMass;
        document.getElementById('payload-value').textContent =
            payloadMass.toFixed(1) + ' kg';
    }
}

function formatVector(value) {
    return [value.x, value.y, value.z].map(function (component) {
        return component.toFixed(2);
    }).join(' / ') + ' m';
}

function setPose(entity, position, rotation) {
    entity.position = Rn.Vector3.fromCopy3(
        position.x, position.y, position.z);
    if (rotation) {
        entity.rotation = Rn.Quaternion.fromCopy4(
            rotation.x, rotation.y, rotation.z, rotation.w);
    }
}

function syncVisuals() {
    if (!robot) return;
    for (const record of robot.bodies) {
        setEntityPose(record.mesh, record.body);
    }
    for (const shape of robot.overlays) {
        setEntityPose(shape.entity, shape.source.body);
    }
    for (const rod of robot.rods) {
        setPose(rod.axis, rod.body.body.translation(),
            rod.body.body.rotation());
    }
    setPose(robot.tool, {
        x: robot.platform.body.translation().x,
        y: robot.platform.body.translation().y - 0.10,
        z: robot.platform.body.translation().z
    }, robot.platform.body.rotation());
    setPose(robot.ideal, mirrorPoint(idealPosition));
    setPose(robot.physical, robot.platform.body.translation());
    setPose(robot.targetMarker, mirrorPoint(commandPosition));
    if (document.getElementById('trail')?.checked &&
        physicsTicks % 12 === 0) {
        robot.physicalTrail.add(robot.platform.body.translation());
        robot.targetTrail.add(mirrorPoint(commandPosition));
    }
}

function updateReadouts() {
    robot.joints.forEach(function (joint) {
        const name = 'J' + (joint.index + 1);
        const current = document.getElementById(name + '-current');
        if (!current) return;
        current.textContent = getJointAngle(joint).toFixed(1) + ' deg';
        document.getElementById(name + '-target-value').textContent =
            joint.target.toFixed(1) + ' deg';
    });
    const physical = robot.platform.getPosition();
    const error = targetReachable
        ? commandPosition.distance(physical) : Infinity;
    const orientation = quaternionAngle(
        { x: 0, y: 0, z: 0, w: 1 },
        robot.platform.body.rotation());
    const workspace = document.getElementById('workspace-state');
    workspace.textContent = targetReachable ? 'REACHABLE' : 'UNREACHABLE';
    workspace.className = targetReachable ? 'reachable' : 'unreachable';
    document.getElementById('ideal-position').textContent =
        formatVector(idealPosition);
    document.getElementById('physical-position').textContent =
        formatVector(physical);
    document.getElementById('position-error').textContent =
        Number.isFinite(error) ? (error * 1000).toFixed(1) + ' mm' : '--';
    document.getElementById('orientation-error').textContent =
        orientation.toFixed(2) + ' deg';
    document.getElementById('constraint-error').textContent =
        (constraintError() * 1000).toFixed(1) + ' mm';
    document.getElementById('payload-value').textContent =
        payloadMass.toFixed(1) + ' kg';
    document.getElementById('task-state').textContent = task.state;
    document.getElementById('cycle-time').textContent =
        task.elapsed.toFixed(1) + ' s';
    document.getElementById('task-counts').textContent =
        task.successes + ' / ' + task.failures;
    document.getElementById('task-failure').textContent =
        task.lastFailure || '--';
}

function syncTargetControls() {
    for (const axis of ['x', 'y', 'z']) {
        document.getElementById('target-' + axis).value =
            targetPosition[axis].toFixed(3);
    }
    robot.joints.forEach(function (joint) {
        document.getElementById('J' + (joint.index + 1) + '-target').value =
            joint.target;
    });
}

function setVisible(items, visible) {
    for (const item of items) {
        item.entity?.getSceneGraph
            ? item.entity.getSceneGraph().isVisible = visible
            : item.getSceneGraph().isVisible = visible;
    }
}

function setDemo(enabled) {
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    for (const id of ['target-x', 'target-y', 'target-z']) {
        document.getElementById(id).disabled = enabled;
    }
    if (enabled) {
        task.start();
        goalReachable = true;
        resumeStage();
    } else {
        task.pause();
    }
}

function setPhysicsShapes(visible) {
    setVisible(robot.overlays, visible);
    document.getElementById('shapes').checked = visible;
}

function resetSimulation() {
    app.renderPass.clearEntities();
    disposeEntities(app.engine, robot?.visualEntities || []);
    world?.free();
    targetPosition = DeltaKinematics.homePosition.clone();
    commandPosition = DeltaKinematics.homePosition.clone();
    commandVelocity = new DeltaKinematics.Vec3();
    idealPosition = DeltaKinematics.homePosition.clone();
    motion = null;
    activePattern = 'HOME';
    demoPhase = 'done';
    patternTime = 0;
    traceRate = 0;
    demoSpeedSmoothed = demoSpeed;
    targetAngles = HOME_ANGLES.slice();
    previousTargetAngles = HOME_ANGLES.slice();
    goalReachable = true;
    commandReachable = true;
    targetReachable = true;
    payloadMass = 0;
    physicsTicks = 0;
    loop?.reset();
    world = new RAPIER.World(point(0, GRAVITY, 0));
    world.timestep = TIME_STEP;
    world.integrationParameters.numSolverIterations = 48;
    world.integrationParameters.numInternalPgsIterations = 4;
    createDeltaRobot();
    task = new DeltaTask({ enter: enterTaskState });
    task.reset();
    refreshEntities(app, robot.visualEntities);
    syncControls();
    syncVisuals();
    updateReadouts();
    stage.resetCamera();
}

function syncControls() {
    if (!document.getElementById('J1-torque')) return;
    document.getElementById('gravity').checked = true;
    world.gravity = point(0, GRAVITY, 0);
    document.getElementById('axes').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('positions').checked = true;
    document.getElementById('rod-axes').checked = true;
    document.getElementById('trail').checked = true;
    document.getElementById('pattern').value = demoPattern;
    document.getElementById('demo-speed').value = demoSpeed;
    document.getElementById('demo-speed-value').textContent =
        demoSpeed.toFixed(1) + 'x';
    robot.joints.forEach(function (joint) {
        const name = 'J' + (joint.index + 1);
        document.getElementById(name + '-torque').value = joint.torque;
        document.getElementById(name + '-torque-value').textContent =
            joint.torque + ' N m';
    });
    setVisible(robot.axes, true);
    setVisible(robot.rodAxes, true);
    setPhysicsShapes(true);
    setDemo(true);
    applyCommand();
    syncTargetControls();
}

function readTargetControls() {
    targetPosition.set(
        Number(document.getElementById('target-x').value),
        Number(document.getElementById('target-y').value),
        Number(document.getElementById('target-z').value));
    if (![targetPosition.x, targetPosition.y, targetPosition.z]
        .every(Number.isFinite)) {
        throw new Error('Target position must contain finite numbers.');
    }
    setDemo(false);
    solveTarget(true);
}

function setupControls() {
    const joints = document.getElementById('joints');
    robot.joints.forEach(function (joint) {
        const name = 'J' + (joint.index + 1);
        const section = document.createElement('section');
        section.className = 'joint';
        section.innerHTML =
            '<h2 style="color:' + COLORS[joint.index] + '">' +
            name + ' / Shoulder ' + (joint.index + 1) + '</h2>' +
            '<div class="metric"><span>Target / current</span><output id="' +
            name + '-target-value"></output></div>' +
            '<div class="metric"><span>Physical angle</span><output id="' +
            name + '-current"></output></div>' +
            '<input id="' + name + '-target" type="range" min="5" max="110" disabled>' +
            '<label for="' + name + '-torque">Max torque <output id="' +
            name + '-torque-value"></output></label>' +
            '<input id="' + name + '-torque" type="range" min="0" max="320" step="1">';
        joints.appendChild(section);
        document.getElementById(name + '-torque').addEventListener(
            'input', function (event) {
                const current = robot.joints[joint.index];
                current.torque = Number(event.target.value);
                current.joint.setMotorMaxForce(current.torque);
                document.getElementById(name + '-torque-value').textContent =
                    current.torque + ' N m';
            });
    });
    document.getElementById('gravity').addEventListener('change', function (e) {
        world.gravity = point(0, e.target.checked ? GRAVITY : 0, 0);
    });
    document.getElementById('demo').addEventListener('change', function (e) {
        setDemo(e.target.checked);
    });
    document.getElementById('axes').addEventListener('change', function (e) {
        setVisible(robot.axes, e.target.checked);
    });
    document.getElementById('shapes').addEventListener('change', function (e) {
        setPhysicsShapes(e.target.checked);
    });
    document.getElementById('positions').addEventListener('change', function (e) {
        setVisible(
            [robot.ideal, robot.physical, robot.targetMarker],
            e.target.checked);
    });
    document.getElementById('rod-axes').addEventListener('change', function (e) {
        setVisible(robot.rodAxes, e.target.checked);
    });
    document.getElementById('trail').addEventListener('change', function (e) {
        if (!e.target.checked) {
            robot.physicalTrail.setVisible(false);
            robot.targetTrail.setVisible(false);
        }
    });
    document.getElementById('pattern').addEventListener('change', function (e) {
        demoPattern = e.target.value;
        if (task.state === 'CIRCLE') beginStage(task.state);
    });
    document.getElementById('demo-speed').addEventListener(
        'input', function (e) {
            demoSpeed = Number(e.target.value);
            document.getElementById('demo-speed-value').textContent =
                demoSpeed.toFixed(1) + 'x';
        });
    document.getElementById('payload').addEventListener(
        'input', function (e) {
            payloadMass = Number(e.target.value);
            robot.platform.rigidbody.mass = PLATFORM_MASS + payloadMass;
        });
    document.getElementById('solve').addEventListener('click', function () {
        setDemo(false);
        solveTarget(true);
        syncVisuals();
        updateReadouts();
    });
    for (const id of ['target-x', 'target-y', 'target-z']) {
        document.getElementById(id).addEventListener(
            'change', readTargetControls);
    }
    document.getElementById('start-task').addEventListener('click', function () {
        setDemo(true);
        task.start();
    });
    document.getElementById('pause-task').addEventListener('click', function () {
        setDemo(false);
    });
    document.getElementById('step-task').addEventListener(
        'click', function () { task.step(); });
    document.getElementById('reset').addEventListener('click', resetSimulation);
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
    TIME_STEP, GRAVITY, HOME_ANGLES, RAPIER_URL,
    RHODONITE_VERSION, RAPIER_VERSION,
    DeltaKinematics, DeltaTrajectory, Rn,
    get app() { return app; },
    get world() { return world; },
    get robot() { return robot; },
    get task() { return task; },
    get renderer() { return app.renderer; },
    get targetPosition() { return targetPosition; },
    get commandPosition() { return commandPosition; },
    get targetReachable() { return targetReachable; },
    get demoPhase() { return demoPhase; },
    get patternTime() { return patternTime; },
    getJointAngle, constraintError, quaternionAngle, solveTarget,
    setDemo, setPhysicsShapes, resetSimulation,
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
    const renderer = new URLSearchParams(location.search).get('renderer') ||
        'auto';
    app = await createApp(canvas, renderer);
    stage = createStage(app, canvas, { radius: 4.4, target: [0, 1.45, 0], nearest: 2.4, farthest: 10 });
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
