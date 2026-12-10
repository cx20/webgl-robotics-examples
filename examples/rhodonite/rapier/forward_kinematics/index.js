import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    DEG, FixedStepLoop, GRAVITY, RAPIER_URL, RAPIER_VERSION,
    RHODONITE_VERSION, addVector, createApp, createFixed, createHinge,
    createMaterial, createMesh, createRigidBody, createStage, disposeEntities,
    jointAnchorGap, jointAngle, loadRapier, localAxis, localPoint,
    mirrorAxis, mirrorPoint, mirrorRotation, normalizeVector,
    quaternionFromAxis, quaternionMultiply, refreshEntities,
    render, rotateVector, setEntityPose
} from '../rhodonite-rapier-common.js?v=20261211a';
import {
    RobotKinematics, distance as mathDistance,
    quaternionAngle as mathQuaternionAngle, toEulerAngles
} from './kinematics.js?v=20261202b';

const TIME_STEP = 1 / 240;
const JOINT_SPECS = [
    { name: 'J1', label: 'Base yaw', min: -150, max: 150, home: 0, torque: 100, speed: 45, color: '#387ace', axis: { x: 0, y: 1, z: 0 } },
    { name: 'J2', label: 'Shoulder pitch', min: -80, max: 80, home: -25, torque: 90, speed: 40, color: '#e89538', axis: { x: 0, y: 0, z: 1 } },
    { name: 'J3', label: 'Elbow pitch', min: -135, max: 135, home: 60, torque: 60, speed: 45, color: '#20a69a', axis: { x: 0, y: 0, z: 1 } },
    { name: 'J4', label: 'Wrist yaw', min: -170, max: 170, home: 20, torque: 25, speed: 60, color: '#7356c5', axis: { x: 0, y: 1, z: 0 } },
    { name: 'J5', label: 'Wrist pitch', min: -120, max: 120, home: 25, torque: 20, speed: 60, color: '#d14f7f', axis: { x: 0, y: 0, z: 1 } },
    { name: 'J6', label: 'Wrist roll', min: -170, max: 170, home: 0, torque: 12, speed: 75, color: '#c77f16', axis: { x: 0, y: 1, z: 0 } }
];
const POSES = {
    home: [0, -25, 60, 20, 25, 0],
    ready: [0, -55, 105, 0, 35, 0],
    horizontal: [35, 0, 0, 0, 0, 0],
    folded: [-75, -70, 130, 90, -100, 135]
};
const DEMO_AMPLITUDES = [75, 35, 55, 100, 70, 110];
const DEMO_FREQUENCIES = [0.25, 0.34, 0.42, 0.50, 0.57, 0.64];
const JOINT_GAIN = 50;
const JOINT_MAX_SPEED = 2.5;
const MOTOR_DAMPING = 2000;
const FOLLOW_RATE = 6;
const FOLLOW_ACCELERATION = 13;
const JOINT_ACCELERATION = 2.5;
const MOVE_MIN_SECONDS = 0.4;
const canvas = document.getElementById('c');
const staticEntities = [];
let floorOverlay;
let app;
let stage;
let materials;
let world;
let robot;
let floorBody;
let loop;
let autoDemo = false;
let demoTime = 0;
let motion = null;
let manualMode = false;
let lastFrameTime = 0;
let initialized = false;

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

function quaternionAlignFromY(direction) {
    const normalized = normalizeVector(direction);
    const axis = {
        x: normalized.z,
        y: 0,
        z: -normalized.x
    };
    const length = Math.hypot(axis.x, axis.y, axis.z);
    if (length < 1e-6) {
        return quaternionFromAxis(point(1, 0, 0), normalized.y < 0 ? 180 : 0);
    }
    const angle = Math.acos(clamp(normalized.y, -1, 1)) / DEG;
    return quaternionFromAxis({
        x: axis.x / length,
        y: axis.y / length,
        z: axis.z / length
    }, angle);
}

function createMaterials() {
    materials = {
        floor: createMaterial(app.engine, '#e2e8f0', { shadow: true }),
        base: createMaterial(app.engine, '#48576b'),
        tool: createMaterial(app.engine, '#65758c'),
        shape: createMaterial(app.engine, '#ff2bd6', { wireframe: true }),
        grid: createMaterial(app.engine, '#bac7d8', { lighting: false }),
        marker: createMaterial(app.engine, '#d32955'),
        trail: createMaterial(app.engine, '#d32955', { opacity: 0.55 }),
        axisX: createMaterial(app.engine, '#e23b3b'),
        axisY: createMaterial(app.engine, '#29a65b'),
        axisZ: createMaterial(app.engine, '#3276d2')
    };
    for (const spec of JOINT_SPECS) {
        materials[spec.name] = createMaterial(app.engine, spec.color);
    }
}

function createStaticScene() {
    const floor = createMesh(app.engine, {
        type: 'box', size: point(12, 0.10, 12),
        position: point(0, -0.05, 0), material: materials.floor
    });
    staticEntities.push(floor);
    // The floor is a physics shape too.
    floorOverlay = createMesh(app.engine, {
        type: 'box', size: point(12, 0.10, 12),
        position: point(0, -0.05, 0), material: materials.shape
    });
    staticEntities.push(floorOverlay);
    for (let index = -6; index <= 6; index++) {
        staticEntities.push(createMesh(app.engine, {
            type: 'box', size: point(0.008, 0.004, 12),
            position: point(index, 0.002, 0), material: materials.grid
        }));
        staticEntities.push(createMesh(app.engine, {
            type: 'box', size: point(12, 0.004, 0.008),
            position: point(0, 0.002, index), material: materials.grid
        }));
    }
}

function homeFrames() {
    const rotations = [];
    const pivots = [];
    const offsets = [0.30, 1.20, 1.00, 0.28, 0.24];
    let rotation = point(0, 0, 0);
    rotation.w = 1;
    let pivot = point(0, 0.30, 0);
    for (let index = 0; index < JOINT_SPECS.length; index++) {
        rotation = quaternionMultiply(rotation,
            quaternionFromAxis(JOINT_SPECS[index].axis,
                JOINT_SPECS[index].home));
        pivots.push({ ...pivot });
        rotations.push({ ...rotation });
        if (index < offsets.length) {
            pivot = addVector(pivot,
                rotateVector(point(0, offsets[index], 0), rotation));
        }
    }
    return { pivots, rotations };
}

function createBody(options) {
    const physical = createRigidBody(world, options);
    const mesh = createMesh(app.engine, {
        type: options.type,
        size: options.size,
        radius: options.radius,
        height: options.height,
        position: options.position,
        rotation: options.rotation,
        material: options.material
    });
    setEntityPose(mesh, physical.body);
    return { ...physical, mesh, options };
}

function createOverlay(source, name, type, scale) {
    const entity = createMesh(app.engine, {
        type,
        size: type === 'box' ? scale : undefined,
        radius: type === 'cylinder' ? scale.x * 0.5 : undefined,
        height: type === 'cylinder' ? scale.y : undefined,
        material: materials.shape
    });
    return { entity, source, name };
}

function createAxis(parent, pivot, axis, name, material) {
    return {
        entity: createMesh(app.engine, {
            type: 'cylinder', radius: 0.0075, height: 0.96,
            material
        }),
        parent,
        pivotLocal: localPoint(parent.body, pivot),
        axisLocal: localAxis(parent.body, axis),
        name
    };
}

function createFrameAxes(visualEntities, name) {
    const entries = [
        { name: 'x', direction: point(1, 0, 0), material: materials.axisX },
        { name: 'y', direction: point(0, 1, 0), material: materials.axisY },
        { name: 'z', direction: point(0, 0, -1), material: materials.axisZ }
    ].map(function (entry) {
        const entity = createMesh(app.engine, {
            type: 'cylinder', radius: 0.006, height: 0.22,
            material: entry.material
        });
        visualEntities.push(entity);
        return { entity, ...entry };
    });
    return { entries, name, visible: true };
}

function syncPose(marker, frame, pose, trail) {
    const position = mirrorPoint(pose.position);
    const rotation = mirrorRotation(pose.rotation);
    syncEntity(marker, position, rotation);
    if (trail) trail.add(position);
    for (const entry of frame.entries) {
        const direction = rotateVector(entry.direction, rotation);
        syncEntity(entry.entity,
            addVector(position, {
                x: direction.x * 0.11,
                y: direction.y * 0.11,
                z: direction.z * 0.11
            }),
            quaternionAlignFromY(direction));
    }
}

function createTrail(visualEntities) {
    const points = [];
    for (let index = 0; index < 100; index++) {
        const entity = createMesh(app.engine, {
            type: 'sphere', radius: 0.009, material: materials.trail
        });
        entity.getSceneGraph().isVisible = false;
        visualEntities.push(entity);
        points.push(entity);
    }
    return {
        points,
        visible: true,
        next: 0,
        add(position) {
            const entity = points[this.next];
            entity.position = Rn.Vector3.fromCopy3(
                position.x, position.y, position.z);
            entity.getSceneGraph().isVisible = this.visible;
            this.next = (this.next + 1) % points.length;
        },
        clear() {
            for (const entity of points) {
                entity.getSceneGraph().isVisible = false;
            }
            this.next = 0;
        },
        setVisible(visible) {
            this.visible = visible;
            for (const entity of points) {
                const position = entity.position;
                entity.getSceneGraph().isVisible = visible &&
                    Number.isFinite(position.x) &&
                    (position.x !== 0 || position.y !== 0 || position.z !== 0);
            }
        }
    };
}

function createFKVisualization(visualEntities) {
    const marker = createMesh(app.engine, {
        type: 'sphere', radius: 0.0375, material: materials.marker
    });
    visualEntities.push(marker);
    const axes = createFrameAxes(visualEntities, 'fk-axes');
    const trail = createTrail(visualEntities);
    return {
        marker,
        axes,
        trail,
        error: { position: 0, orientation: 0 }
    };
}

function syncEntity(entity, position, rotation) {
    entity.position = Rn.Vector3.fromCopy3(position.x, position.y, position.z);
    entity.rotation = Rn.Quaternion.fromCopy4(
        rotation.x, rotation.y, rotation.z, rotation.w);
}

function worldPoint(record, local) {
    return addVector(record.body.translation(),
        rotateVector(local, record.body.rotation()));
}

function worldDirection(record, local) {
    return rotateVector(local, record.body.rotation());
}

function createRobot() {
    const frames = homeFrames();
    const pivots = frames.pivots;
    const rotations = frames.rotations;
    const visualEntities = [];
    const bodies = [];
    const overlays = [];
    const axes = [];
    const joints = [];
    const links = {};
    const identity = { x: 0, y: 0, z: 0, w: 1 };

    function body(name, type, options) {
        const record = createBody({
            name, type,
            size: options.size,
            radius: options.radius,
            height: options.height,
            position: mirrorPoint(options.position),
            rotation: mirrorRotation(options.rotation || identity),
            mass: options.mass,
            material: options.material,
            friction: options.friction ?? 0.6,
            group: options.mass > 0 ? 2 : 1,
            mask: options.mass > 0 ? 1 : 0xffff
        });
        bodies.push(record);
        links[name] = record;
        visualEntities.push(record.mesh);
        return record;
    }

    function box(name, size, position, rotation, mass, material) {
        return body(name, 'box', {
            size, position, rotation, mass, material
        });
    }

    function cylinder(name, radius, height, position, rotation, mass, material) {
        return body(name, 'cylinder', {
            radius, height, position, rotation, mass, material
        });
    }

    function centeredBox(name, size, pivot, length, rotation, mass, material) {
        return box(name, size, addVector(pivot,
            rotateVector(point(0, length * 0.5, 0), rotation)),
        rotation, mass, material);
    }

    const base = box('base', point(0.85, 0.30, 0.85),
        point(0, 0.15, 0), identity, 0, materials.base);
    const turntable = cylinder('rotating-base', 0.28, 0.24,
        point(0, 0.42, 0), rotations[0], 3, materials.J1);
    const upper = centeredBox('upper-arm', point(0.20, 1.20, 0.24),
        pivots[1], 1.20, rotations[1], 2.2, materials.J2);
    const fore = centeredBox('forearm', point(0.16, 1.00, 0.20),
        pivots[2], 1.00, rotations[2], 1.6, materials.J3);
    const wristYaw = cylinder('wrist-yaw-link', 0.12, 0.28,
        addVector(pivots[3], rotateVector(point(0, 0.14, 0), rotations[3])),
        rotations[3], 0.9, materials.J4);
    const wristPitch = centeredBox(
        'wrist-pitch-link', point(0.22, 0.24, 0.22),
        pivots[4], 0.24, rotations[4], 0.7, materials.J5);
    const wristRoll = cylinder('wrist-roll-link', 0.11, 0.22,
        addVector(pivots[5], rotateVector(point(0, 0.11, 0), rotations[5])),
        rotations[5], 0.5, materials.J6);
    const toolEnd = addVector(pivots[5],
        rotateVector(point(0, 0.22, 0), rotations[5]));
    const tool = box('tool', point(0.30, 0.16, 0.25),
        addVector(toolEnd, rotateVector(point(0, 0.08, 0), rotations[5])),
        rotations[5], 0.3, materials.tool);

    const parents = [base, turntable, upper, fore, wristYaw, wristPitch];
    const children = [turntable, upper, fore, wristYaw, wristPitch, wristRoll];
    for (let index = 0; index < JOINT_SPECS.length; index++) {
        const spec = JOINT_SPECS[index];
        const parentRotation = index === 0
            ? identity : rotations[index - 1];
        const worldAxis = mirrorAxis(rotateVector(spec.axis, parentRotation));
        const pivot = mirrorPoint(pivots[index]);
        const value = createHinge(world, {
            bodyA: parents[index].body,
            bodyB: children[index].body,
            position: pivot,
            axis: worldAxis,
            limitMin: spec.min,
            limitMax: spec.max
        });
        const joint = {
            spec, ...value,
            parent: parents[index],
            child: children[index],
            target: spec.home,
            targetRate: 0,
            command: spec.home,
            commandRate: 0,
            torque: spec.torque,
            localAxis: localAxis(parents[index].body, worldAxis),
            anchorA: localPoint(children[index].body, pivot),
            anchorB: localPoint(parents[index].body, pivot),
            pivot
        };
        joints.push(joint);
        axes.push(createAxis(parents[index], pivot, worldAxis,
            spec.name + '-axis', materials[spec.name]));
    }
    const fixed = [createFixed(world, {
        bodyA: wristRoll.body,
        bodyB: tool.body,
        position: mirrorPoint(toolEnd)
    })];
    const shapeEntries = [
        [base, 'base-shape', 'box', point(0.85, 0.30, 0.85)],
        [turntable, 'rotating-base-shape', 'cylinder', point(0.56, 0.24, 0.56)],
        [upper, 'upper-shape', 'box', point(0.20, 1.20, 0.24)],
        [fore, 'forearm-shape', 'box', point(0.16, 1.00, 0.20)],
        [wristYaw, 'wrist-yaw-shape', 'cylinder', point(0.24, 0.28, 0.24)],
        [wristPitch, 'wrist-pitch-shape', 'box', point(0.22, 0.24, 0.22)],
        [wristRoll, 'wrist-roll-shape', 'cylinder', point(0.22, 0.22, 0.22)],
        [tool, 'tool-shape', 'box', point(0.30, 0.16, 0.25)]
    ];
    for (const [source, name, type, scale] of shapeEntries) {
        overlays.push(createOverlay(source, name, type, scale));
    }
    for (const overlay of overlays) visualEntities.push(overlay.entity);
    for (const axis of axes) visualEntities.push(axis.entity);
    const fk = createFKVisualization(visualEntities);
    return {
        bodies, links, joints, fixed, overlays, axes, visualEntities, tool, fk
    };
}

function createPhysicsWorld() {
    world = new RAPIER.World({ x: 0, y: GRAVITY, z: 0 });
    world.timestep = TIME_STEP;
    world.integrationParameters.numSolverIterations = 20;
    world.integrationParameters.numInternalPgsIterations = 2;
    floorBody = createRigidBody(world, {
        type: 'box', size: point(12, 0.10, 12),
        position: point(0, -0.05, 0),
        rotation: { x: 0, y: 0, z: 0, w: 1 },
        mass: 0, friction: 0.8, group: 1, mask: 0xffff
    });
    robot = createRobot();
    refreshEntities(app, staticEntities.concat(robot.visualEntities));
    syncVisuals();
}

function getJointAngle(joint) {
    const value = jointAngle(joint);
    const center = (joint.spec.min + joint.spec.max) * 0.5;
    let angle = value;
    while (angle > center + 180) angle -= 360;
    while (angle < center - 180) angle += 360;
    return angle;
}

function followTarget(joint, dt) {
    const acceleration = clamp(
        FOLLOW_RATE * FOLLOW_RATE * (joint.target - joint.command) +
        2 * FOLLOW_RATE * (joint.targetRate - joint.commandRate),
        -FOLLOW_ACCELERATION * joint.spec.speed,
        FOLLOW_ACCELERATION * joint.spec.speed);
    joint.commandRate = clamp(
        joint.commandRate + acceleration * dt,
        -joint.spec.speed, joint.spec.speed);
    joint.command += joint.commandRate * dt;
}

function smootherstep(value) {
    const x = clamp(value, 0, 1);
    return x * x * x * (x * (6 * x - 15) + 10);
}

function quinticSeconds(distance, speed, acceleration) {
    return Math.max(1.875 * distance / speed,
        Math.sqrt(5.774 * distance / acceleration));
}

function startJointMove(angles) {
    let duration = MOVE_MIN_SECONDS;
    robot.joints.forEach(function (joint, index) {
        duration = Math.max(duration, quinticSeconds(
            Math.abs(angles[index] - joint.command),
            joint.spec.speed, joint.spec.speed * JOINT_ACCELERATION));
    });
    motion = {
        from: robot.joints.map(function (joint) { return joint.command; }),
        velocity: robot.joints.map(function (joint) {
            return joint.commandRate;
        }),
        to: angles.slice(),
        duration,
        elapsed: 0
    };
}

function updateCommand(dt) {
    if (!motion) {
        for (const joint of robot.joints) followTarget(joint, dt);
        return;
    }
    motion.elapsed = Math.min(motion.duration, motion.elapsed + dt);
    const progress = motion.elapsed / motion.duration;
    const blend = smootherstep(progress);
    const coast = motion.elapsed * (1 - progress / 2);
    robot.joints.forEach(function (joint, index) {
        const from = motion.from[index] +
            motion.velocity[index] * coast;
        const command = from + (motion.to[index] - from) * blend;
        joint.commandRate = (command - joint.command) / dt;
        joint.command = command;
    });
    if (progress >= 1) motion = null;
}

function updateMotors(dt) {
    if (autoDemo) {
        demoTime += dt;
        robot.joints.forEach(function (joint, index) {
            const phase = demoTime * DEMO_FREQUENCIES[index];
            joint.target = joint.spec.home +
                DEMO_AMPLITUDES[index] * Math.sin(phase);
            joint.targetRate = DEMO_AMPLITUDES[index] *
                DEMO_FREQUENCIES[index] * Math.cos(phase);
        });
    }
    for (const joint of robot.joints) {
        joint.target = clamp(joint.target, joint.spec.min, joint.spec.max);
    }
    updateCommand(dt);
    for (const joint of robot.joints) {
        const targetVelocity = clamp(
            joint.commandRate * DEG +
                JOINT_GAIN * (joint.command - getJointAngle(joint)) * DEG,
            -JOINT_MAX_SPEED, JOINT_MAX_SPEED);
        joint.joint.configureMotorVelocity(targetVelocity, MOTOR_DAMPING);
        joint.joint.setMotorMaxForce(joint.torque);
    }
}

function stepPhysics(dt) {
    updateMotors(dt);
    world.step();
}

function syncVisuals() {
    if (!robot) return;
    for (const body of robot.bodies) setEntityPose(body.mesh, body.body);
    for (const overlay of robot.overlays) {
        setEntityPose(overlay.entity, overlay.source.body);
    }
    for (const axis of robot.axes) {
        syncEntity(axis.entity,
            worldPoint(axis.parent, axis.pivotLocal),
            quaternionAlignFromY(worldDirection(axis.parent, axis.axisLocal)));
    }
}

function updateReadouts() {
    for (const joint of robot.joints) {
        const angle = getJointAngle(joint);
        if (!Number.isFinite(angle)) {
            reportError(new Error(
                'Non-finite physics state. Reload the page to restart.'));
            return;
        }
        document.getElementById(joint.spec.name + '-current').textContent =
            angle.toFixed(1) + ' deg';
        document.getElementById(joint.spec.name + '-target-value').textContent =
            joint.target.toFixed(1) + ' deg';
        if (autoDemo) {
            document.getElementById(joint.spec.name + '-target').value =
                joint.target;
        }
    }
    const ideal = RobotKinematics.forward(robot.joints.map(getJointAngle));
    const physicalPosition = mirrorPoint(worldPoint(robot.tool, point(0, 0.08, 0)));
    const physicalRotation = mirrorRotation(robot.tool.body.rotation());
    const positionError = mathDistance(ideal.position, physicalPosition);
    const orientationError =
        mathQuaternionAngle(ideal.rotation, physicalRotation) / DEG;
    syncPose(robot.fk.marker, robot.fk.axes, ideal, robot.fk.trail);
    robot.fk.error = { position: positionError, orientation: orientationError };
    const euler = toEulerAngles(ideal.rotation);
    document.getElementById('fk-position').textContent =
        formatVector(ideal.position);
    document.getElementById('physics-position').textContent =
        formatVector(physicalPosition);
    document.getElementById('fk-orientation').textContent =
        [euler.x, euler.y, euler.z].map(function (value) {
            return value.toFixed(2);
        }).join(' / ') + ' deg';
    document.getElementById('position-error').textContent =
        (positionError * 1000).toFixed(2) + ' mm';
    document.getElementById('orientation-error').textContent =
        orientationError.toFixed(2) + ' deg';
}

function formatVector(value) {
    return [value.x, value.y, value.z].map(function (item) {
        return item.toFixed(2);
    }).join(' / ') + ' m';
}

function applyPose(name) {
    const pose = POSES[name];
    if (!pose) throw new Error('Unknown pose preset: ' + name);
    setDemo(false);
    robot.joints.forEach(function (joint, index) {
        joint.target = pose[index];
    });
    startJointMove(pose);
    syncTargetControls();
}

function setDemo(enabled) {
    autoDemo = enabled;
    demoTime = 0;
    motion = null;
    for (const joint of robot.joints) joint.targetRate = 0;
    document.getElementById('demo').checked = enabled;
    document.getElementById('pose').disabled = enabled;
    for (const joint of robot.joints) {
        document.getElementById(joint.spec.name + '-target').disabled = enabled;
    }
}

function setAxes(visible) {
    for (const axis of robot.axes) {
        axis.entity.getSceneGraph().isVisible = visible;
    }
    document.getElementById('axes').checked = visible;
}

function setPhysicsShapes(visible) {
    for (const overlay of robot.overlays) {
        overlay.entity.getSceneGraph().isVisible = visible;
    }
    floorOverlay.getSceneGraph().isVisible = visible;
    document.getElementById('shapes').checked = visible;
}

function setFrameAxes(visible) {
    robot.fk.axes.visible = visible;
    for (const entry of robot.fk.axes.entries) {
        entry.entity.getSceneGraph().isVisible = visible;
    }
    document.getElementById('fk-axes').checked = visible;
}

function syncTargetControls() {
    for (const joint of robot.joints) {
        document.getElementById(joint.spec.name + '-target').value =
            joint.target;
    }
}

function resetSimulation() {
    const previous = robot?.visualEntities || [];
    app.renderPass.clearEntities();
    disposeEntities(app.engine, previous);
    world?.free();
    loop.reset();
    demoTime = 0;
    autoDemo = false;
    motion = null;
    createPhysicsWorld();
    syncControls();
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    world.gravity = { x: 0, y: GRAVITY, z: 0 };
    document.getElementById('pose').value = 'home';
    document.getElementById('fk-axes').checked = true;
    document.getElementById('trail').checked = true;
    setFrameAxes(true);
    robot.fk.trail.setVisible(true);
    setAxes(true);
    setPhysicsShapes(true);
    setDemo(true);
    for (const joint of robot.joints) {
        document.getElementById(joint.spec.name + '-torque').value =
            joint.torque;
        document.getElementById(joint.spec.name + '-torque-value').textContent =
            joint.torque + ' N m';
    }
    syncTargetControls();
    updateReadouts();
    stage.resetCamera();
}

function setupControls() {
    const container = document.getElementById('joints');
    for (const spec of JOINT_SPECS) {
        const section = document.createElement('section');
        section.className = 'joint';
        section.innerHTML = '<h2 style="color:' + spec.color + '">' + spec.name +
            ' / ' + spec.label + '</h2>' +
            '<label for="' + spec.name + '-target">' + spec.name +
            ' target angle <output id="' + spec.name +
            '-target-value"></output></label>' +
            '<input id="' + spec.name + '-target" type="range" min="' +
            spec.min + '" max="' + spec.max + '" step="1">' +
            '<div class="reading">Current angle <output id="' + spec.name +
            '-current"></output></div>' +
            '<label for="' + spec.name + '-torque">' + spec.name +
            ' max torque <output id="' + spec.name +
            '-torque-value"></output></label>' +
            '<input id="' + spec.name + '-torque" type="range" min="0" ' +
            'max="150" step="1">';
        container.appendChild(section);
        document.getElementById(spec.name + '-target').addEventListener(
            'input', function (event) {
                const joint = robot.joints.find(function (entry) {
                    return entry.spec.name === spec.name;
                });
                joint.target = Number(event.target.value);
                motion = null;
                document.getElementById('pose').value = '';
            });
        document.getElementById(spec.name + '-torque').addEventListener(
            'input', function (event) {
                const joint = robot.joints.find(function (entry) {
                    return entry.spec.name === spec.name;
                });
                joint.torque = Number(event.target.value);
                joint.joint.setMotorMaxForce(joint.torque);
                document.getElementById(spec.name +
                    '-torque-value').textContent = joint.torque + ' N m';
            });
    }
    document.getElementById('pose').addEventListener(
        'change', function (event) {
            if (event.target.value) applyPose(event.target.value);
        });
    document.getElementById('gravity').addEventListener(
        'change', function (event) {
            world.gravity = {
                x: 0, y: event.target.checked ? GRAVITY : 0, z: 0
            };
        });
    document.getElementById('demo').addEventListener(
        'change', function (event) { setDemo(event.target.checked); });
    document.getElementById('axes').addEventListener(
        'change', function (event) { setAxes(event.target.checked); });
    document.getElementById('shapes').addEventListener(
        'change', function (event) {
            setPhysicsShapes(event.target.checked);
        });
    document.getElementById('fk-axes').addEventListener(
        'change', function (event) {
            setFrameAxes(event.target.checked);
        });
    document.getElementById('trail').addEventListener(
        'change', function (event) {
            robot.fk.trail.setVisible(event.target.checked);
        });
    document.getElementById('reset').addEventListener(
        'click', resetSimulation);
    syncControls();
}

function counts() {
    return {
        bodies: world.bodies.len(),
        colliders: world.colliders.len(),
        impulseJoints: world.impulseJoints.len(),
        joints: robot.joints.length,
        renderEntities: staticEntities.length + robot.visualEntities.length
    };
}

window.sample = {
    TIME_STEP,
    GRAVITY,
    JOINT_SPECS,
    POSES,
    RobotKinematics,
    RHODONITE_VERSION,
    RAPIER_VERSION,
    RAPIER_URL,
    Rn,
    get app() { return app; },
    get stage() { return stage; },
    get world() { return world; },
    get robot() { return robot; },
    get autoDemo() { return autoDemo; },
    get demoTime() { return demoTime; },
    get motion() { return motion; },
    get initialized() { return initialized; },
    get renderer() { return app.renderer; },
    applyPose,
    getJointAngle,
    jointAnchorGap,
    updateMotors,
    stepPhysics,
    setDemo,
    setAxes,
    setPhysicsShapes,
    setFrameAxes,
    updateReadouts,
    resetSimulation,
    counts,
    advanceFixed(seconds, inspect) {
        const ticks = Math.round(seconds / TIME_STEP);
        for (let index = 0; index < ticks; index++) {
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
    stage = createStage(app, canvas, { radius: 5.6, target: [0, 1.35, 0] });
    createMaterials();
    createStaticScene();
    createPhysicsWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    setupControls();
    initialized = true;
    app.engine.startRenderLoop(function (time) {
        if (lastFrameTime === 0) lastFrameTime = time;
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
