import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    DEG, GRAVITY, RHODONITE_VERSION, RAPIER_VERSION, RAPIER_URL, FixedStepLoop,
    addVector, createApp, createFixed, createHinge, createMaterial, createMesh,
    createRigidBody, createStage, disposeEntities, jointAnchorGap, jointAngle,
    loadRapier, localAxis, localPoint, mirrorAxis, mirrorPoint, mirrorRotation,
    normalizeVector, quaternionFromAxis,
    quaternionMultiply, refreshEntities, render, rotateVector, setEntityPose
} from '../rhodonite-rapier-common.js?v=20261211a';

const TIME_STEP = 1 / 240;
const JOINT_SPECS = [
    { name: 'J1', label: 'Base yaw', min: -150, max: 150, home: 0, torque: 100, speed: 45, axis: { x: 0, y: 1, z: 0 }, color: '#387ace' },
    { name: 'J2', label: 'Shoulder pitch', min: -80, max: 80, home: -25, torque: 90, speed: 45, axis: { x: 0, y: 0, z: 1 }, color: '#e89538' },
    { name: 'J3', label: 'Elbow pitch', min: -135, max: 135, home: 60, torque: 45, speed: 45, axis: { x: 0, y: 0, z: 1 }, color: '#20a69a' }
];
const DEMO_AMPLITUDES = [85, 25, 35];
const DEMO_FREQUENCIES = [0.35, 0.5, 0.65];
const JOINT_GAIN = 50;
const JOINT_MAX_SPEED = 2.5;
const MOTOR_DAMPING = 2000;
const FOLLOW_RATE = 6;
const FOLLOW_ACCELERATION = 13;
const canvas = document.getElementById('c');
let app;
let stage;
let materials;
let world;
let floorBody;
let robot;
let loop;
let autoDemo = false;
let demoTime = 0;
let manualMode = false;
let lastFrameTime = 0;
const staticEntities = [];
let floorOverlay;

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

function quaternionAlignFromY(direction) {
    const normalized = normalizeVector(direction);
    const up = { x: 0, y: 1, z: 0 };
    const axis = {
        x: up.y * normalized.z - up.z * normalized.y,
        y: up.z * normalized.x - up.x * normalized.z,
        z: up.x * normalized.y - up.y * normalized.x
    };
    const length = Math.hypot(axis.x, axis.y, axis.z);
    if (length < 1e-6) {
        return quaternionFromAxis({ x: 1, y: 0, z: 0 },
            normalized.y < 0 ? 180 : 0);
    }
    const angle = Math.acos(clamp(
        up.x * normalized.x + up.y * normalized.y + up.z * normalized.z,
        -1, 1)) / DEG;
    return quaternionFromAxis({
        x: axis.x / length, y: axis.y / length, z: axis.z / length
    }, angle);
}

function point(x, y, z) {
    return { x, y, z };
}

function createMaterials() {
    materials = {
        floor: createMaterial(app.engine, '#e2e8f0', { shadow: true }),
        base: createMaterial(app.engine, '#48576b'),
        j1: createMaterial(app.engine, '#387ace'),
        j2: createMaterial(app.engine, '#e89538'),
        j3: createMaterial(app.engine, '#20a69a'),
        tool: createMaterial(app.engine, '#7c63b6'),
        cover: createMaterial(app.engine, '#d4dce6'),
        shape: createMaterial(app.engine, '#ff2bd6', { wireframe: true }),
        grid: createMaterial(app.engine, '#bac7d8', { lighting: false }),
        shadow: createMaterial(app.engine, '#26384c', {
            opacity: 0.12, lighting: false
        })
    };
}

function createStaticScene() {
    const floor = createMesh(app.engine, {
        type: 'box',
        size: point(12, 0.10, 12),
        position: point(0, -0.05, 0),
        material: materials.floor
    });
    staticEntities.push(floor);
    // The floor is a physics shape too.
    floorOverlay = createMesh(app.engine, {
        type: 'box', size: point(12, 0.10, 12),
        position: point(0, -0.05, 0), material: materials.shape
    });
    staticEntities.push(floorOverlay);
    for (let index = -6; index <= 6; index++) {
        const xLine = createMesh(app.engine, {
            type: 'box', size: point(0.008, 0.004, 12),
            position: point(index, 0.002, 0), material: materials.grid
        });
        const zLine = createMesh(app.engine, {
            type: 'box', size: point(12, 0.004, 0.008),
            position: point(0, 0.002, index), material: materials.grid
        });
        staticEntities.push(xLine, zLine);
    }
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
    return { ...physical, mesh, options, visual: mesh };
}

function createOverlay(record, name, type, scale) {
    const entity = createMesh(app.engine, {
        type,
        size: type === 'box' ? scale : undefined,
        radius: type === 'cylinder' ? scale.x * 0.5 : undefined,
        height: type === 'cylinder' ? scale.y : undefined,
        material: materials.shape
    });
    entity.getSceneGraph().isVisible = true;
    return { entity, source: record, name };
}

function createAxisVisual(name, material, parent, pivot, axis) {
    const entity = createMesh(app.engine, {
        type: 'cylinder', radius: 0.0075, height: 0.96,
        material
    });
    return {
        entity, parent, name,
        pivotLocal: localPoint(parent.body, pivot),
        axisLocal: localAxis(parent.body, axis)
    };
}

function createCover(name, parent, pivot, axis) {
    const entity = createMesh(app.engine, {
        type: 'cylinder', radius: 0.15, height: 0.32,
        material: materials.cover
    });
    return {
        entity, parent, name,
        pivotLocal: localPoint(parent.body, pivot),
        axisLocal: localAxis(parent.body, axis)
    };
}

function syncEntity(entity, position, rotation) {
    entity.position = Rn.Vector3.fromCopy3(position.x, position.y, position.z);
    entity.rotation = Rn.Quaternion.fromCopy4(
        rotation.x, rotation.y, rotation.z, rotation.w);
}

function worldPoint(record, local) {
    return addVector(
        record.body.translation(),
        rotateVector(local, record.body.rotation()));
}

function worldDirection(record, local) {
    return rotateVector(local, record.body.rotation());
}

function createRobot() {
    const links = [];
    const joints = [];
    const visualEntities = [];
    const overlays = [];
    const axes = [];
    const covers = [];
    const shadows = [];
    const identity = { x: 0, y: 0, z: 0, w: 1 };
    const shoulder = point(0, 0.60, 0);
    const upperRotation = quaternionFromAxis(point(0, 0, 1),
        JOINT_SPECS[1].home);
    const foreRotation = quaternionFromAxis(point(0, 0, 1),
        JOINT_SPECS[1].home + JOINT_SPECS[2].home);
    const elbow = addVector(shoulder,
        rotateVector(point(0, 1.20, 0), upperRotation));
    const wrist = addVector(elbow,
        rotateVector(point(0, 1.00, 0), foreRotation));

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
            friction: options.friction ?? 0.6
        });
        links.push(record);
        visualEntities.push(record.mesh);
        return record;
    }

    const base = body('base', 'box', {
        size: point(0.85, 0.30, 0.85), position: point(0, 0.15, 0),
        mass: 0, material: materials.base, friction: 0.8
    });
    const turntable = body('rotating-base', 'cylinder', {
        radius: 0.28, height: 0.24, position: point(0, 0.42, 0),
        mass: 3, material: materials.j1
    });
    const upper = body('upper-arm', 'box', {
        size: point(0.20, 1.20, 0.24),
        position: addVector(shoulder, rotateVector(point(0, 0.60, 0), upperRotation)),
        rotation: upperRotation, mass: 2, material: materials.j2
    });
    const fore = body('forearm', 'box', {
        size: point(0.16, 1.00, 0.20),
        position: addVector(elbow, rotateVector(point(0, 0.50, 0), foreRotation)),
        rotation: foreRotation, mass: 1.5, material: materials.j3
    });
    const tool = body('end-effector', 'box', {
        size: point(0.30, 0.20, 0.25),
        position: addVector(wrist, rotateVector(point(0, 0.10, 0), foreRotation)),
        rotation: foreRotation, mass: 0.5, material: materials.tool
    });

    function addHinge(spec, parent, child, taskPivot) {
        const pivot = mirrorPoint(taskPivot);
        const axis = mirrorAxis(spec.axis);
        const value = createHinge(world, {
            bodyA: parent.body,
            bodyB: child.body,
            position: pivot,
            axis,
            limitMin: spec.min,
            limitMax: spec.max
        });
        const record = {
            spec, ...value, parent, child,
            target: spec.home, targetRate: 0,
            command: spec.home, commandRate: 0,
            torque: spec.torque,
            localAxis: localAxis(parent.body, axis),
            anchorA: localPoint(child.body, pivot),
            anchorB: localPoint(parent.body, pivot),
            pivot
        };
        joints.push(record);
        axes.push(createAxisVisual(
            spec.name + '-axis', materials[spec.name.toLowerCase()],
            parent, pivot, axis));
        return record;
    }

    addHinge(JOINT_SPECS[0], base, turntable, point(0, 0.30, 0));
    addHinge(JOINT_SPECS[1], turntable, upper, shoulder);
    addHinge(JOINT_SPECS[2], upper, fore, elbow);
    const fixed = createFixed(world, {
        bodyA: fore.body, bodyB: tool.body, position: mirrorPoint(wrist),
        rotationA: identity, rotationB: identity
    });

    covers.push(createCover('J2-cover', upper, mirrorPoint(shoulder),
        mirrorAxis(JOINT_SPECS[1].axis)));
    covers.push(createCover('J3-cover', fore, mirrorPoint(elbow),
        mirrorAxis(JOINT_SPECS[2].axis)));
    overlays.push(createOverlay(base, 'base-shape', 'box',
        point(0.85, 0.30, 0.85)));
    overlays.push(createOverlay(turntable, 'rotating-base-shape', 'cylinder',
        point(0.56, 0.24, 0.56)));
    overlays.push(createOverlay(upper, 'upper-arm-shape', 'box',
        point(0.20, 1.20, 0.24)));
    overlays.push(createOverlay(fore, 'forearm-shape', 'box',
        point(0.16, 1.00, 0.20)));
    overlays.push(createOverlay(tool, 'end-effector-shape', 'box',
        point(0.30, 0.20, 0.25)));
    for (const record of links) {
        const shadow = createMesh(app.engine, {
            type: 'sphere', radius: 0.5, material: materials.shadow,
            position: point(record.body.translation().x, 0.003,
                record.body.translation().z)
        });
        shadow.scale = Rn.Vector3.fromCopy3(
            record.options.type === 'cylinder' ? record.options.radius :
                record.options.size.x * 0.65,
            0.012,
            record.options.type === 'cylinder' ? record.options.radius :
                record.options.size.z * 0.65);
        shadows.push({ entity: shadow, source: record });
    }
    for (const overlay of overlays) visualEntities.push(overlay.entity);
    for (const axis of axes) visualEntities.push(axis.entity);
    for (const cover of covers) visualEntities.push(cover.entity);
    for (const shadow of shadows) visualEntities.push(shadow.entity);
    return {
        links, bodies: links, joints, fixed,
        visualEntities, overlays, axes, covers, shadows
    };
}

function createPhysicsWorld() {
    world = new RAPIER.World({ x: 0, y: GRAVITY, z: 0 });
    world.timestep = TIME_STEP;
    world.integrationParameters.numSolverIterations = 16;
    world.integrationParameters.numInternalPgsIterations = 2;
    floorBody = createRigidBody(world, {
        type: 'box', size: point(12, 0.10, 12),
        position: point(0, -0.05, 0), rotation: { x: 0, y: 0, z: 0, w: 1 },
        mass: 0, friction: 0.8
    });
    robot = createRobot();
    refreshEntities(app, staticEntities.concat(robot.visualEntities));
    syncVisuals();
}

function followTarget(joint, dt) {
    const speed = joint.spec.speed;
    const acceleration = clamp(
        FOLLOW_RATE * FOLLOW_RATE * (joint.target - joint.command) +
        2 * FOLLOW_RATE * (joint.targetRate - joint.commandRate),
        -FOLLOW_ACCELERATION * speed, FOLLOW_ACCELERATION * speed);
    joint.commandRate = clamp(
        joint.commandRate + acceleration * dt, -speed, speed);
    joint.command += joint.commandRate * dt;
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
        followTarget(joint, dt);
        const targetVelocity = clamp(
            joint.commandRate * DEG +
                JOINT_GAIN * (joint.command - jointAngle(joint)) * DEG,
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
    if (!robot) {
        return;
    }
    for (const record of robot.bodies) {
        setEntityPose(record.mesh, record.body);
    }
    for (const overlay of robot.overlays) {
        setEntityPose(overlay.entity, overlay.source.body);
    }
    for (const axis of robot.axes) {
        const pivot = worldPoint(axis.parent, axis.pivotLocal);
        const direction = worldDirection(axis.parent, axis.axisLocal);
        const rotation = quaternionAlignFromY(direction);
        syncEntity(axis.entity, pivot, rotation);
    }
    for (const cover of robot.covers) {
        syncEntity(
            cover.entity,
            worldPoint(cover.parent, cover.pivotLocal),
            quaternionAlignFromY(worldDirection(cover.parent, cover.axisLocal)));
    }
    for (const shadow of robot.shadows) {
        const position = shadow.source.body.translation();
        shadow.entity.position = Rn.Vector3.fromCopy3(
            position.x, 0.006, position.z);
        shadow.entity.rotation = Rn.Quaternion.fromCopy4(0, 0, 0, 1);
    }
}

function updateReadouts() {
    for (const joint of robot.joints) {
        const angle = jointAngle(joint);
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
}

function setDemo(enabled) {
    autoDemo = enabled;
    demoTime = 0;
    for (const joint of robot.joints) joint.targetRate = 0;
    document.getElementById('demo').checked = enabled;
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

function resetSimulation() {
    const previous = robot?.visualEntities || [];
    app.renderPass.clearEntities();
    disposeEntities(app.engine, previous);
    world?.free();
    loop.reset();
    createPhysicsWorld();
    syncControls();
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    world.gravity = { x: 0, y: GRAVITY, z: 0 };
    setAxes(true);
    setPhysicsShapes(true);
    setDemo(true);
    for (const joint of robot.joints) {
        const name = joint.spec.name;
        document.getElementById(name + '-target').value = joint.target;
        document.getElementById(name + '-torque').value = joint.torque;
        document.getElementById(name + '-torque-value').textContent =
            joint.torque + ' N m';
    }
    updateReadouts();
    stage.resetCamera();
}

function setupControls() {
    const container = document.getElementById('joints');
    for (const spec of JOINT_SPECS) {
        const section = document.createElement('section');
        section.className = 'joint';
        section.innerHTML = '<h2>' + spec.name + ' / ' + spec.label + '</h2>' +
            '<label for="' + spec.name + '-target">' + spec.name + ' target angle' +
            '<output id="' + spec.name + '-target-value"></output></label>' +
            '<input id="' + spec.name + '-target" type="range" min="' +
            spec.min + '" max="' + spec.max + '" step="1">' +
            '<div class="reading">Current angle <output id="' +
            spec.name + '-current"></output></div>' +
            '<label for="' + spec.name + '-torque">' + spec.name + ' max torque' +
            '<output id="' + spec.name + '-torque-value"></output></label>' +
            '<input id="' + spec.name + '-torque" type="range" min="0" max="150" step="1">';
        container.appendChild(section);
        document.getElementById(spec.name + '-target').addEventListener(
            'input', function (event) {
                robot.joints.find(function (joint) {
                    return joint.spec.name === spec.name;
                }).target = Number(event.target.value);
            });
        document.getElementById(spec.name + '-torque').addEventListener(
            'input', function (event) {
                const joint = robot.joints.find(function (item) {
                    return item.spec.name === spec.name;
                });
                joint.torque = Number(event.target.value);
                joint.joint.setMotorMaxForce(joint.torque);
                document.getElementById(spec.name + '-torque-value').textContent =
                    joint.torque + ' N m';
            });
    }
    document.getElementById('gravity').addEventListener('change', function (event) {
        world.gravity = { x: 0, y: event.target.checked ? GRAVITY : 0, z: 0 };
    });
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
    });
    document.getElementById('axes').addEventListener('change', function (event) {
        setAxes(event.target.checked);
    });
    document.getElementById('shapes').addEventListener('change', function (event) {
        setPhysicsShapes(event.target.checked);
    });
    document.getElementById('reset').addEventListener('click', resetSimulation);
    syncControls();
}

function counts() {
    return {
        bodies: world.bodies.len(),
        colliders: world.colliders.len(),
        joints: robot.joints.length,
        renderEntities: staticEntities.length + robot.visualEntities.length
    };
}

window.sample = {
    TIME_STEP,
    GRAVITY,
    JOINT_SPECS,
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
    get renderer() { return app.renderer; },
    getJointAngle: jointAngle,
    jointAnchorGap,
    setDemo,
    setAxes,
    setPhysicsShapes,
    resetSimulation,
    updateMotors,
    counts,
    advanceFixed(seconds, inspect) {
        for (let index = 0; index < Math.round(seconds / TIME_STEP); index++) {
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
    const renderer = new URLSearchParams(location.search).get('renderer') || 'auto';
    app = await createApp(canvas, renderer);
    stage = createStage(app, canvas, { beta: Math.PI / 2.8, radius: 5.2, target: [0, 1.25, 0] });
    createMaterials();
    createStaticScene();
    createPhysicsWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    setupControls();
    app.engine.startRenderLoop(function (time) {
        if (lastFrameTime === 0) {
            lastFrameTime = time;
        }
        const delta = Math.min((time - lastFrameTime) / 1000, 0.1);
        lastFrameTime = time;
        if (!manualMode) {
            loop.advance(delta);
        }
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
