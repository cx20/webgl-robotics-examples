import * as pc from 'playcanvas';
import {
    AMMO_URLS, PLAYCANVAS_VERSION, FixedStepLoop, alignFromY, configurePhysics,
    createApp, createBoxBody, createCylinderBody, createFixed, createHinge,
    createShapeOverlay, destroyEntity, destroyMaterial, loadAmmo, material
} from '../ammo-common.js?v=20261201w';

const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const JOINT_SPECS = [
    { name: 'J1', label: 'Base yaw', min: -150, max: 150, home: 0, torque: 100, speed: 45, color: '#387ace' },
    { name: 'J2', label: 'Shoulder pitch', min: -80, max: 80, home: -25, torque: 90, speed: 45, color: '#e89538' },
    { name: 'J3', label: 'Elbow pitch', min: -135, max: 135, home: 60, torque: 45, speed: 45, color: '#20a69a' }
];
// Joint axes. The scene mirrors Z against the left-handed Babylon.js sample,
// so a yaw about -Y here is the yaw about +Y there, a pitch about Z stays a
// pitch about Z, and the arm takes the same pose at the same angles.
const YAW_AXIS = new pc.Vec3(0, -1, 0);
const PITCH_AXIS = new pc.Vec3(0, 0, 1);
const DEMO_AMPLITUDES = [85, 25, 35];
const DEMO_FREQUENCIES = [0.35, 0.5, 0.65];
// The Babylon.js ArcRotateCamera (alpha -PI / 2.5, beta PI / 2.8, radius 5.2)
// with Z mirrored: yaw = atan2(cos alpha, -sin alpha), elevation = 90 deg - beta.
const CAMERA_YAW = 18;
const CAMERA_ELEVATION = 90 - 180 / 2.8;
const CAMERA_RADIUS = 5.2;
const JOINT_GAIN = 16;
const JOINT_MAX_SPEED = 2.5;
const FOLLOW_RATE = 6;
const FOLLOW_ACCELERATION = 13;
const GRAVITY = -9.81;
const canvas = document.getElementById('c');
let app;
let device;
let camera;
let orbitCamera;
let robot;
let autoDemo = false;
let demoTime = 0;
let loop;
let manualMode = false;
let floor;
let floorOverlay;
let gridRoot;
let resizeObserver;
const materials = {};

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

function add(a, b) {
    return new pc.Vec3(a.x + b.x, a.y + b.y, a.z + b.z);
}

function rotate(vector, rotation) {
    return rotation.clone().transformVector(vector);
}

function localPoint(position, body) {
    return body.getRotation().clone().invert().transformVector(
        position.clone().sub(body.getPosition()));
}

function quaternion(axis, degrees) {
    return new pc.Quat().setFromAxisAngle(axis, degrees);
}

function createMaterials() {
    materials.floor = material(device, '#8c96a3');
    materials.base = material(device, '#48576b');
    materials.j1 = material(device, '#387ace');
    materials.j2 = material(device, '#e89538');
    materials.j3 = material(device, '#20a69a');
    materials.tool = material(device, '#7c63b6');
    materials.cover = material(device, '#d4dce6');
    materials.shape = material(device, '#ffffff', { wireframe: true });
    materials.grid = material(device, '#a3b1c2');
}

function createGrid() {
    gridRoot = new pc.Entity('grid');
    app.root.addChild(gridRoot);
    for (let index = -6; index <= 6; index++) {
        const xLine = new pc.Entity('grid-x-' + index);
        xLine.addComponent('render', { type: 'box', material: materials.grid });
        xLine.setLocalScale(0.008, 0.004, 12);
        xLine.setPosition(index, 0.002, 0);
        gridRoot.addChild(xLine);
        const zLine = new pc.Entity('grid-z-' + index);
        zLine.addComponent('render', { type: 'box', material: materials.grid });
        zLine.setLocalScale(12, 0.004, 0.008);
        zLine.setPosition(0, 0.002, index);
        gridRoot.addChild(zLine);
    }
}

function createStage() {
    app.scene.ambientLight = new pc.Color(0.42, 0.42, 0.42);
    const light = new pc.Entity('sun');
    light.addComponent('light', {
        type: 'directional',
        color: new pc.Color(1, 1, 1),
        intensity: 0.9,
        castShadows: true,
        shadowBias: 0.2,
        shadowDistance: 12,
        normalOffsetBias: 0.03,
        shadowResolution: 1024
    });
    light.setEulerAngles(45, 30, 0);
    app.root.addChild(light);
    camera = new pc.Entity('camera');
    camera.addComponent('camera', {
        clearColor: new pc.Color(0.97, 0.98, 0.99, 1),
        farClip: 100
    });
    app.root.addChild(camera);
    const target = new pc.Vec3(0, 1.25, 0);
    camera.setPosition(0, 3.0, 5.2);
    camera.lookAt(target);
    orbitCamera = setupOrbitCamera(target);
    floor = createBoxBody(app, app.root, {
        name: 'floor',
        size: new pc.Vec3(12, 0.10, 12),
        position: new pc.Vec3(0, -0.05, 0),
        mass: 0,
        friction: 0.8,
        material: materials.floor,
        castShadows: false
    });
    floor.rigidbody.enabled = true;
    floorOverlay = createShapeOverlay(app, app.root, {
        name: 'floor-shape',
        type: 'box',
        material: materials.shape,
        scale: new pc.Vec3(12, 0.10, 12)
    });
    floorOverlay.setPosition(0, -0.05, 0);
    createGrid();
}

function setupOrbitCamera(target) {
    let yaw = CAMERA_YAW;
    let elevation = CAMERA_ELEVATION;
    let radius = CAMERA_RADIUS;
    let dragging = false;
    let previousX = 0;
    let previousY = 0;
    const update = function () {
        const pitch = elevation * DEG;
        const azimuth = yaw * DEG;
        camera.setPosition(
            target.x + radius * Math.sin(azimuth) * Math.cos(pitch),
            target.y + radius * Math.sin(pitch),
            target.z + radius * Math.cos(azimuth) * Math.cos(pitch));
        camera.lookAt(target);
    };
    canvas.addEventListener('pointerdown', function (event) {
        dragging = true;
        previousX = event.clientX;
        previousY = event.clientY;
        canvas.setPointerCapture(event.pointerId);
    });
    canvas.addEventListener('pointermove', function (event) {
        if (!dragging) {
            return;
        }
        yaw -= (event.clientX - previousX) * 0.35;
        elevation = clamp(elevation + (event.clientY - previousY) * 0.2, -5, 80);
        previousX = event.clientX;
        previousY = event.clientY;
        update();
    });
    canvas.addEventListener('pointerup', function () { dragging = false; });
    canvas.addEventListener('pointercancel', function () { dragging = false; });
    canvas.addEventListener('wheel', function (event) {
        event.preventDefault();
        radius = clamp(radius * Math.exp(event.deltaY * 0.001), 2.5, 12);
        update();
    }, { passive: false });
    update();
    return {
        reset: function () {
            yaw = CAMERA_YAW;
            elevation = CAMERA_ELEVATION;
            radius = CAMERA_RADIUS;
            update();
        }
    };
}

function createAxis(root, name, parent, pivot, localAxis, axisMaterial) {
    const axis = new pc.Entity(name);
    axis.addComponent('render', {
        type: 'cylinder',
        material: axisMaterial
    });
    axis.setLocalScale(0.015, 0.96, 0.015);
    root.addChild(axis);
    return {
        entity: axis,
        parent: parent,
        pivotLocal: localPoint(pivot, parent),
        axisLocal: parent.getRotation().clone().invert().transformVector(localAxis)
    };
}

function createRobot() {
    const root = new pc.Entity('robot');
    app.root.addChild(root);
    const links = [];
    const joints = [];
    const overlays = [];
    const axes = [];
    const covers = [];
    const jointEntities = [];
    const identity = new pc.Quat();
    const shoulder = new pc.Vec3(0, 0.60, 0);
    const upperRotation = quaternion(PITCH_AXIS, JOINT_SPECS[1].home);
    const foreRotation = quaternion(
        PITCH_AXIS, JOINT_SPECS[1].home + JOINT_SPECS[2].home);
    const elbow = add(shoulder, rotate(new pc.Vec3(0, 1.20, 0), upperRotation));
    const wrist = add(elbow, rotate(new pc.Vec3(0, 1.00, 0), foreRotation));

    function addOverlay(entity, name, type, scale) {
        const overlay = createShapeOverlay(app, root, {
            name: name,
            type: type,
            scale: scale,
            material: materials.shape
        });
        overlays.push({ entity: overlay, source: entity });
        return overlay;
    }

    const base = createBoxBody(app, root, {
        name: 'base',
        size: new pc.Vec3(0.85, 0.30, 0.85),
        position: new pc.Vec3(0, 0.15, 0),
        mass: 0,
        material: materials.base,
        friction: 0.8
    });
    links.push(base);
    const turntable = createCylinderBody(app, root, {
        name: 'rotating-base',
        radius: 0.28,
        height: 0.24,
        position: new pc.Vec3(0, 0.42, 0),
        mass: 3,
        material: materials.j1
    });
    links.push(turntable);
    const upper = createBoxBody(app, root, {
        name: 'upper-arm',
        size: new pc.Vec3(0.20, 1.20, 0.24),
        position: add(shoulder, rotate(new pc.Vec3(0, 0.60, 0), upperRotation)),
        rotation: upperRotation,
        mass: 2,
        material: materials.j2
    });
    links.push(upper);
    const fore = createBoxBody(app, root, {
        name: 'forearm',
        size: new pc.Vec3(0.16, 1.00, 0.20),
        position: add(elbow, rotate(new pc.Vec3(0, 0.50, 0), foreRotation)),
        rotation: foreRotation,
        mass: 1.5,
        material: materials.j3
    });
    links.push(fore);
    const tool = createBoxBody(app, root, {
        name: 'end-effector',
        size: new pc.Vec3(0.30, 0.20, 0.25),
        position: add(wrist, rotate(new pc.Vec3(0, 0.10, 0), foreRotation)),
        rotation: foreRotation,
        mass: 0.5,
        material: materials.tool
    });
    links.push(tool);

    function cover(name, body, pivot, localAxis, colorMaterial) {
        const entity = new pc.Entity(name);
        entity.addComponent('render', { type: 'cylinder', material: colorMaterial });
        entity.setLocalScale(0.30, 0.32, 0.30);
        root.addChild(entity);
        entity.render.castShadows = true;
        covers.push({
            entity: entity,
            parent: body,
            pivotLocal: localPoint(pivot, body),
            axisLocal: body.getRotation().clone().invert().transformVector(localAxis)
        });
    }

    function joint(spec, parent, child, pivot, axis, euler) {
        const jointEntity = createHinge(root, {
            name: spec.name + '-hinge',
            position: pivot,
            rotation: new pc.Quat().setFromEulerAngles(euler.x, euler.y, euler.z),
            entityA: child,
            entityB: parent,
            limitMin: spec.min - spec.home,
            limitMax: spec.max - spec.home,
            maxMotorForce: spec.torque
        });
        jointEntities.push(jointEntity);
        axes.push(createAxis(
            root, spec.name + '-axis', parent, pivot, axis,
            materials[spec.name.toLowerCase()]));
        const record = {
            spec: spec,
            entity: jointEntity,
            parent: parent,
            child: child,
            pivot: pivot,
            target: spec.home,
            targetRate: 0,
            command: spec.home,
            commandRate: 0,
            torque: spec.torque,
            anchorA: localPoint(pivot, child),
            anchorB: localPoint(pivot, parent)
        };
        joints.push(record);
        return record;
    }

    // A hinge turns about the X axis of its frame: these Euler angles turn
    // that axis onto YAW_AXIS and PITCH_AXIS.
    joint(JOINT_SPECS[0], base, turntable,
        new pc.Vec3(0, 0.30, 0), YAW_AXIS, new pc.Vec3(0, 0, -90));
    joint(JOINT_SPECS[1], turntable, upper,
        shoulder, PITCH_AXIS, new pc.Vec3(0, -90, 0));
    joint(JOINT_SPECS[2], upper, fore,
        elbow, PITCH_AXIS, new pc.Vec3(0, -90, 0));
    const fixed = createFixed(root, {
        name: 'tool-fixed',
        position: wrist,
        rotation: foreRotation,
        entityA: tool,
        entityB: fore
    });
    jointEntities.push(fixed);
    cover('J2-cover', upper, shoulder, PITCH_AXIS, materials.cover);
    cover('J3-cover', fore, elbow, PITCH_AXIS, materials.cover);

    addOverlay(base, 'base-shape', 'box', new pc.Vec3(0.85, 0.30, 0.85));
    addOverlay(turntable, 'rotating-base-shape', 'cylinder',
        new pc.Vec3(0.56, 0.24, 0.56));
    addOverlay(upper, 'upper-arm-shape', 'box', new pc.Vec3(0.20, 1.20, 0.24));
    addOverlay(fore, 'forearm-shape', 'box', new pc.Vec3(0.16, 1.00, 0.20));
    addOverlay(tool, 'end-effector-shape', 'box', new pc.Vec3(0.30, 0.20, 0.25));
    return {
        root: root,
        bodies: links,
        joints: joints,
        jointEntities: jointEntities,
        overlays: overlays,
        axes: axes,
        covers: covers
    };
}

function getJointAngle(joint) {
    const constraint = joint.entity.joint.constraint;
    if (!constraint) {
        return joint.spec.home;
    }
    let angle = joint.spec.home + constraint.getHingeAngle() / DEG;
    const center = (joint.spec.min + joint.spec.max) * 0.5;
    while (angle > center + 180) {
        angle -= 360;
    }
    while (angle < center - 180) {
        angle += 360;
    }
    return angle;
}

function jointAnchorGap(joint) {
    const pointA = joint.child.getPosition().add(
        joint.child.getRotation().transformVector(joint.anchorA));
    const pointB = joint.parent.getPosition().add(
        joint.parent.getRotation().transformVector(joint.anchorB));
    return pointA.distance(pointB);
}

function followTarget(joint, dt) {
    const speed = joint.spec.speed;
    const acceleration = clamp(
        FOLLOW_RATE * FOLLOW_RATE * (joint.target - joint.command) +
        2 * FOLLOW_RATE * (joint.targetRate - joint.commandRate),
        -FOLLOW_ACCELERATION * speed, FOLLOW_ACCELERATION * speed);
    joint.commandRate = clamp(joint.commandRate + acceleration * dt, -speed, speed);
    joint.command += joint.commandRate * dt;
}

function updateMotors(dt) {
    if (autoDemo) {
        demoTime += dt;
        robot.joints.forEach(function (joint, index) {
            const phase = demoTime * DEMO_FREQUENCIES[index];
            joint.target = joint.spec.home + DEMO_AMPLITUDES[index] * Math.sin(phase);
            joint.targetRate = DEMO_AMPLITUDES[index] *
                DEMO_FREQUENCIES[index] * Math.cos(phase);
        });
    }
    for (const joint of robot.joints) {
        joint.target = clamp(joint.target, joint.spec.min, joint.spec.max);
        followTarget(joint, dt);
        const commandRate = joint.commandRate;
        const angleError = joint.command - getJointAngle(joint);
        joint.entity.joint.motorSpeed = clamp(
            commandRate + JOINT_GAIN * angleError,
            -JOINT_MAX_SPEED / DEG, JOINT_MAX_SPEED / DEG);
        joint.entity.joint.maxMotorForce = joint.torque;
    }
}

function stepPhysics(dt) {
    updateMotors(dt);
    app.systems.rigidbody.step(dt);
}

function syncPhysicsVisuals() {
    for (const overlay of robot.overlays) {
        overlay.entity.setPosition(overlay.source.getPosition());
        overlay.entity.setRotation(overlay.source.getRotation());
    }
    for (const axis of robot.axes) {
        const pivot = axis.parent.getPosition().add(
            axis.parent.getRotation().transformVector(axis.pivotLocal));
        const direction = axis.parent.getRotation().transformVector(axis.axisLocal);
        axis.entity.setPosition(pivot);
        axis.entity.setRotation(alignFromY(direction));
    }
    for (const cover of robot.covers) {
        const pivot = cover.parent.getPosition().add(
            cover.parent.getRotation().transformVector(cover.pivotLocal));
        const direction = cover.parent.getRotation().transformVector(cover.axisLocal);
        cover.entity.setPosition(pivot);
        cover.entity.setRotation(alignFromY(direction));
    }
}

function updateReadouts() {
    for (const joint of robot.joints) {
        const angle = getJointAngle(joint);
        if (!Number.isFinite(angle)) {
            reportError(new Error('Non-finite physics state. Reload the page to restart.'));
            return;
        }
        const name = joint.spec.name;
        document.getElementById(name + '-current').textContent = angle.toFixed(1) + ' deg';
        document.getElementById(name + '-target-value').textContent =
            joint.target.toFixed(1) + ' deg';
        if (autoDemo) {
            document.getElementById(name + '-target').value = joint.target;
        }
    }
}

function setDemo(enabled) {
    autoDemo = enabled;
    demoTime = 0;
    for (const joint of robot.joints) {
        joint.targetRate = 0;
    }
    document.getElementById('demo').checked = enabled;
    for (const joint of robot.joints) {
        document.getElementById(joint.spec.name + '-target').disabled = enabled;
    }
}

function setPhysicsShapes(visible) {
    floorOverlay.enabled = visible;
    robot.overlays.forEach(function (overlay) { overlay.entity.enabled = visible; });
    document.getElementById('shapes').checked = visible;
}

function setAxes(visible) {
    robot.axes.forEach(function (axis) { axis.entity.enabled = visible; });
    document.getElementById('axes').checked = visible;
}

function resizeCanvas() {
    const bounds = canvas.parentElement.getBoundingClientRect();
    app.resizeCanvas(Math.round(bounds.width), Math.round(bounds.height));
}

function createWorld() {
    robot = createRobot();
    syncPhysicsVisuals();
}

function resetSimulation() {
    destroyEntity(robot.root);
    orbitCamera.reset();
    demoTime = 0;
    autoDemo = false;
    loop.reset();
    createWorld();
    syncControls();
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    app.systems.rigidbody.gravity.set(0, GRAVITY, 0);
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
        document.getElementById(spec.name + '-target').addEventListener('input', function (event) {
            robot.joints.find(function (joint) { return joint.spec.name === spec.name; })
                .target = Number(event.target.value);
        });
        document.getElementById(spec.name + '-torque').addEventListener('input', function (event) {
            const joint = robot.joints.find(function (item) { return item.spec.name === spec.name; });
            joint.torque = Number(event.target.value);
            joint.entity.joint.maxMotorForce = joint.torque;
            document.getElementById(spec.name + '-torque-value').textContent =
                joint.torque + ' N m';
        });
    }
    document.getElementById('gravity').addEventListener('change', function (event) {
        app.systems.rigidbody.gravity.set(0, event.target.checked ? GRAVITY : 0, 0);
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
        bodies: Object.keys(app.systems.rigidbody.store).length,
        collisions: Object.keys(app.systems.collision.store).length,
        overlays: robot.overlays.length + 1,
        joints: Object.keys(app.systems.joint.store).length,
        renderComponents: app.root.findComponents('render').length
    };
}

window.sample = {
    TIME_STEP: TIME_STEP,
    GRAVITY: GRAVITY,
    JOINT_SPECS: JOINT_SPECS,
    AMMO_URLS: AMMO_URLS,
    PLAYCANVAS_VERSION: PLAYCANVAS_VERSION,
    get app() { return app; },
    get robot() { return robot; },
    get autoDemo() { return autoDemo; },
    get demoTime() { return demoTime; },
    get device() { return device; },
    getJointAngle: getJointAngle,
    jointAnchorGap: jointAnchorGap,
    setDemo: setDemo,
    setPhysicsShapes: setPhysicsShapes,
    resetSimulation: resetSimulation,
    updateMotors: updateMotors,
    counts: counts,
    advanceFrame: function (milliseconds) {
        loop.advance(milliseconds / 1000);
        syncPhysicsVisuals();
        updateReadouts();
    },
    advanceFixed: function (seconds, inspect) {
        const steps = Math.round(seconds / TIME_STEP);
        for (let index = 0; index < steps; index++) {
            stepPhysics(TIME_STEP);
            if (inspect) {
                inspect();
            }
        }
        syncPhysicsVisuals();
        updateReadouts();
    },
    stopLoop: function () { manualMode = true; loop.stop(); },
    startLoop: function () { manualMode = false; loop.start(); }
};

async function init() {
    await loadAmmo();
    const renderer = new URLSearchParams(location.search).get('renderer') || 'auto';
    const graphics = await createApp(canvas, renderer);
    app = graphics.app;
    device = graphics.device;
    app.start();
    configurePhysics(app, TIME_STEP);
    createMaterials();
    createStage();
    createWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    app.on('update', function (dt) {
        if (!manualMode) {
            loop.advance(dt);
        }
        syncPhysicsVisuals();
        updateReadouts();
    });
    resizeCanvas();
    resizeObserver = new ResizeObserver(resizeCanvas);
    resizeObserver.observe(canvas.parentElement);
    window.addEventListener('resize', resizeCanvas);
    app.on('destroy', function () {
        resizeObserver.disconnect();
        window.removeEventListener('resize', resizeCanvas);
        for (const value of Object.values(materials)) {
            destroyMaterial(value);
        }
    });
    setupControls();
    document.getElementById('status').textContent =
        (device.isWebGPU ? 'WebGPU' : 'WebGL 2') +
        ' | PlayCanvas ' + PLAYCANVAS_VERSION +
        ' | Ammo.js | Physics: 240 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
