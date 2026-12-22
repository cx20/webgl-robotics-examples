import * as pc from 'playcanvas';
import {
    AMMO_URLS, PLAYCANVAS_VERSION, FixedStepLoop, alignFromY, configurePhysics,
    createApp, createBoxBody, createCylinderBody, createFixed, createHinge,
    createShapeOverlay, destroyEntity, destroyMaterial, loadAmmo, material
} from '../ammo-common.js?v=20261201w';
import {
    RobotKinematics, distance as mathDistance, quaternionAngle as mathQuaternionAngle,
    fromEulerAngles, toEulerAngles
} from './kinematics.js?v=20261202a';
import { InverseKinematics } from './inverse_kinematics.js?v=20261202a';

const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const GRAVITY = -9.81;
const JOINT_SPECS = [
    { name: 'J1', label: 'Base yaw', min: -150, max: 150, home: 0, torque: 100, speed: 45, color: '#387ace', axis: 'y' },
    { name: 'J2', label: 'Shoulder pitch', min: -80, max: 80, home: -25, torque: 90, speed: 40, color: '#e89538', axis: 'z' },
    { name: 'J3', label: 'Elbow pitch', min: -135, max: 135, home: 60, torque: 60, speed: 45, color: '#20a69a', axis: 'z' },
    { name: 'J4', label: 'Wrist yaw', min: -170, max: 170, home: 20, torque: 25, speed: 60, color: '#7356c5', axis: 'y' },
    { name: 'J5', label: 'Wrist pitch', min: -120, max: 120, home: 25, torque: 20, speed: 60, color: '#d14f7f', axis: 'z' },
    { name: 'J6', label: 'Wrist roll', min: -170, max: 170, home: 0, torque: 12, speed: 75, color: '#c77f16', axis: 'y' }
];
const POSES = {
    home: [0, -25, 60, 20, 25, 0],
    ready: [0, -55, 105, 0, 35, 0],
    horizontal: [35, 0, 0, 0, 0, 0],
    folded: [-75, -70, 130, 90, -100, 135],
    lift: [15, -40, 80, 0, 30, 0]
};
const DEMO_CENTER = [0, -20, 30, 20, 15, 0];
const DEMO_AMPLITUDES = [40, 12, 15, 35, 15, 40];
const DEMO_FREQUENCIES = [0.22, 0.30, 0.37, 0.43, 0.49, 0.55];
const DEMO_RAMP_SECONDS = 2;
const DEMO_APPROACH_SECONDS = 3;
const STOP_SECONDS = 0.4;
const JOINT_GAIN = 16;
const JOINT_MAX_SPEED = 1.5;
const JOINT_ACCELERATION = 2.5;
const MOVE_MIN_SECONDS = 0.4;
const HINGE_WINDOW = 80;
const HINGE_REBASE = 68;
// The Babylon.js ArcRotateCamera (alpha -PI / 2.5, beta PI / 2.9, radius 5.6)
// in the mirrored scene: yaw = atan2(cos alpha, -sin alpha), elevation =
// 90 deg - beta.
const CAMERA_YAW = 18;
const CAMERA_ELEVATION = 90 - 180 / 2.9;
const CAMERA_RADIUS = 5.6;
const TRACKING_IK = {
    maxIterations: 12,
    damping: 0.05,
    maxStepDegrees: 5,
    positionTolerance: 0.00002,
    orientationTolerance: 0.002 * DEG,
    multiStart: false
};
const PAYLOAD_SIZE = 0.36;
const NO_PAYLOAD_MASS = 0.001;
const PAYLOAD_STAGES = [
    { mass: 2, label: 'Stage 1: 2 kg light payload' },
    { mass: 5, label: 'Stage 2: 5 kg heavy payload' },
    { mass: 10, label: 'Stage 3: 10 kg overload' },
    { mass: 5, label: 'Stage 4: recovering to 5 kg' },
    { mass: 2, label: 'Stage 5: recovering to 2 kg' },
    { mass: 0, label: 'Stage 6: payload removed' }
];
const canvas = document.getElementById('c');
const materials = {};
let app;
let device;
let camera;
let orbitCamera;
let floor;
let floorOverlay;
let gridRoot;
let robot;
let loop;
let demoTime = 0;
let autoDemo = false;
let motion = null;
let targetPose;
let ikResult = null;
let physicsTicks = 0;
let demoTracing = false;
let manualGoal = false;
let payloadMass = 2;
let payloadEnabled = true;
let payloadDemoStep = -1;
let manualMode = false;
let resizeObserver;
let initialized = false;

function reportError(error) {
    console.error(error);
    const output = document.getElementById('error');
    output.textContent = 'Simulation error: ' + error.message;
    output.hidden = false;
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

function localPoint(body, point) {
    return body.getRotation().clone().invert().transformVector(
        point.clone().sub(body.getPosition()));
}

// The kinematics, the IK, the target pose, the joint angles and the numbers in
// the GUI keep the left-handed frame of the Babylon.js sample. PlayCanvas is
// right-handed, so Z is mirrored where they meet the scene, and a turn about a
// left-handed axis is the same turn about the negated, mirrored axis.
function toPcVector(value) {
    return new pc.Vec3(value.x, value.y, -value.z);
}

function toPcQuaternion(value) {
    return new pc.Quat(-value.x, -value.y, value.z, value.w);
}

function toPcAxis(value) {
    return new pc.Vec3(-value.x, -value.y, value.z);
}

function fromPcVector(value) {
    return { x: value.x, y: value.y, z: -value.z };
}

function fromPcQuaternion(value) {
    return { x: -value.x, y: -value.y, z: value.z, w: value.w };
}

function axisOf(spec) {
    return toPcAxis(spec.axis === 'y' ? { x: 0, y: 1, z: 0 } : { x: 0, y: 0, z: 1 });
}

function alignX(direction) {
    return new pc.Quat().setFromDirections(pc.Vec3.RIGHT, direction.clone().normalize());
}

function createMaterials() {
    materials.floor = material(device, '#8c96a3');
    materials.base = material(device, '#48576b');
    JOINT_SPECS.forEach(function (spec) {
        materials[spec.name] = material(device, spec.color);
    });
    materials.tool = material(device, '#65758c');
    materials.shape = material(device, '#ffffff', { wireframe: true });
    materials.grid = material(device, '#a3b1c2');
    materials.marker = material(device, '#d32955');
    materials.trail = material(device, '#d32955', { opacity: 0.55 });
    materials.axisX = material(device, '#e23b3b');
    materials.axisY = material(device, '#29a65b');
    materials.axisZ = material(device, '#3276d2');
    materials.target = material(device, '#139b64');
    materials.payload = material(device, '#d14f4f', { opacity: 0.9 });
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

function setupOrbitCamera(target) {
    let yaw = CAMERA_YAW;
    let elevation = CAMERA_ELEVATION;
    let radius = CAMERA_RADIUS;
    let dragging = false;
    let lastX = 0;
    let lastY = 0;
    const update = function () {
        const azimuth = yaw * DEG;
        const pitch = elevation * DEG;
        camera.setPosition(
            target.x + radius * Math.sin(azimuth) * Math.cos(pitch),
            target.y + radius * Math.sin(pitch),
            target.z + radius * Math.cos(azimuth) * Math.cos(pitch));
        camera.lookAt(target);
    };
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
        elevation = clamp(elevation + (event.clientY - lastY) * 0.2, -5, 80);
        lastX = event.clientX;
        lastY = event.clientY;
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
    const target = new pc.Vec3(0, 1.35, 0);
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
    floorOverlay = createShapeOverlay(app, app.root, {
        name: 'floor-shape',
        type: 'box',
        material: materials.shape,
        scale: new pc.Vec3(12, 0.10, 12)
    });
    floorOverlay.setPosition(0, -0.05, 0);
    createGrid();
}

function homeFrames() {
    const fk = RobotKinematics.forward(JOINT_SPECS.map(function (spec) { return spec.home; }));
    return {
        pivots: fk.frames.map(function (frame) { return toPcVector(frame.position); }),
        rotations: fk.frames.map(function (frame) { return toPcQuaternion(frame.rotation); })
    };
}

function createAxis(root, parent, pivot, direction, colorMaterial, name) {
    const entity = new pc.Entity(name);
    entity.addComponent('render', { type: 'cylinder', material: colorMaterial });
    entity.setLocalScale(0.014, 0.76, 0.014);
    root.addChild(entity);
    return {
        entity,
        parent,
        pivotLocal: localPoint(parent, pivot),
        directionLocal: parent.getRotation().clone().invert().transformVector(direction)
    };
}

// The frame of a pose given with toPcQuaternion. Its blue line points to -Z,
// so it shows the left-handed Z axis of the Babylon.js sample.
function createFrameAxes(root) {
    const axes = new pc.Entity('fk-axes');
    root.addChild(axes);
    [
        { name: 'x', material: materials.axisX, position: new pc.Vec3(0.11, 0, 0), rotation: new pc.Vec3(0, 0, 90) },
        { name: 'y', material: materials.axisY, position: new pc.Vec3(0, 0.11, 0), rotation: new pc.Vec3(0, 0, 0) },
        { name: 'z', material: materials.axisZ, position: new pc.Vec3(0, 0, -0.11), rotation: new pc.Vec3(90, 0, 0) }
    ].forEach(function (entry) {
        const line = new pc.Entity('fk-axis-' + entry.name);
        line.addComponent('render', { type: 'cylinder', material: entry.material });
        line.setLocalScale(0.012, 0.22, 0.012);
        line.setLocalPosition(entry.position);
        line.setLocalEulerAngles(entry.rotation);
        axes.addChild(line);
    });
    return axes;
}

function createTrail(root) {
    const points = [];
    const visible = { value: true };
    for (let index = 0; index < 100; index++) {
        const point = new pc.Entity('fk-trail-' + index);
        point.addComponent('render', { type: 'sphere', material: materials.trail });
        point.setLocalScale(0.009, 0.009, 0.009);
        point.enabled = false;
        root.addChild(point);
        points.push(point);
    }
    let next = 0;
    return {
        points,
        add: function (position) {
            const point = points[next];
            point.setPosition(position);
            point.enabled = visible.value;
            next = (next + 1) % points.length;
        },
        clear: function () {
            points.forEach(function (point) { point.enabled = false; });
            next = 0;
        },
        setVisible: function (value) {
            visible.value = value;
            points.forEach(function (point) { point.enabled = value && point.getPosition().lengthSq() > 0; });
        },
        get visible() { return visible.value; }
    };
}

function createFKVisualization(root) {
    const marker = new pc.Entity('fk-tool-marker');
    marker.addComponent('render', { type: 'sphere', material: materials.marker });
    marker.setLocalScale(0.075, 0.075, 0.075);
    root.addChild(marker);
    const axes = createFrameAxes(root);
    const trail = createTrail(root);
    const targetMarker = new pc.Entity('ik-target-marker');
    targetMarker.addComponent('render', { type: 'sphere', material: materials.target });
    targetMarker.setLocalScale(0.12, 0.12, 0.12);
    root.addChild(targetMarker);
    const targetAxes = createFrameAxes(root);
    targetAxes.name = 'ik-target-axes';
    return {
        marker, axes, trail, targetMarker, targetAxes,
        error: { position: 0, orientation: 0 }
    };
}

function createRobot() {
    const root = new pc.Entity('robot');
    app.root.addChild(root);
    const frames = homeFrames();
    const pivots = frames.pivots;
    const rotations = frames.rotations;
    const toolEnd = add(pivots[5], rotate(new pc.Vec3(0, 0.22, 0), rotations[5]));
    const bodies = [];
    const overlays = [];
    const axes = [];
    const jointEntities = [];
    const links = {};

    function box(name, size, position, rotation, mass, materialValue) {
        const entity = createBoxBody(app, root, {
            name, size, position, rotation, mass, material: materialValue,
            linearDamping: 0.06, angularDamping: 0.18
        });
        if (mass > 0) {
            entity.rigidbody.group = 4;
            entity.rigidbody.mask = 2;
        }
        bodies.push(entity);
        links[name] = entity;
        return entity;
    }

    function cylinder(name, radius, height, position, rotation, mass, materialValue) {
        const entity = createCylinderBody(app, root, {
            name, radius, height, position, rotation, mass, material: materialValue,
            linearDamping: 0.06, angularDamping: 0.18
        });
        if (mass > 0) {
            entity.rigidbody.group = 4;
            entity.rigidbody.mask = 2;
        }
        bodies.push(entity);
        links[name] = entity;
        return entity;
    }

    function centeredBox(name, size, pivot, length, rotation, mass, materialValue) {
        return box(name, size, add(pivot, rotate(new pc.Vec3(0, length / 2, 0), rotation)),
            rotation, mass, materialValue);
    }

    const base = box('base', new pc.Vec3(0.85, 0.30, 0.85),
        new pc.Vec3(0, 0.15, 0), new pc.Quat(), 0, materials.base);
    const turntable = cylinder('rotating-base', 0.28, 0.24,
        new pc.Vec3(0, 0.42, 0), rotations[0], 3, materials.J1);
    const upper = centeredBox('upper-arm', new pc.Vec3(0.20, 1.20, 0.24),
        pivots[1], 1.20, rotations[1], 2.2, materials.J2);
    const fore = centeredBox('forearm', new pc.Vec3(0.16, 1.00, 0.20),
        pivots[2], 1.00, rotations[2], 1.6, materials.J3);
    const wristYaw = cylinder('wrist-yaw-link', 0.12, 0.28,
        add(pivots[3], rotate(new pc.Vec3(0, 0.14, 0), rotations[3])),
        rotations[3], 0.9, materials.J4);
    const wristPitch = centeredBox('wrist-pitch-link', new pc.Vec3(0.22, 0.24, 0.22),
        pivots[4], 0.24, rotations[4], 0.7, materials.J5);
    const wristRoll = cylinder('wrist-roll-link', 0.11, 0.22,
        add(pivots[5], rotate(new pc.Vec3(0, 0.11, 0), rotations[5])),
        rotations[5], 0.5, materials.J6);
    const tool = box('tool', new pc.Vec3(0.30, 0.16, 0.25),
        add(toolEnd, rotate(new pc.Vec3(0, 0.08, 0), rotations[5])),
        rotations[5], 0.3, materials.tool);
    const payloadCenter = add(toolEnd, rotate(
        new pc.Vec3(0, 0.34, 0), rotations[5]));
    const payload = box('payload',
        new pc.Vec3(PAYLOAD_SIZE, PAYLOAD_SIZE, PAYLOAD_SIZE),
        payloadCenter, rotations[5],
        payloadEnabled ? payloadMass : NO_PAYLOAD_MASS, materials.payload);
    payload.rigidbody.mask = 0;
    payload.rigidbody.group = 1;
    payload.rigidbody.gravityScale = payloadEnabled ? 1 : 0;

    const joints = [];
    const parents = [base, turntable, upper, fore, wristYaw, wristPitch];
    const children = [turntable, upper, fore, wristYaw, wristPitch, wristRoll];
    JOINT_SPECS.forEach(function (spec, index) {
        const parentRotation = index === 0 ? new pc.Quat() : rotations[index - 1];
        const worldAxis = rotate(axisOf(spec), parentRotation);
        const pivot = pivots[index];
        const hinge = createHinge(root, {
            name: spec.name + '-hinge',
            position: pivot,
            rotation: alignX(worldAxis),
            entityA: children[index],
            entityB: parents[index],
            limitMin: Math.max(spec.min - spec.home, -HINGE_WINDOW),
            limitMax: Math.min(spec.max - spec.home, HINGE_WINDOW),
            maxMotorForce: spec.torque
        });
        jointEntities.push(hinge);
        const joint = {
            spec,
            entity: hinge,
            parent: parents[index],
            child: children[index],
            pivot: pivot.clone(),
            worldAxis: worldAxis.clone(),
            anchorA: localPoint(children[index], pivot),
            anchorB: localPoint(parents[index], pivot),
            axisLocal: parents[index].getRotation().clone().invert()
                .transformVector(worldAxis),
            target: spec.home,
            targetRate: 0,
            command: spec.home,
            commandRate: 0,
            torque: spec.torque,
            zeroAngle: spec.home
        };
        joints.push(joint);
        axes.push(createAxis(root, parents[index], pivot, worldAxis,
            materials[spec.name], spec.name + '-axis'));
    });
    const fixed = createFixed(root, {
        name: 'tool-fixed',
        position: toolEnd,
        rotation: rotations[5],
        entityA: tool,
        entityB: wristRoll
    });
    jointEntities.push(fixed);
    const payloadFixed = createFixed(root, {
        name: 'payload-fixed',
        position: toolEnd,
        rotation: rotations[5],
        entityA: payload,
        entityB: tool
    });
    jointEntities.push(payloadFixed);

    [
        [base, 'base-shape', 'box', new pc.Vec3(0.85, 0.30, 0.85)],
        [turntable, 'rotating-base-shape', 'cylinder', new pc.Vec3(0.56, 0.24, 0.56)],
        [upper, 'upper-shape', 'box', new pc.Vec3(0.20, 1.20, 0.24)],
        [fore, 'forearm-shape', 'box', new pc.Vec3(0.16, 1.00, 0.20)],
        [wristYaw, 'wrist-yaw-shape', 'cylinder', new pc.Vec3(0.24, 0.28, 0.24)],
        [wristPitch, 'wrist-pitch-shape', 'box', new pc.Vec3(0.22, 0.24, 0.22)],
        [wristRoll, 'wrist-roll-shape', 'cylinder', new pc.Vec3(0.22, 0.22, 0.22)],
        [tool, 'tool-shape', 'box', new pc.Vec3(0.30, 0.16, 0.25)],
        [payload, 'payload-shape', 'box',
            new pc.Vec3(PAYLOAD_SIZE, PAYLOAD_SIZE, PAYLOAD_SIZE)]
    ].forEach(function (entry) {
        const overlay = createShapeOverlay(app, root, {
            name: entry[1], type: entry[2], scale: entry[3], material: materials.shape
        });
        overlays.push({ entity: overlay, source: entry[0] });
    });
    const fk = createFKVisualization(root);
    return {
        root, bodies, joints, overlays, axes, jointEntities, links, fk, tool,
        payload
    };
}

function createWorld() {
    robot = createRobot();
    targetPose = RobotKinematics.forward(JOINT_SPECS.map(function (spec) {
        return spec.home;
    }));
    ikResult = null;
    physicsTicks = 0;
    syncVisuals();
}

function getJointAngle(joint) {
    const constraint = joint.entity.joint.constraint;
    let angle = joint.zeroAngle;
    if (constraint) {
        angle += constraint.getHingeAngle() / DEG;
    }
    const center = (joint.spec.min + joint.spec.max) * 0.5;
    while (angle > center + 180) {
        angle -= 360;
    }
    while (angle < center - 180) {
        angle += 360;
    }
    return angle;
}

function rebaseHinge(joint) {
    // Ammo's Hinge accumulator becomes singular near 90 degrees. Reframing only
    // the constraint frame preserves continuous travel; physics still moves every body.
    const constraint = joint.entity.joint.constraint;
    if (!constraint) {
        return;
    }
    const relative = constraint.getHingeAngle() / DEG;
    if (Math.abs(relative) < HINGE_REBASE) {
        return;
    }
    joint.zeroAngle = getJointAngle(joint);
    const pivot = add(joint.parent.getPosition(),
        rotate(joint.anchorB, joint.parent.getRotation()));
    const axis = rotate(joint.axisLocal, joint.parent.getRotation()).normalize();
    joint.entity.setPosition(pivot);
    joint.entity.setRotation(alignX(axis));
    joint.entity.joint.limits = new pc.Vec2(
        Math.max(joint.spec.min - joint.zeroAngle, -HINGE_WINDOW),
        Math.min(joint.spec.max - joint.zeroAngle, HINGE_WINDOW));
    joint.entity.joint.refreshFrames();
}

function jointAnchorGap(joint) {
    const a = add(joint.child.getPosition(),
        rotate(joint.anchorA, joint.child.getRotation()));
    const b = add(joint.parent.getPosition(),
        rotate(joint.anchorB, joint.parent.getRotation()));
    return a.distance(b);
}

function smootherstep(value) {
    const x = clamp(value, 0, 1);
    return x * x * x * (x * (6 * x - 15) + 10);
}

function quinticSeconds(distance, speed, acceleration) {
    return Math.max(1.875 * distance / speed,
        Math.sqrt(5.774 * distance / acceleration));
}

function commandAngles() {
    return robot.joints.map(function (joint) { return joint.command; });
}

function startJointMove(angles, seconds) {
    let duration = seconds || MOVE_MIN_SECONDS;
    if (!seconds) {
        robot.joints.forEach(function (joint, index) {
            duration = Math.max(duration, quinticSeconds(
                Math.abs(angles[index] - joint.command),
                joint.spec.speed, joint.spec.speed * JOINT_ACCELERATION));
        });
    }
    motion = {
        from: commandAngles(),
        velocity: robot.joints.map(function (joint) { return joint.commandRate; }),
        to: angles.slice(),
        duration,
        elapsed: 0
    };
}

function stopSmoothly() {
    startJointMove(robot.joints.map(function (joint) {
        return joint.command + joint.commandRate * STOP_SECONDS * 0.5;
    }), STOP_SECONDS);
}

function setTargetFromAngles(angles, synchronize) {
    const pose = RobotKinematics.forward(angles);
    targetPose = {
        position: { x: pose.position.x, y: pose.position.y, z: pose.position.z },
        rotation: { x: pose.rotation.x, y: pose.rotation.y, z: pose.rotation.z, w: pose.rotation.w }
    };
    if (synchronize !== false) {
        syncTargetPoseControls();
    }
}

function traceDemo(dt) {
    demoTime += dt;
    const fade = smootherstep(demoTime / DEMO_RAMP_SECONDS);
    const angles = robot.joints.map(function (_, index) {
        return DEMO_CENTER[index] + fade * DEMO_AMPLITUDES[index] *
            Math.sin(demoTime * DEMO_FREQUENCIES[index]);
    });
    setTargetFromAngles(angles, false);
    robot.joints.forEach(function (joint, index) {
        joint.target = angles[index];
        joint.command = angles[index];
    });
    if (physicsTicks % 10 === 0) {
        ikResult = InverseKinematics.solve(angles, targetPose,
            JOINT_SPECS, TRACKING_IK);
    }
}

function updateCommand(dt) {
    const previous = commandAngles();
    if (motion) {
        motion.elapsed = Math.min(motion.duration, motion.elapsed + dt);
        const progress = motion.elapsed / motion.duration;
        const blend = smootherstep(progress);
        const coast = motion.elapsed * (1 - progress / 2);
        robot.joints.forEach(function (joint, index) {
            const from = motion.from[index] + motion.velocity[index] * coast;
            joint.command = clamp(from + (motion.to[index] - from) * blend,
                joint.spec.min, joint.spec.max);
        });
        if (progress >= 1) {
            motion = null;
        }
    } else if (autoDemo) {
        if (!demoTracing) {
            demoTracing = true;
            demoTime = 0;
        }
        traceDemo(dt);
    }
    robot.joints.forEach(function (joint, index) {
        joint.commandRate = (joint.command - previous[index]) / dt;
    });
}

function updateMotors(dt) {
    physicsTicks++;
    if (!autoDemo && manualGoal && document.getElementById('continuous').checked &&
        physicsTicks % 10 === 0) {
        solveTarget(false);
    }
    updateCommand(dt);
    if (autoDemo && demoTracing) {
        updatePayloadDemo();
    }
    robot.joints.forEach(function (joint) {
        rebaseHinge(joint);
        const speed = joint.commandRate + JOINT_GAIN *
            (joint.command - getJointAngle(joint));
        joint.entity.joint.motorSpeed = clamp(speed,
            -JOINT_MAX_SPEED / DEG, JOINT_MAX_SPEED / DEG);
        joint.entity.joint.maxMotorForce = joint.torque;
    });
}

function stepPhysics(dt) {
    updateMotors(dt);
    app.systems.rigidbody.step(dt);
}

function updatePayloadDemo() {
    const step = Math.floor(demoTime / 6) % PAYLOAD_STAGES.length;
    if (step !== payloadDemoStep) {
        payloadDemoStep = step;
        const stage = PAYLOAD_STAGES[step];
        setPayload(stage.mass, stage.mass > 0);
        document.getElementById('demo-stage').textContent = stage.label;
    }
}

function setPayload(mass, enabled) {
    payloadMass = clamp(Number(mass), 0, 10);
    payloadEnabled = Boolean(enabled) && payloadMass > 0;
    if (robot && robot.payload) {
        robot.payload.rigidbody.mass =
            payloadEnabled ? payloadMass : NO_PAYLOAD_MASS;
        robot.payload.rigidbody.gravityScale = payloadEnabled ? 1 : 0;
        robot.payload.render.enabled = payloadEnabled;
        robot.overlays.forEach(function (overlay) {
            if (overlay.source === robot.payload) {
                overlay.entity.enabled = payloadEnabled &&
                    document.getElementById('shapes').checked;
            }
        });
    }
    document.getElementById('payload-mass').value = payloadMass;
    document.getElementById('payload-mass-value').textContent =
        payloadMass.toFixed(1) + ' kg';
    document.getElementById('payload-enabled').checked = payloadEnabled;
}

// Torque of the weight of some bodies about the axis of a joint (N m). It is
// positive when the weight turns the joint toward larger angles.
function weightTorque(joint, bodies) {
    const pivot = add(joint.parent.getPosition(),
        rotate(joint.anchorB, joint.parent.getRotation()));
    const axis = rotate(joint.axisLocal, joint.parent.getRotation()).normalize();
    return bodies.reduce(function (sum, body) {
        const radius = body.getPosition().clone().sub(pivot);
        const force = new pc.Vec3(0,
            app.systems.rigidbody.gravity.y * body.rigidbody.mass, 0);
        return sum + new pc.Vec3().cross(radius, force).dot(axis);
    }, 0);
}

function calculatePayloadTorque(joint) {
    return payloadEnabled ? weightTorque(joint, [robot.payload]) : 0;
}

// Torque of the arm's own weight: the links and the tool beyond the joint.
function calculateArmTorque(joint) {
    const beyond = robot.joints.slice(robot.joints.indexOf(joint));
    return weightTorque(joint, beyond.map(function (entry) { return entry.child; })
        .concat(robot.tool));
}

function formatTorque(value) {
    const text = value.toFixed(1);
    return Number(text) === 0 ? '0.0' : (value > 0 ? '+' : '') + text;
}

function syncVisuals() {
    robot.overlays.forEach(function (overlay) {
        overlay.entity.setPosition(overlay.source.getPosition());
        overlay.entity.setRotation(overlay.source.getRotation());
    });
    robot.axes.forEach(function (axis) {
        const pivot = add(axis.parent.getPosition(),
            axis.parent.getRotation().transformVector(axis.pivotLocal));
        const direction = axis.parent.getRotation().transformVector(axis.directionLocal);
        axis.entity.setPosition(pivot);
        axis.entity.setRotation(alignFromY(direction));
    });
}

function applyPose(name) {
    const pose = POSES[name];
    if (!pose) {
        throw new Error('Unknown pose preset: ' + name);
    }
    setDemo(false);
    setTargetFromAngles(pose);
    document.getElementById('pose').value = name;
    solveTarget(true, pose);
}

function setDemo(enabled) {
    if (enabled && commandAngles().some(function (angle, index) {
        return Math.abs(angle - DEMO_CENTER[index]) > 0.01;
    })) {
        setTargetFromAngles(DEMO_CENTER, false);
        robot.joints.forEach(function (joint, index) {
            joint.target = DEMO_CENTER[index];
        });
        startJointMove(DEMO_CENTER, DEMO_APPROACH_SECONDS);
    } else if (!enabled && autoDemo && demoTracing) {
        stopSmoothly();
    }
    autoDemo = enabled;
    demoTime = 0;
    demoTracing = false;
    manualGoal = false;
    document.getElementById('demo').checked = enabled;
    document.getElementById('pose').disabled = enabled;
    document.getElementById('solve').disabled = enabled;
    ['target-x', 'target-y', 'target-z', 'target-pitch', 'target-yaw', 'target-roll']
        .forEach(function (id) { document.getElementById(id).disabled = enabled; });
    document.getElementById('payload-mass').disabled = enabled;
    document.getElementById('payload-enabled').disabled = enabled;
}

function setPhysicsShapes(visible) {
    floorOverlay.enabled = visible;
    robot.overlays.forEach(function (overlay) {
        overlay.entity.enabled = visible &&
            (overlay.source !== robot.payload || payloadEnabled);
    });
    document.getElementById('shapes').checked = visible;
}

function setAxes(visible) {
    robot.axes.forEach(function (axis) { axis.entity.enabled = visible; });
    document.getElementById('axes').checked = visible;
}

function updateReadouts() {
    robot.joints.forEach(function (joint) {
        const angle = getJointAngle(joint);
        if (!Number.isFinite(angle)) {
            reportError(new Error('Non-finite physics state. Reload the page to restart.'));
            return;
        }
        document.getElementById(joint.spec.name + '-current').textContent =
            angle.toFixed(1) + ' deg';
        document.getElementById(joint.spec.name + '-target-value').textContent =
            joint.target.toFixed(1) + ' deg';
        if (autoDemo) {
            document.getElementById(joint.spec.name + '-target').value = joint.target;
        }
        const armTorque = calculateArmTorque(joint);
        const payloadTorque = calculatePayloadTorque(joint);
        // The two can pull against each other, so they are added with their signs.
        const gravityTorque = Math.abs(armTorque + payloadTorque);
        const torqueUse = joint.torque > 0 ? gravityTorque / joint.torque : Infinity;
        joint.armTorque = armTorque;
        joint.payloadTorque = payloadTorque;
        joint.torqueUse = torqueUse;
        document.getElementById(joint.spec.name + '-parts').textContent =
            formatTorque(armTorque) + ' / ' + formatTorque(payloadTorque) + ' N m';
        document.getElementById(joint.spec.name + '-load').textContent =
            gravityTorque.toFixed(1) + ' N m / ' +
            (Number.isFinite(torqueUse) ? (torqueUse * 100).toFixed(0) + '%' : 'infinite');
    });
    const angles = robot.joints.map(getJointAngle);
    const ideal = RobotKinematics.forward(angles);
    const toolRotation = robot.tool.getRotation();
    const physicalPosition = fromPcVector(add(robot.tool.getPosition(),
        rotate(new pc.Vec3(0, 0.08, 0), toolRotation)));
    const physicalRotation = fromPcQuaternion(toolRotation);
    const markerPosition = toPcVector(ideal.position);
    const markerRotation = toPcQuaternion(ideal.rotation);
    robot.fk.marker.setPosition(markerPosition);
    robot.fk.marker.setRotation(markerRotation);
    robot.fk.axes.setPosition(markerPosition);
    robot.fk.axes.setRotation(markerRotation);
    robot.fk.trail.add(robot.fk.marker.getPosition());
    const targetPosition = toPcVector(targetPose.position);
    const targetRotation = toPcQuaternion(targetPose.rotation);
    robot.fk.targetMarker.setPosition(targetPosition);
    robot.fk.targetMarker.setRotation(targetRotation);
    robot.fk.targetAxes.setPosition(targetPosition);
    robot.fk.targetAxes.setRotation(targetRotation);
    if (autoDemo) {
        syncTargetPoseControls();
    }
    const physicalPositionError = mathDistance(targetPose.position, physicalPosition);
    const physicalOrientationError =
        mathQuaternionAngle(targetPose.rotation, physicalRotation) / DEG;
    robot.fk.error = { position: physicalPositionError, orientation: physicalOrientationError };
    document.getElementById('ik-position').textContent = ikResult
        ? formatVector(ikResult.pose.position) : 'Not solved';
    document.getElementById('physics-position').textContent = formatVector(physicalPosition);
    document.getElementById('position-error').textContent = ikResult
        ? (ikResult.positionError * 1000).toFixed(2) + ' mm' : '--';
    document.getElementById('orientation-error').textContent = ikResult
        ? ikResult.orientationError.toFixed(2) + ' deg' : '--';
    document.getElementById('physical-error').textContent =
        (physicalPositionError * 1000).toFixed(1) + ' mm / ' +
        physicalOrientationError.toFixed(2) + ' deg';
    document.getElementById('iterations').textContent = ikResult
        ? ikResult.iterations + ' / ' + ikResult.manipulability.toExponential(1) : '--';
    document.getElementById('ik-status').textContent = ikResult ? ikResult.status : 'Ready';
    const highest = robot.joints.reduce(function (current, joint) {
        return joint.torqueUse > current.torqueUse ? joint : current;
    }, robot.joints[0]);
    document.getElementById('payload-force').textContent =
        (payloadEnabled ? payloadMass *
            Math.abs(app.systems.rigidbody.gravity.y) : 0).toFixed(1) + ' N';
    document.getElementById('max-torque-use').textContent = highest.spec.name + ': ' +
        (Number.isFinite(highest.torqueUse) ?
            (highest.torqueUse * 100).toFixed(0) + '%' : 'infinite');
    const loadState = document.getElementById('load-state');
    loadState.textContent = highest.torqueUse > 1 ? 'Motor capacity exceeded' :
        (highest.torqueUse > 0.8 ? 'Near saturation' : 'Within capacity');
    loadState.className = highest.torqueUse > 1 ? 'exceeded' :
        (highest.torqueUse > 0.8 ? 'near' : 'within');
    if (!autoDemo) {
        document.getElementById('demo-stage').textContent = payloadEnabled
            ? 'Manual: ' + payloadMass.toFixed(1) + ' kg payload'
            : 'Manual: payload removed';
    }
}

function formatVector(value) {
    return [value.x, value.y, value.z].map(function (item) {
        return item.toFixed(2);
    }).join(' / ') + ' m';
}

function syncTargetControls() {
    robot.joints.forEach(function (joint) {
        const name = joint.spec.name;
        document.getElementById(name + '-target').value = joint.target;
        document.getElementById(name + '-target-value').textContent =
            joint.target.toFixed(1) + ' deg';
    });
}

function syncTargetPoseControls() {
    const euler = toEulerAngles(targetPose.rotation);
    document.getElementById('target-x').value = targetPose.position.x.toFixed(3);
    document.getElementById('target-y').value = targetPose.position.y.toFixed(3);
    document.getElementById('target-z').value = targetPose.position.z.toFixed(3);
    document.getElementById('target-pitch').value = euler.x.toFixed(1);
    document.getElementById('target-yaw').value = euler.y.toFixed(1);
    document.getElementById('target-roll').value = euler.z.toFixed(1);
}

function solveTarget(force, seedAngles) {
    const seed = seedAngles || robot.joints.map(function (joint) { return joint.target; });
    if (force) {
        manualGoal = true;
    }
    const result = InverseKinematics.solve(seed, targetPose, JOINT_SPECS, {
        maxIterations: force ? 120 : 36,
        damping: 0.08,
        maxStepDegrees: 5,
        positionTolerance: 0.0005,
        orientationTolerance: 0.05 * DEG
    });
    if (!result.angles.every(Number.isFinite) || !result.withinLimits) {
        throw new Error('IK produced invalid joint values.');
    }
    ikResult = result;
    robot.joints.forEach(function (joint, index) { joint.target = result.angles[index]; });
    const heading = motion ? motion.to : commandAngles();
    if (result.angles.some(function (angle, index) {
        return Math.abs(angle - heading[index]) > 0.01;
    })) {
        startJointMove(result.angles);
    }
    syncTargetControls();
    return result;
}

function readTargetControls() {
    const position = {
        x: Number(document.getElementById('target-x').value),
        y: Number(document.getElementById('target-y').value),
        z: Number(document.getElementById('target-z').value)
    };
    if (![position.x, position.y, position.z].every(Number.isFinite)) {
        throw new Error('Target position must contain finite numbers.');
    }
    targetPose = {
        position,
        rotation: fromEulerAngles(
            Number(document.getElementById('target-pitch').value),
            Number(document.getElementById('target-yaw').value),
            Number(document.getElementById('target-roll').value))
    };
    document.getElementById('pose').value = '';
    solveTarget(true);
    updateReadouts();
}

function resetSimulation() {
    destroyEntity(robot.root);
    demoTime = 0;
    autoDemo = false;
    motion = null;
    physicsTicks = 0;
    demoTracing = false;
    manualGoal = false;
    payloadMass = 2;
    payloadEnabled = true;
    payloadDemoStep = -1;
    loop.reset();
    orbitCamera.reset();
    createWorld();
    syncControls();
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    app.systems.rigidbody.gravity.set(0, GRAVITY, 0);
    document.getElementById('pose').value = 'home';
    document.getElementById('target-axes').checked = true;
    document.getElementById('trail').checked = true;
    document.getElementById('continuous').checked = true;
    robot.fk.axes.enabled = true;
    robot.fk.targetAxes.enabled = true;
    robot.fk.trail.setVisible(true);
    setAxes(true);
    setPhysicsShapes(true);
    setPayload(2, true);
    setDemo(true);
    robot.joints.forEach(function (joint) {
        const name = joint.spec.name;
        document.getElementById(name + '-torque').value = joint.torque;
        document.getElementById(name + '-torque-value').textContent =
            joint.torque + ' N m';
    });
    ikResult = InverseKinematics.solve(DEMO_CENTER, targetPose,
        JOINT_SPECS, TRACKING_IK);
    syncTargetControls();
    syncTargetPoseControls();
    updateReadouts();
}

function setupControls() {
    const container = document.getElementById('joints');
    JOINT_SPECS.forEach(function (spec) {
        const section = document.createElement('section');
        section.className = 'joint';
        section.innerHTML = '<h2 style="color:' + spec.color + '">' + spec.name +
            ' / ' + spec.label + '</h2>' +
            '<label for="' + spec.name + '-target">' + spec.name +
            ' IK solution angle <output id="' + spec.name + '-target-value"></output></label>' +
            '<input id="' + spec.name + '-target" type="range" min="' + spec.min +
            '" max="' + spec.max + '" step="1" disabled>' +
            '<div class="reading">Current angle <output id="' + spec.name +
            '-current"></output></div>' +
            '<div class="reading">Arm / payload torque <output id="' +
            spec.name + '-parts"></output></div>' +
            '<div class="reading">Total / capacity <output id="' +
            spec.name + '-load"></output></div>' +
            '<label for="' + spec.name + '-torque">' + spec.name +
            ' max torque <output id="' + spec.name + '-torque-value"></output></label>' +
            '<input id="' + spec.name + '-torque" type="range" min="0" max="150" step="1">';
        container.appendChild(section);
        document.getElementById(spec.name + '-torque').addEventListener('input', function (event) {
            const joint = robot.joints.find(function (item) {
                return item.spec.name === spec.name;
            });
            joint.torque = Number(event.target.value);
            joint.entity.joint.maxMotorForce = joint.torque;
            document.getElementById(spec.name + '-torque-value').textContent =
                joint.torque + ' N m';
        });
    });
    document.getElementById('pose').addEventListener('change', function (event) {
        if (event.target.value) {
            applyPose(event.target.value);
        }
    });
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
    document.getElementById('target-axes').addEventListener('change', function (event) {
        robot.fk.targetAxes.enabled = event.target.checked;
    });
    document.getElementById('trail').addEventListener('change', function (event) {
        robot.fk.trail.setVisible(event.target.checked);
    });
    document.getElementById('solve').addEventListener('click', function () {
        solveTarget(true);
        updateReadouts();
    });
    document.getElementById('payload-mass').addEventListener('input', function (event) {
        setPayload(Number(event.target.value),
            document.getElementById('payload-enabled').checked);
    });
    document.getElementById('payload-enabled').addEventListener('change', function (event) {
        setPayload(payloadMass, event.target.checked);
    });
    ['target-x', 'target-y', 'target-z', 'target-pitch', 'target-yaw', 'target-roll']
        .forEach(function (id) {
            document.getElementById(id).addEventListener('change', readTargetControls);
        });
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
        overlays: robot.overlays.length + 1,
        renders: app.root.findComponents('render').length
    };
}

window.sample = {
    TIME_STEP,
    GRAVITY,
    JOINT_SPECS,
    POSES,
    DEMO_CENTER,
    TRACKING_IK,
    PAYLOAD_STAGES,
    AMMO_URLS,
    PLAYCANVAS_VERSION,
    get app() { return app; },
    get robot() { return robot; },
    get device() { return device; },
    get autoDemo() { return autoDemo; },
    get demoTime() { return demoTime; },
    get motion() { return motion; },
    get targetPose() { return targetPose; },
    set targetPose(value) { targetPose = value; },
    get ikResult() { return ikResult; },
    get demoTracing() { return demoTracing; },
    get payloadMass() { return payloadMass; },
    get payloadEnabled() { return payloadEnabled; },
    get initialized() { return initialized; },
    RobotKinematics,
    InverseKinematics,
    commandAngles,
    applyPose,
    setPayload,
    calculatePayloadTorque,
    calculateArmTorque,
    getJointAngle,
    jointAnchorGap,
    updateMotors,
    stepPhysics,
    solveTarget,
    setTargetFromAngles,
    setDemo,
    setPhysicsShapes,
    setAxes,
    updateReadouts,
    resetSimulation,
    counts,
    advanceFixed: function (seconds, inspect) {
        const ticks = Math.round(seconds / TIME_STEP);
        for (let index = 0; index < ticks; index++) {
            stepPhysics(TIME_STEP);
            if (inspect) {
                inspect(index);
            }
        }
        syncVisuals();
        updateReadouts();
    },
    advanceFrame: function (milliseconds) {
        loop.advance(milliseconds / 1000);
        syncVisuals();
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
    const solverInfo = app.systems.rigidbody.dynamicsWorld.getSolverInfo();
    solverInfo.set_m_numIterations(100);
    createMaterials();
    createStage();
    createWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    app.on('update', function (dt) {
        if (!manualMode) {
            loop.advance(dt);
        }
        syncVisuals();
        updateReadouts();
    });
    resizeCanvas();
    resizeObserver = new ResizeObserver(resizeCanvas);
    resizeObserver.observe(canvas.parentElement);
    window.addEventListener('resize', resizeCanvas);
    app.on('destroy', function () {
        resizeObserver.disconnect();
        window.removeEventListener('resize', resizeCanvas);
        Object.values(materials).forEach(destroyMaterial);
    });
    setupControls();
    initialized = true;
    document.getElementById('status').textContent =
        (device.isWebGPU ? 'WebGPU' : 'WebGL 2') + ' | PlayCanvas ' +
        PLAYCANVAS_VERSION + ' | Ammo.js | Physics: 240 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
