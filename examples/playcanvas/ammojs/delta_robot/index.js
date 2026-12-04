import * as pc from 'playcanvas';
import {
    AMMO_URLS, PLAYCANVAS_VERSION, FixedStepLoop, alignFromY, configurePhysics,
    createApp, createShapeOverlay, destroyEntity, destroyMaterial, loadAmmo,
    material
} from '../ammo-common.js?v=20261201w';
import * as DeltaKinematics from './delta_kinematics.js?v=20261130b';
import * as DeltaTrajectory from './delta_trajectory.js?v=20261130b';
import { DeltaTask } from './task_state_machine.js?v=20261130b';

const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const JOINT_TORQUE_DEFAULT = 180;
const UPPER_MASS = 0.45;
const ROD_MASS = 0.09;
const PLATFORM_MASS = 0.9;
const JOINT_GAIN = 3;
const JOINT_MAX_SPEED = 6;
const MOVE_PEAK_SPEED = 0.25;
const MOVE_MIN_SECONDS = 0.6;
const TRACE_RAMP_SECONDS = 0.4;
const SPEED_SMOOTHING_SECONDS = 0.3;
const HOME_ANGLES = [50, 50, 50];
const COLORS = ['#387ace', '#e89538', '#20a69a'];
const GRAVITY = -9.81;
const GROUP_ROBOT = 1;
// The ArcRotateCamera of the Babylon.js sample (alpha, beta, radius, target),
// as the yaw and elevation of the orbit camera, mirrored like the scene.
const CAMERA_ALPHA = -Math.PI / 2.5;
const CAMERA_BETA = Math.PI / 2.9;
const CAMERA_RADIUS = 4.4;
const CAMERA_YAW = Math.atan2(Math.cos(CAMERA_ALPHA), -Math.sin(CAMERA_ALPHA)) / DEG;
const CAMERA_ELEVATION = 90 - CAMERA_BETA / DEG;
const canvas = document.getElementById('c');
const materials = {};
let app;
let device;
let camera;
let orbitCamera;
let robot;
let task;
let loop;
let manualMode = false;
let resizeObserver;
let floor;
let grid;
let autoDemo = true;
let demoPattern = 'circle';
let demoSpeed = 1;
let demoSpeedSmoothed = 1;
let payloadMass = 0;
let physicsTicks = 0;
let targetPosition = DeltaKinematics.homePosition.clone();
let commandPosition = DeltaKinematics.homePosition.clone();
let commandVelocity = new pc.Vec3();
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

// The kinematics, the paths and the numbers in the GUI keep the left-handed
// frame of the Babylon.js sample. PlayCanvas is right-handed, so Z is mirrored
// where they meet the scene, and a turn about a left-handed axis is the same
// turn about the negated, mirrored axis.
function toPcVector(value) {
    return new pc.Vec3(value.x, value.y, -value.z);
}

function toPcAxis(value) {
    return new pc.Vec3(-value.x, -value.y, value.z);
}

function fromPcVector(value) {
    return new pc.Vec3(value.x, value.y, -value.z);
}

function rotate(vector, rotation) {
    return rotation.clone().transformVector(vector.clone());
}

function localPoint(point, body) {
    return body.getRotation().clone().invert().transformVector(
        point.clone().sub(body.getPosition()));
}

function worldPoint(body, point) {
    return body.getPosition().clone().add(rotate(point, body.getRotation()));
}

function alignFromX(direction) {
    const normalized = direction.clone().normalize();
    const axis = new pc.Vec3().cross(pc.Vec3.RIGHT, normalized);
    if (axis.lengthSq() < 0.000001) {
        return new pc.Quat().setFromAxisAngle(
            pc.Vec3.UP, normalized.x < 0 ? 180 : 0);
    }
    axis.normalize();
    return new pc.Quat().setFromAxisAngle(
        axis, Math.acos(clamp(pc.Vec3.RIGHT.dot(normalized), -1, 1)) / DEG);
}

function createMaterials() {
    materials.floor = material(device, '#8c96a3');
    materials.base = material(device, '#48576b');
    materials.blue = material(device, COLORS[0]);
    materials.orange = material(device, COLORS[1]);
    materials.teal = material(device, COLORS[2]);
    materials.platform = material(device, '#d64b4b');
    materials.tool = material(device, '#f59e0b');
    materials.shape = material(device, '#ffffff', { wireframe: true });
    materials.grid = material(device, '#a3b1c2');
    materials.ideal = material(device, '#139b64');
    materials.physical = material(device, '#2563eb');
    materials.target = material(device, '#d32955');
}

function addBody(root, options) {
    const entity = new pc.Entity(options.name);
    entity.setPosition(options.position);
    if (options.rotation) {
        entity.setRotation(options.rotation);
    }
    entity.setLocalScale(options.scale);
    entity.addComponent('render', {
        type: options.type,
        material: options.material
    });
    if (options.type === 'box') {
        entity.addComponent('collision', {
            type: 'box',
            halfExtents: options.size.clone().mulScalar(0.5)
        });
    } else if (options.type === 'cylinder') {
        entity.addComponent('collision', {
            type: 'cylinder',
            radius: options.radius,
            height: options.height,
            axis: 1
        });
    } else {
        entity.addComponent('collision', {
            type: 'sphere',
            radius: options.radius
        });
    }
    entity.addComponent('rigidbody', {
        type: options.mass > 0 ? 'dynamic' : 'static',
        mass: options.mass,
        friction: options.friction ?? 0.5,
        restitution: options.restitution ?? 0,
        linearDamping: options.linearDamping ?? 0.05,
        angularDamping: options.angularDamping ?? 0.15,
        group: options.group ?? GROUP_ROBOT,
        mask: options.mask ?? 0
    });
    entity.render.castShadows = options.castShadows ?? true;
    entity.render.receiveShadows = options.receiveShadows ?? true;
    root.addChild(entity);
    return entity;
}

function boxBody(root, name, size, position, mass, mat, extra) {
    return addBody(root, Object.assign({
        name: name,
        type: 'box',
        size: size,
        scale: size,
        position: position,
        mass: mass,
        material: mat
    }, extra));
}

function cylinderBody(root, name, radius, height, position, rotation, mass, mat, extra) {
    return addBody(root, Object.assign({
        name: name,
        type: 'cylinder',
        radius: radius,
        height: height,
        scale: new pc.Vec3(radius * 2, height, radius * 2),
        position: position,
        rotation: rotation,
        mass: mass,
        material: mat
    }, extra));
}

function cylinderBetween(root, name, start, end, radius, mass, mat) {
    const direction = end.clone().sub(start);
    const rotation = alignFromY(direction);
    return cylinderBody(root, name, radius, direction.length(),
        start.clone().add(end).mulScalar(0.5), rotation, mass, mat, {
            linearDamping: 0.08,
            angularDamping: 0.18
        });
}

function createJoint(root, name, type, pivot, axis, options) {
    const entity = new pc.Entity(name);
    entity.setPosition(pivot);
    entity.setRotation(alignFromX(axis));
    root.addChild(entity);
    entity.addComponent('joint', Object.assign({
        type: type,
        enableCollision: false,
        entityA: options.entityA,
        entityB: options.entityB
    }, options.properties || {}));
    return entity;
}

function createMarker(root, name, mat) {
    const marker = new pc.Entity(name);
    marker.addComponent('render', { type: 'sphere', material: mat });
    marker.setLocalScale(0.07, 0.07, 0.07);
    root.addChild(marker);
    const axes = [];
    // pc.Vec3.FORWARD is -Z: the blue line shows the left-handed Z axis.
    [
        { axis: pc.Vec3.RIGHT, material: materials.platform },
        { axis: pc.Vec3.UP, material: materials.ideal },
        { axis: pc.Vec3.FORWARD, material: materials.physical }
    ].forEach(function (entry, index) {
        const line = new pc.Entity(name + '-axis-' + index);
        line.addComponent('render', { type: 'box', material: entry.material });
        line.setLocalScale(0.012, 0.012, 0.18);
        line.setLocalPosition(entry.axis.clone().mulScalar(0.09));
        if (index === 0) {
            line.setLocalEulerAngles(0, 90, 0);
        } else if (index === 1) {
            line.setLocalEulerAngles(90, 0, 0);
        }
        marker.addChild(line);
        axes.push(line);
    });
    return { marker: marker, axes: axes };
}

function createTrail(root, name, mat) {
    const dots = [];
    for (let index = 0; index < 48; index++) {
        const dot = new pc.Entity(name + '-' + index);
        dot.addComponent('render', { type: 'sphere', material: mat });
        dot.setLocalScale(0.013, 0.013, 0.013);
        dot.enabled = false;
        root.addChild(dot);
        dots.push(dot);
    }
    let next = 0;
    return {
        dots: dots,
        add: function (point) {
            const dot = dots[next++ % dots.length];
            dot.enabled = true;
            dot.setPosition(point);
        },
        setVisible: function (visible) {
            dots.forEach(function (dot) { dot.enabled = visible && dot._trailUsed; });
        },
        mark: function () { dots[(next - 1 + dots.length) % dots.length]._trailUsed = true; },
        reset: function () {
            next = 0;
            dots.forEach(function (dot) {
                dot.enabled = false;
                dot._trailUsed = false;
            });
        }
    };
}

function createStage() {
    app.scene.ambientLight = new pc.Color(0.48, 0.48, 0.48);
    const light = new pc.Entity('sun');
    light.addComponent('light', {
        type: 'directional',
        color: new pc.Color(1, 1, 1),
        intensity: 0.9,
        castShadows: true,
        shadowBias: 0.2,
        shadowDistance: 12,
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
    camera.setPosition(0, 3.6, 4.6);
    orbitCamera = createOrbitCamera(new pc.Vec3(0, 1.45, 0), CAMERA_RADIUS);
    floor = boxBody(app.root, 'floor', new pc.Vec3(10, 0.1, 10),
        new pc.Vec3(0, -0.05, 0), 0, materials.floor, {
            friction: 0.8, group: 2, mask: 0, castShadows: false
        });
    grid = new pc.Entity('grid');
    app.root.addChild(grid);
    for (let index = -5; index <= 5; index++) {
        const xLine = new pc.Entity('grid-x-' + index);
        xLine.addComponent('render', { type: 'box', material: materials.grid });
        xLine.setLocalScale(0.008, 0.004, 10);
        xLine.setPosition(index, 0.003, 0);
        grid.addChild(xLine);
        const zLine = new pc.Entity('grid-z-' + index);
        zLine.addComponent('render', { type: 'box', material: materials.grid });
        zLine.setLocalScale(10, 0.004, 0.008);
        zLine.setPosition(0, 0.003, index);
        grid.addChild(zLine);
    }
}

function createOrbitCamera(target, radius) {
    let yaw = CAMERA_YAW;
    let elevation = CAMERA_ELEVATION;
    let distance = radius;
    let dragging = false;
    let previousX = 0;
    let previousY = 0;
    const update = function () {
        camera.setPosition(
            target.x + distance * Math.sin(yaw * DEG) * Math.cos(elevation * DEG),
            target.y + distance * Math.sin(elevation * DEG),
            target.z + distance * Math.cos(yaw * DEG) * Math.cos(elevation * DEG));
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
        distance = clamp(distance * Math.exp(event.deltaY * 0.001), 2.4, 10);
        update();
    }, { passive: false });
    update();
    return {
        reset: function () {
            yaw = CAMERA_YAW;
            elevation = CAMERA_ELEVATION;
            distance = radius;
            update();
        }
    };
}

function createDeltaRobot() {
    const root = new pc.Entity('delta-world');
    app.root.addChild(root);
    const result = {
        root: root,
        bodies: [],
        joints: [],
        jointEntities: [],
        rods: [],
        overlays: [],
        axes: [],
        rodAxes: [],
        platform: null,
        ideal: null,
        physical: null,
        targetMarker: null,
        physicalTrail: null,
        targetTrail: null
    };
    const base = cylinderBody(root, 'delta-base', 0.81, 0.12,
        toPcVector(new pc.Vec3(0, DeltaKinematics.geometry.baseHeight + 0.10, 0)),
        new pc.Quat(), 0, materials.base, { friction: 0.8 });
    result.bodies.push(base);
    const initial = DeltaKinematics.forward(HOME_ANGLES);
    if (!initial.valid) {
        throw new Error('Delta home geometry is not reachable.');
    }
    const platform = cylinderBody(root, 'moving-platform', 0.29, 0.08,
        toPcVector(initial.position), new pc.Quat(), PLATFORM_MASS, materials.platform, {
            angularDamping: 0.25
        });
    result.bodies.push(platform);
    result.platform = platform;
    const rodLinks = [];
    HOME_ANGLES.forEach(function (home, index) {
        const shoulder = DeltaKinematics.shoulder(index);
        const elbow = initial.elbows[index];
        const armMaterial = [materials.blue, materials.orange, materials.teal][index];
        const upper = cylinderBetween(root, 'upper-arm-' + (index + 1),
            toPcVector(shoulder), toPcVector(elbow), 0.055, UPPER_MASS, armMaterial);
        result.bodies.push(upper);
        // The mapped tangent keeps the hinge angle, its limits and the motor
        // speed of the left-handed tangent axis, with the same signs.
        const axis = toPcAxis(DeltaKinematics.tangent(index));
        const limits = [
            -(DeltaKinematics.geometry.minAngle - home),
            -(DeltaKinematics.geometry.maxAngle - home)
        ];
        const hinge = createJoint(root, 'J' + (index + 1) + '-hinge',
            pc.JOINTTYPE_HINGE, toPcVector(shoulder), axis, {
                entityA: upper,
                entityB: base,
                properties: {
                    enableLimits: true,
                    limits: new pc.Vec2(Math.min(...limits), Math.max(...limits)),
                    motorSpeed: 0,
                    maxMotorForce: JOINT_TORQUE_DEFAULT
                }
            });
        result.jointEntities.push(hinge);
        result.joints.push({
            index: index,
            body: upper,
            entity: hinge,
            target: home,
            command: home,
            torque: JOINT_TORQUE_DEFAULT,
            shoulder: shoulder
        });
        const axisEntity = new pc.Entity('joint-axis-' + (index + 1));
        axisEntity.addComponent('render', { type: 'cylinder', material: armMaterial });
        axisEntity.setPosition(toPcVector(shoulder));
        axisEntity.setRotation(alignFromY(axis));
        axisEntity.setLocalScale(0.025, 0.48, 0.025);
        root.addChild(axisEntity);
        result.axes.push(axisEntity);
        for (const side of [-1, 1]) {
            const tangent = DeltaKinematics.tangent(index)
                .mulScalar(side * DeltaKinematics.geometry.rodOffset);
            const upperPoint = toPcVector(elbow.clone().add(tangent));
            const platformPoint = toPcVector(
                initial.platformAttachments[index].clone().add(tangent));
            const rod = cylinderBetween(root,
                'lower-rod-' + (index + 1) + '-' + (side < 0 ? 'a' : 'b'),
                upperPoint, platformPoint, 0.0225, ROD_MASS, armMaterial);
            result.bodies.push(rod);
            const upperBall = createJoint(root, 'upper-ball-' + index + '-' + side,
                pc.JOINTTYPE_BALL, upperPoint, pc.Vec3.RIGHT, {
                    entityA: rod,
                    entityB: upper,
                    properties: { enableLimits: false }
                });
            const lowerBall = createJoint(root, 'platform-ball-' + index + '-' + side,
                pc.JOINTTYPE_BALL, platformPoint, pc.Vec3.RIGHT, {
                    entityA: rod,
                    entityB: platform,
                    properties: { enableLimits: false }
                });
            result.jointEntities.push(upperBall, lowerBall);
            const length = upperPoint.clone().sub(platformPoint).length();
            const rodAxis = new pc.Entity('rod-axis-' + index + '-' + side);
            rodAxis.addComponent('render', { type: 'cylinder', material: armMaterial });
            rodAxis.setLocalScale(0.012, 0.22, 0.012);
            root.addChild(rodAxis);
            result.rodAxes.push(rodAxis);
            const record = {
                index: index,
                side: side,
                body: rod,
                length: length,
                upperAnchor: localPoint(upperPoint, upper),
                platformAnchor: localPoint(platformPoint, platform),
                rodUpperAnchor: new pc.Vec3(0, -length * 0.5, 0),
                rodPlatformAnchor: new pc.Vec3(0, length * 0.5, 0),
                axis: rodAxis
            };
            result.rods.push(record);
            rodLinks.push(record);
        }
    });
    const orientation = createJoint(root, 'platform-orientation-guide',
        pc.JOINTTYPE_6DOF, toPcVector(initial.position), pc.Vec3.RIGHT, {
            entityA: platform,
            entityB: base,
            properties: {
                linearMotionX: pc.MOTION_FREE,
                linearMotionY: pc.MOTION_FREE,
                linearMotionZ: pc.MOTION_FREE,
                angularMotionX: pc.MOTION_LOCKED,
                angularMotionY: pc.MOTION_LOCKED,
                angularMotionZ: pc.MOTION_LOCKED
            }
        });
    result.jointEntities.push(orientation);
    const tool = new pc.Entity('delta-tool-point');
    tool.addComponent('render', { type: 'cylinder', material: materials.tool });
    tool.setLocalScale(0.11, 0.12, 0.11);
    platform.addChild(tool);
    tool.setLocalPosition(0, -0.10, 0);

    result.bodies.forEach(function (body) {
        const overlay = createShapeOverlay(app, root, {
            name: body.name + '-shape',
            type: body.collision.type,
            scale: body.getLocalScale().clone(),
            material: materials.shape
        });
        result.overlays.push({ entity: overlay, body: body });
    });
    result.overlays.push({
        entity: createShapeOverlay(app, root, {
            name: 'floor-shape', type: 'box', scale: new pc.Vec3(10, 0.1, 10),
            material: materials.shape
        }),
        body: floor
    });
    result.ideal = createMarker(root, 'ideal-position', materials.ideal);
    result.physical = createMarker(root, 'physical-position', materials.physical);
    result.targetMarker = new pc.Entity('target-marker');
    result.targetMarker.addComponent('render', {
        type: 'sphere', material: materials.target
    });
    result.targetMarker.setLocalScale(0.11, 0.11, 0.11);
    root.addChild(result.targetMarker);
    result.physicalTrail = createTrail(root, 'physical-trail', materials.physical);
    result.targetTrail = createTrail(root, 'target-trail', materials.target);
    result.links = rodLinks;
    return result;
}

function getJointAngle(joint) {
    const direction = fromPcVector(rotate(pc.Vec3.UP, joint.body.getRotation()));
    return Math.atan2(-direction.y,
        direction.dot(DeltaKinematics.radial(joint.index))) / DEG;
}

function quaternionAngle(a, b) {
    return 2 * Math.acos(clamp(Math.abs(a.dot(b)), 0, 1)) / DEG;
}

// The platform position in the left-handed frame of the kinematics.
function platformPosition() {
    return fromPcVector(robot.platform.getPosition());
}

function constraintError() {
    let maximum = 0;
    for (const rod of robot.rods) {
        const rodRotation = rod.body.getRotation();
        const rodUpper = worldPoint(rod.body, rod.rodUpperAnchor);
        const rodPlatform = worldPoint(rod.body, rod.rodPlatformAnchor);
        const expectedUpper = worldPoint(robot.joints[rod.index].body, rod.upperAnchor);
        const expectedPlatform = worldPoint(robot.platform, rod.platformAnchor);
        maximum = Math.max(maximum,
            rodUpper.distance(expectedUpper),
            rodPlatform.distance(expectedPlatform));
        rod.axis.setPosition(worldPoint(rod.body, new pc.Vec3()));
        rod.axis.setRotation(alignFromY(rotate(pc.Vec3.UP, rodRotation)));
    }
    return maximum;
}

function getContext() {
    return {
        positionError: targetReachable
            ? commandPosition.distance(platformPosition()) : Infinity,
        orientationError: quaternionAngle(new pc.Quat(), robot.platform.getRotation()),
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
    demoPhase = 'approach';
    startMove(DeltaTrajectory.position(
        activePattern, DeltaKinematics.homePosition, 0));
}

function resumeStage() {
    const point = DeltaTrajectory.position(
        activePattern, DeltaKinematics.homePosition, patternTime);
    if (demoPhase === 'done' || (demoPhase === 'trace' && !motion &&
        commandPosition.distance(point) < 0.0001)) {
        return;
    }
    demoPhase = 'approach';
    startMove(point);
}

function updateCommand(dt) {
    const previous = commandPosition.clone();
    const tracing = autoDemo && task.active && !task.paused;
    demoSpeedSmoothed += (demoSpeed - demoSpeedSmoothed) *
        Math.min(1, dt / SPEED_SMOOTHING_SECONDS);
    if (motion) {
        motion.elapsed = Math.min(motion.duration, motion.elapsed + dt);
        const progress = motion.elapsed / motion.duration;
        const coast = motion.elapsed * (1 - progress * 0.5);
        const smooth = DeltaTrajectory.smoothstep(progress);
        const coasting = motion.from.clone().add(
            motion.velocity.clone().mulScalar(coast));
        commandPosition.set(
            coasting.x + (motion.goal.x - coasting.x) * smooth,
            coasting.y + (motion.goal.y - coasting.y) * smooth,
            coasting.z + (motion.goal.z - coasting.z) * smooth);
        if (progress >= 1) {
            motion = null;
        }
    } else if (demoPhase === 'approach') {
        if (tracing) {
            demoPhase = 'trace';
        }
    } else if (demoPhase === 'trace') {
        traceRate = clamp(traceRate +
            (tracing ? dt : -dt) / TRACE_RAMP_SECONDS, 0, 1);
        patternTime = Math.min(DeltaTrajectory.duration(activePattern),
            patternTime + dt * demoSpeedSmoothed * traceRate);
        commandPosition.copy(DeltaTrajectory.position(
            activePattern, DeltaKinematics.homePosition, patternTime));
        if (patternTime >= DeltaTrajectory.duration(activePattern) && tracing) {
            demoPhase = 'done';
        }
    }
    if (demoPhase !== 'trace') {
        traceRate = 0;
    }
    commandVelocity = commandPosition.clone().sub(previous).mulScalar(1 / dt);
    if (autoDemo) {
        targetPosition.copy(commandPosition);
    }
}

function applyCommand() {
    const result = DeltaKinematics.inverse(commandPosition, previousTargetAngles);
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

function updatePhysics(dt) {
    updateCommand(dt);
    applyCommand();
    if (task) {
        task.update(dt, getContext());
    }
    for (const joint of robot.joints) {
        const command = clamp(joint.target,
            DeltaKinematics.geometry.minAngle,
            DeltaKinematics.geometry.maxAngle);
        const feedForward = (command - joint.command) * DEG / dt;
        joint.command = command;
        const error = (command - getJointAngle(joint)) * DEG;
        const speed = clamp(feedForward + JOINT_GAIN * error,
            -JOINT_MAX_SPEED, JOINT_MAX_SPEED);
        joint.entity.joint.motorSpeed = -speed / DEG;
        joint.entity.joint.maxMotorForce = joint.torque;
        joint.body.rigidbody.activate();
    }
    robot.platform.rigidbody.mass = PLATFORM_MASS + payloadMass;
    physicsTicks++;
    if (physicsTicks % 10 === 0 && autoDemo) {
        syncTargetControls();
    }
}

function solveTarget(force) {
    const result = DeltaKinematics.inverse(targetPosition, previousTargetAngles);
    goalReachable = result.reachable && result.positionError < 0.025;
    if (goalReachable) {
        if (demoPhase === 'trace') {
            demoPhase = 'approach';
        }
        startMove(targetPosition);
    }
    targetReachable = goalReachable && commandReachable;
    if (force) {
        syncTargetControls();
    }
    return result;
}

function enterTaskState(state) {
    payloadMass = state === 'PAYLOAD' ? 1.5 : 0;
    robot.platform.rigidbody.mass = PLATFORM_MASS + payloadMass;
    goalReachable = true;
    beginStage(state);
    document.getElementById('task-state').textContent = state;
    const payload = document.getElementById('payload');
    if (payload) {
        payload.value = payloadMass;
        document.getElementById('payload-value').textContent =
            payloadMass.toFixed(1) + ' kg';
    }
}

function formatVector(vector) {
    return [vector.x, vector.y, vector.z]
        .map(function (value) { return value.toFixed(2); })
        .join(' / ') + ' m';
}

function syncVisuals() {
    robot.overlays.forEach(function (overlay) {
        overlay.entity.setPosition(overlay.body.getPosition());
        overlay.entity.setRotation(overlay.body.getRotation());
    });
    robot.ideal.marker.setPosition(toPcVector(idealPosition));
    robot.physical.marker.setPosition(robot.platform.getPosition());
    robot.targetMarker.setPosition(toPcVector(commandPosition));
    robot.rods.forEach(function (rod) {
        rod.axis.setPosition(rod.body.getPosition());
        rod.axis.setRotation(alignFromY(rotate(
            pc.Vec3.UP, rod.body.getRotation())));
    });
}

function updateReadouts() {
    robot.joints.forEach(function (joint) {
        const angle = getJointAngle(joint);
        const name = 'J' + (joint.index + 1);
        document.getElementById(name + '-current').textContent =
            angle.toFixed(1) + ' deg';
        document.getElementById(name + '-target-value').textContent =
            joint.target.toFixed(1) + ' deg';
    });
    const physicalPosition = platformPosition();
    const positionError = targetReachable
        ? commandPosition.distance(physicalPosition) : Infinity;
    const orientationError = quaternionAngle(
        new pc.Quat(), robot.platform.getRotation());
    const workspace = document.getElementById('workspace-state');
    workspace.textContent = targetReachable ? 'REACHABLE' : 'UNREACHABLE';
    workspace.className = targetReachable ? 'reachable' : 'unreachable';
    document.getElementById('ideal-position').textContent =
        formatVector(idealPosition);
    document.getElementById('physical-position').textContent =
        formatVector(physicalPosition);
    document.getElementById('position-error').textContent =
        Number.isFinite(positionError)
            ? (positionError * 1000).toFixed(1) + ' mm' : '--';
    document.getElementById('orientation-error').textContent =
        orientationError.toFixed(2) + ' deg';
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
    document.getElementById('target-x').value = targetPosition.x.toFixed(3);
    document.getElementById('target-y').value = targetPosition.y.toFixed(3);
    document.getElementById('target-z').value = targetPosition.z.toFixed(3);
    robot.joints.forEach(function (joint) {
        const name = 'J' + (joint.index + 1);
        document.getElementById(name + '-target').value = joint.target;
    });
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
    robot.overlays.forEach(function (overlay) {
        overlay.entity.enabled = visible;
    });
    document.getElementById('shapes').checked = visible;
}

function setPositions(visible) {
    robot.ideal.marker.enabled = visible;
    robot.physical.marker.enabled = visible;
    robot.targetMarker.enabled = visible;
}

function setAxes(visible) {
    robot.axes.forEach(function (axis) { axis.enabled = visible; });
}

function resetSimulation() {
    destroyEntity(robot?.root);
    targetPosition = DeltaKinematics.homePosition.clone();
    commandPosition = DeltaKinematics.homePosition.clone();
    commandVelocity = new pc.Vec3();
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
    loop.reset();
    robot = createDeltaRobot();
    task = new DeltaTask({ enter: enterTaskState });
    task.reset();
    syncControls();
    syncVisuals();
    updateReadouts();
    orbitCamera.reset();
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    app.systems.rigidbody.gravity.set(0, GRAVITY, 0);
    document.getElementById('axes').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('positions').checked = true;
    document.getElementById('rod-axes').checked = true;
    document.getElementById('trail').checked = true;
    document.getElementById('pattern').value = 'circle';
    demoPattern = 'circle';
    document.getElementById('demo-speed').value = demoSpeed;
    document.getElementById('demo-speed-value').textContent =
        demoSpeed.toFixed(1) + 'x';
    document.getElementById('payload').value = payloadMass;
    robot.joints.forEach(function (joint) {
        const name = 'J' + (joint.index + 1);
        document.getElementById(name + '-torque').value = joint.torque;
        document.getElementById(name + '-torque-value').textContent =
            joint.torque + ' N m';
    });
    setDemo(true);
    setPhysicsShapes(true);
    setAxes(true);
    setPositions(true);
    robot.rodAxes.forEach(function (axis) { axis.enabled = true; });
    applyCommand();
    syncTargetControls();
}

function setupControls() {
    const container = document.getElementById('joints');
    robot.joints.forEach(function (joint) {
        const name = 'J' + (joint.index + 1);
        const section = document.createElement('section');
        section.className = 'joint';
        section.innerHTML =
            '<h2 style="color:' + COLORS[joint.index] + '">' + name +
            ' / Shoulder ' + (joint.index + 1) + '</h2>' +
            '<label for="' + name + '-target">' + name +
            ' IK solution angle<output id="' + name +
            '-target-value"></output></label>' +
            '<input id="' + name + '-target" type="range" min="' +
            DeltaKinematics.geometry.minAngle + '" max="' +
            DeltaKinematics.geometry.maxAngle + '" step="1" disabled>' +
            '<div class="reading">Current angle <output id="' + name +
            '-current"></output></div><label for="' + name + '-torque">' +
            name + ' max torque<output id="' + name +
            '-torque-value"></output></label><input id="' + name +
            '-torque" type="range" min="0" max="320" step="1">';
        container.appendChild(section);
        document.getElementById(name + '-torque')
            .addEventListener('input', function (event) {
                const current = robot.joints[joint.index];
                current.torque = Number(event.target.value);
                current.entity.joint.maxMotorForce = current.torque;
                document.getElementById(name + '-torque-value').textContent =
                    current.torque + ' N m';
            });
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
    document.getElementById('positions').addEventListener('change', function (event) {
        setPositions(event.target.checked);
    });
    document.getElementById('rod-axes').addEventListener('change', function (event) {
        robot.rodAxes.forEach(function (axis) {
            axis.enabled = event.target.checked;
        });
    });
    document.getElementById('trail').addEventListener('change', function (event) {
        robot.physicalTrail.setVisible(event.target.checked);
        robot.targetTrail.setVisible(event.target.checked);
    });
    document.getElementById('reset').addEventListener('click', resetSimulation);
    document.getElementById('solve').addEventListener('click', function () {
        setDemo(false);
        solveTarget(true);
        syncVisuals();
        updateReadouts();
    });
    for (const id of ['target-x', 'target-y', 'target-z']) {
        document.getElementById(id).addEventListener('change', readTargetControls);
    }
    document.getElementById('pattern').addEventListener('change', function (event) {
        demoPattern = event.target.value;
        if (task.state === 'CIRCLE') {
            beginStage(task.state);
        }
    });
    document.getElementById('demo-speed').addEventListener('input', function (event) {
        demoSpeed = Number(event.target.value);
        document.getElementById('demo-speed-value').textContent =
            demoSpeed.toFixed(1) + 'x';
    });
    document.getElementById('payload').addEventListener('input', function (event) {
        payloadMass = Number(event.target.value);
        robot.platform.rigidbody.mass = PLATFORM_MASS + payloadMass;
    });
    document.getElementById('start-task').addEventListener('click', function () {
        setDemo(true);
        task.start();
    });
    document.getElementById('pause-task').addEventListener('click', function () {
        setDemo(false);
    });
    document.getElementById('step-task').addEventListener('click', function () {
        task.step();
    });
    syncControls();
}

function resizeCanvas() {
    const bounds = canvas.parentElement.getBoundingClientRect();
    app.resizeCanvas(Math.round(bounds.width), Math.round(bounds.height));
}

function stepPhysics(dt) {
    updatePhysics(dt);
    app.systems.rigidbody.step(dt);
}

function counts() {
    return {
        bodies: Object.keys(app.systems.rigidbody.store).length,
        collisions: Object.keys(app.systems.collision.store).length,
        joints: Object.keys(app.systems.joint.store).length,
        renderComponents: app.root.findComponents('render').length
    };
}

window.sample = {
    TIME_STEP: TIME_STEP,
    GRAVITY: GRAVITY,
    HOME_ANGLES: HOME_ANGLES,
    AMMO_URLS: AMMO_URLS,
    PLAYCANVAS_VERSION: PLAYCANVAS_VERSION,
    DeltaKinematics: DeltaKinematics,
    DeltaTrajectory: DeltaTrajectory,
    get app() { return app; },
    get robot() { return robot; },
    get task() { return task; },
    get targetPosition() { return targetPosition; },
    get commandPosition() { return commandPosition; },
    get targetReachable() { return targetReachable; },
    get demoPhase() { return demoPhase; },
    get patternTime() { return patternTime; },
    get device() { return device; },
    getJointAngle: getJointAngle,
    platformPosition: platformPosition,
    toPcVector: toPcVector,
    fromPcVector: fromPcVector,
    constraintError: constraintError,
    quaternionAngle: quaternionAngle,
    solveTarget: solveTarget,
    setDemo: setDemo,
    setPhysicsShapes: setPhysicsShapes,
    resetSimulation: resetSimulation,
    updateReadouts: updateReadouts,
    stopLoop: function () { manualMode = true; loop.stop(); },
    startLoop: function () { manualMode = false; loop.start(); },
    advanceFrame: function (milliseconds) {
        loop.advance(milliseconds / 1000);
        syncVisuals();
        updateReadouts();
    },
    advanceFixed: function (seconds, inspect) {
        for (let index = 0; index < Math.round(seconds / TIME_STEP); index++) {
            stepPhysics(TIME_STEP);
            if (inspect && inspect(index) === false) {
                break;
            }
        }
        syncVisuals();
        updateReadouts();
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
    const solver = app.systems.rigidbody.dynamicsWorld.getSolverInfo();
    solver?.set_m_numIterations?.(48);
    createMaterials();
    createStage();
    robot = createDeltaRobot();
    task = new DeltaTask({ enter: enterTaskState });
    task.reset();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    app.on('update', function (dt) {
        if (!manualMode) {
            loop.advance(dt);
        }
        syncVisuals();
        updateReadouts();
        if (document.getElementById('trail').checked && physicsTicks % 12 === 0) {
            robot.physicalTrail.add(robot.platform.getPosition());
            robot.physicalTrail.mark();
            robot.targetTrail.add(toPcVector(commandPosition));
            robot.targetTrail.mark();
        }
    });
    resizeCanvas();
    resizeObserver = new ResizeObserver(resizeCanvas);
    resizeObserver.observe(canvas.parentElement);
    setupControls();
    document.getElementById('status').textContent =
        (device.isWebGPU ? 'WebGPU' : 'WebGL 2') +
        ' | PlayCanvas ' + PLAYCANVAS_VERSION +
        ' | Ammo.js | Physics: 240 Hz';
    document.getElementById('controls').disabled = false;
    app.on('destroy', function () {
        resizeObserver?.disconnect();
        for (const value of Object.values(materials)) {
            destroyMaterial(value);
        }
    });
}

init().catch(reportError);
