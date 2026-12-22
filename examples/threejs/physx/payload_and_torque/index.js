import { THREE, TIME_STEP, DEG, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage,
    ShapeViewer, material, syncObject, disposeObject, objectCount, buildSixAxisArm, pointFromLeftHanded,
    rotationFromLeftHanded, toolPointLeftHanded, Trail, createFrameAxes, bodyPose } from '../physx-common.js';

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
// Auto Demo: the joints swing (deg, rad/s) around a compact pose that keeps
// the forearm and the tool fairly upright. The elbow and the wrist carry the
// arm's own weight as well as the payload, and in this range they hold the
// 2 kg payload with a margin, while 5 kg and 10 kg exceed them.
// The joints are commanded directly, and the target pose shows where the
// forward kinematics puts the tool.
const DEMO_CENTER = [0, -20, 30, 20, 15, 0];
const DEMO_AMPLITUDES = [40, 12, 15, 35, 15, 40];
const DEMO_FREQUENCIES = [0.22, 0.30, 0.37, 0.43, 0.49, 0.55];
// The demo motion fades in over this time, so it starts without a jump in speed.
const DEMO_RAMP_SECONDS = 2;
// The arm already carries the payload when it moves to the demo pose, so the
// move is slow enough for the elbow to lift it.
const DEMO_APPROACH_SECONDS = 3;
// Joint servo: velocity command = command rate + gain * angle error, executed
// by the torque-limited PhysX velocity drive.
const JOINT_GAIN = 6;
// A saturated joint that has fallen behind returns at this speed at most.
const JOINT_MAX_SPEED = 1.5;
// Joint moves: acceleration limit as a multiple of the joint speed per second.
const JOINT_ACCELERATION = 2.5;
const MOVE_MIN_SECONDS = 0.4;
// Time to coast to rest when Auto Demo is switched off.
const STOP_SECONDS = 0.4;
// IK settings for confirming that a joint pose solves its own target pose.
const TRACKING_IK = {
    maxIterations: 12,
    damping: 0.05,
    maxStepDegrees: 5,
    positionTolerance: 0.00002,
    orientationTolerance: 0.002 * DEG,
    multiStart: false
};
const GRAVITY = -9.81;
// The payload is a 0.36 m cube fixed to the tool flange.
const PAYLOAD_SIZE = 0.36;
// A removed payload keeps a tiny mass without gravity, so the arm keeps its
// links; PhysX needs a positive mass on every link.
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
let stage;
let world;
let robot;
let viewer;
let demoTime = 0;
let autoDemo = false;
let targetPose;
let ikResult = null;
let physicsTicks = 0;
let motion = null;
let demoTracing = false;
// True once the user has set a target by hand; continuous tracking then keeps
// solving for it.
let manualGoal = false;
let payloadMass = 2;
let payloadEnabled = true;
let payloadDemoStep = -1;
let running = false;
let lastFrame = null;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    running = false;
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

function createVisualization(group) {
    const marker = new THREE.Mesh(new THREE.SphereGeometry(0.0375, 12, 12), material('#d32955'));
    group.add(marker);
    const axes = createFrameAxes(0.22);
    group.add(axes);
    const trail = new Trail(group, '#d32955', 240);
    const targetMarker = new THREE.Mesh(new THREE.SphereGeometry(0.06, 16, 16), material('#139b64'));
    group.add(targetMarker);
    const targetAxes = createFrameAxes(0.30);
    group.add(targetAxes);
    return { marker: marker, axes: axes, trail: trail, targetMarker: targetMarker, targetAxes: targetAxes };
}

function createWorld() {
    world = new PhysicsWorld(GRAVITY);
    const group = new THREE.Group();
    stage.scene.add(group);
    robot = buildSixAxisArm(world, group, JOINT_SPECS, JOINT_SPECS.map(function (spec) { return spec.home; }), {
        // The payload is a link fixed to the tool flange.
        extraLinks: function (parts) {
            const center = parts.toolEnd.clone().add(new THREE.Vector3(0, 0.34, 0).applyQuaternion(parts.rotation));
            parts.links.payload = parts.link('payload', parts.links.tool,
                { type: 'box', size: [PAYLOAD_SIZE, PAYLOAD_SIZE, PAYLOAD_SIZE] }, center, parts.rotation,
                payloadEnabled ? payloadMass : NO_PAYLOAD_MASS, '#d14f4f');
            parts.articulation.fixed(parts.links.payload);
        }
    });
    robot.group = group;
    robot.payloadMesh = robot.meshes.find(function (entry) { return entry.body === robot.links.payload; }).mesh;
    robot.payloadMesh.material.transparent = true;
    robot.bodies.push(world.addStatic('floor', new THREE.Vector3(0, -0.05, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [12, 0.10, 12], friction: 0.8 }]));
    robot.view = createVisualization(group);
    robot.ikError = { position: 0, orientation: 0 };
    targetPose = RobotKinematics.forward(JOINT_SPECS.map(function (spec) { return spec.home; }));
    ikResult = null;
    physicsTicks = 0;
    viewer = new ShapeViewer(stage.scene);
    world.before.push(updateMotors);
}

function getJointAngle(joint) {
    return Articulation.angle(joint.record);
}

function smootherstep(value) {
    const x = clamp(value, 0, 1);
    return x * x * x * (x * (6 * x - 15) + 10);
}

// Shortest time for a rest-to-rest quintic move within a speed and an
// acceleration limit (peak speed 1.875 d / T, peak acceleration 5.774 d / T^2).
function quinticSeconds(distance, speed, acceleration) {
    return Math.max(1.875 * distance / speed, Math.sqrt(5.774 * distance / acceleration));
}

function commandAngles() {
    return robot.joints.map(function (joint) { return joint.command; });
}

// Joint-space move: every joint follows the same quintic time law, so all
// joints start and stop together. The current command rate is blended out,
// which lets a new move start while another one is still running.
function startJointMove(angles, seconds) {
    let duration = seconds || MOVE_MIN_SECONDS;
    if (!seconds) {
        robot.joints.forEach(function (joint, index) {
            duration = Math.max(duration, quinticSeconds(Math.abs(angles[index] - joint.command),
                joint.spec.speed, joint.spec.speed * JOINT_ACCELERATION));
        });
    }
    motion = {
        from: commandAngles(),
        velocity: robot.joints.map(function (joint) { return joint.commandRate; }),
        to: angles.slice(),
        duration: duration,
        elapsed: 0
    };
}

// Lets the arm coast to rest from its current command rate.
function stopSmoothly() {
    startJointMove(robot.joints.map(function (joint) {
        return joint.command + joint.commandRate * STOP_SECONDS / 2;
    }), STOP_SECONDS);
}

// Auto Demo step: command the joints along their path. The target pose and
// the IK diagnostics show the pose that these joint angles produce.
function traceDemo(dt) {
    demoTime += dt;
    const scale = smootherstep(demoTime / DEMO_RAMP_SECONDS);
    const angles = robot.joints.map(function (joint, index) {
        return DEMO_CENTER[index] + scale * DEMO_AMPLITUDES[index] * Math.sin(demoTime * DEMO_FREQUENCIES[index]);
    });
    setTargetFromAngles(angles, false);
    robot.joints.forEach(function (joint, index) {
        joint.target = angles[index];
        joint.command = angles[index];
    });
    if (physicsTicks % 10 === 0) {
        ikResult = InverseKinematics.solve(angles, targetPose, JOINT_SPECS, TRACKING_IK);
    }
}

// Advances the joint commands by one step.
function updateCommand(dt) {
    const previous = commandAngles();
    if (motion) {
        motion.elapsed = Math.min(motion.duration, motion.elapsed + dt);
        const progress = motion.elapsed / motion.duration;
        const blend = smootherstep(progress);
        // The initial command rate decays linearly to zero over the move.
        const coast = motion.elapsed * (1 - progress / 2);
        robot.joints.forEach(function (joint, index) {
            const from = motion.from[index] + motion.velocity[index] * coast;
            joint.command = clamp(from + (motion.to[index] - from) * blend, joint.spec.min, joint.spec.max);
        });
        if (progress >= 1) {
            motion = null;
        }
    } else if (autoDemo) {
        // The demo path starts once the arm has reached its centre pose.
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
    if (!autoDemo && manualGoal && document.getElementById('continuous').checked && physicsTicks % 10 === 0) {
        solveTarget(false);
    }
    updateCommand(dt);
    if (autoDemo && demoTracing) {
        updatePayloadDemo();
    }
    for (const joint of robot.joints) {
        const error = (joint.command - getJointAngle(joint)) * DEG;
        Articulation.setVelocity(joint.record, clamp(
            joint.commandRate * DEG + JOINT_GAIN * error, -JOINT_MAX_SPEED, JOINT_MAX_SPEED));
    }
}

function updatePayloadDemo() {
    const step = Math.floor(demoTime / 6) % PAYLOAD_STAGES.length;
    if (step !== payloadDemoStep) {
        payloadDemoStep = step;
        const entry = PAYLOAD_STAGES[step];
        setPayload(entry.mass, entry.mass > 0);
        document.getElementById('demo-stage').textContent = entry.label;
    }
}

// Mass and inertia (kg m^2) of the payload cube; a removed payload has no
// gravity.
function setPayload(mass, enabled) {
    payloadMass = clamp(Number(mass), 0, 10);
    payloadEnabled = Boolean(enabled) && payloadMass > 0;
    if (robot && robot.links.payload) {
        const PhysX = world.PhysX;
        const link = robot.links.payload.actor;
        const value = payloadEnabled ? payloadMass : NO_PAYLOAD_MASS;
        link.setMass(value);
        const moment = value * PAYLOAD_SIZE * PAYLOAD_SIZE / 6;
        const moments = new PhysX.PxVec3(moment, moment, moment);
        link.setMassSpaceInertiaTensor(moments);
        PhysX.destroy(moments);
        link.setActorFlag(PhysX.PxActorFlagEnum.eDISABLE_GRAVITY, !payloadEnabled);
        robot.payloadMesh.material.opacity = payloadEnabled ? 0.9 : 0;
        robot.payloadMesh.visible = payloadEnabled;
    }
    document.getElementById('payload-mass').value = payloadMass;
    document.getElementById('payload-mass-value').textContent = payloadMass.toFixed(1) + ' kg';
    document.getElementById('payload-enabled').checked = payloadEnabled;
}

// Torque of the weight of some bodies about the axis of a joint (N m). It is
// positive when the weight turns the joint toward larger angles.
function weightTorque(joint, bodies) {
    const frame = Articulation.pivotAndAxis(joint.record);
    const axis = frame.axis.normalize();
    return bodies.reduce(function (sum, body) {
        const force = new THREE.Vector3(0, world.gravity() * body.actor.getMass(), 0);
        return sum + bodyPose(body).position.sub(frame.pivot).cross(force).dot(axis);
    }, 0);
}

function calculatePayloadTorque(joint) {
    return payloadEnabled ? weightTorque(joint, [robot.links.payload]) : 0;
}

// Torque of the arm's own weight: the links and the tool beyond the joint.
function calculateArmTorque(joint) {
    const beyond = robot.joints.slice(robot.joints.indexOf(joint));
    return weightTorque(joint, beyond.map(function (entry) { return entry.record.child; })
        .concat(robot.links.tool));
}

function formatTorque(value) {
    const text = value.toFixed(1);
    return Number(text) === 0 ? '0.0' : (value > 0 ? '+' : '') + text;
}

function quaternionAngle(a, b) {
    return 2 * Math.acos(clamp(Math.abs(LeftHanded.Quaternion.Dot(a, b)), 0, 1)) / DEG;
}

function formatVector(vector) {
    return [vector.x, vector.y, vector.z].map(function (value) { return value.toFixed(2); }).join(' / ') + ' m';
}

function updateReadouts() {
    for (const joint of robot.joints) {
        const name = joint.spec.name;
        const angle = getJointAngle(joint);
        if (!Number.isFinite(angle)) {
            reportError(new Error('Non-finite physics state. Reload the page to restart.'));
            return;
        }
        document.getElementById(name + '-current').textContent = angle.toFixed(1) + ' deg';
        document.getElementById(name + '-target-value').textContent = joint.target.toFixed(1) + ' deg';
        document.getElementById(name + '-target').value = joint.target;
        const armTorque = calculateArmTorque(joint);
        const payloadTorque = calculatePayloadTorque(joint);
        // The two can pull against each other, so they are added with their signs.
        const gravityTorque = Math.abs(armTorque + payloadTorque);
        const torqueUse = joint.torque > 0 ? gravityTorque / joint.torque : Infinity;
        joint.armTorque = armTorque;
        joint.payloadTorque = payloadTorque;
        joint.torqueUse = torqueUse;
        document.getElementById(name + '-parts').textContent =
            formatTorque(armTorque) + ' / ' + formatTorque(payloadTorque) + ' N m';
        document.getElementById(name + '-load').textContent = gravityTorque.toFixed(1) + ' N m / ' +
            (Number.isFinite(torqueUse) ? (torqueUse * 100).toFixed(0) + '%' : 'infinite');
    }
    const fk = RobotKinematics.forward(robot.joints.map(getJointAngle));
    const view = robot.view;
    view.marker.position.copy(pointFromLeftHanded(fk.position));
    view.axes.position.copy(view.marker.position);
    view.axes.quaternion.copy(rotationFromLeftHanded(fk.rotation));
    view.targetMarker.position.copy(pointFromLeftHanded(targetPose.position));
    view.targetAxes.position.copy(view.targetMarker.position);
    view.targetAxes.quaternion.copy(rotationFromLeftHanded(targetPose.rotation));
    if (autoDemo) {
        syncTargetPoseControls();
    }
    const physical = toolPointLeftHanded(robot.links.tool);
    const physicalPositionError = LeftHanded.Vector3.Distance(targetPose.position, physical.position);
    const physicalOrientationError = quaternionAngle(targetPose.rotation, physical.rotation);
    const result = ikResult;
    document.getElementById('ik-position').textContent = result ? formatVector(result.pose.position) : 'Not solved';
    document.getElementById('physics-position').textContent = formatVector(physical.position);
    document.getElementById('position-error').textContent = result ? (result.positionError * 1000).toFixed(2) + ' mm' : '--';
    document.getElementById('orientation-error').textContent = result ? result.orientationError.toFixed(2) + ' deg' : '--';
    document.getElementById('physical-error').textContent =
        (physicalPositionError * 1000).toFixed(1) + ' mm / ' + physicalOrientationError.toFixed(2) + ' deg';
    document.getElementById('iterations').textContent = result
        ? result.iterations + ' / ' + result.manipulability.toExponential(1) : '--';
    document.getElementById('ik-status').textContent = result ? result.status : 'Ready';
    robot.ikError = { position: physicalPositionError, orientation: physicalOrientationError };
    const highest = robot.joints.reduce(function (current, joint) {
        return joint.torqueUse > current.torqueUse ? joint : current;
    }, robot.joints[0]);
    document.getElementById('payload-force').textContent =
        (payloadEnabled ? payloadMass * Math.abs(world.gravity()) : 0).toFixed(1) + ' N';
    document.getElementById('max-torque-use').textContent = highest.spec.name + ': ' +
        (Number.isFinite(highest.torqueUse) ? (highest.torqueUse * 100).toFixed(0) + '%' : 'infinite');
    const loadState = document.getElementById('load-state');
    loadState.textContent = highest.torqueUse > 1 ? 'Motor capacity exceeded' :
        (highest.torqueUse > 0.8 ? 'Near saturation' : 'Within capacity');
    loadState.className = highest.torqueUse > 1 ? 'exceeded' : (highest.torqueUse > 0.8 ? 'near' : 'within');
    if (!autoDemo) {
        document.getElementById('demo-stage').textContent =
            payloadEnabled ? 'Manual: ' + payloadMass.toFixed(1) + ' kg payload' : 'Manual: payload removed';
    }
}

// Solves the IK for targetPose and starts a joint move to the solution. The
// previous solution is the seed, so solving the same pose again changes nothing.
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
    if (result.angles.some(function (angle, index) { return Math.abs(angle - heading[index]) > 0.01; })) {
        startJointMove(result.angles);
    }
    syncTargetControls();
    return result;
}

// The target fields hold the left-handed numbers of the Babylon.js sample.
function readTargetControls() {
    const position = new LeftHanded.Vector3(
        Number(document.getElementById('target-x').value),
        Number(document.getElementById('target-y').value),
        Number(document.getElementById('target-z').value));
    if (!position.asArray().every(Number.isFinite)) {
        throw new Error('Target position must contain finite numbers.');
    }
    const pitch = Number(document.getElementById('target-pitch').value) * DEG;
    const yaw = Number(document.getElementById('target-yaw').value) * DEG;
    const roll = Number(document.getElementById('target-roll').value) * DEG;
    targetPose = { position: position, rotation: LeftHanded.Quaternion.FromEulerAngles(pitch, yaw, roll) };
    document.getElementById('pose').value = '';
    solveTarget(true);
    updateReadouts();
}

function syncTargetPoseControls() {
    const euler = targetPose.rotation.toEulerAngles();
    document.getElementById('target-x').value = targetPose.position.x.toFixed(3);
    document.getElementById('target-y').value = targetPose.position.y.toFixed(3);
    document.getElementById('target-z').value = targetPose.position.z.toFixed(3);
    document.getElementById('target-pitch').value = (euler.x / DEG).toFixed(1);
    document.getElementById('target-yaw').value = (euler.y / DEG).toFixed(1);
    document.getElementById('target-roll').value = (euler.z / DEG).toFixed(1);
}

function setTargetFromAngles(angles, syncControls) {
    const pose = RobotKinematics.forward(angles);
    targetPose = { position: pose.position.clone(), rotation: pose.rotation.clone() };
    if (syncControls !== false) {
        syncTargetPoseControls();
    }
}

function draw() {
    for (const entry of robot.meshes) {
        syncObject(entry.body.actor, entry.mesh);
    }
    viewer.update();
    updateReadouts();
    robot.view.trail.add(robot.view.marker.position);
    stage.render();
}

function frame(time) {
    if (!running) {
        return;
    }
    try {
        world.advance(lastFrame === null ? 0 : time - lastFrame);
        lastFrame = time;
        draw();
        requestAnimationFrame(frame);
    } catch (error) {
        reportError(error);
    }
}

function startLoop() {
    if (!running) {
        running = true;
        lastFrame = null;
        requestAnimationFrame(frame);
    }
}

function stopLoop() {
    running = false;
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
    if (enabled) {
        // The demo path starts at its centre pose, so move there first.
        if (commandAngles().some(function (angle, index) { return Math.abs(angle - DEMO_CENTER[index]) > 0.01; })) {
            setTargetFromAngles(DEMO_CENTER, false);
            robot.joints.forEach(function (joint, index) { joint.target = DEMO_CENTER[index]; });
            startJointMove(DEMO_CENTER, DEMO_APPROACH_SECONDS);
        }
    } else if (autoDemo && demoTracing) {
        stopSmoothly();
    }
    autoDemo = enabled;
    demoTracing = false;
    manualGoal = false;
    demoTime = 0;
    document.getElementById('demo').checked = enabled;
    document.getElementById('pose').disabled = enabled;
    document.getElementById('solve').disabled = enabled;
    for (const id of ['target-x', 'target-y', 'target-z', 'target-pitch', 'target-yaw', 'target-roll']) {
        document.getElementById(id).disabled = enabled;
    }
    document.getElementById('payload-mass').disabled = enabled;
    document.getElementById('payload-enabled').disabled = enabled;
}

function setPhysicsShapes(visible) {
    for (const body of robot.bodies) {
        if (visible) {
            viewer.show(body);
        } else {
            viewer.hide(body);
        }
    }
}

function resetSimulation() {
    viewer.dispose();
    robot.view.trail.dispose();
    stage.scene.remove(robot.group);
    disposeObject(robot.group);
    world.release();
    demoTime = 0;
    autoDemo = false;
    motion = null;
    demoTracing = false;
    manualGoal = false;
    payloadMass = 2;
    payloadEnabled = true;
    payloadDemoStep = -1;
    createWorld();
    syncControls();
}

function syncTargetControls() {
    for (const joint of robot.joints) {
        const name = joint.spec.name;
        document.getElementById(name + '-target').value = joint.target;
        document.getElementById(name + '-target-value').textContent = joint.target.toFixed(1) + ' deg';
    }
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    document.getElementById('axes').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('target-axes').checked = true;
    document.getElementById('trail').checked = true;
    document.getElementById('pose').value = 'home';
    document.getElementById('continuous').checked = true;
    setDemo(true);
    setPhysicsShapes(true);
    setPayload(2, true);
    for (const joint of robot.joints) {
        const name = joint.spec.name;
        document.getElementById(name + '-torque').value = joint.torque;
        document.getElementById(name + '-torque-value').textContent = joint.torque + ' N m';
    }
    ikResult = InverseKinematics.solve(DEMO_CENTER, targetPose, JOINT_SPECS, TRACKING_IK);
    syncTargetControls();
    syncTargetPoseControls();
    draw();
}

function setupControls() {
    const container = document.getElementById('joints');
    for (const spec of JOINT_SPECS) {
        const section = document.createElement('section');
        section.className = 'joint';
        section.innerHTML = '<h2 style="color:' + spec.color + '">' + spec.name + ' / ' + spec.label + '</h2>' +
            '<label for="' + spec.name + '-target">' + spec.name + ' IK solution angle' +
            '<output id="' + spec.name + '-target-value"></output></label>' +
            '<input id="' + spec.name + '-target" type="range" min="' + spec.min + '" max="' + spec.max + '" step="1" disabled>' +
            '<div class="reading">Current angle <output id="' + spec.name + '-current"></output></div>' +
            '<div class="reading">Arm / payload torque <output id="' + spec.name + '-parts"></output></div>' +
            '<div class="reading">Total / capacity <output id="' + spec.name + '-load"></output></div>' +
            '<label for="' + spec.name + '-torque">' + spec.name + ' max torque' +
            '<output id="' + spec.name + '-torque-value"></output></label>' +
            '<input id="' + spec.name + '-torque" type="range" min="0" max="150" step="1">';
        container.appendChild(section);
        document.getElementById(spec.name + '-torque').addEventListener('input', function (event) {
            const joint = robot.joints.find(function (entry) { return entry.spec.name === spec.name; });
            joint.torque = Number(event.target.value);
            Articulation.setTorque(joint.record, joint.torque);
            document.getElementById(spec.name + '-torque-value').textContent = joint.torque + ' N m';
        });
    }
    document.getElementById('pose').addEventListener('change', function (event) {
        if (event.target.value) {
            applyPose(event.target.value);
        }
    });
    document.getElementById('gravity').addEventListener('change', function (event) {
        world.setGravity(event.target.checked ? GRAVITY : 0);
    });
    document.getElementById('demo').addEventListener('change', function (event) { setDemo(event.target.checked); });
    document.getElementById('axes').addEventListener('change', function (event) {
        robot.axes.forEach(function (axis) { axis.visible = event.target.checked; });
    });
    document.getElementById('shapes').addEventListener('change', function (event) { setPhysicsShapes(event.target.checked); });
    document.getElementById('target-axes').addEventListener('change', function (event) {
        robot.view.targetAxes.visible = event.target.checked;
    });
    document.getElementById('trail').addEventListener('change', function (event) {
        robot.view.trail.line.visible = event.target.checked;
    });
    document.getElementById('reset').addEventListener('click', resetSimulation);
    document.getElementById('solve').addEventListener('click', function () { solveTarget(true); updateReadouts(); });
    for (const id of ['target-x', 'target-y', 'target-z', 'target-pitch', 'target-yaw', 'target-roll']) {
        document.getElementById(id).addEventListener('change', readTargetControls);
    }
    document.getElementById('payload-mass').addEventListener('input', function (event) {
        setPayload(Number(event.target.value), document.getElementById('payload-enabled').checked);
    });
    document.getElementById('payload-enabled').addEventListener('change', function (event) {
        setPayload(payloadMass, event.target.checked);
    });
    syncControls();
}

// The state and functions that tests/threejs-physx/payload_and_torque.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    GRAVITY: GRAVITY,
    JOINT_SPECS: JOINT_SPECS,
    POSES: POSES,
    DEMO_CENTER: DEMO_CENTER,
    TRACKING_IK: TRACKING_IK,
    Articulation: Articulation,
    get robot() { return robot; },
    get world() { return world; },
    get autoDemo() { return autoDemo; },
    get demoTime() { return demoTime; },
    get demoTracing() { return demoTracing; },
    get motion() { return motion; },
    get targetPose() { return targetPose; },
    set targetPose(value) { targetPose = value; },
    get ikResult() { return ikResult; },
    get payloadMass() { return payloadMass; },
    get payloadEnabled() { return payloadEnabled; },
    PAYLOAD_STAGES: PAYLOAD_STAGES,
    setPayload: setPayload,
    calculatePayloadTorque: calculatePayloadTorque,
    calculateArmTorque: calculateArmTorque,
    getJointAngle: getJointAngle,
    commandAngles: commandAngles,
    applyPose: applyPose,
    solveTarget: solveTarget,
    setTargetFromAngles: setTargetFromAngles,
    setDemo: setDemo,
    setPhysicsShapes: setPhysicsShapes,
    resetSimulation: resetSimulation,
    updateReadouts: updateReadouts,
    startLoop: startLoop,
    stopLoop: stopLoop,
    advanceFrame: function (milliseconds) { world.advance(milliseconds); },
    draw: draw,
    get stage() { return stage; },
    counts: function () {
        return { shapes: shapeCount(), bodies: robot.bodies.length, objects: objectCount(stage.scene),
            wireframes: viewer.entries.size };
    }
};

async function init() {
    stage = createStage(canvas, { alpha: -Math.PI / 2.5, beta: Math.PI / 2.9, radius: 5.6,
        target: new THREE.Vector3(0, 1.35, 0) });
    await loadPhysX();
    const gl = stage.renderer.getContext();
    document.getElementById('status').textContent = (gl instanceof WebGL2RenderingContext ? 'WebGL 2' : 'WebGL 1') +
        ' | PhysX ' + physxVersion() + ' | Physics: 240 Hz';
    createWorld();
    setupControls();
    document.getElementById('controls').disabled = false;
    startLoop();
}

init().catch(reportError);
