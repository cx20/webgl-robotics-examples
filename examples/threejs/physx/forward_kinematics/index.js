import { THREE, TIME_STEP, DEG, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage,
    ShapeViewer, material, syncObject, disposeObject, objectCount, buildSixAxisArm, pointFromLeftHanded,
    rotationFromLeftHanded, toolPointLeftHanded, Trail, createFrameAxes } from '../physx-common.js';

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
    folded: [-75, -70, 130, 90, -100, 135]
};
// Auto Demo: each joint swings around its home angle (deg, rad/s). The peak
// rate of every joint stays below its speed limit.
const DEMO_AMPLITUDES = [75, 35, 55, 100, 70, 110];
const DEMO_FREQUENCIES = [0.25, 0.34, 0.42, 0.50, 0.57, 0.64];
// Joint servo: velocity command = command rate + gain * angle error, executed
// by the torque-limited PhysX velocity drive. The command rate (feed-forward)
// does the tracking; the gain only removes the remaining error.
const JOINT_GAIN = 6;
const JOINT_MAX_SPEED = 2.5;
// The joint command follows its target as a critically damped second-order
// system (natural frequency in rad/s) inside the joint speed limit. The
// acceleration limit, a multiple of the speed limit per second, is just high
// enough to brake from full speed without overshoot.
const FOLLOW_RATE = 6;
const FOLLOW_ACCELERATION = 13;
// Pose presets use a quintic joint move. Its acceleration limit is a multiple
// of the joint speed per second.
const JOINT_ACCELERATION = 2.5;
const MOVE_MIN_SECONDS = 0.4;
const GRAVITY = -9.81;

const canvas = document.getElementById('c');
let stage;
let world;
let robot;
let viewer;
let demoTime = 0;
let autoDemo = false;
let motion = null;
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

// The FK marker, its axes and the trail of the tool point.
function createFKVisualization(group) {
    const marker = new THREE.Mesh(new THREE.SphereGeometry(0.0375, 12, 12), material('#d32955'));
    group.add(marker);
    const axes = createFrameAxes(0.22);
    group.add(axes);
    const trail = new Trail(group, '#d32955', 240);
    return { marker: marker, axes: axes, trail: trail };
}

function createWorld() {
    world = new PhysicsWorld(GRAVITY);
    const group = new THREE.Group();
    stage.scene.add(group);
    robot = buildSixAxisArm(world, group, JOINT_SPECS, JOINT_SPECS.map(function (spec) { return spec.home; }));
    robot.group = group;
    robot.bodies.push(world.addStatic('floor', new THREE.Vector3(0, -0.05, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [12, 0.10, 12], friction: 0.8 }]));
    robot.fk = createFKVisualization(group);
    robot.fkError = { position: 0, orientation: 0 };
    viewer = new ShapeViewer(stage.scene);
    world.before.push(updateMotors);
}

function getJointAngle(joint) {
    return Articulation.angle(joint.record);
}

// Moves the joint command toward its target without a jump in speed. The
// target rate is fed forward, so a smoothly moving target is followed
// without lag.
function followTarget(joint, dt) {
    const speed = joint.spec.speed;
    const acceleration = clamp(
        FOLLOW_RATE * FOLLOW_RATE * (joint.target - joint.command) +
        2 * FOLLOW_RATE * (joint.targetRate - joint.commandRate),
        -FOLLOW_ACCELERATION * speed, FOLLOW_ACCELERATION * speed);
    joint.commandRate = clamp(joint.commandRate + acceleration * dt, -speed, speed);
    joint.command += joint.commandRate * dt;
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

// Joint-space move: every joint follows the same quintic time law, so all
// joints start and stop together. The current command rate is blended out,
// which lets a move start while the arm is still moving.
function startJointMove(angles) {
    let duration = MOVE_MIN_SECONDS;
    robot.joints.forEach(function (joint, index) {
        duration = Math.max(duration, quinticSeconds(Math.abs(angles[index] - joint.command),
            joint.spec.speed, joint.spec.speed * JOINT_ACCELERATION));
    });
    motion = {
        from: robot.joints.map(function (joint) { return joint.command; }),
        velocity: robot.joints.map(function (joint) { return joint.commandRate; }),
        to: angles.slice(),
        duration: duration,
        elapsed: 0
    };
}

// Advances the joint commands by one step: along the active quintic move, or
// following the joint targets.
function updateCommand(dt) {
    if (!motion) {
        for (const joint of robot.joints) {
            followTarget(joint, dt);
        }
        return;
    }
    motion.elapsed = Math.min(motion.duration, motion.elapsed + dt);
    const progress = motion.elapsed / motion.duration;
    const blend = smootherstep(progress);
    // The initial command rate decays linearly to zero over the move.
    const coast = motion.elapsed * (1 - progress / 2);
    robot.joints.forEach(function (joint, index) {
        const from = motion.from[index] + motion.velocity[index] * coast;
        const command = from + (motion.to[index] - from) * blend;
        joint.commandRate = (command - joint.command) / dt;
        joint.command = command;
    });
    if (progress >= 1) {
        motion = null;
    }
}

function updateMotors(dt) {
    if (autoDemo) {
        demoTime += dt;
        robot.joints.forEach(function (joint, index) {
            const phase = demoTime * DEMO_FREQUENCIES[index];
            joint.target = joint.spec.home + DEMO_AMPLITUDES[index] * Math.sin(phase);
            joint.targetRate = DEMO_AMPLITUDES[index] * DEMO_FREQUENCIES[index] * Math.cos(phase);
        });
    }
    for (const joint of robot.joints) {
        joint.target = clamp(joint.target, joint.spec.min, joint.spec.max);
    }
    updateCommand(dt);
    for (const joint of robot.joints) {
        // Outer position loop; the torque-limited PhysX drive closes the velocity loop.
        const error = (joint.command - getJointAngle(joint)) * DEG;
        Articulation.setVelocity(joint.record, clamp(
            joint.commandRate * DEG + JOINT_GAIN * error, -JOINT_MAX_SPEED, JOINT_MAX_SPEED));
    }
}

function formatVector(vector, units) {
    const factor = units === 'deg' ? 1 / DEG : 1;
    return [vector.x, vector.y, vector.z].map(function (value) {
        return (value * factor).toFixed(2);
    }).join(' / ') + (units === 'deg' ? ' deg' : ' m');
}

// The forward kinematics of the measured joint angles against the tool of the
// PhysX bodies. Both are in the left-handed frame of the Babylon.js sample.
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
        if (autoDemo) {
            document.getElementById(name + '-target').value = joint.target;
        }
    }
    const fk = RobotKinematics.forward(robot.joints.map(getJointAngle));
    const physical = toolPointLeftHanded(robot.links.tool);
    const positionError = LeftHanded.Vector3.Distance(fk.position, physical.position);
    const orientationError = 2 * Math.acos(clamp(
        Math.abs(LeftHanded.Quaternion.Dot(fk.rotation, physical.rotation)), 0, 1)) / DEG;
    robot.fk.marker.position.copy(pointFromLeftHanded(fk.position));
    robot.fk.axes.position.copy(robot.fk.marker.position);
    robot.fk.axes.quaternion.copy(rotationFromLeftHanded(fk.rotation));
    document.getElementById('fk-position').textContent = formatVector(fk.position);
    document.getElementById('physics-position').textContent = formatVector(physical.position);
    document.getElementById('fk-orientation').textContent = formatVector(fk.rotation.toEulerAngles(), 'deg');
    document.getElementById('position-error').textContent = (positionError * 1000).toFixed(2) + ' mm';
    document.getElementById('orientation-error').textContent = orientationError.toFixed(2) + ' deg';
    robot.fkError = { position: positionError, orientation: orientationError };
}

function draw() {
    for (const entry of robot.meshes) {
        syncObject(entry.body.actor, entry.mesh);
    }
    viewer.update();
    updateReadouts();
    robot.fk.trail.add(robot.fk.marker.position);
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
    robot.joints.forEach(function (joint, index) { joint.target = pose[index]; });
    startJointMove(pose);
    syncTargetControls();
}

function setDemo(enabled) {
    autoDemo = enabled;
    demoTime = 0;
    motion = null;
    // A target set by hand does not move, so nothing is fed forward.
    robot.joints.forEach(function (joint) { joint.targetRate = 0; });
    document.getElementById('demo').checked = enabled;
    document.getElementById('pose').disabled = enabled;
    for (const joint of robot.joints) {
        document.getElementById(joint.spec.name + '-target').disabled = enabled;
    }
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
    robot.fk.trail.dispose();
    stage.scene.remove(robot.group);
    disposeObject(robot.group);
    world.release();
    demoTime = 0;
    autoDemo = false;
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
    document.getElementById('fk-axes').checked = true;
    document.getElementById('trail').checked = true;
    document.getElementById('pose').value = 'home';
    setDemo(true);
    setPhysicsShapes(true);
    for (const joint of robot.joints) {
        const name = joint.spec.name;
        document.getElementById(name + '-torque').value = joint.torque;
        document.getElementById(name + '-torque-value').textContent = joint.torque + ' N m';
    }
    syncTargetControls();
    draw();
}

function findJoint(name) {
    return robot.joints.find(function (entry) { return entry.spec.name === name; });
}

function setupControls() {
    const container = document.getElementById('joints');
    for (const spec of JOINT_SPECS) {
        const section = document.createElement('section');
        section.className = 'joint';
        section.innerHTML = '<h2 style="color:' + spec.color + '">' + spec.name + ' / ' + spec.label + '</h2>' +
            '<label for="' + spec.name + '-target">' + spec.name + ' target angle' +
            '<output id="' + spec.name + '-target-value"></output></label>' +
            '<input id="' + spec.name + '-target" type="range" min="' + spec.min + '" max="' + spec.max + '" step="1">' +
            '<div class="reading">Current angle <output id="' + spec.name + '-current"></output></div>' +
            '<label for="' + spec.name + '-torque">' + spec.name + ' max torque' +
            '<output id="' + spec.name + '-torque-value"></output></label>' +
            '<input id="' + spec.name + '-torque" type="range" min="0" max="150" step="1">';
        container.appendChild(section);
        document.getElementById(spec.name + '-target').addEventListener('input', function (event) {
            const joint = findJoint(spec.name);
            joint.target = Number(event.target.value);
            // A slider takes over from a running preset move.
            motion = null;
            document.getElementById(spec.name + '-target-value').textContent = joint.target.toFixed(1) + ' deg';
            document.getElementById('pose').value = '';
        });
        document.getElementById(spec.name + '-torque').addEventListener('input', function (event) {
            const joint = findJoint(spec.name);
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
    document.getElementById('fk-axes').addEventListener('change', function (event) {
        robot.fk.axes.visible = event.target.checked;
    });
    document.getElementById('trail').addEventListener('change', function (event) {
        robot.fk.trail.line.visible = event.target.checked;
    });
    document.getElementById('reset').addEventListener('click', resetSimulation);
    syncControls();
}

// The state and functions that tests/threejs-physx/forward_kinematics.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    GRAVITY: GRAVITY,
    JOINT_SPECS: JOINT_SPECS,
    POSES: POSES,
    Articulation: Articulation,
    get robot() { return robot; },
    get world() { return world; },
    get autoDemo() { return autoDemo; },
    get demoTime() { return demoTime; },
    getJointAngle: getJointAngle,
    applyPose: applyPose,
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
