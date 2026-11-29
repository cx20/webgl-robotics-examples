import { THREE, TIME_STEP, DEG, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation,
    createStage, ShapeViewer, material, syncObject, disposeObject, objectCount } from '../physx-common.js';

const JOINT_SPECS = [
    { name: 'J1', label: 'Base yaw', min: -150, max: 150, home: 0, torque: 100, speed: 45, color: '#387ace' },
    { name: 'J2', label: 'Shoulder pitch', min: -80, max: 80, home: -25, torque: 90, speed: 45, color: '#e89538' },
    { name: 'J3', label: 'Elbow pitch', min: -135, max: 135, home: 60, torque: 45, speed: 45, color: '#20a69a' }
];
// Joint axes. The scene mirrors Z against the Babylon.js sample, so a yaw
// about -Y here is the yaw about +Y there, and the arm takes the same pose
// at the same angles.
const YAW_AXIS = new THREE.Vector3(0, -1, 0);
const PITCH_AXIS = new THREE.Vector3(0, 0, 1);
// Auto Demo: each joint swings around its home angle (deg, rad/s).
const DEMO_AMPLITUDES = [85, 25, 35];
const DEMO_FREQUENCIES = [0.35, 0.5, 0.65];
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
const GRAVITY = -9.81;

const canvas = document.getElementById('c');
let stage;
let world;
let robot;
let viewer;
let demoTime = 0;
let autoDemo = false;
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

function rotation(axis, degrees) {
    return new THREE.Quaternion().setFromAxisAngle(axis, degrees * DEG);
}

function along(rotationValue, length) {
    return new THREE.Vector3(0, length, 0).applyQuaternion(rotationValue);
}

function createRobot() {
    const group = new THREE.Group();
    stage.scene.add(group);
    const meshes = [];
    const axes = [];
    const articulation = new Articulation(world);
    const shoulder = new THREE.Vector3(0, 0.60, 0);
    const upperRotation = rotation(PITCH_AXIS, JOINT_SPECS[1].home);
    const foreRotation = upperRotation.clone().multiply(rotation(PITCH_AXIS, JOINT_SPECS[2].home));
    const elbow = shoulder.clone().add(along(upperRotation, 1.20));
    const wrist = elbow.clone().add(along(foreRotation, 1.00));

    function link(name, parent, shape, position, rotationValue, mass, color) {
        const record = articulation.addLink(name, parent, position, rotationValue, mass, [shape]);
        const geometry = shape.type === 'box'
            ? new THREE.BoxGeometry(shape.size[0], shape.size[1], shape.size[2])
            : new THREE.CylinderGeometry(shape.radius, shape.radius, shape.height, 48);
        const mesh = new THREE.Mesh(geometry, material(color));
        mesh.castShadow = true;
        mesh.receiveShadow = true;
        group.add(mesh);
        meshes.push({ body: record, mesh: mesh });
        return record;
    }

    const identity = new THREE.Quaternion();
    const base = link('base', null, { type: 'box', size: [0.85, 0.30, 0.85] },
        new THREE.Vector3(0, 0.15, 0), identity, 20, '#48576b');
    const turntable = link('rotating-base', base, { type: 'cylinder', radius: 0.28, height: 0.24, segments: 48 },
        new THREE.Vector3(0, 0.42, 0), identity, 3, JOINT_SPECS[0].color);
    const upper = link('upper-arm', turntable, { type: 'box', size: [0.20, 1.20, 0.24] },
        shoulder.clone().add(along(upperRotation, 0.60)), upperRotation, 2, JOINT_SPECS[1].color);
    const fore = link('forearm', upper, { type: 'box', size: [0.16, 1.00, 0.20] },
        elbow.clone().add(along(foreRotation, 0.50)), foreRotation, 1.5, JOINT_SPECS[2].color);
    const tool = link('end-effector', fore, { type: 'box', size: [0.30, 0.20, 0.25] },
        wrist.clone().add(along(foreRotation, 0.10)), foreRotation, 0.5, '#7c63b6');

    function joint(spec, child, pivot, axis) {
        const record = articulation.revolute(child, pivot, axis, spec, spec.home);
        // The axis marker and the joint cover move with the bodies.
        const parentMesh = meshes.find(function (entry) { return entry.body === child.parent; }).mesh;
        const childMesh = meshes.find(function (entry) { return entry.body === child; }).mesh;
        const localPivot = pivot.clone().sub(child.parent.position).applyQuaternion(child.parent.rotation.clone().invert());
        const localAxis = axis.clone().applyQuaternion(child.parent.rotation.clone().invert());
        const marker = new THREE.Line(new THREE.BufferGeometry().setFromPoints([
            localPivot.clone().addScaledVector(localAxis, -0.48), localPivot.clone().addScaledVector(localAxis, 0.48)]),
        new THREE.LineBasicMaterial({ color: new THREE.Color(spec.color) }));
        parentMesh.add(marker);
        axes.push(marker);
        if (spec.name !== 'J1') {
            const cover = new THREE.Mesh(new THREE.CylinderGeometry(0.15, 0.15, 0.32, 32), material('#d4dce6'));
            cover.position.copy(pivot.clone().sub(child.position).applyQuaternion(child.rotation.clone().invert()));
            cover.rotation.x = Math.PI / 2;
            cover.castShadow = true;
            childMesh.add(cover);
        }
        return { spec: spec, record: record, target: spec.home, targetRate: 0, command: spec.home, commandRate: 0,
            torque: spec.torque };
    }

    const joints = [
        joint(JOINT_SPECS[0], turntable, new THREE.Vector3(0, 0.30, 0), YAW_AXIS),
        joint(JOINT_SPECS[1], upper, shoulder, PITCH_AXIS),
        joint(JOINT_SPECS[2], fore, elbow, PITCH_AXIS)
    ];
    articulation.fixed(tool);
    articulation.finish();
    const ground = world.addStatic('floor', new THREE.Vector3(0, -0.05, 0), identity,
        [{ type: 'box', size: [12, 0.10, 12], friction: 0.8 }]);
    return { joints: joints, articulation: articulation, bodies: articulation.links.concat([ground]),
        meshes: meshes, axes: axes, group: group };
}

function createWorld() {
    world = new PhysicsWorld(GRAVITY);
    robot = createRobot();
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
        followTarget(joint, dt);
    }
    for (const joint of robot.joints) {
        // Outer position loop; the torque-limited PhysX drive closes the velocity loop.
        const error = (joint.command - getJointAngle(joint)) * DEG;
        Articulation.setVelocity(joint.record, clamp(
            joint.commandRate * DEG + JOINT_GAIN * error, -JOINT_MAX_SPEED, JOINT_MAX_SPEED));
    }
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
        if (autoDemo) {
            document.getElementById(name + '-target').value = joint.target;
        }
    }
}

function draw() {
    for (const entry of robot.meshes) {
        syncObject(entry.body.actor, entry.mesh);
    }
    viewer.update();
    stage.render();
    updateReadouts();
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

function setDemo(enabled) {
    autoDemo = enabled;
    demoTime = 0;
    // A target set by hand does not move, so nothing is fed forward.
    robot.joints.forEach(function (joint) { joint.targetRate = 0; });
    document.getElementById('demo').checked = enabled;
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
    stage.scene.remove(robot.group);
    disposeObject(robot.group);
    world.release();
    demoTime = 0;
    autoDemo = false;
    createWorld();
    syncControls();
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    document.getElementById('axes').checked = true;
    document.getElementById('shapes').checked = true;
    setDemo(true);
    setPhysicsShapes(true);
    for (const joint of robot.joints) {
        const name = joint.spec.name;
        document.getElementById(name + '-target').value = joint.target;
        document.getElementById(name + '-torque').value = joint.torque;
        document.getElementById(name + '-torque-value').textContent = joint.torque + ' N m';
    }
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
        section.innerHTML = '<h2>' + spec.name + ' / ' + spec.label + '</h2>' +
            '<label for="' + spec.name + '-target">' + spec.name + ' target angle' +
            '<output id="' + spec.name + '-target-value"></output></label>' +
            '<input id="' + spec.name + '-target" type="range" min="' + spec.min + '" max="' + spec.max + '" step="1">' +
            '<div class="reading">Current angle <output id="' + spec.name + '-current"></output></div>' +
            '<label for="' + spec.name + '-torque">' + spec.name + ' max torque' +
            '<output id="' + spec.name + '-torque-value"></output></label>' +
            '<input id="' + spec.name + '-torque" type="range" min="0" max="150" step="1">';
        container.appendChild(section);
        document.getElementById(spec.name + '-target').addEventListener('input', function (event) {
            findJoint(spec.name).target = Number(event.target.value);
        });
        document.getElementById(spec.name + '-torque').addEventListener('input', function (event) {
            const joint = findJoint(spec.name);
            joint.torque = Number(event.target.value);
            Articulation.setTorque(joint.record, joint.torque);
            document.getElementById(spec.name + '-torque-value').textContent = joint.torque + ' N m';
        });
    }
    document.getElementById('gravity').addEventListener('change', function (event) {
        world.setGravity(event.target.checked ? GRAVITY : 0);
    });
    document.getElementById('demo').addEventListener('change', function (event) { setDemo(event.target.checked); });
    document.getElementById('axes').addEventListener('change', function (event) {
        robot.axes.forEach(function (axis) { axis.visible = event.target.checked; });
    });
    document.getElementById('shapes').addEventListener('change', function (event) { setPhysicsShapes(event.target.checked); });
    document.getElementById('reset').addEventListener('click', resetSimulation);
    syncControls();
}

// The state and functions that tests/threejs-physx/robot_arm.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    GRAVITY: GRAVITY,
    JOINT_SPECS: JOINT_SPECS,
    Articulation: Articulation,
    get robot() { return robot; },
    get world() { return world; },
    get autoDemo() { return autoDemo; },
    get demoTime() { return demoTime; },
    getJointAngle: getJointAngle,
    setDemo: setDemo,
    setPhysicsShapes: setPhysicsShapes,
    resetSimulation: resetSimulation,
    startLoop: startLoop,
    stopLoop: stopLoop,
    // Advances like one rendered frame of `milliseconds`.
    advanceFrame: function (milliseconds) { world.advance(milliseconds); },
    draw: draw,
    get stage() { return stage; },
    counts: function () {
        return { shapes: shapeCount(), bodies: robot.bodies.length, objects: objectCount(stage.scene),
            wireframes: viewer.entries.size };
    }
};

async function init() {
    stage = createStage(canvas, { alpha: -Math.PI / 2.5, beta: Math.PI / 2.8, radius: 5.2,
        target: new THREE.Vector3(0, 1.25, 0) });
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
