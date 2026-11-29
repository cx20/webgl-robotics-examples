import { THREE, TIME_STEP, DEG, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage,
    ShapeViewer, material, syncObject, disposeObject, objectCount, leftHandedView, setBodyMass, bodyVelocity,
    pointFromLeftHanded, rotationFromLeftHanded, Trail, createFrameAxes } from '../physx-common.js';

const JOINT_TORQUE_DEFAULT = 180;
const UPPER_MASS = 0.45;
const ROD_MASS = 0.09;
const PLATFORM_MASS = 0.9;
// Shoulder servo: velocity command = target rate + gain * angle error, executed
// by the torque-limited PhysX velocity drive. The target rate (feed-forward)
// does the tracking; the gain only removes the remaining error. A high gain
// makes the closed chain oscillate, so it is kept low on purpose.
const JOINT_GAIN = 3;
const JOINT_MAX_SPEED = 6;
// Point-to-point moves: peak platform speed and shortest move time.
const MOVE_PEAK_SPEED = 0.25;
const MOVE_MIN_SECONDS = 0.6;
// Time to accelerate along / stop on a demo path when it is resumed / paused.
const TRACE_RAMP_SECONDS = 0.4;
const SPEED_SMOOTHING_SECONDS = 0.3;
// Solver iterations (position, velocity) of the arms and the platform. The
// rods close three loops through joints of PhysX outside the articulation;
// more iterations keep those joints tight.
const SOLVER_ITERATIONS = [32, 8];
const HOME_ANGLES = [
    DeltaKinematics.geometry.homeAngle,
    DeltaKinematics.geometry.homeAngle,
    DeltaKinematics.geometry.homeAngle
];
const COLOR = ['#387ace', '#e89538', '#20a69a'];
const GRAVITY = -9.81;

const canvas = document.getElementById('c');
let stage;
let world;
let group;
let robot;
let viewer;
let task;
// targetPosition is the goal shown in the X / Y / Z fields. commandPosition is
// the smooth reference that moves toward it and is what the joints follow.
// Both are in the left-handed frame of the Babylon.js sample.
let targetPosition = DeltaKinematics.homePosition.clone();
let commandPosition = DeltaKinematics.homePosition.clone();
let commandVelocity = LeftHanded.Vector3.Zero();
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
let autoDemo = true;
let demoPattern = 'circle';
let demoSpeed = 1;
let demoSpeedSmoothed = 1;
let payloadMass = 0;
let physicsTicks = 0;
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

function rotate(vector, quaternion) {
    const result = new LeftHanded.Vector3();
    vector.rotateByQuaternionToRef(quaternion, result);
    return result;
}

function addMesh(body, geometry, color) {
    const mesh = new THREE.Mesh(geometry, material(color));
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    group.add(mesh);
    robot.meshes.push({ body: body, mesh: mesh });
    return mesh;
}

// A cylinder between two left-handed points, as position and rotation in the
// scene (its Y axis points from `start` to `end`).
function cylinderPose(start, end) {
    const a = pointFromLeftHanded(start);
    const b = pointFromLeftHanded(end);
    const direction = b.clone().sub(a);
    return { position: a.clone().add(b).multiplyScalar(0.5), length: direction.length(),
        rotation: new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), direction.normalize()) };
}

function axisLine(points, color) {
    return new THREE.Line(new THREE.BufferGeometry().setFromPoints(points),
        new THREE.LineBasicMaterial({ color: new THREE.Color(color) }));
}

// The base, the three upper arms and the six rods form one articulation: a
// shoulder is a revolute joint with a torque-limited velocity drive, and a
// rod hangs from its arm on a ball joint. The platform is a free body: six
// ball joints of PhysX tie it to the rods, and a seventh joint keeps it
// level, as the orientation guide of the Babylon.js sample does. None of the
// parts collide.
function createDeltaRobot() {
    robot = { meshes: [], joints: [], rods: [], axes: [], rodAxes: [] };
    const noCollision = { group: 1, mask: 0 };
    const articulation = new Articulation(world, SOLVER_ITERATIONS);
    const basePosition = pointFromLeftHanded(new LeftHanded.Vector3(0, DeltaKinematics.geometry.baseHeight + 0.10, 0));
    const base = articulation.addLink('delta-base', null, basePosition, new THREE.Quaternion(), 20,
        [Object.assign({ type: 'cylinder', radius: 0.81, height: 0.12, segments: 64, friction: 0.8 }, noCollision)]);
    addMesh(base, new THREE.CylinderGeometry(0.81, 0.81, 0.12, 64), '#48576b');
    const initialPose = DeltaKinematics.forward(HOME_ANGLES);
    if (!initialPose.valid) {
        throw new Error('Delta home geometry is not reachable.');
    }
    const links = [];
    for (let index = 0; index < 3; index++) {
        const shoulderPoint = DeltaKinematics.shoulder(index);
        const elbowPoint = initialPose.elbows[index];
        const upperPose = cylinderPose(shoulderPoint, elbowPoint);
        const upper = articulation.addLink('upper-arm-' + (index + 1), base, upperPose.position, upperPose.rotation, UPPER_MASS,
            [Object.assign({ type: 'cylinder', radius: 0.055, height: upperPose.length, segments: 24, friction: 0.45 }, noCollision)],
            [0.08, 0.18]);
        addMesh(upper, new THREE.CylinderGeometry(0.055, 0.055, upperPose.length, 24), COLOR[index]);
        // With the mirrored tangent as the axis, a positive turn lowers the
        // elbow: the joint position grows with the shoulder angle of
        // DeltaKinematics, which is HOME_ANGLES at the build pose.
        const axis = pointFromLeftHanded(DeltaKinematics.tangent(index));
        const record = articulation.revoluteFromBuild(upper, pointFromLeftHanded(shoulderPoint), axis, {
            min: DeltaKinematics.geometry.minAngle - HOME_ANGLES[index],
            max: DeltaKinematics.geometry.maxAngle - HOME_ANGLES[index],
            torque: JOINT_TORQUE_DEFAULT
        });
        robot.joints.push({ index: index, record: record, body: upper, child: leftHandedView(upper),
            target: HOME_ANGLES[index], command: HOME_ANGLES[index], torque: JOINT_TORQUE_DEFAULT });
        const shoulderLine = axisLine([pointFromLeftHanded(shoulderPoint).addScaledVector(axis, -0.22),
            pointFromLeftHanded(shoulderPoint).addScaledVector(axis, 0.22)], COLOR[index]);
        group.add(shoulderLine);
        robot.axes.push(shoulderLine);
        for (const side of [-1, 1]) {
            const tangent = DeltaKinematics.tangent(index).scale(side * DeltaKinematics.geometry.rodOffset);
            const upperPoint = elbowPoint.add(tangent);
            const platformPoint = initialPose.platformAttachments[index].add(tangent);
            const rodPose = cylinderPose(upperPoint, platformPoint);
            const rod = articulation.addLink('lower-rod-' + (index + 1) + '-' + (side < 0 ? 'a' : 'b'), upper,
                rodPose.position, rodPose.rotation, ROD_MASS,
                [Object.assign({ type: 'cylinder', radius: 0.0225, height: rodPose.length, segments: 24, friction: 0.45 }, noCollision)],
                [0.08, 0.18]);
            articulation.spherical(rod, pointFromLeftHanded(upperPoint));
            const rodMesh = addMesh(rod, new THREE.CylinderGeometry(0.0225, 0.0225, rodPose.length, 24), COLOR[index]);
            const rodAxis = axisLine([new THREE.Vector3(0, -0.10, 0), new THREE.Vector3(0, 0.10, 0)], COLOR[index]);
            rodMesh.add(rodAxis);
            robot.rodAxes.push(rodAxis);
            links.push({ rod: rod, platformPoint: platformPoint });
            robot.rods.push({ index: index, side: side, body: rod, mesh: leftHandedView(rod),
                length: LeftHanded.Vector3.Distance(upperPoint, platformPoint) });
        }
    }
    articulation.finish();
    const platformBody = world.addDynamic('moving-platform', pointFromLeftHanded(initialPose.position), new THREE.Quaternion(),
        PLATFORM_MASS, [Object.assign({ type: 'cylinder', radius: 0.29, height: 0.08, segments: 48, friction: 0.6 }, noCollision)],
        [0.05, 0.25]);
    platformBody.actor.setSolverIterationCounts(SOLVER_ITERATIONS[0], SOLVER_ITERATIONS[1]);
    const platformMesh = addMesh(platformBody, new THREE.CylinderGeometry(0.29, 0.29, 0.08, 48), '#d64b4b');
    for (const entry of links) {
        world.addD6Joint(entry.rod, platformBody, pointFromLeftHanded(entry.platformPoint), new THREE.Quaternion(),
            ['eTWIST', 'eSWING1', 'eSWING2']);
    }
    world.addD6Joint(null, platformBody, pointFromLeftHanded(initialPose.position), new THREE.Quaternion(), ['eX', 'eY', 'eZ']);
    const tool = new THREE.Mesh(new THREE.CylinderGeometry(0.055, 0.055, 0.12, 24), material('#f59e0b'));
    tool.position.y = -0.10;
    platformMesh.add(tool);
    robot.articulation = articulation;
    robot.platformBody = platformBody;
    robot.platform = leftHandedView(platformBody);
    robot.bodies = articulation.links.concat([platformBody]);
}

function createMarker(color) {
    const marker = new THREE.Mesh(new THREE.SphereGeometry(0.035, 12, 12), material(color));
    const axes = createFrameAxes(0.18);
    group.add(marker);
    group.add(axes);
    return { marker: marker, axes: axes };
}

function createWorld() {
    world = new PhysicsWorld(GRAVITY);
    group = new THREE.Group();
    stage.scene.add(group);
    createDeltaRobot();
    robot.bodies.push(world.addStatic('floor', new THREE.Vector3(0, -0.05, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [10, 0.10, 10], friction: 0.8 }]));
    robot.ideal = createMarker('#139b64');
    robot.physical = createMarker('#2563eb');
    robot.targetMarker = new THREE.Mesh(new THREE.SphereGeometry(0.055, 16, 16), material('#d32955'));
    group.add(robot.targetMarker);
    robot.physicalTrail = new Trail(group, '#2563eb', 360);
    robot.targetTrail = new Trail(group, '#d32955', 360);
    task = new DeltaTask({ enter: enterTaskState });
    task.reset();
    viewer = new ShapeViewer(stage.scene);
    world.before.push(updatePhysics);
}

// Shoulder angle (deg, as in DeltaKinematics): the build angle plus the
// position of the revolute joint.
function getJointAngle(joint) {
    return HOME_ANGLES[joint.index] + Articulation.angle(joint.record);
}

function getContext() {
    const orientationError = quaternionAngle(LeftHanded.Quaternion.Identity(), robot.platform.rotationQuaternion);
    return {
        positionError: targetReachable
            ? LeftHanded.Vector3.Distance(commandPosition, robot.platform.position) : Infinity,
        orientationError: orientationError,
        reachable: targetReachable,
        trajectoryDone: demoPhase === 'done'
    };
}

// Starts a point-to-point move of the command to `goal`. The move blends out
// the current command velocity, so it can be started at any time.
function startMove(goal) {
    const distance = LeftHanded.Vector3.Distance(commandPosition, goal);
    motion = {
        from: commandPosition.clone(),
        velocity: commandVelocity.clone(),
        goal: goal.clone(),
        duration: Math.max(MOVE_MIN_SECONDS, 1.5 * distance / MOVE_PEAK_SPEED),
        elapsed: 0
    };
}

// Begins the reference path of a task state: move to its start point, then
// trace it. States without a path only move home.
function beginStage(state) {
    activePattern = state;
    if (state === 'CIRCLE' && demoPattern === 'polygon') {
        activePattern = 'POLYGON';
    } else if (state === 'CIRCLE' && demoPattern === 'z-sweep') {
        activePattern = 'Z_SWEEP';
    }
    patternTime = 0;
    demoPhase = 'approach';
    startMove(DeltaTrajectory.position(activePattern, DeltaKinematics.homePosition, 0));
}

// Returns to the paused point of the reference path before tracing continues.
function resumeStage() {
    const point = DeltaTrajectory.position(activePattern, DeltaKinematics.homePosition, patternTime);
    if (demoPhase === 'done' || demoPhase === 'trace' && !motion &&
        LeftHanded.Vector3.Distance(commandPosition, point) < 0.0001) {
        return;
    }
    demoPhase = 'approach';
    startMove(point);
}

function updateCommand(dt) {
    const previous = commandPosition.clone();
    const tracing = autoDemo && task.active && !task.paused;
    demoSpeedSmoothed += (demoSpeed - demoSpeedSmoothed) * Math.min(1, dt / SPEED_SMOOTHING_SECONDS);
    if (motion) {
        motion.elapsed = Math.min(motion.duration, motion.elapsed + dt);
        const progress = motion.elapsed / motion.duration;
        // The initial velocity decays linearly to zero over the move.
        const coast = motion.elapsed * (1 - progress / 2);
        LeftHanded.Vector3.LerpToRef(motion.from.add(motion.velocity.scale(coast)), motion.goal,
            DeltaTrajectory.smoothstep(progress), commandPosition);
        if (progress >= 1) {
            motion = null;
        }
    } else if (demoPhase === 'approach') {
        if (tracing) {
            demoPhase = 'trace';
        }
    } else if (demoPhase === 'trace') {
        // Pausing lets the path speed ramp down instead of stopping dead.
        traceRate = clamp(traceRate + (tracing ? dt : -dt) / TRACE_RAMP_SECONDS, 0, 1);
        const duration = DeltaTrajectory.duration(activePattern);
        patternTime = Math.min(duration, patternTime + dt * demoSpeedSmoothed * traceRate);
        commandPosition.copyFrom(DeltaTrajectory.position(activePattern, DeltaKinematics.homePosition, patternTime));
        if (patternTime >= duration && tracing) {
            demoPhase = 'done';
        }
    }
    if (demoPhase !== 'trace') {
        traceRate = 0;
    }
    commandVelocity = commandPosition.subtract(previous).scale(1 / dt);
    if (autoDemo) {
        targetPosition.copyFrom(commandPosition);
    }
}

// Converts the command position into shoulder targets with the analytic IK.
function applyCommand() {
    const result = DeltaKinematics.inverse(commandPosition, previousTargetAngles);
    commandReachable = result.reachable && result.positionError < 0.025;
    if (commandReachable) {
        targetAngles = result.angles;
        previousTargetAngles = result.angles.slice();
        robot.joints.forEach(function (joint, index) {
            joint.target = targetAngles[index];
        });
        idealPosition = result.position.clone();
    }
    targetReachable = goalReachable && commandReachable;
}

function updatePhysics(dt) {
    updateCommand(dt);
    applyCommand();
    if (task) {
        task.update(dt, getContext());
    }
    physicsTicks++;
    if (autoDemo && physicsTicks % 10 === 0) {
        syncTargetControls();
    }
    for (const joint of robot.joints) {
        const command = clamp(joint.target, DeltaKinematics.geometry.minAngle, DeltaKinematics.geometry.maxAngle);
        const feedForward = (command - joint.command) * DEG / dt;
        joint.command = command;
        const error = (command - getJointAngle(joint)) * DEG;
        Articulation.setVelocity(joint.record, clamp(feedForward + JOINT_GAIN * error, -JOINT_MAX_SPEED, JOINT_MAX_SPEED));
    }
}

// Checks the goal in targetPosition and, if it is reachable, starts a smooth
// move of the command toward it.
function solveTarget(force) {
    const result = DeltaKinematics.inverse(targetPosition, previousTargetAngles);
    goalReachable = result.reachable && result.positionError < 0.025;
    if (goalReachable) {
        // A manual move leaves the demo path; it is re-approached on resume.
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
    setBodyMass(robot.platformBody, PLATFORM_MASS + payloadMass);
    goalReachable = true;
    beginStage(state);
    document.getElementById('task-state').textContent = state;
    if (document.getElementById('J1-current')) {
        document.getElementById('payload').value = payloadMass;
        document.getElementById('payload-value').textContent = payloadMass.toFixed(1) + ' kg';
    }
}

// Largest distance between a rod end and the point it is joined to.
function constraintError() {
    let maximum = 0;
    const platformPosition = robot.platform.position;
    const platformRotation = robot.platform.rotationQuaternion;
    for (const rod of robot.rods) {
        const joint = robot.joints[rod.index];
        const radial = DeltaKinematics.radial(rod.index);
        const tangent = DeltaKinematics.tangent(rod.index).scale(rod.side * DeltaKinematics.geometry.rodOffset);
        const upperEnd = joint.child.position.add(
            rotate(LeftHanded.Axis.Y, joint.child.rotationQuaternion).scale(DeltaKinematics.geometry.upperLength / 2)).add(tangent);
        const platformEnd = platformPosition.add(
            rotate(radial, platformRotation).scale(DeltaKinematics.geometry.platformRadius)).add(rotate(tangent, platformRotation));
        const rodPosition = rod.mesh.position;
        const rodAxis = rotate(LeftHanded.Axis.Y, rod.mesh.rotationQuaternion);
        const rodUpper = rodPosition.subtract(rodAxis.scale(rod.length / 2));
        const rodPlatform = rodPosition.add(rodAxis.scale(rod.length / 2));
        maximum = Math.max(maximum, LeftHanded.Vector3.Distance(rodUpper, upperEnd),
            LeftHanded.Vector3.Distance(rodPlatform, platformEnd));
    }
    return maximum;
}

function updateReadouts() {
    for (const joint of robot.joints) {
        const angle = getJointAngle(joint);
        if (!Number.isFinite(angle)) {
            reportError(new Error('Non-finite physics state. Reload the page to restart.'));
            return;
        }
        const name = 'J' + (joint.index + 1);
        document.getElementById(name + '-current').textContent = angle.toFixed(1) + ' deg';
        document.getElementById(name + '-target-value').textContent = joint.target.toFixed(1) + ' deg';
    }
    const physicalPosition = robot.platform.position;
    const platformRotation = robot.platform.rotationQuaternion;
    const positionError = targetReachable ? LeftHanded.Vector3.Distance(commandPosition, physicalPosition) : Infinity;
    const orientationError = quaternionAngle(LeftHanded.Quaternion.Identity(), platformRotation);
    robot.targetMarker.position.copy(pointFromLeftHanded(commandPosition));
    robot.physical.marker.position.copy(pointFromLeftHanded(physicalPosition));
    robot.physical.axes.position.copy(robot.physical.marker.position);
    robot.physical.axes.quaternion.copy(rotationFromLeftHanded(platformRotation));
    robot.ideal.marker.position.copy(pointFromLeftHanded(idealPosition));
    robot.ideal.axes.position.copy(robot.ideal.marker.position);
    const workspace = document.getElementById('workspace-state');
    workspace.textContent = targetReachable ? 'REACHABLE' : 'UNREACHABLE';
    workspace.className = targetReachable ? 'reachable' : 'unreachable';
    document.getElementById('ideal-position').textContent = formatVector(idealPosition);
    document.getElementById('physical-position').textContent = formatVector(physicalPosition);
    document.getElementById('position-error').textContent = Number.isFinite(positionError)
        ? (positionError * 1000).toFixed(1) + ' mm' : '--';
    document.getElementById('orientation-error').textContent = orientationError.toFixed(2) + ' deg';
    document.getElementById('constraint-error').textContent = (constraintError() * 1000).toFixed(1) + ' mm';
    document.getElementById('payload-value').textContent = payloadMass.toFixed(1) + ' kg';
    if (task) {
        document.getElementById('task-state').textContent = task.state;
        document.getElementById('cycle-time').textContent = task.elapsed.toFixed(1) + ' s';
        document.getElementById('task-counts').textContent = task.successes + ' / ' + task.failures;
        document.getElementById('task-failure').textContent = task.lastFailure || '--';
    }
}

function quaternionAngle(a, b) {
    return 2 * Math.acos(clamp(Math.abs(LeftHanded.Quaternion.Dot(a, b)), 0, 1)) / DEG;
}

function formatVector(vector) {
    return [vector.x, vector.y, vector.z].map(function (value) { return value.toFixed(2); }).join(' / ') + ' m';
}

function syncTargetControls() {
    document.getElementById('target-x').value = targetPosition.x.toFixed(3);
    document.getElementById('target-y').value = targetPosition.y.toFixed(3);
    document.getElementById('target-z').value = targetPosition.z.toFixed(3);
    for (const joint of robot.joints) {
        const name = 'J' + (joint.index + 1);
        document.getElementById(name + '-target').value = joint.target;
        document.getElementById(name + '-target-value').textContent = joint.target.toFixed(1) + ' deg';
    }
}

// The target fields hold the left-handed numbers of the Babylon.js sample.
function readTargetControls() {
    targetPosition.set(
        Number(document.getElementById('target-x').value),
        Number(document.getElementById('target-y').value),
        Number(document.getElementById('target-z').value));
    if (!targetPosition.asArray().every(Number.isFinite)) {
        throw new Error('Target position must contain finite numbers.');
    }
    setDemo(false);
    solveTarget(true);
    updateReadouts();
}

function setDemo(enabled) {
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    for (const id of ['target-x', 'target-y', 'target-z']) {
        document.getElementById(id).disabled = enabled;
    }
    if (task) {
        if (enabled) {
            task.start();
            goalReachable = true;
            resumeStage();
        } else {
            task.pause();
        }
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

function draw() {
    for (const entry of robot.meshes) {
        syncObject(entry.body.actor, entry.mesh);
    }
    viewer.update();
    updateReadouts();
    robot.physicalTrail.add(robot.physical.marker.position);
    robot.targetTrail.add(robot.targetMarker.position);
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

function resetSimulation() {
    viewer.dispose();
    robot.physicalTrail.dispose();
    robot.targetTrail.dispose();
    stage.scene.remove(group);
    disposeObject(group);
    world.release();
    payloadMass = 0;
    targetPosition = DeltaKinematics.homePosition.clone();
    commandPosition = DeltaKinematics.homePosition.clone();
    commandVelocity = LeftHanded.Vector3.Zero();
    idealPosition = DeltaKinematics.homePosition.clone();
    motion = null;
    traceRate = 0;
    demoSpeedSmoothed = demoSpeed;
    targetAngles = HOME_ANGLES.slice();
    previousTargetAngles = HOME_ANGLES.slice();
    goalReachable = true;
    commandReachable = true;
    targetReachable = true;
    physicsTicks = 0;
    createWorld();
    syncControls();
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    document.getElementById('axes').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('positions').checked = true;
    document.getElementById('rod-axes').checked = true;
    document.getElementById('trail').checked = true;
    document.getElementById('pattern').value = 'circle';
    demoPattern = 'circle';
    document.getElementById('demo-speed').value = demoSpeed;
    document.getElementById('demo-speed-value').textContent = demoSpeed.toFixed(1) + 'x';
    document.getElementById('payload').value = payloadMass;
    document.getElementById('payload-value').textContent = payloadMass.toFixed(1) + ' kg';
    for (const joint of robot.joints) {
        const name = 'J' + (joint.index + 1);
        document.getElementById(name + '-torque').value = joint.torque;
        document.getElementById(name + '-torque-value').textContent = joint.torque + ' N m';
    }
    setDemo(true);
    setPhysicsShapes(true);
    applyCommand();
    syncTargetControls();
    draw();
}

function setupControls() {
    const container = document.getElementById('joints');
    robot.joints.forEach(function (joint) {
        const name = 'J' + (joint.index + 1);
        const section = document.createElement('section');
        section.className = 'joint';
        section.innerHTML = '<h2 style="color:' + COLOR[joint.index] + '">' + name + ' / Shoulder ' + (joint.index + 1) + '</h2>' +
            '<label for="' + name + '-target">' + name + ' IK solution angle' +
            '<output id="' + name + '-target-value"></output></label>' +
            '<input id="' + name + '-target" type="range" min="' + DeltaKinematics.geometry.minAngle + '" max="' +
            DeltaKinematics.geometry.maxAngle + '" step="1" disabled>' +
            '<div class="reading">Current angle <output id="' + name + '-current"></output></div>' +
            '<label for="' + name + '-torque">' + name + ' max torque' +
            '<output id="' + name + '-torque-value"></output></label>' +
            '<input id="' + name + '-torque" type="range" min="0" max="320" step="1">';
        container.appendChild(section);
        // The joints are rebuilt on reset, so the handler looks the joint up.
        document.getElementById(name + '-torque').addEventListener('input', function (event) {
            const current = robot.joints[joint.index];
            current.torque = Number(event.target.value);
            Articulation.setTorque(current.record, current.torque);
            document.getElementById(name + '-torque-value').textContent = current.torque + ' N m';
        });
    });
    document.getElementById('demo').addEventListener('change', function (event) { setDemo(event.target.checked); });
    document.getElementById('gravity').addEventListener('change', function (event) {
        world.setGravity(event.target.checked ? GRAVITY : 0);
    });
    document.getElementById('axes').addEventListener('change', function (event) {
        robot.axes.forEach(function (axis) { axis.visible = event.target.checked; });
    });
    document.getElementById('shapes').addEventListener('change', function (event) { setPhysicsShapes(event.target.checked); });
    document.getElementById('positions').addEventListener('change', function (event) {
        for (const object of [robot.ideal.marker, robot.ideal.axes, robot.physical.marker, robot.physical.axes, robot.targetMarker]) {
            object.visible = event.target.checked;
        }
    });
    document.getElementById('rod-axes').addEventListener('change', function (event) {
        robot.rodAxes.forEach(function (axis) { axis.visible = event.target.checked; });
    });
    document.getElementById('trail').addEventListener('change', function (event) {
        robot.physicalTrail.line.visible = event.target.checked;
        robot.targetTrail.line.visible = event.target.checked;
    });
    document.getElementById('reset').addEventListener('click', resetSimulation);
    document.getElementById('solve').addEventListener('click', function () {
        setDemo(false);
        solveTarget(true);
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
        document.getElementById('demo-speed-value').textContent = demoSpeed.toFixed(1) + 'x';
    });
    document.getElementById('payload').addEventListener('input', function (event) {
        payloadMass = Number(event.target.value);
        setBodyMass(robot.platformBody, PLATFORM_MASS + payloadMass);
        document.getElementById('payload-value').textContent = payloadMass.toFixed(1) + ' kg';
    });
    document.getElementById('start-task').addEventListener('click', function () {
        setDemo(true);
        task.start();
    });
    document.getElementById('pause-task').addEventListener('click', function () { setDemo(false); });
    document.getElementById('step-task').addEventListener('click', function () { task.step(); });
    syncControls();
}

// The state and functions that tests/threejs-physx/delta_robot.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    GRAVITY: GRAVITY,
    HOME_ANGLES: HOME_ANGLES,
    Articulation: Articulation,
    get robot() { return robot; },
    get world() { return world; },
    get task() { return task; },
    get targetPosition() { return targetPosition; },
    get commandPosition() { return commandPosition; },
    get targetReachable() { return targetReachable; },
    get demoPhase() { return demoPhase; },
    get patternTime() { return patternTime; },
    bodyVelocity: bodyVelocity,
    getJointAngle: getJointAngle,
    constraintError: constraintError,
    quaternionAngle: quaternionAngle,
    solveTarget: solveTarget,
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
    stage = createStage(canvas, { alpha: -Math.PI / 2.5, beta: Math.PI / 2.9, radius: 4.4, minDistance: 2.4,
        maxDistance: 10, target: new THREE.Vector3(0, 1.45, 0) });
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
