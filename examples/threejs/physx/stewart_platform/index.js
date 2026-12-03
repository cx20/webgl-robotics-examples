import { THREE, TIME_STEP, DEG, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage,
    ShapeViewer, material, syncObject, disposeObject, objectCount, setMassFrame, bodyPose,
    pointFromLeftHanded, pointToLeftHanded, rotationToLeftHanded } from '../physx-common.js';

const GRAVITY = 9.81;
const MM = 0.001;
// The base in the scene (m): a disc on the floor, with the joints of the
// legs at the height `joints`. This point over the middle of the disc is the
// origin of the frame of the base.
const BASE = { radius: 0.66, height: 0.06, joints: 0.12 };
// A leg is a tube with a rod that slides in it. Both are as long as `length`.
const LOWER = { length: 0.50, radius: 0.035, mass: 1.0 };
const UPPER = { length: 0.50, radius: 0.022, mass: 0.5 };
// The load is drawn as a cylinder on the plate.
const LOAD = { radius: 0.13, height: 0.13 };
// A motor may run this fast (m/s).
const LEG_SPEED = 0.6;
// The plate has arrived when its motion has ended, every leg is this near
// (m) to its command and the plate is this slow (m/s).
const READY = { length: 0.0006, speed: 0.01 };
// The plate is "off its command" beyond these distances (m, deg).
const OFF = { distance: 0.025, angle: 4 };
// Stop Program slows the plate down on its way in this time (s).
const STOP_SECONDS = 0.3;
// The ball lies still at its target inside these limits (m, m/s) for this
// long (s).
const REST = { distance: 0.012, speed: 0.02, seconds: 0.4 };
// The speed of the ball on the plate is smoothed with this time constant (s).
const BALL_FILTER = 0.03;
// The forward kinematics are solved on every tenth physics tick.
const FORWARD_TICKS = 10;
const LEG_COLORS = ['#d64b4b', '#e89538', '#d8b52a', '#20a69a', '#387ace', '#7356c5'];
// Auto Demo waits this long after a stage, and after a failure.
const DEMO_PAUSE_SECONDS = 1;
const DEMO_FAILURE_SECONDS = 3;
// After a load or a ball is taken away, it waits this long.
const DEMO_CLEAR_SECONDS = 0.6;
// Collision groups.
const GROUP = { world: 1, plate: 2, ball: 4, leg: 8 };
// The physics shapes are drawn as white lines. At full strength they would
// hide the thin legs and the ball, so they are drawn this strong.
const SHAPE_ALPHA = 0.3;
// Solver iterations (position, velocity) of the legs and the plate. The six
// joints that tie the legs to the plate lie outside the articulation of the
// legs; with the default 4 and 1 they stretch under the load. With fewer
// velocity iterations the force limit of the leg motors does not reach the
// plate in full through this loop: a load that drops on the plate at once
// presses it down, and motors that could hold it do not lift it back (53 kg
// stayed 1 mm low with 8 velocity iterations, and 0.08 mm with 32).
const SOLVER_ITERATIONS = [32, 32];

const canvas = document.getElementById('c');
let stage;
let world;
let group;
let viewer;
let robot;
let ball;
let task;
let stats;
let physicsTicks = 0;
let autoDemo = false;
let paused = false;
let shapesVisible = true;
// The stage of the Auto Demo that runs or ran last, and the time to the next.
let demoStage = -1;
let demoWait = 0;
let programName = '';
let message = '';
// The motion in progress: a move, a pattern or the balance of the ball.
let motion = null;
// Share of its speed at which the motion runs: 1, or less while it is stopped.
let pace = 1;
let halting = false;
// The six numbers of the commanded pose.
let commandCoords;
let loadMass = 0;
// Which leg lacks force in the commanded pose, as a part of a failure message.
let overload = '';
let lastPlatePosition = null;
let plateSpeed = 0;
let marks;
let running = false;
let lastFrame = null;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    running = false;
}

// A point of the frame of the base ([x, y, z]) in the left-handed frame of
// the Babylon.js sample. Both have Y up, and the rotations of
// StewartKinematics are those of that frame.
function toScene(point) {
    return new LeftHanded.Vector3(point[0], point[1] + BASE.joints, point[2]);
}

// A point given in the left-handed frame of a body, in the three.js scene.
function scenePoint(body, local) {
    const pose = bodyPose(body);
    return pointFromLeftHanded(local).applyQuaternion(pose.rotation).add(pose.position);
}

// The same point in the left-handed frame of the scene.
function worldPoint(body, local) {
    return pointToLeftHanded(scenePoint(body, local));
}

// A left-handed point of the scene in the left-handed frame of a body.
function localPoint(body, point) {
    const pose = bodyPose(body);
    return pointToLeftHanded(pointFromLeftHanded(point).sub(pose.position).applyQuaternion(pose.rotation.invert()));
}

function transform(position, rotation) {
    const PhysX = world.PhysX;
    const p = new PhysX.PxVec3(position.x, position.y, position.z);
    const q = new PhysX.PxQuat(rotation.x, rotation.y, rotation.z, rotation.w);
    const result = new PhysX.PxTransform(p, q);
    PhysX.destroy(p);
    PhysX.destroy(q);
    return result;
}

// Makes the inbound joint of `child` a joint that tilts in two directions
// about `pivot` and does not let the child turn about `axis` (world, at the
// build pose): a spherical joint of the articulation with its twist locked.
function universal(child, pivot, axis) {
    const PhysX = world.PhysX;
    const joint = child.actor.getInboundJoint();
    joint.setJointType(PhysX.PxArticulationJointTypeEnum.eSPHERICAL);
    const frames = Articulation.buildFrames(child, pivot, axis);
    const parentPose = transform(frames.parent.position, frames.parent.rotation);
    const childPose = transform(frames.child.position, frames.child.rotation);
    joint.setParentPose(parentPose);
    joint.setChildPose(childPose);
    PhysX.destroy(parentPose);
    PhysX.destroy(childPose);
    joint.setMotion(PhysX.PxArticulationAxisEnum.eTWIST, PhysX.PxArticulationMotionEnum.eLOCKED);
    joint.setMotion(PhysX.PxArticulationAxisEnum.eSWING1, PhysX.PxArticulationMotionEnum.eFREE);
    joint.setMotion(PhysX.PxArticulationAxisEnum.eSWING2, PhysX.PxArticulationMotionEnum.eFREE);
    return { joint: joint, child: child };
}

// Mass properties of a solid cylinder of `mass` along Y, as the Babylon.js
// sample gives them to its hull bodies.
function cylinderMass(body, mass, radius, height) {
    const side = mass * (3 * radius * radius + height * height) / 12;
    setMassFrame(body, mass, new THREE.Vector3(), new THREE.Quaternion(),
        new THREE.Vector3(side, mass * radius * radius / 2, side));
}

function addMesh(body, geometry, color, castShadow) {
    const mesh = new THREE.Mesh(geometry, material(color));
    mesh.castShadow = castShadow;
    mesh.receiveShadow = !castShadow;
    group.add(mesh);
    robot.meshes.push({ body: body, mesh: mesh });
    syncObject(body.actor, mesh);
    return mesh;
}

// PhysX has no cylinder shape: a convex hull of 16 sides stands for the base
// and the plate, as the hulls of the Babylon.js sample, and one of 8 sides
// for a leg, which touches nothing. Each body keeps the mass properties of
// the round cylinder.
function hullSpec(radius, height, sides, membership, collide) {
    return { type: 'cylinder', radius: radius, height: height, segments: sides, exact: true, friction: 0.6,
        group: membership, mask: collide };
}

// The base, the six tubes and the six rods form one articulation: a tube
// stands on the base on a joint that tilts in two directions, and its rod
// slides in it on a prismatic joint, driven by a velocity motor of limited
// force. The joint position is the length of the leg. The plate is a free
// body: six ball joints of PhysX tie it to the rods.
function createRobot() {
    const PLATE = StewartMotion.PLATE;
    const geometry = StewartKinematics.geometry;
    const home = StewartKinematics.pose(StewartKinematics.home);
    const start = StewartKinematics.legs(home);
    robot = { meshes: [], bodies: [], joints: [], following: [0, 0, 0, 0, 0, 0] };
    const identity = new THREE.Quaternion();
    const articulation = new Articulation(world, SOLVER_ITERATIONS);
    const base = articulation.addLink('base', null, new THREE.Vector3(0, BASE.height / 2, 0), identity, null,
        [hullSpec(BASE.radius, BASE.height, 16, GROUP.world, GROUP.ball)]);
    addMesh(base, new THREE.CylinderGeometry(BASE.radius, BASE.radius, BASE.height, 32), '#48576b', false);
    const plate = world.addDynamic('plate', pointFromLeftHanded(toScene(home.position)), identity, PLATE.mass,
        [hullSpec(PLATE.radius, PLATE.thickness, 16, GROUP.plate, GROUP.ball)], [0.02, 0.05]);
    plate.actor.setSolverIterationCounts(SOLVER_ITERATIONS[0], SOLVER_ITERATIONS[1]);
    const plateMesh = addMesh(plate, new THREE.CylinderGeometry(PLATE.radius, PLATE.radius, PLATE.thickness, 32), '#34465e', true);
    robot.bodies.push(base, plate);
    // The load: drawn on the plate, and part of its mass.
    const load = new THREE.Mesh(new THREE.CylinderGeometry(LOAD.radius, LOAD.radius, LOAD.height, 32), material('#c2410c'));
    load.position.y = PLATE.thickness / 2 + LOAD.height / 2;
    load.castShadow = true;
    load.visible = false;
    plateMesh.add(load);
    // A line on the plate shows where its X axis points.
    const arrow = new THREE.Mesh(new THREE.BoxGeometry(0.16, 0.002, 0.012), material('#f2c94c'));
    arrow.position.set(PLATE.radius - 0.10, PLATE.thickness / 2 + 0.001, 0);
    plateMesh.add(arrow);
    // The circle on which the ball is led, and a mark where the ball should
    // be. They are drawn in the frame of the plate, with Z mirrored.
    const circle = [];
    for (let index = 0; index <= 72; index++) {
        const angle = 2 * Math.PI * index / 72;
        circle.push(pointFromLeftHanded(new LeftHanded.Vector3(StewartMotion.CIRCLE.radius * Math.cos(angle),
            PLATE.thickness / 2 + 0.001, StewartMotion.CIRCLE.radius * Math.sin(angle))));
    }
    const ring = new THREE.Line(new THREE.BufferGeometry().setFromPoints(circle),
        new THREE.LineBasicMaterial({ color: new THREE.Color('#dbe4ee') }));
    plateMesh.add(ring);
    const targetMaterial = material('#f2c94c');
    targetMaterial.emissive = new THREE.Color('#8a6d1a');
    const target = new THREE.Mesh(new THREE.CylinderGeometry(0.015, 0.015, 0.002, 24), targetMaterial);
    target.position.y = PLATE.thickness / 2 + 0.001;
    target.visible = false;
    plateMesh.add(target);

    const mountMaterial = material('#8f9cad');
    const yAxis = new THREE.Vector3(0, 1, 0);
    const legs = start.directions.map(function (direction, index) {
        const from = toScene(StewartKinematics.base[index]);
        const to = toScene(start.anchors[index]);
        const fromScene = pointFromLeftHanded(from);
        const toInScene = pointFromLeftHanded(to);
        const along = pointFromLeftHanded(new LeftHanded.Vector3(direction[0], direction[1], direction[2]));
        // The mirrored rotation of the Babylon.js sample: Y onto the leg.
        const rotation = new THREE.Quaternion().setFromUnitVectors(yAxis, along);
        const mount = new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.045, BASE.joints - BASE.height, 24), mountMaterial);
        mount.position.set(fromScene.x, (BASE.joints + BASE.height) / 2, fromScene.z);
        mount.receiveShadow = true;
        group.add(mount);
        const lower = articulation.addLink('leg-tube-' + (index + 1), base,
            fromScene.clone().addScaledVector(along, LOWER.length / 2), rotation, null,
            [hullSpec(LOWER.radius, LOWER.length, 8, GROUP.leg, 0)], [0.02, 0.05]);
        cylinderMass(lower, LOWER.mass, LOWER.radius, LOWER.length);
        addMesh(lower, new THREE.CylinderGeometry(LOWER.radius, LOWER.radius, LOWER.length, 32), LEG_COLORS[index], true);
        const upper = articulation.addLink('leg-rod-' + (index + 1), lower,
            toInScene.clone().addScaledVector(along, -UPPER.length / 2), rotation, null,
            [hullSpec(UPPER.radius, UPPER.length, 8, GROUP.leg, 0)], [0.02, 0.05]);
        cylinderMass(upper, UPPER.mass, UPPER.radius, UPPER.length);
        addMesh(upper, new THREE.CylinderGeometry(UPPER.radius, UPPER.radius, UPPER.length, 32), '#56677c', true);
        robot.bodies.push(lower, upper);
        // On the base: a joint that tilts in two directions and does not let
        // the leg turn about its own axis.
        const joint = universal(lower, fromScene, along);
        // In the leg: the rod slides in the tube, driven by the motor. The
        // position of this joint is the length of the leg: the rod was built
        // at the length of the leg at home.
        const slider = articulation.prismatic(upper, along,
            { min: geometry.minLength, max: geometry.maxLength, force: StewartMotion.LEG.force }, start.lengths[index]);
        robot.joints.push(joint, slider);
        return { index: index, lower: lower, upper: upper, slider: slider,
            foot: new LeftHanded.Vector3(0, -LOWER.length / 2, 0), head: new LeftHanded.Vector3(0, UPPER.length / 2, 0),
            command: start.lengths[index], feedRate: 0, socketPoint: toInScene };
    });
    articulation.finish();
    // On the plate: a ball joint of PhysX at the end of each rod.
    legs.forEach(function (leg) {
        robot.joints.push(world.addD6Joint(leg.upper, plate, leg.socketPoint, identity, ['eTWIST', 'eSWING1', 'eSWING2']));
        delete leg.socketPoint;
    });
    robot.base = base;
    robot.plate = plate;
    robot.plateMesh = plateMesh;
    robot.load = load;
    robot.target = target;
    robot.legs = legs;
    robot.articulation = articulation;
    plateMass(0);
}

function freshStats() {
    return { loops: 0, failures: 0, stages: {}, poses: [], largestDistance: 0, largestAngle: 0,
        forward: null, largestForward: { distance: 0, angle: 0, iterations: 0 }, ball: {}, load: {} };
}

function createWorld() {
    world = new PhysicsWorld(-GRAVITY);
    group = new THREE.Group();
    stage.scene.add(group);
    motion = null;
    pace = 1;
    halting = false;
    overload = '';
    commandCoords = StewartMotion.at({});
    loadMass = 0;
    lastPlatePosition = null;
    plateSpeed = 0;
    ball = null;
    marks = { begin: 0 };
    createRobot();
    robot.floor = world.addStatic('floor', new THREE.Vector3(0, -0.05, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [8, 0.10, 8], friction: 0.8, group: GROUP.world, mask: GROUP.ball }]);
    viewer = new ShapeViewer(stage.scene);
    viewer.material.transparent = true;
    viewer.material.opacity = SHAPE_ALPHA;
    task = new StewartTask({ move: startMove, pattern: startPattern, ball: setBall, balance: startBalance, push: pushBall,
        load: function (step) { setLoad(step.mass); }, mark: mark, failed: programFailed });
    stats = freshStats();
    world.before.push(control);
    world.after.push(function () { physicsTicks++; });
}

// Length of a leg as its bodies have it (m).
function measureLeg(leg) {
    const lower = bodyPose(leg.lower);
    const offset = scenePoint(leg.upper, leg.head).sub(scenePoint(leg.lower, leg.foot));
    return offset.dot(new THREE.Vector3(0, 1, 0).applyQuaternion(lower.rotation));
}

function measuredLengths() {
    return robot.legs.map(measureLeg);
}

// The pose of the plate as its body has it, in the left-handed frame of the base.
function physicalPose() {
    const pose = bodyPose(robot.plate);
    const position = pointToLeftHanded(pose.position);
    const rotation = rotationToLeftHanded(pose.rotation);
    return { position: [position.x, position.y - BASE.joints, position.z],
        rotation: [rotation.x, rotation.y, rotation.z, rotation.w] };
}

function commandPose() {
    return StewartKinematics.pose(commandCoords);
}

// How far the plate is from its command: { distance (m), angle (deg) }.
function poseError() {
    const command = commandPose();
    const physical = physicalPose();
    return {
        distance: Math.hypot(command.position[0] - physical.position[0], command.position[1] - physical.position[1],
            command.position[2] - physical.position[2]),
        angle: StewartKinematics.angleBetween(command.rotation, physical.rotation)
    };
}

// The weights that the legs carry.
function loads() {
    const list = [{ mass: StewartMotion.PLATE.mass + 6 * UPPER.mass, at: [0, 0, 0] }];
    if (loadMass > 0) {
        list.push({ mass: loadMass, at: [0, StewartMotion.PLATE.loadHeight, 0] });
    }
    return list;
}

// The largest force that a leg needs to hold the plate at rest in the
// commanded pose: { force (N), leg }.
function largestLegForce() {
    const forces = StewartKinematics.legForces(commandPose(), loads(), GRAVITY);
    let result = { force: 0, leg: 0 };
    (forces || []).forEach(function (force, index) {
        if (Math.abs(force) > result.force) {
            result = { force: Math.abs(force), leg: index + 1 };
        }
    });
    return result;
}

// Mass properties of the plate with a load of `mass` kg: two cylinders about
// their common centre.
function plateMass(mass) {
    const PLATE = StewartMotion.PLATE;
    const total = PLATE.mass + mass;
    const center = mass * PLATE.loadHeight / total;
    const radius = PLATE.radius * PLATE.radius;
    const loadRadius = LOAD.radius * LOAD.radius;
    const side = (PLATE.mass * ((3 * radius + PLATE.thickness * PLATE.thickness) / 12 + center * center) +
        mass * ((3 * loadRadius + LOAD.height * LOAD.height) / 12 + Math.pow(PLATE.loadHeight - center, 2))) / total;
    const turn = (PLATE.mass * radius / 2 + mass * loadRadius / 2) / total;
    // PhysX takes the moments of inertia for the whole mass.
    setMassFrame(robot.plate, total, new THREE.Vector3(0, center, 0), new THREE.Quaternion(),
        new THREE.Vector3(side * total, turn * total, side * total));
}

// Puts a load of `mass` kg on the plate, or takes it away with 0.
function setLoad(mass) {
    loadMass = mass;
    robot.load.visible = mass > 0;
    plateMass(mass);
    document.getElementById('load').value = mass;
    document.getElementById('load-value').textContent = mass.toFixed(0) + ' kg';
}

function removeBall() {
    if (ball) {
        viewer.hide(ball.body);
        world.removeBody(ball.body);
        group.remove(ball.mesh);
        disposeObject(ball.mesh);
        ball = null;
    }
}

// A step of a program: puts a ball on the plate at step.drop ([x, z] on the
// plate), or takes the ball away.
function setBall(step) {
    removeBall();
    if (!step.drop) {
        return;
    }
    const BALL = StewartMotion.BALL;
    const position = scenePoint(robot.plate,
        new LeftHanded.Vector3(step.drop[0], StewartMotion.PLATE.thickness / 2 + BALL.radius + 0.002, step.drop[1]));
    const body = world.addDynamic('ball', position, new THREE.Quaternion(), BALL.mass,
        [{ type: 'sphere', radius: BALL.radius, friction: 0.6, group: GROUP.ball, mask: GROUP.world | GROUP.plate }], [0, 0.02]);
    // Two colours show that the ball rolls.
    const picture = document.createElement('canvas');
    picture.width = 64;
    picture.height = 32;
    const context = picture.getContext('2d');
    context.fillStyle = '#d64b4b';
    context.fillRect(0, 0, 64, 32);
    context.fillStyle = '#f4f6f9';
    context.fillRect(0, 0, 16, 32);
    context.fillRect(32, 0, 16, 32);
    const texture = new THREE.CanvasTexture(picture);
    texture.colorSpace = THREE.SRGBColorSpace;
    const look = material('#ffffff');
    look.map = texture;
    const mesh = new THREE.Mesh(new THREE.SphereGeometry(BALL.radius, 24, 16), look);
    mesh.castShadow = true;
    group.add(mesh);
    syncObject(body.actor, mesh);
    if (shapesVisible) {
        viewer.show(body);
    }
    ball = { mesh: mesh, body: body, position: [step.drop[0], step.drop[1]], velocity: [0, 0],
        height: 0, restSeconds: 0, target: [0, 0], distance: 0, seconds: 0 };
    stats.ball = { largestOnCircle: 0 };
}

// A step of a program: the ball gets a push from outside, as a finger would
// give it. This is the only time that anything but the plate and gravity acts
// on the ball.
function pushBall(step) {
    if (!ball) {
        return;
    }
    const PhysX = world.PhysX;
    const impulse = pointFromLeftHanded(new LeftHanded.Vector3(step.impulse[0], 0, step.impulse[1]));
    const vector = new PhysX.PxVec3(impulse.x, impulse.y, impulse.z);
    ball.body.actor.addForce(vector, PhysX.PxForceModeEnum.eIMPULSE, true);
    PhysX.destroy(vector);
    stats.ball.pushedAt = ball.seconds;
    stats.ball.pushExcursion = 0;
}

// Where the ball is on the plate, as a camera over the plate would see it.
function senseBall(dt) {
    const local = localPoint(robot.plate, pointToLeftHanded(bodyPose(ball.body).position));
    const share = Math.min(1, dt / BALL_FILTER);
    ball.velocity = [ball.velocity[0] + ((local.x - ball.position[0]) / dt - ball.velocity[0]) * share,
        ball.velocity[1] + ((local.z - ball.position[1]) / dt - ball.velocity[1]) * share];
    ball.position = [local.x, local.z];
    ball.height = local.y;
    ball.seconds += dt;
}

function ballLost() {
    return !!ball && (Math.hypot(ball.position[0], ball.position[1]) > StewartMotion.PLATE.radius ||
        ball.height < -0.05);
}

// Starts the move of a program step. Returns '' or the reason why a pose on
// the way cannot be reached.
function startMove(step) {
    const from = Object.assign({}, commandCoords);
    for (let index = 1; index <= 20; index++) {
        const result = StewartKinematics.inverse(StewartKinematics.pose(StewartMotion.blend(from, step.pose, index / 20)));
        if (!result.reachable) {
            return result.reason;
        }
    }
    motion = { kind: 'move', from: from, to: Object.assign({}, step.pose), seconds: step.seconds, elapsed: 0 };
    pace = 1;
    halting = false;
    return '';
}

function startPattern(step) {
    motion = { kind: 'pattern', name: step.name, seconds: step.seconds, elapsed: 0 };
    pace = 1;
    halting = false;
}

function startBalance(step) {
    motion = { kind: 'balance', target: step.target, elapsed: 0, push: [0, 0],
        tilt: { roll: commandCoords.roll, pitch: commandCoords.pitch } };
}

// The pose that the motion asks for after `elapsed` s.
function motionCoords(elapsed) {
    return motion.kind === 'move' ? StewartMotion.moving(motion.from, motion.to, elapsed, motion.seconds)
        : StewartMotion.ride(Math.min(elapsed, motion.seconds));
}

// Advances the motion by one step and gives the legs their commands.
function updateCommand(dt) {
    const previous = robot.legs.map(function (leg) { return leg.command; });
    let next = null;
    if (motion && motion.kind === 'balance') {
        motion.elapsed += dt;
        let wanted = { roll: 0, pitch: 0 };
        if (ball) {
            const target = motion.target === 'circle' ? StewartMotion.circleTarget(motion.elapsed)
                : { position: [0, 0], velocity: [0, 0], acceleration: null };
            ball.target = target.position;
            wanted = StewartMotion.ballTilt(
                [target.position[0] - ball.position[0], target.position[1] - ball.position[1]],
                [target.velocity[0] - ball.velocity[0], target.velocity[1] - ball.velocity[1]], target.acceleration,
                motion, Math.hypot(ball.velocity[0], ball.velocity[1]), dt);
        }
        const share = Math.min(1, dt / StewartMotion.CONTROL.lag);
        motion.tilt.roll += (wanted.roll - motion.tilt.roll) * share;
        motion.tilt.pitch += (wanted.pitch - motion.tilt.pitch) * share;
        commandCoords = StewartMotion.at({ roll: motion.tilt.roll, pitch: motion.tilt.pitch });
    } else if (motion) {
        if (halting) {
            pace = Math.max(0, pace - dt / STOP_SECONDS);
        }
        motion.elapsed = Math.min(motion.seconds, motion.elapsed + dt * pace);
        commandCoords = motionCoords(motion.elapsed);
        if (motion.elapsed >= motion.seconds || pace <= 0) {
            motion = null;
        } else {
            next = motionCoords(motion.elapsed + dt * pace);
        }
    }
    if (!motion) {
        pace = 1;
        halting = false;
    }
    const now = StewartKinematics.inverse(commandPose());
    // The feed-forward of a leg is the speed that the motion plans for the
    // step that begins now. While the ball is led there is no plan, and it
    // is the speed of the last step.
    const ahead = next ? StewartKinematics.inverse(StewartKinematics.pose(next)).lengths : null;
    robot.legs.forEach(function (leg, index) {
        leg.command = Math.min(StewartKinematics.geometry.maxLength,
            Math.max(StewartKinematics.geometry.minLength, now.lengths[index]));
        leg.feedRate = ahead ? (ahead[index] - now.lengths[index]) / dt : (leg.command - previous[index]) / dt;
    });
}

// A mark of the running program.
function mark(name, data) {
    if (name === 'begin') {
        marks.begin = task.seconds;
        stats.largestDistance = 0;
        stats.largestAngle = 0;
        stats.poses = [];
    } else if (name === 'pose') {
        const error = poseError();
        stats.poses.push({ key: data.key, distance: error.distance, angle: error.angle });
    } else if (name === 'centered' && ball) {
        stats.ball.centerSeconds = ball.seconds;
        stats.ball.centerDistance = ball.distance;
    } else if (name === 'recovered' && ball) {
        stats.ball.recoverSeconds = ball.seconds - stats.ball.pushedAt;
    } else if (name === 'circled') {
        stats.ball.circled = true;
    } else if (name === 'held') {
        const error = poseError();
        stats.load = { mass: loadMass, distance: error.distance, angle: error.angle, force: largestLegForce() };
    }
}

// After a failure the plate holds where it is: its command is its pose.
function programFailed() {
    motion = null;
    pace = 1;
    halting = false;
    const physical = physicalPose();
    commandCoords = StewartKinematics.coordinates(physical);
    robot.legs.forEach(function (leg) { leg.feedRate = 0; });
}

function taskContext() {
    const error = poseError();
    return {
        ready: (!motion || motion.kind === 'balance') && plateSpeed < READY.speed &&
            robot.following.every(function (value) { return Math.abs(value) < READY.length; }),
        off: error.distance > OFF.distance || error.angle > OFF.angle,
        ballLost: ballLost(),
        ballAtRest: !!ball && ball.restSeconds >= REST.seconds
    };
}

// Starts a program. `name` is the key of a stage, or 'manual'.
function runProgram(name, program) {
    programName = name;
    message = '';
    // A load that the legs cannot hold pushes the plate away from its
    // command. A program starts from where the plate is.
    const error = poseError();
    if (!motion && (error.distance > 0.001 || error.angle > 0.2)) {
        commandCoords = StewartKinematics.coordinates(physicalPose());
    }
    task.run(program);
    if (!task.busy) {
        programEnded();
    }
}

function runStage(index) {
    const entry = StewartMotion.stages[index];
    runProgram(entry.key, entry.program());
}

// Records how the program ended, and sets the time to the next stage.
function programEnded() {
    const entry = StewartMotion.stages.find(function (item) { return item.key === programName; });
    const failed = task.state === 'FAILED';
    if (entry) {
        stats.stages[entry.key] = { seconds: task.seconds - marks.begin, failed: failed, failure: task.failure,
            distance: stats.largestDistance, angle: stats.largestAngle };
    }
    if (failed) {
        const expected = entry && entry.fails;
        message = (expected ? 'Failed, as it should: ' : 'Failed: ') + task.failure +
            (task.failure === 'The plate does not follow its command' ? overload : '') + '.';
        if (!expected) {
            stats.failures++;
        }
    } else if (task.state === 'DONE') {
        message = entry ? entry.name + ': done in ' + (task.seconds - marks.begin).toFixed(1) + ' s.' : 'Done.';
    }
    demoWait = failed ? DEMO_FAILURE_SECONDS : DEMO_PAUSE_SECONDS;
}

// Auto Demo: the stages one after the other, each loop without ball and
// load. After a failure that should not happen it starts over.
function updateDemo(dt) {
    if (task.busy) {
        return;
    }
    demoWait -= dt;
    if (demoWait > 0) {
        return;
    }
    if (ball || loadMass > 0) {
        // The plate is cleared first, and comes to rest without its load.
        removeBall();
        setLoad(0);
        demoWait = DEMO_CLEAR_SECONDS;
        return;
    }
    const stages = StewartMotion.stages;
    const last = stages[demoStage];
    const unexpected = last && task.state === 'FAILED' && !last.fails;
    demoStage = unexpected ? 0 : (demoStage + 1) % stages.length;
    if (demoStage === 0 && last && !unexpected) {
        stats.loops++;
    }
    runStage(demoStage);
}

// Before every physics step: the sensors, the program and the leg motors.
function control(dt) {
    const measured = measuredLengths();
    const position = bodyPose(robot.plate).position;
    plateSpeed = lastPlatePosition ? position.distanceTo(lastPlatePosition) / dt : 0;
    lastPlatePosition = position;
    robot.following = robot.legs.map(function (leg, index) { return leg.command - measured[index]; });
    if (ball) {
        senseBall(dt);
        ball.distance = Math.hypot(ball.position[0] - ball.target[0], ball.position[1] - ball.target[1]);
        const still = ball.distance < REST.distance && Math.hypot(ball.velocity[0], ball.velocity[1]) < REST.speed;
        ball.restSeconds = still ? ball.restSeconds + dt : 0;
        if (motion && motion.kind === 'balance' && motion.target === 'circle') {
            stats.ball.largestOnCircle = Math.max(stats.ball.largestOnCircle, ball.distance);
        }
        if (stats.ball.pushedAt !== undefined && stats.ball.recoverSeconds === undefined) {
            stats.ball.pushExcursion = Math.max(stats.ball.pushExcursion, ball.distance);
        }
    }
    const wasBusy = task.busy;
    if (wasBusy) {
        // What the legs need in the pose that is asked for now, in case the
        // program fails in this step: after that the command is another.
        const need = largestLegForce();
        overload = need.force > StewartMotion.LEG.force
            ? '. Leg ' + need.leg + ' needs ' + need.force.toFixed(0) + ' N to hold the plate there, and its motor has ' +
                StewartMotion.LEG.force + ' N' : '';
    }
    task.update(dt, taskContext());
    if (wasBusy && !task.busy) {
        programEnded();
    }
    if (autoDemo) {
        updateDemo(dt);
    }
    updateCommand(dt);
    robot.legs.forEach(function (leg, index) {
        const velocity = Math.min(LEG_SPEED, Math.max(-LEG_SPEED,
            leg.feedRate + StewartMotion.LEG.gain * (leg.command - measured[index])));
        Articulation.setVelocity(leg.slider, velocity);
    });
    if (task.busy) {
        const error = poseError();
        stats.largestDistance = Math.max(stats.largestDistance, error.distance);
        stats.largestAngle = Math.max(stats.largestAngle, error.angle);
    }
    if (physicsTicks % FORWARD_TICKS === 0) {
        updateForward(measured);
    }
}

// Forward kinematics: the pose from the six measured leg lengths, and how far
// it is from the pose of the body of the plate.
function updateForward(measured) {
    const result = StewartKinematics.forward(measured, stats.forward && stats.forward.converged ? stats.forward.pose : null);
    const physical = physicalPose();
    result.distance = Math.hypot(result.pose.position[0] - physical.position[0], result.pose.position[1] - physical.position[1],
        result.pose.position[2] - physical.position[2]);
    result.angle = StewartKinematics.angleBetween(result.pose.rotation, physical.rotation);
    stats.forward = result;
    if (result.converged) {
        stats.largestForward.distance = Math.max(stats.largestForward.distance, result.distance);
        stats.largestForward.angle = Math.max(stats.largestForward.angle, result.angle);
        stats.largestForward.iterations = Math.max(stats.largestForward.iterations, result.iterations);
    }
}

function updateReadouts() {
    if (!robot || !stats) {
        return;
    }
    const measured = measuredLengths();
    const physical = physicalPose();
    if (!Number.isFinite(physical.position[0] + physical.position[1] + physical.rotation[3] + measured[0])) {
        reportError(new Error('Non-finite physics state. Reload the page to restart.'));
        return;
    }
    robot.target.visible = !!ball;
    if (ball) {
        robot.target.position.x = ball.target[0];
        robot.target.position.z = -ball.target[1];
    }
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    const stages = StewartMotion.stages;
    const entry = stages.find(function (item) { return item.key === programName; });
    const coords = StewartKinematics.coordinates(physical);
    const error = poseError();
    text('demo-stage', autoDemo
        ? (demoStage < 0 ? 'Starting' : (demoStage + 1) + ' of ' + stages.length + ': ' + stages[demoStage].name)
        : (entry && task.busy ? entry.name : 'Manual'));
    text('program-step', task.step ? task.step.label : '–');
    text('result', message || '–');
    // One digit, and no "-0.0".
    const fixed = function (value) { return (Math.round(value * 10) / 10 + 0).toFixed(1); };
    text('pose-position', fixed(coords.x / MM) + ' / ' + fixed(coords.z / MM) + ' / ' + fixed(coords.y / MM) + ' mm');
    text('pose-angles', fixed(coords.roll) + ' / ' + fixed(coords.pitch) + ' / ' + fixed(coords.yaw) + ' deg');
    text('pose-error', (error.distance / MM).toFixed(1) + ' mm, ' + error.angle.toFixed(2) + ' deg');
    text('pose-worst', (stats.largestDistance / MM).toFixed(1) + ' mm, ' + stats.largestAngle.toFixed(2) + ' deg');
    text('legs', measured.map(function (value) { return (value / MM).toFixed(0); }).join(' / ') + ' mm');
    const need = largestLegForce();
    text('leg-force', need.force.toFixed(0) + ' N of ' + StewartMotion.LEG.force + ' N, leg ' + need.leg);
    const forward = stats.forward;
    text('forward', !forward ? '–' : !forward.converged ? 'no answer'
        : forward.iterations + (forward.iterations === 1 ? ' step, ' : ' steps, ') + (forward.distance / MM).toFixed(2) + ' mm and ' +
            forward.angle.toFixed(3) + ' deg from the body');
    text('ball', ball ? (ball.distance / MM).toFixed(0) + ' mm from its target' : '–');
    // A ball that rolls without slipping moves as fast as its spin times its radius.
    text('ball-rolling', ball ? (ballVelocity().length() / MM).toFixed(0) + ' / ' +
        (ballAngularVelocity().length() * StewartMotion.BALL.radius / MM).toFixed(0) + ' mm/s' : '–');
    text('ball-push', stats.ball.recoverSeconds !== undefined
        ? (stats.ball.pushExcursion / MM).toFixed(0) + ' mm away, back after ' + stats.ball.recoverSeconds.toFixed(1) + ' s' : '–');
    text('ball-circle', stats.ball.circled ? 'within ' + (stats.ball.largestOnCircle / MM).toFixed(0) + ' mm of its target' : '–');
    text('counts', stats.loops + ' / ' + stats.failures);
    text('time', (physicsTicks * TIME_STEP).toFixed(2) + ' s' + (paused ? ' (paused)' : ''));
    syncButtons();
}

// Velocity (m/s) and spin (rad/s) of the ball in the left-handed frame.
function ballVelocity() {
    const v = ball.body.actor.getLinearVelocity();
    return new LeftHanded.Vector3(v.x, v.y, -v.z);
}

function ballAngularVelocity() {
    const w = ball.body.actor.getAngularVelocity();
    return new LeftHanded.Vector3(-w.x, -w.y, w.z);
}

// Sets the velocity and the spin of the ball, given in the left-handed frame.
function setBallVelocity(velocity, spin) {
    const PhysX = world.PhysX;
    const v = new PhysX.PxVec3(velocity.x, velocity.y, -velocity.z);
    const w = new PhysX.PxVec3(-spin.x, -spin.y, spin.z);
    ball.body.actor.setLinearVelocity(v, true);
    ball.body.actor.setAngularVelocity(w, true);
    PhysX.destroy(v);
    PhysX.destroy(w);
}

// The pose in the target fields.
function targetFromControls() {
    const value = function (id) { return Number(document.getElementById(id).value); };
    return { x: value('target-x') * MM, y: value('target-y') * MM, z: value('target-z') * MM,
        roll: value('target-roll'), pitch: value('target-pitch'), yaw: value('target-yaw') };
}

function updateReach() {
    const target = targetFromControls();
    const output = document.getElementById('reach');
    if (!Object.values(target).every(Number.isFinite)) {
        output.textContent = 'Not a number';
        return;
    }
    const result = StewartKinematics.inverse(StewartKinematics.pose(target));
    output.textContent = result.reachable ? 'Reachable' : 'Out of reach. ' + result.reason + '.';
}

// The manual controls work while no program runs.
function syncButtons() {
    const idle = !autoDemo && !task.busy && !halting;
    document.getElementById('run').textContent = !autoDemo && task.busy ? 'Stop Program' : 'Run Program';
    document.getElementById('run').disabled = autoDemo;
    for (const id of ['program', 'move', 'home', 'load', 'target-x', 'target-y', 'target-z', 'target-roll', 'target-pitch',
        'target-yaw']) {
        document.getElementById(id).disabled = !idle;
    }
}

// Ends the program. A move or a pattern slows down on its way and stops; the
// ball is taken away.
function stopProgram() {
    task.stop();
    if (motion && motion.kind === 'balance') {
        motion = null;
    } else if (motion) {
        halting = true;
    }
    removeBall();
    message = 'Stopped.';
}

function setDemo(enabled) {
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    if (task.busy) {
        stopProgram();
    }
    if (enabled) {
        message = '';
        demoStage = -1;
        demoWait = 0.5;
    }
    syncButtons();
}

function setPaused(value) {
    paused = value;
    world.enabled = !paused;
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

// Advances the simulation by one physics tick while paused.
function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    world.step();
    draw();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    const bodies = robot.bodies.concat(ball ? [ball.body] : []);
    for (const body of bodies) {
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
    if (ball) {
        syncObject(ball.body.actor, ball.mesh);
    }
    viewer.update();
    updateReadouts();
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
    removeBall();
    viewer.dispose();
    stage.scene.remove(group);
    disposeObject(group);
    world.release();
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    programName = '';
    message = '';
    createWorld();
    syncControls();
}

function syncControls() {
    document.getElementById('shapes').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    document.getElementById('program').value = StewartMotion.stages[0].key;
    const home = StewartKinematics.home;
    document.getElementById('target-x').value = (home.x / MM).toFixed(0);
    document.getElementById('target-y').value = (home.y / MM).toFixed(0);
    document.getElementById('target-z').value = (home.z / MM).toFixed(0);
    document.getElementById('target-roll').value = home.roll;
    document.getElementById('target-pitch').value = home.pitch;
    document.getElementById('target-yaw').value = home.yaw;
    shapesVisible = true;
    setLoad(0);
    setDemo(true);
    setPhysicsShapes(true);
    updateReach();
    draw();
}

// Time of a manual move (s): no faster than 0.15 m/s and 25 deg/s.
function moveSeconds(from, to) {
    const distance = Math.hypot(to.x - from.x, to.y - from.y, to.z - from.z);
    const angle = Math.max(Math.abs(to.roll - from.roll), Math.abs(to.pitch - from.pitch), Math.abs(to.yaw - from.yaw));
    return Math.max(0.6, 1.875 * distance / 0.15, 1.875 * angle / 25);
}

function setupControls() {
    const program = document.getElementById('program');
    StewartMotion.stages.forEach(function (entry, index) {
        program.add(new Option((index + 1) + '. ' + entry.name, entry.key));
    });
    document.getElementById('run').addEventListener('click', function () {
        if (task.busy) {
            stopProgram();
        } else {
            removeBall();
            runStage(StewartMotion.stages.findIndex(function (entry) { return entry.key === program.value; }));
        }
    });
    for (const id of ['target-x', 'target-y', 'target-z', 'target-roll', 'target-pitch', 'target-yaw']) {
        document.getElementById(id).addEventListener('input', updateReach);
        document.getElementById(id).addEventListener('change', updateReach);
    }
    document.getElementById('move').addEventListener('click', function () {
        const target = targetFromControls();
        if (!Object.values(target).every(Number.isFinite)) {
            message = 'The target is not a number.';
            return;
        }
        runProgram('manual', [{ op: 'move', pose: target, seconds: moveSeconds(commandCoords, target), label: 'To the target pose' }]);
    });
    document.getElementById('home').addEventListener('click', function () {
        const target = StewartMotion.at({});
        runProgram('manual', [{ op: 'move', pose: target, seconds: moveSeconds(commandCoords, target), label: 'Home' }]);
    });
    const load = document.getElementById('load');
    load.addEventListener('input', function () { setLoad(Number(load.value)); });
    document.getElementById('demo').addEventListener('change', function (event) { setDemo(event.target.checked); });
    document.getElementById('shapes').addEventListener('change', function (event) { setPhysicsShapes(event.target.checked); });
    document.getElementById('pause').addEventListener('click', function () { setPaused(!paused); });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', resetSimulation);
    syncControls();
}

// Size (m) of the collision shape of a body in its own frame: [x, y, z].
function shapeSize(body) {
    const PhysX = world.PhysX;
    const holder = new PhysX.PxGeometryHolder(body.shapes[0].shape.getGeometry());
    let size;
    const type = holder.getType();
    if (type === PhysX.PxGeometryTypeEnum.eCONVEXMESH) {
        const bounds = holder.convexMesh().convexMesh.getLocalBounds();
        size = [bounds.maximum.x - bounds.minimum.x, bounds.maximum.y - bounds.minimum.y, bounds.maximum.z - bounds.minimum.z];
    } else if (type === PhysX.PxGeometryTypeEnum.eSPHERE) {
        const radius = holder.sphere().radius;
        size = [2 * radius, 2 * radius, 2 * radius];
    } else if (type === PhysX.PxGeometryTypeEnum.eBOX) {
        const half = holder.box().halfExtents;
        size = [2 * half.x, 2 * half.y, 2 * half.z];
    }
    PhysX.destroy(holder);
    return size;
}

// The bodies that are drawn, with their meshes: the robot and the ball.
function drawnBodies() {
    return robot.meshes.concat(ball ? [{ body: ball.body, mesh: ball.mesh }] : []);
}

// The state and functions that tests/threejs-physx/stewart_platform.js uses.
// Points, poses and velocities are in the left-handed frame of the Babylon.js
// sample.
window.sample = {
    TIME_STEP: TIME_STEP,
    GRAVITY: GRAVITY,
    DEG: DEG,
    UPPER: UPPER,
    REST: REST,
    STOP_SECONDS: STOP_SECONDS,
    LEG_SPEED: LEG_SPEED,
    get world() { return world; },
    get stage() { return stage; },
    get viewer() { return viewer; },
    get robot() { return robot; },
    get ball() { return ball; },
    get task() { return task; },
    get motion() { return motion; },
    get stats() { return stats; },
    get commandCoords() { return commandCoords; },
    get loadMass() { return loadMass; },
    get message() { return message; },
    get programName() { return programName; },
    get plateSpeed() { return plateSpeed; },
    get physicsTicks() { return physicsTicks; },
    get paused() { return paused; },
    get autoDemo() { return autoDemo; },
    get demoStage() { return demoStage; },
    get shapesVisible() { return shapesVisible; },
    measuredLengths: measuredLengths,
    physicalPose: physicalPose,
    poseError: poseError,
    largestLegForce: largestLegForce,
    loads: loads,
    setLoad: setLoad,
    setBall: setBall,
    removeBall: removeBall,
    ballLost: ballLost,
    runProgram: runProgram,
    runStage: runStage,
    resetSimulation: resetSimulation,
    setDemo: setDemo,
    setPhysicsShapes: setPhysicsShapes,
    setPaused: setPaused,
    stepOnce: stepOnce,
    updateReadouts: updateReadouts,
    worldPoint: worldPoint,
    toScene: toScene,
    ballPosition: function () { return pointToLeftHanded(bodyPose(ball.body).position); },
    ballVelocity: ballVelocity,
    ballAngularVelocity: ballAngularVelocity,
    setBallVelocity: setBallVelocity,
    shapeSize: shapeSize,
    plateBodyMass: function () { return robot.plate.actor.getMass(); },
    drawnBodies: drawnBodies,
    startLoop: startLoop,
    stopLoop: stopLoop,
    advanceFrame: function (milliseconds) { world.advance(milliseconds); },
    draw: draw,
    counts: function () {
        return [shapeCount(), world.scene.getNbConstraints(), world.scene.getNbArticulations(), world.bodies.length,
            objectCount(stage.scene), viewer.entries.size];
    }
};

async function init() {
    // The camera looks down on the plate, so that the ball is in view.
    stage = createStage(canvas, { alpha: -Math.PI / 2 - 0.6, beta: 0.95, radius: 2.5, minDistance: 1.2, maxDistance: 10,
        target: pointFromLeftHanded(new LeftHanded.Vector3(0, 0.38, 0)) });
    stage.camera.near = 0.03;
    stage.camera.updateProjectionMatrix();
    // The sun shines from where it does in the Babylon.js sample, and its
    // shadow map covers the platform, so the shadows of the legs keep their shape.
    stage.sun.position.copy(pointFromLeftHanded(new LeftHanded.Vector3(-0.4, 1, -0.5)).multiplyScalar(6));
    const shadow = stage.sun.shadow.camera;
    shadow.left = -2;
    shadow.right = 2;
    shadow.bottom = -2;
    shadow.top = 2;
    shadow.updateProjectionMatrix();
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
