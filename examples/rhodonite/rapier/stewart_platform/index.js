import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    DEG, RHODONITE_VERSION, RAPIER_VERSION,
    FixedStepLoop, createApp, createMaterial, createMesh, createStage,
    disposeEntities, loadRapier, mirrorAxis, mirrorPoint, mirrorRotation,
    quaternionFromAxis, quaternionInverse, quaternionMultiply,
    refreshEntities, render, rotateVector
} from '../rhodonite-rapier-common.js?v=20261202b';

const TIME_STEP = 1 / 240;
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
// Rapier solver: substeps of a step and PGS passes in each. The plate hangs
// on six closed loops of joints, and the solver does not quite converge in
// them: at rest the legs stay short of their command by an amount that
// grows with the load and shrinks with the passes. Without load it was
// 0.17 mm with 32 substeps of 2 passes, 0.061 mm with 16 x 8 and 0.021 mm
// with 16 x 16; with 53 kg, 0.81 mm with 16 x 8 and 0.42 mm with 16 x 16.
// A leg motor is a damper toward its target velocity (N s/m), with the
// largest force of the motor. Havok's velocity motor holds its velocity as
// a constraint does; a damper this strong does the same until the force
// runs out. A contact of Rapier is a spring of `contactFrequency` (Hz); with
// the default of 30 Hz the ball sank 0.34 to 0.47 mm into the plate and
// bobbed, and after the circle it went on rolling 6 mm to and fro about the
// middle at up to 47 mm/s, so that it never came to rest. At 240 Hz it sinks
// at most 0.13 mm and comes to rest.
const SOLVER = { iterations: 16, pgsIterations: 16, motorDamping: 1e5, contactFrequency: 240 };
const IDENTITY = { x: 0, y: 0, z: 0, w: 1 };

const canvas = document.getElementById('c');
let app;
let stage;
let materials;
let world;
let loop;
let robot;
let ball;
let task;
let stats;
let physicsTicks = 0;
let autoDemo = false;
let paused = false;
let shapesVisible = true;
// The page draws and steps on its own, or a test steps it.
let manualMode = false;
let lastFrameTime = 0;
// After an error the page stops.
let failed = false;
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

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    loop?.stop();
    failed = true;
}

function vector(x, y, z) {
    return { x: x, y: y, z: z };
}

function add(a, b, scale) {
    const s = scale === undefined ? 1 : scale;
    return vector(a.x + b.x * s, a.y + b.y * s, a.z + b.z * s);
}

function distanceBetween(a, b) {
    return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

// Points, poses and velocities of the page are in the frame of the
// Babylon.js sample; Rapier and Rhodonite have Z mirrored (see
// rhodonite-rapier-common.js). These give a body in that frame.
function bodyPosition(body) {
    return mirrorPoint(body.translation());
}

function bodyRotation(body) {
    return mirrorRotation(body.rotation());
}

// A point given in the frame of a body, in the scene.
function worldPoint(body, local) {
    return add(bodyPosition(body), rotateVector(local, bodyRotation(body)));
}

// A point of the scene in the frame of a body.
function localPoint(body, point) {
    return rotateVector(add(point, bodyPosition(body), -1), quaternionInverse(bodyRotation(body)));
}

// A point of the frame of the base ([x, y, z]) in the scene. Both have Y up,
// and the rotations of StewartKinematics are those of the scene.
function toScene(point) {
    return vector(point[0], point[1] + BASE.joints, point[2]);
}

// The rotation that turns Y onto the unit vector `direction`.
function alignFromY(direction) {
    const axis = vector(direction.z, 0, -direction.x);
    const length = Math.hypot(axis.x, axis.z);
    if (length < 1e-9) {
        return quaternionFromAxis(vector(1, 0, 0), direction.y < 0 ? 180 : 0);
    }
    return quaternionFromAxis(vector(axis.x / length, 0, axis.z / length),
        Math.acos(Math.min(1, Math.max(-1, direction.y))) / DEG);
}

function packGroups(membership, filter) {
    return ((membership & 0xffff) << 16) | (filter & 0xffff);
}

function setPose(entity, position, rotation) {
    entity.position = Rn.Vector3.fromCopy3(position.x, position.y, position.z);
    if (rotation) {
        entity.rotation = Rn.Quaternion.fromCopy4(rotation.x, rotation.y, rotation.z, rotation.w);
    }
}

function setVisible(entity, visible) {
    entity.getSceneGraph().isVisible = visible;
}

function createMaterials() {
    materials = {
        floor: createMaterial(app.engine, '#8c96a3', { shadow: true }),
        grid: createMaterial(app.engine, '#a3b1c2', { lighting: false }),
        base: createMaterial(app.engine, '#48576b'),
        plate: createMaterial(app.engine, '#34465e'),
        load: createMaterial(app.engine, '#c2410c'),
        mark: createMaterial(app.engine, '#f2c94c'),
        ring: createMaterial(app.engine, '#dbe4ee', { lighting: false }),
        target: createMaterial(app.engine, '#f2c94c', { lighting: false }),
        mount: createMaterial(app.engine, '#8f9cad'),
        rod: createMaterial(app.engine, '#56677c'),
        legs: LEG_COLORS.map(function (color) { return createMaterial(app.engine, color); }),
        ballRed: createMaterial(app.engine, '#d64b4b'),
        ballWhite: createMaterial(app.engine, '#f4f6f9'),
        shape: createMaterial(app.engine, '#ff2bd6', { wireframe: true })
    };
}

function keep(entity) {
    robot.visualEntities.push(entity);
    return entity;
}

// A body of the scene: a box, cylinder or sphere at `position` (frame of the
// Babylon.js sample). The bodies are built without rotation; a leg turns its
// collider and its mesh by `shapeRotation` (Rapier frame) instead, so that
// the joints of the leg can be given one axis for both of their bodies (see
// createRobot). A body of mass 0 is fixed.
function addBody(spec) {
    const description = spec.mass > 0 ? RAPIER.RigidBodyDesc.dynamic() : RAPIER.RigidBodyDesc.fixed();
    const position = mirrorPoint(spec.position);
    description.setTranslation(position.x, position.y, position.z);
    if (spec.mass > 0) {
        description.setLinearDamping(spec.damping[0]).setAngularDamping(spec.damping[1]).setCanSleep(false);
    }
    const body = world.createRigidBody(description);
    let colliderDescription;
    let volume;
    if (spec.type === 'box') {
        colliderDescription = RAPIER.ColliderDesc.cuboid(spec.size.x / 2, spec.size.y / 2, spec.size.z / 2);
        volume = spec.size.x * spec.size.y * spec.size.z;
    } else if (spec.type === 'cylinder') {
        colliderDescription = RAPIER.ColliderDesc.cylinder(spec.height / 2, spec.radius);
        volume = Math.PI * spec.radius * spec.radius * spec.height;
    } else {
        colliderDescription = RAPIER.ColliderDesc.ball(spec.radius);
        volume = 4 * Math.PI * Math.pow(spec.radius, 3) / 3;
    }
    if (spec.shapeRotation) {
        colliderDescription.setRotation(spec.shapeRotation);
    }
    colliderDescription.setFriction(spec.friction).setRestitution(0)
        .setCollisionGroups(packGroups(spec.group, spec.mask));
    if (spec.mass > 0) {
        colliderDescription.setDensity(spec.mass / volume);
    }
    const collider = world.createCollider(colliderDescription, body);
    const shape = { type: spec.type, size: spec.size, radius: spec.radius, height: spec.height };
    const record = { name: spec.name, body: body, collider: collider, offset: spec.shapeRotation || IDENTITY };
    if (spec.material) {
        record.mesh = keep(createMesh(app.engine, Object.assign({ material: spec.material }, shape)));
    }
    record.overlay = keep(createMesh(app.engine, Object.assign({ material: materials.shape }, shape)));
    robot.overlays.push(record.overlay);
    return record;
}

// A mesh that rides on the plate at `local` (Rapier frame of the plate).
function attach(entity, local) {
    keep(entity);
    const entry = { entity: entity, local: local };
    robot.attached.push(entry);
    return entry;
}

// The lines of a polygon of `points` ([x, y, z] in the Rapier frame).
function createLines(points, material) {
    const positions = [];
    for (let index = 0; index + 1 < points.length; index++) {
        positions.push.apply(positions, points[index].concat(points[index + 1]));
    }
    const primitive = Rn.Primitive.createPrimitive(app.engine, {
        attributes: [new Float32Array(positions)],
        attributeSemantics: [Rn.VertexAttribute.Position.XYZ],
        primitiveMode: Rn.PrimitiveMode.Lines,
        material: material
    });
    return Rn.MeshHelper.createShape(app.engine, primitive);
}

// Two colours show that the ball rolls: the ball is drawn as four lunes
// about its Y axis, two red and two white, as the texture of the Babylon.js
// sample paints it. `quarters` are the lunes of this mesh (0 to 3).
function createLunes(radius, quarters, material) {
    const positions = [];
    const normals = [];
    const rows = 16;
    const columns = 8;
    const unit = function (theta, phi) {
        return [Math.sin(theta) * Math.cos(phi), Math.cos(theta), Math.sin(theta) * Math.sin(phi)];
    };
    for (const quarter of quarters) {
        for (let column = 0; column < columns; column++) {
            const phi0 = (quarter + column / columns) * Math.PI / 2;
            const phi1 = (quarter + (column + 1) / columns) * Math.PI / 2;
            for (let row = 0; row < rows; row++) {
                const theta0 = row / rows * Math.PI;
                const theta1 = (row + 1) / rows * Math.PI;
                const a = unit(theta0, phi0);
                const b = unit(theta1, phi0);
                const c = unit(theta1, phi1);
                const d = unit(theta0, phi1);
                // Counter-clockwise as seen from outside.
                for (const point of [a, d, b, d, c, b]) {
                    normals.push(point[0], point[1], point[2]);
                    positions.push(point[0] * radius, point[1] * radius, point[2] * radius);
                }
            }
        }
    }
    const primitive = Rn.Primitive.createPrimitive(app.engine, {
        attributes: [new Float32Array(positions), new Float32Array(normals)],
        attributeSemantics: [Rn.VertexAttribute.Position.XYZ, Rn.VertexAttribute.Normal.XYZ],
        primitiveMode: Rn.PrimitiveMode.Triangles,
        material: material
    });
    return Rn.MeshHelper.createShape(app.engine, primitive);
}

function addFloor() {
    robot.floor = addBody({ name: 'floor', type: 'box', size: vector(8, 0.10, 8), position: vector(0, -0.05, 0), mass: 0,
        friction: 0.8, group: GROUP.world, mask: GROUP.ball, material: materials.floor });
    for (let index = -4; index <= 4; index++) {
        keep(createMesh(app.engine, { type: 'box', size: vector(0.008, 0.004, 8), position: vector(index, 0.002, 0),
            material: materials.grid }));
        keep(createMesh(app.engine, { type: 'box', size: vector(8, 0.004, 0.008), position: vector(0, 0.002, index),
            material: materials.grid }));
    }
}

// The base, the six legs and the plate. A tube stands on the base on a
// joint that tilts in two directions and does not let it turn about its own
// axis (a generic joint of Rapier with its three directions and its twist
// locked), its rod slides in it on a prismatic joint, driven by a velocity
// motor of limited force, and a ball joint ties the rod to the plate. A
// generic or prismatic joint of Rapier takes one axis, in the frame of each
// of its two bodies; the legs are built without rotation, so that the axis
// of a leg is the same vector in the frames of the base, the tube and the rod.
function createRobot() {
    const PLATE = StewartMotion.PLATE;
    const geometry = StewartKinematics.geometry;
    const home = StewartKinematics.pose(StewartKinematics.home);
    const start = StewartKinematics.legs(home);
    robot = { bodies: [], joints: [], visualEntities: [], overlays: [], attached: [], following: [0, 0, 0, 0, 0, 0] };
    addFloor();
    const base = addBody({ name: 'base', type: 'cylinder', radius: BASE.radius, height: BASE.height,
        position: vector(0, BASE.height / 2, 0), mass: 0, friction: 0.6, group: GROUP.world, mask: GROUP.ball,
        material: materials.base });
    const plate = addBody({ name: 'plate', type: 'cylinder', radius: PLATE.radius, height: PLATE.thickness,
        position: toScene(home.position), mass: PLATE.mass, damping: [0.02, 0.05], friction: 0.6, group: GROUP.plate,
        mask: GROUP.ball, material: materials.plate });
    robot.bodies.push(base, plate);
    robot.base = base;
    robot.plate = plate;
    // The load: drawn on the plate, and part of its mass.
    robot.load = attach(createMesh(app.engine, { type: 'cylinder', radius: LOAD.radius, height: LOAD.height,
        material: materials.load }), vector(0, PLATE.thickness / 2 + LOAD.height / 2, 0)).entity;
    // A line on the plate shows where its X axis points.
    attach(createMesh(app.engine, { type: 'box', size: vector(0.16, 0.002, 0.012), material: materials.mark }),
        vector(PLATE.radius - 0.10, PLATE.thickness / 2 + 0.001, 0));
    // The circle on which the ball is led, and a mark where the ball should be.
    const circle = [];
    for (let index = 0; index <= 72; index++) {
        const angle = 2 * Math.PI * index / 72;
        circle.push([StewartMotion.CIRCLE.radius * Math.cos(angle), 0, StewartMotion.CIRCLE.radius * Math.sin(angle)]);
    }
    attach(createLines(circle, materials.ring), vector(0, PLATE.thickness / 2 + 0.001, 0));
    robot.target = attach(createMesh(app.engine, { type: 'cylinder', radius: 0.015, height: 0.002, material: materials.target }),
        vector(0, PLATE.thickness / 2 + 0.001, 0));

    const legs = start.directions.map(function (direction, index) {
        const from = toScene(StewartKinematics.base[index]);
        const to = toScene(start.anchors[index]);
        const along = vector(direction[0], direction[1], direction[2]);
        const alongNative = mirrorPoint(along);
        const shapeRotation = alignFromY(alongNative);
        const mount = keep(createMesh(app.engine, { type: 'cylinder', radius: 0.045, height: BASE.joints - BASE.height,
            material: materials.mount }));
        setPose(mount, mirrorPoint(vector(from.x, (BASE.joints + BASE.height) / 2, from.z)));
        const lower = addBody({ name: 'leg-tube-' + (index + 1), type: 'cylinder', radius: LOWER.radius, height: LOWER.length,
            position: add(from, along, LOWER.length / 2), shapeRotation: shapeRotation, mass: LOWER.mass,
            damping: [0.02, 0.05], friction: 0.6, group: GROUP.leg, mask: 0, material: materials.legs[index] });
        const upper = addBody({ name: 'leg-rod-' + (index + 1), type: 'cylinder', radius: UPPER.radius, height: UPPER.length,
            position: add(to, along, -UPPER.length / 2), shapeRotation: shapeRotation, mass: UPPER.mass,
            damping: [0.02, 0.05], friction: 0.6, group: GROUP.leg, mask: 0, material: materials.rod });
        robot.bodies.push(lower, upper);
        // The ends of the leg and its axis, in the frames of the tube and the
        // rod (frame of the Babylon.js sample).
        const foot = vector(-along.x * LOWER.length / 2, -along.y * LOWER.length / 2, -along.z * LOWER.length / 2);
        const head = vector(along.x * UPPER.length / 2, along.y * UPPER.length / 2, along.z * UPPER.length / 2);
        // On the base: a joint that tilts in two directions and does not let
        // the leg turn about its own axis (X of the joint is the axis of the leg).
        const lock = RAPIER.JointAxesMask.LinX | RAPIER.JointAxesMask.LinY | RAPIER.JointAxesMask.LinZ |
            RAPIER.JointAxesMask.AngX;
        const universal = world.createImpulseJoint(RAPIER.JointData.generic(
            mirrorPoint(localPoint(base.body, from)), mirrorPoint(foot), alongNative, lock), base.body, lower.body, true);
        universal.setContactsEnabled(false);
        // In the leg: the rod slides in the tube, driven by the motor. The
        // position of this joint is the length of the leg.
        const sliderData = RAPIER.JointData.prismatic(mirrorPoint(foot), mirrorPoint(head), alongNative);
        sliderData.limitsEnabled = true;
        sliderData.limits = [geometry.minLength, geometry.maxLength];
        const slider = world.createImpulseJoint(sliderData, lower.body, upper.body, true);
        slider.setContactsEnabled(false);
        slider.setLimits(geometry.minLength, geometry.maxLength);
        slider.configureMotorModel(RAPIER.MotorModel.ForceBased);
        slider.configureMotorVelocity(0, SOLVER.motorDamping);
        slider.setMotorMaxForce(StewartMotion.LEG.force);
        // On the plate: a ball joint.
        const socket = world.createImpulseJoint(RAPIER.JointData.spherical(
            mirrorPoint(head), mirrorPoint(localPoint(plate.body, to))), upper.body, plate.body, true);
        socket.setContactsEnabled(false);
        robot.joints.push(universal, slider, socket);
        return { index: index, lower: lower, upper: upper, slider: slider, foot: foot, head: head, axis: along,
            command: start.lengths[index], feedRate: 0 };
    });
    robot.legs = legs;
    // The ball: its meshes are made once and shown while a ball is on the plate.
    const BALL = StewartMotion.BALL;
    robot.ballMeshes = [keep(createLunes(BALL.radius, [1, 3], materials.ballRed)),
        keep(createLunes(BALL.radius, [0, 2], materials.ballWhite))];
    robot.ballOverlay = keep(createMesh(app.engine, { type: 'sphere', radius: BALL.radius, material: materials.shape }));
    robot.ballMeshes.concat([robot.ballOverlay]).forEach(function (entity) { setVisible(entity, false); });
    plateMass(0);
}

function freshStats() {
    return { loops: 0, failures: 0, stages: {}, poses: [], largestDistance: 0, largestAngle: 0,
        forward: null, largestForward: { distance: 0, angle: 0, iterations: 0 }, ball: {}, load: {} };
}

function createWorld() {
    world = new RAPIER.World(vector(0, -GRAVITY, 0));
    world.timestep = TIME_STEP;
    world.integrationParameters.numSolverIterations = SOLVER.iterations;
    world.integrationParameters.numInternalPgsIterations = SOLVER.pgsIterations;
    if (SOLVER.contactFrequency) {
        world.integrationParameters.contact_natural_frequency = SOLVER.contactFrequency;
    }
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
    task = new StewartTask({ move: startMove, pattern: startPattern, ball: setBall, balance: startBalance, push: pushBall,
        load: function (step) { setLoad(step.mass); }, mark: mark, failed: programFailed });
    stats = freshStats();
    refreshEntities(app, robot.visualEntities);
}

// Length of a leg as its bodies have it (m).
function measureLeg(leg) {
    const head = worldPoint(leg.upper.body, leg.head);
    const foot = worldPoint(leg.lower.body, leg.foot);
    const axis = rotateVector(leg.axis, bodyRotation(leg.lower.body));
    return (head.x - foot.x) * axis.x + (head.y - foot.y) * axis.y + (head.z - foot.z) * axis.z;
}

function measuredLengths() {
    return robot.legs.map(measureLeg);
}

// The pose of the plate as its body has it.
function physicalPose() {
    const position = bodyPosition(robot.plate.body);
    const rotation = bodyRotation(robot.plate.body);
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
// their common centre. Rapier takes them from the collider of the plate, and
// its moments of inertia for the whole mass.
function plateMass(mass) {
    const PLATE = StewartMotion.PLATE;
    const total = PLATE.mass + mass;
    const center = mass * PLATE.loadHeight / total;
    const radius = PLATE.radius * PLATE.radius;
    const loadRadius = LOAD.radius * LOAD.radius;
    const side = (PLATE.mass * ((3 * radius + PLATE.thickness * PLATE.thickness) / 12 + center * center) +
        mass * ((3 * loadRadius + LOAD.height * LOAD.height) / 12 + Math.pow(PLATE.loadHeight - center, 2))) / total;
    const turn = (PLATE.mass * radius / 2 + mass * loadRadius / 2) / total;
    robot.plate.collider.setMassProperties(total, vector(0, center, 0),
        vector(side * total, turn * total, side * total), IDENTITY);
}

// Puts a load of `mass` kg on the plate, or takes it away with 0.
function setLoad(mass) {
    loadMass = mass;
    setVisible(robot.load, mass > 0);
    plateMass(mass);
    document.getElementById('load').value = mass;
    document.getElementById('load-value').textContent = mass.toFixed(0) + ' kg';
}

function removeBall() {
    if (ball) {
        world.removeRigidBody(ball.body);
        ball = null;
        robot.ballMeshes.concat([robot.ballOverlay]).forEach(function (entity) { setVisible(entity, false); });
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
    const position = mirrorPoint(worldPoint(robot.plate.body,
        vector(step.drop[0], StewartMotion.PLATE.thickness / 2 + BALL.radius + 0.002, step.drop[1])));
    const body = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(position.x, position.y, position.z)
        .setLinearDamping(0).setAngularDamping(0.02).setCanSleep(false));
    const collider = world.createCollider(RAPIER.ColliderDesc.ball(BALL.radius)
        .setDensity(BALL.mass / (4 * Math.PI * Math.pow(BALL.radius, 3) / 3)).setFriction(0.6).setRestitution(0)
        .setCollisionGroups(packGroups(GROUP.ball, GROUP.world | GROUP.plate)), body);
    robot.ballMeshes.forEach(function (entity) { setVisible(entity, true); });
    setVisible(robot.ballOverlay, shapesVisible);
    ball = { body: body, collider: collider, position: [step.drop[0], step.drop[1]], velocity: [0, 0],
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
    ball.body.applyImpulse(mirrorPoint(vector(step.impulse[0], 0, step.impulse[1])), true);
    stats.ball.pushedAt = ball.seconds;
    stats.ball.pushExcursion = 0;
}

// Where the ball is on the plate, as a camera over the plate would see it.
function senseBall(dt) {
    const local = localPoint(robot.plate.body, bodyPosition(ball.body));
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
    const position = bodyPosition(robot.plate.body);
    plateSpeed = lastPlatePosition ? distanceBetween(position, lastPlatePosition) / dt : 0;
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
        leg.slider.configureMotorVelocity(velocity, SOLVER.motorDamping);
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

// One physics tick: the controller, then Rapier.
function stepPhysics(dt) {
    control(dt);
    world.step();
    physicsTicks++;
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

// Velocity (m/s) and spin (rad/s) of the ball in the frame of the Babylon.js sample.
function ballVelocity() {
    return mirrorPoint(ball.body.linvel());
}

function ballAngularVelocity() {
    return mirrorAxis(ball.body.angvel());
}

// Sets the velocity and the spin of the ball, given in that frame.
function setBallVelocity(velocity, spin) {
    ball.body.setLinvel(mirrorPoint(velocity), true);
    ball.body.setAngvel(mirrorAxis(spin), true);
}

function length(v) {
    return Math.hypot(v.x, v.y, v.z);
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
    text('ball-rolling', ball ? (length(ballVelocity()) / MM).toFixed(0) + ' / ' +
        (length(ballAngularVelocity()) * StewartMotion.BALL.radius / MM).toFixed(0) + ' mm/s' : '–');
    text('ball-push', stats.ball.recoverSeconds !== undefined
        ? (stats.ball.pushExcursion / MM).toFixed(0) + ' mm away, back after ' + stats.ball.recoverSeconds.toFixed(1) + ' s' : '–');
    text('ball-circle', stats.ball.circled ? 'within ' + (stats.ball.largestOnCircle / MM).toFixed(0) + ' mm of its target' : '–');
    text('counts', stats.loops + ' / ' + stats.failures);
    text('time', (physicsTicks * TIME_STEP).toFixed(2) + ' s' + (paused ? ' (paused)' : ''));
    syncButtons();
}

// Copies the poses of the bodies to their meshes and physics shapes.
function syncVisuals() {
    if (!robot) {
        return;
    }
    for (const record of robot.bodies.concat([robot.floor])) {
        const position = record.body.translation();
        const rotation = quaternionMultiply(record.body.rotation(), record.offset);
        if (record.mesh) {
            setPose(record.mesh, position, rotation);
        }
        setPose(record.overlay, position, rotation);
    }
    const platePosition = robot.plate.body.translation();
    const plateRotation = robot.plate.body.rotation();
    if (ball) {
        robot.target.local.x = ball.target[0];
        robot.target.local.z = -ball.target[1];
    }
    setVisible(robot.target.entity, !!ball);
    for (const entry of robot.attached) {
        setPose(entry.entity, add(platePosition, rotateVector(entry.local, plateRotation)), plateRotation);
    }
    if (ball) {
        const position = ball.body.translation();
        const rotation = ball.body.rotation();
        for (const entity of robot.ballMeshes.concat([robot.ballOverlay])) {
            setPose(entity, position, rotation);
        }
    }
}

function draw() {
    syncVisuals();
    updateReadouts();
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
    if (paused) {
        loop.stop();
    } else {
        loop.start();
    }
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

// Advances the simulation by one physics tick while paused.
function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    stepPhysics(TIME_STEP);
    draw();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const entity of robot.overlays) {
        setVisible(entity, visible);
    }
    setVisible(robot.ballOverlay, visible && !!ball);
}

function resetSimulation() {
    removeBall();
    app.renderPass.clearEntities();
    disposeEntities(app.engine, robot ? robot.visualEntities : []);
    world?.free();
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    programName = '';
    message = '';
    loop.reset();
    loop.start();
    createWorld();
    syncControls();
    stage.resetCamera();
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

// The bodies that are drawn, with their meshes: the robot and the ball.
function drawnBodies() {
    return robot.bodies.map(function (record) {
        return { name: record.name, body: record.body, collider: record.collider, mesh: record.mesh, overlay: record.overlay };
    }).concat(ball ? [{ name: 'ball', body: ball.body, collider: ball.collider, mesh: robot.ballMeshes[1],
        overlay: robot.ballOverlay }] : []);
}

function visibleOverlays() {
    return robot.overlays.concat([robot.ballOverlay]).filter(function (entity) {
        return entity.getSceneGraph().isVisible;
    }).length;
}

// The state and functions that tests/rhodonite-rapier/stewart_platform.js
// uses. Points, poses and velocities are in the frame of the Babylon.js sample.
window.sample = {
    TIME_STEP: TIME_STEP,
    GRAVITY: GRAVITY,
    DEG: DEG,
    UPPER: UPPER,
    REST: REST,
    STOP_SECONDS: STOP_SECONDS,
    LEG_SPEED: LEG_SPEED,
    SOLVER: SOLVER,
    RHODONITE_VERSION: RHODONITE_VERSION,
    RAPIER_VERSION: RAPIER_VERSION,
    RAPIER: RAPIER,
    Rn: Rn,
    get app() { return app; },
    get renderer() { return app.renderer; },
    get world() { return world; },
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
    get loopRunning() { return loop.running; },
    get autoDemo() { return autoDemo; },
    get demoStage() { return demoStage; },
    get shapesVisible() { return shapesVisible; },
    step: function () { stepPhysics(TIME_STEP); },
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
    syncVisuals: syncVisuals,
    worldPoint: worldPoint,
    toScene: toScene,
    ballPosition: function () { return bodyPosition(ball.body); },
    ballVelocity: ballVelocity,
    ballAngularVelocity: ballAngularVelocity,
    setBallVelocity: setBallVelocity,
    plateBodyMass: function () { return robot.plate.body.mass(); },
    drawnBodies: drawnBodies,
    visibleOverlays: visibleOverlays,
    stopLoop: function () { manualMode = true; },
    startLoop: function () { manualMode = false; lastFrameTime = 0; },
    advanceFrame: function (milliseconds) { loop.advance(milliseconds / 1000); draw(); },
    draw: draw,
    counts: function () {
        return [world.bodies.len(), world.colliders.len(), world.impulseJoints.len(), robot.visualEntities.length,
            app.renderPass.entities.length, visibleOverlays()];
    }
};

async function init() {
    await loadRapier();
    const renderer = new URLSearchParams(location.search).get('renderer') || 'auto';
    app = await createApp(canvas, renderer);
    // The camera looks down on the plate, so that the ball is in view.
    stage = createStage(app, canvas, { alpha: -Math.PI / 2 - 0.6, beta: 0.95, radius: 2.5, target: [0, 0.38, 0],
        nearest: 1.2, farthest: 10 });
    stage.camera.getCamera().zNear = 0.03;
    createMaterials();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    createWorld();
    setupControls();
    app.engine.startRenderLoop(function (time) {
        if (failed) {
            return;
        }
        try {
            if (!lastFrameTime) {
                lastFrameTime = time;
            }
            const delta = Math.min((time - lastFrameTime) / 1000, 0.1);
            lastFrameTime = time;
            if (!manualMode) {
                loop.advance(delta);
            }
            draw();
            render(app);
        } catch (error) {
            reportError(error);
        }
    });
    document.getElementById('status').textContent = app.renderer + ' | Rhodonite ' + RHODONITE_VERSION +
        ' | Rapier ' + RAPIER_VERSION + ' | Physics: 240 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
