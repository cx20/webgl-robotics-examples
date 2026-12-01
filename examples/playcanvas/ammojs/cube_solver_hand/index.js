import * as pc from 'playcanvas';
import {
    AMMO_URLS, PLAYCANVAS_VERSION, FixedStepLoop, alignFromY, configurePhysics, createApp,
    createBoxBody, createHinge, createShapeOverlay, destroyEntity, destroyMaterial, loadAmmo,
    material, parseHex
} from '../ammo-common.js?v=20261201w';
import { CubeSolver } from './cube_solver.js?v=20261202a';
import { HandKinematics } from './hand_kinematics.js?v=20261202a';
import { CubeTask } from './cube_task.js?v=20261202a';

const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const GRAVITY = 9.81;
// The Bullet constraint solver: its iterations for one step, and how far two
// bodies in contact may overlap (m). Without that slop Bullet moves a resting
// body up until it does not touch and then lets it fall: the cube hopped by
// 0.08 mm on the palm ten times a second, and a pad lost its hold as often.
const SOLVER = { iterations: 100, slop: 0.00005 };
// The bits of the mode of the solver (btSolverMode). By default Bullet gives
// a contact friction along one line: that of the slip of the two bodies
// before the step. Two pads that hold the cube have almost no slip, the line
// follows the noise of the solver, and the cube slid down at about 4 cm/s
// under any force of the pads. With SOLVER_USE_2_FRICTION_DIRECTIONS a
// contact has friction along two lines of its plane.
const SOLVER_USE_WARMSTARTING = 4;
const SOLVER_USE_2_FRICTION_DIRECTIONS = 16;
const SOLVER_SIMD = 256;

// The puzzle: 3 x 3 x 3 pieces of 60 mm. Its faces have colours of their own,
// in the order U, R, F, D, L, B of cube_solver.js.
const CUBE = { piece: 0.06, mass: 0.30, friction: 0.6 };
const CUBE_SIZE = 3 * CUBE.piece;
const FACE_COLORS = ['#eef2f6', '#d14f7f', '#20a69a', '#3b4a5f', '#e89538', '#7356c5'];
const FACE_NAMES = ['Light', 'Pink', 'Teal', 'Slate', 'Amber', 'Violet'];
const PIECE_COLOR = '#1c2530';
// The mechanism of the puzzle. A layer turns on a hinge against a dry friction
// torque (N m). A detent pulls it into line at every quarter turn: its torque
// is `detent` * sin(4 * angle). A layer that is in line within `lock` (deg)
// locks, and the cube is one rigid body again.
const MECHANISM = { friction: 0.02, detent: 0.05, lock: 4 };
// Bullet multiplies the frictions of the two bodies of a contact. The cube has
// its friction of 0.6 and everything that it can touch has 1, so every contact
// of the cube has 0.6: the smaller of the two, as in the Babylon.js sample.
const SURFACE_FRICTION = 1.0;

// The hand stands on a base, with its palm up. The palm is a turntable with a
// shallow cup that holds the bottom layer of the cube.
const BASE = { size: 0.62, height: 0.14 };
const PALM = { radius: 0.15, height: 0.04, mass: 0.6, torque: 3, speed: 4, gain: 20 };
const PALM_TOP = BASE.height + PALM.height;
// The cup: four walls around the bottom layer. A wall is upright for
// `straight`, with `clearance` to the cube, and leans back above that by
// `leadIn`, which guides the cube when it comes down.
const CUP = { clearance: 0.0015, wall: 0.012, height: 0.034, length: 0.10, straight: 0.012, leadIn: 0.006 };
// A finger: see hand_kinematics.js. `tip` is the length of the fingertip
// from its wrist point.
const FINGER = { baseRadius: 0.25, baseHeight: BASE.height + 0.01, proximal: 0.15, middle: 0.13, tip: 0.06 };
// Its three hinges: limits (deg) and largest torque (N m).
const FINGER_JOINTS = [
    { name: 'J1', min: 10, max: 170, torque: 25 },
    { name: 'J2', min: 5, max: 175, torque: 15 },
    { name: 'J3', min: -90, max: 90, torque: 6 }
];
// Joint servo: velocity command = command rate + gain * angle error, executed
// by the torque-limited Bullet hinge motor (rad/s).
const JOINT_GAIN = 14;
const JOINT_MAX_SPEED = 5;
// The four fingers stand around the palm, named after the side of the hand.
const FINGER_SIDES = [
    { name: 'X+', azimuth: 0, color: '#387ace' },
    { name: 'Z+', azimuth: 90, color: '#e89538' },
    { name: 'X-', azimuth: 180, color: '#387ace' },
    { name: 'Z-', azimuth: 270, color: '#e89538' }
];
// The pad of a fingertip: a disk that slides out of the fingertip by up to
// `travel` and turns about the same line. `standoff` is from the end of the
// fingertip to the middle of the pad when it is back.
const PAD = { radius: 0.045, thickness: 0.014, travel: 0.03, standoff: 0.012, mass: 0.05, friction: 1.0,
    speed: 0.08, rollTorque: 1.5, rollGain: 14, rollSpeed: 4 };
// The slider of this build of Bullet has a motor for its slide and none for
// the turn about its line. A carrier therefore slides out of the fingertip,
// and the pad turns on the carrier: a plate behind the pad, on a rod.
const CARRIER = { radius: 0.03, thickness: 0.004, mass: 0.02, rod: 0.008 };
// From the wrist point of a fingertip to the face of its pad, pad back.
const PAD_REACH = FINGER.tip + PAD.standoff + PAD.thickness / 2;
// Force of a pad (N) while it holds the cube, and while it goes back.
const GRIP_FORCE = 12;
const OPEN_FORCE = 10;
// Virtual spring-damper that keeps a squeezed cube in the middle between two
// opposite pads, like the synchronising mechanism of a real gripper.
const CENTER_STIFFNESS = 3000;
const CENTER_DAMPING = 40;
const CONTACT_HOLD_TICKS = 4;

// Wrist points of a fingertip (m): distance from the axis of the hand and
// height. At `grip` the pad reaches the cube in the middle of its travel.
const REACH = {
    grip: CUBE_SIZE / 2 + PAD_REACH + PAD.travel / 2,
    open: CUBE_SIZE / 2 + PAD_REACH + PAD.travel / 2 + 0.06,
    // The middle of the upper two layers, and the middle of a face.
    hold: PALM_TOP + 2 * CUBE.piece,
    pinch: PALM_TOP + 1.5 * CUBE.piece,
    // High enough for the cube to roll over the walls of the cup.
    lift: PALM_TOP + 1.5 * CUBE.piece + 0.09
};
// Seconds of the motions.
const SECONDS = { finger: 0.35, lift: 0.5, lower: 0.7, quarter: 0.7, half: 1.1 };
// A finger has arrived within this distance (m) of its command.
const READY_POSITION = 0.003;
// The cube rests in the cup inside these limits (m, m/s, deg).
const SEATED = { offset: 0.006, height: 0.004, speed: 0.03, tilt: 3 };
// Collision groups.
const GROUP = { world: 1, palm: 2, cube: 4, pad: 8, finger: 16 };
const SCENARIOS = [
    { key: 'normal', name: 'Normal', gripForce: GRIP_FORCE },
    // Two pads of 0.6 N carry 2 x 0.6 x 0.6 N = 0.7 N by friction: less than
    // the weight of the cube, 2.9 N.
    { key: 'weak-grip', name: 'Weak grip (0.6 N)', gripForce: 0.6 }
];
const SCRAMBLES = [
    { key: 'random', name: 'Any state (about 20 moves)', moves: 0 },
    { key: '8', name: '8 random moves', moves: 8 },
    { key: '4', name: '4 random moves', moves: 4 },
    { key: '0', name: 'Solved', moves: -1 }
];
const DEFAULTS = { scramble: 'random', scenario: 'normal' };
// Auto Demo shows the solved cube, or a failure, for this long.
const DEMO_HOLD_SECONDS = 3;
// The view: the place of the camera around its target (deg, m).
const VIEW = { target: [0, 0.24, 0], yaw: -0.6 / DEG, elevation: 90 - 1.2 / DEG, distance: 1.6 };
const AXIS = Object.freeze({ X: new pc.Vec3(1, 0, 0), Y: new pc.Vec3(0, 1, 0), Z: new pc.Vec3(0, 0, 1) });
// A disk, the palm or a pad, is a prism of this many sides, as the hulls of
// the Babylon.js sample. Bullet finds the contact of two boxes at up to four
// points at once. It finds that of a box and a cylinder at one point in a
// step, at times with a normal that is not that of the two faces: the cube
// did not come to rest on a cylinder, and it drifted between cylinders. A
// disk is therefore made of boxes.
const DISK_SIDES = 16;

const canvas = document.getElementById('c');
const materials = {};
// The meshes that are made once: those of the pieces, and that of a disk.
const meshes = {};
let app;
let device;
let camera;
let orbit;
let floorShape;
let worldRoot;
let loop;
let physicsUsed = false;
// The page does not step the physics by itself: after an error, and while a
// test steps it.
let manualMode = false;
let resizeObserver;
let hand;
let cube;
let task;
let rotations;
let scenario = DEFAULTS.scenario;
let scrambleKey = DEFAULTS.scramble;
let randomSeed = 20261202;
// The moves that are left, the actions of the move in progress, and whether
// the next move starts by itself.
let plan = [];
let actions = [];
let currentMove = null;
let expected = null;
let solving = false;
let stats;
let physicsTicks = 0;
let autoDemo = false;
let paused = false;
let shapesVisible = true;
let demoWait = 0;
let message = '';
let gripForce = GRIP_FORCE;
let netCells = null;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    // The physics stops.
    manualMode = true;
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

function add(a, b) {
    return new pc.Vec3().add2(a, b);
}

function subtract(a, b) {
    return new pc.Vec3().sub2(a, b);
}

function scaled(vector, factor) {
    return vector.clone().mulScalar(factor);
}

function rotate(vector, quaternion) {
    return quaternion.transformVector(vector, new pc.Vec3());
}

// The rotation by an angle (rad) about a unit axis.
function axisAngle(axis, angle) {
    return new pc.Quat().setFromAxisAngle(axis, angle / DEG);
}

// The product of two rotations: it turns a vector by b, then by a.
function multiply(a, b) {
    return new pc.Quat().mul2(a, b);
}

function inverse(quaternion) {
    return quaternion.clone().invert();
}

function localPoint(entity, worldPoint) {
    return rotate(subtract(worldPoint, entity.getPosition()), inverse(entity.getRotation()));
}

function smootherstep(value) {
    const x = clamp(value, 0, 1);
    return x * x * x * (x * (6 * x - 15) + 10);
}

// The angle (rad) of the rotation `relative` about the unit `axis`.
function twist(relative, axis) {
    const projection = relative.x * axis.x + relative.y * axis.y + relative.z * axis.z;
    const angle = 2 * Math.atan2(projection, relative.w);
    return Math.atan2(Math.sin(angle), Math.cos(angle));
}

// The angle (deg) between two attitudes.
function angleBetween(a, b) {
    return 2 * Math.acos(Math.min(1, Math.abs(a.dot(b)))) / DEG;
}

// --- The two frames
//
// cube_solver.js describes the puzzle in the left-handed frame of the
// Babylon.js sample: X to the right, Y up and Z away from the viewer, so the
// face F (-Z) is toward the viewer. PlayCanvas is right-handed: with X to the
// right and Y up, its Z points at the viewer. The scene is therefore the
// mirror image in Z of those numbers, which is the same picture: F is toward
// the viewer and turns clockwise as the viewer sees it. vector() and
// matrixOf() are the two places that mirror; the rest of the sample compares
// their numbers and never says which way round a rotation goes.

// The direction or place in the scene of three numbers of cube_solver.js.
function vector(list) {
    return new pc.Vec3(list[0], list[1], -list[2]);
}

// --- The 24 attitudes of a cube
//
// cube_solver.js writes a rotation as a matrix of whole numbers, and
// PlayCanvas as a quaternion. This list pairs them.

// The matrix of a quaternion in the frame of cube_solver.js, row-major: the
// quaternion turns the axes of the scene, and the mirror in Z on both sides
// takes the result to that frame. Column k is the image of axis k.
function matrixOf(quaternion) {
    const x = rotate(AXIS.X, quaternion);
    const y = rotate(AXIS.Y, quaternion);
    const z = rotate(AXIS.Z, quaternion);
    return [x.x, y.x, -z.x, x.y, y.y, -z.y, -x.z, -y.z, z.z].map(Math.round);
}

function applyMatrix(matrix, list) {
    return [
        matrix[0] * list[0] + matrix[1] * list[1] + matrix[2] * list[2],
        matrix[3] * list[0] + matrix[4] * list[1] + matrix[5] * list[2],
        matrix[6] * list[0] + matrix[7] * list[1] + matrix[8] * list[2]
    ];
}

function multiplyMatrix(a, b) {
    const result = [];
    for (let row = 0; row < 3; row++) {
        for (let column = 0; column < 3; column++) {
            result.push(a[3 * row] * b[column] + a[3 * row + 1] * b[3 + column] + a[3 * row + 2] * b[6 + column]);
        }
    }
    return result;
}

function createRotations() {
    const quarter = [AXIS.X, AXIS.Y, AXIS.Z].map(function (axis) {
        return axisAngle(axis, Math.PI / 2);
    });
    const list = [new pc.Quat()];
    const byMatrix = {};
    byMatrix[matrixOf(list[0]).join()] = list[0];
    for (let i = 0; i < list.length; i++) {
        for (const turn of quarter) {
            const next = multiply(turn, list[i]).normalize();
            const key = matrixOf(next).join();
            if (!byMatrix[key]) {
                byMatrix[key] = next;
                list.push(next);
            }
        }
    }
    if (list.length !== 24) {
        throw new Error('The cube does not have 24 attitudes.');
    }
    return {
        list: list,
        // The quaternion of a matrix of whole numbers.
        quaternion: function (matrix) {
            return byMatrix[matrix.join()];
        },
        // The attitude of the 24 that is nearest to a quaternion.
        snap: function (quaternion) {
            let best = list[0];
            for (const entry of list) {
                if (Math.abs(entry.dot(quaternion)) > Math.abs(best.dot(quaternion))) {
                    best = entry;
                }
            }
            return { quaternion: best, matrix: matrixOf(best), error: angleBetween(best, quaternion) };
        },
        // The angle (rad) about `axis` of the rotation with this matrix, in
        // the sense of pc.Quat.setFromAxisAngle: one of 0, +-90, 180 deg.
        angle: function (matrix, axis) {
            for (const angle of [0, Math.PI / 2, -Math.PI / 2, Math.PI]) {
                if (matrixOf(axisAngle(axis, angle)).join() === matrix.join()) {
                    return angle;
                }
            }
            return null;
        }
    };
}

// --- Bodies and joints

function boxInertia(x, y, z) {
    return [(y * y + z * z) / 12, (x * x + z * z) / 12, (x * x + y * y) / 12];
}

// Gives a body its moments of inertia about its own axes: `inertia` for a
// mass of 1. Bullet would take those of a body of several shapes from a box
// around them. The body never sleeps: PlayCanvas moves an entity only while
// its body is awake.
function setMassProperties(entity, mass, inertia) {
    const body = entity.rigidbody.body;
    const moments = new Ammo.btVector3(mass * inertia[0], mass * inertia[1], mass * inertia[2]);
    body.setMassProps(mass, moments);
    body.updateInertiaTensor();
    Ammo.destroy(moments);
    body.setActivationState(4);
}

// The mesh of a disk of the diameter 1 and the height 1 along Y: a prism of
// DISK_SIDES sides. It is made once and kept.
function diskMesh() {
    if (!meshes.disk) {
        meshes.disk = pc.Mesh.fromGeometry(device, new pc.CylinderGeometry({
            radius: 0.5, height: 1, heightSegments: 1, capSegments: DISK_SIDES
        }));
        // A mesh is destroyed with the last entity that shows it; this count
        // keeps it for the next world.
        meshes.disk.incRefCount();
    }
    return meshes.disk;
}

// A mesh on a body, for the eye only: a 'box', a 'cylinder' or a 'disk' of a
// size, the last two along Y.
function decorate(parent, name, type, look, position, size) {
    const entity = new pc.Entity(name);
    entity.addComponent('render', type === 'disk'
        ? { meshInstances: [new pc.MeshInstance(diskMesh(), look)] }
        : { type: type, material: look });
    entity.setLocalPosition(position);
    entity.setLocalScale(size);
    parent.addChild(entity);
    return entity;
}

// The white wireframe of a collision shape, on the entity that has the shape.
function addWireframe(body, entity, type, size) {
    const shape = createShapeOverlay(app, entity, {
        name: entity.name + '-shape', type: type, scale: size, material: materials.shape
    });
    shape.enabled = shapesVisible;
    body.shapes.push(shape);
    return shape;
}

// A body in the making: an entity at a place. Its collision shapes are added
// with addBox() and addDisk(), and finishBody() makes the rigid body. The
// entity keeps the scale 1, so what stands on it keeps its own size: meshes,
// wireframes, and the knuckle, mark or pieces that are added later.
function startBody(name, position, rotation) {
    const entity = new pc.Entity(name);
    entity.setPosition(position);
    entity.setRotation(rotation);
    entity.shapes = [];
    worldRoot.addChild(entity);
    return entity;
}

// Adds a box as a collision shape, at a place in the body.
function addBox(body, name, size, position, rotation) {
    const entity = new pc.Entity(name);
    entity.setLocalPosition(position);
    entity.setLocalRotation(rotation);
    entity.addComponent('collision', { type: 'box', halfExtents: scaled(size, 0.5) });
    body.addChild(entity);
    addWireframe(body, entity, 'box', size);
}

// Adds a disk as collision shapes: half as many boxes as the prism has
// sides, each from one side to the opposite one. `turn` takes the Y axis to
// the axis of the disk in the body.
function addDisk(body, name, radius, thickness, turn) {
    const size = new pc.Vec3(2 * radius * Math.cos(Math.PI / DISK_SIDES), thickness,
        2 * radius * Math.sin(Math.PI / DISK_SIDES));
    for (let k = 0; k < DISK_SIDES / 2; k++) {
        addBox(body, name + '-' + k, size, pc.Vec3.ZERO,
            multiply(turn, axisAngle(AXIS.Y, (k + 0.5) * 2 * Math.PI / DISK_SIDES)));
    }
}

// Makes the rigid body of the shapes that were added. `inertia` holds the
// moments of inertia about the axes of the body for a mass of 1.
function finishBody(body, options) {
    body.addComponent('collision', { type: 'compound' });
    body.addComponent('rigidbody', {
        type: 'dynamic', mass: options.mass, friction: options.friction, restitution: 0,
        linearDamping: options.linearDamping, angularDamping: options.angularDamping,
        group: options.group, mask: options.mask
    });
    setMassProperties(body, options.mass, options.inertia);
    return body;
}

// A rigid body with one collision shape and a mesh of its size: a box of
// `size`, or a cylinder of `radius` and `height` along its X axis.
function createBody(options) {
    const round = options.radius !== undefined;
    const entity = startBody(options.name, options.position, options.rotation);
    const size = round
        ? new pc.Vec3(2 * options.radius, options.height, 2 * options.radius)
        : new pc.Vec3(options.size[0], options.size[1], options.size[2]);
    entity.addComponent('collision', round
        ? { type: 'cylinder', radius: options.radius, height: options.height, axis: 0 }
        : { type: 'box', halfExtents: scaled(size, 0.5) });
    entity.addComponent('rigidbody', {
        type: options.mass > 0 ? 'dynamic' : 'static', mass: options.mass,
        friction: options.friction, restitution: 0, linearDamping: 0.05, angularDamping: 0.15,
        group: options.group, mask: options.mask
    });
    // A cylinder mesh of PlayCanvas stands along Y.
    const turn = round ? axisAngle(AXIS.Z, -Math.PI / 2) : new pc.Quat();
    if (options.material) {
        decorate(entity, options.name + '-mesh', round ? 'cylinder' : 'box', options.material, pc.Vec3.ZERO, size)
            .setLocalRotation(turn);
    }
    addWireframe(entity, entity, round ? 'cylinder' : 'box', size).setLocalRotation(turn);
    if (options.mass > 0) {
        setMassProperties(entity, options.mass, options.inertia);
    }
    return entity;
}

// The rotation that takes the X axis to a direction.
function alignX(direction) {
    return new pc.Quat().setFromDirections(AXIS.X, direction.clone().normalize());
}

// A hinge without limits, or a slider. PlayCanvas takes the X axis of the
// entity of a joint as the axis of the hinge or the line of the slider. A
// hinge turns entityA against entityB about that axis; a slider moves entityB
// against entityA along it.
function createJoint(type, options) {
    const entity = new pc.Entity(options.name);
    entity.setPosition(options.position);
    entity.setRotation(options.rotation);
    worldRoot.addChild(entity);
    entity.addComponent('joint', {
        type: type,
        entityA: options.entityA,
        entityB: options.entityB,
        enableCollision: false,
        enableLimits: options.limits !== undefined,
        limits: options.limits || new pc.Vec2(0, 0),
        motorSpeed: 0,
        maxMotorForce: options.maxMotorForce
    });
    return entity;
}

// The motor of a hinge: a speed (rad/s) and the largest torque (N m).
// PlayCanvas takes the speed in deg/s, and it turns the torque into the
// largest impulse of a step.
function driveHinge(entity, speed, torque) {
    entity.joint.motorSpeed = speed / DEG;
    entity.joint.maxMotorForce = torque;
}

// The motor of a slider: a speed (m/s) and the largest force (N). PlayCanvas
// hands the limit to Bullet as it is, and this build of Bullet multiplies it
// by the step rate where it should divide by it: a limit of F pushes with
// F / step^2. The test measures the force of a pad on the cube.
function driveSlider(entity, speed, force) {
    entity.joint.motorSpeed = speed;
    entity.joint.maxMotorForce = force * TIME_STEP * TIME_STEP;
}

// The settings of the Bullet solver. This build of Ammo binds the number of
// iterations, and neither the slop nor the mode of the solver. Those two are
// written into the memory of the settings: btContactSolverInfoData of Bullet
// is a row of words of 4 bytes, of which word 5 holds the iterations, word 14
// the slop, word 15 the warm starting factor of 0.85 and word 16 the mode.
// The checks make sure of that layout before anything is written.
function configureSolver() {
    const info = app.systems.rigidbody.dynamicsWorld.getSolverInfo();
    const words = Ammo.getPointer(info) >> 2;
    info.set_m_numIterations(SOLVER.iterations + 1);
    const follows = Ammo.HEAP32[words + 5] === SOLVER.iterations + 1;
    info.set_m_numIterations(SOLVER.iterations);
    const mode = Ammo.HEAP32[words + 16];
    if (!follows || Ammo.HEAP32[words + 5] !== SOLVER.iterations ||
        Ammo.HEAPF32[words + 14] !== 0 || Math.abs(Ammo.HEAPF32[words + 15] - 0.85) > 1e-6 ||
        mode !== (SOLVER_USE_WARMSTARTING | SOLVER_SIMD)) {
        throw new Error('The solver settings of this build of Ammo are not where the sample expects them.');
    }
    Ammo.HEAPF32[words + 14] = SOLVER.slop;
    Ammo.HEAP32[words + 16] = mode | SOLVER_USE_2_FRICTION_DIRECTIONS;
    // Two bodies that overlap by more are moved apart, without a speed. By
    // default Bullet does that only for overlaps of more than 4 cm and
    // pushes smaller ones apart with a speed, against the friction of the
    // contact. The bottom layer then jammed between the four walls of the
    // cup, with forces of hundreds of newtons, when it had turned a little
    // too far.
    info.set_m_splitImpulse(true);
    info.set_m_splitImpulsePenetrationThreshold(0);
}

// --- The cube

// The face whose side of a piece points along `direction` of the cube, or -1
// for an inner side.
function stickerFace(piece, direction) {
    for (let face = 0; face < 6; face++) {
        const normal = CubeSolver.NORMALS[face];
        if (piece.home[0] * normal[0] + piece.home[1] * normal[1] + piece.home[2] * normal[2] === 1 &&
            applyMatrix(piece.matrix, normal).join() === direction.join()) {
            return face;
        }
    }
    return -1;
}

// The mesh of a piece: a box with a colour on each side. A side that lies on
// a face of the solved cube has the colour of that face. The meshes are made
// once and kept for all cubes.
function pieceMesh(home) {
    const key = home.join();
    if (meshes[key]) {
        return meshes[key];
    }
    const half = CUBE.piece * 0.94 / 2;
    const dark = parseHex(PIECE_COLOR);
    const positions = [];
    const normals = [];
    const colors = [];
    const indices = [];
    CubeSolver.NORMALS.forEach(function (normal, face) {
        const outward = vector(normal);
        const right = new pc.Vec3(outward.y, outward.z, outward.x);
        const up = new pc.Vec3().cross(outward, right);
        const color = home[0] * normal[0] + home[1] * normal[1] + home[2] * normal[2] === 1
            ? parseHex(FACE_COLORS[face]) : dark;
        const first = positions.length / 3;
        for (const corner of [[-1, -1], [1, -1], [1, 1], [-1, 1]]) {
            const point = add(outward, add(scaled(right, corner[0]), scaled(up, corner[1]))).mulScalar(half);
            positions.push(point.x, point.y, point.z);
            normals.push(outward.x, outward.y, outward.z);
            colors.push(Math.round(color.r * 255), Math.round(color.g * 255), Math.round(color.b * 255), 255);
        }
        indices.push(first, first + 1, first + 2, first, first + 2, first + 3);
    });
    const mesh = new pc.Mesh(device);
    mesh.setPositions(positions);
    mesh.setNormals(normals);
    mesh.setColors32(colors);
    mesh.setIndices(indices);
    mesh.update();
    // A mesh is destroyed with the last entity that shows it; this count
    // keeps it for the next cube.
    mesh.incRefCount();
    meshes[key] = mesh;
    return mesh;
}

// A body of the cube, or of one of its two parts, without a mesh of its own.
function createCubeBody(name, size, position, rotation, mass) {
    return createBody({
        name: name, size: size, position: position, rotation: rotation, mass: mass,
        friction: CUBE.friction, group: GROUP.cube,
        mask: GROUP.world | GROUP.palm | GROUP.pad | GROUP.finger,
        inertia: boxInertia(size[0], size[1], size[2])
    });
}

// The cube as one rigid body at a place, with all pieces as its children.
function createWholeCube(position, rotation) {
    const body = createCubeBody('cube', [CUBE_SIZE, CUBE_SIZE, CUBE_SIZE], position, rotation, CUBE.mass);
    for (const piece of cube.pieces) {
        piece.entity.reparent(body);
        piece.entity.setLocalPosition(scaled(vector(piece.position), CUBE.piece));
        piece.entity.setLocalRotation(rotations.quaternion(piece.matrix));
    }
    cube.core.reparent(body);
    cube.core.setLocalPosition(0, 0, 0);
    cube.core.setLocalRotation(new pc.Quat());
    cube.whole = { body: body };
}

function createCube(moves) {
    const pieces = CubeSolver.solvedPieces();
    for (const index of moves) {
        CubeSolver.turnPieces(pieces, Math.floor(index / 3), index % 3 + 1);
    }
    for (const piece of pieces) {
        piece.entity = new pc.Entity('piece' + piece.home.join(''));
        piece.entity.addComponent('render', {
            meshInstances: [new pc.MeshInstance(pieceMesh(piece.home), materials.piece)]
        });
        worldRoot.addChild(piece.entity);
    }
    const core = new pc.Entity('cube-core');
    core.addComponent('render', { type: 'box', material: materials.core });
    core.setLocalScale(CUBE.piece * 2.8, CUBE.piece * 2.8, CUBE.piece * 2.8);
    worldRoot.addChild(core);
    cube = { pieces: pieces, core: core, whole: null, split: null };
    createWholeCube(new pc.Vec3(0, PALM_TOP + CUBE_SIZE / 2, 0), new pc.Quat());
    return cube;
}

// The pieces and the core are children of the bodies of the cube.
function disposeCube() {
    if (!cube) {
        return;
    }
    if (cube.split) {
        destroyEntity(cube.split.joint);
        destroyEntity(cube.split.layer.body);
        destroyEntity(cube.split.rest.body);
    }
    if (cube.whole) {
        destroyEntity(cube.whole.body);
    }
    cube = null;
}

// The place and attitude of the cube, whether it is one body or two.
function cubePose() {
    if (cube.whole) {
        return { position: cube.whole.body.getPosition().clone(), rotation: cube.whole.body.getRotation().clone() };
    }
    const rest = cube.split.rest.body;
    return {
        position: subtract(rest.getPosition(), rotate(cube.split.restCenter, rest.getRotation())),
        rotation: rest.getRotation().clone()
    };
}

function cubeBodies() {
    return cube.whole ? [cube.whole.body] : [cube.split.layer.body, cube.split.rest.body];
}

// The attitude of the cube as one of the 24: `matrix` takes directions of
// the cube to directions of the world, both in the frame of cube_solver.js,
// and `error` (deg) is how far off it is.
function cubeAttitude() {
    return rotations.snap(cubePose().rotation);
}

// The face of the cube that points along a direction of the world.
function faceToward(direction) {
    const attitude = cubeAttitude().matrix;
    return CubeSolver.NORMALS.findIndex(function (normal) {
        return applyMatrix(attitude, normal).join() === direction.join();
    });
}

// Unlocks the bottom layer: the cube becomes two bodies on a hinge, the layer
// in the cup and the rest above it.
function unlockBottomLayer() {
    const pose = cubePose();
    const face = faceToward([0, -1, 0]);
    const normal = vector(CubeSolver.NORMALS[face]);
    const whole = cube.whole;
    const linear = whole.body.rigidbody.linearVelocity.clone();
    const angular = whole.body.rigidbody.angularVelocity.clone();
    function part(name, thickness, center, mass) {
        const size = [0, 1, 2].map(function (axis) {
            return CubeSolver.NORMALS[face][axis] !== 0 ? thickness : CUBE_SIZE;
        });
        const body = createCubeBody(name, size, add(pose.position, rotate(center, pose.rotation)), pose.rotation, mass);
        body.rigidbody.linearVelocity = linear;
        body.rigidbody.angularVelocity = angular;
        return { body: body };
    }
    const layerCenter = scaled(normal, CUBE.piece);
    const restCenter = scaled(normal, -CUBE.piece / 2);
    const layer = part('cube-layer', CUBE.piece, layerCenter, CUBE.mass / 3);
    const rest = part('cube-rest', 2 * CUBE.piece, restCenter, CUBE.mass * 2 / 3);
    for (const piece of cube.pieces) {
        const inLayer = CubeSolver.inLayer(piece.position, face);
        piece.entity.reparent(inLayer ? layer.body : rest.body);
        piece.entity.setLocalPosition(subtract(scaled(vector(piece.position), CUBE.piece),
            inLayer ? layerCenter : restCenter));
    }
    cube.core.reparent(rest.body);
    cube.core.setLocalPosition(scaled(restCenter, -1));
    // The hinge, in the middle of the cube. A motor with the speed 0 and a
    // small largest torque is the dry friction of the layer.
    const joint = createJoint(pc.JOINTTYPE_HINGE, {
        name: 'cube-hinge', position: pose.position, rotation: multiply(pose.rotation, alignX(normal)),
        entityA: layer.body, entityB: rest.body, maxMotorForce: MECHANISM.friction
    });
    destroyEntity(whole.body);
    cube.whole = null;
    cube.split = { face: face, normal: normal, layer: layer, rest: rest, layerCenter: layerCenter,
        restCenter: restCenter, joint: joint };
}

// The rotation of the unlocked layer against the rest of the cube: the
// quarter turns of its face that are nearest (0 to 3, clockwise), and how far
// (deg) the layer is from them.
function layerTurn() {
    const split = cube.split;
    const relative = multiply(inverse(split.rest.body.getRotation()), split.layer.body.getRotation());
    const snapped = rotations.snap(relative);
    const power = CubeSolver.TURNS[split.face];
    let matrix = [1, 0, 0, 0, 1, 0, 0, 0, 1];
    let quarters = -1;
    for (let k = 0; k < 4; k++) {
        if (matrix.join() === snapped.matrix.join()) {
            quarters = k;
        }
        matrix = multiplyMatrix(power, matrix);
    }
    return { quarters: quarters, error: snapped.error, angle: twist(relative, split.normal) };
}

// Locks the layer: the pieces take their new places, exactly in line, and
// the cube is one body again. Returns the quarter turns that the layer made.
function lockLayer() {
    const split = cube.split;
    const turn = layerTurn();
    const pose = cubePose();
    const linear = split.rest.body.rigidbody.linearVelocity.clone();
    const angular = split.rest.body.rigidbody.angularVelocity.clone();
    CubeSolver.turnPieces(cube.pieces, split.face, turn.quarters);
    cube.split = null;
    createWholeCube(pose.position, pose.rotation);
    cube.whole.body.rigidbody.linearVelocity = linear;
    cube.whole.body.rigidbody.angularVelocity = angular;
    destroyEntity(split.joint);
    destroyEntity(split.layer.body);
    destroyEntity(split.rest.body);
    return turn;
}

// The detent of the unlocked layer: a torque about its hinge toward the
// nearest quarter turn, on the layer and, opposite, on the rest.
function applyDetent(dt) {
    const split = cube.split;
    const angle = layerTurn().angle;
    const offset = angle - Math.round(angle / (Math.PI / 2)) * (Math.PI / 2);
    const impulse = rotate(split.normal, split.rest.body.getRotation())
        .mulScalar(-MECHANISM.detent * Math.sin(4 * offset) * dt);
    split.layer.body.rigidbody.applyTorqueImpulse(impulse);
    split.rest.body.rigidbody.applyTorqueImpulse(scaled(impulse, -1));
}

// The state of the puzzle, read from where its pieces are.
function cubeState() {
    return CubeSolver.fromPieces(cube.pieces);
}

// --- The hand

function createHand() {
    const identity = new pc.Quat();
    const bodies = [];

    function box(name, size, position, rotation, mass, look, group, mask) {
        const body = createBody({
            name: name, size: size, position: position, rotation: rotation, mass: mass, material: look,
            friction: SURFACE_FRICTION, group: group, mask: mask, inertia: boxInertia(size[0], size[1], size[2])
        });
        bodies.push(body);
        return body;
    }

    const base = box('base', [BASE.size, BASE.height, BASE.size], new pc.Vec3(0, BASE.height / 2, 0),
        identity, 0, materials.base, GROUP.world, GROUP.cube);

    // The palm: a disk with the cup on it, one body.
    const palm = startBody('palm', new pc.Vec3(0, BASE.height + PALM.height / 2, 0), identity);
    bodies.push(palm);
    addDisk(palm, 'palm-disk', PALM.radius, PALM.height, identity);
    decorate(palm, 'palm-mesh', 'disk', materials.palm, pc.Vec3.ZERO,
        new pc.Vec3(2 * PALM.radius, PALM.height, 2 * PALM.radius));
    const inner = CUBE_SIZE / 2 + CUP.clearance;
    const top = PALM.height / 2;
    // The section of a wall: upright near the floor, leaning back above. Two
    // boxes give it: one for the upright part, and one that leans. `lean` is
    // the angle of the leaning side, and the outer side of both is upright
    // at the same place.
    const rise = CUP.height - CUP.straight;
    const lean = Math.atan2(CUP.leadIn, rise);
    const thickness = CUP.wall / Math.cos(lean);
    for (let k = 0; k < 4; k++) {
        const turn = axisAngle(AXIS.Y, k * Math.PI / 2);
        addBox(palm, 'cup-wall-' + k, new pc.Vec3(CUP.leadIn + CUP.wall, CUP.straight, CUP.length),
            rotate(new pc.Vec3(inner + (CUP.leadIn + CUP.wall) / 2, top + CUP.straight / 2, 0), turn), turn);
        addBox(palm, 'cup-lead-in-' + k, new pc.Vec3(thickness, Math.hypot(CUP.leadIn, rise), CUP.length),
            rotate(new pc.Vec3(inner + CUP.leadIn / 2 + Math.cos(lean) * thickness / 2,
                top + CUP.straight + rise / 2 - Math.sin(lean) * thickness / 2, 0), turn),
            multiply(turn, axisAngle(AXIS.Z, -lean)));
        decorate(palm, 'cup-wall-mesh-' + k, 'box', materials.cup,
            rotate(new pc.Vec3(inner + (CUP.wall + CUP.leadIn) / 2, top + CUP.height / 2, 0), turn),
            new pc.Vec3(CUP.wall + CUP.leadIn, CUP.height, CUP.length)).setLocalRotation(turn);
    }
    finishBody(palm, {
        mass: PALM.mass, friction: SURFACE_FRICTION, linearDamping: 0, angularDamping: 0.2,
        group: GROUP.palm, mask: GROUP.cube,
        inertia: [PALM.radius * PALM.radius / 4, PALM.radius * PALM.radius / 2, PALM.radius * PALM.radius / 4]
    });
    const palmJoint = createJoint(pc.JOINTTYPE_HINGE, {
        name: 'palm-hinge', position: new pc.Vec3(0, BASE.height, 0), rotation: alignX(AXIS.Y),
        entityA: palm, entityB: base, maxMotorForce: PALM.torque
    });

    // A link turns in the plane of its finger by an angle from the outward
    // horizontal toward up. `planeAxis` is the axis of that turn in the
    // frame of the finger.
    const planeAxis = rotate(AXIS.X, axisAngle(AXIS.Z, 0.1)).y > 0 ? AXIS.Z.clone() : scaled(AXIS.Z, -1);
    const open = HandKinematics.inverse(FINGER, REACH.open, REACH.hold);
    const fingers = FINGER_SIDES.map(function (side, index) {
        const outward = vector([Math.cos(side.azimuth * DEG), 0, Math.sin(side.azimuth * DEG)]);
        let frame = axisAngle(AXIS.Y, side.azimuth * DEG);
        if (rotate(AXIS.X, frame).distance(outward) > 0.001) {
            frame = axisAngle(AXIS.Y, -side.azimuth * DEG);
        }
        const at = function (point) {
            return add(scaled(outward, point[0]), new pc.Vec3(0, point[1], 0));
        };
        const points = HandKinematics.points(FINGER, open).map(at);
        const directions = [open[0], open[0] + open[1], open[0] + open[1] + open[2]];
        const attitudes = directions.map(function (angle) {
            return multiply(frame, axisAngle(planeAxis, angle));
        });
        const lengths = [FINGER.proximal, FINGER.middle, FINGER.tip];
        const sections = [[0.036, 0.052], [0.030, 0.046], [0.040, 0.050]];
        const masses = [0.20, 0.15, 0.12];
        const look = materials['finger' + side.color];
        const links = [0, 1, 2].map(function (k) {
            return box('finger-' + side.name + '-link-' + (k + 1), [lengths[k], sections[k][0], sections[k][1]],
                add(points[k], rotate(new pc.Vec3(lengths[k] / 2, 0, 0), attitudes[k])),
                attitudes[k], masses[k], k === 2 ? materials.cup : look, GROUP.finger, GROUP.cube);
        });
        // A knuckle at each hinge, for the eye only.
        links.forEach(function (link, k) {
            const knuckle = decorate(link, 'finger-' + side.name + '-knuckle-' + (k + 1), 'cylinder',
                materials.base, new pc.Vec3(-lengths[k] / 2, 0, 0),
                new pc.Vec3(sections[k][0] * 1.5, sections[k][1] * 1.15, sections[k][0] * 1.5));
            knuckle.setLocalEulerAngles(90, 0, 0);
        });
        // The pad: a disk whose axis is the line of the fingertip.
        const padHome = add(points[2], rotate(new pc.Vec3(FINGER.tip + PAD.standoff, 0, 0), attitudes[2]));
        const square = PAD.radius * PAD.radius;
        const alongX = axisAngle(AXIS.Z, -Math.PI / 2);
        const pad = startBody('finger-' + side.name + '-pad', padHome, attitudes[2]);
        bodies.push(pad);
        addDisk(pad, pad.name, PAD.radius, PAD.thickness, alongX);
        decorate(pad, pad.name + '-mesh', 'disk', materials.pad, pc.Vec3.ZERO,
            new pc.Vec3(2 * PAD.radius, PAD.thickness, 2 * PAD.radius)).setLocalRotation(alongX);
        finishBody(pad, {
            mass: PAD.mass, friction: PAD.friction, linearDamping: 0.05, angularDamping: 0.15,
            group: GROUP.pad, mask: GROUP.cube,
            inertia: [square / 2, (3 * square + PAD.thickness * PAD.thickness) / 12,
                (3 * square + PAD.thickness * PAD.thickness) / 12]
        });
        // A mark on the pad shows how it turns.
        decorate(pad, 'finger-' + side.name + '-pad-mark', 'box', materials.mark,
            new pc.Vec3(0, PAD.radius * 0.5, 0), new pc.Vec3(PAD.thickness * 1.1, PAD.radius * 0.8, 0.008));
        // The carrier: a plate between the fingertip and the pad. It touches
        // nothing. Its rod goes into the fingertip, for the eye only.
        const plate = CARRIER.radius * CARRIER.radius;
        const carrier = createBody({
            name: 'finger-' + side.name + '-carrier', radius: CARRIER.radius, height: CARRIER.thickness,
            position: add(padHome, rotate(new pc.Vec3(-(PAD.thickness + CARRIER.thickness) / 2, 0, 0), attitudes[2])),
            rotation: attitudes[2], mass: CARRIER.mass, material: materials.base,
            friction: SURFACE_FRICTION, group: GROUP.finger, mask: 0,
            inertia: [plate / 2, (3 * plate + CARRIER.thickness * CARRIER.thickness) / 12,
                (3 * plate + CARRIER.thickness * CARRIER.thickness) / 12]
        });
        bodies.push(carrier);
        decorate(carrier, 'finger-' + side.name + '-rod', 'cylinder', materials.base,
            new pc.Vec3(-(PAD.travel + 0.01) / 2, 0, 0),
            new pc.Vec3(2 * CARRIER.rod, PAD.travel + 0.01, 2 * CARRIER.rod)).setLocalRotation(alongX);

        const parents = [base, links[0], links[1]];
        const joints = FINGER_JOINTS.map(function (spec, k) {
            const parent = parents[k];
            const child = links[k];
            // The base does not turn with the finger, so its side of the first
            // hinge is given in the frame of the finger.
            const offset = k === 0 ? frame : identity;
            // The hinge turns the child against its parent about the axis
            // of the plane. Its angle is 0 where it is made.
            const hinge = createHinge(worldRoot, {
                name: 'finger-' + side.name + '-' + spec.name, position: points[k],
                rotation: alignX(rotate(planeAxis, frame)), entityA: child, entityB: parent,
                limitMin: spec.min - open[k] / DEG, limitMax: spec.max - open[k] / DEG,
                maxMotorForce: spec.torque
            });
            return { spec: spec, hinge: hinge, parent: parent, child: child, offset: offset,
                command: open[k], commandRate: 0 };
        });
        // The carrier slides along the line of the fingertip, and the pad
        // turns about it on the carrier.
        const slider = createJoint(pc.JOINTTYPE_SLIDER, {
            name: 'finger-' + side.name + '-slide', position: carrier.getPosition(), rotation: attitudes[2],
            entityA: links[2], entityB: carrier, limits: new pc.Vec2(0, PAD.travel), maxMotorForce: 0
        });
        const turner = createJoint(pc.JOINTTYPE_HINGE, {
            name: 'finger-' + side.name + '-turn', position: padHome, rotation: attitudes[2],
            entityA: pad, entityB: carrier, maxMotorForce: PAD.rollTorque
        });
        const finger = {
            index: index, name: side.name, azimuth: side.azimuth, outward: outward, frame: frame,
            links: links, carrier: carrier, pad: pad, joints: joints, slider: slider, turner: turner,
            padHome: localPoint(links[2], padHome),
            // The wrist point: where it is sent, and the motion that takes it there.
            reach: { r: REACH.open, y: REACH.hold }, motion: null,
            closing: false, contact: false, lastContactTick: -100000,
            slide: 0, slideRate: 0,
            // The turn of the pad (rad, counted over whole turns).
            roll: 0, lastRoll: 0, rollCommand: 0, rollRate: 0, rollMotion: null
        };
        // Bullet also reports contact points that carry no force. The pad
        // touches the cube when one of its points carries an impulse.
        pad.rigidbody.on('contact', function (result) {
            if (cube && cubeBodies().includes(result.other) &&
                result.contacts.some(function (contact) { return contact.impulse > 0; })) {
                finger.lastContactTick = physicsTicks;
            }
        });
        return finger;
    });
    return {
        base: base, palm: palm, palmJoint: palmJoint, planeAxis: planeAxis,
        // The turn of the palm (rad, counted over whole turns).
        palmAngle: 0, lastPalmAngle: 0, palmCommand: 0, palmRate: 0, palmMotion: null,
        // The wireframes of all collision shapes of the hand.
        fingers: fingers, shapes: bodies.reduce(function (list, body) { return list.concat(body.shapes); }, [])
    };
}

function getJointAngle(joint) {
    const parent = multiply(joint.parent.getRotation(), joint.offset);
    return twist(multiply(inverse(parent), joint.child.getRotation()), hand.planeAxis);
}

// The angles of a finger and its wrist point (m).
function fingerAngles(finger) {
    return finger.joints.map(getJointAngle);
}

function wristPoint(finger) {
    return HandKinematics.forward(FINGER, fingerAngles(finger));
}

// How far the pad is out of its fingertip (m).
function padSlide(finger) {
    return localPoint(finger.links[2], finger.pad.getPosition()).sub(finger.padHome).x;
}

// The middle of the face of a pad.
function padFace(finger) {
    return add(finger.pad.getPosition(), rotate(new pc.Vec3(PAD.thickness / 2, 0, 0), finger.pad.getRotation()));
}

// Sends the wrist point of a finger to (r, y) in `seconds`, on a straight line.
function moveFinger(finger, r, y, seconds) {
    finger.motion = { fromR: finger.reach.r, fromY: finger.reach.y, toR: r, toY: y, elapsed: 0, duration: seconds };
}

function fingerReady(finger) {
    if (finger.motion) {
        return false;
    }
    const point = wristPoint(finger);
    return Math.hypot(point.r - finger.reach.r, point.y - finger.reach.y) < READY_POSITION;
}

// Turns the palm by an angle (rad) in `seconds`.
function turnPalm(angle, seconds) {
    hand.palmMotion = { from: hand.palmCommand, to: hand.palmCommand + angle, elapsed: 0, duration: seconds };
}

function rollPad(finger, angle, seconds) {
    finger.rollMotion = { from: finger.rollCommand, to: finger.rollCommand + angle, elapsed: 0, duration: seconds };
}

// Advances a motion and returns its value and rate.
function follow(motion, dt) {
    motion.elapsed = Math.min(motion.duration, motion.elapsed + dt);
    const progress = motion.elapsed / motion.duration;
    return { value: motion.from + (motion.to - motion.from) * smootherstep(progress), done: progress >= 1 };
}

function updateHandMotors(dt) {
    for (const finger of hand.fingers) {
        if (finger.motion) {
            const motion = finger.motion;
            motion.elapsed = Math.min(motion.duration, motion.elapsed + dt);
            const blend = smootherstep(motion.elapsed / motion.duration);
            finger.reach = { r: motion.fromR + (motion.toR - motion.fromR) * blend,
                y: motion.fromY + (motion.toY - motion.fromY) * blend };
            if (motion.elapsed >= motion.duration) {
                finger.motion = null;
            }
        }
        const command = HandKinematics.inverse(FINGER, finger.reach.r, finger.reach.y);
        if (!command) {
            throw new Error('A finger was sent out of its reach.');
        }
        finger.joints.forEach(function (joint, k) {
            joint.commandRate = (command[k] - joint.command) / dt;
            joint.command = command[k];
            driveHinge(joint.hinge, clamp(joint.commandRate + JOINT_GAIN * (joint.command - getJointAngle(joint)),
                -JOINT_MAX_SPEED, JOINT_MAX_SPEED), joint.spec.torque);
        });
        const slide = padSlide(finger);
        finger.slideRate = (slide - finger.slide) / dt;
        finger.slide = slide;
        finger.contact = physicsTicks - finger.lastContactTick <= CONTACT_HOLD_TICKS;
        // The turn of the pad against its fingertip, counted on.
        const angle = twist(multiply(inverse(finger.links[2].getRotation()), finger.pad.getRotation()), AXIS.X);
        finger.roll += Math.atan2(Math.sin(angle - finger.lastRoll), Math.cos(angle - finger.lastRoll));
        finger.lastRoll = angle;
        if (finger.rollMotion) {
            const next = follow(finger.rollMotion, dt);
            finger.rollRate = (next.value - finger.rollCommand) / dt;
            finger.rollCommand = next.value;
            if (next.done) {
                finger.rollMotion = null;
            }
        } else {
            finger.rollRate = 0;
        }
        driveHinge(finger.turner, clamp(finger.rollRate + PAD.rollGain * (finger.rollCommand - finger.roll),
            -PAD.rollSpeed, PAD.rollSpeed), PAD.rollTorque);
    }
    // Two opposite pads that squeeze the cube sit at their force limit, and
    // the cube could drift between them. Biasing the two limits adds a net
    // centring force without changing the mean force.
    for (let k = 0; k < 2; k++) {
        const pair = [hand.fingers[k], hand.fingers[k + 2]];
        const squeezing = pair[0].closing && pair[1].closing && pair[0].contact && pair[1].contact;
        const offset = (pair[0].slide - pair[1].slide) / 2;
        const rate = (pair[0].slideRate - pair[1].slideRate) / 2;
        const bias = squeezing ? clamp(
            CENTER_STIFFNESS * offset + CENTER_DAMPING * rate, -0.8 * gripForce, 0.8 * gripForce) : 0;
        pair.forEach(function (finger, side) {
            const sign = side === 0 ? -1 : 1;
            driveSlider(finger.slider, finger.closing ? PAD.speed : -PAD.speed,
                finger.closing ? gripForce + sign * bias : OPEN_FORCE);
        });
    }
    const angle = twist(hand.palm.getRotation(), AXIS.Y);
    hand.palmAngle += Math.atan2(Math.sin(angle - hand.lastPalmAngle), Math.cos(angle - hand.lastPalmAngle));
    hand.lastPalmAngle = angle;
    if (hand.palmMotion) {
        const next = follow(hand.palmMotion, dt);
        hand.palmRate = (next.value - hand.palmCommand) / dt;
        hand.palmCommand = next.value;
        if (next.done) {
            hand.palmMotion = null;
        }
    } else {
        hand.palmRate = 0;
    }
    driveHinge(hand.palmJoint, clamp(hand.palmRate + PALM.gain * (hand.palmCommand - hand.palmAngle),
        -PALM.speed, PALM.speed), PALM.torque);
}

// --- Planning

// The actions of one move: a roll that brings its face to the bottom, when it
// is not there, and the turn of the bottom layer.
function planMove(move) {
    const face = Math.floor(move / 3);
    const quarters = move % 3 + 1;
    const attitude = cubeAttitude().matrix;
    const toward = applyMatrix(attitude, CubeSolver.NORMALS[face]);
    const list = [];
    let after = attitude;
    if (toward[1] !== -1) {
        // A face on the X side of the hand comes down by a roll about Z,
        // between the Z fingers; any other face by a roll about X.
        const axisName = toward[0] !== 0 ? 'z' : 'x';
        const axis = axisName === 'x' ? AXIS.X : AXIS.Z;
        const angle = [Math.PI / 2, -Math.PI / 2, Math.PI].find(function (candidate) {
            const turned = applyMatrix(matrixOf(axisAngle(axis, candidate)), toward);
            return turned[1] === -1;
        });
        after = multiplyMatrix(matrixOf(axisAngle(axis, angle)), attitude);
        list.push({ type: 'flip', axis: axisName, angle: angle, attitude: after, face: face });
    }
    // The turn of the layer in the world: about Y, one way or the other.
    let turn = [1, 0, 0, 0, 1, 0, 0, 0, 1];
    for (let k = 0; k < quarters; k++) {
        turn = multiplyMatrix(CubeSolver.TURNS[face], turn);
    }
    const back = rotations.snap(inverse(rotations.quaternion(after))).matrix;
    const world = multiplyMatrix(multiplyMatrix(after, turn), back);
    list.push({ type: 'turn', face: face, quarters: quarters, angle: rotations.angle(world, AXIS.Y) });
    return list;
}

function moveName(move) {
    return CubeSolver.format([move]);
}

// --- The task

// The two fingers that pinch for a roll about an axis, and the other two.
function pinchPair(axisName) {
    return axisName === 'x' ? [hand.fingers[0], hand.fingers[2]] : [hand.fingers[1], hand.fingers[3]];
}

function otherPair(axisName) {
    return axisName === 'x' ? [hand.fingers[1], hand.fingers[3]] : [hand.fingers[0], hand.fingers[2]];
}

function activeFingers() {
    const action = task.action;
    return action && action.type === 'flip' ? pinchPair(action.axis) : hand.fingers;
}

function enterPhase(phase) {
    const action = task.action;
    switch (phase) {
    case 'REACH':
        for (const finger of hand.fingers) {
            finger.closing = false;
            moveFinger(finger, REACH.grip, REACH.hold, SECONDS.finger);
        }
        break;
    case 'GRIP':
    case 'PINCH':
        for (const finger of activeFingers()) {
            finger.closing = true;
        }
        break;
    case 'TURN':
        unlockBottomLayer();
        turnPalm(action.angle, Math.abs(action.angle) > 2 ? SECONDS.half : SECONDS.quarter);
        break;
    case 'RELEASE':
    case 'LET_GO':
        for (const finger of activeFingers()) {
            finger.closing = false;
        }
        break;
    case 'CLEAR':
        for (const finger of otherPair(action.axis)) {
            finger.closing = false;
            moveFinger(finger, REACH.open, REACH.hold, SECONDS.finger);
        }
        for (const finger of pinchPair(action.axis)) {
            finger.closing = false;
            moveFinger(finger, REACH.grip, REACH.pinch, SECONDS.finger);
        }
        break;
    case 'LIFT':
        for (const finger of pinchPair(action.axis)) {
            moveFinger(finger, REACH.grip, REACH.lift, SECONDS.lift);
        }
        break;
    case 'ROLL': {
        const axis = action.axis === 'x' ? AXIS.X : AXIS.Z;
        for (const finger of pinchPair(action.axis)) {
            // The pad turns about the line of its fingertip, which points at
            // the axis of the hand: for one finger of the pair that is the
            // axis of the roll, for the other its opposite.
            const line = rotate(AXIS.X, finger.links[2].getRotation());
            rollPad(finger, action.angle * Math.sign(line.dot(axis)),
                Math.abs(action.angle) > 2 ? SECONDS.half : SECONDS.quarter);
        }
        break;
    }
    case 'LOWER':
        for (const finger of pinchPair(action.axis)) {
            moveFinger(finger, REACH.grip, REACH.pinch, SECONDS.lower);
        }
        break;
    case 'DONE':
        stats[action.type === 'turn' ? 'turns' : 'rolls']++;
        if (action.type === 'flip') {
            stats.largestSlip = Math.max(stats.largestSlip, task.largestSlip);
        }
        break;
    case 'FAILED':
        // The hand lets go and stops.
        for (const finger of hand.fingers) {
            finger.closing = false;
        }
        actions = [];
        plan = [];
        solving = false;
        stats.failures++;
        message = task.failure;
        demoWait = DEMO_HOLD_SECONDS;
        break;
    default:
        break;
    }
}

// Called by the task when the layer is in line: the mechanism locks.
function lockTurn() {
    const turn = lockLayer();
    stats.alignments.push(turn.error);
    return turn.quarters === task.action.quarters % 4;
}

// How far (m) the cube is from the middle between the two pads of a roll.
function heldError() {
    const pair = pinchPair(task.action.axis);
    const middle = add(padFace(pair[0]), padFace(pair[1])).mulScalar(0.5);
    return middle.distance(cubePose().position);
}

function cubeSpeed() {
    return Math.max.apply(null, cubeBodies().map(function (body) { return body.rigidbody.linearVelocity.length(); }));
}

// Whether the cube rests in the cup.
function cubeSeated() {
    const pose = cubePose();
    return Math.hypot(pose.position.x, pose.position.z) < SEATED.offset &&
        Math.abs(pose.position.y - (PALM_TOP + CUBE_SIZE / 2)) < SEATED.height &&
        cubeSpeed() < SEATED.speed && cubeAttitude().error < SEATED.tilt;
}

function taskContext() {
    const action = task.action;
    const active = activeFingers();
    const context = {
        fingersReady: hand.fingers.every(fingerReady),
        contacts: active.filter(function (finger) { return finger.contact; }).length,
        padsOpen: active.every(function (finger) { return finger.slide < 0.002; }),
        palmReady: !hand.palmMotion && Math.abs(hand.palmCommand - hand.palmAngle) < 1 * DEG,
        layerError: 0, layerSpeed: 0, rollReady: false, orientationError: 0, heldError: 0, seated: false
    };
    if (cube.split) {
        // The layer against the turn that the palm was sent to make.
        const turn = layerTurn();
        const target = action.quarters % 4;
        context.layerError = turn.quarters === target ? turn.error : 90;
        const split = cube.split;
        const axis = rotate(split.normal, split.rest.body.getRotation());
        context.layerSpeed = axis.dot(subtract(split.layer.body.rigidbody.angularVelocity,
            split.rest.body.rigidbody.angularVelocity)) / DEG;
    }
    if (action && action.type === 'flip') {
        const pair = pinchPair(action.axis);
        context.rollReady = pair.every(function (finger) {
            return !finger.rollMotion && Math.abs(finger.rollCommand - finger.roll) < 1.5 * DEG;
        });
        context.orientationError = angleBetween(rotations.quaternion(action.attitude), cubePose().rotation);
        context.heldError = ['LIFT', 'ROLL', 'LOWER'].includes(task.phase) ? heldError() : 0;
        context.seated = cubeSeated();
    }
    return context;
}

// --- The puzzle and its plan

function scrambleMoves() {
    const entry = SCRAMBLES.find(function (item) { return item.key === scrambleKey; });
    const next = CubeSolver.random(randomSeed++);
    if (entry.moves < 0) {
        return [];
    }
    if (entry.moves > 0) {
        return CubeSolver.scramble(entry.moves, next);
    }
    // Any state: the moves that lead to it are the inverse of a solution.
    const state = CubeSolver.randomState(next);
    return CubeSolver.inverse(CubeSolver.solve(state, { nodes: 100000 }));
}

// Puts a new cube into the palm and forgets the game so far.
function resetPuzzle() {
    disposeCube();
    createCube(scrambleMoves());
    for (const finger of hand.fingers) {
        finger.closing = false;
        moveFinger(finger, REACH.open, REACH.hold, SECONDS.finger);
    }
    task = new CubeTask({ enter: enterPhase, lock: lockTurn }, { layerError: MECHANISM.lock });
    plan = [];
    actions = [];
    currentMove = null;
    expected = null;
    solving = false;
    stats = { moves: 0, turns: 0, rolls: 0, failures: stats ? stats.failures : 0, solved: stats ? stats.solved : 0,
        alignments: [], largestSlip: 0, solveSeconds: 0, planned: 0 };
    message = '';
    gripForce = SCENARIOS.find(function (entry) { return entry.key === scenario; }).gripForce;
    updateNet();
}

// Plans the moves that solve the cube from its present state.
function planSolution() {
    plan = CubeSolver.solve(cubeState()) || [];
    stats.planned = plan.length;
    stats.moves = 0;
    stats.solveSeconds = 0;
    return plan.length;
}

// Starts one move: its actions follow from where the cube is now.
function beginMove(move) {
    if (task.busy) {
        return false;
    }
    message = '';
    gripForce = SCENARIOS.find(function (entry) { return entry.key === scenario; }).gripForce;
    currentMove = move;
    expected = CubeSolver.move(cubeState(), move);
    actions = planMove(move);
    task.begin(actions.shift());
    return true;
}

function nextMove() {
    if (plan.length) {
        beginMove(plan.shift());
    }
}

// An action has ended: the next action of the move, or the end of the move.
function finishAction() {
    if (actions.length) {
        task.begin(actions.shift());
        return;
    }
    // The move has ended. The hand checks the cube against the state that
    // the move leads to.
    task.phase = 'IDLE';
    if (!CubeSolver.equal(cubeState(), expected)) {
        task.fail('The cube is not in the state that the move leads to');
        return;
    }
    stats.moves++;
    updateNet();
    if (CubeSolver.isSolved(cubeState()) && stats.planned > 0 && !plan.length) {
        stats.solved++;
        message = 'Solved in ' + stats.moves + ' moves, ' + stats.solveSeconds.toFixed(1) + ' s';
        solving = false;
        demoWait = DEMO_HOLD_SECONDS;
    } else if (solving) {
        nextMove();
    }
}

function control(dt) {
    if (!cube || !task) {
        return;
    }
    updateHandMotors(dt);
    if (cube.split) {
        applyDetent(dt);
    }
    if (task.busy) {
        if (solving) {
            stats.solveSeconds += dt;
        }
        task.update(dt, taskContext());
        if (task.phase === 'DONE') {
            finishAction();
        }
        return;
    }
    if (!autoDemo) {
        return;
    }
    if (demoWait > 0) {
        demoWait -= dt;
        return;
    }
    if (task.phase === 'FAILED' || stats.solved > 0 && CubeSolver.isSolved(cubeState()) && !plan.length && stats.planned > 0) {
        // A new cube, then the next solve.
        resetPuzzle();
        demoWait = 1;
        return;
    }
    if (!plan.length && !CubeSolver.isSolved(cubeState())) {
        planSolution();
    }
    if (plan.length) {
        solving = true;
        nextMove();
    } else if (CubeSolver.isSolved(cubeState())) {
        resetPuzzle();
        demoWait = 1;
    }
}

// One step of 1/240 s: the motor commands, then the step of Bullet.
function stepPhysics(dt) {
    if (paused) {
        return;
    }
    control(dt);
    app.systems.rigidbody.step(dt);
    physicsTicks++;
}

// --- The stage and the world

function createMaterials() {
    Object.assign(materials, {
        floor: material(device, '#e2e8f0'),
        grid: material(device, '#bac7d8'),
        base: material(device, '#48576b'),
        palm: material(device, '#65758c'),
        cup: material(device, '#8091a7'),
        pad: material(device, '#f0b429'),
        mark: material(device, '#7a5a12'),
        core: material(device, PIECE_COLOR),
        // The colours of a piece are those of its corners.
        piece: material(device, '#ffffff'),
        shape: material(device, '#ffffff', { wireframe: true })
    });
    materials.piece.specular = new pc.Color(0.12, 0.12, 0.12);
    materials.piece.diffuseVertexColor = true;
    materials.piece.vertexColorGamma = true;
    materials.piece.update();
    for (const side of FINGER_SIDES) {
        if (!materials['finger' + side.color]) {
            materials['finger' + side.color] = material(device, side.color);
        }
    }
}

function setupStage() {
    app.scene.ambientLight = new pc.Color(0.42, 0.42, 0.42);
    const light = new pc.Entity('sun');
    light.addComponent('light', {
        type: 'directional', color: pc.Color.WHITE, intensity: 0.95,
        castShadows: true, shadowBias: 0.2, shadowDistance: 3,
        normalOffsetBias: 0.03, shadowResolution: 1024
    });
    // The light shines along (0.5, -1, 0.6) of the Babylon.js sample.
    light.setRotation(alignFromY(scaled(vector([0.5, -1, 0.6]), -1)));
    app.root.addChild(light);
    camera = new pc.Entity('camera');
    // A narrow view from farther away: the hand is small, and a wide view
    // from close by would bend it.
    camera.addComponent('camera', {
        clearColor: new pc.Color(0.97, 0.98, 0.99), fov: 0.6 / DEG, nearClip: 0.02, farClip: 100
    });
    app.root.addChild(camera);
    const grid = new pc.Entity('grid-half-m');
    for (let i = -6; i <= 6; i++) {
        const along = new pc.Entity('grid-x-' + i);
        along.addComponent('render', { type: 'box', material: materials.grid, castShadows: false });
        along.setLocalScale(0.003, 0.002, 6);
        along.setPosition(i / 2, 0.002, 0);
        grid.addChild(along);
        const across = new pc.Entity('grid-z-' + i);
        across.addComponent('render', { type: 'box', material: materials.grid, castShadows: false });
        across.setLocalScale(6, 0.002, 0.003);
        across.setPosition(0, 0.002, i / 2);
        grid.addChild(across);
    }
    app.root.addChild(grid);
    orbit = setupOrbitCamera();
}

function setupOrbitCamera() {
    const target = new pc.Vec3(VIEW.target[0], VIEW.target[1], VIEW.target[2]);
    let yaw = VIEW.yaw;
    let elevation = VIEW.elevation;
    let distance = VIEW.distance;
    let dragging = false;
    let lastX = 0;
    let lastY = 0;
    function update() {
        const azimuth = yaw * DEG;
        const pitch = elevation * DEG;
        camera.setPosition(
            target.x + distance * Math.sin(azimuth) * Math.cos(pitch),
            target.y + distance * Math.sin(pitch),
            target.z + distance * Math.cos(azimuth) * Math.cos(pitch));
        camera.lookAt(target);
    }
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
        elevation = clamp(elevation + (event.clientY - lastY) * 0.2, 1, 89);
        lastX = event.clientX;
        lastY = event.clientY;
        update();
    });
    function stop() {
        dragging = false;
    }
    canvas.addEventListener('pointerup', stop);
    canvas.addEventListener('pointercancel', stop);
    canvas.addEventListener('wheel', function (event) {
        event.preventDefault();
        distance = clamp(distance * Math.exp(event.deltaY * 0.001), 0.8, 8);
        update();
    }, { passive: false });
    update();
    return {
        reset: function () {
            yaw = VIEW.yaw;
            elevation = VIEW.elevation;
            distance = VIEW.distance;
            update();
        }
    };
}

// A world of Bullet of its own for every world of the sample. Bullet keeps
// the order in which it found the pairs of bodies that are close, and with
// it the order of its contact rows, from one set of bodies to the next: a
// run after Reset then depended, in its last digits and soon in more, on
// what had happened before the Reset.
function renewPhysics() {
    const system = app.systems.rigidbody;
    const used = system.physicsWorld;
    if (physicsUsed) {
        // setPhysicsWorld() listens for the updates of the application again.
        app.systems.off('update', system.onUpdate, system);
        system.setPhysicsWorld(new pc.AmmoPhysicsWorld());
        used.destroy();
    }
    physicsUsed = true;
    configureSolver();
    // PlayCanvas learns the length of a step from a step, and the motors
    // that are made before the first one need it for their largest impulse.
    system.step(0);
}

function createWorld() {
    renewPhysics();
    worldRoot = new pc.Entity('cube-solver-hand-world');
    app.root.addChild(worldRoot);
    const floor = createBoxBody(app, worldRoot, {
        name: 'floor', size: new pc.Vec3(6, 0.10, 6),
        position: new pc.Vec3(0, -0.05, 0), mass: 0, friction: SURFACE_FRICTION,
        material: materials.floor, castShadows: false
    });
    floor.rigidbody.group = GROUP.world;
    floor.rigidbody.mask = GROUP.cube;
    floorShape = createShapeOverlay(app, worldRoot, {
        name: 'floor-shape', type: 'box', material: materials.shape, scale: new pc.Vec3(6, 0.10, 6)
    });
    floorShape.setPosition(0, -0.05, 0);
    hand = createHand();
    cube = null;
    stats = null;
    task = null;
}

// --- The panel

const PHASE_NAMES = {
    IDLE: 'Waiting', REACH: 'Fingers to the upper two layers', GRIP: 'Closing the pads',
    TURN: 'The palm turns the bottom layer', ALIGN: 'Waiting for the layer to be in line', RELEASE: 'Opening the pads',
    CLEAR: 'Two fingers to the middle of their faces', PINCH: 'Closing the pads', LIFT: 'Lifting the cube',
    ROLL: 'Rolling the cube between the pads', LOWER: 'Down into the cup', LET_GO: 'Opening the pads',
    DONE: 'Move finished', FAILED: 'Failed'
};

// The unfolded cube: the face U on top, then L, F, R, B in a row, and D
// below. Each entry is a face with the directions of its columns and rows.
const NET = [
    { face: 0, column: 3, row: 0, right: [1, 0, 0], down: [0, 0, -1] },
    { face: 4, column: 0, row: 3, right: [0, 0, -1], down: [0, -1, 0] },
    { face: 2, column: 3, row: 3, right: [1, 0, 0], down: [0, -1, 0] },
    { face: 1, column: 6, row: 3, right: [0, 0, 1], down: [0, -1, 0] },
    { face: 5, column: 9, row: 3, right: [-1, 0, 0], down: [0, -1, 0] },
    { face: 3, column: 3, row: 6, right: [1, 0, 0], down: [0, 0, 1] }
];

function createNet() {
    const net = document.getElementById('net');
    net.textContent = '';
    netCells = [];
    for (let index = 0; index < 108; index++) {
        const cell = document.createElement('span');
        net.appendChild(cell);
        netCells.push(cell);
    }
}

function updateNet() {
    if (!netCells || !cube) {
        return;
    }
    for (const entry of NET) {
        const normal = CubeSolver.NORMALS[entry.face];
        for (let row = 0; row < 3; row++) {
            for (let column = 0; column < 3; column++) {
                const position = [0, 1, 2].map(function (axis) {
                    return normal[axis] + (column - 1) * entry.right[axis] + (row - 1) * entry.down[axis];
                });
                const piece = cube.pieces.find(function (item) { return item.position.join() === position.join(); });
                netCells[(entry.row + row) * 12 + entry.column + column].style.background =
                    FACE_COLORS[stickerFace(piece, normal)];
            }
        }
    }
}

function updateReadouts() {
    if (!hand || !stats || !cube) {
        return;
    }
    const pose = cubePose();
    if (!Number.isFinite(pose.position.x + hand.palmAngle + getJointAngle(hand.fingers[0].joints[0]))) {
        reportError(new Error('Non-finite physics state. Reload the page to restart.'));
        return;
    }
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    const solved = CubeSolver.isSolved(cubeState());
    const alignments = stats.alignments;
    text('demo-stage', autoDemo ? 'Solving a scrambled cube, then starting again with a new one' : 'Manual');
    text('state', solved ? 'Solved' : 'Scrambled');
    text('plan', plan.length ? plan.length + ' left: ' + CubeSolver.format(plan) : '–');
    text('current-move', currentMove !== null && task.busy
        ? moveName(currentMove) + ' (' + FACE_NAMES[Math.floor(currentMove / 3)] + ' face)' +
            (stats.planned ? ', ' + (stats.moves + 1) + ' of ' + stats.planned : '') : '–');
    text('phase', PHASE_NAMES[task.phase]);
    text('result', message || '–');
    text('counts', stats.solved + ' / ' + stats.failures);
    text('contacts', hand.fingers.map(function (finger) { return finger.contact ? finger.name : '–'; }).join(' '));
    text('grip', gripForce.toFixed(1) + ' N');
    text('alignment', alignments.length ? alignments[alignments.length - 1].toFixed(2) + ' deg' : '–');
    text('slip', (stats.largestSlip * 1000).toFixed(1) + ' mm');
    text('offset', (Math.hypot(pose.position.x, pose.position.z) * 1000).toFixed(1) + ' mm');
    text('actions', stats.turns + ' / ' + stats.rolls);
    text('time', (physicsTicks * TIME_STEP).toFixed(2) + ' s' + (paused ? ' (paused)' : ''));
    syncButtons();
}

// The buttons of the manual mode work while no move is running.
function syncButtons() {
    const idle = !autoDemo && !task.busy && task.phase !== 'FAILED';
    const unsolved = !CubeSolver.isSolved(cubeState());
    document.getElementById('solve').disabled = !idle || !unsolved || solving;
    document.getElementById('next').disabled = !idle || !unsolved;
    document.getElementById('move').disabled = !idle;
    document.getElementById('restart').disabled = autoDemo;
    for (const id of ['scramble', 'scenario', 'face', 'turn']) {
        document.getElementById(id).disabled = autoDemo;
    }
}

function setDemo(enabled) {
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    if (enabled) {
        // The demo starts over with its own puzzle.
        scenario = DEFAULTS.scenario;
        scrambleKey = DEFAULTS.scramble;
        document.getElementById('scenario').value = scenario;
        document.getElementById('scramble').value = scrambleKey;
        resetPuzzle();
        demoWait = 1;
    }
    // Without the demo the running move still ends, and nothing follows it.
    solving = false;
    plan = enabled ? plan : [];
    syncButtons();
}

function setPaused(value) {
    paused = value;
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

// Advances the simulation by one physics tick while paused.
function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    control(TIME_STEP);
    app.systems.rigidbody.step(TIME_STEP);
    physicsTicks++;
    updateReadouts();
}

// Every collision shape has a white wireframe of its size: those of the
// hand, of the cube or its two parts, and of the floor.
function setPhysicsShapes(visible) {
    shapesVisible = visible;
    floorShape.enabled = visible;
    for (const shape of hand.shapes) {
        shape.enabled = visible;
    }
    for (const body of cube ? cubeBodies() : []) {
        body.shapes[0].enabled = visible;
    }
    document.getElementById('shapes').checked = visible;
}

function resetSimulation() {
    disposeCube();
    destroyEntity(worldRoot);
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    randomSeed = 20261202;
    loop.reset();
    orbit.reset();
    createWorld();
    syncControls();
}

function syncControls() {
    document.getElementById('shapes').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    document.getElementById('face').value = 0;
    document.getElementById('turn').value = 0;
    shapesVisible = true;
    setDemo(true);
    setPhysicsShapes(true);
    updateReadouts();
}

function setupControls() {
    const scrambles = document.getElementById('scramble');
    for (const entry of SCRAMBLES) {
        scrambles.add(new Option(entry.name, entry.key));
    }
    scrambles.addEventListener('change', function () {
        scrambleKey = scrambles.value;
        resetPuzzle();
    });
    const scenarios = document.getElementById('scenario');
    for (const entry of SCENARIOS) {
        scenarios.add(new Option(entry.name, entry.key));
    }
    scenarios.addEventListener('change', function () { scenario = scenarios.value; });
    CubeSolver.FACES.forEach(function (name, index) {
        document.getElementById('face').add(new Option(name + ' (' + FACE_NAMES[index] + ')', index));
    });
    ['Quarter turn clockwise', 'Half turn', 'Quarter turn counterclockwise'].forEach(function (name, index) {
        document.getElementById('turn').add(new Option(name, index));
    });
    document.getElementById('move').addEventListener('click', function () {
        solving = false;
        plan = [];
        stats.planned = 0;
        beginMove(Number(document.getElementById('face').value) * 3 + Number(document.getElementById('turn').value));
    });
    document.getElementById('next').addEventListener('click', function () {
        solving = false;
        if (!plan.length) {
            planSolution();
        }
        nextMove();
    });
    document.getElementById('solve').addEventListener('click', function () {
        planSolution();
        solving = true;
        nextMove();
    });
    document.getElementById('restart').addEventListener('click', resetPuzzle);
    document.getElementById('demo').addEventListener('change', function (event) { setDemo(event.target.checked); });
    document.getElementById('shapes').addEventListener('change', function (event) { setPhysicsShapes(event.target.checked); });
    document.getElementById('pause').addEventListener('click', function () { setPaused(!paused); });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', resetSimulation);
    createNet();
    syncControls();
}

function resizeCanvas() {
    const bounds = canvas.parentElement.getBoundingClientRect();
    app.resizeCanvas(Math.round(bounds.width), Math.round(bounds.height));
}

// What PlayCanvas holds: a reset, and a cube that is one body again, must
// bring these numbers back.
function counts() {
    return {
        bodies: Object.keys(app.systems.rigidbody.store).length,
        collisions: Object.keys(app.systems.collision.store).length,
        joints: Object.keys(app.systems.joint.store).length,
        renderComponents: app.root.findComponents('render').length,
        entities: app.root.find(function () { return true; }).length
    };
}

// The tests of this stack use the page through this object.
window.sample = {
    TIME_STEP, DEG, GRAVITY, CUBE, CUBE_SIZE, MECHANISM, BASE, PALM, PALM_TOP, CUP, FINGER, FINGER_JOINTS,
    FINGER_SIDES, PAD, CARRIER, GRIP_FORCE, OPEN_FORCE, REACH, SECONDS, SEATED, SCENARIOS, SCRAMBLES,
    DEFAULTS, DEMO_HOLD_SECONDS, VIEW, AXIS, SOLVER, DISK_SIDES, PLAYCANVAS_VERSION, AMMO_URLS,
    CubeSolver, HandKinematics, CubeTask,
    get app() { return app; },
    get device() { return device; },
    get camera() { return camera; },
    get hand() { return hand; },
    get cube() { return cube; },
    get task() { return task; },
    get rotations() { return rotations; },
    get plan() { return plan; },
    get stats() { return stats; },
    get solving() { return solving; },
    get autoDemo() { return autoDemo; },
    get paused() { return paused; },
    get message() { return message; },
    get physicsTicks() { return physicsTicks; },
    get scenario() { return scenario; },
    get scrambleKey() { return scrambleKey; },
    get shapesVisible() { return shapesVisible; },
    get gripForce() { return gripForce; },
    rotate, vector, matrixOf, angleBetween, twist,
    cubeState, cubePose, cubeBodies, cubeAttitude, faceToward, cubeSeated, stickerFace, layerTurn,
    planMove, beginMove, moveFinger, fingerReady, fingerAngles, wristPoint, padSlide, padFace,
    setDemo, setPhysicsShapes, resetSimulation, updateReadouts, counts,
    advanceFixed(seconds, inspect) {
        const steps = Math.round(seconds / TIME_STEP);
        for (let index = 0; index < steps; index++) {
            stepPhysics(TIME_STEP);
            if (inspect && inspect(index) === true) {
                return (index + 1) * TIME_STEP;
            }
        }
        return seconds;
    },
    advanceFrame(milliseconds) {
        loop.advance(milliseconds / 1000);
    },
    stepOnce,
    stopLoop() { manualMode = true; loop.stop(); },
    startLoop() { manualMode = false; loop.start(); }
};

async function init() {
    await loadAmmo();
    const graphics = await createApp(
        canvas, new URLSearchParams(location.search).get('renderer') || 'auto');
    app = graphics.app;
    device = graphics.device;
    app.start();
    configurePhysics(app, TIME_STEP);
    rotations = createRotations();
    CubeSolver.prepare();
    createMaterials();
    setupStage();
    createWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    app.on('update', function (dt) {
        if (!manualMode) {
            loop.advance(dt);
        }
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
    document.getElementById('status').textContent =
        (device.isWebGPU ? 'WebGPU' : 'WebGL 2') + ' | PlayCanvas ' +
        PLAYCANVAS_VERSION + ' | Ammo.js | Physics: 240 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
