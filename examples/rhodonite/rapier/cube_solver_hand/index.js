import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    DEG, FixedStepLoop, GRAVITY, RAPIER_URL, RAPIER_VERSION, RHODONITE_VERSION,
    addVector, createApp, createMaterial, createMesh, disposeEntities, dot,
    loadRapier, localAxis, localPoint, normalizeVector, quaternionInverse,
    quaternionMultiply, refreshEntities, render, resizeApp, rotateVector,
    subtractVector
} from '../rhodonite-rapier-common.js?v=20261202b';
import { CubeSolver } from './cube_solver.js';
import { CubeTask } from './cube_task.js';
import { HandKinematics } from './hand_kinematics.js';

const TIME_STEP = 1 / 240;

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

// The hand stands on a base, with its palm up. The palm is a turntable with a
// shallow cup that holds the bottom layer of the cube.
const BASE = { size: 0.62, height: 0.14 };
const PALM = { radius: 0.15, height: 0.04, mass: 0.6, torque: 3, speed: 4, gain: 20 };
const PALM_TOP = BASE.height + PALM.height;
// The cup: four walls around the bottom layer. A wall is upright for
// `straight`, with `clearance` to the cube, and leans back above that by
// `leadIn`, which guides the cube when it comes down. A new cube is put
// `drop` above the floor of the cup and comes to rest by itself: Rapier does
// not find the direction of the contact of a cube that stands in the middle
// of the disk at a distance of exactly 0, and pushes it 2 mm into the palm
// and aside in its first step.
const CUP = { clearance: 0.0015, wall: 0.012, height: 0.034, length: 0.10, straight: 0.012, leadIn: 0.006,
    drop: 0.0005 };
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
// by the torque-limited Rapier velocity motor (rad/s).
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
// Rapier has no joint with a motor for a slide and a turn at once. The pad
// therefore turns on a carrier, and the carrier slides out of the fingertip.
// The carrier has no collision shape: a mass (kg) and a moment of inertia
// (kg m^2) of its own, both small against the pad.
const CARRIER = { mass: 0.01, inertia: 0.00001 };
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
// Rapier solves a step in `iterations` substeps, each with `pgsIterations`
// passes over the joints and contacts. A motor of Rapier gives way under a
// load by about the speed that the load gives its link in one substep, and
// the joint servo answers with a steady error. With 16 substeps a finger hung
// 1.1 mm low, and lower with the cube between its pads: the pads then turned
// the cube about a line beside its middle, and it slipped by up to 6 mm. With
// 32 substeps a finger hangs 0.6 mm low and the cube slips 1.5 mm. A contact
// of Rapier is a spring with a natural frequency (Hz): with the 30 Hz of
// Rapier the cube lay up to 1.5 mm off the middle of the cup and 0.5 deg
// tilted, with 240 Hz 0.7 mm and 0.02 deg. Rapier makes a contact when two
// shapes are within `prediction` (m). A motor is a damper (N s/m or
// N m s/rad) toward its target velocity with a largest force.
const SOLVER = { iterations: 32, pgsIterations: 4, contactFrequency: 240, prediction: 0.002, motorDamping: 2000 };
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
// The camera, as the angles of the arc camera of the Babylon.js sample (rad),
// its distance and target (m) and its field of view (rad). A narrow view from
// farther away: the hand is small, and a wide view from close by would bend
// it.
const CAMERA = { alpha: -Math.PI / 2 - 0.6, beta: 1.2, radius: 1.6, target: [0, 0.24, 0], fov: 0.6,
    nearest: 0.8, farthest: 8, lowest: Math.PI / 2.02 };

// The lights: angles about X and Y (deg), colour and intensity.
const LIGHTS = [
    { angles: [-52, -40], color: [1, 0.98, 0.94], intensity: 3.0 },
    { angles: [-20, 50], color: [0.7, 0.8, 1], intensity: 1.2 },
    { angles: [-25, 160], color: [0.7, 0.8, 1], intensity: 1.0 }
];

const canvas = document.getElementById('c');
const staticEntities = [];
const materials = {};
let app;
let stage;
let world;
let loop;
let floorOverlay;
// The entities of the hand and the cube: they are made again by a reset.
let worldEntities = [];
let hand;
let cube;
let cubeLook;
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
let manualMode = false;
let lastFrameTime = 0;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    loop?.stop();
}

function vec(x, y, z) {
    return { x: x, y: y, z: z };
}

function scale(vector, factor) {
    return { x: vector.x * factor, y: vector.y * factor, z: vector.z * factor };
}

function distance(a, b) {
    return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

function identity() {
    return { x: 0, y: 0, z: 0, w: 1 };
}

const AXIS = Object.freeze({ x: vec(1, 0, 0), y: vec(0, 1, 0), z: vec(0, 0, 1) });

// The quaternion of a turn by an angle (rad) about a unit axis.
function axisAngle(axis, angle) {
    const sine = Math.sin(angle / 2);
    return { x: axis.x * sine, y: axis.y * sine, z: axis.z * sine, w: Math.cos(angle / 2) };
}

function quaternionDot(a, b) {
    return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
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
    return 2 * Math.acos(Math.min(1, Math.abs(quaternionDot(a, b)))) / DEG;
}

// --- The two frames
//
// The numbers of this sample are those of the Babylon.js sample, whose frame
// is left-handed: X to the right, Y up and Z away from the viewer.
// cube_solver.js gives the faces of the puzzle in that frame: F is -Z, toward
// the viewer. Rhodonite and Rapier are right-handed, and their Z axis points
// to the viewer. A point (x, y, z) of the left-handed frame is therefore at
// (x, y, -z) in the scene. The viewer then sees the picture of the Babylon.js
// sample and not its mirror image, and a face turns clockwise for him when
// the puzzle says so.
//
// Bodies, joints and the camera are in the frame of the scene. Lists of three
// numbers and matrices of whole numbers are in the left-handed frame.
function toScene(list) {
    return { x: list[0], y: list[1], z: -list[2] };
}

function fromScene(vector) {
    return [vector.x, vector.y, -vector.z];
}

// --- The 24 attitudes of a cube
//
// cube_solver.js writes a rotation as a matrix of whole numbers, and Rapier
// as a quaternion. This list pairs them, so the sample never has to say which
// way round a rotation goes, in either frame: it compares numbers.

// The matrix of a quaternion of the scene, row-major, in the left-handed
// frame: column k is the image of axis k.
function matrixOf(quaternion) {
    const columns = [[1, 0, 0], [0, 1, 0], [0, 0, 1]].map(function (axis) {
        return fromScene(rotateVector(toScene(axis), quaternion));
    });
    return [columns[0][0], columns[1][0], columns[2][0], columns[0][1], columns[1][1], columns[2][1],
        columns[0][2], columns[1][2], columns[2][2]].map(Math.round);
}

function applyMatrix(matrix, vector) {
    return [
        matrix[0] * vector[0] + matrix[1] * vector[1] + matrix[2] * vector[2],
        matrix[3] * vector[0] + matrix[4] * vector[1] + matrix[5] * vector[2],
        matrix[6] * vector[0] + matrix[7] * vector[1] + matrix[8] * vector[2]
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
    const quarter = [AXIS.x, AXIS.y, AXIS.z].map(function (axis) {
        return axisAngle(axis, Math.PI / 2);
    });
    const list = [identity()];
    const byMatrix = {};
    byMatrix[matrixOf(list[0]).join()] = list[0];
    for (let i = 0; i < list.length; i++) {
        for (const turn of quarter) {
            const product = quaternionMultiply(turn, list[i]);
            const length = Math.hypot(product.x, product.y, product.z, product.w);
            const next = { x: product.x / length, y: product.y / length, z: product.z / length, w: product.w / length };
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
                if (Math.abs(quaternionDot(entry, quaternion)) > Math.abs(quaternionDot(best, quaternion))) {
                    best = entry;
                }
            }
            return { quaternion: best, matrix: matrixOf(best), error: angleBetween(best, quaternion) };
        },
        // The angle (rad) about an axis of the scene of the rotation with
        // this matrix, in the sense of axisAngle: one of 0, +-90, 180 deg.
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

// --- Bodies, collision shapes and what is drawn
//
// A collision shape is a box, { box: [x, y, z] }, or a cylinder along Y,
// { cylinder: [radius, height] }, at a place in its body.

function createBody(position, rotation, dynamic) {
    const description = dynamic ? RAPIER.RigidBodyDesc.dynamic() : RAPIER.RigidBodyDesc.fixed();
    description.setTranslation(position.x, position.y, position.z).setRotation(rotation);
    if (dynamic) {
        // A moving body never sleeps, like the always active bodies of the
        // Babylon.js sample.
        description.setLinearDamping(0.05).setAngularDamping(0.15).setCanSleep(false);
    }
    return world.createRigidBody(description);
}

// The collider of a shape. Rapier gives it the mass and the moments of
// inertia of the solid. Two colliders rub with the smaller of their two
// frictions, as the shapes of the Babylon.js sample do.
function createCollider(body, shape) {
    const description = shape.box
        ? RAPIER.ColliderDesc.cuboid(shape.box[0] / 2, shape.box[1] / 2, shape.box[2] / 2)
        : RAPIER.ColliderDesc.cylinder(shape.cylinder[1] / 2, shape.cylinder[0]);
    const volume = shape.box
        ? shape.box[0] * shape.box[1] * shape.box[2]
        : Math.PI * shape.cylinder[0] * shape.cylinder[0] * shape.cylinder[1];
    const position = shape.position || vec(0, 0, 0);
    description.setTranslation(position.x, position.y, position.z)
        .setRotation(shape.rotation || identity())
        .setDensity((shape.mass || 0) / volume)
        .setFriction(shape.friction)
        .setRestitution(0)
        .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Min)
        .setCollisionGroups(((shape.group & 0xffff) << 16) | (shape.mask & 0xffff));
    return world.createCollider(description, body);
}

function createShapeMesh(shape, material) {
    return shape.box
        ? createMesh(app.engine, { type: 'box', size: vec(shape.box[0], shape.box[1], shape.box[2]), material: material })
        : createMesh(app.engine, { type: 'cylinder', radius: shape.cylinder[0], height: shape.cylinder[1],
            material: material });
}

function setEntityPose(entity, position, rotation) {
    entity.position = Rn.Vector3.fromCopy3(position.x, position.y, position.z);
    entity.rotation = Rn.Quaternion.fromCopy4(rotation.x, rotation.y, rotation.z, rotation.w);
}

// Draws an entity at a place in a body.
function drawInBody(entity, body, position, rotation) {
    const turn = body.rotation();
    setEntityPose(entity, addVector(body.translation(), rotateVector(position, turn)), quaternionMultiply(turn, rotation));
}

// The rotation that takes the X axis to a unit vector. A joint of Rapier
// turns about the X axis of its frame, or slides along it.
function turnFromX(direction) {
    const cross = vec(0, -direction.z, direction.y);
    const sine = Math.hypot(cross.y, cross.z);
    if (sine < 1e-9) {
        return direction.x > 0 ? identity() : axisAngle(AXIS.y, Math.PI);
    }
    return axisAngle(scale(cross, 1 / sine), Math.atan2(sine, direction.x));
}

// A hinge (or, with `slide`, a slide) of `child` on `parent`, at a point and
// about an axis of the scene. Its position is 0 where the bodies stand now and
// grows as the child turns about the axis, or moves along it. The motor of
// the joint is a velocity motor with a largest force.
function createJoint(parent, child, point, axis, slide) {
    const anchor1 = localPoint(parent, point);
    const anchor2 = localPoint(child, point);
    const data = slide
        ? RAPIER.JointData.prismatic(anchor1, anchor2, localAxis(parent, axis))
        : RAPIER.JointData.revoluteWithAxes(anchor1, anchor2, localAxis(parent, axis), localAxis(child, axis));
    const joint = world.createImpulseJoint(data, parent, child, true);
    const frame = turnFromX(axis);
    joint.setLocalFrame1(anchor1, quaternionMultiply(quaternionInverse(parent.rotation()), frame));
    joint.setLocalFrame2(anchor2, quaternionMultiply(quaternionInverse(child.rotation()), frame));
    joint.setContactsEnabled(false);
    joint.configureMotorModel(RAPIER.MotorModel.ForceBased);
    joint.configureMotorVelocity(0, SOLVER.motorDamping);
    joint.setMotorMaxForce(0);
    return joint;
}

function setMotor(joint, velocity, force) {
    joint.configureMotorVelocity(velocity, SOLVER.motorDamping);
    joint.setMotorMaxForce(force);
}

// Whether two colliders pushed on each other in the last step.
function pushing(first, second) {
    let found = false;
    world.contactPair(first, second, function (manifold) {
        for (let index = 0; index < manifold.numContacts(); index++) {
            if (manifold.contactImpulse(index) > 0) {
                found = true;
            }
        }
    });
    return found;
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

function cubeShape(size, mass) {
    return { box: size, mass: mass, friction: CUBE.friction, group: GROUP.cube,
        mask: GROUP.world | GROUP.palm | GROUP.pad | GROUP.finger };
}

// The size of a part of the cube that is `thickness` thick along the normal
// of a face.
function partSize(face, thickness) {
    return [0, 1, 2].map(function (axis) {
        return CubeSolver.NORMALS[face][axis] !== 0 ? thickness : CUBE_SIZE;
    });
}

// What is drawn of the cube: its 26 pieces, a dark core, and the wireframes
// of its collision shapes. The cube is one body or two, and a new cube takes
// the place of a solved one, but the entities stay: Rhodonite draws the
// entities of its render pass, and they are put there once.
function createCubeLook() {
    const pieces = {};
    const plate = 0.0016;
    for (const piece of CubeSolver.solvedPieces()) {
        const home = piece.home;
        // A piece is a dark box with a coloured plate on each side that is a
        // side of the cube.
        const parts = [{
            entity: createShapeMesh({ box: [CUBE.piece * 0.94, CUBE.piece * 0.94, CUBE.piece * 0.94] }, materials.piece),
            offset: vec(0, 0, 0)
        }];
        CubeSolver.NORMALS.forEach(function (normal, face) {
            if (home[0] * normal[0] + home[1] * normal[1] + home[2] * normal[2] !== 1) {
                return;
            }
            const size = normal.map(function (value) {
                return value !== 0 ? plate : CUBE.piece * 0.93;
            });
            parts.push({
                entity: createShapeMesh({ box: size }, materials.faces[face]),
                offset: scale(toScene(normal), CUBE.piece * 0.47)
            });
        });
        pieces[home.join()] = parts;
        for (const part of parts) {
            worldEntities.push(part.entity);
        }
    }
    const core = createShapeMesh({ box: [CUBE.piece * 2.8, CUBE.piece * 2.8, CUBE.piece * 2.8] }, materials.piece);
    const shapes = {
        whole: createShapeMesh({ box: [CUBE_SIZE, CUBE_SIZE, CUBE_SIZE] }, materials.shape),
        // The layer and the rest of the cube, for a face on each axis.
        layer: [1, 0, 2].map(function (face) {
            return createShapeMesh({ box: partSize(face, CUBE.piece) }, materials.shape);
        }),
        rest: [1, 0, 2].map(function (face) {
            return createShapeMesh({ box: partSize(face, 2 * CUBE.piece) }, materials.shape);
        })
    };
    worldEntities.push(core, shapes.whole);
    shapes.layer.concat(shapes.rest).forEach(function (entity) {
        worldEntities.push(entity);
    });
    return { pieces: pieces, core: core, shapes: shapes };
}

// Shows the wireframes of the collision shapes that the cube has now.
function showCubeShapes() {
    const shapes = cubeLook.shapes;
    const axis = cube && cube.split ? CubeSolver.NORMALS[cube.split.face].findIndex(function (value) {
        return value !== 0;
    }) : -1;
    shapes.whole.getSceneGraph().isVisible = shapesVisible && !!(cube && cube.whole);
    shapes.layer.forEach(function (entity, index) {
        entity.getSceneGraph().isVisible = shapesVisible && index === axis;
    });
    shapes.rest.forEach(function (entity, index) {
        entity.getSceneGraph().isVisible = shapesVisible && index === axis;
    });
}

// The cube as one rigid body at a place, with all pieces in it.
function createWholeCube(position, rotation) {
    const body = createBody(position, rotation, true);
    const collider = createCollider(body, cubeShape([CUBE_SIZE, CUBE_SIZE, CUBE_SIZE], CUBE.mass));
    for (const piece of cube.pieces) {
        piece.body = body;
        piece.place = scale(toScene(piece.position), CUBE.piece);
        piece.turn = rotations.quaternion(piece.matrix);
    }
    cube.core = { body: body, place: vec(0, 0, 0) };
    cube.whole = { body: body, collider: collider };
    showCubeShapes();
}

function createCube(moves) {
    const pieces = CubeSolver.solvedPieces();
    for (const index of moves) {
        CubeSolver.turnPieces(pieces, Math.floor(index / 3), index % 3 + 1);
    }
    for (const piece of pieces) {
        piece.parts = cubeLook.pieces[piece.home.join()];
    }
    cube = { pieces: pieces, core: null, whole: null, split: null };
    createWholeCube(vec(0, PALM_TOP + CUBE_SIZE / 2 + CUP.drop, 0), identity());
    return cube;
}

// Removing a body removes its colliders and its joints.
function disposeCube() {
    if (!cube) {
        return;
    }
    for (const body of cubeBodies()) {
        world.removeRigidBody(body);
    }
    cube = null;
    showCubeShapes();
}

// The place and attitude of the cube, whether it is one body or two.
function cubePose() {
    if (cube.whole) {
        const position = cube.whole.body.translation();
        return { position: vec(position.x, position.y, position.z), rotation: cube.whole.body.rotation() };
    }
    const rest = cube.split.rest.body;
    return {
        position: subtractVector(rest.translation(), rotateVector(cube.split.restCenter, rest.rotation())),
        rotation: rest.rotation()
    };
}

function cubeBodies() {
    return cube.whole ? [cube.whole.body] : [cube.split.layer.body, cube.split.rest.body];
}

function cubeColliders() {
    return cube.whole ? [cube.whole.collider] : [cube.split.layer.collider, cube.split.rest.collider];
}

// The attitude of the cube as one of the 24: `matrix` takes directions of
// the cube to directions of the world, and `error` (deg) is how far off it is.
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
    const normal = toScene(CubeSolver.NORMALS[face]);
    const whole = cube.whole;
    const linear = whole.body.linvel();
    const angular = whole.body.angvel();
    function part(thickness, center, mass) {
        const body = createBody(addVector(pose.position, rotateVector(center, pose.rotation)), pose.rotation, true);
        const collider = createCollider(body, cubeShape(partSize(face, thickness), mass));
        body.setLinvel(linear, true);
        body.setAngvel(angular, true);
        return { body: body, collider: collider };
    }
    const layerCenter = scale(normal, CUBE.piece);
    const restCenter = scale(normal, -CUBE.piece / 2);
    const layer = part(CUBE.piece, layerCenter, CUBE.mass / 3);
    const rest = part(2 * CUBE.piece, restCenter, CUBE.mass * 2 / 3);
    for (const piece of cube.pieces) {
        const inLayer = CubeSolver.inLayer(piece.position, face);
        piece.body = inLayer ? layer.body : rest.body;
        piece.place = subtractVector(scale(toScene(piece.position), CUBE.piece), inLayer ? layerCenter : restCenter);
    }
    cube.core = { body: rest.body, place: scale(restCenter, -1) };
    // The two parts have the attitude of the cube, so the axis of the hinge
    // is the same in both. A velocity motor with the target 0 and a small
    // largest torque is the dry friction of the layer.
    const joint = world.createImpulseJoint(RAPIER.JointData.revolute(
        scale(restCenter, -1), scale(layerCenter, -1), normal), rest.body, layer.body, true);
    joint.setContactsEnabled(false);
    joint.configureMotorModel(RAPIER.MotorModel.ForceBased);
    setMotor(joint, 0, MECHANISM.friction);
    world.removeRigidBody(whole.body);
    cube.whole = null;
    cube.split = { face: face, normal: normal, layer: layer, rest: rest, layerCenter: layerCenter,
        restCenter: restCenter, joint: joint };
    showCubeShapes();
}

// The rotation of the unlocked layer against the rest of the cube: the
// quarter turns of its face that are nearest (0 to 3, clockwise), and how far
// (deg) the layer is from them.
function layerTurn() {
    const split = cube.split;
    const relative = quaternionMultiply(quaternionInverse(split.rest.body.rotation()), split.layer.body.rotation());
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
    const linear = split.rest.body.linvel();
    const angular = split.rest.body.angvel();
    CubeSolver.turnPieces(cube.pieces, split.face, turn.quarters);
    cube.split = null;
    createWholeCube(pose.position, pose.rotation);
    cube.whole.body.setLinvel(linear, true);
    cube.whole.body.setAngvel(angular, true);
    world.removeRigidBody(split.layer.body);
    world.removeRigidBody(split.rest.body);
    return turn;
}

// The detent of the unlocked layer: a torque about its hinge toward the
// nearest quarter turn, on the layer and, opposite, on the rest.
function applyDetent(dt) {
    const split = cube.split;
    const angle = layerTurn().angle;
    const offset = angle - Math.round(angle / (Math.PI / 2)) * (Math.PI / 2);
    const impulse = scale(rotateVector(split.normal, split.rest.body.rotation()),
        -MECHANISM.detent * Math.sin(4 * offset) * dt);
    split.layer.body.applyTorqueImpulse(impulse, true);
    split.rest.body.applyTorqueImpulse(scale(impulse, -1), true);
}

// The state of the puzzle, read from where its pieces are.
function cubeState() {
    return CubeSolver.fromPieces(cube.pieces);
}

// Where a piece stands in the scene.
function piecePose(piece) {
    const turn = piece.body.rotation();
    return {
        position: addVector(piece.body.translation(), rotateVector(piece.place, turn)),
        rotation: quaternionMultiply(turn, piece.turn)
    };
}

// --- The hand

function createHand() {
    const visuals = [];
    const overlays = [];
    const joints = [];

    // Adds a collision shape to a body, with its wireframe.
    function shapeOn(body, shape) {
        const collider = createCollider(body, shape);
        const entity = createShapeMesh(shape, materials.shape);
        overlays.push({ entity: entity, collider: collider });
        worldEntities.push(entity);
        return collider;
    }

    // Draws a mesh at a place in a body.
    function draw(body, entity, position, rotation) {
        visuals.push({ entity: entity, body: body, position: position || vec(0, 0, 0), rotation: rotation || identity() });
        worldEntities.push(entity);
        return entity;
    }

    // A body with one box as its collision shape and its mesh.
    function box(size, position, rotation, mass, material, group, mask, friction) {
        const shape = { box: size, mass: mass, friction: friction === undefined ? 0.6 : friction, group: group, mask: mask };
        const body = createBody(position, rotation, mass > 0);
        const collider = shapeOn(body, shape);
        draw(body, createShapeMesh(shape, material));
        return { body: body, collider: collider };
    }

    const base = box([BASE.size, BASE.height, BASE.size], vec(0, BASE.height / 2, 0), identity(), 0,
        materials.base, GROUP.world, GROUP.cube);

    // The palm: a disk with the cup on it, one body with nine shapes.
    const palmBody = createBody(vec(0, BASE.height + PALM.height / 2, 0), identity(), true);
    palmBody.setLinearDamping(0);
    palmBody.setAngularDamping(0.2);
    const disk = { cylinder: [PALM.radius, PALM.height], mass: PALM.mass, friction: CUBE.friction,
        group: GROUP.palm, mask: GROUP.cube };
    shapeOn(palmBody, disk);
    draw(palmBody, createShapeMesh(disk, materials.palm));
    const inner = CUBE_SIZE / 2 + CUP.clearance;
    const top = PALM.height / 2;
    // The section of a wall: upright near the floor, leaning back above. The
    // upright part is a box, and the leaning part a box that is turned by
    // the lean.
    const lean = Math.atan2(CUP.leadIn, CUP.height - CUP.straight);
    const slope = Math.hypot(CUP.leadIn, CUP.height - CUP.straight);
    for (let k = 0; k < 4; k++) {
        const turn = axisAngle(AXIS.y, k * Math.PI / 2);
        const parts = [{
            box: [CUP.wall + CUP.leadIn, CUP.straight, CUP.length],
            position: vec(inner + (CUP.wall + CUP.leadIn) / 2, top + CUP.straight / 2, 0),
            rotation: identity()
        }, {
            box: [CUP.wall, slope, CUP.length],
            position: vec(inner + CUP.leadIn / 2 + Math.cos(lean) * CUP.wall / 2,
                top + (CUP.straight + CUP.height) / 2 - Math.sin(lean) * CUP.wall / 2, 0),
            rotation: axisAngle(AXIS.z, -lean)
        }];
        for (const part of parts) {
            const shape = { box: part.box, position: rotateVector(part.position, turn),
                rotation: quaternionMultiply(turn, part.rotation), mass: 0, friction: CUBE.friction,
                group: GROUP.palm, mask: GROUP.cube };
            shapeOn(palmBody, shape);
            draw(palmBody, createShapeMesh(shape, materials.cup), shape.position, shape.rotation);
        }
    }
    const palmJoint = createJoint(base.body, palmBody, vec(0, BASE.height, 0), AXIS.y, false);
    setMotor(palmJoint, 0, PALM.torque);
    joints.push(palmJoint);

    // A link turns in the plane of its finger by an angle from the outward
    // horizontal toward up. `planeAxis` is the axis of that turn in the
    // frame of the finger.
    const planeAxis = rotateVector(AXIS.x, axisAngle(AXIS.z, 0.1)).y > 0 ? AXIS.z : scale(AXIS.z, -1);
    // A cylinder of Rhodonite and of Rapier stands along Y. These turns lay
    // it along the axis of a hinge and along the line of a fingertip.
    const alongHinge = turnFromX(planeAxis);
    const alongLine = [axisAngle(AXIS.z, Math.PI / 2), axisAngle(AXIS.z, -Math.PI / 2)].find(function (turn) {
        return distance(rotateVector(AXIS.y, turn), AXIS.x) < 0.001;
    });
    const open = HandKinematics.inverse(FINGER, REACH.open, REACH.hold);
    const fingers = FINGER_SIDES.map(function (side, index) {
        const outward = toScene([Math.cos(side.azimuth * DEG), 0, Math.sin(side.azimuth * DEG)]);
        let frame = axisAngle(AXIS.y, side.azimuth * DEG);
        if (distance(rotateVector(AXIS.x, frame), outward) > 0.001) {
            frame = axisAngle(AXIS.y, -side.azimuth * DEG);
        }
        const at = function (point) {
            return addVector(scale(outward, point[0]), vec(0, point[1], 0));
        };
        const points = HandKinematics.points(FINGER, open).map(at);
        const directions = [open[0], open[0] + open[1], open[0] + open[1] + open[2]];
        const attitudes = directions.map(function (angle) {
            return quaternionMultiply(frame, axisAngle(planeAxis, angle));
        });
        const lengths = [FINGER.proximal, FINGER.middle, FINGER.tip];
        const sections = [[0.036, 0.052], [0.030, 0.046], [0.040, 0.050]];
        const masses = [0.20, 0.15, 0.12];
        const links = [0, 1, 2].map(function (k) {
            return box([lengths[k], sections[k][0], sections[k][1]],
                addVector(points[k], rotateVector(vec(lengths[k] / 2, 0, 0), attitudes[k])),
                attitudes[k], masses[k], k === 2 ? materials.tip : materials[side.color], GROUP.finger, GROUP.cube);
        });
        // A knuckle at each hinge, for the eye only.
        links.forEach(function (link, k) {
            draw(link.body, createShapeMesh({ cylinder: [sections[k][0] * 0.75, sections[k][1] * 1.15] }, materials.knuckle),
                vec(-lengths[k] / 2, 0, 0), quaternionMultiply(alongHinge, alongLine));
        });
        // The pad: a disk whose axis is the line of the fingertip. It turns
        // on its carrier, which slides out of the fingertip.
        const padHome = addVector(points[2], rotateVector(vec(FINGER.tip + PAD.standoff, 0, 0), attitudes[2]));
        const carrier = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic()
            .setTranslation(padHome.x, padHome.y, padHome.z).setRotation(attitudes[2])
            .setLinearDamping(0.05).setAngularDamping(0.15).setCanSleep(false)
            .setAdditionalMassProperties(CARRIER.mass, vec(0, 0, 0),
                vec(CARRIER.inertia, CARRIER.inertia, CARRIER.inertia), identity()));
        const pad = createBody(padHome, attitudes[2], true);
        const disk = { cylinder: [PAD.radius, PAD.thickness], rotation: alongLine, mass: PAD.mass, friction: PAD.friction,
            group: GROUP.pad, mask: GROUP.cube };
        const padCollider = shapeOn(pad, disk);
        draw(pad, createShapeMesh(disk, materials.pad), vec(0, 0, 0), alongLine);
        // A mark on the pad shows how it turns.
        draw(pad, createShapeMesh({ box: [PAD.thickness * 1.1, PAD.radius * 0.8, 0.008] }, materials.mark),
            vec(0, PAD.radius * 0.5, 0));

        const hingeAxis = rotateVector(planeAxis, frame);
        const parents = [base, links[0], links[1]];
        const fingerJoints = FINGER_JOINTS.map(function (spec, k) {
            const parent = parents[k];
            const child = links[k];
            // The base does not turn with the finger, so its side of the first
            // hinge is given in the frame of the finger.
            const offset = k === 0 ? frame : identity();
            const joint = createJoint(parent.body, child.body, points[k], hingeAxis, false);
            // The hinge of Rapier counts from where the finger stands now.
            joint.setLimits(spec.min * DEG - open[k], spec.max * DEG - open[k]);
            setMotor(joint, 0, spec.torque);
            joints.push(joint);
            return { spec: spec, joint: joint, parent: parent.body, child: child.body, offset: offset,
                command: open[k], commandRate: 0 };
        });
        // The pad slides along the line of the fingertip and turns about it.
        const line = rotateVector(AXIS.x, attitudes[2]);
        const slideJoint = createJoint(links[2].body, carrier, padHome, line, true);
        slideJoint.setLimits(0, PAD.travel);
        setMotor(slideJoint, 0, OPEN_FORCE);
        const rollJoint = createJoint(carrier, pad, padHome, line, false);
        setMotor(rollJoint, 0, PAD.rollTorque);
        joints.push(slideJoint, rollJoint);
        return {
            index: index, name: side.name, azimuth: side.azimuth, outward: outward, frame: frame,
            links: links.map(function (link) { return link.body; }), carrier: carrier, pad: pad, padCollider: padCollider,
            joints: fingerJoints, slideJoint: slideJoint, rollJoint: rollJoint,
            padHome: localPoint(links[2].body, padHome),
            // The wrist point: where it is sent, and the motion that takes it there.
            reach: { r: REACH.open, y: REACH.hold }, motion: null,
            closing: false, contact: false, lastContactTick: -100000,
            slide: 0, slideRate: 0,
            // The turn of the pad (rad, counted over whole turns).
            roll: 0, lastRoll: 0, rollCommand: 0, rollRate: 0, rollMotion: null
        };
    });
    return {
        base: base.body, palm: palmBody, palmJoint: palmJoint, planeAxis: planeAxis,
        // The turn of the palm (rad, counted over whole turns).
        palmAngle: 0, lastPalmAngle: 0, palmCommand: 0, palmRate: 0, palmMotion: null,
        fingers: fingers, joints: joints, visuals: visuals, overlays: overlays
    };
}

function getJointAngle(joint) {
    const parent = quaternionMultiply(joint.parent.rotation(), joint.offset);
    return twist(quaternionMultiply(quaternionInverse(parent), joint.child.rotation()), hand.planeAxis);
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
    return subtractVector(localPoint(finger.links[2], finger.pad.translation()), finger.padHome).x;
}

// The middle of the face of a pad.
function padFace(finger) {
    return addVector(finger.pad.translation(), rotateVector(vec(PAD.thickness / 2, 0, 0), finger.pad.rotation()));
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

// A pad touches the cube while it pushes on it. Rapier reports the push of
// the step before.
function updateContacts() {
    for (const finger of hand.fingers) {
        if (cubeColliders().some(function (collider) { return pushing(finger.padCollider, collider); })) {
            finger.lastContactTick = physicsTicks - 1;
        }
    }
}

function updateHandMotors(dt) {
    updateContacts();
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
            const velocity = clamp(joint.commandRate + JOINT_GAIN * (joint.command - getJointAngle(joint)),
                -JOINT_MAX_SPEED, JOINT_MAX_SPEED);
            setMotor(joint.joint, velocity, joint.spec.torque);
        });
        const slide = padSlide(finger);
        finger.slideRate = (slide - finger.slide) / dt;
        finger.slide = slide;
        finger.contact = physicsTicks - finger.lastContactTick <= CONTACT_HOLD_TICKS;
        // The turn of the pad against its fingertip, counted on.
        const angle = twist(quaternionMultiply(quaternionInverse(finger.links[2].rotation()), finger.pad.rotation()),
            AXIS.x);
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
        setMotor(finger.rollJoint, clamp(finger.rollRate + PAD.rollGain * (finger.rollCommand - finger.roll),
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
        const bias = squeezing ? clamp(CENTER_STIFFNESS * offset + CENTER_DAMPING * rate,
            -0.8 * gripForce, 0.8 * gripForce) : 0;
        pair.forEach(function (finger, side) {
            const sign = side === 0 ? -1 : 1;
            setMotor(finger.slideJoint, finger.closing ? PAD.speed : -PAD.speed,
                finger.closing ? gripForce + sign * bias : OPEN_FORCE);
        });
    }
    const angle = twist(hand.palm.rotation(), AXIS.y);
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
    setMotor(hand.palmJoint, clamp(hand.palmRate + PALM.gain * (hand.palmCommand - hand.palmAngle),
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
        const axis = AXIS[axisName];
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
    const inverse = rotations.snap(quaternionInverse(rotations.quaternion(after))).matrix;
    const inWorld = multiplyMatrix(multiplyMatrix(after, turn), inverse);
    list.push({ type: 'turn', face: face, quarters: quarters, angle: rotations.angle(inWorld, AXIS.y) });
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
        const axis = AXIS[action.axis];
        for (const finger of pinchPair(action.axis)) {
            // The pad turns about the line of its fingertip, which points at
            // the axis of the hand: for one finger of the pair that is the
            // axis of the roll, for the other its opposite.
            const line = rotateVector(AXIS.x, finger.links[2].rotation());
            rollPad(finger, action.angle * Math.sign(dot(line, axis)),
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
    const middle = scale(addVector(padFace(pair[0]), padFace(pair[1])), 0.5);
    return distance(middle, cubePose().position);
}

function cubeSpeed() {
    return Math.max.apply(null, cubeBodies().map(function (body) {
        const velocity = body.linvel();
        return Math.hypot(velocity.x, velocity.y, velocity.z);
    }));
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
        const axis = rotateVector(split.normal, split.rest.body.rotation());
        context.layerSpeed = dot(axis, subtractVector(split.layer.body.angvel(), split.rest.body.angvel())) / DEG;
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
    syncVisuals();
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

// Rapier keeps the contact points of two shapes from step to step, with the
// distances and the direction that it found first, and it looks again only
// when they have moved far against each other. That is too coarse for a cup
// with a clearance of 1.5 mm: the cube came to rest on contacts that were no
// longer there, 12 mm above the floor of the cup, or sank into the palm. The
// sample therefore tells Rapier before every step that the shape of the cube
// has changed, to the size that it has, and Rapier finds the contacts of the
// cube anew. Every contact of this sample is a contact of the cube.
function refreshContacts() {
    if (!cube) {
        return;
    }
    for (const collider of cubeColliders()) {
        collider.setHalfExtents(collider.halfExtents());
    }
}

// One step of the physics, after the motors have their commands.
function stepWorld() {
    refreshContacts();
    world.step();
    physicsTicks++;
}

function stepPhysics(dt) {
    if (paused) {
        return;
    }
    control(dt);
    stepWorld();
}

// --- The scene

// A material of a colour. The colours of this sample are those that the
// screen shows in the Babylon.js sample; Rhodonite takes the colour of a
// material as linear light and would show them pale.
function paint(hex, options) {
    const result = createMaterial(app.engine, hex, options);
    const value = Number.parseInt(hex.replace('#', ''), 16);
    const linear = [value >> 16, value >> 8, value].map(function (part) {
        const level = (part & 255) / 255;
        return level <= 0.04045 ? level / 12.92 : Math.pow((level + 0.055) / 1.055, 2.4);
    });
    result.setParameter('baseColorFactor', Rn.Vector4.fromCopy4(linear[0], linear[1], linear[2], 1));
    return result;
}

function createMaterials() {
    Object.assign(materials, {
        floor: paint('#e2e8f0'),
        grid: paint('#bac7d8', { lighting: false }),
        // The wireframes of the physics shapes, as in the other samples of
        // this stack.
        shape: createMaterial(app.engine, '#ff2bd6', { wireframe: true }),
        base: paint('#48576b'),
        palm: paint('#65758c'),
        cup: paint('#8091a7'),
        tip: paint('#8091a7'),
        knuckle: paint('#48576b'),
        pad: paint('#f0b429'),
        mark: paint('#7a5a12'),
        piece: paint(PIECE_COLOR),
        faces: FACE_COLORS.map(function (hex) { return paint(hex); })
    });
    for (const side of FINGER_SIDES) {
        materials[side.color] = materials[side.color] || paint(side.color);
    }
}

// The lights and the camera. The camera turns about the hand, as the arc
// camera of the Babylon.js sample does.
function createStage() {
    // A light of Rhodonite shines along -Z; its angles turn it about X, then
    // about Y. The sun shines down from the front left, as in the Babylon.js
    // sample, and two weaker lights from the right and from behind stand in
    // for the light of its sky.
    const lights = LIGHTS.map(function (entry) {
        const light = Rn.createLightEntity(app.engine);
        light.getLight().type = Rn.LightType.Directional;
        light.getLight().color = Rn.Vector3.fromCopy3(entry.color[0], entry.color[1], entry.color[2]);
        light.getLight().intensity = entry.intensity;
        light.eulerAngles = Rn.Vector3.fromCopy3(entry.angles[0] * DEG, entry.angles[1] * DEG, 0);
        return light;
    });
    const camera = Rn.createCameraEntity(app.engine, true);
    camera.getCamera().zNear = 0.02;
    camera.getCamera().zFar = 100;
    camera.getCamera().setFovyAndChangeFocalLength(CAMERA.fov / DEG);
    const target = toScene(CAMERA.target);
    let alpha = CAMERA.alpha;
    let beta = CAMERA.beta;
    let radius = CAMERA.radius;
    let position = target;
    let dragging = false;
    let previousX = 0;
    let previousY = 0;
    function updateCamera() {
        // The angles are those of the left-handed frame.
        const offset = toScene([radius * Math.cos(alpha) * Math.sin(beta), radius * Math.cos(beta),
            radius * Math.sin(alpha) * Math.sin(beta)]);
        position = addVector(target, offset);
        const direction = normalizeVector(scale(offset, -1));
        camera.position = Rn.Vector3.fromCopy3(position.x, position.y, position.z);
        camera.getCamera().direction = Rn.Vector3.fromCopy3(direction.x, direction.y, direction.z);
        camera.getCamera().up = Rn.Vector3.fromCopy3(0, 1, 0);
    }
    function resize() {
        resizeApp(app, canvas);
        const bounds = canvas.parentElement.getBoundingClientRect();
        camera.getCamera().aspect = Math.max(0.1, bounds.width / Math.max(1, bounds.height));
    }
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
        alpha -= (event.clientX - previousX) * 0.006;
        beta = clamp(beta - (event.clientY - previousY) * 0.004, 0.05, CAMERA.lowest);
        previousX = event.clientX;
        previousY = event.clientY;
        updateCamera();
    });
    canvas.addEventListener('pointerup', function () { dragging = false; });
    canvas.addEventListener('pointercancel', function () { dragging = false; });
    canvas.addEventListener('wheel', function (event) {
        event.preventDefault();
        radius = clamp(radius * Math.exp(event.deltaY * 0.001), CAMERA.nearest, CAMERA.farthest);
        updateCamera();
    }, { passive: false });
    const observer = new ResizeObserver(resize);
    observer.observe(canvas.parentElement);
    updateCamera();
    resize();
    return {
        lights: lights, camera: camera, observer: observer,
        // Where the camera is, in the scene.
        position: function () { return position; },
        resetCamera: function () {
            alpha = CAMERA.alpha;
            beta = CAMERA.beta;
            radius = CAMERA.radius;
            updateCamera();
        }
    };
}

// The floor and its grid of half metres are drawn once. The floor is a
// collision shape, so it has a wireframe too.
function createStaticScene() {
    const floor = { box: [6, 0.10, 6] };
    const mesh = createShapeMesh(floor, materials.floor);
    floorOverlay = createShapeMesh(floor, materials.shape);
    for (const entity of [mesh, floorOverlay]) {
        setEntityPose(entity, vec(0, -0.05, 0), identity());
        staticEntities.push(entity);
    }
    for (let i = -6; i <= 6; i++) {
        const along = createShapeMesh({ box: [0.002, 0.002, 6] }, materials.grid);
        setEntityPose(along, vec(i / 2, 0.001, 0), identity());
        const across = createShapeMesh({ box: [6, 0.002, 0.002] }, materials.grid);
        setEntityPose(across, vec(0, 0.001, i / 2), identity());
        staticEntities.push(along, across);
    }
}

function createPhysicsWorld() {
    world = new RAPIER.World({ x: 0, y: GRAVITY, z: 0 });
    world.timestep = TIME_STEP;
    world.integrationParameters.numSolverIterations = SOLVER.iterations;
    world.integrationParameters.numInternalPgsIterations = SOLVER.pgsIterations;
    world.integrationParameters.contact_natural_frequency = SOLVER.contactFrequency;
    world.integrationParameters.normalizedPredictionDistance = SOLVER.prediction;
    const floor = createBody(vec(0, -0.05, 0), identity(), false);
    createCollider(floor, { box: [6, 0.10, 6], friction: 0.8, group: GROUP.world, mask: GROUP.cube });
    worldEntities = [];
    hand = createHand();
    cubeLook = createCubeLook();
    cube = null;
    stats = null;
    task = null;
    refreshEntities(app, staticEntities.concat(worldEntities));
}

function syncVisuals() {
    if (!hand) {
        return;
    }
    for (const visual of hand.visuals) {
        drawInBody(visual.entity, visual.body, visual.position, visual.rotation);
    }
    for (const overlay of hand.overlays) {
        setEntityPose(overlay.entity, overlay.collider.translation(), overlay.collider.rotation());
    }
    if (!cube) {
        return;
    }
    for (const piece of cube.pieces) {
        const pose = piecePose(piece);
        for (const part of piece.parts) {
            setEntityPose(part.entity, addVector(pose.position, rotateVector(part.offset, pose.rotation)), pose.rotation);
        }
    }
    drawInBody(cubeLook.core, cube.core.body, cube.core.place, identity());
    const shapes = cubeLook.shapes;
    if (cube.whole) {
        setEntityPose(shapes.whole, cube.whole.collider.translation(), cube.whole.collider.rotation());
    } else {
        const axis = CubeSolver.NORMALS[cube.split.face].findIndex(function (value) { return value !== 0; });
        setEntityPose(shapes.layer[axis], cube.split.layer.collider.translation(), cube.split.layer.collider.rotation());
        setEntityPose(shapes.rest[axis], cube.split.rest.collider.translation(), cube.split.rest.collider.rotation());
    }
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
    stepWorld();
    syncVisuals();
    updateReadouts();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const overlay of hand.overlays) {
        overlay.entity.getSceneGraph().isVisible = visible;
    }
    floorOverlay.getSceneGraph().isVisible = visible;
    showCubeShapes();
    document.getElementById('shapes').checked = visible;
}

function disposeWorld() {
    disposeEntities(app.engine, worldEntities);
    world?.free();
    world = null;
    hand = null;
    cube = null;
    cubeLook = null;
}

function resetSimulation() {
    disposeWorld();
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    randomSeed = 20261202;
    loop.reset();
    stage.resetCamera();
    createPhysicsWorld();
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

// What Rapier and the render pass of Rhodonite hold.
function counts() {
    return {
        bodies: world.bodies.len(),
        colliders: world.colliders.len(),
        joints: world.impulseJoints.len(),
        renderEntities: app.renderPass.entities.length,
        entities: staticEntities.length + worldEntities.length
    };
}

// For the tests and the browser console.
window.sample = {
    TIME_STEP, DEG, GRAVITY, CUBE, CUBE_SIZE, MECHANISM, BASE, PALM, PALM_TOP, CUP, FINGER, FINGER_JOINTS,
    FINGER_SIDES, PAD, CARRIER, PAD_REACH, GRIP_FORCE, OPEN_FORCE, REACH, SECONDS, SEATED, GROUP, SOLVER,
    SCENARIOS, SCRAMBLES, DEFAULTS, DEMO_HOLD_SECONDS, CAMERA, FACE_COLORS, AXIS,
    RHODONITE_VERSION, RAPIER_VERSION, RAPIER_URL, RAPIER, Rn, CubeSolver, CubeTask, HandKinematics,
    get app() { return app; },
    get stage() { return stage; },
    get world() { return world; },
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
    get renderer() { return app.renderer; },
    toScene, fromScene, matrixOf, applyMatrix, rotateVector, quaternionMultiply, quaternionInverse, angleBetween, twist,
    cubePose, cubeBodies, cubeColliders, cubeAttitude, cubeState, cubeSeated, faceToward, piecePose, stickerFace,
    layerTurn, planMove, beginMove, planSolution, resetPuzzle,
    fingerAngles, wristPoint, fingerReady, moveFinger, padSlide, padFace, getJointAngle,
    setDemo, setPaused, setPhysicsShapes, resetSimulation, updateReadouts, counts, stepOnce,
    advanceFixed(seconds, inspect) {
        for (let index = 0; index < Math.round(seconds / TIME_STEP); index++) {
            stepPhysics(TIME_STEP);
            if (inspect && inspect(index) === true) {
                break;
            }
        }
        syncVisuals();
        updateReadouts();
    },
    advanceFrame(milliseconds) {
        const wasRunning = loop.running;
        loop.start();
        loop.advance(milliseconds / 1000);
        if (!wasRunning) {
            loop.stop();
        }
        syncVisuals();
        updateReadouts();
    },
    // Draws a frame now. Rhodonite places its entities when it draws.
    draw() {
        syncVisuals();
        updateReadouts();
        render(app);
    },
    stopLoop() {
        manualMode = true;
        loop.stop();
    },
    startLoop() {
        manualMode = false;
        loop.start();
    }
};

async function init() {
    await loadRapier();
    app = await createApp(canvas, new URLSearchParams(location.search).get('renderer') || 'auto');
    stage = createStage();
    rotations = createRotations();
    CubeSolver.prepare();
    createMaterials();
    createStaticScene();
    createPhysicsWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    setupControls();
    app.engine.startRenderLoop(function (time) {
        if (lastFrameTime === 0) {
            lastFrameTime = time;
        }
        const delta = Math.min((time - lastFrameTime) / 1000, 0.1);
        lastFrameTime = time;
        if (!manualMode) {
            loop.advance(delta);
        }
        syncVisuals();
        updateReadouts();
        render(app);
    });
    document.getElementById('status').textContent = app.renderer + ' | Rhodonite ' + RHODONITE_VERSION +
        ' | Rapier ' + RAPIER_VERSION + ' | Physics: 240 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
