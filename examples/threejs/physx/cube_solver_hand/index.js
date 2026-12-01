import { THREE, TIME_STEP, DEG, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage,
    ShapeViewer, material, syncObject, disposeObject, objectCount, leftHandedView, setMassProperties, bodyPose,
    bodyVelocity, pointFromLeftHanded, rotationFromLeftHanded, axisFromLeftHanded, pointToLeftHanded,
    rotationToLeftHanded } from '../physx-common.js';

const GRAVITY = 9.81;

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
// by the torque-limited PhysX velocity drive (rad/s).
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
// PhysX has no joint that slides and turns about one line. A carrier slides
// in the fingertip, and the pad turns on the carrier. It has no shape; this
// is its mass (kg) and the edge (m) of the cube that gives its inertia.
const CARRIER = { mass: 0.005, size: 0.02 };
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
// Contact offset (m) of the pads, the cube and the palm: a touch is reported
// within the sum of two offsets.
const CONTACT_OFFSET = 0.002;
// Position and velocity iterations of the solver for the hand and the cube,
// those of the gripper samples. With the default 4 and 1 the two fingers that
// carry the cube stop short of the height of the lift, and every move fails;
// with 16 and 4 the hand solves cubes.
const SOLVER_ITERATIONS = [32, 8];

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

const canvas = document.getElementById('c');
let stage;
// Where the camera stands and looks when the page starts.
let startView;
let world;
let group;
let viewer;
let hand;
let floor;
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

// The hand and the puzzle are described in the left-handed frame of the
// Babylon.js sample: X to the right, Y up and Z away from the viewer, which
// is also the frame of cube_solver.js. Points, attitudes and axes are
// mirrored where they meet PhysX and three.js (see physx-common.js), so the
// picture is the same and a face turns the same way round.
function rotate(vector, quaternion) {
    const result = new LeftHanded.Vector3();
    vector.rotateByQuaternionToRef(quaternion, result);
    return result;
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

// The angle (deg) between two attitudes. PhysX keeps a quaternion in single
// precision, a little off the length 1; without the division that alone
// would read as up to 0.04 deg.
function angleBetween(a, b) {
    const cosine = Math.abs(LeftHanded.Quaternion.Dot(a, b)) /
        Math.sqrt(LeftHanded.Quaternion.Dot(a, a) * LeftHanded.Quaternion.Dot(b, b));
    return 2 * Math.acos(Math.min(1, cosine)) / DEG;
}

// --- The 24 attitudes of a cube
//
// cube_solver.js writes a rotation as a matrix of whole numbers, and the
// sample as a quaternion. This list pairs them, so the sample never has to say
// which way round a rotation goes: it compares numbers.

// The matrix of a quaternion, row-major: column k is the image of axis k.
function matrixOf(quaternion) {
    const x = rotate(LeftHanded.Axis.X, quaternion);
    const y = rotate(LeftHanded.Axis.Y, quaternion);
    const z = rotate(LeftHanded.Axis.Z, quaternion);
    return [x.x, y.x, z.x, x.y, y.y, z.y, x.z, y.z, z.z].map(Math.round);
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
    const quarter = [LeftHanded.Axis.X, LeftHanded.Axis.Y, LeftHanded.Axis.Z].map(function (axis) {
        return LeftHanded.Quaternion.RotationAxis(axis, Math.PI / 2);
    });
    const list = [LeftHanded.Quaternion.Identity()];
    const byMatrix = {};
    byMatrix[matrixOf(list[0]).join()] = list[0];
    for (let i = 0; i < list.length; i++) {
        for (const turn of quarter) {
            const next = turn.multiply(list[i]);
            next.normalize();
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
                if (Math.abs(LeftHanded.Quaternion.Dot(entry, quaternion)) > Math.abs(LeftHanded.Quaternion.Dot(best, quaternion))) {
                    best = entry;
                }
            }
            return { quaternion: best, matrix: matrixOf(best), error: angleBetween(best, quaternion) };
        },
        // The angle (rad) about `axis` of the rotation with this matrix, in
        // the sense of LeftHanded.Quaternion.RotationAxis: one of 0, +-90,
        // 180 deg.
        angle: function (matrix, axis) {
            for (const angle of [0, Math.PI / 2, -Math.PI / 2, Math.PI]) {
                if (matrixOf(LeftHanded.Quaternion.RotationAxis(axis, angle)).join() === matrix.join()) {
                    return angle;
                }
            }
            return null;
        }
    };
}

// The frame of a joint in the scene: X along `x`, and Y as near to `y` as a
// right angle to X allows.
function basis(x, y) {
    const first = x.clone().normalize();
    const second = y.clone().addScaledVector(first, -y.dot(first)).normalize();
    return new THREE.Quaternion().setFromRotationMatrix(
        new THREE.Matrix4().makeBasis(first, second, first.clone().cross(second)));
}

// The linear and angular velocity (m/s, rad/s) of a free body in the scene.
function bodyMotion(body) {
    const linear = bodyVelocity(body);
    const angular = body.actor.getAngularVelocity();
    return { linear: linear, angular: new THREE.Vector3(angular.x, angular.y, angular.z) };
}

function setBodyMotion(body, motion) {
    const PhysX = world.PhysX;
    const value = new PhysX.PxVec3(motion.linear.x, motion.linear.y, motion.linear.z);
    body.actor.setLinearVelocity(value);
    value.x = motion.angular.x;
    value.y = motion.angular.y;
    value.z = motion.angular.z;
    body.actor.setAngularVelocity(value);
    PhysX.destroy(value);
}

// The angular velocity (rad/s) of a free body in the left-handed frame.
function angularVelocity(body) {
    const angular = body.actor.getAngularVelocity();
    return new LeftHanded.Vector3(-angular.x, -angular.y, angular.z);
}

// --- The cube

function vector(list) {
    return new LeftHanded.Vector3(list[0], list[1], list[2]);
}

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

// A free box at a place: the cube, or one of its two parts. `object` carries
// the meshes of its pieces.
function cubeBody(name, size, position, rotation, mass) {
    const body = world.addDynamic(name, pointFromLeftHanded(position), rotationFromLeftHanded(rotation), mass,
        [{ type: 'box', size: size, friction: CUBE.friction, group: GROUP.cube,
            mask: GROUP.world | GROUP.palm | GROUP.pad | GROUP.finger, report: true, contactOffset: CONTACT_OFFSET }],
        [0.05, 0.15]);
    body.actor.setSolverIterationCounts(SOLVER_ITERATIONS[0], SOLVER_ITERATIONS[1]);
    const object = new THREE.Group();
    group.add(object);
    syncObject(body.actor, object);
    if (shapesVisible) {
        viewer.show(body);
    }
    return { body: body, mesh: leftHandedView(body), object: object };
}

// The cube as one rigid body at a place, with all pieces as its children.
function createWholeCube(position, rotation) {
    const whole = cubeBody('cube', [CUBE_SIZE, CUBE_SIZE, CUBE_SIZE], position, rotation, CUBE.mass);
    for (const piece of cube.pieces) {
        whole.object.add(piece.mesh);
        piece.mesh.position.copy(pointFromLeftHanded(vector(piece.position).scale(CUBE.piece)));
        piece.mesh.quaternion.copy(rotationFromLeftHanded(rotations.quaternion(piece.matrix)));
    }
    whole.object.add(cube.core);
    cube.core.position.set(0, 0, 0);
    cube.whole = whole;
}

function createCube(moves) {
    const pieces = CubeSolver.solvedPieces();
    for (const index of moves) {
        CubeSolver.turnPieces(pieces, Math.floor(index / 3), index % 3 + 1);
    }
    const dark = new THREE.Color(PIECE_COLOR);
    const colors = FACE_COLORS.map(function (hex) { return new THREE.Color(hex); });
    const look = material('#ffffff');
    look.vertexColors = true;
    look.specular.setScalar(0.12);
    for (const piece of pieces) {
        const home = piece.home;
        const geometry = new THREE.BoxGeometry(CUBE.piece * 0.94, CUBE.piece * 0.94, CUBE.piece * 0.94);
        // A side of the box has the colour of the face that its normal points
        // at in the left-handed frame of the puzzle, if the piece has a
        // sticker there.
        const normals = geometry.getAttribute('normal');
        const tint = [];
        for (let index = 0; index < normals.count; index++) {
            const direction = pointToLeftHanded(new THREE.Vector3().fromBufferAttribute(normals, index))
                .asArray().map(Math.round);
            const face = CubeSolver.NORMALS.findIndex(function (normal) { return normal.join() === direction.join(); });
            const color = home[0] * direction[0] + home[1] * direction[1] + home[2] * direction[2] === 1
                ? colors[face] : dark;
            tint.push(color.r, color.g, color.b);
        }
        geometry.setAttribute('color', new THREE.Float32BufferAttribute(tint, 3));
        piece.mesh = new THREE.Mesh(geometry, look);
        piece.mesh.name = 'piece' + home.join('');
        piece.mesh.castShadow = true;
    }
    const core = new THREE.Mesh(new THREE.BoxGeometry(CUBE.piece * 2.8, CUBE.piece * 2.8, CUBE.piece * 2.8),
        material(PIECE_COLOR));
    cube = { pieces: pieces, material: look, core: core, whole: null, split: null };
    createWholeCube(new LeftHanded.Vector3(0, PALM_TOP + CUBE_SIZE / 2, 0), LeftHanded.Quaternion.Identity());
    return cube;
}

function disposeBody(part) {
    viewer.hide(part.body);
    world.removeBody(part.body);
    group.remove(part.object);
}

function disposeCube() {
    if (!cube) {
        return;
    }
    for (const piece of cube.pieces) {
        piece.mesh.removeFromParent();
        piece.mesh.geometry.dispose();
    }
    cube.core.removeFromParent();
    disposeObject(cube.core);
    if (cube.split) {
        world.removeJoint(cube.split.joint);
        disposeBody(cube.split.layer);
        disposeBody(cube.split.rest);
    }
    if (cube.whole) {
        disposeBody(cube.whole);
    }
    cube.material.dispose();
    cube = null;
}

// The place and attitude of the cube, whether it is one body or two.
function cubePose() {
    if (cube.whole) {
        return { position: cube.whole.mesh.position, rotation: cube.whole.mesh.rotationQuaternion };
    }
    const rest = cube.split.rest.mesh;
    const rotation = rest.rotationQuaternion;
    return { position: rest.position.subtract(rotate(cube.split.restCenter, rotation)), rotation: rotation };
}

function cubeBodies() {
    return cube.whole ? [cube.whole.body] : [cube.split.layer.body, cube.split.rest.body];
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
    const PhysX = world.PhysX;
    const pose = cubePose();
    const face = faceToward([0, -1, 0]);
    const normal = vector(CubeSolver.NORMALS[face]);
    const whole = cube.whole;
    const motion = bodyMotion(whole.body);
    function part(name, thickness, center, mass) {
        const size = [0, 1, 2].map(function (axis) {
            return CubeSolver.NORMALS[face][axis] !== 0 ? thickness : CUBE_SIZE;
        });
        const result = cubeBody(name, size, pose.position.add(rotate(center, pose.rotation)), pose.rotation, mass);
        setBodyMotion(result.body, motion);
        return result;
    }
    const layerCenter = normal.scale(CUBE.piece);
    const restCenter = normal.scale(-CUBE.piece / 2);
    const layer = part('cube-layer', CUBE.piece, layerCenter, CUBE.mass / 3);
    const rest = part('cube-rest', 2 * CUBE.piece, restCenter, CUBE.mass * 2 / 3);
    for (const piece of cube.pieces) {
        const inLayer = CubeSolver.inLayer(piece.position, face);
        (inLayer ? layer : rest).object.add(piece.mesh);
        piece.mesh.position.copy(pointFromLeftHanded(
            vector(piece.position).scale(CUBE.piece).subtract(inLayer ? layerCenter : restCenter)));
    }
    rest.object.add(cube.core);
    cube.core.position.copy(pointFromLeftHanded(restCenter.scale(-1)));
    // The hinge: a D6 joint of PhysX through the middle of the cube that is
    // free about its X axis, the normal of the face.
    const perpendicular = vector(CubeSolver.NORMALS[(face + 1) % 3]);
    const joint = world.addD6Joint(rest.body, layer.body, pointFromLeftHanded(pose.position),
        basis(pointFromLeftHanded(rotate(normal, pose.rotation)), pointFromLeftHanded(rotate(perpendicular, pose.rotation))),
        ['eTWIST']);
    // A velocity drive with the target 0 and a small largest torque is the
    // dry friction of the layer. PhysX takes the limit of a joint drive as an
    // impulse per step.
    const drive = new PhysX.PxD6JointDrive();
    drive.stiffness = 0;
    drive.damping = 1e6;
    drive.forceLimit = MECHANISM.friction * TIME_STEP;
    joint.setDrive(PhysX.PxD6DriveEnum.eTWIST, drive);
    PhysX.destroy(drive);
    disposeBody(whole);
    cube.whole = null;
    cube.split = { face: face, normal: normal, layer: layer, rest: rest, layerCenter: layerCenter,
        restCenter: restCenter, joint: joint };
}

// The rotation of the unlocked layer against the rest of the cube: the
// quarter turns of its face that are nearest (0 to 3, clockwise), and how far
// (deg) the layer is from them.
function layerTurn() {
    const split = cube.split;
    const relative = split.rest.mesh.rotationQuaternion.conjugate().multiply(split.layer.mesh.rotationQuaternion);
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
    const motion = bodyMotion(split.rest.body);
    CubeSolver.turnPieces(cube.pieces, split.face, turn.quarters);
    cube.split = null;
    createWholeCube(pose.position, pose.rotation);
    setBodyMotion(cube.whole.body, motion);
    world.removeJoint(split.joint);
    disposeBody(split.layer);
    disposeBody(split.rest);
    return turn;
}

// The detent of the unlocked layer: a torque about its hinge toward the
// nearest quarter turn, on the layer and, opposite, on the rest.
function applyDetent(dt) {
    const PhysX = world.PhysX;
    const split = cube.split;
    const angle = layerTurn().angle;
    const offset = angle - Math.round(angle / (Math.PI / 2)) * (Math.PI / 2);
    const impulse = axisFromLeftHanded(rotate(split.normal, split.rest.mesh.rotationQuaternion))
        .multiplyScalar(-MECHANISM.detent * Math.sin(4 * offset) * dt);
    const value = new PhysX.PxVec3(impulse.x, impulse.y, impulse.z);
    split.layer.body.actor.addTorque(value, PhysX.PxForceModeEnum.eIMPULSE, true);
    value.x = -impulse.x;
    value.y = -impulse.y;
    value.z = -impulse.z;
    split.rest.body.actor.addTorque(value, PhysX.PxForceModeEnum.eIMPULSE, true);
    PhysX.destroy(value);
}

// The state of the puzzle, read from where its pieces are.
function cubeState() {
    return CubeSolver.fromPieces(cube.pieces);
}

// --- The hand

// The frames of a hinge in its two links: through `pivot`, with their X axis
// along `axis` (both in the scene, at the build pose). The child was built
// turned by `build` (rad) about the axis from where the joint angle is 0, so
// the joint position of PhysX is the joint angle. The frames come from a
// basis: Articulation.revolute finds them with setFromUnitVectors, which has
// no single answer for an axis along -X, the axis of the pads and of two of
// the fingers.
function hingeFrames(parent, child, pivot, axis, build) {
    const frame = basis(axis, Math.abs(axis.y) < 0.9 ? new THREE.Vector3(0, 1, 0) : new THREE.Vector3(1, 0, 0));
    const local = function (link, rotation) {
        const inverse = link.rotation.clone().invert();
        return { position: pivot.clone().sub(link.position).applyQuaternion(inverse), rotation: inverse.multiply(rotation) };
    };
    const back = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -build);
    return { parent: local(parent, frame.clone().multiply(back)), child: local(child, frame) };
}

// The hand is one articulation of PhysX: the base is its fixed root, and the
// palm, the links of the fingers, the carriers and the pads are its links.
// Every joint is driven by a velocity drive with a torque or force limit.
function createHand() {
    const PhysX = world.PhysX;
    const articulation = new Articulation(world, SOLVER_ITERATIONS);
    const meshes = [];
    const identity = LeftHanded.Quaternion.Identity();
    const revolute = PhysX.PxArticulationJointTypeEnum.eREVOLUTE;
    const twistAxis = PhysX.PxArticulationAxisEnum.eTWIST;

    function addMesh(body, geometry, color) {
        const mesh = new THREE.Mesh(geometry, material(color));
        mesh.castShadow = true;
        group.add(mesh);
        meshes.push({ body: body, mesh: mesh });
        return mesh;
    }

    function box(name, parent, size, position, rotation, mass, color, groupBit) {
        const body = articulation.addLink(name, parent, pointFromLeftHanded(position), rotationFromLeftHanded(rotation), mass,
            [{ type: 'box', size: size, friction: 0.6, group: groupBit, mask: GROUP.cube }]);
        const mesh = addMesh(body, new THREE.BoxGeometry(size[0], size[1], size[2]), color);
        return { body: body, mesh: mesh };
    }

    // The base is the fixed root of the articulation: its mass does not matter.
    const base = box('base', null, [BASE.size, BASE.height, BASE.size], new LeftHanded.Vector3(0, BASE.height / 2, 0),
        identity, 20, '#48576b', GROUP.world);
    base.mesh.receiveShadow = true;

    // The palm: a disk with the cup on it, one link with nine shapes. The
    // shapes of physx-common.js are boxes and hulls of cylinders, so a wall
    // of the cup is two boxes: an upright one near the floor, and above it
    // one that leans back. Their inner faces are those of the wall.
    const surface = { friction: CUBE.friction, group: GROUP.palm, mask: GROUP.cube, contactOffset: CONTACT_OFFSET };
    const palmShapes = [Object.assign({ type: 'cylinder', radius: PALM.radius, height: PALM.height, segments: 16 }, surface)];
    const inner = CUBE_SIZE / 2 + CUP.clearance;
    const top = PALM.height / 2;
    const lean = Math.atan2(CUP.leadIn, CUP.height - CUP.straight);
    const tilt = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), -lean);
    const leaning = [CUP.wall * Math.cos(lean), Math.hypot(CUP.leadIn, CUP.height - CUP.straight), CUP.length];
    const quarterTurns = [0, 1, 2, 3].map(function (k) {
        return new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), k * Math.PI / 2);
    });
    for (const turn of quarterTurns) {
        palmShapes.push(Object.assign({ type: 'box', size: [CUP.leadIn + CUP.wall, CUP.straight, CUP.length],
            offset: new THREE.Vector3(inner + (CUP.leadIn + CUP.wall) / 2, top + CUP.straight / 2, 0).applyQuaternion(turn),
            rotation: turn }, surface));
        // The inner face of the leaning box runs from the top of the upright
        // one, at `inner`, to the top of the wall, `leadIn` farther out.
        palmShapes.push(Object.assign({ type: 'box', size: leaning,
            offset: new THREE.Vector3(inner + CUP.leadIn / 2, top + (CUP.straight + CUP.height) / 2, 0)
                .add(new THREE.Vector3(leaning[0] / 2, 0, 0).applyQuaternion(tilt)).applyQuaternion(turn),
            rotation: turn.clone().multiply(tilt) }, surface));
    }
    const palmBody = articulation.addLink('palm', base.body,
        pointFromLeftHanded(new LeftHanded.Vector3(0, BASE.height + PALM.height / 2, 0)), new THREE.Quaternion(),
        null, palmShapes, [0, 0.2]);
    setMassProperties(palmBody, PALM.mass, new THREE.Vector3(PALM.radius * PALM.radius / 4, PALM.radius * PALM.radius / 2,
        PALM.radius * PALM.radius / 4).multiplyScalar(PALM.mass));
    const palmMesh = addMesh(palmBody, new THREE.CylinderGeometry(PALM.radius, PALM.radius, PALM.height, 48), '#65758c');
    const wallMaterial = material('#8091a7');
    for (const turn of quarterTurns) {
        const wall = new THREE.Mesh(new THREE.BoxGeometry(CUP.wall + CUP.leadIn, CUP.height, CUP.length), wallMaterial);
        wall.position.set(inner + (CUP.wall + CUP.leadIn) / 2, top + CUP.height / 2, 0).applyQuaternion(turn);
        wall.quaternion.copy(turn);
        wall.castShadow = true;
        palmMesh.add(wall);
    }
    // The palm turns about the Y axis of the left-handed frame, any number of
    // turns.
    const palmFrames = hingeFrames(base.body, palmBody, pointFromLeftHanded(new LeftHanded.Vector3(0, BASE.height, 0)),
        axisFromLeftHanded(LeftHanded.Axis.Y), 0);
    const palmRecord = articulation.framedJoint(palmBody, revolute, twistAxis, palmFrames.parent, palmFrames.child,
        null, null, PALM.torque, 0);

    // A link turns in the plane of its finger by an angle from the outward
    // horizontal toward up. `planeAxis` is the axis of that turn in the
    // frame of the finger.
    const planeAxis = rotate(LeftHanded.Axis.X, LeftHanded.Quaternion.RotationAxis(LeftHanded.Axis.Z, 0.1)).y > 0
        ? LeftHanded.Axis.Z.clone() : LeftHanded.Axis.Z.scale(-1);
    const open = HandKinematics.inverse(FINGER, REACH.open, REACH.hold);
    const knuckleMaterial = material('#48576b');
    const markMaterial = material('#7a5a12');
    const square = PAD.radius * PAD.radius;
    const fingers = FINGER_SIDES.map(function (side, index) {
        const outward = new LeftHanded.Vector3(Math.cos(side.azimuth * DEG), 0, Math.sin(side.azimuth * DEG));
        let frame = LeftHanded.Quaternion.RotationAxis(LeftHanded.Axis.Y, side.azimuth * DEG);
        if (LeftHanded.Vector3.Distance(rotate(LeftHanded.Axis.X, frame), outward) > 0.001) {
            frame = LeftHanded.Quaternion.RotationAxis(LeftHanded.Axis.Y, -side.azimuth * DEG);
        }
        const at = function (point) {
            return outward.scale(point[0]).add(new LeftHanded.Vector3(0, point[1], 0));
        };
        const points = HandKinematics.points(FINGER, open).map(at);
        const directions = [open[0], open[0] + open[1], open[0] + open[1] + open[2]];
        const attitudes = directions.map(function (angle) {
            return frame.multiply(LeftHanded.Quaternion.RotationAxis(planeAxis, angle));
        });
        const lengths = [FINGER.proximal, FINGER.middle, FINGER.tip];
        const sections = [[0.036, 0.052], [0.030, 0.046], [0.040, 0.050]];
        const masses = [0.20, 0.15, 0.12];
        const hingeAxis = axisFromLeftHanded(rotate(planeAxis, frame));
        const links = [];
        const joints = FINGER_JOINTS.map(function (spec, k) {
            const parent = k === 0 ? base : links[k - 1];
            const link = box('finger-' + side.name + '-link-' + (k + 1), parent.body, [lengths[k], sections[k][0], sections[k][1]],
                points[k].add(rotate(new LeftHanded.Vector3(lengths[k] / 2, 0, 0), attitudes[k])),
                attitudes[k], masses[k], k === 2 ? '#8091a7' : side.color, GROUP.finger);
            links.push(link);
            // A knuckle at each hinge, for the eye only.
            const knuckle = new THREE.Mesh(new THREE.CylinderGeometry(sections[k][0] * 0.75, sections[k][0] * 0.75,
                sections[k][1] * 1.15, 24), knuckleMaterial);
            knuckle.position.set(-lengths[k] / 2, 0, 0);
            knuckle.rotation.x = Math.PI / 2;
            knuckle.castShadow = true;
            link.mesh.add(knuckle);
            const frames = hingeFrames(parent.body, link.body, pointFromLeftHanded(points[k]), hingeAxis, open[k]);
            const record = articulation.framedJoint(link.body, revolute, twistAxis, frames.parent, frames.child,
                spec.min * DEG, spec.max * DEG, spec.torque, open[k]);
            return { spec: spec, record: record, command: open[k], commandRate: 0 };
        });
        // The carrier slides along the line of the fingertip, which points at
        // the axis of the hand.
        const tip = attitudes[2];
        const line = rotate(LeftHanded.Axis.X, tip);
        const padHome = points[2].add(line.scale(FINGER.tip + PAD.standoff));
        const carrier = articulation.addLink('finger-' + side.name + '-carrier', links[2].body, pointFromLeftHanded(padHome),
            rotationFromLeftHanded(tip), null, []);
        setMassProperties(carrier, CARRIER.mass, new THREE.Vector3(1, 1, 1).multiplyScalar(
            CARRIER.mass * CARRIER.size * CARRIER.size / 6));
        const slideRecord = articulation.prismatic(carrier, pointFromLeftHanded(line),
            { min: 0, max: PAD.travel, force: OPEN_FORCE }, 0);
        // The pad: a disk whose axis is the line of the fingertip. It turns
        // on the carrier about that line, any number of turns.
        const padBody = articulation.addLink('finger-' + side.name + '-pad', carrier, pointFromLeftHanded(padHome),
            rotationFromLeftHanded(tip), null,
            [{ type: 'cylinder', radius: PAD.radius, height: PAD.thickness, segments: 16,
                rotation: new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI / 2),
                friction: PAD.friction, group: GROUP.pad, mask: GROUP.cube, report: true, contactOffset: CONTACT_OFFSET }]);
        setMassProperties(padBody, PAD.mass, new THREE.Vector3(square / 2, (3 * square + PAD.thickness * PAD.thickness) / 12,
            (3 * square + PAD.thickness * PAD.thickness) / 12).multiplyScalar(PAD.mass));
        const padMesh = addMesh(padBody, new THREE.CylinderGeometry(PAD.radius, PAD.radius, PAD.thickness, 16)
            .rotateZ(Math.PI / 2), '#f0b429');
        // A mark on the pad shows how it turns.
        const mark = new THREE.Mesh(new THREE.BoxGeometry(PAD.thickness * 1.1, PAD.radius * 0.8, 0.008), markMaterial);
        mark.position.set(0, PAD.radius * 0.5, 0);
        padMesh.add(mark);
        const rollFrames = hingeFrames(carrier, padBody, pointFromLeftHanded(padHome), axisFromLeftHanded(line), 0);
        const rollRecord = articulation.framedJoint(padBody, revolute, twistAxis, rollFrames.parent, rollFrames.child,
            null, null, PAD.rollTorque, 0);
        return {
            index: index, name: side.name, azimuth: side.azimuth, outward: outward, frame: frame,
            links: links.map(function (link) { return leftHandedView(link.body); }),
            pad: leftHandedView(padBody), padBody: padBody, joints: joints,
            slideRecord: slideRecord, rollRecord: rollRecord,
            // The wrist point: where it is sent, and the motion that takes it there.
            reach: { r: REACH.open, y: REACH.hold }, motion: null,
            closing: false, contact: false, lastContactTick: -100000,
            slide: 0, slideRate: 0,
            // The turn of the pad (rad, counted over whole turns).
            roll: 0, lastRoll: 0, rollCommand: 0, rollRate: 0, rollMotion: null
        };
    });
    articulation.finish();
    // PhysX has put every link where the joint positions put it. A link that
    // is not where it was built has a joint with the wrong frames or sign.
    for (const body of articulation.links) {
        const pose = bodyPose(body);
        if (pose.position.distanceTo(body.position) > 1e-4 || pose.rotation.angleTo(body.rotation) > 0.01) {
            throw new Error('The joint of ' + body.name + ' does not fit the pose of its link.');
        }
    }
    return {
        articulation: articulation, palmRecord: palmRecord,
        // The turn of the palm (rad, counted over whole turns).
        palmAngle: 0, lastPalmAngle: 0, palmCommand: 0, palmRate: 0, palmMotion: null,
        fingers: fingers, meshes: meshes,
        // The links that have a shape: all but the carriers.
        bodies: articulation.links.filter(function (body) { return body.shapes.length > 0; })
    };
}

function getJointAngle(joint) {
    return Articulation.angle(joint.record) * DEG;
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
    return Articulation.position(finger.slideRecord);
}

// The middle of the face of a pad.
function padFace(finger) {
    return finger.pad.position.add(rotate(new LeftHanded.Vector3(PAD.thickness / 2, 0, 0), finger.pad.rotationQuaternion));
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
            Articulation.setVelocity(joint.record, clamp(
                joint.commandRate + JOINT_GAIN * (joint.command - getJointAngle(joint)),
                -JOINT_MAX_SPEED, JOINT_MAX_SPEED));
        });
        const slide = padSlide(finger);
        finger.slideRate = (slide - finger.slide) / dt;
        finger.slide = slide;
        finger.contact = physicsTicks - finger.lastContactTick <= CONTACT_HOLD_TICKS;
        // The turn of the pad against its fingertip, counted on.
        const angle = Articulation.position(finger.rollRecord);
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
        Articulation.setVelocity(finger.rollRecord, clamp(
            finger.rollRate + PAD.rollGain * (finger.rollCommand - finger.roll), -PAD.rollSpeed, PAD.rollSpeed));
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
            Articulation.setTorque(finger.slideRecord, finger.closing ? gripForce + sign * bias : OPEN_FORCE);
            Articulation.setVelocity(finger.slideRecord, finger.closing ? PAD.speed : -PAD.speed);
        });
    }
    const angle = Articulation.position(hand.palmRecord);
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
    Articulation.setVelocity(hand.palmRecord, clamp(
        hand.palmRate + PALM.gain * (hand.palmCommand - hand.palmAngle), -PALM.speed, PALM.speed));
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
        const axis = axisName === 'x' ? LeftHanded.Axis.X : LeftHanded.Axis.Z;
        const angle = [Math.PI / 2, -Math.PI / 2, Math.PI].find(function (candidate) {
            const turned = applyMatrix(matrixOf(LeftHanded.Quaternion.RotationAxis(axis, candidate)), toward);
            return turned[1] === -1;
        });
        after = multiplyMatrix(matrixOf(LeftHanded.Quaternion.RotationAxis(axis, angle)), attitude);
        list.push({ type: 'flip', axis: axisName, angle: angle, attitude: after, face: face });
    }
    // The turn of the layer in the world: about Y, one way or the other.
    let turn = [1, 0, 0, 0, 1, 0, 0, 0, 1];
    for (let k = 0; k < quarters; k++) {
        turn = multiplyMatrix(CubeSolver.TURNS[face], turn);
    }
    const inverse = rotations.snap(rotations.quaternion(after).conjugate()).matrix;
    const world = multiplyMatrix(multiplyMatrix(after, turn), inverse);
    list.push({ type: 'turn', face: face, quarters: quarters, angle: rotations.angle(world, LeftHanded.Axis.Y) });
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
        const axis = action.axis === 'x' ? LeftHanded.Axis.X : LeftHanded.Axis.Z;
        for (const finger of pinchPair(action.axis)) {
            // The pad turns about the line of its fingertip, which points at
            // the axis of the hand: for one finger of the pair that is the
            // axis of the roll, for the other its opposite.
            const line = rotate(LeftHanded.Axis.X, finger.links[2].rotationQuaternion);
            rollPad(finger, action.angle * Math.sign(LeftHanded.Vector3.Dot(line, axis)),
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
    const middle = padFace(pair[0]).add(padFace(pair[1])).scale(0.5);
    return LeftHanded.Vector3.Distance(middle, cubePose().position);
}

function cubeSpeed() {
    return Math.max.apply(null, cubeBodies().map(function (body) { return bodyVelocity(body).length(); }));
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
        const axis = rotate(split.normal, split.rest.mesh.rotationQuaternion);
        context.layerSpeed = LeftHanded.Vector3.Dot(axis, angularVelocity(split.layer.body)
            .subtract(angularVelocity(split.rest.body))) / DEG;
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

function createWorld() {
    world = new PhysicsWorld(-GRAVITY);
    group = new THREE.Group();
    stage.scene.add(group);
    // The grid of the stage has a line every metre. The hand is small, so
    // this grid has a line every half metre, as in the Babylon.js sample. It
    // is drawn in pieces of half a metre: the camera stands close to the
    // floor, and a software renderer that drops a line with one end behind
    // the camera then drops only the pieces there.
    const points = [];
    for (let i = -6; i <= 6; i += 0.5) {
        for (let j = -6; j < 6; j += 0.5) {
            points.push(i, 0.002, j, i, 0.002, j + 0.5, j, 0.002, i, j + 0.5, 0.002, i);
        }
    }
    const gridGeometry = new THREE.BufferGeometry();
    gridGeometry.setAttribute('position', new THREE.Float32BufferAttribute(points, 3));
    group.add(new THREE.LineSegments(gridGeometry, new THREE.LineBasicMaterial({ color: 0xbac7d8 })));
    hand = createHand();
    floor = world.addStatic('floor', new THREE.Vector3(0, -0.05, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [12, 0.10, 12], friction: 0.8, group: GROUP.world, mask: GROUP.cube }]);
    viewer = new ShapeViewer(stage.scene);
    cube = null;
    stats = null;
    // Contact events of a pad with the cube refresh a tick stamp. The contact
    // flag follows from it once per physics step, with a short hold so that
    // solver noise cannot make it chatter.
    world.onContact(function (body, other, events) {
        if (!cube || (!events.found && !events.persists) || !cubeBodies().includes(other)) {
            return;
        }
        for (const finger of hand.fingers) {
            if (body === finger.padBody) {
                finger.lastContactTick = physicsTicks;
            }
        }
    });
    world.before.push(control);
    world.after.push(function () { physicsTicks++; });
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
    world.enabled = !paused;
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

// Advances the simulation by one physics tick while paused.
function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    world.step();
    updateReadouts();
}

function physicsBodies() {
    return hand.bodies.concat([floor], cube ? cubeBodies() : []);
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const body of physicsBodies()) {
        if (visible) {
            viewer.show(body);
        } else {
            viewer.hide(body);
        }
    }
}

// Puts the pieces of the cube where its body is, or its two bodies are.
function syncCube() {
    for (const part of cube.whole ? [cube.whole] : [cube.split.layer, cube.split.rest]) {
        syncObject(part.body.actor, part.object);
    }
}

function draw() {
    for (const entry of hand.meshes) {
        syncObject(entry.body.actor, entry.mesh);
    }
    if (cube) {
        syncCube();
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
    disposeCube();
    viewer.dispose();
    stage.scene.remove(group);
    disposeObject(group);
    world.release();
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    randomSeed = 20261202;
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
    draw();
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

// The state and functions that tests/threejs-physx/cube_solver_hand.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    GRAVITY: GRAVITY,
    CUBE: CUBE,
    CUBE_SIZE: CUBE_SIZE,
    MECHANISM: MECHANISM,
    PALM_TOP: PALM_TOP,
    CUP: CUP,
    FINGER: FINGER,
    FINGER_JOINTS: FINGER_JOINTS,
    REACH: REACH,
    SECONDS: SECONDS,
    SCENARIOS: SCENARIOS,
    DEFAULTS: DEFAULTS,
    get stage() { return stage; },
    get world() { return world; },
    get hand() { return hand; },
    get cube() { return cube; },
    get task() { return task; },
    get rotations() { return rotations; },
    get stats() { return stats; },
    get plan() { return plan; },
    get solving() { return solving; },
    get autoDemo() { return autoDemo; },
    get paused() { return paused; },
    get message() { return message; },
    get physicsTicks() { return physicsTicks; },
    get scrambleKey() { return scrambleKey; },
    get scenario() { return scenario; },
    get shapesVisible() { return shapesVisible; },
    rotate: rotate,
    angleBetween: angleBetween,
    stickerFace: stickerFace,
    cubePose: cubePose,
    cubeBodies: cubeBodies,
    cubeAttitude: cubeAttitude,
    cubeState: cubeState,
    cubeSeated: cubeSeated,
    faceToward: faceToward,
    unlockBottomLayer: unlockBottomLayer,
    layerTurn: layerTurn,
    fingerAngles: fingerAngles,
    wristPoint: wristPoint,
    moveFinger: moveFinger,
    fingerReady: fingerReady,
    planMove: planMove,
    beginMove: beginMove,
    setDemo: setDemo,
    setPhysicsShapes: setPhysicsShapes,
    resetSimulation: resetSimulation,
    updateReadouts: updateReadouts,
    startLoop: startLoop,
    stopLoop: stopLoop,
    advanceFrame: function (milliseconds) { world.advance(milliseconds); },
    draw: draw,
    physicsBodies: physicsBodies,
    // Where the mesh of a piece is drawn, in the left-handed frame.
    piecePose: function (piece) {
        syncCube();
        piece.mesh.updateWorldMatrix(true, false);
        const position = new THREE.Vector3();
        const rotation = new THREE.Quaternion();
        piece.mesh.matrixWorld.decompose(position, rotation, new THREE.Vector3());
        return { position: pointToLeftHanded(position), rotation: rotationToLeftHanded(rotation) };
    },
    // Where a ray between two left-handed points first meets the collision
    // shapes of the palm, or null.
    raycastPalm: function (from, to) {
        const hit = world.raycast(pointFromLeftHanded(from), pointFromLeftHanded(to),
            function (body) { return body.name === 'palm'; });
        return hit ? pointToLeftHanded(hit.point) : null;
    },
    // Where the camera shows a left-handed point in the view that the page
    // starts with: x to the right and y up, from -1 to 1, and the distance
    // from the camera (m).
    onScreen: function (point) {
        const camera = stage.camera.clone();
        camera.position.copy(startView.position);
        camera.lookAt(startView.target);
        camera.updateMatrixWorld();
        const scenePoint = pointFromLeftHanded(point);
        const shown = scenePoint.clone().project(camera);
        return { x: shown.x, y: shown.y, distance: scenePoint.distanceTo(camera.position) };
    },
    // The face whose colour the drawn cube shows to a viewer who stands in
    // the left-handed direction `from` of its middle, or -1 for no sticker.
    shownFace: function (from) {
        syncCube();
        stage.scene.updateMatrixWorld();
        const middle = pointFromLeftHanded(cubePose().position);
        const eye = middle.clone().add(pointFromLeftHanded(from));
        const hit = new THREE.Raycaster(eye, middle.clone().sub(eye).normalize()).intersectObjects(
            cube.pieces.map(function (piece) { return piece.mesh; }))[0];
        const shown = new THREE.Color().fromBufferAttribute(hit.object.geometry.getAttribute('color'), hit.face.a);
        return FACE_COLORS.findIndex(function (hex) {
            const color = new THREE.Color(hex);
            return Math.abs(color.r - shown.r) + Math.abs(color.g - shown.g) + Math.abs(color.b - shown.b) < 0.01;
        });
    },
    // The size (m) of the wireframe that the viewer draws for a body, and of
    // the box that PhysX puts around its collision shapes.
    shapeSizes: function (body) {
        viewer.update();
        const drawn = viewer.entries.get(body);
        drawn.updateMatrixWorld(true);
        const bounds = body.actor.getWorldBounds(1);
        return { drawn: new THREE.Box3().setFromObject(drawn, true).getSize(new THREE.Vector3()).toArray(),
            shape: [bounds.maximum.x - bounds.minimum.x, bounds.maximum.y - bounds.minimum.y,
                bounds.maximum.z - bounds.minimum.z] };
    },
    // PhysX shapes and joints, bodies, three.js meshes and lines, and wireframes.
    counts: function () {
        return [shapeCount(), world.scene.getNbConstraints(), physicsBodies().length, objectCount(stage.scene),
            viewer.entries.size];
    },
    // Geometries and textures that the renderer holds for what it has drawn.
    drawn: function () {
        return [stage.renderer.info.memory.geometries, stage.renderer.info.memory.textures];
    }
};

async function init() {
    // A narrow view from farther away: the hand is small, and a wide view
    // from close by would bend it.
    stage = createStage(canvas, { alpha: -Math.PI / 2 - 0.6, beta: 1.2, radius: 1.6, minDistance: 0.8, maxDistance: 8,
        target: pointFromLeftHanded(new LeftHanded.Vector3(0, 0.24, 0)) });
    stage.camera.fov = 0.6 / DEG;
    stage.camera.near = 0.02;
    stage.camera.updateProjectionMatrix();
    startView = { position: stage.camera.position.clone(), target: stage.controls.target.clone() };
    // The shadow map of the stage covers its whole floor. Here it covers the
    // hand, so the shadows of the fingers keep their shape.
    const shadow = stage.sun.shadow.camera;
    shadow.left = -1.5;
    shadow.right = 1.5;
    shadow.bottom = -1.5;
    shadow.top = 1.5;
    shadow.updateProjectionMatrix();
    await loadPhysX();
    const gl = stage.renderer.getContext();
    document.getElementById('status').textContent = (gl instanceof WebGL2RenderingContext ? 'WebGL 2' : 'WebGL 1') +
        ' | PhysX ' + physxVersion() + ' | Physics: 240 Hz';
    rotations = createRotations();
    CubeSolver.prepare();
    createWorld();
    setupControls();
    document.getElementById('controls').disabled = false;
    startLoop();
}

init().catch(reportError);
