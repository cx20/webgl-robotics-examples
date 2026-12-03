import * as pc from 'playcanvas';
import {
    AMMO_URLS, PLAYCANVAS_VERSION, FixedStepLoop, alignFromY, configurePhysics, createApp,
    createShapeOverlay, destroyEntity, destroyMaterial, loadAmmo, material, sliderForceLimit,
    useTwoFrictionDirections
} from '../ammo-common.js?v=20261202b';

// The kinematics, the moves, the programs and the left-handed math are
// classic scripts of the page: ScaraKinematics, ScaraTrajectory, ScaraTask,
// ScaraPrograms and LeftHanded. Everything in this file that the panel shows
// or the programs use is in the left-handed frame of the Babylon.js sample;
// points, forces and turns are mirrored (Z negated) only where they meet
// PlayCanvas and Ammo.
const V3 = LeftHanded.Vector3;
const Quat = LeftHanded.Quaternion;
const Scalar = LeftHanded.Scalar;
const Axis = LeftHanded.Axis;

const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const GRAVITY = 9.81;
// Joint servo: velocity command = command rate + gain * position error,
// executed by the Bullet motor of the joint inside the effort of the joint. A
// motor may run this much faster than the speed of its joint to catch up.
const JOINT_GAIN = 20;
const SPEED_MARGIN = 1.3;
// The tool counts as arrived when the move has ended, every joint is this
// near to its command (deg, m) and the tool point is this slow (m/s).
const READY = { angle: 0.25, stroke: 0.0015, speed: 0.02 };

// Heights of the joints above the floor (m): the shoulder on top of the
// pedestal, the elbow on top of the upper arm, and the middle of the forearm,
// where the stroke starts.
const HEIGHTS = { shoulder: 0.70, elbow: 0.78, stroke: 0.82 };
const PEDESTAL = { plate: 0.44, plateHeight: 0.04, radius: 0.11 };
// The collision box of an arm link reaches past both joint axes.
const UPPER = { length: 0.56, thickness: 0.08, width: 0.14, mass: 3 };
const FOREARM = { length: 0.45, thickness: 0.08, width: 0.12, mass: 2.2 };
// The quill slides through the end of the forearm. The tool turns at its
// lower end, `below` the point where the stroke starts.
const QUILL = { radius: 0.018, length: 0.42, center: 0.07, below: 0.14, mass: 0.7 };
// The tool: a plate, a stem and a suction cup. Its face is the tool point.
const TOOL = { plate: { length: 0.18, thickness: 0.02, width: 0.05, mass: 0.22 },
    stem: { radius: 0.009, mass: 0.03 }, cup: { radius: 0.02, height: 0.025, mass: 0.05 }, length: 0.115 };
const CUP_FRICTION = 0.9;
const PART_FRICTION = 0.9;
// Bullet multiplies the frictions of two bodies, where Havok takes the
// smaller one. A part has the friction 1 here, so a contact with a part has
// the friction of the other body: 0.9 with the cup, 0.8 with the table and
// its plates, 0.6 with the arm, the values of the Babylon.js sample.
const BULLET_FRICTION = { part: 1, cup: CUP_FRICTION, link: 0.6, slab: 0.8, floor: 0.8 };
// The cup is a prism of 16 sides, as the hull of the Babylon.js sample: 8
// boxes, each from one side to the opposite one. A Bullet cylinder touches a
// flat face at one point per step and collects its contact points over
// several steps; the cube of the Cube Solver Hand crept on such cylinders.
const CUP_SIDES = 16;
// The Bullet solver: iterations for the chain of four joints and the parts
// on the cup; friction in both directions of a contact, and split impulse.
// The PTP stage carries its parts with a slip of 0.005 mm with 50
// iterations and 0.002 mm with 100; the quill sags 0.13 mm with 100.
// `warmStarting` is the share of the impulses of a contact from the last step
// that Bullet applies first (0.85 in Ammo). With 0.85 the first part of the
// standard cycle turned on the cup by 0.33 to 0.69 deg in Auto Demo and was
// put down up to 0.94 deg off; with 1 it turned by 0.03 to 0.10 deg.
const SOLVER = { iterations: 100, warmStarting: 1 };

// Vacuum: the force that holds a part is pressure * cup area * efficiency.
// It builds up with a time constant (s) once the cup has sealed.
const VACUUM = { pressure: 5, minPressure: 0, maxPressure: 15, efficiency: 0.9, rise: 0.03 };
// The cup seals on a part whose face is this near (m) and this parallel
// (deg), and the seal breaks beyond the second pair of values. The cup has to
// lie on the face with all of its rim, give or take `rim` (m). Below a gap of
// `contact` (m) the part lies on the cup (see sealMetrics()).
const SEAL = { gap: 0.007, tilt: 5, breakGap: 0.010, breakTilt: 12, rim: 0.002, contact: 0.0005 };
// A part that was let go counts as at rest below these speeds (m/s, rad/s).
const REST = { speed: 0.02, turn: 0.3 };
// Collision groups.
const GROUP = { world: 1, table: 2, part: 4, tool: 8, arm: 16 };
const PART_COLORS = ['#d64b4b', '#e89538', '#d8b52a', '#20a69a', '#387ace', '#7356c5'];
const FORM_COLORS = { '1': '#387ace', '-1': '#e89538' };
// Auto Demo waits this long after a stage, and after a failure.
const DEMO_PAUSE_SECONDS = 1;
const DEMO_FAILURE_SECONDS = 3;
// The readouts keep the errors of this many parts that were put down last.
const PLACEMENTS_KEPT = 24;
const HOME_JOINTS = ScaraKinematics.inverse(ScaraPrograms.HOME, ScaraKinematics.RIGHTY).joints;
// The camera of the Babylon.js sample (alpha 0.55, beta 1.0, radius 1.6,
// target (0.38, 0.58, 0), field of view 0.8 rad), mirrored: it looks from the
// same side at the same robot.
const BABYLON_CAMERA = { alpha: 0.55, beta: 1.0, radius: 1.6, target: [0.38, 0.58, 0], fov: 0.8 };
const VIEW = {
    target: [BABYLON_CAMERA.target[0], BABYLON_CAMERA.target[1], -BABYLON_CAMERA.target[2]],
    yaw: Math.atan2(Math.cos(BABYLON_CAMERA.alpha), -Math.sin(BABYLON_CAMERA.alpha)) / DEG,
    elevation: 90 - BABYLON_CAMERA.beta / DEG,
    distance: BABYLON_CAMERA.radius,
    fov: BABYLON_CAMERA.fov / DEG,
    // The limits of the Babylon.js camera: radius 0.8 to 8, beta up to pi / 2.02.
    nearest: 0.8, farthest: 8, lowest: 90 - 90 / 1.01, highest: 89.4
};

const canvas = document.getElementById('c');
const materials = {};
let app;
let device;
let camera;
let orbit;
let worldRoot;
let loop;
let resizeObserver;
let physicsUsed = false;
// The page does not step the physics by itself: after an error, and while a
// test steps it.
let manualMode = false;
// Ammo vectors for the forces of the vacuum, made once.
let ammoForce;
let ammoPoint;
let floor;
let robot;
let cell;
let parts;
let task;
let stats;
let commandTrail;
let physicalTrail;
let reachLines;
let physicsTicks = 0;
let autoDemo = false;
let paused = false;
let shapesVisible = true;
// The stage of the Auto Demo that runs or ran last, and the time to the next.
let demoStage = -1;
let demoWait = 0;
// The program that runs or ran last: a stage, or a manual one.
let programName = '';
let message = '';
// The move in progress: { plan, elapsed }.
let trajectory = null;
let lastToolPoint = null;
let toolSpeed = 0;
let vacuum;
// Where the carried part lay in the frame of the tool when it was lifted.
let carryAnchor = null;
// Marks of the running program.
let marks;

if (Math.abs(HEIGHTS.stroke - QUILL.below - TOOL.length - ScaraKinematics.geometry.toolHeight) > 1e-9) {
    throw new Error('The heights of the arm do not agree with ScaraKinematics.');
}

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    manualMode = true;
    if (loop) {
        loop.stop();
    }
}

// --- The left-handed frame of the sample and the frame of PlayCanvas

function toPcVector(vector) {
    return new pc.Vec3(vector.x, vector.y, -vector.z);
}

function toPcQuaternion(quaternion) {
    return new pc.Quat(-quaternion.x, -quaternion.y, quaternion.z, quaternion.w);
}

function rotate(vector, quaternion) {
    const result = new V3();
    vector.rotateByQuaternionToRef(quaternion, result);
    return result;
}

// A frame is { position, rotation } in the left-handed frame.
function localPoint(frame, point) {
    return rotate(point.subtract(frame.position), frame.rotation.conjugate());
}

function worldPoint(frame, local) {
    return frame.position.add(rotate(local, frame.rotation));
}

// The rotation of a body that is turned by `degrees` in the plan view of
// ScaraKinematics: counter-clockwise seen from above, from X toward Z. In the
// left-handed frame that is a turn about the axis that points down.
function yawRotation(degrees) {
    return Quat.RotationAxis(Axis.Y, -degrees * DEG);
}

// Yaw (deg) of a body that stands upright.
function yawOf(quaternion) {
    const axis = rotate(Axis.X, quaternion);
    return Math.atan2(axis.z, axis.x) / DEG;
}

// Where Bullet has a body: its centre of mass and its rotation, in the
// left-handed frame. The entities follow the bodies after every step.
function bodyPose(entity) {
    const transform = entity.rigidbody.body.getWorldTransform();
    const origin = transform.getOrigin();
    const rotation = transform.getRotation();
    return {
        position: new V3(origin.x(), origin.y(), -origin.z()),
        rotation: new Quat(-rotation.x(), -rotation.y(), rotation.z(), rotation.w())
    };
}

// The frame of a body as the Babylon.js sample has it: that of its mesh. Only
// the tool has its centre of mass elsewhere, below the middle of its plate.
function frameOf(entity) {
    const pose = bodyPose(entity);
    return {
        position: pose.position.subtract(rotate(entity.centerOffset, pose.rotation)),
        rotation: pose.rotation
    };
}

function speedsOf(entity) {
    const body = entity.rigidbody.body;
    const linear = body.getLinearVelocity();
    const linearSpeed = Math.hypot(linear.x(), linear.y(), linear.z());
    const angular = body.getAngularVelocity();
    return { linear: linearSpeed, angular: Math.hypot(angular.x(), angular.y(), angular.z()) };
}

// A force (N) at a point of the world, for one step.
function applyForceAt(entity, force, point) {
    const body = entity.rigidbody.body;
    const offset = point.subtract(bodyPose(entity).position);
    ammoForce.setValue(force.x, force.y, -force.z);
    ammoPoint.setValue(offset.x, offset.y, -offset.z);
    body.activate();
    body.applyForce(ammoForce, ammoPoint);
}

// --- Bodies

// Moments of inertia for a mass of 1: of a box of `size`, or of a cylinder
// of the diameter size[0] and the height size[1] along Y.
function unitInertia(type, size) {
    const x = size[0] * size[0];
    const y = size[1] * size[1];
    const z = size[2] * size[2];
    return type === 'cylinder'
        ? [(3 * x / 4 + y) / 12, x / 8, (3 * x / 4 + y) / 12]
        : [(y + z) / 12, (x + z) / 12, (x + y) / 12];
}

// Bullet takes the moments of inertia for the mass of the body. A body that
// moves is never put to sleep.
function setMassProperties(entity, mass, inertia) {
    const body = entity.rigidbody.body;
    const moments = new Ammo.btVector3(mass * inertia[0], mass * inertia[1], mass * inertia[2]);
    body.setMassProps(mass, moments);
    body.updateInertiaTensor();
    Ammo.destroy(moments);
    body.setActivationState(4);
}

function colorMaterial(hex) {
    const key = 'color' + hex;
    if (!materials[key]) {
        materials[key] = material(device, hex);
    }
    return materials[key];
}

// One colour without lighting: lines and trails.
function lineMaterial(hex) {
    const key = 'line' + hex;
    if (!materials[key]) {
        materials[key] = material(device, hex, { wireframe: true });
        materials[key].cull = pc.CULLFACE_NONE;
        materials[key].update();
    }
    return materials[key];
}

// A body in the making: an entity at a place of the left-handed frame. The
// entity keeps the scale 1; its meshes and shapes are entities below it.
function startBody(name, position, rotation) {
    const entity = new pc.Entity(name);
    entity.setPosition(toPcVector(position));
    entity.setRotation(toPcQuaternion(rotation));
    entity.shapes = [];
    entity.centerOffset = V3.Zero();
    worldRoot.addChild(entity);
    return entity;
}

// A mesh that is only drawn: a 'box' of `size`, or a 'cylinder' of the
// diameter size[0] and the height size[1] along Y, at a place of its parent.
function decorate(parent, name, type, look, position, size) {
    const entity = new pc.Entity(name);
    entity.addComponent('render', { type: type, material: look });
    entity.setLocalPosition(toPcVector(position));
    entity.setLocalScale(size[0], size[1], size[2]);
    parent.addChild(entity);
    return entity;
}

// A collision shape on `holder` (the body, or an entity below it) and its
// white wireframe.
function addShape(body, holder, type, size) {
    holder.addComponent('collision', type === 'cylinder'
        ? { type: 'cylinder', radius: size[0] / 2, height: size[1], axis: 1 }
        : { type: 'box', halfExtents: new pc.Vec3(size[0] / 2, size[1] / 2, size[2] / 2) });
    const shape = createShapeOverlay(app, holder, {
        name: holder.name + '-shape', type: type, scale: new pc.Vec3(size[0], size[1], size[2]),
        material: materials.shape
    });
    shape.enabled = shapesVisible;
    body.shapes.push(shape);
    return shape;
}

function makeRigid(body, options) {
    body.addComponent('rigidbody', {
        type: options.mass > 0 ? 'dynamic' : 'static', mass: options.mass, friction: options.friction,
        restitution: 0, linearDamping: 0.05, angularDamping: 0.1, group: options.group, mask: options.mask
    });
    if (options.mass > 0) {
        setMassProperties(body, options.mass, options.inertia);
    }
    return body;
}

// A body of one box or cylinder, with a mesh of its size.
function simpleBody(name, type, size, position, rotation, options) {
    const body = startBody(name, position, rotation);
    body.mesh = decorate(body, name + '-mesh', type, colorMaterial(options.color), V3.Zero(), size);
    body.size = size.slice();
    addShape(body, body, type, size);
    return makeRigid(body, Object.assign({ inertia: unitInertia(type, size) }, options));
}

// Joint positions to the frames of the links, in the left-handed frame.
function armFrames(positions) {
    const pose = ScaraKinematics.forward(positions);
    return {
        upper: yawRotation(positions[0]),
        forearm: yawRotation(positions[0] + positions[1]),
        tool: yawRotation(pose.yaw),
        shoulder: new V3(0, HEIGHTS.shoulder, 0),
        elbow: new V3(pose.elbow.x, HEIGHTS.elbow, pose.elbow.z),
        stroke: new V3(pose.x, HEIGHTS.stroke, pose.z),
        quill: new V3(pose.x, HEIGHTS.stroke - positions[2], pose.z),
        toolJoint: new V3(pose.x, HEIGHTS.stroke - QUILL.below - positions[2], pose.z)
    };
}

function createRobot() {
    const bodies = [];
    const frames = armFrames(HOME_JOINTS);
    const identity = Quat.Identity();

    function link(name, cylinder, size, position, rotation, mass, color) {
        const body = simpleBody(name, cylinder ? 'cylinder' : 'box', size, position, rotation, {
            mass: mass, friction: BULLET_FRICTION.link, group: GROUP.arm, mask: GROUP.part, color: color
        });
        bodies.push(body);
        return body;
    }

    const plateHeight = PEDESTAL.plateHeight;
    link('pedestal-plate', false, [PEDESTAL.plate, plateHeight, PEDESTAL.plate],
        new V3(0, plateHeight / 2, 0), identity, 0, '#48576b');
    const pedestal = link('pedestal', true, [2 * PEDESTAL.radius, HEIGHTS.shoulder - plateHeight, 2 * PEDESTAL.radius],
        new V3(0, (HEIGHTS.shoulder + plateHeight) / 2, 0), identity, 0, '#48576b');
    const upperLength = ScaraKinematics.geometry.upper;
    const forearmLength = ScaraKinematics.geometry.forearm;
    const upper = link('upper-arm', false, [UPPER.length, UPPER.thickness, UPPER.width],
        frames.shoulder.add(rotate(new V3(upperLength / 2, UPPER.thickness / 2, 0), frames.upper)),
        frames.upper, UPPER.mass, '#387ace');
    const forearm = link('forearm', false, [FOREARM.length, FOREARM.thickness, FOREARM.width],
        frames.elbow.add(rotate(new V3(forearmLength / 2, FOREARM.thickness / 2, 0), frames.forearm)),
        frames.forearm, FOREARM.mass, '#e89538');
    // The housing of the stroke and tool motors, and a cap on the shoulder axis.
    decorate(forearm, 'motor-housing', 'box', colorMaterial('#5b6b80'),
        new V3(0.05 - forearmLength / 2, FOREARM.thickness / 2 + 0.07, 0), [0.12, 0.14, 0.12]);
    decorate(upper, 'shoulder-cap', 'cylinder', colorMaterial('#233247'),
        new V3(-upperLength / 2, UPPER.thickness / 2 + 0.006, 0), [0.10, 0.012, 0.10]);
    const quill = link('quill', true, [2 * QUILL.radius, QUILL.length, 2 * QUILL.radius],
        frames.quill.add(new V3(0, QUILL.center, 0)), frames.forearm, QUILL.mass, '#c4ccd6');

    // The tool is one body: the plate and the cup are its collision shapes.
    // Its frame is the middle of the plate; the body, and with it the entity,
    // stands at its centre of mass.
    const plate = TOOL.plate;
    const cup = TOOL.cup;
    const stemLength = TOOL.length - plate.thickness - cup.height;
    const stemCenter = -plate.thickness / 2 - stemLength / 2;
    const cupCenter = plate.thickness / 2 - TOOL.length + cup.height / 2;
    // Mass, centre of mass and moments of inertia of the plate, the stem and
    // the cup together, for a mass of 1.
    const pieces = [
        { mass: plate.mass, y: 0, x: (plate.thickness * plate.thickness + plate.width * plate.width) / 12,
            turn: (plate.length * plate.length + plate.width * plate.width) / 12,
            z: (plate.length * plate.length + plate.thickness * plate.thickness) / 12 },
        { mass: TOOL.stem.mass, y: stemCenter, x: stemLength * stemLength / 12, turn: 0, z: stemLength * stemLength / 12 },
        { mass: cup.mass, y: cupCenter, x: (3 * cup.radius * cup.radius + cup.height * cup.height) / 12,
            turn: cup.radius * cup.radius / 2, z: (3 * cup.radius * cup.radius + cup.height * cup.height) / 12 }
    ];
    const toolMass = pieces.reduce(function (sum, piece) { return sum + piece.mass; }, 0);
    const toolCenter = pieces.reduce(function (sum, piece) { return sum + piece.mass * piece.y; }, 0) / toolMass;
    const inertia = [0, 0, 0];
    for (const piece of pieces) {
        const offset = (piece.y - toolCenter) * (piece.y - toolCenter);
        inertia[0] += piece.mass * (piece.x + offset) / toolMass;
        inertia[1] += piece.mass * piece.turn / toolMass;
        inertia[2] += piece.mass * (piece.z + offset) / toolMass;
    }
    const toolFrame = frames.toolJoint.add(new V3(0, -plate.thickness / 2, 0));
    const centerOffset = new V3(0, toolCenter, 0);
    const tool = startBody('tool', toolFrame.add(rotate(centerOffset, frames.tool)), frames.tool);
    tool.centerOffset = centerOffset;
    const fromCenter = function (y) { return new V3(0, y - toolCenter, 0); };
    tool.mesh = decorate(tool, 'tool-plate', 'box', colorMaterial('#20a69a'), fromCenter(0),
        [plate.length, plate.thickness, plate.width]);
    decorate(tool, 'tool-stem', 'cylinder', colorMaterial('#c4ccd6'), fromCenter(stemCenter),
        [2 * TOOL.stem.radius, stemLength, 2 * TOOL.stem.radius]);
    decorate(tool, 'suction-cup', 'cylinder', colorMaterial('#1f2733'), fromCenter(cupCenter),
        [2 * cup.radius, cup.height, 2 * cup.radius]);
    tool.size = [plate.length, TOOL.length, plate.width];
    const plateShape = new pc.Entity('tool-plate-collision');
    plateShape.setLocalPosition(toPcVector(fromCenter(0)));
    addShape(tool, plateShape, 'box', [plate.length, plate.thickness, plate.width]);
    tool.addChild(plateShape);
    const side = [2 * cup.radius * Math.cos(Math.PI / CUP_SIDES), cup.height, 2 * cup.radius * Math.sin(Math.PI / CUP_SIDES)];
    for (let k = 0; k < CUP_SIDES / 2; k++) {
        const box = new pc.Entity('suction-cup-collision-' + k);
        box.setLocalPosition(toPcVector(fromCenter(cupCenter)));
        box.setLocalRotation(toPcQuaternion(Quat.RotationAxis(Axis.Y, (k + 0.5) * 2 * Math.PI / CUP_SIDES)));
        addShape(tool, box, 'box', side);
        tool.addChild(box);
    }
    tool.addComponent('collision', { type: 'compound' });
    makeRigid(tool, { mass: toolMass, friction: BULLET_FRICTION.cup, group: GROUP.tool,
        mask: GROUP.table | GROUP.part, inertia: inertia });
    bodies.push(tool);

    // Every joint axis points down in the left-handed frame: a positive angle
    // is then counter-clockwise in the plan view, and a positive stroke is
    // downward. Mirrored, a turn about the axis down is a turn about +Y of
    // PlayCanvas. The X axis of a joint entity is its axis: +Y here. A hinge
    // turns entityA (the child) against entityB about it; a slider moves
    // entityB (the parent) along it against entityA, that is the child down.
    // Both read zero as they are made, at the home position, so their limits
    // are counted from there.
    const down = new V3(0, -1, 0);
    function joint(index, parent, child, parentPoint, childPoint) {
        const spec = ScaraKinematics.joints[index];
        const prismatic = spec.unit === 'm';
        const entity = new pc.Entity('joint-' + spec.name);
        entity.setPosition(toPcVector(childPoint));
        entity.setRotation(new pc.Quat().setFromEulerAngles(0, 0, 90));
        worldRoot.addChild(entity);
        entity.addComponent('joint', {
            type: prismatic ? pc.JOINTTYPE_SLIDER : pc.JOINTTYPE_HINGE,
            entityA: child,
            entityB: parent,
            enableCollision: false,
            enableLimits: true,
            limits: new pc.Vec2(spec.min - HOME_JOINTS[index], spec.max - HOME_JOINTS[index]),
            motorSpeed: 0,
            maxMotorForce: prismatic ? sliderForceLimit(spec.effort, TIME_STEP) : spec.effort
        });
        return { spec: spec, index: index, entity: entity, parent: parent, child: child, axis: down,
            prismatic: prismatic, pivotA: localPoint(frameOf(parent), parentPoint),
            pivotB: localPoint(frameOf(child), childPoint), command: HOME_JOINTS[index], commandRate: 0 };
    }
    const joints = [
        joint(0, pedestal, upper, frames.shoulder, frames.shoulder),
        joint(1, upper, forearm, frames.elbow, frames.elbow),
        joint(2, forearm, quill, frames.stroke, frames.quill),
        joint(3, quill, tool, frames.toolJoint, frames.toolJoint)
    ];
    return { joints: joints, bodies: bodies, tool: tool };
}

// A polyline set in the left-handed frame, drawn as lines of one colour.
function createLines(parent, name, lines, hex) {
    const positions = [];
    for (const line of lines) {
        for (let index = 0; index + 1 < line.length; index++) {
            positions.push(line[index].x, line[index].y, -line[index].z,
                line[index + 1].x, line[index + 1].y, -line[index + 1].z);
        }
    }
    const mesh = new pc.Mesh(device);
    mesh.setPositions(positions);
    mesh.update(pc.PRIMITIVE_LINES);
    const entity = new pc.Entity(name);
    entity.addComponent('render', { meshInstances: [new pc.MeshInstance(mesh, lineMaterial(hex))] });
    entity.render.castShadows = false;
    entity.render.receiveShadows = false;
    parent.addChild(entity);
    return entity;
}

// The table with the feeder and pallet plates, and the lines on them.
function createCell() {
    const bodies = [];
    const TABLE = ScaraPrograms.TABLE;
    const thickness = ScaraPrograms.PLATE_THICKNESS;
    function slab(name, x, z, depth, width, top, height, color) {
        const body = simpleBody(name, 'box', [depth, height, width], new V3(x, top - height / 2, z), Quat.Identity(), {
            mass: 0, friction: BULLET_FRICTION.slab, group: GROUP.table, mask: GROUP.part | GROUP.tool, color: color
        });
        body.mesh.render.castShadows = false;
        bodies.push(body);
        return body;
    }
    slab('table', TABLE.x, TABLE.z, TABLE.depth, TABLE.width, TABLE.height, 0.03, '#93a3b8');
    const FEEDER = ScaraPrograms.FEEDER;
    const PALLET = ScaraPrograms.PALLET;
    slab('feeder-plate', FEEDER.x, FEEDER.z, FEEDER.depth, FEEDER.width, TABLE.height + thickness, thickness, '#dbe4ee');
    slab('pallet-plate', PALLET.x, PALLET.z, PALLET.depth, PALLET.width, TABLE.height + thickness, thickness, '#f0e2c4');
    for (const x of [-1, 1]) {
        for (const z of [-1, 1]) {
            decorate(worldRoot, 'table-leg', 'box', colorMaterial('#7c8a9d'),
                new V3(TABLE.x + x * (TABLE.depth / 2 - 0.04), (TABLE.height - 0.03) / 2, TABLE.z + z * (TABLE.width / 2 - 0.04)),
                [0.04, TABLE.height - 0.03, 0.04]);
        }
    }
    // The outline of every place, a cross at the points A and B, and the edge
    // of the reach in both arm forms.
    const PART = ScaraPrograms.PART;
    const lift = 0.0012;
    const outlines = [];
    for (const place of ScaraPrograms.feeder.concat(ScaraPrograms.pallet, [ScaraPrograms.heavy])) {
        const turn = yawRotation(place.yaw);
        outlines.push([[-1, -1], [1, -1], [1, 1], [-1, 1], [-1, -1]].map(function (corner) {
            return rotate(new V3(corner[0] * (PART.length / 2 + 0.004), 0, corner[1] * (PART.width / 2 + 0.004)), turn)
                .add(new V3(place.x, place.surface + lift, place.z));
        }));
    }
    for (const point of [ScaraPrograms.pointA, ScaraPrograms.pointB]) {
        outlines.push([new V3(point.x - 0.02, TABLE.height + lift, point.z), new V3(point.x + 0.02, TABLE.height + lift, point.z)]);
        outlines.push([new V3(point.x, TABLE.height + lift, point.z - 0.02), new V3(point.x, TABLE.height + lift, point.z + 0.02)]);
    }
    createLines(worldRoot, 'place-outlines', outlines, '#56677c');
    reachLines = [ScaraKinematics.RIGHTY, ScaraKinematics.LEFTY].map(function (form) {
        const points = ScaraKinematics.workspaceOutline(form, 3).map(function (point) {
            return new V3(point[0], TABLE.height + thickness + lift + (form > 0 ? 0.0006 : 0), point[1]);
        });
        return createLines(worldRoot, 'reach-' + ScaraKinematics.formName(form).toLowerCase(), [points], FORM_COLORS[form]);
    });
    return { bodies: bodies };
}

function createPart(key, place, mass, color) {
    const PART = ScaraPrograms.PART;
    const size = [PART.length, PART.thickness, PART.width];
    const body = simpleBody('part-' + key, 'box', size, new V3(place.x, place.surface + PART.thickness / 2, place.z),
        yawRotation(place.yaw), {
            mass: mass, friction: BULLET_FRICTION.part, group: GROUP.part,
            mask: GROUP.world | GROUP.table | GROUP.part | GROUP.tool | GROUP.arm, color: color
        });
    return { key: key, mass: mass, entity: body };
}

function disposeParts() {
    for (const part of parts || []) {
        destroyEntity(part.entity);
    }
    parts = [];
}

// Puts six parts on the feeder and the heavy part on the table.
function resetParts() {
    disposeParts();
    ScaraPrograms.feeder.forEach(function (place, index) {
        parts.push(createPart(index, place, ScaraPrograms.PART.mass, PART_COLORS[index]));
    });
    parts.push(createPart('heavy', ScaraPrograms.heavy, ScaraPrograms.HEAVY_MASS, '#3b4656'));
    vacuum.part = null;
    vacuum.lastPart = null;
    carryAnchor = null;
}

function partPose(part) {
    return bodyPose(part.entity);
}

// The trail of a point: a tube of eight sides around its path through the
// last `length` rendered frames, as the TrailMesh of the Babylon.js sample.
// Each section lies across the direction in which the point moved last. The
// material is not lit, so the tube has one colour.
function createTrail(name, diameter, length, hex) {
    const sides = 8;
    const size = sides * 3;
    const indices = [];
    for (let ring = 0; ring + 1 < length; ring++) {
        for (let k = 0; k < sides; k++) {
            const a = ring * sides + k;
            const b = ring * sides + (k + 1) % sides;
            indices.push(a, a + sides, b, b, a + sides, b + sides);
        }
    }
    const positions = new Float32Array(length * size);
    const mesh = new pc.Mesh(device);
    mesh.setPositions(positions);
    mesh.setIndices(indices);
    mesh.update(pc.PRIMITIVE_TRIANGLES);
    const entity = new pc.Entity(name);
    const instance = new pc.MeshInstance(mesh, lineMaterial(hex));
    // The tube moves with its point; it is not culled by its first bounds.
    instance.cull = false;
    entity.addComponent('render', { meshInstances: [instance] });
    entity.render.castShadows = false;
    entity.render.receiveShadows = false;
    worldRoot.addChild(entity);
    return { entity: entity, mesh: mesh, positions: positions, rings: new Float32Array(length * size), length: length,
        sides: sides, radius: diameter / 2, next: 0, head: null, direction: new V3(1, 0, 0), started: false, dirty: false };
}

// Adds the position of the point to its trail, once for each rendered frame.
function extendTrail(trail, position) {
    if (trail.started) {
        const step = position.subtract(trail.head);
        if (step.lengthSquared() > 1e-10) {
            trail.direction = step.normalize();
        }
    }
    trail.head = position.clone();
    const along = trail.direction;
    let side = along.cross(Axis.Y);
    if (side.lengthSquared() < 1e-8) {
        side = along.cross(Axis.X);
    }
    side.normalize();
    const up = side.cross(along).normalize();
    const ring = [];
    for (let k = 0; k < trail.sides; k++) {
        const angle = k * 2 * Math.PI / trail.sides;
        const point = position.add(side.scale(trail.radius * Math.cos(angle))).add(up.scale(trail.radius * Math.sin(angle)));
        ring.push(point.x, point.y, -point.z);
    }
    const size = trail.sides * 3;
    if (trail.started) {
        trail.rings.set(ring, trail.next * size);
        trail.next = (trail.next + 1) % trail.length;
    } else {
        // The trail starts at the point.
        for (let index = 0; index < trail.length; index++) {
            trail.rings.set(ring, index * size);
        }
        trail.started = true;
    }
    trail.dirty = true;
    if (trail.entity.enabled) {
        uploadTrail(trail);
    }
}

function uploadTrail(trail) {
    if (!trail.dirty) {
        return;
    }
    const size = trail.sides * 3;
    // From the oldest section to the newest.
    trail.positions.set(trail.rings.subarray(trail.next * size), 0);
    trail.positions.set(trail.rings.subarray(0, trail.next * size), (trail.length - trail.next) * size);
    trail.mesh.setPositions(trail.positions);
    trail.mesh.update(pc.PRIMITIVE_TRIANGLES);
    trail.dirty = false;
}

// `placements` holds the last parts that were put down; the counts and the
// largest errors cover all of them.
function freshStats() {
    return { loops: 0, failures: 0, placed: 0, placements: [], largestPlacement: 0, largestAngle: 0,
        stages: {}, forms: [], cycles: [], largestSlip: 0, largestToolError: 0 };
}

// --- Physics world

// The settings of the Bullet solver: more iterations for the chain of four
// joints, and friction in both directions of a contact with split impulse
// for every overlap (see useTwoFrictionDirections() in ammo-common.js).
function configureSolver() {
    const info = app.systems.rigidbody.dynamicsWorld.getSolverInfo();
    info.set_m_numIterations(SOLVER.iterations);
    useTwoFrictionDirections(app);
    const words = Ammo.getPointer(info) >> 2;
    if (Math.abs(Ammo.HEAPF32[words + 15] - 0.85) > 1e-6) {
        throw new Error('The solver settings of this build of Ammo are not where the sample expects them.');
    }
    Ammo.HEAPF32[words + 15] = SOLVER.warmStarting;
}

// A world of Bullet of its own for every world of the sample. Bullet keeps
// the order in which it found the pairs of bodies that are close, and with it
// the order of its contact rows, from one set of bodies to the next: without
// a new world a run after Reset would depend on what had happened before.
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
    // PlayCanvas learns the length of a step from a step, and the motors that
    // are made before the first one need it for their largest torque.
    system.step(0);
}

function createWorld() {
    renewPhysics();
    worldRoot = new pc.Entity('scara-robot-world');
    app.root.addChild(worldRoot);
    trajectory = null;
    lastToolPoint = null;
    toolSpeed = 0;
    carryAnchor = null;
    marks = { begin: 0, planned: 0, cycle: null };
    vacuum = { on: false, pressure: VACUUM.pressure, level: 0, force: 0, part: null, lastPart: null, gap: 0 };
    floor = simpleBody('floor', 'box', [6, 0.10, 6], new V3(0, -0.05, 0), Quat.Identity(), {
        mass: 0, friction: BULLET_FRICTION.floor, group: GROUP.world, mask: GROUP.part, color: '#e2e8f0'
    });
    floor.mesh.render.castShadows = false;
    robot = createRobot();
    cell = createCell();
    cell.bodies.push(floor);
    commandTrail = createTrail('command-trail', 0.003, 420, '#d32955');
    physicalTrail = createTrail('physical-trail', 0.004, 420, '#2563eb');
    parts = [];
    task = new ScaraTask({ move: startMove, vacuum: setVacuum, mark: mark, failed: programFailed });
    stats = freshStats();
}

// One step of 1/240 s: the motor commands and the vacuum, then the step of
// Bullet.
function stepPhysics(dt) {
    if (paused) {
        return;
    }
    control(dt);
    app.systems.rigidbody.step(dt);
    physicsTicks++;
}

// --- The robot at work

// Position of a joint as the bodies have it: an angle in degrees, or the
// stroke in m.
function measureJoint(joint) {
    const parent = frameOf(joint.parent);
    const child = frameOf(joint.child);
    if (joint.prismatic) {
        const offset = worldPoint(child, joint.pivotB).subtract(worldPoint(parent, joint.pivotA));
        return offset.dot(rotate(joint.axis, parent.rotation));
    }
    const relative = parent.rotation.conjugate().multiply(child.rotation);
    const projection = relative.x * joint.axis.x + relative.y * joint.axis.y + relative.z * joint.axis.z;
    const angle = 2 * Math.atan2(projection, relative.w);
    return Math.atan2(Math.sin(angle), Math.cos(angle)) / DEG;
}

function measuredJoints() {
    return robot.joints.map(measureJoint);
}

function commandJoints() {
    return robot.joints.map(function (joint) { return joint.command; });
}

// The frame of the tool: the middle of its plate.
function toolFrame() {
    return frameOf(robot.tool);
}

// The tool point of the bodies: the middle of the face of the cup, the
// direction in which the cup looks, and the yaw of the tool.
function physicalTool() {
    const frame = toolFrame();
    return {
        point: worldPoint(frame, new V3(0, TOOL.plate.thickness / 2 - TOOL.length, 0)),
        down: rotate(new V3(0, -1, 0), frame.rotation),
        yaw: yawOf(frame.rotation)
    };
}

// The tool point that the joint commands ask for.
function commandToolPoint() {
    const pose = ScaraKinematics.forward(commandJoints());
    return new V3(pose.x, pose.height, pose.z);
}

function toolError() {
    return V3.Distance(commandToolPoint(), physicalTool().point);
}

// Starts the move of a program step. A pose may leave out x, z, height or
// yaw: those keep their value. Returns '' or the reason why the move is not
// possible.
function startMove(step) {
    const from = commandJoints();
    const now = ScaraKinematics.forward(from);
    const pose = {};
    for (const key of ['x', 'z', 'height', 'yaw']) {
        pose[key] = step.pose[key] === undefined ? now[key] : step.pose[key];
    }
    const form = step.form || now.form;
    let plan;
    if (step.mode === 'LIN') {
        if (form !== now.form) {
            return 'A straight move cannot change the arm form';
        }
        plan = ScaraTrajectory.lin(from, pose);
        if (plan.error) {
            return plan.error;
        }
    } else {
        const target = ScaraKinematics.inverse(pose, form, from[3]);
        if (!target.reachable) {
            return target.reason;
        }
        plan = ScaraTrajectory.ptp(from, target.joints);
    }
    trajectory = { plan: plan, elapsed: 0 };
    marks.planned += plan.duration;
    if (step.carry && vacuum.part && (!carryAnchor || carryAnchor.part !== vacuum.part)) {
        carryAnchor = { part: vacuum.part, position: inTool(vacuum.part) };
    }
    return '';
}

// Advances the move in progress by one step.
function updateCommand(dt) {
    const previous = commandJoints();
    if (trajectory) {
        trajectory.elapsed = Math.min(trajectory.plan.duration, trajectory.elapsed + dt);
        const joints = trajectory.plan.joints(trajectory.elapsed);
        robot.joints.forEach(function (joint, index) {
            joint.command = Scalar.Clamp(joints[index], joint.spec.min, joint.spec.max);
        });
        if (trajectory.elapsed >= trajectory.plan.duration) {
            trajectory = null;
        }
    }
    robot.joints.forEach(function (joint, index) {
        joint.commandRate = (joint.command - previous[index]) / dt;
    });
}

function vacuumCapacity() {
    const radius = TOOL.cup.radius;
    return vacuum.pressure * 1000 * Math.PI * radius * radius * VACUUM.efficiency;
}

// How the cup lies on a part: the gap to its upper face (m), the angle
// between cup and face (deg), whether the whole rim is on the face, and the
// point where the vacuum pulls the part.
// The vacuum pulls at the point of the face under the middle of the cup, as
// in the Babylon.js sample, while there is a gap: a part that hangs below a
// cup that is off its middle swings under the pull. While the part lies on
// the cup, the pull goes through the middle of its face instead. The
// difference is a torque that the contact of cup and part takes up, so it
// changes nothing while the part lies flat on the cup; but Bullet lets it
// leak into the friction of the contact, as a force sideways: a part 0.3 mm
// off the middle walked away with the tool at rest, from 0.3 mm to 4.5 mm in
// 0.6 s in the PTP stage, and a part pushed with 1.5 N (the friction holds
// 3.75 N) slid 9.7 mm in 0.5 s. Pulled through its middle, it slipped 0.002 mm in
// the whole PTP stage.
function sealMetrics(part, tool) {
    const PART = ScaraPrograms.PART;
    const pose = partPose(part);
    let normal = rotate(Axis.Y, pose.rotation);
    if (V3.Dot(normal, tool.down) > 0) {
        normal = normal.scale(-1);
    }
    const offset = tool.point.subtract(pose.position);
    const gap = V3.Dot(offset, normal) - PART.thickness / 2;
    const local = rotate(offset, pose.rotation.conjugate());
    const reach = TOOL.cup.radius - SEAL.rim;
    return {
        gap: gap,
        tilt: Math.acos(Scalar.Clamp(-V3.Dot(normal, tool.down), -1, 1)) / DEG,
        inside: Math.abs(local.x) <= PART.length / 2 - reach && Math.abs(local.z) <= PART.width / 2 - reach,
        point: gap < SEAL.contact ? pose.position.add(normal.scale(PART.thickness / 2)) : tool.point.subtract(normal.scale(gap))
    };
}

// The vacuum holds a part with a limited force: it pulls the part against the
// cup, and the cup toward the part. Nothing else joins the two, so the
// friction of the cup carries the part sideways.
function updateVacuum(dt) {
    vacuum.force = 0;
    if (!vacuum.on) {
        vacuum.part = null;
        vacuum.level = 0;
        return;
    }
    const tool = physicalTool();
    let metrics = vacuum.part ? sealMetrics(vacuum.part, tool) : null;
    if (metrics && !(metrics.gap < SEAL.breakGap && metrics.tilt < SEAL.breakTilt && metrics.inside)) {
        vacuum.part = null;
        metrics = null;
    }
    if (!vacuum.part) {
        vacuum.level = 0;
        for (const part of parts) {
            const candidate = sealMetrics(part, tool);
            if (candidate.gap < SEAL.gap && candidate.gap > -SEAL.gap && candidate.tilt < SEAL.tilt && candidate.inside) {
                vacuum.part = part;
                vacuum.lastPart = part;
                metrics = candidate;
                break;
            }
        }
    }
    if (vacuum.part) {
        vacuum.level += (1 - vacuum.level) * (1 - Math.exp(-dt / VACUUM.rise));
        vacuum.force = vacuumCapacity() * vacuum.level;
        vacuum.gap = metrics.gap;
        const pull = tool.down.scale(-vacuum.force);
        applyForceAt(vacuum.part.entity, pull, metrics.point);
        applyForceAt(robot.tool, pull.scale(-1), tool.point);
    }
}

function setVacuum(on) {
    vacuum.on = on;
    if (!on) {
        carryAnchor = null;
    }
    document.getElementById('vacuum').checked = on;
}

// Position of a part in the frame of the tool.
function inTool(part) {
    return localPoint(toolFrame(), partPose(part).position);
}

// How far a part lies from a place (m), and how far it is turned (deg). A
// part looks the same after half a turn.
function placementError(part, place) {
    const pose = partPose(part);
    const turned = ScaraKinematics.wrap(2 * (yawOf(pose.rotation) - place.yaw)) / 2;
    return { distance: Math.hypot(pose.position.x - place.x, pose.position.z - place.z), angle: Math.abs(turned) };
}

function partByKey(key) {
    return parts.find(function (part) { return part.key === key; });
}

// A mark of the running program.
function mark(name, data) {
    if (name === 'begin') {
        marks.begin = task.seconds;
        marks.planned = 0;
    } else if (name === 'placed') {
        const error = placementError(partByKey(data.part), data.place);
        stats.placements.push({ program: programName, part: data.part, distance: error.distance, angle: error.angle });
        if (stats.placements.length > PLACEMENTS_KEPT) {
            stats.placements.shift();
        }
        stats.placed++;
        stats.largestPlacement = Math.max(stats.largestPlacement, error.distance);
        stats.largestAngle = Math.max(stats.largestAngle, error.angle);
    } else if (name === 'form') {
        const tool = physicalTool();
        stats.forms.push({ point: data.point, form: data.form, x: tool.point.x, y: tool.point.y, z: tool.point.z, yaw: tool.yaw });
    } else if (name === 'cycle-start') {
        marks.cycle = { seconds: task.seconds, planned: marks.planned };
        stats.cycles = [];
    } else if (name === 'cycle') {
        stats.cycles.push({ seconds: task.seconds - marks.cycle.seconds, planned: marks.planned - marks.cycle.planned });
        marks.cycle = { seconds: task.seconds, planned: marks.planned };
    }
}

// After a failure the vacuum is off. If the tool did not get to its target,
// the arm holds where it is and does not push on.
function programFailed() {
    setVacuum(false);
    const measured = measuredJoints();
    if (!trajectory && !jointsSettled(measured)) {
        robot.joints.forEach(function (joint, index) {
            joint.command = Scalar.Clamp(measured[index], joint.spec.min, joint.spec.max);
        });
    }
}

function jointsSettled(measured) {
    return robot.joints.every(function (joint, index) {
        return Math.abs(joint.command - measured[index]) < (joint.prismatic ? READY.stroke : READY.angle);
    });
}

function taskContext(measured) {
    const last = vacuum.lastPart;
    let released = !vacuum.part;
    if (released && last) {
        const speeds = speedsOf(last.entity);
        released = speeds.linear < REST.speed && speeds.angular < REST.turn;
    }
    return {
        ready: !trajectory && jointsSettled(measured) && toolSpeed < READY.speed,
        holding: vacuum.part !== null,
        released: released
    };
}

// Starts a program. `name` is the key of a stage, or 'manual'.
function runProgram(name, program) {
    programName = name;
    message = '';
    if (name === 'forms') {
        stats.forms = [];
    }
    task.run(program);
    if (!task.busy) {
        programEnded();
    }
}

function runStage(index) {
    const stage = ScaraPrograms.stages[index];
    runProgram(stage.key, stage.program());
}

// Records how the program ended, and sets the time to the next stage.
function programEnded() {
    const stage = ScaraPrograms.stages.find(function (entry) { return entry.key === programName; });
    const failed = task.state === 'FAILED';
    if (stage) {
        stats.stages[stage.key] = { seconds: task.seconds - marks.begin, planned: marks.planned, failed: failed,
            failure: task.failure };
    }
    if (failed) {
        const expected = stage && stage.fails;
        message = (expected ? 'Failed, as it should: ' : 'Failed: ') + task.failure + '.';
        if (!expected) {
            stats.failures++;
        }
    } else if (task.state === 'DONE') {
        message = stage ? stage.name + ': done in ' + (task.seconds - marks.begin).toFixed(1) + ' s.' : 'Done.';
    }
    demoWait = failed ? DEMO_FAILURE_SECONDS : DEMO_PAUSE_SECONDS;
}

// Auto Demo: the stages one after the other, each loop with the parts back on
// the feeder. After a failure that should not happen it starts over.
function updateDemo(dt) {
    if (task.busy || trajectory) {
        return;
    }
    demoWait -= dt;
    if (demoWait > 0) {
        return;
    }
    const stages = ScaraPrograms.stages;
    const last = stages[demoStage];
    const unexpected = last && task.state === 'FAILED' && !last.fails;
    demoStage = unexpected ? 0 : (demoStage + 1) % stages.length;
    if (demoStage === 0) {
        if (last && !unexpected) {
            stats.loops++;
        }
        resetParts();
    }
    runStage(demoStage);
}

function control(dt) {
    const measured = measuredJoints();
    const tool = physicalTool();
    toolSpeed = lastToolPoint ? V3.Distance(tool.point, lastToolPoint) / dt : 0;
    lastToolPoint = tool.point;
    const wasBusy = task.busy;
    task.update(dt, taskContext(measured));
    if (wasBusy && !task.busy) {
        programEnded();
    }
    if (autoDemo) {
        updateDemo(dt);
    }
    updateCommand(dt);
    robot.joints.forEach(function (joint, index) {
        const limit = SPEED_MARGIN * joint.spec.speed;
        const velocity = Scalar.Clamp(joint.commandRate + JOINT_GAIN * (joint.command - measured[index]), -limit, limit);
        // PlayCanvas takes the speed of a hinge in deg/s, that of a slider in m/s.
        joint.entity.joint.motorSpeed = velocity;
    });
    updateVacuum(dt);
    if (task.busy) {
        stats.largestToolError = Math.max(stats.largestToolError, toolError());
    }
    if (carryAnchor && vacuum.part === carryAnchor.part) {
        // Slip is what the part moves along the face of the cup.
        const moved = inTool(carryAnchor.part).subtract(carryAnchor.position);
        stats.largestSlip = Math.max(stats.largestSlip, Math.hypot(moved.x, moved.z));
    }
}

// Largest distance between the tool points of the two arm forms at one point.
function formDifference() {
    let largest = null;
    for (const first of stats.forms) {
        for (const second of stats.forms) {
            if (first.point === second.point && first.form > second.form) {
                largest = Math.max(largest || 0, Math.hypot(first.x - second.x, first.y - second.y, first.z - second.z));
            }
        }
    }
    return largest;
}

// --- The panel

function updateReadouts() {
    if (!robot || !stats) {
        return;
    }
    const measured = measuredJoints();
    const tool = physicalTool();
    if (!Number.isFinite(tool.point.x + measured[0] + measured[2])) {
        reportError(new Error('Non-finite physics state. Reload the page to restart.'));
        return;
    }
    const command = commandToolPoint();
    extendTrail(commandTrail, command);
    extendTrail(physicalTrail, tool.point);
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    const stages = ScaraPrograms.stages;
    const stage = stages.find(function (entry) { return entry.key === programName; });
    text('demo-stage', autoDemo
        ? (demoStage < 0 ? 'Starting' : (demoStage + 1) + ' of ' + stages.length + ': ' + stages[demoStage].name)
        : (stage && task.busy ? stage.name : 'Manual'));
    text('program-step', task.step ? task.step.label : '\u2013');
    text('result', message || '\u2013');
    text('arm-form', ScaraKinematics.formName(ScaraKinematics.forward(commandJoints()).form) +
        (trajectory ? ', ' + trajectory.plan.mode + ' move' : ''));
    text('joints-arm', measured[0].toFixed(1) + ' / ' + measured[1].toFixed(1) + ' deg');
    text('joints-tool', (measured[2] * 1000).toFixed(1) + ' mm / ' + measured[3].toFixed(1) + ' deg');
    text('tool-position', tool.point.x.toFixed(3) + ' / ' + tool.point.z.toFixed(3) + ' / ' + tool.point.y.toFixed(3) + ' m');
    text('tool-error', (V3.Distance(command, tool.point) * 1000).toFixed(1) + ' mm, ' +
        ((command.y - tool.point.y) * 1000).toFixed(1) + ' mm of it sag');
    const held = vacuum.part || null;
    text('vacuum-state', !vacuum.on ? 'OFF' : held ? 'HOLDING' : 'ON, no part');
    text('vacuum-force', vacuumCapacity().toFixed(1) + ' N' +
        (held ? ' / ' + (held.mass * GRAVITY).toFixed(1) + ' N' : ''));
    text('slip', (stats.largestSlip * 1000).toFixed(1) + ' mm');
    const placed = stats.placements;
    text('placement', placed.length
        ? (placed[placed.length - 1].distance * 1000).toFixed(1) + ' mm, ' + placed[placed.length - 1].angle.toFixed(1) + ' deg'
        : '\u2013');
    text('placement-worst', stats.placed
        ? (stats.largestPlacement * 1000).toFixed(1) + ' mm, ' + stats.largestAngle.toFixed(1) + ' deg' : '\u2013');
    const seconds = function (key) {
        const entry = stats.stages[key];
        return entry && !entry.failed ? entry.seconds.toFixed(1) + ' s' : '\u2013';
    };
    text('stage-times', seconds('ptp') + ' / ' + seconds('lin'));
    const cycles = stats.cycles;
    text('cycle-time', cycles.length
        ? cycles[cycles.length - 1].seconds.toFixed(2) + ' s (' + cycles[cycles.length - 1].planned.toFixed(2) + ' s of moves)'
        : '\u2013');
    const difference = formDifference();
    text('form-difference', difference === null ? '\u2013' : (difference * 1000).toFixed(2) + ' mm');
    text('counts', stats.loops + ' / ' + stats.failures);
    text('time', (physicsTicks * TIME_STEP).toFixed(2) + ' s' + (paused ? ' (paused)' : ''));
    syncButtons();
}

// The pose in the target fields, and the arm form chosen with them.
function targetFromControls() {
    const value = function (id) { return Number(document.getElementById(id).value); };
    return {
        pose: { x: value('target-x'), z: value('target-z'), height: value('target-height'), yaw: value('target-yaw') },
        form: Number(document.getElementById('form').value),
        mode: document.getElementById('mode').value
    };
}

function updateReach() {
    const target = targetFromControls();
    const output = document.getElementById('reach');
    if (!Object.values(target.pose).every(Number.isFinite)) {
        output.textContent = 'Not a number';
        return;
    }
    const result = ScaraKinematics.inverse(target.pose, target.form, robot.joints[3].command);
    output.textContent = result.reachable ? 'Reachable' : 'Out of reach. ' + result.reason + '.';
}

// The manual controls work while no program runs.
function syncButtons() {
    const idle = !autoDemo && !task.busy && !trajectory;
    document.getElementById('run').textContent = !autoDemo && task.busy ? 'Stop Program' : 'Run Program';
    document.getElementById('run').disabled = autoDemo || !task.busy && !!trajectory;
    for (const id of ['program', 'move', 'home', 'reset-parts', 'vacuum', 'target-x', 'target-z', 'target-height',
        'target-yaw', 'form', 'mode']) {
        document.getElementById(id).disabled = !idle;
    }
}

function stopProgram() {
    task.stop();
    message = 'Stopped.';
}

function setDemo(enabled) {
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    // A running program ends with its current move, in both directions.
    if (task.busy) {
        stopProgram();
    }
    if (enabled) {
        setVacuum(false);
        message = '';
        demoStage = -1;
        demoWait = 0.5;
    }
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

// Every body, the floor included.
function allBodies() {
    return robot.bodies.concat(cell.bodies, parts.map(function (part) { return part.entity; }));
}

// Every collision shape has a white wireframe of its size.
function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const body of allBodies()) {
        for (const shape of body.shapes) {
            shape.enabled = visible;
        }
    }
    document.getElementById('shapes').checked = visible;
}

function setTrails(visible) {
    commandTrail.entity.enabled = visible;
    physicalTrail.entity.enabled = visible;
    if (visible) {
        uploadTrail(commandTrail);
        uploadTrail(physicalTrail);
    }
}

function setReachLines(visible) {
    reachLines.forEach(function (line) { line.enabled = visible; });
}

function resetSimulation() {
    disposeParts();
    // The joints go before the bodies that they join.
    robot.joints.forEach(function (joint) { destroyEntity(joint.entity); });
    destroyEntity(worldRoot);
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    programName = '';
    message = '';
    demoStage = -1;
    loop.reset();
    orbit.reset();
    createWorld();
    syncControls();
}

function syncControls() {
    document.getElementById('shapes').checked = true;
    document.getElementById('trail').checked = true;
    document.getElementById('reach-lines').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    document.getElementById('program').value = ScaraPrograms.stages[0].key;
    document.getElementById('target-x').value = ScaraPrograms.HOME.x.toFixed(2);
    document.getElementById('target-z').value = ScaraPrograms.HOME.z.toFixed(2);
    document.getElementById('target-height').value = ScaraPrograms.HOME.height.toFixed(2);
    document.getElementById('target-yaw').value = ScaraPrograms.HOME.yaw;
    document.getElementById('form').value = ScaraKinematics.RIGHTY;
    document.getElementById('mode').value = 'PTP';
    document.getElementById('pressure').value = VACUUM.pressure;
    document.getElementById('pressure-value').textContent = VACUUM.pressure.toFixed(1) + ' kPa';
    document.getElementById('vacuum').checked = false;
    shapesVisible = true;
    resetParts();
    setDemo(true);
    setPhysicsShapes(true);
    updateReach();
    updateReadouts();
}

function setupControls() {
    const program = document.getElementById('program');
    ScaraPrograms.stages.forEach(function (stage, index) {
        program.add(new Option((index + 1) + '. ' + stage.name, stage.key));
    });
    document.getElementById('run').addEventListener('click', function () {
        if (task.busy) {
            stopProgram();
        } else {
            runStage(ScaraPrograms.stages.findIndex(function (stage) { return stage.key === program.value; }));
        }
    });
    const form = document.getElementById('form');
    for (const value of [ScaraKinematics.RIGHTY, ScaraKinematics.LEFTY]) {
        form.add(new Option(ScaraKinematics.formName(value) + ' (elbow angle ' + (value > 0 ? 'positive' : 'negative') + ')', value));
    }
    const mode = document.getElementById('mode');
    mode.add(new Option('PTP: every joint straight to its target', 'PTP'));
    mode.add(new Option('LIN: the tool on a straight line', 'LIN'));
    const pressure = document.getElementById('pressure');
    pressure.min = VACUUM.minPressure;
    pressure.max = VACUUM.maxPressure;
    pressure.addEventListener('input', function () {
        vacuum.pressure = Number(pressure.value);
        document.getElementById('pressure-value').textContent = vacuum.pressure.toFixed(1) + ' kPa';
    });
    for (const id of ['target-x', 'target-z', 'target-height', 'target-yaw', 'form']) {
        document.getElementById(id).addEventListener('input', updateReach);
        document.getElementById(id).addEventListener('change', updateReach);
    }
    document.getElementById('move').addEventListener('click', function () {
        const target = targetFromControls();
        if (!Object.values(target.pose).every(Number.isFinite)) {
            message = 'The target is not a number.';
            return;
        }
        runProgram('manual', [ScaraPrograms.move(target.mode, target.pose,
            target.mode + ' to the target, ' + ScaraKinematics.formName(target.form).toLowerCase(), { form: target.form })]);
    });
    document.getElementById('home').addEventListener('click', function () {
        runProgram('manual', ScaraPrograms.home());
    });
    document.getElementById('reset-parts').addEventListener('click', function () {
        setVacuum(false);
        resetParts();
        setPhysicsShapes(shapesVisible);
    });
    document.getElementById('vacuum').addEventListener('change', function (event) { setVacuum(event.target.checked); });
    document.getElementById('demo').addEventListener('change', function (event) { setDemo(event.target.checked); });
    document.getElementById('shapes').addEventListener('change', function (event) { setPhysicsShapes(event.target.checked); });
    document.getElementById('trail').addEventListener('change', function (event) { setTrails(event.target.checked); });
    document.getElementById('reach-lines').addEventListener('change', function (event) { setReachLines(event.target.checked); });
    document.getElementById('pause').addEventListener('click', function () { setPaused(!paused); });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', resetSimulation);
    syncControls();
}

// --- The stage

function createMaterials() {
    materials.shape = material(device, '#ffffff', { wireframe: true });
}

function setupStage() {
    // The hemispheric light of the Babylon.js sample is an ambient light here.
    app.scene.ambientLight = new pc.Color(0.5, 0.5, 0.5);
    const light = new pc.Entity('sun');
    light.addComponent('light', {
        type: 'directional', color: pc.Color.WHITE, intensity: 0.85,
        castShadows: true, shadowBias: 0.2, shadowDistance: 4,
        normalOffsetBias: 0.03, shadowResolution: 2048
    });
    // The light shines along (-0.5, -1, -0.4) of the Babylon.js sample.
    light.setRotation(alignFromY(toPcVector(new V3(0.5, 1, 0.4))));
    app.root.addChild(light);
    camera = new pc.Entity('camera');
    camera.addComponent('camera', {
        clearColor: new pc.Color(0.97, 0.98, 0.99), fov: VIEW.fov, nearClip: 0.02, farClip: 100
    });
    app.root.addChild(camera);
    const lines = [];
    for (let i = -6; i <= 6; i++) {
        lines.push([new V3(i / 2, 0.002, -3), new V3(i / 2, 0.002, 3)]);
        lines.push([new V3(-3, 0.002, i / 2), new V3(3, 0.002, i / 2)]);
    }
    createLines(app.root, 'grid-half-metre', lines, '#bac7d8');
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
        elevation = Scalar.Clamp(elevation + (event.clientY - lastY) * 0.2, VIEW.lowest, VIEW.highest);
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
        distance = Scalar.Clamp(distance * Math.exp(event.deltaY * 0.001), VIEW.nearest, VIEW.farthest);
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

function resizeCanvas() {
    const bounds = canvas.parentElement.getBoundingClientRect();
    app.resizeCanvas(Math.round(bounds.width), Math.round(bounds.height));
}

// What PlayCanvas and Bullet hold: a reset, and the parts that the Auto Demo
// puts back, must bring these numbers back.
function counts() {
    const world = app.systems.rigidbody.dynamicsWorld;
    return {
        bodies: Object.keys(app.systems.rigidbody.store).length,
        collisions: Object.keys(app.systems.collision.store).length,
        joints: Object.keys(app.systems.joint.store).length,
        renderComponents: app.root.findComponents('render').length,
        entities: app.root.find(function () { return true; }).length,
        bulletObjects: typeof world.getNumCollisionObjects === 'function' ? world.getNumCollisionObjects() : null,
        bulletConstraints: typeof world.getNumConstraints === 'function' ? world.getNumConstraints() : null
    };
}

// The tests of this stack use the page through this object. Points and
// rotations are in the left-handed frame of the Babylon.js sample.
window.sample = {
    TIME_STEP, DEG, GRAVITY, JOINT_GAIN, SPEED_MARGIN, READY, HEIGHTS, PEDESTAL, UPPER, FOREARM, QUILL, TOOL,
    CUP_FRICTION, PART_FRICTION, BULLET_FRICTION, CUP_SIDES, SOLVER, VACUUM, SEAL, REST, GROUP, HOME_JOINTS, VIEW,
    PLAYCANVAS_VERSION, AMMO_URLS, LeftHanded,
    get app() { return app; },
    get device() { return device; },
    get camera() { return camera; },
    get robot() { return robot; },
    get cell() { return cell; },
    get floor() { return floor; },
    get parts() { return parts; },
    get task() { return task; },
    get trajectory() { return trajectory; },
    get stats() { return stats; },
    get vacuum() { return vacuum; },
    get message() { return message; },
    get programName() { return programName; },
    get toolSpeed() { return toolSpeed; },
    get autoDemo() { return autoDemo; },
    get paused() { return paused; },
    get physicsTicks() { return physicsTicks; },
    get shapesVisible() { return shapesVisible; },
    get demoStage() { return demoStage; },
    toPcVector, toPcQuaternion, rotate, yawOf, bodyPose, frameOf, speedsOf, allBodies,
    partPose, toolFrame, measuredJoints, commandJoints, physicalTool, commandToolPoint, toolError,
    vacuumCapacity, placementError, formDifference, runProgram, runStage, resetParts, setDemo, setPaused,
    setPhysicsShapes, setTrails, setReachLines, updateReadouts, resetSimulation, stepOnce, counts,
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
    // Moves a part by `offset` (m, left-handed) before a program starts.
    shiftPart(part, offset) {
        const pose = partPose(part);
        part.entity.rigidbody.teleport(toPcVector(pose.position.add(offset)), toPcQuaternion(pose.rotation));
    },
    advanceFrame(milliseconds) {
        loop.advance(milliseconds / 1000);
    },
    stopLoop() { manualMode = true; loop.stop(); },
    startLoop() { manualMode = false; loop.start(); }
};

async function init() {
    await loadAmmo();
    ammoForce = new Ammo.btVector3(0, 0, 0);
    ammoPoint = new Ammo.btVector3(0, 0, 0);
    const graphics = await createApp(canvas, new URLSearchParams(location.search).get('renderer') || 'auto');
    app = graphics.app;
    device = graphics.device;
    app.start();
    configurePhysics(app, TIME_STEP);
    app.systems.rigidbody.gravity.set(0, -GRAVITY, 0);
    createMaterials();
    setupStage();
    createWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    app.on('update', function (dt) {
        try {
            if (!manualMode) {
                loop.advance(dt);
            }
            updateReadouts();
        } catch (error) {
            manualMode = true;
            reportError(error);
        }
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
