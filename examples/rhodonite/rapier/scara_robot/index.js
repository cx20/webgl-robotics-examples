import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    DEG, FixedStepLoop, RAPIER_VERSION, RHODONITE_VERSION, createApp, createMaterial, createMesh, createStage,
    disposeEntities, loadRapier, mirrorPoint, mirrorRotation, quaternionFromAxis, refreshEntities, render,
    rotateVector
} from '../rhodonite-rapier-common.js?v=20261202b';

// The kinematics, the moves, the programs and every value that the panel
// shows are in the left-handed frame of the Babylon.js sample. Points and
// rotations are mirrored in Z (mirrorPoint, mirrorRotation) where they meet
// Rhodonite and Rapier.
const TIME_STEP = 1 / 240;
const GRAVITY = 9.81;
// Joint servo: velocity command = command rate + gain * position error,
// executed by the Rapier velocity motor inside the effort of the joint. A motor
// may run this much faster than the speed of its joint to catch up.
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

// Vacuum: the force that holds a part is pressure * cup area * efficiency.
// It builds up with a time constant (s) once the cup has sealed.
const VACUUM = { pressure: 5, minPressure: 0, maxPressure: 15, efficiency: 0.9, rise: 0.03 };
// The cup seals on a part whose face is this near (m) and this parallel
// (deg), and the seal breaks beyond the second pair of values. The cup has to
// lie on the face with all of its rim, give or take `rim` (m).
const SEAL = { gap: 0.007, tilt: 5, breakGap: 0.010, breakTilt: 12, rim: 0.002 };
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

// Rapier settings. Solver iterations of the world, and the depth (m) to
// which contacts may sink into each other before Rapier pushes them apart:
// its default of 5 mm is a quarter of the thickness of a part.
const SOLVER = { iterations: 16, pgsIterations: 2, allowedError: 0.0005 };
// Damping of the velocity motors (N s/m, N m s/rad): the motor force is this
// times the error of the joint speed, inside the effort of the joint. It is
// so large that a motor holds its speed as a Havok velocity motor does.
const MOTOR_DAMPING = 1e5;
// The tool trails are tubes of short pieces: a piece is added when the point
// has moved this far (m), and a trail keeps this many pieces.
const TRAIL = { spacing: 0.008, pieces: 200 };

const canvas = document.getElementById('c');
let app;
let stage;
let loop;
let world;
let robot;
let cell;
let parts;
let task;
let stats;
let commandTrail;
let physicalTrail;
let reachLines;
// Every Rhodonite entity of the world, the meshes that follow a body, and
// the wireframes of the colliders.
let entities = [];
let visuals = [];
let shapeOverlays = [];
const materials = {};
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
let manualMode = false;
let failed = false;
let lastFrameTime = 0;

if (Math.abs(HEIGHTS.stroke - QUILL.below - TOOL.length - ScaraKinematics.geometry.toolHeight) > 1e-9) {
    throw new Error('The heights of the arm do not agree with ScaraKinematics.');
}

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    failed = true;
    loop?.stop();
}

// A vector of the left-handed frame, with the few operations of the
// Babylon.js vectors that the sample uses.
class Vec3 {
    constructor(x = 0, y = 0, z = 0) {
        this.x = x;
        this.y = y;
        this.z = z;
    }

    static from(value) {
        return new Vec3(value.x, value.y, value.z);
    }

    static Dot(a, b) {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    static Distance(a, b) {
        return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
    }

    add(v) {
        return new Vec3(this.x + v.x, this.y + v.y, this.z + v.z);
    }

    subtract(v) {
        return new Vec3(this.x - v.x, this.y - v.y, this.z - v.z);
    }

    scale(s) {
        return new Vec3(this.x * s, this.y * s, this.z * s);
    }

    length() {
        return Math.hypot(this.x, this.y, this.z);
    }

    lengthSquared() {
        return this.x * this.x + this.y * this.y + this.z * this.z;
    }

    clone() {
        return new Vec3(this.x, this.y, this.z);
    }

    asArray() {
        return [this.x, this.y, this.z];
    }
}

const IDENTITY = Object.freeze({ x: 0, y: 0, z: 0, w: 1 });
const AXIS_X = new Vec3(1, 0, 0);
const AXIS_Y = new Vec3(0, 1, 0);

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

function rotate(vector, quaternion) {
    return Vec3.from(rotateVector(vector, quaternion));
}

function conjugate(q) {
    return { x: -q.x, y: -q.y, z: -q.z, w: q.w };
}

// The pose of a Rapier body in the left-handed frame: `position` and
// `rotationQuaternion`, as a Babylon.js mesh has them.
function bodyView(body) {
    return {
        body: body,
        get position() { return Vec3.from(mirrorPoint(body.translation())); },
        get rotationQuaternion() { return mirrorRotation(body.rotation()); }
    };
}

function localPoint(view, point) {
    return rotate(point.subtract(view.position), conjugate(view.rotationQuaternion));
}

function worldPoint(view, local) {
    return view.position.add(rotate(local, view.rotationQuaternion));
}

// The rotation of a body that is turned by `degrees` in the plan view of
// ScaraKinematics: counter-clockwise seen from above, from X toward Z. In the
// left-handed frame that is a turn about the axis that points down.
function yawRotation(degrees) {
    return quaternionFromAxis(AXIS_Y, -degrees);
}

// Yaw (deg) of a body that stands upright.
function yawOf(quaternion) {
    const axis = rotate(AXIS_X, quaternion);
    return Math.atan2(axis.z, axis.x) / DEG;
}

function bodySpeed(body) {
    const v = body.linvel();
    return Math.hypot(v.x, v.y, v.z);
}

function angularSpeed(body) {
    const w = body.angvel();
    return Math.hypot(w.x, w.y, w.z);
}

// Joint positions to the frames of the links (left-handed).
function armFrames(positions) {
    const pose = ScaraKinematics.forward(positions);
    return {
        upper: yawRotation(positions[0]),
        forearm: yawRotation(positions[0] + positions[1]),
        tool: yawRotation(pose.yaw),
        shoulder: new Vec3(0, HEIGHTS.shoulder, 0),
        elbow: new Vec3(pose.elbow.x, HEIGHTS.elbow, pose.elbow.z),
        stroke: new Vec3(pose.x, HEIGHTS.stroke, pose.z),
        quill: new Vec3(pose.x, HEIGHTS.stroke - positions[2], pose.z),
        toolJoint: new Vec3(pose.x, HEIGHTS.stroke - QUILL.below - positions[2], pose.z)
    };
}

// Materials are made once, for every colour, and kept across Reset.
function material(hex) {
    const key = 'lit' + hex;
    materials[key] = materials[key] || createMaterial(app.engine, hex);
    return materials[key];
}

function unlitMaterial(hex) {
    const key = 'unlit' + hex;
    materials[key] = materials[key] || createMaterial(app.engine, hex, { lighting: false });
    return materials[key];
}

function meshOptions(geometry, materialValue) {
    return geometry.type === 'box'
        ? { type: 'box', size: { x: geometry.size[0], y: geometry.size[1], z: geometry.size[2] }, material: materialValue }
        : { type: 'cylinder', radius: geometry.radius, height: geometry.height, radialSegments: geometry.segments,
            material: materialValue };
}

// A mesh that follows a body, `offset` away from its origin (left-handed,
// in the frame of the body), or that stands still at `position`.
function addMesh(geometry, color, body, offset, position) {
    const entity = createMesh(app.engine, meshOptions(geometry, material(color)));
    entities.push(entity);
    if (body) {
        visuals.push({ entity: entity, body: body, offset: mirrorPoint(offset || new Vec3()) });
    } else {
        const p = mirrorPoint(position);
        entity.position = Rn.Vector3.fromCopy3(p.x, p.y, p.z);
    }
    return entity;
}

// Lines between pairs of points (left-handed).
function addLines(segments, hex) {
    const data = [];
    for (const segment of segments) {
        const a = mirrorPoint(segment[0]);
        const b = mirrorPoint(segment[1]);
        data.push(a.x, a.y, a.z, b.x, b.y, b.z);
    }
    const primitive = Rn.Primitive.createPrimitive(app.engine, {
        attributes: [new Float32Array(data)],
        attributeSemantics: [Rn.VertexAttribute.Position.XYZ],
        primitiveMode: Rn.PrimitiveMode.Lines,
        material: unlitMaterial(hex)
    });
    const entity = Rn.MeshHelper.createShape(app.engine, primitive);
    entities.push(entity);
    return entity;
}

function shapeVolume(shape) {
    return shape.type === 'box'
        ? shape.size[0] * shape.size[1] * shape.size[2]
        : Math.PI * shape.radius * shape.radius * shape.height;
}

// A Rapier body with a collider for every shape. A shape is a box { size }
// or a cylinder { radius, height } about the Y axis of the body, `offset`
// away from its origin. `massFrame` gives the mass properties of a body
// whose colliders have none. Every collider gets a wireframe for Show
// Physics Shapes. Rapier boxes and cylinders are exact; the Babylon.js sample
// uses hulls only because Havok rounds the edges of its boxes and cylinders.
// A Rapier hull of the 16-sided prism of the Babylon.js cup does not do here:
// its contact with the top of a part held four of its five points on one
// side of the cup, and the part rocked off the cup in the LIN stage.
function addBody(options) {
    const dynamic = options.mass > 0;
    const description = dynamic ? RAPIER.RigidBodyDesc.dynamic() : RAPIER.RigidBodyDesc.fixed();
    const position = mirrorPoint(options.position);
    description.setTranslation(position.x, position.y, position.z)
        .setRotation(mirrorRotation(options.rotation || IDENTITY));
    if (dynamic) {
        // As the always active bodies of the Babylon.js sample.
        description.setLinearDamping(0.05).setAngularDamping(0.1).setCanSleep(false);
        if (options.massFrame) {
            description.setAdditionalMassProperties(options.mass, mirrorPoint(options.massFrame.center),
                options.massFrame.inertia, IDENTITY);
        }
    }
    const body = world.createRigidBody(description);
    const volume = options.shapes.reduce(function (sum, shape) { return sum + shapeVolume(shape); }, 0);
    const overlays = [];
    const colliders = options.shapes.map(function (shape) {
        const collider = shape.type === 'box'
            ? RAPIER.ColliderDesc.cuboid(shape.size[0] / 2, shape.size[1] / 2, shape.size[2] / 2)
            : RAPIER.ColliderDesc.cylinder(shape.height / 2, shape.radius);
        if (shape.offset) {
            const offset = mirrorPoint(shape.offset);
            collider.setTranslation(offset.x, offset.y, offset.z);
        }
        // Havok combines two frictions with their minimum.
        collider.setFriction(shape.friction).setFrictionCombineRule(RAPIER.CoefficientCombineRule.Min)
            .setRestitution(0)
            .setCollisionGroups(((shape.group & 0xffff) << 16) | (shape.mask & 0xffff));
        if (dynamic) {
            collider.setDensity(options.massFrame ? 0 : options.mass / volume);
        }
        const created = world.createCollider(collider, body);
        const entity = createMesh(app.engine, meshOptions(shape, materials.shape));
        entity.getSceneGraph().isVisible = shapesVisible;
        entities.push(entity);
        shapeOverlays.push({ entity: entity, collider: created });
        overlays.push(entity);
        return created;
    });
    return { name: options.name, body: body, colliders: colliders, mass: options.mass, view: bodyView(body),
        overlays: overlays };
}

// The arm stands on its pedestal, which does not move: the upper arm and the
// forearm turn about vertical axes, the quill slides through the forearm, and
// the tool turns at the end of the quill. Each joint is a Rapier impulse
// joint with its limits and a velocity motor inside the effort of the joint.
function createRobot() {
    const frames = armFrames(HOME_JOINTS);
    const armShape = { friction: 0.6, group: GROUP.arm, mask: GROUP.part };

    function link(name, geometry, position, rotation, mass, color) {
        const record = addBody({ name: name, position: position, rotation: rotation, mass: mass,
            shapes: [Object.assign({}, armShape, geometry)] });
        addMesh(geometry, color, record.body);
        return record;
    }

    const plateHeight = PEDESTAL.plateHeight;
    const plate = link('pedestal-plate', { type: 'box', size: [PEDESTAL.plate, plateHeight, PEDESTAL.plate] },
        new Vec3(0, plateHeight / 2, 0), IDENTITY, 0, '#48576b');
    const pedestal = link('pedestal',
        { type: 'cylinder', radius: PEDESTAL.radius, height: HEIGHTS.shoulder - plateHeight, segments: 48 },
        new Vec3(0, (HEIGHTS.shoulder + plateHeight) / 2, 0), IDENTITY, 0, '#48576b');
    const upperLength = ScaraKinematics.geometry.upper;
    const forearmLength = ScaraKinematics.geometry.forearm;
    const upper = link('upper-arm', { type: 'box', size: [UPPER.length, UPPER.thickness, UPPER.width] },
        frames.shoulder.add(rotate(new Vec3(upperLength / 2, UPPER.thickness / 2, 0), frames.upper)),
        frames.upper, UPPER.mass, '#387ace');
    const forearm = link('forearm', { type: 'box', size: [FOREARM.length, FOREARM.thickness, FOREARM.width] },
        frames.elbow.add(rotate(new Vec3(forearmLength / 2, FOREARM.thickness / 2, 0), frames.forearm)),
        frames.forearm, FOREARM.mass, '#e89538');
    // The housing of the stroke and tool motors, and a cap on the shoulder axis.
    addMesh({ type: 'box', size: [0.12, 0.14, 0.12] }, '#5b6b80', forearm.body,
        new Vec3(0.05 - forearmLength / 2, FOREARM.thickness / 2 + 0.07, 0));
    addMesh({ type: 'cylinder', radius: 0.05, height: 0.012, segments: 32 }, '#233247', upper.body,
        new Vec3(-upperLength / 2, UPPER.thickness / 2 + 0.006, 0));
    const quill = link('quill', { type: 'cylinder', radius: QUILL.radius, height: QUILL.length, segments: 24 },
        frames.quill.add(new Vec3(0, QUILL.center, 0)), frames.forearm, QUILL.mass, '#c4ccd6');

    // The tool is one body: the plate and the cup are its colliders. Its
    // frame is the middle of the plate.
    const toolPlate = TOOL.plate;
    const cup = TOOL.cup;
    const stemLength = TOOL.length - toolPlate.thickness - cup.height;
    const stemCenter = -toolPlate.thickness / 2 - stemLength / 2;
    const cupCenter = toolPlate.thickness / 2 - TOOL.length + cup.height / 2;
    // Mass, centre of mass and moments of inertia of the plate, the stem and
    // the cup together, for a mass of 1 as in the Babylon.js sample.
    const pieces = [
        { mass: toolPlate.mass, y: 0,
            x: (toolPlate.thickness * toolPlate.thickness + toolPlate.width * toolPlate.width) / 12,
            turn: (toolPlate.length * toolPlate.length + toolPlate.width * toolPlate.width) / 12,
            z: (toolPlate.length * toolPlate.length + toolPlate.thickness * toolPlate.thickness) / 12 },
        { mass: TOOL.stem.mass, y: stemCenter, x: stemLength * stemLength / 12, turn: 0, z: stemLength * stemLength / 12 },
        { mass: cup.mass, y: cupCenter, x: (3 * cup.radius * cup.radius + cup.height * cup.height) / 12,
            turn: cup.radius * cup.radius / 2, z: (3 * cup.radius * cup.radius + cup.height * cup.height) / 12 }
    ];
    const toolMass = pieces.reduce(function (sum, piece) { return sum + piece.mass; }, 0);
    const toolCenter = pieces.reduce(function (sum, piece) { return sum + piece.mass * piece.y; }, 0) / toolMass;
    const inertia = new Vec3();
    for (const piece of pieces) {
        const offset = (piece.y - toolCenter) * (piece.y - toolCenter);
        inertia.x += piece.mass * (piece.x + offset) / toolMass;
        inertia.y += piece.mass * piece.turn / toolMass;
        inertia.z += piece.mass * (piece.z + offset) / toolMass;
    }
    const toolShape = { friction: CUP_FRICTION, group: GROUP.tool, mask: GROUP.table | GROUP.part };
    const toolSize = [toolPlate.length, toolPlate.thickness, toolPlate.width];
    // Rapier takes the moments for the mass of the body. The principal axes
    // are the axes of the tool, so the mirror leaves them as they are.
    const tool = addBody({ name: 'tool',
        position: frames.toolJoint.add(new Vec3(0, -toolPlate.thickness / 2, 0)), rotation: frames.tool,
        mass: toolMass, massFrame: { center: new Vec3(0, toolCenter, 0), inertia: inertia.scale(toolMass) },
        shapes: [Object.assign({ type: 'box', size: toolSize }, toolShape),
            Object.assign({ type: 'cylinder', radius: cup.radius, height: cup.height, offset: new Vec3(0, cupCenter, 0) },
                toolShape)] });
    addMesh({ type: 'box', size: toolSize }, '#20a69a', tool.body);
    addMesh({ type: 'cylinder', radius: TOOL.stem.radius, height: stemLength, segments: 16 }, '#c4ccd6', tool.body,
        new Vec3(0, stemCenter, 0));
    addMesh({ type: 'cylinder', radius: cup.radius, height: cup.height, segments: 32 }, '#1f2733', tool.body,
        new Vec3(0, cupCenter, 0));

    // Every joint axis points down in the left-handed frame: a positive angle
    // is then counter-clockwise in the plan view, and a positive stroke is
    // downward. Mirrored, the axis of a turn points up (it is an axial
    // vector) and the stroke still goes down. All links stand upright, so the
    // axes are the same in the frames of the bodies. Rapier counts an angle
    // from the pose in which both bodies have the same rotation, and the
    // stroke from the pose in which the anchors meet: the zero of every joint
    // is that of ScaraKinematics.
    const DOWN = new Vec3(0, -1, 0);
    function joint(index, parent, child, parentPoint, childPoint) {
        const spec = ScaraKinematics.joints[index];
        const prismatic = spec.unit === 'm';
        const scale = prismatic ? 1 : DEG;
        const pivotA = localPoint(parent.view, parentPoint);
        const pivotB = localPoint(child.view, childPoint);
        const axis = prismatic ? { x: 0, y: -1, z: 0 } : { x: 0, y: 1, z: 0 };
        const data = prismatic
            ? RAPIER.JointData.prismatic(mirrorPoint(pivotA), mirrorPoint(pivotB), axis)
            : RAPIER.JointData.revolute(mirrorPoint(pivotA), mirrorPoint(pivotB), axis);
        data.limitsEnabled = true;
        data.limits = [spec.min * scale, spec.max * scale];
        const constraint = world.createImpulseJoint(data, parent.body, child.body, true);
        constraint.setLimits(spec.min * scale, spec.max * scale);
        constraint.setContactsEnabled(false);
        constraint.configureMotorModel(RAPIER.MotorModel.ForceBased);
        constraint.setMotorMaxForce(spec.effort);
        constraint.configureMotorVelocity(0, MOTOR_DAMPING);
        return { spec: spec, index: index, constraint: constraint, parent: parent.view, child: child.view, axis: DOWN,
            prismatic: prismatic, scale: scale, pivotA: pivotA, pivotB: pivotB, command: HOME_JOINTS[index],
            commandRate: 0 };
    }
    const joints = [
        joint(0, pedestal, upper, frames.shoulder, frames.shoulder),
        joint(1, upper, forearm, frames.elbow, frames.elbow),
        joint(2, forearm, quill, frames.stroke, frames.quill),
        joint(3, quill, tool, frames.toolJoint, frames.toolJoint)
    ];
    return { joints: joints, tool: tool.view, toolBody: tool.body,
        records: [plate, pedestal, upper, forearm, quill, tool],
        bodies: [plate.body, pedestal.body, upper.body, forearm.body, quill.body, tool.body] };
}

// The table with the feeder and pallet plates, and the lines on them.
function createCell() {
    const records = [];
    const TABLE = ScaraPrograms.TABLE;
    const thickness = ScaraPrograms.PLATE_THICKNESS;
    function slab(name, x, z, depth, width, top, height, color) {
        const geometry = { type: 'box', size: [depth, height, width] };
        const record = addBody({ name: name, position: new Vec3(x, top - height / 2, z), mass: 0,
            shapes: [Object.assign({ friction: 0.8, group: GROUP.table, mask: GROUP.part | GROUP.tool }, geometry)] });
        addMesh(geometry, color, record.body);
        records.push(record);
        return record;
    }
    slab('table', TABLE.x, TABLE.z, TABLE.depth, TABLE.width, TABLE.height, 0.03, '#93a3b8');
    const FEEDER = ScaraPrograms.FEEDER;
    const PALLET = ScaraPrograms.PALLET;
    slab('feeder-plate', FEEDER.x, FEEDER.z, FEEDER.depth, FEEDER.width, TABLE.height + thickness, thickness, '#dbe4ee');
    slab('pallet-plate', PALLET.x, PALLET.z, PALLET.depth, PALLET.width, TABLE.height + thickness, thickness, '#f0e2c4');
    for (const x of [-1, 1]) {
        for (const z of [-1, 1]) {
            addMesh({ type: 'box', size: [0.04, TABLE.height - 0.03, 0.04] }, '#7c8a9d', null, null,
                new Vec3(TABLE.x + x * (TABLE.depth / 2 - 0.04), (TABLE.height - 0.03) / 2,
                    TABLE.z + z * (TABLE.width / 2 - 0.04)));
        }
    }
    // The outline of every place, a cross at the points A and B, and the edge
    // of the reach in both arm forms.
    const PART = ScaraPrograms.PART;
    const lift = 0.0012;
    const outlines = [];
    for (const place of ScaraPrograms.feeder.concat(ScaraPrograms.pallet, [ScaraPrograms.heavy])) {
        const turn = yawRotation(place.yaw);
        const corners = [[-1, -1], [1, -1], [1, 1], [-1, 1], [-1, -1]].map(function (corner) {
            return rotate(new Vec3(corner[0] * (PART.length / 2 + 0.004), 0, corner[1] * (PART.width / 2 + 0.004)), turn)
                .add(new Vec3(place.x, place.surface + lift, place.z));
        });
        for (let i = 0; i < 4; i++) {
            outlines.push([corners[i], corners[i + 1]]);
        }
    }
    for (const point of [ScaraPrograms.pointA, ScaraPrograms.pointB]) {
        outlines.push([new Vec3(point.x - 0.02, TABLE.height + lift, point.z),
            new Vec3(point.x + 0.02, TABLE.height + lift, point.z)]);
        outlines.push([new Vec3(point.x, TABLE.height + lift, point.z - 0.02),
            new Vec3(point.x, TABLE.height + lift, point.z + 0.02)]);
    }
    addLines(outlines, '#56677c');
    reachLines = [ScaraKinematics.RIGHTY, ScaraKinematics.LEFTY].map(function (form) {
        const points = ScaraKinematics.workspaceOutline(form, 3).map(function (point) {
            return new Vec3(point[0], TABLE.height + thickness + lift + (form > 0 ? 0.0006 : 0), point[1]);
        });
        const segments = [];
        for (let i = 0; i + 1 < points.length; i++) {
            segments.push([points[i], points[i + 1]]);
        }
        return addLines(segments, FORM_COLORS[form]);
    });
    return { records: records };
}

function createPart(key, place, mass, color) {
    const PART = ScaraPrograms.PART;
    const geometry = { type: 'box', size: [PART.length, PART.thickness, PART.width] };
    const record = addBody({ name: 'part-' + key, position: new Vec3(place.x, place.surface + PART.thickness / 2, place.z),
        rotation: yawRotation(place.yaw), mass: mass,
        shapes: [Object.assign({ friction: PART_FRICTION, group: GROUP.part,
            mask: GROUP.world | GROUP.table | GROUP.part | GROUP.tool | GROUP.arm }, geometry)] });
    const mesh = addMesh(geometry, color, record.body);
    // `view` stands for the mesh of the Babylon.js sample: its position and
    // rotationQuaternion, in the left-handed frame.
    return { key: key, mass: mass, body: record.body, view: record.view, record: record,
        entities: [mesh].concat(record.overlays) };
}

// Deletes Rhodonite entities of the world.
function removeEntities(list) {
    const gone = new Set(list);
    entities = entities.filter(function (entity) { return !gone.has(entity); });
    visuals = visuals.filter(function (entry) { return !gone.has(entry.entity); });
    shapeOverlays = shapeOverlays.filter(function (entry) { return !gone.has(entry.entity); });
    disposeEntities(app.engine, list.slice());
}

function disposeParts() {
    for (const part of parts || []) {
        world.removeRigidBody(part.body);
        removeEntities(part.entities);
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
    syncVisuals();
    refreshEntities(app, entities);
}

// The rotation that turns the Y axis to `direction` (a unit vector).
function alignFromY(direction) {
    const cross = { x: direction.z, y: 0, z: -direction.x };
    const length = Math.hypot(cross.x, cross.z);
    if (length < 1e-9) {
        return direction.y >= 0 ? IDENTITY : { x: 1, y: 0, z: 0, w: 0 };
    }
    return quaternionFromAxis(cross, Math.atan2(length, direction.y) / DEG);
}

// The trail of a point: a tube of short pieces along its path, as the
// TrailMesh of the Babylon.js sample. The pieces are not lit, so the tube has
// one colour.
function createTrail(radius, hex) {
    const pieces = [];
    for (let i = 0; i < TRAIL.pieces; i++) {
        const entity = createMesh(app.engine, { type: 'cylinder', radius: radius, height: 1, radialSegments: 8,
            material: unlitMaterial(hex) });
        entity.getSceneGraph().isVisible = false;
        entities.push(entity);
        pieces.push(entity);
    }
    return {
        pieces: pieces,
        next: 0,
        used: 0,
        last: null,
        visible: true,
        // Adds the position of the point (left-handed) to the trail.
        add(position) {
            if (!this.last) {
                this.last = position.clone();
                return;
            }
            const step = position.subtract(this.last);
            const length = step.length();
            if (length < TRAIL.spacing) {
                return;
            }
            const entity = pieces[this.next];
            this.next = (this.next + 1) % pieces.length;
            this.used = Math.min(this.used + 1, pieces.length);
            const middle = mirrorPoint(this.last.add(step.scale(0.5)));
            const rotation = alignFromY(mirrorPoint(step.scale(1 / length)));
            entity.position = Rn.Vector3.fromCopy3(middle.x, middle.y, middle.z);
            entity.rotation = Rn.Quaternion.fromCopy4(rotation.x, rotation.y, rotation.z, rotation.w);
            entity.scale = Rn.Vector3.fromCopy3(1, length, 1);
            entity.getSceneGraph().isVisible = this.visible;
            this.last = position.clone();
        },
        setVisible(visible) {
            this.visible = visible;
            for (let i = 0; i < this.used; i++) {
                pieces[i].getSceneGraph().isVisible = visible;
            }
        }
    };
}

// `placements` holds the last parts that were put down; the counts and the
// largest errors cover all of them.
function freshStats() {
    return { loops: 0, failures: 0, placed: 0, placements: [], largestPlacement: 0, largestAngle: 0,
        stages: {}, forms: [], cycles: [], largestSlip: 0, largestToolError: 0 };
}

// The floor of the Babylon.js sample: 6 m across, with a line every half
// metre.
function createFloor() {
    const geometry = { type: 'box', size: [6, 0.10, 6] };
    const record = addBody({ name: 'floor', position: new Vec3(0, -0.05, 0), mass: 0,
        shapes: [Object.assign({ friction: 0.8, group: GROUP.world, mask: GROUP.part }, geometry)] });
    addMesh(geometry, '#e2e8f0', record.body);
    for (let i = -6; i <= 6; i++) {
        addMesh({ type: 'box', size: [0.006, 0.002, 6] }, '#bac7d8', null, null, new Vec3(i / 2, 0.001, 0));
        addMesh({ type: 'box', size: [6, 0.002, 0.006] }, '#bac7d8', null, null, new Vec3(0, 0.001, i / 2));
    }
    return record;
}

function createWorld() {
    world = new RAPIER.World({ x: 0, y: -GRAVITY, z: 0 });
    world.timestep = TIME_STEP;
    world.integrationParameters.numSolverIterations = SOLVER.iterations;
    world.integrationParameters.numInternalPgsIterations = SOLVER.pgsIterations;
    world.integrationParameters.normalizedAllowedLinearError = SOLVER.allowedError;
    entities = [];
    visuals = [];
    shapeOverlays = [];
    const floor = createFloor();
    trajectory = null;
    lastToolPoint = null;
    toolSpeed = 0;
    carryAnchor = null;
    marks = { begin: 0, planned: 0, cycle: null };
    vacuum = { on: false, pressure: VACUUM.pressure, level: 0, force: 0, part: null, lastPart: null, gap: 0 };
    robot = createRobot();
    cell = createCell();
    cell.records.push(floor);
    commandTrail = createTrail(0.0015, '#d32955');
    physicalTrail = createTrail(0.002, '#2563eb');
    parts = [];
    task = new ScaraTask({ move: startMove, vacuum: setVacuum, mark: mark, failed: programFailed });
    stats = freshStats();
    syncVisuals();
    refreshEntities(app, entities);
}

// Position of a joint as the bodies have it: an angle in degrees, or the
// stroke in m.
function measureJoint(joint) {
    if (joint.prismatic) {
        const offset = worldPoint(joint.child, joint.pivotB).subtract(worldPoint(joint.parent, joint.pivotA));
        return Vec3.Dot(offset, rotate(joint.axis, joint.parent.rotationQuaternion));
    }
    const parent = joint.parent.rotationQuaternion;
    const child = joint.child.rotationQuaternion;
    // conjugate(parent) * child
    const relative = {
        x: parent.w * child.x - parent.x * child.w - parent.y * child.z + parent.z * child.y,
        y: parent.w * child.y + parent.x * child.z - parent.y * child.w - parent.z * child.x,
        z: parent.w * child.z - parent.x * child.y + parent.y * child.x - parent.z * child.w,
        w: parent.w * child.w + parent.x * child.x + parent.y * child.y + parent.z * child.z
    };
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

// The tool point of the bodies: the middle of the face of the cup, the
// direction in which the cup looks, and the yaw of the tool.
function physicalTool() {
    const rotation = robot.tool.rotationQuaternion;
    const position = robot.tool.position;
    return {
        point: position.add(rotate(new Vec3(0, TOOL.plate.thickness / 2 - TOOL.length, 0), rotation)),
        down: rotate(new Vec3(0, -1, 0), rotation),
        yaw: yawOf(rotation)
    };
}

// The tool point that the joint commands ask for.
function commandToolPoint() {
    const pose = ScaraKinematics.forward(commandJoints());
    return new Vec3(pose.x, pose.height, pose.z);
}

function toolError() {
    return Vec3.Distance(commandToolPoint(), physicalTool().point);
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
            joint.command = clamp(joints[index], joint.spec.min, joint.spec.max);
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
// point of the face under the middle of the cup.
function sealMetrics(part, tool) {
    const PART = ScaraPrograms.PART;
    const position = part.view.position;
    const rotation = part.view.rotationQuaternion;
    let normal = rotate(AXIS_Y, rotation);
    if (Vec3.Dot(normal, tool.down) > 0) {
        normal = normal.scale(-1);
    }
    const offset = tool.point.subtract(position);
    const gap = Vec3.Dot(offset, normal) - PART.thickness / 2;
    const local = rotate(offset, conjugate(rotation));
    const reach = TOOL.cup.radius - SEAL.rim;
    return {
        gap: gap,
        tilt: Math.acos(clamp(-Vec3.Dot(normal, tool.down), -1, 1)) / DEG,
        inside: Math.abs(local.x) <= PART.length / 2 - reach && Math.abs(local.z) <= PART.width / 2 - reach,
        point: tool.point.subtract(normal.scale(gap))
    };
}

// The vacuum holds a part with a limited force: it pulls the part against the
// cup, and the cup toward the part. Nothing else joins the two, so the
// friction of the cup carries the part sideways. The pull is a Rapier force,
// which acts through the whole step as gravity does, and which stays until it
// is reset: every step resets it and adds it anew. Rapier divides a step into
// substeps; an impulse of force * step, given before the step, pressed the
// part against the cup only in the first substep, and the friction of the
// cup could not carry it in the others. A force at a point also adds a
// torque, and Rapier keeps that torque until resetTorques: reset with the
// forces only, the torque of a pull a hair off the centre grew step after
// step and turned the part off the cup.
function updateVacuum(dt) {
    for (const part of parts) {
        part.body.resetForces(false);
        part.body.resetTorques(false);
    }
    robot.toolBody.resetForces(false);
    robot.toolBody.resetTorques(false);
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
        // On the part at the face under the cup, and on the tool at the face
        // of the cup.
        const pull = tool.down.scale(-vacuum.force);
        vacuum.part.body.addForceAtPoint(mirrorPoint(pull), mirrorPoint(metrics.point), true);
        robot.toolBody.addForceAtPoint(mirrorPoint(pull.scale(-1)), mirrorPoint(tool.point), true);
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
    return localPoint(robot.tool, part.view.position);
}

// How far a part lies from a place (m), and how far it is turned (deg). A
// part looks the same after half a turn.
function placementError(part, place) {
    const position = part.view.position;
    const turned = ScaraKinematics.wrap(2 * (yawOf(part.view.rotationQuaternion) - place.yaw)) / 2;
    return { distance: Math.hypot(position.x - place.x, position.z - place.z), angle: Math.abs(turned) };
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
            joint.command = clamp(measured[index], joint.spec.min, joint.spec.max);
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
    return {
        ready: !trajectory && jointsSettled(measured) && toolSpeed < READY.speed,
        holding: vacuum.part !== null,
        released: !vacuum.part && (!last || bodySpeed(last.body) < REST.speed && angularSpeed(last.body) < REST.turn)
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
    const failure = task.state === 'FAILED';
    if (stage) {
        stats.stages[stage.key] = { seconds: task.seconds - marks.begin, planned: marks.planned, failed: failure,
            failure: task.failure };
    }
    if (failure) {
        const expected = stage && stage.fails;
        message = (expected ? 'Failed, as it should: ' : 'Failed: ') + task.failure + '.';
        if (!expected) {
            stats.failures++;
        }
    } else if (task.state === 'DONE') {
        message = stage ? stage.name + ': done in ' + (task.seconds - marks.begin).toFixed(1) + ' s.' : 'Done.';
    }
    demoWait = failure ? DEMO_FAILURE_SECONDS : DEMO_PAUSE_SECONDS;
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
    toolSpeed = lastToolPoint ? Vec3.Distance(tool.point, lastToolPoint) / dt : 0;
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
        const velocity = clamp(joint.commandRate + JOINT_GAIN * (joint.command - measured[index]), -limit, limit);
        joint.constraint.configureMotorVelocity(velocity * joint.scale, MOTOR_DAMPING);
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

// One physics tick: the controller, then Rapier.
function stepPhysics() {
    control(TIME_STEP);
    world.step();
    physicsTicks++;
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

function updateReadouts() {
    if (!robot || !stats || failed) {
        return;
    }
    const measured = measuredJoints();
    const tool = physicalTool();
    if (!Number.isFinite(tool.point.x + measured[0] + measured[2])) {
        reportError(new Error('Non-finite physics state. Reload the page to restart.'));
        return;
    }
    const command = commandToolPoint();
    commandTrail.add(command);
    physicalTrail.add(tool.point);
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    const stages = ScaraPrograms.stages;
    const stage = stages.find(function (entry) { return entry.key === programName; });
    text('demo-stage', autoDemo
        ? (demoStage < 0 ? 'Starting' : (demoStage + 1) + ' of ' + stages.length + ': ' + stages[demoStage].name)
        : (stage && task.busy ? stage.name : 'Manual'));
    text('program-step', task.step ? task.step.label : '–');
    text('result', message || '–');
    text('arm-form', ScaraKinematics.formName(ScaraKinematics.forward(commandJoints()).form) +
        (trajectory ? ', ' + trajectory.plan.mode + ' move' : ''));
    text('joints-arm', measured[0].toFixed(1) + ' / ' + measured[1].toFixed(1) + ' deg');
    text('joints-tool', (measured[2] * 1000).toFixed(1) + ' mm / ' + measured[3].toFixed(1) + ' deg');
    text('tool-position', tool.point.x.toFixed(3) + ' / ' + tool.point.z.toFixed(3) + ' / ' + tool.point.y.toFixed(3) + ' m');
    text('tool-error', (Vec3.Distance(command, tool.point) * 1000).toFixed(1) + ' mm, ' +
        ((command.y - tool.point.y) * 1000).toFixed(1) + ' mm of it sag');
    const held = vacuum.part || null;
    text('vacuum-state', !vacuum.on ? 'OFF' : held ? 'HOLDING' : 'ON, no part');
    text('vacuum-force', vacuumCapacity().toFixed(1) + ' N' +
        (held ? ' / ' + (held.mass * GRAVITY).toFixed(1) + ' N' : ''));
    text('slip', (stats.largestSlip * 1000).toFixed(1) + ' mm');
    const placed = stats.placements;
    text('placement', placed.length
        ? (placed[placed.length - 1].distance * 1000).toFixed(1) + ' mm, ' + placed[placed.length - 1].angle.toFixed(1) + ' deg'
        : '–');
    text('placement-worst', stats.placed
        ? (stats.largestPlacement * 1000).toFixed(1) + ' mm, ' + stats.largestAngle.toFixed(1) + ' deg' : '–');
    const seconds = function (key) {
        const entry = stats.stages[key];
        return entry && !entry.failed ? entry.seconds.toFixed(1) + ' s' : '–';
    };
    text('stage-times', seconds('ptp') + ' / ' + seconds('lin'));
    const cycles = stats.cycles;
    text('cycle-time', cycles.length
        ? cycles[cycles.length - 1].seconds.toFixed(2) + ' s (' + cycles[cycles.length - 1].planned.toFixed(2) + ' s of moves)'
        : '–');
    const difference = formDifference();
    text('form-difference', difference === null ? '–' : (difference * 1000).toFixed(2) + ' mm');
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
    stepPhysics();
    syncVisuals();
    updateReadouts();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const overlay of shapeOverlays) {
        overlay.entity.getSceneGraph().isVisible = visible;
    }
}

function setTrails(visible) {
    commandTrail.setVisible(visible);
    physicalTrail.setVisible(visible);
}

function setReachLines(visible) {
    reachLines.forEach(function (line) { line.getSceneGraph().isVisible = visible; });
}

// Copies the poses of the Rapier bodies and colliders to their meshes and
// wireframes.
function syncVisuals() {
    for (const entry of visuals) {
        const t = entry.body.translation();
        const r = entry.body.rotation();
        const o = rotateVector(entry.offset, r);
        entry.entity.position = Rn.Vector3.fromCopy3(t.x + o.x, t.y + o.y, t.z + o.z);
        entry.entity.rotation = Rn.Quaternion.fromCopy4(r.x, r.y, r.z, r.w);
    }
    for (const entry of shapeOverlays) {
        const t = entry.collider.translation();
        const r = entry.collider.rotation();
        entry.entity.position = Rn.Vector3.fromCopy3(t.x, t.y, t.z);
        entry.entity.rotation = Rn.Quaternion.fromCopy4(r.x, r.y, r.z, r.w);
    }
}

function draw() {
    syncVisuals();
    updateReadouts();
    render(app);
}

function resetSimulation() {
    removeEntities(entities.slice());
    world.free();
    world = null;
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    programName = '';
    message = '';
    shapesVisible = true;
    createWorld();
    loop.reset();
    stage.resetCamera();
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

// Number of Rapier bodies, colliders and joints, of the entities that are
// drawn, and of the entities that Rhodonite keeps.
function counts() {
    const repository = app.engine.entityRepository;
    return [world.bodies.len(), world.colliders.len(), world.impulseJoints.len(), entities.length,
        app.renderPass.entities.length,
        repository && typeof repository.getAllEntities === 'function' ? repository.getAllEntities().length : -1];
}

window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    GRAVITY: GRAVITY,
    HOME_JOINTS: HOME_JOINTS,
    VACUUM: VACUUM,
    TOOL: TOOL,
    READY: READY,
    SOLVER: SOLVER,
    MOTOR_DAMPING: MOTOR_DAMPING,
    RAPIER: RAPIER,
    Rn: Rn,
    Vec3: Vec3,
    get app() { return app; },
    get world() { return world; },
    get robot() { return robot; },
    get cell() { return cell; },
    get parts() { return parts; },
    get task() { return task; },
    get stats() { return stats; },
    get trajectory() { return trajectory; },
    get vacuum() { return vacuum; },
    get message() { return message; },
    get programName() { return programName; },
    get autoDemo() { return autoDemo; },
    get paused() { return paused; },
    get demoStage() { return demoStage; },
    get physicsTicks() { return physicsTicks; },
    get shapesVisible() { return shapesVisible; },
    get toolSpeed() { return toolSpeed; },
    get shapeOverlays() { return shapeOverlays; },
    get materials() { return materials; },
    measuredJoints: measuredJoints,
    commandJoints: commandJoints,
    physicalTool: physicalTool,
    commandToolPoint: commandToolPoint,
    toolError: toolError,
    vacuumCapacity: vacuumCapacity,
    placementError: placementError,
    formDifference: formDifference,
    runStage: runStage,
    runProgram: runProgram,
    resetParts: resetParts,
    resetSimulation: resetSimulation,
    setDemo: setDemo,
    setPhysicsShapes: setPhysicsShapes,
    setPaused: setPaused,
    stepOnce: stepOnce,
    updateReadouts: updateReadouts,
    syncVisuals: syncVisuals,
    counts: counts,
    bodySpeed: bodySpeed,
    angularSpeed: angularSpeed,
    // One physics tick, as the fixed-step loop runs it.
    step: stepPhysics,
    // Moves a part by a left-handed offset (m), for the tests.
    shiftPart: function (part, offset) {
        const position = part.view.position.add(offset);
        part.body.setTranslation(mirrorPoint(position), true);
    },
    advanceFrame: function (milliseconds) {
        if (!paused) {
            loop.advance(milliseconds / 1000);
        }
    },
    draw: draw,
    stopLoop: function () { manualMode = true; },
    startLoop: function () { manualMode = false; lastFrameTime = 0; }
};

async function init() {
    await loadRapier();
    app = await createApp(canvas, new URLSearchParams(location.search).get('renderer') || 'auto');
    // The camera stands in front of the table, with the robot behind it.
    stage = createStage(app, canvas, { alpha: 0.55, beta: 1.0, radius: 1.6, target: [0.38, 0.58, 0], fov: 0.8,
        nearest: 0.8, farthest: 8 });
    stage.camera.getCamera().zNear = 0.02;
    materials.shape = createMaterial(app.engine, '#ff2bd6', { wireframe: true });
    createWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    setupControls();
    document.getElementById('status').textContent = app.renderer + ' | Rhodonite ' + RHODONITE_VERSION +
        ' | Rapier ' + RAPIER_VERSION + ' | Physics: 240 Hz';
    document.getElementById('controls').disabled = false;
    app.engine.startRenderLoop(function (time) {
        if (failed) {
            return;
        }
        try {
            if (lastFrameTime === 0) {
                lastFrameTime = time;
            }
            const delta = Math.min((time - lastFrameTime) / 1000, 0.1);
            lastFrameTime = time;
            if (!manualMode && !paused) {
                loop.advance(delta);
            }
            draw();
        } catch (error) {
            reportError(error);
        }
    });
}

init().catch(reportError);
