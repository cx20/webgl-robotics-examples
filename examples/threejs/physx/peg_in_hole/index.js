// The controller and PhysX step 960 times a second, as in the Impedance
// Control sample: a torque controller has to be faster than the spring that
// it makes.
//
// The arm model, its dynamics, the controller, the programs and every number
// of the panel are in the left-handed frame of the Babylon.js sample
// (LeftHanded math). Only what meets three.js and PhysX is mirrored: Z of
// points, forces and velocities, and X and Y of axes and torques.
import { THREE, DEG, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage, material,
    syncObject, disposeObject, objectCount, setMassProperties, setMassFrame, bodyPose, pointFromLeftHanded,
    axisFromLeftHanded, pointToLeftHanded, leftHandedView } from '../physx-common.js';
import { ConvexGeometry } from 'three/addons/geometries/ConvexGeometry.js';

const TIME_STEP = 1 / 960;
const JOINT_SPECS = ArmModel.joints;
const TORQUE_LIMITS = JOINT_SPECS.map(function (spec) { return spec.torque; });
const P = InsertionPrograms;
// Position control, as in the other samples: velocity command = command
// rate + gain * angle error, executed by the velocity drive of PhysX.
const JOINT_GAIN = 6;
const JOINT_MAX_SPEED = 2.5;
// The arm shakes when the tip is faster than this (m/s), when a joint turns
// faster than this (rad/s), or when the torques of a program have been at
// their limits for longer than this (s).
const SHAKING = { tool: 3, joint: 20, saturated: 0.2 };
// The reading of the block is smoothed with this time constant (s).
const SCALE_FILTER = 0.05;
// The joint rates are smoothed with this time constant (s).
const RATE_FILTER = 0.004;
const OBSTACLE_GROUP = 64;
// The lines of the collision shapes are drawn at this share of their colour.
const SHAPE_ALPHA = 0.3;
// The bar beside the block that shows what the block weighs: it is `scale` m
// high for every newton. Above `high` newtons it is red.
const GAUGE = { x: -1.54, z: -0.10, width: 0.07, scale: 0.0025, least: 0.004, high: 100 };
// An insert has reached its depth when the tip is within this of it (m), the
// target goes this far past it, and the spring has to push harder than the
// most of a step for this long before the arm gives up (s).
const INSERT = { reached: 0.0005, lead: 0.004, patience: 0.2, stuck: 1.5 };
// Where the camera starts: close to the peg and the hole (the ArcRotateCamera
// of the Babylon.js sample, mirrored by createStage).
const VIEW = { alpha: -1.7, beta: 1.25, radius: 1.2, target: [-1.2, 0.62, 0] };
// The block is drawn with this share of its ring, so that the hole is seen
// from the side. The lathe leaves out the last quarter of a turn, which is
// turned to where the camera starts, as nearly as the corners of the hole
// allow: the lathe starts at one of them.
const CUT = { arc: 0.75, turn: (Math.round((1.75 * Math.PI - VIEW.alpha) * P.hole.wedges / (2 * Math.PI) - 0.5) + 0.5) * 2 * Math.PI / P.hole.wedges };
const DEMO_START_SECONDS = 0.5;
const DEMO_PAUSE_SECONDS = 2.5;
const DEFAULTS = { stiffness: P.stiffness, ratio: 1, wrist: 'stiff' };
// The errors of the stages: how far the arm is off the hole (m), and how far
// the peg leans (deg).
const OFF = [0.006, 0];
const FAR = [0.016, 0.012];
const LEAN = 2;
const TRIES = { seed: 1, count: 3 };
const SCENARIOS = [
    { key: 'straight', name: 'Straight in', program: P.straight,
        say: 'The peg is right over the hole and goes straight in.',
        label: 'Stage 1: straight in. The peg has 0.5 mm of room on every side. The arm is right over the hole, and the peg goes 100 mm in without touching.' },
    { key: 'off', name: '6 mm off', program: function () { return P.off(OFF); },
        say: 'The arm is 6 mm off. Its virtual spring gives way, and the chamfer leads the peg in.',
        label: 'Stage 2: 6 mm off. The arm aims 6 mm beside the hole. The tip meets the chamfer, the virtual spring of 1000 N/m gives way sideways, and the peg goes in.' },
    { key: 'position', name: 'Position control', program: function () { return P.position(OFF); },
        say: 'The same 6 mm with the joints driven in position: the arm does not give way, and forces the peg in.',
        label: 'Stage 3: position control. The same 6 mm with the joints driven in position. The arm does not give way: it forces the peg in, with about 100 N on the chamfer instead of 11 N.' },
    { key: 'search', name: 'Search', program: function () { return P.search(FAR); },
        say: 'The arm is 20 mm off, too far for the chamfer. It feels for the block, goes around on a spiral and finds the hole.',
        label: 'Stage 4: search. The arm is 20 mm off. It comes down until the spring pushes with 10 N, goes around on a spiral, and lets the tip go sideways when it drops.' },
    { key: 'leaning', name: 'Leaning peg', program: function () { return P.leaning(LEAN); },
        say: 'The peg leans by 2 degrees. A stiff wrist jams it, a soft wrist lets the hole straighten it.',
        label: 'Stage 5: leaning peg. The peg leans by 2 degrees. With a stiff wrist it jams halfway down. With a soft wrist the hole straightens it, and it goes in.' },
    { key: 'tries', name: 'Three tries', program: function () { return P.tries(TRIES.seed, TRIES.count); },
        say: 'Three tries with errors by chance: up to 6 mm off, leaning by up to 1 degree.',
        label: 'Stage 6: three tries. The arm is off by up to 6 mm and the peg leans by up to 1 degree, by chance. A soft wrist and a virtual spring take the peg in.' }
];
// PhysX makes contacts within the sum of the contact offsets of two shapes
// (2 cm each by default). Every shape of this sample has 2 mm, as the fingers
// and the objects of the other samples of this stack: the hole has 0.5 mm of
// room, and a contact 2 cm away would touch the far wall of the hole too.
const CONTACT_OFFSET = 0.002;
// The faces of the hole are on hulls this thick (m), not on the whole wedges.
// PhysX (PCM) makes contacts again only after a body has moved by part of the
// margin of the hull, and the margin of a hull is a quarter of its smallest
// inner extent. With whole wedges the chamfer held the peg on the plane of
// its face 0.47 mm past its end: the peg stuck there until the spring pushed
// with 30 N, then fell into the hole at 0.2 m/s. Thin hulls end their faces
// where the faces end.
const SKIN = 0.002;
// Solver iterations (position, velocity) of the arm and of the block. With the
// 4 position iterations of PhysX the peg sank into the wall by up to 0.2 mm
// under the push of position control; these are the iterations of the
// Dexterous Hand sample.
const SOLVER_ITERATIONS = [32, 8];
// A velocity drive of PhysX: this damping and no stiffness (see
// physx-common.js).
const MOTOR_DAMPING = 1e7;

const canvas = document.getElementById('c');
let stage;
let world;
let group;
let viewer;
let arm;
let block;
let ground;
let task;
let scenario = 'straight';
let autoDemo = true;
let paused = false;
// The collision shapes are not drawn at first: the block alone has 97 of them.
let shapesVisible = false;
let physicsTicks = 0;
let demoWait = 0;
let resetPending = false;
// Programs of the Auto Demo that ended well and badly, since the last Reset.
let runs = { done: 0, failed: 0 };
let mode;
let gains;
let ratio;
let wrist;
let target;
let upright;
let lean;
let move;
let skill;
let sensed;
let manual;
let command;
let control1;
let stats;
let display;
let running = false;
let lastFrame = null;
// Cooking of convex hulls: without the plane tolerance PhysX keeps every side
// of a hull (exact), with it (the default) it merges sides that lie within
// 0.7 mm of one plane.
let cooking = null;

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

function toVector(point) {
    return new LeftHanded.Vector3(point[0], point[1], point[2]);
}

// A rotation of the arm model, nine numbers row by row in the left-handed
// frame, as the quaternion of the mirrored rotation (S R S, S = diag(1, 1, -1)).
function toQuaternion(r) {
    const matrix = new THREE.Matrix4().set(
        r[0], r[1], -r[2], 0,
        r[3], r[4], -r[5], 0,
        -r[6], -r[7], r[8], 0,
        0, 0, 0, 1);
    return new THREE.Quaternion().setFromRotationMatrix(matrix);
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

function cookingParams(exact) {
    const PhysX = world.PhysX;
    if (!cooking) {
        const scale = new PhysX.PxTolerancesScale();
        cooking = { scale: scale, exact: new PhysX.PxCookingParams(scale), simple: new PhysX.PxCookingParams(scale) };
        cooking.exact.planeTolerance = 0;
    }
    return exact ? cooking.exact : cooking.simple;
}

// Adds a convex hull of points to a body: spec { type: 'hull', points
// (THREE.Vector3 in the frame of the body, mirrored), exact, friction, group,
// mask, contactOffset }. physx-common.js cooks only cylinders.
function addHull(body, spec) {
    const PhysX = world.PhysX;
    const points = new PhysX.PxArray_PxVec3();
    const point = new PhysX.PxVec3(0, 0, 0);
    for (const corner of spec.points) {
        point.x = corner.x;
        point.y = corner.y;
        point.z = corner.z;
        points.pushBack(point);
    }
    const description = new PhysX.PxConvexMeshDesc();
    description.points.count = points.size();
    description.points.stride = 12;
    description.points.data = points.begin();
    // PxConvexFlag::eCOMPUTE_CONVEX
    const flags = new PhysX.PxConvexFlags(1 << 1);
    description.flags = flags;
    const mesh = PhysX.PxTopLevelFunctions.prototype.CreateConvexMesh(cookingParams(spec.exact !== false), description);
    PhysX.destroy(flags);
    PhysX.destroy(description);
    PhysX.destroy(points);
    PhysX.destroy(point);
    if (!mesh) {
        throw new Error('PhysX could not cook a hull of ' + spec.points.length + ' points.');
    }
    const geometry = new PhysX.PxConvexMeshGeometry(mesh);
    const shape = world.physics.createShape(geometry, world.material(spec.friction), true);
    shape.setContactOffset(spec.contactOffset);
    const filter = new PhysX.PxFilterData(spec.group, spec.mask, 0, 0);
    shape.setSimulationFilterData(filter);
    PhysX.destroy(filter);
    body.actor.attachShape(shape);
    // The body holds the shape now, and the shape holds the mesh.
    shape.release();
    mesh.release();
    PhysX.destroy(geometry);
    const record = { shape: shape, spec: spec };
    body.shapes.push(record);
    world.shapeOwners.set(shape.ptr, body);
    return record;
}

// The arm at the joint angles `angles`: an articulation of PhysX with a link
// for every body of the arm model, on a fixed base. The joints are exact in an
// articulation, as the constraints of Havok are nearly. The links have no
// damping of their own: what slows the arm is what the controller asks for.
function createArm(angles) {
    const PhysX = world.PhysX;
    const boxes = ArmModel.boxes(angles);
    const frames = ArmModel.forward(angles).frames;
    const articulation = new Articulation(world, SOLVER_ITERATIONS);
    const links = [];
    const bodies = ArmModel.bodies.map(function (body, index) {
        const size = body.size;
        const position = pointFromLeftHanded(toVector(boxes[index].center));
        const rotation = toQuaternion(boxes[index].rotation);
        // The cylinders are prisms of 16 sides, cooked exactly, as Havok has
        // them. The peg has the friction of the hole.
        const spec = body.round
            ? { type: 'cylinder', radius: size[0] / 2, height: size[1], segments: 16, exact: true }
            : { type: 'box', size: size.slice() };
        spec.friction = body.name === 'peg' ? P.hole.friction : 0.5;
        spec.group = 1 << body.group;
        spec.mask = OBSTACLE_GROUP | ArmModel.touches[body.group].reduce(function (mask, other) {
            return mask | 1 << other;
        }, 0);
        spec.contactOffset = CONTACT_OFFSET;
        const link = articulation.addLink(body.name, links.length ? links[links.length - 1] : null, position, rotation, null,
            [spec], [0, 0]);
        const x = size[0] * size[0];
        const y = size[1] * size[1];
        const z = size[2] * size[2];
        // The base stands on the floor; its mass does not count.
        const mass = body.mass > 0 ? body.mass : 10;
        setMassProperties(link, mass, body.round
            ? new THREE.Vector3((3 * x / 4 + y) / 12, x / 8, (3 * x / 4 + y) / 12).multiplyScalar(mass)
            : new THREE.Vector3((y + z) / 12, (x + z) / 12, (x + y) / 12).multiplyScalar(mass));
        links.push(link);
        const mesh = new THREE.Mesh(body.round
            ? new THREE.CylinderGeometry(size[0] / 2, size[0] / 2, size[1], 48)
            : new THREE.BoxGeometry(size[0], size[1], size[2]), material(body.color));
        mesh.name = body.name;
        mesh.castShadow = true;
        mesh.position.copy(position);
        mesh.quaternion.copy(rotation);
        group.add(mesh);
        return { name: body.name, group: body.group, mesh: mesh, link: link, view: leftHandedView(link) };
    });
    // The six joints: link i + 1 turns about the axis of joint i, which is
    // mirrored as every axis of rotation is. The joint position of PhysX is
    // the joint angle of the arm model.
    const joints = JOINT_SPECS.map(function (spec, index) {
        const r = frames[index].rotation;
        const axis = spec.axis === 'y' ? [r[1], r[4], r[7]] : [r[2], r[5], r[8]];
        const record = articulation.revolute(links[index + 1], pointFromLeftHanded(toVector(frames[index].position)),
            axisFromLeftHanded(toVector(axis)), { min: spec.min, max: spec.max, torque: spec.torque }, angles[index]);
        // PhysX gives no friction to a joint unless it is asked to; to be
        // sure, every joint gets none, as in Havok.
        if (record.joint.setFrictionParams) {
            const friction = new PhysX.PxJointFrictionParams(0, 0, 0);
            record.joint.setFrictionParams(record.axis, friction);
            PhysX.destroy(friction);
        }
        // In impedance control the drives of PhysX are switched off.
        record.drive.damping = 0;
        Articulation.setTorque(record, 0);
        return { spec: spec, record: record, parent: links[index], child: links[index + 1], torque: 0 };
    });
    // The hand: the tool flange, the chuck and the peg are fixed to the last
    // link.
    for (let i = 7; i < links.length; i++) {
        articulation.fixed(links[i]);
    }
    articulation.finish();
    return { articulation: articulation, bodies: bodies, joints: joints, links: links, peg: links[links.length - 1],
        torque: new PhysX.PxVec3(0, 0, 0), axis: new THREE.Vector3() };
}

// The positions of a part of the block as it is drawn: a profile [radius,
// height] turned about the axis of the hole, with the share CUT.arc of the
// turn, in triangles. As the lathe of Babylon.js: the angle of a point goes
// from 0 by CUT.arc of a turn, then the whole is turned by CUT.turn about Y
// (a left-handed turn: the angle becomes the angle less CUT.turn), and it is
// mirrored.
function lathePositions(profile, positions) {
    const H = P.hole;
    const outward = 1 / Math.cos(Math.PI / H.wedges);
    const shape = profile.concat([profile[0]]);
    const tessellation = Math.round(H.wedges * CUT.arc);
    const step = 2 * Math.PI * CUT.arc / tessellation;
    const rings = [];
    for (let i = 0; i <= tessellation; i++) {
        const angle = i * step - CUT.turn;
        rings.push(shape.map(function (point) {
            return [point[0] * outward * Math.cos(angle), point[1], -point[0] * outward * Math.sin(angle)];
        }));
    }
    for (let i = 0; i < tessellation; i++) {
        for (let p = 0; p < shape.length - 1; p++) {
            const a = rings[i][p];
            const b = rings[i][p + 1];
            const c = rings[i + 1][p + 1];
            const d = rings[i + 1][p];
            positions.push(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2], a[0], a[1], a[2], c[0], c[1], c[2], d[0], d[1], d[2]);
        }
    }
}

// The two faces where the block is cut open: its section from the axis of
// the hole outward, at both ends of the lathe.
function sectionGeometry() {
    const H = P.hole;
    const height = H.depth + H.floor;
    const outward = 1 / Math.cos(Math.PI / H.wedges);
    const section = [[0, -H.depth], [H.outer, -H.depth], [H.outer, -height], [0, -height],
        [H.apothem, -H.depth], [H.apothem, -H.chamfer], [H.apothem + H.chamfer, 0], [H.outer, 0], [H.outer, -H.depth]];
    const triangles = [0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7, 4, 7, 8];
    const positions = [];
    const indices = [];
    [0, 2 * Math.PI * CUT.arc].forEach(function (start, face) {
        const angle = start - CUT.turn;
        for (const point of section) {
            positions.push(point[0] * outward * Math.cos(angle), point[1], -point[0] * outward * Math.sin(angle));
        }
        for (const index of triangles) {
            indices.push(index + face * section.length);
        }
    });
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
    geometry.setIndex(indices);
    geometry.computeVertexNormals();
    return geometry;
}

// The block with the hole. It is a link that slides up and down on a
// prismatic joint, and it weighs what presses on it: a spring carries it, a
// force of stiffness * how far it is pressed down, plus its weight, less a
// damping, which control() puts on the body in every step. What presses on
// the block is the force of that spring.
//
// Its collision shape is a ring of wedges around the hole and a floor under
// them. Each wedge is three convex hulls: a skin SKIN thick under the chamfer,
// a skin behind the wall, and the rest behind them (see SKIN). The faces of
// the hole are P.hole.apothem from its axis. The block is drawn with a
// quarter of the ring cut away.
function createBlock() {
    const H = P.hole;
    const height = H.depth + H.floor;
    const top = new LeftHanded.Vector3(H.center[0], H.top, H.center[1]);
    const standHeight = H.top - height - P.scale.gap;
    // The stand is the fixed root of an articulation, and the block a link on
    // it: the slide of the block is exact.
    const articulation = new Articulation(world, SOLVER_ITERATIONS);
    const standAt = pointFromLeftHanded(new LeftHanded.Vector3(top.x, standHeight / 2, top.z));
    const stand = articulation.addLink('block-stand', null, standAt, new THREE.Quaternion(), null,
        [{ type: 'box', size: [0.36, standHeight, 0.36], friction: 0.5, group: OBSTACLE_GROUP, mask: 0x3f,
            contactOffset: CONTACT_OFFSET }], [0, 0]);
    setMassProperties(stand, 10, new THREE.Vector3(1, 1, 1));
    const standMesh = new THREE.Mesh(new THREE.BoxGeometry(0.36, standHeight, 0.36), material('#5f6b7a'));
    standMesh.name = 'block-stand';
    standMesh.castShadow = true;
    standMesh.position.copy(standAt);
    group.add(standMesh);

    const link = articulation.addLink('block', stand, pointFromLeftHanded(top), new THREE.Quaternion(), null, [], [0, 0]);
    const surface = { type: 'hull', exact: true, friction: H.friction, group: OBSTACLE_GROUP, mask: 0x3f, contactOffset: CONTACT_OFFSET };
    const half = Math.PI / H.wedges;
    const a = H.apothem;
    const c = H.chamfer;
    const w = SKIN;
    const lower = c + w * Math.SQRT2;
    const profiles = [
        // The skin under the chamfer, with the top of the wall.
        [[a, -c], [a + c, 0], [a + lower, 0], [a, -lower]],
        // The skin behind the wall.
        [[a, -lower], [a + w, w - lower], [a + w, -H.depth], [a, -H.depth]],
        // The rest of the wedge, behind the skins.
        [[a + w, w - lower], [a + lower, 0], [H.outer, 0], [H.outer, -H.depth], [a + w, -H.depth]]
    ];
    const under = [];
    const corner = new LeftHanded.Vector3();
    for (let k = 0; k < H.wedges; k++) {
        const turn = LeftHanded.Quaternion.RotationAxis(LeftHanded.Axis.Y, 2 * half * k);
        for (const profile of profiles) {
            const corners = [];
            for (const point of profile) {
                for (const side of [-1, 1]) {
                    new LeftHanded.Vector3(point[0], point[1], side * point[0] * Math.tan(half)).rotateByQuaternionToRef(turn, corner);
                    corners.push(pointFromLeftHanded(corner));
                }
            }
            addHull(link, Object.assign({ points: corners }, surface));
        }
        new LeftHanded.Vector3(H.outer, 0, H.outer * Math.tan(half)).rotateByQuaternionToRef(turn, corner);
        under.push(pointFromLeftHanded(new LeftHanded.Vector3(corner.x, -H.depth, corner.z)),
            pointFromLeftHanded(new LeftHanded.Vector3(corner.x, -height, corner.z)));
    }
    addHull(link, Object.assign({ points: under }, surface));
    const square = H.outer * H.outer;
    setMassFrame(link, P.scale.mass, new THREE.Vector3(0, -height / 2, 0), new THREE.Quaternion(),
        new THREE.Vector3((3 * square + height * height) / 12, square / 2, (3 * square + height * height) / 12)
            .multiplyScalar(P.scale.mass));
    const slide = articulation.prismatic(link, new THREE.Vector3(0, 1, 0),
        { min: -P.scale.travel, max: P.scale.travel, force: null }, 0);
    if (slide.joint.setFrictionParams) {
        const friction = new world.PhysX.PxJointFrictionParams(0, 0, 0);
        slide.joint.setFrictionParams(slide.axis, friction);
        world.PhysX.destroy(friction);
    }
    articulation.finish();

    const positions = [];
    lathePositions([[H.apothem, -H.depth], [H.apothem, -H.chamfer], [H.apothem + H.chamfer, 0], [H.outer, 0], [H.outer, -H.depth]], positions);
    lathePositions([[0, -H.depth], [H.outer, -H.depth], [H.outer, -height], [0, -height]], positions);
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
    // The faces of the block are flat: one normal for each triangle.
    geometry.computeVertexNormals();
    const look = material('#2f8f5b');
    look.side = THREE.DoubleSide;
    look.flatShading = true;
    const mesh = new THREE.Mesh(geometry, look);
    mesh.name = 'block';
    mesh.castShadow = true;
    mesh.position.copy(pointFromLeftHanded(top));
    group.add(mesh);
    // Where the block is cut open it is drawn in a lighter colour.
    const sectionLook = material('#a7dcc0');
    sectionLook.side = THREE.DoubleSide;
    const section = new THREE.Mesh(sectionGeometry(), sectionLook);
    section.name = 'block-section';
    mesh.add(section);
    return { mesh: mesh, link: link, view: leftHandedView(link), stand: stand, standMesh: standMesh, slide: slide,
        articulation: articulation, force: 0, raw: 0, push: new world.PhysX.PxVec3(0, 0, 0) };
}

function freshStats() {
    return { marks: {}, peak: 0, most: 0, torqueShare: 0, saturated: 0, fastest: 0, fastestDown: 0, outcome: '', surface: null, found: null };
}

// Wireframes of the collision shapes, drawn in white over the meshes like
// the PhysicsViewer of Babylon.js, with the convex hulls that the ShapeViewer
// of physx-common.js does not draw.
class HullViewer {
    constructor(scene) {
        this.scene = scene;
        this.material = new THREE.MeshBasicMaterial({ color: 0xffffff, wireframe: true, transparent: true, opacity: SHAPE_ALPHA });
        this.entries = new Map();
    }

    show(body) {
        if (this.entries.has(body)) {
            return;
        }
        const drawing = new THREE.Group();
        for (const record of body.shapes) {
            const spec = record.spec;
            const geometry = spec.type === 'box' ? new THREE.BoxGeometry(spec.size[0], spec.size[1], spec.size[2])
                : spec.type === 'hull' ? new ConvexGeometry(spec.points)
                    : new THREE.CylinderGeometry(spec.radius, spec.radius, spec.height, spec.segments);
            drawing.add(new THREE.Mesh(geometry, this.material));
        }
        this.scene.add(drawing);
        this.entries.set(body, drawing);
        syncObject(body.actor, drawing);
    }

    hide(body) {
        const drawing = this.entries.get(body);
        if (drawing) {
            this.scene.remove(drawing);
            drawing.traverse(function (child) {
                if (child.geometry) {
                    child.geometry.dispose();
                }
            });
            this.entries.delete(body);
        }
    }

    update() {
        for (const [body, drawing] of this.entries) {
            syncObject(body.actor, drawing);
        }
    }

    dispose() {
        for (const body of Array.from(this.entries.keys())) {
            this.hide(body);
        }
        this.material.dispose();
    }
}

function createWorld() {
    world = new PhysicsWorld(-ArmDynamics.G, TIME_STEP);
    group = new THREE.Group();
    stage.scene.add(group);
    // The floor of the stage is drawn; this is its body.
    ground = world.addStatic('floor', new THREE.Vector3(0, -0.05, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [10, 0.10, 10], friction: 0.8, group: OBSTACLE_GROUP, mask: 0x3f, contactOffset: CONTACT_OFFSET }]);

    const homeAngles = ArmModel.down(P.home[0], P.home[1], P.home[2]);
    mode = 'impedance';
    ratio = DEFAULTS.ratio;
    wrist = DEFAULTS.wrist;
    gains = { stiffness: DEFAULTS.stiffness, damping: dampingFor(DEFAULTS.stiffness, DEFAULTS.ratio), turn: P.turn[wrist] };
    upright = ArmModel.forward(homeAngles).rotation;
    target = { position: P.home.slice(), rotation: upright, velocity: [0, 0, 0] };
    lean = { now: 0, from: 0, to: 0, seconds: 0, elapsed: 0 };
    move = null;
    skill = null;
    sensed = { position: P.home.slice(), push: 0 };
    manual = manual || { offset: [0, 0], lean: 0 };
    command = null;
    control1 = null;
    stats = freshStats();
    arm = createArm(homeAngles);
    block = createBlock();

    display = createDisplay();

    task = new InsertionTask({ begin: beginStep, guard: guardStep, late: lateStep, finish: finishStep, trouble: stepTrouble,
        mark: markStep, ended: programEnded }, ['touch', 'search', 'settle', 'insert']);
    viewer = new HullViewer(stage.scene);
    world.before.push(function (dt) { control(dt); });
}

function measuredAngles() {
    return arm.joints.map(function (joint) { return Articulation.angle(joint.record); });
}

// What the controller reads of the joints, as encoders give it: the angles,
// and the rates (rad/s) as the change of the angles from step to step, behind
// a low-pass filter, as in the Babylon.js sample.
function readJoints(dt) {
    const now = measuredAngles();
    const last = arm.angles || now;
    const share = Math.min(1, dt / RATE_FILTER);
    arm.rates = now.map(function (angle, i) {
        const turned = Math.atan2(Math.sin((angle - last[i]) * DEG), Math.cos((angle - last[i]) * DEG));
        const before = arm.rates ? arm.rates[i] : 0;
        return before + (turned / dt - before) * share;
    });
    arm.angles = now;
    return { angles: now, rates: arm.rates };
}

// The tip of the peg that PhysX has, in the left-handed frame.
function physicalTip() {
    const pose = bodyPose(arm.peg);
    return pointToLeftHanded(new THREE.Vector3(0, P.peg.length / 2, 0).applyQuaternion(pose.rotation).add(pose.position));
}

// The height of the top of the block (m).
function blockTop() {
    return arm && block ? block.link.actor.getGlobalPose().p.y : P.hole.top;
}

// The peg in the hole, as PhysX has it: how deep its tip is below the top of
// the block (m), how far the tip is from the axis of the hole (m), and how
// far the peg leans from upright (deg).
function pegInHole() {
    const tip = physicalTip();
    const along = new THREE.Vector3(0, 1, 0).applyQuaternion(bodyPose(arm.peg).rotation);
    return {
        depth: blockTop() - tip.y,
        aside: Math.hypot(tip.x - P.hole.center[0], tip.z - P.hole.center[1]),
        lean: Math.acos(Math.min(1, Math.abs(along.y))) / DEG
    };
}

// A torque on a joint: it turns the link beyond the joint one way and the
// link before it the other way, for the next step. The axis of the joint is
// mirrored as every axis of rotation is: the torque of PhysX about it is the
// torque of the Babylon.js sample.
function applyTorque(joint, torque) {
    const PhysX = world.PhysX;
    const axis = Articulation.pivotAndAxis(joint.record).axis.multiplyScalar(torque);
    const vector = arm.torque;
    vector.x = axis.x;
    vector.y = axis.y;
    vector.z = axis.z;
    joint.child.actor.addTorque(vector, PhysX.PxForceModeEnum.eFORCE, true);
    if (joint.parent.parent) {
        vector.x = -axis.x;
        vector.y = -axis.y;
        vector.z = -axis.z;
        joint.parent.actor.addTorque(vector, PhysX.PxForceModeEnum.eFORCE, true);
    }
    joint.torque = torque;
}

function setMode(value) {
    mode = value;
    for (const joint of arm.joints) {
        // In impedance control the drives of PhysX are switched off.
        joint.record.drive.damping = value === 'position' ? MOTOR_DAMPING : 0;
        Articulation.setTorque(joint.record, value === 'position' ? joint.spec.torque : 0);
        Articulation.setVelocity(joint.record, 0);
        joint.torque = 0;
    }
    command = value === 'position' ? measuredAngles() : null;
}

// The damping along X, Y and Z that gives a spring a damping ratio.
function dampingFor(stiffness, dampingRatio) {
    return P.toolMass.map(function (mass) {
        return ImpedanceController.damping(stiffness, dampingRatio, mass);
    });
}

function setStiffness(stiffness, dampingRatio, wristKind) {
    ratio = dampingRatio === undefined ? ratio : dampingRatio;
    wrist = wristKind === undefined ? wrist : wristKind;
    gains.stiffness = stiffness;
    gains.damping = dampingFor(stiffness, ratio);
    gains.turn = P.turn[wrist];
}

// How far the tip is below the top of the block, as the arm has it from its
// joints and from the height of the block that it was told.
function believedDepth() {
    return P.hole.top - sensed.position[1];
}

// The task asks for a step to be started.
function beginStep(step) {
    if (step.op === 'gain') {
        setStiffness(step.stiffness, step.ratio, step.turn);
    } else if (step.op === 'mode') {
        setMode(step.mode);
    } else if (step.op === 'tilt') {
        lean = { now: lean.now, from: lean.now, to: step.degrees, seconds: step.seconds, elapsed: 0 };
    } else if (step.op === 'move') {
        const to = step.to === 'up' ? [target.position[0], P.hole.top + P.clear, target.position[2]]
            : step.to === 'tip' ? [target.position[0], sensed.position[1], target.position[2]] : step.to;
        move = { from: target.position.slice(), to: to.slice(), seconds: step.seconds, elapsed: 0 };
        if (step.tilt !== undefined) {
            lean = { now: lean.now, from: lean.now, to: step.tilt, seconds: step.seconds, elapsed: 0 };
        }
    } else if (step.op === 'touch') {
        skill = { op: 'touch', from: target.position[1] };
    } else if (step.op === 'search') {
        skill = { op: 'search', origin: [target.position[0], target.position[2]], length: 0, radius: 0 };
    } else if (step.op === 'settle') {
        skill = { op: 'settle' };
    } else if (step.op === 'insert') {
        skill = { op: 'insert', end: P.hole.top - step.depth - INSERT.lead, over: 0, arrived: 0 };
        stats.outcome = '';
    }
}

// A step that ends on a condition: null while it goes on, true when it has
// ended, or what has gone wrong.
function guardStep(step) {
    if (step.op === 'touch') {
        if (sensed.push >= step.force) {
            // The tip is on something: this is the height of the surface.
            stats.surface = sensed.position[1];
            return true;
        }
        return skill.from - target.position[1] >= step.limit ? 'The peg found no surface' : null;
    }
    if (step.op === 'search') {
        if (sensed.position[1] < stats.surface - step.drop) {
            return true;
        }
        return skill.radius > step.most ? 'The peg found no hole' : null;
    }
    if (step.op === 'settle') {
        if (sensed.position[1] < stats.surface - step.depth) {
            stats.found = [sensed.position[0], sensed.position[2]];
            return true;
        }
        return null;
    }
    if (step.op === 'insert') {
        if (believedDepth() >= step.depth - INSERT.reached) {
            stats.outcome = 'in';
            return true;
        }
        skill.over = step.most && sensed.push > step.most ? skill.over + TIME_STEP : 0;
        skill.arrived = target.position[1] <= skill.end + 1e-9 ? skill.arrived + TIME_STEP : 0;
        if (skill.over > INSERT.patience || skill.arrived > INSERT.stuck) {
            return jammed(step);
        }
    }
    return null;
}

// The peg does not go on. A step that expects this goes on to the next step;
// any other fails the program.
function jammed(step) {
    stats.outcome = 'jammed';
    return step.giveUp ? true : 'The peg does not go in';
}

function lateStep(step) {
    if (step.op === 'touch') {
        return 'The peg found no surface';
    }
    if (step.op === 'search') {
        return 'The peg found no hole';
    }
    if (step.op === 'settle') {
        return 'The peg did not drop into the hole';
    }
    return jammed(step);
}

function finishStep(step) {
    if (step.op === 'touch' || step.op === 'search' || step.op === 'settle' || step.op === 'insert') {
        skill = null;
    }
}

function stepTrouble() {
    return control1 && (control1.speed > SHAKING.tool || control1.rate > SHAKING.joint ||
        stats.saturated * TIME_STEP > SHAKING.saturated) ? 'The arm shakes' : '';
}

// What is measured at a mark of the program.
function markStep(step) {
    const peg = pegInHole();
    stats.marks[step.name] = {
        seconds: task.seconds,
        mode: mode,
        stiffness: gains.stiffness,
        target: target.position.slice(),
        tip: physicalTip().asArray(),
        // As PhysX has the peg, and as the arm has it from its joints.
        depth: peg.depth,
        aside: peg.aside,
        lean: peg.lean,
        believedDepth: believedDepth(),
        // The force of the virtual spring down the hole, what the block weighs
        // now, and the most that it weighed since the mark before.
        push: sensed.push,
        force: block.force,
        peak: stats.peak,
        sunk: P.hole.top - blockTop(),
        outcome: stats.outcome,
        surface: stats.surface,
        found: stats.found ? stats.found.slice() : null,
        speed: control1.speed,
        torques: arm.joints.map(function (joint) { return joint.torque; })
    };
    stats.peak = 0;
}

function programEnded(state) {
    move = null;
    skill = null;
    if (autoDemo) {
        runs[state === 'DONE' ? 'done' : 'failed']++;
    }
}

function runProgram(program) {
    stats = freshStats();
    task.run(program || scenarioSettings().program());
}

function smootherstep(value) {
    const x = clamp(value, 0, 1);
    return x * x * x * (x * (6 * x - 15) + 10);
}

// A vertical force (N, up) on the block at its centre of mass, for the next
// step.
function pushBlock(newtons) {
    const vector = block.push;
    vector.x = 0;
    vector.y = newtons;
    vector.z = 0;
    block.link.actor.addForce(vector, world.PhysX.PxForceModeEnum.eFORCE, true);
}

// The spring of the block, and what the block weighs.
function updateScale(dt) {
    const pressed = P.hole.top - blockTop();
    // The speed of the block from where it was a step ago, as in the
    // Babylon.js sample.
    const speed = block.pressed === undefined ? 0 : -(pressed - block.pressed) / dt;
    block.pressed = pressed;
    pushBlock(P.scale.stiffness * pressed + P.scale.mass * ArmDynamics.G - P.scale.damping * speed);
    block.raw = P.scale.stiffness * pressed;
    block.force += (block.raw - block.force) * Math.min(1, dt / SCALE_FILTER);
}

// Where the steps that feel their way put the target, in every tick.
function advanceSkill(step, state, dt) {
    if (skill.op === 'touch') {
        target.position[1] = Math.max(skill.from - step.limit, target.position[1] - step.speed * dt);
    } else if (skill.op === 'search') {
        skill.length += step.speed * dt;
        const point = P.spiral(skill.length, step.pitch);
        skill.radius = point[2];
        target.position[0] = skill.origin[0] + point[0];
        target.position[2] = skill.origin[1] + point[1];
    } else if (skill.op === 'settle') {
        // The tip is let go sideways: its target is where it is. Down it is
        // pressed with the force of the step.
        target.position[0] = state.position[0];
        target.position[2] = state.position[2];
        target.position[1] = state.position[1] - step.force / gains.stiffness;
    } else if (skill.op === 'insert') {
        target.position[1] = Math.max(skill.end, target.position[1] - step.speed * dt);
    }
}

// One step of the controller, before each step of PhysX.
function control(dt) {
    const joints = readJoints(dt);
    const angles = joints.angles;
    const rates = joints.rates;
    const state = ImpedanceController.toolState(angles, rates);
    // What the arm feels: where its joints put the tip, and how hard its
    // virtual spring pushes the tip down. It measures no force.
    sensed = { position: state.position, push: mode === 'impedance' ? gains.stiffness * (state.position[1] - target.position[1]) : 0 };
    if (autoDemo && task.state === 'IDLE' && physicsTicks * TIME_STEP >= DEMO_START_SECONDS) {
        runProgram();
    }
    task.update(dt);
    // The target: on its line while a move is on, where a step that feels its
    // way puts it, and where the sliders put it when no program runs.
    const before = target.position.slice();
    // A target that follows the tip, or that a slider has put somewhere
    // else, has no speed of its own.
    let still = false;
    if (move) {
        move.elapsed = Math.min(move.seconds, move.elapsed + dt);
        const blend = smootherstep(move.elapsed / move.seconds);
        target.position = move.from.map(function (value, k) { return value + (move.to[k] - value) * blend; });
        if (move.elapsed >= move.seconds) {
            move = null;
        }
    } else if (skill && task.step) {
        advanceSkill(task.step, state, dt);
        still = skill.op === 'settle';
    } else if (!task.busy && !autoDemo) {
        still = true;
        target.position = [P.home[0] + manual.offset[0], P.home[1], P.home[2] + manual.offset[1]];
        lean.to = manual.lean;
        lean.now = manual.lean;
        lean.seconds = 0;
    }
    if (lean.seconds > 0 && lean.elapsed < lean.seconds) {
        lean.elapsed = Math.min(lean.seconds, lean.elapsed + dt);
        lean.now = lean.from + (lean.to - lean.from) * smootherstep(lean.elapsed / lean.seconds);
    }
    // The peg leans about the Z axis of the scene.
    target.rotation = lean.now ? ArmModel.multiply(ArmModel.turn('z', lean.now), upright) : upright;
    target.velocity = target.position.map(function (value, k) {
        return still ? 0 : (value - before[k]) / dt;
    });
    let wrench = [0, 0, 0, 0, 0, 0];
    let result = null;
    if (mode === 'impedance') {
        wrench = ImpedanceController.wrench(state, target, gains);
        result = ImpedanceController.torques(angles, wrench, TORQUE_LIMITS);
        arm.joints.forEach(function (joint, i) { applyTorque(joint, result.torques[i]); });
    } else {
        // Position control: the joint angles of the target pose are commanded.
        const wanted = ArmModel.down(target.position[0], target.position[1], target.position[2]);
        arm.joints.forEach(function (joint, i) {
            const rate = (wanted[i] - command[i]) / dt;
            command[i] = wanted[i];
            const velocity = clamp(rate * DEG + JOINT_GAIN * (command[i] - angles[i]) * DEG,
                -JOINT_MAX_SPEED, JOINT_MAX_SPEED);
            Articulation.setVelocity(joint.record, velocity);
        });
    }
    updateScale(dt);
    const offset = state.position.map(function (value, k) { return value - target.position[k]; });
    control1 = {
        state: state, wrench: wrench, offset: offset,
        distance: Math.hypot(offset[0], offset[1], offset[2]),
        speed: Math.hypot(state.velocity[0], state.velocity[1], state.velocity[2]),
        rate: Math.max.apply(null, rates.map(Math.abs)),
        gravity: result ? result.gravity : ArmDynamics.gravity(angles),
        saturated: Boolean(result && result.saturated)
    };
    stats.fastest = Math.max(stats.fastest, control1.speed);
    // How fast the tip comes down, at the block and over it.
    stats.fastestDown = Math.max(stats.fastestDown, -state.velocity[1]);
    stats.peak = Math.max(stats.peak, block.force);
    stats.most = Math.max(stats.most, block.force);
    if (result) {
        stats.torqueShare = Math.max(stats.torqueShare, Math.max.apply(null, result.torques.map(function (torque, i) {
            return Math.abs(torque) / TORQUE_LIMITS[i];
        })));
        stats.saturated += result.saturated ? 1 : 0;
    }
    if (autoDemo && task.done) {
        demoWait += dt;
        if (demoWait > DEMO_PAUSE_SECONDS && !resetPending) {
            // The next stage needs a new world, which cannot be made in the
            // middle of a step.
            resetPending = true;
            setTimeout(nextStage, 0);
        }
    }
    physicsTicks++;
}

function nextStage() {
    if (!resetPending) {
        return;
    }
    const index = SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    scenario = SCENARIOS[(index + 1) % SCENARIOS.length].key;
    resetSimulation(true);
}

// A sign that turns to the camera, for a number in the scene. It is drawn
// over everything, as the signs of rendering group 2 in Babylon.js.
function createSign(name) {
    const surface = document.createElement('canvas');
    surface.width = 256;
    surface.height = 112;
    const texture = new THREE.CanvasTexture(surface);
    texture.colorSpace = THREE.SRGBColorSpace;
    const mesh = new THREE.Sprite(new THREE.SpriteMaterial({ map: texture, depthTest: false, depthWrite: false }));
    mesh.name = name;
    mesh.scale.set(0.26, 0.114, 1);
    mesh.renderOrder = 3;
    return { mesh: mesh, canvas: surface, texture: texture, written: '' };
}

// Writes a sign: a small line that says what the number is, and the number.
function writeSign(sign, caption, value, colour) {
    const written = caption + '|' + value + '|' + colour;
    if (sign.written === written) {
        return;
    }
    sign.written = written;
    const context = sign.canvas.getContext('2d');
    context.fillStyle = '#ffffff';
    context.fillRect(0, 0, 256, 112);
    context.fillStyle = colour;
    context.fillRect(0, 0, 10, 112);
    context.fillStyle = '#44546a';
    context.font = '26px system-ui, sans-serif';
    context.fillText(caption, 30, 34);
    context.fillStyle = '#111827';
    context.font = 'bold 58px system-ui, sans-serif';
    context.fillText(value, 30, 92);
    sign.texture.needsUpdate = true;
}

// What is drawn to show the task. None of it is a body of PhysX. The target
// of the tip and the tip are drawn over the block, so that they are seen in
// the hole, as the rendering groups 1 and 2 of Babylon.js draw them.
function createDisplay() {
    const result = {};
    const H = P.hole;
    const over = function (object, order) {
        object.material.depthTest = false;
        object.material.depthWrite = false;
        object.renderOrder = order;
        group.add(object);
        return object;
    };
    result.target = over(new THREE.Mesh(new THREE.SphereGeometry(0.013, 16, 16), new THREE.MeshBasicMaterial({ color: '#e11d48' })), 1.1);
    result.target.name = 'target-marker';
    result.tip = over(new THREE.Mesh(new THREE.SphereGeometry(0.009, 16, 16), new THREE.MeshBasicMaterial({ color: '#111827' })), 2);
    result.tip.name = 'tip-marker';
    // The axis of the hole.
    const axis = new THREE.BufferGeometry().setFromPoints([
        pointFromLeftHanded(new LeftHanded.Vector3(H.center[0], H.top - H.depth, H.center[1])),
        pointFromLeftHanded(new LeftHanded.Vector3(H.center[0], H.top + 0.12, H.center[1]))]);
    result.axis = over(new THREE.Line(axis, new THREE.LineBasicMaterial({ color: '#1d4ed8' })), 1);
    result.axis.name = 'hole-axis';
    // How deep the tip is in the hole.
    result.depthSign = createSign('depth-sign');
    result.depthSign.mesh.position.copy(pointFromLeftHanded(new LeftHanded.Vector3(H.center[0] + 0.33, H.top + 0.10, H.center[1] - 0.10)));
    group.add(result.depthSign.mesh);
    // What the block weighs: a bar on a post beside the block.
    const postLook = material('#5f6b7a');
    const post = new THREE.Mesh(new THREE.BoxGeometry(GAUGE.width * 0.4, H.top, GAUGE.width * 0.4), postLook);
    post.name = 'gauge-post';
    post.position.copy(pointFromLeftHanded(new LeftHanded.Vector3(GAUGE.x, H.top / 2, GAUGE.z)));
    group.add(post);
    const foot = new THREE.Mesh(new THREE.BoxGeometry(GAUGE.width * 1.6, 0.012, GAUGE.width * 1.6), postLook);
    foot.name = 'gauge-foot';
    foot.position.copy(pointFromLeftHanded(new LeftHanded.Vector3(GAUGE.x, H.top - 0.006, GAUGE.z)));
    group.add(foot);
    result.barLow = new THREE.MeshBasicMaterial({ color: '#f59e0b' });
    result.barHigh = new THREE.MeshBasicMaterial({ color: '#dc2626' });
    result.bar = new THREE.Mesh(new THREE.BoxGeometry(GAUGE.width, 1, GAUGE.width), result.barLow);
    result.bar.name = 'gauge-bar';
    result.bar.position.copy(pointFromLeftHanded(new LeftHanded.Vector3(GAUGE.x, H.top, GAUGE.z)));
    group.add(result.bar);
    result.barBase = H.top;
    result.forceSign = createSign('force-sign');
    result.forceSign.mesh.position.copy(pointFromLeftHanded(new LeftHanded.Vector3(GAUGE.x, H.top, GAUGE.z)));
    group.add(result.forceSign.mesh);
    return result;
}

// The target, the tip, the depth and what the block weighs, as they are now.
function updateDisplay() {
    const peg = pegInHole();
    display.target.position.copy(pointFromLeftHanded(toVector(target.position)));
    display.tip.position.copy(pointFromLeftHanded(physicalTip()));
    const depth = Math.max(0, peg.depth);
    writeSign(display.depthSign, 'in the hole', (depth * 1000).toFixed(0) + ' mm', '#1d4ed8');
    const weight = Math.max(0, block.force);
    const height = Math.max(GAUGE.least, weight * GAUGE.scale);
    display.bar.scale.y = height;
    display.bar.position.y = display.barBase + height / 2;
    display.bar.material = weight > GAUGE.high ? display.barHigh : display.barLow;
    display.forceSign.mesh.position.y = display.barBase + height + 0.09;
    writeSign(display.forceSign, 'on the block', weight.toFixed(weight < 99.95 ? 1 : 0) + ' N', weight > GAUGE.high ? '#dc2626' : '#f59e0b');
}

function updateReadouts() {
    updateDisplay();
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    // A number with one digit after the point, and no "-0.0".
    const fixed = function (value) {
        return (Math.abs(value) < 0.05 ? 0 : value).toFixed(1);
    };
    const peg = pegInHole();
    text('demo-stage', autoDemo ? scenarioSettings().label : 'Auto Demo is off: move the sliders and insert, or run the program of a scenario.');
    text('program-step', task.step ? (task.index + 1) + ' / ' + task.program.length + ': ' + task.step.label
        : task.state === 'DONE' ? 'done' : task.state === 'FAILED' ? 'failed' : '--');
    text('result', task.state === 'FAILED' ? 'FAILED: ' + task.failure
        : task.state === 'DONE' ? 'Done in ' + task.seconds.toFixed(1) + ' s' : task.busy ? 'running' : '--');
    text('counts', runs.done + ' / ' + runs.failed);
    text('mode', mode === 'impedance' ? 'impedance: torques' : 'position: velocity motors');
    text('gains', mode === 'impedance'
        ? gains.stiffness.toFixed(0) + ' N/m, ' + gains.turn.cross.stiffness.toFixed(0) + ' N m/rad (' + wrist + ' wrist)' : '--');
    text('aim', (Math.hypot(target.position[0] - P.hole.center[0], target.position[2] - P.hole.center[1]) * 1000).toFixed(1) + ' mm, ' +
        fixed(lean.now) + ' deg');
    text('depth', fixed(peg.depth * 1000) + ' mm');
    text('aside', (peg.aside * 1000).toFixed(1) + ' mm, ' + peg.lean.toFixed(1) + ' deg');
    text('push', mode === 'impedance' ? fixed(sensed.push) + ' N' : '--');
    text('block-force', fixed(block.force) + ' N');
    text('peak', fixed(stats.most) + ' N');
    text('outcome', stats.outcome ? (stats.outcome === 'in' ? 'in the hole' : 'stuck') : '--');
    if (control1) {
        text('gravity', control1.gravity.map(fixed).join(' / ') + ' N m');
        text('torques', mode === 'impedance'
            ? arm.joints.map(function (joint) { return fixed(joint.torque); }).join(' / ') + ' N m' +
                (control1.saturated ? ' (at a limit)' : '') : '--');
    }
    // The same in large, over the picture.
    const stageIndex = SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    text('hud-stage', autoDemo ? 'Stage ' + (stageIndex + 1) + ' of ' + SCENARIOS.length + ': ' + scenarioSettings().name
        : task.busy ? (task.program.manual ? 'Your settings' : scenarioSettings().name) : 'Your settings');
    text('hud-say', task.state === 'FAILED' ? 'Failed: ' + task.failure + '.'
        : autoDemo || (task.busy && !task.program.manual) ? scenarioSettings().say
            : 'Set how far the arm is off and how far the peg leans, then insert.');
    text('hud-depth', (Math.max(0, peg.depth) * 1000).toFixed(0) + ' mm');
    text('hud-force', fixed(block.force) + ' N');
    text('time', (physicsTicks * TIME_STEP).toFixed(1) + ' s');
    document.getElementById('run').disabled = autoDemo || task.busy;
    document.getElementById('insert').disabled = autoDemo || task.busy;
    for (const id of ['stiffness', 'soft', 'off-x', 'off-z', 'lean']) {
        document.getElementById(id).disabled = autoDemo || task.busy;
    }
}

function setDemo(enabled) {
    autoDemo = enabled;
    demoWait = 0;
    resetPending = false;
    document.getElementById('demo').checked = enabled;
}

function setPaused(value) {
    paused = value;
    world.enabled = !paused;
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

// Advances the simulation by one physics tick while paused: the controller
// and PhysX.
function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    world.step();
    updateReadouts();
}

// The bodies whose collision shapes are drawn: the links of the arm, the
// floor, the stand and the block.
function shapeBodies() {
    return world.bodies;
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const body of shapeBodies()) {
        if (visible) {
            viewer.show(body);
        } else {
            viewer.hide(body);
        }
    }
}

function draw() {
    for (const body of arm.bodies) {
        syncObject(body.link.actor, body.mesh);
    }
    syncObject(block.link.actor, block.mesh);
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

// A new world. The Auto Demo keeps its count of programs from stage to stage,
// and whether the collision shapes are drawn.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
        manual = { offset: [0, 0], lean: 0 };
        shapesVisible = false;
    }
    viewer.dispose();
    stage.scene.remove(group);
    disposeObject(group);
    display.barLow.dispose();
    display.barHigh.dispose();
    world.PhysX.destroy(arm.torque);
    world.PhysX.destroy(block.push);
    world.release();
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
    createWorld();
    syncControls();
}

function syncSliders() {
    const set = function (id, value, label) {
        document.getElementById(id).value = value;
        document.getElementById(id + '-value').textContent = label;
    };
    set('stiffness', gains.stiffness, gains.stiffness.toFixed(0) + ' N/m');
    set('off-x', manual.offset[0] * 1000, (manual.offset[0] * 1000).toFixed(0) + ' mm');
    set('off-z', manual.offset[1] * 1000, (manual.offset[1] * 1000).toFixed(0) + ' mm');
    set('lean', manual.lean, manual.lean.toFixed(1) + ' deg');
    document.getElementById('soft').checked = wrist === 'soft';
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('shapes').checked = shapesVisible;
    document.getElementById('pause').textContent = 'Pause';
    syncSliders();
    setDemo(autoDemo);
    setPhysicsShapes(shapesVisible);
    updateReadouts();
}

// An insert with what the sliders say.
function insertWithSettings() {
    const program = P.settings(manual.offset, manual.lean, gains.stiffness, wrist);
    program.manual = true;
    runProgram(program);
}

function setupControls() {
    const select = document.getElementById('scenario');
    for (const entry of SCENARIOS) {
        const option = document.createElement('option');
        option.value = entry.key;
        option.textContent = entry.name;
        select.appendChild(option);
    }
    select.addEventListener('change', function (event) {
        scenario = event.target.value;
        resetSimulation();
    });
    document.getElementById('run').addEventListener('click', function () {
        if (task.state !== 'IDLE') {
            resetSimulation();
        }
        runProgram();
    });
    document.getElementById('insert').addEventListener('click', insertWithSettings);
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
    });
    document.getElementById('stiffness').addEventListener('input', function (event) {
        setStiffness(Number(event.target.value));
        syncSliders();
    });
    document.getElementById('soft').addEventListener('change', function (event) {
        setStiffness(gains.stiffness, undefined, event.target.checked ? 'soft' : 'stiff');
        syncSliders();
    });
    ['off-x', 'off-z'].forEach(function (id, k) {
        document.getElementById(id).addEventListener('input', function (event) {
            manual.offset[k] = Number(event.target.value) / 1000;
            syncSliders();
        });
    });
    document.getElementById('lean').addEventListener('input', function (event) {
        manual.lean = Number(event.target.value);
        syncSliders();
    });
    document.getElementById('shapes').addEventListener('change', function (event) {
        setPhysicsShapes(event.target.checked);
    });
    document.getElementById('pause').addEventListener('click', function () {
        setPaused(!paused);
    });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', function () {
        autoDemo = true;
        resetSimulation();
    });
    syncControls();
}

// How far along a ray from `from` to `to` (left-handed points) PhysX finds a
// shape (m), or -1.
function ray(from, to) {
    const hit = world.raycast(pointFromLeftHanded(from), pointFromLeftHanded(to));
    return hit ? hit.distance : -1;
}

// A body that stands still at the left-handed point (3, 3, 3), away from the
// arm, with one shape; `use` is called with where it is, and the body is
// removed. spec: { type: 'hull', points: [x, y, z, ...] (left-handed), exact }
// or a shape of physx-common.js.
function withShape(spec, use) {
    const at = new LeftHanded.Vector3(3, 3, 3);
    const surface = { friction: 0.5, group: OBSTACLE_GROUP, mask: 0x3f, contactOffset: CONTACT_OFFSET };
    let body;
    if (spec.type === 'hull') {
        body = world.addStatic('test-shape', pointFromLeftHanded(at), new THREE.Quaternion(), []);
        const points = [];
        for (let i = 0; i < spec.points.length; i += 3) {
            points.push(pointFromLeftHanded(new LeftHanded.Vector3(spec.points[i], spec.points[i + 1], spec.points[i + 2])));
        }
        addHull(body, Object.assign({ type: 'hull', points: points, exact: spec.exact }, surface));
    } else {
        body = world.addStatic('test-shape', pointFromLeftHanded(at), new THREE.Quaternion(), [Object.assign({}, spec, surface)]);
    }
    try {
        return use(at);
    } finally {
        world.removeBody(body);
    }
}

// Every mesh, line, sprite and group of the scene.
function nodeCount() {
    let count = 0;
    stage.scene.traverse(function () { count++; });
    return count;
}

// The state and functions that tests/threejs-physx/peg_in_hole.js uses. Points,
// angles and forces are in the left-handed frame of the Babylon.js sample.
window.sample = {
    P: P,
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    GAUGE: GAUGE,
    SCENARIOS: SCENARIOS,
    SOLVER_ITERATIONS: SOLVER_ITERATIONS,
    CONTACT_OFFSET: CONTACT_OFFSET,
    get world() { return world; },
    get stage() { return stage; },
    get viewer() { return viewer; },
    get arm() { return arm; },
    get block() { return block; },
    get task() { return task; },
    get control1() { return control1; },
    get stats() { return stats; },
    get display() { return display; },
    get manual() { return manual; },
    get gains() { return gains; },
    get target() { return target; },
    get mode() { return mode; },
    get wrist() { return wrist; },
    get ratio() { return ratio; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get autoDemo() { return autoDemo; },
    get paused() { return paused; },
    get shapesVisible() { return shapesVisible; },
    get physicsTicks() { return physicsTicks; },
    get resetPending() { return resetPending; },
    set resetPending(value) { resetPending = value; },
    get runs() { return runs; },
    toVector: toVector,
    scenarioSettings: scenarioSettings,
    measuredAngles: measuredAngles,
    physicalTip: physicalTip,
    pegInHole: pegInHole,
    blockTop: blockTop,
    pushBlock: pushBlock,
    runProgram: runProgram,
    setStiffness: setStiffness,
    setDemo: setDemo,
    setPaused: setPaused,
    stepOnce: stepOnce,
    nextStage: nextStage,
    setPhysicsShapes: setPhysicsShapes,
    resetSimulation: resetSimulation,
    updateReadouts: updateReadouts,
    ray: ray,
    withShape: withShape,
    toLeftHanded: pointToLeftHanded,
    startLoop: startLoop,
    stopLoop: stopLoop,
    advanceFrame: function (milliseconds) { world.advance(milliseconds); },
    draw: draw,
    counts: function () {
        return { shapes: shapeCount(), bodies: world.bodies.length, objects: objectCount(stage.scene), nodes: nodeCount(),
            wireframes: viewer.entries.size };
    }
};

async function init() {
    stage = createStage(canvas, { alpha: VIEW.alpha, beta: VIEW.beta, radius: VIEW.radius, minDistance: 0.8, maxDistance: 16,
        target: pointFromLeftHanded(toVector(VIEW.target)) });
    // The floor and the grid have the colours of the Babylon.js sample.
    for (const child of stage.scene.children) {
        if (child.isMesh && child.receiveShadow) {
            child.material.color.set('#8c96a3');
        } else if (child.isLineSegments) {
            child.material.color.set('#a3b1c2');
        }
    }
    await loadPhysX();
    const gl = stage.renderer.getContext();
    document.getElementById('status').textContent = (gl instanceof WebGL2RenderingContext ? 'WebGL 2' : 'WebGL 1') +
        ' | PhysX ' + physxVersion() + ' | Physics: 960 Hz';
    createWorld();
    setupControls();
    document.getElementById('controls').disabled = false;
    startLoop();
}

init().catch(reportError);
