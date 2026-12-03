import { THREE, TIME_STEP, DEG, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage,
    ShapeViewer, material, syncObject, disposeObject, objectCount, pointFromLeftHanded, rotationFromLeftHanded,
    axisFromLeftHanded, Trail, leftHandedView, setMassFrame, bodyVelocity, applyForce, shiftBody } from '../physx-common.js';

// The kinematics, the moves, the programs and every value that the panel
// shows are in the left-handed frame of the Babylon.js sample (LeftHanded.*).
// Points and rotations are mirrored where they meet three.js and PhysX.
const GRAVITY = 9.81;
// Joint servo: velocity command = command rate + gain * position error,
// executed by the PhysX velocity drive inside the effort of the joint. A drive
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

// PhysX settings. Solver iterations (position, velocity) of the arm and of
// the parts: the parts lie on each other's places, on the cup and on the
// plates, and 32 position iterations let them rest without creeping.
const ARM_ITERATIONS = [32, 8];
const PART_ITERATIONS = [32, 8];
// Contact offset (m) of the tool, the parts and the surfaces under them.
// The default of 2 cm is as thick as a part; 2 mm keeps the contacts that
// PhysX prepares near the faces that touch.
const CONTACT_OFFSET = 0.002;
// A cylinder shape of Havok is a prism with 16 sides; so are the hulls here.
const CYLINDER_SIDES = 16;

const canvas = document.getElementById('c');
let stage;
let world;
let group;
let viewer;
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
let running = false;
let lastFrame = null;

if (Math.abs(HEIGHTS.stroke - QUILL.below - TOOL.length - ScaraKinematics.geometry.toolHeight) > 1e-9) {
    throw new Error('The heights of the arm do not agree with ScaraKinematics.');
}

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    running = false;
}

function rotate(vector, quaternion) {
    const result = new LeftHanded.Vector3();
    vector.rotateByQuaternionToRef(quaternion, result);
    return result;
}

// `body` is a left-handed view of a PhysX body (leftHandedView): its position
// and rotationQuaternion are read from PhysX in the frame of the sample.
function localPoint(body, worldPoint) {
    return rotate(worldPoint.subtract(body.position), body.rotationQuaternion.conjugate());
}

function worldPoint(body, local) {
    return body.position.add(rotate(local, body.rotationQuaternion));
}

// The rotation of a body that is turned by `degrees` in the plan view of
// ScaraKinematics: counter-clockwise seen from above, from X toward Z. In the
// left-handed frame that is a turn about the axis that points down.
function yawRotation(degrees) {
    return LeftHanded.Quaternion.RotationAxis(LeftHanded.Axis.Y, -degrees * DEG);
}

// Yaw (deg) of a body that stands upright.
function yawOf(quaternion) {
    const axis = rotate(LeftHanded.Axis.X, quaternion);
    return Math.atan2(axis.z, axis.x) / DEG;
}

// Speed (rad/s) at which a body turns.
function angularSpeed(body) {
    const w = body.actor.getAngularVelocity();
    return Math.hypot(w.x, w.y, w.z);
}

// Joint positions to the frames of the links (left-handed).
function armFrames(positions) {
    const pose = ScaraKinematics.forward(positions);
    return {
        upper: yawRotation(positions[0]),
        forearm: yawRotation(positions[0] + positions[1]),
        tool: yawRotation(pose.yaw),
        shoulder: new LeftHanded.Vector3(0, HEIGHTS.shoulder, 0),
        elbow: new LeftHanded.Vector3(pose.elbow.x, HEIGHTS.elbow, pose.elbow.z),
        stroke: new LeftHanded.Vector3(pose.x, HEIGHTS.stroke, pose.z),
        quill: new LeftHanded.Vector3(pose.x, HEIGHTS.stroke - positions[2], pose.z),
        toolJoint: new LeftHanded.Vector3(pose.x, HEIGHTS.stroke - QUILL.below - positions[2], pose.z)
    };
}

function addMesh(geometry, color, parent) {
    const mesh = new THREE.Mesh(geometry, material(color));
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    (parent || group).add(mesh);
    return mesh;
}

function boxGeometry(size) {
    return new THREE.BoxGeometry(size[0], size[1], size[2]);
}

// The arm is a PhysX articulation on the pedestal, its fixed base: the upper
// arm and the forearm turn about vertical axes, the quill slides through the
// forearm, and the tool turns at the end of the quill. Every joint has its
// limits and a velocity drive inside the effort of the joint.
function createRobot() {
    const frames = armFrames(HOME_JOINTS);
    const identity = LeftHanded.Quaternion.Identity();
    const articulation = new Articulation(world, ARM_ITERATIONS);
    const meshes = [];
    const armShape = { friction: 0.6, group: GROUP.arm, mask: GROUP.part };

    function link(name, parent, shape, geometry, position, rotation, mass, color) {
        const body = articulation.addLink(name, parent, pointFromLeftHanded(position), rotationFromLeftHanded(rotation),
            mass, [Object.assign({}, armShape, shape)], [0.05, 0.1]);
        const mesh = addMesh(geometry, color);
        meshes.push({ body: body, mesh: mesh });
        syncObject(body.actor, mesh);
        return { body: body, mesh: mesh };
    }

    // A part of a link that is only drawn.
    function trim(geometry, parent, position, color) {
        const mesh = addMesh(geometry, color, parent);
        mesh.position.copy(pointFromLeftHanded(position));
        return mesh;
    }

    const plateHeight = PEDESTAL.plateHeight;
    const plateSize = [PEDESTAL.plate, plateHeight, PEDESTAL.plate];
    const plate = world.addStatic('pedestal-plate', new THREE.Vector3(0, plateHeight / 2, 0), new THREE.Quaternion(),
        [Object.assign({ type: 'box', size: plateSize }, armShape)]);
    const plateMesh = addMesh(boxGeometry(plateSize), '#48576b');
    plateMesh.position.set(0, plateHeight / 2, 0);
    meshes.push({ body: plate, mesh: plateMesh });
    const pedestalHeight = HEIGHTS.shoulder - plateHeight;
    const pedestal = link('pedestal', null,
        { type: 'cylinder', radius: PEDESTAL.radius, height: pedestalHeight, segments: CYLINDER_SIDES, exact: true },
        new THREE.CylinderGeometry(PEDESTAL.radius, PEDESTAL.radius, pedestalHeight, 48),
        new LeftHanded.Vector3(0, (HEIGHTS.shoulder + plateHeight) / 2, 0), identity, 10, '#48576b');
    const upperLength = ScaraKinematics.geometry.upper;
    const forearmLength = ScaraKinematics.geometry.forearm;
    const upperSize = [UPPER.length, UPPER.thickness, UPPER.width];
    const upper = link('upper-arm', pedestal.body, { type: 'box', size: upperSize }, boxGeometry(upperSize),
        frames.shoulder.add(rotate(new LeftHanded.Vector3(upperLength / 2, UPPER.thickness / 2, 0), frames.upper)),
        frames.upper, UPPER.mass, '#387ace');
    const forearmSize = [FOREARM.length, FOREARM.thickness, FOREARM.width];
    const forearm = link('forearm', upper.body, { type: 'box', size: forearmSize }, boxGeometry(forearmSize),
        frames.elbow.add(rotate(new LeftHanded.Vector3(forearmLength / 2, FOREARM.thickness / 2, 0), frames.forearm)),
        frames.forearm, FOREARM.mass, '#e89538');
    // The housing of the stroke and tool motors, and a cap on the shoulder axis.
    trim(new THREE.BoxGeometry(0.12, 0.14, 0.12), forearm.mesh,
        new LeftHanded.Vector3(0.05 - forearmLength / 2, FOREARM.thickness / 2 + 0.07, 0), '#5b6b80');
    trim(new THREE.CylinderGeometry(0.05, 0.05, 0.012, 32), upper.mesh,
        new LeftHanded.Vector3(-upperLength / 2, UPPER.thickness / 2 + 0.006, 0), '#233247');
    const quill = link('quill', forearm.body,
        { type: 'cylinder', radius: QUILL.radius, height: QUILL.length, segments: CYLINDER_SIDES, exact: true },
        new THREE.CylinderGeometry(QUILL.radius, QUILL.radius, QUILL.length, 24),
        frames.quill.add(new LeftHanded.Vector3(0, QUILL.center, 0)), frames.forearm, QUILL.mass, '#c4ccd6');

    // The tool is one link: the plate and the cup are its collision shapes.
    // Its frame is the middle of the plate.
    const toolPlate = TOOL.plate;
    const cup = TOOL.cup;
    const stemLength = TOOL.length - toolPlate.thickness - cup.height;
    const stemCenter = -toolPlate.thickness / 2 - stemLength / 2;
    const cupCenter = toolPlate.thickness / 2 - TOOL.length + cup.height / 2;
    const toolShape = { friction: CUP_FRICTION, group: GROUP.tool, mask: GROUP.table | GROUP.part,
        contactOffset: CONTACT_OFFSET };
    const toolSize = [toolPlate.length, toolPlate.thickness, toolPlate.width];
    const toolBody = articulation.addLink('tool', quill.body,
        pointFromLeftHanded(frames.toolJoint.add(new LeftHanded.Vector3(0, -toolPlate.thickness / 2, 0))),
        rotationFromLeftHanded(frames.tool), null, [
            Object.assign({ type: 'box', size: toolSize }, toolShape),
            Object.assign({ type: 'cylinder', radius: cup.radius, height: cup.height, segments: CYLINDER_SIDES, exact: true,
                offset: pointFromLeftHanded(new LeftHanded.Vector3(0, cupCenter, 0)) }, toolShape)
        ], [0.05, 0.1]);
    const toolMesh = addMesh(boxGeometry(toolSize), '#20a69a');
    meshes.push({ body: toolBody, mesh: toolMesh });
    syncObject(toolBody.actor, toolMesh);
    trim(new THREE.CylinderGeometry(TOOL.stem.radius, TOOL.stem.radius, stemLength, 16), toolMesh,
        new LeftHanded.Vector3(0, stemCenter, 0), '#c4ccd6');
    trim(new THREE.CylinderGeometry(cup.radius, cup.radius, cup.height, 32), toolMesh,
        new LeftHanded.Vector3(0, cupCenter, 0), '#1f2733');
    // Mass, centre of mass and moments of inertia of the plate, the stem and
    // the cup together. The moments are taken for a mass of 1, as in the
    // Babylon.js sample, and PhysX takes them for the mass of the tool.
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
    const inertia = new LeftHanded.Vector3();
    for (const piece of pieces) {
        const offset = (piece.y - toolCenter) * (piece.y - toolCenter);
        inertia.x += piece.mass * (piece.x + offset) / toolMass;
        inertia.y += piece.mass * piece.turn / toolMass;
        inertia.z += piece.mass * (piece.z + offset) / toolMass;
    }
    // The principal axes are the axes of the tool, so the mirror leaves the
    // moments as they are.
    setMassFrame(toolBody, toolMass, new THREE.Vector3(0, toolCenter, 0), new THREE.Quaternion(),
        new THREE.Vector3(inertia.x, inertia.y, inertia.z).multiplyScalar(toolMass));

    // Every joint axis points down in the left-handed frame: a positive angle
    // is then counter-clockwise in the plan view, and a positive stroke is
    // downward. Mirrored, the axis of a turn points up and the stroke still
    // goes down.
    const down = new LeftHanded.Vector3(0, -1, 0);
    function joint(index, child, pivot) {
        const spec = ScaraKinematics.joints[index];
        const prismatic = spec.unit === 'm';
        const record = prismatic
            ? articulation.prismatic(child, pointFromLeftHanded(down),
                { min: spec.min, max: spec.max, force: spec.effort }, HOME_JOINTS[index])
            : articulation.revolute(child, pointFromLeftHanded(pivot), axisFromLeftHanded(down),
                { min: spec.min, max: spec.max, torque: spec.effort }, HOME_JOINTS[index]);
        return { spec: spec, index: index, record: record, child: child, prismatic: prismatic,
            scale: prismatic ? 1 : DEG, command: HOME_JOINTS[index], commandRate: 0 };
    }
    const joints = [
        joint(0, upper.body, frames.shoulder),
        joint(1, forearm.body, frames.elbow),
        joint(2, quill.body, frames.stroke),
        joint(3, toolBody, frames.toolJoint)
    ];
    articulation.finish();
    return { joints: joints, articulation: articulation, meshes: meshes,
        tool: leftHandedView(toolBody), toolBody: toolBody, toolMesh: toolMesh,
        bodies: [plate, pedestal.body, upper.body, forearm.body, quill.body, toolBody] };
}

// The table with the feeder and pallet plates, and the lines on them.
function createCell() {
    const bodies = [];
    const meshes = [];
    const TABLE = ScaraPrograms.TABLE;
    const thickness = ScaraPrograms.PLATE_THICKNESS;
    function slab(name, x, z, depth, width, top, height, color) {
        const center = pointFromLeftHanded(new LeftHanded.Vector3(x, top - height / 2, z));
        const size = [depth, height, width];
        const body = world.addStatic(name, center, new THREE.Quaternion(), [{ type: 'box', size: size, friction: 0.8,
            group: GROUP.table, mask: GROUP.part | GROUP.tool, contactOffset: CONTACT_OFFSET }]);
        const mesh = addMesh(boxGeometry(size), color);
        mesh.castShadow = false;
        mesh.position.copy(center);
        bodies.push(body);
        meshes.push({ body: body, mesh: mesh });
        return mesh;
    }
    slab('table', TABLE.x, TABLE.z, TABLE.depth, TABLE.width, TABLE.height, 0.03, '#93a3b8');
    const FEEDER = ScaraPrograms.FEEDER;
    const PALLET = ScaraPrograms.PALLET;
    slab('feeder-plate', FEEDER.x, FEEDER.z, FEEDER.depth, FEEDER.width, TABLE.height + thickness, thickness, '#dbe4ee');
    slab('pallet-plate', PALLET.x, PALLET.z, PALLET.depth, PALLET.width, TABLE.height + thickness, thickness, '#f0e2c4');
    const legGeometry = new THREE.BoxGeometry(0.04, TABLE.height - 0.03, 0.04);
    const legMaterial = material('#7c8a9d');
    for (const x of [-1, 1]) {
        for (const z of [-1, 1]) {
            const leg = new THREE.Mesh(legGeometry, legMaterial);
            leg.position.copy(pointFromLeftHanded(new LeftHanded.Vector3(TABLE.x + x * (TABLE.depth / 2 - 0.04),
                (TABLE.height - 0.03) / 2, TABLE.z + z * (TABLE.width / 2 - 0.04))));
            leg.castShadow = true;
            leg.receiveShadow = true;
            group.add(leg);
        }
    }
    // The outline of every place, a cross at the points A and B, and the edge
    // of the reach in both arm forms.
    const PART = ScaraPrograms.PART;
    const lift = 0.0012;
    const outlines = [];
    function segment(a, b) {
        const first = pointFromLeftHanded(a);
        const second = pointFromLeftHanded(b);
        outlines.push(first.x, first.y, first.z, second.x, second.y, second.z);
    }
    for (const place of ScaraPrograms.feeder.concat(ScaraPrograms.pallet, [ScaraPrograms.heavy])) {
        const turn = yawRotation(place.yaw);
        const corners = [[-1, -1], [1, -1], [1, 1], [-1, 1], [-1, -1]].map(function (corner) {
            return rotate(new LeftHanded.Vector3(corner[0] * (PART.length / 2 + 0.004), 0, corner[1] * (PART.width / 2 + 0.004)), turn)
                .add(new LeftHanded.Vector3(place.x, place.surface + lift, place.z));
        });
        for (let i = 0; i < 4; i++) {
            segment(corners[i], corners[i + 1]);
        }
    }
    for (const point of [ScaraPrograms.pointA, ScaraPrograms.pointB]) {
        segment(new LeftHanded.Vector3(point.x - 0.02, TABLE.height + lift, point.z),
            new LeftHanded.Vector3(point.x + 0.02, TABLE.height + lift, point.z));
        segment(new LeftHanded.Vector3(point.x, TABLE.height + lift, point.z - 0.02),
            new LeftHanded.Vector3(point.x, TABLE.height + lift, point.z + 0.02));
    }
    const outlineGeometry = new THREE.BufferGeometry();
    outlineGeometry.setAttribute('position', new THREE.Float32BufferAttribute(outlines, 3));
    group.add(new THREE.LineSegments(outlineGeometry, new THREE.LineBasicMaterial({ color: new THREE.Color('#56677c') })));
    reachLines = [ScaraKinematics.RIGHTY, ScaraKinematics.LEFTY].map(function (form) {
        const points = ScaraKinematics.workspaceOutline(form, 3).map(function (point) {
            return pointFromLeftHanded(new LeftHanded.Vector3(point[0],
                TABLE.height + thickness + lift + (form > 0 ? 0.0006 : 0), point[1]));
        });
        const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(points),
            new THREE.LineBasicMaterial({ color: new THREE.Color(FORM_COLORS[form]) }));
        group.add(line);
        return line;
    });
    return { bodies: bodies, meshes: meshes };
}

function createPart(key, place, mass, color) {
    const PART = ScaraPrograms.PART;
    const size = [PART.length, PART.thickness, PART.width];
    const body = world.addDynamic('part-' + key,
        pointFromLeftHanded(new LeftHanded.Vector3(place.x, place.surface + PART.thickness / 2, place.z)),
        rotationFromLeftHanded(yawRotation(place.yaw)), mass,
        [{ type: 'box', size: size, friction: PART_FRICTION, group: GROUP.part,
            mask: GROUP.world | GROUP.table | GROUP.part | GROUP.tool | GROUP.arm, contactOffset: CONTACT_OFFSET }],
        [0.05, 0.1]);
    body.actor.setSolverIterationCounts(PART_ITERATIONS[0], PART_ITERATIONS[1]);
    const mesh = addMesh(boxGeometry(size), color);
    syncObject(body.actor, mesh);
    // `view` stands for the mesh of the Babylon.js sample: its position and
    // rotationQuaternion, in the left-handed frame.
    return { key: key, mass: mass, mesh: mesh, body: body, view: leftHandedView(body) };
}

function disposeParts() {
    for (const part of parts || []) {
        viewer.hide(part.body);
        world.removeBody(part.body);
        group.remove(part.mesh);
        part.mesh.geometry.dispose();
        part.mesh.material.dispose();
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
    if (shapesVisible) {
        parts.forEach(function (part) { viewer.show(part.body); });
    }
    vacuum.part = null;
    vacuum.lastPart = null;
    carryAnchor = null;
}

// Adds the position of a point (left-handed) to its trail, once for each
// rendered frame.
function extendTrail(trail, position) {
    trail.add(pointFromLeftHanded(position));
}

// `placements` holds the last parts that were put down; the counts and the
// largest errors cover all of them.
function freshStats() {
    return { loops: 0, failures: 0, placed: 0, placements: [], largestPlacement: 0, largestAngle: 0,
        stages: {}, forms: [], cycles: [], largestSlip: 0, largestToolError: 0 };
}

// The floor of the Babylon.js sample: 6 m across, with a line every half
// metre. The lines are drawn in pieces of half a metre: the camera stands
// close to the floor, and a software renderer that drops a line with one end
// behind the camera then drops only the pieces there.
function createFloor() {
    const floorMesh = new THREE.Mesh(new THREE.BoxGeometry(6, 0.10, 6), material('#e2e8f0'));
    floorMesh.position.y = -0.05;
    floorMesh.receiveShadow = true;
    group.add(floorMesh);
    const points = [];
    for (let i = -3; i <= 3; i += 0.5) {
        for (let j = -3; j < 3; j += 0.5) {
            points.push(i, 0.002, j, i, 0.002, j + 0.5, j, 0.002, i, j + 0.5, 0.002, i);
        }
    }
    const gridGeometry = new THREE.BufferGeometry();
    gridGeometry.setAttribute('position', new THREE.Float32BufferAttribute(points, 3));
    group.add(new THREE.LineSegments(gridGeometry, new THREE.LineBasicMaterial({ color: 0xbac7d8 })));
    const body = world.addStatic('floor', new THREE.Vector3(0, -0.05, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [6, 0.10, 6], friction: 0.8, group: GROUP.world, mask: GROUP.part,
            contactOffset: CONTACT_OFFSET }]);
    return { body: body, mesh: floorMesh };
}

function createWorld() {
    world = new PhysicsWorld(-GRAVITY);
    group = new THREE.Group();
    stage.scene.add(group);
    const floor = createFloor();
    trajectory = null;
    lastToolPoint = null;
    toolSpeed = 0;
    carryAnchor = null;
    marks = { begin: 0, planned: 0, cycle: null };
    vacuum = { on: false, pressure: VACUUM.pressure, level: 0, force: 0, part: null, lastPart: null, gap: 0 };
    robot = createRobot();
    cell = createCell();
    cell.bodies.push(floor.body);
    cell.meshes.push(floor);
    viewer = new ShapeViewer(stage.scene);
    commandTrail = new Trail(group, '#d32955', 420);
    physicalTrail = new Trail(group, '#2563eb', 420);
    parts = [];
    task = new ScaraTask({ move: startMove, vacuum: setVacuum, mark: mark, failed: programFailed });
    stats = freshStats();
    world.before.push(function () { control(TIME_STEP); });
    world.after.push(function () { physicsTicks++; });
}

// Position of a joint as the articulation has it: an angle in degrees, or the
// stroke in m.
function measureJoint(joint) {
    return joint.prismatic ? Articulation.position(joint.record) : Articulation.angle(joint.record);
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
        point: position.add(rotate(new LeftHanded.Vector3(0, TOOL.plate.thickness / 2 - TOOL.length, 0), rotation)),
        down: rotate(new LeftHanded.Vector3(0, -1, 0), rotation),
        yaw: yawOf(rotation)
    };
}

// The tool point that the joint commands ask for.
function commandToolPoint() {
    const pose = ScaraKinematics.forward(commandJoints());
    return new LeftHanded.Vector3(pose.x, pose.height, pose.z);
}

function toolError() {
    return LeftHanded.Vector3.Distance(commandToolPoint(), physicalTool().point);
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
            joint.command = LeftHanded.Scalar.Clamp(joints[index], joint.spec.min, joint.spec.max);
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
    let normal = rotate(LeftHanded.Axis.Y, rotation);
    if (LeftHanded.Vector3.Dot(normal, tool.down) > 0) {
        normal = normal.scale(-1);
    }
    const offset = tool.point.subtract(position);
    const gap = LeftHanded.Vector3.Dot(offset, normal) - PART.thickness / 2;
    const local = rotate(offset, rotation.conjugate());
    const reach = TOOL.cup.radius - SEAL.rim;
    return {
        gap: gap,
        tilt: Math.acos(LeftHanded.Scalar.Clamp(-LeftHanded.Vector3.Dot(normal, tool.down), -1, 1)) / DEG,
        inside: Math.abs(local.x) <= PART.length / 2 - reach && Math.abs(local.z) <= PART.width / 2 - reach,
        point: tool.point.subtract(normal.scale(gap))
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
        // A pair of opposite forces of PhysX, on the part at the face under
        // the cup and on the tool link at the face of the cup.
        const pull = tool.down.scale(-vacuum.force);
        applyForce(vacuum.part.body, pointFromLeftHanded(pull), pointFromLeftHanded(metrics.point));
        applyForce(robot.toolBody, pointFromLeftHanded(pull.scale(-1)), pointFromLeftHanded(tool.point));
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
            joint.command = LeftHanded.Scalar.Clamp(measured[index], joint.spec.min, joint.spec.max);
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
        released: !vacuum.part && (!last || bodyVelocity(last.body).length() < REST.speed &&
            angularSpeed(last.body) < REST.turn)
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
    toolSpeed = lastToolPoint ? LeftHanded.Vector3.Distance(tool.point, lastToolPoint) / dt : 0;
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
        const velocity = LeftHanded.Scalar.Clamp(
            joint.commandRate + JOINT_GAIN * (joint.command - measured[index]), -limit, limit);
        Articulation.setVelocity(joint.record, velocity * joint.scale);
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
    text('program-step', task.step ? task.step.label : '–');
    text('result', message || '–');
    text('arm-form', ScaraKinematics.formName(ScaraKinematics.forward(commandJoints()).form) +
        (trajectory ? ', ' + trajectory.plan.mode + ' move' : ''));
    text('joints-arm', measured[0].toFixed(1) + ' / ' + measured[1].toFixed(1) + ' deg');
    text('joints-tool', (measured[2] * 1000).toFixed(1) + ' mm / ' + measured[3].toFixed(1) + ' deg');
    text('tool-position', tool.point.x.toFixed(3) + ' / ' + tool.point.z.toFixed(3) + ' / ' + tool.point.y.toFixed(3) + ' m');
    text('tool-error', (LeftHanded.Vector3.Distance(command, tool.point) * 1000).toFixed(1) + ' mm, ' +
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

function allBodies() {
    return robot.bodies.concat(cell.bodies, parts.map(function (part) { return part.body; }));
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const body of allBodies()) {
        if (visible) {
            viewer.show(body);
        } else {
            viewer.hide(body);
        }
    }
}

function setTrails(visible) {
    commandTrail.line.visible = visible;
    physicalTrail.line.visible = visible;
}

function setReachLines(visible) {
    reachLines.forEach(function (line) { line.visible = visible; });
}

function draw() {
    for (const entry of robot.meshes) {
        syncObject(entry.body.actor, entry.mesh);
    }
    for (const part of parts) {
        syncObject(part.body.actor, part.mesh);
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
    disposeParts();
    viewer.dispose();
    commandTrail.dispose();
    physicalTrail.dispose();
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

// Size (m) of the shapes of a body along its own axes: as PhysX has them
// (the bounds of every PhysX geometry at its pose in the body) and as the
// shape viewer draws them (the body must be shown).
function shapeSizes(body) {
    const PhysX = world.PhysX;
    const bounds = new PhysX.PxBounds3();
    const low = [Infinity, Infinity, Infinity];
    const high = [-Infinity, -Infinity, -Infinity];
    for (const record of body.shapes) {
        PhysX.PxGeometryQuery.prototype.computeGeomBounds(bounds, record.shape.getGeometry(), record.shape.getLocalPose(), 0);
        ['x', 'y', 'z'].forEach(function (axis, index) {
            low[index] = Math.min(low[index], bounds.minimum[axis]);
            high[index] = Math.max(high[index], bounds.maximum[axis]);
        });
    }
    PhysX.destroy(bounds);
    let drawn = null;
    const entry = viewer.entries.get(body);
    if (entry) {
        const box = new THREE.Box3();
        for (const child of entry.children) {
            child.updateMatrix();
            child.geometry.computeBoundingBox();
            box.union(child.geometry.boundingBox.clone().applyMatrix4(child.matrix));
        }
        drawn = box.getSize(new THREE.Vector3()).toArray();
    }
    return { physics: high.map(function (value, index) { return value - low[index]; }), drawn: drawn };
}

window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    GRAVITY: GRAVITY,
    HOME_JOINTS: HOME_JOINTS,
    VACUUM: VACUUM,
    TOOL: TOOL,
    READY: READY,
    get world() { return world; },
    get robot() { return robot; },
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
    get viewer() { return viewer; },
    get stage() { return stage; },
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
    startLoop: startLoop,
    stopLoop: stopLoop,
    advanceFrame: function (milliseconds) { world.advance(milliseconds); },
    draw: draw,
    bodyVelocity: bodyVelocity,
    angularSpeed: angularSpeed,
    mass: function (body) { return body.actor.getMass(); },
    // Moves a part by a left-handed offset (m), for the tests.
    shiftPart: function (part, offset) { shiftBody(part.body, pointFromLeftHanded(offset)); },
    // Every body with its mesh: the mesh has the size of the box or the
    // cylinder that the body stands for.
    bodyMeshes: function () {
        return robot.meshes.concat(cell.meshes, parts.map(function (part) {
            return { body: part.body, mesh: part.mesh };
        }));
    },
    shapeSizes: shapeSizes,
    counts: function () {
        return [shapeCount(), world.bodies.length, (world.articulations || []).length, objectCount(stage.scene)];
    }
};

async function init() {
    // The camera stands in front of the table, with the robot behind it.
    stage = createStage(canvas, { alpha: 0.55, beta: 1.0, radius: 1.6, target: new THREE.Vector3(0.38, 0.58, -0),
        minDistance: 0.8, maxDistance: 8 });
    stage.camera.near = 0.02;
    stage.camera.updateProjectionMatrix();
    // This sample has a floor of 6 m with a line every half metre (see
    // createFloor) in place of the floor and the grid of the stage. The cell
    // is small, so the shadows are drawn for the middle of the floor only.
    for (const child of stage.scene.children.slice()) {
        if ((child.isMesh && child.geometry.parameters && child.geometry.parameters.width === 12) || child.isLineSegments) {
            stage.scene.remove(child);
            disposeObject(child);
        }
    }
    const shadowCamera = stage.sun.shadow.camera;
    shadowCamera.left = -1.6;
    shadowCamera.right = 1.6;
    shadowCamera.top = 1.6;
    shadowCamera.bottom = -1.6;
    shadowCamera.updateProjectionMatrix();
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
