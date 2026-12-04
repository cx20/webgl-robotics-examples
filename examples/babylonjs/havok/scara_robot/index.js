const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const GRAVITY = 9.81;
// Joint servo: velocity command = command rate + gain * position error,
// executed by the Havok velocity motor inside the effort of the joint. A motor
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

let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let shadow;
let physicsViewer;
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
    if (engine) {
        engine.stopRenderLoop();
    }
}

async function createEngine() {
    const requested = new URLSearchParams(location.search).get('renderer') || 'auto';
    if (!['auto', 'webgl', 'webgpu'].includes(requested)) {
        throw new Error('Unknown renderer. Use auto, webgl or webgpu.');
    }
    let fallback = '';
    if (requested !== 'webgl') {
        let gpuEngine;
        try {
            if (await BABYLON.WebGPUEngine.IsSupportedAsync) {
                gpuEngine = new BABYLON.WebGPUEngine(canvas, { antialias: true });
                await gpuEngine.initAsync({
                    jsPath: RoboticsCdn.shaderFile('glslang/glslang.js'),
                    wasmPath: RoboticsCdn.shaderFile('glslang/glslang.wasm')
                }, {
                    jsPath: RoboticsCdn.shaderFile('twgsl/twgsl.js'),
                    wasmPath: RoboticsCdn.shaderFile('twgsl/twgsl.wasm')
                });
                document.getElementById('status').textContent = 'WebGPU | Havok | Physics: 240 Hz';
                return gpuEngine;
            }
            fallback = 'WebGPU unavailable';
        } catch (error) {
            console.warn('WebGPU initialization failed; falling back to WebGL.', error);
            fallback = 'WebGPU initialization failed: ' + error.message;
            if (gpuEngine) {
                try {
                    gpuEngine.dispose();
                } catch (disposeError) {
                    console.warn('Could not fully dispose the partially initialized WebGPU engine.', disposeError);
                }
            }
            const replacement = canvas.cloneNode(false);
            canvas.replaceWith(replacement);
            canvas = replacement;
        }
    }
    const glEngine = new BABYLON.Engine(canvas, true);
    document.getElementById('status').textContent = 'WebGL ' + glEngine.webGLVersion +
        ' | Havok | Physics: 240 Hz' + (fallback ? ' | ' + fallback + '; using WebGL.' : '');
    return glEngine;
}

function material(name, hex, currentScene) {
    const result = new BABYLON.StandardMaterial(name, currentScene);
    result.diffuseColor = BABYLON.Color3.FromHexString(hex);
    result.specularColor.set(0.2, 0.2, 0.2);
    return result;
}

function rotate(vector, quaternion) {
    const result = new BABYLON.Vector3();
    vector.rotateByQuaternionToRef(quaternion, result);
    return result;
}

function localPoint(mesh, worldPoint) {
    return rotate(worldPoint.subtract(mesh.position), mesh.rotationQuaternion.conjugate());
}

function worldPoint(mesh, local) {
    return mesh.position.add(rotate(local, mesh.rotationQuaternion));
}

// The rotation of a body that is turned by `degrees` in the plan view of
// ScaraKinematics: counter-clockwise seen from above, from X toward Z. In the
// left-handed scene that is a turn about the axis that points down.
function yawRotation(degrees) {
    return BABYLON.Quaternion.RotationAxis(BABYLON.Axis.Y, -degrees * DEG);
}

// Yaw (deg) of a body that stands upright.
function yawOf(quaternion) {
    const axis = rotate(BABYLON.Axis.X, quaternion);
    return Math.atan2(axis.z, axis.x) / DEG;
}

// Havok rounds the edges of a box or cylinder shape, and the physics viewer
// draws only the core of the shape, smaller by the radius of the edges on
// every side: 15 mm for a box and 5% of its smallest dimension for a
// cylinder. A convex hull has a radius of 1.5% of its smallest dimension, so
// the boxes and cylinders of this sample are convex hulls. A cylinder shape
// of Havok is a prism with 16 sides, and so is its hull here. The body keeps
// the mass properties of the box or the cylinder.
function hullAggregate(mesh, shapeType, options, currentScene) {
    const size = mesh.getBoundingInfo().boundingBox.extendSize.scale(2);
    const round = shapeType === BABYLON.PhysicsShapeType.CYLINDER;
    const source = round
        ? BABYLON.MeshBuilder.CreateCylinder('hull-source',
            { diameter: size.x, height: size.y, tessellation: 16 }, currentScene)
        : mesh;
    const aggregate = new BABYLON.PhysicsAggregate(mesh, BABYLON.PhysicsShapeType.CONVEX_HULL,
        Object.assign({}, options, { mesh: source }), currentScene);
    if (round) {
        source.dispose();
    }
    if (options.mass > 0) {
        const x = size.x * size.x;
        const y = size.y * size.y;
        const z = size.z * size.z;
        // Havok takes the moments of inertia for a mass of 1.
        aggregate.body.setMassProperties({
            mass: options.mass,
            centerOfMass: BABYLON.Vector3.Zero(),
            inertia: round
                ? new BABYLON.Vector3((3 * x / 4 + y) / 12, x / 8, (3 * x / 4 + y) / 12)
                : new BABYLON.Vector3((y + z) / 12, (x + z) / 12, (x + y) / 12),
            inertiaOrientation: BABYLON.Quaternion.Identity()
        });
    }
    return aggregate;
}

// A convex hull of the points (x, y, z, x, ...) given in the frame of the
// body. It stands for a box or a cylinder shape; see hullAggregate.
function hullShape(positions, currentScene) {
    const source = new BABYLON.Mesh('hull-source', currentScene);
    const data = new BABYLON.VertexData();
    data.positions = positions;
    data.indices = [0, 1, 2];
    data.applyToMesh(source);
    const shape = new BABYLON.PhysicsShapeConvexHull(source, currentScene);
    source.dispose();
    return shape;
}

// Joint positions to the frames of the links in the scene.
function armFrames(positions) {
    const pose = ScaraKinematics.forward(positions);
    return {
        upper: yawRotation(positions[0]),
        forearm: yawRotation(positions[0] + positions[1]),
        tool: yawRotation(pose.yaw),
        shoulder: new BABYLON.Vector3(0, HEIGHTS.shoulder, 0),
        elbow: new BABYLON.Vector3(pose.elbow.x, HEIGHTS.elbow, pose.elbow.z),
        stroke: new BABYLON.Vector3(pose.x, HEIGHTS.stroke, pose.z),
        quill: new BABYLON.Vector3(pose.x, HEIGHTS.stroke - positions[2], pose.z),
        toolJoint: new BABYLON.Vector3(pose.x, HEIGHTS.stroke - QUILL.below - positions[2], pose.z)
    };
}

function createRobot(currentScene) {
    const plugin = currentScene.getPhysicsEngine().getPhysicsPlugin();
    const aggregates = [];
    const constraints = [];
    const shapes = [];
    const frames = armFrames(HOME_JOINTS);
    const identity = BABYLON.Quaternion.Identity();
    const BOX = BABYLON.PhysicsShapeType.BOX;
    const CYLINDER = BABYLON.PhysicsShapeType.CYLINDER;

    function link(name, cylinder, dimensions, position, rotation, mass, color) {
        const mesh = cylinder
            ? BABYLON.MeshBuilder.CreateCylinder(name, dimensions, currentScene)
            : BABYLON.MeshBuilder.CreateBox(name, dimensions, currentScene);
        mesh.position.copyFrom(position);
        mesh.rotationQuaternion = rotation.clone();
        mesh.material = material(name + '-material', color, currentScene);
        shadow.addShadowCaster(mesh);
        const aggregate = hullAggregate(mesh, cylinder ? CYLINDER : BOX,
            { mass: mass, friction: 0.6, restitution: 0 }, currentScene);
        aggregate.shape.filterMembershipMask = GROUP.arm;
        aggregate.shape.filterCollideMask = GROUP.part;
        if (mass > 0) {
            aggregate.body.setLinearDamping(0.05);
            aggregate.body.setAngularDamping(0.1);
            plugin.setActivationControl(aggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
        }
        aggregates.push(aggregate);
        return mesh;
    }

    // A part of a link that is only drawn.
    function trim(name, cylinder, dimensions, parent, position, color) {
        const mesh = cylinder
            ? BABYLON.MeshBuilder.CreateCylinder(name, dimensions, currentScene)
            : BABYLON.MeshBuilder.CreateBox(name, dimensions, currentScene);
        mesh.parent = parent;
        mesh.position.copyFrom(position);
        mesh.material = material(name + '-material', color, currentScene);
        mesh.isPickable = false;
        shadow.addShadowCaster(mesh);
        return mesh;
    }

    const plateHeight = PEDESTAL.plateHeight;
    link('pedestal-plate', false, { width: PEDESTAL.plate, height: plateHeight, depth: PEDESTAL.plate },
        new BABYLON.Vector3(0, plateHeight / 2, 0), identity, 0, '#48576b');
    const pedestal = link('pedestal', true,
        { diameter: 2 * PEDESTAL.radius, height: HEIGHTS.shoulder - plateHeight, tessellation: 48 },
        new BABYLON.Vector3(0, (HEIGHTS.shoulder + plateHeight) / 2, 0), identity, 0, '#48576b');
    const upperLength = ScaraKinematics.geometry.upper;
    const forearmLength = ScaraKinematics.geometry.forearm;
    const upper = link('upper-arm', false, { width: UPPER.length, height: UPPER.thickness, depth: UPPER.width },
        frames.shoulder.add(rotate(new BABYLON.Vector3(upperLength / 2, UPPER.thickness / 2, 0), frames.upper)),
        frames.upper, UPPER.mass, '#387ace');
    const forearm = link('forearm', false, { width: FOREARM.length, height: FOREARM.thickness, depth: FOREARM.width },
        frames.elbow.add(rotate(new BABYLON.Vector3(forearmLength / 2, FOREARM.thickness / 2, 0), frames.forearm)),
        frames.forearm, FOREARM.mass, '#e89538');
    // The housing of the stroke and tool motors, and a cap on the shoulder axis.
    trim('motor-housing', false, { width: 0.12, height: 0.14, depth: 0.12 }, forearm,
        new BABYLON.Vector3(0.05 - forearmLength / 2, FOREARM.thickness / 2 + 0.07, 0), '#5b6b80');
    trim('shoulder-cap', true, { diameter: 0.10, height: 0.012, tessellation: 32 }, upper,
        new BABYLON.Vector3(-upperLength / 2, UPPER.thickness / 2 + 0.006, 0), '#233247');
    const quill = link('quill', true, { diameter: 2 * QUILL.radius, height: QUILL.length, tessellation: 24 },
        frames.quill.add(new BABYLON.Vector3(0, QUILL.center, 0)), frames.forearm, QUILL.mass, '#c4ccd6');

    // The tool is one body: the plate and the cup are its collision shapes.
    // Its frame is the middle of the plate.
    const plate = TOOL.plate;
    const cup = TOOL.cup;
    const tool = BABYLON.MeshBuilder.CreateBox('tool-plate',
        { width: plate.length, height: plate.thickness, depth: plate.width }, currentScene);
    tool.position.copyFrom(frames.toolJoint.add(new BABYLON.Vector3(0, -plate.thickness / 2, 0)));
    tool.rotationQuaternion = frames.tool.clone();
    tool.material = material('tool-plate-material', '#20a69a', currentScene);
    shadow.addShadowCaster(tool);
    const stemLength = TOOL.length - plate.thickness - cup.height;
    const stemCenter = -plate.thickness / 2 - stemLength / 2;
    const cupCenter = plate.thickness / 2 - TOOL.length + cup.height / 2;
    trim('tool-stem', true, { diameter: 2 * TOOL.stem.radius, height: stemLength, tessellation: 16 }, tool,
        new BABYLON.Vector3(0, stemCenter, 0), '#c4ccd6');
    trim('suction-cup', true, { diameter: 2 * cup.radius, height: cup.height, tessellation: 32 }, tool,
        new BABYLON.Vector3(0, cupCenter, 0), '#1f2733');
    const toolBody = new BABYLON.PhysicsBody(tool, BABYLON.PhysicsMotionType.DYNAMIC, false, currentScene);
    const container = new BABYLON.PhysicsShapeContainer(currentScene);
    const platePoints = [];
    for (const x of [-plate.length / 2, plate.length / 2]) {
        for (const y of [-plate.thickness / 2, plate.thickness / 2]) {
            for (const z of [-plate.width / 2, plate.width / 2]) {
                platePoints.push(x, y, z);
            }
        }
    }
    const cupPoints = [];
    for (let k = 0; k < 16; k++) {
        for (const y of [cupCenter - cup.height / 2, cupCenter + cup.height / 2]) {
            cupPoints.push(cup.radius * Math.cos(k * Math.PI / 8), y, cup.radius * Math.sin(k * Math.PI / 8));
        }
    }
    for (const points of [platePoints, cupPoints]) {
        const shape = hullShape(points, currentScene);
        shape.material = { friction: CUP_FRICTION, staticFriction: CUP_FRICTION, restitution: 0 };
        shape.filterMembershipMask = GROUP.tool;
        shape.filterCollideMask = GROUP.table | GROUP.part;
        container.addChild(shape);
        shapes.push(shape);
    }
    container.filterMembershipMask = GROUP.tool;
    container.filterCollideMask = GROUP.table | GROUP.part;
    shapes.push(container);
    toolBody.shape = container;
    // Mass, centre of mass and moments of inertia of the plate, the stem and
    // the cup together. Havok takes the moments for a mass of 1.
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
    const inertia = new BABYLON.Vector3();
    for (const piece of pieces) {
        const offset = (piece.y - toolCenter) * (piece.y - toolCenter);
        inertia.x += piece.mass * (piece.x + offset) / toolMass;
        inertia.y += piece.mass * piece.turn / toolMass;
        inertia.z += piece.mass * (piece.z + offset) / toolMass;
    }
    toolBody.setMassProperties({ mass: toolMass, centerOfMass: new BABYLON.Vector3(0, toolCenter, 0),
        inertia: inertia, inertiaOrientation: BABYLON.Quaternion.Identity() });
    toolBody.setLinearDamping(0.05);
    toolBody.setAngularDamping(0.1);
    plugin.setActivationControl(toolBody, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);

    // Every joint axis points down: a positive angle is then counter-clockwise
    // in the plan view, and a positive stroke is downward.
    const A = BABYLON.PhysicsConstraintAxis;
    const down = new BABYLON.Vector3(0, -1, 0);
    function joint(index, parent, child, parentPoint, childPoint) {
        const spec = ScaraKinematics.joints[index];
        const prismatic = spec.unit === 'm';
        const motorAxis = prismatic ? A.LINEAR_X : A.ANGULAR_X;
        const scale = prismatic ? 1 : DEG;
        const pivotA = localPoint(parent, parentPoint);
        const pivotB = localPoint(child, childPoint);
        const limits = [A.LINEAR_X, A.LINEAR_Y, A.LINEAR_Z, A.ANGULAR_X, A.ANGULAR_Y, A.ANGULAR_Z].map(function (axis) {
            return axis === motorAxis
                ? { axis: axis, minLimit: spec.min * scale, maxLimit: spec.max * scale }
                : { axis: axis, minLimit: 0, maxLimit: 0 };
        });
        const constraint = new BABYLON.Physics6DoFConstraint({
            pivotA: pivotA, pivotB: pivotB,
            axisA: down, axisB: down,
            perpAxisA: BABYLON.Axis.X, perpAxisB: BABYLON.Axis.X,
            collision: false
        }, limits, currentScene);
        parent.physicsBody.addConstraint(child.physicsBody, constraint);
        constraint.setAxisMotorType(motorAxis, BABYLON.PhysicsConstraintMotorType.VELOCITY);
        constraint.setAxisMotorMaxForce(motorAxis, spec.effort);
        constraint.setAxisMotorTarget(motorAxis, 0);
        constraints.push(constraint);
        return { spec: spec, index: index, constraint: constraint, parent: parent, child: child, axis: down,
            motorAxis: motorAxis, prismatic: prismatic, scale: scale, pivotA: pivotA, pivotB: pivotB,
            command: HOME_JOINTS[index], commandRate: 0 };
    }
    const joints = [
        joint(0, pedestal, upper, frames.shoulder, frames.shoulder),
        joint(1, upper, forearm, frames.elbow, frames.elbow),
        joint(2, forearm, quill, frames.stroke, frames.quill),
        joint(3, quill, tool, frames.toolJoint, frames.toolJoint)
    ];
    return { joints: joints, aggregates: aggregates, constraints: constraints, shapes: shapes,
        tool: tool, toolBody: toolBody,
        bodies: aggregates.map(function (aggregate) { return aggregate.body; }).concat([toolBody]) };
}

// The table with the feeder and pallet plates, and the lines on them.
function createCell(currentScene) {
    const aggregates = [];
    const TABLE = ScaraPrograms.TABLE;
    const thickness = ScaraPrograms.PLATE_THICKNESS;
    function slab(name, x, z, depth, width, top, height, color) {
        const mesh = BABYLON.MeshBuilder.CreateBox(name, { width: depth, height: height, depth: width }, currentScene);
        mesh.position.set(x, top - height / 2, z);
        mesh.material = material(name + '-material', color, currentScene);
        mesh.receiveShadows = true;
        const aggregate = hullAggregate(mesh, BABYLON.PhysicsShapeType.BOX,
            { mass: 0, friction: 0.8, restitution: 0 }, currentScene);
        aggregate.shape.filterMembershipMask = GROUP.table;
        aggregate.shape.filterCollideMask = GROUP.part | GROUP.tool;
        aggregates.push(aggregate);
        return mesh;
    }
    slab('table', TABLE.x, TABLE.z, TABLE.depth, TABLE.width, TABLE.height, 0.03, '#93a3b8');
    const FEEDER = ScaraPrograms.FEEDER;
    const PALLET = ScaraPrograms.PALLET;
    slab('feeder-plate', FEEDER.x, FEEDER.z, FEEDER.depth, FEEDER.width, TABLE.height + thickness, thickness, '#dbe4ee');
    slab('pallet-plate', PALLET.x, PALLET.z, PALLET.depth, PALLET.width, TABLE.height + thickness, thickness, '#f0e2c4');
    const legMaterial = material('table-leg-material', '#7c8a9d', currentScene);
    for (const x of [-1, 1]) {
        for (const z of [-1, 1]) {
            const leg = BABYLON.MeshBuilder.CreateBox('table-leg',
                { width: 0.04, height: TABLE.height - 0.03, depth: 0.04 }, currentScene);
            leg.position.set(TABLE.x + x * (TABLE.depth / 2 - 0.04), (TABLE.height - 0.03) / 2,
                TABLE.z + z * (TABLE.width / 2 - 0.04));
            leg.material = legMaterial;
            leg.isPickable = false;
            shadow.addShadowCaster(leg);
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
            return rotate(new BABYLON.Vector3(corner[0] * (PART.length / 2 + 0.004), 0, corner[1] * (PART.width / 2 + 0.004)), turn)
                .add(new BABYLON.Vector3(place.x, place.surface + lift, place.z));
        });
        outlines.push(corners);
    }
    for (const point of [ScaraPrograms.pointA, ScaraPrograms.pointB]) {
        outlines.push([new BABYLON.Vector3(point.x - 0.02, TABLE.height + lift, point.z),
            new BABYLON.Vector3(point.x + 0.02, TABLE.height + lift, point.z)]);
        outlines.push([new BABYLON.Vector3(point.x, TABLE.height + lift, point.z - 0.02),
            new BABYLON.Vector3(point.x, TABLE.height + lift, point.z + 0.02)]);
    }
    const outlineMesh = BABYLON.MeshBuilder.CreateLineSystem('place-outlines', { lines: outlines }, currentScene);
    outlineMesh.color = BABYLON.Color3.FromHexString('#56677c');
    outlineMesh.isPickable = false;
    reachLines = [ScaraKinematics.RIGHTY, ScaraKinematics.LEFTY].map(function (form) {
        const points = ScaraKinematics.workspaceOutline(form, 3).map(function (point) {
            return new BABYLON.Vector3(point[0], TABLE.height + thickness + lift + (form > 0 ? 0.0006 : 0), point[1]);
        });
        const line = BABYLON.MeshBuilder.CreateLines('reach-' + ScaraKinematics.formName(form).toLowerCase(),
            { points: points }, currentScene);
        line.color = BABYLON.Color3.FromHexString(FORM_COLORS[form]);
        line.isPickable = false;
        return line;
    });
    return { aggregates: aggregates };
}

function createPart(key, place, mass, color, currentScene) {
    const PART = ScaraPrograms.PART;
    const mesh = BABYLON.MeshBuilder.CreateBox('part-' + key,
        { width: PART.length, height: PART.thickness, depth: PART.width }, currentScene);
    mesh.position.set(place.x, place.surface + PART.thickness / 2, place.z);
    mesh.rotationQuaternion = yawRotation(place.yaw);
    mesh.material = material('part-material-' + key, color, currentScene);
    shadow.addShadowCaster(mesh);
    mesh.receiveShadows = true;
    const aggregate = hullAggregate(mesh, BABYLON.PhysicsShapeType.BOX,
        { mass: mass, friction: PART_FRICTION, restitution: 0 }, currentScene);
    aggregate.shape.material = { friction: PART_FRICTION, staticFriction: PART_FRICTION, restitution: 0 };
    aggregate.shape.filterMembershipMask = GROUP.part;
    aggregate.shape.filterCollideMask = GROUP.world | GROUP.table | GROUP.part | GROUP.tool | GROUP.arm;
    aggregate.body.setLinearDamping(0.05);
    aggregate.body.setAngularDamping(0.1);
    currentScene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(
        aggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
    return { key: key, mass: mass, mesh: mesh, aggregate: aggregate, body: aggregate.body };
}

function disposeParts() {
    for (const part of parts || []) {
        physicsViewer.hideBody(part.body);
        part.aggregate.dispose();
        part.mesh.material.dispose();
        part.mesh.dispose();
    }
    parts = [];
}

// Puts six parts on the feeder and the heavy part on the table.
function resetParts() {
    disposeParts();
    ScaraPrograms.feeder.forEach(function (place, index) {
        parts.push(createPart(index, place, ScaraPrograms.PART.mass, PART_COLORS[index], scene));
    });
    parts.push(createPart('heavy', ScaraPrograms.heavy, ScaraPrograms.HEAVY_MASS, '#3b4656', scene));
    if (shapesVisible) {
        parts.forEach(function (part) { physicsViewer.showBody(part.body); });
    }
    vacuum.part = null;
    vacuum.lastPart = null;
    carryAnchor = null;
}

// The trail of a point: a tube of eight sides around its path, drawn by a
// TrailMesh. A TrailMesh draws each section in the XY plane of the node that
// it follows, so the trail follows a node of its own that looks along the
// motion. The material is not lit, so the tube has one colour.
function createTrail(name, diameter, length, hex, currentScene) {
    const head = new BABYLON.TransformNode(name + '-head', currentScene);
    const trail = new BABYLON.TrailMesh(name, head, currentScene,
        { diameter: diameter, length: length, sections: 8, autoStart: false });
    trail.material = material(name + '-material', hex, currentScene);
    trail.material.emissiveColor = trail.material.diffuseColor;
    trail.material.disableLighting = true;
    trail.isPickable = false;
    trail.metadata = { head: head, started: false };
    return trail;
}

// Adds the position of the point to its trail, once for each rendered frame.
function extendTrail(trail, position) {
    const head = trail.metadata.head;
    const step = position.subtract(head.position);
    if (trail.metadata.started && step.lengthSquared() > 1e-10) {
        head.setDirection(step);
    }
    head.position.copyFrom(position);
    head.computeWorldMatrix(true);
    if (trail.metadata.started) {
        trail.update();
    } else {
        // The mesh is created at the origin; the trail starts at the point.
        trail.reset();
        trail.metadata.started = true;
    }
}

// `placements` holds the last parts that were put down; the counts and the
// largest errors cover all of them.
function freshStats() {
    return { loops: 0, failures: 0, placed: 0, placements: [], largestPlacement: 0, largestAngle: 0,
        stages: {}, forms: [], cycles: [], largestSlip: 0, largestToolError: 0 };
}

function createScene() {
    const currentScene = new BABYLON.Scene(engine);
    currentScene.clearColor = new BABYLON.Color4(0.97, 0.98, 0.99, 1);
    currentScene.enablePhysics(new BABYLON.Vector3(0, -GRAVITY, 0), new BABYLON.HavokPlugin(false, havok));
    currentScene.getPhysicsEngine().setTimeStep(TIME_STEP);
    currentScene.getPhysicsEngine().setSubTimeStep(TIME_STEP * 1000);
    // The camera stands in front of the table, with the robot behind it.
    const camera = new BABYLON.ArcRotateCamera('camera', 0.55, 1.0,
        1.6, new BABYLON.Vector3(0.38, 0.58, 0), currentScene);
    camera.attachControl(canvas, true);
    camera.lowerRadiusLimit = 0.8;
    camera.upperRadiusLimit = 8;
    camera.upperBetaLimit = Math.PI / 2.02;
    camera.wheelDeltaPercentage = 0.01;
    camera.minZ = 0.02;
    const hemi = new BABYLON.HemisphericLight('hemi', new BABYLON.Vector3(0, 1, 0), currentScene);
    hemi.intensity = 0.8;
    hemi.groundColor = new BABYLON.Color3(0.4, 0.4, 0.4);
    const sun = new BABYLON.DirectionalLight('sun', new BABYLON.Vector3(-0.5, -1, -0.4), currentScene);
    sun.position.set(2, 4, 1.6);
    sun.intensity = 0.8;
    shadow = new BABYLON.ShadowGenerator(2048, sun);
    shadow.useBlurExponentialShadowMap = true;
    shadow.blurKernel = 16;
    const ground = BABYLON.MeshBuilder.CreateBox('floor', { width: 6, height: 0.10, depth: 6 }, currentScene);
    ground.position.y = -0.05;
    ground.material = material('floor-material', '#636b76', currentScene);
    ground.receiveShadows = true;
    const groundAggregate = hullAggregate(ground, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: 0.8, restitution: 0 }, currentScene);
    groundAggregate.shape.filterMembershipMask = GROUP.world;
    groundAggregate.shape.filterCollideMask = GROUP.part;
    const lines = [];
    for (let i = -6; i <= 6; i++) {
        lines.push([new BABYLON.Vector3(i / 2, 0.002, -3), new BABYLON.Vector3(i / 2, 0.002, 3)]);
        lines.push([new BABYLON.Vector3(-3, 0.002, i / 2), new BABYLON.Vector3(3, 0.002, i / 2)]);
    }
    const grid = BABYLON.MeshBuilder.CreateLineSystem('grid-half-metre', { lines: lines }, currentScene);
    grid.color = BABYLON.Color3.FromHexString('#a3b1c2');
    grid.isPickable = false;

    trajectory = null;
    lastToolPoint = null;
    toolSpeed = 0;
    carryAnchor = null;
    marks = { begin: 0, planned: 0, cycle: null };
    vacuum = { on: false, pressure: VACUUM.pressure, level: 0, force: 0, part: null, lastPart: null, gap: 0 };
    robot = createRobot(currentScene);
    cell = createCell(currentScene);
    cell.aggregates.push(groundAggregate);
    physicsViewer = new BABYLON.Debug.PhysicsViewer(currentScene);
    commandTrail = createTrail('command-trail', 0.003, 420, '#d32955', currentScene);
    physicalTrail = createTrail('physical-trail', 0.004, 420, '#2563eb', currentScene);
    parts = [];
    task = new ScaraTask({ move: startMove, vacuum: setVacuum, mark: mark, failed: programFailed });
    stats = freshStats();
    currentScene.onBeforePhysicsObservable.add(function () { control(TIME_STEP); });
    currentScene.onAfterPhysicsObservable.add(function () { physicsTicks++; });
    currentScene.onAfterRenderObservable.add(updateReadouts);
    return currentScene;
}

// Position of a joint as the bodies have it: an angle in degrees, or the
// stroke in m.
function measureJoint(joint) {
    if (joint.prismatic) {
        const offset = worldPoint(joint.child, joint.pivotB).subtract(worldPoint(joint.parent, joint.pivotA));
        return offset.dot(rotate(joint.axis, joint.parent.rotationQuaternion));
    }
    const relative = joint.parent.rotationQuaternion.conjugate().multiply(joint.child.rotationQuaternion);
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
    return {
        point: worldPoint(robot.tool, new BABYLON.Vector3(0, TOOL.plate.thickness / 2 - TOOL.length, 0)),
        down: rotate(new BABYLON.Vector3(0, -1, 0), rotation),
        yaw: yawOf(rotation)
    };
}

// The tool point that the joint commands ask for.
function commandToolPoint() {
    const pose = ScaraKinematics.forward(commandJoints());
    return new BABYLON.Vector3(pose.x, pose.height, pose.z);
}

function toolError() {
    return BABYLON.Vector3.Distance(commandToolPoint(), physicalTool().point);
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
            joint.command = BABYLON.Scalar.Clamp(joints[index], joint.spec.min, joint.spec.max);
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
    let normal = rotate(BABYLON.Axis.Y, part.mesh.rotationQuaternion);
    if (BABYLON.Vector3.Dot(normal, tool.down) > 0) {
        normal = normal.scale(-1);
    }
    const offset = tool.point.subtract(part.mesh.position);
    const gap = BABYLON.Vector3.Dot(offset, normal) - PART.thickness / 2;
    const local = rotate(offset, part.mesh.rotationQuaternion.conjugate());
    const reach = TOOL.cup.radius - SEAL.rim;
    return {
        gap: gap,
        tilt: Math.acos(BABYLON.Scalar.Clamp(-BABYLON.Vector3.Dot(normal, tool.down), -1, 1)) / DEG,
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
        const pull = tool.down.scale(-vacuum.force);
        vacuum.part.body.applyForce(pull, metrics.point);
        robot.toolBody.applyForce(pull.scale(-1), tool.point);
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
    return localPoint(robot.tool, part.mesh.position);
}

// How far a part lies from a place (m), and how far it is turned (deg). A
// part looks the same after half a turn.
function placementError(part, place) {
    const turned = ScaraKinematics.wrap(2 * (yawOf(part.mesh.rotationQuaternion) - place.yaw)) / 2;
    return { distance: Math.hypot(part.mesh.position.x - place.x, part.mesh.position.z - place.z), angle: Math.abs(turned) };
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
            joint.command = BABYLON.Scalar.Clamp(measured[index], joint.spec.min, joint.spec.max);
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
        released: !vacuum.part && (!last || last.body.getLinearVelocity().length() < REST.speed &&
            last.body.getAngularVelocity().length() < REST.turn)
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
    const stage =ScaraPrograms.stages.find(function (entry) { return entry.key === programName; });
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
    toolSpeed = lastToolPoint ? BABYLON.Vector3.Distance(tool.point, lastToolPoint) / dt : 0;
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
        const velocity = BABYLON.Scalar.Clamp(
            joint.commandRate + JOINT_GAIN * (joint.command - measured[index]), -limit, limit);
        joint.constraint.setAxisMotorTarget(joint.motorAxis, velocity * joint.scale);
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
    text('tool-error', (BABYLON.Vector3.Distance(command, tool.point) * 1000).toFixed(1) + ' mm, ' +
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
    scene.physicsEnabled = !paused;
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

// Advances the simulation by one physics tick while paused.
function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    control(TIME_STEP);
    const physics = scene.getPhysicsEngine();
    physics.getPhysicsPlugin().executeStep(TIME_STEP, physics.getBodies());
    physicsTicks++;
    updateReadouts();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    const bodies = robot.bodies.concat(cell.aggregates.map(function (aggregate) { return aggregate.body; }),
        parts.map(function (part) { return part.body; }));
    for (const body of bodies) {
        if (visible) {
            physicsViewer.showBody(body);
        } else {
            physicsViewer.hideBody(body);
        }
    }
}

function setTrails(visible) {
    commandTrail.setEnabled(visible);
    physicalTrail.setEnabled(visible);
}

function setReachLines(visible) {
    reachLines.forEach(function (line) { line.setEnabled(visible); });
}

function resetSimulation() {
    disposeParts();
    commandTrail.dispose();
    physicalTrail.dispose();
    physicsViewer.dispose();
    robot.constraints.forEach(function (constraint) { constraint.dispose(); });
    robot.aggregates.forEach(function (aggregate) { aggregate.dispose(); });
    robot.toolBody.dispose();
    robot.shapes.forEach(function (shape) { shape.dispose(); });
    cell.aggregates.forEach(function (aggregate) { aggregate.dispose(); });
    scene.dispose();
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    programName = '';
    message = '';
    scene = createScene();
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

async function init() {
    engine = await createEngine();
    engine.renderEvenInBackground = false;
    havok = await HavokPhysics({ locateFile: RoboticsCdn.havokFile });
    scene = createScene();
    setupControls();
    document.getElementById('controls').disabled = false;
    engine.runRenderLoop(function () { scene.render(); });
    new ResizeObserver(function () { engine.resize(); }).observe(canvas);
    window.addEventListener('resize', function () { engine.resize(); });
}

init().catch(reportError);
