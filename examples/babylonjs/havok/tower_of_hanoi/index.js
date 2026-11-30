const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const GRAVITY = 9.81;
// The arm of the Pick and Place sample, with the same joint limits.
const JOINT_SPECS = [
    { name: 'J1', label: 'Base yaw', min: -150, max: 150, torque: 160, speed: 45, color: '#387ace', axis: 'y' },
    { name: 'J2', label: 'Shoulder pitch', min: -80, max: 80, torque: 320, speed: 40, color: '#e89538', axis: 'z' },
    { name: 'J3', label: 'Elbow pitch', min: -135, max: 135, torque: 300, speed: 45, color: '#20a69a', axis: 'z' },
    { name: 'J4', label: 'Wrist yaw', min: -170, max: 170, torque: 60, speed: 60, color: '#7356c5', axis: 'y' },
    { name: 'J5', label: 'Wrist pitch', min: -120, max: 120, torque: 80, speed: 60, color: '#d14f7f', axis: 'z' },
    { name: 'J6', label: 'Wrist roll', min: -170, max: 170, torque: 30, speed: 75, color: '#c77f16', axis: 'y' }
];
// Joint servo: velocity command = command rate + gain * angle error, executed
// by the torque-limited Havok velocity motor.
const JOINT_GAIN = 6;
const JOINT_MAX_SPEED = 2.5;
// Straight tool moves follow a quintic time law inside these limits (m/s,
// m/s^2). The slow speed is for the last centimetres onto a stack.
const TRAVEL_SPEED = 0.85;
const VERTICAL_SPEED = 0.6;
const PLACE_SPEED = 0.10;
const LINEAR_ACCELERATION = 2.0;
const MOVE_MIN_SECONDS = 0.25;
// IK settings for following a straight line from the previous command.
const TRACKING_IK = {
    maxIterations: 12,
    damping: 0.05,
    maxStepDegrees: 5,
    positionTolerance: 0.00002,
    orientationTolerance: 0.002 * DEG,
    multiStart: false
};
// Tool error (m) and speed (m/s) that count as having arrived.
const READY_POSITION = 0.015;
const READY_SPEED = 0.03;

// The puzzle stands on a table in front of the robot. The pegs are in a row
// along X, named A, B and C; the tower starts on A and goes to C.
const TABLE = { z: -1.30, width: 2.05, depth: 0.72, height: 0.50 };
const PEG = { radius: 0.03, height: 0.36 };
const PEG_X = [-0.64, 0, 0.64];
const PEG_NAMES = ['A', 'B', 'C'];
const TARGET_PEG = 2;
// A disk is a ring. Its collision shape is a ring of boxes, which leaves the
// hole open for the peg. Each box is a convex hull of its eight corners; see
// hullAggregate. The smallest disk has the outer radius `smallest`, and every
// larger one adds `step`.
const DISK = { thickness: 0.06, hole: 0.065, smallest: 0.12, step: 0.035, density: 84, segments: 24, friction: 0.8 };
const DISK_COLORS = ['#d64b4b', '#e89538', '#d8b52a', '#20a69a', '#387ace'];
const MIN_DISKS = 3;
const MAX_DISKS = 5;

// The gripper points straight down. Its fingers slide toward each other along
// Z, across the row of pegs, so an open gripper never reaches a neighbouring
// tower. The gap is the distance between the two finger pads.
const FINGER = { width: 0.06, length: 0.30, depth: 0.16, mass: 0.15, friction: 1.0 };
const GRIPPER_MIN_GAP = 0.18;
const GRIPPER_MAX_GAP = 0.60;
// Fastest change of the gap, speed of one finger, and how quickly the gap
// command follows a new target (critically damped, rad/s).
const GRIPPER_GAP_SPEED = 0.5;
const GRIPPER_FINGER_SPEED = 0.25;
const GRIPPER_RESPONSE = 12;
const FINGER_GAIN = 10;
// Virtual spring-damper that keeps a squeezed disk centred between the
// fingers, like the synchronising mechanism of a real parallel gripper.
const CENTER_STIFFNESS = 3000;
const CENTER_DAMPING = 40;
const CONTACT_HOLD_TICKS = 4;
// Force of one finger (N) while it holds a disk, and while it opens.
const GRIP_FORCE = 35;
const OPEN_FORCE = 15;
// The gripper opens this much wider than the disk before it comes down.
const APPROACH_MARGIN = 0.06;
// From the tool point down to the fingertips, and the height of the
// fingertips above the bottom of the disk that they grip. The fingers then
// stay clear of the disk underneath.
const FINGER_TIP = 0.10 + FINGER.length;
const TIP_CLEARANCE = 0.015;
// Height of the tool point above the centre of the gripped disk.
const GRASP_OFFSET = FINGER_TIP - (DISK.thickness / 2 - TIP_CLEARANCE);
// A carried disk passes this far above the peg tops.
const TRAVEL_CLEARANCE = 0.05;
const TRAVEL_HEIGHT = TABLE.height + PEG.height + TRAVEL_CLEARANCE + DISK.thickness / 2 + GRASP_OFFSET;
// The disk is lowered fast to this height above its place, slowly from there,
// and released just above the stack.
const PRE_PLACE_HEIGHT = 0.05;
const RELEASE_CLEARANCE = 0.004;
// A placed disk counts as resting on its peg inside these limits (m, m/s).
const SETTLE = { axis: 0.03, height: 0.012, speed: 0.03 };
// Collision groups.
const GROUP = { world: 1, table: 2, disk: 4, finger: 8, arm: 16 };
const SCENARIOS = [
    { key: 'normal', name: 'Normal', gripForce: GRIP_FORCE },
    // 1.5 N on each side carry 2 x 0.8 x 1.5 N = 2.4 N: the smallest disk
    // (1.6 N), and no larger one.
    { key: 'weak-grip', name: 'Weak grip (1.5 N)', gripForce: 1.5 }
];
const DEFAULTS = { disks: 3, scenario: 'normal' };
// Auto Demo shows the solved tower, or a failure, for this long.
const DEMO_HOLD_SECONDS = 3;

let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let shadow;
let physicsViewer;
let robot;
let table;
let disks;
let diskCount = DEFAULTS.disks;
let scenario = DEFAULTS.scenario;
// The towers as the robot knows them (see hanoi_solver.js).
let towers;
let task;
// The move in progress: pegs, disk and tool heights.
let move = null;
// True while the solver chooses the next move by itself.
let solving = false;
let stats;
let physicsTicks = 0;
let autoDemo = false;
let paused = false;
let shapesVisible = true;
let demoWait = 0;
let message = '';
let motion = null;
let trackingLost = false;
let targetPose;
let lastToolPosition = null;
let toolSpeed = 0;
let gripperGap = GRIPPER_MAX_GAP;
let gripperCommand = GRIPPER_MAX_GAP;
let gripperRate = 0;
let gripperCenter = 0;
let gripForce = OPEN_FORCE;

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

function axisVector(axis) {
    return { x: BABYLON.Axis.X, y: BABYLON.Axis.Y, z: BABYLON.Axis.Z }[axis].clone();
}

// Joint angles (deg) that hold the tool point at (x, height, z) with the
// gripper pointing straight down and its fingers sliding along Z. Closed
// form: the base yaw turns the arm to the point, shoulder and elbow form a
// planar pair, the wrist pitch cancels their sum, and the wrist roll takes
// the base yaw back out of the gripper.
function toolJoints(x, z, height) {
    const links = RobotKinematics.linkOffsets;
    const upper = links[1].y;
    const forearm = links[2].y + links[3].y;
    const radius = Math.hypot(x, z);
    const rise = height + links[4].y + links[5].y - (RobotKinematics.base.y + links[0].y);
    const cosine = (radius * radius + rise * rise - upper * upper - forearm * forearm) / (2 * upper * forearm);
    if (Math.abs(cosine) > 1) {
        throw new Error('The tool cannot reach (' + x.toFixed(2) + ', ' + height.toFixed(2) + ', ' + z.toFixed(2) + ').');
    }
    const elbow = Math.acos(cosine);
    const shoulder = Math.atan2(radius, rise) - Math.atan2(forearm * Math.sin(elbow), upper + forearm * Math.cos(elbow));
    const yaw = Math.atan2(z, -x) / DEG;
    return [yaw, shoulder / DEG, elbow / DEG, 0, 180 - (shoulder + elbow) / DEG, yaw + 90];
}

// Tool pose with the tool point at (x, height, z).
function toolPose(x, z, height) {
    const pose = RobotKinematics.forward(toolJoints(x, z, height));
    return { position: pose.position.clone(), rotation: pose.rotation.clone() };
}

function diskRadius(size) {
    return DISK.smallest + DISK.step * size;
}

// Height of the centre of a disk that lies on `level` other disks.
function diskHeight(level) {
    return TABLE.height + DISK.thickness / 2 + level * DISK.thickness;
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

function createRobot(currentScene) {
    const plugin = currentScene.getPhysicsEngine().getPhysicsPlugin();
    const aggregates = [];
    const constraints = [];
    const identity = BABYLON.Quaternion.Identity();
    const startAngles = toolJoints(PEG_X[1], TABLE.z, TRAVEL_HEIGHT);
    const start = RobotKinematics.forward(startAngles);
    const rotations = start.frames.map(function (frame) { return frame.rotation.clone(); });
    const pivots = start.frames.map(function (frame) { return frame.position.clone(); });
    const toolEnd = pivots[5].add(rotate(new BABYLON.Vector3(0, 0.22, 0), rotations[5]));

    function link(name, dimensions, position, rotation, mass, color, shapeType, membership, collide) {
        const mesh = shapeType === BABYLON.PhysicsShapeType.CYLINDER
            ? BABYLON.MeshBuilder.CreateCylinder(name, dimensions, currentScene)
            : BABYLON.MeshBuilder.CreateBox(name, dimensions, currentScene);
        mesh.position.copyFrom(position);
        mesh.rotationQuaternion = rotation.clone();
        mesh.material = material(name + '-material', color, currentScene);
        shadow.addShadowCaster(mesh);
        const aggregate = hullAggregate(mesh, shapeType,
            { mass: mass, friction: 0.6, restitution: 0 }, currentScene);
        aggregate.shape.filterMembershipMask = membership;
        aggregate.shape.filterCollideMask = collide;
        if (mass > 0) {
            aggregate.body.setLinearDamping(0.06);
            aggregate.body.setAngularDamping(0.18);
            plugin.setActivationControl(aggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
        }
        aggregates.push(aggregate);
        return mesh;
    }

    function armLink(name, dimensions, start, length, rotation, mass, color, shapeType) {
        return link(name, dimensions, start.add(rotate(new BABYLON.Vector3(0, length / 2, 0), rotation)),
            rotation, mass, color, shapeType, GROUP.arm, GROUP.world | GROUP.table | GROUP.disk);
    }

    const base = link('base', { width: 0.85, height: 0.30, depth: 0.85 },
        new BABYLON.Vector3(0, 0.15, 0), identity, 0, '#48576b', BABYLON.PhysicsShapeType.BOX,
        GROUP.arm, GROUP.disk);
    const turntable = link('rotating-base', { diameter: 0.56, height: 0.24, tessellation: 48 },
        new BABYLON.Vector3(0, 0.42, 0), rotations[0], 3, JOINT_SPECS[0].color, BABYLON.PhysicsShapeType.CYLINDER,
        GROUP.arm, GROUP.disk);
    const upper = armLink('upper-arm', { width: 0.20, height: 1.20, depth: 0.24 },
        pivots[1], 1.20, rotations[1], 2.2, JOINT_SPECS[1].color, BABYLON.PhysicsShapeType.BOX);
    const fore = armLink('forearm', { width: 0.16, height: 1.00, depth: 0.20 },
        pivots[2], 1.00, rotations[2], 1.6, JOINT_SPECS[2].color, BABYLON.PhysicsShapeType.BOX);
    const wristYaw = armLink('wrist-yaw-link', { diameter: 0.24, height: 0.28, tessellation: 32 },
        pivots[3], 0.28, rotations[3], 0.9, JOINT_SPECS[3].color, BABYLON.PhysicsShapeType.CYLINDER);
    const wristPitch = armLink('wrist-pitch-link', { width: 0.22, height: 0.24, depth: 0.22 },
        pivots[4], 0.24, rotations[4], 0.7, JOINT_SPECS[4].color, BABYLON.PhysicsShapeType.BOX);
    const wristRoll = armLink('wrist-roll-link', { diameter: 0.22, height: 0.22, tessellation: 32 },
        pivots[5], 0.22, rotations[5], 0.5, JOINT_SPECS[5].color, BABYLON.PhysicsShapeType.CYLINDER);
    const tool = armLink('tool-flange', { width: 0.30, height: 0.16, depth: 0.25 },
        toolEnd, 0.16, rotations[5], 0.3, '#65758c', BABYLON.PhysicsShapeType.BOX);
    // The palm carries the fingers. It has no collisions of its own.
    const palmCenter = toolEnd.add(rotate(new BABYLON.Vector3(0, 0.10, 0), rotations[5]));
    const palm = link('gripper-palm', { width: GRIPPER_MAX_GAP + 2 * FINGER.width + 0.04, height: 0.10, depth: 0.20 },
        palmCenter, rotations[5], 0.3, '#f0b429', BABYLON.PhysicsShapeType.BOX, GROUP.finger, 0);
    const fingerOffset = (gripperCommand + FINGER.width) / 2;
    // The fingers start 0.10 m below the tool point, at the end of the flange.
    const fingerDrop = 0.06 + 0.10 + FINGER.length / 2;
    const fingerMeshes = [-1, 1].map(function (side) {
        return link(side < 0 ? 'finger-near' : 'finger-far',
            { width: FINGER.width, height: FINGER.length, depth: FINGER.depth },
            palmCenter.add(rotate(new BABYLON.Vector3(side * fingerOffset, fingerDrop, 0), rotations[5])),
            rotations[5], FINGER.mass, side < 0 ? '#f2c94c' : '#41b6c4', BABYLON.PhysicsShapeType.BOX,
            GROUP.finger, GROUP.table | GROUP.disk);
    });

    const A = BABYLON.PhysicsConstraintAxis;
    function joint(index, parent, child) {
        const spec = JOINT_SPECS[index];
        const axis = axisVector(spec.axis);
        const perpendicular = spec.axis === 'y' ? BABYLON.Axis.X : BABYLON.Axis.Y;
        const constraint = new BABYLON.Physics6DoFConstraint({
            pivotA: localPoint(parent, pivots[index]),
            pivotB: localPoint(child, pivots[index]),
            axisA: axis, axisB: axis,
            perpAxisA: perpendicular, perpAxisB: perpendicular,
            collision: false
        }, [
            { axis: A.LINEAR_X, minLimit: 0, maxLimit: 0 },
            { axis: A.LINEAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.LINEAR_Z, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_X, minLimit: spec.min * DEG, maxLimit: spec.max * DEG },
            { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
        ], currentScene);
        parent.physicsBody.addConstraint(child.physicsBody, constraint);
        constraint.setAxisMotorType(A.ANGULAR_X, BABYLON.PhysicsConstraintMotorType.VELOCITY);
        constraint.setAxisMotorMaxForce(A.ANGULAR_X, spec.torque);
        constraint.setAxisMotorTarget(A.ANGULAR_X, 0);
        constraints.push(constraint);
        return { spec: spec, constraint: constraint, parent: parent, child: child, axis: axis,
            motorAxis: A.ANGULAR_X, command: startAngles[index], commandRate: 0 };
    }

    const joints = [
        joint(0, base, turntable),
        joint(1, turntable, upper),
        joint(2, upper, fore),
        joint(3, fore, wristYaw),
        joint(4, wristYaw, wristPitch),
        joint(5, wristPitch, wristRoll)
    ];
    for (const pair of [[wristRoll, tool, toolEnd], [tool, palm, palmCenter]]) {
        const fixed = new BABYLON.LockConstraint(localPoint(pair[0], pair[2]), localPoint(pair[1], pair[2]),
            BABYLON.Axis.X, BABYLON.Axis.X, currentScene);
        pair[0].physicsBody.addConstraint(pair[1].physicsBody, fixed);
        fixed.isCollisionsEnabled = false;
        constraints.push(fixed);
    }

    // A finger slides along the X axis of the palm, inside the range of the gap.
    const fingers = fingerMeshes.map(function (mesh, index) {
        const side = index === 0 ? -1 : 1;
        const center = mesh.position.clone();
        const reach = [GRIPPER_MIN_GAP, GRIPPER_MAX_GAP].map(function (gap) {
            return side * ((gap + FINGER.width) / 2 - fingerOffset);
        });
        const constraint = new BABYLON.Physics6DoFConstraint({
            pivotA: localPoint(palm, center),
            pivotB: localPoint(mesh, center),
            axisA: BABYLON.Axis.X, axisB: BABYLON.Axis.X,
            perpAxisA: BABYLON.Axis.Y, perpAxisB: BABYLON.Axis.Y,
            collision: false
        }, [
            { axis: A.LINEAR_X, minLimit: Math.min(reach[0], reach[1]), maxLimit: Math.max(reach[0], reach[1]) },
            { axis: A.LINEAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.LINEAR_Z, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_X, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
        ], currentScene);
        palm.physicsBody.addConstraint(mesh.physicsBody, constraint);
        constraint.setAxisMotorType(A.LINEAR_X, BABYLON.PhysicsConstraintMotorType.VELOCITY);
        constraint.setAxisMotorMaxForce(A.LINEAR_X, gripForce);
        constraint.setAxisMotorTarget(A.LINEAR_X, 0);
        constraints.push(constraint);
        const finger = { side: side, mesh: mesh, constraint: constraint, contact: false, lastContactTick: -100000 };
        mesh.physicsBody.shape.material = { friction: FINGER.friction, staticFriction: FINGER.friction, restitution: 0 };
        // Contact events with the disk of the current move refresh a tick
        // stamp. The contact flag follows from it once per physics step,
        // with a short hold so that solver noise cannot make it chatter.
        mesh.physicsBody.setCollisionCallbackEnabled(true);
        mesh.physicsBody.getCollisionObservable().add(function (event) {
            if (move && event.collidedAgainst === move.disk.body) {
                finger.lastContactTick = physicsTicks;
            }
        });
        return finger;
    });
    return { joints: joints, aggregates: aggregates, constraints: constraints, tool: tool, palm: palm, fingers: fingers };
}

// The table with its three pegs, and the letters of the pegs on its front.
function createTable(currentScene) {
    const aggregates = [];
    const top = BABYLON.MeshBuilder.CreateBox('table',
        { width: TABLE.width, height: TABLE.height, depth: TABLE.depth }, currentScene);
    top.position.set(0, TABLE.height / 2, TABLE.z);
    top.material = material('table-material', '#b9c4d2', currentScene);
    top.receiveShadows = true;
    const tableAggregate = hullAggregate(top, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: 0.8, restitution: 0 }, currentScene);
    tableAggregate.shape.filterMembershipMask = GROUP.table;
    tableAggregate.shape.filterCollideMask = GROUP.disk | GROUP.finger | GROUP.arm;
    aggregates.push(tableAggregate);
    const pegMaterial = material('peg-material', '#5b6b80', currentScene);
    PEG_X.forEach(function (x, index) {
        // A capsule: the round top lets a disk that is a little off slide on.
        const peg = BABYLON.MeshBuilder.CreateCapsule('peg-' + PEG_NAMES[index],
            { radius: PEG.radius, height: PEG.height + PEG.radius, tessellation: 24 }, currentScene);
        peg.position.set(x, TABLE.height + (PEG.height - PEG.radius) / 2, TABLE.z);
        peg.material = pegMaterial;
        shadow.addShadowCaster(peg);
        const aggregate = new BABYLON.PhysicsAggregate(peg, BABYLON.PhysicsShapeType.CAPSULE,
            { mass: 0, friction: 0.3, restitution: 0 }, currentScene);
        aggregate.shape.filterMembershipMask = GROUP.table;
        aggregate.shape.filterCollideMask = GROUP.disk | GROUP.finger | GROUP.arm;
        aggregates.push(aggregate);
        const texture = new BABYLON.DynamicTexture('label-texture-' + PEG_NAMES[index],
            { width: 128, height: 128 }, currentScene, true);
        texture.hasAlpha = true;
        texture.drawText(PEG_NAMES[index], null, 98, 'bold 96px system-ui, sans-serif', '#233247', 'transparent', true);
        const label = BABYLON.MeshBuilder.CreatePlane('label-' + PEG_NAMES[index], { size: 0.22 }, currentScene);
        label.position.set(x, TABLE.height - 0.16, TABLE.z - TABLE.depth / 2 - 0.002);
        const look = new BABYLON.StandardMaterial('label-material-' + PEG_NAMES[index], currentScene);
        look.diffuseTexture = texture;
        look.emissiveColor.set(1, 1, 1);
        look.disableLighting = true;
        look.useAlphaFromDiffuseTexture = true;
        label.material = look;
        label.isPickable = false;
    });
    return { aggregates: aggregates };
}

// A convex hull of the points (x, y, z, x, ...) given in the frame of the body.
// It stands for a box shape; see hullAggregate.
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

// One disk: a ring mesh, a ring of boxes as its collision shape, and the mass
// properties of a solid ring.
function createDisk(size, level, currentScene) {
    const outer = diskRadius(size);
    const half = DISK.thickness / 2;
    const bevel = 0.008;
    const mesh = BABYLON.MeshBuilder.CreateLathe('disk-' + size, {
        shape: [
            new BABYLON.Vector3(DISK.hole, -half + bevel, 0), new BABYLON.Vector3(DISK.hole + bevel, -half, 0),
            new BABYLON.Vector3(outer - bevel, -half, 0), new BABYLON.Vector3(outer, -half + bevel, 0),
            new BABYLON.Vector3(outer, half - bevel, 0), new BABYLON.Vector3(outer - bevel, half, 0),
            new BABYLON.Vector3(DISK.hole + bevel, half, 0), new BABYLON.Vector3(DISK.hole, half - bevel, 0),
            new BABYLON.Vector3(DISK.hole, -half + bevel, 0)],
        tessellation: 48,
        sideOrientation: BABYLON.Mesh.DOUBLESIDE
    }, currentScene);
    mesh.position.set(PEG_X[0], diskHeight(level), TABLE.z);
    mesh.rotationQuaternion = BABYLON.Quaternion.Identity();
    mesh.material = material('disk-material-' + size, DISK_COLORS[size], currentScene);
    shadow.addShadowCaster(mesh);
    const body = new BABYLON.PhysicsBody(mesh, BABYLON.PhysicsMotionType.DYNAMIC, false, currentScene);
    const container = new BABYLON.PhysicsShapeContainer(currentScene);
    const shapes = [container];
    // The corners of the boxes lie on the outer circle, and their inner
    // faces touch the circle of the hole.
    const angle = Math.PI / DISK.segments;
    const reach = outer * Math.cos(angle);
    const side = outer * Math.sin(angle);
    for (let k = 0; k < DISK.segments; k++) {
        const turn = BABYLON.Quaternion.RotationAxis(BABYLON.Axis.Y, 2 * angle * k);
        const corners = [];
        for (const x of [DISK.hole, reach]) {
            for (const y of [-half, half]) {
                for (const z of [-side, side]) {
                    const corner = rotate(new BABYLON.Vector3(x, y, z), turn);
                    corners.push(corner.x, corner.y, corner.z);
                }
            }
        }
        const box = hullShape(corners, currentScene);
        box.material = { friction: DISK.friction, staticFriction: DISK.friction, restitution: 0 };
        box.filterMembershipMask = GROUP.disk;
        box.filterCollideMask = GROUP.world | GROUP.table | GROUP.disk | GROUP.finger | GROUP.arm;
        container.addChild(box);
        shapes.push(box);
    }
    container.filterMembershipMask = GROUP.disk;
    container.filterCollideMask = GROUP.world | GROUP.table | GROUP.disk | GROUP.finger | GROUP.arm;
    body.shape = container;
    const square = outer * outer + DISK.hole * DISK.hole;
    const mass = DISK.density * Math.PI * (outer * outer - DISK.hole * DISK.hole) * DISK.thickness;
    // Havok takes the moments of inertia for a mass of 1.
    body.setMassProperties({
        mass: mass,
        centerOfMass: BABYLON.Vector3.Zero(),
        inertia: new BABYLON.Vector3(
            (3 * square + DISK.thickness * DISK.thickness) / 12, square / 2,
            (3 * square + DISK.thickness * DISK.thickness) / 12),
        inertiaOrientation: BABYLON.Quaternion.Identity()
    });
    body.setLinearDamping(0.05);
    body.setAngularDamping(0.3);
    currentScene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(
        body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
    return { size: size, radius: outer, mass: mass, mesh: mesh, body: body, shapes: shapes };
}

function disposeDisks() {
    for (const disk of disks || []) {
        physicsViewer.hideBody(disk.body);
        disk.body.dispose();
        disk.shapes.forEach(function (shape) { shape.dispose(); });
        disk.mesh.material.dispose();
        disk.mesh.dispose();
    }
    disks = [];
}

// Builds the tower of `count` disks on peg A and forgets the game so far.
function resetPuzzle(count) {
    disposeDisks();
    diskCount = count;
    towers = Hanoi.start(count, 0);
    for (let size = count - 1; size >= 0; size--) {
        disks[size] = createDisk(size, count - 1 - size, scene);
        if (shapesVisible) {
            physicsViewer.showBody(disks[size].body);
        }
    }
    move = null;
    task = new HanoiTask({ enter: enterPhase });
    stats = { moves: 0, failures: stats ? stats.failures : 0, solved: stats ? stats.solved : 0,
        placementErrors: [], largestSlip: 0, largestToolError: 0 };
    message = '';
    gripperGap = GRIPPER_MAX_GAP;
    gripForce = OPEN_FORCE;
}

function createScene() {
    const currentScene = new BABYLON.Scene(engine);
    currentScene.clearColor = new BABYLON.Color4(0.97, 0.98, 0.99, 1);
    currentScene.enablePhysics(new BABYLON.Vector3(0, -GRAVITY, 0), new BABYLON.HavokPlugin(false, havok));
    currentScene.getPhysicsEngine().setTimeStep(TIME_STEP);
    currentScene.getPhysicsEngine().setSubTimeStep(TIME_STEP * 1000);
    // The camera stands in front of the table, with the robot behind it.
    const camera = new BABYLON.ArcRotateCamera('camera', -Math.PI / 2 - 0.85, 1.18,
        5.0, new BABYLON.Vector3(0, 1.0, -0.85), currentScene);
    camera.attachControl(canvas, true);
    camera.lowerRadiusLimit = 2.5;
    camera.upperRadiusLimit = 14;
    camera.upperBetaLimit = Math.PI / 2.02;
    camera.wheelDeltaPercentage = 0.01;
    camera.minZ = 0.05;
    const hemi = new BABYLON.HemisphericLight('hemi', new BABYLON.Vector3(0, 1, 0), currentScene);
    hemi.intensity = 0.8;
    hemi.groundColor = new BABYLON.Color3(0.4, 0.4, 0.4);
    const sun = new BABYLON.DirectionalLight('sun', new BABYLON.Vector3(0.5, -1, 0.6), currentScene);
    sun.position.set(-3, 6, -5);
    sun.intensity = 0.8;
    shadow = new BABYLON.ShadowGenerator(1024, sun);
    shadow.useBlurExponentialShadowMap = true;
    shadow.blurKernel = 16;
    const ground = BABYLON.MeshBuilder.CreateBox('floor', { width: 12, height: 0.10, depth: 12 }, currentScene);
    ground.position.y = -0.05;
    ground.material = material('floor-material', '#e2e8f0', currentScene);
    ground.receiveShadows = true;
    const groundAggregate = hullAggregate(ground, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: 0.8, restitution: 0 }, currentScene);
    groundAggregate.shape.filterMembershipMask = GROUP.world;
    groundAggregate.shape.filterCollideMask = GROUP.disk | GROUP.arm;
    const lines = [];
    for (let i = -6; i <= 6; i++) {
        lines.push([new BABYLON.Vector3(i, 0.002, -6), new BABYLON.Vector3(i, 0.002, 6)]);
        lines.push([new BABYLON.Vector3(-6, 0.002, i), new BABYLON.Vector3(6, 0.002, i)]);
    }
    const grid = BABYLON.MeshBuilder.CreateLineSystem('grid-1m', { lines: lines }, currentScene);
    grid.color = BABYLON.Color3.FromHexString('#bac7d8');
    grid.isPickable = false;

    motion = null;
    trackingLost = false;
    lastToolPosition = null;
    toolSpeed = 0;
    gripperGap = GRIPPER_MAX_GAP;
    gripperCommand = GRIPPER_MAX_GAP;
    gripperRate = 0;
    gripperCenter = 0;
    gripForce = OPEN_FORCE;
    robot = createRobot(currentScene);
    table = createTable(currentScene);
    table.aggregates.push(groundAggregate);
    targetPose = toolPose(PEG_X[1], TABLE.z, TRAVEL_HEIGHT);
    physicsViewer = new BABYLON.Debug.PhysicsViewer(currentScene);
    disks = [];
    stats = null;
    currentScene.onBeforePhysicsObservable.add(function () { control(TIME_STEP); });
    currentScene.onAfterPhysicsObservable.add(function () { physicsTicks++; });
    currentScene.onAfterRenderObservable.add(updateReadouts);
    return currentScene;
}

function getJointAngle(joint) {
    const relative = joint.parent.rotationQuaternion.conjugate().multiply(joint.child.rotationQuaternion);
    const projection = relative.x * joint.axis.x + relative.y * joint.axis.y + relative.z * joint.axis.z;
    const angle = 2 * Math.atan2(projection, relative.w);
    return Math.atan2(Math.sin(angle), Math.cos(angle)) / DEG;
}

function smootherstep(value) {
    const x = BABYLON.Scalar.Clamp(value, 0, 1);
    return x * x * x * (x * (6 * x - 15) + 10);
}

// Shortest time for a rest-to-rest quintic move within a speed and an
// acceleration limit (peak speed 1.875 d / T, peak acceleration 5.774 d / T^2).
function quinticSeconds(distance, speed, acceleration) {
    return Math.max(1.875 * distance / speed, Math.sqrt(5.774 * distance / acceleration));
}

function commandAngles() {
    return robot.joints.map(function (joint) { return joint.command; });
}

// Starts a straight move of the tool point to the height `height` over the
// point `over` ({ x, z }) of the table. The gripper keeps pointing down.
function moveTool(over, height, speed) {
    const from = RobotKinematics.forward(commandAngles());
    targetPose = toolPose(over.x, over.z, height);
    motion = {
        from: from.position.clone(),
        rotation: targetPose.rotation.clone(),
        to: targetPose.position.clone(),
        duration: Math.max(MOVE_MIN_SECONDS, quinticSeconds(
            BABYLON.Vector3.Distance(from.position, targetPose.position), speed, LINEAR_ACCELERATION)),
        elapsed: 0
    };
}

// Advances the active move by one step: the IK follows the line from the
// last command.
function updateCommand(dt) {
    const previous = commandAngles();
    if (motion) {
        motion.elapsed = Math.min(motion.duration, motion.elapsed + dt);
        const progress = motion.elapsed / motion.duration;
        const result = InverseKinematics.solve(previous, {
            position: BABYLON.Vector3.Lerp(motion.from, motion.to, smootherstep(progress)),
            rotation: motion.rotation
        }, JOINT_SPECS, TRACKING_IK);
        // If the line leaves the workspace the command holds its last pose.
        trackingLost = !result.converged;
        if (result.converged) {
            robot.joints.forEach(function (joint, index) {
                joint.command = BABYLON.Scalar.Clamp(result.angles[index], joint.spec.min, joint.spec.max);
            });
        }
        if (progress >= 1) {
            motion = null;
        }
    }
    robot.joints.forEach(function (joint, index) {
        joint.commandRate = (joint.command - previous[index]) / dt;
    });
}

function physicalToolPosition() {
    return robot.tool.position.add(rotate(new BABYLON.Vector3(0, 0.08, 0), robot.tool.rotationQuaternion));
}

// Finger positions along the X axis of the palm, from the palm centre.
function fingerOffsets() {
    const xAxis = rotate(BABYLON.Axis.X, robot.palm.rotationQuaternion);
    return robot.fingers.map(function (finger) {
        return finger.mesh.position.subtract(robot.palm.position).dot(xAxis);
    });
}

// Distance between the two finger pads.
function getGripperGap() {
    const offsets = fingerOffsets();
    return offsets[1] - offsets[0] - FINGER.width;
}

function updateGripperMotors(dt) {
    const X = BABYLON.PhysicsConstraintAxis.LINEAR_X;
    // The gap command follows its target as a critically damped, rate-limited
    // second-order system, so the fingers start and stop smoothly.
    const acceleration = GRIPPER_RESPONSE * GRIPPER_RESPONSE * (gripperGap - gripperCommand) -
        2 * GRIPPER_RESPONSE * gripperRate;
    gripperRate = BABYLON.Scalar.Clamp(gripperRate + acceleration * dt, -GRIPPER_GAP_SPEED, GRIPPER_GAP_SPEED);
    gripperCommand += gripperRate * dt;
    const offsets = fingerOffsets();
    const center = (offsets[0] + offsets[1]) / 2;
    const centerRate = (center - gripperCenter) / dt;
    gripperCenter = center;
    // While squeezing, both finger motors sit at their force limit and the
    // disk could drift sideways with them. Biasing the two limits adds a net
    // centring force without changing the mean grip force.
    const squeezing = offsets[1] - offsets[0] - FINGER.width > gripperCommand + 0.005;
    const bias = squeezing ? BABYLON.Scalar.Clamp(
        CENTER_STIFFNESS * center + CENTER_DAMPING * centerRate, -0.8 * gripForce, 0.8 * gripForce) : 0;
    robot.fingers.forEach(function (finger, index) {
        const target = finger.side * (gripperCommand + FINGER.width) / 2;
        const velocity = BABYLON.Scalar.Clamp(
            finger.side * gripperRate / 2 + FINGER_GAIN * (target - offsets[index]),
            -GRIPPER_FINGER_SPEED, GRIPPER_FINGER_SPEED);
        finger.constraint.setAxisMotorMaxForce(X, gripForce + finger.side * bias / 2);
        finger.constraint.setAxisMotorTarget(X, velocity);
    });
}

// Where the centre of a gripped disk belongs: straight under the tool point.
function gripPoint() {
    return physicalToolPosition().add(rotate(new BABYLON.Vector3(0, GRASP_OFFSET, 0), robot.tool.rotationQuaternion));
}

// Where a disk is on the table. The robot uses this as a camera would give
// it: to grip a disk where it lies, and to put it down on the axis of a peg.
function diskPosition(disk) {
    return { x: disk.mesh.position.x, z: disk.mesh.position.z };
}

// Horizontal distance of a disk from the axis of a peg.
function axisOffset(disk, peg) {
    return Math.hypot(disk.mesh.position.x - PEG_X[peg], disk.mesh.position.z - TABLE.z);
}

// Distance of the tool point from where the joint commands put it.
function toolError() {
    return BABYLON.Vector3.Distance(RobotKinematics.forward(commandAngles()).position, physicalToolPosition());
}

// Position of a disk in the frame of the palm.
function inPalm(disk) {
    return rotate(disk.mesh.position.subtract(robot.palm.position), robot.palm.rotationQuaternion.conjugate());
}

function taskContext() {
    const context = {
        ready: !motion && toolSpeed < READY_SPEED &&
            BABYLON.Vector3.Distance(targetPose.position, physicalToolPosition()) < READY_POSITION,
        trackingLost: trackingLost,
        leftContact: robot.fingers[0].contact,
        rightContact: robot.fingers[1].contact,
        gripError: 0,
        slip: 0,
        settled: false
    };
    if (move) {
        const disk = move.disk;
        context.gripError = BABYLON.Vector3.Distance(disk.mesh.position, gripPoint());
        context.slip = move.anchor ? BABYLON.Vector3.Distance(inPalm(disk), move.anchor) : 0;
        context.settled = axisOffset(disk, move.to) < SETTLE.axis &&
            Math.abs(disk.mesh.position.y - move.restHeight) < SETTLE.height &&
            disk.body.getLinearVelocity().length() < SETTLE.speed;
    }
    return context;
}

// Starts the motion of a phase of the current move.
function enterPhase(phase) {
    const disk = move.disk;
    if (phase === 'CLEAR') {
        // Straight up from wherever the tool is, before it travels.
        moveTool(move.start, TRAVEL_HEIGHT, VERTICAL_SPEED);
    } else if (phase === 'APPROACH') {
        gripperGap = 2 * disk.radius + APPROACH_MARGIN;
        gripForce = OPEN_FORCE;
        moveTool(move.pick, TRAVEL_HEIGHT, TRAVEL_SPEED);
    } else if (phase === 'DESCEND') {
        moveTool(move.pick, move.pickHeight, VERTICAL_SPEED);
    } else if (phase === 'CLOSE') {
        gripperGap = GRIPPER_MIN_GAP;
        gripForce = SCENARIOS.find(function (entry) { return entry.key === scenario; }).gripForce;
    } else if (phase === 'LIFT') {
        // From here on the disk should keep its place between the fingers.
        move.anchor = inPalm(disk);
        moveTool(move.pick, TRAVEL_HEIGHT, VERTICAL_SPEED);
    } else if (phase === 'TRANSFER') {
        moveTool(move.place, TRAVEL_HEIGHT, TRAVEL_SPEED);
    } else if (phase === 'ALIGN') {
        // The disk hangs a little beside the peg: the fingers do not centre
        // it along the row, and the arm yields. The tool moves by what the
        // disk is off.
        const seen = diskPosition(disk);
        move.place = { x: move.place.x + PEG_X[move.to] - seen.x, z: move.place.z + TABLE.z - seen.z };
        moveTool(move.place, TRAVEL_HEIGHT, PLACE_SPEED);
    } else if (phase === 'LOWER') {
        moveTool(move.place, move.placeHeight + PRE_PLACE_HEIGHT, VERTICAL_SPEED);
    } else if (phase === 'PLACE') {
        moveTool(move.place, move.placeHeight, PLACE_SPEED);
    } else if (phase === 'RELEASE') {
        gripperGap = 2 * disk.radius + APPROACH_MARGIN;
        gripForce = OPEN_FORCE;
    } else if (phase === 'RETREAT') {
        // The disk rests on its peg: the move counts.
        towers = Hanoi.move(towers, move.from, move.to);
        stats.moves++;
        stats.placementErrors.push(axisOffset(disk, move.to));
        stats.largestSlip = Math.max(stats.largestSlip, task.largestSlip);
        moveTool(move.place, TRAVEL_HEIGHT, VERTICAL_SPEED);
    } else if (phase === 'DONE') {
        finishMove();
    } else if (phase === 'FAILED') {
        solving = false;
        stats.failures++;
        message = 'Failed: ' + task.failure + '.';
        gripperGap = GRIPPER_MAX_GAP;
        gripForce = OPEN_FORCE;
        motion = null;
        demoWait = DEMO_HOLD_SECONDS;
    }
}

// Starts the move of the top disk of `from` to `to`. Returns false for a
// move that the puzzle does not allow, or while another move runs.
function beginMove(from, to) {
    if (task.busy || task.phase === 'FAILED' || !Hanoi.legal(towers, from, to)) {
        return false;
    }
    const tool = RobotKinematics.forward(commandAngles()).position;
    const disk = disks[Hanoi.top(towers, from)];
    move = {
        from: from,
        to: to,
        disk: disk,
        anchor: null,
        // Where the tool is now, to rise from there if it is low.
        start: { x: tool.x, z: tool.z },
        // The gripper comes down around the disk where it lies, not where
        // the peg is.
        pick: diskPosition(disk),
        place: { x: PEG_X[to], z: TABLE.z },
        pickHeight: diskHeight(towers[from].length - 1) + GRASP_OFFSET,
        placeHeight: diskHeight(towers[to].length) + GRASP_OFFSET + RELEASE_CLEARANCE,
        restHeight: diskHeight(towers[to].length)
    };
    message = '';
    task.begin(tool.y < TRAVEL_HEIGHT - 0.01);
    return true;
}

// The next move of the shortest solution from the present towers.
function solveNext() {
    const plan = Hanoi.solve(towers, TARGET_PEG);
    return plan.length > 0 && beginMove(plan[0][0], plan[0][1]);
}

function finishMove() {
    if (Hanoi.solved(towers, TARGET_PEG)) {
        solving = false;
        stats.solved++;
        message = 'Solved in ' + stats.moves + ' moves (minimum ' + Hanoi.minimumMoves(diskCount) + ').';
        demoWait = DEMO_HOLD_SECONDS;
    } else if (solving) {
        solveNext();
    }
}

function control(dt) {
    for (const finger of robot.fingers) {
        finger.contact = physicsTicks - finger.lastContactTick <= CONTACT_HOLD_TICKS;
    }
    const toolPosition = physicalToolPosition();
    toolSpeed = lastToolPosition ? BABYLON.Vector3.Distance(toolPosition, lastToolPosition) / dt : 0;
    lastToolPosition = toolPosition;
    if (task.busy) {
        stats.largestToolError = Math.max(stats.largestToolError, toolError());
        task.update(dt, taskContext());
    } else if (autoDemo) {
        // Auto Demo solves the puzzle, shows the result and starts again.
        demoWait -= dt;
        if (demoWait <= 0) {
            if (stats.moves > 0 || task.phase === 'FAILED') {
                resetPuzzle(DEFAULTS.disks);
            }
            solving = true;
            solveNext();
        }
    }
    updateCommand(dt);
    for (const joint of robot.joints) {
        const error = (joint.command - getJointAngle(joint)) * DEG;
        joint.constraint.setAxisMotorTarget(joint.motorAxis, BABYLON.Scalar.Clamp(
            joint.commandRate * DEG + JOINT_GAIN * error, -JOINT_MAX_SPEED, JOINT_MAX_SPEED));
    }
    updateGripperMotors(dt);
}

const PHASE_NAMES = {
    IDLE: 'Waiting', CLEAR: 'Rising', APPROACH: 'To the source peg', DESCEND: 'Down around the disk',
    CLOSE: 'Closing the fingers', LIFT: 'Lifting the disk', TRANSFER: 'To the target peg',
    ALIGN: 'Aligning the disk with the peg', LOWER: 'Down over the peg', PLACE: 'Placing', RELEASE: 'Releasing', RETREAT: 'Rising',
    DONE: 'Move finished', FAILED: 'Failed'
};

function towersText() {
    return towers.map(function (peg, index) {
        return PEG_NAMES[index] + ': ' + (peg.length ? peg.map(function (size) { return size + 1; }).join(' ') : '\u2013');
    }).join('   ');
}

function updateReadouts() {
    if (!robot || !stats) {
        return;
    }
    if (!Number.isFinite(robot.tool.position.x + getJointAngle(robot.joints[0]))) {
        reportError(new Error('Non-finite physics state. Reload the page to restart.'));
        return;
    }
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    const errors = stats.placementErrors;
    text('demo-stage', autoDemo ? 'Solving ' + diskCount + ' disks, then starting again' : 'Manual');
    text('moves', stats.moves + ' of at least ' + Hanoi.minimumMoves(diskCount));
    text('towers', towersText());
    text('current-move', move && task.busy
        ? 'Disk ' + (move.disk.size + 1) + ': ' + PEG_NAMES[move.from] + ' to ' + PEG_NAMES[move.to] : '\u2013');
    text('phase', PHASE_NAMES[task.phase]);
    text('result', message || '\u2013');
    text('counts', stats.solved + ' / ' + stats.failures);
    text('gap', (getGripperGap() * 1000).toFixed(0) + ' mm');
    text('contacts', robot.fingers.map(function (finger) { return finger.contact ? 'contact' : 'none'; }).join(' / '));
    text('grip-error', (task.largestSlip * 1000).toFixed(1) + ' mm');
    text('tool-error', (toolError() * 1000).toFixed(1) + ' mm');
    text('placement', errors.length ? (errors[errors.length - 1] * 1000).toFixed(1) + ' mm' : '\u2013');
    text('time', (physicsTicks * TIME_STEP).toFixed(2) + ' s' + (paused ? ' (paused)' : ''));
    syncButtons();
}

// The buttons of the manual mode work while no move is running.
function syncButtons() {
    const idle = !autoDemo && !task.busy && task.phase !== 'FAILED';
    const unsolved = !Hanoi.solved(towers, TARGET_PEG);
    document.getElementById('solve').disabled = !idle || !unsolved || solving;
    document.getElementById('next').disabled = !idle || !unsolved;
    document.getElementById('move').disabled = !idle ||
        !Hanoi.legal(towers, Number(document.getElementById('from').value), Number(document.getElementById('to').value));
    document.getElementById('restart').disabled = autoDemo;
    for (const id of ['disks', 'scenario', 'from', 'to']) {
        document.getElementById(id).disabled = autoDemo;
    }
}

function setDemo(enabled) {
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    if (enabled) {
        // The demo starts over with its own puzzle.
        scenario = DEFAULTS.scenario;
        document.getElementById('scenario').value = scenario;
        document.getElementById('disks').value = DEFAULTS.disks;
        resetPuzzle(DEFAULTS.disks);
        demoWait = 0.5;
    }
    // Without the demo the running move still ends, and nothing follows it.
    solving = false;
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
    const bodies = robot.aggregates.concat(table.aggregates).map(function (aggregate) { return aggregate.body; })
        .concat(disks.map(function (disk) { return disk.body; }));
    for (const body of bodies) {
        if (visible) {
            physicsViewer.showBody(body);
        } else {
            physicsViewer.hideBody(body);
        }
    }
}

function resetSimulation() {
    disposeDisks();
    physicsViewer.dispose();
    robot.constraints.forEach(function (constraint) { constraint.dispose(); });
    robot.aggregates.forEach(function (aggregate) { aggregate.dispose(); });
    table.aggregates.forEach(function (aggregate) { aggregate.dispose(); });
    scene.dispose();
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    scene = createScene();
    syncControls();
}

function syncControls() {
    document.getElementById('shapes').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    document.getElementById('from').value = 0;
    document.getElementById('to').value = 2;
    shapesVisible = true;
    setDemo(true);
    setPhysicsShapes(true);
    updateReadouts();
}

function setupControls() {
    const count = document.getElementById('disks');
    for (let disks = MIN_DISKS; disks <= MAX_DISKS; disks++) {
        count.add(new Option(disks + ' disks (' + Hanoi.minimumMoves(disks) + ' moves)', disks));
    }
    count.addEventListener('change', function () { resetPuzzle(Number(count.value)); });
    const scenarios = document.getElementById('scenario');
    for (const entry of SCENARIOS) {
        scenarios.add(new Option(entry.name, entry.key));
    }
    scenarios.addEventListener('change', function () { scenario = scenarios.value; });
    for (const id of ['from', 'to']) {
        PEG_NAMES.forEach(function (name, index) {
            document.getElementById(id).add(new Option('Peg ' + name, index));
        });
        document.getElementById(id).addEventListener('change', syncButtons);
    }
    document.getElementById('move').addEventListener('click', function () {
        solving = false;
        beginMove(Number(document.getElementById('from').value), Number(document.getElementById('to').value));
    });
    document.getElementById('next').addEventListener('click', function () {
        solving = false;
        solveNext();
    });
    document.getElementById('solve').addEventListener('click', function () {
        solving = true;
        solveNext();
    });
    document.getElementById('restart').addEventListener('click', function () { resetPuzzle(diskCount); });
    document.getElementById('demo').addEventListener('change', function (event) { setDemo(event.target.checked); });
    document.getElementById('shapes').addEventListener('change', function (event) { setPhysicsShapes(event.target.checked); });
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
