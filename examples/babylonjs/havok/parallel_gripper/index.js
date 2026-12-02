const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const JOINT_SPECS = [
    { name: 'J1', label: 'Base yaw', min: -150, max: 150, home: 0, torque: 160, speed: 45, color: '#387ace', axis: 'y' },
    { name: 'J2', label: 'Shoulder pitch', min: -80, max: 80, home: -25, torque: 240, speed: 40, color: '#e89538', axis: 'z' },
    { name: 'J3', label: 'Elbow pitch', min: -135, max: 135, home: 60, torque: 180, speed: 45, color: '#20a69a', axis: 'z' },
    { name: 'J4', label: 'Wrist yaw', min: -170, max: 170, home: 20, torque: 60, speed: 60, color: '#7356c5', axis: 'y' },
    { name: 'J5', label: 'Wrist pitch', min: -120, max: 120, home: 25, torque: 50, speed: 60, color: '#d14f7f', axis: 'z' },
    { name: 'J6', label: 'Wrist roll', min: -170, max: 170, home: 0, torque: 30, speed: 75, color: '#c77f16', axis: 'y' }
];
const POSES = {
    home: [0, -25, 60, 20, 25, 0],
    ready: [0, -55, 105, 0, 35, 0],
    horizontal: [35, 0, 0, 0, 0, 0],
    folded: [-75, -70, 130, 90, -100, 135]
};
const GRIPPER_MIN_OPENING = 0.20;
const GRIPPER_MAX_OPENING = 0.58;
const GRIPPER_INITIAL_OPENING = 0.26;
// Fastest opening change, speed of one finger, and how quickly the opening
// command follows a new target (critically damped, rad/s).
const GRIPPER_OPENING_SPEED = 0.24;
const GRIPPER_FINGER_SPEED = 0.12;
const GRIPPER_RESPONSE = 12;
const FINGER_GAIN = 10;
// Virtual spring-damper that keeps a squeezed object centred between the
// fingers, like the synchronising mechanism of a real parallel gripper.
const CENTER_STIFFNESS = 3000;
const CENTER_DAMPING = 40;
const CONTACT_HOLD_TICKS = 4;

// Demo layout: the gripper points straight down over a pedestal that is narrow
// enough to fit between the fingers, so the long fingers can reach past the
// object while it stands on the pedestal.
const PEDESTAL_HEIGHT = 0.80;
const PEDESTAL_WIDTH = 0.12;
const TASK_RADIUS = 1.15;
const OBJECT_HEIGHT = 0.24;
// Distance from the tool point / the palm centre to the centre of the object
// when it is grasped on the pedestal.
const GRASP_OFFSET = 0.22;
const GRASP_FROM_PALM = GRASP_OFFSET + 0.06;
const LIFT_HEIGHT = 0.25;
// Height above the pedestal at which the grip is weakened. The object can
// slide this far down the fingers before the pedestal catches it.
const HOVER_HEIGHT = 0.06;
const RELEASE_CLEARANCE = 0.004;
const SWING_YAW = 25;
const SLIP_SPEED = 0.02;
// The slip speed is smoothed with this time constant (s).
const SLIP_FILTER = 0.05;
const GRASP_TOOL_HEIGHT = PEDESTAL_HEIGHT + OBJECT_HEIGHT / 2 + GRASP_OFFSET;

// Joint angles that hold the tool point at the given yaw and height above the
// pedestal radius with the gripper pointing straight down and the fingers
// closing along the radial direction (closed form for the planar shoulder /
// elbow pair; the wrist pitch cancels their sum).
function graspJoints(yawDegrees, toolHeight) {
    const links = RobotKinematics.linkOffsets;
    const upper = links[1].y;
    const forearm = links[2].y + links[3].y;
    const height = toolHeight + links[4].y + links[5].y -
        (RobotKinematics.base.y + links[0].y);
    const cosine = (TASK_RADIUS * TASK_RADIUS + height * height -
        upper * upper - forearm * forearm) / (2 * upper * forearm);
    const elbow = Math.acos(Math.max(-1, Math.min(1, cosine)));
    const shoulder = Math.atan2(TASK_RADIUS, height) -
        Math.atan2(forearm * Math.sin(elbow), upper + forearm * Math.cos(elbow));
    return [yawDegrees, shoulder / DEG, elbow / DEG, 0, 180 - (shoulder + elbow) / DEG, 0];
}

const GRASP_JOINTS = graspJoints(0, GRASP_TOOL_HEIGHT);
const HOVER_JOINTS = graspJoints(0, GRASP_TOOL_HEIGHT + HOVER_HEIGHT);
const RELEASE_JOINTS = graspJoints(0, GRASP_TOOL_HEIGHT + HOVER_HEIGHT + RELEASE_CLEARANCE);
const LIFT_JOINTS = graspJoints(0, GRASP_TOOL_HEIGHT + LIFT_HEIGHT);
const SWING_JOINTS = graspJoints(SWING_YAW, GRASP_TOOL_HEIGHT + LIFT_HEIGHT);
const INITIAL_JOINTS = GRASP_JOINTS;

const GRIPPER_STAGES = [
    'Stage 1: grasp the 1 kg object',
    'Stage 2: lift with a strong grip',
    'Stage 3: weak grip - watch for slip',
    'Stage 4: recover the grasp',
    'Stage 5: release'
];
// Auto Demo steps, repeated as a loop. A step may set the stage label, the
// gripper opening and force (or ramp the force), start an arm move and wait.
const DEMO_LOOP = [
    { stage: 0, opening: GRIPPER_MIN_OPENING, force: 35, wait: 2.5 },
    { stage: 1, force: 60, move: LIFT_JOINTS, linear: true },
    { move: SWING_JOINTS },
    { move: LIFT_JOINTS },
    { move: HOVER_JOINTS, linear: true },
    { wait: 0.5 },
    { stage: 2, forceRamp: { to: 2, seconds: 4 }, wait: 5.5 },
    { stage: 3, force: 50, wait: 1.5 },
    { move: LIFT_JOINTS, linear: true },
    { wait: 1 },
    { move: RELEASE_JOINTS, linear: true },
    { wait: 0.5 },
    { stage: 4, opening: 0.50, force: 20, wait: 2 },
    { move: GRASP_JOINTS, linear: true },
    { wait: 1 }
];

// Joint servo: velocity command = command rate + gain * angle error, executed
// by the torque-limited Havok velocity motor. The command rate (feed-forward)
// does the tracking; the gain only removes the remaining error.
const JOINT_GAIN = 6;
const JOINT_MAX_SPEED = 2.5;
// Joint moves: acceleration limit as a multiple of the joint speed per second.
const JOINT_ACCELERATION = 2.5;
// Straight-line tool moves (m/s, m/s^2, deg/s).
const LINEAR_SPEED = 0.35;
const LINEAR_ACCELERATION = 1.0;
const ANGULAR_SPEED = 60;
const MOVE_MIN_SECONDS = 0.4;
// Time to stop on a demo move when Auto Demo is switched off.
const PAUSE_RAMP_SECONDS = 0.4;
// IK settings for following a straight-line move from the previous command.
const TRACKING_IK = {
    maxIterations: 12,
    damping: 0.05,
    maxStepDegrees: 5,
    positionTolerance: 0.00002,
    orientationTolerance: 0.002 * DEG,
    multiStart: false
};
let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let robot;
let physicsViewer;
let demoTime = 0;
let autoDemo = false;
let fkMarker;
let fkAxes;
let fkTrail;
let targetMarker;
let targetAxes;
let targetPose;
let ikResult;
let physicsTicks = 0;
let gripperOpening = 0.20;
let gripperCommand = GRIPPER_INITIAL_OPENING;
let gripperRate = 0;
let gripperCenter = 0;
let motion = null;
let motionRate = 1;
// True once the user has set a target by hand; continuous tracking then keeps
// solving for it.
let manualGoal = false;
let lastToolPosition = null;
let toolSpeed = 0;
// Auto Demo progress: the list of steps being run (the loop, or a one-off
// list that first returns to the pedestal) and the index in it.
let demoSteps = DEMO_LOOP;
let demoStep = -1;
let demoStepElapsed = 0;
let demoMoveDone = true;
let demoCycles = 0;
let forceRamp = null;
let gripForce = 35;
let fingerFriction = 1.0;
let objectMass = 1.0;
let graspState = 'SEARCHING';
let everGrasped = false;
let graspAnchorLocal = null;
let lastObjectLocal = null;
let smoothSlipSpeed = 0;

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

function addRotation(rotation, axis, degrees) {
    return rotation.multiply(BABYLON.Quaternion.RotationAxis(axisVector(axis), degrees * DEG));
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

// Changes the mass of a body and keeps its moments of inertia for a mass of 1,
// which are those of the box or the cylinder and not those of its hull.
function setBodyMass(body, mass) {
    const properties = body.getMassProperties();
    properties.mass = mass;
    body.setMassProperties(properties);
}

function createRobot(currentScene, shadow) {
    const aggregates = [];
    const constraints = [];
    const axes = [];
    const identity = BABYLON.Quaternion.Identity();
    const homeFK = RobotKinematics.forward(INITIAL_JOINTS);
    const rotations = homeFK.frames.map(function (frame) { return frame.rotation.clone(); });
    const pivots = homeFK.frames.map(function (frame) { return frame.position.clone(); });
    const toolEnd = pivots[5].add(rotate(new BABYLON.Vector3(0, 0.22, 0), rotations[5]));

    function link(name, dimensions, position, rotation, mass, color, shapeType) {
        const mesh = shapeType === BABYLON.PhysicsShapeType.CYLINDER
            ? BABYLON.MeshBuilder.CreateCylinder(name, dimensions, currentScene)
            : BABYLON.MeshBuilder.CreateBox(name, dimensions, currentScene);
        mesh.position.copyFrom(position);
        mesh.rotationQuaternion = rotation.clone();
        mesh.material = material(name + '-material', color, currentScene);
        mesh.receiveShadows = true;
        shadow.addShadowCaster(mesh);
        const aggregate = hullAggregate(mesh, shapeType,
            { mass: mass, friction: 0.6, restitution: 0 }, currentScene);
        if (mass > 0) {
            aggregate.body.setLinearDamping(0.06);
            aggregate.body.setAngularDamping(0.18);
            currentScene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(
                aggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
        }
        aggregates.push(aggregate);
        return mesh;
    }

    function centeredLink(name, dimensions, start, length, rotation, mass, color, shapeType) {
        return link(name, dimensions,
            start.add(rotate(new BABYLON.Vector3(0, length / 2, 0), rotation)),
            rotation, mass, color, shapeType);
    }

    const base = link('base', { width: 0.85, height: 0.30, depth: 0.85 },
        new BABYLON.Vector3(0, 0.15, 0), identity, 0, '#48576b', BABYLON.PhysicsShapeType.BOX);
    const turntable = link('rotating-base', { diameter: 0.56, height: 0.24, tessellation: 48 },
        new BABYLON.Vector3(0, 0.42, 0), rotations[0], 3, JOINT_SPECS[0].color, BABYLON.PhysicsShapeType.CYLINDER);
    const upper = centeredLink('upper-arm', { width: 0.20, height: 1.20, depth: 0.24 },
        pivots[1], 1.20, rotations[1], 2.2, JOINT_SPECS[1].color, BABYLON.PhysicsShapeType.BOX);
    const fore = centeredLink('forearm', { width: 0.16, height: 1.00, depth: 0.20 },
        pivots[2], 1.00, rotations[2], 1.6, JOINT_SPECS[2].color, BABYLON.PhysicsShapeType.BOX);
    const wristYaw = centeredLink('wrist-yaw-link', { diameter: 0.24, height: 0.28, tessellation: 32 },
        pivots[3], 0.28, rotations[3], 0.9, JOINT_SPECS[3].color, BABYLON.PhysicsShapeType.CYLINDER);
    const wristPitch = centeredLink('wrist-pitch-link', { width: 0.22, height: 0.24, depth: 0.22 },
        pivots[4], 0.24, rotations[4], 0.7, JOINT_SPECS[4].color, BABYLON.PhysicsShapeType.BOX);
    const wristRoll = centeredLink('wrist-roll-link', { diameter: 0.22, height: 0.22, tessellation: 32 },
        pivots[5], 0.22, rotations[5], 0.5, JOINT_SPECS[5].color, BABYLON.PhysicsShapeType.CYLINDER);
    const tool = link('tool-flange', { width: 0.30, height: 0.16, depth: 0.25 },
        toolEnd.add(rotate(new BABYLON.Vector3(0, 0.08, 0), rotations[5])),
        rotations[5], 0.3, '#65758c', BABYLON.PhysicsShapeType.BOX);
    const palmCenter = toolEnd.add(rotate(new BABYLON.Vector3(0, 0.10, 0), rotations[5]));
    const palm = link('gripper-palm', { width: 0.52, height: 0.10, depth: 0.24 },
        palmCenter, rotations[5], 0.3, '#f0b429', BABYLON.PhysicsShapeType.BOX);
    const fingerOffset = GRIPPER_INITIAL_OPENING / 2;
    const fingerLeftCenter = palmCenter.add(rotate(
        new BABYLON.Vector3(-fingerOffset, 0.28, 0), rotations[5]));
    const fingerRightCenter = palmCenter.add(rotate(
        new BABYLON.Vector3(fingerOffset, 0.28, 0), rotations[5]));
    const fingerLeft = link('finger-left', { width: 0.08, height: 0.38, depth: 0.18 },
        fingerLeftCenter, rotations[5], 0.15, '#f2c94c', BABYLON.PhysicsShapeType.BOX);
    const fingerRight = link('finger-right', { width: 0.08, height: 0.38, depth: 0.18 },
        fingerRightCenter, rotations[5], 0.15, '#41b6c4', BABYLON.PhysicsShapeType.BOX);
    const objectCenter = palmCenter.add(
        rotate(new BABYLON.Vector3(0, GRASP_FROM_PALM, 0), rotations[5]));
    const object = link('grasp-object', { width: 0.18, height: OBJECT_HEIGHT, depth: 0.18 },
        objectCenter, rotations[5], objectMass, '#d64b4b', BABYLON.PhysicsShapeType.BOX);

    function joint(index, parent, child) {
        const spec = JOINT_SPECS[index];
        const A = BABYLON.PhysicsConstraintAxis;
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
        const marker = BABYLON.MeshBuilder.CreateLines(spec.name + '-axis', {
            points: [axis.scale(-0.38), axis.scale(0.38)]
        }, currentScene);
        marker.color = BABYLON.Color3.FromHexString(spec.color);
        marker.parent = parent;
        marker.position.copyFrom(localPoint(parent, pivots[index]));
        marker.isPickable = false;
        axes.push(marker);
        return { spec, constraint, parent, child, axis, motorAxis: A.ANGULAR_X,
            target: INITIAL_JOINTS[index], command: INITIAL_JOINTS[index],
            commandRate: 0, torque: spec.torque };
    }

    const joints = [
        joint(0, base, turntable),
        joint(1, turntable, upper),
        joint(2, upper, fore),
        joint(3, fore, wristYaw),
        joint(4, wristYaw, wristPitch),
        joint(5, wristPitch, wristRoll)
    ];
    const fixed = new BABYLON.LockConstraint(localPoint(wristRoll, toolEnd),
        localPoint(tool, toolEnd), BABYLON.Axis.X, BABYLON.Axis.X, currentScene);
    wristRoll.physicsBody.addConstraint(tool.physicsBody, fixed);
    fixed.isCollisionsEnabled = false;
    constraints.push(fixed);
    const palmFixed = new BABYLON.LockConstraint(localPoint(tool, palmCenter),
        localPoint(palm, palmCenter), BABYLON.Axis.X, BABYLON.Axis.X, currentScene);
    tool.physicsBody.addConstraint(palm.physicsBody, palmFixed);
    palmFixed.isCollisionsEnabled = false;
    constraints.push(palmFixed);

    function fingerSlider(side, finger, center) {
        const relative = localPoint(palm, center);
        const A = BABYLON.PhysicsConstraintAxis;
        const halfInitial = GRIPPER_INITIAL_OPENING / 2;
        const minRelative = side * (GRIPPER_MIN_OPENING / 2 - halfInitial);
        const maxRelative = side * (GRIPPER_MAX_OPENING / 2 - halfInitial);
        const constraint = new BABYLON.Physics6DoFConstraint({
            pivotA: relative,
            pivotB: localPoint(finger, center),
            axisA: BABYLON.Axis.X,
            axisB: BABYLON.Axis.X,
            perpAxisA: BABYLON.Axis.Y,
            perpAxisB: BABYLON.Axis.Y,
            collision: false
        }, [
            { axis: A.LINEAR_X, minLimit: Math.min(minRelative, maxRelative), maxLimit: Math.max(minRelative, maxRelative) },
            { axis: A.LINEAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.LINEAR_Z, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_X, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
        ], currentScene);
        palm.physicsBody.addConstraint(finger.physicsBody, constraint);
        constraint.setAxisMotorType(A.LINEAR_X, BABYLON.PhysicsConstraintMotorType.VELOCITY);
        constraint.setAxisMotorMaxForce(A.LINEAR_X, gripForce);
        constraint.setAxisMotorTarget(A.LINEAR_X, 0);
        constraints.push(constraint);
        return { side, mesh: finger, constraint, axis: BABYLON.Axis.X,
            contact: false, lastContactTick: -100000 };
    }

    const fingers = [
        fingerSlider(-1, fingerLeft, fingerLeftCenter),
        fingerSlider(1, fingerRight, fingerRightCenter)
    ];
    const fingerAggregates = fingers.map(function (finger) {
        return aggregates.find(function (aggregate) {
            return aggregate.transformNode === finger.mesh;
        });
    });
    const objectAggregate = aggregates.find(function (aggregate) {
        return aggregate.transformNode === object;
    });
    fingerAggregates.forEach(function (aggregate) {
        aggregate.shape.material = {
            friction: fingerFriction,
            staticFriction: fingerFriction,
            restitution: 0
        };
    });
    objectAggregate.shape.material = { friction: 1.0, staticFriction: 1.0, restitution: 0 };
    // Started and continued contact events refresh a tick stamp. The contact
    // flags are derived from it once per physics step, with a short hold so
    // that solver noise cannot make them chatter.
    fingerAggregates.forEach(function (aggregate, index) {
        aggregate.body.setCollisionCallbackEnabled(true);
        aggregate.body.getCollisionObservable().add(function (event) {
            if (event.collidedAgainst === objectAggregate.body) {
                fingers[index].lastContactTick = physicsTicks;
            }
        });
    });
    return {
        joints, aggregates, constraints, axes, tool,
        gripper: {
            palm, fingers, fingerAggregates, object, objectAggregate,
            objectOnPedestal: false, lastPedestalTick: -100000, slipDistance: 0
        }
    };
}

// The trail of a point: a tube of eight sides around its path, drawn by a
// TrailMesh. A TrailMesh draws each section in the XY plane of the node that
// it follows, so the trail follows a node of its own that looks along the
// motion. Behind the marker itself the tube is flat wherever the marker moves
// in its XY plane. The material is not lit, so the tube has one colour.
function createTrail(name, radius, length, hex, currentScene) {
    const head = new BABYLON.TransformNode(name + '-head', currentScene);
    const trail = new BABYLON.TrailMesh(name, head, currentScene,
        { diameter: radius, length: length, sections: 8, autoStart: false });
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

function createFKVisualization(currentScene) {
    fkMarker = BABYLON.MeshBuilder.CreateSphere('fk-tool-marker',
        { diameter: 0.075, segments: 12 }, currentScene);
    fkMarker.material = material('fk-marker-material', '#d32955', currentScene);
    fkMarker.rotationQuaternion = BABYLON.Quaternion.Identity();
    fkMarker.isPickable = false;
    fkAxes = new BABYLON.TransformNode('fk-axes', currentScene);
    const lengths = [
        { axis: BABYLON.Axis.X, color: '#e23b3b' },
        { axis: BABYLON.Axis.Y, color: '#29a65b' },
        { axis: BABYLON.Axis.Z, color: '#3276d2' }
    ];
    lengths.forEach(function (entry) {
        const line = BABYLON.MeshBuilder.CreateLines('fk-axis-' + entry.axis.asArray().join(''),
            { points: [BABYLON.Vector3.Zero(), entry.axis.scale(0.22)] }, currentScene);
        line.color = BABYLON.Color3.FromHexString(entry.color);
        line.parent = fkAxes;
        line.isPickable = false;
    });
    fkTrail = createTrail('fk-tool-trail', 0.012, 240, '#d32955', currentScene);
    return { marker: fkMarker, axes: fkAxes, trail: fkTrail };
}

function createTargetVisualization(currentScene) {
    targetMarker = BABYLON.MeshBuilder.CreateSphere('ik-target-marker',
        { diameter: 0.12, segments: 16 }, currentScene);
    targetMarker.material = material('ik-target-material', '#139b64', currentScene);
    targetMarker.rotationQuaternion = BABYLON.Quaternion.Identity();
    targetMarker.isPickable = false;
    targetAxes = new BABYLON.TransformNode('ik-target-axes', currentScene);
    [
        { axis: BABYLON.Axis.X, color: '#e23b3b' },
        { axis: BABYLON.Axis.Y, color: '#29a65b' },
        { axis: BABYLON.Axis.Z, color: '#3276d2' }
    ].forEach(function (entry) {
        const line = BABYLON.MeshBuilder.CreateLines('target-axis-' + entry.axis.asArray().join(''),
            { points: [BABYLON.Vector3.Zero(), entry.axis.scale(0.30)] }, currentScene);
        line.color = BABYLON.Color3.FromHexString(entry.color);
        line.parent = targetAxes;
        line.isPickable = false;
    });
}

function createScene() {
    const currentScene = new BABYLON.Scene(engine);
    currentScene.clearColor = new BABYLON.Color4(0.97, 0.98, 0.99, 1);
    currentScene.enablePhysics(new BABYLON.Vector3(0, -9.81, 0), new BABYLON.HavokPlugin(false, havok));
    currentScene.getPhysicsEngine().setTimeStep(TIME_STEP);
    currentScene.getPhysicsEngine().setSubTimeStep(TIME_STEP * 1000);
    const camera = new BABYLON.ArcRotateCamera('camera', -Math.PI / 2.5, Math.PI / 2.9,
        4.4, new BABYLON.Vector3(-0.45, 1.05, 0), currentScene);
    camera.attachControl(canvas, true);
    camera.lowerRadiusLimit = 2.5;
    camera.upperRadiusLimit = 12;
    camera.upperBetaLimit = Math.PI / 2.02;
    camera.wheelDeltaPercentage = 0.01;
    camera.minZ = 0.05;
    const hemi = new BABYLON.HemisphericLight('hemi', new BABYLON.Vector3(0, 1, 0), currentScene);
    hemi.intensity = 0.75;
    const sun = new BABYLON.DirectionalLight('sun', new BABYLON.Vector3(-0.6, -1, 0.4), currentScene);
    sun.position.set(3, 6, -4);
    sun.intensity = 0.85;
    const shadow = new BABYLON.ShadowGenerator(1024, sun);
    shadow.useBlurExponentialShadowMap = true;
    shadow.blurKernel = 16;
    const ground = BABYLON.MeshBuilder.CreateBox('floor', { width: 12, height: 0.10, depth: 12 }, currentScene);
    ground.position.y = -0.05;
    ground.material = material('floor-material', '#e2e8f0', currentScene);
    ground.receiveShadows = true;
    const groundAggregate = hullAggregate(ground, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: 0.8, restitution: 0 }, currentScene);
    const lines = [];
    for (let i = -6; i <= 6; i++) {
        lines.push([new BABYLON.Vector3(i, 0.002, -6), new BABYLON.Vector3(i, 0.002, 6)]);
        lines.push([new BABYLON.Vector3(-6, 0.002, i), new BABYLON.Vector3(6, 0.002, i)]);
    }
    const grid = BABYLON.MeshBuilder.CreateLineSystem('grid-1m', { lines: lines }, currentScene);
    grid.color = BABYLON.Color3.FromHexString('#bac7d8');
    grid.isPickable = false;
    robot = createRobot(currentScene, shadow);
    robot.fk = createFKVisualization(currentScene);
    createTargetVisualization(currentScene);
    // The object stands on a pedestal that is narrow along the finger axis.
    const pedestal = BABYLON.MeshBuilder.CreateBox('pedestal', {
        width: PEDESTAL_WIDTH, height: PEDESTAL_HEIGHT, depth: 0.40
    }, currentScene);
    pedestal.position.set(-TASK_RADIUS, PEDESTAL_HEIGHT / 2, 0);
    pedestal.material = material('pedestal-material', '#35a76f', currentScene);
    pedestal.receiveShadows = true;
    shadow.addShadowCaster(pedestal);
    const pedestalAggregate = hullAggregate(pedestal, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: 0.9, restitution: 0 }, currentScene);
    robot.gripper.objectAggregate.body.setCollisionCallbackEnabled(true);
    robot.gripper.objectAggregate.body.getCollisionObservable().add(function (event) {
        if (event.collidedAgainst === pedestalAggregate.body) {
            robot.gripper.lastPedestalTick = physicsTicks;
        }
    });
    setTargetFromAngles(INITIAL_JOINTS, false);
    ikResult = InverseKinematics.solve(INITIAL_JOINTS, targetPose, JOINT_SPECS, TRACKING_IK);
    physicsTicks = 0;
    robot.aggregates.push(groundAggregate, pedestalAggregate);
    physicsViewer = new BABYLON.Debug.PhysicsViewer(currentScene);
    currentScene.onBeforePhysicsObservable.add(function () { updateMotors(TIME_STEP); });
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

// Joint-space move: every joint follows the same quintic time law, so all
// joints start and stop together. The current command rate is blended out,
// which lets a new move start while another one is still running.
function startJointMove(angles, forTask) {
    let duration = MOVE_MIN_SECONDS;
    robot.joints.forEach(function (joint, index) {
        duration = Math.max(duration, quinticSeconds(
            Math.abs(angles[index] - joint.command),
            joint.spec.speed, joint.spec.speed * JOINT_ACCELERATION));
    });
    motion = {
        linear: false,
        task: Boolean(forTask),
        from: commandAngles(),
        velocity: robot.joints.map(function (joint) { return joint.commandRate; }),
        to: angles.slice(),
        duration: duration,
        elapsed: 0
    };
}

// Straight-line move: the tool point follows a line (and the orientation a
// slerp) with a quintic time law, and the IK tracks it from the last command.
function startLinearMove(pose, speed, forTask) {
    const from = RobotKinematics.forward(commandAngles());
    motion = {
        linear: true,
        task: Boolean(forTask),
        fromPose: { position: from.position.clone(), rotation: from.rotation.clone() },
        toPose: { position: pose.position.clone(), rotation: pose.rotation.clone() },
        duration: Math.max(MOVE_MIN_SECONDS,
            quinticSeconds(BABYLON.Vector3.Distance(from.position, pose.position),
                speed, LINEAR_ACCELERATION),
            quinticSeconds(quaternionAngle(from.rotation, pose.rotation),
                ANGULAR_SPEED, ANGULAR_SPEED * 2)),
        elapsed: 0
    };
}

// Advances the active move by one step and writes the joint commands.
function updateCommand(dt) {
    // A demo move slows to a stop on its path when Auto Demo is switched off.
    const hold = Boolean(motion && motion.task && !autoDemo);
    motionRate = BABYLON.Scalar.Clamp(
        motionRate + (hold ? -dt : dt) / PAUSE_RAMP_SECONDS, 0, 1);
    const previous = commandAngles();
    if (motion) {
        motion.elapsed = Math.min(motion.duration, motion.elapsed + dt * motionRate);
        const progress = motion.elapsed / motion.duration;
        const blend = smootherstep(progress);
        let angles = previous;
        if (motion.linear) {
            const result = InverseKinematics.solve(previous, {
                position: BABYLON.Vector3.Lerp(
                    motion.fromPose.position, motion.toPose.position, blend),
                rotation: BABYLON.Quaternion.Slerp(
                    motion.fromPose.rotation, motion.toPose.rotation, blend)
            }, JOINT_SPECS, TRACKING_IK);
            // If the line leaves the workspace the command holds its last pose.
            trackingLost = !result.converged;
            if (result.converged) {
                angles = result.angles;
            }
        } else {
            // The initial command rate decays linearly to zero over the move.
            const coast = motion.elapsed * (1 - progress / 2);
            angles = motion.to.map(function (to, index) {
                const from = motion.from[index] + motion.velocity[index] * coast;
                return from + (to - from) * blend;
            });
        }
        robot.joints.forEach(function (joint, index) {
            joint.command = BABYLON.Scalar.Clamp(
                angles[index], joint.spec.min, joint.spec.max);
        });
        if (progress >= 1) {
            if (motion.task) {
                demoMoveDone = true;
            }
            motion = null;
        }
    }
    robot.joints.forEach(function (joint, index) {
        joint.commandRate = (joint.command - previous[index]) / dt;
    });
}

function updateMotors(dt) {
    updateGraspState(dt);
    const toolPosition = physicalToolPosition();
    toolSpeed = lastToolPosition
        ? BABYLON.Vector3.Distance(toolPosition, lastToolPosition) / dt : 0;
    lastToolPosition = toolPosition;
    if (autoDemo) {
        demoTime += dt;
        updateDemo(dt);
    }
    physicsTicks++;
    if (!autoDemo && manualGoal && document.getElementById('continuous').checked &&
        physicsTicks % 10 === 0) {
        solveTarget(false);
    }
    updateCommand(dt);
    for (const joint of robot.joints) {
        const error = (joint.command - getJointAngle(joint)) * DEG;
        const velocity = BABYLON.Scalar.Clamp(
            joint.commandRate * DEG + JOINT_GAIN * error, -JOINT_MAX_SPEED, JOINT_MAX_SPEED);
        joint.constraint.setAxisMotorTarget(joint.motorAxis, velocity);
    }
    updateGripperMotors(dt);
}

function physicalToolPosition() {
    robot.tool.computeWorldMatrix(true);
    return robot.tool.getAbsolutePosition().add(
        rotate(new BABYLON.Vector3(0, 0.08, 0), robot.tool.rotationQuaternion));
}

// Sends the arm to a demo pose given by its joint angles: a joint move, or a
// straight tool line when `linear` is set.
function setDemoMove(angles, linear) {
    setTargetFromAngles(angles);
    ikResult = InverseKinematics.solve(angles, targetPose, JOINT_SPECS, TRACKING_IK);
    robot.joints.forEach(function (joint, index) { joint.target = angles[index]; });
    syncTargetControls();
    demoMoveDone = false;
    if (linear) {
        startLinearMove(targetPose, LINEAR_SPEED, true);
    } else {
        startJointMove(angles, true);
    }
}

function enterDemoStep(index) {
    const step = demoSteps[index];
    demoStep = index;
    demoStepElapsed = 0;
    demoMoveDone = true;
    if (step.stage !== undefined) {
        document.getElementById('demo-stage').textContent = GRIPPER_STAGES[step.stage];
    }
    if (step.opening !== undefined) {
        gripperOpening = step.opening;
    }
    if (step.force !== undefined) {
        gripForce = step.force;
        forceRamp = null;
    }
    if (step.forceRamp) {
        forceRamp = {
            to: step.forceRamp.to,
            rate: Math.abs(step.forceRamp.to - gripForce) / step.forceRamp.seconds
        };
    }
    if (step.move) {
        setDemoMove(step.move, step.linear);
    }
    syncGripperControls();
}

// Steps that bring the arm back to the pedestal when Auto Demo is switched on
// again. A held object is first put down, using its measured position in the
// grasp, so it is not dropped from wherever the arm happens to be.
function returnSteps() {
    const gripper = robot.gripper;
    const steps = [{ move: LIFT_JOINTS }];
    if (gripper.fingers[0].contact && gripper.fingers[1].contact) {
        const relative = rotate(gripper.object.position.subtract(gripper.palm.position),
            gripper.palm.rotationQuaternion.conjugate());
        steps.push({
            move: graspJoints(0, PEDESTAL_HEIGHT + OBJECT_HEIGHT / 2 + RELEASE_CLEARANCE +
                relative.y - (GRASP_FROM_PALM - GRASP_OFFSET)),
            linear: true
        }, { wait: 0.5 });
    }
    steps.push({ stage: 4, opening: 0.50, force: 20, wait: 2 },
        { move: GRASP_JOINTS, linear: true }, { wait: 1 });
    return steps;
}

// Runs the Auto Demo: a step ends when its move has finished and its wait time
// has passed. After the last step the loop starts again.
function updateDemo(dt) {
    if (demoStep < 0) {
        enterDemoStep(0);
    }
    demoStepElapsed += dt;
    if (forceRamp) {
        const change = forceRamp.rate * dt;
        gripForce += BABYLON.Scalar.Clamp(forceRamp.to - gripForce, -change, change);
        if (physicsTicks % 12 === 0) {
            document.getElementById('grip-force').value = gripForce;
            document.getElementById('grip-force-value').textContent = gripForce.toFixed(0) + ' N';
        }
    }
    if (demoMoveDone && demoStepElapsed >= (demoSteps[demoStep].wait || 0)) {
        if (demoStep + 1 < demoSteps.length) {
            enterDemoStep(demoStep + 1);
        } else {
            if (demoSteps === DEMO_LOOP) {
                demoCycles++;
            }
            demoSteps = DEMO_LOOP;
            enterDemoStep(0);
        }
    }
}

// Finger positions along the palm X axis, relative to the palm centre.
function fingerOffsets() {
    const palm = robot.gripper.palm;
    const xAxis = rotate(BABYLON.Axis.X, palm.rotationQuaternion);
    return robot.gripper.fingers.map(function (finger) {
        return finger.mesh.position.subtract(palm.position).dot(xAxis);
    });
}

function getGripperOpening() {
    const offsets = fingerOffsets();
    return offsets[1] - offsets[0];
}

function updateGripperMotors(dt) {
    const X = BABYLON.PhysicsConstraintAxis.LINEAR_X;
    // The opening command follows its target as a critically damped,
    // rate-limited second-order system, so the fingers start and stop smoothly.
    const acceleration = GRIPPER_RESPONSE * GRIPPER_RESPONSE * (gripperOpening - gripperCommand) -
        2 * GRIPPER_RESPONSE * gripperRate;
    gripperRate = BABYLON.Scalar.Clamp(
        gripperRate + acceleration * dt, -GRIPPER_OPENING_SPEED, GRIPPER_OPENING_SPEED);
    gripperCommand += gripperRate * dt;
    const offsets = fingerOffsets();
    const center = (offsets[0] + offsets[1]) / 2;
    const centerRate = (center - gripperCenter) / dt;
    gripperCenter = center;
    // While squeezing, both finger motors sit at their force limit and the
    // object could drift sideways with them. Biasing the two limits adds a
    // net centring force without changing the mean grip force.
    const squeezing = offsets[1] - offsets[0] > gripperCommand + 0.005;
    const bias = squeezing ? BABYLON.Scalar.Clamp(
        CENTER_STIFFNESS * center + CENTER_DAMPING * centerRate,
        -0.8 * gripForce, 0.8 * gripForce) : 0;
    robot.gripper.fingers.forEach(function (finger, index) {
        const target = finger.side * gripperCommand / 2;
        const velocity = BABYLON.Scalar.Clamp(
            finger.side * gripperRate / 2 + FINGER_GAIN * (target - offsets[index]),
            -GRIPPER_FINGER_SPEED, GRIPPER_FINGER_SPEED);
        finger.constraint.setAxisMotorMaxForce(X, gripForce + finger.side * bias / 2);
        finger.constraint.setAxisMotorTarget(X, velocity);
    });
}

// Classifies the grasp once per physics step, so the readout is the same with
// or without rendering.
function updateGraspState(dt) {
    const gripper = robot.gripper;
    const left = gripper.fingers[0];
    const right = gripper.fingers[1];
    for (const finger of gripper.fingers) {
        finger.contact = physicsTicks - finger.lastContactTick <= CONTACT_HOLD_TICKS;
    }
    gripper.objectOnPedestal = physicsTicks - gripper.lastPedestalTick <= CONTACT_HOLD_TICKS;
    const objectPoint = gripper.object.position;
    const relative = rotate(objectPoint.subtract(gripper.palm.position),
        gripper.palm.rotationQuaternion.conjugate());
    const slipSpeed = lastObjectLocal
        ? BABYLON.Vector3.Distance(relative, lastObjectLocal) / dt : 0;
    lastObjectLocal = relative;
    smoothSlipSpeed += (slipSpeed - smoothSlipSpeed) * Math.min(1, dt / SLIP_FILTER);
    const inGripWindow = Math.abs(relative.x) < gripperOpening * 0.55 &&
        Math.abs(relative.y - GRASP_FROM_PALM) < 0.18;
    const bothContacts = left.contact && right.contact;
    const closed = gripperOpening <= 0.38;
    if (bothContacts && inGripWindow) {
        if (!everGrasped) {
            graspAnchorLocal = relative.clone();
            everGrasped = true;
        }
        // Slip is the drift of the object inside the grasp.
        gripper.slipDistance = BABYLON.Vector3.Distance(graspAnchorLocal, relative);
        // Whether the grasp holds is measured, not worked out from the grip
        // force: the object slips while it moves between the fingers.
        if (gripper.objectOnPedestal && gripper.slipDistance > 0.02) {
            // It slid down the fingers until the pedestal caught it.
            graspState = 'DROPPED';
        } else {
            graspState = smoothSlipSpeed > SLIP_SPEED ? 'SLIPPING' : 'GRASPED';
        }
    } else if (everGrasped && closed) {
        // The fingers have lost the object. It goes on drifting from the
        // place where it was gripped.
        gripper.slipDistance = BABYLON.Vector3.Distance(graspAnchorLocal, relative);
        graspState = objectPoint.y < PEDESTAL_HEIGHT || gripper.objectOnPedestal
            ? 'DROPPED' : 'SLIPPING';
    } else {
        graspState = closed ? 'SEARCHING' : 'OPEN';
        if (!closed && !left.contact && !right.contact) {
            // Released: the next grasp measures slip from a new anchor.
            everGrasped = false;
            graspAnchorLocal = null;
        }
    }
}

function updateReadouts() {
    for (const joint of robot.joints) {
        const name = joint.spec.name;
        const angle = getJointAngle(joint);
        if (!Number.isFinite(angle)) {
            reportError(new Error('Non-finite physics state. Reload the page to restart.'));
            return;
        }
        document.getElementById(name + '-current').textContent = angle.toFixed(1) + ' deg';
        document.getElementById(name + '-target-value').textContent = joint.target.toFixed(1) + ' deg';
    }
    const physicalAngles = robot.joints.map(getJointAngle);
    const fk = RobotKinematics.forward(physicalAngles);
    fkMarker.position.copyFrom(fk.position);
    fkMarker.rotationQuaternion.copyFrom(fk.rotation);
    fkAxes.position.copyFrom(fk.position);
    fkAxes.rotationQuaternion = fk.rotation.clone();
    extendTrail(fkTrail, fkMarker.position);
    targetMarker.position.copyFrom(targetPose.position);
    targetMarker.rotationQuaternion.copyFrom(targetPose.rotation);
    targetAxes.position.copyFrom(targetPose.position);
    targetAxes.rotationQuaternion = targetPose.rotation.clone();
    if (autoDemo) {
        syncTargetPoseControls();
    }
    const physicalPosition = physicalToolPosition();
    const physicalRotation = robot.tool.rotationQuaternion;
    const physicalPositionError = BABYLON.Vector3.Distance(targetPose.position, physicalPosition);
    const physicalOrientationError = quaternionAngle(targetPose.rotation, physicalRotation);
    const result = ikResult;
    document.getElementById('ik-position').textContent = result
        ? formatVector(result.pose.position) : 'Not solved';
    document.getElementById('physics-position').textContent = formatVector(physicalPosition);
    document.getElementById('position-error').textContent = result
        ? (result.positionError * 1000).toFixed(2) + ' mm' : '--';
    document.getElementById('orientation-error').textContent = result
        ? result.orientationError.toFixed(2) + ' deg' : '--';
    document.getElementById('physical-error').textContent =
        (physicalPositionError * 1000).toFixed(1) + ' mm / ' + physicalOrientationError.toFixed(2) + ' deg';
    document.getElementById('iterations').textContent = result
        ? result.iterations + ' / ' + result.manipulability.toExponential(1) : '--';
    document.getElementById('ik-status').textContent = result ? result.status : 'Ready';
    robot.ikError = { position: physicalPositionError, orientation: physicalOrientationError };
    updateGripperReadouts();
}

function updateGripperReadouts() {
    const opening = getGripperOpening();
    const left = robot.gripper.fingers[0];
    const right = robot.gripper.fingers[1];
    const leftPosition = left.mesh.position.subtract(robot.gripper.palm.position);
    const rightPosition = right.mesh.position.subtract(robot.gripper.palm.position);
    const localAxis = rotate(BABYLON.Axis.X, robot.gripper.palm.rotationQuaternion).normalize();
    const leftX = leftPosition.dot(localAxis);
    const rightX = rightPosition.dot(localAxis);
    document.getElementById('gripper-opening').textContent =
        (opening * 1000).toFixed(0) + ' mm / ' +
        (leftX * 1000).toFixed(0) + ', ' + (rightX * 1000).toFixed(0) + ' mm';
    document.getElementById('gripper-contacts').textContent =
        (left.contact ? 'contact' : 'none') + ' / ' +
        (right.contact ? 'contact' : 'none');

    const slipDistance = robot.gripper.slipDistance;
    document.getElementById('gripper-slip').textContent =
        (slipDistance * 1000).toFixed(0) + ' mm';
    const state = document.getElementById('grasp-state');
    state.textContent = graspState;
    state.className = graspState === 'GRASPED' ? 'grasped' :
        (graspState === 'SLIPPING' ? 'slipping' : graspState === 'DROPPED' ? 'dropped' : '');
    robot.gripperState = {
        opening: opening,
        targetOpening: gripperOpening,
        force: gripForce,
        friction: fingerFriction,
        objectMass: objectMass,
        leftContact: left.contact,
        rightContact: right.contact,
        slipDistance: slipDistance,
        state: graspState
    };
}

function quaternionAngle(a, b) {
    return 2 * Math.acos(BABYLON.Scalar.Clamp(
        Math.abs(BABYLON.Quaternion.Dot(a, b)), 0, 1)) / DEG;
}

function formatVector(vector) {
    return [vector.x, vector.y, vector.z].map(function (value) {
        return value.toFixed(2);
    }).join(' / ') + ' m';
}

// Solves the IK for targetPose and starts a joint move to the solution. The
// previous solution is the seed, so solving the same pose again changes nothing.
function solveTarget(force, seedAngles) {
    const seed = seedAngles || robot.joints.map(function (joint) { return joint.target; });
    if (force) {
        manualGoal = true;
    }
    const result = InverseKinematics.solve(seed, targetPose, JOINT_SPECS, {
        maxIterations: force ? 120 : 36,
        damping: 0.08,
        maxStepDegrees: 5,
        positionTolerance: 0.0005,
        orientationTolerance: 0.05 * DEG
    });
    if (!result.angles.every(Number.isFinite) || !result.withinLimits) {
        throw new Error('IK produced invalid joint values.');
    }
    ikResult = result;
    robot.joints.forEach(function (joint, index) { joint.target = result.angles[index]; });
    const heading = motion && !motion.linear && !motion.task ? motion.to : commandAngles();
    if (result.angles.some(function (angle, index) {
        return Math.abs(angle - heading[index]) > 0.01;
    })) {
        startJointMove(result.angles, false);
    }
    syncTargetControls();
    return result;
}

function readTargetControls() {
    const position = new BABYLON.Vector3(
        Number(document.getElementById('target-x').value),
        Number(document.getElementById('target-y').value),
        Number(document.getElementById('target-z').value));
    if (!position.asArray().every(Number.isFinite)) {
        throw new Error('Target position must contain finite numbers.');
    }
    const pitch = Number(document.getElementById('target-pitch').value) * DEG;
    const yaw = Number(document.getElementById('target-yaw').value) * DEG;
    const roll = Number(document.getElementById('target-roll').value) * DEG;
    targetPose = {
        position: position,
        rotation: BABYLON.Quaternion.FromEulerAngles(pitch, yaw, roll)
    };
    document.getElementById('pose').value = '';
    solveTarget(true);
    updateReadouts();
}

function syncTargetPoseControls() {
    const euler = targetPose.rotation.toEulerAngles();
    document.getElementById('target-x').value = targetPose.position.x.toFixed(3);
    document.getElementById('target-y').value = targetPose.position.y.toFixed(3);
    document.getElementById('target-z').value = targetPose.position.z.toFixed(3);
    document.getElementById('target-pitch').value = (euler.x / DEG).toFixed(1);
    document.getElementById('target-yaw').value = (euler.y / DEG).toFixed(1);
    document.getElementById('target-roll').value = (euler.z / DEG).toFixed(1);
}

function setTargetFromAngles(angles, syncControls) {
    const pose = RobotKinematics.forward(angles);
    targetPose = { position: pose.position.clone(), rotation: pose.rotation.clone() };
    if (syncControls !== false) {
        syncTargetPoseControls();
    }
}

function applyPose(name) {
    const pose = POSES[name];
    if (!pose) {
        throw new Error('Unknown pose preset: ' + name);
    }
    setDemo(false);
    setTargetFromAngles(pose);
    document.getElementById('pose').value = name;
    solveTarget(true, pose);
}

function setDemo(enabled) {
    autoDemo = enabled;
    manualGoal = false;
    demoTime = 0;
    forceRamp = null;
    if (enabled) {
        // On a fresh scene the loop starts directly; later the arm first
        // returns to the pedestal.
        demoSteps = physicsTicks === 0 ? DEMO_LOOP : returnSteps();
        demoStep = -1;
    }
    document.getElementById('demo').checked = enabled;
    document.getElementById('pose').disabled = enabled;
    document.getElementById('solve').disabled = enabled;
    for (const id of ['target-x', 'target-y', 'target-z', 'target-pitch', 'target-yaw', 'target-roll']) {
        document.getElementById(id).disabled = enabled;
    }
    for (const id of ['opening', 'grip-force', 'friction', 'object-mass']) {
        document.getElementById(id).disabled = enabled;
    }
    document.getElementById('open-gripper').disabled = enabled;
    document.getElementById('close-gripper').disabled = enabled;
}

function setPhysicsShapes(visible) {
    for (const aggregate of robot.aggregates) {
        if (visible) {
            physicsViewer.showBody(aggregate.body);
        } else {
            physicsViewer.hideBody(aggregate.body);
        }
    }
}

function resetSimulation() {
    fkTrail.dispose();
    physicsViewer.dispose();
    robot.constraints.forEach(function (constraint) { constraint.dispose(); });
    robot.aggregates.forEach(function (aggregate) { aggregate.dispose(); });
    scene.dispose();
    demoTime = 0;
    autoDemo = false;
    physicsTicks = 0;
    motion = null;
    motionRate = 1;
    manualGoal = false;
    lastToolPosition = null;
    toolSpeed = 0;
    demoSteps = DEMO_LOOP;
    demoStep = -1;
    demoStepElapsed = 0;
    demoMoveDone = true;
    demoCycles = 0;
    forceRamp = null;
    gripperOpening = 0.20;
    gripperCommand = GRIPPER_INITIAL_OPENING;
    gripperRate = 0;
    gripperCenter = 0;
    gripForce = 35;
    fingerFriction = 1.0;
    objectMass = 1.0;
    graspState = 'SEARCHING';
    everGrasped = false;
    graspAnchorLocal = null;
    lastObjectLocal = null;
    smoothSlipSpeed = 0;
    scene = createScene();
    syncControls();
}

function syncTargetControls() {
    for (const joint of robot.joints) {
        const name = joint.spec.name;
        document.getElementById(name + '-target').value = joint.target;
        document.getElementById(name + '-target-value').textContent = joint.target.toFixed(1) + ' deg';
    }
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    document.getElementById('axes').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('target-axes').checked = true;
    document.getElementById('trail').checked = true;
    document.getElementById('pose').value = 'home';
    document.getElementById('continuous').checked = true;
    setDemo(true);
    setPhysicsShapes(true);
    syncGripperControls();
    document.getElementById('demo-stage').textContent = GRIPPER_STAGES[0];
    for (const joint of robot.joints) {
        const name = joint.spec.name;
        document.getElementById(name + '-torque').value = joint.torque;
        document.getElementById(name + '-torque-value').textContent = joint.torque + ' N m';
    }

    syncTargetControls();
    syncTargetPoseControls();
    updateReadouts();
}

function syncGripperControls() {
    gripperOpening = BABYLON.Scalar.Clamp(gripperOpening,
        GRIPPER_MIN_OPENING, GRIPPER_MAX_OPENING);
    gripForce = BABYLON.Scalar.Clamp(gripForce, 0, 80);
    fingerFriction = BABYLON.Scalar.Clamp(fingerFriction, 0.1, 1.5);
    objectMass = BABYLON.Scalar.Clamp(objectMass, 0.2, 5);
    document.getElementById('opening').value = gripperOpening;
    document.getElementById('opening-value').textContent =
        (gripperOpening * 1000).toFixed(0) + ' mm';
    document.getElementById('grip-force').value = gripForce;
    document.getElementById('grip-force-value').textContent = gripForce.toFixed(0) + ' N';
    document.getElementById('friction').value = fingerFriction;
    document.getElementById('friction-value').textContent = fingerFriction.toFixed(2);
    document.getElementById('object-mass').value = objectMass;
    document.getElementById('object-mass-value').textContent = objectMass.toFixed(1) + ' kg';
    if (robot && robot.gripper) {
        setBodyMass(robot.gripper.objectAggregate.body, objectMass);
        robot.gripper.fingerAggregates.forEach(function (aggregate) {
            aggregate.shape.material = {
                friction: fingerFriction,
                staticFriction: fingerFriction,
                restitution: 0
            };
        });
    }
}

function setupControls() {
    const container = document.getElementById('joints');
    for (const spec of JOINT_SPECS) {
        const section = document.createElement('section');
        section.className = 'joint';
        section.innerHTML = '<h2 style="color:' + spec.color + '">' + spec.name + ' / ' + spec.label + '</h2>' +
            '<label for="' + spec.name + '-target">' + spec.name + ' IK solution angle' +
            '<output id="' + spec.name + '-target-value"></output></label>' +
            '<input id="' + spec.name + '-target" type="range" min="' + spec.min + '" max="' + spec.max + '" step="1" disabled>' +
            '<div class="reading">Current angle <output id="' + spec.name + '-current"></output></div>' +
            '<label for="' + spec.name + '-torque">' + spec.name + ' max torque' +
            '<output id="' + spec.name + '-torque-value"></output></label>' +
            '<input id="' + spec.name + '-torque" type="range" min="0" max="300" step="1">';
        container.appendChild(section);
        document.getElementById(spec.name + '-torque').addEventListener('input', function (event) {
            const joint = robot.joints.find(function (entry) { return entry.spec.name === spec.name; });
            joint.torque = Number(event.target.value);
            joint.constraint.setAxisMotorMaxForce(joint.motorAxis, joint.torque);
            document.getElementById(spec.name + '-torque-value').textContent = joint.torque + ' N m';
        });
    }
    document.getElementById('pose').addEventListener('change', function (event) {
        if (event.target.value) {
            applyPose(event.target.value);
        }
    });
    document.getElementById('gravity').addEventListener('change', function (event) {
        scene.getPhysicsEngine().setGravity(new BABYLON.Vector3(0, event.target.checked ? -9.81 : 0, 0));
    });
    document.getElementById('demo').addEventListener('change', function (event) { setDemo(event.target.checked); });
    document.getElementById('axes').addEventListener('change', function (event) {
        robot.axes.forEach(function (axis) { axis.setEnabled(event.target.checked); });
    });
    document.getElementById('shapes').addEventListener('change', function (event) { setPhysicsShapes(event.target.checked); });
    document.getElementById('target-axes').addEventListener('change', function (event) {
        targetAxes.setEnabled(event.target.checked);
    });
    document.getElementById('trail').addEventListener('change', function (event) {
        fkTrail.setEnabled(event.target.checked);
    });
    document.getElementById('reset').addEventListener('click', resetSimulation);
    document.getElementById('solve').addEventListener('click', function () { solveTarget(true); updateReadouts(); });
    for (const id of ['target-x', 'target-y', 'target-z', 'target-pitch', 'target-yaw', 'target-roll']) {
        document.getElementById(id).addEventListener('change', readTargetControls);
    }
    document.getElementById('opening').addEventListener('input', function (event) {
        gripperOpening = Number(event.target.value);
        syncGripperControls();
    });
    document.getElementById('grip-force').addEventListener('input', function (event) {
        gripForce = Number(event.target.value);
        syncGripperControls();
    });
    document.getElementById('friction').addEventListener('input', function (event) {
        fingerFriction = Number(event.target.value);
        syncGripperControls();
    });
    document.getElementById('object-mass').addEventListener('input', function (event) {
        objectMass = Number(event.target.value);
        syncGripperControls();
    });
    document.getElementById('open-gripper').addEventListener('click', function () {
        gripperOpening = GRIPPER_MAX_OPENING;
        syncGripperControls();
    });
    document.getElementById('close-gripper').addEventListener('click', function () {
        gripperOpening = GRIPPER_MIN_OPENING;
        syncGripperControls();
    });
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
