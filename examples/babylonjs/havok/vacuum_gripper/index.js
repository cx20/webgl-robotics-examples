const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const JOINT_SPECS = [
    { name: 'J1', label: 'Base yaw', min: -150, max: 150, home: 0, torque: 160, speed: 45, color: '#387ace', axis: 'y' },
    { name: 'J2', label: 'Shoulder pitch', min: -80, max: 80, home: -25, torque: 320, speed: 40, color: '#e89538', axis: 'z' },
    { name: 'J3', label: 'Elbow pitch', min: -135, max: 135, home: 60, torque: 300, speed: 45, color: '#20a69a', axis: 'z' },
    { name: 'J4', label: 'Wrist yaw', min: -170, max: 170, home: 20, torque: 60, speed: 60, color: '#7356c5', axis: 'y' },
    { name: 'J5', label: 'Wrist pitch', min: -120, max: 120, home: 25, torque: 80, speed: 60, color: '#d14f7f', axis: 'z' },
    { name: 'J6', label: 'Wrist roll', min: -170, max: 170, home: 0, torque: 30, speed: 75, color: '#c77f16', axis: 'y' }
];
const POSES = {
    home: [0, -25, 60, 20, 25, 0],
    ready: [0, -55, 105, 0, 35, 0],
    horizontal: [35, 0, 0, 0, 0, 0],
    folded: [-75, -70, 130, 90, -100, 135]
};
const CUP_DIAMETER = 0.08;
const CUP_HEIGHT = 0.06;
const CUP_CONTACT_OFFSET = 0.15;
const VACUUM_PRESSURE_MIN = 0;
const VACUUM_PRESSURE_MAX = 15;
const VACUUM_SEAL_GAP = 0.025;
const VACUUM_SEAL_TILT = 10 * DEG;
const CONTACT_HOLD_TICKS = 4;

// Task layout in cylindrical coordinates around the base axis. The cup points
// straight down in every task pose.
const TRAY_HEIGHT = 0.80;
const TASK_RADIUS = 1.15;
const TASK_YAW = 35;
const LIFT_HEIGHT = 0.35;
const RELEASE_CLEARANCE = 0.006;
const OBJECT_HEIGHT = 0.24;
// Cup tilt of the off-angle scenario (deg); too much to seal.
const OFF_ANGLE_TILT = 12;
// Height of the tool point (the cup centre) with the cup resting on an object
// that stands on a tray.
const PICK_TOOL_HEIGHT = TRAY_HEIGHT + OBJECT_HEIGHT / 2 + CUP_CONTACT_OFFSET;

// Joint angles that hold the tool point at the given yaw, radius and height
// with the cup pointing straight down, or tilted outward by `tiltDegrees`
// (closed form for the planar shoulder / elbow pair; the wrist pitch sets the
// tool direction).
function graspJoints(yawDegrees, toolHeight, tiltDegrees) {
    const links = RobotKinematics.linkOffsets;
    const upper = links[1].y;
    const forearm = links[2].y + links[3].y;
    const hand = links[4].y + links[5].y;
    const pitch = (180 - (tiltDegrees || 0)) * DEG;
    const radius = TASK_RADIUS - hand * Math.sin(pitch);
    const height = toolHeight - hand * Math.cos(pitch) -
        (RobotKinematics.base.y + links[0].y);
    const cosine = (radius * radius + height * height -
        upper * upper - forearm * forearm) / (2 * upper * forearm);
    const elbow = Math.acos(Math.max(-1, Math.min(1, cosine)));
    const shoulder = Math.atan2(radius, height) -
        Math.atan2(forearm * Math.sin(elbow), upper + forearm * Math.cos(elbow));
    return [yawDegrees, shoulder / DEG, elbow / DEG, 0, (pitch - shoulder - elbow) / DEG, 90];
}

const PICK_JOINTS = graspJoints(-TASK_YAW, PICK_TOOL_HEIGHT);
const CARRY_PICK_JOINTS = graspJoints(-TASK_YAW, PICK_TOOL_HEIGHT + LIFT_HEIGHT);
const CARRY_PLACE_JOINTS = graspJoints(TASK_YAW, PICK_TOOL_HEIGHT + LIFT_HEIGHT);
const PLACE_JOINTS = graspJoints(TASK_YAW, PICK_TOOL_HEIGHT + RELEASE_CLEARANCE);
const PLACE_REST_JOINTS = graspJoints(TASK_YAW, PICK_TOOL_HEIGHT);
// Off-angle approach: the cup is tilted and its lower rim just touches the
// object, so there is contact but the faces are not parallel.
const OFF_ANGLE_PICK_JOINTS = graspJoints(-TASK_YAW,
    TRAY_HEIGHT + OBJECT_HEIGHT - 0.0005 +
    CUP_DIAMETER / 2 * Math.sin(OFF_ANGLE_TILT * DEG) +
    CUP_HEIGHT / 2 * Math.cos(OFF_ANGLE_TILT * DEG), OFF_ANGLE_TILT);

// The arm starts on the object: flat, or tilted in the off-angle scenario.
function initialTaskJoints() {
    return scenario === 'off-angle' ? OFF_ANGLE_PICK_JOINTS : PICK_JOINTS;
}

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
// Time to stop on / accelerate along a task move when it is paused / resumed.
// Slow enough that the payload does not swing on the small cup.
const PAUSE_RAMP_SECONDS = 0.8;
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
let motion = null;
let motionRate = 1;
let taskMotion = null;
let trackingLost = false;
// True once the user has set a target by hand; continuous tracking then keeps
// solving for it. Pausing the task does not count, so the arm simply stops.
let manualGoal = false;
let lastToolPosition = null;
let toolSpeed = 0;
let objectMass = 1.0;
let vacuumEnabled = false;
let vacuumPressureKPa = 5;
let sealEfficiency = 0.95;
let effectiveEfficiency = 0.95;
let suctionState = 'SEARCHING';
let suctionForce = 0;
let cupContact = false;
let everAttached = false;
let leakStartTime = 0;
let task;
let pickPose;
let pickObjectPose;
let placeObjectPose;
let pickStation;
let placeStation;
let scenario = 'normal';
let suctionArrow;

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
    const initialJoints = initialTaskJoints();
    const homeFK = RobotKinematics.forward(initialJoints);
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
    const cupCenter = toolEnd.add(rotate(new BABYLON.Vector3(0, 0.16, 0), rotations[5]));
    const cup = link('vacuum-cup', {
        diameter: CUP_DIAMETER, height: CUP_HEIGHT, tessellation: 48
    }, cupCenter, rotations[5], 0.35, '#1f9d8a', BABYLON.PhysicsShapeType.CYLINDER);
    const bellows = BABYLON.MeshBuilder.CreateCylinder('vacuum-bellows', {
        diameter: 0.13, height: 0.14, tessellation: 32
    }, currentScene);
    bellows.parent = cup;
    bellows.position.y = -0.10;
    bellows.material = material('vacuum-bellows-material', '#64748b', currentScene);
    bellows.isPickable = false;
    shadow.addShadowCaster(bellows);
    const sealRing = BABYLON.MeshBuilder.CreateTorus('vacuum-seal-ring', {
        diameter: CUP_DIAMETER - 0.008, thickness: 0.007, tessellation: 48
    }, currentScene);
    sealRing.parent = cup;
    sealRing.rotation.x = Math.PI / 2;
    sealRing.position.y = CUP_HEIGHT / 2 + 0.004;
    sealRing.material = material('vacuum-seal-material', '#f59e0b', currentScene);
    sealRing.isPickable = false;
    // The object always stands flat on the pick tray, whatever the arm pose.
    const objectPose = vacuumObjectPose(RobotKinematics.forward(PICK_JOINTS));
    const object = link('grasp-object', { width: 0.36, height: OBJECT_HEIGHT, depth: 0.30 },
        objectPose.position, objectPose.rotation, objectMass, '#d64b4b',
        BABYLON.PhysicsShapeType.BOX);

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
            target: initialJoints[index], command: initialJoints[index],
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
    const cupFixed = new BABYLON.LockConstraint(localPoint(tool, cupCenter),
        localPoint(cup, cupCenter), BABYLON.Axis.X, BABYLON.Axis.X, currentScene);
    tool.physicsBody.addConstraint(cup.physicsBody, cupFixed);
    cupFixed.isCollisionsEnabled = false;
    constraints.push(cupFixed);

    const objectAggregate = aggregates.find(function (aggregate) {
        return aggregate.transformNode === object;
    });
    const cupAggregate = aggregates.find(function (aggregate) {
        return aggregate.transformNode === cup;
    });
    objectAggregate.shape.filterMembershipMask = 4;
    objectAggregate.shape.filterCollideMask = 1 | 2 | 8;
    cupAggregate.shape.filterMembershipMask = 8;
    cupAggregate.shape.filterCollideMask = 2 | 4;
    cupAggregate.shape.material = { friction: 0.9, staticFriction: 0.9, restitution: 0 };
    objectAggregate.shape.material = { friction: 1.0, staticFriction: 1.0, restitution: 0 };
    // Started and continued contact events refresh a tick stamp. The contact
    // flag is derived from it once per physics step, with a short hold so
    // that solver noise cannot make it chatter.
    const vacuum = {
        cup, cupAggregate, bellows, sealRing, object, objectAggregate,
        lastContactTick: -100000, lastPlaceTick: -100000, objectOnPlace: false
    };
    cupAggregate.body.setCollisionCallbackEnabled(true);
    cupAggregate.body.getCollisionObservable().add(function (event) {
        if (event.collidedAgainst === objectAggregate.body) {
            vacuum.lastContactTick = physicsTicks;
        }
    });
    return { joints, aggregates, constraints, axes, tool, vacuum };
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
        5.4, new BABYLON.Vector3(0, 1.15, 0), currentScene);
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
    suctionArrow = BABYLON.MeshBuilder.CreateCylinder('suction-force-arrow', {
        diameter: 0.018, height: 1, tessellation: 12
    }, currentScene);
    suctionArrow.material = material('suction-force-material', '#10b981', currentScene);
    suctionArrow.rotationQuaternion = BABYLON.Quaternion.Identity();
    suctionArrow.isPickable = false;
    pickPose = RobotKinematics.forward(PICK_JOINTS);
    pickObjectPose = vacuumObjectPose(pickPose);
    placeObjectPose = vacuumObjectPose(RobotKinematics.forward(PLACE_REST_JOINTS));
    function station(name, pose, color) {
        const top = TRAY_HEIGHT;
        const base = BABYLON.MeshBuilder.CreateBox(name,
            { width: 0.72, height: top, depth: 0.72 }, currentScene);
        base.position.set(pose.position.x, top / 2, pose.position.z);
        base.material = material(name + '-material', color, currentScene);
        base.receiveShadows = true;
        const aggregate = hullAggregate(base, BABYLON.PhysicsShapeType.BOX,
            { mass: 0, friction: 0.9, restitution: 0 }, currentScene);
        aggregate.shape.filterMembershipMask = 2;
        aggregate.shape.filterCollideMask = 4 | 8;
        const ring = BABYLON.MeshBuilder.CreateTorus(name + '-ring',
            { diameter: 0.48, thickness: 0.018, tessellation: 32 }, currentScene);
        ring.position.set(pose.position.x, top + 0.006, pose.position.z);
        ring.material = material(name + '-ring-material', color, currentScene);
        ring.isPickable = false;
        return aggregate;
    }
    pickStation = station('pick-tray', pickObjectPose, '#35a76f');
    placeStation = station('place-tray', placeObjectPose, '#397fd1');
    robot.vacuum.objectAggregate.body.setCollisionCallbackEnabled(true);
    robot.vacuum.objectAggregate.body.getCollisionObservable().add(function (event) {
        if (event.collidedAgainst === placeStation.body) {
            robot.vacuum.lastPlaceTick = physicsTicks;
        }
    });
    targetPose = RobotKinematics.forward(JOINT_SPECS.map(function (spec) { return spec.home; }));
    ikResult = null;
    physicsTicks = 0;
    robot.aggregates.push(groundAggregate, pickStation, placeStation);
    task = new VacuumGripperTask({ enter: enterTaskState });
    task.reset(scenario);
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
    // A paused task move slows to a stop on its path instead of freezing.
    const hold = Boolean(motion && motion.task && (!autoDemo || task.paused));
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
            if (motion.task && taskMotion) {
                taskMotion.done = true;
            }
            motion = null;
        }
    }
    robot.joints.forEach(function (joint, index) {
        joint.commandRate = (joint.command - previous[index]) / dt;
    });
}

function updateMotors(dt) {
    if (autoDemo) {
        demoTime += dt;
    }
    cupContact = physicsTicks - robot.vacuum.lastContactTick <= CONTACT_HOLD_TICKS;
    robot.vacuum.objectOnPlace =
        physicsTicks - robot.vacuum.lastPlaceTick <= CONTACT_HOLD_TICKS;
    updateVacuumForce();
    const toolPosition = physicalToolPosition();
    toolSpeed = lastToolPosition
        ? BABYLON.Vector3.Distance(toolPosition, lastToolPosition) / dt : 0;
    lastToolPosition = toolPosition;
    if (task && (autoDemo || !task.paused)) {
        task.update(dt, getTaskContext());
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
}

function getVacuumMetrics() {
    const vacuum = robot.vacuum;
    vacuum.cup.computeWorldMatrix(true);
    vacuum.object.computeWorldMatrix(true);
    const cupAxis = rotate(BABYLON.Axis.Y, vacuum.cup.rotationQuaternion).normalize();
    const objectAxis = rotate(BABYLON.Axis.Y, vacuum.object.rotationQuaternion).normalize();
    const cupFace = vacuum.cup.position.add(cupAxis.scale(CUP_HEIGHT / 2));
    const objectFace = vacuum.object.position.subtract(objectAxis.scale(OBJECT_HEIGHT / 2));
    const faceDelta = objectFace.subtract(cupFace);
    const gap = faceDelta.dot(cupAxis);
    const lateral = faceDelta.subtract(cupAxis.scale(gap)).length();
    const alignment = Math.acos(BABYLON.Scalar.Clamp(cupAxis.dot(objectAxis), -1, 1));
    const area = Math.PI * Math.pow(CUP_DIAMETER / 2, 2);
    const maxForce = vacuumPressureKPa * 1000 * area * effectiveEfficiency;
    const weight = objectMass * 9.81;
    const sealEligible = cupContact && Math.abs(gap) < VACUUM_SEAL_GAP &&
        lateral < 0.06 && alignment < VACUUM_SEAL_TILT;
    const retaining = everAttached && vacuumEnabled && Math.abs(gap) < 0.18 &&
        lateral < 0.18 && alignment < 45 * DEG && maxForce > weight * 1.05;
    const attached = vacuumEnabled && maxForce > weight * 1.05 &&
        (sealEligible || retaining);
    return {
        gap: gap,
        lateral: lateral,
        alignment: alignment,
        area: area,
        maxForce: maxForce,
        weight: weight,
        sealEligible: sealEligible,
        attached: attached,
        cupFace: cupFace,
        pullDirection: vacuum.cup.position.subtract(vacuum.object.position).normalize()
    };
}

function updateVacuumForce() {
    if (scenario === 'leaky' && ['LIFT', 'TRANSFER', 'DESCEND'].includes(task ? task.state : '')) {
        effectiveEfficiency = Math.max(0.12,
            sealEfficiency - Math.max(0, task.elapsed - leakStartTime) * 0.35);
    } else {
        effectiveEfficiency = sealEfficiency;
    }
    const metrics = getVacuumMetrics();
    suctionForce = 0;
    if (metrics.attached) {
        const desiredForce = metrics.weight + objectMass * 6 +
            Math.abs(metrics.gap) * 500 + metrics.lateral * 400;
        suctionForce = Math.min(metrics.maxForce, desiredForce);
        const pull = metrics.pullDirection.scale(suctionForce);
        robot.vacuum.objectAggregate.body.applyForce(pull, robot.vacuum.object.position);
        // The cup takes the opposite force, so the arm carries the payload.
        robot.vacuum.cupAggregate.body.applyForce(pull.scale(-1), robot.vacuum.cup.position);
    }
    if (metrics.attached) {
        everAttached = true;
    }
}

function physicalToolPosition() {
    robot.tool.computeWorldMatrix(true);
    return robot.tool.getAbsolutePosition().add(
        rotate(new BABYLON.Vector3(0, 0.08, 0), robot.tool.rotationQuaternion));
}

function getTaskContext() {
    const physicalPosition = physicalToolPosition();
    const positionError = BABYLON.Vector3.Distance(targetPose.position, physicalPosition);
    const orientationError = quaternionAngle(targetPose.rotation, robot.tool.rotationQuaternion);
    const vacuum = robot.vacuum;
    const metrics = getVacuumMetrics();
    const objectVelocity = vacuum.objectAggregate.body.getLinearVelocity();
    vacuum.object.computeWorldMatrix(true);
    const objectBottom = vacuum.object.getBoundingInfo().boundingBox.minimumWorld.y;
    const objectAtPlace = vacuum.objectOnPlace &&
        BABYLON.Vector2.Distance(
            new BABYLON.Vector2(vacuum.object.position.x, vacuum.object.position.z),
            new BABYLON.Vector2(placeObjectPose.position.x, placeObjectPose.position.z)) < 0.05 &&
        Math.abs(objectBottom - TRAY_HEIGHT) < 0.02 &&
        objectVelocity.length() < 0.05;
    return {
        positionError: positionError,
        orientationError: orientationError,
        toolSpeed: toolSpeed,
        motionDone: !taskMotion || taskMotion.done,
        sealEligible: metrics.sealEligible,
        attached: metrics.attached,
        objectAbovePick: vacuum.object.position.y > pickObjectPose.position.y + 0.22,
        objectAtPlace: objectAtPlace
    };
}

function vacuumObjectPose(toolPose) {
    return {
        position: toolPose.position.add(
            rotate(new BABYLON.Vector3(0, CUP_CONTACT_OFFSET, 0), toolPose.rotation)),
        rotation: toolPose.rotation.clone()
    };
}

// Sends the arm to a task pose given by its joint angles: a joint move, or a
// straight tool line when `linear` is set. The angles are the IK solution of
// the pose, so the diagnostics show a converged result.
function setTaskMove(angles, linear, speed) {
    setTargetFromAngles(angles);
    ikResult = InverseKinematics.solve(angles, targetPose, JOINT_SPECS, TRACKING_IK);
    robot.joints.forEach(function (joint, index) { joint.target = angles[index]; });
    syncTargetControls();
    taskMotion = { angles: angles.slice(), linear: Boolean(linear), speed: speed, done: false };
    if (linear) {
        startLinearMove(targetPose, speed || LINEAR_SPEED, true);
    } else {
        startJointMove(angles, true);
    }
}

// Continues the task move after a pause. If a manual move took the arm away
// in the meantime, it returns with a joint move.
function resumeTaskMotion() {
    if (!taskMotion || motion && motion.task) {
        return;
    }
    const displaced = robot.joints.some(function (joint, index) {
        return Math.abs(joint.command - taskMotion.angles[index]) > 0.01;
    });
    if (!taskMotion.done || displaced) {
        setTaskMove(taskMotion.angles, false);
    }
}

function enterTaskState(state) {
    if (state === 'HOME') {
        setTaskMove(initialTaskJoints(), false);
        vacuumEnabled = false;
    } else if (state === 'CONTACT') {
        vacuumEnabled = false;
    } else if (state === 'VACUUM_ON') {
        vacuumEnabled = true;
    } else if (state === 'LIFT') {
        setTaskMove(CARRY_PICK_JOINTS, true);
        vacuumEnabled = true;
        if (scenario === 'leaky') {
            leakStartTime = task.elapsed;
        }
    } else if (state === 'TRANSFER') {
        setTaskMove(CARRY_PLACE_JOINTS, false);
        vacuumEnabled = true;
    } else if (state === 'DESCEND') {
        setTaskMove(PLACE_JOINTS, true);
        vacuumEnabled = true;
    } else if (state === 'VACUUM_OFF') {
        vacuumEnabled = false;
    } else if (state === 'RETREAT') {
        setTaskMove(CARRY_PLACE_JOINTS, true);
        vacuumEnabled = false;
    }
    if (scenario === 'heavy') {
        objectMass = 4;
    }
    document.getElementById('task-state').textContent = state;
    syncVacuumControls();
    if (document.getElementById('J1-current')) {
        updateReadouts();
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
    updateVacuumReadouts();
}

function alignFromYAxis(direction) {
    const axis = BABYLON.Axis.Y.cross(direction);
    if (axis.lengthSquared() < 0.000001) {
        return direction.y < 0
            ? BABYLON.Quaternion.RotationAxis(BABYLON.Axis.X, Math.PI)
            : BABYLON.Quaternion.Identity();
    }
    return BABYLON.Quaternion.RotationAxis(
        axis.normalize(), Math.acos(BABYLON.Scalar.Clamp(BABYLON.Axis.Y.dot(direction), -1, 1)));
}

function updateVacuumReadouts() {
    const metrics = getVacuumMetrics();
    if (metrics.attached) {
        suctionState = 'SEALED';
    } else if (robot.vacuum.objectOnPlace && !vacuumEnabled) {
        suctionState = 'PLACED';
    } else if (vacuumEnabled && metrics.sealEligible) {
        suctionState = effectiveEfficiency < sealEfficiency * 0.6 ? 'LEAKING' : 'INSUFFICIENT';
    } else if (everAttached && vacuumEnabled) {
        suctionState = robot.vacuum.object.position.y < 0.25 ? 'DROPPED' : 'LOST SEAL';
    } else {
        suctionState = 'SEARCHING';
    }
    document.getElementById('vacuum-pressure-reading').textContent =
        vacuumPressureKPa.toFixed(1) + ' kPa';
    document.getElementById('cup-contact').textContent =
        cupContact ? 'contact' : 'none';
    document.getElementById('seal-gap').textContent =
        (metrics.gap * 1000).toFixed(1) + ' mm / ' + (metrics.alignment / DEG).toFixed(1) + ' deg';
    document.getElementById('suction-force').textContent =
        metrics.maxForce.toFixed(1) + ' N / ' + suctionForce.toFixed(1) + ' N';
    document.getElementById('force-margin').textContent =
        (metrics.maxForce - metrics.weight).toFixed(1) + ' N';
    document.getElementById('seal-efficiency-reading').textContent =
        (effectiveEfficiency * 100).toFixed(0) + ' %';
    const state = document.getElementById('suction-state');
    state.textContent = suctionState;
    state.className = metrics.attached || suctionState === 'PLACED' ? 'sealed' :
        (suctionState === 'SEARCHING' ? '' : 'warning');
    robot.vacuum.sealRing.material.diffuseColor = metrics.attached
        ? BABYLON.Color3.FromHexString('#10b981')
        : BABYLON.Color3.FromHexString(vacuumEnabled ? '#ef4444' : '#f59e0b');
    const arrowDirection = metrics.pullDirection.scale(-1);
    const arrowLength = suctionForce > 0 ? 0.15 + suctionForce / metrics.maxForce * 0.35 : 0.15;
    suctionArrow.position.copyFrom(metrics.cupFace.add(
        arrowDirection.scale(arrowLength / 2)));
    suctionArrow.scaling.y = arrowLength;
    suctionArrow.rotationQuaternion.copyFrom(alignFromYAxis(arrowDirection));
    suctionArrow.setEnabled(document.getElementById('force-arrow').checked && suctionForce > 0);
    robot.vacuumState = {
        pressureKPa: vacuumPressureKPa,
        cupDiameter: CUP_DIAMETER,
        sealEfficiency: effectiveEfficiency,
        maxForce: metrics.maxForce,
        appliedForce: suctionForce,
        weight: metrics.weight,
        sealGap: metrics.gap,
        sealTilt: metrics.alignment / DEG,
        contact: cupContact,
        attached: metrics.attached,
        state: suctionState
    };
    if (task) {
        document.getElementById('task-state').textContent = task.state;
        document.getElementById('cycle-time').textContent = task.elapsed.toFixed(1) + ' s';
        document.getElementById('task-counts').textContent =
            task.successes + ' / ' + task.failures;
        document.getElementById('task-failure').textContent = task.lastFailure || '--';
    }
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
    document.getElementById('demo').checked = enabled;
    document.getElementById('pose').disabled = enabled;
    document.getElementById('solve').disabled = enabled;
    for (const id of ['target-x', 'target-y', 'target-z', 'target-pitch', 'target-yaw', 'target-roll']) {
        document.getElementById(id).disabled = enabled;
    }
    for (const id of ['vacuum-enabled', 'vacuum-pressure', 'seal-efficiency', 'object-mass']) {
        document.getElementById(id).disabled = enabled;
    }
    if (task) {
        if (enabled) {
            task.start();
            resumeTaskMotion();
        } else {
            task.pause();
        }
    }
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
    taskMotion = null;
    trackingLost = false;
    manualGoal = false;
    lastToolPosition = null;
    toolSpeed = 0;
    objectMass = scenario === 'heavy' ? 4 : 1;
    vacuumPressureKPa = scenario === 'low-pressure' ? 1.2 : 5;
    sealEfficiency = 0.95;
    effectiveEfficiency = sealEfficiency;
    vacuumEnabled = false;
    suctionState = 'SEARCHING';
    suctionForce = 0;
    cupContact = false;
    everAttached = false;
    leakStartTime = 0;
    scene = createScene();
    syncControls();
}

function syncTargetControls() {
    for (const joint of robot.joints) {
        const name = joint.spec.name;
        if (!document.getElementById(name + '-target')) {
            continue;
        }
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
    document.getElementById('scenario').value = scenario;
    document.getElementById('continuous').checked = true;
    setDemo(true);
    setPhysicsShapes(true);
    syncVacuumControls();
    for (const joint of robot.joints) {
        const name = joint.spec.name;
        document.getElementById(name + '-torque').value = joint.torque;
        document.getElementById(name + '-torque-value').textContent = joint.torque + ' N m';
    }

    syncTargetControls();
    solveTarget(true);
    updateReadouts();
}

function syncVacuumControls() {
    vacuumPressureKPa = BABYLON.Scalar.Clamp(
        vacuumPressureKPa, VACUUM_PRESSURE_MIN, VACUUM_PRESSURE_MAX);
    sealEfficiency = BABYLON.Scalar.Clamp(sealEfficiency, 0.05, 1);
    objectMass = BABYLON.Scalar.Clamp(objectMass, 0.2, 5);
    document.getElementById('vacuum-enabled').checked = vacuumEnabled;
    document.getElementById('vacuum-pressure').value = vacuumPressureKPa;
    document.getElementById('vacuum-pressure-value').textContent =
        vacuumPressureKPa.toFixed(1) + ' kPa';
    document.getElementById('cup-diameter').textContent =
        (CUP_DIAMETER * 1000).toFixed(0) + ' mm';
    document.getElementById('seal-efficiency').value = sealEfficiency;
    document.getElementById('seal-efficiency-value').textContent =
        (sealEfficiency * 100).toFixed(0) + ' %';
    document.getElementById('object-mass').value = objectMass;
    document.getElementById('object-mass-value').textContent = objectMass.toFixed(1) + ' kg';
    if (robot && robot.vacuum) {
        setBodyMass(robot.vacuum.objectAggregate.body, objectMass);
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
            '<input id="' + spec.name + '-torque" type="range" min="0" max="400" step="1">';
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
    document.getElementById('vacuum-enabled').addEventListener('change', function (event) {
        vacuumEnabled = event.target.checked;
        syncVacuumControls();
    });
    document.getElementById('vacuum-pressure').addEventListener('input', function (event) {
        vacuumPressureKPa = Number(event.target.value);
        syncVacuumControls();
    });
    document.getElementById('seal-efficiency').addEventListener('input', function (event) {
        sealEfficiency = Number(event.target.value);
        syncVacuumControls();
    });
    document.getElementById('object-mass').addEventListener('input', function (event) {
        objectMass = Number(event.target.value);
        syncVacuumControls();
    });
    document.getElementById('scenario').addEventListener('change', function (event) {
        scenario = event.target.value;
        resetSimulation();
    });
    document.getElementById('start-task').addEventListener('click', function () {
        document.getElementById('demo').checked = true;
        setDemo(true);
        task.start();
    });
    document.getElementById('pause-task').addEventListener('click', function () {
        document.getElementById('demo').checked = false;
        setDemo(false);
    });
    document.getElementById('step-task').addEventListener('click', function () {
        task.step();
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
