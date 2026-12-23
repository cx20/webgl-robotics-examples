const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const GRAVITY = 9.81;
// The delta robot has the bodies, joints and shoulder servo of the Delta Robot sample.
const JOINT_TORQUE = 180;
const UPPER_MASS = 0.45;
const ROD_MASS = 0.09;
const PLATFORM_MASS = 0.9;
// Shoulder servo: velocity command = target rate + gain * angle error.
const JOINT_GAIN = 3;
const JOINT_MAX_SPEED = 12;
// The constraint's positive ANGULAR_X rotation is opposite to the shoulder
// angle convention used by DeltaKinematics.
const MOTOR_SIGN = -1;
const HOME_ANGLES = [
    DeltaKinematics.geometry.homeAngle,
    DeltaKinematics.geometry.homeAngle,
    DeltaKinematics.geometry.homeAngle
];
// The belt runs along +X under the robot, which stands on the origin.
const BELT = { start: -1.9, length: 3.2, top: 1.02, width: 0.5, thickness: 0.06 };
const BELT_END = BELT.start + BELT.length;
const BELT_ACCELERATION = 0.3;
// Slowest belt speed on offer.
const BELT_SPEED_MIN = 0.12;
// Distance between the transverse marks on the belt.
const MARK_PITCH = 0.2;
const FEED_X = BELT.start + 0.12;
const CAMERA_X = -1.05;
// From the centre of the platform down to the lip of the suction cup.
const TOOL_LENGTH = 0.16;
const BIN = { width: 0.36, depth: 0.26, rim: 1.06, floor: 0.80, capacity: 6 };
// Cell layout for the sorting controller. All platform positions lie well
// inside the workspace of the robot.
const LAYOUT = {
    ready: { x: -0.12, y: 1.42, z: 0 },
    windowStart: -0.30,
    // The window ends early enough for the tool to follow a fruit through
    // the grip and the start of the lift without leaving the workspace.
    windowEnd: 0.24,
    overrun: 0.04,
    cameraX: CAMERA_X,
    hover: 0.10,
    travelHeight: 1.42,
    graspHeight: function (diameter) { return BELT.top + FruitGrip.graspHeight(diameter) + TOOL_LENGTH; },
    bins: { apple: { x: -0.20, z: 0.40 }, orange: { x: 0.20, z: 0.40 }, lime: { x: 0, z: -0.40 } }
};
// `fruit` is the ball with flat faces, which touches the belt and the bins, and
// `core` the sphere inside it, which touches the cup and the other fruit. The
// links of the robot touch nothing.
const GROUP = { robot: 1, fruit: 2, cell: 4, core: 8 };
const CUP_FRICTION = 0.8;
const DEFAULTS = { scenario: 'normal', pitch: 0.4, robotSpeed: 1.2, seed: 20261129 };
const DEMO_STAGES = [
    { scenario: 'normal', seconds: 24,
        label: 'Stage 1: normal. The robot follows each fruit on the belt and sorts it by kind.' },
    { scenario: 'fast-belt', seconds: 18,
        label: 'Stage 2: fast belt. Fruit arrive faster than the robot can cycle, and some pass unsorted.' },
    { scenario: 'no-tracking', seconds: 16,
        label: 'Stage 3: no conveyor tracking. The cup arrives where the fruit was, not where it is.' },
    { scenario: 'weak-vacuum', seconds: 18,
        label: 'Stage 4: weak vacuum. The cup loses the heavier fruit when the tool accelerates.' }
];
let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let shadow;
let physicsViewer;
let materials;
// Fixed parts of the cell and the belt, the robot bodies, and the fruit.
let aggregates;
let robot;
let belt;
let ring;
let controller;
let feed;
let fruits;
let bins;
let suction;
let nextFruitId;
let stats;
let physicsTicks = 0;
let autoDemo = false;
let paused = false;
let shapesVisible = true;
let demoStage = 0;
let demoTicks = 0;
let scenario = DEFAULTS.scenario;
let beltSpeedTarget = 0.15;
let pitch = DEFAULTS.pitch;
let vacuum = 20;
let sinceFeed = 0;
let previousAngles = HOME_ANGLES.slice();
let commandReachable = true;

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
            // A canvas already bound to WebGPU cannot be rebound to WebGL.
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
    result.specularColor.set(0.15, 0.15, 0.15);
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

function alignFromYAxis(direction) {
    const normalized = direction.normalize();
    const axis = BABYLON.Axis.Y.cross(normalized);
    if (axis.lengthSquared() < 0.000001) {
        return normalized.y < 0
            ? BABYLON.Quaternion.RotationAxis(BABYLON.Axis.X, Math.PI)
            : BABYLON.Quaternion.Identity();
    }
    return BABYLON.Quaternion.RotationAxis(
        axis.normalize(),
        Math.acos(BABYLON.Scalar.Clamp(BABYLON.Axis.Y.dot(normalized), -1, 1)));
}

// A box mesh without physics, for frames and markers.
function decoration(name, dimensions, position, look, currentScene) {
    const mesh = BABYLON.MeshBuilder.CreateBox(name, dimensions, currentScene);
    mesh.position.copyFrom(position);
    mesh.material = look;
    mesh.isPickable = false;
    shadow.addShadowCaster(mesh);
    return mesh;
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

// A static box of the cell.
function fixture(name, dimensions, position, friction, look, currentScene) {
    const mesh = BABYLON.MeshBuilder.CreateBox(name, dimensions, currentScene);
    mesh.position.copyFrom(position);
    mesh.rotationQuaternion = BABYLON.Quaternion.Identity();
    mesh.material = look;
    mesh.receiveShadows = true;
    shadow.addShadowCaster(mesh);
    aggregates.push(hullAggregate(mesh, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: friction, restitution: 0 }, currentScene));
    aggregates[aggregates.length - 1].shape.filterMembershipMask = GROUP.cell;
    aggregates[aggregates.length - 1].shape.filterCollideMask = GROUP.fruit;
    return mesh;
}

// Robot links collide with nothing; the platform gets the lip of the cup later.
function robotLink(mesh, shape, mass, currentScene) {
    const aggregate = hullAggregate(mesh, shape,
        { mass: mass, friction: 0.5, restitution: 0 }, currentScene);
    aggregate.shape.filterMembershipMask = GROUP.robot;
    aggregate.shape.filterCollideMask = 0;
    if (mass > 0) {
        aggregate.body.setLinearDamping(0.08);
        aggregate.body.setAngularDamping(0.18);
        currentScene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(
            aggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
    }
    return aggregate;
}

function createRod(name, start, end, diameter, mass, look, currentScene) {
    const direction = end.subtract(start);
    const mesh = BABYLON.MeshBuilder.CreateCylinder(name, {
        diameter: diameter, height: direction.length(), tessellation: 24
    }, currentScene);
    mesh.position.copyFrom(start.add(end).scale(0.5));
    mesh.rotationQuaternion = alignFromYAxis(direction);
    mesh.material = look;
    shadow.addShadowCaster(mesh);
    return { mesh: mesh, aggregate: robotLink(mesh, BABYLON.PhysicsShapeType.CYLINDER, mass, currentScene) };
}

function createDeltaRobot(currentScene) {
    const links = [];
    const constraints = [];
    const joints = [];
    const rods = [];
    const A = BABYLON.PhysicsConstraintAxis;
    const base = BABYLON.MeshBuilder.CreateCylinder('delta-base', {
        diameter: 1.62, height: 0.12, tessellation: 64
    }, currentScene);
    base.position.set(0, DeltaKinematics.geometry.baseHeight + 0.10, 0);
    base.rotationQuaternion = BABYLON.Quaternion.Identity();
    base.material = materials.base;
    links.push(robotLink(base, BABYLON.PhysicsShapeType.CYLINDER, 0, currentScene));

    const pose = DeltaKinematics.forward(HOME_ANGLES);
    const platform = BABYLON.MeshBuilder.CreateCylinder('moving-platform', {
        diameter: 0.58, height: 0.08, tessellation: 48
    }, currentScene);
    platform.position.copyFrom(pose.position);
    platform.rotationQuaternion = BABYLON.Quaternion.Identity();
    platform.material = materials.platform;
    shadow.addShadowCaster(platform);
    const platformAggregate = robotLink(platform, BABYLON.PhysicsShapeType.CYLINDER, PLATFORM_MASS, currentScene);
    links.push(platformAggregate);

    for (let index = 0; index < 3; index++) {
        const shoulderPoint = DeltaKinematics.shoulder(index);
        const elbowPoint = pose.elbows[index];
        const upper = createRod('upper-arm-' + (index + 1), shoulderPoint, elbowPoint, 0.11,
            UPPER_MASS, materials.arm, currentScene);
        links.push(upper.aggregate);
        const axisWorld = DeltaKinematics.tangent(index);
        const limitA = MOTOR_SIGN * (DeltaKinematics.geometry.minAngle - HOME_ANGLES[index]) * DEG;
        const limitB = MOTOR_SIGN * (DeltaKinematics.geometry.maxAngle - HOME_ANGLES[index]) * DEG;
        const shoulderConstraint = new BABYLON.Physics6DoFConstraint({
            pivotA: localPoint(base, shoulderPoint),
            pivotB: localPoint(upper.mesh, shoulderPoint),
            axisA: axisWorld,
            axisB: rotate(axisWorld, upper.mesh.rotationQuaternion.conjugate()),
            perpAxisA: DeltaKinematics.radial(index),
            perpAxisB: rotate(DeltaKinematics.radial(index), upper.mesh.rotationQuaternion.conjugate()),
            collision: false
        }, [
            { axis: A.LINEAR_X, minLimit: 0, maxLimit: 0 },
            { axis: A.LINEAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.LINEAR_Z, minLimit: 0, maxLimit: 0 },
            // The constraint angle is zero in the home pose it is created in.
            { axis: A.ANGULAR_X, minLimit: Math.min(limitA, limitB), maxLimit: Math.max(limitA, limitB) },
            { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
        ], currentScene);
        base.physicsBody.addConstraint(upper.mesh.physicsBody, shoulderConstraint);
        shoulderConstraint.setAxisMotorType(A.ANGULAR_X, BABYLON.PhysicsConstraintMotorType.VELOCITY);
        shoulderConstraint.setAxisMotorMaxForce(A.ANGULAR_X, JOINT_TORQUE);
        shoulderConstraint.setAxisMotorTarget(A.ANGULAR_X, 0);
        constraints.push(shoulderConstraint);
        joints.push({ index: index, child: upper.mesh, constraint: shoulderConstraint,
            command: HOME_ANGLES[index] });

        for (const side of [-1, 1]) {
            const offset = DeltaKinematics.tangent(index).scale(side * DeltaKinematics.geometry.rodOffset);
            const upperPoint = elbowPoint.add(offset);
            const platformPoint = pose.platformAttachments[index].add(offset);
            const rod = createRod('lower-rod-' + (index + 1) + (side < 0 ? 'a' : 'b'),
                upperPoint, platformPoint, 0.045, ROD_MASS, materials.arm, currentScene);
            links.push(rod.aggregate);
            for (const [parent, child, pivot] of [[upper.mesh, rod.mesh, upperPoint], [rod.mesh, platform, platformPoint]]) {
                const ball = new BABYLON.BallAndSocketConstraint(
                    localPoint(parent, pivot), localPoint(child, pivot),
                    rotate(axisWorld, parent.rotationQuaternion.conjugate()),
                    rotate(axisWorld, child.rotationQuaternion.conjugate()), currentScene);
                parent.physicsBody.addConstraint(child.physicsBody, ball);
                ball.isCollisionsEnabled = false;
                constraints.push(ball);
            }
            rods.push({ index: index, side: side, mesh: rod.mesh,
                length: BABYLON.Vector3.Distance(upperPoint, platformPoint) });
        }
    }
    // The parallel rods keep the platform level; this guide removes the
    // remaining play of the simulated ball joints.
    const guide = new BABYLON.Physics6DoFConstraint({
        pivotA: BABYLON.Vector3.Zero(), pivotB: BABYLON.Vector3.Zero(),
        axisA: BABYLON.Axis.X, axisB: BABYLON.Axis.X,
        perpAxisA: BABYLON.Axis.Y, perpAxisB: BABYLON.Axis.Y,
        collision: false
    }, [
        { axis: A.ANGULAR_X, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
    ], currentScene);
    base.physicsBody.addConstraint(platform.physicsBody, guide);
    constraints.push(guide);

    // Suction cup: a stem and a cup below the platform are drawn only, the lip
    // is the ring that touches the fruit.
    const lipShapes = addCupLip(platformAggregate, currentScene);
    const lip = FruitGrip.LIP;
    const stem = BABYLON.MeshBuilder.CreateCylinder('cup-stem',
        { diameter: 0.03, height: TOOL_LENGTH - 0.06, tessellation: 16 }, currentScene);
    stem.parent = platform;
    stem.position.y = -0.04 - (TOOL_LENGTH - 0.06) / 2;
    stem.material = materials.frame;
    const cup = BABYLON.MeshBuilder.CreateCylinder('cup',
        { diameterTop: 0.02, diameterBottom: 2 * lip.radius, height: 0.02 - lip.tube, tessellation: 24 }, currentScene);
    cup.parent = platform;
    cup.position.y = -TOOL_LENGTH + (0.02 + lip.tube) / 2;
    cup.material = materials.cup;
    const ringMesh = BABYLON.MeshBuilder.CreateTorus('cup-lip',
        { diameter: 2 * lip.radius, thickness: 2 * lip.tube, tessellation: 32 }, currentScene);
    ringMesh.parent = platform;
    ringMesh.position.y = -TOOL_LENGTH + lip.tube;
    ringMesh.material = materials.cup;
    return { base: base, platform: platform, platformAggregate: platformAggregate,
        lipShapes: lipShapes, links: links, constraints: constraints, joints: joints, rods: rods };
}

// The lip of the suction cup is a part of the platform: a ring of small balls
// that a fruit seats in. Returns the shapes to dispose of, because a container
// does not dispose of its children.
function addCupLip(aggregate, currentScene) {
    const shapes = createLipShapes(-TOOL_LENGTH, currentScene);
    const plate = aggregate.shape;
    shapes[0].addChild(plate);
    const mass = aggregate.body.getMassProperties();
    aggregate.shape = shapes[0];
    aggregate.body.shape = shapes[0];
    aggregate.body.setMassProperties(mass);
    return shapes.slice(1).concat(plate);
}

// The container of the lip balls, and the balls. `bottom` is the height of the
// lowest point of the lip in the body.
function createLipShapes(bottom, currentScene) {
    const container = new BABYLON.PhysicsShapeContainer(currentScene);
    const balls = FruitGrip.lipBalls.map(function (ball) {
        const shape = new BABYLON.PhysicsShapeSphere(
            new BABYLON.Vector3(ball.x, ball.y + bottom, ball.z), FruitGrip.LIP.tube, currentScene);
        shape.material = { friction: CUP_FRICTION, staticFriction: CUP_FRICTION, restitution: 0 };
        shape.filterMembershipMask = GROUP.robot;
        shape.filterCollideMask = GROUP.core;
        container.addChild(shape);
        return shape;
    });
    container.filterMembershipMask = GROUP.robot;
    container.filterCollideMask = GROUP.core;
    return [container].concat(balls);
}

// The belt is one body that stays in place and carries the belt speed as
// its velocity, as in the Conveyor Belt sample.
function createBelt(currentScene) {
    const mesh = BABYLON.MeshBuilder.CreateBox('belt',
        { width: BELT.length, height: BELT.thickness, depth: BELT.width }, currentScene);
    mesh.position.set(BELT.start + BELT.length / 2, BELT.top - BELT.thickness / 2, 0);
    mesh.rotationQuaternion = BABYLON.Quaternion.Identity();
    mesh.material = materials.belt;
    const aggregate = hullAggregate(mesh, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: 0.6, restitution: 0 }, currentScene);
    aggregate.body.setMotionType(BABYLON.PhysicsMotionType.ANIMATED);
    aggregate.body.setPrestepType(BABYLON.PhysicsPrestepType.TELEPORT);
    aggregate.body.disableSync = true;
    aggregate.shape.filterMembershipMask = GROUP.cell;
    aggregate.shape.filterCollideMask = GROUP.fruit;
    aggregates.push(aggregate);
    const texture = new BABYLON.DynamicTexture('belt-marks', { width: 128, height: 32 }, currentScene, true);
    const context = texture.getContext();
    context.fillStyle = '#2f3947';
    context.fillRect(0, 0, 128, 32);
    context.fillStyle = '#56647b';
    context.fillRect(0, 0, 8, 32);
    texture.update();
    texture.wrapU = BABYLON.Texture.WRAP_ADDRESSMODE;
    texture.uScale = BELT.length / MARK_PITCH;
    const surface = BABYLON.MeshBuilder.CreateGround('belt-surface',
        { width: BELT.length, height: BELT.width }, currentScene);
    surface.position.set(mesh.position.x, BELT.top + 0.001, 0);
    const look = new BABYLON.StandardMaterial('belt-surface-material', currentScene);
    look.diffuseTexture = texture;
    look.specularColor.set(0.05, 0.05, 0.05);
    surface.material = look;
    surface.receiveShadows = true;
    surface.isPickable = false;
    return { aggregate: aggregate, texture: texture, speed: 0, travel: 0 };
}

function createCell(currentScene) {
    const V = BABYLON.Vector3;
    belt = createBelt(currentScene);
    for (const side of [-1, 1]) {
        fixture('guide-' + (side < 0 ? 'near' : 'far'), { width: BELT.length, height: 0.10, depth: 0.02 },
            new V(BELT.start + BELT.length / 2, BELT.top + 0.01, side * (BELT.width / 2 + 0.012)),
            0.05, materials.frame, currentScene);
    }
    // One bin per kind beside the belt, tinted in the color of its fruit.
    bins = Sorting.KINDS.map(function (kind) {
        const centre = LAYOUT.bins[kind.key];
        const look = materials.bins[kind.key];
        const height = BIN.rim - BIN.floor;
        fixture('bin-floor-' + kind.key, { width: BIN.width, height: 0.02, depth: BIN.depth },
            new V(centre.x, BIN.floor - 0.01, centre.z), 0.6, look, currentScene);
        for (const [dx, dz, width, depth] of [
            [-BIN.width / 2, 0, 0.012, BIN.depth], [BIN.width / 2, 0, 0.012, BIN.depth],
            [0, -BIN.depth / 2, BIN.width, 0.012], [0, BIN.depth / 2, BIN.width, 0.012]]) {
            fixture('bin-wall-' + kind.key, { width: width, height: height, depth: depth },
                new V(centre.x + dx, BIN.floor + height / 2, centre.z + dz), 0.3, look, currentScene);
        }
        decoration('bin-stand-' + kind.key, { width: 0.06, height: BIN.floor - 0.02, depth: 0.06 },
            new V(centre.x, (BIN.floor - 0.02) / 2, centre.z), materials.frame, currentScene);
        return { kind: kind.key, x: centre.x, z: centre.z, fruits: [] };
    });
    // Frames, the camera and the crate for unsorted fruit are drawn only.
    for (const x of [BELT.start + 0.15, BELT.start + BELT.length / 3, BELT.start + 2 * BELT.length / 3, BELT_END - 0.15]) {
        for (const side of [-1, 1]) {
            decoration('belt-leg', { width: 0.06, height: BELT.top - BELT.thickness, depth: 0.06 },
                new V(x, (BELT.top - BELT.thickness) / 2, side * (BELT.width / 2 - 0.02)),
                materials.frame, currentScene);
        }
    }
    const baseHeight = DeltaKinematics.geometry.baseHeight + 0.04;
    for (const [x, z] of [[-0.9, -0.9], [-0.9, 0.9], [0.9, -0.9], [0.9, 0.9]]) {
        decoration('gantry-post', { width: 0.08, height: baseHeight, depth: 0.08 },
            new V(x, baseHeight / 2, z), materials.frame, currentScene);
    }
    for (const z of [-0.9, 0.9]) {
        decoration('gantry-beam', { width: 1.88, height: 0.08, depth: 0.08 },
            new V(0, baseHeight, z), materials.frame, currentScene);
    }
    for (const x of [-0.9, 0.9]) {
        decoration('gantry-beam', { width: 0.08, height: 0.08, depth: 1.88 },
            new V(x, baseHeight, 0), materials.frame, currentScene);
    }
    for (const side of [-1, 1]) {
        decoration('camera-post', { width: 0.04, height: 0.50, depth: 0.04 },
            new V(CAMERA_X, BELT.top + 0.25, side * (BELT.width / 2 + 0.06)), materials.camera, currentScene);
    }
    decoration('camera-bar', { width: 0.04, height: 0.04, depth: BELT.width + 0.16 },
        new V(CAMERA_X, BELT.top + 0.50, 0), materials.camera, currentScene);
    decoration('camera', { width: 0.10, height: 0.08, depth: 0.10 },
        new V(CAMERA_X, BELT.top + 0.45, 0), materials.camera, currentScene);
    const scan = BABYLON.MeshBuilder.CreateLines('camera-line', {
        points: [new V(CAMERA_X, BELT.top + 0.004, -BELT.width / 2), new V(CAMERA_X, BELT.top + 0.004, BELT.width / 2)]
    }, currentScene);
    scan.color = BABYLON.Color3.FromHexString('#38bdf8');
    scan.isPickable = false;
    // The pick window is marked on the near guide.
    decoration('pick-window', { width: LAYOUT.windowEnd - LAYOUT.windowStart, height: 0.012, depth: 0.024 },
        new V((LAYOUT.windowStart + LAYOUT.windowEnd) / 2, BELT.top + 0.066, -(BELT.width / 2 + 0.012)),
        materials.window, currentScene);
    const crateX = BELT_END + 0.24;
    decoration('crate-floor', { width: 0.5, height: 0.03, depth: 0.6 }, new V(crateX, 0.515, 0),
        materials.frame, currentScene);
    for (const [dx, dz, width, depth] of [[-0.25, 0, 0.03, 0.6], [0.25, 0, 0.03, 0.6],
        [0, -0.3, 0.5, 0.03], [0, 0.3, 0.5, 0.03]]) {
        decoration('crate-wall', { width: width, height: 0.3, depth: depth },
            new V(crateX + dx, 0.65, dz), materials.frame, currentScene);
    }
    decoration('crate-stand', { width: 0.08, height: 0.5, depth: 0.08 }, new V(crateX, 0.25, 0),
        materials.frame, currentScene);
    // A ring on the belt shows where the controller expects its target fruit.
    ring = BABYLON.MeshBuilder.CreateTorus('target-ring',
        { diameter: 0.13, thickness: 0.008, tessellation: 32 }, currentScene);
    ring.material = materials.ring;
    ring.isPickable = false;
    ring.setEnabled(false);
}

function createScene() {
    const currentScene = new BABYLON.Scene(engine);
    currentScene.clearColor = new BABYLON.Color4(0.97, 0.98, 0.99, 1);
    const plugin = new BABYLON.HavokPlugin(false, havok);
    currentScene.enablePhysics(new BABYLON.Vector3(0, -GRAVITY, 0), plugin);
    currentScene.getPhysicsEngine().setTimeStep(TIME_STEP);
    currentScene.getPhysicsEngine().setSubTimeStep(TIME_STEP * 1000);

    // The camera looks from the near side and from above, so the fruit travel
    // to the right and the bins on both sides of the belt are in view.
    const camera = new BABYLON.ArcRotateCamera('camera', -Math.PI / 2 - 0.2, 1.02,
        6.0, new BABYLON.Vector3(-0.1, 1.2, 0), currentScene);
    camera.fovMode = BABYLON.Camera.FOVMODE_HORIZONTAL_FIXED;
    camera.fov = 0.8;
    camera.attachControl(canvas, true);
    camera.lowerRadiusLimit = 2.5;
    camera.upperRadiusLimit = 14;
    camera.upperBetaLimit = Math.PI / 2.02;
    camera.wheelDeltaPercentage = 0.01;
    camera.minZ = 0.05;
    const hemi = new BABYLON.HemisphericLight('hemi', new BABYLON.Vector3(0, 1, 0), currentScene);
    hemi.intensity = 0.85;
    hemi.groundColor = new BABYLON.Color3(0.45, 0.45, 0.45);
    const sun = new BABYLON.DirectionalLight('sun', new BABYLON.Vector3(0.4, -1, 0.6), currentScene);
    sun.position.set(-3, 7, -5);
    sun.intensity = 0.75;
    shadow = new BABYLON.ShadowGenerator(1024, sun);
    shadow.useBlurExponentialShadowMap = true;
    shadow.blurKernel = 16;
    materials = {
        belt: material('belt-material', '#2f3947', currentScene),
        frame: material('frame-material', '#8695a8', currentScene),
        base: material('base-material', '#8695a8', currentScene),
        platform: material('platform-material', '#48576b', currentScene),
        arm: material('arm-material', '#5f7896', currentScene),
        cup: material('cup-material', '#1f2733', currentScene),
        camera: material('camera-material', '#2f4a6b', currentScene),
        window: material('window-material', '#1f7a4d', currentScene),
        ring: material('ring-material', '#ffffff', currentScene),
        fruit: {},
        bins: {}
    };
    materials.ring.emissiveColor.set(0.9, 0.9, 0.9);
    // The base plate of the robot is see-through, so it does not hide the cell.
    materials.base.alpha = 0.25;
    for (const kind of Sorting.KINDS) {
        materials.fruit[kind.key] = material('fruit-' + kind.key, kind.color, currentScene);
        // A bin wears a pale tint of the fruit that belongs in it.
        materials.bins[kind.key] = material('bin-' + kind.key, kind.color, currentScene);
        materials.bins[kind.key].diffuseColor = BABYLON.Color3.Lerp(
            BABYLON.Color3.FromHexString(kind.color), BABYLON.Color3.White(), 0.55);
    }
    aggregates = [];
    const ground = BABYLON.MeshBuilder.CreateBox('floor', { width: 14, height: 0.10, depth: 12 }, currentScene);
    ground.position.y = -0.05;
    ground.material = material('floor-material', '#636b76', currentScene);
    ground.receiveShadows = true;
    aggregates.push(hullAggregate(ground, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: 0.8, restitution: 0 }, currentScene));
    const lines = [];
    for (let i = -7; i <= 7; i++) {
        lines.push([new BABYLON.Vector3(i, 0.002, -6), new BABYLON.Vector3(i, 0.002, 6)]);
    }
    for (let i = -6; i <= 6; i++) {
        lines.push([new BABYLON.Vector3(-7, 0.002, i), new BABYLON.Vector3(7, 0.002, i)]);
    }
    const grid = BABYLON.MeshBuilder.CreateLineSystem('grid-1m', { lines: lines }, currentScene);
    grid.color = BABYLON.Color3.FromHexString('#a3b1c2');
    grid.isPickable = false;

    createCell(currentScene);
    robot = createDeltaRobot(currentScene);
    const settings = Sorting.SCENARIOS.find(function (entry) { return entry.key === scenario; });
    const home = DeltaKinematics.homePosition;
    controller = new Sorting.Controller(LAYOUT, { x: home.x, y: home.y, z: home.z });
    controller.tracking = settings.tracking;
    controller.peakSpeed = DEFAULTS.robotSpeed;
    beltSpeedTarget = settings.beltSpeed;
    vacuum = settings.vacuum;
    feed = Sorting.createFeed(DEFAULTS.seed);
    fruits = [];
    suction = new FruitGrip.Suction();
    nextFruitId = 0;
    sinceFeed = 0;
    previousAngles = HOME_ANGLES.slice();
    commandReachable = true;
    // `lost` counts fruit at the moment they come off the cup; `dropped`
    // counts them when they have left the belt.
    stats = { fed: 0, correct: 0, wrong: 0, rejected: 0, missed: 0, dropped: 0, failed: 0,
        lost: 0, picks: 0, graspErrors: [], releases: [], byKind: {} };
    for (const kind of Sorting.KINDS) {
        stats.byKind[kind.key] = { correct: 0, wrong: 0 };
    }
    physicsViewer = new BABYLON.Debug.PhysicsViewer(currentScene);
    // The belt starts loaded up to the pick window, so the robot has work at
    // once. The camera reports the fruit that lie behind it on the first step.
    const loaded = Math.floor((LAYOUT.windowStart - 0.1 - FEED_X) / pitch);
    for (let index = loaded; index >= 0; index--) {
        feedFruit(currentScene, FEED_X + index * pitch);
    }
    currentScene.onBeforePhysicsObservable.add(function () {
        control(TIME_STEP, currentScene);
    });
    currentScene.onAfterPhysicsObservable.add(function () {
        measure(currentScene);
    });
    currentScene.onAfterRenderObservable.add(updateReadouts);
    return currentScene;
}

function getJointAngle(joint) {
    const direction = rotate(BABYLON.Axis.Y, joint.child.rotationQuaternion);
    return Math.atan2(-direction.y, direction.dot(DeltaKinematics.radial(joint.index))) / DEG;
}

// Largest gap between a rod end and the joint it belongs to.
function constraintError() {
    let maximum = 0;
    for (const rod of robot.rods) {
        const joint = robot.joints[rod.index];
        const offset = DeltaKinematics.tangent(rod.index).scale(
            rod.side * DeltaKinematics.geometry.rodOffset);
        const upperEnd = joint.child.position.add(
            rotate(BABYLON.Axis.Y, joint.child.rotationQuaternion)
                .scale(DeltaKinematics.geometry.upperLength / 2)).add(offset);
        const platformEnd = robot.platform.position.add(
            rotate(DeltaKinematics.radial(rod.index), robot.platform.rotationQuaternion)
                .scale(DeltaKinematics.geometry.platformRadius)).add(
            rotate(offset, robot.platform.rotationQuaternion));
        const axis = rotate(BABYLON.Axis.Y, rod.mesh.rotationQuaternion);
        maximum = Math.max(maximum,
            BABYLON.Vector3.Distance(rod.mesh.position.subtract(axis.scale(rod.length / 2)), upperEnd),
            BABYLON.Vector3.Distance(rod.mesh.position.add(axis.scale(rod.length / 2)), platformEnd));
    }
    return maximum;
}

// The two shapes of a fruit (see GROUP). Returns their container and the parts,
// which the container does not dispose of.
function createFruitShapes(radius, currentScene) {
    const source = new BABYLON.Mesh('hull-source', currentScene);
    const data = new BABYLON.VertexData();
    data.positions = FruitGrip.shape.points.flatMap(function (point) {
        return point.map(function (value) { return value * radius; });
    });
    data.indices = FruitGrip.shape.faces.flatMap(function (face) {
        return face.slice(2).flatMap(function (corner, index) { return [face[0], face[index + 1], corner]; });
    });
    data.applyToMesh(source);
    const hull = new BABYLON.PhysicsShapeConvexHull(source, currentScene);
    source.dispose();
    hull.filterMembershipMask = GROUP.fruit;
    hull.filterCollideMask = GROUP.cell;
    const core = new BABYLON.PhysicsShapeSphere(BABYLON.Vector3.Zero(), radius, currentScene);
    core.filterMembershipMask = GROUP.core;
    core.filterCollideMask = GROUP.robot | GROUP.core;
    const container = new BABYLON.PhysicsShapeContainer(currentScene);
    for (const part of [hull, core]) {
        part.material = { friction: 0.6, restitution: 0 };
        container.addChild(part);
    }
    container.filterMembershipMask = GROUP.fruit | GROUP.core;
    container.filterCollideMask = GROUP.robot | GROUP.cell | GROUP.core;
    return [container, hull, core];
}

// Places a new fruit on the belt, moving with it.
function feedFruit(currentScene, x) {
    const spec = feed();
    const mesh = BABYLON.MeshBuilder.CreateSphere('fruit-' + nextFruitId,
        { diameter: spec.diameter, segments: 16 }, currentScene);
    mesh.position.set(x, BELT.top + spec.diameter / 2 + 0.0005, spec.lateral);
    mesh.rotationQuaternion = BABYLON.Quaternion.Identity();
    mesh.material = materials.fruit[spec.kind];
    shadow.addShadowCaster(mesh);
    const body = new BABYLON.PhysicsBody(mesh, BABYLON.PhysicsMotionType.DYNAMIC, false, currentScene);
    const shapes = createFruitShapes(spec.diameter / 2, currentScene);
    body.shape = shapes[0];
    // Havok takes the moment of inertia for a mass of 1.
    const inertia = FruitGrip.inertia(1, spec.diameter);
    body.setMassProperties({
        mass: spec.mass,
        centerOfMass: BABYLON.Vector3.Zero(),
        inertia: new BABYLON.Vector3(inertia, inertia, inertia),
        inertiaOrientation: BABYLON.Quaternion.Identity()
    });
    body.setLinearDamping(0.02);
    body.setAngularDamping(0);
    body.setLinearVelocity(new BABYLON.Vector3(belt.speed, 0, 0));
    currentScene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(
        body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
    if (shapesVisible) {
        physicsViewer.showBody(body);
    }
    fruits.push({ id: nextFruitId++, kind: spec.kind, diameter: spec.diameter, mass: spec.mass,
        accept: Sorting.classify(spec.kind, spec.diameter).accept,
        mesh: mesh, body: body, shapes: shapes, seen: false, gripped: false, bin: null });
    stats.fed++;
}

function disposeFruitBody(fruit) {
    fruit.body.dispose();
    fruit.shapes.forEach(function (shape) { shape.dispose(); });
}

function removeFruit(fruit) {
    if (suction.fruit === fruit) {
        suction.release();
    }
    physicsViewer.hideBody(fruit.body);
    disposeFruitBody(fruit);
    fruit.mesh.dispose();
    fruits.splice(fruits.indexOf(fruit), 1);
}

// Lip of the suction cup, below the centre of the platform.
function cupLip() {
    return robot.platform.position.subtract(new BABYLON.Vector3(0, TOOL_LENGTH, 0));
}

// The vacuum pulls the fruit up against the lip, and the robot down with the
// same force along the same line. Only the contact with the lip holds the fruit.
// Returns whether a fruit has come off the cup.
function updateSuction(dt) {
    const lip = cupLip();
    const loose = fruits.filter(function (fruit) { return !fruit.bin; });
    const event = suction.update(dt, lip, vacuum, controller.vacuum, loose,
        function (fruit) { return fruit.mesh.position; });
    if (event === 'seated') {
        const centre = suction.fruit.mesh.position;
        suction.fruit.gripped = true;
        stats.picks++;
        stats.graspErrors.push(Math.hypot(centre.x - lip.x, centre.z - lip.z));
    }
    if (suction.force > 0) {
        const pull = new BABYLON.Vector3(0, suction.force, 0);
        const centre = suction.fruit.mesh.position;
        suction.fruit.body.applyForce(pull, centre);
        robot.platformAggregate.body.applyForce(pull.scale(-1), centre);
    }
    return event === 'broken';
}

function setBeltSpeed(value) {
    beltSpeedTarget = BABYLON.Scalar.Clamp(Number(value), BELT_SPEED_MIN, 0.5);
}

function setPitch(value) {
    pitch = BABYLON.Scalar.Clamp(Number(value), 0.25, 0.8);
}

function setVacuum(value) {
    vacuum = BABYLON.Scalar.Clamp(Number(value), 2, 40);
}

function setRobotSpeed(value) {
    controller.peakSpeed = BABYLON.Scalar.Clamp(Number(value), 0.5, 2);
}

function applyScenario(key) {
    const settings = Sorting.SCENARIOS.find(function (entry) { return entry.key === key; });
    scenario = key;
    setBeltSpeed(settings.beltSpeed);
    setVacuum(settings.vacuum);
    controller.tracking = settings.tracking;
}

function updateDemo() {
    if (demoTicks >= Math.round(DEMO_STAGES[demoStage].seconds / TIME_STEP)) {
        demoStage = (demoStage + 1) % DEMO_STAGES.length;
        demoTicks = 0;
        applyScenario(DEMO_STAGES[demoStage].scenario);
    }
    demoTicks++;
}

// Runs before every physics step: belt, suction, sorting controller and shoulder servos.
function control(dt, currentScene) {
    if (autoDemo) {
        updateDemo();
    }
    belt.speed += BABYLON.Scalar.Clamp(beltSpeedTarget - belt.speed,
        -BELT_ACCELERATION * dt, BELT_ACCELERATION * dt);
    belt.travel += belt.speed * dt;
    belt.aggregate.body.setLinearVelocity(new BABYLON.Vector3(belt.speed, 0, 0));
    sinceFeed += belt.speed * dt;
    if (sinceFeed >= pitch) {
        sinceFeed -= pitch;
        feedFruit(currentScene, FEED_X);
    }

    const lost = updateSuction(dt);
    const event = controller.update(dt, belt, suction.holding, lost);
    if (event === 'failed') {
        stats.failed++;
    } else if (event === 'dropped') {
        stats.lost++;
    } else if (event === 'released') {
        stats.releases.push(physicsTicks * TIME_STEP);
    }

    // Shoulder targets from the commanded platform position.
    const command = controller.position;
    const result = DeltaKinematics.inverse(
        new BABYLON.Vector3(command.x, command.y, command.z), previousAngles);
    commandReachable = result.reachable && result.positionError < 0.025;
    if (commandReachable) {
        previousAngles = result.angles.slice();
    }
    robot.joints.forEach(function (joint, index) {
        const target = previousAngles[index];
        const feedForward = (target - joint.command) * DEG / dt;
        joint.command = target;
        const error = (target - getJointAngle(joint)) * DEG;
        joint.constraint.setAxisMotorTarget(BABYLON.PhysicsConstraintAxis.ANGULAR_X,
            MOTOR_SIGN * BABYLON.Scalar.Clamp(
                feedForward + JOINT_GAIN * error, -JOINT_MAX_SPEED, JOINT_MAX_SPEED));
    });
}

// Runs after every physics step: camera, bins and the fruit that leave the cell.
function measure() {
    physicsTicks++;
    for (const fruit of fruits.slice()) {
        const position = fruit.mesh.position;
        if (suction.seated && suction.fruit === fruit || fruit.bin) {
            continue;
        }
        // The camera reports a fruit when it crosses the camera line.
        if (!fruit.seen && position.x >= CAMERA_X) {
            fruit.seen = true;
            controller.detect(fruit.id, fruit.kind, fruit.diameter, position.z,
                belt.travel - (position.x - CAMERA_X));
        }
        const bin = bins.find(function (entry) {
            return Math.abs(position.x - entry.x) < BIN.width / 2 &&
                Math.abs(position.z - entry.z) < BIN.depth / 2 && position.y < BIN.rim - 0.03;
        });
        if (bin) {
            // An accepted fruit belongs in the bin of its kind.
            const correct = fruit.accept && bin.kind === fruit.kind;
            stats[correct ? 'correct' : 'wrong']++;
            stats.byKind[bin.kind][correct ? 'correct' : 'wrong']++;
            fruit.bin = bin;
            bin.fruits.push(fruit);
            if (bin.fruits.length > BIN.capacity) {
                removeFruit(bin.fruits.shift());
            }
        } else if (position.y < BELT.top - 0.12) {
            // Off the belt: undersized fruit are meant to leave this way.
            if (!fruit.accept && !fruit.gripped) {
                stats.rejected++;
            } else if (fruit.gripped) {
                stats.dropped++;
            } else {
                stats.missed++;
            }
            removeFruit(fruit);
        }
    }
}

function updateReadouts() {
    if (!Number.isFinite(robot.platform.position.x)) {
        reportError(new Error('Non-finite physics state. Reload the page to restart.'));
        return;
    }
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    const phases = { WAIT: 'Waiting for fruit', APPROACH: 'Following the fruit', DESCEND: 'Lowering the cup',
        SEAL: 'Gripping', LIFT: 'Lifting', CARRY: 'Carrying to the bin', RELEASE: 'Releasing' };
    const now = physicsTicks * TIME_STEP;
    const recent = stats.releases.filter(function (time) { return now - time <= 30; }).length;
    const cycles = controller.cycleSeconds;
    const grasps = stats.graspErrors;
    text('demo-stage', autoDemo ? DEMO_STAGES[demoStage].label : 'Manual');
    text('robot-state', phases[controller.phase] +
        (controller.target ? ' (' + Sorting.kind(controller.target.kind).name.toLowerCase() + ')' : ''));
    text('belt-speed', belt.speed.toFixed(2) + ' m/s');
    text('cycle', cycles.length ? cycles[cycles.length - 1].toFixed(2) + ' s' : 'no cycle yet');
    text('rate', (recent * 2) + ' per min');
    text('grasp-error', grasps.length ? (grasps[grasps.length - 1] * 1000).toFixed(1) + ' mm' : 'no grip yet');
    text('suction', suction.force.toFixed(1) + ' / ' + FruitGrip.capacity(vacuum).toFixed(1) + ' N');
    text('holding', suction.seated ? FruitGrip.needed(suction.fruit.mass, suction.fruit.diameter,
        controller.acceleration, GRAVITY).toFixed(1) + ' N' : 'no fruit');
    for (const kind of Sorting.KINDS) {
        const count = stats.byKind[kind.key];
        text('bin-' + kind.key, count.correct + ' / ' + count.wrong);
    }
    text('rejected', String(stats.rejected));
    text('missed', String(stats.missed));
    text('failed', String(stats.failed));
    text('dropped', String(stats.lost));
    text('time', now.toFixed(2) + ' s' + (paused ? ' (paused)' : ''));
    belt.texture.uOffset = -(belt.travel / MARK_PITCH) % 1;
    const target = controller.target;
    ring.setEnabled(Boolean(target) && !suction.seated && document.getElementById('ring').checked);
    if (target) {
        ring.position.set(controller.predict(target, belt.travel), BELT.top + 0.006, target.lateral);
    }
    if (autoDemo) {
        syncSliders();
    }
}

// Shows the values that the demo or a scenario has set.
function syncSliders() {
    const set = function (id, value, label) {
        document.getElementById(id).value = value;
        document.getElementById(id + '-value').textContent = label;
    };
    document.getElementById('scenario').value = scenario;
    set('belt', beltSpeedTarget, beltSpeedTarget.toFixed(2) + ' m/s');
    set('pitch', pitch, pitch.toFixed(2) + ' m');
    set('vacuum', vacuum, vacuum.toFixed(0) + ' kPa');
    set('robot-speed', controller.peakSpeed, controller.peakSpeed.toFixed(1) + ' m/s');
    document.getElementById('tracking').checked = controller.tracking;
}

function setDemo(enabled) {
    if (enabled && !autoDemo) {
        demoStage = 0;
        demoTicks = 0;
        applyScenario(DEMO_STAGES[0].scenario);
        setPitch(DEFAULTS.pitch);
        setRobotSpeed(DEFAULTS.robotSpeed);
    }
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    for (const id of ['scenario', 'belt', 'pitch', 'vacuum', 'robot-speed', 'tracking']) {
        document.getElementById(id).disabled = enabled;
    }
    syncSliders();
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
    control(TIME_STEP, scene);
    const physics = scene.getPhysicsEngine();
    physics.getPhysicsPlugin().executeStep(TIME_STEP, physics.getBodies());
    measure();
    updateReadouts();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const entry of aggregates.concat(robot.links, fruits)) {
        if (visible) {
            physicsViewer.showBody(entry.body);
        } else {
            physicsViewer.hideBody(entry.body);
        }
    }
}

function resetSimulation() {
    physicsViewer.dispose();
    robot.constraints.forEach(function (constraint) { constraint.dispose(); });
    fruits.forEach(disposeFruitBody);
    robot.links.forEach(function (aggregate) { aggregate.dispose(); });
    robot.lipShapes.forEach(function (shape) { shape.dispose(); });
    aggregates.forEach(function (aggregate) { aggregate.dispose(); });
    scene.dispose();
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    scenario = DEFAULTS.scenario;
    pitch = DEFAULTS.pitch;
    scene = createScene();
    syncControls();
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    document.getElementById('ring').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    setDemo(true);
    setPhysicsShapes(true);
    updateReadouts();
}

function setupControls() {
    const select = document.getElementById('scenario');
    for (const entry of Sorting.SCENARIOS) {
        select.add(new Option(entry.name, entry.key));
    }
    select.addEventListener('change', function (event) {
        applyScenario(event.target.value);
        syncSliders();
    });
    const sliders = { belt: setBeltSpeed, pitch: setPitch, vacuum: setVacuum, 'robot-speed': setRobotSpeed };
    for (const id of Object.keys(sliders)) {
        document.getElementById(id).addEventListener('input', function (event) {
            sliders[id](event.target.value);
            syncSliders();
        });
    }
    document.getElementById('tracking').addEventListener('change', function (event) {
        controller.tracking = event.target.checked;
    });
    document.getElementById('gravity').addEventListener('change', function (event) {
        scene.getPhysicsEngine().setGravity(
            new BABYLON.Vector3(0, event.target.checked ? -GRAVITY : 0, 0));
    });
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
    havok = await HavokPhysics({
        locateFile: RoboticsCdn.havokFile
    });
    scene = createScene();
    setupControls();
    document.getElementById('controls').disabled = false;
    engine.runRenderLoop(function () { scene.render(); });
    new ResizeObserver(function () { engine.resize(); }).observe(canvas);
    window.addEventListener('resize', function () { engine.resize(); });
}

init().catch(reportError);
