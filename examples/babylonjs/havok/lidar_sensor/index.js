const TIME_STEP = 1 / 120;
const DEG = Math.PI / 180;
const WHEEL_TORQUE = 30;
// Sides of the collision shape of a wheel, as in the Mobile Robot sample.
const WHEEL_SIDES = 32;
const CHASSIS_MASS = 3;
// The drive axle sits this far behind the chassis centre. Its midpoint is the
// origin of the robot pose. The LiDAR stands on the chassis centre.
const AXLE_OFFSET = 0.28;
// Height of the scan plane above the chassis centre (m): 0.65 m above the
// floor when the robot stands level.
const SENSOR_UP = 0.23;
const GOAL_TOLERANCE = 0.3;
const FINAL_TOLERANCE = 0.05;
const MAX_LINEAR_SPEED = 0.55;
const MAX_ANGULAR_SPEED = 1.0;
const LINEAR_ACCELERATION = 0.6;
const ANGULAR_ACCELERATION = 2.5;
// Planned stops use this share of the acceleration limits.
const BRAKING_SHARE = 0.7;
// The map: cells of 5 cm. The grid is shifted by half a cell, so that the
// faces of the walls of the hall lie in the middle of a cell and not on the
// border between two.
const GRID = { minX: -6.025, minZ: -5.525, columns: 241, rows: 221, cell: 0.05 };
const GROUP = { chassis: 1, ground: 2, obstacle: 4, wheel: 8 };
// The lines of the collision shapes are drawn at this share of their colour.
const SHAPE_ALPHA = 0.3;
// The push that the crate gets in the "moved crate" scenario (N s), toward -X.
const KICK_IMPULSE = 5.4;
const DEMO_PAUSE_SECONDS = 4;
// Touches of the bumper closer together than this are one contact (ticks).
const BUMPER_TICKS = 30;
const POINT_SIZE = 0.035;
const MAX_BEAMS = 40;
const SCENARIOS = [
    { key: 'normal', name: 'Normal lap', friction: 0.95, correction: true, matching: false, lidar: true,
        label: 'Stage 1: normal. The robot maps the hall on one lap and drives around the pillar.' },
    { key: 'moved-crate', name: 'Moved crate', friction: 0.95, correction: true, matching: false, lidar: true,
        label: 'Stage 2: moved crate. A push slides the crate onto the route. The map follows, and so does the robot.' },
    { key: 'no-correction', name: 'No motion correction', friction: 0.95, correction: false, matching: false, lidar: true,
        label: 'Stage 3: no motion correction. A whole scan is drawn from one pose, and the walls smear in the turns.' },
    { key: 'low-friction', name: 'Low friction', friction: 0.12, correction: true, matching: false, lidar: true,
        label: 'Stage 4: low friction. The wheels slip, the odometry drifts and the map drifts with it.' },
    { key: 'scan-matching', name: 'Low friction, scan matching', friction: 0.12, correction: true, matching: true, lidar: true,
        label: 'Stage 5: low friction with scan matching. The wheels slip as before, but each scan is laid over the map and corrects the pose.' },
    { key: 'sensor-off', name: 'LiDAR off', friction: 0.95, correction: true, matching: false, lidar: false,
        label: 'Stage 6: LiDAR off. There is no map, and the robot drives into the pillar.' }
];

let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let robot;
let world;
let physicsViewer;
let task;
let lidar;
let grid;
let autoDemo = true;
let paused = false;
let shapesVisible = true;
let scenario = 'normal';
let demoWait = 0;
// Laps of the Auto Demo that ended well and badly, since the last Reset.
let laps = { successes: 0, failures: 0 };
let resetPending = false;
let targetLinearSpeed = 0;
let targetAngularSpeed = 0;
let commandLinear = 0;
let commandAngular = 0;
let actualWheelSpeedLeft = 0;
let actualWheelSpeedRight = 0;
let wheelFriction = 0.95;
let goals = [];
let goalIndex = 0;
let goalsReached = false;
let physicalYaw = 0;
let odometry;
let physicsTicks = 0;
// Sensor and map settings.
let lidarEnabled = true;
let motionCorrection = true;
let scanMatching = false;
let mapWithTruth = false;
let avoidanceEnabled = true;
let rangeNoise = LidarModel.defaults.noise;
let maxRange = LidarModel.defaults.maxRange;
// The scan that is being taken, the last complete one, and what the map and
// the avoidance made of it.
let scan = [];
let lastScan = [];
let scanCount = 0;
let scanStats;
let plan = null;
let steering = null;
let blocked = false;
let quality = null;
let visibleOutline = [];
let previousSensor = null;
let previousOdometry = null;
// What the scan matcher made of the last scan, and the correction that all the
// scans so far have added up to: it takes a pose of the odometry to the map.
let matcher;
let scanMatch = null;
let poseCorrection = ScanMatcher.identity();
let bumper;
let kicked = false;
// A test can watch every beam here.
let rayObserver = null;
let hitResult;
let display;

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
                document.getElementById('status').textContent = 'WebGPU | Havok | Physics: 120 Hz';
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
        ' | Havok | Physics: 120 Hz' + (fallback ? ' | ' + fallback + '; using WebGL.' : '');
    return glEngine;
}

function material(name, hex, currentScene) {
    const result = new BABYLON.StandardMaterial(name, currentScene);
    result.diffuseColor = BABYLON.Color3.FromHexString(hex);
    result.specularColor.set(0.18, 0.18, 0.18);
    return result;
}

function unlit(name, hex, currentScene) {
    const result = material(name, hex, currentScene);
    result.emissiveColor = result.diffuseColor;
    result.disableLighting = true;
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

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

// Havok rounds the edges of a box shape, and the physics viewer draws only
// the core of the shape. A convex hull has a radius of 1.5% of its smallest
// dimension, so the boxes of this sample are convex hulls, and the wheels are
// hulls with 32 sides, as in the Mobile Robot sample. The body keeps the mass
// properties of the box or the cylinder.
function hullAggregate(mesh, shapeType, options, currentScene) {
    const size = mesh.getBoundingInfo().boundingBox.extendSize.scale(2);
    const round = shapeType === BABYLON.PhysicsShapeType.CYLINDER;
    const source = round
        ? BABYLON.MeshBuilder.CreateCylinder('hull-source',
            { diameter: size.x, height: size.y, tessellation: WHEEL_SIDES }, currentScene)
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

// The robot of the Mobile Robot sample, with a LiDAR on its chassis. `start`
// is where the midpoint of the drive axle stands; the robot looks along -Z.
function createRobot(currentScene, shadow, start) {
    const aggregates = [];
    const constraints = [];
    const wheels = [];
    const plugin = currentScene.getPhysicsEngine().getPhysicsPlugin();
    const chassis = BABYLON.MeshBuilder.CreateBox('robot-chassis', {
        width: 0.82, height: 0.30, depth: 1.12
    }, currentScene);
    chassis.position.set(start.x, 0.42, start.z - AXLE_OFFSET);
    chassis.rotationQuaternion = BABYLON.Quaternion.Identity();
    chassis.material = material('robot-chassis-material', '#387ace', currentScene);
    shadow.addShadowCaster(chassis);
    const chassisAggregate = hullAggregate(
        chassis, BABYLON.PhysicsShapeType.BOX,
        { mass: CHASSIS_MASS, friction: 0.75, restitution: 0 }, currentScene);
    chassisAggregate.body.setLinearDamping(0.08);
    chassisAggregate.body.setAngularDamping(0.3);
    chassisAggregate.shape.filterMembershipMask = GROUP.chassis;
    chassisAggregate.shape.filterCollideMask = GROUP.ground | GROUP.obstacle;
    plugin.setActivationControl(chassisAggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
    aggregates.push(chassisAggregate);

    function wheel(name, side, color) {
        const center = new BABYLON.Vector3(
            start.x + side * DifferentialDrive.constants.wheelSeparation / 2,
            DifferentialDrive.constants.wheelRadius, start.z);
        const mesh = BABYLON.MeshBuilder.CreateCylinder(name, {
            diameter: DifferentialDrive.constants.wheelRadius * 2,
            height: 0.12, tessellation: 40
        }, currentScene);
        mesh.position.copyFrom(center);
        mesh.rotationQuaternion = BABYLON.Quaternion.RotationAxis(BABYLON.Axis.Z, -Math.PI / 2);
        mesh.material = material(name + '-material', color, currentScene);
        shadow.addShadowCaster(mesh);
        const aggregate = hullAggregate(
            mesh, BABYLON.PhysicsShapeType.CYLINDER,
            { mass: 0.45, friction: wheelFriction, restitution: 0 }, currentScene);
        aggregate.body.setLinearDamping(0.02);
        aggregate.body.setAngularDamping(0.08);
        aggregate.shape.filterMembershipMask = GROUP.wheel;
        aggregate.shape.filterCollideMask = GROUP.ground | GROUP.obstacle;
        plugin.setActivationControl(aggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
        aggregates.push(aggregate);
        const A = BABYLON.PhysicsConstraintAxis;
        const wheelConstraint = new BABYLON.Physics6DoFConstraint({
            pivotA: localPoint(chassis, center),
            pivotB: localPoint(mesh, center),
            axisA: BABYLON.Axis.X,
            axisB: BABYLON.Axis.Y,
            perpAxisA: BABYLON.Axis.Y,
            perpAxisB: BABYLON.Axis.X,
            collision: false
        }, [
            { axis: A.LINEAR_X, minLimit: 0, maxLimit: 0 },
            { axis: A.LINEAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.LINEAR_Z, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
        ], currentScene);
        chassis.physicsBody.addConstraint(mesh.physicsBody, wheelConstraint);
        wheelConstraint.setAxisMotorType(A.ANGULAR_X, BABYLON.PhysicsConstraintMotorType.VELOCITY);
        wheelConstraint.setAxisMotorMaxForce(A.ANGULAR_X, WHEEL_TORQUE);
        wheelConstraint.setAxisMotorTarget(A.ANGULAR_X, 0);
        constraints.push(wheelConstraint);
        wheels.push({
            name: name, side: side, mesh: mesh, aggregate: aggregate,
            constraint: wheelConstraint, motorAxis: A.ANGULAR_X, targetSpeed: 0
        });
    }
    wheel('left-wheel', -1, '#f2c94c');
    wheel('right-wheel', 1, '#41b6c4');

    const caster = BABYLON.MeshBuilder.CreateSphere('caster-wheel', {
        diameter: 0.24, segments: 24
    }, currentScene);
    caster.position.set(start.x, 0.12, start.z - 0.46 - AXLE_OFFSET);
    caster.rotationQuaternion = BABYLON.Quaternion.Identity();
    caster.material = material('caster-material', '#64748b', currentScene);
    shadow.addShadowCaster(caster);
    const casterAggregate = new BABYLON.PhysicsAggregate(
        caster, BABYLON.PhysicsShapeType.SPHERE,
        { mass: 0.25, friction: 0.3, restitution: 0 }, currentScene);
    casterAggregate.shape.filterMembershipMask = GROUP.wheel;
    casterAggregate.shape.filterCollideMask = GROUP.ground | GROUP.obstacle;
    aggregates.push(casterAggregate);
    const casterPivot = caster.position.clone();
    const casterConstraint = new BABYLON.BallAndSocketConstraint(
        localPoint(chassis, casterPivot),
        localPoint(caster, casterPivot),
        BABYLON.Axis.Y,
        BABYLON.Axis.Y,
        currentScene);
    chassis.physicsBody.addConstraint(caster.physicsBody, casterConstraint);
    casterConstraint.isCollisionsEnabled = false;
    constraints.push(casterConstraint);

    // The LiDAR is drawn, not simulated as a body: a mast, and a head that
    // turns with the beam. Its rays start in the middle of the head.
    const mast = BABYLON.MeshBuilder.CreateCylinder('lidar-mast', {
        diameter: 0.06, height: SENSOR_UP - 0.15, tessellation: 16
    }, currentScene);
    mast.parent = chassis;
    mast.position.y = 0.15 + (SENSOR_UP - 0.15) / 2;
    mast.material = material('lidar-mast-material', '#334155', currentScene);
    const head = BABYLON.MeshBuilder.CreateCylinder('lidar-head', {
        diameter: 0.18, height: 0.08, tessellation: 32
    }, currentScene);
    head.parent = chassis;
    head.position.y = SENSOR_UP;
    head.material = material('lidar-head-material', '#1e293b', currentScene);
    const lens = BABYLON.MeshBuilder.CreateBox('lidar-lens', {
        width: 0.07, height: 0.04, depth: 0.02
    }, currentScene);
    lens.parent = head;
    lens.position.z = -0.085;
    lens.material = unlit('lidar-lens-material', '#ef4444', currentScene);
    for (const mesh of [mast, head, lens]) {
        mesh.isPickable = false;
        shadow.addShadowCaster(mesh);
    }
    return {
        chassis, chassisAggregate, wheels, caster, casterAggregate,
        aggregates, constraints, head
    };
}

// The hall: a Havok body for every shape of LidarWorld.
function createWorld(currentScene, shadow) {
    const colors = { wall: '#8f9bab', rack: '#c08a2b', pillar: '#475569', corner: '#74808f', crate: '#ef6b4a' };
    const bodies = [];
    const names = new Map();
    let crate = null;
    for (const shape of LidarWorld.shapes) {
        let mesh;
        let aggregate;
        const options = { mass: shape.mass || 0, friction: shape.movable ? 0.5 : 0.8, restitution: 0 };
        if (shape.type === 'cylinder') {
            // The round pillar is a capsule: a ray of Havok meets a capsule on its
            // true radius, within 0.01 mm. A cylinder shape of Havok is a
            // prism with 16 sides for a ray, up to 6.4 mm inside the radius
            // of 0.35 m, and a convex hull of a finer prism loses corners. The
            // capsule stands on the floor with its lower dome below it.
            mesh = BABYLON.MeshBuilder.CreateCapsule(shape.name, {
                radius: shape.radius, height: shape.height + 2 * shape.radius,
                tessellation: 48, capSubdivisions: 12
            }, currentScene);
            mesh.position.set(shape.x, shape.height / 2, shape.z);
            mesh.rotationQuaternion = BABYLON.Quaternion.Identity();
            aggregate = new BABYLON.PhysicsAggregate(mesh, BABYLON.PhysicsShapeType.CAPSULE,
                Object.assign({}, options, {
                    radius: shape.radius,
                    pointA: new BABYLON.Vector3(0, -shape.height / 2, 0),
                    pointB: new BABYLON.Vector3(0, shape.height / 2, 0)
                }), currentScene);
        } else {
            mesh = BABYLON.MeshBuilder.CreateBox(shape.name, {
                width: shape.width, height: shape.height, depth: shape.depth
            }, currentScene);
            mesh.position.set(shape.x, shape.height / 2, shape.z);
            mesh.rotationQuaternion = BABYLON.Quaternion.RotationAxis(BABYLON.Axis.Y, shape.yaw || 0);
            aggregate = hullAggregate(mesh, BABYLON.PhysicsShapeType.BOX, options, currentScene);
        }
        const kind = shape.name.startsWith('wall') ? 'wall' : shape.name;
        mesh.material = material(shape.name + '-material', colors[kind], currentScene);
        shadow.addShadowCaster(mesh);
        aggregate.shape.filterMembershipMask = GROUP.obstacle;
        aggregate.shape.filterCollideMask = GROUP.chassis | GROUP.wheel | GROUP.obstacle |
            (shape.movable ? GROUP.ground : 0);
        names.set(aggregate.body, kind);
        const entry = { shape: shape, mesh: mesh, aggregate: aggregate };
        bodies.push(entry);
        if (shape.movable) {
            crate = entry;
        }
    }
    return { bodies: bodies, names: names, crate: crate };
}

// The trail of a point, as in the Mobile Robot sample: a tube around its
// path, drawn by a TrailMesh that follows a node of its own.
function createTrail(name, radius, length, hex, currentScene) {
    const head = new BABYLON.TransformNode(name + '-head', currentScene);
    const trail = new BABYLON.TrailMesh(name, head, currentScene,
        { diameter: radius, length: length, sections: 8, autoStart: false });
    trail.material = unlit(name + '-material', hex, currentScene);
    trail.isPickable = false;
    trail.metadata = { head: head, started: false };
    return trail;
}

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
        trail.reset();
        trail.metadata.started = true;
    }
}

// What is drawn of the sensor and the map: the beams of the last step, the
// points of the last turn of the head, and the map on the floor.
function createDisplay(currentScene) {
    const lines = [];
    for (let i = 0; i < MAX_BEAMS; i++) {
        lines.push([BABYLON.Vector3.Zero(), BABYLON.Vector3.Zero()]);
    }
    const beams = BABYLON.MeshBuilder.CreateLineSystem('lidar-beams', { lines: lines, updatable: true }, currentScene);
    beams.color = BABYLON.Color3.FromHexString('#ef4444');
    beams.alpha = 0.55;
    beams.isPickable = false;
    beams.alwaysSelectAsActiveMesh = true;

    const points = BABYLON.MeshBuilder.CreateBox('lidar-points', { size: POINT_SIZE }, currentScene);
    points.material = unlit('lidar-points-material', '#dc2626', currentScene);
    points.isPickable = false;
    points.alwaysSelectAsActiveMesh = true;
    const count = lidar.config.rays;
    const matrices = new Float32Array(16 * count);
    points.thinInstanceSetBuffer('matrix', matrices, 16, false);

    const texture = new BABYLON.DynamicTexture('map-texture',
        { width: GRID.columns, height: GRID.rows }, currentScene, false, BABYLON.Texture.NEAREST_SAMPLINGMODE);
    texture.hasAlpha = true;
    const floorMap = BABYLON.MeshBuilder.CreateGround('map-on-floor', {
        width: GRID.columns * GRID.cell, height: GRID.rows * GRID.cell
    }, currentScene);
    floorMap.position.set(GRID.minX + GRID.columns * GRID.cell / 2, 0.006,
        GRID.minZ + GRID.rows * GRID.cell / 2);
    const floorMaterial = new BABYLON.StandardMaterial('map-on-floor-material', currentScene);
    floorMaterial.diffuseTexture = texture;
    floorMaterial.emissiveTexture = texture;
    floorMaterial.useAlphaFromDiffuseTexture = true;
    floorMaterial.disableLighting = true;
    floorMaterial.alpha = 0.8;
    floorMap.material = floorMaterial;
    floorMap.isPickable = false;
    // The map is drawn before everything else that is not opaque: the beams
    // and the lines of the shapes lie above it. Without this the order is by
    // distance, and the map hides the beams from some sides.
    floorMap.alphaIndex = 0;
    const image = texture.getContext().createImageData(GRID.columns, GRID.rows);
    return {
        beams: beams, beamLines: lines, beamCount: 0,
        points: points, matrices: matrices, pointIndex: 0,
        texture: texture, floorMap: floorMap, image: image, mapDirty: true,
        panel: document.getElementById('map')
    };
}

function freshScanStats() {
    return { returns: 0, range: 0, near: 0, grazing: 0, nearest: Infinity };
}

function createScene() {
    const currentScene = new BABYLON.Scene(engine);
    currentScene.clearColor = new BABYLON.Color4(0.97, 0.98, 0.99, 1);
    currentScene.enablePhysics(new BABYLON.Vector3(0, -9.81, 0),
        new BABYLON.HavokPlugin(false, havok));
    currentScene.getPhysicsEngine().setTimeStep(TIME_STEP);
    currentScene.getPhysicsEngine().setSubTimeStep(TIME_STEP * 1000);
    const camera = new BABYLON.ArcRotateCamera('camera', -Math.PI / 2 - 0.3, 0.72,
        14.5, new BABYLON.Vector3(0, 0, 0.4), currentScene);
    camera.attachControl(canvas, true);
    camera.lowerRadiusLimit = 3;
    camera.upperRadiusLimit = 30;
    camera.upperBetaLimit = Math.PI / 2.02;
    camera.wheelDeltaPercentage = 0.01;
    const hemi = new BABYLON.HemisphericLight('hemi',
        new BABYLON.Vector3(0, 1, 0), currentScene);
    hemi.intensity = 0.65;
    hemi.groundColor = new BABYLON.Color3(0.4, 0.4, 0.4);
    const sun = new BABYLON.DirectionalLight('sun',
        new BABYLON.Vector3(-0.5, -1, 0.6), currentScene);
    sun.position.set(5, 10, -6);
    sun.intensity = 0.65;
    const shadow = new BABYLON.ShadowGenerator(2048, sun);
    shadow.useBlurExponentialShadowMap = true;
    shadow.blurKernel = 16;
    const ground = BABYLON.MeshBuilder.CreateGround('ground', {
        width: 18, height: 18, subdivisions: 2
    }, currentScene);
    // The lights and the colours are kept low: the map lies on the floor in a
    // pale colour, and the walls and the beams have to stand out from it.
    ground.material = material('ground-material', '#7c8796', currentScene);
    // Only the floor takes shadows. A body that took them was dark all over:
    // the blurred shadow map of a scene of this size shades a body with itself.
    ground.receiveShadows = true;
    // The ground is a flat plane, as in the Mobile Robot sample.
    const groundAggregate = new BABYLON.PhysicsAggregate(
        ground, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: wheelFriction, restitution: 0 }, currentScene);
    groundAggregate.shape.filterMembershipMask = GROUP.ground;
    groundAggregate.shape.filterCollideMask = GROUP.chassis | GROUP.wheel | GROUP.obstacle;
    const lines = [];
    for (let index = -9; index <= 9; index++) {
        lines.push([new BABYLON.Vector3(index, 0.003, -9), new BABYLON.Vector3(index, 0.003, 9)]);
        lines.push([new BABYLON.Vector3(-9, 0.003, index), new BABYLON.Vector3(9, 0.003, index)]);
    }
    const gridLines = BABYLON.MeshBuilder.CreateLineSystem('grid-1m', { lines: lines }, currentScene);
    gridLines.color = BABYLON.Color3.FromHexString('#96a3b3');
    gridLines.isPickable = false;

    const settings = scenarioSettings();
    lidarEnabled = settings.lidar;
    motionCorrection = settings.correction;
    scanMatching = settings.matching;
    mapWithTruth = false;
    avoidanceEnabled = true;
    lidar = LidarModel.create({ noise: rangeNoise, maxRange: maxRange });
    grid = OccupancyGrid.create(GRID);
    matcher = ScanMatcher.create();
    scanMatch = null;
    poseCorrection = ScanMatcher.identity();
    scan = [];
    lastScan = [];
    scanCount = 0;
    scanStats = freshScanStats();
    plan = null;
    steering = null;
    blocked = false;
    quality = null;
    previousSensor = null;
    previousOdometry = null;
    bumper = { name: '', tick: -1000, count: 0, last: '' };
    kicked = false;
    goals = LidarWorld.route.slice();
    goalIndex = 0;
    goalsReached = false;
    odometry = { x: LidarWorld.start.x, z: LidarWorld.start.z, yaw: LidarWorld.start.yaw, distance: 0 };
    hitResult = new BABYLON.PhysicsRaycastResult();

    world = createWorld(currentScene, shadow);
    robot = createRobot(currentScene, shadow, LidarWorld.start);
    robot.ground = groundAggregate;
    // The bumper: Havok reports what the robot touches.
    for (const aggregate of robot.aggregates) {
        aggregate.body.setCollisionCallbackEnabled(true);
        aggregate.body.getCollisionObservable().add(function (event) {
            const name = world.names.get(event.collidedAgainst);
            if (name) {
                // A contact that goes on, or that chatters, is one contact.
                if (physicsTicks - bumper.tick > BUMPER_TICKS || name !== bumper.last) {
                    bumper.count++;
                }
                bumper.name = name;
                bumper.last = name;
                bumper.tick = physicsTicks;
            }
        });
    }
    visibleOutline = LidarWorld.outline(0.025, maxRange, lidar.config.grazing - 5 * DEG)
        .filter(function (point) { return point.name !== 'crate'; });

    display = createDisplay(currentScene);
    display.goalMarker = BABYLON.MeshBuilder.CreateTorus('goal-marker', {
        diameter: 0.44, thickness: 0.03, tessellation: 40
    }, currentScene);
    display.goalMarker.position.y = 0.04;
    display.goalMarker.material = unlit('goal-marker-material', '#8b5cf6', currentScene);
    display.goalMarker.isPickable = false;
    display.odometryMarker = BABYLON.MeshBuilder.CreateDisc('odometry-marker', {
        radius: 0.16, tessellation: 32
    }, currentScene);
    display.odometryMarker.rotation.x = Math.PI / 2;
    display.odometryMarker.position.y = 0.012;
    display.odometryMarker.material = unlit('odometry-marker-material', '#10b981', currentScene);
    display.odometryMarker.isPickable = false;
    // Where the scan matching has the robot. It is hidden while that is the odometry.
    display.estimateMarker = BABYLON.MeshBuilder.CreateDisc('estimate-marker', {
        radius: 0.16, tessellation: 32
    }, currentScene);
    display.estimateMarker.rotation.x = Math.PI / 2;
    display.estimateMarker.position.y = 0.014;
    display.estimateMarker.material = unlit('estimate-marker-material', '#0891b2', currentScene);
    display.estimateMarker.isPickable = false;
    display.physicalMarker = BABYLON.MeshBuilder.CreateDisc('physical-marker', {
        radius: 0.12, tessellation: 32
    }, currentScene);
    display.physicalMarker.rotation.x = Math.PI / 2;
    display.physicalMarker.position.y = 0.016;
    display.physicalMarker.material = unlit('physical-marker-material', '#ef4444', currentScene);
    display.physicalMarker.isPickable = false;
    display.chassisTrail = createTrail('chassis-trail', 0.02, 1200, '#2563eb', currentScene);
    display.odometryTrail = createTrail('odometry-trail', 0.016, 1200, '#10b981', currentScene);

    task = new LidarTask({ enter: function (state) {
        if (state === 'SUCCESS') {
            laps.successes++;
        } else if (state === 'FAIL') {
            laps.failures++;
        }
    } });
    physicsViewer = new BABYLON.Debug.PhysicsViewer(currentScene);
    currentScene.onBeforePhysicsObservable.add(function () { control(TIME_STEP); });
    currentScene.onAfterRenderObservable.add(updateReadouts);
    return currentScene;
}

function forwardDirection() {
    return rotate(new BABYLON.Vector3(0, 0, -1), robot.chassis.rotationQuaternion).normalize();
}

// The robot pose is the midpoint of the drive axle and the chassis heading.
function getPhysicalPose() {
    const left = robot.wheels[0].mesh.position;
    const right = robot.wheels[1].mesh.position;
    return { x: (left.x + right.x) / 2, z: (left.z + right.z) / 2, yaw: physicalYaw };
}

// Where Havok has the sensor: the middle of the head, and how it is turned.
function sensorFrame() {
    const rotation = robot.chassis.rotationQuaternion.clone();
    return {
        origin: robot.chassis.position.add(rotate(new BABYLON.Vector3(0, SENSOR_UP, 0), rotation)),
        rotation: rotation
    };
}

// Where the robot believes to be: its odometry, corrected by the scans when
// the scan matching is on. The navigation and the map go by this pose.
function getEstimatedPose() {
    return ScanMatcher.apply(poseCorrection, odometry);
}

// Whether that pose can differ from the odometry. A correction stays when the
// scan matching is switched off on the way.
function poseIsCorrected() {
    return scanMatching || poseCorrection.x !== 0 || poseCorrection.z !== 0 || poseCorrection.yaw !== 0;
}

// The pose of the sensor on a robot at `pose`.
function sensorPoseOf(pose) {
    return {
        x: pose.x - Math.sin(pose.yaw) * AXLE_OFFSET,
        z: pose.z - Math.cos(pose.yaw) * AXLE_OFFSET,
        yaw: pose.yaw
    };
}

// Where the robot believes the sensor to be.
function estimatedSensorPose() {
    return sensorPoseOf(getEstimatedPose());
}

// The shapes of the hall with the crate where Havok has it.
function currentShapes() {
    const mesh = world.crate.mesh;
    return LidarWorld.shapesWith('crate', {
        x: mesh.position.x, z: mesh.position.z,
        yaw: mesh.rotationQuaternion.toEulerAngles().y
    });
}

// Wheel encoders: the spin of each wheel relative to the chassis, about the
// axle. Positive speed drives the robot forward.
function updateOdometry(dt) {
    const axle = rotate(BABYLON.Axis.X, robot.chassis.rotationQuaternion);
    const chassisRate = robot.chassisAggregate.body.getAngularVelocity().dot(axle);
    actualWheelSpeedLeft = chassisRate -
        robot.wheels[0].aggregate.body.getAngularVelocity().dot(axle);
    actualWheelSpeedRight = chassisRate -
        robot.wheels[1].aggregate.body.getAngularVelocity().dot(axle);
    const twist = DifferentialDrive.twist(actualWheelSpeedLeft, actualWheelSpeedRight);
    // Integrate along the heading at the middle of the step.
    const heading = odometry.yaw + twist.angular * dt / 2;
    odometry.x += -Math.sin(heading) * twist.linear * dt;
    odometry.z += -Math.cos(heading) * twist.linear * dt;
    odometry.yaw = DifferentialDrive.wrapAngle(odometry.yaw + twist.angular * dt);
    odometry.distance += Math.abs(twist.linear * dt);
}

// The beams that fire in this step. Each one is a ray of Havok against the
// collision shapes, from where the sensor was at the moment the beam fired:
// between its place one step ago and its place now.
function scanStep(dt) {
    const now = sensorFrame();
    const wheels = sensorPoseOf(odometry);
    if (!previousSensor) {
        previousSensor = now;
        previousOdometry = wheels;
    }
    if (!lidarEnabled) {
        previousSensor = now;
        previousOdometry = wheels;
        display.beamCount = 0;
        return;
    }
    const physics = scene.getPhysicsEngine();
    const query = { membership: GROUP.chassis, collideWith: GROUP.obstacle };
    const beams = lidar.advance(dt);
    display.beamCount = 0;
    for (const beam of beams) {
        const origin = BABYLON.Vector3.Lerp(previousSensor.origin, now.origin, beam.fraction);
        const rotation = BABYLON.Quaternion.Slerp(previousSensor.rotation, now.rotation, beam.fraction);
        const direction = rotate(
            new BABYLON.Vector3(-Math.sin(beam.angle), 0, -Math.cos(beam.angle)), rotation);
        const end = origin.add(direction.scale(lidar.config.maxRange));
        physics.raycastToRef(origin, end, hitResult, query);
        let truth = null;
        let cosine = 1;
        if (hitResult.hasHit) {
            truth = hitResult.hitDistance;
            cosine = Math.abs(BABYLON.Vector3.Dot(direction, hitResult.hitNormalWorld));
        }
        const measured = lidar.measure(truth, cosine);
        const ray = {
            index: beam.index,
            angle: beam.angle,
            range: measured.range,
            reason: measured.reason,
            truth: truth,
            cosine: cosine,
            // The pose of the sensor when the beam fired, as Havok has it and
            // as the odometry has it, before any correction.
            pose: { x: origin.x, z: origin.z, yaw: Math.atan2(-direction.x, -direction.z) - beam.angle },
            odometry: LidarModel.between(previousOdometry, wheels, beam.fraction),
            time: (physicsTicks + beam.fraction) * TIME_STEP
        };
        scan.push(ray);
        if (measured.range === null) {
            scanStats[measured.reason]++;
        } else {
            scanStats.returns++;
            scanStats.nearest = Math.min(scanStats.nearest, measured.range);
        }
        showBeam(origin, direction, measured.range);
        if (rayObserver) {
            rayObserver(ray);
        }
        if (beam.last) {
            completeScan();
        }
    }
    previousSensor = now;
    previousOdometry = wheels;
}

// Lays the finished scan over the map as it is so far. What the scan has to be
// shifted and turned to fit goes into the correction of the pose. A scan that
// does not fit leaves the correction as it is, and the odometry goes on alone.
function matchScan(finished) {
    const end = finished[finished.length - 1];
    const points = [];
    for (const ray of finished) {
        if (ray.range !== null) {
            const pose = ScanMatcher.apply(poseCorrection, motionCorrection ? ray.odometry : end.odometry);
            points.push(LidarModel.endpoint(pose, ray.angle, ray.range));
        }
    }
    const guess = ScanMatcher.apply(poseCorrection, end.odometry);
    scanMatch = matcher.match(grid, points, guess);
    if (scanMatch.accepted) {
        poseCorrection = ScanMatcher.correctionBetween(end.odometry,
            { x: guess.x + scanMatch.x, z: guess.z + scanMatch.z, yaw: guess.yaw + scanMatch.yaw });
    }
}

// One turn of the head is complete: it corrects the pose, it goes into the
// map, and the avoidance looks at the map.
function completeScan() {
    const finished = scan;
    scan = [];
    if (!finished.length) {
        return;
    }
    if (scanMatching) {
        matchScan(finished);
    }
    const end = finished[finished.length - 1];
    for (const ray of finished) {
        // A beam that did not come back says nothing: it may have gone out of
        // range, or met a surface too flat to reflect it.
        if (ray.range === null) {
            continue;
        }
        // With the motion correction each beam is drawn from where the robot
        // was when it fired. Without it the whole scan is drawn from where
        // the robot was at its end.
        const source = motionCorrection ? ray : end;
        const pose = mapWithTruth ? source.pose : ScanMatcher.apply(poseCorrection, source.odometry);
        const point = LidarModel.endpoint(pose, ray.angle, ray.range);
        grid.insertRay(pose.x, pose.z, point.x, point.z, true);
    }
    lastScan = finished;
    lastScan.stats = scanStats;
    scanStats = freshScanStats();
    scanCount++;
    display.mapDirty = true;
    updatePlan();
    if (scanCount % 5 === 0) {
        quality = mapQuality();
    }
}

// How good the map is, against the shapes of the hall: how far its occupied
// cells are from the nearest true surface, and how much of the surface that
// the sensor can see from the route has an occupied cell on it.
function mapQuality() {
    const shapes = currentShapes();
    const errors = grid.occupiedCells().map(function (cell) {
        return LidarWorld.distanceToSurface(cell.x, cell.z, shapes);
    }).sort(function (a, b) { return a - b; });
    let covered = 0;
    for (const point of visibleOutline) {
        if (grid.occupiedNear(point.x, point.z, 1)) {
            covered++;
        }
    }
    const counts = grid.counts();
    return {
        cells: errors.length,
        meanError: errors.length ? errors.reduce(function (sum, value) { return sum + value; }, 0) / errors.length : 0,
        p95Error: errors.length ? errors[Math.floor(errors.length * 0.95)] : 0,
        maximumError: errors.length ? errors[errors.length - 1] : 0,
        coverage: visibleOutline.length ? covered / visibleOutline.length : 0,
        freeArea: counts.free * GRID.cell * GRID.cell
    };
}

function currentGoal() {
    return goals[Math.min(goalIndex, goals.length - 1)];
}

// Asks the avoidance which way to drive, from the map and the estimated pose.
function updatePlan() {
    if (!avoidanceEnabled || goalIndex >= goals.length) {
        plan = null;
        return;
    }
    const goal = currentGoal();
    const pose = getEstimatedPose();
    const dx = goal.x - pose.x;
    const dz = goal.z - pose.z;
    plan = ObstacleAvoidance.plan(grid, sensorPoseOf(pose), pose.yaw,
        Math.atan2(-dx, -dz), Math.hypot(dx, dz), steering);
    if (plan.direction !== null) {
        steering = plan.direction;
    }
}

// Highest speed from which a stop within `distance` is still possible.
function brakingSpeed(distance, acceleration) {
    return Math.sqrt(2 * BRAKING_SHARE * acceleration * Math.max(0, distance));
}

// A push on the crate, low on its side, as a foot would give it.
function kickCrate() {
    kicked = true;
    const mesh = world.crate.mesh;
    world.crate.aggregate.body.applyImpulse(
        new BABYLON.Vector3(-KICK_IMPULSE, 0, 0), mesh.position.clone());
}

// Desired forward and turning speed on the lap. The robot knows where it is
// from its odometry and its scans, and what is around it from its map.
function navigationCommand() {
    blocked = false;
    if (!task || task.state !== 'DRIVE') {
        return { linear: 0, angular: 0 };
    }
    if (goalIndex >= goals.length) {
        goalsReached = true;
        return { linear: 0, angular: 0 };
    }
    const goal = goals[goalIndex];
    const pose = getEstimatedPose();
    const dx = goal.x - pose.x;
    const dz = goal.z - pose.z;
    const distance = Math.hypot(dx, dz);
    const last = goalIndex === goals.length - 1;
    if (distance < (last ? FINAL_TOLERANCE : GOAL_TOLERANCE)) {
        goalIndex++;
        steering = null;
        if (scenario === 'moved-crate' && goalIndex === 1 && !kicked) {
            kickCrate();
        }
        updatePlan();
        return navigationCommand();
    }
    // Keep the speed through the waypoints and brake only for the final goal.
    let remaining = distance;
    for (let index = goalIndex; index < goals.length - 1; index++) {
        remaining += Math.hypot(goals[index + 1].x - goals[index].x, goals[index + 1].z - goals[index].z);
    }
    let direction = Math.atan2(-dx, -dz);
    let limit = MAX_LINEAR_SPEED;
    if (plan && avoidanceEnabled) {
        if (plan.blocked) {
            blocked = true;
            return { linear: 0, angular: 0 };
        }
        if (plan.avoiding) {
            direction = plan.direction;
        }
        limit = Math.min(limit, brakingSpeed(plan.ahead, LINEAR_ACCELERATION));
    }
    const headingError = DifferentialDrive.wrapAngle(direction - pose.yaw);
    const linear = Math.min(limit, brakingSpeed(remaining, LINEAR_ACCELERATION)) *
        Math.max(0.1, Math.cos(headingError));
    // Close to the goal the bearing is ill-defined, so the turn is faded out.
    const angular = BABYLON.Scalar.Clamp(
        headingError * 1.8, -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED) * Math.min(1, distance / 0.15);
    return { linear: linear, angular: angular };
}

function updateWheelMotors(dt) {
    const desired = autoDemo ? navigationCommand() : {
        linear: targetLinearSpeed,
        angular: targetAngularSpeed
    };
    commandLinear += BABYLON.Scalar.Clamp(desired.linear - commandLinear,
        -LINEAR_ACCELERATION * dt, LINEAR_ACCELERATION * dt);
    commandAngular += BABYLON.Scalar.Clamp(desired.angular - commandAngular,
        -ANGULAR_ACCELERATION * dt, ANGULAR_ACCELERATION * dt);
    const speeds = DifferentialDrive.wheelSpeeds(commandLinear, commandAngular);
    robot.wheels[0].targetSpeed = BABYLON.Scalar.Clamp(speeds.left, -8, 8);
    robot.wheels[1].targetSpeed = BABYLON.Scalar.Clamp(speeds.right, -8, 8);
    robot.wheels.forEach(function (wheel) {
        wheel.constraint.setAxisMotorTarget(wheel.motorAxis, -wheel.targetSpeed);
    });
}

// One step of the controller, before each step of Havok: read the encoders
// and the LiDAR, then command the wheels.
function control(dt) {
    physicalYaw = DifferentialDrive.wrapAngle(robot.chassis.rotationQuaternion.toEulerAngles().y);
    updateOdometry(dt);
    scanStep(dt);
    updateWheelMotors(dt);
    if (autoDemo) {
        task.update(dt, {
            speed: robot.chassisAggregate.body.getLinearVelocity().length(),
            goalsReached: goalsReached,
            collision: physicsTicks - bumper.tick <= 2 ? bumper.name : '',
            blocked: blocked
        });
        if (task.done) {
            demoWait += dt;
            if (demoWait > DEMO_PAUSE_SECONDS && !resetPending) {
                // The next stage needs a new scene, which cannot be made in
                // the middle of a step.
                resetPending = true;
                setTimeout(nextStage, 0);
            }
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

function showBeam(origin, direction, range) {
    if (display.beamCount < MAX_BEAMS) {
        const line = display.beamLines[display.beamCount++];
        line[0].copyFrom(origin);
        line[1].copyFrom(origin.add(direction.scale(range === null ? 0.3 : range)));
    }
    const at = display.pointIndex * 16;
    display.pointIndex = (display.pointIndex + 1) % lidar.config.rays;
    display.matrices.fill(0, at, at + 16);
    if (range !== null) {
        const point = origin.add(direction.scale(range));
        display.matrices[at] = 1;
        display.matrices[at + 5] = 1;
        display.matrices[at + 10] = 1;
        display.matrices[at + 12] = point.x;
        display.matrices[at + 13] = point.y;
        display.matrices[at + 14] = point.z;
        display.matrices[at + 15] = 1;
    }
}

// The map as a picture: on the floor of the scene, and in the panel with the
// robot and the route drawn over it. In the panel +X is to the right and +Z
// up, as the camera sees the hall at the start.
function drawMap() {
    grid.paint(display.image.data);
    const context = display.texture.getContext();
    context.putImageData(display.image, 0, 0);
    display.texture.update(false);

    const panel = display.panel;
    const pen = panel.getContext('2d');
    const scale = panel.width / GRID.columns;
    pen.setTransform(1, 0, 0, 1, 0, 0);
    pen.fillStyle = '#5b6878';
    pen.fillRect(0, 0, panel.width, panel.height);
    pen.imageSmoothingEnabled = false;
    // Row 0 of the grid is the smallest Z, which is the bottom of the panel.
    pen.setTransform(scale, 0, 0, -scale, 0, panel.height);
    pen.drawImage(context.canvas, 0, 0);
    const toCell = function (x, z) {
        return [(x - GRID.minX) / GRID.cell, (z - GRID.minZ) / GRID.cell];
    };
    pen.lineWidth = 1.2 / scale * 2;
    pen.strokeStyle = '#8b5cf6';
    pen.setLineDash([6, 5]);
    pen.beginPath();
    pen.moveTo.apply(pen, toCell(LidarWorld.start.x, LidarWorld.start.z));
    for (const goal of goals) {
        pen.lineTo.apply(pen, toCell(goal.x, goal.z));
    }
    pen.stroke();
    pen.setLineDash([]);
    // The history is in map coordinates and is never passed to the planner.
    const physical = getPhysicalPose();
    const estimate = getEstimatedPose();
    const path = display.mapPath || (display.mapPath = []);
    const prev = path[path.length - 1];
    const pair = [...toCell(physical.x, physical.z), ...toCell(odometry.x, odometry.z),
        ...toCell(estimate.x, estimate.z)];
    if (!prev || pair.some((v, i) => Math.abs(v - prev[i]) >= 0.5)) {
        path.push(pair);
        if (path.length > 4096) path.shift();
    }
    if (document.getElementById('map-paths').checked) {
        pen.save();
        pen.lineWidth = 2.5 / pen.getTransform().a;
        for (const offset of poseIsCorrected() ? [0, 2, 4] : [0, 2]) {
            pen.strokeStyle = ['#ef4444', '#10b981', '#0891b2'][offset / 2];
            if (offset) pen.setLineDash([4, 3]);
            pen.beginPath();
            for (const point of path) pen.lineTo(point[offset], point[offset + 1]);
            pen.stroke();
        }
        pen.restore();
    }
    const dot = function (pose, radius, color) {
        const at = toCell(pose.x, pose.z);
        pen.fillStyle = color;
        pen.beginPath();
        pen.arc(at[0], at[1], radius, 0, 2 * Math.PI);
        pen.fill();
        pen.strokeStyle = color;
        pen.beginPath();
        pen.moveTo(at[0], at[1]);
        pen.lineTo(at[0] - Math.sin(pose.yaw) * radius * 3, at[1] - Math.cos(pose.yaw) * radius * 3);
        pen.stroke();
    };
    dot(odometry, 5, '#10b981');
    if (poseIsCorrected()) {
        dot(estimate, 5, '#0891b2');
    }
    dot(physical, 3.5, '#ef4444');
    if (plan && plan.direction !== null && autoDemo && task.state === 'DRIVE') {
        const at = toCell(estimatedSensorPose().x, estimatedSensorPose().z);
        pen.strokeStyle = '#f59e0b';
        pen.beginPath();
        pen.moveTo(at[0], at[1]);
        pen.lineTo(at[0] - Math.sin(plan.direction) * 24, at[1] - Math.cos(plan.direction) * 24);
        pen.stroke();
    }
    display.mapDirty = false;
}

function millimetres(value) {
    return (value * 1000).toFixed(0) + ' mm';
}

function updateReadouts() {
    const physical = getPhysicalPose();
    const goal = currentGoal();
    display.goalMarker.position.x = goal.x;
    display.goalMarker.position.z = goal.z;
    display.odometryMarker.position.x = odometry.x;
    display.odometryMarker.position.z = odometry.z;
    const estimate = getEstimatedPose();
    display.estimateMarker.position.x = estimate.x;
    display.estimateMarker.position.z = estimate.z;
    display.estimateMarker.setEnabled(poseIsCorrected() && document.getElementById('odometry-display').checked);
    display.physicalMarker.position.x = physical.x;
    display.physicalMarker.position.z = physical.z;
    if (!paused) {
        extendTrail(display.odometryTrail, display.odometryMarker.position);
        extendTrail(display.chassisTrail, display.physicalMarker.position);
    }
    // The head looks where its last beam went.
    robot.head.rotation.y = lidarEnabled ? lidar.beamAngle(lidar.fired) : 0;
    for (let i = display.beamCount; i < MAX_BEAMS; i++) {
        display.beamLines[i][0].copyFrom(display.beamLines[0][0]);
        display.beamLines[i][1].copyFrom(display.beamLines[0][0]);
    }
    BABYLON.MeshBuilder.CreateLineSystem('lidar-beams', { lines: display.beamLines, instance: display.beams });
    display.points.thinInstanceBufferUpdated('matrix');
    if (display.mapDirty) {
        drawMap();
    }

    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    text('demo-stage', autoDemo ? scenarioSettings().label : 'Auto Demo is off: drive with the two sliders.');
    text('task-state', autoDemo ? task.state : 'MANUAL');
    text('lap-time', task.elapsed.toFixed(1) + ' s');
    text('goal-progress', Math.min(goalIndex, goals.length) + ' / ' + goals.length);
    text('task-counts', laps.successes + ' / ' + laps.failures);
    text('task-failure', task.lastFailure || '--');
    const stats = lastScan.stats;
    text('lidar-scans', lidarEnabled
        ? lidar.config.scanRate.toFixed(0) + ' turns/s, ' + lidar.config.rays + ' beams, ' + scanCount + ' scans'
        : 'switched off');
    text('lidar-returns', stats
        ? stats.returns + ' of ' + lastScan.length + ' (out of range ' + stats.range +
            ', too flat ' + stats.grazing + ')' : '--');
    text('lidar-nearest', stats && isFinite(stats.nearest) ? stats.nearest.toFixed(2) + ' m' : '--');
    text('physical-pose', physical.x.toFixed(2) + ' / ' + physical.z.toFixed(2) + ' m, ' +
        (physical.yaw / DEG).toFixed(1) + ' deg');
    text('odometry-pose', odometry.x.toFixed(2) + ' / ' + odometry.z.toFixed(2) + ' m, ' +
        (odometry.yaw / DEG).toFixed(1) + ' deg');
    const poseError = function (pose) {
        return millimetres(Math.hypot(physical.x - pose.x, physical.z - pose.z)) +
            ' / ' + (DifferentialDrive.wrapAngle(physical.yaw - pose.yaw) / DEG).toFixed(1) + ' deg';
    };
    text('pose-error', poseError(odometry));
    text('estimate-error', poseIsCorrected() ? poseError(estimate) : '--');
    text('scan-match', !scanMatching ? 'switched off' : !scanMatch ? '--'
        : scanMatch.accepted ? (scanMatch.share * 100).toFixed(0) + ' % of the points on walls' : scanMatch.reason);
    text('map-cells', quality ? quality.cells + ' occupied cells, ' + quality.freeArea.toFixed(1) + ' m^2 free' : '--');
    text('map-error', quality && quality.cells
        ? millimetres(quality.meanError) + ' / ' + millimetres(quality.p95Error) : '--');
    text('map-coverage', quality ? (quality.coverage * 100).toFixed(0) + ' %' : '--');
    text('steering', !autoDemo || task.state !== 'DRIVE' ? '--'
        : blocked ? 'no open direction'
            : plan && plan.avoiding ? 'around an obstacle' : 'toward the waypoint');
    text('clearance', plan && isFinite(plan.nearest)
        ? (plan.nearest - ObstacleAvoidance.defaults.radius).toFixed(2) + ' m' : '--');
    text('bumper', bumper.count + (bumper.last ? ' (' + bumper.last + ')' : ''));
    text('time', (physicsTicks * TIME_STEP).toFixed(1) + ' s');
}

function setDemo(enabled) {
    autoDemo = enabled;
    demoWait = 0;
    resetPending = false;
    document.getElementById('demo').checked = enabled;
    for (const id of ['linear-speed', 'angular-speed']) {
        document.getElementById(id).disabled = enabled;
    }
    if (!enabled) {
        targetLinearSpeed = 0;
        targetAngularSpeed = 0;
        syncSliders();
    }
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
    updateReadouts();
}

function shapeBodies() {
    return robot.aggregates.concat([robot.ground]).concat(
        world.bodies.map(function (entry) { return entry.aggregate; }));
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const aggregate of shapeBodies()) {
        if (visible) {
            const mesh = physicsViewer.showBody(aggregate.body);
            if (mesh && mesh.material) {
                mesh.material.alpha = SHAPE_ALPHA;
            }
        } else {
            physicsViewer.hideBody(aggregate.body);
        }
    }
}

function setLidar(enabled) {
    lidarEnabled = enabled;
    if (!enabled) {
        scan = [];
        plan = null;
        display.matrices.fill(0);
    }
}

function setRangeNoise(value) {
    rangeNoise = value;
    lidar.config.noise = value;
}

function setMaxRange(value) {
    maxRange = value;
    lidar.config.maxRange = value;
}

function clearMap() {
    display.mapPath = [];
    grid.clear();
    quality = null;
    display.mapDirty = true;
}

// A new scene. The Auto Demo keeps its count of laps from stage to stage.
function resetSimulation(keepLaps) {
    if (display) display.mapPath = [];
    if (keepLaps !== true) {
        laps = { successes: 0, failures: 0 };
    }
    display.chassisTrail.dispose();
    display.odometryTrail.dispose();
    physicsViewer.dispose();
    robot.constraints.forEach(function (constraint) { constraint.dispose(); });
    shapeBodies().forEach(function (aggregate) { aggregate.dispose(); });
    scene.dispose();
    actualWheelSpeedLeft = 0;
    actualWheelSpeedRight = 0;
    physicalYaw = 0;
    physicsTicks = 0;
    targetLinearSpeed = 0;
    targetAngularSpeed = 0;
    commandLinear = 0;
    commandAngular = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
    rangeNoise = LidarModel.defaults.noise;
    maxRange = LidarModel.defaults.maxRange;
    wheelFriction = scenarioSettings().friction;
    scene = createScene();
    syncControls();
}

function syncSliders() {
    const set = function (id, value, label) {
        document.getElementById(id).value = value;
        document.getElementById(id + '-value').textContent = label;
    };
    set('linear-speed', targetLinearSpeed, targetLinearSpeed.toFixed(2) + ' m/s');
    set('angular-speed', targetAngularSpeed, targetAngularSpeed.toFixed(2) + ' rad/s');
    set('noise', rangeNoise * 1000, (rangeNoise * 1000).toFixed(0) + ' mm');
    set('max-range', maxRange, maxRange.toFixed(1) + ' m');
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('lidar').checked = lidarEnabled;
    document.getElementById('correction').checked = motionCorrection;
    document.getElementById('matching').checked = scanMatching;
    document.getElementById('truth').checked = mapWithTruth;
    document.getElementById('avoidance').checked = avoidanceEnabled;
    for (const id of ['shapes', 'beams', 'points', 'floor-map', 'odometry-display', 'trail']) {
        document.getElementById(id).checked = true;
    }
    document.getElementById('pause').textContent = 'Pause';
    syncSliders();
    setDemo(true);
    setPhysicsShapes(true);
    updateReadouts();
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
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
    });
    document.getElementById('lidar').addEventListener('change', function (event) {
        setLidar(event.target.checked);
    });
    document.getElementById('correction').addEventListener('change', function (event) {
        motionCorrection = event.target.checked;
    });
    // Switched off, the pose keeps the correction that it has, and the odometry
    // goes on alone from there.
    document.getElementById('matching').addEventListener('change', function (event) {
        scanMatching = event.target.checked;
        scanMatch = null;
        display.mapDirty = true;
    });
    document.getElementById('truth').addEventListener('change', function (event) {
        mapWithTruth = event.target.checked;
    });
    document.getElementById('avoidance').addEventListener('change', function (event) {
        avoidanceEnabled = event.target.checked;
        plan = null;
    });
    document.getElementById('linear-speed').addEventListener('input', function (event) {
        targetLinearSpeed = Number(event.target.value);
        syncSliders();
    });
    document.getElementById('angular-speed').addEventListener('input', function (event) {
        targetAngularSpeed = Number(event.target.value);
        syncSliders();
    });
    document.getElementById('noise').addEventListener('input', function (event) {
        setRangeNoise(Number(event.target.value) / 1000);
        syncSliders();
    });
    document.getElementById('max-range').addEventListener('input', function (event) {
        setMaxRange(Number(event.target.value));
        syncSliders();
    });
    document.getElementById('clear-map').addEventListener('click', clearMap);
    document.getElementById('shapes').addEventListener('change', function (event) {
        setPhysicsShapes(event.target.checked);
    });
    document.getElementById('beams').addEventListener('change', function (event) {
        display.beams.setEnabled(event.target.checked);
    });
    document.getElementById('points').addEventListener('change', function (event) {
        display.points.setEnabled(event.target.checked);
    });
    document.getElementById('floor-map').addEventListener('change', function (event) {
        display.floorMap.setEnabled(event.target.checked);
    });
    document.getElementById('map-paths').addEventListener('change', drawMap);
    document.getElementById('odometry-display').addEventListener('change', function (event) {
        display.odometryMarker.setEnabled(event.target.checked);
        display.physicalMarker.setEnabled(event.target.checked);
        display.odometryTrail.setEnabled(event.target.checked);
    });
    document.getElementById('trail').addEventListener('change', function (event) {
        display.chassisTrail.setEnabled(event.target.checked);
    });
    document.getElementById('pause').addEventListener('click', function () {
        setPaused(!paused);
    });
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
