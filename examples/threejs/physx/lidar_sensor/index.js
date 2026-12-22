import { THREE, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage, ShapeViewer,
    material, syncObject, disposeObject, objectCount, leftHandedView, bodyVelocity,
    pointFromLeftHanded, rotationFromLeftHanded, Trail } from '../physx-common.js';

const TIME_STEP = 1 / 120;
const DEG = Math.PI / 180;
const GRAVITY = -9.81;
const WHEEL_TORQUE = 30;
// A PhysX cylinder is a convex hull; with this many sides the wheel rolls
// without a noticeable bump, as in the Mobile Robot sample.
const WHEEL_SEGMENTS = 64;
// Solver iterations (position, velocity) of the robot, as in the Mobile Robot
// sample.
const SOLVER_ITERATIONS = [16, 4];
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
// PhysX makes contacts, and reports a touch, within the sum of the contact
// offsets of two shapes (2 cm each by default). The robot and the hall get a
// small offset, so that the bumper counts only real touches, as with Havok.
const CONTACT_OFFSET = 0.002;
// A hit further away is cast again from this distance in front of it (see castBeam).
const REFINE_DISTANCE = 0.5;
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

const canvas = document.getElementById('c');
let stage;
let world;
let group;
let robot;
let hall;
let viewer;
let task;
let lidar;
let grid;
let caster;
let meshes = [];
let running = false;
let lastFrame = null;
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
let display;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    running = false;
}

function unlit(hex) {
    return new THREE.MeshBasicMaterial({ color: new THREE.Color(hex) });
}

function rotate(vector, quaternion) {
    const result = new LeftHanded.Vector3();
    vector.rotateByQuaternionToRef(quaternion, result);
    return result;
}

// Angular velocity of a body in the left-handed frame: a mirrored axial
// vector, so X and Y change sign.
function angularVelocity(body) {
    const w = body.actor.getAngularVelocity();
    return new LeftHanded.Vector3(-w.x, -w.y, w.z);
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

function addMesh(body, geometry, color) {
    const mesh = new THREE.Mesh(geometry, material(color));
    // Only the floor takes shadows, as in the Babylon.js sample.
    mesh.castShadow = true;
    group.add(mesh);
    meshes.push({ body: body, mesh: mesh });
    return mesh;
}

// The robot of the Mobile Robot sample, with a LiDAR on its chassis. `start`
// is where the midpoint of the drive axle stands; the robot looks along -Z
// (left-handed). The chassis is the root of a floating articulation; each
// drive wheel turns on a revolute joint whose velocity drive is torque
// limited, and the caster ball hangs on a ball joint.
function createRobot(start) {
    const result = { wheels: [] };
    const articulation = new Articulation(world, SOLVER_ITERATIONS, true);
    const touch = { report: true, contactOffset: CONTACT_OFFSET };
    const chassis = articulation.addLink('robot-chassis', null,
        pointFromLeftHanded(new LeftHanded.Vector3(start.x, 0.42, start.z - AXLE_OFFSET)), new THREE.Quaternion(), CHASSIS_MASS,
        [Object.assign({ type: 'box', size: [0.82, 0.30, 1.12], friction: 0.75, group: GROUP.chassis,
            mask: GROUP.ground | GROUP.obstacle }, touch)], [0.08, 0.3]);
    const chassisMesh = addMesh(chassis, new THREE.BoxGeometry(0.82, 0.30, 1.12), '#387ace');
    const wheelTurn = rotationFromLeftHanded(LeftHanded.Quaternion.RotationAxis(LeftHanded.Axis.Z, -Math.PI / 2));
    const radius = DifferentialDrive.constants.wheelRadius;
    for (const entry of [{ name: 'left-wheel', side: -1, color: '#f2c94c' }, { name: 'right-wheel', side: 1, color: '#41b6c4' }]) {
        const center = pointFromLeftHanded(new LeftHanded.Vector3(
            start.x + entry.side * DifferentialDrive.constants.wheelSeparation / 2, radius, start.z));
        const body = articulation.addLink(entry.name, chassis, center, wheelTurn, 0.45,
            [Object.assign({ type: 'cylinder', radius: radius, height: 0.12, segments: WHEEL_SEGMENTS, friction: wheelFriction,
                group: GROUP.wheel, mask: GROUP.ground | GROUP.obstacle }, touch)], [0.02, 0.08]);
        // A positive turn about +X rolls the wheel toward +Z of the scene,
        // which is forward (-Z) in the left-handed frame.
        const record = articulation.revoluteFromBuild(body, center, new THREE.Vector3(1, 0, 0),
            { min: null, max: null, torque: WHEEL_TORQUE });
        addMesh(body, new THREE.CylinderGeometry(radius, radius, 0.12, 40), entry.color);
        result.wheels.push({ name: entry.name, side: entry.side, body: body, mesh: leftHandedView(body), record: record,
            targetSpeed: 0 });
    }
    const casterCenter = pointFromLeftHanded(new LeftHanded.Vector3(start.x, 0.12, start.z - 0.46 - AXLE_OFFSET));
    caster = articulation.addLink('caster-wheel', chassis, casterCenter, new THREE.Quaternion(), 0.25,
        [Object.assign({ type: 'sphere', radius: 0.12, friction: 0.3, group: GROUP.wheel, mask: GROUP.ground | GROUP.obstacle }, touch)]);
    articulation.spherical(caster, casterCenter);
    addMesh(caster, new THREE.SphereGeometry(0.12, 24, 16), '#64748b');
    articulation.finish();

    // The LiDAR is drawn, not simulated as a body: a mast, and a head that
    // turns with the beam. Its rays start in the middle of the head. In the
    // mirrored scene the front of the robot is +Z of the chassis.
    const mast = new THREE.Mesh(new THREE.CylinderGeometry(0.03, 0.03, SENSOR_UP - 0.15, 16), material('#334155'));
    mast.position.y = 0.15 + (SENSOR_UP - 0.15) / 2;
    const head = new THREE.Mesh(new THREE.CylinderGeometry(0.09, 0.09, 0.08, 32), material('#1e293b'));
    head.position.y = SENSOR_UP;
    const lens = new THREE.Mesh(new THREE.BoxGeometry(0.07, 0.04, 0.02), unlit('#ef4444'));
    lens.position.z = 0.085;
    head.add(lens);
    chassisMesh.add(mast, head);
    for (const mesh of [mast, head, lens]) {
        mesh.castShadow = true;
    }
    result.articulation = articulation;
    result.chassisBody = chassis;
    result.chassis = leftHandedView(chassis);
    result.bodies = articulation.links.slice();
    result.head = head;
    return result;
}

// The hall: a PhysX body for every shape of LidarWorld.
function createHall() {
    const colors = { wall: '#8f9bab', rack: '#c08a2b', pillar: '#475569', corner: '#74808f', crate: '#ef6b4a' };
    const bodies = [];
    const names = new Map();
    let crate = null;
    for (const shape of LidarWorld.shapes) {
        const common = {
            friction: shape.movable ? 0.5 : 0.8, contactOffset: CONTACT_OFFSET, group: GROUP.obstacle,
            mask: GROUP.chassis | GROUP.wheel | GROUP.obstacle | (shape.movable ? GROUP.ground : 0)
        };
        const position = pointFromLeftHanded(new LeftHanded.Vector3(shape.x, shape.height / 2, shape.z));
        let spec;
        let geometry;
        let rotation;
        if (shape.type === 'cylinder') {
            // The round pillar is a capsule, as in the Babylon.js sample: a ray
            // of PhysX meets a capsule on its true radius. PhysX has no
            // cylinder, and a hull of at most 255 points lies up to 0.1 mm
            // inside the radius of 0.35 m. The capsule stands on the floor
            // with its lower dome below it.
            spec = Object.assign({ type: 'capsule', radius: shape.radius, height: shape.height }, common);
            geometry = new THREE.CapsuleGeometry(shape.radius, shape.height, 12, 48);
            rotation = new THREE.Quaternion();
        } else {
            spec = Object.assign({ type: 'box', size: [shape.width, shape.height, shape.depth] }, common);
            geometry = new THREE.BoxGeometry(shape.width, shape.height, shape.depth);
            rotation = rotationFromLeftHanded(LeftHanded.Quaternion.RotationAxis(LeftHanded.Axis.Y, shape.yaw || 0));
        }
        const body = shape.movable
            ? world.addDynamic(shape.name, position, rotation, shape.mass, [spec])
            : world.addStatic(shape.name, position, rotation, [spec]);
        const kind = shape.name.startsWith('wall') ? 'wall' : shape.name;
        addMesh(body, geometry, colors[kind]);
        names.set(body, kind);
        const entry = { shape: shape, body: body, mesh: leftHandedView(body) };
        bodies.push(entry);
        if (shape.movable) {
            crate = entry;
        }
    }
    return { bodies: bodies, names: names, crate: crate };
}

// The ray casts of the LiDAR: PhysX scene queries with objects that are made
// once per scene and used for every beam.
function createRaycaster() {
    const PhysX = world.PhysX;
    return { PhysX: PhysX, origin: new PhysX.PxVec3(0, 0, 0), unit: new PhysX.PxVec3(0, 0, 1),
        hits: new PhysX.PxRaycastBuffer10() };
}

function releaseRaycaster(raycaster) {
    raycaster.PhysX.destroy(raycaster.hits);
    raycaster.PhysX.destroy(raycaster.origin);
    raycaster.PhysX.destroy(raycaster.unit);
}

// The nearest shape of the hall on a ray (left-handed origin and unit
// direction): { distance, cosine } or null. The ray is mirrored into the
// scene of PhysX; the cosine between the ray and the normal of the surface
// is the same in both frames. A hit further away than REFINE_DISTANCE is
// cast a second time from REFINE_DISTANCE in front of it: PhysX solves the
// ray against the round pillar from the origin of the ray in single
// precision, and a long ray that grazes the pillar loses up to 0.3 mm to
// cancellation. The second ray starts close to the surface and keeps the
// error near that of the boxes.
function castBeam(origin, direction, length) {
    let result = nearestHit(origin, direction, 0, length);
    if (result && result.distance > REFINE_DISTANCE) {
        const skip = result.distance - REFINE_DISTANCE;
        const closer = nearestHit(origin, direction, skip, 2 * REFINE_DISTANCE);
        if (closer) {
            result = { distance: skip + closer.distance, cosine: closer.cosine };
        }
    }
    return result;
}

function nearestHit(origin, direction, skip, length) {
    const raycaster = robot.raycaster;
    raycaster.origin.x = origin.x + skip * direction.x;
    raycaster.origin.y = origin.y + skip * direction.y;
    raycaster.origin.z = -(origin.z + skip * direction.z);
    raycaster.unit.x = direction.x;
    raycaster.unit.y = direction.y;
    raycaster.unit.z = -direction.z;
    let result = null;
    const hits = raycaster.hits;
    // These bindings report the hits as touches, so the nearest is chosen.
    if (world.scene.raycast(raycaster.origin, raycaster.unit, length, hits)) {
        for (let i = 0; i < hits.getNbAnyHits(); i++) {
            const hit = hits.getAnyHit(i);
            if (!hall.names.has(world.shapeOwners.get(hit.shape.ptr)) || (result && hit.distance >= result.distance)) {
                continue;
            }
            const normal = hit.normal;
            result = { distance: hit.distance,
                cosine: Math.abs(direction.x * normal.x + direction.y * normal.y - direction.z * normal.z) };
        }
    }
    return result;
}

// What is drawn of the sensor and the map: the beams of the last step, the
// points of the last turn of the head, and the map on the floor.
function createDisplay() {
    const beamGeometry = new THREE.BufferGeometry();
    const beamPositions = new Float32Array(MAX_BEAMS * 6);
    beamGeometry.setAttribute('position', new THREE.BufferAttribute(beamPositions, 3));
    // The Babylon.js sample gives its beams the colour #ef4444 at alpha 0.55,
    // but draws them without blending into a canvas with alpha: the light page
    // shows through, and the beams look light pink on any ground. They are
    // drawn opaque in that colour here.
    const beams = new THREE.LineSegments(beamGeometry, new THREE.LineBasicMaterial({
        color: new THREE.Color('#ffb4b6') }));
    beams.frustumCulled = false;
    group.add(beams);

    const count = lidar.config.rays;
    const points = new THREE.InstancedMesh(new THREE.BoxGeometry(POINT_SIZE, POINT_SIZE, POINT_SIZE), unlit('#dc2626'), count);
    points.instanceMatrix.array.fill(0);
    points.frustumCulled = false;
    group.add(points);

    // The map image: row 0 is the smallest Z of the left-handed frame. The
    // texture is not flipped, so row 0 lies at v = 0 of the plane, which is
    // its edge toward +Z of the scene, the smallest left-handed Z.
    const mapCanvas = document.createElement('canvas');
    mapCanvas.width = GRID.columns;
    mapCanvas.height = GRID.rows;
    const context = mapCanvas.getContext('2d');
    const texture = new THREE.CanvasTexture(mapCanvas);
    texture.flipY = false;
    texture.magFilter = THREE.NearestFilter;
    texture.minFilter = THREE.NearestFilter;
    texture.generateMipmaps = false;
    texture.colorSpace = THREE.SRGBColorSpace;
    const floorMap = new THREE.Mesh(new THREE.PlaneGeometry(GRID.columns * GRID.cell, GRID.rows * GRID.cell),
        new THREE.MeshBasicMaterial({ map: texture, transparent: true, opacity: 0.8, depthWrite: false }));
    // The Babylon.js map takes its colour from the texture twice, as diffuse
    // and as emissive texture, so a pixel comes out as its colour squared. The
    // same texture as light map does that here.
    floorMap.material.lightMap = texture;
    floorMap.material.lightMapIntensity = Math.PI;
    floorMap.rotation.x = -Math.PI / 2;
    floorMap.position.copy(pointFromLeftHanded(new LeftHanded.Vector3(GRID.minX + GRID.columns * GRID.cell / 2, 0.006,
        GRID.minZ + GRID.rows * GRID.cell / 2)));
    // The map is drawn before everything else that is not opaque: the beams
    // and the lines of the shapes lie above it.
    floorMap.renderOrder = -1;
    group.add(floorMap);
    const image = context.createImageData(GRID.columns, GRID.rows);
    return {
        beams: beams, beamPositions: beamPositions, beamCount: 0,
        points: points, matrices: points.instanceMatrix.array, pointIndex: 0,
        texture: texture, context: context, floorMap: floorMap, image: image, mapDirty: true,
        panel: document.getElementById('map')
    };
}

function freshScanStats() {
    return { returns: 0, range: 0, near: 0, grazing: 0, nearest: Infinity };
}

function createScene() {
    world = new PhysicsWorld(GRAVITY, TIME_STEP);
    group = new THREE.Group();
    stage.scene.add(group);
    meshes = [];
    // The ground is a flat box, as in the Mobile Robot sample.
    const ground = world.addStatic('ground', new THREE.Vector3(0, -0.05, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [18, 0.10, 18], friction: wheelFriction, group: GROUP.ground,
            mask: GROUP.chassis | GROUP.wheel | GROUP.obstacle }]);
    // The lights and the colours are kept low: the map lies on the floor in a
    // pale colour, and the walls and the beams have to stand out from it.
    const floor = new THREE.Mesh(new THREE.BoxGeometry(18, 0.10, 18), material('#7c8796'));
    floor.position.y = -0.05;
    floor.receiveShadow = true;
    group.add(floor);
    const lines = [];
    for (let index = -9; index <= 9; index++) {
        lines.push(index, 0.003, -9, index, 0.003, 9, -9, 0.003, index, 9, 0.003, index);
    }
    const gridGeometry = new THREE.BufferGeometry();
    gridGeometry.setAttribute('position', new THREE.Float32BufferAttribute(lines, 3));
    group.add(new THREE.LineSegments(gridGeometry, new THREE.LineBasicMaterial({ color: new THREE.Color('#96a3b3') })));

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

    hall = createHall();
    robot = createRobot(LidarWorld.start);
    robot.ground = ground;
    robot.raycaster = createRaycaster();
    // The bumper: PhysX reports what the robot touches.
    const robotBodies = new Set(robot.bodies);
    world.onContact(function (body, other, events) {
        if (!robotBodies.has(body) || !(events.found || events.persists)) {
            return;
        }
        const name = hall.names.get(other);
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
    visibleOutline = LidarWorld.outline(0.025, maxRange, lidar.config.grazing - 5 * DEG)
        .filter(function (point) { return point.name !== 'crate'; });

    display = createDisplay();
    display.goalMarker = new THREE.Mesh(new THREE.TorusGeometry(0.22, 0.015, 12, 40), unlit('#8b5cf6'));
    display.goalMarker.rotation.x = Math.PI / 2;
    display.goalMarker.position.y = 0.04;
    display.odometryMarker = new THREE.Mesh(new THREE.CircleGeometry(0.16, 32), unlit('#10b981'));
    display.odometryMarker.rotation.x = -Math.PI / 2;
    display.odometryMarker.position.y = 0.012;
    // Where the scan matching has the robot. It is hidden while that is the odometry.
    display.estimateMarker = new THREE.Mesh(display.odometryMarker.geometry, unlit('#0891b2'));
    display.estimateMarker.rotation.x = -Math.PI / 2;
    display.estimateMarker.position.y = 0.014;
    display.physicalMarker = new THREE.Mesh(new THREE.CircleGeometry(0.12, 32), unlit('#ef4444'));
    display.physicalMarker.rotation.x = -Math.PI / 2;
    display.physicalMarker.position.y = 0.016;
    group.add(display.goalMarker, display.odometryMarker, display.estimateMarker, display.physicalMarker);
    display.chassisTrail = new Trail(group, '#2563eb', 1200);
    display.odometryTrail = new Trail(group, '#10b981', 1200);

    task = new LidarTask({ enter: function (state) {
        if (state === 'SUCCESS') {
            laps.successes++;
        } else if (state === 'FAIL') {
            laps.failures++;
        }
    } });
    viewer = new ShapeViewer(stage.scene);
    viewer.material.transparent = true;
    viewer.material.opacity = SHAPE_ALPHA;
    world.before.push(control);
}

// The robot pose is the midpoint of the drive axle and the chassis heading.
function getPhysicalPose() {
    const left = robot.wheels[0].mesh.position;
    const right = robot.wheels[1].mesh.position;
    return { x: (left.x + right.x) / 2, z: (left.z + right.z) / 2, yaw: physicalYaw };
}

// Where PhysX has the sensor: the middle of the head, and how it is turned
// (left-handed).
function sensorFrame() {
    const rotation = robot.chassis.rotationQuaternion;
    return {
        origin: robot.chassis.position.add(rotate(new LeftHanded.Vector3(0, SENSOR_UP, 0), rotation)),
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

// The shapes of the hall with the crate where PhysX has it.
function currentShapes() {
    const mesh = hall.crate.mesh;
    const position = mesh.position;
    return LidarWorld.shapesWith('crate', {
        x: position.x, z: position.z,
        yaw: mesh.rotationQuaternion.toEulerAngles().y
    });
}

// Wheel encoders: the spin of each wheel relative to the chassis, about the
// axle. Positive speed drives the robot forward.
function updateOdometry(dt) {
    const axle = rotate(LeftHanded.Axis.X, robot.chassis.rotationQuaternion);
    const chassisRate = angularVelocity(robot.chassisBody).dot(axle);
    actualWheelSpeedLeft = chassisRate - angularVelocity(robot.wheels[0].body).dot(axle);
    actualWheelSpeedRight = chassisRate - angularVelocity(robot.wheels[1].body).dot(axle);
    const twist = DifferentialDrive.twist(actualWheelSpeedLeft, actualWheelSpeedRight);
    // Integrate along the heading at the middle of the step.
    const heading = odometry.yaw + twist.angular * dt / 2;
    odometry.x += -Math.sin(heading) * twist.linear * dt;
    odometry.z += -Math.cos(heading) * twist.linear * dt;
    odometry.yaw = DifferentialDrive.wrapAngle(odometry.yaw + twist.angular * dt);
    odometry.distance += Math.abs(twist.linear * dt);
}

// The beams that fire in this step. Each one is a ray of PhysX against the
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
    const beams = lidar.advance(dt);
    display.beamCount = 0;
    for (const beam of beams) {
        const origin = LeftHanded.Vector3.Lerp(previousSensor.origin, now.origin, beam.fraction);
        const rotation = LeftHanded.Quaternion.Slerp(previousSensor.rotation, now.rotation, beam.fraction);
        const direction = rotate(
            new LeftHanded.Vector3(-Math.sin(beam.angle), 0, -Math.cos(beam.angle)), rotation);
        const hit = castBeam(origin, direction, lidar.config.maxRange);
        let truth = null;
        let cosine = 1;
        if (hit) {
            truth = hit.distance;
            cosine = hit.cosine;
        }
        const measured = lidar.measure(truth, cosine);
        const ray = {
            index: beam.index,
            angle: beam.angle,
            range: measured.range,
            reason: measured.reason,
            truth: truth,
            cosine: cosine,
            // The pose of the sensor when the beam fired, as PhysX has it and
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

// A push on the crate, low on its side, as a foot would give it: an impulse
// toward -X at the centre of the crate. X is the same in both frames.
function kickCrate() {
    kicked = true;
    const PhysX = world.PhysX;
    const body = hall.crate.body;
    const pose = body.actor.getGlobalPose().p;
    const impulse = new PhysX.PxVec3(-KICK_IMPULSE, 0, 0);
    const point = new PhysX.PxVec3(pose.x, pose.y, pose.z);
    PhysX.PxRigidBodyExt.prototype.addForceAtPos(body.actor, impulse, point, PhysX.PxForceModeEnum.eIMPULSE, true);
    PhysX.destroy(impulse);
    PhysX.destroy(point);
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
    const angular = LeftHanded.Scalar.Clamp(
        headingError * 1.8, -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED) * Math.min(1, distance / 0.15);
    return { linear: linear, angular: angular };
}

function updateWheelMotors(dt) {
    const desired = autoDemo ? navigationCommand() : {
        linear: targetLinearSpeed,
        angular: targetAngularSpeed
    };
    commandLinear += LeftHanded.Scalar.Clamp(desired.linear - commandLinear,
        -LINEAR_ACCELERATION * dt, LINEAR_ACCELERATION * dt);
    commandAngular += LeftHanded.Scalar.Clamp(desired.angular - commandAngular,
        -ANGULAR_ACCELERATION * dt, ANGULAR_ACCELERATION * dt);
    const speeds = DifferentialDrive.wheelSpeeds(commandLinear, commandAngular);
    robot.wheels[0].targetSpeed = LeftHanded.Scalar.Clamp(speeds.left, -8, 8);
    robot.wheels[1].targetSpeed = LeftHanded.Scalar.Clamp(speeds.right, -8, 8);
    robot.wheels.forEach(function (wheel) {
        Articulation.setVelocity(wheel.record, wheel.targetSpeed);
    });
}

// One step of the controller, before each step of PhysX: read the encoders
// and the LiDAR, then command the wheels.
function control(dt) {
    physicalYaw = DifferentialDrive.wrapAngle(robot.chassis.rotationQuaternion.toEulerAngles().y);
    updateOdometry(dt);
    scanStep(dt);
    updateWheelMotors(dt);
    if (autoDemo) {
        task.update(dt, {
            speed: bodyVelocity(robot.chassisBody).length(),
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

// The beam of this step from `origin` along `direction` (left-handed), drawn
// in the mirrored scene, and its point in the scan.
function showBeam(origin, direction, range) {
    if (display.beamCount < MAX_BEAMS) {
        const at = display.beamCount++ * 6;
        const end = origin.add(direction.scale(range === null ? 0.3 : range));
        const positions = display.beamPositions;
        positions[at] = origin.x;
        positions[at + 1] = origin.y;
        positions[at + 2] = -origin.z;
        positions[at + 3] = end.x;
        positions[at + 4] = end.y;
        positions[at + 5] = -end.z;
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
        display.matrices[at + 14] = -point.z;
        display.matrices[at + 15] = 1;
    }
}

// The map as a picture: on the floor of the scene, and in the panel with the
// robot and the route drawn over it. In the panel +X is to the right and +Z
// up, as the camera sees the hall at the start.
function drawMap() {
    grid.paint(display.image.data);
    const context = display.context;
    context.putImageData(display.image, 0, 0);
    display.texture.needsUpdate = true;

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
    display.goalMarker.position.set(goal.x, 0.04, -goal.z);
    display.odometryMarker.position.set(odometry.x, 0.012, -odometry.z);
    const estimate = getEstimatedPose();
    display.estimateMarker.position.set(estimate.x, 0.014, -estimate.z);
    display.estimateMarker.visible = poseIsCorrected() && document.getElementById('odometry-display').checked;
    display.physicalMarker.position.set(physical.x, 0.016, -physical.z);
    if (!paused) {
        display.odometryTrail.add(display.odometryMarker.position);
        display.chassisTrail.add(display.physicalMarker.position);
    }
    // The head looks where its last beam went. A left-handed turn about Y is
    // the opposite turn about Y of the mirrored scene.
    robot.head.rotation.y = -(lidarEnabled ? lidar.beamAngle(lidar.fired) : 0);
    const positions = display.beamPositions;
    for (let i = display.beamCount; i < MAX_BEAMS; i++) {
        for (let k = 0; k < 6; k++) {
            positions[i * 6 + k] = positions[k % 3];
        }
    }
    display.beams.geometry.attributes.position.needsUpdate = true;
    display.points.instanceMatrix.needsUpdate = true;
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

function draw() {
    for (const entry of meshes) {
        syncObject(entry.body.actor, entry.mesh);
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

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const body of world.bodies) {
        if (visible) {
            viewer.show(body);
        } else {
            viewer.hide(body);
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
    viewer.dispose();
    display.chassisTrail.dispose();
    display.odometryTrail.dispose();
    stage.scene.remove(group);
    disposeObject(group);
    releaseRaycaster(robot.raycaster);
    world.release();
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
    createScene();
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
    draw();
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
        display.beams.visible = event.target.checked;
    });
    document.getElementById('points').addEventListener('change', function (event) {
        display.points.visible = event.target.checked;
    });
    document.getElementById('floor-map').addEventListener('change', function (event) {
        display.floorMap.visible = event.target.checked;
    });
    document.getElementById('map-paths').addEventListener('change', drawMap);
    document.getElementById('odometry-display').addEventListener('change', function (event) {
        display.odometryMarker.visible = event.target.checked;
        display.physicalMarker.visible = event.target.checked;
        display.odometryTrail.line.visible = event.target.checked;
    });
    document.getElementById('trail').addEventListener('change', function (event) {
        display.chassisTrail.line.visible = event.target.checked;
    });
    document.getElementById('pause').addEventListener('click', function () {
        setPaused(!paused);
    });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', resetSimulation);
    syncControls();
}

// The light of the Babylon.js sample, a hemisphere light and a sun from the
// mirrored direction, for the lighting of three.js: Babylon.js adds up light
// on the sRGB colours, three.js on linear colours. The intensities give the
// floor and the tops of the walls the brightness that they have in the
// Babylon.js picture, in the sun and in shadow; faces that stand upright come
// out a little brighter. The stage floor and grid give way to the larger
// floor and grid of this sample.
function adjustStage() {
    for (const child of stage.scene.children.slice()) {
        if (child.isMesh || child.isLine) {
            stage.scene.remove(child);
            disposeObject(child);
        } else if (child.isHemisphereLight) {
            child.intensity = 1.3;
        }
    }
    stage.sun.intensity = 3.9;
    stage.sun.position.copy(pointFromLeftHanded(new LeftHanded.Vector3(5, 10, -6)));
    stage.sun.shadow.mapSize.set(2048, 2048);
    const shadow = stage.sun.shadow.camera;
    shadow.left = -9;
    shadow.right = 9;
    shadow.bottom = -9;
    shadow.top = 9;
    shadow.far = 30;
    shadow.updateProjectionMatrix();
}

// The state and functions that tests/threejs-physx/lidar_sensor.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    AXLE_OFFSET: AXLE_OFFSET,
    FINAL_TOLERANCE: FINAL_TOLERANCE,
    GRID: GRID,
    SCENARIOS: SCENARIOS,
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get rayObserver() { return rayObserver; },
    set rayObserver(value) { rayObserver = value; },
    get mapWithTruth() { return mapWithTruth; },
    set mapWithTruth(value) { mapWithTruth = value; },
    get scanMatching() { return scanMatching; },
    set scanMatching(value) { scanMatching = value; },
    get scanMatch() { return scanMatch; },
    get poseCorrection() { return poseCorrection; },
    get motionCorrection() { return motionCorrection; },
    set motionCorrection(value) { motionCorrection = value; },
    get targetLinearSpeed() { return targetLinearSpeed; },
    set targetLinearSpeed(value) { targetLinearSpeed = value; },
    get targetAngularSpeed() { return targetAngularSpeed; },
    set targetAngularSpeed(value) { targetAngularSpeed = value; },
    get kicked() { return kicked; },
    get goalIndex() { return goalIndex; },
    get bumper() { return bumper; },
    get lidar() { return lidar; },
    get grid() { return grid; },
    get task() { return task; },
    get laps() { return laps; },
    get resetPending() { return resetPending; },
    get physicsTicks() { return physicsTicks; },
    get paused() { return paused; },
    get autoDemo() { return autoDemo; },
    get shapesVisible() { return shapesVisible; },
    get lidarEnabled() { return lidarEnabled; },
    get avoidanceEnabled() { return avoidanceEnabled; },
    get rangeNoise() { return rangeNoise; },
    get maxRange() { return maxRange; },
    get lastScan() { return lastScan; },
    get scanCount() { return scanCount; },
    get odometry() { return odometry; },
    get world() { return world; },
    get hall() { return hall; },
    get robot() { return robot; },
    get viewer() { return viewer; },
    get stage() { return stage; },
    resetSimulation: resetSimulation,
    setDemo: setDemo,
    setPhysicsShapes: setPhysicsShapes,
    setPaused: setPaused,
    stepOnce: stepOnce,
    setLidar: setLidar,
    setRangeNoise: setRangeNoise,
    setMaxRange: setMaxRange,
    clearMap: clearMap,
    kickCrate: kickCrate,
    nextStage: nextStage,
    sensorFrame: sensorFrame,
    getPhysicalPose: getPhysicalPose,
    getEstimatedPose: getEstimatedPose,
    estimatedSensorPose: estimatedSensorPose,
    currentShapes: currentShapes,
    mapQuality: mapQuality,
    updateReadouts: updateReadouts,
    draw: draw,
    startLoop: startLoop,
    stopLoop: stopLoop,
    advanceFrame: function (milliseconds) { world.advance(milliseconds); },
    counts: function () {
        const memory = stage.renderer.info.memory;
        return { shapes: shapeCount(), bodies: world.bodies.length, objects: objectCount(stage.scene),
            wireframes: viewer.entries.size, geometries: memory.geometries, textures: memory.textures };
    }
};

async function init() {
    stage = createStage(canvas, { alpha: -Math.PI / 2 - 0.3, beta: 0.72, radius: 14.5, minDistance: 3, maxDistance: 30,
        target: pointFromLeftHanded(new LeftHanded.Vector3(0, 0, 0.4)) });
    adjustStage();
    await loadPhysX();
    const gl = stage.renderer.getContext();
    document.getElementById('status').textContent = (gl instanceof WebGL2RenderingContext ? 'WebGL 2' : 'WebGL 1') +
        ' | PhysX ' + physxVersion() + ' | Physics: 120 Hz';
    wheelFriction = scenarioSettings().friction;
    createScene();
    setupControls();
    document.getElementById('controls').disabled = false;
    startLoop();
}

init().catch(reportError);
