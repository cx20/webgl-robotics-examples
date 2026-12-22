import * as pc from 'playcanvas';
import {
    AMMO_URLS, PLAYCANVAS_VERSION, FixedStepLoop, alignFromY, configurePhysics, createApp,
    createShapeOverlay, destroyEntity, destroyMaterial, loadAmmo, material
} from '../ammo-common.js?v=20261202b';

const TIME_STEP = 1 / 120;
const DEG = Math.PI / 180;
const GRAVITY = 9.81;
const SOLVER_ITERATIONS = 20;
const WHEEL_TORQUE = 30;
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
// The frictions of the Babylon.js sample. Havok takes the smaller friction of
// two bodies in contact, Bullet multiplies them. The floor has the friction
// of the scenario, and a body that stands on it has the share of it that
// makes the product the smaller of the two, as with Havok: 1 for the wheels.
// The bodies of the hall have 1, so the robot or the crate brings its own
// friction to a touch.
const FRICTION = { chassis: 0.75, caster: 0.3, crate: 0.5, hall: 1 };
// Bullet keeps a contact of two bodies from up to a few centimetres apart.
// The bumper counts the points that touch, as Havok reports them.
const TOUCH_DISTANCE = 0.002;
// The lines of the collision shapes are drawn at this share of their colour.
const SHAPE_ALPHA = 0.3;
// The push that the crate gets in the "moved crate" scenario (N s), toward -X.
const KICK_IMPULSE = 5.4;
const DEMO_PAUSE_SECONDS = 4;
// Touches of the bumper closer together than this are one contact (ticks).
const BUMPER_TICKS = 30;
// Sides of the triangle mesh of the round pillar, one for every half degree:
// its corners lie on the radius of 0.35 m, the middle of a side 0.0033 mm
// inside it.
const PILLAR_SIDES = 720;
const POINT_SIZE = 0.035;
const MAX_BEAMS = 40;
const TRAIL_LENGTH = 1200;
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
// The ArcRotateCamera of the Babylon.js sample, mirrored in Z with the scene.
const VIEW = { alpha: -Math.PI / 2 - 0.3, beta: 0.72, radius: 14.5, target: [0, 0, 0.4], fov: 0.8,
    radiusLimits: [3, 30], betaLimits: [0.01, Math.PI / 2.02] };

const canvas = document.getElementById('c');
const materials = {};
let app;
let device;
let camera;
let orbit;
let loop;
let manualMode = false;
let resizeObserver;
let physicsUsed = false;
let rayFrom;
let rayTo;
let worldRoot;
let robot;
let hall;
let ground;
let task;
let lidar;
let grid;
let surface;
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
    if (loop) {
        loop.stop();
    }
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

// The robot, the hall, the route, the odometry and every number of the panel
// keep the left-handed frame of the Babylon.js sample. PlayCanvas and Ammo
// are right-handed, so the scene is the Babylon.js scene mirrored in Z: a
// point or a direction (x, y, z) there is (x, y, -z) here, and a turn about
// the axis (x, y, z) there is a turn about (-x, -y, z) here, by the same
// angle. The robot looks along -Z there and along +Z here.
function scenePoint(x, y, z) {
    return new pc.Vec3(x, y, -z);
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

// The friction of a body that stands on the floor, against a floor of
// `floor`: the product is the smaller of the two, as Havok has it.
function onFloor(friction, floor) {
    return Math.min(friction, floor) / floor;
}

// Where Bullet has a body: its world transform as the last step left it.
// (PlayCanvas moves the entity to the motion state of the body, which is
// interpolated one step behind.)
function bodyPosition(entity) {
    const origin = entity.rigidbody.body.getWorldTransform().getOrigin();
    return new pc.Vec3(origin.x(), origin.y(), origin.z());
}

function bodyRotation(entity) {
    const rotation = entity.rigidbody.body.getWorldTransform().getRotation();
    return new pc.Quat(rotation.x(), rotation.y(), rotation.z(), rotation.w());
}

const syncPosition = new pc.Vec3();
const syncRotation = new pc.Quat();
function syncBodies() {
    for (const entity of robot.dynamic) {
        const transform = entity.rigidbody.body.getWorldTransform();
        const origin = transform.getOrigin();
        const rotation = transform.getRotation();
        syncPosition.set(origin.x(), origin.y(), origin.z());
        syncRotation.set(rotation.x(), rotation.y(), rotation.z(), rotation.w());
        entity.setPositionAndRotation(syncPosition, syncRotation);
    }
}

function unlit(hex) {
    return material(device, hex, { wireframe: true });
}

function createMaterials() {
    const colors = {
        ground: '#7c8796', grid: '#96a3b3', chassis: '#387ace', left: '#f2c94c', right: '#41b6c4',
        caster: '#64748b', mast: '#334155', head: '#1e293b', wall: '#8f9bab', rack: '#c08a2b',
        pillar: '#475569', corner: '#74808f', crate: '#ef6b4a'
    };
    for (const key of Object.keys(colors)) {
        materials[key] = material(device, colors[key]);
    }
    materials.lens = unlit('#ef4444');
    materials.points = unlit('#dc2626');
    materials.goal = unlit('#8b5cf6');
    materials.odometry = unlit('#10b981');
    materials.estimate = unlit('#0891b2');
    materials.physical = unlit('#ef4444');
    materials.chassisTrail = unlit('#2563eb');
    materials.odometryTrail = unlit('#10b981');
    materials.gridLines = unlit(colors.grid);
    materials.beams = material(device, '#ef4444', { wireframe: true, opacity: 0.55 });
    materials.shape = material(device, '#ffffff', { wireframe: true, opacity: SHAPE_ALPHA });
    // The map on the floor at 80%, without lighting.
    const look = new pc.StandardMaterial();
    look.diffuse = new pc.Color(0, 0, 0);
    look.specular = new pc.Color(0, 0, 0);
    look.emissive = new pc.Color(1, 1, 1);
    look.emissiveMap = surface.texture;
    look.opacityMap = surface.texture;
    look.opacityMapChannel = 'a';
    look.opacity = 0.8;
    // Row 0 of the image is the smallest left-handed Z, which is +Z here: the
    // plane shows the top row of its texture at -Z, so V is turned round.
    for (const name of ['emissive', 'opacity']) {
        look[name + 'MapTiling'] = new pc.Vec2(1, -1);
        look[name + 'MapOffset'] = new pc.Vec2(0, 1);
    }
    look.blendType = pc.BLEND_NORMAL;
    look.depthWrite = false;
    look.useLighting = false;
    look.update();
    materials.map = look;
}

// The canvas and the texture of the map: made once, used by every scene.
function createSurface() {
    const mapCanvas = document.createElement('canvas');
    mapCanvas.width = GRID.columns;
    mapCanvas.height = GRID.rows;
    const context = mapCanvas.getContext('2d', { willReadFrequently: true });
    const floorCanvas = document.createElement('canvas');
    floorCanvas.width = GRID.columns;
    floorCanvas.height = GRID.rows;
    const texture = new pc.Texture(device, {
        width: GRID.columns,
        height: GRID.rows,
        format: pc.PIXELFORMAT_SRGBA8,
        mipmaps: false,
        name: 'map-texture'
    });
    texture.minFilter = pc.FILTER_NEAREST;
    texture.magFilter = pc.FILTER_NEAREST;
    texture.addressU = pc.ADDRESS_CLAMP_TO_EDGE;
    texture.addressV = pc.ADDRESS_CLAMP_TO_EDGE;
    texture.setSource(floorCanvas);
    return { canvas: mapCanvas, context: context, texture: texture, floorCanvas: floorCanvas,
        floorContext: floorCanvas.getContext('2d'),
        image: context.createImageData(GRID.columns, GRID.rows),
        floorImage: context.createImageData(GRID.columns, GRID.rows) };
}

// The lights and the camera stay when the scene is rebuilt. The lights and
// the colours are kept low, as in the Babylon.js sample: the map lies on the
// floor in a pale colour, and the walls and the beams have to stand out from
// it.
function setupStage() {
    app.scene.ambientLight = new pc.Color(0.6, 0.6, 0.6);
    const sun = new pc.Entity('sun');
    sun.addComponent('light', {
        type: 'directional', color: pc.Color.WHITE, intensity: 0.9,
        castShadows: true, shadowBias: 0.2, normalOffsetBias: 0.05,
        shadowDistance: 30, shadowResolution: 2048
    });
    // The sun of the Babylon.js sample shines along (-0.5, -1, 0.6); a
    // directional light of PlayCanvas shines along -Y of its entity.
    sun.setRotation(alignFromY(scenePoint(-0.5, -1, 0.6).mulScalar(-1)));
    app.root.addChild(sun);
    camera = new pc.Entity('camera');
    camera.addComponent('camera', {
        clearColor: new pc.Color(0.97, 0.98, 0.99, 1), fov: VIEW.fov / DEG, nearClip: 0.1, farClip: 200
    });
    app.root.addChild(camera);
    orbit = setupOrbitCamera();
}

// Dragging turns alpha and beta as Babylon.js does, so the view moves the
// same way.
function setupOrbitCamera() {
    let alpha = VIEW.alpha;
    let beta = VIEW.beta;
    let radius = VIEW.radius;
    let dragging = false;
    let lastX = 0;
    let lastY = 0;
    const target = VIEW.target;
    function update() {
        camera.setPosition(scenePoint(
            target[0] + radius * Math.cos(alpha) * Math.sin(beta),
            target[1] + radius * Math.cos(beta),
            target[2] + radius * Math.sin(alpha) * Math.sin(beta)));
        camera.lookAt(scenePoint(target[0], target[1], target[2]));
    }
    canvas.addEventListener('pointerdown', function (event) {
        dragging = true;
        lastX = event.clientX;
        lastY = event.clientY;
        canvas.setPointerCapture(event.pointerId);
    });
    canvas.addEventListener('pointermove', function (event) {
        if (!dragging) {
            return;
        }
        alpha -= (event.clientX - lastX) * 0.006;
        beta = clamp(beta - (event.clientY - lastY) * 0.006, VIEW.betaLimits[0], VIEW.betaLimits[1]);
        lastX = event.clientX;
        lastY = event.clientY;
        update();
    });
    function stop() {
        dragging = false;
    }
    canvas.addEventListener('pointerup', stop);
    canvas.addEventListener('pointercancel', stop);
    canvas.addEventListener('wheel', function (event) {
        event.preventDefault();
        radius = clamp(radius * Math.exp(event.deltaY * 0.001), VIEW.radiusLimits[0], VIEW.radiusLimits[1]);
        update();
    }, { passive: false });
    update();
    return {
        reset: function () {
            alpha = VIEW.alpha;
            beta = VIEW.beta;
            radius = VIEW.radius;
            update();
        }
    };
}

// A world of Bullet of its own for every scene, as Babylon.js makes a new
// Havok world with every scene. Bullet keeps the order in which it found the
// pairs of bodies that are close from one set of bodies to the next, and a
// lap after Reset would depend on what had happened before it.
function renewPhysics() {
    const system = app.systems.rigidbody;
    if (physicsUsed) {
        const used = system.physicsWorld;
        // setPhysicsWorld() listens for the updates of the application again.
        app.systems.off('update', system.onUpdate, system);
        system.setPhysicsWorld(new pc.AmmoPhysicsWorld());
        used.destroy();
    }
    physicsUsed = true;
    system.dynamicsWorld.getSolverInfo().set_m_numIterations(SOLVER_ITERATIONS);
    // PlayCanvas learns the length of a step from a step, and the motors that
    // are made before the first one need it for their largest impulse.
    system.step(0);
}

// A render entity of a mesh of PlayCanvas, child of `parent`.
function addMesh(parent, name, type, scale, mat, options) {
    const entity = new pc.Entity(name);
    if (type instanceof pc.Mesh) {
        entity.addComponent('render', { meshInstances: [new pc.MeshInstance(type, mat)] });
    } else {
        entity.addComponent('render', { type: type, material: mat });
    }
    if (scale) {
        entity.setLocalScale(scale);
    }
    entity.render.castShadows = !options || options.cast !== false;
    entity.render.receiveShadows = Boolean(options && options.receive);
    parent.addChild(entity);
    return entity;
}

// A body of Bullet with a mesh and the wireframe of its collision shape as
// children. shape: { type: 'box', size } | { type: 'cylinder', radius,
// height } | { type: 'sphere', radius } | { type: 'capsule', radius, height }
// (height from end to end) | { type: 'mesh', mesh }; the axis of a round
// shape is Y of the body.
function addBody(name, shape, options) {
    const entity = new pc.Entity(name);
    entity.setPosition(options.position);
    entity.setRotation(options.rotation || new pc.Quat());
    let collision;
    let scale = null;
    let overlay;
    if (shape.type === 'box') {
        collision = { type: 'box', halfExtents: shape.size.clone().mulScalar(0.5) };
        scale = shape.size.clone();
        overlay = { type: 'box', scale: scale };
    } else if (shape.type === 'cylinder') {
        collision = { type: 'cylinder', radius: shape.radius, height: shape.height, axis: 1 };
        scale = new pc.Vec3(2 * shape.radius, shape.height, 2 * shape.radius);
        overlay = { type: 'cylinder', scale: scale };
    } else if (shape.type === 'mesh') {
        // A triangle mesh of Bullet, made from the mesh that is drawn.
        collision = { type: 'mesh', render: { meshes: [shape.mesh] } };
    } else if (shape.type === 'sphere') {
        collision = { type: 'sphere', radius: shape.radius };
        scale = new pc.Vec3(2 * shape.radius, 2 * shape.radius, 2 * shape.radius);
        overlay = { type: 'sphere', scale: scale };
    } else {
        collision = { type: 'capsule', radius: shape.radius, height: shape.height, axis: 1 };
        overlay = { type: 'capsule', radius: shape.radius, height: shape.height };
    }
    entity.addComponent('collision', collision);
    entity.addComponent('rigidbody', {
        type: options.mass > 0 ? 'dynamic' : 'static',
        mass: options.mass,
        friction: options.friction,
        restitution: 0,
        linearDamping: options.linearDamping || 0,
        angularDamping: options.angularDamping || 0,
        group: options.group,
        mask: options.mask
    });
    const mesh = shape.type === 'mesh' ? shape.mesh : shape.type === 'capsule'
        ? pc.Mesh.fromGeometry(device, new pc.CapsuleGeometry({
            radius: shape.radius, height: shape.height, sides: 48, heightSegments: 1 }))
        : shape.type === 'cylinder' && shape.sides
            ? pc.Mesh.fromGeometry(device, new pc.CylinderGeometry({ radius: 0.5, height: 1, capSegments: shape.sides,
                heightSegments: 1 }))
            : shape.type;
    addMesh(entity, name + '-mesh', mesh, scale, options.material, options.render);
    let wireframe;
    if (shape.type === 'mesh') {
        wireframe = addMesh(entity, name + '-shape', shape.mesh, null, materials.shape, { cast: false });
        wireframe.render.renderStyle = pc.RENDERSTYLE_WIREFRAME;
    } else {
        wireframe = createShapeOverlay(app, entity, Object.assign({ name: name + '-shape', material: materials.shape },
            overlay));
    }
    wireframe.enabled = shapesVisible;
    worldRoot.addChild(entity);
    if (options.mass > 0) {
        entity.rigidbody.body.setActivationState(pc.BODYSTATE_DISABLE_DEACTIVATION);
    }
    return { entity: entity, overlay: wireframe };
}

function createJoint(name, type, pivot, entityA, entityB, properties) {
    const entity = new pc.Entity(name);
    entity.setPosition(pivot);
    entity.setRotation(new pc.Quat());
    worldRoot.addChild(entity);
    entity.addComponent('joint', Object.assign({
        type: type,
        entityA: entityA,
        entityB: entityB,
        enableCollision: false
    }, properties));
    return entity;
}

// The robot of the Mobile Robot sample, with a LiDAR on its chassis. `start`
// is where the midpoint of the drive axle stands (left-handed); the robot
// looks along -Z there, along +Z of this scene.
function createRobot(start) {
    const result = { wheels: [], bodies: [], overlays: [], joints: [] };
    const chassis = addBody('robot-chassis', { type: 'box', size: new pc.Vec3(0.82, 0.30, 1.12) }, {
        position: scenePoint(start.x, 0.42, start.z - AXLE_OFFSET), mass: CHASSIS_MASS,
        friction: FRICTION.chassis, linearDamping: 0.08, angularDamping: 0.3,
        group: GROUP.chassis, mask: GROUP.ground | GROUP.obstacle, material: materials.chassis
    });
    result.chassis = chassis.entity;
    result.bodies.push(chassis.entity);
    result.overlays.push(chassis.overlay);

    // The turn of the wheels about Z by -90 degrees of the Babylon.js sample:
    // a turn about Z keeps its axis and angle in the mirrored scene. The
    // wheel is a cylinder shape of Bullet, which is round; the Babylon.js
    // sample uses a hull with 32 sides, because a Havok cylinder is a prism.
    const wheelRotation = new pc.Quat().setFromEulerAngles(0, 0, -90);
    const radius = DifferentialDrive.constants.wheelRadius;
    for (const spec of [
        { name: 'left-wheel', side: -1, mat: materials.left },
        { name: 'right-wheel', side: 1, mat: materials.right }
    ]) {
        const center = scenePoint(start.x + spec.side * DifferentialDrive.constants.wheelSeparation / 2, radius, start.z);
        const wheel = addBody(spec.name, { type: 'cylinder', radius: radius, height: 0.12, sides: 40 }, {
            position: center, rotation: wheelRotation, mass: 0.45,
            friction: onFloor(wheelFriction, wheelFriction), linearDamping: 0.02, angularDamping: 0.08,
            group: GROUP.wheel, mask: GROUP.ground | GROUP.obstacle, material: spec.mat
        });
        // The hinge turns about +X of the scene. A positive motor speed rolls
        // the wheel toward +Z of the scene, which is forward (-Z in the
        // Babylon.js sample), as a positive wheel speed does there.
        const hinge = createJoint(spec.name + '-hinge', pc.JOINTTYPE_HINGE, center, wheel.entity, chassis.entity, {
            enableLimits: false, motorSpeed: 0, maxMotorForce: WHEEL_TORQUE
        });
        result.wheels.push({ name: spec.name, side: spec.side, body: wheel.entity, joint: hinge, targetSpeed: 0 });
        result.bodies.push(wheel.entity);
        result.overlays.push(wheel.overlay);
        result.joints.push(hinge);
    }
    const casterCenter = scenePoint(start.x, 0.12, start.z - 0.46 - AXLE_OFFSET);
    const caster = addBody('caster-wheel', { type: 'sphere', radius: 0.12 }, {
        position: casterCenter, mass: 0.25, friction: onFloor(FRICTION.caster, wheelFriction),
        linearDamping: 0.05, angularDamping: 0.15,
        group: GROUP.wheel, mask: GROUP.ground | GROUP.obstacle, material: materials.caster
    });
    result.joints.push(createJoint('caster-ball', pc.JOINTTYPE_BALL, casterCenter, caster.entity, chassis.entity,
        { enableLimits: false }));
    result.caster = caster.entity;
    result.bodies.push(caster.entity);
    result.overlays.push(caster.overlay);

    // The LiDAR is drawn, not simulated as a body: a mast, and a head that
    // turns with the beam. Its rays start in the middle of the head. The
    // front of the robot is +Z of the chassis.
    const mast = addMesh(chassis.entity, 'lidar-mast', 'cylinder',
        new pc.Vec3(0.06, SENSOR_UP - 0.15, 0.06), materials.mast);
    mast.setLocalPosition(0, 0.15 + (SENSOR_UP - 0.15) / 2, 0);
    const head = new pc.Entity('lidar-head');
    head.setLocalPosition(0, SENSOR_UP, 0);
    chassis.entity.addChild(head);
    addMesh(head, 'lidar-head-mesh', 'cylinder', new pc.Vec3(0.18, 0.08, 0.18), materials.head);
    const lens = addMesh(head, 'lidar-lens', 'box', new pc.Vec3(0.07, 0.04, 0.02), materials.lens);
    lens.setLocalPosition(0, 0, 0.085);
    result.head = head;
    return result;
}

// The hall: a body of Bullet for every shape of LidarWorld.
//
// A ray of Bullet against a convex shape (a box, a capsule, a hull) is a
// convex cast that stops as soon as the ray comes within 1 cm of the shape
// (the squared distance 1e-4 m^2 of btSubsimplexConvexCast): on the hall of
// the Babylon.js sample the beams ended up to 10 mm short of a face and
// 22 mm short of the capsule, and a beam that passed a corner within 1 cm
// met it. A ray against a triangle mesh is solved exactly. The walls, the
// rack, the corner and the pillar stand still, so they are triangle meshes:
// boxes of 12 triangles, and a prism of PILLAR_SIDES sides for the pillar.
// The crate moves and is a box shape, as a moving body of Bullet has to be
// convex; its beams keep the error of the convex cast.
function createHall() {
    const bodies = [];
    const names = new Map();
    let crate = null;
    for (const shape of LidarWorld.shapes) {
        const kind = shape.name.startsWith('wall') ? 'wall' : shape.name;
        const options = {
            position: scenePoint(shape.x, shape.height / 2, shape.z),
            mass: shape.mass || 0,
            friction: shape.movable ? onFloor(FRICTION.crate, wheelFriction) : FRICTION.hall,
            group: GROUP.obstacle,
            mask: GROUP.chassis | GROUP.wheel | GROUP.obstacle | (shape.movable ? GROUP.ground : 0),
            material: materials[kind]
        };
        let body;
        if (shape.type === 'cylinder') {
            // The round pillar of the Babylon.js sample is a capsule, upright
            // from the floor to its height and with a dome above it. Here it
            // is the upright part, a prism without the dome.
            body = addBody(shape.name, { type: 'mesh', mesh: pc.Mesh.fromGeometry(device, new pc.CylinderGeometry({
                radius: shape.radius, height: shape.height, heightSegments: 1, capSegments: PILLAR_SIDES })) }, options);
        } else {
            // A turn about Y by yaw there is a turn about Y by -yaw here.
            options.rotation = new pc.Quat().setFromAxisAngle(pc.Vec3.UP, -(shape.yaw || 0) / DEG);
            const size = new pc.Vec3(shape.width, shape.height, shape.depth);
            body = addBody(shape.name, shape.movable ? { type: 'box', size: size }
                : { type: 'mesh', mesh: pc.Mesh.fromGeometry(device, new pc.BoxGeometry({
                    halfExtents: size.clone().mulScalar(0.5) })) }, options);
        }
        names.set(body.entity, kind);
        const entry = { shape: shape, body: body.entity, overlay: body.overlay };
        bodies.push(entry);
        if (shape.movable) {
            crate = entry;
        }
    }
    return { bodies: bodies, names: names, crate: crate };
}

// A mesh of lines of `count` vertices, drawn in one colour.
function lineMesh(name, positions, primitive, mat) {
    const mesh = new pc.Mesh(device);
    mesh.setPositions(positions);
    mesh.update(primitive);
    const entity = new pc.Entity(name);
    const instance = new pc.MeshInstance(mesh, mat);
    entity.addComponent('render', { meshInstances: [instance], castShadows: false, receiveShadows: false });
    worldRoot.addChild(entity);
    return { entity: entity, mesh: mesh, positions: positions, primitive: primitive };
}

function updateLines(lines) {
    lines.mesh.setPositions(lines.positions);
    lines.mesh.update(lines.primitive);
}

// The trail of a point: a line through its last places.
function createTrail(name, mat) {
    const trail = lineMesh(name, new Float32Array(3 * TRAIL_LENGTH), pc.PRIMITIVE_LINESTRIP, mat);
    trail.count = 0;
    return trail;
}

function extendTrail(trail, point) {
    const positions = trail.positions;
    if (trail.count === TRAIL_LENGTH) {
        positions.copyWithin(0, 3);
        trail.count--;
    }
    for (let i = trail.count; i < TRAIL_LENGTH; i++) {
        positions[3 * i] = point.x;
        positions[3 * i + 1] = point.y;
        positions[3 * i + 2] = point.z;
    }
    trail.count++;
    updateLines(trail);
}

// What is drawn of the sensor and the map: the beams of the last step, the
// points of the last turn of the head, and the map on the floor.
function createDisplay() {
    const beams = lineMesh('lidar-beams', new Float32Array(6 * MAX_BEAMS), pc.PRIMITIVE_LINES, materials.beams);

    const count = lidar.config.rays;
    const matrices = new Float32Array(16 * count);
    const boxMesh = pc.Mesh.fromGeometry(device, new pc.BoxGeometry({
        halfExtents: new pc.Vec3(POINT_SIZE / 2, POINT_SIZE / 2, POINT_SIZE / 2) }));
    const instance = new pc.MeshInstance(boxMesh, materials.points);
    const buffer = new pc.VertexBuffer(device, pc.VertexFormat.getDefaultInstancingFormat(device), count, {
        usage: pc.BUFFER_DYNAMIC, data: matrices });
    instance.setInstancing(buffer);
    const points = new pc.Entity('lidar-points');
    points.addComponent('render', { meshInstances: [instance], castShadows: false, receiveShadows: false });
    worldRoot.addChild(points);

    const floorMap = new pc.Entity('map-on-floor');
    floorMap.addComponent('render', { type: 'plane', material: materials.map, castShadows: false, receiveShadows: false });
    floorMap.setLocalScale(GRID.columns * GRID.cell, 1, GRID.rows * GRID.cell);
    // The map is drawn before everything else that is not opaque: the beams
    // and the lines of the shapes lie above it. PlayCanvas draws these from
    // the farthest to the nearest, and the map counts as the farthest.
    floorMap.render.meshInstances[0].calculateSortDistance = function () { return 1e6; };
    floorMap.setPosition(scenePoint(GRID.minX + GRID.columns * GRID.cell / 2, 0.006,
        GRID.minZ + GRID.rows * GRID.cell / 2));
    worldRoot.addChild(floorMap);
    return {
        beams: beams, beamCount: 0,
        points: points, matrices: matrices, buffer: buffer, pointsDirty: true, pointIndex: 0,
        floorMap: floorMap, mapDirty: true,
        panel: document.getElementById('map')
    };
}

function freshScanStats() {
    return { returns: 0, range: 0, near: 0, grazing: 0, nearest: Infinity };
}

// The bumper: Bullet reports the contacts of the robot. A point closer than
// TOUCH_DISTANCE is a touch.
function watchContacts(entity) {
    entity.rigidbody.on('contact', function (result) {
        const name = hall.names.get(result.other);
        if (!name) {
            return;
        }
        const touches = result.contacts.some(function (contact) {
            return contact.point.clone().sub(contact.pointOther).dot(contact.normal) < TOUCH_DISTANCE;
        });
        if (!touches) {
            return;
        }
        // A contact that goes on, or that chatters, is one contact.
        if (physicsTicks - bumper.tick > BUMPER_TICKS || name !== bumper.last) {
            bumper.count++;
        }
        bumper.name = name;
        bumper.last = name;
        bumper.tick = physicsTicks;
    });
}

function createScene() {
    renewPhysics();
    worldRoot = new pc.Entity('lidar-world');
    app.root.addChild(worldRoot);
    // The ground is a flat box, as in the Mobile Robot sample.
    const floor = addBody('ground', { type: 'box', size: new pc.Vec3(18, 0.10, 18) }, {
        position: new pc.Vec3(0, -0.05, 0), mass: 0, friction: wheelFriction,
        group: GROUP.ground, mask: GROUP.chassis | GROUP.wheel | GROUP.obstacle,
        material: materials.ground, render: { cast: false, receive: true }
    });
    ground = floor;
    const lines = [];
    for (let index = -9; index <= 9; index++) {
        lines.push(index, 0.003, -9, index, 0.003, 9, -9, 0.003, index, 9, 0.003, index);
    }
    lineMesh('grid-1m', new Float32Array(lines), pc.PRIMITIVE_LINES, materials.gridLines);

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
    robot.dynamic = robot.bodies.concat([hall.crate.body]);
    for (const entity of robot.bodies) {
        watchContacts(entity);
    }
    visibleOutline = LidarWorld.outline(0.025, maxRange, lidar.config.grazing - 5 * DEG)
        .filter(function (point) { return point.name !== 'crate'; });

    display = createDisplay();
    const torus = pc.Mesh.fromGeometry(device, new pc.TorusGeometry({
        ringRadius: 0.22, tubeRadius: 0.015, segments: 40, sides: 12 }));
    display.goalMarker = addMesh(worldRoot, 'goal-marker', torus, null, materials.goal, { cast: false });
    display.odometryMarker = addMesh(worldRoot, 'odometry-marker', 'cylinder', new pc.Vec3(0.32, 0.002, 0.32),
        materials.odometry, { cast: false });
    // Where the scan matching has the robot. It is hidden while that is the odometry.
    display.estimateMarker = addMesh(worldRoot, 'estimate-marker', 'cylinder', new pc.Vec3(0.32, 0.002, 0.32),
        materials.estimate, { cast: false });
    display.physicalMarker = addMesh(worldRoot, 'physical-marker', 'cylinder', new pc.Vec3(0.24, 0.002, 0.24),
        materials.physical, { cast: false });
    display.chassisTrail = createTrail('chassis-trail', materials.chassisTrail);
    display.odometryTrail = createTrail('odometry-trail', materials.odometryTrail);

    task = new LidarTask({ enter: function (state) {
        if (state === 'SUCCESS') {
            laps.successes++;
        } else if (state === 'FAIL') {
            laps.failures++;
        }
    } });
}

// The left-handed heading of the chassis: forward is (-sin(yaw), 0,
// -cos(yaw)) in the Babylon.js sample, (-sin(yaw), 0, cos(yaw)) here.
function chassisYaw() {
    const forward = bodyRotation(robot.chassis).transformVector(new pc.Vec3(0, 0, 1));
    return DifferentialDrive.wrapAngle(Math.atan2(-forward.x, forward.z));
}

// The robot pose is the midpoint of the drive axle and the chassis heading
// (left-handed).
function getPhysicalPose() {
    const middle = bodyPosition(robot.wheels[0].body).add(bodyPosition(robot.wheels[1].body)).mulScalar(0.5);
    return { x: middle.x, z: -middle.z, yaw: physicalYaw };
}

// Where Bullet has the sensor: the middle of the head, and how it is turned
// (in the scene).
function sensorFrame() {
    const rotation = bodyRotation(robot.chassis);
    return {
        origin: bodyPosition(robot.chassis).add(rotation.transformVector(new pc.Vec3(0, SENSOR_UP, 0))),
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

// The crate where Bullet has it (left-handed): its width lies along (cos
// yaw, -sin yaw) there, along (cos yaw, sin yaw) here.
function cratePose() {
    const position = bodyPosition(hall.crate.body);
    const across = bodyRotation(hall.crate.body).transformVector(new pc.Vec3(1, 0, 0));
    return { x: position.x, y: position.y, z: -position.z, yaw: Math.atan2(across.z, across.x) };
}

// The shapes of the hall with the crate where Bullet has it.
function currentShapes() {
    const pose = cratePose();
    return LidarWorld.shapesWith('crate', { x: pose.x, z: pose.z, yaw: pose.yaw });
}

// Wheel encoders: the spin of each wheel relative to the chassis, about the
// axle (+X of the chassis). Positive speed drives the robot forward. An
// angular velocity is an axial vector and changes its sign in the mirror, so
// wheel minus chassis here is chassis minus wheel in the Babylon.js sample.
function updateOdometry(dt) {
    const axle = bodyRotation(robot.chassis).transformVector(new pc.Vec3(1, 0, 0));
    const chassisRate = robot.chassis.rigidbody.angularVelocity.dot(axle);
    actualWheelSpeedLeft = robot.wheels[0].body.rigidbody.angularVelocity.dot(axle) - chassisRate;
    actualWheelSpeedRight = robot.wheels[1].body.rigidbody.angularVelocity.dot(axle) - chassisRate;
    const twist = DifferentialDrive.twist(actualWheelSpeedLeft, actualWheelSpeedRight);
    // Integrate along the heading at the middle of the step.
    const heading = odometry.yaw + twist.angular * dt / 2;
    odometry.x += -Math.sin(heading) * twist.linear * dt;
    odometry.z += -Math.cos(heading) * twist.linear * dt;
    odometry.yaw = DifferentialDrive.wrapAngle(odometry.yaw + twist.angular * dt);
    odometry.distance += Math.abs(twist.linear * dt);
}

// The nearest shape of the hall on a ray of Bullet from `origin` along the
// unit `direction` (in the scene): { distance, cosine, object } or null,
// where object is the kind of shape that the ray met. The ray
// takes the collision filter of the chassis against the hall, as the query
// of the Babylon.js sample does, so it does not see the robot or the floor.
function castBeam(origin, direction, length) {
    rayFrom.setValue(origin.x, origin.y, origin.z);
    rayTo.setValue(origin.x + direction.x * length, origin.y + direction.y * length, origin.z + direction.z * length);
    const callback = new Ammo.ClosestRayResultCallback(rayFrom, rayTo);
    callback.set_m_collisionFilterGroup(GROUP.chassis);
    callback.set_m_collisionFilterMask(GROUP.obstacle);
    app.systems.rigidbody.dynamicsWorld.rayTest(rayFrom, rayTo, callback);
    let result = null;
    if (callback.hasHit()) {
        const normal = callback.get_m_hitNormalWorld();
        const body = Ammo.castObject(callback.get_m_collisionObject(), Ammo.btRigidBody);
        result = {
            distance: callback.get_m_closestHitFraction() * length,
            cosine: Math.abs(direction.x * normal.x() + direction.y * normal.y() + direction.z * normal.z()),
            object: body && body.entity ? hall.names.get(body.entity) || '' : ''
        };
    }
    Ammo.destroy(callback);
    return result;
}

// The beams that fire in this step. Each one is a ray of Bullet against the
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
        const origin = new pc.Vec3().lerp(previousSensor.origin, now.origin, beam.fraction);
        const rotation = new pc.Quat().slerp(previousSensor.rotation, now.rotation, beam.fraction);
        // (-sin, 0, -cos) of the Babylon.js sample, mirrored.
        const direction = rotation.transformVector(new pc.Vec3(-Math.sin(beam.angle), 0, Math.cos(beam.angle)));
        const hit = castBeam(origin, direction, lidar.config.maxRange);
        let truth = null;
        let cosine = 1;
        let object = null;
        if (hit) {
            truth = hit.distance;
            cosine = hit.cosine;
            object = hit.object;
        }
        const measured = lidar.measure(truth, cosine);
        const ray = {
            index: beam.index,
            angle: beam.angle,
            range: measured.range,
            reason: measured.reason,
            truth: truth,
            cosine: cosine,
            // What the ray met, for the tests.
            object: object,
            // The pose of the sensor when the beam fired, as Bullet has it and
            // as the odometry has it, before any correction (left-handed).
            pose: { x: origin.x, z: -origin.z, yaw: Math.atan2(-direction.x, direction.z) - beam.angle },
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
    hall.crate.body.rigidbody.activate();
    hall.crate.body.rigidbody.applyImpulse(-KICK_IMPULSE, 0, 0);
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
    const angular = clamp(headingError * 1.8, -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED) * Math.min(1, distance / 0.15);
    return { linear: linear, angular: angular };
}

function updateWheelMotors(dt) {
    const desired = autoDemo ? navigationCommand() : {
        linear: targetLinearSpeed,
        angular: targetAngularSpeed
    };
    commandLinear += clamp(desired.linear - commandLinear, -LINEAR_ACCELERATION * dt, LINEAR_ACCELERATION * dt);
    commandAngular += clamp(desired.angular - commandAngular, -ANGULAR_ACCELERATION * dt, ANGULAR_ACCELERATION * dt);
    const speeds = DifferentialDrive.wheelSpeeds(commandLinear, commandAngular);
    robot.wheels[0].targetSpeed = clamp(speeds.left, -8, 8);
    robot.wheels[1].targetSpeed = clamp(speeds.right, -8, 8);
    robot.wheels.forEach(function (wheel) {
        // PlayCanvas takes the speed of a hinge motor in degrees per second.
        wheel.joint.joint.motorSpeed = wheel.targetSpeed / DEG;
    });
}

// One step of the controller, before each step of Bullet: read the encoders
// and the LiDAR, then command the wheels.
function control(dt) {
    physicalYaw = chassisYaw();
    updateOdometry(dt);
    scanStep(dt);
    updateWheelMotors(dt);
    if (autoDemo) {
        task.update(dt, {
            speed: robot.chassis.rigidbody.linearVelocity.length(),
            goalsReached: goalsReached,
            collision: physicsTicks - bumper.tick <= 2 ? bumper.name : '',
            blocked: blocked
        });
        if (task.done) {
            demoWait += dt;
            if (demoWait > DEMO_PAUSE_SECONDS && !resetPending) {
                // The next stage needs a new scene, which is not made in the
                // middle of a step.
                resetPending = true;
                setTimeout(nextStage, 0);
            }
        }
    }
    physicsTicks++;
}

// One tick: the controller, then the step of Bullet.
function tick() {
    control(TIME_STEP);
    app.systems.rigidbody.step(TIME_STEP);
    syncBodies();
}

function stepPhysics() {
    if (!paused) {
        tick();
    }
}

function nextStage() {
    if (!resetPending) {
        return;
    }
    const index = SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    scenario = SCENARIOS[(index + 1) % SCENARIOS.length].key;
    resetSimulation(true);
}

// The beam of this step from `origin` along `direction` (in the scene), and
// its point in the scan.
function showBeam(origin, direction, range) {
    if (display.beamCount < MAX_BEAMS) {
        const at = display.beamCount++ * 6;
        const length = range === null ? 0.3 : range;
        const positions = display.beams.positions;
        positions[at] = origin.x;
        positions[at + 1] = origin.y;
        positions[at + 2] = origin.z;
        positions[at + 3] = origin.x + direction.x * length;
        positions[at + 4] = origin.y + direction.y * length;
        positions[at + 5] = origin.z + direction.z * length;
    }
    const at = display.pointIndex * 16;
    display.pointIndex = (display.pointIndex + 1) % lidar.config.rays;
    display.matrices.fill(0, at, at + 16);
    if (range !== null) {
        display.matrices[at] = 1;
        display.matrices[at + 5] = 1;
        display.matrices[at + 10] = 1;
        display.matrices[at + 12] = origin.x + direction.x * range;
        display.matrices[at + 13] = origin.y + direction.y * range;
        display.matrices[at + 14] = origin.z + direction.z * range;
        display.matrices[at + 15] = 1;
    }
    display.pointsDirty = true;
}

// The map as a picture: on the floor of the scene, and in the panel with the
// robot and the route drawn over it. In the panel +X is to the right and +Z
// (left-handed) up, as the camera sees the hall at the start.
function drawMap() {
    grid.paint(surface.image.data);
    const context = surface.context;
    context.putImageData(surface.image, 0, 0);
    // The Babylon.js sample takes the colour of the map on the floor from
    // its texture twice, as diffuse and as emissive texture, and a pixel
    // comes out as its colour squared. The texture of the floor has the
    // squared colours.
    const from = surface.image.data;
    const to = surface.floorImage.data;
    for (let i = 0; i < from.length; i += 4) {
        to[i] = from[i] * from[i] / 255;
        to[i + 1] = from[i + 1] * from[i + 1] / 255;
        to[i + 2] = from[i + 2] * from[i + 2] / 255;
        to[i + 3] = from[i + 3];
    }
    surface.floorContext.putImageData(surface.floorImage, 0, 0);
    surface.texture.setSource(surface.floorCanvas);

    const panel = display.panel;
    const pen = panel.getContext('2d');
    const scale = panel.width / GRID.columns;
    pen.setTransform(1, 0, 0, 1, 0, 0);
    pen.fillStyle = '#5b6878';
    pen.fillRect(0, 0, panel.width, panel.height);
    pen.imageSmoothingEnabled = false;
    // Row 0 of the grid is the smallest Z, which is the bottom of the panel.
    pen.setTransform(scale, 0, 0, -scale, 0, panel.height);
    pen.drawImage(surface.canvas, 0, 0);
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
    display.goalMarker.setPosition(scenePoint(goal.x, 0.04, goal.z));
    display.odometryMarker.setPosition(scenePoint(odometry.x, 0.012, odometry.z));
    const estimate = getEstimatedPose();
    display.estimateMarker.setPosition(scenePoint(estimate.x, 0.014, estimate.z));
    display.estimateMarker.enabled = poseIsCorrected() && document.getElementById('odometry-display').checked;
    display.physicalMarker.setPosition(scenePoint(physical.x, 0.016, physical.z));
    if (!paused) {
        extendTrail(display.odometryTrail, display.odometryMarker.getPosition());
        extendTrail(display.chassisTrail, display.physicalMarker.getPosition());
    }
    // The head looks where its last beam went. A turn about Y there is the
    // opposite turn about Y here.
    robot.head.setLocalEulerAngles(0, -(lidarEnabled ? lidar.beamAngle(lidar.fired) : 0) / DEG, 0);
    const positions = display.beams.positions;
    for (let i = display.beamCount; i < MAX_BEAMS; i++) {
        for (let k = 0; k < 6; k++) {
            positions[i * 6 + k] = positions[k % 3];
        }
    }
    updateLines(display.beams);
    if (display.pointsDirty) {
        display.buffer.setData(display.matrices);
        display.pointsDirty = false;
    }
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
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

// Advances the simulation by one physics tick while paused.
function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    tick();
    updateReadouts();
}

function overlays() {
    return robot.overlays.concat([ground.overlay]).concat(hall.bodies.map(function (entry) { return entry.overlay; }));
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const overlay of overlays()) {
        overlay.enabled = visible;
    }
}

function setLidar(enabled) {
    lidarEnabled = enabled;
    if (!enabled) {
        scan = [];
        plan = null;
        display.matrices.fill(0);
        display.pointsDirty = true;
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
    // The joints go first: a joint of Ammo must not outlive its bodies.
    robot.joints.forEach(destroyEntity);
    destroyEntity(worldRoot);
    display.buffer.destroy();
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
    loop.reset();
    orbit.reset();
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
        display.beams.entity.enabled = event.target.checked;
    });
    document.getElementById('points').addEventListener('change', function (event) {
        display.points.enabled = event.target.checked;
    });
    document.getElementById('floor-map').addEventListener('change', function (event) {
        display.floorMap.enabled = event.target.checked;
    });
    document.getElementById('map-paths').addEventListener('change', drawMap);
    document.getElementById('odometry-display').addEventListener('change', function (event) {
        display.odometryMarker.enabled = event.target.checked;
        display.physicalMarker.enabled = event.target.checked;
        display.odometryTrail.entity.enabled = event.target.checked;
    });
    document.getElementById('trail').addEventListener('change', function (event) {
        display.chassisTrail.entity.enabled = event.target.checked;
    });
    document.getElementById('pause').addEventListener('click', function () {
        setPaused(!paused);
    });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', resetSimulation);
    syncControls();
}

function resizeCanvas() {
    const bounds = canvas.parentElement.getBoundingClientRect();
    app.resizeCanvas(Math.round(bounds.width), Math.round(bounds.height));
}

// The number of entries of a list or a set of the graphics device.
function sizeOf(collection) {
    if (!collection) {
        return 0;
    }
    return collection.size !== undefined ? collection.size : collection.length;
}

// What PlayCanvas holds: a reset must bring these numbers back.
function counts() {
    return {
        bodies: Object.keys(app.systems.rigidbody.store).length,
        collisions: Object.keys(app.systems.collision.store).length,
        joints: Object.keys(app.systems.joint.store).length,
        renderComponents: app.root.findComponents('render').length,
        entities: app.root.find(function () { return true; }).length,
        materials: Object.keys(materials).length,
        textures: sizeOf(device.textures),
        buffers: sizeOf(device.buffers)
    };
}

// The state and functions that tests/playcanvas-ammojs/lidar_sensor.js uses.
// Points and poses are left-handed, as in the Babylon.js sample.
window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    AXLE_OFFSET: AXLE_OFFSET,
    SENSOR_UP: SENSOR_UP,
    FINAL_TOLERANCE: FINAL_TOLERANCE,
    GRID: GRID,
    SCENARIOS: SCENARIOS,
    FRICTION: FRICTION,
    PLAYCANVAS_VERSION: PLAYCANVAS_VERSION,
    AMMO_URLS: AMMO_URLS,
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
    get wheelFriction() { return wheelFriction; },
    get commandLinear() { return commandLinear; },
    get commandAngular() { return commandAngular; },
    get wheelSpeeds() { return [actualWheelSpeedLeft, actualWheelSpeedRight]; },
    get app() { return app; },
    get device() { return device; },
    get robot() { return robot; },
    get hall() { return hall; },
    get ground() { return ground; },
    get display() { return display; },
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
    castBeam: castBeam,
    bodyPosition: bodyPosition,
    bodyRotation: bodyRotation,
    getPhysicalPose: getPhysicalPose,
    getEstimatedPose: getEstimatedPose,
    estimatedSensorPose: estimatedSensorPose,
    cratePose: cratePose,
    currentShapes: currentShapes,
    mapQuality: mapQuality,
    updateReadouts: updateReadouts,
    // Where Bullet has the sensor (left-handed).
    sensorOrigin: function () {
        const origin = sensorFrame().origin;
        return { x: origin.x, y: origin.y, z: -origin.z };
    },
    // The wireframes of the collision shapes that are shown.
    shownShapes: function () {
        return overlays().filter(function (overlay) { return overlay.enabled; }).length;
    },
    // One tick of the physics, whatever Pause says.
    tick: tick,
    // One rendered frame of `milliseconds` for the fixed-step loop.
    advanceFrame: function (milliseconds) { loop.advance(milliseconds / 1000); },
    stopLoop: function () { manualMode = true; loop.stop(); },
    startLoop: function () { manualMode = false; loop.start(); },
    counts: counts
};

async function init() {
    await loadAmmo();
    const graphics = await createApp(canvas, new URLSearchParams(location.search).get('renderer') || 'auto');
    app = graphics.app;
    device = graphics.device;
    app.start();
    configurePhysics(app, TIME_STEP);
    app.systems.rigidbody.gravity.set(0, -GRAVITY, 0);
    rayFrom = new Ammo.btVector3(0, 0, 0);
    rayTo = new Ammo.btVector3(0, 0, 0);
    surface = createSurface();
    createMaterials();
    setupStage();
    wheelFriction = scenarioSettings().friction;
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    createScene();
    app.on('update', function (dt) {
        if (!manualMode && loop.running) {
            loop.advance(dt);
        }
        updateReadouts();
    });
    resizeCanvas();
    resizeObserver = new ResizeObserver(resizeCanvas);
    resizeObserver.observe(canvas.parentElement);
    window.addEventListener('resize', resizeCanvas);
    app.on('destroy', function () {
        resizeObserver.disconnect();
        window.removeEventListener('resize', resizeCanvas);
        Object.values(materials).forEach(destroyMaterial);
        surface.texture.destroy();
        Ammo.destroy(rayFrom);
        Ammo.destroy(rayTo);
    });
    setupControls();
    document.getElementById('controls').disabled = false;
    document.getElementById('status').textContent =
        (device.isWebGPU ? 'WebGPU' : 'WebGL 2') + ' | PlayCanvas ' + PLAYCANVAS_VERSION +
        ' | Ammo.js | Physics: 120 Hz';
}

init().catch(reportError);
