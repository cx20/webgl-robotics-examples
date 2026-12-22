import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    GRAVITY, RHODONITE_VERSION, RAPIER_VERSION, FixedStepLoop, createApp, createMaterial,
    createMesh, createStage, disposeEntities, loadRapier, localAxis, localPoint, mirrorAxis,
    mirrorPoint, mirrorRotation, quaternionFromAxis, quaternionMultiply, refreshEntities,
    render, rotateVector, setEntityPose
} from '../rhodonite-rapier-common.js?v=20261211a';

// Task space is the frame of the Babylon.js sample (left-handed, the robot
// looks along -Z). Rapier and Rhodonite get every point, axis and rotation
// mirrored in Z (see docs/engines/rhodonite-rapier.md); the sensor, the map
// and the controller work in task space, as in the Babylon.js sample.
const TIME_STEP = 1 / 120;
const DEG = Math.PI / 180;
const WHEEL_TORQUE = 30;
// Damping of the velocity motors of the wheels (N m s/rad), as in the Mobile
// Robot sample of this stack.
const MOTOR_DAMPING = 18;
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
// Sections of each trail, as the TrailMesh of the Babylon.js sample.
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
// Intensity of the sun. The lights are kept low, as in the Babylon.js
// sample: the map lies on the floor in a pale colour, and the walls and the
// beams have to stand out from it.
const SUN_INTENSITY = 2.2;
const IDENTITY = { x: 0, y: 0, z: 0, w: 1 };
const canvas = document.getElementById('c');

let app;
let stage;
let materials;
let display;
let loop;
let world;
let eventQueue;
let robot;
let hall;
let task;
let lidar;
let grid;
// Entities of the scene, made again on each Reset; the display is made once.
let sceneEntities = [];
let overlays = [];
let manualMode = false;
let lastFrameTime = 0;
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
let contacts = new Map();
let kicked = false;
// A test can watch every beam here.
let rayObserver = null;
let ray;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    loop?.stop();
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

function vector(x, y, z) {
    return { x: x, y: y, z: z };
}

function add(a, b) {
    return vector(a.x + b.x, a.y + b.y, a.z + b.z);
}

function scale(a, factor) {
    return vector(a.x * factor, a.y * factor, a.z * factor);
}

function dot(a, b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

function lerp(a, b, t) {
    return vector(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t);
}

// Quaternion.Slerp of Babylon.js.
function slerp(a, b, t) {
    let cosine = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    const flip = cosine < 0;
    if (flip) {
        cosine = -cosine;
    }
    let first;
    let second;
    if (cosine > 0.999999) {
        first = 1 - t;
        second = flip ? -t : t;
    } else {
        const angle = Math.acos(cosine);
        const inverse = 1 / Math.sin(angle);
        first = Math.sin((1 - t) * angle) * inverse;
        second = (flip ? -1 : 1) * Math.sin(t * angle) * inverse;
    }
    return {
        x: first * a.x + second * b.x, y: first * a.y + second * b.y,
        z: first * a.z + second * b.z, w: first * a.w + second * b.w
    };
}

// Quaternion.toEulerAngles().y of Babylon.js: the yaw of a task-space rotation.
function yawOf(q) {
    return Math.atan2(2 * (q.z * q.x + q.y * q.w), q.z * q.z - q.x * q.x - q.y * q.y + q.w * q.w);
}

// Pose and velocities of a Rapier body in task space.
function taskPosition(body) {
    return mirrorPoint(body.translation());
}

function taskRotation(body) {
    return mirrorRotation(body.rotation());
}

function taskAngularVelocity(body) {
    return mirrorAxis(body.angvel());
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

function createMaterials() {
    const engine = app.engine;
    materials = {
        ground: createMaterial(engine, '#7c8796', { shadow: true }),
        chassis: createMaterial(engine, '#387ace'),
        left: createMaterial(engine, '#f2c94c'),
        right: createMaterial(engine, '#41b6c4'),
        caster: createMaterial(engine, '#64748b'),
        wall: createMaterial(engine, '#8f9bab'),
        rack: createMaterial(engine, '#c08a2b'),
        pillar: createMaterial(engine, '#475569'),
        corner: createMaterial(engine, '#74808f'),
        crate: createMaterial(engine, '#ef6b4a'),
        mast: createMaterial(engine, '#334155'),
        head: createMaterial(engine, '#1e293b'),
        lens: createMaterial(engine, '#ef4444', { lighting: false }),
        grid: createMaterial(engine, '#96a3b3', { lighting: false }),
        beams: createMaterial(engine, '#ef4444', { lighting: false, opacity: 0.55 }),
        points: createMaterial(engine, '#dc2626', { lighting: false }),
        goal: createMaterial(engine, '#8b5cf6', { lighting: false }),
        odometry: createMaterial(engine, '#10b981', { lighting: false }),
        estimate: createMaterial(engine, '#0891b2', { lighting: false }),
        physical: createMaterial(engine, '#ef4444', { lighting: false }),
        chassisTrail: createMaterial(engine, '#2563eb', { lighting: false }),
        shape: createMaterial(engine, '#ff2bd6', { wireframe: true, opacity: SHAPE_ALPHA })
    };
    for (const key of ['points', 'goal', 'odometry', 'estimate', 'physical', 'chassisTrail']) {
        materials[key].cullFace = false;
    }
}

// A mesh of our own vertices (Rhodonite frame). With `dynamic` the vertices
// can be changed later with update().
function customShape(positions, mode, material, texcoords) {
    const attributes = [positions];
    const semantics = [Rn.VertexAttribute.Position.XYZ];
    if (texcoords) {
        attributes.push(texcoords);
        semantics.push(Rn.VertexAttribute.Texcoord0.XY);
    }
    const primitive = Rn.Primitive.createPrimitive(app.engine, {
        attributes: attributes, attributeSemantics: semantics, primitiveMode: mode, material: material
    });
    const entity = Rn.MeshHelper.createShape(app.engine, primitive);
    // The positions are written into the array of the accessor itself. One
    // call of setVec3 then marks the primitive as changed, and Rhodonite
    // uploads its vertices again before it draws it. (copyFromTypedArray
    // marks it once for every vertex, which took 50 ms for the points.)
    const accessor = primitive.attributeAccessors[0];
    const view = accessor.getTypedArray();
    if (view.buffer !== accessor.getUint8Array().buffer || view.length !== positions.length) {
        throw new Error('The vertices of a Rhodonite primitive cannot be changed in place.');
    }
    return {
        entity: entity, positions: view,
        update() { accessor.setVec3(0, view[0], view[1], view[2], {}); }
    };
}

// The lines of the wireframe of the capsule of the pillar (axis along Y,
// `height` between the centres of the domes), 1 mm outside the shape as the
// other wireframes of this stack.
function capsuleLines(radius, height) {
    const lines = [];
    const r = radius + 0.001;
    const h = height / 2;
    const segments = 32;
    const push = function (a, b) { lines.push(a[0], a[1], a[2], b[0], b[1], b[2]); };
    for (const side of [-1, 1]) {
        for (let i = 0; i < segments; i++) {
            const a = i / segments * 2 * Math.PI;
            const b = (i + 1) / segments * 2 * Math.PI;
            push([r * Math.cos(a), side * h, r * Math.sin(a)], [r * Math.cos(b), side * h, r * Math.sin(b)]);
            const latitude = side * Math.PI / 4;
            const ring = r * Math.cos(latitude);
            push([ring * Math.cos(a), side * h + r * Math.sin(latitude), ring * Math.sin(a)],
                [ring * Math.cos(b), side * h + r * Math.sin(latitude), ring * Math.sin(b)]);
        }
        for (let k = 0; k < 4; k++) {
            const turn = k / 4 * Math.PI;
            for (let i = 0; i < 16; i++) {
                const a = i / 16 * Math.PI;
                const b = (i + 1) / 16 * Math.PI;
                push([r * Math.cos(a) * Math.cos(turn), side * (h + r * Math.sin(a)), r * Math.cos(a) * Math.sin(turn)],
                    [r * Math.cos(b) * Math.cos(turn), side * (h + r * Math.sin(b)), r * Math.cos(b) * Math.sin(turn)]);
            }
        }
    }
    for (let k = 0; k < 12; k++) {
        const a = k / 12 * 2 * Math.PI;
        push([r * Math.cos(a), -h, r * Math.sin(a)], [r * Math.cos(a), h, r * Math.sin(a)]);
    }
    return new Float32Array(lines);
}

function packGroups(group, mask) {
    return ((group & 0xffff) << 16) | (mask & 0xffff);
}

// A Rapier body with one collider. `position` and `rotation` are in the
// Rapier frame. Every collider combines friction by the minimum, as Havok
// does in the Babylon.js sample; Rapier takes the average by default.
function addBody(spec) {
    const description = spec.mass > 0 ? RAPIER.RigidBodyDesc.dynamic() : RAPIER.RigidBodyDesc.fixed();
    description.setTranslation(spec.position.x, spec.position.y, spec.position.z);
    description.setRotation(spec.rotation || IDENTITY);
    if (spec.mass > 0) {
        description.setLinearDamping(spec.damping[0]).setAngularDamping(spec.damping[1]);
        description.setCanSleep(spec.canSleep !== false);
    }
    const body = world.createRigidBody(description);
    let collider;
    let volume;
    if (spec.type === 'box') {
        collider = RAPIER.ColliderDesc.cuboid(spec.size.x / 2, spec.size.y / 2, spec.size.z / 2);
        volume = spec.size.x * spec.size.y * spec.size.z;
    } else if (spec.type === 'cylinder') {
        collider = RAPIER.ColliderDesc.cylinder(spec.height / 2, spec.radius);
        volume = Math.PI * spec.radius * spec.radius * spec.height;
    } else if (spec.type === 'capsule') {
        collider = RAPIER.ColliderDesc.capsule(spec.height / 2, spec.radius);
        volume = Math.PI * spec.radius * spec.radius * (spec.height + 4 * spec.radius / 3);
    } else {
        collider = RAPIER.ColliderDesc.ball(spec.radius);
        volume = 4 * Math.PI * Math.pow(spec.radius, 3) / 3;
    }
    collider.setFriction(spec.friction).setRestitution(0)
        .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Min)
        .setCollisionGroups(packGroups(spec.group, spec.mask));
    if (spec.mass > 0) {
        collider.setDensity(spec.mass / volume);
    }
    if (spec.events) {
        collider.setActiveEvents(RAPIER.ActiveEvents.COLLISION_EVENTS);
    }
    const record = { name: spec.name, spec: spec, body: body, collider: world.createCollider(collider, body), meshes: [] };
    if (spec.material) {
        const mesh = createMesh(app.engine, {
            type: spec.type, size: spec.size, radius: spec.radius, height: spec.height,
            radialSegments: spec.radialSegments, material: spec.material
        });
        record.meshes.push(mesh);
        sceneEntities.push(mesh);
    }
    let overlay;
    if (spec.type === 'capsule') {
        overlay = customShape(capsuleLines(spec.radius, spec.height), Rn.PrimitiveMode.Lines, materials.shape).entity;
    } else {
        overlay = createMesh(app.engine, {
            type: spec.type, size: spec.size, radius: spec.radius, height: spec.height, material: materials.shape
        });
    }
    overlays.push({ entity: overlay, body: body });
    sceneEntities.push(overlay);
    return record;
}

// The robot of the Mobile Robot sample, with a LiDAR on its chassis. `start`
// is where the midpoint of the drive axle stands (task space); the robot
// looks along -Z of task space, +Z of Rapier.
function createRobot(start) {
    const result = { wheels: [], bodies: [], joints: [] };
    const touch = { canSleep: false, events: true };
    const chassis = addBody(Object.assign({
        name: 'robot-chassis', type: 'box', size: vector(0.82, 0.30, 1.12),
        position: mirrorPoint(vector(start.x, 0.42, start.z - AXLE_OFFSET)), mass: CHASSIS_MASS,
        damping: [0.08, 0.3], friction: 0.75, group: GROUP.chassis, mask: GROUP.ground | GROUP.obstacle,
        material: materials.chassis
    }, touch));
    result.chassis = chassis;
    result.bodies.push(chassis);
    // A turn about Z is the same in both frames. The hinge about +X of Rapier
    // rolls the wheel forward (+Z of Rapier) at a positive motor speed.
    const wheelTurn = quaternionFromAxis(vector(0, 0, 1), -90);
    const radius = DifferentialDrive.constants.wheelRadius;
    for (const entry of [{ name: 'left-wheel', side: -1, material: materials.left },
        { name: 'right-wheel', side: 1, material: materials.right }]) {
        const center = mirrorPoint(vector(
            start.x + entry.side * DifferentialDrive.constants.wheelSeparation / 2, radius, start.z));
        const wheel = addBody(Object.assign({
            name: entry.name, type: 'cylinder', radius: radius, height: 0.12, radialSegments: 40,
            position: center, rotation: wheelTurn, mass: 0.45, damping: [0.02, 0.08], friction: wheelFriction,
            group: GROUP.wheel, mask: GROUP.ground | GROUP.obstacle, material: entry.material
        }, touch));
        const joint = world.createImpulseJoint(RAPIER.JointData.revoluteWithAxes(
            localPoint(chassis.body, center), localPoint(wheel.body, center),
            localAxis(chassis.body, vector(1, 0, 0)), localAxis(wheel.body, vector(1, 0, 0))),
        chassis.body, wheel.body, true);
        joint.setContactsEnabled(false);
        joint.configureMotorModel(RAPIER.MotorModel.ForceBased);
        joint.configureMotorVelocity(0, MOTOR_DAMPING);
        joint.setMotorMaxForce(WHEEL_TORQUE);
        result.joints.push(joint);
        result.bodies.push(wheel);
        result.wheels.push({ name: entry.name, side: entry.side, record: wheel, body: wheel.body, joint: joint,
            targetSpeed: 0 });
    }
    const casterCenter = mirrorPoint(vector(start.x, 0.12, start.z - 0.46 - AXLE_OFFSET));
    const caster = addBody(Object.assign({
        name: 'caster-wheel', type: 'sphere', radius: 0.12, position: casterCenter, mass: 0.25,
        damping: [0, 0.1], friction: 0.3, group: GROUP.wheel, mask: GROUP.ground | GROUP.obstacle,
        material: materials.caster
    }, touch));
    const casterJoint = world.createImpulseJoint(RAPIER.JointData.spherical(
        localPoint(chassis.body, casterCenter), localPoint(caster.body, casterCenter)),
    chassis.body, caster.body, true);
    casterJoint.setContactsEnabled(false);
    result.joints.push(casterJoint);
    result.bodies.push(caster);
    result.caster = caster;

    // The LiDAR is drawn, not simulated as a body: a mast, and a head that
    // turns with the beam. Its rays start in the middle of the head.
    result.mast = createMesh(app.engine, { type: 'cylinder', radius: 0.03, height: SENSOR_UP - 0.15,
        radialSegments: 16, material: materials.mast });
    result.head = createMesh(app.engine, { type: 'cylinder', radius: 0.09, height: 0.08, material: materials.head });
    result.lens = createMesh(app.engine, { type: 'box', size: vector(0.07, 0.04, 0.02), material: materials.lens });
    sceneEntities.push(result.mast, result.head, result.lens);
    return result;
}

// The hall: a Rapier body for every shape of LidarWorld.
function createHall() {
    const bodies = [];
    const names = new Map();
    let crate = null;
    for (const shape of LidarWorld.shapes) {
        const kind = shape.name.startsWith('wall') ? 'wall' : shape.name;
        const common = {
            name: shape.name, mass: shape.mass || 0, damping: [0, 0.05],
            friction: shape.movable ? 0.5 : 0.8, group: GROUP.obstacle,
            mask: GROUP.chassis | GROUP.wheel | GROUP.obstacle | (shape.movable ? GROUP.ground : 0),
            position: mirrorPoint(vector(shape.x, shape.height / 2, shape.z))
        };
        let record;
        if (shape.type === 'cylinder') {
            // The round pillar is a capsule, as in the Babylon.js sample. It
            // stands on the floor with its lower dome below it.
            record = addBody(Object.assign(common, { type: 'capsule', radius: shape.radius, height: shape.height }));
            const side = createMesh(app.engine, { type: 'cylinder', radius: shape.radius, height: shape.height,
                radialSegments: 48, material: materials.pillar });
            const dome = createMesh(app.engine, { type: 'sphere', radius: shape.radius, material: materials.pillar });
            side.position = Rn.Vector3.fromCopy3(common.position.x, common.position.y, common.position.z);
            dome.position = Rn.Vector3.fromCopy3(common.position.x, shape.height, common.position.z);
            sceneEntities.push(side, dome);
        } else {
            record = addBody(Object.assign(common, {
                type: 'box', size: vector(shape.width, shape.height, shape.depth),
                rotation: mirrorRotation(quaternionFromAxis(vector(0, 1, 0), (shape.yaw || 0) / DEG)),
                material: materials[kind]
            }));
        }
        names.set(record.collider.handle, kind);
        const entry = { shape: shape, record: record, body: record.body };
        bodies.push(entry);
        if (shape.movable) {
            crate = entry;
        }
    }
    return { bodies: bodies, names: names, crate: crate };
}

// Vertices of a flat torus-like ring in the XZ plane (Rhodonite frame), for
// the goal marker.
function torusPositions(radius, tube, segments, sides) {
    const result = [];
    const pointAt = function (i, j) {
        const a = i / segments * 2 * Math.PI;
        const b = j / sides * 2 * Math.PI;
        const ring = radius + tube * Math.cos(b);
        return [ring * Math.cos(a), tube * Math.sin(b), ring * Math.sin(a)];
    };
    for (let i = 0; i < segments; i++) {
        for (let j = 0; j < sides; j++) {
            const a = pointAt(i, j);
            const b = pointAt(i + 1, j);
            const c = pointAt(i + 1, j + 1);
            const d = pointAt(i, j + 1);
            result.push(...a, ...b, ...c, ...a, ...c, ...d);
        }
    }
    return new Float32Array(result);
}

// A trail as a flat ribbon on the floor: one quad from each point to the next.
function createTrail(width, height, material) {
    const shape = customShape(new Float32Array(TRAIL_LENGTH * 18), Rn.PrimitiveMode.Triangles, material);
    return {
        entity: shape.entity, cursor: 0, last: null, dirty: false,
        add(x, z) {
            if (this.last && Math.hypot(x - this.last.x, z - this.last.z) < 1e-5) {
                return;
            }
            if (this.last) {
                const dx = x - this.last.x;
                const dz = z - this.last.z;
                const length = Math.hypot(dx, dz);
                const nx = -dz / length * width / 2;
                const nz = dx / length * width / 2;
                const p = shape.positions;
                const at = (this.cursor % TRAIL_LENGTH) * 18;
                const corners = [[this.last.x + nx, this.last.z + nz], [this.last.x - nx, this.last.z - nz],
                    [x - nx, z - nz], [this.last.x + nx, this.last.z + nz], [x - nx, z - nz], [x + nx, z + nz]];
                corners.forEach(function (corner, k) {
                    p[at + k * 3] = corner[0];
                    p[at + k * 3 + 1] = height;
                    p[at + k * 3 + 2] = -corner[1];
                });
                this.cursor++;
                this.dirty = true;
            }
            this.last = { x: x, z: z };
        },
        clear() {
            shape.positions.fill(0);
            this.cursor = 0;
            this.last = null;
            this.dirty = true;
        },
        flush() {
            if (this.dirty) {
                shape.update();
                this.dirty = false;
            }
        }
    };
}

// What is drawn of the sensor and the map: the beams of the last step, the
// points of the last turn of the head, and the map on the floor. Made once;
// Reset clears it.
function createDisplay() {
    const entities = [];
    const beams = customShape(new Float32Array(MAX_BEAMS * 6), Rn.PrimitiveMode.Lines, materials.beams);
    entities.push(beams.entity);

    // The points: a small cube for each beam of a turn, of 36 vertices. A
    // point that is not there has all its vertices in one place.
    const rays = LidarModel.defaults.rays;
    const points = customShape(new Float32Array(rays * 108), Rn.PrimitiveMode.Triangles, materials.points);
    entities.push(points.entity);
    const cube = [];
    const h = POINT_SIZE / 2;
    const faces = [[0, 1, 2], [1, 2, 0], [2, 0, 1]];
    for (const [u, v, w] of faces) {
        for (const sign of [-1, 1]) {
            const corner = function (a, b) {
                const c = [0, 0, 0];
                c[u] = a * h;
                c[v] = b * h;
                c[w] = sign * h;
                return c;
            };
            cube.push(...corner(-1, -1), ...corner(1, -1), ...corner(1, 1),
                ...corner(-1, -1), ...corner(1, 1), ...corner(-1, 1));
        }
    }

    // The map on the floor: a texture of a pixel for each cell. Row 0 of the
    // grid is the smallest Z of task space, and lies at v = 0.
    const width = GRID.columns * GRID.cell;
    const depth = GRID.rows * GRID.cell;
    const x0 = GRID.minX;
    const x1 = GRID.minX + width;
    const z0 = -GRID.minZ;
    const z1 = -(GRID.minZ + depth);
    const y = 0.006;
    const mapCanvas = document.createElement('canvas');
    mapCanvas.width = GRID.columns;
    mapCanvas.height = GRID.rows;
    const context = mapCanvas.getContext('2d');
    const image = context.createImageData(GRID.columns, GRID.rows);
    const texture = new Rn.Texture(app.engine);
    texture.allocate({ width: GRID.columns, height: GRID.rows, format: Rn.TextureFormat.RGBA8, mipLevelCount: 1 });
    const sampler = new Rn.Sampler(app.engine, {
        magFilter: Rn.TextureParameter.Nearest, minFilter: Rn.TextureParameter.Nearest,
        wrapS: Rn.TextureParameter.ClampToEdge, wrapT: Rn.TextureParameter.ClampToEdge
    });
    sampler.create();
    const mapMaterial = createMaterial(app.engine, '#ffffff', { lighting: false, opacity: 0.8 });
    mapMaterial.setTextureParameter('baseColorTexture', texture, sampler);
    const floorMap = customShape(new Float32Array([x0, y, z0, x1, y, z0, x1, y, z1, x0, y, z0, x1, y, z1, x0, y, z1]),
        Rn.PrimitiveMode.Triangles, mapMaterial, new Float32Array([0, 0, 1, 0, 1, 1, 0, 0, 1, 1, 0, 1]));
    entities.push(floorMap.entity);

    const goalMarker = customShape(torusPositions(0.205, 0.015, 40, 8), Rn.PrimitiveMode.Triangles, materials.goal).entity;
    const odometryMarker = createMesh(app.engine, { type: 'cylinder', radius: 0.16, height: 0.002, material: materials.odometry });
    // Where the scan matching has the robot. It is hidden while that is the odometry.
    const estimateMarker = createMesh(app.engine, { type: 'cylinder', radius: 0.16, height: 0.002, material: materials.estimate });
    const physicalMarker = createMesh(app.engine, { type: 'cylinder', radius: 0.12, height: 0.002, material: materials.physical });
    entities.push(goalMarker, odometryMarker, estimateMarker, physicalMarker);
    const chassisTrail = createTrail(0.02, 0.016, materials.chassisTrail);
    const odometryTrail = createTrail(0.016, 0.012, materials.odometry);
    entities.push(chassisTrail.entity, odometryTrail.entity);

    // The grid of 1 m on the floor.
    const lines = [];
    for (let index = -9; index <= 9; index++) {
        lines.push(index, 0.003, -9, index, 0.003, 9, -9, 0.003, index, 9, 0.003, index);
    }
    entities.push(customShape(new Float32Array(lines), Rn.PrimitiveMode.Lines, materials.grid).entity);
    return {
        entities: entities, beams: beams, beamCount: 0, points: points, cube: cube, pointIndex: 0, pointsDirty: true,
        floorMap: floorMap, texture: texture, image: image, context: context, mapDirty: true,
        goalMarker: goalMarker, odometryMarker: odometryMarker,
        estimateMarker: estimateMarker, physicalMarker: physicalMarker,
        chassisTrail: chassisTrail, odometryTrail: odometryTrail,
        panel: document.getElementById('map')
    };
}

function freshScanStats() {
    return { returns: 0, range: 0, near: 0, grazing: 0, nearest: Infinity };
}

function createScene() {
    world = new RAPIER.World(vector(0, GRAVITY, 0));
    world.timestep = TIME_STEP;
    // The solver of the Mobile Robot sample of this stack.
    world.integrationParameters.numSolverIterations = 24;
    world.integrationParameters.numInternalPgsIterations = 2;
    eventQueue = new RAPIER.EventQueue(true);
    contacts = new Map();
    sceneEntities = [];
    overlays = [];
    // The ground is a flat box, as in the Mobile Robot sample.
    const ground = addBody({
        name: 'ground', type: 'box', size: vector(18, 0.10, 18), position: vector(0, -0.05, 0), mass: 0,
        friction: wheelFriction, group: GROUP.ground, mask: GROUP.chassis | GROUP.wheel | GROUP.obstacle,
        material: materials.ground
    });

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
    ray = new RAPIER.Ray(vector(0, 0, 0), vector(0, 0, 1));

    hall = createHall();
    robot = createRobot(LidarWorld.start);
    robot.ground = ground;
    robot.colliders = new Set(robot.bodies.map(function (record) { return record.collider.handle; }));
    // Rapier puts new colliders into the tree of its scene queries only in a
    // step. A step of zero length does that and moves nothing, so the beams of
    // the first tick meet the hall, as the rays of Havok do.
    world.timestep = 0;
    world.step(eventQueue);
    world.timestep = TIME_STEP;
    visibleOutline = LidarWorld.outline(0.025, maxRange, lidar.config.grazing - 5 * DEG)
        .filter(function (point) { return point.name !== 'crate'; });

    display.beamCount = 0;
    display.points.positions.fill(0);
    display.pointIndex = 0;
    display.pointsDirty = true;
    display.mapDirty = true;
    display.chassisTrail.clear();
    display.odometryTrail.clear();

    task = new LidarTask({ enter: function (state) {
        if (state === 'SUCCESS') {
            laps.successes++;
        } else if (state === 'FAIL') {
            laps.failures++;
        }
    } });
    refreshEntities(app, sceneEntities.concat(display.entities));
}

// The robot pose is the midpoint of the drive axle and the chassis heading.
function getPhysicalPose() {
    const left = taskPosition(robot.wheels[0].body);
    const right = taskPosition(robot.wheels[1].body);
    return { x: (left.x + right.x) / 2, z: (left.z + right.z) / 2, yaw: physicalYaw };
}

// Where Rapier has the sensor: the middle of the head, and how it is turned
// (task space).
function sensorFrame() {
    const rotation = taskRotation(robot.chassis.body);
    return {
        origin: add(taskPosition(robot.chassis.body), rotateVector(vector(0, SENSOR_UP, 0), rotation)),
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

// Where Rapier has the crate (task space).
function cratePose() {
    const body = hall.crate.body;
    const position = taskPosition(body);
    return { x: position.x, y: position.y, z: position.z, yaw: yawOf(taskRotation(body)) };
}

// The shapes of the hall with the crate where Rapier has it.
function currentShapes() {
    const pose = cratePose();
    return LidarWorld.shapesWith('crate', { x: pose.x, z: pose.z, yaw: pose.yaw });
}

// Wheel encoders: the spin of each wheel relative to the chassis, about the
// axle. Positive speed drives the robot forward.
function updateOdometry(dt) {
    const axle = rotateVector(vector(1, 0, 0), taskRotation(robot.chassis.body));
    const chassisRate = dot(taskAngularVelocity(robot.chassis.body), axle);
    actualWheelSpeedLeft = chassisRate - dot(taskAngularVelocity(robot.wheels[0].body), axle);
    actualWheelSpeedRight = chassisRate - dot(taskAngularVelocity(robot.wheels[1].body), axle);
    const twist = DifferentialDrive.twist(actualWheelSpeedLeft, actualWheelSpeedRight);
    // Integrate along the heading at the middle of the step.
    const heading = odometry.yaw + twist.angular * dt / 2;
    odometry.x += -Math.sin(heading) * twist.linear * dt;
    odometry.z += -Math.cos(heading) * twist.linear * dt;
    odometry.yaw = DifferentialDrive.wrapAngle(odometry.yaw + twist.angular * dt);
    odometry.distance += Math.abs(twist.linear * dt);
}

// The nearest shape of the hall on a ray from `origin` along the unit vector
// `direction` (task space): { distance, cosine } or null. The ray is a ray
// cast of Rapier, mirrored into its frame; the cosine between the ray and the
// normal of the surface is the same in both frames. The query sees only the
// colliders of the hall, as the query of the Babylon.js sample.
function castBeam(origin, direction, length) {
    ray.origin = mirrorPoint(origin);
    ray.dir = mirrorPoint(direction);
    const hit = world.castRayAndGetNormal(ray, length, true, undefined,
        packGroups(GROUP.chassis, GROUP.obstacle));
    if (!hit) {
        return null;
    }
    return { distance: hit.timeOfImpact, cosine: Math.abs(dot(direction, mirrorPoint(hit.normal))) };
}

// The beams that fire in this step. Each one is a ray of Rapier against the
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
        const origin = lerp(previousSensor.origin, now.origin, beam.fraction);
        const rotation = slerp(previousSensor.rotation, now.rotation, beam.fraction);
        const direction = rotateVector(vector(-Math.sin(beam.angle), 0, -Math.cos(beam.angle)), rotation);
        const hit = castBeam(origin, direction, lidar.config.maxRange);
        let truth = null;
        let cosine = 1;
        if (hit) {
            truth = hit.distance;
            cosine = hit.cosine;
        }
        const measured = lidar.measure(truth, cosine);
        const entry = {
            index: beam.index,
            angle: beam.angle,
            range: measured.range,
            reason: measured.reason,
            truth: truth,
            cosine: cosine,
            // The pose of the sensor when the beam fired, as Rapier has it and
            // as the odometry has it, before any correction.
            pose: { x: origin.x, z: origin.z, yaw: Math.atan2(-direction.x, -direction.z) - beam.angle },
            odometry: LidarModel.between(previousOdometry, wheels, beam.fraction),
            time: (physicsTicks + beam.fraction) * TIME_STEP
        };
        scan.push(entry);
        if (measured.range === null) {
            scanStats[measured.reason]++;
        } else {
            scanStats.returns++;
            scanStats.nearest = Math.min(scanStats.nearest, measured.range);
        }
        showBeam(origin, direction, measured.range);
        if (rayObserver) {
            rayObserver(entry);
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
    for (const entry of finished) {
        // A beam that did not come back says nothing: it may have gone out of
        // range, or met a surface too flat to reflect it.
        if (entry.range === null) {
            continue;
        }
        // With the motion correction each beam is drawn from where the robot
        // was when it fired. Without it the whole scan is drawn from where
        // the robot was at its end.
        const source = motionCorrection ? entry : end;
        const pose = mapWithTruth ? source.pose : ScanMatcher.apply(poseCorrection, source.odometry);
        const point = LidarModel.endpoint(pose, entry.angle, entry.range);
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

// A push on the crate, as a foot would give it: an impulse toward -X at the
// centre of the crate. X is the same in both frames.
function kickCrate() {
    kicked = true;
    hall.crate.body.applyImpulse(mirrorPoint(vector(-KICK_IMPULSE, 0, 0)), true);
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
        wheel.joint.configureMotorVelocity(wheel.targetSpeed, MOTOR_DAMPING);
    });
}

// One step of the controller, before each step of Rapier: read the encoders
// and the LiDAR, then command the wheels.
function control(dt) {
    physicalYaw = DifferentialDrive.wrapAngle(yawOf(taskRotation(robot.chassis.body)));
    updateOdometry(dt);
    scanStep(dt);
    updateWheelMotors(dt);
    if (autoDemo) {
        const velocity = robot.chassis.body.linvel();
        task.update(dt, {
            speed: Math.hypot(velocity.x, velocity.y, velocity.z),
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

// The bumper: Rapier reports when a collider of the robot starts and stops
// touching a shape of the hall. Like the collision callbacks of Havok, a touch
// that goes on is reported in every step.
function readContacts() {
    eventQueue.drainCollisionEvents(function (first, second, started) {
        const other = robot.colliders.has(first) ? second : robot.colliders.has(second) ? first : null;
        if (other === null || !hall.names.has(other)) {
            return;
        }
        const key = first + ':' + second;
        if (started) {
            contacts.set(key, hall.names.get(other));
        } else {
            contacts.delete(key);
        }
    });
    for (const name of contacts.values()) {
        // A contact that goes on, or that chatters, is one contact.
        if (physicsTicks - bumper.tick > BUMPER_TICKS || name !== bumper.last) {
            bumper.count++;
        }
        bumper.name = name;
        bumper.last = name;
        bumper.tick = physicsTicks;
    }
}

// One tick: the controller, then a step of Rapier.
function physicsTick() {
    control(TIME_STEP);
    world.step(eventQueue);
    readContacts();
}

function nextStage() {
    if (!resetPending) {
        return;
    }
    const index = SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    scenario = SCENARIOS[(index + 1) % SCENARIOS.length].key;
    resetSimulation(true);
}

// The beam of this step from `origin` along `direction` (task space), and its
// point in the scan, both drawn in the mirrored frame of Rhodonite.
function showBeam(origin, direction, range) {
    if (display.beamCount < MAX_BEAMS) {
        const at = display.beamCount++ * 6;
        const end = add(origin, scale(direction, range === null ? 0.3 : range));
        const positions = display.beams.positions;
        positions[at] = origin.x;
        positions[at + 1] = origin.y;
        positions[at + 2] = -origin.z;
        positions[at + 3] = end.x;
        positions[at + 4] = end.y;
        positions[at + 5] = -end.z;
    }
    const at = display.pointIndex * 108;
    display.pointIndex = (display.pointIndex + 1) % lidar.config.rays;
    const positions = display.points.positions;
    if (range === null) {
        positions.fill(0, at, at + 108);
    } else {
        const point = add(origin, scale(direction, range));
        const cube = display.cube;
        for (let k = 0; k < 108; k += 3) {
            positions[at + k] = point.x + cube[k];
            positions[at + k + 1] = point.y + cube[k + 1];
            positions[at + k + 2] = -point.z + cube[k + 2];
        }
    }
    display.pointsDirty = true;
}

// The map as a picture: on the floor of the scene, and in the panel with the
// robot and the route drawn over it. In the panel +X is to the right and +Z
// up, as the camera sees the hall at the start.
function drawMap() {
    grid.paint(display.image.data);
    const context = display.context;
    context.putImageData(display.image, 0, 0);
    display.texture.loadImageToMipLevel({
        mipLevel: 0, xOffset: 0, yOffset: 0, width: GRID.columns, height: GRID.rows,
        data: new Uint8Array(display.image.data.buffer), rowSizeByPixel: GRID.columns,
        type: Rn.ComponentType.UnsignedByte
    });

    const panel = display.panel;
    const pen = panel.getContext('2d');
    const factor = panel.width / GRID.columns;
    pen.setTransform(1, 0, 0, 1, 0, 0);
    pen.fillStyle = '#5b6878';
    pen.fillRect(0, 0, panel.width, panel.height);
    pen.imageSmoothingEnabled = false;
    // Row 0 of the grid is the smallest Z, which is the bottom of the panel.
    pen.setTransform(factor, 0, 0, -factor, 0, panel.height);
    pen.drawImage(context.canvas, 0, 0);
    const toCell = function (x, z) {
        return [(x - GRID.minX) / GRID.cell, (z - GRID.minZ) / GRID.cell];
    };
    pen.lineWidth = 1.2 / factor * 2;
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
    const dotAt = function (pose, radius, color) {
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
    dotAt(odometry, 5, '#10b981');
    if (poseIsCorrected()) {
        dotAt(estimate, 5, '#0891b2');
    }
    dotAt(physical, 3.5, '#ef4444');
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

function placeEntity(entity, position, rotation) {
    entity.position = Rn.Vector3.fromCopy3(position.x, position.y, position.z);
    if (rotation) {
        entity.rotation = Rn.Quaternion.fromCopy4(rotation.x, rotation.y, rotation.z, rotation.w);
    }
}

// The meshes and the physics shapes where Rapier has the bodies, and the
// LiDAR on the chassis.
function syncVisuals() {
    for (const record of robot.bodies.concat(hall.bodies.map(function (entry) { return entry.record; }), [robot.ground])) {
        for (const mesh of record.meshes) {
            setEntityPose(mesh, record.body);
        }
    }
    if (shapesVisible) {
        for (const overlay of overlays) {
            setEntityPose(overlay.entity, overlay.body);
        }
    }
    // The head looks where its last beam went (a turn about Y of task space).
    const frame = sensorFrame();
    const chassisPosition = taskPosition(robot.chassis.body);
    const mast = add(chassisPosition, rotateVector(vector(0, 0.15 + (SENSOR_UP - 0.15) / 2, 0), frame.rotation));
    placeEntity(robot.mast, mirrorPoint(mast), mirrorRotation(frame.rotation));
    const head = quaternionMultiply(frame.rotation,
        quaternionFromAxis(vector(0, 1, 0), (lidarEnabled ? lidar.beamAngle(lidar.fired) : 0) / DEG));
    placeEntity(robot.head, mirrorPoint(frame.origin), mirrorRotation(head));
    placeEntity(robot.lens, mirrorPoint(add(frame.origin, rotateVector(vector(0, 0, -0.085), head))),
        mirrorRotation(head));
}

function updateReadouts() {
    const physical = getPhysicalPose();
    const goal = currentGoal();
    placeEntity(display.goalMarker, vector(goal.x, 0.04, -goal.z));
    placeEntity(display.odometryMarker, vector(odometry.x, 0.012, -odometry.z));
    const estimate = getEstimatedPose();
    placeEntity(display.estimateMarker, vector(estimate.x, 0.014, -estimate.z));
    setVisible(display.estimateMarker, poseIsCorrected() && document.getElementById('odometry-display').checked);
    placeEntity(display.physicalMarker, vector(physical.x, 0.016, -physical.z));
    if (!paused) {
        display.odometryTrail.add(odometry.x, odometry.z);
        display.chassisTrail.add(physical.x, physical.z);
    }
    display.odometryTrail.flush();
    display.chassisTrail.flush();
    const positions = display.beams.positions;
    for (let i = display.beamCount; i < MAX_BEAMS; i++) {
        for (let k = 0; k < 6; k++) {
            positions[i * 6 + k] = positions[k % 3];
        }
    }
    display.beams.update();
    if (display.pointsDirty) {
        display.points.update();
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

function draw() {
    syncVisuals();
    updateReadouts();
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
    physicsTick();
    draw();
}

function setVisible(entity, visible) {
    entity.getSceneGraph().isVisible = visible;
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const overlay of overlays) {
        setVisible(overlay.entity, visible);
        if (visible) {
            setEntityPose(overlay.entity, overlay.body);
        }
    }
}

function setLidar(enabled) {
    lidarEnabled = enabled;
    if (!enabled) {
        scan = [];
        plan = null;
        display.points.positions.fill(0);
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
    app.renderPass.clearEntities();
    disposeEntities(app.engine, sceneEntities);
    eventQueue.free();
    world.free();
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
    createScene();
    syncControls();
    stage.resetCamera();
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
    for (const entity of display.entities) {
        setVisible(entity, true);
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
        setVisible(display.beams.entity, event.target.checked);
    });
    document.getElementById('points').addEventListener('change', function (event) {
        setVisible(display.points.entity, event.target.checked);
    });
    document.getElementById('floor-map').addEventListener('change', function (event) {
        setVisible(display.floorMap.entity, event.target.checked);
    });
    document.getElementById('map-paths').addEventListener('change', drawMap);
    document.getElementById('odometry-display').addEventListener('change', function (event) {
        setVisible(display.odometryMarker, event.target.checked);
        setVisible(display.physicalMarker, event.target.checked);
        setVisible(display.odometryTrail.entity, event.target.checked);
    });
    document.getElementById('trail').addEventListener('change', function (event) {
        setVisible(display.chassisTrail.entity, event.target.checked);
    });
    document.getElementById('pause').addEventListener('click', function () {
        setPaused(!paused);
    });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', resetSimulation);
    syncControls();
}

function counts() {
    return {
        bodies: world.bodies.len(),
        colliders: world.colliders.len(),
        joints: world.impulseJoints.len(),
        sceneEntities: sceneEntities.length,
        entities: app.engine.entityRepository.getEntitiesNumber()
    };
}

// The state and functions that tests/rhodonite-rapier/lidar_sensor.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    AXLE_OFFSET: AXLE_OFFSET,
    FINAL_TOLERANCE: FINAL_TOLERANCE,
    GRID: GRID,
    SCENARIOS: SCENARIOS,
    RHODONITE_VERSION: RHODONITE_VERSION,
    RAPIER_VERSION: RAPIER_VERSION,
    RAPIER: RAPIER,
    Rn: Rn,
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
    get actualWheelSpeeds() { return [actualWheelSpeedLeft, actualWheelSpeedRight]; },
    get world() { return world; },
    get hall() { return hall; },
    get robot() { return robot; },
    get overlays() { return overlays; },
    get display() { return display; },
    get app() { return app; },
    get renderer() { return app.renderer; },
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
    cratePose: cratePose,
    currentShapes: currentShapes,
    castBeam: castBeam,
    mapQuality: mapQuality,
    updateReadouts: updateReadouts,
    draw: draw,
    // One tick of the physics, as the render loop takes it.
    tick: physicsTick,
    stopLoop() { manualMode = true; },
    startLoop() { manualMode = false; lastFrameTime = 0; },
    // A render frame of `milliseconds`, without drawing.
    advanceFrame(milliseconds) {
        if (!paused) {
            loop.advance(milliseconds / 1000);
        }
    },
    visibleShapes() {
        return overlays.filter(function (overlay) { return overlay.entity.getSceneGraph().isVisible; }).length;
    },
    counts: counts
};

// The sun of the Babylon.js sample shines along (-0.5, -1, 0.6) of task space.
// A directional light of Rhodonite shines along its local -Z.
function aimSun() {
    const length = Math.hypot(0.5, 1, 0.6);
    const to = mirrorPoint(vector(-0.5 / length, -1 / length, 0.6 / length));
    const from = vector(0, 0, -1);
    const axis = vector(from.y * to.z - from.z * to.y, from.z * to.x - from.x * to.z, from.x * to.y - from.y * to.x);
    const angle = Math.acos(clamp(dot(from, to), -1, 1));
    const sine = Math.sin(angle / 2) / Math.hypot(axis.x, axis.y, axis.z);
    stage.light.rotation = Rn.Quaternion.fromCopy4(axis.x * sine, axis.y * sine, axis.z * sine, Math.cos(angle / 2));
    stage.light.getLight().intensity = SUN_INTENSITY;
}

async function init() {
    await loadRapier();
    app = await createApp(canvas, new URLSearchParams(location.search).get('renderer') || 'auto');
    // The camera of the Babylon.js sample: alpha, beta and radius of its
    // ArcRotateCamera, and its field of view of 0.8 rad.
    stage = createStage(app, canvas, {
        alpha: -Math.PI / 2 - 0.3, beta: 0.72, radius: 14.5, target: [0, 0, 0.4],
        fov: 0.8, nearest: 3, farthest: 30
    });
    aimSun();
    createMaterials();
    display = createDisplay();
    loop = new FixedStepLoop(TIME_STEP, physicsTick);
    wheelFriction = scenarioSettings().friction;
    world = new RAPIER.World(vector(0, GRAVITY, 0));
    eventQueue = new RAPIER.EventQueue(true);
    resetSimulation();
    setupControls();
    app.engine.startRenderLoop(function (time) {
        try {
            if (!lastFrameTime) {
                lastFrameTime = time;
            }
            const delta = Math.min((time - lastFrameTime) / 1000, 0.1);
            lastFrameTime = time;
            if (!manualMode && !paused) {
                loop.advance(delta);
            }
            draw();
            render(app);
        } catch (error) {
            reportError(error);
            app.engine.stopRenderLoop();
        }
    });
    document.getElementById('status').textContent =
        app.renderer + ' | Rhodonite ' + RHODONITE_VERSION + ' | Rapier ' + RAPIER_VERSION + ' | Physics: 120 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
