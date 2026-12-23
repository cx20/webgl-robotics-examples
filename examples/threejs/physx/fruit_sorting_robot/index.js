import { THREE, DEG, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage, ShapeViewer,
    material, syncObject, disposeObject, objectCount, leftHandedView, setMassProperties, setBodyVelocity, bodyVelocity,
    applyForce, bodyPose, pointFromLeftHanded } from '../physx-common.js?v=20261224a';

const TIME_STEP = 1 / 240;
const GRAVITY = 9.81;
// The delta robot has the bodies, joints and shoulder servo of the Delta Robot sample.
const JOINT_TORQUE = 180;
const UPPER_MASS = 0.45;
const ROD_MASS = 0.09;
const PLATFORM_MASS = 0.9;
// Shoulder servo: velocity command = target rate + gain * angle error.
const JOINT_GAIN = 3;
const JOINT_MAX_SPEED = 12;
// Solver iterations (position, velocity) of the robot, as in the Delta Robot
// sample: the rods close three loops through joints outside the articulation.
const SOLVER_ITERATIONS = [32, 8];
const HOME_ANGLES = [
    DeltaKinematics.geometry.homeAngle,
    DeltaKinematics.geometry.homeAngle,
    DeltaKinematics.geometry.homeAngle
];
// The belt runs along +X under the robot, which stands on the origin.
const BELT = { start: -1.9, length: 3.2, top: 1.02, width: 0.5, thickness: 0.06 };
const BELT_END = BELT.start + BELT.length;
const BELT_ACCELERATION = 0.3;
// Slowest belt speed on offer, as in the Babylon.js sample.
const BELT_SPEED_MIN = 0.12;
// Distance between the transverse marks on the belt.
const MARK_PITCH = 0.2;
const FEED_X = BELT.start + 0.12;
const CAMERA_X = -1.05;
// From the centre of the platform down to the lip of the suction cup.
const TOOL_LENGTH = 0.16;
const BIN = { width: 0.36, depth: 0.26, rim: 1.06, floor: 0.80, capacity: 6 };
// Cell layout for the sorting controller, in the left-handed frame of the
// Babylon.js sample. All platform positions lie well inside the workspace of
// the robot.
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
// `core` the sphere inside it, which touches the cup and the other fruit. Two
// shapes collide here when either of them accepts the other, so every mask names
// only the partners of its shape, and the links of the robot have no group.
const GROUP = { robot: 1, fruit: 2, cell: 4, core: 8 };
const CUP_FRICTION = 0.8;
const FRUIT_FRICTION = 0.6;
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
const canvas = document.getElementById('c');
let stage;
let world;
let group;
let viewer;
let materials;
// Fixed parts of the cell and the belt, the robot bodies, and the fruit.
let fixedBodies;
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
let running = false;
let lastFrame = null;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    running = false;
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

function rotate(vector, quaternion) {
    const result = new LeftHanded.Vector3();
    vector.rotateByQuaternionToRef(quaternion, result);
    return result;
}

// A box mesh without physics, for frames and markers (left-handed position).
function decoration(dimensions, position, look) {
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(dimensions[0], dimensions[1], dimensions[2]), look);
    mesh.position.copy(pointFromLeftHanded(position));
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    group.add(mesh);
    return mesh;
}

// A static box of the cell.
function fixture(name, dimensions, position, friction, look) {
    fixedBodies.push(world.addStatic(name, pointFromLeftHanded(position), new THREE.Quaternion(),
        [{ type: 'box', size: dimensions, friction: friction, group: GROUP.cell, mask: GROUP.fruit }]));
    return decoration(dimensions, position, look);
}

function addMesh(body, geometry, look) {
    const mesh = new THREE.Mesh(geometry, look);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    group.add(mesh);
    robot.meshes.push({ body: body, mesh: mesh });
    return mesh;
}

// A cylinder between two left-handed points, as position and rotation in the
// scene (its Y axis points from `start` to `end`).
function cylinderPose(start, end) {
    const a = pointFromLeftHanded(start);
    const b = pointFromLeftHanded(end);
    const direction = b.clone().sub(a);
    return { position: a.clone().add(b).multiplyScalar(0.5), length: direction.length(),
        rotation: new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), direction.normalize()) };
}

// The delta robot of the Delta Robot sample: the base, the upper arms and the
// rods form one articulation with torque-limited shoulder drives, and joints
// of PhysX outside it tie the rods to the free platform and keep the platform
// level. Robot links collide with nothing; the platform carries the lip of the
// suction cup.
function createDeltaRobot() {
    robot = { meshes: [], joints: [], rods: [] };
    const noCollision = { group: 0, mask: 0 };
    const articulation = new Articulation(world, SOLVER_ITERATIONS);
    const base = articulation.addLink('delta-base', null,
        pointFromLeftHanded(new LeftHanded.Vector3(0, DeltaKinematics.geometry.baseHeight + 0.10, 0)), new THREE.Quaternion(), 20,
        [Object.assign({ type: 'cylinder', radius: 0.81, height: 0.12, segments: 64, friction: 0.5 }, noCollision)]);
    addMesh(base, new THREE.CylinderGeometry(0.81, 0.81, 0.12, 64), materials.base);
    const pose = DeltaKinematics.forward(HOME_ANGLES);
    const links = [];
    for (let index = 0; index < 3; index++) {
        const shoulderPoint = DeltaKinematics.shoulder(index);
        const elbowPoint = pose.elbows[index];
        const upperPose = cylinderPose(shoulderPoint, elbowPoint);
        const upper = articulation.addLink('upper-arm-' + (index + 1), base, upperPose.position, upperPose.rotation, UPPER_MASS,
            [Object.assign({ type: 'cylinder', radius: 0.055, height: upperPose.length, segments: 24, friction: 0.5 }, noCollision)],
            [0.08, 0.18]);
        addMesh(upper, new THREE.CylinderGeometry(0.055, 0.055, upperPose.length, 24), materials.arm);
        // With the mirrored tangent as the axis, the joint position grows with
        // the shoulder angle of DeltaKinematics, which is HOME_ANGLES here.
        const record = articulation.revoluteFromBuild(upper, pointFromLeftHanded(shoulderPoint),
            pointFromLeftHanded(DeltaKinematics.tangent(index)), {
                min: DeltaKinematics.geometry.minAngle - HOME_ANGLES[index],
                max: DeltaKinematics.geometry.maxAngle - HOME_ANGLES[index],
                torque: JOINT_TORQUE
            });
        robot.joints.push({ index: index, record: record, child: leftHandedView(upper), command: HOME_ANGLES[index] });
        for (const side of [-1, 1]) {
            const offset = DeltaKinematics.tangent(index).scale(side * DeltaKinematics.geometry.rodOffset);
            const upperPoint = elbowPoint.add(offset);
            const platformPoint = pose.platformAttachments[index].add(offset);
            const rodPose = cylinderPose(upperPoint, platformPoint);
            const rod = articulation.addLink('lower-rod-' + (index + 1) + (side < 0 ? 'a' : 'b'), upper,
                rodPose.position, rodPose.rotation, ROD_MASS,
                [Object.assign({ type: 'cylinder', radius: 0.0225, height: rodPose.length, segments: 24, friction: 0.5 }, noCollision)],
                [0.08, 0.18]);
            articulation.spherical(rod, pointFromLeftHanded(upperPoint));
            addMesh(rod, new THREE.CylinderGeometry(0.0225, 0.0225, rodPose.length, 24), materials.arm);
            links.push({ rod: rod, platformPoint: platformPoint });
            robot.rods.push({ index: index, side: side, mesh: leftHandedView(rod),
                length: LeftHanded.Vector3.Distance(upperPoint, platformPoint) });
        }
    }
    articulation.finish();
    const platformBody = world.addDynamic('moving-platform', pointFromLeftHanded(pose.position), new THREE.Quaternion(),
        PLATFORM_MASS, [Object.assign({ type: 'cylinder', radius: 0.29, height: 0.08, segments: 48, friction: 0.5 }, noCollision)]
            .concat(lipShapes(-TOOL_LENGTH)), [0.08, 0.18]);
    platformBody.actor.setSolverIterationCounts(SOLVER_ITERATIONS[0], SOLVER_ITERATIONS[1]);
    const platformMesh = addMesh(platformBody, new THREE.CylinderGeometry(0.29, 0.29, 0.08, 48), materials.platform);
    for (const entry of links) {
        world.addD6Joint(entry.rod, platformBody, pointFromLeftHanded(entry.platformPoint), new THREE.Quaternion(),
            ['eTWIST', 'eSWING1', 'eSWING2']);
    }
    // The parallel rods keep the platform level; this guide removes the
    // remaining play of the simulated ball joints.
    world.addD6Joint(null, platformBody, pointFromLeftHanded(pose.position), new THREE.Quaternion(), ['eX', 'eY', 'eZ']);
    // Suction cup: a stem and a cup below the platform are drawn only, the lip
    // is the ring that touches the fruit.
    const lip = FruitGrip.LIP;
    const stem = new THREE.Mesh(new THREE.CylinderGeometry(0.015, 0.015, TOOL_LENGTH - 0.06, 16), materials.frame);
    stem.position.y = -0.04 - (TOOL_LENGTH - 0.06) / 2;
    platformMesh.add(stem);
    const cup = new THREE.Mesh(new THREE.CylinderGeometry(0.01, lip.radius, 0.02 - lip.tube, 24), materials.cup);
    cup.position.y = -TOOL_LENGTH + (0.02 + lip.tube) / 2;
    platformMesh.add(cup);
    const ringMesh = new THREE.Mesh(new THREE.TorusGeometry(lip.radius, lip.tube, 12, 32), materials.cup);
    ringMesh.rotation.x = Math.PI / 2;
    ringMesh.position.y = -TOOL_LENGTH + lip.tube;
    platformMesh.add(ringMesh);
    robot.articulation = articulation;
    robot.platformBody = platformBody;
    robot.platform = leftHandedView(platformBody);
    robot.bodies = articulation.links.concat([platformBody]);
}

// The balls that make up the lip of the suction cup, which a fruit seats in.
// `bottom` is the height of the lowest point of the lip in the body.
function lipShapes(bottom) {
    return FruitGrip.lipBalls.map(function (ball) {
        return { type: 'sphere', radius: FruitGrip.LIP.tube, offset: new THREE.Vector3(ball.x, ball.y + bottom, ball.z),
            friction: CUP_FRICTION, group: GROUP.robot, mask: GROUP.core };
    });
}

// The belt is one body that stays in place while its surface moves at the
// belt speed, as in the Conveyor Belt sample.
function createBelt() {
    const center = new THREE.Vector3(BELT.start + BELT.length / 2, BELT.top - BELT.thickness / 2, 0);
    const body = world.addMovingSurface('belt', center, new THREE.Quaternion(),
        [{ type: 'box', size: [BELT.length, BELT.thickness, BELT.width], friction: 0.6,
            group: GROUP.cell, mask: GROUP.fruit }]);
    fixedBodies.push(body);
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(BELT.length, BELT.thickness, BELT.width), materials.belt);
    mesh.position.copy(center);
    mesh.receiveShadow = true;
    group.add(mesh);
    const marks = document.createElement('canvas');
    marks.width = 128;
    marks.height = 32;
    const context = marks.getContext('2d');
    context.fillStyle = '#2f3947';
    context.fillRect(0, 0, 128, 32);
    context.fillStyle = '#56647b';
    context.fillRect(0, 0, 8, 32);
    const texture = new THREE.CanvasTexture(marks);
    texture.colorSpace = THREE.SRGBColorSpace;
    texture.wrapS = THREE.RepeatWrapping;
    texture.repeat.set(BELT.length / MARK_PITCH, 1);
    const look = new THREE.MeshPhongMaterial({ map: texture, specular: new THREE.Color(0.05, 0.05, 0.05), shininess: 32 });
    const surface = new THREE.Mesh(new THREE.PlaneGeometry(BELT.length, BELT.width), look);
    surface.rotation.x = -Math.PI / 2;
    surface.position.set(center.x, BELT.top + 0.001, 0);
    surface.receiveShadow = true;
    group.add(surface);
    return { body: body, texture: texture, speed: 0, travel: 0 };
}

function createCell() {
    const V = LeftHanded.Vector3;
    belt = createBelt();
    for (const side of [-1, 1]) {
        fixture('guide-' + (side < 0 ? 'near' : 'far'), [BELT.length, 0.10, 0.02],
            new V(BELT.start + BELT.length / 2, BELT.top + 0.01, side * (BELT.width / 2 + 0.012)),
            0.05, materials.frame);
    }
    // One bin per kind beside the belt, tinted in the color of its fruit.
    bins = Sorting.KINDS.map(function (kind) {
        const centre = LAYOUT.bins[kind.key];
        const look = materials.bins[kind.key];
        const height = BIN.rim - BIN.floor;
        fixture('bin-floor-' + kind.key, [BIN.width, 0.02, BIN.depth],
            new V(centre.x, BIN.floor - 0.01, centre.z), 0.6, look);
        for (const [dx, dz, width, depth] of [
            [-BIN.width / 2, 0, 0.012, BIN.depth], [BIN.width / 2, 0, 0.012, BIN.depth],
            [0, -BIN.depth / 2, BIN.width, 0.012], [0, BIN.depth / 2, BIN.width, 0.012]]) {
            fixture('bin-wall-' + kind.key, [width, height, depth],
                new V(centre.x + dx, BIN.floor + height / 2, centre.z + dz), 0.3, look);
        }
        decoration([0.06, BIN.floor - 0.02, 0.06], new V(centre.x, (BIN.floor - 0.02) / 2, centre.z), materials.frame);
        return { kind: kind.key, x: centre.x, z: centre.z, fruits: [] };
    });
    // Frames, the camera and the crate for unsorted fruit are drawn only.
    for (const x of [BELT.start + 0.15, BELT.start + BELT.length / 3, BELT.start + 2 * BELT.length / 3, BELT_END - 0.15]) {
        for (const side of [-1, 1]) {
            decoration([0.06, BELT.top - BELT.thickness, 0.06],
                new V(x, (BELT.top - BELT.thickness) / 2, side * (BELT.width / 2 - 0.02)), materials.frame);
        }
    }
    const baseHeight = DeltaKinematics.geometry.baseHeight + 0.04;
    for (const [x, z] of [[-0.9, -0.9], [-0.9, 0.9], [0.9, -0.9], [0.9, 0.9]]) {
        decoration([0.08, baseHeight, 0.08], new V(x, baseHeight / 2, z), materials.frame);
    }
    for (const z of [-0.9, 0.9]) {
        decoration([1.88, 0.08, 0.08], new V(0, baseHeight, z), materials.frame);
    }
    for (const x of [-0.9, 0.9]) {
        decoration([0.08, 0.08, 1.88], new V(x, baseHeight, 0), materials.frame);
    }
    for (const side of [-1, 1]) {
        decoration([0.04, 0.50, 0.04], new V(CAMERA_X, BELT.top + 0.25, side * (BELT.width / 2 + 0.06)), materials.camera);
    }
    decoration([0.04, 0.04, BELT.width + 0.16], new V(CAMERA_X, BELT.top + 0.50, 0), materials.camera);
    decoration([0.10, 0.08, 0.10], new V(CAMERA_X, BELT.top + 0.45, 0), materials.camera);
    const scan = new THREE.Line(new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(CAMERA_X, BELT.top + 0.004, -BELT.width / 2), new THREE.Vector3(CAMERA_X, BELT.top + 0.004, BELT.width / 2)]),
    new THREE.LineBasicMaterial({ color: new THREE.Color('#38bdf8') }));
    group.add(scan);
    // The pick window is marked on the near guide.
    decoration([LAYOUT.windowEnd - LAYOUT.windowStart, 0.012, 0.024],
        new V((LAYOUT.windowStart + LAYOUT.windowEnd) / 2, BELT.top + 0.066, -(BELT.width / 2 + 0.012)), materials.window);
    const crateX = BELT_END + 0.24;
    decoration([0.5, 0.03, 0.6], new V(crateX, 0.515, 0), materials.frame);
    for (const [dx, dz, width, depth] of [[-0.25, 0, 0.03, 0.6], [0.25, 0, 0.03, 0.6],
        [0, -0.3, 0.5, 0.03], [0, 0.3, 0.5, 0.03]]) {
        decoration([width, 0.3, depth], new V(crateX + dx, 0.65, dz), materials.frame);
    }
    decoration([0.08, 0.5, 0.08], new V(crateX, 0.25, 0), materials.frame);
    // A ring on the belt shows where the controller expects its target fruit.
    ring = new THREE.Mesh(new THREE.TorusGeometry(0.065, 0.004, 12, 32), materials.ring);
    ring.rotation.x = Math.PI / 2;
    ring.visible = false;
    group.add(ring);
}

function createWorld() {
    world = new PhysicsWorld(-GRAVITY, TIME_STEP);
    group = new THREE.Group();
    stage.scene.add(group);
    materials = {
        belt: material('#2f3947'),
        frame: material('#8695a8'),
        base: material('#8695a8'),
        platform: material('#48576b'),
        arm: material('#5f7896'),
        cup: material('#1f2733'),
        camera: material('#2f4a6b'),
        window: material('#1f7a4d'),
        ring: new THREE.MeshPhongMaterial({ color: 0xffffff, emissive: new THREE.Color(0.9, 0.9, 0.9) }),
        fruit: {},
        bins: {}
    };
    // The base plate of the robot is see-through, so it does not hide the cell.
    materials.base.transparent = true;
    materials.base.opacity = 0.25;
    materials.base.depthWrite = false;
    for (const kind of Sorting.KINDS) {
        materials.fruit[kind.key] = material(kind.color);
        // A bin wears a pale tint of the fruit that belongs in it.
        materials.bins[kind.key] = material(kind.color);
        materials.bins[kind.key].color.lerp(new THREE.Color(1, 1, 1), 0.55);
    }
    fixedBodies = [];
    fixedBodies.push(world.addStatic('floor', new THREE.Vector3(0, -0.05, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [14, 0.10, 12], friction: 0.8, group: GROUP.cell, mask: GROUP.fruit }]));
    createCell();
    createDeltaRobot();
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
    viewer = new ShapeViewer(stage.scene);
    // The belt starts loaded up to the pick window, so the robot has work at
    // once. The camera reports the fruit that lie behind it on the first step.
    const loaded = Math.floor((LAYOUT.windowStart - 0.1 - FEED_X) / pitch);
    for (let index = loaded; index >= 0; index--) {
        feedFruit(FEED_X + index * pitch);
    }
    world.before.push(control);
    world.after.push(measure);
}

// Shoulder angle (deg, as in DeltaKinematics): the build angle plus the
// position of the revolute joint.
function getJointAngle(joint) {
    return HOME_ANGLES[joint.index] + Articulation.angle(joint.record);
}

// Largest gap between a rod end and the joint it belongs to.
function constraintError() {
    let maximum = 0;
    const platformPosition = robot.platform.position;
    const platformRotation = robot.platform.rotationQuaternion;
    for (const rod of robot.rods) {
        const joint = robot.joints[rod.index];
        const offset = DeltaKinematics.tangent(rod.index).scale(
            rod.side * DeltaKinematics.geometry.rodOffset);
        const upperEnd = joint.child.position.add(
            rotate(LeftHanded.Axis.Y, joint.child.rotationQuaternion)
                .scale(DeltaKinematics.geometry.upperLength / 2)).add(offset);
        const platformEnd = platformPosition.add(
            rotate(DeltaKinematics.radial(rod.index), platformRotation)
                .scale(DeltaKinematics.geometry.platformRadius)).add(
            rotate(offset, platformRotation));
        const rodPosition = rod.mesh.position;
        const axis = rotate(LeftHanded.Axis.Y, rod.mesh.rotationQuaternion);
        maximum = Math.max(maximum,
            LeftHanded.Vector3.Distance(rodPosition.subtract(axis.scale(rod.length / 2)), upperEnd),
            LeftHanded.Vector3.Distance(rodPosition.add(axis.scale(rod.length / 2)), platformEnd));
    }
    return maximum;
}

// The two shapes of a fruit (see GROUP).
function fruitShapes(radius) {
    return [
        { type: 'hull', faces: FruitGrip.shape.faces, friction: FRUIT_FRICTION,
            points: FruitGrip.shape.points.map(function (point) {
                return point.map(function (value) { return value * radius; });
            }),
            group: GROUP.fruit, mask: GROUP.cell },
        { type: 'sphere', radius: radius, friction: FRUIT_FRICTION, group: GROUP.core,
            mask: GROUP.robot | GROUP.core }
    ];
}

// A body with the mass and the moment of inertia of a solid sphere.
function addFruitBody(name, position, diameter, mass, shapes) {
    const body = world.addDynamic(name, position, new THREE.Quaternion(), mass, shapes, [0.02, 0]);
    const inertia = FruitGrip.inertia(mass, diameter);
    setMassProperties(body, mass, new THREE.Vector3(inertia, inertia, inertia));
    return body;
}

// Places a new fruit on the belt, moving with it.
function feedFruit(x) {
    const spec = feed();
    const body = addFruitBody('fruit-' + nextFruitId,
        pointFromLeftHanded(new LeftHanded.Vector3(x, BELT.top + spec.diameter / 2 + 0.0005, spec.lateral)),
        spec.diameter, spec.mass, fruitShapes(spec.diameter / 2));
    setBodyVelocity(body, new THREE.Vector3(belt.speed, 0, 0));
    const object = new THREE.Mesh(new THREE.SphereGeometry(spec.diameter / 2, 24, 16), materials.fruit[spec.kind]);
    object.castShadow = true;
    object.receiveShadow = true;
    syncObject(body.actor, object);
    group.add(object);
    if (shapesVisible) {
        viewer.show(body);
    }
    fruits.push({ id: nextFruitId++, kind: spec.kind, diameter: spec.diameter, mass: spec.mass,
        accept: Sorting.classify(spec.kind, spec.diameter).accept,
        body: body, object: object, mesh: leftHandedView(body), seen: false, gripped: false, bin: null });
    stats.fed++;
}

function removeFruit(fruit) {
    if (suction.fruit === fruit) {
        suction.release();
    }
    viewer.hide(fruit.body);
    world.removeBody(fruit.body);
    group.remove(fruit.object);
    fruit.object.geometry.dispose();
    fruits.splice(fruits.indexOf(fruit), 1);
}

// Lip of the suction cup, below the centre of the platform.
function cupLip() {
    return robot.platform.position.subtract(new LeftHanded.Vector3(0, TOOL_LENGTH, 0));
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
        const pull = new THREE.Vector3(0, suction.force, 0);
        const centre = pointFromLeftHanded(suction.fruit.mesh.position);
        applyForce(suction.fruit.body, pull, centre);
        applyForce(robot.platformBody, pull.negate(), centre);
    }
    return event === 'broken';
}

function setBeltSpeed(value) {
    beltSpeedTarget = clamp(Number(value), BELT_SPEED_MIN, 0.5);
}

function setPitch(value) {
    pitch = clamp(Number(value), 0.25, 0.8);
}

function setVacuum(value) {
    vacuum = clamp(Number(value), 2, 40);
}

function setRobotSpeed(value) {
    controller.peakSpeed = clamp(Number(value), 0.5, 2);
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
function control(dt) {
    if (autoDemo) {
        updateDemo();
    }
    belt.speed += clamp(beltSpeedTarget - belt.speed, -BELT_ACCELERATION * dt, BELT_ACCELERATION * dt);
    belt.travel += belt.speed * dt;
    belt.body.velocity.set(belt.speed, 0, 0);
    sinceFeed += belt.speed * dt;
    if (sinceFeed >= pitch) {
        sinceFeed -= pitch;
        feedFruit(FEED_X);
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
    const result = DeltaKinematics.inverse(new LeftHanded.Vector3(command.x, command.y, command.z), previousAngles);
    commandReachable = result.reachable && result.positionError < 0.025;
    if (commandReachable) {
        previousAngles = result.angles.slice();
    }
    robot.joints.forEach(function (joint, index) {
        const target = previousAngles[index];
        const feedForward = (target - joint.command) * DEG / dt;
        joint.command = target;
        const error = (target - getJointAngle(joint)) * DEG;
        Articulation.setVelocity(joint.record, clamp(feedForward + JOINT_GAIN * error, -JOINT_MAX_SPEED, JOINT_MAX_SPEED));
    });
}

// Runs after every physics step: camera, bins and the fruit that leave the cell.
function measure() {
    physicsTicks++;
    for (const fruit of fruits.slice()) {
        if (suction.seated && suction.fruit === fruit || fruit.bin) {
            continue;
        }
        const position = fruit.mesh.position;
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
    belt.texture.offset.x = -(belt.travel / MARK_PITCH) % 1;
    const target = controller.target;
    ring.visible = Boolean(target) && !suction.seated && document.getElementById('ring').checked;
    if (target) {
        ring.position.copy(pointFromLeftHanded(new LeftHanded.Vector3(controller.predict(target, belt.travel),
            BELT.top + 0.006, target.lateral)));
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
    const bodies = fixedBodies.concat(robot.bodies, fruits.map(function (fruit) { return fruit.body; }));
    for (const body of bodies) {
        if (visible) {
            viewer.show(body);
        } else {
            viewer.hide(body);
        }
    }
}

function draw() {
    for (const entry of robot.meshes) {
        syncObject(entry.body.actor, entry.mesh);
    }
    for (const fruit of fruits) {
        syncObject(fruit.body.actor, fruit.object);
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
    viewer.dispose();
    stage.scene.remove(group);
    disposeObject(group);
    world.release();
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    scenario = DEFAULTS.scenario;
    pitch = DEFAULTS.pitch;
    createWorld();
    syncControls();
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    document.getElementById('ring').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    setDemo(true);
    setPhysicsShapes(true);
    draw();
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
        world.setGravity(event.target.checked ? -GRAVITY : 0);
    });
    document.getElementById('demo').addEventListener('change', function (event) { setDemo(event.target.checked); });
    document.getElementById('shapes').addEventListener('change', function (event) { setPhysicsShapes(event.target.checked); });
    document.getElementById('pause').addEventListener('click', function () { setPaused(!paused); });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', resetSimulation);
    syncControls();
}

// The state and functions that tests/threejs-physx/fruit_sorting_robot.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    GRAVITY: GRAVITY,
    LAYOUT: LAYOUT,
    BELT_END: BELT_END,
    BELT_SPEED_MIN: BELT_SPEED_MIN,
    BELT: BELT,
    BELT_ACCELERATION: BELT_ACCELERATION,
    GROUP: GROUP,
    DEFAULTS: DEFAULTS,
    DEMO_STAGES: DEMO_STAGES,
    get world() { return world; },
    get robot() { return robot; },
    get controller() { return controller; },
    get fruits() { return fruits; },
    get stats() { return stats; },
    get belt() { return belt; },
    get suction() { return suction; },
    get commandReachable() { return commandReachable; },
    get demoStage() { return demoStage; },
    get physicsTicks() { return physicsTicks; },
    get paused() { return paused; },
    get autoDemo() { return autoDemo; },
    get scenario() { return scenario; },
    get beltSpeedTarget() { return beltSpeedTarget; },
    get pitch() { return pitch; },
    get vacuum() { return vacuum; },
    bodyVelocity: bodyVelocity,
    bodyPose: bodyPose,
    setBodyVelocity: setBodyVelocity,
    setMassProperties: setMassProperties,
    applyForce: applyForce,
    lipShapes: lipShapes,
    fruitShapes: fruitShapes,
    addFruitBody: addFruitBody,
    removeFruit: removeFruit,
    constraintError: constraintError,
    setDemo: setDemo,
    setPhysicsShapes: setPhysicsShapes,
    resetSimulation: resetSimulation,
    updateReadouts: updateReadouts,
    startLoop: startLoop,
    stopLoop: stopLoop,
    advanceFrame: function (milliseconds) { world.advance(milliseconds); },
    draw: draw,
    get stage() { return stage; },
    counts: function () {
        return { shapes: shapeCount(), bodies: world.bodies.length, objects: objectCount(stage.scene),
            wireframes: viewer.entries.size };
    }
};

async function init() {
    // The camera looks from the near side and from above, so the fruit travel
    // to the right and the bins on both sides of the belt are in view.
    stage = createStage(canvas, { alpha: -Math.PI / 2 - 0.2, beta: 1.02, radius: 6.0, minDistance: 2.5, maxDistance: 14,
        horizontalFov: 0.8, target: new THREE.Vector3(-0.1, 1.2, 0) });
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
