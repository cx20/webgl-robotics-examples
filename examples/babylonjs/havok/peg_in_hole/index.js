// The controller and Havok step 960 times a second, as in the Impedance
// Control sample: a torque controller has to be faster than the spring that
// it makes.
const TIME_STEP = 1 / 960;
const DEG = Math.PI / 180;
const JOINT_SPECS = ArmModel.joints;
const TORQUE_LIMITS = JOINT_SPECS.map(function (spec) { return spec.torque; });
const P = InsertionPrograms;
// Position control, as in the other samples: velocity command = command
// rate + gain * angle error, executed by the velocity motor of Havok.
const JOINT_GAIN = 6;
const JOINT_MAX_SPEED = 2.5;
// The arm shakes when the tip is faster than this (m/s), when a joint turns
// faster than this (rad/s), or when the torques of a program have been at
// their limits for longer than this (s).
const SHAKING = { tool: 3, joint: 20, saturated: 0.2 };
// The reading of the block is smoothed with this time constant (s).
const SCALE_FILTER = 0.05;
// The joint rates are smoothed with this time constant (s).
const RATE_FILTER = 0.004;
const OBSTACLE_GROUP = 64;
// The gravity of the Havok world is this many times weaker than gravity, and
// every body takes it this many times over (see createScene).
const GRAVITY_SCALE = 1e6;
// The lines of the collision shapes are drawn at this share of their colour.
const SHAPE_ALPHA = 0.3;
// The bar beside the block that shows what the block weighs: it is `scale` m
// high for every newton. Above `high` newtons it is red.
const GAUGE = { x: -1.54, z: -0.10, width: 0.07, scale: 0.0025, least: 0.004, high: 100 };
// An insert has reached its depth when the tip is within this of it (m), the
// target goes this far past it, and the spring has to push harder than the
// most of a step for this long before the arm gives up (s).
const INSERT = { reached: 0.0005, lead: 0.004, patience: 0.2, stuck: 1.5 };
// Where the camera starts: close to the peg and the hole.
const VIEW = { alpha: -1.7, beta: 1.25, radius: 1.2, target: [-1.2, 0.62, 0] };
// The block is drawn with this share of its ring, so that the hole is seen
// from the side. The lathe leaves out the last quarter of a turn, which is
// turned to where the camera starts, as nearly as the corners of the hole
// allow: the lathe starts at one of them.
const CUT = { arc: 0.75, turn: (Math.round((1.75 * Math.PI - VIEW.alpha) * P.hole.wedges / (2 * Math.PI) - 0.5) + 0.5) * 2 * Math.PI / P.hole.wedges };
const DEMO_START_SECONDS = 0.5;
const DEMO_PAUSE_SECONDS = 2.5;
const DEFAULTS = { stiffness: P.stiffness, ratio: 1, wrist: 'stiff' };
// The errors of the stages: how far the arm is off the hole (m), and how far
// the peg leans (deg).
const OFF = [0.006, 0];
const FAR = [0.016, 0.012];
const LEAN = 2;
const TRIES = { seed: 1, count: 3 };
const SCENARIOS = [
    { key: 'straight', name: 'Straight in', program: P.straight,
        say: 'The peg is right over the hole and goes straight in.',
        label: 'Stage 1: straight in. The peg has 0.5 mm of room on every side. The arm is right over the hole, and the peg goes 100 mm in without touching.' },
    { key: 'off', name: '6 mm off', program: function () { return P.off(OFF); },
        say: 'The arm is 6 mm off. Its virtual spring gives way, and the chamfer leads the peg in.',
        label: 'Stage 2: 6 mm off. The arm aims 6 mm beside the hole. The tip meets the chamfer, the virtual spring of 1000 N/m gives way sideways, and the peg goes in.' },
    { key: 'position', name: 'Position control', program: function () { return P.position(OFF); },
        say: 'The same 6 mm with the joints driven in position: the arm does not give way, and forces the peg in.',
        label: 'Stage 3: position control. The same 6 mm with the joints driven in position. The arm does not give way: it forces the peg in, with about 100 N on the chamfer instead of 11 N.' },
    { key: 'search', name: 'Search', program: function () { return P.search(FAR); },
        say: 'The arm is 20 mm off, too far for the chamfer. It feels for the block, goes around on a spiral and finds the hole.',
        label: 'Stage 4: search. The arm is 20 mm off. It comes down until the spring pushes with 10 N, goes around on a spiral, and lets the tip go sideways when it drops.' },
    { key: 'leaning', name: 'Leaning peg', program: function () { return P.leaning(LEAN); },
        say: 'The peg leans by 2 degrees. A stiff wrist jams it, a soft wrist lets the hole straighten it.',
        label: 'Stage 5: leaning peg. The peg leans by 2 degrees. With a stiff wrist it jams halfway down. With a soft wrist the hole straightens it, and it goes in.' },
    { key: 'tries', name: 'Three tries', program: function () { return P.tries(TRIES.seed, TRIES.count); },
        say: 'Three tries with errors by chance: up to 6 mm off, leaning by up to 1 degree.',
        label: 'Stage 6: three tries. The arm is off by up to 6 mm and the peg leans by up to 1 degree, by chance. A soft wrist and a virtual spring take the peg in.' }
];

let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let physicsViewer;
let arm;
let block;
let ground;
let task;
let scenario = 'straight';
let autoDemo = true;
let paused = false;
// The collision shapes are not drawn at first: the block alone has 33 of them.
let shapesVisible = false;
let physicsTicks = 0;
let demoWait = 0;
let resetPending = false;
// Programs of the Auto Demo that ended well and badly, since the last Reset.
let runs = { done: 0, failed: 0 };
let mode;
let gains;
let ratio;
let wrist;
let target;
let upright;
let lean;
let move;
let skill;
let sensed;
let manual;
let command;
let control1;
let stats;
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
                document.getElementById('status').textContent = 'WebGPU | Havok | Physics: 960 Hz';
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
        ' | Havok | Physics: 960 Hz' + (fallback ? ' | ' + fallback + '; using WebGL.' : '');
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

function toVector(point) {
    return new BABYLON.Vector3(point[0], point[1], point[2]);
}

// A rotation of the arm model, nine numbers row by row, as a quaternion. A
// matrix of Babylon.js has the images of the axes in its rows.
function toQuaternion(r) {
    return BABYLON.Quaternion.FromRotationMatrix(BABYLON.Matrix.FromValues(
        r[0], r[3], r[6], 0, r[1], r[4], r[7], 0, r[2], r[5], r[8], 0, 0, 0, 0, 1));
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

// A convex hull of points: [x, y, z, x, y, z, ...].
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

// The boxes and cylinders of this sample are convex hulls, as in the Pick
// and Place sample; a cylinder is a prism of 16 sides. The body keeps the
// mass properties of the box or the cylinder.
function hullAggregate(mesh, round, options, currentScene) {
    const size = mesh.getBoundingInfo().boundingBox.extendSize.scale(2);
    const source = round
        ? BABYLON.MeshBuilder.CreateCylinder('hull-source', { diameter: size.x, height: size.y, tessellation: 16 }, currentScene)
        : mesh;
    const aggregate = new BABYLON.PhysicsAggregate(mesh, BABYLON.PhysicsShapeType.CONVEX_HULL,
        { mass: options.mass, friction: options.friction, restitution: 0, mesh: source }, currentScene);
    if (round) {
        source.dispose();
    }
    if (options.mass > 0) {
        aggregate.body.setGravityFactor(GRAVITY_SCALE);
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

// The arm at the joint angles `angles`: a Havok body for every body of the
// arm model. The bodies have no damping of their own: what slows the arm is
// what the controller asks for.
function createArm(currentScene, shadow, angles) {
    const plugin = currentScene.getPhysicsEngine().getPhysicsPlugin();
    const boxes = ArmModel.boxes(angles);
    const frames = ArmModel.forward(angles).frames;
    const constraints = [];
    const bodies = ArmModel.bodies.map(function (body, index) {
        const size = body.size;
        const mesh = body.round
            ? BABYLON.MeshBuilder.CreateCylinder(body.name, { diameter: size[0], height: size[1], tessellation: 48 }, currentScene)
            : BABYLON.MeshBuilder.CreateBox(body.name, { width: size[0], height: size[1], depth: size[2] }, currentScene);
        mesh.position.copyFrom(toVector(boxes[index].center));
        mesh.rotationQuaternion = toQuaternion(boxes[index].rotation);
        mesh.material = material(body.name + '-material', body.color, currentScene);
        shadow.addShadowCaster(mesh);
        // The peg has the friction of the hole.
        const aggregate = hullAggregate(mesh, body.round,
            { mass: body.mass, friction: body.name === 'peg' ? P.hole.friction : 0.5 }, currentScene);
        if (body.mass > 0) {
            aggregate.body.setLinearDamping(0);
            aggregate.body.setAngularDamping(0);
            plugin.setActivationControl(aggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
        }
        aggregate.shape.filterMembershipMask = 1 << body.group;
        aggregate.shape.filterCollideMask = OBSTACLE_GROUP | ArmModel.touches[body.group].reduce(function (mask, group) {
            return mask | 1 << group;
        }, 0);
        return { name: body.name, group: body.group, mesh: mesh, aggregate: aggregate };
    });
    const byName = function (name) {
        return bodies.find(function (body) { return body.name === name; }).mesh;
    };
    const chain = ['base', 'rotating-base', 'upper-arm', 'forearm', 'wrist-yaw-link', 'wrist-pitch-link',
        'wrist-roll-link'].map(byName);
    const joints = JOINT_SPECS.map(function (spec, index) {
        const parent = chain[index];
        const child = chain[index + 1];
        const pivot = toVector(frames[index].position);
        const A = BABYLON.PhysicsConstraintAxis;
        const axis = spec.axis === 'y' ? BABYLON.Axis.Y.clone() : BABYLON.Axis.Z.clone();
        const perpendicular = spec.axis === 'y' ? BABYLON.Axis.X : BABYLON.Axis.Y;
        const constraint = new BABYLON.Physics6DoFConstraint({
            pivotA: localPoint(parent, pivot),
            pivotB: localPoint(child, pivot),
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
        constraint.setAxisMotorMaxForce(A.ANGULAR_X, 0);
        constraint.setAxisMotorTarget(A.ANGULAR_X, 0);
        constraints.push(constraint);
        return { spec, constraint, parent, child, axis, motorAxis: A.ANGULAR_X, torque: 0 };
    });
    const lock = function (parentName, childName) {
        const parent = byName(parentName);
        const child = byName(childName);
        const fixed = new BABYLON.LockConstraint(localPoint(parent, child.position),
            localPoint(child, child.position), BABYLON.Axis.X, BABYLON.Axis.X, currentScene);
        parent.physicsBody.addConstraint(child.physicsBody, fixed);
        fixed.isCollisionsEnabled = false;
        constraints.push(fixed);
    };
    lock('wrist-roll-link', 'tool-flange');
    lock('tool-flange', 'chuck');
    lock('chuck', 'peg');
    return { bodies: bodies, joints: joints, constraints: constraints, peg: byName('peg') };
}

// A part of the block as it is drawn: a profile [radius, height] turned
// about the axis of the hole, with the share CUT.arc of the turn.
function latheMesh(name, profile, currentScene) {
    const H = P.hole;
    const outward = 1 / Math.cos(Math.PI / H.wedges);
    const shape = profile.concat([profile[0]]).map(function (point) {
        return new BABYLON.Vector3(point[0] * outward, point[1], 0);
    });
    return BABYLON.MeshBuilder.CreateLathe(name, { shape: shape, tessellation: Math.round(H.wedges * CUT.arc), arc: CUT.arc,
        closed: false, sideOrientation: BABYLON.Mesh.DOUBLESIDE }, currentScene);
}

// The two faces where the block is cut open: its section from the axis of
// the hole outward, at both ends of the lathe.
function sectionMesh(name, currentScene) {
    const H = P.hole;
    const height = H.depth + H.floor;
    const outward = 1 / Math.cos(Math.PI / H.wedges);
    const section = [[0, -H.depth], [H.outer, -H.depth], [H.outer, -height], [0, -height],
        [H.apothem, -H.depth], [H.apothem, -H.chamfer], [H.apothem + H.chamfer, 0], [H.outer, 0], [H.outer, -H.depth]];
    const triangles = [0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7, 4, 7, 8];
    const positions = [];
    const indices = [];
    [0, 2 * Math.PI * CUT.arc].forEach(function (angle, face) {
        for (const point of section) {
            positions.push(point[0] * outward * Math.cos(angle), point[1], point[0] * outward * Math.sin(angle));
        }
        for (const index of triangles) {
            indices.push(index + face * section.length);
        }
    });
    const normals = [];
    BABYLON.VertexData.ComputeNormals(positions, indices, normals);
    const data = new BABYLON.VertexData();
    data.positions = positions;
    data.indices = indices;
    data.normals = normals;
    const mesh = new BABYLON.Mesh(name, currentScene);
    data.applyToMesh(mesh);
    return mesh;
}

// The block with the hole. It is a body that slides up and down on a joint,
// and it weighs what presses on it: a spring carries it, a force of
// stiffness * how far it is pressed down, plus its weight, less a damping,
// which control() puts on the body in every step. What presses on the block
// is the force of that spring.
//
// Its collision shape is a ring of wedges around the hole, each a convex
// hull, and a floor under them. The faces of the hole are P.hole.apothem from
// its axis. The block is drawn with a quarter of the ring cut away.
function createBlock(currentScene, shadow) {
    const A = BABYLON.PhysicsConstraintAxis;
    const H = P.hole;
    const height = H.depth + H.floor;
    const top = new BABYLON.Vector3(H.center[0], H.top, H.center[1]);
    const standHeight = H.top - height - P.scale.gap;
    const stand = BABYLON.MeshBuilder.CreateBox('block-stand', { width: 0.36, height: standHeight, depth: 0.36 }, currentScene);
    stand.position.set(top.x, standHeight / 2, top.z);
    stand.rotationQuaternion = BABYLON.Quaternion.Identity();
    stand.material = material('block-stand-material', '#5f6b7a', currentScene);
    shadow.addShadowCaster(stand);
    const standAggregate = hullAggregate(stand, false, { mass: 0, friction: 0.5 }, currentScene);
    standAggregate.shape.filterMembershipMask = OBSTACLE_GROUP;
    standAggregate.shape.filterCollideMask = 0x3f;

    const ring = latheMesh('block-ring', [[H.apothem, -H.depth], [H.apothem, -H.chamfer], [H.apothem + H.chamfer, 0], [H.outer, 0], [H.outer, -H.depth]], currentScene);
    const floor = latheMesh('block-floor', [[0, -H.depth], [H.outer, -H.depth], [H.outer, -height], [0, -height]], currentScene);
    const mesh = BABYLON.Mesh.MergeMeshes([ring, floor], true);
    mesh.name = 'block';
    mesh.bakeTransformIntoVertices(BABYLON.Matrix.RotationY(CUT.turn));
    // The faces of the block are flat: without this the lathe shades it as
    // one round surface.
    mesh.convertToFlatShadedMesh();
    mesh.position.copyFrom(top);
    mesh.rotationQuaternion = BABYLON.Quaternion.Identity();
    mesh.material = material('block-material', '#2f8f5b', currentScene);
    mesh.material.backFaceCulling = false;
    shadow.addShadowCaster(mesh);
    // Where the block is cut open it is drawn in a lighter colour.
    const section = sectionMesh('block-section', currentScene);
    section.bakeTransformIntoVertices(BABYLON.Matrix.RotationY(CUT.turn));
    section.material = material('block-section-material', '#a7dcc0', currentScene);
    section.material.backFaceCulling = false;
    section.material.twoSidedLighting = true;
    section.isPickable = false;
    section.parent = mesh;

    const body = new BABYLON.PhysicsBody(mesh, BABYLON.PhysicsMotionType.DYNAMIC, false, currentScene);
    const container = new BABYLON.PhysicsShapeContainer(currentScene);
    const shapes = [container];
    const add = function (corners) {
        const shape = hullShape(corners, currentScene);
        shape.material = { friction: H.friction, staticFriction: H.friction, restitution: 0 };
        shape.filterMembershipMask = OBSTACLE_GROUP;
        shape.filterCollideMask = 0x3f;
        container.addChild(shape);
        shapes.push(shape);
    };
    const half = Math.PI / H.wedges;
    const profile = [[H.apothem, -H.depth], [H.apothem, -H.chamfer], [H.apothem + H.chamfer, 0], [H.outer, 0], [H.outer, -H.depth]];
    const under = [];
    for (let k = 0; k < H.wedges; k++) {
        const turn = BABYLON.Quaternion.RotationAxis(BABYLON.Axis.Y, 2 * half * k);
        const corners = [];
        for (const point of profile) {
            for (const side of [-1, 1]) {
                const corner = rotate(new BABYLON.Vector3(point[0], point[1], side * point[0] * Math.tan(half)), turn);
                corners.push(corner.x, corner.y, corner.z);
            }
        }
        add(corners);
        const edge = rotate(new BABYLON.Vector3(H.outer, 0, H.outer * Math.tan(half)), turn);
        under.push(edge.x, -H.depth, edge.z, edge.x, -height, edge.z);
    }
    add(under);
    container.filterMembershipMask = OBSTACLE_GROUP;
    container.filterCollideMask = 0x3f;
    body.shape = container;
    const square = H.outer * H.outer;
    body.setMassProperties({
        mass: P.scale.mass,
        centerOfMass: new BABYLON.Vector3(0, -height / 2, 0),
        inertia: new BABYLON.Vector3((3 * square + height * height) / 12, square / 2, (3 * square + height * height) / 12),
        inertiaOrientation: BABYLON.Quaternion.Identity()
    });
    body.setGravityFactor(GRAVITY_SCALE);
    body.setLinearDamping(0);
    body.setAngularDamping(0);
    currentScene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
    const slide = new BABYLON.Physics6DoFConstraint({
        pivotA: localPoint(stand, top), pivotB: BABYLON.Vector3.Zero(),
        axisA: BABYLON.Axis.X, axisB: BABYLON.Axis.X, perpAxisA: BABYLON.Axis.Y, perpAxisB: BABYLON.Axis.Y, collision: false
    }, [
        { axis: A.LINEAR_X, minLimit: 0, maxLimit: 0 },
        { axis: A.LINEAR_Y, minLimit: -P.scale.travel, maxLimit: P.scale.travel },
        { axis: A.LINEAR_Z, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_X, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
    ], currentScene);
    stand.physicsBody.addConstraint(body, slide);
    return { mesh: mesh, body: body, shapes: shapes, stand: standAggregate, slide: slide, force: 0, raw: 0 };
}

function freshStats() {
    return { marks: {}, peak: 0, most: 0, torqueShare: 0, saturated: 0, fastest: 0, fastestDown: 0, outcome: '', surface: null, found: null };
}

function createScene() {
    const currentScene = new BABYLON.Scene(engine);
    currentScene.clearColor = new BABYLON.Color4(0.97, 0.98, 0.99, 1);
    // Havok slows every body that hangs in a joint and moves slower than
    // about 0.1 m/s, in proportion to the gravity of its world; see the
    // Impedance Control sample. So the world of this sample has a millionth
    // of gravity, and every body takes it a million times over: the bodies
    // weigh what they did, and what Havok takes from their speed is a
    // millionth.
    currentScene.enablePhysics(new BABYLON.Vector3(0, -ArmDynamics.G / GRAVITY_SCALE, 0), new BABYLON.HavokPlugin(false, havok));
    currentScene.getPhysicsEngine().setTimeStep(TIME_STEP);
    currentScene.getPhysicsEngine().setSubTimeStep(TIME_STEP * 1000);
    const camera = new BABYLON.ArcRotateCamera('camera', VIEW.alpha, VIEW.beta,
        VIEW.radius, toVector(VIEW.target), currentScene);
    camera.attachControl(canvas, true);
    camera.lowerRadiusLimit = 0.8;
    camera.upperRadiusLimit = 16;
    camera.upperBetaLimit = Math.PI / 2.02;
    camera.wheelDeltaPercentage = 0.01;
    camera.minZ = 0.05;
    const hemi = new BABYLON.HemisphericLight('hemi', new BABYLON.Vector3(0, 1, 0), currentScene);
    hemi.intensity = 0.7;
    hemi.groundColor = new BABYLON.Color3(0.4, 0.4, 0.4);
    const sun = new BABYLON.DirectionalLight('sun', new BABYLON.Vector3(-0.3, -1, 0.5), currentScene);
    sun.position.set(2, 7, -4);
    sun.intensity = 0.7;
    const shadow = new BABYLON.ShadowGenerator(2048, sun);
    shadow.useBlurExponentialShadowMap = true;
    shadow.blurKernel = 16;
    const floor = BABYLON.MeshBuilder.CreateBox('floor', { width: 10, height: 0.10, depth: 10 }, currentScene);
    floor.position.y = -0.05;
    floor.rotationQuaternion = BABYLON.Quaternion.Identity();
    // Only the floor takes shadows: a body that took them was shaded by itself.
    floor.material = material('floor-material', '#636b76', currentScene);
    floor.receiveShadows = true;
    ground = new BABYLON.PhysicsAggregate(floor, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: 0.8, restitution: 0 }, currentScene);
    ground.shape.filterMembershipMask = OBSTACLE_GROUP;
    ground.shape.filterCollideMask = 0x3f;
    const lines = [];
    for (let i = -5; i <= 5; i++) {
        lines.push([new BABYLON.Vector3(i, 0.002, -5), new BABYLON.Vector3(i, 0.002, 5)]);
        lines.push([new BABYLON.Vector3(-5, 0.002, i), new BABYLON.Vector3(5, 0.002, i)]);
    }
    const grid = BABYLON.MeshBuilder.CreateLineSystem('grid-1m', { lines: lines }, currentScene);
    grid.color = BABYLON.Color3.FromHexString('#a3b1c2');
    grid.isPickable = false;

    const homeAngles = ArmModel.down(P.home[0], P.home[1], P.home[2]);
    mode = 'impedance';
    ratio = DEFAULTS.ratio;
    wrist = DEFAULTS.wrist;
    gains = { stiffness: DEFAULTS.stiffness, damping: dampingFor(DEFAULTS.stiffness, DEFAULTS.ratio), turn: P.turn[wrist] };
    upright = ArmModel.forward(homeAngles).rotation;
    target = { position: P.home.slice(), rotation: upright, velocity: [0, 0, 0] };
    lean = { now: 0, from: 0, to: 0, seconds: 0, elapsed: 0 };
    move = null;
    skill = null;
    sensed = { position: P.home.slice(), push: 0 };
    manual = manual || { offset: [0, 0], lean: 0 };
    command = null;
    control1 = null;
    stats = freshStats();
    arm = createArm(currentScene, shadow, homeAngles);
    block = createBlock(currentScene, shadow);

    display = createDisplay(currentScene);

    task = new InsertionTask({ begin: beginStep, guard: guardStep, late: lateStep, finish: finishStep, trouble: stepTrouble,
        mark: markStep, ended: programEnded }, ['touch', 'search', 'settle', 'insert']);
    physicsViewer = new BABYLON.Debug.PhysicsViewer(currentScene);
    currentScene.onBeforePhysicsObservable.add(function () { control(TIME_STEP); });
    currentScene.onAfterRenderObservable.add(updateReadouts);
    return currentScene;
}

function getJointAngle(joint) {
    const relative = joint.parent.rotationQuaternion.conjugate().multiply(joint.child.rotationQuaternion);
    const projection = relative.x * joint.axis.x + relative.y * joint.axis.y + relative.z * joint.axis.z;
    const angle = 2 * Math.atan2(projection, relative.w);
    return Math.atan2(Math.sin(angle), Math.cos(angle)) / DEG;
}

function measuredAngles() {
    return arm.joints.map(getJointAngle);
}

// The axis of a joint in the scene.
function jointAxis(joint) {
    return rotate(joint.axis, joint.parent.rotationQuaternion);
}

// What the controller reads of the joints, as encoders give it: the angles,
// and the rates (rad/s) as the change of the angles from step to step, behind
// a low-pass filter. The Impedance Control sample says why the velocities
// that Havok has for the bodies are not used.
function readJoints(dt) {
    const now = measuredAngles();
    const last = arm.angles || now;
    const share = Math.min(1, dt / RATE_FILTER);
    arm.rates = now.map(function (angle, i) {
        const turned = Math.atan2(Math.sin((angle - last[i]) * DEG), Math.cos((angle - last[i]) * DEG));
        const before = arm.rates ? arm.rates[i] : 0;
        return before + (turned / dt - before) * share;
    });
    arm.angles = now;
    return { angles: now, rates: arm.rates };
}

// The tip of the peg that Havok has.
function physicalTip() {
    return arm.peg.position.add(rotate(new BABYLON.Vector3(0, P.peg.length / 2, 0), arm.peg.rotationQuaternion));
}

// The peg in the hole, as Havok has it: how deep its tip is below the top of
// the block (m), how far the tip is from the axis of the hole (m), and how
// far the peg leans from upright (deg).
function pegInHole() {
    const tip = physicalTip();
    const along = rotate(BABYLON.Axis.Y, arm.peg.rotationQuaternion);
    return {
        depth: block.mesh.position.y - tip.y,
        aside: Math.hypot(tip.x - P.hole.center[0], tip.z - P.hole.center[1]),
        lean: Math.acos(Math.min(1, Math.abs(along.y))) / DEG
    };
}

// A torque on a joint: it turns the body beyond the joint one way and the
// body before it the other way, as an angular impulse of torque * step on
// each.
function applyTorque(joint, torque, dt) {
    const impulse = jointAxis(joint).scale(torque * dt);
    joint.child.physicsBody.applyAngularImpulse(impulse);
    if (joint.parent.physicsBody.getMotionType() === BABYLON.PhysicsMotionType.DYNAMIC) {
        joint.parent.physicsBody.applyAngularImpulse(impulse.scale(-1));
    }
    joint.torque = torque;
}

function setMode(value) {
    mode = value;
    const A = BABYLON.PhysicsConstraintAxis;
    for (const joint of arm.joints) {
        // In impedance control the motors of Havok are switched off.
        joint.constraint.setAxisMotorMaxForce(A.ANGULAR_X, value === 'position' ? joint.spec.torque : 0);
        joint.constraint.setAxisMotorTarget(A.ANGULAR_X, 0);
        joint.torque = 0;
    }
    command = value === 'position' ? measuredAngles() : null;
}

// The damping along X, Y and Z that gives a spring a damping ratio.
function dampingFor(stiffness, dampingRatio) {
    return P.toolMass.map(function (mass) {
        return ImpedanceController.damping(stiffness, dampingRatio, mass);
    });
}

function setStiffness(stiffness, dampingRatio, wristKind) {
    ratio = dampingRatio === undefined ? ratio : dampingRatio;
    wrist = wristKind === undefined ? wrist : wristKind;
    gains.stiffness = stiffness;
    gains.damping = dampingFor(stiffness, ratio);
    gains.turn = P.turn[wrist];
}

// How far the tip is below the top of the block, as the arm has it from its
// joints and from the height of the block that it was told.
function believedDepth() {
    return P.hole.top - sensed.position[1];
}

// The task asks for a step to be started.
function beginStep(step) {
    if (step.op === 'gain') {
        setStiffness(step.stiffness, step.ratio, step.turn);
    } else if (step.op === 'mode') {
        setMode(step.mode);
    } else if (step.op === 'tilt') {
        lean = { now: lean.now, from: lean.now, to: step.degrees, seconds: step.seconds, elapsed: 0 };
    } else if (step.op === 'move') {
        const to = step.to === 'up' ? [target.position[0], P.hole.top + P.clear, target.position[2]]
            : step.to === 'tip' ? [target.position[0], sensed.position[1], target.position[2]] : step.to;
        move = { from: target.position.slice(), to: to.slice(), seconds: step.seconds, elapsed: 0 };
        if (step.tilt !== undefined) {
            lean = { now: lean.now, from: lean.now, to: step.tilt, seconds: step.seconds, elapsed: 0 };
        }
    } else if (step.op === 'touch') {
        skill = { op: 'touch', from: target.position[1] };
    } else if (step.op === 'search') {
        skill = { op: 'search', origin: [target.position[0], target.position[2]], length: 0, radius: 0 };
    } else if (step.op === 'settle') {
        skill = { op: 'settle' };
    } else if (step.op === 'insert') {
        skill = { op: 'insert', end: P.hole.top - step.depth - INSERT.lead, over: 0, arrived: 0 };
        stats.outcome = '';
    }
}

// A step that ends on a condition: null while it goes on, true when it has
// ended, or what has gone wrong.
function guardStep(step) {
    if (step.op === 'touch') {
        if (sensed.push >= step.force) {
            // The tip is on something: this is the height of the surface.
            stats.surface = sensed.position[1];
            return true;
        }
        return skill.from - target.position[1] >= step.limit ? 'The peg found no surface' : null;
    }
    if (step.op === 'search') {
        if (sensed.position[1] < stats.surface - step.drop) {
            return true;
        }
        return skill.radius > step.most ? 'The peg found no hole' : null;
    }
    if (step.op === 'settle') {
        if (sensed.position[1] < stats.surface - step.depth) {
            stats.found = [sensed.position[0], sensed.position[2]];
            return true;
        }
        return null;
    }
    if (step.op === 'insert') {
        if (believedDepth() >= step.depth - INSERT.reached) {
            stats.outcome = 'in';
            return true;
        }
        skill.over = step.most && sensed.push > step.most ? skill.over + TIME_STEP : 0;
        skill.arrived = target.position[1] <= skill.end + 1e-9 ? skill.arrived + TIME_STEP : 0;
        if (skill.over > INSERT.patience || skill.arrived > INSERT.stuck) {
            return jammed(step);
        }
    }
    return null;
}

// The peg does not go on. A step that expects this goes on to the next step;
// any other fails the program.
function jammed(step) {
    stats.outcome = 'jammed';
    return step.giveUp ? true : 'The peg does not go in';
}

function lateStep(step) {
    if (step.op === 'touch') {
        return 'The peg found no surface';
    }
    if (step.op === 'search') {
        return 'The peg found no hole';
    }
    if (step.op === 'settle') {
        return 'The peg did not drop into the hole';
    }
    return jammed(step);
}

function finishStep(step) {
    if (step.op === 'touch' || step.op === 'search' || step.op === 'settle' || step.op === 'insert') {
        skill = null;
    }
}

function stepTrouble() {
    return control1 && (control1.speed > SHAKING.tool || control1.rate > SHAKING.joint ||
        stats.saturated * TIME_STEP > SHAKING.saturated) ? 'The arm shakes' : '';
}

// What is measured at a mark of the program.
function markStep(step) {
    const peg = pegInHole();
    stats.marks[step.name] = {
        seconds: task.seconds,
        mode: mode,
        stiffness: gains.stiffness,
        target: target.position.slice(),
        tip: physicalTip().asArray(),
        // As Havok has the peg, and as the arm has it from its joints.
        depth: peg.depth,
        aside: peg.aside,
        lean: peg.lean,
        believedDepth: believedDepth(),
        // The force of the virtual spring down the hole, what the block weighs
        // now, and the most that it weighed since the mark before.
        push: sensed.push,
        force: block.force,
        peak: stats.peak,
        sunk: P.hole.top - block.mesh.position.y,
        outcome: stats.outcome,
        surface: stats.surface,
        found: stats.found ? stats.found.slice() : null,
        speed: control1.speed,
        torques: arm.joints.map(function (joint) { return joint.torque; })
    };
    stats.peak = 0;
}

function programEnded(state) {
    move = null;
    skill = null;
    if (autoDemo) {
        runs[state === 'DONE' ? 'done' : 'failed']++;
    }
}

function runProgram(program) {
    stats = freshStats();
    task.run(program || scenarioSettings().program());
}

function smootherstep(value) {
    const x = BABYLON.Scalar.Clamp(value, 0, 1);
    return x * x * x * (x * (6 * x - 15) + 10);
}

// The spring of the block, and what the block weighs.
function updateScale(dt) {
    const pressed = P.hole.top - block.mesh.position.y;
    // The speed of the block from where it was a step ago: the velocity that
    // Havok has for a body in a joint is not zero while it rests.
    const speed = block.pressed === undefined ? 0 : -(pressed - block.pressed) / dt;
    block.pressed = pressed;
    block.body.applyForce(new BABYLON.Vector3(0,
        P.scale.stiffness * pressed + P.scale.mass * ArmDynamics.G - P.scale.damping * speed, 0), block.body.getObjectCenterWorld());
    block.raw = P.scale.stiffness * pressed;
    block.force += (block.raw - block.force) * Math.min(1, dt / SCALE_FILTER);
}

// Where the steps that feel their way put the target, in every tick.
function advanceSkill(step, state, dt) {
    if (skill.op === 'touch') {
        target.position[1] = Math.max(skill.from - step.limit, target.position[1] - step.speed * dt);
    } else if (skill.op === 'search') {
        skill.length += step.speed * dt;
        const point = P.spiral(skill.length, step.pitch);
        skill.radius = point[2];
        target.position[0] = skill.origin[0] + point[0];
        target.position[2] = skill.origin[1] + point[1];
    } else if (skill.op === 'settle') {
        // The tip is let go sideways: its target is where it is. Down it is
        // pressed with the force of the step.
        target.position[0] = state.position[0];
        target.position[2] = state.position[2];
        target.position[1] = state.position[1] - step.force / gains.stiffness;
    } else if (skill.op === 'insert') {
        target.position[1] = Math.max(skill.end, target.position[1] - step.speed * dt);
    }
}

// One step of the controller, before each step of Havok.
function control(dt) {
    const joints = readJoints(dt);
    const angles = joints.angles;
    const rates = joints.rates;
    const state = ImpedanceController.toolState(angles, rates);
    // What the arm feels: where its joints put the tip, and how hard its
    // virtual spring pushes the tip down. It measures no force.
    sensed = { position: state.position, push: mode === 'impedance' ? gains.stiffness * (state.position[1] - target.position[1]) : 0 };
    if (autoDemo && task.state === 'IDLE' && physicsTicks * TIME_STEP >= DEMO_START_SECONDS) {
        runProgram();
    }
    task.update(dt);
    // The target: on its line while a move is on, where a step that feels its
    // way puts it, and where the sliders put it when no program runs.
    const before = target.position.slice();
    // A target that follows the tip, or that a slider has put somewhere
    // else, has no speed of its own.
    let still = false;
    if (move) {
        move.elapsed = Math.min(move.seconds, move.elapsed + dt);
        const blend = smootherstep(move.elapsed / move.seconds);
        target.position = move.from.map(function (value, k) { return value + (move.to[k] - value) * blend; });
        if (move.elapsed >= move.seconds) {
            move = null;
        }
    } else if (skill && task.step) {
        advanceSkill(task.step, state, dt);
        still = skill.op === 'settle';
    } else if (!task.busy && !autoDemo) {
        still = true;
        target.position = [P.home[0] + manual.offset[0], P.home[1], P.home[2] + manual.offset[1]];
        lean.to = manual.lean;
        lean.now = manual.lean;
        lean.seconds = 0;
    }
    if (lean.seconds > 0 && lean.elapsed < lean.seconds) {
        lean.elapsed = Math.min(lean.seconds, lean.elapsed + dt);
        lean.now = lean.from + (lean.to - lean.from) * smootherstep(lean.elapsed / lean.seconds);
    }
    // The peg leans about the Z axis of the scene.
    target.rotation = lean.now ? ArmModel.multiply(ArmModel.turn('z', lean.now), upright) : upright;
    target.velocity = target.position.map(function (value, k) {
        return still ? 0 : (value - before[k]) / dt;
    });
    let wrench = [0, 0, 0, 0, 0, 0];
    let result = null;
    if (mode === 'impedance') {
        wrench = ImpedanceController.wrench(state, target, gains);
        result = ImpedanceController.torques(angles, wrench, TORQUE_LIMITS);
        arm.joints.forEach(function (joint, i) { applyTorque(joint, result.torques[i], dt); });
    } else {
        // Position control: the joint angles of the target pose are commanded.
        const wanted = ArmModel.down(target.position[0], target.position[1], target.position[2]);
        arm.joints.forEach(function (joint, i) {
            const rate = (wanted[i] - command[i]) / dt;
            command[i] = wanted[i];
            const velocity = BABYLON.Scalar.Clamp(rate * DEG + JOINT_GAIN * (command[i] - angles[i]) * DEG,
                -JOINT_MAX_SPEED, JOINT_MAX_SPEED);
            joint.constraint.setAxisMotorTarget(joint.motorAxis, velocity);
        });
    }
    updateScale(dt);
    const offset = state.position.map(function (value, k) { return value - target.position[k]; });
    control1 = {
        state: state, wrench: wrench, offset: offset,
        distance: Math.hypot(offset[0], offset[1], offset[2]),
        speed: Math.hypot(state.velocity[0], state.velocity[1], state.velocity[2]),
        rate: Math.max.apply(null, rates.map(Math.abs)),
        gravity: result ? result.gravity : ArmDynamics.gravity(angles),
        saturated: Boolean(result && result.saturated)
    };
    stats.fastest = Math.max(stats.fastest, control1.speed);
    // How fast the tip comes down, at the block and over it.
    stats.fastestDown = Math.max(stats.fastestDown, -state.velocity[1]);
    stats.peak = Math.max(stats.peak, block.force);
    stats.most = Math.max(stats.most, block.force);
    if (result) {
        stats.torqueShare = Math.max(stats.torqueShare, Math.max.apply(null, result.torques.map(function (torque, i) {
            return Math.abs(torque) / TORQUE_LIMITS[i];
        })));
        stats.saturated += result.saturated ? 1 : 0;
    }
    if (autoDemo && task.done) {
        demoWait += dt;
        if (demoWait > DEMO_PAUSE_SECONDS && !resetPending) {
            // The next stage needs a new scene, which cannot be made in the
            // middle of a step.
            resetPending = true;
            setTimeout(nextStage, 0);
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

// A sign that turns to the camera, for a number in the scene.
function createSign(name, currentScene) {
    const texture = new BABYLON.DynamicTexture(name + '-texture', { width: 256, height: 112 }, currentScene, true);
    const mesh = BABYLON.MeshBuilder.CreatePlane(name, { width: 0.26, height: 0.114 }, currentScene);
    const look = new BABYLON.StandardMaterial(name + '-material', currentScene);
    look.emissiveTexture = texture;
    look.disableLighting = true;
    mesh.material = look;
    mesh.billboardMode = BABYLON.Mesh.BILLBOARDMODE_ALL;
    mesh.isPickable = false;
    mesh.renderingGroupId = 2;
    return { mesh: mesh, texture: texture, written: '' };
}

// Writes a sign: a small line that says what the number is, and the number.
function writeSign(sign, caption, value, colour) {
    const written = caption + '|' + value + '|' + colour;
    if (sign.written === written) {
        return;
    }
    sign.written = written;
    const context = sign.texture.getContext();
    context.fillStyle = '#ffffff';
    context.fillRect(0, 0, 256, 112);
    context.fillStyle = colour;
    context.fillRect(0, 0, 10, 112);
    context.fillStyle = '#44546a';
    context.font = '26px system-ui, sans-serif';
    context.fillText(caption, 30, 34);
    context.fillStyle = '#111827';
    context.font = 'bold 58px system-ui, sans-serif';
    context.fillText(value, 30, 92);
    sign.texture.update();
}

// What is drawn to show the task. None of it is a body of Havok. The target
// of the tip and the tip are drawn over the block, so that they are seen in
// the hole.
function createDisplay(currentScene) {
    const result = {};
    const drawn = function (mesh, group) {
        mesh.isPickable = false;
        mesh.renderingGroupId = group;
        return mesh;
    };
    result.target = drawn(BABYLON.MeshBuilder.CreateSphere('target-marker', { diameter: 0.026, segments: 16 }, currentScene), 1);
    result.target.material = unlit('target-material', '#e11d48', currentScene);
    result.tip = drawn(BABYLON.MeshBuilder.CreateSphere('tip-marker', { diameter: 0.018, segments: 16 }, currentScene), 2);
    result.tip.material = unlit('tip-marker-material', '#111827', currentScene);
    // The axis of the hole.
    const H = P.hole;
    result.axis = BABYLON.MeshBuilder.CreateLines('hole-axis', { points: [
        new BABYLON.Vector3(H.center[0], H.top - H.depth, H.center[1]), new BABYLON.Vector3(H.center[0], H.top + 0.12, H.center[1])] }, currentScene);
    result.axis.color = BABYLON.Color3.FromHexString('#1d4ed8');
    result.axis.isPickable = false;
    result.axis.renderingGroupId = 1;
    // How deep the tip is in the hole.
    result.depthSign = createSign('depth-sign', currentScene);
    result.depthSign.mesh.position.set(H.center[0] + 0.33, H.top + 0.10, H.center[1] - 0.10);
    // What the block weighs: a bar on a post beside the block.
    const post = BABYLON.MeshBuilder.CreateBox('gauge-post', { width: GAUGE.width * 0.4, height: H.top, depth: GAUGE.width * 0.4 }, currentScene);
    post.position.set(GAUGE.x, H.top / 2, GAUGE.z);
    post.material = material('gauge-post-material', '#5f6b7a', currentScene);
    post.isPickable = false;
    const foot = BABYLON.MeshBuilder.CreateBox('gauge-foot', { width: GAUGE.width * 1.6, height: 0.012, depth: GAUGE.width * 1.6 }, currentScene);
    foot.position.set(GAUGE.x, H.top - 0.006, GAUGE.z);
    foot.material = post.material;
    foot.isPickable = false;
    result.bar = BABYLON.MeshBuilder.CreateBox('gauge-bar', { width: GAUGE.width, height: 1, depth: GAUGE.width }, currentScene);
    result.bar.isPickable = false;
    result.bar.position.set(GAUGE.x, H.top, GAUGE.z);
    result.barLow = unlit('gauge-low-material', '#f59e0b', currentScene);
    result.barHigh = unlit('gauge-high-material', '#dc2626', currentScene);
    result.barBase = H.top;
    result.forceSign = createSign('force-sign', currentScene);
    result.forceSign.mesh.position.set(GAUGE.x, H.top, GAUGE.z);
    return result;
}

// The target, the tip, the depth and what the block weighs, as they are now.
function updateDisplay() {
    const peg = pegInHole();
    display.target.position.copyFrom(toVector(target.position));
    display.tip.position.copyFrom(physicalTip());
    const depth = Math.max(0, peg.depth);
    writeSign(display.depthSign, 'in the hole', (depth * 1000).toFixed(0) + ' mm', '#1d4ed8');
    const weight = Math.max(0, block.force);
    const height = Math.max(GAUGE.least, weight * GAUGE.scale);
    display.bar.scaling.y = height;
    display.bar.position.y = display.barBase + height / 2;
    display.bar.material = weight > GAUGE.high ? display.barHigh : display.barLow;
    display.forceSign.mesh.position.y = display.barBase + height + 0.09;
    writeSign(display.forceSign, 'on the block', weight.toFixed(weight < 99.95 ? 1 : 0) + ' N', weight > GAUGE.high ? '#dc2626' : '#f59e0b');
}

function updateReadouts() {
    updateDisplay();
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    // A number with one digit after the point, and no "-0.0".
    const fixed = function (value) {
        return (Math.abs(value) < 0.05 ? 0 : value).toFixed(1);
    };
    const peg = pegInHole();
    text('demo-stage', autoDemo ? scenarioSettings().label : 'Auto Demo is off: move the sliders and insert, or run the program of a scenario.');
    text('program-step', task.step ? (task.index + 1) + ' / ' + task.program.length + ': ' + task.step.label
        : task.state === 'DONE' ? 'done' : task.state === 'FAILED' ? 'failed' : '--');
    text('result', task.state === 'FAILED' ? 'FAILED: ' + task.failure
        : task.state === 'DONE' ? 'Done in ' + task.seconds.toFixed(1) + ' s' : task.busy ? 'running' : '--');
    text('counts', runs.done + ' / ' + runs.failed);
    text('mode', mode === 'impedance' ? 'impedance: torques' : 'position: velocity motors');
    text('gains', mode === 'impedance'
        ? gains.stiffness.toFixed(0) + ' N/m, ' + gains.turn.cross.stiffness.toFixed(0) + ' N m/rad (' + wrist + ' wrist)' : '--');
    text('aim', (Math.hypot(target.position[0] - P.hole.center[0], target.position[2] - P.hole.center[1]) * 1000).toFixed(1) + ' mm, ' +
        fixed(lean.now) + ' deg');
    text('depth', fixed(peg.depth * 1000) + ' mm');
    text('aside', (peg.aside * 1000).toFixed(1) + ' mm, ' + peg.lean.toFixed(1) + ' deg');
    text('push', mode === 'impedance' ? fixed(sensed.push) + ' N' : '--');
    text('block-force', fixed(block.force) + ' N');
    text('peak', fixed(stats.most) + ' N');
    text('outcome', stats.outcome ? (stats.outcome === 'in' ? 'in the hole' : 'stuck') : '--');
    if (control1) {
        text('gravity', control1.gravity.map(fixed).join(' / ') + ' N m');
        text('torques', mode === 'impedance'
            ? arm.joints.map(function (joint) { return fixed(joint.torque); }).join(' / ') + ' N m' +
                (control1.saturated ? ' (at a limit)' : '') : '--');
    }
    // The same in large, over the picture.
    const stage = SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    text('hud-stage', autoDemo ? 'Stage ' + (stage + 1) + ' of ' + SCENARIOS.length + ': ' + scenarioSettings().name
        : task.busy ? (task.program.manual ? 'Your settings' : scenarioSettings().name) : 'Your settings');
    text('hud-say', task.state === 'FAILED' ? 'Failed: ' + task.failure + '.'
        : autoDemo || (task.busy && !task.program.manual) ? scenarioSettings().say
            : 'Set how far the arm is off and how far the peg leans, then insert.');
    text('hud-depth', (Math.max(0, peg.depth) * 1000).toFixed(0) + ' mm');
    text('hud-force', fixed(block.force) + ' N');
    text('time', (physicsTicks * TIME_STEP).toFixed(1) + ' s');
    document.getElementById('run').disabled = autoDemo || task.busy;
    document.getElementById('insert').disabled = autoDemo || task.busy;
    for (const id of ['stiffness', 'soft', 'off-x', 'off-z', 'lean']) {
        document.getElementById(id).disabled = autoDemo || task.busy;
    }
}

function setDemo(enabled) {
    autoDemo = enabled;
    demoWait = 0;
    resetPending = false;
    document.getElementById('demo').checked = enabled;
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

// The bodies whose collision shapes are drawn.
function shapeBodies() {
    return arm.bodies.map(function (body) { return body.aggregate.body; }).concat([ground.body, block.stand.body, block.body]);
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const body of shapeBodies()) {
        if (visible) {
            const mesh = physicsViewer.showBody(body);
            if (mesh && mesh.material) {
                mesh.material.alpha = SHAPE_ALPHA;
            }
        } else {
            physicsViewer.hideBody(body);
        }
    }
}

// A new scene. The Auto Demo keeps its count of programs from stage to stage,
// and whether the collision shapes are drawn.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
        manual = { offset: [0, 0], lean: 0 };
        shapesVisible = false;
    }
    physicsViewer.dispose();
    arm.constraints.forEach(function (constraint) { constraint.dispose(); });
    block.slide.dispose();
    arm.bodies.forEach(function (body) { body.aggregate.dispose(); });
    ground.dispose();
    block.stand.dispose();
    block.body.dispose();
    block.shapes.forEach(function (shape) { shape.dispose(); });
    scene.dispose();
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
    scene = createScene();
    syncControls();
}

function syncSliders() {
    const set = function (id, value, label) {
        document.getElementById(id).value = value;
        document.getElementById(id + '-value').textContent = label;
    };
    set('stiffness', gains.stiffness, gains.stiffness.toFixed(0) + ' N/m');
    set('off-x', manual.offset[0] * 1000, (manual.offset[0] * 1000).toFixed(0) + ' mm');
    set('off-z', manual.offset[1] * 1000, (manual.offset[1] * 1000).toFixed(0) + ' mm');
    set('lean', manual.lean, manual.lean.toFixed(1) + ' deg');
    document.getElementById('soft').checked = wrist === 'soft';
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('shapes').checked = shapesVisible;
    document.getElementById('pause').textContent = 'Pause';
    syncSliders();
    setDemo(autoDemo);
    setPhysicsShapes(shapesVisible);
    updateReadouts();
}

// An insert with what the sliders say.
function insertWithSettings() {
    const program = P.settings(manual.offset, manual.lean, gains.stiffness, wrist);
    program.manual = true;
    runProgram(program);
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
    document.getElementById('run').addEventListener('click', function () {
        if (task.state !== 'IDLE') {
            resetSimulation();
        }
        runProgram();
    });
    document.getElementById('insert').addEventListener('click', insertWithSettings);
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
    });
    document.getElementById('stiffness').addEventListener('input', function (event) {
        setStiffness(Number(event.target.value));
        syncSliders();
    });
    document.getElementById('soft').addEventListener('change', function (event) {
        setStiffness(gains.stiffness, undefined, event.target.checked ? 'soft' : 'stiff');
        syncSliders();
    });
    ['off-x', 'off-z'].forEach(function (id, k) {
        document.getElementById(id).addEventListener('input', function (event) {
            manual.offset[k] = Number(event.target.value) / 1000;
            syncSliders();
        });
    });
    document.getElementById('lean').addEventListener('input', function (event) {
        manual.lean = Number(event.target.value);
        syncSliders();
    });
    document.getElementById('shapes').addEventListener('change', function (event) {
        setPhysicsShapes(event.target.checked);
    });
    document.getElementById('pause').addEventListener('click', function () {
        setPaused(!paused);
    });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', function () {
        autoDemo = true;
        resetSimulation();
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
