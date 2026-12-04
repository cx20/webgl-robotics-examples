const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const JOINT_SPECS = ArmModel.joints;
// Joint servo: velocity command = command rate + gain * angle error, executed
// by the torque-limited Havok velocity motor.
const JOINT_GAIN = 6;
const JOINT_MAX_SPEED = 2.5;
// Acceleration limit of a joint as a multiple of its speed per second.
const JOINT_ACCELERATION = 2.5;
// The planner works while the physics runs: this many turns of the planner,
// and this many tries of the shortening, in a tick of 1/240 s.
const PLAN_TURNS_PER_TICK = 8;
const SHORTCUTS_PER_TICK = 2;
// The arm has arrived when every joint is this close to the end of its path
// (deg), and it has left its path when a joint is farther than OFF_PATH from
// its command for OFF_SECONDS.
const ARRIVED_DEGREES = 0.5;
const OFF_PATH = { degrees: 6, seconds: 0.3 };
// Collision groups: one bit for each group of bodies of the arm, and one for
// what stands around it.
const OBSTACLE_GROUP = 64;
// How far around a body the distance to the obstacles is asked of Havok (m).
const PROXIMITY_RANGE = 1.0;
const PROXIMITY_TICKS = 4;
// Nearer than this, two bodies touch (m).
const TOUCH_DISTANCE = 0.001;
// The lines of the collision shapes are drawn at this share of their colour.
const SHAPE_ALPHA = 0.3;
const DEMO_START_SECONDS = 0.5;
const DEMO_PAUSE_SECONDS = 3;
const COLORS = { startTree: '#2563eb', goalTree: '#ea580c', raw: '#475569', path: '#16a34a' };
const SCENARIOS = [
    { key: 'wall', name: 'Over a wall',
        label: 'Stage 1: a wall. Two trees grow from the start and from the goal until they meet. The path is shortened, and the arm follows it.' },
    { key: 'window', name: 'Through a window',
        label: 'Stage 2: a window. The hand has to go through an opening of 1.0 m by 0.9 m, which takes thousands of turns.' },
    { key: 'shelf', name: 'Into a shelf',
        label: 'Stage 3: a shelf. The goal lies under a board, and the hand has to come in from the front.' },
    { key: 'no-planner', name: 'No planner',
        label: 'Stage 4: no planner. Every joint goes straight to its goal angle, and the arm hits the wall.' },
    { key: 'no-way', name: 'No way',
        label: 'Stage 5: no way. The window is too small for the hand. The planner gives up after 6000 turns.' }
];

let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let physicsViewer;
let arm;
let obstacles;
let task;
let model;
let planner;
let shortcut;
let law;
let pathSeconds = 0;
let scenario = 'wall';
let seed = 1;
let margin = PlanningWorld.planning.margin;
let autoDemo = true;
let paused = false;
let shapesVisible = true;
let treeVisible = true;
let physicsTicks = 0;
let demoWait = 0;
let resetPending = false;
// Runs of the Auto Demo that ended well and badly, since the last Reset.
let runs = { done: 0, failed: 0 };
let bumper;
let offSeconds = 0;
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

function world() {
    return PlanningWorld.scenarios[scenario];
}

// Havok rounds the edges of a box or cylinder shape, and the physics viewer
// draws only the core of the shape. A convex hull has a radius of 1.5% of its
// smallest dimension, so the boxes and cylinders of this sample are convex
// hulls, as in the Pick and Place sample; a cylinder is a prism of 16 sides.
function hullSource(mesh, round, currentScene) {
    if (!round) {
        return mesh;
    }
    const size = mesh.getBoundingInfo().boundingBox.extendSize.scale(2);
    return BABYLON.MeshBuilder.CreateCylinder('hull-source',
        { diameter: size.x, height: size.y, tessellation: 16 }, currentScene);
}

function hullAggregate(mesh, round, options, currentScene) {
    const size = mesh.getBoundingInfo().boundingBox.extendSize.scale(2);
    const source = hullSource(mesh, round, currentScene);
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

// The arm at the joint angles `angles`: a Havok body for every body of the
// arm model, joined by six motor joints. The gripper is closed, and its
// fingers are fixed to the palm.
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
        const aggregate = hullAggregate(mesh, body.round, { mass: body.mass, friction: 0.6, restitution: 0 }, currentScene);
        if (body.mass > 0) {
            aggregate.body.setLinearDamping(0.06);
            aggregate.body.setAngularDamping(0.18);
            plugin.setActivationControl(aggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
        }
        // A body touches the obstacles and the bodies of the arm that the
        // model lists for its group.
        aggregate.shape.filterMembershipMask = 1 << body.group;
        aggregate.shape.filterCollideMask = OBSTACLE_GROUP | ArmModel.touches[body.group].reduce(function (mask, group) {
            return mask | 1 << group;
        }, 0);
        // The same shape again, to ask Havok how far the body is from the
        // obstacles: a query follows the collide mask of its shape.
        const source = hullSource(mesh, body.round, currentScene);
        const probe = new BABYLON.PhysicsShapeConvexHull(source, currentScene);
        probe.filterCollideMask = OBSTACLE_GROUP;
        if (body.round) {
            source.dispose();
        }
        return { name: body.name, group: body.group, mesh: mesh, aggregate: aggregate, probe: probe };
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
        constraint.setAxisMotorMaxForce(A.ANGULAR_X, spec.torque);
        constraint.setAxisMotorTarget(A.ANGULAR_X, 0);
        constraints.push(constraint);
        return { spec, constraint, parent, child, axis, motorAxis: A.ANGULAR_X, command: angles[index], commandRate: 0 };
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
    lock('tool-flange', 'gripper-palm');
    lock('gripper-palm', 'finger-left');
    lock('gripper-palm', 'finger-right');

    const own = new Set(bodies.map(function (body) { return body.aggregate.body; }));
    // Havok reports a collision between two bodies before they touch: its
    // events came for a finger that was 47 mm from a board, one of them with
    // an impulse. An event is therefore only a hint, and control() asks for
    // the distance before it calls it a touch.
    for (const body of bodies) {
        body.aggregate.body.setCollisionCallbackEnabled(true);
        body.aggregate.body.getCollisionObservable().add(function (event) {
            const name = obstacles && obstacles.names.get(event.collidedAgainst) || (own.has(event.collidedAgainst) ? 'itself' : '');
            if (name) {
                bumper.hint = { name: name, body: body.name, tick: physicsTicks };
                bumper.events++;
            }
        });
    }
    return { bodies: bodies, joints: joints, constraints: constraints, tool: byName('tool-flange') };
}

// What stands around the arm: a static Havok body for every obstacle.
function createObstacles(currentScene, shadow) {
    const colors = { floor: '#636b76', wall: '#7b8aa0', shelf: '#b0854a' };
    const list = [];
    const names = new Map();
    for (const obstacle of world().obstacles) {
        const kind = obstacle.name.split('-')[0];
        const mesh = BABYLON.MeshBuilder.CreateBox(obstacle.name, {
            width: obstacle.size[0], height: obstacle.size[1], depth: obstacle.size[2]
        }, currentScene);
        mesh.position.copyFrom(toVector(obstacle.center));
        mesh.rotationQuaternion = BABYLON.Quaternion.Identity();
        mesh.material = material(obstacle.name + '-material', colors[kind], currentScene);
        if (kind === 'floor') {
            // Only the floor takes shadows: a body that took them was shaded
            // by itself.
            mesh.receiveShadows = true;
        } else {
            shadow.addShadowCaster(mesh);
        }
        const aggregate = hullAggregate(mesh, false, { mass: 0, friction: 0.8, restitution: 0 }, currentScene);
        aggregate.shape.filterMembershipMask = OBSTACLE_GROUP;
        aggregate.shape.filterCollideMask = 0xffff;
        names.set(aggregate.body, 'the ' + kind);
        list.push({ name: obstacle.name, mesh: mesh, aggregate: aggregate });
    }
    return { list: list, names: names };
}

function freshStats() {
    return {
        planner: { turns: 0, nodes: 0, checks: 0, milliseconds: 0 },
        raw: null, short: null, seconds: 0,
        clearance: { distance: Infinity, body: '', obstacle: '' },
        jointError: 0, toolError: 0, goalError: null
    };
}

function createScene() {
    const currentScene = new BABYLON.Scene(engine);
    currentScene.clearColor = new BABYLON.Color4(0.97, 0.98, 0.99, 1);
    currentScene.enablePhysics(new BABYLON.Vector3(0, -9.81, 0), new BABYLON.HavokPlugin(false, havok));
    currentScene.getPhysicsEngine().setTimeStep(TIME_STEP);
    currentScene.getPhysicsEngine().setSubTimeStep(TIME_STEP * 1000);
    const camera = new BABYLON.ArcRotateCamera('camera', -1.3, 1.1,
        8, new BABYLON.Vector3(-0.4, 1.1, 0.4), currentScene);
    camera.attachControl(canvas, true);
    camera.lowerRadiusLimit = 2;
    camera.upperRadiusLimit = 18;
    camera.upperBetaLimit = Math.PI / 2.02;
    camera.wheelDeltaPercentage = 0.01;
    const hemi = new BABYLON.HemisphericLight('hemi', new BABYLON.Vector3(0, 1, 0), currentScene);
    hemi.intensity = 0.7;
    hemi.groundColor = new BABYLON.Color3(0.4, 0.4, 0.4);
    const sun = new BABYLON.DirectionalLight('sun', new BABYLON.Vector3(-0.3, -1, 0.5), currentScene);
    sun.position.set(2, 7, -4);
    sun.intensity = 0.7;
    const shadow = new BABYLON.ShadowGenerator(2048, sun);
    shadow.useBlurExponentialShadowMap = true;
    shadow.blurKernel = 16;
    const lines = [];
    for (let i = -6; i <= 6; i++) {
        lines.push([new BABYLON.Vector3(i, 0.002, -6), new BABYLON.Vector3(i, 0.002, 6)]);
        lines.push([new BABYLON.Vector3(-6, 0.002, i), new BABYLON.Vector3(6, 0.002, i)]);
    }
    const grid = BABYLON.MeshBuilder.CreateLineSystem('grid-1m', { lines: lines }, currentScene);
    grid.color = BABYLON.Color3.FromHexString('#a3b1c2');
    grid.isPickable = false;

    bumper = { name: '', body: '', tick: -100000, count: 0, events: 0, early: 0, earliest: 0, hint: null };
    stats = freshStats();
    planner = null;
    shortcut = null;
    law = null;
    pathSeconds = 0;
    offSeconds = 0;
    obstacles = null;
    model = CollisionModel.create(world().obstacles, margin);
    obstacles = createObstacles(currentScene, shadow);
    arm = createArm(currentScene, shadow, world().start);

    display = { trees: [null, null], drawn: [0, 0], raw: null, path: null };
    for (const entry of [['start-marker', world().start, COLORS.startTree], ['goal-marker', world().goal, COLORS.goalTree]]) {
        const marker = BABYLON.MeshBuilder.CreateSphere(entry[0], { diameter: 0.09, segments: 16 }, currentScene);
        marker.position.copyFrom(toVector(ArmModel.forward(entry[1]).tool));
        marker.material = unlit(entry[0] + '-material', entry[2], currentScene);
        marker.isPickable = false;
    }
    task = new PlanningTask({ enter: enterState });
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

function commandAngles() {
    return arm.joints.map(function (joint) { return joint.command; });
}

function measuredAngles() {
    return arm.joints.map(getJointAngle);
}

// The tool point that Havok has.
function physicalTool() {
    return arm.tool.position.add(rotate(new BABYLON.Vector3(0, 0.08, 0), arm.tool.rotationQuaternion));
}

// How far the bodies of the arm are from the obstacles, asked of Havok: the
// nearest pair. `poses` gives a position and a rotation for every body; left
// out, the bodies are where Havok has them.
function havokClearance(poses) {
    const plugin = scene.getPhysicsEngine().getPhysicsPlugin();
    const input = new BABYLON.ProximityCastResult();
    const hit = new BABYLON.ProximityCastResult();
    const result = { distance: Infinity, body: '', obstacle: '' };
    arm.bodies.forEach(function (body, index) {
        if (body.group === 0) {
            return;
        }
        hit.reset();
        plugin.shapeProximity({
            shape: body.probe,
            position: poses ? poses[index].position : body.mesh.position,
            rotation: poses ? poses[index].rotation : body.mesh.rotationQuaternion,
            maxDistance: PROXIMITY_RANGE, shouldHitTriggers: false
        }, input, hit);
        if (hit.hasHit && hit.hitDistance < result.distance) {
            result.distance = hit.hitDistance;
            result.body = body.name;
            result.obstacle = hit.body && hit.body.transformNode ? hit.body.transformNode.name : '';
        }
    });
    return result;
}

// Where the model puts the bodies of the arm for joint angles.
function modelPoses(angles) {
    return ArmModel.boxes(angles).map(function (box) {
        return { position: toVector(box.center), rotation: toQuaternion(box.rotation) };
    });
}

// The length of a path: in degrees, as the planner weighs the joints, and in
// metres of the way of the tool point.
function pathLengths(path) {
    let tool = 0;
    for (let i = 0; i + 1 < path.length; i++) {
        const a = ArmModel.forward(path[i]).tool;
        const b = ArmModel.forward(path[i + 1]).tool;
        tool += Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    }
    return { points: path.length, degrees: PathProcessing.length(path, PlanningWorld.planning.weights), meters: tool };
}

// The curve that the arm follows for a path, and its time law. The curve
// rounds the corners of the path, so it is checked again; where it is not
// free, the path is cut into shorter segments, which the curve follows more
// closely.
function prepareMove(path) {
    const settings = PlanningWorld.planning;
    const samples = Math.max(200, Math.ceil(PathProcessing.length(path, settings.weights) / (settings.resolution / 2)));
    let control = PathProcessing.resample(path, settings.weights, settings.longestSegment);
    let curve = PathProcessing.spline(control, samples);
    for (let attempt = 0; attempt < 5 && !world().straight && !PathProcessing.free(curve, model.collides); attempt++) {
        control = PathProcessing.resample(control, settings.weights, settings.longestSegment / Math.pow(2, attempt + 1));
        curve = PathProcessing.spline(control, samples);
    }
    stats.curve = pathLengths(curve);
    law = PathProcessing.timeLaw(curve,
        JOINT_SPECS.map(function (spec) { return spec.speed; }),
        JOINT_SPECS.map(function (spec) { return spec.speed * JOINT_ACCELERATION; }));
    stats.seconds = law.duration;
    pathSeconds = 0;
    drawPath(curve);
}

// The task has entered a state.
function enterState(state) {
    const settings = PlanningWorld.planning;
    if (state === 'PLAN') {
        model.checks = 0;
        planner = RrtPlanner.create({
            start: world().start, goal: world().goal,
            limits: JOINT_SPECS, weights: settings.weights, step: settings.step, resolution: settings.resolution,
            collides: model.collides, random: RrtPlanner.random(seed), maxIterations: world().maxIterations
        });
    } else if (state === 'SHORTEN') {
        stats.raw = pathLengths(planner.path);
        drawRaw(planner.path);
        shortcut = PathProcessing.shortcutter(planner.path, settings.weights, planner.edgeFree,
            RrtPlanner.random(seed + 1000));
    } else if (state === 'MOVE') {
        if (task.straight) {
            prepareMove([world().start, world().goal]);
        } else {
            stats.short = pathLengths(shortcut.path);
            stats.short.taken = shortcut.taken;
            prepareMove(shortcut.path);
        }
    } else if (state === 'DONE' || state === 'FAILED') {
        if (state === 'DONE') {
            const goal = toVector(ArmModel.forward(world().goal).tool);
            stats.goalError = BABYLON.Vector3.Distance(physicalTool(), goal);
        }
        if (autoDemo) {
            runs[state === 'DONE' ? 'done' : 'failed']++;
        }
    }
}

// The trees, drawn by the way of the tool point from node to node.
function drawTrees() {
    if (!planner) {
        return;
    }
    planner.trees.forEach(function (tree, index) {
        if (display.drawn[index] === tree.length) {
            return;
        }
        if (display.trees[index]) {
            display.trees[index].dispose();
        }
        const lines = [];
        for (let i = 1; i < tree.length; i++) {
            lines.push([toVector(ArmModel.forward(tree[tree[i].parent].q).tool), toVector(ArmModel.forward(tree[i].q).tool)]);
        }
        display.drawn[index] = tree.length;
        if (!lines.length) {
            display.trees[index] = null;
            return;
        }
        const mesh = BABYLON.MeshBuilder.CreateLineSystem('tree-' + index, { lines: lines }, scene);
        mesh.color = BABYLON.Color3.FromHexString(index === 0 ? COLORS.startTree : COLORS.goalTree);
        mesh.isPickable = false;
        mesh.setEnabled(treeVisible);
        display.trees[index] = mesh;
    });
}

function toolLine(path) {
    return path.map(function (q) { return toVector(ArmModel.forward(q).tool); });
}

function drawRaw(path) {
    display.raw = BABYLON.MeshBuilder.CreateLines('raw-path', { points: toolLine(path) }, scene);
    display.raw.color = BABYLON.Color3.FromHexString(COLORS.raw);
    display.raw.isPickable = false;
    display.raw.setEnabled(treeVisible);
}

function drawPath(curve) {
    const points = toolLine(curve).filter(function (point, index, list) {
        return index === 0 || BABYLON.Vector3.Distance(point, list[index - 1]) > 1e-4;
    });
    if (points.length < 2) {
        return;
    }
    display.path = BABYLON.MeshBuilder.CreateTube('final-path', { path: points, radius: 0.012, tessellation: 8 }, scene);
    display.path.material = unlit('final-path-material', COLORS.path, scene);
    display.path.isPickable = false;
}

// The bumper. After a collision event of Havok the distance is asked for:
// the arm has touched an obstacle when a body is within TOUCH_DISTANCE of
// it, and itself when two of its bodies are that near in the model.
function updateBumper(measured) {
    const hint = bumper.hint;
    if (!hint || physicsTicks - hint.tick > 1) {
        return;
    }
    bumper.hint = null;
    const distance = hint.name === 'itself' ? model.gaps(measured).self : havokClearance().distance;
    if (distance > TOUCH_DISTANCE) {
        bumper.early++;
        bumper.earliest = Math.max(bumper.earliest, distance);
        return;
    }
    if (physicsTicks - bumper.tick > 60) {
        bumper.count++;
    }
    bumper.name = hint.name;
    bumper.body = hint.body;
    bumper.tick = physicsTicks;
}

// One step of the controller, before each step of Havok.
function control(dt) {
    const measured = measuredAngles();
    const error = Math.max.apply(null, arm.joints.map(function (joint, index) {
        return Math.abs(joint.command - measured[index]);
    }));
    const speed = arm.bodies.reduce(function (most, body) {
        return Math.max(most, body.aggregate.body.getLinearVelocity().length());
    }, 0);
    if (autoDemo && task.state === 'IDLE' && physicsTicks * TIME_STEP >= DEMO_START_SECONDS) {
        task.start(world().straight);
    }
    // The planner and the shortening work in the ticks of the physics, so a
    // run is the same at any frame rate.
    if (task.state === 'PLAN' && planner.state === 'RUNNING') {
        const before = performance.now();
        planner.step(PLAN_TURNS_PER_TICK);
        stats.planner.milliseconds += performance.now() - before;
        stats.planner.turns = planner.iterations;
        stats.planner.nodes = planner.nodes();
        stats.planner.checks = model.checks;
    } else if (task.state === 'SHORTEN' && shortcut.attempts < PlanningWorld.planning.shortcuts) {
        const before = performance.now();
        shortcut.step(SHORTCUTS_PER_TICK);
        stats.planner.milliseconds += performance.now() - before;
    }
    updateBumper(measured);
    const previous = commandAngles();
    let arrived = false;
    if (task.state === 'MOVE') {
        pathSeconds = Math.min(law.duration, pathSeconds + dt);
        const target = law.at(pathSeconds);
        arm.joints.forEach(function (joint, index) {
            joint.command = BABYLON.Scalar.Clamp(target[index], joint.spec.min, joint.spec.max);
        });
        arrived = pathSeconds >= law.duration && error < ARRIVED_DEGREES && speed < 0.02;
        offSeconds = error > OFF_PATH.degrees ? offSeconds + dt : 0;
        stats.jointError = Math.max(stats.jointError, error);
        stats.toolError = Math.max(stats.toolError,
            BABYLON.Vector3.Distance(physicalTool(), toVector(ArmModel.forward(previous).tool)));
        if (physicsTicks % PROXIMITY_TICKS === 0) {
            const clearance = havokClearance();
            if (clearance.distance < stats.clearance.distance) {
                stats.clearance = clearance;
            }
        }
    }
    task.update(dt, {
        atRest: speed < 0.02,
        planner: planner ? planner.state : 'RUNNING',
        plannerFailure: planner ? planner.failure : '',
        shortened: Boolean(shortcut) && shortcut.attempts >= PlanningWorld.planning.shortcuts,
        arrived: arrived,
        touched: physicsTicks - bumper.tick <= 2 ? bumper.name : '',
        offPath: offSeconds > OFF_PATH.seconds
    });
    for (let index = 0; index < arm.joints.length; index++) {
        const joint = arm.joints[index];
        joint.commandRate = (joint.command - previous[index]) / dt;
        const velocity = BABYLON.Scalar.Clamp(
            joint.commandRate * DEG + JOINT_GAIN * (joint.command - measured[index]) * DEG,
            -JOINT_MAX_SPEED, JOINT_MAX_SPEED);
        joint.constraint.setAxisMotorTarget(joint.motorAxis, velocity);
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

function updateReadouts() {
    if (task.state === 'PLAN' || display.drawn[0] + display.drawn[1] === 0) {
        drawTrees();
    } else if (planner && display.drawn[0] + display.drawn[1] !== planner.nodes()) {
        drawTrees();
    }
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    const names = { IDLE: 'waiting', HOME: 'at the start', PLAN: 'planning', SHORTEN: 'shortening the path',
        MOVE: 'moving', DONE: 'done', FAILED: 'failed' };
    text('demo-stage', autoDemo ? scenarioSettings().label : 'Auto Demo is off: choose a scenario and a seed, and plan.');
    text('state', names[task.state]);
    text('result', task.state === 'FAILED' ? 'FAILED: ' + task.failure
        : task.state === 'DONE' ? 'At the goal after ' + task.seconds.toFixed(1) + ' s' : '--');
    text('counts', runs.done + ' / ' + runs.failed);
    const plan = stats.planner;
    text('plan-turns', planner ? plan.turns + ' of ' + world().maxIterations + ' at most' : '--');
    text('plan-nodes', planner ? planner.trees[0].length + ' + ' + planner.trees[1].length : '--');
    text('plan-checks', planner ? String(plan.checks) : '--');
    text('plan-time', planner ? plan.milliseconds.toFixed(0) + ' ms' : '--');
    const lengths = function (entry) {
        return entry ? entry.degrees.toFixed(0) + ' deg, ' + entry.meters.toFixed(2) + ' m' : '--';
    };
    text('path-raw', lengths(stats.raw));
    text('path-short', lengths(stats.short));
    text('path-seconds', law ? pathSeconds.toFixed(1) + ' / ' + law.duration.toFixed(1) + ' s' : '--');
    const now = havokClearance();
    text('clearance', isFinite(now.distance) ? (now.distance * 1000).toFixed(0) + ' mm (' + now.body + ')' : 'more than 1 m');
    text('clearance-least', isFinite(stats.clearance.distance)
        ? (stats.clearance.distance * 1000).toFixed(0) + ' mm, ' + stats.clearance.body + ' to ' + stats.clearance.obstacle : '--');
    text('joint-error', stats.jointError.toFixed(2) + ' deg / ' + (stats.toolError * 1000).toFixed(1) + ' mm');
    text('bumper', bumper.count + (bumper.name ? ' (' + bumper.name + ')' : '') +
        (bumper.early ? ', ' + bumper.early + ' events without a touch' : ''));
    text('time', (physicsTicks * TIME_STEP).toFixed(1) + ' s');
    document.getElementById('run').disabled = autoDemo || task.busy;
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

function shapeBodies() {
    return arm.bodies.map(function (body) { return body.aggregate; }).concat(
        obstacles.list.map(function (entry) { return entry.aggregate; }));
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

function setTree(visible) {
    treeVisible = visible;
    for (const mesh of display.trees.concat([display.raw])) {
        if (mesh) {
            mesh.setEnabled(visible);
        }
    }
}

function setSeed(value) {
    seed = Math.max(1, Math.round(value) || 1);
}

function setMargin(value) {
    margin = value;
    model.margin = value;
}

// A new scene. The Auto Demo keeps its count of runs from stage to stage.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
    }
    physicsViewer.dispose();
    arm.constraints.forEach(function (constraint) { constraint.dispose(); });
    arm.bodies.forEach(function (body) { body.probe.dispose(); });
    shapeBodies().forEach(function (aggregate) { aggregate.dispose(); });
    scene.dispose();
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
    scene = createScene();
    syncControls();
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('seed').value = seed;
    document.getElementById('margin').value = margin * 1000;
    document.getElementById('margin-value').textContent = (margin * 1000).toFixed(0) + ' mm';
    document.getElementById('shapes').checked = true;
    document.getElementById('tree').checked = treeVisible;
    document.getElementById('pause').textContent = 'Pause';
    setDemo(autoDemo);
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
    document.getElementById('seed').addEventListener('change', function (event) {
        setSeed(Number(event.target.value));
        event.target.value = seed;
    });
    document.getElementById('margin').addEventListener('input', function (event) {
        setMargin(Number(event.target.value) / 1000);
        document.getElementById('margin-value').textContent = (margin * 1000).toFixed(0) + ' mm';
    });
    document.getElementById('run').addEventListener('click', function () {
        if (task.state !== 'IDLE') {
            resetSimulation();
        }
        task.start(world().straight);
    });
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
    });
    document.getElementById('tree').addEventListener('change', function (event) {
        setTree(event.target.checked);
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
        seed = 1;
        margin = PlanningWorld.planning.margin;
        treeVisible = true;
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
