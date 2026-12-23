const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const GRAVITY = 9.81;
// Havok takes 0.021 of the gravity of its world from the speed of every slow
// body in a joint, until the body stands: a pendulum would stop as if its
// joint had friction. While a robot is fixed to the world, the world has a
// millionth of gravity and every link takes it a million times over, so the
// links weigh what they did. A free robot keeps the normal world, in which
// Havok lets it rest on the floor without creeping.
const GRAVITY_SCALE = 1e6;
// Contact friction of the floor, and of a shape whose link has no <mu1>.
const DEFAULT_FRICTION = 0.8;
// A robot with a free root link is set down this far above the floor.
const FLOOR_CLEARANCE = 0.002;
// Collision groups: the links of a robot touch the floor and not each other.
const GROUP_WORLD = 1;
const GROUP_ROBOT = 2;
// Joint servo of a revolute or prismatic joint: velocity command = command
// rate + gain * position error, executed by the Havok velocity motor with the
// effort of the joint as its limit.
const JOINT_GAIN = 6;
// A mimic joint takes over the commanded speed of the joint that it follows,
// corrected by the measured speed over this time (s). The measured speed
// alone would make light links shake each other: the motor of a finger pushes
// back on the knuckle whose speed it follows.
const MIMIC_SLIP_SECONDS = 0.1;
// The command follows its target as a critically damped second-order system
// (natural frequency in rad/s) inside the velocity limit of the joint. The
// acceleration limit is a multiple of that velocity per second.
const FOLLOW_RATE = 4;
const FOLLOW_ACCELERATION = 9;
// A continuous joint is speed controlled. Its speed command changes by this
// multiple of the velocity limit per second.
const SPIN_ACCELERATION = 4;
// Auto Demo eases every joint from its rest position into its motion. The
// time is long enough for the slowest joint to stay below its speed limit.
const DEMO_BLEND_SECONDS = 4;
const JOINT_COLORS = { revolute: '#257de0', prismatic: '#f47230', continuous: '#00b894' };
const DEFAULT_COLOR = [0.56, 0.64, 0.72, 1];
// A longer text is shown without syntax colours, to keep typing fluent.
const HIGHLIGHT_LIMIT = 300000;
// Ink: a link called "pen_tip" draws on a link called "paper" whose visual
// shape is a box. The pen starts to draw when its tip is no more than
// INK_TOUCH above the paper and stops when it is more than INK_LIFT above it.
const INK_TOUCH = 0.0015;
const INK_LIFT = 0.0025;
const INK_WIDTH = 0.005;
const INK_COLOR = '#1d3f8f';
// A new point of a line is stored when the tip has moved this far.
const INK_STEP = 0.0002;
const INK_PIXELS_PER_METER = 2000;
// Writing of the SCARA arm in the Auto Demo (see scara_writing.js): letters
// 0.20 m high, drawn at 0.12 m/s. The pen travels 25 mm above the paper and
// is commanded onto its surface while it draws. The elbow bends to the side
// of the text that is not written yet, so the arm does not hide the letters.
const WRITING = {
    height: 0.20, speed: 0.12, acceleration: 0.5, travelSpeed: 0.3, lift: 0.025, press: 0,
    penSeconds: 0.3, corner: 40 * DEG, approach: 2.5, elbow: -1, yaw: -Math.PI / 2,
    parkOffset: [-0.19, 0.27], parkLift: 0.06
};
// The finished text stays in view for this long before the next model.
const WRITING_HOLD_SECONDS = 2.5;
const MODEL_VERSION = '20261223a';
// Built-in models. `demo` holds the Auto Demo motion of each joint in URDF
// units: wave = [centre, amplitude, period in s] for a position, steps =
// [[time in s, speed]] for the speed of a continuous joint, write = a text
// for the pen of the SCARA arm. `view` replaces the automatic camera framing:
// target in the URDF frame, shortest distance, half the width that the view
// has to show, the angle of the camera around the vertical axis and, if
// given, its angle from the vertical.
const MODELS = [
    { key: 'arm', name: '6-axis arm', file: '../../../../assets/models/urdf/arm_6dof.urdf', seconds: 20,
        stage: '6-axis arm: six revolute joints; the tool is fixed to the last link',
        demo: {
            shoulder_pan: { wave: [0, 50 * DEG, 10] },
            shoulder_lift: { wave: [-15 * DEG, 20 * DEG, 8] },
            elbow: { wave: [40 * DEG, 25 * DEG, 7] },
            wrist_yaw: { wave: [0, 40 * DEG, 5.5] },
            wrist_pitch: { wave: [20 * DEG, 25 * DEG, 4.5] },
            wrist_roll: { wave: [0, 35 * DEG, 4] }
        } },
    // The time of this stage follows from the text; loadModels() fills it
    // in. The camera stands in front of the robot, where the text reads
    // upright.
    { key: 'scara', name: 'SCARA arm with a pen', file: '../../../../assets/models/urdf/scara.urdf', seconds: 0,
        stage: 'SCARA arm: writes "hello"; the prismatic joint lifts and lowers the pen',
        demo: { write: 'hello' },
        view: { target: [0.34, 0, 0.50], radius: 1.6, across: 0.62, alpha: 0.3, beta: 0.85 } },
    // The wheel speeds drive a figure of eight: one circle of 0.5 m radius to
    // the left, then one to the right, at 0.35 m/s.
    { key: 'cart', name: 'Cart', file: '../../../../assets/models/urdf/cart.urdf', seconds: 18,
        stage: 'Cart: a free root link, and continuous joints that drive the wheels',
        demo: {
            left_wheel_joint: { steps: [[0, 2.61], [9, 5.17]] },
            right_wheel_joint: { steps: [[0, 5.17], [9, 2.61]] }
        },
        // Seen from the front, the figure of eight lies across the view.
        view: { target: [0, 0, 0.15], radius: 3.0, across: 1.35, alpha: 0.35 } },
    // One joint is commanded; the others follow it through <mimic>.
    { key: 'gripper', name: 'Gripper with mimic joints', file: '../../../../assets/models/urdf/gripper.urdf', seconds: 12,
        stage: 'Gripper: one joint is driven, and four joints follow it through <mimic>',
        demo: { left_knuckle: { wave: [0.33, 0.5, 4] } },
        view: { target: [-0.02, 0, 0.57], radius: 1.05, across: 0.30, alpha: 0.5, beta: 1.2 } },
    // No joint has a motor: the pendulums swing from their start position.
    { key: 'pendulums', name: 'Pendulums with joint damping and friction', file: '../../../../assets/models/urdf/pendulums.urdf', seconds: 14,
        stage: 'Pendulums: <dynamics> gives one joint nothing, one damping and one friction',
        demo: {},
        view: { target: [0, 0, 0.48], radius: 1.9, across: 0.98, alpha: 0.12, beta: 1.4 } }
];
const DEFAULT_MODEL = 'arm';
const L = UrdfKinematics.leftHandedYUp;
let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let camera;
let shadow;
let physicsViewer;
let floor;
let robot = null;
// The model in the scene: the key of one of MODELS or 'custom', and its text.
let source = { key: DEFAULT_MODEL, text: '' };
// The last text that was typed or opened. It is kept across Reset.
let customText = null;
let fixRoot = false;
let physicsTicks = 0;
let autoDemo = false;
let paused = false;
let shapesVisible = true;
let demoIndex = 0;
let demoTicks = 0;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    document.getElementById('source-controls').disabled = true;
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

// A point and a rotation of the URDF frame (Z up, right-handed) in the
// Babylon.js frame (Y up, left-handed).
function toVector(point) {
    const p = L.point(point);
    return new BABYLON.Vector3(p[0], p[1], p[2]);
}

function toQuaternion(rotation) {
    const q = L.rotation(rotation);
    return new BABYLON.Quaternion(q[0], q[1], q[2], q[3]);
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

// A convex hull of points given in the frame of a shape, which lies at
// `center` with `rotation` in the frame of its body.
function hullShape(points, center, rotation, currentScene) {
    const positions = [];
    for (const point of points) {
        const placed = center.add(rotate(point, rotation));
        positions.push(placed.x, placed.y, placed.z);
    }
    const source = new BABYLON.Mesh('hull-source', currentScene);
    const data = new BABYLON.VertexData();
    data.positions = positions;
    data.indices = [0, 1, 2];
    data.applyToMesh(source);
    const shape = new BABYLON.PhysicsShapeConvexHull(source, currentScene);
    source.dispose();
    return shape;
}

// Collision shape of one <collision> element, in the frame of its body.
// Havok rounds the edges of a box or cylinder shape, and the physics viewer
// draws only the core of the shape, smaller by the radius of the edges on
// every side: 15 mm for a box and 5% of its smallest dimension for a
// cylinder. A convex hull has a radius of 1.5% of its smallest dimension, so
// boxes and cylinders are convex hulls here. A cylinder shape of Havok is a
// prism with 16 sides, and so is its hull.
function createShape(collision, currentScene) {
    const center = toVector(collision.transform.position);
    const rotation = toQuaternion(collision.transform.rotation);
    const geometry = collision.geometry;
    const points = [];
    let shape;
    if (geometry.type === 'box') {
        // The sizes along Y and Z swap with the axes.
        for (const x of [-0.5, 0.5]) {
            for (const y of [-0.5, 0.5]) {
                for (const z of [-0.5, 0.5]) {
                    points.push(new BABYLON.Vector3(x * geometry.size[0], y * geometry.size[2], z * geometry.size[1]));
                }
            }
        }
        shape = hullShape(points, center, rotation, currentScene);
    } else if (geometry.type === 'cylinder') {
        // A URDF cylinder lies along Z, which is Y here.
        for (let side = 0; side < 16; side++) {
            const x = geometry.radius * Math.cos(side * Math.PI / 8);
            const z = geometry.radius * Math.sin(side * Math.PI / 8);
            points.push(new BABYLON.Vector3(x, -geometry.length / 2, z), new BABYLON.Vector3(x, geometry.length / 2, z));
        }
        shape = hullShape(points, center, rotation, currentScene);
    } else {
        shape = new BABYLON.PhysicsShapeSphere(center, geometry.radius, currentScene);
    }
    shape.material = {
        friction: collision.friction === null ? DEFAULT_FRICTION : collision.friction,
        restitution: 0
    };
    shape.filterMembershipMask = GROUP_ROBOT;
    shape.filterCollideMask = GROUP_WORLD;
    return shape;
}

// Mesh of one <visual> element, as a child of the node of its body.
function createVisual(visual, name, parent, materials, currentScene) {
    const geometry = visual.geometry;
    let mesh;
    if (geometry.type === 'box') {
        mesh = BABYLON.MeshBuilder.CreateBox(name,
            { width: geometry.size[0], height: geometry.size[2], depth: geometry.size[1] }, currentScene);
    } else if (geometry.type === 'cylinder') {
        mesh = BABYLON.MeshBuilder.CreateCylinder(name,
            { diameter: 2 * geometry.radius, height: geometry.length, tessellation: 32 }, currentScene);
    } else {
        mesh = BABYLON.MeshBuilder.CreateSphere(name,
            { diameter: 2 * geometry.radius, segments: 16 }, currentScene);
    }
    mesh.parent = parent;
    mesh.position = toVector(visual.transform.position);
    mesh.rotationQuaternion = toQuaternion(visual.transform.rotation);
    const color = visual.color || DEFAULT_COLOR;
    const key = color.join(' ');
    if (!materials[key]) {
        materials[key] = new BABYLON.StandardMaterial('urdf-color ' + key, currentScene);
        materials[key].diffuseColor = new BABYLON.Color3(color[0], color[1], color[2]);
        materials[key].specularColor.set(0.2, 0.2, 0.2);
        materials[key].alpha = color[3];
    }
    mesh.material = materials[key];
    mesh.isPickable = false;
    shadow.addShadowCaster(mesh);
    return mesh;
}

// The X, Y and Z axes of a URDF frame as red, green and blue lines.
function createFrame(name, size, currentScene) {
    const axes = [
        { end: toVector([size, 0, 0]), color: '#e23b3b' },
        { end: toVector([0, size, 0]), color: '#29a65b' },
        { end: toVector([0, 0, size]), color: '#3276d2' }
    ];
    const frame = BABYLON.MeshBuilder.CreateLineSystem(name, {
        lines: axes.map(function (axis) { return [BABYLON.Vector3.Zero(), axis.end]; }),
        colors: axes.map(function (axis) {
            const color = BABYLON.Color4.FromColor3(BABYLON.Color3.FromHexString(axis.color), 1);
            return [color, color];
        })
    }, currentScene);
    frame.rotationQuaternion = BABYLON.Quaternion.Identity();
    frame.isPickable = false;
    return frame;
}

// The sheet that shows the ink: a transparent texture just above the paper.
// Returns null for a robot without the links "pen_tip" and "paper".
function createInk(description, model, bodies, links, currentScene) {
    const pen = links.find(function (link) { return link.name === 'pen_tip'; });
    const paper = description.linkByName.paper;
    const sheet = paper ? paper.visuals.find(function (visual) { return visual.geometry.type === 'box'; }) : null;
    if (!pen || !sheet) {
        return null;
    }
    const placed = model.linkBody.paper;
    const size = [sheet.geometry.size[0], sheet.geometry.size[1]];
    // Frame in the middle of the upper face of the paper, in its body.
    const top = UrdfKinematics.compose(
        UrdfKinematics.compose(placed.transform, UrdfKinematics.fromOrigin(sheet.origin)),
        { position: [0, 0, sheet.geometry.size[2] / 2], rotation: [0, 0, 0, 1] });
    const scale = Math.min(INK_PIXELS_PER_METER, 2048 / Math.max(size[0], size[1]));
    const texture = new BABYLON.DynamicTexture('ink-texture', {
        width: Math.max(2, Math.round(size[0] * scale)),
        height: Math.max(2, Math.round(size[1] * scale))
    }, currentScene, true);
    texture.hasAlpha = true;
    const look = new BABYLON.StandardMaterial('ink-material', currentScene);
    look.emissiveTexture = texture;
    look.opacityTexture = texture;
    look.disableLighting = true;
    look.zOffset = -2;
    const mesh = BABYLON.MeshBuilder.CreateGround('ink', { width: size[0], height: size[1] }, currentScene);
    mesh.parent = bodies[placed.body].node;
    mesh.position = toVector(UrdfKinematics.apply(top, [0, 0, 0.0004]));
    mesh.rotationQuaternion = toQuaternion(top.rotation);
    mesh.material = look;
    mesh.isPickable = false;
    const context = texture.getContext();
    context.strokeStyle = INK_COLOR;
    context.fillStyle = INK_COLOR;
    context.lineWidth = INK_WIDTH * scale;
    context.lineCap = 'round';
    context.lineJoin = 'round';
    // strokes: the lines on the paper as points [x, y] from its middle, in
    // the frame of the paper. drawn: the stroke and the point up to which
    // the texture shows them.
    return { pen: pen, paper: bodies[placed.body], position: toVector(top.position),
        rotation: toQuaternion(top.rotation), size: size, scale: scale, texture: texture, material: look,
        mesh: mesh, context: context, strokes: [], drawn: [0, 0], down: false, height: Infinity };
}

// Adds the position of the pen tip to the ink while it touches the paper.
function updateInk() {
    const ink = robot.ink;
    if (!ink) {
        return;
    }
    const pen = ink.pen.record.node;
    const sheet = ink.paper.node;
    const tip = pen.position.add(rotate(ink.pen.localPosition, pen.rotationQuaternion));
    const origin = sheet.position.add(rotate(ink.position, sheet.rotationQuaternion));
    // In the frame of the paper, x and z lie on it and y is the height.
    const local = rotate(tip.subtract(origin), sheet.rotationQuaternion.multiply(ink.rotation).conjugate());
    ink.height = local.y;
    const touching = Math.abs(local.x) <= ink.size[0] / 2 && Math.abs(local.z) <= ink.size[1] / 2 &&
        local.y > -0.01 && local.y <= (ink.down ? INK_LIFT : INK_TOUCH);
    if (touching) {
        if (!ink.down) {
            ink.strokes.push([]);
        }
        const stroke = ink.strokes[ink.strokes.length - 1];
        const last = stroke[stroke.length - 1];
        if (!last || Math.hypot(local.x - last[0], local.z - last[1]) >= INK_STEP) {
            stroke.push([local.x, local.z]);
        }
    }
    ink.down = touching;
}

// Draws the new points of the ink on the texture.
function drawInk() {
    const ink = robot.ink;
    if (!ink) {
        return;
    }
    const context = ink.context;
    const width = ink.size[0] * ink.scale;
    const height = ink.size[1] * ink.scale;
    // The texture runs along x of the paper, and from its top down along -y.
    const pixel = function (point) {
        return [(point[0] / ink.size[0] + 0.5) * width, (0.5 - point[1] / ink.size[1]) * height];
    };
    let changed = false;
    while (ink.drawn[0] < ink.strokes.length) {
        const stroke = ink.strokes[ink.drawn[0]];
        while (ink.drawn[1] < stroke.length) {
            const to = pixel(stroke[ink.drawn[1]]);
            context.beginPath();
            if (ink.drawn[1] === 0) {
                context.arc(to[0], to[1], context.lineWidth / 2, 0, 2 * Math.PI);
                context.fill();
            } else {
                const from = pixel(stroke[ink.drawn[1] - 1]);
                context.moveTo(from[0], from[1]);
                context.lineTo(to[0], to[1]);
                context.stroke();
            }
            ink.drawn[1]++;
            changed = true;
        }
        // The last stroke may still grow.
        if (ink.drawn[0] === ink.strokes.length - 1) {
            break;
        }
        ink.drawn = [ink.drawn[0] + 1, 0];
    }
    if (changed) {
        ink.texture.update();
    }
}

// Builds the bodies, shapes, meshes and constraints of a robot description.
function createRobot(description, currentScene) {
    const plugin = currentScene.getPhysicsEngine().getPhysicsPlugin();
    const model = UrdfBodies.build(description, { fixedBase: fixRoot });
    const rest = UrdfKinematics.restPositions(description);
    const poses = UrdfKinematics.forward(description, rest);
    const bounds = UrdfBodies.bounds(model, poses, false) || { min: [-0.2, -0.2, 0], max: [0.2, 0.2, 0.4] };
    const contact = UrdfBodies.bounds(model, poses, true);
    const fixed = model.bodies[0].fixed;
    // A free robot is set down on the floor on its lowest collision shape.
    const lift = fixed || !contact ? 0 : FLOOR_CLEARANCE - contact.min[2];
    const base = { position: [0, 0, lift], rotation: [0, 0, 0, 1] };
    const size = UrdfKinematics.length(UrdfKinematics.subtract(bounds.max, bounds.min));
    const materials = {};

    const bodies = model.bodies.map(function (body) {
        const pose = UrdfKinematics.compose(base, poses[body.name]);
        const node = new BABYLON.TransformNode('urdf-body ' + body.name, currentScene);
        node.position = toVector(pose.position);
        node.rotationQuaternion = toQuaternion(pose.rotation);
        const physicsBody = new BABYLON.PhysicsBody(node,
            body.fixed ? BABYLON.PhysicsMotionType.STATIC : BABYLON.PhysicsMotionType.DYNAMIC,
            false, currentScene);
        // One body holds the shapes of all links that are fixed together.
        const container = new BABYLON.PhysicsShapeContainer(currentScene);
        container.filterMembershipMask = GROUP_ROBOT;
        container.filterCollideMask = GROUP_WORLD;
        const shapes = body.collisions.map(function (collision) {
            const shape = createShape(collision, currentScene);
            container.addChild(shape);
            return shape;
        });
        physicsBody.shape = container;
        if (!body.fixed) {
            // Havok takes the principal moments of inertia for a mass of 1,
            // and the rotation from the principal axes to the body frame.
            const principal = UrdfBodies.principalAxes(L.tensor(body.inertia));
            physicsBody.setMassProperties({
                mass: body.mass,
                centerOfMass: toVector(body.centerOfMass),
                inertia: new BABYLON.Vector3(principal.moments[0] / body.mass,
                    principal.moments[1] / body.mass, principal.moments[2] / body.mass),
                inertiaOrientation: new BABYLON.Quaternion(principal.rotation[0], principal.rotation[1],
                    principal.rotation[2], principal.rotation[3])
            });
            physicsBody.setLinearDamping(0);
            physicsBody.setAngularDamping(0);
            physicsBody.setGravityFactor(fixed ? GRAVITY_SCALE : 1);
            plugin.setActivationControl(physicsBody, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
        }
        const meshes = body.visuals.map(function (visual, index) {
            return createVisual(visual, 'urdf-visual ' + visual.link + ' ' + index, node, materials, currentScene);
        });
        return { body: body, node: node, physicsBody: physicsBody, shapes: shapes.concat(container), meshes: meshes };
    });

    const A = BABYLON.PhysicsConstraintAxis;
    const constraints = [];
    const axes = [];
    const joints = model.joints.map(function (entry) {
        const spec = entry.joint;
        const parent = bodies[entry.parentBody];
        const child = bodies[entry.childBody];
        const prismatic = spec.type === 'prismatic';
        const framePosition = toVector(entry.frame.position);
        const frameRotation = toQuaternion(entry.frame.rotation);
        // Havok slides and turns in the positive sense about this axis. For a
        // rotation the mirror image of the frame reverses the axis.
        const along = prismatic ? L.point(spec.axis) : L.rotationAxis(spec.axis);
        const axis = new BABYLON.Vector3(along[0], along[1], along[2]);
        const perpendicular = BABYLON.Vector3.Cross(axis,
            Math.abs(axis.y) < 0.9 ? BABYLON.Axis.Y : BABYLON.Axis.X).normalize();
        const motorAxis = prismatic ? A.LINEAR_X : A.ANGULAR_X;
        const limits = [A.LINEAR_X, A.LINEAR_Y, A.LINEAR_Z, A.ANGULAR_X, A.ANGULAR_Y, A.ANGULAR_Z]
            .filter(function (candidate) { return candidate !== motorAxis; })
            .map(function (locked) { return { axis: locked, minLimit: 0, maxLimit: 0 }; });
        const lower = spec.limit ? spec.limit.lower : -Infinity;
        const upper = spec.limit ? spec.limit.upper : Infinity;
        // Havok keeps a range inside one turn. A wider range, and the open
        // range of a continuous joint, leave the axis free.
        const engineLimit = prismatic || (spec.type === 'revolute' && lower >= -Math.PI && upper <= Math.PI);
        if (engineLimit) {
            limits.push({ axis: motorAxis, minLimit: lower, maxLimit: upper });
        }
        // The frame of the child body is the joint frame after the joint
        // motion, so the joint sits at its origin.
        const frames = {
            pivotA: framePosition,
            pivotB: BABYLON.Vector3.Zero(),
            axisA: rotate(axis, frameRotation),
            axisB: axis,
            perpAxisA: rotate(perpendicular, frameRotation),
            perpAxisB: perpendicular,
            collision: false
        };
        const constraint = new BABYLON.Physics6DoFConstraint(frames, limits, currentScene);
        parent.physicsBody.addConstraint(child.physicsBody, constraint);
        const effort = spec.limit ? spec.limit.effort : 0;
        const speed = spec.limit ? spec.limit.velocity : 0;
        // A joint without effort or velocity has no motor and moves freely.
        const passive = !(effort > 0 && speed > 0);
        if (!passive) {
            constraint.setAxisMotorType(motorAxis, BABYLON.PhysicsConstraintMotorType.VELOCITY);
            constraint.setAxisMotorMaxForce(motorAxis, effort);
            constraint.setAxisMotorTarget(motorAxis, 0);
        }
        constraints.push(constraint);
        // Damping and friction act beside the motor of the joint, so they are
        // the motor of a second constraint, which leaves every axis free. It
        // holds the speed 0 with the torque that UrdfDynamics calculates. The
        // axis friction of Havok has no effect on an axis with a motor.
        const resistance = UrdfDynamics.create(model, entry);
        let brake = null;
        if (resistance) {
            brake = new BABYLON.Physics6DoFConstraint(frames, [], currentScene);
            parent.physicsBody.addConstraint(child.physicsBody, brake);
            brake.setAxisMotorType(motorAxis, BABYLON.PhysicsConstraintMotorType.VELOCITY);
            brake.setAxisMotorTarget(motorAxis, 0);
            brake.setAxisMotorMaxForce(motorAxis, resistance.friction);
            constraints.push(brake);
        }
        const reach = clamp(size * 0.07, 0.05, 0.4);
        const marker = BABYLON.MeshBuilder.CreateLines('urdf-axis ' + spec.name, {
            points: [rotate(axis, frameRotation).scale(-reach), rotate(axis, frameRotation).scale(reach)]
        }, currentScene);
        marker.color = BABYLON.Color3.FromHexString(JOINT_COLORS[spec.type]);
        marker.parent = parent.node;
        marker.position.copyFrom(framePosition);
        marker.isPickable = false;
        axes.push(marker);
        const position = rest[entry.name];
        return { name: spec.name, type: spec.type, spec: spec, parent: parent, child: child,
            framePosition: framePosition, frameRotation: frameRotation, axis: axis,
            constraint: constraint, motorAxis: motorAxis, passive: passive, engineLimit: engineLimit,
            brake: brake, resistance: resistance,
            // The joint that this one follows; set below. A joint without a
            // motor cannot follow.
            source: null, commanded: !passive && !spec.mimic,
            lower: lower, upper: upper, effort: effort, speed: speed,
            rest: position, position: position, velocity: 0, shownSpeed: 0, slip: 0,
            // A continuous joint is commanded by speed, the others by position.
            target: spec.type === 'continuous' ? 0 : position, targetRate: 0,
            command: position, commandRate: 0 };
    });
    for (const joint of joints) {
        if (joint.spec.mimic && !joint.passive) {
            joint.source = joints.find(function (entry) { return entry.name === joint.spec.mimic.joint; });
        }
    }

    const frameSize = clamp(size * 0.07, 0.05, 0.3);
    const links = description.links.map(function (link) {
        const placed = model.linkBody[link.name];
        return { name: link.name, record: bodies[placed.body],
            localPosition: toVector(placed.transform.position),
            localRotation: toQuaternion(placed.transform.rotation),
            frame: createFrame('urdf-frame ' + link.name, frameSize, currentScene) };
    });
    return { description: description, model: model, bodies: bodies, joints: joints, links: links,
        constraints: constraints, axes: axes, materials: materials, fixed: fixed,
        bounds: bounds, lift: lift, error: { position: 0, orientation: 0 },
        ink: createInk(description, model, bodies, links, currentScene), program: null };
}

function disposeRobot() {
    if (!robot) {
        return;
    }
    for (const record of robot.bodies) {
        physicsViewer.hideBody(record.physicsBody);
    }
    robot.constraints.forEach(function (constraint) { constraint.dispose(); });
    if (robot.ink) {
        robot.ink.mesh.dispose();
        robot.ink.material.dispose();
        robot.ink.texture.dispose();
    }
    for (const record of robot.bodies) {
        record.physicsBody.dispose();
        record.shapes.forEach(function (shape) { shape.dispose(); });
        // The visual meshes and the joint axes are children of the node.
        record.node.dispose();
    }
    robot.links.forEach(function (link) { link.frame.dispose(); });
    Object.keys(robot.materials).forEach(function (key) { robot.materials[key].dispose(); });
    robot = null;
}

function createScene() {
    const currentScene = new BABYLON.Scene(engine);
    currentScene.clearColor = new BABYLON.Color4(0.97, 0.98, 0.99, 1);
    currentScene.enablePhysics(new BABYLON.Vector3(0, -GRAVITY, 0), new BABYLON.HavokPlugin(false, havok));
    currentScene.getPhysicsEngine().setTimeStep(TIME_STEP);
    currentScene.getPhysicsEngine().setSubTimeStep(TIME_STEP * 1000);
    camera = new BABYLON.ArcRotateCamera('camera', -Math.PI / 2.5, Math.PI / 2.9,
        6, new BABYLON.Vector3(0, 1.3, 0), currentScene);
    camera.attachControl(canvas, true);
    camera.upperBetaLimit = Math.PI / 2.02;
    camera.wheelDeltaPercentage = 0.01;
    camera.minZ = 0.05;
    const hemi = new BABYLON.HemisphericLight('hemi', new BABYLON.Vector3(0, 1, 0), currentScene);
    hemi.intensity = 0.8;
    hemi.groundColor = new BABYLON.Color3(0.4, 0.4, 0.4);
    const sun = new BABYLON.DirectionalLight('sun', new BABYLON.Vector3(-0.6, -1, 0.4), currentScene);
    sun.position.set(3, 6, -4);
    sun.intensity = 0.8;
    shadow = new BABYLON.ShadowGenerator(1024, sun);
    shadow.useBlurExponentialShadowMap = true;
    shadow.blurKernel = 16;
    const ground = BABYLON.MeshBuilder.CreateBox('floor', { width: 12, height: 0.10, depth: 12 }, currentScene);
    ground.position.y = -0.05;
    ground.material = material('floor-material', '#636b76', currentScene);
    ground.receiveShadows = true;
    // A convex hull, as the shapes of the robots; see createShape.
    floor = new BABYLON.PhysicsAggregate(ground, BABYLON.PhysicsShapeType.CONVEX_HULL,
        { mass: 0, friction: DEFAULT_FRICTION, restitution: 0, mesh: ground }, currentScene);
    floor.shape.filterMembershipMask = GROUP_WORLD;
    floor.shape.filterCollideMask = GROUP_WORLD | GROUP_ROBOT;
    const lines = [];
    for (let i = -6; i <= 6; i++) {
        lines.push([new BABYLON.Vector3(i, 0.002, -6), new BABYLON.Vector3(i, 0.002, 6)]);
        lines.push([new BABYLON.Vector3(-6, 0.002, i), new BABYLON.Vector3(6, 0.002, i)]);
    }
    const grid = BABYLON.MeshBuilder.CreateLineSystem('grid-1m', { lines: lines }, currentScene);
    grid.color = BABYLON.Color3.FromHexString('#a3b1c2');
    grid.isPickable = false;
    physicsViewer = new BABYLON.Debug.PhysicsViewer(currentScene);
    robot = null;
    currentScene.onBeforePhysicsObservable.add(function () { control(TIME_STEP); });
    currentScene.onAfterPhysicsObservable.add(function () { measure(TIME_STEP); });
    currentScene.onAfterRenderObservable.add(updateReadouts);
    return currentScene;
}

// Gravity of the world for the robot in it and the Gravity switch; see
// GRAVITY_SCALE.
function applyGravity() {
    const on = document.getElementById('gravity').checked;
    scene.getPhysicsEngine().setGravity(new BABYLON.Vector3(0,
        on ? -GRAVITY / (robot && robot.fixed ? GRAVITY_SCALE : 1) : 0, 0));
}

// Points the camera at the robot from a distance that shows all of it.
function frameCamera() {
    const model = MODELS.find(function (entry) { return entry.key === source.key; });
    const lift = [0, 0, robot.lift];
    // Tangent of half the field of view, vertical and horizontal.
    const vertical = Math.tan(camera.fov / 2);
    const horizontal = vertical * engine.getAspectRatio(camera);
    if (model && model.view) {
        camera.setTarget(toVector(UrdfKinematics.add(model.view.target, lift)));
        camera.radius = Math.max(model.view.radius, model.view.across / horizontal);
    } else {
        const min = UrdfKinematics.add(robot.bounds.min, lift);
        const max = UrdfKinematics.add(robot.bounds.max, lift);
        const half = UrdfKinematics.length(UrdfKinematics.subtract(max, min)) / 2;
        camera.setTarget(toVector(UrdfKinematics.scale(UrdfKinematics.add(min, max), 0.5)));
        // Room around the bounding sphere for the joints to move, in the
        // narrower direction of the view.
        camera.radius = Math.max(1.3 * half / Math.sin(Math.atan(Math.min(vertical, horizontal))), 1);
    }
    camera.lowerRadiusLimit = camera.radius * 0.25;
    camera.upperRadiusLimit = camera.radius * 4;
    camera.alpha = model && model.view ? model.view.alpha : -Math.PI / 2.5;
    camera.beta = model && model.view && model.view.beta ? model.view.beta : Math.PI / 2.9;
}

// Position (rad or m) and speed of every joint, from the poses of the two
// bodies that it joins.
function measure(dt) {
    physicsTicks++;
    if (!robot) {
        return;
    }
    for (const joint of robot.joints) {
        const parent = joint.parent.node;
        const child = joint.child.node;
        const frame = parent.rotationQuaternion.multiply(joint.frameRotation);
        let position;
        if (joint.type === 'prismatic') {
            const origin = parent.position.add(rotate(joint.framePosition, parent.rotationQuaternion));
            position = BABYLON.Vector3.Dot(child.position.subtract(origin), rotate(joint.axis, frame));
        } else {
            const relative = frame.conjugate().multiply(child.rotationQuaternion);
            const angle = 2 * Math.atan2(relative.x * joint.axis.x + relative.y * joint.axis.y +
                relative.z * joint.axis.z, relative.w);
            // The rotation gives the angle inside one turn. Adding the
            // shortest step keeps the count of turns.
            const step = angle - joint.position;
            position = joint.position + Math.atan2(Math.sin(step), Math.cos(step));
        }
        joint.velocity = (position - joint.position) / dt;
        joint.position = position;
        // The speed of a Havok motor jitters from tick to tick. The readout
        // shows it smoothed over about 0.1 s.
        joint.shownSpeed += (joint.velocity - joint.shownSpeed) * Math.min(1, dt / 0.1);
        // How much faster or slower than its command the joint moves, smoothed.
        joint.slip += (joint.velocity - joint.commandRate - joint.slip) * Math.min(1, dt / MIMIC_SLIP_SECONDS);
    }
    updateInk();
}

// Moves the joint command toward its target without a jump in speed. The
// target rate is fed forward, so a smoothly moving target is followed
// without lag.
function followTarget(joint, dt) {
    const acceleration = clamp(
        FOLLOW_RATE * FOLLOW_RATE * (joint.target - joint.command) +
        2 * FOLLOW_RATE * (joint.targetRate - joint.commandRate),
        -FOLLOW_ACCELERATION * joint.speed, FOLLOW_ACCELERATION * joint.speed);
    joint.commandRate = clamp(joint.commandRate + acceleration * dt, -joint.speed, joint.speed);
    joint.command = clamp(joint.command + joint.commandRate * dt, joint.lower, joint.upper);
}

// Command of a mimic joint: it follows the measured position of its source,
// not the command of the source. So it also follows a source that a load
// holds back, or one that has no motor.
function followSource(joint) {
    const source = joint.source;
    const mimic = joint.spec.mimic;
    const rate = source.passive ? source.velocity : source.commandRate + source.slip;
    joint.command = UrdfKinematics.mimicPosition(joint.spec, source.position);
    // At a limit of its own range the joint stands.
    joint.commandRate = joint.command === mimic.multiplier * source.position + mimic.offset ? mimic.multiplier * rate : 0;
    joint.target = joint.command;
}

function updateMotors(dt) {
    for (const joint of robot.joints) {
        if (joint.brake) {
            joint.brake.setAxisMotorMaxForce(joint.motorAxis, UrdfDynamics.limit(joint.resistance, joint.velocity, dt));
        }
        if (joint.passive) {
            continue;
        }
        if (joint.source) {
            followSource(joint);
        } else if (joint.type === 'continuous') {
            joint.target = clamp(joint.target, -joint.speed, joint.speed);
            const change = SPIN_ACCELERATION * joint.speed * dt;
            joint.commandRate += clamp(joint.target - joint.commandRate, -change, change);
            joint.command += joint.commandRate * dt;
            joint.constraint.setAxisMotorTarget(joint.motorAxis, joint.commandRate);
            continue;
        } else {
            joint.target = clamp(joint.target, joint.lower, joint.upper);
            if (autoDemo) {
                // The target of the demo moves smoothly: it is the command.
                joint.command = joint.target;
                joint.commandRate = joint.targetRate;
            } else {
                followTarget(joint, dt);
            }
        }
        // Outer position loop; the Havok motor closes the velocity loop with
        // the effort of the joint.
        joint.constraint.setAxisMotorTarget(joint.motorAxis, clamp(
            joint.commandRate + JOINT_GAIN * (joint.command - joint.position),
            -joint.speed, joint.speed));
    }
}

// Target of a joint in the Auto Demo: a position and its rate for a wave, a
// speed for steps. A wave starts at the rest position of the joint and is
// blended in, so no joint has to jump.
function demoValue(motion, time, rest) {
    if (motion.wave) {
        const rate = 2 * Math.PI / motion.wave[2];
        const offset = motion.wave[0] + motion.wave[1] * Math.sin(rate * time) - rest;
        const x = clamp(time / DEMO_BLEND_SECONDS, 0, 1);
        const blend = x * x * x * (x * (6 * x - 15) + 10);
        const blendRate = 30 * x * x * (x - 1) * (x - 1) / DEMO_BLEND_SECONDS;
        return { value: rest + offset * blend,
            rate: motion.wave[1] * rate * Math.cos(rate * time) * blend + offset * blendRate };
    }
    let value = motion.steps[0][1];
    for (const step of motion.steps) {
        if (time >= step[0]) {
            value = step[1];
        }
    }
    return { value: value, rate: 0 };
}

// Auto Demo: moves the joints of the built-in model and goes on to the next
// model when its time is up.
function updateDemo() {
    if (demoTicks * TIME_STEP >= MODELS[demoIndex].seconds) {
        demoIndex = (demoIndex + 1) % MODELS.length;
        demoTicks = 0;
        showModel(MODELS[demoIndex].key);
    }
    const motions = MODELS[demoIndex].demo;
    const time = demoTicks * TIME_STEP;
    if (motions.write) {
        // The joint positions come from the path of the pen; their rates are
        // the change to the next tick.
        robot.program = robot.program || ScaraWriting.program(robot.description, motions.write, WRITING);
        const now = robot.program.joints(time);
        const next = robot.program.joints(time + TIME_STEP);
        for (const joint of robot.joints) {
            joint.target = now[joint.name];
            joint.targetRate = (next[joint.name] - now[joint.name]) / TIME_STEP;
        }
    } else {
        for (const joint of robot.joints) {
            if (motions[joint.name]) {
                const goal = demoValue(motions[joint.name], time, joint.rest);
                joint.target = goal.value;
                joint.targetRate = goal.rate;
            }
        }
    }
    demoTicks++;
}

function control(dt) {
    if (!robot) {
        return;
    }
    if (autoDemo) {
        updateDemo();
    }
    updateMotors(dt);
}

// Largest difference between the link poses that follow from the URDF and the
// measured joint positions (forward kinematics) and the link poses of the
// Havok bodies. The root link is the reference of both.
function kinematicsError() {
    const positions = {};
    for (const joint of robot.joints) {
        positions[joint.name] = joint.position;
    }
    const poses = UrdfKinematics.forward(robot.description, positions);
    const root = robot.bodies[0].node;
    const error = { position: 0, orientation: 0 };
    for (const link of robot.links) {
        const pose = poses[link.name];
        link.expectedPosition = root.position.add(rotate(toVector(pose.position), root.rotationQuaternion));
        link.expectedRotation = root.rotationQuaternion.multiply(toQuaternion(pose.rotation));
        const node = link.record.node;
        link.position = node.position.add(rotate(link.localPosition, node.rotationQuaternion));
        link.rotation = node.rotationQuaternion.multiply(link.localRotation);
        error.position = Math.max(error.position,
            BABYLON.Vector3.Distance(link.expectedPosition, link.position));
        error.orientation = Math.max(error.orientation, 2 * Math.acos(clamp(
            Math.abs(BABYLON.Quaternion.Dot(link.expectedRotation, link.rotation)), 0, 1)));
    }
    robot.error = error;
    return error;
}

// Joint values are shown in deg and deg/s, and in m and m/s for a prismatic
// joint. URDF stores rad and rad/s.
function formatPosition(joint, value) {
    return joint.type === 'prismatic' ? value.toFixed(3) + ' m' : (value / DEG).toFixed(1) + ' deg';
}

function formatSpeed(joint, value) {
    return joint.type === 'prismatic' ? value.toFixed(2) + ' m/s' : (value / DEG).toFixed(0) + ' deg/s';
}

function formatNumber(value) {
    return String(Number(value.toFixed(4)));
}

// Degrees to one decimal: URDF files round their radians.
function formatDegrees(radians) {
    return String(Number((radians / DEG).toFixed(1)));
}

// Slider step of 1, 2 or 5 times a power of ten, for about 400 steps or fewer.
function sliderStep(range) {
    const raw = Math.max(range, 1e-9) / 400;
    const decade = Math.pow(10, Math.floor(Math.log10(raw)));
    const factor = [1, 2, 5, 10].find(function (candidate) { return candidate * decade >= raw; });
    return Number((factor * decade).toPrecision(1));
}

function updateReadouts() {
    if (!robot) {
        return;
    }
    const error = kinematicsError();
    if (!Number.isFinite(error.position) || !Number.isFinite(error.orientation)) {
        reportError(new Error('Non-finite physics state. Reload the page to restart.'));
        return;
    }
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    text('position-error', (error.position * 1000).toFixed(2) + ' mm');
    text('orientation-error', (error.orientation / DEG).toFixed(2) + ' deg');
    robot.joints.forEach(function (joint, index) {
        const continuous = joint.type === 'continuous' && !joint.source;
        text('joint-' + index + '-current', continuous
            ? formatSpeed(joint, joint.shownSpeed) : formatPosition(joint, joint.position));
        if (joint.source) {
            text('joint-' + index + '-goal', formatPosition(joint, joint.command));
        } else if (joint.commanded) {
            text('joint-' + index + '-target-value', continuous
                ? formatSpeed(joint, joint.target) : formatPosition(joint, joint.target));
            if (autoDemo) {
                document.getElementById('joint-' + index + '-target').value =
                    joint.target / (joint.type === 'prismatic' ? 1 : DEG);
            }
        }
    });
    for (const link of robot.links) {
        link.frame.position.copyFrom(link.expectedPosition);
        link.frame.rotationQuaternion.copyFrom(link.expectedRotation);
    }
    drawInk();
    text('demo-stage', autoDemo ? MODELS[demoIndex].stage : 'Manual');
    text('time', (physicsTicks * TIME_STEP).toFixed(2) + ' s' + (paused ? ' (paused)' : ''));
}

function describeJoint(joint) {
    const parts = ['axis ' + joint.spec.axis.map(formatNumber).join(' ')];
    if (joint.type === 'continuous') {
        parts.push('no range');
    } else if (joint.type === 'prismatic') {
        parts.push(formatNumber(joint.lower) + ' to ' + formatNumber(joint.upper) + ' m');
    } else {
        parts.push(formatDegrees(joint.lower) + ' to ' + formatDegrees(joint.upper) + ' deg');
    }
    if (joint.passive) {
        parts.push('no motor');
    } else {
        parts.push(formatNumber(joint.effort) + (joint.type === 'prismatic' ? ' N' : ' N m'));
        parts.push(joint.type === 'prismatic' ? formatNumber(joint.speed) + ' m/s'
            : formatDegrees(joint.speed) + ' deg/s');
    }
    // These two keep the units of the URDF.
    const dynamics = joint.spec.dynamics;
    if (dynamics.damping > 0) {
        parts.push('damping ' + formatNumber(dynamics.damping) + (joint.type === 'prismatic' ? ' N s/m' : ' N m s/rad'));
    }
    if (dynamics.friction > 0) {
        parts.push('friction ' + formatNumber(dynamics.friction) + (joint.type === 'prismatic' ? ' N' : ' N m'));
    }
    return parts.join(' \u00b7 ');
}

// The rule of a mimic joint, with the numbers of the URDF: the offset is in
// rad or m, and so is the multiplier for each rad or m of the other joint.
function describeMimic(joint) {
    const mimic = joint.spec.mimic;
    return 'Follows ' + mimic.joint + ' \u00d7 ' + formatNumber(mimic.multiplier) + (mimic.offset === 0 ? ''
        : (mimic.offset < 0 ? ' \u2212 ' : ' + ') + formatNumber(Math.abs(mimic.offset)) +
            (joint.type === 'prismatic' ? ' m' : ' rad'));
}

function node(tag, properties, children) {
    const result = Object.assign(document.createElement(tag), properties || {});
    for (const child of children || []) {
        result.append(child);
    }
    return result;
}

// One block per movable joint: a target slider, or the rule of a mimic joint,
// the measured value and the values from the URDF. Names come from the URDF text, so they are set as
// text and never as HTML.
function buildPanel() {
    const container = document.getElementById('joints');
    container.textContent = '';
    robot.joints.forEach(function (joint, index) {
        const id = 'joint-' + index;
        const continuous = joint.type === 'continuous' && !joint.source;
        const swatch = node('i');
        swatch.style.background = JOINT_COLORS[joint.type];
        const section = node('section', { className: 'joint' }, [
            node('h3', {}, [swatch, joint.name, node('small', { textContent: joint.type })])
        ]);
        if (joint.source) {
            section.append(
                node('p', { id: id + '-mimic', className: 'spec', textContent: describeMimic(joint) }),
                node('div', { className: 'metric' },
                    [node('span', { textContent: 'Target' }), node('output', { id: id + '-goal' })]));
        } else if (joint.commanded) {
            const unit = joint.type === 'prismatic' ? 1 : DEG;
            const minimum = (continuous ? -joint.speed : joint.lower) / unit;
            const maximum = (continuous ? joint.speed : joint.upper) / unit;
            // The slider moves on multiples of its step, so that it can be
            // set to 0. Its ends may lie up to one step outside the range;
            // the target stays inside.
            const step = sliderStep(maximum - minimum);
            const slider = node('input', { id: id + '-target', type: 'range',
                min: Number((Math.floor(minimum / step + 1e-3) * step).toPrecision(12)),
                max: Number((Math.ceil(maximum / step - 1e-3) * step).toPrecision(12)),
                step: step, value: joint.target / unit });
            slider.addEventListener('input', function () {
                joint.target = clamp(Number(slider.value), minimum, maximum) * unit;
                joint.targetRate = 0;
            });
            section.append(
                node('label', { htmlFor: id + '-target' },
                    [continuous ? 'Target speed ' : 'Target ', node('output', { id: id + '-target-value' })]),
                slider);
        }
        section.append(
            node('div', { className: 'metric' },
                [node('span', { textContent: continuous ? 'Current speed' : 'Current' }),
                    node('output', { id: id + '-current' })]),
            node('p', { className: 'spec', textContent: describeJoint(joint) }));
        container.append(section);
    });
    if (!robot.joints.length) {
        container.append(node('p', { className: 'spec', textContent: 'This robot has no movable joint.' }));
    }

    const description = robot.description;
    const counts = {};
    for (const joint of description.joints) {
        counts[joint.type] = (counts[joint.type] || 0) + 1;
    }
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    text('robot-name', description.name);
    text('link-count', description.links.length + ' links, ' + robot.bodies.length +
        (robot.bodies.length === 1 ? ' rigid body' : ' rigid bodies'));
    text('joint-count', ['revolute', 'continuous', 'prismatic', 'fixed']
        .filter(function (type) { return counts[type]; })
        .map(function (type) { return counts[type] + ' ' + type; }).join(', ') || 'none');
    text('total-mass', robot.model.totalMass.toFixed(2) + ' kg');
    text('root-state', description.root + (robot.fixed ? ': fixed to the world' : ': free, on the floor'));
    const rows = document.getElementById('links');
    rows.textContent = '';
    for (const link of description.links) {
        const body = robot.model.linkBody[link.name].body;
        rows.append(node('tr', {}, [
            node('td', { textContent: link.name }),
            node('td', { textContent: link.inertial ? formatNumber(link.inertial.mass) : '\u2013' }),
            node('td', { textContent: String(body + 1) + (robot.bodies[body].body.fixed ? ' (fixed)' : '') })
        ]));
    }
    text('link-summary', 'Links (' + description.links.length + ')');
    // The world link fixes the robot by itself; the switch is for other roots.
    const fix = document.getElementById('fix-root');
    const anchored = description.root === 'world' || robot.model.bodies[0].mass === 0;
    fix.checked = robot.fixed;
    fix.disabled = autoDemo || anchored;
}

// Lists the errors and warnings of the parser. A message with a line selects
// that line in the editor.
function showMessages(result, loaded) {
    const list = document.getElementById('messages');
    list.textContent = '';
    const add = function (kind, label, entry) {
        const content = [node('strong', { textContent: label }),
            ' ' + (entry.line ? 'Line ' + entry.line + ': ' : '') + entry.message];
        const item = node('li', { className: kind });
        if (entry.line) {
            const button = node('button', { type: 'button', title: 'Show line ' + entry.line }, content);
            button.addEventListener('click', function () { selectLine(entry.line); });
            item.append(button);
        } else {
            item.append(node('span', {}, content));
        }
        list.append(item);
    };
    for (const entry of result.errors) {
        add('error', 'Error', entry);
    }
    for (const entry of result.warnings) {
        add('warning', 'Warning', entry);
    }
    if (loaded && !result.warnings.length) {
        add('ok', 'Loaded', { message: 'No errors or warnings.' });
    }
}

function selectLine(line) {
    const editor = document.getElementById('urdf');
    const lines = editor.value.split('\n');
    const start = lines.slice(0, line - 1).join('\n').length + (line > 1 ? 1 : 0);
    editor.focus();
    editor.setSelectionRange(start, start + (lines[line - 1] || '').length);
    const lineHeight = parseFloat(getComputedStyle(editor).lineHeight) || 17;
    editor.scrollTop = Math.max(0, (line - 4) * lineHeight);
    scrollEditor();
}

function setSourceStatus(text) {
    document.getElementById('source-status').textContent = text;
}

// Selects the model `key` in the list. The entry for the custom text appears
// with the first edit.
function selectModel(key) {
    const select = document.getElementById('model');
    if (key === 'custom' && !select.querySelector('option[value="custom"]')) {
        select.add(new Option('Custom (edited or opened)', 'custom'));
    }
    select.value = key;
}

// Colours the text of the editor. The coloured copy lies under the textarea,
// whose own text is transparent.
function paintEditor() {
    const editor = document.getElementById('urdf');
    const plain = editor.value.length > HIGHLIGHT_LIMIT;
    document.getElementById('editor').classList.toggle('plain', plain);
    document.querySelector('#urdf-colors code').innerHTML = plain ? '' : XmlHighlight.html(editor.value);
    scrollEditor();
}

// Moves the coloured copy with the scrolling of the textarea.
function scrollEditor() {
    const editor = document.getElementById('urdf');
    document.querySelector('#urdf-colors code').style.transform =
        'translate(' + (-editor.scrollLeft) + 'px, ' + (-editor.scrollTop) + 'px)';
}

// Shows `text` in the editor as the model `key`.
function showSource(key, text) {
    selectModel(key);
    document.getElementById('urdf').value = text;
    paintEditor();
}

// Parses `text` and builds its robot in place of the current one. With errors
// in the text, the current robot stays. The camera keeps its view when the
// same model is built again, unless `reframe` is set.
function loadSource(key, text, reframe) {
    const result = UrdfParser.parse(text);
    if (!result.robot) {
        showMessages(result, false);
        setSourceStatus('Not loaded: ' + result.errors.length +
            (result.errors.length === 1 ? ' error' : ' errors') +
            (robot ? '. The scene still shows "' + robot.description.name + '".' : '.'));
        return false;
    }
    const newModel = reframe || !robot || source.key !== key;
    disposeRobot();
    source = { key: key, text: text };
    robot = createRobot(result.robot, scene);
    applyGravity();
    buildPanel();
    if (newModel) {
        frameCamera();
    }
    setPhysicsShapes(shapesVisible);
    setFrames(document.getElementById('frames').checked);
    setAxes(document.getElementById('axes').checked);
    showMessages(result, true);
    setSourceStatus('Loaded "' + result.robot.name + '"' + (result.warnings.length
        ? ' with ' + result.warnings.length + (result.warnings.length === 1 ? ' warning.' : ' warnings.') : '.'));
    setControlsForDemo();
    updateReadouts();
    return true;
}

function modelText(key) {
    const model = MODELS.find(function (entry) { return entry.key === key; });
    return model ? model.text : customText || '';
}

// Puts a built-in model, or the custom text, into the editor and the scene.
function showModel(key) {
    fixRoot = false;
    const text = modelText(key);
    showSource(key, text);
    return loadSource(key, text, true);
}

function setControlsForDemo() {
    document.getElementById('model').disabled = autoDemo;
    document.getElementById('open').disabled = autoDemo;
    document.getElementById('load').disabled = autoDemo;
    document.getElementById('urdf').readOnly = autoDemo;
    document.getElementById('editor').classList.toggle('locked', autoDemo);
    document.getElementById('demo-hint').hidden = !autoDemo;
    if (!robot) {
        return;
    }
    const anchored = robot.description.root === 'world' || robot.model.bodies[0].mass === 0;
    document.getElementById('fix-root').disabled = autoDemo || anchored;
    robot.joints.forEach(function (joint, index) {
        const slider = document.getElementById('joint-' + index + '-target');
        if (slider) {
            slider.disabled = autoDemo;
        }
    });
}

function setDemo(enabled) {
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    if (enabled) {
        // The demo starts over with the first model.
        demoIndex = 0;
        demoTicks = 0;
        showModel(MODELS[0].key);
    } else if (robot) {
        // The joints stop where their commands are.
        for (const joint of robot.joints) {
            joint.target = joint.type === 'continuous' ? 0 : joint.command;
            joint.targetRate = 0;
        }
        robot.joints.forEach(function (joint, index) {
            const slider = document.getElementById('joint-' + index + '-target');
            if (slider) {
                slider.value = joint.target / (joint.type === 'prismatic' ? 1 : DEG);
            }
        });
    }
    setControlsForDemo();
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
    measure(TIME_STEP);
    updateReadouts();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    const bodies = [floor.body].concat(robot ? robot.bodies.map(function (record) { return record.physicsBody; }) : []);
    for (const body of bodies) {
        if (visible) {
            physicsViewer.showBody(body);
        } else {
            physicsViewer.hideBody(body);
        }
    }
}

function setFrames(visible) {
    if (robot) {
        robot.links.forEach(function (link) { link.frame.setEnabled(visible); });
    }
}

function setAxes(visible) {
    if (robot) {
        robot.axes.forEach(function (axis) { axis.setEnabled(visible); });
    }
}

function resetSimulation() {
    disposeRobot();
    physicsViewer.dispose();
    floor.dispose();
    scene.dispose();
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    scene = createScene();
    syncControls();
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    document.getElementById('frames').checked = true;
    document.getElementById('axes').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    shapesVisible = true;
    setDemo(true);
    updateReadouts();
}

function setupControls() {
    const select = document.getElementById('model');
    for (const model of MODELS) {
        select.add(new Option(model.name, model.key));
    }
    select.addEventListener('change', function () { showModel(select.value); });
    const editor = document.getElementById('urdf');
    editor.addEventListener('input', function () {
        // Typed text is kept as the custom model, loaded or not.
        customText = editor.value;
        selectModel('custom');
        paintEditor();
        setSourceStatus('Edited. Press Load to build this robot.');
    });
    editor.addEventListener('scroll', scrollEditor);
    document.getElementById('load').addEventListener('click', function () {
        if (select.value === 'custom') {
            customText = editor.value;
        }
        loadSource(select.value, editor.value);
    });
    const file = document.getElementById('file');
    document.getElementById('open').addEventListener('click', function () { file.click(); });
    file.addEventListener('change', function () {
        if (!file.files.length) {
            return;
        }
        file.files[0].text().then(function (text) {
            customText = text;
            fixRoot = false;
            showSource('custom', text);
            loadSource('custom', text, true);
            file.value = '';
        }).catch(reportError);
    });
    document.getElementById('fix-root').addEventListener('change', function (event) {
        fixRoot = event.target.checked;
        loadSource(source.key, source.text);
    });
    document.getElementById('gravity').addEventListener('change', applyGravity);
    document.getElementById('demo').addEventListener('change', function (event) { setDemo(event.target.checked); });
    document.getElementById('frames').addEventListener('change', function (event) { setFrames(event.target.checked); });
    document.getElementById('axes').addEventListener('change', function (event) { setAxes(event.target.checked); });
    document.getElementById('shapes').addEventListener('change', function (event) { setPhysicsShapes(event.target.checked); });
    document.getElementById('pause').addEventListener('click', function () { setPaused(!paused); });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', resetSimulation);
    syncControls();
}

async function loadModels() {
    await Promise.all(MODELS.map(async function (model) {
        const response = await fetch(model.file + '?v=' + MODEL_VERSION);
        if (!response.ok) {
            throw new Error('Could not load ' + model.file + ' (HTTP ' + response.status + ').');
        }
        model.text = (await response.text()).replace(/\r\n/g, '\n');
    }));
    // The stage of a model that writes lasts as long as its text takes.
    for (const model of MODELS) {
        if (model.demo.write) {
            const program = ScaraWriting.program(UrdfParser.parse(model.text).robot, model.demo.write, WRITING);
            model.seconds = Math.ceil(program.duration + WRITING_HOLD_SECONDS);
        }
    }
}

async function init() {
    engine = await createEngine();
    engine.renderEvenInBackground = false;
    havok = await HavokPhysics({ locateFile: RoboticsCdn.havokFile });
    await loadModels();
    scene = createScene();
    setupControls();
    document.getElementById('controls').disabled = false;
    document.getElementById('source-controls').disabled = false;
    engine.runRenderLoop(function () { scene.render(); });
    new ResizeObserver(function () { engine.resize(); }).observe(canvas);
    window.addEventListener('resize', function () { engine.resize(); });
}

init().catch(reportError);
