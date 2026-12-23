import * as pc from 'playcanvas';
import {
    AMMO_URLS, PLAYCANVAS_VERSION, FixedStepLoop, alignFromY, configurePhysics,
    createApp, destroyEntity, destroyMaterial, loadAmmo, material, sliderForceLimit
} from '../ammo-common.js?v=20261202b';

const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const GRAVITY = 9.81;
const DEFAULT_FRICTION = 0.8;
const FLOOR_CLEARANCE = 0.002;
const GROUP_WORLD = 16;
const GROUP_ROBOT = 32;
const JOINT_GAIN = 12;
// The motor and the resistance of a joint work against each other, and the
// solver needs these rounds to find the balance.
const SOLVER_ITERATIONS = 120;
// A mimic joint takes over the commanded speed of the joint that it follows,
// corrected by the measured speed over this time (s).
const MIMIC_SLIP_SECONDS = 0.1;
const FOLLOW_RATE = 4;
const FOLLOW_ACCELERATION = 9;
const SPIN_ACCELERATION = 4;
const DEMO_BLEND_SECONDS = 4;
const JOINT_COLORS = {
    revolute: '#257de0',
    prismatic: '#f47230',
    continuous: '#00b894'
};
const DEFAULT_COLOR = [0.56, 0.64, 0.72, 1];
const HIGHLIGHT_LIMIT = 300000;
const INK_TOUCH = 0.0015;
const INK_LIFT = 0.0025;
const INK_WIDTH = 0.005;
const INK_COLOR = '#1d3f8f';
const INK_STEP = 0.0002;
const INK_PIXELS_PER_METER = 2000;
const WRITING = {
    height: 0.20, speed: 0.12, acceleration: 0.5,
    travelSpeed: 0.3, lift: 0.025, press: 0,
    penSeconds: 0.3, corner: 40 * DEG, approach: 2.5,
    elbow: -1, yaw: -Math.PI / 2,
    parkOffset: [-0.19, 0.27], parkLift: 0.06
};
const WRITING_HOLD_SECONDS = 2.5;
const MODEL_VERSION = '20261223a';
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
    { key: 'scara', name: 'SCARA arm with a pen', file: '../../../../assets/models/urdf/scara.urdf', seconds: 0,
        stage: 'SCARA arm: writes "hello"; the prismatic joint lifts and lowers the pen',
        demo: { write: 'hello' },
        view: {
            target: [0.34, 0, 0.50], radius: 1.6, across: 0.62,
            alpha: 0.3, beta: 0.85
        } },
    { key: 'cart', name: 'Cart', file: '../../../../assets/models/urdf/cart.urdf', seconds: 18,
        stage: 'Cart: a free root link, and continuous joints that drive the wheels',
        demo: {
            left_wheel_joint: { steps: [[0, 2.61], [9, 5.17]] },
            right_wheel_joint: { steps: [[0, 5.17], [9, 2.61]] }
        },
        view: {
            target: [0, 0, 0.15], radius: 3.0,
            across: 1.35, alpha: 0.35
        } },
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
const canvas = document.getElementById('c');
let app;
let device;
let camera;
let orbitCamera;
let floor;
let floorOverlay;
let robot = null;
let source = { key: DEFAULT_MODEL, text: '' };
let customText = null;
let fixRoot = false;
let physicsTicks = 0;
let autoDemo = false;
let paused = false;
let shapesVisible = true;
let demoIndex = 0;
let demoTicks = 0;
let loop;
let manualMode = false;
let resizeObserver;
const materials = {};

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent =
        'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    document.getElementById('source-controls').disabled = true;
    if (loop) {
        loop.stop();
    }
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

function scenePoint(point) {
    if (point instanceof pc.Vec3) {
        return point.clone();
    }
    return new pc.Vec3(point[0], point[2], -point[1]);
}

function urdfPoint(point) {
    return [point.x, -point.z, point.y];
}

function sceneRotation(rotation) {
    return new pc.Quat(
        rotation[0], rotation[2], -rotation[1], rotation[3]).normalize();
}

function sceneTensor(tensor) {
    return [
        [tensor[0][0], tensor[0][2], -tensor[0][1]],
        [tensor[2][0], tensor[2][2], -tensor[2][1]],
        [-tensor[1][0], -tensor[1][2], tensor[1][1]]
    ];
}

function rotate(vector, rotation) {
    return rotation.clone().transformVector(vector);
}

function unitQuaternion(value) {
    const q = value.clone ? value.clone() : new pc.Quat(
        value.x, value.y, value.z, value.w);
    return q.normalize();
}

function quaternionBetween(from, to) {
    const a = from.clone().normalize();
    const b = to.clone().normalize();
    const axis = new pc.Vec3().cross(a, b);
    if (axis.lengthSq() < 1e-12) {
        return new pc.Quat().setFromAxisAngle(
            pc.Vec3.UP, a.dot(b) < 0 ? 180 : 0);
    }
    axis.normalize();
    return new pc.Quat().setFromAxisAngle(
        axis, Math.acos(clamp(a.dot(b), -1, 1)) * 180 / Math.PI);
}

function alignX(direction) {
    return quaternionBetween(pc.Vec3.RIGHT, direction);
}

function createMaterials() {
    materials.floor = material(device, '#8c96a3');
    materials.grid = material(device, '#a3b1c2');
    materials.shape = material(device, '#ffffff', { wireframe: true });
    materials.inkLine = material(device, INK_COLOR);
    for (const entry of Object.entries(JOINT_COLORS)) {
        materials['joint-' + entry[0]] = material(device, entry[1]);
    }
}

function addRender(root, name, type, scale, position, look, rotation) {
    const entity = new pc.Entity(name);
    entity.addComponent('render', { type: type, material: look });
    entity.setLocalScale(scale);
    entity.setPosition(position);
    if (rotation) {
        entity.setRotation(rotation);
    }
    entity.render.castShadows = true;
    entity.render.receiveShadows = true;
    root.addChild(entity);
    return entity;
}

function setupOrbitCamera(target, radius) {
    let yaw = 18;
    let elevation = 25;
    let distance = radius;
    let dragging = false;
    let previousX = 0;
    let previousY = 0;
    const update = function () {
        const azimuth = yaw * DEG;
        const pitch = elevation * DEG;
        camera.setPosition(
            target.x + distance * Math.sin(azimuth) * Math.cos(pitch),
            target.y + distance * Math.sin(pitch),
            target.z + distance * Math.cos(azimuth) * Math.cos(pitch));
        camera.lookAt(target);
    };
    canvas.addEventListener('pointerdown', function (event) {
        dragging = true;
        previousX = event.clientX;
        previousY = event.clientY;
        canvas.setPointerCapture(event.pointerId);
    });
    canvas.addEventListener('pointermove', function (event) {
        if (!dragging) {
            return;
        }
        yaw -= (event.clientX - previousX) * 0.35;
        elevation = clamp(
            elevation + (event.clientY - previousY) * 0.2, 0, 85);
        previousX = event.clientX;
        previousY = event.clientY;
        update();
    });
    canvas.addEventListener('pointerup', function () { dragging = false; });
    canvas.addEventListener('pointercancel', function () { dragging = false; });
    canvas.addEventListener('wheel', function (event) {
        event.preventDefault();
        distance = clamp(distance * Math.exp(event.deltaY * 0.001), 0.25, 30);
        update();
    }, { passive: false });
    update();
    return {
        frame: function (focus, amount, alpha, beta) {
            target.copy(focus);
            distance = amount;
            // alpha counts from the x axis as in Babylon.js, yaw from the z axis.
            yaw = alpha === undefined ? yaw : 90 + alpha / DEG;
            elevation = beta === undefined ? elevation : 90 - beta / DEG;
            update();
        },
        reset: function () {
            yaw = 18;
            elevation = 25;
            distance = 6;
            update();
        }
    };
}

function createStage() {
    app.scene.ambientLight = new pc.Color(0.45, 0.45, 0.45);
    const light = new pc.Entity('sun');
    light.addComponent('light', {
        type: 'directional',
        color: new pc.Color(1, 1, 1),
        intensity: 0.95,
        castShadows: true,
        shadowBias: 0.2,
        shadowDistance: 16,
        normalOffsetBias: 0.03,
        shadowResolution: 1024
    });
    light.setEulerAngles(45, 30, 0);
    app.root.addChild(light);
    camera = new pc.Entity('camera');
    camera.addComponent('camera', {
        clearColor: new pc.Color(0.97, 0.98, 0.99, 1),
        farClip: 100
    });
    app.root.addChild(camera);
    orbitCamera = setupOrbitCamera(new pc.Vec3(0, 1.3, 0), 6);
    floor = new pc.Entity('floor');
    floor.setPosition(0, -0.05, 0);
    floor.setLocalScale(12, 0.1, 12);
    floor.addComponent('render', { type: 'box', material: materials.floor });
    floor.addComponent('collision', {
        type: 'box',
        halfExtents: new pc.Vec3(6, 0.05, 6)
    });
    floor.addComponent('rigidbody', {
        type: 'static',
        mass: 0,
        friction: DEFAULT_FRICTION,
        restitution: 0
    });
    floor.rigidbody.group = GROUP_WORLD;
    floor.rigidbody.mask = GROUP_WORLD | GROUP_ROBOT;
    floor.render.castShadows = false;
    floor.render.receiveShadows = true;
    app.root.addChild(floor);
    floorOverlay = addRender(app.root, 'floor-shape', 'box',
        new pc.Vec3(12, 0.10, 12),
        new pc.Vec3(0, -0.05, 0), materials.shape);
    floorOverlay.render.renderStyle = pc.RENDERSTYLE_WIREFRAME;
    floorOverlay.render.castShadows = false;
    floorOverlay.render.receiveShadows = false;
    const grid = new pc.Entity('grid');
    for (let index = -6; index <= 6; index++) {
        addRender(grid, 'grid-x-' + index, 'box',
            new pc.Vec3(0.008, 0.004, 12),
            new pc.Vec3(index, 0.002, 0), materials.grid);
        addRender(grid, 'grid-z-' + index, 'box',
            new pc.Vec3(12, 0.004, 0.008),
            new pc.Vec3(0, 0.002, index), materials.grid);
    }
    app.root.addChild(grid);
}

function bodyLocalTransform(frame, transform) {
    const position = frame.inverse.transformVector(
        scenePoint(transform.position).sub(frame.center));
    const rotation = frame.inverse.clone().mul(sceneRotation(transform.rotation));
    return { position: position, rotation: rotation };
}

function visualEntity(visual, name, parent, cache, frame) {
    const geometry = visual.geometry;
    const size = geometry.type === 'box'
        ? new pc.Vec3(geometry.size[0], geometry.size[2], geometry.size[1])
        : geometry.type === 'cylinder'
            ? new pc.Vec3(geometry.radius * 2, geometry.length, geometry.radius * 2)
            : new pc.Vec3(geometry.radius * 2, geometry.radius * 2, geometry.radius * 2);
    const type = geometry.type === 'box' ? 'box'
        : geometry.type === 'cylinder' ? 'cylinder' : 'sphere';
    const color = visual.color || DEFAULT_COLOR;
    const key = color.join(' ');
    if (!cache[key]) {
        const hex = '#' + color.slice(0, 3).map(function (value) {
            return Math.round(clamp(value, 0, 1) * 255)
                .toString(16).padStart(2, '0');
        }).join('');
        cache[key] = material(device, hex, { opacity: color[3] });
    }
    const local = bodyLocalTransform(frame, visual.transform);
    const entity = addRender(parent, name, type, size,
        local.position, cache[key], local.rotation);
    return entity;
}

function collisionEntity(collision, index, parent, overlays, frame) {
    const geometry = collision.geometry;
    const entity = new pc.Entity('urdf-collision-' + index);
    const local = bodyLocalTransform(frame, collision.transform);
    entity.setPosition(local.position);
    entity.setRotation(local.rotation);
    let type;
    let scale;
    if (geometry.type === 'box') {
        type = 'box';
        scale = new pc.Vec3(
            geometry.size[0], geometry.size[2], geometry.size[1]);
        entity.addComponent('collision', {
            type: 'box',
            halfExtents: scale.clone().mulScalar(0.5)
        });
    } else if (geometry.type === 'cylinder') {
        type = 'cylinder';
        scale = new pc.Vec3(
            geometry.radius * 2, geometry.length, geometry.radius * 2);
        entity.addComponent('collision', {
            type: 'cylinder',
            radius: geometry.radius,
            height: geometry.length,
            axis: 1
        });
    } else {
        type = 'sphere';
        scale = new pc.Vec3(
            geometry.radius * 2, geometry.radius * 2, geometry.radius * 2);
        entity.addComponent('collision', {
            type: 'sphere',
            radius: geometry.radius
        });
    }
    parent.addChild(entity);
    entity.addComponent('render', {
        type: type, material: materials.shape
    });
    entity.render.renderStyle = pc.RENDERSTYLE_WIREFRAME;
    entity.setLocalScale(scale);
    entity.render.castShadows = false;
    entity.render.receiveShadows = false;
    entity.render.enabled = shapesVisible;
    overlays.push(entity);
    return entity;
}

function createFrame(name, position, rotation, size, parent) {
    const frame = new pc.Entity(name);
    frame.setPosition(position);
    frame.setRotation(rotation);
    parent.addChild(frame);
    const specs = [
        [new pc.Vec3(size, 0, 0), '#e23b3b'],
        [new pc.Vec3(0, 0, -size), '#29a65b'],
        [new pc.Vec3(0, size, 0), '#3276d2']
    ];
    for (let index = 0; index < specs.length; index++) {
        const direction = specs[index][0];
        const look = material(device, specs[index][1]);
        const entity = addRender(frame, name + '-axis-' + index, 'cylinder',
            new pc.Vec3(0.008, size, 0.008),
            direction.clone().mulScalar(0.5), look,
            alignFromY(direction));
        entity.render.castShadows = false;
        frame['_axisMaterial' + index] = look;
    }
    return frame;
}

function destroyFrame(frame) {
    for (let index = 0; index < 3; index++) {
        destroyMaterial(frame['_axisMaterial' + index]);
    }
    destroyEntity(frame);
}

function bodyWorldPose(body, poses, base) {
    const pose = UrdfKinematics.compose(base, poses[body.name]);
    return {
        position: scenePoint(pose.position),
        rotation: sceneRotation(pose.rotation)
    };
}

function createInk(description, model, bodies) {
    const penLink = description.linkByName.pen_tip;
    const paperLink = description.linkByName.paper;
    const sheet = paperLink && paperLink.visuals.find(function (visual) {
        return visual.geometry.type === 'box';
    });
    if (!penLink || !sheet) {
        return null;
    }
    const penPlaced = model.linkBody.pen_tip;
    const paperPlaced = model.linkBody.paper;
    const top = UrdfKinematics.compose(
        UrdfKinematics.compose(
            paperPlaced.transform, UrdfKinematics.fromOrigin(sheet.origin)),
        { position: [0, 0, sheet.geometry.size[2] / 2], rotation: [0, 0, 0, 1] });
    const size = [sheet.geometry.size[0], sheet.geometry.size[1]];
    const scale = Math.min(
        INK_PIXELS_PER_METER, 2048 / Math.max(size[0], size[1]));
    const drawing = document.createElement('canvas');
    drawing.width = Math.max(2, Math.round(size[0] * scale));
    drawing.height = Math.max(2, Math.round(size[1] * scale));
    const texture = new pc.Texture(device, {
        width: drawing.width,
        height: drawing.height,
        format: pc.PIXELFORMAT_RGBA8,
        mipmaps: false,
        name: 'urdf-ink'
    });
    texture.setSource(drawing);
    texture.minFilter = pc.FILTER_LINEAR;
    texture.magFilter = pc.FILTER_LINEAR;
    texture.addressU = pc.ADDRESS_CLAMP_TO_EDGE;
    texture.addressV = pc.ADDRESS_CLAMP_TO_EDGE;
    const look = material(device, '#ffffff', { opacity: 1 });
    look.diffuseMap = texture;
    look.opacityMap = texture;
    look.opacityMapChannel = 'a';
    look.depthWrite = false;
    look.cull = pc.CULLFACE_NONE;
    look.update();
    const holder = new pc.Entity('ink');
    const raisedTop = {
        position: UrdfKinematics.apply(top, [0, 0, 0.0004]),
        rotation: top.rotation
    };
    const holderFrame = bodyLocalTransform(bodies[paperPlaced.body].frame, raisedTop);
    const paperFrame = bodyLocalTransform(bodies[paperPlaced.body].frame, top);
    holder.setPosition(holderFrame.position);
    holder.setRotation(holderFrame.rotation);
    const plane = addRender(holder, 'ink-plane', 'plane',
        new pc.Vec3(size[0], 1, size[1]), pc.Vec3.ZERO, look);
    plane.render.castShadows = false;
    plane.render.receiveShadows = false;
    bodies[paperPlaced.body].node.addChild(holder);
    const context = drawing.getContext('2d');
    context.strokeStyle = INK_COLOR;
    context.fillStyle = INK_COLOR;
    context.lineWidth = INK_WIDTH * scale;
    context.lineCap = 'round';
    context.lineJoin = 'round';
    return {
        pen: {
            record: bodies[penPlaced.body],
            localPosition: bodyLocalTransform(
                bodies[penPlaced.body].frame, penPlaced.transform).position
        },
        paper: bodies[paperPlaced.body],
        position: paperFrame.position,
        rotation: paperFrame.rotation,
        size: size,
        scale: scale,
        drawing: drawing,
        texture: texture,
        material: look,
        context: context,
        strokes: [],
        drawn: [0, 0],
        down: false,
        height: Infinity
    };
}

function updateInk() {
    const ink = robot.ink;
    if (!ink) {
        return;
    }
    const pen = ink.pen.record.node;
    const paper = ink.paper.node;
    const tip = pen.getPosition().add(
        pen.getRotation().transformVector(
            ink.pen.localPosition));
    const origin = paper.getPosition().add(
        paper.getRotation().transformVector(ink.position));
    const sheetRotation = paper.getRotation().clone().mul(ink.rotation);
    const inverse = sheetRotation.clone().invert();
    const local = inverse.transformVector(tip.clone().sub(origin));
    ink.height = local.y;
    const touching = Math.abs(local.x) <= ink.size[0] / 2 &&
        Math.abs(local.z) <= ink.size[1] / 2 &&
        local.y > -0.01 &&
        local.y <= (ink.down ? INK_LIFT : INK_TOUCH);
    if (touching) {
        if (!ink.down) {
            ink.strokes.push([]);
        }
        const stroke = ink.strokes[ink.strokes.length - 1];
        const last = stroke[stroke.length - 1];
        if (!last || Math.hypot(
            local.x - last[0], -local.z - last[1]) >= INK_STEP) {
            stroke.push([local.x, -local.z]);
        }
    }
    ink.down = touching;
}

function drawInk() {
    const ink = robot.ink;
    if (!ink) {
        return;
    }
    const context = ink.context;
    const width = ink.size[0] * ink.scale;
    const height = ink.size[1] * ink.scale;
    const pixel = function (point) {
        return [
            (point[0] / ink.size[0] + 0.5) * width,
            (0.5 - point[1] / ink.size[1]) * height
        ];
    };
    let changed = false;
    while (ink.drawn[0] < ink.strokes.length) {
        const stroke = ink.strokes[ink.drawn[0]];
        while (ink.drawn[1] < stroke.length) {
            const to = pixel(stroke[ink.drawn[1]]);
            context.beginPath();
            if (ink.drawn[1] === 0) {
                context.arc(
                    to[0], to[1], context.lineWidth / 2, 0, 2 * Math.PI);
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
        if (ink.drawn[0] === ink.strokes.length - 1) {
            break;
        }
        ink.drawn = [ink.drawn[0] + 1, 0];
    }
    if (changed) {
        ink.texture.setSource(ink.drawing);
    }
}

function createRobot(description) {
    const model = UrdfBodies.build(description, { fixedBase: fixRoot });
    const rest = UrdfKinematics.restPositions(description);
    const poses = UrdfKinematics.forward(description, rest);
    const bounds = UrdfBodies.bounds(model, poses, false) ||
        { min: [-0.2, -0.2, 0], max: [0.2, 0.2, 0.4] };
    const contact = UrdfBodies.bounds(model, poses, true);
    const fixed = model.bodies[0].fixed;
    const lift = fixed || !contact ? 0 : FLOOR_CLEARANCE - contact.min[2];
    const base = {
        position: [0, 0, lift],
        rotation: [0, 0, 0, 1]
    };
    const size = UrdfKinematics.length(
        UrdfKinematics.subtract(bounds.max, bounds.min));
    const root = new pc.Entity('urdf-robot');
    app.root.addChild(root);
    const visualMaterials = {};
    const overlays = [];
    const bodies = [];
    for (const body of model.bodies) {
        const worldPose = bodyWorldPose(body, poses, base);
        const principal = body.fixed
            ? { moments: [0, 0, 0], rotation: [0, 0, 0, 1] }
            : UrdfBodies.principalAxes(sceneTensor(body.inertia));
        const principalRotation = new pc.Quat(
            principal.rotation[0], principal.rotation[1],
            principal.rotation[2], principal.rotation[3]).normalize();
        const frame = {
            center: body.fixed ? new pc.Vec3() : scenePoint(body.centerOfMass),
            rotation: principalRotation,
            inverse: principalRotation.clone().invert()
        };
        const node = new pc.Entity('urdf-body-' + body.name);
        node.setPosition(worldPose.position.clone().add(
            worldPose.rotation.clone().transformVector(frame.center)));
        node.setRotation(worldPose.rotation.clone().mul(principalRotation));
        node.addComponent('collision', { type: 'compound' });
        const visuals = body.visuals.map(function (visual, index) {
            return visualEntity(
                visual, 'urdf-visual-' + visual.link + '-' + index,
                node, visualMaterials, frame);
        });
        body.collisions.forEach(function (collision, index) {
            collisionEntity(collision, index, node, overlays, frame);
        });
        if (!body.collisions.length) {
            const shape = new pc.Entity('urdf-mass-collision');
            shape.addComponent('collision', {
                type: 'sphere', radius: 0.001
            });
            node.addChild(shape);
        }
        root.addChild(node);
        node.addComponent('rigidbody', {
            type: body.fixed ? 'static' : 'dynamic',
            mass: body.fixed ? 0 : Math.max(body.mass, 0.0001),
            friction: DEFAULT_FRICTION,
            restitution: 0,
            linearDamping: 0,
            angularDamping: 0
        });
        node.rigidbody.group = GROUP_ROBOT;
        node.rigidbody.mask = GROUP_WORLD;
        node.rigidbody.linearDamping = 0;
        node.rigidbody.angularDamping = 0;
        const visualRecords = visuals;
        const frictionValues = body.collisions.map(function (collision) {
            return collision.friction === null
                ? DEFAULT_FRICTION : collision.friction;
        });
        node.rigidbody.friction = frictionValues.length
            ? frictionValues.reduce(function (sum, value) {
                return sum + value;
            }, 0) / frictionValues.length : DEFAULT_FRICTION;
        if (!body.fixed) {
            const inertia = new Ammo.btVector3(
                principal.moments[0], principal.moments[1], principal.moments[2]);
            node.rigidbody.body.setMassProps(body.mass, inertia);
            node.rigidbody.body.updateInertiaTensor();
            Ammo.destroy(inertia);
        }
        bodies.push({
            body: body, node: node, physics: node,
            visuals: visualRecords, frame: frame,
            principalInertia: principal.moments.slice()
        });
    }
    const axes = [];
    const joints = model.joints.map(function (entry) {
        const spec = entry.joint;
        const parent = bodies[entry.parentBody];
        const child = bodies[entry.childBody];
        const parentPose = UrdfKinematics.compose(
            base, poses[parent.body.name]);
        const jointPose = UrdfKinematics.compose(
            parentPose, entry.frame);
        const pivot = scenePoint(jointPose.position);
        const frameRotation = sceneRotation(jointPose.rotation);
        const axis = frameRotation.transformVector(scenePoint(spec.axis));
        const motorAxis = spec.type === 'prismatic'
            ? axis.clone().mulScalar(-1) : axis;
        const jointEntity = new pc.Entity('urdf-joint-' + spec.name);
        jointEntity.setPosition(pivot);
        jointEntity.setRotation(alignX(motorAxis));
        root.addChild(jointEntity);
        const prismatic = spec.type === 'prismatic';
        const lower = spec.limit ? spec.limit.lower : -Infinity;
        const upper = spec.limit ? spec.limit.upper : Infinity;
        const effort = spec.limit ? spec.limit.effort : 0;
        const speed = spec.limit ? spec.limit.velocity : 0;
        const passive = !(effort > 0 && speed > 0);
        const position = rest[entry.name];
        const limited = prismatic ||
            spec.type === 'revolute' && lower >= -Math.PI && upper <= Math.PI;
        jointEntity.addComponent('joint', {
            type: prismatic ? pc.JOINTTYPE_SLIDER : pc.JOINTTYPE_HINGE,
            entityA: child.node,
            entityB: parent.node,
            enableCollision: false,
            enableLimits: limited,
            limits: limited
                ? new pc.Vec2(
                    (lower - position) * (prismatic ? 1 : 1 / DEG),
                    (upper - position) * (prismatic ? 1 : 1 / DEG))
                : new pc.Vec2(0, 0),
            motorSpeed: 0,
            maxMotorForce: passive ? 0 : motorLimit(spec.type, effort)
        });
        // Damping and friction act beside the motor of the joint, so they are
        // the motor of a second constraint in the same place. It holds the
        // speed 0 with the torque that UrdfDynamics calculates.
        const resistance = UrdfDynamics.create(model, entry);
        let brake = null;
        if (resistance) {
            brake = new pc.Entity('urdf-brake-' + spec.name);
            brake.setPosition(pivot);
            brake.setRotation(alignX(motorAxis));
            root.addChild(brake);
            brake.addComponent('joint', {
                type: prismatic ? pc.JOINTTYPE_SLIDER : pc.JOINTTYPE_HINGE,
                entityA: child.node,
                entityB: parent.node,
                enableCollision: false,
                enableLimits: false,
                motorSpeed: 0,
                maxMotorForce: motorLimit(spec.type, resistance.friction)
            });
        }
        const reach = clamp(size * 0.07, 0.05, 0.4);
        const localPivot = parent.node.getRotation().clone().invert()
            .transformVector(pivot.clone().sub(parent.node.getPosition()));
        const localAxis = parent.node.getRotation().clone().invert()
            .transformVector(axis);
        const marker = addRender(parent.node,
            'urdf-axis-' + spec.name, 'cylinder',
            new pc.Vec3(0.012, reach * 2, 0.012),
            localPivot, materials['joint-' + spec.type],
            alignFromY(localAxis));
        marker.render.castShadows = false;
        marker.render.receiveShadows = false;
        axes.push(marker);
        return {
            name: spec.name,
            type: spec.type,
            spec: spec,
            entity: jointEntity,
            parent: parent,
            child: child,
            passive: passive,
            engineLimit: limited,
            localAxis: localAxis,
            brake: brake,
            resistance: resistance,
            // The joint that this one follows; set below. A joint without a
            // motor cannot follow.
            source: null,
            commanded: !passive && !spec.mimic,
            lower: lower,
            upper: upper,
            effort: effort,
            speed: speed,
            rest: position,
            position: position,
            velocity: 0,
            shownSpeed: 0,
            slip: 0,
            target: spec.type === 'continuous' ? 0 : position,
            targetRate: 0,
            command: position,
            commandRate: 0
        };
    });
    for (const joint of joints) {
        if (joint.spec.mimic && !joint.passive) {
            joint.source = joints.find(function (entry) { return entry.name === joint.spec.mimic.joint; });
        }
    }
    const frameSize = clamp(size * 0.07, 0.05, 0.3);
    const frames = [];
    const links = description.links.map(function (link) {
        const placed = model.linkBody[link.name];
        const body = bodies[placed.body];
        const local = bodyLocalTransform(body.frame, placed.transform);
        const frame = createFrame('urdf-frame-' + link.name,
            local.position, local.rotation, frameSize, body.node);
        frames.push(frame);
        return {
            name: link.name,
            record: body,
            localPosition: local.position,
            localRotation: local.rotation,
            frame: frame
        };
    });
    const result = {
        description: description,
        model: model,
        root: root,
        bodies: bodies,
        joints: joints,
        links: links,
        axes: axes,
        frames: frames,
        overlays: overlays,
        materials: visualMaterials,
        fixed: fixed,
        bounds: bounds,
        lift: lift,
        error: { position: 0, orientation: 0 },
        ink: null,
        program: null
    };
    result.ink = createInk(description, model, bodies);
    return result;
}

function disposeRobot() {
    if (!robot) {
        return;
    }
    if (robot.ink) {
        destroyMaterial(robot.ink.material);
        robot.ink.texture.destroy();
    }
    for (const frame of robot.frames) {
        for (let index = 0; index < 3; index++) {
            destroyMaterial(frame['_axisMaterial' + index]);
        }
    }
    destroyEntity(robot.root);
    for (const value of Object.values(robot.materials)) {
        destroyMaterial(value);
    }
    robot = null;
}

function frameCamera() {
    const model = MODELS.find(function (entry) {
        return entry.key === source.key;
    });
    const lift = [0, 0, robot.lift];
    const aspect = Math.max(canvas.clientWidth / Math.max(canvas.clientHeight, 1), 0.1);
    const vertical = Math.tan(camera.camera.fov * 0.5 * DEG);
    const horizontal = vertical * aspect;
    let target;
    let radius;
    if (model && model.view) {
        target = scenePoint(UrdfKinematics.add(model.view.target, lift));
        radius = Math.max(model.view.radius, model.view.across / horizontal);
    } else {
        const min = UrdfKinematics.add(robot.bounds.min, lift);
        const max = UrdfKinematics.add(robot.bounds.max, lift);
        const half = UrdfKinematics.length(
            UrdfKinematics.subtract(max, min)) / 2;
        target = scenePoint(UrdfKinematics.scale(
            UrdfKinematics.add(min, max), 0.5));
        radius = Math.max(
            1.3 * half / Math.sin(Math.atan(Math.min(vertical, horizontal))),
            1);
    }
    const alpha = model && model.view
        ? model.view.alpha : -Math.PI / 2.5;
    const beta = model && model.view && model.view.beta
        ? model.view.beta : Math.PI / 2.9;
    orbitCamera.frame(target, radius, alpha, beta);
}

// Speed (m/s) of a prismatic joint, from the velocities of its two bodies.
function slideSpeed(joint) {
    const parent = joint.parent.node;
    const child = joint.child.node;
    const carried = new pc.Vec3().cross(parent.rigidbody.angularVelocity,
        child.getPosition().clone().sub(parent.getPosition()));
    return child.rigidbody.linearVelocity.clone()
        .sub(parent.rigidbody.linearVelocity).sub(carried)
        .dot(parent.getRotation().transformVector(joint.localAxis));
}

function jointPosition(joint, dt) {
    const constraint = joint.entity.joint.constraint;
    if (!constraint) {
        return joint.position;
    }
    if (joint.type === 'prismatic') {
        // Bullet works out the position of a slider at the start of a step,
        // so the way of this step is missing. (The angle of a hinge is
        // up to date.) One step late, a strong damper would swing.
        return joint.rest +
            (typeof constraint.getLinearPos === 'function'
                ? constraint.getLinearPos() + slideSpeed(joint) * dt : 0);
    }
    return joint.rest +
        (typeof constraint.getHingeAngle === 'function'
            ? constraint.getHingeAngle() : 0);
}

function measure(dt) {
    physicsTicks++;
    if (!robot) {
        return;
    }
    for (const joint of robot.joints) {
        let position = jointPosition(joint, dt);
        if (joint.type !== 'prismatic') {
            const step = position - joint.position;
            position = joint.position +
                Math.atan2(Math.sin(step), Math.cos(step));
        }
        joint.velocity = (position - joint.position) / dt;
        joint.position = position;
        joint.shownSpeed += (joint.velocity - joint.shownSpeed) *
            Math.min(1, dt / 0.1);
        // How much faster or slower than its command the joint moves, smoothed.
        joint.slip += (joint.velocity - joint.commandRate - joint.slip) * Math.min(1, dt / MIMIC_SLIP_SECONDS);
    }
    updateInk();
}

function followTarget(joint, dt) {
    const acceleration = clamp(
        FOLLOW_RATE * FOLLOW_RATE * (joint.target - joint.command) +
        2 * FOLLOW_RATE * (joint.targetRate - joint.commandRate),
        -FOLLOW_ACCELERATION * joint.speed,
        FOLLOW_ACCELERATION * joint.speed);
    joint.commandRate = clamp(
        joint.commandRate + acceleration * dt,
        -joint.speed, joint.speed);
    joint.command = clamp(
        joint.command + joint.commandRate * dt,
        joint.lower, joint.upper);
}

// The effort of a joint as the limit of its motor. PlayCanvas scales the
// torque of a hinge by the step itself. It hands the force of a slider to
// Bullet as it is, where it acts as F / step^2, so a prismatic joint needs
// its effort scaled: the 60 N of the SCARA stroke pushed with up to 3.5 MN.
function motorLimit(type, effort) {
    return type === 'prismatic' ? sliderForceLimit(effort, TIME_STEP) : effort;
}

// Command of a mimic joint: it follows the measured position of its source,
// not the command of the source. So it also follows a source that a load
// holds back, or one that has no motor. The speed is the commanded speed of
// the source, corrected by its measured speed (see measure).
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
    if (!robot) {
        return;
    }
    for (const joint of robot.joints) {
        if (joint.brake) {
            joint.brake.joint.maxMotorForce = motorLimit(
                joint.type, UrdfDynamics.limit(joint.resistance, joint.velocity, dt));
        }
        if (joint.passive) {
            joint.entity.joint.maxMotorForce = 0;
            continue;
        }
        if (joint.source) {
            followSource(joint);
        } else if (joint.type === 'continuous') {
            joint.target = clamp(joint.target, -joint.speed, joint.speed);
            const change = SPIN_ACCELERATION * joint.speed * dt;
            joint.commandRate += clamp(
                joint.target - joint.commandRate, -change, change);
            joint.command += joint.commandRate * dt;
            joint.entity.joint.motorSpeed = joint.commandRate / DEG;
            joint.entity.joint.maxMotorForce = joint.effort;
            continue;
        } else {
            joint.target = clamp(joint.target, joint.lower, joint.upper);
            if (autoDemo) {
                joint.command = joint.target;
                joint.commandRate = joint.targetRate;
            } else {
                followTarget(joint, dt);
            }
        }
        const velocity = clamp(
            joint.commandRate +
            JOINT_GAIN * (joint.command - joint.position),
            -joint.speed, joint.speed);
        joint.entity.joint.motorSpeed = joint.type === 'prismatic'
            ? velocity : velocity / DEG;
        joint.entity.joint.maxMotorForce = motorLimit(joint.type, joint.effort);
    }
}

function demoValue(motion, time, rest) {
    if (motion.wave) {
        const rate = 2 * Math.PI / motion.wave[2];
        const offset = motion.wave[0] +
            motion.wave[1] * Math.sin(rate * time) - rest;
        const x = clamp(time / DEMO_BLEND_SECONDS, 0, 1);
        const blend = x * x * x * (x * (6 * x - 15) + 10);
        const blendRate = 30 * x * x *
            (x - 1) * (x - 1) / DEMO_BLEND_SECONDS;
        return {
            value: rest + offset * blend,
            rate: motion.wave[1] * rate * Math.cos(rate * time) *
                blend + offset * blendRate
        };
    }
    let value = motion.steps[0][1];
    for (const step of motion.steps) {
        if (time >= step[0]) {
            value = step[1];
        }
    }
    return { value: value, rate: 0 };
}

function updateDemo() {
    if (demoTicks * TIME_STEP >= MODELS[demoIndex].seconds) {
        demoIndex = (demoIndex + 1) % MODELS.length;
        demoTicks = 0;
        showModel(MODELS[demoIndex].key);
    }
    const motions = MODELS[demoIndex].demo;
    const time = demoTicks * TIME_STEP;
    if (motions.write) {
        robot.program = robot.program ||
            ScaraWriting.program(robot.description, motions.write, WRITING);
        const now = robot.program.joints(time);
        const next = robot.program.joints(time + TIME_STEP);
        for (const joint of robot.joints) {
            joint.target = now[joint.name];
            joint.targetRate =
                (next[joint.name] - now[joint.name]) / TIME_STEP;
        }
    } else {
        for (const joint of robot.joints) {
            if (motions[joint.name]) {
                const goal = demoValue(
                    motions[joint.name], time, joint.rest);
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

function kinematicsError() {
    if (!robot) {
        return { position: 0, orientation: 0 };
    }
    const positions = {};
    for (const joint of robot.joints) {
        positions[joint.name] = joint.position;
    }
    const poses = UrdfKinematics.forward(robot.description, positions);
    const rootLink = robot.links.find(function (link) {
        return link.name === robot.description.root;
    });
    const rootNodeRotation = unitQuaternion(rootLink.record.node.getRotation());
    const rootPosition = rootLink.record.node.getPosition().clone().add(
        rootNodeRotation.clone().transformVector(rootLink.localPosition));
    const rootRotation = unitQuaternion(
        rootNodeRotation.clone().mul(rootLink.localRotation));
    const error = { position: 0, orientation: 0 };
    for (const link of robot.links) {
        const pose = poses[link.name];
        link.expectedPosition = rootPosition.clone().add(
            rootRotation.clone().transformVector(scenePoint(pose.position)));
        link.expectedRotation = unitQuaternion(
            rootRotation.clone().mul(sceneRotation(pose.rotation)));
        const node = link.record.node;
        const nodeRotation = unitQuaternion(node.getRotation());
        link.position = node.getPosition().clone().add(
            nodeRotation.clone().transformVector(link.localPosition));
        link.rotation = unitQuaternion(
            nodeRotation.clone().mul(link.localRotation));
        error.position = Math.max(
            error.position, link.expectedPosition.distance(link.position));
        const dot = clamp(Math.abs(
            link.expectedRotation.dot(link.rotation)), 0, 1);
        error.orientation = Math.max(error.orientation, 2 * Math.acos(dot));
    }
    robot.error = error;
    return error;
}

function formatPosition(joint, value) {
    return joint.type === 'prismatic'
        ? value.toFixed(3) + ' m'
        : (value / DEG).toFixed(1) + ' deg';
}

function formatSpeed(joint, value) {
    return joint.type === 'prismatic'
        ? value.toFixed(2) + ' m/s'
        : (value / DEG).toFixed(0) + ' deg/s';
}

function formatNumber(value) {
    return String(Number(value.toFixed(4)));
}

function formatDegrees(radians) {
    return String(Number((radians / DEG).toFixed(1)));
}

function sliderStep(range) {
    const raw = Math.max(range, 1e-9) / 400;
    const decade = Math.pow(10, Math.floor(Math.log10(raw)));
    const factor = [1, 2, 5, 10].find(function (candidate) {
        return candidate * decade >= raw;
    });
    return Number((factor * decade).toPrecision(1));
}

function updateReadouts() {
    if (!robot) {
        return;
    }
    const error = kinematicsError();
    if (!Number.isFinite(error.position) ||
        !Number.isFinite(error.orientation)) {
        reportError(new Error(
            'Non-finite physics state. Reload the page to restart.'));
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
            ? formatSpeed(joint, joint.shownSpeed)
            : formatPosition(joint, joint.position));
        if (joint.source) {
            text('joint-' + index + '-goal', formatPosition(joint, joint.command));
        } else if (joint.commanded) {
            text('joint-' + index + '-target-value', continuous
                ? formatSpeed(joint, joint.target)
                : formatPosition(joint, joint.target));
            if (autoDemo) {
                document.getElementById('joint-' + index + '-target').value =
                    joint.target / (joint.type === 'prismatic' ? 1 : DEG);
            }
        }
    });
    drawInk();
    text('demo-stage', autoDemo ? MODELS[demoIndex].stage : 'Manual');
    text('time', (physicsTicks * TIME_STEP).toFixed(2) + ' s' +
        (paused ? ' (paused)' : ''));
}

function describeJoint(joint) {
    const parts = ['axis ' + joint.spec.axis.map(formatNumber).join(' ')];
    if (joint.type === 'continuous') {
        parts.push('no range');
    } else if (joint.type === 'prismatic') {
        parts.push(formatNumber(joint.lower) + ' to ' +
            formatNumber(joint.upper) + ' m');
    } else {
        parts.push(formatDegrees(joint.lower) + ' to ' +
            formatDegrees(joint.upper) + ' deg');
    }
    if (joint.passive) {
        parts.push('no motor');
    } else {
        parts.push(formatNumber(joint.effort) +
            (joint.type === 'prismatic' ? ' N' : ' N m'));
        parts.push(joint.type === 'prismatic'
            ? formatNumber(joint.speed) + ' m/s'
            : formatDegrees(joint.speed) + ' deg/s');
    }
    // These two keep the units of the URDF.
    const dynamics = joint.spec.dynamics;
    if (dynamics.damping > 0) {
        parts.push('damping ' + formatNumber(dynamics.damping) +
            (joint.type === 'prismatic' ? ' N s/m' : ' N m s/rad'));
    }
    if (dynamics.friction > 0) {
        parts.push('friction ' + formatNumber(dynamics.friction) +
            (joint.type === 'prismatic' ? ' N' : ' N m'));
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
    const result = Object.assign(
        document.createElement(tag), properties || {});
    for (const child of children || []) {
        result.append(child);
    }
    return result;
}

function buildPanel() {
    const container = document.getElementById('joints');
    container.textContent = '';
    robot.joints.forEach(function (joint, index) {
        const id = 'joint-' + index;
        const continuous = joint.type === 'continuous' && !joint.source;
        const swatch = node('i');
        swatch.style.background = JOINT_COLORS[joint.type];
        const section = node('section', { className: 'joint' }, [
            node('h3', {}, [
                swatch,
                joint.name,
                node('small', { textContent: joint.type })
            ])
        ]);
        if (joint.source) {
            section.append(
                node('p', { id: id + '-mimic', className: 'spec', textContent: describeMimic(joint) }),
                node('div', { className: 'metric' },
                    [node('span', { textContent: 'Target' }), node('output', { id: id + '-goal' })]));
        } else if (joint.commanded) {
            const unitScale = joint.type === 'prismatic' ? 1 : DEG;
            const minimum = (continuous ? -joint.speed : joint.lower) / unitScale;
            const maximum = (continuous ? joint.speed : joint.upper) / unitScale;
            const step = sliderStep(maximum - minimum);
            const slider = node('input', {
                id: id + '-target',
                type: 'range',
                min: Number((Math.floor(minimum / step + 1e-3) * step).toPrecision(12)),
                max: Number((Math.ceil(maximum / step - 1e-3) * step).toPrecision(12)),
                step: step,
                value: joint.target / unitScale
            });
            slider.addEventListener('input', function () {
                joint.target = clamp(
                    Number(slider.value), minimum, maximum) * unitScale;
                joint.targetRate = 0;
            });
            section.append(
                node('label', { htmlFor: id + '-target' }, [
                    continuous ? 'Target speed ' : 'Target ',
                    node('output', { id: id + '-target-value' })
                ]),
                slider);
        }
        section.append(
            node('div', { className: 'metric' }, [
                node('span', {
                    textContent: continuous ? 'Current speed' : 'Current'
                }),
                node('output', { id: id + '-current' })
            ]),
            node('p', {
                className: 'spec', textContent: describeJoint(joint)
            }));
        container.append(section);
    });
    if (!robot.joints.length) {
        container.append(node('p', {
            className: 'spec',
            textContent: 'This robot has no movable joint.'
        }));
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
    text('link-count', description.links.length + ' links, ' +
        robot.bodies.length +
        (robot.bodies.length === 1 ? ' rigid body' : ' rigid bodies'));
    text('joint-count', ['revolute', 'continuous', 'prismatic', 'fixed']
        .filter(function (type) { return counts[type]; })
        .map(function (type) { return counts[type] + ' ' + type; })
        .join(', ') || 'none');
    text('total-mass', robot.model.totalMass.toFixed(2) + ' kg');
    text('root-state', description.root +
        (robot.fixed ? ': fixed to the world' : ': free, on the floor'));
    const rows = document.getElementById('links');
    rows.textContent = '';
    for (const link of description.links) {
        const body = robot.model.linkBody[link.name].body;
        rows.append(node('tr', {}, [
            node('td', { textContent: link.name }),
            node('td', {
                textContent: link.inertial
                    ? formatNumber(link.inertial.mass) : '–'
            }),
            node('td', {
                textContent: String(body + 1) +
                    (robot.bodies[body].body.fixed ? ' (fixed)' : '')
            })
        ]));
    }
    text('link-summary', 'Links (' + description.links.length + ')');
    const fix = document.getElementById('fix-root');
    const anchored = description.root === 'world' ||
        robot.model.bodies[0].mass === 0;
    fix.checked = robot.fixed;
    fix.disabled = autoDemo || anchored;
}

function showMessages(result, loaded) {
    const list = document.getElementById('messages');
    list.textContent = '';
    const add = function (kind, label, entry) {
        const content = [
            node('strong', { textContent: label }),
            ' ' + (entry.line ? 'Line ' + entry.line + ': ' : '') +
            entry.message
        ];
        const item = node('li', { className: kind });
        if (entry.line) {
            const button = node('button', {
                type: 'button',
                title: 'Show line ' + entry.line
            }, content);
            button.addEventListener('click', function () {
                selectLine(entry.line);
            });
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
        add('ok', 'Loaded', {
            message: 'No errors or warnings.'
        });
    }
}

function selectLine(line) {
    const editor = document.getElementById('urdf');
    const lines = editor.value.split('\n');
    const start = lines.slice(0, line - 1).join('\n').length +
        (line > 1 ? 1 : 0);
    editor.focus();
    editor.setSelectionRange(
        start, start + (lines[line - 1] || '').length);
    const lineHeight = parseFloat(getComputedStyle(editor).lineHeight) || 17;
    editor.scrollTop = Math.max(0, (line - 4) * lineHeight);
    scrollEditor();
}

function setSourceStatus(text) {
    document.getElementById('source-status').textContent = text;
}

function selectModel(key) {
    const select = document.getElementById('model');
    if (key === 'custom' &&
        !select.querySelector('option[value="custom"]')) {
        select.add(new Option('Custom (edited or opened)', 'custom'));
    }
    select.value = key;
}

function paintEditor() {
    const editor = document.getElementById('urdf');
    const plain = editor.value.length > HIGHLIGHT_LIMIT;
    document.getElementById('editor').classList.toggle('plain', plain);
    document.querySelector('#urdf-colors code').innerHTML = plain
        ? '' : XmlHighlight.html(editor.value);
    scrollEditor();
}

function scrollEditor() {
    const editor = document.getElementById('urdf');
    document.querySelector('#urdf-colors code').style.transform =
        'translate(' + (-editor.scrollLeft) + 'px, ' +
        (-editor.scrollTop) + 'px)';
}

function showSource(key, text) {
    selectModel(key);
    document.getElementById('urdf').value = text;
    paintEditor();
}

function loadSource(key, text, reframe) {
    const result = UrdfParser.parse(text);
    if (!result.robot) {
        showMessages(result, false);
        setSourceStatus('Not loaded: ' + result.errors.length +
            (result.errors.length === 1 ? ' error' : ' errors') +
            (robot ? '. The scene still shows "' +
                robot.description.name + '".' : '.'));
        return false;
    }
    const newModel = reframe || !robot || source.key !== key;
    disposeRobot();
    source = { key: key, text: text };
    robot = createRobot(result.robot);
    buildPanel();
    if (newModel) {
        frameCamera();
    }
    setPhysicsShapes(shapesVisible);
    setFrames(document.getElementById('frames').checked);
    setAxes(document.getElementById('axes').checked);
    showMessages(result, true);
    setSourceStatus('Loaded "' + result.robot.name + '"' +
        (result.warnings.length
            ? ' with ' + result.warnings.length +
                (result.warnings.length === 1 ? ' warning.' : ' warnings.')
            : '.'));
    setControlsForDemo();
    updateReadouts();
    return true;
}

function modelText(key) {
    const model = MODELS.find(function (entry) {
        return entry.key === key;
    });
    return model ? model.text : customText || '';
}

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
    const anchored = robot.description.root === 'world' ||
        robot.model.bodies[0].mass === 0;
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
        demoIndex = 0;
        demoTicks = 0;
        showModel(MODELS[0].key);
    } else if (robot) {
        for (const joint of robot.joints) {
            joint.target = joint.type === 'continuous'
                ? 0 : joint.command;
            joint.targetRate = 0;
        }
        robot.joints.forEach(function (joint, index) {
            const slider = document.getElementById(
                'joint-' + index + '-target');
            if (slider) {
                slider.value = joint.target /
                    (joint.type === 'prismatic' ? 1 : DEG);
            }
        });
    }
    setControlsForDemo();
}

function setPaused(value) {
    paused = value;
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

function stepPhysics(dt) {
    if (paused) {
        return;
    }
    control(dt);
    app.systems.rigidbody.step(dt);
    measure(dt);
}

function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    control(TIME_STEP);
    app.systems.rigidbody.step(TIME_STEP);
    measure(TIME_STEP);
    updateReadouts();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    floorOverlay.enabled = visible;
    if (robot) {
        robot.overlays.forEach(function (overlay) {
            overlay.render.enabled = visible;
        });
    }
    document.getElementById('shapes').checked = visible;
}

function setFrames(visible) {
    if (robot) {
        robot.frames.forEach(function (frame) {
            frame.enabled = visible;
        });
    }
    document.getElementById('frames').checked = visible;
}

function setAxes(visible) {
    if (robot) {
        robot.axes.forEach(function (axis) {
            axis.enabled = visible;
        });
    }
    document.getElementById('axes').checked = visible;
}

function resetSimulation() {
    disposeRobot();
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    demoIndex = 0;
    demoTicks = 0;
    loop.reset();
    syncControls();
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    document.getElementById('frames').checked = true;
    document.getElementById('axes').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    app.systems.rigidbody.gravity.set(0, -GRAVITY, 0);
    shapesVisible = true;
    setDemo(true);
    updateReadouts();
}

function setupControls() {
    const select = document.getElementById('model');
    for (const model of MODELS) {
        select.add(new Option(model.name, model.key));
    }
    select.addEventListener('change', function () {
        showModel(select.value);
    });
    const editor = document.getElementById('urdf');
    editor.addEventListener('input', function () {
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
    document.getElementById('open').addEventListener('click', function () {
        file.click();
    });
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
    document.getElementById('gravity').addEventListener('change', function (event) {
        app.systems.rigidbody.gravity.set(
            0, event.target.checked ? -GRAVITY : 0, 0);
    });
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
    });
    document.getElementById('frames').addEventListener('change', function (event) {
        setFrames(event.target.checked);
    });
    document.getElementById('axes').addEventListener('change', function (event) {
        setAxes(event.target.checked);
    });
    document.getElementById('shapes').addEventListener('change', function (event) {
        setPhysicsShapes(event.target.checked);
    });
    document.getElementById('pause').addEventListener('click', function () {
        setPaused(!paused);
    });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', resetSimulation);
    syncControls();
}

async function loadModels() {
    await Promise.all(MODELS.map(async function (model) {
        const response = await fetch(model.file + '?v=' + MODEL_VERSION);
        if (!response.ok) {
            throw new Error(
                'Could not load ' + model.file + ' (HTTP ' +
                response.status + ').');
        }
        model.text = (await response.text()).replace(/\r\n/g, '\n');
    }));
    for (const model of MODELS) {
        if (model.demo.write) {
            const program = ScaraWriting.program(
                UrdfParser.parse(model.text).robot,
                model.demo.write, WRITING);
            model.seconds = Math.ceil(
                program.duration + WRITING_HOLD_SECONDS);
        }
    }
}

function resizeCanvas() {
    const bounds = canvas.parentElement.getBoundingClientRect();
    app.resizeCanvas(Math.round(bounds.width), Math.round(bounds.height));
}

function meshBounds() {
    const min = new pc.Vec3(Infinity, Infinity, Infinity);
    const max = new pc.Vec3(-Infinity, -Infinity, -Infinity);
    for (const body of robot.bodies) {
        for (const entity of body.visuals) {
            const component = entity.render;
            if (!component) {
                continue;
            }
            for (const instance of component.meshInstances) {
                const aabb = instance.aabb;
                min.x = Math.min(min.x, aabb.min.x);
                min.y = Math.min(min.y, aabb.min.y);
                min.z = Math.min(min.z, aabb.min.z);
                max.x = Math.max(max.x, aabb.max.x);
                max.y = Math.max(max.y, aabb.max.y);
                max.z = Math.max(max.z, aabb.max.z);
            }
        }
    }
    return {
        min: [min.x, -max.z, min.y],
        max: [max.x, -min.z, max.y]
    };
}

function counts() {
    return {
        bodies: Object.keys(app.systems.rigidbody.store).length,
        collisions: Object.keys(app.systems.collision.store).length,
        joints: Object.keys(app.systems.joint.store).length,
        renders: app.root.findComponents('render').length,
        robotBodies: robot ? robot.bodies.length : 0,
        textures: robot && robot.ink ? 1 : 0,
        overlays: robot ? robot.overlays.filter(function (entry) {
            return !entry.destroyed;
        }).length : 0
    };
}

window.sample = {
    TIME_STEP: TIME_STEP,
    GRAVITY: GRAVITY,
    MODELS: MODELS,
    WRITING: WRITING,
    WRITING_HOLD_SECONDS: WRITING_HOLD_SECONDS,
    INK_TOUCH: INK_TOUCH,
    HIGHLIGHT_LIMIT: HIGHLIGHT_LIMIT,
    DEFAULT_MODEL: DEFAULT_MODEL,
    AMMO_URLS: AMMO_URLS,
    PLAYCANVAS_VERSION: PLAYCANVAS_VERSION,
    get app() { return app; },
    get device() { return device; },
    get world() { return app.systems.rigidbody; },
    get robot() { return robot; },
    get source() { return source; },
    get customText() { return customText; },
    set customText(value) { customText = value; },
    get fixRoot() { return fixRoot; },
    get autoDemo() { return autoDemo; },
    get paused() { return paused; },
    get shapesVisible() { return shapesVisible; },
    get demoIndex() { return demoIndex; },
    set demoIndex(value) { demoIndex = value; },
    get demoTicks() { return demoTicks; },
    set demoTicks(value) { demoTicks = value; },
    get physicsTicks() { return physicsTicks; },
    DEG: DEG,
    rotate: rotate,
    clamp: clamp,
    scenePoint: scenePoint,
    kinematicsError: kinematicsError,
    loadSource: loadSource,
    showModel: showModel,
    scrollEditor: scrollEditor,
    setDemo: setDemo,
    setPhysicsShapes: setPhysicsShapes,
    resetSimulation: resetSimulation,
    updateReadouts: updateReadouts,
    advanceFrame: function (milliseconds) {
        loop.advance(milliseconds / 1000);
        updateReadouts();
    },
    advanceFixed: function (seconds, inspect) {
        for (let index = 0; index < Math.round(seconds / TIME_STEP); index++) {
            control(TIME_STEP);
            app.systems.rigidbody.step(TIME_STEP);
            measure(TIME_STEP);
            if (inspect) {
                inspect();
            }
        }
        updateReadouts();
    },
    stopLoop: function () {
        manualMode = true;
        loop.stop();
    },
    startLoop: function () {
        manualMode = false;
        loop.start();
    },
    meshBounds: meshBounds,
    counts: counts
};

async function init() {
    await loadAmmo();
    const renderer = new URLSearchParams(location.search).get('renderer') || 'auto';
    const graphics = await createApp(canvas, renderer);
    app = graphics.app;
    device = graphics.device;
    app.start();
    configurePhysics(app, TIME_STEP);
    app.systems.rigidbody.dynamicsWorld.getSolverInfo().set_m_numIterations(SOLVER_ITERATIONS);
    createMaterials();
    createStage();
    await loadModels();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    app.on('update', function (dt) {
        if (!manualMode) {
            loop.advance(dt);
        }
        updateReadouts();
    });
    setupControls();
    resizeCanvas();
    resizeObserver = new ResizeObserver(resizeCanvas);
    resizeObserver.observe(canvas.parentElement);
    app.on('destroy', function () {
        resizeObserver.disconnect();
        for (const value of Object.values(materials)) {
            destroyMaterial(value);
        }
    });
    document.getElementById('status').textContent =
        (device.isWebGPU ? 'WebGPU' : 'WebGL 2') +
        ' | PlayCanvas ' + PLAYCANVAS_VERSION +
        ' | Ammo.js | Physics: 240 Hz';
    document.getElementById('controls').disabled = false;
    document.getElementById('source-controls').disabled = false;
}

init().catch(reportError);
