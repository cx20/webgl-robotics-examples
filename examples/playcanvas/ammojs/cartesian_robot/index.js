import * as pc from 'playcanvas';
import {
    AMMO_URLS, FixedStepLoop, PLAYCANVAS_VERSION, alignFromY, configurePhysics, createApp,
    destroyEntity, destroyMaterial, loadAmmo, material, sliderForceLimit
} from '../ammo-common.js?v=20261202b';

const TIME_STEP = 1 / 240;
const GRAVITY = 9.81;
// Iterations of the Bullet solver. The three sliders form a chain from the
// bed to the slide; with the 20 iterations of the common setup the chain
// sagged under the weight of the carriage and the slide, and the tool point
// stood up to 0.44 mm beside the point that the axes measure. With 50 it is
// within 0.02 mm.
const SOLVER_ITERATIONS = 50;
const DEG = Math.PI / 180;
const MM = 0.001;
const MACHINE = CartesianPrograms.machine;
// A motor may run this much faster than the speed of its axis to catch up.
const SPEED_MARGIN = 1.3;
// A program has ended when its last move is over, every axis is this near
// (m) to its command and the tool point is this slow (m/s).
const READY = { position: 0.0003, speed: 0.005 };
// Stop Program slows the tool down along its path in this time (s).
const STOP_SECONDS = 0.25;

// The machine in the scene (m). The bed lies on the floor; the plate on it is
// the XY plane of the machine, with X0 Y0 at its front left and Z up.
const BED = { width: 0.92, depth: 0.64, height: 0.08 };
const PLATE = { margin: 0.02, thickness: 0.006 };
const PLATE_TOP = BED.height + PLATE.thickness;
const RAIL = { x: 0.41, width: 0.04, height: 0.04 };
// The bridge is one body: a beam on two uprights. Its beam is `behind` the
// tool point.
const BRIDGE = { beam: { length: 0.88, height: 0.08, depth: 0.06, mass: 3 },
    upright: { width: 0.06, height: 0.36, depth: 0.08, mass: 1.5 }, behind: 0.08 };
const BEAM_HEIGHT = BED.height + RAIL.height + BRIDGE.upright.height - BRIDGE.beam.height / 2;
const CARRIAGE = { width: 0.10, height: 0.12, depth: 0.04, mass: 2 };
// The slide carries the nozzle; the tip of the nozzle is the tool point.
const SLIDE = { width: 0.06, height: 0.30, depth: 0.02, mass: 1, nozzle: 0.05 };
// Width of a drawn line and of the lines of the programmed path (m), and the
// distance between two points of a drawn line.
const INK = { width: 0.005, pathWidth: 0.0012, step: 0.0005, pixelsPerMeter: 3200 };
const PATH_COLOR = '#9aa7b8';
// Chart colors: the plan, the tool point and the three axes.
const COLORS = { plan: '#666666', tool: '#257de0', X: '#f47230', Y: '#00b894', Z: '#f2a600' };
const CHART_SECONDS = 8;
// A chart sample is recorded on every fourth physics tick (60 Hz).
const CHART_TICKS = 4;
// Auto Demo waits this long after a run, after a stage and after an alarm.
const DEMO_RUN_SECONDS = 1;
const DEMO_STAGE_SECONDS = 2;
const DEMO_ALARM_SECONDS = 4;
// The camera of the Babylon.js sample: an ArcRotateCamera around `target`
// (alpha and beta in rad), with a vertical field of view of 0.8 rad. It
// stands where the operator does: in front of X0 Y0.
const VIEW = { alpha: -Math.PI / 2 - 0.5, beta: 0.9, radius: 1.5, target: [0, 0.10, 0], fov: 0.8,
    radiusLimits: [0.7, 8], betaLimits: [0.01, Math.PI / 2.02] };

const canvas = document.getElementById('c');
let app;
let device;
let camera;
let orbit;
let loop;
let manualMode = false;
let resizeObserver;
const materials = {};
let worldRoot;
let charts;
let robot;
let sheet;
let sheetSurface;
let stats;
let physicsTicks = 0;
let autoDemo = false;
let paused = false;
let shapesVisible = true;
// The stage and the run of the Auto Demo that run or ran last, and the time
// to the next.
let demoStage = -1;
let demoRun = -1;
let demoWait = 0;
// The program in progress, or the one that ended last.
let run = null;
// Mistakes of the text that was to be run: { line, message }.
let programErrors = [];
let message = '';
let feedForward = true;
let lastTip = null;
let toolSpeed = 0;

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

// The machine, its programs and every number of the panel keep the
// left-handed frame of the Babylon.js sample. PlayCanvas and Ammo are
// right-handed, so the scene is the Babylon.js scene mirrored in Z: a point,
// a direction or a speed (x, y, z) of the Babylon.js scene is (x, y, -z) here.
function scenePoint(x, y, z) {
    return new pc.Vec3(x, y, -z);
}

// A point of the machine ([x, y, z] in m, Z up) in the scene, where Y is up.
// In the left-handed scene of the Babylon.js sample, X, Y and Z of the
// machine look from above as they do on a drawing; mirrored in Z they still do.
function toScene(point) {
    return scenePoint(point[0] - MACHINE.axes[0].travel / 2, PLATE_TOP + point[2],
        point[1] - MACHINE.axes[1].travel / 2);
}

function toMachine(vector) {
    return [vector.x + MACHINE.axes[0].travel / 2, -vector.z + MACHINE.axes[1].travel / 2, vector.y - PLATE_TOP];
}

function colorMaterial(hex) {
    if (!materials[hex]) {
        materials[hex] = material(device, hex);
    }
    return materials[hex];
}

// The rotation that turns +X into `direction`: a slider joint of Ammo moves
// along the X axis of its frame.
function alignX(direction) {
    const unit = direction.clone().normalize();
    const axis = new pc.Vec3().cross(pc.Vec3.RIGHT, unit);
    if (axis.lengthSq() < 1e-12) {
        return new pc.Quat().setFromAxisAngle(pc.Vec3.UP, unit.x < 0 ? 180 : 0);
    }
    return new pc.Quat().setFromAxisAngle(axis.normalize(), Math.acos(clamp(unit.x, -1, 1)) / DEG);
}

function worldPoint(entity, local) {
    return entity.getPosition().clone().add(entity.getRotation().transformVector(local));
}

function localPoint(entity, world) {
    return entity.getRotation().clone().invert().transformVector(world.clone().sub(entity.getPosition()));
}

// A body of boxes: [{ size: [x, y, z], center: [x, y, z], mass }], given as
// in the Babylon.js sample, in the frame of the part, whose origin is the
// centre of its first box at `position`. The boxes are its collision shapes
// (children of a compound shape), and they give its mass, its centre of mass
// and its moments of inertia. A Bullet body turns about its origin, so the
// entity of the body stands at the centre of mass. The boxes of this sample
// lie so that their axes are the principal axes of the body.
function part(name, hex, position, boxes, dynamic) {
    const mass = dynamic ? boxes.reduce(function (sum, box) { return sum + box.mass; }, 0) : 0;
    const center = dynamic ? [0, 1, 2].map(function (axis) {
        return boxes.reduce(function (sum, box) { return sum + box.mass * box.center[axis]; }, 0) / mass;
    }) : [0, 0, 0];
    const inertia = [0, 1, 2].map(function (axis) {
        const a = (axis + 1) % 3;
        const b = (axis + 2) % 3;
        return boxes.reduce(function (sum, box) {
            const offset = Math.pow(box.center[a] - center[a], 2) + Math.pow(box.center[b] - center[b], 2);
            return sum + (box.mass || 0) * ((box.size[a] * box.size[a] + box.size[b] * box.size[b]) / 12 + offset);
        }, 0);
    });
    const entity = new pc.Entity(name);
    entity.setPosition(position.clone().add(scenePoint(center[0], center[1], center[2])));
    entity.addComponent('collision', { type: 'compound' });
    const shapes = [];
    const overlays = [];
    boxes.forEach(function (box, index) {
        const local = scenePoint(box.center[0] - center[0], box.center[1] - center[1], box.center[2] - center[2]);
        const size = new pc.Vec3(box.size[0], box.size[1], box.size[2]);
        const shape = new pc.Entity(name + '-collision-' + index);
        shape.setLocalPosition(local);
        entity.addChild(shape);
        shape.addComponent('collision', { type: 'box', halfExtents: size.clone().mulScalar(0.5) });
        shapes.push(shape);
        const mesh = new pc.Entity(index ? name + '-' + index : name + '-mesh');
        mesh.setLocalPosition(local);
        mesh.setLocalScale(size);
        mesh.addComponent('render', { type: 'box', material: colorMaterial(box.color || hex) });
        mesh.render.castShadows = dynamic;
        mesh.render.receiveShadows = !dynamic;
        entity.addChild(mesh);
        // The wireframe of the collision shape, for Show Physics Shapes.
        const overlay = new pc.Entity(name + '-shape-' + index);
        overlay.setLocalPosition(local);
        overlay.setLocalScale(size);
        overlay.addComponent('render', { type: 'box', material: materials.shape });
        overlay.render.renderStyle = pc.RENDERSTYLE_WIREFRAME;
        overlay.render.castShadows = false;
        overlay.render.receiveShadows = false;
        overlay.enabled = shapesVisible;
        entity.addChild(overlay);
        overlays.push(overlay);
    });
    worldRoot.addChild(entity);
    entity.addComponent('rigidbody', {
        type: dynamic ? 'dynamic' : 'static', mass: mass, friction: 0.6, restitution: 0,
        linearDamping: 0, angularDamping: 0.1
    });
    // Nothing of the machine touches anything: the nozzle stays above the
    // plate. A mask of 0 keeps every pair of bodies out of the broadphase.
    entity.rigidbody.group = 1;
    entity.rigidbody.mask = 0;
    if (dynamic) {
        entity.rigidbody.linearDamping = 0;
        entity.rigidbody.angularDamping = 0.1;
        const body = entity.rigidbody.body;
        const moments = new Ammo.btVector3(inertia[0], inertia[1], inertia[2]);
        body.setMassProps(mass, moments);
        body.updateInertiaTensor();
        Ammo.destroy(moments);
        body.setActivationState(pc.BODYSTATE_DISABLE_DEACTIVATION);
    }
    // origin: the centre of the first box, in the frame of the body.
    return { entity: entity, origin: scenePoint(-center[0], -center[1], -center[2]), mass: mass,
        inertia: inertia, shapes: shapes, overlays: overlays };
}

function createRobot() {
    const home = toScene(MACHINE.home);
    const travelX = MACHINE.axes[0].travel;
    const travelY = MACHINE.axes[1].travel;
    const railTop = BED.height + RAIL.height;
    // The bed with its two rails and the plate: one body that does not move.
    const bed = part('bed', '#48576b', scenePoint(0, BED.height / 2, 0), [
        { size: [BED.width, BED.height, BED.depth], center: [0, 0, 0] },
        { size: [RAIL.width, RAIL.height, BED.depth], center: [-RAIL.x, BED.height / 2 + RAIL.height / 2, 0], color: '#8f9cad' },
        { size: [RAIL.width, RAIL.height, BED.depth], center: [RAIL.x, BED.height / 2 + RAIL.height / 2, 0], color: '#8f9cad' },
        { size: [travelX + 2 * PLATE.margin, PLATE.thickness, travelY + 2 * PLATE.margin],
            center: [0, BED.height / 2 + PLATE.thickness / 2, 0], color: '#f4f6f9' }
    ], false);
    const beam = BRIDGE.beam;
    const upright = BRIDGE.upright;
    const uprightCenter = railTop + upright.height / 2 - BEAM_HEIGHT;
    // home.z is mirrored; the bridge stands BRIDGE.behind the tool point.
    const bridge = part('bridge', '#387ace', scenePoint(0, BEAM_HEIGHT, -home.z + BRIDGE.behind), [
        { size: [beam.length, beam.height, beam.depth], center: [0, 0, 0], mass: beam.mass },
        { size: [upright.width, upright.height, upright.depth], center: [-RAIL.x, uprightCenter, 0], mass: upright.mass },
        { size: [upright.width, upright.height, upright.depth], center: [RAIL.x, uprightCenter, 0], mass: upright.mass }
    ], true);
    const carriage = part('carriage', '#e89538',
        scenePoint(home.x, BEAM_HEIGHT, -home.z + SLIDE.depth / 2 + CARRIAGE.depth / 2), [
            { size: [CARRIAGE.width, CARRIAGE.height, CARRIAGE.depth], center: [0, 0, 0], mass: CARRIAGE.mass }
        ], true);
    const slide = part('slide', '#20a69a', new pc.Vec3(home.x, home.y + SLIDE.nozzle + SLIDE.height / 2, home.z), [
        { size: [SLIDE.width, SLIDE.height, SLIDE.depth], center: [0, 0, 0], mass: SLIDE.mass }
    ], true);
    // The nozzle is only drawn: a cone 16 mm wide at the slide and 3 mm at its tip.
    const nozzleMesh = pc.Mesh.fromGeometry(device, new pc.ConeGeometry({
        baseRadius: 0.0015, peakRadius: 0.008, height: SLIDE.nozzle, heightSegments: 1, capSegments: 16
    }));
    const nozzle = new pc.Entity('nozzle');
    nozzle.addComponent('render', { meshInstances: [new pc.MeshInstance(nozzleMesh, colorMaterial('#c4ccd6'))] });
    nozzle.render.receiveShadows = false;
    nozzle.setLocalPosition(slide.origin.clone().add(new pc.Vec3(0, -SLIDE.height / 2 - SLIDE.nozzle / 2, 0)));
    slide.entity.addChild(nozzle);

    // An axis is a slider joint of Ammo with a motor. Its position is the
    // coordinate of the machine: the points that the joint holds together lie
    // at one place when the coordinate is 0. `direction` is that of the
    // Babylon.js sample.
    const constraints = [];
    function axis(index, parent, child, direction) {
        const spec = MACHINE.axes[index];
        const along = scenePoint(direction[0], direction[1], direction[2]);
        const origin = worldPoint(child.entity, child.origin);
        const pivotA = localPoint(parent.entity, origin.clone().sub(along.clone().mulScalar(MACHINE.home[index])));
        const pivotB = child.origin.clone();
        // The joint frame stands at the origin of the child, with its X axis
        // along the axis. Ammo counts the position of a slider from where its
        // bodies stand when it is made, which is home.
        const entity = new pc.Entity('axis-' + spec.name);
        entity.setPosition(origin);
        entity.setRotation(alignX(along));
        worldRoot.addChild(entity);
        entity.addComponent('joint', {
            type: pc.JOINTTYPE_SLIDER,
            entityA: parent.entity,
            entityB: child.entity,
            enableCollision: false,
            enableLimits: true,
            limits: new pc.Vec2(-MACHINE.home[index], spec.travel - MACHINE.home[index]),
            motorSpeed: 0,
            maxMotorForce: sliderForceLimit(spec.effort, TIME_STEP)
        });
        constraints.push(entity);
        return { spec: spec, index: index, joint: entity.joint, entity: entity, parent: parent.entity,
            child: child.entity, direction: along, pivotA: pivotA, pivotB: pivotB, effort: spec.effort,
            command: MACHINE.home[index], feedRate: 0 };
    }
    const axes = [
        axis(0, bridge, carriage, [1, 0, 0]),
        axis(1, bed, bridge, [0, 0, 1]),
        axis(2, carriage, slide, [0, 1, 0])
    ];
    const parts = [bed, bridge, carriage, slide];
    return { axes: axes, parts: parts, bodies: parts.map(function (entry) { return entry.entity; }),
        constraints: constraints, slide: slide.entity, nozzle: nozzle, following: [0, 0, 0] };
}

// The sheet on the plate: a texture with the programmed paths and with the
// lines that the tool has drawn. Its canvas, texture and plane are made once;
// a new world starts with an empty sheet.
function createSheetSurface() {
    const width = MACHINE.axes[0].travel + 2 * PLATE.margin;
    const height = MACHINE.axes[1].travel + 2 * PLATE.margin;
    const drawing = document.createElement('canvas');
    drawing.width = Math.round(width * INK.pixelsPerMeter);
    drawing.height = Math.round(height * INK.pixelsPerMeter);
    const texture = new pc.Texture(device, {
        width: drawing.width,
        height: drawing.height,
        format: pc.PIXELFORMAT_SRGBA8,
        mipmaps: false,
        name: 'sheet-texture'
    });
    texture.minFilter = pc.FILTER_LINEAR;
    texture.magFilter = pc.FILTER_LINEAR;
    texture.addressU = pc.ADDRESS_CLAMP_TO_EDGE;
    texture.addressV = pc.ADDRESS_CLAMP_TO_EDGE;
    texture.setSource(drawing);
    // The colours of the canvas as they are, without lighting.
    const look = new pc.StandardMaterial();
    look.diffuse = new pc.Color(0, 0, 0);
    look.specular = new pc.Color(0, 0, 0);
    look.emissive = new pc.Color(1, 1, 1);
    look.emissiveMap = texture;
    look.opacityMap = texture;
    look.opacityMapChannel = 'a';
    look.blendType = pc.BLEND_NORMAL;
    look.depthWrite = false;
    look.useLighting = false;
    look.update();
    materials.sheet = look;
    // The plane of PlayCanvas shows the top row of the canvas at its far
    // edge (-Z), which is +Y of the machine, and its left column at -X.
    const entity = new pc.Entity('sheet');
    entity.addComponent('render', { type: 'plane', material: look });
    entity.render.castShadows = false;
    entity.render.receiveShadows = false;
    entity.setLocalScale(width, 1, height);
    entity.setPosition(0, PLATE_TOP + 0.0004, 0);
    app.root.addChild(entity);
    const context = drawing.getContext('2d', { willReadFrequently: true });
    context.lineCap = 'round';
    context.lineJoin = 'round';
    return { texture: texture, entity: entity, canvas: drawing, context: context, width: width, height: height };
}

function createSheet() {
    // paths: the programmed moves that are shown. strokes: the drawn lines,
    // { color, points: [[x, y] in m of the machine] }. drawn: the stroke and
    // the point up to which the texture shows them.
    return { texture: sheetSurface.texture, mesh: sheetSurface.entity, canvas: sheetSurface.canvas,
        context: sheetSurface.context, width: sheetSurface.width, height: sheetSurface.height, paths: [], strokes: [],
        drawn: [0, 0], redraw: true, down: false, pathsVisible: true };
}

function clearSheet() {
    sheet.paths = [];
    sheet.strokes = [];
    sheet.down = false;
    sheet.drawn = [0, 0];
    sheet.redraw = true;
}

// Pixel of the texture for a point of the machine. The texture runs along X,
// and from its top down against Y.
function sheetPixel(point) {
    return [(point[0] + PLATE.margin) * INK.pixelsPerMeter,
        (MACHINE.axes[1].travel + PLATE.margin - point[1]) * INK.pixelsPerMeter];
}

// Draws what is new on the sheet, once for each rendered frame.
function drawSheet() {
    const context = sheet.context;
    let changed = false;
    if (sheet.redraw) {
        context.clearRect(0, 0, sheet.width * INK.pixelsPerMeter, sheet.height * INK.pixelsPerMeter);
        if (sheet.pathsVisible) {
            context.strokeStyle = PATH_COLOR;
            context.lineWidth = INK.pathWidth * INK.pixelsPerMeter;
            for (const path of sheet.paths) {
                context.setLineDash(path.rapid ? [10, 10] : []);
                context.beginPath();
                path.points.forEach(function (point, index) {
                    const pixel = sheetPixel(point);
                    if (index === 0) {
                        context.moveTo(pixel[0], pixel[1]);
                    } else {
                        context.lineTo(pixel[0], pixel[1]);
                    }
                });
                context.stroke();
            }
            context.setLineDash([]);
        }
        sheet.drawn = [0, 0];
        sheet.redraw = false;
        changed = true;
    }
    context.lineWidth = INK.width * INK.pixelsPerMeter;
    while (sheet.drawn[0] < sheet.strokes.length) {
        const stroke = sheet.strokes[sheet.drawn[0]];
        context.strokeStyle = stroke.color;
        context.fillStyle = stroke.color;
        while (sheet.drawn[1] < stroke.points.length) {
            const to = sheetPixel(stroke.points[sheet.drawn[1]]);
            context.beginPath();
            if (sheet.drawn[1] === 0) {
                context.arc(to[0], to[1], context.lineWidth / 2, 0, 2 * Math.PI);
                context.fill();
            } else {
                const from = sheetPixel(stroke.points[sheet.drawn[1] - 1]);
                context.moveTo(from[0], from[1]);
                context.lineTo(to[0], to[1]);
                context.stroke();
            }
            sheet.drawn[1]++;
            changed = true;
        }
        if (sheet.drawn[0] === sheet.strokes.length - 1) {
            break;
        }
        sheet.drawn = [sheet.drawn[0] + 1, 0];
    }
    if (changed) {
        sheet.texture.setSource(sheet.canvas);
    }
}

// The tool draws while its valve is open and its tip is near the plate.
function updateInk(tip, valve) {
    const down = valve && tip[2] < MACHINE.inkHeight && tip[2] > -0.01;
    if (down) {
        if (!sheet.down) {
            sheet.strokes.push({ color: run.options.ink || COLORS.tool, points: [] });
            run.strokes.push(sheet.strokes[sheet.strokes.length - 1]);
        }
        const points = sheet.strokes[sheet.strokes.length - 1].points;
        const last = points[points.length - 1];
        if (!last || Math.hypot(tip[0] - last[0], tip[1] - last[1]) >= INK.step) {
            points.push([tip[0], tip[1]]);
        }
    }
    sheet.down = down;
}

function freshStats() {
    return { loops: 0, alarms: 0, results: [], stages: {}, largestFollowing: 0 };
}

function createMaterials() {
    materials.shape = material(device, '#ffffff', { wireframe: true });
    materials.floor = material(device, '#8c96a3');
    materials.grid = material(device, '#a3b1c2');
}

// The floor, the grid, the lights and the camera stay when the machine is
// rebuilt.
function setupStage() {
    app.scene.ambientLight = new pc.Color(0.45, 0.45, 0.45);
    const sun = new pc.Entity('sun');
    sun.addComponent('light', {
        type: 'directional', color: pc.Color.WHITE, intensity: 0.95,
        castShadows: true, shadowBias: 0.2, shadowDistance: 3,
        normalOffsetBias: 0.03, shadowResolution: 2048
    });
    // The light shines along (0.4, -1, 0.5) of the Babylon.js sample; a
    // directional light of PlayCanvas shines along -Y of its entity.
    sun.setRotation(alignFromY(scenePoint(0.4, -1, 0.5).mulScalar(-1)));
    app.root.addChild(sun);
    camera = new pc.Entity('camera');
    camera.addComponent('camera', {
        clearColor: new pc.Color(0.97, 0.98, 0.99, 1), fov: VIEW.fov / DEG, nearClip: 0.02, farClip: 100
    });
    app.root.addChild(camera);
    const floor = new pc.Entity('floor');
    floor.addComponent('render', { type: 'box', material: materials.floor });
    floor.render.castShadows = false;
    floor.render.receiveShadows = true;
    floor.setLocalScale(6, 0.10, 6);
    floor.setPosition(0, -0.05, 0);
    app.root.addChild(floor);
    const grid = new pc.Entity('grid-half-metre');
    for (let i = -6; i <= 6; i++) {
        const along = new pc.Entity('grid-x-' + i);
        along.addComponent('render', { type: 'box', material: materials.grid, castShadows: false });
        along.setLocalScale(0.003, 0.001, 6);
        along.setPosition(i / 2, 0.002, 0);
        grid.addChild(along);
        const across = new pc.Entity('grid-z-' + i);
        across.addComponent('render', { type: 'box', material: materials.grid, castShadows: false });
        across.setLocalScale(6, 0.001, 0.003);
        across.setPosition(0, 0.002, i / 2);
        grid.addChild(across);
    }
    app.root.addChild(grid);
    orbit = setupOrbitCamera();
}

// The ArcRotateCamera of the Babylon.js sample, mirrored in Z with the scene.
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

function createWorld() {
    worldRoot = new pc.Entity('world');
    app.root.addChild(worldRoot);
    run = null;
    programErrors = [];
    lastTip = null;
    toolSpeed = 0;
    feedForward = true;
    robot = createRobot();
    sheet = createSheet();
    stats = freshStats();
    charts.clear();
}

function disposeWorld() {
    // The joints go first: a joint of Ammo must not outlive its bodies.
    robot.constraints.forEach(destroyEntity);
    destroyEntity(worldRoot);
}

// Position of an axis as the bodies have it (m).
function measureAxis(axis) {
    const offset = worldPoint(axis.child, axis.pivotB).sub(worldPoint(axis.parent, axis.pivotA));
    return offset.dot(axis.parent.getRotation().transformVector(axis.direction));
}

function measuredPosition() {
    return robot.axes.map(measureAxis);
}

function commandPosition() {
    return robot.axes.map(function (axis) { return axis.command; });
}

// The tip of the nozzle as the bodies have it, as a point of the machine.
function physicalTip() {
    return toMachine(worldPoint(robot.slide, new pc.Vec3(0, -SLIDE.height / 2 - SLIDE.nozzle, 0)));
}

function setEffort(index, effort) {
    const axis = robot.axes[index];
    axis.effort = effort;
    axis.joint.maxMotorForce = sliderForceLimit(effort, TIME_STEP);
}

function setFeedForward(enabled) {
    feedForward = enabled;
    document.getElementById('feed-forward').checked = enabled;
}

function syncEffortControl() {
    const effort = robot.axes[1].effort;
    document.getElementById('effort-y').value = effort;
    document.getElementById('effort-y-value').textContent = effort.toFixed(0) + ' N';
}

// Reads the text and starts the program. `options` are those of a run in
// CartesianPrograms, with `name` for the readouts. Returns false, with the
// mistakes in programErrors, if the text cannot be run.
function startProgram(text, options) {
    const start = commandPosition();
    const parsed = GCode.parse(text, MACHINE, start);
    programErrors = parsed.errors;
    if (parsed.errors.length) {
        message = 'The program has ' + parsed.errors.length + (parsed.errors.length === 1 ? ' mistake' : ' mistakes') +
            ' and was not run.';
        return false;
    }
    if (options.clear) {
        clearSheet();
    }
    const plan = MotionPlanner.plan(parsed.blocks, MACHINE, start);
    plan.paths.forEach(function (path) { sheet.paths.push(path); });
    sheet.redraw = true;
    sheet.down = false;
    message = '';
    run = { options: options, text: text.split(/\r?\n/), plan: plan, time: 0, pace: 1, stopping: false, state: 'RUNNING',
        seconds: 0, drawSeconds: 0, line: 0, valve: false, strokes: [], contour: 0, following: [0, 0, 0],
        radiusSum: 0, axisRadiusSum: 0, axisRadiusMin: Infinity, radiusCount: 0, target: null };
    return true;
}

function runStageRun(stageIndex, runIndex) {
    const stage = CartesianPrograms.stages[stageIndex];
    const entry = stage.runs[runIndex];
    setFeedForward(entry.feedForward !== false);
    MACHINE.axes.forEach(function (axis, index) {
        setEffort(index, entry.effort && entry.effort[axis.name] !== undefined ? entry.effort[axis.name] : axis.effort);
    });
    syncEffortControl();
    if (runIndex === 0) {
        stats.results = [];
    }
    document.getElementById('program-text').value = entry.text;
    return startProgram(entry.text, Object.assign({ name: stage.key, stage: stage, index: runIndex }, entry));
}

// Largest distance of the drawn points from the straight line between the
// first and the last of them (m).
function offLine(strokes) {
    const points = [];
    strokes.forEach(function (stroke) { stroke.points.forEach(function (point) { points.push(point); }); });
    if (points.length < 2) {
        return 0;
    }
    const first = points[0];
    const last = points[points.length - 1];
    const dx = last[0] - first[0];
    const dy = last[1] - first[1];
    const length = Math.hypot(dx, dy);
    let largest = 0;
    for (const point of points) {
        largest = Math.max(largest, Math.abs((point[0] - first[0]) * dy - (point[1] - first[1]) * dx) / length);
    }
    return largest;
}

// Ends the program and records what it did.
function finishProgram(state, reason) {
    run.state = state;
    const options = run.options;
    const result = { label: options.label || 'Program', measure: options.measure || 'contour', state: state,
        seconds: run.seconds, drawSeconds: run.drawSeconds, planned: run.plan.duration, contour: run.contour,
        following: Math.max.apply(null, run.following), offLine: offLine(run.strokes),
        radius: run.radiusCount ? run.radiusSum / run.radiusCount : null,
        axisRadius: run.radiusCount ? run.axisRadiusSum / run.radiusCount : null,
        axisRadiusMin: run.radiusCount ? run.axisRadiusMin : null, drawn: run.strokes.length > 0 };
    run.result = result;
    stats.results.push(result);
    if (options.stage) {
        stats.stages[options.stage.key] = stats.stages[options.stage.key] || [];
        stats.stages[options.stage.key][options.index] = result;
    }
    const expected = options.stage && options.stage.fails;
    if (state === 'ALARM') {
        message = (expected ? 'Alarm, as it should be: ' : 'Alarm: ') + reason + '.';
        if (!expected) {
            stats.alarms++;
        }
    } else if (state === 'STOPPED') {
        message = 'Stopped in line ' + run.line + '.';
    } else {
        message = 'Done in ' + run.seconds.toFixed(2) + ' s.';
    }
    demoWait = state === 'ALARM' ? DEMO_ALARM_SECONDS
        : options.stage && options.index === options.stage.runs.length - 1 ? DEMO_STAGE_SECONDS : DEMO_RUN_SECONDS;
}

// What a run did, in one line.
function resultText(result) {
    const mm = function (value) { return (value / MM).toFixed(value < 0.01 ? 2 : 1) + ' mm'; };
    if (result.state === 'ALARM') {
        return result.label + ': alarm after ' + result.seconds.toFixed(2) + ' s, ' + mm(result.following) + ' behind';
    }
    if (result.state === 'STOPPED') {
        return result.label + ': stopped after ' + result.seconds.toFixed(2) + ' s';
    }
    if (!result.drawn) {
        return result.label + ': ' + result.seconds.toFixed(2) + ' s';
    }
    // The time is that of the drawing, without the moves to it and from it.
    let text = result.label + ': drawn in ' + result.drawSeconds.toFixed(2) + ' s';
    if (result.measure === 'line') {
        text += ', up to ' + mm(result.offLine) + ' beside the straight line';
    } else if (result.measure === 'radius' && result.radius !== null) {
        text += ', radius ' + (result.radius / MM).toFixed(2) + ' mm (' + (result.axisRadius / MM).toFixed(2) + ' mm at the axes)';
    } else if (result.measure === 'contour') {
        text += ', within ' + mm(result.contour) + ' of the path';
    }
    return text;
}

// Advances the program by one step and gives the command for the axes.
function updateProgram(dt, measured, tip) {
    if (run.stopping) {
        run.pace = Math.max(0, run.pace - dt / STOP_SECONDS);
    }
    run.time += dt * run.pace;
    run.seconds += dt;
    const target = run.plan.at(run.time);
    run.target = target;
    run.line = target.line;
    run.valve = target.valve && !target.done;
    // The feed-forward is the planned speed of the step that begins now.
    const next = run.plan.at(run.time + dt * run.pace).position;
    robot.axes.forEach(function (axis, index) {
        axis.command = Math.min(axis.spec.travel, Math.max(0, target.position[index]));
        axis.feedRate = (next[index] - target.position[index]) / dt;
    });
    let worst = 0;
    let worstAxis = 0;
    robot.axes.forEach(function (axis, index) {
        const error = Math.abs(axis.command - measured[index]);
        run.following[index] = Math.max(run.following[index], error);
        if (error > worst) {
            worst = error;
            worstAxis = index;
        }
    });
    stats.largestFollowing = Math.max(stats.largestFollowing, worst);
    updateInk(tip, run.valve);
    if (sheet.down) {
        run.drawSeconds += dt;
    }
    if (target.kind === 'feed' && sheet.down) {
        run.contour = Math.max(run.contour, MotionPlanner.distanceToPaths(run.plan.paths, tip));
        if (target.center && target.cruise) {
            const axisRadius = Math.hypot(measured[0] - target.center[0], measured[1] - target.center[1]);
            run.radiusSum += Math.hypot(tip[0] - target.center[0], tip[1] - target.center[1]);
            run.axisRadiusSum += axisRadius;
            run.axisRadiusMin = Math.min(run.axisRadiusMin, axisRadius);
            run.radiusCount++;
        }
    }
    if (worst > MACHINE.followingLimit) {
        // The axes hold where they are.
        robot.axes.forEach(function (axis, index) {
            axis.command = Math.min(axis.spec.travel, Math.max(0, measured[index]));
        });
        sheet.down = false;
        finishProgram('ALARM', 'the ' + MACHINE.axes[worstAxis].name + ' axis is ' + (worst / MM).toFixed(1) +
            ' mm behind its command in line ' + run.line + '; the limit is ' + (MACHINE.followingLimit / MM).toFixed(0) + ' mm');
    } else if (run.stopping && run.pace <= 0) {
        sheet.down = false;
        finishProgram('STOPPED');
    } else if (target.done && worst < READY.position && toolSpeed < READY.speed) {
        sheet.down = false;
        finishProgram('DONE');
    }
}

// Auto Demo: the runs of the stages one after the other, in a loop. After an
// alarm that should not happen it starts over.
function updateDemo(dt) {
    if (run && run.state === 'RUNNING') {
        return;
    }
    demoWait -= dt;
    if (demoWait > 0) {
        return;
    }
    const stages = CartesianPrograms.stages;
    const last = stages[demoStage];
    const unexpected = last && run && run.state === 'ALARM' && !last.fails;
    if (unexpected || !last || demoRun + 1 >= last.runs.length || run && run.state === 'ALARM') {
        if (last && !unexpected && demoStage === stages.length - 1) {
            stats.loops++;
        }
        demoStage = unexpected ? 0 : (demoStage + 1) % stages.length;
        demoRun = 0;
    } else {
        demoRun++;
    }
    if (!runStageRun(demoStage, demoRun)) {
        // A program of the demo that cannot be read would start over without end.
        setDemo(false);
    }
}

// The servo of every axis, before each step of Bullet: the speed of its
// motor is the planned speed plus gain times the position error.
function control(dt) {
    const measured = measuredPosition();
    const tip = physicalTip();
    toolSpeed = lastTip ? Math.hypot(tip[0] - lastTip[0], tip[1] - lastTip[1], tip[2] - lastTip[2]) / dt : 0;
    lastTip = tip;
    if (run && run.state === 'RUNNING') {
        updateProgram(dt, measured, tip);
    }
    if (autoDemo) {
        updateDemo(dt);
    }
    const moving = run && run.state === 'RUNNING';
    // How far every axis is behind its command, before the step is made.
    robot.following = robot.axes.map(function (axis, index) { return axis.command - measured[index]; });
    robot.axes.forEach(function (axis, index) {
        const limit = SPEED_MARGIN * axis.spec.speed;
        const velocity = Math.min(limit, Math.max(-limit,
            (feedForward && moving ? axis.feedRate : 0) + MACHINE.gain * (axis.command - measured[index])));
        axis.joint.motorSpeed = velocity;
    });
    if (physicsTicks % CHART_TICKS === 0) {
        const running = run && run.state === 'RUNNING' && run.target;
        charts.push({
            time: physicsTicks * TIME_STEP,
            speed: [running ? run.target.speed * run.pace : 0, toolSpeed, null, null, null],
            error: [null, null].concat(robot.following.map(function (value) { return value / MM; }))
        });
    }
}

// One step of 1/240 s: the motor commands, then the step of Bullet.
function stepPhysics(dt) {
    if (paused) {
        return;
    }
    control(dt);
    app.systems.rigidbody.step(dt);
    syncBodies();
    physicsTicks++;
}

// PlayCanvas moves an entity to the transform of the motion state of its
// body, which Bullet interpolates one fixed step behind the solved body (this
// build of Ammo does not bind setLatencyMotionStateInterpolation). The servo
// then measured every axis one step late: an axis that sped up at 4 m/s²
// fell 0.7 mm behind its command. The entities take the transforms of the
// bodies as the step left them, as the Babylon.js sample measures them.
const syncPosition = new pc.Vec3();
const syncRotation = new pc.Quat();
function syncBodies() {
    for (const entity of robot.bodies) {
        if (entity.rigidbody.type !== pc.BODYTYPE_DYNAMIC) {
            continue;
        }
        const transform = entity.rigidbody.body.getWorldTransform();
        const origin = transform.getOrigin();
        const rotation = transform.getRotation();
        syncPosition.set(origin.x(), origin.y(), origin.z());
        syncRotation.set(rotation.x(), rotation.y(), rotation.z(), rotation.w());
        entity.setPositionAndRotation(syncPosition, syncRotation);
    }
}

function updateReadouts() {
    if (!robot || !stats) {
        return;
    }
    const measured = measuredPosition();
    const tip = physicalTip();
    if (!Number.isFinite(tip[0] + tip[1] + tip[2] + measured[0])) {
        reportError(new Error('Non-finite physics state. Reload the page to restart.'));
        return;
    }
    drawSheet();
    charts.draw();
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    const stages = CartesianPrograms.stages;
    const running = run && run.state === 'RUNNING';
    text('demo-stage', autoDemo
        ? (demoStage < 0 ? 'Starting' : (demoStage + 1) + ' of ' + stages.length + ': ' + stages[demoStage].name)
        : 'Manual');
    text('program-run', run && run.options.label ? run.options.label : '–');
    text('program-line', running && run.line ? 'N' + run.line + '  ' + run.text[run.line - 1].trim() : '–');
    text('program-state', run ? run.state : 'IDLE');
    text('result', message || '–');
    text('results', stats.results.length ? stats.results.map(resultText).join('\n') : '–');
    text('position', measured.map(function (value) { return (value / MM).toFixed(1); }).join(' / ') + ' mm');
    text('following', robot.following.map(function (value) { return (value / MM).toFixed(2); }).join(' / ') + ' mm');
    text('tool-speed', (running && run.target ? run.target.speed * run.pace / MM : 0).toFixed(0) + ' / ' +
        (toolSpeed / MM).toFixed(0) + ' mm/s');
    text('valve', run && run.valve && running ? (sheet.down ? 'OPEN, drawing' : 'OPEN') : 'closed');
    text('counts', stats.loops + ' / ' + stats.alarms);
    text('time', (physicsTicks * TIME_STEP).toFixed(2) + ' s' + (paused ? ' (paused)' : ''));
    const errors = document.getElementById('program-errors');
    errors.textContent = programErrors.map(function (error) {
        return 'Line ' + error.line + ': ' + error.message + '.';
    }).join('\n');
    errors.hidden = programErrors.length === 0;
    syncButtons();
}

// The manual controls work while no program runs.
function syncButtons() {
    const running = !!run && run.state === 'RUNNING';
    const idle = !autoDemo && !running;
    document.getElementById('run').textContent = !autoDemo && running ? 'Stop Program' : 'Run Program';
    document.getElementById('run').disabled = autoDemo;
    for (const id of ['program', 'program-text', 'go', 'target-x', 'target-y', 'target-z', 'feed-forward', 'effort-y',
        'clear-sheet']) {
        document.getElementById(id).disabled = !idle;
    }
}

function setDemo(enabled) {
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    // A running program slows down and stops, in both directions.
    if (run && run.state === 'RUNNING') {
        run.stopping = true;
    }
    if (enabled) {
        demoStage = -1;
        demoRun = -1;
        demoWait = 0.5;
    } else {
        // By hand the machine is as it was built.
        setFeedForward(true);
        MACHINE.axes.forEach(function (axis, index) { setEffort(index, axis.effort); });
        syncEffortControl();
    }
    syncButtons();
}

function setPaused(value) {
    paused = value;
    app.systems.rigidbody.enabled = !paused;
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

// Advances the simulation by one physics tick while paused.
function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    control(TIME_STEP);
    app.systems.rigidbody.step(TIME_STEP);
    syncBodies();
    physicsTicks++;
    updateReadouts();
}

// Every collision box has a white wireframe of its size.
function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const entry of robot.parts) {
        for (const overlay of entry.overlays) {
            overlay.enabled = visible;
        }
    }
    document.getElementById('shapes').checked = visible;
}

function setPaths(visible) {
    sheet.pathsVisible = visible;
    sheet.redraw = true;
}

function resetSimulation() {
    disposeWorld();
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    app.systems.rigidbody.enabled = true;
    message = '';
    loop.reset();
    orbit.reset();
    createWorld();
    syncControls();
}

// Shows a run of a stage in the editor.
function showProgram(value) {
    const indexes = value.split('-').map(Number);
    document.getElementById('program-text').value = CartesianPrograms.stages[indexes[0]].runs[indexes[1]].text;
}

function syncControls() {
    document.getElementById('shapes').checked = true;
    document.getElementById('paths').checked = true;
    document.getElementById('pause').textContent = 'Pause';
    document.getElementById('program').value = '0-0';
    showProgram('0-0');
    MACHINE.home.forEach(function (value, index) {
        document.getElementById('target-' + MACHINE.axes[index].name.toLowerCase()).value = (value / MM).toFixed(0);
    });
    shapesVisible = true;
    setDemo(true);
    setFeedForward(true);
    syncEffortControl();
    setPhysicsShapes(true);
    updateReadouts();
}

function setupControls() {
    const program = document.getElementById('program');
    CartesianPrograms.stages.forEach(function (stage, stageIndex) {
        stage.runs.forEach(function (entry, runIndex) {
            program.add(new Option((stageIndex + 1) + (stage.runs.length > 1 ? 'ab'[runIndex] : '') + '. ' + entry.label,
                stageIndex + '-' + runIndex));
        });
    });
    program.addEventListener('change', function () { showProgram(program.value); });
    document.getElementById('run').addEventListener('click', function () {
        if (run && run.state === 'RUNNING') {
            run.stopping = true;
            return;
        }
        // The text of the editor runs with the settings of the run that it came from, if it is still that text.
        const indexes = program.value.split('-').map(Number);
        const entry = CartesianPrograms.stages[indexes[0]].runs[indexes[1]];
        const text = document.getElementById('program-text').value;
        stats.results = [];
        startProgram(text, { name: 'manual', label: text === entry.text ? entry.label : 'Program', clear: true,
            measure: text === entry.text ? entry.measure : 'contour', ink: entry.ink });
    });
    document.getElementById('go').addEventListener('click', function () {
        const words = MACHINE.axes.map(function (axis) {
            return axis.name + document.getElementById('target-' + axis.name.toLowerCase()).value.trim();
        });
        stats.results = [];
        startProgram('G0 ' + words.join(' '), { name: 'manual', label: 'Rapid move', measure: 'none' });
    });
    document.getElementById('clear-sheet').addEventListener('click', clearSheet);
    document.getElementById('feed-forward').addEventListener('change', function (event) {
        setFeedForward(event.target.checked);
    });
    const effort = document.getElementById('effort-y');
    effort.addEventListener('input', function () {
        setEffort(1, Number(effort.value));
        syncEffortControl();
    });
    document.getElementById('demo').addEventListener('change', function (event) { setDemo(event.target.checked); });
    document.getElementById('shapes').addEventListener('change', function (event) { setPhysicsShapes(event.target.checked); });
    document.getElementById('paths').addEventListener('change', function (event) { setPaths(event.target.checked); });
    document.getElementById('pause').addEventListener('click', function () { setPaused(!paused); });
    document.getElementById('step').addEventListener('click', stepOnce);
    document.getElementById('reset').addEventListener('click', resetSimulation);
    syncControls();
}

function createCharts() {
    return TimeCharts.create(document.getElementById('charts'), {
        seconds: CHART_SECONDS,
        series: [
            { label: 'Plan', name: 'Planned speed', color: COLORS.plan },
            { label: 'Tool', name: 'Tool point', color: COLORS.tool },
            { label: 'X', name: 'X axis', color: COLORS.X },
            { label: 'Y', name: 'Y axis', color: COLORS.Y },
            { label: 'Z', name: 'Z axis', color: COLORS.Z }
        ],
        charts: [
            { key: 'speed', title: 'Speed of the tool point', unit: 'm/s', range: [-0.05, 0.75],
                ticks: [0, 0.25, 0.5, 0.75], series: [0, 1] },
            { key: 'error', title: 'Axis behind its command', unit: 'mm',
                scales: [1, 2, 5, 10, 20, 50], series: [2, 3, 4] }
        ]
    });
}

function resizeCanvas() {
    const bounds = canvas.parentElement.getBoundingClientRect();
    app.resizeCanvas(Math.round(bounds.width), Math.round(bounds.height));
}

// The mass that Bullet has for a body (kg).
function bodyMass(entity) {
    const body = entity.rigidbody.body;
    if (typeof body.getInvMass === 'function') {
        const inverse = body.getInvMass();
        return inverse > 0 ? 1 / inverse : 0;
    }
    return entity.rigidbody.mass;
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

// The tests of this stack use the page through this object.
window.sample = {
    TIME_STEP, GRAVITY, SOLVER_ITERATIONS, DEG, MM, MACHINE, SPEED_MARGIN, READY, STOP_SECONDS, BED, PLATE, PLATE_TOP, RAIL,
    BRIDGE, BEAM_HEIGHT, CARRIAGE, SLIDE, INK, PATH_COLOR, COLORS, CHART_SECONDS, CHART_TICKS,
    DEMO_RUN_SECONDS, DEMO_STAGE_SECONDS, DEMO_ALARM_SECONDS, VIEW, PLAYCANVAS_VERSION, AMMO_URLS,
    GCode, MotionPlanner, CartesianPrograms,
    get app() { return app; },
    get device() { return device; },
    get camera() { return camera; },
    get charts() { return charts; },
    get robot() { return robot; },
    get sheet() { return sheet; },
    get stats() { return stats; },
    get run() { return run; },
    get programErrors() { return programErrors; },
    get message() { return message; },
    get feedForward() { return feedForward; },
    get toolSpeed() { return toolSpeed; },
    get physicsTicks() { return physicsTicks; },
    get autoDemo() { return autoDemo; },
    get paused() { return paused; },
    get shapesVisible() { return shapesVisible; },
    get demoStage() { return demoStage; },
    get demoRun() { return demoRun; },
    scenePoint, toScene, toMachine, measuredPosition, commandPosition, physicalTip, startProgram, runStageRun,
    resultText, sheetPixel, drawSheet, clearSheet, setDemo, setPaused, stepOnce, setPhysicsShapes, setPaths,
    resetSimulation, updateReadouts, bodyMass, counts,
    // Steps the physics. `inspect` ends the run when it returns true. Returns
    // the simulated seconds.
    advanceFixed(seconds, inspect) {
        const steps = Math.round(seconds / TIME_STEP);
        for (let index = 0; index < steps; index++) {
            stepPhysics(TIME_STEP);
            if (inspect && inspect(index) === true) {
                return (index + 1) * TIME_STEP;
            }
        }
        return seconds;
    },
    // One rendered frame of `milliseconds` for the fixed-step loop.
    advanceFrame(milliseconds) {
        loop.advance(milliseconds / 1000);
    },
    stopLoop() { manualMode = true; loop.stop(); },
    startLoop() { manualMode = false; loop.start(); }
};

async function init() {
    await loadAmmo();
    const graphics = await createApp(canvas, new URLSearchParams(location.search).get('renderer') || 'auto');
    app = graphics.app;
    device = graphics.device;
    app.start();
    configurePhysics(app, TIME_STEP);
    app.systems.rigidbody.dynamicsWorld.getSolverInfo().set_m_numIterations(SOLVER_ITERATIONS);
    app.systems.rigidbody.gravity.set(0, -GRAVITY, 0);
    createMaterials();
    setupStage();
    sheetSurface = createSheetSurface();
    charts = createCharts();
    createWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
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
        sheetSurface.texture.destroy();
    });
    setupControls();
    document.getElementById('status').textContent =
        (device.isWebGPU ? 'WebGPU' : 'WebGL 2') + ' | PlayCanvas ' +
        PLAYCANVAS_VERSION + ' | Ammo.js | Physics: 240 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
