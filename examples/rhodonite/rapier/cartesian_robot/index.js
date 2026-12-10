import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    RHODONITE_VERSION, RAPIER_VERSION, RAPIER_URL, FixedStepLoop,
    addVector, createApp, createMaterial, createMesh, createStage, disposeEntities, dot,
    loadRapier, mirrorPoint, refreshEntities, render, rotateVector, subtractVector
} from '../rhodonite-rapier-common.js?v=20261211a';

const TIME_STEP = 1 / 240;
const GRAVITY = 9.81;
const MM = 0.001;
const MACHINE = CartesianPrograms.machine;
// A motor may run this much faster than the speed of its axis to catch up.
const SPEED_MARGIN = 1.3;
// A program has ended when its last move is over, every axis is this near
// (m) to its command and the tool point is this slow (m/s).
const READY = { position: 0.0003, speed: 0.005 };
// Stop Program slows the tool down along its path in this time (s).
const STOP_SECONDS = 0.25;
// The velocity motor of a Rapier joint is a soft constraint: with the
// force-based model it gives in by 1 / (damping * step) m/s for every N s of
// impulse. With this damping a motor holds its speed as stiffly as the motor
// of a Havok joint does, until it reaches its largest force.
const MOTOR_DAMPING = 1e6;
// Solver iterations of the Rapier world.
const SOLVER_ITERATIONS = 16;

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
// Nothing of the machine touches anything: the nozzle stays above the plate.
// A collider of group 1 with an empty mask has no contacts.
const NO_CONTACTS = (1 << 16) | 0;

const canvas = document.getElementById('c');
// The floor, its grid and the sheet on the plate stay when the world is rebuilt.
const staticEntities = [];
// Materials by color; they are made once and shared.
const materials = {};
let app;
let stage;
let world;
let loop;
let manualMode = false;
let lastFrameTime = 0;
// The render entities of the machine, deleted on reset.
let entities = [];
let charts;
let robot;
let sheet;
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
    loop?.stop();
}

function point(x, y, z) {
    return { x, y, z };
}

function scale(vector, factor) {
    return point(vector.x * factor, vector.y * factor, vector.z * factor);
}

function materialOf(hex) {
    if (!materials[hex]) {
        materials[hex] = createMaterial(app.engine, hex);
    }
    return materials[hex];
}

function syncEntity(entity, position, rotation) {
    entity.position = Rn.Vector3.fromCopy3(position.x, position.y, position.z);
    entity.rotation = Rn.Quaternion.fromCopy4(rotation.x, rotation.y, rotation.z, rotation.w);
}

// A point given in the frame of a Rapier body, in the frame of Rapier.
function worldPoint(body, local) {
    return addVector(body.translation(), rotateVector(local, body.rotation()));
}

// A point of the machine ([x, y, z] in m, Z up) in the left-handed scene of
// the Babylon.js sample, where Y is up. So X, Y and Z of the machine look
// from above as they do on a drawing. mirrorPoint takes a point of that
// scene into the frame of Rhodonite and Rapier, and back.
function toScene(values) {
    return point(values[0] - MACHINE.axes[0].travel / 2, PLATE_TOP + values[2],
        values[1] - MACHINE.axes[1].travel / 2);
}

function toMachine(vector) {
    return [vector.x + MACHINE.axes[0].travel / 2, vector.z + MACHINE.axes[1].travel / 2, vector.y - PLATE_TOP];
}

function createStaticScene() {
    staticEntities.push(createMesh(app.engine, {
        type: 'box', size: point(6, 0.10, 6), position: point(0, -0.05, 0),
        material: createMaterial(app.engine, '#e2e8f0')
    }));
    // The lines of the floor every half metre.
    const grid = createMaterial(app.engine, '#bac7d8', { lighting: false });
    for (let index = -6; index <= 6; index++) {
        staticEntities.push(
            createMesh(app.engine, { type: 'box', size: point(0.003, 0.002, 6), position: point(index / 2, 0.002, 0), material: grid }),
            createMesh(app.engine, { type: 'box', size: point(6, 0.002, 0.003), position: point(0, 0.002, index / 2), material: grid }));
    }
}

// The machine. A part is one Rapier body of boxes: [{ size: [x, y, z],
// center: [x, y, z], mass }], given in the left-handed frame of the
// Babylon.js sample. The boxes are its colliders, and each collider has the
// mass of its box, so Rapier gives the body its mass, its centre of mass and
// its moments of inertia from them, as the Babylon.js sample computes them.
function createRobot() {
    const bodies = [];
    const visuals = [];
    const overlays = [];
    const home = toScene(MACHINE.home);
    const identity = { x: 0, y: 0, z: 0, w: 1 };

    function part(name, color, position, boxes, dynamic) {
        const at = mirrorPoint(position);
        const description = dynamic ? RAPIER.RigidBodyDesc.dynamic() : RAPIER.RigidBodyDesc.fixed();
        description.setTranslation(at.x, at.y, at.z);
        if (dynamic) {
            description.setLinearDamping(0).setAngularDamping(0.1).setCanSleep(false);
        }
        const body = world.createRigidBody(description);
        body.userData = { name: name };
        const colliders = boxes.map(function (box) {
            const local = mirrorPoint(point(box.center[0], box.center[1], box.center[2]));
            const collider = RAPIER.ColliderDesc.cuboid(box.size[0] / 2, box.size[1] / 2, box.size[2] / 2)
                .setTranslation(local.x, local.y, local.z)
                .setCollisionGroups(NO_CONTACTS);
            if (dynamic) {
                collider.setMass(box.mass);
            } else {
                collider.setDensity(0);
            }
            const size = point(box.size[0], box.size[1], box.size[2]);
            const entity = createMesh(app.engine, { type: 'box', size: size, material: materialOf(box.color || color) });
            const overlay = createMesh(app.engine, { type: 'box', size: size, material: materials.shape });
            entities.push(entity, overlay);
            visuals.push({ body: body, entity: entity, local: local, rotation: identity });
            overlays.push({ body: body, entity: overlay, local: local, rotation: identity });
            return world.createCollider(collider, body);
        });
        const record = { name: name, body: body, colliders: colliders, boxes: boxes };
        bodies.push(record);
        return record;
    }

    const travelX = MACHINE.axes[0].travel;
    const travelY = MACHINE.axes[1].travel;
    const railTop = BED.height + RAIL.height;
    // The bed with its two rails and the plate: one body that does not move.
    const bed = part('bed', '#48576b', point(0, BED.height / 2, 0), [
        { size: [BED.width, BED.height, BED.depth], center: [0, 0, 0] },
        { size: [RAIL.width, RAIL.height, BED.depth], center: [-RAIL.x, BED.height / 2 + RAIL.height / 2, 0], color: '#8f9cad' },
        { size: [RAIL.width, RAIL.height, BED.depth], center: [RAIL.x, BED.height / 2 + RAIL.height / 2, 0], color: '#8f9cad' },
        { size: [travelX + 2 * PLATE.margin, PLATE.thickness, travelY + 2 * PLATE.margin],
            center: [0, BED.height / 2 + PLATE.thickness / 2, 0], color: '#f4f6f9' }
    ], false);
    const beam = BRIDGE.beam;
    const upright = BRIDGE.upright;
    const uprightCenter = railTop + upright.height / 2 - BEAM_HEIGHT;
    const bridge = part('bridge', '#387ace', point(0, BEAM_HEIGHT, home.z + BRIDGE.behind), [
        { size: [beam.length, beam.height, beam.depth], center: [0, 0, 0], mass: beam.mass },
        { size: [upright.width, upright.height, upright.depth], center: [-RAIL.x, uprightCenter, 0], mass: upright.mass },
        { size: [upright.width, upright.height, upright.depth], center: [RAIL.x, uprightCenter, 0], mass: upright.mass }
    ], true);
    const carriage = part('carriage', '#e89538',
        point(home.x, BEAM_HEIGHT, home.z + SLIDE.depth / 2 + CARRIAGE.depth / 2), [
            { size: [CARRIAGE.width, CARRIAGE.height, CARRIAGE.depth], center: [0, 0, 0], mass: CARRIAGE.mass }
        ], true);
    const slide = part('slide', '#20a69a', point(home.x, home.y + SLIDE.nozzle + SLIDE.height / 2, home.z), [
        { size: [SLIDE.width, SLIDE.height, SLIDE.depth], center: [0, 0, 0], mass: SLIDE.mass }
    ], true);
    // The nozzle is only drawn.
    const nozzle = Rn.MeshHelper.createCylinder(app.engine, {
        radiusTop: 0.008, radiusBottom: 0.0015, height: SLIDE.nozzle, radialSegments: 16, material: materialOf('#c4ccd6')
    });
    entities.push(nozzle);
    visuals.push({ body: slide.body, entity: nozzle, local: point(0, -SLIDE.height / 2 - SLIDE.nozzle / 2, 0), rotation: identity });

    // An axis is a prismatic joint of Rapier with a velocity motor of limited
    // force. Its position is the coordinate of the machine: the points that
    // the joint holds together lie at one place when the coordinate is 0.
    function axis(index, parent, child, sceneDirection) {
        const spec = MACHINE.axes[index];
        const direction = mirrorPoint(sceneDirection);
        // The bodies are not turned, so a point of the world minus the
        // position of a body is a point in the frame of that body.
        const anchorA = subtractVector(subtractVector(child.body.translation(), scale(direction, MACHINE.home[index])),
            parent.body.translation());
        const anchorB = point(0, 0, 0);
        const data = RAPIER.JointData.prismatic(anchorA, anchorB, direction);
        data.limitsEnabled = true;
        data.limits = [0, spec.travel];
        const joint = world.createImpulseJoint(data, parent.body, child.body, true);
        joint.setLimits(0, spec.travel);
        joint.setContactsEnabled(false);
        joint.configureMotorModel(RAPIER.MotorModel.ForceBased);
        joint.configureMotorVelocity(0, MOTOR_DAMPING);
        joint.setMotorMaxForce(spec.effort);
        return { spec: spec, index: index, joint: joint, parent: parent, child: child, direction: direction,
            anchorA: anchorA, anchorB: anchorB, effort: spec.effort, command: MACHINE.home[index], feedRate: 0 };
    }
    const axes = [
        axis(0, bridge, carriage, point(1, 0, 0)),
        axis(1, bed, bridge, point(0, 0, 1)),
        axis(2, carriage, slide, point(0, 1, 0))
    ];
    return { axes: axes, bodies: bodies, visuals: visuals, overlays: overlays, slide: slide, following: [0, 0, 0] };
}

// The sheet on the plate: a texture with the programmed paths and with the
// lines that the tool has drawn. A canvas of 2D is drawn as in the Babylon.js
// sample, and the part of it that changed is copied into a texture of
// Rhodonite once for each rendered frame. It is made once and cleared on reset.
function createSheet() {
    const width = MACHINE.axes[0].travel + 2 * PLATE.margin;
    const height = MACHINE.axes[1].travel + 2 * PLATE.margin;
    const drawing = document.createElement('canvas');
    drawing.width = Math.round(width * INK.pixelsPerMeter);
    drawing.height = Math.round(height * INK.pixelsPerMeter);
    const context = drawing.getContext('2d', { willReadFrequently: true });
    context.lineCap = 'round';
    context.lineJoin = 'round';
    const texture = new Rn.Texture(app.engine);
    texture.allocate({ width: drawing.width, height: drawing.height, format: Rn.TextureFormat.RGBA8, mipLevelCount: 1 });
    const sampler = new Rn.Sampler(app.engine, {
        minFilter: Rn.TextureParameter.Linear, magFilter: Rn.TextureParameter.Linear,
        wrapS: Rn.TextureParameter.ClampToEdge, wrapT: Rn.TextureParameter.ClampToEdge
    });
    sampler.create();
    const look = Rn.MaterialHelper.createPbrUberMaterial(app.engine, { isLighting: false, isShadow: false });
    look.setParameter('baseColorFactor', Rn.Vector4.fromCopy4(1, 1, 1, 1));
    look.setTextureParameter('baseColorTexture', texture, sampler);
    look.alphaMode = Rn.AlphaMode.Blend;
    look.zWriteWhenBlend = false;
    // The plane lies in XZ. With its texture coordinates flipped in V, the top
    // of the canvas is at -Z of Rhodonite, which is +Z of the left-handed
    // scene and +Y of the machine.
    const mesh = Rn.MeshHelper.createPlane(app.engine, { width: width, height: height, uSpan: 1, vSpan: 1,
        isUVRepeat: false, flipTextureCoordinateY: true, material: look });
    mesh.position = Rn.Vector3.fromCopy3(0, PLATE_TOP + 0.0004, 0);
    staticEntities.push(mesh);
    // paths: the programmed moves that are shown. strokes: the drawn lines,
    // { color, points: [[x, y] in m of the machine] }. drawn: the stroke and
    // the point up to which the canvas shows them. dirty: the pixels of the
    // canvas that the texture does not show yet [x0, y0, x1, y1].
    return { canvas: drawing, texture: texture, material: look, mesh: mesh, context: context, width: width, height: height,
        paths: [], strokes: [], drawn: [0, 0], redraw: true, down: false, pathsVisible: true, dirty: null, uploads: 0 };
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
function sheetPixel(values) {
    return [(values[0] + PLATE.margin) * INK.pixelsPerMeter,
        (MACHINE.axes[1].travel + PLATE.margin - values[1]) * INK.pixelsPerMeter];
}

function markDirty(x0, y0, x1, y1) {
    const dirty = sheet.dirty;
    sheet.dirty = dirty ? [Math.min(dirty[0], x0), Math.min(dirty[1], y0), Math.max(dirty[2], x1), Math.max(dirty[3], y1)]
        : [x0, y0, x1, y1];
}

// Copies the pixels of the canvas that changed into the texture.
function uploadSheet() {
    if (!sheet.dirty) {
        return;
    }
    const x0 = Math.max(0, Math.floor(sheet.dirty[0]));
    const y0 = Math.max(0, Math.floor(sheet.dirty[1]));
    const x1 = Math.min(sheet.canvas.width, Math.ceil(sheet.dirty[2]));
    const y1 = Math.min(sheet.canvas.height, Math.ceil(sheet.dirty[3]));
    sheet.dirty = null;
    if (x1 <= x0 || y1 <= y0) {
        return;
    }
    const image = sheet.context.getImageData(x0, y0, x1 - x0, y1 - y0);
    const data = new Uint8Array(image.data.buffer);
    sheet.uploads++;
    if (app.renderer === 'WebGPU') {
        sheet.texture.loadImageToMipLevel({ mipLevel: 0, xOffset: x0, yOffset: y0, width: x1 - x0, height: y1 - y0,
            rowSizeByPixel: x1 - x0, data: data, type: Rn.ComponentType.UnsignedByte }).catch(reportError);
        return;
    }
    // With WebGL 2, loadImageToMipLevel of Rhodonite 0.27 copies the pixels
    // one by one before it hands them to WebGL: 2.6 s for the whole sheet in
    // headless Chrome. So the pixels go to the WebGL texture of the Rhodonite
    // texture directly, on the texture unit that Rhodonite uses for uploads
    // and leaves unbound.
    const gl = canvas.getContext('webgl2');
    const active = gl.getParameter(gl.ACTIVE_TEXTURE);
    gl.activeTexture(gl.TEXTURE15);
    gl.bindTexture(gl.TEXTURE_2D, app.engine.webglResourceRepository.getWebGLResource(sheet.texture._textureResourceUid));
    gl.texSubImage2D(gl.TEXTURE_2D, 0, x0, y0, x1 - x0, y1 - y0, gl.RGBA, gl.UNSIGNED_BYTE, data);
    gl.bindTexture(gl.TEXTURE_2D, null);
    gl.activeTexture(active);
}

// Draws what is new on the sheet, once for each rendered frame.
function drawSheet() {
    const context = sheet.context;
    if (sheet.redraw) {
        context.clearRect(0, 0, sheet.canvas.width, sheet.canvas.height);
        if (sheet.pathsVisible) {
            context.strokeStyle = PATH_COLOR;
            context.lineWidth = INK.pathWidth * INK.pixelsPerMeter;
            for (const path of sheet.paths) {
                context.setLineDash(path.rapid ? [10, 10] : []);
                context.beginPath();
                path.points.forEach(function (values, index) {
                    const pixel = sheetPixel(values);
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
        markDirty(0, 0, sheet.canvas.width, sheet.canvas.height);
    }
    context.lineWidth = INK.width * INK.pixelsPerMeter;
    const reach = context.lineWidth / 2 + 2;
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
                markDirty(to[0] - reach, to[1] - reach, to[0] + reach, to[1] + reach);
            } else {
                const from = sheetPixel(stroke.points[sheet.drawn[1] - 1]);
                context.moveTo(from[0], from[1]);
                context.lineTo(to[0], to[1]);
                context.stroke();
                markDirty(Math.min(from[0], to[0]) - reach, Math.min(from[1], to[1]) - reach,
                    Math.max(from[0], to[0]) + reach, Math.max(from[1], to[1]) + reach);
            }
            sheet.drawn[1]++;
        }
        if (sheet.drawn[0] === sheet.strokes.length - 1) {
            break;
        }
        sheet.drawn = [sheet.drawn[0] + 1, 0];
    }
    uploadSheet();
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

function createWorld() {
    world = new RAPIER.World({ x: 0, y: -GRAVITY, z: 0 });
    world.timestep = TIME_STEP;
    world.integrationParameters.numSolverIterations = SOLVER_ITERATIONS;
    entities = [];
    run = null;
    programErrors = [];
    lastTip = null;
    toolSpeed = 0;
    feedForward = true;
    robot = createRobot();
    clearSheet();
    stats = freshStats();
    charts.clear();
    refreshEntities(app, staticEntities.concat(entities));
}

// Position of an axis as the bodies have it (m).
function measureAxis(axis) {
    const offset = subtractVector(worldPoint(axis.child.body, axis.anchorB), worldPoint(axis.parent.body, axis.anchorA));
    return dot(offset, rotateVector(axis.direction, axis.parent.body.rotation()));
}

function measuredPosition() {
    return robot.axes.map(measureAxis);
}

function commandPosition() {
    return robot.axes.map(function (axis) { return axis.command; });
}

// The tip of the nozzle as the bodies have it, as a point of the machine.
function physicalTip() {
    return toMachine(mirrorPoint(worldPoint(robot.slide.body, point(0, -SLIDE.height / 2 - SLIDE.nozzle, 0))));
}

function setEffort(index, effort) {
    const axis = robot.axes[index];
    axis.effort = effort;
    axis.joint.setMotorMaxForce(effort);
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
    const stageEntry = CartesianPrograms.stages[stageIndex];
    const entry = stageEntry.runs[runIndex];
    setFeedForward(entry.feedForward !== false);
    MACHINE.axes.forEach(function (axis, index) {
        setEffort(index, entry.effort && entry.effort[axis.name] !== undefined ? entry.effort[axis.name] : axis.effort);
    });
    syncEffortControl();
    if (runIndex === 0) {
        stats.results = [];
    }
    document.getElementById('program-text').value = entry.text;
    return startProgram(entry.text, Object.assign({ name: stageEntry.key, stage: stageEntry, index: runIndex }, entry));
}

// Largest distance of the drawn points from the straight line between the
// first and the last of them (m).
function offLine(strokes) {
    const points = [];
    strokes.forEach(function (stroke) { stroke.points.forEach(function (values) { points.push(values); }); });
    if (points.length < 2) {
        return 0;
    }
    const first = points[0];
    const last = points[points.length - 1];
    const dx = last[0] - first[0];
    const dy = last[1] - first[1];
    const length = Math.hypot(dx, dy);
    let largest = 0;
    for (const values of points) {
        largest = Math.max(largest, Math.abs((values[0] - first[0]) * dy - (values[1] - first[1]) * dx) / length);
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

// Runs before every physics step: the program, the Auto Demo and the servo
// of every axis, which sets the target speed of its velocity motor.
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
        axis.joint.configureMotorVelocity(velocity, MOTOR_DAMPING);
    });
    if (physicsTicks % CHART_TICKS === 0) {
        const going = run && run.state === 'RUNNING' && run.target;
        charts.push({
            time: physicsTicks * TIME_STEP,
            speed: [going ? run.target.speed * run.pace : 0, toolSpeed, null, null, null],
            error: [null, null].concat(robot.following.map(function (value) { return value / MM; }))
        });
    }
}

// One physics tick: the controller, then the Rapier step.
function physicsTick() {
    control(TIME_STEP);
    world.step();
    physicsTicks++;
}

function stepPhysics() {
    if (!paused) {
        physicsTick();
    }
}

function syncVisuals() {
    for (const list of [robot.visuals, robot.overlays]) {
        for (const entry of list) {
            const rotation = entry.body.rotation();
            syncEntity(entry.entity, worldPoint(entry.body, entry.local), rotation);
        }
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
    const going = run && run.state === 'RUNNING';
    text('demo-stage', autoDemo
        ? (demoStage < 0 ? 'Starting' : (demoStage + 1) + ' of ' + stages.length + ': ' + stages[demoStage].name)
        : 'Manual');
    text('program-run', run && run.options.label ? run.options.label : '–');
    text('program-line', going && run.line ? 'N' + run.line + '  ' + run.text[run.line - 1].trim() : '–');
    text('program-state', run ? run.state : 'IDLE');
    text('result', message || '–');
    text('results', stats.results.length ? stats.results.map(resultText).join('\n') : '–');
    text('position', measured.map(function (value) { return (value / MM).toFixed(1); }).join(' / ') + ' mm');
    text('following', robot.following.map(function (value) { return (value / MM).toFixed(2); }).join(' / ') + ' mm');
    text('tool-speed', (going && run.target ? run.target.speed * run.pace / MM : 0).toFixed(0) + ' / ' +
        (toolSpeed / MM).toFixed(0) + ' mm/s');
    text('valve', run && run.valve && going ? (sheet.down ? 'OPEN, drawing' : 'OPEN') : 'closed');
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
    const going = !!run && run.state === 'RUNNING';
    const idle = !autoDemo && !going;
    document.getElementById('run').textContent = !autoDemo && going ? 'Stop Program' : 'Run Program';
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
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

// Advances the simulation by one physics tick while paused.
function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    physicsTick();
    syncVisuals();
    updateReadouts();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const overlay of robot.overlays) {
        overlay.entity.getSceneGraph().isVisible = visible;
    }
    document.getElementById('shapes').checked = visible;
}

function setPaths(visible) {
    sheet.pathsVisible = visible;
    sheet.redraw = true;
}

function disposeWorld() {
    app.renderPass.clearEntities();
    disposeEntities(app.engine, entities);
    entities = [];
    world?.free();
    world = null;
}

function resetSimulation() {
    disposeWorld();
    physicsTicks = 0;
    autoDemo = false;
    paused = false;
    message = '';
    loop.reset();
    stage.resetCamera();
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
    sheet.pathsVisible = true;
    document.getElementById('pause').textContent = 'Pause';
    document.getElementById('program').value = '0-0';
    showProgram('0-0');
    MACHINE.home.forEach(function (value, index) {
        document.getElementById('target-' + MACHINE.axes[index].name.toLowerCase()).value = (value / MM).toFixed(0);
    });
    setDemo(true);
    setFeedForward(true);
    syncEffortControl();
    setPhysicsShapes(true);
    syncVisuals();
    updateReadouts();
}

function setupControls() {
    const program = document.getElementById('program');
    CartesianPrograms.stages.forEach(function (stageEntry, stageIndex) {
        stageEntry.runs.forEach(function (entry, runIndex) {
            program.add(new Option((stageIndex + 1) + (stageEntry.runs.length > 1 ? 'ab'[runIndex] : '') + '. ' + entry.label,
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

function counts() {
    return {
        bodies: world.bodies.len(),
        colliders: world.colliders.len(),
        joints: world.impulseJoints.len(),
        renderEntities: staticEntities.length + entities.length,
        overlays: robot.overlays.length
    };
}

// The state and functions that tests/rhodonite-rapier/cartesian_robot.js uses.
window.sample = {
    TIME_STEP, GRAVITY, MM, MACHINE, STOP_SECONDS, BED, RAIL, BRIDGE, CARRIAGE, SLIDE, PLATE_TOP,
    MOTOR_DAMPING, SOLVER_ITERATIONS, RHODONITE_VERSION, RAPIER_VERSION, RAPIER_URL,
    get app() { return app; },
    get stage() { return stage; },
    get world() { return world; },
    get robot() { return robot; },
    get sheet() { return sheet; },
    get run() { return run; },
    get stats() { return stats; },
    get programErrors() { return programErrors; },
    get message() { return message; },
    get feedForward() { return feedForward; },
    get toolSpeed() { return toolSpeed; },
    get autoDemo() { return autoDemo; },
    get paused() { return paused; },
    get physicsTicks() { return physicsTicks; },
    get shapesVisible() { return shapesVisible; },
    get demoStage() { return demoStage; },
    get charts() { return charts; },
    get renderer() { return app.renderer; },
    resetSimulation,
    setDemo,
    setPhysicsShapes,
    setPaused,
    startProgram,
    runStageRun,
    measuredPosition,
    commandPosition,
    physicalTip,
    sheetPixel,
    updateReadouts,
    syncVisuals,
    counts,
    // Fixed physics ticks; stops early when `inspect` returns true, and
    // returns the time that passed (s).
    advanceFixed(seconds, inspect) {
        const steps = Math.round(seconds / TIME_STEP);
        for (let index = 0; index < steps; index++) {
            stepPhysics();
            if (inspect && inspect(index) === true) {
                return (index + 1) * TIME_STEP;
            }
        }
        return seconds;
    },
    // One rendered frame of `milliseconds` for the fixed-step loop.
    advanceFrame(milliseconds) {
        const wasRunning = loop.running;
        loop.start();
        loop.advance(milliseconds / 1000);
        if (!wasRunning) loop.stop();
        syncVisuals();
        updateReadouts();
    },
    stopLoop() {
        manualMode = true;
        loop.stop();
    },
    startLoop() {
        manualMode = false;
        loop.start();
    }
};

async function init() {
    await loadRapier();
    const renderer = new URLSearchParams(location.search).get('renderer') || 'auto';
    app = await createApp(canvas, renderer);
    // The camera stands where the operator does: in front of X0 Y0.
    stage = createStage(app, canvas, { alpha: -Math.PI / 2 - 0.5, beta: 0.9, radius: 1.5, target: [0, 0.10, 0],
        fov: 0.8, nearest: 0.7, farthest: 8 });
    stage.camera.getCamera().zNear = 0.02;
    materials.shape = createMaterial(app.engine, '#ff2bd6', { wireframe: true });
    createStaticScene();
    sheet = createSheet();
    charts = createCharts();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    createWorld();
    setupControls();
    app.engine.startRenderLoop(function (time) {
        if (!lastFrameTime) lastFrameTime = time;
        const delta = Math.min((time - lastFrameTime) / 1000, 0.1);
        lastFrameTime = time;
        if (!manualMode) loop.advance(delta);
        syncVisuals();
        updateReadouts();
        render(app);
    });
    document.getElementById('status').textContent = app.renderer + ' | Rhodonite ' + RHODONITE_VERSION +
        ' | Rapier ' + RAPIER_VERSION + ' | Physics: 240 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
