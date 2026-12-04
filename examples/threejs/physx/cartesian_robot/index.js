import { THREE, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage, ShapeViewer, material,
    syncObject, disposeObject, objectCount, setMassFrame, bodyPose, pointFromLeftHanded, pointToLeftHanded,
    rotationToLeftHanded, leftHandedView } from '../physx-common.js';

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
// Position and velocity iterations of the articulation solver.
const SOLVER_ITERATIONS = [4, 1];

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

const canvas = document.getElementById('c');
let stage;
let world;
// Every mesh and line of the machine, released on reset.
let group;
let viewer;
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
let running = false;
let lastFrame = null;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    running = false;
}

function rotate(vector, quaternion) {
    const result = new LeftHanded.Vector3();
    vector.rotateByQuaternionToRef(quaternion, result);
    return result;
}

// A point given in the frame of a body, in the left-handed scene of the
// Babylon.js sample.
function worldPoint(body, local) {
    const pose = bodyPose(body);
    return pointToLeftHanded(pose.position).add(rotate(local, rotationToLeftHanded(pose.rotation)));
}

function leftHandedPoint(values) {
    return new LeftHanded.Vector3(values[0], values[1], values[2]);
}

// A point of the machine ([x, y, z] in m, Z up) in the left-handed scene of
// the Babylon.js sample, where Y is up. So X, Y and Z of the machine look
// from above as they do on a drawing; physx-common.js mirrors the scene into
// the right-handed frame of three.js and PhysX.
function toScene(point) {
    return new LeftHanded.Vector3(point[0] - MACHINE.axes[0].travel / 2, PLATE_TOP + point[2],
        point[1] - MACHINE.axes[1].travel / 2);
}

function toMachine(vector) {
    return [vector.x + MACHINE.axes[0].travel / 2, vector.z + MACHINE.axes[1].travel / 2, vector.y - PLATE_TOP];
}

// The lines of the floor every half metre that the 1 m grid of the stage
// lacks, so the floor looks as in the Babylon.js sample.
function createHalfMetreGrid() {
    const points = [];
    for (let i = -5; i <= 5; i += 2) {
        points.push(i / 2, 0.002, -3, i / 2, 0.002, 3, -3, 0.002, i / 2, 3, 0.002, i / 2);
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.Float32BufferAttribute(points, 3));
    group.add(new THREE.LineSegments(geometry, new THREE.LineBasicMaterial({ color: 0xa3b1c2 })));
}

// The machine is one articulation of PhysX on the fixed bed: the bridge slides
// on the bed, the carriage on the bridge and the slide on the carriage. A
// part is a link of boxes: [{ size: [x, y, z], center: [x, y, z], mass }], in
// the left-handed frame of the link. The boxes are its collision shapes, and
// they give its mass, its centre of mass and its moments of inertia. The
// boxes of this sample lie so that their axes are the principal axes of the
// body.
function createRobot() {
    const articulation = new Articulation(world, SOLVER_ITERATIONS);
    const bodies = [];
    const parts = [];
    const home = toScene(MACHINE.home);

    // A box mesh with more boxes that are drawn with it. `boxes` are the
    // shapes of the body; the first one is the mesh itself.
    function part(name, color, parent, position, boxes, dynamic) {
        const shapes = boxes.map(function (box) {
            // Nothing of the machine touches anything: the nozzle stays above the plate.
            return { type: 'box', size: box.size, offset: pointFromLeftHanded(leftHandedPoint(box.center)), group: 1, mask: 0 };
        });
        const link = articulation.addLink(name, parent, pointFromLeftHanded(position), new THREE.Quaternion(), null,
            shapes, [0, 0.1]);
        if (dynamic) {
            const mass = boxes.reduce(function (sum, box) { return sum + box.mass; }, 0);
            const center = [0, 1, 2].map(function (axis) {
                return boxes.reduce(function (sum, box) { return sum + box.mass * box.center[axis]; }, 0) / mass;
            });
            // PhysX takes the moments of inertia in kg m^2, not for a mass of 1 as Havok does.
            const inertia = [0, 1, 2].map(function (axis) {
                const a = (axis + 1) % 3;
                const b = (axis + 2) % 3;
                return boxes.reduce(function (sum, box) {
                    const offset = Math.pow(box.center[a] - center[a], 2) + Math.pow(box.center[b] - center[b], 2);
                    return sum + box.mass * ((box.size[a] * box.size[a] + box.size[b] * box.size[b]) / 12 + offset);
                }, 0);
            });
            setMassFrame(link, mass, pointFromLeftHanded(leftHandedPoint(center)), new THREE.Quaternion(),
                new THREE.Vector3(inertia[0], inertia[1], inertia[2]));
        }
        const first = boxes[0];
        const look = material(color);
        const object = new THREE.Mesh(new THREE.BoxGeometry(first.size[0], first.size[1], first.size[2]), look);
        object.castShadow = dynamic;
        object.receiveShadow = !dynamic;
        boxes.slice(1).forEach(function (box) {
            const child = new THREE.Mesh(new THREE.BoxGeometry(box.size[0], box.size[1], box.size[2]),
                box.color ? material(box.color) : look);
            child.position.copy(pointFromLeftHanded(leftHandedPoint(box.center)));
            child.castShadow = dynamic;
            child.receiveShadow = !dynamic;
            object.add(child);
        });
        syncObject(link.actor, object);
        group.add(object);
        bodies.push(link);
        parts.push({ body: link, object: object });
        return { link: link, object: object };
    }

    const travelX = MACHINE.axes[0].travel;
    const travelY = MACHINE.axes[1].travel;
    const railTop = BED.height + RAIL.height;
    // The bed with its two rails and the plate: the fixed root of the articulation.
    const bed = part('bed', '#48576b', null, new LeftHanded.Vector3(0, BED.height / 2, 0), [
        { size: [BED.width, BED.height, BED.depth], center: [0, 0, 0] },
        { size: [RAIL.width, RAIL.height, BED.depth], center: [-RAIL.x, BED.height / 2 + RAIL.height / 2, 0], color: '#8f9cad' },
        { size: [RAIL.width, RAIL.height, BED.depth], center: [RAIL.x, BED.height / 2 + RAIL.height / 2, 0], color: '#8f9cad' },
        { size: [travelX + 2 * PLATE.margin, PLATE.thickness, travelY + 2 * PLATE.margin],
            center: [0, BED.height / 2 + PLATE.thickness / 2, 0], color: '#f4f6f9' }
    ], false);
    const beam = BRIDGE.beam;
    const upright = BRIDGE.upright;
    const uprightCenter = railTop + upright.height / 2 - BEAM_HEIGHT;
    const bridge = part('bridge', '#387ace', bed.link, new LeftHanded.Vector3(0, BEAM_HEIGHT, home.z + BRIDGE.behind), [
        { size: [beam.length, beam.height, beam.depth], center: [0, 0, 0], mass: beam.mass },
        { size: [upright.width, upright.height, upright.depth], center: [-RAIL.x, uprightCenter, 0], mass: upright.mass },
        { size: [upright.width, upright.height, upright.depth], center: [RAIL.x, uprightCenter, 0], mass: upright.mass }
    ], true);
    const carriage = part('carriage', '#e89538', bridge.link,
        new LeftHanded.Vector3(home.x, BEAM_HEIGHT, home.z + SLIDE.depth / 2 + CARRIAGE.depth / 2), [
            { size: [CARRIAGE.width, CARRIAGE.height, CARRIAGE.depth], center: [0, 0, 0], mass: CARRIAGE.mass }
        ], true);
    const slide = part('slide', '#20a69a', carriage.link,
        new LeftHanded.Vector3(home.x, home.y + SLIDE.nozzle + SLIDE.height / 2, home.z), [
            { size: [SLIDE.width, SLIDE.height, SLIDE.depth], center: [0, 0, 0], mass: SLIDE.mass }
        ], true);
    // The nozzle is only drawn.
    const nozzle = new THREE.Mesh(new THREE.CylinderGeometry(0.008, 0.0015, SLIDE.nozzle, 16), material('#c4ccd6'));
    nozzle.position.y = -SLIDE.height / 2 - SLIDE.nozzle / 2;
    nozzle.castShadow = true;
    slide.object.add(nozzle);

    // An axis is a prismatic joint of the articulation whose velocity drive
    // pushes with at most the force of the motor. Its position is the
    // coordinate of the machine: the child was built at the home position.
    function axis(index, child, direction) {
        const spec = MACHINE.axes[index];
        const record = articulation.prismatic(child, pointFromLeftHanded(direction),
            { min: 0, max: spec.travel, force: spec.effort }, MACHINE.home[index]);
        return { spec: spec, index: index, record: record, child: child, direction: direction, effort: spec.effort,
            command: MACHINE.home[index], feedRate: 0 };
    }
    const axes = [
        axis(0, carriage.link, LeftHanded.Axis.X.clone()),
        axis(1, bridge.link, LeftHanded.Axis.Z.clone()),
        axis(2, slide.link, LeftHanded.Axis.Y.clone())
    ];
    articulation.finish();
    return { articulation: articulation, axes: axes, bodies: bodies, parts: parts, slideBody: slide.link,
        slide: leftHandedView(slide.link), following: [0, 0, 0] };
}

// The sheet on the plate: a texture with the programmed paths and with the
// lines that the tool has drawn.
function createSheet() {
    const width = MACHINE.axes[0].travel + 2 * PLATE.margin;
    const height = MACHINE.axes[1].travel + 2 * PLATE.margin;
    const drawing = document.createElement('canvas');
    drawing.width = Math.round(width * INK.pixelsPerMeter);
    drawing.height = Math.round(height * INK.pixelsPerMeter);
    const texture = new THREE.CanvasTexture(drawing);
    texture.colorSpace = THREE.SRGBColorSpace;
    texture.anisotropy = 4;
    const look = new THREE.MeshBasicMaterial({ map: texture, transparent: true, depthWrite: false,
        polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 });
    // The plane lies flat with the top of the texture at -Z of three.js, which
    // is +Z of the left-handed scene and +Y of the machine.
    const mesh = new THREE.Mesh(new THREE.PlaneGeometry(width, height), look);
    mesh.rotation.x = -Math.PI / 2;
    mesh.position.y = PLATE_TOP + 0.0004;
    group.add(mesh);
    const context = drawing.getContext('2d');
    context.lineCap = 'round';
    context.lineJoin = 'round';
    // paths: the programmed moves that are shown. strokes: the drawn lines,
    // { color, points: [[x, y] in m of the machine] }. drawn: the stroke and
    // the point up to which the texture shows them.
    return { texture: texture, mesh: mesh, context: context, width: width, height: height, paths: [], strokes: [],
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
        sheet.texture.needsUpdate = true;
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

function createWorld() {
    world = new PhysicsWorld(-GRAVITY, TIME_STEP);
    group = new THREE.Group();
    stage.scene.add(group);
    createHalfMetreGrid();
    run = null;
    programErrors = [];
    lastTip = null;
    toolSpeed = 0;
    feedForward = true;
    robot = createRobot();
    sheet = createSheet();
    viewer = new ShapeViewer(stage.scene);
    stats = freshStats();
    charts.clear();
    world.before.push(function (dt) { control(dt); });
    world.after.push(function () { physicsTicks++; });
}

// Position of an axis (m): the position of its joint, which an articulation
// has without a measurement error.
function measureAxis(axis) {
    return Articulation.position(axis.record);
}

function measuredPosition() {
    return robot.axes.map(measureAxis);
}

function commandPosition() {
    return robot.axes.map(function (axis) { return axis.command; });
}

// The tip of the nozzle as the bodies have it, as a point of the machine.
function physicalTip() {
    return toMachine(worldPoint(robot.slideBody, new LeftHanded.Vector3(0, -SLIDE.height / 2 - SLIDE.nozzle, 0)));
}

function setEffort(index, effort) {
    const axis = robot.axes[index];
    axis.effort = effort;
    Articulation.setTorque(axis.record, effort);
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

// Runs before every physics step: the program, the Auto Demo and the servo
// of every axis, which sets the target speed of its velocity drive.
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
        Articulation.setVelocity(axis.record, velocity);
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
    for (const body of robot.bodies) {
        if (visible) {
            viewer.show(body);
        } else {
            viewer.hide(body);
        }
    }
}

function setPaths(visible) {
    sheet.pathsVisible = visible;
    sheet.redraw = true;
}

function syncParts() {
    for (const entry of robot.parts) {
        syncObject(entry.body.actor, entry.object);
    }
}

function draw() {
    syncParts();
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
    message = '';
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
    syncParts();
    viewer.update();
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

// The state and functions that tests/threejs-physx/cartesian_robot.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    GRAVITY: GRAVITY,
    MM: MM,
    MACHINE: MACHINE,
    STOP_SECONDS: STOP_SECONDS,
    BED: BED,
    RAIL: RAIL,
    BRIDGE: BRIDGE,
    CARRIAGE: CARRIAGE,
    SLIDE: SLIDE,
    PLATE_TOP: PLATE_TOP,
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
    get viewer() { return viewer; },
    get charts() { return charts; },
    get stage() { return stage; },
    bodyPose: bodyPose,
    resetSimulation: resetSimulation,
    setDemo: setDemo,
    setPhysicsShapes: setPhysicsShapes,
    setPaused: setPaused,
    startProgram: startProgram,
    runStageRun: runStageRun,
    measuredPosition: measuredPosition,
    commandPosition: commandPosition,
    physicalTip: physicalTip,
    sheetPixel: sheetPixel,
    updateReadouts: updateReadouts,
    startLoop: startLoop,
    stopLoop: stopLoop,
    advanceFrame: function (milliseconds) { world.advance(milliseconds); },
    draw: draw,
    // Size of a body along X, Y and Z (m) as the wireframe of the physics
    // shapes draws it, and as PhysX bounds its shapes. The bodies are not
    // turned, so these are the sizes in the frame of the body.
    shapeSizes: function (body) {
        viewer.update();
        const drawn = viewer.entries.get(body);
        drawn.updateMatrixWorld(true);
        const bounds = body.actor.getWorldBounds(1);
        return { drawn: new THREE.Box3().setFromObject(drawn, true).getSize(new THREE.Vector3()).toArray(),
            shape: [bounds.maximum.x - bounds.minimum.x, bounds.maximum.y - bounds.minimum.y,
                bounds.maximum.z - bounds.minimum.z] };
    },
    counts: function () {
        let textures = 0;
        stage.scene.traverse(function (child) {
            if (child.material && child.material.map) {
                textures++;
            }
        });
        return { shapes: shapeCount(), bodies: world.bodies.length, articulations: (world.articulations || []).length,
            objects: objectCount(stage.scene), textures: textures, wireframes: viewer.entries.size };
    }
};

async function init() {
    // The camera stands where the operator does: in front of X0 Y0.
    stage = createStage(canvas, { alpha: -Math.PI / 2 - 0.5, beta: 0.9, radius: 1.5, minDistance: 0.7, maxDistance: 8,
        target: pointFromLeftHanded(new LeftHanded.Vector3(0, 0.10, 0)) });
    stage.camera.near = 0.02;
    stage.camera.updateProjectionMatrix();
    // The shadow map of the stage covers its whole floor. Here it covers the
    // machine, so the shadows of the axes keep their shape.
    const shadow = stage.sun.shadow.camera;
    shadow.left = -1.2;
    shadow.right = 1.2;
    shadow.bottom = -1.2;
    shadow.top = 1.2;
    shadow.updateProjectionMatrix();
    await loadPhysX();
    const gl = stage.renderer.getContext();
    document.getElementById('status').textContent = (gl instanceof WebGL2RenderingContext ? 'WebGL 2' : 'WebGL 1') +
        ' | PhysX ' + physxVersion() + ' | Physics: 240 Hz';
    charts = createCharts();
    createWorld();
    setupControls();
    document.getElementById('controls').disabled = false;
    startLoop();
}

init().catch(reportError);
