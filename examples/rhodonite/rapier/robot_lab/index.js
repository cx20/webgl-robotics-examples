// The Robot Lab sample for Rhodonite + Rapier: a Solo12 quadruped and a UR5
// arm, both read from URDF files with STL meshes, share a floor. Solo12 trots
// on its 12 joint motors; the UR5 stacks six cubes into a pyramid with a
// suction cup; when the pyramid stands, Solo12 runs through it and the arm
// builds it again.
//
// Every link is a Rapier body with the mass and inertia of its URDF file, and
// every joint is a generic impulse joint with one free axis and a
// torque-limited motor. The robots are computed in the frames of URDF
// (right-handed, Z up). Rhodonite and Rapier are right-handed with Y up, and a
// point (x, y, z) of URDF is the point (x, z, -y) of the scene: a turn of -90
// degrees about X, not a reflection. A body of Rapier is placed at the turn
// times its URDF pose, so the frame of every body, and every point, axis and
// inertia in it, is that of the URDF file.
import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    FixedStepLoop, RAPIER_VERSION, RHODONITE_VERSION, createApp, createMaterial, createMesh, loadRapier,
    refreshEntities, render, resizeApp
} from '../rhodonite-rapier-common.js?v=20261211a';

const TIME_STEP = 1 / 960;
const DEG = Math.PI / 180;
const M = RobotMath;
const MODELS = '../../../../assets/models/urdf/example-robot-data/';
const SOLO_URDF = 'robots/solo_description/robots/solo12.urdf';
const UR5_URDF = 'robots/ur_description/urdf/ur5_robot.urdf';
const FIELD = [1.9, 1.35];                    // half size of the field, m
const ARM = [-1.0, 0.2, 0.10];                // top of the UR5 pedestal
const BUILD = [ARM[0] + 0.64, ARM[1] - 0.02]; // where the pyramid stands
const SUPPLY = [ARM[0] + 0.22, ARM[1] - 0.62];
const CUBE = 0.09;
const PITCH = 0.098;                          // cube spacing in the pyramid
const ROUTE = [[0.45, -0.85], [1.4, -0.85], [1.4, 0.85], [0.45, 0.85]];
const SOLO_START = [0.45, -0.85];
const SOLO_HEIGHT = 0.232;
const TOOL = 0.075;                           // length of the suction tool
const ARM_HOME = [0.0, -1.35, 1.75, -1.97, -1.5708, 0];
const ARM_JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'];
const MASK = { solo: 2, arm: 4 };
const CUBE_COLORS = ['#e9a63f', '#e26f52', '#45b5a3', '#5c93cc', '#b57fd0', '#d8dde2'];
const CUBE_NAMES = ['amber', 'red', 'teal', 'blue', 'violet', 'white'];
const BALL_SECONDS = 14;
const BALL_RADIUS = 0.065;
const MAX_BALLS = 10;
// The camera of the Babylon.js sample: alpha, beta, radius and target, in
// the frame of its scene (left-handed, Y up).
const CAMERA = [-1.98, 1.0, 3.7, -0.1, 0.1, 0];
const SHAPE_ALPHA = 0.3;
const WIREFRAME_MARGIN = 0.001;
// The solver: 4 substeps of 4 passes, and contacts stiffer than Rapier's
// default of 30 Hz, as in the other samples of this stack at 960 Hz.
const SOLVER = { iterations: 4, pgs: 4, contactFrequency: 240 };
// Solo12: Rapier's velocity motor with a damping this large is a rigid
// velocity constraint whose torque is clamped to the effort, as the velocity
// motor of Havok is: a body of 5e-4 kg m^2 reaches its target speed with the
// acceleration of 3.2 N m, and under a load of 4 N m it turns backwards with
// the difference.
const SOLO_MOTOR_DAMPING = 1e6;
// UR5: Rapier's position motor, a spring and damper solved with the joint.
// With both this large it is a rigid velocity constraint toward
// (rate of the target) + about 100 / s x (angle error), with the torque
// clamped to the effort of the file.
const ARM_SERVO = { stiffness: 1e8, damping: 1e6 };
// The floor texture is drawn with the colours of the Babylon.js sample. Its
// texels are sRGB, and the lights of this stack (a warm sun and a blue fill)
// render the base #636b76 as (34, 40, 50) on screen. The material takes the
// texture times these factors, so that the base comes out as (100, 108, 120),
// the mid gray of the Babylon.js screenshot; the plain floors of this stack
// are #e2e8f0 for the same reason.
const FLOOR_COLOR = '#636b76';
const FLOOR_FACTOR = [10.9, 8.9, 6.8];
// URDF (x, y, z) is (x, z, -y) of the scene: Q turns the frame of URDF into
// that of Rhodonite and Rapier.
const Q = [1, 0, 0, 0, 0, 1, 0, -1, 0];
const QT = M.Rt(Q);
const ZERO = { x: 0, y: 0, z: 0 };

const canvas = document.getElementById('c');
let app;
let view;
let loop;
let models;
let physics;
// What the page has built in Rapier: bodies, colliders, joints.
let world;
// What Rhodonite draws, made once: robot meshes, cubes, balls, the floor and
// the wireframes of the collision shapes. Reset makes a new Rapier world only.
let looks;
let soloRobot;
let armRobot;
let solo;
let task;
let armChain;
let cubes = [];
let balls = [];
let grip = null;
let autoDemo = true;
let paused = false;
let follow = 'orbit';
let shapesVisible = false;
let physicsTicks = 0;
let randomState = 1;
let manualMode = false;
let lastFrameTime = 0;
const keys = new Set();

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    loop?.stop();
}

// ---------- URDF frames and scene frames ----------
function vec(a) {
    return { x: a[0], y: a[1], z: a[2] };
}
function quatOf(R) {
    const q = M.Rquat(R);
    return { x: q[0], y: q[1], z: q[2], w: q[3] };
}
function toE(p) {
    return { x: p[0], y: p[2], z: -p[1] };
}
function fromE(v) {
    return [v.x, -v.z, v.y];
}
// The URDF pose of a Rapier body.
function poseOf(body) {
    const q = body.rotation();
    return { R: M.Rmul(QT, M.quatR([q.x, q.y, q.z, q.w])), p: fromE(body.translation()) };
}
// Puts a Rapier body at a URDF pose, at rest.
function placeBody(body, t) {
    body.setTranslation(toE(t.p), true);
    body.setRotation(quatOf(M.Rmul(Q, t.R)), true);
    body.setLinvel(ZERO, true);
    body.setAngvel(ZERO, true);
}
// Puts an entity of Rhodonite at a URDF pose.
function placeEntity(entity, t) {
    const p = toE(t.p), q = quatOf(M.Rmul(Q, t.R));
    entity.position = Rn.Vector3.fromCopy3(p.x, p.y, p.z);
    entity.rotation = Rn.Quaternion.fromCopy4(q.x, q.y, q.z, q.w);
}
function setVisible(entity, visible) {
    entity.getSceneGraph().isVisible = visible;
}
// A rotation whose X axis is the unit vector a.
function basis(a) {
    const perp = M.cross(a, Math.abs(a[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0]);
    const b = M.scl(perp, 1 / M.len(perp)), c = M.cross(a, b);
    return [a[0], b[0], c[0], a[1], b[1], c[1], a[2], b[2], c[2]];
}
// A Rapier or Rhodonite cylinder runs along Y; a cylinder of URDF along Z.
const CYLINDER_TURN = M.Raxis([1, 0, 0], Math.PI / 2);

// ---------- Files ----------
function meshUrl(file) {
    return MODELS + file.replace(/^package:\/\/example-robot-data\//, '');
}

async function fetchText(url) {
    const response = await fetch(url);
    if (!response.ok) {
        throw new Error('Could not load ' + url + ' (HTTP ' + response.status + ').');
    }
    return response.text();
}

// Reads both URDF files and every STL file they name, once, and gives the
// corners smooth normals. The corners stay in the frame of the file, which is
// that of the link.
async function loadModels() {
    const texts = await Promise.all([fetchText(MODELS + SOLO_URDF), fetchText(MODELS + UR5_URDF)]);
    const result = {
        solo: UrdfRobot.parse(texts[0]),
        ur5: UrdfRobot.parse(texts[1], {
            // The visual meshes of the UR5 file are COLLADA; its collision STL meshes are drawn instead.
            visualsFromCollision: true,
            extras: {
                tool0: [
                    { type: 'cylinder', radius: 0.012, length: TOOL - 0.012, T: M.T(M.I3, [0, 0, (TOOL - 0.012) / 2]), color: '#2a2f36', collide: true, friction: 0.3 },
                    { type: 'cylinder', radius: 0.03, length: 0.012, T: M.T(M.I3, [0, 0, TOOL - 0.006]), color: '#20242a', collide: true, friction: 0.3 },
                    { type: 'cylinder', radius: 0.022, length: 0.004, T: M.T(M.I3, [0, 0, 0.004]), color: '#14b8a6', emissive: true }
                ]
            }
        }),
        stl: new Map(),
        triangles: 0
    };
    const files = Array.from(new Set(result.solo.meshFiles.concat(result.ur5.meshFiles)));
    await Promise.all(files.map(async function (file) {
        const url = meshUrl(file);
        const response = await fetch(url);
        if (!response.ok) {
            throw new Error('Could not load ' + url + ' (HTTP ' + response.status + ').');
        }
        const stl = StlMesh.parse(await response.arrayBuffer(), url);
        const positions = stl.positions;
        // The face normal at each corner; STL triangles turn counterclockwise seen from outside.
        const flat = new Float32Array(positions.length);
        for (let k = 0; k < positions.length; k += 9) {
            const e1 = [positions[k + 3] - positions[k], positions[k + 4] - positions[k + 1], positions[k + 5] - positions[k + 2]];
            const e2 = [positions[k + 6] - positions[k], positions[k + 7] - positions[k + 1], positions[k + 8] - positions[k + 2]];
            const n = M.cross(e1, e2), l = M.len(n) || 1;
            for (let c = 0; c < 3; c++) {
                flat[k + 3 * c] = n[0] / l;
                flat[k + 3 * c + 1] = n[1] / l;
                flat[k + 3 * c + 2] = n[2] / l;
            }
        }
        const indices = new Uint32Array(positions.length / 3).map(function (v, i) { return i; });
        result.stl.set(file, { positions: positions, indices: indices, normals: StlMesh.smoothNormals(positions, flat), triangles: stl.triangles });
        result.triangles += stl.triangles;
    }));
    return result;
}

// ---------- Drawing: made once ----------
const paints = new Map();
function paint(hex, gloss) {
    const key = hex + '/' + gloss;
    if (!paints.has(key)) {
        paints.set(key, createMaterial(app.engine, hex, { roughness: 0.85 - 0.6 * gloss }));
    }
    return paints.get(key);
}

function stlEntity(data, scale, material) {
    const positions = Float32Array.from(data.positions);
    for (let i = 0; i < positions.length; i += 3) {
        positions[i] *= scale[0];
        positions[i + 1] *= scale[1];
        positions[i + 2] *= scale[2];
    }
    const primitive = Rn.Primitive.createPrimitive(app.engine, {
        attributes: [positions, Float32Array.from(data.normals)],
        attributeSemantics: [Rn.VertexAttribute.Position.XYZ, Rn.VertexAttribute.Normal.XYZ],
        primitiveMode: Rn.PrimitiveMode.Triangles,
        indices: data.indices,
        material: material
    });
    return Rn.MeshHelper.createShape(app.engine, primitive);
}

// The meshes of the links of a URDF description, each with the body it
// moves with and its frame in that body.
function robotLooks(desc, color) {
    const list = [];
    desc.bodies.forEach(function (b, index) {
        for (const v of b.visuals) {
            let entity, T = v.T;
            const material = v.emissive ? looks.lamp : paint(v.color || color(v.link), 0.3);
            if (v.type === 'mesh') {
                if (!models.stl.has(v.file)) {
                    continue;
                }
                entity = stlEntity(models.stl.get(v.file), v.scale, material);
            } else if (v.type === 'box') {
                entity = createMesh(app.engine, { type: 'box', size: vec(v.size), material: material });
            } else if (v.type === 'cylinder') {
                entity = createMesh(app.engine, { type: 'cylinder', radius: v.radius, height: v.length, radialSegments: 32, material: material });
                T = M.Tmul(v.T, M.T(CYLINDER_TURN));
            } else if (v.type === 'sphere') {
                entity = createMesh(app.engine, { type: 'sphere', radius: v.radius, widthSegments: 16, heightSegments: 12, material: material });
            } else {
                continue;
            }
            looks.entities.push(entity);
            list.push({ entity: entity, body: index, T: T });
        }
    });
    return list;
}

// A texture of Rhodonite, with mipmaps, from a canvas. Rhodonite 0.27 takes
// an image element only, so the canvas becomes a PNG image first.
async function canvasTexture(drawing) {
    const image = new Image();
    image.src = drawing.toDataURL('image/png');
    await image.decode();
    const texture = new Rn.Texture(app.engine);
    await texture.generateTextureFromImage(image);
    const sampler = new Rn.Sampler(app.engine, {
        minFilter: Rn.TextureParameter.LinearMipmapLinear,
        magFilter: Rn.TextureParameter.Linear,
        wrapS: Rn.TextureParameter.ClampToEdge, wrapT: Rn.TextureParameter.ClampToEdge
    });
    sampler.create();
    return { texture: texture, sampler: sampler };
}

function texturedMaterial(t) {
    const material = Rn.MaterialHelper.createPbrUberMaterial(app.engine, { isLighting: true, isShadow: true });
    material.setParameter('baseColorFactor', Rn.Vector4.fromCopy4(FLOOR_FACTOR[0], FLOOR_FACTOR[1], FLOOR_FACTOR[2], 1));
    material.setParameter('metallicRoughnessFactor', Rn.Vector2.fromCopy2(0, 0.95));
    material.setTextureParameter('baseColorTexture', t.texture, t.sampler);
    looks.floors.push(material);
    return material;
}

// The floor carries the layout: the reach of the arm, the build and supply
// places and the patrol route of Solo12, on a 50 mm grid. Drawn as in the
// Babylon.js sample.
function floorCanvas() {
    const S = 500, W = Math.round(2 * FIELD[0] * S), H = Math.round(2 * FIELD[1] * S);
    const drawing = document.createElement('canvas');
    drawing.width = W;
    drawing.height = H;
    const g = drawing.getContext('2d');
    const px = function (x, y) { return [(x + FIELD[0]) * S, (FIELD[1] - y) * S]; };
    g.fillStyle = FLOOR_COLOR;
    g.fillRect(0, 0, W, H);
    for (let i = -40; i <= 40; i++) {
        const bold = i % 10 === 0, mid = i % 2 === 0;
        g.strokeStyle = bold ? '#a3b1c2' : mid ? '#7d8a99' : '#6d7682';
        g.lineWidth = bold ? 4 : 2;
        g.beginPath();
        g.moveTo(W / 2 + i * 25, 0); g.lineTo(W / 2 + i * 25, H);
        g.moveTo(0, H / 2 + i * 25); g.lineTo(W, H / 2 + i * 25);
        g.stroke();
    }
    const label = function (text, x, y, color, size) {
        g.fillStyle = color;
        g.font = 'bold ' + (size || 34) + 'px sans-serif';
        g.textAlign = 'center';
        const p = px(x, y);
        g.fillText(text, p[0], p[1]);
    };
    g.lineWidth = 6;
    g.strokeStyle = '#c3cfdc';
    g.setLineDash([26, 18]);
    g.beginPath();
    const a = px(ARM[0], ARM[1]);
    g.arc(a[0], a[1], 0.86 * S, 0, 2 * Math.PI);
    g.stroke();
    g.setLineDash([]);
    g.strokeStyle = '#fbbf24';
    g.lineWidth = 8;
    const b = px(BUILD[0] - 0.21, BUILD[1] + 0.11);
    g.strokeRect(b[0], b[1], 0.42 * S, 0.22 * S);
    label('BUILD', BUILD[0], BUILD[1] - 0.19, '#fbbf24');
    g.strokeStyle = '#5eead4';
    const s = px(SUPPLY[0] - 0.2, SUPPLY[1] + 0.17);
    g.strokeRect(s[0], s[1], 0.4 * S, 0.34 * S);
    label('SUPPLY', SUPPLY[0], SUPPLY[1] - 0.25, '#5eead4');
    g.strokeStyle = '#bfdbfe';
    g.lineWidth = 5;
    g.setLineDash([40, 30]);
    g.beginPath();
    ROUTE.forEach(function (p, i) { const q = px(p[0], p[1]); g[i ? 'lineTo' : 'moveTo'](q[0], q[1]); });
    g.closePath();
    g.stroke();
    g.setLineDash([]);
    label('SOLO12 PATROL', 0.925, -0.98, '#bfdbfe', 30);
    return drawing;
}

function soloColor(link) {
    if (link === 'base_link') {
        return '#d8dde2';
    }
    return /SHOULDER/.test(link) ? '#2b3038' : /UPPER/.test(link) ? '#e8822f' : /LOWER/.test(link) ? '#c3c9cf' : '#16181c';
}

function ur5Color(link) {
    return /base|wrist_3/.test(link) ? '#39424d' : /wrist|shoulder/.test(link) ? '#5c93cc' : '#c3c9cf';
}

// Everything that is drawn, once. The static boxes are given in URDF frames.
async function createLooks() {
    looks = { entities: [], shapes: [], ballShapes: [], floors: [] };
    looks.lamp = createMaterial(app.engine, '#14b8a6', { lighting: false });
    looks.shape = createMaterial(app.engine, '#ff2bd6', { wireframe: true, opacity: SHAPE_ALPHA });
    const floor = Rn.MeshHelper.createPlane(app.engine, {
        width: 2 * FIELD[0], height: 2 * FIELD[1], uSpan: 1, vSpan: 1, isUVRepeat: false, flipTextureCoordinateY: true,
        material: texturedMaterial(await canvasTexture(floorCanvas()))
    });
    looks.entities.push(floor);
    const plain = document.createElement('canvas');
    plain.width = 4;
    plain.height = 4;
    const g = plain.getContext('2d');
    g.fillStyle = FLOOR_COLOR;
    g.fillRect(0, 0, 4, 4);
    const room = Rn.MeshHelper.createPlane(app.engine, { width: 16, height: 16, material: texturedMaterial(await canvasTexture(plain)) });
    room.position = Rn.Vector3.fromCopy3(0, -0.01, 0);
    looks.entities.push(room);
    const box = function (size, position, hex) {
        const entity = createMesh(app.engine, { type: 'box', size: vec(size), material: paint(hex, 0.12) });
        placeEntity(entity, M.T(M.I3, position));
        looks.entities.push(entity);
    };
    for (const s of [-1, 1]) {
        box([2 * FIELD[0] + 0.08, 0.04, 0.09], [0, s * (FIELD[1] + 0.02), 0.045], '#4b5563');
        box([0.04, 2 * FIELD[1], 0.09], [s * (FIELD[0] + 0.02), 0, 0.045], '#4b5563');
    }
    box([0.3, 0.3, ARM[2]], [ARM[0], ARM[1], ARM[2] / 2], '#48535f');
    looks.solo = robotLooks(models.solo, soloColor);
    looks.ur5 = robotLooks(models.ur5, ur5Color);
    looks.cubes = CUBE_COLORS.map(function (hex) {
        const entity = createMesh(app.engine, { type: 'box', size: { x: CUBE, y: CUBE, z: CUBE }, material: paint(hex, 0.2) });
        looks.entities.push(entity);
        return entity;
    });
    looks.balls = [];
    for (let i = 0; i < MAX_BALLS; i++) {
        const entity = createMesh(app.engine, { type: 'sphere', radius: BALL_RADIUS, widthSegments: 24, heightSegments: 16,
            material: paint(['#ef7b5d', '#f2b04a', '#4fc3b0'][i % 3], 0.5) });
        setVisible(entity, false);
        looks.entities.push(entity);
        looks.balls.push(entity);
        const shape = createMesh(app.engine, { type: 'sphere', radius: BALL_RADIUS, material: looks.shape });
        setVisible(shape, false);
        looks.entities.push(shape);
        looks.ballShapes.push(shape);
    }
}

// The wireframes of the colliders of the first world, made once: every new
// world makes the same colliders in the same order.
function createShapeLooks() {
    for (const collider of world.colliders) {
        const primitive = Rn.Primitive.createPrimitive(app.engine, {
            attributes: [new Float32Array(shapeLines(collider))],
            attributeSemantics: [Rn.VertexAttribute.Position.XYZ],
            primitiveMode: Rn.PrimitiveMode.Lines,
            material: looks.shape
        });
        const entity = Rn.MeshHelper.createShape(app.engine, primitive);
        setVisible(entity, false);
        looks.entities.push(entity);
        looks.shapes.push(entity);
    }
    refreshEntities(app, looks.entities);
}

// The lines of the wireframe of a Rapier collider, from the shape that Rapier
// has, in the space of the collider, 1 mm outside it.
function shapeLines(collider) {
    const T = RAPIER.ShapeType;
    const type = collider.shapeType();
    const lines = [];
    const add = function (a, b) { lines.push(a[0], a[1], a[2], b[0], b[1], b[2]); };
    const arc = function (radius, place) {
        const segments = 24;
        for (let i = 0; i < segments; i++) {
            const u = 2 * Math.PI * i / segments, w = 2 * Math.PI * (i + 1) / segments;
            add(place(radius * Math.cos(u), radius * Math.sin(u)), place(radius * Math.cos(w), radius * Math.sin(w)));
        }
    };
    const m = WIREFRAME_MARGIN;
    if (type === T.Cuboid) {
        const h = collider.halfExtents();
        const x = h.x + m, y = h.y + m, z = h.z + m;
        for (const s of [-1, 1]) {
            for (const t of [-1, 1]) {
                add([-x, s * y, t * z], [x, s * y, t * z]);
                add([s * x, -y, t * z], [s * x, y, t * z]);
                add([s * x, t * y, -z], [s * x, t * y, z]);
            }
            add([s * x, -y, -z], [s * x, y, z]);
            add([-x, s * y, -z], [x, s * y, z]);
            add([-x, -y, s * z], [x, y, s * z]);
        }
    } else if (type === T.Ball) {
        const r = collider.radius() + m;
        for (let i = 0; i < 4; i++) {
            const angle = i / 4 * Math.PI;
            arc(r, function (u, v) { return [u * Math.cos(angle), v, u * Math.sin(angle)]; });
        }
        for (const lat of [-Math.PI / 4, 0, Math.PI / 4]) {
            arc(r * Math.cos(lat), function (u, v) { return [u, r * Math.sin(lat), v]; });
        }
    } else if (type === T.Cylinder) {
        const r = collider.radius() + m, h = collider.halfHeight() + m;
        for (const side of [-1, 1]) {
            arc(r, function (u, v) { return [u, side * h, v]; });
        }
        for (let i = 0; i < 12; i++) {
            const angle = 2 * Math.PI * i / 12;
            add([r * Math.cos(angle), -h, r * Math.sin(angle)], [r * Math.cos(angle), h, r * Math.sin(angle)]);
        }
    } else if (type === T.ConvexPolyhedron) {
        const v = collider.vertices();
        const index = collider.indices();
        const count = v.length / 3;
        const centre = [0, 0, 0];
        for (let i = 0; i < count; i++) {
            centre[0] += v[3 * i] / count;
            centre[1] += v[3 * i + 1] / count;
            centre[2] += v[3 * i + 2] / count;
        }
        const point = function (i) {
            const p = [v[3 * i], v[3 * i + 1], v[3 * i + 2]];
            const d = M.sub(p, centre);
            return M.add(p, M.scl(d, m / (M.len(d) || 1)));
        };
        const seen = new Set();
        for (let i = 0; i < index.length; i += 3) {
            for (const [p, q] of [[index[i], index[i + 1]], [index[i + 1], index[i + 2]], [index[i + 2], index[i]]]) {
                const key = Math.min(p, q) + ':' + Math.max(p, q);
                if (!seen.has(key)) {
                    seen.add(key);
                    add(point(p), point(q));
                }
            }
        }
    } else {
        throw new Error('No wireframe for the Rapier shape type ' + type + '.');
    }
    return lines;
}

// ---------- Rapier ----------
// Havok combines friction by the smaller value and restitution by the
// larger; every collider here asks Rapier for the same rules.
function surface(desc, friction, restitution, groups) {
    desc.setFriction(friction).setRestitution(restitution)
        .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Min)
        .setRestitutionCombineRule(RAPIER.CoefficientCombineRule.Max);
    if (groups !== undefined) {
        desc.setCollisionGroups(groups);
    }
    return desc;
}

// Rapier collision groups: 16 bits of membership and 16 of what it collides with.
function groupsOf(membership, collide) {
    return (((membership & 0xffff) << 16) | (collide & 0xffff)) >>> 0;
}

// A static box; size and position in URDF frames.
function staticBox(size, position, friction, restitution, groups) {
    const body = physics.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(toE(position).x, toE(position).y, toE(position).z)
        .setRotation(quatOf(Q)));
    const collider = physics.createCollider(surface(RAPIER.ColliderDesc.cuboid(size[0] / 2, size[1] / 2, size[2] / 2), friction, restitution, groups), body);
    world.colliders.push(collider);
    world.statics.push(body);
    return body;
}

// Convex hulls of the STL meshes: Rapier works out the hull of all corners
// of a file once; later worlds start from the points of that hull.
const hullPoints = new Map();
function colliderDesc(c) {
    if (c.type === 'mesh') {
        if (!models.stl.has(c.file)) {
            return null;
        }
        const key = c.file + '|' + c.scale.join(',');
        let points = hullPoints.get(key);
        const first = !points;
        if (first) {
            points = Float32Array.from(models.stl.get(c.file).positions);
            for (let i = 0; i < points.length; i += 3) {
                points[i] *= c.scale[0];
                points[i + 1] *= c.scale[1];
                points[i + 2] *= c.scale[2];
            }
        }
        const desc = RAPIER.ColliderDesc.convexHull(points);
        if (!desc) {
            throw new Error('Rapier could not make a convex hull of ' + c.file + '.');
        }
        return { desc: desc, T: c.T, hull: first ? key : null };
    }
    if (c.type === 'box') {
        return { desc: RAPIER.ColliderDesc.cuboid(c.size[0] / 2, c.size[1] / 2, c.size[2] / 2), T: c.T };
    }
    if (c.type === 'cylinder') {
        return { desc: RAPIER.ColliderDesc.cylinder(c.length / 2, c.radius), T: M.Tmul(c.T, M.T(CYLINDER_TURN)) };
    }
    if (c.type === 'sphere') {
        return { desc: RAPIER.ColliderDesc.ball(c.radius), T: c.T };
    }
    return null;
}

// Builds the bodies, colliders and joints of a URDF description in Rapier.
// opt: { id, base, fixed, mask, q0, effort(joint), friction, damping, gain,
//        vmax, positionMotor, minInertia }
function createRobot(desc, opt) {
    const robot = { id: opt.id, desc: desc, q: {}, bodies: [], joints: [], gain: opt.gain };
    for (const joint of desc.joints) {
        robot.q[joint.name] = (opt.q0 && opt.q0[joint.name]) || 0;
    }
    const frames = UrdfRobot.place(desc, robot.q, opt.base);
    // The links of one robot do not collide with each other.
    const groups = groupsOf(opt.mask, 0xffff ^ opt.mask);
    desc.bodies.forEach(function (b, index) {
        const fixed = opt.fixed && b.parent < 0;
        const p = toE(frames[index].p);
        const bodyDesc = (fixed ? RAPIER.RigidBodyDesc.fixed()
            : RAPIER.RigidBodyDesc.dynamic().setCanSleep(false).setLinearDamping(0).setAngularDamping(opt.damping))
            .setTranslation(p.x, p.y, p.z).setRotation(quatOf(M.Rmul(Q, frames[index].R)));
        const body = physics.createRigidBody(bodyDesc);
        for (const c of b.colliders) {
            const made = colliderDesc(c);
            if (!made) {
                continue;
            }
            made.desc.setTranslation(made.T.p[0], made.T.p[1], made.T.p[2]).setRotation(quatOf(made.T.R)).setDensity(0);
            surface(made.desc, c.friction !== undefined ? c.friction : opt.friction, 0.05, groups);
            const collider = physics.createCollider(made.desc, body);
            if (made.hull) {
                hullPoints.set(made.hull, Float32Array.from(collider.vertices()));
            }
            world.colliders.push(collider);
        }
        if (!fixed) {
            // The mass, centre of mass and inertia of the URDF links of the body;
            // the frame of the body is that of URDF.
            const S = b.inertia.map(function (row) { return row.slice(); });
            for (let i = 0; i < 3; i++) {
                S[i][i] = Math.max(S[i][i], 1e-7);
            }
            const principal = M.principal(S);
            if (b.parent >= 0 && opt.minInertia) {
                principal.d = principal.d.map(function (d) { return Math.max(d, opt.minInertia); });
            }
            body.setAdditionalMassProperties(Math.max(1e-3, b.mass), vec(b.com), vec(principal.d),
                { x: principal.q[0], y: principal.q[1], z: principal.q[2], w: principal.q[3] }, true);
            body.recomputeMassPropertiesFromColliders();
        }
        robot.bodies.push({ desc: b, body: body });
    });

    const raw = physics.impulseJoints.raw;
    const A = RAPIER.JointAxis, K = RAPIER.JointAxesMask;
    for (const j of desc.joints) {
        const parent = robot.bodies[j.parent], child = robot.bodies[j.child];
        const slide = j.type === 'prismatic', moving = slide ? A.LinX : A.AngX;
        // Every axis but the moving one is locked: X of the joint frames, which
        // is the axis of the joint.
        const locked = (K.LinX | K.LinY | K.LinZ | K.AngX | K.AngY | K.AngZ) ^ (slide ? K.LinX : K.AngX);
        const B = basis(j.axis);
        const constraint = physics.createImpulseJoint(RAPIER.JointData.generic(vec(j.Tp.p), ZERO, { x: 1, y: 0, z: 0 }, locked),
            parent.body, child.body, true);
        constraint.setLocalFrame1(vec(j.Tp.p), quatOf(M.Rmul(j.Tp.R, B)));
        constraint.setLocalFrame2(ZERO, quatOf(B));
        constraint.setContactsEnabled(false);
        const h = constraint.handle;
        if (j.limited) {
            raw.jointSetLimits(h, moving, j.lower, j.upper);
        }
        world.joints.push(constraint);
        const effort = opt.effort(j);
        const vmax = Math.min(j.velocity || 10, opt.vmax || 10);
        const servo = !opt.positionMotor;
        raw.jointConfigureMotorModel(h, moving, RAPIER.MotorModel.ForceBased);
        raw.jointSetMotorMaxForce(h, moving, effort);
        if (servo) {
            raw.jointConfigureMotorVelocity(h, moving, 0, SOLO_MOTOR_DAMPING);
        } else {
            raw.jointConfigureMotor(h, moving, robot.q[j.name], 0, ARM_SERVO.stiffness, ARM_SERVO.damping);
        }
        const joint = {
            name: j.name, desc: j, body: child, parent: parent, effort: effort, slide: slide, rate: 0, constraint: constraint, axis: moving,
            set: function (q) {
                joint.rate = (q - robot.q[j.name]) / TIME_STEP;
                robot.q[j.name] = q;
                if (!servo) {
                    raw.jointConfigureMotor(h, moving, q, joint.rate, ARM_SERVO.stiffness, ARM_SERVO.damping);
                }
            },
            drive: function (v) { raw.jointConfigureMotorVelocity(h, moving, M.clamp(v, -vmax, vmax), SOLO_MOTOR_DAMPING); },
            power: function (on) { raw.jointSetMotorMaxForce(h, moving, on ? effort : 0); },
            // The measured joint value, from the poses of the two bodies.
            measure: function () {
                const rel = M.Tmul(M.Tinv(M.Tmul(poseOf(parent.body), j.Tp)), poseOf(child.body));
                return slide ? M.dot(rel.p, j.axis) : M.dot(M.rotvec(rel.R), j.axis);
            }
        };
        robot.joints.push(joint);
    }
    // Called before every physics step.
    robot.servo = function () {
        if (opt.positionMotor) {
            return;
        }
        for (const joint of robot.joints) {
            const err = robot.q[joint.name] - joint.measure();
            joint.drive(joint.rate + robot.gain * (joint.slide ? err : M.wrap(err)));
        }
    };
    robot.link = function (name) {
        const entry = desc.links.get(name);
        return { body: robot.bodies[entry.body], rel: entry.rel };
    };
    robot.pose = function (name) {
        const l = robot.link(name);
        return M.Tmul(poseOf(l.body.body), l.rel);
    };
    // Puts every link at the pose of the joint targets on the given base, at rest.
    robot.teleport = function (base) {
        const frames = UrdfRobot.place(desc, robot.q, base);
        robot.bodies.forEach(function (entry, i) { placeBody(entry.body, frames[i]); });
    };
    return robot;
}

function createRobots() {
    const soloQ0 = {};
    for (const joint of models.solo.joints) {
        soloQ0[joint.name] = SoloController.standingAngle(joint.name);
    }
    soloRobot = createRobot(models.solo, {
        id: 'solo12', base: M.T(M.I3, [SOLO_START[0], SOLO_START[1], SOLO_HEIGHT]), mask: MASK.solo, q0: soloQ0,
        effort: function () { return 3.2; }, gain: 45, vmax: 14, friction: 0.95, damping: 0.05,
        // As in the Babylon.js sample: each principal moment of a leg body is
        // raised to at least 5e-4 kg m^2, about the largest moment of an upper
        // leg, as the rotor of a geared motor adds inertia at a joint. The
        // masses stay those of the file.
        minInertia: 5e-4
    });
    armRobot = createRobot(models.ur5, {
        id: 'ur5', base: M.T(M.I3, ARM), fixed: true, mask: MASK.arm,
        q0: Object.fromEntries(ARM_JOINTS.map(function (n, i) { return [n, ARM_HOME[i]]; })),
        effort: function (j) { return j.effort; }, positionMotor: true, friction: 0.5, damping: 0.3
    });
    solo = SoloController.create(['FL', 'FR', 'HL', 'HR'].map(function (name) {
        const c = UrdfRobot.chain(models.solo, name + '_FOOT');
        return { name: name, joints: c.joints, tip: c.tip };
    }), ROUTE);
    const c = UrdfRobot.chain(models.ur5, 'tool0');
    armChain = { joints: c.joints, tip: M.Tmul(c.tip, M.T(M.I3, [0, 0, TOOL])) };
    task = StackingTask.create({ arm: ARM, build: BUILD, supply: SUPPLY, cube: CUBE, pitch: PITCH, field: FIELD },
        armChain, ARM_HOME, taskHooks());
    // Start with the cup pointing straight down.
    armChain.joints.forEach(function (j, i) { armRobot.joints[i].set(task.q[i]); armRobot.joints[i].rate = 0; });
    // Once more, so that the motors get these targets with a rate of zero.
    armRobot.joints.forEach(function (joint) { joint.set(armRobot.q[joint.name]); });
    armRobot.teleport(M.T(M.I3, ARM));
    solo.autopilot = autoDemo;
    task.autopilot = autoDemo;
}

// ---------- Cubes, balls and the suction cup ----------
function createCubes() {
    cubes = CUBE_COLORS.map(function (hex, i) {
        const p = toE([SUPPLY[0] + (i % 3 - 1) * 0.13, SUPPLY[1] + (i < 3 ? 0.07 : -0.07), CUBE / 2 + 0.002]);
        const body = physics.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(p.x, p.y, p.z)
            .setRotation(quatOf(M.Rmul(Q, M.Rz((i * 0.7) % 1 - 0.5)))).setLinearDamping(0.05).setAngularDamping(0.3));
        // The density of 0.12 kg in a cube of 90 mm, which gives it the inertia of a box.
        const collider = physics.createCollider(surface(RAPIER.ColliderDesc.cuboid(CUBE / 2, CUBE / 2, CUBE / 2)
            .setDensity(0.12 / (CUBE * CUBE * CUBE)), 0.85, 0.02), body);
        world.colliders.push(collider);
        return { name: CUBE_NAMES[i], body: body, collider: collider };
    });
}

function cubeState(c) {
    const t = poseOf(c.body), R = t.R;
    const flat = Math.max(Math.abs(R[6]), Math.abs(R[7]), Math.abs(R[8])) > 0.992;
    // The yaw of an edge that lies level, whichever face is up.
    let up = [0, 1, 2].find(function (i) { return Math.abs(R[6 + i]) > 0.9; });
    if (up === undefined) {
        up = 2;
    }
    const h = (up + 1) % 3;
    const v = c.body.linvel();
    return {
        p: t.p, flat: flat, still: Math.hypot(v.x, v.y, v.z) < 0.04, yaw: Math.atan2(R[3 + h], R[h]),
        r: Math.hypot(t.p[0] - ARM[0], t.p[1] - ARM[1])
    };
}

function tipNow() {
    const l = armRobot.link('tool0');
    return M.Tmul(poseOf(l.body.body), M.Tmul(l.rel, M.T(M.I3, [0, 0, TOOL])));
}

function setLamp(hex) {
    const value = Number.parseInt(hex.slice(1), 16);
    looks.lamp.setParameter('baseColorFactor', Rn.Vector4.fromCopy4(((value >> 16) & 255) / 255, ((value >> 8) & 255) / 255, (value & 255) / 255, 1));
}

// The suction cup: a fixed joint that locks the cube to the wrist in the
// relative pose they have when the cup touches the top of the cube.
function grab(index, top) {
    const wrist = armRobot.link('tool0').body.body, cube = cubes[index].body;
    const at = M.T(M.I3, top);
    const inA = M.Tmul(M.Tinv(poseOf(wrist)), at), inB = M.Tmul(M.Tinv(poseOf(cube)), at);
    const joint = physics.createImpulseJoint(RAPIER.JointData.fixed(vec(inA.p), quatOf(inA.R), vec(inB.p), quatOf(inB.R)), wrist, cube, true);
    joint.setContactsEnabled(false);
    grip = { joint: joint, cube: index };
    setLamp('#f97316');
}

function release() {
    if (grip) {
        if (physics) {
            physics.removeImpulseJoint(grip.joint, true);
        }
        grip = null;
    }
    setLamp('#14b8a6');
}

// Random numbers that start the same in every new scene, so a run can be repeated.
function random() {
    randomState = (randomState * 1664525 + 1013904223) >>> 0;
    return randomState / 4294967296;
}

// A cube that is out of reach is dropped back onto the supply place.
function respawn(index) {
    const p = [SUPPLY[0] + (random() - 0.5) * 0.24, SUPPLY[1] + (random() - 0.5) * 0.18, 0.42];
    placeBody(cubes[index].body, M.T(M.Rz(random() - 0.5), p));
}

function taskHooks() {
    return {
        cubeStates: function () { return cubes.map(cubeState); },
        tip: function () { return tipNow().p; },
        grab: grab,
        release: release,
        respawn: respawn,
        soloNear: function (point, distance) {
            const p = soloRobot.pose('base_link').p;
            return Math.hypot(p[0] - point[0], p[1] - point[1]) < distance;
        },
        soloCanCome: function () { return solo.mode === 'auto' && soloPower(); },
        callSolo: function (path) { solo.charge = path; },
        soloCharging: function () { return !!solo.charge; }
    };
}

// A ball at a URDF point; a slot of the drawn balls is taken while it lives.
function dropBall(x, y, z) {
    if (balls.length >= MAX_BALLS) {
        disposeBall(balls.shift());
    }
    const used = new Set(balls.map(function (b) { return b.slot; }));
    let slot = 0;
    while (used.has(slot)) {
        slot++;
    }
    const p = toE([x, y, z]);
    const body = physics.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(p.x, p.y, p.z).setAngularDamping(0.25));
    const collider = physics.createCollider(surface(RAPIER.ColliderDesc.ball(BALL_RADIUS)
        .setDensity(0.16 / (4 / 3 * Math.PI * Math.pow(BALL_RADIUS, 3))), 0.5, 0.45), body);
    const ball = { body: body, collider: collider, slot: slot, born: physicsTicks };
    balls.push(ball);
    setVisible(looks.balls[slot], true);
    setVisible(looks.ballShapes[slot], shapesVisible);
    return ball;
}

function disposeBall(ball) {
    setVisible(looks.balls[ball.slot], false);
    setVisible(looks.ballShapes[ball.slot], false);
    physics.removeRigidBody(ball.body);
}

// ---------- Control ----------
function soloPower() {
    return document.getElementById('solo-power').checked;
}

function soloStep() {
    const base = soloRobot.pose('base_link');
    if (solo.step(base, TIME_STEP) === 'fallen') {
        const yaw = solo.attitude(base.R).yaw;
        solo.recovered();
        solo.legs.forEach(function (leg) {
            leg.joints.forEach(function (j, i) { soloJoint(j.name).set(leg.q[i]); soloJoint(j.name).rate = 0; });
        });
        soloRobot.teleport(M.T(M.Rz(yaw), [M.clamp(base.p[0], -FIELD[0] + 0.4, FIELD[0] - 0.4), M.clamp(base.p[1], -FIELD[1] + 0.4, FIELD[1] - 0.4), 0.26]));
        return;
    }
    for (const leg of solo.legs) {
        leg.joints.forEach(function (j, i) { soloJoint(j.name).set(leg.q[i]); });
    }
}

function soloJoint(name) {
    return soloRobot.joints.find(function (j) { return j.name === name; });
}

// Runs before every physics step.
function control() {
    physicsTicks++;
    if (soloPower()) {
        soloStep();
    }
    soloRobot.servo();
    const q = task.step(TIME_STEP);
    armRobot.joints.forEach(function (joint, i) { joint.set(q[i]); });
    armRobot.servo();
}

// Runs after every physics step.
function afterPhysics() {
    while (balls.length && (physicsTicks - balls[0].born) * TIME_STEP > BALL_SECONDS) {
        disposeBall(balls.shift());
    }
}

// One tick: the controllers, then a step of Rapier.
function stepPhysics() {
    control();
    physics.step();
    afterPhysics();
}

function createWorld() {
    physics = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
    physics.timestep = TIME_STEP;
    physics.integrationParameters.numSolverIterations = SOLVER.iterations;
    physics.integrationParameters.numInternalPgsIterations = SOLVER.pgs;
    physics.integrationParameters.contact_natural_frequency = SOLVER.contactFrequency;
    world = { colliders: [], joints: [], statics: [] };
    randomState = 1;
    grip = null;
    balls = [];
    // A thick box gives the feet a firm floor at z = 0; the textured plane is what is drawn.
    staticBox([2 * FIELD[0] + 0.12, 2 * FIELD[1] + 0.12, 1], [0, 0, -0.5], 0.9, 0.05);
    for (const s of [-1, 1]) {
        staticBox([2 * FIELD[0] + 0.08, 0.04, 0.09], [0, s * (FIELD[1] + 0.02), 0.045], 0.6, 0.2);
        staticBox([0.04, 2 * FIELD[1], 0.09], [s * (FIELD[0] + 0.02), 0, 0.045], 0.6, 0.2);
    }
    // The pedestal belongs to the arm's collision group, so the base of the arm does not touch it.
    staticBox([0.3, 0.3, ARM[2]], [ARM[0], ARM[1], ARM[2] / 2], 0.6, 0.2, groupsOf(MASK.arm, 0xffff));
    createRobots();
    createCubes();
    // Rapier puts new colliders into its query tree during a step: a step of
    // zero length lets the first click find the floor.
    const dt = physics.timestep;
    physics.timestep = 0;
    physics.step();
    physics.timestep = dt;
}

// ---------- The view ----------
// An orbit camera as createStage makes it, with the lights of createStage,
// the limits of the Babylon.js camera and a target that can follow Solo12.
// Angles and the target are in the frame of the Babylon.js scene.
function createView() {
    const light = Rn.createLightEntity(app.engine);
    light.getLight().type = Rn.LightType.Directional;
    light.getLight().color = Rn.Vector3.fromCopy3(1, 0.98, 0.94);
    light.getLight().intensity = 3.0;
    light.getLight().range = 20;
    light.getLight().castShadow = true;
    light.eulerAngles = Rn.Vector3.fromCopy3(45 * DEG, 30 * DEG, 0);
    const fill = Rn.createLightEntity(app.engine);
    fill.getLight().type = Rn.LightType.Directional;
    fill.getLight().color = Rn.Vector3.fromCopy3(0.55, 0.68, 0.9);
    fill.getLight().intensity = 0.8;
    fill.eulerAngles = Rn.Vector3.fromCopy3(-30 * DEG, -110 * DEG, 0);
    const camera = Rn.createCameraEntity(app.engine, true);
    camera.getCamera().zNear = 0.02;
    camera.getCamera().zFar = 60;
    const v = { camera: camera, alpha: CAMERA[0], beta: CAMERA[1], radius: CAMERA[2], target: [CAMERA[3], CAMERA[4], CAMERA[5]], fov: 0.8, aspect: 1 };
    let drag = null;
    v.update = function () {
        const x = Math.cos(v.alpha) * Math.sin(v.beta), y = Math.cos(v.beta), z = -Math.sin(v.alpha) * Math.sin(v.beta);
        const t = v.target;
        camera.position = Rn.Vector3.fromCopy3(t[0] + v.radius * x, t[1] + v.radius * y, -t[2] + v.radius * z);
        camera.getCamera().direction = Rn.Vector3.fromCopy3(-x, -y, -z);
        camera.getCamera().up = Rn.Vector3.fromCopy3(0, 1, 0);
        v.eye = [t[0] + v.radius * x, t[1] + v.radius * y, -t[2] + v.radius * z];
        v.forward = [-x, -y, -z];
    };
    v.resize = function () {
        resizeApp(app, canvas);
        const bounds = canvas.parentElement.getBoundingClientRect();
        v.aspect = Math.max(0.1, bounds.width / Math.max(1, bounds.height));
        camera.getCamera().aspect = v.aspect;
        camera.getCamera().setFovyAndChangeFocalLength(v.fov / DEG);
    };
    v.reset = function () {
        v.alpha = CAMERA[0];
        v.beta = CAMERA[1];
        v.target = [CAMERA[3], CAMERA[4], CAMERA[5]];
        v.radius = CAMERA[2] / Math.min(1, v.aspect * 0.62);
        v.update();
    };
    canvas.addEventListener('pointerdown', function (event) {
        drag = { x: event.clientX, y: event.clientY, startX: event.clientX, startY: event.clientY, button: event.button };
        canvas.setPointerCapture(event.pointerId);
        canvas.focus();
    });
    canvas.addEventListener('pointermove', function (event) {
        if (!drag) return;
        v.alpha -= (event.clientX - drag.x) * 0.35 * DEG;
        v.beta = M.clamp(v.beta - (event.clientY - drag.y) * 0.2 * DEG, 10 * DEG, 1.5);
        drag.x = event.clientX;
        drag.y = event.clientY;
        v.update();
    });
    canvas.addEventListener('pointerup', function (event) {
        if (drag && drag.button === 0 && Math.hypot(event.clientX - drag.startX, event.clientY - drag.startY) < 5) {
            clickFloor(event);
        }
        drag = null;
    });
    canvas.addEventListener('pointercancel', function () { drag = null; });
    canvas.addEventListener('wheel', function (event) {
        event.preventDefault();
        v.radius = M.clamp(v.radius * Math.exp(event.deltaY * 0.001), 0.6, 8);
        v.update();
    }, { passive: false });
    new ResizeObserver(v.resize).observe(canvas.parentElement);
    v.resize();
    v.reset();
    return v;
}

// A click on the field drops a ball above the point that the ray of the
// click meets first.
function clickFloor(event) {
    if (!physics) {
        return;
    }
    const rect = canvas.getBoundingClientRect();
    const nx = (event.clientX - rect.left) / rect.width * 2 - 1, ny = 1 - (event.clientY - rect.top) / rect.height * 2;
    const f = view.forward, right = M.cross(f, [0, 1, 0]);
    const r = M.scl(right, 1 / M.len(right)), u = M.cross(r, f), t = Math.tan(view.fov / 2);
    const d = M.add(f, M.add(M.scl(r, nx * t * view.aspect), M.scl(u, ny * t)));
    const dir = M.scl(d, 1 / M.len(d));
    const hit = physics.castRay(new RAPIER.Ray(vec(view.eye), vec(dir)), 30, true);
    if (!hit) {
        return;
    }
    const toi = hit.timeOfImpact !== undefined ? hit.timeOfImpact : hit.toi;
    const p = fromE(vec(M.add(view.eye, M.scl(dir, toi))));
    if (Math.abs(p[0]) < FIELD[0] - 0.08 && Math.abs(p[1]) < FIELD[1] - 0.08) {
        dropBall(p[0], p[1], Math.max(0.6, p[2] + 0.5));
    }
}

const STEER = { w: [1, 0], arrowup: [1, 0], s: [-1, 0], arrowdown: [-1, 0], a: [0, 1], arrowleft: [0, 1], d: [0, -1], arrowright: [0, -1] };

function onKey(event) {
    const key = event.key.toLowerCase();
    if (!STEER[key]) {
        return;
    }
    if (event.type === 'keydown') {
        keys.add(key);
        setSoloMode('manual');
    } else {
        keys.delete(key);
    }
    let forward = 0, turn = 0;
    keys.forEach(function (k) { forward += STEER[k][0]; turn += STEER[k][1]; });
    solo.manual = { forward: M.clamp(forward, -1, 1), turn: M.clamp(turn, -1, 1) };
    event.preventDefault();
}

function setSoloMode(mode) {
    solo.mode = mode;
    solo.charge = null;
    document.getElementById('solo-mode').value = mode;
}

// ---------- Drawing each frame ----------
function draw() {
    for (const [robot, list] of [[soloRobot, looks.solo], [armRobot, looks.ur5]]) {
        const poses = robot.bodies.map(function (entry) { return poseOf(entry.body); });
        for (const item of list) {
            placeEntity(item.entity, M.Tmul(poses[item.body], item.T));
        }
    }
    cubes.forEach(function (c, i) { placeEntity(looks.cubes[i], poseOf(c.body)); });
    for (const ball of balls) {
        placeEntity(looks.balls[ball.slot], poseOf(ball.body));
        placeEntity(looks.ballShapes[ball.slot], poseOf(ball.body));
    }
    if (shapesVisible) {
        world.colliders.forEach(function (collider, i) {
            const p = collider.translation(), q = collider.rotation();
            looks.shapes[i].position = Rn.Vector3.fromCopy3(p.x, p.y, p.z);
            looks.shapes[i].rotation = Rn.Quaternion.fromCopy4(q.x, q.y, q.z, q.w);
        });
    }
    if (follow === 'solo' || follow === 'tool') {
        const p = follow === 'tool' ? tipNow().p : soloRobot.pose('base_link').p, goal = [p[0], p[2], p[1]];
        view.target = follow === 'tool' ? goal : view.target.map(function (v, i) { return v + (goal[i] - v) * 0.08; });
        view.update();
    }
    updateReadouts();
    render(app);
}

// ---------- Panel ----------
function fixed(value, digits) {
    return Number.isFinite(value) ? value.toFixed(digits) : '--';
}

function updateReadouts() {
    const base = soloRobot.pose('base_link'), a = solo.attitude(base.R);
    const v = fromE(soloRobot.link('base_link').body.body.linvel());
    const n = task.count;
    const tipError = M.len(M.sub(M.add(task.cur.p, task.fix), tipNow().p));
    document.getElementById('demo-stage').textContent = task.status;
    document.getElementById('pyramid').textContent = n + ' / 6 cubes in place';
    document.getElementById('pyramids').textContent = String(task.stats.pyramids);
    document.getElementById('risk').textContent = task.wristRisk ? 'Close to stack' : 'No warning';
    document.getElementById('miss').textContent = task.lastMiss;
    document.getElementById('picks').textContent = task.stats.picks + ' / ' + task.stats.places + ' / ' + task.stats.missed;
    document.getElementById('suction').textContent = grip ? 'holding the ' + cubes[grip.cube].name + ' cube' : 'off';
    document.getElementById('tip-error').textContent = fixed(tipError * 1000, 1) + ' mm';
    document.getElementById('cleared').textContent = String(task.stats.cleared);
    document.getElementById('respawns').textContent = String(task.stats.respawns);
    document.getElementById('solo-speed').textContent = fixed(Math.hypot(v[0], v[1]), 2) + ' m/s / ' + fixed(solo.w / DEG, 0) + ' deg/s';
    document.getElementById('solo-height').textContent = fixed(base.p[2] * 1000, 0) + ' mm';
    document.getElementById('solo-tilt').textContent = fixed(a.roll / DEG, 1) + ' / ' + fixed(a.pitch / DEG, 1) + ' deg';
    document.getElementById('solo-falls').textContent = String(solo.falls);
    document.getElementById('time').textContent = (physicsTicks * TIME_STEP).toFixed(2) + ' s';
    document.getElementById('hud-status').textContent = 'UR5: ' + task.status;
    document.getElementById('hud-pyramid').textContent = n + ' / 6';
    document.getElementById('hud-solo').textContent = !soloPower() ? 'motors off' : solo.charge ? 'running through' :
        solo.mode === 'manual' ? 'manual' : autoDemo ? 'patrol' : 'standing';
}

function syncFile() {
    const describe = function (d) { return d.links.size + ' / ' + d.bodies.length + ' / ' + d.joints.length; };
    document.getElementById('solo-file').textContent = describe(models.solo);
    document.getElementById('solo-mass').textContent = models.solo.mass.toFixed(3) + ' kg';
    document.getElementById('ur5-file').textContent = describe(models.ur5);
    document.getElementById('ur5-mass').textContent = models.ur5.mass.toFixed(3) + ' kg';
    document.getElementById('stl-count').textContent = models.stl.size + ' / ' + models.triangles;
}

function setDemo(enabled) {
    autoDemo = enabled;
    solo.autopilot = enabled;
    task.autopilot = enabled;
    if (!enabled) {
        solo.charge = null;
    }
    document.getElementById('demo').checked = enabled;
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
    stepPhysics();
    draw();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    document.getElementById('shapes').checked = visible;
    looks.shapes.forEach(function (entity) { setVisible(entity, visible); });
    balls.forEach(function (ball) { setVisible(looks.ballShapes[ball.slot], visible); });
}

// A new Rapier world; what is drawn stays. The Rapier world frees every
// body, collider and joint in it.
function resetSimulation() {
    const mode = solo ? solo.mode : 'auto';
    release();
    balls.forEach(function (ball) {
        setVisible(looks.balls[ball.slot], false);
        setVisible(looks.ballShapes[ball.slot], false);
    });
    physics.free();
    physics = null;
    loop.reset();
    physicsTicks = 0;
    paused = false;
    keys.clear();
    createWorld();
    view.reset();
    solo.mode = mode;
    syncControls();
}

function syncControls() {
    document.getElementById('pause').textContent = 'Pause';
    document.getElementById('solo-mode').value = solo.mode;
    setDemo(autoDemo);
    setPhysicsShapes(shapesVisible);
    for (const joint of soloRobot.joints) {
        joint.power(soloPower());
    }
    draw();
}

function setupControls() {
    document.getElementById('solo-mode').addEventListener('change', function (event) {
        setSoloMode(event.target.value);
        solo.manual = { forward: 0, turn: 0 };
    });
    document.getElementById('solo-power').addEventListener('change', function (event) {
        for (const joint of soloRobot.joints) {
            joint.power(event.target.checked);
        }
        if (event.target.checked) {
            // Give it a moment before the fall check counts.
            solo.down = 0.6;
        } else {
            solo.charge = null;
        }
    });
    document.getElementById('sweep').addEventListener('click', function () { task.sweep(); });
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
    });
    document.getElementById('follow').addEventListener('change', function (event) {
        follow = event.target.value;
        const top = follow === 'top', tool = follow === 'tool';
        view.target = [CAMERA[3], CAMERA[4], CAMERA[5]];
        view.alpha = top ? -Math.PI / 2 : CAMERA[0];
        view.beta = top ? 0.015 : CAMERA[1];
        view.radius = tool ? 0.85 : (top ? 4.5 : CAMERA[2]) / Math.min(1, view.aspect * 0.62);
        view.update();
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
        shapesVisible = false;
        document.getElementById('solo-power').checked = true;
        if (solo) {
            solo.mode = 'auto';
        }
        resetSimulation();
        const select = document.getElementById('follow');
        select.value = 'orbit';
        select.dispatchEvent(new Event('change'));
    });
    canvas.addEventListener('keydown', onKey);
    canvas.addEventListener('keyup', onKey);
    syncFile();
    syncControls();
}

// Counts of what a world is made of, to see that Reset leaves nothing behind.
function counts() {
    return [physics.bodies.len(), physics.colliders.len(), physics.impulseJoints.len(),
        app.engine.entityRepository.getEntitiesNumber(), paints.size, looks.entities.length,
        looks.entities.filter(function (entity) { return entity.getSceneGraph().isVisible; }).length];
}

// The state and functions that tests/rhodonite-rapier/robot_lab.js uses.
// Poses are in the frames of URDF unless they belong to Rapier or Rhodonite.
window.sample = {
    TIME_STEP: TIME_STEP, DEG: DEG, M: M, CUBE: CUBE, ARM_JOINTS: ARM_JOINTS, ARM_HOME: ARM_HOME, FIELD: FIELD, SOLVER: SOLVER,
    RAPIER: RAPIER, Rn: Rn,
    get app() { return app; },
    get physics() { return physics; },
    get world() { return world; },
    get looks() { return looks; },
    get models() { return models; },
    get soloRobot() { return soloRobot; },
    get armRobot() { return armRobot; },
    get solo() { return solo; },
    get task() { return task; },
    get armChain() { return armChain; },
    get cubes() { return cubes; },
    get balls() { return balls; },
    get grip() { return grip; },
    get physicsTicks() { return physicsTicks; },
    get paused() { return paused; },
    get shapesVisible() { return shapesVisible; },
    set shapesVisible(value) { shapesVisible = value; },
    get autoDemo() { return autoDemo; },
    set autoDemo(value) { autoDemo = value; },
    get renderer() { return app.renderer; },
    step: stepPhysics,
    poseOf: poseOf,
    fromE: fromE,
    cubeState: cubeState,
    tipNow: tipNow,
    dropBall: dropBall,
    resetSimulation: resetSimulation,
    setSoloMode: setSoloMode,
    setDemo: setDemo,
    setPaused: setPaused,
    stepOnce: stepOnce,
    setPhysicsShapes: setPhysicsShapes,
    updateReadouts: updateReadouts,
    draw: draw,
    counts: counts,
    shapeLines: shapeLines,
    // One frame of the render loop of the given length.
    frame: function (milliseconds) {
        const wasRunning = loop.running;
        loop.start();
        if (!paused) {
            loop.advance(milliseconds / 1000);
        }
        if (!wasRunning) {
            loop.stop();
        }
        draw();
    },
    stopLoop: function () {
        manualMode = true;
        loop.stop();
    },
    startLoop: function () {
        manualMode = false;
        loop.start();
    }
};

async function init() {
    await loadRapier();
    app = await createApp(canvas, new URLSearchParams(location.search).get('renderer') || 'auto');
    view = createView();
    models = await loadModels();
    await createLooks();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    createWorld();
    createShapeLooks();
    setupControls();
    document.getElementById('status').textContent = app.renderer + ' | Rhodonite ' + RHODONITE_VERSION +
        ' | Rapier ' + RAPIER_VERSION + ' | Physics: 960 Hz';
    document.getElementById('controls').disabled = false;
    app.engine.startRenderLoop(function (time) {
        try {
            if (lastFrameTime === 0) {
                lastFrameTime = time;
            }
            const delta = Math.min((time - lastFrameTime) / 1000, 0.1);
            lastFrameTime = time;
            if (!manualMode && !paused) {
                loop.advance(delta);
            }
            draw();
        } catch (error) {
            reportError(error);
        }
    });
}

init().catch(reportError);
