import { THREE, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage, disposeObject,
    objectCount, setMassFrame } from '../physx-common.js';
import { ConvexGeometry } from 'three/addons/geometries/ConvexGeometry.js';

// The Robot Lab sample: a Solo12 quadruped and a UR5 arm, both read from
// URDF files with STL meshes, share a floor. Solo12 trots on its 12 joint
// motors; the UR5 stacks six cubes into a pyramid with a suction cup; when
// the pyramid stands, Solo12 runs through it and the arm builds it again.
//
// Each robot is one PhysX articulation. Every link has the mass and inertia
// of its URDF file, and every joint is a joint of the articulation with its
// limits and a torque-limited drive. The robots are computed in the frames
// of URDF (right-handed, Z up); the scene is right-handed with Y up, and a
// point (x, y, z) of URDF is the point (x, z, -y) of the scene. That is a
// proper rotation, so a joint turns in the sense of the URDF about the
// turned axis, and its joint position is the URDF joint position.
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
// Collision groups. The filter shader of physx-js-webidl lets two shapes
// collide when the group of either is in the mask of the other, so a robot
// shape and the pedestal both leave the robot's group out of their masks.
const ALL = 0xffffffff;
const MASK = { solo: 2, arm: 4 };
const CUBE_COLORS = ['#e9a63f', '#e26f52', '#45b5a3', '#5c93cc', '#b57fd0', '#d8dde2'];
const CUBE_NAMES = ['amber', 'red', 'teal', 'blue', 'violet', 'white'];
const BALL_SECONDS = 14;
const CAMERA = [-1.98, 1.0, 3.7, -0.1, 0.1, 0];
const SHAPE_ALPHA = 0.3;
// Solver iterations (position, velocity) of both articulations: the default
// of PhysX. With 16 and 4 the standing joints held 0.05 instead of 0.24
// degrees and the feet followed their targets within 0.9 instead of 1.2 mm,
// but the 600 s run built fewer pyramids (7 instead of 11), so nothing is
// gained. The cubes keep the default too.
const ITERATIONS = [4, 1];
// The position drive of the UR5 joints, in place of the position motor of
// Havok: a stiff spring (N m/rad) with a damper (N m s/rad) towards the
// joint target and its rate, within the effort of the file. At home, gravity
// bends the shoulder by 0.12 mrad and the elbow by 0.07 mrad.
const ARM_DRIVE = { stiffness: 2e5, damping: 2e3 };
// The floor: the textured field and the room around it, in the colours of
// the Babylon.js sample. The plain floors of this stack use #8c96a3, but a
// field of that base was drawn at about (148, 158, 172) on screen, against
// (103, 110, 122) in the Babylon.js sample; with #636b76 it is drawn at
// about the same as there. The room around the field is drawn lighter there,
// at (127, 136, 151), and room gets the base that gives that here.
const FLOOR = { base: '#636b76', minor: '#6d7682', mid: '#7d8a99', bold: '#a3b1c2', reach: '#c3cfdc', room: '#7a8391' };

const canvas = document.getElementById('c');
let PhysX = null;
let physics = null;
let stage;
let physicsWorld;
let root;
let viewer;
let models;
let world;
let soloRobot;
let armRobot;
let solo;
let task;
let armChain;
let cubes = [];
let balls = [];
let grip = null;
let lamp;
let autoDemo = true;
let paused = false;
let follow = 'orbit';
let shapesVisible = false;
let physicsTicks = 0;
let randomState = 1;
let running = false;
let lastFrame = null;
let cooking = null;
let paints = {};
const keys = new Set();

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    running = false;
}

// ---------- URDF frames and scene frames ----------
// From URDF to the scene is the rotation (x, y, z) -> (x, z, -y).
function toV(p) {
    return new THREE.Vector3(p[0], p[2], -p[1]);
}
function toQ(R) {
    const q = M.Rquat(R);
    return new THREE.Quaternion(q[0], q[2], -q[1], q[3]);
}
// The pose of a PhysX actor in URDF frames. getGlobalPose() returns an
// object that the next call overwrites, so it is read at once.
function poseOf(actor) {
    const t = actor.getGlobalPose();
    return { R: M.quatR([t.q.x, -t.q.z, t.q.y, t.q.w]), p: [t.p.x, -t.p.z, t.p.y] };
}
// A tensor of URDF frames in the scene: S I S^T.
function sceneTensor(m) {
    return [
        [m[0][0], m[0][2], -m[0][1]],
        [m[2][0], m[2][2], -m[2][1]],
        [-m[1][0], -m[1][2], m[1][1]]
    ];
}
// A velocity of the scene in URDF frames.
function urdfVector(v) {
    return [v.x, -v.z, v.y];
}

function withTransform(position, rotation, use) {
    const p = new PhysX.PxVec3(position.x, position.y, position.z);
    const q = new PhysX.PxQuat(rotation.x, rotation.y, rotation.z, rotation.w);
    const t = new PhysX.PxTransform(p, q);
    PhysX.destroy(p);
    PhysX.destroy(q);
    try {
        return use(t);
    } finally {
        PhysX.destroy(t);
    }
}

function withVector(x, y, z, use) {
    const v = new PhysX.PxVec3(x, y, z);
    try {
        return use(v);
    } finally {
        PhysX.destroy(v);
    }
}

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

// Reads both URDF files and every STL file they name, once. The STL corners
// are turned into the frame of the scene and given smooth normals here.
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
        const positions = new Float32Array(stl.positions.length);
        for (let i = 0; i < positions.length; i += 3) {
            positions[i] = stl.positions[i];
            positions[i + 1] = stl.positions[i + 2];
            positions[i + 2] = -stl.positions[i + 1];
        }
        // The face normal at each corner. The frame turns without a mirror,
        // so the corners keep their order around the outward normal.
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
        // The corners without repeats, for the convex hull.
        const seen = new Set(), points = [];
        for (let i = 0; i < positions.length; i += 3) {
            const key = Math.round(positions[i] * 1e6) + ',' + Math.round(positions[i + 1] * 1e6) + ',' + Math.round(positions[i + 2] * 1e6);
            if (!seen.has(key)) {
                seen.add(key);
                points.push([positions[i], positions[i + 1], positions[i + 2]]);
            }
        }
        result.stl.set(file, { positions: positions, normals: StlMesh.smoothNormals(positions, flat), points: points, triangles: stl.triangles });
        result.triangles += stl.triangles;
    }));
    return result;
}

// ---------- Shapes ----------
function cookingParams() {
    if (!cooking) {
        cooking = new PhysX.PxCookingParams(new PhysX.PxTolerancesScale());
        // Every side of a hull is kept: by default PhysX merges the sides
        // that lie within 0.7 mm of one plane.
        cooking.planeTolerance = 0;
    }
    return cooking;
}

// The convex hull of points (arrays [x, y, z]) as a PhysX convex mesh, and
// the corners of the hull that PhysX keeps (at most 255).
function convexHull(points) {
    const array = new PhysX.PxArray_PxVec3();
    const point = new PhysX.PxVec3(0, 0, 0);
    for (const p of points) {
        point.x = p[0];
        point.y = p[1];
        point.z = p[2];
        array.pushBack(point);
    }
    const desc = new PhysX.PxConvexMeshDesc();
    desc.points.count = array.size();
    desc.points.stride = 12;
    desc.points.data = array.begin();
    // PxConvexFlag::eCOMPUTE_CONVEX
    const flags = new PhysX.PxConvexFlags(1 << 1);
    desc.flags = flags;
    const mesh = PhysX.PxTopLevelFunctions.prototype.CreateConvexMesh(cookingParams(), desc);
    PhysX.destroy(flags);
    PhysX.destroy(desc);
    PhysX.destroy(array);
    PhysX.destroy(point);
    if (!mesh) {
        throw new Error('PhysX could not cook a convex hull of ' + points.length + ' points.');
    }
    const first = PhysX.getPointer(mesh.getVertices());
    const corners = [];
    for (let i = 0; i < mesh.getNbVertices(); i++) {
        const v = PhysX.wrapPointer(first + 12 * i, PhysX.PxVec3);
        corners.push([v.x, v.y, v.z]);
    }
    return { mesh: mesh, corners: corners };
}

// Two rings of points around a cylinder along Y, as the mesh of a cylinder
// of 24 sides that the Babylon.js sample makes a hull of.
function cylinderPoints(radius, length) {
    const points = [];
    for (let i = 0; i < 24; i++) {
        const a = 2 * Math.PI * i / 24;
        for (const y of [-length / 2, length / 2]) {
            points.push([radius * Math.cos(a), y, radius * Math.sin(a)]);
        }
    }
    return points;
}

// Adds a shape to the actor of a record. what: { type: 'box', size: [x, y, z] }
// (scene axes), { type: 'sphere', radius } or { type: 'hull', points };
// opt: { friction, restitution, group, mask, offset, rotation }.
function addShape(record, what, opt) {
    let geometry, mesh = null, draw;
    if (what.type === 'box') {
        geometry = new PhysX.PxBoxGeometry(what.size[0] / 2, what.size[1] / 2, what.size[2] / 2);
        draw = { type: 'box', size: what.size };
    } else if (what.type === 'sphere') {
        geometry = new PhysX.PxSphereGeometry(what.radius);
        draw = { type: 'sphere', radius: what.radius };
    } else {
        const hull = convexHull(what.points);
        mesh = hull.mesh;
        geometry = new PhysX.PxConvexMeshGeometry(mesh);
        draw = { type: 'hull', points: hull.corners, source: what.points.length };
    }
    const shape = physics.createShape(geometry, physicsWorld.material(opt.friction, opt.restitution || 0), true);
    const offset = opt.offset || new THREE.Vector3(), rotation = opt.rotation || new THREE.Quaternion();
    withTransform(offset, rotation, function (pose) { shape.setLocalPose(pose); });
    const filter = new PhysX.PxFilterData(opt.group === undefined ? ALL : opt.group, opt.mask === undefined ? ALL : opt.mask, 0, 0);
    shape.setSimulationFilterData(filter);
    PhysX.destroy(filter);
    record.actor.attachShape(shape);
    // The actor holds the shape now, and the shape holds the mesh.
    shape.release();
    if (mesh) {
        mesh.release();
    }
    PhysX.destroy(geometry);
    record.shapes.push({ shape: shape, draw: draw, offset: offset, rotation: rotation });
}

function newActor(name, position, rotation, dynamic) {
    const actor = withTransform(position, rotation, function (pose) {
        return dynamic ? physics.createRigidDynamic(pose) : physics.createRigidStatic(pose);
    });
    return { name: name, actor: actor, shapes: [], dynamic: dynamic };
}

function addActor(record) {
    physicsWorld.scene.addActor(record.actor);
    physicsWorld.owned.push(record.actor);
    world.records.push(record);
    return record;
}

function removeActor(record) {
    viewer.hide(record);
    physicsWorld.scene.removeActor(record.actor);
    record.actor.release();
    physicsWorld.owned.splice(physicsWorld.owned.indexOf(record.actor), 1);
    world.records.splice(world.records.indexOf(record), 1);
}

function setVelocities(actor) {
    withVector(0, 0, 0, function (zero) {
        actor.setLinearVelocity(zero, true);
        actor.setAngularVelocity(zero, true);
    });
}

// ---------- Scene ----------
function paint(hex, gloss) {
    const key = hex + '/' + gloss;
    if (!paints[key]) {
        paints[key] = new THREE.MeshPhongMaterial({ color: new THREE.Color(hex), specular: new THREE.Color(gloss, gloss, gloss),
            shininess: 12 + 180 * gloss, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 });
    }
    return paints[key];
}

function caster(mesh) {
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    return mesh;
}

// The floor carries the layout: the reach of the arm, the build and supply
// places and the patrol route of Solo12, on a 50 mm grid.
function floorTexture() {
    const S = 500, W = Math.round(2 * FIELD[0] * S), H = Math.round(2 * FIELD[1] * S);
    const drawing = document.createElement('canvas');
    drawing.width = W;
    drawing.height = H;
    const g = drawing.getContext('2d');
    const px = function (x, y) { return [(x + FIELD[0]) * S, (FIELD[1] - y) * S]; };
    g.fillStyle = FLOOR.base;
    g.fillRect(0, 0, W, H);
    for (let i = -40; i <= 40; i++) {
        const bold = i % 10 === 0, mid = i % 2 === 0;
        g.strokeStyle = bold ? FLOOR.bold : mid ? FLOOR.mid : FLOOR.minor;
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
    g.strokeStyle = FLOOR.reach;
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
    const texture = new THREE.CanvasTexture(drawing);
    texture.colorSpace = THREE.SRGBColorSpace;
    texture.anisotropy = stage.renderer.capabilities.getMaxAnisotropy();
    return texture;
}

// A static box; size and position in URDF frames.
function staticBox(name, size, position, hex, mask) {
    const scene = [size[0], size[2], size[1]];
    const mesh = caster(new THREE.Mesh(new THREE.BoxGeometry(scene[0], scene[1], scene[2]), paint(hex, 0.12)));
    mesh.name = name;
    mesh.position.copy(toV(position));
    root.add(mesh);
    const record = newActor(name, toV(position), new THREE.Quaternion(), false);
    // A box in a robot's group leaves that group out of its mask, so the robot does not touch it.
    addShape(record, { type: 'box', size: scene }, { friction: 0.6, restitution: 0.2, group: mask || ALL, mask: mask ? ALL ^ mask : ALL });
    addActor(record);
    return mesh;
}

// ---------- Robots ----------
// Builds the links, shapes and joints of a URDF description as one PhysX
// articulation. opt: { id, base, fixed, mask, q0, effort(joint), color(link),
// friction, damping, gain, vmax, positionDrive, minInertia, iterations }
function createRobot(desc, opt) {
    const robot = { id: opt.id, desc: desc, q: {}, bodies: [], joints: [], gain: opt.gain };
    for (const joint of desc.joints) {
        robot.q[joint.name] = (opt.q0 && opt.q0[joint.name]) || 0;
    }
    const frames = UrdfRobot.place(desc, robot.q, opt.base);
    const articulation = new Articulation(physicsWorld, opt.iterations, !opt.fixed);
    robot.articulation = articulation;
    const geometries = new Map();
    const geometry = function (file) {
        if (!geometries.has(file)) {
            const data = models.stl.get(file);
            const g = new THREE.BufferGeometry();
            g.setAttribute('position', new THREE.BufferAttribute(data.positions, 3));
            g.setAttribute('normal', new THREE.BufferAttribute(data.normals, 3));
            g.computeBoundingSphere();
            geometries.set(file, g);
        }
        return geometries.get(file);
    };
    const hullPoints = function (file, scale) {
        const s = toV(scale);
        return models.stl.get(file).points.map(function (p) { return [p[0] * s.x, p[1] * s.y, p[2] * Math.abs(s.z)]; });
    };
    desc.bodies.forEach(function (b, index) {
        const frame = frames[index];
        const parent = b.parent >= 0 ? robot.bodies[b.parent].link : null;
        const link = articulation.addLink(opt.id + '/' + b.name, parent, toV(frame.p), toQ(frame.R), null, [], [0, opt.damping]);
        const node = new THREE.Group();
        node.name = opt.id + '/' + b.name;
        root.add(node);
        const entry = { desc: b, link: link, node: node, visuals: [] };
        for (const v of b.visuals) {
            let mesh;
            if (v.type === 'mesh') {
                if (!models.stl.has(v.file)) {
                    continue;
                }
                mesh = new THREE.Mesh(geometry(v.file));
                const s = toV(v.scale);
                mesh.scale.set(s.x, s.y, Math.abs(s.z));
            } else if (v.type === 'box') {
                mesh = new THREE.Mesh(new THREE.BoxGeometry(v.size[0], v.size[2], v.size[1]));
            } else if (v.type === 'cylinder') {
                // A cylinder of URDF runs along z, one of three.js along y: the turn from URDF to the scene maps one onto the other.
                mesh = new THREE.Mesh(new THREE.CylinderGeometry(v.radius, v.radius, v.length, 32));
            } else if (v.type === 'sphere') {
                mesh = new THREE.Mesh(new THREE.SphereGeometry(v.radius, 24, 16));
            } else {
                continue;
            }
            mesh.name = b.name;
            mesh.position.copy(toV(v.T.p));
            mesh.quaternion.copy(toQ(v.T.R));
            mesh.material = paint(v.color || opt.color(v.link), 0.3);
            if (v.emissive) {
                mesh.material = mesh.material.clone();
                mesh.material.emissive = new THREE.Color(v.color);
                entry.lamp = mesh.material;
            }
            node.add(caster(mesh));
            entry.visuals.push(mesh);
        }
        // The links of one robot do not collide with each other.
        for (const c of b.colliders) {
            const shapeOpt = {
                friction: c.friction !== undefined ? c.friction : opt.friction, restitution: 0.05,
                group: opt.mask, mask: ALL ^ opt.mask, offset: toV(c.T.p), rotation: toQ(c.T.R)
            };
            if (c.type === 'mesh') {
                if (!models.stl.has(c.file)) {
                    continue;
                }
                addShape(link, { type: 'hull', points: hullPoints(c.file, c.scale) }, shapeOpt);
            } else if (c.type === 'box') {
                addShape(link, { type: 'box', size: [c.size[0], c.size[2], c.size[1]] }, shapeOpt);
            } else if (c.type === 'cylinder') {
                addShape(link, { type: 'hull', points: cylinderPoints(c.radius, c.length) }, shapeOpt);
            } else if (c.type === 'sphere') {
                addShape(link, { type: 'sphere', radius: c.radius }, shapeOpt);
            }
        }
        // The mass, centre of mass and inertia of the URDF links of the body, in scene frames.
        const S = b.inertia.map(function (row) { return row.slice(); });
        for (let i = 0; i < 3; i++) {
            S[i][i] = Math.max(S[i][i], 1e-7);
        }
        const principal = M.principal(sceneTensor(S));
        if (b.parent >= 0 && opt.minInertia) {
            principal.d = principal.d.map(function (d) { return Math.max(d, opt.minInertia); });
        }
        setMassFrame(link, Math.max(1e-3, b.mass), toV(b.com),
            new THREE.Quaternion(principal.q[0], principal.q[1], principal.q[2], principal.q[3]),
            new THREE.Vector3(principal.d[0], principal.d[1], principal.d[2]));
        robot.bodies.push(entry);
        world.records.push(link);
    });

    const J = PhysX.PxArticulationJointTypeEnum, A = PhysX.PxArticulationAxisEnum;
    for (const j of desc.joints) {
        const parent = robot.bodies[j.parent], child = robot.bodies[j.child];
        const slide = j.type === 'prismatic';
        // PhysX moves a joint along or about the X axis of its two frames.
        const toAxis = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(1, 0, 0), toV(j.axis).normalize());
        const effort = opt.effort(j);
        const vmax = Math.min(j.velocity || 10, opt.vmax || 10);
        const record = articulation.framedJoint(child.link, slide ? J.ePRISMATIC : J.eREVOLUTE, slide ? A.eX : A.eTWIST,
            { position: toV(j.Tp.p), rotation: toQ(j.Tp.R).multiply(toAxis) },
            { position: new THREE.Vector3(), rotation: toAxis.clone() },
            j.limited ? j.lower : null, j.upper, effort, robot.q[j.name]);
        // Solo12 uses a velocity drive with a proportional loop: a position
        // servo with a torque limit. Target speed = rate of the target + gain
        // * angle error. The UR5 uses the position drive of PhysX.
        const servo = !opt.positionDrive;
        if (!servo) {
            Articulation.setPositionDrive(record, ARM_DRIVE.stiffness, ARM_DRIVE.damping);
            record.joint.setDriveTarget(record.axis, robot.q[j.name], true);
        }
        const joint = {
            name: j.name, desc: j, body: child, parent: parent, effort: effort, slide: slide, rate: 0, record: record,
            set: function (q) {
                joint.rate = (q - robot.q[j.name]) / TIME_STEP;
                robot.q[j.name] = q;
                if (!servo) {
                    record.joint.setDriveTarget(record.axis, q, true);
                    record.joint.setDriveVelocity(record.axis, joint.rate, true);
                }
            },
            drive: function (v) { record.joint.setDriveVelocity(record.axis, M.clamp(v, -vmax, vmax), true); },
            power: function (on) { Articulation.setTorque(record, on ? effort : 0); },
            // The joint position of the articulation.
            measure: function () { return record.joint.getJointPosition(record.axis); }
        };
        robot.joints.push(joint);
    }
    articulation.finish();
    // Called before every physics step.
    robot.servo = function () {
        if (opt.positionDrive) {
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
        return M.Tmul(poseOf(l.body.link.actor), l.rel);
    };
    // Puts every link at the pose of the joint targets on the given base, at rest.
    robot.teleport = function (base) {
        const art = articulation.articulation;
        if (!opt.fixed) {
            withTransform(toV(base.p), toQ(base.R), function (pose) { art.setRootGlobalPose(pose, true); });
            withVector(0, 0, 0, function (zero) {
                art.setRootLinearVelocity(zero, true);
                art.setRootAngularVelocity(zero, true);
            });
        }
        for (const joint of robot.joints) {
            joint.record.joint.setJointPosition(joint.record.axis, robot.q[joint.name]);
            joint.record.joint.setJointVelocity(joint.record.axis, 0);
            if (opt.positionDrive) {
                joint.record.joint.setDriveTarget(joint.record.axis, robot.q[joint.name], true);
                joint.record.joint.setDriveVelocity(joint.record.axis, 0, true);
            }
        }
        // PxArticulationKinematicFlag::ePOSITION | eVELOCITY
        const flags = new PhysX.PxArticulationKinematicFlags(3);
        art.updateKinematic(flags);
        PhysX.destroy(flags);
    };
    geometries.forEach(function (g) { world.geometries.push(g); });
    return robot;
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

function createRobots() {
    const soloQ0 = {};
    for (const joint of models.solo.joints) {
        soloQ0[joint.name] = SoloController.standingAngle(joint.name);
    }
    soloRobot = createRobot(models.solo, {
        id: 'solo12', base: M.T(M.I3, [SOLO_START[0], SOLO_START[1], SOLO_HEIGHT]), mask: MASK.solo, q0: soloQ0,
        effort: function () { return 3.2; }, gain: 45, vmax: 14, friction: 0.95, damping: 0.05, color: soloColor,
        iterations: ITERATIONS,
        // As in the Babylon.js sample, each principal moment of a leg body is
        // raised to at least 5e-4 kg m^2, about the largest moment of an upper
        // leg, as the rotor of a geared motor adds inertia at a joint. The
        // masses stay those of the file.
        minInertia: 5e-4
    });
    armRobot = createRobot(models.ur5, {
        id: 'ur5', base: M.T(M.I3, ARM), fixed: true, mask: MASK.arm,
        q0: Object.fromEntries(ARM_JOINTS.map(function (n, i) { return [n, ARM_HOME[i]]; })),
        effort: function (j) { return j.effort; }, positionDrive: true, friction: 0.5, damping: 0.3, color: ur5Color,
        iterations: ITERATIONS
    });
    lamp = armRobot.link('tool0').body.lamp;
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
    armRobot.teleport(M.T(M.I3, ARM));
    solo.autopilot = autoDemo;
    task.autopilot = autoDemo;
}

// ---------- Cubes, balls and the suction cup ----------
function createCubes() {
    cubes = CUBE_COLORS.map(function (hex, i) {
        const mesh = caster(new THREE.Mesh(new THREE.BoxGeometry(CUBE, CUBE, CUBE), paint(hex, 0.2)));
        mesh.name = 'cube-' + CUBE_NAMES[i];
        root.add(mesh);
        const p = toV([SUPPLY[0] + (i % 3 - 1) * 0.13, SUPPLY[1] + (i < 3 ? 0.07 : -0.07), CUBE / 2 + 0.002]);
        const record = newActor('cube-' + CUBE_NAMES[i], p, toQ(M.Rz((i * 0.7) % 1 - 0.5)), true);
        addShape(record, { type: 'box', size: [CUBE, CUBE, CUBE] }, { friction: 0.85, restitution: 0.02 });
        // The mass, and the moments of inertia of a solid box.
        PhysX.PxRigidBodyExt.prototype.setMassAndUpdateInertia(record.actor, 0.12);
        record.actor.setLinearDamping(0.05);
        record.actor.setAngularDamping(0.3);
        record.actor.setSleepThreshold(0);
        addActor(record);
        record.node = mesh;
        return { name: CUBE_NAMES[i], mesh: mesh, body: record };
    });
}

function cubeState(c) {
    const t = poseOf(c.body.actor), R = t.R;
    const flat = Math.max(Math.abs(R[6]), Math.abs(R[7]), Math.abs(R[8])) > 0.992;
    // The yaw of an edge that lies level, whichever face is up.
    let up = [0, 1, 2].find(function (i) { return Math.abs(R[6 + i]) > 0.9; });
    if (up === undefined) {
        up = 2;
    }
    const h = (up + 1) % 3;
    const v = c.body.actor.getLinearVelocity();
    return {
        p: t.p, flat: flat, still: Math.hypot(v.x, v.y, v.z) < 0.04, yaw: Math.atan2(R[3 + h], R[h]),
        r: Math.hypot(t.p[0] - ARM[0], t.p[1] - ARM[1])
    };
}

function tipNow() {
    const l = armRobot.link('tool0');
    return M.Tmul(poseOf(l.body.link.actor), M.Tmul(l.rel, M.T(M.I3, [0, 0, TOOL])));
}

// The suction cup: a D6 joint of PhysX with every axis locked that holds the
// cube to the wrist in the relative pose they have when the cup touches the
// top of the cube.
function grab(index, top) {
    const wrist = armRobot.link('tool0').body.link, cube = cubes[index];
    grip = { joint: physicsWorld.addD6Joint(wrist, cube.body, toV(top), new THREE.Quaternion(), []), cube: index };
    lamp.emissive.set('#f97316');
}

function release() {
    if (grip) {
        physicsWorld.removeJoint(grip.joint);
        grip = null;
    }
    lamp.emissive.set('#14b8a6');
}

// Random numbers that start the same in every new scene, so a run can be repeated.
function random() {
    randomState = (randomState * 1664525 + 1013904223) >>> 0;
    return randomState / 4294967296;
}

// A cube that is out of reach is dropped back onto the supply place.
function respawn(index) {
    const c = cubes[index];
    const p = [SUPPLY[0] + (random() - 0.5) * 0.24, SUPPLY[1] + (random() - 0.5) * 0.18, 0.42];
    withTransform(toV(p), toQ(M.Rz(random() - 0.5)), function (pose) { c.body.actor.setGlobalPose(pose, true); });
    setVelocities(c.body.actor);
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

function dropBall(x, y, z) {
    if (balls.length >= 10) {
        disposeBall(balls.shift());
    }
    const mesh = caster(new THREE.Mesh(new THREE.SphereGeometry(0.065, 24, 16), paint(['#ef7b5d', '#f2b04a', '#4fc3b0'][balls.length % 3], 0.5)));
    mesh.name = 'ball';
    mesh.userData.noPick = true;
    root.add(mesh);
    const record = newActor('ball', toV([x, y, z]), new THREE.Quaternion(), true);
    addShape(record, { type: 'sphere', radius: 0.065 }, { friction: 0.5, restitution: 0.45 });
    PhysX.PxRigidBodyExt.prototype.setMassAndUpdateInertia(record.actor, 0.16);
    record.actor.setAngularDamping(0.25);
    record.actor.setSleepThreshold(0);
    addActor(record);
    record.node = mesh;
    const ball = { mesh: mesh, body: record, born: physicsTicks };
    balls.push(ball);
    if (shapesVisible) {
        viewer.show(ball.body);
    }
    syncNode(ball.body.actor, mesh);
    return ball;
}

function disposeBall(ball) {
    removeActor(ball.body);
    root.remove(ball.mesh);
    ball.mesh.geometry.dispose();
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

function createWorld() {
    physicsWorld = new PhysicsWorld(-9.81, TIME_STEP);
    root = new THREE.Group();
    stage.scene.add(root);
    paints = {};
    world = { records: [], geometries: [] };
    randomState = 1;
    viewer = createViewer();

    // A thick box gives the feet a firm floor at z = 0; the textured plane is what is drawn.
    const floor = newActor('floor', new THREE.Vector3(0, -0.5, 0), new THREE.Quaternion(), false);
    addShape(floor, { type: 'box', size: [2 * FIELD[0] + 0.12, 1, 2 * FIELD[1] + 0.12] }, { friction: 0.9, restitution: 0.05 });
    addActor(floor);
    const room = new THREE.Mesh(new THREE.PlaneGeometry(16, 16), new THREE.MeshPhongMaterial({ color: new THREE.Color(FLOOR.room),
        specular: new THREE.Color(0.02, 0.02, 0.02), shininess: 16 }));
    room.rotation.x = -Math.PI / 2;
    room.position.y = -0.01;
    room.receiveShadow = true;
    room.userData.noPick = true;
    root.add(room);
    const field = new THREE.Mesh(new THREE.PlaneGeometry(2 * FIELD[0], 2 * FIELD[1]), new THREE.MeshPhongMaterial({
        map: floorTexture(), specular: new THREE.Color(0.04, 0.04, 0.04), shininess: 16 }));
    field.rotation.x = -Math.PI / 2;
    field.receiveShadow = true;
    field.name = 'field';
    root.add(field);
    for (const s of [-1, 1]) {
        staticBox('rail', [2 * FIELD[0] + 0.08, 0.04, 0.09], [0, s * (FIELD[1] + 0.02), 0.045], '#4b5563', 0);
        staticBox('rail', [0.04, 2 * FIELD[1], 0.09], [s * (FIELD[0] + 0.02), 0, 0.045], '#4b5563', 0);
    }
    // The pedestal belongs to the arm's collision group, so the base of the arm does not touch it.
    staticBox('pedestal', [0.3, 0.3, ARM[2]], [ARM[0], ARM[1], ARM[2] / 2], '#48535f', MASK.arm);

    createRobots();
    createCubes();
    physicsWorld.before.push(control);
    physicsWorld.after.push(afterPhysics);
}

const STEER = { w: [1, 0], arrowup: [1, 0], s: [-1, 0], arrowdown: [-1, 0], a: [0, 1], arrowleft: [0, 1], d: [0, -1], arrowright: [0, -1] };

function onKey(event, down) {
    const key = event.key.toLowerCase();
    if (!STEER[key]) {
        return;
    }
    if (down) {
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

// A click on the view, without a drag, drops a ball over the point it hits.
function setupPointer() {
    const raycaster = new THREE.Raycaster();
    let down = null;
    canvas.addEventListener('pointerdown', function (event) {
        down = event.button === 0 ? [event.clientX, event.clientY] : null;
    });
    canvas.addEventListener('pointerup', function (event) {
        if (!down || Math.hypot(event.clientX - down[0], event.clientY - down[1]) > 5) {
            return;
        }
        const rect = canvas.getBoundingClientRect();
        const ndc = new THREE.Vector2((event.clientX - rect.left) / rect.width * 2 - 1, -(event.clientY - rect.top) / rect.height * 2 + 1);
        raycaster.setFromCamera(ndc, stage.camera);
        const hit = raycaster.intersectObjects(root.children, true).find(function (h) { return !h.object.userData.noPick; });
        if (hit) {
            const p = urdfVector(hit.point);
            if (Math.abs(p[0]) < FIELD[0] - 0.08 && Math.abs(p[1]) < FIELD[1] - 0.08) {
                dropBall(p[0], p[1], Math.max(0.6, p[2] + 0.5));
            }
        }
    });
}

// ---------- The physics shapes ----------
function shapeGeometry(draw) {
    if (draw.type === 'box') {
        return new THREE.BoxGeometry(draw.size[0], draw.size[1], draw.size[2]);
    }
    if (draw.type === 'sphere') {
        return new THREE.SphereGeometry(draw.radius, 16, 12);
    }
    return new ConvexGeometry(draw.points.map(function (p) { return new THREE.Vector3(p[0], p[1], p[2]); }));
}

function createViewer() {
    const result = {
        material: new THREE.MeshBasicMaterial({ color: 0xffffff, wireframe: true, transparent: true, opacity: SHAPE_ALPHA, depthWrite: false }),
        entries: new Map()
    };
    result.show = function (record) {
        if (result.entries.has(record)) {
            return;
        }
        const group = new THREE.Group();
        for (const s of record.shapes) {
            const mesh = new THREE.Mesh(shapeGeometry(s.draw), result.material);
            mesh.position.copy(s.offset);
            mesh.quaternion.copy(s.rotation);
            group.add(mesh);
        }
        stage.scene.add(group);
        result.entries.set(record, group);
        syncNode(record.actor, group);
    };
    result.hide = function (record) {
        const group = result.entries.get(record);
        if (group) {
            stage.scene.remove(group);
            group.traverse(function (child) {
                if (child.geometry) {
                    child.geometry.dispose();
                }
            });
            result.entries.delete(record);
        }
    };
    result.dispose = function () {
        for (const record of Array.from(result.entries.keys())) {
            result.hide(record);
        }
        result.material.dispose();
    };
    return result;
}

function syncNode(actor, node) {
    const pose = actor.getGlobalPose();
    node.position.set(pose.p.x, pose.p.y, pose.p.z);
    node.quaternion.set(pose.q.x, pose.q.y, pose.q.z, pose.q.w);
}

// ---------- Panel ----------
function fixed(value, digits) {
    return Number.isFinite(value) ? value.toFixed(digits) : '--';
}

function soloVelocity() {
    return urdfVector(soloRobot.link('base_link').body.link.actor.getLinearVelocity());
}

function updateReadouts() {
    const base = soloRobot.pose('base_link'), a = solo.attitude(base.R);
    const v = soloVelocity();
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

function draw() {
    for (const robot of [soloRobot, armRobot]) {
        for (const entry of robot.bodies) {
            syncNode(entry.link.actor, entry.node);
        }
    }
    for (const c of cubes) {
        syncNode(c.body.actor, c.mesh);
    }
    for (const b of balls) {
        syncNode(b.body.actor, b.mesh);
    }
    for (const [record, group] of viewer.entries) {
        syncNode(record.actor, group);
    }
    if (follow === 'solo' || follow === 'tool') {
        const target = stage.controls.target;
        const tip = follow === 'tool' ? tipNow().p : null;
        const goal = tip ? new THREE.Vector3(tip[0], tip[2], -tip[1]) : soloRobot.bodies[0].node.position;
        const step = goal.clone().sub(target).multiplyScalar(follow === 'tool' ? 1 : 0.08);
        target.add(step);
        stage.camera.position.add(step);
        stage.controls.update();
    }
    updateReadouts();
    stage.render();
}

function frame(time) {
    if (!running) {
        return;
    }
    try {
        physicsWorld.advance(lastFrame === null ? 0 : time - lastFrame);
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
    physicsWorld.enabled = !paused;
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

// Advances the simulation by one physics tick while paused.
function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    physicsWorld.step();
    draw();
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    document.getElementById('shapes').checked = visible;
    for (const record of world.records) {
        if (visible) {
            viewer.show(record);
        } else {
            viewer.hide(record);
        }
    }
}

function disposeWorld() {
    grip = null;
    viewer.dispose();
    balls = [];
    stage.scene.remove(root);
    disposeObject(root);
    for (const g of world.geometries) {
        g.dispose();
    }
    // Joints, articulations and actors.
    physicsWorld.release();
}

function resetSimulation() {
    const mode = solo ? solo.mode : 'auto';
    disposeWorld();
    physicsTicks = 0;
    paused = false;
    keys.clear();
    createWorld();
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
    updateReadouts();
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
        stage.controls.target.set(CAMERA[3], CAMERA[4], -CAMERA[5]);
        const radius = tool ? 0.85 : (top ? 4.5 : CAMERA[2]) / Math.min(1, stage.camera.aspect * 0.62);
        stage.camera.position.setFromSphericalCoords(radius, top ? 0.015 : CAMERA[1],
            top ? 0 : CAMERA[0] + Math.PI / 2).add(stage.controls.target);
        stage.controls.update();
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
    // The arrow keys steer Solo12.
    canvas.addEventListener('keydown', function (event) { onKey(event, true); });
    canvas.addEventListener('keyup', function (event) { onKey(event, false); });
    setupPointer();
    syncFile();
    syncControls();
}

// What the tests use.
window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    ARM_JOINTS: ARM_JOINTS,
    CUBE: CUBE,
    THREE: THREE,
    get PhysX() { return PhysX; },
    get physicsWorld() { return physicsWorld; },
    get stage() { return stage; },
    get viewer() { return viewer; },
    get world() { return world; },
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
    poseOf: poseOf,
    toV: toV,
    urdfVector: urdfVector,
    soloVelocity: soloVelocity,
    cubeState: cubeState,
    tipNow: tipNow,
    dropBall: dropBall,
    setSoloMode: setSoloMode,
    setDemo: setDemo,
    setPaused: setPaused,
    stepOnce: stepOnce,
    setPhysicsShapes: setPhysicsShapes,
    resetSimulation: resetSimulation,
    updateReadouts: updateReadouts,
    draw: draw,
    startLoop: startLoop,
    stopLoop: stopLoop,
    advanceFrame: function (milliseconds) { physicsWorld.advance(milliseconds); },
    counts: function () {
        const memory = stage.renderer.info.memory;
        // PxActorTypeFlag::eRIGID_STATIC | eRIGID_DYNAMIC
        const types = new PhysX.PxActorTypeFlags(3);
        const actors = physicsWorld.scene.getNbActors(types);
        PhysX.destroy(types);
        return [objectCount(stage.scene), viewer.entries.size, memory.geometries, memory.textures, shapeCount(), actors,
            physicsWorld.scene.getNbArticulations(), physicsWorld.scene.getNbConstraints(), physicsWorld.owned.length];
    }
};

async function init() {
    stage = createStage(canvas, { alpha: CAMERA[0], beta: CAMERA[1], radius: CAMERA[2],
        target: new THREE.Vector3(CAMERA[3], CAMERA[4], -CAMERA[5]), minDistance: 0.6, maxDistance: 8 });
    stage.camera.near = 0.02;
    stage.camera.far = 60;
    stage.controls.maxPolarAngle = 1.5;
    // As in the Babylon.js sample, the camera steps back on a narrow view.
    const radius = CAMERA[2] / Math.min(1, stage.camera.aspect * 0.62);
    const offset = stage.camera.position.clone().sub(stage.controls.target).setLength(radius);
    stage.camera.position.copy(stage.controls.target).add(offset);
    stage.camera.updateProjectionMatrix();
    stage.controls.update();
    // The page has its own floor; the floor and the 1 m grid of the stage go.
    for (const child of stage.scene.children.slice()) {
        if ((child.isMesh && child.receiveShadow) || child.isLineSegments) {
            stage.scene.remove(child);
            disposeObject(child);
        }
    }
    // The sun of the Babylon.js sample, with Z mirrored, and shadows over the field.
    stage.sun.position.set(-2.2, 5, 2.8);
    const shadow = stage.sun.shadow;
    shadow.mapSize.set(2048, 2048);
    shadow.camera.left = -3;
    shadow.camera.right = 3;
    shadow.camera.top = 3;
    shadow.camera.bottom = -3;
    shadow.camera.updateProjectionMatrix();
    shadow.bias = -0.0003;
    const loaded = await loadPhysX();
    PhysX = loaded.PhysX;
    physics = loaded.physics;
    models = await loadModels();
    const gl = stage.renderer.getContext();
    document.getElementById('status').textContent = (gl instanceof WebGL2RenderingContext ? 'WebGL 2' : 'WebGL 1') +
        ' | PhysX ' + physxVersion() + ' | Physics: 960 Hz';
    createWorld();
    setupControls();
    document.getElementById('controls').disabled = false;
    startLoop();
}

init().catch(reportError);
