import * as pc from 'playcanvas';
import {
    FixedStepLoop, PLAYCANVAS_VERSION, alignFromY, configurePhysics, createApp, destroyEntity, loadAmmo,
    useTwoFrictionDirections
} from '../ammo-common.js?v=20261202b';

// The Robot Lab sample: a Solo12 quadruped and a UR5 arm, both read from
// URDF files with STL meshes, share a floor. Solo12 trots on its 12 joint
// motors; the UR5 stacks six cubes into a pyramid with a suction cup; when
// the pyramid stands, Solo12 runs through it and the arm builds it again.
//
// Every link is an Ammo.js (Bullet) body with the mass and inertia of its
// URDF file, and every joint is a hinge with a torque-limited motor. The
// robots are computed in the frames of URDF (right-handed, Z up); the scene
// is right-handed with Y up, and a point (x, y, z) of URDF is the point
// (x, z, -y) of the scene: the left-handed scene of the Babylon.js sample with
// Z mirrored. That is a turn of -90 degrees about X, so a rotation keeps its
// sense between the two.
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
// The balls have a group of their own, so that a click on the view does not
// pick them (they are not pickable in the Babylon.js sample).
const BALL_GROUP = 8;
const CUBE_COLORS = ['#e9a63f', '#e26f52', '#45b5a3', '#5c93cc', '#b57fd0', '#d8dde2'];
const CUBE_NAMES = ['amber', 'red', 'teal', 'blue', 'violet', 'white'];
const BALL_SECONDS = 14;
// The ArcRotateCamera of the Babylon.js sample: alpha, beta, radius and target.
const CAMERA = [-1.98, 1.0, 3.7, -0.1, 0.1, 0];
// The floor of the Babylon.js sample has the base #636b76; the lighting of
// PlayCanvas draws a colour darker, so the floor here is the #8c96a3 of the
// plain floors of this stack, and its lines are lighter by as much.
const FLOOR = { base: '#8c96a3', bold: '#b9c6d5', mid: '#a0acba', minor: '#949fac', ring: '#d6e0ea' };
// Iterations of the Bullet solver (see init()).
const SOLVER_ITERATIONS = 50;
// The collision margin of a convex hull (m), which Bullet adds outside it.
const HULL_MARGIN = 0.0002;
// The margins of boxes (m). Bullet keeps the outer size of a btBoxShape and
// rounds its edges by its margin. A small margin keeps the cubes sharp. The
// floor needs a large one (see boxShape()); its rounded edges lie under the
// rails. The rails and the pedestal take 10 mm.
const BOX_MARGIN = { cube: 0.001, floor: 0.04, wall: 0.01 };
// Bullet flags and states.
const CF_STATIC_OBJECT = 1;
const CF_CUSTOM_MATERIAL_CALLBACK = 8;
const DISABLE_DEACTIVATION = 4;
// Every body gets this friction and restitution in Bullet; the contact
// callback replaces their products by the values of Havok's combine modes
// (see onContactAdded()).
const PLACEHOLDER = 0.5;
// The sign of the motor speed of a hinge for a turn about the joint axis of
// URDF; its frames have Z along the axis (measured by sample.hingeSign()).
const HINGE_SIGN = -1;

const canvas = document.getElementById('c');
let app;
let device;
let dynamicsWorld;
let camera;
let orbit;
let loop;
let manualMode = false;
let resizeObserver;
let worldRoot;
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
let autoDemo = true;
let paused = false;
let follow = 'orbit';
let shapesVisible = false;
let physicsTicks = 0;
let randomState = 1;
// Poses read from Ammo are kept until the next step or teleport.
let poseEpoch = 0;
// Scratch objects of Ammo, made once.
let scratch = null;
// Objects of Ammo that the page made and has not destroyed yet.
let ammoLive = 0;
// Where m_combinedFriction and m_combinedRestitution are in a btManifoldPoint
// of this build (byte offsets), once the first contact has shown it.
let contactLayout = null;
let contactError = null;
const materials = new Map();
let shapeMaterial;
let lampMaterial;
let floorTextureMade;
const keys = new Set();

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    if (loop) {
        loop.stop();
    }
}

// ---------- URDF frames and scene frames ----------
function sv(p) {
    return [p[0], p[2], -p[1]];
}
function uv(s) {
    return [s[0], -s[2], s[1]];
}
function sq(R) {
    const q = M.Rquat(R);
    return [q[0], q[2], -q[1], q[3]];
}
function rq(q) {
    return M.quatR([q[0], -q[2], q[1], q[3]]);
}
// A scale or a size of URDF along the axes of the scene.
function ss(s) {
    return [s[0], s[2], s[1]];
}
function placeEntity(entity, t) {
    const p = sv(t.p), q = sq(t.R);
    entity.setLocalPosition(p[0], p[1], p[2]);
    entity.setLocalRotation(q[0], q[1], q[2], q[3]);
}

// ---------- Ammo helpers ----------
function own(object, list) {
    (list || world.ammo).push(object);
    ammoLive++;
    return object;
}

function disown(list) {
    for (let i = list.length - 1; i >= 0; i--) {
        Ammo.destroy(list[i]);
        ammoLive--;
    }
    list.length = 0;
}

function setBt(transform, t) {
    transform.setIdentity();
    const p = sv(t.p), q = sq(t.R);
    scratch.v.setValue(p[0], p[1], p[2]);
    transform.setOrigin(scratch.v);
    scratch.q.setValue(q[0], q[1], q[2], q[3]);
    transform.setRotation(scratch.q);
    return transform;
}

function readBt(transform) {
    const o = transform.getOrigin(), r = transform.getRotation();
    return { R: rq([r.x(), r.y(), r.z(), r.w()]), p: uv([o.x(), o.y(), o.z()]) };
}

// The pose of the frame of an entry (a link body, a cube or a ball) in URDF
// frames. The Bullet body sits at the centre of mass on the principal axes.
function poseOf(entry) {
    if (entry.epoch !== poseEpoch) {
        entry.pose = M.Tmul(readBt(entry.body.getWorldTransform()), entry.inverseOffset);
        entry.epoch = poseEpoch;
    }
    return entry.pose;
}

// The velocity of the centre of mass, in URDF frames.
function velocityOf(entry) {
    const v = entry.body.getLinearVelocity();
    return uv([v.x(), v.y(), v.z()]);
}

// Puts an entry at the pose t of its frame, at rest.
function setPose(entry, t) {
    setBt(scratch.t, M.Tmul(t, entry.offset));
    entry.body.setWorldTransform(scratch.t);
    entry.motion.setWorldTransform(scratch.t);
    // The inverse inertia in world axes follows the body only in a step.
    entry.body.updateInertiaTensor();
    scratch.v.setValue(0, 0, 0);
    entry.body.setLinearVelocity(scratch.v);
    entry.body.setAngularVelocity(scratch.v);
    entry.body.clearForces();
    poseEpoch++;
}

// A rigid body of Bullet for `shape` with mass `mass` (0: static) and the
// principal moments `inertia` (along the axes of its frame in the scene), at
// the URDF pose t of its frame. Every body has the placeholder friction and
// restitution, asks for the contact callback and never sleeps.
function createRigidBody(shape, mass, inertia, t, list) {
    const transform = setBt(new Ammo.btTransform(), t);
    const motion = own(new Ammo.btDefaultMotionState(transform), list);
    Ammo.destroy(transform);
    scratch.v.setValue(inertia[0], inertia[1], inertia[2]);
    const info = new Ammo.btRigidBodyConstructionInfo(mass, motion, shape, scratch.v);
    const body = own(new Ammo.btRigidBody(info), list);
    Ammo.destroy(info);
    body.setFriction(PLACEHOLDER);
    body.setRestitution(PLACEHOLDER);
    body.setCollisionFlags(body.getCollisionFlags() | CF_CUSTOM_MATERIAL_CALLBACK | (mass > 0 ? 0 : CF_STATIC_OBJECT));
    body.setActivationState(DISABLE_DEACTIVATION);
    body.setDamping(0, 0);
    return { body: body, motion: motion };
}

function hullShape(points, list) {
    const shape = own(new Ammo.btConvexHullShape(), list);
    for (const p of points) {
        scratch.v.setValue(p[0], p[1], p[2]);
        shape.addPoint(scratch.v, false);
    }
    // The margin first: the box that Bullet keeps of a hull includes it.
    shape.setMargin(HULL_MARGIN);
    shape.recalcLocalAabb();
    return shape;
}

// A box of the size `size` (scene axes) with the margin `margin`.
// The Babylon.js sample makes its boxes convex hulls, because Havok rounds
// the edges of a box shape. In Bullet, the feet of Solo12 walked badly on a
// floor that was a hull, or a box with a margin of 4 mm or less: walking
// along -X it made 0.3 to 0.5 m of 1.4 m, with 4 to 5 deg of roll, and
// walking along +X or Z 1.4 m with 1 deg. With a 10 or 40 mm margin it
// walks the same in every direction. The contact of the small foot hulls
// with a floor at the edge of their margins is what Bullet computes badly.
function boxShape(size, margin, list) {
    scratch.v.setValue(size[0] / 2, size[1] / 2, size[2] / 2);
    const shape = own(new Ammo.btBoxShape(scratch.v), list);
    shape.setMargin(margin);
    return shape;
}

// The friction and restitution of a shape or body, for the contact callback.
function setContactMaterial(object, friction, restitution) {
    world.contactMaterials.set(Ammo.getPointer(object), { friction: friction, restitution: restitution });
}

// ---------- Convex hulls ----------
// The convex hull of points, as Bullet computes it for a convex hull shape:
// { points, edges } with edges as pairs of indices into points. Bullet
// merges coplanar triangles into polygons; the edges are those of the
// polygons, so a box is drawn with its 12 edges. (A hull of the page's own
// lost its way on the single-float corners of the leg meshes.)
function convexHull(input) {
    const seen = new Set();
    const shape = new Ammo.btConvexHullShape();
    for (const p of input) {
        const key = p[0] + ',' + p[1] + ',' + p[2];
        if (!seen.has(key)) {
            seen.add(key);
            scratch.v.setValue(p[0], p[1], p[2]);
            shape.addPoint(scratch.v, false);
        }
    }
    shape.recalcLocalAabb();
    shape.initializePolyhedralFeatures();
    const polyhedron = shape.getConvexPolyhedron();
    const vertices = polyhedron.get_m_vertices(), polygons = polyhedron.get_m_faces();
    const points = [], edges = [], seenEdges = new Set();
    for (let i = 0; i < vertices.size(); i++) {
        const v = vertices.at(i);
        points.push([v.x(), v.y(), v.z()]);
    }
    for (let i = 0; i < polygons.size(); i++) {
        const indices = polygons.at(i).get_m_indices(), n = indices.size();
        for (let k = 0; k < n; k++) {
            const a = indices.at(k), b = indices.at((k + 1) % n), key = Math.min(a, b) + ',' + Math.max(a, b);
            if (!seenEdges.has(key)) {
                seenEdges.add(key);
                edges.push([a, b]);
            }
        }
    }
    Ammo.destroy(shape);
    return { points: points, edges: edges };
}

function boxCorners(size) {
    const points = [];
    for (let i = 0; i < 8; i++) {
        points.push([0, 1, 2].map(function (k) { return ((i >> k) & 1 ? 0.5 : -0.5) * size[k]; }));
    }
    return points;
}

// A cylinder of `sides` around the Y axis of the scene (the Z axis of URDF).
function cylinderPoints(radius, length, sides) {
    const points = [];
    for (let i = 0; i < sides; i++) {
        const a = 2 * Math.PI * i / sides;
        points.push([radius * Math.cos(a), -length / 2, radius * Math.sin(a)], [radius * Math.cos(a), length / 2, radius * Math.sin(a)]);
    }
    return points;
}

// A sphere as lines of latitude and longitude, for its wireframe.
function sphereMesh(radius, segments) {
    const points = [], edges = [];
    for (let r = 0; r <= segments; r++) {
        const lat = -Math.PI / 2 + Math.PI * r / segments;
        for (let s = 0; s <= segments * 2; s++) {
            const a = Math.PI * s / segments;
            points.push([radius * Math.cos(lat) * Math.cos(a), radius * Math.sin(lat), -radius * Math.cos(lat) * Math.sin(a)]);
        }
    }
    const row = segments * 2 + 1;
    for (let r = 0; r < segments; r++) {
        for (let s = 0; s < segments * 2; s++) {
            const a = r * row + s, b = a + row;
            edges.push([a, a + 1], [a, b]);
        }
    }
    return { points: points, edges: edges };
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
// are turned into the frame of the scene and given smooth normals here; each
// file gets a PlayCanvas mesh, kept for the life of the page, and the convex
// hull of its corners, the collider.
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
        const flat = new Float32Array(positions.length);
        for (let k = 0; k < positions.length; k += 9) {
            const a = [positions[k], positions[k + 1], positions[k + 2]];
            const n = M.cross(M.sub([positions[k + 3], positions[k + 4], positions[k + 5]], a), M.sub([positions[k + 6], positions[k + 7], positions[k + 8]], a));
            const l = M.len(n) || 1;
            for (let c = 0; c < 3; c++) {
                flat[k + 3 * c] = n[0] / l;
                flat[k + 3 * c + 1] = n[1] / l;
                flat[k + 3 * c + 2] = n[2] / l;
            }
        }
        const normals = StlMesh.smoothNormals(positions, flat);
        const indices = new Uint32Array(positions.length / 3).map(function (v, i) { return i; });
        const mesh = new pc.Mesh(device);
        mesh.setPositions(positions);
        mesh.setNormals(normals);
        mesh.setIndices(indices);
        mesh.update(pc.PRIMITIVE_TRIANGLES);
        // Kept for the life of the page: the entities of a world come and go.
        mesh.incRefCount();
        const corners = [];
        for (let i = 0; i < positions.length; i += 3) {
            corners.push([positions[i], positions[i + 1], positions[i + 2]]);
        }
        result.stl.set(file, { mesh: mesh, hull: convexHull(corners), triangles: stl.triangles });
        result.triangles += stl.triangles;
    }));
    return result;
}

// ---------- Scene ----------
function paint(hex, gloss) {
    const key = hex + '/' + gloss;
    if (!materials.has(key)) {
        const value = Number.parseInt(hex.replace('#', ''), 16);
        const result = new pc.StandardMaterial();
        result.diffuse = new pc.Color(((value >> 16) & 255) / 255, ((value >> 8) & 255) / 255, (value & 255) / 255);
        result.specular = new pc.Color(gloss, gloss, gloss);
        result.gloss = 0.25 + 0.5 * gloss;
        // A surface is drawn a little deeper, so the lines of a physics shape
        // of the same size are not hidden by it.
        result.depthBias = 1;
        result.slopeDepthBias = 1;
        result.update();
        materials.set(key, result);
    }
    return materials.get(key);
}

function hexColor(hex) {
    const value = Number.parseInt(hex.replace('#', ''), 16);
    return new pc.Color(((value >> 16) & 255) / 255, ((value >> 8) & 255) / 255, (value & 255) / 255);
}

// A render entity, a child of `parent`, at the URDF pose t in it.
function renderEntity(name, parent, t, options) {
    const entity = new pc.Entity(name);
    entity.addComponent('render', Object.assign({ castShadows: true, receiveShadows: true }, options));
    placeEntity(entity, t);
    parent.addChild(entity);
    return entity;
}

// The wireframe of the shapes of a body: parts { draw: { points, edges } in
// the frame of the part (scene axes), t: URDF pose of the part in the body },
// a child of the entity of the body.
function overlayOf(name, parts, parent) {
    const positions = [], indices = [];
    for (const part of parts) {
        const start = positions.length / 3;
        // The pose of the part in scene axes.
        const p0 = sv(part.t.p), Rs = M.quatR(sq(part.t.R));
        for (const p of part.draw.points) {
            const q = M.add(p0, M.Rvec(Rs, p));
            positions.push(q[0], q[1], q[2]);
        }
        for (const e of part.draw.edges) {
            indices.push(start + e[0], start + e[1]);
        }
    }
    const mesh = new pc.Mesh(device);
    mesh.setPositions(positions);
    mesh.setIndices(indices);
    mesh.update(pc.PRIMITIVE_LINES);
    const overlay = new pc.Entity(name + '-shape');
    overlay.addComponent('render', { meshInstances: [new pc.MeshInstance(mesh, shapeMaterial)], castShadows: false, receiveShadows: false });
    overlay.enabled = shapesVisible;
    parent.addChild(overlay);
    return overlay;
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
    g.strokeStyle = FLOOR.ring;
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
    const texture = new pc.Texture(device, {
        width: W, height: H, format: pc.PIXELFORMAT_SRGBA8, mipmaps: true, name: 'floor-texture'
    });
    texture.minFilter = pc.FILTER_LINEAR_MIPMAP_LINEAR;
    texture.magFilter = pc.FILTER_LINEAR;
    texture.anisotropy = 8;
    texture.addressU = pc.ADDRESS_CLAMP_TO_EDGE;
    texture.addressV = pc.ADDRESS_CLAMP_TO_EDGE;
    texture.setSource(drawing);
    return texture;
}

// A static box; size and position in URDF frames.
function staticBox(name, size, position, hex, group, friction, restitution) {
    const t = M.T(M.I3, position);
    const entity = new pc.Entity(name);
    placeEntity(entity, t);
    worldRoot.addChild(entity);
    if (hex) {
        const look = renderEntity(name + '-mesh', entity, M.T(), { type: 'box', material: paint(hex, 0.12) });
        look.setLocalScale(size[0], size[2], size[1]);
    }
    const shape = boxShape(ss(size), name === 'floor' ? BOX_MARGIN.floor : BOX_MARGIN.wall);
    const made = createRigidBody(shape, 0, [0, 0, 0], t);
    setContactMaterial(shape, friction, restitution);
    dynamicsWorld.addRigidBody(made.body, group || 1, 0xffff);
    const entry = { name: name, entity: entity, body: made.body, motion: made.motion, offset: M.T(), inverseOffset: M.T(), epoch: -1 };
    entry.overlay = overlayOf(name, [{ draw: convexHull(boxCorners(ss(size))), t: M.T() }], entity);
    world.statics.push(entry);
    return entry;
}

// ---------- Robots ----------
// The rotation of a hinge frame whose local Z axis in the scene is the joint
// axis (given in the frame of URDF). setBt() turns a rotation R of URDF into
// C R C^T of the scene, C = Rx(-90 deg), so the local axes are relabelled too:
// the local Z of the scene is the local -Y of URDF. The frame of URDF with Z
// along the axis is therefore turned by C on the right.
function axisFrame(axis) {
    const perp = M.cross(axis, Math.abs(axis[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0]), x = M.scl(perp, 1 / M.len(perp));
    const y = M.cross(axis, x);
    return M.Rmul([x[0], y[0], axis[0], x[1], y[1], axis[1], x[2], y[2], axis[2]], M.Raxis([1, 0, 0], -Math.PI / 2));
}

// Builds the bodies, shapes and joints of a URDF description in Ammo.
// opt: { id, base, fixed, mask, q0, effort(joint), color(link), friction,
//        damping, gain, vmax, positionMotor, minInertia }
function createRobot(desc, opt) {
    const robot = { id: opt.id, desc: desc, q: {}, bodies: [], joints: [], gain: opt.gain };
    for (const joint of desc.joints) {
        robot.q[joint.name] = (opt.q0 && opt.q0[joint.name]) || 0;
    }
    const frames = UrdfRobot.place(desc, robot.q, opt.base);
    desc.bodies.forEach(function (b, index) {
        const entity = new pc.Entity(opt.id + '/' + b.name);
        worldRoot.addChild(entity);
        const entry = { desc: b, entity: entity, visuals: [], epoch: -1 };
        for (const v of b.visuals) {
            let look;
            if (v.type === 'mesh') {
                if (!models.stl.has(v.file)) {
                    continue;
                }
                look = renderEntity(b.name, entity, v.T, { meshInstances: [new pc.MeshInstance(models.stl.get(v.file).mesh, paint(v.color || opt.color(v.link), 0.3))] });
                const s = ss(v.scale);
                look.setLocalScale(s[0], s[1], s[2]);
            } else {
                const material = v.emissive ? lampMaterial : paint(v.color || opt.color(v.link), 0.3);
                if (v.type === 'box') {
                    look = renderEntity(b.name, entity, v.T, { type: 'box', material: material });
                    const s = ss(v.size);
                    look.setLocalScale(s[0], s[1], s[2]);
                } else if (v.type === 'cylinder') {
                    // A cylinder of URDF runs along z, one of PlayCanvas along y: the turn between the frames maps one onto the other.
                    look = renderEntity(b.name, entity, v.T, { type: 'cylinder', material: material });
                    look.setLocalScale(2 * v.radius, v.length, 2 * v.radius);
                } else if (v.type === 'sphere') {
                    look = renderEntity(b.name, entity, v.T, { type: 'sphere', material: material });
                    look.setLocalScale(2 * v.radius, 2 * v.radius, 2 * v.radius);
                } else {
                    continue;
                }
            }
            entry.visuals.push(look);
        }
        const parts = [];
        for (const c of b.colliders) {
            const friction = c.friction !== undefined ? c.friction : opt.friction;
            let shape, draw;
            if (c.type === 'mesh') {
                if (!models.stl.has(c.file)) {
                    continue;
                }
                const key = c.file + '|' + c.scale.join(',') + '|' + friction;
                if (!world.hulls.has(key)) {
                    const scale = ss(c.scale), hull = models.stl.get(c.file).hull;
                    const points = hull.points.map(function (p) { return [p[0] * scale[0], p[1] * scale[1], p[2] * scale[2]]; });
                    world.hulls.set(key, { shape: hullShape(points), draw: { points: points, edges: hull.edges } });
                }
                shape = world.hulls.get(key).shape;
                draw = world.hulls.get(key).draw;
            } else if (c.type === 'box') {
                shape = boxShape(ss(c.size), BOX_MARGIN.cube);
                draw = convexHull(boxCorners(ss(c.size)));
            } else if (c.type === 'cylinder') {
                // The convex hull of a cylinder of 24 sides, as in the Babylon.js sample.
                draw = convexHull(cylinderPoints(c.radius, c.length, 24));
                shape = hullShape(draw.points);
            } else if (c.type === 'sphere') {
                shape = own(new Ammo.btSphereShape(c.radius));
                draw = sphereMesh(c.radius, 12);
            } else {
                continue;
            }
            setContactMaterial(shape, friction, 0.05);
            parts.push({ shape: shape, t: c.T, draw: draw });
        }
        const fixed = opt.fixed && b.parent < 0;
        let mass = 0, inertia = [0, 0, 0], offset = M.T();
        if (!fixed) {
            // The mass, centre of mass and inertia of the URDF links of the body.
            const S = b.inertia.map(function (row) { return row.slice(); });
            for (let i = 0; i < 3; i++) {
                S[i][i] = Math.max(S[i][i], 1e-7);
            }
            const principal = M.principal(S);
            if (b.parent >= 0 && opt.minInertia) {
                principal.d = principal.d.map(function (d) { return Math.max(d, opt.minInertia); });
            }
            // The Bullet body sits at the centre of mass on the principal axes,
            // as Bullet takes a diagonal inertia only. Its axes in the scene are
            // the principal axes 1, 3 and 2 (see sv()).
            offset = M.T(M.quatR(principal.q), b.com);
            mass = Math.max(1e-3, b.mass);
            inertia = [principal.d[0], principal.d[2], principal.d[1]];
        }
        entry.offset = offset;
        entry.inverseOffset = M.Tinv(offset);
        entry.inertia = inertia;
        const shape = own(new Ammo.btCompoundShape());
        for (const part of parts) {
            setBt(scratch.t, M.Tmul(entry.inverseOffset, part.t));
            shape.addChildShape(scratch.t, part.shape);
        }
        const made = createRigidBody(shape, mass, inertia, M.Tmul(frames[index], offset));
        entry.body = made.body;
        entry.motion = made.motion;
        setContactMaterial(made.body, opt.friction, 0.05);
        if (!fixed) {
            entry.body.setDamping(0, opt.damping);
        }
        // The links of one robot do not collide with each other.
        dynamicsWorld.addRigidBody(entry.body, opt.mask, 0xffff ^ opt.mask);
        entry.overlay = overlayOf(opt.id + '/' + b.name, parts, entity);
        world.bodies.push(entry);
        robot.bodies.push(entry);
    });

    for (const j of desc.joints) {
        const parent = robot.bodies[j.parent], child = robot.bodies[j.child];
        if (j.type !== 'revolute' && j.type !== 'continuous') {
            throw new Error('Only revolute joints are built: ' + j.name + ' is ' + j.type + '.');
        }
        const A = axisFrame(j.axis);
        // The frames of the hinge in the Bullet bodies, Z along the joint axis.
        const frameA = setBt(new Ammo.btTransform(), M.Tmul(parent.inverseOffset, M.Tmul(j.Tp, M.T(A))));
        const frameB = setBt(new Ammo.btTransform(), M.Tmul(child.inverseOffset, M.T(A)));
        // Bullet measures the hinge angle of frame B against frame A the other
        // way round: it is -q here (see HINGE_SIGN).
        const constraint = own(new Ammo.btHingeConstraint(parent.body, child.body, frameA, frameB));
        Ammo.destroy(frameA);
        Ammo.destroy(frameB);
        if (j.limited) {
            if (HINGE_SIGN > 0) {
                constraint.setLimit(j.lower, j.upper, 0.9, 0.3, 1);
            } else {
                constraint.setLimit(-j.upper, -j.lower, 0.9, 0.3, 1);
            }
        }
        dynamicsWorld.addConstraint(constraint, true);
        world.constraints.push(constraint);
        // Havok's position motor gave way under load on the light links of
        // Solo12, so Solo12 uses a velocity motor with a proportional loop: a
        // position servo with a torque limit. Target speed = rate of the
        // target + gain * angle error. The UR5 uses a position drive: the speed
        // that takes out the angle error in one step, with the effort of the
        // file (Bullet's setMotorTarget, with the error wrapped).
        const effort = opt.effort(j);
        const vmax = opt.positionMotor ? Infinity : Math.min(j.velocity || 10, opt.vmax || 10);
        const joint = {
            name: j.name, desc: j, body: child, parent: parent, effort: effort, rate: 0, constraint: constraint, on: true, speed: 0,
            set: function (q) {
                joint.rate = (q - robot.q[j.name]) / TIME_STEP;
                robot.q[j.name] = q;
            },
            drive: function (v) {
                joint.speed = M.clamp(v, -vmax, vmax);
                constraint.enableAngularMotor(true, HINGE_SIGN * joint.speed, joint.on ? effort * TIME_STEP : 0);
            },
            power: function (on) {
                joint.on = on;
                constraint.enableAngularMotor(true, HINGE_SIGN * joint.speed, on ? effort * TIME_STEP : 0);
            },
            // The measured joint value, from the poses of the two bodies.
            measure: function () {
                const rel = M.Tmul(M.Tinv(M.Tmul(poseOf(parent), j.Tp)), poseOf(child));
                return M.dot(M.rotvec(rel.R), j.axis);
            }
        };
        joint.drive(0);
        robot.joints.push(joint);
    }
    // Called before every physics step.
    robot.servo = function () {
        for (const joint of robot.joints) {
            const err = M.wrap(robot.q[joint.name] - joint.measure());
            joint.drive(opt.positionMotor ? err / TIME_STEP : joint.rate + robot.gain * err);
        }
    };
    robot.link = function (name) {
        const entry = desc.links.get(name);
        return { body: robot.bodies[entry.body], rel: entry.rel };
    };
    robot.pose = function (name) {
        const l = robot.link(name);
        return M.Tmul(poseOf(l.body), l.rel);
    };
    robot.velocity = function (name) {
        return velocityOf(robot.link(name).body);
    };
    // Puts every link at the pose of the joint targets on the given base, at rest.
    robot.teleport = function (base) {
        const frames = UrdfRobot.place(desc, robot.q, base);
        robot.bodies.forEach(function (entry, i) { setPose(entry, frames[i]); });
    };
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
        // As in the Babylon.js sample, each principal moment of a leg body is
        // raised to at least 5e-4 kg m^2, about the largest moment of an upper
        // leg, as the rotor of a geared motor adds inertia at a joint. The
        // masses stay those of the file.
        minInertia: 5e-4
    });
    armRobot = createRobot(models.ur5, {
        id: 'ur5', base: M.T(M.I3, ARM), fixed: true, mask: MASK.arm,
        q0: Object.fromEntries(ARM_JOINTS.map(function (n, i) { return [n, ARM_HOME[i]]; })),
        effort: function (j) { return j.effort; }, positionMotor: true, friction: 0.5, damping: 0.3, color: ur5Color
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
    armRobot.teleport(M.T(M.I3, ARM));
    solo.autopilot = autoDemo;
    task.autopilot = autoDemo;
}

// ---------- Cubes, balls and the suction cup ----------
// A body of one box or sphere shape whose frame is its centre of mass.
function simpleBody(name, shape, mass, inertia, t, group, friction, restitution, list) {
    const made = createRigidBody(shape, mass, inertia, t, list);
    world.contactMaterials.set(Ammo.getPointer(shape), { friction: friction, restitution: restitution });
    dynamicsWorld.addRigidBody(made.body, group, 0xffff);
    return { name: name, body: made.body, motion: made.motion, offset: M.T(), inverseOffset: M.T(), epoch: -1 };
}

function createCubes() {
    cubes = CUBE_COLORS.map(function (hex, i) {
        const t = M.T(M.Rz((i * 0.7) % 1 - 0.5), [SUPPLY[0] + (i % 3 - 1) * 0.13, SUPPLY[1] + (i < 3 ? 0.07 : -0.07), CUBE / 2 + 0.002]);
        const moment = 0.12 * CUBE * CUBE / 6;
        const entry = simpleBody(CUBE_NAMES[i], boxShape([CUBE, CUBE, CUBE], BOX_MARGIN.cube), 0.12, [moment, moment, moment], t, 1, 0.85, 0.02);
        entry.body.setDamping(0.05, 0.3);
        entry.entity = new pc.Entity('cube-' + CUBE_NAMES[i]);
        worldRoot.addChild(entry.entity);
        renderEntity('cube-' + CUBE_NAMES[i] + '-mesh', entry.entity, M.T(), { type: 'box', material: paint(hex, 0.2) }).setLocalScale(CUBE, CUBE, CUBE);
        entry.overlay = overlayOf('cube-' + CUBE_NAMES[i], [{ draw: convexHull(boxCorners([CUBE, CUBE, CUBE])), t: M.T() }], entry.entity);
        return entry;
    });
}

function cubeState(c) {
    const t = poseOf(c), R = t.R;
    const flat = Math.max(Math.abs(R[6]), Math.abs(R[7]), Math.abs(R[8])) > 0.992;
    // The yaw of an edge that lies level, whichever face is up.
    let up = [0, 1, 2].find(function (i) { return Math.abs(R[6 + i]) > 0.9; });
    if (up === undefined) {
        up = 2;
    }
    const h = (up + 1) % 3;
    return {
        p: t.p, flat: flat, still: M.len(velocityOf(c)) < 0.04, yaw: Math.atan2(R[3 + h], R[h]),
        r: Math.hypot(t.p[0] - ARM[0], t.p[1] - ARM[1])
    };
}

function tipNow() {
    const l = armRobot.link('tool0');
    return M.Tmul(poseOf(l.body), M.Tmul(l.rel, M.T(M.I3, [0, 0, TOOL])));
}

// The suction cup: a constraint that locks the cube to the wrist in the
// relative pose they have when the cup touches the top of the cube. It is a
// btGeneric6DofConstraint with all six axes locked: the btFixedConstraint of
// this Ammo.js build drives two bodies to another relative orientation when
// its frames are turned against the bodies (0.99 of a quaternion component
// off within 1 s in a test of two free boxes), while the locked 6-DOF
// constraint kept them within 1e-4.
function grab(index, top) {
    const wrist = armRobot.link('tool0').body, cube = cubes[index];
    const at = M.T(M.I3, top);
    const frameA = setBt(new Ammo.btTransform(), M.Tmul(M.Tinv(M.Tmul(poseOf(wrist), wrist.offset)), at));
    const frameB = setBt(new Ammo.btTransform(), M.Tmul(M.Tinv(M.Tmul(poseOf(cube), cube.offset)), at));
    const constraint = new Ammo.btGeneric6DofConstraint(wrist.body, cube.body, frameA, frameB, true);
    scratch.v.setValue(0, 0, 0);
    constraint.setLinearLowerLimit(scratch.v);
    constraint.setLinearUpperLimit(scratch.v);
    constraint.setAngularLowerLimit(scratch.v);
    constraint.setAngularUpperLimit(scratch.v);
    ammoLive++;
    Ammo.destroy(frameA);
    Ammo.destroy(frameB);
    dynamicsWorld.addConstraint(constraint, true);
    grip = { constraint: constraint, cube: index };
    lampMaterial.emissive = hexColor('#f97316');
    lampMaterial.update();
}

function release() {
    if (grip) {
        dynamicsWorld.removeConstraint(grip.constraint);
        Ammo.destroy(grip.constraint);
        ammoLive--;
        grip = null;
    }
    lampMaterial.emissive = hexColor('#14b8a6');
    lampMaterial.update();
}

// Random numbers that start the same in every new scene, so a run can be repeated.
function random() {
    randomState = (randomState * 1664525 + 1013904223) >>> 0;
    return randomState / 4294967296;
}

// A cube that is out of reach is dropped back onto the supply place.
function respawn(index) {
    const p = [SUPPLY[0] + (random() - 0.5) * 0.24, SUPPLY[1] + (random() - 0.5) * 0.18, 0.42];
    setPose(cubes[index], M.T(M.Rz(random() - 0.5), p));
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
    const ammo = [];
    const shape = own(new Ammo.btSphereShape(0.065), ammo);
    const moment = 0.4 * 0.16 * 0.065 * 0.065;
    const ball = simpleBody('ball', shape, 0.16, [moment, moment, moment], M.T(M.I3, [x, y, z]), BALL_GROUP, 0.5, 0.45, ammo);
    ball.ammo = ammo;
    ball.shape = shape;
    ball.body.setDamping(0, 0.25);
    // Bullet finds a contact up to about 2 mm before the ball touches, and
    // its solver then lets the ball close only that gap in the step: the
    // ball came to rest from 3.2 m/s without a bounce. Contacts of the ball
    // are solved only once they overlap, so the restitution acts.
    ball.body.setContactProcessingThreshold(0);
    ball.born = physicsTicks;
    ball.entity = new pc.Entity('ball');
    worldRoot.addChild(ball.entity);
    renderEntity('ball-mesh', ball.entity, M.T(), { type: 'sphere', material: paint(['#ef7b5d', '#f2b04a', '#4fc3b0'][balls.length % 3], 0.5) }).setLocalScale(0.13, 0.13, 0.13);
    ball.overlay = overlayOf('ball', [{ draw: sphereMesh(0.065, 12), t: M.T() }], ball.entity);
    placeEntity(ball.entity, poseOf(ball));
    balls.push(ball);
    return ball;
}

function disposeBall(ball) {
    dynamicsWorld.removeRigidBody(ball.body);
    world.contactMaterials.delete(Ammo.getPointer(ball.shape));
    disown(ball.ammo);
    destroyEntity(ball.entity);
}

// ---------- Contacts: the combine modes of Havok ----------
// Bullet multiplies the frictions and the restitutions of two bodies. Havok
// takes the smaller friction and the larger restitution. Every body asks for
// the contact-added callback, which writes those into each new or renewed
// contact point. The two numbers are fields of btManifoldPoint that this
// build does not bind; findContactLayout() finds them by the products of the
// placeholders before anything is written (as in the glTF Physics Robot Arm).
function findContactLayout(point) {
    const f32 = Ammo.HEAPF32;
    const base = point >> 2;
    const product = PLACEHOLDER * PLACEHOLDER;
    const at = function (offset) { return f32[base + offset / 4]; };
    const normal = Ammo.getPointer(Ammo.wrapPointer(point, Ammo.btManifoldPoint).get_m_normalWorldOnB()) - point;
    const distance = Ammo.wrapPointer(point, Ammo.btManifoldPoint).getDistance();
    if (normal !== 64 || at(80) !== Math.fround(distance) || Math.abs(at(84) - product) > 1e-7) {
        return null;
    }
    if (Math.abs(at(96) - product) < 1e-7 && at(88) === 0 && at(92) === 0) {
        return { friction: 84, restitution: 96 };
    }
    if (Math.abs(at(92) - product) < 1e-7 && at(88) === 0) {
        return { friction: 84, restitution: 92 };
    }
    return null;
}

function materialAt(wrapperPointer) {
    const wrapper = Ammo.wrapPointer(wrapperPointer, Ammo.btCollisionObjectWrapper);
    // The child shape of a compound comes with its own wrapper.
    return world.contactMaterials.get(Ammo.getPointer(wrapper.getCollisionShape())) ||
        world.contactMaterials.get(Ammo.getPointer(wrapper.getCollisionObject()));
}

function onContactAdded(point, wrapper0, part0, index0, wrapper1, part1, index1) {
    try {
        if (!world || contactError) {
            return 0;
        }
        if (!contactLayout) {
            contactLayout = findContactLayout(point);
            if (!contactLayout) {
                contactError = new Error('The contact points of this build of Ammo are not laid out as the sample expects.');
                return 0;
            }
        }
        const a = materialAt(wrapper0), b = materialAt(wrapper1);
        if (!a || !b) {
            return 0;
        }
        Ammo.HEAPF32[(point + contactLayout.friction) >> 2] = Math.min(a.friction, b.friction);
        Ammo.HEAPF32[(point + contactLayout.restitution) >> 2] = Math.max(a.restitution, b.restitution);
    } catch (error) {
        contactError = error;
    }
    return 0;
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

// One step of 1/960 s: the controllers, then the step of Bullet.
function tick() {
    control();
    app.systems.rigidbody.step(TIME_STEP);
    poseEpoch++;
    if (contactError) {
        const error = contactError;
        contactError = null;
        loop.stop();
        throw error;
    }
    afterPhysics();
}

function stepPhysics() {
    if (!paused) {
        tick();
    }
}

// The entities take the poses of the bodies as the last step left them.
function syncEntities() {
    for (const entry of world.bodies.concat(cubes, balls)) {
        placeEntity(entry.entity, poseOf(entry));
    }
}

function createWorld() {
    worldRoot = new pc.Entity('world');
    app.root.addChild(worldRoot);
    world = { ammo: [], bodies: [], statics: [], constraints: [], hulls: new Map(), contactMaterials: new Map() };
    randomState = 1;
    // A thick box gives the feet a firm floor at z = 0; the textured plane is what is drawn.
    staticBox('floor', [2 * FIELD[0] + 0.12, 2 * FIELD[1] + 0.12, 1], [0, 0, -0.5], null, 1, 0.9, 0.05);
    for (const s of [-1, 1]) {
        staticBox('rail', [2 * FIELD[0] + 0.08, 0.04, 0.09], [0, s * (FIELD[1] + 0.02), 0.045], '#4b5563', 1, 0.6, 0.2);
        staticBox('rail', [0.04, 2 * FIELD[1], 0.09], [s * (FIELD[0] + 0.02), 0, 0.045], '#4b5563', 1, 0.6, 0.2);
    }
    // The pedestal belongs to the arm's collision group, so the base of the arm does not touch it.
    staticBox('pedestal', [0.3, 0.3, ARM[2]], [ARM[0], ARM[1], ARM[2] / 2], '#48535f', MASK.arm, 0.6, 0.2);
    createRobots();
    createCubes();
    syncEntities();
}

function disposeWorld() {
    release();
    balls.forEach(disposeBall);
    balls = [];
    // The joints go first: a joint of Ammo must not outlive its bodies.
    for (const constraint of world.constraints) {
        dynamicsWorld.removeConstraint(constraint);
    }
    for (const entry of world.bodies.concat(world.statics, cubes)) {
        dynamicsWorld.removeRigidBody(entry.body);
    }
    // Then everything of Ammo in the reverse order of its making: bodies
    // before their motion states and shapes, compounds before their children.
    disown(world.ammo);
    destroyEntity(worldRoot);
    cubes = [];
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

// A click on the view (not a drag) drops a ball where it points, as a tap
// does in the Babylon.js sample: the first body under the pointer, the balls
// left out.
function pick(x, y) {
    const from = camera.getPosition();
    const to = camera.camera.screenToWorld(x, y, camera.camera.farClip);
    const a = new Ammo.btVector3(from.x, from.y, from.z), b = new Ammo.btVector3(to.x, to.y, to.z);
    const callback = new Ammo.ClosestRayResultCallback(a, b);
    callback.set_m_collisionFilterMask(0xffff ^ BALL_GROUP);
    dynamicsWorld.rayTest(a, b, callback);
    let hit = null;
    if (callback.hasHit()) {
        const p = callback.get_m_hitPointWorld();
        hit = uv([p.x(), p.y(), p.z()]);
    }
    Ammo.destroy(callback);
    Ammo.destroy(a);
    Ammo.destroy(b);
    if (hit && Math.abs(hit[0]) < FIELD[0] - 0.08 && Math.abs(hit[1]) < FIELD[1] - 0.08) {
        dropBall(hit[0], hit[1], Math.max(0.6, hit[2] + 0.5));
    }
}

// ---------- Panel ----------
function fixed(value, digits) {
    return Number.isFinite(value) ? value.toFixed(digits) : '--';
}

function updateReadouts() {
    syncEntities();
    const base = soloRobot.pose('base_link'), a = solo.attitude(base.R);
    const v = soloRobot.velocity('base_link');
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
    tick();
    updateReadouts();
}

function shapeEntries() {
    return world.bodies.concat(world.statics, cubes, balls);
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    document.getElementById('shapes').checked = visible;
    for (const entry of shapeEntries()) {
        entry.overlay.enabled = visible;
    }
}

function resetSimulation() {
    const mode = solo ? solo.mode : 'auto';
    disposeWorld();
    physicsTicks = 0;
    paused = false;
    keys.clear();
    loop.reset();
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
        orbit.preset(top, tool);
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
        orbit.reset();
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

// The lights and the camera stay when the world is rebuilt; so do the floor
// planes, which are not bodies.
function setupStage() {
    app.scene.ambientLight = new pc.Color(0.52, 0.52, 0.54);
    const sun = new pc.Entity('sun');
    sun.addComponent('light', {
        type: 'directional', color: pc.Color.WHITE, intensity: 0.8,
        castShadows: true, shadowBias: 0.2, shadowDistance: 7,
        normalOffsetBias: 0.04, shadowResolution: 2048
    });
    // The light of the Babylon.js sample shines along (0.45, -1, 0.55) in its
    // left-handed scene, (0.45, -1, -0.55) here; a directional light of
    // PlayCanvas shines along -Y of its entity.
    sun.setRotation(alignFromY(new pc.Vec3(-0.45, 1, 0.55)));
    app.root.addChild(sun);
    camera = new pc.Entity('camera');
    camera.addComponent('camera', {
        clearColor: new pc.Color(0.97, 0.98, 0.99, 1), fov: 0.8 / DEG, nearClip: 0.02, farClip: 60
    });
    app.root.addChild(camera);
    const roomMaterial = paint(FLOOR.base, 0.02);
    const room = new pc.Entity('room');
    room.addComponent('render', { type: 'plane', material: roomMaterial, castShadows: false, receiveShadows: true });
    room.setLocalScale(16, 1, 16);
    room.setPosition(0, -0.01, 0);
    app.root.addChild(room);
    floorTextureMade = floorTexture();
    const fieldMaterial = new pc.StandardMaterial();
    fieldMaterial.diffuseMap = floorTextureMade;
    fieldMaterial.diffuse = new pc.Color(1, 1, 1);
    fieldMaterial.specular = new pc.Color(0.04, 0.04, 0.04);
    fieldMaterial.depthBias = 1;
    fieldMaterial.slopeDepthBias = 1;
    fieldMaterial.update();
    const field = new pc.Entity('field');
    field.addComponent('render', { type: 'plane', material: fieldMaterial, castShadows: false, receiveShadows: true });
    field.setLocalScale(2 * FIELD[0], 1, 2 * FIELD[1]);
    app.root.addChild(field);
    shapeMaterial = new pc.StandardMaterial();
    // The lines of the collision shapes, without lighting.
    shapeMaterial.diffuse = new pc.Color(0, 0, 0);
    shapeMaterial.specular = new pc.Color(0, 0, 0);
    shapeMaterial.emissive = new pc.Color(0.92, 0.96, 1);
    shapeMaterial.useLighting = false;
    shapeMaterial.update();
    lampMaterial = new pc.StandardMaterial();
    lampMaterial.diffuse = hexColor('#14b8a6');
    lampMaterial.emissive = hexColor('#14b8a6');
    lampMaterial.update();
    orbit = setupOrbitCamera();
}

// The ArcRotateCamera of the Babylon.js sample, mirrored in Z: alpha turns
// the other way. Dragging turns alpha and beta as Babylon.js does; the right
// button pans; the wheel zooms.
function setupOrbitCamera() {
    let alpha, beta, radius, center;
    let drag = null;
    function update() {
        camera.setPosition(
            center[0] + radius * Math.cos(alpha) * Math.sin(beta),
            center[1] + radius * Math.cos(beta),
            center[2] + radius * Math.sin(alpha) * Math.sin(beta));
        camera.lookAt(center[0], center[1], center[2]);
    }
    function reset() {
        alpha = -CAMERA[0];
        beta = CAMERA[1];
        const bounds = canvas.parentElement.getBoundingClientRect();
        radius = CAMERA[2] / Math.min(1, (bounds.width / Math.max(1, bounds.height)) * 0.62);
        center = [CAMERA[3], CAMERA[4], -CAMERA[5]];
        update();
    }
    canvas.addEventListener('contextmenu', function (event) { event.preventDefault(); });
    canvas.addEventListener('pointerdown', function (event) {
        drag = { x: event.clientX, y: event.clientY, x0: event.clientX, y0: event.clientY, button: event.button, time: performance.now() };
        canvas.setPointerCapture(event.pointerId);
        canvas.focus();
    });
    canvas.addEventListener('pointermove', function (event) {
        if (!drag) {
            return;
        }
        const dx = event.clientX - drag.x, dy = event.clientY - drag.y;
        drag.x = event.clientX;
        drag.y = event.clientY;
        if (drag.button === 2 || event.ctrlKey) {
            const right = camera.right, up = camera.up, k = 1 / 900 * radius;
            center = [center[0] - (right.x * dx - up.x * dy) * k, center[1] - (right.y * dx - up.y * dy) * k, center[2] - (right.z * dx - up.z * dy) * k];
        } else {
            alpha += dx * 0.006;
            beta = M.clamp(beta - dy * 0.006, 0.01, 1.5);
        }
        update();
    });
    canvas.addEventListener('pointerup', function (event) {
        if (drag && drag.button === 0 && Math.hypot(event.clientX - drag.x0, event.clientY - drag.y0) < 6 && performance.now() - drag.time < 500) {
            const r = canvas.getBoundingClientRect();
            pick(event.clientX - r.left, event.clientY - r.top);
        }
        drag = null;
    });
    canvas.addEventListener('pointercancel', function () { drag = null; });
    canvas.addEventListener('wheel', function (event) {
        event.preventDefault();
        radius = M.clamp(radius * (1 + Math.sign(event.deltaY) * 0.02 * Math.min(5, Math.abs(event.deltaY) / 20)), 0.6, 8);
        update();
    }, { passive: false });
    reset();
    return {
        reset: reset,
        preset: function (top, tool) {
            reset();
            if (top) { alpha = Math.PI / 2; beta = 0.015; radius *= 4.5 / CAMERA[2]; }
            if (tool) radius = 0.85;
            update();
        },
        target: function (x, y, z) { center = [x, y, z]; update(); },
        follow: function (p) {
            center = [center[0] + (p.x - center[0]) * 0.08, center[1] + (p.y - center[1]) * 0.08, center[2] + (p.z - center[2]) * 0.08];
            update();
        }
    };
}

function resizeCanvas() {
    const bounds = canvas.parentElement.getBoundingClientRect();
    app.resizeCanvas(Math.round(bounds.width), Math.round(bounds.height));
}

// What PlayCanvas and Ammo hold: a reset must bring these numbers back.
function counts() {
    return [ammoLive, world.constraints.length + (grip ? 1 : 0), world.bodies.length + world.statics.length + cubes.length + balls.length,
        app.root.findComponents('render').length, app.root.find(function () { return true; }).length, materials.size,
        device.buffers ? (device.buffers.size !== undefined ? device.buffers.size : device.buffers.length) : -1,
        world.contactMaterials.size];
}

// The mass and the principal moments of a body as Bullet has them: an impulse
// through the centre of mass and torque impulses about the principal axes
// change the velocities by impulse / mass and torque / moment, read back at
// once and then undone. Nothing steps between. (This build binds no getter
// of the mass.)
function measuredMass(entry) {
    const body = entry.body;
    body.updateInertiaTensor();
    const v = body.getLinearVelocity(), w = body.getAngularVelocity();
    const v0 = [v.x(), v.y(), v.z()], w0 = [w.x(), w.y(), w.z()];
    const guess = Math.max(1e-3, entry.desc.mass);
    scratch.v.setValue(guess, 0, 0);
    body.applyCentralImpulse(scratch.v);
    const mass = guess / (body.getLinearVelocity().x() - v0[0]);
    scratch.v.setValue(v0[0], v0[1], v0[2]);
    body.setLinearVelocity(scratch.v);
    const t = body.getWorldTransform(), r = t.getRotation();
    const R = M.quatR([r.x(), r.y(), r.z(), r.w()]);
    const inertia = [0, 1, 2].map(function (k) {
        const axis = [R[k], R[3 + k], R[6 + k]];
        const torque = entry.inertia[k];
        scratch.v.setValue(axis[0] * torque, axis[1] * torque, axis[2] * torque);
        body.applyTorqueImpulse(scratch.v);
        const now = body.getAngularVelocity();
        const change = M.dot(axis, M.sub([now.x(), now.y(), now.z()], w0));
        scratch.v.setValue(w0[0], w0[1], w0[2]);
        body.setAngularVelocity(scratch.v);
        return torque / change;
    });
    return { mass: mass, inertia: inertia, expected: entry.inertia };
}

// The sign of the hinge: drives the shoulder pan joint of the UR5 at +0.5
// rad/s for 0.1 s without the servo and returns the measured change (> 0 when
// HINGE_SIGN is right). The world is reset afterwards.
function hingeSign() {
    const joint = armRobot.joints[0];
    const q0 = joint.measure();
    for (let i = 0; i < 96; i++) {
        for (const other of armRobot.joints) {
            other.drive(other === joint ? 0.5 : 0);
        }
        app.systems.rigidbody.step(TIME_STEP);
        poseEpoch++;
    }
    const change = joint.measure() - q0;
    resetSimulation();
    return change;
}

// The state and functions that tests/playcanvas-ammojs/robot_lab.js uses.
// Positions, poses and velocities are in the frames of URDF, as in the
// Babylon.js sample.
window.sample = {
    TIME_STEP, DEG, CUBE, ARM_HOME, ARM_JOINTS, FIELD, BALL_SECONDS, M,
    get app() { return app; },
    get dynamicsWorld() { return dynamicsWorld; },
    get models() { return models; },
    get world() { return world; },
    get armChain() { return armChain; },
    get solo() { return solo; },
    get soloRobot() { return soloRobot; },
    get armRobot() { return armRobot; },
    get task() { return task; },
    get cubes() { return cubes; },
    get balls() { return balls; },
    get grip() { return grip; },
    get physicsTicks() { return physicsTicks; },
    get paused() { return paused; },
    get autoDemo() { return autoDemo; },
    set autoDemo(value) { autoDemo = value; },
    get shapesVisible() { return shapesVisible; },
    set shapesVisible(value) { shapesVisible = value; },
    get contactLayout() { return contactLayout; },
    resetSimulation, setSoloMode, cubeState, tipNow, dropBall, setPaused, stepOnce, setPhysicsShapes, setDemo,
    updateReadouts, counts, poseOf, velocityOf, measuredMass, hingeSign, shapeEntries,
    // One tick of the controllers and the physics.
    step: tick,
    // One step of the physics alone, without the controllers.
    physicsStep() {
        app.systems.rigidbody.step(TIME_STEP);
        poseEpoch++;
    },
    // A frame of the page: the loop advances by the time of the frame unless paused.
    advanceFrame(milliseconds) {
        loop.advance(milliseconds / 1000);
        updateReadouts();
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
    dynamicsWorld = app.systems.rigidbody.dynamicsWorld;
    // Friction in both directions of a contact, and split impulse for every
    // overlap (see ammo-common.js).
    useTwoFrictionDirections(app);
    dynamicsWorld.getSolverInfo().set_m_numIterations(SOLVER_ITERATIONS);
    scratch = {
        v: new Ammo.btVector3(0, 0, 0), q: new Ammo.btQuaternion(0, 0, 0, 1), t: new Ammo.btTransform()
    };
    dynamicsWorld.setContactAddedCallback(Ammo.addFunction(onContactAdded, 'iiiiiiii'));
    models = await loadModels();
    setupStage();
    createWorld();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    app.on('update', function (dt) {
        try {
            if (!manualMode && loop.running) {
                loop.advance(dt);
            }
            if (follow === 'solo' || follow === 'tool') {
                if (follow === 'tool') {
                    const p = tipNow().p;
                    orbit.target(p[0], p[2], -p[1]);
                } else {
                    orbit.follow(soloRobot.link('base_link').body.entity.getPosition());
                }
            }
            updateReadouts();
        } catch (error) {
            reportError(error);
        }
    });
    resizeCanvas();
    resizeObserver = new ResizeObserver(resizeCanvas);
    resizeObserver.observe(canvas.parentElement);
    window.addEventListener('resize', resizeCanvas);
    setupControls();
    document.getElementById('status').textContent =
        (device.isWebGPU ? 'WebGPU' : 'WebGL 2') + ' | PlayCanvas ' + PLAYCANVAS_VERSION + ' | Ammo.js | Physics: 960 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
