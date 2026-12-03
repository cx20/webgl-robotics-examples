import * as pc from 'playcanvas';
import {
    FixedStepLoop, PLAYCANVAS_VERSION, alignFromY, configurePhysics, createApp, destroyEntity, destroyMaterial,
    loadAmmo, material, useTwoFrictionDirections
} from '../ammo-common.js?v=20261202b';

// The controller and Ammo step 960 times a second, as in the Impedance
// Control sample: a torque controller has to be faster than the spring that
// it makes.
const TIME_STEP = 1 / 960;
const DEG = Math.PI / 180;
const JOINT_SPECS = ArmModel.joints;
const TORQUE_LIMITS = JOINT_SPECS.map(function (spec) { return spec.torque; });
const P = InsertionPrograms;
// Iterations of the Bullet solver. The arm is a chain of six hinges and three
// fixed joints, and the solver goes through it one joint at a time: with
// fewer iterations the arm is softer than its joints. In position control,
// where the motors hold the joints, the arm 6 mm off pressed on the chamfer
// with 33 N at 50 iterations (the Impedance Control sample has 50), 59 N at
// 100, 84 N at 150 and 110 N at 200; the Babylon.js sample has about 100 N.
// 200 iterations took 80 % of the time of the simulation on the test
// machine, 150 about 30 %. The more iterations, the more a peg pressed on a
// wall of the hole rocks from one step to the next, with its force at its
// lower end in one step and at its upper end in the next: at 150 the tip moves
// at 0.3 and 2.7 mm/s in turn and leaves the wall by up to 0.09 mm now and
// then; 60 iterations calm it, 300 make it worse.
const SOLVER_ITERATIONS = 150;
// Position control, as in the other samples: velocity command = command
// rate + gain * angle error, executed by the velocity motor of the hinge.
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
// Bullet multiplies the frictions of two bodies where Havok takes the smaller
// one. The bodies of the arm have 1, so a contact has the friction of what
// the arm touches: the hole has 0.3, as in the Babylon.js sample.
const FRICTION = { arm: 1, block: P.hole.friction, stand: 0.5, floor: 0.8 };
// The round bodies, the peg among them, are prisms of 16 sides, as in the
// Babylon.js sample, and the hole is a ring of slabs (see blockHulls()), all
// convex hulls. Bullet
// keeps a margin of this size (m) around a hull: the points of a hull are
// moved in so that its faces with the margin are where the faces of the body
// are.
const HULL_MARGIN = 0.0005;
// Ammo works in units of 1/UNIT m: lengths are UNIT times as large there,
// forces too, and torques and moments of inertia UNIT^2 times. Some
// tolerances of Bullet are fixed lengths: its GJK takes two points of its
// simplex within 0.01 units of each other for one, it asks EPA for a
// penetration when GJK stops on such a simplex with the shapes within 0.001
// units of each other, and a box keeps a margin of 0.04 units. In metres, as
// one unit, those were 1 cm, 1 mm and 4 cm, and the hole has room of 0.5 mm.
// A contact with a face of the hole 8 mm wide came out up to 2.3 mm off, and
// when the bottom of the peg was level with the end of the chamfer, Ammo made
// contacts of distance 0 between bodies 3 mm apart, with normals 30 degrees
// from the vertical. The peg stood on them, 8.7 mm down with 47 N on the
// block, while a contact test of the same bodies found nothing nearer than
// 0.1 mm. With 50 units to the metre those lengths are 0.2 mm, 0.02 mm and
// 0.8 mm. (For the contact breaking threshold, which is 0.02 units, see
// useFixedContactBreakingThreshold().)
const UNIT = 50;
// Half the width of the slabs around the hole (m): a little less than half the
// outer face of a wedge of the Babylon.js sample (see blockHulls()).
const SLAB_HALF_WIDTH = 0.015;
// The lines of the collision shapes are drawn at this share of their colour.
const SHAPE_ALPHA = 0.3;
// The bar beside the block that shows what the block weighs: it is `scale` m
// high for every newton. Above `high` newtons it is red.
const GAUGE = { x: -1.54, z: -0.10, width: 0.07, scale: 0.0025, least: 0.004, high: 100 };
// An insert has reached its depth when the tip is within this of it (m), the
// target goes this far past it, and the spring has to push harder than the
// most of a step for this long before the arm gives up (s).
const INSERT = { reached: 0.0005, lead: 0.004, patience: 0.2, stuck: 1.5 };
// The camera of the Babylon.js sample: an ArcRotateCamera around `target`
// (alpha and beta in rad) with a vertical field of view of 0.8 rad, close to
// the peg and the hole.
const VIEW = { alpha: -1.7, beta: 1.25, radius: 1.2, target: [-1.2, 0.62, 0], fov: 0.8,
    radiusLimits: [0.8, 16], betaLimits: [0.01, Math.PI / 2.02] };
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
// The body of the arm before each body that a fixed joint holds.
const LOCKS = [['wrist-roll-link', 'tool-flange'], ['tool-flange', 'chuck'], ['chuck', 'peg']];

const canvas = document.getElementById('c');
let app;
let device;
let camera;
let orbit;
let loop;
let manualMode = false;
let resizeObserver;
const materials = {};
// What is drawn over the scene: the target of the tip and the axis of the
// hole over the block, and the tip and the signs over those.
let overlayLayers;
let worldRoot;
let arm;
let block;
let fixtures;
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
// Functions that the tests run after the controller, before each step.
const before = [];
// Scratch objects of Ammo, made once.
let scratch = null;
// The convex hulls of this sample, worked out once: points -> { points (moved
// in by the margin), faces (triangles of the points as given) }.
const hullCache = new Map();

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

// The arm model, the programs and every number of the panel keep the
// left-handed frame of the Babylon.js sample. PlayCanvas and Ammo are
// right-handed, so the scene is the Babylon.js scene mirrored in Z: a point,
// a force or a velocity (x, y, z) there is (x, y, -z) here. A turn about the
// axis (x, y, z) there is a turn about (-x, -y, z) here by the same angle, so
// the joint angles and the joint torques are those of the Babylon.js sample.
function scenePoint(x, y, z) {
    return new pc.Vec3(x, y, -z);
}

function toScene(point) {
    return new pc.Vec3(point[0], point[1], -point[2]);
}

function toLeft(vector) {
    return [vector.x, vector.y, -vector.z];
}

// A rotation of the arm model, nine numbers row by row, in the scene: the
// mirrored matrix M r M with M = diag(1, 1, -1), as a quaternion.
function sceneRotation(r) {
    const m11 = r[0], m12 = r[1], m13 = -r[2];
    const m21 = r[3], m22 = r[4], m23 = -r[5];
    const m31 = -r[6], m32 = -r[7], m33 = r[8];
    const trace = m11 + m22 + m33;
    let s;
    if (trace > 0) {
        s = 0.5 / Math.sqrt(trace + 1);
        return new pc.Quat((m32 - m23) * s, (m13 - m31) * s, (m21 - m12) * s, 0.25 / s).normalize();
    }
    if (m11 > m22 && m11 > m33) {
        s = 2 * Math.sqrt(1 + m11 - m22 - m33);
        return new pc.Quat(0.25 * s, (m12 + m21) / s, (m13 + m31) / s, (m32 - m23) / s).normalize();
    }
    if (m22 > m33) {
        s = 2 * Math.sqrt(1 + m22 - m11 - m33);
        return new pc.Quat((m12 + m21) / s, 0.25 * s, (m23 + m32) / s, (m13 - m31) / s).normalize();
    }
    s = 2 * Math.sqrt(1 + m33 - m11 - m22);
    return new pc.Quat((m13 + m31) / s, (m23 + m32) / s, 0.25 * s, (m21 - m12) / s).normalize();
}

// The axis of a joint in the frame of the body before it, in the scene: Y of
// the Babylon.js sample is -Y here, Z stays Z.
function localAxis(spec) {
    return spec.axis === 'y' ? new pc.Vec3(0, -1, 0) : new pc.Vec3(0, 0, 1);
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

function colorMaterial(hex) {
    if (!materials[hex]) {
        materials[hex] = material(device, hex);
    }
    return materials[hex];
}

// A material without lighting, for what is only drawn.
function unlit(hex) {
    const key = 'unlit' + hex;
    if (!materials[key]) {
        const result = new pc.StandardMaterial();
        result.diffuse = new pc.Color(0, 0, 0);
        result.specular = new pc.Color(0, 0, 0);
        const value = colorMaterial(hex).diffuse;
        result.emissive = new pc.Color(value.r, value.g, value.b);
        result.useLighting = false;
        result.update();
        materials[key] = result;
    }
    return materials[key];
}

// The place and rotation of a body as Bullet has it.
function bodyPose(body) {
    const transform = body.getWorldTransform();
    const origin = transform.getOrigin();
    const rotation = transform.getRotation();
    return {
        position: new pc.Vec3(origin.x() / UNIT, origin.y() / UNIT, origin.z() / UNIT),
        rotation: new pc.Quat(rotation.x(), rotation.y(), rotation.z(), rotation.w())
    };
}

// Puts a body of Ammo at `position` (m) and `rotation` in the scene. The
// entity of a body stays in metres, and PlayCanvas puts the body where the
// entity is when it adds the body to the world, so this follows that.
function placeBody(body, position, rotation) {
    const transform = new Ammo.btTransform();
    transform.setIdentity();
    const origin = new Ammo.btVector3(position.x * UNIT, position.y * UNIT, position.z * UNIT);
    const quaternion = new Ammo.btQuaternion(rotation.x, rotation.y, rotation.z, rotation.w);
    transform.setOrigin(origin);
    transform.setRotation(quaternion);
    body.setWorldTransform(transform);
    body.setInterpolationWorldTransform(transform);
    if (body.getMotionState()) {
        body.getMotionState().setWorldTransform(transform);
    }
    app.systems.rigidbody.dynamicsWorld.updateSingleAabb(body);
    for (const item of [quaternion, origin, transform]) {
        Ammo.destroy(item);
    }
}

function btVector(vector) {
    return new Ammo.btVector3(vector.x, vector.y, vector.z);
}

// A frame of a joint in the frame of a body: `point` and `rotation` in the
// scene.
function bodyFrame(pose, point, rotation) {
    const inverse = pose.rotation.clone().invert();
    const local = inverse.transformVector(point.clone().sub(pose.position));
    const turn = new pc.Quat().mul2(inverse, rotation);
    const frame = new Ammo.btTransform();
    frame.setIdentity();
    const origin = btVector(local.mulScalar(UNIT));
    const quaternion = new Ammo.btQuaternion(turn.x, turn.y, turn.z, turn.w);
    frame.setOrigin(origin);
    frame.setRotation(quaternion);
    Ammo.destroy(origin);
    Ammo.destroy(quaternion);
    return frame;
}

// The convex hull of points [[x, y, z], ...]: its planes, the triangles of
// its faces, and the corners of the hull whose faces are `margin` further in.
// Bullet adds its margin around the points of a hull, so those corners with
// the margin make a hull whose faces are where the faces of the points are.
function convexHull(points, margin) {
    const key = margin + ':' + points.map(function (point) {
        return point.map(function (value) { return value.toFixed(9); }).join(',');
    }).join(';');
    if (hullCache.has(key)) {
        return hullCache.get(key);
    }
    const sub = function (a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; };
    const dot = function (a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
    const cross = function (a, b) { return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]; };
    const planes = [];
    const n = points.length;
    for (let i = 0; i < n; i++) {
        for (let j = i + 1; j < n; j++) {
            for (let k = j + 1; k < n; k++) {
                let normal = cross(sub(points[j], points[i]), sub(points[k], points[i]));
                const length = Math.hypot(normal[0], normal[1], normal[2]);
                if (length < 1e-12) {
                    continue;
                }
                normal = normal.map(function (value) { return value / length; });
                let offset = dot(normal, points[i]);
                let above = 0;
                let below = 0;
                for (const point of points) {
                    const distance = dot(normal, point) - offset;
                    if (distance > 1e-9) {
                        above++;
                    } else if (distance < -1e-9) {
                        below++;
                    }
                }
                if (above && below) {
                    continue;
                }
                if (above) {
                    normal = normal.map(function (value) { return -value; });
                    offset = -offset;
                }
                if (!planes.some(function (plane) { return dot(plane.normal, normal) > 1 - 1e-9 && Math.abs(plane.offset - offset) < 1e-9; })) {
                    planes.push({ normal: normal, offset: offset });
                }
            }
        }
    }
    // The triangles of each face, about its middle.
    const faces = [];
    for (const plane of planes) {
        const on = [];
        points.forEach(function (point, index) {
            if (Math.abs(dot(plane.normal, point) - plane.offset) < 1e-9) {
                on.push(index);
            }
        });
        const middle = [0, 1, 2].map(function (k) {
            return on.reduce(function (sum, index) { return sum + points[index][k]; }, 0) / on.length;
        });
        const u = sub(points[on[0]], middle);
        const v = cross(plane.normal, u);
        on.sort(function (a, b) {
            const pa = sub(points[a], middle);
            const pb = sub(points[b], middle);
            return Math.atan2(dot(pa, v), dot(pa, u)) - Math.atan2(dot(pb, v), dot(pb, u));
        });
        for (let i = 1; i < on.length - 1; i++) {
            faces.push([on[0], on[i], on[i + 1]]);
        }
    }
    // The corners of the hull moved in: where three planes moved in meet,
    // inside all the others.
    const inner = [];
    const m = planes.length;
    for (let i = 0; i < m; i++) {
        for (let j = i + 1; j < m; j++) {
            for (let k = j + 1; k < m; k++) {
                const a = planes[i].normal;
                const b = planes[j].normal;
                const c = planes[k].normal;
                const bc = cross(b, c);
                const det = dot(a, bc);
                if (Math.abs(det) < 1e-9) {
                    continue;
                }
                const da = planes[i].offset - margin;
                const db = planes[j].offset - margin;
                const dc = planes[k].offset - margin;
                const ca = cross(c, a);
                const ab = cross(a, b);
                const corner = [0, 1, 2].map(function (q) { return (da * bc[q] + db * ca[q] + dc * ab[q]) / det; });
                if (planes.every(function (plane) { return dot(plane.normal, corner) <= plane.offset - margin + 1e-9; }) &&
                    !inner.some(function (other) { return Math.hypot(other[0] - corner[0], other[1] - corner[1], other[2] - corner[2]) < 1e-9; })) {
                    inner.push(corner);
                }
            }
        }
    }
    const result = { planes: planes, faces: faces, inner: inner, points: points };
    hullCache.set(key, result);
    return result;
}

// A convex hull shape of Ammo whose faces with the margin are the faces of
// the points (scene coordinates in the frame of the body): its corners are
// moved in by the margin, which Ammo adds back around them. The points are
// scaled to Ammo units (UNIT) and lie about the middle of the shape, which is
// `shape.middle` (m) in the frame of the body.
function hullShape(points) {
    const hull = convexHull(points, HULL_MARGIN);
    const middle = [0, 1, 2].map(function (k) {
        const values = hull.inner.map(function (corner) { return corner[k]; });
        return (Math.min.apply(null, values) + Math.max.apply(null, values)) / 2;
    });
    const shape = new Ammo.btConvexHullShape();
    const point = new Ammo.btVector3(0, 0, 0);
    for (const corner of hull.inner) {
        point.setValue((corner[0] - middle[0]) * UNIT, (corner[1] - middle[1]) * UNIT, (corner[2] - middle[2]) * UNIT);
        shape.addPoint(point, false);
    }
    shape.setMargin(HULL_MARGIN * UNIT);
    shape.recalcLocalAabb();
    Ammo.destroy(point);
    shape.middle = middle;
    return shape;
}

// The corners of a prism of 16 sides along Y in a box of `size`, as the
// tessellated cylinder of Babylon.js has them: its corners lie on the circle.
function prismPoints(size) {
    const points = [];
    for (let k = 0; k < 16; k++) {
        const angle = k / 16 * 2 * Math.PI;
        for (const y of [-size[1] / 2, size[1] / 2]) {
            points.push([size[0] / 2 * Math.cos(angle), y, size[0] / 2 * Math.sin(angle)]);
        }
    }
    return points;
}

// A mesh of the triangles of convex hulls, for the wireframe of a shape:
// hulls [{ points, faces, offset: [x, y, z] }].
function hullMesh(hulls) {
    const positions = [];
    const indices = [];
    for (const entry of hulls) {
        const start = positions.length / 3;
        const offset = entry.offset || [0, 0, 0];
        for (const point of entry.hull.points) {
            positions.push(point[0] + offset[0], point[1] + offset[1], point[2] + offset[2]);
        }
        for (const face of entry.hull.faces) {
            indices.push(start + face[0], start + face[1], start + face[2]);
        }
    }
    const mesh = new pc.Mesh(device);
    mesh.setPositions(positions);
    mesh.setIndices(indices);
    mesh.update(pc.PRIMITIVE_TRIANGLES);
    return mesh;
}

// The wireframe of a shape over a body: a box primitive of `scale`, or the
// triangles of hulls.
function shapeOverlay(name, scale, hulls) {
    const overlay = new pc.Entity(name + '-shape');
    if (hulls) {
        const mesh = hullMesh(hulls);
        overlay.addComponent('render', { meshInstances: [new pc.MeshInstance(mesh, materials.shape)], castShadows: false, receiveShadows: false });
        overlay.shapeMesh = mesh;
    } else {
        overlay.addComponent('render', { type: 'box', material: materials.shape, castShadows: false, receiveShadows: false });
        overlay.setLocalScale(scale);
    }
    overlay.render.renderStyle = pc.RENDERSTYLE_WIREFRAME;
    overlay.enabled = shapesVisible;
    return overlay;
}

// A body: an entity with a collision shape and a rigid body of Ammo, a mesh
// and the wireframe of its shape. A box is a box of Ammo, a round body a
// prism of 16 sides (a convex hull). The moments of inertia are those of the
// box or the cylinder, which the model of the controller has too. A body of
// mass 0 does not move.
function createBody(options) {
    const size = options.size;
    const entity = new pc.Entity(options.name);
    entity.setPosition(options.position);
    entity.setRotation(options.rotation || new pc.Quat());
    entity.addComponent('collision', { type: 'box', halfExtents: new pc.Vec3(size[0] / 2 * UNIT, size[1] / 2 * UNIT, size[2] / 2 * UNIT) });
    const mesh = new pc.Entity(options.name + '-mesh');
    mesh.addComponent('render', { type: options.round ? 'cylinder' : 'box', material: colorMaterial(options.color) });
    mesh.setLocalScale(size[0], size[1], options.round ? size[0] : size[2]);
    mesh.render.castShadows = options.castShadows !== false;
    mesh.render.receiveShadows = Boolean(options.receiveShadows);
    entity.addChild(mesh);
    const hull = options.round ? convexHull(prismPoints(size), HULL_MARGIN) : null;
    const overlay = shapeOverlay(options.name, new pc.Vec3(size[0], size[1], size[2]), hull ? [{ hull: hull }] : null);
    entity.addChild(overlay);
    worldRoot.addChild(entity);
    entity.addComponent('rigidbody', {
        type: options.mass > 0 ? 'dynamic' : 'static', mass: options.mass, friction: options.friction,
        restitution: 0, linearDamping: 0, angularDamping: 0
    });
    let shape = null;
    if (options.round) {
        // The group and the mask below put the body back into the world,
        // with the bounds of its new shape.
        shape = hullShape(prismPoints(size));
        entity.rigidbody.body.setCollisionShape(shape);
    }
    entity.rigidbody.group = options.group;
    entity.rigidbody.mask = options.mask;
    const body = entity.rigidbody.body;
    placeBody(body, options.position, options.rotation || new pc.Quat());
    if (options.mass > 0) {
        const x = size[0] * size[0];
        const y = size[1] * size[1];
        const z = size[2] * size[2];
        const moments = options.round
            ? [(3 * x / 4 + y) / 12, x / 8, (3 * x / 4 + y) / 12]
            : [(y + z) / 12, (x + z) / 12, (x + y) / 12];
        const inertia = new Ammo.btVector3(options.mass * moments[0] * UNIT * UNIT, options.mass * moments[1] * UNIT * UNIT,
            options.mass * moments[2] * UNIT * UNIT);
        body.setMassProps(options.mass, inertia);
        body.updateInertiaTensor();
        Ammo.destroy(inertia);
        body.setDamping(0, 0);
        body.setActivationState(pc.BODYSTATE_DISABLE_DEACTIVATION);
    }
    return { name: options.name, entity: entity, body: body, overlay: overlay, mass: options.mass, shapes: shape ? [shape] : [] };
}

function addConstraint(constraint, list) {
    app.systems.rigidbody.dynamicsWorld.addConstraint(constraint, true);
    list.push(constraint);
    return constraint;
}

// The arm at the joint angles `angles`: a body of Ammo for every body of the
// arm model, a hinge for every joint and a fixed joint for each body of the
// hand. The bodies have no damping of their own: what slows the arm is what
// the controller asks for. In impedance control the motors of the hinges are
// off, and the joints take the torques of the controller.
function createArm(angles) {
    const boxes = ArmModel.boxes(angles);
    const frames = ArmModel.forward(angles).frames;
    const constraints = [];
    const bodies = ArmModel.bodies.map(function (body, index) {
        const record = createBody({
            name: body.name, size: body.size, round: body.round, mass: body.mass, color: body.color,
            position: toScene(boxes[index].center), rotation: sceneRotation(boxes[index].rotation),
            friction: FRICTION.arm, group: 1 << body.group,
            mask: OBSTACLE_GROUP | ArmModel.touches[body.group].reduce(function (mask, group) { return mask | 1 << group; }, 0)
        });
        record.group = body.group;
        return record;
    });
    const byName = function (name) {
        return bodies.find(function (body) { return body.name === name; });
    };
    const chain = ['base', 'rotating-base', 'upper-arm', 'forearm', 'wrist-yaw-link', 'wrist-pitch-link',
        'wrist-roll-link'].map(byName);
    const joints = JOINT_SPECS.map(function (spec, index) {
        const parent = chain[index];
        const child = chain[index + 1];
        const pivot = toScene(frames[index].position);
        const parentPose = bodyPose(parent.body);
        const childPose = bodyPose(child.body);
        const axis = localAxis(spec);
        // The frame of the hinge has its Z along the joint axis. In the
        // child it is the frame of the parent at a joint angle of 0, so the
        // angle of the hinge is the joint angle (with the sign of Bullet).
        const turn = spec.axis === 'y' ? new pc.Quat().setFromAxisAngle(pc.Vec3.RIGHT, 90) : new pc.Quat();
        const frameA = bodyFrame(parentPose, pivot, new pc.Quat().mul2(parentPose.rotation, turn));
        const frameB = bodyFrame(childPose, pivot, new pc.Quat().mul2(childPose.rotation, turn));
        const hinge = new Ammo.btHingeConstraint(parent.body, child.body, frameA, frameB, false);
        Ammo.destroy(frameA);
        Ammo.destroy(frameB);
        // Bullet counts the angle of a hinge the other way round.
        hinge.setLimit(-spec.max * DEG, -spec.min * DEG, 0.9, 0.3, 1);
        hinge.enableAngularMotor(false, 0, 0);
        addConstraint(hinge, constraints);
        return { spec: spec, hinge: hinge, parent: parent, child: child, axis: axis, torque: 0 };
    });
    for (const pair of LOCKS) {
        const parent = byName(pair[0]);
        const child = byName(pair[1]);
        const childPose = bodyPose(child.body);
        const frameA = bodyFrame(bodyPose(parent.body), childPose.position, new pc.Quat());
        const frameB = bodyFrame(childPose, childPose.position, new pc.Quat());
        addConstraint(new Ammo.btFixedConstraint(parent.body, child.body, frameA, frameB), constraints);
        Ammo.destroy(frameA);
        Ammo.destroy(frameB);
    }
    return { bodies: bodies, joints: joints, constraints: constraints, peg: byName('peg') };
}

// The triangles of a part of the block as it is drawn: a profile [radius,
// height] turned about the axis of the hole, with the share CUT.arc of the
// turn, as the lathe of Babylon.js makes it, mirrored. The angle of a point
// goes from 0 by CUT.arc of a turn, then the whole is turned by CUT.turn
// about Y (a left-handed turn: the angle becomes the angle less CUT.turn).
function lathePositions(profile, positions) {
    const H = P.hole;
    const outward = 1 / Math.cos(Math.PI / H.wedges);
    const shape = profile.concat([profile[0]]);
    const tessellation = Math.round(H.wedges * CUT.arc);
    const step = 2 * Math.PI * CUT.arc / tessellation;
    const rings = [];
    for (let i = 0; i <= tessellation; i++) {
        const angle = i * step - CUT.turn;
        rings.push(shape.map(function (point) {
            return [point[0] * outward * Math.cos(angle), point[1], -point[0] * outward * Math.sin(angle)];
        }));
    }
    for (let i = 0; i < tessellation; i++) {
        for (let p = 0; p < shape.length - 1; p++) {
            const a = rings[i][p];
            const b = rings[i][p + 1];
            const c = rings[i + 1][p + 1];
            const d = rings[i + 1][p];
            positions.push(a, b, c, a, c, d);
        }
    }
}

// The two faces where the block is cut open: its section from the axis of
// the hole outward, at both ends of the lathe.
function sectionPositions(positions) {
    const H = P.hole;
    const height = H.depth + H.floor;
    const outward = 1 / Math.cos(Math.PI / H.wedges);
    const section = [[0, -H.depth], [H.outer, -H.depth], [H.outer, -height], [0, -height],
        [H.apothem, -H.depth], [H.apothem, -H.chamfer], [H.apothem + H.chamfer, 0], [H.outer, 0], [H.outer, -H.depth]];
    const triangles = [0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7, 4, 7, 8];
    for (const start of [0, 2 * Math.PI * CUT.arc]) {
        const angle = start - CUT.turn;
        const corners = section.map(function (point) {
            return [point[0] * outward * Math.cos(angle), point[1], -point[0] * outward * Math.sin(angle)];
        });
        for (const index of triangles) {
            positions.push(corners[index]);
        }
    }
}

// A mesh of triangles with flat faces, seen from both sides: each triangle
// is drawn twice, once each way round, with its own normal.
function flatMesh(corners) {
    const positions = [];
    const normals = [];
    for (let i = 0; i < corners.length; i += 3) {
        const a = corners[i];
        const b = corners[i + 1];
        const c = corners[i + 2];
        const u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        const v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let normal = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        const length = Math.hypot(normal[0], normal[1], normal[2]) || 1;
        normal = normal.map(function (value) { return value / length; });
        for (const point of [a, b, c]) {
            positions.push(point[0], point[1], point[2]);
            normals.push(normal[0], normal[1], normal[2]);
        }
        for (const point of [a, c, b]) {
            positions.push(point[0], point[1], point[2]);
            normals.push(-normal[0], -normal[1], -normal[2]);
        }
    }
    const mesh = new pc.Mesh(device);
    mesh.setPositions(positions);
    mesh.setNormals(normals);
    mesh.update(pc.PRIMITIVE_TRIANGLES);
    return mesh;
}

// The convex hulls of the block, in the frame of its top in the scene: a ring
// of slabs around the hole, each a convex hull, and a floor under them. The
// faces of the hole are P.hole.apothem from its axis.
//
// The Babylon.js sample has a wedge for each face of the hole, 8 mm wide at
// the hole. Here each is a slab with parallel sides, SLAB_HALF_WIDTH to
// either side of the middle of its face: its faces at the hole and on the
// chamfer reach on past the faces beside them, outside the hole and the
// chamfer, which are convex, so the slabs together have the faces of the
// hole. Bullet rounds the edges of a hull by its margin, and where two wedges
// meet the wall had a groove 0.1 mm deep; where two slabs meet it has none.
function blockHulls() {
    const H = P.hole;
    const height = H.depth + H.floor;
    const half = Math.PI / H.wedges;
    const profile = [[H.apothem, -H.depth], [H.apothem, -H.chamfer], [H.apothem + H.chamfer, 0], [H.outer, 0], [H.outer, -H.depth]];
    const hulls = [];
    const under = [];
    for (let k = 0; k < H.wedges; k++) {
        // A turn about Y of the Babylon.js sample by 2 * half * k, mirrored.
        const angle = 2 * half * k;
        const turn = function (x, y, z) {
            const rx = x * Math.cos(angle) + z * Math.sin(angle);
            const rz = -x * Math.sin(angle) + z * Math.cos(angle);
            return [rx, y, -rz];
        };
        const corners = [];
        for (const point of profile) {
            for (const side of [-1, 1]) {
                corners.push(turn(point[0], point[1], side * SLAB_HALF_WIDTH));
            }
        }
        hulls.push(corners);
        const edge = turn(H.outer, 0, H.outer * Math.tan(half));
        under.push([edge[0], -H.depth, edge[2]], [edge[0], -height, edge[2]]);
    }
    hulls.push(under);
    return hulls;
}

// The block with the hole. It is a body that slides up and down on a joint,
// and it weighs what presses on it: a spring carries it, a force of
// stiffness * how far it is pressed down, plus its weight, less a damping,
// which control() puts on the body in every step. What presses on the block
// is the force of that spring.
//
// Bullet has the centre of mass of a body at its origin, so the body is at
// the middle of the block, and its shapes are half its height higher. The
// block is drawn with a quarter of the ring cut away.
function createBlock(constraints) {
    const H = P.hole;
    const height = H.depth + H.floor;
    const top = scenePoint(H.center[0], H.top, H.center[1]);
    const standHeight = H.top - height - P.scale.gap;
    const stand = createBody({
        name: 'block-stand', size: [0.36, standHeight, 0.36], mass: 0, color: '#5f6b7a',
        position: new pc.Vec3(top.x, standHeight / 2, top.z), friction: FRICTION.stand, group: OBSTACLE_GROUP, mask: 0x3f
    });

    const entity = new pc.Entity('block');
    entity.setPosition(top.x, top.y - height / 2, top.z);
    entity.addComponent('collision', { type: 'box', halfExtents: new pc.Vec3(H.outer * UNIT, height / 2 * UNIT, H.outer * UNIT) });
    const corners = [];
    lathePositions([[H.apothem, -H.depth], [H.apothem, -H.chamfer], [H.apothem + H.chamfer, 0], [H.outer, 0], [H.outer, -H.depth]], corners);
    lathePositions([[0, -H.depth], [H.outer, -H.depth], [H.outer, -height], [0, -height]], corners);
    const ringMesh = flatMesh(corners);
    const mesh = new pc.Entity('block-mesh');
    mesh.addComponent('render', { meshInstances: [new pc.MeshInstance(ringMesh, colorMaterial('#2f8f5b'))] });
    mesh.setLocalPosition(0, height / 2, 0);
    entity.addChild(mesh);
    // Where the block is cut open it is drawn in a lighter colour.
    const cut = [];
    sectionPositions(cut);
    const sectionMesh = flatMesh(cut);
    const section = new pc.Entity('block-section');
    section.addComponent('render', { meshInstances: [new pc.MeshInstance(sectionMesh, colorMaterial('#a7dcc0'))], castShadows: false });
    mesh.addChild(section);
    const hulls = blockHulls();
    const overlay = shapeOverlay('block', null, hulls.map(function (points) {
        return { hull: convexHull(points, HULL_MARGIN), offset: [0, height / 2, 0] };
    }));
    entity.addChild(overlay);
    worldRoot.addChild(entity);
    entity.addComponent('rigidbody', { type: 'dynamic', mass: P.scale.mass, friction: FRICTION.block, restitution: 0,
        linearDamping: 0, angularDamping: 0 });
    const compound = new Ammo.btCompoundShape();
    const shapes = [compound];
    const place = new Ammo.btTransform();
    place.setIdentity();
    const origin = new Ammo.btVector3(0, 0, 0);
    for (const points of hulls) {
        const shape = hullShape(points);
        origin.setValue(shape.middle[0] * UNIT, (shape.middle[1] + height / 2) * UNIT, shape.middle[2] * UNIT);
        place.setOrigin(origin);
        compound.addChildShape(place, shape);
        shapes.push(shape);
    }
    Ammo.destroy(origin);
    Ammo.destroy(place);
    entity.rigidbody.body.setCollisionShape(compound);
    entity.rigidbody.group = OBSTACLE_GROUP;
    entity.rigidbody.mask = 0x3f;
    const body = entity.rigidbody.body;
    placeBody(body, entity.getPosition(), new pc.Quat());
    const square = H.outer * H.outer * UNIT * UNIT;
    const inertia = new Ammo.btVector3((3 * square + height * height * UNIT * UNIT) / 12 * P.scale.mass, square / 2 * P.scale.mass,
        (3 * square + height * height * UNIT * UNIT) / 12 * P.scale.mass);
    body.setMassProps(P.scale.mass, inertia);
    body.updateInertiaTensor();
    Ammo.destroy(inertia);
    body.setDamping(0, 0);
    body.setActivationState(pc.BODYSTATE_DISABLE_DEACTIVATION);
    const record = { name: 'block', entity: entity, body: body, overlay: overlay, mass: P.scale.mass, shapes: shapes, mesh: mesh,
        section: section, meshes: [ringMesh, sectionMesh] };
    const frameA = bodyFrame(bodyPose(stand.body), top, new pc.Quat());
    const frameB = bodyFrame(bodyPose(body), top, new pc.Quat());
    const slide = new Ammo.btGeneric6DofSpringConstraint(stand.body, body, frameA, frameB, true);
    Ammo.destroy(frameA);
    Ammo.destroy(frameB);
    const limit = new Ammo.btVector3(0, -P.scale.travel * UNIT, 0);
    slide.setLinearLowerLimit(limit);
    limit.setValue(0, P.scale.travel * UNIT, 0);
    slide.setLinearUpperLimit(limit);
    limit.setValue(0, 0, 0);
    slide.setAngularLowerLimit(limit);
    slide.setAngularUpperLimit(limit);
    Ammo.destroy(limit);
    addConstraint(slide, constraints);
    return { record: record, body: body, entity: entity, mesh: mesh, stand: stand, slide: slide, force: 0, raw: 0 };
}

// Bullet keeps a contact from step to step until its bodies have moved apart,
// or past each other, by a breaking threshold. By default that is 2 % of the
// size of the smaller of the two whole shapes: 2.65 mm for the peg, which has
// room of 0.5 mm in the hole. Contacts that the bottom of the peg had made on
// the chamfer, 1 to 2.6 mm away, stayed on the plane of the chamfer while the
// peg went on down past its end. The plane came nearer as the peg went down,
// and the contacts pushed: the peg went down straight with jolts of up to
// 2.3 N, where it touched nothing, or stuck 12 mm down with 47 N on the block.
// With this flag cleared the threshold is a fixed 0.02 units of Ammo: 0.4 mm
// with UNIT 50. With UNIT 100, 0.2 mm, the contacts of the peg sliding down
// the wall were dropped every few steps and made again: the wall pushed with
// 0 to 30 N from step to step where the arm pressed with 5.5 N, and the peg
// rubbed with 1.97 N instead of the 1.65 N of the friction; with 0.4 mm it
// rubs with 1.70 N. With UNIT 25 the peg went 0.1 mm into the wall. This build of Ammo does not bind the flags of the
// dispatcher, so they are written into its memory: btCollisionDispatcher is a
// row of words of 4 bytes, of which word 1 holds the flags and word 3 the
// number of its manifolds. The checks make sure of that layout before the
// write.
const CD_USE_RELATIVE_CONTACT_BREAKING_THRESHOLD = 2;
function useFixedContactBreakingThreshold() {
    const dispatcher = app.systems.rigidbody.dynamicsWorld.getDispatcher();
    const words = Ammo.getPointer(dispatcher) >> 2;
    if (Ammo.HEAP32[words + 1] !== CD_USE_RELATIVE_CONTACT_BREAKING_THRESHOLD ||
        Ammo.HEAP32[words + 3] !== dispatcher.getNumManifolds() || Ammo.HEAP32[words + 4] < Ammo.HEAP32[words + 3]) {
        throw new Error('The dispatcher of this build of Ammo is not laid out as the sample expects.');
    }
    Ammo.HEAP32[words + 1] = 0;
}

// The flags of the dispatcher, for the tests.
function dispatcherFlags() {
    return Ammo.HEAP32[(Ammo.getPointer(app.systems.rigidbody.dynamicsWorld.getDispatcher()) >> 2) + 1];
}

function freshStats() {
    return { marks: {}, peak: 0, most: 0, torqueShare: 0, saturated: 0, fastest: 0, fastestDown: 0, outcome: '', surface: null, found: null };
}

function createWorld() {
    worldRoot = new pc.Entity('world');
    app.root.addChild(worldRoot);
    // Only the floor takes shadows, as in the Babylon.js sample.
    const floor = createBody({
        name: 'floor', size: [10, 0.10, 10], mass: 0, color: '#8c96a3', position: new pc.Vec3(0, -0.05, 0),
        friction: FRICTION.floor, group: OBSTACLE_GROUP, mask: 0x3f, castShadows: false, receiveShadows: true
    });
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
    arm = createArm(homeAngles);
    block = createBlock(arm.constraints);
    fixtures = [floor, block.stand, block.record];
    display = createDisplay();
    task = new InsertionTask({ begin: beginStep, guard: guardStep, late: lateStep, finish: finishStep, trouble: stepTrouble,
        mark: markStep, ended: programEnded }, ['touch', 'search', 'settle', 'insert']);
}

function disposeWorld() {
    // The joints go first: a joint of Ammo must not outlive its bodies.
    const world = app.systems.rigidbody.dynamicsWorld;
    for (const constraint of arm.constraints) {
        world.removeConstraint(constraint);
        Ammo.destroy(constraint);
    }
    arm.constraints.length = 0;
    const records = shapeBodies();
    destroyEntity(worldRoot);
    // The hulls and the compound are not the shapes of PlayCanvas, which
    // destroys only those; the compound goes before the hulls in it.
    for (const record of records) {
        for (const shape of record.shapes) {
            Ammo.destroy(shape);
        }
        if (record.overlay.shapeMesh) {
            record.overlay.shapeMesh.destroy();
        }
    }
    for (const mesh of block.record.meshes) {
        mesh.destroy();
    }
    for (const sign of [display.depthSign, display.forceSign]) {
        sign.texture.destroy();
        sign.material.destroy();
    }
}

// The angle of a joint (deg) from the rotations of its two bodies, as the
// Babylon.js sample measures it.
function getJointAngle(joint) {
    const parent = bodyPose(joint.parent.body).rotation;
    const child = bodyPose(joint.child.body).rotation;
    const relative = parent.invert().mul(child);
    const projection = relative.x * joint.axis.x + relative.y * joint.axis.y + relative.z * joint.axis.z;
    const angle = 2 * Math.atan2(projection, relative.w);
    return Math.atan2(Math.sin(angle), Math.cos(angle)) / DEG;
}

function measuredAngles() {
    return arm.joints.map(getJointAngle);
}

// The axis of a joint in the scene.
function jointAxis(joint) {
    return bodyPose(joint.parent.body).rotation.transformVector(joint.axis);
}

// What the controller reads of the joints, as encoders give it: the angles,
// and the rates (rad/s) as the change of the angles from step to step, behind
// a low-pass filter, as in the Babylon.js sample.
function readJoints(dt) {
    const now = measuredAngles();
    const last = arm.angles || now;
    const share = Math.min(1, dt / RATE_FILTER);
    arm.rates = now.map(function (angle, i) {
        const turned = Math.atan2(Math.sin((angle - last[i]) * DEG), Math.cos((angle - last[i]) * DEG));
        const old = arm.rates ? arm.rates[i] : 0;
        return old + (turned / dt - old) * share;
    });
    arm.angles = now;
    return { angles: now, rates: arm.rates };
}

// The tip of the peg that Ammo has, in the scene.
function physicalTipScene() {
    const pose = bodyPose(arm.peg.body);
    return pose.position.add(pose.rotation.transformVector(new pc.Vec3(0, P.peg.length / 2, 0)));
}

// The tip of the peg that Ammo has, in the left-handed frame: [x, y, z].
function physicalTip() {
    return toLeft(physicalTipScene());
}

// The height of the top of the block (m).
function blockTop() {
    return bodyPose(block.body).position.y + (P.hole.depth + P.hole.floor) / 2;
}

// The peg in the hole, as Ammo has it: how deep its tip is below the top of
// the block (m), how far the tip is from the axis of the hole (m), and how
// far the peg leans from upright (deg).
function pegInHole() {
    const tip = physicalTip();
    const along = bodyPose(arm.peg.body).rotation.transformVector(pc.Vec3.UP);
    return {
        depth: blockTop() - tip[1],
        aside: Math.hypot(tip[0] - P.hole.center[0], tip[2] - P.hole.center[1]),
        lean: Math.acos(Math.min(1, Math.abs(along.y))) / DEG
    };
}

// A torque on a joint for the next step: it turns the body beyond the joint
// one way and the body before it the other way, as the Babylon.js sample
// does with angular impulses. Bullet adds the torque * step to the angular
// momentum of each body before it solves the joints.
function applyTorque(joint, torque) {
    const axis = jointAxis(joint);
    const units = torque * UNIT * UNIT;
    scratch.torque.setValue(axis.x * units, axis.y * units, axis.z * units);
    joint.child.body.applyTorque(scratch.torque);
    if (joint.parent.mass > 0) {
        scratch.torque.setValue(-axis.x * units, -axis.y * units, -axis.z * units);
        joint.parent.body.applyTorque(scratch.torque);
    }
    joint.torque = torque;
}

// The velocity motor of a hinge (rad/s of the joint angle), with at most the
// torque of the joint. Bullet counts the hinge angle the other way round, and
// takes the most that the motor may give in a step as an impulse.
function setMotor(joint, on, velocity) {
    joint.hinge.enableAngularMotor(on, -velocity, on ? joint.spec.torque * UNIT * UNIT * TIME_STEP : 0);
}

function setMode(value) {
    mode = value;
    for (const joint of arm.joints) {
        // In impedance control the motors of the hinges are switched off.
        setMotor(joint, value === 'position', 0);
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
        tip: physicalTip(),
        // As Ammo has the peg, and as the arm has it from its joints.
        depth: peg.depth,
        aside: peg.aside,
        lean: peg.lean,
        believedDepth: believedDepth(),
        // The force of the virtual spring down the hole, what the block weighs
        // now, and the most that it weighed since the mark before.
        push: sensed.push,
        force: block.force,
        peak: stats.peak,
        sunk: P.hole.top - blockTop(),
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
    const x = clamp(value, 0, 1);
    return x * x * x * (x * (6 * x - 15) + 10);
}

// A vertical force (N, up) on the block at its centre of mass, for the next
// step.
function pushBlock(newtons) {
    scratch.force.setValue(0, newtons * UNIT, 0);
    block.body.applyCentralForce(scratch.force);
}

// The spring of the block, and what the block weighs.
function updateScale(dt) {
    const pressed = P.hole.top - blockTop();
    // The speed of the block from where it was a step ago, as in the
    // Babylon.js sample.
    const speed = block.pressed === undefined ? 0 : -(pressed - block.pressed) / dt;
    block.pressed = pressed;
    pushBlock(P.scale.stiffness * pressed + P.scale.mass * ArmDynamics.G - P.scale.damping * speed);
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

// One step of the controller, before each step of Ammo.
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
    const old = target.position.slice();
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
    // The peg leans about the Z axis of the Babylon.js scene.
    target.rotation = lean.now ? ArmModel.multiply(ArmModel.turn('z', lean.now), upright) : upright;
    target.velocity = target.position.map(function (value, k) {
        return still ? 0 : (value - old[k]) / dt;
    });
    let wrench = [0, 0, 0, 0, 0, 0];
    let result = null;
    if (mode === 'impedance') {
        wrench = ImpedanceController.wrench(state, target, gains);
        result = ImpedanceController.torques(angles, wrench, TORQUE_LIMITS);
        arm.joints.forEach(function (joint, i) { applyTorque(joint, result.torques[i]); });
    } else {
        // Position control: the joint angles of the target pose are commanded.
        const wanted = ArmModel.down(target.position[0], target.position[1], target.position[2]);
        arm.joints.forEach(function (joint, i) {
            const rate = (wanted[i] - command[i]) / dt;
            command[i] = wanted[i];
            const velocity = clamp(rate * DEG + JOINT_GAIN * (command[i] - angles[i]) * DEG,
                -JOINT_MAX_SPEED, JOINT_MAX_SPEED);
            setMotor(joint, true, velocity);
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
            // The next stage needs a new world, which cannot be made in the
            // middle of a step.
            resetPending = true;
            setTimeout(nextStage, 0);
        }
    }
    physicsTicks++;
}

// One step of 1/960 s: the controller, then the step of Bullet.
function tick() {
    control(TIME_STEP);
    for (const action of before) {
        action();
    }
    app.systems.rigidbody.step(TIME_STEP);
    syncBodies();
}

function stepPhysics() {
    if (!paused) {
        tick();
    }
}

// The entities take the transforms of the bodies as the step left them:
// PlayCanvas would show them as Bullet interpolates them, a step behind.
const syncPosition = new pc.Vec3();
const syncRotation = new pc.Quat();
function syncBodies() {
    for (const record of arm.bodies.concat([block.record])) {
        if (record.mass <= 0) {
            continue;
        }
        const transform = record.body.getWorldTransform();
        const origin = transform.getOrigin();
        const rotation = transform.getRotation();
        syncPosition.set(origin.x() / UNIT, origin.y() / UNIT, origin.z() / UNIT);
        syncRotation.set(rotation.x(), rotation.y(), rotation.z(), rotation.w());
        record.entity.setPositionAndRotation(syncPosition, syncRotation);
    }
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
function createSign(name, layer) {
    const element = document.createElement('canvas');
    element.width = 256;
    element.height = 112;
    const texture = new pc.Texture(device, {
        width: 256, height: 112, format: pc.PIXELFORMAT_SRGBA8, mipmaps: false, name: name + '-texture'
    });
    texture.minFilter = pc.FILTER_LINEAR;
    texture.magFilter = pc.FILTER_LINEAR;
    texture.addressU = pc.ADDRESS_CLAMP_TO_EDGE;
    texture.addressV = pc.ADDRESS_CLAMP_TO_EDGE;
    const look = new pc.StandardMaterial();
    look.diffuse = new pc.Color(0, 0, 0);
    look.specular = new pc.Color(0, 0, 0);
    look.emissive = new pc.Color(1, 1, 1);
    look.emissiveMap = texture;
    look.useLighting = false;
    look.cull = pc.CULLFACE_NONE;
    look.update();
    // A plane of PlayCanvas lies in XZ and shows the top row of its texture
    // at -Z; it is turned to the camera in updateDisplay().
    const mesh = new pc.Entity(name);
    mesh.addComponent('render', { type: 'plane', material: look, layers: [layer.id], castShadows: false, receiveShadows: false });
    mesh.setLocalScale(0.26, 1, 0.114);
    worldRoot.addChild(mesh);
    return { mesh: mesh, texture: texture, material: look, canvas: element, context: element.getContext('2d'), written: '' };
}

// Writes a sign: a small line that says what the number is, and the number.
function writeSign(sign, caption, value, colour) {
    const written = caption + '|' + value + '|' + colour;
    if (sign.written === written) {
        return;
    }
    sign.written = written;
    const context = sign.context;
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
    sign.texture.setSource(sign.canvas);
}

// A shape that is only drawn, on a layer.
function drawn(name, type, hex, layer, scale) {
    const entity = new pc.Entity(name);
    entity.addComponent('render', { type: type, material: unlit(hex), layers: [layer.id], castShadows: false, receiveShadows: false });
    entity.setLocalScale(scale);
    return entity;
}

// What is drawn to show the task. None of it is a body of Ammo. The target
// of the tip and the axis of the hole are drawn over the block, and the tip
// and the signs over those, so that they are seen in the hole, as the
// rendering groups 1 and 2 of the Babylon.js sample draw them.
function createDisplay() {
    const result = {};
    const H = P.hole;
    const first = overlayLayers[0];
    const second = overlayLayers[1];
    result.target = drawn('target-marker', 'sphere', '#e11d48', first, new pc.Vec3(0.026, 0.026, 0.026));
    worldRoot.addChild(result.target);
    result.tip = drawn('tip-marker', 'sphere', '#111827', second, new pc.Vec3(0.018, 0.018, 0.018));
    worldRoot.addChild(result.tip);
    // The axis of the hole: a line, drawn as a thin box.
    const low = H.top - H.depth;
    const high = H.top + 0.12;
    result.axis = drawn('hole-axis', 'box', '#1d4ed8', first, new pc.Vec3(0.0015, high - low, 0.0015));
    result.axis.setPosition(scenePoint(H.center[0], (low + high) / 2, H.center[1]));
    worldRoot.addChild(result.axis);
    // How deep the tip is in the hole.
    result.depthSign = createSign('depth-sign', second);
    result.depthSign.mesh.setPosition(scenePoint(H.center[0] + 0.33, H.top + 0.10, H.center[1] - 0.10));
    // What the block weighs: a bar on a post beside the block.
    const at = scenePoint(GAUGE.x, H.top, GAUGE.z);
    const post = new pc.Entity('gauge-post');
    post.addComponent('render', { type: 'box', material: colorMaterial('#5f6b7a'), receiveShadows: false });
    post.setLocalScale(GAUGE.width * 0.4, H.top, GAUGE.width * 0.4);
    post.setPosition(at.x, H.top / 2, at.z);
    worldRoot.addChild(post);
    const foot = new pc.Entity('gauge-foot');
    foot.addComponent('render', { type: 'box', material: colorMaterial('#5f6b7a'), receiveShadows: false });
    foot.setLocalScale(GAUGE.width * 1.6, 0.012, GAUGE.width * 1.6);
    foot.setPosition(at.x, H.top - 0.006, at.z);
    worldRoot.addChild(foot);
    result.barLow = unlit('#f59e0b');
    result.barHigh = unlit('#dc2626');
    result.bar = new pc.Entity('gauge-bar');
    result.bar.addComponent('render', { type: 'box', material: result.barLow, receiveShadows: false });
    result.bar.setLocalScale(GAUGE.width, 1, GAUGE.width);
    result.bar.setPosition(at);
    worldRoot.addChild(result.bar);
    result.barBase = H.top;
    result.forceSign = createSign('force-sign', second);
    result.forceSign.mesh.setPosition(at);
    return result;
}

// Turns a sign to the camera: the plane shows its face along its +Y.
const facing = new pc.Quat().setFromAxisAngle(pc.Vec3.RIGHT, 90);
function faceCamera(sign) {
    sign.mesh.setRotation(new pc.Quat().mul2(camera.getRotation(), facing));
}

// The target, the tip, the depth and what the block weighs, as they are now.
function updateDisplay() {
    const peg = pegInHole();
    display.target.setPosition(toScene(target.position));
    display.tip.setPosition(physicalTipScene());
    const depth = Math.max(0, peg.depth);
    writeSign(display.depthSign, 'in the hole', (depth * 1000).toFixed(0) + ' mm', '#1d4ed8');
    faceCamera(display.depthSign);
    const weight = Math.max(0, block.force);
    const height = Math.max(GAUGE.least, weight * GAUGE.scale);
    const bar = display.bar;
    bar.setLocalScale(GAUGE.width, height, GAUGE.width);
    const place = bar.getPosition();
    bar.setPosition(place.x, display.barBase + height / 2, place.z);
    bar.render.material = weight > GAUGE.high ? display.barHigh : display.barLow;
    const sign = display.forceSign.mesh.getPosition();
    display.forceSign.mesh.setPosition(sign.x, display.barBase + height + 0.09, sign.z);
    writeSign(display.forceSign, 'on the block', weight.toFixed(weight < 99.95 ? 1 : 0) + ' N', weight > GAUGE.high ? '#dc2626' : '#f59e0b');
    faceCamera(display.forceSign);
}

function updateReadouts() {
    if (!arm) {
        return;
    }
    const tip = physicalTip();
    if (!Number.isFinite(tip[0] + tip[1] + tip[2])) {
        reportError(new Error('Non-finite physics state. Reload the page to restart.'));
        return;
    }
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
    const stageIndex = SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    text('hud-stage', autoDemo ? 'Stage ' + (stageIndex + 1) + ' of ' + SCENARIOS.length + ': ' + scenarioSettings().name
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

// The bodies whose collision shapes are drawn: the bodies of the arm, the
// floor, the stand and the block.
function shapeBodies() {
    return arm.bodies.concat(fixtures);
}

// Every collision shape has a wireframe, drawn at SHAPE_ALPHA.
function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const record of shapeBodies()) {
        record.overlay.enabled = visible;
    }
    document.getElementById('shapes').checked = visible;
}

// A new world. The Auto Demo keeps its count of programs from stage to stage,
// and whether the collision shapes are drawn.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
        manual = { offset: [0, 0], lean: 0 };
        shapesVisible = false;
    }
    disposeWorld();
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
    before.length = 0;
    loop.reset();
    createWorld();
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
        orbit.reset();
        resetSimulation();
    });
    syncControls();
}

function createMaterials() {
    const shape = material(device, '#ffffff', { wireframe: true });
    // The lines of the collision shapes at SHAPE_ALPHA of their colour.
    shape.emissive = new pc.Color(SHAPE_ALPHA, SHAPE_ALPHA, SHAPE_ALPHA);
    shape.update();
    materials.shape = shape;
}

// The lights, the camera, the grid and the layers stay when the world is
// rebuilt.
function setupStage() {
    app.scene.ambientLight = new pc.Color(0.42, 0.42, 0.42);
    const sun = new pc.Entity('sun');
    sun.addComponent('light', {
        type: 'directional', color: pc.Color.WHITE, intensity: 0.9,
        castShadows: true, shadowBias: 0.2, shadowDistance: 6,
        normalOffsetBias: 0.04, shadowResolution: 2048
    });
    // The light shines along (-0.3, -1, 0.5) of the Babylon.js sample; a
    // directional light of PlayCanvas shines along -Y of its entity.
    sun.setRotation(alignFromY(scenePoint(-0.3, -1, 0.5).mulScalar(-1)));
    app.root.addChild(sun);
    // Two layers over the scene, each over the one before, as the rendering
    // groups of the Babylon.js sample.
    overlayLayers = ['Over the block', 'Signs'].map(function (name) {
        const layer = new pc.Layer({ name: name, clearDepthBuffer: true });
        app.scene.layers.push(layer);
        return layer;
    });
    const layers = app.scene.layers;
    camera = new pc.Entity('camera');
    camera.addComponent('camera', {
        clearColor: new pc.Color(0.97, 0.98, 0.99, 1), fov: VIEW.fov / DEG, nearClip: 0.05, farClip: 100,
        layers: [layers.getLayerByName('World').id, layers.getLayerByName('Skybox').id].concat(
            overlayLayers.map(function (layer) { return layer.id; }))
    });
    app.root.addChild(camera);
    const grid = new pc.Entity('grid-1m');
    const lines = colorMaterial('#a3b1c2');
    for (let i = -5; i <= 5; i++) {
        const along = new pc.Entity('grid-x-' + i);
        along.addComponent('render', { type: 'box', material: lines, castShadows: false, receiveShadows: false });
        along.setLocalScale(0.006, 0.001, 10);
        along.setPosition(i, 0.002, 0);
        grid.addChild(along);
        const across = new pc.Entity('grid-z-' + i);
        across.addComponent('render', { type: 'box', material: lines, castShadows: false, receiveShadows: false });
        across.setLocalScale(10, 0.001, 0.006);
        across.setPosition(0, 0.002, i);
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
    const center = VIEW.target;
    function update() {
        camera.setPosition(scenePoint(
            center[0] + radius * Math.cos(alpha) * Math.sin(beta),
            center[1] + radius * Math.cos(beta),
            center[2] + radius * Math.sin(alpha) * Math.sin(beta)));
        camera.lookAt(scenePoint(center[0], center[1], center[2]));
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

function resizeCanvas() {
    const bounds = canvas.parentElement.getBoundingClientRect();
    app.resizeCanvas(Math.round(bounds.width), Math.round(bounds.height));
}

// How far a point (left-handed) is from the nearest collision shape of the
// sample (m), as the collision detection of Ammo has it: a sphere of
// PROBE_RADIUS about the point is tested against the world, and the distance
// is that of the nearest contact plus the radius. Only shapes that the sphere
// nearly reaches are found; Infinity when there is none.
const PROBE_RADIUS = 0.0015;
function surfaceDistance(point) {
    const shape = new Ammo.btSphereShape(PROBE_RADIUS * UNIT);
    const place = new Ammo.btTransform();
    place.setIdentity();
    const at = btVector(toScene(point).mulScalar(UNIT));
    place.setOrigin(at);
    const motion = new Ammo.btDefaultMotionState(place);
    const inertia = new Ammo.btVector3(0, 0, 0);
    const info = new Ammo.btRigidBodyConstructionInfo(0, motion, shape, inertia);
    const probe = new Ammo.btRigidBody(info);
    const callback = new Ammo.ConcreteContactResultCallback();
    let nearest = Infinity;
    callback.addSingleResult = function (pointer) {
        nearest = Math.min(nearest, Ammo.wrapPointer(pointer, Ammo.btManifoldPoint).getDistance());
        return 0;
    };
    app.systems.rigidbody.dynamicsWorld.contactTest(probe, callback);
    for (const item of [callback, probe, info, inertia, motion, at, place, shape]) {
        Ammo.destroy(item);
    }
    return nearest / UNIT + PROBE_RADIUS;
}

// What PlayCanvas and Ammo hold: a reset must bring these numbers back.
function counts() {
    const world = app.systems.rigidbody.dynamicsWorld;
    return {
        bodies: Object.keys(app.systems.rigidbody.store).length,
        collisions: Object.keys(app.systems.collision.store).length,
        collisionObjects: typeof world.getCollisionObjectArray === 'function' ? world.getCollisionObjectArray().size() : -1,
        constraints: typeof world.getNumConstraints === 'function' ? world.getNumConstraints() : -1,
        renderComponents: app.root.findComponents('render').length,
        entities: app.root.find(function () { return true; }).length,
        materials: Object.keys(materials).length,
        textures: device.textures ? (device.textures.size !== undefined ? device.textures.size : device.textures.length) : 0,
        overlays: shapeBodies().filter(function (record) { return record.overlay.enabled; }).length
    };
}

// The state and functions that tests/playcanvas-ammojs/peg_in_hole.js uses.
// Points, angles and forces are in the left-handed frame of the Babylon.js
// sample unless they belong to entities or bodies of the scene.
window.sample = {
    TIME_STEP, DEG, GAUGE, SCENARIOS, TORQUE_LIMITS, SOLVER_ITERATIONS, FRICTION, HULL_MARGIN, UNIT, SLAB_HALF_WIDTH, P, VIEW, CUT,
    get app() { return app; },
    get camera() { return camera; },
    get arm() { return arm; },
    get block() { return block; },
    get fixtures() { return fixtures; },
    get task() { return task; },
    get control1() { return control1; },
    get stats() { return stats; },
    get display() { return display; },
    get manual() { return manual; },
    get gains() { return gains; },
    get target() { return target; },
    get mode() { return mode; },
    get wrist() { return wrist; },
    get ratio() { return ratio; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get autoDemo() { return autoDemo; },
    get paused() { return paused; },
    get shapesVisible() { return shapesVisible; },
    get physicsTicks() { return physicsTicks; },
    get resetPending() { return resetPending; },
    set resetPending(value) { resetPending = value; },
    get runs() { return runs; },
    before,
    scenePoint, toScene, toLeft, bodyPose, scenarioSettings, measuredAngles, physicalTip, physicalTipScene, pegInHole,
    blockTop, pushBlock, runProgram, setStiffness, setDemo, setPaused, stepOnce, nextStage, setPhysicsShapes,
    resetSimulation, updateReadouts, surfaceDistance, convexHull, counts, shapeBodies, dispatcherFlags,
    // One tick of the controller and the physics.
    step: tick,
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
    // Friction in both directions of a contact (see ammo-common.js), but
    // without split impulse, which that sets as well. With split impulse an
    // overlap of a contact is undone by moving the bodies of the contact
    // alone, without a speed, while a fixed joint puts the peg back where the
    // chuck is with one: the tip of the leaning peg stayed 0.4 mm inside the
    // wall of the hole under 10 N, had the room of 1.4 mm instead of 0.5 mm, and
    // went 90 mm in with 13 N where the Babylon.js sample jams it 40 to 70 mm
    // in with 40 N.
    useTwoFrictionDirections(app);
    app.systems.rigidbody.dynamicsWorld.getSolverInfo().set_m_splitImpulse(false);
    // The world has the gravity of the arm model. Bullet keeps the speed of
    // a body that moves slowly in a joint, so the Babylon.js sample's weak
    // gravity, which every body took a million times over, is not needed
    // (see the Impedance Control sample of this stack).
    app.systems.rigidbody.gravity.set(0, -ArmDynamics.G * UNIT, 0);
    scratch = { force: new Ammo.btVector3(0, 0, 0), torque: new Ammo.btVector3(0, 0, 0) };
    createMaterials();
    setupStage();
    createWorld();
    useFixedContactBreakingThreshold();
    loop = new FixedStepLoop(TIME_STEP, stepPhysics);
    app.on('update', function (dt) {
        if (!manualMode && loop.running) {
            loop.advance(dt);
        }
        // PlayCanvas puts the entities of the bodies where Bullet has them,
        // in its units, in every frame.
        syncBodies();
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
    });
    setupControls();
    document.getElementById('status').textContent =
        (device.isWebGPU ? 'WebGPU' : 'WebGL 2') + ' | PlayCanvas ' + PLAYCANVAS_VERSION + ' | Ammo.js | Physics: 960 Hz';
    document.getElementById('controls').disabled = false;
}

init().catch(reportError);
