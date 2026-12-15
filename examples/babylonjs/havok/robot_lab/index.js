// The Robot Lab sample: a Solo12 quadruped and a UR5 arm, both read from
// URDF files with STL meshes, share a floor. Solo12 trots on its 12 joint
// motors; the UR5 stacks six cubes into a pyramid with a suction cup; when
// the pyramid stands, Solo12 runs through it and the arm builds it again.
//
// Every link is a Havok body with the mass and inertia of its URDF file, and
// every joint is a 6-DOF constraint with one free axis and a torque-limited
// motor. The robots are computed in the frames of URDF (right-handed, Z up);
// the scene is left-handed with Y up, and a point (x, y, z) of URDF is the
// point (x, z, y) of the scene.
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
const CAMERA = [-1.98, 1.0, 3.7, -0.1, 0.1, 0];
const SHAPE_ALPHA = 0.3;
let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let camera;
let shadow;
let physicsViewer;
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
const keys = new Set();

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
                document.getElementById('status').textContent = 'WebGPU | Havok | Physics: 960 Hz';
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
        ' | Havok | Physics: 960 Hz' + (fallback ? ' | ' + fallback + '; using WebGL.' : '');
    return glEngine;
}

// ---------- URDF frames and scene frames ----------
// Swapping y and z is a reflection, so a rotation keeps its axis (mapped)
// and turns the other way.
function toV(p) {
    return new BABYLON.Vector3(p[0], p[2], p[1]);
}
function toQ(R) {
    const q = M.Rquat(R);
    return new BABYLON.Quaternion(-q[0], -q[2], -q[1], q[3]);
}
function poseOf(node) {
    const q = node.rotationQuaternion, p = node.position;
    return { R: M.quatR([-q.x, -q.z, -q.y, q.w]), p: [p.x, p.z, p.y] };
}
function setPose(node, t) {
    node.position.copyFrom(toV(t.p));
    node.rotationQuaternion.copyFrom(toQ(t.R));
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
            positions[i + 2] = stl.positions[i + 1];
        }
        const indices = new Uint32Array(positions.length / 3).map(function (v, i) { return i; });
        const flat = new Float32Array(positions.length);
        BABYLON.VertexData.ComputeNormals(positions, indices, flat);
        result.stl.set(file, { positions: positions, indices: indices, normals: StlMesh.smoothNormals(positions, flat), triangles: stl.triangles });
        result.triangles += stl.triangles;
    }));
    return result;
}

// ---------- Scene ----------
function paint(hex, gloss, currentScene) {
    const key = hex + '/' + gloss;
    let result = currentScene.getMaterialByName(key);
    if (!result) {
        result = new BABYLON.StandardMaterial(key, currentScene);
        result.diffuseColor = BABYLON.Color3.FromHexString(hex);
        result.specularColor = new BABYLON.Color3(gloss, gloss, gloss);
        result.specularPower = 12 + 180 * gloss;
    }
    return result;
}

function caster(mesh) {
    mesh.receiveShadows = true;
    shadow.addShadowCaster(mesh);
    return mesh;
}

// The floor carries the layout: the reach of the arm, the build and supply
// places and the patrol route of Solo12, on a 50 mm grid.
function floorTexture(currentScene) {
    const S = 500, W = Math.round(2 * FIELD[0] * S), H = Math.round(2 * FIELD[1] * S);
    const texture = new BABYLON.DynamicTexture('floor-texture', { width: W, height: H }, currentScene, true);
    const g = texture.getContext();
    const px = function (x, y) { return [(x + FIELD[0]) * S, (FIELD[1] - y) * S]; };
    g.fillStyle = '#636b76';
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
    texture.update();
    return texture;
}

// Havok rounds the edges of a box or cylinder shape, and the physics viewer
// draws only the core of the shape, smaller by the radius of the edges on
// every side: 15 mm for a box and 5% of its smallest dimension for a
// cylinder. A convex hull has a radius of 1.5% of its smallest dimension, so
// the boxes and cylinders of this sample are convex hulls of their meshes.
function boxAggregate(mesh, options, currentScene) {
    const aggregate = new BABYLON.PhysicsAggregate(mesh, BABYLON.PhysicsShapeType.CONVEX_HULL,
        Object.assign({}, options, { mesh: mesh }), currentScene);
    if (options.mass > 0) {
        const size = mesh.getBoundingInfo().boundingBox.extendSize.scale(2);
        const x = size.x * size.x, y = size.y * size.y, z = size.z * size.z;
        // Havok takes the moments of inertia for a mass of 1: those of the box.
        aggregate.body.setMassProperties({
            mass: options.mass, centerOfMass: BABYLON.Vector3.Zero(),
            inertia: new BABYLON.Vector3((y + z) / 12, (x + z) / 12, (x + y) / 12),
            inertiaOrientation: BABYLON.Quaternion.Identity()
        });
    }
    return aggregate;
}

// A convex hull shape of a mesh that is made only for it.
function hullOf(source, currentScene) {
    const shape = new BABYLON.PhysicsShapeConvexHull(source, currentScene);
    source.dispose();
    return shape;
}

// A static box; size and position in URDF frames.
function staticBox(name, size, position, hex, mask, currentScene) {
    const mesh = caster(BABYLON.MeshBuilder.CreateBox(name, { width: size[0], height: size[2], depth: size[1] }, currentScene));
    mesh.position = toV(position);
    mesh.material = paint(hex, 0.12, currentScene);
    const aggregate = boxAggregate(mesh, { mass: 0, friction: 0.6, restitution: 0.2 }, currentScene);
    if (mask) {
        aggregate.shape.filterMembershipMask = mask;
    }
    world.aggregates.push(aggregate);
    return mesh;
}

// ---------- Robots ----------
// Builds the bodies, shapes and joints of a URDF description in Havok.
// opt: { id, base, fixed, mask, q0, effort(joint), color(link), friction,
//        damping, gain, vmax, positionMotor, minInertia }
function createRobot(desc, opt, currentScene) {
    const robot = { id: opt.id, desc: desc, q: {}, bodies: [], joints: [], warp: 0, gain: opt.gain };
    for (const joint of desc.joints) {
        robot.q[joint.name] = (opt.q0 && opt.q0[joint.name]) || 0;
    }
    const frames = UrdfRobot.place(desc, robot.q, opt.base);
    const templates = new Map(), hulls = new Map();
    const template = function (file) {
        if (!templates.has(file)) {
            const data = models.stl.get(file);
            const mesh = new BABYLON.Mesh(file.split('/').pop(), currentScene);
            const vertexData = new BABYLON.VertexData();
            vertexData.positions = data.positions;
            vertexData.indices = data.indices;
            vertexData.normals = data.normals;
            vertexData.applyToMesh(mesh);
            mesh.setEnabled(false);
            templates.set(file, mesh);
        }
        return templates.get(file);
    };
    desc.bodies.forEach(function (b, index) {
        const node = new BABYLON.TransformNode(opt.id + '/' + b.name, currentScene);
        node.rotationQuaternion = new BABYLON.Quaternion();
        setPose(node, frames[index]);
        const entry = { desc: b, node: node, visuals: [] };
        for (const v of b.visuals) {
            let mesh;
            if (v.type === 'mesh') {
                if (!models.stl.has(v.file)) {
                    continue;
                }
                mesh = template(v.file).clone(b.name, node);
                mesh.setEnabled(true);
                mesh.scaling = toV(v.scale);
            } else if (v.type === 'box') {
                mesh = BABYLON.MeshBuilder.CreateBox(b.name, { width: v.size[0], height: v.size[2], depth: v.size[1] }, currentScene);
            } else if (v.type === 'cylinder') {
                // A cylinder of URDF runs along z, one of Babylon.js along y: the swap of y and z maps one onto the other.
                mesh = BABYLON.MeshBuilder.CreateCylinder(b.name, { diameter: 2 * v.radius, height: v.length, tessellation: 32 }, currentScene);
            } else if (v.type === 'sphere') {
                mesh = BABYLON.MeshBuilder.CreateSphere(b.name, { diameter: 2 * v.radius, segments: 16 }, currentScene);
            } else {
                continue;
            }
            mesh.parent = node;
            mesh.position = toV(v.T.p);
            mesh.rotationQuaternion = toQ(v.T.R);
            mesh.material = paint(v.color || opt.color(v.link), 0.3, currentScene);
            if (v.emissive) {
                mesh.material = mesh.material.clone(opt.id + '-lamp');
                mesh.material.emissiveColor = BABYLON.Color3.FromHexString(v.color);
                entry.lamp = mesh.material;
            }
            entry.visuals.push(caster(mesh));
        }
        const container = new BABYLON.PhysicsShapeContainer(currentScene);
        world.shapes.push(container);
        for (const c of b.colliders) {
            let shape, scale = [1, 1, 1];
            if (c.type === 'mesh') {
                if (!models.stl.has(c.file)) {
                    continue;
                }
                if (!hulls.has(c.file)) {
                    hulls.set(c.file, new BABYLON.PhysicsShapeConvexHull(template(c.file), currentScene));
                    world.shapes.push(hulls.get(c.file));
                }
                shape = hulls.get(c.file);
                scale = c.scale;
            } else {
                if (c.type === 'box') {
                    shape = hullOf(BABYLON.MeshBuilder.CreateBox('hull-source', { width: c.size[0], height: c.size[2], depth: c.size[1] }, currentScene), currentScene);
                } else if (c.type === 'cylinder') {
                    shape = hullOf(BABYLON.MeshBuilder.CreateCylinder('hull-source', { diameter: 2 * c.radius, height: c.length, tessellation: 24 }, currentScene), currentScene);
                } else if (c.type === 'sphere') {
                    shape = new BABYLON.PhysicsShapeSphere(BABYLON.Vector3.Zero(), c.radius, currentScene);
                } else {
                    continue;
                }
                world.shapes.push(shape);
            }
            shape.material = { friction: c.friction !== undefined ? c.friction : opt.friction, restitution: 0.05 };
            shape.filterMembershipMask = opt.mask;
            shape.filterCollideMask = 0xffff ^ opt.mask;
            container.addChild(shape, toV(c.T.p), toQ(c.T.R), toV(scale));
        }
        // The links of one robot do not collide with each other.
        container.filterMembershipMask = opt.mask;
        container.filterCollideMask = 0xffff ^ opt.mask;
        const fixed = opt.fixed && b.parent < 0;
        entry.body = new BABYLON.PhysicsBody(node, fixed ? BABYLON.PhysicsMotionType.STATIC : BABYLON.PhysicsMotionType.DYNAMIC, false, currentScene);
        entry.body.shape = container;
        world.bodies.push(entry.body);
        if (!fixed) {
            // The mass, centre of mass and inertia of the URDF links of the body, in scene frames.
            const S = b.inertia.map(function (row) { return row.slice(); });
            for (let i = 0; i < 3; i++) {
                S[i][i] = Math.max(S[i][i], 1e-7);
            }
            const swap = [0, 2, 1];
            const principal = M.principal(swap.map(function (i) { return swap.map(function (j) { return S[i][j]; }); }));
            if (b.parent >= 0 && opt.minInertia) {
                principal.d = principal.d.map(function (d) { return Math.max(d, opt.minInertia); });
            }
            entry.body.setMassProperties({
                mass: Math.max(1e-3, b.mass), centerOfMass: toV(b.com),
                inertia: new BABYLON.Vector3(principal.d[0], principal.d[1], principal.d[2]),
                inertiaOrientation: new BABYLON.Quaternion(principal.q[0], principal.q[1], principal.q[2], principal.q[3])
            });
            entry.body.setAngularDamping(opt.damping);
        }
        robot.bodies.push(entry);
    });
    templates.forEach(function (mesh) { mesh.dispose(); });

    const A = BABYLON.PhysicsConstraintAxis;
    const all = [A.LINEAR_X, A.LINEAR_Y, A.LINEAR_Z, A.ANGULAR_X, A.ANGULAR_Y, A.ANGULAR_Z];
    for (const j of desc.joints) {
        const parent = robot.bodies[j.parent], child = robot.bodies[j.child];
        const slide = j.type === 'prismatic', moving = slide ? A.LINEAR_X : A.ANGULAR_X;
        const perp = M.cross(j.axis, Math.abs(j.axis[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0]), pn = M.scl(perp, 1 / M.len(perp));
        // An axis of rotation is a pseudovector: the reflection between the frames turns its sign.
        const sign = slide ? 1 : -1;
        const limits = all.filter(function (a) { return a !== moving; }).map(function (axis) { return { axis: axis, minLimit: 0, maxLimit: 0 }; });
        if (j.limited) {
            limits.push({ axis: moving, minLimit: j.lower, maxLimit: j.upper });
        }
        const constraint = new BABYLON.Physics6DoFConstraint({
            pivotA: toV(j.Tp.p), pivotB: BABYLON.Vector3.Zero(),
            axisA: toV(M.scl(M.Rvec(j.Tp.R, j.axis), sign)), axisB: toV(M.scl(j.axis, sign)),
            perpAxisA: toV(M.Rvec(j.Tp.R, pn)), perpAxisB: toV(pn), collision: false
        }, limits, currentScene);
        parent.body.addConstraint(child.body, constraint);
        world.constraints.push(constraint);
        // Havok's position motor gives way under load on light links, so Solo12
        // uses a velocity motor with a proportional loop: a position servo with
        // a torque limit. Target speed = rate of the target + gain * angle error.
        const effort = opt.effort(j);
        const vmax = Math.min(j.velocity || 10, opt.vmax || 10);
        const servo = !opt.positionMotor;
        constraint.setAxisMotorType(moving, BABYLON.PhysicsConstraintMotorType[servo ? 'VELOCITY' : 'POSITION']);
        constraint.setAxisMotorMaxForce(moving, effort);
        constraint.setAxisMotorTarget(moving, servo ? 0 : robot.q[j.name]);
        const joint = {
            name: j.name, desc: j, body: child, parent: parent, effort: effort, slide: slide, rate: 0, constraint: constraint, axis: moving,
            set: function (q) {
                joint.rate = (q - robot.q[j.name]) / TIME_STEP;
                robot.q[j.name] = q;
                if (!servo) {
                    constraint.setAxisMotorTarget(moving, q);
                }
            },
            drive: function (v) { constraint.setAxisMotorTarget(moving, M.clamp(v, -vmax, vmax)); },
            power: function (on) { constraint.setAxisMotorMaxForce(moving, on ? effort : 0); },
            // The measured joint value, from the poses of the two bodies.
            measure: function () {
                const rel = M.Tmul(M.Tinv(M.Tmul(poseOf(parent.node), j.Tp)), poseOf(child.node));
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
        return M.Tmul(poseOf(l.body.node), l.rel);
    };
    // Puts every link at the pose of the joint targets on the given base, at rest.
    robot.teleport = function (base) {
        const frames = UrdfRobot.place(desc, robot.q, base);
        robot.bodies.forEach(function (entry, i) {
            setPose(entry.node, frames[i]);
            entry.body.disablePreStep = false;
            entry.body.setLinearVelocity(BABYLON.Vector3.Zero());
            entry.body.setAngularVelocity(BABYLON.Vector3.Zero());
        });
        robot.warp = 2;
    };
    robot.afterStep = function () {
        if (robot.warp && --robot.warp === 0) {
            robot.bodies.forEach(function (entry) { entry.body.disablePreStep = true; });
        }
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

function createRobots(currentScene) {
    const soloQ0 = {};
    for (const joint of models.solo.joints) {
        soloQ0[joint.name] = SoloController.standingAngle(joint.name);
    }
    soloRobot = createRobot(models.solo, {
        id: 'solo12', base: M.T(M.I3, [SOLO_START[0], SOLO_START[1], SOLO_HEIGHT]), mask: MASK.solo, q0: soloQ0,
        effort: function () { return 3.2; }, gain: 45, vmax: 14, friction: 0.95, damping: 0.05, color: soloColor,
        // A joint of Havok is only as stiff as the lighter of its two bodies allows,
        // and the leg links are light: the lower leg turns about its length with
        // 2e-6 kg m^2. Each principal moment of a leg body is raised to at least
        // 5e-4 kg m^2, about the largest moment of an upper leg, as the rotor of a
        // geared motor adds inertia at a joint. The masses stay those of the file.
        minInertia: 5e-4
    }, currentScene);
    armRobot = createRobot(models.ur5, {
        id: 'ur5', base: M.T(M.I3, ARM), fixed: true, mask: MASK.arm,
        q0: Object.fromEntries(ARM_JOINTS.map(function (n, i) { return [n, ARM_HOME[i]]; })),
        // The links of the UR5 are heavy enough for Havok's position motor.
        effort: function (j) { return j.effort; }, positionMotor: true, friction: 0.5, damping: 0.3, color: ur5Color
    }, currentScene);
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
function createCubes(currentScene) {
    cubes = CUBE_COLORS.map(function (hex, i) {
        const mesh = caster(BABYLON.MeshBuilder.CreateBox('cube-' + CUBE_NAMES[i], { size: CUBE }, currentScene));
        mesh.material = paint(hex, 0.2, currentScene);
        mesh.position = toV([SUPPLY[0] + (i % 3 - 1) * 0.13, SUPPLY[1] + (i < 3 ? 0.07 : -0.07), CUBE / 2 + 0.002]);
        mesh.rotationQuaternion = toQ(M.Rz((i * 0.7) % 1 - 0.5));
        const aggregate = boxAggregate(mesh, { mass: 0.12, friction: 0.85, restitution: 0.02 }, currentScene);
        aggregate.body.setLinearDamping(0.05);
        aggregate.body.setAngularDamping(0.3);
        world.aggregates.push(aggregate);
        return { name: CUBE_NAMES[i], mesh: mesh, body: aggregate.body, warp: 0 };
    });
}

function cubeState(c) {
    const t = poseOf(c.mesh), R = t.R;
    const flat = Math.max(Math.abs(R[6]), Math.abs(R[7]), Math.abs(R[8])) > 0.992;
    // The yaw of an edge that lies level, whichever face is up.
    let up = [0, 1, 2].find(function (i) { return Math.abs(R[6 + i]) > 0.9; });
    if (up === undefined) {
        up = 2;
    }
    const h = (up + 1) % 3;
    return {
        p: t.p, flat: flat, still: c.body.getLinearVelocity().length() < 0.04, yaw: Math.atan2(R[3 + h], R[h]),
        r: Math.hypot(t.p[0] - ARM[0], t.p[1] - ARM[1])
    };
}

function tipNow() {
    const l = armRobot.link('tool0');
    return M.Tmul(poseOf(l.body.node), M.Tmul(l.rel, M.T(M.I3, [0, 0, TOOL])));
}

// The suction cup: a constraint that locks the cube to the wrist in the
// relative pose they have when the cup touches the top of the cube.
function grab(index, top) {
    const wrist = armRobot.link('tool0').body, cube = cubes[index];
    const inA = M.Tinv(poseOf(wrist.node)), inB = M.Tinv(poseOf(cube.mesh));
    const local = function (t, v) { return toV(M.Rvec(t.R, v)); };
    const A = BABYLON.PhysicsConstraintAxis;
    grip = new BABYLON.Physics6DoFConstraint({
        pivotA: toV(M.Tpt(inA, top)), pivotB: toV(M.Tpt(inB, top)),
        axisA: local(inA, [0, 0, 1]), axisB: local(inB, [0, 0, 1]),
        perpAxisA: local(inA, [1, 0, 0]), perpAxisB: local(inB, [1, 0, 0]), collision: false
    }, [A.LINEAR_X, A.LINEAR_Y, A.LINEAR_Z, A.ANGULAR_X, A.ANGULAR_Y, A.ANGULAR_Z].map(function (axis) {
        return { axis: axis, minLimit: 0, maxLimit: 0 };
    }), scene);
    wrist.body.addConstraint(cube.body, grip);
    grip.cube = index;
    lamp.emissiveColor = BABYLON.Color3.FromHexString('#f97316');
}

function release() {
    if (grip) {
        grip.dispose();
        grip = null;
    }
    lamp.emissiveColor = BABYLON.Color3.FromHexString('#14b8a6');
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
    c.mesh.position.copyFrom(toV(p));
    c.mesh.rotationQuaternion.copyFrom(toQ(M.Rz(random() - 0.5)));
    c.body.disablePreStep = false;
    c.warp = 2;
    c.body.setLinearVelocity(BABYLON.Vector3.Zero());
    c.body.setAngularVelocity(BABYLON.Vector3.Zero());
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
    const mesh = caster(BABYLON.MeshBuilder.CreateSphere('ball', { diameter: 0.13, segments: 24 }, scene));
    mesh.position = toV([x, y, z]);
    mesh.isPickable = false;
    mesh.rotationQuaternion = new BABYLON.Quaternion();
    mesh.material = paint(['#ef7b5d', '#f2b04a', '#4fc3b0'][balls.length % 3], 0.5, scene);
    const aggregate = new BABYLON.PhysicsAggregate(mesh, BABYLON.PhysicsShapeType.SPHERE, { mass: 0.16, friction: 0.5, restitution: 0.45 }, scene);
    aggregate.body.setAngularDamping(0.25);
    const ball = { mesh: mesh, aggregate: aggregate, born: physicsTicks };
    balls.push(ball);
    if (shapesVisible) {
        showShape(aggregate.body);
    }
    return ball;
}

function disposeBall(ball) {
    physicsViewer.hideBody(ball.aggregate.body);
    ball.aggregate.dispose();
    ball.mesh.dispose();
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
    soloRobot.afterStep();
    armRobot.afterStep();
    for (const c of cubes) {
        if (c.warp && --c.warp === 0) {
            c.body.disablePreStep = true;
        }
    }
    while (balls.length && (physicsTicks - balls[0].born) * TIME_STEP > BALL_SECONDS) {
        disposeBall(balls.shift());
    }
}

function createScene() {
    const currentScene = new BABYLON.Scene(engine);
    currentScene.clearColor = new BABYLON.Color4(0.97, 0.98, 0.99, 1);
    currentScene.enablePhysics(new BABYLON.Vector3(0, -9.81, 0), new BABYLON.HavokPlugin(false, havok));
    currentScene.getPhysicsEngine().setTimeStep(TIME_STEP);
    currentScene.getPhysicsEngine().setSubTimeStep(TIME_STEP * 1000);
    world = { aggregates: [], bodies: [], shapes: [], constraints: [] };
    randomState = 1;
    camera = new BABYLON.ArcRotateCamera('camera', CAMERA[0], CAMERA[1], CAMERA[2],
        new BABYLON.Vector3(CAMERA[3], CAMERA[4], CAMERA[5]), currentScene);
    camera.attachControl(canvas, true);
    // The arrow keys steer Solo12.
    camera.inputs.removeByType('ArcRotateCameraKeyboardMoveInput');
    camera.lowerRadiusLimit = 0.6;
    camera.upperRadiusLimit = 8;
    camera.upperBetaLimit = 1.5;
    camera.minZ = 0.02;
    camera.maxZ = 60;
    camera.wheelDeltaPercentage = 0.02;
    camera.panningSensibility = 900;
    camera.radius = CAMERA[2] / Math.min(1, engine.getAspectRatio(camera) * 0.62);
    const hemi = new BABYLON.HemisphericLight('hemi', new BABYLON.Vector3(0, 1, 0), currentScene);
    hemi.intensity = 0.7;
    hemi.groundColor = new BABYLON.Color3(0.4, 0.4, 0.4);
    const sun = new BABYLON.DirectionalLight('sun', new BABYLON.Vector3(0.45, -1, 0.55), currentScene);
    sun.position = new BABYLON.Vector3(-2.2, 5, -2.8);
    sun.intensity = 0.7;
    shadow = new BABYLON.ShadowGenerator(2048, sun);
    shadow.useBlurExponentialShadowMap = true;
    shadow.blurKernel = 16;

    // A thick box gives the feet a firm floor at z = 0; the textured plane is what is drawn.
    const floor = BABYLON.MeshBuilder.CreateBox('floor', { width: 2 * FIELD[0] + 0.12, height: 1, depth: 2 * FIELD[1] + 0.12 }, currentScene);
    floor.position.y = -0.5;
    floor.isVisible = false;
    world.aggregates.push(boxAggregate(floor, { mass: 0, friction: 0.9, restitution: 0.05 }, currentScene));
    const room = BABYLON.MeshBuilder.CreateGround('room', { width: 16, height: 16 }, currentScene);
    room.position.y = -0.01;
    room.material = paint('#636b76', 0.02, currentScene);
    room.receiveShadows = true;
    room.isPickable = false;
    const mat = BABYLON.MeshBuilder.CreateGround('field', { width: 2 * FIELD[0], height: 2 * FIELD[1] }, currentScene);
    mat.receiveShadows = true;
    mat.material = new BABYLON.StandardMaterial('field-material', currentScene);
    mat.material.diffuseTexture = floorTexture(currentScene);
    mat.material.specularColor = new BABYLON.Color3(0.04, 0.04, 0.04);
    for (const s of [-1, 1]) {
        staticBox('rail', [2 * FIELD[0] + 0.08, 0.04, 0.09], [0, s * (FIELD[1] + 0.02), 0.045], '#4b5563', 0, currentScene);
        staticBox('rail', [0.04, 2 * FIELD[1], 0.09], [s * (FIELD[0] + 0.02), 0, 0.045], '#4b5563', 0, currentScene);
    }
    // The pedestal belongs to the arm's collision group, so the base of the arm does not touch it.
    staticBox('pedestal', [0.3, 0.3, ARM[2]], [ARM[0], ARM[1], ARM[2] / 2], '#48535f', MASK.arm, currentScene);

    scene = currentScene;
    createRobots(currentScene);
    createCubes(currentScene);
    physicsViewer = new BABYLON.Debug.PhysicsViewer(currentScene);
    currentScene.onKeyboardObservable.add(onKey);
    currentScene.onPointerObservable.add(function (info) {
        const p = info.pickInfo && info.pickInfo.pickedPoint;
        if (p && info.event.button === 0 && Math.abs(p.x) < FIELD[0] - 0.08 && Math.abs(p.z) < FIELD[1] - 0.08) {
            dropBall(p.x, p.z, Math.max(0.6, p.y + 0.5));
        }
    }, BABYLON.PointerEventTypes.POINTERTAP);
    currentScene.onBeforePhysicsObservable.add(control);
    currentScene.onAfterPhysicsObservable.add(afterPhysics);
    currentScene.onBeforeRenderObservable.add(function () {
        if (follow === 'solo' || follow === 'tool') {
            camera.target = follow === 'tool' ? toV(tipNow().p) :
                BABYLON.Vector3.Lerp(camera.target, soloRobot.link('base_link').body.node.position, 0.08);
        }
    });
    currentScene.onAfterRenderObservable.add(updateReadouts);
    return currentScene;
}

const STEER = { w: [1, 0], arrowup: [1, 0], s: [-1, 0], arrowdown: [-1, 0], a: [0, 1], arrowleft: [0, 1], d: [0, -1], arrowright: [0, -1] };

function onKey(info) {
    const key = info.event.key.toLowerCase();
    if (!STEER[key]) {
        return;
    }
    if (info.type === BABYLON.KeyboardEventTypes.KEYDOWN) {
        keys.add(key);
        setSoloMode('manual');
    } else {
        keys.delete(key);
    }
    let forward = 0, turn = 0;
    keys.forEach(function (k) { forward += STEER[k][0]; turn += STEER[k][1]; });
    solo.manual = { forward: M.clamp(forward, -1, 1), turn: M.clamp(turn, -1, 1) };
    info.event.preventDefault();
}

function setSoloMode(mode) {
    solo.mode = mode;
    solo.charge = null;
    document.getElementById('solo-mode').value = mode;
}

// ---------- Panel ----------
function fixed(value, digits) {
    return Number.isFinite(value) ? value.toFixed(digits) : '--';
}

function updateReadouts() {
    const base = soloRobot.pose('base_link'), a = solo.attitude(base.R);
    const v = soloRobot.link('base_link').body.body.getLinearVelocity();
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
    document.getElementById('solo-speed').textContent = fixed(Math.hypot(v.x, v.z), 2) + ' m/s / ' + fixed(solo.w / DEG, 0) + ' deg/s';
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
    scene.physicsEnabled = !paused;
    document.getElementById('pause').textContent = paused ? 'Resume' : 'Pause';
}

// Advances the simulation by one physics tick while paused.
function stepOnce() {
    if (!paused) {
        setPaused(true);
    }
    control();
    const physics = scene.getPhysicsEngine();
    physics.getPhysicsPlugin().executeStep(TIME_STEP, physics.getBodies());
    afterPhysics();
    updateReadouts();
}

function shapeBodies() {
    return world.bodies.concat(world.aggregates.map(function (a) { return a.body; }))
        .concat(balls.map(function (b) { return b.aggregate.body; }));
}

function showShape(body) {
    const mesh = physicsViewer.showBody(body);
    if (mesh && mesh.material) {
        mesh.material.alpha = SHAPE_ALPHA;
    }
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    document.getElementById('shapes').checked = visible;
    for (const body of shapeBodies()) {
        if (visible) {
            showShape(body);
        } else {
            physicsViewer.hideBody(body);
        }
    }
}

function disposeWorld() {
    physicsViewer.dispose();
    release();
    balls.forEach(function (ball) { ball.aggregate.dispose(); ball.mesh.dispose(); });
    balls = [];
    world.constraints.forEach(function (constraint) { constraint.dispose(); });
    world.bodies.forEach(function (body) { body.dispose(); });
    world.aggregates.forEach(function (aggregate) { aggregate.dispose(); });
    // Containers before their children.
    world.shapes.slice().reverse().forEach(function (shape) { shape.dispose(); });
}

function resetSimulation() {
    const mode = solo ? solo.mode : 'auto';
    disposeWorld();
    scene.dispose();
    physicsTicks = 0;
    paused = false;
    keys.clear();
    scene = createScene();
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
        camera.target = new BABYLON.Vector3(CAMERA[3], CAMERA[4], CAMERA[5]);
        camera.alpha = top ? -Math.PI / 2 : CAMERA[0];
        camera.beta = top ? 0.015 : CAMERA[1];
        camera.radius = tool ? 0.85 : (top ? 4.5 : CAMERA[2]) / Math.min(1, engine.getAspectRatio(camera) * 0.62);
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
    syncFile();
    syncControls();
}

async function init() {
    engine = await createEngine();
    engine.renderEvenInBackground = false;
    havok = await HavokPhysics({ locateFile: RoboticsCdn.havokFile });
    models = await loadModels();
    scene = createScene();
    setupControls();
    document.getElementById('controls').disabled = false;
    engine.runRenderLoop(function () { scene.render(); });
    new ResizeObserver(function () { engine.resize(); }).observe(canvas);
    window.addEventListener('resize', function () { engine.resize(); });
}

init().catch(reportError);
