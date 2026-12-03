// Havok and the controller of the fingers step 960 times a second: the hand
// is small and light, and its fingers are driven by torques.
const TIME_STEP = 1 / 960;
const DEG = Math.PI / 180;
const G = 9.81;
const P = GraspPrograms;
const K = FingerKinematics;
const U = HandModel.unit;
// Where the centre of the wrist is in the scene.
const WRIST_AT = [0, 300 * U, 0];
// The wrist is driven as the joints of the other samples are: velocity
// motors that take the joint to an angle.
const WRIST_GAIN = 12;
const WRIST_MAX_SPEED = 3;
// Havok slows every body that hangs in a joint and moves slowly, in
// proportion to the gravity of its world; see the Impedance Control sample.
// So the world of this sample has a millionth of gravity, and every body
// takes it a million times over.
const GRAVITY_SCALE = 1e6;
// Who collides with whom: the floor and the stand, the palm, what the hand
// holds, and for every finger its knuckle with the first link and its two
// outer links.
const GROUP = { world: 1, palm: 2, thing: 4, inner: 8, outer: 256 };
const ALL_FINGERS = 0x1ff8;
const SHAPE_ALPHA = 0.3;
const RATE = { steps: 2 };
// The pad of a fingertip is the round end of the last link, drawn out by this
// much to either side, across the finger: a short capsule. Havok makes two
// contact points for a capsule, one for each end, and puts the friction
// between them. With the whole last link as one capsule that is millimetres
// away from where the finger touches, and it turns what the fingers hold.
// With a ball, which has one contact point, what the fingers hold creeps at
// any force. Across the finger, the pad lies along a roller that the fingers
// roll: its two contact points keep the roller from leaning.
const PAD = 4 * U;
// The fingers bring what they roll back to its place by no more than this.
const CENTRE = { most: 6 * U };
// A wrap has ended when no joint has moved faster than this (rad/s) for this
// long (s), and a finger presses when its spring has been at its cap for
// this long.
const STALL = { rate: 0.12, seconds: 0.25, least: 0.3 };
const PRESS = { speed: 30 * U, seconds: 0.1 };
// The hand shakes when a joint turns faster than this (rad/s).
const SHAKING = 80;
// What the hand holds has begun to slip when it has gone down this far in
// the hand, and it is lost when it has gone down this far.
const SLIP = 0.3 * U;
const LOST = 5 * U;
// A program has failed when what the hand holds has gone this far in the hand.
const GONE = 20 * U;
const VIEW = { alpha: -1.15, beta: 1.05, radius: 340 * U, target: [100 * U, 290 * U, -50 * U] };
// The stand is smooth: what stands on it has to slide a little when the
// fingers close on it.
const STAND_FRICTION = 0.2;
const DEMO_START_SECONDS = 0.5;
const DEMO_PAUSE_SECONDS = 2.5;
const SCENARIOS = [
    {
        key: 'power', name: 'A can in the whole hand', object: 'can', grip: null,
        label: 'Stage 1: a can in the whole hand. The fingers close until they lie on the can; nothing tells them its shape. The stand goes away, and the wrist turns the can over.',
        say: 'The fingers close until they stop. Then the stand goes away and the wrist turns.',
        program: function () { return P.programs.power(); }
    },
    {
        key: 'pinch', name: 'A cube between two fingertips', object: 'cube', grip: 'pinch',
        label: 'Stage 2: a cube between the thumb and the index. The index presses with 3 N; friction alone carries the cube.',
        say: 'Thumb and index hold the cube by friction alone.',
        program: function () { return P.programs.pinch(manual.force); }
    },
    {
        key: 'tripod', name: 'A ball between three fingertips', object: 'ball', grip: 'tripod',
        label: 'Stage 3: a ball between the thumb, the index and the middle finger. The wrist turns, and the ball stays.',
        say: 'Three fingertips hold the ball while the wrist turns.',
        program: function () { return P.programs.tripod(manual.force); }
    },
    {
        key: 'limit', name: 'How little force holds the cube', object: 'block', grip: 'hold',
        label: 'Stage 4: the thumb holds the cube against two fingers, which press less and less. The friction on both sides has to carry the cube: with a friction of 0.8 that takes 0.18 N from each side.',
        say: 'Two fingers press less and less against the thumb, until the cube is lost.',
        program: function () { return P.programs.limit(manual.force); }
    },
    {
        key: 'roll', name: 'A roller rolled between the fingertips', object: 'roller', grip: 'roller',
        label: 'Stage 5: a roller between the thumb and three fingers. The fingertips go around the roller, and the roller rolls on them: one way, the other way, and back.',
        say: 'The fingertips go around the roller, and the roller rolls on them.',
        program: function () { return P.programs.roll(manual.force); }
    },
    {
        key: 'turn', name: 'A whole turn, grasp by grasp', object: 'roller', grip: 'roller',
        label: 'Stage 6: a whole turn of the roller. The fingers roll it as far as they reach, the stand takes it, and the fingers take it again from where they began.',
        say: 'The fingers roll the roller as far as they reach, let go on the stand, and take it again.',
        program: function () { return P.programs.turn(manual.force); }
    }
];

let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let physicsViewer;
let hand;
let thing;
let stand;
let ground;
let task;
let scenario = 'power';
let autoDemo = true;
let paused = false;
// The collision shapes are not drawn at first in this sample: the hand alone
// has 23 of them.
let shapesVisible = false;
let physicsTicks = 0;
let demoWait = 0;
let resetPending = false;
let runs = { done: 0, failed: 0 };
let manual = { force: 0, mass: 0, friction: 0 };
let skill;
let stats;
let display;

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

function material(name, hex, currentScene) {
    const result = new BABYLON.StandardMaterial(name, currentScene);
    result.diffuseColor = BABYLON.Color3.FromHexString(hex);
    result.specularColor.set(0.18, 0.18, 0.18);
    return result;
}

function unlit(name, hex, currentScene) {
    const result = material(name, hex, currentScene);
    result.emissiveColor = result.diffuseColor;
    result.disableLighting = true;
    return result;
}

function rotate(vector, quaternion) {
    const result = new BABYLON.Vector3();
    vector.rotateByQuaternionToRef(quaternion, result);
    return result;
}

function toVector(point) {
    return new BABYLON.Vector3(point[0], point[1], point[2]);
}

// A rotation as nine numbers row by row, as a quaternion. A matrix of
// Babylon.js has the images of the axes in its rows.
function toQuaternion(r) {
    return BABYLON.Quaternion.FromRotationMatrix(BABYLON.Matrix.FromValues(
        r[0], r[3], r[6], 0, r[1], r[4], r[7], 0, r[2], r[5], r[8], 0, 0, 0, 0, 1));
}

// A point of the palm in the scene, for the rotation r of the palm.
function sceneAt(r, point) {
    const v = HandModel.toScene(r, point);
    return new BABYLON.Vector3(WRIST_AT[0] + v[0], WRIST_AT[1] + v[1], WRIST_AT[2] + v[2]);
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

// The friction of the hand and of what it holds. Havok takes the smaller of
// the two where two things touch, so both have it.
function fingerFriction() {
    return manual.friction || P.friction;
}

// The force of one finger in the grasp of this stage (N), or null when the
// grasp has none to set.
function gripForce() {
    const grip = scenarioSettings().grip;
    return grip ? manual.force || P.grip[grip] : null;
}

// The least force from each side that holds the thing between two sides by
// friction (N): the friction of both sides carries its weight.
function leastForce() {
    return thing.mass * G / (2 * thing.friction);
}

// A body of the hand: a mesh with a Havok body and one shape.
function addBody(mesh, shape, mass, membership, collide, friction, currentScene) {
    const body = new BABYLON.PhysicsBody(mesh, mass > 0 ? BABYLON.PhysicsMotionType.DYNAMIC : BABYLON.PhysicsMotionType.STATIC, false, currentScene);
    shape.material = { friction: friction, restitution: 0 };
    shape.filterMembershipMask = membership;
    shape.filterCollideMask = collide;
    body.shape = shape;
    if (mass > 0) {
        body.setMassProperties({ mass: mass });
        body.setGravityFactor(GRAVITY_SCALE);
        body.setLinearDamping(0);
        body.setAngularDamping(0);
        currentScene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
    }
    return body;
}

// A joint with one axis: the child turns about `axis` of the parent. Its
// angle is how far `perpChild` of the child is turned from `perpParent` of
// the parent.
function hinge(parent, child, pivotA, pivotB, axisA, axisB, perpA, perpB, limits, currentScene) {
    const A = BABYLON.PhysicsConstraintAxis;
    const constraint = new BABYLON.Physics6DoFConstraint({
        pivotA: pivotA, pivotB: pivotB, axisA: axisA, axisB: axisB, perpAxisA: perpA, perpAxisB: perpB, collision: false
    }, [
        { axis: A.LINEAR_X, minLimit: 0, maxLimit: 0 },
        { axis: A.LINEAR_Y, minLimit: 0, maxLimit: 0 },
        { axis: A.LINEAR_Z, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_X, minLimit: limits[0], maxLimit: limits[1] },
        { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
    ], currentScene);
    parent.physicsBody.addConstraint(child.physicsBody, constraint);
    return { constraint: constraint, parent: parent, child: child, axis: axisA, perpParent: perpA, perpChild: perpB, limits: limits, torque: 0 };
}

function boxMesh(name, box, hex, currentScene) {
    const mesh = BABYLON.MeshBuilder.CreateBox(name, { width: box.size[0], height: box.size[1], depth: box.size[2] }, currentScene);
    mesh.bakeTransformIntoVertices(BABYLON.Matrix.Translation(box.center[0], box.center[1], box.center[2]));
    mesh.material = material(name + '-material', hex, currentScene);
    return mesh;
}

// The boxes of this sample are convex hulls of their corners. A box shape of
// Havok is a smaller box with a round shell: its edges are round, and what
// "Show Physics Shapes" draws of it is the smaller box.
function boxShape(mesh, currentScene) {
    return new BABYLON.PhysicsShapeConvexHull(mesh, currentScene);
}

// The hand with the wrist at `wristAngles` and every finger at its angles
// of `fingerAngles`: a Havok body for the forearm, the link of the wrist,
// the palm, and for every finger its knuckle and its three links. The bodies
// have no damping of their own.
function createHand(currentScene, shadow, wristAngles, fingerAngles) {
    const constraints = [];
    const bodies = [];
    const keep = function (mesh, body, name) {
        mesh.rotationQuaternion = mesh.rotationQuaternion || BABYLON.Quaternion.Identity();
        shadow.addShadowCaster(mesh);
        const entry = { name: name, mesh: mesh, body: body, parts: [] };
        bodies.push(entry);
        return entry;
    };
    const X = BABYLON.Axis.X;
    const Y = BABYLON.Axis.Y;
    const rPalm = HandModel.palmRotation(wristAngles[0], wristAngles[1]);
    const rLink = HandModel.palmRotation(wristAngles[0], 0);
    const wristMask = GROUP.world | GROUP.thing;
    const place = function (mesh, r, point) {
        mesh.position.copyFrom(sceneAt(rPalm, point));
        mesh.rotationQuaternion = toQuaternion(r);
    };

    const forearm = boxMesh('forearm', HandModel.forearm, '#5f6b7a', currentScene);
    forearm.position.copyFrom(toVector(WRIST_AT));
    forearm.rotationQuaternion = toQuaternion(HandModel.mount);
    keep(forearm, addBody(forearm, boxShape(forearm, currentScene), 0, GROUP.palm, wristMask, 0.5, currentScene), 'forearm');
    const wristLink = boxMesh('wrist-link', HandModel.wristLink, '#3d4a5c', currentScene);
    wristLink.position.copyFrom(toVector(WRIST_AT));
    wristLink.rotationQuaternion = toQuaternion(rLink);
    const wristBody = addBody(wristLink, boxShape(wristLink, currentScene), HandModel.wristLink.mass, GROUP.palm, wristMask, 0.5, currentScene);
    const wristTurning = HandModel.wristLink.inertia / HandModel.wristLink.mass;
    wristBody.setMassProperties({
        mass: HandModel.wristLink.mass, centerOfMass: toVector(HandModel.wristLink.center),
        inertia: new BABYLON.Vector3(wristTurning, wristTurning, wristTurning), inertiaOrientation: BABYLON.Quaternion.Identity()
    });
    keep(wristLink, wristBody, 'wrist-link');
    const palm = boxMesh('palm', HandModel.palm, '#dfe5ec', currentScene);
    place(palm, rPalm, [0, 0, 0]);
    keep(palm, addBody(palm, boxShape(palm, currentScene), HandModel.palm.mass, GROUP.palm,
        wristMask | (ALL_FINGERS & ~0xf8), fingerFriction(), currentScene), 'palm');

    const zero = BABYLON.Vector3.Zero();
    const wrist = [
        hinge(forearm, wristLink, zero, zero, Y, Y, X, X, HandModel.wrist.limits[0], currentScene),
        hinge(wristLink, palm, zero, zero, X, X, Y, Y, HandModel.wrist.limits[1], currentScene)
    ];
    wrist.forEach(function (joint) {
        const A = BABYLON.PhysicsConstraintAxis;
        joint.constraint.setAxisMotorType(A.ANGULAR_X, BABYLON.PhysicsConstraintMotorType.VELOCITY);
        joint.constraint.setAxisMotorMaxForce(A.ANGULAR_X, HandModel.wrist.torque);
        joint.constraint.setAxisMotorTarget(A.ANGULAR_X, 0);
        constraints.push(joint.constraint);
    });

    const padMaterial = material('pad-material', '#2f3b4c', currentScene);
    const linkMaterial = material('link-material', '#c3ccd8', currentScene);
    const knuckleMaterial = material('knuckle-material', '#3d4a5c', currentScene);
    const fingers = HandModel.fingers.map(function (finger, i) {
        const q = fingerAngles[i];
        const f = K.frame(finger, q);
        const own = (GROUP.inner << i) | (GROUP.outer << i);
        const others = ALL_FINGERS & ~own;
        const innerMask = GROUP.world | GROUP.thing | others;
        const outerMask = innerMask | GROUP.palm;
        const turn = toVector(f.turn);
        // The knuckle: a ball that turns with joint 0.
        const knuckle = BABYLON.MeshBuilder.CreateSphere(finger.name + '-knuckle', { diameter: 2 * finger.radius, segments: 16 }, currentScene);
        knuckle.material = knuckleMaterial;
        const rKnuckle = HandModel.multiply(rPalm, [f.bend[0], f.forward[0], finger.Z[0], f.bend[1], f.forward[1], finger.Z[1], f.bend[2], f.forward[2], finger.Z[2]]);
        place(knuckle, rKnuckle, finger.base);
        const knuckleBody = addBody(knuckle, new BABYLON.PhysicsShapeSphere(zero, finger.radius, currentScene), finger.masses[0],
            GROUP.inner << i, innerMask, fingerFriction(), currentScene);
        // Havok takes the moments of inertia for a mass of 1. See
        // hand_model.js for why the knuckle is not left with those of its ball.
        const turning = finger.knuckleInertia / finger.masses[0];
        knuckleBody.setMassProperties({
            mass: finger.masses[0], centerOfMass: BABYLON.Vector3.Zero(),
            inertia: new BABYLON.Vector3(turning, turning, turning), inertiaOrientation: BABYLON.Quaternion.Identity()
        });
        keep(knuckle, knuckleBody, finger.name + '-knuckle');
        const links = [0, 1, 2].map(function (k) {
            const length = finger.lengths[k];
            // A link is a rod with round ends, and so is its collision
            // shape. It is drawn as a tube, with one ball at each joint and
            // one at the tip: two links that each drew their round ends
            // would draw the same ball twice at a joint.
            const mesh = BABYLON.MeshBuilder.CreateCylinder(finger.name + '-link-' + (k + 1),
                { diameter: 2 * finger.radius, height: length, tessellation: 24, cap: BABYLON.Mesh.NO_CAP }, currentScene);
            mesh.bakeTransformIntoVertices(BABYLON.Matrix.Translation(0, length / 2, 0));
            mesh.material = k === 2 ? padMaterial : linkMaterial;
            const ball = function (at, look) {
                const round = BABYLON.MeshBuilder.CreateSphere(mesh.name + '-ball', { diameter: 2 * finger.radius, segments: 16 }, currentScene);
                round.parent = mesh;
                round.position.y = at;
                round.material = look;
                round.isPickable = false;
                shadow.addShadowCaster(round);
            };
            if (k > 0) {
                ball(0, knuckleMaterial);
            }
            if (k === 2) {
                const tip = BABYLON.MeshBuilder.CreateCapsule(mesh.name + '-pad', {
                    radius: finger.radius, height: 2 * (PAD + finger.radius), orientation: BABYLON.Vector3.Right(),
                    tessellation: 24, subdivisions: 1, capSubdivisions: 8
                }, currentScene);
                tip.parent = mesh;
                tip.position.y = length;
                tip.material = padMaterial;
                tip.isPickable = false;
                shadow.addShadowCaster(tip);
            }
            const along = f.along[k];
            const pad = f.pad[k];
            place(mesh, HandModel.multiply(rPalm, [f.bend[0], along[0], pad[0], f.bend[1], along[1], pad[1], f.bend[2], along[2], pad[2]]), f.joints[k]);
            const end = new BABYLON.Vector3(0, length, 0);
            const membership = (k === 0 ? GROUP.inner : GROUP.outer) << i;
            const collide = k === 0 ? innerMask : outerMask;
            let shape;
            let parts = [];
            if (k === 2) {
                // The last link is two shapes: the rod up to its round end,
                // and the pad of the fingertip, which is that round end
                // drawn out by PAD to either side. See PAD.
                const rod = length - finger.radius;
                parts = [
                    new BABYLON.PhysicsShapeCapsule(zero, new BABYLON.Vector3(0, rod, 0), finger.radius, currentScene),
                    new BABYLON.PhysicsShapeCapsule(new BABYLON.Vector3(-PAD, length, 0), new BABYLON.Vector3(PAD, length, 0), finger.radius, currentScene)
                ];
                shape = new BABYLON.PhysicsShapeContainer(currentScene);
                parts.forEach(function (part) {
                    part.material = { friction: fingerFriction(), restitution: 0 };
                    part.filterMembershipMask = membership;
                    part.filterCollideMask = collide;
                    shape.addChild(part);
                });
            } else {
                shape = new BABYLON.PhysicsShapeCapsule(zero, end, finger.radius, currentScene);
            }
            const body = addBody(mesh, shape, finger.masses[k + 1], membership, collide, fingerFriction(), currentScene);
            const inertia = K.capsule(1, length, finger.radius);
            body.setMassProperties({
                mass: finger.masses[k + 1], centerOfMass: new BABYLON.Vector3(0, length / 2, 0),
                inertia: new BABYLON.Vector3(inertia.across, inertia.axial, inertia.across), inertiaOrientation: BABYLON.Quaternion.Identity()
            });
            keep(mesh, body, finger.name + '-link-' + (k + 1)).parts = parts;
            return mesh;
        });
        const joints = [
            hinge(palm, knuckle, toVector(finger.base), zero, turn, new BABYLON.Vector3(0, 0, -1), toVector(finger.Y), Y, finger.limits[0], currentScene),
            hinge(knuckle, links[0], zero, zero, X, X, Y, Y, finger.limits[1], currentScene),
            hinge(links[0], links[1], new BABYLON.Vector3(0, finger.lengths[0], 0), zero, X, X, Y, Y, finger.limits[2], currentScene),
            hinge(links[1], links[2], new BABYLON.Vector3(0, finger.lengths[1], 0), zero, X, X, Y, Y, finger.limits[3], currentScene)
        ];
        joints.forEach(function (joint) {
            // A motor on every joint, which is off unless the finger wraps.
            const A = BABYLON.PhysicsConstraintAxis;
            joint.constraint.setAxisMotorType(A.ANGULAR_X, BABYLON.PhysicsConstraintMotorType.VELOCITY);
            joint.constraint.setAxisMotorMaxForce(A.ANGULAR_X, 0);
            joint.constraint.setAxisMotorTarget(A.ANGULAR_X, 0);
            joint.motorForce = 0;
            constraints.push(joint.constraint);
        });
        // The knuckle is the cross of a joint with two axes, and it is very
        // light. The motors of both axes sit in the palm and turn the first
        // link: the torque of joint 0 and of joint 1 is put on that link and
        // taken from the palm, and the knuckle only guides.
        joints[0].driven = links[0];
        joints[0].carrier = palm;
        joints[1].driven = links[0];
        joints[1].carrier = palm;
        return {
            model: finger, knuckle: knuckle, links: links, joints: joints,
            command: { mode: 'joints', angles: q.slice() }, motion: null, q: q.slice(), rates: [0, 0, 0, 0], result: null
        };
    });
    return {
        bodies: bodies, constraints: constraints, forearm: forearm, wristLink: wristLink, palm: palm, wrist: wrist, fingers: fingers,
        wristTarget: wristAngles.slice(), wristMotion: null, wristAngles: wristAngles.slice()
    };
}

// What the hand holds, on its stand.
function createThing(currentScene, shadow) {
    const object = P.objects[scenarioSettings().object];
    const mass = manual.mass || object.mass;
    const friction = fingerFriction();
    const center = sceneAt(HandModel.mount, object.at);
    let mesh;
    let aggregate;
    const marker = material('thing-marker-material', '#1f2937', currentScene);
    if (object.shape === 'prism') {
        mesh = BABYLON.MeshBuilder.CreateCylinder('thing', { diameter: 2 * object.radius, height: object.length, tessellation: 16 }, currentScene);
        mesh.convertToFlatShadedMesh();
        mesh.material = material('thing-material', object.radius > 0.02 ? '#d97706' : '#0f766e', currentScene);
        // A line along it shows how it has turned. It is drawn only.
        const stripe = BABYLON.MeshBuilder.CreateBox('thing-stripe', { width: object.radius * 0.3, height: object.length * 1.004, depth: object.radius * 0.1 }, currentScene);
        stripe.parent = mesh;
        stripe.position.z = -object.radius * 0.97;
        stripe.material = marker;
        stripe.isPickable = false;
        mesh.position.copyFrom(center);
        mesh.rotationQuaternion = BABYLON.Quaternion.Identity();
        const source = BABYLON.MeshBuilder.CreateCylinder('hull-source', { diameter: 2 * object.radius, height: object.length, tessellation: 16 }, currentScene);
        aggregate = new BABYLON.PhysicsAggregate(mesh, BABYLON.PhysicsShapeType.CONVEX_HULL, { mass: mass, friction: friction, restitution: 0, mesh: source }, currentScene);
        source.dispose();
        const d = 4 * object.radius * object.radius;
        const h = object.length * object.length;
        // Havok takes the moments of inertia for a mass of 1.
        aggregate.body.setMassProperties({
            mass: mass, centerOfMass: BABYLON.Vector3.Zero(),
            inertia: new BABYLON.Vector3((3 * d / 4 + h) / 12, d / 8, (3 * d / 4 + h) / 12), inertiaOrientation: BABYLON.Quaternion.Identity()
        });
    } else if (object.shape === 'box') {
        mesh = BABYLON.MeshBuilder.CreateBox('thing', { size: object.size }, currentScene);
        mesh.material = material('thing-material', '#2563eb', currentScene);
        mesh.position.copyFrom(center);
        mesh.rotationQuaternion = BABYLON.Quaternion.Identity();
        aggregate = new BABYLON.PhysicsAggregate(mesh, BABYLON.PhysicsShapeType.CONVEX_HULL, { mass: mass, friction: friction, restitution: 0 }, currentScene);
    } else {
        mesh = BABYLON.MeshBuilder.CreateSphere('thing', { diameter: 2 * object.radius, segments: 24 }, currentScene);
        mesh.material = material('thing-material', '#dc2626', currentScene);
        const band = BABYLON.MeshBuilder.CreateTorus('thing-band', { diameter: 2 * object.radius, thickness: object.radius * 0.08, tessellation: 32 }, currentScene);
        band.parent = mesh;
        band.material = marker;
        band.isPickable = false;
        mesh.position.copyFrom(center);
        mesh.rotationQuaternion = BABYLON.Quaternion.Identity();
        aggregate = new BABYLON.PhysicsAggregate(mesh, BABYLON.PhysicsShapeType.SPHERE, { mass: mass, friction: friction, restitution: 0 }, currentScene);
    }
    shadow.addShadowCaster(mesh);
    aggregate.body.setGravityFactor(GRAVITY_SCALE);
    aggregate.body.setLinearDamping(0);
    aggregate.body.setAngularDamping(0);
    currentScene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(aggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
    aggregate.shape.filterMembershipMask = GROUP.thing;
    aggregate.shape.filterCollideMask = GROUP.world | GROUP.palm | GROUP.thing | ALL_FINGERS;

    // The stand: a pillar that goes down into the floor. Havok moves it at
    // the speed that takes it to where it has to be.
    const top = center.y - P.halfHeight(object);
    const height = 0.5;
    const pillar = BABYLON.MeshBuilder.CreateBox('stand', { width: object.stand, height: height, depth: object.stand }, currentScene);
    pillar.material = material('stand-material', '#7b8798', currentScene);
    pillar.position.set(center.x, top - height / 2, center.z);
    pillar.rotationQuaternion = BABYLON.Quaternion.Identity();
    const pillarAggregate = new BABYLON.PhysicsAggregate(pillar, BABYLON.PhysicsShapeType.CONVEX_HULL, { mass: 0, friction: STAND_FRICTION, restitution: 0 }, currentScene);
    pillarAggregate.body.setMotionType(BABYLON.PhysicsMotionType.ANIMATED);
    pillarAggregate.shape.filterMembershipMask = GROUP.world;
    pillarAggregate.shape.filterCollideMask = GROUP.palm | GROUP.thing | ALL_FINGERS;
    stand = { mesh: pillar, aggregate: pillarAggregate, top: top, height: height, down: 0, motion: null };
    return { object: object, mesh: mesh, aggregate: aggregate, body: aggregate.body, mass: mass, friction: friction, start: center.clone() };
}

function freshStats() {
    return {
        marks: {}, reference: null, slip: 0, slipForce: null, lostForce: null, fastest: 0,
        spin: 0, lastSpin: null, expected: 0, lastSay: null, centred: 0
    };
}

function createScene() {
    const currentScene = new BABYLON.Scene(engine);
    currentScene.clearColor = new BABYLON.Color4(0.97, 0.98, 0.99, 1);
    currentScene.enablePhysics(new BABYLON.Vector3(0, -G / GRAVITY_SCALE, 0), new BABYLON.HavokPlugin(false, havok));
    currentScene.getPhysicsEngine().setTimeStep(TIME_STEP);
    currentScene.getPhysicsEngine().setSubTimeStep(TIME_STEP * 1000);
    const camera = new BABYLON.ArcRotateCamera('camera', VIEW.alpha, VIEW.beta, VIEW.radius, toVector(VIEW.target), currentScene);
    camera.attachControl(canvas, true);
    camera.lowerRadiusLimit = 250 * U;
    camera.upperRadiusLimit = 4000 * U;
    camera.upperBetaLimit = Math.PI / 2.02;
    camera.wheelDeltaPercentage = 0.01;
    camera.minZ = 20 * U;
    const hemi = new BABYLON.HemisphericLight('hemi', new BABYLON.Vector3(0, 1, 0), currentScene);
    hemi.intensity = 0.75;
    hemi.groundColor = new BABYLON.Color3(0.45, 0.45, 0.45);
    const sun = new BABYLON.DirectionalLight('sun', new BABYLON.Vector3(-0.3, -1, 0.5), currentScene);
    sun.position.set(300 * U, 1200 * U, -600 * U);
    sun.intensity = 0.65;
    const shadow = new BABYLON.ShadowGenerator(2048, sun);
    shadow.useBlurExponentialShadowMap = true;
    shadow.blurKernel = 16;
    const floor = BABYLON.MeshBuilder.CreateBox('floor', { width: 4000 * U, height: 100 * U, depth: 4000 * U }, currentScene);
    floor.position.y = -50 * U;
    floor.rotationQuaternion = BABYLON.Quaternion.Identity();
    // Only the floor takes shadows: a body that took them was shaded by itself.
    floor.material = material('floor-material', '#8c96a3', currentScene);
    floor.receiveShadows = true;
    ground = new BABYLON.PhysicsAggregate(floor, BABYLON.PhysicsShapeType.CONVEX_HULL, { mass: 0, friction: 0.8, restitution: 0 }, currentScene);
    ground.shape.filterMembershipMask = GROUP.world;
    ground.shape.filterCollideMask = GROUP.palm | GROUP.thing | ALL_FINGERS;
    const lines = [];
    for (let i = -10; i <= 10; i++) {
        lines.push([new BABYLON.Vector3(i * 100 * U, 2 * U, -1000 * U), new BABYLON.Vector3(i * 100 * U, 2 * U, 1000 * U)]);
        lines.push([new BABYLON.Vector3(-1000 * U, 2 * U, i * 100 * U), new BABYLON.Vector3(1000 * U, 2 * U, i * 100 * U)]);
    }
    const grid = BABYLON.MeshBuilder.CreateLineSystem('grid-100mm', { lines: lines }, currentScene);
    grid.color = BABYLON.Color3.FromHexString('#a3b1c2');
    grid.isPickable = false;

    skill = null;
    stats = freshStats();
    hand = createHand(currentScene, shadow, [0, 0], HandModel.fingers.map(function (finger) { return finger.open; }));
    thing = createThing(currentScene, shadow);
    display = createDisplay(currentScene);
    task = new GraspTask({ begin: beginStep, guard: guardStep, late: lateStep, finish: finishStep, trouble: stepTrouble,
        mark: markStep, ended: programEnded }, ['wrap', 'press']);
    physicsViewer = new BABYLON.Debug.PhysicsViewer(currentScene);
    currentScene.onBeforePhysicsObservable.add(function () { control(TIME_STEP); });
    currentScene.onAfterRenderObservable.add(updateReadouts);
    return currentScene;
}

// The angle of a joint (rad), as an encoder gives it.
function jointAngle(joint) {
    const a = rotate(joint.perpParent, joint.parent.rotationQuaternion);
    const b = rotate(joint.perpChild, joint.child.rotationQuaternion);
    const axis = rotate(joint.axis, joint.parent.rotationQuaternion);
    return Math.atan2(BABYLON.Vector3.Dot(BABYLON.Vector3.Cross(a, b), axis), BABYLON.Vector3.Dot(a, b));
}

// What the controller reads of the hand: the angles of its joints, and how
// fast they change, as the mean over the last RATE.steps steps. Havok takes
// more than one step to pass a torque on along a finger, and a rate from one
// step to the next made the damping of the controller shake the fingers,
// one way in one step and the other way in the next.
function readJoints(dt) {
    hand.wristAngles = hand.wrist.map(jointAngle);
    hand.fingers.forEach(function (finger) {
        const now = finger.joints.map(jointAngle);
        finger.history = finger.history || [];
        finger.history.push(now);
        if (finger.history.length > RATE.steps + 1) {
            finger.history.shift();
        }
        const first = finger.history[0];
        const steps = finger.history.length - 1;
        finger.rates = steps > 0 ? now.map(function (angle, k) { return (angle - first[k]) / (steps * dt); }) : [0, 0, 0, 0];
        finger.q = now;
    });
}

// A torque on a joint: it turns the body beyond the joint one way and the
// body before it the other way, as an angular impulse of torque * step on
// each.
function applyTorque(joint, torque, dt) {
    const impulse = rotate(joint.axis, joint.parent.rotationQuaternion).scale(torque * dt);
    (joint.driven || joint.child).physicsBody.applyAngularImpulse(impulse);
    (joint.carrier || joint.parent).physicsBody.applyAngularImpulse(impulse.scale(-1));
    joint.torque = torque;
}

function smootherstep(value) {
    const x = BABYLON.Scalar.Clamp(value, 0, 1);
    return x * x * x * (x * (6 * x - 15) + 10);
}

function fingerByName(name) {
    return hand.fingers.find(function (finger) { return finger.model.name === name; });
}

// A finger goes over to its virtual spring: the spring starts at the tip.
function tipCommand(finger, stiffness) {
    if (finger.command.mode !== 'tip') {
        finger.command = { mode: 'tip', target: K.tip(finger.model, finger.q), stiffness: stiffness, press: null, posture: finger.q.slice() };
    }
    finger.command.stiffness = stiffness;
    return finger.command;
}

// The task asks for a step to be started.
function beginStep(step) {
    if (step.op === 'shape') {
        Object.keys(step.fingers).forEach(function (name) {
            const finger = fingerByName(name);
            const from = finger.command.mode === 'joints' ? finger.command.angles.slice() : finger.q.slice();
            finger.command = { mode: 'joints', angles: from };
            finger.motion = { kind: 'angles', from: from, to: step.fingers[name], seconds: step.seconds, elapsed: 0 };
        });
    } else if (step.op === 'wrap') {
        Object.keys(step.fingers).forEach(function (name) {
            const finger = fingerByName(name);
            finger.command = { mode: 'motor', angles: step.fingers[name], limit: step.limit, speed: step.speed };
            finger.motion = null;
        });
        skill = { op: 'wrap', still: 0 };
    } else if (step.op === 'reach') {
        Object.keys(step.tips).forEach(function (name) {
            const finger = fingerByName(name);
            const command = tipCommand(finger, step.stiffness || (name === 'thumb' ? P.stiffness.thumb : P.stiffness.tip));
            command.posture = K.solve(finger.model, step.tips[name]) || command.posture;
            finger.motion = { kind: 'target', from: command.target.slice(), to: step.tips[name], seconds: step.seconds, elapsed: 0 };
        });
    } else if (step.op === 'press') {
        Object.keys(step.tips).forEach(function (name) {
            const finger = fingerByName(name);
            const command = tipCommand(finger, P.stiffness.tip);
            const line = K.sub(step.tips[name].to, command.target);
            const length = Math.hypot(line[0], line[1], line[2]);
            command.press = { axis: line.map(function (v) { return v / length; }), force: step.tips[name].force, to: step.tips[name].to, left: length, held: 0 };
            finger.motion = null;
        });
        skill = { op: 'press' };
    } else if (step.op === 'force') {
        Object.keys(step.tips).forEach(function (name) {
            const press = fingerByName(name).command.press;
            press.ramp = { from: press.force, to: step.tips[name], seconds: step.seconds, elapsed: 0 };
        });
    } else if (step.op === 'brace') {
        const finger = fingerByName(step.finger);
        const from = finger.command.target.slice();
        let to = from;
        step.against.forEach(function (name) {
            const press = fingerByName(name).command.press;
            to = K.add(to, press.axis, -press.force / finger.command.stiffness);
        });
        finger.motion = { kind: 'target', from: from, to: to, seconds: step.seconds, elapsed: 0 };
    } else if (step.op === 'spring') {
        step.fingers.forEach(function (name) {
            const finger = fingerByName(name);
            const command = finger.command;
            command.target = K.add(K.tip(finger.model, finger.q), command.press.axis, command.press.force / command.stiffness);
            command.press = null;
        });
    } else if (step.op === 'slide') {
        Object.keys(step.tips).forEach(function (name) {
            const finger = fingerByName(name);
            const from = finger.command.target.slice();
            finger.motion = { kind: 'target', from: from, to: from.map(function (v, k) { return v + step.tips[name][k]; }), seconds: step.seconds, elapsed: 0 };
        });
    } else if (step.op === 'orbit') {
        Object.keys(step.tips).forEach(function (name) {
            const finger = fingerByName(name);
            const press = finger.command.press;
            finger.motion = {
                kind: 'orbit', about: step.about, by: step.tips[name], from: finger.command.target.slice(),
                axis: press ? press.axis.slice() : null, seconds: step.seconds, elapsed: 0
            };
        });
    } else if (step.op === 'centre') {
        // Where the axis of the round thing is, as the fingers feel it: the
        // point that is as far from each tip as the two radii say, or as
        // near to that as can be (least squares, Gauss-Newton).
        const fingers = step.fingers.map(fingerByName);
        let c = step.about.slice();
        for (let pass = 0; pass < 5; pass++) {
            let a = 0;
            let b = 0;
            let d = 0;
            let gy = 0;
            let gz = 0;
            fingers.forEach(function (finger) {
                const tip = K.tip(finger.model, finger.q);
                const y = tip[1] - c[0];
                const z = tip[2] - c[1];
                const length = Math.hypot(y, z);
                const off = length - step.radius - finger.model.radius;
                a += y * y / (length * length);
                b += y * z / (length * length);
                d += z * z / (length * length);
                gy += off * y / length;
                gz += off * z / length;
            });
            const det = a * d - b * b;
            c = [c[0] + (d * gy - b * gz) / det, c[1] + (a * gz - b * gy) / det];
        }
        // The whole grasp goes back by as much, and the thing with it.
        const back = [0, step.about[0] - c[0], step.about[1] - c[1]];
        const far = Math.hypot(back[1], back[2]);
        stats.centred = far;
        fingers.forEach(function (finger) {
            const from = finger.command.target.slice();
            finger.motion = { kind: 'target', from: from, to: K.add(from, back, far > CENTRE.most ? CENTRE.most / far : 1), seconds: step.seconds, elapsed: 0 };
        });
    } else if (step.op === 'open') {
        step.fingers.forEach(function (name) {
            const finger = fingerByName(name);
            const from = K.tip(finger.model, finger.q);
            const away = [0, from[1] - step.about[0], from[2] - step.about[1]];
            const length = Math.hypot(away[1], away[2]);
            finger.command = { mode: 'tip', target: from.slice(), stiffness: name === 'thumb' ? P.stiffness.thumb : P.stiffness.tip, press: null, posture: finger.q.slice() };
            finger.motion = { kind: 'target', from: from, to: K.add(from, away, 8 * U / length), seconds: step.seconds, elapsed: 0 };
        });
    } else if (step.op === 'let') {
        step.fingers.forEach(function (name) {
            const finger = fingerByName(name);
            finger.command.press = null;
            finger.command.target = K.tip(finger.model, finger.q);
            finger.motion = null;
        });
    } else if (step.op === 'stand') {
        stand.motion = { from: stand.down, to: step.to, seconds: step.seconds, elapsed: 0 };
    } else if (step.op === 'wrist') {
        hand.wristMotion = { from: hand.wristTarget.slice(), to: [step.roll, step.bend], seconds: step.seconds, elapsed: 0 };
    }
}

// A step that ends on a condition: null while it goes on, true when it has
// ended, or what has gone wrong.
function guardStep(step, seconds) {
    if (step.op === 'wrap') {
        if (seconds > STALL.least && skill.still > STALL.seconds) {
            // Fingers that came to where they were sent have closed on nothing.
            const empty = Object.keys(step.fingers).every(function (name) {
                return fingerByName(name).q.every(function (angle, k) { return Math.abs(angle - step.fingers[name][k]) < 3 * DEG; });
            });
            return empty ? 'The fingers closed on nothing' : true;
        }
        return null;
    }
    if (step.op === 'press') {
        return Object.keys(step.tips).every(function (name) {
            return fingerByName(name).command.press.held > PRESS.seconds;
        }) ? true : null;
    }
    return null;
}

function lateStep(step) {
    return step.op === 'wrap' ? 'The fingers did not come to rest' : 'The fingers found nothing';
}

function finishStep(step) {
    if (step.op === 'press') {
        // From now on the target is far behind what the tip presses on: the
        // spring stays at its cap, whatever gives way.
        Object.keys(step.tips).forEach(function (name) {
            const finger = fingerByName(name);
            const command = finger.command;
            if (step.tips[name].spring) {
                // Or the finger stays a spring: its target stops where the
                // spring pushes with the force of the step.
                command.target = K.add(K.tip(finger.model, finger.q), command.press.axis, command.press.force / command.stiffness);
                command.press = null;
            } else {
                // Across the line of the press the spring starts anew, where
                // the tip is: a round tip rolls on what it presses on, and
                // the spring would pull it back sideways.
                const off = K.sub(K.tip(finger.model, finger.q), command.press.to);
                command.target = K.add(command.press.to, K.add(off, command.press.axis, -K.dot(off, command.press.axis)), 1);
                command.press.left = 0;
            }
        });
    }
    if (step.op === 'wrap' || step.op === 'press') {
        skill = null;
    }
}

function stepTrouble() {
    if (stats.fastest > SHAKING) {
        return 'The hand shakes';
    }
    // In the stage that looks for the least force the thing is to be lost.
    return scenario !== 'limit' && movedInHand().distance > GONE ? 'The hand has lost what it held' : '';
}

// Where the thing is in the hand, as Havok has it: its centre in the frame
// of the palm, and its rotation there.
function thingInHand() {
    const inverse = hand.palm.rotationQuaternion.conjugate();
    return {
        position: rotate(thing.mesh.position.subtract(hand.palm.position), inverse),
        rotation: inverse.multiply(thing.mesh.rotationQuaternion)
    };
}

// How far the thing has moved in the hand since the reference (m), and how
// far it has turned there (deg).
function movedInHand() {
    if (!stats.reference) {
        return { distance: 0, turned: 0, drop: 0 };
    }
    const now = thingInHand();
    const turn = stats.reference.rotation.conjugate().multiply(now.rotation);
    return {
        distance: BABYLON.Vector3.Distance(now.position, stats.reference.position),
        // Down, while the wrist is at zero.
        drop: stats.reference.position.x - now.position.x,
        turned: 2 * Math.acos(Math.min(1, Math.abs(turn.w))) / DEG
    };
}

// The force with which the fingers press, as the controller has it: for
// every finger that is on its virtual spring the force of the spring.
function tipForces() {
    const result = {};
    hand.fingers.forEach(function (finger) {
        if (finger.command.mode === 'tip' && finger.result) {
            result[finger.model.name] = Math.hypot(finger.result.force[0], finger.result.force[1], finger.result.force[2]);
        }
    });
    return result;
}

// The force with which the fingers press against the thumb, as they are
// told to: the sum of the caps of their springs. Null when no finger has one.
function pressForce() {
    let total = null;
    hand.fingers.forEach(function (finger) {
        if (finger.command.mode === 'tip' && finger.command.press) {
            total = (total || 0) + finger.command.press.force;
        }
    });
    return total;
}

// What is measured at a mark of the program.
function markStep(step) {
    const moved = movedInHand();
    stats.marks[step.name] = {
        seconds: task.seconds,
        position: thingInHand().position.asArray(),
        height: thing.mesh.position.y,
        moved: moved.distance,
        turned: moved.turned,
        slip: stats.slip,
        slipForce: stats.slipForce,
        lostForce: stats.lostForce,
        spin: stats.spin,
        expected: stats.expected,
        centred: stats.centred,
        forces: tipForces(),
        wrist: hand.wristAngles.slice(),
        angles: hand.fingers.map(function (finger) { return finger.q.slice(); }),
        torques: hand.fingers.map(function (finger) { return finger.joints.map(function (joint) { return joint.torque; }); }),
        standDown: stand.down
    };
    if (step.name === 'grasped' || step.name === 'held') {
        // What the thing does in the hand is measured from here.
        stats.reference = thingInHand();
        stats.slip = 0;
        stats.slipForce = null;
        stats.lostForce = null;
    }
}

function programEnded(state) {
    if (autoDemo) {
        runs[state === 'DONE' ? 'done' : 'failed']++;
    }
}

function runProgram(program) {
    stats = freshStats();
    task.run(program || scenarioSettings().program());
}

// Moves what a step has set going.
function advance(dt) {
    const step = task.step;
    hand.fingers.forEach(function (finger) {
        const command = finger.command;
        if (finger.motion) {
            const motion = finger.motion;
            motion.elapsed = Math.min(motion.seconds, motion.elapsed + dt);
            const blend = smootherstep(motion.elapsed / motion.seconds);
            let value;
            if (motion.kind === 'orbit') {
                // Around the line along x of the palm through `about`.
                const c = Math.cos(motion.by * blend);
                const s = Math.sin(motion.by * blend);
                const y = motion.from[1] - motion.about[0];
                const z = motion.from[2] - motion.about[1];
                value = [motion.from[0], motion.about[0] + c * y - s * z, motion.about[1] + s * y + c * z];
                if (motion.axis) {
                    command.press.axis = [motion.axis[0], c * motion.axis[1] - s * motion.axis[2], s * motion.axis[1] + c * motion.axis[2]];
                }
            } else {
                value = motion.from.map(function (from, k) { return from + (motion.to[k] - from) * blend; });
            }
            if (motion.kind === 'angles') {
                command.angles = value;
            } else {
                command.target = value;
            }
            if (motion.elapsed >= motion.seconds) {
                finger.motion = null;
            }
        }
        if (command.mode === 'tip' && command.press) {
            const press = command.press;
            if (press.left > 0) {
                // The target goes on toward where the finger presses to.
                const by = Math.min(press.left, PRESS.speed * dt);
                command.target = K.add(command.target, press.axis, by);
                press.left -= by;
            }
            if (press.ramp) {
                press.ramp.elapsed = Math.min(press.ramp.seconds, press.ramp.elapsed + dt);
                press.force = press.ramp.from + (press.ramp.to - press.ramp.from) * press.ramp.elapsed / press.ramp.seconds;
                if (press.ramp.elapsed >= press.ramp.seconds) {
                    press.ramp = null;
                }
            }
        }
    });
    if (skill && skill.op === 'wrap' && step && step.op === 'wrap') {
        const moving = Object.keys(step.fingers).some(function (name) {
            return fingerByName(name).rates.some(function (rate) { return Math.abs(rate) > STALL.rate; });
        });
        skill.still = moving ? 0 : skill.still + dt;
    }
    if (hand.wristMotion) {
        const motion = hand.wristMotion;
        motion.elapsed = Math.min(motion.seconds, motion.elapsed + dt);
        const blend = smootherstep(motion.elapsed / motion.seconds);
        hand.wristTarget = motion.from.map(function (from, k) { return from + (motion.to[k] - from) * blend; });
        if (motion.elapsed >= motion.seconds) {
            hand.wristMotion = null;
        }
    }
    if (stand.motion) {
        const motion = stand.motion;
        motion.elapsed = Math.min(motion.seconds, motion.elapsed + dt);
        stand.down = motion.from + (motion.to - motion.from) * smootherstep(motion.elapsed / motion.seconds);
        if (motion.elapsed >= motion.seconds) {
            stand.motion = null;
        }
    }
}

// One step of the controller, before each step of Havok.
function control(dt) {
    readJoints(dt);
    if (autoDemo && task.state === 'IDLE' && physicsTicks * TIME_STEP >= DEMO_START_SECONDS) {
        runProgram();
    }
    task.update(dt);
    advance(dt);
    // Gravity as the palm has it: the hand knows the angles of its wrist.
    const palm = HandModel.palmRotation(hand.wristAngles[0], hand.wristAngles[1]);
    const g = HandModel.toPalm(palm, [0, -G, 0]);
    hand.fingers.forEach(function (finger) {
        finger.result = FingerController.torques(finger.model, finger.q, finger.rates, finger.command, g);
        const motor = finger.command.mode === 'motor';
        finger.joints.forEach(function (joint, k) {
            applyTorque(joint, finger.result.torques[k], dt);
            // A finger that wraps is closed by the motors of its joints: each
            // goes toward its angle at the speed of the step, with no more
            // than its torque of the step.
            const A = BABYLON.PhysicsConstraintAxis;
            const force = motor ? finger.command.limit[k] : 0;
            if (joint.motorForce !== force) {
                joint.constraint.setAxisMotorMaxForce(A.ANGULAR_X, force);
                joint.motorForce = force;
            }
            if (motor) {
                joint.constraint.setAxisMotorTarget(A.ANGULAR_X,
                    BABYLON.Scalar.Clamp(WRIST_GAIN * (finger.command.angles[k] - finger.q[k]), -finger.command.speed, finger.command.speed));
            }
        });
        const press = finger.command.press;
        if (press) {
            press.held = finger.result.pressing ? press.held + dt : 0;
        }
        stats.fastest = Math.max(stats.fastest, Math.max.apply(null, finger.rates.map(Math.abs)));
    });
    hand.wrist.forEach(function (joint, k) {
        joint.constraint.setAxisMotorTarget(BABYLON.PhysicsConstraintAxis.ANGULAR_X,
            BABYLON.Scalar.Clamp(WRIST_GAIN * (hand.wristTarget[k] - hand.wristAngles[k]), -WRIST_MAX_SPEED, WRIST_MAX_SPEED));
    });
    stand.aggregate.body.setTargetTransform(new BABYLON.Vector3(stand.mesh.position.x, stand.top - stand.down - stand.height / 2, stand.mesh.position.z),
        BABYLON.Quaternion.Identity());
    // What the thing does in the hand, as Havok has it.
    const moved = movedInHand();
    stats.slip = Math.max(stats.slip, moved.distance);
    // How far the thing has turned about its own axis since the program
    // began (rad), step by step, so that it counts whole turns.
    const rotation = thing.mesh.rotationQuaternion;
    if (stats.lastSpin) {
        const step = stats.lastSpin.conjugate().multiply(rotation);
        let angle = 2 * Math.atan2(step.y, step.w);
        if (angle > Math.PI) {
            angle -= 2 * Math.PI;
        } else if (angle < -Math.PI) {
            angle += 2 * Math.PI;
        }
        stats.spin += angle;
    }
    stats.lastSpin = rotation.clone();
    // How far the fingers say that the roller has turned (rad), from their
    // own joints: see `rolled` in grasp_programs.js.
    if (task.step && task.step.op === 'orbit') {
        const about = task.step.about;
        const say = ['index', 'middle', 'ring'].map(function (name) {
            const finger = fingerByName(name);
            const tip = K.tip(finger.model, finger.q);
            return [Math.atan2(tip[2] - about[1], tip[1] - about[0]), finger.q[1] + finger.q[2] + finger.q[3], finger.model.radius / thing.object.radius];
        });
        if (stats.lastSay) {
            let total = 0;
            say.forEach(function (now, k) {
                total += (1 + now[2]) * (now[0] - stats.lastSay[k][0]) - now[2] * (now[1] - stats.lastSay[k][1]);
            });
            stats.expected += total / say.length;
        }
        stats.lastSay = say;
    } else {
        stats.lastSay = null;
    }
    if (stats.slipForce === null && moved.drop > SLIP) {
        stats.slipForce = pressForce();
    }
    if (stats.lostForce === null && moved.drop > LOST) {
        stats.lostForce = pressForce();
    }
    if (autoDemo && task.done) {
        demoWait += dt;
        if (demoWait > DEMO_PAUSE_SECONDS && !resetPending) {
            // The next stage needs a new scene, which cannot be made in the
            // middle of a step.
            resetPending = true;
            setTimeout(nextStage, 0);
        }
    }
    physicsTicks++;
}

function nextStage() {
    if (!resetPending) {
        return;
    }
    const index = SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    scenario = SCENARIOS[(index + 1) % SCENARIOS.length].key;
    manual = { force: 0, mass: 0, friction: 0 };
    resetSimulation(true);
}

// What is drawn to show the task. None of it is a body of Havok.
function createDisplay(currentScene) {
    const targetMaterial = unlit('target-material', '#e11d48', currentScene);
    const targets = hand.fingers.map(function (finger) {
        const mesh = BABYLON.MeshBuilder.CreateSphere(finger.model.name + '-target', { diameter: 5 * U, segments: 8 }, currentScene);
        mesh.material = targetMaterial;
        mesh.isPickable = false;
        mesh.renderingGroupId = 1;
        mesh.setEnabled(false);
        return mesh;
    });
    return { targets: targets };
}

function updateDisplay() {
    const palm = hand.palm.rotationQuaternion;
    hand.fingers.forEach(function (finger, i) {
        const mesh = display.targets[i];
        const shown = finger.command.mode === 'tip' && !(finger.command.press && finger.command.press.left === 0);
        mesh.setEnabled(shown);
        if (shown) {
            mesh.position.copyFrom(hand.palm.position.add(rotate(toVector(finger.command.target), palm)));
        }
    });
}

// The two lines of numbers over the picture: what this stage is about.
function hudRows(moved, forces) {
    const held = stats.reference ? (moved.distance * 1000).toFixed(1) + ' mm' : '--';
    const wrist = (Math.round(hand.wristAngles[0] / DEG) || 0) + ' deg';
    if (scenario === 'power') {
        return [['The wrist has turned', wrist], ['The can has moved in the hand', held]];
    }
    if (scenario === 'pinch') {
        return [['The index presses with', forces.index !== undefined ? forces.index.toFixed(1) + ' N' : '--'], ['The cube has moved in the hand', held]];
    }
    if (scenario === 'tripod') {
        return [['The wrist has turned', wrist], ['The ball has turned in the hand', stats.reference ? moved.turned.toFixed(0) + ' deg' : '--']];
    }
    if (scenario === 'limit') {
        const press = pressForce();
        return [
            stats.lostForce !== null ? ['The cube was lost at', stats.lostForce.toFixed(2) + ' N'] : ['Two fingers press with', press === null ? '--' : press.toFixed(2) + ' N'],
            ['Friction needs', leastForce().toFixed(2) + ' N']
        ];
    }
    return [['The roller has turned', (Math.round(stats.spin / DEG) || 0) + ' deg'], ['The fingers say', (Math.round(stats.expected / DEG) || 0) + ' deg']];
}

function updateReadouts() {
    updateDisplay();
    const text = function (id, value) {
        document.getElementById(id).textContent = value;
    };
    const moved = movedInHand();
    const forces = tipForces();
    const stage = SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    text('demo-stage', autoDemo ? scenarioSettings().label : 'Auto Demo is off: choose a grasp and run it.');
    text('program-step', task.step ? (task.index + 1) + ' / ' + task.program.length + ': ' + task.step.label
        : task.state === 'DONE' ? 'done' : task.state === 'FAILED' ? 'failed' : '--');
    text('result', task.state === 'FAILED' ? 'FAILED: ' + task.failure
        : task.state === 'DONE' ? 'Done in ' + task.seconds.toFixed(1) + ' s' : task.busy ? 'running' : '--');
    text('counts', runs.done + ' / ' + runs.failed);
    text('forces', Object.keys(forces).length ? Object.keys(forces).map(function (name) { return name + ' ' + forces[name].toFixed(2); }).join(', ') + ' N' : '--');
    text('moved', stats.reference ? (moved.distance * 1000).toFixed(2) + ' mm, ' + moved.turned.toFixed(1) + ' deg' : '--');
    text('wrist', (hand.wristAngles[0] / DEG).toFixed(1) + ' / ' + (hand.wristAngles[1] / DEG).toFixed(1) + ' deg');
    text('hud-stage', autoDemo ? 'Stage ' + (stage + 1) + ' of ' + SCENARIOS.length + ': ' + scenarioSettings().name : scenarioSettings().name);
    text('hud-say', task.state === 'FAILED' ? 'Failed: ' + task.failure + '.' : scenarioSettings().say);
    const rows = hudRows(moved, forces);
    text('hud-first-label', rows[0][0]);
    text('hud-force', rows[0][1]);
    text('hud-second-label', rows[1][0]);
    text('hud-moved', rows[1][1]);
    text('spin', (stats.spin / DEG).toFixed(1) + ' / ' + (stats.expected / DEG).toFixed(1) + ' deg');
    text('least', scenario === 'limit' ? leastForce().toFixed(2) + ' N / ' + (stats.lostForce !== null ? stats.lostForce.toFixed(2) + ' N' : '--') : '--');
    text('time', (physicsTicks * TIME_STEP).toFixed(1) + ' s');
    document.getElementById('run').disabled = autoDemo || task.busy;
}

function setDemo(enabled) {
    autoDemo = enabled;
    demoWait = 0;
    resetPending = false;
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
    control(TIME_STEP);
    const physics = scene.getPhysicsEngine();
    physics.getPhysicsPlugin().executeStep(TIME_STEP, physics.getBodies());
    updateReadouts();
}

// The bodies whose collision shapes are drawn.
function shapeBodies() {
    return hand.bodies.map(function (entry) { return entry.body; }).concat([ground.body, stand.aggregate.body, thing.body]);
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const body of shapeBodies()) {
        if (visible) {
            const mesh = physicsViewer.showBody(body);
            if (mesh && mesh.material) {
                mesh.material.alpha = SHAPE_ALPHA;
            }
        } else {
            physicsViewer.hideBody(body);
        }
    }
}

// A new scene. The Auto Demo keeps its count of programs from stage to stage,
// and whether the collision shapes are drawn.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
        shapesVisible = false;
    }
    physicsViewer.dispose();
    hand.constraints.forEach(function (constraint) { constraint.dispose(); });
    hand.bodies.forEach(function (entry) {
        const shape = entry.body.shape;
        entry.body.dispose();
        shape.dispose();
        entry.parts.forEach(function (part) { part.dispose(); });
    });
    ground.dispose();
    stand.aggregate.dispose();
    thing.aggregate.dispose();
    scene.dispose();
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
    scene = createScene();
    syncControls();
}

// The sliders show what the grasp is run with: what the stage has, until
// they are moved.
function showSliders(values) {
    const force = gripForce();
    const mass = manual.mass || P.objects[scenarioSettings().object].mass;
    document.getElementById('force').disabled = force === null;
    document.getElementById('force-value').textContent = force === null ? 'the fingers close until they stop' : force.toFixed(1) + ' N';
    document.getElementById('mass-value').textContent = (mass * 1000).toFixed(0) + ' g';
    document.getElementById('friction-value').textContent = fingerFriction().toFixed(2);
    if (values) {
        document.getElementById('force').value = force === null ? 0 : force;
        document.getElementById('mass').value = mass * 1000;
        document.getElementById('friction').value = fingerFriction();
    }
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    showSliders(true);
    document.getElementById('shapes').checked = shapesVisible;
    document.getElementById('pause').textContent = 'Pause';
    setDemo(autoDemo);
    setPhysicsShapes(shapesVisible);
    updateReadouts();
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
        manual = { force: 0, mass: 0, friction: 0 };
        resetSimulation();
    });
    // A slider that is moved turns the Auto Demo off, and the grasp is run
    // with what the sliders say.
    [['force', 1], ['mass', 0.001], ['friction', 1]].forEach(function (entry) {
        const input = document.getElementById(entry[0]);
        input.addEventListener('input', function () {
            manual[entry[0]] = Number(input.value) * entry[1];
            showSliders(false);
        });
        input.addEventListener('change', function () {
            autoDemo = false;
            resetSimulation(true);
        });
    });
    document.getElementById('run').addEventListener('click', function () {
        if (task.state !== 'IDLE') {
            resetSimulation();
        }
        runProgram();
    });
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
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
        scenario = SCENARIOS[0].key;
        manual = { force: 0, mass: 0, friction: 0 };
        resetSimulation();
    });
    syncControls();
}

async function init() {
    engine = await createEngine();
    engine.renderEvenInBackground = false;
    havok = await HavokPhysics({ locateFile: RoboticsCdn.havokFile });
    scene = createScene();
    setupControls();
    document.getElementById('controls').disabled = false;
    engine.runRenderLoop(function () { scene.render(); });
    new ResizeObserver(function () { engine.resize(); }).observe(canvas);
    window.addEventListener('resize', function () { engine.resize(); });
}

init().catch(reportError);
