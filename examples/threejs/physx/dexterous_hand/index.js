import { THREE, DEG, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage, ShapeViewer,
    material, syncObject, disposeObject, objectCount, leftHandedView, setMassFrame, setMassProperties, bodyPose,
    pointFromLeftHanded, rotationFromLeftHanded, axisFromLeftHanded } from '../physx-common.js';

// PhysX and the controller of the fingers step 960 times a second: the hand
// is small and light, and its fingers are driven by torques.
const TIME_STEP = 1 / 960;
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
// Who collides with whom: the floor and the stand, the palm, what the hand
// holds, and for every finger its knuckle with the first link and its two
// outer links.
const GROUP = { world: 1, palm: 2, thing: 4, inner: 8, outer: 256 };
const ALL_FINGERS = 0x1ff8;
const RATE = { steps: 2 };
// The pad of a fingertip is the round end of the last link, drawn out by this
// much to either side, across the finger: a short capsule, as in the
// Babylon.js sample, where a ball let what the fingers held creep and the
// roller lean. PhysX does not need it: with balls the cube of stage 2 moved
// 0.00 mm, stage 4 lost it at 0.149 N (here 0.162 N), and the roller leaned
// by 2.2 degrees at most (here 3.6). The hand keeps the shape that it has.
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
// The hand is one articulation of PhysX, and the solver iterations of it and
// of what it holds (position, velocity), as in the Cube Solver Hand. With 8
// and 2 the fingers that wrapped the can of stage 1 did not come to rest,
// and with 4 and 1 the can moved 2.6 mm in the hand (here 0.01 mm).
const SOLVER_ITERATIONS = [32, 8];
// PhysX makes contacts within the sum of the contact offsets of two shapes,
// 2 cm each by default: that is more than a finger is thick.
const CONTACT_OFFSET = 2 * U;
// A velocity motor of PhysX: a drive with this damping and no stiffness.
const MOTOR_DAMPING = 1e7;
// The pads of neighbouring fingers overlap by 0.7 and 1.2 mm in the pose
// that the hand is made in, as in the Babylon.js sample. PhysX pushes
// bodies apart at any speed by default, and that kicked a joint to 58 rad/s
// in the first step; Havok took them apart at 6 rad/s. The links leave an
// overlap at no more than this speed (m/s).
const DEPENETRATION_SPEED = 0.05;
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

const canvas = document.getElementById('c');
let stage;
let world;
let group;
let viewer;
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
let running = false;
let lastFrame = null;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    stopLoop();
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

// The kinematics, the tasks and the numbers of the panel are those of the
// Babylon.js sample, in its left-handed frame (left-handed-math.js). Only
// what meets three.js and PhysX is mirrored.
function rotate(vector, quaternion) {
    const result = new LeftHanded.Vector3();
    vector.rotateByQuaternionToRef(quaternion, result);
    return result;
}

function toVector(point) {
    return new LeftHanded.Vector3(point[0], point[1], point[2]);
}

// A rotation as nine numbers row by row, as a left-handed quaternion.
function toQuaternion(r) {
    const q = new THREE.Quaternion().setFromRotationMatrix(new THREE.Matrix4().set(
        r[0], r[1], r[2], 0, r[3], r[4], r[5], 0, r[6], r[7], r[8], 0, 0, 0, 0, 1));
    return new LeftHanded.Quaternion(q.x, q.y, q.z, q.w);
}

// A point of the palm in the scene, for the rotation r of the palm.
function sceneAt(r, point) {
    const v = HandModel.toScene(r, point);
    return new LeftHanded.Vector3(WRIST_AT[0] + v[0], WRIST_AT[1] + v[1], WRIST_AT[2] + v[2]);
}

// A direction of the palm in the scene, for the rotation r of the palm.
function sceneVector(r, v) {
    return toVector(HandModel.toScene(r, v));
}

// A point in the frame of a body, mirrored as the body is.
function localPoint(point) {
    return pointFromLeftHanded(toVector(point));
}

function scenarioSettings() {
    return SCENARIOS.find(function (entry) { return entry.key === scenario; });
}

// The friction of the hand and of what it holds. PhysX takes the smaller of
// the two where two things touch (the materials of physx-common.js), so both
// have it.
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

// The frame of a joint in the scene: X along `x`, and Y as near to `y` as a
// right angle to X allows.
function basis(x, y) {
    const first = x.clone().normalize();
    const second = y.clone().addScaledVector(first, -y.dot(first)).normalize();
    return new THREE.Quaternion().setFromRotationMatrix(
        new THREE.Matrix4().makeBasis(first, second, first.clone().cross(second)));
}

// The frames of a hinge in its two links: through `pivot`, with their X axis
// along `axis` (both in the scene, at the build pose). The child was built
// turned by `build` (rad) about the axis from where the joint angle is 0, so
// the joint position of PhysX is the joint angle of the Babylon.js sample.
function hingeFrames(parent, child, pivot, axis, build) {
    const frame = basis(axis, Math.abs(axis.y) < 0.9 ? new THREE.Vector3(0, 1, 0) : new THREE.Vector3(1, 0, 0));
    const local = function (link, rotation) {
        const inverse = link.rotation.clone().invert();
        return { position: pivot.clone().sub(link.position).applyQuaternion(inverse), rotation: inverse.multiply(rotation) };
    };
    const back = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -build);
    return { parent: local(parent, frame.clone().multiply(back)), child: local(child, frame) };
}

// The hand with the wrist at `wristAngles` and every finger at its angles
// of `fingerAngles`: one articulation of PhysX whose fixed root is the
// forearm, with the link of the wrist, the palm, and for every finger its
// knuckle and its three links. The links have no damping of their own.
function createHand(wristAngles, fingerAngles) {
    const PhysX = world.PhysX;
    const articulation = new Articulation(world, SOLVER_ITERATIONS);
    const revolute = PhysX.PxArticulationJointTypeEnum.eREVOLUTE;
    const twistAxis = PhysX.PxArticulationAxisEnum.eTWIST;
    const constraints = [];
    const bodies = [];
    const meshes = [];
    const keep = function (body, mesh, name) {
        mesh.castShadow = true;
        group.add(mesh);
        meshes.push({ body: body, mesh: mesh });
        const entry = { name: name, body: body, mesh: mesh };
        bodies.push(entry);
        return entry;
    };
    // A link at a left-handed pose of the Babylon.js sample.
    const link = function (name, parent, position, rotation, mass, shapes) {
        return articulation.addLink(name, parent, pointFromLeftHanded(position), rotationFromLeftHanded(rotation), mass,
            shapes, [0, 0]);
    };
    const shape = function (spec, friction, membership, collide) {
        return Object.assign(spec, { friction: friction, group: membership, mask: collide, contactOffset: CONTACT_OFFSET });
    };
    const boxGeometry = function (box) {
        const center = localPoint(box.center);
        return new THREE.BoxGeometry(box.size[0], box.size[1], box.size[2]).translate(center.x, center.y, center.z);
    };
    const boxShape = function (box, friction, membership, collide) {
        return shape({ type: 'box', size: box.size, offset: localPoint(box.center) }, friction, membership, collide);
    };
    // A hinge about `axis` (left-handed, in the scene) through `pivot`. Its
    // motor is a velocity drive of PhysX with the torque limit `effort`.
    const hinge = function (parent, child, pivot, axis, limits, effort, build) {
        const frames = hingeFrames(parent, child, pointFromLeftHanded(pivot), axisFromLeftHanded(axis).normalize(), build);
        const record = articulation.framedJoint(child, revolute, twistAxis, frames.parent, frames.child,
            limits[0], limits[1], effort, build);
        const joint = { record: record, parent: parent, child: child, limits: limits, torque: 0, motorForce: effort };
        constraints.push(joint);
        return joint;
    };
    const rPalm = HandModel.palmRotation(wristAngles[0], wristAngles[1]);
    const rLink = HandModel.palmRotation(wristAngles[0], 0);
    const wristMask = GROUP.world | GROUP.thing;

    const forearm = link('forearm', null, toVector(WRIST_AT), toQuaternion(HandModel.mount), 1,
        [boxShape(HandModel.forearm, 0.5, GROUP.palm, wristMask)]);
    keep(forearm, new THREE.Mesh(boxGeometry(HandModel.forearm), material('#5f6b7a')), 'forearm');
    // The link of the wrist has the moments of inertia of its box. The
    // Babylon.js sample gives it 10 times as much, because a joint of Havok
    // gave way under the weight of the hand (hand_model.js); the joints of an
    // articulation do not. With the inertia of the box the wrist stood at
    // -89.87 degrees for -90 in stage 1, with 10 times as much at -89.86.
    const wristLink = link('wrist-link', forearm, toVector(WRIST_AT), toQuaternion(rLink), HandModel.wristLink.mass,
        [boxShape(HandModel.wristLink, 0.5, GROUP.palm, wristMask)]);
    keep(wristLink, new THREE.Mesh(boxGeometry(HandModel.wristLink), material('#3d4a5c')), 'wrist-link');
    const palm = link('palm', wristLink, sceneAt(rPalm, [0, 0, 0]), toQuaternion(rPalm), HandModel.palm.mass,
        [boxShape(HandModel.palm, fingerFriction(), GROUP.palm, wristMask | (ALL_FINGERS & ~0xf8))]);
    keep(palm, new THREE.Mesh(boxGeometry(HandModel.palm), material('#dfe5ec')), 'palm');

    const wrist = [
        hinge(forearm, wristLink, toVector(WRIST_AT), sceneVector(HandModel.mount, [0, 1, 0]), HandModel.wrist.limits[0],
            HandModel.wrist.torque, wristAngles[0]),
        hinge(wristLink, palm, toVector(WRIST_AT), sceneVector(rLink, [1, 0, 0]), HandModel.wrist.limits[1],
            HandModel.wrist.torque, wristAngles[1])
    ];

    const padMaterial = material('#2f3b4c');
    const linkMaterial = material('#c3ccd8');
    const knuckleMaterial = material('#3d4a5c');
    const fingers = HandModel.fingers.map(function (finger, i) {
        const q = fingerAngles[i];
        const f = K.frame(finger, q);
        const own = (GROUP.inner << i) | (GROUP.outer << i);
        const others = ALL_FINGERS & ~own;
        const innerMask = GROUP.world | GROUP.thing | others;
        const outerMask = innerMask | GROUP.palm;
        const radius = finger.radius;
        // The knuckle: a ball that turns with joint 0.
        const rKnuckle = HandModel.multiply(rPalm, [f.bend[0], f.forward[0], finger.Z[0], f.bend[1], f.forward[1], finger.Z[1], f.bend[2], f.forward[2], finger.Z[2]]);
        const knuckle = link(finger.name + '-knuckle', palm, sceneAt(rPalm, finger.base), toQuaternion(rKnuckle), null,
            [shape({ type: 'sphere', radius: radius }, fingerFriction(), GROUP.inner << i, innerMask)]);
        // The knuckle has the moment of inertia of hand_model.js, 30 times
        // that of its ball, which the Babylon.js sample gives it because a
        // joint of Havok is only as stiff as its lighter body. The joints of
        // an articulation are stiff with any inertia (with that of the ball
        // stage 1 went as well), but the controller of the fingers takes this
        // inertia into the mass matrix of joint 0, and the body is what the
        // model says.
        const turning = finger.knuckleInertia;
        setMassFrame(knuckle, finger.masses[0], new THREE.Vector3(), new THREE.Quaternion(),
            new THREE.Vector3(turning, turning, turning));
        keep(knuckle, new THREE.Mesh(new THREE.SphereGeometry(radius, 24, 16), knuckleMaterial), finger.name + '-knuckle');
        const links = [];
        [0, 1, 2].forEach(function (k) {
            const length = finger.lengths[k];
            const along = f.along[k];
            const pad = f.pad[k];
            const membership = (k === 0 ? GROUP.inner : GROUP.outer) << i;
            const collide = k === 0 ? innerMask : outerMask;
            let shapes;
            if (k === 2) {
                // The last link is two shapes: the rod up to its round end,
                // and the pad of the fingertip, which is that round end
                // drawn out by PAD to either side. See PAD.
                const rod = length - radius;
                shapes = [
                    shape({ type: 'capsule', radius: radius, height: rod, offset: new THREE.Vector3(0, rod / 2, 0) },
                        fingerFriction(), membership, collide),
                    shape({ type: 'capsule', radius: radius, height: 2 * PAD, offset: new THREE.Vector3(0, length, 0),
                        rotation: new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), -Math.PI / 2) },
                    fingerFriction(), membership, collide)
                ];
            } else {
                shapes = [shape({ type: 'capsule', radius: radius, height: length, offset: new THREE.Vector3(0, length / 2, 0) },
                    fingerFriction(), membership, collide)];
            }
            const body = link(finger.name + '-link-' + (k + 1), k === 0 ? knuckle : links[k - 1].body, sceneAt(rPalm, f.joints[k]),
                toQuaternion(HandModel.multiply(rPalm, [f.bend[0], along[0], pad[0], f.bend[1], along[1], pad[1], f.bend[2], along[2], pad[2]])),
                null, shapes);
            const inertia = K.capsule(finger.masses[k + 1], length, radius);
            setMassFrame(body, finger.masses[k + 1], new THREE.Vector3(0, length / 2, 0), new THREE.Quaternion(),
                new THREE.Vector3(inertia.across, inertia.axial, inertia.across));
            // A link is a rod with round ends, and so is its collision
            // shape. It is drawn as a tube, with one ball at each joint and
            // one at the tip: two links that each drew their round ends
            // would draw the same ball twice at a joint.
            const mesh = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, length, 24, 1, true).translate(0, length / 2, 0),
                k === 2 ? padMaterial : linkMaterial);
            if (k > 0) {
                const ball = new THREE.Mesh(new THREE.SphereGeometry(radius, 24, 16), knuckleMaterial);
                ball.castShadow = true;
                mesh.add(ball);
            }
            if (k === 2) {
                const tip = new THREE.Mesh(new THREE.CapsuleGeometry(radius, 2 * PAD, 8, 24).rotateZ(Math.PI / 2), padMaterial);
                tip.position.y = length;
                tip.castShadow = true;
                mesh.add(tip);
            }
            links.push(keep(body, mesh, finger.name + '-link-' + (k + 1)));
        });
        const joints = [
            hinge(palm, knuckle, sceneAt(rPalm, finger.base), sceneVector(rPalm, f.turn), finger.limits[0], 0, q[0]),
            hinge(knuckle, links[0].body, sceneAt(rPalm, finger.base), sceneVector(rPalm, f.bend), finger.limits[1], 0, q[1]),
            hinge(links[0].body, links[1].body, sceneAt(rPalm, f.joints[1]), sceneVector(rPalm, f.bend), finger.limits[2], 0, q[2]),
            hinge(links[1].body, links[2].body, sceneAt(rPalm, f.joints[2]), sceneVector(rPalm, f.bend), finger.limits[3], 0, q[3])
        ];
        // The motor of every joint is off unless the finger wraps.
        joints.forEach(function (joint) { setMotor(joint, 0); });
        // The knuckle is the cross of a joint with two axes, and it is very
        // light. The motors of both axes sit in the palm and turn the first
        // link: the torque of joint 0 and of joint 1 is put on that link and
        // taken from the palm, and the knuckle only guides.
        joints[0].driven = links[0].body;
        joints[0].carrier = palm;
        joints[1].driven = links[0].body;
        joints[1].carrier = palm;
        return {
            model: finger, knuckle: leftHandedView(knuckle), links: links.map(function (entry) { return leftHandedView(entry.body); }),
            joints: joints,
            command: { mode: 'joints', angles: q.slice() }, motion: null, q: q.slice(), rates: [0, 0, 0, 0], result: null
        };
    });
    for (const body of articulation.links) {
        body.actor.setMaxDepenetrationVelocity(DEPENETRATION_SPEED);
    }
    articulation.finish();
    // PhysX has put every link where the joint positions put it. A link that
    // is not where it was built has a joint with the wrong frames or sign.
    for (const body of articulation.links) {
        const pose = bodyPose(body);
        if (pose.position.distanceTo(body.position) > 1e-6 || pose.rotation.angleTo(body.rotation) > 1e-4) {
            throw new Error('The joint of ' + body.name + ' does not fit the pose of its link.');
        }
    }
    return {
        articulation: articulation, bodies: bodies, meshes: meshes, constraints: constraints,
        forearm: leftHandedView(forearm), wristLink: leftHandedView(wristLink), palm: leftHandedView(palm), palmBody: palm,
        wrist: wrist, fingers: fingers,
        wristTarget: wristAngles.slice(), wristMotion: null, wristAngles: wristAngles.slice(),
        // One vector of PhysX for the torques of every step.
        torque: new PhysX.PxVec3(0, 0, 0), axis: new THREE.Vector3(), turn: new THREE.Quaternion()
    };
}

// The motor of a joint: a velocity drive with this torque limit (N m), or
// none at 0.
function setMotor(joint, force) {
    joint.record.drive.damping = force > 0 ? MOTOR_DAMPING : 0;
    Articulation.setTorque(joint.record, force);
    joint.motorForce = force;
}

// What the hand holds, on its stand.
function createThing() {
    const object = P.objects[scenarioSettings().object];
    const mass = manual.mass || object.mass;
    const friction = fingerFriction();
    const center = sceneAt(HandModel.mount, object.at);
    const surface = { friction: friction, group: GROUP.thing, mask: GROUP.world | GROUP.palm | GROUP.thing | ALL_FINGERS,
        contactOffset: CONTACT_OFFSET };
    const marker = material('#1f2937');
    let mesh;
    let spec;
    if (object.shape === 'prism') {
        // A prism of 16 sides. Without `exact` the cooking of PhysX would
        // merge its sides, which bulge by less than its plane tolerance.
        spec = { type: 'cylinder', radius: object.radius, height: object.length, segments: 16, exact: true };
        const look = material(object.radius > 0.02 ? '#d97706' : '#0f766e');
        look.flatShading = true;
        mesh = new THREE.Mesh(new THREE.CylinderGeometry(object.radius, object.radius, object.length, 16), look);
        // A line along it shows how it has turned. It is drawn only.
        const stripe = new THREE.Mesh(new THREE.BoxGeometry(object.radius * 0.3, object.length * 1.004, object.radius * 0.1), marker);
        stripe.position.copy(localPoint([0, 0, -object.radius * 0.97]));
        mesh.add(stripe);
    } else if (object.shape === 'box') {
        spec = { type: 'box', size: [object.size, object.size, object.size] };
        mesh = new THREE.Mesh(new THREE.BoxGeometry(object.size, object.size, object.size), material('#2563eb'));
    } else {
        spec = { type: 'sphere', radius: object.radius };
        mesh = new THREE.Mesh(new THREE.SphereGeometry(object.radius, 32, 24), material('#dc2626'));
        const band = new THREE.Mesh(new THREE.TorusGeometry(object.radius, object.radius * 0.04, 12, 32).rotateX(Math.PI / 2), marker);
        mesh.add(band);
    }
    mesh.castShadow = true;
    group.add(mesh);
    const body = world.addDynamic('thing', pointFromLeftHanded(center), new THREE.Quaternion(), mass,
        [Object.assign(spec, surface)], [0, 0]);
    if (object.shape === 'prism') {
        const d = 4 * object.radius * object.radius;
        const h = object.length * object.length;
        setMassProperties(body, mass, new THREE.Vector3((3 * d / 4 + h) / 12, d / 8, (3 * d / 4 + h) / 12).multiplyScalar(mass));
    }
    body.actor.setSolverIterationCounts(SOLVER_ITERATIONS[0], SOLVER_ITERATIONS[1]);

    // The stand: a pillar that goes down into the floor. It is a kinematic
    // body of PhysX, sent to where it has to be before every step.
    const top = center.y - P.halfHeight(object);
    const height = 0.5;
    const pillar = new THREE.Mesh(new THREE.BoxGeometry(object.stand, height, object.stand), material('#7b8798'));
    pillar.castShadow = true;
    group.add(pillar);
    const at = pointFromLeftHanded(new LeftHanded.Vector3(center.x, top - height / 2, center.z));
    const standBody = world.addDynamic('stand', at, new THREE.Quaternion(), 1,
        [{ type: 'box', size: [object.stand, height, object.stand], friction: STAND_FRICTION, group: GROUP.world,
            mask: GROUP.palm | GROUP.thing | ALL_FINGERS, contactOffset: CONTACT_OFFSET }], [0, 0]);
    standBody.actor.setRigidBodyFlag(world.PhysX.PxRigidBodyFlagEnum.eKINEMATIC, true);
    stand = { mesh: pillar, body: standBody, x: at.x, z: at.z, top: top, height: height, down: 0, motion: null };
    return { object: object, mesh: mesh, body: body, view: leftHandedView(body), mass: mass, friction: friction, start: center.clone() };
}

// Sends the stand to where it has to be at the end of the next step.
function moveStand() {
    const PhysX = world.PhysX;
    const p = new PhysX.PxVec3(stand.x, stand.top - stand.down - stand.height / 2, stand.z);
    const q = new PhysX.PxQuat(0, 0, 0, 1);
    const pose = new PhysX.PxTransform(p, q);
    stand.body.actor.setKinematicTarget(pose);
    PhysX.destroy(pose);
    PhysX.destroy(q);
    PhysX.destroy(p);
}

function freshStats() {
    return {
        marks: {}, reference: null, slip: 0, slipForce: null, lostForce: null, fastest: 0,
        spin: 0, lastSpin: null, expected: 0, lastSay: null, centred: 0
    };
}

// The world of this sample: that of physx-common.js, with the TGS solver of
// PhysX in place of PGS. With PGS a finger whose joint motors pushed it
// against the can never came to rest: the joints of a finger that lay on
// the can still shook at 0.2 rad/s, and one at 1.5 rad/s, with the finger
// standing still; the wrap of stage 1 failed. With TGS they are still.
function createWorld() {
    const result = new PhysicsWorld(-G, TIME_STEP);
    const PhysX = result.PhysX;
    const dispatcher = result.scene.getCpuDispatcher();
    result.scene.release();
    const description = new PhysX.PxSceneDesc(result.physics.getTolerancesScale());
    const gravity = new PhysX.PxVec3(0, -G, 0);
    description.gravity = gravity;
    description.cpuDispatcher = dispatcher;
    description.filterShader = PhysX.PxTopLevelFunctions.prototype.DefaultFilterShader();
    description.flags.raise(PhysX.PxSceneFlagEnum.eENABLE_FRICTION_EVERY_ITERATION);
    description.simulationEventCallback = result.eventCallback;
    description.solverType = PhysX.PxSolverTypeEnum.eTGS;
    result.scene = result.physics.createScene(description);
    PhysX.destroy(gravity);
    PhysX.destroy(description);
    return result;
}

function createScene() {
    // The world has the gravity of the hand model. PhysX does not slow down
    // bodies that move slowly in joints, so the weak gravity of the Babylon.js
    // sample, which every body took a million times over, is not needed.
    world = createWorld();
    group = new THREE.Group();
    stage.scene.add(group);
    // The floor of 4 m and its grid of 100 mm of the Babylon.js sample, in
    // place of those of the stage.
    const floor = new THREE.Mesh(new THREE.BoxGeometry(4000 * U, 100 * U, 4000 * U), material('#8c96a3'));
    floor.position.y = -50 * U;
    // Only the floor takes shadows: a body that took them was shaded by itself.
    floor.receiveShadow = true;
    group.add(floor);
    const points = [];
    for (let i = -10; i <= 10; i++) {
        points.push(i * 100 * U, 2 * U, -1000 * U, i * 100 * U, 2 * U, 1000 * U);
        points.push(-1000 * U, 2 * U, i * 100 * U, 1000 * U, 2 * U, i * 100 * U);
    }
    const gridGeometry = new THREE.BufferGeometry();
    gridGeometry.setAttribute('position', new THREE.Float32BufferAttribute(points, 3));
    group.add(new THREE.LineSegments(gridGeometry, new THREE.LineBasicMaterial({ color: new THREE.Color('#a3b1c2') })));
    ground = world.addStatic('ground', new THREE.Vector3(0, -50 * U, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [4000 * U, 100 * U, 4000 * U], friction: 0.8, group: GROUP.world,
            mask: GROUP.palm | GROUP.thing | ALL_FINGERS, contactOffset: CONTACT_OFFSET }]);

    skill = null;
    stats = freshStats();
    hand = createHand([0, 0], HandModel.fingers.map(function (finger) { return finger.open; }));
    thing = createThing();
    display = createDisplay();
    task = new GraspTask({ begin: beginStep, guard: guardStep, late: lateStep, finish: finishStep, trouble: stepTrouble,
        mark: markStep, ended: programEnded }, ['wrap', 'press']);
    viewer = new ShapeViewer(stage.scene);
    world.before.push(control);
}

// The angle of a joint (rad), as an encoder gives it: the joint position of
// the articulation.
function jointAngle(joint) {
    return joint.record.joint.getJointPosition(joint.record.axis);
}

// What the controller reads of the hand: the angles of its joints, and how
// fast they change, as the mean over the last RATE.steps steps, as in the
// Babylon.js sample.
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
// body before it the other way, for the next step. The axis of the joint is
// mirrored as every axis of rotation is: the torque of PhysX about it is the
// torque of the Babylon.js sample.
function applyTorque(joint, torque) {
    const PhysX = world.PhysX;
    const pose = joint.parent.actor.getGlobalPose();
    hand.turn.set(pose.q.x, pose.q.y, pose.q.z, pose.q.w);
    const axis = hand.axis.copy(joint.record.parentAxis).applyQuaternion(hand.turn).multiplyScalar(torque);
    const vector = hand.torque;
    vector.x = axis.x;
    vector.y = axis.y;
    vector.z = axis.z;
    (joint.driven || joint.child).actor.addTorque(vector, PhysX.PxForceModeEnum.eFORCE, true);
    vector.x = -axis.x;
    vector.y = -axis.y;
    vector.z = -axis.z;
    (joint.carrier || joint.parent).actor.addTorque(vector, PhysX.PxForceModeEnum.eFORCE, true);
    joint.torque = torque;
}

function smootherstep(value) {
    const x = clamp(value, 0, 1);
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

// Where the thing is in the hand, as PhysX has it: its centre in the frame
// of the palm, and its rotation there (left-handed, as in the Babylon.js
// sample).
function thingInHand() {
    const palmRotation = hand.palm.rotationQuaternion;
    const inverse = palmRotation.conjugate();
    return {
        position: rotate(thing.view.position.subtract(hand.palm.position), inverse),
        rotation: inverse.multiply(thing.view.rotationQuaternion)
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
        distance: LeftHanded.Vector3.Distance(now.position, stats.reference.position),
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
        height: thing.view.position.y,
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

// One step of the controller, before each step of PhysX.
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
            applyTorque(joint, finger.result.torques[k]);
            // A finger that wraps is closed by the motors of its joints: each
            // goes toward its angle at the speed of the step, with no more
            // than its torque of the step.
            const force = motor ? finger.command.limit[k] : 0;
            if (joint.motorForce !== force) {
                setMotor(joint, force);
            }
            if (motor) {
                Articulation.setVelocity(joint.record,
                    clamp(WRIST_GAIN * (finger.command.angles[k] - finger.q[k]), -finger.command.speed, finger.command.speed));
            }
        });
        const press = finger.command.press;
        if (press) {
            press.held = finger.result.pressing ? press.held + dt : 0;
        }
        stats.fastest = Math.max(stats.fastest, Math.max.apply(null, finger.rates.map(Math.abs)));
    });
    hand.wrist.forEach(function (joint, k) {
        Articulation.setVelocity(joint.record,
            clamp(WRIST_GAIN * (hand.wristTarget[k] - hand.wristAngles[k]), -WRIST_MAX_SPEED, WRIST_MAX_SPEED));
    });
    moveStand();
    // What the thing does in the hand, as PhysX has it.
    const moved = movedInHand();
    stats.slip = Math.max(stats.slip, moved.distance);
    // How far the thing has turned about its own axis since the program
    // began (rad), step by step, so that it counts whole turns.
    const rotation = thing.view.rotationQuaternion;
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

// What is drawn to show the task. None of it is a body of PhysX. The targets
// are drawn over everything, as in a rendering group of their own.
function createDisplay() {
    const targetMaterial = new THREE.MeshBasicMaterial({ color: new THREE.Color('#e11d48'), depthTest: false });
    const targets = hand.fingers.map(function () {
        const mesh = new THREE.Mesh(new THREE.SphereGeometry(2.5 * U, 8, 6), targetMaterial);
        mesh.renderOrder = 1;
        mesh.visible = false;
        group.add(mesh);
        return mesh;
    });
    return { targets: targets };
}

function updateDisplay() {
    const palm = hand.palm.rotationQuaternion;
    const palmAt = hand.palm.position;
    hand.fingers.forEach(function (finger, i) {
        const mesh = display.targets[i];
        const shown = finger.command.mode === 'tip' && !(finger.command.press && finger.command.press.left === 0);
        mesh.visible = shown;
        if (shown) {
            mesh.position.copy(pointFromLeftHanded(palmAt.add(rotate(toVector(finger.command.target), palm))));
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
    const stageIndex = SCENARIOS.findIndex(function (entry) { return entry.key === scenario; });
    text('demo-stage', autoDemo ? scenarioSettings().label : 'Auto Demo is off: choose a grasp and run it.');
    text('program-step', task.step ? (task.index + 1) + ' / ' + task.program.length + ': ' + task.step.label
        : task.state === 'DONE' ? 'done' : task.state === 'FAILED' ? 'failed' : '--');
    text('result', task.state === 'FAILED' ? 'FAILED: ' + task.failure
        : task.state === 'DONE' ? 'Done in ' + task.seconds.toFixed(1) + ' s' : task.busy ? 'running' : '--');
    text('counts', runs.done + ' / ' + runs.failed);
    text('forces', Object.keys(forces).length ? Object.keys(forces).map(function (name) { return name + ' ' + forces[name].toFixed(2); }).join(', ') + ' N' : '--');
    text('moved', stats.reference ? (moved.distance * 1000).toFixed(2) + ' mm, ' + moved.turned.toFixed(1) + ' deg' : '--');
    text('wrist', (hand.wristAngles[0] / DEG).toFixed(1) + ' / ' + (hand.wristAngles[1] / DEG).toFixed(1) + ' deg');
    text('hud-stage', autoDemo ? 'Stage ' + (stageIndex + 1) + ' of ' + SCENARIOS.length + ': ' + scenarioSettings().name : scenarioSettings().name);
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

// The bodies whose collision shapes are drawn.
function shapeBodies() {
    return hand.bodies.map(function (entry) { return entry.body; }).concat([ground, stand.body, thing.body]);
}

function setPhysicsShapes(visible) {
    shapesVisible = visible;
    for (const body of shapeBodies()) {
        if (visible) {
            viewer.show(body);
        } else {
            viewer.hide(body);
        }
    }
}

function draw() {
    for (const entry of hand.meshes) {
        syncObject(entry.body.actor, entry.mesh);
    }
    syncObject(thing.body.actor, thing.mesh);
    syncObject(stand.body.actor, stand.mesh);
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

// A new scene. The Auto Demo keeps its count of programs from stage to stage,
// and whether the collision shapes are drawn.
function resetSimulation(keepRuns) {
    if (keepRuns !== true) {
        runs = { done: 0, failed: 0 };
        shapesVisible = false;
    }
    viewer.dispose();
    stage.scene.remove(group);
    disposeObject(group);
    world.PhysX.destroy(hand.torque);
    world.release();
    physicsTicks = 0;
    paused = false;
    demoWait = 0;
    resetPending = false;
    createScene();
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
    draw();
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

// The state and functions that tests/threejs-physx/dexterous_hand.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    DEG: DEG,
    G: G,
    U: U,
    K: K,
    P: P,
    SCENARIOS: SCENARIOS,
    get stage() { return stage; },
    get world() { return world; },
    get viewer() { return viewer; },
    get hand() { return hand; },
    get thing() { return thing; },
    get stand() { return stand; },
    get ground() { return ground; },
    get task() { return task; },
    get stats() { return stats; },
    get runs() { return runs; },
    get autoDemo() { return autoDemo; },
    get paused() { return paused; },
    get physicsTicks() { return physicsTicks; },
    get shapesVisible() { return shapesVisible; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get manual() { return manual; },
    set manual(value) { manual = value; },
    rotate: rotate,
    leastForce: leastForce,
    gripForce: gripForce,
    thingInHand: thingInHand,
    movedInHand: movedInHand,
    runProgram: runProgram,
    setDemo: setDemo,
    setPaused: setPaused,
    setPhysicsShapes: setPhysicsShapes,
    shapeBodies: shapeBodies,
    resetSimulation: resetSimulation,
    updateReadouts: updateReadouts,
    startLoop: startLoop,
    stopLoop: stopLoop,
    advanceFrame: function (milliseconds) { world.advance(milliseconds); },
    draw: draw,
    // PhysX shapes, joints and articulations, bodies with a shape to draw,
    // three.js meshes and lines, and wireframes.
    counts: function () {
        return [shapeCount(), world.scene.getNbConstraints(), world.scene.getNbArticulations(), shapeBodies().length,
            objectCount(stage.scene), viewer.entries.size];
    }
};

async function init() {
    stage = createStage(canvas, { alpha: VIEW.alpha, beta: VIEW.beta, radius: VIEW.radius,
        target: pointFromLeftHanded(toVector(VIEW.target)), minDistance: 250 * U, maxDistance: 4000 * U });
    stage.camera.near = 20 * U;
    stage.camera.updateProjectionMatrix();
    // The floor of 4 m and the grid of 100 mm of createScene stand in for
    // those of the stage.
    for (const child of stage.scene.children) {
        if (child.isMesh || child.isLine) {
            child.visible = false;
        }
    }
    // The sun of the Babylon.js sample shines along (-0.3, -1, 0.5), mirrored.
    // Its shadow map covers the hand.
    stage.sun.position.copy(pointFromLeftHanded(new LeftHanded.Vector3(0.3, 1, -0.5)).multiplyScalar(1.2));
    stage.sun.shadow.mapSize.set(2048, 2048);
    const shadow = stage.sun.shadow.camera;
    shadow.left = -0.6;
    shadow.right = 0.6;
    shadow.bottom = -0.6;
    shadow.top = 0.6;
    shadow.near = 0.1;
    shadow.far = 4;
    shadow.updateProjectionMatrix();
    await loadPhysX();
    const gl = stage.renderer.getContext();
    document.getElementById('status').textContent = (gl instanceof WebGL2RenderingContext ? 'WebGL 2' : 'WebGL 1') +
        ' | PhysX ' + physxVersion() + ' | Physics: 960 Hz';
    createScene();
    setupControls();
    document.getElementById('controls').disabled = false;
    startLoop();
}

init().catch(reportError);
