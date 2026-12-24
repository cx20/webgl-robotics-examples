import { THREE, TIME_STEP, DEG, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage,
    ShapeViewer, material, syncObject, disposeObject, objectCount, leftHandedView, setBodyMass, bodyVelocity,
    pointFromLeftHanded, Trail } from '../physx-common.js';

const HIP_TORQUE_DEFAULT = 90;
const KNEE_TORQUE_DEFAULT = 70;
const HIP_TORQUE_LOW = 4;
const KNEE_TORQUE_LOW = 3;
const BODY_MASS = 6;
const UPPER_MASS = 0.6;
const LOWER_MASS = 0.4;
const FOOT_MASS = 0.2;
const FRICTION_DEFAULT = 0.95;
// Slow walking on level ground needs very little traction, so the failure
// scenario uses a nearly frictionless floor. With PhysX the crawl still walks
// on friction 0.005 (the Babylon.js sample fails at 0.01), so the floor is
// more slippery here.
const FRICTION_LOW = 0.001;
const BODY_HEIGHT = 1.05;
const FOOT_RADIUS = 0.06;
const NORMAL_GAIT = { stride: 0.18, frequency: 0.50 };
const SLOW_GAIT = { stride: 0.12, frequency: 0.35 };
const STEP_HEIGHT_DEFAULT = 0.10;
// Joint servo: velocity command = target rate + gain * angle error, executed
// by the torque-limited PhysX velocity drive. The target rate (feed-forward)
// does the tracking; the gain only removes drift.
const JOINT_GAIN = 2;
const JOINT_MAX_SPEED = 8;
const CONTACT_HOLD_TICKS = 4;
// Contact offset (m) of the feet and the ground: a touch is reported within
// the sum of two offsets, so a lifted foot does not count as standing.
const CONTACT_OFFSET = 0.002;
const SLIP_SPEED_THRESHOLD = 0.03;
// Solver iterations (position, velocity) of the robot. With 16 the contacts
// of the stance feet did not converge when a foot lifted, and the feet slid
// 0.4 m over the walk; with 32 they slide 0.06 m.
const SOLVER_ITERATIONS = [32, 8];
// Damping (N m s/rad) of the leg drives: torque = damping x speed error, up
// to the torque limit. The default drive is so stiff that a one-step jump of
// a foot target (2 mm when the gait settles) kicked the body up at 0.2 m/s;
// this one spreads it like the Havok motor does.
const LEG_DRIVE_DAMPING = 2000;
const COLOR = ['#387ace', '#e89538', '#20a69a', '#d14f7f'];
const GRAVITY = -9.81;

const canvas = document.getElementById('c');
let stage;
let world;
let group;
let robot;
let viewer;
let task;
let gait = 'stand';
const gaitGenerator = QuadrupedGait.create();
// Balance without a guide; see quadruped-balance.js.
const balance = QuadrupedBalance.create({
    geometry: QuadrupedKinematics.geometry,
    legs: QuadrupedKinematics.legs,
    masses: { upper: UPPER_MASS, lower: LOWER_MASS, foot: FOOT_MASS }
});
// Capture steps and recovery after a push; see quadruped-footsteps.js. The hips
// have no sideways axis, so the feet step forward and back only.
const footsteps = QuadrupedFootsteps.create({
    geometry: QuadrupedKinematics.geometry, legs: QuadrupedKinematics.legs, settings: { aside: false }
});
const pushes = QuadrupedPushes.create();
// Scenario "pushed" (N s): back during the crawl and forward during the trot.
// Without capture steps the robot falls at the first push. The steps do not
// help against a push to the side; that takes the sideways hips of the
// Babylon.js sample.
const PLANNED_PUSHES = [
    { state: 'CRAWL', time: 5.2, x: 0, z: -20 },
    { state: 'TROT', time: 5.4, x: 0, z: 20 }
];
// 'control' (no guide), 'no-steps' (the same without capture steps), 'none' (no
// guide, no control) or 'guide'.
let balanceMode = document.getElementById('balance').value;
let stride = NORMAL_GAIT.stride;
let stepHeight = STEP_HEIGHT_DEFAULT;
let gaitFrequency = NORMAL_GAIT.frequency;
let slipDistance = 0;
let payloadMass = 0;
let scenario = 'normal';
let autoDemo = true;
let physicsTicks = 0;
// Way (m) along +Z during recoveries. It is no part of the walk.
let pushedDistance = 0;
let lastForward = 0;
let running = false;
let lastFrame = null;

function reportError(error) {
    console.error(error);
    document.getElementById('error').textContent = 'Simulation error: ' + error.message;
    document.getElementById('error').hidden = false;
    document.getElementById('controls').disabled = true;
    running = false;
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

function rotate(vector, quaternion) {
    const result = new LeftHanded.Vector3();
    vector.rotateByQuaternionToRef(quaternion, result);
    return result;
}

function addMesh(body, geometry, color) {
    const mesh = new THREE.Mesh(geometry, material(color));
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    group.add(mesh);
    robot.meshes.push({ body: body, mesh: mesh });
    return mesh;
}

// A cylinder between two left-handed points, as position and rotation in the
// scene (its Y axis points from `start` to `end`).
function cylinderPose(start, end) {
    const a = pointFromLeftHanded(start);
    const b = pointFromLeftHanded(end);
    const direction = b.clone().sub(a);
    return { position: a.clone().add(b).multiplyScalar(0.5), length: direction.length(),
        rotation: new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), direction.normalize()) };
}

// The body is the root of a floating articulation. A hip and a knee are
// revolute joints about X with torque-limited velocity drives; the position
// of each is 0 in the home pose it is built in. A ball foot is fixed to each
// shank. Collision groups as in the Babylon.js sample: 1 body, 2 legs (no
// collisions), 8 feet, 16 ground.
function createQuadruped() {
    robot = { meshes: [], legs: [], jointAxes: [] };
    const articulation = new Articulation(world, SOLVER_ITERATIONS, true);
    const chassis = articulation.addLink('quadruped-body', null, new THREE.Vector3(0, BODY_HEIGHT, 0), new THREE.Quaternion(),
        BODY_MASS + payloadMass, [{ type: 'box', size: [0.86, 0.24, 1.10], friction: 0.6, group: 1, mask: 16 }], [0.12, 0.35]);
    const chassisMesh = addMesh(chassis, new THREE.BoxGeometry(0.86, 0.24, 1.10), '#48576b');
    const home = QuadrupedKinematics.home;
    const homePose = QuadrupedKinematics.forward(home.hip, home.knee);
    const lowTorque = scenario === 'low-torque';
    const footFriction = scenario === 'low-friction' ? FRICTION_LOW : FRICTION_DEFAULT;
    const axis = new THREE.Vector3(1, 0, 0);
    QuadrupedKinematics.legs.forEach(function (spec, index) {
        const name = spec.name.toLowerCase().replace(' ', '-');
        const hipPoint = new LeftHanded.Vector3(spec.x * QuadrupedKinematics.geometry.hipX,
            QuadrupedKinematics.geometry.hipHeight, spec.z * QuadrupedKinematics.geometry.hipZ);
        const kneePoint = hipPoint.add(homePose.knee);
        const footPoint = hipPoint.add(homePose.foot);
        const upperPose = cylinderPose(hipPoint, kneePoint);
        const upper = articulation.addLink(name + '-upper', chassis, upperPose.position, upperPose.rotation, UPPER_MASS,
            [{ type: 'cylinder', radius: 0.055, height: upperPose.length, segments: 20, friction: 0.5, group: 2, mask: 0 }],
            [0.08, 0.18]);
        addMesh(upper, new THREE.CylinderGeometry(0.055, 0.055, upperPose.length, 20), COLOR[index]);
        // A positive turn about +X swings the leg forward (+Z of the
        // left-handed frame), as the hip and knee angles of
        // QuadrupedKinematics do.
        const hipRecord = articulation.revoluteFromBuild(upper, pointFromLeftHanded(hipPoint), axis,
            { min: -75 - home.hip, max: 35 - home.hip, torque: lowTorque ? HIP_TORQUE_LOW : HIP_TORQUE_DEFAULT });
        const lowerPose = cylinderPose(kneePoint, footPoint);
        const lower = articulation.addLink(name + '-lower', upper, lowerPose.position, lowerPose.rotation, LOWER_MASS,
            [{ type: 'cylinder', radius: 0.045, height: lowerPose.length, segments: 20, friction: 0.5, group: 2, mask: 0 }],
            [0.08, 0.18]);
        addMesh(lower, new THREE.CylinderGeometry(0.045, 0.045, lowerPose.length, 20), COLOR[index]);
        const kneeRecord = articulation.revoluteFromBuild(lower, pointFromLeftHanded(kneePoint), axis,
            { min: 10 - home.knee, max: 145 - home.knee, torque: lowTorque ? KNEE_TORQUE_LOW : KNEE_TORQUE_DEFAULT });
        Articulation.setPositionDrive(hipRecord, 0, LEG_DRIVE_DAMPING);
        Articulation.setPositionDrive(kneeRecord, 0, LEG_DRIVE_DAMPING);
        // A ball foot keeps the contact point independent of the shank angle.
        const foot = articulation.addLink(name + '-foot', lower, pointFromLeftHanded(footPoint), lowerPose.rotation, FOOT_MASS,
            [{ type: 'sphere', radius: FOOT_RADIUS, friction: footFriction, group: 8, mask: 16, report: true,
                contactOffset: CONTACT_OFFSET }]);
        articulation.fixed(foot);
        addMesh(foot, new THREE.SphereGeometry(FOOT_RADIUS, 16, 12), '#f2c94c');
        const hipAxis = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(-0.16, 0, 0), new THREE.Vector3(0.16, 0, 0)]),
            new THREE.LineBasicMaterial({ color: new THREE.Color(COLOR[index]) }));
        hipAxis.position.copy(pointFromLeftHanded(hipPoint)).sub(new THREE.Vector3(0, BODY_HEIGHT, 0));
        chassisMesh.add(hipAxis);
        robot.jointAxes.push(hipAxis);
        const targetMarker = new THREE.Mesh(new THREE.SphereGeometry(0.035, 12, 12), material('#8b5cf6'));
        group.add(targetMarker);
        robot.legs.push({
            index: index,
            spec: spec,
            upper: leftHandedView(upper),
            lower: leftHandedView(lower),
            footBody: foot,
            foot: leftHandedView(foot),
            hipMotor: { type: 'hip', record: hipRecord, home: home.hip, minAngle: -75, maxAngle: 35,
                torque: lowTorque ? HIP_TORQUE_LOW : HIP_TORQUE_DEFAULT, lastTarget: home.hip },
            kneeMotor: { type: 'knee', record: kneeRecord, home: home.knee, minAngle: 10, maxAngle: 145,
                torque: lowTorque ? KNEE_TORQUE_LOW : KNEE_TORQUE_DEFAULT, lastTarget: home.knee },
            contact: false,
            lastContactTick: -10000,
            targetMarker: targetMarker,
            targetFoot: footPoint.clone(),
            targetHip: home.hip,
            targetKnee: home.knee,
            phase: 0,
            contactExpected: true
        });
    });
    articulation.finish();
    robot.articulation = articulation;
    robot.chassisBody = chassis;
    robot.chassis = leftHandedView(chassis);
    robot.bodies = articulation.links.slice();
}

function createWorld() {
    world = new PhysicsWorld(GRAVITY);
    group = new THREE.Group();
    stage.scene.add(group);
    createQuadruped();
    // A thick box gives the feet a well-defined surface at y = 0.
    const ground = world.addStatic('ground', new THREE.Vector3(0, -0.25, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [16, 0.5, 16], friction: scenario === 'low-friction' ? FRICTION_LOW : FRICTION_DEFAULT,
            group: 16, mask: 1 | 8, contactOffset: CONTACT_OFFSET }]);
    robot.bodies.push(ground);
    const surfaces = new Set([ground]);
    for (const b of walkingTerrain()) {
        const rotation = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -b.angle);
        const size = [b.width, b.height, b.length];
        const body = world.addStatic(b.name, new THREE.Vector3(0, b.y, -b.z), rotation,
            [{ type: 'box', size, friction: scenario === 'low-friction' ? FRICTION_LOW : FRICTION_DEFAULT,
                group: 16, mask: 1 | 8, contactOffset: CONTACT_OFFSET }]);
        robot.bodies.push(body);
        surfaces.add(body);
        addMesh(body, new THREE.BoxGeometry(...size), '#408582');
    }
    // Planar training rail, only for the balance mode 'guide': a joint to the
    // world keeps the body in the sagittal plane (no lateral drift, roll or
    // yaw). Height, pitch and forward motion stay free, so the legs carry the
    // full body weight.
    if (balanceMode === 'guide') {
        world.addD6Joint(null, robot.chassisBody, new THREE.Vector3(0, BODY_HEIGHT, 0), new THREE.Quaternion(), ['eY', 'eZ', 'eTWIST']);
    }
    // Started and continued contacts refresh a tick stamp; the contact flag
    // is derived from it with a short hold so that solver noise cannot make
    // the flag chatter.
    world.onContact(function (body, other, events) {
        if (!surfaces.has(other) || (!events.found && !events.persists)) {
            return;
        }
        for (const leg of robot.legs) {
            if (body === leg.footBody) {
                leg.lastContactTick = physicsTicks;
            }
        }
    });
    robot.bodyMarker = new THREE.Mesh(new THREE.SphereGeometry(0.065, 16, 16), material('#8b5cf6'));
    group.add(robot.bodyMarker);
    robot.captureMarker = new THREE.Mesh(new THREE.SphereGeometry(0.045, 16, 16), material('#facc15'));
    robot.captureMarker.visible = balanceMode === 'control';
    group.add(robot.captureMarker);
    robot.bodyTrail = new Trail(group, '#8b5cf6', 360);
    task = new QuadrupedTask({ enter: enterTaskState });
    task.reset(scenario);
    viewer = new ShapeViewer(stage.scene);
    world.before.push(updatePhysics);
}

// Hip angle against the body and knee angle against the upper link, as in
// QuadrupedKinematics: the home angle plus the joint position.
function getJointAngle(leg, type) {
    const motor = type === 'hip' ? leg.hipMotor : leg.kneeMotor;
    return motor.home + Articulation.angle(motor.record);
}

function wrapAngle(value) {
    return Math.atan2(Math.sin(value * DEG), Math.cos(value * DEG)) / DEG;
}

function setJointTarget(joint, measured, target, dt) {
    const clamped = clamp(target, joint.minAngle, joint.maxAngle);
    const feedForward = wrapAngle(clamped - joint.lastTarget) * DEG / dt;
    joint.lastTarget = clamped;
    const error = wrapAngle(clamped - measured) * DEG;
    Articulation.setTorque(joint.record, joint.torque);
    Articulation.setVelocity(joint.record, clamp(feedForward + JOINT_GAIN * error, -JOINT_MAX_SPEED, JOINT_MAX_SPEED));
}

// Angular velocity of the body in the left-handed frame: Z is mirrored, so
// the turns about X and Y change their sign.
function bodySpin() {
    const spin = robot.chassisBody.actor.getAngularVelocity();
    return { x: -spin.x, y: -spin.y, z: spin.z };
}

// A force (N) on the centre of the body for the next step, along the axes of the
// left-handed frame.
function pushBody(x, z) {
    const force = new world.PhysX.PxVec3(x, 0, -z);
    robot.chassisBody.actor.addForce(force, world.PhysX.PxForceModeEnum.eFORCE, true);
    world.PhysX.destroy(force);
}

function updateFootTargets(dt) {
    const stepping = balanceMode === 'control';
    const balanced = stepping || balanceMode === 'no-steps';
    if (stepping && footsteps.state.restart) {
        gaitGenerator.rest();
        balance.rest();
    }
    const targets = gaitGenerator.update(stepping ? dt * footsteps.state.rate : dt, { gait: gait, stride: stride, lift: stepHeight, frequency: gaitFrequency,
        trotDuty: balanced ? balance.trotDuty(QuadrupedGait.patterns.trot, gaitFrequency) : undefined });
    if (balanced) {
        // The balance control steers the walk. While the robot recovers, its gait
        // stands still and the capture steps turn it back.
        const recovering = stepping && footsteps.state.recovering;
        footsteps.settings.course = recovering;
        balance.settings.steer = recovering ? 0 : QuadrupedBalance.defaults.steer;
        balance.update(dt, targets, gaitGenerator.state,
            QuadrupedGait.patterns[gaitGenerator.state.gait], stride, gaitFrequency, { mass: BODY_MASS + payloadMass, x: robot.chassis.position.x,
                rotation: robot.chassis.rotationQuaternion, angularVelocity: bodySpin(),
                level: recovering ? 1 : 0 });
    }
    if (stepping) {
        footsteps.update(dt, targets, gaitGenerator.state,
            QuadrupedGait.patterns[gaitGenerator.state.gait], gaitFrequency, balance.state, {
                x: robot.chassis.position.x,
                attitude: QuadrupedBalance.attitude(robot.chassis.rotationQuaternion),
                turnRate: bodySpin().y,
                contacts: robot.legs.map(function (leg) { return physicsTicks - leg.lastContactTick <= 1; }),
                centre: centerOfMassMotion()
            });
    }
    const geometry = QuadrupedKinematics.geometry;
    const bodyPosition = robot.chassis.position;
    const bodyRotation = robot.chassis.rotationQuaternion;
    robot.legs.forEach(function (leg, index) {
        const target = targets[index];
        const relativeY = geometry.footHeight - geometry.hipHeight + target.lift;
        const ik = QuadrupedKinematics.inverse(target.relativeZ, relativeY);
        if (ik.reachable) {
            leg.targetHip = ik.hip;
            leg.targetKnee = ik.knee;
        }
        leg.phase = target.phase;
        leg.contactExpected = target.contactExpected;
        const hipWorld = bodyPosition.add(rotate(new LeftHanded.Vector3(
            leg.spec.x * geometry.hipX, geometry.hipHeight - BODY_HEIGHT, leg.spec.z * geometry.hipZ), bodyRotation));
        leg.targetFoot = hipWorld.add(rotate(new LeftHanded.Vector3(0, relativeY, target.relativeZ), bodyRotation));
        leg.targetMarker.position.copy(pointFromLeftHanded(leg.targetFoot));
    });
}

function updatePhysics(dt) {
    for (const leg of robot.legs) {
        leg.contact = physicsTicks - leg.lastContactTick <= CONTACT_HOLD_TICKS;
    }
    const push = pushes.impulse(dt, task, scenario === 'pushed' ? PLANNED_PUSHES : null);
    if (push) {
        pushBody(push.x / dt, push.z / dt);
    }
    updateFootTargets(dt);
    for (const leg of robot.legs) {
        setJointTarget(leg.hipMotor, getJointAngle(leg, 'hip'), leg.targetHip, dt);
        setJointTarget(leg.kneeMotor, getJointAngle(leg, 'knee'), leg.targetKnee, dt);
        if (leg.contact && leg.contactExpected) {
            const velocity = bodyVelocity(leg.footBody);
            const speed = Math.hypot(velocity.x, velocity.z);
            if (speed > SLIP_SPEED_THRESHOLD) {
                slipDistance += speed * dt;
            }
        }
    }
    if (task) {
        const bodySpeed = bodyVelocity(robot.chassisBody).length();
        const position = robot.chassis.position;
        const attitude = QuadrupedBalance.attitude(robot.chassis.rotationQuaternion);
        if (footsteps.state.recovering) {
            pushedDistance += position.z - lastForward;
        }
        lastForward = position.z;
        task.update(dt, {
            contacts: robot.legs.filter(function (leg) { return leg.contact; }).length,
            bodySpeed: bodySpeed,
            forwardDistance: position.z - pushedDistance,
            commandedDistance: gaitGenerator.state.commandedDistance,
            slipDistance: slipDistance,
            gaitSettled: gaitGenerator.state.gait === 'stand' && gaitGenerator.state.settled,
            standing: Math.abs(position.y - BODY_HEIGHT) < 0.05 && bodySpeed < 0.02,
            collapsed: position.y < BODY_HEIGHT - 0.20,
            tipped: Math.max(Math.abs(attitude.pitch), Math.abs(attitude.roll)) > 0.5,
            finite: position.asArray().every(Number.isFinite)
        });
    }
    physicsTicks++;
}

// The task state only requests a gait; the gait generator slows down, brings
// every foot home and then switches, so no transition makes a target jump.
function enterTaskState(state) {
    gait = state === 'CRAWL' ? 'crawl' : state === 'TROT' ? 'trot' : 'stand';
    document.getElementById('task-state').textContent = state;
    if (document.getElementById('gait')) {
        document.getElementById('gait').value = gait;
    }
}

// Centre of mass of the whole robot. The bent knees point backwards, so it
// lies about 40 mm behind the middle of the body.
function centerOfMass() {
    const parts = [[robot.chassis.position, BODY_MASS + payloadMass]];
    for (const leg of robot.legs) {
        parts.push([leg.upper.position, UPPER_MASS], [leg.lower.position, LOWER_MASS], [leg.foot.position, FOOT_MASS]);
    }
    const center = { x: 0, z: 0 };
    let total = 0;
    for (const [position, mass] of parts) {
        center.x += position.x * mass;
        center.z += position.z * mass;
        total += mass;
    }
    center.x /= total;
    center.z /= total;
    return center;
}

// Centre of mass seen from the middle of the body, and its velocity, along the
// axes of the left-handed frame.
function centerOfMassMotion() {
    const center = centerOfMass();
    const result = { x: center.x - robot.chassis.position.x, z: center.z - robot.chassis.position.z, vx: 0, vz: 0 };
    let total = 0;
    function add(body, mass) {
        const velocity = bodyVelocity(body);
        result.vx += velocity.x * mass;
        result.vz -= velocity.z * mass;
        total += mass;
    }
    add(robot.chassisBody, BODY_MASS + payloadMass);
    for (const leg of robot.legs) {
        add(leg.upper.body, UPPER_MASS);
        add(leg.lower.body, LOWER_MASS);
        add(leg.footBody, FOOT_MASS);
    }
    result.vx /= total;
    result.vz /= total;
    return result;
}

// Signed distance from the centre of mass to the edge of the support polygon:
// positive inside, negative outside. With two feet it is the (negative)
// distance to the support line.
function supportMargin() {
    const feet = robot.legs.filter(function (leg) { return leg.contact; }).map(function (leg) {
        const position = leg.foot.position;
        return { x: position.x, z: position.z };
    });
    if (feet.length < 2) {
        return NaN;
    }
    const center = centerOfMass();
    const px = center.x;
    const pz = center.z;
    if (feet.length === 2) {
        const edgeX = feet[1].x - feet[0].x;
        const edgeZ = feet[1].z - feet[0].z;
        const cross = edgeX * (pz - feet[0].z) - edgeZ * (px - feet[0].x);
        return -Math.abs(cross) / Math.max(0.01, Math.hypot(edgeX, edgeZ));
    }
    const middle = feet.reduce(function (value, foot) {
        return { x: value.x + foot.x / feet.length, z: value.z + foot.z / feet.length };
    }, { x: 0, z: 0 });
    feet.sort(function (a, b) {
        return Math.atan2(a.z - middle.z, a.x - middle.x) - Math.atan2(b.z - middle.z, b.x - middle.x);
    });
    let margin = Infinity;
    for (let index = 0; index < feet.length; index++) {
        const a = feet[index];
        const b = feet[(index + 1) % feet.length];
        const edgeX = b.x - a.x;
        const edgeZ = b.z - a.z;
        const cross = edgeX * (pz - a.z) - edgeZ * (px - a.x);
        margin = Math.min(margin, cross / Math.max(0.01, Math.hypot(edgeX, edgeZ)));
    }
    return margin;
}

function updateReadouts() {
    const body = robot.chassis.position;
    const center = centerOfMass();
    robot.bodyMarker.position.set(center.x, 0.03, -center.z);
    robot.captureMarker.position.set(body.x + footsteps.state.capture.x, 0.03, -(body.z + footsteps.state.capture.z));
    // The camera follows the body.
    const shift = new THREE.Vector3(body.x - stage.controls.target.x, 0, -body.z - stage.controls.target.z).multiplyScalar(0.05);
    stage.controls.target.add(shift);
    stage.camera.position.add(shift);
    stage.controls.update();
    const euler = robot.chassis.rotationQuaternion.toEulerAngles();
    const contacts = robot.legs.filter(function (leg) { return leg.contact; }).length;
    document.getElementById('body-pose').textContent =
        body.asArray().map(function (value) { return value.toFixed(2); }).join(' / ') + ' m';
    document.getElementById('body-angles').textContent = (euler.x / DEG).toFixed(1) + ' / ' + (euler.z / DEG).toFixed(1) + ' deg';
    const attitude = QuadrupedBalance.attitude(robot.chassis.rotationQuaternion);
    document.getElementById('body-course').textContent =
        (attitude.yaw / DEG).toFixed(1) + ' deg / ' + (body.x * 1000).toFixed(0) + ' mm';
    document.getElementById('body-speed').textContent = bodyVelocity(robot.chassisBody).length().toFixed(2) + ' m/s';
    document.getElementById('contact-count').textContent = contacts + ' / 4';
    const margin = supportMargin();
    document.getElementById('support-margin').textContent = Number.isFinite(margin) ? (margin * 1000).toFixed(0) + ' mm' : '--';
    const steps = footsteps.state;
    const stepping = balanceMode === 'control';
    document.getElementById('capture-error').textContent = stepping
        ? (steps.error.x * 1000).toFixed(0) + ' / ' + (steps.error.z * 1000).toFixed(0) + ' mm' : '--';
    document.getElementById('recovery').textContent = stepping
        ? (steps.recovering ? 'STEPPING / ' : 'calm / ') + steps.recoveries : '--';
    document.getElementById('foot-slip').textContent = (slipDistance * 1000).toFixed(0) + ' mm';
    document.getElementById('payload-value').textContent = payloadMass.toFixed(1) + ' kg';
    document.getElementById('hip-torque').value = robot.legs[0].hipMotor.torque;
    document.getElementById('hip-torque-value').textContent = robot.legs[0].hipMotor.torque.toFixed(0) + ' N m';
    document.getElementById('knee-torque').value = robot.legs[0].kneeMotor.torque;
    document.getElementById('knee-torque-value').textContent = robot.legs[0].kneeMotor.torque.toFixed(0) + ' N m';
    document.getElementById('gait-phase').textContent = (gaitGenerator.state.cycle * 360 % 360).toFixed(0) + ' deg';
    robot.legs.forEach(function (leg) {
        const name = 'leg-' + leg.index;
        document.getElementById(name + '-phase').textContent =
            (leg.phase * 100).toFixed(0) + ' % / ' + (leg.contactExpected ? 'stance' : 'swing');
        document.getElementById(name + '-contact').textContent =
            leg.contact ? 'STANCE' : leg.contactExpected ? 'NO CONTACT' : 'SWING';
        document.getElementById(name + '-angles').textContent =
            getJointAngle(leg, 'hip').toFixed(1) + ' / ' + getJointAngle(leg, 'knee').toFixed(1) + ' deg';
    });
    if (task) {
        document.getElementById('task-state').textContent = task.state;
        document.getElementById('cycle-time').textContent = task.elapsed.toFixed(1) + ' s';
        document.getElementById('task-counts').textContent = task.successes + ' / ' + task.failures;
        document.getElementById('task-failure').textContent = task.lastFailure || '--';
    }
}

function setDemo(enabled) {
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    document.getElementById('gait').disabled = enabled;
    if (task) {
        if (enabled) {
            task.start();
            enterTaskState(task.active ? task.state : 'STOP');
        } else {
            task.pause();
        }
    }
}

function setPhysicsShapes(visible) {
    for (const body of robot.bodies) {
        if (visible) {
            viewer.show(body);
        } else {
            viewer.hide(body);
        }
    }
}

function draw() {
    for (const entry of robot.meshes) {
        syncObject(entry.body.actor, entry.mesh);
    }
    viewer.update();
    updateReadouts();
    robot.bodyTrail.add(pointFromLeftHanded(robot.chassis.position));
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
    robot.bodyTrail.dispose();
    stage.scene.remove(group);
    disposeObject(group);
    world.release();
    gait = 'stand';
    gaitGenerator.reset();
    balance.reset();
    footsteps.reset();
    pushes.reset();
    balanceMode = document.getElementById('balance').value;
    const defaults = ['normal', 'pushed'].includes(scenario) ? NORMAL_GAIT : SLOW_GAIT;
    stride = defaults.stride;
    stepHeight = STEP_HEIGHT_DEFAULT;
    gaitFrequency = defaults.frequency;
    payloadMass = scenario === 'payload' ? 4 : 0;
    slipDistance = 0;
    physicsTicks = 0;
    pushedDistance = 0;
    lastForward = 0;
    createWorld();
    syncControls();
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('gait').value = gait;
    document.getElementById('gravity').checked = true;
    document.getElementById('axes').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('targets').checked = true;
    document.getElementById('trail').checked = true;
    document.getElementById('stride').value = stride;
    document.getElementById('stride-value').textContent = (stride * 1000).toFixed(0) + ' mm';
    document.getElementById('step-height').value = stepHeight;
    document.getElementById('step-height-value').textContent = (stepHeight * 1000).toFixed(0) + ' mm';
    document.getElementById('gait-frequency').value = gaitFrequency;
    document.getElementById('gait-frequency-value').textContent = gaitFrequency.toFixed(2) + ' Hz';
    document.getElementById('payload').value = payloadMass;
    document.getElementById('payload-value').textContent = payloadMass.toFixed(1) + ' kg';
    setDemo(true);
    setPhysicsShapes(true);
    draw();
}

function setupControls() {
    document.getElementById('terrain').addEventListener('change', resetSimulation);
    document.getElementById('balance').addEventListener('change', resetSimulation);
    const legContainer = document.getElementById('legs');
    robot.legs.forEach(function (leg) {
        const section = document.createElement('section');
        section.className = 'leg';
        section.innerHTML = '<h2 style="color:' + COLOR[leg.index] + '">' + leg.spec.name + '</h2>' +
            '<div class="metric"><span>Phase / mode</span><output id="leg-' + leg.index + '-phase"></output></div>' +
            '<div class="metric"><span>Hip / knee</span><output id="leg-' + leg.index + '-angles"></output></div>' +
            '<div class="metric"><strong>Contact</strong><output id="leg-' + leg.index + '-contact"></output></div>';
        legContainer.appendChild(section);
    });
    QuadrupedPushes.setup(pushes);
    document.getElementById('gait').addEventListener('change', function (event) { gait = event.target.value; });
    document.getElementById('stride').addEventListener('input', function (event) {
        stride = Number(event.target.value);
        document.getElementById('stride-value').textContent = (stride * 1000).toFixed(0) + ' mm';
    });
    document.getElementById('step-height').addEventListener('input', function (event) {
        stepHeight = Number(event.target.value);
        document.getElementById('step-height-value').textContent = (stepHeight * 1000).toFixed(0) + ' mm';
    });
    document.getElementById('gait-frequency').addEventListener('input', function (event) {
        gaitFrequency = Number(event.target.value);
        document.getElementById('gait-frequency-value').textContent = gaitFrequency.toFixed(2) + ' Hz';
    });
    document.getElementById('payload').addEventListener('input', function (event) {
        payloadMass = Number(event.target.value);
        setBodyMass(robot.chassisBody, BODY_MASS + payloadMass);
        document.getElementById('payload-value').textContent = payloadMass.toFixed(1) + ' kg';
    });
    for (const type of ['hip', 'knee']) {
        document.getElementById(type + '-torque').addEventListener('input', function (event) {
            const torque = Number(event.target.value);
            robot.legs.forEach(function (leg) {
                const motor = type === 'hip' ? leg.hipMotor : leg.kneeMotor;
                motor.torque = torque;
                Articulation.setTorque(motor.record, torque);
            });
            document.getElementById(type + '-torque-value').textContent = torque.toFixed(0) + ' N m';
        });
    }
    document.getElementById('demo').addEventListener('change', function (event) { setDemo(event.target.checked); });
    document.getElementById('gravity').addEventListener('change', function (event) {
        world.setGravity(event.target.checked ? GRAVITY : 0);
    });
    document.getElementById('axes').addEventListener('change', function (event) {
        robot.jointAxes.forEach(function (axis) { axis.visible = event.target.checked; });
    });
    document.getElementById('shapes').addEventListener('change', function (event) { setPhysicsShapes(event.target.checked); });
    document.getElementById('targets').addEventListener('change', function (event) {
        robot.legs.forEach(function (leg) { leg.targetMarker.visible = event.target.checked; });
    });
    document.getElementById('trail').addEventListener('change', function (event) {
        robot.bodyTrail.line.visible = event.target.checked;
    });
    document.getElementById('scenario').addEventListener('change', function (event) {
        scenario = event.target.value;
        resetSimulation();
    });
    document.getElementById('reset').addEventListener('click', resetSimulation);
    document.getElementById('start-task').addEventListener('click', function () {
        setDemo(true);
        task.start();
    });
    document.getElementById('pause-task').addEventListener('click', function () {
        setDemo(false);
        gait = 'stand';
        document.getElementById('gait').value = gait;
    });
    document.getElementById('step-task').addEventListener('click', function () { task.step(); });
    syncControls();
}

// The state and functions that tests/threejs-physx/quadruped_robot.js uses.
window.sample = {
    TIME_STEP: TIME_STEP,
    GRAVITY: GRAVITY,
    BODY_HEIGHT: BODY_HEIGHT,
    Articulation: Articulation,
    gaitGenerator: gaitGenerator,
    balance: balance,
    footsteps: footsteps,
    pushes: pushes,
    get balanceMode() { return balanceMode; },
    get robot() { return robot; },
    get world() { return world; },
    get task() { return task; },
    get slipDistance() { return slipDistance; },
    get scenario() { return scenario; },
    set scenario(value) { scenario = value; },
    get gait() { return gait; },
    set gait(value) { gait = value; },
    bodyVelocity: bodyVelocity,
    getJointAngle: getJointAngle,
    setDemo: setDemo,
    setPhysicsShapes: setPhysicsShapes,
    resetSimulation: resetSimulation,
    updateReadouts: updateReadouts,
    startLoop: startLoop,
    stopLoop: stopLoop,
    advanceFrame: function (milliseconds) { world.advance(milliseconds); },
    draw: draw,
    get stage() { return stage; },
    counts: function () {
        return { shapes: shapeCount(), bodies: robot.bodies.length, objects: objectCount(stage.scene),
            wireframes: viewer.entries.size };
    }
};

async function init() {
    stage = createStage(canvas, { alpha: -Math.PI / 5, beta: Math.PI / 2.6, radius: 4.4, minDistance: 2.5, maxDistance: 12,
        target: new THREE.Vector3(0, 0.6, 0) });
    await loadPhysX();
    const gl = stage.renderer.getContext();
    document.getElementById('status').textContent = (gl instanceof WebGL2RenderingContext ? 'WebGL 2' : 'WebGL 1') +
        ' | PhysX ' + physxVersion() + ' | Physics: 240 Hz';
    createWorld();
    setupControls();
    document.getElementById('controls').disabled = false;
    startLoop();
}

init().catch(reportError);
