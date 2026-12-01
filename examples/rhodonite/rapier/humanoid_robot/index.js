import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    DEG, GRAVITY, RHODONITE_VERSION, RAPIER_VERSION, RAPIER_URL,
    FixedStepLoop, addVector, createApp, createMaterial, createMesh,
    createRigidBody, createStage, disposeEntities, loadRapier, localAxis,
    localPoint, normalizeVector, quaternionFromAxis, quaternionMultiply,
    refreshEntities, render, rotateVector, setEntityPose
} from '../rhodonite-rapier-common.js?v=20261201w';
import {
    HIP_TO_ANKLE, LINK_LENGTH, STEP_COUNT, WalkingTask, legAngles
} from './walking_task.js?v=20261201c';

const DT = 1 / 240;
const ANKLE_HEIGHT = 0.045;
const HIP_HEIGHT = HIP_TO_ANKLE + ANKLE_HEIGHT;
const TORSO_HEIGHT = HIP_HEIGHT + 0.22;
const SOLE_LENGTH = 0.40;
const JOINT_HUB_DIAMETER = 0.105;
const JOINT_HUB_LENGTH = 0.18;
const JOINT_GAIN = 3;
const JOINT_STIFFNESS = 5000;
const JOINT_DAMPING = 200;
const CONTACT_OFFSET = 0.004;
const GROUP_TORSO = 1;
const GROUP_LEG = 2;
const GROUP_FOOT = 4;
const GROUP_GROUND = 8;
const IDENTITY = { x: 0, y: 0, z: 0, w: 1 };
const canvas = document.getElementById('c');
const element = function (id) { return document.getElementById(id); };

let app;
let stage;
let materials;
let world;
let robot;
let torso;
let legs;
let task;
let loop;
let manualMode = false;
let lastFrameTime = 0;
let scenario = 'normal';
let paused = false;
let ticks = 0;
let slip = 0;
let speed = 0;

function reportError(error) {
    console.error(error);
    element('error').textContent = 'Simulation error: ' + error.message;
    element('error').hidden = false;
    element('controls').disabled = true;
    loop?.stop();
}

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

function point(x, y, z) { return { x, y, z }; }

function vectorLength(value) {
    return Math.hypot(value.x, value.y, value.z);
}

function alignFromY(direction) {
    const normalized = normalizeVector(direction);
    const axis = { x: normalized.z, y: 0, z: -normalized.x };
    const length = vectorLength(axis);
    if (length < 1e-6) {
        return quaternionFromAxis(point(1, 0, 0),
            normalized.y < 0 ? 180 : 0);
    }
    return quaternionFromAxis(point(
        axis.x / length, axis.y / length, axis.z / length),
    Math.acos(clamp(normalized.y, -1, 1)) / DEG);
}

function quaternionToEuler(rotation) {
    const x = Math.atan2(
        2 * (rotation.w * rotation.x + rotation.y * rotation.z),
        1 - 2 * (rotation.x * rotation.x + rotation.y * rotation.y));
    const y = Math.asin(clamp(
        2 * (rotation.w * rotation.y - rotation.z * rotation.x), -1, 1));
    const z = Math.atan2(
        2 * (rotation.w * rotation.z + rotation.x * rotation.y),
        1 - 2 * (rotation.y * rotation.y + rotation.z * rotation.z));
    return { x: x / DEG, y: y / DEG, z: z / DEG };
}

function createMaterials() {
    materials = {
        floor: createMaterial(app.engine, '#d7e0e6', { shadow: true }),
        shell: createMaterial(app.engine, '#294258'),
        trim: createMaterial(app.engine, '#e6eff4'),
        left: createMaterial(app.engine, '#327ca0'),
        right: createMaterial(app.engine, '#dc8550'),
        support: createMaterial(app.engine, '#27836f'),
        com: createMaterial(app.engine, '#ac287b'),
        interval: createMaterial(app.engine, '#167856'),
        grid: createMaterial(app.engine, '#a2b5c2', { lighting: false }),
        shape: createMaterial(app.engine, '#ff2bd6', { wireframe: true }),
        axis: createMaterial(app.engine, '#6b7f92')
    };
}

function makeBody(options) {
    const physical = createRigidBody(world, options);
    const mesh = createMesh(app.engine, {
        type: 'box',
        size: options.size,
        position: options.position,
        rotation: options.rotation,
        material: options.material
    });
    setEntityPose(mesh, physical.body);
    const record = {
        ...physical,
        mesh,
        options,
        name: options.name,
        getPosition() { return this.body.translation(); },
        getRotation() { return this.body.rotation(); },
        getEulerAngles() { return quaternionToEuler(this.body.rotation()); }
    };
    const adapter = {};
    Object.defineProperties(adapter, {
        mass: {
            get() { return record.mass; },
            set(value) {
                record.mass = Number(value);
                record.collider.setMass(record.mass);
            }
        },
        linearVelocity: { get() { return record.body.linvel(); } },
        angularVelocity: { get() { return record.body.angvel(); } }
    });
    record.rigidbody = adapter;
    return record;
}

function body(name, size, position, rotation, mass, material, extra = {}) {
    return makeBody({
        name, type: 'box', size, position,
        rotation: rotation || IDENTITY, mass, material,
        friction: extra.friction ?? 0.9,
        linearDamping: extra.linearDamping ?? 0.02,
        angularDamping: extra.angularDamping ?? 0.04,
        group: extra.group, mask: extra.mask
    });
}

function createHinge(parent, child, pivot,
    limitMinimum, limitMaximum, torque, type) {
    const axis = point(1, 0, 0);
    const data = RAPIER.JointData.revoluteWithAxes(
        localPoint(parent.body, pivot),
        localPoint(child.body, pivot),
        localAxis(parent.body, axis),
        localAxis(child.body, axis));
    let minimum;
    let maximum;
    if (type === 'hip') {
        minimum = (180 - limitMaximum) * DEG;
        maximum = (180 - limitMinimum) * DEG;
    } else if (type === 'knee') {
        minimum = -limitMaximum * DEG;
        maximum = -limitMinimum * DEG;
    } else {
        minimum = -270 * DEG;
        maximum = -90 * DEG;
    }
    data.limitsEnabled = true;
    data.limits = [Math.min(minimum, maximum), Math.max(minimum, maximum)];
    const joint = world.createImpulseJoint(
        data, parent.body, child.body, true);
    joint.setLimits(Math.min(minimum, maximum),
        Math.max(minimum, maximum));
    joint.setContactsEnabled(false);
    joint.configureMotorModel(RAPIER.MotorModel.ForceBased);
    joint.setMotorMaxForce(torque);
    return joint;
}

function createPlanarGuide(torsoBody, floor, pivot) {
    const lock = RAPIER.JointAxesMask.LinX |
        RAPIER.JointAxesMask.AngY | RAPIER.JointAxesMask.AngZ;
    const joint = world.createImpulseJoint(
        RAPIER.JointData.generic(
            localPoint(torsoBody.body, pivot),
            localPoint(floor.body, pivot),
            localAxis(torsoBody.body, point(1, 0, 0)), lock),
        torsoBody.body, floor.body, true);
    joint.setContactsEnabled(false);
    return joint;
}

function overlay(record) {
    const entity = createMesh(app.engine, {
        type: 'box', size: record.options.size,
        material: materials.shape
    });
    return { entity, source: record };
}

function marker(material, radius) {
    return createMesh(app.engine, {
        type: 'sphere', radius, material
    });
}

function createAxis(position, material) {
    return createMesh(app.engine, {
        type: 'cylinder', radius: 0.007, height: 0.28,
        position, rotation: quaternionFromAxis(point(0, 0, 1), 90),
        material
    });
}

function createJointHub(position) {
    return createMesh(app.engine, {
        type: 'cylinder',
        radius: JOINT_HUB_DIAMETER / 2,
        height: JOINT_HUB_LENGTH,
        position,
        rotation: quaternionFromAxis(point(0, 0, 1), 90),
        material: materials.shell
    });
}

function hasContact(footRecord) {
    if (footRecord.contactDisabled) return false;
    return footRecord.body.translation().y -
        ANKLE_HEIGHT < CONTACT_OFFSET;
}

function setVisible(items, visible) {
    for (const item of items) {
        const entity = item.entity || item;
        entity.getSceneGraph().isVisible = visible;
    }
}

function setPose(entity, position, rotation) {
    entity.position = Rn.Vector3.fromCopy3(
        position.x, position.y, position.z);
    if (rotation) {
        entity.rotation = Rn.Quaternion.fromCopy4(
            rotation.x, rotation.y, rotation.z, rotation.w);
    }
}

function linkDirection(angle, length) {
    return point(0, -length * Math.cos(angle),
        length * Math.sin(angle));
}

function linkBody(name, start, end, width, mass, material) {
    const direction = {
        x: end.x - start.x, y: end.y - start.y, z: end.z - start.z
    };
    return body(name, point(width, LINK_LENGTH, width), {
        x: (start.x + end.x) * 0.5,
        y: (start.y + end.y) * 0.5,
        z: (start.z + end.z) * 0.5
    }, alignFromY(direction), mass, material, {
        group: GROUP_LEG, mask: 0,
        linearDamping: 0.02, angularDamping: 0.04
    });
}

function addCover(name, size, offset, material) {
    const entity = createMesh(app.engine, {
        type: 'box', size: point(size.x, size.y, size.z), material
    });
    robot.covers.push({ entity, offset: point(...offset) });
    robot.visualEntities.push(entity);
}

function createLeg(name, x, legMaterial) {
    const home = legAngles(0, 0);
    const hipPoint = point(x, HIP_HEIGHT, 0);
    const upperEnd = addVector(hipPoint,
        linkDirection(home[0], LINK_LENGTH));
    const lowerEnd = addVector(upperEnd, linkDirection(
        home[0] + home[1], LINK_LENGTH));
    const thigh = linkBody(
        name + '-thigh', hipPoint, upperEnd, 0.115, 0.9, legMaterial);
    const shin = linkBody(
        name + '-shin', upperEnd, lowerEnd, 0.095, 0.65, legMaterial);
    const sole = body(name + '-sole',
        point(0.15, 2 * ANKLE_HEIGHT, SOLE_LENGTH),
        lowerEnd, IDENTITY, 0.55, legMaterial, {
            friction: scenario === 'low-friction' ? 0.003 : 3.0,
            linearDamping: 0.01, angularDamping: 0.02,
            group: GROUP_FOOT, mask: GROUP_GROUND
        });
    const lowTorque = scenario === 'low-torque';
    const hip = createHinge(torso, thigh, hipPoint,
        -1.55 / DEG, 0.8 / DEG, lowTorque ? 1 : 90, 'hip');
    const knee = createHinge(thigh, shin, upperEnd,
        0, 2.5 / DEG, lowTorque ? 1 : 80, 'knee');
    const ankle = createHinge(shin, sole, lowerEnd,
        -1.55 / DEG, 1.2 / DEG,
        lowTorque ? 1 : 65, 'ankle');
    const pivots = [hipPoint, upperEnd, lowerEnd];
    const children = [thigh, shin, sole];
    const joints = [hip, knee, ankle].map(function (joint, index) {
        return {
            joint,
            home: home[index],
            previous: home[index],
            torque: lowTorque ? 1 : [90, 80, 65][index],
            type: ['hip', 'knee', 'ankle'][index],
            child: children[index],
            parent: [torso, thigh, shin][index],
            pivotLocal: localPoint(
                children[index].body, pivots[index])
        };
    });
    const axisEntities = pivots.map(function (pivot) {
        return createAxis(pivot, materials.axis);
    });
    const hubEntities = pivots.map(createJointHub);
    const leg = {
        name, foot: sole, thigh, shin,
        material: legMaterial,
        contact: false, lastContact: -100,
        joints, axes: axisEntities, hubs: hubEntities
    };
    robot.bodies.push(
        { record: thigh, mass: 0.9 },
        { record: shin, mass: 0.65 },
        { record: sole, mass: 0.55 });
    robot.visualEntities.push(
        thigh.mesh, shin.mesh, sole.mesh,
        ...axisEntities, ...hubEntities);
    robot.impulseJoints.push(hip, knee, ankle);
    return leg;
}

function createWorld() {
    robot = {
        visualEntities: [],
        bodies: [],
        overlays: [],
        covers: [],
        impulseJoints: []
    };
    const floor = body('floor', point(8, 0.2, 10),
        point(0, -0.1, 0), IDENTITY, 0, materials.floor, {
            friction: scenario === 'low-friction' ? 0.003 : 3.0,
            group: GROUP_GROUND, mask: GROUP_TORSO | GROUP_FOOT,
            linearDamping: 0, angularDamping: 0
        });
    robot.floor = floor;
    for (let index = -8; index <= 8; index++) {
        robot.visualEntities.push(createMesh(app.engine, {
            type: 'box', size: point(6, 0.004, 0.008),
            position: point(0, 0.003, index * 0.5),
            material: materials.grid
        }));
        robot.visualEntities.push(createMesh(app.engine, {
            type: 'box', size: point(0.008, 0.004, 8),
            position: point(index * 0.5, 0.003, 0),
            material: materials.grid
        }));
    }
    torso = body('torso', point(0.43, 0.48, 0.23),
        point(0, TORSO_HEIGHT, 0), IDENTITY, 5, materials.shell, {
            group: GROUP_TORSO, mask: GROUP_GROUND,
            linearDamping: 0.02, angularDamping: 0.08
        });
    robot.torso = torso;
    robot.bodies.push({ record: torso, mass: 5 });
    addCover('head', point(0.24, 0.20, 0.22),
        [0, 0.36, 0], materials.trim);
    addCover('visor', point(0.20, 0.075, 0.03),
        [0, 0.37, 0.109], materials.shell);
    addCover('left-arm', point(0.105, 0.35, 0.13),
        [-0.28, 0.015, 0], materials.trim);
    addCover('right-arm', point(0.105, 0.35, 0.13),
        [0.28, 0.015, 0], materials.trim);
    const guide = createPlanarGuide(
        torso, floor, point(0, TORSO_HEIGHT, 0));
    robot.planarGuide = guide;
    robot.impulseJoints.push(guide);
    legs = [
        createLeg('Left', -0.135, materials.left),
        createLeg('Right', 0.135, materials.right)
    ];
    robot.legs = legs;
    robot.bodies.push({ record: floor, mass: 0 });
    robot.visualEntities.push(floor.mesh, torso.mesh);
    const records = [torso, floor].concat(
        robot.bodies.filter(function (entry) {
            return entry.record !== torso &&
                entry.record !== floor;
        }).map(function (entry) { return entry.record; }));
    records.forEach(function (record) {
        const shape = overlay(record);
        robot.overlays.push(shape);
        robot.visualEntities.push(shape.entity);
    });
    robot.comMarker = marker(materials.com, 0.029);
    robot.supportBar = createMesh(app.engine, {
        type: 'box', size: point(0.032, 0.012, 1),
        material: materials.interval
    });
    robot.visualEntities.push(robot.comMarker, robot.supportBar);
    ticks = 0;
    slip = 0;
    speed = 0;
    paused = false;
    task = new WalkingTask(scenario, TORSO_HEIGHT);
}

function jointAngle(record) {
    if (record.child === legs?.[0]?.foot ||
        record.child === legs?.[1]?.foot) {
        return quaternionToEuler(record.child.body.rotation()).x * DEG -
            globalLinkAngle(record.parent);
    }
    if (record.child === torso) return 0;
    return globalLinkAngle(record.child);
}

function globalLinkAngle(record) {
    const direction = rotateVector(
        point(0, 1, 0), record.body.rotation());
    return Math.atan2(direction.z, -direction.y);
}

function control(dt) {
    for (const leg of legs) {
        if (hasContact(leg.foot)) leg.lastContact = ticks;
        leg.contact = ticks - leg.lastContact <= 3;
        if (leg.contact) {
            const velocity = leg.foot.body.linvel();
            const speedZ = Math.abs(velocity.z);
            if (speedZ > 0.035) slip += speedZ * dt;
        }
    }
    const velocity = torso.body.linvel();
    speed = vectorLength(velocity);
    const pose = torso.body.translation();
    const pitch = quaternionToEuler(torso.body.rotation()).x * DEG;
    const pitchRate = torso.body.angvel().x;
    task.update(dt, legs, { position: pose, pitch }, speed, slip);
    legs.forEach(function (leg, legIndex) {
        const target = task.targets[legIndex];
        const angles = legAngles(-target.z, target.lift);
        leg.joints.forEach(function (motor, jointIndex) {
            const measured = jointIndex === 0
                ? globalLinkAngle(motor.child) -
                    quaternionToEuler(torso.body.rotation()).x * DEG
                : jointIndex === 1
                    ? globalLinkAngle(motor.child) -
                        globalLinkAngle(motor.parent)
                    : quaternionToEuler(motor.child.body.rotation()).x * DEG -
                        globalLinkAngle(motor.parent);
            let rate = (angles[jointIndex] - motor.previous) / dt +
                JOINT_GAIN * (angles[jointIndex] - measured);
            if (jointIndex === 2 && leg.contact) {
                rate += 3 * pitch + 0.7 * pitchRate;
            }
            motor.previous = angles[jointIndex];
            const limitedRate = clamp(rate, -8, 8);
            let coordinate;
            let coordinateRate;
            if (jointIndex === 0) {
                coordinate = (Math.PI - angles[0]);
                coordinateRate = -limitedRate;
            } else if (jointIndex === 1) {
                coordinate = -angles[1];
                coordinateRate = -limitedRate;
            } else {
                coordinate = angles[0] + angles[1] - Math.PI;
                const hipRate = (angles[0] - leg.joints[0].previous) / dt;
                const kneeRate = (angles[1] - leg.joints[1].previous) / dt;
                coordinateRate = hipRate + kneeRate + limitedRate * 0.15;
            }
            motor.joint.configureMotor(
                coordinate, coordinateRate,
                JOINT_STIFFNESS, JOINT_DAMPING);
            motor.joint.setMotorMaxForce(motor.torque);
            motor.child.body.wakeUp();
        });
    });
    ticks++;
}

function stepPhysics(dt) {
    control(dt);
    world.step();
}

function syncVisuals() {
    if (!robot) return;
    const torsoPosition = torso.body.translation();
    const torsoRotation = torso.body.rotation();
    const bodyEntries = robot.bodies.map(function (entry) {
        return entry.record;
    });
    for (const record of bodyEntries) setEntityPose(record.mesh, record.body);
    for (const shape of robot.overlays) {
        setEntityPose(shape.entity, shape.source.body);
    }
    for (const cover of robot.covers) {
        const position = addVector(
            torsoPosition, rotateVector(cover.offset, torsoRotation));
        setPose(cover.entity, position, torsoRotation);
    }
    let totalMass = 0;
    let x = 0;
    let z = 0;
    for (const entry of robot.bodies) {
        if (!entry.mass) continue;
        const position = entry.record.body.translation();
        totalMass += entry.mass;
        x += entry.mass * position.x;
        z += entry.mass * position.z;
    }
    setPose(robot.comMarker, point(x / totalMass, 0.032, z / totalMass));
    let back = Infinity;
    let front = -Infinity;
    legs.forEach(function (leg) {
        const contactAxis = leg.contact;
        leg.foot.mesh.getSceneGraph().isVisible = true;
        if (!contactAxis) return;
        const position = leg.foot.body.translation();
        const rotation = leg.foot.body.rotation();
        for (const end of [-1, 1]) {
            const pointEnd = addVector(position, rotateVector(
                point(0, -ANKLE_HEIGHT, end * SOLE_LENGTH / 2),
                rotation));
            back = Math.min(back, pointEnd.z);
            front = Math.max(front, pointEnd.z);
        }
    });
    robot.supportBar.getSceneGraph().isVisible = front >= back;
    if (front >= back) {
        setPose(robot.supportBar, point(0, 0.012, (front + back) / 2));
        robot.supportBar.scale = Rn.Vector3.fromCopy3(
            1, 1, front - back);
    }
    legs.forEach(function (leg) {
        leg.joints.forEach(function (joint, index) {
            const position = physicalJointPivot(joint);
            const rotation = quaternionFromAxis(point(0, 0, 1), 90);
            setPose(leg.axes[index], position, rotation);
            setPose(leg.hubs[index], position, rotation);
        });
    });
}

function physicalJointPivot(joint) {
    return addVector(joint.child.body.translation(),
        rotateVector(joint.pivotLocal, joint.child.body.rotation()));
}

function updateView() {
    const torsoPosition = torso.body.translation();
    element('phase').textContent =
        paused ? task.phase + ' (paused)' : task.phase;
    element('contacts').textContent = legs.filter(function (leg) {
        return leg.contact;
    }).map(function (leg) { return leg.name; }).join(' + ') || 'Airborne';
    element('count-label').textContent =
        task.balance ? 'Support holds' : 'Steps landed';
    element('count').textContent = task.count + ' / ' +
        (task.balance ? 2 : STEP_COUNT);
    element('time').textContent = task.time.toFixed(2) + ' s';
    element('travel').textContent = torsoPosition.z.toFixed(2) + ' m';
    element('speed').textContent =
        torso.body.linvel().z.toFixed(2) + ' m/s';
    element('slip').textContent = (slip * 1000).toFixed(0) + ' mm';
    element('reason').textContent = task.reason;
    element('renderer-label').textContent = app.renderer;
}

function resetSimulation() {
    app.renderPass.clearEntities();
    disposeEntities(app.engine, robot?.visualEntities || []);
    world?.free();
    world = new RAPIER.World(point(0, GRAVITY, 0));
    world.timestep = DT;
    world.integrationParameters.numSolverIterations = 80;
    world.integrationParameters.numInternalPgsIterations = 4;
    createWorld();
    refreshEntities(app, robot.visualEntities);
    element('pause').textContent = 'Pause';
    element('scenario').value = scenario;
    element('gravity').checked = true;
    element('shapes').checked = true;
    element('axes').checked = true;
    element('guide').checked = true;
    world.gravity = point(0, GRAVITY, 0);
    setVisible(robot.overlays, true);
    legs.forEach(function (leg) { setVisible(leg.axes, true); });
    loop?.reset();
    syncVisuals();
    updateView();
    stage.resetCamera();
}

function forwardSpeed() { return torso.body.linvel().z; }

function ghostFoot(index) {
    legs[index].foot.contactDisabled = true;
    legs[index].foot.collider.setCollisionGroups(0);
    legs[index].foot.body.wakeUp();
}

function counts() {
    return {
        bodies: world.bodies.len(),
        colliders: world.colliders.len(),
        joints: world.impulseJoints.len(),
        renderEntities: robot.visualEntities.length
    };
}

window.sample = {
    DT, LINK_LENGTH, GRAVITY, TORSO_HEIGHT,
    RAPIER_URL, RHODONITE_VERSION, RAPIER_VERSION,
    legAngles, el: element, Rn,
    get app() { return app; },
    get world() { return world; },
    get task() { return task; },
    get legs() { return legs; },
    get torso() { return torso; },
    get bodies() {
        return robot.bodies.map(function (entry) {
            return {
                body: entry.record,
                mesh: entry.record.mesh,
                mass: entry.mass
            };
        });
    },
    get ticks() { return ticks; },
    get slip() { return slip; },
    get speed() { return speed; },
    get paused() { return paused; },
    get renderer() { return app.renderer; },
    forwardSpeed, ghostFoot, resetSimulation,
    stopLoop() { manualMode = true; loop.stop(); },
    startLoop() { manualMode = false; loop.start(); },
    advanceFrame(milliseconds) {
        const running = loop.running;
        loop.start();
        if (!paused) loop.advance(milliseconds / 1000);
        if (!running) loop.stop();
        syncVisuals();
        updateView();
    },
    advanceFixed(seconds, inspect) {
        for (let index = 0; index < Math.round(seconds / DT); index++) {
            stepPhysics(DT);
            if (inspect && inspect(index) === false) break;
        }
        syncVisuals();
        updateView();
    },
    counts
};

function setupControls() {
    element('scenario').addEventListener('change', function (event) {
        scenario = event.target.value;
        resetSimulation();
    });
    element('reset').addEventListener('click', resetSimulation);
    element('pause').addEventListener('click', function () {
        paused = !paused;
        element('pause').textContent = paused ? 'Resume' : 'Pause';
    });
    element('step').addEventListener('click', function () {
        if (!paused) {
            paused = true;
            element('pause').textContent = 'Resume';
        }
        stepPhysics(DT);
        syncVisuals();
        updateView();
    });
    element('gravity').addEventListener('change', function (event) {
        world.gravity = point(
            0, event.target.checked ? GRAVITY : 0, 0);
    });
    element('shapes').addEventListener('change', function (event) {
        setVisible(robot.overlays, event.target.checked);
    });
    element('axes').addEventListener('change', function (event) {
        legs.forEach(function (leg) {
            setVisible(leg.axes, event.target.checked);
        });
    });
    element('guide').addEventListener('change', function (event) {
        robot.comMarker.getSceneGraph().isVisible = event.target.checked;
        robot.supportBar.getSceneGraph().isVisible = event.target.checked;
    });
}

async function init() {
    await loadRapier();
    app = await createApp(canvas,
        new URLSearchParams(location.search).get('renderer') || 'auto');
    stage = createStage(app, canvas);
    createMaterials();
    loop = new FixedStepLoop(DT, stepPhysics);
    resetSimulation();
    setupControls();
    app.engine.startRenderLoop(function (time) {
        if (!lastFrameTime) lastFrameTime = time;
        const delta = Math.min((time - lastFrameTime) / 1000, 0.1);
        lastFrameTime = time;
        if (!manualMode && !paused) loop.advance(delta);
        syncVisuals();
        updateView();
        render(app);
    });
    element('status').textContent =
        app.renderer + ' | Rhodonite ' + RHODONITE_VERSION +
        ' | Rapier ' + RAPIER_VERSION + ' | Physics: 240 Hz';
    element('controls').disabled = false;
}

init().catch(reportError);
