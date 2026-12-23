import { THREE, loadPhysX, physxVersion, shapeCount, PhysicsWorld, Articulation, createStage, material, syncObject,
    disposeObject, objectCount, leftHandedView, bodyPose, bodyVelocity, pointFromLeftHanded, pointToLeftHanded,
    rotationFromLeftHanded, axisFromLeftHanded } from '../physx-common.js';

const DT = 1 / 240;
const ANKLE_HEIGHT = 0.045;
const HIP_HEIGHT = HIP_TO_ANKLE + ANKLE_HEIGHT;
const TORSO_HEIGHT = HIP_HEIGHT + 0.22;
// walking_task.js, a classic script, reads this height as a global.
window.TORSO_HEIGHT = TORSO_HEIGHT;
const SOLE_LENGTH = 0.40;
const SOLE_WIDTH = 0.15;
// Distance of a hip from the middle of the torso.
const HIP_SIDE = 0.135;
// The sole is light compared with the body it carries, and the contact solver
// yields under ankle torque when its rotational inertia is that small. A geared
// ankle drive adds reflected inertia; this factor stands in for it.
const SOLE_INERTIA_SCALE = 10;
// Joint position gain (1/s). The commanded joint rate does the tracking; a
// stiff position loop makes the legs fight each other while both feet are down.
const JOINT_GAIN = 3;
// Scenarios without the planar guide.
const UNGUIDED = ['free-walk', 'pushed-walk', 'locked-roll', 'free'];
// The walk without the guide has roll joints in the hips and ankles. A bracket
// between the two axes joins them; its mass (kg) comes out of the thigh or the
// shin. Range (rad) and torque (N m) of the roll joints.
const BRACKET_SIZE = 0.09;
const BRACKET_MASS = 0.15;
const ROLL_LIMITS = [-0.5, 0.5];
const HIP_ROLL_TORQUE = 90;
const ANKLE_ROLL_TORQUE = 65;
const MASSES = { torso: 5, hip: BRACKET_MASS, thigh: 0.75, shin: 0.5, ankle: BRACKET_MASS, sole: 0.55 };
// Contact offset (m) of the soles and the floor: a touch is reported within
// the sum of two offsets, so a lifted sole does not count as standing.
const CONTACT_OFFSET = 0.002;
// Solver iterations (position, velocity) of the robot.
const SOLVER_ITERATIONS = [32, 8];
const GRAVITY = -9.81;
const DEG = Math.PI / 180;
const el = id => document.getElementById(id);
const canvas = el('c');
let stage, world, group, torso, torsoBody, legs, task, comMarker, captureMarker, supportBar, supportMaterial;
let bodies, ticks, slip, speed, paused;
let scenario = 'free-walk';
// Balance control of the walk without the guide, null in the other scenarios.
let balance = null;
let running = false;
let lastFrame = null;

function rotate(vector, rotation) {
    const out = new LeftHanded.Vector3();
    vector.rotateByQuaternionToRef(rotation, out);
    return out;
}

function boxMesh(width, height, depth, mat) {
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(width, height, depth), mat);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    return mesh;
}

// Angular velocity about X in the left-handed frame (a mirrored axial vector).
function pitchRateOf(body) {
    return -body.actor.getAngularVelocity().x;
}

// The torso is the root of a floating articulation, and each leg is a chain
// of three revolute joints about X (hip, knee, ankle) with torque-limited
// velocity drives. A joint position is 0 in the home pose the leg is built
// in. Collision groups as in the Babylon.js sample: 1 torso, 2 legs (no
// collisions), 4 soles, 8 floor.
function createRobot() {
    const articulation = new Articulation(world, SOLVER_ITERATIONS, true);
    const shell = material('#294258');
    const trim = material('#e6eff4');
    torsoBody = articulation.addLink('Torso', null, new THREE.Vector3(0, TORSO_HEIGHT, 0), new THREE.Quaternion(), 5,
        [{ type: 'box', size: [0.43, 0.48, 0.23], friction: 0.9, group: 1, mask: 8 }], [0, 0]);
    const torsoMesh = boxMesh(0.43, 0.48, 0.23, shell);
    group.add(torsoMesh);
    bodies.push({ body: torsoBody, mesh: torsoMesh, mass: 5 });
    // The head and arm covers belong to the lumped torso body.
    function cover(size, position, mat) {
        const mesh = boxMesh(size[0], size[1], size[2], mat);
        mesh.position.copy(pointFromLeftHanded(new LeftHanded.Vector3(position[0], position[1], position[2])));
        torsoMesh.add(mesh);
    }
    cover([0.24, 0.20, 0.22], [0, 0.36, 0], trim);
    cover([0.20, 0.075, 0.03], [0, 0.37, 0.109], shell);
    for (const side of [-1, 1]) {
        cover([0.105, 0.35, 0.13], [side * 0.28, 0.015, 0], trim);
    }
    legs = [createLeg(articulation, 'Left', -HIP_SIDE, '#327ca0', shell), createLeg(articulation, 'Right', HIP_SIDE, '#dc8550', shell)];
    articulation.finish();
    // The soles and brackets are light; their inertia is scaled after PhysX
    // computed it.
    for (const light of legs.flatMap(leg => leg.lightBodies)) {
        const actor = light.actor;
        const moments = actor.getMassSpaceInertiaTensor();
        const scaled = new world.PhysX.PxVec3(moments.x * SOLE_INERTIA_SCALE, moments.y * SOLE_INERTIA_SCALE,
            moments.z * SOLE_INERTIA_SCALE);
        actor.setMassSpaceInertiaTensor(scaled);
        world.PhysX.destroy(scaled);
    }
    torso = leftHandedView(torsoBody);
    return articulation;
}

function createLeg(articulation, name, x, color, hubMaterial) {
    const home = legAngles(0, 0);
    const mat = material(color);
    const hip = new LeftHanded.Vector3(x, HIP_HEIGHT, 0);
    const lowFriction = scenario === 'low-friction';
    // A turn about +X of the left-handed frame is a turn about -X here.
    const axis = axisFromLeftHanded(LeftHanded.Axis.X);
    const rollAxis = axisFromLeftHanded(new LeftHanded.Vector3(0, 0, 1));
    const joints = [];
    const lightBodies = [];
    function joint(kind, child, pivot, homeAngle, limits, torque, roll = false) {
        const record = articulation.revoluteFromBuild(child.body, pointFromLeftHanded(pivot), roll ? rollAxis : axis, {
            min: (limits[0] - homeAngle) / DEG, max: (limits[1] - homeAngle) / DEG,
            torque: scenario === 'low-torque' ? 1 : torque
        });
        const hub = new THREE.Mesh(new THREE.CylinderGeometry(0.0525, 0.0525, 0.18, 24), hubMaterial);
        hub.position.copy(pointFromLeftHanded(pivot)).sub(child.body.position).applyQuaternion(child.body.rotation.clone().invert());
        if (roll) hub.rotation.x = Math.PI / 2;
        else hub.rotation.z = Math.PI / 2;
        child.mesh.add(hub);
        joints.push({ kind: kind, record: record, home: homeAngle, previous: homeAngle });
    }
    function link(part, parent, top, angle, width, mass) {
        const rotation = LeftHanded.Quaternion.RotationAxis(LeftHanded.Axis.X, angle);
        const offset = rotate(new LeftHanded.Vector3(0, -LINK_LENGTH, 0), rotation);
        const body = articulation.addLink(name + part, parent, pointFromLeftHanded(top.add(offset.scale(0.5))),
            rotationFromLeftHanded(rotation), mass, [{ type: 'box', size: [width, LINK_LENGTH, width], friction: 0.9, group: 2, mask: 0 }],
            [0, 0]);
        const mesh = boxMesh(width, LINK_LENGTH, width, mat);
        group.add(mesh);
        bodies.push({ body: body, mesh: mesh, mass: mass });
        return { body: body, mesh: mesh, end: top.add(offset) };
    }
    function bracket(part, parent, position) {
        const body = articulation.addLink(name + part, parent, pointFromLeftHanded(position), new THREE.Quaternion(),
            BRACKET_MASS, [{ type: 'box', size: [BRACKET_SIZE, BRACKET_SIZE, BRACKET_SIZE], friction: 0.9, group: 2, mask: 0 }], [0, 0]);
        const mesh = boxMesh(BRACKET_SIZE, BRACKET_SIZE, BRACKET_SIZE, mat);
        group.add(mesh);
        bodies.push({ body: body, mesh: mesh, mass: BRACKET_MASS });
        lightBodies.push(body);
        return { body: body, mesh: mesh };
    }
    let hipParent = torsoBody;
    if (balance) {
        const hipBracket = bracket(' hip bracket', torsoBody, hip);
        joint('hipRoll', hipBracket, hip, 0, ROLL_LIMITS, HIP_ROLL_TORQUE, true);
        hipParent = hipBracket.body;
    }
    const thigh = link(' thigh', hipParent, hip, home[0], 0.115, balance ? MASSES.thigh : 0.9);
    joint('hip', thigh, hip, home[0], [-1.55, 0.8], 90);
    const shin = link(' shin', thigh.body, thigh.end, home[0] + home[1], 0.095, balance ? MASSES.shin : 0.65);
    joint('knee', shin, thigh.end, home[1], [0, 2.5], 80);
    let ankleBracket = null;
    if (balance) {
        ankleBracket = bracket(' ankle bracket', shin.body, shin.end);
        joint('ankle', ankleBracket, shin.end, home[2], [-1.55, 1.2], 65);
    }
    const footBody = articulation.addLink(name + ' sole', ankleBracket ? ankleBracket.body : shin.body, pointFromLeftHanded(shin.end), new THREE.Quaternion(), 0.55,
        [{ type: 'box', size: [SOLE_WIDTH, 2 * ANKLE_HEIGHT, SOLE_LENGTH], friction: lowFriction ? 0.003 : 0.95, group: 4, mask: 8,
            report: true, contactOffset: CONTACT_OFFSET }], [0, 0]);
    const footMesh = boxMesh(SOLE_WIDTH, 2 * ANKLE_HEIGHT, SOLE_LENGTH, mat);
    group.add(footMesh);
    bodies.push({ body: footBody, mesh: footMesh, mass: 0.55 });
    lightBodies.push(footBody);
    const sole = { body: footBody, mesh: footMesh };
    if (balance) joint('ankleRoll', sole, shin.end, 0, ROLL_LIMITS, ANKLE_ROLL_TORQUE, true);
    else joint('ankle', sole, shin.end, home[2], [-1.55, 1.2], 65);
    return { name: name, footBody: footBody, foot: leftHandedView(footBody), footMesh: footMesh, mat: mat, contact: false,
        lastContact: -100, joints: joints, lightBodies: lightBodies };
}

function createWorld() {
    balance = ['free-walk', 'pushed-walk'].includes(scenario) ? HumanoidBalance.create({
        hipToAnkle: HIP_TO_ANKLE, link: LINK_LENGTH, hipSide: HIP_SIDE, sole: { x: SOLE_WIDTH / 2, z: SOLE_LENGTH / 2 },
        ankleHeight: ANKLE_HEIGHT, torsoHeight: TORSO_HEIGHT, masses: MASSES
    }, { steps: STEP_COUNT, swing: SWING_SECONDS, shift: SHIFT_SECONDS },
    scenario === 'pushed-walk' ? { pushes: HumanoidBalance.pushedWalk } : {}) : null;
    HumanoidBalance.setupPushes(balance);
    world = new PhysicsWorld(GRAVITY, DT);
    group = new THREE.Group();
    stage.scene.add(group);
    bodies = [];
    const floorFriction = scenario === 'low-friction' ? 0.003 : 0.95;
    const floor = world.addStatic('Floor', new THREE.Vector3(0, -0.1, 0), new THREE.Quaternion(),
        [{ type: 'box', size: [8, 0.2, 10], friction: floorFriction, group: 8, mask: 1 | 4, contactOffset: CONTACT_OFFSET }]);
    const articulation = createRobot();
    if (!UNGUIDED.includes(scenario)) {
        // The planar guide: a joint to the world keeps the torso in the
        // sagittal plane (no sideways drift, yaw or roll).
        world.addD6Joint(null, torsoBody, new THREE.Vector3(0, TORSO_HEIGHT, 0), new THREE.Quaternion(), ['eY', 'eZ', 'eTWIST']);
    }
    world.onContact(function (body, other, events) {
        if (other !== floor || (!events.found && !events.persists)) {
            return;
        }
        for (const leg of legs) {
            if (body === leg.footBody) {
                leg.lastContact = ticks;
            }
        }
    });
    supportMaterial = material('#27836f');
    comMarker = new THREE.Mesh(new THREE.SphereGeometry(0.029, 16, 12), material('#ac287b'));
    captureMarker = new THREE.Mesh(new THREE.SphereGeometry(0.022, 16, 12), material('#f2b500'));
    supportBar = boxMesh(0.032, 0.012, 1, material('#167856'));
    // Keep the floor diagnostics visible through the near leg in side view.
    for (const marker of [comMarker, captureMarker, supportBar]) {
        marker.renderOrder = 1;
        marker.material.depthTest = false;
        group.add(marker);
    }
    ticks = 0;
    slip = 0;
    speed = 0;
    task = new WalkingTask(scenario);
    if (balance) task.leanSeconds = balance.settings.leanSeconds;
    setupBalanceTrial(task, scenario === 'free');
    world.robot = articulation;
    world.before.push(control);
}

function control() {
    for (const leg of legs) {
        leg.contact = ticks - leg.lastContact <= 3;
        if (leg.contact) {
            const velocity = bodyVelocity(leg.footBody);
            // Only a robot without the guide can slip sideways.
            const sliding = UNGUIDED.includes(scenario) ? Math.hypot(velocity.x, velocity.z) : Math.abs(velocity.z);
            if (sliding > 0.035) slip += sliding * DT;
        }
    }
    speed = bodyVelocity(torsoBody).length();
    if (scenario === 'free') {
        balanceStep(task, DT, torso.position, torso.rotationQuaternion.toEulerAngles().z, impulse => pushTorso(impulse, 0));
    } else {
        if (UNGUIDED.includes(scenario)) task.tilt = HumanoidBalance.attitude(torso.rotationQuaternion).roll;
        task.update(DT, legs, torso, speed, slip);
    }
    if (balance) {
        driveFreeWalk();
        ticks++;
        return;
    }
    const pitch = torso.rotationQuaternion.toEulerAngles().x;
    const pitchRate = pitchRateOf(torsoBody);
    legs.forEach((leg, i) => {
        const target = task.targets[i];
        const angles = legAngles(target.z, target.lift);
        leg.joints.forEach((motor, j) => {
            const measured = motor.home + Articulation.angle(motor.record) * DEG;
            let rate = (angles[j] - motor.previous) / DT + JOINT_GAIN * (angles[j] - measured);
            // Against a planted sole, increasing ankle rotation pitches the torso back.
            if (j === 2 && leg.contact) rate += 3 * pitch + 0.7 * pitchRate;
            motor.previous = angles[j];
            Articulation.setVelocity(motor.record, Math.min(Math.max(rate, -8), 8));
        });
    });
    ticks++;
}

// Impulse (N s) on the centre of the torso, in the frame of the task.
function pushTorso(x, z) {
    const px = world.PhysX;
    const force = new px.PxVec3(x / DT, 0, -z / DT);
    torsoBody.actor.addForce(force, px.PxForceModeEnum.eFORCE, true);
    px.destroy(force);
}

// Joint speeds of the walk without the guide.
function driveFreeWalk() {
    const push = balance.impulse(DT, task);
    if (push) pushTorso(push.x, push.z);
    // Mirrored, a turn about X or Y changes sign.
    const spin = torsoBody.actor.getAngularVelocity();
    const levels = balance.update(DT, task, {
        bodies: bodies.map(entry => {
            const position = bodyPose(entry.body).position;
            const velocity = bodyVelocity(entry.body);
            return { mass: entry.mass, position: { x: position.x, z: -position.z }, velocity: { x: velocity.x, z: -velocity.z } };
        }),
        feet: legs.map(leg => ({ position: leg.foot.position, contact: leg.contact })),
        rotation: torso.rotationQuaternion,
        spin: { x: -spin.x, y: -spin.y, z: spin.z }
    });
    legs.forEach((leg, i) => {
        const joints = balance.joints(i, DT, levels, leg.contact, legAngles);
        for (const motor of leg.joints) {
            const joint = joints[motor.kind];
            const measured = motor.home + Articulation.angle(motor.record) * DEG;
            const rate = joint.speed + JOINT_GAIN * (joint.angle - measured);
            Articulation.setVelocity(motor.record, Math.min(Math.max(rate, -8), 8));
        }
    });
}

function updateView() {
    showBalanceTrial(task);
    for (const entry of bodies) {
        syncObject(entry.body.actor, entry.mesh);
    }
    // The floor projection includes the torso, both thighs, shins and feet.
    let mass = 0, x = 0, z = 0;
    for (const entry of bodies) {
        const position = bodyPose(entry.body).position;
        mass += entry.mass;
        x += entry.mass * position.x;
        z += entry.mass * position.z;
    }
    comMarker.position.set(x / mass, 0.032, z / mass);
    captureMarker.visible = Boolean(balance) && task.phase !== 'Failed';
    if (balance) captureMarker.position.set(balance.state.capture.x, 0.036, -balance.state.capture.z);
    let back = Infinity, front = -Infinity;
    for (const leg of legs) {
        leg.footMesh.material = leg.contact ? supportMaterial : leg.mat;
        if (!leg.contact) continue;
        const foot = leg.foot.position;
        const footRotation = leg.foot.rotationQuaternion;
        for (const end of [-1, 1]) {
            const sole = rotate(new LeftHanded.Vector3(0, -ANKLE_HEIGHT, end * SOLE_LENGTH / 2), footRotation);
            back = Math.min(back, foot.z + sole.z);
            front = Math.max(front, foot.z + sole.z);
        }
    }
    supportBar.visible = front >= back;
    if (front >= back) {
        supportBar.position.set(comMarker.position.x, 0.012, -(front + back) / 2);
        supportBar.scale.z = front - back;
    }
    const torsoPosition = torso.position;
    el('phase').textContent = paused ? task.phase + ' (paused)' : task.phase;
    el('contacts').textContent = legs.filter(leg => leg.contact).map(leg => leg.name).join(' + ') || 'Airborne';
    el('count-label').textContent = task.balance ? 'Support holds' : 'Steps landed';
    el('count').textContent = task.count + ' / ' + (task.balance ? 2 : STEP_COUNT);
    el('time').textContent = task.time.toFixed(2) + ' s';
    el('travel').textContent = torsoPosition.z.toFixed(2) + ' m';
    el('speed').textContent = forwardSpeed().toFixed(2) + ' m/s';
    const lean = HumanoidBalance.attitude(torso.rotationQuaternion);
    el('roll').textContent = (lean.roll / DEG).toFixed(1) + '°';
    el('course').textContent = (lean.yaw / DEG).toFixed(1) + '° / ' + (torsoPosition.x * 1000).toFixed(0) + ' mm';
    HumanoidBalance.showPushes(balance);
    el('slip').textContent = (slip * 1000).toFixed(0) + ' mm';
    el('reason').textContent = task.reason;
}

// Forward speed of the torso (m/s, +Z of the left-handed frame).
function forwardSpeed() {
    return pointToLeftHanded(bodyVelocity(torsoBody)).z;
}

function frame(time) {
    if (!running) {
        return;
    }
    try {
        world.advance(lastFrame === null ? 0 : time - lastFrame);
        lastFrame = time;
        updateView();
        stage.render();
        requestAnimationFrame(frame);
    } catch (error) {
        console.error(error);
        el('status').textContent = 'Simulation error: ' + error.message;
        running = false;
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
    if (world) {
        stage.scene.remove(group);
        disposeObject(group);
        world.release();
    }
    paused = false;
    createWorld();
    el('pause').textContent = 'Pause';
    updateView();
}

// Lets the airborne sole pass through the floor, for the missing-touchdown
// test. PhysX applies a new filter to an existing contact pair only after
// resetFiltering.
function ghostFoot(index) {
    const shape = legs[index].footBody.shapes[0].shape;
    const filter = new world.PhysX.PxFilterData(4, 0, 0, 0);
    shape.setSimulationFilterData(filter);
    world.PhysX.destroy(filter);
    world.scene.resetFiltering(legs[index].footBody.actor);
}

// The state and functions that tests/threejs-physx/humanoid_robot.js uses.
window.sample = {
    DT: DT,
    GRAVITY: GRAVITY,
    el: el,
    get world() { return world; },
    get task() { return task; },
    get balance() { return balance; },
    get legs() { return legs; },
    get torso() { return torso; },
    get bodies() { return bodies; },
    get ticks() { return ticks; },
    get slip() { return slip; },
    get speed() { return speed; },
    get paused() { return paused; },
    forwardSpeed: forwardSpeed,
    ghostFoot: ghostFoot,
    resetSimulation: resetSimulation,
    startLoop: startLoop,
    stopLoop: stopLoop,
    advanceFrame: function (milliseconds) { world.advance(milliseconds); },
    get stage() { return stage; },
    counts: function () {
        return { shapes: shapeCount(), bodies: bodies.length, objects: objectCount(stage.scene) };
    }
};

async function init() {
    stage = createStage(canvas, { alpha: 0.34, beta: 1.33, radius: 3.2, minDistance: 1.8, maxDistance: 7,
        target: pointFromLeftHanded(new LeftHanded.Vector3(0, 0.72, 0.35)) });
    stage.controls.maxPolarAngle = 1.55;
    await loadPhysX();
    const gl = stage.renderer.getContext();
    el('status').textContent = (gl instanceof WebGL2RenderingContext ? 'WebGL 2' : 'WebGL 1') +
        ' | PhysX ' + physxVersion() + ' | Physics: 240 Hz';
    resetSimulation();
    el('scenario').onchange = event => { scenario = event.target.value; resetSimulation(); };
    el('reset').onclick = resetSimulation;
    el('pause').onclick = () => {
        paused = !paused;
        world.enabled = !paused;
        el('pause').textContent = paused ? 'Resume' : 'Pause';
    };
    el('step').onclick = () => {
        if (!paused) el('pause').click();
        world.step();
        updateView();
    };
    el('controls').disabled = false;
    startLoop();
}

init().catch(error => {
    console.error(error);
    el('status').textContent = 'Simulation error: ' + error.message;
});
