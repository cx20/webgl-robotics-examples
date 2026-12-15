const DT = 1 / 240;
const ANKLE_HEIGHT = 0.045;
const HIP_HEIGHT = HIP_TO_ANKLE + ANKLE_HEIGHT;
const TORSO_HEIGHT = HIP_HEIGHT + 0.22;
const SOLE_LENGTH = 0.40;
// The sole is light compared with the body it carries, and the contact solver
// yields under ankle torque when its rotational inertia is that small. A geared
// ankle drive adds reflected inertia; this factor stands in for it.
const SOLE_INERTIA_SCALE = 10;
// Joint position gain (1/s). The commanded joint rate does the tracking; a
// stiff position loop makes the legs fight each other while both feet are down.
const JOINT_GAIN = 3;
const A = BABYLON.PhysicsConstraintAxis;
const V = BABYLON.Vector3;
const el = id => document.getElementById(id);
let canvas = el('c');
let engine, havok, scene, camera, torso, legs, task, comMarker, supportBar, supportMaterial;
let bodies, constraints, ticks, slip, speed, paused;
let scenario = 'normal';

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
                document.getElementById('status').textContent = 'WebGPU | Havok | Physics: 240 Hz';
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
        ' | Havok | Physics: 240 Hz' + (fallback ? ' | ' + fallback + '; using WebGL.' : '');
    return glEngine;
}

function material(name, hex) {
    const mat = new BABYLON.StandardMaterial(name, scene);
    mat.diffuseColor = BABYLON.Color3.FromHexString(hex);
    mat.specularColor.set(0.15, 0.15, 0.15);
    return mat;
}

function box(name, width, height, depth, mat) {
    const mesh = BABYLON.MeshBuilder.CreateBox(name, { width, height, depth }, scene);
    mesh.material = mat;
    return mesh;
}

// Havok rounds the edges of a box or cylinder shape, and the physics viewer
// draws only the core of the shape, smaller by the radius of the edges on
// every side: 15 mm for a box and 5% of its smallest dimension for a
// cylinder. A convex hull has a radius of 1.5% of its smallest dimension, so
// the boxes and cylinders of this sample are convex hulls. A cylinder shape
// of Havok is a prism with 16 sides, and so is its hull here. The body keeps
// the mass properties of the box or the cylinder.
function hullAggregate(mesh, shapeType, options, currentScene) {
    const size = mesh.getBoundingInfo().boundingBox.extendSize.scale(2);
    const round = shapeType === BABYLON.PhysicsShapeType.CYLINDER;
    const source = round
        ? BABYLON.MeshBuilder.CreateCylinder('hull-source',
            { diameter: size.x, height: size.y, tessellation: 16 }, currentScene)
        : mesh;
    const aggregate = new BABYLON.PhysicsAggregate(mesh, BABYLON.PhysicsShapeType.CONVEX_HULL,
        Object.assign({}, options, { mesh: source }), currentScene);
    if (round) {
        source.dispose();
    }
    if (options.mass > 0) {
        const x = size.x * size.x;
        const y = size.y * size.y;
        const z = size.z * size.z;
        // Havok takes the moments of inertia for a mass of 1.
        aggregate.body.setMassProperties({
            mass: options.mass,
            centerOfMass: BABYLON.Vector3.Zero(),
            inertia: round
                ? new BABYLON.Vector3((3 * x / 4 + y) / 12, x / 8, (3 * x / 4 + y) / 12)
                : new BABYLON.Vector3((y + z) / 12, (x + z) / 12, (x + y) / 12),
            inertiaOrientation: BABYLON.Quaternion.Identity()
        });
    }
    return aggregate;
}

function rigid(mesh, mass, group, mask, friction = 0.9) {
    const aggregate = hullAggregate(mesh, BABYLON.PhysicsShapeType.BOX,
        { mass, friction, restitution: 0 }, scene);
    aggregate.shape.filterMembershipMask = group;
    aggregate.shape.filterCollideMask = mask;
    if (mass) {
        scene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(aggregate.body,
            BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
    }
    bodies.push({ aggregate, mesh, mass });
    return aggregate.body;
}

function rotate(vector, rotation) {
    const out = new V();
    vector.rotateByQuaternionToRef(rotation, out);
    return out;
}

function local(mesh, direction) {
    return rotate(direction, mesh.rotationQuaternion.conjugate());
}

function joint(parent, child, pivot, home, limits, torque) {
    const locked = [A.LINEAR_X, A.LINEAR_Y, A.LINEAR_Z, A.ANGULAR_Y, A.ANGULAR_Z]
        .map(axis => ({ axis, minLimit: 0, maxLimit: 0 }));
    const constraint = new BABYLON.Physics6DoFConstraint({
        pivotA: local(parent, pivot.subtract(parent.position)),
        pivotB: local(child, pivot.subtract(child.position)),
        axisA: local(parent, BABYLON.Axis.X), axisB: local(child, BABYLON.Axis.X),
        perpAxisA: local(parent, BABYLON.Axis.Y), perpAxisB: local(child, BABYLON.Axis.Y),
        collision: false
    }, locked.concat({ axis: A.ANGULAR_X, minLimit: limits[0] - home, maxLimit: limits[1] - home }), scene);
    parent.physicsBody.addConstraint(child.physicsBody, constraint);
    constraint.setAxisMotorType(A.ANGULAR_X, BABYLON.PhysicsConstraintMotorType.VELOCITY);
    constraint.setAxisMotorMaxForce(A.ANGULAR_X, scenario === 'low-torque' ? 1 : torque);
    constraints.push(constraint);
    const hub = BABYLON.MeshBuilder.CreateCylinder(child.name + ' pivot', {
        diameter: 0.105, height: 0.18, tessellation: 24
    }, scene);
    hub.parent = child;
    hub.position.copyFrom(local(child, pivot.subtract(child.position)));
    hub.rotation.z = Math.PI / 2;
    hub.material = torso.material;
    return { parent, child, constraint, previous: home };
}

function createLeg(name, x, mat, floor) {
    const home = legAngles(0, 0);
    const hip = new V(x, HIP_HEIGHT, 0);
    function link(part, top, angle, width, mass) {
        const mesh = box(name + part, width, LINK_LENGTH, width, mat);
        mesh.rotationQuaternion = BABYLON.Quaternion.RotationAxis(BABYLON.Axis.X, angle);
        const offset = rotate(new V(0, -LINK_LENGTH, 0), mesh.rotationQuaternion);
        mesh.position.copyFrom(top.add(offset.scale(0.5)));
        rigid(mesh, mass, 2, 0);
        return { mesh, end: top.add(offset) };
    }
    const thigh = link(' thigh', hip, home[0], 0.115, 0.9);
    const shin = link(' shin', thigh.end, home[0] + home[1], 0.095, 0.65);
    const foot = box(name + ' sole', 0.15, 2 * ANKLE_HEIGHT, SOLE_LENGTH, mat);
    foot.position.copyFrom(shin.end);
    foot.rotationQuaternion = BABYLON.Quaternion.Identity();
    const body = rigid(foot, 0.55, 4, 8, scenario === 'low-friction' ? 0.003 : 0.95);
    const properties = body.getMassProperties();
    body.setMassProperties({
        mass: properties.mass,
        centerOfMass: properties.centerOfMass,
        inertia: properties.inertia.scale(SOLE_INERTIA_SCALE),
        inertiaOrientation: properties.inertiaOrientation
    });
    const leg = { name, foot, mat, contact: false, lastContact: -100, joints: [
        joint(torso, thigh.mesh, hip, home[0], [-1.55, 0.8], 90),
        joint(thigh.mesh, shin.mesh, thigh.end, home[1], [0, 2.5], 80),
        joint(shin.mesh, foot, shin.end, home[2], [-1.55, 1.2], 65)
    ] };
    body.setCollisionCallbackEnabled(true);
    body.getCollisionObservable().add(event => {
        if (event.collidedAgainst === floor) leg.lastContact = ticks;
    });
    return leg;
}

function createScene() {
    scene = new BABYLON.Scene(engine);
    scene.clearColor = BABYLON.Color4.FromHexString('#edf2f6ff');
    scene.enablePhysics(new V(0, -9.81, 0), new BABYLON.HavokPlugin(false, havok));
    scene.getPhysicsEngine().setTimeStep(DT);
    scene.getPhysicsEngine().setSubTimeStep(DT * 1000);
    camera = new BABYLON.ArcRotateCamera('Side view', 0.34, 1.33, 3.2, new V(0, 0.72, 0.35), scene);
    camera.attachControl(canvas, true);
    camera.lowerRadiusLimit = 1.8;
    camera.upperRadiusLimit = 7;
    camera.upperBetaLimit = 1.55;
    const sky = new BABYLON.HemisphericLight('Sky', new V(0, 1, 0), scene);
    sky.intensity = 0.72;
    const sun = new BABYLON.DirectionalLight('Sun', new V(-1, -2, 1), scene);
    sun.position.set(2, 4, -2);
    sun.intensity = 0.58;
    const shadow = new BABYLON.ShadowGenerator(1024, sun);
    shadow.usePercentageCloserFiltering = true;
    bodies = [];
    constraints = [];
    const ground = box('Floor', 8, 0.2, 10, material('Floor', '#636b76'));
    ground.position.y = -0.1;
    ground.receiveShadows = true;
    ground.rotationQuaternion = BABYLON.Quaternion.Identity();
    const floor = rigid(ground, 0, 8, 1 | 4, scenario === 'low-friction' ? 0.003 : 0.95);
    const marks = [];
    for (let i = -8; i <= 8; i++) {
        marks.push([new V(-3, 0.002, i / 2), new V(3, 0.002, i / 2)]);
        marks.push([new V(i / 2, 0.002, -4), new V(i / 2, 0.002, 4)]);
    }
    const grid = BABYLON.MeshBuilder.CreateLineSystem('Half-meter grid', { lines: marks }, scene);
    grid.color = BABYLON.Color3.FromHexString('#a3b1c2');

    const shell = material('Shell', '#294258');
    const trim = material('Trim', '#e6eff4');
    torso = box('Torso', 0.43, 0.48, 0.23, shell);
    torso.position.y = TORSO_HEIGHT;
    torso.rotationQuaternion = BABYLON.Quaternion.Identity();
    rigid(torso, 5, 1, 8);
    // The head and arm covers belong to the lumped torso body.
    function cover(name, size, position, mat) {
        const mesh = box(name, ...size, mat);
        mesh.parent = torso;
        mesh.position.set(...position);
    }
    cover('Head', [0.24, 0.20, 0.22], [0, 0.36, 0], trim);
    cover('Visor', [0.20, 0.075, 0.03], [0, 0.37, 0.109], shell);
    for (const side of [-1, 1]) {
        cover('Arm cover', [0.105, 0.35, 0.13], [side * 0.28, 0.015, 0], trim);
    }
    if (scenario !== 'free') {
        // Use the static floor as the reference frame for the planar guide.
        const guide = new BABYLON.Physics6DoFConstraint({
            pivotA: torso.position.subtract(ground.position), pivotB: V.Zero(),
            axisA: BABYLON.Axis.X, axisB: BABYLON.Axis.X,
            perpAxisA: BABYLON.Axis.Y, perpAxisB: BABYLON.Axis.Y,
            collision: true
        }, [A.LINEAR_X, A.ANGULAR_Y, A.ANGULAR_Z].map(axis => ({ axis, minLimit: 0, maxLimit: 0 })), scene);
        floor.addConstraint(torso.physicsBody, guide);
        constraints.push(guide);
    }
    legs = [createLeg('Left', -0.135, material('Left leg', '#327ca0'), floor),
        createLeg('Right', 0.135, material('Right leg', '#dc8550'), floor)];
    for (const body of bodies) {
        if (body.mass) shadow.addShadowCaster(body.mesh);
    }
    supportMaterial = material('Supporting sole', '#27836f');
    comMarker = BABYLON.MeshBuilder.CreateSphere('Projected center of mass', { diameter: 0.058 }, scene);
    comMarker.material = material('Center of mass', '#ac287b');
    supportBar = box('Support interval', 0.032, 0.012, 1, material('Support', '#167856'));
    // Keep the floor diagnostics visible through the near leg in side view.
    supportBar.renderingGroupId = 1;
    comMarker.renderingGroupId = 1;
    ticks = 0;
    slip = 0;
    speed = 0;
    task = new WalkingTask(scenario);
    setupBalanceTrial(task, scenario === 'free');
    scene.onBeforePhysicsObservable.add(control);
    scene.onBeforeRenderObservable.add(updateView);
}

function control() {
    for (const leg of legs) {
        leg.contact = ticks - leg.lastContact <= 3;
        if (leg.contact) {
            const vz = Math.abs(leg.foot.physicsBody.getLinearVelocity().z);
            if (vz > 0.035) slip += vz * DT;
        }
    }
    speed = torso.physicsBody.getLinearVelocity().length();
    if (scenario === 'free') {
        balanceStep(task, DT, torso.position, torso.rotationQuaternion.toEulerAngles().z, impulse => {
            torso.physicsBody.applyImpulse(new V(impulse, 0, 0), torso.position);
        });
    } else {
        task.update(DT, legs, torso, speed, slip);
    }
    const pitch = torso.rotationQuaternion.toEulerAngles().x;
    const pitchRate = torso.physicsBody.getAngularVelocity().x;
    legs.forEach((leg, i) => {
        const target = task.targets[i];
        const angles = legAngles(target.z, target.lift);
        leg.joints.forEach((motor, j) => {
            const measured = motor.child.rotationQuaternion.toEulerAngles().x -
                motor.parent.rotationQuaternion.toEulerAngles().x;
            let rate = (angles[j] - motor.previous) / DT + JOINT_GAIN * (angles[j] - measured);
            // Against a planted sole, increasing ankle rotation pitches the torso back.
            if (j === 2 && leg.contact) rate += 3 * pitch + 0.7 * pitchRate;
            motor.previous = angles[j];
            motor.constraint.setAxisMotorTarget(A.ANGULAR_X, BABYLON.Scalar.Clamp(rate, -8, 8));
        });
    });
    ticks++;
}

function updateView() {
    showBalanceTrial(task);
    // The floor projection includes the torso, both thighs, shins and feet.
    let mass = 0, x = 0, z = 0;
    for (const body of bodies) {
        mass += body.mass;
        x += body.mass * body.mesh.position.x;
        z += body.mass * body.mesh.position.z;
    }
    comMarker.position.set(x / mass, 0.032, z / mass);
    let back = Infinity, front = -Infinity;
    for (const leg of legs) {
        leg.foot.material = leg.contact ? supportMaterial : leg.mat;
        if (!leg.contact) continue;
        for (const end of [-1, 1]) {
            const sole = rotate(new V(0, -ANKLE_HEIGHT, end * SOLE_LENGTH / 2), leg.foot.rotationQuaternion);
            back = Math.min(back, leg.foot.position.z + sole.z);
            front = Math.max(front, leg.foot.position.z + sole.z);
        }
    }
    supportBar.setEnabled(front >= back);
    if (front >= back) {
        supportBar.position.set(0, 0.012, (front + back) / 2);
        supportBar.scaling.z = front - back;
    }
    el('phase').textContent = paused ? task.phase + ' (paused)' : task.phase;
    el('contacts').textContent = legs.filter(leg => leg.contact).map(leg => leg.name).join(' + ') || 'Airborne';
    el('count-label').textContent = task.balance ? 'Support holds' : 'Steps landed';
    el('count').textContent = task.count + ' / ' + (task.balance ? 2 : STEP_COUNT);
    el('time').textContent = task.time.toFixed(2) + ' s';
    el('travel').textContent = torso.position.z.toFixed(2) + ' m';
    el('speed').textContent = torso.physicsBody.getLinearVelocity().z.toFixed(2) + ' m/s';
    el('slip').textContent = (slip * 1000).toFixed(0) + ' mm';
    el('reason').textContent = task.reason;
}

function resetSimulation() {
    if (scene) {
        constraints.forEach(constraint => constraint.dispose());
        bodies.forEach(body => body.aggregate.dispose());
        scene.dispose();
    }
    paused = false;
    createScene();
    el('pause').textContent = 'Pause';
    updateView();
}

async function init() {
    engine = await createEngine();
    engine.renderEvenInBackground = false;
    havok = await HavokPhysics({ locateFile: RoboticsCdn.havokFile });
    resetSimulation();
    el('scenario').onchange = event => { scenario = event.target.value; resetSimulation(); };
    el('reset').onclick = resetSimulation;
    el('pause').onclick = () => {
        paused = !paused;
        scene.physicsEnabled = !paused;
        el('pause').textContent = paused ? 'Resume' : 'Pause';
    };
    el('step').onclick = () => {
        if (!paused) el('pause').click();
        control();
        const physics = scene.getPhysicsEngine();
        physics.getPhysicsPlugin().executeStep(DT, physics.getBodies());
        updateView();
    };
    el('controls').disabled = false;
    engine.runRenderLoop(() => scene.render());
    new ResizeObserver(() => engine.resize()).observe(canvas);
}

init().catch(error => {
    console.error(error);
    el('status').textContent = 'Simulation error: ' + error.message;
});
