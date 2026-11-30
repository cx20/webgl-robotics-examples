const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const JOINT_SPECS = [
    { name: 'J1', label: 'Base yaw', min: -150, max: 150, home: 0, torque: 100, speed: 45, color: '#387ace', axis: 'y' },
    { name: 'J2', label: 'Shoulder pitch', min: -80, max: 80, home: -25, torque: 90, speed: 40, color: '#e89538', axis: 'z' },
    { name: 'J3', label: 'Elbow pitch', min: -135, max: 135, home: 60, torque: 60, speed: 45, color: '#20a69a', axis: 'z' },
    { name: 'J4', label: 'Wrist yaw', min: -170, max: 170, home: 20, torque: 25, speed: 60, color: '#7356c5', axis: 'y' },
    { name: 'J5', label: 'Wrist pitch', min: -120, max: 120, home: 25, torque: 20, speed: 60, color: '#d14f7f', axis: 'z' },
    { name: 'J6', label: 'Wrist roll', min: -170, max: 170, home: 0, torque: 12, speed: 75, color: '#c77f16', axis: 'y' }
];
const POSES = {
    home: [0, -25, 60, 20, 25, 0],
    ready: [0, -55, 105, 0, 35, 0],
    horizontal: [35, 0, 0, 0, 0, 0],
    folded: [-75, -70, 130, 90, -100, 135]
};
// Auto Demo: each joint swings around its home angle (deg, rad/s). The peak
// rate of every joint stays below its speed limit.
const DEMO_AMPLITUDES = [75, 35, 55, 100, 70, 110];
const DEMO_FREQUENCIES = [0.25, 0.34, 0.42, 0.50, 0.57, 0.64];
// Joint servo: velocity command = command rate + gain * angle error, executed
// by the torque-limited Havok velocity motor. The command rate (feed-forward)
// does the tracking; the gain only removes the remaining error.
const JOINT_GAIN = 6;
const JOINT_MAX_SPEED = 2.5;
// The joint command follows its target as a critically damped second-order
// system (natural frequency in rad/s) inside the joint speed limit. The
// acceleration limit, a multiple of the speed limit per second, is just high
// enough to brake from full speed without overshoot.
const FOLLOW_RATE = 6;
const FOLLOW_ACCELERATION = 13;
// Pose presets use a quintic joint move. Its acceleration limit is a multiple
// of the joint speed per second.
const JOINT_ACCELERATION = 2.5;
const MOVE_MIN_SECONDS = 0.4;
let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let robot;
let physicsViewer;
let demoTime = 0;
let autoDemo = false;
let motion = null;
let fkMarker;
let fkAxes;
let fkTrail;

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

function material(name, hex, currentScene) {
    const result = new BABYLON.StandardMaterial(name, currentScene);
    result.diffuseColor = BABYLON.Color3.FromHexString(hex);
    result.specularColor.set(0.2, 0.2, 0.2);
    return result;
}

function rotate(vector, quaternion) {
    const result = new BABYLON.Vector3();
    vector.rotateByQuaternionToRef(quaternion, result);
    return result;
}

function localPoint(mesh, worldPoint) {
    return rotate(worldPoint.subtract(mesh.position), mesh.rotationQuaternion.conjugate());
}

function axisVector(axis) {
    return { x: BABYLON.Axis.X, y: BABYLON.Axis.Y, z: BABYLON.Axis.Z }[axis].clone();
}

function addRotation(rotation, axis, degrees) {
    return rotation.multiply(BABYLON.Quaternion.RotationAxis(axisVector(axis), degrees * DEG));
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

function createRobot(currentScene, shadow) {
    const aggregates = [];
    const constraints = [];
    const axes = [];
    const identity = BABYLON.Quaternion.Identity();
    const homeFK = RobotKinematics.forward(JOINT_SPECS.map(function (spec) { return spec.home; }));
    const rotations = homeFK.frames.map(function (frame) { return frame.rotation.clone(); });
    const pivots = homeFK.frames.map(function (frame) { return frame.position.clone(); });
    const toolEnd = pivots[5].add(rotate(new BABYLON.Vector3(0, 0.22, 0), rotations[5]));

    function link(name, dimensions, position, rotation, mass, color, shapeType) {
        const mesh = shapeType === BABYLON.PhysicsShapeType.CYLINDER
            ? BABYLON.MeshBuilder.CreateCylinder(name, dimensions, currentScene)
            : BABYLON.MeshBuilder.CreateBox(name, dimensions, currentScene);
        mesh.position.copyFrom(position);
        mesh.rotationQuaternion = rotation.clone();
        mesh.material = material(name + '-material', color, currentScene);
        mesh.receiveShadows = true;
        shadow.addShadowCaster(mesh);
        const aggregate = hullAggregate(mesh, shapeType,
            { mass: mass, friction: 0.6, restitution: 0 }, currentScene);
        if (mass > 0) {
            aggregate.body.setLinearDamping(0.06);
            aggregate.body.setAngularDamping(0.18);
            currentScene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(
                aggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
        }
        aggregates.push(aggregate);
        return mesh;
    }

    function centeredLink(name, dimensions, start, length, rotation, mass, color, shapeType) {
        return link(name, dimensions,
            start.add(rotate(new BABYLON.Vector3(0, length / 2, 0), rotation)),
            rotation, mass, color, shapeType);
    }

    const base = link('base', { width: 0.85, height: 0.30, depth: 0.85 },
        new BABYLON.Vector3(0, 0.15, 0), identity, 0, '#48576b', BABYLON.PhysicsShapeType.BOX);
    const turntable = link('rotating-base', { diameter: 0.56, height: 0.24, tessellation: 48 },
        new BABYLON.Vector3(0, 0.42, 0), rotations[0], 3, JOINT_SPECS[0].color, BABYLON.PhysicsShapeType.CYLINDER);
    const upper = centeredLink('upper-arm', { width: 0.20, height: 1.20, depth: 0.24 },
        pivots[1], 1.20, rotations[1], 2.2, JOINT_SPECS[1].color, BABYLON.PhysicsShapeType.BOX);
    const fore = centeredLink('forearm', { width: 0.16, height: 1.00, depth: 0.20 },
        pivots[2], 1.00, rotations[2], 1.6, JOINT_SPECS[2].color, BABYLON.PhysicsShapeType.BOX);
    const wristYaw = centeredLink('wrist-yaw-link', { diameter: 0.24, height: 0.28, tessellation: 32 },
        pivots[3], 0.28, rotations[3], 0.9, JOINT_SPECS[3].color, BABYLON.PhysicsShapeType.CYLINDER);
    const wristPitch = centeredLink('wrist-pitch-link', { width: 0.22, height: 0.24, depth: 0.22 },
        pivots[4], 0.24, rotations[4], 0.7, JOINT_SPECS[4].color, BABYLON.PhysicsShapeType.BOX);
    const wristRoll = centeredLink('wrist-roll-link', { diameter: 0.22, height: 0.22, tessellation: 32 },
        pivots[5], 0.22, rotations[5], 0.5, JOINT_SPECS[5].color, BABYLON.PhysicsShapeType.CYLINDER);
    const tool = link('tool-flange', { width: 0.30, height: 0.16, depth: 0.25 },
        toolEnd.add(rotate(new BABYLON.Vector3(0, 0.08, 0), rotations[5])),
        rotations[5], 0.3, '#65758c', BABYLON.PhysicsShapeType.BOX);

    function joint(index, parent, child) {
        const spec = JOINT_SPECS[index];
        const A = BABYLON.PhysicsConstraintAxis;
        const axis = axisVector(spec.axis);
        const perpendicular = spec.axis === 'y' ? BABYLON.Axis.X : BABYLON.Axis.Y;
        const constraint = new BABYLON.Physics6DoFConstraint({
            pivotA: localPoint(parent, pivots[index]),
            pivotB: localPoint(child, pivots[index]),
            axisA: axis, axisB: axis,
            perpAxisA: perpendicular, perpAxisB: perpendicular,
            collision: false
        }, [
            { axis: A.LINEAR_X, minLimit: 0, maxLimit: 0 },
            { axis: A.LINEAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.LINEAR_Z, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_X, minLimit: spec.min * DEG, maxLimit: spec.max * DEG },
            { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
        ], currentScene);
        parent.physicsBody.addConstraint(child.physicsBody, constraint);
        constraint.setAxisMotorType(A.ANGULAR_X, BABYLON.PhysicsConstraintMotorType.VELOCITY);
        constraint.setAxisMotorMaxForce(A.ANGULAR_X, spec.torque);
        constraint.setAxisMotorTarget(A.ANGULAR_X, 0);
        constraints.push(constraint);
        const marker = BABYLON.MeshBuilder.CreateLines(spec.name + '-axis', {
            points: [axis.scale(-0.38), axis.scale(0.38)]
        }, currentScene);
        marker.color = BABYLON.Color3.FromHexString(spec.color);
        marker.parent = parent;
        marker.position.copyFrom(localPoint(parent, pivots[index]));
        marker.isPickable = false;
        axes.push(marker);
        return { spec, constraint, parent, child, axis, motorAxis: A.ANGULAR_X,
            target: spec.home, targetRate: 0, command: spec.home, commandRate: 0,
            torque: spec.torque };
    }

    const joints = [
        joint(0, base, turntable),
        joint(1, turntable, upper),
        joint(2, upper, fore),
        joint(3, fore, wristYaw),
        joint(4, wristYaw, wristPitch),
        joint(5, wristPitch, wristRoll)
    ];
    const fixed = new BABYLON.LockConstraint(localPoint(wristRoll, toolEnd),
        localPoint(tool, toolEnd), BABYLON.Axis.X, BABYLON.Axis.X, currentScene);
    wristRoll.physicsBody.addConstraint(tool.physicsBody, fixed);
    fixed.isCollisionsEnabled = false;
    constraints.push(fixed);
    return { joints, aggregates, constraints, axes, tool: tool };
}

// The trail of a point: a tube of eight sides around its path, drawn by a
// TrailMesh. A TrailMesh draws each section in the XY plane of the node that
// it follows, so the trail follows a node of its own that looks along the
// motion. Behind the marker itself the tube is flat wherever the marker moves
// in its XY plane. The material is not lit, so the tube has one colour.
function createTrail(name, radius, length, hex, currentScene) {
    const head = new BABYLON.TransformNode(name + '-head', currentScene);
    const trail = new BABYLON.TrailMesh(name, head, currentScene,
        { diameter: radius, length: length, sections: 8, autoStart: false });
    trail.material = material(name + '-material', hex, currentScene);
    trail.material.emissiveColor = trail.material.diffuseColor;
    trail.material.disableLighting = true;
    trail.isPickable = false;
    trail.metadata = { head: head, started: false };
    return trail;
}

// Adds the position of the point to its trail, once for each rendered frame.
function extendTrail(trail, position) {
    const head = trail.metadata.head;
    const step = position.subtract(head.position);
    if (trail.metadata.started && step.lengthSquared() > 1e-10) {
        head.setDirection(step);
    }
    head.position.copyFrom(position);
    head.computeWorldMatrix(true);
    if (trail.metadata.started) {
        trail.update();
    } else {
        // The mesh is created at the origin; the trail starts at the point.
        trail.reset();
        trail.metadata.started = true;
    }
}

function createFKVisualization(currentScene) {
    fkMarker = BABYLON.MeshBuilder.CreateSphere('fk-tool-marker',
        { diameter: 0.075, segments: 12 }, currentScene);
    fkMarker.material = material('fk-marker-material', '#d32955', currentScene);
    fkMarker.rotationQuaternion = BABYLON.Quaternion.Identity();
    fkMarker.isPickable = false;
    fkAxes = new BABYLON.TransformNode('fk-axes', currentScene);
    const lengths = [
        { axis: BABYLON.Axis.X, color: '#e23b3b' },
        { axis: BABYLON.Axis.Y, color: '#29a65b' },
        { axis: BABYLON.Axis.Z, color: '#3276d2' }
    ];
    lengths.forEach(function (entry) {
        const line = BABYLON.MeshBuilder.CreateLines('fk-axis-' + entry.axis.asArray().join(''),
            { points: [BABYLON.Vector3.Zero(), entry.axis.scale(0.22)] }, currentScene);
        line.color = BABYLON.Color3.FromHexString(entry.color);
        line.parent = fkAxes;
        line.isPickable = false;
    });
    fkTrail = createTrail('fk-tool-trail', 0.012, 240, '#d32955', currentScene);
    return { marker: fkMarker, axes: fkAxes, trail: fkTrail };
}

function createScene() {
    const currentScene = new BABYLON.Scene(engine);
    currentScene.clearColor = new BABYLON.Color4(0.97, 0.98, 0.99, 1);
    currentScene.enablePhysics(new BABYLON.Vector3(0, -9.81, 0), new BABYLON.HavokPlugin(false, havok));
    currentScene.getPhysicsEngine().setTimeStep(TIME_STEP);
    currentScene.getPhysicsEngine().setSubTimeStep(TIME_STEP * 1000);
    const camera = new BABYLON.ArcRotateCamera('camera', -Math.PI / 2.5, Math.PI / 2.9,
        5.6, new BABYLON.Vector3(0, 1.35, 0), currentScene);
    camera.attachControl(canvas, true);
    camera.lowerRadiusLimit = 2.5;
    camera.upperRadiusLimit = 12;
    camera.upperBetaLimit = Math.PI / 2.02;
    camera.wheelDeltaPercentage = 0.01;
    camera.minZ = 0.05;
    const hemi = new BABYLON.HemisphericLight('hemi', new BABYLON.Vector3(0, 1, 0), currentScene);
    hemi.intensity = 0.75;
    const sun = new BABYLON.DirectionalLight('sun', new BABYLON.Vector3(-0.6, -1, 0.4), currentScene);
    sun.position.set(3, 6, -4);
    sun.intensity = 0.85;
    const shadow = new BABYLON.ShadowGenerator(1024, sun);
    shadow.useBlurExponentialShadowMap = true;
    shadow.blurKernel = 16;
    const ground = BABYLON.MeshBuilder.CreateBox('floor', { width: 12, height: 0.10, depth: 12 }, currentScene);
    ground.position.y = -0.05;
    ground.material = material('floor-material', '#e2e8f0', currentScene);
    ground.receiveShadows = true;
    const groundAggregate = hullAggregate(ground, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: 0.8, restitution: 0 }, currentScene);
    const lines = [];
    for (let i = -6; i <= 6; i++) {
        lines.push([new BABYLON.Vector3(i, 0.002, -6), new BABYLON.Vector3(i, 0.002, 6)]);
        lines.push([new BABYLON.Vector3(-6, 0.002, i), new BABYLON.Vector3(6, 0.002, i)]);
    }
    const grid = BABYLON.MeshBuilder.CreateLineSystem('grid-1m', { lines: lines }, currentScene);
    grid.color = BABYLON.Color3.FromHexString('#bac7d8');
    grid.isPickable = false;
    robot = createRobot(currentScene, shadow);
    robot.fk = createFKVisualization(currentScene);
    robot.aggregates.push(groundAggregate);
    physicsViewer = new BABYLON.Debug.PhysicsViewer(currentScene);
    currentScene.onBeforePhysicsObservable.add(function () { updateMotors(TIME_STEP); });
    currentScene.onAfterRenderObservable.add(updateReadouts);
    return currentScene;
}

function getJointAngle(joint) {
    const relative = joint.parent.rotationQuaternion.conjugate().multiply(joint.child.rotationQuaternion);
    const projection = relative.x * joint.axis.x + relative.y * joint.axis.y + relative.z * joint.axis.z;
    const angle = 2 * Math.atan2(projection, relative.w);
    return Math.atan2(Math.sin(angle), Math.cos(angle)) / DEG;
}

// Moves the joint command toward its target without a jump in speed. The
// target rate is fed forward, so a smoothly moving target is followed
// without lag.
function followTarget(joint, dt) {
    const speed = joint.spec.speed;
    const acceleration = BABYLON.Scalar.Clamp(
        FOLLOW_RATE * FOLLOW_RATE * (joint.target - joint.command) +
        2 * FOLLOW_RATE * (joint.targetRate - joint.commandRate),
        -FOLLOW_ACCELERATION * speed, FOLLOW_ACCELERATION * speed);
    joint.commandRate = BABYLON.Scalar.Clamp(
        joint.commandRate + acceleration * dt, -speed, speed);
    joint.command += joint.commandRate * dt;
}

function smootherstep(value) {
    const x = BABYLON.Scalar.Clamp(value, 0, 1);
    return x * x * x * (x * (6 * x - 15) + 10);
}

// Shortest time for a rest-to-rest quintic move within a speed and an
// acceleration limit (peak speed 1.875 d / T, peak acceleration 5.774 d / T^2).
function quinticSeconds(distance, speed, acceleration) {
    return Math.max(1.875 * distance / speed, Math.sqrt(5.774 * distance / acceleration));
}

// Joint-space move: every joint follows the same quintic time law, so all
// joints start and stop together. The current command rate is blended out,
// which lets a move start while the arm is still moving.
function startJointMove(angles) {
    let duration = MOVE_MIN_SECONDS;
    robot.joints.forEach(function (joint, index) {
        duration = Math.max(duration, quinticSeconds(
            Math.abs(angles[index] - joint.command),
            joint.spec.speed, joint.spec.speed * JOINT_ACCELERATION));
    });
    motion = {
        from: robot.joints.map(function (joint) { return joint.command; }),
        velocity: robot.joints.map(function (joint) { return joint.commandRate; }),
        to: angles.slice(),
        duration: duration,
        elapsed: 0
    };
}

// Advances the joint commands by one step: along the active quintic move, or
// following the joint targets.
function updateCommand(dt) {
    if (!motion) {
        for (const joint of robot.joints) {
            followTarget(joint, dt);
        }
        return;
    }
    motion.elapsed = Math.min(motion.duration, motion.elapsed + dt);
    const progress = motion.elapsed / motion.duration;
    const blend = smootherstep(progress);
    // The initial command rate decays linearly to zero over the move.
    const coast = motion.elapsed * (1 - progress / 2);
    robot.joints.forEach(function (joint, index) {
        const from = motion.from[index] + motion.velocity[index] * coast;
        const command = from + (motion.to[index] - from) * blend;
        joint.commandRate = (command - joint.command) / dt;
        joint.command = command;
    });
    if (progress >= 1) {
        motion = null;
    }
}

function updateMotors(dt) {
    if (autoDemo) {
        demoTime += dt;
        robot.joints.forEach(function (joint, index) {
            const phase = demoTime * DEMO_FREQUENCIES[index];
            joint.target = joint.spec.home + DEMO_AMPLITUDES[index] * Math.sin(phase);
            joint.targetRate = DEMO_AMPLITUDES[index] * DEMO_FREQUENCIES[index] * Math.cos(phase);
        });
    }
    for (const joint of robot.joints) {
        joint.target = BABYLON.Scalar.Clamp(joint.target, joint.spec.min, joint.spec.max);
    }
    updateCommand(dt);
    for (const joint of robot.joints) {
        // Outer position loop; Havok's torque-limited motor closes the velocity loop.
        const error = (joint.command - getJointAngle(joint)) * DEG;
        const velocity = BABYLON.Scalar.Clamp(
            joint.commandRate * DEG + JOINT_GAIN * error, -JOINT_MAX_SPEED, JOINT_MAX_SPEED);
        joint.constraint.setAxisMotorTarget(joint.motorAxis, velocity);
    }
}

function updateReadouts() {
    for (const joint of robot.joints) {
        const name = joint.spec.name;
        const angle = getJointAngle(joint);
        if (!Number.isFinite(angle)) {
            reportError(new Error('Non-finite physics state. Reload the page to restart.'));
            return;
        }
        document.getElementById(name + '-current').textContent = angle.toFixed(1) + ' deg';
        document.getElementById(name + '-target-value').textContent = joint.target.toFixed(1) + ' deg';
        if (autoDemo) {
            document.getElementById(name + '-target').value = joint.target;
        }
        const fk = RobotKinematics.forward(robot.joints.map(getJointAngle));
        fkMarker.position.copyFrom(fk.position);
        fkMarker.rotationQuaternion.copyFrom(fk.rotation);
        fkAxes.position.copyFrom(fk.position);
        fkAxes.rotationQuaternion = fk.rotation.clone();
        robot.tool.computeWorldMatrix(true);
        const physicalPosition = robot.tool.getAbsolutePosition().add(
            rotate(new BABYLON.Vector3(0, 0.08, 0), robot.tool.rotationQuaternion));
        const physicalRotation = robot.tool.rotationQuaternion;
        const positionError = BABYLON.Vector3.Distance(fk.position, physicalPosition);
        const orientationError = 2 * Math.acos(BABYLON.Scalar.Clamp(
            Math.abs(BABYLON.Quaternion.Dot(fk.rotation, physicalRotation)), 0, 1)) / DEG;
        const euler = fk.rotation.toEulerAngles();
        document.getElementById('fk-position').textContent = formatVector(fk.position);
        document.getElementById('physics-position').textContent = formatVector(physicalPosition);
        document.getElementById('fk-orientation').textContent = formatVector(euler, 'deg');
        document.getElementById('position-error').textContent = (positionError * 1000).toFixed(2) + ' mm';
        document.getElementById('orientation-error').textContent = orientationError.toFixed(2) + ' deg';
        robot.fkError = { position: positionError, orientation: orientationError };
    }
    extendTrail(fkTrail, fkMarker.position);

    function formatVector(vector, units) {
        const factor = units === 'deg' ? 1 / DEG : 1;
        return [vector.x, vector.y, vector.z].map(function (value) {
            return (value * factor).toFixed(2);
        }).join(' / ') + (units === 'deg' ? ' deg' : ' m');
    }
}

function applyPose(name) {
    const pose = POSES[name];
    if (!pose) {
        throw new Error('Unknown pose preset: ' + name);
    }
    setDemo(false);
    robot.joints.forEach(function (joint, index) { joint.target = pose[index]; });
    startJointMove(pose);
    syncTargetControls();
}

function setDemo(enabled) {
    autoDemo = enabled;
    demoTime = 0;
    motion = null;
    // A target set by hand does not move, so nothing is fed forward.
    robot.joints.forEach(function (joint) { joint.targetRate = 0; });
    document.getElementById('demo').checked = enabled;
    document.getElementById('pose').disabled = enabled;
    for (const joint of robot.joints) {
        document.getElementById(joint.spec.name + '-target').disabled = enabled;
    }
}

function setPhysicsShapes(visible) {
    for (const aggregate of robot.aggregates) {
        if (visible) {
            physicsViewer.showBody(aggregate.body);
        } else {
            physicsViewer.hideBody(aggregate.body);
        }
    }
}

function resetSimulation() {
    fkTrail.dispose();
    physicsViewer.dispose();
    robot.constraints.forEach(function (constraint) { constraint.dispose(); });
    robot.aggregates.forEach(function (aggregate) { aggregate.dispose(); });
    scene.dispose();
    demoTime = 0;
    autoDemo = false;
    scene = createScene();
    syncControls();
}

function syncTargetControls() {
    for (const joint of robot.joints) {
        const name = joint.spec.name;
        document.getElementById(name + '-target').value = joint.target;
        document.getElementById(name + '-target-value').textContent = joint.target.toFixed(1) + ' deg';
    }
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    document.getElementById('axes').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('fk-axes').checked = true;
    document.getElementById('trail').checked = true;
    document.getElementById('pose').value = 'home';
    setDemo(true);
    setPhysicsShapes(true);
    for (const joint of robot.joints) {
        const name = joint.spec.name;
        document.getElementById(name + '-torque').value = joint.torque;
        document.getElementById(name + '-torque-value').textContent = joint.torque + ' N m';
    }
    syncTargetControls();
    updateReadouts();
}

function setupControls() {
    const container = document.getElementById('joints');
    for (const spec of JOINT_SPECS) {
        const section = document.createElement('section');
        section.className = 'joint';
        section.innerHTML = '<h2 style="color:' + spec.color + '">' + spec.name + ' / ' + spec.label + '</h2>' +
            '<label for="' + spec.name + '-target">' + spec.name + ' target angle' +
            '<output id="' + spec.name + '-target-value"></output></label>' +
            '<input id="' + spec.name + '-target" type="range" min="' + spec.min + '" max="' + spec.max + '" step="1">' +
            '<div class="reading">Current angle <output id="' + spec.name + '-current"></output></div>' +
            '<label for="' + spec.name + '-torque">' + spec.name + ' max torque' +
            '<output id="' + spec.name + '-torque-value"></output></label>' +
            '<input id="' + spec.name + '-torque" type="range" min="0" max="150" step="1">';
        container.appendChild(section);
        document.getElementById(spec.name + '-target').addEventListener('input', function (event) {
            const joint = robot.joints.find(function (entry) { return entry.spec.name === spec.name; });
            joint.target = Number(event.target.value);
            // A slider takes over from a running preset move.
            motion = null;
            document.getElementById(spec.name + '-target-value').textContent = joint.target.toFixed(1) + ' deg';
            document.getElementById('pose').value = '';
        });
        document.getElementById(spec.name + '-torque').addEventListener('input', function (event) {
            const joint = robot.joints.find(function (entry) { return entry.spec.name === spec.name; });
            joint.torque = Number(event.target.value);
            joint.constraint.setAxisMotorMaxForce(joint.motorAxis, joint.torque);
            document.getElementById(spec.name + '-torque-value').textContent = joint.torque + ' N m';
        });
    }
    document.getElementById('pose').addEventListener('change', function (event) {
        if (event.target.value) {
            applyPose(event.target.value);
        }
    });
    document.getElementById('gravity').addEventListener('change', function (event) {
        scene.getPhysicsEngine().setGravity(new BABYLON.Vector3(0, event.target.checked ? -9.81 : 0, 0));
    });
    document.getElementById('demo').addEventListener('change', function (event) { setDemo(event.target.checked); });
    document.getElementById('axes').addEventListener('change', function (event) {
        robot.axes.forEach(function (axis) { axis.setEnabled(event.target.checked); });
    });
    document.getElementById('shapes').addEventListener('change', function (event) { setPhysicsShapes(event.target.checked); });
    document.getElementById('fk-axes').addEventListener('change', function (event) {
        fkAxes.setEnabled(event.target.checked);
    });
    document.getElementById('trail').addEventListener('change', function (event) {
        fkTrail.setEnabled(event.target.checked);
    });
    document.getElementById('reset').addEventListener('click', resetSimulation);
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
