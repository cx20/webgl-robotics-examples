const TIME_STEP = 1 / 120;
const DEG = Math.PI / 180;
const JOINT_SPECS = [
    { name: 'J1', label: 'Base yaw', min: -150, max: 150, home: 0, torque: 160, speed: 45, color: '#387ace', axis: 'y' },
    { name: 'J2', label: 'Shoulder pitch', min: -80, max: 80, home: -25, torque: 320, speed: 40, color: '#e89538', axis: 'z' },
    { name: 'J3', label: 'Elbow pitch', min: -135, max: 135, home: 60, torque: 300, speed: 45, color: '#20a69a', axis: 'z' },
    { name: 'J4', label: 'Wrist yaw', min: -170, max: 170, home: 20, torque: 60, speed: 60, color: '#7356c5', axis: 'y' },
    { name: 'J5', label: 'Wrist pitch', min: -120, max: 120, home: 25, torque: 80, speed: 60, color: '#d14f7f', axis: 'z' },
    { name: 'J6', label: 'Wrist roll', min: -170, max: 170, home: 0, torque: 30, speed: 75, color: '#c77f16', axis: 'y' }
];
const POSES = {
    home: [0, -25, 60, 20, 25, 0],
    ready: [0, -55, 105, 0, 35, 0],
    horizontal: [35, 0, 0, 0, 0, 0],
    folded: [-75, -70, 130, 90, -100, 135]
};
const GRIPPER_MIN_OPENING = 0.20;
const GRIPPER_MAX_OPENING = 0.58;
const GRIPPER_INITIAL_OPENING = 0.26;
const PICK_JOINTS = [-35, 0, 60, 0, 115, 90];
const PLACE_JOINTS = [35, 0, 60, 0, 115, 90];
const CARRY_PICK_JOINTS = [-35, 0, 30, 0, 100, 90];
const CARRY_PLACE_JOINTS = [35, 0, 30, 0, 100, 90];
const INITIAL_TASK_JOINTS = PICK_JOINTS;
let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let robot;
let physicsViewer;
let demoTime = 0;
let autoDemo = false;
let fkMarker;
let fkAxes;
let fkTrail;
let targetMarker;
let targetAxes;
let targetPose;
let ikResult;
let physicsTicks = 0;
let gripperOpening = 0.20;
let gripForce = 35;
let fingerFriction = 1.0;
let objectMass = 1.0;
let task;
let pickPose;
let placePose;
let pickObjectPose;
let placeObjectPose;
let pickStation;
let placeStation;
let scenario = 'normal';
let graspState = 'SEARCHING';
let everGrasped = false;
let graspAnchorLocal = null;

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
                document.getElementById('status').textContent = 'WebGPU | Havok | Physics: 120 Hz';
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
        ' | Havok | Physics: 120 Hz' + (fallback ? ' | ' + fallback + '; using WebGL.' : '');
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

function createRobot(currentScene, shadow) {
    const aggregates = [];
    const constraints = [];
    const axes = [];
    const identity = BABYLON.Quaternion.Identity();
    const homeFK = RobotKinematics.forward(INITIAL_TASK_JOINTS);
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
        const aggregate = new BABYLON.PhysicsAggregate(mesh, shapeType,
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
    const palmCenter = toolEnd.add(rotate(new BABYLON.Vector3(0, 0.10, 0), rotations[5]));
    const palm = link('gripper-palm', { width: 0.52, height: 0.10, depth: 0.24 },
        palmCenter, rotations[5], 0.3, '#f0b429', BABYLON.PhysicsShapeType.BOX);
    const fingerOffset = GRIPPER_INITIAL_OPENING / 2;
    const fingerLeftCenter = palmCenter.add(rotate(
        new BABYLON.Vector3(-fingerOffset, 0.28, 0), rotations[5]));
    const fingerRightCenter = palmCenter.add(rotate(
        new BABYLON.Vector3(fingerOffset, 0.28, 0), rotations[5]));
    const fingerLeft = link('finger-left', { width: 0.08, height: 0.24, depth: 0.18 },
        fingerLeftCenter, rotations[5], 0.15, '#f2c94c', BABYLON.PhysicsShapeType.BOX);
    const fingerRight = link('finger-right', { width: 0.08, height: 0.24, depth: 0.18 },
        fingerRightCenter, rotations[5], 0.15, '#41b6c4', BABYLON.PhysicsShapeType.BOX);
    const objectCenter = palmCenter.add(rotate(new BABYLON.Vector3(0, 0.28, 0), rotations[5]));
    const object = link('grasp-object', { width: 0.18, height: 0.24, depth: 0.18 },
        objectCenter, rotations[5], objectMass, '#d64b4b', BABYLON.PhysicsShapeType.BOX);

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
            target: INITIAL_TASK_JOINTS[index], command: INITIAL_TASK_JOINTS[index], torque: spec.torque };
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
    const palmFixed = new BABYLON.LockConstraint(localPoint(tool, palmCenter),
        localPoint(palm, palmCenter), BABYLON.Axis.X, BABYLON.Axis.X, currentScene);
    tool.physicsBody.addConstraint(palm.physicsBody, palmFixed);
    palmFixed.isCollisionsEnabled = false;
    constraints.push(palmFixed);

    function fingerSlider(side, finger, center) {
        const relative = localPoint(palm, center);
        const A = BABYLON.PhysicsConstraintAxis;
        const halfInitial = GRIPPER_INITIAL_OPENING / 2;
        const minRelative = side * (GRIPPER_MIN_OPENING / 2 - halfInitial);
        const maxRelative = side * (GRIPPER_MAX_OPENING / 2 - halfInitial);
        const constraint = new BABYLON.Physics6DoFConstraint({
            pivotA: relative,
            pivotB: localPoint(finger, center),
            axisA: BABYLON.Axis.X,
            axisB: BABYLON.Axis.X,
            perpAxisA: BABYLON.Axis.Y,
            perpAxisB: BABYLON.Axis.Y,
            collision: false
        }, [
            { axis: A.LINEAR_X, minLimit: Math.min(minRelative, maxRelative), maxLimit: Math.max(minRelative, maxRelative) },
            { axis: A.LINEAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.LINEAR_Z, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_X, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
        ], currentScene);
        palm.physicsBody.addConstraint(finger.physicsBody, constraint);
        constraint.setAxisMotorType(A.LINEAR_X, BABYLON.PhysicsConstraintMotorType.VELOCITY);
        constraint.setAxisMotorMaxForce(A.LINEAR_X, gripForce);
        constraint.setAxisMotorTarget(A.LINEAR_X, 0);
        constraints.push(constraint);
        return { side, mesh: finger, constraint, axis: BABYLON.Axis.X,
            contact: false, lastContactTick: -100000 };
    }

    const fingers = [
        fingerSlider(-1, fingerLeft, fingerLeftCenter),
        fingerSlider(1, fingerRight, fingerRightCenter)
    ];
    const fingerAggregates = fingers.map(function (finger) {
        return aggregates.find(function (aggregate) {
            return aggregate.transformNode === finger.mesh;
        });
    });
    const objectAggregate = aggregates.find(function (aggregate) {
        return aggregate.transformNode === object;
    });
    const palmAggregate = aggregates.find(function (aggregate) {
        return aggregate.transformNode === palm;
    });
    objectAggregate.shape.filterMembershipMask = 4;
    objectAggregate.shape.filterCollideMask = 1 | 2 | 8;
    palmAggregate.shape.filterMembershipMask = 8;
    palmAggregate.shape.filterCollideMask = 0;
    fingerAggregates.forEach(function (aggregate) {
        aggregate.shape.material = {
            friction: fingerFriction,
            staticFriction: fingerFriction,
            restitution: 0
        };
        aggregate.shape.filterMembershipMask = 8;
        aggregate.shape.filterCollideMask = 2 | 4;
    });
    objectAggregate.shape.material = { friction: 1.0, staticFriction: 1.0, restitution: 0 };
    fingerAggregates.forEach(function (aggregate, index) {
        aggregate.body.setCollisionCallbackEnabled(true);
        aggregate.body.setCollisionEndedCallbackEnabled(true);
        aggregate.body.getCollisionObservable().add(function (event) {
            if (event.collidedAgainst === objectAggregate.body) {
                fingers[index].contact = true;
                fingers[index].lastContactTick = physicsTicks;
            }
        });
        aggregate.body.getCollisionEndedObservable().add(function (event) {
            if (event.collidedAgainst === objectAggregate.body) {
                fingers[index].contact = false;
            }
        });
    });
    return {
        joints, aggregates, constraints, axes, tool,
        gripper: { palm, fingers, fingerAggregates, object, objectAggregate }
    };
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
    fkTrail = new BABYLON.TrailMesh('fk-tool-trail', fkMarker, currentScene, 0.012, 240, false);
    fkTrail.material = material('fk-trail-material', '#d32955', currentScene);
    return { marker: fkMarker, axes: fkAxes, trail: fkTrail };
}

function createTargetVisualization(currentScene) {
    targetMarker = BABYLON.MeshBuilder.CreateSphere('ik-target-marker',
        { diameter: 0.12, segments: 16 }, currentScene);
    targetMarker.material = material('ik-target-material', '#139b64', currentScene);
    targetMarker.rotationQuaternion = BABYLON.Quaternion.Identity();
    targetMarker.isPickable = false;
    targetAxes = new BABYLON.TransformNode('ik-target-axes', currentScene);
    [
        { axis: BABYLON.Axis.X, color: '#e23b3b' },
        { axis: BABYLON.Axis.Y, color: '#29a65b' },
        { axis: BABYLON.Axis.Z, color: '#3276d2' }
    ].forEach(function (entry) {
        const line = BABYLON.MeshBuilder.CreateLines('target-axis-' + entry.axis.asArray().join(''),
            { points: [BABYLON.Vector3.Zero(), entry.axis.scale(0.30)] }, currentScene);
        line.color = BABYLON.Color3.FromHexString(entry.color);
        line.parent = targetAxes;
        line.isPickable = false;
    });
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
    const groundAggregate = new BABYLON.PhysicsAggregate(ground, BABYLON.PhysicsShapeType.BOX,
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
    createTargetVisualization(currentScene);
    pickPose = RobotKinematics.forward(PICK_JOINTS);
    placePose = RobotKinematics.forward(PLACE_JOINTS);
    pickObjectPose = gripperObjectPose(pickPose);
    placeObjectPose = gripperObjectPose(placePose);
    function station(name, pose, color) {
        const top = pose.position.y - 0.12;
        const base = BABYLON.MeshBuilder.CreateBox(name,
            { width: 0.72, height: top, depth: 0.72 }, currentScene);
        base.position.set(pose.position.x, top / 2, pose.position.z);
        base.material = material(name + '-material', color, currentScene);
        base.receiveShadows = true;
        const aggregate = new BABYLON.PhysicsAggregate(base, BABYLON.PhysicsShapeType.BOX,
            { mass: 0, friction: 0.9, restitution: 0 }, currentScene);
        aggregate.shape.filterMembershipMask = 2;
        aggregate.shape.filterCollideMask = 4 | 8;
        const ring = BABYLON.MeshBuilder.CreateTorus(name + '-ring',
            { diameter: 0.48, thickness: 0.018, tessellation: 32 }, currentScene);
        ring.position.set(pose.position.x, top + 0.006, pose.position.z);
        ring.material = material(name + '-ring-material', color, currentScene);
        ring.isPickable = false;
        return aggregate;
    }
    pickStation = station('pick-tray', pickObjectPose, '#35a76f');
    placeStation = station('place-tray', placeObjectPose, '#397fd1');
    robot.gripper.objectOnPlace = false;
    robot.gripper.objectAggregate.body.setCollisionCallbackEnabled(true);
    robot.gripper.objectAggregate.body.setCollisionEndedCallbackEnabled(true);
    robot.gripper.objectAggregate.body.getCollisionObservable().add(function (event) {
        if (event.collidedAgainst === placeStation.body) {
            robot.gripper.objectOnPlace = true;
        }
    });
    robot.gripper.objectAggregate.body.getCollisionEndedObservable().add(function (event) {
        if (event.collidedAgainst === placeStation.body) {
            robot.gripper.objectOnPlace = false;
        }
    });
    targetPose = RobotKinematics.forward(JOINT_SPECS.map(function (spec) { return spec.home; }));
    ikResult = null;
    physicsTicks = 0;
    robot.aggregates.push(groundAggregate, pickStation, placeStation);
    task = new PickAndPlaceTask({ enter: enterTaskState });
    task.reset(scenario);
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

function updateMotors(dt) {
    if (autoDemo) {
        demoTime += dt;
    }
    if (task && (autoDemo || !task.paused)) {
        task.update(dt, getTaskContext());
    }
    physicsTicks++;
    if ((document.getElementById('continuous').checked || autoDemo) && physicsTicks % 10 === 0) {
        solveTarget(false);
    }
    for (const joint of robot.joints) {
        joint.target = BABYLON.Scalar.Clamp(joint.target, joint.spec.min, joint.spec.max);
        const speed = joint.spec.speed * DEG;
        const targetStep = BABYLON.Scalar.Clamp(
            (joint.target - joint.command) * DEG, -speed * dt, speed * dt);
        joint.command += targetStep / DEG;
        const error = (joint.command - getJointAngle(joint)) * DEG;
        const velocity = BABYLON.Scalar.Clamp(6 * error, -1.5, 1.5);
        joint.constraint.setAxisMotorTarget(joint.motorAxis, velocity);
    }
    updateGripperMotors();
}

function getTaskContext() {
    robot.tool.computeWorldMatrix(true);
    const physicalPosition = robot.tool.getAbsolutePosition().add(
        rotate(new BABYLON.Vector3(0, 0.08, 0), robot.tool.rotationQuaternion));
    const positionError = BABYLON.Vector3.Distance(targetPose.position, physicalPosition);
    const orientationError = quaternionAngle(targetPose.rotation, robot.tool.rotationQuaternion);
    const gripper = robot.gripper;
    const objectVelocity = gripper.objectAggregate.body.getLinearVelocity();
    gripper.object.computeWorldMatrix(true);
    const placeTop = placeObjectPose.position.y - 0.12;
    const objectBottom = gripper.object.getBoundingInfo().boundingBox.minimumWorld.y;
    const objectAtPlace = gripper.objectOnPlace &&
        BABYLON.Vector2.Distance(
            new BABYLON.Vector2(gripper.object.position.x, gripper.object.position.z),
            new BABYLON.Vector2(placeObjectPose.position.x, placeObjectPose.position.z)) < 0.28 &&
        Math.abs(objectBottom - placeTop) < 0.06 &&
        objectVelocity.length() < 0.12;
    return {
        positionError: positionError,
        orientationError: orientationError,
        opening: getGripperOpening(),
        graspState: graspState,
        leftContact: gripper.fingers[0].contact,
        rightContact: gripper.fingers[1].contact,
        objectAbovePick: gripper.object.position.y > pickObjectPose.position.y + 0.22,
        objectAtPlace: objectAtPlace
    };
}

function taskPose(basePose, heightOffset) {
    return {
        position: basePose.position.add(new BABYLON.Vector3(0, heightOffset, 0)),
        rotation: basePose.rotation.clone()
    };
}

function gripperObjectPose(toolPose) {
    return {
        position: toolPose.position.add(rotate(new BABYLON.Vector3(0, 0.22, 0), toolPose.rotation)),
        rotation: toolPose.rotation.clone()
    };
}

function setTaskTarget(pose) {
    targetPose = {
        position: pose.position.clone(),
        rotation: pose.rotation.clone()
    };
    syncTargetPoseControls();
    solveTarget(true);
}

function enterTaskState(state) {
    if (state === 'HOME') {
        setTargetFromAngles(PICK_JOINTS);
        gripperOpening = GRIPPER_MIN_OPENING;
        gripForce = scenario === 'low-force' ? 2 : 35;
    } else if (state === 'APPROACH_PICK' || state === 'OPEN_GRIPPER') {
        setTaskTarget(taskPose(pickPose, 0.42));
        gripperOpening = GRIPPER_MAX_OPENING;
        gripForce = 8;
    } else if (state === 'DESCEND' || state === 'CLOSE_GRIPPER') {
        setTaskTarget(pickPose);
        if (state === 'CLOSE_GRIPPER') {
            gripperOpening = GRIPPER_MIN_OPENING;
            gripForce = scenario === 'low-force' ? 2 : scenario === 'heavy' ? 8 : 35;
        }
    } else if (state === 'LIFT') {
        setTargetFromAngles(CARRY_PICK_JOINTS);
        solveTarget(true);
        gripperOpening = GRIPPER_MIN_OPENING;
    } else if (state === 'TRANSFER' || state === 'APPROACH_PLACE') {
        setTargetFromAngles(CARRY_PLACE_JOINTS);
        solveTarget(true);
        gripperOpening = GRIPPER_MIN_OPENING;
    } else if (state === 'DESCEND_AND_PLACE') {
        setTaskTarget(placePose);
        gripperOpening = GRIPPER_MIN_OPENING;
    } else if (state === 'RELEASE') {
        setTaskTarget(placePose);
        gripperOpening = GRIPPER_MAX_OPENING;
        gripForce = 15;
    } else if (state === 'RETREAT' || state === 'SUCCESS') {
        setTargetFromAngles(CARRY_PLACE_JOINTS);
        solveTarget(true);
        gripperOpening = GRIPPER_MAX_OPENING;
        gripForce = 15;
    }
    if (scenario === 'heavy') {
        objectMass = 4;
    }
    document.getElementById('task-state').textContent = state;
    syncGripperControls();
    if (document.getElementById('J1-current')) {
        updateReadouts();
    }
}

function getGripperOpening() {
    const palmRotation = robot.gripper.palm.rotationQuaternion;
    const xAxis = rotate(BABYLON.Axis.X, palmRotation).normalize();
    const left = robot.gripper.fingers[0].mesh.position;
    const right = robot.gripper.fingers[1].mesh.position;
    return right.subtract(left).dot(xAxis);
}

function updateGripperMotors() {
    const measured = getGripperOpening();
    const error = gripperOpening - measured;
    const velocity = BABYLON.Scalar.Clamp(error * 5, -0.16, 0.16);
    for (const finger of robot.gripper.fingers) {
        finger.constraint.setAxisMotorMaxForce(BABYLON.PhysicsConstraintAxis.LINEAR_X, gripForce);
        finger.constraint.setAxisMotorTarget(
            BABYLON.PhysicsConstraintAxis.LINEAR_X, velocity * finger.side);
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
    }
    const physicalAngles = robot.joints.map(getJointAngle);
    const fk = RobotKinematics.forward(physicalAngles);
    fkMarker.position.copyFrom(fk.position);
    fkMarker.rotationQuaternion.copyFrom(fk.rotation);
    fkAxes.position.copyFrom(fk.position);
    fkAxes.rotationQuaternion = fk.rotation.clone();
    targetMarker.position.copyFrom(targetPose.position);
    targetMarker.rotationQuaternion.copyFrom(targetPose.rotation);
    targetAxes.position.copyFrom(targetPose.position);
    targetAxes.rotationQuaternion = targetPose.rotation.clone();
    if (autoDemo) {
        syncTargetPoseControls();
    }
    robot.tool.computeWorldMatrix(true);
    const physicalPosition = robot.tool.getAbsolutePosition().add(
        rotate(new BABYLON.Vector3(0, 0.08, 0), robot.tool.rotationQuaternion));
    const physicalRotation = robot.tool.rotationQuaternion;
    const physicalPositionError = BABYLON.Vector3.Distance(targetPose.position, physicalPosition);
    const physicalOrientationError = quaternionAngle(targetPose.rotation, physicalRotation);
    const result = ikResult;
    document.getElementById('ik-position').textContent = result
        ? formatVector(result.pose.position) : 'Not solved';
    document.getElementById('physics-position').textContent = formatVector(physicalPosition);
    document.getElementById('position-error').textContent = result
        ? (result.positionError * 1000).toFixed(2) + ' mm' : '--';
    document.getElementById('orientation-error').textContent = result
        ? result.orientationError.toFixed(2) + ' deg' : '--';
    document.getElementById('physical-error').textContent =
        (physicalPositionError * 1000).toFixed(1) + ' mm / ' + physicalOrientationError.toFixed(2) + ' deg';
    document.getElementById('iterations').textContent = result
        ? result.iterations + ' / ' + result.manipulability.toExponential(1) : '--';
    document.getElementById('ik-status').textContent = result ? result.status : 'Ready';
    robot.ikError = { position: physicalPositionError, orientation: physicalOrientationError };
    updateGripperReadouts();
}

function updateGripperReadouts() {
    const opening = getGripperOpening();
    const left = robot.gripper.fingers[0];
    const right = robot.gripper.fingers[1];
    const leftPosition = left.mesh.position.subtract(robot.gripper.palm.position);
    const rightPosition = right.mesh.position.subtract(robot.gripper.palm.position);
    const localAxis = rotate(BABYLON.Axis.X, robot.gripper.palm.rotationQuaternion).normalize();
    const leftX = leftPosition.dot(localAxis);
    const rightX = rightPosition.dot(localAxis);
    document.getElementById('gripper-opening').textContent =
        (opening * 1000).toFixed(0) + ' mm / ' +
        (leftX * 1000).toFixed(0) + ', ' + (rightX * 1000).toFixed(0) + ' mm';
    document.getElementById('gripper-contacts').textContent =
        (left.contact ? 'contact' : 'none') + ' / ' +
        (right.contact ? 'contact' : 'none');

    const objectPoint = robot.gripper.object.position;
    const palmPoint = robot.gripper.palm.position;
    const relative = rotate(objectPoint.subtract(palmPoint),
        robot.gripper.palm.rotationQuaternion.conjugate());
    const inGripWindow = Math.abs(relative.x) < gripperOpening * 0.55 &&
        Math.abs(relative.y - 0.28) < 0.18;
    const bothContacts = left.contact && right.contact;
    if (bothContacts && inGripWindow) {
        if (!everGrasped) {
            graspAnchorLocal = relative.clone();
            everGrasped = true;
        }
        graspState = gripForce < Math.max(6, objectMass * 6.0) ? 'SLIPPING' : 'GRASPED';
    } else if (objectPoint.y < 0.25 && everGrasped) {
        graspState = 'DROPPED';
    } else if (robot.gripper.objectOnPlace && !left.contact && !right.contact) {
        graspState = 'PLACED';
    } else if (everGrasped && (!bothContacts || gripForce < 4)) {
        graspState = objectPoint.y < 1.2 ? 'DROPPED' : 'SLIPPING';
    } else {
        graspState = gripperOpening > 0.38 ? 'OPEN' : 'SEARCHING';
    }
    const slipDistance = graspAnchorLocal
        ? BABYLON.Vector3.Distance(graspAnchorLocal, relative) : 0;
    document.getElementById('gripper-slip').textContent =
        (slipDistance * 1000).toFixed(0) + ' mm';
    const state = document.getElementById('grasp-state');
    state.textContent = graspState;
    state.className = graspState === 'GRASPED' || graspState === 'PLACED' ? 'grasped' :
        (graspState === 'SLIPPING' ? 'slipping' : graspState === 'DROPPED' ? 'dropped' : '');
    robot.gripperState = {
        opening: opening,
        targetOpening: gripperOpening,
        force: gripForce,
        friction: fingerFriction,
        objectMass: objectMass,
        leftContact: left.contact,
        rightContact: right.contact,
        slipDistance: slipDistance,
        state: graspState
    };
    if (task) {
        document.getElementById('task-state').textContent = task.state;
        document.getElementById('cycle-time').textContent = task.elapsed.toFixed(1) + ' s';
        document.getElementById('task-counts').textContent =
            task.successes + ' / ' + task.failures;
        document.getElementById('task-failure').textContent = task.lastFailure || '--';
    }
}

function quaternionAngle(a, b) {
    return 2 * Math.acos(BABYLON.Scalar.Clamp(
        Math.abs(BABYLON.Quaternion.Dot(a, b)), 0, 1)) / DEG;
}

function formatVector(vector) {
    return [vector.x, vector.y, vector.z].map(function (value) {
        return value.toFixed(2);
    }).join(' / ') + ' m';
}

function solveTarget(force) {
    const seed = robot.joints.map(getJointAngle);
    const result = InverseKinematics.solve(seed, targetPose, JOINT_SPECS, {
        maxIterations: force ? 120 : 36,
        damping: 0.08,
        maxStepDegrees: 5,
        positionTolerance: 0.004,
        orientationTolerance: 0.8 * DEG
    });
    if (!result.angles.every(Number.isFinite) || !result.withinLimits) {
        throw new Error('IK produced invalid joint values.');
    }
    ikResult = result;
    robot.joints.forEach(function (joint, index) { joint.target = result.angles[index]; });
    syncTargetControls();
    return result;
}

function readTargetControls() {
    const position = new BABYLON.Vector3(
        Number(document.getElementById('target-x').value),
        Number(document.getElementById('target-y').value),
        Number(document.getElementById('target-z').value));
    if (!position.asArray().every(Number.isFinite)) {
        throw new Error('Target position must contain finite numbers.');
    }
    const pitch = Number(document.getElementById('target-pitch').value) * DEG;
    const yaw = Number(document.getElementById('target-yaw').value) * DEG;
    const roll = Number(document.getElementById('target-roll').value) * DEG;
    targetPose = {
        position: position,
        rotation: BABYLON.Quaternion.FromEulerAngles(pitch, yaw, roll)
    };
    document.getElementById('pose').value = '';
    solveTarget(true);
    updateReadouts();
}

function syncTargetPoseControls() {
    const euler = targetPose.rotation.toEulerAngles();
    document.getElementById('target-x').value = targetPose.position.x.toFixed(3);
    document.getElementById('target-y').value = targetPose.position.y.toFixed(3);
    document.getElementById('target-z').value = targetPose.position.z.toFixed(3);
    document.getElementById('target-pitch').value = (euler.x / DEG).toFixed(1);
    document.getElementById('target-yaw').value = (euler.y / DEG).toFixed(1);
    document.getElementById('target-roll').value = (euler.z / DEG).toFixed(1);
}

function setTargetFromAngles(angles, syncControls) {
    const pose = RobotKinematics.forward(angles);
    targetPose = { position: pose.position.clone(), rotation: pose.rotation.clone() };
    if (syncControls !== false) {
        syncTargetPoseControls();
    }
}

function applyPose(name) {
    const pose = POSES[name];
    if (!pose) {
        throw new Error('Unknown pose preset: ' + name);
    }
    setDemo(false);
    setTargetFromAngles(pose);
    document.getElementById('pose').value = name;
    solveTarget(true);
}

function setDemo(enabled) {
    autoDemo = enabled;
    demoTime = 0;
    document.getElementById('demo').checked = enabled;
    document.getElementById('pose').disabled = enabled;
    document.getElementById('solve').disabled = enabled;
    for (const id of ['target-x', 'target-y', 'target-z', 'target-pitch', 'target-yaw', 'target-roll']) {
        document.getElementById(id).disabled = enabled;
    }
    for (const id of ['opening', 'grip-force', 'friction', 'object-mass']) {
        document.getElementById(id).disabled = enabled;
    }
    document.getElementById('open-gripper').disabled = enabled;
    document.getElementById('close-gripper').disabled = enabled;
    if (task) {
        if (enabled) {
            task.start();
        } else {
            task.pause();
        }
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
    physicsTicks = 0;
    gripperOpening = 0.20;
    gripForce = 35;
    fingerFriction = 1.0;
    objectMass = scenario === 'heavy' ? 4 : 1;
    graspState = 'SEARCHING';
    everGrasped = false;
    graspAnchorLocal = null;
    scene = createScene();
    syncControls();
}

function syncTargetControls() {
    for (const joint of robot.joints) {
        const name = joint.spec.name;
        if (!document.getElementById(name + '-target')) {
            continue;
        }
        document.getElementById(name + '-target').value = joint.target;
        document.getElementById(name + '-target-value').textContent = joint.target.toFixed(1) + ' deg';
    }
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    document.getElementById('axes').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('target-axes').checked = true;
    document.getElementById('trail').checked = true;
    document.getElementById('pose').value = 'home';
    document.getElementById('scenario').value = scenario;
    document.getElementById('continuous').checked = true;
    setDemo(true);
    setPhysicsShapes(true);
    syncGripperControls();
    for (const joint of robot.joints) {
        const name = joint.spec.name;
        document.getElementById(name + '-torque').value = joint.torque;
        document.getElementById(name + '-torque-value').textContent = joint.torque + ' N m';
    }

    syncTargetControls();
    solveTarget(true);
    updateReadouts();
}

function syncGripperControls() {
    gripperOpening = BABYLON.Scalar.Clamp(gripperOpening,
        GRIPPER_MIN_OPENING, GRIPPER_MAX_OPENING);
    gripForce = BABYLON.Scalar.Clamp(gripForce, 0, 80);
    fingerFriction = BABYLON.Scalar.Clamp(fingerFriction, 0.1, 1.5);
    objectMass = BABYLON.Scalar.Clamp(objectMass, 0.2, 5);
    document.getElementById('opening').value = gripperOpening;
    document.getElementById('opening-value').textContent =
        (gripperOpening * 1000).toFixed(0) + ' mm';
    document.getElementById('grip-force').value = gripForce;
    document.getElementById('grip-force-value').textContent = gripForce.toFixed(0) + ' N';
    document.getElementById('friction').value = fingerFriction;
    document.getElementById('friction-value').textContent = fingerFriction.toFixed(2);
    document.getElementById('object-mass').value = objectMass;
    document.getElementById('object-mass-value').textContent = objectMass.toFixed(1) + ' kg';
    if (robot && robot.gripper) {
        robot.gripper.objectAggregate.body.setMassProperties({ mass: objectMass });
        robot.gripper.fingerAggregates.forEach(function (aggregate) {
            aggregate.shape.material = {
                friction: fingerFriction,
                staticFriction: fingerFriction,
                restitution: 0
            };
        });
    }
}

function setupControls() {
    const container = document.getElementById('joints');
    for (const spec of JOINT_SPECS) {
        const section = document.createElement('section');
        section.className = 'joint';
        section.innerHTML = '<h2 style="color:' + spec.color + '">' + spec.name + ' / ' + spec.label + '</h2>' +
            '<label for="' + spec.name + '-target">' + spec.name + ' IK solution angle' +
            '<output id="' + spec.name + '-target-value"></output></label>' +
            '<input id="' + spec.name + '-target" type="range" min="' + spec.min + '" max="' + spec.max + '" step="1" disabled>' +
            '<div class="reading">Current angle <output id="' + spec.name + '-current"></output></div>' +
            '<label for="' + spec.name + '-torque">' + spec.name + ' max torque' +
            '<output id="' + spec.name + '-torque-value"></output></label>' +
            '<input id="' + spec.name + '-torque" type="range" min="0" max="300" step="1">';
        container.appendChild(section);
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
    document.getElementById('target-axes').addEventListener('change', function (event) {
        targetAxes.setEnabled(event.target.checked);
    });
    document.getElementById('trail').addEventListener('change', function (event) {
        fkTrail.setEnabled(event.target.checked);
    });
    document.getElementById('reset').addEventListener('click', resetSimulation);
    document.getElementById('solve').addEventListener('click', function () { solveTarget(true); updateReadouts(); });
    for (const id of ['target-x', 'target-y', 'target-z', 'target-pitch', 'target-yaw', 'target-roll']) {
        document.getElementById(id).addEventListener('change', readTargetControls);
    }
    document.getElementById('opening').addEventListener('input', function (event) {
        gripperOpening = Number(event.target.value);
        syncGripperControls();
    });
    document.getElementById('grip-force').addEventListener('input', function (event) {
        gripForce = Number(event.target.value);
        syncGripperControls();
    });
    document.getElementById('friction').addEventListener('input', function (event) {
        fingerFriction = Number(event.target.value);
        syncGripperControls();
    });
    document.getElementById('object-mass').addEventListener('input', function (event) {
        objectMass = Number(event.target.value);
        syncGripperControls();
    });
    document.getElementById('open-gripper').addEventListener('click', function () {
        gripperOpening = GRIPPER_MAX_OPENING;
        syncGripperControls();
    });
    document.getElementById('close-gripper').addEventListener('click', function () {
        gripperOpening = GRIPPER_MIN_OPENING;
        syncGripperControls();
    });
    document.getElementById('scenario').addEventListener('change', function (event) {
        scenario = event.target.value;
        resetSimulation();
    });
    document.getElementById('start-task').addEventListener('click', function () {
        document.getElementById('demo').checked = true;
        setDemo(true);
        task.start();
    });
    document.getElementById('pause-task').addEventListener('click', function () {
        document.getElementById('demo').checked = false;
        setDemo(false);
    });
    document.getElementById('step-task').addEventListener('click', function () {
        task.step();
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
