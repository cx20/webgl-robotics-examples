const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const JOINT_TORQUE_DEFAULT = 180;
const BASE_MASS = 0;
const UPPER_MASS = 0.45;
const ROD_MASS = 0.09;
const PLATFORM_MASS = 0.9;
// Shoulder servo: velocity command = target rate + gain * angle error, executed
// by the torque-limited Havok velocity motor. The target rate (feed-forward)
// does the tracking; the gain only removes the remaining error. A high gain
// makes the closed chain oscillate, so it is kept low on purpose.
const JOINT_GAIN = 3;
const JOINT_MAX_SPEED = 6;
// The constraint's positive ANGULAR_X rotation is opposite to the shoulder
// angle convention used by DeltaKinematics.
const MOTOR_SIGN = -1;
// Point-to-point moves: peak platform speed and shortest move time.
const MOVE_PEAK_SPEED = 0.25;
const MOVE_MIN_SECONDS = 0.6;
// Time to accelerate along / stop on a demo path when it is resumed / paused.
const TRACE_RAMP_SECONDS = 0.4;
const SPEED_SMOOTHING_SECONDS = 0.3;
const HOME_ANGLES = [
    DeltaKinematics.geometry.homeAngle,
    DeltaKinematics.geometry.homeAngle,
    DeltaKinematics.geometry.homeAngle
];
const COLOR = ['#387ace', '#e89538', '#20a69a'];
let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let robot;
let physicsViewer;
let task;
// targetPosition is the goal shown in the X / Y / Z fields. commandPosition is
// the smooth reference that moves toward it and is what the joints follow.
let targetPosition = DeltaKinematics.homePosition.clone();
let commandPosition = DeltaKinematics.homePosition.clone();
let commandVelocity = BABYLON.Vector3.Zero();
let motion = null;
let activePattern = 'HOME';
let demoPhase = 'done';
let patternTime = 0;
let traceRate = 0;
let targetAngles = HOME_ANGLES.slice();
let previousTargetAngles = HOME_ANGLES.slice();
let goalReachable = true;
let commandReachable = true;
let targetReachable = true;
let autoDemo = true;
let demoPattern = 'circle';
let demoSpeed = 1;
let demoSpeedSmoothed = 1;
let payloadMass = 0;
let idealMarker;
let physicalMarker;
let targetMarker;
let idealAxes;
let physicalAxes;
let targetTrail;
let physicalTrail;
let physicsTicks = 0;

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
    result.specularColor.set(0.18, 0.18, 0.18);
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

function alignFromYAxis(direction) {
    const normalized = direction.normalize();
    const axis = BABYLON.Axis.Y.cross(normalized);
    if (axis.lengthSquared() < 0.000001) {
        return normalized.y < 0
            ? BABYLON.Quaternion.RotationAxis(BABYLON.Axis.X, Math.PI)
            : BABYLON.Quaternion.Identity();
    }
    return BABYLON.Quaternion.RotationAxis(
        axis.normalize(),
        Math.acos(BABYLON.Scalar.Clamp(BABYLON.Axis.Y.dot(normalized), -1, 1)));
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

// Changes the mass of a body and keeps its moments of inertia for a mass of 1,
// which are those of the box or the cylinder and not those of its hull.
function setBodyMass(body, mass) {
    const properties = body.getMassProperties();
    properties.mass = mass;
    body.setMassProperties(properties);
}

function createDynamicCylinder(name, start, end, diameter, mass, color, currentScene, shadow) {
    const direction = end.subtract(start);
    const mesh = BABYLON.MeshBuilder.CreateCylinder(name, {
        diameter: diameter, height: direction.length(), tessellation: 24
    }, currentScene);
    mesh.position.copyFrom(start.add(end).scale(0.5));
    mesh.rotationQuaternion = alignFromYAxis(direction);
    mesh.material = material(name + '-material', color, currentScene);
    mesh.receiveShadows = true;
    shadow.addShadowCaster(mesh);
    const aggregate = hullAggregate(mesh, BABYLON.PhysicsShapeType.CYLINDER,
        { mass: mass, friction: 0.45, restitution: 0 }, currentScene);
    aggregate.body.setLinearDamping(0.08);
    aggregate.body.setAngularDamping(0.18);
    currentScene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(
        aggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
    aggregate.shape.filterMembershipMask = 1;
    aggregate.shape.filterCollideMask = 0;
    return { mesh, aggregate };
}

function createRodJoint(parent, child, pivot, worldAxis, currentScene) {
    const constraint = new BABYLON.BallAndSocketConstraint(
        localPoint(parent, pivot),
        localPoint(child, pivot),
        rotate(worldAxis, parent.rotationQuaternion.conjugate()),
        rotate(worldAxis, child.rotationQuaternion.conjugate()),
        currentScene);
    parent.physicsBody.addConstraint(child.physicsBody, constraint);
    constraint.isCollisionsEnabled = false;
    return constraint;
}

function createDeltaRobot(currentScene, shadow) {
    const aggregates = [];
    const constraints = [];
    const joints = [];
    const rods = [];
    const axes = [];
    const rodAxes = [];
    const base = BABYLON.MeshBuilder.CreateCylinder('delta-base', {
        diameter: 1.62, height: 0.12, tessellation: 64
    }, currentScene);
    base.position.set(0, DeltaKinematics.geometry.baseHeight + 0.10, 0);
    base.material = material('delta-base-material', '#48576b', currentScene);
    base.receiveShadows = true;
    const baseAggregate = hullAggregate(
        base, BABYLON.PhysicsShapeType.CYLINDER,
        { mass: BASE_MASS, friction: 0.8, restitution: 0 }, currentScene);
    baseAggregate.shape.filterMembershipMask = 1;
    baseAggregate.shape.filterCollideMask = 0;
    aggregates.push(baseAggregate);

    const initialPose = DeltaKinematics.forward(HOME_ANGLES);
    if (!initialPose.valid) {
        throw new Error('Delta home geometry is not reachable.');
    }
    const platform = BABYLON.MeshBuilder.CreateCylinder('moving-platform', {
        diameter: 0.58, height: 0.08, tessellation: 48
    }, currentScene);
    platform.position.copyFrom(initialPose.position);
    platform.rotationQuaternion = BABYLON.Quaternion.Identity();
    platform.material = material('moving-platform-material', '#d64b4b', currentScene);
    platform.receiveShadows = true;
    shadow.addShadowCaster(platform);
    const platformAggregate = hullAggregate(
        platform, BABYLON.PhysicsShapeType.CYLINDER,
        { mass: PLATFORM_MASS, friction: 0.6, restitution: 0 }, currentScene);
    platformAggregate.body.setLinearDamping(0.05);
    platformAggregate.body.setAngularDamping(0.25);
    currentScene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(
        platformAggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
    platformAggregate.shape.filterMembershipMask = 1;
    platformAggregate.shape.filterCollideMask = 0;
    aggregates.push(platformAggregate);

    for (let index = 0; index < 3; index++) {
        const shoulderPoint = DeltaKinematics.shoulder(index);
        const elbowPoint = initialPose.elbows[index];
        const upper = createDynamicCylinder(
            'upper-arm-' + (index + 1), shoulderPoint, elbowPoint, 0.11,
            UPPER_MASS, COLOR[index], currentScene, shadow);
        aggregates.push(upper.aggregate);
        const axisWorld = DeltaKinematics.tangent(index);
        const A = BABYLON.PhysicsConstraintAxis;
        const limitA = MOTOR_SIGN *
            (DeltaKinematics.geometry.minAngle - HOME_ANGLES[index]) * DEG;
        const limitB = MOTOR_SIGN *
            (DeltaKinematics.geometry.maxAngle - HOME_ANGLES[index]) * DEG;
        const shoulderConstraint = new BABYLON.Physics6DoFConstraint({
            pivotA: localPoint(base, shoulderPoint),
            pivotB: localPoint(upper.mesh, shoulderPoint),
            axisA: axisWorld,
            axisB: rotate(axisWorld, upper.mesh.rotationQuaternion.conjugate()),
            perpAxisA: DeltaKinematics.radial(index),
            perpAxisB: rotate(
                DeltaKinematics.radial(index), upper.mesh.rotationQuaternion.conjugate()),
            collision: false
        }, [
            { axis: A.LINEAR_X, minLimit: 0, maxLimit: 0 },
            { axis: A.LINEAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.LINEAR_Z, minLimit: 0, maxLimit: 0 },
            {
                // The constraint angle is zero in the home pose it is created
                // in, so the joint limits are expressed relative to it.
                axis: A.ANGULAR_X,
                minLimit: Math.min(limitA, limitB),
                maxLimit: Math.max(limitA, limitB)
            },
            { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
        ], currentScene);
        base.physicsBody.addConstraint(upper.mesh.physicsBody, shoulderConstraint);
        shoulderConstraint.setAxisMotorType(A.ANGULAR_X, BABYLON.PhysicsConstraintMotorType.VELOCITY);
        shoulderConstraint.setAxisMotorMaxForce(A.ANGULAR_X, JOINT_TORQUE_DEFAULT);
        shoulderConstraint.setAxisMotorTarget(A.ANGULAR_X, 0);
        constraints.push(shoulderConstraint);
        const joint = {
            index: index,
            child: upper.mesh,
            parent: base,
            axis: axisWorld,
            shoulder: shoulderPoint,
            constraint: shoulderConstraint,
            target: HOME_ANGLES[index],
            command: HOME_ANGLES[index],
            torque: JOINT_TORQUE_DEFAULT,
            motorAxis: A.ANGULAR_X
        };
        joints.push(joint);

        const axisLine = BABYLON.MeshBuilder.CreateLines('joint-axis-' + (index + 1), {
            points: [axisWorld.scale(-0.22), axisWorld.scale(0.22)]
        }, currentScene);
        axisLine.position.copyFrom(shoulderPoint);
        axisLine.color = BABYLON.Color3.FromHexString(COLOR[index]);
        axisLine.isPickable = false;
        axes.push(axisLine);

        for (const side of [-1, 1]) {
            const tangent = DeltaKinematics.tangent(index).scale(
                side * DeltaKinematics.geometry.rodOffset);
            const upperPoint = elbowPoint.add(tangent);
            const platformPoint = initialPose.platformAttachments[index].add(tangent);
            const rod = createDynamicCylinder(
                'lower-rod-' + (index + 1) + '-' + (side < 0 ? 'a' : 'b'),
                upperPoint, platformPoint, 0.045, ROD_MASS,
                COLOR[index], currentScene, shadow);
            aggregates.push(rod.aggregate);
            const upperConstraint = createRodJoint(
                upper.mesh, rod.mesh, upperPoint, DeltaKinematics.tangent(index), currentScene);
            const platformConstraint = createRodJoint(
                rod.mesh, platform, platformPoint, DeltaKinematics.tangent(index), currentScene);
            constraints.push(upperConstraint, platformConstraint);
            rods.push({
                index: index,
                side: side,
                mesh: rod.mesh,
                aggregate: rod.aggregate,
                length: BABYLON.Vector3.Distance(upperPoint, platformPoint)
            });
            const rodAxis = BABYLON.MeshBuilder.CreateLines(
                'rod-axis-' + index + '-' + side, {
                    points: [
                        new BABYLON.Vector3(0, -0.10, 0),
                        new BABYLON.Vector3(0, 0.10, 0)
                    ]
                }, currentScene);
            rodAxis.parent = rod.mesh;
            rodAxis.color = BABYLON.Color3.FromHexString(COLOR[index]);
            rodAxis.isPickable = false;
            rodAxes.push(rodAxis);
        }
    }
    const A = BABYLON.PhysicsConstraintAxis;
    const orientationGuide = new BABYLON.Physics6DoFConstraint({
        pivotA: BABYLON.Vector3.Zero(),
        pivotB: BABYLON.Vector3.Zero(),
        axisA: BABYLON.Axis.X,
        axisB: BABYLON.Axis.X,
        perpAxisA: BABYLON.Axis.Y,
        perpAxisB: BABYLON.Axis.Y,
        collision: false
    }, [
        { axis: A.ANGULAR_X, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
    ], currentScene);
    base.physicsBody.addConstraint(platform.physicsBody, orientationGuide);
    constraints.push(orientationGuide);

    const tool = BABYLON.MeshBuilder.CreateCylinder('delta-tool-point', {
        diameter: 0.11, height: 0.12, tessellation: 24
    }, currentScene);
    tool.position.y = -0.10;
    tool.parent = platform;
    tool.material = material('delta-tool-material', '#f59e0b', currentScene);
    tool.isPickable = false;
    return {
        joints, rods, platform, platformAggregate, aggregates, constraints, axes, rodAxes, tool
    };
}

function createAxesVisualization(name, color, currentScene) {
    const root = new BABYLON.TransformNode(name + '-axes', currentScene);
    root.rotationQuaternion = BABYLON.Quaternion.Identity();
    [
        { axis: BABYLON.Axis.X, color: '#e23b3b' },
        { axis: BABYLON.Axis.Y, color: '#29a65b' },
        { axis: BABYLON.Axis.Z, color: '#3276d2' }
    ].forEach(function (entry) {
        const line = BABYLON.MeshBuilder.CreateLines(name + '-axis-' + entry.axis.asArray().join(''), {
            points: [BABYLON.Vector3.Zero(), entry.axis.scale(0.18)]
        }, currentScene);
        line.parent = root;
        line.color = BABYLON.Color3.FromHexString(entry.color);
        line.isPickable = false;
    });
    const marker = BABYLON.MeshBuilder.CreateSphere(name + '-marker', {
        diameter: 0.07, segments: 12
    }, currentScene);
    marker.material = material(name + '-marker-material', color, currentScene);
    marker.isPickable = false;
    root.position.copyFrom(marker.position);
    return { marker, axes: root };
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

function createScene() {
    const currentScene = new BABYLON.Scene(engine);
    currentScene.clearColor = new BABYLON.Color4(0.97, 0.98, 0.99, 1);
    currentScene.enablePhysics(new BABYLON.Vector3(0, -9.81, 0),
        new BABYLON.HavokPlugin(false, havok));
    currentScene.getPhysicsEngine().setTimeStep(TIME_STEP);
    currentScene.getPhysicsEngine().setSubTimeStep(TIME_STEP * 1000);
    const camera = new BABYLON.ArcRotateCamera('camera', -Math.PI / 2.5, Math.PI / 2.9,
        4.4, new BABYLON.Vector3(0, 1.45, 0), currentScene);
    camera.attachControl(canvas, true);
    camera.lowerRadiusLimit = 2.4;
    camera.upperRadiusLimit = 10;
    camera.upperBetaLimit = Math.PI / 2.02;
    camera.wheelDeltaPercentage = 0.01;
    const hemi = new BABYLON.HemisphericLight('hemi', new BABYLON.Vector3(0, 1, 0), currentScene);
    hemi.intensity = 0.75;
    const sun = new BABYLON.DirectionalLight('sun',
        new BABYLON.Vector3(-0.6, -1, 0.4), currentScene);
    sun.position.set(3, 6, -4);
    sun.intensity = 0.9;
    const shadow = new BABYLON.ShadowGenerator(1024, sun);
    shadow.useBlurExponentialShadowMap = true;
    shadow.blurKernel = 16;
    const ground = BABYLON.MeshBuilder.CreateBox('floor', {
        width: 10, height: 0.10, depth: 10
    }, currentScene);
    ground.position.y = -0.05;
    ground.material = material('floor-material', '#636b76', currentScene);
    ground.receiveShadows = true;
    const groundAggregate = hullAggregate(
        ground, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: 0.8, restitution: 0 }, currentScene);
    const lines = [];
    for (let i = -5; i <= 5; i++) {
        lines.push([new BABYLON.Vector3(i, 0.002, -5), new BABYLON.Vector3(i, 0.002, 5)]);
        lines.push([new BABYLON.Vector3(-5, 0.002, i), new BABYLON.Vector3(5, 0.002, i)]);
    }
    const grid = BABYLON.MeshBuilder.CreateLineSystem('grid-1m', { lines: lines }, currentScene);
    grid.color = BABYLON.Color3.FromHexString('#a3b1c2');
    grid.isPickable = false;
    robot = createDeltaRobot(currentScene, shadow);
    robot.aggregates.push(groundAggregate);
    const ideal = createAxesVisualization('ideal-position', '#139b64', currentScene);
    idealMarker = ideal.marker;
    idealAxes = ideal.axes;
    const physical = createAxesVisualization('physical-position', '#2563eb', currentScene);
    physicalMarker = physical.marker;
    physicalAxes = physical.axes;
    targetMarker = BABYLON.MeshBuilder.CreateSphere('target-marker', {
        diameter: 0.11, segments: 16
    }, currentScene);
    targetMarker.material = material('target-marker-material', '#d32955', currentScene);
    targetMarker.isPickable = false;
    physicalTrail = createTrail('physical-platform-trail', 0.012, 360, '#2563eb', currentScene);
    targetTrail = createTrail('target-platform-trail', 0.010, 360, '#d32955', currentScene);
    task = new DeltaTask({ enter: enterTaskState });
    task.reset();
    physicsViewer = new BABYLON.Debug.PhysicsViewer(currentScene);
    currentScene.onBeforePhysicsObservable.add(function () { updatePhysics(TIME_STEP); });
    currentScene.onAfterRenderObservable.add(updateReadouts);
    return currentScene;
}

// Shoulder angle from the upper arm orientation (its +Y axis points from the
// shoulder to the elbow).
function getJointAngle(joint) {
    const direction = rotate(BABYLON.Axis.Y, joint.child.rotationQuaternion);
    return Math.atan2(-direction.y, direction.dot(DeltaKinematics.radial(joint.index))) / DEG;
}

function getContext() {
    robot.platform.computeWorldMatrix(true);
    const orientationError = quaternionAngle(
        BABYLON.Quaternion.Identity(), robot.platform.rotationQuaternion);
    return {
        positionError: targetReachable
            ? BABYLON.Vector3.Distance(commandPosition, robot.platform.position) : Infinity,
        orientationError: orientationError,
        reachable: targetReachable,
        trajectoryDone: demoPhase === 'done'
    };
}

// Starts a point-to-point move of the command to `goal`. The move blends out
// the current command velocity, so it can be started at any time.
function startMove(goal) {
    const distance = BABYLON.Vector3.Distance(commandPosition, goal);
    motion = {
        from: commandPosition.clone(),
        velocity: commandVelocity.clone(),
        goal: goal.clone(),
        duration: Math.max(MOVE_MIN_SECONDS, 1.5 * distance / MOVE_PEAK_SPEED),
        elapsed: 0
    };
}

// Begins the reference path of a task state: move to its start point, then
// trace it. States without a path only move home.
function beginStage(state) {
    activePattern = state;
    if (state === 'CIRCLE' && demoPattern === 'polygon') {
        activePattern = 'POLYGON';
    } else if (state === 'CIRCLE' && demoPattern === 'z-sweep') {
        activePattern = 'Z_SWEEP';
    }
    patternTime = 0;
    demoPhase = 'approach';
    startMove(DeltaTrajectory.position(activePattern, DeltaKinematics.homePosition, 0));
}

// Returns to the paused point of the reference path before tracing continues.
function resumeStage() {
    const point = DeltaTrajectory.position(
        activePattern, DeltaKinematics.homePosition, patternTime);
    if (demoPhase === 'done' || demoPhase === 'trace' && !motion &&
        BABYLON.Vector3.Distance(commandPosition, point) < 0.0001) {
        return;
    }
    demoPhase = 'approach';
    startMove(point);
}

function updateCommand(dt) {
    const previous = commandPosition.clone();
    const running = autoDemo && task.active && !task.paused;
    demoSpeedSmoothed += (demoSpeed - demoSpeedSmoothed) *
        Math.min(1, dt / SPEED_SMOOTHING_SECONDS);
    if (motion) {
        motion.elapsed = Math.min(motion.duration, motion.elapsed + dt);
        const progress = motion.elapsed / motion.duration;
        // The initial velocity decays linearly to zero over the move.
        const coast = motion.elapsed * (1 - progress / 2);
        BABYLON.Vector3.LerpToRef(
            motion.from.add(motion.velocity.scale(coast)), motion.goal,
            DeltaTrajectory.smoothstep(progress), commandPosition);
        if (progress >= 1) {
            motion = null;
        }
    } else if (demoPhase === 'approach') {
        if (running) {
            demoPhase = 'trace';
        }
    } else if (demoPhase === 'trace') {
        // Pausing lets the path speed ramp down instead of stopping dead.
        traceRate = BABYLON.Scalar.Clamp(
            traceRate + (running ? dt : -dt) / TRACE_RAMP_SECONDS, 0, 1);
        const duration = DeltaTrajectory.duration(activePattern);
        patternTime = Math.min(duration, patternTime + dt * demoSpeedSmoothed * traceRate);
        commandPosition.copyFrom(DeltaTrajectory.position(
            activePattern, DeltaKinematics.homePosition, patternTime));
        if (patternTime >= duration && running) {
            demoPhase = 'done';
        }
    }
    if (demoPhase !== 'trace') {
        traceRate = 0;
    }
    commandVelocity = commandPosition.subtract(previous).scale(1 / dt);
    if (autoDemo) {
        targetPosition.copyFrom(commandPosition);
    }
}

// Converts the command position into shoulder targets with the analytic IK.
function applyCommand() {
    const result = DeltaKinematics.inverse(commandPosition, previousTargetAngles);
    commandReachable = result.reachable && result.positionError < 0.025;
    if (commandReachable) {
        targetAngles = result.angles;
        previousTargetAngles = result.angles.slice();
        robot.joints.forEach(function (joint, index) {
            joint.target = targetAngles[index];
        });
        idealMarker.position.copyFrom(result.position);
        idealAxes.position.copyFrom(result.position);
    }
    targetReachable = goalReachable && commandReachable;
}

function updatePhysics(dt) {
    updateCommand(dt);
    applyCommand();
    if (task) {
        task.update(dt, getContext());
    }
    physicsTicks++;
    if (autoDemo && physicsTicks % 10 === 0) {
        syncTargetControls();
    }
    for (const joint of robot.joints) {
        const command = BABYLON.Scalar.Clamp(
            joint.target, DeltaKinematics.geometry.minAngle, DeltaKinematics.geometry.maxAngle);
        const feedForward = (command - joint.command) * DEG / dt;
        joint.command = command;
        const error = (command - getJointAngle(joint)) * DEG;
        const velocity = BABYLON.Scalar.Clamp(
            feedForward + JOINT_GAIN * error, -JOINT_MAX_SPEED, JOINT_MAX_SPEED);
        joint.constraint.setAxisMotorTarget(joint.motorAxis, MOTOR_SIGN * velocity);
    }
}

// Checks the goal in targetPosition and, if it is reachable, starts a smooth
// move of the command toward it.
function solveTarget(force) {
    const result = DeltaKinematics.inverse(targetPosition, previousTargetAngles);
    goalReachable = result.reachable && result.positionError < 0.025;
    if (goalReachable) {
        // A manual move leaves the demo path; it is re-approached on resume.
        if (demoPhase === 'trace') {
            demoPhase = 'approach';
        }
        startMove(targetPosition);
    }
    targetReachable = goalReachable && commandReachable;
    if (force) {
        syncTargetControls();
    }
    return result;
}

function enterTaskState(state) {
    payloadMass = state === 'PAYLOAD' ? 1.5 : 0;
    setBodyMass(robot.platformAggregate.body, PLATFORM_MASS + payloadMass);
    goalReachable = true;
    beginStage(state);
    document.getElementById('task-state').textContent = state;
    if (document.getElementById('J1-current')) {
        document.getElementById('payload').value = payloadMass;
        document.getElementById('payload-value').textContent = payloadMass.toFixed(1) + ' kg';
    }
}

function constraintError() {
    let maximum = 0;
    for (const rod of robot.rods) {
        const joint = robot.joints[rod.index];
        const radial = DeltaKinematics.radial(rod.index);
        const tangent = DeltaKinematics.tangent(rod.index).scale(
            rod.side * DeltaKinematics.geometry.rodOffset);
        const upperEnd = joint.child.position.add(
            rotate(BABYLON.Axis.Y, joint.child.rotationQuaternion)
                .scale(DeltaKinematics.geometry.upperLength / 2)).add(tangent);
        const platformEnd = robot.platform.position.add(
            rotate(radial, robot.platform.rotationQuaternion)
                .scale(DeltaKinematics.geometry.platformRadius)).add(
            rotate(tangent, robot.platform.rotationQuaternion));
        const rodAxis = rotate(BABYLON.Axis.Y, rod.mesh.rotationQuaternion);
        const rodUpper = rod.mesh.position.subtract(rodAxis.scale(rod.length / 2));
        const rodPlatform = rod.mesh.position.add(rodAxis.scale(rod.length / 2));
        maximum = Math.max(maximum,
            BABYLON.Vector3.Distance(rodUpper, upperEnd),
            BABYLON.Vector3.Distance(rodPlatform, platformEnd));
    }
    return maximum;
}

function updateReadouts() {
    for (const joint of robot.joints) {
        const angle = getJointAngle(joint);
        if (!Number.isFinite(angle)) {
            reportError(new Error('Non-finite physics state. Reload the page to restart.'));
            return;
        }
        const name = 'J' + (joint.index + 1);
        document.getElementById(name + '-current').textContent = angle.toFixed(1) + ' deg';
        document.getElementById(name + '-target-value').textContent = joint.target.toFixed(1) + ' deg';
    }
    const physicalPosition = robot.platform.position;
    const positionError = targetReachable
        ? BABYLON.Vector3.Distance(commandPosition, physicalPosition) : Infinity;
    const orientationError = quaternionAngle(
        BABYLON.Quaternion.Identity(), robot.platform.rotationQuaternion);
    targetMarker.position.copyFrom(commandPosition);
    physicalMarker.position.copyFrom(physicalPosition);
    extendTrail(targetTrail, targetMarker.position);
    extendTrail(physicalTrail, physicalMarker.position);
    physicalAxes.position.copyFrom(physicalPosition);
    physicalAxes.rotationQuaternion.copyFrom(robot.platform.rotationQuaternion);
    const workspace = document.getElementById('workspace-state');
    workspace.textContent = targetReachable ? 'REACHABLE' : 'UNREACHABLE';
    workspace.className = targetReachable ? 'reachable' : 'unreachable';
    document.getElementById('ideal-position').textContent = formatVector(idealMarker.position);
    document.getElementById('physical-position').textContent = formatVector(physicalPosition);
    document.getElementById('position-error').textContent = Number.isFinite(positionError)
        ? (positionError * 1000).toFixed(1) + ' mm' : '--';
    document.getElementById('orientation-error').textContent = orientationError.toFixed(2) + ' deg';
    document.getElementById('constraint-error').textContent =
        (constraintError() * 1000).toFixed(1) + ' mm';
    document.getElementById('payload-value').textContent = payloadMass.toFixed(1) + ' kg';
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

function syncTargetControls() {
    document.getElementById('target-x').value = targetPosition.x.toFixed(3);
    document.getElementById('target-y').value = targetPosition.y.toFixed(3);
    document.getElementById('target-z').value = targetPosition.z.toFixed(3);
    for (const joint of robot.joints) {
        const name = 'J' + (joint.index + 1);
        document.getElementById(name + '-target').value = joint.target;
        document.getElementById(name + '-target-value').textContent =
            joint.target.toFixed(1) + ' deg';
    }
}

function readTargetControls() {
    targetPosition.set(
        Number(document.getElementById('target-x').value),
        Number(document.getElementById('target-y').value),
        Number(document.getElementById('target-z').value));
    if (!targetPosition.asArray().every(Number.isFinite)) {
        throw new Error('Target position must contain finite numbers.');
    }
    setDemo(false);
    solveTarget(true);
    updateReadouts();
}

function setDemo(enabled) {
    autoDemo = enabled;
    document.getElementById('demo').checked = enabled;
    for (const id of ['target-x', 'target-y', 'target-z']) {
        document.getElementById(id).disabled = enabled;
    }
    if (task) {
        if (enabled) {
            task.start();
            goalReachable = true;
            resumeStage();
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
    physicalTrail.dispose();
    targetTrail.dispose();
    physicsViewer.dispose();
    robot.constraints.forEach(function (constraint) { constraint.dispose(); });
    robot.aggregates.forEach(function (aggregate) { aggregate.dispose(); });
    scene.dispose();
    payloadMass = 0;
    targetPosition = DeltaKinematics.homePosition.clone();
    commandPosition = DeltaKinematics.homePosition.clone();
    commandVelocity = BABYLON.Vector3.Zero();
    motion = null;
    traceRate = 0;
    demoSpeedSmoothed = demoSpeed;
    targetAngles = HOME_ANGLES.slice();
    previousTargetAngles = HOME_ANGLES.slice();
    goalReachable = true;
    commandReachable = true;
    targetReachable = true;
    physicsTicks = 0;
    scene = createScene();
    syncControls();
}

function syncControls() {
    document.getElementById('gravity').checked = true;
    document.getElementById('axes').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('positions').checked = true;
    document.getElementById('rod-axes').checked = true;
    document.getElementById('trail').checked = true;
    document.getElementById('pattern').value = 'circle';
    demoPattern = 'circle';
    document.getElementById('demo-speed').value = demoSpeed;
    document.getElementById('demo-speed-value').textContent = demoSpeed.toFixed(1) + 'x';
    document.getElementById('payload').value = payloadMass;
    document.getElementById('payload-value').textContent = payloadMass.toFixed(1) + ' kg';
    for (const joint of robot.joints) {
        const name = 'J' + (joint.index + 1);
        document.getElementById(name + '-torque').value = joint.torque;
        document.getElementById(name + '-torque-value').textContent = joint.torque + ' N m';
    }
    setDemo(true);
    setPhysicsShapes(true);
    applyCommand();
    syncTargetControls();
    updateReadouts();
}

function setupControls() {
    const container = document.getElementById('joints');
    robot.joints.forEach(function (joint) {
        const name = 'J' + (joint.index + 1);
        const section = document.createElement('section');
        section.className = 'joint';
        section.innerHTML = '<h2 style="color:' + COLOR[joint.index] + '">' +
            name + ' / Shoulder ' + (joint.index + 1) + '</h2>' +
            '<label for="' + name + '-target">' + name + ' IK solution angle' +
            '<output id="' + name + '-target-value"></output></label>' +
            '<input id="' + name + '-target" type="range" min="' +
            DeltaKinematics.geometry.minAngle + '" max="' +
            DeltaKinematics.geometry.maxAngle + '" step="1" disabled>' +
            '<div class="reading">Current angle <output id="' + name + '-current"></output></div>' +
            '<label for="' + name + '-torque">' + name + ' max torque' +
            '<output id="' + name + '-torque-value"></output></label>' +
            '<input id="' + name + '-torque" type="range" min="0" max="320" step="1">';
        container.appendChild(section);
        document.getElementById(name + '-torque').addEventListener('input', function (event) {
            joint.torque = Number(event.target.value);
            joint.constraint.setAxisMotorMaxForce(joint.motorAxis, joint.torque);
            document.getElementById(name + '-torque-value').textContent = joint.torque + ' N m';
        });
    });
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
    });
    document.getElementById('gravity').addEventListener('change', function (event) {
        scene.getPhysicsEngine().setGravity(
            new BABYLON.Vector3(0, event.target.checked ? -9.81 : 0, 0));
    });
    document.getElementById('axes').addEventListener('change', function (event) {
        robot.axes.forEach(function (axis) { axis.setEnabled(event.target.checked); });
    });
    document.getElementById('shapes').addEventListener('change', function (event) {
        setPhysicsShapes(event.target.checked);
    });
    document.getElementById('positions').addEventListener('change', function (event) {
        idealMarker.setEnabled(event.target.checked);
        idealAxes.setEnabled(event.target.checked);
        physicalMarker.setEnabled(event.target.checked);
        physicalAxes.setEnabled(event.target.checked);
        targetMarker.setEnabled(event.target.checked);
    });
    document.getElementById('rod-axes').addEventListener('change', function (event) {
        robot.rodAxes.forEach(function (axis) { axis.setEnabled(event.target.checked); });
    });
    document.getElementById('trail').addEventListener('change', function (event) {
        physicalTrail.setEnabled(event.target.checked);
        targetTrail.setEnabled(event.target.checked);
    });
    document.getElementById('reset').addEventListener('click', resetSimulation);
    document.getElementById('solve').addEventListener('click', function () {
        setDemo(false);
        solveTarget(true);
        updateReadouts();
    });
    for (const id of ['target-x', 'target-y', 'target-z']) {
        document.getElementById(id).addEventListener('change', readTargetControls);
    }
    document.getElementById('pattern').addEventListener('change', function (event) {
        demoPattern = event.target.value;
        if (task.state === 'CIRCLE') {
            beginStage(task.state);
        }
    });
    document.getElementById('demo-speed').addEventListener('input', function (event) {
        demoSpeed = Number(event.target.value);
        document.getElementById('demo-speed-value').textContent = demoSpeed.toFixed(1) + 'x';
    });
    document.getElementById('payload').addEventListener('input', function (event) {
        payloadMass = Number(event.target.value);
        setBodyMass(robot.platformAggregate.body, PLATFORM_MASS + payloadMass);
        document.getElementById('payload-value').textContent = payloadMass.toFixed(1) + ' kg';
    });
    document.getElementById('start-task').addEventListener('click', function () {
        setDemo(true);
        task.start();
    });
    document.getElementById('pause-task').addEventListener('click', function () {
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
