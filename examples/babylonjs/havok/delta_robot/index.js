const TIME_STEP = 1 / 120;
const DEG = Math.PI / 180;
const JOINT_TORQUE_DEFAULT = 180;
const BASE_MASS = 0;
const UPPER_MASS = 0.45;
const ROD_MASS = 0.09;
const PLATFORM_MASS = 0.9;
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
let targetPosition = DeltaKinematics.homePosition.clone();
let targetAngles = HOME_ANGLES.slice();
let previousTargetAngles = HOME_ANGLES.slice();
let targetReachable = true;
let autoDemo = true;
let demoPattern = 'circle';
let demoSpeed = 1;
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
    const aggregate = new BABYLON.PhysicsAggregate(mesh, BABYLON.PhysicsShapeType.CYLINDER,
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
    const baseAggregate = new BABYLON.PhysicsAggregate(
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
    const platformAggregate = new BABYLON.PhysicsAggregate(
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
                axis: A.ANGULAR_X,
                minLimit: DeltaKinematics.geometry.minAngle * DEG,
                maxLimit: DeltaKinematics.geometry.maxAngle * DEG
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
    ground.material = material('floor-material', '#e2e8f0', currentScene);
    ground.receiveShadows = true;
    const groundAggregate = new BABYLON.PhysicsAggregate(
        ground, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: 0.8, restitution: 0 }, currentScene);
    const lines = [];
    for (let i = -5; i <= 5; i++) {
        lines.push([new BABYLON.Vector3(i, 0.002, -5), new BABYLON.Vector3(i, 0.002, 5)]);
        lines.push([new BABYLON.Vector3(-5, 0.002, i), new BABYLON.Vector3(5, 0.002, i)]);
    }
    const grid = BABYLON.MeshBuilder.CreateLineSystem('grid-1m', { lines: lines }, currentScene);
    grid.color = BABYLON.Color3.FromHexString('#bac7d8');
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
    physicalTrail = new BABYLON.TrailMesh(
        'physical-platform-trail', physicalMarker, currentScene, 0.012, 360, false);
    physicalTrail.material = material('physical-trail-material', '#2563eb', currentScene);
    targetTrail = new BABYLON.TrailMesh(
        'target-platform-trail', targetMarker, currentScene, 0.010, 360, false);
    targetTrail.material = material('target-trail-material', '#d32955', currentScene);
    task = new DeltaTask({ enter: enterTaskState });
    task.reset();
    physicsViewer = new BABYLON.Debug.PhysicsViewer(currentScene);
    currentScene.onBeforePhysicsObservable.add(function () { updatePhysics(TIME_STEP); });
    currentScene.onAfterRenderObservable.add(updateReadouts);
    return currentScene;
}

function getJointAngle(joint) {
    const radial = DeltaKinematics.radial(joint.index);
    const direction = joint.child.position.subtract(joint.shoulder);
    const horizontal = direction.dot(radial);
    return Math.atan2(-direction.y, horizontal) / DEG;
}

function getContext() {
    robot.platform.computeWorldMatrix(true);
    const physicalPosition = robot.platform.position.clone();
    const orientationError = quaternionAngle(
        BABYLON.Quaternion.Identity(), robot.platform.rotationQuaternion);
    return {
        positionError: targetReachable
            ? BABYLON.Vector3.Distance(targetPosition, physicalPosition) : Infinity,
        orientationError: orientationError,
        reachable: targetReachable
    };
}

function updatePhysics(dt) {
    if (autoDemo && task && task.active) {
        setDemoTarget();
        solveTarget(false);
        task.update(dt, getContext());
    } else if (task && !task.paused) {
        task.update(dt, getContext());
    }
    physicsTicks++;
    for (const joint of robot.joints) {
        joint.target = BABYLON.Scalar.Clamp(
            joint.target, DeltaKinematics.geometry.minAngle, DeltaKinematics.geometry.maxAngle);
        const speed = 45 * DEG;
        const targetStep = BABYLON.Scalar.Clamp(
            (joint.target - joint.command) * DEG, -speed * dt, speed * dt);
        joint.command += targetStep / DEG;
        const error = (joint.command - getJointAngle(joint)) * DEG;
        const velocity = BABYLON.Scalar.Clamp(-7 * error, -1.8, 1.8);
        joint.constraint.setAxisMotorTarget(joint.motorAxis, velocity);
    }
}

function demoTargetForState(state, elapsed) {
    const home = DeltaKinematics.homePosition;
    const phase = elapsed * demoSpeed;
    if (state === 'CIRCLE' && demoPattern === 'polygon') {
        return demoTargetForState('POLYGON', elapsed);
    }
    if (state === 'CIRCLE' && demoPattern === 'z-sweep') {
        return demoTargetForState('Z_SWEEP', elapsed);
    }
    if (state === 'CIRCLE' || state === 'PAYLOAD') {
        const radius = state === 'PAYLOAD' ? 0.09 : 0.16;
        const angle = phase * 0.55;
        return new BABYLON.Vector3(
            home.x + radius * Math.cos(angle),
            home.y,
            home.z + radius * Math.sin(angle));
    }
    if (state === 'POLYGON') {
        const points = [
            new BABYLON.Vector3(-0.13, home.y, -0.10),
            new BABYLON.Vector3(0.13, home.y, -0.10),
            new BABYLON.Vector3(0.13, home.y, 0.10),
            new BABYLON.Vector3(-0.13, home.y, 0.10)
        ];
        const progress = (phase * 0.35) % points.length;
        const index = Math.floor(progress);
        const amount = progress - index;
        return BABYLON.Vector3.Lerp(points[index], points[(index + 1) % points.length], amount);
    }
    if (state === 'Z_SWEEP') {
        return new BABYLON.Vector3(
            home.x, home.y + 0.08 * Math.sin(phase * 0.8), home.z);
    }
    return home.clone();
}

function setDemoTarget() {
    targetPosition.copyFrom(demoTargetForState(task.state, task.stateElapsed));
}

function solveTarget(force) {
    const previous = robot.joints.map(getJointAngle);
    const result = DeltaKinematics.inverse(targetPosition, previousTargetAngles);
    targetReachable = result.reachable && result.positionError < 0.025;
    if (targetReachable) {
        targetAngles = result.angles;
        previousTargetAngles = result.angles.slice();
        robot.joints.forEach(function (joint, index) {
            joint.target = targetAngles[index];
        });
        idealMarker.position.copyFrom(result.position);
        idealAxes.position.copyFrom(result.position);
    }
    if (force || physicsTicks % 10 === 0) {
        syncTargetControls();
    }
    return result;
}

function enterTaskState(state) {
    targetPosition.copyFrom(demoTargetForState(state, 0));
    if (state === 'PAYLOAD') {
        payloadMass = 1.5;
    } else {
        payloadMass = 0;
    }
    robot.platformAggregate.body.setMassProperties({ mass: PLATFORM_MASS + payloadMass });
    document.getElementById('task-state').textContent = state;
    if (document.getElementById('J1-current')) {
        document.getElementById('payload').value = payloadMass;
        document.getElementById('payload-value').textContent = payloadMass.toFixed(1) + ' kg';
        solveTarget(true);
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
        ? BABYLON.Vector3.Distance(targetPosition, physicalPosition) : Infinity;
    const orientationError = quaternionAngle(
        BABYLON.Quaternion.Identity(), robot.platform.rotationQuaternion);
    targetMarker.position.copyFrom(targetPosition);
    physicalMarker.position.copyFrom(physicalPosition);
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
    targetAngles = HOME_ANGLES.slice();
    previousTargetAngles = HOME_ANGLES.slice();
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
    syncTargetControls();
    solveTarget(true);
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
    });
    document.getElementById('demo-speed').addEventListener('input', function (event) {
        demoSpeed = Number(event.target.value);
        document.getElementById('demo-speed-value').textContent = demoSpeed.toFixed(1) + 'x';
    });
    document.getElementById('payload').addEventListener('input', function (event) {
        payloadMass = Number(event.target.value);
        robot.platformAggregate.body.setMassProperties({ mass: PLATFORM_MASS + payloadMass });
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
