const TIME_STEP = 1 / 120;
const DEG = Math.PI / 180;
const HIP_TORQUE_DEFAULT = 90;
const KNEE_TORQUE_DEFAULT = 70;
const BODY_MASS = 6;
const LINK_MASS = 0.32;
const FOOT_MASS = 0.18;
const COLOR = ['#387ace', '#e89538', '#20a69a', '#d14f7f'];
let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let robot;
let physicsViewer;
let task;
let gait = 'stand';
let gaitTime = 0;
let stride = 0.12;
let stepHeight = 0.20;
let gaitFrequency = 0.35;
let payloadMass = 0;
let scenario = 'normal';
let autoDemo = true;
let footTargets = [];
let bodyMarker;
let bodyTrail;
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
        axis.normalize(), Math.acos(BABYLON.Scalar.Clamp(BABYLON.Axis.Y.dot(normalized), -1, 1)));
}

function createCylinderLink(name, start, end, diameter, mass, color, currentScene, shadow) {
    const direction = end.subtract(start);
    const mesh = BABYLON.MeshBuilder.CreateCylinder(name, {
        diameter: diameter, height: direction.length(), tessellation: 20
    }, currentScene);
    mesh.position.copyFrom(start.add(end).scale(0.5));
    mesh.rotationQuaternion = alignFromYAxis(direction);
    mesh.material = material(name + '-material', color, currentScene);
    mesh.receiveShadows = true;
    shadow.addShadowCaster(mesh);
    const aggregate = new BABYLON.PhysicsAggregate(
        mesh, BABYLON.PhysicsShapeType.CYLINDER,
        { mass: mass, friction: 0.5, restitution: 0 }, currentScene);
    aggregate.body.setLinearDamping(0.08);
    aggregate.body.setAngularDamping(0.18);
    aggregate.shape.filterMembershipMask = 2;
    aggregate.shape.filterCollideMask = 0;
    currentScene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(
        aggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
    return { mesh, aggregate };
}

function createMotorConstraint(
    parent, child, pivot, minAngle, maxAngle, maxForce, currentScene) {
    const A = BABYLON.PhysicsConstraintAxis;
    const axisWorld = BABYLON.Axis.X;
    const constraint = new BABYLON.Physics6DoFConstraint({
        pivotA: localPoint(parent, pivot),
        pivotB: localPoint(child, pivot),
        axisA: rotate(axisWorld, parent.rotationQuaternion.conjugate()),
        axisB: rotate(axisWorld, child.rotationQuaternion.conjugate()),
        perpAxisA: rotate(BABYLON.Axis.Y, parent.rotationQuaternion.conjugate()),
        perpAxisB: rotate(BABYLON.Axis.Y, child.rotationQuaternion.conjugate()),
        collision: false
    }, [
        { axis: A.LINEAR_X, minLimit: 0, maxLimit: 0 },
        { axis: A.LINEAR_Y, minLimit: 0, maxLimit: 0 },
        { axis: A.LINEAR_Z, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
        { axis: A.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
    ], currentScene);
    parent.physicsBody.addConstraint(child.physicsBody, constraint);
    constraint.isCollisionsEnabled = false;
    constraint.setAxisMotorType(A.ANGULAR_X, BABYLON.PhysicsConstraintMotorType.VELOCITY);
    constraint.setAxisMotorMaxForce(A.ANGULAR_X, maxForce);
    constraint.setAxisMotorTarget(A.ANGULAR_X, 0);
    return {
        constraint,
        motorAxis: A.ANGULAR_X,
        torque: maxForce,
        minAngle: minAngle,
        maxAngle: maxAngle
    };
}

function createQuadruped(currentScene, shadow, groundBody) {
    const aggregates = [];
    const constraints = [];
    const legs = [];
    const jointAxes = [];
    const chassis = BABYLON.MeshBuilder.CreateBox('quadruped-body', {
        width: 0.86, height: 0.24, depth: 1.10
    }, currentScene);
    chassis.position.y = 1.05;
    chassis.rotationQuaternion = BABYLON.Quaternion.Identity();
    chassis.material = material('quadruped-body-material', '#48576b', currentScene);
    chassis.receiveShadows = true;
    shadow.addShadowCaster(chassis);
    const chassisAggregate = new BABYLON.PhysicsAggregate(
        chassis, BABYLON.PhysicsShapeType.BOX,
        { mass: BODY_MASS + payloadMass, friction: 0.6, restitution: 0 }, currentScene);
    chassisAggregate.body.setLinearDamping(0.12);
    chassisAggregate.body.setAngularDamping(0.35);
    chassisAggregate.shape.filterMembershipMask = 1;
    chassisAggregate.shape.filterCollideMask = 16;
    currentScene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(
        chassisAggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
    aggregates.push(chassisAggregate);
    const home = QuadrupedKinematics.home;
    const homePose = QuadrupedKinematics.forward(home.hip, home.knee);
    QuadrupedKinematics.legs.forEach(function (spec, index) {
        const hipPoint = new BABYLON.Vector3(
            spec.x * QuadrupedKinematics.geometry.hipX,
            QuadrupedKinematics.geometry.hipHeight,
            spec.z * QuadrupedKinematics.geometry.hipZ);
        const kneePoint = hipPoint.add(homePose.knee);
        const footPoint = hipPoint.add(homePose.foot);
        const upper = createCylinderLink(
            spec.name.toLowerCase().replace(' ', '-') + '-upper',
            hipPoint, kneePoint, 0.11, LINK_MASS, COLOR[index], currentScene, shadow);
        const lower = createCylinderLink(
            spec.name.toLowerCase().replace(' ', '-') + '-lower',
            kneePoint, footPoint, 0.09, LINK_MASS, COLOR[index], currentScene, shadow);
        aggregates.push(upper.aggregate, lower.aggregate);
        const hip = createMotorConstraint(
            chassis, upper.mesh, hipPoint, -75, 35,
            scenario === 'low-torque' ? 18 : HIP_TORQUE_DEFAULT, currentScene);
        const knee = createMotorConstraint(
            upper.mesh, lower.mesh, kneePoint, 10, 145,
            scenario === 'low-torque' ? 12 : KNEE_TORQUE_DEFAULT, currentScene);
        hip.type = 'hip';
        knee.type = 'knee';
        constraints.push(hip.constraint, knee.constraint);
        const foot = BABYLON.MeshBuilder.CreateBox(spec.name.toLowerCase().replace(' ', '-') + '-foot', {
            width: 0.22, height: 0.12, depth: 0.28
        }, currentScene);
        foot.position.copyFrom(footPoint);
        foot.rotationQuaternion = BABYLON.Quaternion.Identity();
        foot.material = material('foot-material-' + index, '#f2c94c', currentScene);
        foot.receiveShadows = true;
        shadow.addShadowCaster(foot);
        const footAggregate = new BABYLON.PhysicsAggregate(
            foot, BABYLON.PhysicsShapeType.BOX,
            {
                mass: FOOT_MASS,
                friction: scenario === 'low-friction' ? 0.18 : 0.95,
                restitution: 0
            }, currentScene);
        footAggregate.shape.filterMembershipMask = 8;
        footAggregate.shape.filterCollideMask = 16;
        currentScene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(
            footAggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
        aggregates.push(footAggregate);
        const lockWorldAxis = BABYLON.Axis.X;
        const footLock = new BABYLON.LockConstraint(
            localPoint(lower.mesh, footPoint),
            localPoint(foot, footPoint),
            rotate(lockWorldAxis, lower.mesh.rotationQuaternion.conjugate()),
            rotate(lockWorldAxis, foot.rotationQuaternion.conjugate()), currentScene);
        lower.mesh.physicsBody.addConstraint(foot.physicsBody, footLock);
        footLock.isCollisionsEnabled = false;
        constraints.push(footLock);
        footAggregate.body.setCollisionCallbackEnabled(true);
        footAggregate.body.setCollisionEndedCallbackEnabled(true);
        footAggregate.body.getCollisionObservable().add(function (event) {
            if (event.collidedAgainst === groundBody) {
                legs[index].contact = true;
                legs[index].lastContactTick = physicsTicks;
            }
        });
        footAggregate.body.getCollisionEndedObservable().add(function (event) {
            if (event.collidedAgainst === groundBody) {
                legs[index].contact = false;
            }
        });
        const hipAxis = BABYLON.MeshBuilder.CreateLines('hip-axis-' + index, {
            points: [
                new BABYLON.Vector3(-0.16, 0, 0),
                new BABYLON.Vector3(0.16, 0, 0)
            ]
        }, currentScene);
        hipAxis.position.copyFrom(hipPoint);
        hipAxis.color = BABYLON.Color3.FromHexString(COLOR[index]);
        hipAxis.isPickable = false;
        const targetMarker = BABYLON.MeshBuilder.CreateSphere('foot-target-' + index, {
            diameter: 0.07, segments: 12
        }, currentScene);
        targetMarker.material = material('foot-target-material-' + index, '#8b5cf6', currentScene);
        targetMarker.isPickable = false;
        jointAxes.push(hipAxis);
        legs.push({
            index: index,
            spec: spec,
            hipPoint: hipPoint,
            upper: upper.mesh,
            lower: lower.mesh,
            foot: foot,
            hipMotor: hip,
            kneeMotor: knee,
            upperAggregate: upper.aggregate,
            lowerAggregate: lower.aggregate,
            footAggregate: footAggregate,
            contact: false,
            lastContactTick: -10000,
            targetMarker: targetMarker,
            targetFoot: footPoint.clone()
        });
    });
    return {
        chassis, chassisAggregate, legs, aggregates, constraints, jointAxes
    };
}

function createScene() {
    const currentScene = new BABYLON.Scene(engine);
    currentScene.clearColor = new BABYLON.Color4(0.97, 0.98, 0.99, 1);
    currentScene.enablePhysics(new BABYLON.Vector3(0, -9.81, 0),
        new BABYLON.HavokPlugin(false, havok));
    currentScene.getPhysicsEngine().setTimeStep(TIME_STEP);
    currentScene.getPhysicsEngine().setSubTimeStep(TIME_STEP * 1000);
    const camera = new BABYLON.ArcRotateCamera('camera', -Math.PI / 2.4, Math.PI / 3,
        4.8, new BABYLON.Vector3(0, 0.7, 0), currentScene);
    camera.attachControl(canvas, true);
    camera.lowerRadiusLimit = 2.5;
    camera.upperRadiusLimit = 12;
    camera.upperBetaLimit = Math.PI / 2.02;
    const hemi = new BABYLON.HemisphericLight('hemi',
        new BABYLON.Vector3(0, 1, 0), currentScene);
    hemi.intensity = 0.8;
    const sun = new BABYLON.DirectionalLight('sun',
        new BABYLON.Vector3(-0.6, -1, 0.4), currentScene);
    sun.position.set(3, 6, -4);
    sun.intensity = 0.9;
    const shadow = new BABYLON.ShadowGenerator(1024, sun);
    shadow.useBlurExponentialShadowMap = true;
    shadow.blurKernel = 16;
    const ground = BABYLON.MeshBuilder.CreateGround('ground', {
        width: 16, height: 16, subdivisions: 2
    }, currentScene);
    ground.material = material('ground-material', '#e2e8f0', currentScene);
    ground.receiveShadows = true;
    const groundAggregate = new BABYLON.PhysicsAggregate(
        ground, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: scenario === 'low-friction' ? 0.18 : 0.95, restitution: 0 },
        currentScene);
    groundAggregate.shape.filterMembershipMask = 16;
    groundAggregate.shape.filterCollideMask = 1 | 8;
    const lines = [];
    for (let index = -8; index <= 8; index++) {
        lines.push([new BABYLON.Vector3(index, 0.003, -8), new BABYLON.Vector3(index, 0.003, 8)]);
        lines.push([new BABYLON.Vector3(-8, 0.003, index), new BABYLON.Vector3(8, 0.003, index)]);
    }
    const grid = BABYLON.MeshBuilder.CreateLineSystem('grid-1m', { lines: lines }, currentScene);
    grid.color = BABYLON.Color3.FromHexString('#bdc9d8');
    grid.isPickable = false;
    robot = createQuadruped(currentScene, shadow, groundAggregate.body);
    robot.aggregates.push(groundAggregate);
    const balanceGuide = BABYLON.MeshBuilder.CreateBox('balance-guide', {
        width: 0.02, height: 0.02, depth: 0.02
    }, currentScene);
    balanceGuide.position.copyFrom(robot.chassis.position);
    balanceGuide.isVisible = false;
    const balanceGuideAggregate = new BABYLON.PhysicsAggregate(
        balanceGuide, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: 0, restitution: 0 }, currentScene);
    balanceGuideAggregate.shape.filterMembershipMask = 0;
    balanceGuideAggregate.shape.filterCollideMask = 0;
    const balanceAxis = BABYLON.PhysicsConstraintAxis;
    const balanceConstraint = new BABYLON.Physics6DoFConstraint({
        pivotA: BABYLON.Vector3.Zero(),
        pivotB: BABYLON.Vector3.Zero(),
        axisA: BABYLON.Axis.X,
        axisB: BABYLON.Axis.X,
        perpAxisA: BABYLON.Axis.Y,
        perpAxisB: BABYLON.Axis.Y,
        collision: false
    }, [
        { axis: balanceAxis.LINEAR_X, minLimit: 0, maxLimit: 0 },
        { axis: balanceAxis.LINEAR_Y, minLimit: 0, maxLimit: 0 },
        { axis: balanceAxis.ANGULAR_X, minLimit: 0, maxLimit: 0 },
        { axis: balanceAxis.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
    ], currentScene);
    balanceGuide.physicsBody.addConstraint(robot.chassis.physicsBody, balanceConstraint);
    balanceConstraint.setAxisMotorType(balanceAxis.LINEAR_Z,
        BABYLON.PhysicsConstraintMotorType.VELOCITY);
    balanceConstraint.setAxisMotorMaxForce(balanceAxis.LINEAR_Z, 80);
    balanceConstraint.setAxisMotorTarget(balanceAxis.LINEAR_Z, 0);
    robot.balanceGuide = balanceGuideAggregate;
    robot.balanceConstraint = balanceConstraint;
    robot.constraints.push(balanceConstraint);
    robot.aggregates.push(balanceGuideAggregate);
    robot.legs.forEach(function (leg) {
        const lateralGuide = BABYLON.MeshBuilder.CreateBox(
            'lateral-guide-' + leg.index, { width: 0.02, height: 0.02, depth: 0.02 }, currentScene);
        lateralGuide.position.set(leg.spec.x * QuadrupedKinematics.geometry.hipX, 0, 0);
        lateralGuide.isVisible = false;
        const lateralGuideAggregate = new BABYLON.PhysicsAggregate(
            lateralGuide, BABYLON.PhysicsShapeType.BOX,
            { mass: 0, friction: 0, restitution: 0 }, currentScene);
        lateralGuideAggregate.shape.filterMembershipMask = 0;
        lateralGuideAggregate.shape.filterCollideMask = 0;
        const lateralConstraint = new BABYLON.Physics6DoFConstraint({
            pivotA: BABYLON.Vector3.Zero(),
            pivotB: localPoint(leg.foot, lateralGuide.position),
            axisA: BABYLON.Axis.X,
            axisB: BABYLON.Axis.X,
            perpAxisA: BABYLON.Axis.Y,
            perpAxisB: BABYLON.Axis.Y,
            collision: false
        }, [
            { axis: balanceAxis.LINEAR_X, minLimit: 0, maxLimit: 0 }
        ], currentScene);
        lateralGuide.physicsBody.addConstraint(leg.foot.physicsBody, lateralConstraint);
        robot.aggregates.push(lateralGuideAggregate);
        robot.constraints.push(lateralConstraint);
    });
    footTargets = robot.legs.map(function (leg) {
        return leg.targetFoot.clone();
    });
    bodyMarker = BABYLON.MeshBuilder.CreateSphere('body-com-marker', {
        diameter: 0.13, segments: 16
    }, currentScene);
    bodyMarker.material = material('body-com-material', '#8b5cf6', currentScene);
    bodyMarker.isPickable = false;
    bodyTrail = new BABYLON.TrailMesh(
        'body-trail', robot.chassis, currentScene, 0.012, 360, false);
    bodyTrail.material = material('body-trail-material', '#8b5cf6', currentScene);
    task = new QuadrupedTask({ enter: enterTaskState });
    task.reset(scenario);
    physicsViewer = new BABYLON.Debug.PhysicsViewer(currentScene);
    currentScene.onBeforePhysicsObservable.add(function () { updatePhysics(TIME_STEP); });
    currentScene.onAfterRenderObservable.add(updateReadouts);
    return currentScene;
}

function getJointAngle(leg, type) {
    const upperDirection = rotate(BABYLON.Axis.Y, leg.upper.rotationQuaternion).normalize();
    const hip = Math.atan2(upperDirection.z, -upperDirection.y) / DEG;
    if (type === 'hip') {
        return hip;
    }
    const lowerDirection = rotate(BABYLON.Axis.Y, leg.lower.rotationQuaternion).normalize();
    const globalLower = Math.atan2(lowerDirection.z, -lowerDirection.y) / DEG;
    return wrapAngle(globalLower - hip);
}

function wrapAngle(value) {
    return Math.atan2(Math.sin(value * DEG), Math.cos(value * DEG)) / DEG;
}

function setJointTarget(joint, measured, target) {
    if (gait === 'stand' && robot.legs.every(function (leg) { return leg.contact; })) {
        joint.constraint.setAxisMotorTarget(joint.motorAxis, 0);
        return;
    }
    const clamped = BABYLON.Scalar.Clamp(target, joint.minAngle, joint.maxAngle);
    const error = wrapAngle(clamped - measured);
    const deadband = 0.7;
    const magnitude = gait === 'stand'
        ? (joint.type === 'hip' ? 0.08 : 0.12)
        : (joint.type === 'hip' ? 0.45 : 0.55);
    const velocity = error > deadband ? -magnitude : error < -deadband ? magnitude : 0;
    joint.constraint.setAxisMotorMaxForce(joint.motorAxis, joint.torque);
    joint.constraint.setAxisMotorTarget(joint.motorAxis, velocity);
}

function updateFootTargets() {
    robot.legs.forEach(function (leg, index) {
        const target = gait === 'stand'
            ? {
                relativeZ: 0,
                relativeY: QuadrupedKinematics.geometry.footHeight -
                    QuadrupedKinematics.geometry.hipHeight,
                phase: 0,
                contactExpected: true
            }
            : QuadrupedGait.footTarget(index, gaitTime, {
                gait: gait,
                stride: stride,
                lift: stepHeight,
                frequency: gaitFrequency
            });
        const ik = QuadrupedKinematics.inverse(target.relativeZ, target.relativeY);
        if (ik.reachable) {
            leg.targetHip = ik.hip;
            leg.targetKnee = ik.knee;
        }
        leg.phase = target.phase;
        leg.contactExpected = target.contactExpected;
        const hipWorld = robot.chassis.position.add(rotate(new BABYLON.Vector3(
            leg.spec.x * QuadrupedKinematics.geometry.hipX,
            QuadrupedKinematics.geometry.hipHeight - 1.05,
            leg.spec.z * QuadrupedKinematics.geometry.hipZ),
        robot.chassis.rotationQuaternion));
        footTargets[index] = hipWorld.add(rotate(new BABYLON.Vector3(
            0, target.relativeY, target.relativeZ), robot.chassis.rotationQuaternion));
        leg.targetFoot = footTargets[index].clone();
        leg.targetMarker.position.copyFrom(leg.targetFoot);
    });
}

function updatePhysics(dt) {
    if (autoDemo && task && task.active) {
        gaitTime += dt;
    }
    updateFootTargets();
    for (const leg of robot.legs) {
        const hipAngle = getJointAngle(leg, 'hip');
        const kneeAngle = getJointAngle(leg, 'knee');
        setJointTarget(leg.hipMotor, hipAngle, leg.targetHip);
        setJointTarget(leg.kneeMotor, kneeAngle, leg.targetKnee);
    }
    if (task && (autoDemo || !task.paused)) {
        task.update(dt, {
            contacts: robot.legs.filter(function (leg) { return leg.contact; }).length,
            bodySpeed: robot.chassisAggregate.body.getLinearVelocity().length(),
            forwardDistance: robot.chassis.position.z,
            finite: robot.chassis.position.asArray().every(Number.isFinite)
        });
    }
    physicsTicks++;
}

function enterTaskState(state) {
    if (state === 'STAND') {
        gait = 'stand';
    } else if (state === 'CRAWL') {
        gait = 'crawl';
        gaitTime = 0;
    } else if (state === 'TROT') {
        gait = 'trot';
        gaitTime = 0;
        payloadMass = scenario === 'payload' ? 4 : 0;
    } else if (state === 'STOP' || state === 'SUCCESS') {
        gait = 'stand';
        payloadMass = 0;
    }
    robot.chassisAggregate.body.setMassProperties({ mass: BODY_MASS + payloadMass });
    if (scenario === 'low-torque') {
        robot.legs.forEach(function (leg) {
            leg.hipMotor.torque = 24;
            leg.kneeMotor.torque = 16;
        });
    }
    document.getElementById('task-state').textContent = state;
    if (document.getElementById('gait')) {
        document.getElementById('gait').value = gait;
    }
}

function supportMargin() {
    const feet = robot.legs.filter(function (leg) { return leg.contact; }).map(function (leg) {
        return { x: leg.foot.position.x, z: leg.foot.position.z };
    });
    if (feet.length < 3) {
        return -1;
    }
    const center = feet.reduce(function (value, foot) {
        return { x: value.x + foot.x / feet.length, z: value.z + foot.z / feet.length };
    }, { x: 0, z: 0 });
    feet.sort(function (a, b) {
        return Math.atan2(a.z - center.z, a.x - center.x) -
            Math.atan2(b.z - center.z, b.x - center.x);
    });
    let margin = Infinity;
    for (let index = 0; index < feet.length; index++) {
        const a = feet[index];
        const b = feet[(index + 1) % feet.length];
        const edgeX = b.x - a.x;
        const edgeZ = b.z - a.z;
        const px = robot.chassis.position.x - a.x;
        const pz = robot.chassis.position.z - a.z;
        const cross = edgeX * pz - edgeZ * px;
        const length = Math.hypot(edgeX, edgeZ);
        margin = Math.min(margin, Math.abs(cross) / Math.max(0.01, length));
    }
    return margin;
}

function updateReadouts() {
    bodyMarker.position.set(robot.chassis.position.x, 0.03, robot.chassis.position.z);
    const euler = robot.chassis.rotationQuaternion.toEulerAngles();
    const contacts = robot.legs.filter(function (leg) { return leg.contact; }).length;
    document.getElementById('body-pose').textContent =
        robot.chassis.position.asArray().map(function (value) { return value.toFixed(2); }).join(' / ') +
        ' m';
    document.getElementById('body-angles').textContent =
        (euler.x / DEG).toFixed(1) + ' / ' + (euler.z / DEG).toFixed(1) + ' deg';
    document.getElementById('body-speed').textContent =
        robot.chassisAggregate.body.getLinearVelocity().length().toFixed(2) + ' m/s';
    document.getElementById('contact-count').textContent = contacts + ' / 4';
    document.getElementById('support-margin').textContent =
        (supportMargin() * 1000).toFixed(0) + ' mm';
    document.getElementById('payload-value').textContent = payloadMass.toFixed(1) + ' kg';
    document.getElementById('hip-torque').value = robot.legs[0].hipMotor.torque;
    document.getElementById('hip-torque-value').textContent =
        robot.legs[0].hipMotor.torque.toFixed(0) + ' N m';
    document.getElementById('knee-torque').value = robot.legs[0].kneeMotor.torque;
    document.getElementById('knee-torque-value').textContent =
        robot.legs[0].kneeMotor.torque.toFixed(0) + ' N m';
    document.getElementById('gait-phase').textContent = (gaitTime * gaitFrequency * 360 % 360).toFixed(0) + ' deg';
    robot.legs.forEach(function (leg) {
        const name = 'leg-' + leg.index;
        document.getElementById(name + '-phase').textContent =
            (leg.phase * 100).toFixed(0) + ' % / ' +
            (leg.contactExpected ? 'swing planned' : 'swing');
        document.getElementById(name + '-contact').textContent =
            leg.contact ? 'STANCE' : leg.contactExpected ? 'NO CONTACT' : 'SWING';
        document.getElementById(name + '-angles').textContent =
            getJointAngle(leg, 'hip').toFixed(1) + ' / ' +
            getJointAngle(leg, 'knee').toFixed(1) + ' deg';
    });
    if (task) {
        document.getElementById('task-state').textContent = task.state;
        document.getElementById('cycle-time').textContent = task.elapsed.toFixed(1) + ' s';
        document.getElementById('task-counts').textContent =
            task.successes + ' / ' + task.failures;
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
    bodyTrail.dispose();
    physicsViewer.dispose();
    robot.constraints.forEach(function (constraint) { constraint.dispose(); });
    robot.aggregates.forEach(function (aggregate) { aggregate.dispose(); });
    scene.dispose();
    gait = 'stand';
    gaitTime = 0;
    stride = 0.12;
    stepHeight = 0.20;
    gaitFrequency = 0.35;
    payloadMass = scenario === 'payload' ? 4 : 0;
    physicsTicks = 0;
    scene = createScene();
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
    document.getElementById('stride-value').textContent = (stride * 100).toFixed(0) + ' mm';
    document.getElementById('step-height').value = stepHeight;
    document.getElementById('step-height-value').textContent =
        (stepHeight * 1000).toFixed(0) + ' mm';
    document.getElementById('gait-frequency').value = gaitFrequency;
    document.getElementById('gait-frequency-value').textContent =
        gaitFrequency.toFixed(2) + ' Hz';
    document.getElementById('payload').value = payloadMass;
    document.getElementById('payload-value').textContent = payloadMass.toFixed(1) + ' kg';
    setDemo(true);
    setPhysicsShapes(true);
    updateReadouts();
}

function setupControls() {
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
    document.getElementById('gait').addEventListener('change', function (event) {
        gait = event.target.value;
        gaitTime = 0;
    });
    document.getElementById('stride').addEventListener('input', function (event) {
        stride = Number(event.target.value);
        document.getElementById('stride-value').textContent = (stride * 100).toFixed(0) + ' mm';
    });
    document.getElementById('step-height').addEventListener('input', function (event) {
        stepHeight = Number(event.target.value);
        document.getElementById('step-height-value').textContent =
            (stepHeight * 1000).toFixed(0) + ' mm';
    });
    document.getElementById('gait-frequency').addEventListener('input', function (event) {
        gaitFrequency = Number(event.target.value);
        document.getElementById('gait-frequency-value').textContent =
            gaitFrequency.toFixed(2) + ' Hz';
    });
    document.getElementById('payload').addEventListener('input', function (event) {
        payloadMass = Number(event.target.value);
        robot.chassisAggregate.body.setMassProperties({ mass: BODY_MASS + payloadMass });
        document.getElementById('payload-value').textContent = payloadMass.toFixed(1) + ' kg';
    });
    document.getElementById('hip-torque').addEventListener('input', function (event) {
        const torque = Number(event.target.value);
        robot.legs.forEach(function (leg) {
            leg.hipMotor.torque = torque;
            leg.hipMotor.constraint.setAxisMotorMaxForce(leg.hipMotor.motorAxis, torque);
        });
        document.getElementById('hip-torque-value').textContent = torque.toFixed(0) + ' N m';
    });
    document.getElementById('knee-torque').addEventListener('input', function (event) {
        const torque = Number(event.target.value);
        robot.legs.forEach(function (leg) {
            leg.kneeMotor.torque = torque;
            leg.kneeMotor.constraint.setAxisMotorMaxForce(leg.kneeMotor.motorAxis, torque);
        });
        document.getElementById('knee-torque-value').textContent = torque.toFixed(0) + ' N m';
    });
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
    });
    document.getElementById('gravity').addEventListener('change', function (event) {
        scene.getPhysicsEngine().setGravity(
            new BABYLON.Vector3(0, event.target.checked ? -9.81 : 0, 0));
    });
    document.getElementById('axes').addEventListener('change', function (event) {
        robot.jointAxes.forEach(function (axis) { axis.setEnabled(event.target.checked); });
    });
    document.getElementById('shapes').addEventListener('change', function (event) {
        setPhysicsShapes(event.target.checked);
    });
    document.getElementById('targets').addEventListener('change', function (event) {
        robot.legs.forEach(function (leg) { leg.targetMarker.setEnabled(event.target.checked); });
    });
    document.getElementById('trail').addEventListener('change', function (event) {
        bodyTrail.setEnabled(event.target.checked);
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
        task.pause();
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
