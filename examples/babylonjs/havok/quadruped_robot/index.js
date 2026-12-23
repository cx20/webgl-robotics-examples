const TIME_STEP = 1 / 240;
const DEG = Math.PI / 180;
const HIP_TORQUE_DEFAULT = 90;
const KNEE_TORQUE_DEFAULT = 70;
// Range (deg) of the sideways axis of the hips. It has the torque of the hip.
const SIDE_LIMIT = 35;
// Least moment of inertia (kg m^2) of a link about its own length, when the hip
// has two axes. It stands for the rotors of the geared motors in the leg. With
// that of the thin cylinder alone (0.0009) the leg shook about its length at up
// to 15 rad/s, and the foot was up to 0.4 m off its place.
const SIDE_LINK_INERTIA = 0.01;
const HIP_TORQUE_LOW = 4;
const KNEE_TORQUE_LOW = 3;
const BODY_MASS = 6;
const UPPER_MASS = 0.6;
const LOWER_MASS = 0.4;
const FOOT_MASS = 0.2;
const FRICTION_DEFAULT = 0.95;
// Slow walking on level ground needs very little traction, so the failure
// scenario uses a nearly frictionless floor.
const FRICTION_LOW = 0.01;
const BODY_HEIGHT = 1.05;
const FOOT_RADIUS = 0.06;
const NORMAL_GAIT = { stride: 0.18, frequency: 0.50 };
const SLOW_GAIT = { stride: 0.12, frequency: 0.35 };
const STEP_HEIGHT_DEFAULT = 0.10;
// Joint servo: velocity command = target rate + gain * angle error, executed
// by the torque-limited Havok velocity motor. The target rate (feed-forward)
// does the tracking; the gain only removes drift. A high gain makes the body
// resonate on the compliant leg constraints, so it is kept low on purpose.
const JOINT_GAIN = 2;
const JOINT_MAX_SPEED = 8;
// The constraint's positive ANGULAR_X rotation is opposite to the joint angle
// convention used by QuadrupedKinematics.
const MOTOR_SIGN = -1;
const SIDE_SIGN = 1;
const CONTACT_HOLD_TICKS = 4;
const SLIP_SPEED_THRESHOLD = 0.03;
const COLOR = ['#387ace', '#e89538', '#20a69a', '#d14f7f'];
let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let robot;
let physicsViewer;
let task;
let camera;
let gait = 'stand';
const gaitGenerator = QuadrupedGait.create();
// Balance without a guide; see quadruped-balance.js.
const balance = QuadrupedBalance.create({
    geometry: QuadrupedKinematics.geometry,
    legs: QuadrupedKinematics.legs,
    masses: { upper: UPPER_MASS, lower: LOWER_MASS, foot: FOOT_MASS }
});
// Capture steps and recovery with the sideways hips; see quadruped-footsteps.js.
const footsteps = QuadrupedFootsteps.create({
    geometry: QuadrupedKinematics.geometry, legs: QuadrupedKinematics.legs
});
const pushes = QuadrupedPushes.create();
// 'control' (no guide, twelve joints), 'locked' (the same control without
// sideways hips), 'none' (no guide, no control) or 'guide'.
let balanceMode = document.getElementById('balance').value;
let stride = NORMAL_GAIT.stride;
let stepHeight = STEP_HEIGHT_DEFAULT;
let gaitFrequency = NORMAL_GAIT.frequency;
let slipDistance = 0;
let payloadMass = 0;
let scenario = 'normal';
let autoDemo = true;
let footTargets = [];
let bodyMarker;
let captureMarker;
let bodyTrail;
let physicsTicks = 0;
// Way (m) along +Z during recoveries. It is no part of the walk.
let pushedDistance = 0;
let lastForward = 0;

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
        axis.normalize(), Math.acos(BABYLON.Scalar.Clamp(BABYLON.Axis.Y.dot(normalized), -1, 1)));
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

function stiffenLink(body) {
    const properties = body.getMassProperties();
    const inertia = properties.inertia;
    // Havok takes the moments of inertia for a mass of 1.
    properties.inertia = new BABYLON.Vector3(inertia.x,
        Math.max(inertia.y, SIDE_LINK_INERTIA / properties.mass), inertia.z);
    body.setMassProperties(properties);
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
    const aggregate = hullAggregate(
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
    parent, child, pivot, minAngle, maxAngle, homeAngle, maxForce, currentScene, sideways) {
    // The constraint angle is zero in the home pose it is created in.
    const limitA = MOTOR_SIGN * (minAngle - homeAngle) * DEG;
    const limitB = MOTOR_SIGN * (maxAngle - homeAngle) * DEG;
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
        {
            axis: A.ANGULAR_X,
            minLimit: Math.min(limitA, limitB),
            maxLimit: Math.max(limitA, limitB)
        },
        { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
        {
            axis: A.ANGULAR_Z,
            minLimit: sideways ? -SIDE_LIMIT * DEG : 0,
            maxLimit: sideways ? SIDE_LIMIT * DEG : 0
        }
    ], currentScene);
    parent.physicsBody.addConstraint(child.physicsBody, constraint);
    constraint.isCollisionsEnabled = false;
    constraint.setAxisMotorType(A.ANGULAR_X, BABYLON.PhysicsConstraintMotorType.VELOCITY);
    constraint.setAxisMotorMaxForce(A.ANGULAR_X, maxForce);
    constraint.setAxisMotorTarget(A.ANGULAR_X, 0);
    if (sideways) {
        constraint.setAxisMotorType(A.ANGULAR_Z, BABYLON.PhysicsConstraintMotorType.VELOCITY);
        constraint.setAxisMotorMaxForce(A.ANGULAR_Z, maxForce);
        constraint.setAxisMotorTarget(A.ANGULAR_Z, 0);
    }
    return {
        constraint,
        motorAxis: A.ANGULAR_X,
        torque: maxForce,
        minAngle: minAngle,
        maxAngle: maxAngle,
        lastTarget: homeAngle
    };
}

function createQuadruped(currentScene, shadow, surfaces) {
    const aggregates = [];
    const constraints = [];
    const legs = [];
    const jointAxes = [];
    const sideways = balanceMode === 'control';
    const chassis = BABYLON.MeshBuilder.CreateBox('quadruped-body', {
        width: 0.86, height: 0.24, depth: 1.10
    }, currentScene);
    chassis.position.y = BODY_HEIGHT;
    chassis.rotationQuaternion = BABYLON.Quaternion.Identity();
    chassis.material = material('quadruped-body-material', '#48576b', currentScene);
    chassis.receiveShadows = true;
    shadow.addShadowCaster(chassis);
    const chassisAggregate = hullAggregate(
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
            hipPoint, kneePoint, 0.11, UPPER_MASS, COLOR[index], currentScene, shadow);
        const lower = createCylinderLink(
            spec.name.toLowerCase().replace(' ', '-') + '-lower',
            kneePoint, footPoint, 0.09, LOWER_MASS, COLOR[index], currentScene, shadow);
        if (sideways) {
            stiffenLink(upper.aggregate.body);
            stiffenLink(lower.aggregate.body);
        }
        aggregates.push(upper.aggregate, lower.aggregate);
        const hip = createMotorConstraint(
            chassis, upper.mesh, hipPoint, -75, 35, home.hip,
            scenario === 'low-torque' ? HIP_TORQUE_LOW : HIP_TORQUE_DEFAULT, currentScene, sideways);
        const knee = createMotorConstraint(
            upper.mesh, lower.mesh, kneePoint, 10, 145, home.knee,
            scenario === 'low-torque' ? KNEE_TORQUE_LOW : KNEE_TORQUE_DEFAULT, currentScene);
        hip.type = 'hip';
        knee.type = 'knee';
        // The second motor of the same constraint. Its axis belongs to the body.
        const side = sideways ? {
            constraint: hip.constraint,
            motorAxis: BABYLON.PhysicsConstraintAxis.ANGULAR_Z,
            torque: hip.torque,
            minAngle: -SIDE_LIMIT,
            maxAngle: SIDE_LIMIT,
            lastTarget: 0
        } : null;
        constraints.push(hip.constraint, knee.constraint);
        // A ball foot keeps the contact point independent of the shank angle.
        const foot = BABYLON.MeshBuilder.CreateSphere(spec.name.toLowerCase().replace(' ', '-') + '-foot', {
            diameter: FOOT_RADIUS * 2, segments: 16
        }, currentScene);
        foot.position.copyFrom(footPoint);
        // Same orientation as the shank, so the lock constraint frames of
        // both bodies coincide and the lock starts without any error.
        foot.rotationQuaternion = lower.mesh.rotationQuaternion.clone();
        foot.material = material('foot-material-' + index, '#f2c94c', currentScene);
        foot.receiveShadows = true;
        shadow.addShadowCaster(foot);
        const footAggregate = new BABYLON.PhysicsAggregate(
            foot, BABYLON.PhysicsShapeType.SPHERE,
            {
                mass: FOOT_MASS,
                friction: scenario === 'low-friction' ? FRICTION_LOW : FRICTION_DEFAULT,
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
        // Started and continued contact events refresh a tick stamp; the
        // contact flag is derived from it with a short hold so that solver
        // noise cannot make the flag chatter.
        footAggregate.body.setCollisionCallbackEnabled(true);
        footAggregate.body.getCollisionObservable().add(function (event) {
            if (surfaces.has(event.collidedAgainst)) {
                legs[index].lastContactTick = physicsTicks;
            }
        });
        const hipAxis = BABYLON.MeshBuilder.CreateLines('hip-axis-' + index, {
            points: [
                new BABYLON.Vector3(-0.16, 0, 0),
                new BABYLON.Vector3(0.16, 0, 0)
            ]
        }, currentScene);
        hipAxis.parent = chassis;
        hipAxis.position.copyFrom(hipPoint.subtract(chassis.position));
        hipAxis.color = BABYLON.Color3.FromHexString(COLOR[index]);
        hipAxis.isPickable = false;
        const targetMarker = BABYLON.MeshBuilder.CreateSphere('foot-target-' + index, {
            diameter: 0.07, segments: 12
        }, currentScene);
        targetMarker.material = material('foot-target-material-' + index, '#8b5cf6', currentScene);
        targetMarker.isPickable = false;
        jointAxes.push(hipAxis);
        if (sideways) {
            const sideAxis = BABYLON.MeshBuilder.CreateLines('side-axis-' + index, {
                points: [
                    new BABYLON.Vector3(0, 0, -0.16),
                    new BABYLON.Vector3(0, 0, 0.16)
                ]
            }, currentScene);
            sideAxis.parent = chassis;
            sideAxis.position.copyFrom(hipAxis.position);
            sideAxis.color = hipAxis.color;
            sideAxis.isPickable = false;
            jointAxes.push(sideAxis);
        }
        legs.push({
            index: index,
            spec: spec,
            hipPoint: hipPoint,
            upper: upper.mesh,
            lower: lower.mesh,
            foot: foot,
            hipMotor: hip,
            kneeMotor: knee,
            sideMotor: side,
            upperAggregate: upper.aggregate,
            lowerAggregate: lower.aggregate,
            footAggregate: footAggregate,
            contact: false,
            lastContactTick: -10000,
            targetMarker: targetMarker,
            targetFoot: footPoint.clone(),
            targetHip: home.hip,
            targetKnee: home.knee,
            targetSide: 0,
            phase: 0,
            contactExpected: true
        });
    });
    return {
        chassis, chassisAggregate, legs, aggregates, constraints, jointAxes
    };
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
    camera = new BABYLON.ArcRotateCamera('camera', -Math.PI / 5, Math.PI / 2.6,
        4.4, new BABYLON.Vector3(0, 0.6, 0), currentScene);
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
    // A thick box gives the feet a well-defined surface at y = 0.
    const ground = BABYLON.MeshBuilder.CreateBox('ground', {
        width: 16, height: 0.5, depth: 16
    }, currentScene);
    ground.position.y = -0.25;
    ground.material = material('ground-material', '#636b76', currentScene);
    ground.receiveShadows = true;
    const groundAggregate = hullAggregate(
        ground, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: scenario === 'low-friction' ? FRICTION_LOW : FRICTION_DEFAULT, restitution: 0 },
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
    const surfaces = new Set([groundAggregate.body]);
    const terrain = walkingTerrain().map(b => {
        const mesh = BABYLON.MeshBuilder.CreateBox(b.name,
            { width: b.width, height: b.height, depth: b.length }, currentScene);
        mesh.position.set(0, b.y, b.z);
        mesh.rotationQuaternion = BABYLON.Quaternion.RotationAxis(BABYLON.Axis.X, b.angle);
        mesh.material = material(b.name, '#408582', currentScene);
        mesh.receiveShadows = true;
        const tile = hullAggregate(mesh, BABYLON.PhysicsShapeType.BOX,
            { mass: 0, friction: scenario === 'low-friction' ? FRICTION_LOW : FRICTION_DEFAULT, restitution: 0 }, currentScene);
        tile.shape.filterMembershipMask = 16;
        tile.shape.filterCollideMask = 1 | 8;
        surfaces.add(tile.body);
        return tile;
    });
    robot = createQuadruped(currentScene, shadow, surfaces);
    robot.aggregates.push(...terrain);
    robot.aggregates.push(groundAggregate);
    // Planar training rail, only for the balance mode 'guide': a static anchor
    // keeps the body in the sagittal plane (no lateral drift, roll or yaw).
    // Height, pitch and forward motion stay free, so the legs carry the full
    // body weight. In the other modes nothing is attached to the anchor.
    const balanceGuide = BABYLON.MeshBuilder.CreateBox('balance-guide', {
        width: 0.02, height: 0.02, depth: 0.02
    }, currentScene);
    balanceGuide.position.copyFrom(robot.chassis.position);
    balanceGuide.isVisible = false;
    const balanceGuideAggregate = hullAggregate(
        balanceGuide, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: 0, restitution: 0 }, currentScene);
    balanceGuideAggregate.shape.filterMembershipMask = 0;
    balanceGuideAggregate.shape.filterCollideMask = 0;
    if (balanceMode === 'guide') {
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
            { axis: balanceAxis.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: balanceAxis.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
        ], currentScene);
        balanceGuide.physicsBody.addConstraint(robot.chassis.physicsBody, balanceConstraint);
        robot.balanceConstraint = balanceConstraint;
        robot.constraints.push(balanceConstraint);
    }
    robot.balanceGuide = balanceGuideAggregate;
    robot.aggregates.push(balanceGuideAggregate);
    footTargets = robot.legs.map(function (leg) {
        return leg.targetFoot.clone();
    });
    bodyMarker = BABYLON.MeshBuilder.CreateSphere('body-com-marker', {
        diameter: 0.13, segments: 16
    }, currentScene);
    bodyMarker.material = material('body-com-material', '#8b5cf6', currentScene);
    bodyMarker.isPickable = false;
    captureMarker = BABYLON.MeshBuilder.CreateSphere('capture-marker', {
        diameter: 0.09, segments: 16
    }, currentScene);
    captureMarker.material = material('capture-material', '#facc15', currentScene);
    captureMarker.isPickable = false;
    captureMarker.setEnabled(balanceMode === 'control');
    bodyTrail = createTrail('body-trail', 0.012, 360, '#8b5cf6', currentScene);
    task = new QuadrupedTask({ enter: enterTaskState });
    task.reset(scenario);
    physicsViewer = new BABYLON.Debug.PhysicsViewer(currentScene);
    currentScene.onBeforePhysicsObservable.add(function () { updatePhysics(TIME_STEP); });
    currentScene.onAfterRenderObservable.add(updateReadouts);
    return currentScene;
}

function linkAngle(mesh, reference) {
    const direction = rotate(rotate(BABYLON.Axis.Y, mesh.rotationQuaternion),
        reference.rotationQuaternion.conjugate());
    return Math.atan2(direction.z, -direction.y) / DEG;
}

// Hip angle is measured against the body and knee angle against the upper
// link, which are the same pairs of bodies the motors act between.
function getJointAngle(leg, type) {
    if (leg.sideMotor) {
        return sidewaysLegAngles(leg)[type];
    }
    const hip = linkAngle(leg.upper, robot.chassis);
    if (type === 'hip') {
        return hip;
    }
    return wrapAngle(linkAngle(leg.lower, robot.chassis) - hip);
}

// With the sideways axis the leg turns about the Z axis of the body and then
// bends in its own plane.
function sidewaysLegAngles(leg) {
    const toBody = robot.chassis.rotationQuaternion.conjugate();
    const upper = rotate(rotate(BABYLON.Axis.Y, leg.upper.rotationQuaternion), toBody);
    const lower = rotate(rotate(BABYLON.Axis.Y, leg.lower.rotationQuaternion), toBody);
    const side = Math.atan2(upper.x, -upper.y);
    const down = Math.hypot(upper.x, upper.y);
    const hip = Math.atan2(upper.z, down) / DEG;
    const lowerDown = lower.x * Math.sin(side) - lower.y * Math.cos(side);
    return { side: side / DEG, hip: hip, knee: wrapAngle(Math.atan2(lower.z, lowerDown) / DEG - hip) };
}

function wrapAngle(value) {
    return Math.atan2(Math.sin(value * DEG), Math.cos(value * DEG)) / DEG;
}

function setJointTarget(joint, measured, target, dt) {
    const clamped = BABYLON.Scalar.Clamp(target, joint.minAngle, joint.maxAngle);
    const feedForward = wrapAngle(clamped - joint.lastTarget) * DEG / dt;
    joint.lastTarget = clamped;
    const error = wrapAngle(clamped - measured) * DEG;
    const velocity = BABYLON.Scalar.Clamp(
        feedForward + JOINT_GAIN * error, -JOINT_MAX_SPEED, JOINT_MAX_SPEED);
    joint.constraint.setAxisMotorMaxForce(joint.motorAxis, joint.torque);
    joint.constraint.setAxisMotorTarget(joint.motorAxis,
        (joint.motorAxis === BABYLON.PhysicsConstraintAxis.ANGULAR_Z ? SIDE_SIGN : MOTOR_SIGN) * velocity);
}

function updateFootTargets(dt) {
    const sideways = balanceMode === 'control';
    const balanced = sideways || balanceMode === 'locked';
    if (sideways && footsteps.state.restart) {
        gaitGenerator.rest();
        balance.rest();
    }
    const targets = gaitGenerator.update(sideways ? dt * footsteps.state.rate : dt, {
        gait: gait,
        stride: stride,
        lift: stepHeight,
        frequency: gaitFrequency,
        trotDuty: balanced
            ? balance.trotDuty(QuadrupedGait.patterns.trot, gaitFrequency) : undefined
    });
    if (balanced) {
        balance.settings.steer = sideways ? 0 : QuadrupedBalance.defaults.steer;
        balance.update(dt, targets, gaitGenerator.state,
            QuadrupedGait.patterns[gaitGenerator.state.gait], stride, gaitFrequency, {
                mass: BODY_MASS + payloadMass,
                x: robot.chassis.position.x,
                rotation: robot.chassis.rotationQuaternion,
                angularVelocity: robot.chassisAggregate.body.getAngularVelocity(),
                level: sideways && footsteps.state.recovering ? 1 : 0
            });
    }
    if (sideways) {
        footsteps.update(dt, targets, gaitGenerator.state,
            QuadrupedGait.patterns[gaitGenerator.state.gait], gaitFrequency, balance.state, {
                x: robot.chassis.position.x,
                attitude: QuadrupedBalance.attitude(robot.chassis.rotationQuaternion),
                turnRate: robot.chassisAggregate.body.getAngularVelocity().y,
                contacts: robot.legs.map(function (leg) { return physicsTicks - leg.lastContactTick <= 1; }),
                centre: centerOfMassMotion()
            });
    }
    const geometry = QuadrupedKinematics.geometry;
    robot.legs.forEach(function (leg, index) {
        const target = targets[index];
        const relativeY = geometry.footHeight - geometry.hipHeight + target.lift;
        const relativeX = leg.sideMotor && target.relativeX || 0;
        const ik = QuadrupedKinematics.inverseSideways(relativeX, target.relativeZ, relativeY);
        if (ik.reachable) {
            leg.targetHip = ik.hip;
            leg.targetKnee = ik.knee;
            leg.targetSide = ik.side;
        }
        leg.phase = target.phase;
        leg.contactExpected = target.contactExpected;
        const hipWorld = robot.chassis.position.add(rotate(new BABYLON.Vector3(
            leg.spec.x * geometry.hipX,
            geometry.hipHeight - BODY_HEIGHT,
            leg.spec.z * geometry.hipZ),
        robot.chassis.rotationQuaternion));
        footTargets[index] = hipWorld.add(rotate(new BABYLON.Vector3(
            relativeX, relativeY, target.relativeZ), robot.chassis.rotationQuaternion));
        leg.targetFoot = footTargets[index].clone();
        leg.targetMarker.position.copyFrom(leg.targetFoot);
    });
}

function updatePhysics(dt) {
    for (const leg of robot.legs) {
        leg.contact = physicsTicks - leg.lastContactTick <= CONTACT_HOLD_TICKS;
    }
    const push = pushes.impulse(dt, task, scenario === 'pushed' ? QuadrupedPushes.planned : null);
    if (push) {
        robot.chassisAggregate.body.applyImpulse(new BABYLON.Vector3(push.x, 0, push.z), robot.chassis.position);
    }
    updateFootTargets(dt);
    for (const leg of robot.legs) {
        setJointTarget(leg.hipMotor, getJointAngle(leg, 'hip'), leg.targetHip, dt);
        setJointTarget(leg.kneeMotor, getJointAngle(leg, 'knee'), leg.targetKnee, dt);
        if (leg.sideMotor) {
            setJointTarget(leg.sideMotor, getJointAngle(leg, 'side'), leg.targetSide, dt);
        }
        if (leg.contact && leg.contactExpected) {
            const velocity = leg.footAggregate.body.getLinearVelocity();
            const speed = Math.hypot(velocity.x, velocity.z);
            if (speed > SLIP_SPEED_THRESHOLD) {
                slipDistance += speed * dt;
            }
        }
    }
    if (task) {
        const bodySpeed = robot.chassisAggregate.body.getLinearVelocity().length();
        const height = robot.chassis.position.y;
        const attitude = QuadrupedBalance.attitude(robot.chassis.rotationQuaternion);
        if (footsteps.state.recovering) {
            pushedDistance += robot.chassis.position.z - lastForward;
        }
        lastForward = robot.chassis.position.z;
        task.update(dt, {
            contacts: robot.legs.filter(function (leg) { return leg.contact; }).length,
            bodySpeed: bodySpeed,
            forwardDistance: robot.chassis.position.z - pushedDistance,
            commandedDistance: gaitGenerator.state.commandedDistance,
            slipDistance: slipDistance,
            gaitSettled: gaitGenerator.state.gait === 'stand' && gaitGenerator.state.settled,
            standing: Math.abs(height - BODY_HEIGHT) < 0.05 && bodySpeed < 0.02,
            collapsed: height < BODY_HEIGHT - 0.20,
            tipped: Math.max(Math.abs(attitude.pitch), Math.abs(attitude.roll)) > 0.5,
            finite: robot.chassis.position.asArray().every(Number.isFinite)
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

// Centre of mass seen from the middle of the body, and its velocity.
function centerOfMassMotion() {
    const center = centerOfMass();
    const result = { x: center.x - robot.chassis.position.x, z: center.z - robot.chassis.position.z, vx: 0, vz: 0 };
    let total = 0;
    function add(body, mass) {
        const velocity = body.getLinearVelocity();
        result.vx += velocity.x * mass;
        result.vz += velocity.z * mass;
        total += mass;
    }
    add(robot.chassisAggregate.body, BODY_MASS + payloadMass);
    for (const leg of robot.legs) {
        add(leg.upperAggregate.body, UPPER_MASS);
        add(leg.lowerAggregate.body, LOWER_MASS);
        add(leg.footAggregate.body, FOOT_MASS);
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
        return { x: leg.foot.position.x, z: leg.foot.position.z };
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
        return Math.atan2(a.z - middle.z, a.x - middle.x) -
            Math.atan2(b.z - middle.z, b.x - middle.x);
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
    const center = centerOfMass();
    bodyMarker.position.set(center.x, 0.03, center.z);
    extendTrail(bodyTrail, robot.chassis.position);
    captureMarker.position.set(robot.chassis.position.x + footsteps.state.capture.x, 0.03,
        robot.chassis.position.z + footsteps.state.capture.z);
    camera.target.x += (robot.chassis.position.x - camera.target.x) * 0.05;
    camera.target.z += (robot.chassis.position.z - camera.target.z) * 0.05;
    const euler = robot.chassis.rotationQuaternion.toEulerAngles();
    const contacts = robot.legs.filter(function (leg) { return leg.contact; }).length;
    document.getElementById('body-pose').textContent =
        robot.chassis.position.asArray().map(function (value) { return value.toFixed(2); }).join(' / ') +
        ' m';
    document.getElementById('body-angles').textContent =
        (euler.x / DEG).toFixed(1) + ' / ' + (euler.z / DEG).toFixed(1) + ' deg';
    const attitude = QuadrupedBalance.attitude(robot.chassis.rotationQuaternion);
    document.getElementById('body-course').textContent =
        (attitude.yaw / DEG).toFixed(1) + ' deg / ' + (robot.chassis.position.x * 1000).toFixed(0) + ' mm';
    document.getElementById('body-speed').textContent =
        robot.chassisAggregate.body.getLinearVelocity().length().toFixed(2) + ' m/s';
    document.getElementById('contact-count').textContent = contacts + ' / 4';
    const margin = supportMargin();
    document.getElementById('support-margin').textContent =
        Number.isFinite(margin) ? (margin * 1000).toFixed(0) + ' mm' : '--';
    const steps = footsteps.state;
    const sideways = balanceMode === 'control';
    document.getElementById('capture-error').textContent = sideways
        ? (steps.error.x * 1000).toFixed(0) + ' / ' + (steps.error.z * 1000).toFixed(0) + ' mm' : '--';
    document.getElementById('recovery').textContent = sideways
        ? (steps.recovering ? 'STEPPING / ' : 'calm / ') + steps.recoveries : '--';
    document.getElementById('foot-slip').textContent = (slipDistance * 1000).toFixed(0) + ' mm';
    document.getElementById('payload-value').textContent = payloadMass.toFixed(1) + ' kg';
    document.getElementById('hip-torque').value = robot.legs[0].hipMotor.torque;
    document.getElementById('hip-torque-value').textContent =
        robot.legs[0].hipMotor.torque.toFixed(0) + ' N m';
    document.getElementById('knee-torque').value = robot.legs[0].kneeMotor.torque;
    document.getElementById('knee-torque-value').textContent =
        robot.legs[0].kneeMotor.torque.toFixed(0) + ' N m';
    document.getElementById('gait-phase').textContent = (gaitGenerator.state.cycle * 360 % 360).toFixed(0) + ' deg';
    robot.legs.forEach(function (leg) {
        const name = 'leg-' + leg.index;
        document.getElementById(name + '-phase').textContent =
            (leg.phase * 100).toFixed(0) + ' % / ' +
            (leg.contactExpected ? 'stance' : 'swing');
        document.getElementById(name + '-contact').textContent =
            leg.contact ? 'STANCE' : leg.contactExpected ? 'NO CONTACT' : 'SWING';
        document.getElementById(name + '-angles').textContent =
            getJointAngle(leg, 'hip').toFixed(1) + ' / ' +
            getJointAngle(leg, 'knee').toFixed(1) +
            (leg.sideMotor ? ' / ' + getJointAngle(leg, 'side').toFixed(1) : '') + ' deg';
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
            enterTaskState(task.active ? task.state : 'STOP');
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
    scene = createScene();
    syncControls();
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.querySelector('#caption strong').textContent =
        'Quadruped Robot / ' + (balanceMode === 'control' ? 12 : 8) + ' DOF';
    document.getElementById('gait').value = gait;
    document.getElementById('gravity').checked = true;
    document.getElementById('axes').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('targets').checked = true;
    document.getElementById('trail').checked = true;
    document.getElementById('stride').value = stride;
    document.getElementById('stride-value').textContent = (stride * 1000).toFixed(0) + ' mm';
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
    document.getElementById('terrain').addEventListener('change', resetSimulation);
    document.getElementById('balance').addEventListener('change', resetSimulation);
    const legContainer = document.getElementById('legs');
    robot.legs.forEach(function (leg) {
        const section = document.createElement('section');
        section.className = 'leg';
        section.innerHTML = '<h2 style="color:' + COLOR[leg.index] + '">' + leg.spec.name + '</h2>' +
            '<div class="metric"><span>Phase / mode</span><output id="leg-' + leg.index + '-phase"></output></div>' +
            '<div class="metric"><span>Hip / knee / side</span><output id="leg-' + leg.index + '-angles"></output></div>' +
            '<div class="metric"><strong>Contact</strong><output id="leg-' + leg.index + '-contact"></output></div>';
        legContainer.appendChild(section);
    });
    QuadrupedPushes.setup(pushes);
    document.getElementById('gait').addEventListener('change', function (event) {
        gait = event.target.value;
    });
    document.getElementById('stride').addEventListener('input', function (event) {
        stride = Number(event.target.value);
        document.getElementById('stride-value').textContent = (stride * 1000).toFixed(0) + ' mm';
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
        setBodyMass(robot.chassisAggregate.body, BODY_MASS + payloadMass);
        document.getElementById('payload-value').textContent = payloadMass.toFixed(1) + ' kg';
    });
    document.getElementById('hip-torque').addEventListener('input', function (event) {
        const torque = Number(event.target.value);
        robot.legs.forEach(function (leg) {
            leg.hipMotor.torque = torque;
            leg.hipMotor.constraint.setAxisMotorMaxForce(leg.hipMotor.motorAxis, torque);
            if (leg.sideMotor) {
                leg.sideMotor.torque = torque;
                leg.sideMotor.constraint.setAxisMotorMaxForce(leg.sideMotor.motorAxis, torque);
            }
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
        gait = 'stand';
        document.getElementById('gait').value = gait;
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
