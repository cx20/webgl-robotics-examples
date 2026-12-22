const TIME_STEP = 1 / 120;
const DEG = Math.PI / 180;
const WHEEL_TORQUE_DEFAULT = 30;
// Sides of the collision shape of a wheel. Havok keeps all 64 corners of this
// hull.
const WHEEL_SIDES = 32;
const CHASSIS_MASS = 3;
const PAYLOAD_MASS = 4;
const SENSOR_LENGTH = 3;
// Distance at which the robot turns toward the next waypoint, and at which
// the final goal counts as reached.
const GOAL_TOLERANCE = 0.22;
const FINAL_TOLERANCE = 0.04;
// A robot that has stopped farther than this from the final goal, or turned
// this far from the wanted heading, has missed it, whatever its controller
// believes. Half a metre is about half the track: the goal is no longer under
// the robot.
const MISS_DISTANCE = 0.5;
const MISS_ANGLE = 5 * DEG;
// The drive axle sits this far behind the chassis centre. Its midpoint is the
// point that differential-drive kinematics describes, so it is the origin of
// the robot pose.
const AXLE_OFFSET = 0.28;
// Speed and acceleration limits of the commanded motion (m/s, rad/s and per
// second). Commands are slewed, so the wheels never get a step in speed.
const MAX_LINEAR_SPEED = 0.55;
const MAX_ANGULAR_SPEED = 1.0;
const LINEAR_ACCELERATION = 0.6;
const ANGULAR_ACCELERATION = 2.5;
// Planned stops use this share of the acceleration limits.
const BRAKING_SHARE = 0.7;
const OBSTACLE_STOP_DISTANCE = 0.55;
const SPIN_TARGET_YAW = 1.35;
// A trail gets a new point when its marker has moved this far, not on every
// frame: a robot that stands still does not push the course out of its trail.
// The longest course is about 10 m.
const TRAIL_STEP = 0.02;
const TRAIL_POINTS = 600;
let canvas = document.getElementById('c');
let engine;
let scene;
let havok;
let robot;
let physicsViewer;
let task;
let autoDemo = true;
let scenario = 'normal';
// The pose that the waypoint controller steers by: 'physical' is the true pose
// of the simulator, 'odometry' is what the wheel encoders add up to.
let poseSource = 'physical';
let targetLinearSpeed = 0;
let targetAngularSpeed = 0;
let commandLinear = 0;
let commandAngular = 0;
let actualWheelSpeedLeft = 0;
let actualWheelSpeedRight = 0;
let wheelFriction = 0.95;
let payloadMass = 0;
let goals = [];
let goalIndex = 0;
let obstacleStopped = false;
let allGoalsReached = false;
let physicalYaw = 0;
let odometry = { x: 0, z: 0, yaw: 0, distance: 0 };
let goalMarker;
let odometryMarker;
let physicalMarker;
let chassisTrail;
let odometryTrail;
let sensorRays = [];
let sensorDistances = [SENSOR_LENGTH, SENSOR_LENGTH, SENSOR_LENGTH];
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

// Havok rounds the edges of a box or cylinder shape, and the physics viewer
// draws only the core of the shape, smaller by the radius of the edges on
// every side: 15 mm for a box and 5% of its smallest dimension for a
// cylinder. A convex hull has a radius of 1.5% of its smallest dimension, so
// the boxes and cylinders of this sample are convex hulls. A cylinder shape
// of Havok is a prism with 16 sides. The hull of a wheel has 32 sides, which
// roll more smoothly. The body keeps the mass properties of the box or the
// cylinder.
function hullAggregate(mesh, shapeType, options, currentScene) {
    const size = mesh.getBoundingInfo().boundingBox.extendSize.scale(2);
    const round = shapeType === BABYLON.PhysicsShapeType.CYLINDER;
    const source = round
        ? BABYLON.MeshBuilder.CreateCylinder('hull-source',
            { diameter: size.x, height: size.y, tessellation: WHEEL_SIDES }, currentScene)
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

function createRobot(currentScene, shadow) {
    const aggregates = [];
    const constraints = [];
    const wheels = [];
    const chassis = BABYLON.MeshBuilder.CreateBox('robot-chassis', {
        width: 0.82, height: 0.30, depth: 1.12
    }, currentScene);
    chassis.position.set(0, 0.42, -AXLE_OFFSET);
    chassis.rotationQuaternion = BABYLON.Quaternion.Identity();
    chassis.material = material('robot-chassis-material', '#387ace', currentScene);
    chassis.receiveShadows = true;
    shadow.addShadowCaster(chassis);
    const chassisAggregate = hullAggregate(
        chassis, BABYLON.PhysicsShapeType.BOX,
        { mass: CHASSIS_MASS + payloadMass, friction: 0.75, restitution: 0 }, currentScene);
    chassisAggregate.body.setLinearDamping(0.08);
    chassisAggregate.body.setAngularDamping(0.3);
    chassisAggregate.shape.filterMembershipMask = 1;
    chassisAggregate.shape.filterCollideMask = 2 | 4;
    currentScene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(
        chassisAggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
    aggregates.push(chassisAggregate);

    function wheel(name, side, color) {
        const center = new BABYLON.Vector3(
            side * DifferentialDrive.constants.wheelSeparation / 2,
            DifferentialDrive.constants.wheelRadius, 0);
        const mesh = BABYLON.MeshBuilder.CreateCylinder(name, {
            diameter: DifferentialDrive.constants.wheelRadius * 2,
            height: 0.12, tessellation: 40
        }, currentScene);
        mesh.position.copyFrom(center);
        mesh.rotationQuaternion = BABYLON.Quaternion.RotationAxis(BABYLON.Axis.Z, -Math.PI / 2);
        mesh.material = material(name + '-material', color, currentScene);
        mesh.receiveShadows = true;
        shadow.addShadowCaster(mesh);
        const aggregate = hullAggregate(
            mesh, BABYLON.PhysicsShapeType.CYLINDER,
            { mass: 0.45, friction: wheelFriction, restitution: 0 }, currentScene);
        aggregate.body.setLinearDamping(0.02);
        aggregate.body.setAngularDamping(0.08);
        aggregate.shape.filterMembershipMask = 8;
        aggregate.shape.filterCollideMask = 2 | 4;
        currentScene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(
            aggregate.body, BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
        aggregates.push(aggregate);
        const A = BABYLON.PhysicsConstraintAxis;
        const wheelConstraint = new BABYLON.Physics6DoFConstraint({
            pivotA: localPoint(chassis, center),
            pivotB: localPoint(mesh, center),
            axisA: BABYLON.Axis.X,
            axisB: BABYLON.Axis.Y,
            perpAxisA: BABYLON.Axis.Y,
            perpAxisB: BABYLON.Axis.X,
            collision: false
        }, [
            { axis: A.LINEAR_X, minLimit: 0, maxLimit: 0 },
            { axis: A.LINEAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.LINEAR_Z, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: A.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
        ], currentScene);
        chassis.physicsBody.addConstraint(mesh.physicsBody, wheelConstraint);
        wheelConstraint.setAxisMotorType(A.ANGULAR_X, BABYLON.PhysicsConstraintMotorType.VELOCITY);
        wheelConstraint.setAxisMotorMaxForce(A.ANGULAR_X, WHEEL_TORQUE_DEFAULT);
        wheelConstraint.setAxisMotorTarget(A.ANGULAR_X, 0);
        constraints.push(wheelConstraint);
        const axis = BABYLON.MeshBuilder.CreateLines(name + '-axis', {
            points: [
                new BABYLON.Vector3(0, -0.24, 0),
                new BABYLON.Vector3(0, 0.24, 0)
            ]
        }, currentScene);
        axis.parent = mesh;
        axis.color = BABYLON.Color3.FromHexString(color);
        axis.isPickable = false;
        wheels.push({
            name: name,
            side: side,
            mesh: mesh,
            aggregate: aggregate,
            constraint: wheelConstraint,
            motorAxis: A.ANGULAR_X,
            targetSpeed: 0,
            torque: WHEEL_TORQUE_DEFAULT,
            axis: axis
        });
    }
    wheel('left-wheel', -1, '#f2c94c');
    wheel('right-wheel', 1, '#41b6c4');

    const caster = BABYLON.MeshBuilder.CreateSphere('caster-wheel', {
        diameter: 0.24, segments: 24
    }, currentScene);
    caster.position.set(0, 0.12, -0.46 - AXLE_OFFSET);
    caster.rotationQuaternion = BABYLON.Quaternion.Identity();
    caster.material = material('caster-material', '#64748b', currentScene);
    caster.receiveShadows = true;
    shadow.addShadowCaster(caster);
    const casterAggregate = new BABYLON.PhysicsAggregate(
        caster, BABYLON.PhysicsShapeType.SPHERE,
        { mass: 0.25, friction: 0.3, restitution: 0 }, currentScene);
    casterAggregate.shape.filterMembershipMask = 8;
    casterAggregate.shape.filterCollideMask = 2 | 4;
    aggregates.push(casterAggregate);
    const casterPivot = caster.position.clone();
    const casterConstraint = new BABYLON.BallAndSocketConstraint(
        localPoint(chassis, casterPivot),
        localPoint(caster, casterPivot),
        BABYLON.Axis.Y,
        BABYLON.Axis.Y,
        currentScene);
    chassis.physicsBody.addConstraint(caster.physicsBody, casterConstraint);
    casterConstraint.isCollisionsEnabled = false;
    constraints.push(casterConstraint);
    return {
        chassis, chassisAggregate, wheels, caster, casterAggregate,
        aggregates, constraints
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

// Adds the position of the point to its trail when it has moved far enough.
function extendTrail(trail, position) {
    const head = trail.metadata.head;
    const step = position.subtract(head.position);
    if (trail.metadata.started) {
        if (step.length() < TRAIL_STEP) {
            return;
        }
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
    const camera = new BABYLON.ArcRotateCamera('camera', -Math.PI / 2.3, Math.PI / 3,
        7.5, new BABYLON.Vector3(0, 0.5, -1.2), currentScene);
    camera.attachControl(canvas, true);
    camera.lowerRadiusLimit = 3;
    camera.upperRadiusLimit = 15;
    camera.upperBetaLimit = Math.PI / 2.02;
    camera.wheelDeltaPercentage = 0.01;
    const hemi = new BABYLON.HemisphericLight('hemi',
        new BABYLON.Vector3(0, 1, 0), currentScene);
    hemi.intensity = 0.8;
    const sun = new BABYLON.DirectionalLight('sun',
        new BABYLON.Vector3(-0.5, -1, 0.6), currentScene);
    sun.position.set(4, 8, -5);
    sun.intensity = 0.9;
    const shadow = new BABYLON.ShadowGenerator(1024, sun);
    shadow.useBlurExponentialShadowMap = true;
    shadow.blurKernel = 16;
    const ground = BABYLON.MeshBuilder.CreateGround('ground', {
        width: 18, height: 18, subdivisions: 2
    }, currentScene);
    ground.material = material('ground-material', '#636b76', currentScene);
    ground.receiveShadows = true;
    // The ground is a flat plane: a box without thickness has no edges to
    // round, and no convex hull.
    const groundAggregate = new BABYLON.PhysicsAggregate(
        ground, BABYLON.PhysicsShapeType.BOX,
        { mass: 0, friction: wheelFriction, restitution: 0 }, currentScene);
    groundAggregate.shape.filterMembershipMask = 2;
    groundAggregate.shape.filterCollideMask = 1 | 8;
    const lines = [];
    for (let index = -9; index <= 9; index++) {
        lines.push([new BABYLON.Vector3(index, 0.003, -9), new BABYLON.Vector3(index, 0.003, 9)]);
        lines.push([new BABYLON.Vector3(-9, 0.003, index), new BABYLON.Vector3(9, 0.003, index)]);
    }
    const gridLines = BABYLON.MeshBuilder.CreateLineSystem('grid-1m', { lines: lines }, currentScene);
    gridLines.color = BABYLON.Color3.FromHexString('#bdc9d8');
    gridLines.isPickable = false;
    const obstacleMeshes = [];
    if (scenario === 'obstacle') {
        const obstacle = BABYLON.MeshBuilder.CreateBox('obstacle', {
            width: 1.10, height: 0.75, depth: 0.45
        }, currentScene);
        obstacle.position.set(0, 0.375, -2.6);
        obstacle.material = material('obstacle-material', '#ef6b4a', currentScene);
        obstacle.receiveShadows = true;
        obstacle.metadata = { obstacle: true };
        shadow.addShadowCaster(obstacle);
        const obstacleAggregate = hullAggregate(
            obstacle, BABYLON.PhysicsShapeType.BOX,
            { mass: 0, friction: 0.8, restitution: 0 }, currentScene);
        obstacleAggregate.shape.filterMembershipMask = 4;
        obstacleAggregate.shape.filterCollideMask = 1 | 8;
        obstacleMeshes.push(obstacle);
        robot = createRobot(currentScene, shadow);
        robot.obstacleAggregates = [obstacleAggregate];
    } else {
        robot = createRobot(currentScene, shadow);
        robot.obstacleAggregates = [];
    }
    robot.aggregates.push(groundAggregate);
    goalMarker = BABYLON.MeshBuilder.CreateTorus('goal-marker', {
        diameter: 0.44, thickness: 0.025, tessellation: 40
    }, currentScene);
    goalMarker.position.y = 0.04;
    goalMarker.material = material('goal-marker-material', '#8b5cf6', currentScene);
    goalMarker.isPickable = false;
    odometryMarker = BABYLON.MeshBuilder.CreateDisc('odometry-marker', {
        radius: 0.16, tessellation: 32
    }, currentScene);
    odometryMarker.rotation.x = Math.PI / 2;
    odometryMarker.position.y = 0.008;
    odometryMarker.material = material('odometry-marker-material', '#10b981', currentScene);
    odometryMarker.isPickable = false;
    physicalMarker = BABYLON.MeshBuilder.CreateDisc('physical-marker', {
        radius: 0.12, tessellation: 32
    }, currentScene);
    physicalMarker.rotation.x = Math.PI / 2;
    physicalMarker.position.y = 0.012;
    physicalMarker.material = material('physical-marker-material', '#ef4444', currentScene);
    physicalMarker.isPickable = false;
    for (let index = 0; index < 3; index++) {
        const ray = BABYLON.MeshBuilder.CreateCylinder('sensor-ray-' + index, {
            diameter: 0.008, height: 1, tessellation: 8
        }, currentScene);
        ray.rotationQuaternion = BABYLON.Quaternion.Identity();
        ray.material = material('sensor-ray-material-' + index, '#22c55e', currentScene);
        ray.isPickable = false;
        sensorRays.push(ray);
    }
    chassisTrail = createTrail('chassis-trail', 0.012, TRAIL_POINTS, '#2563eb', currentScene);
    odometryTrail = createTrail('odometry-trail', 0.010, TRAIL_POINTS, '#10b981', currentScene);
    robot.obstacleMeshes = obstacleMeshes;
    initializeGoals();
    task = new MobileTask({ enter: enterTaskState });
    task.reset(scenario);
    physicsViewer = new BABYLON.Debug.PhysicsViewer(currentScene);
    currentScene.onBeforePhysicsObservable.add(function () { updatePhysics(TIME_STEP); });
    currentScene.onAfterRenderObservable.add(updateReadouts);
    return currentScene;
}

function initializeGoals() {
    goalIndex = 0;
    allGoalsReached = false;
    obstacleStopped = false;
    if (scenario === 'obstacle') {
        goals = [new BABYLON.Vector3(0, 0, -4)];
    } else if (scenario === 'spin') {
        goals = [new BABYLON.Vector3(0, 0, 0)];
    } else {
        goals = [
            new BABYLON.Vector3(0, 0, -2.2),
            new BABYLON.Vector3(1.8, 0, -3.0),
            new BABYLON.Vector3(1.8, 0, -0.9),
            new BABYLON.Vector3(0, 0, 0)
        ];
    }
}

function getPhysicalYaw() {
    return DifferentialDrive.wrapAngle(robot.chassis.rotationQuaternion.toEulerAngles().y);
}

function forwardDirection() {
    return rotate(new BABYLON.Vector3(0, 0, -1),
        robot.chassis.rotationQuaternion).normalize();
}

function updateSensors() {
    const forward = forwardDirection();
    const origin = robot.chassis.position.add(forward.scale(0.62));
    origin.y = 0.32;
    const angles = [-25 * DEG, 0, 25 * DEG];
    sensorDistances = angles.map(function (angle, index) {
        const rotation = BABYLON.Quaternion.RotationAxis(BABYLON.Axis.Y, angle);
        const direction = rotate(forward, rotation).normalize();
        const ray = new BABYLON.Ray(origin, direction, SENSOR_LENGTH);
        const hit = scene.pickWithRay(ray, function (mesh) {
            return mesh.metadata && mesh.metadata.obstacle;
        });
        const distance = hit && hit.hit ? hit.distance : SENSOR_LENGTH;
        const end = origin.add(direction.scale(distance));
        const segment = sensorRays[index];
        segment.position.copyFrom(origin.add(end).scale(0.5));
        segment.scaling.y = distance;
        segment.rotationQuaternion.copyFrom(alignFromYAxis(direction));
        segment.material.diffuseColor = BABYLON.Color3.FromHexString(
            distance < 0.65 ? '#ef4444' : distance < 1.4 ? '#f59e0b' : '#22c55e');
        return distance;
    });
}

// Wheel encoders: the spin of each wheel relative to the chassis, about the
// axle. Positive speed drives the robot forward.
function updateOdometry(dt) {
    const axle = rotate(BABYLON.Axis.X, robot.chassis.rotationQuaternion);
    const chassisRate = robot.chassisAggregate.body.getAngularVelocity().dot(axle);
    actualWheelSpeedLeft = chassisRate -
        robot.wheels[0].aggregate.body.getAngularVelocity().dot(axle);
    actualWheelSpeedRight = chassisRate -
        robot.wheels[1].aggregate.body.getAngularVelocity().dot(axle);
    const twist = DifferentialDrive.twist(actualWheelSpeedLeft, actualWheelSpeedRight);
    // Integrate along the heading at the middle of the step.
    const heading = odometry.yaw + twist.angular * dt / 2;
    odometry.x += -Math.sin(heading) * twist.linear * dt;
    odometry.z += -Math.cos(heading) * twist.linear * dt;
    odometry.yaw = DifferentialDrive.wrapAngle(odometry.yaw + twist.angular * dt);
    odometry.distance += Math.abs(twist.linear * dt);
}

// Highest speed from which a stop within `distance` is still possible.
function brakingSpeed(distance, acceleration) {
    return Math.sqrt(2 * BRAKING_SHARE * acceleration * Math.max(0, distance));
}

// Desired forward and turning speed of the waypoint controller.
function controllerCommand() {
    if (!task || task.state !== 'DRIVE') {
        return { linear: 0, angular: 0 };
    }
    const pose = getControlPose();
    if (scenario === 'spin') {
        const error = DifferentialDrive.wrapAngle(SPIN_TARGET_YAW - pose.yaw);
        if (Math.abs(error) < 0.01 && Math.abs(commandAngular) < 0.03) {
            allGoalsReached = true;
        }
        return {
            linear: 0,
            angular: allGoalsReached ? 0 : Math.sign(error) *
                Math.min(0.55, brakingSpeed(Math.abs(error), ANGULAR_ACCELERATION))
        };
    }
    if (goalIndex >= goals.length) {
        allGoalsReached = true;
        return { linear: 0, angular: 0 };
    }
    const goal = goals[goalIndex];
    const dx = goal.x - pose.x;
    const dz = goal.z - pose.z;
    const distance = Math.hypot(dx, dz);
    const last = goalIndex === goals.length - 1;
    if (distance < (last ? FINAL_TOLERANCE : GOAL_TOLERANCE)) {
        goalIndex++;
        return controllerCommand();
    }
    // Keep the speed through the waypoints and brake only for the final goal.
    let remaining = distance;
    for (let index = goalIndex; index < goals.length - 1; index++) {
        remaining += BABYLON.Vector3.Distance(goals[index], goals[index + 1]);
    }
    const headingError = DifferentialDrive.wrapAngle(Math.atan2(-dx, -dz) - pose.yaw);
    let linear = Math.min(MAX_LINEAR_SPEED, brakingSpeed(remaining, LINEAR_ACCELERATION)) *
        Math.max(0.1, Math.cos(headingError));
    if (scenario === 'obstacle') {
        // Brake so that the robot comes to rest at the stop distance.
        const clearance = sensorDistances[1] - OBSTACLE_STOP_DISTANCE;
        linear = Math.min(linear, brakingSpeed(clearance, LINEAR_ACCELERATION));
        if (clearance < 0.03 && commandLinear < 0.03) {
            obstacleStopped = true;
        }
    }
    // Close to the goal the bearing is ill-defined, so the turn is faded out.
    const angular = BABYLON.Scalar.Clamp(
        headingError * 1.8, -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED) * Math.min(1, distance / 0.15);
    return { linear: obstacleStopped ? 0 : linear, angular: obstacleStopped ? 0 : angular };
}

function updateWheelMotors(dt) {
    const desired = autoDemo ? controllerCommand() : {
        linear: targetLinearSpeed,
        angular: targetAngularSpeed
    };
    commandLinear += BABYLON.Scalar.Clamp(desired.linear - commandLinear,
        -LINEAR_ACCELERATION * dt, LINEAR_ACCELERATION * dt);
    commandAngular += BABYLON.Scalar.Clamp(desired.angular - commandAngular,
        -ANGULAR_ACCELERATION * dt, ANGULAR_ACCELERATION * dt);
    const speeds = DifferentialDrive.wheelSpeeds(commandLinear, commandAngular);
    robot.wheels[0].targetSpeed = BABYLON.Scalar.Clamp(speeds.left, -8, 8);
    robot.wheels[1].targetSpeed = BABYLON.Scalar.Clamp(speeds.right, -8, 8);
    robot.wheels.forEach(function (wheel) {
        wheel.constraint.setAxisMotorMaxForce(wheel.motorAxis, wheel.torque);
        wheel.constraint.setAxisMotorTarget(wheel.motorAxis, -wheel.targetSpeed);
    });
}

function updatePhysics(dt) {
    physicalYaw = getPhysicalYaw();
    updateSensors();
    updateOdometry(dt);
    updateWheelMotors(dt);
    if (task && (autoDemo || !task.paused)) {
        task.update(dt, {
            speed: robot.chassisAggregate.body.getLinearVelocity().length(),
            obstacleStopped: obstacleStopped,
            allGoalsReached: allGoalsReached,
            missedGoal: missedGoal()
        });
    }
    physicsTicks++;
}

function enterTaskState(state) {
    if (state === 'HOME' || state === 'STOP') {
        // The slewed command brings the wheels to rest.
        targetLinearSpeed = 0;
        targetAngularSpeed = 0;
    }
    document.getElementById('task-state').textContent = state;
}

// Slip ratio: how much the speed of the wheel surface differs from the speed
// of the wheel centre over the ground.
function wheelSlip(wheel) {
    const speed = wheel.side < 0 ? actualWheelSpeedLeft : actualWheelSpeedRight;
    const rolling = speed * DifferentialDrive.constants.rollingRadius;
    const ground = wheel.aggregate.body.getLinearVelocity().dot(forwardDirection());
    return BABYLON.Scalar.Clamp(Math.abs(rolling - ground) /
        Math.max(0.15, Math.abs(rolling), Math.abs(ground)), 0, 1);
}

// The robot pose is the midpoint of the drive axle and the chassis heading.
function getPhysicalPose() {
    const left = robot.wheels[0].mesh.position;
    const right = robot.wheels[1].mesh.position;
    return {
        x: (left.x + right.x) / 2,
        z: (left.z + right.z) / 2,
        yaw: physicalYaw
    };
}

// The pose that the waypoint controller works with.
function getControlPose() {
    return poseSource === 'odometry' ? odometry : getPhysicalPose();
}

// How far a pose is from the end of the course: metres to the last waypoint,
// or the angle to the wanted heading of the spin.
function finalGoalError(pose) {
    if (scenario === 'spin') {
        const angle = Math.abs(DifferentialDrive.wrapAngle(SPIN_TARGET_YAW - pose.yaw));
        return { missed: angle > MISS_ANGLE, text: (angle / DEG).toFixed(1) + ' deg' };
    }
    const goal = goals[goals.length - 1];
    const distance = Math.hypot(goal.x - pose.x, goal.z - pose.z);
    return { missed: distance > MISS_DISTANCE, text: distance.toFixed(2) + ' m' };
}

// The controller cannot see that it stopped in the wrong place; the simulator
// can. A stop in front of the obstacle is meant to be short of the goal.
function missedGoal() {
    if (obstacleStopped) {
        return '';
    }
    const error = finalGoalError(getPhysicalPose());
    return error.missed ? 'Stopped ' + error.text + ' from the goal' : '';
}

function updateReadouts() {
    const physical = getPhysicalPose();
    const target = goalIndex < goals.length ? goals[goalIndex] : goals[goals.length - 1];
    goalMarker.position.x = target.x;
    goalMarker.position.z = target.z;
    odometryMarker.position.x = odometry.x;
    odometryMarker.position.z = odometry.z;
    physicalMarker.position.x = physical.x;
    physicalMarker.position.z = physical.z;
    extendTrail(odometryTrail, odometryMarker.position);
    extendTrail(chassisTrail, physicalMarker.position);
    document.getElementById('physical-pose').textContent =
        physical.x.toFixed(2) + ' / ' + physical.z.toFixed(2) + ' m, ' +
        (physical.yaw / DEG).toFixed(1) + ' deg';
    document.getElementById('odometry-pose').textContent =
        odometry.x.toFixed(2) + ' / ' + odometry.z.toFixed(2) + ' m, ' +
        (odometry.yaw / DEG).toFixed(1) + ' deg';
    document.getElementById('pose-error').textContent =
        (Math.hypot(physical.x - odometry.x, physical.z - odometry.z) * 1000).toFixed(1) +
        ' mm / ' + (DifferentialDrive.wrapAngle(physical.yaw - odometry.yaw) / DEG).toFixed(1) +
        ' deg';
    document.getElementById('goal-error').textContent =
        finalGoalError(getControlPose()).text + ' / ' + finalGoalError(physical).text;
    document.getElementById('left-wheel-speed').textContent =
        actualWheelSpeedLeft.toFixed(2) + ' / ' + robot.wheels[0].targetSpeed.toFixed(2) +
        ' rad/s';
    document.getElementById('right-wheel-speed').textContent =
        actualWheelSpeedRight.toFixed(2) + ' / ' + robot.wheels[1].targetSpeed.toFixed(2) +
        ' rad/s';
    document.getElementById('wheel-slip').textContent =
        (wheelSlip(robot.wheels[0]) * 100).toFixed(0) + ' / ' +
        (wheelSlip(robot.wheels[1]) * 100).toFixed(0) + ' %';
    document.getElementById('chassis-speed').textContent =
        (robot.chassisAggregate.body.getLinearVelocity().length()).toFixed(2) + ' m/s / ' +
        robot.chassisAggregate.body.getAngularVelocity().y.toFixed(2) + ' rad/s';
    document.getElementById('sensor-distance').textContent =
        sensorDistances.map(function (distance) { return distance.toFixed(2); }).join(' / ') + ' m';
    document.getElementById('goal-progress').textContent =
        Math.min(goalIndex, goals.length) + ' / ' + goals.length;
    document.getElementById('collision-state').textContent =
        obstacleStopped ? 'STOPPED / obstacle' : 'clear';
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
    for (const id of ['linear-speed', 'angular-speed']) {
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
    for (const aggregate of robot.aggregates.concat(robot.obstacleAggregates)) {
        if (visible) {
            physicsViewer.showBody(aggregate.body);
        } else {
            physicsViewer.hideBody(aggregate.body);
        }
    }
}

function resetSimulation() {
    chassisTrail.dispose();
    odometryTrail.dispose();
    physicsViewer.dispose();
    robot.constraints.forEach(function (constraint) { constraint.dispose(); });
    robot.aggregates.concat(robot.obstacleAggregates)
        .forEach(function (aggregate) { aggregate.dispose(); });
    scene.dispose();
    sensorRays = [];
    odometry = { x: 0, z: 0, yaw: 0, distance: 0 };
    actualWheelSpeedLeft = 0;
    actualWheelSpeedRight = 0;
    physicalYaw = 0;
    physicsTicks = 0;
    targetLinearSpeed = 0;
    targetAngularSpeed = 0;
    commandLinear = 0;
    commandAngular = 0;
    wheelFriction = scenario === 'low-friction' ? 0.12 : 0.95;
    payloadMass = scenario === 'payload' ? PAYLOAD_MASS : 0;
    scene = createScene();
    syncControls();
}

function syncControls() {
    document.getElementById('scenario').value = scenario;
    document.getElementById('pose-source').value = poseSource;
    document.getElementById('gravity').checked = true;
    document.getElementById('axes').checked = true;
    document.getElementById('shapes').checked = true;
    document.getElementById('odometry-display').checked = true;
    document.getElementById('sensor-display').checked = true;
    document.getElementById('trail').checked = true;
    document.getElementById('linear-speed').value = targetLinearSpeed;
    document.getElementById('linear-speed-value').textContent =
        targetLinearSpeed.toFixed(2) + ' m/s';
    document.getElementById('angular-speed').value = targetAngularSpeed;
    document.getElementById('angular-speed-value').textContent =
        targetAngularSpeed.toFixed(2) + ' rad/s';
    document.getElementById('friction').value = wheelFriction;
    document.getElementById('friction-value').textContent = wheelFriction.toFixed(2);
    document.getElementById('payload').value = payloadMass;
    document.getElementById('payload-value').textContent = payloadMass.toFixed(1) + ' kg';
    for (const wheel of robot.wheels) {
        document.getElementById(wheel.name + '-torque').value = wheel.torque;
        document.getElementById(wheel.name + '-torque-value').textContent =
            wheel.torque.toFixed(0) + ' N m';
    }
    setDemo(true);
    setPhysicsShapes(true);
    updateReadouts();
}

function setupControls() {
    document.getElementById('demo').addEventListener('change', function (event) {
        setDemo(event.target.checked);
    });
    document.getElementById('gravity').addEventListener('change', function (event) {
        scene.getPhysicsEngine().setGravity(
            new BABYLON.Vector3(0, event.target.checked ? -9.81 : 0, 0));
    });
    document.getElementById('axes').addEventListener('change', function (event) {
        robot.wheels.forEach(function (wheel) { wheel.axis.setEnabled(event.target.checked); });
    });
    document.getElementById('shapes').addEventListener('change', function (event) {
        setPhysicsShapes(event.target.checked);
    });
    document.getElementById('odometry-display').addEventListener('change', function (event) {
        odometryMarker.setEnabled(event.target.checked);
        physicalMarker.setEnabled(event.target.checked);
        odometryTrail.setEnabled(event.target.checked);
    });
    document.getElementById('sensor-display').addEventListener('change', function (event) {
        sensorRays.forEach(function (ray) { ray.setEnabled(event.target.checked); });
    });
    document.getElementById('trail').addEventListener('change', function (event) {
        chassisTrail.setEnabled(event.target.checked);
    });
    document.getElementById('reset').addEventListener('click', resetSimulation);
    document.getElementById('linear-speed').addEventListener('input', function (event) {
        targetLinearSpeed = Number(event.target.value);
        document.getElementById('linear-speed-value').textContent =
            targetLinearSpeed.toFixed(2) + ' m/s';
    });
    document.getElementById('angular-speed').addEventListener('input', function (event) {
        targetAngularSpeed = Number(event.target.value);
        document.getElementById('angular-speed-value').textContent =
            targetAngularSpeed.toFixed(2) + ' rad/s';
    });
    document.getElementById('friction').addEventListener('input', function (event) {
        wheelFriction = Number(event.target.value);
        document.getElementById('friction-value').textContent = wheelFriction.toFixed(2);
        robot.wheels.forEach(function (wheel) {
            wheel.aggregate.shape.material = {
                friction: wheelFriction,
                staticFriction: wheelFriction,
                restitution: 0
            };
        });
    });
    document.getElementById('payload').addEventListener('input', function (event) {
        payloadMass = Number(event.target.value);
        setBodyMass(robot.chassisAggregate.body, CHASSIS_MASS + payloadMass);
        document.getElementById('payload-value').textContent = payloadMass.toFixed(1) + ' kg';
    });
    for (const wheel of robot.wheels) {
        document.getElementById(wheel.name + '-torque').addEventListener('input', function (event) {
            wheel.torque = Number(event.target.value);
            wheel.constraint.setAxisMotorMaxForce(wheel.motorAxis, wheel.torque);
            document.getElementById(wheel.name + '-torque-value').textContent =
                wheel.torque.toFixed(0) + ' N m';
        });
    }
    document.getElementById('scenario').addEventListener('change', function (event) {
        scenario = event.target.value;
        resetSimulation();
    });
    document.getElementById('pose-source').addEventListener('change', function (event) {
        poseSource = event.target.value;
        resetSimulation();
    });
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
