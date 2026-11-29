// Shared parts of the three.js + PhysX samples: loading PhysX, a physics world
// with a fixed 240 Hz step, the three.js stage, physics-shape wireframes and
// the robot articulation. Babylon.js samples are left-handed; these scenes are
// right-handed, and they mirror Z so that a robot looks the same as in the
// Babylon.js sample at the same joint angles.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import PhysXModule from 'physx';

export { THREE };
export const TIME_STEP = 1 / 240;
export const DEG = Math.PI / 180;
// At most this much simulated time is caught up in one rendered frame, so a
// slow frame does not start a spiral of ever longer frames.
const MAX_FRAME_SECONDS = 0.1;
// PhysX takes the force limit of a joint drive as an impulse per step unless
// this constraint flag (PxConstraintFlag::eDRIVE_LIMITS_ARE_FORCES) is set.
const DRIVE_LIMITS_ARE_FORCES = 1 << 5;
// An articulation drive with this damping and no stiffness is a velocity
// motor: it reaches the target speed within its effort limit.
const VELOCITY_DRIVE_DAMPING = 1e7;

let PhysX = null;
let physics = null;
let tolerances = null;
let cookingParams = null;
// One CPU dispatcher serves every scene of the page; the bindings cannot
// release it.
let dispatcher = null;

// Loads the PhysX WASM module and creates the SDK once per page.
export async function loadPhysX() {
    if (!PhysX) {
        PhysX = await PhysXModule();
        const top = PhysX.PxTopLevelFunctions.prototype;
        const foundation = top.CreateFoundation(top.PHYSICS_VERSION,
            new PhysX.PxDefaultAllocator(), new PhysX.PxDefaultErrorCallback());
        tolerances = new PhysX.PxTolerancesScale();
        physics = top.CreatePhysics(top.PHYSICS_VERSION, foundation, tolerances);
        top.InitExtensions(physics);
        cookingParams = new PhysX.PxCookingParams(tolerances);
        dispatcher = top.DefaultCpuDispatcherCreate(0);
    }
    return { PhysX: PhysX, physics: physics };
}

// Version of the loaded PhysX SDK, such as "5.12.0".
export function physxVersion() {
    const version = PhysX.PxTopLevelFunctions.prototype.PHYSICS_VERSION;
    return [version >>> 24, (version >>> 16) & 255, (version >>> 8) & 255].join('.');
}

// Number of shapes that exist in the SDK, to find objects that a reset left.
export function shapeCount() {
    return physics.getNbShapes();
}

function quaternion(q) {
    return new PhysX.PxQuat(q.x, q.y, q.z, q.w);
}

// A PxTransform from a THREE.Vector3 and a THREE.Quaternion. The caller
// destroys it with PhysX.destroy() once PhysX has copied it.
function transform(position, rotation) {
    const p = new PhysX.PxVec3(position.x, position.y, position.z);
    const q = quaternion(rotation || new THREE.Quaternion());
    const result = new PhysX.PxTransform(p, q);
    PhysX.destroy(p);
    PhysX.destroy(q);
    return result;
}

function withTransform(position, rotation, use) {
    const pose = transform(position, rotation);
    try {
        return use(pose);
    } finally {
        PhysX.destroy(pose);
    }
}

// PhysX has no cylinder primitive. A convex hull of two rings of points
// stands in for it; its axis is Y, like a three.js cylinder.
function cylinderGeometry(radius, height, segments) {
    const points = new PhysX.PxArray_PxVec3();
    const point = new PhysX.PxVec3(0, 0, 0);
    for (let i = 0; i < segments; i++) {
        const angle = 2 * Math.PI * i / segments;
        for (const y of [-height / 2, height / 2]) {
            point.x = radius * Math.cos(angle);
            point.y = y;
            point.z = radius * Math.sin(angle);
            points.pushBack(point);
        }
    }
    const description = new PhysX.PxConvexMeshDesc();
    description.points.count = points.size();
    description.points.stride = 12;
    description.points.data = points.begin();
    // PxConvexFlag::eCOMPUTE_CONVEX
    description.flags = new PhysX.PxConvexFlags(1 << 1);
    const mesh = PhysX.PxTopLevelFunctions.prototype.CreateConvexMesh(cookingParams, description);
    PhysX.destroy(description);
    PhysX.destroy(points);
    PhysX.destroy(point);
    if (!mesh) {
        throw new Error('PhysX could not cook a cylinder of radius ' + radius + ' m.');
    }
    return { geometry: new PhysX.PxConvexMeshGeometry(mesh), mesh: mesh };
}

// One PhysX scene, stepped at 240 Hz. Everything it creates is released with
// it.
export class PhysicsWorld {
    constructor(gravity) {
        const description = new PhysX.PxSceneDesc(tolerances);
        const g = new PhysX.PxVec3(0, gravity, 0);
        description.gravity = g;
        description.cpuDispatcher = dispatcher;
        description.filterShader = PhysX.PxTopLevelFunctions.prototype.DefaultFilterShader();
        this.scene = physics.createScene(description);
        PhysX.destroy(g);
        PhysX.destroy(description);
        this.PhysX = PhysX;
        this.physics = physics;
        // Released in reverse order: articulations, joints and actors.
        this.owned = [];
        this.materials = {};
        this.bodies = [];
        this.before = [];
        this.after = [];
        this.ticks = 0;
        this.accumulator = 0;
        this.enabled = true;
    }

    // A material for a friction value; PhysX combines the friction of two
    // shapes by their average.
    material(friction, restitution) {
        const key = friction + ' ' + (restitution || 0);
        if (!this.materials[key]) {
            this.materials[key] = physics.createMaterial(friction, friction, restitution || 0);
        }
        return this.materials[key];
    }

    // Adds a shape to an actor. spec: { type: 'box', size: [x, y, z] } or
    // { type: 'cylinder', radius, height, segments }, with an optional
    // offset (THREE.Vector3) and rotation (THREE.Quaternion), and friction.
    // Returns a record that the wireframes use.
    addShape(actor, spec) {
        let geometry;
        let mesh = null;
        if (spec.type === 'box') {
            geometry = new PhysX.PxBoxGeometry(spec.size[0] / 2, spec.size[1] / 2, spec.size[2] / 2);
        } else if (spec.type === 'cylinder') {
            const cylinder = cylinderGeometry(spec.radius, spec.height, spec.segments || 32);
            geometry = cylinder.geometry;
            mesh = cylinder.mesh;
        } else {
            throw new Error('Unknown shape type ' + spec.type + '.');
        }
        const shape = physics.createShape(geometry, this.material(spec.friction === undefined ? 0.6 : spec.friction), true);
        if (spec.offset || spec.rotation) {
            withTransform(spec.offset || new THREE.Vector3(), spec.rotation, function (pose) { shape.setLocalPose(pose); });
        }
        actor.attachShape(shape);
        // The actor holds the shape now, and the shape holds the mesh.
        shape.release();
        if (mesh) {
            mesh.release();
        }
        PhysX.destroy(geometry);
        return { shape: shape, spec: spec };
    }

    // A static actor with one or more shapes.
    addStatic(name, position, rotation, shapes) {
        const actor = withTransform(position, rotation, function (pose) { return physics.createRigidStatic(pose); });
        const body = { name: name, actor: actor, shapes: [], dynamic: false };
        for (const spec of shapes) {
            body.shapes.push(this.addShape(actor, spec));
        }
        this.scene.addActor(actor);
        this.owned.push(actor);
        this.bodies.push(body);
        return body;
    }

    setGravity(value) {
        const g = new PhysX.PxVec3(0, value, 0);
        this.scene.setGravity(g);
        PhysX.destroy(g);
    }

    gravity() {
        return this.scene.getGravity().y;
    }

    // One 1/240 s step, with the callbacks before and after it.
    step() {
        for (const callback of this.before) {
            callback(TIME_STEP);
        }
        this.scene.simulate(TIME_STEP);
        this.scene.fetchResults(true);
        this.ticks++;
        for (const callback of this.after) {
            callback(TIME_STEP);
        }
    }

    // Advances by the time of one rendered frame (ms) in whole steps. The
    // rest is carried to the next frame, so the result does not depend on
    // the frame rate.
    advance(milliseconds) {
        this.accumulator = Math.min(this.accumulator + milliseconds / 1000, MAX_FRAME_SECONDS);
        while (this.accumulator >= TIME_STEP - 1e-9) {
            this.accumulator -= TIME_STEP;
            if (this.enabled) {
                this.step();
            }
        }
    }

    release() {
        for (const record of this.articulations || []) {
            record.release();
        }
        this.articulations = [];
        for (let i = this.owned.length - 1; i >= 0; i--) {
            this.owned[i].release();
        }
        this.owned = [];
        for (const key of Object.keys(this.materials)) {
            this.materials[key].release();
        }
        this.materials = {};
        this.scene.release();
        this.bodies = [];
        this.before = [];
        this.after = [];
    }
}

// A robot arm as a PhysX articulation: a fixed base and a chain of links.
// Every joint is revolute and driven by a velocity motor with a torque limit.
// Joint positions are exact in an articulation, so the links never drift
// apart and the joint angle is read without a measurement error.
export class Articulation {
    constructor(world, iterations) {
        this.world = world;
        this.articulation = physics.createArticulationReducedCoordinate();
        this.articulation.setArticulationFlag(PhysX.PxArticulationFlagEnum.eFIX_BASE, true);
        this.articulation.setSolverIterationCounts(iterations ? iterations[0] : 4, iterations ? iterations[1] : 1);
        this.articulation.setSleepThreshold(0);
        this.links = [];
        this.joints = [];
    }

    // Adds a link at a world pose. parent: a link record or null for the root.
    // shapes: shape specs (see PhysicsWorld.addShape). mass in kg; the
    // inertia follows from the shapes.
    addLink(name, parent, position, rotation, mass, shapes, damping) {
        const link = withTransform(position, rotation, (pose) =>
            this.articulation.createLink(parent ? parent.actor : null, pose));
        const record = { name: name, actor: link, shapes: [], dynamic: true, parent: parent,
            position: position.clone(), rotation: rotation.clone() };
        for (const spec of shapes) {
            record.shapes.push(this.world.addShape(link, spec));
        }
        PhysX.PxRigidBodyExt.prototype.setMassAndUpdateInertia(link, mass);
        link.setLinearDamping(damping ? damping[0] : 0.05);
        link.setAngularDamping(damping ? damping[1] : 0.15);
        this.links.push(record);
        this.world.bodies.push(record);
        return record;
    }

    // Local frame of a joint in a link: the pivot, and a rotation that turns
    // the X axis of PhysX joints onto the joint axis (both in the frame of the
    // link at its build pose).
    static frame(link, pivot, axis) {
        const inverse = link.rotation.clone().invert();
        const local = pivot.clone().sub(link.position).applyQuaternion(inverse);
        const localAxis = axis.clone().applyQuaternion(inverse).normalize();
        return { position: local, axis: localAxis,
            rotation: new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(1, 0, 0), localAxis) };
    }

    // Makes the inbound joint of `child` revolute about `axis` (world, at the
    // build pose) through `pivot`. The child was built turned by `buildAngle`
    // (deg) about the axis from where the joint angle is 0. Both frames turn
    // the X axis onto the joint axis in the same way, so the joint position
    // of PhysX is the joint angle. spec: { min, max, torque } in deg and N m.
    revolute(child, pivot, axis, spec, buildAngle) {
        const joint = child.actor.getInboundJoint();
        joint.setJointType(PhysX.PxArticulationJointTypeEnum.eREVOLUTE);
        const parentFrame = Articulation.frame(child.parent, pivot, axis);
        const childFrame = Articulation.frame(child, pivot, axis);
        withTransform(parentFrame.position, parentFrame.rotation, function (pose) { joint.setParentPose(pose); });
        withTransform(childFrame.position, childFrame.rotation, function (pose) { joint.setChildPose(pose); });
        const twist = PhysX.PxArticulationAxisEnum.eTWIST;
        joint.setMotion(twist, PhysX.PxArticulationMotionEnum.eLIMITED);
        const limit = new PhysX.PxArticulationLimit(spec.min * DEG, spec.max * DEG);
        joint.setLimitParams(twist, limit);
        PhysX.destroy(limit);
        const drive = new PhysX.PxArticulationDrive();
        drive.stiffness = 0;
        drive.damping = VELOCITY_DRIVE_DAMPING;
        drive.driveType = PhysX.PxArticulationDriveTypeEnum.eFORCE;
        const envelope = new PhysX.PxPerformanceEnvelope();
        envelope.maxEffort = spec.torque;
        envelope.maxActuatorVelocity = 1e6;
        envelope.velocityDependentResistance = 0;
        envelope.speedEffortGradient = 0;
        drive.envelope = envelope;
        joint.setDriveParams(twist, drive);
        const record = { joint: joint, child: child, drive: drive, envelope: envelope, buildAngle: buildAngle || 0,
            parentPivot: parentFrame.position, parentAxis: parentFrame.axis, childPivot: childFrame.position };
        this.joints.push(record);
        return record;
    }

    // Fixes `child` to its parent where it is: both joint frames are the
    // world frame at the centre of the child.
    fixed(child) {
        const joint = child.actor.getInboundJoint();
        joint.setJointType(PhysX.PxArticulationJointTypeEnum.eFIX);
        const parent = child.parent;
        const parentInverse = parent.rotation.clone().invert();
        const parentLocal = child.position.clone().sub(parent.position).applyQuaternion(parentInverse);
        withTransform(parentLocal, parentInverse, function (pose) { joint.setParentPose(pose); });
        withTransform(new THREE.Vector3(), child.rotation.clone().invert(), function (pose) { joint.setChildPose(pose); });
    }

    // Adds the articulation to the scene and puts every joint at its build
    // angle.
    finish() {
        this.world.scene.addArticulation(this.articulation);
        this.world.owned.push(this.articulation);
        this.world.articulations = (this.world.articulations || []).concat([this]);
        for (const record of this.joints) {
            record.joint.setJointPosition(PhysX.PxArticulationAxisEnum.eTWIST, record.buildAngle * DEG);
        }
        const flags = new PhysX.PxArticulationKinematicFlags(1);
        this.articulation.updateKinematic(flags);
        PhysX.destroy(flags);
    }

    static angle(record) {
        return record.joint.getJointPosition(PhysX.PxArticulationAxisEnum.eTWIST) / DEG;
    }

    static setVelocity(record, radiansPerSecond) {
        record.joint.setDriveVelocity(PhysX.PxArticulationAxisEnum.eTWIST, radiansPerSecond, true);
    }

    // Turns the velocity motor of a joint into a position servo of PhysX: a
    // spring of `stiffness` (N m/rad) and `damping` (N m s/rad) towards the
    // drive target, within the torque limit.
    static setPositionDrive(record, stiffness, damping) {
        record.drive.stiffness = stiffness;
        record.drive.damping = damping;
        record.joint.setDriveParams(PhysX.PxArticulationAxisEnum.eTWIST, record.drive);
    }

    static setTarget(record, radians) {
        record.joint.setDriveTarget(PhysX.PxArticulationAxisEnum.eTWIST, radians, true);
    }

    static setTorque(record, torque) {
        record.envelope.maxEffort = torque;
        record.drive.envelope = record.envelope;
        record.joint.setDriveParams(PhysX.PxArticulationAxisEnum.eTWIST, record.drive);
    }

    // Torque (N m) that each revolute joint applied to its child link about
    // the joint axis in the last step: the drive and the limit together. PhysX
    // reports the spatial force of every inbound joint in the frame of the
    // joint, whose X axis is the joint axis.
    jointTorques() {
        if (!this.cache) {
            this.cache = this.articulation.createCache();
            this.cacheFlags = new PhysX.PxArticulationCacheFlags(PhysX.PxArticulationCacheFlagEnum.eLINK_INCOMING_JOINT_FORCE);
        }
        this.articulation.copyInternalStateToCache(this.cache, this.cacheFlags);
        // PxSpatialForce: force, padding, torque, padding (8 floats).
        const helpers = PhysX.NativeArrayHelpers.prototype;
        const forces = helpers.voidToRealPtr(this.cache.linkIncomingJointForce);
        return this.joints.map(function (record) {
            const index = record.child.actor.getLinkIndex();
            return helpers.getRealAt(forces, index * 8 + 4);
        });
    }

    release() {
        if (this.cache) {
            this.cache.release();
            PhysX.destroy(this.cacheFlags);
            this.cache = null;
        }
    }

    // Pivot and axis of a joint in world space, from the pose of its parent.
    static pivotAndAxis(record) {
        const pose = bodyPose(record.child.parent);
        return { pivot: record.parentPivot.clone().applyQuaternion(pose.rotation).add(pose.position),
            axis: record.parentAxis.clone().applyQuaternion(pose.rotation) };
    }

    // Distance between the pivot as the parent and as the child see it.
    static gap(record) {
        const parent = record.child.parent.actor.getGlobalPose();
        const a = new THREE.Vector3(parent.p.x, parent.p.y, parent.p.z).add(record.parentPivot.clone()
            .applyQuaternion(new THREE.Quaternion(parent.q.x, parent.q.y, parent.q.z, parent.q.w)));
        const child = record.child.actor.getGlobalPose();
        const b = new THREE.Vector3(child.p.x, child.p.y, child.p.z).add(record.childPivot.clone()
            .applyQuaternion(new THREE.Quaternion(child.q.x, child.q.y, child.q.z, child.q.w)));
        return a.distanceTo(b);
    }
}

// Copies the pose of a PhysX actor onto a three.js object. getGlobalPose()
// returns a temporary that the next call of it overwrites, so poses are
// always copied at once.
export function syncObject(actor, object) {
    const pose = actor.getGlobalPose();
    object.position.set(pose.p.x, pose.p.y, pose.p.z);
    object.quaternion.set(pose.q.x, pose.q.y, pose.q.z, pose.q.w);
}

export function bodyPose(body) {
    const pose = body.actor.getGlobalPose();
    return { position: new THREE.Vector3(pose.p.x, pose.p.y, pose.p.z),
        rotation: new THREE.Quaternion(pose.q.x, pose.q.y, pose.q.z, pose.q.w) };
}

// Material with the look of the Babylon.js samples' standard material. The
// surfaces are pushed back a little in depth, so the wireframes of the
// physics shapes on them stay visible.
export function material(hex) {
    return new THREE.MeshPhongMaterial({ color: new THREE.Color(hex), specular: new THREE.Color(0.2, 0.2, 0.2), shininess: 64,
        polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 });
}

// The stage of every sample: renderer, camera with orbit controls, lights
// with shadows, the floor and its 1 m grid.
// view: { alpha, beta, radius, target } as the ArcRotateCamera of the
// Babylon.js sample; minDistance, maxDistance; horizontalFov (rad) keeps the
// width of the view on any canvas shape, like FOVMODE_HORIZONTAL_FIXED.
export function createStage(canvas, view) {
    const renderer = new THREE.WebGLRenderer({ canvas: canvas, antialias: true });
    renderer.setPixelRatio(window.devicePixelRatio);
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0.97, 0.98, 0.99);
    const camera = new THREE.PerspectiveCamera(0.8 / DEG, 1, 0.05, 100);
    const target = view.target.clone();
    // ArcRotateCamera angles, with Z mirrored.
    camera.position.set(
        target.x + view.radius * Math.cos(view.alpha) * Math.sin(view.beta),
        target.y + view.radius * Math.cos(view.beta),
        target.z - view.radius * Math.sin(view.alpha) * Math.sin(view.beta));
    const controls = new OrbitControls(camera, canvas);
    controls.target.copy(target);
    controls.minDistance = view.minDistance || 2.5;
    controls.maxDistance = view.maxDistance || 12;
    controls.maxPolarAngle = Math.PI / 2.02;
    controls.enableDamping = false;
    controls.update();
    const hemi = new THREE.HemisphereLight(0xffffff, 0x000000, 1.7);
    scene.add(hemi);
    const sun = new THREE.DirectionalLight(0xffffff, 2.1);
    sun.position.set(3.6, 6, 2.4);
    sun.castShadow = true;
    sun.shadow.mapSize.set(1024, 1024);
    sun.shadow.camera.left = -6;
    sun.shadow.camera.right = 6;
    sun.shadow.camera.top = 6;
    sun.shadow.camera.bottom = -6;
    sun.shadow.camera.far = 20;
    sun.shadow.radius = 4;
    sun.shadow.bias = -0.0005;
    scene.add(sun);
    const floor = new THREE.Mesh(new THREE.BoxGeometry(12, 0.10, 12), material('#e2e8f0'));
    floor.position.y = -0.05;
    floor.receiveShadow = true;
    scene.add(floor);
    const points = [];
    for (let i = -6; i <= 6; i++) {
        points.push(i, 0.002, -6, i, 0.002, 6, -6, 0.002, i, 6, 0.002, i);
    }
    const gridGeometry = new THREE.BufferGeometry();
    gridGeometry.setAttribute('position', new THREE.Float32BufferAttribute(points, 3));
    const grid = new THREE.LineSegments(gridGeometry, new THREE.LineBasicMaterial({ color: 0xbac7d8 }));
    scene.add(grid);
    function resize() {
        const width = canvas.clientWidth;
        const height = canvas.clientHeight;
        if (width > 0 && height > 0 && (canvas.width !== Math.floor(width * renderer.getPixelRatio()) ||
            canvas.height !== Math.floor(height * renderer.getPixelRatio()))) {
            renderer.setSize(width, height, false);
            camera.aspect = width / height;
            if (view.horizontalFov) {
                camera.fov = 2 * Math.atan(Math.tan(view.horizontalFov / 2) / camera.aspect) / DEG;
            }
            camera.updateProjectionMatrix();
        }
    }
    new ResizeObserver(resize).observe(canvas);
    resize();
    // A JPEG of the view at another size, for thumbnails.
    function snapshot(width, height) {
        const size = renderer.getSize(new THREE.Vector2());
        const ratio = renderer.getPixelRatio();
        renderer.setPixelRatio(1);
        renderer.setSize(width, height, false);
        camera.aspect = width / height;
        const fov = camera.fov;
        if (view.horizontalFov) {
            camera.fov = 2 * Math.atan(Math.tan(view.horizontalFov / 2) / camera.aspect) / DEG;
        }
        camera.updateProjectionMatrix();
        renderer.render(scene, camera);
        camera.fov = fov;
        const data = canvas.toDataURL('image/jpeg', 0.9);
        renderer.setPixelRatio(ratio);
        renderer.setSize(size.x, size.y, false);
        camera.aspect = size.x / size.y;
        camera.updateProjectionMatrix();
        return data;
    }
    return { renderer: renderer, scene: scene, camera: camera, controls: controls, sun: sun, resize: resize,
        snapshot: snapshot, render: function () { renderer.render(scene, camera); } };
}

// Wireframes of the collision shapes of bodies, drawn in white over the
// meshes like the PhysicsViewer of Babylon.js.
export class ShapeViewer {
    constructor(scene) {
        this.scene = scene;
        this.material = new THREE.MeshBasicMaterial({ color: 0xffffff, wireframe: true });
        this.entries = new Map();
    }

    show(body) {
        if (this.entries.has(body)) {
            return;
        }
        const group = new THREE.Group();
        for (const record of body.shapes) {
            const spec = record.spec;
            const geometry = spec.type === 'box'
                ? new THREE.BoxGeometry(spec.size[0], spec.size[1], spec.size[2])
                : new THREE.CylinderGeometry(spec.radius, spec.radius, spec.height, spec.segments || 32);
            const mesh = new THREE.Mesh(geometry, this.material);
            if (spec.offset) {
                mesh.position.copy(spec.offset);
            }
            if (spec.rotation) {
                mesh.quaternion.copy(spec.rotation);
            }
            group.add(mesh);
        }
        this.scene.add(group);
        this.entries.set(body, group);
        syncObject(body.actor, group);
    }

    hide(body) {
        const group = this.entries.get(body);
        if (group) {
            this.scene.remove(group);
            group.traverse(function (child) {
                if (child.geometry) {
                    child.geometry.dispose();
                }
            });
            this.entries.delete(body);
        }
    }

    update() {
        for (const [body, group] of this.entries) {
            syncObject(body.actor, group);
        }
    }

    dispose() {
        for (const body of Array.from(this.entries.keys())) {
            this.hide(body);
        }
        this.material.dispose();
    }
}

// Frees the GPU resources of everything under a three.js object.
export function disposeObject(root) {
    root.traverse(function (child) {
        if (child.geometry) {
            child.geometry.dispose();
        }
        if (child.material) {
            for (const entry of Array.isArray(child.material) ? child.material : [child.material]) {
                entry.dispose();
            }
        }
    });
}

// Counts the meshes and lines of a three.js scene.
export function objectCount(scene) {
    let count = 0;
    scene.traverse(function (child) {
        if (child.isMesh || child.isLine) {
            count++;
        }
    });
    return count;
}

// Conversions from the left-handed frame of the Babylon.js samples (see
// left-handed-math.js) to the mirrored three.js frame, and back. Z is
// mirrored; a turn about a left-handed axis is the same turn about the
// negated, mirrored axis.
export function pointFromLeftHanded(v) {
    return new THREE.Vector3(v.x, v.y, -v.z);
}

export function rotationFromLeftHanded(q) {
    return new THREE.Quaternion(-q.x, -q.y, q.z, q.w);
}

export function axisFromLeftHanded(a) {
    return new THREE.Vector3(-a.x, -a.y, a.z);
}

export function pointToLeftHanded(v) {
    return new LeftHanded.Vector3(v.x, v.y, -v.z);
}

export function rotationToLeftHanded(q) {
    return new LeftHanded.Quaternion(-q.x, -q.y, q.z, q.w);
}

// The six-axis arm of the arm samples, built at the joint angles `angles`
// (deg) from the forward kinematics in kinematics.js (global
// RobotKinematics). specs: the JOINT_SPECS of the sample (axis 'y' or 'z',
// min, max, torque, color). Returns the articulation, the joint records, the
// links, the meshes to keep in step with the bodies, and the joint axis
// markers. options.extraLinks(parts) may add links fixed to the tool flange
// before the articulation is finished.
export function buildSixAxisArm(world, group, specs, angles, options) {
    const settings = options || {};
    const fk = RobotKinematics.forward(angles);
    const rotations = fk.frames.map(function (frame) { return rotationFromLeftHanded(frame.rotation); });
    const pivots = fk.frames.map(function (frame) { return pointFromLeftHanded(frame.position); });
    const along = function (rotation, length) { return new THREE.Vector3(0, length, 0).applyQuaternion(rotation); };
    const toolEnd = pivots[5].clone().add(along(rotations[5], 0.22));
    const articulation = new Articulation(world, settings.iterations);
    const meshes = [];
    const axes = [];

    function link(name, parent, shape, position, rotation, mass, color) {
        const record = articulation.addLink(name, parent, position, rotation, mass, [shape], [0.06, 0.18]);
        const geometry = shape.type === 'box'
            ? new THREE.BoxGeometry(shape.size[0], shape.size[1], shape.size[2])
            : new THREE.CylinderGeometry(shape.radius, shape.radius, shape.height, shape.segments);
        const mesh = new THREE.Mesh(geometry, material(color));
        mesh.castShadow = true;
        mesh.receiveShadow = true;
        group.add(mesh);
        meshes.push({ body: record, mesh: mesh });
        return record;
    }

    function centered(name, parent, shape, start, length, rotation, mass, color) {
        return link(name, parent, shape, start.clone().add(along(rotation, length / 2)), rotation, mass, color);
    }

    const links = {};
    links.base = link('base', null, { type: 'box', size: [0.85, 0.30, 0.85] },
        new THREE.Vector3(0, 0.15, 0), new THREE.Quaternion(), 20, '#48576b');
    links.turntable = link('rotating-base', links.base, { type: 'cylinder', radius: 0.28, height: 0.24, segments: 48 },
        new THREE.Vector3(0, 0.42, 0), rotations[0], 3, specs[0].color);
    links.upper = centered('upper-arm', links.turntable, { type: 'box', size: [0.20, 1.20, 0.24] },
        pivots[1], 1.20, rotations[1], 2.2, specs[1].color);
    links.fore = centered('forearm', links.upper, { type: 'box', size: [0.16, 1.00, 0.20] },
        pivots[2], 1.00, rotations[2], 1.6, specs[2].color);
    links.wristYaw = centered('wrist-yaw-link', links.fore, { type: 'cylinder', radius: 0.12, height: 0.28, segments: 32 },
        pivots[3], 0.28, rotations[3], 0.9, specs[3].color);
    links.wristPitch = centered('wrist-pitch-link', links.wristYaw, { type: 'box', size: [0.22, 0.24, 0.22] },
        pivots[4], 0.24, rotations[4], 0.7, specs[4].color);
    links.wristRoll = centered('wrist-roll-link', links.wristPitch, { type: 'cylinder', radius: 0.11, height: 0.22, segments: 32 },
        pivots[5], 0.22, rotations[5], 0.5, specs[5].color);
    links.tool = link('tool-flange', links.wristRoll, { type: 'box', size: [0.30, 0.16, 0.25] },
        toolEnd.clone().add(along(rotations[5], 0.08)), rotations[5], settings.toolMass || 0.3, '#65758c');

    const order = ['turntable', 'upper', 'fore', 'wristYaw', 'wristPitch', 'wristRoll'];
    const joints = specs.map(function (spec, index) {
        const child = links[order[index]];
        const parentRotation = index === 0 ? new THREE.Quaternion() : rotations[index - 1];
        const axis = axisFromLeftHanded(spec.axis === 'y' ? LeftHanded.Axis.Y : LeftHanded.Axis.Z).applyQuaternion(parentRotation);
        const record = articulation.revolute(child, pivots[index], axis, spec, angles[index]);
        const parentMesh = meshes.find(function (entry) { return entry.body === child.parent; }).mesh;
        const inverse = child.parent.rotation.clone().invert();
        const localPivot = pivots[index].clone().sub(child.parent.position).applyQuaternion(inverse);
        const localAxis = axis.clone().applyQuaternion(inverse);
        const marker = new THREE.Line(new THREE.BufferGeometry().setFromPoints([
            localPivot.clone().addScaledVector(localAxis, -0.38), localPivot.clone().addScaledVector(localAxis, 0.38)]),
        new THREE.LineBasicMaterial({ color: new THREE.Color(spec.color) }));
        parentMesh.add(marker);
        axes.push(marker);
        return { spec: spec, record: record, target: angles[index], targetRate: 0, command: angles[index],
            commandRate: 0, torque: spec.torque };
    });
    articulation.fixed(links.tool);
    if (settings.extraLinks) {
        settings.extraLinks({ link: link, articulation: articulation, links: links, toolEnd: toolEnd, rotation: rotations[5] });
    }
    articulation.finish();
    return { articulation: articulation, joints: joints, links: links, meshes: meshes, axes: axes,
        bodies: articulation.links.slice() };
}

// Pose of the tool point (the end of the flange) in the left-handed frame.
export function toolPointLeftHanded(tool) {
    const pose = bodyPose(tool);
    const position = pose.position.add(new THREE.Vector3(0, 0.08, 0).applyQuaternion(pose.rotation));
    return { position: pointToLeftHanded(position), rotation: rotationToLeftHanded(pose.rotation) };
}

// A line that follows a point and keeps its last `count` positions.
export class Trail {
    constructor(scene, color, count) {
        this.count = count;
        this.positions = new Float32Array(count * 3);
        this.size = 0;
        this.geometry = new THREE.BufferGeometry();
        this.geometry.setAttribute('position', new THREE.BufferAttribute(this.positions, 3));
        this.geometry.setDrawRange(0, 0);
        this.line = new THREE.Line(this.geometry, new THREE.LineBasicMaterial({ color: new THREE.Color(color) }));
        this.line.frustumCulled = false;
        scene.add(this.line);
    }

    add(point) {
        if (this.size === this.count) {
            this.positions.copyWithin(0, 3);
            this.size--;
        }
        this.positions.set([point.x, point.y, point.z], this.size * 3);
        this.size++;
        this.geometry.setDrawRange(0, this.size);
        this.geometry.attributes.position.needsUpdate = true;
    }

    dispose() {
        this.line.parent.remove(this.line);
        this.geometry.dispose();
        this.line.material.dispose();
    }
}

// Red, green and blue lines along the X, Y and Z axes of a frame. In the
// mirrored scene the Z line points to -Z, so it shows the left-handed Z axis
// of the Babylon.js samples.
export function createFrameAxes(size) {
    const group = new THREE.Group();
    for (const [axis, color] of [[[size, 0, 0], '#e23b3b'], [[0, size, 0], '#29a65b'], [[0, 0, -size], '#3276d2']]) {
        const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(...axis)]),
            new THREE.LineBasicMaterial({ color: new THREE.Color(color) }));
        group.add(line);
    }
    return group;
}
