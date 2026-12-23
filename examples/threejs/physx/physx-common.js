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
// The filter shader of physx-js-webidl lets two shapes collide when the group
// (word0) of either is in the mask (word1) of the other: one side accepting
// the other is enough. It reports the contact events in word2 of either
// shape. A shape without filter data collides with nothing, so every shape
// gets a group and a mask.
export const ALL_GROUPS = 0xffffffff;
// PxPairFlag eNOTIFY_TOUCH_FOUND | eNOTIFY_TOUCH_PERSISTS | eNOTIFY_TOUCH_LOST.
const CONTACT_EVENTS = 4 | 8 | 16;

let PhysX = null;
let physics = null;
let tolerances = null;
let cookingParams = null;
// Cooking without the plane tolerance keeps every side of a cylinder hull.
let exactCookingParams = null;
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
        exactCookingParams = new PhysX.PxCookingParams(tolerances);
        exactCookingParams.planeTolerance = 0;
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

// Havok, and so the Babylon.js samples, take the smaller friction of two
// shapes in contact and the larger restitution; PhysX does the same with
// these combine modes.
function createMaterial(friction, restitution) {
    const result = physics.createMaterial(friction, friction, restitution || 0);
    result.setFrictionCombineMode(PhysX.PxCombineModeEnum.eMIN);
    result.setRestitutionCombineMode(PhysX.PxCombineModeEnum.eMAX);
    return result;
}

export function setFriction(materialObject, friction) {
    materialObject.setStaticFriction(friction);
    materialObject.setDynamicFriction(friction);
}

// PhysX has no cylinder primitive. A convex hull of two rings of points
// stands in for it; its axis is Y, like a three.js cylinder. By default the
// cooking merges sides that lie within 0.7 mm of one plane, so a small hull
// of many sides keeps fewer of them; `exact` keeps every side.
function cylinderGeometry(radius, height, segments, exact) {
    const corners = [];
    for (let i = 0; i < segments; i++) {
        const angle = 2 * Math.PI * i / segments;
        for (const y of [-height / 2, height / 2]) {
            corners.push([radius * Math.cos(angle), y, radius * Math.sin(angle)]);
        }
    }
    return hullGeometry(corners, exact);
}

// The convex hull of points [x, y, z].
function hullGeometry(corners, exact) {
    const points = new PhysX.PxArray_PxVec3();
    const point = new PhysX.PxVec3(0, 0, 0);
    for (const corner of corners) {
        [point.x, point.y, point.z] = corner;
        points.pushBack(point);
    }
    const description = new PhysX.PxConvexMeshDesc();
    description.points.count = points.size();
    description.points.stride = 12;
    description.points.data = points.begin();
    // PxConvexFlag::eCOMPUTE_CONVEX
    description.flags = new PhysX.PxConvexFlags(1 << 1);
    const mesh = PhysX.PxTopLevelFunctions.prototype.CreateConvexMesh(exact ? exactCookingParams : cookingParams, description);
    PhysX.destroy(description);
    PhysX.destroy(points);
    PhysX.destroy(point);
    if (!mesh) {
        throw new Error('PhysX could not cook a hull of ' + corners.length + ' points.');
    }
    return { geometry: new PhysX.PxConvexMeshGeometry(mesh), mesh: mesh };
}

// One PhysX scene, stepped at 240 Hz (or at 1 / timeStep). Everything it
// creates is released with it.
export class PhysicsWorld {
    constructor(gravity, timeStep) {
        this.timeStep = timeStep || TIME_STEP;
        const description = new PhysX.PxSceneDesc(tolerances);
        const g = new PhysX.PxVec3(0, gravity, 0);
        description.gravity = g;
        description.cpuDispatcher = dispatcher;
        description.filterShader = PhysX.PxTopLevelFunctions.prototype.DefaultFilterShader();
        // By default the PGS solver applies friction in its last iterations
        // only. An object that slides down between two gripper fingers then
        // drifts sideways by a fifth of its fall; with friction in every
        // iteration it slides straight. The drives of the arms do not change.
        description.flags.raise(PhysX.PxSceneFlagEnum.eENABLE_FRICTION_EVERY_ITERATION);
        // Contact events of shapes that ask for them (see addShape) go to the
        // listeners as (body, other body, { found, persists, lost }).
        this.contactListeners = [];
        this.shapeOwners = new Map();
        this.eventCallback = new PhysX.PxSimulationEventCallbackImpl();
        this.eventCallback.onContact = (headerPointer, pairsPointer, count) => this.reportContacts(pairsPointer, count);
        for (const name of ['onConstraintBreak', 'onWake', 'onSleep', 'onTrigger']) {
            this.eventCallback[name] = function () {};
        }
        description.simulationEventCallback = this.eventCallback;
        this.scene = physics.createScene(description);
        PhysX.destroy(g);
        PhysX.destroy(description);
        this.PhysX = PhysX;
        this.physics = physics;
        // Released in reverse order: articulations, joints and actors.
        this.owned = [];
        this.materials = {};
        this.ownMaterials = [];
        this.bodies = [];
        this.surfaces = [];
        this.before = [];
        this.after = [];
        this.ticks = 0;
        this.accumulator = 0;
        this.enabled = true;
    }

    // A material for a friction value, shared by the shapes with that value.
    material(friction, restitution) {
        const key = friction + ' ' + (restitution || 0);
        if (!this.materials[key]) {
            this.materials[key] = createMaterial(friction, restitution);
        }
        return this.materials[key];
    }

    // A material of its own, for shapes whose friction changes (setFriction).
    ownMaterial(friction) {
        const result = createMaterial(friction, 0);
        this.ownMaterials.push(result);
        return result;
    }

    // Adds a shape to an actor. spec: { type: 'box', size: [x, y, z] },
    // { type: 'cylinder', radius, height, segments, exact }, { type: 'sphere',
    // radius }, { type: 'hull', points: [[x, y, z], ...], faces } (corners of each
    // face in order, for the wireframe) or { type: 'capsule', radius, height }
    // (axis Y, height without the caps), with an optional
    // offset (THREE.Vector3) and rotation (THREE.Quaternion), friction or
    // material, collision group and mask (bits; see ALL_GROUPS) and report
    // (true for contact events). Returns a record that the wireframes use.
    addShape(actor, spec) {
        let geometry;
        let mesh = null;
        if (spec.type === 'box') {
            geometry = new PhysX.PxBoxGeometry(spec.size[0] / 2, spec.size[1] / 2, spec.size[2] / 2);
        } else if (spec.type === 'cylinder') {
            const cylinder = cylinderGeometry(spec.radius, spec.height, spec.segments || 32, spec.exact);
            geometry = cylinder.geometry;
            mesh = cylinder.mesh;
        } else if (spec.type === 'hull') {
            const hull = hullGeometry(spec.points, true);
            geometry = hull.geometry;
            mesh = hull.mesh;
        } else if (spec.type === 'capsule') {
            geometry = new PhysX.PxCapsuleGeometry(spec.radius, spec.height / 2);
        } else if (spec.type === 'sphere') {
            geometry = new PhysX.PxSphereGeometry(spec.radius);
        } else {
            throw new Error('Unknown shape type ' + spec.type + '.');
        }
        const shapeMaterial = spec.material || this.material(spec.friction === undefined ? 0.6 : spec.friction);
        const shape = physics.createShape(geometry, shapeMaterial, true);
        // A PhysX capsule lies along X; the spec stands it along Y.
        const capsuleTurn = spec.type === 'capsule'
            ? new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI / 2) : null;
        if (spec.offset || spec.rotation || capsuleTurn) {
            const rotation = (spec.rotation || new THREE.Quaternion()).clone();
            if (capsuleTurn) {
                rotation.multiply(capsuleTurn);
            }
            withTransform(spec.offset || new THREE.Vector3(), rotation, function (pose) { shape.setLocalPose(pose); });
        }
        // PhysX makes contacts, and reports a touch, within the sum of the
        // contact offsets of two shapes (2 cm each by default). A small
        // offset makes a reported touch a real one.
        if (spec.contactOffset !== undefined) {
            shape.setContactOffset(spec.contactOffset);
        }
        // Like a Havok shape, a shape is by default in every group and
        // collides with every group.
        const filter = new PhysX.PxFilterData(spec.group === undefined ? ALL_GROUPS : spec.group,
            spec.mask === undefined ? ALL_GROUPS : spec.mask, spec.report ? CONTACT_EVENTS : 0, 0);
        shape.setSimulationFilterData(filter);
        PhysX.destroy(filter);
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
        this.addShapes(body, shapes);
        this.scene.addActor(actor);
        this.owned.push(actor);
        this.bodies.push(body);
        return body;
    }

    addShapes(body, shapes) {
        for (const spec of shapes) {
            const record = this.addShape(body.actor, spec);
            body.shapes.push(record);
            this.shapeOwners.set(record.shape.ptr, body);
        }
    }

    // A free rigid body with one or more shapes. It never sleeps, so its
    // contacts are reported in every step, as Havok reports them.
    addDynamic(name, position, rotation, mass, shapes, damping) {
        const actor = withTransform(position, rotation, function (pose) { return physics.createRigidDynamic(pose); });
        const body = { name: name, actor: actor, shapes: [], dynamic: true };
        this.addShapes(body, shapes);
        PhysX.PxRigidBodyExt.prototype.setMassAndUpdateInertia(actor, mass);
        actor.setLinearDamping(damping ? damping[0] : 0);
        actor.setAngularDamping(damping ? damping[1] : 0.05);
        actor.setSleepThreshold(0);
        this.scene.addActor(actor);
        this.owned.push(actor);
        this.bodies.push(body);
        return body;
    }

    // A body that stays in place while its surface moves at body.velocity
    // (THREE.Vector3, m/s), like a conveyor belt. It is a kinematic actor:
    // before every step it is sent one step of that velocity on, so contacts
    // carry free bodies along by friction, and after the step it is put back.
    addMovingSurface(name, position, rotation, shapes) {
        const actor = withTransform(position, rotation, function (pose) { return physics.createRigidDynamic(pose); });
        actor.setRigidBodyFlag(PhysX.PxRigidBodyFlagEnum.eKINEMATIC, true);
        const body = { name: name, actor: actor, shapes: [], dynamic: false, velocity: new THREE.Vector3(),
            home: { position: position.clone(), rotation: (rotation || new THREE.Quaternion()).clone() } };
        this.addShapes(body, shapes);
        this.scene.addActor(actor);
        this.owned.push(actor);
        this.bodies.push(body);
        this.surfaces.push(body);
        return body;
    }

    // A D6 joint of PhysX between two bodies (bodyA null: the world) through
    // `pivot` with the frame rotation `rotation` (world, at the current pose).
    // The axes named in `free` (of eX, eY, eZ, eTWIST, eSWING1, eSWING2) move
    // freely, the others are locked. It closes loops that an articulation,
    // which is a tree, cannot hold.
    addD6Joint(bodyA, bodyB, pivot, rotation, free) {
        const frame = function (body) {
            if (!body) {
                return { position: pivot.clone(), rotation: rotation.clone() };
            }
            const pose = bodyPose(body);
            const inverse = pose.rotation.clone().invert();
            return { position: pivot.clone().sub(pose.position).applyQuaternion(inverse),
                rotation: inverse.multiply(rotation) };
        };
        const a = frame(bodyA);
        const b = frame(bodyB);
        const joint = withTransform(a.position, a.rotation, function (poseA) {
            return withTransform(b.position, b.rotation, function (poseB) {
                return PhysX.PxTopLevelFunctions.prototype.D6JointCreate(physics, bodyA ? bodyA.actor : null, poseA,
                    bodyB.actor, poseB);
            });
        });
        for (const name of ['eX', 'eY', 'eZ', 'eTWIST', 'eSWING1', 'eSWING2']) {
            joint.setMotion(PhysX.PxD6AxisEnum[name],
                free.includes(name) ? PhysX.PxD6MotionEnum.eFREE : PhysX.PxD6MotionEnum.eLOCKED);
        }
        this.owned.push(joint);
        return joint;
    }

    // Releases a joint of addD6Joint before the world is released.
    removeJoint(joint) {
        joint.release();
        this.owned.splice(this.owned.indexOf(joint), 1);
    }

    // Takes a finished articulation out of the scene and releases it with
    // its links, before the world is released.
    removeArticulation(record) {
        record.release();
        for (const link of record.links) {
            for (const entry of link.shapes) {
                this.shapeOwners.delete(entry.shape.ptr);
            }
            this.bodies.splice(this.bodies.indexOf(link), 1);
        }
        this.scene.removeArticulation(record.articulation);
        record.articulation.release();
        this.owned.splice(this.owned.indexOf(record.articulation), 1);
        this.articulations.splice(this.articulations.indexOf(record), 1);
    }

    // Takes a static or free body out of the scene and releases it.
    removeBody(body) {
        for (const record of body.shapes) {
            this.shapeOwners.delete(record.shape.ptr);
        }
        this.scene.removeActor(body.actor);
        body.actor.release();
        this.owned.splice(this.owned.indexOf(body.actor), 1);
        this.bodies.splice(this.bodies.indexOf(body), 1);
    }

    // The closest shape hit by the segment from `from` to `to` (THREE.Vector3):
    // { point, body, distance }, or null. `accept(body)` may skip bodies.
    raycast(from, to, accept) {
        const direction = to.clone().sub(from);
        const distance = direction.length();
        direction.normalize();
        const origin = new PhysX.PxVec3(from.x, from.y, from.z);
        const unit = new PhysX.PxVec3(direction.x, direction.y, direction.z);
        const hits = new PhysX.PxRaycastBuffer10();
        let result = null;
        // These bindings report the hits as touches, so the nearest is chosen.
        if (this.scene.raycast(origin, unit, distance, hits)) {
            let nearest = Infinity;
            for (let i = 0; i < hits.getNbAnyHits(); i++) {
                const hit = hits.getAnyHit(i);
                const body = this.shapeOwners.get(hit.shape.ptr);
                if (hit.distance < nearest && (!accept || accept(body))) {
                    nearest = hit.distance;
                    result = { point: new THREE.Vector3(hit.position.x, hit.position.y, hit.position.z),
                        body: body, distance: hit.distance };
                }
            }
        }
        PhysX.destroy(hits);
        PhysX.destroy(origin);
        PhysX.destroy(unit);
        return result;
    }

    onContact(listener) {
        this.contactListeners.push(listener);
    }

    reportContacts(pairsPointer, count) {
        const helpers = PhysX.NativeArrayHelpers.prototype;
        for (let i = 0; i < count; i++) {
            const pair = helpers.getContactPairAt(pairsPointer, i);
            const a = this.shapeOwners.get(pair.get_shapes(0).ptr);
            const b = this.shapeOwners.get(pair.get_shapes(1).ptr);
            if (!a || !b) {
                continue;
            }
            const events = {
                found: pair.events.isSet(PhysX.PxPairFlagEnum.eNOTIFY_TOUCH_FOUND),
                persists: pair.events.isSet(PhysX.PxPairFlagEnum.eNOTIFY_TOUCH_PERSISTS),
                lost: pair.events.isSet(PhysX.PxPairFlagEnum.eNOTIFY_TOUCH_LOST)
            };
            for (const listener of this.contactListeners) {
                listener(a, b, events);
                listener(b, a, events);
            }
        }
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
            callback(this.timeStep);
        }
        for (const surface of this.surfaces) {
            const home = surface.home;
            withTransform(home.position.clone().addScaledVector(surface.velocity, this.timeStep), home.rotation,
                function (pose) { surface.actor.setKinematicTarget(pose); });
        }
        this.scene.simulate(this.timeStep);
        this.scene.fetchResults(true);
        for (const surface of this.surfaces) {
            withTransform(surface.home.position, surface.home.rotation, function (pose) { surface.actor.setGlobalPose(pose); });
        }
        this.ticks++;
        for (const callback of this.after) {
            callback(this.timeStep);
        }
    }

    // Advances by the time of one rendered frame (ms) in whole steps. The
    // rest is carried to the next frame, so the result does not depend on
    // the frame rate.
    advance(milliseconds) {
        this.accumulator = Math.min(this.accumulator + milliseconds / 1000, MAX_FRAME_SECONDS);
        while (this.accumulator >= this.timeStep - 1e-9) {
            this.accumulator -= this.timeStep;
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
        for (const entry of this.ownMaterials) {
            entry.release();
        }
        this.ownMaterials = [];
        this.scene.release();
        PhysX.destroy(this.eventCallback);
        this.shapeOwners.clear();
        this.contactListeners = [];
        this.bodies = [];
        this.surfaces = [];
        this.before = [];
        this.after = [];
    }
}

// A robot arm as a PhysX articulation: a fixed base and a chain of links.
// Every joint is revolute and driven by a velocity motor with a torque limit.
// Joint positions are exact in an articulation, so the links never drift
// apart and the joint angle is read without a measurement error.
export class Articulation {
    constructor(world, iterations, floating) {
        this.world = world;
        this.articulation = physics.createArticulationReducedCoordinate();
        // A robot arm stands on a fixed base; a vehicle (floating) moves with
        // its root link.
        this.articulation.setArticulationFlag(PhysX.PxArticulationFlagEnum.eFIX_BASE, !floating);
        this.articulation.setSolverIterationCounts(iterations ? iterations[0] : 4, iterations ? iterations[1] : 1);
        this.articulation.setSleepThreshold(0);
        this.links = [];
        this.joints = [];
    }

    // Adds a link at a world pose. parent: a link record or null for the root.
    // shapes: shape specs (see PhysicsWorld.addShape). mass in kg; the
    // inertia follows from the shapes. mass null: the caller sets the mass
    // properties (setMassFrame).
    addLink(name, parent, position, rotation, mass, shapes, damping) {
        const link = withTransform(position, rotation, (pose) =>
            this.articulation.createLink(parent ? parent.actor : null, pose));
        const record = { name: name, actor: link, shapes: [], dynamic: true, parent: parent,
            position: position.clone(), rotation: rotation.clone() };
        this.world.addShapes(record, shapes);
        if (mass !== null) {
            PhysX.PxRigidBodyExt.prototype.setMassAndUpdateInertia(link, mass);
        }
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
        return this.drivenJoint(child, pivot, axis, PhysX.PxArticulationJointTypeEnum.eREVOLUTE,
            PhysX.PxArticulationAxisEnum.eTWIST, spec.min * DEG, spec.max * DEG, spec.torque, (buildAngle || 0) * DEG);
    }

    // A revolute joint whose position is 0 where the child was built, for
    // links that are not built from a pose at joint angle 0. spec.min and
    // spec.max (deg) are relative to the build pose.
    revoluteFromBuild(child, pivot, axis, spec) {
        const free = spec.min === null;
        return this.drivenJoint(child, pivot, axis, PhysX.PxArticulationJointTypeEnum.eREVOLUTE,
            PhysX.PxArticulationAxisEnum.eTWIST, free ? null : spec.min * DEG, free ? null : spec.max * DEG,
            spec.torque, 0, true);
    }

    // Makes the inbound joint of `child` a ball joint through `pivot` (world,
    // at the build pose) that turns freely about every axis.
    spherical(child, pivot) {
        const joint = child.actor.getInboundJoint();
        joint.setJointType(PhysX.PxArticulationJointTypeEnum.eSPHERICAL);
        const frames = Articulation.buildFrames(child, pivot, new THREE.Vector3(0, 1, 0));
        withTransform(frames.parent.position, frames.parent.rotation, function (pose) { joint.setParentPose(pose); });
        withTransform(frames.child.position, frames.child.rotation, function (pose) { joint.setChildPose(pose); });
        for (const axis of [PhysX.PxArticulationAxisEnum.eTWIST, PhysX.PxArticulationAxisEnum.eSWING1,
            PhysX.PxArticulationAxisEnum.eSWING2]) {
            joint.setMotion(axis, PhysX.PxArticulationMotionEnum.eFREE);
        }
    }

    // Joint frames of `child` and its parent that are the same frame in the
    // world at the build pose: through `pivot`, with X along `axis`.
    static buildFrames(child, pivot, axis) {
        const parentFrame = Articulation.frame(child.parent, pivot, axis);
        const childFrame = Articulation.frame(child, pivot, axis);
        const world = child.parent.rotation.clone().multiply(parentFrame.rotation);
        childFrame.rotation = child.rotation.clone().invert().multiply(world);
        return { parent: parentFrame, child: childFrame };
    }

    // Makes the inbound joint of `child` prismatic along `axis` (world, at the
    // build pose); the frames sit at the centre of the child. The child was
    // built `buildOffset` (m) along the axis from where the joint position is
    // 0. spec: { min, max, force } in m and N.
    prismatic(child, axis, spec, buildOffset) {
        return this.drivenJoint(child, child.position, axis, PhysX.PxArticulationJointTypeEnum.ePRISMATIC,
            PhysX.PxArticulationAxisEnum.eX, spec.min, spec.max, spec.force, buildOffset || 0);
    }

    // A joint with one limited axis, driven by a velocity motor with an effort
    // limit (N m or N). The joint position (rad or m) starts at `build`.
    drivenJoint(child, pivot, axis, type, motionAxis, min, max, effort, build, zeroAtBuild) {
        const frames = zeroAtBuild ? Articulation.buildFrames(child, pivot, axis) : null;
        const parentFrame = frames ? frames.parent : Articulation.frame(child.parent, pivot, axis);
        const childFrame = frames ? frames.child : Articulation.frame(child, pivot, axis);
        if (type === PhysX.PxArticulationJointTypeEnum.ePRISMATIC) {
            // At position 0 the child sits `build` back along the axis.
            parentFrame.position.addScaledVector(parentFrame.axis, -build);
        }
        return this.framedJoint(child, type, motionAxis, parentFrame, childFrame, min, max, effort, build);
    }

    // A joint of `type` between the frames `parentFrame` and `childFrame`
    // ({ position, rotation } in the parent and in the child link) that moves
    // along or about their X axis. min null: no limits. effort null: no
    // motor, the joint moves freely. Otherwise a velocity motor with this
    // effort limit (N m or N) drives it. The joint position starts at `build`.
    framedJoint(child, type, motionAxis, parentFrame, childFrame, min, max, effort, build) {
        const joint = child.actor.getInboundJoint();
        joint.setJointType(type);
        withTransform(parentFrame.position, parentFrame.rotation, function (pose) { joint.setParentPose(pose); });
        withTransform(childFrame.position, childFrame.rotation, function (pose) { joint.setChildPose(pose); });
        // A joint without limits (min null), such as a wheel axle, turns freely.
        if (min === null) {
            joint.setMotion(motionAxis, PhysX.PxArticulationMotionEnum.eFREE);
        } else {
            joint.setMotion(motionAxis, PhysX.PxArticulationMotionEnum.eLIMITED);
            const limit = new PhysX.PxArticulationLimit(min, max);
            joint.setLimitParams(motionAxis, limit);
            PhysX.destroy(limit);
        }
        const record = { joint: joint, child: child, drive: null, envelope: null, axis: motionAxis, build: build,
            prismatic: type === PhysX.PxArticulationJointTypeEnum.ePRISMATIC, parentPivot: parentFrame.position,
            parentAxis: new THREE.Vector3(1, 0, 0).applyQuaternion(parentFrame.rotation), childPivot: childFrame.position };
        this.joints.push(record);
        if (effort === null) {
            return record;
        }
        const drive = new PhysX.PxArticulationDrive();
        drive.stiffness = 0;
        drive.damping = VELOCITY_DRIVE_DAMPING;
        drive.driveType = PhysX.PxArticulationDriveTypeEnum.eFORCE;
        const envelope = new PhysX.PxPerformanceEnvelope();
        envelope.maxEffort = effort;
        envelope.maxActuatorVelocity = 1e6;
        envelope.velocityDependentResistance = 0;
        envelope.speedEffortGradient = 0;
        drive.envelope = envelope;
        joint.setDriveParams(motionAxis, drive);
        record.drive = drive;
        record.envelope = envelope;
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
            record.joint.setJointPosition(record.axis, record.build);
        }
        const flags = new PhysX.PxArticulationKinematicFlags(1);
        this.articulation.updateKinematic(flags);
        PhysX.destroy(flags);
    }

    // Angle of a revolute joint (deg).
    static angle(record) {
        return record.joint.getJointPosition(record.axis) / DEG;
    }

    // Position of a prismatic joint (m).
    static position(record) {
        return record.joint.getJointPosition(record.axis);
    }

    // Target speed of the velocity motor (rad/s or m/s).
    static setVelocity(record, speed) {
        record.joint.setDriveVelocity(record.axis, speed, true);
    }

    // Turns the velocity motor of a joint into a position servo of PhysX: a
    // spring of `stiffness` (N m/rad) and `damping` (N m s/rad) towards the
    // drive target, within the torque limit.
    static setPositionDrive(record, stiffness, damping) {
        record.drive.stiffness = stiffness;
        record.drive.damping = damping;
        record.joint.setDriveParams(record.axis, record.drive);
    }

    static setTarget(record, radians) {
        record.joint.setDriveTarget(record.axis, radians, true);
    }

    // Effort limit of the motor: torque (N m) or force (N).
    static setTorque(record, torque) {
        record.envelope.maxEffort = torque;
        record.drive.envelope = record.envelope;
        record.joint.setDriveParams(record.axis, record.drive);
    }

    // Torque (N m) that each revolute joint applied to its child link about
    // the joint axis in the last step: the drive and the limit together. PhysX
    // reports the spatial force of every inbound joint in the frame of the
    // joint, whose X axis is the joint axis.
    jointTorques() {
        const at = this.incomingForces();
        return this.joints.map(function (record) {
            return at(record.child.actor.getLinkIndex(), record.prismatic ? 0 : 4);
        });
    }

    // What the joint between a link and its parent put on the link in the
    // last step, in world axes: the force (N) and the moment about the origin
    // of the joint frame (N m), as THREE.Vector3. A fixed joint read like this
    // is a six-axis force sensor.
    incomingWrench(child) {
        const at = this.incomingForces();
        const index = child.actor.getLinkIndex();
        const local = child.actor.getInboundJoint().getChildPose().q;
        const frame = new THREE.Quaternion(local.x, local.y, local.z, local.w).premultiply(bodyPose(child).rotation);
        const read = function (first) {
            return new THREE.Vector3(at(index, first), at(index, first + 1), at(index, first + 2)).applyQuaternion(frame);
        };
        return { force: read(0), moment: read(4) };
    }

    // The spatial forces of all inbound joints in the last step, as a function
    // of the index of a link and of the number in its PxSpatialForce.
    incomingForces() {
        if (!this.cache) {
            this.cache = this.articulation.createCache();
            this.cacheFlags = new PhysX.PxArticulationCacheFlags(PhysX.PxArticulationCacheFlagEnum.eLINK_INCOMING_JOINT_FORCE);
        }
        this.articulation.copyInternalStateToCache(this.cache, this.cacheFlags);
        // PxSpatialForce: force, padding, torque, padding (8 floats).
        const helpers = PhysX.NativeArrayHelpers.prototype;
        const forces = helpers.voidToRealPtr(this.cache.linkIncomingJointForce);
        return function (index, number) { return helpers.getRealAt(forces, index * 8 + number); };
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

// Mass (kg) of a body; the inertia follows from its shapes.
export function setBodyMass(body, mass) {
    PhysX.PxRigidBodyExt.prototype.setMassAndUpdateInertia(body.actor, mass);
}

// Mass (kg) and principal moments of inertia (kg m^2, THREE.Vector3 in the
// frame of the body) of a body, with the centre of mass at its origin.
export function setMassProperties(body, mass, inertia) {
    body.actor.setMass(mass);
    const moments = new PhysX.PxVec3(inertia.x, inertia.y, inertia.z);
    body.actor.setMassSpaceInertiaTensor(moments);
    PhysX.destroy(moments);
    withTransform(new THREE.Vector3(), new THREE.Quaternion(), function (pose) { body.actor.setCMassLocalPose(pose); });
}

// Mass (kg), centre of mass (THREE.Vector3 in the frame of the body), the
// rotation from the principal axes of inertia to the frame of the body
// (THREE.Quaternion) and the principal moments (kg m^2, THREE.Vector3).
export function setMassFrame(body, mass, center, rotation, moments) {
    body.actor.setMass(mass);
    const vector = new PhysX.PxVec3(moments.x, moments.y, moments.z);
    body.actor.setMassSpaceInertiaTensor(vector);
    PhysX.destroy(vector);
    withTransform(center, rotation, function (pose) { body.actor.setCMassLocalPose(pose); });
}

// Moves a free body by `offset` (THREE.Vector3) at once.
export function shiftBody(body, offset) {
    const pose = bodyPose(body);
    withTransform(pose.position.add(offset), pose.rotation, function (transform) { body.actor.setGlobalPose(transform); });
}

// Lowest point (m) of the box shapes of a body, the bottom of its world
// bounding box.
export function bodyBottom(body) {
    const pose = bodyPose(body);
    let lowest = Infinity;
    for (const record of body.shapes) {
        const spec = record.spec;
        const half = spec.type === 'box' ? spec.size.map(function (value) { return value / 2; })
            : spec.type === 'sphere' ? [spec.radius, spec.radius, spec.radius]
                : [spec.radius, spec.height / 2 + (spec.type === 'capsule' ? spec.radius : 0), spec.radius];
        const rotation = pose.rotation.clone().multiply(spec.rotation || new THREE.Quaternion());
        const center = (spec.offset || new THREE.Vector3()).clone().applyQuaternion(pose.rotation).add(pose.position);
        for (let corner = 0; corner < 8; corner++) {
            const point = new THREE.Vector3(corner & 1 ? half[0] : -half[0], corner & 2 ? half[1] : -half[1],
                corner & 4 ? half[2] : -half[2]).applyQuaternion(rotation);
            lowest = Math.min(lowest, center.y + point.y);
        }
    }
    return lowest;
}

// Applies a force (N) at a world point to a body for the next step, as
// applyForce does in Babylon.js.
export function applyForce(body, force, point) {
    const f = new PhysX.PxVec3(force.x, force.y, force.z);
    const p = new PhysX.PxVec3(point.x, point.y, point.z);
    PhysX.PxRigidBodyExt.prototype.addForceAtPos(body.actor, f, p, PhysX.PxForceModeEnum.eFORCE, true);
    PhysX.destroy(f);
    PhysX.destroy(p);
}

export function setBodyVelocity(body, velocity) {
    const v = new PhysX.PxVec3(velocity.x, velocity.y, velocity.z);
    body.actor.setLinearVelocity(v);
    PhysX.destroy(v);
}

export function bodyVelocity(body) {
    const v = body.actor.getLinearVelocity();
    return new THREE.Vector3(v.x, v.y, v.z);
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
    const floor = new THREE.Mesh(new THREE.BoxGeometry(12, 0.10, 12), material('#8c96a3'));
    floor.position.y = -0.05;
    floor.receiveShadow = true;
    scene.add(floor);
    const points = [];
    for (let i = -6; i <= 6; i++) {
        points.push(i, 0.002, -6, i, 0.002, 6, -6, 0.002, i, 6, 0.002, i);
    }
    const gridGeometry = new THREE.BufferGeometry();
    gridGeometry.setAttribute('position', new THREE.Float32BufferAttribute(points, 3));
    const grid = new THREE.LineSegments(gridGeometry, new THREE.LineBasicMaterial({ color: 0xa3b1c2 }));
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
function hullWireGeometry(spec) {
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.Float32BufferAttribute(spec.points.flat(), 3));
    geometry.setIndex(spec.faces.flatMap(function (face) {
        return face.slice(2).flatMap(function (corner, index) { return [face[0], face[index + 1], corner]; });
    }));
    return geometry;
}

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
                : spec.type === 'capsule' ? new THREE.CapsuleGeometry(spec.radius, spec.height, 4, 16)
                    : spec.type === 'sphere' ? new THREE.SphereGeometry(spec.radius, 16, 12)
                    : spec.type === 'hull' ? hullWireGeometry(spec)
                    // A hull of many sides may be drawn with fewer (wireSegments),
                    // so that its wireframe does not hide the mesh.
                    : new THREE.CylinderGeometry(spec.radius, spec.radius, spec.height,
                        spec.wireSegments || spec.segments || 32);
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
                if (entry.map) {
                    entry.map.dispose();
                }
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

// A body as the Babylon.js samples see its mesh: position and
// rotationQuaternion in the left-handed frame, read from PhysX.
export function leftHandedView(body) {
    return {
        body: body,
        get position() { return pointToLeftHanded(bodyPose(body).position); },
        get rotationQuaternion() { return rotationToLeftHanded(bodyPose(body).rotation); }
    };
}

// The six-axis arm of the arm samples, built at the joint angles `angles`
// (deg) from the forward kinematics in kinematics.js (global
// RobotKinematics). specs: the JOINT_SPECS of the sample (axis 'y' or 'z',
// min, max, torque, color). Returns the articulation, the joint records, the
// links, the meshes to keep in step with the bodies, and the joint axis
// markers. options.extraLinks(parts) may add links to the tool flange before
// the articulation is finished; options.filter(linkName) may return the
// collision { group, mask } of a link.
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
        if (settings.filter && shape.group === undefined) {
            Object.assign(shape, settings.filter(name));
        }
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
