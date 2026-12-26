import Rn from 'rhodonite';
import RAPIER from 'rapier3d';
import {
    DEG, addVector, createHinge, createMesh, createRigidBody, jointAngle,
    jointAnchorGap, localAxis, localPoint, mirrorAxis, mirrorPoint,
    mirrorRotation, normalizeVector,
    quaternionFromAxis, quaternionInverse, quaternionMultiply, rotateVector,
    setEntityPose, subtractVector
} from '../rhodonite-rapier-common.js?v=20261211a';
import {
    LeftHanded, RobotKinematics, rotateVector as rotateKinematic
} from './kinematics.js';

// Two shapes touch when they are this close (m).
const TOUCH_DISTANCE = 0.0005;

export const GROUP = Object.freeze({
    world: 1,
    table: 2,
    object: 4,
    gripper: 8,
    arm: 16
});

export function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

function point(x, y, z) {
    return { x, y, z };
}

function kVector(value) {
    return new LeftHanded.Vector3(value.x, value.y, value.z);
}

function kQuaternion(value) {
    return new LeftHanded.Quaternion(value.x, value.y, value.z, value.w);
}

export function toPlain(value) {
    return { x: value.x, y: value.y, z: value.z };
}

export function rotateKinematicLocal(vector, rotation) {
    return rotateKinematic(
        vector instanceof LeftHanded.Vector3 ? vector : kVector(vector),
        rotation);
}

export function fromBodyVector(value) {
    return kVector(mirrorPoint(value));
}

export function fromBodyQuaternion(value) {
    return kQuaternion(mirrorRotation(value));
}

function packGroups(group, mask) {
    return ((group & 0xffff) << 16) | (mask & 0xffff);
}

function bodyVolume(type, dimensions) {
    if (type === 'box') {
        return dimensions.size.x * dimensions.size.y * dimensions.size.z;
    }
    if (type === 'cylinder') {
        return Math.PI * dimensions.radius * dimensions.radius *
            dimensions.height;
    }
    return 4 * Math.PI * Math.pow(dimensions.radius, 3) / 3;
}

export function createBody(app, world, options) {
    const physical = createRigidBody(world, {
        type: options.type,
        position: mirrorPoint(options.position),
        rotation: options.rotation && mirrorRotation(options.rotation),
        size: options.size,
        radius: options.radius,
        height: options.height,
        mass: options.mass,
        friction: options.friction ?? 0.6,
        restitution: options.restitution ?? 0,
        linearDamping: options.linearDamping ?? 0.08,
        angularDamping: options.angularDamping ?? 0.25,
        group: options.group,
        mask: options.mask
    });
    const mesh = createMesh(app.engine, {
        type: options.type,
        size: options.size,
        radius: options.radius,
        height: options.height,
        material: options.material
    });
    setEntityPose(mesh, physical.body);
    return withBodyAccessors({
        ...physical,
        name: options.name,
        type: options.type,
        mesh,
        visual: mesh,
        dimensions: {
            size: options.size,
            radius: options.radius,
            height: options.height
        },
        mass: options.mass
    });
}

// Keep task and UI values in the Babylon.js frame; raw Rapier bodies and
// Rhodonite entities share the reflected frame.
function withBodyAccessors(record) {
    record.getPosition = () => fromBodyVector(record.body.translation());
    record.getRotation = () => fromBodyQuaternion(record.body.rotation());
    Object.defineProperty(record, 'rigidbody', {
        enumerable: true,
        value: {
            get linearVelocity() {
                return fromBodyVector(record.body.linvel());
            },
            set linearVelocity(value) {
                record.body.setLinvel(mirrorPoint(value), true);
            },
            get angularVelocity() {
                return kVector(mirrorAxis(record.body.angvel()));
            },
            set angularVelocity(value) {
                record.body.setAngvel(mirrorAxis(value), true);
            },
            get mass() {
                return record.body.mass();
            },
            set mass(value) {
                record.collider.setMass(Number(value));
                record.mass = Number(value);
            },
            get friction() {
                return record.collider.friction();
            },
            set friction(value) {
                record.collider.setFriction(Number(value));
            },
            applyForce(x, y, z) {
                record.body.addForce(mirrorPoint({ x, y, z }), true);
            },
            teleport(position, rotation) {
                record.body.setTranslation(mirrorPoint(position), true);
                if (rotation) {
                    record.body.setRotation(mirrorRotation(rotation), true);
                }
            }
        }
    });
    return record;
}

export function createStaticWorldBody(world, options) {
    return createRigidBody(world, {
        ...options,
        position: mirrorPoint(options.position),
        rotation: options.rotation && mirrorRotation(options.rotation)
    });
}

function midpoint(start, rotation, length) {
    return addVector(toPlain(start), rotateKinematicLocal(
        new LeftHanded.Vector3(0, length * 0.5, 0), rotation));
}

function axisInFrame(spec, frameRotation) {
    return rotateKinematicLocal(
        spec.axis === 'y'
            ? new LeftHanded.Vector3(0, 1, 0)
            : new LeftHanded.Vector3(0, 0, 1),
        frameRotation);
}

export function alignFromY(direction) {
    const normalized = normalizeVector(direction);
    const source = point(0, 1, 0);
    const cross = {
        x: source.y * normalized.z - source.z * normalized.y,
        y: source.z * normalized.x - source.x * normalized.z,
        z: source.x * normalized.y - source.y * normalized.x
    };
    const length = Math.hypot(cross.x, cross.y, cross.z);
    if (length < 1e-8) {
        return normalized.y >= 0
            ? { x: 0, y: 0, z: 0, w: 1 }
            : { ...quaternionFromAxis(point(1, 0, 0), 180) };
    }
    return quaternionFromAxis({
        x: cross.x / length,
        y: cross.y / length,
        z: cross.z / length
    }, Math.acos(clamp(source.y * normalized.y, -1, 1)) / DEG);
}

function syncEntity(entity, position, rotation) {
    entity.position = Rn.Vector3.fromCopy3(position.x, position.y, position.z);
    entity.rotation = Rn.Quaternion.fromCopy4(
        rotation.x, rotation.y, rotation.z, rotation.w);
}

export function setKinematicPose(entity, position, rotation) {
    syncEntity(entity, mirrorPoint(position), mirrorRotation(rotation));
}

function createOverlay(app, record, name, type, scale, material) {
    const entity = createMesh(app.engine, {
        type,
        size: type === 'box' ? scale : undefined,
        radius: type === 'cylinder' ? scale.x * 0.5 : undefined,
        height: type === 'cylinder' ? scale.y : undefined,
        material
    });
    return { entity, source: record, name };
}

function createAxis(app, material, parent, pivot, worldAxis) {
    const entity = createMesh(app.engine, {
        type: 'cylinder',
        radius: 0.0075,
        height: 0.90,
        material
    });
    return {
        entity,
        parent,
        pivotLocal: localPoint(parent.body, pivot),
        axisLocal: localAxis(parent.body, worldAxis)
    };
}

export function createFixedJoint(world, options) {
    const position = mirrorPoint(options.position);
    const worldFrame = options.rotation
        ? mirrorRotation(options.rotation) : options.bodyA.rotation();
    const inverseA = quaternionInverse(options.bodyA.rotation());
    const inverseB = quaternionInverse(options.bodyB.rotation());
    const params = RAPIER.JointData.fixed(
        localPoint(options.bodyA, position),
        quaternionMultiply(inverseA, worldFrame),
        localPoint(options.bodyB, position),
        quaternionMultiply(inverseB, worldFrame));
    const joint = world.createImpulseJoint(
        params, options.bodyA, options.bodyB, true);
    joint.setContactsEnabled(options.contactsEnabled ?? false);
    return joint;
}

export function createPrismaticJoint(world, options) {
    const position = mirrorPoint(options.position);
    const params = RAPIER.JointData.prismatic(
        localPoint(options.bodyA, position),
        localPoint(options.bodyB, position),
        localAxis(options.bodyA, mirrorPoint(options.axis)));
    params.limitsEnabled = true;
    params.limits = [options.limitMin, options.limitMax];
    const joint = world.createImpulseJoint(
        params, options.bodyA, options.bodyB, true);
    joint.setLimits(options.limitMin, options.limitMax);
    joint.setContactsEnabled(false);
    joint.configureMotorModel(RAPIER.MotorModel.ForceBased);
    joint.setMotorMaxForce(options.maxMotorForce ?? 0);
    return joint;
}

function quaternionFromBasis(x, reference) {
    const unitX = normalizeVector(x);
    let unitY = normalizeVector({
        x: reference.x - unitX.x * (
            reference.x * unitX.x +
            reference.y * unitX.y +
            reference.z * unitX.z),
        y: reference.y - unitX.y * (
            reference.x * unitX.x +
            reference.y * unitX.y +
            reference.z * unitX.z),
        z: reference.z - unitX.z * (
            reference.x * unitX.x +
            reference.y * unitX.y +
            reference.z * unitX.z)
    });
    let unitZ = {
        x: unitX.y * unitY.z - unitX.z * unitY.y,
        y: unitX.z * unitY.x - unitX.x * unitY.z,
        z: unitX.x * unitY.y - unitX.y * unitY.x
    };
    const matrix = [
        unitX.x, unitY.x, unitZ.x,
        unitX.y, unitY.y, unitZ.y,
        unitX.z, unitY.z, unitZ.z
    ];
    const trace = matrix[0] + matrix[4] + matrix[8];
    let result;
    if (trace > 0) {
        const scale = Math.sqrt(trace + 1) * 2;
        result = {
            x: (matrix[7] - matrix[5]) / scale,
            y: (matrix[2] - matrix[6]) / scale,
            z: (matrix[3] - matrix[1]) / scale,
            w: scale * 0.25
        };
    } else if (matrix[0] > matrix[4] && matrix[0] > matrix[8]) {
        const scale = Math.sqrt(1 + matrix[0] - matrix[4] - matrix[8]) * 2;
        result = {
            x: scale * 0.25,
            y: (matrix[1] + matrix[3]) / scale,
            z: (matrix[2] + matrix[6]) / scale,
            w: (matrix[7] - matrix[5]) / scale
        };
    } else if (matrix[4] > matrix[8]) {
        const scale = Math.sqrt(1 + matrix[4] - matrix[0] - matrix[8]) * 2;
        result = {
            x: (matrix[1] + matrix[3]) / scale,
            y: scale * 0.25,
            z: (matrix[5] + matrix[7]) / scale,
            w: (matrix[2] - matrix[6]) / scale
        };
    } else {
        const scale = Math.sqrt(1 + matrix[8] - matrix[0] - matrix[4]) * 2;
        result = {
            x: (matrix[2] + matrix[6]) / scale,
            y: (matrix[5] + matrix[7]) / scale,
            z: scale * 0.25,
            w: (matrix[3] - matrix[1]) / scale
        };
    }
    const length = Math.hypot(result.x, result.y, result.z, result.w);
    return {
        x: result.x / length,
        y: result.y / length,
        z: result.z / length,
        w: result.w / length
    };
}

function createHingeJoint(world, options) {
    const anchorA = localPoint(options.bodyA, options.position);
    const anchorB = localPoint(options.bodyB, options.position);
    const axisA = localAxis(options.bodyA, options.axis);
    const axisB = localAxis(options.bodyB, options.axis);
    const parameters = RAPIER.JointData.revoluteWithAxes(
        anchorA, anchorB, axisA, axisB);
    const joint = world.createImpulseJoint(
        parameters, options.bodyA, options.bodyB, true);
    const worldFrame = quaternionFromBasis(
        options.axis, options.referenceAxis);
    joint.setLocalFrame1(
        anchorA,
        quaternionMultiply(
            quaternionInverse(options.bodyA.rotation()), worldFrame));
    joint.setLocalFrame2(
        anchorB,
        quaternionMultiply(
            quaternionInverse(options.bodyB.rotation()), worldFrame));
    joint.setLimits(options.limitMin * DEG, options.limitMax * DEG);
    joint.setContactsEnabled(false);
    joint.configureMotorModel(RAPIER.MotorModel.ForceBased);
    return joint;
}

export function createArm(options) {
    const { app, world, specs, angles, materials } = options;
    const forward = RobotKinematics.forward(angles);
    const pivots = forward.frames.map(frame => toPlain(frame.position));
    const rotations = forward.frames.map(frame => kQuaternion(frame.rotation));
    const identity = point(0, 0, 0);
    identity.w = 1;
    const bodies = [];
    const visualEntities = [];
    const overlays = [];
    const axes = [];
    const links = {};
    const toolEnd = addVector(pivots[5],
        rotateKinematicLocal(
            new LeftHanded.Vector3(0, 0.22, 0), forward.frames[5].rotation));

    function add(name, type, dimensions, position, rotation, mass, material) {
        const record = createBody(app, world, {
            name, type,
            ...dimensions,
            position, rotation, mass, material,
            friction: type === 'box' && name === 'base' ? 0.8 : 0.6,
            group: GROUP.arm, mask: options.armMask ?? GROUP.world
        });
        links[name] = record;
        bodies.push(record);
        visualEntities.push(record.mesh);
        return record;
    }

    links.base = add('base', 'box', {
        size: point(0.85, 0.30, 0.85)
    }, point(0, 0.15, 0), identity, 0, materials.base);
    links.turntable = add('rotating-base', 'cylinder', {
        radius: 0.28, height: 0.24
    }, point(0, 0.42, 0), rotations[0], 3, materials.j1);
    links.upper = add('upper-arm', 'box', {
        size: point(0.20, 1.20, 0.24)
    }, midpoint(forward.frames[1].position, forward.frames[1].rotation, 1.20),
    rotations[1], 2.2, materials.j2);
    links.fore = add('forearm', 'box', {
        size: point(0.16, 1.00, 0.20)
    }, midpoint(forward.frames[2].position, forward.frames[2].rotation, 1.00),
    rotations[2], 1.6, materials.j3);
    links.wristYaw = add('wrist-yaw-link', 'cylinder', {
        radius: 0.12, height: 0.28
    }, midpoint(forward.frames[3].position, forward.frames[3].rotation, 0.28),
    rotations[3], 0.9, materials.j4);
    links.wristPitch = add('wrist-pitch-link', 'box', {
        size: point(0.22, 0.24, 0.22)
    }, midpoint(forward.frames[4].position, forward.frames[4].rotation, 0.24),
    rotations[4], 0.7, materials.j5);
    links.wristRoll = add('wrist-roll-link', 'cylinder', {
        radius: 0.11, height: 0.22
    }, midpoint(forward.frames[5].position, forward.frames[5].rotation, 0.22),
    rotations[5], 0.5, materials.j6);
    links.tool = add('tool-flange', 'box', {
        size: point(0.30, 0.16, 0.25)
    }, addVector(toolEnd, rotateKinematicLocal(
        new LeftHanded.Vector3(0, 0.08, 0), forward.frames[5].rotation)),
    rotations[5], options.toolMass ?? 0.3, materials.tool);

    const parentNames = [
        'base', 'turntable', 'upper', 'fore', 'wristYaw', 'wristPitch'
    ];
    const childNames = [
        'turntable', 'upper', 'fore', 'wristYaw', 'wristPitch', 'wristRoll'
    ];
    const joints = [];
    const jointEntities = [];
    for (let index = 0; index < specs.length; index++) {
        const spec = specs[index];
        const parent = links[parentNames[index]];
        const child = links[childNames[index]];
        const parentRotation = index === 0
            ? new LeftHanded.Quaternion()
            : forward.frames[index - 1].rotation;
        const pivot = mirrorPoint(pivots[index]);
        const axis = mirrorAxis(axisInFrame(spec, parentRotation));
        const referenceLocal = spec.axis === 'y'
            ? point(1, 0, 0)
            : point(0, 1, 0);
        const referenceWorld = rotateVector(
            referenceLocal, parent.body.rotation());
        const hinge = createHingeJoint(world, {
            bodyA: parent.body,
            bodyB: child.body,
            position: pivot,
            axis,
            referenceAxis: referenceWorld,
            limitMin: spec.min - angles[index],
            limitMax: spec.max - angles[index]
        });
        const record = {
            spec,
            joint: hinge,
            parent,
            child,
            initial: angles[index],
            target: angles[index],
            targetRate: 0,
            command: angles[index],
            commandRate: 0,
            torque: spec.torque,
            pivot,
            localAxis: localAxis(parent.body, axis),
            anchorA: localPoint(child.body, pivot),
            anchorB: localPoint(parent.body, pivot),
            referenceAxis: referenceLocal
        };
        joints.push(record);
        jointEntities.push(record.joint);
        const axisEntity = createAxis(
            app, materials[spec.name.toLowerCase()],
            parent, pivot, axis);
        axes.push(axisEntity);
        visualEntities.push(axisEntity.entity);
    }
    const toolFixed = createFixedJoint(world, {
        bodyA: links.tool.body,
        bodyB: links.wristRoll.body,
        position: toolEnd,
        rotation: rotations[5],
        contactsEnabled: false
    });
    jointEntities.push(toolFixed);

    const overlayDefinitions = [
        [links.base, 'box', point(0.85, 0.30, 0.85)],
        [links.turntable, 'cylinder', point(0.56, 0.24, 0.56)],
        [links.upper, 'box', point(0.20, 1.20, 0.24)],
        [links.fore, 'box', point(0.16, 1.00, 0.20)],
        [links.wristYaw, 'cylinder', point(0.24, 0.28, 0.24)],
        [links.wristPitch, 'box', point(0.22, 0.24, 0.22)],
        [links.wristRoll, 'cylinder', point(0.22, 0.22, 0.22)],
        [links.tool, 'box', point(0.30, 0.16, 0.25)]
    ];
    for (const [body, type, scale] of overlayDefinitions) {
        const overlay = createOverlay(
            app, body, body.name + '-shape', type, scale, materials.shape);
        overlays.push(overlay);
        visualEntities.push(overlay.entity);
    }
    return {
        links,
        bodies,
        joints,
        jointEntities,
        axes,
        overlays,
        extraOverlays: [],
        extraRenderEntities: [],
        visualEntities,
        tool: links.tool,
        toolEnd: kVector(toolEnd)
    };
}

export function getJointAngle(joint) {
    return jointAngle(joint);
}

export function driveRobotMotors(robot, gain = 8, maximumSpeed = 2.5) {
    for (const joint of robot.joints) {
        const error = (joint.command - getJointAngle(joint)) * DEG;
        const velocity = clamp(
            joint.commandRate * DEG + gain * error,
            -maximumSpeed, maximumSpeed);
        joint.joint.configureMotorVelocity(velocity, 2000);
        joint.joint.setMotorMaxForce(joint.torque);
    }
}

export function syncArmVisuals(robot) {
    for (const record of robot.bodies) {
        if (record.mesh) setEntityPose(record.mesh, record.body);
    }
    for (const overlay of robot.overlays.concat(robot.extraOverlays)) {
        setEntityPose(overlay.entity, overlay.source.body);
    }
    for (const axis of robot.axes) {
        const pivot = addVector(
            axis.parent.body.translation(),
            rotateVector(axis.pivotLocal, axis.parent.body.rotation()));
        const direction = rotateVector(
            axis.axisLocal, axis.parent.body.rotation());
        syncEntity(axis.entity, pivot, alignFromY(direction));
    }
}

export function physicalToolPose(tool) {
    const offset = rotateKinematicLocal(
        new LeftHanded.Vector3(0, 0.08, 0), tool.getRotation());
    return {
        position: tool.getPosition().add(offset),
        rotation: tool.getRotation()
    };
}

export function quaternionAngle(a, b) {
    return 2 * Math.acos(clamp(
        Math.abs(LeftHanded.Quaternion.Dot(a, b)), 0, 1)) / DEG;
}

export function bodyBottom(record) {
    const rotation = record.body.rotation();
    const half = record.dimensions
        ? record.type === 'box'
            ? [
                record.dimensions.size.x * 0.5,
                record.dimensions.size.y * 0.5,
                record.dimensions.size.z * 0.5
            ]
            : [
                record.dimensions.radius,
                record.dimensions.height * 0.5,
                record.dimensions.radius
            ]
        : record.halfExtents;
    let extent = 0;
    for (const x of [-1, 1]) {
        for (const y of [-1, 1]) {
            for (const z of [-1, 1]) {
                const rotated = rotateVector({
                    x: x * half[0], y: y * half[1], z: z * half[2]
                }, rotation);
                extent = Math.max(extent, Math.abs(rotated.y));
            }
        }
    }
    return record.body.translation().y - extent;
}

export function formatVector(vector) {
    return [vector.x, vector.y, vector.z]
        .map(value => value.toFixed(2)).join(' / ') + ' m';
}

// Asks for the distance between the shapes themselves. The contacts of the
// world do not tell: Rapier reports them already up to 20 mm before two bodies
// touch, keeps them until they are some 50 mm apart, and gives no force for a
// shape of several parts.
export function collidersTouch(colliderA, colliderB) {
    const contact = colliderA.contactCollider(colliderB, TOUCH_DISTANCE);
    return contact !== null && contact.distance <= TOUCH_DISTANCE;
}

export function createFrame(app, materials, size, target = false) {
    const definitions = [
        ['x', materials.axisRed, point(size * 0.5, 0, 0),
            point(size, 0.012, 0.012)],
        ['y', materials.axisGreen, point(0, size * 0.5, 0),
            point(0.012, size, 0.012)],
        ['z', materials.axisBlue, point(0, 0, size * 0.5),
            point(0.012, 0.012, size)]
    ];
    const axes = definitions.map(([name, material, local, dimensions]) => {
        const entity = createMesh(app.engine, {
            type: 'box', size: dimensions, material
        });
        return { entity, local, name };
    });
    return { axes, target, entities: axes.map(axis => axis.entity) };
}

export function syncFrame(frame, position, rotation) {
    for (const axis of frame.axes) {
        setKinematicPose(axis.entity,
            addVector(position, rotateKinematicLocal(axis.local, rotation)),
            rotation);
    }
}

export function createTrail(app, material, count = 160) {
    const points = [];
    for (let index = 0; index < count; index++) {
        const entity = createMesh(app.engine, {
            type: 'sphere', radius: 0.018, material
        });
        entity.getSceneGraph().isVisible = false;
        points.push(entity);
    }
    return {
        points,
        index: 0,
        size: 0,
        visible: true,
        entities: points,
        add(position) {
            const pointEntity = points[this.index];
            const world = mirrorPoint(position);
            pointEntity.position = Rn.Vector3.fromCopy3(
                world.x, world.y, world.z);
            pointEntity.getSceneGraph().isVisible = this.visible;
            this.index = (this.index + 1) % points.length;
            this.size = Math.min(this.size + 1, points.length);
        },
        clear() {
            for (const pointEntity of points) {
                pointEntity.getSceneGraph().isVisible = false;
            }
            this.index = 0;
            this.size = 0;
        },
        setVisible(visible) {
            this.visible = visible;
            for (let index = 0; index < this.size; index++) {
                points[index].getSceneGraph().isVisible = visible;
            }
        }
    };
}

export function setVisible(records, visible) {
    for (const record of records) {
        record.entity.getSceneGraph().isVisible = visible;
    }
}

export function setCollisionGroups(record, group, mask) {
    record.collider.setCollisionGroups(packGroups(group, mask));
}

export function createCompoundBody(world, options) {
    const position = mirrorPoint(options.position);
    const bodyDesc = RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(position.x, position.y, position.z)
        .setRotation(options.rotation
            ? mirrorRotation(options.rotation) : { x: 0, y: 0, z: 0, w: 1 })
        .setLinearDamping(options.linearDamping ?? 0.06)
        .setAngularDamping(options.angularDamping ?? 0.3);
    const body = world.createRigidBody(bodyDesc);
    const colliderDesc = RAPIER.ColliderDesc.compound(
        options.shapes, options.positions, options.rotations);
    colliderDesc
        .setMass(options.mass)
        .setFriction(options.friction ?? 0.8)
        .setRestitution(options.restitution ?? 0);
    if (options.group !== undefined || options.mask !== undefined) {
        colliderDesc.setCollisionGroups(
            packGroups(options.group ?? 0xffff, options.mask ?? 0xffff));
    }
    const collider = world.createCollider(colliderDesc, body);
    return withBodyAccessors({
        body,
        collider,
        mass: options.mass,
        name: options.name,
        type: 'compound',
        halfExtents: options.halfExtents
    });
}

export function bodyMass(record) {
    return record.body.mass();
}

export function bodyVolumeEstimate(record) {
    if (record.type === 'compound') return 0;
    return bodyVolume(record.type, record.dimensions);
}

export { Rn, RAPIER, DEG, jointAnchorGap, RobotKinematics, LeftHanded };
