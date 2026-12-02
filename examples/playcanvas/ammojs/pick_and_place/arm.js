import * as pc from 'playcanvas';
import {
    alignFromY, createBoxBody, createCylinderBody, createFixed, createHinge,
    createShapeOverlay
} from '../ammo-common.js?v=20261202b';
import { DEG, LeftHanded, RobotKinematics, rotateVector } from './kinematics.js';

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

// The kinematics, the task and the numbers in the GUI keep the left-handed
// frame of the Babylon.js sample. PlayCanvas is right-handed, so Z is mirrored
// where they meet the scene, and a turn about a left-handed axis is the same
// turn about the negated, mirrored axis.
export function toPcVector(value) {
    return new pc.Vec3(value.x, value.y, -value.z);
}

export function toPcQuaternion(value) {
    return new pc.Quat(-value.x, -value.y, value.z, value.w);
}

export function toPcAxis(value) {
    return new pc.Vec3(-value.x, -value.y, value.z);
}

export function fromPcVector(value) {
    return new LeftHanded.Vector3(value.x, value.y, -value.z);
}

export function fromPcQuaternion(value) {
    return new LeftHanded.Quaternion(-value.x, -value.y, value.z, value.w);
}

export function positionFromPose(pose) {
    return { position: fromPcVector(pose.position), rotation: fromPcQuaternion(pose.rotation) };
}

export function setFilter(entity, group, mask) {
    entity.rigidbody.group = group;
    entity.rigidbody.mask = mask;
}

function midpoint(start, rotation, length) {
    return toPcVector(start).add(toPcVector(rotateVector(
        new LeftHanded.Vector3(0, length / 2, 0), rotation)));
}

export function alignX(direction) {
    const axis = direction.clone().normalize();
    const source = new pc.Vec3(1, 0, 0);
    const cross = new pc.Vec3().cross(source, axis);
    if (cross.lengthSq() < 1e-8) {
        return axis.x > 0
            ? new pc.Quat()
            : new pc.Quat().setFromAxisAngle(new pc.Vec3(0, 1, 0), 180);
    }
    cross.normalize();
    return new pc.Quat().setFromAxisAngle(cross, Math.acos(
        clamp(source.dot(axis), -1, 1)) / DEG);
}

export function createBox(root, name, size, position, rotation, mass, options = {}) {
    return createBoxBody(options.app, root, {
        name,
        size: size,
        position: position,
        rotation: rotation,
        mass: mass,
        material: options.material,
        friction: options.friction ?? 0.6,
        restitution: options.restitution ?? 0,
        linearDamping: options.linearDamping ?? 0.08,
        angularDamping: options.angularDamping ?? 0.25
    });
}

export function createCylinder(root, name, radius, height, position, rotation, mass, options = {}) {
    return createCylinderBody(options.app, root, {
        name,
        radius,
        height,
        position,
        rotation,
        mass,
        material: options.material,
        friction: options.friction ?? 0.6,
        restitution: options.restitution ?? 0,
        linearDamping: options.linearDamping ?? 0.08,
        angularDamping: options.angularDamping ?? 0.25
    });
}

export function createSlider(root, options) {
    const entity = new pc.Entity(options.name);
    entity.setPosition(options.position);
    entity.setRotation(options.rotation);
    root.addChild(entity);
    entity.addComponent('joint', {
        type: pc.JOINTTYPE_SLIDER,
        entityA: options.entityA,
        entityB: options.entityB,
        enableCollision: false,
        enableLimits: true,
        limits: new pc.Vec2(options.limitMin, options.limitMax),
        motorSpeed: 0,
        maxMotorForce: options.maxMotorForce
    });
    return entity;
}

function axisInFrame(spec, frameRotation) {
    return toPcAxis(rotateVector(
        spec.axis === 'y' ? new LeftHanded.Vector3(0, 1, 0) : new LeftHanded.Vector3(0, 0, 1),
        frameRotation));
}

export function createArm(options) {
    const root = options.root;
    const fk = RobotKinematics.forward(options.angles);
    const pivots = fk.frames.map(frame => toPcVector(frame.position));
    const rotations = fk.frames.map(frame => toPcQuaternion(frame.rotation));
    const toolEnd = pivots[5].clone().add(toPcVector(rotateVector(
        new LeftHanded.Vector3(0, 0.22, 0), fk.frames[5].rotation)));
    const bodies = [];
    const links = {};
    const materials = options.materials;

    links.base = createBox(root, 'base', new pc.Vec3(0.85, 0.30, 0.85),
        new pc.Vec3(0, 0.15, 0), new pc.Quat(), 0,
        { app: options.app, material: materials.base, friction: 0.8 });
    links.turntable = createCylinder(root, 'rotating-base', 0.28, 0.24,
        new pc.Vec3(0, 0.42, 0), rotations[0], 3,
        { app: options.app, material: materials.j1 });
    links.upper = createBox(root, 'upper-arm', new pc.Vec3(0.20, 1.20, 0.24),
        midpoint(fk.frames[1].position, fk.frames[1].rotation, 1.20), rotations[1], 2.2,
        { app: options.app, material: materials.j2 });
    links.fore = createBox(root, 'forearm', new pc.Vec3(0.16, 1.00, 0.20),
        midpoint(fk.frames[2].position, fk.frames[2].rotation, 1.00), rotations[2], 1.6,
        { app: options.app, material: materials.j3 });
    links.wristYaw = createCylinder(root, 'wrist-yaw-link', 0.12, 0.28,
        midpoint(fk.frames[3].position, fk.frames[3].rotation, 0.28), rotations[3], 0.9,
        { app: options.app, material: materials.j4 });
    links.wristPitch = createBox(root, 'wrist-pitch-link', new pc.Vec3(0.22, 0.24, 0.22),
        midpoint(fk.frames[4].position, fk.frames[4].rotation, 0.24), rotations[4], 0.7,
        { app: options.app, material: materials.j5 });
    links.wristRoll = createCylinder(root, 'wrist-roll-link', 0.11, 0.22,
        midpoint(fk.frames[5].position, fk.frames[5].rotation, 0.22), rotations[5], 0.5,
        { app: options.app, material: materials.j6 });
    const toolPointOffset = toPcVector(rotateVector(
        new LeftHanded.Vector3(0, 0.08, 0), fk.frames[5].rotation));
    links.tool = createBox(root, 'tool-flange', new pc.Vec3(0.30, 0.16, 0.25),
        toolEnd.clone().add(toolPointOffset), rotations[5], options.toolMass ?? 0.3,
        { app: options.app, material: materials.tool });
    Object.values(links).forEach(body => bodies.push(body));

    const childNames = ['turntable', 'upper', 'fore', 'wristYaw', 'wristPitch', 'wristRoll'];
    const parentNames = ['base', 'turntable', 'upper', 'fore', 'wristYaw', 'wristPitch'];
    const joints = [];
    const jointEntities = [];
    const axes = [];
    for (let index = 0; index < options.specs.length; index++) {
        const spec = options.specs[index];
        const parent = links[parentNames[index]];
        const child = links[childNames[index]];
        const parentFrameRotation = index === 0 ? LeftHanded.Quaternion.Identity() : fk.frames[index - 1].rotation;
        const axis = axisInFrame(spec, parentFrameRotation);
        const jointEntity = createHinge(root, {
            name: spec.name + '-hinge',
            position: pivots[index],
            rotation: alignX(axis),
            entityA: child,
            entityB: parent,
            limitMin: spec.min - options.angles[index],
            limitMax: spec.max - options.angles[index],
            maxMotorForce: spec.torque
        });
        jointEntities.push(jointEntity);
        const record = {
            spec,
            entity: jointEntity,
            parent,
            child,
            initial: options.angles[index],
            target: options.angles[index],
            targetRate: 0,
            command: options.angles[index],
            commandRate: 0,
            torque: spec.torque,
            anchorA: fromWorldPoint(child, pivots[index]),
            anchorB: fromWorldPoint(parent, pivots[index]),
            pivotLocal: fromWorldPoint(parent, pivots[index]),
            axisLocal: parent.getRotation().clone().invert().transformVector(axis),
            axis: axis
        };
        joints.push(record);
        const marker = new pc.Entity(spec.name + '-axis');
        marker.addComponent('render', { type: 'cylinder', material: materials[spec.name.toLowerCase()] });
        marker.setLocalScale(0.014, 0.82, 0.014);
        root.addChild(marker);
        axes.push({ entity: marker, record });
    }
    const toolFixed = createFixed(root, {
        name: 'tool-fixed',
        position: toolEnd,
        rotation: rotations[5],
        entityA: links.tool,
        entityB: links.wristRoll
    });
    jointEntities.push(toolFixed);

    const overlays = [];
    const overlayDefinitions = [
        [links.base, 'box', new pc.Vec3(0.85, 0.30, 0.85)],
        [links.turntable, 'cylinder', new pc.Vec3(0.56, 0.24, 0.56)],
        [links.upper, 'box', new pc.Vec3(0.20, 1.20, 0.24)],
        [links.fore, 'box', new pc.Vec3(0.16, 1.00, 0.20)],
        [links.wristYaw, 'cylinder', new pc.Vec3(0.24, 0.28, 0.24)],
        [links.wristPitch, 'box', new pc.Vec3(0.22, 0.24, 0.22)],
        [links.wristRoll, 'cylinder', new pc.Vec3(0.22, 0.22, 0.22)],
        [links.tool, 'box', new pc.Vec3(0.30, 0.16, 0.25)]
    ];
    for (const [body, type, scale] of overlayDefinitions) {
        const overlay = createShapeOverlay(options.app, root, {
            name: body.name + '-shape', type, scale, material: materials.shape
        });
        overlays.push({ entity: overlay, source: body });
    }

    if (options.filter) {
        for (const [name, body] of Object.entries(links)) options.filter(name, body);
    }
    return {
        root,
        links,
        joints,
        jointEntities,
        axes,
        overlays,
        bodies,
        tool: links.tool,
        toolEnd
    };
}

function fromWorldPoint(body, point) {
    return body.getRotation().clone().invert().transformVector(point.clone().sub(body.getPosition()));
}

export function getJointAngle(joint) {
    const constraint = joint.entity.joint.constraint;
    if (!constraint || typeof constraint.getHingeAngle !== 'function') return joint.command;
    return joint.initial + constraint.getHingeAngle() / DEG;
}

export function syncArmVisuals(robot) {
    for (const overlay of robot.overlays) {
        overlay.entity.setPosition(overlay.source.getPosition());
        overlay.entity.setRotation(overlay.source.getRotation());
    }
    for (const axis of robot.axes) {
        const record = axis.record;
        axis.entity.setPosition(record.parent.getPosition().clone().add(
            record.parent.getRotation().transformVector(record.pivotLocal)));
        axis.entity.setRotation(alignFromY(
            record.parent.getRotation().transformVector(record.axisLocal)));
    }
}

export function physicalToolPose(tool) {
    const offset = tool.getRotation().transformVector(new pc.Vec3(0, 0.08, 0));
    return {
        position: fromPcVector(tool.getPosition().clone().add(offset)),
        rotation: fromPcQuaternion(tool.getRotation())
    };
}

export function quaternionAngle(a, b) {
    return 2 * Math.acos(clamp(Math.abs(LeftHanded.Quaternion.Dot(a, b)), 0, 1)) / DEG;
}

export function formatVector(vector) {
    return [vector.x, vector.y, vector.z].map(value => value.toFixed(2)).join(' / ') + ' m';
}

export function bodyBottom(body) {
    const collision = body.collision;
    const position = body.getPosition();
    const rotation = body.getRotation();
    let half = null;
    if (collision.type === 'box') {
        const size = collision.halfExtents;
        half = [size.x, size.y, size.z];
    } else if (collision.type === 'cylinder') {
        half = [collision.radius, collision.height / 2, collision.radius];
    } else {
        half = [body.getLocalScale().x / 2, body.getLocalScale().y / 2, body.getLocalScale().z / 2];
    }
    let extent = 0;
    const corners = [
        [-1, -1, -1], [-1, -1, 1], [-1, 1, -1], [-1, 1, 1],
        [1, -1, -1], [1, -1, 1], [1, 1, -1], [1, 1, 1]
    ];
    for (const corner of corners) {
        const point = new pc.Vec3(corner[0] * half[0], corner[1] * half[1], corner[2] * half[2]);
        extent = Math.max(extent, Math.abs(rotation.transformVector(point).y));
    }
    return position.y - extent;
}

// The frame of a pose given with toPcQuaternion. Its blue line points to -Z,
// so it shows the left-handed Z axis of the Babylon.js sample.
export function createFrame(root, materials, name, size, target = false) {
    const group = new pc.Entity(name);
    const definitions = [
        ['x', materials.axisRed, new pc.Vec3(size / 2, 0, 0), new pc.Vec3(size, 0.012, 0.012)],
        ['y', materials.axisGreen, new pc.Vec3(0, size / 2, 0), new pc.Vec3(0.012, size, 0.012)],
        ['z', materials.axisBlue, new pc.Vec3(0, 0, -size / 2), new pc.Vec3(0.012, 0.012, size)]
    ];
    const axes = [];
    for (const [key, mat, position, scale] of definitions) {
        const axis = new pc.Entity(name + '-' + key);
        axis.addComponent('render', { type: 'box', material: mat });
        axis.setLocalPosition(position);
        axis.setLocalScale(scale);
        group.addChild(axis);
        axes.push(axis);
    }
    root.addChild(group);
    return { entity: group, axes, target };
}

export function createTrail(root, material, count = 160) {
    const group = new pc.Entity('tool-trail');
    root.addChild(group);
    const points = [];
    for (let index = 0; index < count; index++) {
        const point = new pc.Entity('trail-point-' + index);
        point.addComponent('render', { type: 'sphere', material });
        point.setLocalScale(0.018, 0.018, 0.018);
        point.enabled = false;
        group.addChild(point);
        points.push(point);
    }
    return {
        group, points, index: 0, size: 0,
        add(position) {
            const point = points[this.index];
            point.setPosition(position);
            point.enabled = true;
            this.index = (this.index + 1) % points.length;
            this.size = Math.min(this.size + 1, points.length);
        },
        clear() {
            points.forEach(point => { point.enabled = false; });
            this.index = 0;
            this.size = 0;
        },
        setVisible(visible) { group.enabled = visible; }
    };
}

export function setArmTorques(robot) {
    for (const joint of robot.joints) joint.entity.joint.maxMotorForce = joint.torque;
}

export function driveRobotMotors(robot, jointGain = 6, maximumSpeed = 2.5) {
    for (const joint of robot.joints) {
        const error = (joint.command - getJointAngle(joint)) * DEG;
        joint.entity.joint.motorSpeed = clamp(
            joint.commandRate * DEG + jointGain * error, -maximumSpeed, maximumSpeed) / DEG;
        joint.entity.joint.maxMotorForce = joint.torque;
    }
}

export function jointAnchorGap(joint) {
    const native = joint.entity.joint;
    if (!native.constraint) return 0;
    const a = joint.child.getPosition().clone().add(
        joint.child.getRotation().transformVector(joint.anchorA));
    const b = joint.parent.getPosition().clone().add(
        joint.parent.getRotation().transformVector(joint.anchorB));
    return a.distance(b);
}
