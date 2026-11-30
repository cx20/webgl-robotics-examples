// Turns a URDF robot description into rigid bodies. Links that are joined by
// fixed joints move as one, so they become one body with a combined mass,
// centre of mass and inertia. Everything is in URDF's right-handed frames with
// Z up. It does not depend on a rendering or physics engine.
const UrdfBodies = (function () {
    const K = UrdfKinematics;

    function zero() {
        return [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
    }

    function product(a, b) {
        const result = zero();
        for (let row = 0; row < 3; row++) {
            for (let column = 0; column < 3; column++) {
                for (let k = 0; k < 3; k++) {
                    result[row][column] += a[row][k] * b[k][column];
                }
            }
        }
        return result;
    }

    function transpose(a) {
        return [[a[0][0], a[1][0], a[2][0]], [a[0][1], a[1][1], a[2][1]], [a[0][2], a[1][2], a[2][2]]];
    }

    // A tensor given in a frame with the rotation q, seen from outside: R I R^T.
    function rotateTensor(tensor, q) {
        const r = K.matrix(q);
        return product(r, product(tensor, transpose(r)));
    }

    function inertiaMatrix(inertia) {
        return [
            [inertia.ixx, inertia.ixy, inertia.ixz],
            [inertia.ixy, inertia.iyy, inertia.iyz],
            [inertia.ixz, inertia.iyz, inertia.izz]
        ];
    }

    // Principal moments and axes of a symmetric 3x3 tensor, by Jacobi
    // rotations. `rotation` turns the principal axes into the frame of the
    // tensor: tensor = R diag(moments) R^T.
    function principalAxes(tensor) {
        const a = tensor.map(function (row) { return row.slice(); });
        const v = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
        const size = Math.abs(a[0][0]) + Math.abs(a[1][1]) + Math.abs(a[2][2]);
        for (let sweep = 0; sweep < 50; sweep++) {
            if (Math.abs(a[0][1]) + Math.abs(a[0][2]) + Math.abs(a[1][2]) <= 1e-15 * size) {
                break;
            }
            for (const pair of [[0, 1], [0, 2], [1, 2]]) {
                const p = pair[0];
                const q = pair[1];
                if (Math.abs(a[p][q]) <= 1e-300) {
                    continue;
                }
                const theta = (a[q][q] - a[p][p]) / (2 * a[p][q]);
                const tangent = (theta < 0 ? -1 : 1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
                const cosine = 1 / Math.sqrt(tangent * tangent + 1);
                const sine = tangent * cosine;
                for (let k = 0; k < 3; k++) {
                    const kp = a[k][p];
                    const kq = a[k][q];
                    a[k][p] = cosine * kp - sine * kq;
                    a[k][q] = sine * kp + cosine * kq;
                }
                for (let k = 0; k < 3; k++) {
                    const pk = a[p][k];
                    const qk = a[q][k];
                    a[p][k] = cosine * pk - sine * qk;
                    a[q][k] = sine * pk + cosine * qk;
                }
                for (let k = 0; k < 3; k++) {
                    const kp = v[k][p];
                    const kq = v[k][q];
                    v[k][p] = cosine * kp - sine * kq;
                    v[k][q] = sine * kp + cosine * kq;
                }
            }
        }
        // The axes must form a right-handed set to be a rotation.
        const x = [v[0][0], v[1][0], v[2][0]];
        const y = [v[0][1], v[1][1], v[2][1]];
        const z = [v[0][2], v[1][2], v[2][2]];
        if (K.dot(K.cross(x, y), z) < 0) {
            for (let k = 0; k < 3; k++) {
                v[k][2] = -v[k][2];
            }
        }
        return { moments: [a[0][0], a[1][1], a[2][2]], rotation: quaternionFromMatrix(v) };
    }

    function quaternionFromMatrix(m) {
        const trace = m[0][0] + m[1][1] + m[2][2];
        let q;
        if (trace > 0) {
            const s = 2 * Math.sqrt(trace + 1);
            q = [(m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s, s / 4];
        } else if (m[0][0] > m[1][1] && m[0][0] > m[2][2]) {
            const s = 2 * Math.sqrt(1 + m[0][0] - m[1][1] - m[2][2]);
            q = [s / 4, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s, (m[2][1] - m[1][2]) / s];
        } else if (m[1][1] > m[2][2]) {
            const s = 2 * Math.sqrt(1 + m[1][1] - m[0][0] - m[2][2]);
            q = [(m[0][1] + m[1][0]) / s, s / 4, (m[1][2] + m[2][1]) / s, (m[0][2] - m[2][0]) / s];
        } else {
            const s = 2 * Math.sqrt(1 + m[2][2] - m[0][0] - m[1][1]);
            q = [(m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, s / 4, (m[1][0] - m[0][1]) / s];
        }
        const norm = Math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
        return q.map(function (value) { return value / norm; });
    }

    function volume(geometry) {
        if (geometry.type === 'box') {
            return geometry.size[0] * geometry.size[1] * geometry.size[2];
        }
        if (geometry.type === 'cylinder') {
            return Math.PI * geometry.radius * geometry.radius * geometry.length;
        }
        return 4 / 3 * Math.PI * Math.pow(geometry.radius, 3);
    }

    // Mass, centre of mass and inertia about it of the links of one body, in
    // the frame of the body.
    function combineMass(robot, members) {
        let mass = 0;
        let weighted = [0, 0, 0];
        const parts = [];
        for (const member of members) {
            const inertial = robot.linkByName[member.name].inertial;
            if (!inertial) {
                continue;
            }
            const frame = K.compose(member.transform, K.fromOrigin(inertial.origin));
            parts.push({ mass: inertial.mass, centre: frame.position,
                tensor: rotateTensor(inertiaMatrix(inertial.inertia), frame.rotation) });
            mass += inertial.mass;
            weighted = K.add(weighted, K.scale(frame.position, inertial.mass));
        }
        if (mass === 0) {
            return { mass: 0, centerOfMass: [0, 0, 0], inertia: zero() };
        }
        const centre = K.scale(weighted, 1 / mass);
        const inertia = zero();
        for (const part of parts) {
            // Parallel axis theorem: m (|d|^2 E - d d^T).
            const d = K.subtract(part.centre, centre);
            const square = K.dot(d, d);
            for (let row = 0; row < 3; row++) {
                for (let column = 0; column < 3; column++) {
                    inertia[row][column] += part.tensor[row][column] +
                        part.mass * ((row === column ? square : 0) - d[row] * d[column]);
                }
            }
        }
        return { mass: mass, centerOfMass: centre, inertia: inertia };
    }

    // Rigid bodies and the joints between them.
    //   bodies[i]: name of its first link, its links with their pose in the
    //     body frame, mass properties, visual and collision shapes, and
    //     whether it is fixed to the world.
    //   joints[i]: a movable joint with its parent and child body and the
    //     pose of the joint frame in the parent body. The frame of the child
    //     body is the joint frame after the joint motion.
    // The first body holds the root link. It is fixed when the root link is
    // called "world", when it has no mass, or when options.fixedBase is set.
    function build(robot, options) {
        const bodies = [];
        const joints = [];
        const linkBody = {};
        const pending = [];
        const children = {};
        for (const joint of robot.order) {
            (children[joint.parent] = children[joint.parent] || []).push(joint);
        }

        function attach(body, name, transform) {
            body.links.push({ name: name, transform: transform });
            linkBody[name] = { body: body.index, transform: transform };
            for (const joint of children[name] || []) {
                const frame = K.compose(transform, K.fromOrigin(joint.origin));
                if (joint.type === 'fixed') {
                    attach(body, joint.child, frame);
                } else {
                    pending.push({ joint: joint, parentBody: body.index, frame: frame });
                }
            }
        }

        function start(name) {
            const body = { index: bodies.length, name: name, links: [], visuals: [], collisions: [] };
            bodies.push(body);
            attach(body, name, K.identity());
            return body;
        }

        start(robot.root);
        while (pending.length) {
            const next = pending.shift();
            const child = start(next.joint.child);
            joints.push({ name: next.joint.name, joint: next.joint, parentBody: next.parentBody,
                childBody: child.index, frame: next.frame });
        }

        let totalMass = 0;
        for (const body of bodies) {
            Object.assign(body, combineMass(robot, body.links));
            totalMass += body.mass;
            for (const member of body.links) {
                const link = robot.linkByName[member.name];
                for (const visual of link.visuals) {
                    body.visuals.push({ link: link.name, geometry: visual.geometry, color: visual.color,
                        transform: K.compose(member.transform, K.fromOrigin(visual.origin)) });
                }
                for (const collision of link.collisions) {
                    body.collisions.push({ link: link.name, geometry: collision.geometry, friction: link.friction,
                        transform: K.compose(member.transform, K.fromOrigin(collision.origin)) });
                }
            }
            body.fixed = false;
        }
        const root = bodies[0];
        root.fixed = robot.root === 'world' || root.mass === 0 || Boolean(options && options.fixedBase);
        return { bodies: bodies, joints: joints, linkBody: linkBody, totalMass: totalMass };
    }

    // Half size of the axis-aligned box around a shape with the given rotation.
    function halfExtents(geometry, rotation) {
        const m = K.matrix(rotation);
        return [0, 1, 2].map(function (k) {
            if (geometry.type === 'box') {
                return (Math.abs(m[k][0]) * geometry.size[0] + Math.abs(m[k][1]) * geometry.size[1] +
                    Math.abs(m[k][2]) * geometry.size[2]) / 2;
            }
            if (geometry.type === 'cylinder') {
                // The cylinder axis is the rotated Z axis.
                const along = m[k][2];
                return Math.abs(along) * geometry.length / 2 +
                    geometry.radius * Math.sqrt(Math.max(0, 1 - along * along));
            }
            return geometry.radius;
        });
    }

    // Axis-aligned box around all shapes of the robot for the given link
    // poses (from UrdfKinematics.forward), in the frame of the root link.
    // `collisionsOnly` leaves out the visual shapes.
    function bounds(model, poses, collisionsOnly) {
        const min = [Infinity, Infinity, Infinity];
        const max = [-Infinity, -Infinity, -Infinity];
        for (const body of model.bodies) {
            const shapes = collisionsOnly ? body.collisions : body.collisions.concat(body.visuals);
            for (const shape of shapes) {
                const pose = K.compose(poses[body.name], shape.transform);
                const half = halfExtents(shape.geometry, pose.rotation);
                for (let k = 0; k < 3; k++) {
                    min[k] = Math.min(min[k], pose.position[k] - half[k]);
                    max[k] = Math.max(max[k], pose.position[k] + half[k]);
                }
            }
        }
        return Number.isFinite(min[0]) ? { min: min, max: max } : null;
    }

    return Object.freeze({
        build: build,
        bounds: bounds,
        principalAxes: principalAxes,
        rotateTensor: rotateTensor,
        inertiaMatrix: inertiaMatrix,
        volume: volume
    });
})();
