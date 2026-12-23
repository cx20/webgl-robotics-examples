// Kinematics of a URDF robot description: frames, joint motion and the pose of
// every link. Vectors are [x, y, z] and quaternions are [x, y, z, w], in URDF's
// right-handed frames with Z up. It does not depend on a renderer or physics engine.
const UrdfKinematics = (function () {
    function add(a, b) {
        return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
    }

    function subtract(a, b) {
        return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    }

    function scale(a, factor) {
        return [a[0] * factor, a[1] * factor, a[2] * factor];
    }

    function dot(a, b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    function cross(a, b) {
        return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    }

    function length(a) {
        return Math.sqrt(dot(a, a));
    }

    // Hamilton product: the rotation b, followed by the rotation a.
    function multiply(a, b) {
        return [
            a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
            a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
            a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
            a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]
        ];
    }

    function conjugate(q) {
        return [-q[0], -q[1], -q[2], q[3]];
    }

    function rotate(q, v) {
        const axis = [q[0], q[1], q[2]];
        const turn = scale(cross(axis, v), 2);
        return add(add(v, scale(turn, q[3])), cross(axis, turn));
    }

    // Right-hand rule: a positive angle turns counterclockwise when the axis
    // points at the viewer.
    function fromAxisAngle(axis, angle) {
        const sine = Math.sin(angle / 2);
        return [axis[0] * sine, axis[1] * sine, axis[2] * sine, Math.cos(angle / 2)];
    }

    // URDF's rpy is roll about X, then pitch about Y, then yaw about Z, all
    // about the fixed axes: R = Rz(yaw) Ry(pitch) Rx(roll).
    function fromRpy(rpy) {
        return multiply(fromAxisAngle([0, 0, 1], rpy[2]),
            multiply(fromAxisAngle([0, 1, 0], rpy[1]), fromAxisAngle([1, 0, 0], rpy[0])));
    }

    // Rotation matrix as rows. Its columns are the rotated X, Y and Z axes.
    function matrix(q) {
        const x = rotate(q, [1, 0, 0]);
        const y = rotate(q, [0, 1, 0]);
        const z = rotate(q, [0, 0, 1]);
        return [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]];
    }

    // Angle between two rotations (rad).
    function angleBetween(a, b) {
        const cosine = Math.abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]);
        return 2 * Math.acos(Math.min(1, cosine));
    }

    function identity() {
        return { position: [0, 0, 0], rotation: [0, 0, 0, 1] };
    }

    // A transform holds the pose of a frame in another frame. compose(a, b) is
    // the pose of b's frame when b is given in the frame of a.
    function compose(a, b) {
        return {
            position: add(a.position, rotate(a.rotation, b.position)),
            rotation: multiply(a.rotation, b.rotation)
        };
    }

    function inverse(transform) {
        const rotation = conjugate(transform.rotation);
        return { position: scale(rotate(rotation, transform.position), -1), rotation: rotation };
    }

    function apply(transform, point) {
        return add(transform.position, rotate(transform.rotation, point));
    }

    function fromOrigin(origin) {
        return { position: origin.xyz.slice(), rotation: fromRpy(origin.rpy) };
    }

    // Motion of a joint at `position`: rad for revolute and continuous joints,
    // m for prismatic joints. A fixed joint does not move.
    function motion(joint, position) {
        if (joint.type === 'revolute' || joint.type === 'continuous') {
            return { position: [0, 0, 0], rotation: fromAxisAngle(joint.axis, position) };
        }
        if (joint.type === 'prismatic') {
            return { position: scale(joint.axis, position), rotation: [0, 0, 0, 1] };
        }
        return identity();
    }

    // Pose of the child link of a joint in the frame of its parent link.
    function jointTransform(joint, position) {
        return compose(fromOrigin(joint.origin), motion(joint, position || 0));
    }

    // A joint can start at 0 when 0 is inside its range, and at the nearest
    // limit otherwise.
    function restPosition(joint) {
        if (joint.type !== 'revolute' && joint.type !== 'prismatic') {
            return 0;
        }
        return Math.min(Math.max(0, joint.limit.lower), joint.limit.upper);
    }

    // Position that <mimic> asks of a joint while the joint it follows is at
    // `source`: multiplier x source + offset, inside the range of the joint.
    function mimicPosition(joint, source) {
        const position = joint.mimic.multiplier * source + joint.mimic.offset;
        return joint.type === 'continuous' ? position
            : Math.min(Math.max(position, joint.limit.lower), joint.limit.upper);
    }

    // Start position of every movable joint, by name. A mimic joint starts
    // where the joint that it follows puts it.
    function restPositions(robot) {
        const positions = {};
        const place = function (joint) {
            if (positions[joint.name] === undefined) {
                positions[joint.name] = joint.mimic
                    ? mimicPosition(joint, place(robot.jointByName[joint.mimic.joint])) : restPosition(joint);
            }
            return positions[joint.name];
        };
        robot.joints.filter(function (joint) { return joint.type !== 'fixed'; }).forEach(place);
        return positions;
    }

    // Pose of every link in the frame of the root link. `positions` maps joint
    // names to joint positions; a joint that is not listed is at 0.
    function forward(robot, positions) {
        const poses = {};
        poses[robot.root] = identity();
        for (const joint of robot.order) {
            const position = positions && positions[joint.name] !== undefined ? positions[joint.name] : 0;
            poses[joint.child] = compose(poses[joint.parent], jointTransform(joint, position));
        }
        return poses;
    }

    // A left-handed frame with Y up is useful for some shared controllers.
    // Swapping Y and Z maps the URDF frame onto it. The swap is a mirror image, so a rotation keeps its
    // axis and reverses its sense: the vector part of a quaternion is swapped
    // and negated.
    const leftHandedYUp = {
        point: function (v) {
            return [v[0], v[2], v[1]];
        },
        rotation: function (q) {
            return [-q[0], -q[2], -q[1], q[3]];
        },
        // Axis about which a positive left-handed rotation is the positive
        // URDF rotation about `axis`.
        rotationAxis: function (axis) {
            return [-axis[0], -axis[2], -axis[1]];
        },
        // A symmetric tensor, such as an inertia: rows and columns swap.
        tensor: function (m) {
            return [
                [m[0][0], m[0][2], m[0][1]],
                [m[2][0], m[2][2], m[2][1]],
                [m[1][0], m[1][2], m[1][1]]
            ];
        }
    };

    return Object.freeze({
        add: add,
        subtract: subtract,
        scale: scale,
        dot: dot,
        cross: cross,
        length: length,
        multiply: multiply,
        conjugate: conjugate,
        rotate: rotate,
        fromAxisAngle: fromAxisAngle,
        fromRpy: fromRpy,
        matrix: matrix,
        angleBetween: angleBetween,
        identity: identity,
        compose: compose,
        inverse: inverse,
        apply: apply,
        fromOrigin: fromOrigin,
        motion: motion,
        jointTransform: jointTransform,
        restPosition: restPosition,
        mimicPosition: mimicPosition,
        restPositions: restPositions,
        forward: forward,
        leftHandedYUp: leftHandedYUp
    });
})();
