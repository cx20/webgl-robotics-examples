// The statics and the inertia of the arm, from the bodies of the arm model,
// without Babylon.js or Havok: the Jacobian of the tool point, the torques
// that hold the arm against gravity, and the mass matrix.
//
// Joint angles are in degrees, as everywhere in these samples. Torques are
// in N m and belong to angles in radians.
const ArmDynamics = (function () {
    const G = 9.81;

    function cross(a, b) {
        return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    }
    function dot(a, b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }
    function minus(a, b) {
        return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    }

    // The axis of each joint in the scene, and the point that it goes through.
    function axes(frames) {
        return frames.map(function (frame, i) {
            const r = frame.rotation;
            const axis = ArmModel.joints[i].axis === 'y' ? [r[1], r[4], r[7]] : [r[2], r[5], r[8]];
            return { axis: axis, point: frame.position };
        });
    }

    // The Jacobian of the tool point: six rows (the velocity of the tool
    // point, then its angular velocity) and a column for every joint, for
    // joint rates in rad/s.
    function jacobian(angles) {
        const fk = ArmModel.forward(angles);
        const joints = axes(fk.frames);
        const rows = [[], [], [], [], [], []];
        for (const joint of joints) {
            const linear = cross(joint.axis, minus(fk.tool, joint.point));
            for (let k = 0; k < 3; k++) {
                rows[k].push(linear[k]);
                rows[3 + k].push(joint.axis[k]);
            }
        }
        return rows;
    }

    // The torques that hold the arm still against gravity: for each joint,
    // the weight of every body beyond it times its lever.
    function gravity(angles) {
        const frames = ArmModel.forward(angles).frames;
        const joints = axes(frames);
        const boxes = ArmModel.boxes(angles);
        return joints.map(function (joint, i) {
            let torque = 0;
            boxes.forEach(function (box, b) {
                const body = ArmModel.bodies[b];
                if (body.frame >= i) {
                    // How fast the body rises when the joint turns.
                    torque += body.mass * G * cross(joint.axis, minus(box.center, joint.point))[1];
                }
            });
            return torque;
        });
    }

    // The moments of inertia of a body about its own axes, for its mass.
    function inertia(body) {
        const x = body.size[0] * body.size[0];
        const y = body.size[1] * body.size[1];
        const z = body.size[2] * body.size[2];
        return body.round
            ? [body.mass * (3 * x / 4 + y) / 12, body.mass * x / 8, body.mass * (3 * x / 4 + y) / 12]
            : [body.mass * (y + z) / 12, body.mass * (x + z) / 12, body.mass * (x + y) / 12];
    }

    // The mass matrix: the kinetic energy of the arm is half of rate * M *
    // rate, for joint rates in rad/s.
    function massMatrix(angles) {
        const frames = ArmModel.forward(angles).frames;
        const joints = axes(frames);
        const boxes = ArmModel.boxes(angles);
        const M = [0, 1, 2, 3, 4, 5].map(function () { return [0, 0, 0, 0, 0, 0]; });
        boxes.forEach(function (box, b) {
            const body = ArmModel.bodies[b];
            if (body.frame < 0) {
                return;
            }
            const own = inertia(body);
            const r = box.rotation;
            // For each joint that moves the body: how its centre moves, and
            // the joint axis in the frame of the body.
            const linear = [];
            const local = [];
            for (let i = 0; i <= body.frame; i++) {
                linear.push(cross(joints[i].axis, minus(box.center, joints[i].point)));
                const a = joints[i].axis;
                local.push([r[0] * a[0] + r[3] * a[1] + r[6] * a[2], r[1] * a[0] + r[4] * a[1] + r[7] * a[2],
                    r[2] * a[0] + r[5] * a[1] + r[8] * a[2]]);
            }
            for (let i = 0; i <= body.frame; i++) {
                for (let j = 0; j <= body.frame; j++) {
                    M[i][j] += body.mass * dot(linear[i], linear[j]) +
                        own[0] * local[i][0] * local[j][0] + own[1] * local[i][1] * local[j][1] +
                        own[2] * local[i][2] * local[j][2];
                }
            }
        });
        return M;
    }

    // Solves M x = b by elimination.
    function solve(matrix, vector) {
        const n = vector.length;
        const a = matrix.map(function (row, i) { return row.slice().concat([vector[i]]); });
        for (let column = 0; column < n; column++) {
            let pivot = column;
            for (let row = column + 1; row < n; row++) {
                if (Math.abs(a[row][column]) > Math.abs(a[pivot][column])) {
                    pivot = row;
                }
            }
            [a[column], a[pivot]] = [a[pivot], a[column]];
            const divisor = a[column][column];
            for (let k = column; k <= n; k++) {
                a[column][k] /= divisor;
            }
            for (let row = 0; row < n; row++) {
                if (row !== column) {
                    const factor = a[row][column];
                    for (let k = column; k <= n; k++) {
                        a[row][k] -= factor * a[column][k];
                    }
                }
            }
        }
        return a.map(function (row) { return row[n]; });
    }

    // The mass that a force on the tool point has to move, along a direction:
    // 1 / (u J M^-1 J^T u), with the rows of the Jacobian for the velocity.
    function effectiveMass(angles, direction) {
        const J = jacobian(angles);
        const jt = [0, 1, 2, 3, 4, 5].map(function (i) {
            return J[0][i] * direction[0] + J[1][i] * direction[1] + J[2][i] * direction[2];
        });
        const x = solve(massMatrix(angles), jt);
        return 1 / jt.reduce(function (sum, value, i) { return sum + value * x[i]; }, 0);
    }

    // The inertia of the tool: what a force and a torque on the tool point
    // have to move when the tool is to keep its place and its rotation in
    // every other direction, (J M^-1 J^T)^-1, a matrix of 6 x 6. Its first
    // three diagonal entries are masses (kg) along X, Y and Z, the last three
    // moments of inertia (kg m^2) about X, Y and Z.
    function toolInertia(angles) {
        const J = jacobian(angles);
        const M = massMatrix(angles);
        const columns = J.map(function (row) { return solve(M, row); });
        const mobility = J.map(function (row) {
            return columns.map(function (column) { return dot6(row, column); });
        });
        return [0, 1, 2, 3, 4, 5].map(function (k) {
            const unit = [0, 0, 0, 0, 0, 0];
            unit[k] = 1;
            return solve(mobility, unit);
        });
    }
    function dot6(a, b) {
        return a.reduce(function (sum, value, i) { return sum + value * b[i]; }, 0);
    }

    // The potential energy of the arm, for the tests.
    function potential(angles) {
        return ArmModel.boxes(angles).reduce(function (sum, box, b) {
            return sum + ArmModel.bodies[b].mass * G * box.center[1];
        }, 0);
    }

    return {
        G: G, cross: cross, dot: dot, jacobian: jacobian, gravity: gravity, inertia: inertia,
        massMatrix: massMatrix, solve: solve, effectiveMass: effectiveMass, toolInertia: toolInertia,
        potential: potential
    };
})();
