// Kinematics of a Stewart platform: a plate on six legs that change their
// length. Lengths are in m, angles in degrees and forces in N. X points
// forward, Y up and Z to the side; a pose is { position: [x, y, z], rotation:
// [x, y, z, w] }, the frame of the plate in the frame of the base. It does not
// depend on Babylon.js or Havok.
const StewartKinematics = (function () {
    const DEG = Math.PI / 180;

    // The joints of the base lie on a circle in pairs about 0, 120 and 240
    // deg, and those of the plate in pairs about 60, 180 and 300 deg. A leg
    // joins a joint of the base to the nearest one of the plate. `spread` is
    // the angle from the middle of a pair to its joints.
    const geometry = {
        baseRadius: 0.55, baseSpread: 10,
        plateRadius: 0.35, plateSpread: 12,
        // Height of the plate over the base at home, and the lengths that a
        // leg can have.
        homeHeight: 0.70,
        minLength: 0.64, maxLength: 0.92
    };

    function ring(radius, angles) {
        return angles.map(function (angle) {
            return [radius * Math.cos(angle * DEG), 0, radius * Math.sin(angle * DEG)];
        });
    }
    const b = geometry.baseSpread;
    const p = geometry.plateSpread;
    const base = ring(geometry.baseRadius, [b, 120 - b, 120 + b, 240 - b, 240 + b, 360 - b]);
    const plate = ring(geometry.plateRadius, [60 - p, 60 + p, 180 - p, 180 + p, 300 - p, 300 + p]);

    function add(a, c, scale) {
        return [a[0] + c[0] * scale, a[1] + c[1] * scale, a[2] + c[2] * scale];
    }

    function dot(a, c) {
        return a[0] * c[0] + a[1] * c[1] + a[2] * c[2];
    }

    function cross(a, c) {
        return [a[1] * c[2] - a[2] * c[1], a[2] * c[0] - a[0] * c[2], a[0] * c[1] - a[1] * c[0]];
    }

    function multiply(a, c) {
        return [
            a[3] * c[0] + a[0] * c[3] + a[1] * c[2] - a[2] * c[1],
            a[3] * c[1] - a[0] * c[2] + a[1] * c[3] + a[2] * c[0],
            a[3] * c[2] + a[0] * c[1] - a[1] * c[0] + a[2] * c[3],
            a[3] * c[3] - a[0] * c[0] - a[1] * c[1] - a[2] * c[2]
        ];
    }

    // The vector v turned by the rotation q.
    function rotate(q, v) {
        const axis = [q[0], q[1], q[2]];
        const first = cross(axis, v);
        const second = cross(axis, first);
        return [v[0] + 2 * (q[3] * first[0] + second[0]), v[1] + 2 * (q[3] * first[1] + second[1]),
            v[2] + 2 * (q[3] * first[2] + second[2])];
    }

    function axisAngle(axis, degrees) {
        const half = degrees * DEG / 2;
        const sine = Math.sin(half);
        return [axis[0] * sine, axis[1] * sine, axis[2] * sine, Math.cos(half)];
    }

    // Roll about X, then pitch about Z, then yaw about Y. A positive roll
    // lowers the side of +Z, and a positive pitch lifts the side of +X.
    function fromEuler(roll, pitch, yaw) {
        return multiply(axisAngle([0, 1, 0], yaw), multiply(axisAngle([0, 0, 1], pitch), axisAngle([1, 0, 0], roll)));
    }

    function toEuler(q) {
        const x = rotate(q, [1, 0, 0]);
        const y = rotate(q, [0, 1, 0]);
        const z = rotate(q, [0, 0, 1]);
        return {
            roll: Math.atan2(-z[1], y[1]) / DEG,
            pitch: Math.asin(Math.min(1, Math.max(-1, x[1]))) / DEG,
            yaw: Math.atan2(-x[2], x[0]) / DEG
        };
    }

    // Angle between two rotations (deg).
    function angleBetween(a, c) {
        const cosine = Math.abs(a[0] * c[0] + a[1] * c[1] + a[2] * c[2] + a[3] * c[3]);
        return 2 * Math.acos(Math.min(1, cosine)) / DEG;
    }

    // The pose for the six numbers { x, y, z, roll, pitch, yaw }.
    function pose(values) {
        return { position: [values.x, values.y, values.z], rotation: fromEuler(values.roll, values.pitch, values.yaw) };
    }

    function coordinates(target) {
        const angles = toEuler(target.rotation);
        return { x: target.position[0], y: target.position[1], z: target.position[2],
            roll: angles.roll, pitch: angles.pitch, yaw: angles.yaw };
    }

    const home = { x: 0, y: geometry.homeHeight, z: 0, roll: 0, pitch: 0, yaw: 0 };

    // The legs for a pose: where they end on the plate (in the frame of the
    // base), their lengths and their directions.
    function legs(target) {
        const anchors = plate.map(function (point) { return add(target.position, rotate(target.rotation, point), 1); });
        const lengths = [];
        const directions = [];
        const arms = [];
        anchors.forEach(function (anchor, index) {
            const offset = add(anchor, base[index], -1);
            const length = Math.hypot(offset[0], offset[1], offset[2]);
            lengths.push(length);
            directions.push([offset[0] / length, offset[1] / length, offset[2] / length]);
            arms.push(add(anchor, target.position, -1));
        });
        return { anchors: anchors, lengths: lengths, directions: directions, arms: arms };
    }

    // Inverse kinematics: the length of every leg is the distance between its
    // two joints. Returns { reachable, lengths, reason }.
    function inverse(target) {
        const result = legs(target);
        let reason = '';
        result.lengths.forEach(function (length, index) {
            if (!reason && (length < geometry.minLength - 1e-9 || length > geometry.maxLength + 1e-9)) {
                reason = 'Leg ' + (index + 1) + ' would be ' + Math.round(length * 1000) + ' mm long; a leg is ' +
                    Math.round(geometry.minLength * 1000) + ' to ' + Math.round(geometry.maxLength * 1000) + ' mm long';
            }
        });
        return { reachable: reason === '', lengths: result.lengths, reason: reason };
    }

    // The rows of the Jacobian: how the length of every leg changes with a
    // move of the plate and with a small turn of it about the axes of the
    // base, [dx, dy, dz, turn x, turn y, turn z].
    function jacobian(target) {
        const result = legs(target);
        return result.directions.map(function (direction, index) {
            return direction.concat(cross(result.arms[index], direction));
        });
    }

    // Solves the six equations m x = r; null if they have no single answer.
    function solve(matrix, right) {
        const size = right.length;
        const rows = matrix.map(function (row, index) { return row.concat([right[index]]); });
        for (let column = 0; column < size; column++) {
            let pivot = column;
            for (let row = column + 1; row < size; row++) {
                if (Math.abs(rows[row][column]) > Math.abs(rows[pivot][column])) {
                    pivot = row;
                }
            }
            if (Math.abs(rows[pivot][column]) < 1e-12) {
                return null;
            }
            const swap = rows[column];
            rows[column] = rows[pivot];
            rows[pivot] = swap;
            for (let row = column + 1; row < size; row++) {
                const factor = rows[row][column] / rows[column][column];
                for (let k = column; k <= size; k++) {
                    rows[row][k] -= factor * rows[column][k];
                }
            }
        }
        const answer = new Array(size);
        for (let row = size - 1; row >= 0; row--) {
            let sum = rows[row][size];
            for (let k = row + 1; k < size; k++) {
                sum -= rows[row][k] * answer[k];
            }
            answer[row] = sum / rows[row][row];
        }
        return answer;
    }

    // Forward kinematics: the pose that gives the six leg lengths. There is no
    // formula for it; Newton's method starts from `guess` (home if omitted)
    // and corrects the pose until the lengths agree. Returns { pose,
    // iterations, converged, residual (m) }.
    function forward(lengths, guess) {
        let current = guess ? { position: guess.position.slice(), rotation: guess.rotation.slice() } : pose(home);
        let residual = Infinity;
        for (let iteration = 0; iteration <= 30; iteration++) {
            const now = legs(current);
            const errors = now.lengths.map(function (length, index) { return lengths[index] - length; });
            residual = Math.max.apply(null, errors.map(Math.abs));
            if (residual < 1e-10) {
                return { pose: current, iterations: iteration, converged: true, residual: residual };
            }
            const step = solve(now.directions.map(function (direction, index) {
                return direction.concat(cross(now.arms[index], direction));
            }), errors);
            if (!step) {
                break;
            }
            const turn = Math.hypot(step[3], step[4], step[5]);
            const small = turn > 1e-15
                ? axisAngle([step[3] / turn, step[4] / turn, step[5] / turn], turn / DEG) : [0, 0, 0, 1];
            const rotation = multiply(small, current.rotation);
            const norm = Math.hypot(rotation[0], rotation[1], rotation[2], rotation[3]);
            current = { position: add(current.position, [step[0], step[1], step[2]], 1),
                rotation: rotation.map(function (value) { return value / norm; }) };
        }
        return { pose: current, iterations: 30, converged: false, residual: residual };
    }

    // The force along every leg that holds the loads at rest: [{ mass, at:
    // [x, y, z] in the frame of the plate }]. A positive force pushes the
    // plate up. `gravity` is in m/s^2. Returns null at a pose where the legs
    // cannot hold the plate.
    function legForces(target, loads, gravity) {
        const rows = jacobian(target);
        // The legs give the force and the moment that the weights take.
        const wrench = [0, 0, 0, 0, 0, 0];
        for (const load of loads) {
            const arm = rotate(target.rotation, load.at);
            const weight = [0, load.mass * gravity, 0];
            const moment = cross(arm, weight);
            wrench[1] += weight[1];
            wrench[3] += moment[0];
            wrench[4] += moment[1];
            wrench[5] += moment[2];
        }
        const transposed = [0, 1, 2, 3, 4, 5].map(function (row) {
            return rows.map(function (entry) { return entry[row]; });
        });
        return solve(transposed, wrench);
    }

    return Object.freeze({
        geometry: Object.freeze(geometry),
        base: base,
        plate: plate,
        home: Object.freeze(home),
        rotate: rotate,
        multiply: multiply,
        axisAngle: axisAngle,
        fromEuler: fromEuler,
        toEuler: toEuler,
        angleBetween: angleBetween,
        pose: pose,
        coordinates: coordinates,
        legs: legs,
        inverse: inverse,
        jacobian: jacobian,
        solve: solve,
        forward: forward,
        legForces: legForces
    });
})();
