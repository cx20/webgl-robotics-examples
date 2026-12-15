import {
    DEG, RobotKinematics, multiplyQuaternion, conjugateQuaternion,
    normalizeQuaternion, scale, subtract
} from './kinematics.js?v=20261202b';

const EPS = 0.15 * DEG;

function clamp(value, minimum, maximum) {
    return Math.min(Math.max(value, minimum), maximum);
}

export function quaternionLog(rotation) {
    let q = normalizeQuaternion(rotation);
    if (q.w < 0) {
        q = { x: -q.x, y: -q.y, z: -q.z, w: -q.w };
    }
    const w = clamp(q.w, -1, 1);
    const angle = 2 * Math.acos(w);
    const sine = Math.sqrt(Math.max(0, 1 - w * w));
    if (sine < 1e-8 || angle < 1e-8) {
        return { x: q.x * 2, y: q.y * 2, z: q.z * 2 };
    }
    return scale({ x: q.x, y: q.y, z: q.z }, angle / sine);
}

export function orientationDifference(from, to) {
    return quaternionLog(multiplyQuaternion(to, conjugateQuaternion(from)));
}

export function poseError(pose, target) {
    const position = subtract(target.position, pose.position);
    const orientation = orientationDifference(pose.rotation, target.rotation);
    return [position.x, position.y, position.z, orientation.x, orientation.y, orientation.z];
}

function solveLinear6(matrix, vector) {
    const rows = matrix.map(function (row, index) {
        return row.slice().concat([vector[index]]);
    });
    for (let column = 0; column < 6; column++) {
        let pivot = column;
        for (let row = column + 1; row < 6; row++) {
            if (Math.abs(rows[row][column]) > Math.abs(rows[pivot][column])) {
                pivot = row;
            }
        }
        if (Math.abs(rows[pivot][column]) < 1e-12) {
            return null;
        }
        [rows[column], rows[pivot]] = [rows[pivot], rows[column]];
        const divisor = rows[column][column];
        for (let item = column; item < 7; item++) {
            rows[column][item] /= divisor;
        }
        for (let row = 0; row < 6; row++) {
            if (row === column) {
                continue;
            }
            const factor = rows[row][column];
            for (let item = column; item < 7; item++) {
                rows[row][item] -= factor * rows[column][item];
            }
        }
    }
    return rows.map(function (row) { return row[6]; });
}

export function numericalJacobian(anglesDegrees) {
    const pose = RobotKinematics.forward(anglesDegrees);
    const columns = anglesDegrees.map(function (_, joint) {
        const perturbed = anglesDegrees.slice();
        perturbed[joint] += EPS / DEG;
        const derivative = RobotKinematics.forward(perturbed);
        const position = scale(subtract(derivative.position, pose.position), 1 / EPS);
        const orientation = scale(quaternionLog(multiplyQuaternion(
            derivative.rotation, conjugateQuaternion(pose.rotation))), 1 / EPS);
        return [position.x, position.y, position.z, orientation.x, orientation.y, orientation.z];
    });
    return Array.from({ length: 6 }, function (_, row) {
        return columns.map(function (column) { return column[row]; });
    });
}

function transposeTimes(matrix, vector) {
    return matrix[0].map(function (_, column) {
        return matrix.reduce(function (sum, row, index) {
            return sum + row[column] * vector[index];
        }, 0);
    });
}

function dampedStep(jacobian, error, damping) {
    const matrix = Array.from({ length: 6 }, function (_, row) {
        return Array.from({ length: 6 }, function (_, column) {
            let value = 0;
            for (let joint = 0; joint < 6; joint++) {
                value += jacobian[row][joint] * jacobian[column][joint];
            }
            return value + (row === column ? damping * damping : 0);
        });
    });
    const intermediate = solveLinear6(matrix, error);
    return intermediate ? transposeTimes(jacobian, intermediate) : null;
}

function determinant(matrix) {
    const rows = matrix.map(function (row) { return row.slice(); });
    let sign = 1;
    let value = 1;
    for (let column = 0; column < 6; column++) {
        let pivot = column;
        for (let row = column + 1; row < 6; row++) {
            if (Math.abs(rows[row][column]) > Math.abs(rows[pivot][column])) {
                pivot = row;
            }
        }
        if (Math.abs(rows[pivot][column]) < 1e-14) {
            return 0;
        }
        if (pivot !== column) {
            [rows[column], rows[pivot]] = [rows[pivot], rows[column]];
            sign *= -1;
        }
        const divisor = rows[column][column];
        value *= divisor;
        for (let row = column + 1; row < 6; row++) {
            const factor = rows[row][column] / divisor;
            for (let item = column; item < 6; item++) {
                rows[row][item] -= factor * rows[column][item];
            }
        }
    }
    return sign * value;
}

function gramDeterminant(jacobian) {
    const matrix = Array.from({ length: 6 }, function (_, row) {
        return Array.from({ length: 6 }, function (_, column) {
            let value = 0;
            for (let joint = 0; joint < 6; joint++) {
                value += jacobian[row][joint] * jacobian[column][joint];
            }
            return value;
        });
    });
    return Math.sqrt(Math.max(0, determinant(matrix)));
}

function solveOnce(seedDegrees, target, jointSpecs, options) {
    const settings = Object.assign({
        maxIterations: 36,
        damping: 0.08,
        maxStepDegrees: 5,
        positionTolerance: 0.003,
        orientationTolerance: 0.7 * DEG
    }, options || {});
    const angles = seedDegrees.map(Number);
    if (angles.length !== 6 || angles.some(function (angle) { return !Number.isFinite(angle); })) {
        throw new Error('IK seed must contain six finite angles.');
    }
    let iterations = 0;
    let stepLimited = false;
    for (; iterations < settings.maxIterations; iterations++) {
        const pose = RobotKinematics.forward(angles);
        const error = poseError(pose, target);
        if (Math.hypot(error[0], error[1], error[2]) <= settings.positionTolerance &&
            Math.hypot(error[3], error[4], error[5]) <= settings.orientationTolerance) {
            break;
        }
        let delta = dampedStep(numericalJacobian(angles), error, settings.damping);
        if (!delta || delta.some(function (value) { return !Number.isFinite(value); })) {
            break;
        }
        delta = delta.map(function (value) { return value / DEG; });
        const largest = Math.max.apply(null, delta.map(Math.abs));
        if (largest > settings.maxStepDegrees) {
            const ratio = settings.maxStepDegrees / largest;
            delta = delta.map(function (value) { return value * ratio; });
            stepLimited = true;
        }
        let changed = 0;
        angles.forEach(function (angle, index) {
            const next = clamp(angle + delta[index], jointSpecs[index].min, jointSpecs[index].max);
            changed = Math.max(changed, Math.abs(next - angle));
            angles[index] = next;
        });
        if (changed < 1e-6) {
            break;
        }
    }
    const pose = RobotKinematics.forward(angles);
    const finalError = poseError(pose, target);
    // The last allowed iteration may have reached the target.
    const converged = Math.hypot(finalError[0], finalError[1], finalError[2]) <= settings.positionTolerance &&
        Math.hypot(finalError[3], finalError[4], finalError[5]) <= settings.orientationTolerance;
    const positionError = Math.hypot(finalError[0], finalError[1], finalError[2]);
    const orientationError = Math.hypot(finalError[3], finalError[4], finalError[5]) / DEG;
    return {
        angles,
        pose,
        iterations,
        converged,
        status: converged ? 'Reached' : (stepLimited ? 'Best solution (step limited)' :
            'Unreachable or singular'),
        positionError,
        orientationError,
        manipulability: gramDeterminant(numericalJacobian(angles)),
        stepLimited,
        withinLimits: angles.every(function (angle, index) {
            return angle >= jointSpecs[index].min && angle <= jointSpecs[index].max;
        }),
        residual: finalError
    };
}

export function solve(seedDegrees, target, jointSpecs, options) {
    const settings = options || {};
    const seeds = [seedDegrees];
    if (settings.multiStart !== false) {
        seeds.push(
            [0, -55, 105, 0, 35, 0],
            [35, 0, 0, 0, 0, 0],
            jointSpecs.map(function (spec) { return (spec.min + spec.max) * 0.5; })
        );
    }
    const results = seeds.map(function (seed) {
        return solveOnce(seed, target, jointSpecs, settings);
    });
    const converged = results.find(function (result) { return result.converged; });
    const result = converged || results.sort(function (a, b) {
        return a.positionError + a.orientationError * DEG -
            (b.positionError + b.orientationError * DEG);
    })[0];
    result.restarts = Math.max(0, results.indexOf(result));
    return result;
}

export const InverseKinematics = {
    solve,
    poseError,
    quaternionLog,
    orientationDifference,
    numericalJacobian
};
