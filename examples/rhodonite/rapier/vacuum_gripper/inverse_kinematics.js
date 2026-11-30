import { DEG, LeftHanded, RobotKinematics } from './kinematics.js';

const EPS = 0.15 * DEG;

function quaternionLog(rotation) {
    const q = rotation.clone().normalize();
    if (q.w < 0) q.scaleInPlace(-1);
    const w = LeftHanded.Scalar.Clamp(q.w, -1, 1);
    const angle = 2 * Math.acos(w);
    const sine = Math.sqrt(Math.max(0, 1 - w * w));
    return sine < 1e-8 || angle < 1e-8
        ? new LeftHanded.Vector3(q.x * 2, q.y * 2, q.z * 2)
        : new LeftHanded.Vector3(q.x, q.y, q.z).scale(angle / sine);
}

function orientationDifference(from, to) {
    return quaternionLog(to.multiply(from.conjugate()));
}

function poseError(pose, target) {
    const position = target.position.subtract(pose.position);
    const orientation = orientationDifference(pose.rotation, target.rotation);
    return [position.x, position.y, position.z, orientation.x, orientation.y, orientation.z];
}

function solveLinear(matrix, vector) {
    const a = matrix.map((row, index) => row.slice().concat(vector[index]));
    for (let column = 0; column < a.length; column++) {
        let pivot = column;
        for (let row = column + 1; row < a.length; row++) {
            if (Math.abs(a[row][column]) > Math.abs(a[pivot][column])) pivot = row;
        }
        if (Math.abs(a[pivot][column]) < 1e-12) return null;
        [a[column], a[pivot]] = [a[pivot], a[column]];
        const divisor = a[column][column];
        for (let item = column; item <= a.length; item++) a[column][item] /= divisor;
        for (let row = 0; row < a.length; row++) {
            if (row === column) continue;
            const factor = a[row][column];
            for (let item = column; item <= a.length; item++) a[row][item] -= factor * a[column][item];
        }
    }
    return a.map(row => row[a.length]);
}

function numericalJacobian(anglesDegrees) {
    const pose = RobotKinematics.forward(anglesDegrees);
    const columns = [];
    for (let joint = 0; joint < 6; joint++) {
        const perturbed = anglesDegrees.slice();
        perturbed[joint] += EPS / DEG;
        const derivative = RobotKinematics.forward(perturbed);
        const position = derivative.position.subtract(pose.position).scale(1 / EPS);
        const orientation = quaternionLog(
            derivative.rotation.multiply(pose.rotation.conjugate())).scale(1 / EPS);
        columns.push([position.x, position.y, position.z, orientation.x, orientation.y, orientation.z]);
    }
    return Array.from({ length: 6 }, (_, row) => columns.map(column => column[row]));
}

function transposeTimes(matrix, vector) {
    return matrix[0].map((_, column) => matrix.reduce(
        (sum, row, rowIndex) => sum + row[column] * vector[rowIndex], 0));
}

function dampedStep(jacobian, error, damping) {
    const matrix = Array.from({ length: 6 }, (_, row) => Array.from({ length: 6 }, (_, column) => {
        let value = 0;
        for (let joint = 0; joint < 6; joint++) value += jacobian[row][joint] * jacobian[column][joint];
        return value + (row === column ? damping * damping : 0);
    }));
    const intermediate = solveLinear(matrix, error);
    return intermediate ? transposeTimes(jacobian, intermediate) : null;
}

function determinant(matrix) {
    const a = matrix.map(row => row.slice());
    let sign = 1, value = 1;
    for (let column = 0; column < a.length; column++) {
        let pivot = column;
        for (let row = column + 1; row < a.length; row++) {
            if (Math.abs(a[row][column]) > Math.abs(a[pivot][column])) pivot = row;
        }
        if (Math.abs(a[pivot][column]) < 1e-14) return 0;
        if (pivot !== column) { [a[column], a[pivot]] = [a[pivot], a[column]]; sign *= -1; }
        const divisor = a[column][column];
        value *= divisor;
        for (let row = column + 1; row < a.length; row++) {
            const factor = a[row][column] / divisor;
            for (let item = column; item < a.length; item++) a[row][item] -= factor * a[column][item];
        }
    }
    return sign * value;
}

function solveOnce(seedDegrees, target, jointSpecs, options) {
    const settings = Object.assign({
        maxIterations: 36, damping: 0.08, maxStepDegrees: 5,
        positionTolerance: 0.003, orientationTolerance: 0.7 * DEG
    }, options || {});
    const angles = seedDegrees.map(Number);
    if (angles.length !== 6 || angles.some(angle => !Number.isFinite(angle))) {
        throw new Error('IK seed must contain six finite angles.');
    }
    let iterations = 0, converged = false, stepLimited = false, manipulability = 0;
    let lastError = poseError(RobotKinematics.forward(angles), target);
    for (; iterations < settings.maxIterations; iterations++) {
        const pose = RobotKinematics.forward(angles);
        const error = poseError(pose, target);
        lastError = error;
        if (Math.hypot(error[0], error[1], error[2]) <= settings.positionTolerance &&
            Math.hypot(error[3], error[4], error[5]) <= settings.orientationTolerance) {
            converged = true;
            break;
        }
        const jacobian = numericalJacobian(angles);
        let delta = dampedStep(jacobian, error, settings.damping);
        if (!delta || delta.some(value => !Number.isFinite(value))) break;
        delta = delta.map(value => value / DEG);
        const step = Math.max(...delta.map(Math.abs));
        if (step > settings.maxStepDegrees) {
            const scale = settings.maxStepDegrees / step;
            delta = delta.map(value => value * scale);
            stepLimited = true;
        }
        let changed = 0;
        for (let joint = 0; joint < 6; joint++) {
            const next = LeftHanded.Scalar.Clamp(
                angles[joint] + delta[joint], jointSpecs[joint].min, jointSpecs[joint].max);
            changed = Math.max(changed, Math.abs(next - angles[joint]));
            angles[joint] = next;
        }
        if (changed < 1e-6) break;
    }
    const finalPose = RobotKinematics.forward(angles);
    const finalJacobian = numericalJacobian(angles);
    const product = Array.from({ length: 6 }, (_, row) => Array.from({ length: 6 }, (_, column) => {
        let sum = 0;
        for (let joint = 0; joint < 6; joint++) sum += finalJacobian[row][joint] * finalJacobian[column][joint];
        return sum;
    }));
    manipulability = Math.sqrt(Math.max(0, determinant(product)));
    const finalError = poseError(finalPose, target);
    return {
        angles,
        pose: finalPose,
        iterations,
        converged,
        status: converged ? 'Reached' : (stepLimited ? 'Best solution (step limited)' : 'Unreachable or singular'),
        positionError: Math.hypot(finalError[0], finalError[1], finalError[2]),
        orientationError: Math.hypot(finalError[3], finalError[4], finalError[5]) / DEG,
        manipulability,
        stepLimited,
        withinLimits: angles.every((angle, index) => angle >= jointSpecs[index].min && angle <= jointSpecs[index].max),
        residual: lastError
    };
}

export const InverseKinematics = Object.freeze({
    poseError,
    quaternionLog,
    orientationDifference,
    numericalJacobian,
    solve(seedDegrees, target, jointSpecs, options = {}) {
        const seeds = [seedDegrees];
        if (options.multiStart !== false) {
            seeds.push([0, -55, 105, 0, 35, 0], [35, 0, 0, 0, 0, 0],
                jointSpecs.map(spec => (spec.min + spec.max) / 2));
        }
        const results = seeds.map(seed => solveOnce(seed, target, jointSpecs, options));
        const converged = results.find(result => result.converged);
        const result = converged || results.sort((a, b) =>
            (a.positionError + a.orientationError * DEG) -
            (b.positionError + b.orientationError * DEG))[0];
        result.restarts = results.indexOf(result);
        return result;
    }
});
