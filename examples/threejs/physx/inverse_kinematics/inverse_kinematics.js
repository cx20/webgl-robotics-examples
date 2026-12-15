const InverseKinematics = (function () {
    const DEG = Math.PI / 180;
    const EPS = 0.15 * DEG;

    function quaternionLog(rotation) {
        let q = rotation.clone();
        q.normalize();
        if (q.w < 0) {
            q.scaleInPlace(-1);
        }
        const w = LeftHanded.Scalar.Clamp(q.w, -1, 1);
        const angle = 2 * Math.acos(w);
        const s = Math.sqrt(Math.max(0, 1 - w * w));
        if (s < 1e-8 || angle < 1e-8) {
            return new LeftHanded.Vector3(q.x * 2, q.y * 2, q.z * 2);
        }
        return new LeftHanded.Vector3(q.x, q.y, q.z).scale(angle / s);
    }

    function orientationDifference(from, to) {
        return quaternionLog(to.multiply(from.conjugate()));
    }

    function poseError(pose, target) {
        const position = target.position.subtract(pose.position);
        const orientation = orientationDifference(pose.rotation, target.rotation);
        return [position.x, position.y, position.z, orientation.x, orientation.y, orientation.z];
    }

    function solveLinear6(matrix, vector) {
        const a = matrix.map(function (row, index) {
            return row.slice().concat([vector[index]]);
        });
        for (let column = 0; column < 6; column++) {
            let pivot = column;
            for (let row = column + 1; row < 6; row++) {
                if (Math.abs(a[row][column]) > Math.abs(a[pivot][column])) {
                    pivot = row;
                }
            }
            if (Math.abs(a[pivot][column]) < 1e-12) {
                return null;
            }
            [a[column], a[pivot]] = [a[pivot], a[column]];
            const divisor = a[column][column];
            for (let item = column; item < 7; item++) {
                a[column][item] /= divisor;
            }
            for (let row = 0; row < 6; row++) {
                if (row === column) {
                    continue;
                }
                const factor = a[row][column];
                for (let item = column; item < 7; item++) {
                    a[row][item] -= factor * a[column][item];
                }
            }
        }
        return a.map(function (row) { return row[6]; });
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
            columns.push([position.x, position.y, position.z,
                orientation.x, orientation.y, orientation.z]);
        }
        return Array.from({ length: 6 }, function (_, row) {
            return columns.map(function (column) { return column[row]; });
        });
    }

    function transposeTimes(matrix, vector) {
        return matrix[0].map(function (_, column) {
            return matrix.reduce(function (sum, row, rowIndex) {
                return sum + row[column] * vector[rowIndex];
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
        if (!intermediate) {
            return null;
        }
        return transposeTimes(jacobian, intermediate);
    }

    function determinant(matrix) {
        const a = matrix.map(function (row) { return row.slice(); });
        let sign = 1;
        let value = 1;
        for (let column = 0; column < 6; column++) {
            let pivot = column;
            for (let row = column + 1; row < 6; row++) {
                if (Math.abs(a[row][column]) > Math.abs(a[pivot][column])) {
                    pivot = row;
                }
            }
            if (Math.abs(a[pivot][column]) < 1e-14) {
                return 0;
            }
            if (pivot !== column) {
                [a[column], a[pivot]] = [a[pivot], a[column]];
                sign *= -1;
            }
            const divisor = a[column][column];
            value *= divisor;
            for (let row = column + 1; row < 6; row++) {
                const factor = a[row][column] / divisor;
                for (let item = column; item < 6; item++) {
                    a[row][item] -= factor * a[column][item];
                }
            }
        }
        return sign * value;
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
        let manipulability = 0;
        let stepLimited = false;
        for (; iterations < settings.maxIterations; iterations++) {
            const pose = RobotKinematics.forward(angles);
            const error = poseError(pose, target);
            const positionError = Math.hypot(error[0], error[1], error[2]);
            const orientationError = Math.hypot(error[3], error[4], error[5]);
            if (positionError <= settings.positionTolerance &&
                orientationError <= settings.orientationTolerance) {
                break;
            }
            const jacobian = numericalJacobian(angles);
            const rowsProduct = Array.from({ length: 6 }, function (_, row) {
                return Array.from({ length: 6 }, function (_, column) {
                    let sum = 0;
                    for (let joint = 0; joint < 6; joint++) {
                        sum += jacobian[row][joint] * jacobian[column][joint];
                    }
                    return sum;
                });
            });
            manipulability = Math.sqrt(Math.max(0, determinant(rowsProduct)));
            let delta = dampedStep(jacobian, error, settings.damping);
            if (!delta || delta.some(function (value) { return !Number.isFinite(value); })) {
                break;
            }
            delta = delta.map(function (value) { return value / DEG; });
            const step = Math.max.apply(null, delta.map(Math.abs));
            const stepLimit = settings.maxStepDegrees;
            if (step > stepLimit) {
                const scale = stepLimit / step;
                delta = delta.map(function (value) { return value * scale; });
                stepLimited = true;
            }
            let changed = 0;
            for (let joint = 0; joint < 6; joint++) {
                const next = LeftHanded.Scalar.Clamp(
                    angles[joint] + delta[joint], jointSpecs[joint].min, jointSpecs[joint].max);
                changed = Math.max(changed, Math.abs(next - angles[joint]));
                angles[joint] = next;
            }
            if (changed < 1e-6) {
                break;
            }
        }
        const pose = RobotKinematics.forward(angles);
        const finalJacobian = numericalJacobian(angles);
        const finalProduct = Array.from({ length: 6 }, function (_, row) {
            return Array.from({ length: 6 }, function (_, column) {
                let sum = 0;
                for (let joint = 0; joint < 6; joint++) {
                    sum += finalJacobian[row][joint] * finalJacobian[column][joint];
                }
                return sum;
            });
        });
        manipulability = Math.sqrt(Math.max(0, determinant(finalProduct)));
        const finalError = poseError(pose, target);
        // The last allowed iteration may have reached the target.
        const converged = Math.hypot(finalError[0], finalError[1], finalError[2]) <= settings.positionTolerance &&
            Math.hypot(finalError[3], finalError[4], finalError[5]) <= settings.orientationTolerance;
        const positionError = Math.hypot(finalError[0], finalError[1], finalError[2]);
        const orientationError = Math.hypot(finalError[3], finalError[4], finalError[5]) / DEG;
        return {
            angles: angles,
            pose: pose,
            iterations: iterations,
            converged: converged,
            status: converged ? 'Reached' : (stepLimited ? 'Best solution (step limited)' : 'Unreachable or singular'),
            positionError: positionError,
            orientationError: orientationError,
            manipulability: manipulability,
            stepLimited: stepLimited,
            withinLimits: angles.every(function (angle, index) {
                return angle >= jointSpecs[index].min && angle <= jointSpecs[index].max;
            }),
            residual: finalError
        };
    }

    function solve(seedDegrees, target, jointSpecs, options) {
        const settings = options || {};
        const seeds = [seedDegrees];
        if (settings.multiStart !== false) {
            seeds.push(
                [0, -55, 105, 0, 35, 0],
                [35, 0, 0, 0, 0, 0],
                jointSpecs.map(function (spec) { return (spec.min + spec.max) / 2; })
            );
        }
        const results = [];
        for (const seed of seeds) {
            const result = solveOnce(seed, target, jointSpecs, settings);
            results.push(result);
            if (result.converged) {
                result.restarts = results.length - 1;
                return result;
            }
        }
        results.sort(function (a, b) {
            return (a.positionError + a.orientationError * DEG) -
                (b.positionError + b.orientationError * DEG);
        });
        results[0].restarts = results.length - 1;
        return results[0];
    }

    return {
        solve: solve,
        poseError: poseError,
        quaternionLog: quaternionLog,
        orientationDifference: orientationDifference,
        numericalJacobian: numericalJacobian
    };
})();
