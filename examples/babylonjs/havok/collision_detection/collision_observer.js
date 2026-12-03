// Collision detection without a force sensor, and the joint controller that
// drives the arm, without Babylon.js or Havok.
//
// The arm knows the torques that it gives its joints and reads its joint
// angles. From those, a momentum observer works out the torques that
// something else puts on the joints. The momentum of the arm in joint space
// is p = M(q) q'. Without a touch it changes by
//
//     p' = tau - g(q) + dT/dq
//
// where tau are the joint torques, g the torques of gravity and dT/dq the
// slope of the kinetic energy at fixed rates (the Coriolis and centrifugal
// part, C^T q'). The observer keeps
//
//     r = K (p - p(0) - integral of (tau - g + dT/dq + r) dt)
//
// which follows the outside torques with a lag of 1 / K: r' = K (tau_ext - r).
// Joint angles are in degrees, rates in rad/s, torques in N m.
const CollisionObserver = (function () {
    const DEG = Math.PI / 180;

    function multiply(M, v) {
        return M.map(function (row) {
            return row.reduce(function (sum, value, j) { return sum + value * v[j]; }, 0);
        });
    }

    // The momentum of the arm in joint space, M(q) q'.
    function momentum(angles, rates) {
        return multiply(ArmDynamics.massMatrix(angles), rates);
    }

    // The kinetic energy for joint rates in rad/s.
    function kinetic(angles, rates) {
        const p = momentum(angles, rates);
        return p.reduce(function (sum, value, i) { return sum + value * rates[i]; }, 0) / 2;
    }

    // dT/dq at fixed rates, by central differences: a turn of a joint by
    // `step` degrees either way. It equals C^T q'.
    function kineticSlope(angles, rates, step) {
        const h = step || 1e-3;
        return angles.map(function (angle, i) {
            const up = angles.slice();
            const down = angles.slice();
            up[i] += h;
            down[i] -= h;
            return (kinetic(up, rates) - kinetic(down, rates)) / (2 * h * DEG);
        });
    }

    // A new observer. `gain` (1/s) for each joint; `coriolis` false leaves the
    // dT/dq term out, to show what it is for.
    function create(gain, coriolis) {
        return {
            gain: gain.slice(), coriolis: coriolis !== false,
            residual: [0, 0, 0, 0, 0, 0], integral: [0, 0, 0, 0, 0, 0], start: null
        };
    }

    // One step of the observer, with the torques that the joints were given
    // in the step before and the joint angles and rates read now.
    function update(observer, angles, rates, torques, dt) {
        const p = momentum(angles, rates);
        if (!observer.start) {
            observer.start = p;
            return observer.residual;
        }
        const gravity = ArmDynamics.gravity(angles);
        const slope = observer.coriolis ? kineticSlope(angles, rates) : [0, 0, 0, 0, 0, 0];
        for (let i = 0; i < 6; i++) {
            observer.integral[i] += (torques[i] - gravity[i] + slope[i] + observer.residual[i]) * dt;
            observer.residual[i] = observer.gain[i] * (p[i] - observer.start[i] - observer.integral[i]);
        }
        return observer.residual;
    }

    // The share of its threshold that the residual of each joint reaches.
    function shares(residual, thresholds) {
        return residual.map(function (value, i) { return Math.abs(value) / thresholds[i]; });
    }

    // True when the residual of any joint is beyond its threshold.
    function detects(residual, thresholds) {
        return shares(residual, thresholds).some(function (share) { return share > 1; });
    }

    // The last joint whose residual is beyond `share` of its threshold. A
    // force on a link turns only the joints before it, so the touch is on the
    // link that this joint moves, or on one beyond it; -1 when none is.
    function lastJoint(residual, thresholds, share) {
        const limit = share === undefined ? 1 : share;
        let last = -1;
        shares(residual, thresholds).forEach(function (value, i) {
            if (value > limit) {
                last = i;
            }
        });
        return last;
    }

    // The force at a known point of the arm that best explains the residual:
    // the least-squares solution of J_c^T F = r, where J_c is the Jacobian
    // of the point (its velocity for joint rates). `frame` is the joint
    // frame that the point moves with.
    function forceAt(angles, point, frame, residual) {
        const J = pointJacobian(angles, point, frame);
        // (J J^T) F = J r, with J of 3 x 6.
        const A = [0, 1, 2].map(function (a) {
            return [0, 1, 2].map(function (b) {
                return J[a].reduce(function (sum, value, i) { return sum + value * J[b][i]; }, 0);
            });
        });
        const b = J.map(function (row) {
            return row.reduce(function (sum, value, i) { return sum + value * residual[i]; }, 0);
        });
        return ArmDynamics.solve(A, b);
    }

    // The Jacobian of a point that moves with joint frame `frame`: three rows
    // (its velocity) and a column for every joint; the joints beyond the
    // frame do not move it.
    function pointJacobian(angles, point, frame) {
        const frames = ArmModel.forward(angles).frames;
        const rows = [[], [], []];
        frames.forEach(function (f, i) {
            const r = f.rotation;
            const axis = ArmModel.joints[i].axis === 'y' ? [r[1], r[4], r[7]] : [r[2], r[5], r[8]];
            const lever = [point[0] - f.position[0], point[1] - f.position[1], point[2] - f.position[2]];
            const linear = i <= frame ? ArmDynamics.cross(axis, lever) : [0, 0, 0];
            for (let k = 0; k < 3; k++) {
                rows[k].push(linear[k]);
            }
        });
        return rows;
    }

    // The joint torques of the controller: each joint follows its wanted
    // angle like a mass on a spring with a natural frequency `omega` (rad/s)
    // and a damping ratio, through the mass matrix, plus the torques against
    // gravity and the torques that the wanted acceleration asks for.
    // wanted: { angles (deg), rates (rad/s), accelerations (rad/s^2) }.
    // Torques beyond a limit are cut.
    function control(angles, rates, wanted, omega, ratio, limits) {
        const M = ArmDynamics.massMatrix(angles);
        const gravity = ArmDynamics.gravity(angles);
        const acceleration = angles.map(function (angle, i) {
            return wanted.accelerations[i] + 2 * ratio * omega * (wanted.rates[i] - rates[i]) +
                omega * omega * (wanted.angles[i] - angle) * DEG;
        });
        const inertial = multiply(M, acceleration);
        let saturated = false;
        const torques = gravity.map(function (hold, i) {
            let torque = hold + inertial[i];
            if (Math.abs(torque) > limits[i]) {
                saturated = true;
                torque = Math.sign(torque) * limits[i];
            }
            return torque;
        });
        return { torques: torques, gravity: gravity, saturated: saturated };
    }

    // Only the torques against gravity: the arm floats and gives way.
    function float(angles, limits) {
        const gravity = ArmDynamics.gravity(angles);
        return {
            torques: gravity.map(function (hold, i) { return Math.max(-limits[i], Math.min(limits[i], hold)); }),
            gravity: gravity, saturated: false
        };
    }

    return {
        momentum: momentum, kinetic: kinetic, kineticSlope: kineticSlope, create: create, update: update,
        shares: shares, detects: detects, lastJoint: lastJoint, forceAt: forceAt, pointJacobian: pointJacobian,
        control: control, float: float
    };
})();
