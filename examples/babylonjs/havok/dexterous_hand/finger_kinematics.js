// Where the joints put a finger, without Babylon.js or Havok. All points and
// vectors are in the frame of the palm (see hand_model.js); angles are
// radians.
const FingerKinematics = (function () {
    const add = function (a, b, s) { return [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s]; };
    const sub = function (a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; };
    const dot = function (a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
    const cross = function (a, b) { return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]; };
    const mix = function (a, sa, b, sb) { return [a[0] * sa + b[0] * sb, a[1] * sa + b[1] * sb, a[2] * sa + b[2] * sb]; };

    // The finger at the angles q: its plane, its joints, its links and its tip.
    //   forward   where the finger points when it is straight
    //   bend      the axis of joints 1 to 3
    //   turn      the axis of joint 0
    //   joints    where joints 1, 2 and 3 are (joint 0 is where joint 1 is)
    //   along     the directions of the three links
    //   pad       the side of each link that faces what the finger closes on
    //   tip       the centre of the round end of the last link
    const frame = function (finger, q) {
        const forward = mix(finger.Y, Math.cos(q[0]), finger.X, Math.sin(q[0]));
        const bend = cross(forward, finger.Z);
        const joints = [finger.base];
        const along = [];
        const pad = [];
        let angle = 0;
        let point = finger.base;
        for (let k = 0; k < 3; k++) {
            angle += q[k + 1];
            const direction = mix(forward, Math.cos(angle), finger.Z, Math.sin(angle));
            along.push(direction);
            pad.push(mix(forward, -Math.sin(angle), finger.Z, Math.cos(angle)));
            point = add(point, direction, finger.lengths[k]);
            if (k < 2) {
                joints.push(point);
            }
        }
        return { forward: forward, bend: bend, turn: cross(finger.Y, finger.X), joints: joints, along: along, pad: pad, tip: point };
    };

    const tip = function (finger, q) {
        return frame(finger, q).tip;
    };

    // How a point that the last link carries moves with each joint: four
    // vectors, one for every joint. Without a point it is the tip.
    const jacobian = function (finger, q, point) {
        const f = frame(finger, q);
        const p = point || f.tip;
        return [cross(f.turn, sub(p, finger.base)), cross(f.bend, sub(p, f.joints[0])),
            cross(f.bend, sub(p, f.joints[1])), cross(f.bend, sub(p, f.joints[2]))];
    };

    // The joint torques that give the force `force` at the tip.
    const torquesFor = function (columns, force) {
        return columns.map(function (column) { return dot(column, force); });
    };

    // The joint torques that carry the finger against the gravity g (a vector
    // in the frame of the palm, m/s^2).
    const gravity = function (finger, q, g) {
        const f = frame(finger, q);
        const axes = [f.turn, f.bend, f.bend, f.bend];
        const pivots = [finger.base, f.joints[0], f.joints[1], f.joints[2]];
        const torques = [0, 0, 0, 0];
        for (let k = 0; k < 3; k++) {
            const centre = add(f.joints[k], f.along[k], finger.lengths[k] / 2);
            const weight = [g[0] * finger.masses[k + 1], g[1] * finger.masses[k + 1], g[2] * finger.masses[k + 1]];
            // Link k hangs on joint 0 and on joints 1 to k + 1.
            for (let j = 0; j <= k + 1; j++) {
                torques[j] -= dot(cross(axes[j], sub(centre, pivots[j])), weight);
            }
        }
        return torques;
    };

    // The moments of inertia of a link, which is a rod with round ends:
    // about its axis and across it, through its centre.
    const capsule = function (mass, length, radius) {
        const round = 4 * radius / 3;
        const rod = mass * length / (length + round);
        const ends = mass - rod;
        const r2 = radius * radius;
        return {
            axial: rod * r2 / 2 + ends * 2 * r2 / 5,
            across: rod * (length * length / 12 + r2 / 4) + ends * (2 * r2 / 5 + length * length / 4 + 3 * length * radius / 8)
        };
    };

    // The mass matrix of the finger: the torques that turn the joints with
    // the accelerations a are M a. Four rows of four numbers.
    const massMatrix = function (finger, q) {
        const f = frame(finger, q);
        const axes = [f.turn, f.bend, f.bend, f.bend];
        const pivots = [finger.base, f.joints[0], f.joints[1], f.joints[2]];
        const M = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]];
        // The knuckle is a ball that turns with joint 0.
        M[0][0] += 0.4 * finger.masses[0] * finger.radius * finger.radius;
        for (let k = 0; k < 3; k++) {
            const mass = finger.masses[k + 1];
            const centre = add(f.joints[k], f.along[k], finger.lengths[k] / 2);
            const moments = capsule(mass, finger.lengths[k], finger.radius);
            const moves = [];
            const spins = [];
            for (let j = 0; j <= k + 1; j++) {
                moves.push(cross(axes[j], sub(centre, pivots[j])));
                spins.push(dot(axes[j], f.along[k]));
            }
            for (let i = 0; i <= k + 1; i++) {
                for (let j = 0; j <= k + 1; j++) {
                    M[i][j] += mass * dot(moves[i], moves[j]) + moments.across * dot(axes[i], axes[j]) +
                        (moments.axial - moments.across) * spins[i] * spins[j];
                }
            }
        }
        return M;
    };

    const inside = function (finger, q, margin) {
        return q.every(function (angle, k) {
            return angle >= finger.limits[k][0] - margin && angle <= finger.limits[k][1] + margin;
        });
    };

    // The angles that put the tip at `target`, or null when the finger does
    // not reach it. A finger has more joints than a point needs: with `pitch`
    // the last link is as close to that angle from `forward` as the joints
    // allow, and without it the finger takes the curl in which its last joint
    // is bent about half as far as the one before.
    const solve = function (finger, target, pitch) {
        const v = sub(target, finger.base);
        const x = dot(v, finger.X);
        const y = dot(v, finger.Y);
        const z = dot(v, finger.Z);
        let spread = Math.atan2(x, y);
        let reach = Math.hypot(x, y);
        // A target behind the base is reached by a finger that bends over,
        // not by one that turns around.
        if (spread < finger.limits[0][0] - 1e-9 || spread > finger.limits[0][1] + 1e-9) {
            spread = Math.atan2(-x, -y);
            reach = -reach;
        }
        if (spread < finger.limits[0][0] - 1e-9 || spread > finger.limits[0][1] + 1e-9) {
            return null;
        }
        const l1 = finger.lengths[0];
        const l2 = finger.lengths[1];
        const l3 = finger.lengths[2];
        let best = null;
        const from = finger.limits[1][0] + finger.limits[2][0] + finger.limits[3][0];
        const to = finger.limits[1][1] + finger.limits[2][1] + finger.limits[3][1];
        const steps = 720;
        for (let i = 0; i <= steps; i++) {
            const last = from + (to - from) * i / steps;
            const wy = reach - l3 * Math.cos(last);
            const wz = z - l3 * Math.sin(last);
            const c2 = (wy * wy + wz * wz - l1 * l1 - l2 * l2) / (2 * l1 * l2);
            if (c2 < -1 || c2 > 1) {
                continue;
            }
            for (const sign of [1, -1]) {
                const q2 = sign * Math.acos(c2);
                const q1 = Math.atan2(wz, wy) - Math.atan2(l2 * Math.sin(q2), l1 + l2 * Math.cos(q2));
                const q = [spread, q1, q2, last - q1 - q2];
                if (!inside(finger, q, 1e-9)) {
                    continue;
                }
                const cost = pitch === undefined ? Math.abs(q[3] - 0.5 * q[2]) : Math.abs(last - pitch);
                if (!best || cost < best.cost) {
                    best = { cost: cost, angles: q };
                }
            }
        }
        return best ? best.angles : null;
    };

    return {
        add: add, sub: sub, dot: dot, cross: cross, frame: frame, tip: tip, jacobian: jacobian, torquesFor: torquesFor,
        gravity: gravity, capsule: capsule, massMatrix: massMatrix, inside: inside, solve: solve
    };
})();
