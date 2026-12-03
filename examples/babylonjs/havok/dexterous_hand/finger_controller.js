// The joint torques of a finger, without Babylon.js or Havok. A finger is
// driven by torques in two ways:
//
//   joints  every joint is taken to an angle
//   tip     the tip is pulled to a point by a virtual spring: joint torques
//           that act on the tip like a spring. Along one axis the spring may
//           have a cap, so that the tip presses with a known force there.
//
// In a third way, `motor`, the joints are closed by motors with a speed and
// a largest torque, and the controller only carries the weight of the finger.
//
// The finger knows its joint angles and how fast they change, and nothing
// else: it measures no force. The links of a finger are light and hang on
// each other, so what a torque does to one joint depends on the others: the
// accelerations that the controller wants are turned into torques by the
// mass matrix of the finger.
const FingerController = (function () {
    const K = FingerKinematics;
    // How fast a joint goes to its angle (rad/s, the frequency of a spring
    // that is damped critically), how fast a finger that is on the spring of
    // its tip takes the pose it prefers, and how fast the motion of a finger
    // on that spring dies away (1/s).
    const settings = { jointFrequency: 80, postureFrequency: 40, tipDamping: 300 };

    const clamp = function (value, limit) { return Math.max(-limit, Math.min(limit, value)); };

    const times = function (M, a) {
        return M.map(function (row) { return row[0] * a[0] + row[1] * a[1] + row[2] * a[2] + row[3] * a[3]; });
    };

    // A 3 x 3 matrix inverted, row by row.
    const inverse = function (a) {
        const c = [a[4] * a[8] - a[5] * a[7], a[5] * a[6] - a[3] * a[8], a[3] * a[7] - a[4] * a[6]];
        const d = a[0] * c[0] + a[1] * c[1] + a[2] * c[2];
        if (Math.abs(d) < 1e-18) {
            return null;
        }
        return [c[0] / d, (a[2] * a[7] - a[1] * a[8]) / d, (a[1] * a[5] - a[2] * a[4]) / d,
            c[1] / d, (a[0] * a[8] - a[2] * a[6]) / d, (a[2] * a[3] - a[0] * a[5]) / d,
            c[2] / d, (a[1] * a[6] - a[0] * a[7]) / d, (a[0] * a[4] - a[1] * a[3]) / d];
    };

    // The part of the joint torques `torques` that gives no force at the tip.
    const withoutTipForce = function (columns, torques) {
        const a = [];
        for (let i = 0; i < 3; i++) {
            for (let j = 0; j < 3; j++) {
                let sum = 0;
                for (let k = 0; k < 4; k++) {
                    sum += columns[k][i] * columns[k][j];
                }
                a.push(sum);
            }
        }
        const inv = inverse(a);
        if (!inv) {
            return [0, 0, 0, 0];
        }
        const b = [0, 0, 0];
        for (let k = 0; k < 4; k++) {
            for (let i = 0; i < 3; i++) {
                b[i] += columns[k][i] * torques[k];
            }
        }
        const f = [inv[0] * b[0] + inv[1] * b[1] + inv[2] * b[2], inv[3] * b[0] + inv[4] * b[1] + inv[5] * b[2],
            inv[6] * b[0] + inv[7] * b[1] + inv[8] * b[2]];
        return torques.map(function (torque, k) { return torque - K.dot(columns[k], f); });
    };

    // One step of the controller of a finger.
    //   q, rates   the joint angles and how fast they change
    //   command    { mode: 'joints', angles, gain, limit }
    //              or { mode: 'tip', target, stiffness, press: { axis, force } or null, posture }
    //              or { mode: 'motor' }
    //   g          gravity in the frame of the palm
    // It gives the torques, the force of the virtual spring at the tip, and
    // whether a motor is at its limit.
    const torques = function (finger, q, rates, command, g) {
        const hold = K.gravity(finger, q, g);
        const M = K.massMatrix(finger, q);
        let wanted;
        let force = [0, 0, 0];
        let pressing = false;
        const tipNow = K.tip(finger, q);
        if (command.mode === 'tip') {
            const columns = K.jacobian(finger, q);
            const e = K.sub(command.target, tipNow);
            force = [command.stiffness * e[0], command.stiffness * e[1], command.stiffness * e[2]];
            if (command.press) {
                const n = command.press.axis;
                const along = K.dot(force, n);
                const capped = clamp(along, command.press.force);
                pressing = Math.abs(along) >= command.press.force;
                force = K.add(force, n, capped - along);
            }
            const spring = K.torquesFor(columns, force);
            // The pose that the finger prefers among those that put the tip
            // at the same point.
            const posture = withoutTipForce(columns, times(M, command.posture.map(function (angle, k) {
                return settings.postureFrequency * settings.postureFrequency * (angle - q[k]);
            })));
            const damping = times(M, rates.map(function (rate) { return -settings.tipDamping * rate; }));
            wanted = spring.map(function (torque, k) { return torque + posture[k] + damping[k]; });
        } else if (command.mode === 'motor') {
            // The motors of the joints do the work; see index.js.
            wanted = [0, 0, 0, 0];
        } else {
            const gain = command.gain === undefined ? 1 : command.gain;
            wanted = times(M, q.map(function (angle, k) {
                return gain * settings.jointFrequency * settings.jointFrequency * (command.angles[k] - angle) - 2 * Math.sqrt(gain) * settings.jointFrequency * rates[k];
            }));
        }
        let saturated = false;
        const result = wanted.map(function (torque, k) {
            const limit = command.limit ? Math.min(finger.torque[k], command.limit[k]) : finger.torque[k];
            const total = torque + hold[k];
            if (Math.abs(total) > limit) {
                saturated = true;
            }
            return clamp(total, limit);
        });
        return { torques: result, force: force, pressing: pressing, saturated: saturated, tip: tipNow, gravity: hold };
    };

    return { torques: torques, withoutTipForce: withoutTipForce, settings: settings };
})();
