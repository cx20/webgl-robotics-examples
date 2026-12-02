// Moves of a SCARA arm from rest to rest: PTP, where every joint goes straight
// to its target, and LIN, where the tool point follows a straight line. Both
// keep every joint inside its speed and acceleration. Angles are in degrees
// and lengths in m, as in ScaraKinematics. It does not depend on Babylon.js
// or Havok.
const ScaraTrajectory = (function () {
    const K = ScaraKinematics;

    // Limits of the tool point on a straight line (m/s, m/s^2).
    const LINEAR = { speed: 1.0, acceleration: 8.0 };
    // No move is shorter than this (s).
    const MIN_SECONDS = 0.12;
    // A straight line is checked at this many points.
    const LINE_SAMPLES = 240;

    // Quintic time law: position 0 to 1 with no speed and no acceleration at
    // both ends.
    function smootherstep(value) {
        const x = Math.min(Math.max(value, 0), 1);
        return x * x * x * (x * (6 * x - 15) + 10);
    }

    // Shortest time of a quintic move over `distance` inside a speed and an
    // acceleration (its peaks are 1.875 d / T and 5.774 d / T^2).
    function quinticSeconds(distance, speed, acceleration) {
        return Math.max(1.875 * distance / speed, Math.sqrt(5.774 * distance / acceleration));
    }

    // PTP: all joints start and stop together, and the slowest one sets the
    // time. The tool point moves along a curve.
    function ptp(from, to) {
        let duration = MIN_SECONDS;
        K.joints.forEach(function (spec, index) {
            duration = Math.max(duration, quinticSeconds(Math.abs(to[index] - from[index]), spec.speed, spec.acceleration));
        });
        const start = from.slice();
        const end = to.slice();
        return {
            mode: 'PTP',
            duration: duration,
            target: end,
            joints: function (seconds) {
                if (seconds >= duration) {
                    return end.slice();
                }
                const share = smootherstep(seconds / duration);
                return start.map(function (value, index) { return value + (end[index] - value) * share; });
            }
        };
    }

    // LIN: the tool point goes along the straight line to the pose { x, z,
    // height, yaw }, and the yaw turns evenly. The arm keeps its form. The
    // time is that of the line inside LINEAR, made longer until no joint
    // exceeds its speed or its acceleration. Returns { error } if a point of
    // the line cannot be reached.
    function lin(from, pose) {
        const start = K.forward(from);
        const form = start.form;
        const last = K.inverse(pose, form, from[3]);
        if (!last.reachable) {
            return { error: last.reason };
        }
        // The yaw at the end, counted on from the yaw at the start.
        const endYaw = last.joints[0] + last.joints[1] + last.joints[3];
        function at(share, nearTool) {
            return K.inverse({
                x: start.x + (pose.x - start.x) * share,
                z: start.z + (pose.z - start.z) * share,
                height: start.height + (pose.height - start.height) * share,
                yaw: start.yaw + (endYaw - start.yaw) * share
            }, form, nearTool);
        }
        let tool = from[3];
        for (let i = 1; i <= LINE_SAMPLES; i++) {
            const point = at(i / LINE_SAMPLES, tool);
            if (!point.reachable) {
                return { error: 'The straight line leaves the reach of the arm after ' +
                    Math.round(100 * i / LINE_SAMPLES) + '% of its length. ' + point.reason };
            }
            tool = point.joints[3];
        }
        const length = Math.hypot(pose.x - start.x, pose.z - start.z, pose.height - start.height);
        let duration = Math.max(MIN_SECONDS, quinticSeconds(length, LINEAR.speed, LINEAR.acceleration));
        // Joint speeds and accelerations along the line at that time, from
        // differences. A longer time lowers the speeds in proportion and the
        // accelerations with its square.
        const step = duration / LINE_SAMPLES;
        let previous = from.slice();
        let previousRate = null;
        let speedShare = 0;
        let accelerationShare = 0;
        tool = from[3];
        for (let i = 1; i <= LINE_SAMPLES; i++) {
            const joints = at(smootherstep(i / LINE_SAMPLES), tool).joints;
            tool = joints[3];
            const rate = joints.map(function (value, index) { return (value - previous[index]) / step; });
            K.joints.forEach(function (spec, index) {
                speedShare = Math.max(speedShare, Math.abs(rate[index]) / spec.speed);
                if (previousRate) {
                    accelerationShare = Math.max(accelerationShare,
                        Math.abs(rate[index] - previousRate[index]) / step / spec.acceleration);
                }
            });
            previous = joints;
            previousRate = rate;
        }
        duration *= Math.max(1, speedShare, Math.sqrt(accelerationShare));
        let nearTool = from[3];
        return {
            mode: 'LIN',
            duration: duration,
            target: last.joints,
            length: length,
            joints: function (seconds) {
                const joints = at(smootherstep(seconds / duration), nearTool).joints;
                nearTool = joints[3];
                return joints;
            }
        };
    }

    return Object.freeze({
        LINEAR: Object.freeze(LINEAR),
        MIN_SECONDS: MIN_SECONDS,
        smootherstep: smootherstep,
        quinticSeconds: quinticSeconds,
        ptp: ptp,
        lin: lin
    });
})();
