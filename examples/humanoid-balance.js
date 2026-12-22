// Lateral balance of the Humanoid Robot without the planar guide, shared by
// the four stacks. It only plans joint angles and never pushes the body. It
// works in the frame of the walking task: +Z forward, +X right, +Y up
// (left-handed).
//
// The hips are farther apart than a sole is wide, so on one foot the weight
// lies beside the sole and the robot tips over. A roll joint in every hip and
// ankle lets both legs lean to one side while the torso and the soles stay
// level. The walk then needs
//
// 1. a sway that is planned ahead: the point of the floor that carries the
//    robot has to be under the stance sole before the other foot leaves the
//    floor, and an inverted pendulum gives the path of the centre of mass;
// 2. levelling: the ankles of the standing feet turn against the measured
//    pitch and roll of the torso.
const HumanoidBalance = (function () {
    const GRAVITY = 9.81;
    const PLAN_STEP = 1 / 240;
    const defaults = {
        // Distance (m) of the planned support point from the centre line. The
        // sole reaches from 60 to 210 mm. With 0.11 the weight still left the
        // sole for a moment at the start and the end of a swing.
        support: 0.125,
        // Time (s) from the start of the sway to the first lift-off, and the
        // part of it in which the support point moves under the first stance
        // foot.
        leanSeconds: 1.2,
        leanShift: 0.7,
        // Time (s) that the plan goes on after the last landing.
        tailSeconds: 2.4,
        // Ankle rate per torso angle (1/s) and per its rate.
        level: 3,
        levelRate: 0.7
    };

    function clamp(value, minimum, maximum) {
        return Math.min(Math.max(value, minimum), maximum);
    }

    // Pitch (nose down), roll (right side up) and yaw (to the right) in rad.
    // Pitch and roll are the lean of the torso along and across its heading.
    function attitude(q) {
        const yaw = Math.atan2(2 * (q.x * q.z + q.w * q.y), 1 - 2 * (q.x * q.x + q.y * q.y));
        const up = { x: 2 * (q.x * q.y - q.w * q.z), z: 2 * (q.y * q.z + q.w * q.x) };
        const c = Math.cos(yaw);
        const s = Math.sin(yaw);
        return {
            pitch: Math.asin(clamp(up.z * c + up.x * s, -1, 1)),
            roll: -Math.asin(clamp(up.x * c - up.z * s, -1, 1)),
            yaw: yaw
        };
    }

    // Offset (m) of the support point from the centre line, `time` seconds
    // after the first lift-off. The left foot swings first, so the right one
    // carries the robot.
    function supportPoint(time, walk, settings) {
        const period = walk.swing + walk.shift;
        function side(step) {
            return step >= walk.steps ? 0 : (step % 2 ? -1 : 1) * settings.support;
        }
        if (time < 0) {
            return side(0) * clamp(1 + time / settings.leanShift, 0, 1);
        }
        const step = Math.floor(time / period);
        const shifted = clamp((time - step * period - walk.swing) / walk.shift, 0, 1);
        return side(step) + (side(step + 1) - side(step)) * shifted;
    }

    // Path of the centre of mass c of an inverted pendulum of `height` over
    // the support point p: p = c - height / g * c''. It starts and ends at
    // rest on the centre line. Solved for all samples at once.
    function planSway(walk, settings, height) {
        const start = -settings.leanSeconds;
        const end = walk.steps * (walk.swing + walk.shift) - walk.shift + settings.tailSeconds;
        const count = Math.round((end - start) / PLAN_STEP);
        const stiffness = PLAN_STEP * PLAN_STEP * GRAVITY / height;
        const upper = new Float64Array(count + 1);
        const right = new Float64Array(count + 1);
        const path = new Float64Array(count + 1);
        for (let i = 1; i < count; i++) {
            const divisor = 2 + stiffness - upper[i - 1];
            upper[i] = 1 / divisor;
            right[i] = (stiffness * supportPoint(start + i * PLAN_STEP, walk, settings) + right[i - 1]) / divisor;
        }
        for (let i = count - 1; i > 0; i--) {
            path[i] = right[i] + upper[i] * path[i + 1];
        }
        return function (time) {
            const position = clamp((time - start) / PLAN_STEP, 0, count);
            const index = Math.min(Math.floor(position), count - 1);
            return path[index] + (path[index + 1] - path[index]) * (position - index);
        };
    }

    // robot: { hipToAnkle, ankleHeight, torsoHeight, masses: { torso, hip,
    // thigh, shin, ankle, sole } }, the last five for one leg; hip and ankle
    // are brackets between the two axes, where a stack needs them.
    // walk: { steps, swing, shift }.
    function create(robot, walk, options) {
        const settings = Object.assign({}, defaults, options);
        const masses = Object.assign({ hip: 0, ankle: 0 }, robot.masses);
        const half = robot.hipToAnkle / 2;
        // Height above the ankle and mass of every part. The knee is halfway up.
        const parts = [[robot.torsoHeight - robot.ankleHeight, masses.torso],
            [2 * half, 2 * masses.hip], [1.5 * half, 2 * masses.thigh], [half / 2, 2 * masses.shin],
            [0, 2 * (masses.ankle + masses.sole)]];
        let mass = 0;
        let height = robot.ankleHeight;
        let moved = 0;
        for (const part of parts) {
            mass += part[1];
        }
        for (const part of parts) {
            height += part[0] * part[1] / mass;
            // A leaning leg moves its parts by their share of the hip height.
            moved += Math.min(part[0] / robot.hipToAnkle, 1) * part[1] / mass;
        }
        const sway = planSway(walk, settings, height);
        const state = { time: -settings.leanSeconds, center: 0, hips: 0, pitch: 0, roll: 0, yaw: 0 };

        // Moves the feet of the task sideways under the hips. The path follows
        // the phases of the task, so it waits when a landing is late.
        function update(dt, task) {
            const period = walk.swing + walk.shift;
            if (task.phase === 'Stand') {
                state.time = -settings.leanSeconds;
            } else if (task.phase === 'Lean') {
                state.time = task.phaseTime - settings.leanSeconds;
            } else if (task.phase === 'Swing') {
                state.time = task.count * period + Math.min(task.phaseTime, walk.swing);
            } else if (task.phase === 'Shift') {
                state.time = (task.count - 1) * period + walk.swing + task.phaseTime;
            } else if (task.phase !== 'Failed') {
                state.time += dt;
            }
            state.center = sway(state.time);
            state.hips = state.center / moved;
            for (const target of task.targets) {
                target.x = -state.hips;
            }
        }

        // Joint angles (rad) of a leg. legAngles(z, lift) solves the leg in
        // its own plane, which the roll joints lean to the side.
        function angles(target, legAngles) {
            const down = robot.hipToAnkle - target.lift;
            const lean = Math.atan2(target.x, down);
            const pitch = legAngles(target.z, robot.hipToAnkle - Math.hypot(target.x, down));
            return { hipRoll: lean, hip: pitch[0], knee: pitch[1], ankle: pitch[2], ankleRoll: -lean };
        }

        // Measures the torso: rotation (quaternion) and angular velocity in
        // the frame of the task. Returns the speeds (rad/s) to add to the
        // ankle and ankle roll motors of the standing feet.
        function level(rotation, velocity) {
            Object.assign(state, attitude(rotation));
            const c = Math.cos(state.yaw);
            const s = Math.sin(state.yaw);
            return {
                ankle: settings.level * state.pitch + settings.levelRate * (velocity.x * c - velocity.z * s),
                ankleRoll: settings.level * state.roll + settings.levelRate * (velocity.z * c + velocity.x * s)
            };
        }

        return { settings: settings, state: state, height: height, moved: moved, mass: mass,
            update: update, angles: angles, level: level };
    }

    return { create: create, attitude: attitude, defaults: defaults };
})();
