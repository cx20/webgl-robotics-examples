// Balance of the Quadruped Robot without a guide, shared by the four stacks.
// The legs have no sideways joint, so the controller only moves the foot
// targets of the gait generator: it never pushes the body. It works in the
// frame of the gait: +Z forward, +X right, +Y up (left-handed).
//
// 1. Sway: the body moves forward and back over the feet, so that the centre
//    of mass of the whole robot stays over the feet that carry it.
// 2. Levelling: the legs on the low side of the body get longer.
// 3. Steering: the steps of the left and the right legs differ in length to
//    hold the heading and the line of travel.
const QuadrupedBalance = (function () {
    const GRAVITY = 9.81;
    const SAMPLES = 240;
    const HARMONICS = 12;
    const defaults = {
        // Height (m) of the centre of mass in the pendulum model.
        height: 0.8,
        // Distance (m) from the edge of the support triangle to the support
        // point that the crawl aims at.
        margin: 0.05,
        // Longest time (s) that a trot stands on one diagonal pair. The robot
        // tips about the line between the two feet, and no joint can stop it:
        // with 0.8 s it rocked by 5 deg, with 0.6 s by about 2 deg.
        diagonalSeconds: 0.6,
        // Leg length per height error of the hip (m/m) and per its rate (s).
        level: 0.5,
        levelRate: 0.02,
        levelLimit: 0.04,
        // Relative step length per metre from the centre line and radian of
        // heading error; heading (rad) per metre beside the line of travel.
        steer: 4,
        steerLimit: 0.5,
        line: 0.5,
        lineLimit: 0.15,
        // Time constants (s) of the measured tilt and of the steering, and
        // the time in which the sway starts and ends. When the gait, the step
        // length or the frequency changes, the sway moves over to its new path
        // with the last time constant.
        tiltFilter: 0.02,
        steerFilter: 0.3,
        blendSeconds: 0.6,
        changeFilter: 0.3
    };

    function clamp(value, limit) {
        return Math.min(Math.max(value, -limit), limit);
    }

    // Pitch (nose down), roll (right side up) and yaw (to the right) in rad.
    function attitude(q) {
        return {
            pitch: Math.asin(clamp(2 * (q.w * q.x - q.y * q.z), 1)),
            roll: Math.asin(clamp(2 * (q.x * q.y + q.w * q.z), 1)),
            yaw: Math.atan2(2 * (q.x * q.z + q.w * q.y), 1 - 2 * (q.x * q.x + q.y * q.y))
        };
    }

    // The point on the centre line of the robot that has to carry the weight,
    // over one gait cycle, as Fourier series: stride * line + margin * inside.
    // With one foot in the air it lies `margin` inside the support triangle,
    // with two feet in the air on the line between the other two. While all
    // four feet are down it moves on to the next one.
    function supportPlan(pattern, duty) {
        const line = [];
        const inside = [];
        for (let sample = 0; sample < SAMPLES; sample++) {
            const phases = pattern.offsets.map(function (offset) {
                return ((sample + 0.5) / SAMPLES + offset) % 1;
            });
            const swinging = [0, 1, 2, 3].filter(function (leg) { return phases[leg] >= duty; });
            if (!swinging.length) {
                line.push(null);
                inside.push(null);
                continue;
            }
            // The diagonal without the swinging foot.
            const diagonal = swinging[0] === 0 || swinging[0] === 3 ? [1, 2] : [0, 3];
            line.push(0.5 - (phases[diagonal[0]] + phases[diagonal[1]]) / (2 * duty));
            inside.push(swinging.length > 1 ? 0 : swinging[0] < 2 ? -1 : 1);
        }
        return { line: series(bridge(line)), inside: series(bridge(inside)) };
    }

    function bridge(values) {
        return values.map(function (value, index) {
            if (value !== null) {
                return value;
            }
            let before = index;
            let after = index;
            while (values[(before + SAMPLES) % SAMPLES] === null) {
                before--;
            }
            while (values[after % SAMPLES] === null) {
                after++;
            }
            const share = (index - before) / (after - before);
            return values[(before + SAMPLES) % SAMPLES] * (1 - share) + values[after % SAMPLES] * share;
        });
    }

    function series(values) {
        const result = [];
        for (let harmonic = 0; harmonic <= HARMONICS; harmonic++) {
            let cosine = 0;
            let sine = 0;
            values.forEach(function (value, index) {
                const angle = 2 * Math.PI * harmonic * (index + 0.5) / SAMPLES;
                cosine += value * Math.cos(angle);
                sine += value * Math.sin(angle);
            });
            const scale = (harmonic ? 2 : 1) / SAMPLES;
            result.push({ cosine: cosine * scale, sine: sine * scale });
        }
        return result;
    }

    // options: { geometry, legs } of QuadrupedKinematics and
    // masses { upper, lower, foot } of one leg.
    function create(options) {
        const geometry = options.geometry;
        const masses = options.masses;
        const legMass = masses.upper + masses.lower + masses.foot;
        const corners = options.legs.map(function (leg) {
            return { x: leg.x * geometry.hipX, z: leg.z * geometry.hipZ };
        });
        const settings = Object.assign({}, defaults);
        const state = {};
        let plan = null;
        let planKey = '';
        let pathKey = '';

        function reset() {
            Object.assign(state, { pitch: 0, roll: 0, pitchRate: 0, rollRate: 0, steer: 0, blend: 0, sway: 0, center: 0, change: 0 });
            plan = null;
            planKey = '';
            pathKey = '';
        }

        // Ends the sway at once, as before the start of a walk. The caller keeps
        // the feet where they are.
        function rest() {
            state.blend = state.sway = state.center = state.change = 0;
            pathKey = '';
        }

        // The part of the cycle that a foot of the trot stands on the ground.
        function trotDuty(pattern, frequency) {
            return Math.max(pattern.duty, 1 - settings.diagonalSeconds * frequency);
        }

        // Moment (kg m) of one leg about its hip along Z, from the leg angles.
        function legMoment(z, y) {
            const l1 = geometry.upperLength;
            const l2 = geometry.lowerLength;
            const cosine = clamp((z * z + y * y - l1 * l1 - l2 * l2) / (2 * l1 * l2), 1);
            const bend = Math.acos(cosine);
            const hip = Math.atan2(z, -y) - Math.atan2(l2 * Math.sin(bend), l1 + l2 * cosine);
            const knee = l1 * Math.sin(hip);
            return masses.upper * knee / 2 + masses.lower * (knee + z) / 2 + masses.foot * z;
        }

        // Where the centre of mass has to be at this moment of the cycle. A
        // pendulum of the given height falls away from its support point, so
        // the faster a harmonic is, the less the mass has to move for it.
        function plannedCenter(cycle, frequency, stride) {
            let center = 0;
            for (let harmonic = 0; harmonic <= HARMONICS; harmonic++) {
                const angle = 2 * Math.PI * harmonic * cycle;
                const rate = 2 * Math.PI * harmonic * frequency;
                const share = 1 / (1 + rate * rate * settings.height / GRAVITY);
                const line = plan.line[harmonic];
                const inside = plan.inside[harmonic];
                center += share * (Math.cos(angle) * (stride * line.cosine + settings.margin * inside.cosine) +
                    Math.sin(angle) * (stride * line.sine + settings.margin * inside.sine));
            }
            return center;
        }

        // Changes the targets of the gait generator in place.
        // gait: state of the gait generator; pattern: its gait pattern;
        // body: { mass, x, rotation, angularVelocity } of the chassis, and
        // optionally `level`, the least part (0 to 1) of the levelling.
        function update(dt, targets, gait, pattern, stride, frequency, body) {
            const tilt = attitude(body.rotation);
            const spin = body.angularVelocity;
            const measured = {
                pitch: tilt.pitch,
                roll: tilt.roll,
                pitchRate: spin.x * Math.cos(tilt.yaw) - spin.z * Math.sin(tilt.yaw),
                rollRate: spin.x * Math.sin(tilt.yaw) + spin.z * Math.cos(tilt.yaw)
            };
            for (const name of Object.keys(measured)) {
                state[name] += (measured[name] - state[name]) * dt / (settings.tiltFilter + dt);
            }

            // The blend stays at 1 until the last foot is home, so the robot
            // does not tip over the last steps of a walk.
            const walking = Boolean(pattern) && !(gait.settled && gait.scale === 0);
            state.blend = Math.min(1, Math.max(0, state.blend + (walking ? dt : -dt) / settings.blendSeconds));
            const blend = state.blend * state.blend * (3 - 2 * state.blend);
            const levelling = Math.max(blend, body.level || 0);
            if (walking) {
                const key = gait.gait + gait.duty;
                if (key !== planKey) {
                    plan = supportPlan(pattern, gait.duty);
                    planKey = key;
                }
            }

            const heading = clamp(-settings.line * body.x, settings.lineLimit);
            const steer = clamp(settings.steer * (heading - tilt.yaw), settings.steerLimit);
            state.steer += (steer - state.steer) * dt / (settings.steerFilter + dt);
            targets.forEach(function (target, leg) {
                target.relativeZ *= 1 - state.steer * corners[leg].x;
            });

            if (walking) {
                // The knees point backwards, so the centre of mass lies behind
                // the middle of the body. The sway that puts it in its place
                // also changes the leg angles: a few rounds find it.
                const planned = plannedCenter(gait.cycle, frequency, stride * gait.scale * gait.scale * (3 - 2 * gait.scale));
                const path = [planKey, frequency, stride].join();
                if (pathKey && path !== pathKey) {
                    state.change = state.center - planned;
                }
                pathKey = path;
                state.change -= state.change * dt / (settings.changeFilter + dt);
                const center = planned + state.change;
                state.center = center;
                const total = body.mass + 4 * legMass;
                for (let round = 0; round < 4; round++) {
                    const moment = targets.reduce(function (sum, target) {
                        return sum + legMoment(target.relativeZ - state.sway,
                            geometry.footHeight - geometry.hipHeight + target.lift);
                    }, 0);
                    state.sway = center - moment / total;
                }
            }
            targets.forEach(function (target, leg) {
                const corner = corners[leg];
                const height = corner.x * state.roll - corner.z * state.pitch;
                const rate = corner.x * state.rollRate - corner.z * state.pitchRate;
                target.relativeZ -= blend * state.sway;
                target.lift += levelling * clamp(settings.level * height + settings.levelRate * rate, settings.levelLimit);
            });
            return targets;
        }

        reset();
        return { settings: settings, state: state, reset: reset, rest: rest, trotDuty: trotDuty, update: update };
    }

    return { create: create, attitude: attitude, defaults: defaults };
})();
