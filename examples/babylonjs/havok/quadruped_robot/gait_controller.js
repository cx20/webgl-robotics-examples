// Stateful gait generator. Forward is +Z, so stance feet travel toward -Z
// relative to the hips. Every stance foot shares one body-relative velocity,
// which keeps the supporting feet from fighting each other, and every swing
// foot follows a C1-continuous path that leaves and meets the ground with the
// stance velocity and zero vertical speed.
const QuadrupedGait = (function () {
    // Leg order: Front Left, Front Right, Rear Left, Rear Right.
    const patterns = {
        // Lateral-sequence crawl: RL -> FL -> RR -> FR, one foot in the air.
        crawl: { duty: 0.80, offsets: [0.50, 0.00, 0.75, 0.25] },
        // Walking trot: diagonal pairs with a short four-foot overlap.
        trot: { duty: 0.60, offsets: [0.00, 0.50, 0.50, 0.00] }
    };
    const RAMP_SECONDS = 1.2;
    const SETTLED_OFFSET = 0.002;
    const LIFT_BLEND_DISTANCE = 0.02;
    // Peak vertical foot speed allowed in swing. Short swings (high gait
    // frequency) get a lower step so the joints can still follow the path.
    const MAX_LIFT_SPEED = 1.2;

    function fraction(value) {
        return (value % 1 + 1) % 1;
    }

    function smoothstep(value) {
        return value * value * (3 - 2 * value);
    }

    function hermite(start, end, startSlope, endSlope, t) {
        const t2 = t * t;
        const t3 = t2 * t;
        return (2 * t3 - 3 * t2 + 1) * start + (t3 - 2 * t2 + t) * startSlope +
            (-2 * t3 + 3 * t2) * end + (t3 - t2) * endSlope;
    }

    function create() {
        const state = {
            gait: 'stand',
            cycle: 0,
            scale: 0,
            speed: 0,
            duty: 0,
            commandedDistance: 0,
            settled: true,
            legs: [0, 1, 2, 3].map(function () {
                return { z: 0, lift: 0, startZ: 0, swinging: false, phase: 0 };
            })
        };

        function reset() {
            state.gait = 'stand';
            state.cycle = 0;
            state.scale = 0;
            state.speed = 0;
            state.duty = 0;
            state.commandedDistance = 0;
            state.settled = true;
            state.legs.forEach(function (leg) {
                leg.z = 0;
                leg.lift = 0;
                leg.startZ = 0;
                leg.swinging = false;
                leg.phase = 0;
            });
        }

        // Every foot stands at home, as at the start of a walk. The gait then
        // speeds up from rest again. The travelled distance stays.
        function rest() {
            state.cycle = 0;
            state.scale = 0;
            state.speed = 0;
            state.duty = 0;
            state.settled = true;
            state.legs.forEach(function (leg) {
                leg.z = 0;
                leg.lift = 0;
                leg.startZ = 0;
                leg.swinging = false;
            });
        }

        // The part of the cycle that a foot stands. options.trotDuty replaces the
        // duty of the trot. A new value waits until every foot stands with the old
        // and with the new one, so no foot jumps into or out of its swing.
        function updateDuty(pattern, options) {
            const duty = state.gait === 'trot' && options.trotDuty || pattern.duty;
            const both = Math.min(duty, state.duty);
            if (!state.duty || pattern.offsets.every(function (offset) { return fraction(state.cycle + offset) < both; })) {
                state.duty = duty;
            }
            return state.duty;
        }

        // options: { gait, stride, lift, frequency, trotDuty }. A gait change is
        // applied only after the current gait has slowed to a stop with all feet
        // home.
        function update(dt, options) {
            const requested = patterns[options.gait] ? options.gait : 'stand';
            if (state.gait !== requested && state.settled) {
                state.gait = requested;
                state.cycle = 0;
                state.duty = 0;
                state.legs.forEach(function (leg) { leg.swinging = false; });
            }
            const pattern = patterns[state.gait];
            const moving = pattern && state.gait === requested;
            state.scale = Math.max(0, Math.min(1,
                state.scale + (moving ? dt : -dt) / RAMP_SECONDS));
            if (!pattern) {
                state.speed = 0;
                state.settled = true;
                return state.legs.map(function (leg) {
                    leg.lift = 0;
                    leg.phase = 0;
                    return { relativeZ: leg.z, lift: 0, phase: 0, contactExpected: true };
                });
            }
            const eased = smoothstep(state.scale);
            const stride = options.stride;
            const frequency = options.frequency;
            const duty = updateDuty(pattern, options);
            state.speed = eased * stride * frequency / duty;
            state.commandedDistance += state.speed * dt;
            state.cycle += frequency * dt;
            let settled = state.scale === 0;
            const targets = state.legs.map(function (leg, index) {
                leg.phase = fraction(state.cycle + pattern.offsets[index]);
                const stance = leg.phase < duty;
                if (stance) {
                    leg.swinging = false;
                    leg.z -= state.speed * dt;
                    leg.lift = 0;
                } else {
                    if (!leg.swinging) {
                        leg.swinging = true;
                        leg.startZ = leg.z;
                    }
                    const progress = (leg.phase - duty) / (1 - duty);
                    const touchdown = 0.5 * eased * stride;
                    const slope = -state.speed * (1 - duty) / frequency;
                    const liftFactor = Math.min(1, Math.max(eased,
                        Math.abs(touchdown - leg.startZ) / LIFT_BLEND_DISTANCE));
                    const sine = Math.sin(progress * Math.PI);
                    leg.z = hermite(leg.startZ, touchdown, slope, slope, progress);
                    const swingSeconds = (1 - duty) / frequency;
                    const lift = Math.min(options.lift, MAX_LIFT_SPEED * swingSeconds / Math.PI);
                    leg.lift = lift * liftFactor * sine * sine;
                }
                if (Math.abs(leg.z) > SETTLED_OFFSET || leg.lift > SETTLED_OFFSET) {
                    settled = false;
                }
                return {
                    relativeZ: leg.z,
                    lift: leg.lift,
                    phase: leg.phase,
                    contactExpected: stance
                };
            });
            state.settled = settled;
            return targets;
        }

        return {
            state: state,
            reset: reset,
            rest: rest,
            update: update
        };
    }

    return {
        patterns: patterns,
        create: create
    };
})();
