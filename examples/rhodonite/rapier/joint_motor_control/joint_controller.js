// Reference generation and control laws for one joint.
// Angles are in degrees and rates in degrees per second.
export const JointControl = (function () {
    // A, B and C turn the reference into a speed command for the Hinge motor.
    // D uses the same motor with a tighter position loop in the sample.
    const MODES = [
        { key: 'velocity', label: 'A', name: 'Velocity only' },
        { key: 'position', label: 'B', name: 'Position' },
        { key: 'feedforward', label: 'C', name: 'Position + feed-forward' },
        { key: 'native', label: 'D', name: 'Tight Hinge servo' }
    ];
    const PROFILES = [
        { key: 'sine', name: 'Sine wave' },
        { key: 'quintic', name: 'Smooth move (quintic)' },
        { key: 'trapezoid', name: 'Trapezoidal speed' },
        { key: 'step', name: 'Step' }
    ];
    // Limits of the reference motion.
    const SPEED = 90;
    const ACCELERATION = 360;
    const MOVE_MIN_SECONDS = 0.4;
    // Trapezoidal profile: share of the acceleration limit used for braking,
    // and the gain (1/s) of the final approach to the target.
    const BRAKING_SHARE = 0.95;
    const APPROACH_GAIN = 60;
    // Sine reference: amplitude, period and the time over which it fades in.
    const SINE_AMPLITUDE = 40;
    const SINE_PERIOD = 4;
    const SINE_RAMP_SECONDS = 2;

    function clamp(value, minimum, maximum) {
        return Math.min(Math.max(value, minimum), maximum);
    }

    // Starts and ends with zero velocity and zero acceleration.
    function smootherstep(t) {
        const x = clamp(t, 0, 1);
        return x * x * x * (x * (6 * x - 15) + 10);
    }

    // Duration of a rest-to-rest quintic move inside the speed and
    // acceleration limits. The quintic peaks at 1.875 times its mean speed
    // and at 5.7735 times distance / duration^2.
    function quinticSeconds(distance) {
        return Math.max(MOVE_MIN_SECONDS, 1.875 * distance / SPEED,
            Math.sqrt(5.7735 * distance / ACCELERATION));
    }

    // The reference that all joints are asked to follow: an angle and its rate.
    class Reference {
        constructor(angle, minimum, maximum) {
            this.minimum = minimum;
            this.maximum = maximum;
            this.profile = 'quintic';
            this.goal = angle;
            this.angle = angle;
            this.rate = 0;
            // The point-to-point part of the reference. The sine is added to it.
            this.base = angle;
            this.baseRate = 0;
            this.move = null;
            this.sineTime = 0;
        }

        // Where the point-to-point motion is heading. The sine needs room for
        // its amplitude inside the joint limits.
        target() {
            const margin = this.profile === 'sine' ? SINE_AMPLITUDE : 0;
            return clamp(this.goal, this.minimum + margin, this.maximum - margin);
        }

        setGoal(goal) {
            this.goal = clamp(goal, this.minimum, this.maximum);
            this.startMove();
        }

        // A new profile takes over from the current angle and rate.
        setProfile(profile) {
            if (profile === this.profile) {
                return;
            }
            this.profile = profile;
            this.base = this.angle;
            this.baseRate = this.rate;
            this.sineTime = 0;
            this.startMove();
        }

        // Quintic move of the base toward the target. The rate at the start
        // of the move is blended out, so a move can interrupt another one.
        startMove() {
            this.move = {
                from: this.base,
                rate: this.baseRate,
                to: this.target(),
                seconds: quinticSeconds(Math.abs(this.target() - this.base)),
                elapsed: 0
            };
        }

        // True once the point-to-point motion has arrived.
        get settled() {
            if (this.profile === 'trapezoid') {
                return this.base === this.target() && this.baseRate === 0;
            }
            return this.profile === 'step' || !this.move;
        }

        updateBase(dt) {
            const target = this.target();
            if (this.profile === 'step') {
                this.base = target;
                this.baseRate = 0;
            } else if (this.profile === 'trapezoid') {
                // Accelerate toward the highest speed from which the joint can
                // still brake onto the target. Close to the target the braking
                // curve turns into a proportional approach with the same slope,
                // so the speed settles without chatter.
                const error = target - this.base;
                const distance = Math.abs(error);
                const braking = BRAKING_SHARE * ACCELERATION;
                const offset = braking / (2 * APPROACH_GAIN);
                const desired = Math.sign(error) * Math.min(SPEED,
                    distance <= offset / APPROACH_GAIN ? APPROACH_GAIN * distance
                        : Math.sqrt(2 * braking * distance) - offset);
                this.baseRate += clamp(desired - this.baseRate,
                    -ACCELERATION * dt, ACCELERATION * dt);
                this.base += this.baseRate * dt;
                if (Math.abs(target - this.base) < 1e-6 && Math.abs(this.baseRate) < 1e-3) {
                    this.base = target;
                    this.baseRate = 0;
                }
            } else if (this.move) {
                const move = this.move;
                move.elapsed = Math.min(move.seconds, move.elapsed + dt);
                const progress = move.elapsed / move.seconds;
                // The initial rate decays linearly to zero over the move.
                const from = move.from + move.rate * move.elapsed * (1 - progress / 2);
                const base = from + (move.to - from) * smootherstep(progress);
                this.baseRate = (base - this.base) / dt;
                this.base = base;
                if (progress >= 1) {
                    this.baseRate = 0;
                    this.move = null;
                }
            }
        }

        update(dt) {
            const previous = this.angle;
            this.updateBase(dt);
            let angle = this.base;
            if (this.profile === 'sine') {
                this.sineTime += dt;
                angle += smootherstep(this.sineTime / SINE_RAMP_SECONDS) * SINE_AMPLITUDE *
                    Math.sin(2 * Math.PI * this.sineTime / SINE_PERIOD);
            }
            this.angle = clamp(angle, this.minimum, this.maximum);
            // A step has no finite rate, so there is nothing to feed forward.
            this.rate = this.profile === 'step' ? 0 : (this.angle - previous) / dt;
        }
    }

    // Motor speed command of control mode A, B or C.
    //   velocity:    follow the reference rate and ignore the angle
    //   position:    drive the angle error to zero
    //   feedforward: follow the reference rate and correct the angle error
    function command(mode, reference, measured, gain, maximumSpeed) {
        const correction = gain * (reference.angle - measured);
        const speed = mode === 'velocity' ? reference.rate
            : mode === 'position' ? correction
                : reference.rate + correction;
        return clamp(speed, -maximumSpeed, maximumSpeed);
    }

    return {
        MODES: MODES,
        PROFILES: PROFILES,
        SPEED: SPEED,
        ACCELERATION: ACCELERATION,
        SINE_AMPLITUDE: SINE_AMPLITUDE,
        SINE_PERIOD: SINE_PERIOD,
        Reference: Reference,
        command: command,
        smootherstep: smootherstep
    };
})();
