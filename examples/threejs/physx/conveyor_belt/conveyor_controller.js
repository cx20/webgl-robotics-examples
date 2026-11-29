// Line control of the conveyor: belt speed, box feed and stopping at the station.
// Lengths are in metres, speeds in m/s and accelerations in m/s^2.
const Conveyor = (function () {
    // Each scenario sets the acceleration limit of the belts, the friction
    // between box and belt, and the box mass (kg).
    const SCENARIOS = [
        { key: 'normal', name: 'Normal', acceleration: 2, friction: 0.6, mass: 2 },
        { key: 'hard-stop', name: 'Hard stop', acceleration: 20, friction: 0.6, mass: 2 },
        { key: 'low-friction', name: 'Low friction', acceleration: 2, friction: 0.15, mass: 2 },
        { key: 'heavy', name: 'Heavy boxes, hard stop', acceleration: 20, friction: 0.6, mass: 10 }
    ];
    // Braking onto the station: share of the acceleration limit that the
    // braking curve uses, and the gain (1/s) of the final approach.
    const BRAKING_SHARE = 0.95;
    const APPROACH_GAIN = 60;

    function clamp(value, minimum, maximum) {
        return Math.min(Math.max(value, minimum), maximum);
    }

    // Highest acceleration that friction can give a box on a level belt.
    function slipLimit(friction, gravity) {
        return friction * gravity;
    }

    // Distance travelled while stopping from a speed.
    function stoppingDistance(speed, deceleration) {
        return speed * speed / (2 * deceleration);
    }

    // Belt travel from the start of braking to the stop on the station. The
    // braking curve uses a share of the acceleration limit and ends in a
    // proportional approach.
    function brakingDistance(speed, acceleration) {
        const braking = BRAKING_SHARE * acceleration;
        const offset = braking / (2 * APPROACH_GAIN);
        return (speed + offset) * (speed + offset) / (2 * braking);
    }

    // How far a box slides past the station when the belt brakes harder than
    // friction can hold the box.
    function slideDistance(speed, acceleration, friction, gravity) {
        const limit = slipLimit(friction, gravity);
        return BRAKING_SHARE * acceleration > limit
            ? stoppingDistance(speed, limit) - brakingDistance(speed, acceleration) : 0;
    }

    // The main belt runs at `speed`; the infeed belt runs at `ratio` times
    // that, so both stop and start together and the boxes keep their spacing.
    class LineController {
        constructor(options) {
            this.speedTarget = options.speed;
            this.ratio = options.ratio;
            this.acceleration = options.acceleration;
            // Belt travel from the sensor to the station.
            this.stationDistance = options.stationDistance;
            this.dwellSeconds = options.dwellSeconds;
            // Distance between boxes on the infeed belt.
            this.pitch = options.pitch;
            this.indexing = true;
            this.state = 'RUN';
            this.speed = 0;
            this.travel = 0;
            this.remaining = 0;
            this.dwell = 0;
            this.blocked = false;
            // A box is due as soon as the line starts.
            this.sinceFeed = options.pitch;
            this.stops = 0;
        }

        get infeedSpeed() {
            return this.speed * this.ratio;
        }

        // True when a box is due on the infeed belt. Call `fed()` once it is placed.
        get feedDue() {
            return this.sinceFeed >= this.pitch;
        }

        fed() {
            this.sinceFeed -= this.pitch;
        }

        // Advances the line by one step. `blocked` is the state of the sensor.
        // Returns 'stopped' when a box has been stopped at the station and
        // 'released' when the line starts again.
        update(dt, blocked) {
            let event = null;
            const step = this.acceleration * dt;
            // A box reaches the sensor: plan the stop at the station.
            if (this.state === 'RUN' && this.indexing && blocked && !this.blocked) {
                this.state = 'INDEX';
                this.remaining = this.stationDistance;
            }
            if (this.state === 'RUN') {
                this.speed += clamp(this.speedTarget - this.speed, -step, step);
            } else if (this.state === 'INDEX') {
                // Keep the speed until the braking curve is reached. Close to
                // the station the curve turns into a proportional approach
                // with the same slope, so the belt settles without chatter.
                const distance = Math.max(this.remaining, 0);
                const braking = BRAKING_SHARE * this.acceleration;
                const offset = braking / (2 * APPROACH_GAIN);
                const desired = Math.min(this.speedTarget,
                    distance <= offset / APPROACH_GAIN ? APPROACH_GAIN * distance
                        : Math.sqrt(2 * braking * distance) - offset);
                this.speed += clamp(desired - this.speed, -step, step);
                this.remaining -= this.speed * dt;
                if (this.remaining < 1e-6 && this.speed < 1e-4) {
                    this.speed = 0;
                    this.state = 'DWELL';
                    this.dwell = 0;
                    this.stops++;
                    // Belt travel past the station, when the sensor came too
                    // late for the speed and the acceleration limit.
                    this.beltOvershoot = Math.max(0, -this.remaining);
                    event = 'stopped';
                }
            } else {
                this.dwell += dt;
                if (this.dwell >= this.dwellSeconds) {
                    this.state = 'RUN';
                    event = 'released';
                }
            }
            this.blocked = blocked;
            this.travel += this.speed * dt;
            this.sinceFeed += this.infeedSpeed * dt;
            return event;
        }
    }

    return {
        SCENARIOS: SCENARIOS,
        LineController: LineController,
        slipLimit: slipLimit,
        stoppingDistance: stoppingDistance,
        brakingDistance: brakingDistance,
        slideDistance: slideDistance
    };
})();
