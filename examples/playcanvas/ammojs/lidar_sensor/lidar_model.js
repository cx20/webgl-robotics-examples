// A 2D LiDAR as a model, without Babylon.js or Havok: when each beam of the
// turning head fires, and what the sensor reports for the distance that a ray
// has found.
//
// The distance itself comes from the physics engine. What is a model here is
// the sensor: its range, its noise and the returns that it loses. No light is
// simulated.
const LidarModel = (function () {
    const defaults = {
        // Beams in one turn of the head, and turns of the head in a second.
        rays: 360,
        scanRate: 10,
        // Nearer or farther than this the sensor reports nothing (m).
        minRange: 0.15,
        maxRange: 10,
        // Standard deviation of the reported distance (m).
        noise: 0.01,
        // A surface that the beam meets flatter than this, measured from the
        // normal of the surface (rad), sends no light back.
        grazing: 80 * Math.PI / 180,
        seed: 1
    };

    function create(options) {
        const config = Object.assign({}, defaults, options || {});
        let state = config.seed >>> 0;
        let clock = 0;
        let fired = 0;
        let spare = null;

        // Random numbers that are the same in every run (mulberry32).
        function random() {
            state = (state + 0x6D2B79F5) >>> 0;
            let value = state;
            value = Math.imul(value ^ (value >>> 15), value | 1);
            value ^= value + Math.imul(value ^ (value >>> 7), value | 61);
            return ((value ^ (value >>> 14)) >>> 0) / 4294967296;
        }

        // A number from the normal distribution (Box-Muller).
        function gauss() {
            if (spare !== null) {
                const value = spare;
                spare = null;
                return value;
            }
            const radius = Math.sqrt(-2 * Math.log(1 - random()));
            const angle = 2 * Math.PI * random();
            spare = radius * Math.sin(angle);
            return radius * Math.cos(angle);
        }

        // The angle of a beam from the forward direction of the sensor.
        function beamAngle(index) {
            return 2 * Math.PI * (index % config.rays) / config.rays;
        }

        // The beams that fire in the next dt seconds. Beam n fires at
        // (n + 1) / (rays * scanRate); `fraction` is how far into the step,
        // from 0 (its start) to 1 (its end).
        function advance(dt) {
            const rate = config.rays * config.scanRate;
            const due = Math.floor((clock + dt) * rate + 1e-9);
            const beams = [];
            for (let n = fired; n < due; n++) {
                const index = n % config.rays;
                beams.push({
                    index: index,
                    angle: beamAngle(index),
                    fraction: Math.min(1, Math.max(0, ((n + 1) / rate - clock) / dt)),
                    last: index === config.rays - 1
                });
            }
            fired = due;
            clock += dt;
            return beams;
        }

        // What the sensor reports for a surface at `distance` (null: nothing
        // within reach) that the beam meets with `cosine` between the beam and
        // the normal of the surface.
        function measure(distance, cosine) {
            if (distance === null || distance === undefined || distance > config.maxRange) {
                return { range: null, reason: 'range' };
            }
            if (distance < config.minRange) {
                return { range: null, reason: 'near' };
            }
            if (cosine < Math.cos(config.grazing)) {
                return { range: null, reason: 'grazing' };
            }
            const range = config.noise > 0 ? distance + config.noise * gauss() : distance;
            return { range: Math.max(config.minRange, range), reason: '' };
        }

        return {
            config: config,
            beamAngle: beamAngle,
            advance: advance,
            measure: measure,
            gauss: gauss,
            get clock() { return clock; },
            get fired() { return fired; }
        };
    }

    // A pose between two poses, for the beam that fires between two steps.
    function between(a, b, fraction) {
        const turn = Math.atan2(Math.sin(b.yaw - a.yaw), Math.cos(b.yaw - a.yaw));
        return {
            x: a.x + (b.x - a.x) * fraction,
            z: a.z + (b.z - a.z) * fraction,
            yaw: a.yaw + turn * fraction
        };
    }

    // Where a beam ended, for a sensor at `pose`.
    function endpoint(pose, angle, range) {
        const heading = pose.yaw + angle;
        return { x: pose.x - Math.sin(heading) * range, z: pose.z - Math.cos(heading) * range };
    }

    return { defaults: defaults, create: create, between: between, endpoint: endpoint };
})();
