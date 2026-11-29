// Smooth Cartesian reference paths for the Delta platform. Every path starts
// and ends at rest, so stages can be chained without a velocity jump.
const DeltaTrajectory = (function () {
    function clamp01(value) {
        return Math.max(0, Math.min(1, value));
    }

    function smoothstep(value) {
        const x = clamp01(value);
        return x * x * (3 - 2 * x);
    }

    // Path parameter 0..1 over `duration` seconds with a trapezoidal speed
    // profile: linear ramps of `ramp` seconds at both ends, constant between.
    function timeLaw(time, duration, ramp) {
        const t = Math.max(0, Math.min(duration, time));
        const cruise = 1 / (duration - ramp);
        if (t < ramp) {
            return 0.5 * cruise * t * t / ramp;
        }
        if (t > duration - ramp) {
            const remaining = duration - t;
            return 1 - 0.5 * cruise * remaining * remaining / ramp;
        }
        return cruise * (t - ramp / 2);
    }

    function circle(radius, duration) {
        return {
            duration: duration,
            position: function (home, time) {
                const angle = 2 * Math.PI * timeLaw(time, duration, 1);
                return new LeftHanded.Vector3(
                    home.x + radius * Math.cos(angle),
                    home.y,
                    home.z + radius * Math.sin(angle));
            }
        };
    }

    const POLYGON_CORNERS = [[-0.06, -0.05], [0.06, -0.05], [0.06, 0.05], [-0.06, 0.05]];
    const POLYGON_EDGE_SECONDS = 2;

    const patterns = {
        CIRCLE: circle(0.07, 8),
        // Point-to-point moves along the edges, stopping at every corner.
        POLYGON: {
            duration: POLYGON_CORNERS.length * POLYGON_EDGE_SECONDS,
            position: function (home, time) {
                const progress = Math.max(0, Math.min(
                    POLYGON_CORNERS.length, time / POLYGON_EDGE_SECONDS));
                const index = Math.min(POLYGON_CORNERS.length - 1, Math.floor(progress));
                const from = POLYGON_CORNERS[index];
                const to = POLYGON_CORNERS[(index + 1) % POLYGON_CORNERS.length];
                const amount = smoothstep(progress - index);
                return new LeftHanded.Vector3(
                    home.x + from[0] + (to[0] - from[0]) * amount,
                    home.y,
                    home.z + from[1] + (to[1] - from[1]) * amount);
            }
        },
        // Two vertical cycles around the home height.
        Z_SWEEP: {
            duration: 7,
            position: function (home, time) {
                const angle = 4 * Math.PI * timeLaw(time, 7, 1);
                return new LeftHanded.Vector3(home.x, home.y + 0.05 * Math.sin(angle), home.z);
            }
        },
        PAYLOAD: circle(0.05, 7)
    };

    // States without a pattern (HOME, SUCCESS, FAIL) simply hold the home point.
    function duration(name) {
        return patterns[name] ? patterns[name].duration : 0;
    }

    function position(name, home, time) {
        return patterns[name] ? patterns[name].position(home, time) : home.clone();
    }

    return {
        smoothstep: smoothstep,
        timeLaw: timeLaw,
        duration: duration,
        position: position
    };
})();
