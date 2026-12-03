// Which way to drive, from the occupancy grid alone, without Babylon.js or
// Havok. This is the Vector Field Histogram in its "plus" form (Ulrich and
// Borenstein, 1998), with a yes or no for each direction.
//
// The robot is taken as a disc around the sensor. Every occupied cell near it
// closes the directions in which that disc, grown by a safety margin, would
// touch the cell. Of the directions that stay open, the one is taken that
// costs least: near the bearing of the goal, near the present heading and near
// the direction taken last time.
const ObstacleAvoidance = (function () {
    const defaults = {
        sectors: 72,
        // Cells farther than this from the sensor are not looked at (m).
        window: 3.0,
        // Radius of the disc of the robot around the sensor, and the safety
        // margin around it (m).
        radius: 0.75,
        margin: 0.10,
        // Weights of the three terms of the cost.
        target: 5,
        heading: 2,
        previous: 2
    };

    function wrap(angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    // grid: an OccupancyGrid. centre: the sensor {x, z}. heading: the yaw of
    // the robot. bearing: the yaw toward the goal, and goalDistance: how far
    // the goal is. previous: the direction taken last time, or null.
    function plan(grid, centre, heading, bearing, goalDistance, previous, options) {
        const config = Object.assign({}, defaults, options || {});
        const width = 2 * Math.PI / config.sectors;
        const closed = new Uint8Array(config.sectors);
        const reach = config.radius + config.margin;
        // A cell behind the goal does not stand in the way to it.
        const limit = Math.min(config.window, goalDistance + reach);
        const cells = Math.ceil(config.window / grid.cell);
        const c0 = grid.column(centre.x);
        const r0 = grid.row(centre.z);
        const forward = { x: -Math.sin(heading), z: -Math.cos(heading) };
        let nearest = Infinity;
        let ahead = Infinity;
        for (let r = r0 - cells; r <= r0 + cells; r++) {
            for (let c = c0 - cells; c <= c0 + cells; c++) {
                if (grid.stateAt(c, r) !== 'occupied') {
                    continue;
                }
                const point = grid.centre(c, r);
                const dx = point.x - centre.x;
                const dz = point.z - centre.z;
                const distance = Math.hypot(dx, dz);
                if (distance > config.window) {
                    continue;
                }
                nearest = Math.min(nearest, distance);
                // The cells in the lane that the disc sweeps straight ahead.
                const along = dx * forward.x + dz * forward.z;
                const across = Math.abs(dx * forward.z - dz * forward.x);
                if (along > 0 && across < reach) {
                    ahead = Math.min(ahead, along - Math.sqrt(Math.max(0, reach * reach - across * across)));
                }
                if (distance > limit) {
                    continue;
                }
                const direction = Math.atan2(-dx, -dz);
                const spread = distance <= reach ? Math.PI / 2 : Math.asin(reach / distance);
                // A direction is closed when the middle of its sector is.
                const first = Math.ceil((direction - spread + 4 * Math.PI) / width - 0.5);
                const last = Math.floor((direction + spread + 4 * Math.PI) / width - 0.5);
                for (let s = first; s <= last; s++) {
                    closed[s % config.sectors] = 1;
                }
            }
        }
        const sectorOf = function (angle) {
            return Math.floor((wrap(angle) + 4 * Math.PI) / width) % config.sectors;
        };
        const cost = function (angle) {
            return config.target * Math.abs(wrap(angle - bearing)) +
                config.heading * Math.abs(wrap(angle - heading)) +
                config.previous * (previous === null || previous === undefined
                    ? 0 : Math.abs(wrap(angle - previous)));
        };
        let best = null;
        let bestCost = Infinity;
        if (!closed[sectorOf(bearing)]) {
            best = wrap(bearing);
            bestCost = cost(bearing);
        }
        let open = 0;
        for (let s = 0; s < config.sectors; s++) {
            if (closed[s]) {
                continue;
            }
            open++;
            const angle = wrap((s + 0.5) * width);
            const value = cost(angle);
            if (value < bestCost) {
                best = angle;
                bestCost = value;
            }
        }
        return {
            // The direction to drive in, or null when every direction is closed.
            direction: best,
            blocked: best === null,
            avoiding: best !== null && Math.abs(wrap(best - bearing)) > width / 2,
            // The nearest occupied cell (m from the sensor), and how far the
            // disc can go straight ahead before it would touch one.
            nearest: nearest,
            ahead: ahead,
            open: open,
            closed: closed
        };
    }

    return { defaults: defaults, plan: plan, wrap: wrap };
})();
