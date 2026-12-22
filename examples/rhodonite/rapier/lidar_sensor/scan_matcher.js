// Finds where the robot is by laying a scan over the map, without Babylon.js
// or Havok.
//
// The odometry says how the robot moved since the last scan. The scan matcher
// takes that as its guess, and shifts and turns the whole scan until its
// points lie on the walls of the map. What is left between the odometry and
// the result is the correction: a shift and a turn that takes a pose of the
// odometry to a pose in the map. It changes little from one scan to the next,
// and adds up to the drift of the wheels.
const ScanMatcher = (function () {
    const defaults = {
        // A cell is taken for a wall when so many beams ended in it, and at
        // least this share of what the busiest cell across the wall has,
        // within so many cells. The log odds of the map would not do: the
        // beams free the near side of a wall and not its far side, so a noisy
        // wall lies too far out, and a pose that follows it creeps while the
        // robot stands.
        wallHits: 2,
        wallShare: 0.5,
        wallAcross: 2,
        // A point this far from a wall counts for exp(-1/2) of a point on it
        // (m). Farther than `reach` it counts for nothing.
        spread: 0.05,
        reach: 0.3,
        // How far the odometry is trusted over one scan (m and rad). It
        // decides where the walls do not: along a wall that stands alone.
        // Wheels that slip on a floor with a friction of 0.12 are off by up to
        // 38 mm and 3.9 deg in a scan, and the walls outweigh this easily.
        trust: 0.02,
        trustTurn: 1 * Math.PI / 180,
        // How much a point that misses its wall is off (of a full hit of 1).
        missDeviation: 0.3,
        // The part of the wall around a cell that gives its direction (cells
        // to each side), and how many times larger the spread along the wall
        // has to be than the one across it for the wall to have a direction.
        wallSpan: 5,
        wallShape: 3,
        iterations: 12,
        // A match is used when at least this share of the points that should
        // lie on walls does, and when there are so many points and wall cells.
        accept: 0.5,
        minimumPoints: 40,
        minimumCells: 40
    };

    // A correction {x, z, yaw} takes a pose of the odometry to the map.
    function identity() {
        return { x: 0, z: 0, yaw: 0 };
    }
    function wrap(angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }
    // A turn by `yaw` as headings turn: direction(h) becomes direction(h + yaw).
    function turn(yaw, x, z) {
        const cos = Math.cos(yaw);
        const sin = Math.sin(yaw);
        return { x: x * cos + z * sin, z: z * cos - x * sin };
    }
    function apply(correction, pose) {
        if (correction.x === 0 && correction.z === 0 && correction.yaw === 0) {
            return { x: pose.x, z: pose.z, yaw: pose.yaw };
        }
        const point = turn(correction.yaw, pose.x, pose.z);
        return { x: correction.x + point.x, z: correction.z + point.z, yaw: wrap(correction.yaw + pose.yaw) };
    }
    // The correction that takes the odometry pose `from` to the map pose `to`.
    function correctionBetween(from, to) {
        const yaw = wrap(to.yaw - from.yaw);
        const point = turn(yaw, from.x, from.z);
        return { x: to.x - point.x, z: to.z - point.z, yaw: yaw };
    }

    function create(options) {
        const config = Object.assign({}, defaults, options || {});
        // For every cell of the map: the squared distance to the nearest wall
        // cell and which one that is, and how much a point here counts.
        let near = null;
        let nearest = null;
        let level = null;
        // For every wall cell the normal of its wall, or (0, 0) where it has
        // no single direction: at a corner or a lone cell.
        let normalX = null;
        let normalZ = null;
        let walls = [];

        function readMap(grid) {
            const columns = grid.columns;
            const rows = grid.rows;
            const size = columns * rows;
            if (!near || near.length !== size) {
                near = new Float32Array(size);
                nearest = new Int32Array(size);
                level = new Float32Array(size);
                normalX = new Float32Array(size);
                normalZ = new Float32Array(size);
            }
            const limit = config.reach * config.reach;
            near.fill(limit);
            nearest.fill(-1);
            level.fill(0);
            walls = [];
            for (let r = 0; r < rows; r++) {
                for (let c = 0; c < columns; c++) {
                    if (grid.hitsAt(c, r) >= config.wallHits) {
                        findNormal(grid, c, r);
                        if (isMiddle(grid, c, r)) {
                            walls.push(r * columns + c);
                        }
                    }
                }
            }
            const span = Math.floor(config.reach / grid.cell);
            for (const wall of walls) {
                const c = wall % columns;
                const r = (wall - c) / columns;
                for (let j = Math.max(0, r - span); j <= Math.min(rows - 1, r + span); j++) {
                    for (let i = Math.max(0, c - span); i <= Math.min(columns - 1, c + span); i++) {
                        const square = ((i - c) * (i - c) + (j - r) * (j - r)) * grid.cell * grid.cell;
                        const at = j * columns + i;
                        if (square < near[at]) {
                            near[at] = square;
                            nearest[at] = wall;
                        }
                    }
                }
            }
            for (let at = 0; at < size; at++) {
                if (nearest[at] >= 0) {
                    level[at] = Math.exp(-near[at] / (2 * config.spread * config.spread));
                }
            }
        }

        // The direction in which the ends of the beams around this cell lie
        // closest together: the short axis of their spread.
        function findNormal(grid, c, r) {
            const wall = r * grid.columns + c;
            const span = config.wallSpan;
            let count = 0, sx = 0, sz = 0, xx = 0, xz = 0, zz = 0;
            for (let j = -span; j <= span; j++) {
                for (let i = -span; i <= span; i++) {
                    const hits = grid.hitsAt(c + i, r + j);
                    if (hits >= config.wallHits) {
                        count += hits;
                        sx += hits * i; sz += hits * j;
                        xx += hits * i * i; xz += hits * i * j; zz += hits * j * j;
                    }
                }
            }
            xx = xx / count - sx * sx / count / count;
            xz = xz / count - sx * sz / count / count;
            zz = zz / count - sz * sz / count / count;
            const middle = (xx + zz) / 2;
            const half = Math.hypot((xx - zz) / 2, xz);
            normalX[wall] = 0;
            normalZ[wall] = 0;
            if (half > 0 && middle + half > config.wallShape * (middle - half)) {
                const along = Math.atan2(2 * xz, xx - zz) / 2;
                normalX[wall] = -Math.sin(along);
                normalZ[wall] = Math.cos(along);
            }
        }

        // Whether the cell lies in the middle of its wall and not at the edge
        // of the noise around it. Only the cells across the wall are asked:
        // along it, how many beams end in a cell depends on the distance.
        function isMiddle(grid, c, r) {
            const wall = r * grid.columns + c;
            const hits = grid.hitsAt(c, r);
            for (let n = -config.wallAcross; n <= config.wallAcross; n++) {
                const i = Math.round(n * normalX[wall]);
                const j = Math.round(n * normalZ[wall]);
                if (hits < config.wallShare * grid.hitsAt(c + i, r + j)) {
                    return false;
                }
            }
            return true;
        }

        // Gauss-Newton on what each point misses to a full hit, read between
        // the cells of the map (as in Hector SLAM, Kohlbrecher et al. 2011).
        // A point pulls the scan only along the normal of its wall: at the end
        // of the known part of a wall it would otherwise pull it back.
        function refine(grid, points, pivot) {
            const columns = grid.columns;
            const rows = grid.rows;
            const levelAt = function (c, r) {
                return c >= 0 && c < columns && r >= 0 && r < rows ? level[r * columns + c] : 0;
            };
            const at = { x: 0, z: 0, yaw: 0, share: 0, expected: 0 };
            const weight = 1 / (config.missDeviation * config.missDeviation);
            const hold = 1 / (config.trust * config.trust);
            const holdTurn = 1 / (config.trustTurn * config.trustTurn);
            let last = false;
            for (let round = 0; ; round++) {
                const cos = Math.cos(at.yaw);
                const sin = Math.sin(at.yaw);
                // The odometry pulls toward its guess, which is (0, 0, 0).
                let a = hold, b = 0, d = 0, e = hold, f = 0, g = holdTurn;
                let u = -hold * at.x, v = -hold * at.z, w = -holdTurn * at.yaw;
                let on = 0;
                let expected = 0;
                for (const point of points) {
                    const dx = point.x - pivot.x;
                    const dz = point.z - pivot.z;
                    const rx = dx * cos + dz * sin;
                    const rz = dz * cos - dx * sin;
                    const x = pivot.x + rx + at.x;
                    const z = pivot.z + rz + at.z;
                    const column = grid.column(x);
                    const row = grid.row(z);
                    const wall = grid.contains(column, row) ? nearest[row * columns + column] : -1;
                    if (wall < 0) {
                        // Nothing near. In free space the point is wrong; where
                        // the map is still empty it is new and says nothing.
                        expected += grid.stateAt(column, row) === 'free' ? 1 : 0;
                        continue;
                    }
                    expected++;
                    const px = (x - grid.config.minX) / grid.cell - 0.5;
                    const pz = (z - grid.config.minZ) / grid.cell - 0.5;
                    const c = Math.floor(px);
                    const r = Math.floor(pz);
                    const s = px - c;
                    const t = pz - r;
                    const l00 = levelAt(c, r), l10 = levelAt(c + 1, r);
                    const l01 = levelAt(c, r + 1), l11 = levelAt(c + 1, r + 1);
                    const value = (l00 * (1 - s) + l10 * s) * (1 - t) + (l01 * (1 - s) + l11 * s) * t;
                    on += value > 0.5 ? 1 : 0;
                    let gx = ((l10 - l00) * (1 - t) + (l11 - l01) * t) / grid.cell;
                    let gz = ((l01 - l00) * (1 - s) + (l11 - l10) * s) / grid.cell;
                    if (normalX[wall] !== 0 || normalZ[wall] !== 0) {
                        const across = gx * normalX[wall] + gz * normalZ[wall];
                        gx = across * normalX[wall];
                        gz = across * normalZ[wall];
                    }
                    // How the point moves when the scan turns: (rz, -rx).
                    const gy = gx * rz - gz * rx;
                    const miss = (1 - value) * weight;
                    a += gx * gx * weight; b += gx * gz * weight; d += gx * gy * weight;
                    e += gz * gz * weight; f += gz * gy * weight; g += gy * gy * weight;
                    u += gx * miss; v += gz * miss; w += gy * miss;
                }
                at.expected = expected;
                at.share = expected ? on / expected : 0;
                if (last || round === config.iterations) {
                    return at;
                }
                // The step solves [a b d; b e f; d f g] step = [u v w].
                const ca = e * g - f * f, cb = d * f - b * g, cd = b * f - d * e;
                const det = a * ca + b * cb + d * cd;
                const stepX = (ca * u + cb * v + cd * w) / det;
                const stepZ = (cb * u + (a * g - d * d) * v + (b * d - a * f) * w) / det;
                const stepYaw = (cd * u + (b * d - a * f) * v + (a * e - b * b) * w) / det;
                const shift = Math.hypot(stepX, stepZ);
                const scale = Math.min(1, 0.05 / Math.max(1e-12, shift), 0.02 / Math.max(1e-12, Math.abs(stepYaw)));
                at.x += stepX * scale;
                at.z += stepZ * scale;
                at.yaw += stepYaw * scale;
                // One more round counts the points where the scan now lies.
                last = shift < 1e-5 && Math.abs(stepYaw) < 1e-5;
            }
        }

        // Shifts and turns `points` ({x, z} in the map, where the guess puts
        // them) about `pivot`, the place of the sensor. Returns the shift and
        // the turn, and whether the scan fits the map well enough to use them.
        function match(grid, points, pivot) {
            readMap(grid);
            if (walls.length < config.minimumCells) {
                return { x: 0, z: 0, yaw: 0, share: 0, expected: 0, accepted: false, reason: 'no map yet' };
            }
            const result = refine(grid, points, pivot);
            result.accepted = result.expected >= config.minimumPoints && result.share >= config.accept;
            result.reason = result.accepted ? ''
                : result.expected < config.minimumPoints ? 'too few points on the map' : 'poor fit';
            return result;
        }

        return { config: config, match: match };
    }

    return { defaults: defaults, create: create, identity: identity, apply: apply,
        correctionBetween: correctionBetween, wrap: wrap };
})();
