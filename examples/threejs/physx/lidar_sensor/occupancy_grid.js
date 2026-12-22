// An occupancy grid in log odds, without Babylon.js or Havok.
//
// Every beam that came back says two things: the cells that it crossed are
// free, and the cell where it ended is occupied. A cell adds up what the beams
// say about it. The sum is limited, so a cell can change its mind when the
// world changes.
const OccupancyGrid = (function () {
    const defaults = {
        cell: 0.05,
        // Log odds that one beam adds to the cell where it ended, and to a
        // cell that it crossed.
        hit: 0.85,
        miss: -0.4,
        minimum: -2,
        maximum: 3.5,
        // A cell above `occupied` counts as occupied, and one below `free` as
        // free (log odds).
        occupied: 0.6,
        free: -0.6,
        // The free part of a beam ends this far before its end (m): a beam
        // that meets a wall at a flat angle runs inside the cells of that
        // wall for its last few centimetres.
        freeMargin: 0.075
    };

    function create(options) {
        const config = Object.assign({}, defaults, options);
        const columns = config.columns;
        const rows = config.rows;
        const cell = config.cell;
        const odds = new Float32Array(columns * rows);
        const seen = new Uint8Array(columns * rows);
        // How many beams ended in each cell, since it was last surely free.
        const hits = new Uint32Array(columns * rows);

        function column(x) {
            return Math.floor((x - config.minX) / cell);
        }
        function row(z) {
            return Math.floor((z - config.minZ) / cell);
        }
        function contains(c, r) {
            return c >= 0 && c < columns && r >= 0 && r < rows;
        }
        function add(c, r, value) {
            if (!contains(c, r)) {
                return;
            }
            const index = r * columns + c;
            odds[index] = Math.min(config.maximum, Math.max(config.minimum, odds[index] + value));
            seen[index] = 1;
            if (value > 0) {
                hits[index]++;
            } else if (odds[index] <= config.minimum) {
                hits[index] = 0;
            }
        }

        // A beam from (ox, oz) to (ex, ez). The cells that it crosses become
        // more free, and with `hit` the cell at its end more occupied.
        function insertRay(ox, oz, ex, ez, hit) {
            const length = Math.hypot(ex - ox, ez - oz);
            const endColumn = column(ex);
            const endRow = row(ez);
            const reach = Math.max(0, length - (hit ? config.freeMargin : 0));
            if (length > 1e-9 && reach > 0) {
                const dx = (ex - ox) / length;
                const dz = (ez - oz) / length;
                let c = column(ox);
                let r = row(oz);
                const stepC = dx > 0 ? 1 : -1;
                const stepR = dz > 0 ? 1 : -1;
                const deltaC = dx !== 0 ? Math.abs(cell / dx) : Infinity;
                const deltaR = dz !== 0 ? Math.abs(cell / dz) : Infinity;
                let nextC = dx !== 0
                    ? ((dx > 0 ? (c + 1) * cell + config.minX : c * cell + config.minX) - ox) / dx : Infinity;
                let nextR = dz !== 0
                    ? ((dz > 0 ? (r + 1) * cell + config.minZ : r * cell + config.minZ) - oz) / dz : Infinity;
                let travelled = 0;
                for (let guard = 0; guard < columns + rows + 4; guard++) {
                    if (travelled >= reach || hit && c === endColumn && r === endRow) {
                        break;
                    }
                    add(c, r, config.miss);
                    if (nextC < nextR) {
                        travelled = nextC;
                        nextC += deltaC;
                        c += stepC;
                    } else {
                        travelled = nextR;
                        nextR += deltaR;
                        r += stepR;
                    }
                }
            }
            if (hit) {
                add(endColumn, endRow, config.hit);
            }
        }

        function oddsAt(c, r) {
            return contains(c, r) ? odds[r * columns + c] : 0;
        }
        function hitsAt(c, r) {
            return contains(c, r) ? hits[r * columns + c] : 0;
        }
        // 'unknown', 'free' or 'occupied'; a cell in between is 'unknown'.
        function stateAt(c, r) {
            if (!contains(c, r) || !seen[r * columns + c]) {
                return 'unknown';
            }
            const value = odds[r * columns + c];
            return value > config.occupied ? 'occupied' : value < config.free ? 'free' : 'unknown';
        }
        function stateOf(x, z) {
            return stateAt(column(x), row(z));
        }
        function centre(c, r) {
            return { x: config.minX + (c + 0.5) * cell, z: config.minZ + (r + 0.5) * cell };
        }
        function occupiedCells() {
            const cells = [];
            for (let r = 0; r < rows; r++) {
                for (let c = 0; c < columns; c++) {
                    if (odds[r * columns + c] > config.occupied) {
                        cells.push({ column: c, row: r, x: config.minX + (c + 0.5) * cell,
                            z: config.minZ + (r + 0.5) * cell });
                    }
                }
            }
            return cells;
        }
        // Whether a cell within `reach` cells of the point is occupied.
        function occupiedNear(x, z, reach) {
            const c0 = column(x);
            const r0 = row(z);
            for (let r = r0 - reach; r <= r0 + reach; r++) {
                for (let c = c0 - reach; c <= c0 + reach; c++) {
                    if (contains(c, r) && odds[r * columns + c] > config.occupied) {
                        return true;
                    }
                }
            }
            return false;
        }
        function counts() {
            const result = { unknown: 0, free: 0, occupied: 0 };
            for (let index = 0; index < odds.length; index++) {
                if (!seen[index]) {
                    result.unknown++;
                } else if (odds[index] > config.occupied) {
                    result.occupied++;
                } else if (odds[index] < config.free) {
                    result.free++;
                } else {
                    result.unknown++;
                }
            }
            return result;
        }
        function clear() {
            odds.fill(0);
            seen.fill(0);
            hits.fill(0);
        }
        // The grid as a picture of columns x rows pixels (RGBA): an unknown
        // cell is clear, a free cell pale and an occupied cell dark.
        function paint(pixels) {
            for (let index = 0; index < odds.length; index++) {
                const at = index * 4;
                if (!seen[index]) {
                    pixels[at + 3] = 0;
                    continue;
                }
                const value = odds[index];
                if (value > config.occupied) {
                    pixels[at] = 22; pixels[at + 1] = 32; pixels[at + 2] = 62; pixels[at + 3] = 255;
                } else if (value < config.free) {
                    pixels[at] = 198; pixels[at + 1] = 226; pixels[at + 2] = 207; pixels[at + 3] = 255;
                } else {
                    pixels[at] = 140; pixels[at + 1] = 156; pixels[at + 2] = 176; pixels[at + 3] = 255;
                }
            }
        }

        return {
            config: config, columns: columns, rows: rows, cell: cell,
            column: column, row: row, contains: contains, centre: centre,
            insertRay: insertRay, oddsAt: oddsAt, hitsAt: hitsAt, stateAt: stateAt, stateOf: stateOf,
            occupiedCells: occupiedCells, occupiedNear: occupiedNear, counts: counts,
            clear: clear, paint: paint
        };
    }

    return { defaults: defaults, create: create };
})();
