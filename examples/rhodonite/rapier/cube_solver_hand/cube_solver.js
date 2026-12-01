// A 3x3x3 cube puzzle: its state, its moves and a solver. It does not depend
// on Babylon.js or Havok.
//
// Geometry. The puzzle has 26 pieces on the grid {-1, 0, 1}^3 of its own
// frame. The faces are U (+Y), D (-Y), R (+X), L (-X), F (-Z) and B (+Z): F is
// the face toward the viewer of the samples, whose Z axis points away. A move
// turns one face by a quarter turn clockwise, seen from outside; "R2" is a
// half turn and "R'" a quarter turn the other way.
//
// State. A state says, for each of the 8 corner and 12 edge positions, which
// piece is there and how it is turned:
//   cp[i], co[i]  corner at position i, and its twist (0, 1, 2)
//   ep[i], eo[i]  edge at position i, and its flip (0, 1)
// The six centre pieces never leave their places; they are the frame.
//
// Solver. Two phases, after H. Kociemba. Phase 1 brings the puzzle into the
// set of states that the moves U, D, R2, L2, F2 and B2 can solve: no corner is
// twisted, no edge is flipped, and the four edges of the middle layer are in
// that layer. Phase 2 solves it with those moves alone. Each phase is an
// iterative-deepening search with tables of lower bounds for the number of
// moves that are left.
export const CubeSolver = (function () {
    const FACES = ['U', 'R', 'F', 'D', 'L', 'B'];
    const NORMALS = [[0, 1, 0], [1, 0, 0], [0, 0, -1], [0, -1, 0], [-1, 0, 0], [0, 0, 1]];
    // Row-major 3x3 matrices of the clockwise quarter turns.
    const TURNS = [
        [0, 0, 1, 0, 1, 0, -1, 0, 0],
        [1, 0, 0, 0, 0, -1, 0, 1, 0],
        [0, 1, 0, -1, 0, 0, 0, 0, 1],
        [0, 0, -1, 0, 1, 0, 1, 0, 0],
        [1, 0, 0, 0, 0, 1, 0, -1, 0],
        [0, -1, 0, 1, 0, 0, 0, 0, 1]
    ];
    // Positions in the order URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB and
    // UR, UF, UL, UB, DR, DF, DL, DB, FR, FL, BL, BR.
    const CORNERS = [[1, 1, -1], [-1, 1, -1], [-1, 1, 1], [1, 1, 1],
        [1, -1, -1], [-1, -1, -1], [-1, -1, 1], [1, -1, 1]];
    const EDGES = [[1, 1, 0], [0, 1, -1], [-1, 1, 0], [0, 1, 1],
        [1, -1, 0], [0, -1, -1], [-1, -1, 0], [0, -1, 1],
        [1, 0, -1], [-1, 0, -1], [-1, 0, 1], [1, 0, 1]];
    const MOVE_COUNT = 18;
    // The moves of phase 2: U, U2, U', D, D2, D', R2, L2, F2, B2.
    const PHASE2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];
    const TWISTS = 2187;
    const FLIPS = 2048;
    const SLICES = 495;
    const PERMUTATIONS = 40320;
    const SLICE_PERMUTATIONS = 24;

    function apply(matrix, vector) {
        return [
            matrix[0] * vector[0] + matrix[1] * vector[1] + matrix[2] * vector[2],
            matrix[3] * vector[0] + matrix[4] * vector[1] + matrix[5] * vector[2],
            matrix[6] * vector[0] + matrix[7] * vector[1] + matrix[8] * vector[2]
        ];
    }

    function product(a, b) {
        const result = [];
        for (let row = 0; row < 3; row++) {
            for (let column = 0; column < 3; column++) {
                result.push(a[3 * row] * b[column] + a[3 * row + 1] * b[3 + column] +
                    a[3 * row + 2] * b[6 + column]);
            }
        }
        return result;
    }

    function same(a, b) {
        return a[0] === b[0] && a[1] === b[1] && a[2] === b[2];
    }

    function indexOf(list, vector) {
        return list.findIndex(function (entry) { return same(entry, vector); });
    }

    // The three outward directions of a corner position: first the one along
    // Y, then the other two in the same sense of rotation for every corner.
    function cornerDirections(position) {
        const x = [position[0], 0, 0];
        const y = [0, position[1], 0];
        const z = [0, 0, position[2]];
        return -position[0] * position[1] * position[2] === 1 ? [y, x, z] : [y, z, x];
    }

    // The two outward directions of an edge position: first the one along Y,
    // or along Z for an edge of the middle layer.
    function edgeDirections(position) {
        const x = [position[0], 0, 0];
        const y = [0, position[1], 0];
        const z = [0, 0, position[2]];
        if (position[1] !== 0) {
            return [y, position[0] !== 0 ? x : z];
        }
        return [z, x];
    }

    // The 26 pieces of a solved puzzle: where each one belongs (home), where
    // it is (position), and the rotation from its home to its present attitude.
    function solvedPieces() {
        const pieces = [];
        for (let x = -1; x <= 1; x++) {
            for (let y = -1; y <= 1; y++) {
                for (let z = -1; z <= 1; z++) {
                    if (x !== 0 || y !== 0 || z !== 0) {
                        pieces.push({ home: [x, y, z], position: [x, y, z], matrix: [1, 0, 0, 0, 1, 0, 0, 0, 1] });
                    }
                }
            }
        }
        return pieces;
    }

    function inLayer(position, face) {
        const normal = NORMALS[face];
        return position[0] * normal[0] + position[1] * normal[1] + position[2] * normal[2] === 1;
    }

    // Turns the layer of a face by quarter turns, in a list of pieces.
    function turnPieces(pieces, face, quarters) {
        for (let turn = 0; turn < ((quarters % 4) + 4) % 4; turn++) {
            for (const piece of pieces) {
                if (inLayer(piece.position, face)) {
                    piece.position = apply(TURNS[face], piece.position);
                    piece.matrix = product(TURNS[face], piece.matrix);
                }
            }
        }
        return pieces;
    }

    // The state of a list of pieces. The centres must be in their places:
    // positions are given in the frame of the centres.
    function fromPieces(pieces) {
        const state = { cp: [], co: [], ep: [], eo: [] };
        let centres = 0;
        for (const piece of pieces) {
            const kind = Math.abs(piece.home[0]) + Math.abs(piece.home[1]) + Math.abs(piece.home[2]);
            if (kind === 3) {
                const at = indexOf(CORNERS, piece.position);
                if (at < 0) {
                    throw new Error('A corner piece is not at a corner.');
                }
                state.cp[at] = indexOf(CORNERS, piece.home);
                state.co[at] = indexOf(cornerDirections(piece.position),
                    apply(piece.matrix, cornerDirections(piece.home)[0]));
            } else if (kind === 2) {
                const at = indexOf(EDGES, piece.position);
                if (at < 0) {
                    throw new Error('An edge piece is not at an edge.');
                }
                state.ep[at] = indexOf(EDGES, piece.home);
                state.eo[at] = same(apply(piece.matrix, edgeDirections(piece.home)[0]),
                    edgeDirections(piece.position)[0]) ? 0 : 1;
            } else if (kind === 1) {
                if (!same(piece.home, piece.position)) {
                    throw new Error('A centre piece is not in its place.');
                }
                centres++;
            }
        }
        if (centres !== 6 || !valid(state)) {
            throw new Error('The pieces do not form a state of the puzzle.');
        }
        return state;
    }

    function solved() {
        return {
            cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
            ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
        };
    }

    function copy(state) {
        return { cp: state.cp.slice(), co: state.co.slice(), ep: state.ep.slice(), eo: state.eo.slice() };
    }

    function equal(a, b) {
        return ['cp', 'co', 'ep', 'eo'].every(function (key) {
            return a[key].length === b[key].length && a[key].every(function (value, index) {
                return value === b[key][index];
            });
        });
    }

    function isSolved(state) {
        return equal(state, solved());
    }

    // The state after `first`, then `second`.
    function multiply(first, second) {
        const result = { cp: [], co: [], ep: [], eo: [] };
        for (let i = 0; i < 8; i++) {
            result.cp[i] = first.cp[second.cp[i]];
            result.co[i] = (first.co[second.cp[i]] + second.co[i]) % 3;
        }
        for (let i = 0; i < 12; i++) {
            result.ep[i] = first.ep[second.ep[i]];
            result.eo[i] = (first.eo[second.ep[i]] + second.eo[i]) % 2;
        }
        return result;
    }

    function parity(permutation) {
        let inversions = 0;
        for (let i = 0; i < permutation.length; i++) {
            for (let j = i + 1; j < permutation.length; j++) {
                if (permutation[i] > permutation[j]) {
                    inversions++;
                }
            }
        }
        return inversions % 2;
    }

    function isPermutation(list, count) {
        return list.length === count && list.slice().sort(function (a, b) { return a - b; })
            .every(function (value, index) { return value === index; });
    }

    // A state can be reached from the solved puzzle when the pieces are
    // permutations, the twists add up to a multiple of 3, the flips to an
    // even number, and corners and edges have the same parity.
    function valid(state) {
        return isPermutation(state.cp, 8) && isPermutation(state.ep, 12) &&
            state.co.length === 8 && state.eo.length === 12 &&
            state.co.every(function (value) { return value === 0 || value === 1 || value === 2; }) &&
            state.eo.every(function (value) { return value === 0 || value === 1; }) &&
            state.co.reduce(function (sum, value) { return sum + value; }, 0) % 3 === 0 &&
            state.eo.reduce(function (sum, value) { return sum + value; }, 0) % 2 === 0 &&
            parity(state.cp) === parity(state.ep);
    }

    // The 18 moves as states: face * 3 + (quarter turns - 1).
    const moveStates = [];
    for (let face = 0; face < 6; face++) {
        const quarter = fromPieces(turnPieces(solvedPieces(), face, 1));
        const half = multiply(quarter, quarter);
        moveStates.push(quarter, half, multiply(half, quarter));
    }

    function move(state, index) {
        return multiply(state, moveStates[index]);
    }

    function moves(state, list) {
        let result = state;
        for (const index of list) {
            result = multiply(result, moveStates[index]);
        }
        return result;
    }

    function inverse(list) {
        return list.slice().reverse().map(function (index) {
            return index - index % 3 + (2 - index % 3);
        });
    }

    // "R U' F2" and back.
    function format(list) {
        return list.map(function (index) {
            return FACES[Math.floor(index / 3)] + ['', '2', '\''][index % 3];
        }).join(' ');
    }

    function parse(text) {
        return text.trim().split(/\s+/).filter(Boolean).map(function (word) {
            const face = FACES.indexOf(word[0]);
            const turns = ['', '2', '\''].indexOf(word.slice(1));
            if (face < 0 || turns < 0) {
                throw new Error('Unknown move: ' + word);
            }
            return face * 3 + turns;
        });
    }

    // A small random number generator with a seed (mulberry32), so that a
    // scramble can be repeated.
    function random(seed) {
        let value = seed >>> 0;
        return function () {
            value = (value + 0x6D2B79F5) >>> 0;
            let t = value;
            t = Math.imul(t ^ (t >>> 15), t | 1);
            t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
            return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
        };
    }

    // Random moves: no face twice in a row, and of two opposite faces in a
    // row, the first of the list U, R, F comes first.
    function scramble(length, next) {
        const list = [];
        while (list.length < length) {
            const face = Math.floor(next() * 6);
            const last = list.length ? Math.floor(list[list.length - 1] / 3) : -1;
            if (face === last || (face + 3) % 6 === last && face < last) {
                continue;
            }
            list.push(face * 3 + Math.floor(next() * 3));
        }
        return list;
    }

    // A random state, each one equally likely.
    function randomState(next) {
        const shuffle = function (count) {
            const list = [];
            for (let i = 0; i < count; i++) {
                list.push(i);
            }
            for (let i = count - 1; i > 0; i--) {
                const j = Math.floor(next() * (i + 1));
                const swap = list[i];
                list[i] = list[j];
                list[j] = swap;
            }
            return list;
        };
        const state = { cp: shuffle(8), co: [], ep: shuffle(12), eo: [] };
        if (parity(state.cp) !== parity(state.ep)) {
            const swap = state.ep[0];
            state.ep[0] = state.ep[1];
            state.ep[1] = swap;
        }
        let twists = 0;
        for (let i = 0; i < 7; i++) {
            state.co[i] = Math.floor(next() * 3);
            twists += state.co[i];
        }
        state.co[7] = (3 - twists % 3) % 3;
        let flips = 0;
        for (let i = 0; i < 11; i++) {
            state.eo[i] = Math.floor(next() * 2);
            flips += state.eo[i];
        }
        state.eo[11] = flips % 2;
        return state;
    }

    // --- Coordinates of the two phases

    function rank(list) {
        let result = 0;
        for (let i = 0; i < list.length; i++) {
            let smaller = 0;
            for (let j = i + 1; j < list.length; j++) {
                if (list[j] < list[i]) {
                    smaller++;
                }
            }
            result = result * (list.length - i) + smaller;
        }
        return result;
    }

    function unrank(value, count) {
        const digits = [];
        for (let i = count - 1; i >= 0; i--) {
            digits[i] = value % (count - i);
            value = Math.floor(value / (count - i));
        }
        const left = [];
        for (let i = 0; i < count; i++) {
            left.push(i);
        }
        return digits.map(function (digit) { return left.splice(digit, 1)[0]; });
    }

    function getTwist(state) {
        let result = 0;
        for (let i = 0; i < 7; i++) {
            result = result * 3 + state.co[i];
        }
        return result;
    }

    function setTwist(state, value) {
        let sum = 0;
        for (let i = 6; i >= 0; i--) {
            state.co[i] = value % 3;
            sum += state.co[i];
            value = Math.floor(value / 3);
        }
        state.co[7] = (3 - sum % 3) % 3;
    }

    function getFlip(state) {
        let result = 0;
        for (let i = 0; i < 11; i++) {
            result = result * 2 + state.eo[i];
        }
        return result;
    }

    function setFlip(state, value) {
        let sum = 0;
        for (let i = 10; i >= 0; i--) {
            state.eo[i] = value % 2;
            sum += state.eo[i];
            value = Math.floor(value / 2);
        }
        state.eo[11] = sum % 2;
    }

    // The places of the four edges of the middle layer: one of 495 sets.
    const sliceOfMask = new Int16Array(4096).fill(-1);
    const maskOfSlice = [];
    for (let mask = 0; mask < 4096; mask++) {
        let bits = 0;
        for (let i = 0; i < 12; i++) {
            bits += (mask >> i) & 1;
        }
        if (bits === 4) {
            sliceOfMask[mask] = maskOfSlice.length;
            maskOfSlice.push(mask);
        }
    }

    function getSlice(state) {
        let mask = 0;
        for (let i = 0; i < 12; i++) {
            if (state.ep[i] >= 8) {
                mask |= 1 << i;
            }
        }
        return sliceOfMask[mask];
    }

    function setSlice(state, value) {
        const mask = maskOfSlice[value];
        let middle = 8;
        let other = 0;
        for (let i = 0; i < 12; i++) {
            state.ep[i] = (mask >> i) & 1 ? middle++ : other++;
        }
    }

    // --- Tables

    let tables = null;

    function buildMoveTable(count, moveList, set, get) {
        const table = new Uint16Array(count * moveList.length);
        for (let value = 0; value < count; value++) {
            const state = solved();
            set(state, value);
            for (let m = 0; m < moveList.length; m++) {
                table[value * moveList.length + m] = get(multiply(state, moveStates[moveList[m]]));
            }
        }
        return table;
    }

    // Lower bounds: the number of moves from every pair of two coordinates to
    // the solved pair, found by a breadth-first search from the solved pair.
    function buildPruning(firstCount, secondCount, firstMoves, secondMoves, moveCount) {
        const size = firstCount * secondCount;
        const table = new Int8Array(size).fill(-1);
        table[0] = 0;
        let filled = 1;
        for (let depth = 0; filled < size; depth++) {
            let found = 0;
            for (let index = 0; index < size; index++) {
                if (table[index] !== depth) {
                    continue;
                }
                const first = Math.floor(index / secondCount);
                const second = index - first * secondCount;
                for (let m = 0; m < moveCount; m++) {
                    const next = firstMoves[first * moveCount + m] * secondCount + secondMoves[second * moveCount + m];
                    if (table[next] < 0) {
                        table[next] = depth + 1;
                        found++;
                    }
                }
            }
            if (!found) {
                break;
            }
            filled += found;
        }
        return table;
    }

    // Builds the tables, once. Returns the time that it took, in ms.
    function prepare() {
        if (tables) {
            return 0;
        }
        const start = Date.now();
        const all = [];
        for (let m = 0; m < MOVE_COUNT; m++) {
            all.push(m);
        }
        const twist = buildMoveTable(TWISTS, all, setTwist, getTwist);
        const flip = buildMoveTable(FLIPS, all, setFlip, getFlip);
        const slice = buildMoveTable(SLICES, all, setSlice, getSlice);
        const corners = buildMoveTable(PERMUTATIONS, PHASE2_MOVES,
            function (state, value) { state.cp = unrank(value, 8); },
            function (state) { return rank(state.cp); });
        const edges = buildMoveTable(PERMUTATIONS, PHASE2_MOVES,
            function (state, value) { state.ep = unrank(value, 8).concat([8, 9, 10, 11]); },
            function (state) { return rank(state.ep.slice(0, 8)); });
        const middle = buildMoveTable(SLICE_PERMUTATIONS, PHASE2_MOVES,
            function (state, value) {
                state.ep = [0, 1, 2, 3, 4, 5, 6, 7].concat(unrank(value, 4).map(function (edge) { return edge + 8; }));
            },
            function (state) { return rank(state.ep.slice(8).map(function (edge) { return edge - 8; })); });
        tables = {
            twist: twist, flip: flip, slice: slice, corners: corners, edges: edges, middle: middle,
            // The slice coordinate of the solved state is not 0, so the
            // tables of phase 1 are indexed from it.
            sliceTwist: null, sliceFlip: null,
            middleCorners: buildPruning(PERMUTATIONS, SLICE_PERMUTATIONS, corners, middle, PHASE2_MOVES.length),
            middleEdges: buildPruning(PERMUTATIONS, SLICE_PERMUTATIONS, edges, middle, PHASE2_MOVES.length),
            solvedSlice: getSlice(solved())
        };
        // Phase 1 measures the slice from the solved one: the search starts
        // at index 0 of the pruning tables.
        const relabel = new Uint16Array(SLICES * MOVE_COUNT);
        const order = [tables.solvedSlice];
        const label = new Int16Array(SLICES).fill(-1);
        label[tables.solvedSlice] = 0;
        for (let i = 0; i < order.length; i++) {
            for (let m = 0; m < MOVE_COUNT; m++) {
                const next = slice[order[i] * MOVE_COUNT + m];
                if (label[next] < 0) {
                    label[next] = order.length;
                    order.push(next);
                }
            }
        }
        for (let value = 0; value < SLICES; value++) {
            for (let m = 0; m < MOVE_COUNT; m++) {
                relabel[label[value] * MOVE_COUNT + m] = label[slice[value * MOVE_COUNT + m]];
            }
        }
        tables.slice = relabel;
        tables.sliceLabel = label;
        tables.sliceTwist = buildPruning(SLICES, TWISTS, relabel, twist, MOVE_COUNT);
        tables.sliceFlip = buildPruning(SLICES, FLIPS, relabel, flip, MOVE_COUNT);
        tables.milliseconds = Date.now() - start;
        return tables.milliseconds;
    }

    // --- Search

    // Solves a state. Returns the moves, or null when the state is not one
    // of the puzzle. After the first solution the search goes on for a
    // shorter one until it has visited `nodes` positions, and ends earlier
    // when no shorter one is left to find: a scramble of a few moves gets a
    // solution of the fewest moves. It stops at once at `goodLength` moves or
    // fewer. The budget is a number of positions and not a time, so the same
    // state gets the same solution on every computer.
    function solve(state, options) {
        if (!valid(state)) {
            return null;
        }
        if (isSolved(state)) {
            return [];
        }
        prepare();
        const settings = Object.assign({ nodes: 300000, goodLength: 0, maxLength: 30 }, options);
        const t = tables;
        const path = [];
        let best = null;
        let stop = false;
        let visited = 0;
        let phase2Limit = 10;

        function allowed(face, last) {
            return face !== last && !((face + 3) % 6 === last && face < last);
        }

        function phase2(corners, edges, middle, left, last, depth) {
            if (left === 0) {
                return corners === 0 && edges === 0 && middle === 0;
            }
            visited++;
            if (t.middleCorners[corners * SLICE_PERMUTATIONS + middle] > left ||
                t.middleEdges[edges * SLICE_PERMUTATIONS + middle] > left) {
                return false;
            }
            for (let m = 0; m < PHASE2_MOVES.length; m++) {
                const face = Math.floor(PHASE2_MOVES[m] / 3);
                if (!allowed(face, last)) {
                    continue;
                }
                path[depth] = PHASE2_MOVES[m];
                if (phase2(t.corners[corners * 10 + m], t.edges[edges * 10 + m], t.middle[middle * 10 + m],
                    left - 1, face, depth + 1)) {
                    return true;
                }
            }
            return false;
        }

        function finish(depth, last) {
            const reached = moves(state, path.slice(0, depth));
            const corners = rank(reached.cp);
            const edges = rank(reached.ep.slice(0, 8));
            const middle = rank(reached.ep.slice(8).map(function (edge) { return edge - 8; }));
            // A long phase 2 costs much and seldom gives a short solution, so
            // it is tried only when a shorter phase 2 has not been found.
            const limit = Math.min((best ? best.length - 1 : settings.maxLength) - depth, phase2Limit);
            for (let left = 0; left <= limit; left++) {
                if (phase2(corners, edges, middle, left, last, depth)) {
                    best = path.slice(0, depth + left);
                    return;
                }
            }
        }

        function phase1(twist, flip, slice, left, last, depth) {
            if (stop) {
                return;
            }
            if (left === 0) {
                // A phase 1 that ends with a move of phase 2 is the same
                // solution as a shorter phase 1 with a longer phase 2.
                if (twist === 0 && flip === 0 && slice === 0 &&
                    (depth === 0 || !PHASE2_MOVES.includes(path[depth - 1]))) {
                    finish(depth, last);
                    if (best && best.length <= settings.goodLength) {
                        stop = true;
                    }
                }
                return;
            }
            if (t.sliceTwist[slice * TWISTS + twist] > left || t.sliceFlip[slice * FLIPS + flip] > left) {
                return;
            }
            if (++visited > settings.nodes && best) {
                stop = true;
                return;
            }
            for (let m = 0; m < MOVE_COUNT; m++) {
                const face = Math.floor(m / 3);
                if (!allowed(face, last)) {
                    continue;
                }
                path[depth] = m;
                phase1(t.twist[twist * MOVE_COUNT + m], t.flip[flip * MOVE_COUNT + m],
                    t.slice[slice * MOVE_COUNT + m], left - 1, face, depth + 1);
                if (stop) {
                    return;
                }
            }
        }

        const twist = getTwist(state);
        const flip = getFlip(state);
        const slice = t.sliceLabel[getSlice(state)];
        for (const limit of [10, 18]) {
            phase2Limit = limit;
            for (let depth = 0; depth <= 13 && !stop; depth++) {
                if (best && depth >= best.length) {
                    break;
                }
                phase1(twist, flip, slice, depth, -1, 0);
            }
            if (best) {
                break;
            }
        }
        return best;
    }

    return Object.freeze({
        FACES: FACES,
        NORMALS: NORMALS,
        TURNS: TURNS,
        solvedPieces: solvedPieces,
        turnPieces: turnPieces,
        fromPieces: fromPieces,
        inLayer: inLayer,
        solved: solved,
        copy: copy,
        equal: equal,
        isSolved: isSolved,
        valid: valid,
        move: move,
        moves: moves,
        inverse: inverse,
        format: format,
        parse: parse,
        random: random,
        scramble: scramble,
        randomState: randomState,
        prepare: prepare,
        solve: solve
    });
})();
