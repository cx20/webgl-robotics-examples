// Tower of Hanoi: the state of the three pegs, the rule of the puzzle and a
// solver. A state is an array of three pegs. A peg is the list of its disks
// from the bottom to the top, and a disk is its size: 0 is the smallest. It
// does not depend on Babylon.js or Havok.
export const Hanoi = (function () {
    // All disks on one peg, the largest at the bottom.
    function start(count, peg) {
        const state = [[], [], []];
        for (let disk = count - 1; disk >= 0; disk--) {
            state[peg || 0].push(disk);
        }
        return state;
    }

    function copy(state) {
        return state.map(function (peg) { return peg.slice(); });
    }

    // The top disk of a peg, or undefined for an empty peg.
    function top(state, peg) {
        return state[peg][state[peg].length - 1];
    }

    // A disk may go onto an empty peg or onto a larger disk.
    function legal(state, from, to) {
        const disk = top(state, from);
        return from !== to && state[from] !== undefined && state[to] !== undefined &&
            disk !== undefined && (top(state, to) === undefined || top(state, to) > disk);
    }

    // The state after the top disk of `from` went to `to`.
    function move(state, from, to) {
        if (!legal(state, from, to)) {
            throw new Error('A disk cannot go from peg ' + from + ' to peg ' + to + '.');
        }
        const next = copy(state);
        next[to].push(next[from].pop());
        return next;
    }

    function count(state) {
        return state[0].length + state[1].length + state[2].length;
    }

    function solved(state, target) {
        return state[target].length === count(state);
    }

    // True when no disk lies on a smaller one.
    function valid(state) {
        return state.every(function (peg) {
            return peg.every(function (disk, index) { return index === 0 || peg[index - 1] > disk; });
        });
    }

    // The shortest list of moves [from, to] that brings every disk to
    // `target`, from any valid state. To move a disk, the smaller disks go to
    // the third peg first and follow it afterwards.
    function solve(state, target) {
        const where = [];
        state.forEach(function (peg, index) {
            for (const disk of peg) {
                where[disk] = index;
            }
        });
        const moves = [];
        function bring(disk, to) {
            if (disk < 0) {
                return;
            }
            if (where[disk] === to) {
                bring(disk - 1, to);
                return;
            }
            const other = 3 - where[disk] - to;
            bring(disk - 1, other);
            moves.push([where[disk], to]);
            where[disk] = to;
            bring(disk - 1, to);
        }
        bring(count(state) - 1, target);
        return moves;
    }

    // Moves that the puzzle needs from the start: 2^n - 1.
    function minimumMoves(disks) {
        return Math.pow(2, disks) - 1;
    }

    return Object.freeze({
        start: start,
        copy: copy,
        top: top,
        legal: legal,
        move: move,
        count: count,
        solved: solved,
        valid: valid,
        solve: solve,
        minimumMoves: minimumMoves
    });
})();
