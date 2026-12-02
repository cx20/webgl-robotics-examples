// The stages of the Peg-in-Hole sample as numbers and lists of steps, without
// Babylon.js or Havok.
//
// A step is one of:
//   { op: 'gain', stiffness, ratio, turn: 'stiff' or 'soft', label }   the virtual spring of the peg
//   { op: 'mode', mode: 'impedance' or 'position', label }
//   { op: 'tilt', degrees, seconds, label }           the peg is held this far from upright
//   { op: 'move', to: [x, y, z], seconds, label }     the target of the tip goes there on a line;
//         with `tilt` the lean of the peg changes on the way, with `to: 'tip'` the target goes to
//         where the tip is, so that the spring stops pushing, and with `to: 'up'` it goes straight
//         up to where the peg is clear of the block
//   { op: 'touch', speed, force, limit, seconds, label }
//         the target goes down until the spring pushes with `force`: the tip is on something
//   { op: 'search', pitch, speed, most, drop, seconds, label }
//         the target goes around on a spiral while the tip presses, until the tip falls by `drop`
//   { op: 'settle', depth, force, seconds, label }
//         the tip is let go sideways and pressed down with `force`, until it is `depth` below the surface
//   { op: 'insert', depth, speed, most, seconds, label }
//         the target goes down to `depth` in the hole; `most` is the force at which the arm gives up
//   { op: 'wait', seconds, label }
//   { op: 'mark', name }                              what is measured is kept under a name
// A step with `seconds` and no end of its own lasts that long; for a touch, a
// search, a settle and an insert the seconds are the longest that it may take.
const InsertionPrograms = (function () {
    const peg = ArmModel.peg;
    // The block with the hole. Its top is `top` above the floor. The hole is
    // a prism of `wedges` sides whose faces are `clearance` from the corners
    // of the peg, with a chamfer of 45 degrees around its mouth.
    const hole = {
        center: [-1.2, 0], top: 0.50, depth: 0.12, floor: 0.02, outer: 0.16, wedges: 32,
        clearance: 0.0005, chamfer: 0.008, friction: 0.3
    };
    hole.apothem = peg.radius + hole.clearance;
    // The block weighs what presses on it: it slides up and down on a joint,
    // and a spring of a known stiffness carries it.
    const scale = { mass: 4, stiffness: 40000, damping: 560, travel: 0.02, gap: 0.03 };
    // Where the tip of the peg rests, above the hole.
    const clear = 0.05;
    const home = [hole.center[0], hole.top + clear, hole.center[1]];
    // How fast the target of the tip goes (m/s): slowly toward the block and
    // in the hole, so that the peg meets the block gently, and a little faster
    // on its way out, which is the mean of a move that starts and ends at rest.
    const speed = { approach: 0.03, insert: 0.03, search: 0.02, withdraw: 0.04 };
    // The virtual spring of the peg against a turn (N m/rad, N m s/rad): about
    // the axis of the peg, where only the hand turns (0.008 kg m^2), and
    // across it, where the tip has 1.7 and 3.6 kg m^2 to turn. A stiff wrist
    // holds the peg upright; a soft one lets the hole straighten it.
    const turn = {
        stiff: { axial: { stiffness: 20, damping: 0.8 }, cross: { stiffness: 400, damping: 60 } },
        soft: { axial: { stiffness: 20, damping: 0.8 }, cross: { stiffness: 30, damping: 18 } }
    };
    // The masses that the damping is worked out for (kg): what a force on
    // the tip has to move along X, Y and Z at home while the peg keeps its
    // rotation.
    const toolMass = ArmDynamics.toolInertia(ArmModel.down(home[0], home[1], home[2])).slice(0, 3).map(function (row, k) {
        return row[k];
    });
    const insertion = 0.10;
    const stiffness = 1000;
    // An insert gives up when the virtual spring pushes down harder than
    // this (N).
    const giveUpAt = 40;

    // A point over the hole: `dx` and `dz` from its axis, `height` above the
    // top of the block.
    function at(dx, height, dz) {
        return [hole.center[0] + dx, hole.top + height, hole.center[1] + dz];
    }

    // The point of an Archimedean spiral after a way of `length` along it: its
    // turns are `pitch` apart. [x, z, radius].
    function spiral(length, pitch) {
        const angle = Math.sqrt(4 * Math.PI * Math.max(0, length) / pitch);
        const radius = pitch * angle / (2 * Math.PI);
        return [radius * Math.cos(angle), radius * Math.sin(angle), radius];
    }

    // Random numbers from 0 to 1 that depend on a seed only.
    function random(seed) {
        let state = seed >>> 0;
        return function () {
            state = (state + 0x6D2B79F5) >>> 0;
            let t = state;
            t = Math.imul(t ^ (t >>> 15), t | 1);
            t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
            return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
        };
    }

    // Errors for the tries of a seed: how far the arm is off the hole
    // sideways (m, at most `most`) and how far the peg leans (deg).
    function errors(seed, count, most, lean) {
        const next = random(seed);
        const list = [];
        for (let i = 0; i < count; i++) {
            const radius = most * Math.sqrt(next());
            const angle = 2 * Math.PI * next();
            list.push({ offset: [radius * Math.cos(angle), radius * Math.sin(angle)], tilt: lean * (2 * next() - 1) });
        }
        return list;
    }

    function seconds(distance, rate) {
        return Math.max(0.2, distance / rate);
    }

    // Down into the hole from over it, and out again. `offset` is how far the
    // arm is off the axis of the hole.
    function insertAndWithdraw(offset, name, most) {
        return [
            { op: 'insert', depth: insertion, speed: speed.insert, most: most === undefined ? giveUpAt : most, seconds: 12,
                label: 'The peg goes ' + Math.round(insertion * 1000) + ' mm into the hole' },
            { op: 'wait', seconds: 1, label: 'The peg is in the hole' },
            { op: 'mark', name: name },
            { op: 'move', to: at(offset[0], clear, offset[1]), seconds: seconds(insertion + clear, speed.withdraw), label: 'The peg comes out' }
        ];
    }

    function straight() {
        return [
            { op: 'gain', stiffness: stiffness, ratio: 1, turn: 'stiff', label: 'A virtual spring of ' + stiffness + ' N/m holds the tip' },
            { op: 'wait', seconds: 0.5, label: 'The peg is over the hole' },
            { op: 'mark', name: 'over' }
        ].concat(insertAndWithdraw([0, 0], 'in'));
    }

    // The arm is `offset` off the hole and does not know it.
    function off(offset, name) {
        return [
            { op: 'gain', stiffness: stiffness, ratio: 1, turn: 'stiff', label: 'A virtual spring of ' + stiffness + ' N/m holds the tip' },
            { op: 'move', to: at(offset[0], clear, offset[1]), seconds: 1,
                label: 'The arm is ' + Math.round(Math.hypot(offset[0], offset[1]) * 1000) + ' mm off the hole' },
            { op: 'mark', name: 'over' }
        ].concat(insertAndWithdraw(offset, name || 'in'));
    }

    // The same with the joints driven in position.
    function position(offset) {
        return [
            { op: 'mode', mode: 'position', label: 'Position control: every joint follows its angle' },
            { op: 'move', to: at(offset[0], clear, offset[1]), seconds: 1,
                label: 'The arm is ' + Math.round(Math.hypot(offset[0], offset[1]) * 1000) + ' mm off the hole' },
            { op: 'mark', name: 'over' }
        ].concat(insertAndWithdraw(offset, 'in', 0));
    }

    // The arm is too far off for the chamfer: it feels for the surface, goes
    // around on a spiral and lets the peg drop into the hole.
    function search(offset) {
        const press = 10;
        return [
            { op: 'gain', stiffness: stiffness, ratio: 1, turn: 'stiff', label: 'A virtual spring of ' + stiffness + ' N/m holds the tip' },
            { op: 'move', to: at(offset[0], clear, offset[1]), seconds: 1,
                label: 'The arm is ' + Math.round(Math.hypot(offset[0], offset[1]) * 1000) + ' mm off the hole' },
            { op: 'touch', speed: speed.approach, force: press, limit: clear + 0.03, seconds: 6, label: 'The peg comes down until it presses with ' + press + ' N' },
            { op: 'mark', name: 'touched' },
            { op: 'search', pitch: 0.008, speed: speed.search, most: 0.04, drop: 0.0015, seconds: 20, label: 'The peg goes around on a spiral and feels for the hole' },
            { op: 'settle', depth: hole.chamfer + 0.004, force: 5, seconds: 3, label: 'The tip has dropped: it is let go sideways' },
            { op: 'mark', name: 'found' }
        ].concat([
            { op: 'insert', depth: insertion, speed: speed.insert, most: giveUpAt, seconds: 12, label: 'The peg goes ' + Math.round(insertion * 1000) + ' mm into the hole' },
            { op: 'wait', seconds: 1, label: 'The peg is in the hole' },
            { op: 'mark', name: 'in' },
            { op: 'move', to: 'up', seconds: seconds(insertion + clear, speed.withdraw), label: 'The peg comes out' }
        ]);
    }

    // The peg leans. A stiff wrist jams it; a soft wrist lets the hole
    // straighten it.
    function leaning(degrees) {
        const into = function (name, giveUp) {
            return [
                { op: 'mark', name: name + '-over' },
                { op: 'insert', depth: insertion, speed: speed.insert, most: giveUpAt, seconds: 12, giveUp: giveUp,
                    label: 'The peg goes ' + Math.round(insertion * 1000) + ' mm into the hole' },
                { op: 'wait', seconds: 1, label: giveUp ? 'The peg is stuck' : 'The peg is in the hole' },
                { op: 'mark', name: name }
            ];
        };
        const out = { op: 'move', to: at(0, clear, 0), seconds: seconds(insertion + clear, speed.withdraw), label: 'The peg comes out' };
        return [
            { op: 'gain', stiffness: stiffness, ratio: 1, turn: 'stiff', label: 'A stiff wrist: ' + turn.stiff.cross.stiffness + ' N m/rad against a turn' },
            { op: 'tilt', degrees: degrees, seconds: 1.5, label: 'The peg leans by ' + degrees + ' degrees' }
        ].concat(into('stiff', true), [
            { op: 'move', to: 'tip', seconds: 1, label: 'The arm stops pushing' },
            { op: 'gain', stiffness: stiffness, ratio: 1, turn: 'soft', label: 'A soft wrist: ' + turn.soft.cross.stiffness + ' N m/rad against a turn' },
            { op: 'wait', seconds: 0.5, label: 'The wrist goes soft and lets the peg go' },
            { op: 'mark', name: 'let-go' },
            out,
            { op: 'wait', seconds: 0.5, label: 'The same again with a soft wrist' }
        ], into('soft', false), [out]);
    }

    // Tries with errors that depend on the seed.
    function tries(seed, count) {
        const steps = [{ op: 'gain', stiffness: stiffness, ratio: 1, turn: 'soft', label: 'A soft wrist and a virtual spring of ' + stiffness + ' N/m' }];
        errors(seed, count, 0.006, 1).forEach(function (error, i) {
            steps.push(
                { op: 'move', to: at(error.offset[0], clear, error.offset[1]), tilt: error.tilt, seconds: 1,
                    label: 'Try ' + (i + 1) + ': ' + (Math.hypot(error.offset[0], error.offset[1]) * 1000).toFixed(1) + ' mm off the hole, leaning by ' +
                        Math.abs(error.tilt).toFixed(1) + ' degrees' },
                { op: 'insert', depth: insertion, speed: speed.insert, most: giveUpAt, seconds: 12, label: 'Try ' + (i + 1) + ': the peg goes into the hole' },
                { op: 'wait', seconds: 0.5, label: 'Try ' + (i + 1) + ': the peg is in the hole' },
                { op: 'mark', name: 'try-' + (i + 1) },
                { op: 'move', to: at(error.offset[0], clear, error.offset[1]), seconds: seconds(insertion + clear, speed.withdraw),
                    label: 'Try ' + (i + 1) + ': the peg comes out' });
        });
        return steps;
    }

    // One insert with what the sliders of the page say.
    function settings(offset, degrees, spring, wrist) {
        return [
            { op: 'gain', stiffness: spring, ratio: 1, turn: wrist, label: 'A ' + wrist + ' wrist and a virtual spring of ' + spring + ' N/m' },
            { op: 'tilt', degrees: degrees, seconds: 1, label: 'The peg leans by ' + degrees.toFixed(1) + ' degrees' },
            { op: 'move', to: at(offset[0], clear, offset[1]), seconds: 0.5,
                label: 'The arm is ' + (Math.hypot(offset[0], offset[1]) * 1000).toFixed(1) + ' mm off the hole' },
            { op: 'mark', name: 'over' }
        ].concat(insertAndWithdraw(offset, 'in'));
    }

    return {
        peg: peg, hole: hole, scale: scale, home: home, clear: clear, speed: speed, turn: turn, toolMass: toolMass,
        insertion: insertion, stiffness: stiffness, giveUpAt: giveUpAt,
        at: at, spiral: spiral, random: random, errors: errors,
        straight: straight, off: off, position: position, search: search, leaning: leaning, tries: tries, settings: settings
    };
})();
