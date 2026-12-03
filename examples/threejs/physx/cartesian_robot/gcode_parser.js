// Reads a program in G-code for a machine with the linear axes X, Y and Z.
// The text uses mm, mm/min and s, as G-code does; the blocks that come out
// use m, m/s and s. It does not depend on Babylon.js or Havok.
//
// What is read:
//   G0 X Y Z       rapid move: every axis at its own speed
//   G1 X Y Z F     straight line at the feed F
//   G2 / G3 X Y I J F   arc in the XY plane, clockwise / counter-clockwise
//                  seen from above; I and J lead from the start to the centre
//   G4 P           wait P seconds
//   G61            exact stop at every corner
//   G64 P          continuous path: corners are rounded within P mm
//   M3 / M5        valve of the tool open / closed
//   M2 / M30       end of the program
//   G17, G21, G90  accepted: they are what the machine does anyway
//   N words, and comments in ( ) or after ;
// A motion code stays in effect on the lines that follow, and so does F.
const GCode = (function () {
    const AXES = ['X', 'Y', 'Z'];
    // Millimetres in a metre. A length is divided by it, so that 350 mm are 0.35 m to the last digit.
    const MM = 1000;
    // An arc whose end is this far (m) off its circle is a mistake.
    const ARC_TOLERANCE = 0.00002;
    // Corners are rounded within this distance (mm) after a G64 without P.
    const DEFAULT_TOLERANCE = 1;

    function number(value) {
        return String(Math.round(value * 1000) / 1000);
    }

    // Angle from `from` to `to` in the direction of the arc, in (0, 2 pi].
    function sweepAngle(from, to, clockwise) {
        const turn = clockwise ? from - to : to - from;
        const wrapped = ((turn % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI);
        return wrapped < 1e-9 ? 2 * Math.PI : wrapped;
    }

    // Whether the arc passes the direction `angle` from its centre.
    function passes(block, angle) {
        return sweepAngle(block.startAngle, angle, block.clockwise) <= block.sweep + 1e-9;
    }

    // Reads `text` for the machine `machine` ({ axes: [{ name, travel }] }),
    // with the tool at `start` ([x, y, z] in m). Returns { blocks, errors,
    // end }; errors are { line, message }, and a text with errors should not
    // be run.
    function parse(text, machine, start) {
        const blocks = [];
        const errors = [];
        let position = start.slice();
        let motion = null;
        let feed = 0;
        let ended = false;
        text.split(/\r?\n/).forEach(function (raw, index) {
            const line = index + 1;
            const code = raw.replace(/\([^)]*\)/g, ' ').replace(/;.*$/, '').trim().toUpperCase();
            if (!code || ended) {
                return;
            }
            function fail(message) {
                errors.push({ line: line, message: message });
            }
            const pattern = /([A-Z])\s*([-+]?(?:\d+\.?\d*|\.\d+))/g;
            const rest = code.replace(pattern, '').trim();
            if (rest) {
                fail('"' + rest + '" is not a word of a letter and a number');
                return;
            }
            const words = {};
            const gCodes = [];
            const mCodes = [];
            let match;
            let repeated = '';
            while ((match = pattern.exec(code)) !== null) {
                const value = Number(match[2]);
                if (match[1] === 'G') {
                    gCodes.push(value);
                } else if (match[1] === 'M') {
                    mCodes.push(value);
                } else if (match[1] in words) {
                    repeated = match[1];
                } else {
                    words[match[1]] = value;
                }
            }
            if (repeated) {
                fail(repeated + ' is given twice');
                return;
            }
            for (const letter of Object.keys(words)) {
                if (!'NXYZIJFP'.includes(letter)) {
                    fail(letter === 'R' ? 'An arc with R is not read; give its centre with I and J'
                        : 'The word ' + letter + ' is not read');
                    return;
                }
            }
            let lineMotion = null;
            let dwell = false;
            let mode = null;
            for (const value of gCodes) {
                if ([0, 1, 2, 3].includes(value)) {
                    if (lineMotion !== null) {
                        fail('Two motion codes in one line');
                        return;
                    }
                    lineMotion = value;
                } else if (value === 4) {
                    dwell = true;
                } else if (value === 61 || value === 64) {
                    mode = value;
                } else if (![17, 21, 90].includes(value)) {
                    fail('G' + number(value) + ' is not read');
                    return;
                }
            }
            for (const value of mCodes) {
                if (![2, 3, 5, 30].includes(value)) {
                    fail('M' + number(value) + ' is not read');
                    return;
                }
            }
            if (dwell && mode === 64 && 'P' in words) {
                fail('P belongs to G4 and to G64; they need a line each');
                return;
            }
            if ('F' in words) {
                if (!(words.F > 0)) {
                    fail('The feed F has to be more than 0');
                    return;
                }
                feed = words.F / MM / 60;
            }
            for (const value of mCodes) {
                if (value === 3 || value === 5) {
                    blocks.push({ op: 'valve', line: line, on: value === 3 });
                }
            }
            if (dwell) {
                if (!(words.P >= 0)) {
                    fail('G4 needs the time P in seconds');
                    return;
                }
                blocks.push({ op: 'dwell', line: line, seconds: words.P });
            }
            if (mode !== null) {
                const tolerance = mode === 64 ? ('P' in words && !dwell ? words.P : DEFAULT_TOLERANCE) : 0;
                if (!(tolerance >= 0)) {
                    fail('The distance P of G64 cannot be negative');
                    return;
                }
                blocks.push({ op: 'mode', line: line, exact: mode === 61 || tolerance === 0, tolerance: tolerance / MM });
            }
            const hasTarget = AXES.some(function (axis) { return axis in words; });
            if (lineMotion !== null) {
                motion = lineMotion;
            }
            if (hasTarget || lineMotion === 2 || lineMotion === 3) {
                if (motion === null) {
                    fail('No G0, G1, G2 or G3 says how to move there');
                    return;
                }
                const target = position.slice();
                let beyond = '';
                AXES.forEach(function (axis, at) {
                    if (axis in words) {
                        target[at] = words[axis] / MM;
                        const travel = machine.axes[at].travel;
                        if (target[at] < -1e-9 || target[at] > travel + 1e-9) {
                            beyond = beyond || axis + number(words[axis]) + ' is beyond the travel of 0 to ' +
                                number(travel * MM) + ' mm';
                        }
                    }
                });
                if (beyond) {
                    fail(beyond);
                    return;
                }
                if (motion === 0) {
                    blocks.push({ op: 'rapid', line: line, from: position.slice(), to: target });
                } else if (feed <= 0) {
                    fail('No feed F is set for this move');
                    return;
                } else if (motion === 1) {
                    blocks.push({ op: 'line', line: line, from: position.slice(), to: target, feed: feed });
                } else {
                    if (!('I' in words) && !('J' in words)) {
                        fail('An arc needs its centre: I and J from the start of the arc');
                        return;
                    }
                    if (Math.abs(target[2] - position[2]) > 1e-9) {
                        fail('An arc cannot change Z');
                        return;
                    }
                    const center = [position[0] + (words.I || 0) / MM, position[1] + (words.J || 0) / MM];
                    const radius = Math.hypot(position[0] - center[0], position[1] - center[1]);
                    const endRadius = Math.hypot(target[0] - center[0], target[1] - center[1]);
                    if (radius < 1e-6) {
                        fail('The centre of the arc is its start');
                        return;
                    }
                    if (Math.abs(radius - endRadius) > ARC_TOLERANCE) {
                        fail('The end of the arc is not on its circle: ' + number(radius * MM) + ' mm from the centre at the start and ' +
                            number(endRadius * MM) + ' mm at the end');
                        return;
                    }
                    const block = { op: 'arc', line: line, from: position.slice(), to: target, feed: feed,
                        center: center, radius: radius, clockwise: motion === 2,
                        startAngle: Math.atan2(position[1] - center[1], position[0] - center[0]) };
                    const same = Math.hypot(target[0] - position[0], target[1] - position[1]) < 1e-9;
                    block.sweep = same ? 2 * Math.PI : sweepAngle(block.startAngle,
                        Math.atan2(target[1] - center[1], target[0] - center[0]), block.clockwise);
                    // The arc reaches farthest where it passes the directions of the axes.
                    const extremes = [[0, 1, 0], [Math.PI / 2, 1, 1], [Math.PI, -1, 0], [-Math.PI / 2, -1, 1]];
                    for (const extreme of extremes) {
                        const value = center[extreme[2]] + extreme[1] * radius;
                        if (passes(block, extreme[0]) && (value < -1e-9 || value > machine.axes[extreme[2]].travel + 1e-9)) {
                            beyond = 'The arc leaves the travel: it reaches ' + AXES[extreme[2]] + number(value * MM);
                        }
                    }
                    if (beyond) {
                        fail(beyond);
                        return;
                    }
                    blocks.push(block);
                }
                position = target;
            }
            if (mCodes.includes(2) || mCodes.includes(30)) {
                ended = true;
            }
        });
        return { blocks: blocks, errors: errors, end: position };
    }

    return Object.freeze({ parse: parse, sweepAngle: sweepAngle, DEFAULT_TOLERANCE: DEFAULT_TOLERANCE });
})();
