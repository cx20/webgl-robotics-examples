// Plans the motion of a machine with linear axes for the blocks of GCode:
// where the tool point is at every moment. Lengths are in m and times in s.
// It does not depend on Babylon.js or Havok.
//
// - A rapid move (G0) runs every axis on its own trapezoid of speed, so the
//   axes arrive one after the other and the path has a bend.
// - Lines and arcs (G1, G2, G3) are followed along the path with one
//   trapezoid of speed, inside the speed and the acceleration of every axis.
//   An arc is also slow enough for the acceleration toward its centre.
// - Where two moves meet in one direction, the tool passes at speed. At a
//   corner it stops (G61), or the corner between two lines is rounded by an
//   arc that stays within the tolerance of the two lines (G64), and the tool
//   passes at the speed that this arc allows.
const MotionPlanner = (function () {
    // Two moves meet "in one direction" below this angle (rad).
    const TANGENT = 0.01;
    // Share of the acceleration of an axis that an arc may use toward its
    // centre, and along its path.
    const ARC_SHARE = 0.6;
    // An arc is drawn and measured with points this far apart (rad).
    const ARC_STEP = Math.PI / 90;

    function add(a, b, scale) {
        return [a[0] + b[0] * scale, a[1] + b[1] * scale, a[2] + b[2] * scale];
    }

    function dot(a, b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    function unit(a) {
        const length = Math.hypot(a[0], a[1], a[2]);
        return [a[0] / length, a[1] / length, a[2] / length];
    }

    // Trapezoid of speed over `length` from the speed v0 to v1, at most
    // `peak`, with the acceleration a. Returns the time and at(t): the way
    // done and the speed.
    function trapezoid(length, v0, v1, peak, a) {
        const top = Math.max(v0, v1, Math.min(peak, Math.sqrt((2 * a * length + v0 * v0 + v1 * v1) / 2)));
        const rise = Math.max(0, (top - v0) / a);
        const fall = Math.max(0, (top - v1) / a);
        const riseLength = (top * top - v0 * v0) / (2 * a);
        const fallLength = (top * top - v1 * v1) / (2 * a);
        const cruise = top > 0 ? Math.max(0, length - riseLength - fallLength) / top : 0;
        return {
            duration: rise + cruise + fall,
            top: top,
            at: function (time) {
                if (time <= 0) {
                    return { way: 0, speed: v0 };
                }
                if (time < rise) {
                    return { way: v0 * time + a * time * time / 2, speed: v0 + a * time };
                }
                if (time < rise + cruise) {
                    return { way: riseLength + top * (time - rise), speed: top };
                }
                const left = rise + cruise + fall - time;
                if (left <= 0) {
                    return { way: length, speed: v1 };
                }
                return { way: length - v1 * left - a * left * left / 2, speed: v1 + a * left };
            }
        };
    }

    // A straight piece of path.
    function linePiece(from, to, feed, line, machine) {
        const offset = add(to, from, -1);
        const length = Math.hypot(offset[0], offset[1], offset[2]);
        const direction = unit(offset);
        let speed = feed;
        let acceleration = Infinity;
        machine.axes.forEach(function (axis, index) {
            const share = Math.abs(direction[index]);
            if (share > 1e-12) {
                speed = Math.min(speed, axis.speed / share);
                acceleration = Math.min(acceleration, axis.acceleration / share);
            }
        });
        return { kind: 'line', line: line, length: length, speed: speed, acceleration: acceleration,
            startTangent: direction, endTangent: direction,
            point: function (way) { return add(from, direction, way); } };
    }

    // A piece of a circle about `center`: it starts at center + radius * u,
    // moves toward v and turns by `sweep` (rad). u and v are unit vectors at
    // a right angle.
    function arcPiece(center, u, v, radius, sweep, feed, line, machine) {
        let slowest = Infinity;
        let weakest = Infinity;
        machine.axes.forEach(function (axis, index) {
            if (Math.abs(u[index]) > 1e-9 || Math.abs(v[index]) > 1e-9) {
                slowest = Math.min(slowest, axis.speed);
                weakest = Math.min(weakest, axis.acceleration);
            }
        });
        function tangent(angle) {
            return add([-Math.sin(angle) * u[0], -Math.sin(angle) * u[1], -Math.sin(angle) * u[2]], v, Math.cos(angle));
        }
        return { kind: 'arc', line: line, length: radius * sweep,
            speed: Math.min(feed, slowest, Math.sqrt(ARC_SHARE * weakest * radius)),
            acceleration: ARC_SHARE * weakest,
            startTangent: tangent(0), endTangent: tangent(sweep), center: center, radius: radius,
            point: function (way) {
                const angle = way / radius;
                return add(add(center, u, radius * Math.cos(angle)), v, radius * Math.sin(angle));
            } };
    }

    // The arc of a G2 or G3 block.
    function blockArc(block, machine) {
        const cosine = Math.cos(block.startAngle);
        const sine = Math.sin(block.startAngle);
        const turn = block.clockwise ? -1 : 1;
        const piece = arcPiece([block.center[0], block.center[1], block.from[2]], [cosine, sine, 0],
            [-turn * sine, turn * cosine, 0], block.radius, block.sweep, block.feed, block.line, machine);
        piece.programmed = true;
        return piece;
    }

    // The pieces of path for feed moves that follow one another. With
    // `tolerance` > 0 a corner between two lines is rounded.
    function chainPieces(moves, tolerance, machine) {
        // How much of every line the rounding of its two corners takes.
        const trims = moves.map(function () { return [0, 0]; });
        const rounds = [];
        function geometry(move) {
            const offset = add(move.to, move.from, -1);
            return { length: Math.hypot(offset[0], offset[1], offset[2]), direction: offset };
        }
        for (let index = 0; index + 1 < moves.length && tolerance > 0; index++) {
            const first = moves[index];
            const second = moves[index + 1];
            if (first.op !== 'line' || second.op !== 'line') {
                continue;
            }
            const a = geometry(first);
            const b = geometry(second);
            if (a.length < 1e-9 || b.length < 1e-9) {
                continue;
            }
            const from = unit(a.direction);
            const to = unit(b.direction);
            const angle = Math.acos(Math.min(1, Math.max(-1, dot(from, to))));
            if (angle < TANGENT || angle > Math.PI - 0.02) {
                continue;
            }
            // An arc of the radius r that touches both lines is at most
            // r * (1 - cos(angle / 2)) away from them and takes
            // r * tan(angle / 2) of each line. It may take half of a line at
            // most.
            const half = angle / 2;
            const take = Math.min(tolerance / (1 - Math.cos(half)) * Math.tan(half), a.length / 2, b.length / 2);
            const radius = take / Math.tan(half);
            const inward = unit(add(to, from, -1));
            const corner = first.to;
            const center = add(corner, inward, radius / Math.cos(half));
            const start = add(corner, from, -take);
            trims[index][1] = take;
            trims[index + 1][0] = take;
            rounds[index] = arcPiece(center, unit(add(start, center, -1)), from, radius, angle,
                Math.min(first.feed, second.feed), second.line, machine);
        }
        const pieces = [];
        moves.forEach(function (move, index) {
            if (move.op === 'arc') {
                pieces.push(blockArc(move, machine));
            } else {
                const line = geometry(move);
                if (line.length - trims[index][0] - trims[index][1] > 1e-9) {
                    const direction = unit(line.direction);
                    pieces.push(linePiece(add(move.from, direction, trims[index][0]),
                        add(move.to, direction, -trims[index][1]), move.feed, move.line, machine));
                }
            }
            if (rounds[index]) {
                pieces.push(rounds[index]);
            }
        });
        return pieces;
    }

    // Speeds at which the tool enters and leaves every piece of a chain that
    // starts and ends at rest, and the trapezoid of each piece.
    function lookAhead(pieces) {
        const count = pieces.length;
        const joint = [];
        for (let index = 0; index + 1 < count; index++) {
            const angle = Math.acos(Math.min(1, Math.max(-1, dot(pieces[index].endTangent, pieces[index + 1].startTangent))));
            joint.push(angle < TANGENT ? Math.min(pieces[index].speed, pieces[index + 1].speed) : 0);
        }
        const leave = new Array(count).fill(0);
        // Backward: no faster than the tool can brake on what follows.
        for (let index = count - 1; index > 0; index--) {
            const piece = pieces[index];
            const enter = Math.min(piece.speed, Math.sqrt(leave[index] * leave[index] + 2 * piece.acceleration * piece.length));
            leave[index - 1] = Math.min(joint[index - 1], enter);
        }
        // Forward: no faster than the tool can speed up on what came before.
        let enter = 0;
        pieces.forEach(function (piece, index) {
            leave[index] = Math.min(leave[index], Math.sqrt(enter * enter + 2 * piece.acceleration * piece.length));
            piece.enter = enter;
            piece.leave = leave[index];
            piece.profile = trapezoid(piece.length, enter, leave[index], piece.speed, piece.acceleration);
            enter = leave[index];
        });
    }

    // Points of a programmed move, for drawing it and for measuring how far
    // the tool is from it.
    function blockPoints(block) {
        if (block.op !== 'arc') {
            return [block.from.slice(), block.to.slice()];
        }
        const points = [];
        const steps = Math.max(2, Math.ceil(block.sweep / ARC_STEP));
        for (let index = 0; index <= steps; index++) {
            const angle = block.startAngle + (block.clockwise ? -1 : 1) * block.sweep * index / steps;
            points.push([block.center[0] + block.radius * Math.cos(angle), block.center[1] + block.radius * Math.sin(angle),
                block.from[2]]);
        }
        return points;
    }

    // Plans the blocks for the machine ({ axes: [{ speed, acceleration }] })
    // with the tool at rest at `start`. Returns { duration, end, items,
    // paths, at(time) }. at() gives { position, speed, line, valve, kind
    // ('rapid', 'feed', 'dwell' or 'rest'), cruise, center, radius, done }.
    // paths are the programmed moves: { line, rapid, valve, points }.
    function plan(blocks, machine, start) {
        const items = [];
        const paths = [];
        let position = start.slice();
        let valve = false;
        let exact = true;
        let tolerance = 0;
        let chain = [];
        let time = 0;

        function push(item) {
            if (item.duration > 0) {
                item.start = time;
                item.valve = valve;
                items.push(item);
                time += item.duration;
            }
        }
        function closeChain() {
            if (!chain.length) {
                return;
            }
            const pieces = chainPieces(chain, exact ? 0 : tolerance, machine);
            lookAhead(pieces);
            for (const piece of pieces) {
                push({ kind: 'feed', line: piece.line, duration: piece.profile.duration, piece: piece });
            }
            chain = [];
        }
        for (const block of blocks) {
            if (block.op === 'line' || block.op === 'arc') {
                const moves = block.op === 'arc' || Math.hypot(block.to[0] - block.from[0], block.to[1] - block.from[1],
                    block.to[2] - block.from[2]) > 1e-9;
                if (moves) {
                    chain.push(block);
                    paths.push({ line: block.line, rapid: false, valve: valve, points: blockPoints(block) });
                    position = block.to.slice();
                }
                continue;
            }
            closeChain();
            if (block.op === 'rapid') {
                const profiles = machine.axes.map(function (axis, index) {
                    return trapezoid(Math.abs(block.to[index] - block.from[index]), 0, 0, axis.speed, axis.acceleration);
                });
                const duration = Math.max.apply(null, profiles.map(function (profile) { return profile.duration; }));
                if (duration > 0) {
                    paths.push({ line: block.line, rapid: true, valve: valve, points: blockPoints(block) });
                }
                push({ kind: 'rapid', line: block.line, duration: duration, from: block.from.slice(), to: block.to.slice(),
                    profiles: profiles });
                position = block.to.slice();
            } else if (block.op === 'dwell') {
                push({ kind: 'dwell', line: block.line, duration: block.seconds, position: position.slice() });
            } else if (block.op === 'valve') {
                valve = block.on;
            } else if (block.op === 'mode') {
                exact = block.exact;
                tolerance = block.tolerance;
            }
        }
        closeChain();
        const end = position.slice();
        const finalValve = valve;
        let cursor = 0;

        function at(seconds) {
            if (!items.length || seconds >= time) {
                return { position: end.slice(), speed: 0, line: items.length ? items[items.length - 1].line : 0,
                    valve: finalValve, kind: 'rest', cruise: false, done: true };
            }
            const moment = Math.max(0, seconds);
            if (items[cursor].start > moment) {
                cursor = 0;
            }
            while (cursor + 1 < items.length && items[cursor].start + items[cursor].duration <= moment) {
                cursor++;
            }
            const item = items[cursor];
            const local = moment - item.start;
            const result = { line: item.line, valve: item.valve, kind: item.kind, cruise: false, done: false };
            if (item.kind === 'feed') {
                const state = item.piece.profile.at(local);
                result.position = item.piece.point(state.way);
                result.speed = state.speed;
                result.cruise = state.speed >= item.piece.speed - 1e-9;
                if (item.piece.programmed) {
                    result.center = item.piece.center;
                    result.radius = item.piece.radius;
                }
            } else if (item.kind === 'rapid') {
                const rates = [];
                result.position = item.from.map(function (value, index) {
                    const state = item.profiles[index].at(local);
                    rates.push(state.speed);
                    return value + Math.sign(item.to[index] - value) * state.way;
                });
                result.speed = Math.hypot(rates[0], rates[1], rates[2]);
            } else {
                result.position = item.position.slice();
                result.speed = 0;
            }
            return result;
        }

        return { duration: time, start: start.slice(), end: end, items: items, paths: paths, at: at };
    }

    // Distance in the XY plane from a point to the nearest programmed feed
    // move of a plan.
    function distanceToPaths(paths, point) {
        let nearest = Infinity;
        for (const path of paths) {
            if (path.rapid) {
                continue;
            }
            for (let index = 0; index + 1 < path.points.length; index++) {
                const a = path.points[index];
                const b = path.points[index + 1];
                const dx = b[0] - a[0];
                const dy = b[1] - a[1];
                const square = dx * dx + dy * dy;
                const share = square > 0 ? Math.min(1, Math.max(0, ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / square)) : 0;
                nearest = Math.min(nearest, Math.hypot(point[0] - a[0] - share * dx, point[1] - a[1] - share * dy));
            }
        }
        return nearest;
    }

    return Object.freeze({ TANGENT: TANGENT, ARC_SHARE: ARC_SHARE, trapezoid: trapezoid, plan: plan,
        distanceToPaths: distanceToPaths });
})();
