// What is done to a path after it has been found, without Babylon.js or
// Havok: it is shortened, rounded, and given a time law.
//
// A path is a list of configurations, and a configuration an array of numbers.
const PathProcessing = (function () {
    function distance(a, b, weights) {
        let sum = 0;
        for (let i = 0; i < a.length; i++) {
            const d = (a[i] - b[i]) * (weights ? weights[i] : 1);
            sum += d * d;
        }
        return Math.sqrt(sum);
    }
    function mix(a, b, fraction) {
        return a.map(function (value, i) { return value + (b[i] - value) * fraction; });
    }
    function length(path, weights) {
        let sum = 0;
        for (let i = 0; i + 1 < path.length; i++) {
            sum += distance(path[i], path[i + 1], weights);
        }
        return sum;
    }
    // The point of a path at the length s along it, and the segment it is on.
    function pointAt(path, weights, s) {
        let along = 0;
        for (let i = 0; i + 1 < path.length; i++) {
            const piece = distance(path[i], path[i + 1], weights);
            if (s <= along + piece || i + 2 === path.length) {
                return { q: mix(path[i], path[i + 1], piece > 0 ? Math.min(1, (s - along) / piece) : 0), segment: i };
            }
            along += piece;
        }
        return { q: path[0].slice(), segment: 0 };
    }

    // Shortens a path: two random points of it are joined by a straight line
    // wherever that line is free. step(n) tries n times.
    function shortcutter(path, weights, edgeFree, random) {
        const state = { path: path.map(function (q) { return q.slice(); }), attempts: 0, taken: 0 };
        state.step = function (count) {
            for (let n = 0; n < count; n++) {
                state.attempts++;
                const total = length(state.path, weights);
                const s1 = random() * total;
                const s2 = random() * total;
                const a = pointAt(state.path, weights, Math.min(s1, s2));
                const b = pointAt(state.path, weights, Math.max(s1, s2));
                // Two points of one segment are joined already.
                if (a.segment === b.segment || !edgeFree(a.q, b.q)) {
                    continue;
                }
                state.path = state.path.slice(0, a.segment + 1).concat([a.q, b.q], state.path.slice(b.segment + 1));
                state.taken++;
            }
            return state.path;
        };
        return state;
    }

    // The same path with no segment longer than `longest`.
    function resample(path, weights, longest) {
        const result = [path[0].slice()];
        for (let i = 0; i + 1 < path.length; i++) {
            const pieces = Math.max(1, Math.ceil(distance(path[i], path[i + 1], weights) / longest));
            for (let k = 1; k <= pieces; k++) {
                result.push(mix(path[i], path[i + 1], k / pieces));
            }
        }
        return result;
    }

    // A smooth curve along a path: the uniform cubic B-spline that has the
    // points of the path as its control points, with the first and the last
    // one three times, so that it starts and ends on them. It rounds the
    // corners of the path and has no jump in its acceleration. Returns the
    // curve as `samples` points, equally far apart along it.
    function spline(path, samples) {
        const control = [path[0], path[0]].concat(path, [path[path.length - 1], path[path.length - 1]]);
        const spans = control.length - 3;
        const point = function (u) {
            const k = Math.min(spans - 1, Math.floor(u));
            const t = u - k;
            const b0 = (1 - t) * (1 - t) * (1 - t) / 6;
            const b1 = (3 * t * t * t - 6 * t * t + 4) / 6;
            const b2 = (-3 * t * t * t + 3 * t * t + 3 * t + 1) / 6;
            const b3 = t * t * t / 6;
            return control[k].map(function (value, i) {
                return b0 * value + b1 * control[k + 1][i] + b2 * control[k + 2][i] + b3 * control[k + 3][i];
            });
        };
        // Fine points along the parameter, then points equally far apart.
        const fine = [];
        const count = Math.max(400, spans * 60);
        for (let i = 0; i <= count; i++) {
            fine.push(point(spans * i / count));
        }
        const total = length(fine);
        const result = [];
        let segment = 0;
        let along = 0;
        for (let i = 0; i < samples; i++) {
            const s = total * i / (samples - 1);
            while (segment + 2 < fine.length && along + distance(fine[segment], fine[segment + 1]) < s) {
                along += distance(fine[segment], fine[segment + 1]);
                segment++;
            }
            const piece = distance(fine[segment], fine[segment + 1]);
            result.push(mix(fine[segment], fine[segment + 1], piece > 0 ? Math.min(1, (s - along) / piece) : 0));
        }
        return result;
    }

    // Whether every configuration of a list is free.
    function free(points, collides) {
        return points.every(function (q) { return !collides(q); });
    }

    function smootherstep(value) {
        const x = Math.max(0, Math.min(1, value));
        return x * x * x * (x * (6 * x - 15) + 10);
    }

    // A time law for a curve of points: how fast the curve is run through at
    // each of its points, so that every number stays within its speed and
    // its acceleration. The speed at a point is limited by the speeds and,
    // where the curve bends, by the accelerations, of which the bend may use
    // the share `bendShare`. From rest at the start the speed rises as fast
    // as the rest of the accelerations allows, and it falls in the same way
    // to rest at the end (a pass forward and a pass backward).
    function timeLaw(curve, speeds, accelerations, bendShare) {
        const share = bendShare === undefined ? 0.5 : bendShare;
        const last = curve.length - 1;
        const dimensions = curve[0].length;
        const piece = [];
        for (let k = 0; k < last; k++) {
            piece.push(distance(curve[k], curve[k + 1]));
        }
        const limit = new Array(curve.length).fill(Infinity);
        const gain = new Array(curve.length).fill(Infinity);
        for (let k = 0; k <= last; k++) {
            const a = Math.max(0, k - 2);
            const b = Math.min(last, k + 2);
            let span = 0;
            for (let j = a; j < b; j++) {
                span += piece[j];
            }
            if (span <= 0) {
                continue;
            }
            for (let i = 0; i < dimensions; i++) {
                // The change of the number along the curve, and how that changes.
                const slope = Math.abs(curve[b][i] - curve[a][i]) / span;
                const bend = k - a === 2 && b - k === 2
                    ? Math.abs(curve[b][i] - 2 * curve[k][i] + curve[a][i]) / (span * span / 4) : 0;
                if (slope > 1e-9) {
                    limit[k] = Math.min(limit[k], speeds[i] / slope);
                    gain[k] = Math.min(gain[k], (1 - share) * accelerations[i] / slope);
                }
                if (bend > 1e-9) {
                    limit[k] = Math.min(limit[k], Math.sqrt(share * accelerations[i] / bend));
                }
            }
        }
        let speed;
        let times;
        let duration;
        // The speeds along the curve for the limits, and the time of each point.
        const passes = function () {
            speed = limit.slice();
            speed[0] = 0;
            speed[last] = 0;
            for (let k = 0; k < last; k++) {
                speed[k + 1] = Math.min(speed[k + 1], Math.sqrt(speed[k] * speed[k] + 2 * gain[k] * piece[k]));
            }
            for (let k = last; k > 0; k--) {
                speed[k - 1] = Math.min(speed[k - 1], Math.sqrt(speed[k] * speed[k] + 2 * gain[k] * piece[k - 1]));
            }
            times = [0];
            for (let k = 0; k < last; k++) {
                const mean = (speed[k] + speed[k + 1]) / 2;
                times.push(times[k] + (mean > 1e-12 ? piece[k] / mean : 0));
            }
            duration = times[last];
        };
        passes();
        // A point of the curve between two of its points: on the cubic
        // through the four points around it (Catmull-Rom), so that the
        // direction does not jump from piece to piece. On straight pieces
        // every joint would get its whole change of speed in one tick.
        const between = function (k, f) {
            const p0 = curve[Math.max(0, k - 1)];
            const p1 = curve[k];
            const p2 = curve[k + 1];
            const p3 = curve[Math.min(last, k + 2)];
            const f2 = f * f;
            const f3 = f2 * f;
            return p1.map(function (value, i) {
                return 0.5 * (2 * value + (p2[i] - p0[i]) * f + (2 * p0[i] - 5 * value + 4 * p2[i] - p3[i]) * f2 +
                    (3 * value - p0[i] - 3 * p2[i] + p3[i]) * f3);
            });
        };
        // The configuration at a time: within a piece the speed changes evenly.
        const pieceAt = function (t) {
            let low = 0;
            let high = last;
            while (high - low > 1) {
                const middle = (low + high) >> 1;
                if (times[middle] <= t) {
                    low = middle;
                } else {
                    high = middle;
                }
            }
            return low;
        };
        const at = function (seconds) {
            const t = Math.max(0, Math.min(duration, seconds));
            const low = pieceAt(t);
            const length = times[low + 1] - times[low];
            if (length <= 0 || piece[low] <= 0) {
                return curve[low].slice();
            }
            const elapsed = t - times[low];
            const gone = speed[low] * elapsed + (speed[low + 1] - speed[low]) * elapsed * elapsed / (2 * length);
            return between(low, Math.max(0, Math.min(1, gone / piece[low])));
        };
        // The largest speed and acceleration of a number on the way, as
        // shares of what it is allowed.
        const peaks = function () {
            const steps = Math.max(400, Math.round(duration / 0.02));
            const h = duration / steps;
            const peak = { speed: 0, acceleration: 0 };
            for (let k = 2; k < steps - 1; k++) {
                const before = at((k - 2) * h);
                const here = at(k * h);
                const after = at((k + 2) * h);
                for (let i = 0; i < dimensions; i++) {
                    peak.speed = Math.max(peak.speed, Math.abs(after[i] - before[i]) / (4 * h) / speeds[i]);
                    peak.acceleration = Math.max(peak.acceleration,
                        Math.abs(after[i] - 2 * here[i] + before[i]) / (4 * h * h) / accelerations[i]);
                }
            }
            return peak;
        };
        // Where the curve bends within less than the points that the bend is
        // taken from, the accelerations come out too high. There the speed
        // limit is lowered, and the passes are done again.
        const tick = 1 / 240;
        for (let round = 0; round < 8; round++) {
            let over = false;
            let before = at(0);
            let here = at(tick);
            for (let t = tick; t < duration - tick; t += tick) {
                const after = at(t + tick);
                let ratio = 0;
                for (let i = 0; i < dimensions; i++) {
                    ratio = Math.max(ratio, Math.abs(after[i] - 2 * here[i] + before[i]) / (tick * tick) / accelerations[i]);
                }
                if (ratio > 1) {
                    over = true;
                    const k = pieceAt(t);
                    for (let j = Math.max(0, k - 2); j <= Math.min(last, k + 3); j++) {
                        limit[j] = Math.min(limit[j], Math.max(speed[j], 1e-3) * 0.95 / Math.sqrt(ratio));
                    }
                }
                before = here;
                here = after;
            }
            if (!over) {
                break;
            }
            passes();
        }
        return { get duration() { return duration; }, at: at, peaks: peaks };
    }

    return {
        distance: distance, mix: mix, length: length, pointAt: pointAt,
        shortcutter: shortcutter, resample: resample, spline: spline, free: free,
        smootherstep: smootherstep, timeLaw: timeLaw
    };
})();
