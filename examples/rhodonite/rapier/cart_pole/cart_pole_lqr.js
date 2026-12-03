// A linear quadratic regulator (LQR) for the cart and the pole, without
// Babylon.js or Havok. Matrices are arrays of rows.
//
// The model linearized about the top is made discrete for the step of the
// controller, and the discrete Riccati equation is solved by iteration. The
// gains K give the force -K (state - wanted), which keeps the sum over the
// steps of state' Q state + R force^2 as small as it can be.
// Here ' is the transpose.
const CartPoleLqr = (function () {
    function multiply(a, b) {
        return a.map(function (row) {
            return b[0].map(function (_, j) {
                return row.reduce(function (sum, v, k) { return sum + v * b[k][j]; }, 0);
            });
        });
    }

    function add(a, b, scale) {
        const s = scale === undefined ? 1 : scale;
        return a.map(function (row, i) { return row.map(function (v, j) { return v + s * b[i][j]; }); });
    }

    function transpose(a) {
        return a[0].map(function (_, j) { return a.map(function (row) { return row[j]; }); });
    }

    function identity(n) {
        return Array.from({ length: n }, function (_, i) {
            return Array.from({ length: n }, function (__, j) { return i === j ? 1 : 0; });
        });
    }

    // The model over one step of `dt` with a force that is held through the
    // step: Ad = exp(A dt), Bd = the integral of exp(A t) B over the step,
    // both from the exponential of [[A, B], [0, 0]] dt as a series.
    function discretize(A, B, dt) {
        const n = A.length;
        const big = Array.from({ length: n + 1 }, function (_, i) {
            return Array.from({ length: n + 1 }, function (__, j) {
                if (i === n) {
                    return 0;
                }
                return (j < n ? A[i][j] : B[i][0]) * dt;
            });
        });
        let term = identity(n + 1);
        let sum = identity(n + 1);
        for (let k = 1; k < 30; k++) {
            term = multiply(term, big).map(function (row) { return row.map(function (v) { return v / k; }); });
            sum = add(sum, term);
        }
        return {
            Ad: sum.slice(0, n).map(function (row) { return row.slice(0, n); }),
            Bd: sum.slice(0, n).map(function (row) { return [row[n]]; })
        };
    }

    // The inverse of a square matrix, by Gauss-Jordan elimination with
    // partial pivoting.
    function inverse(a) {
        const n = a.length;
        const m = a.map(function (row, i) { return row.concat(identity(n)[i]); });
        for (let col = 0; col < n; col++) {
            let pivot = col;
            for (let row = col + 1; row < n; row++) {
                if (Math.abs(m[row][col]) > Math.abs(m[pivot][col])) {
                    pivot = row;
                }
            }
            const swap = m[col];
            m[col] = m[pivot];
            m[pivot] = swap;
            const p = m[col][col];
            m[col] = m[col].map(function (v) { return v / p; });
            for (let row = 0; row < n; row++) {
                if (row !== col) {
                    const f = m[row][col];
                    m[row] = m[row].map(function (v, j) { return v - f * m[col][j]; });
                }
            }
        }
        return m.map(function (row) { return row.slice(n); });
    }

    // The gains of the discrete LQR with weights Q (the diagonal, as a list)
    // and R, for one input. The Riccati equation
    //   P = Ad' P Ad - Ad' P Bd (R + Bd' P Bd)^-1 Bd' P Ad + Q
    // is solved by the structure-preserving doubling algorithm (Chu, Fan,
    // Lin and Wang, 2004), which converges in a few dozen steps.
    function gains(Ad, Bd, q, r) {
        const n = Ad.length;
        let A = Ad;
        let G = multiply(Bd, transpose(Bd)).map(function (row) { return row.map(function (v) { return v / r; }); });
        let H = q.map(function (v, i) { return q.map(function (_, j) { return i === j ? v : 0; }); });
        let iterations = -1;
        for (let k = 0; k < 100; k++) {
            const W = inverse(add(identity(n), multiply(G, H)));
            const AW = multiply(A, W);
            const nextH = add(H, multiply(multiply(transpose(A), H), multiply(W, A)));
            const nextG = add(G, multiply(multiply(AW, G), transpose(A)));
            const nextA = multiply(AW, A);
            let change = 0;
            nextH.forEach(function (row, i) {
                row.forEach(function (v, j) { change = Math.max(change, Math.abs(v - H[i][j]) / (1 + Math.abs(v))); });
            });
            A = nextA;
            G = nextG;
            H = nextH;
            if (change < 1e-14) {
                iterations = k + 1;
                break;
            }
        }
        // The Riccati solution is symmetric; the rounding is not.
        const P = H.map(function (row, i) { return row.map(function (v, j) { return (v + H[j][i]) / 2; }); });
        const PB = multiply(P, Bd);
        const scalar = r + multiply(transpose(Bd), PB)[0][0];
        const K = multiply(transpose(PB), Ad)[0].map(function (v) { return v / scalar; });
        return { K: K, P: P, iterations: iterations };
    }

    // The roots of a polynomial with real coefficients, highest power first,
    // by the method of Durand and Kerner. A root is [re, im].
    function roots(coefficients) {
        const lead = coefficients[0];
        const c = coefficients.map(function (v) { return v / lead; });
        const n = c.length - 1;
        let z = Array.from({ length: n }, function (_, k) {
            const angle = 2 * Math.PI * k / n + 0.4;
            return [0.9 * Math.cos(angle), 0.9 * Math.sin(angle)];
        });
        const mul = function (a, b) { return [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]]; };
        const div = function (a, b) {
            const d = b[0] * b[0] + b[1] * b[1];
            return [(a[0] * b[0] + a[1] * b[1]) / d, (a[1] * b[0] - a[0] * b[1]) / d];
        };
        const scale = Math.max(1, Math.max.apply(null, c.slice(1).map(Math.abs)));
        z = z.map(function (v) { return [v[0] * scale, v[1] * scale]; });
        for (let iteration = 0; iteration < 2000; iteration++) {
            let moved = 0;
            z = z.map(function (root, i) {
                let value = [1, 0];
                for (let k = 1; k <= n; k++) {
                    value = mul(value, root);
                    value[0] += c[k];
                }
                let below = [1, 0];
                z.forEach(function (other, j) {
                    if (j !== i) {
                        below = mul(below, [root[0] - other[0], root[1] - other[1]]);
                    }
                });
                const delta = div(value, below);
                moved = Math.max(moved, Math.hypot(delta[0], delta[1]));
                return [root[0] - delta[0], root[1] - delta[1]];
            });
            if (moved < 1e-14 * scale) {
                break;
            }
        }
        return z;
    }

    // The characteristic polynomial of a square matrix, highest power first,
    // by the method of Faddeev and LeVerrier.
    function characteristic(A) {
        const n = A.length;
        const result = [1];
        let Mk = identity(n);
        for (let k = 1; k <= n; k++) {
            const AM = multiply(A, Mk);
            const trace = AM.reduce(function (sum, row, i) { return sum + row[i]; }, 0);
            const ck = -trace / k;
            result.push(ck);
            Mk = add(AM, identity(n), ck);
        }
        return result;
    }

    // The poles of the loop that the gains close on the continuous model
    // (A - B K), sorted by their real parts.
    function poles(A, B, K) {
        const closed = A.map(function (row, i) { return row.map(function (v, j) { return v - B[i][0] * K[j]; }); });
        return roots(characteristic(closed)).sort(function (a, b) { return a[0] - b[0] || a[1] - b[1]; });
    }

    return {
        multiply: multiply, add: add, transpose: transpose, identity: identity, inverse: inverse,
        discretize: discretize, gains: gains, roots: roots, characteristic: characteristic, poles: poles
    };
})();
