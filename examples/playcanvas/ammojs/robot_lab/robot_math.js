// Rigid-body math of the Robot Lab sample, in the frames of URDF: right-handed,
// Z up, in m and rad. Vectors are arrays [x, y, z]; rotation matrices are
// arrays of 9 numbers, row by row; a transform is { R, p }.
// Nothing here knows the renderer or the physics engine.
const RobotMath = (function () {
    const add = function (a, b) { return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]; };
    const sub = function (a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; };
    const scl = function (a, s) { return [a[0] * s, a[1] * s, a[2] * s]; };
    const dot = function (a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
    const cross = function (a, b) {
        return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    };
    const len = function (a) { return Math.hypot(a[0], a[1], a[2]); };
    const clamp = function (x, lo, hi) { return Math.min(hi, Math.max(lo, x)); };
    const wrap = function (a) { return Math.atan2(Math.sin(a), Math.cos(a)); };
    const smooth = function (s) { return s * s * (3 - 2 * s); };
    const I3 = [1, 0, 0, 0, 1, 0, 0, 0, 1];

    function Rmul(a, b) {
        const r = new Array(9);
        for (let i = 0; i < 3; i++) {
            for (let j = 0; j < 3; j++) {
                r[3 * i + j] = a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j];
            }
        }
        return r;
    }
    function Rvec(R, v) {
        return [R[0] * v[0] + R[1] * v[1] + R[2] * v[2],
            R[3] * v[0] + R[4] * v[1] + R[5] * v[2],
            R[6] * v[0] + R[7] * v[1] + R[8] * v[2]];
    }
    function Rt(R) {
        return [R[0], R[3], R[6], R[1], R[4], R[7], R[2], R[5], R[8]];
    }
    // Rotation by angle t about the unit axis a.
    function Raxis(a, t) {
        const c = Math.cos(t), s = Math.sin(t), k = 1 - c, x = a[0], y = a[1], z = a[2];
        return [c + x * x * k, x * y * k - z * s, x * z * k + y * s,
            y * x * k + z * s, c + y * y * k, y * z * k - x * s,
            z * x * k - y * s, z * y * k + x * s, c + z * z * k];
    }
    function Rz(t) {
        return Raxis([0, 0, 1], t);
    }
    // The rpy attribute of URDF: roll about X, then pitch about Y, then yaw about Z, all fixed axes.
    function Rrpy(r, p, y) {
        return Rmul(Rz(y), Rmul(Raxis([0, 1, 0], p), Raxis([1, 0, 0], r)));
    }
    // Rotation matrix to quaternion [x, y, z, w].
    function Rquat(R) {
        const tr = R[0] + R[4] + R[8];
        let s;
        if (tr > 0) {
            s = 2 * Math.sqrt(tr + 1);
            return [(R[7] - R[5]) / s, (R[2] - R[6]) / s, (R[3] - R[1]) / s, s / 4];
        }
        if (R[0] > R[4] && R[0] > R[8]) {
            s = 2 * Math.sqrt(1 + R[0] - R[4] - R[8]);
            return [s / 4, (R[1] + R[3]) / s, (R[2] + R[6]) / s, (R[7] - R[5]) / s];
        }
        if (R[4] > R[8]) {
            s = 2 * Math.sqrt(1 + R[4] - R[0] - R[8]);
            return [(R[1] + R[3]) / s, s / 4, (R[5] + R[7]) / s, (R[2] - R[6]) / s];
        }
        s = 2 * Math.sqrt(1 + R[8] - R[0] - R[4]);
        return [(R[2] + R[6]) / s, (R[5] + R[7]) / s, s / 4, (R[3] - R[1]) / s];
    }
    function quatR(q) {
        const x = q[0], y = q[1], z = q[2], w = q[3];
        return [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
            2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
            2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)];
    }
    // Rotation matrix to rotation vector (axis times angle).
    function rotvec(R) {
        const v = [(R[7] - R[5]) / 2, (R[2] - R[6]) / 2, (R[3] - R[1]) / 2];
        const s = len(v);
        return s < 1e-9 ? v : scl(v, Math.atan2(s, (R[0] + R[4] + R[8] - 1) / 2) / s);
    }
    function T(R, p) {
        return { R: R || I3, p: p || [0, 0, 0] };
    }
    function Tmul(a, b) {
        return { R: Rmul(a.R, b.R), p: add(a.p, Rvec(a.R, b.p)) };
    }
    function Tinv(a) {
        const R = Rt(a.R);
        return { R: R, p: scl(Rvec(R, a.p), -1) };
    }
    function Tpt(a, p) {
        return add(a.p, Rvec(a.R, p));
    }

    // Forward kinematics of a chain of revolute joints, in the frame of the
    // chain's base. Each joint is { Tp, axis }: its frame in the parent body
    // and its unit axis. The axis points and directions are for the Jacobian.
    function fk(chain, q, tip) {
        let t = T();
        const o = [], a = [];
        chain.forEach(function (j, i) {
            t = Tmul(t, j.Tp);
            o.push(t.p);
            a.push(Rvec(t.R, j.axis));
            t = Tmul(t, T(Raxis(j.axis, q[i])));
        });
        return { T: Tmul(t, tip), o: o, a: a };
    }

    // One iteration of damped least squares IK; q is changed in place.
    // Without Rd it solves for the position only (3 rows). The error is
    // clipped to 40 mm and 0.25 rad, and each joint moves at most maxStep.
    function ikStep(chain, q, tip, pd, Rd, maxStep) {
        const f = fk(chain, q, tip), n = q.length, m = Rd ? 6 : 3;
        let ep = sub(pd, f.T.p);
        if (len(ep) > 0.04) {
            ep = scl(ep, 0.04 / len(ep));
        }
        const e = ep.slice();
        if (Rd) {
            let er = rotvec(Rmul(Rd, Rt(f.T.R)));
            if (len(er) > 0.25) {
                er = scl(er, 0.25 / len(er));
            }
            e.push(er[0], er[1], er[2]);
        }
        const J = f.a.map(function (a, i) {
            const l = cross(a, sub(f.T.p, f.o[i]));
            return Rd ? l.concat(a) : l;
        });
        // (J J^T + lambda^2 I) x = e, by Gauss-Jordan elimination with partial pivoting.
        const A = [];
        for (let r = 0; r < m; r++) {
            A.push(new Array(m + 1).fill(0));
            for (let c = 0; c < m; c++) {
                for (let k = 0; k < n; k++) {
                    A[r][c] += J[k][r] * J[k][c];
                }
            }
            A[r][r] += 2.5e-4;
            A[r][m] = e[r];
        }
        for (let c = 0; c < m; c++) {
            let p = c;
            for (let r = c + 1; r < m; r++) {
                if (Math.abs(A[r][c]) > Math.abs(A[p][c])) {
                    p = r;
                }
            }
            const swap = A[c]; A[c] = A[p]; A[p] = swap;
            for (let r = 0; r < m; r++) {
                if (r !== c) {
                    const g = A[r][c] / A[c][c];
                    for (let k = c; k <= m; k++) {
                        A[r][k] -= g * A[c][k];
                    }
                }
            }
        }
        for (let k = 0; k < n; k++) {
            let d = 0;
            for (let r = 0; r < m; r++) {
                d += J[k][r] * A[r][m] / A[r][r];
            }
            q[k] += clamp(d, -maxStep, maxStep);
        }
        return f;
    }

    // Principal moments and axes of a symmetric 3x3 matrix (rows of arrays),
    // by Jacobi rotations. The axes come back as a right-handed quaternion.
    function principal(S) {
        const A = S.map(function (r) { return r.slice(); });
        const E = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
        for (let sweep = 0; sweep < 30; sweep++) {
            let a = 0, b = 1;
            for (const pair of [[0, 2], [1, 2]]) {
                if (Math.abs(A[pair[0]][pair[1]]) > Math.abs(A[a][b])) {
                    a = pair[0]; b = pair[1];
                }
            }
            if (Math.abs(A[a][b]) < 1e-13) {
                break;
            }
            const t = 0.5 * Math.atan2(2 * A[a][b], A[b][b] - A[a][a]), c = Math.cos(t), s = Math.sin(t);
            for (let k = 0; k < 3; k++) { const x = A[k][a], y = A[k][b]; A[k][a] = c * x - s * y; A[k][b] = s * x + c * y; }
            for (let k = 0; k < 3; k++) { const x = A[a][k], y = A[b][k]; A[a][k] = c * x - s * y; A[b][k] = s * x + c * y; }
            for (let k = 0; k < 3; k++) { const x = E[k][a], y = E[k][b]; E[k][a] = c * x - s * y; E[k][b] = s * x + c * y; }
        }
        let R = [E[0][0], E[0][1], E[0][2], E[1][0], E[1][1], E[1][2], E[2][0], E[2][1], E[2][2]];
        const det = dot([R[0], R[3], R[6]], cross([R[1], R[4], R[7]], [R[2], R[5], R[8]]));
        if (det < 0) {
            R = R.map(function (v, i) { return i % 3 === 2 ? -v : v; });
        }
        return { d: [A[0][0], A[1][1], A[2][2]], q: Rquat(R) };
    }

    return Object.freeze({
        add: add, sub: sub, scl: scl, dot: dot, cross: cross, len: len,
        clamp: clamp, wrap: wrap, smooth: smooth, I3: I3,
        Rmul: Rmul, Rvec: Rvec, Rt: Rt, Raxis: Raxis, Rz: Rz, Rrpy: Rrpy, Rquat: Rquat, quatR: quatR, rotvec: rotvec,
        T: T, Tmul: Tmul, Tinv: Tinv, Tpt: Tpt,
        fk: fk, ikStep: ikStep, principal: principal
    });
})();
