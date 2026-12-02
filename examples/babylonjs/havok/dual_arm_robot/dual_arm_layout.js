// The cell of the Dual Arm Robot sample as numbers, without Babylon.js or
// Havok: where the two arms stand, what they handle, and geometry that goes
// with it.
//
// Coordinates are those of the scene, in metres: X from arm A to arm B, Y up
// and Z across. The two arms are the arm of the Pick and Place sample.
const DualArmLayout = (function () {
    const DEG = Math.PI / 180;
    // The arm: the height of its shoulder, the lengths of the upper arm and
    // of the forearm up to the wrist pitch joint, the length from that joint
    // to the tool point, and the distance from the tool point to the middle
    // of what the gripper holds.
    const arm = { shoulderHeight: 0.60, upper: 1.20, forearm: 1.28, wrist: 0.62, graspOffset: 0.25 };
    // With its joints at zero and its shoulder leant, the arm reaches toward
    // -X. Arm A stands turned by 180 deg, so that both arms reach toward the
    // middle with their base yaw near zero.
    const bases = { A: { x: -1.6, z: 0, yaw: 180 }, B: { x: 1.6, z: 0, yaw: 0 } };
    const trayHeight = 0.80;
    // The baton stands upright on the tray of arm A, and is to stand on the
    // tray of arm B. Arm A holds it near its top, arm B near its bottom.
    // Arm B holds the baton with its gripper level, and its elbow does not
    // bend beyond 135 deg: it reaches no nearer than `reach` from its own
    // axis. The baton changes hands at that distance, straight in front of
    // arm B, and is carried around arm B to its tray at the same distance.
    const reach = 1.8;
    const around = function (degrees) {
        return { x: bases.B.x - reach * Math.cos(degrees * DEG), z: -reach * Math.sin(degrees * DEG) };
    };
    const baton = {
        width: 0.18, height: 0.56, mass: 1.0,
        start: { x: -0.75, z: -0.85 }, goal: around(60), halfway: around(30),
        topGrasp: 0.12, sideGrasp: 0.16
    };
    // Where the baton changes hands, and how high its bottom is there.
    const handover = Object.assign(around(0), { bottom: 1.0 });
    // The bar lies on two stands, along X. The arms hold it `grasp` from its
    // middle, one on each side.
    const bar = {
        length: 1.5, height: 0.14, width: 0.18, mass: 3.0,
        rest: { x: 0, y: 0.97, z: 0.6 }, grasp: 0.5
    };
    const stands = { x: 0.2, width: 0.12, depth: 0.30, height: 0.90, z: 0.6 };

    // The shoulder and the elbow that put the wrist pitch joint at a radius
    // from the axis of the base and at a height above the floor (deg).
    function planar(radius, height) {
        const up = height - arm.shoulderHeight;
        const cosine = (radius * radius + up * up - arm.upper * arm.upper - arm.forearm * arm.forearm) /
            (2 * arm.upper * arm.forearm);
        const elbow = Math.acos(Math.max(-1, Math.min(1, cosine)));
        const shoulder = Math.atan2(radius, up) -
            Math.atan2(arm.forearm * Math.sin(elbow), arm.upper + arm.forearm * Math.cos(elbow));
        return { shoulder: shoulder / DEG, elbow: elbow / DEG };
    }

    // A point of the scene in the frame of a base, which is turned about Y.
    function toBase(base, x, z) {
        const cos = Math.cos(base.yaw * DEG);
        const sin = Math.sin(base.yaw * DEG);
        return { x: (x - base.x) * cos - (z - base.z) * sin, z: (x - base.x) * sin + (z - base.z) * cos };
    }

    // The base yaw that turns the arm toward a point.
    function yawTo(base, x, z) {
        const local = toBase(base, x, z);
        return Math.atan2(local.z, -local.x) / DEG;
    }

    // Joint angles near those that hold the tool point at (x, height, z) with
    // the gripper straight down. The inverse kinematics start from them.
    function downSeed(key, x, height, z) {
        const base = bases[key];
        const radius = Math.hypot(x - base.x, z - base.z);
        const joints = planar(radius, height + arm.wrist);
        return [yawTo(base, x, z), joints.shoulder, joints.elbow, 0, 180 - joints.shoulder - joints.elbow, 90];
    }

    // The same with the gripper level, pointing away from the base.
    function outwardSeed(key, x, height, z) {
        const base = bases[key];
        const radius = Math.hypot(x - base.x, z - base.z);
        const joints = planar(radius - arm.wrist, height);
        return [yawTo(base, x, z), joints.shoulder, joints.elbow, 0, 90 - joints.shoulder - joints.elbow, 90];
    }

    function clamp01(value) {
        return Math.max(0, Math.min(1, value));
    }

    // The shortest distance between two segments, p1-q1 and p2-q2 (arrays of
    // three numbers).
    function segmentDistance(p1, q1, p2, q2) {
        const d1 = [q1[0] - p1[0], q1[1] - p1[1], q1[2] - p1[2]];
        const d2 = [q2[0] - p2[0], q2[1] - p2[1], q2[2] - p2[2]];
        const r = [p1[0] - p2[0], p1[1] - p2[1], p1[2] - p2[2]];
        const dot = function (a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
        const a = dot(d1, d1);
        const e = dot(d2, d2);
        const f = dot(d2, r);
        let s = 0;
        let t = 0;
        if (a > 1e-12 && e > 1e-12) {
            const b = dot(d1, d2);
            const c = dot(d1, r);
            const denominator = a * e - b * b;
            s = denominator > 1e-12 ? clamp01((b * f - c * e) / denominator) : 0;
            t = (b * s + f) / e;
            if (t < 0) {
                t = 0;
                s = clamp01(-c / a);
            } else if (t > 1) {
                t = 1;
                s = clamp01((b - c) / a);
            }
        } else if (a > 1e-12) {
            s = clamp01(-dot(d1, r) / a);
        } else if (e > 1e-12) {
            t = clamp01(f / e);
        }
        return Math.hypot(
            p1[0] + d1[0] * s - p2[0] - d2[0] * t,
            p1[1] + d1[1] * s - p2[1] - d2[1] * t,
            p1[2] + d1[2] * s - p2[2] - d2[2] * t);
    }

    // The shortest distance between the centre lines of two arms, each given
    // by the points of its joints from the shoulder to the tool.
    function armDistance(pointsA, pointsB) {
        let best = Infinity;
        for (let i = 0; i + 1 < pointsA.length; i++) {
            for (let j = 0; j + 1 < pointsB.length; j++) {
                best = Math.min(best, segmentDistance(pointsA[i], pointsA[i + 1], pointsB[j], pointsB[j + 1]));
            }
        }
        return best;
    }

    return {
        arm: arm, bases: bases, trayHeight: trayHeight, baton: baton, handover: handover,
        bar: bar, stands: stands,
        planar: planar, toBase: toBase, downSeed: downSeed, outwardSeed: outwardSeed,
        segmentDistance: segmentDistance, armDistance: armDistance
    };
})();
