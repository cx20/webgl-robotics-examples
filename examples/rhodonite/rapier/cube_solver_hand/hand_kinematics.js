// Kinematics of one finger of the hand. It does not depend on Babylon.js or
// Havok.
//
// A finger moves in a vertical plane through the axis of the hand. In that
// plane, r is the distance from the axis and y the height. The finger has
// three hinges with parallel axes:
//   J1 at the base (baseRadius, baseHeight), between the palm and the first link
//   J2 between the first link (length proximal) and the second (length middle)
//   J3 at the wrist point of the fingertip, the end of the second link
// The fingertip points from the wrist point toward the axis of the hand. Its
// pad slides along that line and turns about it.
//
// Angles are in rad. A link direction is measured from the outward
// horizontal toward up; the joint angles are q1 = direction of the first
// link, q2 = second minus first, q3 = fingertip minus second.
export const HandKinematics = (function () {
    function wrap(angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    // Joint angles that put the wrist point at (r, y) with the fingertip
    // level, pointing at the axis. The second joint stays on the outside, so
    // the finger curls around what it holds. Returns null out of reach.
    function inverse(geometry, r, y) {
        const dr = r - geometry.baseRadius;
        const dy = y - geometry.baseHeight;
        const distance = Math.hypot(dr, dy);
        const first = geometry.proximal;
        const second = geometry.middle;
        if (distance > first + second - 1e-6 || distance < Math.abs(first - second) + 1e-6) {
            return null;
        }
        const inner = Math.acos((first * first + distance * distance - second * second) / (2 * first * distance));
        const a1 = Math.atan2(dy, dr) - inner;
        const jointR = geometry.baseRadius + first * Math.cos(a1);
        const jointY = geometry.baseHeight + first * Math.sin(a1);
        let q2 = wrap(Math.atan2(y - jointY, r - jointR) - a1);
        if (q2 < 0) {
            q2 += 2 * Math.PI;
        }
        return [a1, q2, wrap(Math.PI - (a1 + q2))];
    }

    // The wrist point and the direction of the fingertip for joint angles.
    function forward(geometry, q) {
        const a2 = q[0] + q[1];
        return {
            r: geometry.baseRadius + geometry.proximal * Math.cos(q[0]) + geometry.middle * Math.cos(a2),
            y: geometry.baseHeight + geometry.proximal * Math.sin(q[0]) + geometry.middle * Math.sin(a2),
            direction: wrap(a2 + q[2])
        };
    }

    // The points of the chain: base, second joint and wrist point.
    function points(geometry, q) {
        const jointR = geometry.baseRadius + geometry.proximal * Math.cos(q[0]);
        const jointY = geometry.baseHeight + geometry.proximal * Math.sin(q[0]);
        const end = forward(geometry, q);
        return [[geometry.baseRadius, geometry.baseHeight], [jointR, jointY], [end.r, end.y]];
    }

    return Object.freeze({ inverse: inverse, forward: forward, points: points });
})();
