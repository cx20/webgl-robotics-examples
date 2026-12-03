// The hand of the Dexterous Hand sample as numbers, without Babylon.js or
// Havok: a palm on a wrist of two joints, four fingers and a thumb.
//
// Lengths are metres, masses kilograms, angles radians. Everything of the
// hand is given in the frame of the palm:
//   x  across the palm, toward the side of the thumb
//   y  along the fingers, from the wrist to the fingertips
//   z  out of the palm, to where the fingers curl
// Its origin is the centre of the wrist.
//
// A finger has four joints. Joint 0 turns the whole finger about the axis
// `Z` of its base (the spread of a finger, the opposition of the thumb), and
// joints 1 to 3 bend it in the plane that joint 0 has turned. With all angles
// zero the finger points along `Y`, and it bends toward `Z`.
const HandModel = (function () {
    const DEG = Math.PI / 180;
    // The hand has the size of a human hand. `scale` makes all of it larger.
    const scale = 1;
    const u = 0.001 * scale;
    const m = scale * scale * scale;

    const limits = function (degrees) {
        return degrees.map(function (pair) { return [pair[0] * DEG, pair[1] * DEG]; });
    };
    // The most that the motor of a joint gives (N m): joint 0 to joint 3.
    const torque = [0.6, 1.0, 0.6, 0.3].map(function (value) { return value * m * scale; });
    // Knuckle, proximal, middle and distal link (kg).
    const masses = [0.015, 0.030, 0.020, 0.015].map(function (value) { return value * m; });
    // The moment of inertia of a knuckle (kg m^2), about every axis: that
    // of the cross of the joint with what drives it, 30 times that of a ball
    // of its size. A joint of Havok is as stiff as the lighter of its two
    // bodies lets it be: with the knuckle as a ball of 15 g, a finger hung
    // 1 mm to the side under its own weight, about the axis that the two
    // hinges of the knuckle lock. With this inertia it is 0.2 mm.
    const knuckleInertia = 1.2e-5 * m * scale * scale;
    const fingerLimits = limits([[-20, 20], [-15, 95], [0, 110], [0, 80]]);
    const finger = function (name, x, lengths, radius, group) {
        return {
            name: name, group: group,
            base: [x * u, 96 * u, -4 * u],
            X: [1, 0, 0], Y: [0, 1, 0], Z: [0, 0, 1],
            lengths: lengths.map(function (value) { return value * u; }),
            radius: radius * u, masses: masses, knuckleInertia: knuckleInertia, limits: fingerLimits, torque: torque,
            open: [0, 0.08, 0.10, 0.06]
        };
    };
    const fingers = [
        {
            // The thumb lies in the plane of the palm when joint 0 is at zero
            // and stands out of the palm when it is at 90 degrees. It bends
            // toward the fingertips.
            name: 'thumb', group: 0,
            base: [40 * u, 30 * u, 2 * u],
            X: [0, 0, 1], Y: [1, 0, 0], Z: [0, 1, 0],
            lengths: [40 * u, 32 * u, 22 * u],
            radius: 9 * u, masses: masses, knuckleInertia: knuckleInertia, limits: limits([[0, 125], [-30, 80], [-10, 90], [-10, 90]]), torque: torque,
            open: [50 * DEG, 0.10, 0.10, 0.10]
        },
        finger('index', 31.5, [42, 26, 18], 8, 1),
        finger('middle', 10.5, [46, 29, 19], 8, 2),
        finger('ring', -10.5, [42, 27, 18], 8, 3),
        finger('little', -31.5, [33, 20, 16], 7, 4)
    ];
    fingers.forEach(function (entry, index) { entry.index = index; });

    // The palm, the link between the two joints of the wrist and the forearm,
    // as boxes: size and centre in the frame of the palm (the forearm in the
    // frame of the hand with the wrist at zero).
    const palm = { size: [84 * u, 82 * u, 22 * u], center: [0, 51 * u, -5 * u], mass: 0.40 * m };
    // The link of the wrist has a moment of inertia of its own too (kg m^2),
    // 10 times that of its box: with that of the box the wrist gave way by
    // half a degree under the weight of the hand.
    const wristLink = { size: [34 * u, 16 * u, 20 * u], center: [0, 0, -5 * u], mass: 0.15 * m, inertia: 2e-4 * m * scale * scale };
    const forearm = { size: [56 * u, 150 * u, 40 * u], center: [0, -87 * u, -5 * u] };
    // The wrist: it turns about the forearm (y), and then it bends (x).
    const wrist = {
        limits: limits([[-100, 100], [-60, 60]]),
        torque: 6 * m * scale
    };

    const multiply = function (a, b) {
        const r = [];
        for (let i = 0; i < 3; i++) {
            for (let j = 0; j < 3; j++) {
                r.push(a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j]);
            }
        }
        return r;
    };
    // The frame of the palm in the scene with the wrist at zero, nine numbers
    // row by row: the fingers point along X of the scene, the thumb is up,
    // and the palm faces -Z, where the camera is.
    const mount = [0, 1, 0, 1, 0, 0, 0, 0, -1];
    // The rotation of the palm in the scene for the two angles of the wrist.
    const palmRotation = function (roll, bend) {
        const c1 = Math.cos(roll);
        const s1 = Math.sin(roll);
        const c2 = Math.cos(bend);
        const s2 = Math.sin(bend);
        const aboutY = [c1, 0, s1, 0, 1, 0, -s1, 0, c1];
        const aboutX = [1, 0, 0, 0, c2, -s2, 0, s2, c2];
        return multiply(mount, multiply(aboutY, aboutX));
    };
    // A vector of the palm in the scene, and a vector of the scene in the palm.
    const toScene = function (r, v) {
        return [r[0] * v[0] + r[1] * v[1] + r[2] * v[2], r[3] * v[0] + r[4] * v[1] + r[5] * v[2], r[6] * v[0] + r[7] * v[1] + r[8] * v[2]];
    };
    const toPalm = function (r, v) {
        return [r[0] * v[0] + r[3] * v[1] + r[6] * v[2], r[1] * v[0] + r[4] * v[1] + r[7] * v[2], r[2] * v[0] + r[5] * v[1] + r[8] * v[2]];
    };

    return {
        scale: scale, unit: u, fingers: fingers, palm: palm, wristLink: wristLink, forearm: forearm, wrist: wrist,
        mount: mount, multiply: multiply, palmRotation: palmRotation, toScene: toScene, toPalm: toPalm,
        byName: function (name) { return fingers.find(function (entry) { return entry.name === name; }); }
    };
})();
