// The arm of the Pick and Place sample with a peg in place of its gripper,
// as numbers, without Babylon.js or Havok: its joints, its forward kinematics
// and the boxes of its bodies.
//
// The sample builds its Havok bodies from the table of bodies below, and the
// dynamics take their masses from it. A vector is an array of three numbers,
// and a rotation a matrix of nine numbers, row by row.
const ArmModel = (function () {
    const DEG = Math.PI / 180;
    const joints = [
        { name: 'J1', min: -150, max: 150, torque: 160, speed: 45, color: '#387ace', axis: 'y' },
        { name: 'J2', min: -80, max: 80, torque: 320, speed: 40, color: '#e89538', axis: 'z' },
        { name: 'J3', min: -135, max: 135, torque: 300, speed: 45, color: '#20a69a', axis: 'z' },
        { name: 'J4', min: -170, max: 170, torque: 60, speed: 60, color: '#7356c5', axis: 'y' },
        { name: 'J5', min: -120, max: 120, torque: 80, speed: 60, color: '#d14f7f', axis: 'z' },
        { name: 'J6', min: -170, max: 170, torque: 30, speed: 75, color: '#c77f16', axis: 'y' }
    ];
    // The height of the first joint, and the length of each link along its Y.
    const baseHeight = 0.30;
    // The peg that the arm holds: a round bar in a chuck on the tool flange.
    // In Havok it is a prism of 16 sides whose corners are `radius` from its
    // axis: Havok keeps a convex hull of up to 18 sides as it is, and makes one
    // of more sides simpler and larger, by up to 1 mm for this peg. The last
    // link ends at the tip of the peg, so the tool point of the arm is that
    // tip.
    const peg = { radius: 0.04, length: 0.24, mass: 0.4 };
    const chuck = { radius: 0.08, length: 0.08, mass: 0.3 };
    const flangeEnd = 0.38;
    const lengths = [0.30, 1.20, 1.00, 0.28, 0.24, flangeEnd + chuck.length + peg.length];
    // Lengths that the closed forms below use: the shoulder above the floor,
    // the upper arm, the forearm up to the wrist pitch joint, and from that
    // joint to the tool point.
    const reach = { shoulder: baseHeight + lengths[0], upper: lengths[1], forearm: lengths[2] + lengths[3],
        wrist: lengths[4] + lengths[5] };

    // The bodies. `frame` is the joint frame that a body moves with (-1: it
    // stands on the floor), `at` its centre in that frame and `size` its box.
    // A round body is a cylinder along Y, a prism of 16 sides in Havok; `size`
    // is the box around it.
    // Bodies of the groups that are listed for a group can touch it; bodies
    // that a joint connects never do.
    const bodies = [
        { name: 'base', frame: -1, at: [0, 0.15, 0], size: [0.85, 0.30, 0.85], mass: 0, group: 0, color: '#48576b' },
        { name: 'rotating-base', frame: 0, at: [0, 0.12, 0], size: [0.56, 0.24, 0.56], round: true, mass: 3, group: 0, color: joints[0].color },
        { name: 'upper-arm', frame: 1, at: [0, 0.60, 0], size: [0.20, 1.20, 0.24], mass: 2.2, group: 1, color: joints[1].color },
        { name: 'forearm', frame: 2, at: [0, 0.50, 0], size: [0.16, 1.00, 0.20], mass: 1.6, group: 2, color: joints[2].color },
        { name: 'wrist-yaw-link', frame: 3, at: [0, 0.14, 0], size: [0.24, 0.28, 0.24], round: true, mass: 0.9, group: 3, color: joints[3].color },
        { name: 'wrist-pitch-link', frame: 4, at: [0, 0.12, 0], size: [0.22, 0.24, 0.22], mass: 0.7, group: 4, color: joints[4].color },
        { name: 'wrist-roll-link', frame: 5, at: [0, 0.11, 0], size: [0.22, 0.22, 0.22], round: true, mass: 0.5, group: 4, color: joints[5].color },
        { name: 'tool-flange', frame: 5, at: [0, 0.30, 0], size: [0.30, 0.16, 0.25], mass: 0.3, group: 4, color: '#65758c' },
        { name: 'chuck', frame: 5, at: [0, flangeEnd + chuck.length / 2, 0], size: [2 * chuck.radius, chuck.length, 2 * chuck.radius], round: true,
            mass: chuck.mass, group: 5, color: '#3b4656' },
        { name: 'peg', frame: 5, at: [0, flangeEnd + chuck.length + peg.length / 2, 0], size: [2 * peg.radius, peg.length, 2 * peg.radius], round: true,
            mass: peg.mass, group: 5, color: '#f0b429' }
    ];
    // Which groups can touch which: the base with everything from the forearm
    // on, the upper arm with the wrist and the hand, the forearm with the hand.
    const touches = [[2, 3, 4, 5], [4, 5], [0, 5], [0], [0, 1], [0, 1, 2]];

    function multiply(a, b) {
        const m = new Array(9);
        for (let r = 0; r < 3; r++) {
            for (let c = 0; c < 3; c++) {
                m[r * 3 + c] = a[r * 3] * b[c] + a[r * 3 + 1] * b[3 + c] + a[r * 3 + 2] * b[6 + c];
            }
        }
        return m;
    }
    function apply(m, v) {
        return [m[0] * v[0] + m[1] * v[1] + m[2] * v[2], m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
            m[6] * v[0] + m[7] * v[1] + m[8] * v[2]];
    }
    function turn(axis, degrees) {
        const c = Math.cos(degrees * DEG);
        const s = Math.sin(degrees * DEG);
        return axis === 'y' ? [c, 0, s, 0, 1, 0, -s, 0, c] : [c, -s, 0, s, c, 0, 0, 0, 1];
    }

    // The frames of the six joints for joint angles in degrees: where each
    // joint is and how its link is turned. The tool point is the end of the
    // last link.
    function forward(angles) {
        let position = [0, baseHeight, 0];
        let rotation = [1, 0, 0, 0, 1, 0, 0, 0, 1];
        const frames = [];
        for (let i = 0; i < 6; i++) {
            rotation = multiply(rotation, turn(joints[i].axis, angles[i]));
            frames.push({ position: position, rotation: rotation });
            const step = apply(rotation, [0, lengths[i], 0]);
            position = [position[0] + step[0], position[1] + step[1], position[2] + step[2]];
        }
        return { frames: frames, tool: position, rotation: rotation };
    }

    const identity = [1, 0, 0, 0, 1, 0, 0, 0, 1];
    // The boxes of the bodies for joint angles: centre, rotation and half sizes.
    function boxes(angles) {
        const frames = forward(angles).frames;
        return bodies.map(function (body) {
            const frame = body.frame < 0 ? { position: [0, 0, 0], rotation: identity } : frames[body.frame];
            const offset = apply(frame.rotation, body.at);
            return {
                name: body.name, group: body.group,
                center: [frame.position[0] + offset[0], frame.position[1] + offset[1], frame.position[2] + offset[2]],
                rotation: frame.rotation,
                half: [body.size[0] / 2, body.size[1] / 2, body.size[2] / 2]
            };
        });
    }

    // The shoulder and the elbow that put the wrist pitch joint at a radius
    // from the axis of the base and at a height above the floor (deg).
    function planar(radius, height) {
        const up = height - reach.shoulder;
        const cosine = (radius * radius + up * up - reach.upper * reach.upper - reach.forearm * reach.forearm) /
            (2 * reach.upper * reach.forearm);
        const elbow = Math.acos(Math.max(-1, Math.min(1, cosine)));
        const shoulder = Math.atan2(radius, up) -
            Math.atan2(reach.forearm * Math.sin(elbow), reach.upper + reach.forearm * Math.cos(elbow));
        return { shoulder: shoulder / DEG, elbow: elbow / DEG };
    }
    // With its joints at zero and its shoulder leant, the arm reaches toward -X.
    function yawTo(x, z) {
        return Math.atan2(z, -x) / DEG;
    }
    // The joint angles that hold the tool point at (x, y, z) with the peg
    // straight down, or level and looking away from the base.
    function down(x, y, z) {
        const angles = planar(Math.hypot(x, z), y + reach.wrist);
        return [yawTo(x, z), angles.shoulder, angles.elbow, 0, 180 - angles.shoulder - angles.elbow, 90];
    }
    function outward(x, y, z) {
        const angles = planar(Math.hypot(x, z) - reach.wrist, y);
        return [yawTo(x, z), angles.shoulder, angles.elbow, 0, 90 - angles.shoulder - angles.elbow, 90];
    }

    return {
        joints: joints, baseHeight: baseHeight, lengths: lengths, reach: reach, peg: peg, chuck: chuck,
        bodies: bodies, touches: touches,
        multiply: multiply, apply: apply, turn: turn, forward: forward, boxes: boxes,
        planar: planar, down: down, outward: outward
    };
})();
