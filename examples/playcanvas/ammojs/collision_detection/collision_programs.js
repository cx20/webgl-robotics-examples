// The stages of the Collision Detection sample as numbers and lists of
// steps, without Babylon.js or Havok.
//
// A step is one of:
//   { op: 'watch', reaction, label }        collision detection is armed; what
//                                           the arm does when it fires:
//                                           'none', 'stop', 'float' or 'retract'
//   { op: 'move', to: angles, seconds, label }  the joints go to these angles
//   { op: 'push', body, at, force, seconds, label }  a force from outside on a
//                                           point (`at`, in the frame of the body)
//   { op: 'release', label }                the reaction ends: the arm holds
//                                           where it is, and detection is off
//   { op: 'wait', seconds, label }
//   { op: 'mark', name }                    what is measured is kept under a name
// Joint angles are in degrees.
const CollisionPrograms = (function () {
    // Where the arm rests: the tool point at (-1.2, 1.3, 0), gripper down.
    const home = ArmModel.down(-1.2, 1.3, 0);
    // The joints follow their wanted angles like a mass on a spring of this
    // natural frequency (rad/s), with this damping ratio.
    const servo = { omega: 20, ratio: 1 };
    // The observer follows outside torques with a lag of 1 / gain (s).
    const gain = [40, 40, 40, 40, 40, 40];
    // A residual beyond these torques (N m) is a collision.
    const thresholds = [6, 8, 6, 2, 2, 1];
    // The pads that the arm runs into. Each is a body on a joint that lets it
    // slide along `axis`; a spring of `stiffness` N/m holds it in place, and
    // what the spring takes is the force on the pad. `stand` is the fixed
    // body that it slides on.
    const spring = { mass: 1, stiffness: 4000, damping: 40, travel: 0.1 };
    function around(degrees, radius) {
        const a = degrees * Math.PI / 180;
        return { x: -radius * Math.cos(a), z: radius * Math.sin(a), tangent: [Math.sin(a), 0, Math.cos(a)],
            radial: [-Math.cos(a), 0, Math.sin(a)] };
    }
    function yawed(angles, degrees) {
        const result = angles.slice();
        result[0] = degrees;
        return result;
    }
    // A post that the hand sweeps into: it slides along the way of the hand.
    function sweepPost(degrees) {
        const p = around(degrees, 1.2);
        return {
            name: 'post', link: 'hand', center: [p.x, 0.85, p.z], size: [0.1, 0.5, 0.1], axis: p.tangent,
            stand: { center: [p.x, 0.275, p.z], size: [0.16, 0.55, 0.16] }
        };
    }
    // A pad that the upper arm leans into, held by a column further out.
    function upperArmPad(degrees) {
        const p = around(degrees, 0.39);
        const q = around(degrees, 0.75);
        return {
            name: 'upper-arm-pad', link: 'upper-arm', center: [p.x, 1.05, p.z], size: [0.1, 0.4, 0.24], axis: p.radial,
            stand: { center: [q.x, 0.65, q.z], size: [0.12, 1.3, 0.12] }, yaw: degrees
        };
    }
    // A pad under the forearm.
    function forearmPad(degrees) {
        const p = around(degrees, 0.55);
        return {
            name: 'forearm-pad', link: 'forearm', center: [p.x, 1.63, p.z], size: [0.22, 0.06, 0.22], axis: [0, 1, 0],
            stand: { center: [p.x, 0.79, p.z], size: [0.1, 1.58, 0.1] }, yaw: degrees
        };
    }
    // A pad under the hand.
    function handPad(degrees) {
        const p = around(degrees, 1.2);
        return {
            name: 'hand-pad', link: 'hand', center: [p.x, 0.77, p.z], size: [0.3, 0.06, 0.3], axis: [0, 1, 0],
            stand: { center: [p.x, 0.37, p.z], size: [0.12, 0.74, 0.12] }, yaw: degrees
        };
    }

    const sweep = { from: -30, to: 40, post: 15, seconds: 3.5 };

    function free() {
        const low = ArmModel.down(-1.3, 0.95, 0);
        return [
            { op: 'wait', seconds: 1, label: 'The arm rests' },
            { op: 'watch', reaction: 'stop', label: 'Detection is on; nothing is in the way' },
            { op: 'move', to: yawed(home, -50), seconds: 1.5, label: 'A turn of the base' },
            { op: 'move', to: yawed(home, 50), seconds: 2, label: 'A fast turn of 100 degrees' },
            { op: 'move', to: yawed(low, 0), seconds: 1.5, label: 'Down, while the base turns back' },
            { op: 'move', to: yawed(low, -40), seconds: 1.2, label: 'A turn of the base, low' },
            { op: 'move', to: home, seconds: 1.5, label: 'Home' },
            { op: 'wait', seconds: 0.5, label: 'The arm rests' },
            { op: 'mark', name: 'free' }
        ];
    }

    // A push of 40 N down on the middle of the forearm, then of 30 N on the
    // tool point toward the base. Detection reports, and the arm holds on.
    function push() {
        return [
            { op: 'wait', seconds: 1, label: 'The arm rests' },
            { op: 'watch', reaction: 'none', label: 'Detection is on and only reports' },
            { op: 'push', body: 'forearm', at: [0, 0, 0], force: [0, -40, 0], seconds: 2, label: 'A push of 40 N down on the forearm' },
            { op: 'mark', name: 'forearm' },
            { op: 'wait', seconds: 1, label: 'The push ends' },
            { op: 'mark', name: 'forearm-after' },
            { op: 'release', label: 'Detection is off' },
            { op: 'watch', reaction: 'none', label: 'Detection is on and only reports' },
            { op: 'push', body: 'tool-flange', at: [0, 0.08, 0], force: [30, 0, 0], seconds: 2, label: 'A push of 30 N on the tool, toward the base' },
            { op: 'mark', name: 'tool' },
            { op: 'wait', seconds: 1, label: 'The push ends' },
            { op: 'mark', name: 'tool-after' }
        ];
    }

    // The hand sweeps into the post; the reaction is what differs. The turn
    // takes `seconds` (sweep.seconds when not given).
    function hit(reaction, seconds) {
        return [
            { op: 'move', to: yawed(home, sweep.from), seconds: 1.5, label: 'The arm turns away from the post' },
            { op: 'wait', seconds: 0.3, label: 'The arm rests' },
            { op: 'watch', reaction: reaction, label: 'Detection is on' },
            { op: 'move', to: yawed(home, sweep.to), seconds: seconds || sweep.seconds, hit: true, label: 'The arm turns; the post is in the way' },
            { op: 'wait', seconds: 1.5, label: 'After the collision' },
            { op: 'mark', name: 'hit' },
            { op: 'release', label: 'The reaction ends' },
            { op: 'move', to: yawed(home, sweep.from), seconds: 2, label: 'The arm turns back' }
        ];
    }

    // Three touches, each on another link, each in the plane of the arm: the
    // last joint that feels a touch names the link.
    function which() {
        const lean = [0, 25, 60, 0, 95, 90];
        const bend = [0, -3.5, 112, 0, 75, 90];
        const down = ArmModel.down(-1.2, 0.95, 0);
        const steps = [];
        const touch = function (name, yaw, to, seconds) {
            steps.push(
                { op: 'move', to: yawed(home, yaw), seconds: 1.5, label: 'The arm turns to the ' + name + ' pad' },
                { op: 'wait', seconds: 0.3, label: 'The arm rests' },
                { op: 'watch', reaction: 'retract', label: 'Detection is on' },
                { op: 'move', to: yawed(to, yaw), seconds: seconds, hit: true, label: 'The ' + name + ' goes toward its pad' },
                { op: 'wait', seconds: 1, label: 'After the touch' },
                { op: 'mark', name: name },
                { op: 'release', label: 'The reaction ends' },
                { op: 'move', to: yawed(home, yaw), seconds: 1.2, label: 'Back' });
        };
        touch('upper-arm', -60, lean, 2.5);
        touch('forearm', 0, bend, 2.5);
        touch('hand', 60, down, 2);
        steps.push({ op: 'move', to: home, seconds: 1.5, label: 'Home' });
        return steps;
    }

    return {
        home: home, servo: servo, gain: gain, thresholds: thresholds, spring: spring, sweep: sweep,
        around: around, yawed: yawed, sweepPost: sweepPost, upperArmPad: upperArmPad, forearmPad: forearmPad, handPad: handPad,
        free: free, push: push, hit: hit, which: which
    };
})();
