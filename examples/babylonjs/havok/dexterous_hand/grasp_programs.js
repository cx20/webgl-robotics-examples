// The stages of the Dexterous Hand sample as numbers and lists of steps,
// without Babylon.js or Havok. Points are in the frame of the palm (see
// hand_model.js), in metres; angles are radians.
//
// A step is one of:
//   { op: 'shape', fingers: { name: angles }, seconds, label }
//         the joints of these fingers go to these angles, each on a spring of its own
//   { op: 'wrap', fingers: { name: angles }, limit: [4 torques], speed, seconds, label }
//         motors take the joints toward these angles at `speed` with no more than these torques,
//         until none of them moves any more: the fingers lie on what they hold, and go on pushing
//   { op: 'reach', tips: { name: point }, stiffness, seconds, label }
//         the tips are pulled to these points by virtual springs
//   { op: 'press', tips: { name: { to: point, force, spring } }, seconds, label }
//         the spring of a tip is capped along the line to `to`, and its target goes there: the tip
//         presses with `force` on what is in the way. The step ends when every spring is at its cap.
//         With `spring` the target then stops where the spring pushes with `force`, without a cap
//   { op: 'force', tips: { name: force }, seconds, label }   the caps go to these forces
//   { op: 'slide', tips: { name: [dx, dy, dz] }, seconds, label }   the targets of the tips move by this much
//   { op: 'let', fingers: [names], label }      the fingers stop pressing: their targets are where their tips are
//   { op: 'stand', to: height, seconds, label } the top of the stand goes to this height below where it began
//   { op: 'wrist', roll, bend, seconds, label }
//   { op: 'wait', seconds, label }
//   { op: 'mark', name }                        what is measured is kept under a name
// A step with `seconds` lasts that long; for a wrap and a press the seconds
// are the longest that it may take.
const GraspPrograms = (function () {
    const K = FingerKinematics;
    const DEG = Math.PI / 180;
    const u = HandModel.unit;
    const m = Math.pow(HandModel.scale, 3);
    const thumb = HandModel.byName('thumb');
    const index = HandModel.byName('index');
    const middle = HandModel.byName('middle');

    // The friction of the fingers and of what they hold.
    const friction = 0.8;
    // The virtual springs of the tips (N/m): of a finger that presses, and
    // of the thumb, which the fingers press against.
    const stiffness = { tip: 600 * HandModel.scale, thumb: 1500 * HandModel.scale };
    // How far the stand goes down.
    const lift = 70 * u;

    // What the hand holds. `at` is the centre with the wrist at zero; a
    // prism has its axis across the palm (x), which is up in the scene. The
    // can and the roller are prisms of 16 sides: that is what Havok makes of
    // a cylinder, and what is drawn.
    const objects = {
        can: { shape: 'prism', radius: 28 * u, length: 110 * u, mass: 0.15 * m, at: [0, 68 * u, 35 * u], stand: 60 * u },
        cube: { shape: 'box', size: 30 * u, mass: 0.03 * m, at: [28.5 * u, 88 * u, 62 * u], stand: 36 * u },
        ball: { shape: 'ball', radius: 22.5 * u, mass: 0.05 * m, at: [21 * u, 88 * u, 62 * u], stand: 36 * u },
        roller: { shape: 'prism', radius: 12 * u, length: 70 * u, mass: 0.03 * m, at: [21 * u, 88 * u, 62 * u], stand: 36 * u }
    };
    // Half of what a thing measures across the palm: how far its centre is
    // above the stand.
    const halfHeight = function (object) {
        return object.shape === 'prism' ? object.length / 2 : object.shape === 'box' ? object.size / 2 : object.radius;
    };

    const angles = function (finger, point) {
        const q = K.solve(finger, point);
        if (!q) {
            throw new Error('The ' + finger.name + ' does not reach ' + point.map(function (v) { return (v * 1000).toFixed(1); }).join(', '));
        }
        return q;
    };
    const shift = function (point, by) { return [point[0] + by[0], point[1] + by[1], point[2] + by[2]]; };
    const unit = function (v) {
        const length = Math.hypot(v[0], v[1], v[2]);
        return [v[0] / length, v[1] / length, v[2] / length];
    };

    // Where the tips are on a thing: the centre of the round end of a finger
    // is its radius away from the surface.
    //   pinch    thumb and index on the two faces of the cube that look along y
    //   tripod   thumb, index and middle around the ball, in the plane through its centre
    //   roller   thumb on one side, index and middle on the other, one above the other
    const contacts = {
        pinch: function () {
            const c = objects.cube.at;
            const half = objects.cube.size / 2;
            // The pinch is a little above the centre of the cube, which then hangs.
            return {
                thumb: [index.base[0], c[1] - half - thumb.radius, c[2]],
                index: [index.base[0], c[1] + half + index.radius, c[2]]
            };
        },
        tripod: function () {
            const c = objects.ball.at;
            const r = objects.ball.radius;
            const lean = 28 * DEG;
            return {
                thumb: [c[0], c[1] - r - thumb.radius, c[2]],
                index: [c[0] + (r + index.radius) * Math.sin(lean), c[1] + (r + index.radius) * Math.cos(lean), c[2]],
                middle: [c[0] - (r + middle.radius) * Math.sin(lean), c[1] + (r + middle.radius) * Math.cos(lean), c[2]]
            };
        },
        roller: function () {
            const c = objects.roller.at;
            const r = objects.roller.radius;
            return {
                thumb: [c[0], c[1] - r - thumb.radius, c[2]],
                index: [index.base[0], c[1] + r + index.radius, c[2]],
                middle: [middle.base[0], c[1] + r + middle.radius, c[2]]
            };
        }
    };

    // A grasp with the tips: the fingers go to a pose from which their tips
    // are `back` away from the thing, the thumb goes to its place on the
    // thing, and the other fingers press toward `toward` (a point, or the
    // tip of the thumb) with `force`.
    const back = 12 * u;
    const tipGrasp = function (points, toward, force, spring) {
        const names = Object.keys(points);
        const before = {};
        // Fingers that take no part stay as they are, out of the way.
        const pose = {};
        const near = {};
        const press = {};
        names.forEach(function (name) {
            const aim = name === 'thumb' ? null : unit(K.sub(toward || points.thumb, points[name]));
            before[name] = name === 'thumb' ? shift(points[name], [0, -back, 0]) : shift(points[name], aim.map(function (v) { return -v * back; }));
            pose[name] = angles(HandModel.byName(name), before[name]);
            // The fingers stop 2 mm short of the thing; they find it by pressing.
            near[name] = name === 'thumb' ? points[name] : shift(points[name], aim.map(function (v) { return -v * 2 * u; }));
            if (name !== 'thumb') {
                press[name] = { to: toward || points.thumb, force: force, spring: Boolean(spring) };
            }
        });
        return [
            { op: 'shape', fingers: pose, seconds: 1.2, label: 'The fingers open around it' },
            { op: 'reach', tips: near, seconds: 0.8, label: 'The thumb goes to its place' },
            { op: 'press', tips: press, seconds: 2.0, label: 'The fingers close until they feel it' },
            { op: 'wait', seconds: 0.4, label: 'The fingers press' },
            { op: 'mark', name: 'grasped' }
        ];
    };
    const lower = [
        { op: 'stand', to: lift, seconds: 1.5, label: 'The stand goes down' },
        { op: 'wait', seconds: 1.0, label: 'The hand holds it by friction' },
        { op: 'mark', name: 'held' }
    ];

    const grip = { pinch: 3 * m, tripod: 2 * m, roller: 2.5 * m };
    // The most that the motor of each joint gives while the hand wraps (N m).
    const wrapTorque = [0.3, 0.5, 0.3, 0.15].map(function (value) { return value * m * HandModel.scale; });

    const programs = {
        // A can in the whole hand: the fingers close until they lie on it.
        power: function () {
            const fingers = { thumb: [95 * DEG, 50 * DEG, 70 * DEG, 60 * DEG] };
            ['index', 'middle', 'ring', 'little'].forEach(function (name) { fingers[name] = [0, 90 * DEG, 100 * DEG, 75 * DEG]; });
            return [
                { op: 'shape', fingers: { thumb: [95 * DEG, -25 * DEG, 5 * DEG, 5 * DEG] }, seconds: 0.8, label: 'The thumb turns to face the fingers' },
                { op: 'wrap', fingers: fingers, limit: wrapTorque, speed: 1.5, seconds: 4, label: 'The fingers close until they lie on the can' },
                { op: 'wait', seconds: 0.3, label: 'The fingers hold the can' },
                { op: 'mark', name: 'grasped' }
            ].concat(lower, [
                { op: 'wrist', roll: -90 * DEG, bend: 0, seconds: 2.5, label: 'The wrist turns: the palm faces down' },
                { op: 'wait', seconds: 1.0, label: 'The can lies in the fingers' },
                { op: 'mark', name: 'turned' },
                { op: 'wrist', roll: -90 * DEG, bend: 35 * DEG, seconds: 1.5, label: 'The wrist bends' },
                { op: 'wrist', roll: 0, bend: 0, seconds: 2.5, label: 'The wrist turns back' },
                { op: 'wait', seconds: 0.8, label: 'The can is still in the hand' },
                { op: 'mark', name: 'back' }
            ]);
        },
        // A cube between the thumb and the index.
        pinch: function (force) {
            return tipGrasp(contacts.pinch(), null, force || grip.pinch).concat(lower, [
                { op: 'wait', seconds: 2.0, label: 'Two fingers hold the cube' },
                { op: 'mark', name: 'kept' }
            ]);
        },
        // A ball between the thumb, the index and the middle finger.
        tripod: function (force) {
            return tipGrasp(contacts.tripod(), objects.ball.at, force || grip.tripod, true).concat(lower, [
                { op: 'wrist', roll: -40 * DEG, bend: 0, seconds: 1.5, label: 'The wrist turns' },
                { op: 'wrist', roll: 40 * DEG, bend: 0, seconds: 2.5, label: 'The wrist turns the other way' },
                { op: 'wrist', roll: 0, bend: 0, seconds: 1.5, label: 'The wrist turns back' },
                { op: 'mark', name: 'kept' }
            ]);
        },
        // The cube again: the index presses less and less, until the cube slips.
        limit: function (force) {
            return tipGrasp(contacts.pinch(), null, force || grip.pinch).concat(lower, [
                { op: 'force', tips: { index: 0 }, seconds: 12, label: 'The index presses less and less' },
                { op: 'mark', name: 'let go' }
            ]);
        }
    };

    return {
        friction: friction, stiffness: stiffness, lift: lift, objects: objects, halfHeight: halfHeight,
        contacts: contacts, grip: grip, programs: programs, tipGrasp: tipGrasp, lower: lower
    };
})();
