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
//   { op: 'brace', finger: name, against: [names], seconds, label }
//         the spring of this finger has given way to the pressing fingers: its target goes forward by as much
//   { op: 'spring', fingers: [names], label }   the caps go away: each spring stays where it pushes with the force of its cap
//   { op: 'slide', tips: { name: [dx, dy, dz] }, seconds, label }   the targets of the tips move by this much
//   { op: 'let', fingers: [names], label }      the fingers stop pressing: their targets are where their tips are
//   { op: 'orbit', about: [y, z], tips: { name: angle }, seconds, label }
//         the tips go around the line along x through this point, each by its angle, and go on pressing toward it
//   { op: 'open', about: [y, z], fingers: [names], seconds, label }   the tips go straight away from that line, by 8 mm
//   { op: 'centre', about: [y, z], radius, fingers: [names], seconds, label }
//         the tips lie on a round thing of this radius: they go, all alike, by as much as brings its axis back to that line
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
    const ring = HandModel.byName('ring');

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
        // The same cube, half way between the index and the middle finger.
        block: { shape: 'box', size: 30 * u, mass: 0.03 * m, at: [21 * u, 88 * u, 62 * u], stand: 36 * u },
        ball: { shape: 'ball', radius: 22.5 * u, mass: 0.05 * m, at: [21 * u, 88 * u, 62 * u], stand: 36 * u },
        roller: { shape: 'prism', radius: 12 * u, length: 70 * u, mass: 0.03 * m, at: [10.5 * u, 88 * u, 62 * u], stand: 36 * u }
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
    //   hold     thumb on one of these faces of the block, index and middle on the other
    //   tripod   thumb, index and middle around the ball, in the plane through its centre
    //   roller   thumb on one side, three fingers on the other: seen along the roller they
    //            stand around it, and all of them can go around it by `turned`
    // The roller between four fingertips. Seen along the roller, the thumb is
    // on one side and three fingers are on the other, `apart` to either side
    // of the point across from the thumb: a round thing between two points
    // that face each other is pressed out sideways. The middle finger is on
    // one side of that point, and the index and the ring finger, which are
    // as far from it to either side along the roller, are on the other: with
    // twice the force on the middle finger nothing turns the roller over.
    //
    // To roll the roller the tips go around its axis, by `sweep` to either
    // side, or by as much as `reach`. A round tip that does not turn rolls on
    // the roller: when a tip of radius b goes around a roller of radius r by
    // an angle, the roller turns by (1 + b / r) times that angle. The thumb
    // is thicker than the fingers and goes around by less, so that all turn
    // the roller alike. But the last link of a finger does turn as the finger
    // bends, and what it turns by is taken off, b / r times: see `rolled`.
    const rolling = { apart: 30 * DEG, sweep: 22.5 * DEG, reach: 24 * DEG };
    const gear = 1 + index.radius / objects.roller.radius;
    const thumbGear = gear / (1 + thumb.radius / objects.roller.radius);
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
        hold: function () {
            const c = objects.block.at;
            const half = objects.block.size / 2;
            return {
                thumb: [c[0], c[1] - half - thumb.radius, c[2]],
                index: [index.base[0], c[1] + half + index.radius, c[2]],
                middle: [middle.base[0], c[1] + half + middle.radius, c[2]]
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
        roller: function (turned) {
            const c = objects.roller.at;
            const at = function (finger, x, angle) {
                const d = objects.roller.radius + finger.radius;
                return [x, c[1] + d * Math.cos(angle), c[2] + d * Math.sin(angle)];
            };
            const by = turned || 0;
            return {
                thumb: at(thumb, c[0], Math.PI + by * thumbGear),
                index: at(index, index.base[0], -rolling.apart + by),
                middle: at(middle, middle.base[0], rolling.apart + by),
                ring: at(ring, ring.base[0], -rolling.apart + by)
            };
        }
    };

    // How far the roller turns when the tips go around it from one angle to
    // another (rad), as the fingers know it beforehand: for a finger whose
    // tip goes around by an angle while its last link turns by `link`, that
    // is (1 + b / r) * angle - (b / r) * link. The last link turns by what the
    // three joints of the finger bend by; the mean of the three fingers.
    const rolled = function (from, to) {
        const a = contacts.roller(from);
        const b = contacts.roller(to);
        let total = 0;
        ['index', 'middle', 'ring'].forEach(function (name) {
            const finger = HandModel.byName(name);
            const ratio = finger.radius / objects.roller.radius;
            const qa = K.solve(finger, a[name]);
            const qb = K.solve(finger, b[name]);
            const link = qb[1] + qb[2] + qb[3] - qa[1] - qa[2] - qa[3];
            total += (1 + ratio) * (to - from) - ratio * link;
        });
        return total / 3;
    };
    // A whole turn of the roller: how many times the fingers take it, and
    // how far they go around it to either side each time (rad).
    const wholeTurn = function () {
        const grasps = Math.ceil(2 * Math.PI / rolled(-rolling.reach, rolling.reach) - 1e-9);
        let low = 0;
        let high = rolling.reach;
        for (let pass = 0; pass < 30; pass++) {
            const middle = (low + high) / 2;
            if (rolled(-middle, middle) < 2 * Math.PI / grasps) {
                low = middle;
            } else {
                high = middle;
            }
        }
        return { grasps: grasps, sweep: (low + high) / 2 };
    };

    // A grasp with the tips: the fingers go to a pose from which their tips
    // are `back` away from the thing, the thumb goes to its place on the
    // thing, and the other fingers press toward `toward` with `force` each:
    // a point, a point for every finger by name, or the tip of the thumb.
    // The fingers do not come to the thing at the same moment, and the first
    // would push it over on its stand: they close with `touch`, a light
    // force, and press harder once all of them are on the thing. Then they
    // go on pressing with that force, wherever the thing goes; with `stiff`
    // they become springs that stay where they are, which keeps a thing from
    // leaning between them; before that the thumb, a spring that has given
    // way to them, pushes the thing back to where it was. A grasp with
    // `spring` closes with the whole
    // force and its fingers become springs at once.
    const back = 12 * u;
    const touch = 0.3 * m;
    const tipGrasp = function (points, toward, force, options) {
        const spring = Boolean(options && options.spring);
        const stiff = Boolean(options && options.stiff);
        const again = Boolean(options && options.again);
        const share = options && options.share || {};
        const names = Object.keys(points);
        const before = {};
        // Fingers that take no part stay as they are, out of the way.
        const pose = {};
        const near = {};
        const press = {};
        const harder = {};
        names.forEach(function (name) {
            const goal = !toward ? points.thumb : Array.isArray(toward) ? toward : toward[name];
            const aim = name === 'thumb' ? null : unit(K.sub(goal, points[name]));
            before[name] = name === 'thumb' ? shift(points[name], [0, -back, 0]) : shift(points[name], aim.map(function (v) { return -v * back; }));
            pose[name] = angles(HandModel.byName(name), before[name]);
            // The fingers stop 2 mm short of the thing; they find it by pressing.
            near[name] = name === 'thumb' ? points[name] : shift(points[name], aim.map(function (v) { return -v * 2 * u; }));
            if (name !== 'thumb') {
                press[name] = { to: goal, force: spring ? force : Math.min(force, touch), spring: Boolean(spring) };
                harder[name] = force * (share[name] || 1);
            }
        });
        return [
            { op: 'shape', fingers: pose, seconds: again ? 0.6 : 1.2, label: again ? 'The fingers go back to where they began' : 'The fingers open around it' },
            { op: 'reach', tips: near, seconds: 0.8, label: 'The thumb goes to its place' },
            { op: 'press', tips: press, seconds: 2.0, label: 'The fingers close until they feel it' }
        ].concat(spring ? [] : [
            { op: 'force', tips: harder, seconds: 0.5, label: 'The fingers press harder' }
        ], stiff ? [
            { op: 'brace', finger: 'thumb', against: Object.keys(harder), seconds: 0.4, label: 'The thumb pushes back' },
            { op: 'wait', seconds: 0.3, label: 'The fingers press' },
            { op: 'spring', fingers: Object.keys(harder), label: 'The fingers stay where they are' }
        ] : [], [
            { op: 'wait', seconds: 0.4, label: 'The fingers press' },
            { op: 'mark', name: 'grasped' }
        ]);
    };
    const lower = [
        { op: 'stand', to: lift, seconds: 1.5, label: 'The stand goes down' },
        { op: 'wait', seconds: 1.0, label: 'The hand holds it by friction' },
        { op: 'mark', name: 'held' }
    ];

    // The force of one finger (N).
    const grip = { pinch: 3 * m, hold: 1.5 * m, tripod: 2 * m, roller: 1 * m };
    // The grasp of the roller with the tips `turned` around it: the fingers
    // press toward its axis.
    const axis = [objects.roller.at[1], objects.roller.at[2]];
    const rollerGrasp = function (turned, force, again) {
        const points = contacts.roller(turned);
        const inward = {};
        ['index', 'middle', 'ring'].forEach(function (name) { inward[name] = [points[name][0], axis[0], axis[1]]; });
        return tipGrasp(points, inward, force || grip.roller, { stiff: true, again: again, share: { middle: 2 } });
    };
    // The roller does not stay quite where it was while it rolls. The fingers
    // feel where it is, and bring it back.
    const centre = { op: 'centre', about: axis, radius: objects.roller.radius, fingers: ['thumb', 'index', 'middle', 'ring'], seconds: 0.4, label: 'The fingers bring the roller back to its place' };
    // The tips go around the roller by `by`.
    const roll = function (by, seconds, label) {
        return { op: 'orbit', about: axis, tips: { thumb: by * thumbGear, index: by, middle: by, ring: by }, seconds: seconds, label: label };
    };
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
            return tipGrasp(contacts.tripod(), objects.ball.at, force || grip.tripod, { spring: true }).concat(lower, [
                { op: 'wrist', roll: -40 * DEG, bend: 0, seconds: 1.5, label: 'The wrist turns' },
                { op: 'wrist', roll: 40 * DEG, bend: 0, seconds: 2.5, label: 'The wrist turns the other way' },
                { op: 'wrist', roll: 0, bend: 0, seconds: 1.5, label: 'The wrist turns back' },
                { op: 'mark', name: 'kept' }
            ]);
        },
        // A roller between the thumb and two fingers. The thumb goes one way
        // and the fingers the other way: the roller rolls between them.
        roll: function (force) {
            return rollerGrasp(0, force).concat(lower, [
                centre,
                roll(rolling.sweep, 1.6, 'The fingertips go around the roller'),
                { op: 'wait', seconds: 0.4, label: 'The roller has turned one way' },
                { op: 'mark', name: 'one way' },
                centre,
                roll(-2 * rolling.sweep, 3.2, 'The fingertips go around the other way'),
                { op: 'wait', seconds: 0.4, label: 'The roller has turned the other way' },
                { op: 'mark', name: 'other way' },
                centre,
                roll(rolling.sweep, 1.6, 'The fingertips go back to the middle'),
                { op: 'wait', seconds: 0.4, label: 'The roller is as it was' },
                { op: 'mark', name: 'back' }
            ]);
        },
        // A whole turn of the roller. The fingers roll it as far as they
        // reach, the stand comes up and takes it, and the fingers let go and
        // take it again from where they began.
        turn: function (force) {
            let steps = [];
            const whole = wholeTurn();
            const turns = whole.grasps;
            for (let k = 0; k < turns; k++) {
                steps = steps.concat(rollerGrasp(-whole.sweep, force, k > 0), [
                    { op: 'stand', to: 8 * u, seconds: 0.6, label: 'The stand goes down' },
                    centre,
                    roll(2 * whole.sweep, 1.8, 'The fingers roll the roller: ' + (k + 1) + ' of ' + turns),
                    { op: 'wait', seconds: 0.3, label: 'The roller has turned' },
                    { op: 'mark', name: 'turn ' + (k + 1) },
                    centre,
                    { op: 'stand', to: 0, seconds: 0.6, label: 'The stand comes up and takes the roller' },
                    { op: 'open', about: axis, fingers: ['thumb', 'index', 'middle', 'ring'], seconds: 0.5, label: 'The fingers let go' }
                ]);
            }
            return steps.concat([
                { op: 'wait', seconds: 0.5, label: 'The roller stands on the stand' },
                { op: 'mark', name: 'around' }
            ]);
        },
        // The cube between the thumb and two fingers, which press straight
        // across and then less and less, until the cube is lost.
        limit: function (force) {
            const points = contacts.hold();
            const across = {
                index: [points.index[0], points.thumb[1], points.index[2]],
                middle: [points.middle[0], points.thumb[1], points.middle[2]]
            };
            return tipGrasp(points, across, force || grip.hold).concat(lower, [
                { op: 'force', tips: { index: 0, middle: 0 }, seconds: 12, label: 'The two fingers press less and less' },
                { op: 'mark', name: 'let go' }
            ]);
        }
    };

    return {
        friction: friction, stiffness: stiffness, lift: lift, objects: objects, halfHeight: halfHeight,
        contacts: contacts, grip: grip, programs: programs, tipGrasp: tipGrasp, lower: lower,
        rolling: rolling, rolled: rolled, wholeTurn: wholeTurn
    };
})();
