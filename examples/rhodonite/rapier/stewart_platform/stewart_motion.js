// The motions of the Stewart Platform sample: moves between poses, a ride
// that uses all six freedoms at once, the control that leads a ball on the
// plate, and the programs of the Auto Demo as lists of steps for StewartTask.
// A pose is given here by its six numbers { x, y, z, roll, pitch, yaw } in m
// and degrees. It does not depend on Babylon.js or Havok.
const StewartMotion = (function () {
    const K = StewartKinematics;
    const DEG = Math.PI / 180;
    const KEYS = ['x', 'y', 'z', 'roll', 'pitch', 'yaw'];
    const GRAVITY = 9.81;

    // The legs: servo gain (1/s) and the largest force of a motor (N).
    const LEG = { gain: 12, force: 120 };
    // The plate and what it carries (kg, m). The load is bolted to the middle
    // of the plate; its centre is `loadHeight` above the joints of the plate.
    const PLATE = { mass: 5, radius: 0.42, thickness: 0.03, loadHeight: 0.08 };
    const BALL = { radius: 0.04, mass: 0.2 };
    // Ball control: the plate tilts so that the ball is pushed toward its
    // target as a spring with a damper would push it. `frequency` (rad/s) and
    // `damping` describe that spring, `tilt` is the largest tilt (deg), and
    // the tilt follows its command with the time constant `lag` (s). A ball
    // that lies still off its target is pushed harder and harder until it
    // starts: `push` (1/s^3) is how fast, for a ball slower than `still`
    // (m/s) and more than `near` (m) from its target, and the push fades
    // with the time constant `fade` (s) once the ball rolls.
    const CONTROL = { frequency: 3.2, damping: 0.9, tilt: 7, lag: 0.04, push: 15, still: 0.01, near: 0.008, fade: 0.3 };
    // A ball that rolls without slipping is driven by 5/7 of the slope.
    const ROLLING = 5 / 7;
    // The push that the ball gets in the demo, as a finger would give it
    // (N s along [x, z]). It starts the ball of 0.2 kg at 0.4 m/s.
    const PUSH = [0, 0.08];
    // The circle on which the ball is led: radius (m) and time of a lap (s).
    const CIRCLE = { radius: 0.12, period: 4.5, laps: 2 };
    // The ride: time of a lap (s) and its amplitudes.
    const RIDE = { period: 4, seconds: 11, ramp: 1.5, sway: 0.06, heave: 0.03, tilt: 8, yaw: 10 };
    // The load of the last stage (kg), and the pose it is carried to.
    const HEAVY = { mass: 45, pose: { x: 0.10, y: 0.63 } };

    function smootherstep(value) {
        const x = Math.min(Math.max(value, 0), 1);
        return x * x * x * (x * (6 * x - 15) + 10);
    }

    // The six numbers of a pose: home, with the given ones in their place.
    function at(values) {
        return Object.assign({}, K.home, values || {});
    }

    // A pose between two poses; share runs from 0 to 1.
    function blend(from, to, share) {
        const result = {};
        for (const key of KEYS) {
            result[key] = from[key] + (to[key] - from[key]) * share;
        }
        return result;
    }

    // The pose of a move from rest to rest after `elapsed` of its `seconds`.
    function moving(from, to, elapsed, seconds) {
        return blend(from, to, smootherstep(elapsed / seconds));
    }

    // The ride after `elapsed` s: the plate goes around a circle and bobs up
    // and down, while it leans into the circle and turns left and right. It
    // starts and ends at home.
    function ride(elapsed) {
        const size = smootherstep(elapsed / RIDE.ramp) * smootherstep((RIDE.seconds - elapsed) / RIDE.ramp);
        const angle = 2 * Math.PI * elapsed / RIDE.period;
        return at({
            x: RIDE.sway * size * Math.cos(angle) - RIDE.sway * size,
            z: RIDE.sway * size * Math.sin(angle),
            y: K.home.y + RIDE.heave * size * Math.sin(2 * angle),
            roll: RIDE.tilt * size * Math.sin(angle),
            pitch: -RIDE.tilt * size * Math.cos(angle),
            yaw: RIDE.yaw * size * Math.sin(angle / 2)
        });
    }

    // Where the ball should be on the plate after `elapsed` s of the circle:
    // { position, velocity, acceleration } as [x, z]. The circle grows from
    // the middle and closes into it again.
    function circleTarget(elapsed) {
        const total = CIRCLE.period * CIRCLE.laps;
        const rate = 2 * Math.PI / CIRCLE.period;
        const step = 1e-3;
        function point(time) {
            const size = CIRCLE.radius * smootherstep(time / 1.5) * smootherstep((total - time) / 1.5);
            return [size * Math.cos(rate * time), size * Math.sin(rate * time)];
        }
        const before = point(elapsed - step);
        const now = point(elapsed);
        const after = point(elapsed + step);
        return {
            position: now,
            velocity: [(after[0] - before[0]) / (2 * step), (after[1] - before[1]) / (2 * step)],
            acceleration: [(after[0] - 2 * now[0] + before[0]) / (step * step), (after[1] - 2 * now[1] + before[1]) / (step * step)]
        };
    }

    // The tilt that leads the ball: `error` is target minus ball and
    // `velocity` that of the target minus that of the ball, both [x, z] on
    // the plate; `feed` is the acceleration of the target. Returns { roll,
    // pitch } in degrees. The plate slopes down toward where the ball should
    // speed up to. With `memory` ({ push: [0, 0] }, kept by the caller), the
    // speed of the ball on the plate and the time step, a ball that lies
    // still off its target is pushed until it starts.
    function ballTilt(error, velocity, feed, memory, ballSpeed, dt) {
        const limit = Math.sin(CONTROL.tilt * DEG);
        if (memory) {
            const stuck = ballSpeed < CONTROL.still && Math.hypot(error[0], error[1]) > CONTROL.near;
            memory.push = memory.push.map(function (value, axis) {
                return stuck ? value + CONTROL.push * error[axis] * dt : value * Math.max(0, 1 - dt / CONTROL.fade);
            });
        }
        const slope = [0, 1].map(function (axis) {
            const wanted = CONTROL.frequency * CONTROL.frequency * error[axis] +
                2 * CONTROL.damping * CONTROL.frequency * velocity[axis] + (feed ? feed[axis] : 0) +
                (memory ? memory.push[axis] : 0);
            return wanted / (ROLLING * GRAVITY);
        });
        const size = Math.hypot(slope[0], slope[1]);
        const scale = size > limit ? limit / size : 1;
        // A positive pitch lifts the side of +X, and a positive roll lowers
        // the side of +Z.
        return { roll: Math.asin(slope[1] * scale) / DEG, pitch: -Math.asin(slope[0] * scale) / DEG };
    }

    function move(values, seconds, label) {
        return { op: 'move', pose: at(values), seconds: seconds, label: label };
    }

    // One freedom after the other: to one side, to the other and back.
    function sweep(entries) {
        let steps = [{ op: 'mark', name: 'begin' }];
        for (const entry of entries) {
            const there = {};
            const back = {};
            there[entry.key] = K.home[entry.key] + entry.size;
            back[entry.key] = K.home[entry.key] - entry.size;
            steps = steps.concat([
                move(there, entry.seconds, entry.name + ': ' + entry.there),
                { op: 'mark', name: 'pose', data: { key: entry.key } },
                move(back, 1.6 * entry.seconds, entry.name + ': ' + entry.back),
                { op: 'mark', name: 'pose', data: { key: entry.key } },
                move({}, entry.seconds, entry.name + ': back to the middle')
            ]);
        }
        return steps;
    }

    function translations() {
        return sweep([
            { key: 'x', size: 0.10, seconds: 1.0, name: 'Surge', there: '100 mm forward', back: '100 mm backward' },
            { key: 'z', size: 0.10, seconds: 1.0, name: 'Sway', there: '100 mm to one side', back: '100 mm to the other' },
            { key: 'y', size: 0.08, seconds: 1.0, name: 'Heave', there: '80 mm up', back: '80 mm down' }
        ]);
    }

    function rotations() {
        return sweep([
            { key: 'roll', size: 12, seconds: 1.0, name: 'Roll', there: '12 deg', back: '-12 deg' },
            { key: 'pitch', size: 12, seconds: 1.0, name: 'Pitch', there: '12 deg', back: '-12 deg' },
            { key: 'yaw', size: 20, seconds: 1.0, name: 'Yaw', there: '20 deg', back: '-20 deg' }
        ]);
    }

    function rideProgram() {
        return [
            { op: 'mark', name: 'begin' },
            { op: 'pattern', name: 'ride', seconds: RIDE.seconds, label: 'All six freedoms at once' },
            move({}, 0.5, 'Home')
        ];
    }

    function ballProgram() {
        return [
            { op: 'mark', name: 'begin' },
            move({}, 0.5, 'Home'),
            { op: 'ball', drop: [0.16, -0.10], label: 'A ball is put on the plate' },
            { op: 'balance', target: 'center', seconds: 1.5, label: 'The ball is led to the middle' },
            { op: 'mark', name: 'centered' },
            { op: 'push', impulse: PUSH, label: 'The ball is pushed' },
            { op: 'balance', target: 'center', seconds: 1, label: 'The ball is pushed, and led back' },
            { op: 'mark', name: 'recovered' },
            { op: 'balance', target: 'circle', seconds: CIRCLE.period * CIRCLE.laps, label: 'The ball is led around a circle' },
            { op: 'mark', name: 'circled' },
            { op: 'balance', target: 'center', seconds: 1, label: 'The ball rests in the middle' },
            { op: 'ball', drop: null, label: 'The ball is taken away' },
            move({}, 0.8, 'Home')
        ];
    }

    function loadProgram() {
        return [
            { op: 'mark', name: 'begin' },
            move({}, 0.5, 'Home'),
            { op: 'load', mass: HEAVY.mass, label: 'A load of ' + HEAVY.mass + ' kg is put on the plate' },
            { op: 'wait', seconds: 1.5, label: 'The legs hold the load at home' },
            { op: 'mark', name: 'held' },
            move(HEAVY.pose, 2, 'Forward and down with the load'),
            { op: 'wait', seconds: 1, label: 'The legs hold the load there' },
            move({}, 2, 'Home'),
            { op: 'load', mass: 0, label: 'The load is taken away' }
        ];
    }

    // The stages of the Auto Demo, in their order. `fails` marks the stage
    // that is expected to end in a failure.
    const stages = [
        { key: 'translations', name: 'Surge, sway and heave', program: translations },
        { key: 'rotations', name: 'Roll, pitch and yaw', program: rotations },
        { key: 'ride', name: 'All six freedoms at once', program: rideProgram },
        { key: 'ball', name: 'A ball on the plate', program: ballProgram },
        { key: 'load', name: 'A load that is too heavy', program: loadProgram, fails: true }
    ];

    return Object.freeze({
        KEYS: KEYS,
        LEG: Object.freeze(LEG),
        PLATE: Object.freeze(PLATE),
        BALL: Object.freeze(BALL),
        CONTROL: Object.freeze(CONTROL),
        ROLLING: ROLLING,
        PUSH: Object.freeze(PUSH),
        CIRCLE: Object.freeze(CIRCLE),
        RIDE: Object.freeze(RIDE),
        HEAVY: Object.freeze(HEAVY),
        smootherstep: smootherstep,
        at: at,
        blend: blend,
        moving: moving,
        ride: ride,
        circleTarget: circleTarget,
        ballTilt: ballTilt,
        move: move,
        stages: stages
    });
})();
