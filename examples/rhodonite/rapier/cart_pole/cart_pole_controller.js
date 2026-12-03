// The controller of the cart, without Babylon.js or Havok. It reads where the
// cart is and the angle of the pole, as encoders give them, and gives the
// force of the motor. The state is [x, theta, x', theta'] as in CartPoleModel.
//
// Modes:
//   'off'      no force
//   'balance'  the LQR keeps the pole up and the cart at `wanted` (m); when
//              the pole leans more than FALL_ANGLE it has fallen, and the
//              controller brakes
//   'swing'    the energy of the pole is pumped up to what it has at the top
//              (Astrom and Furuta), and the LQR takes over near the top
//   'brake'    the cart is slowed down
//
// The controller can see the state late: `delay` (s) is how old the state
// that it acts on is.
const CartPoleController = (function () {
    const Model = CartPoleModel;
    const Lqr = CartPoleLqr;
    // The pole has fallen when it leans more than this (rad) in balance.
    const FALL_ANGLE = 35 * Math.PI / 180;
    // The cart brakes with this force for each m/s (N s/m).
    const BRAKE = 100;
    // The swing: the cart accelerates with at most `most` (m/s^2), `gain`
    // times the energy that the pole lacks (1/(J s)), along the swing; it is
    // also kept near the middle of the track by `place` (1/s^2) and `slow`
    // (1/s). The LQR takes over when the pole is within `catchAngle` (rad) of
    // the top with no more than `catchEnergy` (J) too much or too little.
    const SWING = { most: 5, gain: 30, place: 2, slow: 2.5, catchAngle: 20 * Math.PI / 180, catchEnergy: 0.15 };

    // options: { dt, q: [4 weights], r, limit, delay }
    function create(options) {
        const lin = Model.linearized();
        const discrete = Lqr.discretize(lin.A, lin.B, options.dt);
        const solved = Lqr.gains(discrete.Ad, discrete.Bd, options.q, options.r);
        return {
            dt: options.dt, q: options.q.slice(), r: options.r, limit: options.limit,
            A: lin.A, B: lin.B, Ad: discrete.Ad, Bd: discrete.Bd, K: solved.K,
            poles: Lqr.poles(lin.A, lin.B, solved.K),
            delaySteps: Math.round((options.delay || 0) / options.dt), seen: [],
            mode: 'off', wanted: 0, fallen: null, caught: null, time: 0, force: 0, raw: 0, saturated: false, state: null
        };
    }

    function setDelay(controller, seconds) {
        controller.delaySteps = Math.round(seconds / controller.dt);
    }

    function setMode(controller, mode) {
        controller.mode = mode;
        if (mode === 'balance' || mode === 'swing') {
            controller.fallen = null;
        }
        if (mode === 'swing') {
            controller.caught = null;
        }
    }

    // The force for the balance: -K (state - wanted), with the pole angle
    // taken from the top, however many turns it has made.
    function balanceForce(controller, state) {
        const error = [state[0] - controller.wanted, Model.wrap(state[1]), state[2], state[3]];
        return -controller.K.reduce(function (sum, k, i) { return sum + k * error[i]; }, 0);
    }

    function swingForce(state) {
        const energy = Model.energy(state[1], state[3]);
        const along = state[3] * Math.cos(state[1]);
        // At rest at the bottom there is no swing to follow yet: start one.
        const sign = Math.abs(along) < 1e-3 ? 1 : Math.sign(along);
        const pump = Math.max(-SWING.most, Math.min(SWING.most, SWING.gain * energy * sign));
        const a = pump - SWING.place * state[0] - SWING.slow * state[2];
        return Model.forceFor(state, a);
    }

    // One step: the measured state now, and the force for the step.
    function update(controller, measured, dt) {
        controller.time += dt;
        controller.seen.push(measured.slice());
        while (controller.seen.length > controller.delaySteps + 1) {
            controller.seen.shift();
        }
        const state = controller.seen[0];
        controller.state = state;
        let force = 0;
        if (controller.mode === 'swing') {
            const near = Math.abs(Model.wrap(state[1])) < SWING.catchAngle &&
                Math.abs(Model.energy(state[1], state[3])) < SWING.catchEnergy;
            if (near) {
                controller.mode = 'balance';
                controller.caught = { time: controller.time, angle: Model.wrap(state[1]), rate: state[3], x: state[0] };
            } else {
                force = swingForce(state);
            }
        }
        if (controller.mode === 'balance') {
            if (Math.abs(Model.wrap(state[1])) > FALL_ANGLE) {
                controller.fallen = { time: controller.time, angle: Model.wrap(state[1]), x: state[0] };
                controller.mode = 'brake';
            } else {
                force = balanceForce(controller, state);
            }
        }
        if (controller.mode === 'brake') {
            force = -BRAKE * state[2];
        }
        controller.raw = force;
        controller.force = Math.max(-controller.limit, Math.min(controller.limit, force));
        controller.saturated = Math.abs(force) > controller.limit;
        return controller.force;
    }

    // The linear model run with the same gains, limit and delay, from a
    // state, while the wanted place is `wanted(t)`: what the LQR should do in
    // theory. Returns a state for every step, the first being `start`.
    function predict(controller, start, seconds, wanted) {
        const steps = Math.round(seconds / controller.dt);
        const states = [start.slice()];
        const seen = [start.slice()];
        let s = start.slice();
        for (let n = 0; n < steps; n++) {
            const old = seen[Math.max(0, seen.length - 1 - controller.delaySteps)];
            const target = wanted ? wanted(n * controller.dt) : 0;
            const error = [old[0] - target, old[1], old[2], old[3]];
            let force = -controller.K.reduce(function (sum, k, i) { return sum + k * error[i]; }, 0);
            force = Math.max(-controller.limit, Math.min(controller.limit, force));
            s = controller.Ad.map(function (row, i) {
                return row.reduce(function (sum, v, j) { return sum + v * s[j]; }, 0) + controller.Bd[i][0] * force;
            });
            states.push(s);
            seen.push(s);
            if (seen.length > controller.delaySteps + 2) {
                seen.shift();
            }
        }
        return states;
    }

    // The shortest delay (s) at which the LQR no longer holds the linear
    // model: a small lean grows instead of dying away. The delay is found
    // to a step by halving the range.
    function criticalDelay(controller) {
        const grows = function (steps) {
            const test = Object.assign({}, controller, { delaySteps: steps, limit: Infinity });
            const states = predict(test, [0, 0.001, 0, 0], 20);
            const late = states.slice(-Math.round(2 / controller.dt));
            return Math.max.apply(null, late.map(function (s) { return Math.abs(s[1]); })) > 0.001;
        };
        let low = 0;
        let high = Math.round(0.5 / controller.dt);
        if (!grows(high)) {
            return Infinity;
        }
        while (high - low > 1) {
            const middle = Math.floor((low + high) / 2);
            if (grows(middle)) {
                high = middle;
            } else {
                low = middle;
            }
        }
        return high * controller.dt;
    }

    return {
        FALL_ANGLE: FALL_ANGLE, BRAKE: BRAKE, SWING: SWING,
        create: create, setDelay: setDelay, setMode: setMode, update: update, predict: predict,
        criticalDelay: criticalDelay, balanceForce: balanceForce, swingForce: swingForce
    };
})();
