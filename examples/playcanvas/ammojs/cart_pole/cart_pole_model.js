// The cart and the pole as numbers, without Babylon.js or Havok: their sizes
// and masses, the equations of motion, the model linearized about the top,
// and the energy of the pole.
//
// The state is [x, theta, x', theta']: where the cart is on its track (m,
// +X to the right), the angle of the pole from straight up (rad, positive
// when its top leans to +X), and their rates. The only input is the force
// of the motor on the cart along the track (N).
const CartPoleModel = (function () {
    const G = 9.81;
    const cart = { mass: 1.0, size: [0.30, 0.12, 0.16] };
    // A thin, square bar. Its hinge is at one end, on the front of the cart.
    const pole = { mass: 0.2, length: 0.6, width: 0.025 };
    // The track: the middle of the cart is at this height (m), and the end
    // stops leave the cart this far to either side of the middle.
    const track = { height: 1.1, travel: 1.0 };
    // The motor pushes with at most this much (N).
    const forceLimit = 20;

    const M = cart.mass;
    const m = pole.mass;
    // From the hinge to the middle of the pole, and the moment of inertia of
    // the pole about its middle and about the hinge.
    const l = pole.length / 2;
    const inertia = m * (pole.length * pole.length + pole.width * pole.width) / 12;
    const J = inertia + m * l * l;

    // x'' and theta'' for a state and a force, from
    //   (M + m) x'' + m l cos(theta) theta'' - m l sin(theta) theta'^2 = F
    //   m l cos(theta) x'' + J theta'' - m g l sin(theta) = 0
    function accelerations(state, force) {
        const c = Math.cos(state[1]);
        const s = Math.sin(state[1]);
        const a = M + m;
        const b = m * l * c;
        const first = force + m * l * s * state[3] * state[3];
        const second = m * G * l * s;
        const det = a * J - b * b;
        return [(J * first - b * second) / det, (a * second - b * first) / det];
    }

    function derivative(state, force) {
        const acc = accelerations(state, force);
        return [state[2], state[3], acc[0], acc[1]];
    }

    // One step of the equations with the fourth-order Runge-Kutta method and a
    // force that stays the same through the step.
    function step(state, force, dt) {
        const add = function (a, b, h) { return a.map(function (v, i) { return v + b[i] * h; }); };
        const k1 = derivative(state, force);
        const k2 = derivative(add(state, k1, dt / 2), force);
        const k3 = derivative(add(state, k2, dt / 2), force);
        const k4 = derivative(add(state, k3, dt), force);
        return state.map(function (v, i) { return v + dt * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]) / 6; });
    }

    // The equations linearized about the top: state' = A state + B force.
    function linearized() {
        const a = M + m;
        const b = m * l;
        const det = a * J - b * b;
        return {
            A: [
                [0, 0, 1, 0],
                [0, 0, 0, 1],
                [0, -b * m * G * l / det, 0, 0],
                [0, a * m * G * l / det, 0, 0]
            ],
            B: [[0], [0], [J / det], [-b / det]]
        };
    }

    // The energy of the pole alone, zero when it stands still at the top:
    // its kinetic energy about the hinge and its height.
    function energy(theta, rate) {
        return J * rate * rate / 2 + m * G * l * (Math.cos(theta) - 1);
    }

    // The force that gives the cart an acceleration `a`, with the pole as it
    // is: theta'' from the second equation, and the first one for the force.
    function forceFor(state, a) {
        const c = Math.cos(state[1]);
        const s = Math.sin(state[1]);
        const thetaAcc = (m * G * l * s - m * l * c * a) / J;
        return (M + m) * a + m * l * c * thetaAcc - m * l * s * state[3] * state[3];
    }

    // The period of a small swing of the hanging pole when the cart is free
    // to move, and when it is held still.
    function hangingPeriod(cartFree) {
        const effective = cartFree ? J - m * m * l * l / (M + m) : J;
        return 2 * Math.PI * Math.sqrt(effective / (m * G * l));
    }

    // The middle of the pole, and the centre of mass of cart and pole along
    // the track, which no inner force can move.
    function poleCenter(state) {
        return [state[0] + l * Math.sin(state[1]), track.height + l * Math.cos(state[1])];
    }

    function massCenter(state) {
        return (M * state[0] + m * poleCenter(state)[0]) / (M + m);
    }

    // An angle brought into (-pi, pi].
    function wrap(angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    return {
        G: G, cart: cart, pole: pole, track: track, forceLimit: forceLimit,
        half: l, inertia: inertia, hingeInertia: J,
        accelerations: accelerations, derivative: derivative, step: step, linearized: linearized,
        energy: energy, forceFor: forceFor, hangingPeriod: hangingPeriod, poleCenter: poleCenter,
        massCenter: massCenter, wrap: wrap
    };
})();
