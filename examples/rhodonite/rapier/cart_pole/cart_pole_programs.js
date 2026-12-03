// The stages of the Cart Pole sample as lists of steps, without Babylon.js
// or Havok.
//
// A step is one of:
//   { op: 'mode', mode, label }          the controller: 'off', 'balance' or
//                                        'swing' (see CartPoleController)
//   { op: 'wanted', x, label }           where the cart should be (m)
//   { op: 'delay', seconds, label }      how late the controller sees the state
//   { op: 'push', impulse, label }       a short push across the top of the
//                                        pole (N s, + toward +X)
//   { op: 'wait', seconds, fall, label } time passes; with `fall` the pole may
//                                        fall in it
//   { op: 'check', fallen, caught, label }  the pole has fallen, or has been
//                                        caught at the top, or the program fails
//   { op: 'mark', name }                 what is measured is kept under a name
//
// Each stage starts with the pole at `start` (degrees from straight up) and
// the cart at rest in the middle of the track.
const CartPolePrograms = (function () {
    const free = {
        start: 165,
        program: [
            { op: 'mode', mode: 'off', label: 'Motor off' },
            { op: 'mark', name: 'start' },
            { op: 'wait', seconds: 6, label: 'The pole swings; the cart is free' },
            { op: 'mark', name: 'end' }
        ]
    };

    const balance = {
        start: 5,
        program: [
            { op: 'mode', mode: 'balance', label: 'LQR on' },
            { op: 'mark', name: 'start' },
            { op: 'wait', seconds: 5, label: 'The LQR brings the pole up from 5 degrees' },
            { op: 'mark', name: 'end' }
        ]
    };

    // Pushes across the top of the pole, bigger and bigger. The last one is
    // more than the motor can make up for.
    const pushes = [0.05, -0.10, 0.14];
    const tooBig = -0.3;
    const push = {
        start: 0,
        program: [
            { op: 'mode', mode: 'balance', label: 'LQR on' },
            { op: 'wait', seconds: 1, label: 'Balancing' },
            { op: 'push', impulse: pushes[0], label: 'A push of 0.05 N s' },
            { op: 'wait', seconds: 3, label: 'The cart runs under the pole' },
            { op: 'mark', name: 'push-1' },
            { op: 'push', impulse: pushes[1], label: 'A push of 0.10 N s the other way' },
            { op: 'wait', seconds: 3.5, label: 'The cart runs under the pole' },
            { op: 'mark', name: 'push-2' },
            { op: 'push', impulse: pushes[2], label: 'A push of 0.14 N s' },
            { op: 'wait', seconds: 4, label: 'The motor is at its limit for a moment' },
            { op: 'mark', name: 'push-3' },
            { op: 'push', impulse: tooBig, label: 'A push of 0.3 N s: too big' },
            { op: 'wait', seconds: 3, fall: true, label: 'The pole falls; the cart brakes' },
            { op: 'check', fallen: true, label: 'The pole has fallen' },
            { op: 'mark', name: 'end' }
        ]
    };

    // A move along the track with the pole up. To go right, the cart first
    // has to go a little left, so that the pole leans right.
    const move = {
        start: 0,
        program: [
            { op: 'mode', mode: 'balance', label: 'LQR on' },
            { op: 'wait', seconds: 1, label: 'Balancing' },
            { op: 'mark', name: 'before' },
            { op: 'wanted', x: 0.6, label: 'Go to +0.6 m' },
            { op: 'wait', seconds: 4.5, label: 'First left, then right' },
            { op: 'mark', name: 'right' },
            { op: 'wanted', x: -0.6, label: 'Go to -0.6 m' },
            { op: 'wait', seconds: 5, label: 'First right, then left' },
            { op: 'mark', name: 'left' },
            { op: 'wanted', x: 0, label: 'Back to the middle' },
            { op: 'wait', seconds: 4.5, label: 'Back to the middle' },
            { op: 'mark', name: 'end' }
        ]
    };

    const swing = {
        start: 180,
        program: [
            { op: 'mode', mode: 'swing', label: 'Swing up' },
            { op: 'wait', seconds: 8, label: 'The cart pumps energy into the pole' },
            { op: 'check', caught: true, label: 'The LQR has caught the pole' },
            { op: 'wait', seconds: 3, label: 'Balancing at the top' },
            { op: 'mark', name: 'end' }
        ]
    };

    // The controller sees the state later and later, and the same small push
    // each time. The loop of the LQR stands no more than about 60 ms, in
// theory.
    const delays = [0.02, 0.04, 0.05];
    const tooLate = 0.08;
    const nudge = 0.05;
    const delay = {
        start: 0,
        program: [
            { op: 'mode', mode: 'balance', label: 'LQR on' },
            { op: 'wait', seconds: 1, label: 'Balancing' },
            { op: 'delay', seconds: delays[0], label: 'Delay 20 ms' },
            { op: 'push', impulse: nudge, label: 'Delay 20 ms, a push of 0.05 N s' },
            { op: 'wait', seconds: 3, label: 'Delay 20 ms' },
            { op: 'mark', name: 'delay-20' },
            { op: 'delay', seconds: delays[1], label: 'Delay 40 ms' },
            { op: 'push', impulse: nudge, label: 'Delay 40 ms, a push of 0.05 N s' },
            { op: 'wait', seconds: 3, label: 'Delay 40 ms: it rings longer' },
            { op: 'mark', name: 'delay-40' },
            { op: 'delay', seconds: delays[2], label: 'Delay 50 ms' },
            { op: 'push', impulse: nudge, label: 'Delay 50 ms, a push of 0.05 N s' },
            { op: 'wait', seconds: 4, label: 'Delay 50 ms: it hardly dies away' },
            { op: 'mark', name: 'delay-50' },
            { op: 'delay', seconds: tooLate, label: 'Delay 80 ms' },
            { op: 'push', impulse: nudge, label: 'Delay 80 ms, a push of 0.05 N s' },
            { op: 'wait', seconds: 5, fall: true, label: 'Delay 80 ms: the swings grow' },
            { op: 'check', fallen: true, label: 'The pole has fallen' },
            { op: 'mark', name: 'end' }
        ]
    };

    // Where the cart is wanted in a program, as a function of the time from
    // its start: from its 'wanted' steps.
    function schedule(program) {
        const changes = [];
        let t = 0;
        for (const step of program) {
            if (step.op === 'wanted') {
                changes.push([t, step.x]);
            }
            t += step.seconds || 0;
        }
        return function (time) {
            let x = 0;
            for (const change of changes) {
                if (time >= change[0] - 1e-9) {
                    x = change[1];
                }
            }
            return x;
        };
    }

    return {
        free: free, balance: balance, push: push, move: move, swing: swing, delay: delay,
        pushes: pushes, tooBig: tooBig, delays: delays, tooLate: tooLate, nudge: nudge, schedule: schedule
    };
})();
