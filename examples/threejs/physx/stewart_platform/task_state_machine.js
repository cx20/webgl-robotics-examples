// Runs a program of the Stewart platform: a list of steps that are done one
// after the other. The task moves nothing itself: the handlers start what a
// step asks for, and update() is given what is sensed. It does not depend on
// Babylon.js or Havok.
//
// Steps:
//   { op: 'move', pose, seconds, label }
//       handlers.move(step) starts the move and returns '' or the reason why
//       it is not possible. The step ends when the plate has arrived.
//   { op: 'pattern', name, seconds, label }
//       handlers.pattern(step) starts a motion that is given by its time.
//   { op: 'ball', drop: [x, z] or null, label }
//       handlers.ball(step): a ball is put on the plate, or taken away.
//   { op: 'balance', target: 'center' or 'circle', seconds, label }
//       handlers.balance(step): the plate leads the ball. To the centre: the
//       step lasts at least `seconds` and ends when the ball rests there. On
//       the circle: it lasts `seconds`.
//   { op: 'push', impulse: [x, z], label }
//       handlers.push(step): the ball gets a push from outside.
//   { op: 'load', mass, label }     handlers.load(step)
//   { op: 'wait', seconds, label }
//   { op: 'mark', name, data }      handlers.mark(name, data) at once
//
// context: { ready (the motion has ended and the plate rests on its target),
// off (the plate is far from its command), ballLost (the ball is no longer on
// the plate), ballAtRest (the ball lies still at its target) }
class StewartTask {
    constructor(handlers) {
        this.handlers = handlers;
        this.state = 'IDLE';
        this.program = [];
        this.index = 0;
        this.stepSeconds = 0;
        this.seconds = 0;
        this.offSeconds = 0;
        this.failure = '';
    }

    get busy() {
        return this.state === 'RUNNING';
    }

    // The step that is being done, or null.
    get step() {
        return this.busy ? this.program[this.index] : null;
    }

    run(program) {
        this.program = program;
        this.index = -1;
        this.seconds = 0;
        this.offSeconds = 0;
        this.failure = '';
        this.state = 'RUNNING';
        this.next();
    }

    // Ends the program where it is.
    stop() {
        if (this.busy) {
            this.state = 'IDLE';
        }
    }

    fail(reason) {
        this.failure = reason;
        this.state = 'FAILED';
        this.handlers.failed(reason);
    }

    // Starts the next step. Marks take no time, so several may follow.
    next() {
        while (this.busy) {
            this.index++;
            this.stepSeconds = 0;
            if (this.index >= this.program.length) {
                this.state = 'DONE';
                return;
            }
            const step = this.program[this.index];
            if (step.op === 'mark') {
                this.handlers.mark(step.name, step.data);
                continue;
            }
            if (step.op === 'move') {
                const reason = this.handlers.move(step);
                if (reason) {
                    this.fail(reason);
                }
            } else if (step.op !== 'wait') {
                this.handlers[step.op](step);
            }
            return;
        }
    }

    update(dt, context) {
        if (!this.busy) {
            return;
        }
        this.stepSeconds += dt;
        this.seconds += dt;
        this.offSeconds = context.off ? this.offSeconds + dt : 0;
        const step = this.program[this.index];
        if (this.offSeconds > StewartTask.OFF_SECONDS) {
            this.fail('The plate does not follow its command');
        } else if (context.ballLost) {
            this.fail('The ball left the plate');
        } else if (step.op === 'move' || step.op === 'pattern') {
            if (this.stepSeconds >= step.seconds && context.ready) {
                this.next();
            } else if (this.stepSeconds > step.seconds + StewartTask.SETTLE_TIMEOUT) {
                this.fail('The plate did not come to rest');
            }
        } else if (step.op === 'balance' && step.target === 'center') {
            if (this.stepSeconds >= step.seconds && context.ballAtRest) {
                this.next();
            } else if (this.stepSeconds > step.seconds + StewartTask.BALL_TIMEOUT) {
                this.fail('The ball did not come to rest in the middle');
            }
        } else if (step.op === 'balance' || step.op === 'wait') {
            if (this.stepSeconds >= step.seconds) {
                this.next();
            }
        } else {
            this.next();
        }
    }
}

// The plate may be far from its command for this long (s) before the program
// fails.
StewartTask.OFF_SECONDS = 0.3;
// Time (s) that the plate has to come to rest after a motion, and that the
// ball has to come to rest in the middle.
StewartTask.SETTLE_TIMEOUT = 4;
StewartTask.BALL_TIMEOUT = 8;
