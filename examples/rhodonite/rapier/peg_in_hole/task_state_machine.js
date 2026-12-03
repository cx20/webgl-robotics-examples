// Runs a program of the Peg-in-Hole sample: a list of steps that are done one
// after the other. The task moves nothing itself. It does not depend on
// Babylon.js or Havok.
//
// handlers.begin(step)           starts what a step asks for
// handlers.guard(step, seconds)  for a step that ends on a condition: null while it goes on,
//                                true when it has ended, or what has gone wrong
// handlers.late(step)            the same step has taken its longest: true or what has gone wrong
// handlers.finish(step)          a step has ended
// handlers.trouble(step)         '' or what has gone wrong, in every tick
// handlers.mark(step)            a mark in the program, at once
// handlers.ended(state)          the program has ended: 'DONE' or 'FAILED'
//
// A step whose op is in `guarded` ends on its condition, and its `seconds`
// are the longest that it may take. Any other step with `seconds` lasts that
// long, and a step without takes no time.
class InsertionTask {
    constructor(handlers, guarded) {
        this.handlers = handlers;
        this.guarded = guarded || [];
        this.state = 'IDLE';
        this.program = [];
        this.index = 0;
        this.stepSeconds = 0;
        this.seconds = 0;
        this.failure = '';
    }

    get busy() {
        return this.state === 'RUNNING';
    }

    get done() {
        return this.state === 'DONE' || this.state === 'FAILED';
    }

    // The step that is being done, or null.
    get step() {
        return this.busy ? this.program[this.index] : null;
    }

    // How far a step of a fixed length has got, from 0 to 1.
    get progress() {
        const step = this.step;
        return step && step.seconds && !this.isGuarded(step) ? Math.min(1, this.stepSeconds / step.seconds) : 1;
    }

    isGuarded(step) {
        return this.guarded.indexOf(step.op) >= 0;
    }

    run(program) {
        this.program = program;
        this.index = -1;
        this.seconds = 0;
        this.failure = '';
        this.state = 'RUNNING';
        this.next();
    }

    stop() {
        if (this.busy) {
            this.state = 'IDLE';
        }
    }

    fail(reason) {
        this.failure = reason;
        this.state = 'FAILED';
        this.handlers.ended(this.state);
    }

    // Starts the next step that takes time; steps that take none are done
    // on the way.
    next() {
        while (this.busy) {
            this.index++;
            this.stepSeconds = 0;
            if (this.index >= this.program.length) {
                this.state = 'DONE';
                this.handlers.ended(this.state);
                return;
            }
            const step = this.program[this.index];
            if (step.op === 'mark') {
                this.handlers.mark(step);
                continue;
            }
            this.handlers.begin(step);
            if (step.seconds) {
                return;
            }
        }
    }

    update(dt) {
        if (!this.busy) {
            return;
        }
        this.stepSeconds += dt;
        this.seconds += dt;
        const step = this.program[this.index];
        const trouble = this.handlers.trouble(step);
        if (trouble) {
            this.fail(trouble);
            return;
        }
        let ended = false;
        if (this.isGuarded(step)) {
            let result = this.handlers.guard(step, this.stepSeconds);
            if (result === null && this.stepSeconds >= step.seconds - 1e-9) {
                result = this.handlers.late(step);
            }
            if (typeof result === 'string') {
                this.fail(result);
                return;
            }
            ended = result === true;
        } else {
            ended = this.stepSeconds >= step.seconds - 1e-9;
        }
        if (ended) {
            this.handlers.finish(step);
            this.next();
        }
    }
}
