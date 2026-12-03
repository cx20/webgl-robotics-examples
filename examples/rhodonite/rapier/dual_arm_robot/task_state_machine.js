// Runs a program of the two arms: a list of steps that are done one after the
// other. The task moves nothing itself and senses nothing itself. It does not
// depend on Babylon.js or Havok.
//
// handlers.begin(step)        starts what a step asks for, and returns '' or
//                             the reason why it cannot be done
// handlers.finished(step)     whether what was started has been reached, as
//                             far as the sensors tell
// handlers.trouble(step)      '' or what has gone wrong, in every tick
// handlers.mark(step)         a mark in the program, at once
// handlers.ended(state)       the program has ended: 'DONE' or 'FAILED'
//
// A step { op: 'wait', seconds } only takes its time, and a step
// { op: 'expect' } is a check: begin() says whether it holds.
class DualArmTask {
    constructor(handlers) {
        this.handlers = handlers;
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

    // Starts the next step. Marks and checks take no time, so several may
    // follow one another.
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
            if (step.op === 'wait') {
                return;
            }
            const reason = this.handlers.begin(step);
            if (reason) {
                this.fail(reason);
                return;
            }
            if (step.op !== 'expect') {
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
        } else if (step.op === 'wait') {
            if (this.stepSeconds >= step.seconds) {
                this.next();
            }
        } else if (this.handlers.finished(step)) {
            this.next();
        } else if (this.stepSeconds > (step.timeout || DualArmTask.TIMEOUT)) {
            this.fail('This step did not come to its end: ' + step.label);
        }
    }
}

// Time (s) that a step may take.
DualArmTask.TIMEOUT = 15;
