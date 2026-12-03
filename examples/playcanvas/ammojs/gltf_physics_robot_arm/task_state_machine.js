// Runs a program of the glTF Physics Robot Arm sample: a list of steps that
// are done one after the other. The task moves nothing itself. It does not
// depend on Babylon.js or Havok.
//
// handlers.begin(step)     starts what a step asks for
// handlers.finish(step)    a step that took time has ended
// handlers.trouble(step)   '' or what has gone wrong, in every tick
// handlers.mark(step)      a mark in the program, at once
// handlers.ended(state)    the program has ended: 'DONE' or 'FAILED'
//
// A step with `seconds` lasts that long; a step without takes no time.
class ArmTask {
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

    // How far the step has got, from 0 to 1.
    get progress() {
        const step = this.step;
        return step && step.seconds ? Math.min(1, this.stepSeconds / step.seconds) : 1;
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
            if (!this.busy) {
                return;
            }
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
        } else if (this.stepSeconds >= step.seconds - 1e-9) {
            this.handlers.finish(step);
            this.next();
        }
    }
}
