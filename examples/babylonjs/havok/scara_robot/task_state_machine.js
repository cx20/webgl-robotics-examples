// Runs a robot program: a list of steps that are done one after the other.
// The task moves nothing itself: the handlers start what a step asks for, and
// update() is given what the robot senses. It does not depend on Babylon.js
// or Havok.
//
// Steps:
//   { op: 'move', mode: 'PTP' | 'LIN', pose, form, carry, label }
//       handlers.move(step) starts the move and returns '' or the reason why
//       the move is not possible. The step ends when the tool has arrived.
//       With `carry` the part has to stay on the cup.
//   { op: 'vacuum', on: true | false, label }
//       handlers.vacuum(on). On: the step ends when the cup has sealed on a
//       part. Off: it ends when the part has come to rest.
//   { op: 'wait', seconds, label }
//   { op: 'mark', name, data }
//       handlers.mark(name, data) at once; for measurements.
//
// context: { ready (the move has ended and the tool rests on its target),
// holding (a part is on the cup), released (no part is on the cup, and the
// part that was is at rest) }
class ScaraTask {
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

    // Ends the program where it is. The robot keeps its last command.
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
            } else if (step.op === 'vacuum') {
                this.handlers.vacuum(step.on);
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
        const step = this.program[this.index];
        if (step.op === 'move') {
            if (step.carry && !context.holding) {
                this.fail('The part came off the cup');
            } else if (context.ready) {
                this.next();
            } else if (this.stepSeconds > ScaraTask.MOVE_TIMEOUT) {
                this.fail('The tool did not arrive');
            }
        } else if (step.op === 'vacuum' && step.on) {
            if (context.holding && this.stepSeconds >= ScaraTask.SEAL_SECONDS) {
                this.next();
            } else if (this.stepSeconds > ScaraTask.VACUUM_TIMEOUT) {
                this.fail('The cup did not seal on a part');
            }
        } else if (step.op === 'vacuum') {
            if (context.released && this.stepSeconds >= ScaraTask.RELEASE_SECONDS) {
                this.next();
            } else if (this.stepSeconds > ScaraTask.VACUUM_TIMEOUT) {
                this.fail('The part did not come to rest');
            }
        } else if (this.stepSeconds >= step.seconds) {
            this.next();
        }
    }
}

// Shortest time (s) with the vacuum on before the part is lifted, and with it
// off before the cup leaves.
ScaraTask.SEAL_SECONDS = 0.15;
ScaraTask.RELEASE_SECONDS = 0.15;
// Time (s) after which sealing or releasing counts as failed, and the time a
// move may take.
ScaraTask.VACUUM_TIMEOUT = 2;
ScaraTask.MOVE_TIMEOUT = 8;
