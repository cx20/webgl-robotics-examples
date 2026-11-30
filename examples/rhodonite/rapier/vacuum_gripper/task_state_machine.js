export class VacuumGripperTask {
    constructor(handlers) {
        this.handlers = handlers;
        this.state = 'HOME';
        this.active = true;
        this.paused = false;
        this.elapsed = 0;
        this.stateElapsed = 0;
        this.cycles = 0;
        this.successes = 0;
        this.failures = 0;
        this.lastFailure = '';
        this.failureMode = 'normal';
        this.stepRequested = false;
    }

    reset(failureMode) {
        this.state = 'HOME';
        this.active = true;
        this.paused = false;
        this.elapsed = 0;
        this.stateElapsed = 0;
        this.lastFailure = '';
        this.failureMode = failureMode || this.failureMode || 'normal';
        this.stepRequested = false;
        this.handlers.enter(this.state);
    }

    start() {
        this.active = true;
        this.paused = false;
    }

    pause() {
        this.paused = true;
    }

    step() {
        this.stepRequested = true;
        this.paused = false;
    }

    transition(next) {
        this.state = next;
        this.stateElapsed = 0;
        this.handlers.enter(this.state);
        if (next === 'SUCCESS') {
            this.successes++;
            this.cycles++;
            this.active = false;
        } else if (next === 'FAIL') {
            this.failures++;
            this.active = false;
        }
    }

    fail(reason) {
        this.lastFailure = reason;
        this.transition('FAIL');
    }

    // A motion state ends when its move has finished and the tool has settled
    // on the target pose.
    arrive(next, timeoutReason, ready) {
        if (ready) {
            this.transition(next);
        } else if (this.stateElapsed > VacuumGripperTask.MOVE_TIMEOUT) {
            this.fail(timeoutReason);
        }
    }

    update(dt, context) {
        if (!this.active || this.paused && !this.stepRequested) {
            return;
        }
        this.elapsed += dt;
        this.stateElapsed += dt;
        const ready = context.motionDone &&
            context.positionError < VacuumGripperTask.READY_POSITION &&
            context.orientationError < VacuumGripperTask.READY_ORIENTATION &&
            context.toolSpeed < VacuumGripperTask.READY_SPEED;
        const released = !context.attached && this.stateElapsed > 0.5;
        const leakReason = 'Vacuum leak released the payload';
        switch (this.state) {
        case 'HOME':
            if (this.stateElapsed > 1) {
                this.arrive('CONTACT', 'Pick approach timeout', ready);
            }
            break;
        case 'CONTACT':
            if (context.sealEligible && ready && this.stateElapsed > 0.5) {
                this.transition('VACUUM_ON');
            } else if (this.stateElapsed > 6) {
                this.fail('No usable vacuum seal');
            }
            break;
        case 'VACUUM_ON':
            if (context.attached && this.stateElapsed > 1) {
                this.transition('LIFT');
            } else if (this.stateElapsed > 4) {
                this.fail('Insufficient suction force');
            }
            break;
        case 'LIFT':
            if (released) {
                this.fail(this.failureMode === 'leaky' ? leakReason : 'Payload dropped during lift');
            } else {
                this.arrive('TRANSFER', 'Lift timeout', ready && context.objectAbovePick);
            }
            break;
        case 'TRANSFER':
            if (released) {
                this.fail(this.failureMode === 'leaky'
                    ? leakReason : 'Payload dropped during transfer');
            } else {
                this.arrive('DESCEND', 'Transfer timeout', ready);
            }
            break;
        case 'DESCEND':
            if (released) {
                this.fail('Payload dropped during placement');
            } else {
                this.arrive('VACUUM_OFF', 'Place descent timeout', ready);
            }
            break;
        case 'VACUUM_OFF':
            if (context.objectAtPlace && !context.attached && this.stateElapsed > 0.5) {
                this.transition('RETREAT');
            } else if (this.stateElapsed > 8) {
                this.fail('Release or placement failed');
            }
            break;
        case 'RETREAT':
            this.arrive('SUCCESS', 'Retreat timeout', ready && context.objectAtPlace);
            break;
        }
        if (this.stepRequested) {
            this.paused = true;
            this.stepRequested = false;
        }
    }
}

// Tool error (m, deg) and speed (m/s) that count as having arrived.
VacuumGripperTask.READY_POSITION = 0.015;
VacuumGripperTask.READY_ORIENTATION = 2;
VacuumGripperTask.READY_SPEED = 0.02;
// Seconds a motion state may take before it is reported as a failure.
VacuumGripperTask.MOVE_TIMEOUT = 10;
