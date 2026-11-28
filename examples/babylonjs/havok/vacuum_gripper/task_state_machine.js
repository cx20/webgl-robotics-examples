class VacuumGripperTask {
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

    update(dt, context) {
        if (!this.active || this.paused && !this.stepRequested) {
            return;
        }
        this.elapsed += dt;
        this.stateElapsed += dt;
        const ready = context.positionError < 0.16 && context.orientationError < 12;
        switch (this.state) {
        case 'HOME':
            if (ready && this.stateElapsed > 1.5) {
                this.transition('CONTACT');
            }
            break;
        case 'CONTACT':
            if (context.sealEligible && ready && this.stateElapsed > 1) {
                this.transition('VACUUM_ON');
            } else if (this.stateElapsed > 6) {
                this.fail('No usable vacuum seal');
            }
            break;
        case 'VACUUM_ON':
            if (context.attached && this.stateElapsed > 1.25) {
                this.transition('LIFT');
            } else if (this.stateElapsed > 4) {
                this.fail('Insufficient suction force');
            }
            break;
        case 'LIFT':
            if (!context.attached && this.stateElapsed > 0.5) {
                this.fail(this.failureMode === 'leaky' ? 'Vacuum leak released the payload' : 'Payload dropped during lift');
            } else if (context.objectAbovePick && ready && this.stateElapsed > 2) {
                this.transition('TRANSFER');
            } else if (this.stateElapsed > 10) {
                this.fail('Lift timeout');
            }
            break;
        case 'TRANSFER':
            if (!context.attached && this.stateElapsed > 0.5) {
                this.fail(this.failureMode === 'leaky' ? 'Vacuum leak released the payload' : 'Payload dropped during transfer');
            } else if (ready && this.stateElapsed > 2.5) {
                this.transition('DESCEND');
            } else if (this.stateElapsed > 10) {
                this.fail('Transfer timeout');
            }
            break;
        case 'DESCEND':
            if (!context.attached && this.stateElapsed > 0.5) {
                this.fail('Payload dropped during placement');
            } else if (ready && this.stateElapsed > 2) {
                this.transition('VACUUM_OFF');
            } else if (this.stateElapsed > 10) {
                this.fail('Place descent timeout');
            }
            break;
        case 'VACUUM_OFF':
            if (context.objectAtPlace && !context.attached && this.stateElapsed > 1.5) {
                this.transition('RETREAT');
            } else if (this.stateElapsed > 8) {
                this.fail('Release or placement failed');
            }
            break;
        case 'RETREAT':
            if (context.objectAtPlace && ready && this.stateElapsed > 1.5) {
                this.transition('SUCCESS');
            } else if (this.stateElapsed > 8) {
                this.fail('Retreat timeout');
            }
            break;
        }
        if (this.stepRequested) {
            this.paused = true;
            this.stepRequested = false;
        }
    }
}
