class DeltaTask {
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
        this.stepRequested = false;
    }

    reset() {
        this.state = 'HOME';
        this.active = true;
        this.paused = false;
        this.elapsed = 0;
        this.stateElapsed = 0;
        this.lastFailure = '';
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
        const settled = context.positionError < 0.10 && context.orientationError < 12;
        if (!context.reachable && this.stateElapsed > 0.1) {
            this.fail('Target is outside the reachable workspace');
        }
        switch (this.state) {
        case 'HOME':
            if (settled && this.stateElapsed > 2) {
                this.transition('CIRCLE');
            }
            break;
        case 'CIRCLE':
            if (this.stateElapsed > 8 && settled) {
                this.transition('POLYGON');
            } else if (this.stateElapsed > 16) {
                this.fail('Circle tracking timeout');
            }
            break;
        case 'POLYGON':
            if (this.stateElapsed > 8 && settled) {
                this.transition('Z_SWEEP');
            } else if (this.stateElapsed > 16) {
                this.fail('Polygon tracking timeout');
            }
            break;
        case 'Z_SWEEP':
            if (this.stateElapsed > 7 && settled) {
                this.transition('PAYLOAD');
            } else if (this.stateElapsed > 14) {
                this.fail('Vertical sweep timeout');
            }
            break;
        case 'PAYLOAD':
            if (this.stateElapsed > 7 && settled) {
                this.transition('SUCCESS');
            } else if (this.stateElapsed > 14) {
                this.fail('Payload tracking timeout');
            }
            break;
        }
        if (this.stepRequested) {
            this.paused = true;
            this.stepRequested = false;
        }
    }
}
