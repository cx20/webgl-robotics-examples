class DeltaTask {
    constructor(handlers) {
        this.handlers = handlers;
        this.state = 'HOME';
        this.active = true;
        this.paused = false;
        this.elapsed = 0;
        this.stateElapsed = 0;
        this.lostElapsed = 0;
        this.cycles = 0;
        this.successes = 0;
        this.failures = 0;
        this.lastFailure = '';
        this.stepRequested = false;
    }

    reset() {
        this.state = 'HOME';
        this.active = true;
        this.paused = false;
        this.elapsed = 0;
        this.stateElapsed = 0;
        this.lostElapsed = 0;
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
        this.lostElapsed = 0;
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

    // A stage is finished when its reference path has been traced completely
    // and the platform has settled on the end point.
    advance(name, next, context, settled) {
        if (context.trajectoryDone && settled) {
            this.transition(next);
        } else if (this.stateElapsed > DeltaTask.STAGE_TIMEOUT) {
            this.fail(name + ' timeout');
        }
    }

    update(dt, context) {
        if (!this.active || this.paused && !this.stepRequested) {
            return;
        }
        this.elapsed += dt;
        this.stateElapsed += dt;
        const settled = context.positionError < DeltaTask.SETTLED_ERROR &&
            context.orientationError < 3;
        this.lostElapsed = context.positionError > DeltaTask.TRACKING_LIMIT
            ? this.lostElapsed + dt : 0;
        if (!context.reachable && this.stateElapsed > 0.1) {
            this.fail('Target is outside the reachable workspace');
        } else if (this.lostElapsed > 1) {
            this.fail('Platform lost the commanded path');
        } else {
            switch (this.state) {
            case 'HOME':
                if (this.stateElapsed > 1) {
                    this.advance('Home', 'CIRCLE', context, settled);
                }
                break;
            case 'CIRCLE':
                this.advance('Circle tracking', 'POLYGON', context, settled);
                break;
            case 'POLYGON':
                this.advance('Polygon tracking', 'Z_SWEEP', context, settled);
                break;
            case 'Z_SWEEP':
                this.advance('Vertical sweep', 'PAYLOAD', context, settled);
                break;
            case 'PAYLOAD':
                this.advance('Payload tracking', 'SUCCESS', context, settled);
                break;
            }
        }
        if (this.stepRequested) {
            this.paused = true;
            this.stepRequested = false;
        }
    }
}

// Metres of platform error that still count as settled / as following the path.
DeltaTask.SETTLED_ERROR = 0.010;
DeltaTask.TRACKING_LIMIT = 0.050;
// Seconds; long enough for every stage at the slowest Auto Demo speed.
DeltaTask.STAGE_TIMEOUT = 30;
