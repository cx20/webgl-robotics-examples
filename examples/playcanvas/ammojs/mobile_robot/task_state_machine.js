export class MobileTask {
    constructor(handlers) {
        this.handlers = handlers;
        this.state = 'HOME';
        this.active = true;
        this.paused = false;
        this.elapsed = 0;
        this.stateElapsed = 0;
        this.successes = 0;
        this.failures = 0;
        this.scenario = 'normal';
        this.lastFailure = '';
        this.stepRequested = false;
    }

    reset(scenario) {
        this.state = 'HOME';
        this.active = true;
        this.paused = false;
        this.elapsed = 0;
        this.stateElapsed = 0;
        this.lastFailure = '';
        this.scenario = scenario || this.scenario || 'normal';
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
        if (!this.active || (this.paused && !this.stepRequested)) {
            return;
        }
        this.elapsed += dt;
        this.stateElapsed += dt;
        switch (this.state) {
        case 'HOME':
            if (this.stateElapsed > 1.5 && context.speed < 0.10) {
                this.transition('DRIVE');
            }
            break;
        case 'DRIVE':
            if (context.obstacleStopped || context.allGoalsReached) {
                this.transition('STOP');
            } else if (this.stateElapsed > 45) {
                this.fail('Navigation timeout');
            }
            break;
        case 'STOP':
            if (context.speed < 0.06 && this.stateElapsed > 1.5) {
                if (context.missedGoal) {
                    this.fail(context.missedGoal);
                } else {
                    this.transition('SUCCESS');
                }
            } else if (this.stateElapsed > 8) {
                this.fail('Safe stop timeout');
            }
            break;
        }
        if (this.stepRequested) {
            this.paused = true;
            this.stepRequested = false;
        }
    }
}
