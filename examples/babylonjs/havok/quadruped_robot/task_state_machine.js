class QuadrupedTask {
    constructor(handlers) {
        this.handlers = handlers;
        this.state = 'STAND';
        this.active = true;
        this.paused = false;
        this.elapsed = 0;
        this.stateElapsed = 0;
        this.successes = 0;
        this.failures = 0;
        this.scenario = 'normal';
        this.stepRequested = false;
    }

    reset(scenario) {
        this.state = 'STAND';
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
        if (!this.active || this.paused && !this.stepRequested) {
            return;
        }
        this.elapsed += dt;
        this.stateElapsed += dt;
        if (!context.finite) {
            this.fail('Non-finite physics state');
        }
        switch (this.state) {
        case 'STAND':
            if (context.contacts >= 4 && this.stateElapsed > 2.5) {
                this.transition('CRAWL');
            } else if (this.stateElapsed > 8) {
                this.fail(this.scenario === 'low-torque'
                    ? 'Joint torque was insufficient to stand'
                    : 'Stable four-foot stance was not reached');
            }
            break;
        case 'CRAWL':
            if (this.stateElapsed > 12 && context.forwardDistance > 0.03 &&
                context.contacts >= 2) {
                this.transition('TROT');
            } else if (this.stateElapsed > 20) {
                this.fail(this.scenario === 'low-friction'
                    ? 'Feet slipped during crawl'
                    : 'Crawl did not make forward progress');
            }
            break;
        case 'TROT':
            if (this.stateElapsed > 8 && context.forwardDistance > 0.06) {
                this.transition('STOP');
            } else if (this.stateElapsed > 16) {
                this.fail('Trot did not make forward progress');
            }
            break;
        case 'STOP':
            if (context.bodySpeed < 0.10 && context.contacts >= 3 && this.stateElapsed > 2) {
                this.transition('SUCCESS');
            } else if (this.stateElapsed > 8) {
                this.fail('Quadruped did not settle after walking');
            }
            break;
        }
        if (this.stepRequested) {
            this.paused = true;
            this.stepRequested = false;
        }
    }
}
