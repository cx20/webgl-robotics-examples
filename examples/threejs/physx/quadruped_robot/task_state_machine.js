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
        this.lastFailure = '';
        this.scenario = 'normal';
        this.stepRequested = false;
        this.entryDistance = 0;
        this.entryCommanded = 0;
        this.entrySlip = 0;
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
        this.entryDistance = 0;
        this.entryCommanded = 0;
        this.entrySlip = 0;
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

    transition(next, context) {
        this.state = next;
        this.stateElapsed = 0;
        if (context) {
            this.entryDistance = context.forwardDistance;
            this.entryCommanded = context.commandedDistance;
            this.entrySlip = context.slipDistance;
        }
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

    // A walking phase passes when the body covered most of the distance the
    // gait generator commanded. Otherwise the measured foot slip decides
    // whether the cause is reported as slipping or as missing progress.
    finishWalk(name, next, context) {
        const commanded = context.commandedDistance - this.entryCommanded;
        const travelled = context.forwardDistance - this.entryDistance;
        const slipped = context.slipDistance - this.entrySlip;
        if (commanded > 0.05 && travelled >= 0.7 * commanded) {
            this.transition(next, context);
        } else if (slipped > 0.3 * commanded) {
            this.fail('Feet slipped during ' + name.toLowerCase());
        } else {
            this.fail(name + ' did not make forward progress');
        }
    }

    update(dt, context) {
        if (!this.active || this.paused && !this.stepRequested) {
            return;
        }
        this.elapsed += dt;
        this.stateElapsed += dt;
        if (!context.finite) {
            this.fail('Non-finite physics state');
        } else if (context.tipped) {
            this.fail('Body tipped over');
        }
        switch (this.state) {
        case 'STAND':
            if (context.collapsed) {
                this.fail('Joint torque was insufficient to stand');
            } else if (context.contacts >= 4 && context.standing && this.stateElapsed > 2) {
                this.transition('CRAWL', context);
            } else if (this.stateElapsed > 8) {
                this.fail('Stable four-foot stance was not reached');
            }
            break;
        case 'CRAWL':
            if (context.collapsed) {
                this.fail('Body collapsed during crawl');
            } else if (this.stateElapsed > 12) {
                this.finishWalk('Crawl', 'TROT', context);
            }
            break;
        case 'TROT':
            if (context.collapsed) {
                this.fail('Body collapsed during trot');
            } else if (this.stateElapsed > 12) {
                this.finishWalk('Trot', 'STOP', context);
            }
            break;
        case 'STOP':
            if (context.gaitSettled && context.standing && context.contacts >= 4 &&
                this.stateElapsed > 1) {
                this.transition('SUCCESS', context);
            } else if (this.stateElapsed > 10) {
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
