class PickAndPlaceTask {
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
        this.retries = 0;
        this.failureMode = 'normal';
        this.stepRequested = false;
    }

    reset(failureMode) {
        this.state = 'HOME';
        this.active = true;
        this.paused = false;
        this.elapsed = 0;
        this.stateElapsed = 0;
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
        const grasped = context.graspState === 'GRASPED';
        const contacts = context.leftContact && context.rightContact;
        const released = !context.leftContact && !context.rightContact;
        switch (this.state) {
        case 'HOME':
            if (ready && this.stateElapsed > 1.5) {
                this.transition('CLOSE_GRIPPER');
            }
            break;
        case 'APPROACH_PICK':
            if (ready && this.stateElapsed > 1.5) {
                this.transition('OPEN_GRIPPER');
            }
            break;
        case 'OPEN_GRIPPER':
            if (context.opening > 0.46 && this.stateElapsed > 1) {
                this.transition('DESCEND');
            }
            break;
        case 'DESCEND':
            if (ready && this.stateElapsed > 2) {
                this.transition('CLOSE_GRIPPER');
            } else if (this.stateElapsed > 8) {
                this.fail('Pick approach timeout');
            }
            break;
        case 'CLOSE_GRIPPER':
            if (grasped && contacts && this.stateElapsed > 1.5) {
                this.transition('LIFT');
            } else if (this.stateElapsed > 5) {
                this.fail('Object was not grasped');
            }
            break;
        case 'LIFT':
            if (!grasped && !contacts && this.stateElapsed > 0.5) {
                this.fail(this.failureMode === 'low-force' ? 'Grip force was too low' : 'Object slipped during lift');
            } else if (context.objectAbovePick && ready && this.stateElapsed > 2.0) {
                this.transition('TRANSFER');
            } else if (this.stateElapsed > 10) {
                this.fail('Lift timeout');
            }
            break;
        case 'TRANSFER':
            if (!grasped && !contacts && this.stateElapsed > 0.5) {
                this.fail('Object dropped during transfer');
            } else if (ready && this.stateElapsed > 2.5) {
                this.transition('APPROACH_PLACE');
            } else if (this.stateElapsed > 10) {
                this.fail('Transfer timeout');
            }
            break;
        case 'APPROACH_PLACE':
            if (ready && this.stateElapsed > 1.5) {
                this.transition('DESCEND_AND_PLACE');
            } else if (this.stateElapsed > 10) {
                this.fail('Place approach timeout');
            }
            break;
        case 'DESCEND_AND_PLACE':
            if (ready && this.stateElapsed > 2) {
                this.transition('RELEASE');
            } else if (this.stateElapsed > 10) {
                this.fail('Place descent timeout');
            }
            break;
        case 'RELEASE':
            if (context.objectAtPlace && released && context.opening > 0.42 &&
                this.stateElapsed > 2) {
                this.transition('RETREAT');
            } else if (this.stateElapsed > 8) {
                this.fail('Release or placement failed');
            }
            break;
        case 'RETREAT':
            if (context.objectAtPlace && released && ready && this.stateElapsed > 1.5) {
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
