export class PickAndPlaceTask {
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
        } else if (this.stateElapsed > PickAndPlaceTask.MOVE_TIMEOUT) {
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
            context.positionError < PickAndPlaceTask.READY_POSITION &&
            context.orientationError < PickAndPlaceTask.READY_ORIENTATION &&
            context.toolSpeed < PickAndPlaceTask.READY_SPEED;
        const grasped = context.graspState === 'GRASPED';
        const contacts = context.leftContact && context.rightContact;
        const released = !context.leftContact && !context.rightContact;
        const dropped = !grasped && !contacts && this.stateElapsed > 0.5;
        switch (this.state) {
        case 'HOME':
            if (this.stateElapsed > 1) {
                this.arrive('CLOSE_GRIPPER', 'Pick approach timeout', ready);
            }
            break;
        case 'CLOSE_GRIPPER':
            if (grasped && contacts && this.stateElapsed > 1) {
                this.transition('LIFT');
            } else if (this.stateElapsed > 5) {
                this.fail('Object was not grasped');
            }
            break;
        case 'LIFT':
            if (dropped) {
                this.fail(this.failureMode === 'low-force'
                    ? 'Grip force was too low' : 'Object slipped during lift');
            } else {
                this.arrive('TRANSFER', 'Lift timeout', ready && context.objectAbovePick);
            }
            break;
        case 'TRANSFER':
            if (dropped) {
                this.fail('Object dropped during transfer');
            } else {
                this.arrive('APPROACH_PLACE', 'Transfer timeout', ready);
            }
            break;
        case 'APPROACH_PLACE':
            if (dropped) {
                this.fail('Object dropped during place approach');
            } else {
                this.arrive('DESCEND_AND_PLACE', 'Place approach timeout', ready);
            }
            break;
        case 'DESCEND_AND_PLACE':
            this.arrive('RELEASE', 'Place descent timeout', ready);
            break;
        case 'RELEASE':
            if (context.objectAtPlace && released && context.opening > 0.42 &&
                this.stateElapsed > 0.5) {
                this.transition('RETREAT');
            } else if (this.stateElapsed > 8) {
                this.fail('Release or placement failed');
            }
            break;
        case 'RETREAT':
            this.arrive('SUCCESS', 'Retreat timeout',
                ready && context.objectAtPlace && released);
            break;
        }
        if (this.stepRequested) {
            this.paused = true;
            this.stepRequested = false;
        }
    }
}

// Tool error (m, deg) and speed (m/s) that count as having arrived.
PickAndPlaceTask.READY_POSITION = 0.015;
PickAndPlaceTask.READY_ORIENTATION = 2;
PickAndPlaceTask.READY_SPEED = 0.02;
// Seconds a motion state may take before it is reported as a failure.
PickAndPlaceTask.MOVE_TIMEOUT = 10;
