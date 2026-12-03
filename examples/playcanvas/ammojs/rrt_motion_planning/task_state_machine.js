// The run of the RRT Motion Planning sample as a state machine, without
// Babylon.js or Havok:
//
//   HOME -> PLAN -> SHORTEN -> MOVE -> DONE, or FAILED with a reason.
//
// The task plans nothing and moves nothing itself. handlers.enter(state) is
// told of every new state, and update() is given what has happened:
// context: { atRest, planner ('RUNNING', 'FOUND' or 'FAILED'), plannerFailure,
// shortened, arrived, touched (what the arm touched: 'the wall', 'itself', or ''),
// offPath }
class PlanningTask {
    constructor(handlers) {
        this.handlers = handlers;
        this.state = 'IDLE';
        this.seconds = 0;
        this.stateSeconds = 0;
        this.failure = '';
        // Without the planner the arm goes straight to the goal.
        this.straight = false;
    }

    get busy() {
        return this.state !== 'IDLE' && !this.done;
    }

    get done() {
        return this.state === 'DONE' || this.state === 'FAILED';
    }

    start(straight) {
        this.straight = Boolean(straight);
        this.seconds = 0;
        this.failure = '';
        this.transition('HOME');
    }

    transition(next) {
        this.state = next;
        this.stateSeconds = 0;
        this.handlers.enter(next);
    }

    fail(reason) {
        this.failure = reason;
        this.transition('FAILED');
    }

    update(dt, context) {
        if (!this.busy) {
            return;
        }
        this.seconds += dt;
        this.stateSeconds += dt;
        if (context.touched) {
            this.fail('The arm touched ' + context.touched);
            return;
        }
        switch (this.state) {
        case 'HOME':
            if (this.stateSeconds > PlanningTask.HOME_SECONDS && context.atRest) {
                this.transition(this.straight ? 'MOVE' : 'PLAN');
            }
            break;
        case 'PLAN':
            if (context.planner === 'FOUND') {
                this.transition('SHORTEN');
            } else if (context.planner === 'FAILED') {
                this.fail(context.plannerFailure);
            }
            break;
        case 'SHORTEN':
            if (context.shortened) {
                this.transition('MOVE');
            }
            break;
        case 'MOVE':
            if (context.offPath) {
                this.fail('The arm left its path');
            } else if (context.arrived) {
                this.transition('DONE');
            } else if (this.stateSeconds > PlanningTask.MOVE_TIMEOUT) {
                this.fail('The arm did not arrive');
            }
            break;
        }
    }
}

// Time (s) that the arm rests before it plans, and that a move may take.
PlanningTask.HOME_SECONDS = 0.5;
PlanningTask.MOVE_TIMEOUT = 60;
