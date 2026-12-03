// The lap of the LiDAR Sensor sample as a state machine, without Babylon.js
// or Havok: HOME -> DRIVE -> STOP -> SUCCESS, or FAIL with a reason.
class LidarTask {
    constructor(handlers) {
        this.handlers = handlers;
        this.successes = 0;
        this.failures = 0;
        this.reset();
    }

    reset() {
        this.state = 'HOME';
        this.active = true;
        this.elapsed = 0;
        this.stateElapsed = 0;
        this.blockedSeconds = 0;
        this.lastFailure = '';
        this.handlers.enter(this.state);
    }

    get done() {
        return this.state === 'SUCCESS' || this.state === 'FAIL';
    }

    transition(next) {
        this.state = next;
        this.stateElapsed = 0;
        if (next === 'SUCCESS') {
            this.successes++;
            this.active = false;
        } else if (next === 'FAIL') {
            this.failures++;
            this.active = false;
        }
        this.handlers.enter(this.state);
    }

    fail(reason) {
        this.lastFailure = reason;
        this.transition('FAIL');
    }

    // context: speed (m/s), goalsReached, collision (the name of what the
    // bumper touched, or ''), blocked (no open direction).
    update(dt, context) {
        if (!this.active) {
            return;
        }
        this.elapsed += dt;
        this.stateElapsed += dt;
        switch (this.state) {
        case 'HOME':
            if (this.stateElapsed > 1.0 && context.speed < 0.10) {
                this.transition('DRIVE');
            }
            break;
        case 'DRIVE':
            this.blockedSeconds = context.blocked ? this.blockedSeconds + dt : 0;
            if (context.collision) {
                this.fail('Collision with the ' + context.collision);
            } else if (context.goalsReached) {
                this.transition('STOP');
            } else if (this.blockedSeconds > 8) {
                this.fail('No open direction');
            } else if (this.stateElapsed > 150) {
                this.fail('Navigation timeout');
            }
            break;
        case 'STOP':
            if (context.speed < 0.06 && this.stateElapsed > 1.0) {
                this.transition('SUCCESS');
            } else if (this.stateElapsed > 8) {
                this.fail('Stop timeout');
            }
            break;
        }
    }
}
