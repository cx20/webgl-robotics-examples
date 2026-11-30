// One move of a disk by the robot, as a sequence of phases. The task does not
// move anything itself: `handlers.enter(phase)` starts the motion of a phase,
// and update() is given what the robot senses. It does not depend on
// Babylon.js or Havok.
//
// Phases of a move:
//   CLEAR     straight up first, if the tool is below the travel height
//   APPROACH  to above the source peg, with the gripper open for the disk
//   DESCEND   down around the disk
//   CLOSE     close the fingers on the disk
//   LIFT      straight up, off the peg
//   TRANSFER  to above the target peg
//   ALIGN     a small move that puts the disk, not the tool, over the peg
//   LOWER     down over the peg, to just above the stack
//   PLACE     slowly onto the stack
//   RELEASE   open the fingers and wait for the disk to rest
//   RETREAT   straight up
// A finished move ends in DONE, a failed one in FAILED. IDLE is before the
// first move.
//
// context: { ready (the motion of the phase has ended and the tool rests on
// its target), leftContact, rightContact (a finger touches the disk),
// gripError (m, distance of the disk from where the gripper holds it), slip
// (m, how far the disk has moved between the fingers since the lift began),
// settled (the disk rests on the target peg), trackingLost (the path of the
// tool left the workspace) }
export class HanoiTask {
    constructor(handlers) {
        this.handlers = handlers;
        this.phase = 'IDLE';
        this.phaseSeconds = 0;
        this.moveSeconds = 0;
        this.failure = '';
        this.largestSlip = 0;
    }

    get busy() {
        return !['IDLE', 'DONE', 'FAILED'].includes(this.phase);
    }

    // Starts a move. With `clearFirst` the tool rises before it travels.
    begin(clearFirst) {
        this.moveSeconds = 0;
        this.failure = '';
        this.largestSlip = 0;
        this.enter(clearFirst ? 'CLEAR' : 'APPROACH');
    }

    enter(phase) {
        this.phase = phase;
        this.phaseSeconds = 0;
        this.handlers.enter(phase);
    }

    fail(reason) {
        this.failure = reason;
        this.enter('FAILED');
    }

    // A motion phase ends when the tool has arrived, and fails when it
    // takes too long.
    arrive(next, context) {
        if (context.trackingLost) {
            this.fail('The path of the tool left the workspace');
        } else if (context.ready) {
            this.enter(next);
        } else if (this.phaseSeconds > HanoiTask.MOVE_TIMEOUT) {
            this.fail('The tool did not arrive: ' + this.phase.toLowerCase());
        }
    }

    // While the disk is carried it has to stay between the fingers.
    carry(next, context, where) {
        this.largestSlip = Math.max(this.largestSlip, context.slip);
        if (context.gripError > HanoiTask.GRIP_WINDOW ||
            !context.leftContact && !context.rightContact && this.phaseSeconds > 0.3) {
            this.fail('The disk slipped out of the gripper ' + where);
        } else {
            this.arrive(next, context);
        }
    }

    update(dt, context) {
        if (!this.busy) {
            return;
        }
        this.phaseSeconds += dt;
        this.moveSeconds += dt;
        switch (this.phase) {
        case 'CLEAR':
            this.arrive('APPROACH', context);
            break;
        case 'APPROACH':
            this.arrive('DESCEND', context);
            break;
        case 'DESCEND':
            this.arrive('CLOSE', context);
            break;
        case 'CLOSE':
            if (context.leftContact && context.rightContact && this.phaseSeconds > HanoiTask.CLOSE_SECONDS) {
                this.enter('LIFT');
            } else if (this.phaseSeconds > HanoiTask.GRIP_TIMEOUT) {
                this.fail('The fingers did not reach the disk');
            }
            break;
        case 'LIFT':
            this.carry('TRANSFER', context, 'during the lift');
            break;
        case 'TRANSFER':
            this.carry('ALIGN', context, 'during the transfer');
            break;
        case 'ALIGN':
            this.carry('LOWER', context, 'over the target peg');
            break;
        case 'LOWER':
            this.carry('PLACE', context, 'over the target peg');
            break;
        case 'PLACE':
            this.carry('RELEASE', context, 'over the target peg');
            break;
        case 'RELEASE':
            if (!context.leftContact && !context.rightContact && context.settled &&
                this.phaseSeconds > HanoiTask.RELEASE_SECONDS) {
                this.enter('RETREAT');
            } else if (this.phaseSeconds > HanoiTask.GRIP_TIMEOUT) {
                this.fail('The disk did not come to rest on the target peg');
            }
            break;
        case 'RETREAT':
            this.arrive('DONE', context);
            break;
        }
    }
}

// Shortest time (s) with both fingers on the disk before it is lifted, and
// with both fingers off it before the gripper leaves.
HanoiTask.CLOSE_SECONDS = 0.5;
HanoiTask.RELEASE_SECONDS = 0.4;
// Time (s) after which closing or releasing counts as failed.
HanoiTask.GRIP_TIMEOUT = 4;
// Time (s) a motion phase may take.
HanoiTask.MOVE_TIMEOUT = 10;
// A carried disk that is this far (m) from its place in the gripper is lost.
HanoiTask.GRIP_WINDOW = 0.24;
