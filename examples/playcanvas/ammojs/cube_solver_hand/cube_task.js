// One action of the hand, as a sequence of phases. The task does not move
// anything itself: `handlers.enter(phase)` starts the motion of a phase, and
// update() is given what the hand senses. It does not depend on Babylon.js or
// Havok.
//
// The hand has two actions. A turn turns the bottom layer of the cube, the
// one that sits in the cup of the palm:
//   REACH    all four fingers to the upper two layers, pads back
//   GRIP     the pads close on the upper two layers
//   TURN     the palm turns the bottom layer
//   ALIGN    wait until the layer is in line again; the mechanism locks
//   RELEASE  the pads go back
// A flip rolls the whole cube by quarter turns about the line between two
// opposite fingers, which brings another face to the bottom:
//   CLEAR    the other two fingers move away, these two to the middle of
//            their faces
//   PINCH    their pads close on the cube
//   LIFT     up, out of the cup
//   ROLL     the pads turn, and the cube with them
//   LOWER    down into the cup
//   LET_GO   the pads go back, and the cube rests in the cup
// A finished action ends in DONE, a failed one in FAILED. IDLE is before the
// first action.
//
// context: { fingersReady (every finger has ended its motion and is where it
// was sent), contacts (pads of this action that touch the cube), padsOpen
// (those pads are back), palmReady (the palm has ended its turn), layerError
// (deg, the bottom layer off its target), layerSpeed (deg/s, relative to the
// rest of the cube), rollReady (the pads have ended their turn),
// orientationError (deg, the cube off the attitude that the roll aims at),
// heldError (m, the cube off the middle between the two pads), seated (the
// cube rests in the cup) }
export class CubeTask {
    constructor(handlers, limits) {
        this.handlers = handlers;
        this.limits = Object.assign({
            // A layer is in line within this angle (deg) and speed (deg/s).
            layerError: 4, layerSpeed: 20,
            // A rolled cube has the right attitude within this angle (deg).
            orientationError: 6,
            // A pinched cube stays this close (m) to the middle of the pads.
            heldError: 0.02
        }, limits);
        this.phase = 'IDLE';
        this.phaseSeconds = 0;
        this.actionSeconds = 0;
        this.action = null;
        this.failure = '';
        this.largestSlip = 0;
        this.alignment = null;
    }

    get busy() {
        return !['IDLE', 'DONE', 'FAILED'].includes(this.phase);
    }

    // Starts an action: { type: 'turn', ... } or { type: 'flip', ... }.
    begin(action) {
        this.action = action;
        this.actionSeconds = 0;
        this.failure = '';
        this.largestSlip = 0;
        this.enter(action.type === 'turn' ? 'REACH' : 'CLEAR');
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

    // A phase that waits for the fingers ends when they have arrived, and
    // fails when they have not after `seconds`.
    arrive(context, next, seconds) {
        if (context.fingersReady && this.phaseSeconds > 0.05) {
            this.enter(next);
        } else if (this.phaseSeconds > seconds) {
            this.fail('The fingers did not reach their place');
        }
    }

    update(dt, context) {
        if (!this.busy) {
            return;
        }
        this.phaseSeconds += dt;
        this.actionSeconds += dt;
        const pads = this.action.type === 'turn' ? 4 : 2;
        switch (this.phase) {
        case 'REACH':
            this.arrive(context, 'GRIP', 3);
            break;
        case 'GRIP':
            if (context.contacts === pads && this.phaseSeconds > 0.25) {
                this.enter('TURN');
            } else if (this.phaseSeconds > 1.5) {
                this.fail('A pad did not reach the cube');
            }
            break;
        case 'TURN':
            if (context.palmReady && this.phaseSeconds > 0.05) {
                this.enter('ALIGN');
            } else if (this.phaseSeconds > 6) {
                this.fail('The palm did not end its turn');
            }
            break;
        case 'ALIGN':
            if (Math.abs(context.layerError) < this.limits.layerError &&
                Math.abs(context.layerSpeed) < this.limits.layerSpeed && this.phaseSeconds > 0.1) {
                this.alignment = context.layerError;
                if (this.handlers.lock()) {
                    this.enter('RELEASE');
                } else {
                    this.fail('The layer stopped at the wrong quarter turn');
                }
            } else if (this.phaseSeconds > 1.2) {
                this.fail(Math.abs(context.layerError) > 45
                    ? 'The layer did not turn: the pads let the cube turn with the palm'
                    : 'The layer stopped out of line');
            }
            break;
        case 'RELEASE':
            if (context.padsOpen && this.phaseSeconds > 0.1) {
                this.enter('DONE');
            } else if (this.phaseSeconds > 2) {
                this.fail('The pads did not open');
            }
            break;
        case 'CLEAR':
            this.arrive(context, 'PINCH', 3);
            break;
        case 'PINCH':
            if (context.contacts === pads && this.phaseSeconds > 0.25) {
                this.enter('LIFT');
            } else if (this.phaseSeconds > 1.5) {
                this.fail('A pad did not reach the cube');
            }
            break;
        case 'LIFT':
            this.largestSlip = Math.max(this.largestSlip, context.heldError);
            if (context.heldError > this.limits.heldError) {
                this.fail('The cube slipped out of the pads');
            } else {
                this.arrive(context, 'ROLL', 3);
            }
            break;
        case 'ROLL':
            this.largestSlip = Math.max(this.largestSlip, context.heldError);
            if (context.heldError > this.limits.heldError) {
                this.fail('The cube slipped out of the pads');
            } else if (context.rollReady && this.phaseSeconds > 0.05) {
                if (Math.abs(context.orientationError) < this.limits.orientationError) {
                    this.enter('LOWER');
                } else if (this.phaseSeconds > 4) {
                    this.fail('The cube did not turn with the pads');
                }
            } else if (this.phaseSeconds > 6) {
                this.fail('The pads did not end their turn');
            }
            break;
        case 'LOWER':
            this.largestSlip = Math.max(this.largestSlip, context.heldError);
            this.arrive(context, 'LET_GO', 3);
            break;
        case 'LET_GO':
            if (context.padsOpen && context.seated && this.phaseSeconds > 0.15) {
                this.enter('DONE');
            } else if (this.phaseSeconds > 2) {
                this.fail(context.padsOpen ? 'The cube did not come to rest in the cup' : 'The pads did not open');
            }
            break;
        default:
            break;
        }
    }
}
