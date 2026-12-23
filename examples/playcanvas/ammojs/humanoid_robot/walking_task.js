export const LINK_LENGTH = 0.40;
export const HIP_TO_ANKLE = 0.72;
export const STEP_LENGTH = 0.20;
export const SWING_SECONDS = 0.60;
export const SHIFT_SECONDS = 0.40;
export const WALK_SPEED = STEP_LENGTH / (SWING_SECONDS + SHIFT_SECONDS);
export const STEP_LIFT = 0.08;
export const SWING_CLEARANCE = 0.1;
export const STEP_COUNT = 6;
// Roll of the torso (rad) at which a robot without the guide has tipped over.
const TILT_LIMIT = 0.35;
export const TOUCHDOWN_AHEAD = WALK_SPEED * (SWING_SECONDS / 2 + SHIFT_SECONDS);

export function legAngles(z, lift) {
    const down = HIP_TO_ANKLE - lift;
    const halfKnee = Math.acos(Math.min(1, Math.hypot(z, down) /
        (2 * LINK_LENGTH)));
    const hip = -Math.atan2(z, down) - halfKnee;
    return [hip, 2 * halfKnee, -hip - 2 * halfKnee];
}

function smoothstep(t) {
    return t * t * (3 - 2 * t);
}

function smootherstep(t) {
    return t * t * t * (t * (6 * t - 15) + 10);
}

// The task uses the left-handed frame of the Babylon.js sample, where the
// robot walks to +Z. PlayCanvas is right-handed, so there it walks to -Z.
function forwardOf(entity) {
    return -entity.getPosition().z;
}

export class WalkingTask {
    constructor(scenario, torsoHeight) {
        this.balance = scenario === 'balance';
        this.torsoHeight = torsoHeight;
        this.phase = 'Stand';
        this.time = 0;
        this.phaseTime = 0;
        this.count = 0;
        this.stableTime = 0;
        this.speed = 0;
        this.reason = '';
        // Without the guide the robot leans over the first stance foot before
        // it lifts the other one, and it can tip over sideways (rad).
        this.leanSeconds = 0;
        this.tilt = 0;
        // The balance control sets these after a push: the swing follows
        // `progress` (0 to 1) instead of the clock, and `hold` keeps both feet
        // down.
        this.adjusted = false;
        this.progress = 0;
        this.hold = false;
        this.targets = [{ z: 0, lift: 0 }, { z: 0, lift: 0 }];
    }

    enter(phase) {
        this.phase = phase;
        this.phaseTime = 0;
        this.stableTime = 0;
        this.shifted = false;
    }

    fail(reason) {
        this.reason = reason;
        this.speed = 0;
        this.enter('Failed');
    }

    startSwing(legs) {
        this.enter('Swing');
        this.swing = this.count % 2;
        this.takeoffZ = forwardOf(legs[this.swing].foot);
        if (!this.balance) {
            this.planStep();
        }
        this.leftGround = false;
        this.singleSupport = 0;
        this.longestSupport = 0;
    }

    planStep() {
        const last = this.count === STEP_COUNT - 1;
        this.startSpeed = this.speed;
        this.endSpeed = last ? 0 : WALK_SPEED;
        const travel = SWING_SECONDS * (this.startSpeed + this.endSpeed) / 2;
        this.anchor = this.targets[this.swing].z;
        const landing = last ? this.targets[1 - this.swing].z - travel :
            TOUCHDOWN_AHEAD;
        this.reach = landing - (this.anchor - travel);
    }

    walkSwing(dt, t) {
        this.speed = this.startSpeed +
            (this.endSpeed - this.startSpeed) * smoothstep(t);
        this.targets[1 - this.swing].z -= this.speed * dt;
        this.anchor -= this.speed * dt;
        const travel = Math.min(Math.max(
            (t - SWING_CLEARANCE) / (1 - 2 * SWING_CLEARANCE), 0), 1);
        this.targets[this.swing].z = this.anchor +
            this.reach * smootherstep(travel);
        this.targets[this.swing].lift =
            STEP_LIFT * Math.sin(Math.PI * t) ** 2;
    }

    holdSwing(t) {
        this.targets[this.swing].lift =
            STEP_LIFT * Math.sin(Math.PI * t) ** 2;
    }

    update(dt, legs, torso, speed, slip) {
        if (this.phase === 'Complete' || this.phase === 'Failed') {
            return;
        }
        this.time += dt;
        this.phaseTime += dt;
        const both = legs.every(function (leg) { return leg.contact; });
        if (!Number.isFinite(torso.position.z) ||
            torso.position.y < this.torsoHeight - 0.19 ||
            Math.abs(torso.pitch) > 0.48) {
            this.fail('Torso lost its upright posture');
        } else if (Math.abs(this.tilt) > TILT_LIMIT) {
            this.fail('Robot tipped over sideways');
        } else if (slip > 0.16) {
            this.fail('Support feet slipped');
        } else if (this.phase === 'Stand') {
            this.stableTime = both && speed < 0.05 ?
                this.stableTime + dt : 0;
            if (this.stableTime >= (this.balance ? 5 : 0.45)) {
                if (this.leanSeconds) {
                    this.enter('Lean');
                } else {
                    this.startSwing(legs);
                }
            } else if (this.phaseTime > 7) {
                this.fail('Two-foot stance did not settle');
            }
        } else if (this.phase === 'Lean') {
            if (this.phaseTime >= this.leanSeconds) {
                this.startSwing(legs);
            }
        } else if (this.phase === 'Swing') {
            const foot = legs[this.swing];
            const other = 1 - this.swing;
            const duration = this.balance ? 1.6 : SWING_SECONDS;
            const t = this.adjusted ? this.progress : Math.min(this.phaseTime / duration, 1);
            if (this.balance) {
                this.holdSwing(t);
            } else {
                this.walkSwing(dt, t);
            }
            if (!foot.contact && legs[other].contact) {
                this.leftGround = true;
                this.singleSupport += dt;
                this.longestSupport = Math.max(
                    this.longestSupport, this.singleSupport);
            } else {
                this.singleSupport = 0;
            }
            const advanced = forwardOf(foot.foot) -
                this.takeoffZ > 0.08;
            if (t === 1 && both && this.leftGround &&
                (this.balance ? this.longestSupport >= 0.5 : advanced || this.adjusted)) {
                this.count++;
                // After an early landing the plan goes on as if it was on time.
                if (this.adjusted) {
                    const early = Math.max(SWING_SECONDS - this.phaseTime, 0);
                    for (const target of this.targets) target.z -= early * (this.speed + this.endSpeed) / 2;
                }
                if (this.count === (this.balance ? 2 : STEP_COUNT)) {
                    this.speed = 0;
                    this.enter('Settle');
                } else if (this.balance) {
                    this.startSwing(legs);
                } else {
                    this.enter('Shift');
                }
            } else if (this.phaseTime > duration + 0.75) {
                this.fail('Swing foot missed its landing');
            }
        } else if (this.phase === 'Shift') {
            if (!this.shifted) {
                for (const target of this.targets) {
                    target.z -= this.speed * dt;
                }
            }
            // While `hold` waits for a safe step, the plan stands still.
            if (this.phaseTime >= SHIFT_SECONDS) this.shifted = true;
            if (this.shifted && !this.hold) {
                this.startSwing(legs);
            }
        } else if (this.phase === 'Settle') {
            this.stableTime = both && speed < 0.05 ?
                this.stableTime + dt : 0;
            if (this.stableTime >= 1) {
                if (this.balance || torso.position.z >= 0.8) {
                    this.enter('Complete');
                } else {
                    this.fail('Insufficient forward travel');
                }
            } else if (this.phaseTime > 3) {
                this.fail('Two-foot stop did not settle');
            }
        }
    }
}
