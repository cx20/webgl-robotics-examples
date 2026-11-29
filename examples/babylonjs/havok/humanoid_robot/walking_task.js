const LINK_LENGTH = 0.40;
const HIP_TO_ANKLE = 0.72;
const HALF_STEP = 0.10;
const STEP_SECONDS = 0.92;
const STEP_COUNT = 6;

// Joint angles are rotations about +X, measured from a vertical leg.
// Choose the forward-bending knee solution and keep the sole level.
function legAngles(z, lift) {
    const down = HIP_TO_ANKLE - lift;
    const halfKnee = Math.acos(Math.min(1, Math.hypot(z, down) / (2 * LINK_LENGTH)));
    const hip = -Math.atan2(z, down) - halfKnee;
    return [hip, 2 * halfKnee, -hip - 2 * halfKnee];
}

class WalkingTask {
    constructor(scenario) {
        this.balance = scenario === 'balance';
        this.phase = 'Stand';
        this.time = 0;
        this.phaseTime = 0;
        this.count = 0;
        this.stableTime = 0;
        this.reason = '';
        this.targets = [{ z: 0, lift: 0 }, { z: 0, lift: 0 }];
    }

    enter(phase) {
        this.phase = phase;
        this.phaseTime = 0;
        this.stableTime = 0;
    }

    fail(reason) {
        this.reason = reason;
        this.enter('Failed');
    }

    startSwing(legs) {
        this.enter('Swing');
        this.swing = this.count % 2;
        this.startZ = this.targets.map(target => target.z);
        this.takeoffZ = legs[this.swing].foot.position.z;
        this.leftGround = false;
        this.singleSupport = 0;
        this.longestSupport = 0;
    }

    update(dt, legs, torso, speed, slip) {
        if (this.phase === 'Complete' || this.phase === 'Failed') return;
        this.time += dt;
        this.phaseTime += dt;
        const both = legs.every(leg => leg.contact);
        if (!Number.isFinite(torso.position.z) || torso.position.y < TORSO_HEIGHT - 0.19 ||
            Math.abs(torso.rotationQuaternion.toEulerAngles().x) > 0.48) {
            this.fail('Torso lost its upright posture');
        } else if (slip > 0.16) {
            this.fail('Support feet slipped');
        } else if (this.phase === 'Stand') {
            this.stableTime = both && speed < 0.05 ? this.stableTime + dt : 0;
            if (this.stableTime >= (this.balance ? 5 : 0.45)) this.startSwing(legs);
            else if (this.phaseTime > 7) this.fail('Two-foot stance did not settle');
        } else if (this.phase === 'Swing') {
            const foot = legs[this.swing];
            const other = 1 - this.swing;
            const t = Math.min(this.phaseTime / (this.balance ? 1.6 : STEP_SECONDS), 1);
            const smooth = t * t * (3 - 2 * t);
            const spread = this.balance || this.count === STEP_COUNT - 1 ? 0 : HALF_STEP;
            this.targets[this.swing].z = this.startZ[this.swing] * (1 - smooth) + spread * smooth;
            this.targets[other].z = this.startZ[other] * (1 - smooth) - spread * smooth;
            this.targets[this.swing].lift = 0.08 * Math.sin(Math.PI * t) ** 2;
            if (!foot.contact && legs[other].contact) {
                this.leftGround = true;
                this.singleSupport += dt;
                this.longestSupport = Math.max(this.longestSupport, this.singleSupport);
            } else {
                this.singleSupport = 0;
            }
            const advanced = foot.foot.position.z - this.takeoffZ > 0.08;
            if (t === 1 && both && this.leftGround &&
                (this.balance ? this.longestSupport >= 0.5 : advanced)) {
                this.count++;
                if (this.count === (this.balance ? 2 : STEP_COUNT)) this.enter('Settle');
                else this.startSwing(legs);
            } else if (this.phaseTime > (this.balance ? 2.5 : 1.65)) {
                this.fail('Swing foot missed its landing');
            }
        } else if (this.phase === 'Settle') {
            this.stableTime = both && speed < 0.05 ? this.stableTime + dt : 0;
            if (this.stableTime >= 1) {
                if (this.balance || torso.position.z >= 0.8) this.enter('Complete');
                else this.fail('Insufficient forward travel');
            } else if (this.phaseTime > 3) this.fail('Two-foot stop did not settle');
        }
    }
}
