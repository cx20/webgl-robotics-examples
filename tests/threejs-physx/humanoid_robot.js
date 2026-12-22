// Run from the three.js + PhysX Humanoid Robot sample's browser console.
// Ported from the Babylon.js test; `s` is the window.sample API of the page.
import { testFreeWalk } from '../humanoid-free-walk.js';

export function runHumanoidRobotTests() {
    const s = window.sample;
    const results = [];
    function check(ok, message) {
        if (!ok) throw new Error(message);
    }
    function select(name) {
        s.el('scenario').value = name;
        s.el('scenario').dispatchEvent(new Event('change'));
    }
    function advance() {
        s.world.step();
    }
    function run(name) {
        select(name);
        const landings = [];
        const holds = [0, 0];
        let supportTime = 0;
        let stableStop = 0;
        let stableStand = 0;
        let tookOff = false;
        let startZ = 0;
        let maxPitch = 0;
        let minForward = Infinity;
        let maxForward = -Infinity;
        for (let i = 0; i < 14 / s.DT; i++) {
            const previous = s.task.phase;
            const count = s.task.count;
            const swing = count % 2;
            const foot = s.legs[swing];
            advance();
            maxPitch = Math.max(maxPitch, Math.abs(s.torso.rotationQuaternion.toEulerAngles().x));
            if (previous === 'Swing' || previous === 'Shift') {
                const forward = s.forwardSpeed();
                minForward = Math.min(minForward, forward);
                maxForward = Math.max(maxForward, forward);
            }
            if (previous === 'Stand' && s.legs.every(leg => leg.contact) && s.speed < 0.05) {
                stableStand += s.DT;
            } else if (previous === 'Stand') {
                stableStand = 0;
            }
            if (previous === 'Swing') {
                if (!foot.contact && s.legs[1 - swing].contact) {
                    tookOff = true;
                    supportTime += s.DT;
                    holds[1 - swing] = Math.max(holds[1 - swing], supportTime);
                } else {
                    supportTime = 0;
                }
                if (s.task.count !== count) {
                    check(tookOff && s.legs.every(leg => leg.contact), 'Counted a step without a contact cycle');
                    if (name === 'normal') check(foot.foot.position.z > startZ + 0.08, 'Landing did not advance');
                    landings.push(foot.name);
                    tookOff = false;
                    supportTime = 0;
                }
            }
            if (s.task.phase === 'Swing' && (previous !== 'Swing' || s.task.count !== count)) {
                startZ = s.legs[s.task.count % 2].foot.position.z;
            }
            if (previous === 'Settle') {
                stableStop = s.legs.every(leg => leg.contact) && s.speed < 0.05 ? stableStop + s.DT : 0;
            }
            if (s.task.phase === 'Complete' || s.task.phase === 'Failed') break;
        }
        const result = { scenario: name, phase: s.task.phase, reason: s.task.reason, seconds: s.task.time,
            meters: s.torso.position.z, slipMeters: s.slip, pitchDegrees: maxPitch * 180 / Math.PI,
            forwardSpeed: [minForward, maxForward], landings, holds, stableStand, stableStop };
        results.push(result);
        return result;
    }

    s.stopLoop();
    try {
        const normal = run('normal');
        check(normal.phase === 'Complete' && normal.seconds <= 8 &&
            normal.meters >= 0.95 && normal.meters <= 1.05 &&
            normal.stableStop >= 1 && normal.landings.join() === 'Left,Right,Left,Right,Left,Right',
            'Six-step walk failed: ' + JSON.stringify(normal));
        // The torso keeps moving forward at a steady speed and stays upright.
        check(normal.pitchDegrees < 1 && normal.forwardSpeed[0] > -0.08 &&
            normal.forwardSpeed[1] < 0.36 && normal.slipMeters < 0.05,
            'Six-step walk was not smooth: ' + JSON.stringify(normal));
        const balance = run('balance');
        check(balance.phase === 'Complete' && balance.stableStand >= 5 &&
            balance.holds.every(seconds => seconds >= 0.5) && balance.pitchDegrees < 0.5,
            'Single-leg holds failed: ' + JSON.stringify(balance));
        const friction = run('low-friction');
        check(friction.phase === 'Failed' && friction.reason === 'Support feet slipped' &&
            friction.slipMeters > normal.slipMeters, 'Low-friction slip was not detected');
        const torque = run('low-torque');
        check(torque.phase === 'Failed' && torque.reason === 'Torso lost its upright posture' &&
            torque.landings.length === 0, 'Low torque did not cause a posture failure');

        select('normal');
        while (s.ticks < 240 && !s.task.leftGround) advance();
        check(s.task.leftGround, 'First swing did not lift off');
        // Let the airborne sole pass through the floor.
        s.ghostFoot(0);
        for (let i = 0; i < 3 / s.DT && s.task.phase !== 'Failed'; i++) advance();
        check(s.task.phase === 'Failed' && s.task.count === 0, 'Counted a landing without floor contact');
        results.push({ test: 'Missing touchdown', passed: true });

        select('normal');
        s.el('pause').click();
        const before = s.ticks;
        s.advanceFrame(100);
        check(s.ticks === before, 'Paused physics advanced');
        s.el('step').click();
        check(s.paused && s.ticks === before + 1 && s.task.time === s.DT, 'Step did not advance one tick');
        s.el('pause').click();
        check(!s.paused && s.world.enabled, 'Resume did not restore physics');
        results.push({ test: 'Pause, step and resume', passed: true });

        select('normal');
        for (let i = 0; i < 600 / s.DT; i++) {
            advance();
            for (const { body } of s.bodies) {
                const pose = body.actor.getGlobalPose();
                check(Math.hypot(pose.p.x, pose.p.y, pose.p.z) < 8 && Number.isFinite(pose.q.w),
                    'Body state diverged during endurance run');
            }
        }
        check(s.task.phase === 'Complete' && s.legs.every(leg => leg.contact) && s.speed < 0.05,
            'Final stance did not hold');
        results.push({ test: 'Ten simulated minutes', passed: true });

        const meshes = JSON.stringify(s.counts());
        for (let i = 0; i < 20; i++) {
            s.el('reset').click();
            check(s.task.phase === 'Stand' && s.task.count === 0 && s.task.time === 0 && s.slip === 0 &&
                JSON.stringify(s.counts()) === meshes,
                'Reset did not restore the initial scene');
        }
        results.push({ test: 'Twenty resets', passed: true });
        function pose(view) {
            return { position: view.position, rotation: view.rotationQuaternion };
        }
        results.push(...testFreeWalk({
            select, step: advance, dt: s.DT, legAngles, yawLimit: 1,
            task: () => s.task, legs: () => s.legs, slip: () => s.slip, counts: () => s.counts(),
            torso: () => pose(s.torso), foot: leg => pose(leg.foot),
            bodies: () => s.bodies.map(body => ({ mass: body.mass, x: body.body.actor.getGlobalPose().p.x }))
        }));
        console.table(results);
        return results;
    } finally {
        select('free-walk');
        s.startLoop();

    }
}
