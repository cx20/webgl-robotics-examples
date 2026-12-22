// Run from the PlayCanvas + Ammo.js Humanoid Robot sample's browser console.
import { testFreeWalk } from '../humanoid-free-walk.js';

export function runHumanoidRobotTests() {
    const s = window.sample;
    const results = [];
    const check = function (condition, message, detail) {
        if (!condition) {
            throw new Error(message + (detail === undefined
                ? '' : ' ' + JSON.stringify(detail)));
        }
    };
    function select(name) {
        s.el('scenario').value = name;
        s.el('scenario').dispatchEvent(new Event('change'));
    }
    function visualHubError() {
        let maximum = 0;
        s.legs.forEach(function (leg) {
            check(leg.joints.length === 3,
                'A humanoid leg does not have three visual joints.');
            leg.joints.forEach(function (joint, index) {
                const position = joint.child.getPosition();
                const local = position.clone().set(
                    0, index < 2 ? s.LINK_LENGTH / 2 : 0, 0);
                const offset = joint.child.getRotation().transformVector(local);
                const expected = position.clone().add(offset);
                const actual = joint.hub.entity.getPosition();
                check(joint.hub.entity.render?.type === 'cylinder',
                    'A humanoid joint hub is not a cylinder.');
                maximum = Math.max(maximum, Math.hypot(
                    expected.x - actual.x,
                    expected.y - actual.y,
                    expected.z - actual.z));
            });
        });
        return maximum;
    }
    function checkVisualHubs(stage) {
        const error = visualHubError();
        check(error < 1e-5,
            'The six humanoid joint hubs detached from their physical pivots.',
            { stage, error });
        return error;
    }
    function run(name) {
        select(name);
        let maximumPitch = 0;
        let stableStop = 0;
        const landings = [];
        let tookOff = false;
        let previousCount = 0;
        s.advanceFixed(14, function () {
            maximumPitch = Math.max(maximumPitch,
                Math.abs(s.torso.getEulerAngles().x));
            if (s.task.phase === 'Swing') {
                const swing = s.legs[s.task.count % 2];
                if (!swing.contact && s.legs[1 - previousCount % 2].contact) {
                    tookOff = true;
                }
            }
            if (s.task.count !== previousCount) {
                landings.push(s.legs[(s.task.count - 1) % 2].name);
            }
            if (s.task.phase === 'Settle') {
                stableStop = s.legs.every(function (leg) { return leg.contact; }) &&
                    s.speed < 0.05 ? stableStop + s.DT : 0;
            }
            previousCount = s.task.count;
            return s.task.phase === 'Complete' || s.task.phase === 'Failed'
                ? false : undefined;
        });
        return {
            scenario: name,
            phase: s.task.phase,
            reason: s.task.reason,
            seconds: s.task.time,
            // The robot walks to -Z of the right-handed PlayCanvas world,
            // the mirror of +Z in the left-handed Babylon.js sample.
            travel: -s.torso.getPosition().z,
            slip: s.slip,
            maximumPitch: maximumPitch,
            contacts: s.legs.filter(function (leg) {
                return leg.contact;
            }).length,
            count: s.task.count,
            landings: landings,
            stableStop: stableStop,
            tookOff: tookOff
        };
    }
    s.stopLoop();
    try {
        const home = s.legAngles(0, 0);
        const distance = Math.hypot(0, HIP_TO_ANKLE_FOR_TEST);
        check(home.every(Number.isFinite) && distance > 0.7,
            'Humanoid leg IK produced an invalid home pose.');

        const normal = run('normal');
        check(normal.phase === 'Complete' && normal.seconds < 9 &&
            normal.travel > 0.85 && normal.travel < 1.30 &&
            normal.count === 6 && normal.contacts === 2 &&
            normal.landings.length === 6 && normal.tookOff &&
            normal.slip < 0.13 && normal.maximumPitch < 2,
        'The six-step humanoid walk failed.', normal);
        results.push({ test: 'Six-step walk', result: normal });
        const afterWalk = checkVisualHubs('after six-step walk');
        results.push({
            test: 'Six visible joint hubs',
            maximumErrorMeters: afterWalk
        });

        const balance = run('balance');
        check(balance.phase === 'Complete' && balance.count === 2 &&
            balance.seconds >= 8 &&
            Math.abs(balance.maximumPitch) < 2,
        'Single-leg balance holds failed.', balance);
        results.push({ test: 'Balance holds', result: balance });

        const friction = run('low-friction');
        check(friction.phase === 'Failed' &&
            friction.reason === 'Support feet slipped' &&
            friction.slip > normal.slip,
        'Low-friction failure was not detected.', friction);
        results.push({ test: 'Low-friction failure', result: friction });

        const torque = run('low-torque');
        check(torque.phase === 'Failed' &&
            torque.reason === 'Torso lost its upright posture' &&
            torque.count === 0,
        'Low-torque posture failure was not detected.', torque);
        results.push({ test: 'Low-torque failure', result: torque });

        select('normal');
        for (let tick = 0; tick < 2 / s.DT; tick++) {
            s.advanceFixed(s.DT);
            if (s.task.phase === 'Swing' && s.task.leftGround) {
                break;
            }
        }
        check(s.task.leftGround, 'The first swing did not leave the ground.');
        const lifted = s.task.swing;
        s.ghostFoot(lifted);
        s.advanceFixed(3, function () {
            return s.task.phase !== 'Failed';
        });
        check(s.task.phase === 'Failed' && s.task.count === 0,
            'A missing touchdown was counted as a step.');
        results.push({ test: 'Contact-gated landing', passed: true });

        select('normal');
        s.el('pause').click();
        const before = s.ticks;
        s.advanceFrame(100);
        check(s.ticks === before, 'Paused humanoid physics advanced.');
        s.el('step').click();
        check(s.paused && s.ticks === before + 1 &&
            Math.abs(s.task.time - s.DT) < 1e-9,
        'Humanoid Step did not advance exactly one tick.');
        s.el('pause').click();
        check(!s.paused, 'Humanoid Resume did not restore physics.');
        results.push({ test: 'Pause, step and resume', passed: true });

        select('normal');
        s.advanceFixed(60, function () {
            s.bodies.forEach(function (entry) {
                const point = entry.body.getPosition();
                check(point.length() < 8 &&
                    [point.x, point.y, point.z].every(Number.isFinite),
                'Humanoid state diverged during the endurance run.');
            });
        });
        check(s.task.phase === 'Complete' && s.legs.every(function (leg) {
            return leg.contact;
        }) && s.speed < 0.05, 'The final humanoid stance did not hold.');
        results.push({ test: 'Endurance stability', passed: true });

        const counts = JSON.stringify(s.counts());
        for (let index = 0; index < 10; index++) {
            s.el('reset').click();
            check(s.task.phase === 'Stand' && s.task.count === 0 &&
                s.task.time === 0 && s.slip === 0 &&
                JSON.stringify(s.counts()) === counts,
            'Humanoid reset did not restore the initial scene.');
        }
        check(s.counts().bodies === 8 && s.counts().joints === 7,
            'Humanoid body or hinge count changed.', s.counts());
        checkVisualHubs('after reset');
        check(document.getElementById('status').textContent.startsWith(
            s.device.isWebGPU ? 'WebGPU' : 'WebGL 2'),
        'Humanoid graphics status is incorrect.');
        results.push({ test: 'Reset and renderer', counts: JSON.parse(counts) });
        // The scene is right-handed: Z and the turns about X and Y are mirrored.
        const pose = function (entity) {
            const p = entity.getPosition();
            const q = entity.getRotation();
            return { position: { x: p.x, y: p.y, z: -p.z },
                rotation: { x: -q.x, y: -q.y, z: q.z, w: q.w } };
        };
        results.push(...testFreeWalk({
            select: select, step: function () { s.world.step(); }, dt: s.DT,
            legAngles: s.legAngles, yawLimit: 1,
            task: function () { return s.task; },
            legs: function () { return s.legs; },
            slip: function () { return s.slip; },
            counts: s.counts,
            torso: function () { return pose(s.torso); },
            foot: function (leg) { return pose(leg.foot); },
            bodies: function () {
                return s.bodies.map(function (body) {
                    return { mass: body.mass, x: body.body.getPosition().x };
                });
            }
        }));
        console.table(results);
        return results;
    } finally {
        select('free-walk');
        s.startLoop();
    }
}

const HIP_TO_ANKLE_FOR_TEST = 0.72;
