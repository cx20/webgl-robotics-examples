// Run from the Rhodonite + Rapier Humanoid Robot sample's browser console.
export function runHumanoidRobotTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, detail) {
        if (!condition) throw new Error(message +
            (detail === undefined ? '' : ' ' + JSON.stringify(detail)));
    }
    function select(name) {
        s.el('scenario').value = name;
        s.el('scenario').dispatchEvent(new Event('change'));
    }
    function run(name) {
        select(name);
        let maximumPitch = 0;
        let stableStop = 0;
        const landings = [];
        let tookOff = false;
        let previousCount = 0;
        s.advanceFixed(15, function () {
            maximumPitch = Math.max(maximumPitch,
                Math.abs(s.torso.getEulerAngles().x));
            if (s.task.phase === 'Swing') {
                const support = s.legs[1 - s.task.swing];
                if (!s.legs[s.task.swing].contact && support.contact) {
                    tookOff = true;
                }
            }
            if (s.task.count !== previousCount) {
                landings.push(s.legs[(s.task.count - 1) % 2].name);
            }
            if (s.task.phase === 'Settle') {
                stableStop = s.legs.every(function (leg) {
                    return leg.contact;
                }) && s.speed < 0.05
                    ? stableStop + s.DT : 0;
            }
            previousCount = s.task.count;
            return !['Complete', 'Failed'].includes(s.task.phase);
        });
        return {
            scenario: name,
            phase: s.task.phase,
            reason: s.task.reason,
            seconds: s.task.time,
            travel: s.torso.getPosition().z,
            slip: s.slip,
            maximumPitch,
            contacts: s.legs.filter(function (leg) {
                return leg.contact;
            }).length,
            count: s.task.count,
            landings,
            stableStop,
            tookOff
        };
    }
    s.stopLoop();
    try {
        const home = s.legAngles(0, 0);
        check(home.every(Number.isFinite) &&
            Math.hypot(0, 0.72) > 0.7,
        'Humanoid leg IK produced an invalid home pose.');

        const normal = run('normal');
        check(normal.phase === 'Complete' &&
            normal.seconds < 11 &&
            normal.travel > 0.72 &&
            normal.travel < 1.42 &&
            normal.count === 6 &&
            normal.contacts === 2 &&
            normal.landings.length === 6 &&
            normal.tookOff &&
            normal.slip < 0.35 &&
            normal.maximumPitch < 6,
        'The six-step humanoid walk failed.', normal);
        results.push({ test: 'Six-step physical walk', result: normal });

        const balance = run('balance');
        check(balance.phase === 'Complete' &&
            balance.count === 2 &&
            balance.seconds >= 8 &&
            balance.maximumPitch < 6,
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
        for (let tick = 0; tick < Math.round(3 / s.DT); tick++) {
            s.advanceFixed(s.DT);
            if (s.task.phase === 'Swing' && s.task.leftGround) break;
        }
        check(s.task.leftGround, 'The first swing did not leave ground.');
        s.ghostFoot(s.task.swing);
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
        check(!s.paused, 'Resume did not restore humanoid physics.');
        results.push({ test: 'Pause, step and resume', passed: true });

        const counts = JSON.stringify(s.counts());
        for (let index = 0; index < 5; index++) {
            s.el('reset').click();
            check(s.task.phase === 'Stand' &&
                s.task.count === 0 &&
                s.task.time === 0 &&
                s.slip === 0 &&
                JSON.stringify(s.counts()) === counts,
            'Humanoid reset did not restore initial state.');
        }
        check(s.counts().bodies === 8 &&
            s.counts().joints === 7 &&
            document.getElementById('status').textContent.startsWith(
                s.renderer),
        'Humanoid body count or renderer status changed.', s.counts());
        results.push({
            test: 'Reset cleanup and renderer',
            counts: JSON.parse(counts),
            renderer: s.renderer
        });
        console.table(results);
        return results;
    } finally {
        select('normal');
        s.startLoop();
    }
}
