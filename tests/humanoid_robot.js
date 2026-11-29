// Run from the Humanoid Robot sample's browser console.
export function runHumanoidRobotTests() {
    const results = [];
    function check(ok, message) {
        if (!ok) throw new Error(message);
    }
    function select(name) {
        el('scenario').value = name;
        el('scenario').dispatchEvent(new Event('change'));
    }
    function advance() {
        scene._advancePhysicsEngineStep(DT * 1000);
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
        for (let i = 0; i < 14 / DT; i++) {
            const previous = task.phase;
            const count = task.count;
            const swing = count % 2;
            const foot = legs[swing];
            advance();
            if (previous === 'Stand' && legs.every(leg => leg.contact) && speed < 0.05) {
                stableStand += DT;
            } else if (previous === 'Stand') {
                stableStand = 0;
            }
            if (previous === 'Swing') {
                if (!foot.contact && legs[1 - swing].contact) {
                    tookOff = true;
                    supportTime += DT;
                    holds[1 - swing] = Math.max(holds[1 - swing], supportTime);
                } else {
                    supportTime = 0;
                }
                if (task.count !== count) {
                    check(tookOff && legs.every(leg => leg.contact), 'Counted a step without a contact cycle');
                    if (name === 'normal') check(foot.foot.position.z > startZ + 0.08, 'Landing did not advance');
                    landings.push(foot.name);
                    tookOff = false;
                    supportTime = 0;
                }
            }
            if (task.phase === 'Swing' && (previous !== 'Swing' || task.count !== count)) {
                startZ = legs[task.count % 2].foot.position.z;
            }
            if (previous === 'Settle') {
                stableStop = legs.every(leg => leg.contact) && speed < 0.05 ? stableStop + DT : 0;
            }
            if (task.phase === 'Complete' || task.phase === 'Failed') break;
        }
        const result = { scenario: name, phase: task.phase, reason: task.reason, seconds: task.time,
            meters: torso.position.z, slipMeters: slip, landings, holds, stableStand, stableStop };
        results.push(result);
        return result;
    }

    engine.stopRenderLoop();
    try {
        const normal = run('normal');
        check(normal.phase === 'Complete' && normal.seconds <= 8 && normal.meters >= 0.8 &&
            normal.stableStop >= 1 && normal.landings.join() === 'Left,Right,Left,Right,Left,Right',
            'Six-step walk failed: ' + JSON.stringify(normal));
        const balance = run('balance');
        check(balance.phase === 'Complete' && balance.stableStand >= 5 &&
            balance.holds.every(seconds => seconds >= 0.5), 'Single-leg holds failed');
        const friction = run('low-friction');
        check(friction.phase === 'Failed' && friction.reason === 'Support feet slipped' &&
            friction.slipMeters > normal.slipMeters, 'Low-friction slip was not detected');
        const torque = run('low-torque');
        check(torque.phase === 'Failed' && torque.reason === 'Torso lost its upright posture' &&
            torque.landings.length === 0, 'Low torque did not cause a posture failure');

        select('normal');
        while (ticks < 240 && !task.leftGround) advance();
        check(task.leftGround, 'First swing did not lift off');
        legs[0].foot.physicsBody.shape.filterCollideMask = 0;
        for (let i = 0; i < 3 / DT && task.phase !== 'Failed'; i++) advance();
        check(task.phase === 'Failed' && task.count === 0, 'Counted a landing without floor contact');
        results.push({ test: 'Missing touchdown', passed: true });

        select('normal');
        el('pause').click();
        const before = ticks;
        scene.render();
        check(ticks === before, 'Paused physics advanced');
        el('step').click();
        check(paused && ticks === before + 1 && task.time === DT, 'Step did not advance one tick');
        el('pause').click();
        check(!paused && scene.physicsEnabled, 'Resume did not restore physics');
        results.push({ test: 'Pause, step and resume', passed: true });

        select('normal');
        for (let i = 0; i < 600 / DT; i++) {
            advance();
            for (const { mesh } of bodies) {
                check(mesh.position.length() < 8 && Number.isFinite(mesh.rotationQuaternion.length()),
                    'Body state diverged during endurance run');
            }
        }
        check(task.phase === 'Complete' && legs.every(leg => leg.contact) && speed < 0.05,
            'Final stance did not hold');
        results.push({ test: 'Ten simulated minutes', passed: true });

        const meshes = scene.meshes.length;
        for (let i = 0; i < 20; i++) {
            el('reset').click();
            check(task.phase === 'Stand' && task.count === 0 && task.time === 0 && slip === 0 &&
                scene.getPhysicsEngine().getBodies().length === 8 && scene.meshes.length === meshes,
                'Reset did not restore the initial scene');
        }
        results.push({ test: 'Twenty resets', passed: true });
        console.table(results);
        return results;
    } finally {
        select('normal');
        engine.runRenderLoop(() => scene.render());
    }
}
