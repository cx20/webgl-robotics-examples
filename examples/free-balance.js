// A double-support trial for the six pitch joints. A shorter left leg
// tilts the torso to the left. The solver and sole contacts determine
// the actual motion. There is no lateral guide or external stabilizer.
function setupBalanceTrial(task, free) {
    document.getElementById('balance-trial').hidden = !free;
    if (!free) return;
    task.push = 0;
    task.lean = 0;
    task.roll = 0;
    task.lateral = 0;
    task.phase = 'Stand';
    document.getElementById('push').onclick = () => { task.push = 0.1; };
}

function balanceStep(task, dt, pose, roll, applyPush) {
    if (task.phase === 'Failed') return;
    task.time += dt;
    task.roll = roll;
    task.lateral = pose.x;
    if (!Number.isFinite(roll + pose.x + pose.y) || Math.abs(roll) > 0.45 || pose.y < 0.8) {
        task.fail('Lost balance');
        return;
    }
    const t = task.time;
    if (t >= 6 && t - dt < 6) task.push = 0.1;
    if (task.push > 0) {
        applyPush(Math.min(dt, task.push) * 8);
        task.push = Math.max(0, task.push - dt);
        task.lastPush = t;
    }
    const recovery = task.lastPush && t - task.lastPush < 1.5;
    task.phase = task.push > 0 ? 'Push' : recovery ? 'Recover' :
        t < 1 || t >= 5 ? 'Stand' : t < 3 ? 'Shift left' : 'Shift right';
    const wave = Math.sin((t - 1) * Math.PI / 2);
    const reference = !recovery && t > 1 && t < 5 ? 0.045 * wave * Math.abs(wave) : 0;
    // Roll feedback changes the commanded difference in leg lengths.
    // Filter it before differentiating the joint targets in the motor loop.
    const demand = reference + 0.4 * (reference - roll);
    task.lean += Math.min(1, dt / 0.12) * (Math.max(-0.07, Math.min(0.07, demand)) - task.lean);
    task.targets[0].lift = 0.135 * task.lean;
    task.targets[1].lift = -task.targets[0].lift;
}

function showBalanceTrial(task) {
    if (task.roll === undefined) return;
    document.getElementById('balance-readout').textContent =
        'Torso X ' + (task.lateral * 1000).toFixed(1) + ' mm · Roll ' +
        (task.roll * 180 / Math.PI).toFixed(2) + '°';
}
