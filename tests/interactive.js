// In the browser console of a loaded Humanoid, Quadruped or Pick and Place page:
// (await import('../../../../tests/interactive.js')).runInteractiveTests()
export function runInteractiveTests() {
    const byId = id => document.getElementById(id);
    const api = window.sample;
    const state = () => api ? api.task : task;
    const isBalance = Boolean(byId('balance-trial'));
    const terrain = byId('terrain');
    const pad = byId('pick-pad');
    if (!byId('controls')?.matches(':enabled') || !(isBalance || terrain || pad)) {
        throw new Error('Open a supported sample and wait for the controls.');
    }
    function select(id, value) {
        byId(id).value = value;
        byId(id).dispatchEvent(new Event('change'));
    }
    // Run synchronously between two render frames. The callbacks in the
    // individual engines have different early-exit conventions.
    function advance(seconds) {
        if (api?.advanceFixed) {
            api.advanceFixed(seconds);
        } else {
            const dt = isBalance ? (api ? api.DT : DT) : (api ? api.TIME_STEP : TIME_STEP);
            for (let i = 0; i < Math.round(seconds / dt); i++) {
                if (api) api.world.step();
                else scene._advancePhysicsEngineStep(dt * 1000);
            }
        }
    }
    const results = [];
    function check(ok, label) {
        if (!ok) throw new Error(label + ' failed. ' + (state().reason || state().lastFailure || ''));
        results.push(label);
    }
    try {
        select('scenario', isBalance ? 'free' : 'normal');
        if (isBalance) {
            advance(2);
            check(state().lateral < -0.02, 'Left shift');
            advance(2);
            check(state().lateral > 0.02, 'Right shift');
            advance(2.2);
            check(state().phase === 'Recover', 'Timed push');
            advance(2);
            check(state().phase === 'Stand' && Math.abs(state().roll) < 0.015 &&
                Math.abs(state().lateral) < 0.01, 'Upright after push');
        } else if (terrain) {
            for (const kind of ['slope', 'step', 'rough']) {
                select('terrain', kind);
                advance(32);
                check(state().state === 'SUCCESS', kind);
            }
        } else {
            byId('pick-centre').click();
            pad.dispatchEvent(new KeyboardEvent('keydown', { key: 'ArrowRight' }));
            check(byId('pick-offset').textContent.includes('X 10 /'), 'Moved pick');
            advance(16);
            check(state().state === 'SUCCESS', 'Placed shifted block');
        }
    } finally {
        if (terrain) select('terrain', 'flat');
        if (isBalance) select('scenario', 'free-walk');
        if (pad) byId('pick-centre').click();
    }
    return results;
}
