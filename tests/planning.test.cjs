// Run with node --test tests/planning.test.cjs. No browser or dependencies needed.
const { test } = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

function load(folder, scripts, names) {
    const context = vm.createContext({});
    for (const file of scripts) {
        const filename = path.join(__dirname, '../examples', folder, file + '.js');
        vm.runInContext(fs.readFileSync(filename, 'utf8'), context, { filename });
    }
    return vm.runInContext('({' + names + '})', context);
}

test('IK reports convergence on the final allowed update and returns its residual', () => {
    const { RobotKinematics, InverseKinematics } = load('threejs/physx',
        ['left-handed-math', 'inverse_kinematics/kinematics', 'inverse_kinematics/inverse_kinematics'],
        'RobotKinematics, InverseKinematics');
    const target = RobotKinematics.forward([-80, -20, 115, 90, -80, 90]);
    const limits = [150, 80, 135, 170, 120, 170].map(max => ({ min: -max, max }));
    function solve(maxIterations) {
        return InverseKinematics.solve([0, -25, 60, 20, 25, 0], target, limits, {
            maxIterations, positionTolerance: 0.0005, orientationTolerance: 0.05 * Math.PI / 180
        });
    }
    const result = solve(36);
    assert.equal(result.iterations, 36);
    assert.ok(result.positionError <= 0.0005 && result.orientationError <= 0.05);
    assert.ok(result.converged);
    for (const r of [solve(35), result]) {
        assert.deepEqual(r.residual, InverseKinematics.poseError(r.pose, target));
    }
});

for (const stack of ['babylonjs/havok', 'threejs/physx', 'playcanvas/ammojs', 'rhodonite/rapier']) {
    const { RobotMath: M, StackingTask } = load(stack + '/robot_lab',
        ['robot_math', 'stacking_task'], 'RobotMath, StackingTask');
    const layout = { arm: [-1, 0.2, 0.1], build: [-0.36, 0.18], supply: [-0.78, -0.42],
        cube: 0.09, pitch: 0.098, field: [1.9, 1.35] };
    function state(p) {
        return { p, r: Math.hypot(p[0] + 1, p[1] - 0.2), still: true, flat: true, yaw: 0 };
    }
    function scene(cubes) {
        const task = StackingTask.create(layout, { joints: [], tip: M.T(M.I3, [0.5, 0, 0.3]) }, [], {
            cubeStates: () => cubes(task),
            // Hold the tool 20 mm too high, so a descent misses.
            tip: () => [task.cur.p[0], task.cur.p[1], Math.max(0.11, task.cur.p[2])],
            soloCharging: () => false, respawn: () => {}
        });
        return task;
    }
    test(stack + ' waits eight seconds after missing the last available cube', () => {
        const task = scene(t => [...t.slots.slice(0, 5).map(state), state([...layout.supply, 0.045])]);
        while (!task.stats.missed && task.time < 8) task.step(1 / 960);
        assert.match(task.lastMiss, /Too high 20 mm/);
        const retry = task.time + 8;
        while (task.time < retry) task.step(1 / 960);
        assert.equal(task.stats.respawns, 0);
        assert.equal(task.stats.missed, 1);
        while (task.time < retry + 5) task.step(1 / 960);
        assert.equal(task.stats.missed, 2);
    });
    test(stack + ' recovers a genuinely unreachable cube and prefers a clear approach', () => {
        const lost = scene(() => [state([0, 0, 0.045])]);
        while (lost.time < 3) lost.step(1 / 960);
        assert.equal(lost.stats.respawns, 1);
        const task = scene(() => [state([-0.5, -0.1, 0.045]), state([-0.5, 0, 0.135]),
            state([...layout.supply, 0.045])]);
        task.step(0.1);
        assert.equal(task.queue.find(item => item.type === 'grab').cube, 2);
    });
}
