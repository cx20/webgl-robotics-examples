import * as pc from 'playcanvas';

export function runTowerOfHanoiTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
    }
    function reset(count = 3) {
        s.resetSimulation();
        s.setDemo(false);
        const select = document.getElementById('disks');
        select.value = String(count);
        select.dispatchEvent(new Event('change', { bubbles: true }));
        s.advanceFixed(0.5);
    }
    function towersInPhysics() {
        let axis = 0, height = 0;
        s.towers.forEach((peg, index) => peg.forEach((size, level) => {
            const disk = s.disks[size];
            axis = Math.max(axis, s.axisOffset(disk, index));
            height = Math.max(height,
                Math.abs(disk.body.getPosition().y - s.diskHeight(level)));
        }));
        return { axis, height };
    }
    s.stopLoop();
    try {
        for (let count = 1; count <= 5; count++) {
            let state = s.Hanoi.start(count, 0);
            const plan = s.Hanoi.solve(state, 2);
            for (const move of plan) state = s.Hanoi.move(state, move[0], move[1]);
            check(plan.length === s.Hanoi.minimumMoves(count) &&
                s.Hanoi.solved(state, 2) && s.Hanoi.valid(state),
            'The Hanoi solver is not complete and legal.', count);
        }
        results.push({ test: 'Engine-independent solver' });

        reset(3);
        check(s.disks.every(disk =>
            disk.body.collision.type === 'compound' &&
            disk.body.collision.shape.getNumChildShapes() === s.DISK.segments),
        'A disk is not a compound Ammo ring with an open centre.');
        const rest = towersInPhysics();
        check(rest.axis < 0.003 && rest.height < 0.002,
            'The initial tower did not rest on peg A.', rest);
        results.push({ test: 'Compound disks threaded on peg', rest });

        // The fingers have to hold every disk by its rim. With a force limit
        // that was far too large they closed through the disk and pressed it
        // out below their tips. The puzzle still ended solved then, because a
        // disk that hung under the gripper fell onto its peg.
        const carried = ['LIFT', 'TRANSFER', 'ALIGN', 'LOWER'];
        let closedBy = 0;
        document.getElementById('solve').click();
        s.advanceFixed(110, () => {
            if (carried.includes(s.task.phase)) {
                const width = 2 * s.move.disk.radius * Math.cos(Math.PI / s.DISK.segments);
                closedBy = Math.max(closedBy, width - s.getGripperGap());
            }
            return !s.task.busy && !s.solving;
        });
        const solved = towersInPhysics();
        check(s.stats.moves === 7 && s.stats.failures === 0 && s.stats.solved === 1 &&
            s.Hanoi.solved(s.towers, s.TARGET_PEG) && solved.axis < 0.005 &&
            solved.height < 0.003, 'The robot did not solve three disks physically.',
        { moves: s.stats.moves, towers: s.towers, solved });
        check(closedBy < 0.010 && s.stats.largestSlip < 0.005,
            'The fingers did not hold the disks by their rims.',
            { closedBy, largestSlip: s.stats.largestSlip });
        results.push({ test: 'Seven physical moves', seconds: s.physicsTicks * s.TIME_STEP,
            placement: solved, largestSlip: s.stats.largestSlip, fingersClosedBy: closedBy });

        // Reset builds the gripper open, wherever the last run left it. The
        // fingers used to start at the opening of the last move.
        const left = s.getGripperGap();
        s.resetSimulation();
        const opening = s.getGripperGap();
        check(left < s.GRIPPER_MAX_GAP - 0.1 &&
            Math.abs(opening - s.GRIPPER_MAX_GAP) < 1e-4,
        'Reset does not open the gripper.', { left, opening });
        results.push({ test: 'Gripper open after Reset', left, opening });

        // The weak grip carries the first disk flat. It used to swing about one
        // corner of each finger and fell in some runs, depending on the steps
        // before the reset, so the move is repeated after different numbers of
        // them.
        const carry = { slip: 0, tilt: 0 };
        const watchFirstDisk = () => {
            if (s.stats.moves > 0 || !carried.includes(s.task.phase)) return;
            const q = s.move.disk.body.getRotation();
            carry.slip = Math.max(carry.slip, s.task.largestSlip);
            carry.tilt = Math.max(carry.tilt,
                Math.acos(Math.min(1, 1 - 2 * (q.x * q.x + q.z * q.z))));
        };
        for (const ticks of [137, 315, 319, 363]) {
            s.advanceFixed(ticks * s.TIME_STEP);
            reset(3);
            s.scenario = 'weak-grip';
            document.getElementById('solve').click();
            s.advanceFixed(20, () => {
                watchFirstDisk();
                return s.stats.moves > 0 || !s.task.busy;
            });
            check(s.stats.moves === 1 && carry.slip < 0.003 && carry.tilt < 0.03,
                'The weak grip did not carry the first disk.',
                { ticks, carry, failure: s.task.failure });
        }

        reset(3);
        s.scenario = 'weak-grip';
        document.getElementById('solve').click();
        s.advanceFixed(40, () => {
            watchFirstDisk();
            return !s.task.busy && !s.solving;
        });
        // 1.5 N a finger and a friction of 0.8 carry 2.4 N: the smallest
        // disk (1.6 N) is moved, and the second (3.1 N) slips out during the
        // lift and falls back onto its peg.
        s.advanceFixed(1);
        const fallen = s.axisOffset(s.disks[1], 0);
        check(s.task.phase === 'FAILED' &&
            s.task.failure.includes('slipped out of the gripper') &&
            s.stats.failures === 1 && s.stats.moves === 1 && fallen < 0.02 &&
            carry.slip < 0.003 && carry.tilt < 0.03 &&
            Math.abs(s.disks[1].body.getPosition().y - s.diskHeight(1)) < 0.003,
        'The weak-grip scenario did not fail through physics.',
        { phase: s.task.phase, failure: s.task.failure, moves: s.stats.moves, fallen, carry });
        results.push({ test: 'Weak-grip failure', moves: s.stats.moves, failure: s.task.failure,
            firstDisk: carry });

        reset(3);
        const before = s.counts();
        document.getElementById('pause').click();
        const time = s.physicsTicks;
        s.advanceFixed(1);
        check(s.physicsTicks === time, 'Pause did not stop fixed stepping.');
        document.getElementById('step').click();
        check(s.physicsTicks === time + 1, 'Step did not advance exactly one fixed tick.');
        check(JSON.stringify(s.counts()) === JSON.stringify(before),
            'A paused step changed scene resource counts.');
        results.push({ test: 'Pause and single step' });

        s.resetSimulation();
        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 20; index++) {
            s.resetSimulation();
            s.setDemo(false);
        }
        s.resetSimulation();
        check(JSON.stringify(s.counts()) === first, 'Reset leaked disks or constraints.',
            [first, s.counts()]);
        check(s.autoDemo && document.getElementById('demo').checked &&
            s.stats.failures === 0 && s.diskCount === 3,
        'Reset did not restore the puzzle and Auto Demo.');
        results.push({ test: 'Twenty resets', counts: s.counts() });
        // Show Physics Shapes draws every collision shape as the wireframe of
        // a mesh of its size, at its place. The shapes were drawn as
        // translucent surfaces of the size of the meshes, which did not show.
        {
            s.resetSimulation();
            s.advanceFixed(0.5);
            const boundsOf = function (position, rotation, half) {
                const matrix = new pc.Mat4().setTRS(pc.Vec3.ZERO, rotation, pc.Vec3.ONE).data;
                const reach = [0, 1, 2].map(function (row) {
                    return Math.abs(matrix[row]) * half[0] + Math.abs(matrix[4 + row]) * half[1] +
                        Math.abs(matrix[8 + row]) * half[2];
                });
                return [position.x - reach[0], position.y - reach[1], position.z - reach[2],
                    position.x + reach[0], position.y + reach[1], position.z + reach[2]];
            };
            const shapes = [];
            for (const collision of s.app.root.findComponents('collision')) {
                if (!collision.enabled || !collision.entity.enabled || collision.type === 'compound') {
                    continue;
                }
                const half = collision.type === 'box'
                    ? [collision.halfExtents.x, collision.halfExtents.y, collision.halfExtents.z]
                    : [collision.radius, collision.radius, collision.radius];
                if (collision.type !== 'box' && collision.type !== 'sphere') {
                    half[collision.axis] = collision.height / 2;
                }
                // A part that is switched off keeps a shape of 1 mm.
                if (Math.max.apply(null, half) < 0.002) {
                    continue;
                }
                shapes.push({
                    name: collision.entity.name,
                    bounds: boundsOf(collision.entity.getPosition(), collision.entity.getRotation(), half)
                });
            }
            const wireframes = function () {
                const list = [];
                for (const render of s.app.root.findComponents('render')) {
                    if (render.renderStyle !== pc.RENDERSTYLE_WIREFRAME || !render.enabled ||
                        !render.entity.enabled) {
                        continue;
                    }
                    for (const instance of render.meshInstances) {
                        const center = instance.aabb.center;
                        const reach = instance.aabb.halfExtents;
                        list.push([center.x - reach.x, center.y - reach.y, center.z - reach.z,
                            center.x + reach.x, center.y + reach.y, center.z + reach.z]);
                    }
                }
                return list;
            };
            const drawn = wireframes();
            let largest = 0;
            let worst = '';
            for (const shape of shapes) {
                let nearest = Infinity;
                for (const bounds of drawn) {
                    nearest = Math.min(nearest, Math.max.apply(null, bounds.map(function (value, index) {
                        return Math.abs(value - shape.bounds[index]);
                    })));
                }
                if (nearest > largest) {
                    largest = nearest;
                    worst = shape.name;
                }
            }
            const toggle = document.getElementById('shapes');
            toggle.checked = false;
            toggle.dispatchEvent(new Event('change', { bubbles: true }));
            const hidden = wireframes().length;
            toggle.checked = true;
            toggle.dispatchEvent(new Event('change', { bubbles: true }));
            check(shapes.length > 0 && largest < 0.001 && hidden === 0 &&
                wireframes().length === drawn.length,
            'Show Physics Shapes does not draw the collision shapes.',
            { shapes: shapes.length, wireframes: drawn.length, largest: largest, worst: worst, hidden: hidden });
            results.push({
                test: 'Physics shapes',
                shapes: shapes.length,
                wireframes: drawn.length,
                largestDifferenceMillimeters: largest * 1000
            });
        }
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
