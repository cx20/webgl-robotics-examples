export function runTowerOfHanoiTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (
                details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function reset(count = 3) {
        s.resetSimulation();
        s.setDemo(false);
        const select = document.getElementById('disks');
        select.value = String(count);
        select.dispatchEvent(new Event(
            'change', { bubbles: true }));
        s.advanceFixed(0.5);
    }
    function physicsPlacement() {
        let axis = 0;
        let height = 0;
        s.towers.forEach((peg, pegIndex) => {
            peg.forEach((size, level) => {
                const disk = s.disks[size];
                axis = Math.max(
                    axis, s.axisOffset(disk, pegIndex));
                height = Math.max(
                    height,
                    Math.abs(
                        disk.body.getPosition().y -
                        s.diskHeight(level)));
            });
        });
        return { axis, height };
    }
    s.stopLoop();
    try {
        for (let count = 1; count <= s.SOLVER_MAX_DISKS; count++) {
            let state = s.Hanoi.start(count, 0);
            const plan = s.Hanoi.solve(state, 2);
            for (const move of plan) {
                state = s.Hanoi.move(state, move[0], move[1]);
            }
            check(
                plan.length === s.Hanoi.minimumMoves(count) &&
                s.Hanoi.solved(state, 2) &&
                s.Hanoi.valid(state),
                'The engine-independent Hanoi solver is not complete and legal.',
                count);
        }
        results.push({
            test: 'Engine-independent solver (1-5 disks)'
        });

        reset(3);
        check(
            s.disks.every(disk =>
                disk.body.collider.shape.type ===
                    s.RAPIER.ShapeType.Compound &&
                disk.body.collider.shape.shapes.length ===
                    s.DISK.segments),
            'A disk is not a compound Rapier ring.');
        check(s.disks.every(function (disk) {
            return disk.pieces.length === s.DISK.segments &&
                disk.pieces.every(function (piece) {
                    const radius = Math.hypot(
                        piece.local.x, piece.local.z);
                    const radial = {
                        x: piece.local.x / radius,
                        y: 0,
                        z: piece.local.z / radius
                    };
                    const axis = {
                        x: 1 - 2 *
                            (piece.rotation.y * piece.rotation.y +
                                piece.rotation.z * piece.rotation.z),
                        y: 2 * (
                            piece.rotation.x * piece.rotation.y +
                            piece.rotation.z * piece.rotation.w),
                        z: 2 * (
                            piece.rotation.x * piece.rotation.z -
                            piece.rotation.y * piece.rotation.w)
                    };
                    return piece.sidewall === true &&
                        Math.abs(axis.x * radial.x +
                            axis.y * radial.y +
                            axis.z * radial.z - 1) < 1e-6;
                });
        }), 'Disk side-wall meshes do not align with every collision segment.');
        const rest = physicsPlacement();
        check(
            rest.axis < 0.003 &&
            rest.height < 0.002,
            'The initial three-disk tower did not settle on peg A.',
            rest);
        results.push({
            test: 'Compound rings threaded on peg',
            placement: rest
        });

        document.getElementById('solve').click();
        s.advanceFixed(110, () => !s.task.busy && !s.solving);
        const solved = physicsPlacement();
        check(
            s.stats.moves === 7 &&
            s.stats.failures === 0 &&
            s.stats.solved === 1 &&
            s.Hanoi.solved(s.towers, s.TARGET_PEG) &&
            solved.axis < 0.034 &&
            solved.height < 0.003,
            'The robot did not solve the verified three-disk physics mode.',
            {
                moves: s.stats.moves,
                towers: s.towers,
                solved
            });
        results.push({
            test: 'Seven verified physical moves',
            seconds: s.physicsTicks * s.TIME_STEP,
            placement: solved,
            largestSlip: s.stats.largestSlip
        });

        reset(3);
        s.scenario = 'weak-grip';
        document.getElementById('solve').click();
        s.advanceFixed(45, () => !s.task.busy && !s.solving);
        check(
            s.task.phase === 'FAILED' &&
            s.task.failure.includes('slipped out of the gripper') &&
            s.stats.failures === 1,
            'Weak grip did not fail through the physical carry.',
            { phase: s.task.phase, failure: s.task.failure });
        results.push({
            test: 'Weak-grip physical failure',
            moves: s.stats.moves
        });

        reset(3);
        const before = s.counts();
        document.getElementById('pause').click();
        const time = s.physicsTicks;
        s.advanceFixed(1);
        check(
            s.physicsTicks === time,
            'Pause did not stop fixed stepping.');
        document.getElementById('step').click();
        check(
            s.physicsTicks === time + 1,
            'Step did not advance exactly one fixed tick.');
        check(
            JSON.stringify(s.counts()) === JSON.stringify(before),
            'A paused step changed resource counts.');
        results.push({ test: 'Pause and single step' });

        s.resetSimulation();
        const first = JSON.stringify(s.counts());
        for (let index = 0; index < 20; index++) {
            s.resetSimulation();
            s.setDemo(false);
        }
        s.resetSimulation();
        check(
            JSON.stringify(s.counts()) === first,
            'Reset leaked disks, joints or render entities.',
            [first, s.counts()]);
        check(
            s.autoDemo &&
            document.getElementById('demo').checked &&
            s.stats.failures === 0 &&
            s.diskCount === 3,
            'Reset did not restore the three-disk defaults.');
        results.push({
            test: 'Twenty clean resets',
            counts: s.counts()
        });
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
