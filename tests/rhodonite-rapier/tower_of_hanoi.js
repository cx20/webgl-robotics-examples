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
    function fingerSink() {
        let sink = 0;
        for (const finger of s.robot.gripper.fingers) {
            for (const disk of s.disks) {
                const near = finger.body.collider.contactCollider(
                    disk.body.collider, 0);
                if (near) sink = Math.max(sink, -near.distance);
            }
        }
        return sink;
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
        const peg = s.robot.bodies.find(record => record.name === 'peg-C');
        const pegHit = s.raycast(
            { x: s.PEG_X[2], y: s.TABLE.height + s.PEG.height + 0.1, z: s.TABLE.z },
            { x: s.PEG_X[2], y: s.TABLE.height, z: s.TABLE.z });
        check(
            Math.abs(peg.collider.translation().z + s.TABLE.z) < 1e-6 &&
            Math.abs(peg.mesh.position.z + s.TABLE.z) < 1e-6 &&
            pegHit && Math.abs(pegHit.y - s.TABLE.height - s.PEG.height) < 1e-5,
            'Peg C must occupy reflected world Z and be hit by a ray in task coordinates.');
        results.push({ test: 'Reflected physical and rendered peg' });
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
        // A finger has contact only at the disk, and all the time while the
        // robot carries it. Rapier reports a contact 20 mm before two bodies
        // touch and keeps it for some 50 mm.
        let farthest = 0;
        let lost = 0;
        let sink = 0;
        s.advanceFixed(110, () => {
            if (s.task.phase === 'TRANSFER' && s.physicsTicks % 24 === 0) {
                sink = Math.max(sink, fingerSink());
            }
            for (const finger of s.robot.gripper.fingers) {
                if (finger.contact) {
                    farthest = Math.max(farthest, Math.min(...s.disks.filter(Boolean).map(disk =>
                        finger.body.collider.contactCollider(disk.body.collider, 0.1)?.distance ?? 0.1)));
                } else if (['LIFT', 'TRANSFER', 'ALIGN', 'LOWER', 'PLACE'].includes(s.task.phase)) {
                    lost++;
                }
            }
            return !s.task.busy && !s.solving;
        });
        const solved = physicsPlacement();
        check(farthest < 0.005 && lost === 0,
            'A finger away from the disk has contact, or one at it has none.',
            { farthest, lost });
        check(sink < 0.003,
            'The fingers sink into the disk that they carry.', sink);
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
            farthestContactMillimeters: farthest * 1000,
            fingerSinkMillimeters: sink * 1000,
            largestSlip: s.stats.largestSlip
        });

        // Reset builds the gripper open, wherever the last run left it. The
        // fingers started at the opening of the last move, and the demo failed
        // at move 6 after a Reset.
        s.resetSimulation();
        const opening = s.robot.gripper.fingers[1].body.getPosition()
            .subtract(s.robot.gripper.fingers[0].body.getPosition()).length();
        check(Math.abs(opening - s.GRIPPER_MAX_GAP - 0.06) < 1e-4,
            'Reset does not open the gripper.', opening);

        // The robot solves the puzzle with disks that lie off the axis of their
        // peg, and carries and stacks them flat. A finger stopped 5 mm before
        // such a disk, a disk turned by 40 degrees between the fingers, or it
        // sank into the disk below when the fingers let it go. The demo starts
        // right after the Reset, because that is how it failed.
        s.resetSimulation();
        [[-10, 6], [6, -10], [8, 8]].forEach((shift, size) => s.shiftDisk(
            s.disks[size], shift[0] / 1000, shift[1] / 1000));
        let tilt = 0;
        s.advanceFixed(110, () => {
            for (const disk of s.disks) {
                const q = disk.body.getRotation();
                tilt = Math.max(tilt, 2 * Math.asin(
                    Math.min(1, Math.hypot(q.x, q.z))));
            }
            return s.stats.solved > 0 || s.task.phase === 'FAILED';
        });
        const stacked = physicsPlacement();
        check(
            s.stats.moves === 7 && s.Hanoi.solved(s.towers, s.TARGET_PEG) &&
            tilt < 2 * s.DEG && stacked.axis < 0.005 && stacked.height < 0.001,
            'The robot did not solve the puzzle with disks off their axis.',
            { moves: s.stats.moves, failure: s.task.failure,
                tilt: tilt / s.DEG, stacked });
        results.push({
            test: 'Disks off their peg axis',
            tiltDegrees: tilt / s.DEG,
            placement: stacked
        });

        // A disk that falls onto the tower lands on it. With contacts that
        // start only a few millimetres before the touch it fell 38 mm into it.
        reset(3);
        const falling = s.disks[0].body;
        const top = falling.getPosition();
        falling.rigidbody.teleport({ x: top.x, y: top.y + 0.45, z: top.z });
        let overlap = 0;
        s.advanceFixed(1.6, () => {
            const near = falling.collider.contactCollider(
                s.disks[1].body.collider, 0);
            if (near) overlap = Math.max(overlap, -near.distance);
        });
        const landed = physicsPlacement();
        check(overlap < 0.003 && landed.height < 0.001,
            'A disk sank into the tower that it fell on.',
            { overlap, landed });
        results.push({
            test: 'Disk falls onto the tower',
            overlapMillimeters: overlap * 1000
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
        // Show Physics Shapes draws every Rapier collider as the wireframe of
        // a shape of its size, at its place. The shapes were drawn as
        // translucent surfaces of the size of the meshes, which did not show.
        {
            s.resetSimulation();
            s.advanceFixed(0.5);
            const Rn = s.app.Rn;
            const boundsOf = function (position, q, half) {
                const rows = [
                    [1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.z * q.w), 2 * (q.x * q.z + q.y * q.w)],
                    [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z - q.x * q.w)],
                    [2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w), 1 - 2 * (q.x * q.x + q.y * q.y)]
                ];
                const reach = rows.map(function (row) {
                    return Math.abs(row[0]) * half[0] + Math.abs(row[1]) * half[1] + Math.abs(row[2]) * half[2];
                });
                return [position.x - reach[0], position.y - reach[1], position.z - reach[2],
                    position.x + reach[0], position.y + reach[1], position.z + reach[2]];
            };
            const multiply = function (a, b) {
                return {
                    x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                    y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                    z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
                    w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z
                };
            };
            const shapes = [];
            // A body that was moved by hand takes its colliders along in the next step.
            s.world.propagateModifiedBodyPositionsToColliders();
            s.world.colliders.forEach(function (collider) {
                const position = collider.translation();
                const rotation = collider.rotation();
                // A compound shape is drawn as its parts.
                const parts = collider.shape.shapes ? collider.shape.shapes.map(function (part, index) {
                    const local = collider.shape.positions[index];
                    const offset = multiply(multiply(rotation, { x: local.x, y: local.y, z: local.z, w: 0 }),
                        { x: -rotation.x, y: -rotation.y, z: -rotation.z, w: rotation.w });
                    return {
                        shape: part,
                        position: { x: position.x + offset.x, y: position.y + offset.y, z: position.z + offset.z },
                        rotation: multiply(rotation, collider.shape.rotations[index])
                    };
                }) : [{ shape: collider.shape, position: position, rotation: rotation }];
                for (const part of parts) {
                    const half = part.shape.halfExtents
                        ? [part.shape.halfExtents.x, part.shape.halfExtents.y, part.shape.halfExtents.z]
                        : [part.shape.radius,
                            part.shape.halfHeight === undefined ? part.shape.radius : part.shape.halfHeight,
                            part.shape.radius];
                    // A part that is switched off keeps a shape of 1 mm.
                    if (!collider.isEnabled() || Math.max.apply(null, half) < 0.002) {
                        continue;
                    }
                    shapes.push({
                        handle: collider.handle,
                        bounds: boundsOf(part.position, part.rotation, half)
                    });
                }
            });
            const wireframes = function () {
                const list = [];
                for (const entity of s.app.renderPass.entities) {
                    const component = entity.getMesh && entity.getMesh();
                    const primitive = component && component.mesh && component.mesh.primitives[0];
                    const node = entity.getSceneGraph();
                    if (!primitive || primitive.primitiveMode !== Rn.PrimitiveMode.Lines || !node.isVisible) {
                        continue;
                    }
                    const box = node.worldMergedAABB;
                    list.push([box.minPoint.x, box.minPoint.y, box.minPoint.z,
                        box.maxPoint.x, box.maxPoint.y, box.maxPoint.z]);
                }
                return list;
            };
            const drawn = wireframes();
            let largest = 0;
            let worst = -1;
            for (const shape of shapes) {
                let nearest = Infinity;
                for (const bounds of drawn) {
                    nearest = Math.min(nearest, Math.max.apply(null, bounds.map(function (value, index) {
                        return Math.abs(value - shape.bounds[index]);
                    })));
                }
                if (nearest > largest) {
                    largest = nearest;
                    worst = shape.handle;
                }
            }
            const toggle = document.getElementById('shapes');
            toggle.checked = false;
            toggle.dispatchEvent(new Event('change', { bubbles: true }));
            const hidden = wireframes().length;
            toggle.checked = true;
            toggle.dispatchEvent(new Event('change', { bubbles: true }));
            // A wireframe is drawn 1 mm outside its shape.
            check(shapes.length > 0 && largest < 0.002 && hidden === 0 &&
                wireframes().length === drawn.length,
            'Show Physics Shapes does not draw the colliders.',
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
