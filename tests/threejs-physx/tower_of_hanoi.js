// Run from the three.js + PhysX Tower of Hanoi sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page.
export function runTowerOfHanoiTests() {
    const s = window.sample;
    const results = [];
    function check(condition, text, details) {
        if (!condition) {
            throw new Error(text + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function advance(seconds, inspect) {
        for (let i = 0; i < Math.round(seconds / s.TIME_STEP); i++) {
            s.world.step();
            if (inspect && inspect(i) === true) {
                return (i + 1) * s.TIME_STEP;
            }
        }
        return seconds;
    }
    function input(id, value) {
        const element = document.getElementById(id);
        element.value = value;
        element.dispatchEvent(new Event(
            element.tagName === 'SELECT' ? 'change' : 'input', { bubbles: true }));
    }
    // A fresh scene without the Auto Demo, with a puzzle of `count` disks.
    function resetForTest(count, scenarioKey) {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
        input('scenario', scenarioKey || 'normal');
        input('disks', count || 3);
    }
    // Runs until the current move, or the whole solution, has ended.
    function finish(seconds) {
        return advance(seconds, function () {
            return !s.task.busy && !s.solving;
        });
    }
    // PhysX shapes, bodies, three.js meshes and lines, and wireframes.
    function counts() {
        return s.counts();
    }
    function tilt(disk) {
        return Math.acos(Math.min(1, s.rotate(LeftHanded.Axis.Y, disk.mesh.rotationQuaternion).y)) / s.DEG;
    }
    // The disks stand on their pegs as the towers say: on the axis, at their
    // height and level.
    function towersInPhysics() {
        let worst = { axis: 0, height: 0, tilt: 0 };
        s.towers.forEach(function (peg, index) {
            peg.forEach(function (size, level) {
                const disk = s.disks[size];
                worst.axis = Math.max(worst.axis, s.axisOffset(disk, index));
                worst.height = Math.max(worst.height, Math.abs(disk.mesh.position.y - s.diskHeight(level)));
                worst.tilt = Math.max(worst.tilt, tilt(disk));
            });
        });
        return worst;
    }

    s.stopLoop();
    try {
        // The puzzle and its solver.
        {
            check(JSON.stringify(Hanoi.start(3, 0)) === '[[2,1,0],[],[]]' && Hanoi.top(Hanoi.start(3, 0), 0) === 0 &&
                Hanoi.top(Hanoi.start(3, 0), 1) === undefined && Hanoi.count(Hanoi.start(5, 1)) === 5,
                'The start of the puzzle is wrong.');
            let state = Hanoi.start(3, 0);
            check(Hanoi.legal(state, 0, 1) && !Hanoi.legal(state, 1, 0) && !Hanoi.legal(state, 0, 0) &&
                !Hanoi.legal(state, 0, 3), 'The rule for the first move is wrong.');
            state = Hanoi.move(state, 0, 2);
            check(JSON.stringify(state) === '[[2,1],[],[0]]' && !Hanoi.legal(state, 0, 2) && Hanoi.legal(state, 2, 0) &&
                Hanoi.legal(state, 0, 1), 'A larger disk may not go onto a smaller one.');
            let thrown = false;
            try {
                Hanoi.move(state, 0, 2);
            } catch (error) {
                thrown = true;
            }
            check(thrown && Hanoi.valid(state) && !Hanoi.valid([[0, 1], [], []]), 'A move against the rule was accepted.');
            // From the start the solver needs 2^n - 1 moves, all of them allowed.
            for (let number = 1; number <= 8; number++) {
                let towersNow = Hanoi.start(number, 0);
                const plan = Hanoi.solve(towersNow, 2);
                for (const step of plan) {
                    towersNow = Hanoi.move(towersNow, step[0], step[1]);
                    check(Hanoi.valid(towersNow), 'The solver put a larger disk on a smaller one.');
                }
                check(plan.length === Math.pow(2, number) - 1 && plan.length === Hanoi.minimumMoves(number) &&
                    Hanoi.solved(towersNow, 2), 'The solver does not solve the puzzle in the fewest moves.', [number, plan.length]);

            }
            // From every position of four disks the solver takes the shortest
            // way. A search over all positions gives the true distances.
            const key = JSON.stringify;
            const distance = {};
            const goal = Hanoi.start(4, 2);
            distance[key(goal)] = 0;
            const queue = [goal];
            while (queue.length) {
                const position = queue.shift();
                for (let from = 0; from < 3; from++) {
                    for (let to = 0; to < 3; to++) {
                        if (Hanoi.legal(position, from, to)) {
                            const next = Hanoi.move(position, from, to);
                            if (distance[key(next)] === undefined) {
                                distance[key(next)] = distance[key(position)] + 1;
                                queue.push(next);
                            }
                        }
                    }
                }
            }
            const positions = Object.keys(distance);
            for (const text of positions) {
                check(Hanoi.solve(JSON.parse(text), 2).length === distance[text],
                    'The solver does not take the shortest way from a position.', text);
            }
            check(positions.length === 81, 'Four disks do not have 81 positions.', positions.length);
            results.push({ test: 'Puzzle rule and solver', positionsOfFourDisks: positions.length });
        }

        // The phases of one move, without physics.
        {
            const entered = [];
            const one = new HanoiTask({ enter: function (phase) { entered.push(phase); } });
            const sensed = { ready: false, trackingLost: false, leftContact: false, rightContact: false,
                gripError: 0, slip: 0, settled: false };
            const run = function (seconds, changes) {
                Object.assign(sensed, changes);
                for (let i = 0; i < Math.round(seconds / s.TIME_STEP); i++) {
                    one.update(s.TIME_STEP, sensed);
                }
            };
            check(!one.busy && one.phase === 'IDLE', 'A new task is not idle.');
            one.begin(true);
            run(0.5, {});
            check(one.busy && one.phase === 'CLEAR', 'The task did not wait for the tool.');
            // Each motion phase ends in the tick in which the tool has arrived.
            run(s.TIME_STEP * 3, { ready: true });
            check(one.phase === 'CLOSE', 'The task did not go down to the disk.', entered);
            // Both fingers have to hold the disk before the lift.
            run(1, { ready: false, leftContact: true });
            check(one.phase === 'CLOSE', 'One finger was enough to lift.');
            run(s.TIME_STEP * 2, { rightContact: true });
            check(one.phase === 'LIFT', 'The disk was not lifted after both fingers held it.', one.phase);
            run(s.TIME_STEP * 4, { ready: true, slip: 0.002 });
            check(one.phase === 'PLACE', 'The carried disk did not reach its place.', one.phase);
            run(s.TIME_STEP, {});
            // The gripper leaves only when the disk rests on the peg.
            run(1, { ready: false, leftContact: false, rightContact: false });
            check(one.phase === 'RELEASE', 'The gripper left a disk that had not settled.', one.phase);
            run(s.TIME_STEP, { settled: true });
            check(one.phase === 'RETREAT', 'The gripper did not leave the settled disk.', one.phase);
            run(s.TIME_STEP, { ready: true });
            check(one.phase === 'DONE' && !one.busy && one.largestSlip === 0.002 &&
                entered.join() === 'CLEAR,APPROACH,DESCEND,CLOSE,LIFT,TRANSFER,ALIGN,LOWER,PLACE,RELEASE,RETREAT,DONE',
                'The phases of a move are not in order.', entered);
            // Failures: no grip, a lost disk, a tool that does not arrive.
            const failing = function (prepare, changes, seconds) {
                const other = new HanoiTask({ enter: function () {} });
                Object.assign(sensed, { ready: true, trackingLost: false, leftContact: true, rightContact: true,
                    gripError: 0, slip: 0, settled: true });
                other.begin(false);
                for (let i = 0; i < 400 && other.phase !== prepare; i++) {
                    other.update(s.TIME_STEP, sensed);
                }
                Object.assign(sensed, changes);
                for (let i = 0; i < Math.round(seconds / s.TIME_STEP); i++) {
                    other.update(s.TIME_STEP, sensed);
                }
                return other.phase + ': ' + other.failure;
            };
            check(failing('CLOSE', { rightContact: false }, HanoiTask.GRIP_TIMEOUT + 0.1) ===
                'FAILED: The fingers did not reach the disk' &&
                failing('TRANSFER', { ready: false, gripError: HanoiTask.GRIP_WINDOW + 0.01 }, 0.1) ===
                'FAILED: The disk slipped out of the gripper during the transfer' &&
                failing('LIFT', { ready: false, leftContact: false, rightContact: false }, 0.5) ===
                'FAILED: The disk slipped out of the gripper during the lift' &&
                failing('APPROACH', { ready: false }, HanoiTask.MOVE_TIMEOUT + 0.1) ===
                'FAILED: The tool did not arrive: approach' &&
                failing('DESCEND', { ready: false, trackingLost: true }, 0.1) ===
                'FAILED: The path of the tool left the workspace' &&
                failing('RELEASE', { settled: false, leftContact: false, rightContact: false }, HanoiTask.GRIP_TIMEOUT + 0.1) ===
                'FAILED: The disk did not come to rest on the target peg',
                'A failure of a move was not reported.', failing('CLOSE', { rightContact: false }, 5));
            results.push({ test: 'Phases of a move', phases: entered.length });
        }

        const map = JSON.parse(document.querySelector('script[type="importmap"]').textContent).imports;
        check(map.three.includes('three@0.187.0/') && map.physx.includes('physx-js-webidl@2.9.1/'),
            'The import map does not pin the versions.', map);
        results.push({ test: 'Pinned CDN versions', three: '0.187.0', physx: 'physx-js-webidl 2.9.1' });

        // Tool poses in closed form, and the room around pegs and disks.
        {
            let worst = 0;
            for (const x of s.PEG_X) {
                for (const height of [s.diskHeight(0) + s.GRASP_OFFSET, s.TRAVEL_HEIGHT]) {
                    for (const shift of [-0.03, 0, 0.03]) {
                        const angles = s.toolJoints(x + shift, s.TABLE.z - shift, height);
                        const pose = RobotKinematics.forward(angles);
                        worst = Math.max(worst,
                            LeftHanded.Vector3.Distance(pose.position, new LeftHanded.Vector3(x + shift, height, s.TABLE.z - shift)),
                            // The gripper points down, and its fingers slide along Z.
                            LeftHanded.Vector3.Distance(s.rotate(LeftHanded.Axis.Y, pose.rotation), new LeftHanded.Vector3(0, -1, 0)),
                            LeftHanded.Vector3.Distance(s.rotate(LeftHanded.Axis.X, pose.rotation), new LeftHanded.Vector3(0, 0, -1)));
                        check(angles.every(function (angle, index) {
                            return angle > s.JOINT_SPECS[index].min + 5 && angle < s.JOINT_SPECS[index].max - 5;
                        }), 'A tool pose is at a joint limit.', angles);
                    }
                }
            }
            let thrown = false;
            try {
                s.toolJoints(0, -3.2, s.TRAVEL_HEIGHT);
            } catch (error) {
                thrown = true;
            }
            const lowestGrip = s.diskHeight(0) + s.GRASP_OFFSET;
            check(worst < 1e-6 && thrown, 'Tool poses in closed form are wrong.', worst);
            check(
                // The pegs end below the tool when it grips the lowest disk ...
                s.TABLE.height + s.PEG.height < lowestGrip - 0.04 &&
                // ... a full tower fits on a peg ...
                s.MAX_DISKS * s.DISK.thickness < s.PEG.height &&
                // ... the fingertips stay above the disk underneath ...
                lowestGrip - s.FINGER_TIP > s.TABLE.height + 0.01 &&
                // ... a carried disk clears the pegs ...
                s.TRAVEL_HEIGHT - s.GRASP_OFFSET - s.DISK.thickness / 2 > s.TABLE.height + s.PEG.height + 0.04 &&
                // ... the gripper opens wide enough for the largest disk and closes on the smallest ...
                2 * s.diskRadius(s.MAX_DISKS - 1) + s.APPROACH_MARGIN <= s.GRIPPER_MAX_GAP &&
                s.GRIPPER_MIN_GAP < 2 * s.diskRadius(0) - 0.03 &&
                // ... and neighbouring towers do not touch.
                s.PEG_X[1] - s.PEG_X[0] > 2 * s.diskRadius(s.MAX_DISKS - 1) + 0.1,
                'The sizes of gripper, pegs and disks do not fit.');
            results.push({ test: 'Tool poses and clearances', largestPoseError: worst });
        }

        // The disks in the physics: mass, inertia, an open hole.
        {
            resetForTest(s.MAX_DISKS);
            advance(0.5);
            const report = [];
            const ray = function (from, to) {
                return s.raycast(from, to);
            };
            check(s.disks.length === s.MAX_DISKS && s.towers[0].join() === '4,3,2,1,0', 'The tower was not built.');
            for (const disk of s.disks) {
                const level = s.MAX_DISKS - 1 - disk.size;
                const expectedMass = s.DISK.density * Math.PI * (disk.radius * disk.radius - s.DISK.hole * s.DISK.hole) * s.DISK.thickness;
                // PhysX holds the moment of inertia of a ring about its axis,
                // m (R^2 + r^2) / 2, with unturned principal axes.
                const held = s.diskInertia(disk);
                const inertia = held.axis;
                const expectedInertia = expectedMass * (disk.radius * disk.radius + s.DISK.hole * s.DISK.hole) / 2;
                check(Math.abs(disk.mass - expectedMass) < 1e-9 && Math.abs(inertia / expectedInertia - 1) < 0.01 &&
                    Math.abs(disk.body.actor.getMass() - expectedMass) < 1e-5 && Math.abs(held.rotationW) > 0.999999 &&
                    Math.abs(disk.mesh.position.y - s.diskHeight(level)) < 0.001 && tilt(disk) < 0.1,
                    'A disk does not have the mass properties of a ring.', [disk.size, disk.mass, inertia, expectedInertia]);
                report.push({ radius: disk.radius, massKg: Number(disk.mass.toFixed(3)) });
            }
            // A ray down through the hole of the top disk passes all five
            // disks and ends on the table beside the peg.
            const top = s.diskHeight(s.MAX_DISKS - 1) + s.DISK.thickness / 2;
            const throughHole = ray(new LeftHanded.Vector3(s.PEG_X[0] + 0.05, 3, s.TABLE.z), new LeftHanded.Vector3(s.PEG_X[0] + 0.05, 0, s.TABLE.z));
            const onDisk = ray(new LeftHanded.Vector3(s.PEG_X[0] + 0.09, 3, s.TABLE.z), new LeftHanded.Vector3(s.PEG_X[0] + 0.09, 0, s.TABLE.z));
            const rim = ray(new LeftHanded.Vector3(s.PEG_X[0] - 1, s.diskHeight(0), s.TABLE.z), new LeftHanded.Vector3(s.PEG_X[0], s.diskHeight(0), s.TABLE.z));
            const pegTop = ray(new LeftHanded.Vector3(s.PEG_X[2], 1.2, s.TABLE.z), new LeftHanded.Vector3(s.PEG_X[2], 0, s.TABLE.z));
            const pegSide = ray(new LeftHanded.Vector3(s.PEG_X[2] - 0.5, 0.7, s.TABLE.z), new LeftHanded.Vector3(s.PEG_X[2], 0.7, s.TABLE.z));
            check(Math.abs(throughHole.y - s.TABLE.height) < 0.001 && Math.abs(onDisk.y - top) < 0.002 &&
                // The collision ring is a polygon inside the round rim.
                s.PEG_X[0] - rim.x < s.diskRadius(s.MAX_DISKS - 1) + 0.0005 &&
                s.PEG_X[0] - rim.x > s.diskRadius(s.MAX_DISKS - 1) * Math.cos(Math.PI / s.DISK.segments) - 0.0005 &&
                Math.abs(pegTop.y - (s.TABLE.height + s.PEG.height)) < 0.002 &&
                Math.abs(s.PEG_X[2] - pegSide.x - s.PEG.radius) < 0.002,
                'The shapes of disks and pegs are not as designed.',
                [throughHole.y, onDisk.y, s.PEG_X[0] - rim.x, pegTop.y, s.PEG_X[2] - pegSide.x]);
            results.push({ test: 'Disks and pegs in the physics', disks: report });
        }

        // The robot solves the puzzle.
        function solve(count, limit) {
            resetForTest(count);
            advance(0.5);
            const before = counts();
            let largestTilt = 0;
            let lowest = Infinity;
            document.getElementById('solve').click();
            check(s.solving && s.task.busy, 'Solve did not start a move.');
            const seconds = advance(limit, function (tick) {
                if (tick % 24 === 0) {
                    check(Hanoi.valid(s.towers), 'A larger disk lies on a smaller one.', s.towers);
                    for (const disk of s.disks) {
                        lowest = Math.min(lowest, disk.mesh.position.y);
                        // A disk in the gripper may swing a little; one on a peg lies flat.
                        largestTilt = Math.max(largestTilt, tilt(disk));
                    }
                }
                return !s.task.busy && !s.solving;
            });
            const rest = towersInPhysics();
            s.updateReadouts();
            const report = { disks: count, moves: s.stats.moves, seconds: seconds,
                largestPlacementErrorMeters: Math.max(...s.stats.placementErrors),
                largestSlipMeters: s.stats.largestSlip, largestToolErrorMeters: s.stats.largestToolError,
                towerOffAxisMeters: rest.axis, towerHeightErrorMeters: rest.height, largestTiltDegrees: largestTilt };
            check(s.stats.moves === Hanoi.minimumMoves(count) && s.stats.failures === 0 && s.stats.solved === 1 &&
                Hanoi.solved(s.towers, s.TARGET_PEG) && s.towers[s.TARGET_PEG].length === count &&
                document.getElementById('result').textContent.includes('Solved in ' + s.stats.moves + ' moves') &&
                report.largestPlacementErrorMeters < 0.005 && report.largestSlipMeters < 0.003 &&
                report.largestToolErrorMeters < 0.015 && rest.axis < 0.005 && rest.height < 0.002 && rest.tilt < 0.3 &&
                largestTilt < 3 && lowest > s.TABLE.height && JSON.stringify(counts()) === JSON.stringify(before),
                'The robot did not solve the puzzle as intended.', [report, s.stats.failures, s.message, lowest]);
            return report;
        }
        const three = solve(3, 120);
        check(three.seconds < 90, 'Three disks took too long.', three.seconds);
        results.push({ test: 'Three disks', result: three });
        results.push({ test: 'Five disks', result: solve(5, 420) });

        // The robot looks at a disk before it grips it: a disk that lies
        // off the axis of its peg is still put down on the axis of the next.
        {
            resetForTest(3);
            advance(0.5);
            const disk = s.disks[0];
            s.shiftDisk(disk, 0.02, -0.015);
            advance(s.TIME_STEP * 2);
            advance(0.5);
            const startOffset = s.axisOffset(disk, 0);
            document.getElementById('next').click();
            finish(30);
            check(startOffset > 0.02 && s.stats.moves === 1 && s.stats.failures === 0 && s.towers[2].join() === '0' &&
                s.stats.placementErrors[0] < 0.005 && s.axisOffset(disk, 2) < 0.005,
                'A disk that lay off its peg axis was not put down on the axis.', [startOffset, s.stats.placementErrors]);
            results.push({ test: 'Looking at the disk', offAxisBeforeMeters: startOffset, offAxisAfterMeters: s.stats.placementErrors[0] });
        }

        // Manual moves follow the rule of the puzzle; the solver continues
        // from any position.
        {
            resetForTest(3);
            advance(0.5);
            const button = function (id) { return document.getElementById(id); };
            s.updateReadouts();
            check(!button('move').disabled && !button('next').disabled && !button('solve').disabled &&
                button('from').value === '0' && button('to').value === '2', 'The manual controls are not ready.');
            // Disk 1 from A to B, by hand: not the move of the solver.
            input('to', 1);
            button('move').click();
            s.updateReadouts();
            check(s.task.busy && !s.solving && button('move').disabled && button('next').disabled,
                'Move Disk did not start the move.');
            finish(30);
            check(JSON.stringify(s.towers) === '[[2,1],[0],[]]' && s.stats.moves === 1, 'The manual move did not happen.', s.towers);
            // Disk 2 may not go onto disk 1.
            s.updateReadouts();
            check(button('move').disabled && !s.beginMove(0, 1) && !s.task.busy, 'A move against the rule was started.');
            input('from', 2);
            s.updateReadouts();
            check(button('move').disabled && !s.beginMove(2, 0), 'A move from an empty peg was started.');
            // One move of the solver, then the rest.
            const remaining = Hanoi.solve(s.towers, s.TARGET_PEG).length;
            button('next').click();
            finish(30);
            check(s.stats.moves === 2 && !s.task.busy && !s.solving && Hanoi.solve(s.towers, s.TARGET_PEG).length === remaining - 1,
                'Next Move did not make the move of the solver.', s.towers);
            button('solve').click();
            finish(150);
            s.updateReadouts();
            check(Hanoi.solved(s.towers, s.TARGET_PEG) && s.stats.moves === remaining + 1 && s.stats.failures === 0 &&
                button('solve').disabled && button('next').disabled && towersInPhysics().axis < 0.005,
                'Solve did not finish the puzzle from a position.', [s.towers, s.stats.moves, remaining]);
            // Another number of disks builds a new tower.
            input('disks', 4);
            check(s.disks.length === 4 && s.towers[0].join() === '3,2,1,0' && s.stats.moves === 0 &&
                document.getElementById('moves').textContent !== '', 'The number of disks was not changed.');
            s.updateReadouts();
            check(document.getElementById('moves').textContent === '0 of at least 15' &&
                document.getElementById('towers').textContent.startsWith('A: 4 3 2 1'), 'The readouts do not show the new tower.',
                document.getElementById('towers').textContent);
            results.push({ test: 'Manual moves', movesToSolveFromPosition: remaining });
        }

        // With a weak grip the second disk is too heavy for the friction of
        // the fingers.
        {
            resetForTest(3, 'weak-grip');
            advance(0.5);
            document.getElementById('solve').click();
            finish(60);
            s.updateReadouts();
            const dropped = s.disks[1];
            const failure = s.task.failure;
            check(s.stats.moves === 1 && s.stats.failures === 1 && s.task.phase === 'FAILED' && !s.solving &&
                s.message.includes('slipped out of the gripper') && JSON.stringify(s.towers) === '[[2,1],[],[0]]' &&
                // The disk fell back onto its peg, which caught it.
                s.axisOffset(dropped, 0) < s.DISK.hole && dropped.mesh.position.y < s.diskHeight(1) + 0.02 &&
                document.getElementById('solve').disabled && document.getElementById('move').disabled &&
                document.getElementById('result').textContent.startsWith('Failed:'),
                'A weak grip did not fail as intended.', [s.stats, s.message, s.towers, dropped.mesh.position.asArray()]);
            // Restart Puzzle builds the tower again.
            document.getElementById('restart').click();
            s.updateReadouts();
            check(s.task.phase === 'IDLE' && s.stats.moves === 0 && s.stats.failures === 1 && s.towers[0].length === 3 &&
                !document.getElementById('solve').disabled, 'Restart Puzzle did not build the tower again.');
            results.push({ test: 'Weak grip', failure: failure });
        }

        // Auto Demo: solve, show the result, start again.
        {
            s.resetSimulation();
            s.setPhysicsShapes(false);
            check(s.autoDemo && s.diskCount === s.DEFAULTS.disks && document.getElementById('disks').disabled &&
                document.getElementById('move').disabled, 'Auto Demo does not start with its own puzzle.');
            const first = counts();
            const solvedAt = advance(120, function () { return s.stats.solved === 1; });
            check(solvedAt < 90 && s.stats.moves === 7 && Hanoi.solved(s.towers, s.TARGET_PEG), 'Auto Demo did not solve the puzzle.', solvedAt);
            const restartAt = solvedAt + advance(10, function () { return s.stats.moves === 0 && s.task.busy; });
            check(Math.abs(restartAt - solvedAt - s.DEMO_HOLD_SECONDS) < 0.05 && s.towers[0].length === 3 && s.stats.solved === 1 &&
                JSON.stringify(counts()) === JSON.stringify(first), 'Auto Demo did not start again.', [solvedAt, restartAt]);
            // Without the demo the running move ends, and nothing follows it.
            advance(3);
            document.getElementById('demo').click();
            check(!s.autoDemo && s.task.busy && !s.solving, 'Turning Auto Demo off did not stop the solver.');
            finish(20);
            advance(1);
            s.updateReadouts();
            check(!s.task.busy && s.stats.moves === 1 && !document.getElementById('solve').disabled,
                'The move in progress did not end after Auto Demo was turned off.');
            results.push({ test: 'Auto Demo loop', solvedAfterSeconds: solvedAt, nextLoopAfterSeconds: restartAt });
        }

        // The result does not depend on the render frame rate.
        {
            const runs = [];
            for (const fps of [30, 60, 144]) {
                s.resetSimulation();
                s.setPhysicsShapes(false);
                for (let frame = 0; frame < fps * 40; frame++) {
                    s.advanceFrame(1000 / fps);
                }
                runs.push([s.physicsTicks, s.stats.moves].concat(s.stats.placementErrors,
                    s.robot.tool.position.asArray(), s.disks[0].mesh.position.asArray(), s.disks[2].mesh.position.asArray()));
            }
            const frameError = Math.max(...runs.map(function (run) {
                return run.length === runs[0].length ? Math.max(...run.map(function (value, index) {
                    return Math.abs(value - runs[0][index]);
                })) : Infinity;
            }));
            check(frameError < 1e-6 && runs[0][1] >= 3, 'Physics depends on the render frame rate.', runs);
            results.push({ test: '30 / 60 / 144 FPS', maxDifference: frameError });
        }

        // Pause, single step and resume.
        {
            s.resetSimulation();
            advance(2);
            document.getElementById('pause').click();
            const before = s.physicsTicks;
            const height = s.robot.tool.position.y;
            s.advanceFrame(100);
            check(s.paused && s.physicsTicks === before, 'Paused physics advanced.');
            document.getElementById('step').click();
            check(s.paused && s.physicsTicks === before + 1 && s.robot.tool.position.y !== height,
                'Step did not advance one tick.');
            document.getElementById('pause').click();
            check(!s.paused && s.world.enabled, 'Resume did not restore physics.');
            results.push({ test: 'Pause, step and resume', passed: true });
        }

        // Ten simulated minutes of Auto Demo.
        {
            s.resetSimulation();
            s.setPhysicsShapes(false);
            const start = JSON.stringify(counts());
            let worstPlacement = 0;
            let worstTool = 0;
            let worstSlip = 0;
            advance(600, function (tick) {
                if (tick % 240 === 0) {
                    check(Number.isFinite(s.robot.tool.position.length()) && s.disks.every(function (disk) {
                        return Number.isFinite(disk.mesh.position.length()) && disk.mesh.position.y > s.TABLE.height;
                    }), 'A disk left the table.');
                    check(JSON.stringify(counts()) === start, 'Auto Demo leaked objects.', [start, counts()]);
                    worstPlacement = Math.max(worstPlacement, ...s.stats.placementErrors);
                    worstTool = Math.max(worstTool, s.stats.largestToolError);
                    worstSlip = Math.max(worstSlip, s.stats.largestSlip);
                }
            });
            check(s.stats.solved >= 7 && s.stats.failures === 0 && worstPlacement < 0.005 && worstTool < 0.015 && worstSlip < 0.003,
                'Auto Demo did not run for ten minutes as intended.', [s.stats.solved, s.stats.failures, worstPlacement, worstTool, worstSlip]);
            results.push({ test: 'Ten simulated minutes', solved: s.stats.solved, failures: s.stats.failures,
                largestPlacementErrorMeters: worstPlacement, largestToolErrorMeters: worstTool, largestSlipMeters: worstSlip });
        }

        // Twenty resets.
        {
            let state = null;
            for (let i = 0; i < 20; i++) {
                s.resetSimulation();
                advance(2);
                const now = JSON.stringify(counts());
                state = state || now;
                check(state === now, 'Reset leaked objects.', [i, state, now]);
            }
            s.resetSimulation();
            check(s.autoDemo && !s.paused && s.physicsTicks === 0 && s.diskCount === s.DEFAULTS.disks && s.scenario === s.DEFAULTS.scenario &&
                s.shapesVisible && s.stats.moves === 0 && s.stats.solved === 0 && s.stats.failures === 0 &&
                s.towers[0].join() === '2,1,0' && s.task.phase === 'IDLE' &&
                document.getElementById('demo').checked && document.getElementById('shapes').checked &&
                document.getElementById('disks').value === String(s.DEFAULTS.disks) &&
                document.getElementById('scenario').value === s.DEFAULTS.scenario &&
                Math.abs(s.world.gravity() + s.GRAVITY) < 1e-6,
                'Reset did not restore the initial state.');
            results.push({ test: 'Twenty resets', counts: JSON.parse(state) });
        }
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
