// Run from the Tower of Hanoi sample's browser console; no test framework or build is required.
export function runTowerOfHanoiTests() {
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function advance(seconds, inspect) {
        for (let i = 0; i < Math.round(seconds / TIME_STEP); i++) {
            scene._advancePhysicsEngineStep(TIME_STEP * 1000);
            if (inspect && inspect(i) === true) {
                return (i + 1) * TIME_STEP;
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
        resetSimulation();
        setDemo(false);
        setPhysicsShapes(false);
        input('scenario', scenarioKey || 'normal');
        input('disks', count || 3);
    }
    // Runs until the current move, or the whole solution, has ended.
    function finish(seconds) {
        return advance(seconds, function () {
            return !task.busy && !solving;
        });
    }
    // Havok counts the bodies, shapes and constraints that it has allocated.
    function counts() {
        return [scene.meshes.length, scene.materials.length, scene.textures.length, scene.transformNodes.length,
            scene.getPhysicsEngine().getBodies().length].concat(havok.HP_GetStatistics()[1]);
    }
    function tilt(disk) {
        return Math.acos(Math.min(1, rotate(BABYLON.Axis.Y, disk.mesh.rotationQuaternion).y)) / DEG;
    }
    // The disks stand on their pegs as the towers say: on the axis, at their
    // height and level.
    function towersInPhysics() {
        let worst = { axis: 0, height: 0, tilt: 0 };
        towers.forEach(function (peg, index) {
            peg.forEach(function (size, level) {
                const disk = disks[size];
                worst.axis = Math.max(worst.axis, axisOffset(disk, index));
                worst.height = Math.max(worst.height, Math.abs(disk.mesh.position.y - diskHeight(level)));
                worst.tilt = Math.max(worst.tilt, tilt(disk));
            });
        });
        return worst;
    }

    engine.stopRenderLoop();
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
            for (let disks = 1; disks <= 8; disks++) {
                let towersNow = Hanoi.start(disks, 0);
                const plan = Hanoi.solve(towersNow, 2);
                for (const step of plan) {
                    towersNow = Hanoi.move(towersNow, step[0], step[1]);
                    check(Hanoi.valid(towersNow), 'The solver put a larger disk on a smaller one.');
                }
                check(plan.length === Math.pow(2, disks) - 1 && plan.length === Hanoi.minimumMoves(disks) &&
                    Hanoi.solved(towersNow, 2), 'The solver does not solve the puzzle in the fewest moves.', [disks, plan.length]);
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
                for (let i = 0; i < Math.round(seconds / TIME_STEP); i++) {
                    one.update(TIME_STEP, sensed);
                }
            };
            check(!one.busy && one.phase === 'IDLE', 'A new task is not idle.');
            one.begin(true);
            run(0.5, {});
            check(one.busy && one.phase === 'CLEAR', 'The task did not wait for the tool.');
            // Each motion phase ends in the tick in which the tool has arrived.
            run(TIME_STEP * 3, { ready: true });
            check(one.phase === 'CLOSE', 'The task did not go down to the disk.', entered);
            // Both fingers have to hold the disk before the lift.
            run(1, { ready: false, leftContact: true });
            check(one.phase === 'CLOSE', 'One finger was enough to lift.');
            run(TIME_STEP * 2, { rightContact: true });
            check(one.phase === 'LIFT', 'The disk was not lifted after both fingers held it.', one.phase);
            run(TIME_STEP * 4, { ready: true, slip: 0.002 });
            check(one.phase === 'PLACE', 'The carried disk did not reach its place.', one.phase);
            run(TIME_STEP, {});
            // The gripper leaves only when the disk rests on the peg.
            run(1, { ready: false, leftContact: false, rightContact: false });
            check(one.phase === 'RELEASE', 'The gripper left a disk that had not settled.', one.phase);
            run(TIME_STEP, { settled: true });
            check(one.phase === 'RETREAT', 'The gripper did not leave the settled disk.', one.phase);
            run(TIME_STEP, { ready: true });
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
                    other.update(TIME_STEP, sensed);
                }
                Object.assign(sensed, changes);
                for (let i = 0; i < Math.round(seconds / TIME_STEP); i++) {
                    other.update(TIME_STEP, sensed);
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

        const loadedBabylonUrl = Array.from(document.scripts)
            .map(function (script) { return script.src; })
            .find(function (source) { return source.includes('/npm/babylonjs@'); });
        const loadedHavokUrl = Array.from(document.scripts)
            .map(function (script) { return script.src; })
            .find(function (source) { return source.includes('/npm/@babylonjs/havok@'); });
        check(loadedBabylonUrl.includes('@' + RoboticsCdn.babylonVersion + '/') &&
            loadedHavokUrl.includes('havok@' + RoboticsCdn.havokVersion + '/') &&
            RoboticsCdn.shaderFile('glslang/glslang.js').includes(
                'Babylon.js@' + RoboticsCdn.babylonVersion + '/'),
            'CDN asset URLs were not derived from the loaded scripts.');
        results.push({ test: 'Derived CDN asset URLs', babylon: RoboticsCdn.babylonVersion,
            havok: RoboticsCdn.havokVersion });

        // Tool poses in closed form, and the room around pegs and disks.
        {
            let worst = 0;
            for (const x of PEG_X) {
                for (const height of [diskHeight(0) + GRASP_OFFSET, TRAVEL_HEIGHT]) {
                    for (const shift of [-0.03, 0, 0.03]) {
                        const angles = toolJoints(x + shift, TABLE.z - shift, height);
                        const pose = RobotKinematics.forward(angles);
                        worst = Math.max(worst,
                            BABYLON.Vector3.Distance(pose.position, new BABYLON.Vector3(x + shift, height, TABLE.z - shift)),
                            // The gripper points down, and its fingers slide along Z.
                            BABYLON.Vector3.Distance(rotate(BABYLON.Axis.Y, pose.rotation), new BABYLON.Vector3(0, -1, 0)),
                            BABYLON.Vector3.Distance(rotate(BABYLON.Axis.X, pose.rotation), new BABYLON.Vector3(0, 0, -1)));
                        check(angles.every(function (angle, index) {
                            return angle > JOINT_SPECS[index].min + 5 && angle < JOINT_SPECS[index].max - 5;
                        }), 'A tool pose is at a joint limit.', angles);
                    }
                }
            }
            let thrown = false;
            try {
                toolJoints(0, -3.2, TRAVEL_HEIGHT);
            } catch (error) {
                thrown = true;
            }
            const lowestGrip = diskHeight(0) + GRASP_OFFSET;
            check(worst < 1e-6 && thrown, 'Tool poses in closed form are wrong.', worst);
            check(
                // The pegs end below the tool when it grips the lowest disk ...
                TABLE.height + PEG.height < lowestGrip - 0.04 &&
                // ... a full tower fits on a peg ...
                MAX_DISKS * DISK.thickness < PEG.height &&
                // ... the fingertips stay above the disk underneath ...
                lowestGrip - FINGER_TIP > TABLE.height + 0.01 &&
                // ... a carried disk clears the pegs ...
                TRAVEL_HEIGHT - GRASP_OFFSET - DISK.thickness / 2 > TABLE.height + PEG.height + 0.04 &&
                // ... the gripper opens wide enough for the largest disk and closes on the smallest ...
                2 * diskRadius(MAX_DISKS - 1) + APPROACH_MARGIN <= GRIPPER_MAX_GAP &&
                GRIPPER_MIN_GAP < 2 * diskRadius(0) - 0.03 &&
                // ... and neighbouring towers do not touch.
                PEG_X[1] - PEG_X[0] > 2 * diskRadius(MAX_DISKS - 1) + 0.1,
                'The sizes of gripper, pegs and disks do not fit.');
            results.push({ test: 'Tool poses and clearances', largestPoseError: worst });
        }

        // The disks in the physics: mass, inertia, an open hole.
        {
            resetForTest(MAX_DISKS);
            advance(0.5);
            const report = [];
            const ray = function (from, to) {
                const hit = new BABYLON.PhysicsRaycastResult();
                scene.getPhysicsEngine().raycastToRef(from, to, hit);
                return hit.hasHit ? hit.hitPointWorld : null;
            };
            check(disks.length === MAX_DISKS && towers[0].join() === '4,3,2,1,0', 'The tower was not built.');
            for (const disk of disks) {
                const level = MAX_DISKS - 1 - disk.size;
                const expectedMass = DISK.density * Math.PI * (disk.radius * disk.radius - DISK.hole * DISK.hole) * DISK.thickness;
                // An angular impulse about the axis of a ring turns it at
                // impulse / (m (R^2 + r^2) / 2).
                const before = disk.body.getAngularVelocity().clone();
                disk.body.setAngularVelocity(BABYLON.Vector3.Zero());
                disk.body.applyAngularImpulse(new BABYLON.Vector3(0, 0.01, 0));
                const inertia = 0.01 / disk.body.getAngularVelocity().y;
                disk.body.setAngularVelocity(before);
                const expectedInertia = expectedMass * (disk.radius * disk.radius + DISK.hole * DISK.hole) / 2;
                check(Math.abs(disk.mass - expectedMass) < 1e-9 && Math.abs(inertia / expectedInertia - 1) < 0.01 &&
                    Math.abs(disk.mesh.position.y - diskHeight(level)) < 0.001 && tilt(disk) < 0.1,
                    'A disk does not have the mass properties of a ring.', [disk.size, disk.mass, inertia, expectedInertia]);
                report.push({ radius: disk.radius, massKg: Number(disk.mass.toFixed(3)) });
            }
            // A ray down through the hole of the top disk passes all five
            // disks and ends on the table beside the peg.
            const top = diskHeight(MAX_DISKS - 1) + DISK.thickness / 2;
            const throughHole = ray(new BABYLON.Vector3(PEG_X[0] + 0.05, 3, TABLE.z), new BABYLON.Vector3(PEG_X[0] + 0.05, 0, TABLE.z));
            const onDisk = ray(new BABYLON.Vector3(PEG_X[0] + 0.09, 3, TABLE.z), new BABYLON.Vector3(PEG_X[0] + 0.09, 0, TABLE.z));
            const rim = ray(new BABYLON.Vector3(PEG_X[0] - 1, diskHeight(0), TABLE.z), new BABYLON.Vector3(PEG_X[0], diskHeight(0), TABLE.z));
            const pegTop = ray(new BABYLON.Vector3(PEG_X[2], 1.2, TABLE.z), new BABYLON.Vector3(PEG_X[2], 0, TABLE.z));
            const pegSide = ray(new BABYLON.Vector3(PEG_X[2] - 0.5, 0.7, TABLE.z), new BABYLON.Vector3(PEG_X[2], 0.7, TABLE.z));
            check(Math.abs(throughHole.y - TABLE.height) < 0.001 && Math.abs(onDisk.y - top) < 0.002 &&
                // The collision ring is a polygon inside the round rim.
                PEG_X[0] - rim.x < diskRadius(MAX_DISKS - 1) + 0.0005 &&
                PEG_X[0] - rim.x > diskRadius(MAX_DISKS - 1) * Math.cos(Math.PI / DISK.segments) - 0.0005 &&
                Math.abs(pegTop.y - (TABLE.height + PEG.height)) < 0.002 &&
                Math.abs(PEG_X[2] - pegSide.x - PEG.radius) < 0.002,
                'The shapes of disks and pegs are not as designed.',
                [throughHole.y, onDisk.y, PEG_X[0] - rim.x, pegTop.y, PEG_X[2] - pegSide.x]);
            // The top of the collision ring is flat where two of its boxes
            // meet: a point 20 mm above it is 20 mm away, on a box and at
            // the joint. Havok box shapes have edges rounded with a radius
            // of 15 mm, which leaves grooves of some millimetres there.
            const plugin = scene.getPhysicsEngine().getPhysicsPlugin();
            const smallest = disks[0];
            let surfaceError = 0;
            for (const part of [0, 0.5, 1]) {
                const turn = part * Math.PI / DISK.segments;
                const near = new BABYLON.ProximityCastResult();
                plugin.pointProximity({
                    position: smallest.mesh.position.add(new BABYLON.Vector3(
                        0.10 * Math.cos(turn), DISK.thickness / 2 + 0.02, 0.10 * Math.sin(turn))),
                    maxDistance: 0.1,
                    collisionFilter: { membership: GROUP.disk, collideWith: GROUP.disk },
                    shouldHitTriggers: false
                }, near);
                check(near.hasHit, 'No collision shape was found under a point above the top disk.');
                surfaceError = Math.max(surfaceError, Math.abs(near.hitDistance - 0.02));
            }
            // The physics viewer draws the ring at its size.
            const drawn = smallest.body.getGeometry().positions;
            let drawnRadius = 0;
            let drawnHalfHeight = 0;
            for (let index = 0; index < drawn.length; index += 3) {
                drawnRadius = Math.max(drawnRadius, Math.hypot(drawn[index], drawn[index + 2]));
                drawnHalfHeight = Math.max(drawnHalfHeight, Math.abs(drawn[index + 1]));
            }
            check(surfaceError < 0.0005 && smallest.radius - drawnRadius < 0.001 &&
                DISK.thickness / 2 - drawnHalfHeight < 0.001,
                'The collision ring of a disk is rounded or drawn too small.',
                [surfaceError, drawnRadius, drawnHalfHeight]);
            // So it does every other body: arm, gripper, table, pegs and
            // floor. A Havok box shape is drawn 15 mm smaller on every side,
            // which is half the width of a finger.
            let smallestDrawnRatio = 1;
            let bodiesDrawn = 0;
            for (const mesh of scene.meshes) {
                if (!mesh.physicsBody) {
                    continue;
                }
                const points = mesh.physicsBody.getGeometry().positions;
                const box = mesh.getBoundingInfo().boundingBox;
                ['x', 'y', 'z'].forEach(function (axis, offset) {
                    let low = Infinity;
                    let high = -Infinity;
                    for (let index = offset; index < points.length; index += 3) {
                        low = Math.min(low, points[index]);
                        high = Math.max(high, points[index]);
                    }
                    const ratio = (high - low) / (box.maximum[axis] - box.minimum[axis]);
                    check(ratio > 0.95 && ratio < 1.001, 'The physics viewer does not draw a body at the size of its mesh.',
                        [mesh.name, axis, ratio]);
                    smallestDrawnRatio = Math.min(smallestDrawnRatio, ratio);
                });
                bodiesDrawn++;
            }
            check(bodiesDrawn === 16 + MAX_DISKS, 'Not every body has a physics shape to draw.', bodiesDrawn);
            results.push({
                test: 'Disks and pegs in the physics', disks: report,
                largestSurfaceErrorMeters: surfaceError, drawnRadiusMeters: drawnRadius, drawnHalfHeightMeters: drawnHalfHeight,
                bodiesDrawn: bodiesDrawn, smallestDrawnRatio: smallestDrawnRatio
            });
        }

        // The robot solves the puzzle.
        function solve(count, limit) {
            resetForTest(count);
            advance(0.5);
            const before = counts();
            let largestTilt = 0;
            let lowest = Infinity;
            document.getElementById('solve').click();
            check(solving && task.busy, 'Solve did not start a move.');
            const seconds = advance(limit, function (tick) {
                if (tick % 24 === 0) {
                    check(Hanoi.valid(towers), 'A larger disk lies on a smaller one.', towers);
                    for (const disk of disks) {
                        lowest = Math.min(lowest, disk.mesh.position.y);
                        // A disk in the gripper may swing a little; one on a peg lies flat.
                        largestTilt = Math.max(largestTilt, tilt(disk));
                    }
                }
                return !task.busy && !solving;
            });
            const rest = towersInPhysics();
            updateReadouts();
            const report = { disks: count, moves: stats.moves, seconds: seconds,
                largestPlacementErrorMeters: Math.max(...stats.placementErrors),
                largestSlipMeters: stats.largestSlip, largestToolErrorMeters: stats.largestToolError,
                towerOffAxisMeters: rest.axis, towerHeightErrorMeters: rest.height, largestTiltDegrees: largestTilt };
            check(stats.moves === Hanoi.minimumMoves(count) && stats.failures === 0 && stats.solved === 1 &&
                Hanoi.solved(towers, TARGET_PEG) && towers[TARGET_PEG].length === count &&
                document.getElementById('result').textContent.includes('Solved in ' + stats.moves + ' moves') &&
                report.largestPlacementErrorMeters < 0.005 && report.largestSlipMeters < 0.003 &&
                report.largestToolErrorMeters < 0.015 && rest.axis < 0.005 && rest.height < 0.002 && rest.tilt < 0.3 &&
                largestTilt < 3 && lowest > TABLE.height && JSON.stringify(counts()) === JSON.stringify(before),
                'The robot did not solve the puzzle as intended.', [report, stats.failures, message, lowest]);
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
            const disk = disks[0];
            disk.body.disablePreStep = false;
            disk.mesh.position.x += 0.02;
            disk.mesh.position.z -= 0.015;
            advance(TIME_STEP * 2);
            disk.body.disablePreStep = true;
            advance(0.5);
            const startOffset = axisOffset(disk, 0);
            document.getElementById('next').click();
            finish(30);
            check(startOffset > 0.02 && stats.moves === 1 && stats.failures === 0 && towers[2].join() === '0' &&
                stats.placementErrors[0] < 0.005 && axisOffset(disk, 2) < 0.005,
                'A disk that lay off its peg axis was not put down on the axis.', [startOffset, stats.placementErrors]);
            results.push({ test: 'Looking at the disk', offAxisBeforeMeters: startOffset, offAxisAfterMeters: stats.placementErrors[0] });
        }

        // Manual moves follow the rule of the puzzle; the solver continues
        // from any position.
        {
            resetForTest(3);
            advance(0.5);
            const button = function (id) { return document.getElementById(id); };
            updateReadouts();
            check(!button('move').disabled && !button('next').disabled && !button('solve').disabled &&
                button('from').value === '0' && button('to').value === '2', 'The manual controls are not ready.');
            // Disk 1 from A to B, by hand: not the move of the solver.
            input('to', 1);
            button('move').click();
            updateReadouts();
            check(task.busy && !solving && button('move').disabled && button('next').disabled,
                'Move Disk did not start the move.');
            finish(30);
            check(JSON.stringify(towers) === '[[2,1],[0],[]]' && stats.moves === 1, 'The manual move did not happen.', towers);
            // Disk 2 may not go onto disk 1.
            updateReadouts();
            check(button('move').disabled && !beginMove(0, 1) && !task.busy, 'A move against the rule was started.');
            input('from', 2);
            updateReadouts();
            check(button('move').disabled && !beginMove(2, 0), 'A move from an empty peg was started.');
            // One move of the solver, then the rest.
            const remaining = Hanoi.solve(towers, TARGET_PEG).length;
            button('next').click();
            finish(30);
            check(stats.moves === 2 && !task.busy && !solving && Hanoi.solve(towers, TARGET_PEG).length === remaining - 1,
                'Next Move did not make the move of the solver.', towers);
            button('solve').click();
            finish(150);
            updateReadouts();
            check(Hanoi.solved(towers, TARGET_PEG) && stats.moves === remaining + 1 && stats.failures === 0 &&
                button('solve').disabled && button('next').disabled && towersInPhysics().axis < 0.005,
                'Solve did not finish the puzzle from a position.', [towers, stats.moves, remaining]);
            // Another number of disks builds a new tower.
            input('disks', 4);
            check(disks.length === 4 && towers[0].join() === '3,2,1,0' && stats.moves === 0 &&
                document.getElementById('moves').textContent !== '', 'The number of disks was not changed.');
            updateReadouts();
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
            updateReadouts();
            const dropped = disks[1];
            const failure = task.failure;
            check(stats.moves === 1 && stats.failures === 1 && task.phase === 'FAILED' && !solving &&
                message.includes('slipped out of the gripper') && JSON.stringify(towers) === '[[2,1],[],[0]]' &&
                // The disk fell back onto its peg, which caught it.
                axisOffset(dropped, 0) < DISK.hole && dropped.mesh.position.y < diskHeight(1) + 0.02 &&
                document.getElementById('solve').disabled && document.getElementById('move').disabled &&
                document.getElementById('result').textContent.startsWith('Failed:'),
                'A weak grip did not fail as intended.', [stats, message, towers, dropped.mesh.position.asArray()]);
            // Restart Puzzle builds the tower again.
            document.getElementById('restart').click();
            updateReadouts();
            check(task.phase === 'IDLE' && stats.moves === 0 && stats.failures === 1 && towers[0].length === 3 &&
                !document.getElementById('solve').disabled, 'Restart Puzzle did not build the tower again.');
            results.push({ test: 'Weak grip', failure: failure });
        }

        // Auto Demo: solve, show the result, start again.
        {
            resetSimulation();
            setPhysicsShapes(false);
            check(autoDemo && diskCount === DEFAULTS.disks && document.getElementById('disks').disabled &&
                document.getElementById('move').disabled, 'Auto Demo does not start with its own puzzle.');
            const first = counts();
            const solvedAt = advance(120, function () { return stats.solved === 1; });
            check(solvedAt < 90 && stats.moves === 7 && Hanoi.solved(towers, TARGET_PEG), 'Auto Demo did not solve the puzzle.', solvedAt);
            const restartAt = solvedAt + advance(10, function () { return stats.moves === 0 && task.busy; });
            check(Math.abs(restartAt - solvedAt - DEMO_HOLD_SECONDS) < 0.05 && towers[0].length === 3 && stats.solved === 1 &&
                JSON.stringify(counts()) === JSON.stringify(first), 'Auto Demo did not start again.', [solvedAt, restartAt]);
            // Without the demo the running move ends, and nothing follows it.
            advance(3);
            document.getElementById('demo').click();
            check(!autoDemo && task.busy && !solving, 'Turning Auto Demo off did not stop the solver.');
            finish(20);
            advance(1);
            updateReadouts();
            check(!task.busy && stats.moves === 1 && !document.getElementById('solve').disabled,
                'The move in progress did not end after Auto Demo was turned off.');
            results.push({ test: 'Auto Demo loop', solvedAfterSeconds: solvedAt, nextLoopAfterSeconds: restartAt });
        }

        // The result does not depend on the render frame rate.
        {
            const runs = [];
            for (const fps of [30, 60, 144]) {
                resetSimulation();
                setPhysicsShapes(false);
                for (let frame = 0; frame < fps * 40; frame++) {
                    scene._advancePhysicsEngineStep(1000 / fps);
                }
                runs.push([physicsTicks, stats.moves].concat(stats.placementErrors,
                    robot.tool.position.asArray(), disks[0].mesh.position.asArray(), disks[2].mesh.position.asArray()));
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
            resetSimulation();
            advance(2);
            document.getElementById('pause').click();
            const before = physicsTicks;
            const height = robot.tool.position.y;
            scene.render();
            check(paused && physicsTicks === before, 'Paused physics advanced.');
            document.getElementById('step').click();
            check(paused && physicsTicks === before + 1 && robot.tool.position.y !== height,
                'Step did not advance one tick.');
            document.getElementById('pause').click();
            check(!paused && scene.physicsEnabled, 'Resume did not restore physics.');
            results.push({ test: 'Pause, step and resume', passed: true });
        }

        // Ten simulated minutes of Auto Demo.
        {
            resetSimulation();
            setPhysicsShapes(false);
            const start = JSON.stringify(counts());
            let worstPlacement = 0;
            let worstTool = 0;
            let worstSlip = 0;
            advance(600, function (tick) {
                if (tick % 240 === 0) {
                    check(Number.isFinite(robot.tool.position.length()) && disks.every(function (disk) {
                        return Number.isFinite(disk.mesh.position.length()) && disk.mesh.position.y > TABLE.height;
                    }), 'A disk left the table.');
                    check(JSON.stringify(counts()) === start, 'Auto Demo leaked objects.', [start, counts()]);
                    worstPlacement = Math.max(worstPlacement, ...stats.placementErrors);
                    worstTool = Math.max(worstTool, stats.largestToolError);
                    worstSlip = Math.max(worstSlip, stats.largestSlip);
                }
            });
            check(stats.solved >= 7 && stats.failures === 0 && worstPlacement < 0.005 && worstTool < 0.015 && worstSlip < 0.003,
                'Auto Demo did not run for ten minutes as intended.', [stats.solved, stats.failures, worstPlacement, worstTool, worstSlip]);
            results.push({ test: 'Ten simulated minutes', solved: stats.solved, failures: stats.failures,
                largestPlacementErrorMeters: worstPlacement, largestToolErrorMeters: worstTool, largestSlipMeters: worstSlip });
        }

        // Twenty resets.
        {
            let state = null;
            for (let i = 0; i < 20; i++) {
                resetSimulation();
                advance(2);
                const now = JSON.stringify(counts().concat(physicsViewer._numBodies));
                state = state || now;
                check(state === now, 'Reset leaked objects.', [i, state, now]);
            }
            resetSimulation();
            check(autoDemo && !paused && physicsTicks === 0 && diskCount === DEFAULTS.disks && scenario === DEFAULTS.scenario &&
                shapesVisible && stats.moves === 0 && stats.solved === 0 && stats.failures === 0 &&
                towers[0].join() === '2,1,0' && task.phase === 'IDLE' &&
                document.getElementById('demo').checked && document.getElementById('shapes').checked &&
                document.getElementById('disks').value === String(DEFAULTS.disks) &&
                document.getElementById('scenario').value === DEFAULTS.scenario &&
                scene.getPhysicsEngine().gravity.y === -GRAVITY,
                'Reset did not restore the initial state.');
            results.push({ test: 'Twenty resets', counts: JSON.parse(state) });
        }
        console.table(results);
        return results;
    } finally {
        resetSimulation();
        engine.runRenderLoop(function () { scene.render(); });
    }
}
