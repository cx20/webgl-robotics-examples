// Run from the Cube Solver Hand sample's browser console; no test framework or build is required.
export function runCubeSolverHandTests() {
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
    // A fresh scene without the Auto Demo, with a cube of the given scramble.
    function resetForTest(scramble, scenarioKey) {
        resetSimulation();
        setDemo(false);
        setPhysicsShapes(false);
        input('scenario', scenarioKey || 'normal');
        input('scramble', scramble || '0');
        advance(0.5);
    }
    // Runs until the current move, or the whole solution, has ended.
    function finish(seconds) {
        return advance(seconds, function () {
            return !task.busy && !solving;
        });
    }
    // One move by the hand. Returns the simulated seconds that it took.
    function turn(move) {
        check(beginMove(move), 'A move could not start.', CubeSolver.format([move]));
        return finish(40);
    }
    // Havok counts the bodies, shapes and constraints that it has allocated.
    function counts() {
        return [scene.meshes.length, scene.materials.length, scene.textures.length, scene.transformNodes.length,
            scene.getPhysicsEngine().getBodies().length].concat(havok.HP_GetStatistics()[1]);
    }
    // The pieces stand in the world where the state of the puzzle says: the
    // largest distance (m) and angle (deg) of a piece from its place.
    function piecesInPhysics() {
        const pose = cubePose();
        let distance = 0;
        let angle = 0;
        for (const piece of cube.pieces) {
            piece.mesh.computeWorldMatrix(true);
            const place = pose.position.add(rotate(
                new BABYLON.Vector3(piece.position[0], piece.position[1], piece.position[2]).scale(CUBE.piece),
                pose.rotation));
            distance = Math.max(distance, BABYLON.Vector3.Distance(place, piece.mesh.getAbsolutePosition()));
            angle = Math.max(angle, angleBetween(pose.rotation.multiply(rotations.quaternion(piece.matrix)),
                piece.mesh.absoluteRotationQuaternion));
        }
        return { distance: distance, angle: angle };
    }
    function cubeOffset() {
        const position = cubePose().position;
        return Math.hypot(position.x, position.z);
    }
    engine.stopRenderLoop();
    const normalGrip = SCENARIOS[0].gripForce;
    try {
        // The puzzle and its solver, without the hand.
        {
            const C = CubeSolver;
            const state = function (text) { return C.moves(C.solved(), C.parse(text)); };
            // The moves are those of the usual notation: the corner and edge
            // tables of U, R and F as H. Kociemba gives them.
            const u = state('U');
            const r = state('R');
            const f = state('F');
            check(u.cp.join() === '3,0,1,2,4,5,6,7' && u.ep.join() === '3,0,1,2,4,5,6,7,8,9,10,11' &&
                u.co.join() === '0,0,0,0,0,0,0,0' && u.eo.join() === '0,0,0,0,0,0,0,0,0,0,0,0' &&
                r.cp.join() === '4,1,2,0,7,5,6,3' && r.co.join() === '2,0,0,1,1,0,0,2' &&
                r.ep.join() === '8,1,2,3,11,5,6,7,4,9,10,0' && r.eo.join() === '0,0,0,0,0,0,0,0,0,0,0,0' &&
                f.cp.join() === '1,5,2,3,0,4,6,7' && f.co.join() === '1,2,0,0,2,1,0,0' &&
                f.ep.join() === '0,9,2,3,4,8,6,7,1,5,10,11' && f.eo.join() === '0,1,0,0,0,1,0,0,1,1,0,0',
            'The moves U, R and F are not those of the usual notation.', [u, r, f]);
            for (const face of C.FACES) {
                check(C.isSolved(state([face, face, face, face].join(' '))) && C.isSolved(state(face + ' ' + face + '\'')) &&
                    C.equal(state(face + '2'), state(face + ' ' + face)), 'A face does not turn in quarter turns.', face);
            }
            check(C.isSolved(state(Array(6).fill('R U R\' U\'').join(' '))) &&
                !C.isSolved(state(Array(5).fill('R U R\' U\'').join(' '))), 'R U R\' U\' does not have the order 6.');
            const swapped = C.solved();
            swapped.cp = [1, 0, 2, 3, 4, 5, 6, 7];
            const twisted = C.solved();
            twisted.co[0] = 1;
            const flipped = C.solved();
            flipped.eo[0] = 1;
            check(C.solve(swapped) === null && C.solve(twisted) === null && C.solve(flipped) === null &&
                C.solve(C.solved()).length === 0, 'The solver accepted a state that the puzzle cannot reach.');
            // Pieces and states agree.
            const next = C.random(7);
            const pieces = C.solvedPieces();
            const list = C.scramble(60, next);
            for (const index of list) {
                C.turnPieces(pieces, Math.floor(index / 3), index % 3 + 1);
            }
            check(C.equal(C.fromPieces(pieces), C.moves(C.solved(), list)) &&
                C.isSolved(C.moves(C.moves(C.solved(), list), C.inverse(list))), 'Pieces and states disagree.');
            // A scramble of a few moves is solved in no more moves.
            let extra = 0;
            for (let length = 1; length <= 6; length++) {
                for (let k = 0; k < 6; k++) {
                    const scramble = C.scramble(length, next);
                    const start = C.moves(C.solved(), scramble);
                    const solution = C.solve(start);
                    check(solution && C.isSolved(C.moves(start, solution)), 'A short scramble was not solved.', C.format(scramble));
                    extra = Math.max(extra, solution.length - length);
                }
            }
            check(extra <= 0, 'A short scramble got a longer solution.', extra);
            // Any state is solved in about 20 moves.
            const lengths = [];
            for (let k = 0; k < 40; k++) {
                const start = C.randomState(next);
                const solution = C.solve(start, { nodes: 300000 });
                check(solution && C.isSolved(C.moves(start, solution)), 'A random state was not solved.', start);
                lengths.push(solution.length);
            }
            lengths.sort(function (a, b) { return a - b; });
            check(lengths[lengths.length - 1] <= 24, 'A solution is longer than 24 moves.', lengths);
            results.push({ test: 'Puzzle and solver', randomStates: lengths.length, fewestMoves: lengths[0],
                medianMoves: lengths[lengths.length >> 1], mostMoves: lengths[lengths.length - 1] });
        }

        // The fingers: kinematics, and how the joints follow their commands.
        {
            let worstRoundTrip = 0;
            for (let r = 0.17; r <= 0.26; r += 0.01) {
                for (let y = PALM_TOP + 0.06; y <= PALM_TOP + 0.20; y += 0.01) {
                    const q = HandKinematics.inverse(FINGER, r, y);
                    check(q && q.every(function (angle, k) {
                        return angle > FINGER_JOINTS[k].min * DEG && angle < FINGER_JOINTS[k].max * DEG;
                    }), 'A point of the workspace is out of reach.', [r, y, q]);
                    const back = HandKinematics.forward(FINGER, q);
                    worstRoundTrip = Math.max(worstRoundTrip, Math.hypot(back.r - r, back.y - y),
                        Math.abs(Math.abs(back.direction) - Math.PI));
                }
            }
            check(worstRoundTrip < 1e-9 && HandKinematics.inverse(FINGER, 0.6, 0.3) === null,
                'Inverse and forward kinematics of a finger disagree.', worstRoundTrip);
            resetForTest('0');
            let worstTracking = 0;
            let worstLevel = 0;
            const places = [[REACH.grip, REACH.hold], [REACH.grip, REACH.lift], [REACH.open, REACH.pinch],
                [REACH.grip, REACH.pinch], [REACH.open, REACH.hold]];
            for (const place of places) {
                for (const finger of hand.fingers) {
                    moveFinger(finger, place[0], place[1], SECONDS.finger);
                }
                advance(SECONDS.finger, function () {
                    for (const finger of hand.fingers) {
                        const point = wristPoint(finger);
                        worstTracking = Math.max(worstTracking, Math.hypot(point.r - finger.reach.r, point.y - finger.reach.y));
                    }
                });
                advance(0.3);
                for (const finger of hand.fingers) {
                    const point = wristPoint(finger);
                    check(fingerReady(finger) && Math.hypot(point.r - place[0], point.y - place[1]) < 0.001,
                        'A finger did not reach its place.', [finger.name, place, point]);
                    // The fingertip is level and points at the axis of the hand.
                    const line = rotate(BABYLON.Axis.X, finger.links[2].rotationQuaternion);
                    worstLevel = Math.max(worstLevel, Math.acos(Math.min(1, -BABYLON.Vector3.Dot(line, finger.outward))) / DEG);
                }
            }
            check(worstTracking < 0.004 && worstLevel < 0.5, 'The fingers do not follow their commands.',
                [worstTracking, worstLevel]);
            results.push({ test: 'Finger kinematics and tracking', largestTrackingErrorMeters: worstTracking,
                largestTipTiltDegrees: worstLevel });
        }

        // Turns of the bottom layer. The layer in the cup turns with the palm,
        // and the pads hold the upper two layers.
        {
            resetForTest('0');
            let model = cubeState();
            let worstAlignment = 0;
            let worstOffset = 0;
            const seconds = [];
            // D is the bottom layer of a cube that has not been rolled.
            for (const text of ['D', 'D\'', 'D2', 'D', 'D']) {
                const move = CubeSolver.parse(text)[0];
                const before = cubeAttitude().matrix.join();
                const palm = hand.palmAngle;
                seconds.push(turn(move));
                model = CubeSolver.move(model, move);
                check(task.phase === 'IDLE' && CubeSolver.equal(cubeState(), model) && cube.whole &&
                    cubeAttitude().matrix.join() === before && cubeAttitude().error < 2,
                'A turn of the bottom layer did not end as planned.', [text, task.failure, cubeAttitude().error]);
                check(Math.abs(Math.abs(hand.palmAngle - palm) / DEG - (text === 'D2' ? 180 : 90)) < 1,
                    'The palm did not turn by the quarter turns of the move.', [text, (hand.palmAngle - palm) / DEG]);
                worstAlignment = Math.max(worstAlignment, stats.alignments[stats.alignments.length - 1]);
                worstOffset = Math.max(worstOffset, cubeOffset());
            }
            const pieces = piecesInPhysics();
            check(worstAlignment < MECHANISM.lock && worstOffset < 0.002 && pieces.distance < 1e-4 && pieces.angle < 0.05 &&
                stats.turns === 5 && stats.rolls === 0, 'The turns were not clean.', [worstAlignment, worstOffset, pieces]);
            // The piece at the top of the front face goes to the right when
            // the front face turns clockwise, as the viewer sees it.
            resetForTest('0');
            const edge = cube.pieces.find(function (piece) { return piece.home.join() === '0,1,-1'; });
            turn(CubeSolver.parse('F')[0]);
            edge.mesh.computeWorldMatrix(true);
            const pose = cubePose();
            const inCube = rotate(edge.mesh.getAbsolutePosition().subtract(pose.position), pose.rotation.conjugate())
                .scale(1 / CUBE.piece);
            check(BABYLON.Vector3.Distance(inCube, new BABYLON.Vector3(1, 0, -1)) < 0.01,
                'The front face does not turn clockwise.', inCube.asArray());
            results.push({ test: 'Turns of the bottom layer', quarterTurnSeconds: seconds[0], halfTurnSeconds: seconds[2],
                largestMisalignmentBeforeLockDegrees: worstAlignment, largestCubeOffsetMeters: worstOffset });
        }

        // Rolls: every face comes to the bottom, and every move ends in the
        // state that the puzzle has after it.
        {
            resetForTest('0');
            let model = cubeState();
            let worstSlip = 0;
            let worstOffset = 0;
            let worstTilt = 0;
            let slowest = 0;
            for (let move = 0; move < 18; move++) {
                const planned = planMove(move);
                const seconds = turn(move);
                model = CubeSolver.move(model, move);
                check(task.phase === 'IDLE' && CubeSolver.equal(cubeState(), model) &&
                    faceToward([0, -1, 0]) === Math.floor(move / 3) && cubeSeated(),
                'A move did not end as planned.', [CubeSolver.format([move]), task.failure, planned.map(function (a) { return a.type; })]);
                worstOffset = Math.max(worstOffset, cubeOffset());
                worstTilt = Math.max(worstTilt, cubeAttitude().error);
                slowest = Math.max(slowest, seconds);
            }
            worstSlip = stats.largestSlip;
            const pieces = piecesInPhysics();
            check(stats.turns === 18 && stats.rolls >= 5 && worstSlip < 0.005 && worstOffset < 0.003 && worstTilt < 1 &&
                pieces.distance < 1e-4 && pieces.angle < 0.05 && slowest < 6,
            'The rolls were not clean.', [stats.turns, stats.rolls, worstSlip, worstOffset, worstTilt, pieces, slowest]);
            results.push({ test: 'Rolls and all 18 moves', rolls: stats.rolls, largestSlipMeters: worstSlip,
                largestCubeOffsetMeters: worstOffset, largestTiltDegrees: worstTilt, slowestMoveSeconds: slowest });
        }

        // The friction grip. Two pads of force N carry 2 x 0.6 x N: the cube
        // of 0.30 kg weighs 2.9 N.
        {
            const lifted = function (force) {
                SCENARIOS[0].gripForce = force;
                resetForTest('0');
                turn(CubeSolver.parse('F')[0]);
                return task.phase === 'IDLE';
            };
            check(!lifted(2.0), 'Pads of 2.0 N lifted the cube: 2.4 N of friction against 2.9 N of weight.');
            check(task.failure === 'The cube slipped out of the pads' && cubeSeated() && stats.failures === 1,
                'The failed lift did not leave the cube in the cup.', [task.failure, cubePose().position.asArray()]);
            check(lifted(4.0), 'Pads of 4.0 N did not lift the cube: 4.8 N of friction against 2.9 N of weight.', task.failure);
            SCENARIOS[0].gripForce = normalGrip;
            resetForTest('0', 'weak-grip');
            turn(CubeSolver.parse('U')[0]);
            check(task.phase === 'FAILED' && task.failure === 'The cube slipped out of the pads' && cubeSeated() &&
                CubeSolver.isSolved(cubeState()) && hand.fingers.every(function (finger) { return !finger.closing; }),
            'The weak grip did not fail as predicted.', task.failure);
            results.push({ test: 'Friction grip', liftsWithNewtons: 4.0, slipsWithNewtons: 2.0, weakGrip: task.failure });
        }

        // A whole solution, and the buttons of the manual mode.
        {
            resetForTest('random');
            check(!CubeSolver.isSolved(cubeState()) && document.getElementById('state').textContent !== '',
                'The cube did not start scrambled.');
            document.getElementById('solve').click();
            const planned = stats.planned;
            check(solving && task.busy && planned >= 15 && planned <= 24, 'Solve did not plan a solution.', planned);
            const before = JSON.stringify(counts());
            const seconds = finish(400);
            updateReadouts();
            const pieces = piecesInPhysics();
            check(CubeSolver.isSolved(cubeState()) && stats.moves === planned && stats.turns === planned &&
                stats.solved === 1 && stats.failures === 0 && cubeSeated() && pieces.distance < 1e-4 && pieces.angle < 0.05 &&
                message.indexOf('Solved in ' + planned + ' moves') === 0 &&
                document.getElementById('state').textContent === 'Solved',
            'The hand did not solve the cube.', [task.failure, stats, message]);
            check(Math.max.apply(null, stats.alignments) < MECHANISM.lock && stats.largestSlip < 0.005 && seconds < 150,
                'The solution was not clean.', [Math.max.apply(null, stats.alignments), stats.largestSlip, seconds]);
            // The cube is one body again, and nothing is left of its layers.
            check(JSON.stringify(counts()) === before || cube.whole, 'The cube is not one body after the solution.');
            // Each face of the solved cube shows one colour.
            for (let face = 0; face < 6; face++) {
                const normal = CubeSolver.NORMALS[face];
                check(cube.pieces.filter(function (piece) { return CubeSolver.inLayer(piece.position, face); })
                    .every(function (piece) { return stickerFace(piece, normal) === face; }), 'A face shows two colours.', face);
            }
            const solveSeconds = seconds;
            const solveMoves = planned;
            // New Scramble, Turn Face and Next Move.
            document.getElementById('restart').click();
            advance(0.5);
            check(!CubeSolver.isSolved(cubeState()) && stats.moves === 0 && stats.solved === 1, 'New Scramble did not scramble.');
            const model = CubeSolver.move(cubeState(), 1 * 3 + 2);
            input('face', 1);
            input('turn', 2);
            document.getElementById('move').click();
            updateReadouts();
            check(task.busy && document.getElementById('current-move').textContent.indexOf('R\'') === 0,
                'Turn Face did not start the move.', document.getElementById('current-move').textContent);
            check(document.getElementById('move').disabled && document.getElementById('solve').disabled,
                'The buttons are not disabled during a move.');
            finish(40);
            check(CubeSolver.equal(cubeState(), model) && !task.busy && !solving, 'Turn Face did not turn the face.');
            // The page enables the buttons again when it draws the next frame.
            updateReadouts();
            check(!document.getElementById('next').disabled && !document.getElementById('solve').disabled,
                'The buttons are not enabled after a move.');
            document.getElementById('next').click();
            const left = plan.length;
            finish(40);
            check(stats.planned === left + 1 && plan.length === left && stats.moves === 1 && !solving,
                'Next Move did not make one move of the solution.', [stats.planned, left, plan.length, stats.moves]);
            // Solved cubes need no plan, and a shorter scramble a shorter one.
            input('scramble', '4');
            advance(0.5);
            updateReadouts();
            document.getElementById('solve').click();
            check(stats.planned >= 1 && stats.planned <= 4, 'Four random moves need at most four.', stats.planned);
            finish(60);
            check(CubeSolver.isSolved(cubeState()) && stats.solved === 2, 'The short scramble was not solved.', task.failure);
            results.push({ test: 'Solution and manual moves', moves: solveMoves, simulatedSeconds: solveSeconds,
                largestMisalignmentBeforeLockDegrees: Math.max.apply(null, stats.alignments) });
        }

        // Pause and Step.
        {
            resetForTest('8');
            document.getElementById('solve').click();
            advance(1);
            document.getElementById('pause').click();
            const ticks = physicsTicks;
            const phase = task.phaseSeconds;
            check(paused && !scene.physicsEnabled && document.getElementById('pause').textContent === 'Resume',
                'Pause did not pause.');
            document.getElementById('step').click();
            document.getElementById('step').click();
            check(physicsTicks === ticks + 2 && Math.abs(task.phaseSeconds - phase - 2 * TIME_STEP) < 1e-9,
                'Step did not advance two ticks.', [physicsTicks - ticks, task.phaseSeconds - phase]);
            document.getElementById('pause').click();
            check(!paused && scene.physicsEnabled, 'Resume did not resume.');
            finish(120);
            check(CubeSolver.isSolved(cubeState()), 'The solution did not go on after the pause.', task.failure);
            results.push({ test: 'Pause and Step', passed: true });
        }

        // The result does not depend on the render frame rate.
        {
            const runs = [];
            for (const fps of [30, 60, 144]) {
                resetSimulation();
                setPhysicsShapes(false);
                for (let frame = 0; frame < fps * 30; frame++) {
                    scene._advancePhysicsEngineStep(1000 / fps);
                }
                runs.push([physicsTicks, stats.moves, stats.turns, stats.rolls, hand.palmAngle].concat(
                    cubePose().position.asArray(), fingerAngles(hand.fingers[0]), fingerAngles(hand.fingers[1]),
                    hand.fingers.map(function (finger) { return finger.roll; }), stats.alignments));
            }
            const frameError = Math.max.apply(null, runs.map(function (run) {
                return run.length === runs[0].length ? Math.max.apply(null, run.map(function (value, index) {
                    return Math.abs(value - runs[0][index]);
                })) : Infinity;
            }));
            check(frameError < 1e-6 && runs[0][1] >= 5, 'Physics depends on the render frame rate.', runs);
            results.push({ test: '30 / 60 / 144 FPS', maxDifference: frameError, moves: runs[0][1] });
        }

        // Ten simulated minutes of Auto Demo.
        {
            resetSimulation();
            setPhysicsShapes(false);
            advance(1);
            const start = JSON.stringify(counts());
            let worstAlignment = 0;
            let worstSlip = 0;
            let solvedMoves = 0;
            let last = stats.solved;
            advance(600, function (i) {
                if (i % 240 === 0) {
                    const pose = cubePose();
                    check(Number.isFinite(pose.position.length() + hand.palmAngle) && pose.position.y > PALM_TOP &&
                        Math.hypot(pose.position.x, pose.position.z) < 0.05, 'The cube left the hand.', pose.position.asArray());
                    worstAlignment = Math.max(worstAlignment, Math.max.apply(null, stats.alignments.concat([0])));
                    worstSlip = Math.max(worstSlip, stats.largestSlip);
                    if (stats.solved > last) {
                        last = stats.solved;
                        solvedMoves += stats.moves;
                    }
                    // Between two moves the cube is one body: nothing has leaked.
                    if (!task.busy && cube.whole) {
                        check(JSON.stringify(counts()) === start, 'Auto Demo leaked objects.', [start, counts()]);
                    }
                }
            });
            check(stats.solved >= 5 && stats.failures === 0 && worstAlignment < MECHANISM.lock && worstSlip < 0.005,
                'Auto Demo did not run for ten minutes as intended.', [stats.solved, stats.failures, worstAlignment, worstSlip]);
            results.push({ test: 'Ten simulated minutes', solved: stats.solved, failures: stats.failures,
                movesOfTheSolutions: solvedMoves, largestMisalignmentBeforeLockDegrees: worstAlignment,
                largestSlipMeters: worstSlip });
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
            check(autoDemo && !paused && physicsTicks === 0 && scrambleKey === DEFAULTS.scramble &&
                scenario === DEFAULTS.scenario && shapesVisible && stats.moves === 0 && stats.solved === 0 &&
                stats.failures === 0 && task.phase === 'IDLE' && !CubeSolver.isSolved(cubeState()) &&
                document.getElementById('demo').checked && document.getElementById('shapes').checked &&
                document.getElementById('scramble').value === DEFAULTS.scramble &&
                document.getElementById('scenario').value === DEFAULTS.scenario &&
                scene.getPhysicsEngine().gravity.y === -GRAVITY,
            'Reset did not restore the initial state.');
            results.push({ test: 'Twenty resets', counts: JSON.parse(state) });
        }

        // The physics viewer draws every body at the size of its collision
        // shape. It draws a Havok box or cylinder shape without its rounded
        // edges: a box 15 mm smaller on every side. The sample therefore
        // uses convex hulls.
        {
            let smallestRatio = 1;
            let bodies = 0;
            for (const body of scene.getPhysicsEngine().getBodies()) {
                const points = body.getGeometry().positions;
                const box = body.shape.getBoundingBox();
                ['x', 'y', 'z'].forEach(function (axis, offset) {
                    const size = box.maximum[axis] - box.minimum[axis];
                    if (size < 0.001) {
                        return;
                    }
                    let low = Infinity;
                    let high = -Infinity;
                    for (let index = offset; index < points.length; index += 3) {
                        low = Math.min(low, points[index]);
                        high = Math.max(high, points[index]);
                    }
                    smallestRatio = Math.min(smallestRatio, (high - low) / size);
                });
                bodies++;
            }
            check(bodies > 0 && smallestRatio > 0.95,
                'The physics viewer draws a collision shape smaller than it is.', [bodies, smallestRatio]);
            results.push({ test: 'Size of the drawn physics shapes', bodies: bodies, smallestRatio: smallestRatio });
        }
        console.table(results);
        return results;
    } finally {
        SCENARIOS[0].gripForce = normalGrip;
        resetSimulation();
        engine.runRenderLoop(function () { scene.render(); });
    }
}
