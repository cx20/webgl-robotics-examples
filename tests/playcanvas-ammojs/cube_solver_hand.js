import * as pc from 'playcanvas';

// Run from the Cube Solver Hand sample's browser console; no test framework or build is required.
export function runCubeSolverHandTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    // Steps the physics. `inspect` ends the run when it returns true. Returns
    // the simulated seconds.
    function advance(seconds, inspect) {
        return s.advanceFixed(seconds, inspect);
    }
    function input(id, value) {
        const element = document.getElementById(id);
        element.value = value;
        element.dispatchEvent(new Event(
            element.tagName === 'SELECT' ? 'change' : 'input', { bubbles: true }));
    }
    // A fresh world without the Auto Demo, with a cube of the given scramble.
    function resetForTest(scramble, scenarioKey) {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
        input('scenario', scenarioKey || 'normal');
        input('scramble', scramble || '0');
        advance(0.5);
    }
    // Runs until the current move, or the whole solution, has ended.
    function finish(seconds) {
        return advance(seconds, function () {
            return !s.task.busy && !s.solving;
        });
    }
    // One move by the hand. Returns the simulated seconds that it took.
    function turn(move) {
        check(s.beginMove(move), 'A move could not start.', s.CubeSolver.format([move]));
        return finish(40);
    }
    // The bodies, collision shapes, joints, meshes and entities that
    // PlayCanvas holds.
    function counts() {
        return JSON.stringify(s.counts());
    }
    // The pieces stand in the world where the state of the puzzle says: the
    // largest distance (m) and angle (deg) of a piece from its place.
    function piecesInPhysics() {
        const pose = s.cubePose();
        let distance = 0;
        let angle = 0;
        for (const piece of s.cube.pieces) {
            const place = pose.position.clone().add(s.rotate(
                s.vector(piece.position).mulScalar(s.CUBE.piece), pose.rotation));
            distance = Math.max(distance, place.distance(piece.entity.getPosition()));
            angle = Math.max(angle, s.angleBetween(
                new pc.Quat().mul2(pose.rotation, s.rotations.quaternion(piece.matrix)), piece.entity.getRotation()));
        }
        return { distance: distance, angle: angle };
    }
    function cubeOffset() {
        const position = s.cubePose().position;
        return Math.hypot(position.x, position.z);
    }
    function list(vector) {
        return [vector.x, vector.y, vector.z];
    }
    s.stopLoop();
    const normalGrip = s.SCENARIOS[0].gripForce;
    try {
        // The puzzle and its solver, without the hand.
        {
            const C = s.CubeSolver;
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
            const moves = C.scramble(60, next);
            for (const index of moves) {
                C.turnPieces(pieces, Math.floor(index / 3), index % 3 + 1);
            }
            check(C.equal(C.fromPieces(pieces), C.moves(C.solved(), moves)) &&
                C.isSolved(C.moves(C.moves(C.solved(), moves), C.inverse(moves))), 'Pieces and states disagree.');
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
                for (let y = s.PALM_TOP + 0.06; y <= s.PALM_TOP + 0.20; y += 0.01) {
                    const q = s.HandKinematics.inverse(s.FINGER, r, y);
                    check(q && q.every(function (angle, k) {
                        return angle > s.FINGER_JOINTS[k].min * s.DEG && angle < s.FINGER_JOINTS[k].max * s.DEG;
                    }), 'A point of the workspace is out of reach.', [r, y, q]);
                    const back = s.HandKinematics.forward(s.FINGER, q);
                    worstRoundTrip = Math.max(worstRoundTrip, Math.hypot(back.r - r, back.y - y),
                        Math.abs(Math.abs(back.direction) - Math.PI));
                }
            }
            check(worstRoundTrip < 1e-9 && s.HandKinematics.inverse(s.FINGER, 0.6, 0.3) === null,
                'Inverse and forward kinematics of a finger disagree.', worstRoundTrip);
            resetForTest('0');
            let worstTracking = 0;
            let worstLevel = 0;
            let worstHinge = 0;
            // The angles of the fingers where their hinges were made.
            const made = s.HandKinematics.inverse(s.FINGER, s.REACH.open, s.REACH.hold);
            const places = [[s.REACH.grip, s.REACH.hold], [s.REACH.grip, s.REACH.lift], [s.REACH.open, s.REACH.pinch],
                [s.REACH.grip, s.REACH.pinch], [s.REACH.open, s.REACH.hold]];
            for (const place of places) {
                for (const finger of s.hand.fingers) {
                    s.moveFinger(finger, place[0], place[1], s.SECONDS.finger);
                }
                advance(s.SECONDS.finger, function () {
                    for (const finger of s.hand.fingers) {
                        const point = s.wristPoint(finger);
                        worstTracking = Math.max(worstTracking, Math.hypot(point.r - finger.reach.r, point.y - finger.reach.y));
                    }
                });
                advance(0.3);
                for (const finger of s.hand.fingers) {
                    const point = s.wristPoint(finger);
                    check(s.fingerReady(finger) && Math.hypot(point.r - place[0], point.y - place[1]) < 0.001,
                        'A finger did not reach its place.', [finger.name, place, point]);
                    // The fingertip is level and points at the axis of the hand.
                    const line = s.rotate(s.AXIS.X, finger.links[2].getRotation());
                    worstLevel = Math.max(worstLevel, Math.acos(Math.min(1, -line.dot(finger.outward))) / s.DEG);
                    // The angle of a Bullet hinge is the joint angle, counted
                    // from where the hinge was made: its limits are set in
                    // those terms.
                    s.fingerAngles(finger).forEach(function (angle, k) {
                        worstHinge = Math.max(worstHinge, Math.abs(
                            finger.joints[k].hinge.joint.constraint.getHingeAngle() - (angle - made[k])) / s.DEG);
                    });
                }
            }
            check(worstTracking < 0.004 && worstLevel < 0.5 && worstHinge < 0.1, 'The fingers do not follow their commands.',
                [worstTracking, worstLevel, worstHinge]);
            results.push({ test: 'Finger kinematics and tracking', largestTrackingErrorMeters: worstTracking,
                largestTipTiltDegrees: worstLevel });
        }

        // Turns of the bottom layer. The layer in the cup turns with the palm,
        // and the pads hold the upper two layers.
        {
            resetForTest('0');
            // The viewer sees the cube as cube_solver.js describes it, and
            // not its mirror image: R is on the right, U at the top, and F
            // is the face toward the viewer.
            const seen = function (face) {
                const start = s.cubePose();
                const point = start.position.clone().add(s.rotate(
                    s.vector(s.CubeSolver.NORMALS[s.CubeSolver.FACES.indexOf(face)]).mulScalar(1.5 * s.CUBE.piece),
                    start.rotation));
                return { screen: s.camera.camera.worldToScreen(point), distance: point.distance(s.camera.getPosition()) };
            };
            check(seen('R').screen.x > seen('L').screen.x + 20 && seen('U').screen.y < seen('D').screen.y - 20 &&
                seen('F').distance < seen('B').distance - 0.1,
            'The viewer does not see R on the right, U at the top and F in front.',
            ['R', 'L', 'U', 'D', 'F', 'B'].map(function (face) { return [list(seen(face).screen), seen(face).distance]; }));
            let model = s.cubeState();
            let worstAlignment = 0;
            let worstOffset = 0;
            const seconds = [];
            // D is the bottom layer of a cube that has not been rolled.
            for (const text of ['D', 'D\'', 'D2', 'D', 'D']) {
                const move = s.CubeSolver.parse(text)[0];
                const before = s.cubeAttitude().matrix.join();
                const palm = s.hand.palmAngle;
                seconds.push(turn(move));
                model = s.CubeSolver.move(model, move);
                check(s.task.phase === 'IDLE' && s.CubeSolver.equal(s.cubeState(), model) && s.cube.whole &&
                    s.cubeAttitude().matrix.join() === before && s.cubeAttitude().error < 2,
                'A turn of the bottom layer did not end as planned.', [text, s.task.failure, s.cubeAttitude().error]);
                check(Math.abs(Math.abs(s.hand.palmAngle - palm) / s.DEG - (text === 'D2' ? 180 : 90)) < 1,
                    'The palm did not turn by the quarter turns of the move.', [text, (s.hand.palmAngle - palm) / s.DEG]);
                worstAlignment = Math.max(worstAlignment, s.stats.alignments[s.stats.alignments.length - 1]);
                worstOffset = Math.max(worstOffset, cubeOffset());
            }
            const pieces = piecesInPhysics();
            check(worstAlignment < s.MECHANISM.lock && worstOffset < 0.002 && pieces.distance < 1e-4 && pieces.angle < 0.05 &&
                s.stats.turns === 5 && s.stats.rolls === 0, 'The turns were not clean.', [worstAlignment, worstOffset, pieces]);
            // The piece at the top of the front face goes to the right when
            // the front face turns clockwise, as the viewer sees it.
            resetForTest('0');
            const edge = s.cube.pieces.find(function (piece) { return piece.home.join() === '0,1,-1'; });
            turn(s.CubeSolver.parse('F')[0]);
            const pose = s.cubePose();
            const inCube = s.rotate(edge.entity.getPosition().clone().sub(pose.position), pose.rotation.clone().invert())
                .mulScalar(1 / s.CUBE.piece);
            check(inCube.distance(s.vector([1, 0, -1])) < 0.01, 'The front face does not turn clockwise.', list(inCube));
            results.push({ test: 'Turns of the bottom layer', quarterTurnSeconds: seconds[0], halfTurnSeconds: seconds[2],
                largestMisalignmentBeforeLockDegrees: worstAlignment, largestCubeOffsetMeters: worstOffset });
        }

        // Rolls: every face comes to the bottom, and every move ends in the
        // state that the puzzle has after it.
        {
            resetForTest('0');
            let model = s.cubeState();
            let worstSlip = 0;
            let worstOffset = 0;
            let worstTilt = 0;
            let slowest = 0;
            let rollAndTurn = 0;
            for (let move = 0; move < 18; move++) {
                const planned = s.planMove(move);
                const seconds = turn(move);
                model = s.CubeSolver.move(model, move);
                check(s.task.phase === 'IDLE' && s.CubeSolver.equal(s.cubeState(), model) &&
                    s.faceToward([0, -1, 0]) === Math.floor(move / 3) && s.cubeSeated(),
                'A move did not end as planned.', [s.CubeSolver.format([move]), s.task.failure, planned.map(function (a) { return a.type; })]);
                worstOffset = Math.max(worstOffset, cubeOffset());
                worstTilt = Math.max(worstTilt, s.cubeAttitude().error);
                slowest = Math.max(slowest, seconds);
                if (planned.length === 2 && Math.abs(planned[0].angle) < 2 && move % 3 !== 1) {
                    rollAndTurn = Math.max(rollAndTurn, seconds);
                }
            }
            worstSlip = s.stats.largestSlip;
            const pieces = piecesInPhysics();
            check(s.stats.turns === 18 && s.stats.rolls >= 5 && worstSlip < 0.005 && worstOffset < 0.003 && worstTilt < 1 &&
                pieces.distance < 1e-4 && pieces.angle < 0.05 && slowest < 6,
            'The rolls were not clean.', [s.stats.turns, s.stats.rolls, worstSlip, worstOffset, worstTilt, pieces, slowest]);
            results.push({ test: 'Rolls and all 18 moves', rolls: s.stats.rolls, largestSlipMeters: worstSlip,
                largestCubeOffsetMeters: worstOffset, largestTiltDegrees: worstTilt, slowestMoveSeconds: slowest,
                quarterRollAndQuarterTurnSeconds: rollAndTurn });
        }

        // The friction grip. Two pads of force N carry 2 x 0.6 x N: the cube
        // of 0.30 kg weighs 2.9 N.
        {
            // The force of a pad on the cube, from the impulses of its
            // contact points over 0.1 s while four pads hold the cube: the
            // mean of all four, because the centring shifts force between
            // two opposite pads.
            resetForTest('0');
            check(s.beginMove(s.CubeSolver.parse('D2')[0]), 'A move could not start.');
            advance(10, function () { return s.task.phase === 'TURN' && s.task.phaseSeconds > 0.3; });
            let impulse = 0;
            const handlers = s.hand.fingers.map(function (finger) {
                const handler = function (result) {
                    if (s.cubeBodies().includes(result.other)) {
                        for (const contact of result.contacts) {
                            impulse += contact.impulse;
                        }
                    }
                };
                finger.pad.rigidbody.on('contact', handler);
                return handler;
            });
            advance(0.1);
            s.hand.fingers.forEach(function (finger, index) {
                finger.pad.rigidbody.off('contact', handlers[index]);
            });
            const padForce = impulse / 0.1 / 4;
            // The pads are out by half their travel, and the place of a
            // Bullet slider is that slide: its limits are 0 and the travel.
            for (const finger of s.hand.fingers) {
                check(Math.abs(finger.slide - s.PAD.travel / 2) < 0.002 &&
                    Math.abs(finger.slider.joint.constraint.getLinearPos() - finger.slide) < 0.0005,
                'A pad is not out by half its travel.', [finger.name, finger.slide, finger.slider.joint.constraint.getLinearPos()]);
            }
            finish(40);
            check(Math.abs(padForce - normalGrip) < 0.05 * normalGrip && s.task.phase === 'IDLE',
                'A pad does not push with the force of the grip.', [padForce, s.task.failure]);
            const lifted = function (force) {
                s.SCENARIOS[0].gripForce = force;
                resetForTest('0');
                turn(s.CubeSolver.parse('F')[0]);
                return s.task.phase === 'IDLE';
            };
            check(!lifted(2.0), 'Pads of 2.0 N lifted the cube: 2.4 N of friction against 2.9 N of weight.');
            check(s.task.failure === 'The cube slipped out of the pads' && s.cubeSeated() && s.stats.failures === 1,
                'The failed lift did not leave the cube in the cup.', [s.task.failure, list(s.cubePose().position)]);
            check(lifted(4.0), 'Pads of 4.0 N did not lift the cube: 4.8 N of friction against 2.9 N of weight.', s.task.failure);
            // Near its limit a Bullet contact holds less firmly than its
            // coefficient says: with 4.0 N the cube arrives, and on the way
            // it slides down between the pads at about 6 mm/s. With 6 N and
            // more it does not slide. The slip of this roll is reported.
            const slipWithFour = s.stats.largestSlip;
            check(slipWithFour < 0.02, 'The cube slid too far between pads of 4.0 N.', slipWithFour);
            s.SCENARIOS[0].gripForce = normalGrip;
            resetForTest('0', 'weak-grip');
            turn(s.CubeSolver.parse('U')[0]);
            check(s.task.phase === 'FAILED' && s.task.failure === 'The cube slipped out of the pads' && s.cubeSeated() &&
                s.CubeSolver.isSolved(s.cubeState()) && s.hand.fingers.every(function (finger) { return !finger.closing; }),
            'The weak grip did not fail as predicted.', s.task.failure);
            results.push({ test: 'Friction grip', forceOfAPadNewtons: padForce, liftsWithNewtons: 4.0,
                slipWithFourNewtonsMeters: slipWithFour, slipsWithNewtons: 2.0, weakGrip: s.task.failure });
        }

        // A whole solution, and the buttons of the manual mode.
        {
            resetForTest('random');
            check(!s.CubeSolver.isSolved(s.cubeState()) && document.getElementById('state').textContent !== '',
                'The cube did not start scrambled.');
            document.getElementById('solve').click();
            const planned = s.stats.planned;
            check(s.solving && s.task.busy && planned >= 15 && planned <= 24, 'Solve did not plan a solution.', planned);
            const before = counts();
            const seconds = finish(400);
            s.updateReadouts();
            const pieces = piecesInPhysics();
            check(s.CubeSolver.isSolved(s.cubeState()) && s.stats.moves === planned && s.stats.turns === planned &&
                s.stats.solved === 1 && s.stats.failures === 0 && s.cubeSeated() && pieces.distance < 1e-4 && pieces.angle < 0.05 &&
                s.message.indexOf('Solved in ' + planned + ' moves') === 0 &&
                document.getElementById('state').textContent === 'Solved',
            'The hand did not solve the cube.', [s.task.failure, s.stats, s.message]);
            check(Math.max.apply(null, s.stats.alignments) < s.MECHANISM.lock && s.stats.largestSlip < 0.005 && seconds < 150,
                'The solution was not clean.', [Math.max.apply(null, s.stats.alignments), s.stats.largestSlip, seconds]);
            // The cube is one body again, and nothing is left of its layers.
            check(counts() === before && s.cube.whole, 'The cube is not one body after the solution.', [before, counts()]);
            // Each face of the solved cube shows one colour.
            for (let face = 0; face < 6; face++) {
                const normal = s.CubeSolver.NORMALS[face];
                check(s.cube.pieces.filter(function (piece) { return s.CubeSolver.inLayer(piece.position, face); })
                    .every(function (piece) { return s.stickerFace(piece, normal) === face; }), 'A face shows two colours.', face);
            }
            const solveSeconds = seconds;
            const solveMoves = planned;
            const solveAlignment = Math.max.apply(null, s.stats.alignments);
            // New Scramble, Turn Face and Next Move.
            document.getElementById('restart').click();
            advance(0.5);
            check(!s.CubeSolver.isSolved(s.cubeState()) && s.stats.moves === 0 && s.stats.solved === 1, 'New Scramble did not scramble.');
            const model = s.CubeSolver.move(s.cubeState(), 1 * 3 + 2);
            input('face', 1);
            input('turn', 2);
            document.getElementById('move').click();
            s.updateReadouts();
            check(s.task.busy && document.getElementById('current-move').textContent.indexOf('R\'') === 0,
                'Turn Face did not start the move.', document.getElementById('current-move').textContent);
            check(document.getElementById('move').disabled && document.getElementById('solve').disabled,
                'The buttons are not disabled during a move.');
            finish(40);
            check(s.CubeSolver.equal(s.cubeState(), model) && !s.task.busy && !s.solving, 'Turn Face did not turn the face.');
            // The page enables the buttons again when it draws the next frame.
            s.updateReadouts();
            check(!document.getElementById('next').disabled && !document.getElementById('solve').disabled,
                'The buttons are not enabled after a move.');
            document.getElementById('next').click();
            const left = s.plan.length;
            finish(40);
            check(s.stats.planned === left + 1 && s.plan.length === left && s.stats.moves === 1 && !s.solving,
                'Next Move did not make one move of the solution.', [s.stats.planned, left, s.plan.length, s.stats.moves]);
            // Solved cubes need no plan, and a shorter scramble a shorter one.
            input('scramble', '4');
            advance(0.5);
            s.updateReadouts();
            document.getElementById('solve').click();
            check(s.stats.planned >= 1 && s.stats.planned <= 4, 'Four random moves need at most four.', s.stats.planned);
            finish(60);
            check(s.CubeSolver.isSolved(s.cubeState()) && s.stats.solved === 2, 'The short scramble was not solved.', s.task.failure);
            results.push({ test: 'Solution and manual moves', moves: solveMoves, simulatedSeconds: solveSeconds,
                largestMisalignmentBeforeLockDegrees: solveAlignment });
        }

        // Pause and Step.
        {
            resetForTest('8');
            document.getElementById('solve').click();
            advance(1);
            document.getElementById('pause').click();
            const ticks = s.physicsTicks;
            const phase = s.task.phaseSeconds;
            advance(1);
            check(s.paused && s.physicsTicks === ticks && document.getElementById('pause').textContent === 'Resume',
                'Pause did not pause.');
            document.getElementById('step').click();
            document.getElementById('step').click();
            check(s.physicsTicks === ticks + 2 && Math.abs(s.task.phaseSeconds - phase - 2 * s.TIME_STEP) < 1e-9,
                'Step did not advance two ticks.', [s.physicsTicks - ticks, s.task.phaseSeconds - phase]);
            document.getElementById('pause').click();
            check(!s.paused && document.getElementById('pause').textContent === 'Pause', 'Resume did not resume.');
            finish(120);
            check(s.CubeSolver.isSolved(s.cubeState()), 'The solution did not go on after the pause.', s.task.failure);
            results.push({ test: 'Pause and Step', passed: true });
        }

        // The result does not depend on the render frame rate.
        {
            const runs = [];
            for (const fps of [30, 60, 144]) {
                s.resetSimulation();
                s.setPhysicsShapes(false);
                for (let frame = 0; frame < fps * 30; frame++) {
                    s.advanceFrame(1000 / fps);
                }
                runs.push([s.physicsTicks, s.stats.moves, s.stats.turns, s.stats.rolls, s.hand.palmAngle].concat(
                    list(s.cubePose().position), s.fingerAngles(s.hand.fingers[0]), s.fingerAngles(s.hand.fingers[1]),
                    s.hand.fingers.map(function (finger) { return finger.roll; }), s.stats.alignments));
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
            s.resetSimulation();
            s.setPhysicsShapes(false);
            advance(1);
            const start = counts();
            let worstAlignment = 0;
            let worstSlip = 0;
            let solvedMoves = 0;
            let last = s.stats.solved;
            advance(600, function (i) {
                if (i % 240 === 0) {
                    const pose = s.cubePose();
                    check(Number.isFinite(pose.position.length() + s.hand.palmAngle) && pose.position.y > s.PALM_TOP &&
                        Math.hypot(pose.position.x, pose.position.z) < 0.05, 'The cube left the hand.', list(pose.position));
                    worstAlignment = Math.max(worstAlignment, Math.max.apply(null, s.stats.alignments.concat([0])));
                    worstSlip = Math.max(worstSlip, s.stats.largestSlip);
                    if (s.stats.solved > last) {
                        last = s.stats.solved;
                        solvedMoves += s.stats.moves;
                    }
                    // Between two moves the cube is one body: nothing has leaked.
                    if (!s.task.busy && s.cube.whole) {
                        check(counts() === start, 'Auto Demo leaked objects.', [start, counts()]);
                    }
                }
            });
            check(s.stats.solved >= 5 && s.stats.failures === 0 && worstAlignment < s.MECHANISM.lock && worstSlip < 0.005,
                'Auto Demo did not run for ten minutes as intended.', [s.stats.solved, s.stats.failures, worstAlignment, worstSlip]);
            results.push({ test: 'Ten simulated minutes', solved: s.stats.solved, failures: s.stats.failures,
                movesOfTheSolutions: solvedMoves, largestMisalignmentBeforeLockDegrees: worstAlignment,
                largestSlipMeters: worstSlip });
        }

        // Twenty resets.
        {
            let state = null;
            for (let i = 0; i < 20; i++) {
                s.resetSimulation();
                advance(2);
                const now = counts();
                state = state || now;
                check(state === now, 'Reset leaked objects.', [i, state, now]);
            }
            s.resetSimulation();
            check(s.autoDemo && !s.paused && s.physicsTicks === 0 && s.scrambleKey === s.DEFAULTS.scramble &&
                s.scenario === s.DEFAULTS.scenario && s.shapesVisible && s.stats.moves === 0 && s.stats.solved === 0 &&
                s.stats.failures === 0 && s.task.phase === 'IDLE' && !s.CubeSolver.isSolved(s.cubeState()) &&
                document.getElementById('demo').checked && document.getElementById('shapes').checked &&
                document.getElementById('scramble').value === s.DEFAULTS.scramble &&
                document.getElementById('scenario').value === s.DEFAULTS.scenario &&
                s.app.systems.rigidbody.gravity.y === -s.GRAVITY,
            'Reset did not restore the initial state.');
            results.push({ test: 'Twenty resets', counts: JSON.parse(state) });
        }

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
        s.SCENARIOS[0].gripForce = normalGrip;
        s.resetSimulation();
        s.startLoop();
    }
}
