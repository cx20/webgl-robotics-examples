// Run from the Rhodonite + Rapier Cube Solver Hand sample's browser console; no test framework or build is required.
export function runCubeSolverHandTests() {
    const s = window.sample;
    const results = [];
    const CubeSolver = s.CubeSolver;
    const HandKinematics = s.HandKinematics;
    const DEG = s.DEG;
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    // Steps the physics. Returns the simulated seconds until `inspect` returned true.
    function advance(seconds, inspect) {
        let elapsed = seconds;
        s.advanceFixed(seconds, function (i) {
            if (inspect && inspect(i) === true) {
                elapsed = (i + 1) * s.TIME_STEP;
                return true;
            }
            return false;
        });
        return elapsed;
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
        check(s.beginMove(move), 'A move could not start.', CubeSolver.format([move]));
        return finish(40);
    }
    function distance(a, b) {
        return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
    }
    function add(a, b) {
        return { x: a.x + b.x, y: a.y + b.y, z: a.z + b.z };
    }
    function scale(vector, factor) {
        return { x: vector.x * factor, y: vector.y * factor, z: vector.z * factor };
    }
    // The pieces are drawn where the state of the puzzle says: the largest
    // distance (m) and angle (deg) of a piece from its place.
    function piecesInPhysics() {
        s.draw();
        const pose = s.cubePose();
        let far = 0;
        let angle = 0;
        for (const piece of s.cube.pieces) {
            const place = add(pose.position, s.rotateVector(scale(s.toScene(piece.position), s.CUBE.piece), pose.rotation));
            const entity = piece.parts[0].entity;
            far = Math.max(far, distance(place, entity.position));
            angle = Math.max(angle, s.angleBetween(
                s.quaternionMultiply(pose.rotation, s.rotations.quaternion(piece.matrix)), entity.rotation));
        }
        return { distance: far, angle: angle };
    }
    function cubeOffset() {
        const position = s.cubePose().position;
        return Math.hypot(position.x, position.z);
    }
    // Show Physics Shapes draws every Rapier collider as the wireframe of a
    // shape of its size, at its place.
    function physicsShapes() {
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
                // Every shape of this sample is a box or a cylinder.
                check(half.every(Number.isFinite), 'A collider has a shape without a wireframe.', collider.shape.type);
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
        // Rhodonite places its entities when it draws a frame. Without one the
        // bounds of a wireframe would be those of the frame before, which the
        // hand has left since.
        s.draw();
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
        // A wireframe is drawn 1 mm outside its shape. The cube is one shape
        // or two, so there are as many wireframes as shapes.
        check(shapes.length > 0 && largest < 0.002 && hidden === 0 &&
            wireframes().length === drawn.length && drawn.length === shapes.length,
        'Show Physics Shapes does not draw the colliders.',
        { shapes: shapes.length, wireframes: drawn.length, largest: largest, worst: worst, hidden: hidden });
        return { shapes: shapes.length, wireframes: drawn.length, largest: largest };
    }
    s.stopLoop();
    const normalGrip = s.SCENARIOS[0].gripForce;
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
                for (let y = s.PALM_TOP + 0.06; y <= s.PALM_TOP + 0.20; y += 0.01) {
                    const q = HandKinematics.inverse(s.FINGER, r, y);
                    check(q && q.every(function (angle, k) {
                        return angle > s.FINGER_JOINTS[k].min * DEG && angle < s.FINGER_JOINTS[k].max * DEG;
                    }), 'A point of the workspace is out of reach.', [r, y, q]);
                    const back = HandKinematics.forward(s.FINGER, q);
                    worstRoundTrip = Math.max(worstRoundTrip, Math.hypot(back.r - r, back.y - y),
                        Math.abs(Math.abs(back.direction) - Math.PI));
                }
            }
            check(worstRoundTrip < 1e-9 && HandKinematics.inverse(s.FINGER, 0.6, 0.3) === null,
                'Inverse and forward kinematics of a finger disagree.', worstRoundTrip);
            resetForTest('0');
            let worstTracking = 0;
            let worstRest = 0;
            let worstLevel = 0;
            const REACH = s.REACH;
            const places = [[REACH.grip, REACH.hold], [REACH.grip, REACH.lift], [REACH.open, REACH.pinch],
                [REACH.grip, REACH.pinch], [REACH.open, REACH.hold]];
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
                    const rest = Math.hypot(point.r - place[0], point.y - place[1]);
                    worstRest = Math.max(worstRest, rest);
                    check(s.fingerReady(finger) && rest < 0.001,
                        'A finger did not reach its place.', [finger.name, place, point]);
                    // The fingertip is level and points at the axis of the hand.
                    const line = s.rotateVector(s.AXIS.x, finger.links[2].rotation());
                    const along = -(line.x * finger.outward.x + line.y * finger.outward.y + line.z * finger.outward.z);
                    worstLevel = Math.max(worstLevel, Math.acos(Math.min(1, along)) / DEG);
                }
            }
            check(worstTracking < 0.004 && worstLevel < 0.5, 'The fingers do not follow their commands.',
                [worstTracking, worstLevel]);
            results.push({ test: 'Finger kinematics and tracking', largestTrackingErrorMeters: worstTracking,
                largestRestErrorMeters: worstRest, largestTipTiltDegrees: worstLevel });
        }

        // Turns of the bottom layer. The layer in the cup turns with the palm,
        // and the pads hold the upper two layers.
        {
            resetForTest('0');
            let model = s.cubeState();
            let worstAlignment = 0;
            let worstOffset = 0;
            const seconds = [];
            // D is the bottom layer of a cube that has not been rolled.
            for (const text of ['D', 'D\'', 'D2', 'D', 'D']) {
                const move = CubeSolver.parse(text)[0];
                const before = s.cubeAttitude().matrix.join();
                const palm = s.hand.palmAngle;
                seconds.push(turn(move));
                model = CubeSolver.move(model, move);
                check(s.task.phase === 'IDLE' && CubeSolver.equal(s.cubeState(), model) && s.cube.whole &&
                    s.cubeAttitude().matrix.join() === before && s.cubeAttitude().error < 2,
                'A turn of the bottom layer did not end as planned.', [text, s.task.failure, s.cubeAttitude().error]);
                check(Math.abs(Math.abs(s.hand.palmAngle - palm) / DEG - (text === 'D2' ? 180 : 90)) < 1,
                    'The palm did not turn by the quarter turns of the move.', [text, (s.hand.palmAngle - palm) / DEG]);
                worstAlignment = Math.max(worstAlignment, s.stats.alignments[s.stats.alignments.length - 1]);
                worstOffset = Math.max(worstOffset, cubeOffset());
            }
            const pieces = piecesInPhysics();
            check(worstAlignment < s.MECHANISM.lock && worstOffset < 0.002 && pieces.distance < 1e-4 && pieces.angle < 0.05 &&
                s.stats.turns === 5 && s.stats.rolls === 0, 'The turns were not clean.', [worstAlignment, worstOffset, pieces]);
            // The piece at the top of the front face goes to the right when
            // the front face turns clockwise, as the viewer sees it. The
            // puzzle says so in its left-handed frame, where the front face
            // is at -Z. In the right-handed scene the same must hold for the
            // eye: the camera stands in front of that face, with +X of the
            // scene to its right.
            resetForTest('0');
            const eye = s.stage.position();
            const centre = s.cubePose().position;
            const view = { x: centre.x - eye.x, y: centre.y - eye.y, z: centre.z - eye.z };
            const front = s.toScene(CubeSolver.NORMALS[2]);
            // To the right of a camera with +Y up: view x up.
            const right = { x: -view.z, y: 0, z: view.x };
            check(front.x * view.x + front.y * view.y + front.z * view.z < 0 && right.x > 0 &&
                s.cubeAttitude().matrix.join() === '1,0,0,0,1,0,0,0,1',
            'The camera does not stand in front of the front face with +X to its right.', [eye, front]);
            const edge = s.cube.pieces.find(function (piece) { return piece.home.join() === '0,1,-1'; });
            const inCube = function () {
                const pose = s.cubePose();
                const offset = s.piecePose(edge).position;
                return scale(s.rotateVector({ x: offset.x - pose.position.x, y: offset.y - pose.position.y,
                    z: offset.z - pose.position.z }, s.quaternionInverse(pose.rotation)), 1 / s.CUBE.piece);
            };
            // It starts at the top of the face toward the camera.
            const start = inCube();
            check(distance(start, { x: 0, y: 1, z: front.z }) < 0.01 && front.z === 1,
                'The piece does not start at the top of the front face.', start);
            turn(CubeSolver.parse('F')[0]);
            const end = inCube();
            check(distance(end, { x: 1, y: 0, z: front.z }) < 0.01 &&
                distance(s.toScene(s.fromScene(end)), end) < 1e-9 && s.fromScene(end).map(Math.round).join() === '1,0,-1',
            'The front face does not turn clockwise.', end);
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
                model = CubeSolver.move(model, move);
                check(s.task.phase === 'IDLE' && CubeSolver.equal(s.cubeState(), model) &&
                    s.faceToward([0, -1, 0]) === Math.floor(move / 3) && s.cubeSeated(),
                'A move did not end as planned.', [CubeSolver.format([move]), s.task.failure, planned.map(function (a) { return a.type; })]);
                worstOffset = Math.max(worstOffset, cubeOffset());
                worstTilt = Math.max(worstTilt, s.cubeAttitude().error);
                slowest = Math.max(slowest, seconds);
                // A roll by a quarter turn, then a quarter turn of the layer.
                if (planned.length === 2 && Math.abs(planned[0].angle) < 2 && Math.abs(planned[1].angle) < 2) {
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
                rollAndQuarterTurnSeconds: rollAndTurn });
        }

        // The friction grip. Two pads of force N carry 2 x 0.6 x N: the cube
        // of 0.30 kg weighs 2.9 N.
        {
            const lifted = function (force) {
                s.SCENARIOS[0].gripForce = force;
                resetForTest('0');
                turn(CubeSolver.parse('F')[0]);
                return s.task.phase === 'IDLE';
            };
            check(!lifted(2.0), 'Pads of 2.0 N lifted the cube: 2.4 N of friction against 2.9 N of weight.');
            check(s.task.failure === 'The cube slipped out of the pads' && s.cubeSeated() && s.stats.failures === 1,
                'The failed lift did not leave the cube in the cup.', [s.task.failure, s.cubePose().position]);
            check(lifted(4.0), 'Pads of 4.0 N did not lift the cube: 4.8 N of friction against 2.9 N of weight.', s.task.failure);
            s.SCENARIOS[0].gripForce = normalGrip;
            resetForTest('0', 'weak-grip');
            turn(CubeSolver.parse('U')[0]);
            check(s.task.phase === 'FAILED' && s.task.failure === 'The cube slipped out of the pads' && s.cubeSeated() &&
                CubeSolver.isSolved(s.cubeState()) && s.hand.fingers.every(function (finger) { return !finger.closing; }),
            'The weak grip did not fail as predicted.', s.task.failure);
            results.push({ test: 'Friction grip', liftsWithNewtons: 4.0, slipsWithNewtons: 2.0, weakGrip: s.task.failure });
        }

        // A whole solution, and the buttons of the manual mode.
        {
            resetForTest('random');
            check(!CubeSolver.isSolved(s.cubeState()) && document.getElementById('state').textContent !== '',
                'The cube did not start scrambled.');
            document.getElementById('solve').click();
            const planned = s.stats.planned;
            check(s.solving && s.task.busy && planned >= 15 && planned <= 24, 'Solve did not plan a solution.', planned);
            const before = JSON.stringify(s.counts());
            const seconds = finish(400);
            s.updateReadouts();
            const pieces = piecesInPhysics();
            check(CubeSolver.isSolved(s.cubeState()) && s.stats.moves === planned && s.stats.turns === planned &&
                s.stats.solved === 1 && s.stats.failures === 0 && s.cubeSeated() && pieces.distance < 1e-4 && pieces.angle < 0.05 &&
                s.message.indexOf('Solved in ' + planned + ' moves') === 0 &&
                document.getElementById('state').textContent === 'Solved',
            'The hand did not solve the cube.', [s.task.failure, s.stats, s.message]);
            check(Math.max.apply(null, s.stats.alignments) < s.MECHANISM.lock && s.stats.largestSlip < 0.005 && seconds < 150,
                'The solution was not clean.', [Math.max.apply(null, s.stats.alignments), s.stats.largestSlip, seconds]);
            // The cube is one body again, and nothing is left of its layers.
            check(JSON.stringify(s.counts()) === before && s.cube.whole, 'The cube is not one body after the solution.',
                [before, s.counts()]);
            // Each face of the solved cube shows one colour.
            for (let face = 0; face < 6; face++) {
                const normal = CubeSolver.NORMALS[face];
                check(s.cube.pieces.filter(function (piece) { return CubeSolver.inLayer(piece.position, face); })
                    .every(function (piece) { return s.stickerFace(piece, normal) === face; }), 'A face shows two colours.', face);
            }
            const solveSeconds = seconds;
            const solveMoves = planned;
            const solveRolls = s.stats.rolls;
            // New Scramble, Turn Face and Next Move.
            document.getElementById('restart').click();
            advance(0.5);
            check(!CubeSolver.isSolved(s.cubeState()) && s.stats.moves === 0 && s.stats.solved === 1, 'New Scramble did not scramble.');
            const model = CubeSolver.move(s.cubeState(), 1 * 3 + 2);
            input('face', 1);
            input('turn', 2);
            document.getElementById('move').click();
            s.updateReadouts();
            check(s.task.busy && document.getElementById('current-move').textContent.indexOf('R\'') === 0,
                'Turn Face did not start the move.', document.getElementById('current-move').textContent);
            check(document.getElementById('move').disabled && document.getElementById('solve').disabled,
                'The buttons are not disabled during a move.');
            finish(40);
            check(CubeSolver.equal(s.cubeState(), model) && !s.task.busy && !s.solving, 'Turn Face did not turn the face.');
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
            check(CubeSolver.isSolved(s.cubeState()) && s.stats.solved === 2, 'The short scramble was not solved.', s.task.failure);
            results.push({ test: 'Solution and manual moves', moves: solveMoves, rolls: solveRolls, simulatedSeconds: solveSeconds,
                largestMisalignmentBeforeLockDegrees: Math.max.apply(null, s.stats.alignments) });
        }

        // Pause and Step.
        {
            resetForTest('8');
            document.getElementById('solve').click();
            advance(1);
            document.getElementById('pause').click();
            const ticks = s.physicsTicks;
            const phase = s.task.phaseSeconds;
            // Neither a frame nor a fixed advance steps the paused physics.
            s.advanceFrame(100);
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
            check(CubeSolver.isSolved(s.cubeState()), 'The solution did not go on after the pause.', s.task.failure);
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
                const position = s.cubePose().position;
                runs.push([s.physicsTicks, s.stats.moves, s.stats.turns, s.stats.rolls, s.hand.palmAngle,
                    position.x, position.y, position.z].concat(
                    s.fingerAngles(s.hand.fingers[0]), s.fingerAngles(s.hand.fingers[1]),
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
            const start = JSON.stringify(s.counts());
            let worstAlignment = 0;
            let worstSlip = 0;
            let solvedMoves = 0;
            let last = s.stats.solved;
            advance(600, function (i) {
                if (i % 240 === 0) {
                    const position = s.cubePose().position;
                    check(Number.isFinite(position.x + position.y + position.z + s.hand.palmAngle) && position.y > s.PALM_TOP &&
                        Math.hypot(position.x, position.z) < 0.05, 'The cube left the hand.', position);
                    worstAlignment = Math.max(worstAlignment, Math.max.apply(null, s.stats.alignments.concat([0])));
                    worstSlip = Math.max(worstSlip, s.stats.largestSlip);
                    if (s.stats.solved > last) {
                        last = s.stats.solved;
                        solvedMoves += s.stats.moves;
                    }
                    // Between two moves the cube is one body: nothing has leaked.
                    if (!s.task.busy && s.cube.whole) {
                        check(JSON.stringify(s.counts()) === start, 'Auto Demo leaked objects.', [start, s.counts()]);
                    }
                }
                return false;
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
                const now = JSON.stringify(s.counts());
                state = state || now;
                check(state === now, 'Reset leaked objects.', [i, state, now]);
            }
            s.resetSimulation();
            check(s.autoDemo && !s.paused && s.physicsTicks === 0 && s.scrambleKey === s.DEFAULTS.scramble &&
                s.scenario === s.DEFAULTS.scenario && s.shapesVisible && s.stats.moves === 0 && s.stats.solved === 0 &&
                s.stats.failures === 0 && s.task.phase === 'IDLE' && !CubeSolver.isSolved(s.cubeState()) &&
                document.getElementById('demo').checked && document.getElementById('shapes').checked &&
                document.getElementById('scramble').value === s.DEFAULTS.scramble &&
                document.getElementById('scenario').value === s.DEFAULTS.scenario &&
                s.world.gravity.y === s.GRAVITY,
            'Reset did not restore the initial state.');
            results.push({ test: 'Twenty resets', counts: JSON.parse(state) });
        }

        // Show Physics Shapes draws every Rapier collider as the wireframe of
        // a shape of its size, at its place: with the cube as one body, and
        // with its bottom layer unlocked, when it is two.
        {
            s.resetSimulation();
            advance(0.5);
            const whole = physicsShapes();
            s.setDemo(false);
            check(s.beginMove(CubeSolver.parse('D')[0]), 'A move could not start.');
            advance(5, function () { return s.task.phase === 'TURN' && s.hand.palmAngle > 0.5; });
            check(!!s.cube.split, 'The bottom layer is not unlocked.', s.task.phase);
            const split = physicsShapes();
            check(split.shapes === whole.shapes + 1, 'The unlocked cube is not two shapes.', [whole, split]);
            results.push({
                test: 'Physics shapes',
                shapes: whole.shapes,
                wireframes: whole.wireframes,
                shapesWithTheLayerUnlocked: split.shapes,
                largestDifferenceMillimeters: Math.max(whole.largest, split.largest) * 1000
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
