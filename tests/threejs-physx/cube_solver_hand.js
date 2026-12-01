// Run from the three.js + PhysX Cube Solver Hand sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page.
export function runCubeSolverHandTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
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
    // A fresh scene without the Auto Demo, with a cube of the given scramble.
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
    // PhysX shapes and joints, bodies, three.js meshes and lines, and wireframes.
    function counts() {
        return s.counts();
    }
    function vector(list) {
        return new LeftHanded.Vector3(list[0], list[1], list[2]);
    }
    // The pieces are drawn in the world where the state of the puzzle says:
    // the largest distance (m) and angle (deg) of a piece from its place.
    function piecesInPhysics() {
        const pose = s.cubePose();
        let distance = 0;
        let angle = 0;
        for (const piece of s.cube.pieces) {
            const drawn = s.piecePose(piece);
            const place = pose.position.add(s.rotate(vector(piece.position).scale(s.CUBE.piece), pose.rotation));
            distance = Math.max(distance, LeftHanded.Vector3.Distance(place, drawn.position));
            angle = Math.max(angle, s.angleBetween(pose.rotation.multiply(s.rotations.quaternion(piece.matrix)), drawn.rotation));
        }
        return { distance: distance, angle: angle };
    }
    function cubeOffset() {
        const position = s.cubePose().position;
        return Math.hypot(position.x, position.z);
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

        const map = JSON.parse(document.querySelector('script[type="importmap"]').textContent).imports;
        check(map.three.includes('three@0.187.0/') && map.physx.includes('physx-js-webidl@2.9.1/'),
            'The import map does not pin the versions.', map);
        results.push({ test: 'Pinned CDN versions', three: '0.187.0', physx: 'physx-js-webidl 2.9.1' });

        // The fingers: kinematics, and how the joints follow their commands.
        {
            let worstRoundTrip = 0;
            for (let r = 0.17; r <= 0.26; r += 0.01) {
                for (let y = s.PALM_TOP + 0.06; y <= s.PALM_TOP + 0.20; y += 0.01) {
                    const q = HandKinematics.inverse(s.FINGER, r, y);
                    check(q && q.every(function (angle, k) {
                        return angle > s.FINGER_JOINTS[k].min * s.DEG && angle < s.FINGER_JOINTS[k].max * s.DEG;
                    }), 'A point of the workspace is out of reach.', [r, y, q]);
                    const back = HandKinematics.forward(s.FINGER, q);
                    worstRoundTrip = Math.max(worstRoundTrip, Math.hypot(back.r - r, back.y - y),
                        Math.abs(Math.abs(back.direction) - Math.PI));
                }
            }
            check(worstRoundTrip < 1e-9 && HandKinematics.inverse(s.FINGER, 0.6, 0.3) === null,
                'Inverse and forward kinematics of a finger disagree.', worstRoundTrip);
            resetForTest('0');
            check(Math.abs(s.world.timeStep - 1 / 240) < 1e-12 && s.hand.articulation.joints.length === 21,
                'The hand does not have 21 joints, or the step is not 1/240 s.', s.hand.articulation.joints.length);
            let worstTracking = 0;
            let worstLevel = 0;
            let worstLink = 0;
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
                    const tip = finger.links[2];
                    const line = s.rotate(LeftHanded.Axis.X, tip.rotationQuaternion);
                    worstLevel = Math.max(worstLevel, Math.acos(Math.min(1, -LeftHanded.Vector3.Dot(line, finger.outward))) / s.DEG);
                    // The joint positions of PhysX are the angles of
                    // hand_kinematics.js: the fingertip stands where they put
                    // its wrist point, on the side of the hand of its finger.
                    const wrist = tip.position.subtract(line.scale(s.FINGER.tip / 2));
                    worstLink = Math.max(worstLink, LeftHanded.Vector3.Distance(wrist,
                        finger.outward.scale(point.r).add(new LeftHanded.Vector3(0, point.y, 0))));
                }
            }
            check(worstTracking < 0.004 && worstLevel < 0.5 && worstLink < 1e-4, 'The fingers do not follow their commands.',
                [worstTracking, worstLevel, worstLink]);
            results.push({ test: 'Finger kinematics and tracking', largestTrackingErrorMeters: worstTracking,
                largestTipTiltDegrees: worstLevel, largestLinkOffKinematicsMeters: worstLink });
        }

        // The cup of the palm in the physics. Each wall is two boxes here: an
        // upright one near the floor of the cup, with the clearance to the
        // cube, and one that leans back above it. Between two walls the
        // corner of the cup is open.
        {
            resetForTest('0');
            const cup = s.CUP;
            const top = s.PALM_TOP;
            const inner = s.CUBE_SIZE / 2 + cup.clearance;
            let worst = 0;
            for (const side of [[1, 0], [0, 1], [-1, 0], [0, -1]]) {
                // A point at a distance from the axis of the hand toward a
                // wall, at a height above the floor of the cup, and along the wall.
                const point = function (distance, height, along) {
                    return new LeftHanded.Vector3(side[0] * distance - side[1] * along, top + height, side[1] * distance + side[0] * along);
                };
                const outward = function (height, along) {
                    const hit = s.raycastPalm(point(0, height, along), point(0.14, height, along));
                    return hit ? Math.hypot(hit.x, hit.z) : null;
                };
                const down = function (distance) {
                    const hit = s.raycastPalm(point(distance, 0.1, 0), point(distance, -0.01, 0));
                    return hit ? hit.y - top : null;
                };
                const high = cup.straight + 0.8 * (cup.height - cup.straight);
                const low = [outward(0.001, 0), outward(cup.straight - 0.001, 0), outward(cup.straight / 2, cup.length / 2 - 0.002)];
                const lean = outward(high, 0);
                const levels = [down(0.05), down(inner + cup.leadIn + 0.0005)];
                check(low.every(function (distance) { return distance !== null; }) && lean !== null && levels[1] !== null &&
                    outward(cup.straight / 2, cup.length / 2 + 0.002) === null, 'A wall of the cup is missing, or a corner is closed.',
                [side, low, lean, levels]);
                // The top of the leaning box slopes down to the outside.
                const slope = cup.leadIn / (cup.height - cup.straight);
                worst = Math.max(worst, Math.abs(low[0] - inner), Math.abs(low[1] - inner),
                    Math.abs(low[2] - Math.hypot(inner, cup.length / 2 - 0.002)),
                    Math.abs(lean - (inner + 0.8 * cup.leadIn)), Math.abs(levels[0]),
                    Math.abs(levels[1] - (cup.height - 0.0005 * slope)));
            }
            check(worst < 0.00002, 'The walls of the cup are not where the design puts them.', worst);
            results.push({ test: 'Cup of the palm', walls: 4, clearanceMeters: cup.clearance, largestErrorMeters: worst });
        }

        // The mechanism of the cube. The hinge of the unlocked layer has a dry
        // friction of 0.02 N m and a detent of 0.05 N m * sin(4 * angle). The
        // upper two layers are spun on the bottom layer, which lies in the
        // cup, and the torque that slows them is read from their speed.
        {
            resetForTest('0');
            const before = counts();
            check(s.cube.whole && s.cubeBodies().length === 1 && before[1] === 0 &&
                Math.abs(s.cube.whole.body.actor.getMass() - s.CUBE.mass) < 1e-6, 'The cube is not one rigid body.');
            s.unlockBottomLayer();
            const split = s.cube.split;
            const rest = split.rest.body.actor;
            check(!s.cube.whole && s.cubeBodies().length === 2 && counts()[1] === 1 && counts()[0] === before[0] + 1 &&
                Math.abs(split.layer.body.actor.getMass() - s.CUBE.mass / 3) < 1e-6 &&
                Math.abs(rest.getMass() - s.CUBE.mass * 2 / 3) < 1e-6 && s.faceToward([0, -1, 0]) === 3 && split.face === 3,
            'The unlocked cube is not two bodies on a hinge.', counts());
            const PhysX = s.world.PhysX;
            const spin = new PhysX.PxVec3(0, 12, 0);
            rest.setAngularVelocity(spin);
            PhysX.destroy(spin);
            // The moment of inertia of the upper two layers about the hinge.
            const inertia = s.CUBE.mass * 2 / 3 * 2 * s.CUBE_SIZE * s.CUBE_SIZE / 12;
            const damping = rest.getAngularDamping();
            let angle = s.layerTurn().angle;
            let speed = Math.abs(rest.getAngularVelocity().y);
            let turned = 0;
            let worst = 0;
            let samples = 0;
            const torques = [];
            advance(1, function () {
                const now = s.layerTurn().angle;
                const speedNow = Math.abs(rest.getAngularVelocity().y);
                // The detent pulls back up to an eighth of a turn, and on
                // from there. PhysX also damps the turn of the body.
                const expected = s.MECHANISM.friction + s.MECHANISM.detent * Math.sin(4 * turned) + inertia * damping * speed;
                const torque = inertia * (speed - speedNow) / s.TIME_STEP;
                if (turned < Math.PI / 2) {
                    worst = Math.max(worst, Math.abs(torque - expected));
                    torques.push(torque - inertia * damping * speed);
                    samples++;
                }
                turned += Math.abs(Math.atan2(Math.sin(now - angle), Math.cos(now - angle)));
                angle = now;
                speed = speedNow;
                return turned >= Math.PI / 2;
            });
            const largest = Math.max.apply(null, torques);
            const smallest = Math.min.apply(null, torques);
            check(samples > 20 && worst < 0.002 && Math.abs(torques[0] - s.MECHANISM.friction) < 0.001 &&
                Math.abs((largest - smallest) / 2 - s.MECHANISM.detent) < 0.002,
            'The hinge of the layer does not have the friction and the detent of the mechanism.',
            [samples, worst, torques[0], largest, smallest]);
            // A layer that is left out of line by less than the friction
            // holds stays there, and the detent pulls it in from farther out.
            advance(2);
            const left = s.layerTurn();
            const offset = Math.abs(left.angle - Math.round(left.angle / (Math.PI / 2)) * (Math.PI / 2));
            const speedLeft = Math.abs(rest.getAngularVelocity().y);
            check(offset <= Math.asin(s.MECHANISM.friction / s.MECHANISM.detent) / 4 + 0.002 && speedLeft < 1e-3,
                'The detent did not pull the layer toward a quarter turn.', [offset / s.DEG, speedLeft]);
            results.push({ test: 'Mechanism of the cube', frictionNewtonMeters: torques[0],
                detentNewtonMeters: (largest - smallest) / 2, largestTorqueErrorNewtonMeters: worst,
                layerLeftOutOfLineDegrees: offset / s.DEG });
        }

        // Turns of the bottom layer. The layer in the cup turns with the palm,
        // and the pads hold the upper two layers.
        {
            resetForTest('0');
            // The scene is not a mirror image of the Babylon.js sample: in the
            // view that the page starts with, the camera sees the face F in
            // front, R on the right and U on top, and every face is drawn in
            // its own colour.
            const middle = s.cubePose().position;
            const shown = CubeSolver.NORMALS.map(function (normal) {
                return s.onScreen(middle.add(vector(normal).scale(s.CUBE_SIZE / 2)));
            });
            check(shown[2].distance < shown[5].distance - 0.1 && shown[1].x > shown[4].x + 0.05 && shown[0].y > shown[3].y + 0.05,
                'The viewer does not see the face F in front, R on the right and U on top.', shown);
            check(CubeSolver.NORMALS.every(function (normal, face) { return s.shownFace(vector(normal)) === face; }),
                'A face of the cube is not drawn in its colour.',
                CubeSolver.NORMALS.map(function (normal) { return s.shownFace(vector(normal)); }));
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
            turn(CubeSolver.parse('F')[0]);
            const pose = s.cubePose();
            const inCube = s.rotate(s.piecePose(edge).position.subtract(pose.position), pose.rotation.conjugate())
                .scale(1 / s.CUBE.piece);
            check(LeftHanded.Vector3.Distance(inCube, new LeftHanded.Vector3(1, 0, -1)) < 0.01,
                'The front face does not turn clockwise.', inCube.asArray());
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
                'The failed lift did not leave the cube in the cup.', [s.task.failure, s.cubePose().position.asArray()]);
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
            const before = JSON.stringify(counts());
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
            check(s.cube.whole && JSON.stringify(counts()) === before, 'The cube is not one body after the solution.',
                [before, counts()]);
            // Each face of the solved cube shows one colour.
            for (let face = 0; face < 6; face++) {
                const normal = CubeSolver.NORMALS[face];
                check(s.cube.pieces.filter(function (piece) { return CubeSolver.inLayer(piece.position, face); })
                    .every(function (piece) { return s.stickerFace(piece, normal) === face; }), 'A face shows two colours.', face);
            }
            const solveSeconds = seconds;
            const solveMoves = planned;
            const solveRolls = s.stats.rolls;
            const solveAlignment = Math.max.apply(null, s.stats.alignments);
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
            check(s.paused && !s.world.enabled && document.getElementById('pause').textContent === 'Resume',
                'Pause did not pause.');
            s.advanceFrame(100);
            check(s.physicsTicks === ticks && s.task.phaseSeconds === phase, 'Paused physics advanced.');
            document.getElementById('step').click();
            document.getElementById('step').click();
            check(s.physicsTicks === ticks + 2 && Math.abs(s.task.phaseSeconds - phase - 2 * s.TIME_STEP) < 1e-9,
                'Step did not advance two ticks.', [s.physicsTicks - ticks, s.task.phaseSeconds - phase]);
            document.getElementById('pause').click();
            check(!s.paused && s.world.enabled, 'Resume did not resume.');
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
                runs.push([s.physicsTicks, s.stats.moves, s.stats.turns, s.stats.rolls, s.hand.palmAngle].concat(
                    s.cubePose().position.asArray(), s.fingerAngles(s.hand.fingers[0]), s.fingerAngles(s.hand.fingers[1]),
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
            s.draw();
            const start = JSON.stringify(counts());
            const drawn = JSON.stringify(s.drawn());
            let worstAlignment = 0;
            let worstSlip = 0;
            let solvedMoves = 0;
            let last = s.stats.solved;
            advance(600, function (i) {
                if (i % 240 === 0) {
                    const pose = s.cubePose();
                    check(Number.isFinite(pose.position.length() + s.hand.palmAngle) && pose.position.y > s.PALM_TOP &&
                        Math.hypot(pose.position.x, pose.position.z) < 0.05, 'The cube left the hand.', pose.position.asArray());
                    worstAlignment = Math.max(worstAlignment, Math.max.apply(null, s.stats.alignments.concat([0])));
                    worstSlip = Math.max(worstSlip, s.stats.largestSlip);
                    if (s.stats.solved > last) {
                        last = s.stats.solved;
                        solvedMoves += s.stats.moves;
                    }
                    // Between two moves the cube is one body: nothing has leaked.
                    if (!s.task.busy && s.cube.whole) {
                        check(JSON.stringify(counts()) === start, 'Auto Demo leaked objects.', [start, counts()]);
                    }
                }
            });
            check(s.stats.solved >= 5 && s.stats.failures === 0 && worstAlignment < s.MECHANISM.lock && worstSlip < 0.005,
                'Auto Demo did not run for ten minutes as intended.', [s.stats.solved, s.stats.failures, worstAlignment, worstSlip]);
            // The renderer holds no geometry of the cubes that are gone.
            s.draw();
            check(JSON.stringify(s.drawn()) === drawn, 'Auto Demo left geometries in the renderer.', [drawn, s.drawn()]);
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
                const now = JSON.stringify(counts().concat(s.drawn()));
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
                Math.abs(s.world.gravity() + s.GRAVITY) < 1e-6,
            'Reset did not restore the initial state.');
            results.push({ test: 'Twenty resets', counts: JSON.parse(state) });
        }

        // The viewer draws a wireframe for every body, at the size of its
        // collision shapes: the box that PhysX puts around them.
        {
            let smallestRatio = 1;
            let largestRatio = 1;
            const bodies = s.physicsBodies();
            for (const body of bodies) {
                const sizes = s.shapeSizes(body);
                sizes.shape.forEach(function (size, axis) {
                    if (size < 0.001) {
                        return;
                    }
                    smallestRatio = Math.min(smallestRatio, sizes.drawn[axis] / size);
                    largestRatio = Math.max(largestRatio, sizes.drawn[axis] / size);
                });
            }
            check(bodies.length === 20 && counts()[4] === bodies.length && smallestRatio > 0.95 && largestRatio < 1.05,
                'The viewer does not draw a collision shape at its size.', [bodies.length, counts(), smallestRatio, largestRatio]);
            results.push({ test: 'Size of the drawn physics shapes', bodies: bodies.length, smallestRatio: smallestRatio,
                largestRatio: largestRatio });
        }
        console.table(results);
        return results;
    } finally {
        s.SCENARIOS[0].gripForce = normalGrip;
        s.resetSimulation();
        s.startLoop();
    }
}
