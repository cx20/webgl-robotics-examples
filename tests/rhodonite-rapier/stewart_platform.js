// Run from the Rhodonite + Rapier Stewart Platform sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page. Points, poses and velocities are in the
// frame of the Babylon.js sample; Rapier and Rhodonite have Z mirrored.
export function runStewartPlatformTests() {
    const s = window.sample;
    const results = [];
    const K = StewartKinematics;
    const M = StewartMotion;
    const { TIME_STEP, GRAVITY, DEG, UPPER, REST, STOP_SECONDS, LEG_SPEED } = s;
    const { measuredLengths, physicalPose, poseError, largestLegForce, loads, setLoad, setBall, removeBall, ballLost,
        runProgram, runStage, resetSimulation, setDemo, setPhysicsShapes, setPaused, updateReadouts, worldPoint, toScene } = s;
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function advance(seconds, inspect) {
        for (let i = 0; i < Math.round(seconds / TIME_STEP); i++) {
            s.step();
            if (inspect && inspect(i) === true) {
                return (i + 1) * TIME_STEP;
            }
        }
        return seconds;
    }
    function input(id, value) {
        const element = document.getElementById(id);
        element.value = value;
        element.dispatchEvent(new Event(element.tagName === 'SELECT' ? 'change' : 'input', { bubbles: true }));
    }
    // A fresh scene without the Auto Demo.
    function resetForTest() {
        resetSimulation();
        setDemo(false);
        setPhysicsShapes(false);
    }
    // Runs until the program and its last motion have ended.
    function finish(seconds, inspect) {
        return advance(seconds, function () {
            if (inspect) {
                inspect();
            }
            return !s.task.busy && !s.motion;
        });
    }
    function stageIndex(key) {
        return M.stages.findIndex(function (stage) { return stage.key === key; });
    }
    function move(values, seconds) {
        runProgram('manual', [M.move(values, seconds || 1, 'test move')]);
        finish(15);
        advance(0.5);
    }
    // Random numbers that are the same in every run.
    let seed = 12345;
    function random() {
        seed = (seed * 1103515245 + 12345) % 2147483648;
        return seed / 2147483648;
    }
    function randomCoords(share) {
        return { x: share * 0.05 * (2 * random() - 1), y: K.home.y + share * 0.03 * (2 * random() - 1),
            z: share * 0.05 * (2 * random() - 1), roll: share * 6 * (2 * random() - 1),
            pitch: share * 6 * (2 * random() - 1), yaw: share * 10 * (2 * random() - 1) };
    }
    function distance(a, b) {
        return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    }
    function pointDistance(a, b) {
        return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
    }
    function length(v) {
        return Math.hypot(v.x, v.y, v.z);
    }
    // Rapier counts its bodies, colliders and joints; Rhodonite the entities of the page and of its render pass, and
    // the physics shapes that are drawn.
    function counts() {
        return s.counts();
    }
    function finite(record) {
        return Number.isFinite(length(record.body.translation()));
    }

    s.stopLoop();
    try {
        // The modules of the page are those of the stack.
        {
            const imports = JSON.parse(document.querySelector('script[type="importmap"]').textContent).imports;
            check(imports.rhodonite.includes('rhodonite@' + s.RHODONITE_VERSION + '/') &&
                imports.rapier3d.includes('rapier3d-compat@' + s.RAPIER_VERSION + '/'),
            'Rhodonite and Rapier versions are not pinned.', imports);
            check(['WebGPU', 'WebGL 2'].includes(s.renderer) && document.getElementById('status').textContent.startsWith(s.renderer),
                'The renderer is not reported.', s.renderer);
            results.push({ test: 'Versions and renderer', rhodonite: s.RHODONITE_VERSION, rapier: s.RAPIER_VERSION, renderer: s.renderer });
        }

        // Kinematics: rotations, leg lengths, the pose from the leg lengths, and the forces of the legs.
        {
            const home = K.pose(K.home);
            const legs = K.legs(home);
            const length = Math.hypot(0.55 * Math.cos(10 * DEG) - 0.35 * Math.cos(48 * DEG),
                0.55 * Math.sin(10 * DEG) - 0.35 * Math.sin(48 * DEG), 0.70);
            check(K.base.length === 6 && K.plate.length === 6 && legs.lengths.every(function (value) {
                return Math.abs(value - length) < 1e-12;
            }) && K.inverse(home).reachable, 'The legs at home are wrong.', legs.lengths);
            // A positive roll lowers the side of +Z, a positive pitch lifts the side of +X, and a positive yaw turns
            // the X axis of the plate toward -Z.
            const rolled = K.rotate(K.fromEuler(10, 0, 0), [0, 0, 1]);
            const pitched = K.rotate(K.fromEuler(0, 10, 0), [1, 0, 0]);
            const yawed = K.rotate(K.fromEuler(0, 0, 10), [1, 0, 0]);
            check(Math.abs(rolled[1] + Math.sin(10 * DEG)) < 1e-12 && Math.abs(pitched[1] - Math.sin(10 * DEG)) < 1e-12 &&
                Math.abs(yawed[2] + Math.sin(10 * DEG)) < 1e-12, 'The directions of roll, pitch and yaw are wrong.',
            [rolled, pitched, yawed]);
            let worstEuler = 0;
            let worstPose = 0;
            let worstAngle = 0;
            let mostSteps = 0;
            let worstJacobian = 0;
            let worstBalance = 0;
            for (let trial = 0; trial < 200; trial++) {
                const coords = randomCoords(1);
                const target = K.pose(coords);
                const back = K.coordinates(target);
                M.KEYS.forEach(function (key) { worstEuler = Math.max(worstEuler, Math.abs(back[key] - coords[key])); });
                const answer = K.inverse(target);
                check(answer.reachable, 'A pose inside the workspace is out of reach.', [coords, answer.reason]);
                K.legs(target).anchors.forEach(function (anchor, index) {
                    check(Math.abs(distance(anchor, K.base[index]) - answer.lengths[index]) < 1e-12, 'A leg length is wrong.');
                });
                // Forward kinematics from home find the pose again.
                const found = K.forward(answer.lengths);
                check(found.converged, 'The forward kinematics did not find a pose.', [coords, found.residual]);
                worstPose = Math.max(worstPose, distance(found.pose.position, target.position));
                worstAngle = Math.max(worstAngle, K.angleBetween(found.pose.rotation, target.rotation));
                mostSteps = Math.max(mostSteps, found.iterations);
                if (trial < 20) {
                    // The Jacobian is the change of the leg lengths with the pose.
                    const rows = K.jacobian(target);
                    const small = 1e-6;
                    for (let column = 0; column < 6; column++) {
                        const moved = { position: target.position.slice(), rotation: target.rotation };
                        if (column < 3) {
                            moved.position[column] += small;
                        } else {
                            const axis = [0, 0, 0];
                            axis[column - 3] = 1;
                            moved.rotation = K.multiply(K.axisAngle(axis, small / DEG), target.rotation);
                        }
                        const changed = K.legs(moved).lengths;
                        rows.forEach(function (row, index) {
                            worstJacobian = Math.max(worstJacobian, Math.abs((changed[index] - answer.lengths[index]) / small - row[column]));
                        });
                    }
                    // The forces of the legs carry the weights: their sum is the weight, and their moments
                    // about the middle of the plate are that of the weight.
                    const loads = [{ mass: 5, at: [0, 0, 0] }, { mass: 20, at: [0.1 * random(), 0.08, 0.1 * random()] }];
                    const forces = K.legForces(target, loads, GRAVITY);
                    const state = K.legs(target);
                    const sum = [0, 0, 0, 0, 0, 0];
                    forces.forEach(function (force, index) {
                        const direction = state.directions[index];
                        const arm = state.arms[index];
                        const moment = [arm[1] * direction[2] - arm[2] * direction[1], arm[2] * direction[0] - arm[0] * direction[2],
                            arm[0] * direction[1] - arm[1] * direction[0]];
                        for (let k = 0; k < 3; k++) {
                            sum[k] += force * direction[k];
                            sum[k + 3] += force * moment[k];
                        }
                    });
                    const arm = K.rotate(target.rotation, loads[1].at);
                    const weight = 20 * GRAVITY;
                    const expected = [0, 25 * GRAVITY, 0, -arm[2] * weight, 0, arm[0] * weight];
                    expected.forEach(function (value, index) { worstBalance = Math.max(worstBalance, Math.abs(sum[index] - value)); });
                }
            }
            check(worstEuler < 1e-9 && worstPose < 1e-9 && worstAngle < 1e-5 && mostSteps <= 6 && worstJacobian < 1e-5 &&
                worstBalance < 1e-9, 'The kinematics do not agree with themselves.',
            [worstEuler, worstPose, worstAngle, mostSteps, worstJacobian, worstBalance]);
            // At home six legs share the weight evenly.
            const even = K.legForces(home, [{ mass: 30, at: [0, 0, 0] }], GRAVITY);
            const share = 30 * GRAVITY / (6 * 0.70 / length);
            check(even.every(function (force) { return Math.abs(force - share) < 1e-9; }), 'The legs at home do not share the weight.', even);
            // Poses that the legs cannot reach.
            const far = K.inverse(K.pose(M.at({ x: 0.3 })));
            const low = K.inverse(K.pose(M.at({ y: 0.5 })));
            const reason = function (answer, outside) {
                const index = answer.lengths.findIndex(outside);
                return 'Leg ' + (index + 1) + ' would be ' + Math.round(answer.lengths[index] * 1000) +
                    ' mm long; a leg is 640 to 920 mm long';
            };
            check(!far.reachable && far.reason === reason(far, function (value) { return value > 0.92; }) &&
                !low.reachable && low.reason === reason(low, function (value) { return value < 0.64; }),
            'A pose out of reach is not refused with its reason.', [far.reason, low.reason]);
            check(K.solve([[1, 2], [2, 4]], [1, 2]) === null && K.solve([[2, 0], [0, 4]], [2, 4]).join() === '1,1',
                'The equations are not solved as they should be.');
            results.push({ test: 'Kinematics', homeLength: length, forwardPose: worstPose, forwardAngle: worstAngle,
                forwardSteps: mostSteps, jacobian: worstJacobian, balance: worstBalance });
        }

        // Motions: moves, the ride, the circle of the ball and its control.
        {
            const from = M.at({ x: 0.05, roll: 4 });
            const to = M.at({ z: -0.06, yaw: 12 });
            check(JSON.stringify(M.moving(from, to, 0, 2)) === JSON.stringify(from) &&
                JSON.stringify(M.moving(from, to, 2, 2)) === JSON.stringify(to) &&
                Math.abs(M.moving(from, to, 1, 2).x - 0.025) < 1e-12 && Math.abs(M.moving(from, to, 1, 2).yaw - 6) < 1e-12 &&
                Math.abs(M.moving(from, to, 0.001, 2).x - 0.05) < 1e-9, 'A move between two poses is wrong.');
            // The ride starts and ends at home, is in reach all the way, and uses all six freedoms.
            const ranges = {};
            let previous = K.inverse(K.pose(M.ride(0))).lengths;
            let fastest = 0;
            for (let time = 0; time <= M.RIDE.seconds + 1e-9; time += TIME_STEP) {
                const coords = M.ride(time);
                const answer = K.inverse(K.pose(coords));
                check(answer.reachable, 'The ride leaves the reach of the legs.', [time, answer.reason]);
                answer.lengths.forEach(function (value, index) {
                    fastest = Math.max(fastest, Math.abs(value - previous[index]) / TIME_STEP);
                });
                previous = answer.lengths;
                M.KEYS.forEach(function (key) {
                    ranges[key] = ranges[key] || [Infinity, -Infinity];
                    ranges[key] = [Math.min(ranges[key][0], coords[key]), Math.max(ranges[key][1], coords[key])];
                });
            }
            check(JSON.stringify(M.ride(0)) === JSON.stringify(M.at({})) && M.KEYS.every(function (key) {
                return Math.abs(M.ride(M.RIDE.seconds)[key] - K.home[key]) < 1e-12;
            }) && ranges.x[1] - ranges.x[0] > 0.1 && ranges.z[1] - ranges.z[0] > 0.1 && ranges.y[1] - ranges.y[0] > 0.05 &&
                ranges.roll[1] - ranges.roll[0] > 14 && ranges.pitch[1] - ranges.pitch[0] > 14 && ranges.yaw[1] - ranges.yaw[0] > 15 &&
                fastest < LEG_SPEED, 'The ride is not what it should be.', [ranges, fastest]);
            // Every move of every program is in reach.
            let moves = 0;
            for (const stage of M.stages) {
                let coords = M.at({});
                for (const step of stage.program()) {
                    if (step.op === 'move') {
                        for (let share = 0; share <= 1; share += 0.05) {
                            const answer = K.inverse(K.pose(M.blend(coords, step.pose, share)));
                            check(answer.reachable, 'A move of a program is out of reach.', [stage.key, step.label, answer.reason]);
                        }
                        coords = step.pose;
                        moves++;
                    }
                }
            }
            // The circle of the ball grows from the middle and closes into it.
            const total = M.CIRCLE.period * M.CIRCLE.laps;
            const middle = M.circleTarget(total / 2);
            const later = M.circleTarget(total / 2 + 0.001);
            check(Math.hypot.apply(null, M.circleTarget(0).position) < 1e-12 && Math.hypot.apply(null, M.circleTarget(total).position) < 1e-12 &&
                Math.abs(Math.hypot.apply(null, middle.position) - M.CIRCLE.radius) < 1e-9 &&
                Math.abs(Math.hypot.apply(null, middle.velocity) - 2 * Math.PI * M.CIRCLE.radius / M.CIRCLE.period) < 1e-6 &&
                Math.abs((later.position[0] - middle.position[0]) / 0.001 - middle.velocity[0]) < 1e-3 &&
                Math.abs(Math.hypot.apply(null, middle.acceleration) - Math.pow(2 * Math.PI / M.CIRCLE.period, 2) * M.CIRCLE.radius) < 1e-3,
            'The circle of the ball is wrong.', middle);
            // The tilt leads the ball: the plate slopes down toward the target.
            const toX = M.ballTilt([0.05, 0], [0, 0], null);
            const toZ = M.ballTilt([0, 0.05], [0, 0], null);
            const braking = M.ballTilt([0, 0], [-0.1, 0], null);
            const most = M.ballTilt([0.4, 0.3], [0, 0], null);
            const slope = Math.asin(M.CONTROL.frequency * M.CONTROL.frequency * 0.05 / (M.ROLLING * GRAVITY)) / DEG;
            const normal = function (tilt) { return K.rotate(K.fromEuler(tilt.roll, tilt.pitch, 0), [0, 1, 0]); };
            check(Math.abs(toX.pitch + slope) < 1e-9 && toX.roll === 0 && normal(toX)[0] > 0 &&
                Math.abs(toZ.roll - slope) < 1e-9 && Math.abs(toZ.pitch) < 1e-12 && normal(toZ)[2] > 0 &&
                braking.pitch > 0 && Math.abs(Math.hypot(Math.sin(most.roll * DEG), Math.sin(most.pitch * DEG)) -
                    Math.sin(M.CONTROL.tilt * DEG)) < 1e-9 && most.roll / most.pitch < 0,
            'The tilt does not lead the ball to its target.', [toX, toZ, braking, most]);
            // A ball that lies still off its target is pushed harder with time; the push fades when it rolls.
            const memory = { push: [0, 0] };
            const first = M.ballTilt([0.02, 0], [0, 0], null, memory, 0, 0.5);
            const second = M.ballTilt([0.02, 0], [0, 0], null, memory, 0, 0.5);
            const pushed = memory.push[0];
            M.ballTilt([0.02, 0], [0, 0], null, memory, 0.1, 0.15);
            const near = { push: [0, 0] };
            M.ballTilt([0.005, 0], [0, 0], null, near, 0, 1);
            check(second.pitch < first.pitch && first.pitch < M.ballTilt([0.02, 0], [0, 0], null).pitch &&
                Math.abs(pushed - M.CONTROL.push * 0.02) < 1e-12 && Math.abs(memory.push[0] - pushed / 2) < 1e-12 &&
                near.push[0] === 0, 'A ball at rest off its target is not pushed.', [first, second, memory, near]);
            results.push({ test: 'Motions', fastestLegOnRide: fastest, moves: moves, slopeAt50mm: slope });
        }

        // The program runner, with handlers that only record.
        {
            const calls = [];
            let refuse = '';
            const runner = new StewartTask({
                move: function (step) { calls.push('move ' + step.label); return refuse; },
                pattern: function (step) { calls.push('pattern ' + step.name); },
                ball: function (step) { calls.push(step.drop ? 'ball on' : 'ball off'); },
                balance: function (step) { calls.push('balance ' + step.target); },
                push: function () { calls.push('push'); },
                load: function (step) { calls.push('load ' + step.mass); },
                mark: function (name) { calls.push('mark ' + name); },
                failed: function (reason) { calls.push('failed ' + reason); }
            });
            const context = { ready: false, off: false, ballLost: false, ballAtRest: false };
            const program = M.stages[stageIndex('ball')].program();
            runner.run(program);
            check(runner.busy && runner.index === 1 && calls.join() === 'mark begin,move Home', 'The program did not start.', calls);
            runner.update(2, context);
            check(runner.index === 1, 'A move ended before the plate was at rest.');
            context.ready = true;
            runner.update(TIME_STEP, context);
            runner.update(TIME_STEP, context);
            check(runner.index === 3 && calls.slice(2).join() === 'ball on,balance center', 'The ball was not put on the plate.', calls);
            runner.update(3, context);
            check(runner.index === 3, 'The circle began before the ball was at rest.');
            context.ballAtRest = true;
            runner.update(TIME_STEP, context);
            runner.update(TIME_STEP, context);
            check(runner.index === 6 && calls.slice(4).join() === 'mark centered,push,balance center', 'The ball was not pushed.', calls);
            runner.update(1.1, context);
            check(runner.index === 8 && calls.slice(7).join() === 'mark recovered,balance circle', 'The circle did not begin.', calls);
            runner.update(M.CIRCLE.period * M.CIRCLE.laps - 0.1, context);
            check(runner.index === 8, 'The circle ended early.');
            runner.update(0.2, context);
            runner.update(1.1, context);
            runner.update(TIME_STEP, context);
            check(runner.index === 12 && calls.slice(9).join() === 'mark circled,balance center,ball off,move Home',
                'The program did not finish the ball.', calls);
            runner.update(1, context);
            check(runner.state === 'DONE' && runner.step === null, 'The program did not end.');
            // The plate far from its command, a lost ball, a refused move, and what does not come to rest.
            runner.run(program);
            context.off = true;
            runner.update(0.2, context);
            check(runner.busy, 'A short time off the command ended the program.');
            runner.update(0.2, context);
            check(runner.state === 'FAILED' && runner.failure === 'The plate does not follow its command' &&
                calls[calls.length - 1] === 'failed The plate does not follow its command', 'A plate off its command did not end the program.');
            context.off = false;
            runner.run(program);
            context.ballLost = true;
            runner.update(TIME_STEP, context);
            check(runner.failure === 'The ball left the plate', 'A lost ball did not end the program.');
            context.ballLost = false;
            refuse = 'Leg 1 would be too long';
            runner.run(program);
            check(runner.state === 'FAILED' && runner.failure === 'Leg 1 would be too long', 'A refused move did not end the program.');
            refuse = '';
            context.ready = false;
            runner.run(program);
            runner.update(0.5 + StewartTask.SETTLE_TIMEOUT + 0.1, context);
            check(runner.failure === 'The plate did not come to rest', 'A plate that does not rest did not end the program.');
            context.ready = true;
            context.ballAtRest = false;
            runner.run(program);
            runner.update(1, context);
            runner.update(TIME_STEP, context);
            runner.update(1.5 + StewartTask.BALL_TIMEOUT + 0.1, context);
            check(runner.failure === 'The ball did not come to rest in the middle', 'A ball that does not rest did not end the program.',
                [runner.state, runner.index, runner.failure]);
            runner.run(program);
            runner.stop();
            check(runner.state === 'IDLE' && !runner.busy, 'A stopped program still runs.');
            results.push({ test: 'Program runner', steps: program.length });
        }

        // The platform at rest: legs, pose, forward kinematics and masses.
        {
            resetForTest();
            advance(2);
            const measured = measuredLengths();
            const error = poseError();
            const following = Math.max.apply(null, measured.map(function (value, index) {
                return Math.abs(value - s.robot.legs[index].command);
            }));
            check(following < 0.0001 && error.distance < 0.0002 && error.angle < 0.01 && s.plateSpeed < 0.0005,
                'The plate does not rest at home.', [measured, error, following]);
            check(s.stats.forward.converged && s.stats.forward.distance < 0.0002 && s.stats.forward.angle < 0.01 &&
                s.stats.forward.iterations <= 2, 'The forward kinematics do not find the pose of the plate.', s.stats.forward);
            const masses = s.robot.bodies.map(function (record) { return record.body.mass(); });
            check(s.robot.bodies.length === 14 && s.robot.joints.length === 18 && s.robot.base.body.isFixed() && Math.abs(masses[1] - 5) < 1e-5 &&
                Math.abs(masses[2] - 1) < 1e-5 && Math.abs(masses[3] - 0.5) < 1e-5 && largestLegForce().force < 20,
            'The bodies of the platform are wrong.', masses);
            // The ends of the legs are at the joints of the base and of the plate.
            const pose = physicalPose();
            const anchors = K.legs(pose).anchors;
            let worstJoint = 0;
            s.robot.legs.forEach(function (leg, index) {
                const foot = worldPoint(leg.lower.body, leg.foot);
                const head = worldPoint(leg.upper.body, leg.head);
                worstJoint = Math.max(worstJoint, pointDistance(foot, toScene(K.base[index])), pointDistance(head, toScene(anchors[index])));
            });
            check(worstJoint < 0.0005, 'A joint of a leg is not where it belongs.', worstJoint);
            // Rapier and Rhodonite have Z mirrored: the first leg stands at +Z in the frame of the sample, at -Z in
            // Rapier, and its mesh is where its body is.
            s.draw();
            const tube = s.robot.legs[0].lower;
            const native = tube.body.translation();
            const drawn = tube.mesh.position;
            check(K.base[0][2] > 0.05 && native.z < -0.05 && Math.abs(drawn.x - native.x) + Math.abs(drawn.y - native.y) +
                Math.abs(drawn.z - native.z) < 1e-6, 'The frames of Rapier and Rhodonite are not mirrored as they should be.',
            [native, [drawn.x, drawn.y, drawn.z]]);
            results.push({ test: 'Platform at rest', following: following, poseError: error.distance, forward: s.stats.forward.distance,
                worstJoint: worstJoint });
        }

        // The physics shapes: every collider is drawn as the wireframe of its shape, at its place, and so is the
        // mesh of every body.
        {
            resetForTest();
            setBall({ drop: [0, 0] });
            advance(0.1);
            setPhysicsShapes(true);
            s.draw();
            // The box around a box of half sizes `half`, turned by q, at `position` (Rapier frame).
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
            const boxOf = function (entity) {
                const box = entity.getSceneGraph().worldMergedAABB;
                return [box.minPoint.x, box.minPoint.y, box.minPoint.z, box.maxPoint.x, box.maxPoint.y, box.maxPoint.z];
            };
            const apart = function (a, b) {
                return Math.max.apply(null, a.map(function (value, index) { return Math.abs(value - b[index]); }));
            };
            let worstMesh = 0;
            let worstShape = 0;
            let bodiesDrawn = 0;
            for (const entry of s.drawnBodies()) {
                const shape = entry.collider.shape;
                const half = shape.halfExtents ? [shape.halfExtents.x, shape.halfExtents.y, shape.halfExtents.z]
                    : [shape.radius, shape.halfHeight === undefined ? shape.radius : shape.halfHeight, shape.radius];
                const bounds = boundsOf(entry.collider.translation(), entry.collider.rotation(), half);
                const mesh = apart(boxOf(entry.mesh), bounds);
                const wireframe = apart(boxOf(entry.overlay), bounds);
                check(mesh < 0.002 && wireframe < 0.002, 'A body is not drawn at the size of its collider.', [entry.name, mesh, wireframe]);
                worstMesh = Math.max(worstMesh, mesh);
                worstShape = Math.max(worstShape, wireframe);
                bodiesDrawn++;
            }
            // The floor is a shape too.
            check(bodiesDrawn === 15 && s.visibleOverlays() === 16, 'Not every body has a physics shape to draw.',
                [bodiesDrawn, s.visibleOverlays()]);
            setPhysicsShapes(false);
            const hidden = s.visibleOverlays();
            removeBall();
            check(hidden === 0 && s.visibleOverlays() === 0 && s.ball === null, 'The physics shapes were not hidden.');
            results.push({ test: 'Physics shapes', bodiesDrawn: bodiesDrawn, worstMeshMillimeters: worstMesh * 1000,
                worstShapeMillimeters: worstShape * 1000 });
        }

        // Stage 1 and 2: one freedom after the other.
        {
            const sweep = function (key, sizes) {
                resetForTest();
                advance(1);
                const seen = [];
                runStage(stageIndex(key));
                finish(60, function () {
                    if (s.stats.poses.length > seen.length) {
                        seen.push(K.coordinates(physicalPose()));
                    }
                });
                check(s.task.state === 'DONE' && s.stats.poses.length === 6, 'A stage of single freedoms did not end.', [key, s.task.failure]);
                // At each end only the freedom that was asked for has changed.
                let worstOther = 0;
                seen.forEach(function (coords, index) {
                    const moved = s.stats.poses[index].key;
                    const sign = index % 2 === 0 ? 1 : -1;
                    M.KEYS.forEach(function (name) {
                        const expected = K.home[name] + (name === moved ? sign * sizes[moved] : 0);
                        const scale = ['x', 'y', 'z'].includes(name) ? 1 : 0.01;
                        worstOther = Math.max(worstOther, Math.abs(coords[name] - expected) * scale);
                    });
                });
                const result = s.stats.stages[key];
                check(worstOther < 0.0003 && result.distance < 0.0006 && result.angle < 0.1 &&
                    s.stats.poses.every(function (entry) { return entry.distance < 0.0003 && entry.angle < 0.06; }),
                'The plate does not follow one freedom at a time.', [key, worstOther, result, s.stats.poses]);
                return { seconds: result.seconds, distance: result.distance, angle: result.angle, worstOther: worstOther };
            };
            const translations = sweep('translations', { x: 0.10, z: 0.10, y: 0.08 });
            const rotations = sweep('rotations', { roll: 12, pitch: 12, yaw: 20 });
            results.push({ test: 'Single freedoms', translations: translations, rotations: rotations });
        }

        // Stage 3: all six freedoms at once, and the forward kinematics on the way.
        {
            resetForTest();
            advance(1);
            s.stats.largestForward = { distance: 0, angle: 0, iterations: 0 };
            const ranges = {};
            let worstLeg = 0;
            runStage(stageIndex('ride'));
            finish(60, function () {
                const coords = K.coordinates(physicalPose());
                M.KEYS.forEach(function (key) {
                    ranges[key] = ranges[key] || [Infinity, -Infinity];
                    ranges[key] = [Math.min(ranges[key][0], coords[key]), Math.max(ranges[key][1], coords[key])];
                });
                worstLeg = Math.max(worstLeg, Math.max.apply(null, s.robot.following.map(Math.abs)));
            });
            const result = s.stats.stages.ride;
            check(s.task.state === 'DONE' && result.distance < 0.0006 && result.angle < 0.1 && worstLeg < 0.0015 &&
                ranges.x[1] - ranges.x[0] > 0.1 && ranges.z[1] - ranges.z[0] > 0.1 && ranges.y[1] - ranges.y[0] > 0.05 &&
                ranges.roll[1] - ranges.roll[0] > 14 && ranges.pitch[1] - ranges.pitch[0] > 14 && ranges.yaw[1] - ranges.yaw[0] > 15,
            'The plate does not follow the ride.', [s.task.failure, result, worstLeg, ranges]);
            check(s.stats.largestForward.distance < 0.0005 && s.stats.largestForward.angle < 0.1 && s.stats.largestForward.iterations <= 4 &&
                s.stats.largestForward.iterations >= 2, 'The forward kinematics do not follow the plate.', s.stats.largestForward);
            results.push({ test: 'Ride', seconds: result.seconds, distance: result.distance, angle: result.angle, worstLeg: worstLeg,
                forward: s.stats.largestForward });
        }

        // Stage 4: the ball on the plate.
        {
            resetForTest();
            advance(1);
            let largestTilt = 0;
            const rolling = [];
            const radii = [];
            runStage(stageIndex('ball'));
            finish(90, function () {
                const coords = K.coordinates(physicalPose());
                largestTilt = Math.max(largestTilt, Math.hypot(coords.roll, coords.pitch));
                if (s.ball && s.motion && s.motion.kind === 'balance' && s.motion.target === 'circle' && s.motion.elapsed > 2.5 &&
                    s.motion.elapsed < M.CIRCLE.period * M.CIRCLE.laps - 2.5) {
                    // The ball rolls: its spin times its radius is its speed on the plate.
                    rolling.push(length(s.ballAngularVelocity()) * M.BALL.radius /
                        Math.hypot(s.ball.velocity[0], s.ball.velocity[1]));
                    radii.push(Math.hypot(s.ball.position[0], s.ball.position[1]));
                }
            });
            const mean = function (list) { return list.reduce(function (sum, value) { return sum + value; }, 0) / list.length; };
            check(s.task.state === 'DONE' && s.ball === null && s.stats.ball.circled && s.stats.ball.centerSeconds < 6 &&
                s.stats.ball.centerDistance < REST.distance && s.stats.ball.largestOnCircle < 0.02 &&
                Math.abs(mean(radii) - M.CIRCLE.radius) < 0.008 && Math.abs(mean(rolling) - 1) < 0.1 &&
                largestTilt < M.CONTROL.tilt + 0.5 && largestTilt > 3,
            'The ball is not led as it should be.', [s.task.failure, s.stats.ball, mean(radii), mean(rolling), largestTilt]);
            const result = s.stats.stages.ball;
            // The push sent the ball away, and the plate led it back.
            check(s.stats.ball.pushExcursion > 0.03 && s.stats.ball.pushExcursion < 0.2 && s.stats.ball.recoverSeconds < 8,
                'The ball was not led back after its push.', s.stats.ball);
            results.push({ test: 'Ball on the plate', seconds: result.seconds, centerSeconds: s.stats.ball.centerSeconds,
                centerDistance: s.stats.ball.centerDistance, pushExcursion: s.stats.ball.pushExcursion,
                recoverSeconds: s.stats.ball.recoverSeconds, largestOnCircle: s.stats.ball.largestOnCircle, meanRadius: mean(radii),
                rolling: mean(rolling), largestTilt: largestTilt });
        }

        // The ball is a free body. On a fixed slope it rolls as the theory says, and without the control it leaves the plate.
        {
            resetForTest();
            advance(1);
            const onSlope = function (tilt) {
                move({ pitch: -tilt });
                setBall({ drop: [-0.3, 0] });
                // Rapier moves the ball: its body is dynamic, and the page only reads its pose.
                check(s.ball.body.bodyType() === s.RAPIER.RigidBodyType.Dynamic && s.ball.body.isDynamic(), 'The ball is not a free body.');
                advance(0.3);
                const before = length(s.ballVelocity());
                const high = s.ballPosition().y;
                const start = s.ball.position.slice();
                advance(0.4);
                const after = length(s.ballVelocity());
                const gained = 0.7 * (after * after - before * before) / GRAVITY;
                // The height lost along the slope: the distance that the ball rolled on the plate, times the slope.
                const rolled = Math.hypot(s.ball.position[0] - start[0], s.ball.position[1] - start[1]) * Math.sin(tilt * DEG);
                const measured = {
                    acceleration: (after - before) / 0.4,
                    // A ball that rolls without slipping: 5/7 of the slope drives it, its spin times its radius is its
                    // speed, and the height that it loses is its energy of 7/10 m v^2.
                    ideal: M.ROLLING * GRAVITY * Math.sin(tilt * DEG),
                    rolling: after > 0 ? length(s.ballAngularVelocity()) * M.BALL.radius / after : 0,
                    energy: after > 0 ? gained / (high - s.ballPosition().y) : 0,
                    energyAlongSlope: after > 0 ? gained / rolled : 0
                };
                removeBall();
                return measured;
            };
            const steep = onSlope(8);
            const middle = onSlope(6);
            const gentle = onSlope(1);
            // Havok brakes a body that touches another and is slower than 0.1 m/s: on 1 deg its ball stays where it is,
            // and on the level plate its slow ball stops while a fast one rolls on. Rapier has no such brake: on 1 deg
            // the ball rolls as the theory says, as on the steeper slopes, and a slow ball rolls on like a fast one.
            // The contact of Rapier is a spring: the ball sank a further 0.07 mm into the plate while it sped up on
            // 1 deg, where it loses only 0.42 mm of height in the 0.4 s, so there its energy is weighed against the
            // height lost along the slope; its centre lost 8 % more.
            for (const slope of [steep, middle, gentle]) {
                check(Math.abs(slope.acceleration / slope.ideal - 1) < 0.01 && Math.abs(slope.rolling - 1) < 0.005 &&
                    Math.abs(slope.energyAlongSlope - 1) < 0.01 && (slope === gentle || Math.abs(slope.energy - 1) < 0.01),
                'The ball does not roll as the theory says.', slope);
            }
            move({});
            const coast = function (speed, seconds) {
                setBall({ drop: [-0.3, 0] });
                advance(0.25);
                s.setBallVelocity({ x: speed, y: 0, z: 0 }, { x: 0, y: 0, z: -speed / M.BALL.radius });
                advance(seconds);
                const braking = (speed - s.ballVelocity().x) / seconds;
                removeBall();
                return braking;
            };
            const fast = coast(0.3, 1);
            const justFast = coast(0.11, 1);
            const slow = coast(0.09, 0.2);
            check(fast < 0.005 && justFast < 0.005 && Math.abs(slow) < 0.005, 'A ball on the level plate does not roll on.',
                [fast, justFast, slow]);
            // On a plate that keeps its tilt, nothing holds the ball: it rolls off and falls.
            move({ pitch: -6 });
            setBall({ drop: [0, 0] });
            const fell = advance(5, function () { return ballLost() && s.ballPosition().y < 0.3; });
            const where = s.ballPosition();
            check(fell < 3 && ballLost(), 'The ball did not roll off a plate that keeps its tilt.', [fell, [where.x, where.y, where.z]]);
            removeBall();
            results.push({ test: 'A free ball', at8Degrees: steep, at6Degrees: middle, at1Degree: gentle,
                brakingAt300mm: fast, brakingAt110mm: justFast, brakingAt90mm: slow, secondsToFall: fell });
        }

        // Stage 5: a load that is too heavy for the legs at the edge, and what the legs can hold at home.
        {
            resetForTest();
            advance(1);
            let lowest = Infinity;
            runStage(stageIndex('load'));
            finish(60);
            advance(1.5, function () { lowest = Math.min(lowest, physicalPose().position[1]); });
            const there = K.legForces(K.pose(M.at(M.HEAVY.pose)), loads(), GRAVITY);
            const atHome = s.stats.load.force.force;
            check(s.task.state === 'FAILED' && s.task.failure === 'The plate does not follow its command' && s.stats.failures === 0 &&
                s.loadMass === M.HEAVY.mass && s.stats.load.mass === M.HEAVY.mass && s.stats.load.distance < 0.0006 &&
                s.stats.load.force.force < M.LEG.force && s.stats.load.force.force > 0.7 * M.LEG.force &&
                Math.max.apply(null, there) > M.LEG.force && lowest < M.HEAVY.pose.y - 0.03 &&
                /^Failed, as it should: The plate does not follow its command\. Leg \d needs 1[2-4]\d N to hold the plate there, and its motor has 120 N\.$/.test(s.message),
            'The heavy load did not make the plate sag.', [s.task.state, s.task.failure, s.stats.load, there, lowest, s.message]);
            // A lighter load is carried there and back.
            resetForTest();
            advance(1);
            const program = M.stages[stageIndex('load')].program();
            program.forEach(function (step) {
                if (step.op === 'load' && step.mass > 0) {
                    step.mass = 30;
                }
            });
            runProgram('load', program);
            finish(60);
            check(s.task.state === 'DONE' && s.loadMass === 0 && s.stats.stages.load.distance < 0.001 && !s.stats.stages.load.failed,
                'A lighter load was not carried.', [s.task.failure, s.stats.stages.load]);
            // At home the legs hold what the statics say: 120 N a leg carry 65.7 kg in all.
            const limit = 6 * M.LEG.force * (0.70 / K.legs(K.pose(K.home)).lengths[0]) / GRAVITY - (M.PLATE.mass + 6 * UPPER.mass);
            const sagWith = function (mass) {
                resetForTest();
                advance(0.5);
                setLoad(mass);
                advance(3);
                return K.home.y - physicalPose().position[1];
            };
            const held = sagWith(Math.floor(limit) - 4);
            const sunk = sagWith(Math.ceil(limit) + 4);
            check(held < 0.001 && sunk > 0.03, 'The legs do not hold what the statics say.', [limit, held, sunk]);
            results.push({ test: 'Load', forceAtHome: atHome, largestForceThere: Math.max.apply(null, there),
                lowest: lowest, loadLimitAtHome: limit, sagBelowLimit: held, sagAboveLimit: sunk });
        }

        // Manual moves, the fields of the target, and Stop Program.
        {
            resetForTest();
            advance(1);
            updateReadouts();
            const disabled = function (id) { return document.getElementById(id).disabled; };
            check(!disabled('move') && !disabled('run') && !disabled('load') && document.getElementById('reach').textContent === 'Reachable' &&
                document.getElementById('demo-stage').textContent === 'Manual' && document.getElementById('target-y').value === '700',
            'The manual controls are not ready.');
            input('target-x', 60);
            input('target-z', -40);
            input('target-y', 730);
            input('target-roll', 5);
            input('target-pitch', -6);
            input('target-yaw', 10);
            document.getElementById('move').click();
            finish(20);
            advance(0.5);
            const reached = K.coordinates(physicalPose());
            check(s.task.state === 'DONE' && Math.abs(reached.x - 0.06) < 0.0003 && Math.abs(reached.z + 0.04) < 0.0003 &&
                Math.abs(reached.y - 0.73) < 0.0003 && Math.abs(reached.roll - 5) < 0.05 && Math.abs(reached.pitch + 6) < 0.05 &&
                Math.abs(reached.yaw - 10) < 0.05, 'Move Plate did not move the plate.', reached);
            const before = JSON.stringify(s.commandCoords);
            input('target-x', 300);
            check(document.getElementById('reach').textContent.startsWith('Out of reach. Leg '), 'The fields do not report a pose out of reach.',
                document.getElementById('reach').textContent);
            document.getElementById('move').click();
            advance(0.5);
            check(s.task.state === 'FAILED' && /^Leg \d would be 92\d mm long; a leg is 640 to 920 mm long$/.test(s.task.failure) &&
                s.stats.failures === 1 && s.message.startsWith('Failed: Leg ') && poseError().distance < 0.0005 &&
                Math.abs(K.coordinates(physicalPose()).x - 0.06) < 0.0005, 'A pose out of reach was not refused.', [s.task.failure, before]);
            document.getElementById('home').click();
            finish(20);
            check(s.task.state === 'DONE' && poseError().distance < 0.0003 && Math.abs(K.coordinates(physicalPose()).x) < 0.0003,
                'Home did not bring the plate home.');
            // A program from the list, stopped on its way: the plate slows down and rests.
            input('program', 'ride');
            document.getElementById('run').click();
            advance(4);
            updateReadouts();
            check(s.task.busy && s.programName === 'ride' && s.plateSpeed > 0.03 && disabled('move') && disabled('load') &&
                document.getElementById('run').textContent === 'Stop Program' &&
                document.getElementById('demo-stage').textContent === 'All six freedoms at once', 'Run Program did not start the ride.');
            document.getElementById('run').click();
            const stopping = finish(5);
            advance(0.5);
            updateReadouts();
            check(s.task.state === 'IDLE' && Math.abs(stopping - STOP_SECONDS) < 0.02 && s.plateSpeed < 0.002 && poseError().distance < 0.0005 &&
                !disabled('move') && document.getElementById('run').textContent === 'Run Program' && s.message === 'Stopped.',
            'Stop Program did not bring the plate to rest.', [s.task.state, stopping, s.plateSpeed]);
            // The load by hand.
            input('load', 20);
            advance(1);
            updateReadouts();
            check(s.loadMass === 20 && s.robot.load.getSceneGraph().isVisible && Math.abs(s.plateBodyMass() - 25) < 1e-4 &&
                document.getElementById('load-value').textContent === '20 kg' && poseError().distance < 0.001 &&
                document.getElementById('leg-force').textContent.endsWith(' N of 120 N, leg ' + largestLegForce().leg),
            'The load by hand is wrong.', [document.getElementById('leg-force').textContent, s.plateBodyMass()]);
            results.push({ test: 'Manual moves', stopSeconds: stopping });
        }

        // Pause and Step.
        {
            resetForTest();
            runStage(stageIndex('translations'));
            advance(0.5);
            setPaused(true);
            const ticks = s.physicsTicks;
            const lengths = measuredLengths().join();
            // Rendered frames do not step the physics while it is paused.
            for (let i = 0; i < 30; i++) {
                s.advanceFrame(1000 / 60);
            }
            check(s.physicsTicks === ticks && measuredLengths().join() === lengths && s.paused &&
                document.getElementById('pause').textContent === 'Resume', 'Pause did not stop the simulation.');
            document.getElementById('step').click();
            check(s.physicsTicks === ticks + 1 && s.paused && measuredLengths().join() !== lengths, 'Step did not advance one tick.');
            document.getElementById('pause').click();
            check(!s.paused && s.loopRunning, 'Resume did not restore physics.');
            setDemo(true);
            updateReadouts();
            check(s.autoDemo && !s.task.busy && document.getElementById('run').disabled && document.getElementById('move').disabled,
                'The manual controls work during the Auto Demo.');
            results.push({ test: 'Pause and Step' });
        }

        // Auto Demo: a whole loop and the first stage of the next.
        {
            resetSimulation();
            setPhysicsShapes(false);
            const order = [];
            let loopSeconds = 0;
            let ended = false;
            const seconds = advance(240, function () {
                check(s.robot.bodies.every(finite), 'A body diverged during the Auto Demo.');
                if (s.task.busy && order[order.length - 1] !== s.programName) {
                    order.push(s.programName);
                }
                if (s.stats.loops === 1 && !loopSeconds) {
                    loopSeconds = s.physicsTicks * TIME_STEP;
                }
                ended = s.stats.loops === 1 && order.length === 7;
                return ended;
            });
            check(ended && order.join() === 'translations,rotations,ride,ball,load,translations,rotations' && s.stats.failures === 0 &&
                s.stats.stages.load.failed && !s.stats.stages.ball.failed && s.loadMass === 0 && s.ball === null &&
                s.stats.stages.translations.distance < 0.0006,
            'The Auto Demo did not run its stages in a loop.', [order, s.stats.failures, s.stats.stages, seconds]);
            results.push({ test: 'Auto Demo loop', seconds: seconds, loopSeconds: loopSeconds });
        }

        // The result does not depend on the render frame rate.
        {
            const runs = [];
            for (const fps of [30, 60, 144]) {
                resetSimulation();
                setPhysicsShapes(false);
                for (let frame = 0; frame < fps * 30; frame++) {
                    s.advanceFrame(1000 / fps);
                }
                const pose = physicalPose();
                runs.push([s.physicsTicks, s.stats.poses.length].concat(pose.position, pose.rotation, measuredLengths(),
                    [s.stats.stages.translations.distance, s.stats.stages.rotations.distance, s.stats.stages.rotations.angle]));
            }
            const frameError = Math.max.apply(null, runs.map(function (run) {
                return run.length === runs[0].length ? Math.max.apply(null, run.map(function (value, index) {
                    return Math.abs(value - runs[0][index]);
                })) : Infinity;
            }));
            check(frameError < 1e-9, 'Physics depends on the render frame rate.', runs);
            results.push({ test: '30 / 60 / 144 FPS', maxDifference: frameError });
        }

        // Ten simulated minutes of Auto Demo.
        {
            resetSimulation();
            setPhysicsShapes(false);
            const start = JSON.stringify(counts());
            let worstDistance = 0;
            let worstAngle = 0;
            let worstBall = 0;
            let ballStages = 0;
            let last = '';
            advance(600, function (tick) {
                if (tick % 240 === 0) {
                    check(finite(s.robot.plate), 'The plate diverged.');
                    if (!s.ball) {
                        check(JSON.stringify(counts()) === start, 'Auto Demo leaked objects.', [start, counts()]);
                    }
                }
                if (s.task.busy && s.programName !== 'load') {
                    worstDistance = Math.max(worstDistance, s.stats.largestDistance);
                    worstAngle = Math.max(worstAngle, s.stats.largestAngle);
                }
                if (s.programName === 'ball' && !s.task.busy && last !== 'ball-done' && s.stats.ball.circled) {
                    worstBall = Math.max(worstBall, s.stats.ball.largestOnCircle);
                    ballStages++;
                    last = 'ball-done';
                } else if (s.programName !== 'ball') {
                    last = '';
                }
            });
            check(s.stats.loops >= 8 && s.stats.failures === 0 && ballStages >= 8 && worstBall < 0.02 && worstDistance < 0.002 && worstAngle < 1.5,
                'Auto Demo did not run for ten minutes as intended.', [s.stats.loops, s.stats.failures, ballStages, worstBall, worstDistance, worstAngle]);
            results.push({ test: 'Ten simulated minutes', loops: s.stats.loops, failures: s.stats.failures, ballStages: ballStages,
                worstBallOnCircle: worstBall, worstDistance: worstDistance, worstAngle: worstAngle });
        }

        // Twenty resets.
        {
            let state = null;
            for (let i = 0; i < 20; i++) {
                resetSimulation();
                advance(2);
                // counts() ends with the number of physics shapes that are drawn.
                const now = JSON.stringify(counts());
                state = state || now;
                check(state === now, 'Reset leaked objects.', [i, state, now]);
            }
            resetSimulation();
            check(s.autoDemo && !s.paused && s.loopRunning && s.physicsTicks === 0 && s.shapesVisible && s.demoStage === -1 &&
                s.loadMass === 0 && s.ball === null && s.motion === null && s.stats.loops === 0 && s.stats.failures === 0 &&
                s.task.state === 'IDLE' && JSON.stringify(s.commandCoords) === JSON.stringify(M.at({})) &&
                !s.robot.load.getSceneGraph().isVisible &&
                document.getElementById('demo').checked && document.getElementById('shapes').checked &&
                document.getElementById('load').value === '0' && document.getElementById('program').value === 'translations' &&
                // Rapier keeps the gravity as a 32-bit float.
                document.getElementById('target-y').value === '700' && Math.abs(s.world.gravity.y + GRAVITY) < 1e-5,
            'Reset did not restore the initial state.');
            results.push({ test: 'Twenty resets', counts: JSON.parse(state) });
        }
        console.table(results);
        return results;
    } finally {
        resetSimulation();
        s.startLoop();
    }
}
