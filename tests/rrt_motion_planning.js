// Run from the RRT Motion Planning sample's browser console; no test framework or build is required.
export function runRrtMotionPlanningTests() {
    const results = [];
    const A = ArmModel;
    const P = PathProcessing;
    const settings = PlanningWorld.planning;
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function near(a, b, tolerance) {
        return Math.abs(a - b) <= tolerance;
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
    // A fresh scene of a scenario, without the Auto Demo and with nothing drawn of the shapes.
    function resetFor(key) {
        scenario = key;
        setDemo(false);
        resetSimulation();
        setPhysicsShapes(false);
    }
    function run(inspect) {
        task.start(world().straight);
        advance(90, function () {
            if (inspect) {
                inspect();
            }
            return task.done;
        });
    }
    function distance3(a, b) {
        return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    }
    function randomAngles(random) {
        return A.joints.map(function (joint) { return joint.min + (joint.max - joint.min) * random(); });
    }
    function median(values) {
        const sorted = values.slice().sort(function (a, b) { return a - b; });
        return sorted[Math.floor(sorted.length / 2)];
    }
    function counts() {
        return [scene.meshes.length, scene.materials.length, scene.transformNodes.length,
            scene.getPhysicsEngine().getBodies().length].concat(havok.HP_GetStatistics()[1]);
    }
    // Plans without the physics: the planner, the shortening and the curve.
    function plan(key, seedValue, marginValue) {
        const w = PlanningWorld.scenarios[key];
        const checker = CollisionModel.create(w.obstacles, marginValue === undefined ? settings.margin : marginValue);
        const rrt = RrtPlanner.create({ start: w.start, goal: w.goal, limits: A.joints, weights: settings.weights,
            step: settings.step, resolution: settings.resolution, collides: checker.collides,
            random: RrtPlanner.random(seedValue), maxIterations: w.maxIterations });
        rrt.step(w.maxIterations);
        return { planner: rrt, model: checker, world: w };
    }

    engine.stopRenderLoop();
    try {
        // The arm as numbers is the arm of Babylon.js: the same chain of rotations.
        {
            const random = RrtPlanner.random(11);
            let worst = 0;
            for (let n = 0; n < 200; n++) {
                const angles = randomAngles(random);
                const fk = A.forward(angles);
                let position = new BABYLON.Vector3(0, A.baseHeight, 0);
                let rotation = BABYLON.Quaternion.Identity();
                for (let i = 0; i < 6; i++) {
                    rotation = rotation.multiply(BABYLON.Quaternion.RotationAxis(
                        A.joints[i].axis === 'y' ? BABYLON.Axis.Y : BABYLON.Axis.Z, angles[i] * DEG));
                    worst = Math.max(worst, distance3(fk.frames[i].position, position.asArray()),
                        BABYLON.Quaternion.Dot(toQuaternion(fk.frames[i].rotation), rotation) > 0
                            ? toQuaternion(fk.frames[i].rotation).subtract(rotation).length()
                            : toQuaternion(fk.frames[i].rotation).add(rotation).length());
                    position = position.add(rotate(new BABYLON.Vector3(0, A.lengths[i], 0), rotation));
                }
                worst = Math.max(worst, distance3(fk.tool, position.asArray()));
            }
            // The closed forms put the tool point where it is asked, looking down or away from the base.
            let closed = 0;
            for (const point of [[-0.9, 1.0, -0.9], [-0.5, 1.2, 0.87], [0.4, 1.5, 1.1], [-1.45, 1.4, 0], [0, 1.15, 1.5]]) {
                const down = A.forward(A.down(point[0], point[1], point[2]));
                const out = A.forward(A.outward(point[0], point[1], point[2]));
                const radial = Math.hypot(point[0], point[2]);
                closed = Math.max(closed, distance3(down.tool, point), distance3(out.tool, point),
                    distance3(A.apply(down.rotation, [0, 1, 0]), [0, -1, 0]),
                    distance3(A.apply(out.rotation, [0, 1, 0]), [point[0] / radial, 0, point[2] / radial]),
                    // The fingers are level in both.
                    Math.abs(A.apply(down.rotation, [1, 0, 0])[1]), Math.abs(A.apply(out.rotation, [1, 0, 0])[1]));
            }
            check(worst < 1e-6 && closed < 1e-9, 'The arm model is not the arm.', [worst, closed]);
            results.push({ test: 'Arm model', largestDifference: worst, closedForms: closed });
        }

        // The Havok bodies are the boxes of the model.
        {
            resetFor('wall');
            advance(0.5);
            const boxes = A.boxes(measuredAngles());
            let off = 0;
            let size = 0;
            let masks = true;
            arm.bodies.forEach(function (body, index) {
                off = Math.max(off, distance3(body.mesh.position.asArray(), boxes[index].center));
                const extent = body.mesh.getBoundingInfo().boundingBox.extendSize;
                size = Math.max(size, Math.abs(extent.x - boxes[index].half[0]), Math.abs(extent.y - boxes[index].half[1]),
                    Math.abs(extent.z - boxes[index].half[2]));
                const expected = OBSTACLE_GROUP | A.touches[body.group].reduce(function (mask, group) { return mask | 1 << group; }, 0);
                masks = masks && body.aggregate.shape.filterMembershipMask === 1 << body.group &&
                    body.aggregate.shape.filterCollideMask === expected && body.probe.filterCollideMask === OBSTACLE_GROUP;
            });
            // What can touch is the same from both sides.
            const symmetric = A.touches.every(function (list, group) {
                return list.every(function (other) { return A.touches[other].includes(group); });
            });
            check(arm.bodies.length === 11 && arm.joints.length === 6 && arm.constraints.length === 10 &&
                // The joints of Havok give a few millimetres under the weight of the arm.
                off < 0.008 && size < 1e-6 && masks && symmetric &&
                scene.getPhysicsEngine().getBodies().length === 11 + world().obstacles.length,
            'The bodies of the arm are not the boxes of the model.', [off, size, masks, symmetric]);
            results.push({ test: 'Bodies and model', largestOffsetMillimeters: off * 1000, bodies: arm.bodies.length });
        }

        // The gap between two boxes, for cases that can be worked out by hand.
        {
            const box = function (center, half, yawDegrees) {
                return { center: center, half: half, rotation: A.turn('y', yawDegrees || 0) };
            };
            const s = CollisionModel.separation;
            const unit = [0.5, 0.5, 0.5];
            const faces = s(box([0, 0, 0], unit), box([1.3, 0.2, -0.1], unit));
            const overlap = s(box([0, 0, 0], unit), box([0.9, 0, 0], unit));
            // A box turned by 45 deg: its edge, 0.7071 from its middle, points at the face of the other.
            const edgeToFace = s(box([0, 0, 0], unit), box([2, 0, 0], unit, 45));
            // Two bars that cross, one above the other.
            const crossing = s(box([0, 0, 0], [1, 0.05, 0.05]), box([0, 0.4, 0], [0.05, 0.05, 1]));
            // Corner to corner the true distance is 0.3 * sqrt(3); the axes give 0.3.
            const corners = s(box([0, 0, 0], unit), box([1.3, 1.3, 1.3], unit));
            const model4 = CollisionModel.create([{ name: 'block', center: [-1.3, 1.0, 0], size: [0.2, 0.2, 0.2] }], 0.04);
            const pose = A.down(-1.3, 1.5, 0);
            const gap = model4.gaps(pose).obstacle;
            check(near(faces, 0.3, 1e-12) && near(overlap, -0.1, 1e-12) && near(edgeToFace, 2 - 0.5 - Math.SQRT1_2, 1e-9) &&
                near(crossing, 0.3, 1e-12) && near(corners, 0.3, 1e-12) &&
                // The fingertips are 0.34 below the tool point, and the block ends 0.1 above its middle.
                near(gap, 1.5 - 0.34 - 1.1, 1e-9) && !model4.collides(pose) &&
                model4.collides(A.down(-1.3, 1.47, 0)) && !model4.collides(A.down(-1.3, 1.49, 0)),
            'The gap between two boxes is wrong.', [faces, overlap, edgeToFace, crossing, corners, gap]);
            results.push({ test: 'Gap between boxes', fingertipsAboveBlockMeters: gap });
        }

        // The model against Havok: for random poses the gap of the model is never larger than the
        // distance that Havok gives for the same pose. The model may be more careful, not less.
        {
            const report = {};
            for (const key of ['wall', 'window', 'shelf']) {
                resetFor(key);
                const random = RrtPlanner.random(77);
                let compared = 0;
                let unsafe = 0;
                let exact = 0;
                let careful = 0;
                let overlapBoth = 0;
                for (let n = 0; n < 1500; n++) {
                    const angles = randomAngles(random);
                    const gap = model.gaps(angles).obstacle;
                    const havokGap = havokClearance(modelPoses(angles)).distance;
                    if (!isFinite(havokGap) || gap > 0.9) {
                        continue;
                    }
                    compared++;
                    unsafe += gap > havokGap + 0.002 ? 1 : 0;
                    exact += Math.abs(gap - havokGap) < 0.002 ? 1 : 0;
                    careful = Math.max(careful, havokGap - gap);
                    overlapBoth += gap < 0 && havokGap < 0.002 ? 1 : 0;
                }
                report[key] = { compared: compared, unsafe: unsafe, sameWithin2mm: exact, mostCarefulMeters: careful,
                    overlapping: overlapBoth };
                check(compared > 800 && unsafe === 0 && exact > compared * 0.5 && overlapBoth > 50,
                    'The model lets the arm nearer to an obstacle than Havok has it.', report);
            }
            results.push({ test: 'Model against Havok', report: report });
        }

        // The planner on a problem of two numbers: around a wall with a gap at its top.
        {
            const blocked = function (q) { return q[0] > 4.5 && q[0] < 5.5 && q[1] < 8; };
            const make = function (seedValue, collides, turns) {
                return RrtPlanner.create({ start: [1, 1], goal: [9, 1], limits: [{ min: 0, max: 10 }, { min: 0, max: 10 }],
                    step: 0.6, resolution: 0.05, collides: collides, random: RrtPlanner.random(seedValue), maxIterations: turns });
            };
            const first = make(3, blocked, 5000);
            first.step(5000);
            const again = make(3, blocked, 5000);
            again.step(5000);
            const other = make(4, blocked, 5000);
            other.step(5000);
            const path = first.path;
            let longest = 0;
            let free = true;
            for (let i = 0; i + 1 < path.length; i++) {
                longest = Math.max(longest, P.distance(path[i], path[i + 1]));
                for (let k = 0; k <= 50; k++) {
                    free = free && !blocked(P.mix(path[i], path[i + 1], k / 50));
                }
            }
            const top = Math.max.apply(null, path.map(function (q) { return q[1]; }));
            // The same wall without the gap, and a start inside it.
            const closed = make(3, function (q) { return q[0] > 4.5 && q[0] < 5.5; }, 800);
            closed.step(5000);
            const inside = make(3, function (q) { return q[0] < 2; }, 800);
            check(first.state === 'FOUND' && free && longest <= 0.6 + 1e-9 && top >= 8 &&
                P.distance(path[0], [1, 1]) === 0 && P.distance(path[path.length - 1], [9, 1]) === 0 &&
                JSON.stringify(again.path) === JSON.stringify(path) && JSON.stringify(other.path) !== JSON.stringify(path) &&
                other.state === 'FOUND' &&
                closed.state === 'FAILED' && closed.failure === 'No path found in 800 turns' && closed.iterations === 800 &&
                inside.state === 'FAILED' && inside.failure === 'The start is not free',
            'The planner does not plan as it should.', [first.state, free, longest, top, closed.failure, inside.failure]);

            // The path is shortened, rounded and given a time law.
            const edgeFree = first.edgeFree;
            const shorter = P.shortcutter(path, null, edgeFree, RrtPlanner.random(5));
            const lengths = [P.length(path)];
            for (let i = 0; i < 20; i++) {
                shorter.step(10);
                lengths.push(P.length(shorter.path));
            }
            const neverLonger = lengths.every(function (value, i) { return i === 0 || value <= lengths[i - 1] + 1e-9; });
            let stillFree = true;
            for (let i = 0; i + 1 < shorter.path.length; i++) {
                stillFree = stillFree && edgeFree(shorter.path[i], shorter.path[i + 1]);
            }
            const control = P.resample(shorter.path, null, 0.3);
            const curve = P.spline(control, 400);
            let spacing = [Infinity, 0];
            for (let i = 0; i + 1 < curve.length; i++) {
                const d = P.distance(curve[i], curve[i + 1]);
                spacing = [Math.min(spacing[0], d), Math.max(spacing[1], d)];
            }
            const speeds = [2, 2];
            const accelerations = [4, 4];
            const timed = P.timeLaw(curve, speeds, accelerations);
            let fastest = 0;
            let hardest = 0;
            for (let t = TIME_STEP; t < timed.duration - TIME_STEP; t += TIME_STEP) {
                const a = timed.at(t - TIME_STEP);
                const b = timed.at(t);
                const c = timed.at(t + TIME_STEP);
                for (let i = 0; i < 2; i++) {
                    fastest = Math.max(fastest, Math.abs(c[i] - a[i]) / (2 * TIME_STEP) / speeds[i]);
                    hardest = Math.max(hardest, Math.abs(c[i] - 2 * b[i] + a[i]) / (TIME_STEP * TIME_STEP) / accelerations[i]);
                }
            }
            // A straight line of one number: up to speed with half the acceleration, along, and down.
            const line = [];
            for (let i = 0; i <= 200; i++) {
                line.push([10 * i / 200, 0]);
            }
            const straight = P.timeLaw(line, speeds, accelerations);
            check(neverLonger && stillFree && lengths[20] < 0.8 * lengths[0] && shorter.attempts === 200 &&
                control.every(function (q, i) { return i === 0 || P.distance(q, control[i - 1]) <= 0.3 + 1e-9; }) &&
                P.distance(curve[0], [1, 1]) < 1e-9 && P.distance(curve[curve.length - 1], [9, 1]) < 1e-9 &&
                spacing[1] / spacing[0] < 1.05 &&
                P.distance(timed.at(0), [1, 1]) < 1e-9 && P.distance(timed.at(timed.duration), [9, 1]) < 1e-9 &&
                fastest < 1.001 && hardest < 1.02 && fastest > 0.9 &&
                near(straight.duration, 10 / 2 + 2 / 2, 0.1),
            'The path is not shortened, rounded and timed as it should be.',
            [neverLonger, stillFree, lengths[0], lengths[20], spacing, fastest, hardest, straight.duration]);
            results.push({ test: 'Planner and path on two numbers', nodes: first.nodes(), turns: first.iterations,
                lengthFound: lengths[0], lengthShortened: lengths[20], seconds: timed.duration,
                largestSpeedShare: fastest, largestAccelerationShare: hardest });
        }

        // The scenarios: the start and the goal are free, and the straight way between them is not.
        {
            const report = {};
            for (const entry of SCENARIOS) {
                const w = PlanningWorld.scenarios[entry.key];
                const checker = CollisionModel.create(w.obstacles, settings.margin);
                const start = checker.gaps(w.start);
                const goal = checker.gaps(w.goal);
                let blockedAt = -1;
                for (let k = 0; k <= 200 && blockedAt < 0; k++) {
                    if (checker.collides(P.mix(w.start, w.goal, k / 200))) {
                        blockedAt = k / 200;
                    }
                }
                const limits = w.start.concat(w.goal).every(function (angle, i) {
                    return angle >= A.joints[i % 6].min && angle <= A.joints[i % 6].max;
                });
                report[entry.key] = { startGap: start.obstacle, goalGap: goal.obstacle, straightBlockedAt: blockedAt };
                check(start.obstacle > settings.margin && goal.obstacle > settings.margin && start.self > 0.1 && goal.self > 0.1 &&
                    blockedAt > 0 && limits && distance3(A.forward(w.goal).tool, w.goalPoint) < 1e-9,
                'A scenario is not what it should be.', [entry.key, report[entry.key], limits]);
            }
            results.push({ test: 'Scenarios', report: report });
        }

        // The three runs that should end at the goal.
        const runs3 = {};
        for (const key of ['wall', 'window', 'shelf']) {
            resetFor(key);
            run();
            // The curve that the arm was given, against the model, four times as finely as it was checked.
            let curveGap = Infinity;
            for (let t = 0; t <= law.duration; t += law.duration / 2000) {
                curveGap = Math.min(curveGap, model.gaps(law.at(t)).obstacle);
            }
            let fastest = 0;
            let hardest = 0;
            for (let t = TIME_STEP; t < law.duration - TIME_STEP; t += TIME_STEP) {
                const a = law.at(t - TIME_STEP);
                const b = law.at(t);
                const c = law.at(t + TIME_STEP);
                for (let i = 0; i < 6; i++) {
                    fastest = Math.max(fastest, Math.abs(c[i] - a[i]) / (2 * TIME_STEP) / A.joints[i].speed);
                    hardest = Math.max(hardest, Math.abs(c[i] - 2 * b[i] + a[i]) / (TIME_STEP * TIME_STEP) /
                        (A.joints[i].speed * JOINT_ACCELERATION));
                }
            }
            runs3[key] = { state: task.state, failure: task.failure, seconds: task.seconds, planner: Object.assign({}, stats.planner),
                raw: stats.raw, short: stats.short, moveSeconds: stats.seconds, curveGap: curveGap,
                clearance: Object.assign({}, stats.clearance), jointError: stats.jointError, toolError: stats.toolError,
                goalError: stats.goalError, touches: bumper.count, events: bumper.events, early: bumper.early,
                earliest: bumper.earliest, speedShare: fastest, accelerationShare: hardest };
            const r = runs3[key];
            check(r.state === 'DONE' && r.touches === 0 && planner.state === 'FOUND' &&
                r.planner.turns < world().maxIterations && r.planner.nodes === planner.nodes() &&
                r.short.degrees < 0.85 * r.raw.degrees && r.short.meters < r.raw.meters &&
                // The model keeps its margin along the curve, less what the curve cuts between two checks.
                r.curveGap > settings.margin - 0.01 &&
                // Havok has the arm within 20 mm of that: the model takes boxes for round bodies, and the arm lags.
                r.clearance.distance > 0.02 && r.clearance.distance > r.curveGap - 0.02 &&
                r.jointError < 0.6 && r.toolError < 0.03 && r.goalError < 0.012 &&
                r.speedShare < 1.001 && r.accelerationShare < 1.02 && r.speedShare > 0.9,
            'A planned run did not go as it should.', [key, r]);
        }
        results.push({ test: 'Planned runs', wall: runs3.wall, window: runs3.window, shelf: runs3.shelf });

        // The same run again is the same run.
        {
            resetFor('shelf');
            run();
            check(task.state === 'DONE' && stats.planner.turns === runs3.shelf.planner.turns &&
                near(task.seconds, runs3.shelf.seconds, 1e-9) && near(stats.goalError, runs3.shelf.goalError, 1e-9) &&
                near(stats.clearance.distance, runs3.shelf.clearance.distance, 1e-9),
            'A run does not repeat.', [task.seconds, runs3.shelf.seconds, stats.planner.turns]);
            // Havok reports collisions before the bodies touch: the bumper does not take them for a touch.
            check(bumper.events >= 1 && bumper.early >= 1 && bumper.count === 0 && bumper.earliest > 0.02 && bumper.earliest < 0.08,
                'Havok no longer reports a collision before the bodies touch, or the bumper took one for a touch.', bumper);
            results.push({ test: 'Repeatable run, and early collision events', seconds: task.seconds,
                eventsWithoutTouch: bumper.early, farthestMeters: bumper.earliest });
        }

        // Without the planner the arm hits the wall.
        {
            resetFor('no-planner');
            run();
            const distance = havokClearance().distance;
            check(task.state === 'FAILED' && task.failure === 'The arm touched the wall' && bumper.count === 1 &&
                distance < TOUCH_DISTANCE && stats.planner.turns === 0 && task.seconds < 2.5 &&
                model.gaps(measuredAngles()).obstacle < 0.005,
            'The straight move did not hit the wall.', [task.state, task.failure, distance, bumper]);
            results.push({ test: 'No planner', failure: task.failure, seconds: task.seconds, distanceMeters: distance,
                touchedWith: bumper.body });
        }

        // No way: both ends are free, the trees never meet, and the planner gives up.
        {
            resetFor('no-way');
            advance(0.5);
            const startTool = physicalTool().clone();
            run();
            // The tree of the goal stays where the goal is: with the hand beyond the wall.
            const beyond = planner.trees[1].every(function (node) { return A.forward(node.q).tool[0] < -1.26; });
            check(task.state === 'FAILED' && task.failure === 'No path found in 6000 turns' && stats.planner.turns === 6000 &&
                planner.trees[0].length > 500 && planner.trees[1].length >= 1 && beyond &&
                BABYLON.Vector3.Distance(physicalTool(), startTool) < 0.002 && bumper.count === 0,
            'The planner did not give up as it should.', [task.state, task.failure, stats.planner, beyond,
                planner.trees[0].length, planner.trees[1].length, BABYLON.Vector3.Distance(physicalTool(), startTool), bumper.count]);
            results.push({ test: 'No way', failure: task.failure, seconds: task.seconds,
                startTreeNodes: planner.trees[0].length, goalTreeNodes: planner.trees[1].length });
        }

        // Other seeds: the planner is random. Every path is valid, and they differ.
        {
            const report = {};
            for (const entry of [['wall', 20], ['window', 12], ['shelf', 12]]) {
                const turns = [];
                const nodes = [];
                const checks = [];
                const lengths = [];
                let found = 0;
                let valid = 0;
                const seen = new Set();
                for (let seedValue = 1; seedValue <= entry[1]; seedValue++) {
                    const result = plan(entry[0], seedValue);
                    turns.push(result.planner.iterations);
                    nodes.push(result.planner.nodes());
                    checks.push(result.model.checks);
                    if (result.planner.state !== 'FOUND') {
                        continue;
                    }
                    found++;
                    const path = result.planner.path;
                    let ok = P.distance(path[0], result.world.start) === 0 && P.distance(path[path.length - 1], result.world.goal) === 0;
                    for (let i = 0; i + 1 < path.length && ok; i++) {
                        ok = result.planner.edgeFree(path[i], path[i + 1]) &&
                            P.distance(path[i], path[i + 1], settings.weights) <= settings.step + 1e-9;
                    }
                    valid += ok ? 1 : 0;
                    lengths.push(P.length(path, settings.weights));
                    seen.add(JSON.stringify(path));
                }
                report[entry[0]] = { seeds: entry[1], found: found, valid: valid, different: seen.size,
                    turns: [Math.min.apply(null, turns), median(turns), Math.max.apply(null, turns)],
                    nodes: median(nodes), checks: median(checks),
                    lengthDegrees: [Math.min.apply(null, lengths), Math.max.apply(null, lengths)] };
                check(found === entry[1] && valid === found && seen.size === found, 'A seed did not give a valid path of its own.',
                    report);
            }
            const again = plan('shelf', 1);
            check(again.planner.iterations === runs3.shelf.planner.turns && again.model.checks === runs3.shelf.planner.checks,
                'The same seed did not give the same search.', [again.planner.iterations, runs3.shelf.planner]);
            results.push({ test: 'Seeds', report: report });
        }

        // The margin of the planner is the room that the arm has: with a larger one it stays farther away.
        {
            const least = {};
            const outcomes = {};
            for (const value of [0, 0.04, 0.08]) {
                resetFor('wall');
                setMargin(value);
                run();
                least[value] = stats.clearance.distance;
                outcomes[value] = task.state + (task.failure ? ': ' + task.failure : '');
            }
            setMargin(settings.margin);
            check(outcomes[0.04] === 'DONE' && outcomes[0.08] === 'DONE' && least[0.08] > least[0.04] && least[0.04] > least[0] &&
                least[0] < 0.015 && least[0.08] > 0.05,
            'The margin does not keep the arm away.', [least, outcomes]);
            results.push({ test: 'Margin', leastClearanceMeters: least, outcomes: outcomes });
        }

        // Pause and single steps: the planner works in the ticks of the physics.
        {
            resetFor('window');
            task.start(false);
            advance(0.8);
            setPaused(true);
            const ticks = physicsTicks;
            const turns = planner.iterations;
            stepOnce();
            stepOnce();
            check(paused && !scene.physicsEnabled && task.state === 'PLAN' && physicsTicks === ticks + 2 &&
                planner.iterations === turns + 2 * PLAN_TURNS_PER_TICK,
            'A step is not one tick of the physics and of the planner.', [physicsTicks - ticks, planner.iterations - turns]);
            setPaused(false);
            results.push({ test: 'Pause and step', turnsPerTick: PLAN_TURNS_PER_TICK });
        }

        // The run does not depend on the frame rate of the display.
        {
            const runs = [];
            for (const fps of [30, 60, 144]) {
                resetFor('shelf');
                task.start(false);
                for (let frame = 0; frame < fps * 4; frame++) {
                    scene._advancePhysicsEngineStep(1000 / fps);
                }
                runs.push([physicsTicks, stats.planner.turns, stats.planner.nodes, pathSeconds].concat(
                    commandAngles(), measuredAngles(), physicalTool().asArray()));
            }
            const frameError = Math.max.apply(null, runs.map(function (list) {
                return Math.max.apply(null, list.map(function (value, index) {
                    return Math.abs(value - runs[0][index]);
                }));
            }));
            check(frameError < 1e-9 && task.state === 'MOVE' && runs[0][3] > 1, 'The run depends on the render frame rate.', runs);
            results.push({ test: '30 / 60 / 144 FPS', maxDifference: frameError });
        }

        // One loop of the Auto Demo: its five stages, one after the other.
        {
            scenario = 'wall';
            setDemo(true);
            resetSimulation();
            setPhysicsShapes(false);
            const outcomes = [];
            let seconds = 0;
            for (let stage = 0; stage < SCENARIOS.length; stage++) {
                check(scenario === SCENARIOS[stage].key && autoDemo && task.state === 'IDLE',
                    'The Auto Demo is not at the stage that it should be at.', [stage, scenario, task.state]);
                seconds += advance(120, function () { return resetPending; });
                outcomes.push(task.state + (task.failure ? ': ' + task.failure : ''));
                // The page starts the next stage between two frames.
                nextStage();
                setPhysicsShapes(false);
            }
            check(JSON.stringify(outcomes) === JSON.stringify(['DONE', 'DONE', 'DONE',
                'FAILED: The arm touched the wall', 'FAILED: No path found in 6000 turns']) &&
                scenario === 'wall' && runs.done === 3 && runs.failed === 2 && physicsTicks === 0,
            'The loop of the Auto Demo did not run as it should.', [outcomes, scenario, runs, seconds]);
            results.push({ test: 'Auto Demo loop', outcomes: outcomes, loopSeconds: seconds });
        }

        // Show Physics Shapes draws every body, and Reset leaves nothing behind.
        {
            resetFor('wall');
            setPhysicsShapes(true);
            const bodies = scene.getPhysicsEngine().getBodies().length;
            check(physicsViewer._numBodies === bodies && bodies === 13, 'Not every body has a physics shape to draw.',
                [physicsViewer._numBodies, bodies]);
            setPhysicsShapes(false);
            check(physicsViewer._numBodies === 0, 'The physics shapes were not hidden.');
            const state = {};
            for (let i = 0; i < 10; i++) {
                scenario = SCENARIOS[i % SCENARIOS.length].key;
                resetSimulation();
                setPhysicsShapes(i % 2 === 0);
                task.start(world().straight);
                advance(2);
                updateReadouts();
                setPhysicsShapes(false);
                resetSimulation();
                setPhysicsShapes(false);
                // A fresh scene of a scenario always has the same objects.
                const now = JSON.stringify(counts());
                check(!state[scenario] || state[scenario] === now, 'Reset leaked objects.', [i, scenario, state[scenario], now]);
                state[scenario] = now;
            }
            scenario = 'wall';
            setSeed(7);
            setMargin(0.08);
            setTree(false);
            document.getElementById('reset').click();
            check(autoDemo && !paused && physicsTicks === 0 && shapesVisible && treeVisible && seed === 1 &&
                margin === settings.margin && model.margin === settings.margin && task.state === 'IDLE' &&
                runs.done === 0 && runs.failed === 0 && document.getElementById('demo').checked &&
                document.getElementById('shapes').checked && document.getElementById('tree').checked &&
                document.getElementById('scenario').value === 'wall' && document.getElementById('seed').value === '1' &&
                document.getElementById('margin').value === '40',
            'Reset did not restore the initial state.');
            results.push({ test: 'Physics shapes and reset', bodies: bodies });
        }
        console.table(results);
        return results;
    } finally {
        scenario = 'wall';
        setSeed(1);
        setMargin(settings.margin);
        setDemo(true);
        resetSimulation();
        engine.runRenderLoop(function () { scene.render(); });
    }
}
