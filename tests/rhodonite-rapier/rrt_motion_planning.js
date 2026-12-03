// Run from the Rhodonite + Rapier RRT Motion Planning sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page.
export function runRrtMotionPlanningTests() {
    const s = window.sample;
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
        for (let i = 0; i < Math.round(seconds / s.TIME_STEP); i++) {
            s.stepPhysics(s.TIME_STEP);
            if (inspect && inspect(i) === true) {
                return (i + 1) * s.TIME_STEP;
            }
        }
        return seconds;
    }
    // A fresh scene of a scenario, without the Auto Demo and with nothing drawn of the shapes.
    function resetFor(key) {
        s.scenario = key;
        s.setDemo(false);
        s.resetSimulation();
        s.setPhysicsShapes(false);
    }
    function run(inspect) {
        s.task.start(s.planningWorld().straight);
        advance(90, function () {
            if (inspect) {
                inspect();
            }
            return s.task.done;
        });
    }
    function distance3(a, b) {
        return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    }
    // Quaternions as Babylon.js makes them, for the chain of rotations of the arm.
    function axisQuaternion(axis, angle) {
        const sine = Math.sin(angle / 2);
        return { x: axis[0] * sine, y: axis[1] * sine, z: axis[2] * sine, w: Math.cos(angle / 2) };
    }
    function multiply(a, b) {
        return {
            x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
            w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z
        };
    }
    // The distance of two rotations, whichever sign the quaternions have.
    function quaternionGap(a, b) {
        const sign = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w > 0 ? -1 : 1;
        return Math.hypot(a.x + sign * b.x, a.y + sign * b.y, a.z + sign * b.z, a.w + sign * b.w);
    }
    function randomAngles(random) {
        return A.joints.map(function (joint) { return joint.min + (joint.max - joint.min) * random(); });
    }
    function median(values) {
        const sorted = values.slice().sort(function (a, b) { return a - b; });
        return sorted[Math.floor(sorted.length / 2)];
    }
    // Rapier bodies, colliders and joints, the entities of the scene and of Rhodonite.
    function counts() {
        const c = s.counts();
        return [c.bodies, c.colliders, c.impulseJoints, c.sceneEntities, c.entities];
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

    s.stopLoop();
    try {
        // The page loads the versions of Rhodonite and Rapier that the other samples of this stack load.
        {
            const imports = JSON.parse(document.querySelector('script[type="importmap"]').textContent).imports;
            check(imports.rhodonite.includes('rhodonite@' + s.RHODONITE_VERSION + '/') &&
                imports.rapier3d.includes('rapier3d-compat@' + s.RAPIER_VERSION + '/'),
            'Rhodonite and Rapier versions are not pinned.', imports);
            results.push({ test: 'Pinned ESM dependencies', rhodonite: s.RHODONITE_VERSION, rapier: s.RAPIER_VERSION });
        }

        // The arm as numbers is the arm of the Babylon.js sample: the same chain of rotations.
        {
            const random = RrtPlanner.random(11);
            let worst = 0;
            for (let n = 0; n < 200; n++) {
                const angles = randomAngles(random);
                const fk = A.forward(angles);
                let position = { x: 0, y: A.baseHeight, z: 0 };
                let rotation = { x: 0, y: 0, z: 0, w: 1 };
                for (let i = 0; i < 6; i++) {
                    rotation = multiply(rotation, axisQuaternion(A.joints[i].axis === 'y' ? [0, 1, 0] : [0, 0, 1],
                        angles[i] * s.DEG));
                    worst = Math.max(worst, distance3(fk.frames[i].position, s.asArray(position)),
                        quaternionGap(s.toQuaternion(fk.frames[i].rotation), rotation));
                    const step = s.rotate({ x: 0, y: A.lengths[i], z: 0 }, rotation);
                    position = { x: position.x + step.x, y: position.y + step.y, z: position.z + step.z };
                }
                worst = Math.max(worst, distance3(fk.tool, s.asArray(position)));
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

        // The Rapier bodies are the boxes of the model.
        {
            resetFor('wall');
            advance(0.5);
            const boxes = A.boxes(s.measuredAngles());
            let off = 0;
            let size = 0;
            let masks = true;
            s.arm.bodies.forEach(function (body, index) {
                off = Math.max(off, distance3(s.asArray(body.position), boxes[index].center));
                const half = boxes[index].half;
                // The mesh that Rhodonite draws.
                const bounds = body.mesh.getMesh().mesh.getPrimitiveAt(0).AABB;
                const meshHalf = [bounds.sizeX / 2, bounds.sizeY / 2, bounds.sizeZ / 2];
                // The collider of Rapier: a box, or a prism of 16 sides with a corner on +X.
                let shapeHalf;
                if (body.round) {
                    const v = body.collider.vertices();
                    shapeHalf = [0, 0, 0];
                    for (let i = 0; i < v.length; i += 3) {
                        shapeHalf = [Math.max(shapeHalf[0], Math.abs(v[i])), Math.max(shapeHalf[1], Math.abs(v[i + 1])),
                            Math.max(shapeHalf[2], Math.hypot(v[i], v[i + 2]))];
                    }
                } else {
                    const e = body.collider.halfExtents();
                    shapeHalf = [e.x, e.y, e.z];
                }
                for (let k = 0; k < 3; k++) {
                    size = Math.max(size, Math.abs(meshHalf[k] - half[k]), Math.abs(shapeHalf[k] - half[k]));
                }
                const expected = s.OBSTACLE_GROUP | A.touches[body.group].reduce(function (mask, group) { return mask | 1 << group; }, 0);
                const groups = body.collider.collisionGroups();
                masks = masks && groups >>> 16 === 1 << body.group && (groups & 0xffff) === expected;
            });
            // What can touch is the same from both sides.
            const symmetric = A.touches.every(function (list, group) {
                return list.every(function (other) { return A.touches[other].includes(group); });
            });
            check(s.arm.bodies.length === 11 && s.arm.joints.length === 6 && s.arm.constraints.length === 10 &&
                s.world.impulseJoints.len() === 10 &&
                // The joints give a few millimetres under the weight of the arm.
                off < 0.008 && size < 1e-6 && masks && symmetric &&
                s.world.bodies.len() === 11 + s.planningWorld().obstacles.length,
            'The bodies of the arm are not the boxes of the model.', [off, size, masks, symmetric]);
            results.push({ test: 'Bodies and model', largestOffsetMillimeters: off * 1000, bodies: s.arm.bodies.length });
        }

        // The gap between two boxes, for cases that can be worked out by hand.
        {
            const box = function (center, half, yawDegrees) {
                return { center: center, half: half, rotation: A.turn('y', yawDegrees || 0) };
            };
            const separation = CollisionModel.separation;
            const unit = [0.5, 0.5, 0.5];
            const faces = separation(box([0, 0, 0], unit), box([1.3, 0.2, -0.1], unit));
            const overlap = separation(box([0, 0, 0], unit), box([0.9, 0, 0], unit));
            // A box turned by 45 deg: its edge, 0.7071 from its middle, points at the face of the other.
            const edgeToFace = separation(box([0, 0, 0], unit), box([2, 0, 0], unit, 45));
            // Two bars that cross, one above the other.
            const crossing = separation(box([0, 0, 0], [1, 0.05, 0.05]), box([0, 0.4, 0], [0.05, 0.05, 1]));
            // Corner to corner the true distance is 0.3 * sqrt(3); the axes give 0.3.
            const corners = separation(box([0, 0, 0], unit), box([1.3, 1.3, 1.3], unit));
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

        // The model against Rapier: for random poses the gap of the model is never larger than the
        // distance that Rapier gives for the same pose. The model may be more careful, not less.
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
                    const gap = s.model.gaps(angles).obstacle;
                    const rapierGap = s.rapierClearance(s.modelPoses(angles)).distance;
                    if (!isFinite(rapierGap) || gap > 0.9) {
                        continue;
                    }
                    compared++;
                    unsafe += gap > rapierGap + 0.002 ? 1 : 0;
                    exact += Math.abs(gap - rapierGap) < 0.002 ? 1 : 0;
                    careful = Math.max(careful, rapierGap - gap);
                    overlapBoth += gap < 0 && rapierGap < 0.002 ? 1 : 0;
                }
                report[key] = { compared: compared, unsafe: unsafe, sameWithin2mm: exact, mostCarefulMeters: careful,
                    overlapping: overlapBoth };
                check(compared > 800 && unsafe === 0 && exact > compared * 0.5 && overlapBoth > 50,
                    'The model lets the arm nearer to an obstacle than Rapier has it.', report);
            }
            results.push({ test: 'Model against Rapier', report: report });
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
            for (let t = s.TIME_STEP; t < timed.duration - s.TIME_STEP; t += s.TIME_STEP) {
                const a = timed.at(t - s.TIME_STEP);
                const b = timed.at(t);
                const c = timed.at(t + s.TIME_STEP);
                for (let i = 0; i < 2; i++) {
                    fastest = Math.max(fastest, Math.abs(c[i] - a[i]) / (2 * s.TIME_STEP) / speeds[i]);
                    hardest = Math.max(hardest, Math.abs(c[i] - 2 * b[i] + a[i]) / (s.TIME_STEP * s.TIME_STEP) / accelerations[i]);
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
            for (const entry of s.SCENARIOS) {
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
            const law = s.law;
            const stats = s.stats;
            const bumper = s.bumper;
            // The curve that the arm was given, against the model, four times as finely as it was checked.
            let curveGap = Infinity;
            for (let t = 0; t <= law.duration; t += law.duration / 2000) {
                curveGap = Math.min(curveGap, s.model.gaps(law.at(t)).obstacle);
            }
            let fastest = 0;
            let hardest = 0;
            for (let t = s.TIME_STEP; t < law.duration - s.TIME_STEP; t += s.TIME_STEP) {
                const a = law.at(t - s.TIME_STEP);
                const b = law.at(t);
                const c = law.at(t + s.TIME_STEP);
                for (let i = 0; i < 6; i++) {
                    fastest = Math.max(fastest, Math.abs(c[i] - a[i]) / (2 * s.TIME_STEP) / A.joints[i].speed);
                    hardest = Math.max(hardest, Math.abs(c[i] - 2 * b[i] + a[i]) / (s.TIME_STEP * s.TIME_STEP) /
                        (A.joints[i].speed * s.JOINT_ACCELERATION));
                }
            }
            runs3[key] = { state: s.task.state, failure: s.task.failure, seconds: s.task.seconds,
                planner: Object.assign({}, stats.planner),
                raw: stats.raw, short: stats.short, moveSeconds: stats.seconds, curveGap: curveGap,
                clearance: Object.assign({}, stats.clearance), jointError: stats.jointError, toolError: stats.toolError,
                goalError: stats.goalError, touches: bumper.count, events: bumper.events, early: bumper.early,
                earliest: bumper.earliest, speedShare: fastest, accelerationShare: hardest };
            const r = runs3[key];
            check(r.state === 'DONE' && r.touches === 0 && s.planner.state === 'FOUND' &&
                r.planner.turns < s.planningWorld().maxIterations && r.planner.nodes === s.planner.nodes() &&
                r.short.degrees < 0.85 * r.raw.degrees && r.short.meters < r.raw.meters &&
                // The model keeps its margin along the curve, less what the curve cuts between two checks.
                r.curveGap > settings.margin - 0.01 &&
                // Rapier has the arm within 20 mm of that: the model takes boxes for round bodies, and the arm lags.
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
            const stats = s.stats;
            const bumper = s.bumper;
            check(s.task.state === 'DONE' && stats.planner.turns === runs3.shelf.planner.turns &&
                near(s.task.seconds, runs3.shelf.seconds, 1e-9) && near(stats.goalError, runs3.shelf.goalError, 1e-9) &&
                near(stats.clearance.distance, runs3.shelf.clearance.distance, 1e-9),
            'A run does not repeat.', [s.task.seconds, runs3.shelf.seconds, stats.planner.turns]);
            // The planned path keeps the arm farther from the shelf than the prediction distance of
            // Rapier (2 cm), so Rapier makes no contact at all. (Havok reported collisions up to 47 mm
            // away on this run.)
            check(bumper.events === 0 && bumper.count === 0 && stats.clearance.distance > 0.02,
                'Rapier reported a contact on the planned path.', bumper);
            results.push({ test: 'Repeatable run', seconds: s.task.seconds, contactEvents: bumper.events,
                leastClearanceMeters: stats.clearance.distance });
        }

        // Without the planner the arm hits the wall.
        {
            resetFor('no-planner');
            run();
            const gap = s.rapierClearance().distance;
            const bumper = s.bumper;
            check(s.task.state === 'FAILED' && s.task.failure === 'The arm touched the wall' && bumper.count === 1 &&
                gap < s.TOUCH_DISTANCE && s.stats.planner.turns === 0 && s.task.seconds < 2.5 &&
                s.model.gaps(s.measuredAngles()).obstacle < 0.005,
            'The straight move did not hit the wall.', [s.task.state, s.task.failure, gap, bumper]);
            // Rapier makes contacts for colliders up to its prediction distance (2 cm) apart, before they
            // touch: the bumper does not take them for a touch.
            check(bumper.early >= 1 && bumper.earliest > 0.002 && bumper.earliest < 0.025,
                'Rapier no longer reports a contact before the bodies touch.', bumper);
            results.push({ test: 'No planner, and early contact events', failure: s.task.failure, seconds: s.task.seconds,
                distanceMeters: gap, touchedWith: bumper.body, eventsWithoutTouch: bumper.early, farthestMeters: bumper.earliest });
        }

        // No way: both ends are free, the trees never meet, and the planner gives up.
        {
            resetFor('no-way');
            advance(0.5);
            const startTool = s.physicalTool();
            run();
            const planner = s.planner;
            const moved = s.distance(s.physicalTool(), startTool);
            // The tree of the goal stays where the goal is: with the hand beyond the wall.
            const beyond = planner.trees[1].every(function (node) { return A.forward(node.q).tool[0] < -1.26; });
            check(s.task.state === 'FAILED' && s.task.failure === 'No path found in 6000 turns' && s.stats.planner.turns === 6000 &&
                planner.trees[0].length > 500 && planner.trees[1].length >= 1 && beyond &&
                moved < 0.002 && s.bumper.count === 0,
            'The planner did not give up as it should.', [s.task.state, s.task.failure, s.stats.planner, beyond,
                planner.trees[0].length, planner.trees[1].length, moved, s.bumper.count]);
            results.push({ test: 'No way', failure: s.task.failure, seconds: s.task.seconds,
                startTreeNodes: planner.trees[0].length, goalTreeNodes: planner.trees[1].length, toolMovedMeters: moved });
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
                s.setMargin(value);
                run();
                least[value] = s.stats.clearance.distance;
                outcomes[value] = s.task.state + (s.task.failure ? ': ' + s.task.failure : '');
            }
            s.setMargin(settings.margin);
            check(outcomes[0.04] === 'DONE' && outcomes[0.08] === 'DONE' && least[0.08] > least[0.04] && least[0.04] > least[0] &&
                least[0] < 0.015 && least[0.08] > 0.05,
            'The margin does not keep the arm away.', [least, outcomes]);
            results.push({ test: 'Margin', leastClearanceMeters: least, outcomes: outcomes });
        }

        // Pause and single steps: the planner works in the ticks of the physics.
        {
            resetFor('window');
            s.task.start(false);
            advance(0.8);
            s.setPaused(true);
            const ticks = s.physicsTicks;
            const turns = s.planner.iterations;
            // A paused page does not step: a frame of 100 ms leaves the tick count as it is.
            s.advanceFrame(100);
            const pausedTicks = s.physicsTicks;
            s.stepOnce();
            s.stepOnce();
            check(s.paused && !s.physicsEnabled && s.task.state === 'PLAN' && pausedTicks === ticks &&
                s.physicsTicks === ticks + 2 && s.planner.iterations === turns + 2 * s.PLAN_TURNS_PER_TICK,
            'A step is not one tick of the physics and of the planner.', [s.physicsTicks - ticks, s.planner.iterations - turns]);
            s.setPaused(false);
            results.push({ test: 'Pause and step', turnsPerTick: s.PLAN_TURNS_PER_TICK });
        }

        // The run does not depend on the frame rate of the display.
        {
            const runs = [];
            for (const fps of [30, 60, 144]) {
                resetFor('shelf');
                s.task.start(false);
                for (let frame = 0; frame < fps * 4; frame++) {
                    s.advanceFrame(1000 / fps);
                }
                runs.push([s.physicsTicks, s.stats.planner.turns, s.stats.planner.nodes, s.pathSeconds].concat(
                    s.commandAngles(), s.measuredAngles(), s.asArray(s.physicalTool())));
            }
            const frameError = Math.max.apply(null, runs.map(function (list) {
                return Math.max.apply(null, list.map(function (value, index) {
                    return Math.abs(value - runs[0][index]);
                }));
            }));
            check(frameError < 1e-9 && s.task.state === 'MOVE' && runs[0][3] > 1, 'The run depends on the render frame rate.', runs);
            results.push({ test: '30 / 60 / 144 FPS', maxDifference: frameError });
        }

        // One loop of the Auto Demo: its five stages, one after the other.
        {
            s.scenario = 'wall';
            s.setDemo(true);
            s.resetSimulation();
            s.setPhysicsShapes(false);
            const outcomes = [];
            let seconds = 0;
            for (let stage = 0; stage < s.SCENARIOS.length; stage++) {
                check(s.scenario === s.SCENARIOS[stage].key && s.autoDemo && s.task.state === 'IDLE',
                    'The Auto Demo is not at the stage that it should be at.', [stage, s.scenario, s.task.state]);
                seconds += advance(120, function () { return s.resetPending; });
                outcomes.push(s.task.state + (s.task.failure ? ': ' + s.task.failure : ''));
                // The page starts the next stage between two frames.
                s.nextStage();
                s.setPhysicsShapes(false);
            }
            check(JSON.stringify(outcomes) === JSON.stringify(['DONE', 'DONE', 'DONE',
                'FAILED: The arm touched the wall', 'FAILED: No path found in 6000 turns']) &&
                s.scenario === 'wall' && s.runs.done === 3 && s.runs.failed === 2 && s.physicsTicks === 0,
            'The loop of the Auto Demo did not run as it should.', [outcomes, s.scenario, s.runs, seconds]);
            results.push({ test: 'Auto Demo loop', outcomes: outcomes, loopSeconds: seconds });
        }

        // Show Physics Shapes draws every collider, and Reset leaves nothing behind.
        {
            resetFor('wall');
            s.setPhysicsShapes(true);
            const bodies = s.world.bodies.len();
            check(s.shownShapes() === bodies && s.world.colliders.len() === bodies && bodies === 13,
                'Not every body has a physics shape to draw.', [s.shownShapes(), bodies]);
            s.setPhysicsShapes(false);
            check(s.shownShapes() === 0, 'The physics shapes were not hidden.');
            const state = {};
            for (let i = 0; i < 10; i++) {
                s.scenario = s.SCENARIOS[i % s.SCENARIOS.length].key;
                s.resetSimulation();
                s.setPhysicsShapes(i % 2 === 0);
                s.task.start(s.planningWorld().straight);
                advance(2);
                s.updateReadouts();
                s.setPhysicsShapes(false);
                s.resetSimulation();
                s.setPhysicsShapes(false);
                // A fresh scene of a scenario always has the same objects.
                const now = JSON.stringify(counts());
                check(!state[s.scenario] || state[s.scenario] === now, 'Reset leaked objects.', [i, s.scenario, state[s.scenario], now]);
                state[s.scenario] = now;
            }
            s.scenario = 'wall';
            s.setSeed(7);
            s.setMargin(0.08);
            s.setTree(false);
            document.getElementById('reset').click();
            check(s.autoDemo && !s.paused && s.physicsTicks === 0 && s.shapesVisible && s.treeVisible && s.seed === 1 &&
                s.margin === settings.margin && s.model.margin === settings.margin && s.task.state === 'IDLE' &&
                s.runs.done === 0 && s.runs.failed === 0 && document.getElementById('demo').checked &&
                document.getElementById('shapes').checked && document.getElementById('tree').checked &&
                document.getElementById('scenario').value === 'wall' && document.getElementById('seed').value === '1' &&
                document.getElementById('margin').value === '40',
            'Reset did not restore the initial state.');
            results.push({ test: 'Physics shapes and reset', bodies: bodies, counts: state });
        }
        console.table(results);
        return results;
    } finally {
        s.scenario = 'wall';
        s.setSeed(1);
        s.setMargin(settings.margin);
        s.setDemo(true);
        s.resetSimulation();
        s.startLoop();
    }
}
