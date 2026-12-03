import * as pc from 'playcanvas';

// Run from the PlayCanvas + Ammo.js RRT Motion Planning page's browser console; no test framework or build is required.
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
        return s.advanceFixed(seconds, inspect);
    }
    // A fresh world of a scenario, without the Auto Demo and with nothing drawn of the shapes.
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
    function asArray(v) {
        return [v.x, v.y, v.z];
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
    // Bullet bodies, collision shapes and joints, PlayCanvas render components, entities and GPU buffers, and
    // the hulls of the distance queries.
    function counts() {
        const c = s.counts();
        return [c.bodies, c.collisions, c.joints, c.renderComponents, c.entities, c.buffers, c.probes];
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
        // The arm as numbers is the arm of the Babylon.js sample: the same chain of rotations, here in
        // the scene, which is the Babylon.js scene mirrored in Z.
        {
            const random = RrtPlanner.random(11);
            let worst = 0;
            for (let n = 0; n < 200; n++) {
                const angles = randomAngles(random);
                const fk = A.forward(angles);
                let position = new pc.Vec3(0, A.baseHeight, 0);
                let rotation = new pc.Quat();
                for (let i = 0; i < 6; i++) {
                    rotation = rotation.clone().mul(new pc.Quat().setFromAxisAngle(s.AXES[A.joints[i].axis], angles[i]));
                    worst = Math.max(worst, distance3(asArray(s.scenePoint(fk.frames[i].position)), asArray(position)),
                        quaternionGap(s.sceneRotation(fk.frames[i].rotation), rotation));
                    position = position.clone().add(rotation.transformVector(new pc.Vec3(0, A.lengths[i], 0)));
                }
                worst = Math.max(worst, distance3(asArray(s.scenePoint(fk.tool)), asArray(position)));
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
            check(worst < 1e-5 && closed < 1e-9, 'The arm model is not the arm.', [worst, closed]);
            results.push({ test: 'Arm model', largestDifference: worst, closedForms: closed });
        }

        // The Bullet bodies are the boxes of the model, and the hinges count the angles of the model.
        {
            resetFor('wall');
            const start = s.planningWorld().start;
            // Before the first step every body stands where the model has it.
            const startBoxes = A.boxes(start);
            const placed = Math.max.apply(null, s.arm.bodies.map(function (body, index) {
                return distance3(s.modelPoint(body.entity.getPosition()), startBoxes[index].center);
            }));
            advance(0.5);
            const boxes = A.boxes(s.measuredAngles());
            let off = 0;
            let size = 0;
            let masks = true;
            s.arm.bodies.forEach(function (body, index) {
                off = Math.max(off, distance3(s.modelPoint(body.entity.getPosition()), boxes[index].center));
                const half = boxes[index].half;
                const scale = body.mesh.getLocalScale();
                const collision = body.entity.collision;
                const shapeHalf = collision.type === 'box' ? asArray(collision.halfExtents)
                    : [collision.radius, collision.height / 2, collision.radius];
                const meshHalf = [scale.x / 2, scale.y / 2, scale.z / 2];
                for (let k = 0; k < 3; k++) {
                    // A round body is a cylinder: its box in the model is as deep as it is wide.
                    const expected = body.round && k === 2 ? half[0] : half[k];
                    size = Math.max(size, Math.abs(meshHalf[k] - expected), Math.abs(shapeHalf[k] - expected));
                }
                const expected = s.OBSTACLE_GROUP | A.touches[body.group].reduce(function (mask, group) { return mask | 1 << group; }, 0);
                masks = masks && body.entity.rigidbody.group === 1 << body.group && body.entity.rigidbody.mask === expected &&
                    collision.type === (body.round ? 'cylinder' : 'box') && Boolean(body.probe) === (body.group !== 0);
            });
            // What can touch is the same from both sides.
            const symmetric = A.touches.every(function (list, group) {
                return list.every(function (other) { return A.touches[other].includes(group); });
            });
            // The angle that the controller measures from the bodies is the angle of the Bullet hinge.
            const hingeGap = Math.max.apply(null, s.arm.joints.map(function (joint) {
                return Math.abs(s.getJointAngle(joint) - s.hingeAngle(joint));
            }));
            const c = s.counts();
            check(s.arm.bodies.length === 11 && s.arm.joints.length === 6 && s.arm.constraints.length === 10 &&
                placed < 1e-6 &&
                // The joints give a few millimetres under the weight of the arm.
                off < 0.008 && size < 1e-6 && masks && symmetric && hingeGap < 0.01 &&
                c.bodies === 11 + s.planningWorld().obstacles.length && c.joints === 10,
            'The bodies of the arm are not the boxes of the model.', [placed, off, size, masks, symmetric, hingeGap, c]);
            results.push({ test: 'Bodies and model', placedMeters: placed, largestOffsetMillimeters: off * 1000,
                hingeDegrees: hingeGap, bodies: s.arm.bodies.length });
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

        // The distance query of Ammo, for cases that can be worked out by hand: the forearm (0.16 by 1.00 by
        // 0.20 m) stands upright beside the wall of the first scenario, which is 0.12 m thick (z from -0.06
        // to 0.06) and 1.5 m high, with its foot 1.1 m above the floor; the other bodies are far away.
        {
            resetFor('wall');
            const forearm = s.arm.bodies.findIndex(function (body) { return body.name === 'forearm'; });
            const asked = function (y, z, yawDegrees) {
                const poses = s.arm.bodies.map(function () {
                    return { position: new pc.Vec3(0, 50, 0), rotation: new pc.Quat() };
                });
                poses[forearm] = { position: s.scenePoint([-1.35, y, z]), rotation: s.sceneRotation(A.turn('y', yawDegrees || 0)) };
                return s.ammoClearance(poses).distance;
            };
            // Face to face 0.01, 0.3 and 0.9 m; overlapping by 0.02 and 0.05 m; 0.2 m above the top of the
            // wall; 1.2 m away, beyond the range of the query; turned by 45 deg, 0.4 m from the face.
            const faces = [asked(1.6, 0.16 + 0.01), asked(1.6, 0.16 + 0.3), asked(1.6, 0.16 + 0.9)];
            const overlaps = [asked(1.6, 0.16 - 0.02), asked(1.6, 0.16 - 0.05)];
            const above = asked(1.5 + 0.5 + 0.2, 0);
            const beyond = asked(1.6, 0.16 + 1.2);
            const turned = asked(1.6, 0.06 + 0.4, 45);
            check(near(faces[0], 0.01, 2e-4) && near(faces[1], 0.3, 2e-4) && near(faces[2], 0.9, 2e-4) &&
                near(overlaps[0], -0.02, 2e-4) && near(overlaps[1], -0.05, 2e-4) && near(above, 0.2, 2e-4) &&
                beyond === Infinity && near(turned, 0.4 - (0.08 + 0.10) * Math.SQRT1_2, 2e-4),
            'The distance query of Ammo is wrong.', [faces, overlaps, above, beyond, turned]);
            results.push({ test: 'Distance query', faces: faces, overlaps: overlaps, above: above, turned: turned });
        }

        // The model against Ammo: for random poses the gap of the model is never larger than the
        // distance that Ammo gives for the same pose. The model may be more careful, not less.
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
                    const ammoGap = s.ammoClearance(s.modelPoses(angles)).distance;
                    if (!isFinite(ammoGap) || gap > 0.9) {
                        continue;
                    }
                    compared++;
                    unsafe += gap > ammoGap + 0.002 ? 1 : 0;
                    exact += Math.abs(gap - ammoGap) < 0.002 ? 1 : 0;
                    careful = Math.max(careful, ammoGap - gap);
                    overlapBoth += gap < 0 && ammoGap < 0.002 ? 1 : 0;
                }
                report[key] = { compared: compared, unsafe: unsafe, sameWithin2mm: exact, mostCarefulMeters: careful,
                    overlapping: overlapBoth };
                check(compared > 800 && unsafe === 0 && exact > compared * 0.5 && overlapBoth > 50,
                    'The model lets the arm nearer to an obstacle than Ammo has it.', report);
            }
            results.push({ test: 'Model against Ammo', report: report });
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
                // Ammo has the arm within 20 mm of that: the model takes boxes for round bodies, and the arm lags.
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
            // Bullet keeps a contact point only for bodies within 2 cm of each other, and between two boxes
            // only where they overlap: the arm, which passes the shelf at 38 mm, makes no contact at all.
            check(bumper.events === 0 && bumper.early === 0 && bumper.count === 0,
                'Bullet reported a contact in a run that passes the shelf at a distance, or the bumper took one for a touch.', bumper);
            results.push({ test: 'Repeatable run, and no early contacts', seconds: s.task.seconds,
                events: bumper.events, eventsWithoutTouch: bumper.early });
        }

        // Without the planner the arm hits the wall.
        {
            resetFor('no-planner');
            run();
            const distance = s.ammoClearance().distance;
            const bumper = s.bumper;
            check(s.task.state === 'FAILED' && s.task.failure === 'The arm touched the wall' && bumper.count === 1 &&
                distance < s.TOUCH_DISTANCE && s.stats.planner.turns === 0 && s.task.seconds < 2.5 &&
                s.model.gaps(s.measuredAngles()).obstacle < 0.005,
            'The straight move did not hit the wall.', [s.task.state, s.task.failure, distance, bumper]);
            results.push({ test: 'No planner', failure: s.task.failure, seconds: s.task.seconds, distanceMeters: distance,
                touchedWith: bumper.body, events: bumper.events, eventsWithoutTouch: bumper.early, farthestMeters: bumper.earliest });
        }

        // No way: both ends are free, the trees never meet, and the planner gives up.
        {
            resetFor('no-way');
            advance(0.5);
            const startTool = s.physicalTool();
            run();
            const planner = s.planner;
            const moved = distance3(s.physicalTool(), startTool);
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
            // A paused page does not step.
            advance(0.1);
            const still = s.physicsTicks === ticks && s.planner.iterations === turns;
            s.stepOnce();
            s.stepOnce();
            check(s.paused && still && !s.app.systems.rigidbody.enabled && s.task.state === 'PLAN' && s.physicsTicks === ticks + 2 &&
                s.planner.iterations === turns + 2 * s.PLAN_TURNS_PER_TICK,
            'A step is not one tick of the physics and of the planner.', [still, s.physicsTicks - ticks, s.planner.iterations - turns]);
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
                    s.commandAngles(), s.measuredAngles(), s.physicalTool()));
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

        // Show Physics Shapes draws every collision shape, and Reset leaves nothing behind.
        {
            resetFor('wall');
            s.setPhysicsShapes(true);
            const bodies = s.counts().bodies;
            const shown = s.counts().overlays;
            check(shown === bodies && bodies === 13, 'Not every body has a physics shape to draw.', [shown, bodies]);
            s.setPhysicsShapes(false);
            check(s.counts().overlays === 0, 'The physics shapes were not hidden.');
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
                // A fresh world of a scenario always has the same objects.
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
