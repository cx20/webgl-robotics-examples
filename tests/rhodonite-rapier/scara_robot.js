// Run from the Rhodonite + Rapier SCARA Robot sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page. Positions are in the
// left-handed frame of the Babylon.js sample, as the page gives them (s.Vec3).
export function runScaraRobotTests() {
    const s = window.sample;
    const results = [];
    const K = ScaraKinematics;
    const T = ScaraTrajectory;
    const P = ScaraPrograms;
    const TIME_STEP = s.TIME_STEP;
    const DEG = s.DEG;
    const Vec3 = s.Vec3;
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
    // A fresh scene without the Auto Demo, with the parts on the feeder.
    function resetForTest() {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
    }
    // Runs until the program and its last move have ended.
    function finish(seconds) {
        return advance(seconds, function () {
            return !s.task.busy && !s.trajectory;
        });
    }
    function stageIndex(key) {
        return P.stages.findIndex(function (stage) { return stage.key === key; });
    }
    // Runs a stage and records the tool point of the bodies during every
    // move across the table.
    function runTracked(key) {
        const segments = {};
        s.runStage(stageIndex(key));
        const seconds = advance(120, function () {
            const step = s.task.step;
            if (step && step.op === 'move' && step.pose.x !== undefined) {
                segments[s.task.index] = segments[s.task.index] || { mode: step.mode, points: [] };
                segments[s.task.index].points.push(s.physicalTool().point);
            }
            return !s.task.busy;
        });
        return { seconds: seconds, segments: Object.values(segments) };
    }
    // Largest distance of the points from the straight line between the
    // first and the last one, in the plan view and in height.
    function bulge(points) {
        const first = points[0];
        const line = points[points.length - 1].subtract(first);
        const length = line.length();
        let largest = 0;
        for (const point of points) {
            const offset = point.subtract(first);
            const along = Vec3.Dot(offset, line) / (length * length);
            largest = Math.max(largest, offset.subtract(line.scale(along)).length());
        }
        return largest;
    }
    function move(mode, pose, form) {
        s.runProgram('manual', [P.move(mode, pose, 'test move', form ? { form: form } : {})]);
        return finish(12);
    }
    function largest(list, key) {
        return list.reduce(function (value, entry) { return Math.max(value, entry[key]); }, 0);
    }
    function horizontal(a, b) {
        return Math.hypot(a.x - b.x, a.z - b.z);
    }
    // Distance of a body from the origin, read from Rapier.
    function bodyDistance(body) {
        const p = body.translation();
        return Math.hypot(p.x, p.y, p.z);
    }
    // counts(): the Rapier bodies, colliders and joints, the entities of the
    // world and of the render pass, and the entities that Rhodonite keeps.
    function counts() {
        return s.counts();
    }

    s.stopLoop();
    try {
        // Kinematics: forward and inverse agree in both arm forms.
        {
            let worst = 0;
            let count = 0;
            for (const shoulder of [-130, -90, -45, 0, 37, 90, 130]) {
                for (const elbow of [-145, -90, -30, -1, 1, 30, 90, 145]) {
                    for (const stroke of [0, 0.1, 0.22]) {
                        for (const tool of [-170, -20, 0, 75, 170]) {
                            const joints = [shoulder, elbow, stroke, tool];
                            const pose = K.forward(joints);
                            for (const yaw of [pose.yaw, K.wrap(pose.yaw)]) {
                                const back = K.inverse({ x: pose.x, z: pose.z, height: pose.height, yaw: yaw },
                                    pose.form, tool);
                                check(back.reachable, 'A pose of the arm has no inverse.', [joints, back.reason]);
                                back.joints.forEach(function (value, index) {
                                    worst = Math.max(worst, Math.abs(value - joints[index]));
                                });
                                count++;
                            }
                        }
                    }
                }
            }
            check(worst < 1e-9, 'Forward and inverse kinematics do not agree.', worst);
            const reach = K.reach();
            check(Math.abs(reach.outer - 0.75) < 1e-12 && Math.abs(reach.inner - Math.sqrt(
                0.42 * 0.42 + 0.33 * 0.33 + 2 * 0.42 * 0.33 * Math.cos(145 * DEG))) < 1e-12,
            'The reach of the arm is wrong.', reach);
            // The other arm form reaches the same pose with other joints.
            const pose = { x: 0.45, z: -0.2, height: 0.5, yaw: 30 };
            const righty = K.inverse(pose, K.RIGHTY);
            const lefty = K.inverse(pose, K.LEFTY);
            const again = K.forward(lefty.joints);
            check(righty.reachable && lefty.reachable && righty.joints[1] > 0 && lefty.joints[1] < 0 &&
                Math.abs(righty.joints[1] + lefty.joints[1]) < 1e-9 &&
                Math.hypot(again.x - pose.x, again.z - pose.z) < 1e-12 && Math.abs(K.wrap(again.yaw - pose.yaw)) < 1e-9 &&
                K.forward(righty.joints).form === K.RIGHTY && again.form === K.LEFTY,
            'The two arm forms do not reach the same pose.', [righty, lefty]);
            const reason = function (target, form) {
                const result = K.inverse(Object.assign({ height: 0.5, yaw: 0 }, target), form || K.RIGHTY);
                check(!result.reachable, 'A pose out of reach has an inverse.', target);
                return result.reason;
            };
            check(reason({ x: 0.8, z: 0 }).includes('the arm reaches 0.750 m') &&
                reason({ x: 0.1, z: 0.1 }).includes('the arm folds to 0.241 m') &&
                reason({ x: -0.5, z: 0 }).startsWith('Shoulder would be at 139.1 deg') &&
                reason({ x: -0.5, z: 0 }, K.LEFTY).startsWith('Shoulder would be at -139.1 deg') &&
                reason({ x: 0.5, z: 0, height: 0.3 }).startsWith('Stroke would be at 0.265 m') &&
                reason({ x: K.forward([0, 90, 0, 0]).x, z: K.forward([0, 90, 0, 0]).z, yaw: 270 })
                    .startsWith('Tool rotation would be at'),
            'The reasons for a pose out of reach are wrong.');
            for (const form of [K.RIGHTY, K.LEFTY]) {
                const outline = K.workspaceOutline(form, 3);
                check(outline.length > 100 && outline[0].join() === outline[outline.length - 1].join() &&
                    outline.every(function (point) {
                        const radius = Math.hypot(point[0], point[1]);
                        return radius > reach.inner - 1e-9 && radius < reach.outer + 1e-9;
                    }), 'The outline of the reach is wrong.', form);
            }
            // Every place of the cell is in reach in the form that the programs use.
            for (const place of P.feeder.concat(P.pallet, [P.heavy])) {
                for (const height of [P.TRAVEL_HEIGHT, P.pickHeight(place)]) {
                    const result = K.inverse({ x: place.x, z: place.z, height: height, yaw: place.yaw }, K.RIGHTY);
                    check(result.reachable, 'A place of the cell is out of reach.', [place.name, result.reason]);
                }
            }
            results.push({ test: 'Kinematics', poses: count, roundTrip: worst, inner: reach.inner, outer: reach.outer });
        }

        // Moves: PTP and LIN keep every joint inside its speed and acceleration.
        {
            // Largest share of the speed and of the acceleration of a joint
            // that the move uses, sampled at the physics step.
            const shares = function (plan) {
                let previous = plan.joints(0);
                let previousRate = null;
                let speed = 0;
                let acceleration = 0;
                for (let time = TIME_STEP; time < plan.duration + TIME_STEP; time += TIME_STEP) {
                    const joints = plan.joints(time);
                    const rate = joints.map(function (value, index) { return (value - previous[index]) / TIME_STEP; });
                    K.joints.forEach(function (spec, index) {
                        speed = Math.max(speed, Math.abs(rate[index]) / spec.speed);
                        if (previousRate) {
                            acceleration = Math.max(acceleration,
                                Math.abs(rate[index] - previousRate[index]) / TIME_STEP / spec.acceleration);
                        }
                    });
                    previous = joints;
                    previousRate = rate;
                }
                return { speed: speed, acceleration: acceleration };
            };
            const from = K.inverse({ x: 0.36, z: -0.36, height: 0.55, yaw: 0 }, K.RIGHTY).joints;
            const to = K.inverse({ x: 0.56, z: 0.36, height: 0.48, yaw: 90 }, K.RIGHTY, from[3]).joints;
            const ptp = T.ptp(from, to);
            let slowest = T.MIN_SECONDS;
            K.joints.forEach(function (spec, index) {
                slowest = Math.max(slowest, T.quinticSeconds(Math.abs(to[index] - from[index]), spec.speed, spec.acceleration));
            });
            const ptpShares = shares(ptp);
            check(Math.abs(ptp.duration - slowest) < 1e-12 && ptp.joints(0).join() === from.join() &&
                ptp.joints(ptp.duration).join() === to.join() && ptp.joints(ptp.duration + 1).join() === to.join() &&
                ptpShares.speed <= 1 + 1e-9 && ptpShares.acceleration <= 1 + 1e-9 &&
                Math.max(ptpShares.speed, ptpShares.acceleration) > 0.98,
            'The PTP move is wrong.', [ptp.duration, slowest, ptpShares]);
            // The tool point of a PTP move leaves the straight line; that of a LIN move stays on it.
            const start = K.forward(from);
            const offLine = function (plan) {
                let worst = 0;
                for (let time = 0; time <= plan.duration; time += TIME_STEP) {
                    const pose = K.forward(plan.joints(time));
                    const end = K.forward(plan.target);
                    const line = [end.x - start.x, end.z - start.z, end.height - start.height];
                    const offset = [pose.x - start.x, pose.z - start.z, pose.height - start.height];
                    const along = (offset[0] * line[0] + offset[1] * line[1] + offset[2] * line[2]) /
                        (line[0] * line[0] + line[1] * line[1] + line[2] * line[2]);
                    worst = Math.max(worst, Math.hypot(offset[0] - along * line[0], offset[1] - along * line[1],
                        offset[2] - along * line[2]));
                }
                return worst;
            };
            const lin = T.lin(from, { x: 0.56, z: 0.36, height: 0.48, yaw: 90 });
            const linShares = shares(lin);
            const cartesian = T.quinticSeconds(lin.length, T.LINEAR.speed, T.LINEAR.acceleration);
            check(!lin.error && lin.target.every(function (value, index) { return Math.abs(value - to[index]) < 1e-9; }) &&
                offLine(lin) < 1e-9 && offLine(ptp) > 0.05 &&
                lin.duration >= cartesian - 1e-12 && linShares.speed <= 1.02 && linShares.acceleration <= 1.05,
            'The LIN move is wrong.', [lin.duration, cartesian, linShares, offLine(lin), offLine(ptp)]);
            // A line that passes the shoulder closely needs fast joints, so it takes longer.
            const near = K.inverse({ x: 0.26, z: -0.25, height: 0.55, yaw: 0 }, K.RIGHTY).joints;
            const close = T.lin(near, { x: 0.26, z: 0.25, height: 0.55, yaw: 0 });
            const closeShares = shares(close);
            check(!close.error && close.duration > 1.05 * T.quinticSeconds(0.5, T.LINEAR.speed, T.LINEAR.acceleration) &&
                closeShares.speed <= 1.02 && closeShares.acceleration <= 1.05 &&
                Math.max(closeShares.speed, closeShares.acceleration) > 0.9,
            'A straight line near the shoulder does not slow down for the joints.', [close.duration, closeShares]);
            // A line through the area that the arm cannot fold into is refused; a PTP move between its ends is not.
            const side = K.inverse({ x: 0.2, z: -0.3, height: 0.55, yaw: 0 }, K.RIGHTY);
            const through = T.lin(side.joints, { x: 0.2, z: 0.3, height: 0.55, yaw: 0 });
            const other = K.inverse({ x: 0.2, z: 0.3, height: 0.55, yaw: 0 }, K.RIGHTY);
            check(side.reachable && other.reachable && typeof through.error === 'string' &&
                through.error.startsWith('The straight line leaves the reach of the arm after') &&
                T.ptp(side.joints, other.joints).duration > 0,
            'A straight line through the middle is not refused.', through.error);
            results.push({ test: 'PTP and LIN moves', ptpSeconds: ptp.duration, linSeconds: lin.duration,
                ptpOffLine: offLine(ptp), linOffLine: offLine(lin), nearShoulderSeconds: close.duration });
        }

        // The program runner, with handlers that only record.
        {
            const calls = [];
            let refuse = '';
            const runner = new ScaraTask({
                move: function (step) { calls.push('move ' + step.label); return refuse; },
                vacuum: function (on) { calls.push('vacuum ' + on); },
                mark: function (name) { calls.push('mark ' + name); },
                failed: function (reason) { calls.push('failed ' + reason); }
            });
            const context = { ready: false, holding: false, released: true };
            const program = P.transfer(P.feeder[0], P.pallet[0], 'PTP', { part: 0, place: P.pallet[0] });
            runner.run(program);
            check(runner.busy && runner.index === 0 && calls.join() === 'move PTP to above feeder place 1',
                'The program did not start with its first step.', calls);
            runner.update(1, context);
            check(runner.index === 0, 'A move ended before the tool arrived.');
            context.ready = true;
            runner.update(TIME_STEP, context);
            runner.update(TIME_STEP, context);
            check(runner.index === 2 && calls[2] === 'vacuum true', 'The vacuum was not switched on.', calls);
            runner.update(1, context);
            check(runner.index === 2, 'The lift began without a part on the cup.');
            context.holding = true;
            context.released = false;
            runner.update(TIME_STEP, context);
            for (let i = 0; i < 3; i++) {
                runner.update(TIME_STEP, context);
            }
            check(runner.index === 6 && calls[6] === 'vacuum false', 'The part was not carried to its place.', calls);
            runner.update(1, context);
            check(runner.index === 6, 'The cup left before the part was at rest.');
            context.holding = false;
            context.released = true;
            runner.update(TIME_STEP, context);
            check(runner.index === 8 && calls[7] === 'mark placed', 'The mark was not passed on.', calls);
            runner.update(TIME_STEP, context);
            check(runner.state === 'DONE' && !runner.busy && runner.step === null, 'The program did not end.');
            // A part that comes off, a move that is refused, and a tool that does not arrive.
            runner.run(program);
            for (let i = 0; i < 3; i++) {
                runner.update(TIME_STEP, context);
            }
            context.holding = true;
            runner.update(1, context);
            context.holding = false;
            runner.update(TIME_STEP, context);
            check(runner.state === 'FAILED' && runner.failure === 'The part came off the cup' &&
                calls[calls.length - 1] === 'failed The part came off the cup', 'A lost part did not end the program.');
            refuse = 'Out of reach';
            runner.run(program);
            check(runner.state === 'FAILED' && runner.failure === 'Out of reach', 'A refused move did not end the program.');
            refuse = '';
            context.ready = false;
            runner.run(program);
            runner.update(ScaraTask.MOVE_TIMEOUT + 0.1, context);
            check(runner.state === 'FAILED' && runner.failure === 'The tool did not arrive',
                'A tool that does not arrive did not end the program.');
            runner.run(program);
            runner.stop();
            check(runner.state === 'IDLE' && !runner.busy, 'A stopped program still runs.');
            results.push({ test: 'Program runner', steps: program.length });
        }

        // The arm at rest, and the tool where the kinematics put it.
        {
            resetForTest();
            advance(2);
            const measured = s.measuredJoints();
            const rest = s.physicalTool();
            check(measured.every(function (value, index) {
                return Math.abs(value - s.HOME_JOINTS[index]) < (index === 2 ? 0.0001 : 0.02);
            }), 'The arm does not rest in its home position.', measured);
            const home = s.commandToolPoint();
            const sag = home.y - rest.point.y;
            // The Rapier joints hold the tool within hundredths of a millimetre, where the Havok constraints
            // let it hang 2.8 mm low: the sag may be zero.
            check(horizontal(home, rest.point) < 0.002 && sag > -0.0001 && sag < 0.004 && Math.abs(rest.yaw) < 0.1 &&
                Math.acos(Math.min(1, -rest.down.y)) / DEG < 1.5,
            'The tool is not where the kinematics put it.', [horizontal(home, rest.point), sag, rest.yaw]);
            // Rapier keeps masses in 32-bit floats.
            check(Math.abs(s.robot.toolBody.mass() - 0.30) < 1e-6 && s.parts.length === 7 &&
                Math.abs(s.parts[0].body.mass() - 0.15) < 1e-6 &&
                Math.abs(s.parts[6].body.mass() - 1) < 1e-6 &&
                Math.abs(s.vacuumCapacity() - 5000 * Math.PI * 0.02 * 0.02 * 0.9) < 1e-9,
            'The masses or the holding force are wrong.');
            // Poses in both arm forms: every joint turns the right way. The
            // low pose beside the table is reached from above it: a PTP move
            // straight to it from the pose before drags the cup across the
            // table into the corner of the feeder plate. The Havok stroke
            // gives way there, so that the cup climbs onto the plate; the
            // stroke of the Rapier joint does not, and the arm stops with
            // 'The tool did not arrive' (as in the PhysX port).
            let worstPlan = 0;
            let worstSag = 0;
            let worstYaw = 0;
            let worstJoint = 0;
            for (const target of [
                [{ x: 0.3, z: 0.3, height: 0.55, yaw: 0 }, K.RIGHTY], [{ x: 0.3, z: 0.3, height: 0.50, yaw: 45 }, K.LEFTY],
                [{ x: 0.6, z: -0.3, height: 0.55, yaw: -90 }, K.LEFTY], [{ x: 0.74, z: 0, height: 0.48, yaw: 120 }, K.RIGHTY],
                [{ x: 0.1, z: -0.4, height: 0.55, yaw: 0 }, K.RIGHTY],
                [{ x: 0.1, z: -0.4, height: 0.36, yaw: 0 }, K.RIGHTY], [{ x: 0.1, z: 0.4, height: 0.565, yaw: 10 }, K.LEFTY]]) {
                move('PTP', target[0], target[1]);
                check(s.task.state === 'DONE', 'A manual move did not end.', [target, s.task.failure,
                    s.physicalTool().point.asArray()]);
                advance(0.5);
                const tool = s.physicalTool();
                const joints = s.measuredJoints();
                check((joints[1] > 0) === (target[1] > 0), 'The arm is not in the form that was asked for.', target);
                worstPlan = Math.max(worstPlan, Math.hypot(tool.point.x - target[0].x, tool.point.z - target[0].z));
                worstSag = Math.max(worstSag, Math.abs(target[0].height - tool.point.y));
                worstYaw = Math.max(worstYaw, Math.abs(K.wrap(tool.yaw - target[0].yaw)));
                s.commandJoints().forEach(function (value, index) {
                    worstJoint = Math.max(worstJoint, Math.abs(value - joints[index]) / (index === 2 ? 0.001 : 1));
                });
            }
            check(worstPlan < 0.003 && worstSag < 0.004 && worstYaw < 0.3 && worstJoint < 0.05,
                'The tool does not reach its poses.', [worstPlan, worstSag, worstYaw, worstJoint]);
            results.push({ test: 'Arm at rest and tool poses', sag: sag, worstPlan: worstPlan, worstSag: worstSag,
                worstYaw: worstYaw });
        }

        // Show Physics Shapes draws every Rapier collider as the wireframe of a
        // shape of its size, at its place, and the colliders have the sizes of
        // the meshes of the Babylon.js sample. The 17 bodies of the Babylon.js
        // sample have 18 colliders: the tool has a plate and a cup.
        {
            resetForTest();
            advance(0.5);
            s.syncVisuals();
            s.setPhysicsShapes(true);
            const Rn = s.Rn;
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
            // Full sizes of the collider shapes (m), sorted, against those of the meshes.
            const sizes = [];
            const shapes = [];
            s.world.colliders.forEach(function (collider) {
                const shape = collider.shape;
                const half = shape.halfExtents
                    ? [shape.halfExtents.x, shape.halfExtents.y, shape.halfExtents.z]
                    : [shape.radius, shape.halfHeight, shape.radius];
                sizes.push(half.map(function (value) { return Math.round(value * 2e5) / 1e2; }).join('x'));
                shapes.push({ handle: collider.handle, bounds: boundsOf(collider.translation(), collider.rotation(), half) });
            });
            const PART = P.PART;
            const expected = ['440x40x440', '220x660x220', '560x80x140', '450x80x120', '36x420x36', '180x20x50', '40x25x40',
                '480x30x880', '350x10x180', '260x10x240', '6000x100x6000'];
            for (let i = 0; i < 7; i++) {
                expected.push([PART.length, PART.thickness, PART.width].map(function (value) { return value * 1000; }).join('x'));
            }
            check(sizes.slice().sort().join() === expected.slice().sort().join() && s.world.bodies.len() === 17,
                'The colliders do not have the sizes of the meshes.', [sizes, s.world.bodies.len()]);
            const wireframes = function () {
                const list = [];
                for (const entity of s.app.renderPass.entities) {
                    const component = entity.getMesh && entity.getMesh();
                    const primitive = component && component.mesh && component.mesh.primitives[0];
                    const node = entity.getSceneGraph();
                    if (!primitive || primitive.primitiveMode !== Rn.PrimitiveMode.Lines ||
                        primitive.material !== s.materials.shape || !node.isVisible) {
                        continue;
                    }
                    const box = node.worldMergedAABB;
                    list.push([box.minPoint.x, box.minPoint.y, box.minPoint.z,
                        box.maxPoint.x, box.maxPoint.y, box.maxPoint.z]);
                }
                return list;
            };
            const drawn = wireframes();
            let largestDifference = 0;
            for (const shape of shapes) {
                let nearest = Infinity;
                for (const bounds of drawn) {
                    nearest = Math.min(nearest, Math.max.apply(null, bounds.map(function (value, index) {
                        return Math.abs(value - shape.bounds[index]);
                    })));
                }
                largestDifference = Math.max(largestDifference, nearest);
            }
            // A wireframe is drawn 1 mm outside its shape.
            check(shapes.length === 18 && drawn.length === 18 && largestDifference < 0.002,
                'Show Physics Shapes does not draw the colliders.', [shapes.length, drawn.length, largestDifference]);
            const toggle = document.getElementById('shapes');
            toggle.checked = false;
            toggle.dispatchEvent(new Event('change', { bubbles: true }));
            check(wireframes().length === 0 && !s.shapesVisible, 'The physics shapes were not hidden.');
            results.push({ test: 'Physics shapes', bodies: s.world.bodies.len(), colliders: shapes.length,
                wireframes: drawn.length, largestDifferenceMillimeters: largestDifference * 1000 });
        }

        // Stage 1 and 2: to the pallet with PTP moves, and back on straight lines.
        {
            resetForTest();
            advance(1);
            const ptp = runTracked('ptp');
            check(s.task.state === 'DONE' && s.stats.placements.length === 6, 'The PTP stage did not end.', s.task.failure);
            const toPallet = s.stats.placements.slice();
            // Every part lies on its place of the pallet, turned by 90 deg, flat and at rest.
            s.parts.slice(0, 6).forEach(function (part, index) {
                const error = s.placementError(part, P.pallet[index]);
                check(error.distance < 0.002 && error.angle < 0.5 &&
                    Math.abs(part.view.position.y - (P.pallet[index].surface + P.PART.thickness / 2)) < 0.001 &&
                    s.bodySpeed(part.body) < 0.01, 'A part is not on its place of the pallet.', [index, error]);
            });
            const ptpBulges = ptp.segments.map(function (segment) { return bulge(segment.points); });
            const ptpSlip = s.stats.largestSlip;
            check(ptp.segments.length === 12 && ptp.segments.every(function (segment) { return segment.mode === 'PTP'; }) &&
                Math.max.apply(null, ptpBulges) > 0.05 && ptpSlip < 0.001,
            'The PTP moves are not what they should be.', [ptpBulges, ptpSlip]);
            advance(1);
            const lin = runTracked('lin');
            check(s.task.state === 'DONE' && s.stats.placements.length === 12, 'The LIN stage did not end.', s.task.failure);
            s.parts.slice(0, 6).forEach(function (part, index) {
                const error = s.placementError(part, P.feeder[index]);
                check(error.distance < 0.002 && error.angle < 0.5, 'A part is not back on its place of the feeder.', [index, error]);
            });
            const linBulges = lin.segments.map(function (segment) { return bulge(segment.points); });
            check(lin.segments.length === 12 && lin.segments.every(function (segment) { return segment.mode === 'LIN'; }) &&
                Math.max.apply(null, linBulges) < 0.003 && s.stats.largestSlip < 0.001,
            'The tool does not follow straight lines.', [linBulges, s.stats.largestSlip]);
            const seconds = { ptp: s.stats.stages.ptp.seconds, lin: s.stats.stages.lin.seconds };
            check(seconds.lin > seconds.ptp + 1 && seconds.ptp > s.stats.stages.ptp.planned &&
                seconds.ptp < s.stats.stages.ptp.planned + 4 && seconds.lin < s.stats.stages.lin.planned + 4 &&
                s.stats.failures === 0,
            'The times of the two stages are wrong.', [seconds, s.stats.stages]);
            s.updateReadouts();
            check(document.getElementById('stage-times').textContent ===
                seconds.ptp.toFixed(1) + ' s / ' + seconds.lin.toFixed(1) + ' s' &&
                document.getElementById('result').textContent.startsWith('Back to the feeder on straight lines: done in'),
            'The readouts do not show the times.', document.getElementById('stage-times').textContent);
            results.push({ test: 'PTP and LIN palletising', ptpSeconds: seconds.ptp, linSeconds: seconds.lin,
                placement: largest(toPallet, 'distance'), placementBack: largest(s.stats.placements.slice(6), 'distance'),
                angle: largest(s.stats.placements, 'angle'), ptpBulge: Math.max.apply(null, ptpBulges),
                linBulge: Math.max.apply(null, linBulges), slip: s.stats.largestSlip, toolError: s.stats.largestToolError });
        }

        // Stage 3: one point in two arm forms.
        {
            resetForTest();
            advance(1);
            const elbows = [];
            s.runStage(stageIndex('forms'));
            let seen = 0;
            advance(30, function () {
                if (s.stats.forms.length > seen) {
                    seen = s.stats.forms.length;
                    elbows.push(s.measuredJoints()[1]);
                }
                return !s.task.busy;
            });
            check(s.task.state === 'DONE' && s.stats.forms.length === 4, 'The stage of the arm forms did not end.', s.task.failure);
            s.stats.forms.forEach(function (entry, index) {
                const point = entry.point === 'point A' ? P.pointA : P.pointB;
                check((elbows[index] > 0) === (entry.form > 0) && Math.hypot(entry.x - point.x, entry.z - point.z) < 0.003 &&
                    Math.abs(entry.y - P.FORM_HEIGHT) < 0.004 && Math.abs(entry.yaw) < 0.3,
                'The tool is not at its point in this arm form.', entry);
            });
            const difference = s.formDifference();
            check(s.stats.forms.map(function (entry) { return entry.form; }).join() === '1,-1,-1,1' &&
                difference > 0 && difference < 0.004, 'The two arm forms do not meet in one point.', difference);
            finish(5);
            results.push({ test: 'Two arm forms', difference: difference, seconds: s.stats.stages.forms.seconds });
        }

        // Stage 4: the standard cycle with a part on the cup.
        {
            resetForTest();
            advance(1);
            s.runStage(stageIndex('cycle'));
            let highest = 0;
            let lowest = Infinity;
            advance(60, function () {
                if (s.stats.cycles.length > 0 && s.stats.cycles.length < P.CYCLE.count && s.vacuum.part) {
                    highest = Math.max(highest, s.vacuum.part.view.position.y);
                    lowest = Math.min(lowest, s.vacuum.part.view.position.y);
                }
                return !s.task.busy;
            });
            check(s.task.state === 'DONE' && s.stats.cycles.length === P.CYCLE.count, 'The standard cycle did not end.',
                s.task.failure);
            const times = s.stats.cycles.map(function (cycle) { return cycle.seconds; });
            const planned = s.stats.cycles[0].planned;
            const error = s.placementError(s.parts[0], P.feeder[0]);
            check(Math.max.apply(null, times) - Math.min.apply(null, times) < 0.05 && times[0] >= planned &&
                times[0] < planned + 0.4 && Math.abs(highest - lowest - P.CYCLE.lift) < 0.005 &&
                s.stats.largestSlip < 0.001 && error.distance < 0.002 && error.angle < 0.5,
            'The standard cycle is not what it should be.', [times, planned, highest - lowest, s.stats.largestSlip, error]);
            results.push({ test: 'Standard cycle', seconds: times[0], planned: planned, lift: highest - lowest,
                slip: s.stats.largestSlip });
        }

        // Stage 5: the heavy part stays on the table, unless the vacuum is strong enough.
        {
            resetForTest();
            advance(1);
            let heavy = s.parts[6];
            const before = heavy.view.position.clone();
            s.runStage(stageIndex('heavy'));
            finish(30);
            advance(1);
            check(s.task.state === 'FAILED' && s.task.failure === 'The part came off the cup' && s.stats.failures === 0 &&
                s.stats.stages.heavy.failed && s.message.startsWith('Failed, as it should') && !s.vacuum.on &&
                Vec3.Distance(before, heavy.view.position) < 0.002 &&
                s.vacuumCapacity() < heavy.mass * s.GRAVITY,
            'The heavy part did not stay on the table.', [s.task.state, s.task.failure, heavy.view.position.asArray()]);
            // The vacuum has to carry the weight of the part and its acceleration at the start of the lift:
            // 1 kg * (9.81 + 5) m/s^2 = 14.8 N. 12 kPa hold with 13.6 N: the part leaves the table and comes off.
            // `offset` (m) moves the part along X before the program starts. `gap` is the largest gap between
            // cup and part while the tool goes up with it.
            let gap = 0;
            const liftHeavy = function (pressure, offset) {
                input('pressure', pressure);
                check(s.vacuum.pressure === pressure &&
                    document.getElementById('pressure-value').textContent === pressure.toFixed(1) + ' kPa',
                'The pressure was not set.');
                let highest = 0;
                gap = 0;
                s.resetParts();
                heavy = s.parts[6];
                if (offset) {
                    s.shiftPart(heavy, new Vec3(offset, 0, 0));
                }
                s.runStage(stageIndex('heavy'));
                advance(30, function () {
                    highest = Math.max(highest, heavy.view.position.y - before.y);
                    if (s.vacuum.part === heavy && s.task.step && s.task.step.label === 'Up with the part') {
                        gap = Math.max(gap, s.vacuum.gap);
                    }
                    return !s.task.busy;
                });
                advance(1);
                return highest;
            };
            const needed = heavy.mass * (s.GRAVITY + K.joints[2].acceleration);
            // Rapier deviation, as in the PhysX port: the stiff Rapier joints put the cup exactly over the middle
            // of the part, so at 12 kPa the part falls a few mm behind the cup and nothing tilts it; it is carried
            // up. The compliant Havok arm puts the cup 2.6 mm off the middle: when the gap opens, the part swings
            // under the pull by atan(2.6 / 10) = 14.6 deg, beyond the 12 deg that break the seal. Here the vacuum
            // has to fall short with the cup in the middle, and the part placed 2.6 mm off the middle has to come
            // off as in the Babylon.js test, with the same thresholds.
            const centred = liftHeavy(12);
            const centredGap = gap;
            check(s.vacuumCapacity() < needed && s.task.state === 'DONE' && centredGap > 0.002 &&
                centredGap < 0.010 && centred > 0.04,
            'The vacuum did not fall short during the lift.', [s.task.state, s.task.failure, centred, centredGap]);
            const partly = liftHeavy(12, -0.0026);
            check(s.vacuumCapacity() > heavy.mass * s.GRAVITY && s.vacuumCapacity() < needed && s.task.state === 'FAILED' &&
                s.task.failure === 'The part came off the cup' && partly > 0.005 && partly < 0.04 &&
                s.placementError(heavy, P.heavy).distance < 0.02,
            'The heavy part did not come off during the lift.', [s.task.state, partly, s.placementError(heavy, P.heavy)]);
            const lifted = liftHeavy(15);
            const strongGap = gap;
            const error = s.placementError(heavy, P.heavy);
            check(s.vacuumCapacity() > needed && s.task.state === 'DONE' &&
                Math.abs(lifted - (P.TRAVEL_HEIGHT - P.pickHeight(P.heavy)) - P.PICK_GAP) < 0.005 &&
                error.distance < 0.004 && error.angle < 1 && !s.stats.stages.heavy.failed && strongGap < 0.002,
            'A stronger vacuum did not lift the heavy part.', [s.task.state, s.task.failure, lifted, error, strongGap]);
            // Without the vacuum a part falls off the cup.
            s.runProgram('manual', P.transfer(P.feeder[0], P.pallet[0], 'PTP', { part: 0, place: P.pallet[0] }).slice(0, 4));
            finish(10);
            check(s.task.state === 'DONE' && s.vacuum.part === s.parts[0] &&
                s.parts[0].view.position.y > P.TRAVEL_HEIGHT - P.PART.thickness - 0.005, 'The part was not lifted.');
            document.getElementById('vacuum').click();
            advance(1);
            check(!s.vacuum.on && s.vacuum.part === null && s.parts[0].view.position.y < P.feeder[0].surface + 0.03,
                'The part did not fall without the vacuum.', s.parts[0].view.position.y);
            results.push({ test: 'Heavy part and vacuum', capacity: 5000 * Math.PI * 0.0004 * 0.9, needed: needed,
                liftedAt12kPa: partly, liftedAt15kPa: lifted, centredAt12kPa: centred, gapAt12kPa: centredGap,
                gapAt15kPa: strongGap });
        }

        // Manual moves that are refused, and the table in the way.
        {
            resetForTest();
            advance(1);
            const before = s.commandJoints();
            move('PTP', { x: 0.9, z: 0, height: 0.55, yaw: 0 }, K.RIGHTY);
            check(s.task.state === 'FAILED' && s.task.failure.includes('the arm reaches 0.750 m') &&
                s.commandJoints().join() === before.join() && s.message.startsWith('Failed: The point is 0.900 m'),
            'A target out of reach was not refused.', s.task.failure);
            move('LIN', { x: 0.5, z: 0.2, height: 0.55, yaw: 0 }, K.LEFTY);
            check(s.task.state === 'FAILED' && s.task.failure === 'A straight move cannot change the arm form' &&
                s.commandJoints().join() === before.join(), 'A straight move into the other arm form was not refused.');
            move('PTP', { x: 0.2, z: -0.3, height: 0.55, yaw: 0 }, K.RIGHTY);
            check(s.task.state === 'DONE', 'The move beside the pedestal did not end.', s.task.failure);
            const beside = s.commandJoints();
            move('LIN', { x: 0.2, z: 0.3, height: 0.55, yaw: 0 });
            check(s.task.state === 'FAILED' && s.task.failure.startsWith('The straight line leaves the reach of the arm') &&
                s.commandJoints().join() === beside.join(), 'A straight line through the middle was not refused.', s.task.failure);
            check(s.stats.failures === 3, 'The failures were not counted.', s.stats.failures);
            // The table stops the cup; the arm then holds where it is.
            move('PTP', { x: 0.5, z: 0, height: 0.55, yaw: 0 }, K.RIGHTY);
            move('PTP', { x: 0.5, z: 0, height: 0.42, yaw: 0 }, K.RIGHTY);
            const tool = s.physicalTool();
            check(s.task.state === 'FAILED' && s.task.failure === 'The tool did not arrive' &&
                Math.abs(tool.point.y - P.TABLE.height) < 0.003 &&
                Math.abs(s.commandJoints()[2] - s.measuredJoints()[2]) < 0.001, 'The table did not stop the cup.',
            [s.task.failure, tool.point.y]);
            s.runProgram('manual', P.home());
            finish(10);
            check(s.task.state === 'DONE' && s.toolError() < 0.005, 'The arm did not come home from the table.', s.toolError());
            // The fields of the target say whether it is in reach.
            input('target-x', 0.9);
            check(document.getElementById('reach').textContent.startsWith('Out of reach. The point is 0.900 m'),
                'The target fields do not report a point out of reach.', document.getElementById('reach').textContent);
            input('target-x', 0.4);
            input('target-z', 0.3);
            input('target-yaw', 90);
            input('form', K.LEFTY);
            input('mode', 'LIN');
            check(document.getElementById('reach').textContent === 'Reachable', 'The target fields do not report a point in reach.');
            document.getElementById('move').click();
            check(s.task.state === 'FAILED' && s.task.failure === 'A straight move cannot change the arm form',
                'The Move Tool button did not use the target fields.', s.task.failure);
            input('mode', 'PTP');
            document.getElementById('move').click();
            finish(10);
            advance(0.5);
            const reached = s.physicalTool();
            check(s.task.state === 'DONE' && Math.hypot(reached.point.x - 0.4, reached.point.z - 0.3) < 0.003 &&
                Math.abs(K.wrap(reached.yaw - 90)) < 0.3 && s.measuredJoints()[1] < 0, 'The Move Tool button did not move the tool.');
            document.getElementById('home').click();
            finish(10);
            check(s.task.state === 'DONE' && s.measuredJoints()[1] > 0, 'The Home button did not bring the arm home.');
            results.push({ test: 'Manual moves', failures: s.stats.failures });
        }

        // Buttons, Pause and Step.
        {
            resetForTest();
            advance(1);
            s.updateReadouts();
            const disabled = function (id) { return document.getElementById(id).disabled; };
            check(!disabled('move') && !disabled('run') && !disabled('program') && !disabled('vacuum') &&
                document.getElementById('run').textContent === 'Run Program' &&
                document.getElementById('demo-stage').textContent === 'Manual', 'The manual controls are not ready.');
            input('program', 'cycle');
            document.getElementById('run').click();
            advance(2);
            s.updateReadouts();
            check(s.task.busy && s.programName === 'cycle' && disabled('move') && disabled('program') && !disabled('run') &&
                document.getElementById('run').textContent === 'Stop Program' &&
                document.getElementById('demo-stage').textContent === 'Standard cycle 25-300-25 mm',
            'The Run Program button did not start the program.');
            document.getElementById('run').click();
            check(!s.task.busy && s.task.state === 'IDLE', 'The Stop Program button did not stop the program.');
            finish(5);
            advance(1);
            s.updateReadouts();
            check(!disabled('move') && s.toolSpeed < 0.01 && s.vacuum.part === s.parts[0], 'The arm did not stop with its part.');
            document.getElementById('reset-parts').click();
            check(!s.vacuum.on && s.parts.length === 7 && s.placementError(s.parts[0], P.feeder[0]).distance < 1e-6,
                'Reset Parts did not put the parts back.');
            s.setPaused(true);
            const ticks = s.physicsTicks;
            const joints = s.measuredJoints().join();
            // Thirty rendered frames while paused.
            for (let i = 0; i < 30; i++) {
                s.advanceFrame(16.7);
                s.draw();
            }
            check(s.physicsTicks === ticks && s.measuredJoints().join() === joints && s.paused &&
                document.getElementById('pause').textContent === 'Resume', 'Pause did not stop the simulation.');
            document.getElementById('step').click();
            check(s.physicsTicks === ticks + 1 && s.paused, 'Step did not advance one tick.');
            s.setPaused(false);
            s.setDemo(true);
            s.updateReadouts();
            check(s.autoDemo && disabled('move') && disabled('run') && disabled('vacuum'),
                'The manual controls work during the Auto Demo.');
            results.push({ test: 'Buttons, Pause and Step' });
        }

        // Auto Demo: a whole loop and the first stage of the next.
        {
            s.resetSimulation();
            s.setPhysicsShapes(false);
            const order = [];
            let ended = false;
            let loopSeconds = 0;
            const seconds = advance(200, function () {
                check(s.robot.bodies.concat(s.parts.map(function (part) { return part.body; })).every(function (body) {
                    return Number.isFinite(bodyDistance(body));
                }), 'A body diverged during the Auto Demo.');
                if (s.task.busy && order[order.length - 1] !== s.programName) {
                    order.push(s.programName);
                }
                if (s.stats.loops === 1 && !loopSeconds) {
                    loopSeconds = s.physicsTicks * TIME_STEP;
                }
                ended = s.stats.loops === 1 && order.length === 7;
                return ended;
            });
            check(ended && order.join() === 'ptp,lin,forms,cycle,heavy,ptp,lin' && s.stats.failures === 0 &&
                s.stats.stages.heavy.failed && !s.stats.stages.cycle.failed && s.stats.cycles.length === P.CYCLE.count,
            'The Auto Demo did not run its stages in a loop.', [order, s.stats.failures, s.stats.stages, seconds]);
            // The second loop started with the parts back on the feeder.
            s.parts.slice(0, 6).forEach(function (part, index) {
                const error = s.placementError(part, P.pallet[index]);
                check(error.distance < 0.002 && error.angle < 0.5, 'A part of the second loop is not on the pallet.', [index, error]);
            });
            check(s.placementError(s.parts[6], P.heavy).distance < 0.003, 'The heavy part moved.');
            results.push({ test: 'Auto Demo loop', seconds: seconds, loopSeconds: loopSeconds,
                placement: largest(s.stats.placements, 'distance'), slip: s.stats.largestSlip,
                toolError: s.stats.largestToolError });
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
                const run = [s.physicsTicks, s.stats.placements.length].concat(s.robot.tool.position.asArray(),
                    s.measuredJoints());
                s.stats.placements.forEach(function (entry) { run.push(entry.distance, entry.angle); });
                s.parts.forEach(function (part) { run.push.apply(run, part.view.position.asArray()); });
                runs.push(run);
            }
            const frameError = Math.max.apply(null, runs.map(function (run) {
                return run.length === runs[0].length ? Math.max.apply(null, run.map(function (value, index) {
                    return Math.abs(value - runs[0][index]);
                })) : Infinity;
            }));
            check(frameError < 1e-6 && runs[0][1] >= 6, 'Physics depends on the render frame rate.', runs);
            results.push({ test: '30 / 60 / 144 FPS', maxDifference: frameError, placements: runs[0][1] });
        }

        // Ten simulated minutes of Auto Demo.
        {
            s.resetSimulation();
            s.setPhysicsShapes(false);
            const start = JSON.stringify(counts());
            advance(600, function (tick) {
                if (tick % 240 === 0) {
                    check(Number.isFinite(s.robot.tool.position.length()) && s.parts.every(function (part) {
                        const position = part.view.position;
                        return Number.isFinite(position.length()) && position.y > P.TABLE.height;
                    }), 'A part left the table.');
                    check(JSON.stringify(counts()) === start, 'Auto Demo leaked objects.', [start, counts()]);
                }
            });
            const stats = s.stats;
            check(stats.loops >= 6 && stats.failures === 0 && stats.placed >= 13 * stats.loops &&
                stats.placements.length === 24 && stats.largestPlacement < 0.002 && stats.largestAngle < 0.5 &&
                stats.largestSlip < 0.001 && stats.largestToolError < 0.012,
            'Auto Demo did not run for ten minutes as intended.',
            [stats.loops, stats.failures, stats.placed, stats.largestPlacement, stats.largestAngle, stats.largestSlip,
                stats.largestToolError]);
            s.updateReadouts();
            check(document.getElementById('placement-worst').textContent ===
                (stats.largestPlacement * 1000).toFixed(1) + ' mm, ' + stats.largestAngle.toFixed(1) + ' deg' &&
                document.getElementById('counts').textContent === stats.loops + ' / 0',
            'The readouts do not show the largest error.', document.getElementById('placement-worst').textContent);
            results.push({ test: 'Ten simulated minutes', loops: stats.loops, failures: stats.failures,
                placements: stats.placed, largestPlacementErrorMeters: stats.largestPlacement,
                largestAngleDegrees: stats.largestAngle, largestSlipMeters: stats.largestSlip,
                largestToolErrorMeters: stats.largestToolError });
        }

        // Twenty resets.
        {
            let state = null;
            for (let i = 0; i < 20; i++) {
                s.resetSimulation();
                advance(2);
                const now = JSON.stringify(counts().concat(s.shapeOverlays.filter(function (entry) { return entry.entity.getSceneGraph().isVisible; }).length));
                state = state || now;
                check(state === now, 'Reset leaked objects.', [i, state, now]);
            }
            s.resetSimulation();
            check(s.autoDemo && !s.paused && s.physicsTicks === 0 && s.shapesVisible && s.demoStage === -1 && !s.vacuum.on &&
                s.vacuum.pressure === 5 && s.stats.loops === 0 && s.stats.failures === 0 && s.stats.placed === 0 &&
                s.stats.placements.length === 0 &&
                s.task.state === 'IDLE' && s.parts.length === 7 && s.commandJoints().join() === s.HOME_JOINTS.join() &&
                document.getElementById('demo').checked && document.getElementById('shapes').checked &&
                document.getElementById('trail').checked && document.getElementById('reach-lines').checked &&
                !document.getElementById('vacuum').checked && document.getElementById('pressure').value === '5' &&
                document.getElementById('program').value === 'ptp' && document.getElementById('mode').value === 'PTP' &&
                document.getElementById('target-x').value === '0.50' &&
                Math.abs(s.world.gravity.y + s.GRAVITY) < 1e-5,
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
