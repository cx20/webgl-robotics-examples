// Checks of the arms that give way to forces, for the Dual Arm Robot. They hold
// a physics engine to calculations by hand.
//
// s: {
//   TIME_STEP, layout, motion, yieldingLaw: DualArmLayout, CooperativeMotion and ForceYielding,
//   page: the page with task, stats, arms, objects, yielding, weighing (read when they are used),
//   resetFor(key): a fresh scene of a scenario, with the Auto Demo off,
//   run(program, inspect): runs a program (or that of the scenario) to its end,
//   advance(seconds, inspect), wrist(arm): the reading of a wrist,
//   setLag(seconds), setStiffness(value), setBarMass(kilograms), setHandPush(axis, newtons),
//   limits: what an engine needs other limits for (see LIMITS); may be left out
// }
// groups: which of 'law', 'sensor', 'push', 'inner' and 'range' to run; all of them if left out.
// How far the bar may slip in the fingers and move while it should hang still (m).
// They are those of Havok and PhysX; the fingers of another engine may hold less well.
const LIMITS = {
    // While the hands hold the bar, over a second.
    hanging: 0.0005,
    // Pushed along each axis and at one end, on 200 N/m and on 100 and 2000 N/m.
    push: 0.007,
    otherStiffness: 0.008,
    // Pushed along all axes at once.
    corner: 0.015,
    // Arm B 0.15 and 0.30 s late, and what giving way leaves of the slip at most.
    late: [0.006, 0.012],
    lateShare: 0.5
};

export function runYieldingTests(s, check, groups) {
    const results = [];
    const limits = Object.assign({}, LIMITS, s.limits);
    const L = s.layout;
    const M = s.motion;
    const F = s.yieldingLaw;
    const G = 9.81;
    const wanted = function (name) { return !groups || groups.includes(name); };
    const near = function (a, b, tolerance) { return Math.abs(a - b) <= tolerance; };
    const length = function (v) { return Math.hypot(v[0], v[1], v[2]); };
    const minus = function (a, b) { return a.map(function (v, k) { return v - b[k]; }); };
    const plus = function (a, b) { return a.map(function (v, k) { return v + b[k]; }); };
    const cross = function (a, b) {
        return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    };
    const array = function (p) { return [p.x, p.y, p.z]; };
    const turned = function (q, v) { return array(M.rotate(q, { x: v[0], y: v[1], z: v[2] })); };
    const slip = function () { return Math.max(s.page.stats.slip.A, s.page.stats.slip.B); };
    // The yaw of the bar (deg) from its rotation at a mark.
    const yaw = function (mark) {
        const q = { x: mark.barRotation[0], y: mark.barRotation[1], z: mark.barRotation[2], w: mark.barRotation[3] };
        const along = turned(q, [1, 0, 0]);
        return Math.atan2(-along[2], along[0]) * 180 / Math.PI;
    };
    // The same numbers in every run.
    let seed = 7;
    const chance = function () {
        seed = (seed * 16807) % 2147483647;
        return seed / 2147483647 * 2 - 1;
    };
    const chances = function (size) { return [chance() * size, chance() * size, chance() * size]; };

    if (wanted('law')) {
        // What two wrists feel of a bar in any pose, worked out from the
        // forces on each hand, and what the law makes of it.
        let worst = 0;
        for (let i = 0; i < 20; i++) {
            const bar = M.barPose({ x: chance() * 0.2, y: 1.2 + chance() * 0.1, z: 0.4 + chance() * 0.2,
                yaw: chance() * 0.4, pitch: chance() * 0.15 });
            const load = 2 + chance();
            const outside = chances(20);
            const moment = chances(5);
            const inner = chances(15);
            const twist = chances(3);
            const tools = [-1, 1].map(function (side) { return M.barToolPose(bar, side); });
            const grasps = tools.map(F.graspPoint);
            const line = minus(grasps[1], grasps[0]);
            const span = length(line);
            const e = line.map(function (v) { return v / span; });
            // The hands carry half of the weight each, take half of the push
            // each, turn the bar against the moment with a pair of forces
            // where they can and with their wrists about the bar, and pull
            // and twist against each other on top.
            const needed = moment.map(function (v) { return -v; });
            const pair = cross(needed, e).map(function (v) { return v / span; });
            const about = e.map(function (v) { return v * (needed[0] * e[0] + needed[1] * e[1] + needed[2] * e[2]); });
            const arms = tools.map(function (tool, index) {
                const side = index === 0 ? -1 : 1;
                const force = [0, 1, 2].map(function (k) {
                    return (k === 1 ? load * G / 2 : 0) - outside[k] / 2 + side * (pair[k] + inner[k]);
                });
                // A shear between the hands turns the bar, and their wrists
                // hold against that.
                const against = cross(line, inner).map(function (v) { return -v / 2; });
                const onBar = [0, 1, 2].map(function (k) { return about[k] / 2 + side * twist[k] + against[k]; });
                const along = turned(tool.rotation, [0, 1, 0]);
                const at = function (distance) { return along.map(function (v) { return v * distance; }); };
                // Seen from the sensor: the bar pushes back on the hand at the
                // grasp, and the hand weighs down at its centre.
                const reach = at(F.hand.sensor + L.arm.graspOffset);
                const wrist = plus(force, [0, F.hand.mass * G, 0]);
                const wristMoment = plus(plus(onBar, cross(reach, force)),
                    cross(at(F.hand.center), [0, F.hand.mass * G, 0]));
                return { force: wrist, moment: wristMoment, tool: tool, plan: tool };
            });
            const law = new F.Yielding();
            law.startWhole(load);
            law.sense(arms, s.TIME_STEP);
            worst = Math.max(worst, length(minus(law.outside.force, outside)), length(minus(law.outside.moment, moment)),
                length(minus(law.between.force, inner)), length(minus(law.between.moment, twist)));
        }
        check(worst < 1e-9, 'The readings of the wrists are not taken apart as they were put together.', worst);

        // A push on a bar that the law moves without any arm in between.
        const law = new F.Yielding({ stiffness: 200, ratio: 1 });
        const plan = [-1, 1].map(function (side) { return M.barToolPose(M.barPose(), side); });
        const same = plan.map(function (tool, index) { return length(minus(array(law.pose(plan, index).position), array(tool.position))); });
        check(Math.max.apply(null, same) < 1e-12, 'A law at rest moves the hands.', same);
        law.startWhole(3);
        const total = law.movedMass;
        const omega = Math.sqrt(200 / total);
        let off = 0;
        let acceleration = 0;
        for (let i = 1; i <= 960; i++) {
            // The wrists feel the push less what the bar and the hands take
            // to speed up.
            law.outside.force = [20 - (total - law.settings.mass) * acceleration, 0, 0];
            law.off.shift = law.shift.value.slice();
            const before = law.shift.rate[0];
            law.update(s.TIME_STEP);
            acceleration = (law.shift.rate[0] - before) / s.TIME_STEP;
            const t = i * s.TIME_STEP;
            off = Math.max(off, Math.abs(law.shift.value[0] - 0.1 * (1 - (1 + omega * t) * Math.exp(-omega * t))));
        }
        check(near(law.shift.value[0], 0.1, 1e-4) && off < 0.002, 'The law is not a mass on a spring and a damper.',
            [law.shift.value[0], off]);
        results.push({ test: 'Law of giving way', largestSensingError: worst, movedMassKilograms: total,
            offTheoryMillimeters: off * 1000 });
    }

    if (wanted('sensor')) {
        // The wrists of the physics engine as scales: empty hands, a level
        // gripper, and bars of three masses.
        s.resetFor('push');
        const mean = function (seconds) {
            const sum = { A: [0, 0, 0], B: [0, 0, 0] };
            const moments = { A: [0, 0, 0], B: [0, 0, 0] };
            let ticks = 0;
            s.advance(seconds, function () {
                for (const key of ['A', 'B']) {
                    const reading = s.wrist(s.page.arms[key]);
                    sum[key] = plus(sum[key], reading.force);
                    moments[key] = plus(moments[key], reading.moment);
                }
                ticks++;
            });
            return { A: sum.A.map(function (v) { return v / ticks; }), B: sum.B.map(function (v) { return v / ticks; }),
                momentB: moments.B.map(function (v) { return v / ticks; }) };
        };
        const empty = mean(0.5);
        const weight = F.hand.mass * G;
        check(['A', 'B'].every(function (key) { return length(minus(empty[key], [0, weight, 0])) < 0.1; }),
            'A wrist does not weigh its empty hand.', [weight, empty]);
        // The gripper of arm B is level when the handover starts, looking
        // toward -X: its weight pulls at a lever from the sensor.
        s.resetFor('handover');
        const lever = mean(0.5).momentB;
        const expectedMoment = -weight * F.hand.center;
        check(length(minus(lever, [0, 0, expectedMoment])) < 0.05, 'A wrist does not feel the lever of its level hand.',
            [lever, expectedMoment]);
        const weighed = {};
        const swing = {};
        for (const mass of [1, 3, 8]) {
            s.resetFor('push');
            s.setBarMass(mass);
            // Lifted, weighed and held, first with the hands giving way to
            // each other and then to a push too. The arms bounce a little
            // after the lift; after 4 s the bar has to hang still while the
            // control is at work.
            const program = M.programs.push();
            const whole = program.findIndex(function (step) { return step.what === 'whole'; });
            const hold = function (label) { return { op: 'wait', seconds: 5, label: label }; };
            const seen = { inner: [], whole: [] };
            const smooth = {};
            s.run(program.slice(0, whole).concat([hold('inner'), program[whole], hold('whole')]), function () {
                const task = s.page.task;
                const series = task.step && seen[task.step.label];
                if (!series) {
                    return;
                }
                // The forces without what lasts for single steps only: 0.05 s.
                const now = s.page.yielding.between.force.concat([s.page.yielding.carried[1]]);
                const label = task.step.label;
                smooth[label] = (smooth[label] || now).map(function (v, k) { return v + (now[k] - v) * s.TIME_STEP / 0.05; });
                if (task.stepSeconds > 4) {
                    series.push({ raw: now, smooth: smooth[label], bar: array(s.page.objects.bar.mesh.position),
                        atWork: s.page.yielding.inner && s.page.yielding.whole === (label === 'whole') });
                }
            });
            weighed[mass] = s.page.weighing.mass;
            check(s.page.task.state === 'DONE' && near(weighed[mass], mass, 0.02 * mass + 0.02), 'The wrists do not weigh the bar.',
                [mass, weighed[mass], s.page.task.failure]);
            const range = function (series, name) {
                return Math.max.apply(null, series[0][name].map(function (v, k) {
                    const values = series.map(function (entry) { return entry[name][k]; });
                    return Math.max.apply(null, values) - Math.min.apply(null, values);
                }));
            };
            swing[mass] = {};
            for (const label of ['inner', 'whole']) {
                // The bar is in the hands and the control is at work.
                const carried = seen[label].reduce(function (sum, entry) { return sum + entry.raw[3]; }, 0) / seen[label].length;
                check(seen[label].length > 200 && seen[label].every(function (entry) { return entry.atWork; }) &&
                    near(carried, mass * G, 0.02 * mass * G + 0.2), 'The bar does not hang in the hands that give way.',
                    [mass, label, seen[label].length, carried, s.page.task.failure]);
                swing[mass][label] = { newtons: range(seen[label], 'smooth'), singleStepNewtons: range(seen[label], 'raw'),
                    barMillimeters: range(seen[label], 'bar') * 1000 };
                check(swing[mass][label].newtons < 2.5 && swing[mass][label].barMillimeters < limits.hanging * 1000,
                    'The hands swing against each other.', [mass, label, swing[mass][label]]);
            }
        }
        results.push({ test: 'Wrists as scales', emptyHandNewtons: [weight, empty.A[1], empty.B[1]], levelHandNewtonMeters: [expectedMoment, lever[2]],
            weighedKilograms: weighed, swing: swing });
    }

    // The push program at a stiffness: how far the hands go, by their joint
    // angles, and how far the bar goes.
    function pushes(stiffness) {
        s.resetFor('push');
        s.setStiffness(stiffness);
        const curve = [];
        s.run(null, function () {
            if (s.page.task.step && s.page.task.step.label === 'down') {
                curve.push(s.page.yielding.off.shift[1]);
            }
        });
        const marks = s.page.stats.marks;
        check(s.page.task.state === 'DONE', 'The push program did not come to its end.', [stiffness, s.page.task.failure]);
        const from = marks.settled;
        const result = { slip: slip(), curve: curve, rest: 0, given: {}, bar: {}, yaw: yaw(marks['pushed at one end']) - yaw(from) };
        for (const [name, axis] of [['across', 2], ['down', 1], ['along', 0]]) {
            result.given[name] = Math.abs(marks['pushed ' + name].shift[axis]);
            result.bar[name] = Math.abs(marks['pushed ' + name].bar[axis] - from.bar[axis]);
            result.rest = Math.max(result.rest, length(minus(marks['back ' + name].bar, from.bar)));
        }
        result.turn = marks['pushed at one end'].barTurn[1];
        return result;
    }

    if (wanted('push')) {
        const push = pushes(200);
        check(Object.values(push.given).every(function (v) { return near(v, 0.1, 0.003); }),
            '20 N on 200 N/m do not move the hands by 100 mm.', push.given);
        check(Object.values(push.bar).every(function (v) { return v > 0.095 && v < 0.125; }) && push.rest < 0.004,
            'The bar does not go with the hands, or does not come back.', [push.bar, push.rest]);
        // 12 N at 0.6 m on 60 N m/rad.
        const expected = 12 * 0.6 / 60;
        check(near(push.turn, -expected, 0.1 * expected) && near(push.yaw, -expected * 180 / Math.PI, 1),
            'A push at one end does not turn the bar as far as its spring says.', [push.turn, expected, push.yaw]);
        check(push.slip < limits.push, 'The bar slips when it is pushed.', push.slip);
        // On the way: a mass on a spring with a damping ratio of 1.
        const omega = Math.sqrt(200 / s.page.yielding.movedMass);
        let off = 0;
        push.curve.forEach(function (value, i) {
            const t = i * s.TIME_STEP;
            off = Math.max(off, Math.abs(push.curve[0] - value - 0.1 * (1 - (1 + omega * t) * Math.exp(-omega * t))));
        });
        check(off < 0.002, 'The bar does not move like a mass on a spring and a damper.', off);
        results.push({ test: 'Push the bar', givenMillimeters: push.given, barMillimeters: push.bar, leftOverMillimeters: push.rest * 1000,
            turnRadians: [push.turn, -expected], yawDegrees: push.yaw, slipMillimeters: push.slip * 1000,
            offTheoryOnTheWayMillimeters: off * 1000 });
    }

    if (wanted('inner')) {
        // The same two programs with and without giving way, in the same world:
        // the scene is that of the scenario that gives way.
        const pull = {};
        for (const key of ['pull-apart', 'pull-yield']) {
            s.resetFor('pull-yield');
            s.run(M.programs[key]());
            const marks = s.page.stats.marks;
            pull[key] = { state: s.page.task.state, parted: marks.pulled.grippers - marks.lifted.grippers, slip: slip(),
                between: length(marks.pulled.between), most: s.page.stats.between };
        }
        const gives = pull['pull-yield'];
        const holds = pull['pull-apart'];
        check(gives.state === 'DONE' && Math.abs(gives.parted) < 0.004 && gives.between < 1.5 && gives.slip < 0.008 &&
            gives.slip < holds.slip / 2.5 && gives.most < holds.most && holds.parted > 0.015,
        'The hands do not give way to their own pull.', pull);
        const late = {};
        const stiff = {};
        const millimeters = function (slips) {
            return Object.fromEntries(Object.entries(slips).map(function (entry) { return [entry[0], entry[1] * 1000]; }));
        };
        for (const lag of [0.15, 0.3, 0.45]) {
            s.resetFor('late-yield');
            s.setLag(lag);
            s.run();
            late[lag] = slip();
            check(s.page.task.state === 'DONE', 'A late arm that gives way did not come to its end.', [lag, s.page.task.failure]);
            s.resetFor('late-yield');
            s.setLag(lag);
            s.run(M.programs.carry());
            stiff[lag] = slip();
        }
        check(late[0.15] < limits.late[0] && late[0.3] < limits.late[1] &&
            [0.15, 0.3, 0.45].every(function (lag) { return late[lag] < stiff[lag] * limits.lateShare; }),
            'The bar slips although the hands give way to each other.', [late, stiff]);
        results.push({ test: 'Giving way to each other', pulledApart: pull, slipOfALateArmMillimeters: millimeters(late),
            withoutGivingWayMillimeters: millimeters(stiff) });
    }

    if (wanted('range')) {
        // Softer and stiffer, and the pushes of the sliders at their limits.
        const given = {};
        for (const stiffness of [100, 2000]) {
            const result = pushes(stiffness);
            given[stiffness] = result.given.down;
            check(near(given[stiffness], 20 / stiffness, 0.04 * 20 / stiffness + 0.0005) && result.slip < limits.otherStiffness,
                'The bar does not give way as far as its spring says.', [stiffness, result.given, result.slip]);
        }
        const corners = [];
        for (const force of [[20, 20, 20], [-20, -20, -20], [20, -20, -20], [-20, 20, 20]]) {
            s.resetFor('hand');
            s.setStiffness(100);
            force.forEach(function (value, axis) { s.setHandPush(axis, value); });
            const program = M.programs.hand();
            // Long enough to come to rest, and then nobody pushes.
            program.forEach(function (step) {
                if (step.seconds === 60) {
                    step.seconds = 6;
                }
            });
            s.page.task.run(program);
            s.advance(60, function () {
                const task = s.page.task;
                if (task.step && task.step.seconds === 6 && task.stepSeconds > 5.9) {
                    corners.push(s.page.yielding.off.shift.slice());
                    [0, 1, 2].forEach(function (axis) { s.setHandPush(axis, 0); });
                    return true;
                }
                return task.done;
            });
            s.advance(60, function () { return s.page.task.done; });
            check(s.page.task.state === 'DONE' && slip() < limits.corner, 'The arms do not stand the pushes of the sliders.',
                [force, s.page.task.failure, slip()]);
        }
        results.push({ test: 'Soft, stiff and by hand', givenMillimeters: Object.fromEntries(
            Object.entries(given).map(function (entry) { return [entry[0], entry[1] * 1000]; })), corners: corners });
    }
    return results;
}
