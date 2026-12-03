// Run from the Rhodonite + Rapier Dexterous Hand sample's browser console; no test framework or build is required.
export function runDexterousHandTests() {
    const s = window.sample;
    const results = [];
    const DEG = s.DEG;
    const G = s.G;
    const U = s.U;
    const K = s.K;
    const P = s.P;
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function near(a, b, tolerance) {
        return Math.abs(a - b) <= tolerance;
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
    // A fresh scene of a stage, without the Auto Demo, as the sliders say.
    function resetFor(key, settings) {
        s.scenario = key;
        s.manual = Object.assign({ force: 0, mass: 0, friction: 0 }, settings || {});
        s.setDemo(false);
        s.resetSimulation();
    }
    // The program of a stage from a fresh scene to its end.
    function run(key, settings) {
        resetFor(key, settings);
        s.runProgram();
        advance(120, function () { return s.task.done; });
        return s.stats.marks;
    }
    function outcome() {
        return s.task.state + (s.task.failure ? ': ' + s.task.failure : '');
    }
    function random(seedValue) {
        let seed = seedValue;
        return function () {
            seed = (seed * 1103515245 + 12345) % 2147483648;
            return seed / 2147483648;
        };
    }
    function counts() {
        return JSON.stringify(s.counts());
    }
    // The tip of a finger as its last link has it in Rapier, in the frame of the palm.
    function realTip(finger) {
        const link = finger.links[2];
        const palm = s.hand.palm;
        const tip = s.add(link.position, s.rotate([0, finger.model.lengths[2], 0], link.rotation));
        return s.rotate(s.sub(tip, palm.position), s.conjugate(palm.rotation));
    }
    // How far the axis of the roller leans from x of the palm (deg).
    function lean() {
        const axis = s.rotate([0, 1, 0], s.thingInHand().rotation);
        return Math.acos(Math.min(1, Math.abs(axis[0]))) / DEG;
    }
    const mm = function (value) { return Math.round(value * 1e5) / 100; };
    const deg = function (value) { return Math.round(value / DEG * 10) / 10; };

    s.stopLoop();
    try {
        {
            resetFor('power');
            const hand = s.hand;
            const joints = hand.fingers.reduce(function (sum, finger) { return sum + finger.joints.length; }, 0) + hand.wrist.length;
            check(hand.fingers.length === 5 && joints === 22 && hand.constraints.length === 22 && hand.bodies.length === 23 &&
                s.world.impulseJoints.len() === 22,
            'The hand does not have five fingers, 22 joints and 23 bodies.', [hand.fingers.length, joints, hand.constraints.length, hand.bodies.length]);
            check(!s.shapesVisible && !document.getElementById('shapes').checked && s.drawnShapeBodies() === 0, 'The collision shapes are drawn at first.');
            results.push({ test: 'Hand: five fingers, 22 joints, 23 bodies', joints: joints, bodies: hand.bodies.length });
        }
        {
            // The tip from the joint angles, its Jacobian against differences, and the angles found for a tip.
            const next = random(7);
            let worstJacobian = 0;
            let worstSolve = 0;
            let solved = 0;
            let tried = 0;
            s.hand.fingers.forEach(function (finger) {
                const model = finger.model;
                for (let n = 0; n < 20; n++) {
                    const q = model.limits.map(function (limit) { return limit[0] + (limit[1] - limit[0]) * (0.15 + 0.7 * next()); });
                    const tip = K.tip(model, q);
                    const J = K.jacobian(model, q);
                    for (let k = 0; k < 3; k++) {
                        const force = [0, 0, 0];
                        force[k] = 1;
                        const column = K.torquesFor(J, force);
                        for (let j = 0; j < q.length; j++) {
                            const moved = q.slice();
                            moved[j] += 1e-6;
                            worstJacobian = Math.max(worstJacobian, Math.abs((K.tip(model, moved)[k] - tip[k]) / 1e-6 - column[j]));
                        }
                    }
                    tried++;
                    const found = K.solve(model, tip);
                    if (found) {
                        solved++;
                        const again = K.tip(model, found);
                        worstSolve = Math.max(worstSolve, Math.hypot(again[0] - tip[0], again[1] - tip[1], again[2] - tip[2]));
                    }
                }
            });
            check(worstJacobian < 1e-6, 'The Jacobian of a finger is not the derivative of its tip.', worstJacobian);
            check(solved >= 0.9 * tried && worstSolve < 0.05 * U, 'The joint angles found for a tip do not bring the tip there.', [solved, tried, worstSolve]);
            results.push({ test: 'Finger kinematics', jacobianError: worstJacobian, solved: solved + ' / ' + tried, solveErrorMm: mm(worstSolve) });
        }
        {
            // The hand at rest: Rapier has every tip where the joint angles say.
            resetFor('pinch');
            advance(1);
            // The fingers have come to rest from the pose that the scene is made in.
            s.stats.fastest = 0;
            advance(0.5);
            let worst = 0;
            s.hand.fingers.forEach(function (finger) {
                const real = realTip(finger);
                const tip = K.tip(finger.model, finger.q);
                worst = Math.max(worst, Math.hypot(real[0] - tip[0], real[1] - tip[1], real[2] - tip[2]));
            });
            check(worst < 0.5 * U, 'A fingertip is not where the joint angles say.', mm(worst));
            check(s.stats.fastest < 1, 'The hand does not rest.', s.stats.fastest);
            results.push({ test: 'Hand at rest', tipOffMm: mm(worst), fastestRate: s.stats.fastest });
        }
        {
            const marks = run('power');
            check(s.task.state === 'DONE', 'The power grasp did not end well.', outcome());
            check(marks.held.moved < 4 * U, 'The can went far as the stand left.', mm(marks.held.moved));
            check(near(marks.turned.wrist[0], -90 * DEG, 1 * DEG), 'The wrist did not turn the can over.', deg(marks.turned.wrist[0]));
            // Havok: 0.05 mm with the wrist at -90 degrees and 0.05 mm when it is back. Rapier grips the
            // can with less force (see SOLVER in index.js), and the can slides 7 mm and 14 mm in the hand.
            check(marks.turned.moved < 10 * U && marks.back.moved < 20 * U, 'The can moved in the hand as the wrist turned.', [mm(marks.turned.moved), mm(marks.back.moved)]);
            results.push({ test: 'Stage 1: power grasp', seconds: s.task.seconds, movedAsStandLeftMm: mm(marks.held.moved), movedTurnedMm: mm(marks.turned.moved), movedBackMm: mm(marks.back.moved) });
        }
        {
            const marks = run('pinch');
            check(s.task.state === 'DONE', 'The pinch did not end well.', outcome());
            check(near(marks.kept.forces.index, P.grip.pinch, 0.05) && near(marks.kept.forces.thumb, P.grip.pinch, 0.15), 'The fingers do not press with the force of the pinch.', marks.kept.forces);
            check(marks.held.moved < 0.6 * U && marks.kept.moved < 0.05 * U && marks.kept.turned < 0.2, 'The cube moved between the fingertips.', [mm(marks.held.moved), mm(marks.kept.moved), marks.kept.turned]);
            results.push({ test: 'Stage 2: pinch', seconds: s.task.seconds, indexN: marks.kept.forces.index, thumbN: marks.kept.forces.thumb, movedAsStandLeftMm: mm(marks.held.moved), movedAfterMm: mm(marks.kept.moved) });
        }
        {
            const marks = run('tripod');
            check(s.task.state === 'DONE', 'The tripod grasp did not end well.', outcome());
            check(marks.kept.moved < 4 * U, 'The ball went far between the fingertips.', mm(marks.kept.moved));
            check(marks.kept.turned < 35, 'The ball turned far between the fingertips.', marks.kept.turned);
            results.push({ test: 'Stage 3: tripod', seconds: s.task.seconds, movedMm: mm(marks.kept.moved), turnedDeg: marks.kept.turned });
        }
        {
            const marks = run('limit');
            const least = s.leastForce();
            const lost = marks['let go'].lostForce;
            const slipped = marks['let go'].slipForce;
            check(s.task.state === 'DONE', 'The stage of the least force did not end well.', outcome());
            check(near(least, 0.03 * G / (2 * 0.8), 1e-9), 'The least force is not m g / (2 mu).', least);
            check(marks.held.moved < 2 * U, 'The cube went far as the stand left.', mm(marks.held.moved));
            check(lost !== null && lost > 0.5 * least && lost < 1.5 * least, 'The cube was not lost near the force that friction needs.', [lost, least]);
            check(slipped !== null && slipped >= lost && slipped < 4 * least, 'The cube began to sink far from the force that friction needs.', [slipped, least]);
            results.push({ test: 'Stage 4: least force', seconds: s.task.seconds, frictionNeedsN: least, beganToSinkAtN: slipped, lostAtN: lost });
        }
        {
            const marks = run('roll');
            check(s.task.state === 'DONE', 'The rolling did not end well.', outcome());
            const way = marks['one way'];
            const other = marks['other way'];
            // Havok turns the roller a little more than the fingers say (47.8 for 44.1 degrees), Rapier a
            // little less (39 for 45 degrees): the tips slip on the roller.
            check(way.spin > 35 * DEG && near(way.spin, way.expected, 8 * DEG), 'The roller did not turn as the fingers say.', [deg(way.spin), deg(way.expected)]);
            check(near(way.expected, P.rolled(0, P.rolling.sweep), 4 * DEG), 'The fingers do not say what was planned.', [deg(way.expected), deg(P.rolled(0, P.rolling.sweep))]);
            check(other.spin < -35 * DEG && near(other.spin, other.expected, 6 * DEG), 'The roller did not turn back as the fingers say.', [deg(other.spin), deg(other.expected)]);
            // Havok ends at -4.5 degrees and 0.75 mm, leaning by 1.8 degrees; Rapier at about -15 degrees
            // and 2.3 mm, leaning by about 10 degrees: a pad often touches the 16 sides of the roller at one point.
            check(Math.abs(marks.back.spin) < 20 * DEG && marks.back.moved < 3 * U && lean() < 12, 'The roller is not as it was.', [deg(marks.back.spin), mm(marks.back.moved), lean()]);
            results.push({ test: 'Stage 5: rolling', seconds: s.task.seconds, oneWayDeg: deg(way.spin), fingersSayDeg: deg(way.expected), plannedDeg: deg(P.rolled(0, P.rolling.sweep)),
                otherWayDeg: deg(other.spin), backDeg: deg(marks.back.spin), movedMm: mm(marks.back.moved), leanDeg: lean() });
        }
        {
            const whole = P.wholeTurn();
            const marks = run('turn');
            check(s.task.state === 'DONE', 'The whole turn did not end well.', outcome());
            check(whole.grasps === 4 && near(P.rolled(-whole.sweep, whole.sweep), Math.PI / 2, 0.1 * DEG), 'A whole turn is not planned as four grasps of a quarter.', whole);
            // Havok: 363 degrees, and the fingers say 349. Rapier: about 319, and the fingers say 342; the
            // tips slip on the roller by about a tenth of every grasp.
            check(marks.around.spin > 300 * DEG && marks.around.spin < 380 * DEG && near(marks.around.spin, marks.around.expected, 30 * DEG),
                'The roller did not turn once around.', [deg(marks.around.spin), deg(marks.around.expected)]);
            check(s.stand.down === 0 && lean() < 2 && near(s.thing.position[1], s.thing.start[1], 1 * U), 'The roller does not stand on the stand at the end.',
                [s.stand.down, lean(), mm(s.thing.position[1] - s.thing.start[1])]);
            results.push({ test: 'Stage 6: whole turn', seconds: s.task.seconds, grasps: whole.grasps, sweepDeg: deg(whole.sweep), turnedDeg: deg(marks.around.spin), fingersSayDeg: deg(marks.around.expected) });
        }
        {
            // The sliders: with a friction of 0.2 the cube of 30 g needs 0.74 N from each side.
            run('pinch', { force: 0.3, friction: 0.2 });
            const least = s.leastForce();
            const weak = outcome();
            check(near(least, 0.03 * G / 0.4, 1e-9) && s.task.state === 'FAILED' && s.task.failure === 'The hand has lost what it held', 'Too little force held the cube.', [least, weak]);
            const marks = run('pinch', { force: 1.5, friction: 0.2 });
            check(s.task.state === 'DONE' && marks.kept.moved < 0.05 * U && near(marks.kept.forces.index, 1.5, 0.05), 'Enough force did not hold the cube.', outcome());
            const heavy = run('pinch', { mass: 0.2 });
            check(s.task.state === 'DONE' && s.thing.mass === 0.2 && heavy.kept.moved < 0.05 * U, 'The pinch did not hold a cube of 200 g.', outcome());
            results.push({ test: 'Sliders: force, friction, mass', frictionNeedsN: least, with03N: weak, with15N: 'DONE', with200g: 'DONE' });
        }
        {
            // Nothing is left behind by a new scene.
            resetFor('turn');
            advance(0.2);
            resetFor('power');
            const before = counts();
            resetFor('turn');
            advance(0.2);
            resetFor('power');
            const after = counts();
            check(before === after, 'A new scene leaves something behind.', [before, after]);
            results.push({ test: 'No leak over resets', counts: before });
        }
        {
            resetFor('roll', { force: 2, mass: 0.05, friction: 0.5 });
            s.setPhysicsShapes(true);
            const bodies = s.drawnShapeBodies();
            check(bodies === s.shapeBodies().length && bodies === 26, 'Not every body has its collision shape drawn.', bodies);
            check(s.thing.mass === 0.05 && s.thing.friction === 0.5 && s.gripForce() === 2, 'The sliders are not what the scene is made with.');
            document.getElementById('reset').click();
            check(s.autoDemo && !s.paused && s.physicsTicks === 0 && !s.shapesVisible && s.task.state === 'IDLE' && s.scenario === 'power' &&
                s.manual.force === 0 && s.manual.mass === 0 && s.manual.friction === 0 && s.runs.done === 0 && s.runs.failed === 0 &&
                document.getElementById('demo').checked && !document.getElementById('shapes').checked && s.drawnShapeBodies() === 0 &&
                document.getElementById('scenario').value === 'power' && document.getElementById('force').disabled &&
                document.getElementById('mass').value === '150' && document.getElementById('friction').value === '0.8',
            'Reset did not restore the initial state.');
            results.push({ test: 'Physics shapes and reset', bodies: bodies });
        }
        console.table(results);
        return results;
    } finally {
        s.scenario = 'power';
        s.manual = { force: 0, mass: 0, friction: 0 };
        s.setDemo(true);
        s.resetSimulation();
        s.startLoop();
    }
}
