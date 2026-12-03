// Run from the Dexterous Hand sample's browser console; no test framework or build is required.
export function runDexterousHandTests() {
    const results = [];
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
    // A fresh scene of a stage, without the Auto Demo, as the sliders say.
    function resetFor(key, settings) {
        scenario = key;
        manual = Object.assign({ force: 0, mass: 0, friction: 0 }, settings || {});
        setDemo(false);
        resetSimulation();
    }
    // The program of a stage from a fresh scene to its end.
    function run(key, settings) {
        resetFor(key, settings);
        runProgram();
        advance(120, function () { return task.done; });
        return stats.marks;
    }
    function outcome() {
        return task.state + (task.failure ? ': ' + task.failure : '');
    }
    function random(seedValue) {
        let seed = seedValue;
        return function () {
            seed = (seed * 1103515245 + 12345) % 2147483648;
            return seed / 2147483648;
        };
    }
    function counts() {
        return [scene.meshes.length, scene.materials.length, scene.transformNodes.length,
            scene.getPhysicsEngine().getBodies().length].concat(havok.HP_GetStatistics()[1]);
    }
    // The tip of a finger as its last link has it in Havok, in the frame of the palm.
    function realTip(finger) {
        const link = finger.links[2];
        const inverse = hand.palm.rotationQuaternion.conjugate();
        const tip = link.position.add(rotate(new BABYLON.Vector3(0, finger.model.lengths[2], 0), link.rotationQuaternion));
        return rotate(tip.subtract(hand.palm.position), inverse).asArray();
    }
    // How far the axis of the roller leans from x of the palm (deg).
    function lean() {
        const axis = rotate(BABYLON.Axis.Y, thingInHand().rotation);
        return Math.acos(Math.min(1, Math.abs(axis.x))) / DEG;
    }
    const mm = function (value) { return Math.round(value * 1e5) / 100; };
    const deg = function (value) { return Math.round(value / DEG * 10) / 10; };

    engine.stopRenderLoop();
    try {
        {
            resetFor('power');
            const joints = hand.fingers.reduce(function (sum, finger) { return sum + finger.joints.length; }, 0) + hand.wrist.length;
            check(hand.fingers.length === 5 && joints === 22 && hand.constraints.length === 22 && hand.bodies.length === 23,
                'The hand does not have five fingers, 22 joints and 23 bodies.', [hand.fingers.length, joints, hand.constraints.length, hand.bodies.length]);
            check(!shapesVisible && !document.getElementById('shapes').checked, 'The collision shapes are drawn at first.');
            results.push({ test: 'Hand: five fingers, 22 joints, 23 bodies', joints: joints, bodies: hand.bodies.length });
        }
        {
            // The tip from the joint angles, its Jacobian against differences, and the angles found for a tip.
            const next = random(7);
            let worstJacobian = 0;
            let worstSolve = 0;
            let solved = 0;
            let tried = 0;
            hand.fingers.forEach(function (finger) {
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
            // The hand at rest: Havok has every tip where the joint angles say.
            resetFor('pinch');
            advance(1);
            // The fingers have come to rest from the pose that the scene is made in.
            stats.fastest = 0;
            advance(0.5);
            let worst = 0;
            hand.fingers.forEach(function (finger) {
                const real = realTip(finger);
                const tip = K.tip(finger.model, finger.q);
                worst = Math.max(worst, Math.hypot(real[0] - tip[0], real[1] - tip[1], real[2] - tip[2]));
            });
            check(worst < 0.5 * U, 'A fingertip is not where the joint angles say.', mm(worst));
            check(stats.fastest < 1, 'The hand does not rest.', stats.fastest);
            results.push({ test: 'Hand at rest', tipOffMm: mm(worst), fastestRate: stats.fastest });
        }
        {
            const marks = run('power');
            check(task.state === 'DONE', 'The power grasp did not end well.', outcome());
            check(marks.held.moved < 4 * U, 'The can went far as the stand left.', mm(marks.held.moved));
            check(near(marks.turned.wrist[0], -90 * DEG, 1 * DEG), 'The wrist did not turn the can over.', deg(marks.turned.wrist[0]));
            check(marks.turned.moved < 0.5 * U && marks.back.moved < 0.5 * U, 'The can moved in the hand as the wrist turned.', [mm(marks.turned.moved), mm(marks.back.moved)]);
            results.push({ test: 'Stage 1: power grasp', seconds: task.seconds, movedAsStandLeftMm: mm(marks.held.moved), movedTurnedMm: mm(marks.turned.moved), movedBackMm: mm(marks.back.moved) });
        }
        {
            const marks = run('pinch');
            check(task.state === 'DONE', 'The pinch did not end well.', outcome());
            check(near(marks.kept.forces.index, P.grip.pinch, 0.05) && near(marks.kept.forces.thumb, P.grip.pinch, 0.15), 'The fingers do not press with the force of the pinch.', marks.kept.forces);
            check(marks.held.moved < 0.6 * U && marks.kept.moved < 0.05 * U && marks.kept.turned < 0.2, 'The cube moved between the fingertips.', [mm(marks.held.moved), mm(marks.kept.moved), marks.kept.turned]);
            results.push({ test: 'Stage 2: pinch', seconds: task.seconds, indexN: marks.kept.forces.index, thumbN: marks.kept.forces.thumb, movedAsStandLeftMm: mm(marks.held.moved), movedAfterMm: mm(marks.kept.moved) });
        }
        {
            const marks = run('tripod');
            check(task.state === 'DONE', 'The tripod grasp did not end well.', outcome());
            check(marks.kept.moved < 4 * U, 'The ball went far between the fingertips.', mm(marks.kept.moved));
            // Havok lets a ball turn slowly between single contact points: see the page of this sample.
            check(marks.kept.turned < 35, 'The ball turned far between the fingertips.', marks.kept.turned);
            results.push({ test: 'Stage 3: tripod', seconds: task.seconds, movedMm: mm(marks.kept.moved), turnedDeg: marks.kept.turned });
        }
        {
            const marks = run('limit');
            const least = leastForce();
            const lost = marks['let go'].lostForce;
            const slipped = marks['let go'].slipForce;
            check(task.state === 'DONE', 'The stage of the least force did not end well.', outcome());
            check(near(least, 0.03 * G / (2 * 0.8), 1e-9), 'The least force is not m g / (2 mu).', least);
            check(marks.held.moved < 2 * U, 'The cube went far as the stand left.', mm(marks.held.moved));
            check(lost !== null && lost > 0.5 * least && lost < 1.5 * least, 'The cube was not lost near the force that friction needs.', [lost, least]);
            check(slipped !== null && slipped >= lost && slipped < 4 * least, 'The cube began to sink far from the force that friction needs.', [slipped, least]);
            results.push({ test: 'Stage 4: least force', seconds: task.seconds, frictionNeedsN: least, beganToSinkAtN: slipped, lostAtN: lost });
        }
        {
            const marks = run('roll');
            check(task.state === 'DONE', 'The rolling did not end well.', outcome());
            const way = marks['one way'];
            const other = marks['other way'];
            check(way.spin > 35 * DEG && near(way.spin, way.expected, 6 * DEG), 'The roller did not turn as the fingers say.', [deg(way.spin), deg(way.expected)]);
            check(near(way.expected, P.rolled(0, P.rolling.sweep), 4 * DEG), 'The fingers do not say what was planned.', [deg(way.expected), deg(P.rolled(0, P.rolling.sweep))]);
            check(other.spin < -35 * DEG && near(other.spin, other.expected, 6 * DEG), 'The roller did not turn back as the fingers say.', [deg(other.spin), deg(other.expected)]);
            check(Math.abs(marks.back.spin) < 10 * DEG && marks.back.moved < 2 * U && lean() < 5, 'The roller is not as it was.', [deg(marks.back.spin), mm(marks.back.moved), lean()]);
            results.push({ test: 'Stage 5: rolling', seconds: task.seconds, oneWayDeg: deg(way.spin), fingersSayDeg: deg(way.expected), plannedDeg: deg(P.rolled(0, P.rolling.sweep)),
                otherWayDeg: deg(other.spin), backDeg: deg(marks.back.spin), movedMm: mm(marks.back.moved), leanDeg: lean() });
        }
        {
            const whole = P.wholeTurn();
            const marks = run('turn');
            check(task.state === 'DONE', 'The whole turn did not end well.', outcome());
            check(whole.grasps === 4 && near(P.rolled(-whole.sweep, whole.sweep), Math.PI / 2, 0.1 * DEG), 'A whole turn is not planned as four grasps of a quarter.', whole);
            check(near(marks.around.spin, 2 * Math.PI, 12 * DEG), 'The roller did not turn once around.', deg(marks.around.spin));
            check(stand.down === 0 && lean() < 2 && near(thing.mesh.position.y, thing.start.y, 1 * U), 'The roller does not stand on the stand at the end.', [stand.down, lean(), mm(thing.mesh.position.y - thing.start.y)]);
            results.push({ test: 'Stage 6: whole turn', seconds: task.seconds, grasps: whole.grasps, sweepDeg: deg(whole.sweep), turnedDeg: deg(marks.around.spin), fingersSayDeg: deg(marks.around.expected) });
        }
        {
            // The sliders: with a friction of 0.2 the cube of 30 g needs 0.74 N from each side.
            run('pinch', { force: 0.3, friction: 0.2 });
            const least = leastForce();
            const weak = outcome();
            check(near(least, 0.03 * G / 0.4, 1e-9) && task.state === 'FAILED' && task.failure === 'The hand has lost what it held', 'Too little force held the cube.', [least, weak]);
            const marks = run('pinch', { force: 1.5, friction: 0.2 });
            check(task.state === 'DONE' && marks.kept.moved < 0.05 * U && near(marks.kept.forces.index, 1.5, 0.05), 'Enough force did not hold the cube.', outcome());
            const heavy = run('pinch', { mass: 0.2 });
            check(task.state === 'DONE' && thing.mass === 0.2 && heavy.kept.moved < 0.05 * U, 'The pinch did not hold a cube of 200 g.', outcome());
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
            check(JSON.stringify(before) === JSON.stringify(after), 'A new scene leaves something behind.', [before, after]);
            results.push({ test: 'No leak over resets', counts: before.join(' ') });
        }
        {
            resetFor('roll', { force: 2, mass: 0.05, friction: 0.5 });
            setPhysicsShapes(true);
            const bodies = physicsViewer._numBodies;
            check(bodies === shapeBodies().length && bodies === 26, 'Not every body has its collision shape drawn.', bodies);
            check(thing.mass === 0.05 && thing.friction === 0.5 && gripForce() === 2, 'The sliders are not what the scene is made with.');
            document.getElementById('reset').click();
            check(autoDemo && !paused && physicsTicks === 0 && !shapesVisible && task.state === 'IDLE' && scenario === 'power' &&
                manual.force === 0 && manual.mass === 0 && manual.friction === 0 && runs.done === 0 && runs.failed === 0 &&
                document.getElementById('demo').checked && !document.getElementById('shapes').checked && physicsViewer._numBodies === 0 &&
                document.getElementById('scenario').value === 'power' && document.getElementById('force').disabled &&
                document.getElementById('mass').value === '150' && document.getElementById('friction').value === '0.8',
            'Reset did not restore the initial state.');
            results.push({ test: 'Physics shapes and reset', bodies: bodies });
        }
        console.table(results);
        return results;
    } finally {
        scenario = 'power';
        manual = { force: 0, mass: 0, friction: 0 };
        setDemo(true);
        resetSimulation();
        engine.runRenderLoop(function () { scene.render(); });
    }
}
