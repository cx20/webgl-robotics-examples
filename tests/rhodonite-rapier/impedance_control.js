// Run from the Rhodonite + Rapier Impedance Control sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page. Positions, forces and
// offsets are compared in the frame of the Babylon.js sample, as arrays.
export function runImpedanceControlTests() {
    const s = window.sample;
    const results = [];
    const A = ArmModel;
    const D = ArmDynamics;
    const C = ImpedanceController;
    const P = s.P;
    const RAPIER = s.RAPIER;
    const DEG = s.DEG;
    const TIME_STEP = s.TIME_STEP;
    const ARROW = s.ARROW;
    const COIL = s.COIL;
    const GAUGE = s.GAUGE;
    const SCENARIOS = s.SCENARIOS;
    const TORQUE_LIMITS = s.TORQUE_LIMITS;
    const home = A.down(P.home[0], P.home[1], P.home[2]);
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function near(a, b, tolerance) {
        return Math.abs(a - b) <= tolerance;
    }
    function distance(a, b) {
        return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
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
    // A fresh world of a scenario, without the Auto Demo and with nothing drawn of the shapes.
    function resetFor(key) {
        s.scenario = key;
        s.setDemo(false);
        s.resetSimulation();
        s.setPhysicsShapes(false);
    }
    // The program of a scenario, from a fresh world to its end.
    function runStage(key, inspect) {
        resetFor(key);
        s.runProgram();
        advance(60, function () {
            if (inspect && s.control1) {
                inspect();
            }
            return s.task.done;
        });
        return s.stats.marks;
    }
    function runSteps(program) {
        resetFor('float');
        s.stats = s.freshStats();
        s.task.run(program);
        advance(60, function () { return s.task.done; });
        return s.stats.marks;
    }
    // Nothing but the torques against gravity.
    function noSpring() {
        s.gains.stiffness = 0;
        s.gains.damping = [0, 0, 0];
        s.gains.turn = { axial: { stiffness: 0, damping: 0 }, cross: { stiffness: 0, damping: 0 } };
    }
    function random(seedValue) {
        let seed = seedValue;
        return function () {
            seed = (seed * 1103515245 + 12345) % 2147483648;
            return seed / 2147483648;
        };
    }
    function randomAngles(next) {
        return A.joints.map(function (joint) { return joint.min + (joint.max - joint.min) * next(); });
    }
    function dot(a, b) {
        return a.reduce(function (sum, value, i) { return sum + value * b[i]; }, 0);
    }
    // A torque on one joint that would turn the arm, as rigid bodies, by 0.1 rad in a second. Returns
    // the share of that angle by which the joint has turned, and how fast the joint turned in the
    // first step, as a share of how fast the rigid arm would.
    function turnedShare(index) {
        noSpring();
        advance(20 * TIME_STEP);
        const before = s.measuredAngles();
        const unit = [0, 0, 0, 0, 0, 0];
        unit[index] = 1;
        const mobility = D.solve(D.massMatrix(before), unit)[index];
        const torque = 0.2 / mobility;
        const joint = s.arm.joints[index];
        s.hooks.push(function () { s.addJointTorque(joint, torque); });
        advance(TIME_STEP);
        const first = (s.measuredAngles()[index] - before[index]) * DEG / TIME_STEP / (torque * mobility * TIME_STEP);
        advance(1 - TIME_STEP);
        return { share: (s.measuredAngles()[index] - before[index]) * DEG / 0.1, first: first };
    }
    // A box of 2 kg that hangs on a hinge 0.3 m above its centre and is set swinging at `rate`
    // (rad/s), in the world of the sample. Returns its greatest angle (rad), that angle over the last
    // 2 s and its period (s) over `seconds`. The hinge is a revolute joint of Rapier about Z.
    function pendulum(rate, seconds) {
        const world = s.world;
        const anchor = world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(4, 3.3, -3));
        const box = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(4, 3, -3)
            .setCanSleep(false).setLinearDamping(0).setAngularDamping(0));
        world.createCollider(RAPIER.ColliderDesc.cuboid(0.1, 0.3, 0.1).setDensity(2 / 0.024).setCollisionGroups(0), box);
        const hinge = world.createImpulseJoint(RAPIER.JointData.revolute({ x: 0, y: 0, z: 0 }, { x: 0, y: 0.3, z: 0 },
            { x: 0, y: 0, z: 1 }), anchor, box, true);
        const angle = function () {
            const q = box.rotation();
            return 2 * Math.atan2(q.z, q.w);
        };
        advance(0.5);
        const rest = angle();
        box.setAngvel({ x: 0, y: 0, z: rate }, true);
        box.setLinvel({ x: rate * 0.3, y: 0, z: 0 }, true);
        let greatest = 0;
        let last = 0;
        let late = 0;
        const crossings = [];
        advance(seconds, function (tick) {
            const now = angle() - rest;
            greatest = Math.max(greatest, Math.abs(now));
            if (tick * TIME_STEP > seconds - 2) {
                late = Math.max(late, Math.abs(now));
            }
            if (last <= 0 && now > 0 && tick > 0) {
                crossings.push((tick + 1) * TIME_STEP);
            }
            last = now;
        });
        world.removeImpulseJoint(hinge, true);
        world.removeRigidBody(box);
        world.removeRigidBody(anchor);
        return {
            greatest: greatest, late: late,
            period: crossings.length > 1 ? (crossings[crossings.length - 1] - crossings[0]) / (crossings.length - 1) : 0
        };
    }
    // A mass on a spring and a damper that is let go at 1: where it is after `t` seconds.
    function released(stiffness, ratio, mass, t) {
        const w = Math.sqrt(stiffness / mass);
        if (Math.abs(ratio - 1) < 1e-9) {
            return (1 + w * t) * Math.exp(-w * t);
        }
        const wd = w * Math.sqrt(1 - ratio * ratio);
        return Math.exp(-ratio * w * t) * (Math.cos(wd * t) + ratio * w / wd * Math.sin(wd * t));
    }
    // The tool is pushed with 20 N along an axis and let go. Returns how far it was held (m), the
    // greatest difference of its way back from that of a mass on a spring, as a share of that
    // distance, and how far it swung past its target.
    function letGo(stiffness, ratio, axis) {
        resetFor('float');
        s.setStiffness(stiffness, ratio);
        advance(0.5);
        s.manual.push[axis] = 20;
        advance(2.5);
        const held = s.control1.offset[axis];
        s.manual.push[axis] = 0;
        let worst = 0;
        let past = 0;
        advance(1.5, function (tick) {
            const share = s.control1.offset[axis] / held;
            worst = Math.max(worst, Math.abs(share - released(stiffness, ratio, P.toolMass[axis], (tick + 1) * TIME_STEP)));
            past = Math.max(past, -share);
        });
        return { held: held, worst: worst, past: past, saturated: s.stats.saturated };
    }

    s.stopLoop();
    try {
        // The model: the torques against gravity are the slope of the potential energy, the Jacobian
        // is the slope of the tool point, and the mass matrix is symmetric.
        {
            const next = random(5);
            let worstGravity = 0;
            let worstJacobian = 0;
            let worstSymmetry = 0;
            let worstInertia = 0;
            const h = 0.001;
            for (let n = 0; n < 50; n++) {
                const q = randomAngles(next);
                const g = D.gravity(q);
                const J = D.jacobian(q);
                const M = D.massMatrix(q);
                for (let i = 0; i < 6; i++) {
                    const a = q.slice();
                    const b = q.slice();
                    a[i] += h;
                    b[i] -= h;
                    worstGravity = Math.max(worstGravity, Math.abs(g[i] - (D.potential(a) - D.potential(b)) / (2 * h * DEG)));
                    const ta = A.forward(a).tool;
                    const tb = A.forward(b).tool;
                    for (let k = 0; k < 3; k++) {
                        worstJacobian = Math.max(worstJacobian, Math.abs(J[k][i] - (ta[k] - tb[k]) / (2 * h * DEG)));
                    }
                    for (let j = 0; j < 6; j++) {
                        worstSymmetry = Math.max(worstSymmetry, Math.abs(M[i][j] - M[j][i]));
                    }
                    check(M[i][i] > 0, 'The mass matrix has a diagonal entry that is not positive.', [q, i]);
                }
            }
            // The inertia of the tool times J M^-1 J^T is 1.
            const J = D.jacobian(home);
            const M = D.massMatrix(home);
            const inertia = D.toolInertia(home);
            const columns = J.map(function (row) { return D.solve(M, row); });
            for (let r = 0; r < 6; r++) {
                for (let c = 0; c < 6; c++) {
                    let sum = 0;
                    for (let k = 0; k < 6; k++) {
                        sum += inertia[r][k] * dot(J[k], columns[c]);
                    }
                    worstInertia = Math.max(worstInertia, Math.abs(sum - (r === c ? 1 : 0)));
                }
            }
            const gravity = D.gravity(home);
            check(worstGravity < 1e-6 && worstJacobian < 1e-6 && worstSymmetry < 1e-9 && worstInertia < 1e-9,
                'The dynamics of the arm model are not consistent.', [worstGravity, worstJacobian, worstSymmetry, worstInertia]);
            check(near(P.toolMass[0], 5.32, 0.02) && near(P.toolMass[1], 3.17, 0.02) && near(P.toolMass[2], 3.21, 0.02) &&
                near(gravity[1], -39.93, 0.05) && near(gravity[2], -44.08, 0.05) && Math.abs(gravity[0]) < 1e-9,
            'The masses of the tool or the torques against gravity at home are not as documented.', [P.toolMass, gravity]);
            results.push({ test: 'Arm dynamics', gravityError: worstGravity, jacobianError: worstJacobian,
                toolMass: P.toolMass, gravityAtHome: gravity });
        }

        // The controller: the force of the spring and the damper, the torque against a turn about
        // the axis of the tool and across it, and the joint torques that do the work of that force.
        {
            const I = [1, 0, 0, 0, 1, 0, 0, 0, 1];
            const g = { stiffness: 1000, damping: [50, 60, 70], turn: { axial: { stiffness: 20, damping: 2 }, cross: { stiffness: 300, damping: 30 } } };
            const pushed = C.wrench({ position: [0, 0, 0], rotation: I, velocity: [0.1, 0.2, 0.3], angular: [0, 1, 2] },
                { position: [0.01, 0, -0.02], rotation: I, velocity: [0, 0, 0] }, g);
            check(near(pushed[0], 10 - 5, 1e-9) && near(pushed[1], -12, 1e-9) && near(pushed[2], -20 - 21, 1e-9) &&
                near(pushed[3], 0, 1e-9) && near(pushed[4], -2, 1e-9) && near(pushed[5], -60, 1e-9),
            'The force of the spring and the damper is wrong.', pushed);
            const still = { position: [0, 0, 0], rotation: I, velocity: [0, 0, 0], angular: [0, 0, 0] };
            const about = C.wrench(still, { position: [0, 0, 0], rotation: A.turn('y', 20) }, g);
            const across = C.wrench(still, { position: [0, 0, 0], rotation: A.turn('z', 10) }, g);
            check(near(about[4], 20 * 20 * DEG, 1e-9) && near(about[3], 0, 1e-9) && near(about[5], 0, 1e-9) &&
                near(across[5], 300 * 10 * DEG, 1e-9) && near(across[4], 0, 1e-9),
            'The torque against a turn of the tool is wrong.', [about, across]);
            const back = C.turn(A.turn('z', 10), A.turn('z', -25));
            check(near(back[2], -35 * DEG, 1e-9) && near(C.damping(800, 1, 5), 2 * Math.sqrt(4000), 1e-9),
                'The turn between two rotations or the damping of a ratio is wrong.', back);
            // The joint torques do the work of the force: torques * rates = force * speed of the tool.
            const next = random(9);
            let worstWork = 0;
            let worstSpeed = 0;
            for (let n = 0; n < 50; n++) {
                const q = randomAngles(next);
                const force = [0, 0, 0, 0, 0, 0].map(function () { return next() * 20 - 10; });
                const rates = [0, 0, 0, 0, 0, 0].map(function () { return next() - 0.5; });
                const result = C.torques(q, force, [1e9, 1e9, 1e9, 1e9, 1e9, 1e9], false);
                const state = C.toolState(q, rates);
                worstWork = Math.max(worstWork, Math.abs(dot(result.torques, rates) -
                    dot(force, state.velocity.concat(state.angular))));
                const h = 1e-4;
                const a = A.forward(q.map(function (value, i) { return value + rates[i] * h / DEG; })).tool;
                const b = A.forward(q.map(function (value, i) { return value - rates[i] * h / DEG; })).tool;
                for (let k = 0; k < 3; k++) {
                    worstSpeed = Math.max(worstSpeed, Math.abs(state.velocity[k] - (a[k] - b[k]) / (2 * h)));
                }
            }
            const limited = C.torques(home, [0, 5000, 0, 0, 0, 0], TORQUE_LIMITS);
            check(worstWork < 1e-9 && worstSpeed < 1e-6 && limited.saturated &&
                limited.torques.every(function (torque, i) { return Math.abs(torque) <= TORQUE_LIMITS[i]; }) &&
                !C.torques(home, [0, 0, 0, 0, 0, 0], TORQUE_LIMITS).saturated,
            'The joint torques of a force on the tool are wrong.', [worstWork, worstSpeed, limited]);
            results.push({ test: 'Impedance controller', workError: worstWork, speedError: worstSpeed });
        }

        // The arm of Rapier is the arm of the model, and its motors are switched off.
        {
            resetFor('float');
            const boxes = A.boxes(home);
            let worst = 0;
            s.arm.bodies.forEach(function (body, index) {
                worst = Math.max(worst, distance(s.fromEngine(body.body.translation()), boxes[index].center));
            });
            const angles = s.measuredAngles();
            const angleError = Math.max.apply(null, angles.map(function (angle, i) { return Math.abs(angle - home[i]); }));
            const tool = A.forward(home).tool;
            check(worst < 1e-6 && angleError < 1e-4 && distance(s.physicalTool(), tool) < 1e-6 &&
                near(tool[0], P.home[0], 1e-6) && near(tool[1], P.home[1], 1e-6) && s.arm.bodies.length === 11 &&
                near(TIME_STEP, 1 / 960, 1e-12) && near(s.world.timestep, TIME_STEP, 1e-9) && s.mode === 'impedance' &&
                near(s.world.gravity.y, -D.G, 1e-6) &&
                s.arm.joints.every(function (joint) { return joint.motorTorque === 0; }),
            'The arm of Rapier does not start as the model has it.', [worst, angleError, tool]);
            results.push({ test: 'Arm in Rapier', bodies: s.arm.bodies.length, stepsPerSecond: 1 / TIME_STEP,
                gravity: s.world.gravity.y });
        }

        // A slow body in a joint moves as it should with the gravity of the world: a pendulum swings
        // with its period and keeps its swing, but for 1 % in 4 s with the 16 passes of the solver
        // of this sample. (The Babylon.js sample has to weaken the gravity of the Havok world for
        // this; Rapier does not need it.)
        {
            const natural = Math.sqrt(D.G * 0.3 / ((0.2 * 0.2 + 0.6 * 0.6) / 12 + 0.09));
            resetFor('float');
            const free = pendulum(0.1, 6);
            check(near(free.greatest, 0.1 / natural, 0.01 * 0.1 / natural) && near(free.period, 2 * Math.PI / natural, 0.002) &&
                free.late > 0.98 * free.greatest,
            'A pendulum does not swing as it should in the world of this sample.', [free, 0.1 / natural, 2 * Math.PI / natural]);
            results.push({ test: 'Slow bodies in joints',
                thisSample: { pendulumAngle: free.greatest, pendulumAngleAfter4s: free.late, period: free.period },
                theory: { pendulumAngle: 0.1 / natural, period: 2 * Math.PI / natural } });
        }

        // The torques are what turns the arm: a torque on a joint turns it as it turns rigid bodies.
        {
            const shares = [];
            const first = [];
            for (let index = 0; index < 6; index++) {
                resetFor('float');
                const turned = turnedShare(index);
                shares.push(turned.share);
                first.push(turned.first);
            }
            check(shares.every(function (share) { return near(share, 1, 0.02); }),
                'A torque does not turn its joint as the mass matrix says.', shares);
            results.push({ test: 'Torque on a joint', turnedShareOfRigid: shares, firstStepShareOfRigid: first });
        }

        // Gravity is held by the torques of the model alone: with no spring and no damper the arm
        // hardly moves in a second.
        {
            resetFor('float');
            noSpring();
            advance(20 * TIME_STEP);
            const before = s.measuredAngles();
            const start = s.physicalTool();
            advance(1);
            const turned = s.measuredAngles().map(function (angle, i) { return (angle - before[i]) * DEG; });
            // The torques that this motion takes: M * 2 * angle / t^2.
            const M = D.massMatrix(before);
            const left = M.map(function (row) { return 2 * dot(row, turned); });
            const drift = distance(s.physicalTool(), start);
            const held = s.control1.gravity;
            check(drift < 0.001 && Math.max.apply(null, left.map(Math.abs)) < 0.02 && near(held[2], -44.08, 0.1) &&
                s.arm.joints.every(function (joint, i) { return near(joint.torque, held[i], 1e-9); }),
            'The torques of the model do not hold the arm against gravity.', [drift, left, held]);
            results.push({ test: 'Gravity held', toolDriftMeters: drift, torqueLeftOver: left, torqueHeld: held });
        }

        // The plate weighs what presses on it.
        {
            resetFor('float');
            advance(0.5);
            const empty = s.plate.force;
            s.hooks.push(function () {
                s.plate.body.addForce({ x: 0, y: -30, z: 0 }, true);
            });
            advance(1.5);
            const sunk = P.plate.center[1] - s.plate.body.translation().y - P.plate.mass * D.G / P.plate.stiffness;
            check(Math.abs(empty) < 0.01 && near(s.plate.force, 30, 0.05) && near(sunk, 30 / P.plate.stiffness, 2e-6),
                'The plate does not weigh a force of 30 N.', [empty, s.plate.force, sunk]);
            results.push({ test: 'Plate', emptyNewtons: empty, thirtyNewtons: s.plate.force, sunkMeters: sunk });
        }

        // Stage 1, float: the tool goes at push / damping, and stays where it is left.
        {
            let off = 0;
            const marks = runStage('float', function () {
                off = Math.max(off, Math.abs(s.control1.offset[2]));
            });
            const moved = marks.left.tool[0] - marks.still.tool[0];
            check(s.task.state === 'DONE' && near(marks.pushed.speed, 4 / 40, 0.002) && marks.still.speed < 0.002 &&
                marks.left.speed < 0.002 && moved > 0.2 && off < 0.002 && s.stats.saturated === 0,
            'The arm does not float as it should.', [marks.still, marks.pushed, marks.left, off]);
            results.push({ test: 'Float', speed: marks.pushed.speed, theory: 4 / 40, movedMeters: moved,
                speedAtRest: [marks.still.speed, marks.left.speed] });
        }

        // Stage 2, spring: a push of 20 N moves the tool by 20 N / stiffness, in every direction.
        {
            const marks = runStage('spring');
            const moved = { x: marks.x.offset[0], z: marks.z.offset[2], y: -marks.y.offset[1], stiff: marks.stiff.offset[0] };
            const back = ['rest', 'x-back', 'z-back', 'y-back'].map(function (name) {
                return Math.hypot(marks[name].offset[0], marks[name].offset[1], marks[name].offset[2]);
            });
            check(s.task.state === 'DONE' && near(moved.x, 0.1, 0.0003) && near(moved.z, 0.1, 0.0003) &&
                near(moved.y, 0.1, 0.0003) && near(moved.stiff, 0.010, 0.0001) && Math.max.apply(null, back) < 0.0003 &&
                s.stats.saturated === 0 && s.stats.torqueShare < 0.5,
            'A push does not move the tool by force / stiffness.', [moved, back]);
            // What the joints say of the tool is where the tool is in Rapier.
            check(near(marks.x.tool[0] - marks.rest.tool[0], moved.x, 0.0003), 'The tool of Rapier is not where the joints have it.',
                [marks.x.tool, marks.rest.tool]);
            results.push({ test: 'Spring', movedMeters: moved, theory: [20 / 200, 20 / 2000], backMeters: back,
                torqueShare: s.stats.torqueShare });
        }

        // The way back is that of a mass on a spring and a damper.
        {
            const down = letGo(800, 1, 1);
            const swing = letGo(800, 0.3, 1);
            const along = letGo(800, 1, 0);
            const across = letGo(800, 1, 2);
            const theory = Math.exp(-Math.PI * 0.3 / Math.sqrt(1 - 0.09));
            check(down.worst < 0.03 && down.past < 0.01 && swing.worst < 0.04 && near(swing.past, theory, 0.03) &&
                along.worst < 0.08 && across.worst < 0.05 && along.past < 0.02 && across.past < 0.02 &&
                down.saturated + swing.saturated + along.saturated + across.saturated === 0,
            'The tool does not come back like a mass on a spring.', [down, swing, along, across, theory]);
            results.push({ test: 'Mass on a spring', worstShare: { down: down.worst, downRatio03: swing.worst, x: along.worst, z: across.worst },
                swingPast: swing.past, swingPastTheory: theory });
        }

        // Stage 3, touch: the plate weighs stiffness * the distance of the tool from its target.
        {
            let deepest = 0;
            const marks = runStage('touch', function () {
                deepest = Math.max(deepest, P.contact - s.physicalTool()[1]);
            });
            const soft = marks.soft;
            const stiff = marks.stiff;
            check(s.task.state === 'DONE' && near(soft.plateForce, 500 * soft.offset[1], 0.15) &&
                near(stiff.plateForce, 3000 * stiff.offset[1], 0.4) && soft.plateForce > 13 && soft.plateForce < 15 &&
                stiff.plateForce > 75 && stiff.plateForce < 90 && deepest < 0.004 && soft.speed < 0.001 &&
                s.stats.saturated === 0 && Math.abs(s.plate.force) < 0.05,
            'The plate does not weigh what the spring presses with.', [soft, stiff, deepest]);
            results.push({ test: 'Touch', softNewtons: soft.plateForce, softSpring: 500 * soft.offset[1],
                stiffNewtons: stiff.plateForce, stiffSpring: 3000 * stiff.offset[1], deepestMeters: deepest });
        }

        // Stage 4, wipe: the force on the plate stays while the tool is drawn across it.
        {
            const marks = runStage('wipe');
            const w = s.stats.watched;
            const friction = 1500 * w.drag / w.mean;
            check(s.task.state === 'DONE' && near(marks.pressed.plateForce, 1500 * marks.pressed.offset[1], 0.3) &&
                w.most - w.least < 0.02 * w.mean && w.mean > 26 && w.mean < 30 &&
                near(marks.wiped.tool[2] - marks.pressed.tool[2], 0.3, 0.012) &&
                Math.abs(marks.wiped.tool[1] - marks.pressed.tool[1]) < 0.0005 && friction > 0.36 && friction < 0.5 &&
                s.stats.saturated === 0,
            'The tool does not keep its force on the plate while it wipes.', [marks.pressed, marks.wiped, w, friction]);
            results.push({ test: 'Wipe', newtons: [w.least, w.mean, w.most], wipedMeters: marks.wiped.tool[2] - marks.pressed.tool[2],
                dragMeters: w.drag, frictionShare: friction });
        }

        // Stage 5, position control: the same target, and several times the force.
        {
            const marks = runStage('position');
            const force = marks.position.plateForce;
            check(s.task.state === 'DONE' && force > 3 * 82 && force < 500 && s.mode === 'position' &&
                Math.abs(s.plate.force) < 0.05,
            'Position control does not press harder than the stiff spring.', marks.position);
            results.push({ test: 'Position control', newtons: force, sunkMeters: force / P.plate.stiffness });
        }

        // Stage 6, too stiff: the arm shakes, and the program stops. A spring of 100000 N/m still
        // holds. The chain of Rapier takes far more than Havok's, which shook at 20000 N/m.
        {
            runStage('too-stiff');
            const failure = s.task.failure;
            const seconds = s.task.seconds;
            const share = s.stats.torqueShare;
            check(s.task.state === 'FAILED' && failure === 'The arm shakes' && seconds < 1 && share === 1 &&
                s.arm.joints.every(function (joint, i) { return Math.abs(joint.torque) <= TORQUE_LIMITS[i] + 1e-9; }),
            'A spring of ' + s.TOO_STIFF + ' N/m does not make the arm shake.', [s.task.state, failure, seconds, share]);
            const marks = runSteps(P.tooStiff(100000));
            check(s.task.state === 'DONE' && s.stats.saturated === 0 && Math.abs(marks.end.offset[0]) < 0.0001 && marks.end.speed < 0.001,
                'A spring of 100000 N/m does not hold.', [s.task.state, s.task.failure, marks.end]);
            const across = s.gains.damping[2];
            // A damping of 10000 N s/m across the arm alone does not make it shake; in Havok one of
            // 400 N s/m did.
            runSteps([{ op: 'gain', stiffness: 800, damping: [100, 100, 10000], label: 'damping' }, { op: 'wait', seconds: 1, label: 'rest' },
                { op: 'push', force: [20, 0, 20], seconds: 1, label: 'push' }, { op: 'wait', seconds: 1, label: 'back' }]);
            check(s.task.state === 'DONE' && s.stats.saturated === 0,
                'The damping that the arm can take is not as documented.', [s.task.state, s.task.failure]);
            results.push({ test: 'Too stiff', stiffness: s.TOO_STIFF, failure: failure, seconds: seconds, holdsAt: 100000,
                dampingAcrossAt100000: across, holdsDampingAcross: 10000 });
        }

        // The sliders: with the Auto Demo off they set the spring, the push and the target.
        {
            resetFor('float');
            const set = function (id, value) {
                const input = document.getElementById(id);
                input.value = String(value);
                input.dispatchEvent(new Event('input'));
            };
            set('stiffness', 1000);
            set('ratio', 0.8);
            set('push-z', 10);
            set('height', -50);
            s.updateReadouts();
            check(s.gains.stiffness === 1000 && near(s.gains.damping[1], 2 * 0.8 * Math.sqrt(1000 * P.toolMass[1]), 1e-9) &&
                s.manual.push[2] === 10 && near(s.manual.height, -0.05, 1e-12) &&
                document.getElementById('stiffness-value').textContent === '1000 N/m' &&
                document.getElementById('push-z-value').textContent === '10 N' &&
                document.getElementById('height-value').textContent === '-50 mm' && !document.getElementById('stiffness').disabled,
            'The sliders do not set the spring, the push and the target.', [s.gains.stiffness, s.gains.damping, s.manual]);
            advance(3);
            s.updateReadouts();
            check(near(s.control1.offset[2], 0.010, 0.0001) && near(s.physicalTool()[1], P.home[1] - 0.05, 0.0005) &&
                document.getElementById('push-force').textContent === '0 / 0 / 10 N' &&
                document.getElementById('gains').textContent.indexOf('1000 N/m') === 0,
            'The tool does not follow the sliders.', [s.control1.offset, s.physicalTool()]);
            s.setDemo(true);
            s.updateReadouts();
            check(document.getElementById('stiffness').disabled && document.getElementById('run').disabled,
                'The sliders are not locked while the Auto Demo runs.');
            results.push({ test: 'Sliders', offsetMeters: s.control1.offset[2], toolHeight: s.physicalTool()[1] });
        }

        // What is drawn: the spring as a coil, a push as an arrow with its force, and what the plate
        // weighs as a bar with its number.
        {
            const shown = function (id) { return document.getElementById(id).textContent; };
            const at = function (entity) { return s.fromEngine(entity.position); };
            const visible = function (entity) { return entity.getSceneGraph().isVisible; };
            resetFor('spring');
            s.runProgram();
            advance(2.9);
            s.draw();
            const display = s.display;
            const tool = s.physicalTool();
            // The head of the arrow ends 20 mm per newton from the tool point, along the push.
            const tip = at(display.push.head)[0] + ARROW.head / 2 - tool[0];
            check(display.spring.visible && display.push.visible && visible(display.push.shaft) && visible(display.push.head) &&
                display.pushSign.visible && !display.pushSign.element.hidden &&
                display.pushSign.written === 'push|20 N|#1d4ed8' && near(tip, 20 * ARROW.scale, 1e-6) &&
                distance(display.push.start, tool) < 1e-9 && near(display.push.direction[0], 1, 1e-12) &&
                distance(at(display.target), P.home) < 1e-6 && distance(at(display.tool), tool) < 1e-6 &&
                shown('hud-offset') === '100 mm' && shown('hud-force') === '0.0 N' && shown('hud-stage') === 'Spring' &&
                display.plateSign.written === 'on the plate|0.0 N|#f59e0b' && near(display.bar.height, GAUGE.least, 1e-9),
            'The push and the spring are not drawn as they are.', [display.pushSign.written, tip, shown('hud-offset'),
                shown('hud-stage'), display.plateSign.written]);
            // The coil ends on the tool and on its target, and its pieces are drawn.
            const coil = s.coilPoints(tool, s.target.position);
            check(distance(coil[0], tool) < 1e-9 && distance(coil[coil.length - 1], s.target.position) < 1e-9 &&
                coil.length === COIL.points + 1 && display.spring.pieces.length === COIL.points &&
                display.spring.pieces.every(visible),
            'The coil is not where it should be.', coil.length);
            advance(2);
            s.draw();
            check(!display.spring.visible && !display.push.visible && !visible(display.push.head) && !display.pushSign.visible &&
                display.pushSign.element.hidden && !display.spring.pieces.some(visible) && shown('hud-offset') === '0 mm',
            'The push and the spring are still drawn after the push.', shown('hud-offset'));
            resetFor('position');
            s.runProgram();
            advance(4.8);
            s.draw();
            const gauge = s.display;
            const force = s.plate.force;
            check(near(gauge.bar.height, force * GAUGE.scale, 1e-9) && gauge.bar.material === 'high' &&
                visible(gauge.bar.high) && !visible(gauge.bar.low) &&
                near(at(gauge.bar.high)[1] - gauge.bar.height / 2, P.plate.center[1] + P.plate.size[1] / 2, 1e-6) &&
                gauge.plateSign.written === 'on the plate|' + force.toFixed(0) + ' N|#dc2626' && !gauge.spring.visible &&
                shown('hud-force') === force.toFixed(1) + ' N' && force > GAUGE.high,
            'What the plate weighs is not drawn as it is.', [gauge.bar.height, force, gauge.plateSign.written, shown('hud-force')]);
            s.setDemo(true);
            s.updateReadouts();
            check(shown('hud-stage') === 'Stage 5 of 6: Position control' && shown('hud-say') === s.scenarioSettings().say,
                'The stage is not named over the picture.', [shown('hud-stage'), shown('hud-say')]);
            results.push({ test: 'Display', arrowMeters: tip, barMeters: gauge.bar.height, plateSign: gauge.plateSign.written });
        }

        // Pause and single steps.
        {
            resetFor('spring');
            s.runProgram();
            advance(0.8);
            s.setPaused(true);
            const ticks = s.physicsTicks;
            const seconds = s.task.seconds;
            s.advanceFrame(100);
            const pausedTicks = s.physicsTicks;
            s.stepOnce();
            s.stepOnce();
            check(s.paused && pausedTicks === ticks && document.getElementById('pause').textContent === 'Resume' &&
                s.physicsTicks === ticks + 2 && near(s.task.seconds - seconds, 2 * TIME_STEP, 1e-12),
            'A step is not one tick of the physics and of the controller.', [pausedTicks - ticks, s.physicsTicks - ticks, s.task.seconds - seconds]);
            s.setPaused(false);
            results.push({ test: 'Pause and step', ticks: s.physicsTicks - ticks });
        }

        // The run does not depend on the frame rate of the display.
        {
            const list = [];
            for (const fps of [30, 60, 144]) {
                resetFor('spring');
                s.runProgram();
                // Frames of the display up to 2.5 s, and single steps up to the same tick: a frame
                // of 1/60 s is 16 steps, give or take one.
                while (s.physicsTicks < 2400 - 40) {
                    s.advanceFrame(1000 / fps);
                }
                while (s.physicsTicks < 2400) {
                    s.step();
                }
                list.push([s.physicsTicks, s.task.index, s.plate.force].concat(s.measuredAngles(), s.physicalTool()));
            }
            const frameError = Math.max.apply(null, list.map(function (values) {
                return Math.max.apply(null, values.map(function (value, index) {
                    return Math.abs(value - list[0][index]);
                }));
            }));
            check(frameError < 1e-9 && s.task.busy && list[0][0] === 2400, 'The run depends on the render frame rate.', list);
            results.push({ test: '30 / 60 / 144 FPS', maxDifference: frameError, ticks: list[0][0] });
        }

        // One loop of the Auto Demo: its six stages, one after the other.
        {
            s.scenario = 'float';
            s.setDemo(true);
            s.resetSimulation();
            s.setPhysicsShapes(false);
            const outcomes = [];
            let seconds = 0;
            for (let stage = 0; stage < SCENARIOS.length; stage++) {
                check(s.scenario === SCENARIOS[stage].key && s.autoDemo && s.task.state === 'IDLE',
                    'The Auto Demo is not at the stage that it should be at.', [stage, s.scenario, s.task.state]);
                seconds += advance(120, function () { return s.resetPending; });
                outcomes.push(s.task.state + (s.task.failure ? ': ' + s.task.failure : ''));
                // The page starts the next stage between two frames.
                s.nextStage();
                s.setPhysicsShapes(false);
            }
            check(JSON.stringify(outcomes) === JSON.stringify(['DONE', 'DONE', 'DONE', 'DONE', 'DONE', 'FAILED: The arm shakes']) &&
                s.scenario === 'float' && s.runs.done === 5 && s.runs.failed === 1 && s.physicsTicks === 0,
            'The loop of the Auto Demo did not run as it should.', [outcomes, s.scenario, s.runs, seconds]);
            results.push({ test: 'Auto Demo loop', outcomes: outcomes, loopSeconds: seconds });
        }

        // Show Physics Shapes draws every body, and Reset leaves nothing behind.
        {
            resetFor('float');
            s.setPhysicsShapes(true);
            const bodies = s.world.bodies.len();
            check(s.counts().shapes === bodies && bodies === 14 && s.world.colliders.len() === 14,
                'Not every body has a physics shape to draw.', [s.counts(), bodies]);
            // Each wireframe is where its body is.
            s.draw();
            const worst = s.arm.bodies.reduce(function (most, body) {
                return Math.max(most, distance(s.fromEngine(body.shape.position), s.fromEngine(body.body.translation())));
            }, 0);
            check(worst < 1e-5, 'A wireframe is not where its body is.', worst);
            s.setPhysicsShapes(false);
            check(s.counts().shapes === 0, 'The physics shapes were not hidden.');
            const state = {};
            for (let i = 0; i < 12; i++) {
                s.scenario = SCENARIOS[i % SCENARIOS.length].key;
                s.resetSimulation();
                s.setPhysicsShapes(i % 2 === 0);
                s.runProgram();
                advance(1);
                s.draw();
                s.setPhysicsShapes(false);
                s.resetSimulation();
                s.setPhysicsShapes(false);
                // A fresh world always has the same objects.
                const now = JSON.stringify(s.counts());
                check(!state.counts || state.counts === now, 'Reset leaked objects.', [i, s.scenario, state.counts, now]);
                state.counts = now;
            }
            s.scenario = 'touch';
            s.resetSimulation();
            s.setStiffness(2000, 0.5);
            s.manual.push[0] = 10;
            s.manual.height = -0.1;
            s.setDemo(false);
            document.getElementById('reset').click();
            check(s.autoDemo && !s.paused && s.physicsTicks === 0 && s.shapesVisible && s.task.state === 'IDLE' && s.mode === 'impedance' &&
                s.gains.stiffness === 400 && s.ratio === 1 && s.manual.push[0] === 0 && s.manual.height === 0 &&
                s.runs.done === 0 && s.runs.failed === 0 && document.getElementById('demo').checked &&
                document.getElementById('shapes').checked && document.getElementById('scenario').value === 'touch' &&
                document.getElementById('stiffness').value === '400' && document.getElementById('ratio').value === '1' &&
                document.getElementById('push-x').value === '0' && document.getElementById('height').value === '0',
            'Reset did not restore the initial state.');
            results.push({ test: 'Physics shapes and reset', bodies: bodies, counts: state.counts });
        }
        console.table(results);
        return results;
    } finally {
        s.scenario = 'float';
        s.setDemo(true);
        s.resetSimulation();
        s.startLoop();
    }
}
