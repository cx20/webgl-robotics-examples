// Run from the Impedance Control sample's browser console; no test framework or build is required.
export function runImpedanceControlTests() {
    const results = [];
    const A = ArmModel;
    const D = ArmDynamics;
    const C = ImpedanceController;
    const home = A.down(P.home[0], P.home[1], P.home[2]);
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
    // The program of a scenario, from a fresh scene to its end.
    function runStage(key, inspect) {
        resetFor(key);
        runProgram();
        advance(60, function () {
            // The first call of a fresh scene takes no step.
            if (inspect && control1) {
                inspect();
            }
            return task.done;
        });
        return stats.marks;
    }
    function runSteps(program) {
        resetFor('float');
        stats = freshStats();
        task.run(program);
        advance(60, function () { return task.done; });
        return stats.marks;
    }
    // Nothing but the torques against gravity.
    function noSpring() {
        gains.stiffness = 0;
        gains.damping = [0, 0, 0];
        gains.turn = { axial: { stiffness: 0, damping: 0 }, cross: { stiffness: 0, damping: 0 } };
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
    function counts() {
        return [scene.meshes.length, scene.materials.length, scene.transformNodes.length,
            scene.getPhysicsEngine().getBodies().length].concat(havok.HP_GetStatistics()[1]);
    }
    // The world as Havok has it by default: gravity in the world, and every body takes it once.
    function defaultWorld() {
        scene.getPhysicsEngine().setGravity(new BABYLON.Vector3(0, -D.G, 0));
        arm.bodies.forEach(function (body, index) {
            if (A.bodies[index].mass > 0) {
                body.aggregate.body.setGravityFactor(1);
            }
        });
        plate.aggregate.body.setGravityFactor(1);
    }
    // A torque on one joint that would turn the arm, as rigid bodies, by 0.1 rad in a second. Returns
    // the share of that angle by which the joint has turned.
    function turnedShare(index) {
        noSpring();
        advance(20 * TIME_STEP);
        const before = measuredAngles();
        const unit = [0, 0, 0, 0, 0, 0];
        unit[index] = 1;
        const torque = 0.2 / D.solve(D.massMatrix(before), unit)[index];
        const joint = arm.joints[index];
        scene.onBeforePhysicsObservable.add(function () {
            const impulse = jointAxis(joint).scale(torque * TIME_STEP);
            joint.child.physicsBody.applyAngularImpulse(impulse);
            if (joint.parent.physicsBody.getMotionType() === BABYLON.PhysicsMotionType.DYNAMIC) {
                joint.parent.physicsBody.applyAngularImpulse(impulse.scale(-1));
            }
        });
        advance(1);
        return (measuredAngles()[index] - before[index]) * DEG / 0.1;
    }
    // A box of 2 kg that hangs on a hinge 0.3 m above its centre and is set swinging at `rate`
    // (rad/s). Returns its greatest angle (rad) and its period (s) over `seconds`.
    function pendulum(rate, gravityFactor, seconds) {
        const AX = BABYLON.PhysicsConstraintAxis;
        const make = function (y, mass) {
            const mesh = BABYLON.MeshBuilder.CreateBox('test-box', { width: 0.2, height: 0.6, depth: 0.2 }, scene);
            mesh.position.set(4, y, 3);
            mesh.rotationQuaternion = BABYLON.Quaternion.Identity();
            const aggregate = new BABYLON.PhysicsAggregate(mesh, BABYLON.PhysicsShapeType.BOX, { mass: mass }, scene);
            aggregate.shape.filterMembershipMask = 0;
            aggregate.shape.filterCollideMask = 0;
            if (mass > 0) {
                aggregate.body.setLinearDamping(0);
                aggregate.body.setAngularDamping(0);
                aggregate.body.setGravityFactor(gravityFactor);
                scene.getPhysicsEngine().getPhysicsPlugin().setActivationControl(aggregate.body,
                    BABYLON.PhysicsActivationControl.ALWAYS_ACTIVE);
            }
            return aggregate;
        };
        const anchor = make(4, 0);
        const box = make(3, 2);
        const hinge = new BABYLON.Physics6DoFConstraint({
            pivotA: new BABYLON.Vector3(0, -0.7, 0), pivotB: new BABYLON.Vector3(0, 0.3, 0),
            axisA: BABYLON.Axis.Z, axisB: BABYLON.Axis.Z, perpAxisA: BABYLON.Axis.Y, perpAxisB: BABYLON.Axis.Y, collision: false
        }, [
            { axis: AX.LINEAR_X, minLimit: 0, maxLimit: 0 }, { axis: AX.LINEAR_Y, minLimit: 0, maxLimit: 0 },
            { axis: AX.LINEAR_Z, minLimit: 0, maxLimit: 0 }, { axis: AX.ANGULAR_X },
            { axis: AX.ANGULAR_Y, minLimit: 0, maxLimit: 0 }, { axis: AX.ANGULAR_Z, minLimit: 0, maxLimit: 0 }
        ], scene);
        anchor.body.addConstraint(box.body, hinge);
        const angle = function () {
            const q = box.transformNode.rotationQuaternion;
            return 2 * Math.atan2(q.z, q.w);
        };
        advance(0.5);
        const rest = angle();
        box.body.setAngularVelocity(new BABYLON.Vector3(0, 0, rate));
        box.body.setLinearVelocity(new BABYLON.Vector3(rate * 0.3, 0, 0));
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
        hinge.dispose();
        box.dispose();
        anchor.dispose();
        box.transformNode.dispose();
        anchor.transformNode.dispose();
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
        setStiffness(stiffness, ratio);
        advance(0.5);
        manual.push[axis] = 20;
        advance(2.5);
        const held = control1.offset[axis];
        manual.push[axis] = 0;
        let worst = 0;
        let past = 0;
        advance(1.5, function (tick) {
            const share = control1.offset[axis] / held;
            worst = Math.max(worst, Math.abs(share - released(stiffness, ratio, P.toolMass[axis], (tick + 1) * TIME_STEP)));
            past = Math.max(past, -share);
        });
        return { held: held, worst: worst, past: past, saturated: stats.saturated };
    }

    engine.stopRenderLoop();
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

        // The arm of Havok is the arm of the model, and its motors are switched off.
        {
            resetFor('float');
            const boxes = A.boxes(home);
            let worst = 0;
            arm.bodies.forEach(function (body, index) {
                worst = Math.max(worst, BABYLON.Vector3.Distance(body.mesh.position, toVector(boxes[index].center)));
            });
            const tool = A.forward(home).tool;
            check(worst < 1e-6 && BABYLON.Vector3.Distance(physicalTool(), toVector(tool)) < 1e-6 &&
                near(tool[0], P.home[0], 1e-6) && near(tool[1], P.home[1], 1e-6) && arm.bodies.length === 11 &&
                near(TIME_STEP, 1 / 960, 1e-12) && mode === 'impedance',
            'The arm of Havok does not start as the model has it.', [worst, tool]);
            results.push({ test: 'Arm in Havok', bodies: arm.bodies.length, stepsPerSecond: 1 / TIME_STEP });
        }

        // Havok slows what hangs in a joint and moves slowly. In the world as Havok has it by
        // default a pendulum stops and a torque hardly turns the arm; in the world of this sample,
        // with a millionth of gravity that every body takes a million times, both move as they should.
        {
            const natural = Math.sqrt(D.G * 0.3 / ((0.2 * 0.2 + 0.6 * 0.6) / 12 + 0.09));
            resetFor('float');
            defaultWorld();
            const stuck = pendulum(0.1, 1, 6);
            resetFor('float');
            defaultWorld();
            const stuckShare = turnedShare(0);
            resetFor('float');
            const free = pendulum(0.1, GRAVITY_SCALE, 6);
            check(stuck.greatest < 0.5 * 0.1 / natural && stuck.period === 0 && stuckShare < 0.1,
                'Havok no longer slows a slow body in a joint: the weak gravity of this sample may not be needed.',
                [stuck, stuckShare]);
            check(near(free.greatest, 0.1 / natural, 0.002 * 0.1 / natural * 5) && near(free.period, 2 * Math.PI / natural, 0.002) &&
                free.late > 0.97 * free.greatest,
            'A pendulum does not swing as it should in the world of this sample.', [free, 0.1 / natural, 2 * Math.PI / natural]);
            results.push({ test: 'Slow bodies in joints', defaultWorld: { pendulumAngle: stuck.greatest, armTurnedShare: stuckShare },
                thisSample: { pendulumAngle: free.greatest, pendulumAngleAfter4s: free.late, period: free.period },
                theory: { pendulumAngle: 0.1 / natural, period: 2 * Math.PI / natural } });
        }

        // The torques are what turns the arm: a torque on a joint turns it as it turns rigid bodies.
        {
            const shares = [];
            for (let index = 0; index < 6; index++) {
                resetFor('float');
                shares.push(turnedShare(index));
            }
            check([0, 1, 3, 5].every(function (index) { return near(shares[index], 1, 0.02); }) &&
                near(shares[2], 1, 0.12) && near(shares[4], 1, 0.12),
            'A torque does not turn its joint as the mass matrix says.', shares);
            results.push({ test: 'Torque on a joint', turnedShareOfRigid: shares });
        }

        // Gravity is held by the torques of the model alone: with no spring and no damper the arm
        // hardly moves in a second.
        {
            resetFor('float');
            noSpring();
            advance(20 * TIME_STEP);
            const before = measuredAngles();
            const start = physicalTool().clone();
            advance(1);
            const turned = measuredAngles().map(function (angle, i) { return (angle - before[i]) * DEG; });
            // The torques that this motion takes: M * 2 * angle / t^2.
            const M = D.massMatrix(before);
            const left = M.map(function (row) { return 2 * dot(row, turned); });
            const drift = BABYLON.Vector3.Distance(physicalTool(), start);
            const held = control1.gravity;
            check(drift < 0.015 && Math.max.apply(null, left.map(Math.abs)) < 0.2 && near(held[2], -44.08, 0.1) &&
                arm.joints.every(function (joint, i) { return near(joint.torque, held[i], 1e-9); }),
            'The torques of the model do not hold the arm against gravity.', [drift, left, held]);
            results.push({ test: 'Gravity held', toolDriftMeters: drift, torqueLeftOver: left, torqueHeld: held });
        }

        // The plate weighs what presses on it.
        {
            resetFor('float');
            advance(0.5);
            const empty = plate.force;
            scene.onBeforePhysicsObservable.add(function () {
                plate.aggregate.body.applyForce(new BABYLON.Vector3(0, -30, 0), plate.mesh.position);
            });
            advance(1.5);
            const sunk = P.plate.center[1] - plate.mesh.position.y - P.plate.mass * D.G / P.plate.stiffness;
            check(Math.abs(empty) < 0.01 && near(plate.force, 30, 0.05) && near(sunk, 30 / P.plate.stiffness, 2e-6),
                'The plate does not weigh a force of 30 N.', [empty, plate.force, sunk]);
            results.push({ test: 'Plate', emptyNewtons: empty, thirtyNewtons: plate.force, sunkMeters: sunk });
        }

        // Stage 1, float: the tool goes at push / damping, and stays where it is left.
        {
            let off = 0;
            const marks = runStage('float', function () {
                off = Math.max(off, Math.abs(control1.offset[2]));
            });
            const moved = marks.left.tool[0] - marks.still.tool[0];
            check(task.state === 'DONE' && near(marks.pushed.speed, 4 / 40, 0.002) && marks.still.speed < 0.002 &&
                marks.left.speed < 0.002 && moved > 0.2 && off < 0.002 && stats.saturated === 0,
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
            check(task.state === 'DONE' && near(moved.x, 0.1, 0.0003) && near(moved.z, 0.1, 0.0003) &&
                near(moved.y, 0.1, 0.0003) && near(moved.stiff, 0.010, 0.0001) && Math.max.apply(null, back) < 0.0003 &&
                stats.saturated === 0 && stats.torqueShare < 0.5,
            'A push does not move the tool by force / stiffness.', [moved, back]);
            // What the joints say of the tool is where the tool is in Havok.
            check(near(marks.x.tool[0] - marks.rest.tool[0], moved.x, 0.0003), 'The tool of Havok is not where the joints have it.',
                [marks.x.tool, marks.rest.tool]);
            results.push({ test: 'Spring', movedMeters: moved, theory: [20 / 200, 20 / 2000], backMeters: back,
                torqueShare: stats.torqueShare });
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
                deepest = Math.max(deepest, P.contact - physicalTool().y);
            });
            const soft = marks.soft;
            const stiff = marks.stiff;
            check(task.state === 'DONE' && near(soft.plateForce, 500 * soft.offset[1], 0.15) &&
                near(stiff.plateForce, 3000 * stiff.offset[1], 0.4) && soft.plateForce > 13 && soft.plateForce < 15 &&
                stiff.plateForce > 75 && stiff.plateForce < 90 && deepest < 0.004 && soft.speed < 0.001 &&
                stats.saturated === 0 && Math.abs(plate.force) < 0.05,
            'The plate does not weigh what the spring presses with.', [soft, stiff, deepest]);
            results.push({ test: 'Touch', softNewtons: soft.plateForce, softSpring: 500 * soft.offset[1],
                stiffNewtons: stiff.plateForce, stiffSpring: 3000 * stiff.offset[1], deepestMeters: deepest });
        }

        // Stage 4, wipe: the force on the plate stays while the tool is drawn across it.
        {
            const marks = runStage('wipe');
            const w = stats.watched;
            const friction = 1500 * w.drag / w.mean;
            check(task.state === 'DONE' && near(marks.pressed.plateForce, 1500 * marks.pressed.offset[1], 0.3) &&
                w.most - w.least < 0.02 * w.mean && w.mean > 26 && w.mean < 30 &&
                near(marks.wiped.tool[2] - marks.pressed.tool[2], 0.3, 0.012) &&
                Math.abs(marks.wiped.tool[1] - marks.pressed.tool[1]) < 0.0005 && friction > 0.36 && friction < 0.5 &&
                stats.saturated === 0,
            'The tool does not keep its force on the plate while it wipes.', [marks.pressed, marks.wiped, w, friction]);
            results.push({ test: 'Wipe', newtons: [w.least, w.mean, w.most], wipedMeters: marks.wiped.tool[2] - marks.pressed.tool[2],
                dragMeters: w.drag, frictionShare: friction });
        }

        // Stage 5, position control: the same target, and several times the force.
        {
            const marks = runStage('position');
            const force = marks.position.plateForce;
            check(task.state === 'DONE' && force > 3 * 82 && force < 500 && mode === 'position' &&
                Math.abs(plate.force) < 0.05,
            'Position control does not press harder than the stiff spring.', marks.position);
            results.push({ test: 'Position control', newtons: force, sunkMeters: force / P.plate.stiffness });
        }

        // Stage 6, too stiff: the arm shakes, and the program stops. A spring of 6000 N/m still holds.
        {
            runStage('too-stiff');
            const failure = task.failure;
            const seconds = task.seconds;
            const share = stats.torqueShare;
            check(task.state === 'FAILED' && failure === 'The arm shakes' && seconds < 1 && share === 1 &&
                arm.joints.every(function (joint, i) { return Math.abs(joint.torque) <= TORQUE_LIMITS[i] + 1e-9; }),
            'A spring of 20000 N/m does not make the arm shake.', [task.state, failure, seconds]);
            const marks = runSteps(P.tooStiff(6000));
            check(task.state === 'DONE' && stats.saturated === 0 && Math.abs(marks.end.offset[0]) < 0.0001 && marks.end.speed < 0.001,
                'A spring of 6000 N/m does not hold.', [task.state, task.failure, marks.end]);
            const across = gains.damping[2];
            // The damping across the arm is what the arm cannot take.
            runSteps([{ op: 'gain', stiffness: 800, damping: [100, 100, 400], label: 'damping' }, { op: 'wait', seconds: 1, label: 'rest' }]);
            const tooDamped = task.state + ': ' + task.failure;
            runSteps([{ op: 'gain', stiffness: 800, damping: [900, 900, 250], label: 'damping' }, { op: 'wait', seconds: 1, label: 'rest' },
                { op: 'push', force: [20, 0, 20], seconds: 1, label: 'push' }, { op: 'wait', seconds: 1, label: 'back' }]);
            check(tooDamped === 'FAILED: The arm shakes' && task.state === 'DONE' && stats.saturated === 0,
                'The damping that the arm can take is not as documented.', [tooDamped, task.state, task.failure]);
            results.push({ test: 'Too stiff', failure: failure, seconds: seconds, holdsAt: 6000, dampingAcrossAt6000: across });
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
            updateReadouts();
            check(gains.stiffness === 1000 && near(gains.damping[1], 2 * 0.8 * Math.sqrt(1000 * P.toolMass[1]), 1e-9) &&
                manual.push[2] === 10 && near(manual.height, -0.05, 1e-12) &&
                document.getElementById('stiffness-value').textContent === '1000 N/m' &&
                document.getElementById('push-z-value').textContent === '10 N' &&
                document.getElementById('height-value').textContent === '-50 mm' && !document.getElementById('stiffness').disabled,
            'The sliders do not set the spring, the push and the target.', [gains.stiffness, gains.damping, manual]);
            advance(3);
            updateReadouts();
            check(near(control1.offset[2], 0.010, 0.0001) && near(physicalTool().y, P.home[1] - 0.05, 0.0005) &&
                document.getElementById('push-force').textContent === '0 / 0 / 10 N' &&
                document.getElementById('gains').textContent.indexOf('1000 N/m') === 0,
            'The tool does not follow the sliders.', [control1.offset, physicalTool().asArray()]);
            setDemo(true);
            updateReadouts();
            check(document.getElementById('stiffness').disabled && document.getElementById('run').disabled,
                'The sliders are not locked while the Auto Demo runs.');
            results.push({ test: 'Sliders', offsetMeters: control1.offset[2], toolHeight: physicalTool().y });
        }

        // What is drawn: the spring as a coil, a push as an arrow with its force, and what the plate
        // weighs as a bar with its number.
        {
            const shown = function (id) { return document.getElementById(id).textContent; };
            resetFor('spring');
            runProgram();
            advance(2.9);
            updateReadouts();
            const arrow = display.push.head.position.y + ARROW.head / 2;
            check(display.spring.isEnabled() && display.push.node.isEnabled() && display.pushSign.mesh.isEnabled() &&
                display.pushSign.written === 'push|20 N|#1d4ed8' && near(arrow, 20 * ARROW.scale, 1e-9) &&
                BABYLON.Vector3.Distance(display.push.node.position, physicalTool()) < 1e-9 &&
                BABYLON.Vector3.Distance(display.target.position, toVector(P.home)) < 1e-9 &&
                shown('hud-offset') === '100 mm' && shown('hud-force') === '0.0 N' && shown('hud-stage') === 'Spring' &&
                display.plateSign.written === 'on the plate|0.0 N|#f59e0b' && near(display.bar.scaling.y, GAUGE.least, 1e-9),
            'The push and the spring are not drawn as they are.', [display.pushSign.written, arrow, shown('hud-offset'),
                shown('hud-stage'), display.plateSign.written]);
            // The arrow points the way of the push, and the coil ends on the tool and on its target.
            const along = new BABYLON.Vector3(0, 1, 0);
            along.rotateByQuaternionToRef(display.push.node.rotationQuaternion, along);
            const coil = coilPoints(physicalTool(), toVector(target.position));
            check(near(along.x, 1, 1e-6) && BABYLON.Vector3.Distance(coil[0], physicalTool()) < 1e-9 &&
                BABYLON.Vector3.Distance(coil[coil.length - 1], toVector(target.position)) < 1e-9 && coil.length === COIL.points + 1,
            'The arrow or the coil is not where it should be.', [along.asArray()]);
            advance(2);
            updateReadouts();
            check(!display.spring.isEnabled() && !display.push.node.isEnabled() && !display.pushSign.mesh.isEnabled() &&
                shown('hud-offset') === '0 mm', 'The push and the spring are still drawn after the push.', shown('hud-offset'));
            resetFor('position');
            runProgram();
            advance(4.8);
            updateReadouts();
            check(near(display.bar.scaling.y, plate.force * GAUGE.scale, 1e-9) && display.bar.material === display.barHigh &&
                near(display.bar.position.y - display.bar.scaling.y / 2, P.plate.center[1] + P.plate.size[1] / 2, 1e-9) &&
                display.plateSign.written === 'on the plate|316 N|#dc2626' && !display.spring.isEnabled() &&
                shown('hud-force').indexOf('316.') === 0 && plate.force > GAUGE.high,
            'What the plate weighs is not drawn as it is.', [display.bar.scaling.y, plate.force, display.plateSign.written, shown('hud-force')]);
            setDemo(true);
            updateReadouts();
            check(shown('hud-stage') === 'Stage 5 of 6: Position control' && shown('hud-say') === scenarioSettings().say,
                'The stage is not named over the picture.', [shown('hud-stage'), shown('hud-say')]);
            results.push({ test: 'Display', arrowMeters: arrow, barMeters: display.bar.scaling.y, plateSign: display.plateSign.written });
        }

        // Pause and single steps.
        {
            resetFor('spring');
            runProgram();
            advance(0.8);
            setPaused(true);
            const ticks = physicsTicks;
            const seconds = task.seconds;
            stepOnce();
            stepOnce();
            check(paused && !scene.physicsEnabled && physicsTicks === ticks + 2 && near(task.seconds - seconds, 2 * TIME_STEP, 1e-12),
                'A step is not one tick of the physics and of the controller.', [physicsTicks - ticks, task.seconds - seconds]);
            setPaused(false);
            results.push({ test: 'Pause and step', ticks: physicsTicks - ticks });
        }

        // The run does not depend on the frame rate of the display.
        {
            const list = [];
            for (const fps of [30, 60, 144]) {
                resetFor('spring');
                runProgram();
                // Frames of the display up to 2.5 s, and single steps up to the same tick: a frame
                // of 1/60 s is 16 steps, give or take one.
                while (physicsTicks < 2400 - 40) {
                    scene._advancePhysicsEngineStep(1000 / fps);
                }
                while (physicsTicks < 2400) {
                    scene._advancePhysicsEngineStep(TIME_STEP * 1000);
                }
                list.push([physicsTicks, task.index, plate.force].concat(measuredAngles(), physicalTool().asArray()));
            }
            const frameError = Math.max.apply(null, list.map(function (values) {
                return Math.max.apply(null, values.map(function (value, index) {
                    return Math.abs(value - list[0][index]);
                }));
            }));
            check(frameError < 1e-9 && task.busy && list[0][0] === 2400, 'The run depends on the render frame rate.', list);
            results.push({ test: '30 / 60 / 144 FPS', maxDifference: frameError, ticks: list[0][0] });
        }

        // One loop of the Auto Demo: its six stages, one after the other.
        {
            scenario = 'float';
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
            check(JSON.stringify(outcomes) === JSON.stringify(['DONE', 'DONE', 'DONE', 'DONE', 'DONE', 'FAILED: The arm shakes']) &&
                scenario === 'float' && runs.done === 5 && runs.failed === 1 && physicsTicks === 0,
            'The loop of the Auto Demo did not run as it should.', [outcomes, scenario, runs, seconds]);
            results.push({ test: 'Auto Demo loop', outcomes: outcomes, loopSeconds: seconds });
        }

        // Show Physics Shapes draws every body, and Reset leaves nothing behind.
        {
            resetFor('float');
            setPhysicsShapes(true);
            const bodies = scene.getPhysicsEngine().getBodies().length;
            check(physicsViewer._numBodies === bodies && bodies === 14, 'Not every body has a physics shape to draw.',
                [physicsViewer._numBodies, bodies]);
            setPhysicsShapes(false);
            check(physicsViewer._numBodies === 0, 'The physics shapes were not hidden.');
            const state = {};
            for (let i = 0; i < 12; i++) {
                scenario = SCENARIOS[i % SCENARIOS.length].key;
                resetSimulation();
                setPhysicsShapes(i % 2 === 0);
                runProgram();
                advance(1);
                updateReadouts();
                setPhysicsShapes(false);
                resetSimulation();
                setPhysicsShapes(false);
                // A fresh scene always has the same objects.
                const now = JSON.stringify(counts());
                check(!state.counts || state.counts === now, 'Reset leaked objects.', [i, scenario, state.counts, now]);
                state.counts = now;
            }
            scenario = 'touch';
            resetSimulation();
            setStiffness(2000, 0.5);
            manual.push[0] = 10;
            manual.height = -0.1;
            setDemo(false);
            document.getElementById('reset').click();
            check(autoDemo && !paused && physicsTicks === 0 && shapesVisible && task.state === 'IDLE' && mode === 'impedance' &&
                gains.stiffness === 400 && ratio === 1 && manual.push[0] === 0 && manual.height === 0 &&
                runs.done === 0 && runs.failed === 0 && document.getElementById('demo').checked &&
                document.getElementById('shapes').checked && document.getElementById('scenario').value === 'touch' &&
                document.getElementById('stiffness').value === '400' && document.getElementById('ratio').value === '1' &&
                document.getElementById('push-x').value === '0' && document.getElementById('height').value === '0',
            'Reset did not restore the initial state.');
            results.push({ test: 'Physics shapes and reset', bodies: bodies });
        }
        console.table(results);
        return results;
    } finally {
        scenario = 'float';
        setDemo(true);
        resetSimulation();
        engine.runRenderLoop(function () { scene.render(); });
    }
}
