// Run from the Robot Lab sample's browser console; no test framework or build is required.
export function runRobotLabTests() {
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function round(value, digits) {
        const f = Math.pow(10, digits === undefined ? 3 : digits);
        return Math.round(value * f) / f;
    }
    // Steps the physics; stops early when until() returns true and returns the simulated seconds.
    function advance(seconds, until) {
        const n = Math.round(seconds / TIME_STEP);
        for (let i = 0; i < n; i++) {
            scene._advancePhysicsEngineStep(TIME_STEP * 1000);
            if (until && until(i) === true) {
                return (i + 1) * TIME_STEP;
            }
        }
        return seconds;
    }
    function fresh(demo) {
        autoDemo = demo;
        shapesVisible = false;
        document.getElementById('solo-power').checked = true;
        resetSimulation();
        setSoloMode('auto');
    }
    function base() {
        return soloRobot.pose('base_link');
    }
    function tilt() {
        const a = solo.attitude(base().R);
        return Math.max(Math.abs(a.roll), Math.abs(a.pitch));
    }
    function counts() {
        return [scene.meshes.length, scene.materials.length, scene.transformNodes.length,
            scene.getPhysicsEngine().getBodies().length].concat(havok.HP_GetStatistics()[1]);
    }

    engine.stopRenderLoop();
    try {
        // The files: what the URDF text says, merged at fixed joints.
        {
            const s = models.solo, u = models.ur5;
            check(s.bodies.length === 13 && s.joints.length === 12 && s.joints.every(function (j) { return j.type === 'revolute'; }),
                'Solo12 should have 13 bodies and 12 revolute joints.', [s.bodies.length, s.joints.length]);
            check(u.bodies.length === 7 && u.joints.length === 6 && u.joints.map(function (j) { return j.name; }).join() === ARM_JOINTS.join(),
                'UR5 should have 7 bodies and the 6 arm joints.', [u.bodies.length, u.joints.map(function (j) { return j.name; })]);
            check(models.stl.size === 17 && models.triangles > 10000, 'All STL files should be read.', [models.stl.size, models.triangles]);
            const linkMass = function (d) {
                let sum = 0;
                d.bodies.forEach(function (b) { b.parts.forEach(function (p) { sum += p.m; }); });
                return sum;
            };
            check(Math.abs(linkMass(s) - s.mass) < 1e-9 && Math.abs(linkMass(u) - u.mass) < 1e-9, 'Merged bodies should keep the link masses.');
            results.push({ test: 'Robot files', soloBodies: s.bodies.length, soloMassKg: round(s.mass), ur5Bodies: u.bodies.length, ur5MassKg: round(u.mass), stlTriangles: models.triangles });
        }

        // IK on the arm and on a leg, with the chains of the files.
        {
            const M = RobotMath;
            const chain = armChain, q = ARM_HOME.slice();
            const goal = M.fk(chain.joints, [0.4, -1.1, 1.4, -1.9, -1.4, 0.6], chain.tip).T;
            for (let i = 0; i < 300; i++) {
                M.ikStep(chain.joints, q, chain.tip, goal.p, goal.R, 0.05);
            }
            const reached = M.fk(chain.joints, q, chain.tip).T;
            const positionError = M.len(M.sub(reached.p, goal.p));
            const angleError = M.len(M.rotvec(M.Rmul(goal.R, M.Rt(reached.R))));
            check(positionError < 1e-4 && angleError < 1e-3, 'Arm IK did not reach its goal.', [positionError, angleError]);
            const leg = solo.legs[0], lq = leg.q.slice(), target = [leg.home[0] + 0.05, leg.home[1], -0.18];
            for (let i = 0; i < 200; i++) {
                M.ikStep(leg.joints, lq, leg.tip, target, null, 0.05);
            }
            const legError = M.len(M.sub(M.fk(leg.joints, lq, leg.tip).T.p, target));
            check(legError < 1e-4, 'Leg IK did not reach its goal.', legError);
            results.push({ test: 'IK', armPositionMm: round(positionError * 1000, 4), armAngleDeg: round(angleError * 180 / Math.PI, 4), legMm: round(legError * 1000, 4) });
        }

        // Havok gets the masses of the files.
        {
            fresh(false);
            let worst = 0;
            soloRobot.bodies.concat(armRobot.bodies.slice(1)).forEach(function (entry) {
                const mass = entry.body.getMassProperties().mass;
                worst = Math.max(worst, Math.abs(mass - Math.max(1e-3, entry.desc.mass)));
            });
            check(worst < 1e-6, 'A Havok body does not have the mass of its links.', worst);
            results.push({ test: 'Masses in Havok', worstErrorKg: worst });
        }

        // Standing: the joint motors alone hold the body up.
        {
            fresh(false);
            advance(3);
            const b = base(), speed = soloRobot.link('base_link').body.body.getLinearVelocity().length();
            let worst = 0;
            soloRobot.joints.forEach(function (j) { worst = Math.max(worst, Math.abs(soloRobot.q[j.name] - j.measure())); });
            check(b.p[2] > 0.18 && b.p[2] < 0.25 && tilt() < 3 * DEG && speed < 0.02 && solo.falls === 0,
                'Solo12 did not stand still on its motors.', [b.p[2], tilt() / DEG, speed]);
            check(worst < 0.05, 'Solo12 joints did not hold their targets.', worst);
            results.push({ test: 'Standing', heightMm: round(b.p[2] * 1000, 1), tiltDeg: round(tilt() / DEG, 2), speed: round(speed, 4), worstJointErrorDeg: round(worst / DEG, 2) });
        }

        // Motors off: the robot sinks; motors on: it is put back on its feet if it lies, and stands.
        {
            fresh(false);
            advance(1);
            document.getElementById('solo-power').click();
            advance(3);
            const low = base().p[2];
            check(low < 0.12, 'Solo12 should sink without its motors.', low);
            document.getElementById('solo-power').click();
            advance(5);
            check(base().p[2] > 0.18 && tilt() < 5 * DEG, 'Solo12 did not stand up again.', [base().p[2], tilt() / DEG, solo.falls]);
            results.push({ test: 'Leg motors off / on', sunkMm: round(low * 1000, 1), standMm: round(base().p[2] * 1000, 1), putBack: solo.falls });
        }

        // Manual steering: forward along the open side of the field, then a turn on the spot.
        {
            fresh(false);
            soloRobot.teleport(RobotMath.T(RobotMath.Rz(-Math.PI / 2), [1.4, 1.0, 0.24]));
            advance(1.5);
            setSoloMode('manual');
            const p0 = base().p, yaw0 = solo.attitude(base().R).yaw;
            solo.manual = { forward: 1, turn: 0 };
            let maxTilt = 0, commanded = 0;
            advance(4, function () { maxTilt = Math.max(maxTilt, tilt()); commanded += solo.v * TIME_STEP; });
            const p1 = base().p;
            const forward = (p1[0] - p0[0]) * Math.cos(yaw0) + (p1[1] - p0[1]) * Math.sin(yaw0);
            const sideways = Math.abs(-(p1[0] - p0[0]) * Math.sin(yaw0) + (p1[1] - p0[1]) * Math.cos(yaw0));
            solo.manual = { forward: 0, turn: 1 };
            let turned = 0, turnCommanded = 0, last = solo.attitude(base().R).yaw;
            advance(3, function () {
                const yaw = solo.attitude(base().R).yaw;
                turned += RobotMath.wrap(yaw - last);
                last = yaw;
                turnCommanded += solo.w * TIME_STEP;
                maxTilt = Math.max(maxTilt, tilt());
            });
            solo.manual = { forward: 0, turn: 0 };
            check(forward > 0.8 * commanded && sideways < 0.2 && solo.falls === 0, 'Solo12 did not walk forward.', [forward, commanded, sideways]);
            check(turned > 0.7 * turnCommanded, 'Solo12 did not turn left.', [turned, turnCommanded]);
            check(maxTilt < 8 * DEG, 'Solo12 tilted too far while walking.', maxTilt / DEG);
            results.push({ test: 'Manual walk', forwardM: round(forward, 2), commandedM: round(commanded, 2), sidewaysM: round(sideways, 2), turnedDeg: round(turned / DEG, 0), turnCommandedDeg: round(turnCommanded / DEG, 0), maxTiltDeg: round(maxTilt / DEG, 1) });
        }

        // Patrol: how steady the body is and how well the feet follow their targets.
        {
            fresh(true);
            advance(2);
            const body = soloRobot.link('base_link').body.body;
            let n = 0, roll2 = 0, pitch2 = 0, vz2 = 0, along = 0, commanded = 0, footError = 0, feet = 0, worstTilt = 0;
            advance(20, function () {
                const b = base(), a = solo.attitude(b.R), v = body.getLinearVelocity(), inverse = RobotMath.Tinv(b);
                n++;
                roll2 += a.roll * a.roll;
                pitch2 += a.pitch * a.pitch;
                vz2 += v.y * v.y;
                worstTilt = Math.max(worstTilt, Math.abs(a.roll), Math.abs(a.pitch));
                along += (v.x * Math.cos(a.yaw) + v.z * Math.sin(a.yaw)) * TIME_STEP;
                commanded += solo.v * TIME_STEP;
                for (const leg of solo.legs) {
                    footError += RobotMath.len(RobotMath.sub(RobotMath.Tpt(inverse, soloRobot.pose(leg.name + '_FOOT').p), leg.target));
                    feet++;
                }
            });
            const rollRms = Math.sqrt(roll2 / n), pitchRms = Math.sqrt(pitch2 / n);
            check(rollRms < 1.5 * DEG && pitchRms < 1.5 * DEG && worstTilt < 6 * DEG && along > 0.85 * commanded && footError / feet < 0.006 && solo.falls === 0,
                'Solo12 did not patrol steadily.', [rollRms / DEG, pitchRms / DEG, worstTilt / DEG, along, commanded, footError / feet]);
            results.push({ test: 'Patrol', rollRmsDeg: round(rollRms / DEG, 2), pitchRmsDeg: round(pitchRms / DEG, 2), worstTiltDeg: round(worstTilt / DEG, 1),
                verticalSpeedRmsMm: round(Math.sqrt(vz2 / n) * 1000, 0), walkedM: round(along, 2), commandedM: round(commanded, 2), footErrorMm: round(footError / feet * 1000, 1) });
        }

        // The suction cup: the cube follows the cup while it is held, and stays where it is put.
        let firstPyramid;
        {
            fresh(true);
            let lift = null, worstGap = 0;
            const seconds = advance(60, function () {
                if (grip && lift === null) {
                    lift = { cube: grip.cube, z0: cubeState(cubes[grip.cube]).p[2] };
                }
                if (grip && lift && grip.cube === lift.cube) {
                    const s = cubeState(cubes[grip.cube]), tip = tipNow().p;
                    worstGap = Math.max(worstGap, Math.abs(tip[2] - s.p[2] - CUBE / 2));
                    lift.top = Math.max(lift.top || 0, s.p[2]);
                }
                return task.stats.pyramids === 1;
            });
            check(lift && lift.top - lift.z0 > 0.25 && worstGap < 0.005, 'The cube did not follow the suction cup.', [lift, worstGap]);
            check(task.stats.pyramids === 1 && task.towerCount(cubes.map(cubeState)) === 6, 'The UR5 did not build the pyramid in 60 s.', [seconds, task.stats]);
            firstPyramid = { seconds: seconds, picks: task.stats.picks, missed: task.stats.missed, respawns: task.stats.respawns };
            results.push({ test: 'Suction cup', liftedMm: round((lift.top - lift.z0) * 1000, 0), worstCupGapMm: round(worstGap * 1000, 2) });
            results.push({ test: 'Pyramid', seconds: round(seconds, 1), picks: firstPyramid.picks, missed: firstPyramid.missed, respawns: firstPyramid.respawns, soloFalls: solo.falls });
        }

        // Solo12 is called, runs through the pyramid, and the arm starts again.
        {
            let called = null, knocked = null;
            const seconds = advance(60, function () {
                if (called === null && task.stats.calls === 1) {
                    called = physicsTicks * TIME_STEP;
                }
                if (called !== null && knocked === null && task.towerCount(cubes.map(cubeState)) < 3) {
                    knocked = physicsTicks * TIME_STEP;
                }
                return knocked !== null && task.status.indexOf('Stacking') === 0;
            });
            check(called !== null && knocked !== null && task.status.indexOf('Stacking') === 0 && solo.falls === 0,
                'Solo12 did not run through the pyramid, or the arm did not start again.', [called, knocked, task.status, solo.falls]);
            results.push({ test: 'Run through', calledAtS: round(called, 1), knockedAtS: round(knocked, 1), restartAfterS: round(seconds, 1), soloFalls: solo.falls });
        }

        // Balls fall, bounce and are cleared after their time.
        {
            fresh(false);
            const ball = dropBall(0.9, 0.0, 0.6);
            let lowest = 1, bounce = 0, down = false;
            advance(2, function () {
                const y = ball.mesh.position.y;
                if (y < lowest) {
                    lowest = y;
                    down = true;
                }
                if (down && y > lowest + 0.005) {
                    bounce = Math.max(bounce, y);
                }
            });
            check(lowest < 0.07 && bounce > 0.08, 'The ball did not bounce on the floor.', [lowest, bounce]);
            advance(13);
            check(balls.length === 0, 'The ball was not cleared.', balls.length);
            results.push({ test: 'Balls', lowestMm: round(lowest * 1000, 0), bounceTopMm: round(bounce * 1000, 0) });
        }

        // Pause and single steps.
        {
            fresh(true);
            advance(0.5);
            setPaused(true);
            const ticks = physicsTicks;
            scene.render();
            check(physicsTicks === ticks, 'A paused frame advanced the simulation.');
            stepOnce();
            stepOnce();
            check(paused && !scene.physicsEnabled && physicsTicks === ticks + 2, 'Step did not advance by one tick.', physicsTicks - ticks);
            setPaused(false);
            results.push({ test: 'Pause and step', ticks: physicsTicks - ticks });
        }

        // Reset leaves nothing behind, with and without the physics shapes and a held cube.
        {
            let state = null;
            for (let i = 0; i < 4; i++) {
                fresh(true);
                setPhysicsShapes(i % 2 === 1);
                dropBall(0.9, 0.3, 0.6);
                advance(i === 3 ? 3 : 1);
                updateReadouts();
                fresh(true);
                const now = JSON.stringify(counts());
                state = state || now;
                check(state === now, 'Reset leaked objects.', [i, state, now]);
            }
            setDemo(false);
            setSoloMode('manual');
            setPhysicsShapes(true);
            document.getElementById('solo-power').click();
            document.getElementById('reset').click();
            check(autoDemo && !paused && physicsTicks === 0 && !shapesVisible && solo.mode === 'auto' && document.getElementById('solo-power').checked &&
                document.getElementById('demo').checked && !document.getElementById('shapes').checked && document.getElementById('solo-mode').value === 'auto',
            'Reset did not restore the initial state.');
            results.push({ test: 'Reset', objects: state });
        }
        console.table(results);
        return results;
    } finally {
        fresh(true);
        engine.runRenderLoop(function () { scene.render(); });
    }
}
