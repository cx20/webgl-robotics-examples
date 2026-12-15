// The task of the UR5 arm in the Robot Lab sample: pick cubes with a suction
// cup and stack them into a pyramid of 3 + 2 + 1 at the build place. When the
// pyramid stands it calls the quadruped to run through it; if the quadruped
// cannot come, or no progress is made for a while, the arm sweeps the tower
// over itself. Then it starts again.
//
// The task plans from measured cube poses only, moves the tool tip along
// smooth paths in cylinder coordinates around the arm, and turns the tip pose
// into joint angle targets with 6-DOF damped least squares IK. The caller
// drives the joints toward them and does what touches the physics world
// through hooks. Frames are those of URDF (Z up). Nothing here knows the
// renderer or the physics engine.
const StackingTask = (function () {
    const M = RobotMath;
    const PLAN_SECONDS = 0.1;
    const HOVER = 0.40;          // m, height of the tip above the floor between moves
    const STALL_SECONDS = 30;    // without progress before the arm sweeps the tower
    const CALL_SECONDS = 1.5;    // the finished pyramid stands this long before the quadruped is called
    const SWEEP_SECONDS = 6;     // ... or before the arm sweeps it itself
    const SKIP_SECONDS = 8;      // a cube that could not be picked is left alone this long

    // The tool z axis straight down, turned by yaw about the vertical.
    function downR(yaw) {
        return [Math.cos(yaw), Math.sin(yaw), 0, Math.sin(yaw), -Math.cos(yaw), 0, 0, 0, -1];
    }

    // layout: { arm: [x, y, z] base, build: [x, y], supply: [x, y], cube, pitch, field: [half x, half y] }
    // chain: { joints, tip } of the arm from its base to the suction cup.
    // hooks: cubeStates(), tip(), grab(index, point), release(), respawn(index),
    //        soloNear(point, distance), soloCanCome(), callSolo(path), soloCharging()
    function create(layout, chain, q0, hooks) {
        const base = M.T(M.I3, layout.arm);
        const baseInv = M.Tinv(base);
        const cube = layout.cube;
        const slots = [[-1, 0], [0, 0], [1, 0], [-0.5, 1], [0.5, 1], [0, 2]].map(function (s) {
            return [layout.build[0] + s[0] * layout.pitch, layout.build[1], cube / 2 + s[1] * cube];
        });
        const task = {
            q: q0.slice(), queue: [], held: null, move: null, wait: 0, status: 'Waiting', fix: [0, 0, 0],
            doneFor: 0, called: false, smash: false, idle: 0, count: 0, since: 0, time: 0, planClock: 0, skip: {},
            slots: slots, autopilot: true, lastMiss: 'None', wristRisk: false,
            stats: { pyramids: 0, picks: 0, places: 0, missed: 0, cleared: 0, respawns: 0, sweeps: 0, calls: 0 }
        };
        // Start with the cup straight down above where the home pose puts it.
        const start = M.fk(chain.joints, task.q, chain.tip).T;
        for (let i = 0; i < 200; i++) {
            M.ikStep(chain.joints, task.q, chain.tip, start.p, downR(0), 0.05);
        }
        task.homeTip = { p: M.Tpt(base, start.p), yaw: 0 };
        task.cur = { p: task.homeTip.p.slice(), yaw: 0 };

        function cyl(p) {
            return { r: Math.hypot(p[0] - layout.arm[0], p[1] - layout.arm[1]), a: Math.atan2(p[1] - layout.arm[1], p[0] - layout.arm[0]), z: p[2] };
        }
        function inSlot(s, slot) {
            return s.flat && s.still && Math.hypot(s.p[0] - slot[0], s.p[1] - slot[1]) < 0.022 && Math.abs(s.p[2] - slot[2]) < 0.012;
        }
        function towerCount(states) {
            let n = 0;
            while (n < slots.length && states.some(function (s) { return inSlot(s, slots[n]); })) {
                n++;
            }
            return n;
        }
        function moveTo(p, yaw, speed, settle) {
            return { type: 'move', p: p, yaw: yaw, speed: speed || 0.55, settle: settle || 0 };
        }

        function plan() {
            const states = hooks.cubeStates();
            // A cube that left the field goes back to the supply place at once.
            states.forEach(function (s, i) {
                if (s.p[2] < -0.03 || Math.abs(s.p[0]) > layout.field[0] || Math.abs(s.p[1]) > layout.field[1]) {
                    hooks.respawn(i);
                    task.stats.respawns++;
                }
            });
            const n = towerCount(states);
            if (n !== task.count) {
                task.since = task.time;
                if (n === slots.length) {
                    task.stats.pyramids++;
                }
            }
            if (!task.autopilot) {
                task.since = task.time;
            }
            if (task.time - task.since > STALL_SECONDS && n < slots.length) {
                task.smash = true;
                task.since = task.time;
            }
            task.count = n;
            const atHome = M.len(M.sub(task.cur.p, task.homeTip.p)) < 0.01;
            const goHome = function () {
                if (!atHome) {
                    task.queue.push(moveTo([task.cur.p[0], task.cur.p[1], Math.max(task.cur.p[2], 0.42)], task.cur.yaw), moveTo(task.homeTip.p, 0));
                }
            };
            if (task.smash) {
                // Sweep the lower row toward the front in two passes, with the side of the cup.
                task.smash = false;
                task.doneFor = 0;
                task.status = 'Sweeping the tower';
                task.stats.sweeps++;
                const y0 = layout.build[1] + 0.2, y1 = layout.build[1] - 0.27, yaw = Math.PI / 2;
                for (const x of [layout.build[0] - 0.05, layout.build[0] + 0.05]) {
                    task.queue.push(moveTo([x, y0, 0.36], yaw), moveTo([x, y0, 0.05], yaw), moveTo([x, y1, 0.05], yaw, 0.8), moveTo([x, y1, 0.36], yaw));
                }
                return;
            }
            if (n === slots.length) {
                task.status = 'Pyramid done';
                if (!task.autopilot) {
                    goHome();
                    return;
                }
                task.doneFor += PLAN_SECONDS;
                if (task.doneFor > CALL_SECONDS && !task.called && hooks.soloCanCome()) {
                    task.called = true;
                    task.stats.calls++;
                    task.status = 'Pyramid done: calling Solo';
                    hooks.callSolo([[layout.build[0] + 0.04, layout.build[1] + 0.95], [layout.build[0], layout.build[1] - 0.8], [0.3, -0.85]]);
                }
                if (task.called ? !hooks.soloCharging() : task.doneFor > SWEEP_SECONDS) {
                    task.smash = true;
                }
                goHome();
                return;
            }
            task.doneFor = 0;
            task.called = false;
            if (hooks.soloCharging() && hooks.soloNear(layout.build, 0.75)) {
                task.status = 'Waiting for Solo to pass';
                goHome();
                return;
            }
            if (!task.autopilot) {
                task.status = 'Stopped';
                goHome();
                return;
            }
            const slot = slots[n];
            // Cubes to pick: still and flat on the floor, in reach, not in a slot already filled.
            // Conservative horizontal envelope of the wrist on the vertical approach.
            // Prefer a clear descent, but allow a close approach if no other cube is free.
            function wristRisk(c) {
                return states.some(function (o, j) {
                    return j !== c.i && o.p[2] > c.s.p[2] + cube * 0.5 &&
                        Math.hypot(o.p[0] - c.s.p[0], o.p[1] - c.s.p[1]) < cube * 1.6;
                });
            }
            task.wristRisk = false;
            const candidates = states.map(function (s, i) { return { i: i, s: s }; }).filter(function (c) {
                const s = c.s;
                return !(task.skip[c.i] > task.time) &&
                    s.flat && s.still && Math.abs(s.p[2] - cube / 2) < 0.012 && s.r > 0.40 && s.r < 0.83 &&
                    Math.abs(s.p[0]) < layout.field[0] - 0.1 && Math.abs(s.p[1]) < layout.field[1] - 0.1 &&
                    !slots.slice(0, n).some(function (sl) { return inSlot(s, sl); });
            });
            if (!candidates.length) {
                task.status = 'Waiting for cubes';
                task.idle += PLAN_SECONDS;
                goHome();
                // A cube out of reach goes back to the supply place.
                const lost = states.findIndex(function (s, i) {
                    // A missed grasp or a temporarily occupied slot is not a lost cube.
                    const outside = s.r <= 0.40 || s.r >= 0.83 ||
                        Math.abs(s.p[0]) >= layout.field[0] - 0.1 || Math.abs(s.p[1]) >= layout.field[1] - 0.1;
                    return outside && !(task.skip[i] > task.time) && s.still &&
                        Math.abs(s.p[0]) <= layout.field[0] && Math.abs(s.p[1]) <= layout.field[1] && s.p[2] >= -0.03 && !slots.slice(0, n).some(function (sl) { return inSlot(s, sl); });
                });
                if (task.idle > 2.5 && lost >= 0) {
                    hooks.respawn(lost);
                    task.stats.respawns++;
                    task.idle = 1.5;
                }
                return;
            }
            task.idle = 0;
            // A cube in the way of the next slot first, then the nearest.
            const block = function (c) { return Math.hypot(c.s.p[0] - slot[0], c.s.p[1] - slot[1]) < cube * 1.3 ? -1 : 0; };
            const distance = function (c) { return Math.hypot(c.s.p[0] - slot[0], c.s.p[1] - slot[1]); };
            candidates.sort(function (a, b) { return block(a) - block(b) ||
                Number(wristRisk(a)) - Number(wristRisk(b)) || distance(a) - distance(b); });
            const pick = candidates[0], s = pick.s;
            task.wristRisk = wristRisk(pick);
            // With two or more cubes in the way, the one put into the slot would come
            // down on the other: the cube picked goes to a free place on the supply
            // side instead, and the slot is tried again.
            const inTheWay = states.filter(function (o) {
                return Math.hypot(o.p[0] - slot[0], o.p[1] - slot[1]) < cube * 1.3 &&
                    !slots.slice(0, n).some(function (sl) { return inSlot(o, sl); });
            }).length;
            const target = block(pick) < 0 && inTheWay >= 2 ? freePlace(states, pick.i) : slot;
            if (target !== slot) {
                task.stats.cleared++;
            }
            // The turn that lines the edges of the cube up with the pyramid.
            let turn = M.wrap(-s.yaw);
            turn -= Math.round(turn / (Math.PI / 2)) * Math.PI / 2;
            const yawPick = Math.atan2(s.p[1] - layout.arm[1], s.p[0] - layout.arm[0]), yawPlace = yawPick + turn;
            const top = [s.p[0], s.p[1], s.p[2] + cube / 2];
            task.status = 'Stacking ' + n + ' / ' + slots.length;
            task.queue.push(
                moveTo([top[0], top[1], HOVER], yawPick),
                moveTo([top[0], top[1], top[2] + 0.03], yawPick, 0.5),
                moveTo([top[0], top[1], top[2] + 0.001], yawPick, 0.12, 0.25),
                { type: 'grab', cube: pick.i },
                moveTo([top[0], top[1], HOVER], yawPick, 0.4),
                { type: 'place', slot: target, yaw: yawPlace });
        }

        // The point on the floor near the supply place, in reach, that is farthest from every other cube.
        function freePlace(states, except) {
            let best = null, bestGap = -1;
            for (let i = -3; i <= 3; i++) {
                for (let j = -2; j <= 2; j++) {
                    const x = layout.supply[0] + i * 0.05, y = layout.supply[1] + j * 0.05;
                    const r = Math.hypot(x - layout.arm[0], y - layout.arm[1]);
                    if (r < 0.45 || r > 0.78) {
                        continue;
                    }
                    let gap = Infinity;
                    states.forEach(function (o, k) {
                        if (k !== except) {
                            gap = Math.min(gap, Math.hypot(o.p[0] - x, o.p[1] - y));
                        }
                    });
                    if (gap > bestGap) {
                        bestGap = gap;
                        best = [x, y, cube / 2];
                    }
                }
            }
            return best;
        }

        function startMove(m) {
            const a = cyl(task.cur.p), b = cyl(m.p);
            const da = M.wrap(b.a - a.a), dist = Math.hypot(b.r - a.r, b.z - a.z) + Math.abs(da) * Math.max(a.r, b.r);
            const dyaw = m.yaw - task.cur.yaw;
            task.move = {
                a: a, da: da, dr: b.r - a.r, dz: b.z - a.z, yaw0: task.cur.yaw, dyaw: dyaw, t: 0, settle: m.settle,
                dur: Math.max(0.25, dist / m.speed, Math.abs(dyaw) / 2.5), end: { p: m.p, yaw: m.yaw }
            };
        }

        function next() {
            const item = task.queue.shift();
            if (!item) {
                task.planClock += hooks.dt;
                if (task.planClock >= PLAN_SECONDS) {
                    task.planClock = 0;
                    plan();
                }
            } else if (item.type === 'move') {
                startMove(item);
            } else if (item.type === 'grab') {
                const tip = hooks.tip(), s = hooks.cubeStates()[item.cube], top = [s.p[0], s.p[1], s.p[2] + cube / 2];
                if (Math.hypot(tip[0] - top[0], tip[1] - top[1]) < 0.03 && Math.abs(tip[2] - top[2]) < 0.012) {
                    hooks.grab(item.cube, top);
                    task.held = { cube: item.cube, off: [s.p[0] - tip[0], s.p[1] - tip[1]], yaw: task.cur.yaw };
                    task.stats.picks++;
                } else {
                    // Missed, mostly because the wrist came down on the pyramid beside the
                    // cube: leave this cube alone for a while and plan again from what is
                    // measured now.
                    task.queue.length = 0;
                    task.stats.missed++;
                    const xy = Math.hypot(tip[0] - top[0], tip[1] - top[1]);
                    const dz = tip[2] - top[2];
                    task.lastMiss = (xy >= 0.03 ? 'Off centre ' + Math.round(xy * 1000) :
                        (dz > 0 ? 'Too high ' : 'Too low ') + Math.round(Math.abs(dz) * 1000)) +
                        ' mm' + (task.wristRisk ? ' · near stack' : '');
                    task.skip[item.cube] = task.time + SKIP_SECONDS;
                }
            } else if (item.type === 'place') {
                if (!task.held) {
                    task.queue.length = 0;
                    return;
                }
                // Correct for where on the cube the cup holds it.
                const d = M.Rvec(M.Rz(item.yaw - task.held.yaw), [task.held.off[0], task.held.off[1], 0]);
                const x = item.slot[0] - d[0], y = item.slot[1] - d[1], z = item.slot[2] + cube / 2;
                task.queue.unshift(moveTo([x, y, HOVER], item.yaw, 0.5), moveTo([x, y, z + 0.03], item.yaw, 0.45),
                    moveTo([x, y, z + 0.003], item.yaw, 0.1, 0.3), { type: 'release' }, { type: 'wait', t: 0.15 },
                    moveTo([x, y, z + 0.1], item.yaw, 0.4));
            } else if (item.type === 'release') {
                release();
            } else if (item.type === 'wait') {
                task.wait = item.t;
            }
        }

        function release() {
            if (task.held) {
                task.stats.places++;
            }
            hooks.release();
            task.held = null;
        }

        // One control step: returns the joint angle targets.
        function step(dt) {
            hooks.dt = dt;
            task.time += dt;
            if (!task.move && !task.wait) {
                next();
            }
            if (task.wait) {
                task.wait = Math.max(0, task.wait - dt);
            }
            const mv = task.move;
            if (mv) {
                mv.t += dt;
                const s = M.smooth(M.clamp(mv.t / mv.dur, 0, 1)), r = mv.a.r + mv.dr * s, a = mv.a.a + mv.da * s;
                task.cur = { p: [layout.arm[0] + r * Math.cos(a), layout.arm[1] + r * Math.sin(a), mv.a.z + mv.dz * s], yaw: mv.yaw0 + mv.dyaw * s };
                if (mv.t >= mv.dur) {
                    task.cur = { p: mv.end.p.slice(), yaw: mv.end.yaw };
                    const err = M.sub(task.cur.p, hooks.tip());
                    // While settling, an integral term takes out the sag of the arm under the motors.
                    if (mv.settle) {
                        for (let i = 0; i < 3; i++) {
                            task.fix[i] = M.clamp(task.fix[i] + 4 * err[i] * dt, -0.02, 0.02);
                        }
                    }
                    if (mv.t >= mv.dur + mv.settle || (!mv.settle && M.len(err) < 0.02)) {
                        task.move = null;
                    }
                }
            }
            if (!(task.move && task.move.settle)) {
                task.fix = M.scl(task.fix, 1 - 3 * dt);
            }
            const pd = M.Tpt(baseInv, M.add(task.cur.p, task.fix));
            M.ikStep(chain.joints, task.q, chain.tip, pd, downR(task.cur.yaw), 0.012);
            return task.q;
        }

        task.step = step;
        task.release = release;
        task.towerCount = towerCount;
        task.inSlot = inSlot;
        task.sweep = function () { task.smash = true; };
        return task;
    }

    return Object.freeze({ create: create, downR: downR, HOVER: HOVER });
})();
