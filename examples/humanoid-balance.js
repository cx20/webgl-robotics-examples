// Lateral balance of the Humanoid Robot without the planar guide, shared by
// the four stacks. It only plans joint angles and never pushes the body. It
// works in the frame of the walking task: +Z forward, +X right, +Y up
// (left-handed).
//
// The hips are farther apart than a sole is wide, so on one foot the weight
// lies beside the sole and the robot tips over. A roll joint in every hip and
// ankle lets both legs lean to one side while the torso and the soles stay
// level. The walk then needs
//
// 1. a sway that is planned ahead: the point of the floor that carries the
//    robot has to be under the stance sole before the other foot leaves the
//    floor, and an inverted pendulum gives the path of the centre of mass;
// 2. levelling: the hips and ankles of the standing feet turn against the
//    measured pitch and roll of the torso;
// 3. an answer to pushes. The capture point is the place on the floor over
//    which the robot would come to rest: the centre of mass plus its velocity
//    times sqrt(height / g). Its distance from the planned one tells how far a
//    push has thrown the robot off. Small distances are taken back by moving
//    the point that carries the robot inside the soles. Where that is not
//    enough the swing foot lands somewhere else and at another time.
const HumanoidBalance = (function () {
    const GRAVITY = 9.81;
    const PLAN_STEP = 1 / 240;
    const defaults = {
        // Distance (m) of the planned support point from the centre line. The
        // sole reaches from 60 to 210 mm. With 0.125 the weight still left the
        // sole for a moment at the start and the end of a swing with Ammo.js.
        support: 0.13,
        // Time (s) from the start of the sway to the first lift-off, and the
        // part of it in which the support point moves under the first stance
        // foot.
        leanSeconds: 1.2,
        leanShift: 0.7,
        // Time (s) that the plan goes on after the last landing.
        tailSeconds: 2.4,
        // Ankle rate per torso angle (1/s) and per its rate, and hip rate per
        // torso angle (1/s).
        level: 3,
        levelRate: 0.7,
        hipLevel: 3,

        // Answer to pushes inside the soles, and with the swing foot. The tests
        // turn them off to compare.
        feedback: true,
        step: true,
        // Shift of the support point per error of the capture point, and how
        // close (m) it may come to the edges of the soles.
        gain: 1.6,
        edge: { x: 0.015, z: 0.03 },
        // The measured velocity passes a filter (1/s). The commanded velocity
        // gives way (1/s) to a difference above `yieldFrom` (m/s).
        filter: 50,
        yield: 30,
        yieldFrom: 0.07,
        // The commanded places of the centre of mass and of the feet drift to
        // the measured ones (1/s), the former from a difference (m) on.
        follow: 10,
        followFrom: 0.005,
        relatch: 20,
        // After the walk, feet within this distance (m) of their commanded places
        // are left alone. Without it the robot crept along by 0.9 mm/s with Havok.
        rest: 0.005,
        // The foothold changes when the capture point is off by `trigger` (m)
        // and would be off by more than `stepFrom` at the landing. The foot
        // leaves out the first `spare` metres, which the soles can take back.
        trigger: 0.05,
        stepFrom: { x: 0.04, z: 0.1 },
        spare: { x: 0.03, z: 0.08 },
        // Speed (m/s) at which a foothold moves, limits of the swing (s) and
        // change of its pace (1/s^2). A faster change pushed the robot over.
        stepRate: 1.5,
        shortestSwing: 0.3,
        longestSwing: 1,
        soonest: 0.18,
        fixed: 0.05,
        paceChange: 10,
        // A foot that lands early finds the floor before its leg is at full
        // length. The leg stretches the rest at this rate (1/s). At once, the leg
        // kicked the robot off the floor.
        stretch: 20,
        // Distances (m) between the feet. The legs do not collide with each
        // other, so a foot must not cross to the other side. The feet of a robot
        // that falls came up to 31 mm closer than the smallest distance here,
        // and a sole is 150 mm wide.
        narrowest: 0.22,
        widest: 0.5,
        longest: 0.4,
        // Longest leg (m, hip to ankle). The hips sink for a wide stance.
        longestLeg: 0.785,
        // Both feet stay down until the capture point is this close (m), but
        // not longer than `longestHold` (s).
        steady: 0.05,
        longestHold: 2,

        // Pushes on the torso at given times: { time, x, z } in s and N s.
        pushes: []
    };
    // A push is a constant force on the centre of the torso for this time (s).
    const PUSH_SECONDS = 0.1;
    // Lean of the torso (rad) from which the robot does not come back.
    const FALLEN = 0.35;

    function clamp(value, minimum, maximum) {
        return Math.min(Math.max(value, minimum), maximum);
    }

    // Pitch (nose down), roll (right side up) and yaw (to the right) in rad.
    // Pitch and roll are the lean of the torso along and across its heading.
    function attitude(q) {
        const yaw = Math.atan2(2 * (q.x * q.z + q.w * q.y), 1 - 2 * (q.x * q.x + q.y * q.y));
        const up = { x: 2 * (q.x * q.y - q.w * q.z), z: 2 * (q.y * q.z + q.w * q.x) };
        const c = Math.cos(yaw);
        const s = Math.sin(yaw);
        return {
            pitch: Math.asin(clamp(up.z * c + up.x * s, -1, 1)),
            roll: -Math.asin(clamp(up.x * c - up.z * s, -1, 1)),
            yaw: yaw
        };
    }

    // Place and velocity of the centre of mass along the floor.
    function centre(bodies) {
        const sum = { x: 0, z: 0, vx: 0, vz: 0 };
        let mass = 0;
        for (const body of bodies) {
            mass += body.mass;
            sum.x += body.mass * body.position.x;
            sum.z += body.mass * body.position.z;
            sum.vx += body.mass * body.velocity.x;
            sum.vz += body.mass * body.velocity.z;
        }
        for (const key in sum) sum[key] /= mass;
        return sum;
    }

    // Offset (m) of the support point from the centre line, `time` seconds
    // after the first lift-off. The left foot swings first, so the right one
    // carries the robot.
    function supportPoint(time, walk, settings) {
        const period = walk.swing + walk.shift;
        function side(step) {
            return step >= walk.steps ? 0 : (step % 2 ? -1 : 1) * settings.support;
        }
        if (time < 0) {
            return side(0) * clamp(1 + time / settings.leanShift, 0, 1);
        }
        const step = Math.floor(time / period);
        const shifted = clamp((time - step * period - walk.swing) / walk.shift, 0, 1);
        return side(step) + (side(step + 1) - side(step)) * shifted;
    }

    // Path of the centre of mass c of an inverted pendulum of `height` over
    // the support point p: p = c - height / g * c''. It starts and ends at
    // rest on the centre line. Solved for all samples at once.
    function planSway(walk, settings, height) {
        const start = -settings.leanSeconds;
        const end = walk.steps * (walk.swing + walk.shift) - walk.shift + settings.tailSeconds;
        const count = Math.round((end - start) / PLAN_STEP);
        const stiffness = PLAN_STEP * PLAN_STEP * GRAVITY / height;
        const upper = new Float64Array(count + 1);
        const right = new Float64Array(count + 1);
        const path = new Float64Array(count + 1);
        for (let i = 1; i < count; i++) {
            const divisor = 2 + stiffness - upper[i - 1];
            upper[i] = 1 / divisor;
            right[i] = (stiffness * supportPoint(start + i * PLAN_STEP, walk, settings) + right[i - 1]) / divisor;
        }
        for (let i = count - 1; i > 0; i--) {
            path[i] = right[i] + upper[i] * path[i + 1];
        }
        return function (time) {
            const position = clamp((time - start) / PLAN_STEP, 0, count);
            const index = Math.min(Math.floor(position), count - 1);
            return path[index] + (path[index + 1] - path[index]) * (position - index);
        };
    }

    function smootherstep(t) {
        return t * t * t * (t * (6 * t - 15) + 10);
    }

    // The part of a value that is beyond a limit on either side of zero.
    function beyond(value, limit) {
        return Math.sign(value) * Math.max(Math.abs(value) - limit, 0);
    }

    function pair() {
        return [{ x: 0, z: 0, lift: 0 }, { x: 0, z: 0, lift: 0 }];
    }

    // robot: { hipToAnkle, link, hipSide, sole: { x, z }, ankleHeight,
    // torsoHeight, masses: { torso, hip, thigh, shin, ankle, sole } }. `link`
    // is the length of the thigh and of the shin, `hipSide` the distance of a
    // hip from the middle and `sole` half the size of a sole. The masses after
    // the torso are those of one leg; hip and ankle are brackets between the
    // two axes, where a stack needs them.
    // walk: { steps, swing, shift }.
    function create(robot, walk, options) {
        const settings = Object.assign({}, defaults, options);
        const masses = Object.assign({ hip: 0, ankle: 0 }, robot.masses);
        const half = robot.hipToAnkle / 2;
        // Height above the ankle and mass of every part. The knee is halfway up.
        const parts = [[robot.torsoHeight - robot.ankleHeight, masses.torso],
            [2 * half, 2 * masses.hip], [1.5 * half, 2 * masses.thigh], [half / 2, 2 * masses.shin],
            [0, 2 * (masses.ankle + masses.sole)]];
        let mass = 0;
        let height = robot.ankleHeight;
        let moved = 0;
        for (const part of parts) {
            mass += part[1];
        }
        for (const part of parts) {
            height += part[0] * part[1] / mass;
            // A leaning leg moves its parts by their share of the hip height.
            moved += Math.min(part[0] / robot.hipToAnkle, 1) * part[1] / mass;
        }
        const omega = Math.sqrt(GRAVITY / height);
        const sway = planSway(walk, settings, height);
        function swaySpeed(time) {
            return (sway(time + PLAN_STEP) - sway(time - PLAN_STEP)) / (2 * PLAN_STEP);
        }
        const kneeShare = (masses.thigh + masses.shin) / 2 / mass;
        const footShare = (1 - moved) / 2;
        const side = [-robot.hipSide, robot.hipSide];
        const state = { time: -settings.leanSeconds, center: 0, support: 0, hips: 0, pitch: 0, roll: 0, yaw: 0,
            // Error of the capture point, the same at the next landing, and the
            // change of the foothold, all in m.
            error: { x: 0, z: 0 }, ahead: { x: 0, z: 0 }, shift: { x: 0, z: 0 },
            capture: { x: 0, z: 0 }, adjusted: 0, push: null };
        // Commanded places on the floor: ankles, centre of mass (with speed).
        const feet = [{ x: side[0], z: 0 }, { x: side[1], z: 0 }];
        const body = { x: 0, z: 0 };
        const speed = { x: 0, z: 0 };
        const drift = { x: 0, z: 0 };
        // Foot targets under the hips, now and before the present step.
        const legs = pair();
        const before = pair();
        const wish = { landing: walk.swing, earliest: 0, pace: 1 / walk.swing, start: null };
        let base = 1;
        let count = 0;
        let phase = '';
        let plannedZ = null;
        let crouch = 0;
        const short = [0, 0];
        let knees = 2 * kneeBulge(robot.hipToAnkle);

        // Forward offset of the centre of mass by a bent knee.
        function kneeBulge(length) {
            return kneeShare * Math.sqrt(Math.max(robot.link * robot.link - length * length / 4, 0));
        }

        // Foot targets under the hips that put the centre of mass at `body`.
        function pose(out, task) {
            const hipX = (body.x - footShare * (feet[0].x + feet[1].x)) / moved;
            const hipZ = (body.z - footShare * (feet[0].z + feet[1].z) - knees) / moved;
            for (let i = 0; i < 2; i++) {
                out[i].x = feet[i].x - side[i] - hipX;
                out[i].z = feet[i].z - hipZ;
                out[i].lift = task ? task.targets[i].lift + crouch + short[i] : legs[i].lift;
            }
        }

        // Place of the centre of mass that the task and the sway plan, seen
        // from the foot that landed last.
        function planned(task) {
            const targets = task.targets;
            let forward = 0;
            for (const target of targets) {
                forward += kneeBulge(Math.hypot(target.z, robot.hipToAnkle - target.lift)) + footShare * target.z;
            }
            return { x: feet[base].x - side[base] + state.center, z: feet[base].z - targets[base].z + forward };
        }

        // A foot has landed: it carries the plan from here on.
        function startPhase(task) {
            if (task.count !== count) {
                count = task.count;
                base = (count - 1) % 2;
                plannedZ = null;
                state.shift.x = state.shift.z = 0;
            }
            if (task.phase === 'Swing') {
                wish.landing = walk.swing;
                wish.earliest = settings.shortestSwing;
                wish.pace = 1 / walk.swing;
                wish.start = null;
                task.progress = 0;
            }
            phase = task.phase;
        }

        // Follows the plan, takes back errors of the capture point inside the
        // soles and chooses the foothold of the swing foot.
        function react(dt, task, measured) {
            if (task.phase !== phase) startPhase(task);
            const swing = task.phase === 'Swing' ? task.swing : -1;
            const from = measured.feet[base].position;
            const yaw = attitude(measured.rotation).yaw;
            const cos = Math.cos(yaw);
            const sin = Math.sin(yaw);
            // The legs have no joint to turn, so the plan turns with the robot:
            // measured places are seen from the foot that landed last, along
            // the heading of the torso.
            function along(x, z) {
                return { x: x * cos - z * sin + feet[base].x, z: x * sin + z * cos + feet[base].z };
            }
            const sum = centre(measured.bodies);
            const now = along(sum.x - from.x, sum.z - from.z);
            now.vx = sum.vx * cos - sum.vz * sin;
            now.vz = sum.vx * sin + sum.vz * cos;
            const free = measured.feet[1 - base].position;
            const beside = along(free.x - from.x, free.z - from.z);
            const plan = planned(task);
            const planSpeed = { x: task.phase === 'Stand' ? 0 : swaySpeed(state.time),
                z: plannedZ === null ? task.speed : (plan.z - plannedZ) / dt };
            plannedZ = plan.z;
            const pull = { x: omega * omega * (state.center - state.support), z: 0 };
            const carry = { x: plan.x + state.support - state.center, z: plan.z };
            if (task.phase === 'Shift' && task.phaseTime > walk.shift + dt / 2) {
                // Waiting for a lift-off: rest at the planned capture point.
                plan.x += planSpeed.x / omega;
                carry.x = plan.x;
                planSpeed.x = pull.x = 0;
            }
            if (task.time <= 1.5 * dt) Object.assign(body, plan);
            const slack = task.phase === 'Complete' ? settings.rest : 0;

            // Take over the measured places. This is no motion, so it adds
            // nothing to the joint speeds.
            for (const a of ['x', 'z']) {
                if (!settings.feedback) continue;
                if (swing < 0) {
                    feet[1 - base][a] += Math.min(1, settings.relatch * dt) * beyond(beside[a] - feet[1 - base][a], slack);
                }
                body[a] += Math.min(1, settings.follow * dt) * beyond(now[a] - body[a], settings.followFrom);
            }
            pose(before, null);

            let left = Math.max(wish.landing - task.phaseTime, 0);
            const late = Math.max(walk.swing - task.phaseTime, 0);
            for (const a of ['x', 'z']) {
                drift[a] += Math.min(1, settings.filter * dt) * (now['v' + a] - planSpeed[a] - drift[a]);
                const offset = now[a] - plan[a];
                const error = offset + drift[a] / omega;
                state.error[a] = error;
                // The support point stays inside the soles on the floor.
                const reach = robot.sole[a] - settings.edge[a];
                const first = feet[swing < 0 ? 0 : 1 - swing][a];
                const second = feet[swing < 0 ? 1 : 1 - swing][a];
                const point = clamp(carry[a] + settings.gain * error,
                    Math.min(first, second) - reach, Math.max(first, second) + reach);
                if (settings.feedback) {
                    speed[a] += dt * (pull[a] + omega * omega * (offset - point + carry[a])) +
                        Math.min(1, settings.yield * dt) * beyond(drift[a] + planSpeed[a] - speed[a], settings.yieldFrom);
                    body[a] += dt * speed[a];
                } else {
                    body[a] = plan[a];
                    speed[a] = planSpeed[a];
                }
                if (swing < 0 || !settings.step) continue;
                // The capture point runs away from the support point by
                // exp(omega t). Where will it be when the foot lands?
                if (a === 'x') {
                    const goal = plan.x - state.center + sway(state.time + late) + swaySpeed(state.time + late) / omega;
                    const here = plan.x + planSpeed.x / omega + error;
                    if (task.adjusted && left > settings.fixed) {
                        // Land when it reaches its planned place: sooner after
                        // a push to the swing side, later after one away.
                        const growth = (goal - point) / (here - point);
                        left = Math.max(clamp(task.phaseTime + (growth > 1 ? Math.log(growth) / omega : 0),
                            wish.earliest, settings.longestSwing) - task.phaseTime, 0);
                        wish.landing = task.phaseTime + left;
                    }
                    state.ahead.x = point + (here - point) * Math.exp(omega * left) - goal;
                } else {
                    const taken = point - carry.z;
                    state.ahead.z = task.speed * (left - late) + taken + (error - taken) * Math.exp(omega * left);
                }
            }
            // Where the page draws it.
            state.capture.x = sum.x + sum.vx / omega;
            state.capture.z = sum.z + sum.vz / omega;
            if (swing >= 0 && settings.step) chooseFoothold(dt, task, left);
            if (swing >= 0) moveSwingFoot(task, swing);

            // Lower the hips when a wide stance needs longer legs.
            let sink = 0;
            for (let i = 0; i < 2; i++) {
                if (!settings.feedback || i === swing && task.progress < 0.5) continue;
                const across = Math.hypot(before[i].x, before[i].z);
                sink = Math.max(sink, robot.hipToAnkle - Math.sqrt(Math.max(settings.longestLeg ** 2 - across * across, 0.3)));
            }
            crouch += Math.min(1, 15 * dt) * (sink - crouch);
            for (let i = 0; i < 2; i++) short[i] -= Math.min(1, settings.stretch * dt) * short[i];
            pose(legs, task);
            knees = 0;
            for (const leg of legs) knees += kneeBulge(Math.hypot(leg.x, leg.z, robot.hipToAnkle - leg.lift));

            if (swing < 0 && settings.step) {
                const steady = Math.hypot(state.error.x, state.error.z) < settings.steady;
                task.hold = !steady && task.phaseTime < settings.longestHold;
                if (steady && task.phase === 'Shift') task.adjusted = false;
            }
        }

        function chooseFoothold(dt, task, left) {
            const off = state.ahead;
            if (!task.adjusted && task.progress < 0.8 && Math.hypot(state.error.x, state.error.z) > settings.trigger &&
                (Math.abs(off.x) > settings.stepFrom.x || Math.abs(off.z) > settings.stepFrom.z)) {
                task.adjusted = true;
                wish.earliest = Math.max(settings.shortestSwing, task.phaseTime + settings.soonest);
                task.progress = task.phaseTime / walk.swing;
                state.adjusted++;
            }
            if (!task.adjusted) {
                task.progress = Math.min(task.phaseTime / walk.swing, 1);
                return;
            }
            if (left > settings.fixed) {
                for (const a of ['x', 'z']) {
                    state.shift[a] += clamp(beyond(off[a], settings.spare[a]) - state.shift[a],
                        -settings.stepRate * dt, settings.stepRate * dt);
                }
            }
        }

        // Progress of a changed swing, for the next step of the task.
        function advance(dt, task, measured) {
            const pace = (1 - task.progress) / Math.max(wish.landing - task.phaseTime, dt);
            wish.pace = clamp(pace, wish.pace - settings.paceChange * dt, wish.pace + settings.paceChange * dt);
            const touched = task.leftGround && task.progress > 0.6 && measured.feet[task.swing].contact;
            if (touched && task.progress < 1) short[task.swing] = task.targets[task.swing].lift;
            task.progress = touched ? 1 : Math.min(task.progress + wish.pace * dt, 1);
        }

        // From the place where the foot stood to the chosen foothold.
        function moveSwingFoot(task, swing) {
            const other = feet[1 - swing];
            const goal = { x: feet[base].x - side[base] + side[swing],
                z: feet[base].z - task.targets[base].z + task.targets[swing].z };
            if (!wish.start) wish.start = { x: feet[swing].x - goal.x, z: feet[swing].z - goal.z };
            const part = smootherstep(clamp((task.progress - 0.1) / 0.8, 0, 1));
            const outward = swing ? 1 : -1;
            const x = goal.x + wish.start.x * (1 - part) + state.shift.x * part;
            const z = goal.z + wish.start.z * (1 - part) + state.shift.z * part;
            feet[swing].x = other.x + outward * clamp(outward * (x - other.x), settings.narrowest, settings.widest);
            feet[swing].z = other.z + clamp(z - other.z, -settings.longest, settings.longest);
        }

        // Plans the next step of the simulation. The sway follows the phases of
        // the task, so it waits when a landing is late.
        // measured: { bodies: [{ mass, position, velocity }], feet: [{ position,
        // contact }], rotation, spin }, the last two of the torso.
        function update(dt, task, measured) {
            const period = walk.swing + walk.shift;
            if (task.phase === 'Stand') {
                state.time = -settings.leanSeconds;
            } else if (task.phase === 'Lean') {
                state.time = task.phaseTime - settings.leanSeconds;
            } else if (task.phase === 'Swing') {
                state.time = task.count * period + Math.min(task.phaseTime, walk.swing);
            } else if (task.phase === 'Shift') {
                state.time = (task.count - 1) * period + walk.swing + Math.min(task.phaseTime, walk.shift);
            } else if (task.phase !== 'Failed') {
                state.time += dt;
            }
            state.center = sway(state.time);
            state.support = task.phase === 'Stand' ? 0 : supportPoint(state.time, walk, settings);
            state.hips = state.center / moved;
            if (task.phase !== 'Failed') {
                react(dt, task, measured);
                if (task.phase === 'Swing' && task.adjusted) advance(dt, task, measured);
            }
            const levels = level(measured.rotation, measured.spin);
            // The task has ended by then, but the robot can still be pushed over.
            if (task.phase === 'Complete' && Math.max(Math.abs(state.roll), Math.abs(state.pitch)) > FALLEN) {
                task.fail('Robot tipped over after the walk');
            }
            return levels;
        }

        function push(x, z) {
            state.push = { x: x, z: z, left: PUSH_SECONDS };
        }

        // Impulse (N s) of a push in this step of the simulation, or null.
        function impulse(dt, task) {
            for (const planned of settings.pushes) {
                const ended = task.phase === 'Complete' || task.phase === 'Failed';
                if (!ended && task.time >= planned.time && task.time - dt < planned.time) push(planned.x, planned.z);
            }
            const now = state.push;
            if (!now) return null;
            const part = Math.min(dt, now.left) / PUSH_SECONDS;
            now.left -= dt;
            if (now.left < dt / 2) state.push = null;
            return { x: now.x * part, z: now.z * part };
        }

        // Angle and speed of every joint of a leg, without the position error
        // that the page adds. `levels` comes from update().
        function joints(i, dt, levels, contact, legAngles) {
            const now = angles(legs[i], legAngles);
            const last = angles(before[i], legAngles);
            const result = {};
            for (const name in now) {
                result[name] = { angle: now[name], speed: (now[name] - last[name]) / dt + (contact ? levels[name] : 0) };
            }
            return result;
        }

        // Joint angles (rad) of a leg. legAngles(z, lift) solves the leg in
        // its own plane, which the roll joints lean to the side.
        function angles(target, legAngles) {
            const down = robot.hipToAnkle - target.lift;
            const lean = Math.atan2(target.x, down);
            const pitch = legAngles(target.z, robot.hipToAnkle - Math.hypot(target.x, down));
            return { hipRoll: lean, hip: pitch[0], knee: pitch[1], ankle: pitch[2], ankleRoll: -lean };
        }

        // Measures the torso: rotation (quaternion) and angular velocity in
        // the frame of the task. Returns the speeds (rad/s) to add to the
        // motors of the standing legs.
        function level(rotation, velocity) {
            Object.assign(state, attitude(rotation));
            const c = Math.cos(state.yaw);
            const s = Math.sin(state.yaw);
            return {
                hip: settings.hipLevel * state.pitch,
                hipRoll: settings.hipLevel * state.roll,
                knee: 0,
                ankle: settings.level * state.pitch + settings.levelRate * (velocity.x * c - velocity.z * s),
                ankleRoll: settings.level * state.roll + settings.levelRate * (velocity.z * c + velocity.x * s)
            };
        }

        return { settings: settings, state: state, height: height, moved: moved, mass: mass,
            update: update, joints: joints, angles: angles, push: push, impulse: impulse };
    }

    // Pushes of the scenario "pushed-walk": to the left while the left foot
    // swings, and to the right while the right foot swings.
    const pushedWalk = [{ time: 1.85, x: -4, z: 0 }, { time: 4.85, x: 3, z: 0 }];

    // The push buttons of the page. `balance` is null in the guided scenarios.
    function setupPushes(balance) {
        document.getElementById('push-trial').hidden = !balance;
        const strength = document.getElementById('push-strength');
        const label = document.getElementById('push-label');
        strength.oninput = function () {
            label.textContent = Number(strength.value).toFixed(1) + ' N·s';
        };
        strength.oninput();
        for (const button of document.querySelectorAll('[data-push]')) {
            const direction = button.dataset.push.split(',').map(Number);
            button.onclick = function () {
                if (balance) balance.push(direction[0] * strength.value, direction[1] * strength.value);
            };
        }
    }

    function showPushes(balance) {
        document.getElementById('capture').textContent = balance
            ? (balance.state.error.x * 1000).toFixed(0) + ' / ' + (balance.state.error.z * 1000).toFixed(0) + ' mm' : '–';
        document.getElementById('footholds').textContent = balance ? balance.state.adjusted : '–';
    }

    return { create: create, attitude: attitude, defaults: defaults, pushedWalk: pushedWalk,
        setupPushes: setupPushes, showPushes: showPushes };
})();
