// Footholds of the Quadruped Robot after a push, for hips with a sideways joint
// or, with `aside` off, without. It works on the targets of the gait generator
// after quadruped-balance.js and never pushes the body. Frame of the gait: +Z
// forward, +X right, +Y up (left-handed), turned with the heading of the body.
//
// 1. Giving way: after a push the body moves on over the standing feet at a
//    speed that the feet share, so they do not skid. The point that carries the
//    robot moves inside the feet on the floor and brakes the body.
// 2. Capture steps: a foot in the air lands where the body will come to rest:
//    velocity times sqrt(height / g) away from its usual place.
// 3. Recovery: after a strong push the clock of the gait stops, and the robot
//    steps with diagonal pairs until it is calm. The last two steps bring the
//    feet home, and the gait starts from rest again.
// 4. Course: the feet also step sideways and around the body to hold the
//    heading and the line of travel.
const QuadrupedFootsteps = (function () {
    const GRAVITY = 9.81;
    const PAIRS = [[0, 3], [1, 2]];
    const defaults = {
        // The tests turn these parts off to compare.
        yielding: true,
        capture: true,
        recovery: true,
        course: true,
        // Steps to the side; without them the feet move forward and back only.
        aside: true,
        // Height (m) of the centre of mass in the pendulum model.
        height: 0.8,
        // The measured velocity passes a filter (1/s). The commanded velocity
        // gives way (1/s) to a difference above a limit (m/s, rad/s): the first
        // number while the gait runs, the second while the robot recovers. The
        // gait itself rocks the body, and giving way to that made it grow.
        filter: 50,
        yieldRate: 30,
        yieldFrom: [0.45, 0.05],
        turnFrom: [0.4, 0.2],
        turnDecay: 8,
        // Decay (1/s) of the unplanned velocity while the gait runs.
        settle: 4,
        // Shift of the support point per error of the capture point.
        gain: 0.6,
        // Part of the capture point that a landing foot takes.
        captureGain: 1,
        // Capture error (m) at which the recovery starts. A trot alone rocks the
        // body, by up to 0.28 m with long steps at 0.6 Hz, and with a fixed limit
        // it stopped without a push. The limit of a walk is therefore the largest
        // error of the last two cycles times `usual` plus `beyondUsual` (m),
        // between the two numbers.
        startStanding: 0.12,
        startWalking: [0.2, 0.33],
        usual: 1.3,
        beyondUsual: 0.04,
        // Time (s) until an error counts for that limit. With 0, a push across
        // the end of a half cycle raised its own limit, and the robot stepped
        // late or not at all.
        confirm: 0.1,
        // Capture error (m), tilt (rad), turning rate (rad/s) and heading (rad)
        // at which it ends.
        calm: 0.03,
        calmTilt: 0.05,
        calmTurn: 0.2,
        calmHeading: 0.05,
        // Swing and pause (s), lift (m) of a recovery step.
        swing: 0.2,
        pause: 0.04,
        lift: 0.07,
        // A foot that finds the floor after this part of the step stands there,
        // and its leg stretches the rest at this rate (1/s). At once, the legs
        // kicked the robot off the floor.
        landing: 0.5,
        stretch: 10,
        // Change of the clock of the gait (1/s).
        clock: 8,
        // Farthest place (m) of a landing foot from its hip, longest leg (m)
        // and deepest crouch (m).
        reach: 0.42,
        longestLeg: 0.945,
        crouch: 0.15,
        // Speed sideways (1/s) and turning (1/s) per error, with limits (m/s,
        // rad/s).
        line: 0.4,
        lineLimit: 0.05,
        heading: 0.8,
        headingLimit: 0.12,
        // The same while the robot recovers, with its shorter steps.
        returning: 2,
        returningLimit: 0.5
    };

    function clamp(value, minimum, maximum) {
        return Math.min(Math.max(value, minimum), maximum);
    }

    // The part of a value that is beyond a limit on either side of zero.
    function beyond(value, limit) {
        return Math.sign(value) * Math.max(Math.abs(value) - limit, 0);
    }

    function smootherstep(t) {
        return t * t * t * (t * (6 * t - 15) + 10);
    }

    function hermite(start, end, startSlope, endSlope, t) {
        const t2 = t * t;
        const t3 = t2 * t;
        return (2 * t3 - 3 * t2 + 1) * start + (t3 - 2 * t2 + t) * startSlope +
            (-2 * t3 + 3 * t2) * end + (t3 - t2) * endSlope;
    }

    // The point of the support polygon of the feet that is nearest to `point`.
    // The feet are given in the order around the body.
    function nearestSupport(feet, point) {
        if (!feet.length) {
            return point;
        }
        let inside = feet.length > 2;
        let best = null;
        let distance = Infinity;
        for (let i = 0; i < feet.length; i++) {
            const a = feet[i];
            const b = feet[(i + 1) % feet.length];
            const ex = b.x - a.x;
            const ez = b.z - a.z;
            const part = clamp(((point.x - a.x) * ex + (point.z - a.z) * ez) / Math.max(ex * ex + ez * ez, 1e-9), 0, 1);
            const near = { x: a.x + part * ex, z: a.z + part * ez };
            const away = Math.hypot(point.x - near.x, point.z - near.z);
            if (away < distance) {
                distance = away;
                best = near;
            }
            // Clockwise seen from above: the inside is on the right.
            if (ez * (point.x - a.x) - ex * (point.z - a.z) < 0) {
                inside = false;
            }
        }
        return inside ? point : best;
    }

    // options: { geometry, legs } of QuadrupedKinematics.
    function create(options) {
        const geometry = options.geometry;
        const corners = options.legs.map(function (leg) {
            return { x: leg.x * geometry.hipX, z: leg.z * geometry.hipZ };
        });
        // Clockwise seen from above: front left, front right, rear right, rear left.
        const around = [0, 1, 3, 2];
        const down = geometry.hipHeight - geometry.footHeight;
        const settings = Object.assign({}, defaults, options.settings);
        const state = {};

        function reset() {
            Object.assign(state, {
                // Unplanned velocity (m/s) and turning rate (rad/s) of the body.
                velocity: { x: 0, z: 0 },
                turn: 0,
                aim: 0,
                measured: { x: 0, z: 0, turn: 0 },
                // Error of the capture point (m), its place on the floor.
                error: { x: 0, z: 0 },
                capture: { x: 0, z: 0 },
                crouch: 0,
                // Largest capture error of each of the last half cycles, and the
                // errors that do not count yet.
                peaks: [{ most: 0 }],
                waiting: [],
                half: 0,
                rate: 1,
                center: 0,
                recovering: false,
                ending: 0,
                // Asks the page to put the gait generator to rest.
                restart: false,
                pair: 0,
                time: 0,
                recoveries: 0,
                // Offsets (m) of the feet from the targets of the gait.
                feet: corners.map(function () {
                    return { x: 0, z: 0, swinging: false, landed: false, lift: 0, total: 0, startX: 0, startZ: 0, slopeX: 0, slopeZ: 0, share: 1, startShare: 1 };
                })
            });
        }

        function moveFoot(foot, goal, progress, seconds, speed) {
            if (!foot.swinging) {
                foot.swinging = true;
                foot.startX = foot.x;
                foot.startZ = foot.z;
                foot.slopeX = -speed.x * seconds;
                foot.slopeZ = -speed.z * seconds;
                foot.startShare = foot.share;
            }
            foot.x = hermite(foot.startX, goal.x, foot.slopeX, -speed.x * seconds, progress);
            foot.z = hermite(foot.startZ, goal.z, foot.slopeZ, -speed.z * seconds, progress);
        }

        // Changes the targets in place and adds relativeX to them.
        // gait: state of the gait generator and `pattern` its pattern;
        // sway: state of the balance control;
        // body: { x, attitude, turnRate, contacts, centre: { x, z, vx, vz } } where the
        // centre of mass is seen from the middle of the body, along the axes of
        // the world.
        function update(dt, targets, gait, pattern, frequency, sway, body) {
            const omega = Math.sqrt(GRAVITY / settings.height);
            if (state.restart) {
                // The places of the gait have changed, the feet have not moved.
                state.restart = false;
                state.feet.forEach(function (foot, i) {
                    foot.z = foot.total - targets[i].relativeZ;
                    foot.share = 1;
                });
            }
            const cos = Math.cos(body.attitude.yaw);
            const sin = Math.sin(body.attitude.yaw);
            const com = { x: body.centre.x * cos - body.centre.z * sin, z: body.centre.x * sin + body.centre.z * cos };
            const walking = Boolean(pattern) && !(gait.settled && gait.scale === 0);
            const stepping = walking || state.recovering;

            // Course: planned speed to the side and planned turning rate.
            const drive = settings.course && stepping;
            const aside = drive && settings.aside ? clamp(-settings.line * body.x, -settings.lineLimit, settings.lineLimit) : 0;
            const share = state.recovering ? settings.returning : settings.heading;
            const most = state.recovering ? settings.returningLimit : settings.headingLimit;
            const aim = drive ? clamp(-share * body.attitude.yaw, -most, most) : 0;
            state.aim += clamp(aim - state.aim, -2 * dt, 2 * dt);
            const turn = state.aim;

            // Unplanned motion of the body.
            const planned = { x: aside, z: gait.speed * state.rate + (walking && dt > 0 ? (sway.center - state.center) / dt : 0) };
            if (Math.abs(planned.z) > 1) {
                planned.z = gait.speed;
            }
            state.center = sway.center;
            const seen = {
                x: body.centre.vx * cos - body.centre.vz * sin - planned.x,
                z: body.centre.vx * sin + body.centre.vz * cos - planned.z,
                turn: body.turnRate - turn
            };
            for (const name of Object.keys(seen)) {
                state.measured[name] += (seen[name] - state.measured[name]) * Math.min(1, settings.filter * dt);
            }

            const places = targets.map(function (target, i) {
                return { x: corners[i].x + state.feet[i].x, z: corners[i].z + target.relativeZ + state.feet[i].z };
            });
            const standing = around.filter(function (i) { return !state.feet[i].swinging; });
            // How far the feet are ahead of the body. While the robot recovers,
            // they stand around its weight and not at the places of the gait.
            const middle = state.recovering ? { x: -com.x, z: -com.z } : { x: 0, z: 0 };
            for (const foot of state.recovering ? places : state.feet) {
                middle.x += foot.x / 4;
                middle.z += foot.z / 4;
            }
            const speed = state.velocity;
            const wanted = { x: com.x, z: com.z };
            for (const a of ['x', 'z']) {
                state.error[a] = state.measured[a] / omega;
                wanted[a] += speed[a] / omega + settings.gain * (speed[a] / omega - middle[a]);
            }
            if (settings.yielding) {
                const now = nearestSupport(standing.map(function (i) { return places[i]; }), wanted);
                // The planned path has its own distance from the support.
                const usual = state.recovering ? com : nearestSupport(standing.map(function (i) {
                    return { x: corners[i].x, z: corners[i].z + targets[i].relativeZ };
                }), com);
                for (const a of ['x', 'z']) {
                    speed[a] -= omega * omega * (now[a] - usual[a]) * dt;
                    speed[a] += Math.min(1, settings.yieldRate * dt) *
                        beyond(state.measured[a] - speed[a], settings.yieldFrom[state.recovering ? 1 : 0]);
                    if (!state.recovering) {
                        speed[a] -= speed[a] * Math.min(1, settings.settle * dt);
                    }
                }
                state.turn -= state.turn * Math.min(1, settings.turnDecay * dt);
                state.turn += Math.min(1, settings.yieldRate * dt) * beyond(state.measured.turn - state.turn, settings.turnFrom[state.recovering ? 1 : 0]);
            }

            // Strong pushes stop the clock of the gait.
            const off = Math.hypot(state.error.x, state.error.z);
            const tilt = Math.hypot(sway.pitch, sway.roll);
            if (settings.recovery && !state.recovering && off > startLimit(dt, walking, gait, off)) {
                startRecovery(targets);
            }
            state.rate = clamp(state.rate + (state.recovering ? -1 : 1) * settings.clock * dt, 0, 1);

            // Every standing foot moves with the floor under the body.
            const total = state.turn + turn;
            targets.forEach(function (target, i) {
                const foot = state.feet[i];
                const place = places[i];
                const flow = { x: speed.x + aside + total * place.z, z: speed.z - total * place.x };
                if (state.recovering && foot.swinging && body.contacts[i] && state.time > settings.landing * settings.swing) {
                    foot.landed = true;
                }
                const swinging = state.recovering ? PAIRS[state.pair].includes(i) && state.time < settings.swing && !foot.landed :
                    walking && !target.contactExpected;
                if (!swinging) {
                    foot.swinging = false;
                    foot.x -= flow.x * dt;
                    foot.z -= flow.z * dt;
                    foot.lift -= foot.lift * Math.min(1, settings.stretch * dt);
                    return;
                }
                const stance = state.recovering ? settings.swing + 2 * settings.pause : gait.duty / frequency;
                const goal = {
                    x: stance / 2 * (aside + turn * corners[i].z),
                    z: -stance / 2 * turn * corners[i].x
                };
                if (settings.capture) {
                    goal.x += settings.captureGain * (speed.x + state.turn * corners[i].z) / omega;
                    goal.z += settings.captureGain * (speed.z - state.turn * corners[i].x) / omega;
                }
                // While the robot recovers, its feet stand around its weight.
                if (state.recovering && !state.ending) {
                    goal.x += com.x;
                    goal.z += com.z - target.relativeZ;
                }
                const length = Math.hypot(goal.x, goal.z + target.relativeZ);
                if (length > settings.reach) {
                    goal.x *= settings.reach / length;
                    goal.z = (goal.z + target.relativeZ) * settings.reach / length - target.relativeZ;
                }
                if (state.recovering) {
                    const progress = Math.min(1, (state.time + dt) / settings.swing);
                    moveFoot(foot, goal, progress, settings.swing, flow);
                    const sine = Math.sin(Math.PI * progress);
                    if (!state.ending) {
                        foot.share = foot.startShare * (1 - smootherstep(progress));
                    }
                    foot.lift = settings.lift * sine * sine;
                } else {
                    moveFoot(foot, goal, clamp((target.phase - gait.duty) / (1 - gait.duty), 0, 1), (1 - gait.duty) / frequency, flow);
                }
            });

            if (state.recovering) {
                state.time += dt;
                if (state.time >= settings.swing + settings.pause) {
                    nextPair(off, off < settings.calm && tilt < settings.calmTilt && Math.abs(state.measured.turn) < settings.calmTurn &&
                        (!settings.course || Math.abs(body.attitude.yaw) < settings.calmHeading));
                }
            }

            let sink = 0;
            targets.forEach(function (target, i) {
                const foot = state.feet[i];
                if (!state.recovering) {
                    foot.share = 1;
                }
                if (!settings.aside) {
                    foot.x = 0;
                }
                target.relativeX = foot.x;
                target.relativeZ += foot.z;
                foot.total = target.relativeZ;
                target.lift = target.lift * foot.share + foot.lift;
                if (state.recovering) {
                    target.contactExpected = !foot.swinging;
                }
                const across = Math.hypot(target.relativeX, target.relativeZ);
                sink = Math.max(sink, down - Math.sqrt(Math.max(settings.longestLeg * settings.longestLeg - across * across, 0.01)));
            });
            state.crouch += (Math.min(sink, settings.crouch) - state.crouch) * Math.min(1, 25 * dt);
            targets.forEach(function (target) { target.lift += state.crouch; });
            state.capture.x = body.centre.x + body.centre.vx / omega;
            state.capture.z = body.centre.z + body.centre.vz / omega;
            return targets;
        }

        function forgetRocking() {
            state.peaks = [{ most: 0 }];
            state.waiting = [];
        }

        // The capture error that counts as a push.
        function startLimit(dt, walking, gait, off) {
            if (!walking) {
                forgetRocking();
                return settings.startStanding;
            }
            const half = Math.floor(gait.cycle * 2);
            if (half !== state.half) {
                state.half = half;
                state.peaks = state.peaks.slice(-4).concat({ most: 0 });
            }
            const known = state.peaks.slice(0, -1).map(function (peak) { return peak.most; });
            const usual = settings.usual * Math.max(...known, 0) + settings.beyondUsual;
            // An error counts later, but for the half cycle in which it was.
            state.waiting.push({ peak: state.peaks[state.peaks.length - 1], off: off });
            while (state.waiting.length > Math.round(settings.confirm / dt)) {
                const first = state.waiting.shift();
                first.peak.most = Math.max(first.peak.most, first.off);
            }
            return clamp(usual, settings.startWalking[0], settings.startWalking[1]);
        }

        function startRecovery(targets) {
            forgetRocking();
            state.recovering = true;
            state.recoveries++;
            state.ending = 0;
            state.time = 0;
            const lifted = [0, 1, 2, 3].filter(function (i) { return targets[i].lift > 0.02 && !targets[i].contactExpected; });
            if (lifted.length) {
                state.pair = PAIRS[0].includes(lifted[0]) ? 0 : 1;
            } else {
                // Stand on the diagonal that lies along the push.
                state.pair = state.error.x * state.error.z > 0 ? 0 : 1;
            }
            state.feet.forEach(function (foot) { foot.swinging = foot.landed = false; });
        }

        function nextPair(off, calm) {
            state.time = 0;
            state.pair = 1 - state.pair;
            state.feet.forEach(function (foot) { foot.landed = false; });
            if (state.ending && off > settings.startStanding) {
                // Pushed again: go on.
                state.ending = 0;
            } else if (state.ending) {
                state.ending++;
                if (state.ending > 2) {
                    state.recovering = false;
                    state.ending = 0;
                }
            } else if (calm) {
                // One last step for each pair, back to the places of the gait.
                state.ending = 1;
                state.restart = true;
            }
        }

        reset();
        return { settings: settings, state: state, reset: reset, update: update };
    }

    return { create: create, defaults: defaults, nearestSupport: nearestSupport };
})();

// Pushes on the body: a constant force on its centre for a tenth of a second.
const QuadrupedPushes = (function () {
    const SECONDS = 0.1;
    // Scenario "pushed": strong enough that steps forward and back alone do not
    // catch the robot. To the left during the crawl and to the right during
    // the trot, `time` seconds after the start of that part of the task.
    const planned = [
        { state: 'CRAWL', time: 5.2, x: -24, z: 0 },
        { state: 'TROT', time: 5.4, x: 24, z: 0 }
    ];

    function create() {
        let now = null;

        function push(x, z) {
            now = { x: x, z: z, left: SECONDS };
        }

        // Impulse (N s) of this step of the simulation, or null.
        // schedule: list of planned pushes, or null.
        function impulse(dt, task, schedule) {
            for (const entry of schedule || []) {
                if (task.active && !task.paused && task.state === entry.state &&
                    task.stateElapsed >= entry.time && task.stateElapsed - dt < entry.time) {
                    push(entry.x, entry.z);
                }
            }
            if (!now) {
                return null;
            }
            const part = Math.min(dt, now.left) / SECONDS;
            const result = { x: now.x * part, z: now.z * part };
            now.left -= dt;
            if (now.left < dt / 2) {
                now = null;
            }
            return result;
        }

        return { push: push, impulse: impulse, reset: function () { now = null; } };
    }

    // The push buttons of the page.
    function setup(pushes) {
        const strength = document.getElementById('push-strength');
        const label = document.getElementById('push-value');
        function show() {
            label.textContent = Number(strength.value).toFixed(0) + ' N\u00b7s';
        }
        strength.addEventListener('input', show);
        show();
        for (const button of document.querySelectorAll('[data-push]')) {
            const direction = button.dataset.push.split(',').map(Number);
            button.addEventListener('click', function () {
                pushes.push(direction[0] * strength.value, direction[1] * strength.value);
            });
        }
    }

    return { create: create, setup: setup, planned: planned };
})();
