// The walking controller of the Solo12 quadruped in the Robot Lab sample:
// a trot (diagonal leg pairs swing together) whose foot targets become joint
// angles by damped least squares IK on each leg, and an autopilot that steers
// the body along a patrol route or through a list of points. The joint
// angles are only targets: the caller drives the joints toward them with
// motors. Frames are those of URDF (Z up). Nothing here knows the renderer
// or the physics engine.
const SoloController = (function () {
    const M = RobotMath;
    const GAIT = {
        period: 0.4,    // s for one cycle of both pairs
        swing: 0.4,     // share of the cycle a foot is in the air: all four feet are down twice a cycle
        lift: 0.045,    // m of swing height
        height: 0.21,   // m from hip to foot
        vmax: 0.5,      // m/s forward
        wmax: 1.5,      // rad/s turning in the autopilot
        level: 0.6,     // leg-length correction per rad of roll or pitch, times the hip offset
        ikIterations: 3 // per step, so the joint targets follow the foot targets without lag
    };
    const FALL = { tilt: 0.45, height: 0.09, seconds: 1.4 };

    // The standing angles: hips straight, upper legs and knees bent, the
    // front knees backward and the hind knees forward.
    function standingAngle(name) {
        if (/HAA$/.test(name)) {
            return 0;
        }
        return (name[0] === 'F' ? 1 : -1) * (/HFE$/.test(name) ? 0.75 : -1.5);
    }

    // legs: [{ name, joints, tip }] with the joint chain from the base to the
    // foot. route: patrol points [x, y] in the world.
    function create(legs, route) {
        const state = {
            mode: 'auto', v: 0, w: 0, phase: 0, amp: 0, wp: 0, charge: null, down: 0, hold: 0.6,
            manual: { forward: 0, turn: 0 }, autopilot: true, falls: 0, route: route,
            legs: legs.map(function (leg) {
                const q = leg.joints.map(function (j) { return standingAngle(j.name); });
                // With all joints at zero the leg points straight down: the foot is under the hip.
                const home = M.fk(leg.joints, [0, 0, 0], leg.tip).T.p;
                return {
                    name: leg.name, joints: leg.joints, tip: leg.tip, q: q, target: [0, 0, 0],
                    home: [home[0], home[1] + Math.sign(home[1]) * 0.012],
                    lead: leg.name === 'FL' || leg.name === 'HR' ? 0 : 0.5
                };
            })
        };

        // Yaw, pitch and roll of the base from its rotation matrix.
        function attitude(R) {
            return { yaw: Math.atan2(R[3], R[0]), pitch: -Math.asin(M.clamp(R[6], -1, 1)), roll: Math.atan2(R[7], R[8]) };
        }

        // The speed and turn rate the body should have now.
        function command(base, a) {
            if (state.hold > 0) {
                return [0, 0];
            }
            if (state.mode === 'manual') {
                const f = state.manual.forward;
                return [f * (f > 0 ? GAIT.vmax : 0.25), state.manual.turn * 1.3];
            }
            if (!state.autopilot && !state.charge) {
                return [0, 0];
            }
            const goal = state.charge ? state.charge[0] : state.route[state.wp];
            const dx = goal[0] - base.p[0], dy = goal[1] - base.p[1], err = M.wrap(Math.atan2(dy, dx) - a.yaw);
            if (Math.hypot(dx, dy) < 0.16) {
                if (state.charge) {
                    state.charge.shift();
                    if (!state.charge.length) {
                        state.charge = null;
                    }
                } else {
                    state.wp = (state.wp + 1) % state.route.length;
                }
            }
            // Full speed only on the last, straight leg of a charge.
            const top = state.charge && state.charge.length === 1 ? GAIT.vmax : 0.33;
            return [top * Math.pow(Math.max(0, Math.cos(err)), 3), M.clamp(2.4 * err, -GAIT.wmax, GAIT.wmax)];
        }

        // One control step. Returns 'fallen' when the body has lain on its
        // side or belly for FALL.seconds; the caller then puts the robot back
        // on its feet and calls recovered().
        function step(base, dt) {
            const a = attitude(base.R);
            state.down = base.R[8] < FALL.tilt || base.p[2] < FALL.height ? state.down + dt : 0;
            if (state.down > FALL.seconds) {
                return 'fallen';
            }
            if (state.hold > 0) {
                state.hold -= dt;
            }
            const target = command(base, a);
            state.v += M.clamp(target[0] - state.v, -1.2 * dt, 1.2 * dt);
            state.w += M.clamp(target[1] - state.w, -6 * dt, 6 * dt);
            const moving = Math.abs(state.v) > 0.01 || Math.abs(state.w) > 0.03 || Math.abs(target[0]) + Math.abs(target[1]) > 0;
            state.amp = M.clamp(state.amp + (moving ? 1 : -1) * dt / 0.25, 0, 1);
            state.phase = state.amp > 0 ? (state.phase + dt / GAIT.period) % 1 : 0;
            const stance = GAIT.period * (1 - GAIT.swing);
            for (const leg of state.legs) {
                const ph = (state.phase + leg.lead) % 1, hx = leg.home[0], hy = leg.home[1];
                let along, lift = 0;
                if (ph < GAIT.swing) {
                    // Swing: a cubic Hermite path from the back to the front whose speed at
                    // lift-off and touch-down is the speed of the stance feet, so a foot
                    // leaves and meets the ground without sliding over it.
                    const s = ph / GAIT.swing, s2 = s * s, s3 = s2 * s, m = -GAIT.swing / (1 - GAIT.swing);
                    along = -0.5 * (2 * s3 - 3 * s2 + 1) + m * (s3 - 2 * s2 + s) + 0.5 * (-2 * s3 + 3 * s2) + m * (s3 - s2);
                    lift = GAIT.lift * Math.pow(Math.sin(Math.PI * s), 2);
                } else {
                    along = 0.5 - (ph - GAIT.swing) / (1 - GAIT.swing);
                }
                // The step of each foot for the body's speed and turn rate.
                const sx = (state.v - state.w * hy) * stance, sy = state.w * hx * stance;
                // Longer legs on the low side level the body.
                const level = M.clamp(GAIT.level * (a.roll * hy - a.pitch * hx), -0.03, 0.03);
                leg.target = [hx + sx * along * state.amp, hy + sy * along * state.amp, -GAIT.height + lift * state.amp + level];
                for (let k = 0; k < GAIT.ikIterations; k++) {
                    M.ikStep(leg.joints, leg.q, leg.tip, leg.target, null, 0.05);
                }
            }
            return 'ok';
        }

        // After the caller has put the robot back on its feet.
        function recovered() {
            for (const leg of state.legs) {
                leg.q = leg.joints.map(function (j) { return standingAngle(j.name); });
            }
            state.down = 0;
            state.hold = 0.7;
            state.v = 0;
            state.w = 0;
            state.amp = 0;
            state.falls++;
        }

        state.step = step;
        state.recovered = recovered;
        state.attitude = attitude;
        return state;
    }

    return Object.freeze({ GAIT: GAIT, FALL: FALL, standingAngle: standingAngle, create: create });
})();
