// How two arms that hold one thing give way to forces, without Babylon.js or
// Havok.
//
// The arms are driven in position. A force sensor in each wrist tells what
// the arm puts on its hand. From the two readings this file works out
//   - the force and the moment that something from outside puts on the thing.
//     The thing gives way to them like a mass on a spring and a damper:
//         mass * a + damping * v + stiffness * (where it is - its plan) = force
//   - what the two hands do against each other: a pull, a shear and a twist
//     that the thing takes and that moves nothing. The hands give way to it
//     until it is gone:
//         mass * a + damping * v = -force
// and from these how far each hand has to leave its planned pose.
//
// A vector is an array of three numbers in the scene (m, N, N m, rad), and a
// rotation a quaternion { x, y, z, w }. A tool pose is { position: { x, y, z },
// rotation }, as in cooperative_motion.js. Side -1 is arm A, side +1 arm B.
const ForceYielding = (function () {
    const M = CooperativeMotion;
    const G = 9.81;
    // The hand beyond the sensor: its mass, how far its centre of mass is from
    // the sensor along the tool, and how far the sensor is behind the tool
    // point. All of it is known from the drawings of the hand.
    const hand = { mass: 0.9, center: 0.56 / 3, sensor: 0.16 };
    const graspOffset = DualArmLayout.arm.graspOffset;
    const defaults = {
        // The thing as a whole: mass that is added to that of the thing and
        // the hands (kg), stiffness (N/m and N m/rad) and damping ratio.
        mass: 10, inertia: 3, stiffness: 200, turnStiffness: 60, ratio: 1,
        // The hands against each other.
        innerMass: 4, innerDamping: 120, innerInertia: 0.5, innerTurnDamping: 60
    };

    function add(a, b, scale) {
        const s = scale === undefined ? 1 : scale;
        return [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
    }
    function cross(a, b) {
        return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    }
    function length(a) {
        return Math.hypot(a[0], a[1], a[2]);
    }
    function toArray(v) {
        return [v.x, v.y, v.z];
    }
    function turned(q, v) {
        return toArray(M.rotate(q, { x: v[0], y: v[1], z: v[2] }));
    }
    function conjugate(q) {
        return { x: -q.x, y: -q.y, z: -q.z, w: q.w };
    }
    // A turn about an axis, by the length of the vector (rad), and back.
    function fromTurn(v) {
        const angle = length(v);
        return angle < 1e-12 ? { x: 0, y: 0, z: 0, w: 1 }
            : M.axisAngle(v[0] / angle, v[1] / angle, v[2] / angle, angle);
    }
    function toTurn(q) {
        const sign = q.w < 0 ? -1 : 1;
        const s = Math.hypot(q.x, q.y, q.z);
        const scale = s < 1e-9 ? 2 * sign : sign * 2 * Math.atan2(s, Math.abs(q.w)) / s;
        return [q.x * scale, q.y * scale, q.z * scale];
    }
    // The point between the fingers that belongs to a tool pose.
    function graspPoint(pose) {
        return add(toArray(pose.position), turned(pose.rotation, [0, 1, 0]), graspOffset);
    }

    class Yielding {
        constructor(settings) {
            this.settings = Object.assign({}, defaults, settings);
            this.reset();
        }

        reset() {
            const zero = function () { return { value: [0, 0, 0], rate: [0, 0, 0] }; };
            // How far the thing as a whole has left its plan, and the hands
            // against each other.
            this.shift = zero();
            this.turn = zero();
            this.apart = zero();
            this.twist = zero();
            this.whole = false;
            this.inner = false;
            this.back = null;
            this.load = 0;
            this.plans = [];
            this.outside = { force: [0, 0, 0], moment: [0, 0, 0] };
            this.between = { force: [0, 0, 0], moment: [0, 0, 0] };
            this.carried = [0, 0, 0];
            this.off = { shift: [0, 0, 0], turn: [0, 0, 0] };
        }

        get active() {
            return this.whole || this.inner || this.back !== null;
        }

        // The mass that a push has to move, and the damping that goes with it.
        get movedMass() {
            return this.settings.mass + this.load + 2 * hand.mass;
        }
        get damping() {
            // With no spring the damper alone holds the thing back.
            return Math.max(40, 2 * this.settings.ratio * Math.sqrt(this.settings.stiffness * this.movedMass));
        }

        // The hands give way to each other from now on.
        startInner() {
            this.inner = true;
        }
        // The thing as a whole gives way from now on. `load` is its mass, as
        // it was weighed.
        startWhole(load) {
            this.load = load;
            this.whole = true;
            this.back = null;
        }
        // The thing goes back to its plan in `seconds`.
        stopWhole(seconds) {
            this.whole = false;
            this.back = { from: [this.shift.value.slice(), this.turn.value.slice()], elapsed: 0, seconds: seconds };
        }

        // What the sensors say. For each arm: `force` and `moment` of the
        // wrist on the hand, at the sensor; `tool`, the tool pose as the joint
        // angles have it; `plan`, the tool pose of the plan.
        sense(arms, dt) {
            const grasps = arms.map(function (arm) { return graspPoint(arm.tool); });
            const middle = add(grasps[0], grasps[1]).map(function (v) { return v / 2; });
            const plans = arms.map(function (arm) { return graspPoint(arm.plan); });
            const planned = add(plans[0], plans[1]).map(function (v) { return v / 2; });
            // What each hand puts on the thing: the reading less the weight of
            // the hand.
            const weight = [0, -hand.mass * G, 0];
            const onThing = arms.map(function (arm, i) {
                const along = turned(arm.tool.rotation, [0, 1, 0]);
                const sensor = add(toArray(arm.tool.position), along, -hand.sensor);
                const center = add(sensor, along, hand.center);
                return {
                    force: add(arm.force, weight),
                    moment: add(add(arm.moment, cross(add(sensor, grasps[i], -1), arm.force)),
                        cross(add(center, grasps[i], -1), weight))
                };
            });
            const total = add(onThing[0].force, onThing[1].force);
            const moment = onThing.reduce(function (sum, on, i) {
                return add(sum, add(on.moment, cross(add(grasps[i], middle, -1), on.force)));
            }, [0, 0, 0]);
            this.carried = total;
            // The plan asks for a force of its own when it speeds up.
            this.plans.push(planned);
            let speedUp = [0, 0, 0];
            if (this.plans.length > 3) {
                this.plans.shift();
            }
            if (this.plans.length === 3) {
                const p = this.plans;
                speedUp = [0, 1, 2].map(function (k) { return (p[2][k] - 2 * p[1][k] + p[0][k]) / dt / dt; });
            }
            const load = this.load;
            const mass = load + 2 * hand.mass;
            this.outside = {
                force: [0, 1, 2].map(function (k) {
                    return (k === 1 ? load * G : 0) + mass * speedUp[k] - total[k];
                }),
                moment: moment.map(function (v) { return -v; })
            };
            // Two hands that turn the thing push in opposite directions. That
            // part of the difference is no work against each other.
            const line = add(grasps[1], grasps[0], -1);
            const span = length(line);
            const e = line.map(function (v) { return v / span; });
            const turning = cross(moment, e).map(function (v) { return v / span; });
            this.between = {
                force: [0, 1, 2].map(function (k) {
                    return (onThing[1].force[k] - onThing[0].force[k]) / 2 - turning[k];
                }),
                moment: [0, 1, 2].map(function (k) {
                    return (onThing[1].moment[k] - onThing[0].moment[k]) / 2;
                })
            };
            // How far the hands as a pair are from their plan.
            const turns = arms.map(function (arm) {
                return toTurn(M.multiply(arm.tool.rotation, conjugate(arm.plan.rotation)));
            });
            this.off = {
                shift: add(middle, planned, -1),
                turn: add(turns[0], turns[1]).map(function (v) { return v / 2; })
            };
        }

        // One step of the masses on their springs and dampers.
        update(dt) {
            const s = this.settings;
            const step = function (channel, mass, damping, push) {
                for (let k = 0; k < 3; k++) {
                    // The damper acts on the speed at the end of the step.
                    channel.rate[k] = (channel.rate[k] * mass + push[k] * dt) / (mass + damping * dt);
                    channel.value[k] += channel.rate[k] * dt;
                }
            };
            if (this.whole) {
                const off = this.off;
                const outside = this.outside;
                step(this.shift, s.mass, this.damping,
                    outside.force.map(function (f, k) { return f - s.stiffness * off.shift[k]; }));
                step(this.turn, s.inertia, 2 * s.ratio * Math.sqrt(s.turnStiffness * (s.inertia + 1)),
                    outside.moment.map(function (m, k) { return m - s.turnStiffness * off.turn[k]; }));
            } else if (this.back) {
                const back = this.back;
                back.elapsed += dt;
                const left = 1 - M.smootherstep(back.elapsed / back.seconds);
                this.shift.value = back.from[0].map(function (v) { return v * left; });
                this.turn.value = back.from[1].map(function (v) { return v * left; });
                this.shift.rate = [0, 0, 0];
                this.turn.rate = [0, 0, 0];
                if (back.elapsed >= back.seconds) {
                    this.back = null;
                }
            }
            if (this.inner) {
                step(this.apart, s.innerMass, s.innerDamping, this.between.force.map(function (f) { return -f; }));
                step(this.twist, s.innerInertia, s.innerTurnDamping,
                    this.between.moment.map(function (m) { return -m; }));
            }
        }

        // The tool pose of an arm that gives way, from the planned tool poses
        // of both.
        pose(plans, index) {
            const side = index === 0 ? -1 : 1;
            const grasps = plans.map(graspPoint);
            const middle = add(grasps[0], grasps[1]).map(function (v) { return v / 2; });
            const lever = turned(fromTurn(this.turn.value), add(grasps[index], middle, -1));
            const grasp = add(add(add(middle, lever), this.shift.value), this.apart.value, side / 2);
            const rotation = M.multiply(fromTurn(add(this.turn.value, this.twist.value, side / 2)), plans[index].rotation);
            const p = add(grasp, turned(rotation, [0, 1, 0]), -graspOffset);
            return { position: { x: p[0], y: p[1], z: p[2] }, rotation: rotation };
        }
    }

    return {
        Yielding: Yielding, hand: hand, defaults: defaults,
        graspPoint: graspPoint, fromTurn: fromTurn, toTurn: toTurn
    };
})();
