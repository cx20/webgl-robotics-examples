// Damping and friction of a joint, from <dynamics> of a URDF:
//   torque = -damping * speed - friction * sign(speed)
// (a force for a prismatic joint). A joint that stands is held by up to
// `friction`. The physics engine applies it as a motor with the target speed 0
// and a torque limit, which this file calculates before every step. Such a
// motor can only slow the joint, never drive it, and it holds a joint that
// stands. Everything is in URDF's frames; it does not depend on a rendering or
// physics engine.
const UrdfDynamics = (function () {
    const K = UrdfKinematics;

    // n . I n: moment of inertia about the direction n.
    function momentAbout(inertia, n) {
        let sum = 0;
        for (let row = 0; row < 3; row++) {
            for (let column = 0; column < 3; column++) {
                sum += n[row] * inertia[row][column] * n[column];
            }
        }
        return sum;
    }

    // Change of the joint speed for one unit of torque and second, estimated
    // from the two bodies of the joint alone. The rest of the robot makes the
    // joint harder to move, so the estimate is at or above the true value.
    // On that side the calculation in limit() stays stable.
    //   model: from UrdfBodies.build; entry: one of model.joints.
    function mobility(model, entry) {
        const parent = model.bodies[entry.parentBody];
        const child = model.bodies[entry.childBody];
        const axis = entry.joint.axis;
        const along = K.rotate(entry.frame.rotation, axis);
        if (entry.joint.type === 'prismatic') {
            if (parent.fixed) {
                return 1 / child.mass;
            }
            // The force also turns the parent: its line runs through the
            // centre of mass of the child.
            const line = K.subtract(K.apply(entry.frame, child.centerOfMass), parent.centerOfMass);
            const arm = K.length(K.cross(line, along));
            const least = Math.min(...UrdfBodies.principalAxes(parent.inertia).moments);
            return 1 / child.mass + 1 / parent.mass + arm * arm / least;
        }
        if (parent.fixed) {
            // The child turns about the joint axis, which runs through the
            // origin of its frame: parallel axis theorem. An engine that
            // solves the motor and the pivot of a joint in turns moves a
            // compact link on a long arm more in one step than this moment
            // says, so at most 4 times the moment about the centre of mass
            // counts. That is the value of a uniform rod.
            const arm = K.length(K.cross(child.centerOfMass, axis));
            const moment = momentAbout(child.inertia, axis);
            return 1 / Math.min(moment + child.mass * arm * arm, 4 * moment);
        }
        return 1 / momentAbout(child.inertia, axis) + 1 / momentAbout(parent.inertia, along);
    }

    // State of one joint for limit(). Null for a joint without damping and
    // friction.
    function create(model, entry) {
        const dynamics = entry.joint.dynamics;
        if (!(dynamics.damping > 0 || dynamics.friction > 0)) {
            return null;
        }
        return { damping: dynamics.damping, friction: dynamics.friction, mobility: mobility(model, entry),
            speed: 0, torque: dynamics.friction };
    }

    // Torque limit of the motor for the next step of `dt` seconds, for the
    // measured joint speed. With limit = friction + damping * speed, a strong
    // damper would stop a light link in one step and let it go in the next.
    // So the speed at the end of the step is used: first the speed that the
    // joint would have there without damping and friction, from the change of
    // speed in the last step, and then the damping that fits to it.
    function limit(state, speed, dt) {
        const step = state.mobility * dt;
        const sense = speed < 0 ? -1 : 1;
        const free = speed + (speed - state.speed) + sense * state.torque * step;
        const damped = Math.max(0, Math.abs(free) - state.friction * step) *
            state.damping / (1 + state.damping * step);
        state.speed = speed;
        state.torque = state.friction + damped;
        return state.torque;
    }

    return Object.freeze({ mobility: mobility, create: create, limit: limit });
})();
