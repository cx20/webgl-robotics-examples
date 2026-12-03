// Impedance control of the tool of the arm, without Babylon.js or Havok.
//
// The tool is made to behave like a mass that a spring and a damper tie to
// its target: the controller asks for the force
//
//     stiffness * (target - position) + damping * (target speed - speed)
//
// on the tool point, with a damping for each of X, Y and Z, and for a torque
// of the same kind against a turn of the tool. The joint torques that give this force are J^T times it, plus the
// torques that hold the arm against gravity. No force is measured: the force
// on what the tool touches is what the spring makes of the distance.
const ImpedanceController = (function () {
    // The turn that takes the rotation `from` to the rotation `to`, as a
    // vector along its axis with its angle (rad) as length. Rotations are
    // matrices of nine numbers, row by row.
    function turn(from, to) {
        // to * from^T
        const m = new Array(9);
        for (let r = 0; r < 3; r++) {
            for (let c = 0; c < 3; c++) {
                m[r * 3 + c] = to[r * 3] * from[c * 3] + to[r * 3 + 1] * from[c * 3 + 1] + to[r * 3 + 2] * from[c * 3 + 2];
            }
        }
        const vector = [(m[7] - m[5]) / 2, (m[2] - m[6]) / 2, (m[3] - m[1]) / 2];
        const sine = Math.hypot(vector[0], vector[1], vector[2]);
        const cosine = (m[0] + m[4] + m[8] - 1) / 2;
        const angle = Math.atan2(sine, cosine);
        const scale = sine > 1e-9 ? angle / sine : 1;
        return [vector[0] * scale, vector[1] * scale, vector[2] * scale];
    }

    // The damping that gives a mass on a spring a damping ratio: 1 is the
    // least damping that does not swing.
    function damping(stiffness, ratio, mass) {
        return 2 * ratio * Math.sqrt(stiffness * mass);
    }

    // The force and the torque on the tool: [Fx, Fy, Fz, Mx, My, Mz].
    // state: { position, rotation, velocity, angular }, the tool as it is.
    // target: { position, rotation, velocity }.
    // gains: { stiffness (N/m), damping (N s/m, for X, Y and Z), turn: { axial: { stiffness
    // (N m/rad), damping (N m s/rad) }, cross: { stiffness, damping } } }.
    // The spring against a turn has two parts: about the axis of the tool,
    // where little mass turns, and across it.
    function wrench(state, target, gains) {
        const velocity = target.velocity || [0, 0, 0];
        const error = turn(state.rotation, target.rotation);
        const result = [];
        for (let k = 0; k < 3; k++) {
            result.push(gains.stiffness * (target.position[k] - state.position[k]) +
                gains.damping[k] * (velocity[k] - state.velocity[k]));
        }
        // The tool looks along its Y axis.
        const axis = [state.rotation[1], state.rotation[4], state.rotation[7]];
        const errorAlong = error[0] * axis[0] + error[1] * axis[1] + error[2] * axis[2];
        const speedAlong = state.angular[0] * axis[0] + state.angular[1] * axis[1] + state.angular[2] * axis[2];
        for (let k = 0; k < 3; k++) {
            result.push(gains.turn.axial.stiffness * errorAlong * axis[k] - gains.turn.axial.damping * speedAlong * axis[k] +
                gains.turn.cross.stiffness * (error[k] - errorAlong * axis[k]) -
                gains.turn.cross.damping * (state.angular[k] - speedAlong * axis[k]));
        }
        return result;
    }

    // The joint torques for a force and a torque on the tool: J^T times
    // them, plus the torques against gravity, each kept within the torque of
    // its joint. `limits` are those torques (N m).
    function torques(angles, force, limits, holdGravity) {
        const J = ArmDynamics.jacobian(angles);
        const gravity = holdGravity === false ? [0, 0, 0, 0, 0, 0] : ArmDynamics.gravity(angles);
        let saturated = false;
        const list = gravity.map(function (hold, i) {
            let torque = hold;
            for (let k = 0; k < 6; k++) {
                torque += J[k][i] * force[k];
            }
            if (Math.abs(torque) > limits[i]) {
                saturated = true;
                torque = Math.sign(torque) * limits[i];
            }
            return torque;
        });
        return { torques: list, gravity: gravity, saturated: saturated };
    }

    // The tool as the joints have it: its place and rotation from the joint
    // angles (deg), and its velocity from the joint rates (rad/s).
    function toolState(angles, rates) {
        const fk = ArmModel.forward(angles);
        const J = ArmDynamics.jacobian(angles);
        const speed = J.map(function (row) {
            return row.reduce(function (sum, value, i) { return sum + value * rates[i]; }, 0);
        });
        return { position: fk.tool, rotation: fk.rotation, velocity: speed.slice(0, 3), angular: speed.slice(3) };
    }

    return { turn: turn, damping: damping, wrench: wrench, torques: torques, toolState: toolState };
})();
