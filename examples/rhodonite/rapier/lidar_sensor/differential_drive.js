const DifferentialDrive = (function () {
    // wheelRadius and wheelSeparation are the geometry of the model. The
    // kinematics uses rollingRadius and trackWidth, which come from a
    // straight-line and a spin-in-place calibration run, as on a real robot:
    // the wheels, true cylinders in Rapier, roll on their radius and turn on
    // their separation, within 0.2%. These values are calibrated on Rapier;
    // the Babylon.js + Havok sample has its own.
    const constants = {
        wheelRadius: 0.18,
        wheelSeparation: 1.04,
        rollingRadius: 0.1800,
        trackWidth: 1.038
    };

    function wheelSpeeds(linear, angular) {
        return {
            left: (linear - angular * constants.trackWidth / 2) / constants.rollingRadius,
            right: (linear + angular * constants.trackWidth / 2) / constants.rollingRadius
        };
    }

    function twist(leftWheelSpeed, rightWheelSpeed) {
        const linear = constants.rollingRadius *
            (rightWheelSpeed + leftWheelSpeed) / 2;
        const angular = constants.rollingRadius *
            (rightWheelSpeed - leftWheelSpeed) / constants.trackWidth;
        return { linear: linear, angular: angular };
    }

    function wrapAngle(angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    return {
        constants: constants,
        wheelSpeeds: wheelSpeeds,
        twist: twist,
        wrapAngle: wrapAngle
    };
})();
