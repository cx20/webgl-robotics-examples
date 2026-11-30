const DifferentialDrive = (function () {
    // wheelRadius and wheelSeparation are the geometry of the model. The
    // kinematics uses rollingRadius and trackWidth, which come from a
    // straight-line and a spin-in-place calibration run, as on a real robot:
    // the wheels, prisms with 32 sides, roll on a slightly smaller radius and
    // scrub on a wider track while turning.
    const constants = {
        wheelRadius: 0.18,
        wheelSeparation: 1.04,
        rollingRadius: 0.1796,
        trackWidth: 1.0812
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
