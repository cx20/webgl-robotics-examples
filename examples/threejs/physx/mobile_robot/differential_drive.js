const DifferentialDrive = (function () {
    // wheelRadius and wheelSeparation are the geometry of the model. The
    // kinematics uses rollingRadius and trackWidth, which come from a
    // straight-line and a spin-in-place calibration run, as on a real robot:
    // the cylinder wheels roll on a slightly smaller radius and scrub on a
    // wider track while turning. These values are calibrated on PhysX; the
    // Babylon.js + Havok sample has its own.
    const constants = {
        wheelRadius: 0.18,
        wheelSeparation: 1.04,
        rollingRadius: 0.17966,
        trackWidth: 1.1552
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
