const DifferentialDrive = (function () {
    const constants = {
        wheelRadius: 0.18,
        trackWidth: 1.04
    };

    function wheelSpeeds(linear, angular) {
        return {
            left: (linear - angular * constants.trackWidth / 2) / constants.wheelRadius,
            right: (linear + angular * constants.trackWidth / 2) / constants.wheelRadius
        };
    }

    function twist(leftWheelSpeed, rightWheelSpeed) {
        const linear = constants.wheelRadius *
            (rightWheelSpeed + leftWheelSpeed) / 2;
        const angular = constants.wheelRadius *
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
