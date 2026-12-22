export const constants = {
    wheelRadius: 0.18,
    wheelSeparation: 1.04,
    rollingRadius: 0.17966,
    // Measured on Rapier by turning in place at 0.3 to 1.0 rad/s, both ways
    // and with the payload. The wheels turn on nearly their separation.
    trackWidth: 1.042
};

export function wheelSpeeds(linear, angular) {
    return {
        left: (linear - angular * constants.trackWidth / 2) /
            constants.rollingRadius,
        right: (linear + angular * constants.trackWidth / 2) /
            constants.rollingRadius
    };
}

export function twist(leftWheelSpeed, rightWheelSpeed) {
    return {
        linear: constants.rollingRadius *
            (rightWheelSpeed + leftWheelSpeed) / 2,
        angular: constants.rollingRadius *
            (rightWheelSpeed - leftWheelSpeed) / constants.trackWidth
    };
}

export function wrapAngle(angle) {
    return Math.atan2(Math.sin(angle), Math.cos(angle));
}
