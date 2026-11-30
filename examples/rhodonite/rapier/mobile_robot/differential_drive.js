export const constants = {
    wheelRadius: 0.18,
    wheelSeparation: 1.04,
    rollingRadius: 0.17966,
    // The Rapier port retains the established source sample's calibrated
    // 120 Hz geometry instead of changing the physical/control contract.
    trackWidth: 1.062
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
