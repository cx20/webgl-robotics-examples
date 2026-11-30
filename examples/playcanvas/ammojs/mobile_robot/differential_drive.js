export const constants = {
    wheelRadius: 0.18,
    wheelSeparation: 1.04,
    rollingRadius: 0.17966,
    // Ammo's wheel/ground contact produces a narrower effective turning
    // radius than the PhysX reference, measured by a spin-in-place run.
    trackWidth: 1.062
};

export function wheelSpeeds(linear, angular) {
    return {
        left: (linear - angular * constants.trackWidth / 2) / constants.rollingRadius,
        right: (linear + angular * constants.trackWidth / 2) / constants.rollingRadius
    };
}

export function twist(leftWheelSpeed, rightWheelSpeed) {
    const linear = constants.rollingRadius *
        (rightWheelSpeed + leftWheelSpeed) / 2;
    const angular = constants.rollingRadius *
        (rightWheelSpeed - leftWheelSpeed) / constants.trackWidth;
    return { linear: linear, angular: angular };
}

export function wrapAngle(angle) {
    return Math.atan2(Math.sin(angle), Math.cos(angle));
}
