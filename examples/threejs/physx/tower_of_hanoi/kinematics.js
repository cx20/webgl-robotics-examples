const RobotKinematics = (function () {
    const DEG = Math.PI / 180;
    const jointAxes = [
        LeftHanded.Axis.Y,
        LeftHanded.Axis.Z,
        LeftHanded.Axis.Z,
        LeftHanded.Axis.Y,
        LeftHanded.Axis.Z,
        LeftHanded.Axis.Y
    ];
    const linkOffsets = [
        new LeftHanded.Vector3(0, 0.30, 0),
        new LeftHanded.Vector3(0, 1.20, 0),
        new LeftHanded.Vector3(0, 1.00, 0),
        new LeftHanded.Vector3(0, 0.28, 0),
        new LeftHanded.Vector3(0, 0.24, 0),
        new LeftHanded.Vector3(0, 0.38, 0)
    ];
    const base = new LeftHanded.Vector3(0, 0.30, 0);

    function forward(anglesDegrees) {
        if (!Array.isArray(anglesDegrees) || anglesDegrees.length !== jointAxes.length) {
            throw new Error('FK requires six joint angles in degrees.');
        }
        let position = base.clone();
        let rotation = LeftHanded.Quaternion.Identity();
        const frames = [];
        for (let index = 0; index < jointAxes.length; index++) {
            const angle = Number(anglesDegrees[index]);
            if (!Number.isFinite(angle)) {
                throw new Error('FK joint J' + (index + 1) + ' is not finite.');
            }
            rotation = rotation.multiply(
                LeftHanded.Quaternion.RotationAxis(jointAxes[index], angle * DEG));
            frames.push({
                position: position.clone(),
                rotation: rotation.clone()
            });
            position.addInPlace(linkOffsets[index].rotateByQuaternionToRef(rotation, new LeftHanded.Vector3()));
        }
        return { frames: frames, position: position, rotation: rotation };
    }

    return {
        forward: forward,
        jointAxes: jointAxes,
        linkOffsets: linkOffsets,
        base: base
    };
})();
