const QuadrupedKinematics = (function () {
    const DEG = Math.PI / 180;
    const geometry = {
        upperLength: 0.48,
        lowerLength: 0.48,
        hipHeight: 0.92,
        footHeight: 0.06,
        bodyWidth: 0.86,
        bodyLength: 1.10,
        hipX: 0.48,
        hipZ: 0.42
    };

    // Forward is +Z and left is -X when looking along the walking direction.
    const legs = [
        { name: 'Front Left', x: -1, z: 1 },
        { name: 'Front Right', x: 1, z: 1 },
        { name: 'Rear Left', x: -1, z: -1 },
        { name: 'Rear Right', x: 1, z: -1 }
    ];

    function inverse(relativeZ, relativeHeight) {
        const l1 = geometry.upperLength;
        const l2 = geometry.lowerLength;
        const z = relativeZ;
        const down = -relativeHeight;
        const distanceSquared = z * z + down * down;
        const maxDistance = l1 + l2;
        if (distanceSquared > maxDistance * maxDistance + 0.0001 ||
            distanceSquared < Math.pow(Math.abs(l1 - l2), 2) - 0.0001) {
            return { reachable: false, hip: 0, knee: 0 };
        }
        const cosineKnee = LeftHanded.Scalar.Clamp(
            (distanceSquared - l1 * l1 - l2 * l2) / (2 * l1 * l2), -1, 1);
        const knee = Math.acos(cosineKnee);
        const hip = Math.atan2(z, down) -
            Math.atan2(l2 * Math.sin(knee), l1 + l2 * Math.cos(knee));
        return {
            reachable: true,
            hip: hip / DEG,
            knee: knee / DEG
        };
    }

    function forward(hipDegrees, kneeDegrees) {
        const hip = hipDegrees * DEG;
        const lower = hip + kneeDegrees * DEG;
        const kneePoint = new LeftHanded.Vector3(
            0, -geometry.upperLength * Math.cos(hip), geometry.upperLength * Math.sin(hip));
        const footPoint = kneePoint.add(new LeftHanded.Vector3(
            0, -geometry.lowerLength * Math.cos(lower),
            geometry.lowerLength * Math.sin(lower)));
        return { knee: kneePoint, foot: footPoint };
    }

    const home = inverse(0, geometry.footHeight - geometry.hipHeight);

    return {
        geometry: geometry,
        legs: legs,
        inverse: inverse,
        forward: forward,
        home: home
    };
})();
