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
        const cosineKnee = BABYLON.Scalar.Clamp(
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

    // Leg with a sideways axis at the hip: it turns the plane of the leg about
    // the Z axis of the body, and the hip and the knee bend the leg in that plane.
    function inverseSideways(relativeX, relativeZ, relativeHeight) {
        if (!relativeX) {
            return Object.assign({ side: 0 }, inverse(relativeZ, relativeHeight));
        }
        const result = inverse(relativeZ, -Math.hypot(relativeX, relativeHeight));
        result.side = Math.atan2(relativeX, -relativeHeight) / DEG;
        return result;
    }

    function forward(hipDegrees, kneeDegrees) {
        const hip = hipDegrees * DEG;
        const lower = hip + kneeDegrees * DEG;
        const kneePoint = new BABYLON.Vector3(
            0, -geometry.upperLength * Math.cos(hip), geometry.upperLength * Math.sin(hip));
        const footPoint = kneePoint.add(new BABYLON.Vector3(
            0, -geometry.lowerLength * Math.cos(lower),
            geometry.lowerLength * Math.sin(lower)));
        return { knee: kneePoint, foot: footPoint };
    }

    const home = inverse(0, geometry.footHeight - geometry.hipHeight);

    return {
        geometry: geometry,
        legs: legs,
        inverse: inverse,
        inverseSideways: inverseSideways,
        forward: forward,
        home: home
    };
})();
