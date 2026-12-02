import * as pc from 'playcanvas';

const DEG = Math.PI / 180;

// These numbers use the left-handed frame of the Babylon.js sample: forward
// is +Z and the left legs are at -X. index.js mirrors Z for the scene.
export const geometry = {
    upperLength: 0.48,
    lowerLength: 0.48,
    hipHeight: 0.92,
    footHeight: 0.06,
    bodyWidth: 0.86,
    bodyLength: 1.10,
    hipX: 0.48,
    hipZ: 0.42
};

export const legs = [
    { name: 'Front Left', x: -1, z: 1 },
    { name: 'Front Right', x: 1, z: 1 },
    { name: 'Rear Left', x: -1, z: -1 },
    { name: 'Rear Right', x: 1, z: -1 }
];

export function inverse(relativeZ, relativeHeight) {
    const z = relativeZ;
    const down = -relativeHeight;
    const distanceSquared = z * z + down * down;
    const maximum = geometry.upperLength + geometry.lowerLength;
    if (distanceSquared > maximum * maximum + 0.0001 ||
        distanceSquared < Math.pow(Math.abs(
            geometry.upperLength - geometry.lowerLength), 2) - 0.0001) {
        return { reachable: false, hip: 0, knee: 0 };
    }
    const cosineKnee = pc.math.clamp(
        (distanceSquared - geometry.upperLength * geometry.upperLength -
            geometry.lowerLength * geometry.lowerLength) /
        (2 * geometry.upperLength * geometry.lowerLength), -1, 1);
    const knee = Math.acos(cosineKnee);
    const hip = Math.atan2(z, down) -
        Math.atan2(geometry.lowerLength * Math.sin(knee),
            geometry.upperLength + geometry.lowerLength * Math.cos(knee));
    return { reachable: true, hip: hip / DEG, knee: knee / DEG };
}

export function forward(hipDegrees, kneeDegrees) {
    const hip = hipDegrees * DEG;
    const lower = hip + kneeDegrees * DEG;
    const knee = new pc.Vec3(
        0, -geometry.upperLength * Math.cos(hip),
        geometry.upperLength * Math.sin(hip));
    const foot = knee.clone().add(new pc.Vec3(
        0, -geometry.lowerLength * Math.cos(lower),
        geometry.lowerLength * Math.sin(lower)));
    return { knee: knee, foot: foot };
}

export const home = inverse(0, geometry.footHeight - geometry.hipHeight);
