export const DEG = Math.PI / 180;

const AXES = [
    { x: 0, y: 1, z: 0 },
    { x: 0, y: 0, z: 1 },
    { x: 0, y: 0, z: 1 },
    { x: 0, y: 1, z: 0 },
    { x: 0, y: 0, z: 1 },
    { x: 0, y: 1, z: 0 }
];
const OFFSETS = [
    { x: 0, y: 0.30, z: 0 },
    { x: 0, y: 1.20, z: 0 },
    { x: 0, y: 1.00, z: 0 },
    { x: 0, y: 0.28, z: 0 },
    { x: 0, y: 0.24, z: 0 },
    { x: 0, y: 0.38, z: 0 }
];

export function cloneVector(value) {
    return { x: value.x, y: value.y, z: value.z };
}

export function add(a, b) {
    return { x: a.x + b.x, y: a.y + b.y, z: a.z + b.z };
}

export function subtract(a, b) {
    return { x: a.x - b.x, y: a.y - b.y, z: a.z - b.z };
}

export function scale(value, factor) {
    return { x: value.x * factor, y: value.y * factor, z: value.z * factor };
}

export function dot(a, b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

export function distance(a, b) {
    return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

export function normalizeVector(value) {
    return scale(value, 1 / (Math.hypot(value.x, value.y, value.z) || 1));
}

export function quaternion(axis, angleRadians) {
    const unit = normalizeVector(axis);
    const sine = Math.sin(angleRadians * 0.5);
    return normalizeQuaternion({
        x: unit.x * sine,
        y: unit.y * sine,
        z: unit.z * sine,
        w: Math.cos(angleRadians * 0.5)
    });
}

export function normalizeQuaternion(value) {
    const length = Math.hypot(value.x, value.y, value.z, value.w) || 1;
    return { x: value.x / length, y: value.y / length, z: value.z / length, w: value.w / length };
}

export function multiplyQuaternion(a, b) {
    return {
        x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        y: a.w * b.y + a.y * b.w + a.z * b.x - a.x * b.z,
        z: a.w * b.z + a.z * b.w + a.x * b.y - a.y * b.x,
        w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z
    };
}

export function conjugateQuaternion(value) {
    return { x: -value.x, y: -value.y, z: -value.z, w: value.w };
}

export function rotateVector(value, rotation) {
    const q = normalizeQuaternion(rotation);
    const v = { x: value.x, y: value.y, z: value.z, w: 0 };
    const result = multiplyQuaternion(multiplyQuaternion(q, v), conjugateQuaternion(q));
    return { x: result.x, y: result.y, z: result.z };
}

export function quaternionAngle(a, b) {
    const first = normalizeQuaternion(a);
    const second = normalizeQuaternion(b);
    const similarity = Math.min(1, Math.abs(first.x * second.x + first.y * second.y +
        first.z * second.z + first.w * second.w));
    return 2 * Math.acos(similarity);
}

// Euler angles as Babylon.js Quaternion.FromEulerAngles / toEulerAngles use them
// (x = pitch, y = yaw, z = roll, yaw-pitch-roll order), so the GUI matches Babylon.js.
export function fromEulerAngles(xDegrees, yDegrees, zDegrees) {
    const pitch = xDegrees * DEG * 0.5;
    const yaw = yDegrees * DEG * 0.5;
    const roll = zDegrees * DEG * 0.5;
    const sinPitch = Math.sin(pitch);
    const cosPitch = Math.cos(pitch);
    const sinYaw = Math.sin(yaw);
    const cosYaw = Math.cos(yaw);
    const sinRoll = Math.sin(roll);
    const cosRoll = Math.cos(roll);
    return normalizeQuaternion({
        x: cosYaw * sinPitch * cosRoll + sinYaw * cosPitch * sinRoll,
        y: sinYaw * cosPitch * cosRoll - cosYaw * sinPitch * sinRoll,
        z: cosYaw * cosPitch * sinRoll - sinYaw * sinPitch * cosRoll,
        w: cosYaw * cosPitch * cosRoll + sinYaw * sinPitch * sinRoll
    });
}

export function toEulerAngles(rotation) {
    const q = normalizeQuaternion(rotation);
    const zAxisY = q.y * q.z - q.x * q.w;
    let x;
    let y;
    let z;
    if (zAxisY < -0.4999999) {
        x = Math.PI / 2;
        y = 2 * Math.atan2(q.y, q.w);
        z = 0;
    } else if (zAxisY > 0.4999999) {
        x = -Math.PI / 2;
        y = 2 * Math.atan2(q.y, q.w);
        z = 0;
    } else {
        x = Math.asin(-2 * zAxisY);
        y = Math.atan2(2 * (q.z * q.x + q.y * q.w),
            q.z * q.z - q.x * q.x - q.y * q.y + q.w * q.w);
        z = Math.atan2(2 * (q.x * q.y + q.z * q.w),
            -q.z * q.z - q.x * q.x + q.y * q.y + q.w * q.w);
    }
    return { x: x / DEG, y: y / DEG, z: z / DEG };
}

export function forward(anglesDegrees) {
    if (!Array.isArray(anglesDegrees) || anglesDegrees.length !== AXES.length) {
        throw new Error('FK requires six joint angles in degrees.');
    }
    let position = { x: 0, y: 0.30, z: 0 };
    let rotation = { x: 0, y: 0, z: 0, w: 1 };
    const frames = [];
    anglesDegrees.forEach(function (value, index) {
        const angle = Number(value);
        if (!Number.isFinite(angle)) {
            throw new Error('FK joint J' + (index + 1) + ' is not finite.');
        }
        rotation = multiplyQuaternion(rotation, quaternion(AXES[index], angle * DEG));
        frames.push({ position: cloneVector(position), rotation: normalizeQuaternion(rotation) });
        position = add(position, rotateVector(OFFSETS[index], rotation));
    });
    return { frames, position, rotation };
}

export const RobotKinematics = {
    forward,
    jointAxes: AXES,
    linkOffsets: OFFSETS,
    base: { x: 0, y: 0.30, z: 0 }
};
