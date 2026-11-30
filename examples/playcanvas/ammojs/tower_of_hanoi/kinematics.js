export const DEG = Math.PI / 180;

export class Vector3 {
    constructor(x = 0, y = 0, z = 0) {
        this.x = x;
        this.y = y;
        this.z = z;
    }
    clone() { return new Vector3(this.x, this.y, this.z); }
    add(other) { return new Vector3(this.x + other.x, this.y + other.y, this.z + other.z); }
    addInPlace(other) { this.x += other.x; this.y += other.y; this.z += other.z; return this; }
    subtract(other) { return new Vector3(this.x - other.x, this.y - other.y, this.z - other.z); }
    scale(value) { return new Vector3(this.x * value, this.y * value, this.z * value); }
    scaleInPlace(value) { this.x *= value; this.y *= value; this.z *= value; return this; }
    length() { return Math.hypot(this.x, this.y, this.z); }
    dot(other) { return this.x * other.x + this.y * other.y + this.z * other.z; }
    cross(other) {
        return new Vector3(
            this.y * other.z - this.z * other.y,
            this.z * other.x - this.x * other.z,
            this.x * other.y - this.y * other.x
        );
    }
    normalize() { const length = this.length(); return length ? this.scaleInPlace(1 / length) : this; }
    asArray() { return [this.x, this.y, this.z]; }
    set(x, y, z) { this.x = x; this.y = y; this.z = z; return this; }
    rotateByQuaternionToRef(q, result) {
        const ix = q.w * this.x + q.y * this.z - q.z * this.y;
        const iy = q.w * this.y + q.z * this.x - q.x * this.z;
        const iz = q.w * this.z + q.x * this.y - q.y * this.x;
        const iw = -q.x * this.x - q.y * this.y - q.z * this.z;
        result.x = ix * q.w - iw * q.x - iy * q.z + iz * q.y;
        result.y = iy * q.w - iw * q.y - iz * q.x + ix * q.z;
        result.z = iz * q.w - iw * q.z - ix * q.y + iy * q.x;
        return result;
    }
    static Distance(a, b) { return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z); }
    static Lerp(a, b, amount) {
        return new Vector3(a.x + (b.x - a.x) * amount, a.y + (b.y - a.y) * amount,
            a.z + (b.z - a.z) * amount);
    }
}

export class Quaternion {
    constructor(x = 0, y = 0, z = 0, w = 1) {
        this.x = x;
        this.y = y;
        this.z = z;
        this.w = w;
    }
    clone() { return new Quaternion(this.x, this.y, this.z, this.w); }
    multiply(other) {
        return new Quaternion(
            this.x * other.w + this.y * other.z - this.z * other.y + this.w * other.x,
            -this.x * other.z + this.y * other.w + this.z * other.x + this.w * other.y,
            this.x * other.y - this.y * other.x + this.z * other.w + this.w * other.z,
            -this.x * other.x - this.y * other.y - this.z * other.z + this.w * other.w
        );
    }
    conjugate() { return new Quaternion(-this.x, -this.y, -this.z, this.w); }
    normalize() {
        const length = Math.hypot(this.x, this.y, this.z, this.w);
        if (length) {
            this.x /= length;
            this.y /= length;
            this.z /= length;
            this.w /= length;
        }
        return this;
    }
    scaleInPlace(value) { this.x *= value; this.y *= value; this.z *= value; this.w *= value; return this; }
    toEulerAngles() {
        const qx = this.x, qy = this.y, qz = this.z, qw = this.w;
        const zAxisY = qy * qz - qx * qw;
        if (zAxisY < -0.4999999) {
            return new Vector3(Math.PI / 2, 2 * Math.atan2(qy, qw), 0);
        }
        if (zAxisY > 0.4999999) {
            return new Vector3(-Math.PI / 2, 2 * Math.atan2(qy, qw), 0);
        }
        const sqw = qw * qw, sqz = qz * qz, sqx = qx * qx, sqy = qy * qy;
        return new Vector3(
            Math.asin(-2 * zAxisY),
            Math.atan2(2 * (qz * qx + qy * qw), sqz - sqx - sqy + sqw),
            Math.atan2(2 * (qx * qy + qz * qw), -sqz - sqx + sqy + sqw)
        );
    }
    static Identity() { return new Quaternion(); }
    static RotationAxis(axis, angle) {
        const unit = axis.clone().normalize();
        const sine = Math.sin(angle / 2);
        return new Quaternion(unit.x * sine, unit.y * sine, unit.z * sine, Math.cos(angle / 2));
    }
    static FromEulerAngles(pitch, yaw, roll) {
        const sr = Math.sin(roll / 2), cr = Math.cos(roll / 2);
        const sp = Math.sin(pitch / 2), cp = Math.cos(pitch / 2);
        const sy = Math.sin(yaw / 2), cy = Math.cos(yaw / 2);
        return new Quaternion(
            cy * sp * cr + sy * cp * sr,
            sy * cp * cr - cy * sp * sr,
            cy * cp * sr - sy * sp * cr,
            cy * cp * cr + sy * sp * sr
        );
    }
    static Dot(a, b) { return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w; }
    static Slerp(a, b, amount) {
        let cosine = Quaternion.Dot(a, b);
        let flip = false;
        if (cosine < 0) { flip = true; cosine = -cosine; }
        let from, to;
        if (cosine > 0.999999) {
            from = 1 - amount;
            to = flip ? -amount : amount;
        } else {
            const angle = Math.acos(cosine);
            const inverse = 1 / Math.sin(angle);
            from = Math.sin((1 - amount) * angle) * inverse;
            to = flip ? -Math.sin(amount * angle) * inverse : Math.sin(amount * angle) * inverse;
        }
        return new Quaternion(from * a.x + to * b.x, from * a.y + to * b.y,
            from * a.z + to * b.z, from * a.w + to * b.w);
    }
}

const Scalar = { Clamp: (value, minimum = 0, maximum = 1) => Math.min(Math.max(value, minimum), maximum) };
const Axis = Object.freeze({ X: new Vector3(1, 0, 0), Y: new Vector3(0, 1, 0), Z: new Vector3(0, 0, 1) });
export const LeftHanded = Object.freeze({ Vector3, Quaternion, Scalar, Axis });

const jointAxes = [Axis.Y, Axis.Z, Axis.Z, Axis.Y, Axis.Z, Axis.Y];
const linkOffsets = [
    new Vector3(0, 0.30, 0),
    new Vector3(0, 1.20, 0),
    new Vector3(0, 1.00, 0),
    new Vector3(0, 0.28, 0),
    new Vector3(0, 0.24, 0),
    new Vector3(0, 0.38, 0)
];
const base = new Vector3(0, 0.30, 0);

export const RobotKinematics = Object.freeze({
    jointAxes,
    linkOffsets,
    base,
    forward(anglesDegrees) {
        if (!Array.isArray(anglesDegrees) || anglesDegrees.length !== jointAxes.length) {
            throw new Error('FK requires six joint angles in degrees.');
        }
        let position = base.clone();
        let rotation = Quaternion.Identity();
        const frames = [];
        for (let index = 0; index < jointAxes.length; index++) {
            const angle = Number(anglesDegrees[index]);
            if (!Number.isFinite(angle)) {
                throw new Error('FK joint J' + (index + 1) + ' is not finite.');
            }
            rotation = rotation.multiply(Quaternion.RotationAxis(jointAxes[index], angle * DEG));
            frames.push({ position: position.clone(), rotation: rotation.clone() });
            position.addInPlace(rotationTransform(linkOffsets[index], rotation));
        }
        return { frames, position, rotation };
    }
});

export function rotateVector(vector, rotation) {
    return rotationTransform(vector, rotation);
}

function rotationTransform(vector, rotation) {
    return vector.rotateByQuaternionToRef(rotation, new Vector3());
}
