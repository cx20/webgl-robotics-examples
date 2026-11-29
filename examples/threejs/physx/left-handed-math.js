// Vectors and quaternions in the left-handed frame of the Babylon.js samples.
// The kinematics of the three.js + PhysX samples run on these, so forward and
// inverse kinematics, targets and readouts have the same numbers as in the
// Babylon.js samples. The functions follow the Babylon.js math that those
// samples use: the algebra is the same in either frame, only the reading of
// a positive turn differs. physx-common.js converts to the mirrored,
// right-handed frame of three.js for physics and rendering.
const LeftHanded = (function () {
    class Vector3 {
        constructor(x, y, z) {
            this.x = x || 0;
            this.y = y || 0;
            this.z = z || 0;
        }

        clone() {
            return new Vector3(this.x, this.y, this.z);
        }

        add(other) {
            return new Vector3(this.x + other.x, this.y + other.y, this.z + other.z);
        }

        addInPlace(other) {
            this.x += other.x;
            this.y += other.y;
            this.z += other.z;
            return this;
        }

        subtract(other) {
            return new Vector3(this.x - other.x, this.y - other.y, this.z - other.z);
        }

        scale(factor) {
            return new Vector3(this.x * factor, this.y * factor, this.z * factor);
        }

        scaleInPlace(factor) {
            this.x *= factor;
            this.y *= factor;
            this.z *= factor;
            return this;
        }

        length() {
            return Math.hypot(this.x, this.y, this.z);
        }

        dot(other) {
            return this.x * other.x + this.y * other.y + this.z * other.z;
        }

        cross(other) {
            return new Vector3(this.y * other.z - this.z * other.y, this.z * other.x - this.x * other.z,
                this.x * other.y - this.y * other.x);
        }

        lengthSquared() {
            return this.x * this.x + this.y * this.y + this.z * this.z;
        }

        set(x, y, z) {
            this.x = x;
            this.y = y;
            this.z = z;
            return this;
        }

        normalize() {
            const size = this.length();
            if (size > 0) {
                this.scaleInPlace(1 / size);
            }
            return this;
        }

        asArray() {
            return [this.x, this.y, this.z];
        }

        copyFrom(other) {
            this.x = other.x;
            this.y = other.y;
            this.z = other.z;
            return this;
        }

        // The vector turned by a quaternion: q v q*.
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

        static Distance(a, b) {
            return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
        }

        static Dot(a, b) {
            return a.x * b.x + a.y * b.y + a.z * b.z;
        }

        static Lerp(a, b, amount) {
            return new Vector3(a.x + (b.x - a.x) * amount, a.y + (b.y - a.y) * amount, a.z + (b.z - a.z) * amount);
        }

        static LerpToRef(a, b, amount, result) {
            return result.set(a.x + (b.x - a.x) * amount, a.y + (b.y - a.y) * amount, a.z + (b.z - a.z) * amount);
        }

        static Zero() {
            return new Vector3(0, 0, 0);
        }
    }

    class Quaternion {
        constructor(x, y, z, w) {
            this.x = x || 0;
            this.y = y || 0;
            this.z = z || 0;
            this.w = w === undefined ? 1 : w;
        }

        clone() {
            return new Quaternion(this.x, this.y, this.z, this.w);
        }

        copyFrom(other) {
            this.x = other.x;
            this.y = other.y;
            this.z = other.z;
            this.w = other.w;
            return this;
        }

        // The rotation `other`, then this one: this * other.
        multiply(other) {
            return new Quaternion(
                this.x * other.w + this.y * other.z - this.z * other.y + this.w * other.x,
                -this.x * other.z + this.y * other.w + this.z * other.x + this.w * other.y,
                this.x * other.y - this.y * other.x + this.z * other.w + this.w * other.z,
                -this.x * other.x - this.y * other.y - this.z * other.z + this.w * other.w);
        }

        conjugate() {
            return new Quaternion(-this.x, -this.y, -this.z, this.w);
        }

        normalize() {
            const size = Math.hypot(this.x, this.y, this.z, this.w);
            if (size > 0) {
                this.x /= size;
                this.y /= size;
                this.z /= size;
                this.w /= size;
            }
            return this;
        }

        scaleInPlace(factor) {
            this.x *= factor;
            this.y *= factor;
            this.z *= factor;
            this.w *= factor;
            return this;
        }

        // Euler angles as Babylon.js reads them: yaw about Y, pitch about X,
        // roll about Z.
        toEulerAngles() {
            const qx = this.x;
            const qy = this.y;
            const qz = this.z;
            const qw = this.w;
            const zAxisY = qy * qz - qx * qw;
            const limit = 0.4999999;
            if (zAxisY < -limit) {
                return new Vector3(Math.PI / 2, 2 * Math.atan2(qy, qw), 0);
            }
            if (zAxisY > limit) {
                return new Vector3(-Math.PI / 2, 2 * Math.atan2(qy, qw), 0);
            }
            const sqw = qw * qw;
            const sqz = qz * qz;
            const sqx = qx * qx;
            const sqy = qy * qy;
            return new Vector3(
                Math.asin(-2 * zAxisY),
                Math.atan2(2 * (qz * qx + qy * qw), sqz - sqx - sqy + sqw),
                Math.atan2(2 * (qx * qy + qz * qw), -sqz - sqx + sqy + sqw));
        }

        static Identity() {
            return new Quaternion(0, 0, 0, 1);
        }

        static RotationAxis(axis, angle) {
            const unit = axis.clone().normalize();
            const sine = Math.sin(angle / 2);
            return new Quaternion(unit.x * sine, unit.y * sine, unit.z * sine, Math.cos(angle / 2));
        }

        // Babylon.js FromEulerAngles(x, y, z): pitch, yaw and roll.
        static FromEulerAngles(pitch, yaw, roll) {
            const sinRoll = Math.sin(roll / 2);
            const cosRoll = Math.cos(roll / 2);
            const sinPitch = Math.sin(pitch / 2);
            const cosPitch = Math.cos(pitch / 2);
            const sinYaw = Math.sin(yaw / 2);
            const cosYaw = Math.cos(yaw / 2);
            return new Quaternion(
                cosYaw * sinPitch * cosRoll + sinYaw * cosPitch * sinRoll,
                sinYaw * cosPitch * cosRoll - cosYaw * sinPitch * sinRoll,
                cosYaw * cosPitch * sinRoll - sinYaw * sinPitch * cosRoll,
                cosYaw * cosPitch * cosRoll + sinYaw * sinPitch * sinRoll);
        }

        static Dot(a, b) {
            return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
        }

        static Slerp(a, b, amount) {
            let cosine = Quaternion.Dot(a, b);
            let flip = false;
            if (cosine < 0) {
                flip = true;
                cosine = -cosine;
            }
            let from;
            let to;
            if (cosine > 0.999999) {
                from = 1 - amount;
                to = flip ? -amount : amount;
            } else {
                const angle = Math.acos(cosine);
                const inverse = 1 / Math.sin(angle);
                from = Math.sin((1 - amount) * angle) * inverse;
                to = flip ? -Math.sin(amount * angle) * inverse : Math.sin(amount * angle) * inverse;
            }
            return new Quaternion(from * a.x + to * b.x, from * a.y + to * b.y, from * a.z + to * b.z, from * a.w + to * b.w);
        }
    }

    const Scalar = {
        Clamp: function (value, minimum, maximum) {
            return Math.min(Math.max(value, minimum === undefined ? 0 : minimum), maximum === undefined ? 1 : maximum);
        }
    };

    const Axis = Object.freeze({
        X: new Vector3(1, 0, 0),
        Y: new Vector3(0, 1, 0),
        Z: new Vector3(0, 0, 1)
    });

    return Object.freeze({ Vector3: Vector3, Quaternion: Quaternion, Scalar: Scalar, Axis: Axis });
})();
