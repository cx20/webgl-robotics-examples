const DEG = Math.PI / 180;

export class Vec3 {
    constructor(x = 0, y = 0, z = 0) {
        this.x = x;
        this.y = y;
        this.z = z;
    }
    clone() { return new Vec3(this.x, this.y, this.z); }
    copy(value) {
        this.x = value.x;
        this.y = value.y;
        this.z = value.z;
        return this;
    }
    set(x, y, z) { this.x = x; this.y = y; this.z = z; return this; }
    add(value) {
        this.x += value.x;
        this.y += value.y;
        this.z += value.z;
        return this;
    }
    sub(value) {
        this.x -= value.x;
        this.y -= value.y;
        this.z -= value.z;
        return this;
    }
    mulScalar(value) {
        this.x *= value;
        this.y *= value;
        this.z *= value;
        return this;
    }
    dot(value) {
        return this.x * value.x + this.y * value.y + this.z * value.z;
    }
    cross(left, right) {
        this.x = left.y * right.z - left.z * right.y;
        this.y = left.z * right.x - left.x * right.z;
        this.z = left.x * right.y - left.y * right.x;
        return this;
    }
    length() { return Math.hypot(this.x, this.y, this.z); }
    distance(value) { return Math.hypot(
        this.x - value.x, this.y - value.y, this.z - value.z); }
    normalize() {
        const length = this.length();
        if (length > 0) this.mulScalar(1 / length);
        return this;
    }
}

function clamp(value, minimum, maximum) {
    return Math.min(maximum, Math.max(minimum, value));
}

export const geometry = {
    baseRadius: 0.65,
    platformRadius: 0.24,
    upperLength: 0.52,
    lowerLength: 0.90,
    baseHeight: 2.35,
    rodOffset: 0.105,
    minAngle: 5,
    maxAngle: 110,
    homeAngle: 50,
    armAngles: [0, 120, 240]
};

export function radial(index) {
    const angle = geometry.armAngles[index] * DEG;
    return new Vec3(Math.cos(angle), 0, Math.sin(angle));
}

export function tangent(index) {
    const value = radial(index);
    return new Vec3(-value.z, 0, value.x);
}

export function shoulder(index) {
    return radial(index).mulScalar(geometry.baseRadius).add(
        new Vec3(0, geometry.baseHeight, 0));
}

export function elbow(index, angleDegrees) {
    const theta = angleDegrees * DEG;
    return shoulder(index)
        .add(radial(index).mulScalar(geometry.upperLength * Math.cos(theta)))
        .add(new Vec3(0, -geometry.upperLength * Math.sin(theta), 0));
}

export function platformAttachment(index, position) {
    return position.clone().add(radial(index).mulScalar(geometry.platformRadius));
}

function normalizeAngle(angle) {
    while (angle > Math.PI) angle -= Math.PI * 2;
    while (angle < -Math.PI) angle += Math.PI * 2;
    return angle;
}

export function forward(anglesDegrees, preferred) {
    if (!Array.isArray(anglesDegrees) || anglesDegrees.length !== 3 ||
        !anglesDegrees.every(Number.isFinite)) {
        return { valid: false, position: new Vec3(), lengthErrors: [] };
    }
    const centers = [];
    const elbows = [];
    for (let index = 0; index < 3; index++) {
        const point = elbow(index, anglesDegrees[index]);
        elbows.push(point);
        centers.push(point.clone().sub(
            radial(index).mulScalar(geometry.platformRadius)));
    }
    const p1 = centers[0];
    const v12 = centers[1].clone().sub(p1);
    const d = v12.length();
    if (d < 0.000001) {
        return { valid: false, position: new Vec3(), lengthErrors: [] };
    }
    const ex = v12.mulScalar(1 / d);
    const p13 = centers[2].clone().sub(p1);
    const i = ex.dot(p13);
    const perpendicular = p13.clone().sub(ex.clone().mulScalar(i));
    const j = perpendicular.length();
    if (j < 0.000001) {
        return { valid: false, position: new Vec3(), lengthErrors: [] };
    }
    const ey = perpendicular.mulScalar(1 / j);
    const ez = new Vec3().cross(ex, ey).normalize();
    const radius = geometry.lowerLength;
    const x = d * 0.5;
    const y = (i * i + j * j - 2 * i * x) / (2 * j);
    const remaining = radius * radius - x * x - y * y;
    if (remaining < -0.00001) {
        return { valid: false, position: new Vec3(), lengthErrors: [] };
    }
    const z = Math.sqrt(Math.max(0, remaining));
    const base = p1.clone().add(ex.clone().mulScalar(x))
        .add(ey.clone().mulScalar(y));
    const choices = [base.clone().add(ez.clone().mulScalar(z)),
        base.clone().sub(ez.clone().mulScalar(z))];
    choices.sort(function (left, right) {
        if (preferred) return left.distance(preferred) - right.distance(preferred);
        return left.y - right.y;
    });
    const position = choices[0];
    const lengthErrors = centers.map(function (center) {
        return center.distance(position) - radius;
    });
    return {
        valid: lengthErrors.every(function (error) {
            return Number.isFinite(error) && Math.abs(error) < 0.01;
        }),
        position,
        elbows,
        platformAttachments: [0, 1, 2].map(function (index) {
            return platformAttachment(index, position);
        }),
        lengthErrors
    };
}

export function inverse(target, previousAngles) {
    const angles = [];
    const errors = [];
    const preferred = previousAngles || [
        geometry.homeAngle, geometry.homeAngle, geometry.homeAngle
    ];
    for (let index = 0; index < 3; index++) {
        const radialDirection = radial(index);
        const dx = target.dot(radialDirection) + geometry.platformRadius -
            geometry.baseRadius;
        const dy = target.y - geometry.baseHeight;
        const tangentOffset = target.dot(tangent(index));
        if (Math.abs(tangentOffset) >= geometry.lowerLength) {
            errors.push('Target exceeds arm ' + (index + 1) + ' lateral reach');
            return { reachable: false, angles: [], errors };
        }
        const lower = Math.sqrt(
            geometry.lowerLength * geometry.lowerLength -
            tangentOffset * tangentOffset);
        const radius = Math.hypot(dx, dy);
        if (radius < 0.000001) {
            errors.push('Sphere equation is singular');
            return { reachable: false, angles: [], errors };
        }
        const c = (dx * dx + dy * dy +
            geometry.upperLength * geometry.upperLength - lower * lower) /
            (2 * geometry.upperLength);
        const ratio = c / radius;
        if (Math.abs(ratio) > 1.00001) {
            errors.push('Target is outside arm ' + (index + 1) + ' workspace');
            return { reachable: false, angles: [], errors };
        }
        const phase = Math.atan2(-dy, dx);
        const alpha = Math.acos(clamp(ratio, -1, 1));
        const candidates = [phase + alpha, phase - alpha]
            .map(function (value) { return normalizeAngle(value) / DEG; })
            .filter(function (value) {
                return value >= geometry.minAngle - 0.001 &&
                    value <= geometry.maxAngle + 0.001;
            });
        if (!candidates.length) {
            errors.push('Target exceeds arm ' + (index + 1) + ' joint limits');
            return { reachable: false, angles: [], errors };
        }
        candidates.sort(function (a, b) {
            return Math.abs(a - preferred[index]) -
                Math.abs(b - preferred[index]);
        });
        angles.push(candidates[0]);
    }
    const pose = forward(angles, target);
    return {
        reachable: pose.valid,
        angles,
        position: pose.position,
        positionError: pose.valid ? target.distance(pose.position) : Infinity,
        errors
    };
}

export const homePosition = forward([
    geometry.homeAngle, geometry.homeAngle, geometry.homeAngle
]).position;
