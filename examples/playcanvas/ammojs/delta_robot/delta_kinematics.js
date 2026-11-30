import * as pc from 'playcanvas';

const DEG = Math.PI / 180;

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
    return new pc.Vec3(Math.cos(angle), 0, Math.sin(angle));
}

export function tangent(index) {
    const value = radial(index);
    return new pc.Vec3(-value.z, 0, value.x);
}

export function shoulder(index) {
    return radial(index).mulScalar(geometry.baseRadius).add(
        new pc.Vec3(0, geometry.baseHeight, 0));
}

export function elbow(index, angleDegrees) {
    const theta = angleDegrees * DEG;
    return shoulder(index)
        .add(radial(index).mulScalar(geometry.upperLength * Math.cos(theta)))
        .add(new pc.Vec3(0, -geometry.upperLength * Math.sin(theta), 0));
}

export function platformAttachment(index, position) {
    return position.clone().add(radial(index).mulScalar(geometry.platformRadius));
}

function normalizeAngle(angle) {
    while (angle > Math.PI) {
        angle -= Math.PI * 2;
    }
    while (angle < -Math.PI) {
        angle += Math.PI * 2;
    }
    return angle;
}

function distance(a, b) {
    return a.clone().sub(b).length();
}

export function forward(anglesDegrees, preferred) {
    if (!Array.isArray(anglesDegrees) || anglesDegrees.length !== 3 ||
        !anglesDegrees.every(Number.isFinite)) {
        return { valid: false, position: new pc.Vec3(), lengthErrors: [] };
    }
    const centers = [];
    const elbows = [];
    for (let index = 0; index < 3; index++) {
        const point = elbow(index, anglesDegrees[index]);
        elbows.push(point);
        centers.push(point.clone().sub(radial(index).mulScalar(geometry.platformRadius)));
    }
    const p1 = centers[0];
    const v12 = centers[1].clone().sub(p1);
    const d = v12.length();
    if (d < 0.000001) {
        return { valid: false, position: new pc.Vec3(), lengthErrors: [] };
    }
    const ex = v12.mulScalar(1 / d);
    const p13 = centers[2].clone().sub(p1);
    const i = ex.dot(p13);
    const perpendicular = p13.clone().sub(ex.clone().mulScalar(i));
    const j = perpendicular.length();
    if (j < 0.000001) {
        return { valid: false, position: new pc.Vec3(), lengthErrors: [] };
    }
    const ey = perpendicular.mulScalar(1 / j);
    const ez = new pc.Vec3().cross(ex, ey).normalize();
    const radius = geometry.lowerLength;
    const x = d * 0.5;
    const y = (radius * radius - radius * radius + i * i + j * j -
        2 * i * x) / (2 * j);
    const remaining = radius * radius - x * x - y * y;
    if (remaining < -0.00001) {
        return { valid: false, position: new pc.Vec3(), lengthErrors: [] };
    }
    const z = Math.sqrt(Math.max(0, remaining));
    const base = p1.clone().add(ex.clone().mulScalar(x)).add(ey.clone().mulScalar(y));
    const a = base.clone().add(ez.clone().mulScalar(z));
    const b = base.clone().sub(ez.clone().mulScalar(z));
    const choices = [a, b];
    choices.sort(function (left, right) {
        if (preferred) {
            return distance(left, preferred) - distance(right, preferred);
        }
        return left.y - right.y;
    });
    const position = choices[0];
    const lengthErrors = centers.map(function (center) {
        return distance(center, position) - radius;
    });
    const maximumError = lengthErrors.reduce(function (value, error) {
        return Math.max(value, Math.abs(error));
    }, 0);
    return {
        valid: Number.isFinite(maximumError) && maximumError < 0.01,
        position: position,
        elbows: elbows,
        platformAttachments: [0, 1, 2].map(function (index) {
            return platformAttachment(index, position);
        }),
        lengthErrors: lengthErrors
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
            return { reachable: false, angles: [], errors: errors };
        }
        const effectiveLowerLength = Math.sqrt(
            geometry.lowerLength * geometry.lowerLength - tangentOffset * tangentOffset);
        const radius = Math.hypot(dx, dy);
        if (radius < 0.000001) {
            errors.push('Sphere equation is singular');
            return { reachable: false, angles: [], errors: errors };
        }
        const c = (dx * dx + dy * dy + geometry.upperLength * geometry.upperLength -
            effectiveLowerLength * effectiveLowerLength) / (2 * geometry.upperLength);
        const ratio = c / radius;
        if (Math.abs(ratio) > 1.00001) {
            errors.push('Target is outside arm ' + (index + 1) + ' workspace');
            return { reachable: false, angles: [], errors: errors };
        }
        const phase = Math.atan2(-dy, dx);
        const alpha = Math.acos(pc.math.clamp(ratio, -1, 1));
        const candidates = [phase + alpha, phase - alpha]
            .map(function (value) { return normalizeAngle(value) / DEG; })
            .filter(function (value) {
                return value >= geometry.minAngle - 0.001 &&
                    value <= geometry.maxAngle + 0.001;
            });
        if (candidates.length === 0) {
            errors.push('Target exceeds arm ' + (index + 1) + ' joint limits');
            return { reachable: false, angles: [], errors: errors };
        }
        candidates.sort(function (a, b) {
            return Math.abs(a - preferred[index]) - Math.abs(b - preferred[index]);
        });
        angles.push(candidates[0]);
    }
    const pose = forward(angles, target);
    return {
        reachable: pose.valid,
        angles: angles,
        position: pose.position,
        positionError: pose.valid ? distance(target, pose.position) : Infinity,
        errors: errors
    };
}

export const homePosition = forward([
    geometry.homeAngle, geometry.homeAngle, geometry.homeAngle
]).position;
