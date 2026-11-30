// Analytic inverse and forward kinematics for a three-arm delta robot. This
// module is engine-independent; lengths are metres and angles are degrees.
const DeltaKinematics = (function () {
    const DEG = Math.PI / 180;
    const geometry = {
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

    function add(a, b) {
        return { x: a.x + b.x, y: a.y + b.y, z: a.z + b.z };
    }

    function subtract(a, b) {
        return { x: a.x - b.x, y: a.y - b.y, z: a.z - b.z };
    }

    function scale(a, value) {
        return { x: a.x * value, y: a.y * value, z: a.z * value };
    }

    function dot(a, b) {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    function cross(a, b) {
        return {
            x: a.y * b.z - a.z * b.y,
            y: a.z * b.x - a.x * b.z,
            z: a.x * b.y - a.y * b.x
        };
    }

    function length(a) {
        return Math.hypot(a.x, a.y, a.z);
    }

    function distance(a, b) {
        return length(subtract(a, b));
    }

    function normalize(a) {
        return scale(a, 1 / length(a));
    }

    function radial(index) {
        const angle = geometry.armAngles[index] * DEG;
        return { x: Math.cos(angle), y: 0, z: Math.sin(angle) };
    }

    function tangent(index) {
        const direction = radial(index);
        return { x: -direction.z, y: 0, z: direction.x };
    }

    function shoulder(index) {
        return add(scale(radial(index), geometry.baseRadius), {
            x: 0, y: geometry.baseHeight, z: 0
        });
    }

    function elbow(index, angleDegrees) {
        const theta = angleDegrees * DEG;
        return add(
            add(shoulder(index),
                scale(radial(index), geometry.upperLength * Math.cos(theta))),
            { x: 0, y: -geometry.upperLength * Math.sin(theta), z: 0 });
    }

    function platformAttachment(index, position) {
        return add(position, scale(radial(index), geometry.platformRadius));
    }

    function normalizeAngle(angle) {
        while (angle > Math.PI) angle -= Math.PI * 2;
        while (angle < -Math.PI) angle += Math.PI * 2;
        return angle;
    }

    function inverse(target, previousAngles) {
        const angles = [];
        const errors = [];
        const preferred = previousAngles || [
            geometry.homeAngle, geometry.homeAngle, geometry.homeAngle
        ];
        for (let index = 0; index < 3; index++) {
            const radialVector = radial(index);
            const tangentVector = tangent(index);
            const dx = dot(target, radialVector) +
                geometry.platformRadius - geometry.baseRadius;
            const dy = target.y - geometry.baseHeight;
            const tangentOffset = dot(target, tangentVector);
            if (Math.abs(tangentOffset) >= geometry.lowerLength) {
                errors.push('Target exceeds arm ' + (index + 1) +
                    ' lateral reach');
                return { reachable: false, angles: [], errors: errors };
            }
            const effectiveLowerLength = Math.sqrt(
                geometry.lowerLength * geometry.lowerLength -
                tangentOffset * tangentOffset);
            const upper = geometry.upperLength;
            const radius = Math.hypot(dx, dy);
            if (radius < 1e-6) {
                errors.push('Sphere equation is singular');
                return { reachable: false, angles: [], errors: errors };
            }
            const c = (dx * dx + dy * dy + upper * upper -
                effectiveLowerLength * effectiveLowerLength) /
                (2 * upper);
            const ratio = c / radius;
            if (Math.abs(ratio) > 1.00001) {
                errors.push('Target is outside arm ' + (index + 1) +
                    ' workspace');
                return { reachable: false, angles: [], errors: errors };
            }
            const phase = Math.atan2(-dy, dx);
            const alpha = Math.acos(Math.min(1, Math.max(-1, ratio)));
            const candidates = [phase + alpha, phase - alpha]
                .map(function (value) {
                    return normalizeAngle(value) / DEG;
                })
                .filter(function (value) {
                    return value >= geometry.minAngle - 1e-3 &&
                        value <= geometry.maxAngle + 1e-3;
                });
            if (!candidates.length) {
                errors.push('Target exceeds arm ' + (index + 1) +
                    ' joint limits');
                return { reachable: false, angles: [], errors: errors };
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
            angles: angles,
            position: pose.position,
            positionError: pose.valid ? distance(target, pose.position) : Infinity,
            errors: errors
        };
    }

    function forward(anglesDegrees, preferred) {
        if (!Array.isArray(anglesDegrees) || anglesDegrees.length !== 3 ||
            !anglesDegrees.every(Number.isFinite)) {
            return { valid: false, position: { x: 0, y: 0, z: 0 },
                lengthErrors: [] };
        }
        const centers = [];
        const elbows = [];
        for (let index = 0; index < 3; index++) {
            const point = elbow(index, anglesDegrees[index]);
            elbows.push(point);
            centers.push(subtract(point,
                scale(radial(index), geometry.platformRadius)));
        }
        const p1 = centers[0];
        const p2 = centers[1];
        const p3 = centers[2];
        const v12 = subtract(p2, p1);
        const d = length(v12);
        if (d < 1e-6) {
            return { valid: false, position: { x: 0, y: 0, z: 0 },
                lengthErrors: [] };
        }
        const ex = scale(v12, 1 / d);
        const p13 = subtract(p3, p1);
        const i = dot(ex, p13);
        const perpendicular = subtract(p13, scale(ex, i));
        const j = length(perpendicular);
        if (j < 1e-6) {
            return { valid: false, position: { x: 0, y: 0, z: 0 },
                lengthErrors: [] };
        }
        const ey = scale(perpendicular, 1 / j);
        const ez = normalize(cross(ex, ey));
        const radius = geometry.lowerLength;
        const x = d / 2;
        const y = (i * i + j * j - 2 * i * x) / (2 * j);
        const remaining = radius * radius - x * x - y * y;
        if (remaining < -1e-5) {
            return { valid: false, position: { x: 0, y: 0, z: 0 },
                lengthErrors: [] };
        }
        const origin = add(add(p1, scale(ex, x)), scale(ey, y));
        const z = Math.sqrt(Math.max(0, remaining));
        const choices = [
            add(origin, scale(ez, z)),
            subtract(origin, scale(ez, z))
        ];
        choices.sort(function (left, right) {
            if (preferred) return distance(left, preferred) - distance(right, preferred);
            return left.y - right.y;
        });
        const position = choices[0];
        const lengthErrors = centers.map(function (center) {
            return distance(center, position) - radius;
        });
        return {
            valid: Number.isFinite(Math.max.apply(
                Math, lengthErrors.map(Math.abs))) &&
                lengthErrors.every(function (error) {
                    return Math.abs(error) < 0.01;
                }),
            position: position,
            elbows: elbows,
            platformAttachments: [0, 1, 2].map(function (index) {
                return platformAttachment(index, position);
            }),
            lengthErrors: lengthErrors
        };
    }

    return Object.freeze({
        geometry: geometry,
        radial: radial,
        tangent: tangent,
        shoulder: shoulder,
        elbow: elbow,
        platformAttachment: platformAttachment,
        inverse: inverse,
        forward: forward,
        homePosition: forward([
            geometry.homeAngle, geometry.homeAngle, geometry.homeAngle
        ]).position
    });
})();
