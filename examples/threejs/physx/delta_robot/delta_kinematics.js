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

    function radial(index) {
        const angle = geometry.armAngles[index] * DEG;
        return new LeftHanded.Vector3(Math.cos(angle), 0, Math.sin(angle));
    }

    function tangent(index) {
        const direction = radial(index);
        return new LeftHanded.Vector3(-direction.z, 0, direction.x);
    }

    function shoulder(index) {
        return radial(index).scale(geometry.baseRadius).add(
            new LeftHanded.Vector3(0, geometry.baseHeight, 0));
    }

    function elbow(index, angleDegrees) {
        const theta = angleDegrees * DEG;
        return shoulder(index)
            .add(radial(index).scale(geometry.upperLength * Math.cos(theta)))
            .add(new LeftHanded.Vector3(0, -geometry.upperLength * Math.sin(theta), 0));
    }

    function platformAttachment(index, position) {
        return position.add(radial(index).scale(geometry.platformRadius));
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

    function inverse(target, previousAngles) {
        const angles = [];
        const errors = [];
        const preferred = previousAngles || [
            geometry.homeAngle, geometry.homeAngle, geometry.homeAngle
        ];
        for (let index = 0; index < 3; index++) {
            const dx = target.dot(radial(index)) + geometry.platformRadius - geometry.baseRadius;
            const dy = target.y - geometry.baseHeight;
            const tangentOffset = target.dot(tangent(index));
            if (Math.abs(tangentOffset) >= geometry.lowerLength) {
                errors.push('Target exceeds arm ' + (index + 1) + ' lateral reach');
                return { reachable: false, angles: [], errors: errors };
            }
            const effectiveLowerLength = Math.sqrt(
                geometry.lowerLength * geometry.lowerLength - tangentOffset * tangentOffset);
            const f = geometry.upperLength;
            const radius = Math.sqrt(dx * dx + dy * dy);
            if (radius < 0.000001) {
                errors.push('Sphere equation is singular');
                return { reachable: false, angles: [], errors: errors };
            }
            const c = (dx * dx + dy * dy + f * f -
                effectiveLowerLength * effectiveLowerLength) / (2 * f);
            const ratio = c / radius;
            if (Math.abs(ratio) > 1.00001) {
                errors.push('Target is outside arm ' + (index + 1) + ' workspace');
                return { reachable: false, angles: [], errors: errors };
            }
            const phase = Math.atan2(-dy, dx);
            const alpha = Math.acos(LeftHanded.Scalar.Clamp(ratio, -1, 1));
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
            positionError: pose.valid
                ? LeftHanded.Vector3.Distance(target, pose.position) : Infinity,
            errors: errors
        };
    }

    function forward(anglesDegrees, preferred) {
        if (!Array.isArray(anglesDegrees) || anglesDegrees.length !== 3 ||
            !anglesDegrees.every(Number.isFinite)) {
            return { valid: false, position: LeftHanded.Vector3.Zero(), lengthErrors: [] };
        }
        const centers = [];
        const elbows = [];
        for (let index = 0; index < 3; index++) {
            const point = elbow(index, anglesDegrees[index]);
            elbows.push(point);
            centers.push(point.subtract(radial(index).scale(geometry.platformRadius)));
        }
        const p1 = centers[0];
        const p2 = centers[1];
        const p3 = centers[2];
        const v12 = p2.subtract(p1);
        const d = v12.length();
        if (d < 0.000001) {
            return { valid: false, position: LeftHanded.Vector3.Zero(), lengthErrors: [] };
        }
        const ex = v12.scale(1 / d);
        const p13 = p3.subtract(p1);
        const i = ex.dot(p13);
        const perpendicular = p13.subtract(ex.scale(i));
        const j = perpendicular.length();
        if (j < 0.000001) {
            return { valid: false, position: LeftHanded.Vector3.Zero(), lengthErrors: [] };
        }
        const ey = perpendicular.scale(1 / j);
        const ez = ex.cross(ey).normalize();
        const radius = geometry.lowerLength;
        const x = (radius * radius - radius * radius + d * d) / (2 * d);
        const y = (radius * radius - radius * radius + i * i + j * j -
            2 * i * x) / (2 * j);
        const remaining = radius * radius - x * x - y * y;
        if (remaining < -0.00001) {
            return { valid: false, position: LeftHanded.Vector3.Zero(), lengthErrors: [] };
        }
        const z = Math.sqrt(Math.max(0, remaining));
        const a = p1.add(ex.scale(x)).add(ey.scale(y)).add(ez.scale(z));
        const b = p1.add(ex.scale(x)).add(ey.scale(y)).subtract(ez.scale(z));
        const choices = [a, b];
        choices.sort(function (left, right) {
            if (preferred) {
                return LeftHanded.Vector3.Distance(left, preferred) -
                    LeftHanded.Vector3.Distance(right, preferred);
            }
            return left.y - right.y;
        });
        const position = choices[0];
        const lengthErrors = centers.map(function (center) {
            return LeftHanded.Vector3.Distance(center, position) - radius;
        });
        const platformAttachments = [0, 1, 2].map(function (index) {
            return platformAttachment(index, position);
        });
        const maximumError = lengthErrors.reduce(function (value, error) {
            return Math.max(value, Math.abs(error));
        }, 0);
        return {
            valid: Number.isFinite(maximumError) && maximumError < 0.01,
            position: position,
            elbows: elbows,
            platformAttachments: platformAttachments,
            lengthErrors: lengthErrors
        };
    }

    const homePosition = forward([
        geometry.homeAngle, geometry.homeAngle, geometry.homeAngle
    ]).position;

    return {
        geometry: geometry,
        radial: radial,
        tangent: tangent,
        shoulder: shoulder,
        elbow: elbow,
        platformAttachment: platformAttachment,
        inverse: inverse,
        forward: forward,
        homePosition: homePosition
    };
})();
