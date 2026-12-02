// Kinematics of a SCARA arm: a shoulder and an elbow that turn about vertical
// axes, a vertical stroke, and a tool rotation. The plan view is seen from
// above, with X to the right and Z up the picture; angles are in degrees,
// counter-clockwise from X, and lengths in m. It does not depend on
// Babylon.js or Havok.
const ScaraKinematics = (function () {
    const DEG = Math.PI / 180;

    // Link lengths between the joint axes, and the height of the tool point
    // (the face of the suction cup) with the stroke at 0. They are those of
    // scara.urdf in the URDF Loader sample.
    const geometry = { upper: 0.42, forearm: 0.33, toolHeight: 0.565 };

    // Joint ranges, speeds and efforts are those of scara.urdf; the stroke is
    // positive downward. Speeds are per second, accelerations per second
    // squared, efforts in N m (N for the stroke).
    const joints = [
        { name: 'J1', label: 'Shoulder', unit: 'deg', min: -130, max: 130, speed: 2 / DEG, acceleration: 15 / DEG, effort: 60 },
        { name: 'J2', label: 'Elbow', unit: 'deg', min: -145, max: 145, speed: 3 / DEG, acceleration: 25 / DEG, effort: 30 },
        { name: 'J3', label: 'Stroke', unit: 'm', min: 0, max: 0.22, speed: 0.6, acceleration: 5, effort: 60 },
        { name: 'J4', label: 'Tool rotation', unit: 'deg', min: -170, max: 170, speed: 360, acceleration: 60 / DEG, effort: 4 }
    ];

    // The two arm forms that reach the same point: the elbow angle is positive
    // in one and negative in the other.
    const RIGHTY = 1;
    const LEFTY = -1;

    function formName(form) {
        return form > 0 ? 'Righty' : 'Lefty';
    }

    // An angle (deg) in (-180, 180].
    function wrap(angle) {
        const turned = ((angle + 180) % 360 + 360) % 360 - 180;
        return turned === -180 ? 180 : turned;
    }

    // Tool pose for the joint positions [shoulder, elbow, stroke, tool]. The
    // yaw is the sum of the three angles, not wrapped.
    function forward(positions) {
        const shoulder = positions[0] * DEG;
        const both = (positions[0] + positions[1]) * DEG;
        const elbow = { x: geometry.upper * Math.cos(shoulder), z: geometry.upper * Math.sin(shoulder) };
        return {
            x: elbow.x + geometry.forearm * Math.cos(both),
            z: elbow.z + geometry.forearm * Math.sin(both),
            height: geometry.toolHeight - positions[2],
            yaw: positions[0] + positions[1] + positions[3],
            elbow: elbow,
            form: positions[1] >= 0 ? RIGHTY : LEFTY
        };
    }

    // Distances from the shoulder axis that the tool reaches: stretched out,
    // and folded to the limit of the elbow.
    function reach() {
        const fold = joints[1].max * DEG;
        return {
            inner: Math.hypot(geometry.upper + geometry.forearm * Math.cos(fold), geometry.forearm * Math.sin(fold)),
            outer: geometry.upper + geometry.forearm
        };
    }

    // Joint positions for the tool pose { x, z, height, yaw } in the arm form
    // `form`. The tool angle is the one nearest to `nearTool` (deg, 0 if
    // omitted) among those that give the yaw. Returns { reachable, joints,
    // reason }; the joints are missing if there is no solution at all.
    function inverse(pose, form, nearTool) {
        const limits = reach();
        const radius = Math.hypot(pose.x, pose.z);
        const upper = geometry.upper;
        const forearm = geometry.forearm;
        let cosine = (radius * radius - upper * upper - forearm * forearm) / (2 * upper * forearm);
        if (cosine > 1 + 1e-9) {
            return { reachable: false, reason: 'The point is ' + radius.toFixed(3) + ' m from the shoulder axis; the arm reaches ' +
                limits.outer.toFixed(3) + ' m' };
        }
        if (cosine < -1 - 1e-9) {
            return { reachable: false, reason: 'The point is ' + radius.toFixed(3) + ' m from the shoulder axis; the arm folds to ' +
                limits.inner.toFixed(3) + ' m' };
        }
        cosine = Math.min(1, Math.max(-1, cosine));
        const elbow = (form >= 0 ? 1 : -1) * Math.acos(cosine);
        const shoulder = Math.atan2(pose.z, pose.x) -
            Math.atan2(forearm * Math.sin(elbow), upper + forearm * Math.cos(elbow));
        const first = wrap(shoulder / DEG);
        const second = elbow / DEG;
        // The tool angle that gives the yaw, as near to `nearTool` as the
        // range of the joint allows.
        const near = nearTool === undefined ? 0 : nearTool;
        const base = pose.yaw - first - second;
        let tool = base + 360 * Math.round((near - base) / 360);
        if (tool > joints[3].max + 1e-9) {
            tool -= 360;
        } else if (tool < joints[3].min - 1e-9) {
            tool += 360;
        }
        const result = [first, second, geometry.toolHeight - pose.height, tool];
        let reason = '';
        if (Math.abs(second) > joints[1].max + 1e-9) {
            reason = 'The point is ' + radius.toFixed(3) + ' m from the shoulder axis; the arm folds to ' +
                limits.inner.toFixed(3) + ' m';
        } else {
            for (let index = 0; index < joints.length; index++) {
                const spec = joints[index];
                if (result[index] < spec.min - 1e-9 || result[index] > spec.max + 1e-9) {
                    reason = spec.label + ' would be at ' + result[index].toFixed(spec.unit === 'm' ? 3 : 1) + ' ' + spec.unit +
                        '; its range is ' + spec.min + ' to ' + spec.max + ' ' + spec.unit;
                    break;
                }
            }
        }
        return { reachable: reason === '', joints: result, reason: reason };
    }

    // The edge of the area that the tool reaches in the arm form `form`, as
    // points [x, z] of a closed line, `step` degrees apart (5 if omitted).
    function workspaceOutline(form, step) {
        const sign = form >= 0 ? 1 : -1;
        const increment = step || 5;
        const points = [];
        function add(shoulder, elbow) {
            const pose = forward([shoulder, sign * elbow, 0, 0]);
            points.push([pose.x, pose.z]);
        }
        function sweep(from, to, visit) {
            const count = Math.ceil(Math.abs(to - from) / increment);
            for (let i = 0; i < count; i++) {
                visit(from + (to - from) * i / count);
            }
        }
        const first = joints[0];
        const fold = joints[1].max;
        // Stretched out, around one end of the shoulder range, folded, and
        // around the other end.
        sweep(first.min, first.max, function (angle) { add(angle, 0); });
        sweep(0, fold, function (angle) { add(first.max, angle); });
        sweep(first.max, first.min, function (angle) { add(angle, fold); });
        sweep(fold, 0, function (angle) { add(first.min, angle); });
        points.push(points[0].slice());
        return points;
    }

    return Object.freeze({
        geometry: Object.freeze(geometry),
        joints: Object.freeze(joints.map(function (spec) { return Object.freeze(spec); })),
        RIGHTY: RIGHTY,
        LEFTY: LEFTY,
        formName: formName,
        wrap: wrap,
        forward: forward,
        inverse: inverse,
        reach: reach,
        workspaceOutline: workspaceOutline
    });
})();
