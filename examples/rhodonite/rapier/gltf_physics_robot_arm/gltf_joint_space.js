// The joint space of KHR_physics_rigid_bodies joints, without Babylon.js or
// Havok: where the connected frame is relative to the joint frame, how fast
// it moves, the force of a drive, the effective mass of a driven degree of
// freedom, and the inertia and gravity torque about a joint axis.
//
// A pose is { t, r } in the world; a velocity is { linear, angular } of the
// centre of mass. Mass properties are { mass, centerOfMass (body space),
// inertia (principal moments), inertiaOrientation (quaternion) }, as the
// engine has them. Body -1 is the world: it does not move.
const GltfJointSpace = (function () {
    const V = GltfPhysics.V;
    const Q = GltfPhysics.Q;
    const IDENTITY = { t: [0, 0, 0], r: [0, 0, 0, 1] };
    const STILL = { linear: [0, 0, 0], angular: [0, 0, 0] };

    function wrap(angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    function poseOf(poses, body) {
        return body < 0 ? IDENTITY : poses[body];
    }

    // Both attachment frames of a joint in the world.
    function frames(joint, poses) {
        return {
            a: GltfPhysics.composePose(poseOf(poses, joint.bodyA), joint.frameA),
            b: GltfPhysics.composePose(poseOf(poses, joint.bodyB), joint.frameB)
        };
    }

    // The axes of frame A in the world.
    function axes(frameA) {
        return [Q.rotate(frameA.r, [1, 0, 0]), Q.rotate(frameA.r, [0, 1, 0]), Q.rotate(frameA.r, [0, 0, 1])];
    }

    // Positions in joint space: the offset of frame B from frame A along each
    // axis of A (m), and the twist of B relative to A about each axis
    // (rad). For a joint that turns about one axis, the twist about that
    // axis is its angle.
    function positions(joint, poses) {
        const f = frames(joint, poses);
        const e = axes(f.a);
        const d = V.sub(f.b.t, f.a.t);
        let q = Q.multiply(Q.conjugate(f.a.r), f.b.r);
        if (q[3] < 0) {
            q = q.map(function (v) { return -v; });
        }
        return {
            linear: [V.dot(e[0], d), V.dot(e[1], d), V.dot(e[2], d)],
            angular: [0, 1, 2].map(function (i) { return wrap(2 * Math.atan2(q[i], q[3])); })
        };
    }

    // The velocity of a point of a body.
    function pointVelocity(pose, massProps, velocity, point) {
        const center = V.add(pose.t, Q.rotate(pose.r, massProps.centerOfMass));
        return V.add(velocity.linear, V.cross(velocity.angular, V.sub(point, center)));
    }

    // Rates in joint space: d/dt of `positions`, the linear rates with the
    // turning of frame A, the angular rates as the relative angular velocity
    // along the axes of A.
    function rates(joint, poses, massProps, velocities) {
        const f = frames(joint, poses);
        const e = axes(f.a);
        const va = joint.bodyA < 0 ? STILL : velocities[joint.bodyA];
        const vb = joint.bodyB < 0 ? STILL : velocities[joint.bodyB];
        const pa = joint.bodyA < 0 ? [0, 0, 0] : pointVelocity(poses[joint.bodyA], massProps[joint.bodyA], va, f.a.t);
        const pb = joint.bodyB < 0 ? [0, 0, 0] : pointVelocity(poses[joint.bodyB], massProps[joint.bodyB], vb, f.b.t);
        const d = V.sub(f.b.t, f.a.t);
        const relative = V.sub(pb, pa);
        const w = V.sub(vb.angular, va.angular);
        return {
            linear: e.map(function (axis) { return V.dot(V.cross(va.angular, axis), d) + V.dot(axis, relative); }),
            angular: e.map(function (axis) { return V.dot(axis, w); })
        };
    }

    // a . I^-1 . a for a body, in the world; 0 for the world or for an
    // infinite moment.
    function inverseInertiaAlong(pose, massProps, a) {
        const frame = Q.multiply(pose.r, massProps.inertiaOrientation || [0, 0, 0, 1]);
        const local = Q.rotate(Q.conjugate(frame), a);
        let sum = 0;
        for (let k = 0; k < 3; k++) {
            const moment = massProps.inertia[k];
            sum += isFinite(moment) && moment > 0 ? local[k] * local[k] / moment : 0;
        }
        return sum;
    }

    // a . I . a for a body about its centre of mass.
    function inertiaAlong(pose, massProps, a) {
        const frame = Q.multiply(pose.r, massProps.inertiaOrientation || [0, 0, 0, 1]);
        const local = Q.rotate(Q.conjugate(frame), a);
        return massProps.inertia[0] * local[0] * local[0] + massProps.inertia[1] * local[1] * local[1] + massProps.inertia[2] * local[2] * local[2];
    }

    // The effective mass of the degree of freedom of a drive: the mass (or
    // moment of inertia) that a unit force along it meets, from the two
    // bodies of the joint alone: 1 / (J M^-1 J^T).
    function effectiveMass(joint, drive, poses, massProps) {
        const f = frames(joint, poses);
        const axis = axes(f.a)[drive.axis];
        let k = 0;
        const add = function (body, point) {
            if (body < 0) {
                return;
            }
            const m = massProps[body];
            const pose = poses[body];
            if (drive.type === 'angular') {
                k += inverseInertiaAlong(pose, m, axis);
            } else {
                const center = V.add(pose.t, Q.rotate(pose.r, m.centerOfMass));
                const arm = V.cross(V.sub(point, center), axis);
                k += (isFinite(m.mass) && m.mass > 0 ? 1 / m.mass : 0) + inverseInertiaAlong(pose, m, arm);
            }
        };
        add(joint.bodyA, f.a.t);
        add(joint.bodyB, f.b.t);
        return k > 0 ? 1 / k : Infinity;
    }

    // The force (or torque) of a drive: the spring and damper of the
    // specification, times the effective mass in acceleration mode, and cut
    // at maxForce.
    function driveForce(drive, position, rate, mass) {
        const angular = drive.type === 'angular';
        const error = angular ? wrap(drive.positionTarget - position) : drive.positionTarget - position;
        let value = drive.stiffness * error + drive.damping * (drive.velocityTarget - rate);
        if (drive.mode === 'acceleration') {
            value *= mass;
        }
        const limit = drive.maxForce;
        const saturated = Math.abs(value) > limit;
        return { force: saturated ? Math.sign(value) * limit : value, wanted: value, saturated: saturated };
    }

    // The bodies on the B side of a joint: those reached from body B
    // through the other joints, not through the world.
    function distalBodies(joints, jointIndex) {
        const start = joints[jointIndex].bodyB;
        const seen = new Set([start]);
        const queue = [start];
        while (queue.length) {
            const body = queue.shift();
            joints.forEach(function (joint, i) {
                if (i === jointIndex) {
                    return;
                }
                for (const [from, to] of [[joint.bodyA, joint.bodyB], [joint.bodyB, joint.bodyA]]) {
                    if (from === body && to >= 0 && !seen.has(to)) {
                        seen.add(to);
                        queue.push(to);
                    }
                }
            });
        }
        return Array.from(seen);
    }

    // The total mass and centre of mass of some bodies, in the world.
    function massCenter(bodies, poses, massProps) {
        let mass = 0;
        let sum = [0, 0, 0];
        for (const body of bodies) {
            const m = massProps[body];
            const center = V.add(poses[body].t, Q.rotate(poses[body].r, m.centerOfMass));
            mass += m.mass;
            sum = V.add(sum, V.scale(center, m.mass));
        }
        return { mass: mass, center: mass > 0 ? V.scale(sum, 1 / mass) : [0, 0, 0] };
    }

    // The moment of inertia of some bodies about an axis through a point.
    function inertiaAbout(bodies, poses, massProps, point, axis) {
        let total = 0;
        for (const body of bodies) {
            const m = massProps[body];
            const center = V.add(poses[body].t, Q.rotate(poses[body].r, m.centerOfMass));
            const r = V.sub(center, point);
            const across = V.sub(r, V.scale(axis, V.dot(r, axis)));
            total += inertiaAlong(poses[body], m, axis) + m.mass * V.dot(across, across);
        }
        return total;
    }

    // The torque of gravity `g` (a vector) about an axis through a point on
    // some bodies, with the bodies turned by `delta` about that axis.
    function gravityTorque(bodies, poses, massProps, point, axis, g, delta) {
        const c = massCenter(bodies, poses, massProps);
        let r = V.sub(c.center, point);
        if (delta) {
            r = Q.rotate(Q.axisAngle(axis, delta), r);
        }
        return V.dot(V.cross(r, V.scale(g, c.mass)), axis);
    }

    // The world point and axis of a drive of a joint.
    function driveAxis(joint, drive, poses) {
        const f = frames(joint, poses);
        return { point: f.a.t, axis: axes(f.a)[drive.axis], frames: f };
    }

    return {
        wrap: wrap,
        frames: frames,
        axes: axes,
        positions: positions,
        rates: rates,
        effectiveMass: effectiveMass,
        driveForce: driveForce,
        distalBodies: distalBodies,
        massCenter: massCenter,
        inertiaAbout: inertiaAbout,
        gravityTorque: gravityTorque,
        driveAxis: driveAxis,
        pointVelocity: pointVelocity
    };
})();
