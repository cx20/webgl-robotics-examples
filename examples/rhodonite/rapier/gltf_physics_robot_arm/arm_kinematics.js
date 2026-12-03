// Kinematics of the arm in robot_arm.gltf, taken from the file itself: the
// joint frames give the axes and the lengths of the links, and the node
// "tcp" gives the grasp point. Without Babylon.js or Havok.
//
// The arm turns about the vertical axis at its base (J1); the shoulder,
// elbow and wrist (J2 to J4) turn about parallel horizontal axes in the plane
// that J1 sets. Angles are those of the joints of the file: zero is the pose
// of the file, and positive turns by the right-hand rule about each axis.
const ArmKinematics = (function () {
    const V = GltfPhysics.V;
    const JOINTS = ['J1 base yaw', 'J2 shoulder', 'J3 elbow', 'J4 wrist'];
    const FINGERS = ['slide of the left finger', 'slide of the right finger'];

    function create(parsed) {
        const find = function (name) {
            const joint = parsed.joints.find(function (j) { return j.name === name; });
            if (!joint) {
                throw new Error('The file has no joint called "' + name + '".');
            }
            return joint;
        };
        const joints = JOINTS.map(find);
        const fingers = FINGERS.map(find);
        const tcpNode = parsed.nodes.find(function (n) { return n.name === 'tcp'; });
        if (!tcpNode) {
            throw new Error('The file has no node called "tcp".');
        }
        // Joint positions in the pose of the file.
        const poses = parsed.bodies.map(function (b) { return b.pose; });
        const at = joints.map(function (j) { return GltfJointSpace.frames(j, poses).a.t; });
        const base = at[0];
        const radial = function (p) { return p[0] - base[0]; };
        const shoulder = [radial(at[1]), at[1][1]];
        const elbow = [radial(at[2]), at[2][1]];
        const wrist = [radial(at[3]), at[3][1]];
        const tcp = [radial(tcpNode.pose.t), tcpNode.pose.t[1]];
        const sub = function (a, b) { return [a[0] - b[0], a[1] - b[1]]; };
        const len = function (a) { return Math.hypot(a[0], a[1]); };
        const angle = function (a) { return Math.atan2(a[1], a[0]); };
        const limits = joints.map(function (j) {
            const axis = j.drives[0].axis;
            const limit = j.limits.find(function (l) { return l.kind === 'angular' && l.axes.length === 1 && l.axes[0] === axis; });
            return limit ? [limit.min, limit.max] : [-Math.PI, Math.PI];
        });
        const fingerLimit = fingers[0].limits.find(function (l) { return l.kind === 'linear' && l.axes.length === 1; });
        return {
            joints: joints.map(function (j) { return j.index; }),
            fingers: fingers.map(function (j) { return j.index; }),
            base: base, shoulder: shoulder,
            lengths: [len(sub(elbow, shoulder)), len(sub(wrist, elbow)), len(sub(tcp, wrist))],
            // Directions of the links in the arm plane in the pose of the file.
            home: [angle(sub(elbow, shoulder)), angle(sub(wrist, elbow)), angle(sub(tcp, wrist))],
            limits: limits,
            fingerTravel: fingerLimit ? fingerLimit.max : 0
        };
    }

    // The grasp point and the direction of the hand (rad, in the arm plane;
    // -pi/2 points down) for joint angles q.
    function forward(arm, q) {
        const L = arm.lengths;
        const t1 = arm.home[0] + q[1];
        const t2 = t1 + (arm.home[1] - arm.home[0]) + q[2];
        const t3 = t2 + (arm.home[2] - arm.home[1]) + q[3];
        const r = arm.shoulder[0] + L[0] * Math.cos(t1) + L[1] * Math.cos(t2) + L[2] * Math.cos(t3);
        const y = arm.shoulder[1] + L[0] * Math.sin(t1) + L[1] * Math.sin(t2) + L[2] * Math.sin(t3);
        // A turn of q about +Y takes +X to (cos q, 0, -sin q).
        return { tcp: [arm.base[0] + r * Math.cos(q[0]), y, arm.base[2] - r * Math.sin(q[0])], pitch: t3 };
    }

    // Joint angles that put the grasp point at p with the hand at `pitch`,
    // elbow up; null if out of reach or out of a joint range.
    function inverse(arm, p, pitch) {
        const L = arm.lengths;
        const dx = p[0] - arm.base[0];
        const dz = p[2] - arm.base[2];
        const q1 = Math.atan2(-dz, dx);
        const r = Math.hypot(dx, dz);
        const wx = r - L[2] * Math.cos(pitch) - arm.shoulder[0];
        const wy = p[1] - L[2] * Math.sin(pitch) - arm.shoulder[1];
        const d = (wx * wx + wy * wy - L[0] * L[0] - L[1] * L[1]) / (2 * L[0] * L[1]);
        if (Math.abs(d) > 1) {
            return null;
        }
        const beta = -Math.acos(d);
        const t1 = Math.atan2(wy, wx) - Math.atan2(L[1] * Math.sin(beta), L[0] + L[1] * Math.cos(beta));
        const t2 = t1 + beta;
        const q = [q1, t1 - arm.home[0], t2 - t1 - (arm.home[1] - arm.home[0]), pitch - t2 - (arm.home[2] - arm.home[1])];
        for (let i = 0; i < 4; i++) {
            q[i] = Math.atan2(Math.sin(q[i]), Math.cos(q[i]));
            if (q[i] < arm.limits[i][0] || q[i] > arm.limits[i][1]) {
                return null;
            }
        }
        return q;
    }

    // A smooth step from 0 to 1 and its rate (quintic, zero speed and
    // acceleration at both ends).
    function smooth(s) {
        const x = Math.min(1, Math.max(0, s));
        return { value: x * x * x * (10 - 15 * x + 6 * x * x), rate: 30 * x * x * (1 - x) * (1 - x) };
    }

    return { create: create, forward: forward, inverse: inverse, smooth: smooth, JOINTS: JOINTS, FINGERS: FINGERS };
})();
