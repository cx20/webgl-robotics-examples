// What two arms do together, as numbers, without Babylon.js or Havok.
//
// A thing that two arms hold has one pose, and the two tool poses follow from
// it: the motion is planned for the thing, not for the arms. This file plans
// the pose of the bar and derives the tool poses, and it holds the programs
// of the sample as lists of steps.
//
// A rotation is a quaternion { x, y, z, w }, as in Babylon.js. The tool of an
// arm has its fingers along its X axis and looks along its Y axis.
const CooperativeMotion = (function () {
    const DEG = Math.PI / 180;
    const L = DualArmLayout;
    // Limits of a planned motion of the bar, and of a tool that moves alone.
    const limits = {
        barSpeed: 0.25, barAcceleration: 0.6, barTurn: 25 * DEG,
        toolSpeed: 0.35, slowSpeed: 0.10
    };
    const OPEN = 0.40;

    function axisAngle(x, y, z, angle) {
        const s = Math.sin(angle / 2);
        return { x: x * s, y: y * s, z: z * s, w: Math.cos(angle / 2) };
    }
    function multiply(a, b) {
        return {
            x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
            w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z
        };
    }
    function rotate(q, v) {
        const tx = 2 * (q.y * v.z - q.z * v.y);
        const ty = 2 * (q.z * v.x - q.x * v.z);
        const tz = 2 * (q.x * v.y - q.y * v.x);
        return {
            x: v.x + q.w * tx + q.y * tz - q.z * ty,
            y: v.y + q.w * ty + q.z * tx - q.x * tz,
            z: v.z + q.w * tz + q.x * ty - q.y * tx
        };
    }
    // The rotation that takes the X axis to ex and the Y axis to ey.
    function fromAxes(ex, ey) {
        const ez = { x: ex.y * ey.z - ex.z * ey.y, y: ex.z * ey.x - ex.x * ey.z, z: ex.x * ey.y - ex.y * ey.x };
        const trace = ex.x + ey.y + ez.z;
        let q;
        if (trace > 0) {
            const s = 0.5 / Math.sqrt(trace + 1);
            q = { w: 0.25 / s, x: (ey.z - ez.y) * s, y: (ez.x - ex.z) * s, z: (ex.y - ey.x) * s };
        } else if (ex.x > ey.y && ex.x > ez.z) {
            const s = 2 * Math.sqrt(1 + ex.x - ey.y - ez.z);
            q = { w: (ey.z - ez.y) / s, x: 0.25 * s, y: (ey.x + ex.y) / s, z: (ez.x + ex.z) / s };
        } else if (ey.y > ez.z) {
            const s = 2 * Math.sqrt(1 + ey.y - ex.x - ez.z);
            q = { w: (ez.x - ex.z) / s, x: (ey.x + ex.y) / s, y: 0.25 * s, z: (ez.y + ey.z) / s };
        } else {
            const s = 2 * Math.sqrt(1 + ez.z - ex.x - ey.y);
            q = { w: (ex.y - ey.x) / s, x: (ez.x + ex.z) / s, y: (ez.y + ey.z) / s, z: 0.25 * s };
        }
        return q;
    }

    // The gripper straight down, with its fingers along X or along Z.
    const downX = fromAxes({ x: 1, y: 0, z: 0 }, { x: 0, y: -1, z: 0 });
    const downZ = fromAxes({ x: 0, y: 0, z: 1 }, { x: 0, y: -1, z: 0 });

    // The gripper level, looking from the base of an arm toward (x, z), with
    // its fingers level too.
    function outward(key, x, z) {
        const base = L.bases[key];
        const length = Math.hypot(x - base.x, z - base.z);
        const ey = { x: (x - base.x) / length, y: 0, z: (z - base.z) / length };
        return { rotation: fromAxes({ x: -ey.z, y: 0, z: ey.x }, ey), direction: ey };
    }

    function smootherstep(value) {
        const x = Math.max(0, Math.min(1, value));
        return x * x * x * (x * (6 * x - 15) + 10);
    }
    // Shortest time of a move from rest to rest with a quintic time law,
    // within a speed and an acceleration.
    function quinticSeconds(distance, speed, acceleration) {
        return Math.max(1.875 * distance / speed, Math.sqrt(5.774 * distance / acceleration));
    }

    // The pose of the bar: its middle, its yaw about the vertical and its
    // pitch about its own Z axis (one end up, the other down), in rad, and
    // `stretch`: how much farther apart than their grasps the two grippers
    // are asked to be (m).
    function barPose(values) {
        return Object.assign({ x: L.bar.rest.x, y: L.bar.rest.y, z: L.bar.rest.z, yaw: 0, pitch: 0, stretch: 0 },
            values || {});
    }
    function barRotation(pose) {
        return multiply(axisAngle(0, 1, 0, pose.yaw), axisAngle(0, 0, 1, pose.pitch));
    }
    // The tool pose of the arm that holds the bar on the side -1 (toward arm
    // A) or +1 (toward arm B): above its grasp, looking down on the bar, with
    // the fingers across it.
    function barToolPose(pose, side) {
        const rotation = barRotation(pose);
        const offset = rotate(rotation, { x: side * (L.bar.grasp + pose.stretch / 2), y: L.arm.graspOffset, z: 0 });
        return {
            position: { x: pose.x + offset.x, y: pose.y + offset.y, z: pose.z + offset.z },
            rotation: multiply(rotation, downZ)
        };
    }
    function barSeconds(from, to) {
        const distance = Math.hypot(to.x - from.x, to.y - from.y, to.z - from.z) + Math.abs(to.stretch - from.stretch) / 2;
        const angle = Math.max(Math.abs(to.yaw - from.yaw), Math.abs(to.pitch - from.pitch));
        return Math.max(0.5,
            quinticSeconds(distance, limits.barSpeed, limits.barAcceleration),
            quinticSeconds(angle, limits.barTurn, 2 * limits.barTurn));
    }
    // The pose of the bar `elapsed` seconds into its move.
    function barAt(from, to, duration, elapsed) {
        const s = smootherstep(elapsed / duration);
        const pose = {};
        for (const key of ['x', 'y', 'z', 'yaw', 'pitch', 'stretch']) {
            pose[key] = from[key] + (to[key] - from[key]) * s;
        }
        return pose;
    }

    function tool(x, y, z, rotation) {
        return { position: { x: x, y: y, z: z }, rotation: rotation };
    }

    // Tool poses of the handover.
    const batonTop = L.trayHeight + L.baton.height;
    const handover = (function () {
        const b = L.baton;
        const o = L.arm.graspOffset;
        // Arm A holds the baton from above, `topGrasp` below its top.
        const pickY = batonTop - b.topGrasp + o;
        const giveY = L.handover.bottom + b.height - b.topGrasp + o;
        // Arm B holds it from the side, `sideGrasp` above its bottom.
        const take = outward('B', L.handover.x, L.handover.z);
        const half = outward('B', b.halfway.x, b.halfway.z);
        const put = outward('B', b.goal.x, b.goal.z);
        const takeY = L.handover.bottom + b.sideGrasp;
        const putY = L.trayHeight + 0.003 + b.sideGrasp;
        const at = function (grip, x, z, y, back) {
            return tool(x - grip.direction.x * (o + back), y, z - grip.direction.z * (o + back), grip.rotation);
        };
        return {
            // The fingers of arm A are across X, so that its open gripper
            // can leave the baton along X.
            aStart: tool(b.start.x, pickY + 0.20, b.start.z, downZ),
            aPick: tool(b.start.x, pickY, b.start.z, downZ),
            aLift: tool(b.start.x, pickY + 0.25, b.start.z, downZ),
            // Arm A brings the baton in between the open fingers of arm B,
            // and leaves the same way.
            aBefore: tool(L.handover.x - 0.30, giveY, L.handover.z, downZ),
            aGive: tool(L.handover.x, giveY, L.handover.z, downZ),
            aRest: tool(b.start.x, giveY, b.start.z, downZ),
            bTake: at(take, L.handover.x, L.handover.z, takeY, 0),
            bHalfway: at(half, b.halfway.x, b.halfway.z, takeY, 0),
            bCarry: at(put, b.goal.x, b.goal.z, takeY, 0),
            bPut: at(put, b.goal.x, b.goal.z, putY, 0),
            // The open gripper leaves the baton upward.
            bAway: at(put, b.goal.x, b.goal.z, putY + 0.60, 0)
        };
    })();

    // Tool poses above the bar on its stands.
    const carry = {
        above: function (side) {
            const pose = barToolPose(barPose(), side);
            pose.position.y += 0.15;
            return pose;
        },
        grasp: function (side) { return barToolPose(barPose(), side); }
    };

    // The programs. A step is one of:
    //   { op: 'tool', moves: { A: {pose, speed}, B: ... }, label }
    //       each named arm moves its tool to a pose on a straight line
    //   { op: 'grip', arms: ['A', 'B'], close: true or false, on: 'baton' or 'bar', label }
    //   { op: 'bar', to: {part of a bar pose}, label }
    //       the arms that hold the bar move it to a pose
    //   { op: 'expect', what, label }   a check of what is sensed
    //   { op: 'wait', seconds, label }
    //   { op: 'mark', name }
    function handoverProgram() {
        const h = handover;
        const slow = limits.slowSpeed;
        return [
            { op: 'tool', moves: { A: { pose: h.aPick, speed: slow } }, label: 'Arm A comes down on the baton' },
            { op: 'grip', arms: ['A'], close: true, on: 'baton', label: 'Arm A grips the baton' },
            { op: 'tool', moves: { A: { pose: h.aLift } }, label: 'Arm A lifts the baton' },
            { op: 'mark', name: 'lifted' },
            { op: 'tool', moves: { A: { pose: h.aBefore } }, label: 'Arm A brings the baton to arm B' },
            { op: 'expect', what: 'A holds the baton in the air', label: 'The baton hangs in the grip of arm A' },
            { op: 'tool', moves: { A: { pose: h.aGive, speed: slow } }, label: 'Arm A puts the baton between the fingers of arm B' },
            { op: 'grip', arms: ['B'], close: true, on: 'baton', label: 'Arm B grips the baton' },
            { op: 'expect', what: 'both hold the baton', label: 'Both arms hold the baton' },
            { op: 'mark', name: 'both' },
            { op: 'grip', arms: ['A'], close: false, on: 'baton', label: 'Arm A lets go' },
            { op: 'mark', name: 'given' },
            { op: 'tool', moves: { A: { pose: h.aBefore, speed: slow } }, label: 'Arm A draws its open gripper back' },
            { op: 'expect', what: 'B holds the baton in the air', label: 'The baton hangs in the grip of arm B' },
            { op: 'tool', moves: { A: { pose: h.aRest }, B: { pose: h.bHalfway } }, label: 'Arm B carries the baton around' },
            { op: 'tool', moves: { B: { pose: h.bCarry } }, label: 'Arm B carries the baton to its tray' },
            { op: 'mark', name: 'down' },
            { op: 'tool', moves: { B: { pose: h.bPut, speed: slow } }, label: 'Arm B sets the baton down' },
            { op: 'grip', arms: ['B'], close: false, on: 'baton', label: 'Arm B lets go' },
            { op: 'tool', moves: { B: { pose: h.bAway } }, label: 'Arm B lifts its open gripper off the baton' },
            { op: 'wait', seconds: 0.5, label: 'The baton comes to rest' },
            { op: 'expect', what: 'the baton stands on the tray of B', label: 'The baton stands on the tray of arm B' }
        ];
    }

    function graspBar(arms) {
        const moves = {};
        for (const key of arms) {
            moves[key] = { pose: carry.grasp(key === 'A' ? -1 : 1), speed: limits.slowSpeed };
        }
        return [
            { op: 'tool', moves: moves, label: 'The grippers come down on the bar' },
            { op: 'grip', arms: arms, close: true, on: 'bar', label: 'The grippers close on the bar' }
        ];
    }
    function putBar() {
        const up = {
            A: { pose: carry.above(-1), speed: limits.slowSpeed },
            B: { pose: carry.above(1), speed: limits.slowSpeed }
        };
        return [
            { op: 'bar', to: { z: L.bar.rest.z }, label: 'The bar is carried back' },
            { op: 'bar', to: { y: L.bar.rest.y + 0.003 }, label: 'The bar is set down' },
            { op: 'mark', name: 'down' },
            { op: 'grip', arms: ['A', 'B'], close: false, on: 'bar', label: 'The grippers let go' },
            { op: 'tool', moves: up, label: 'The grippers move away' },
            { op: 'wait', seconds: 0.5, label: 'The bar comes to rest' },
            { op: 'expect', what: 'the bar lies on its stands', label: 'The bar lies on its stands' }
        ];
    }

    function carryProgram() {
        return graspBar(['A', 'B']).concat([
            { op: 'bar', to: { y: L.bar.rest.y + 0.28 }, label: 'The bar is lifted' },
            { op: 'mark', name: 'lifted' },
            { op: 'bar', to: { z: 0.30 }, label: 'The bar is carried across' },
            { op: 'bar', to: { yaw: 20 * DEG }, label: 'The bar is turned to one side' },
            { op: 'bar', to: { yaw: -20 * DEG }, label: 'The bar is turned to the other side' },
            { op: 'bar', to: { yaw: 0 }, label: 'The bar is turned back' },
            { op: 'bar', to: { pitch: 8 * DEG }, label: 'One end of the bar is raised' },
            { op: 'bar', to: { pitch: 0 }, label: 'The bar is levelled' }
        ], putBar());
    }

    // Arm A tries the bar alone, at one end.
    function oneArmProgram() {
        const up = carry.grasp(-1);
        up.position.y += 0.28;
        return graspBar(['A']).concat([
            { op: 'tool', moves: { A: { pose: up, speed: limits.barSpeed } }, label: 'Arm A lifts its end of the bar' },
            { op: 'expect', what: 'the bar is level', label: 'The bar hangs level' }
        ]);
    }

    // The two arms pull at the bar: the grippers are asked to be farther
    // apart than their grasps on it.
    function pullProgram() {
        return graspBar(['A', 'B']).concat([
            { op: 'bar', to: { y: L.bar.rest.y + 0.28 }, label: 'The bar is lifted' },
            { op: 'mark', name: 'lifted' },
            { op: 'bar', to: { stretch: 0.06 }, label: 'The grippers pull 60 mm apart' },
            { op: 'wait', seconds: 1, label: 'The grippers hold their pull' },
            { op: 'mark', name: 'pulled' },
            { op: 'bar', to: { stretch: 0 }, label: 'The grippers come back' }
        ], putBar());
    }

    // A program with the hands giving way to each other from the grip on.
    function yielding(program) {
        const index = program.findIndex(function (step) { return step.op === 'grip'; });
        return program.slice(0, index + 1).concat(
            [{ op: 'yield', what: 'inner', label: 'The hands give way to each other' }], program.slice(index + 1));
    }

    // The bar is lifted and weighed, and then the arms give way to what pushes
    // it, along each axis and at one end.
    function pushProgram() {
        const push = function (force, along, label) {
            return [
                { op: 'push', force: force, along: along, label: label },
                { op: 'wait', seconds: 3, label: label },
                { op: 'mark', name: 'pushed ' + label },
                { op: 'push', force: null, label: 'The push ends' },
                { op: 'wait', seconds: 2.5, label: 'The bar comes back' },
                { op: 'mark', name: 'back ' + label }
            ];
        };
        return graspBar(['A', 'B']).concat([
            { op: 'yield', what: 'inner', label: 'The hands give way to each other' },
            { op: 'bar', to: { y: L.bar.rest.y + 0.28 }, label: 'The bar is lifted' },
            { op: 'mark', name: 'lifted' },
            { op: 'weigh', label: 'The wrists weigh the bar' },
            { op: 'yield', what: 'whole', label: 'The bar gives way to a push' },
            { op: 'wait', seconds: 1.5, label: 'The bar settles on its plan' },
            { op: 'mark', name: 'settled' }
        ], push([0, 0, 20], 0, 'across'), push([0, -20, 0], 0, 'down'), push([20, 0, 0], 0, 'along'),
        push([0, 0, 12], 0.6, 'at one end'), [
            { op: 'yield', what: 'back', label: 'The arms hold the bar firmly again' },
            { op: 'wait', seconds: 1.2, label: 'The arms hold the bar firmly again' }
        ], putBar());
    }

    // The same with nobody but the user to push the bar.
    function handProgram() {
        const program = pushProgram();
        const from = program.findIndex(function (step) { return step.op === 'push'; });
        const to = program.findIndex(function (step) { return step.what === 'back'; });
        return program.slice(0, from).concat(
            [{ op: 'wait', seconds: 60, label: 'Push the bar with the sliders' }], program.slice(to));
    }

    const programs = {
        handover: handoverProgram,
        carry: carryProgram,
        'one-arm': oneArmProgram,
        'out-of-sync': carryProgram,
        'pull-apart': pullProgram,
        push: pushProgram,
        hand: handProgram,
        'pull-yield': function () { return yielding(pullProgram()); },
        'late-yield': function () { return yielding(carryProgram()); }
    };

    // Where the tools are when a scenario starts, and how the seeds for the
    // inverse kinematics are found.
    function startPoses(scenario) {
        if (scenario === 'handover') {
            return { A: { pose: handover.aStart, grip: 'down' }, B: { pose: handover.bTake, grip: 'outward' } };
        }
        return { A: { pose: carry.above(-1), grip: 'down' }, B: { pose: carry.above(1), grip: 'down' } };
    }

    return {
        limits: limits, OPEN: OPEN,
        axisAngle: axisAngle, multiply: multiply, rotate: rotate, fromAxes: fromAxes,
        downX: downX, downZ: downZ, outward: outward,
        smootherstep: smootherstep, quinticSeconds: quinticSeconds,
        barPose: barPose, barRotation: barRotation, barToolPose: barToolPose,
        barSeconds: barSeconds, barAt: barAt,
        handover: handover, carry: carry, programs: programs, startPoses: startPoses
    };
})();
