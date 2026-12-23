// Checks of <dynamics> and <mimic> that the URDF Loader tests of all four stacks
// share, so that every physics engine is held to the same hand calculations.
//
// s: {
//   TIME_STEP, GRAVITY, DEG, MODELS, robot, updateReadouts, kinematicsError: as in the page,
//   load(text), builtIn(key): build a robot with Auto Demo off,
//   advance(seconds, inspect): steps the physics; inspect(tick) runs after every tick
// }
// limits: {
//   freeLossPerSwing: largest share of its amplitude that a pendulum without
//     damping may lose in one swing,
//   follow: largest distance (rad) of a mimic joint of the gripper from its rule
// }
export function runJointTests(s, limits, check) {
    const results = [];
    // The sign of GRAVITY differs between the pages.
    const gravity = Math.abs(s.GRAVITY);
    const load = s.load;
    const builtIn = s.builtIn;
    const advance = s.advance;
    function joints() {
        return s.robot.joints;
    }
    function joint(name) {
        return joints().find(function (entry) { return entry.name === name; });
    }
    function messages(kind) {
        return Array.from(document.querySelectorAll('#messages li.' + kind))
            .map(function (item) { return item.textContent; });
    }

    // Texts of small test robots.
    function boxLink(name, mass, size, xyz) {
        const origin = '<origin xyz="' + xyz.join(' ') + '"/>';
        const box = '<geometry><box size="' + size.join(' ') + '"/></geometry>';
        return '<link name="' + name + '"><inertial>' + origin + '<mass value="' + mass + '"/>' +
            '<inertia ixx="' + mass * (size[1] * size[1] + size[2] * size[2]) / 12 +
            '" iyy="' + mass * (size[0] * size[0] + size[2] * size[2]) / 12 +
            '" izz="' + mass * (size[0] * size[0] + size[1] * size[1]) / 12 + '"/></inertial>' +
            '<visual>' + origin + box + '</visual><collision>' + origin + box + '</collision></link>';
    }
    function jointXml(name, type, parent, child, options) {
        const limit = options.limit;
        return '<joint name="' + name + '" type="' + type + '"><parent link="' + parent + '"/><child link="' + child + '"/>' +
            '<origin xyz="' + (options.xyz || [0, 0, 0]).join(' ') + '" rpy="' + (options.rpy || [0, 0, 0]).join(' ') + '"/>' +
            (options.axis ? '<axis xyz="' + options.axis.join(' ') + '"/>' : '') +
            (limit ? '<limit lower="' + limit[0] + '" upper="' + limit[1] + '" effort="' + limit[2] +
                '" velocity="' + limit[3] + '"/>' : '') + '</joint>';
    }
    function robotXml(parts) {
        return '<robot name="test">\n' + parts.join('\n') + '\n</robot>';
    }
    // A post that is fixed to the world, with its top at `height`.
    function post(height) {
        return ['<link name="world"/>', boxLink('post', 5, [0.1, 0.1, height], [0, 0, height / 2]),
            jointXml('post_mount', 'fixed', 'world', 'post', {})];
    }
    // One joint on a post of 0.5 m, with a cube and the frame "tip" on its link.
    function oneJoint(type, tip, options) {
        return robotXml(post(0.5).concat([
            jointXml('j', type, 'post', 'arm', Object.assign({ xyz: [0, 0, 0.5] }, options)),
            boxLink('arm', 0.5, [0.08, 0.08, 0.08], tip.map(function (value) { return value / 2; })),
            jointXml('tip_mount', 'fixed', 'arm', 'tip', { xyz: tip }),
            '<link name="tip"/>'
        ]));
    }

    // Damping and friction of <dynamics>, against hand calculations.
    {
        const report = {};
        const dynamics = function (damping, friction) {
            return '<dynamics damping="' + damping + '" friction="' + friction + '"/>';
        };
        const extend = function (text, extra) { return text.replace(/(<joint name="j"[\s\S]*?)<\/joint>/, '$1' + extra + '</joint>'); };
        // A block of 2 kg on a vertical slide without a motor: 19.62 N.
        const slide = function (damping, friction) {
            load(extend(robotXml(post(1).concat([
                jointXml('j', 'prismatic', 'post', 'block', { xyz: [0.2, 0, 3], axis: [0, 0, -1], limit: [0, 2.8, 0, 0] }),
                boxLink('block', 2, [0.1, 0.1, 0.1], [0, 0, 0])])), dynamics(damping, friction)));
        };
        slide(0, 20);
        advance(2);
        report.block20N = joint('j').position;
        // 19.62 N - 15 N move 2 kg at 2.31 m/s^2: 1.155 m in 1 s.
        slide(0, 15);
        advance(1);
        report.block15N = joint('j').position;
        check(Math.abs(report.block20N) < 0.0005 && Math.abs(report.block15N - 1.155) < 0.02,
            'Friction of a prismatic joint is not a force of that size.', report);
        // Weight and damping balance at 19.62 N / damping. The last one
        // would stop the block eight times over in one step.
        report.terminalSpeeds = {};
        for (const damping of [40, 400, 4000]) {
            slide(damping, 0);
            advance(2);
            const from = joint('j').position;
            advance(1);
            const speed = joint('j').position - from;
            report.terminalSpeeds[damping] = speed;
            check(Math.abs(speed / (19.62 / damping) - 1) < 0.01, 'Damping of a prismatic joint is wrong.', report);
        }
        // The bar of the effort test loads its joint with 2.943 N m.
        const bar = function (effort, friction) {
            load(extend(robotXml(post(1).concat([
                jointXml('j', 'revolute', 'post', 'bar', { xyz: [0, 0, 1], axis: [0, 1, 0], limit: [-1.4, 1.4, effort, effort ? 1 : 0] }),
                boxLink('bar', 1, [0.6, 0.05, 0.05], [0.3, 0, 0])])), dynamics(0, friction)));
            advance(1.5);
            return joint('j').position;
        };
        report.bar = { friction3_05: bar(0, 3.05), friction2_8: bar(0, 2.8),
            effort2friction1_05: bar(2, 1.05), effort2friction0_8: bar(2, 0.8) };
        check(Math.abs(report.bar.friction3_05) < 0.01 && report.bar.friction2_8 > 0.1 &&
            Math.abs(report.bar.effort2friction1_05) < 0.01 && report.bar.effort2friction0_8 > 0.1,
            'Friction of a revolute joint does not hold the load that it should.', report);
        // A motor of 1 N m against damping and friction, about a vertical
        // axis: (1 - friction) / damping, or the velocity limit of 2 rad/s.
        const rod = function (damping, friction) {
            return extend(robotXml(post(0.5).concat([
                jointXml('j', 'continuous', 'post', 'arm', { xyz: [0, 0, 0.5], axis: [0, 0, 1], limit: [0, 0, 1, 2] }),
                boxLink('arm', 0.5, [0.4, 0.05, 0.05], [0.2, 0, 0])])), dynamics(damping, friction));
        };
        report.driven = [];
        for (const entry of [[2, 0, 0.5], [0.5, 0.5, 1], [0.2, 0.5, 2], [0, 1.1, 0]]) {
            load(rod(entry[0], entry[1]));
            joint('j').target = 2;
            advance(2);
            const from = joint('j').position;
            advance(0.5);
            report.driven.push((joint('j').position - from) / 0.5);
            check(Math.abs(report.driven[report.driven.length - 1] - entry[2]) < 0.02,
                'A motor does not work against the damping and friction of its joint.', [entry, report.driven]);
        }
        // The three pendulums against a calculation with 20 steps per tick.
        // moment: about the joint, by the parallel axis theorem.
        builtIn('pendulums');
        const swings = joints().map(function (entry) {
            const inertial = s.robot.description.linkByName[entry.spec.child].inertial;
            const arm = -inertial.origin.xyz[2];
            return { joint: entry, arm: arm, moment: inertial.inertia.ixx + inertial.mass * arm * arm, mass: inertial.mass,
                angle: 1, speed: 0, largest: 0, peaks: [], before: 1, sense: -1 };
        });
        check(swings.length === 3 && swings.every(function (entry) { return entry.joint.passive; }), 'A pendulum has a motor.');
        advance(s.MODELS[4].seconds, function () {
            for (const swing of swings) {
                const part = s.TIME_STEP / 20;
                for (let k = 0; k < 20; k++) {
                    const free = swing.speed + part * (-swing.mass * gravity * swing.arm * Math.sin(swing.angle) -
                        swing.joint.spec.dynamics.damping * swing.speed) / swing.moment;
                    const loss = part * swing.joint.spec.dynamics.friction / swing.moment;
                    swing.speed = Math.abs(free) <= loss ? 0 : free - Math.sign(free) * loss;
                    swing.angle += part * swing.speed;
                }
                // The joint is at 0 when the pendulum stands at 1 rad.
                const now = swing.joint.position + 1;
                swing.largest = Math.max(swing.largest, Math.abs(now - swing.angle));
                // A swing ends where the pendulum turns back.
                if (now !== swing.before && Math.sign(now - swing.before) !== swing.sense) {
                    if (Math.abs(swing.before) > 0.05) {
                        swing.peaks.push(Math.abs(swing.before));
                    }
                    swing.sense = Math.sign(now - swing.before);
                }
                swing.before = now;
            }
        });
        const byName = {};
        for (const swing of swings) {
            byName[swing.joint.name] = swing;
        }
        const last = function (list) { return list[list.length - 1]; };
        // Friction takes the same angle from every swing: 2 x torque / (m g arm).
        const steps = byName.rubbing.peaks.slice(1, 6).map(function (peak, index) { return byName.rubbing.peaks[index] - peak; });
        report.pendulums = {
            dampedOffCalculation: byName.damped.largest, rubbingOffCalculation: byName.rubbing.largest,
            rubbingLossPerSwing: steps, rubbingStopsAt: byName.rubbing.joint.position + 1,
            freeLossPerSwing: 1 - Math.pow(last(byName.free.peaks) / byName.free.peaks[0], 1 / (byName.free.peaks.length - 1)),
            freeLastPeak: last(byName.free.peaks)
        };
        check(byName.damped.largest < 0.03 && byName.rubbing.largest < 0.08 &&
            Math.abs(byName.damped.joint.position + 1) < 0.002 && Math.abs(byName.rubbing.joint.velocity) < 1e-4 &&
            Math.abs(Math.sin(byName.rubbing.joint.position + 1)) <
                byName.rubbing.joint.spec.dynamics.friction / (byName.rubbing.mass * gravity * byName.rubbing.arm) &&
            Math.max(...steps) - Math.min(...steps) < 0.03 &&
            report.pendulums.freeLossPerSwing < limits.freeLossPerSwing,
            'The pendulums do not swing as calculated.', report.pendulums);
        // A joint without <dynamics>, or with zeros, needs no second constraint.
        builtIn('arm');
        check(joints().every(function (entry) { return !entry.resistance; }),
            'A joint has damping or friction without <dynamics>.');
        load(rod(0, 0));
        check(!joint('j').resistance && !messages('warning').length, 'Damping and friction of 0 have an effect.');
        results.push({ test: 'Damping and friction', result: report });
    }

    // Mimic joints.
    {
        const report = {};
        builtIn('gripper');
        const wanted = function (entry) {
            return entry.spec.mimic.multiplier * joint(entry.spec.mimic.joint).position + entry.spec.mimic.offset;
        };
        const followers = joints().filter(function (entry) { return entry.source; });
        check(followers.length === 4 && joint('rack').position === 0.02 && joint('right_finger').source === joint('right_knuckle'),
            'The gripper does not have four mimic joints.', followers.map(function (entry) { return entry.name; }));
        // Only the driven joint has a slider; the others name their rule.
        const sliders = Array.from(document.querySelectorAll('#joints input')).map(function (input) { return input.id; });
        const rackIndex = joints().indexOf(joint('rack'));
        check(sliders.join() === 'joint-0-target' && joints()[0].name === 'left_knuckle' &&
            document.getElementById('joint-' + rackIndex + '-mimic').textContent === 'Follows left_knuckle \u00d7 0.08 + 0.02 m' &&
            document.querySelector('#joints').textContent.includes('damping 0.05 N m s/rad \u00b7 friction 0.05 N m'),
            'The panel does not show the mimic joints.', sliders);
        // The slider opens the gripper; every follower goes along.
        const track = function (seconds, act) {
            const worst = {};
            advance(seconds, function (tick) {
                if (act) {
                    act(tick);
                }
                for (const entry of joints().filter(function (item) { return item.source; })) {
                    worst[entry.name] = Math.max(worst[entry.name] || 0, Math.abs(entry.position - wanted(entry)));
                }
            });
            return worst;
        };
        const slider = document.getElementById('joint-0-target');
        slider.value = 45;
        slider.dispatchEvent(new Event('input', { bubbles: true }));
        report.moving = track(3);
        const open = 45 * s.DEG;
        s.updateReadouts();
        report.open = joints().map(function (entry) { return entry.position; });
        // Every joint may be off by `follow` from the one before it.
        check(Math.abs(joint('left_knuckle').position - open) < 0.004 && Math.abs(joint('right_knuckle').position - open) < 0.004 + limits.follow &&
            Math.abs(joint('left_finger').position + open) < 0.004 + limits.follow &&
            Math.abs(joint('right_finger').position + open) < 0.004 + 2 * limits.follow &&
            Math.abs(joint('rack').position - 0.08 * open - 0.02) < 0.0007 &&
            Math.max(report.moving.left_finger, report.moving.right_knuckle, report.moving.right_finger) < limits.follow &&
            report.moving.rack < 0.001 &&
            document.getElementById('joint-' + rackIndex + '-goal').textContent === '0.083 m',
            'The mimic joints do not follow the slider.', report);
        // The fingers stay upright, mirror images of each other. Hand
        // calculation: 0.055 m + 0.13 m sin 45 deg from the middle.
        const positions = {};
        joints().forEach(function (entry) { positions[entry.name] = entry.position; });
        const poses = UrdfKinematics.forward(s.robot.description, positions);
        const left = poses.left_finger_link.position;
        const right = poses.right_finger_link.position;
        report.bodiesOffKinematics = s.kinematicsError().position;
        check(Math.abs(left[1] - 0.055 - 0.13 * Math.SQRT1_2) < 0.001 && Math.abs(left[1] + right[1]) < 0.001 &&
            Math.abs(left[2] - right[2]) < 0.001 &&
            report.bodiesOffKinematics < 0.0005, 'The gripper is not symmetric.', [left, right]);
        // A source that is too weak for its target: the others follow
        // where it is, not where it should be. Gravity of the left finger
        // and its knuckle is 0.33 N m at 45 deg.
        load(s.MODELS[3].text.replace('effort="4" velocity="2"/>', 'effort="0.2" velocity="2"/>'));
        joint('left_knuckle').target = 0.8;
        track(5);
        report.weakSource = [joint('left_knuckle').position, joint('left_knuckle').command, joint('right_knuckle').position];
        check(report.weakSource[1] > 0.799 && report.weakSource[0] < 0.7 &&
            Math.abs(report.weakSource[0] - report.weakSource[2]) < limits.follow,
            'A mimic joint follows the command and not the joint.', report);
        // A source without a motor: a falling pendulum turns a wheel twice as fast, the other way.
        const pair = function (mimic, limit, type) {
            return robotXml(post(1).concat([
                jointXml('swing', 'continuous', 'post', 'bob', { xyz: [0.1, 0, 1], rpy: [0, 1, 0], axis: [0, 1, 0] }),
                boxLink('bob', 1, [0.05, 0.05, 0.3], [0, 0, -0.3]),
                jointXml('j', type || 'continuous', 'post', 'wheel', { xyz: [-0.2, 0, 1], axis: [0, 1, 0], limit: limit })
                    .replace('</joint>', mimic + '</joint>'),
                boxLink('wheel', 0.2, [0.2, 0.05, 0.2], [0, 0, 0])]));
        };
        load(pair('<mimic joint="swing" multiplier="-2" offset="0.5"/>', [0, 0, 20, 40]));
        check(joint('swing').passive && Math.abs(joint('j').position - 0.5) < 1e-9, 'A mimic joint does not start at its offset.');
        report.passiveSource = track(4).j;
        check(report.passiveSource < 0.06 && Math.abs(joint('swing').position) + Math.abs(joint('swing').velocity) > 0.05,
            'A joint does not follow a source without a motor.', report);
        // The follower stops at its own limit.
        load(pair('<mimic joint="swing"/>', [-0.3, 0.3, 20, 40], 'revolute'));
        let furthest = 0;
        let source = 0;
        advance(3, function () {
            furthest = Math.max(furthest, Math.abs(joint('j').position));
            source = Math.max(source, Math.abs(joint('swing').position));
        });
        report.ownLimit = [source, furthest];
        check(source > 1 && furthest > 0.29 && furthest < 0.31 && messages('warning').length === 1,
            'A mimic joint left its own range.', report);
        // Many turns: a wheel at -3 times the speed of another one.
        load(robotXml(post(0.5).concat([
            jointXml('drive', 'continuous', 'post', 'a', { xyz: [0.3, 0, 0.5], axis: [0, 0, 1], limit: [0, 0, 5, 6] }),
            boxLink('a', 0.5, [0.2, 0.05, 0.05], [0, 0, 0]),
            jointXml('j', 'continuous', 'post', 'b', { xyz: [-0.3, 0, 0.5], axis: [0, 0, 1], limit: [0, 0, 5, 20] })
                .replace('</joint>', '<mimic joint="drive" multiplier="-3"/></joint>'),
            boxLink('b', 0.5, [0.2, 0.05, 0.05], [0, 0, 0])])));
        joint('drive').target = 5;
        report.wheels = track(4).j;
        report.turns = [joint('drive').position, joint('j').position].map(function (angle) { return angle / 2 / Math.PI; });
        check(report.turns[0] > 2.9 && Math.abs(report.turns[1] + 3 * report.turns[0]) < 0.01 && report.wheels < 0.05,
            'A mimic joint loses count of the turns.', report);
        // Without effort nothing moves a mimic joint, and a warning says so.
        load(pair('<mimic joint="swing"/>', null));
        check(!joint('j').source && joint('j').passive && messages('warning')[0].includes('It does not follow'),
            'A mimic joint without effort follows.', messages());
        results.push({ test: 'Mimic joints', result: report });
    }

    return results;
}


// One loop of the Auto Demo, and changes between all built-in models, for the
// pages whose own test does not have them.
// s: as above, with source, demoIndex, setDemo, resetSimulation, showModel and counts.
export function runDemoLoop(s, limits, check) {
    s.resetSimulation();
    s.setPhysicsShapes(false);
    const stages = {};
    let tick = 0;
    const seconds = s.MODELS.reduce(function (sum, model) { return sum + model.seconds; }, 0);
    s.advance(seconds, function () {
        const key = s.source.key;
        const stage = stages[key] = stages[key] || { position: 0, lag: 0, slide: 0, off: 0 };
        for (const joint of s.robot.joints) {
            if (joint.passive || joint.type === 'continuous') {
                continue;
            }
            const lag = Math.abs(joint.command - joint.position);
            const kind = joint.type === 'prismatic' ? 'slide' : 'lag';
            stage[kind] = Math.max(stage[kind], lag);
            check(Math.abs(joint.velocity) < joint.speed * 1.05, 'A joint moved faster than its limit.',
                [key, joint.name, joint.velocity]);
            if (joint.source) {
                const mimic = joint.spec.mimic;
                stage.off = Math.max(stage.off, Math.abs(joint.position - mimic.multiplier * joint.source.position - mimic.offset));
            }
        }
        if (tick++ % 8 === 0) {
            stage.position = Math.max(stage.position, s.kinematicsError().position);
        }
    });
    check(Object.keys(stages).join() === 'arm,scara,cart,gripper,pendulums' && s.source.key === 'pendulums' && s.demoIndex === 4,
        'Auto Demo did not show the five models in turn.', Object.keys(stages));
    check(stages.gripper.position < 0.0005 && stages.pendulums.position < 0.0005 && stages.gripper.lag < 0.01 &&
        stages.gripper.slide < 0.0015 && stages.gripper.off < limits.follow,
        'Auto Demo did not run as intended.', stages);
    s.advance(2 * s.TIME_STEP);
    check(s.source.key === 'arm' && s.demoIndex === 0, 'Auto Demo did not start its next loop.');

    s.setDemo(false);
    const first = {};
    for (let round = 0; round < 4; round++) {
        for (const model of s.MODELS) {
            check(s.showModel(model.key), 'Built-in model did not load.', model.key);
            s.advance(s.TIME_STEP);
            const now = JSON.stringify(s.counts());
            first[model.key] = first[model.key] || now;
            check(first[model.key] === now, 'Changing models leaked objects.', [model.key, round, first[model.key], now]);
        }
    }
    s.resetSimulation();
    return [{ test: 'Auto Demo loop', seconds: seconds, result: stages },
        { test: 'Model changes', changes: 4 * s.MODELS.length }];
}
