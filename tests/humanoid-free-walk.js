// Checks of the Humanoid Robot without the planar guide, shared by the tests of
// the four stacks. Each test passes an adapter to its page:
//   select(scenario), step(), dt, legAngles,
//   task(), legs(), slip(), counts() - the present state of the page
//   torso(), foot(leg)  - { position, rotation } in the frame of the walking
//                         task: +Z forward, +X right, +Y up
//   bodies()            - [{ mass, x }] of the moving bodies
//   yawLimit            - largest heading error (deg) of the walk
// The pushes use the buttons of the page.
const HIP_TO_ANKLE = 0.72;
const SOLE_HALF_WIDTH = 0.075;
const DEG = Math.PI / 180;

function check(condition, message, detail) {
    if (!condition) throw new Error(message + (detail === undefined ? '' : ' ' + JSON.stringify(detail)));
}

function rotate(q, v) {
    const t = [2 * (q.y * v[2] - q.z * v[1]), 2 * (q.z * v[0] - q.x * v[2]), 2 * (q.x * v[1] - q.y * v[0])];
    return [v[0] + q.w * t[0] + q.y * t[2] - q.z * t[1], v[1] + q.w * t[1] + q.z * t[0] - q.x * t[2],
        v[2] + q.w * t[2] + q.x * t[1] - q.y * t[0]];
}

function multiply(a, b) {
    return { w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w };
}

function turnX(angle) {
    return { w: Math.cos(angle / 2), x: Math.sin(angle / 2), y: 0, z: 0 };
}

function turnZ(angle) {
    return { w: Math.cos(angle / 2), x: 0, y: 0, z: Math.sin(angle / 2) };
}

// The joint angles, put together again, have to reach the target with a level
// sole, and the measured lean has to have the sign that the ankles expect.
function testKinematics(page) {
    const balance = HumanoidBalance.create({ hipToAnkle: HIP_TO_ANKLE, link: 0.4, hipSide: 0.135,
        sole: { x: SOLE_HALF_WIDTH, z: 0.2 }, ankleHeight: 0.045, torsoHeight: 0.985,
        masses: { torso: 5, thigh: 0.9, shin: 0.65, sole: 0.55 } }, { steps: 6, swing: 0.6, shift: 0.4 });
    let largest = 0;
    for (const target of [{ x: 0, z: 0, lift: 0 }, { x: 0.12, z: 0.14, lift: 0 }, { x: -0.12, z: -0.1, lift: 0.08 }]) {
        const a = balance.angles(target, page.legAngles);
        const thigh = multiply(turnZ(a.hipRoll), turnX(a.hip));
        const shin = multiply(thigh, turnX(a.knee));
        const sole = multiply(multiply(shin, turnX(a.ankle)), turnZ(a.ankleRoll));
        const knee = rotate(thigh, [0, -0.4, 0]);
        const ankle = rotate(shin, [0, -0.4, 0]).map(function (value, i) { return value + knee[i]; });
        const up = rotate(sole, [0, 1, 0]);
        largest = Math.max(largest, Math.abs(ankle[0] - target.x), Math.abs(ankle[1] + HIP_TO_ANKLE - target.lift),
            Math.abs(ankle[2] - target.z), 1 - up[1]);
    }
    check(largest < 1e-6, 'The joint angles do not reach the foot target.', largest);
    const lean = HumanoidBalance.attitude(multiply(turnZ(0.1), turnX(0.05)));
    check(Math.abs(lean.roll - 0.1) < 0.002 && Math.abs(lean.pitch - 0.05) < 0.002 && Math.abs(lean.yaw) < 0.006,
        'The measured lean has a wrong sign.', lean);
    return { test: 'Leg with roll joints', largestErrorMeters: largest };
}

function walk(page, scenario, seconds) {
    page.select(scenario);
    const result = { scenario: scenario, landings: [], rollDegrees: 0, pitchDegrees: 0, yawDegrees: 0,
        singleSupportSeconds: 0, leastMarginMeters: 1 };
    for (let i = 0; i < seconds / page.dt; i++) {
        const count = page.task().count;
        page.step();
        const task = page.task();
        const lean = HumanoidBalance.attitude(page.torso().rotation);
        result.rollDegrees = Math.max(result.rollDegrees, Math.abs(lean.roll) / DEG);
        result.pitchDegrees = Math.max(result.pitchDegrees, Math.abs(lean.pitch) / DEG);
        result.yawDegrees = Math.max(result.yawDegrees, Math.abs(lean.yaw) / DEG);
        if (task.count !== count) result.landings.push(page.legs()[count % 2].name);
        if (task.phase === 'Swing') {
            const stance = page.legs()[1 - task.swing];
            if (stance.contact && !page.legs()[task.swing].contact) {
                // Distance of the centre of mass from the nearer long edge of
                // the only sole on the floor, positive inside.
                let mass = 0;
                let moment = 0;
                for (const body of page.bodies()) {
                    mass += body.mass;
                    moment += body.mass * body.x;
                }
                const beside = Math.abs(moment / mass - page.foot(stance).position.x);
                result.singleSupportSeconds += page.dt;
                result.leastMarginMeters = Math.min(result.leastMarginMeters, SOLE_HALF_WIDTH - beside);
            }
        }
        if (task.phase === 'Complete' || task.phase === 'Failed') break;
    }
    const task = page.task();
    const position = page.torso().position;
    return Object.assign(result, { phase: task.phase, reason: task.reason, seconds: task.time, meters: position.z,
        offLineMeters: position.x, slipMeters: page.slip() });
}

// Distance (m) of the right foot from the left one, across the heading.
function footSpacing(page) {
    const yaw = HumanoidBalance.attitude(page.torso().rotation).yaw;
    const [left, right] = page.legs().map(function (leg) { return page.foot(leg).position; });
    return (right.x - left.x) * Math.cos(yaw) - (right.z - left.z) * Math.sin(yaw);
}

// Walks through the scenario with other settings of the balance control, and
// presses the button of the page once at `at` seconds when `button` is given.
function pushedWalk(page, scenario, settings, button, strength, at) {
    const defaults = HumanoidBalance.defaults;
    const saved = Object.assign({}, defaults);
    Object.assign(defaults, settings);
    page.select(scenario);
    Object.assign(defaults, saved);
    const result = { phase: '', reason: '', landings: [], narrowestMeters: 1, rollDegrees: 0,
        airborneSeconds: 0 };
    let pressed = !button;
    for (let i = 0; i < 16 / page.dt; i++) {
        if (!pressed && page.task().time >= at) {
            pressed = true;
            document.getElementById('push-strength').value = strength;
            document.querySelector('[data-push="' + button + '"]').click();
        }
        const count = page.task().count;
        page.step();
        const task = page.task();
        const spacing = footSpacing(page);
        if (task.time > 0.5 && !page.legs().some(function (leg) { return leg.contact; })) result.airborneSeconds += page.dt;
        result.narrowestMeters = Math.min(result.narrowestMeters, spacing);
        result.rollDegrees = Math.max(result.rollDegrees,
            Math.abs(HumanoidBalance.attitude(page.torso().rotation).roll) / DEG);
        if (task.count !== count) result.landings.push({ seconds: task.time, spacingMeters: spacing });
        if (task.phase === 'Complete' || task.phase === 'Failed') break;
    }
    return Object.assign(result, { phase: page.task().phase, reason: page.task().reason, slipMeters: page.slip() });
}

function testPushes(page) {
    const results = [];
    // Two pushes toward the swing foot: it lands sooner and farther out.
    const caught = pushedWalk(page, 'pushed-walk', {});
    const first = caught.landings[0];
    check(caught.phase === 'Complete' && caught.landings.length === 6, 'The pushed robot did not finish its walk.', caught);
    check(first.seconds < 2.2 && first.spacingMeters > 0.38 && caught.landings[3].spacingMeters > 0.3 &&
        Math.abs(caught.landings[5].spacingMeters - 0.27) < 0.02, 'The robot did not step to the side.', caught.landings);
    // The legs do not collide, so the control has to keep them apart.
    check(caught.narrowestMeters > 0.2, 'The feet came too close to each other.', caught.narrowestMeters);
    // A leg that is too long when its foot lands would kick the robot up.
    check(caught.airborneSeconds < 0.02, 'The robot jumped when it landed.', caught.airborneSeconds);
    results.push({ test: 'Pushed walk', firstLandingSeconds: first.seconds, firstSpacingMeters: first.spacingMeters,
        rollDegrees: caught.rollDegrees, slipMeters: caught.slipMeters, airborneSeconds: caught.airborneSeconds });

    // The same pushes without the step, and without any answer.
    for (const settings of [{ step: false }, { step: false, feedback: false, hipLevel: 0 }]) {
        const fallen = pushedWalk(page, 'pushed-walk', settings);
        check(fallen.phase === 'Failed' && fallen.rollDegrees > 10, 'The robot did not need its step.', fallen);
        results.push(Object.assign({ test: 'Pushed walk without a step' }, settings, { reason: fallen.reason }));
    }

    // The soles alone answer a push from behind and one from the front.
    for (const button of ['0,1', '0,-1']) {
        const walked = pushedWalk(page, 'free-walk', {}, button, 3, 2);
        check(walked.phase === 'Complete', 'A push along the walk made the robot fall.', walked);
        results.push({ test: 'Push of 3 N s', direction: button, phase: walked.phase, slipMeters: walked.slipMeters });
    }

    // A push over the outer edge of the only sole on the floor is too much:
    // the foot would have to cross to the other side.
    const lost = pushedWalk(page, 'free-walk', {}, '1,0', 5, 1.85);
    check(lost.phase === 'Failed' && lost.narrowestMeters > 0.15, 'The robot caught a push that is out of its reach.', lost);
    results.push({ test: 'Push of 5 N s over the standing foot', phase: lost.phase, reason: lost.reason });
    return results;
}

export function testFreeWalk(page) {
    const results = [testKinematics(page)];
    const free = walk(page, 'free-walk', 14);
    check(free.phase === 'Complete' && free.seconds < 10 && free.landings.join() === 'Left,Right,Left,Right,Left,Right' &&
        free.meters > 0.95 && free.meters < 1.08, 'The walk without the guide failed.', free);
    check(free.rollDegrees < 1.5 && free.pitchDegrees < 1 && free.yawDegrees < page.yawLimit &&
        Math.abs(free.offLineMeters) < 0.03 && free.slipMeters < 0.08, 'The walk without the guide was not steady.', free);
    check(free.singleSupportSeconds > 2.5 && free.leastMarginMeters > -0.003,
        'The weight left the only sole on the floor.', free);
    results.push(Object.assign({ test: 'Walk without the guide' }, free));

    // It goes on standing where it stopped.
    const start = page.torso().position;
    const from = { x: start.x, z: start.z };
    for (let i = 0; i < 20 / page.dt; i++) page.step();
    const end = page.torso();
    const moved = Math.hypot(end.position.x - from.x, end.position.z - from.z);
    check(moved < 0.005 && Math.abs(HumanoidBalance.attitude(end.rotation).roll) / DEG < 0.5 &&
        page.legs().every(function (leg) { return leg.contact; }), 'The robot did not stand still after the walk.', moved);
    results.push({ test: 'Standing for 20 s without the guide', movedMeters: moved });

    // The same robot without roll joints falls to the side on its first step.
    const locked = walk(page, 'locked-roll', 6);
    check(locked.phase === 'Failed' && locked.landings.length === 0 && locked.rollDegrees > 10,
        'The robot walked with locked roll joints.', locked);
    results.push(Object.assign({ test: 'Locked roll joints' }, locked));

    results.push(...testPushes(page));

    // Changing between the two robots leaves nothing behind.
    page.select('free-walk');
    const counts = JSON.stringify(page.counts());
    for (let i = 0; i < 5; i++) {
        page.select('normal');
        page.select('free-walk');
    }
    check(JSON.stringify(page.counts()) === counts, 'A change of scenario left objects behind.', page.counts());
    results.push({ test: 'Changes of scenario', counts: counts });
    return results;
}
