import * as pc from 'playcanvas';

// Run from the PlayCanvas + Ammo.js Quadruped Robot sample's browser console.
export function runQuadrupedRobotTests() {
    const s = window.sample;
    const k = s.QuadrupedKinematics;
    const results = [];
    const check = function (condition, message, detail) {
        if (!condition) {
            throw new Error(message + (detail === undefined
                ? '' : ' ' + JSON.stringify(detail)));
        }
    };
    // Balance: 'control', 'no-steps' (without capture steps) and 'none' walk
    // without a guide, 'guide' with it.
    function choose(balance, terrain) {
        document.getElementById('balance').value = balance || 'control';
        document.getElementById('terrain').value = terrain || 'flat';
    }
    function runScenario(name, seconds, balance, terrain) {
        choose(balance, terrain);
        s.scenario = name;
        s.resetSimulation();
        s.setDemo(true);
        let maximumMass = 0;
        let maximumPitch = 0;
        let tilt = 0;
        let heading = 0;
        let offset = 0;
        let tiltSum = 0;
        let ticks = 0;
        s.advanceFixed(seconds, function () {
            maximumMass = Math.max(maximumMass,
                s.robot.chassisBody.rigidbody.mass);
            maximumPitch = Math.max(maximumPitch,
                Math.abs(s.robot.chassisBody.getEulerAngles().x));
            const q = s.robot.chassisBody.getRotation();
            const attitude = QuadrupedBalance.attitude({ x: -q.x, y: -q.y, z: q.z, w: q.w });
            tilt = Math.max(tilt, Math.abs(attitude.pitch), Math.abs(attitude.roll));
            heading = Math.max(heading, Math.abs(attitude.yaw));
            offset = Math.max(offset, Math.abs(s.robot.chassisBody.getPosition().x));
            tiltSum += attitude.pitch * attitude.pitch + attitude.roll * attitude.roll;
            ticks++;
            return s.task.active;
        });
        return {
            state: s.task.state,
            failure: s.task.lastFailure,
            elapsed: s.task.elapsed,
            // The robot walks to -Z of the right-handed PlayCanvas world,
            // the mirror of +Z in the left-handed Babylon.js sample.
            forward: -s.robot.chassisBody.getPosition().z,
            commanded: s.gaitGenerator.state.commandedDistance,
            slip: s.slipDistance,
            height: s.robot.chassisBody.getPosition().y,
            pitch: maximumPitch,
            tilt: tilt,
            tiltRms: Math.sqrt(tiltSum / ticks),
            heading: heading,
            offset: offset,
            speed: s.robot.chassisBody.rigidbody.linearVelocity.length(),
            contacts: s.robot.legs.filter(function (leg) {
                return leg.contact;
            }).length,
            maximumMass: maximumMass
        };
    }
    s.stopLoop();
    try {
        const homePose = k.forward(k.home.hip, k.home.knee);
        const roundTrip = k.inverse(homePose.foot.z, homePose.foot.y);
        check(k.home.reachable && roundTrip.reachable &&
            Math.abs(roundTrip.hip - k.home.hip) < 0.001 &&
            Math.abs(roundTrip.knee - k.home.knee) < 0.001,
        'Quadruped leg IK did not round trip.');
        check(!k.inverse(1.5, -0.4).reachable,
            'Unreachable quadruped foot target was accepted.');
        results.push({ test: 'Two-link leg IK', passed: true });

        // The shared balance control, without physics: the signs of the angles
        // and of its reactions in the frame +X right, +Y up, +Z forward.
        {
            const half = 0.05;
            const turn = function (axis) {
                const q = { x: 0, y: 0, z: 0, w: Math.cos(half) };
                q[axis] = Math.sin(half);
                return q;
            };
            check(Math.abs(QuadrupedBalance.attitude(turn('x')).pitch - 0.1) < 1e-9 &&
                Math.abs(QuadrupedBalance.attitude(turn('y')).yaw - 0.1) < 1e-9 &&
                Math.abs(QuadrupedBalance.attitude(turn('z')).roll - 0.1) < 1e-9,
            'Pitch, yaw or roll has the wrong axis or sign.');
            const react = function (rotation) {
                const controller = QuadrupedBalance.create({
                    geometry: k.geometry, legs: k.legs,
                    masses: { upper: 0.6, lower: 0.4, foot: 0.2 }
                });
                const pattern = { duty: 0.8, offsets: [0.50, 0.00, 0.75, 0.25] };
                let targets;
                for (let i = 0; i < 480; i++) {
                    targets = [0, 1, 2, 3].map(function () { return { relativeZ: 0.05, lift: 0 }; });
                    controller.update(1 / 240, targets, { gait: 'crawl', duty: 0.8, scale: 1, settled: false, cycle: 0 },
                        pattern, 0.18, 0.5, { mass: 6, x: 0, rotation: rotation, angularVelocity: { x: 0, y: 0, z: 0 } });
                }
                return targets;
            };
            const noseDown = react(turn('x'));
            const rightUp = react(turn('z'));
            const turnedRight = react(turn('y'));
            check(noseDown[0].lift < -0.01 && noseDown[2].lift > 0.01 &&
                rightUp[0].lift < -0.01 && rightUp[1].lift > 0.01,
            'The legs on the low side do not get longer.');
            check(turnedRight[0].relativeZ < turnedRight[1].relativeZ - 0.005,
                'The steps do not turn the robot back to its heading.');
            results.push({ test: 'Signs of the balance control', passed: true });
        }

        choose();
        s.scenario = 'normal';
        s.resetSimulation();
        s.setDemo(false);
        s.gait = 'stand';
        s.advanceFixed(8);
        const standPoint = s.robot.chassisBody.getPosition();
        check(s.robot.legs.every(function (leg) { return leg.contact; }) &&
            Math.abs(standPoint.y - s.BODY_HEIGHT) < 0.025 &&
            Math.abs(standPoint.z) < 0.12 &&
            s.robot.chassisBody.rigidbody.linearVelocity.length() < 0.04,
        'Four-foot stand did not settle.', {
            point: [standPoint.x, standPoint.y, standPoint.z],
            speed: s.robot.chassisBody.rigidbody.linearVelocity.length()
        });
        results.push({ test: 'Physical stand', passed: true });

        const normal = runScenario('normal', 45, 'guide');
        check(normal.state === 'SUCCESS' &&
            normal.forward > 1.8 &&
            normal.forward > 0.70 * normal.commanded &&
            normal.forward < 1.30 * normal.commanded &&
            normal.contacts === 4 &&
            normal.pitch < 2.5 &&
            normal.slip < 0.20 &&
            normal.speed < 0.08,
        'The Crawl/Trot sequence did not complete stably.', normal);
        check(s.counts().bodies === 14 && s.counts().joints === 13,
            'Quadruped physical bodies or joints changed.', s.counts());
        results.push({ test: 'Crawl and Trot on the guide', result: normal });

        // Without a guide: the balance control walks on uneven ground too.
        const free = {};
        for (const terrain of ['flat', 'slope', 'step', 'rough']) {
            const walk = runScenario('normal', 45, 'control', terrain);
            check(walk.state === 'SUCCESS' && walk.contacts === 4 &&
                walk.forward > 0.8 * walk.commanded &&
                walk.tilt < 0.08 && walk.heading < 0.1 && walk.offset < 0.15,
            'The robot did not walk without the guide on the terrain ' + terrain + '.', walk);
            check(s.counts().joints === 12, 'A guide holds the robot.', s.counts());
            free[terrain] = walk;
        }
        const loose = runScenario('normal', 45, 'none');
        check(loose.tiltRms > 3 * free.flat.tiltRms && loose.slip > 2 * free.flat.slip,
            'The balance control does not steady the walk.', [free.flat, loose]);
        results.push({ test: 'Walk without a guide', result: free, withoutControl: loose });

        // Without a push the capture steps do not change the normal walk.
        const noSteps = runScenario('normal', 45, 'no-steps');
        check(noSteps.forward === free.flat.forward && noSteps.tilt === free.flat.tilt,
            'The capture steps change the walk without a push.', [free.flat, noSteps]);
        results.push({ test: 'Walk without capture steps', forward: noSteps.forward });

        // Pushed back and forward during the walk. Without capture steps the
        // robot falls.
        const pushed = runScenario('pushed', 60);
        const recoveries = s.footsteps.state.recoveries;
        const pushedNoSteps = runScenario('pushed', 60, 'no-steps');
        check(pushed.state === 'SUCCESS' && pushed.tilt < 0.3 && recoveries >= 2,
            'The robot did not catch itself after the pushes.', [pushed, recoveries]);
        check(pushedNoSteps.failure === 'Body tipped over',
            'The pushes do not tip the robot over without capture steps.', pushedNoSteps);
        results.push({ test: 'Pushed walk', result: pushed, recoveries: recoveries,
            withoutCaptureSteps: pushedNoSteps.failure });

        // One push as from the buttons of the page.
        const attitudeNow = function () {
            const q = s.robot.chassisBody.getRotation();
            return QuadrupedBalance.attitude({ x: -q.x, y: -q.y, z: q.z, w: q.w });
        };
        const push = function (balance, gaitName, strength, degrees) {
            choose(balance);
            s.scenario = 'normal';
            s.resetSimulation();
            s.setDemo(false);
            s.gait = gaitName;
            const before = gaitName === 'stand' ? 1 : 4.4;
            s.advanceFixed(before);
            s.pushes.push(strength * Math.sin(degrees * Math.PI / 180), strength * Math.cos(degrees * Math.PI / 180));
            const result = { tilt: 0, rise: 0, air: 0 };
            let ticks = Math.round(before / s.TIME_STEP);
            let air = 0;
            s.advanceFixed(8, function () {
                ticks++;
                const attitude = attitudeNow();
                result.tilt = Math.max(result.tilt, Math.abs(attitude.pitch), Math.abs(attitude.roll));
                result.rise = Math.max(result.rise, s.robot.chassisBody.getPosition().y - s.BODY_HEIGHT);
                air = s.robot.legs.some(function (leg) { return ticks - leg.lastContactTick <= 1; }) ? 0 : air + 1;
                result.air = Math.max(result.air, air * s.TIME_STEP);
                return result.tilt < 0.5;
            });
            result.up = result.tilt < 0.5;
            result.calm = result.up && !s.footsteps.state.recovering && Math.abs(attitudeNow().yaw) < 0.1;
            return result;
        };
        const caught = [];
        let noStepsUp = 0;
        for (const gaitName of ['stand', 'crawl', 'trot']) {
            for (let degrees = 0; degrees < 360; degrees += 45) {
                caught.push(push('control', gaitName, 20, degrees));
                noStepsUp += push('no-steps', gaitName, 20, degrees).up;
            }
        }
        const calm = caught.filter(function (result) { return result.calm; });
        const largest = function (name) { return Math.max(...calm.map(function (result) { return result[name]; })); };
        const pushes = { caught: calm.length, withoutCaptureSteps: noStepsUp, of: caught.length,
            tilt: largest('tilt'), rise: largest('rise'), secondsOffTheFloor: largest('air') };
        check(calm.length >= 22 && noStepsUp <= 19, 'The capture steps do not catch enough pushes.', pushes);
        check(pushes.rise < 0.2 && pushes.secondsOffTheFloor < 0.3, 'The robot jumps after a push.', pushes);
        results.push({ test: 'Pushes of 20 N s', result: pushes });

        // The limit for a recovery follows the rocking of the last half cycles. A
        // push across the end of a half cycle (5 s) must not count as rocking.
        const acrossHalf = function (confirm) {
            const usual = s.footsteps.settings.confirm;
            s.footsteps.settings.confirm = confirm === undefined ? usual : confirm;
            const starts = [];
            for (const degrees of [280, 310, 340]) {
                for (const ticks of [21, 18, 15]) {
                    choose();
                    s.scenario = 'normal';
                    s.resetSimulation();
                    s.setDemo(false);
                    s.gait = 'trot';
                    s.advanceFixed(5 - ticks * s.TIME_STEP);
                    s.pushes.push(20 * Math.sin(degrees * Math.PI / 180), 20 * Math.cos(degrees * Math.PI / 180));
                    let elapsed = 0;
                    let started = 1;
                    s.advanceFixed(0.5, function () {
                        elapsed += s.TIME_STEP;
                        if (s.footsteps.state.recovering) {
                            started = Math.min(started, elapsed);
                        }
                    });
                    starts.push(started);
                }
            }
            s.footsteps.settings.confirm = usual;
            return { latest: Math.max(...starts), late: starts.filter(function (time) { return time > 0.25; }).length, of: starts.length };
        };
        const across = acrossHalf();
        const acrossOld = acrossHalf(0);
        check(across.latest < 0.13 && acrossOld.late >= 1,
            'A push across the end of a half cycle starts no recovery in time.', [across, acrossOld]);
        results.push({ test: 'Pushes across the end of a half cycle', latestStartSeconds: across.latest,
            lateOrNoneWithoutTheDelay: acrossOld.late + ' / ' + acrossOld.of });

        // Pushed back at the end of the crawl, the robot still completes the task:
        // the way of a recovery is no part of the walk.
        choose();
        s.scenario = 'normal';
        s.resetSimulation();
        let sent = false;
        s.advanceFixed(45, function () {
            if (!sent && s.task.state === 'CRAWL' && s.task.stateElapsed > 11.8) {
                sent = true;
                s.pushes.push(0, -16);
            }
            return s.task.active;
        });
        check(sent && s.task.state === 'SUCCESS', 'A push between crawl and trot failed the task.',
            { sent: sent, failure: s.task.lastFailure });
        results.push({ test: 'Pushed between crawl and trot', state: s.task.state });

        // Standing, the robot creeps back by about 2 mm/s with this engine. After
        // a push it stands again and does not creep faster.
        const creep = function () {
            const from = s.robot.chassisBody.getPosition().clone();
            s.advanceFixed(20);
            return from.distance(s.robot.chassisBody.getPosition());
        };
        const crept = {};
        for (const strength of [0, 16]) {
            push('control', 'stand', strength, 60);
            crept[strength] = creep();
        }
        check(crept[16] < crept[0] + 0.01 && crept[16] < 0.06 && !s.footsteps.state.recovering,
            'The robot creeps after a push.', crept);
        results.push({ test: 'Standing after a push', metersIn20Seconds: crept });

        // The buttons push along the axes of the walk, and the control sees the
        // same direction. In the scene Z is mirrored.
        for (const [direction, name, sign] of [['1,0', 'x', 1], ['-1,0', 'x', -1], ['0,1', 'z', 1], ['0,-1', 'z', -1]]) {
            s.resetSimulation();
            document.querySelector('[data-push="' + direction + '"]').click();
            s.advanceFixed(0.1);
            const position = s.robot.chassisBody.getPosition();
            const moved = name === 'x' ? position.x : -position.z;
            check(sign * moved > 0.01 && sign * s.footsteps.state.measured[name] > 0.1,
                'The push button ' + direction + ' has the wrong direction.', { moved: moved });
        }
        results.push({ test: 'Push buttons', passed: true });

        const payload = runScenario('payload', 45);
        check(payload.state === 'SUCCESS' &&
            payload.maximumMass >= 9.5 &&
            payload.forward > 0.70 * payload.commanded &&
            payload.slip < 0.8,
        'Payload gait failed.', payload);
        results.push({ test: 'Payload gait', result: payload });

        const lowFriction = runScenario('low-friction', 35);
        check(lowFriction.state === 'FAIL' &&
            lowFriction.failure.indexOf('Feet slipped') === 0,
        'Low-friction mode did not report foot slip.', lowFriction);
        results.push({ test: 'Low-friction failure', result: lowFriction });

        const lowTorque = runScenario('low-torque', 12);
        check(lowTorque.state === 'FAIL' &&
            lowTorque.failure === 'Joint torque was insufficient to stand' &&
            lowTorque.height < s.BODY_HEIGHT - 0.12,
        'Low-torque mode did not collapse the quadruped.', lowTorque);
        results.push({ test: 'Low-torque failure', result: lowTorque });

        // A robot without a guide can fall over; the task has to notice it.
        choose();
        s.scenario = 'normal';
        s.resetSimulation();
        s.task.update(s.TIME_STEP, { finite: true, tipped: true, contacts: 4 });
        check(s.task.state === 'FAIL' && s.task.lastFailure === 'Body tipped over',
            'A robot that has tipped over did not fail the task.');
        results.push({ test: 'Tipped robot', failure: s.task.lastFailure });

        s.scenario = 'normal';
        s.resetSimulation();
        s.task.pause();
        const elapsed = s.task.elapsed;
        s.advanceFixed(2);
        check(s.task.elapsed === elapsed, 'Paused quadruped task advanced.');
        s.task.step();
        s.advanceFixed(s.TIME_STEP);
        check(s.task.elapsed > elapsed, 'Quadruped Step Task did not advance.');
        results.push({ test: 'Pause and step', passed: true });

        s.resetSimulation();
        s.setDemo(true);
        s.advanceFixed(60, function () {
            s.robot.bodies.forEach(function (body) {
                const point = body.getPosition();
                check([point.x, point.y, point.z].every(Number.isFinite) &&
                    point.length() < 10, 'Quadruped state became non-finite.');
            });
        });
        results.push({ test: 'Endurance stability', passed: true });

        const counts = JSON.stringify(s.counts());
        for (let index = 0; index < 10; index++) {
            s.resetSimulation();
            s.setDemo(false);
        }
        s.resetSimulation();
        check(JSON.stringify(s.counts()) === counts,
            'Quadruped reset leaked components.', [counts, s.counts()]);
        check(s.task.state === 'STAND' &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked,
        'Quadruped reset did not restore defaults.');
        check(document.getElementById('status').textContent.startsWith(
            s.device.isWebGPU ? 'WebGPU' : 'WebGL 2'),
        'Quadruped graphics status is incorrect.');
        results.push({ test: 'Reset and renderer', counts: JSON.parse(counts) });
        // Show Physics Shapes draws every collision shape as the wireframe of
        // a mesh of its size, at its place. The shapes were drawn as
        // translucent surfaces of the size of the meshes, which did not show.
        {
            s.resetSimulation();
            s.advanceFixed(0.5);
            const boundsOf = function (position, rotation, half) {
                const matrix = new pc.Mat4().setTRS(pc.Vec3.ZERO, rotation, pc.Vec3.ONE).data;
                const reach = [0, 1, 2].map(function (row) {
                    return Math.abs(matrix[row]) * half[0] + Math.abs(matrix[4 + row]) * half[1] +
                        Math.abs(matrix[8 + row]) * half[2];
                });
                return [position.x - reach[0], position.y - reach[1], position.z - reach[2],
                    position.x + reach[0], position.y + reach[1], position.z + reach[2]];
            };
            const shapes = [];
            for (const collision of s.app.root.findComponents('collision')) {
                if (!collision.enabled || !collision.entity.enabled || collision.type === 'compound') {
                    continue;
                }
                const half = collision.type === 'box'
                    ? [collision.halfExtents.x, collision.halfExtents.y, collision.halfExtents.z]
                    : [collision.radius, collision.radius, collision.radius];
                if (collision.type !== 'box' && collision.type !== 'sphere') {
                    half[collision.axis] = collision.height / 2;
                }
                // A part that is switched off keeps a shape of 1 mm.
                if (Math.max.apply(null, half) < 0.002) {
                    continue;
                }
                shapes.push({
                    name: collision.entity.name,
                    bounds: boundsOf(collision.entity.getPosition(), collision.entity.getRotation(), half)
                });
            }
            const wireframes = function () {
                const list = [];
                for (const render of s.app.root.findComponents('render')) {
                    if (render.renderStyle !== pc.RENDERSTYLE_WIREFRAME || !render.enabled ||
                        !render.entity.enabled) {
                        continue;
                    }
                    for (const instance of render.meshInstances) {
                        const center = instance.aabb.center;
                        const reach = instance.aabb.halfExtents;
                        list.push([center.x - reach.x, center.y - reach.y, center.z - reach.z,
                            center.x + reach.x, center.y + reach.y, center.z + reach.z]);
                    }
                }
                return list;
            };
            const drawn = wireframes();
            let largest = 0;
            let worst = '';
            for (const shape of shapes) {
                let nearest = Infinity;
                for (const bounds of drawn) {
                    nearest = Math.min(nearest, Math.max.apply(null, bounds.map(function (value, index) {
                        return Math.abs(value - shape.bounds[index]);
                    })));
                }
                if (nearest > largest) {
                    largest = nearest;
                    worst = shape.name;
                }
            }
            const toggle = document.getElementById('shapes');
            toggle.checked = false;
            toggle.dispatchEvent(new Event('change', { bubbles: true }));
            const hidden = wireframes().length;
            toggle.checked = true;
            toggle.dispatchEvent(new Event('change', { bubbles: true }));
            check(shapes.length > 0 && largest < 0.001 && hidden === 0 &&
                wireframes().length === drawn.length,
            'Show Physics Shapes does not draw the collision shapes.',
            { shapes: shapes.length, wireframes: drawn.length, largest: largest, worst: worst, hidden: hidden });
            results.push({
                test: 'Physics shapes',
                shapes: shapes.length,
                wireframes: drawn.length,
                largestDifferenceMillimeters: largest * 1000
            });
        }
        console.table(results);
        return results;
    } finally {
        choose();
        s.scenario = 'normal';
        s.resetSimulation();
        s.startLoop();
    }
}
