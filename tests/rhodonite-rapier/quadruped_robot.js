// Run from the Rhodonite + Rapier Quadruped Robot sample's browser console.
export function runQuadrupedRobotTests() {
    const s = window.sample;
    const k = s.QuadrupedKinematics;
    const results = [];
    function check(condition, message, detail) {
        if (!condition) throw new Error(message +
            (detail === undefined ? '' : ' ' + JSON.stringify(detail)));
    }
    function pitch(record) {
        const q = record.getRotation();
        return Math.atan2(
            2 * (q.w * q.x + q.y * q.z),
            1 - 2 * (q.x * q.x + q.y * q.y));
    }
    function speed(record) {
        const v = record.body.linvel();
        return Math.hypot(v.x, v.y, v.z);
    }
    // Balance: 'control' and 'none' walk without a guide, 'guide' with it.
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
                Math.abs(pitch(s.robot.chassisBody)));
            const attitude = QuadrupedBalance.attitude(s.robot.chassisBody.getRotation());
            tilt = Math.max(tilt, Math.abs(attitude.pitch), Math.abs(attitude.roll));
            heading = Math.max(heading, Math.abs(attitude.yaw));
            offset = Math.max(offset, Math.abs(s.robot.chassisBody.getPosition().x));
            tiltSum += attitude.pitch * attitude.pitch + attitude.roll * attitude.roll;
            ticks++;
            return s.task.active;
        });
        const point = s.robot.chassisBody.getPosition();
        return {
            state: s.task.state,
            failure: s.task.lastFailure,
            elapsed: s.task.elapsed,
            forward: point.z,
            commanded: s.gaitGenerator.state.commandedDistance,
            slip: s.slipDistance,
            height: point.y,
            pitch: maximumPitch,
            tilt: tilt,
            tiltRms: Math.sqrt(tiltSum / ticks),
            heading: heading,
            offset: offset,
            speed: speed(s.robot.chassisBody),
            contacts: s.robot.legs.filter(function (leg) {
                return leg.contact;
            }).length,
            maximumMass
        };
    }
    s.stopLoop();
    try {
        const homePose = k.forward(k.home.hip, k.home.knee);
        const roundTrip = k.inverse(homePose.foot.z, homePose.foot.y);
        check(k.home.reachable && roundTrip.reachable &&
            Math.abs(roundTrip.hip - k.home.hip) < 0.001 &&
            Math.abs(roundTrip.knee - k.home.knee) < 0.001,
        'Quadruped two-link IK did not round trip.');
        check(!k.inverse(1.5, -0.4).reachable,
            'Unreachable quadruped target was accepted.');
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
        for (const leg of s.robot.legs) {
            const hipZ = leg.spec.z * k.geometry.hipZ;
            const footZ = hipZ + homePose.foot.z;
            check(Math.abs(s.robot.jointAxes[leg.index].position.z + hipZ) < 1e-5 &&
                Math.abs(leg.foot.body.translation().z + footZ) < 1e-5 &&
                Math.abs(leg.target.position.z + footZ) < 1e-5 &&
                Math.abs(leg.targetFoot.z - footZ) < 1e-5 &&
                Math.abs(s.getJointAngle(leg, 'hip') - k.home.hip) < 0.001 &&
                Math.abs(s.getJointAngle(leg, 'knee') - k.home.knee) < 0.001,
            'Leg pivots, foot targets or angles are in the wrong frame.', leg.spec.name);
        }
        s.gait = 'stand';
        s.advanceFixed(8);
        const stand = s.robot.chassisBody.getPosition();
        check(s.robot.legs.every(function (leg) { return leg.contact; }) &&
            Math.abs(stand.y - s.BODY_HEIGHT) < 0.035 &&
            Math.abs(stand.z) < 0.14 &&
            speed(s.robot.chassisBody) < 0.06,
        'Four-foot physical stand did not settle.', {
            point: stand, speed: speed(s.robot.chassisBody)
        });
        results.push({ test: 'Physical four-foot stand', passed: true });

        const normal = runScenario('normal', 48, 'guide');
        check(s.robot.chassisBody.body.translation().z < -1.6 &&
            s.robot.bodyMarker.position.z < -1.6,
        'Positive forward travel did not move the chassis and its marker along native -Z.');
        check(normal.state === 'SUCCESS' &&
            normal.forward > 1.6 &&
            normal.forward > 0.68 * normal.commanded &&
            normal.forward < 1.32 * normal.commanded &&
            normal.contacts === 4 &&
            normal.pitch < 0.08 &&
            normal.slip < 0.25 &&
            normal.speed < 0.10,
        'The Crawl/Trot task did not complete stably.', normal);
        check(s.counts().bodies === 14 &&
            s.counts().joints === 13,
        'Quadruped body or joint counts changed.', s.counts());
        results.push({ test: 'Crawl and Trot on the guide', result: normal });

        // Without a guide: the balance control walks on uneven ground too.
        const free = {};
        for (const terrain of ['flat', 'rough']) {
            const walk = runScenario('normal', 48, 'control', terrain);
            check(walk.state === 'SUCCESS' && walk.contacts === 4 &&
                walk.forward > 0.8 * walk.commanded &&
                walk.tilt < 0.08 && walk.heading < 0.1 && walk.offset < 0.15,
            'The robot did not walk without the guide on the terrain ' + terrain + '.', walk);
            check(s.counts().joints === 12, 'A guide holds the robot.', s.counts());
            free[terrain] = walk;
        }
        const loose = runScenario('normal', 48, 'none');
        check(loose.tiltRms > 3 * free.flat.tiltRms && loose.slip > 2 * free.flat.slip,
            'The balance control does not steady the walk.', [free.flat, loose]);
        results.push({ test: 'Walk without a guide', result: free, withoutControl: loose });

        const payload = runScenario('payload', 50);
        check(payload.state === 'SUCCESS' &&
            payload.maximumMass >= 9.5 &&
            payload.forward > 0.65 * payload.commanded &&
            payload.slip < 0.8,
        'Payload gait failed.', payload);
        results.push({ test: 'Payload gait', result: payload });

        const lowFriction = runScenario('low-friction', 40);
        check(lowFriction.state === 'FAIL' &&
            lowFriction.failure.indexOf('Feet slipped') === 0,
        'Low foot friction did not report a slip failure.',
        lowFriction);
        results.push({ test: 'Low-friction failure', result: lowFriction });

        const lowTorque = runScenario('low-torque', 14);
        check(lowTorque.state === 'FAIL' &&
            lowTorque.failure === 'Joint torque was insufficient to stand' &&
            lowTorque.height < s.BODY_HEIGHT - 0.12,
        'Low joint torque did not collapse the quadruped.',
        lowTorque);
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
        check(s.task.elapsed === elapsed, 'Paused task advanced.');
        s.task.step();
        s.advanceFixed(s.TIME_STEP);
        check(s.task.elapsed > elapsed, 'Step Task did not advance.');
        results.push({ test: 'Pause and step', passed: true });

        const counts = JSON.stringify(s.counts());
        for (let index = 0; index < 5; index++) {
            s.resetSimulation();
            s.setDemo(false);
        }
        s.resetSimulation();
        check(JSON.stringify(s.counts()) === counts,
            'Quadruped reset leaked objects.', [counts, s.counts()]);
        check(s.task.state === 'STAND' &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            document.getElementById('status').textContent.startsWith(
                s.renderer),
        'Quadruped defaults or renderer status are incorrect.');
        results.push({
            test: 'Reset cleanup and renderer',
            counts: JSON.parse(counts),
            renderer: s.renderer
        });
        // Show Physics Shapes draws every Rapier collider as the wireframe of
        // a shape of its size, at its place. The shapes were drawn as
        // translucent surfaces of the size of the meshes, which did not show.
        {
            s.resetSimulation();
            s.advanceFixed(0.5);
            const Rn = s.app.Rn;
            const boundsOf = function (position, q, half) {
                const rows = [
                    [1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.z * q.w), 2 * (q.x * q.z + q.y * q.w)],
                    [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z - q.x * q.w)],
                    [2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w), 1 - 2 * (q.x * q.x + q.y * q.y)]
                ];
                const reach = rows.map(function (row) {
                    return Math.abs(row[0]) * half[0] + Math.abs(row[1]) * half[1] + Math.abs(row[2]) * half[2];
                });
                return [position.x - reach[0], position.y - reach[1], position.z - reach[2],
                    position.x + reach[0], position.y + reach[1], position.z + reach[2]];
            };
            const multiply = function (a, b) {
                return {
                    x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                    y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                    z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
                    w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z
                };
            };
            const shapes = [];
            // A body that was moved by hand takes its colliders along in the next step.
            s.world.propagateModifiedBodyPositionsToColliders();
            s.world.colliders.forEach(function (collider) {
                const position = collider.translation();
                const rotation = collider.rotation();
                // A compound shape is drawn as its parts.
                const parts = collider.shape.shapes ? collider.shape.shapes.map(function (part, index) {
                    const local = collider.shape.positions[index];
                    const offset = multiply(multiply(rotation, { x: local.x, y: local.y, z: local.z, w: 0 }),
                        { x: -rotation.x, y: -rotation.y, z: -rotation.z, w: rotation.w });
                    return {
                        shape: part,
                        position: { x: position.x + offset.x, y: position.y + offset.y, z: position.z + offset.z },
                        rotation: multiply(rotation, collider.shape.rotations[index])
                    };
                }) : [{ shape: collider.shape, position: position, rotation: rotation }];
                for (const part of parts) {
                    const half = part.shape.halfExtents
                        ? [part.shape.halfExtents.x, part.shape.halfExtents.y, part.shape.halfExtents.z]
                        : [part.shape.radius,
                            part.shape.halfHeight === undefined ? part.shape.radius : part.shape.halfHeight,
                            part.shape.radius];
                    // A part that is switched off keeps a shape of 1 mm.
                    if (!collider.isEnabled() || Math.max.apply(null, half) < 0.002) {
                        continue;
                    }
                    shapes.push({
                        handle: collider.handle,
                        bounds: boundsOf(part.position, part.rotation, half)
                    });
                }
            });
            const wireframes = function () {
                const list = [];
                for (const entity of s.app.renderPass.entities) {
                    const component = entity.getMesh && entity.getMesh();
                    const primitive = component && component.mesh && component.mesh.primitives[0];
                    const node = entity.getSceneGraph();
                    if (!primitive || primitive.primitiveMode !== Rn.PrimitiveMode.Lines || !node.isVisible) {
                        continue;
                    }
                    const box = node.worldMergedAABB;
                    list.push([box.minPoint.x, box.minPoint.y, box.minPoint.z,
                        box.maxPoint.x, box.maxPoint.y, box.maxPoint.z]);
                }
                return list;
            };
            const drawn = wireframes();
            let largest = 0;
            let worst = -1;
            for (const shape of shapes) {
                let nearest = Infinity;
                for (const bounds of drawn) {
                    nearest = Math.min(nearest, Math.max.apply(null, bounds.map(function (value, index) {
                        return Math.abs(value - shape.bounds[index]);
                    })));
                }
                if (nearest > largest) {
                    largest = nearest;
                    worst = shape.handle;
                }
            }
            const toggle = document.getElementById('shapes');
            toggle.checked = false;
            toggle.dispatchEvent(new Event('change', { bubbles: true }));
            const hidden = wireframes().length;
            toggle.checked = true;
            toggle.dispatchEvent(new Event('change', { bubbles: true }));
            // A wireframe is drawn 1 mm outside its shape.
            check(shapes.length > 0 && largest < 0.002 && hidden === 0 &&
                wireframes().length === drawn.length,
            'Show Physics Shapes does not draw the colliders.',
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
