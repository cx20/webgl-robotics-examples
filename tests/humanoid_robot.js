// Run from the Humanoid Robot sample's browser console.
import { testFreeWalk } from './humanoid-free-walk.js';

export function runHumanoidRobotTests() {
    const results = [];
    function check(ok, message) {
        if (!ok) throw new Error(message);
    }
    function select(name) {
        el('scenario').value = name;
        el('scenario').dispatchEvent(new Event('change'));
    }
    function advance() {
        scene._advancePhysicsEngineStep(DT * 1000);
    }
    function run(name) {
        select(name);
        const landings = [];
        const holds = [0, 0];
        let supportTime = 0;
        let stableStop = 0;
        let stableStand = 0;
        let tookOff = false;
        let startZ = 0;
        let maxPitch = 0;
        let minForward = Infinity;
        let maxForward = -Infinity;
        for (let i = 0; i < 14 / DT; i++) {
            const previous = task.phase;
            const count = task.count;
            const swing = count % 2;
            const foot = legs[swing];
            advance();
            maxPitch = Math.max(maxPitch, Math.abs(torso.rotationQuaternion.toEulerAngles().x));
            if (previous === 'Swing' || previous === 'Shift') {
                const forward = torso.physicsBody.getLinearVelocity().z;
                minForward = Math.min(minForward, forward);
                maxForward = Math.max(maxForward, forward);
            }
            if (previous === 'Stand' && legs.every(leg => leg.contact) && speed < 0.05) {
                stableStand += DT;
            } else if (previous === 'Stand') {
                stableStand = 0;
            }
            if (previous === 'Swing') {
                if (!foot.contact && legs[1 - swing].contact) {
                    tookOff = true;
                    supportTime += DT;
                    holds[1 - swing] = Math.max(holds[1 - swing], supportTime);
                } else {
                    supportTime = 0;
                }
                if (task.count !== count) {
                    check(tookOff && legs.every(leg => leg.contact), 'Counted a step without a contact cycle');
                    if (name === 'normal') check(foot.foot.position.z > startZ + 0.08, 'Landing did not advance');
                    landings.push(foot.name);
                    tookOff = false;
                    supportTime = 0;
                }
            }
            if (task.phase === 'Swing' && (previous !== 'Swing' || task.count !== count)) {
                startZ = legs[task.count % 2].foot.position.z;
            }
            if (previous === 'Settle') {
                stableStop = legs.every(leg => leg.contact) && speed < 0.05 ? stableStop + DT : 0;
            }
            if (task.phase === 'Complete' || task.phase === 'Failed') break;
        }
        const result = { scenario: name, phase: task.phase, reason: task.reason, seconds: task.time,
            meters: torso.position.z, slipMeters: slip, pitchDegrees: maxPitch * 180 / Math.PI,
            forwardSpeed: [minForward, maxForward], landings, holds, stableStand, stableStop };
        results.push(result);
        return result;
    }

    engine.stopRenderLoop();
    try {
        const normal = run('normal');
        check(normal.phase === 'Complete' && normal.seconds <= 8 &&
            normal.meters >= 0.95 && normal.meters <= 1.05 &&
            normal.stableStop >= 1 && normal.landings.join() === 'Left,Right,Left,Right,Left,Right',
            'Six-step walk failed: ' + JSON.stringify(normal));
        // The torso keeps moving forward at a steady speed and stays upright.
        check(normal.pitchDegrees < 1 && normal.forwardSpeed[0] > -0.08 &&
            normal.forwardSpeed[1] < 0.36 && normal.slipMeters < 0.05,
            'Six-step walk was not smooth: ' + JSON.stringify(normal));
        const balance = run('balance');
        check(balance.phase === 'Complete' && balance.stableStand >= 5 &&
            balance.holds.every(seconds => seconds >= 0.5) && balance.pitchDegrees < 0.5,
            'Single-leg holds failed: ' + JSON.stringify(balance));
        const friction = run('low-friction');
        check(friction.phase === 'Failed' && friction.reason === 'Support feet slipped' &&
            friction.slipMeters > normal.slipMeters, 'Low-friction slip was not detected');
        const torque = run('low-torque');
        check(torque.phase === 'Failed' && torque.reason === 'Torso lost its upright posture' &&
            torque.landings.length === 0, 'Low torque did not cause a posture failure');

        select('normal');
        while (ticks < 240 && !task.leftGround) advance();
        check(task.leftGround, 'First swing did not lift off');
        // Give the airborne sole a shape that passes through the floor. Havok
        // keeps an existing contact pair when only the filter of a shape changes.
        const ghost = new BABYLON.PhysicsShapeBox(V.Zero(), BABYLON.Quaternion.Identity(),
            new V(0.15, 2 * ANKLE_HEIGHT, SOLE_LENGTH), scene);
        ghost.filterMembershipMask = 4;
        ghost.filterCollideMask = 0;
        legs[0].foot.physicsBody.shape = ghost;
        for (let i = 0; i < 3 / DT && task.phase !== 'Failed'; i++) advance();
        check(task.phase === 'Failed' && task.count === 0, 'Counted a landing without floor contact');
        results.push({ test: 'Missing touchdown', passed: true });

        select('normal');
        el('pause').click();
        const before = ticks;
        scene.render();
        check(ticks === before, 'Paused physics advanced');
        el('step').click();
        check(paused && ticks === before + 1 && task.time === DT, 'Step did not advance one tick');
        el('pause').click();
        check(!paused && scene.physicsEnabled, 'Resume did not restore physics');
        results.push({ test: 'Pause, step and resume', passed: true });

        select('normal');
        for (let i = 0; i < 600 / DT; i++) {
            advance();
            for (const { mesh } of bodies) {
                check(mesh.position.length() < 8 && Number.isFinite(mesh.rotationQuaternion.length()),
                    'Body state diverged during endurance run');
            }
        }
        check(task.phase === 'Complete' && legs.every(leg => leg.contact) && speed < 0.05,
            'Final stance did not hold');
        results.push({ test: 'Ten simulated minutes', passed: true });

        const meshes = scene.meshes.length;
        for (let i = 0; i < 20; i++) {
            el('reset').click();
            check(task.phase === 'Stand' && task.count === 0 && task.time === 0 && slip === 0 &&
                scene.getPhysicsEngine().getBodies().length === 8 && scene.meshes.length === meshes,
                'Reset did not restore the initial scene');
        }
        results.push({ test: 'Twenty resets', passed: true });
        // The physics viewer draws every body at the size of its collision
        // shape. It draws a Havok box or cylinder shape without its rounded
        // edges: a box 15 mm smaller on every side. The sample therefore
        // uses convex hulls.
        {
            let smallestRatio = 1;
            let bodies = 0;
            for (const body of scene.getPhysicsEngine().getBodies()) {
                const points = body.getGeometry().positions;
                const box = body.shape.getBoundingBox();
                ['x', 'y', 'z'].forEach(function (axis, offset) {
                    const size = box.maximum[axis] - box.minimum[axis];
                    // A flat ground has no thickness.
                    if (size < 0.001) {
                        return;
                    }
                    let low = Infinity;
                    let high = -Infinity;
                    for (let index = offset; index < points.length; index += 3) {
                        low = Math.min(low, points[index]);
                        high = Math.max(high, points[index]);
                    }
                    smallestRatio = Math.min(smallestRatio, (high - low) / size);
                });
                bodies++;
            }
            check(bodies > 0 && smallestRatio > 0.95,
                'The physics viewer draws a collision shape smaller than it is.', [bodies, smallestRatio]);
            results.push({ test: 'Size of the drawn physics shapes', bodies: bodies, smallestRatio: smallestRatio });
        }
        function pose(mesh) {
            return { position: mesh.position, rotation: mesh.rotationQuaternion };
        }
        results.push(...testFreeWalk({
            select, step: advance, dt: DT, legAngles, yawLimit: 3.5,
            task: () => task, legs: () => legs, slip: () => slip,
            counts: () => [scene.meshes.length, scene.getPhysicsEngine().getBodies().length, constraints.length],
            torso: () => pose(torso), foot: leg => pose(leg.foot),
            bodies: () => bodies.filter(body => body.mass).map(body => ({ mass: body.mass, x: body.mesh.position.x }))
        }));
        console.table(results);
        return results;
    } finally {
        select('free-walk');
        engine.runRenderLoop(() => scene.render());
    }
}
