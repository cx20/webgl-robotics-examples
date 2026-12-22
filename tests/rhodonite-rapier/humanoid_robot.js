// Run from the Rhodonite + Rapier Humanoid Robot sample's browser console.
import { testFreeWalk } from '../humanoid-free-walk.js';

export function runHumanoidRobotTests() {
    const s = window.sample;
    const results = [];
    function check(condition, message, detail) {
        if (!condition) throw new Error(message +
            (detail === undefined ? '' : ' ' + JSON.stringify(detail)));
    }
    function select(name) {
        s.el('scenario').value = name;
        s.el('scenario').dispatchEvent(new Event('change'));
    }
    function physicalPivot(child, jointIndex) {
        const bodyPosition = child.body.translation();
        const q = child.body.rotation();
        const localY = jointIndex < 2 ? s.LINK_LENGTH / 2 : 0;
        return {
            x: bodyPosition.x +
                2 * (q.x * q.y - q.z * q.w) * localY,
            y: bodyPosition.y +
                (1 - 2 * (q.x * q.x + q.z * q.z)) * localY,
            z: bodyPosition.z +
                2 * (q.y * q.z + q.x * q.w) * localY
        };
    }
    function visualJointError() {
        let maximumHub = 0;
        let maximumAxis = 0;
        s.legs.forEach(function (leg) {
            check(leg.hubs.length === 3 && leg.axes.length === 3 &&
                leg.joints.length === 3,
            'A humanoid leg does not have three visual joints.');
            leg.joints.forEach(function (joint, index) {
                const expected = physicalPivot(joint.child, index);
                const hub = leg.hubs[index].position;
                const axis = leg.axes[index].position;
                maximumHub = Math.max(maximumHub, Math.hypot(
                    expected.x - hub.x,
                    expected.y - hub.y,
                    expected.z - hub.z));
                maximumAxis = Math.max(maximumAxis, Math.hypot(
                    expected.x - axis.x,
                    expected.y - axis.y,
                    expected.z - axis.z));
            });
        });
        return { hub: maximumHub, axis: maximumAxis };
    }
    function checkVisualJoints(stage) {
        const error = visualJointError();
        check(error.hub < 1e-5 && error.axis < 1e-5,
            'The humanoid hubs or joint axes detached from their physical pivots.',
            { stage, error });
        return error;
    }
    function run(name) {
        select(name);
        let maximumPitch = 0;
        let stableStop = 0;
        const landings = [];
        let tookOff = false;
        let previousCount = 0;
        s.advanceFixed(15, function () {
            maximumPitch = Math.max(maximumPitch,
                Math.abs(s.torso.getEulerAngles().x));
            if (s.task.phase === 'Swing') {
                const support = s.legs[1 - s.task.swing];
                if (!s.legs[s.task.swing].contact && support.contact) {
                    tookOff = true;
                }
            }
            if (s.task.count !== previousCount) {
                landings.push(s.legs[(s.task.count - 1) % 2].name);
            }
            if (s.task.phase === 'Settle') {
                stableStop = s.legs.every(function (leg) {
                    return leg.contact;
                }) && s.speed < 0.05
                    ? stableStop + s.DT : 0;
            }
            previousCount = s.task.count;
            return !['Complete', 'Failed'].includes(s.task.phase);
        });
        return {
            scenario: name,
            phase: s.task.phase,
            reason: s.task.reason,
            seconds: s.task.time,
            travel: s.torso.getPosition().z,
            slip: s.slip,
            maximumPitch,
            contacts: s.legs.filter(function (leg) {
                return leg.contact;
            }).length,
            count: s.task.count,
            landings,
            stableStop,
            tookOff
        };
    }
    s.stopLoop();
    try {
        const home = s.legAngles(0, 0);
        check(home.every(Number.isFinite) &&
            Math.hypot(0, 0.72) > 0.7,
        'Humanoid leg IK produced an invalid home pose.');
        select('normal');
        for (const leg of s.legs) {
            const knee = physicalPivot(leg.shin, 1);
            check(Math.abs(knee.z - s.LINK_LENGTH * Math.sin(home[0])) < 1e-5 &&
                knee.z < 0 && Math.abs(leg.hubs[1].position.z - knee.z) < 1e-5,
            'The home knee should bend toward native -Z, in front of the hip.', leg.name);
        }

        const normal = run('normal');
        check(s.torso.body.translation().z < -0.72 &&
            s.torso.mesh.position.z < -0.72 &&
            s.el('travel').textContent === normal.travel.toFixed(2) + ' m' &&
            Math.abs(s.forwardSpeed() + s.torso.body.linvel().z) < 1e-6,
        'Walking forward did not map native -Z to positive travel and speed.');
        check(normal.phase === 'Complete' &&
            normal.seconds < 11 &&
            normal.travel > 0.72 &&
            normal.travel < 1.42 &&
            normal.count === 6 &&
            normal.contacts === 2 &&
            normal.landings.length === 6 &&
            normal.tookOff &&
            normal.slip < 0.35 &&
            normal.maximumPitch < 6,
        'The six-step humanoid walk failed.', normal);
        results.push({ test: 'Six-step physical walk', result: normal });
        const afterWalk = checkVisualJoints('after six-step walk');
        results.push({
            test: 'Six visible joint hubs and axes',
            maximumErrorMeters: afterWalk
        });

        const balance = run('balance');
        check(balance.phase === 'Complete' &&
            balance.count === 2 &&
            balance.seconds >= 8 &&
            balance.maximumPitch < 6,
        'Single-leg balance holds failed.', balance);
        results.push({ test: 'Balance holds', result: balance });

        const friction = run('low-friction');
        check(friction.phase === 'Failed' &&
            friction.reason === 'Support feet slipped' &&
            friction.slip > normal.slip,
        'Low-friction failure was not detected.', friction);
        results.push({ test: 'Low-friction failure', result: friction });

        const torque = run('low-torque');
        check(torque.phase === 'Failed' &&
            torque.reason === 'Torso lost its upright posture' &&
            torque.count === 0,
        'Low-torque posture failure was not detected.', torque);
        results.push({ test: 'Low-torque failure', result: torque });

        select('normal');
        for (let tick = 0; tick < Math.round(3 / s.DT); tick++) {
            s.advanceFixed(s.DT);
            if (s.task.phase === 'Swing' && s.task.leftGround) break;
        }
        check(s.task.leftGround, 'The first swing did not leave ground.');
        s.ghostFoot(s.task.swing);
        s.advanceFixed(3, function () {
            return s.task.phase !== 'Failed';
        });
        check(s.task.phase === 'Failed' && s.task.count === 0,
            'A missing touchdown was counted as a step.');
        results.push({ test: 'Contact-gated landing', passed: true });

        select('normal');
        s.el('pause').click();
        const before = s.ticks;
        s.advanceFrame(100);
        check(s.ticks === before, 'Paused humanoid physics advanced.');
        s.el('step').click();
        check(s.paused && s.ticks === before + 1 &&
            Math.abs(s.task.time - s.DT) < 1e-9,
        'Humanoid Step did not advance exactly one tick.');
        s.el('pause').click();
        check(!s.paused, 'Resume did not restore humanoid physics.');
        results.push({ test: 'Pause, step and resume', passed: true });

        const counts = JSON.stringify(s.counts());
        for (let index = 0; index < 5; index++) {
            s.el('reset').click();
            check(s.task.phase === 'Stand' &&
                s.task.count === 0 &&
                s.task.time === 0 &&
                s.slip === 0 &&
                JSON.stringify(s.counts()) === counts,
            'Humanoid reset did not restore initial state.');
        }
        check(s.counts().bodies === 8 &&
            s.counts().joints === 7 &&
            document.getElementById('status').textContent.startsWith(
                s.renderer),
        'Humanoid body count or renderer status changed.', s.counts());
        checkVisualJoints('after reset');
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
        const pose = function (record) {
            return { position: record.getPosition(), rotation: record.getRotation() };
        };
        results.push(...testFreeWalk({
            select, step() { s.advanceFixed(s.DT); }, dt: s.DT,
            legAngles: s.legAngles, yawLimit: 1,
            task() { return s.task; },
            legs() { return s.legs; },
            slip() { return s.slip; },
            counts: s.counts,
            torso() { return pose(s.torso); },
            foot(leg) { return pose(leg.foot); },
            bodies() {
                return s.bodies.filter(function (entry) { return entry.mass > 0; })
                    .map(function (entry) {
                        return { mass: entry.mass, x: entry.body.getPosition().x };
                    });
            }
        }));
        console.table(results);
        return results;
    } finally {
        select('free-walk');
        s.startLoop();
    }
}
