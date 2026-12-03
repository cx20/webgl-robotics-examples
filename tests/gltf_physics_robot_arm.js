// Run from the glTF Physics Robot Arm sample's browser console; no test framework or build is required.
export function runGltfPhysicsRobotArmTests() {
    const results = [];
    const RB = 'KHR_physics_rigid_bodies';
    const SHAPES = 'KHR_implicit_shapes';
    const original = description;
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function near(a, b, tolerance) {
        return Math.abs(a - b) <= tolerance;
    }
    function advance(seconds, inspect) {
        for (let i = 0; i < Math.round(seconds / TIME_STEP); i++) {
            scene._advancePhysicsEngineStep(TIME_STEP * 1000);
            if (inspect && inspect(i) === true) {
                return (i + 1) * TIME_STEP;
            }
        }
        return seconds;
    }
    // A fresh scene of a scenario, without the Auto Demo and with nothing drawn of the shapes.
    function resetFor(key) {
        scenario = key;
        setDemo(false);
        resetSimulation();
        setPhysicsShapes(false);
    }
    // The program of a scenario, from a fresh scene to its end.
    function runStage(key) {
        resetFor(key);
        advance(DEMO_START_SECONDS);
        runProgram();
        advance(60, function () { return task.done; });
        check(task.state === 'DONE', 'The program of a scenario did not end well.', [key, task.state, task.failure, stats.results]);
        return stats;
    }
    function counts() {
        return [scene.meshes.length, scene.materials.length, scene.transformNodes.length,
            scene.getPhysicsEngine().getBodies().length].concat(havok.HP_GetStatistics()[1]);
    }
    // A small file with the extensions and no meshes.
    function file(nodes, root, shapes) {
        return {
            asset: { version: '2.0' }, extensionsUsed: [RB, SHAPES], scene: 0,
            scenes: [{ nodes: nodes.map(function (n, i) { return i; }).filter(function (i) { return !nodes.some(function (n) { return (n.children || []).indexOf(i) >= 0; }); }) }],
            nodes: nodes, extensions: { [RB]: root || {}, [SHAPES]: { shapes: shapes || [] } }
        };
    }
    function paths(list) {
        return list.map(function (e) { return e.path; });
    }

    engine.stopRenderLoop();
    try {
        // The file of the sample: read without a complaint, and every pair of
        // collision filters collides with bit masks as the rule of the
        // specification says.
        {
            const d = original;
            const j1 = d.joints.find(function (j) { return j.name === 'J1 base yaw'; });
            const sensor = d.filters.findIndex(function (f) { return f.systems.indexOf('sensor') >= 0; });
            const arm = d.filters.findIndex(function (f) { return f.systems.indexOf('arm') >= 0; });
            const part = d.filters.findIndex(function (f) { return f.systems.indexOf('part') >= 0; });
            check(d.errors.length === 0 && d.warnings.length === 0 && d.bodies.length === 11 && d.colliders.length === 18 && d.triggers.length === 1 &&
                d.joints.length === 6 && d.filterMismatches.length === 0 && j1.bodyA === -1 && j1.staticA.length === 1 &&
                d.colliders[j1.staticA[0]].name === 'pedestal' && !GP.filtersCollide(d, sensor, arm) && GP.filtersCollide(d, sensor, part),
            'The file of the sample is not read as it should be.', [d.errors, d.warnings, d.filterMismatches]);
            results.push({ test: 'File of the sample', bodies: d.bodies.length, colliders: d.colliders.length, joints: d.joints.length });
        }

        // Mistakes in a file are errors or warnings, with the place in the file.
        {
            const bad = file([
                { name: 'a', extensions: { [RB]: { motion: { mass: 1 }, collider: { geometry: { shape: 9 } } } } },
                { name: 'b', extensions: { [RB]: { motion: { mass: 1 }, collider: { geometry: { shape: 0 }, physicsMaterial: 5 } } } },
                { name: 'c', extensions: { [RB]: { joint: { connectedNode: 99, joint: 0 } } } }
            ], { physicsJoints: [{ limits: [] }] }, [{ type: 'box', box: { size: [1, 1, 1] } }]);
            const e = GP.parse(bad, []);
            // A mistake in the tables stops the reader before the nodes.
            const tables = GP.parse(file([{ name: 'a' }], { collisionFilters: [{ collisionSystems: ['x'], collideWithSystems: ['y'], notCollideWithSystems: ['z'] }] }), []);
            const errorPaths = paths(e.errors).concat(paths(tables.errors));
            const warned = GP.parse(file([
                { name: 'body', translation: [0, 1, 0], extensions: { [RB]: { motion: { mass: 1 }, collider: { geometry: { shape: 0 } } } } },
                { name: 'flat', scale: [0, 0, 0], extensions: { [RB]: { collider: { geometry: { shape: 0 } } } } },
                { name: 'frame', translation: [0, 0.99, 0], extensions: { [RB]: { joint: { connectedNode: 0, joint: 0 } } } }
            ], { physicsJoints: [{ limits: [{ linearAxes: [0, 1, 2], min: 0, max: 0 }] }] }, [{ type: 'box', box: { size: [0.1, 0.1, 0.1] } }]), []);
            const warningPaths = paths(warned.warnings);
            check(errorPaths.indexOf('/nodes/0/extensions/' + RB + '/collider/geometry/shape') >= 0 &&
                errorPaths.indexOf('/nodes/1/extensions/' + RB + '/collider/physicsMaterial') >= 0 &&
                errorPaths.indexOf('/nodes/2/extensions/' + RB + '/joint/connectedNode') >= 0 &&
                errorPaths.indexOf('/extensions/' + RB + '/collisionFilters/0') >= 0 &&
                GP.parse({ asset: { version: '1.0' } }, []).errors.length === 1 &&
                warned.errors.length === 0 && warningPaths.indexOf('/nodes/1/extensions/' + RB + '/collider') >= 0 &&
                warningPaths.indexOf('/nodes/2/extensions/' + RB + '/joint') >= 0 && warned.colliders.length === 1,
            'Mistakes in a file are not reported where they are.', [e.errors, tables.errors, warned.warnings]);
            results.push({ test: 'Errors and warnings', errors: errorPaths, warnings: warningPaths });
        }

        // Physics materials combine by the rule of the specification, and
        // collision filters by theirs.
        {
            const m = function (f, r, fc, rc) { return { staticFriction: f, dynamicFriction: f, restitution: r, frictionCombine: fc, restitutionCombine: rc }; };
            // "average" comes first, then "minimum", "maximum" and "multiply";
            // a material that does not say leaves it to the other.
            const avg = GP.contactValues(m(0.2, 0.4), m(0.6, 0.8));
            const first = GP.contactValues(m(0.2, 0.4, 'minimum'), m(0.6, 0.8, 'average', 'maximum'));
            const max = GP.contactValues(m(0.5, 0.4, 'multiply'), m(0.6, 0.5, 'maximum', 'minimum'));
            const mul = GP.contactValues(m(0.5, 0.4, 'multiply', 'multiply'), m(0.6, 0.5, 'multiply'));
            const f = GP.parse(file([], { collisionFilters: [
                { collisionSystems: ['a'] }, { collisionSystems: ['b'], collideWithSystems: ['a'] }, { collisionSystems: ['c'], notCollideWithSystems: ['a'] }
            ] }), []);
            // A collider without a filter is in no system, so it collides with
            // every filter that does not list it out.
            check(near(avg.staticFriction, 0.4, 1e-12) && near(avg.restitution, 0.6, 1e-12) && near(first.staticFriction, 0.4, 1e-12) &&
                near(first.restitution, 0.8, 1e-12) && near(max.staticFriction, 0.6, 1e-12) && near(max.restitution, 0.4, 1e-12) &&
                near(mul.staticFriction, 0.3, 1e-12) && near(mul.restitution, 0.2, 1e-12) &&
                GP.filtersCollide(f, 0, 1) && !GP.filtersCollide(f, 1, 2) && !GP.filtersCollide(f, 0, 2) && GP.filtersCollide(f, -1, 2) &&
                GP.filtersCollide(f, -1, 1) && f.filterMismatches.length === 0,
            'Materials or filters do not combine by the specification.', [avg, first, max, mul, f.filterMismatches]);
            results.push({ test: 'Materials and filters', average: avg.staticFriction, averageFirst: first.staticFriction, maximum: max.staticFriction, multiply: mul.staticFriction });
        }

        // A small file built in Havok (the plane is static, so the box is
        // body 0): a plane without a size, a box that
        // starts with velocities of its node, a kinematic body, a tapered
        // cylinder and a tapered capsule.
        {
            const quarter = [0, Math.SQRT1_2, 0, Math.SQRT1_2];
            const small = GP.parse(file([
                { name: 'ground', extensions: { [RB]: { collider: { geometry: { shape: 0 } } } } },
                { name: 'thrown box', translation: [0, 0.5, 0], rotation: quarter,
                    extensions: { [RB]: { motion: { mass: 2, linearVelocity: [1, 0, 0], angularVelocity: [0, 0, 1] }, collider: { geometry: { shape: 1 } } } } },
                { name: 'carried', translation: [1, 0.3, 0], extensions: { [RB]: { motion: { isKinematic: true, linearVelocity: [0, 0, 0.2] }, collider: { geometry: { shape: 2 } } } } },
                { name: 'cone', translation: [-1, 0.2, 0], extensions: { [RB]: { motion: { mass: 1 }, collider: { geometry: { shape: 3 } } } } },
                { name: 'pear', translation: [-1, 0.2, 1], extensions: { [RB]: { motion: { mass: 1 }, collider: { geometry: { shape: 4 } } } } }
            ], {}, [
                { type: 'plane', plane: {} },
                { type: 'box', box: { size: [0.2, 0.1, 0.3] } },
                { type: 'sphere', sphere: { radius: 0.05 } },
                { type: 'cylinder', cylinder: { height: 0.2, radiusTop: 0.02, radiusBottom: 0.08 } },
                { type: 'capsule', capsule: { height: 0.1, radiusTop: 0.02, radiusBottom: 0.06 } }
            ]), []);
            useDescription(small);
            setPhysicsShapes(false);
            const box = world.bodies[0].body;
            const v = box.getLinearVelocity(), w = box.getAngularVelocity();
            const kinematic = world.bodies[1].body.getMotionType() === BABYLON.PhysicsMotionType.ANIMATED;
            const notes = world.notes.join(' ');
            advance(2);
            const rest = world.bodies.map(function (b) { return b.node.position.y; });
            const carried = world.bodies[1].node.position;
            check(small.errors.length === 0 && near(v.z, -1, 1e-6) && near(v.x, 0, 1e-6) && near(w.x, 1, 1e-6) && kinematic &&
                /ground: a plane is a box/.test(notes) && /pear: a capsule with two radii/.test(notes) &&
                near(rest[0], 0.05, 0.002) && near(rest[2], 0.1, 0.003) && rest[3] > 0 && rest[3] < 0.2 &&
                near(carried.y, 0.3, 1e-6) && near(carried.z, 0.4, 0.005),
            'A small file is not built as it says.', [small.errors, [v.x, v.y, v.z], [w.x, w.y, w.z], notes, rest, carried.z]);
            useDescription(original);
            results.push({ test: 'Small file in Havok', notes: world.notes.length, boxRest: rest[0], coneRest: rest[2] });
        }

        // The stages of the Auto Demo, each measured against the numbers of the file.
        {
            const load = runStage('load');
            const drive = runStage('drive');
            const small = drive.marks.small.facts;
            const gravity = runStage('gravity');
            const limits = runStage('limits');
            const pick = runStage('pick');
            const slip = GP.V.length(GP.V.sub(pick.marks.carried.blockInHand.t, pick.marks.grasped.blockInHand.t));
            const bounce = runStage('bounce');
            const ratios = bounce.balls.filter(function (b) { return !b.filtered; }).map(function (b) { return [b.ratio, b.expected]; });
            // Havok takes energy out of the chain of joints, so the arm swings
            // past its target by less than one body of the same inertia would.
            check(load.results.length === 4 && small.measured.overshoot > 0 && small.measured.overshoot < small.theory.overshoot &&
                near(small.measured.peakTime, small.theory.peakTime, 0.1 * small.theory.peakTime) &&
                near(limits.marks.elbow.angles[2], 2.0, 0.01) && slip < 0.003 &&
                pick.events.some(function (e) { return e.body === pick.block && e.type === 'TRIGGER_ENTERED'; }) &&
                ratios.every(function (r) { return near(r[0], r[1], 0.03); }) && gravity.results.length === 3,
            'A stage did not measure what it should.', [small, slip, ratios]);
            results.push({ test: 'Stages', overshoot: [small.measured.overshoot, small.theory.overshoot], slipMm: slip * 1000, bounce: ratios });
        }

        // Manual control: a slider moves the target of its joint, and Close
        // the Fingers closes them to the end of their travel with the
        // maxForce of their drives.
        {
            resetFor('load');
            document.getElementById('target-0').value = '30';
            document.getElementById('target-0').dispatchEvent(new Event('input'));
            document.getElementById('grip').checked = true;
            document.getElementById('grip').dispatchEvent(new Event('change'));
            // At 4 N a finger of 30 g closes its 30 mm in about 20 ms.
            advance(0.005);
            const pushing = snapshot().fingerForces.map(function (f) { return f.force; });
            advance(2);
            const now = snapshot();
            const max = description.joints[arm.fingers[0]].drives[0].maxForce;
            check(near(now.angles[0], 30 * DEG, 0.5 * DEG) && pushing.every(function (f) { return near(f, max, 1e-9); }) &&
                now.fingers.every(function (x) { return near(x, arm.fingerTravel, 0.0005); }),
            'Manual control does not move the arm.', [now.angles[0] / DEG, pushing, now.fingers]);
            manual = { q: [0, 0, 0, 0], grip: false, comp: false };
            results.push({ test: 'Manual control', j1Deg: now.angles[0] / DEG, fingers: now.fingers });
        }

        // Pause and single steps.
        {
            resetFor('pick');
            runProgram();
            advance(1.2);
            setPaused(true);
            const ticks = physicsTicks;
            const seconds = task.seconds;
            stepOnce();
            stepOnce();
            check(paused && !scene.physicsEnabled && physicsTicks === ticks + 2 && near(task.seconds - seconds, 2 * TIME_STEP, 1e-12),
                'A step is not one tick of the physics and the program.', [physicsTicks - ticks, task.seconds - seconds]);
            setPaused(false);
            results.push({ test: 'Pause and step', ticks: physicsTicks - ticks });
        }

        // The run does not depend on the frame rate of the display.
        {
            const list = [];
            for (const fps of [30, 60, 144]) {
                resetFor('pick');
                runProgram();
                while (physicsTicks < 3840 - 40) {
                    scene._advancePhysicsEngineStep(1000 / fps);
                }
                while (physicsTicks < 3840) {
                    scene._advancePhysicsEngineStep(TIME_STEP * 1000);
                }
                list.push([physicsTicks, task.index].concat(snapshot().angles, snapshot().fingers));
            }
            const frameError = Math.max.apply(null, list.map(function (values) {
                return Math.max.apply(null, values.map(function (value, index) { return Math.abs(value - list[0][index]); }));
            }));
            check(frameError < 1e-9 && task.busy && list[0][0] === 3840, 'The run depends on the render frame rate.', list);
            results.push({ test: '30 / 60 / 144 FPS', maxDifference: frameError, ticks: list[0][0] });
        }

        // One loop of the Auto Demo: its six stages, one after the other.
        {
            scenario = 'load';
            setDemo(true);
            resetSimulation();
            setPhysicsShapes(false);
            const outcomes = [];
            let seconds = 0;
            for (let stage = 0; stage < SCENARIOS.length; stage++) {
                check(scenario === SCENARIOS[stage].key && autoDemo && task.state === 'IDLE',
                    'The Auto Demo is not at the stage that it should be at.', [stage, scenario, task.state]);
                seconds += advance(120, function () { return resetPending; });
                outcomes.push(task.state + (task.failure ? ': ' + task.failure : ''));
                // The page starts the next stage between two frames.
                nextStage();
                setPhysicsShapes(false);
            }
            check(outcomes.length === 6 && outcomes.every(function (o) { return o === 'DONE'; }) && scenario === 'load' &&
                runs.done === 6 && runs.failed === 0 && physicsTicks === 0,
            'The loop of the Auto Demo did not run as it should.', [outcomes, scenario, runs, seconds]);
            results.push({ test: 'Auto Demo loop', outcomes: outcomes, loopSeconds: seconds });
        }

        // Show Physics Shapes draws every body at the size of its shapes,
        // and Reset leaves nothing behind.
        {
            resetFor('pick');
            setPhysicsShapes(true);
            const bodies = shapeBodies().length;
            // 11 moving bodies, 4 static colliders and the trigger in the tray.
            check(physicsViewer._numBodies === bodies && bodies === description.bodies.length + world.statics.length + 1 && bodies === 16,
                'Not every body has a physics shape to draw.', [physicsViewer._numBodies, bodies]);
            // Boxes and cylinders are convex hulls, which the viewer draws at
            // their size; Havok's own box would be drawn 15 mm smaller.
            let smallestRatio = 1;
            for (const body of shapeBodies()) {
                const points = body.getGeometry().positions;
                const box = body.shape.getBoundingBox();
                ['x', 'y', 'z'].forEach(function (axis, offset) {
                    const size = box.maximum[axis] - box.minimum[axis];
                    let low = Infinity;
                    let high = -Infinity;
                    for (let index = offset; index < points.length; index += 3) {
                        low = Math.min(low, points[index]);
                        high = Math.max(high, points[index]);
                    }
                    smallestRatio = Math.min(smallestRatio, (high - low) / size);
                });
            }
            check(smallestRatio > 0.95, 'The physics viewer draws a collision shape smaller than it is.', smallestRatio);
            setPhysicsShapes(false);
            check(physicsViewer._numBodies === 0, 'The physics shapes were not hidden.');
            const state = {};
            for (let i = 0; i < 12; i++) {
                scenario = SCENARIOS[i % SCENARIOS.length].key;
                resetSimulation();
                setPhysicsShapes(i % 2 === 0);
                runProgram();
                advance(1.2);
                updateReadouts();
                setPhysicsShapes(false);
                resetSimulation();
                setPhysicsShapes(false);
                // A fresh scene of a scenario always has the same objects.
                const now = JSON.stringify(counts());
                state[scenario] = state[scenario] || now;
                check(state[scenario] === now, 'Reset leaked objects.', [i, scenario, state[scenario], now]);
            }
            scenario = 'limits';
            resetSimulation();
            manual = { q: [0.5, 0, 0, 0], grip: true, comp: true };
            setDemo(false);
            setPhysicsShapes(false);
            document.getElementById('reset').click();
            check(autoDemo && !paused && physicsTicks === 0 && shapesVisible && task.state === 'IDLE' && runs.done === 0 &&
                manual.q.every(function (q) { return q === 0; }) && !manual.grip && !manual.comp &&
                document.getElementById('demo').checked && document.getElementById('shapes').checked &&
                !document.getElementById('grip').checked && document.getElementById('scenario').value === 'limits' &&
                document.getElementById('target-0').value === '0',
            'Reset did not restore the initial state.');
            results.push({ test: 'Physics shapes and reset', bodies: bodies, smallestRatio: smallestRatio });
        }
        console.table(results);
        return results;
    } finally {
        if (description !== original) {
            description = original;
        }
        scenario = 'load';
        manual = { q: [0, 0, 0, 0], grip: false, comp: false };
        setDemo(true);
        resetSimulation();
        engine.runRenderLoop(function () { scene.render(); });
    }
}
