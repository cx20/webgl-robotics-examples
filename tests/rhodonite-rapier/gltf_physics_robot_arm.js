// Run from the Rhodonite + Rapier glTF Physics Robot Arm sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page. Positions are in the frame of the
// glTF file, which Rhodonite and Rapier use as it is.
export function runGltfPhysicsRobotArmTests() {
    const s = window.sample;
    const results = [];
    const RB = 'KHR_physics_rigid_bodies';
    const SHAPES = 'KHR_implicit_shapes';
    const GP = s.GP;
    const DEG = s.DEG;
    const TIME_STEP = s.TIME_STEP;
    const SCENARIOS = s.SCENARIOS;
    const original = s.description;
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
            s.step();
            if (inspect && inspect(i) === true) {
                return (i + 1) * TIME_STEP;
            }
        }
        return seconds;
    }
    // A fresh world of a scenario, without the Auto Demo and with nothing drawn of the shapes.
    function resetFor(key) {
        s.scenario = key;
        s.setDemo(false);
        s.resetSimulation();
        s.setPhysicsShapes(false);
    }
    // The program of a scenario, from a fresh world to its end.
    function runStage(key) {
        resetFor(key);
        advance(s.DEMO_START_SECONDS);
        s.runProgram();
        advance(60, function () { return s.task.done; });
        check(s.task.state === 'DONE', 'The program of a scenario did not end well.', [key, s.task.state, s.task.failure, s.stats.results]);
        return s.stats;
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

    s.stopLoop();
    try {
        // The file of the sample: read without a complaint, and every pair of
        // collision filters collides with bit masks as the rule of the
        // specification says, in the reader and in the collision groups of
        // Rapier.
        {
            const d = original;
            const j1 = d.joints.find(function (j) { return j.name === 'J1 base yaw'; });
            const sensor = d.filters.findIndex(function (f) { return f.systems.indexOf('sensor') >= 0; });
            const arm = d.filters.findIndex(function (f) { return f.systems.indexOf('arm') >= 0; });
            const part = d.filters.findIndex(function (f) { return f.systems.indexOf('part') >= 0; });
            const groups = function (i) { return s.groupsOf(d.filters[i]); };
            check(d.errors.length === 0 && d.warnings.length === 0 && d.bodies.length === 11 && d.colliders.length === 18 && d.triggers.length === 1 &&
                d.joints.length === 6 && d.filterMismatches.length === 0 && j1.bodyA === -1 && j1.staticA.length === 1 &&
                d.colliders[j1.staticA[0]].name === 'pedestal' && !GP.filtersCollide(d, sensor, arm) && GP.filtersCollide(d, sensor, part) &&
                !s.groupsInteract(groups(sensor), groups(arm)) && s.groupsInteract(groups(sensor), groups(part)) &&
                s.world.filterMismatches.length === 0 && s.world.combineMismatches.length === 0 && s.world.notes.length === 0,
            'The file of the sample is not read as it should be.', [d.errors, d.warnings, d.filterMismatches, s.world.filterMismatches, s.world.combineMismatches, s.world.notes]);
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
        // collision filters by theirs. Rapier takes the rule of the two with
        // the higher priority, Max > Multiply > Min > Average, where the
        // specification has average > minimum > maximum > multiply: the same
        // where both say the same, or one says nothing (Average, the lowest),
        // or maximum meets multiply; not where minimum meets average.
        {
            const C = s.RAPIER.CoefficientCombineRule;
            const m = function (f, r, fc, rc) { return { staticFriction: f, dynamicFriction: f, restitution: r, frictionCombine: fc, restitutionCombine: rc }; };
            // "average" comes first, then "minimum", "maximum" and "multiply";
            // a material that does not say leaves it to the other.
            const pairs = {
                avg: [m(0.2, 0.4), m(0.6, 0.8)],
                first: [m(0.2, 0.4, 'minimum'), m(0.6, 0.8, 'average', 'maximum')],
                max: [m(0.5, 0.4, 'multiply'), m(0.6, 0.5, 'maximum', 'minimum')],
                mul: [m(0.5, 0.4, 'multiply', 'multiply'), m(0.6, 0.5, 'multiply')]
            };
            const spec = {}, engine = {};
            for (const key in pairs) {
                spec[key] = GP.contactValues(pairs[key][0], pairs[key][1]);
                engine[key] = s.rapierContact(pairs[key][0], pairs[key][1]);
            }
            const f = GP.parse(file([], { collisionFilters: [
                { collisionSystems: ['a'] }, { collisionSystems: ['b'], collideWithSystems: ['a'] }, { collisionSystems: ['c'], notCollideWithSystems: ['a'] }
            ] }), []);
            const g = function (i) { return s.groupsOf(i < 0 ? { membership: 1, collide: 0xFFFFFFFF } : f.filters[i]); };
            const same = ['avg', 'max', 'mul'].every(function (key) {
                return near(engine[key].friction, spec[key].dynamicFriction, 1e-12) && near(engine[key].restitution, spec[key].restitution, 1e-12);
            });
            // A collider without a filter is in no system, so it collides with
            // every filter that does not list it out.
            check(near(spec.avg.staticFriction, 0.4, 1e-12) && near(spec.avg.restitution, 0.6, 1e-12) && near(spec.first.staticFriction, 0.4, 1e-12) &&
                near(spec.first.restitution, 0.8, 1e-12) && near(spec.max.staticFriction, 0.6, 1e-12) && near(spec.max.restitution, 0.4, 1e-12) &&
                near(spec.mul.staticFriction, 0.3, 1e-12) && near(spec.mul.restitution, 0.2, 1e-12) &&
                GP.filtersCollide(f, 0, 1) && !GP.filtersCollide(f, 1, 2) && !GP.filtersCollide(f, 0, 2) && GP.filtersCollide(f, -1, 2) &&
                GP.filtersCollide(f, -1, 1) && f.filterMismatches.length === 0,
            'Materials or filters do not combine by the specification.', [spec, f.filterMismatches]);
            check(C.Average < C.Min && C.Min < C.Multiply && C.Multiply < C.Max && same &&
                near(engine.first.friction, 0.2, 1e-12) && near(engine.first.restitution, 0.8, 1e-12) &&
                s.groupsInteract(g(0), g(1)) && !s.groupsInteract(g(1), g(2)) && !s.groupsInteract(g(0), g(2)) && s.groupsInteract(g(-1), g(2)) &&
                s.groupsInteract(g(-1), g(1)),
            'Rapier does not combine materials or filters as the page says.', [engine, [C.Average, C.Min, C.Multiply, C.Max]]);
            results.push({ test: 'Materials and filters', average: spec.avg.staticFriction, averageFirst: spec.first.staticFriction, maximum: spec.max.staticFriction,
                multiply: spec.mul.staticFriction, rapierAverageFirst: engine.first.friction });
        }

        // A small file built in Rapier (the plane is static, so the box is
        // body 0): a plane without a size, a box that starts with velocities
        // of its node, a kinematic body, a tapered cylinder and a tapered
        // capsule.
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
            s.useDescription(small);
            s.setPhysicsShapes(false);
            const box = s.world.bodies[0].body;
            const v = box.linvel(), w = box.angvel();
            const kinematic = s.world.bodies[1].body.isKinematic();
            const notes = s.world.notes.join(' ');
            advance(2);
            const rest = s.world.bodies.map(function (b) { return b.body.translation().y; });
            const carried = s.world.bodies[1].body.translation();
            check(small.errors.length === 0 && near(v.z, -1, 1e-6) && near(v.x, 0, 1e-6) && near(w.x, 1, 1e-6) && kinematic &&
                /ground: a plane is a box/.test(notes) && /pear: a capsule with two radii/.test(notes) &&
                near(rest[0], 0.05, 0.002) && near(rest[2], 0.1, 0.003) && rest[3] > 0 && rest[3] < 0.2 &&
                near(carried.y, 0.3, 1e-6) && near(carried.z, 0.4, 0.005),
            'A small file is not built as it says.', [small.errors, [v.x, v.y, v.z], [w.x, w.y, w.z], notes, rest, carried.z]);
            s.useDescription(original);
            results.push({ test: 'Small file in Rapier', notes: s.world.notes.length, boxRest: rest[0], coneRest: rest[2] });
        }

        // The stages of the Auto Demo, each measured against the numbers of the file.
        {
            const load = runStage('load');
            const drive = runStage('drive');
            const small = drive.marks.small.facts;
            const big = drive.marks.big.facts;
            const gravity = runStage('gravity');
            const sag = gravity.marks.droop.angles.map(function (a, i) { return a - gravity.marks.droop.wanted[i]; });
            const limits = runStage('limits');
            const pick = runStage('pick');
            const slip = GP.V.length(GP.V.sub(pick.marks.carried.blockInHand.t, pick.marks.grasped.blockInHand.t));
            const bounce = runStage('bounce');
            const ratios = bounce.balls.filter(function (b) { return !b.filtered; }).map(function (b) { return [b.ratio, b.expected]; });
            // The weak gravity of the Babylon.js page (a millionth of it in
            // the world, taken a million times over) gives the same sag.
            const strong = s.gravityScale;
            let weakSag;
            try {
                s.gravityScale = 1e6;
                const weak = runStage('gravity');
                weakSag = weak.marks.droop.angles.map(function (a, i) { return a - weak.marks.droop.wanted[i]; });
            } finally {
                s.gravityScale = strong;
            }
            // Rapier keeps the energy of the chain of joints, so the arm swings
            // past its target as one body of the same inertia does. On the big
            // step the arm bends out and its inertia about J1 grows.
            check(load.results.length === 4 && small.measured.overshoot > 0 && near(small.measured.overshoot, small.theory.overshoot, 0.003) &&
                near(small.measured.peakTime, small.theory.peakTime, 0.1 * small.theory.peakTime) &&
                near(big.measured.overshoot, big.theory.overshoot, 0.01) && big.largestInertia > 1.05 * big.inertia &&
                near(big.saturated, big.modelSaturated, 0.002) &&
                near(limits.marks.elbow.angles[2], 2.0, 0.01) && slip < 0.003 &&
                pick.events.some(function (e) { return e.body === pick.block && e.type === 'TRIGGER_ENTERED'; }) &&
                pick.events.every(function (e) { return e.body === pick.block; }) &&
                ratios.every(function (r) { return near(r[0], r[1], 0.03); }) && gravity.results.length === 3 &&
                [1, 2].every(function (i) { return near(weakSag[i], sag[i], 0.002 * DEG); }),
            'A stage did not measure what it should.', [small, big, slip, ratios, sag, weakSag]);
            results.push({ test: 'Stages', overshoot: [small.measured.overshoot, small.theory.overshoot], bigOvershoot: [big.measured.overshoot, big.theory.overshoot],
                slipMm: slip * 1000, bounce: ratios, sagDeg: [sag[1] / DEG, sag[2] / DEG], weakGravitySagDeg: [weakSag[1] / DEG, weakSag[2] / DEG] });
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
            const pushing = s.snapshot().fingerForces.map(function (f) { return f.force; });
            advance(2);
            const now = s.snapshot();
            const max = s.description.joints[s.arm.fingers[0]].drives[0].maxForce;
            check(near(now.angles[0], 30 * DEG, 0.5 * DEG) && pushing.every(function (f) { return near(f, max, 1e-9); }) &&
                now.fingers.every(function (x) { return near(x, s.arm.fingerTravel, 0.0005); }),
            'Manual control does not move the arm.', [now.angles[0] / DEG, pushing, now.fingers]);
            s.manual = { q: [0, 0, 0, 0], grip: false, comp: false };
            results.push({ test: 'Manual control', j1Deg: now.angles[0] / DEG, fingers: now.fingers });
        }

        // Pause and single steps.
        {
            resetFor('pick');
            s.runProgram();
            advance(1.2);
            s.setPaused(true);
            const ticks = s.physicsTicks;
            const seconds = s.task.seconds;
            s.advanceFrame(100);
            const pausedTicks = s.physicsTicks;
            s.stepOnce();
            s.stepOnce();
            check(s.paused && pausedTicks === ticks && document.getElementById('pause').textContent === 'Resume' &&
                s.physicsTicks === ticks + 2 && near(s.task.seconds - seconds, 2 * TIME_STEP, 1e-12),
            'A step is not one tick of the physics and the program.', [pausedTicks - ticks, s.physicsTicks - ticks, s.task.seconds - seconds]);
            s.setPaused(false);
            results.push({ test: 'Pause and step', ticks: s.physicsTicks - ticks });
        }

        // The run does not depend on the frame rate of the display.
        {
            const list = [];
            for (const fps of [30, 60, 144]) {
                resetFor('pick');
                s.runProgram();
                while (s.physicsTicks < 3840 - 40) {
                    s.advanceFrame(1000 / fps);
                }
                while (s.physicsTicks < 3840) {
                    s.step();
                }
                list.push([s.physicsTicks, s.task.index].concat(s.snapshot().angles, s.snapshot().fingers));
            }
            const frameError = Math.max.apply(null, list.map(function (values) {
                return Math.max.apply(null, values.map(function (value, index) { return Math.abs(value - list[0][index]); }));
            }));
            check(frameError < 1e-9 && s.task.busy && list[0][0] === 3840, 'The run depends on the render frame rate.', list);
            results.push({ test: '30 / 60 / 144 FPS', maxDifference: frameError, ticks: list[0][0] });
        }

        // One loop of the Auto Demo: its six stages, one after the other.
        {
            s.scenario = 'load';
            s.setDemo(true);
            s.resetSimulation();
            s.setPhysicsShapes(false);
            const outcomes = [];
            let seconds = 0;
            for (let stage = 0; stage < SCENARIOS.length; stage++) {
                check(s.scenario === SCENARIOS[stage].key && s.autoDemo && s.task.state === 'IDLE',
                    'The Auto Demo is not at the stage that it should be at.', [stage, s.scenario, s.task.state]);
                seconds += advance(120, function () { return s.resetPending; });
                outcomes.push(s.task.state + (s.task.failure ? ': ' + s.task.failure : ''));
                // The page starts the next stage between two frames.
                s.nextStage();
                s.setPhysicsShapes(false);
            }
            check(outcomes.length === 6 && outcomes.every(function (o) { return o === 'DONE'; }) && s.scenario === 'load' &&
                s.runs.done === 6 && s.runs.failed === 0 && s.physicsTicks === 0,
            'The loop of the Auto Demo did not run as it should.', [outcomes, s.scenario, s.runs, seconds]);
            results.push({ test: 'Auto Demo loop', outcomes: outcomes, loopSeconds: seconds });
        }

        // Show Physics Shapes draws every collider at the size of its shape,
        // and Reset leaves nothing behind.
        {
            resetFor('pick');
            s.setPhysicsShapes(true);
            const shapes = s.counts().shapes;
            // 11 moving bodies, 4 static colliders and the trigger in the tray
            // are 16 bodies with 19 colliders.
            check(shapes === s.physics.colliders.len() && shapes === 19 && s.physics.bodies.len() === 16 &&
                s.physics.bodies.len() === s.description.bodies.length + s.world.statics.length + 1,
            'Not every collider has a physics shape to draw.', [s.counts(), s.physics.bodies.len()]);
            // The lines come from the shapes in Rapier; they are drawn at the
            // size of the shapes of the file, 1 mm outside them.
            let smallestRatio = Infinity, largestGap = 0;
            for (const entry of s.shapeSizes()) {
                for (let k = 0; k < 3; k++) {
                    smallestRatio = Math.min(smallestRatio, entry.drawn[k] / entry.size[k]);
                    largestGap = Math.max(largestGap, entry.drawn[k] - entry.size[k]);
                }
            }
            check(smallestRatio > 0.9999 && largestGap < 0.0021, 'A collision shape is not drawn at its size.', [smallestRatio, largestGap]);
            // Each wireframe is where its collider is.
            s.draw();
            const worst = s.world.shapes.reduce(function (most, shape) {
                const p = shape.entity.getTransform().localPosition;
                const t = shape.collider.translation();
                return Math.max(most, Math.hypot(p.x - t.x, p.y - t.y, p.z - t.z));
            }, 0);
            check(worst < 1e-5, 'A collision shape is not where its collider is.', worst);
            s.setPhysicsShapes(false);
            check(s.counts().shapes === 0, 'The physics shapes were not hidden.');
            const state = {};
            for (let i = 0; i < 12; i++) {
                s.scenario = SCENARIOS[i % SCENARIOS.length].key;
                s.resetSimulation();
                s.setPhysicsShapes(i % 2 === 0);
                s.runProgram();
                advance(1.2);
                s.updateReadouts();
                s.draw();
                s.setPhysicsShapes(false);
                s.resetSimulation();
                s.setPhysicsShapes(false);
                // A fresh world of a scenario always has the same objects.
                const now = JSON.stringify(s.counts());
                state[s.scenario] = state[s.scenario] || now;
                check(state[s.scenario] === now, 'Reset leaked objects.', [i, s.scenario, state[s.scenario], now]);
            }
            s.scenario = 'limits';
            s.resetSimulation();
            s.manual = { q: [0.5, 0, 0, 0], grip: true, comp: true };
            s.setDemo(false);
            s.setPhysicsShapes(false);
            document.getElementById('reset').click();
            check(s.autoDemo && !s.paused && s.physicsTicks === 0 && s.shapesVisible && s.task.state === 'IDLE' && s.runs.done === 0 &&
                s.manual.q.every(function (q) { return q === 0; }) && !s.manual.grip && !s.manual.comp &&
                document.getElementById('demo').checked && document.getElementById('shapes').checked &&
                !document.getElementById('grip').checked && document.getElementById('scenario').value === 'limits' &&
                document.getElementById('target-0').value === '0',
            'Reset did not restore the initial state.');
            results.push({ test: 'Physics shapes and reset', shapes: shapes, smallestRatio: smallestRatio, largestGapMm: largestGap * 1000, counts: state.load });
        }
        console.table(results);
        return results;
    } finally {
        if (s.description !== original) {
            s.description = original;
        }
        s.scenario = 'load';
        s.manual = { q: [0, 0, 0, 0], grip: false, comp: false };
        s.gravityScale = 1;
        s.setDemo(true);
        s.resetSimulation();
        s.startLoop();
    }
}
