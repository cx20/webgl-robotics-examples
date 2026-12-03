// Run from the three.js + PhysX glTF Physics Robot Arm sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page. The scene is right-handed
// with Y up, as glTF and the Babylon.js sample are, so the numbers of the file are compared as they are.
export function runGltfPhysicsRobotArmTests() {
    const s = window.sample;
    const results = [];
    const RB = 'KHR_physics_rigid_bodies';
    const SHAPES = 'KHR_implicit_shapes';
    const GP = s.GP;
    const DEG = s.DEG;
    const TIME_STEP = s.TIME_STEP;
    const SCENARIOS = s.SCENARIOS;
    const PhysX = s.PhysX;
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
            s.physicsWorld.step();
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
        // collision filters by theirs; in PhysX every pair of colliders of the
        // file gets the values of the specification, and every pair of
        // filters collides as the specification says.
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
            // PhysX: the materials of every pair of colliders that can touch,
            // and the words of the filter shader for every pair of filters.
            resetFor('load');
            const combine = s.world.combine;
            const words = s.world.filterWords;
            let filterPairs = 0;
            const wrong = [];
            for (let a = -1; a < original.filters.length; a++) {
                for (let b = a; b < original.filters.length; b++) {
                    filterPairs++;
                    if (s.wordsMeet(words[a + 1], words[b + 1]) !== GP.filtersCollide(original, a, b)) {
                        wrong.push([a, b]);
                    }
                }
            }
            // The bit masks of the reader would let the white ball hit the
            // plate in PhysX, whose filter shader lets a pair meet when either
            // side lets it.
            const probe = original.filters.findIndex(function (x) { return x.systems.indexOf('probe') >= 0; });
            const plate = original.filters.findIndex(function (x) { return x.systems.indexOf('plate') >= 0; });
            const masks = function (i) { return { word0: original.filters[i].membership, word1: original.filters[i].collide }; };
            check(combine.pairs > 100 && combine.mismatches.length === 0 && wrong.length === 0 && filterPairs === 28 &&
                s.wordsMeet(masks(probe), masks(plate)) && !s.wordsMeet(words[probe + 1], words[plate + 1]),
            'PhysX does not combine materials or filter pairs as the file says.', [combine.mismatches, wrong]);
            results.push({ test: 'Materials and filters', average: avg.staticFriction, averageFirst: first.staticFriction, maximum: max.staticFriction, multiply: mul.staticFriction,
                colliderPairs: combine.pairs, filterPairs: filterPairs });
        }

        // A small file built in PhysX (the plane is static, so the box is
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
            const box = s.world.bodies[0].actor;
            const lv = box.getLinearVelocity();
            const v = [lv.x, lv.y, lv.z];
            const av = box.getAngularVelocity();
            const w = [av.x, av.y, av.z];
            const kinematic = s.world.bodies[1].actor.getRigidBodyFlags().isSet(PhysX.PxRigidBodyFlagEnum.eKINEMATIC);
            const notes = s.world.notes.join(' ');
            advance(2);
            const poses = s.bodyPoses();
            const rest = poses.map(function (p) { return p.t[1]; });
            const carried = poses[1].t;
            check(small.errors.length === 0 && near(v[2], -1, 1e-6) && near(v[0], 0, 1e-6) && near(w[0], 1, 1e-6) && kinematic &&
                /ground: a plane is a box/.test(notes) && /pear: a capsule with two radii/.test(notes) &&
                near(rest[0], 0.05, 0.002) && near(rest[2], 0.1, 0.003) && rest[3] > 0 && rest[3] < 0.2 &&
                near(carried[1], 0.3, 1e-6) && near(carried[2], 0.4, 0.005),
            'A small file is not built as it says.', [small.errors, v, w, notes, rest, carried]);
            s.useDescription(original);
            results.push({ test: 'Small file in PhysX', notes: s.world.notes.length, boxRest: rest[0], coneRest: rest[2], carriedZ: carried[2] });
        }

        // The stages of the Auto Demo, each measured against the numbers of the file.
        {
            runStage('load');
            const load = s.stats;
            const drive = runStage('drive');
            const small = drive.marks.small.facts;
            const big = drive.marks.big.facts;
            const gravity = runStage('gravity');
            const limits = runStage('limits');
            const pick = runStage('pick');
            const slip = GP.V.length(GP.V.sub(pick.marks.carried.blockInHand.t, pick.marks.grasped.blockInHand.t));
            const blockEvents = pick.events.filter(function (e) { return e.body === pick.block; });
            const bounce = runStage('bounce');
            const ratios = bounce.balls.filter(function (b) { return !b.filtered; }).map(function (b) { return [b.ratio, b.expected]; });
            // PhysX does not take energy out of the chain of joints, as Havok
            // does: the arm swings past its target by about as much as one
            // body of the same inertia would.
            check(load.results.length === 4 && [small, big].every(function (x) {
                return near(x.measured.overshoot, x.theory.overshoot, 0.01) && near(x.measured.peakTime, x.theory.peakTime, 0.1 * x.theory.peakTime);
            }) && near(limits.marks.elbow.angles[2], 2.0, 0.01) && slip < 0.003 &&
                blockEvents.length && blockEvents[blockEvents.length - 1].type === 'TRIGGER_ENTERED' && pick.events.length === blockEvents.length &&
                s.world.pageFiltered === 0 && ratios.every(function (r) { return near(r[0], r[1], 0.03); }) && gravity.results.length === 3,
            'A stage did not measure what it should.', [small, big, slip, pick.events, ratios]);
            results.push({ test: 'Stages', overshoot: [small.measured.overshoot, small.theory.overshoot], bigOvershoot: [big.measured.overshoot, big.theory.overshoot],
                slipMm: slip * 1000, bounce: ratios });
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
            s.stepOnce();
            s.stepOnce();
            check(s.paused && !s.physicsWorld.enabled && s.physicsTicks === ticks + 2 && near(s.task.seconds - seconds, 2 * TIME_STEP, 1e-12),
                'A step is not one tick of the physics and the program.', [s.physicsTicks - ticks, s.task.seconds - seconds]);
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
                    s.advanceFrame(TIME_STEP * 1000);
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

        // Show Physics Shapes draws every body at the size of its shapes,
        // and Reset leaves nothing behind.
        {
            resetFor('pick');
            s.setPhysicsShapes(true);
            const records = s.shapeBodies();
            const bodies = records.length;
            // 11 moving bodies, 4 static colliders and the trigger in the tray.
            check(s.viewer.entries.size === bodies && bodies === s.description.bodies.length + s.world.statics.length + 1 && bodies === 16,
                'Not every body has a physics shape to draw.', [s.viewer.entries.size, bodies]);
            // The drawn shapes against the world bounds that PhysX has for
            // the shapes of each body.
            let smallestRatio = 1;
            let largestRatio = 0;
            for (const record of records) {
                const bounds = s.shapeBounds(record);
                for (let k = 0; k < 3; k++) {
                    const ratio = (bounds.drawn[k + 3] - bounds.drawn[k]) / (bounds.physx[k + 3] - bounds.physx[k]);
                    smallestRatio = Math.min(smallestRatio, ratio);
                    largestRatio = Math.max(largestRatio, ratio);
                }
            }
            check(smallestRatio > 0.95 && largestRatio < 1.05, 'The physics viewer draws a collision shape at another size.', [smallestRatio, largestRatio]);
            s.setPhysicsShapes(false);
            check(s.viewer.entries.size === 0, 'The physics shapes were not hidden.');
            const state = {};
            for (let i = 0; i < 12; i++) {
                s.scenario = SCENARIOS[i % SCENARIOS.length].key;
                s.resetSimulation();
                s.setPhysicsShapes(i % 2 === 0);
                s.runProgram();
                advance(1.2);
                s.draw();
                s.setPhysicsShapes(false);
                s.resetSimulation();
                s.setPhysicsShapes(false);
                s.draw();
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
            results.push({ test: 'Physics shapes and reset', bodies: bodies, smallestRatio: smallestRatio, largestRatio: largestRatio, counts: s.counts() });
        }
        console.table(results);
        return results;
    } finally {
        if (s.description !== original) {
            s.description = original;
        }
        s.scenario = 'load';
        s.manual = { q: [0, 0, 0, 0], grip: false, comp: false };
        s.setDemo(true);
        s.resetSimulation();
        s.startLoop();
    }
}
