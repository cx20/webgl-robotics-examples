import { runJointTests, runDemoLoop } from '../urdf_loader_joints.js';

// Run from the Rhodonite + Rapier URDF Loader page's browser console.
export function runUrdfLoaderTests() {
    const s = window.sample;
    const K = UrdfKinematics;
    const results = [];
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined
                ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function near(a, b, tolerance) {
        return a.length === b.length && a.every(function (value, index) {
            return Math.abs(value - b[index]) <= tolerance;
        });
    }
    function joint(name) {
        return s.robot.joints.find(function (entry) {
            return entry.name === name;
        });
    }
    s.stopLoop();
    try {
        const imports = JSON.parse(document.querySelector(
            'script[type="importmap"]').textContent).imports;
        check(imports.rhodonite.includes(
            'rhodonite@' + s.RHODONITE_VERSION + '/') &&
            imports.rapier3d.includes(
                'rapier3d-compat@' + s.RAPIER_VERSION + '/'),
        'Rhodonite and Rapier versions are not pinned.', imports);
        results.push({
            test: 'Pinned Rhodonite and Rapier',
            rhodonite: s.RHODONITE_VERSION,
            rapier: s.RAPIER_VERSION
        });

        const expected = {
            arm: { links: 10, revolute: 6 },
            scara: { links: 9, revolute: 3, prismatic: 1 },
            cart: { links: 4, continuous: 2 },
            gripper: { links: 8, revolute: 4, prismatic: 1 },
            pendulums: { links: 5, revolute: 3 }
        };
        for (const model of s.MODELS) {
            const parsed = UrdfParser.parse(model.text);
            const types = {};
            for (const entry of parsed.robot?.joints || []) {
                types[entry.type] = (types[entry.type] || 0) + 1;
            }
            check(parsed.robot && !parsed.errors.length &&
                parsed.robot.links.length === expected[model.key].links &&
                Object.keys(expected[model.key])
                    .filter(function (key) { return key !== 'links'; })
                    .every(function (type) {
                        return types[type] === expected[model.key][type];
                    }),
            'A built-in URDF did not parse with its expected structure.',
            [model.key, types, parsed.errors, parsed.warnings]);
        }
        results.push({ test: 'Parser and models', models: s.MODELS.length });

        const valid = [
            '<robot name="test">',
            '  <link name="a"/>',
            '  <link name="b"><inertial><mass value="1"/>' +
                '<inertia ixx=".01" iyy=".01" izz=".01"/>' +
                '</inertial></link>',
            '  <joint name="j" type="revolute">',
            '    <parent link="a"/><child link="b"/>',
            '    <axis xyz="0 0 1"/>',
            '    <limit lower="-1" upper="1" effort="5" velocity="2"/>',
            '  </joint>',
            '</robot>'
        ].join('\n');
        const invalid = UrdfParser.parse(
            valid.replace('axis xyz="0 0 1"', 'axis xyz="0 0 0"'));
        check(invalid.robot === null &&
            invalid.errors.some(function (entry) {
                return entry.message.includes('axis has no direction') &&
                    entry.line === 4;
            }), 'The parser did not return the invalid-axis line.',
            invalid.errors);
        const arm = UrdfParser.parse(s.MODELS[0].text).robot;
        const tool = function (positions) {
            return K.forward(arm, positions).tool0.position;
        };
        check(near(tool({}), [0, 0, 3.70], 1e-9) &&
            near(tool({ shoulder_lift: Math.PI / 2 }),
                [3.10, 0, 0.60], 1e-9) &&
            near(tool({ shoulder_pan: Math.PI / 2,
                shoulder_lift: Math.PI / 2 }), [0, 3.10, 0.60], 1e-9),
        'URDF forward kinematics changed.', tool({}));
        results.push({ test: 'Diagnostics and forward kinematics' });

        s.setDemo(false);
        check(s.showModel('arm'), 'The arm model did not load.');
        s.setPhysicsShapes(false);
        joint('shoulder_pan').target = 0.7;
        joint('shoulder_lift').target = -0.2;
        s.advanceFixed(8);
        check(Math.abs(joint('shoulder_pan').position - 0.7) < 0.03 &&
            Math.abs(joint('shoulder_lift').position + 0.2) < 0.03 &&
        s.robot.bodies.length === 7 &&
            s.kinematicsError().position < 0.001 &&
            s.kinematicsError().orientation < 0.02,
        'Rapier links and motors did not follow the URDF.',
        {
            pan: joint('shoulder_pan').position,
            lift: joint('shoulder_lift').position,
            error: s.kinematicsError()
        });
        const turntable = s.robot.bodies.find(function (entry) {
            return entry.model.name === 'turntable';
        });
        const inertia = turntable.body.principalInertia();
        const com = turntable.body.localCom();
        check(Math.abs(turntable.body.mass() - 3) < 1e-5 &&
            Math.abs(com.x) + Math.abs(com.y) + Math.abs(com.z) < 1e-5 &&
            Math.abs(inertia.x - 0.0732) < 1e-5 &&
            Math.abs(inertia.y - 0.0732) < 1e-5 &&
            Math.abs(inertia.z - 0.1176) < 1e-5,
        'Explicit URDF mass, COM or principal inertia was not applied.',
        { inertia, com });
        check(s.robot.allJoints.every(function (entry) {
            return entry.type !== 'fixed' &&
                (entry.engine.type() === 0 || entry.engine.type() === 2);
        }), 'Fixed chains were not merged or movable URDF joints changed type.');
        results.push({
            test: 'Mass properties and physical joints',
            bodies: s.robot.bodies.length,
            joints: s.robot.allJoints.length
        });

        const massless = [
            '<robot name="massless-fixed-child">',
            '  <link name="base"><inertial><mass value="1"/><inertia ixx=".01" iyy=".01" izz=".01"/></inertial></link>',
            '  <link name="joint_frame"/>',
            '  <link name="moving_mass"><inertial><origin xyz="0.2 0 0"/><mass value="2"/><inertia ixx=".02" iyy=".02" izz=".02"/></inertial></link>',
            '  <joint name="turn" type="revolute"><parent link="base"/><child link="joint_frame"/><axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="5" velocity="2"/></joint>',
            '  <joint name="fixed_mass" type="fixed"><parent link="joint_frame"/><child link="moving_mass"/></joint>',
            '</robot>'
        ].join('\n');
        check(s.loadSource('custom', massless, true) &&
            s.robot.bodies.length === 2 &&
            s.robot.joints.length === 1 &&
            s.robot.bodies[1].model.links.map(function (link) {
                return link.name;
            }).join(',') === 'joint_frame,moving_mass' &&
            Math.abs(s.robot.bodies[1].model.mass - 2) < 1e-9,
        'A movable joint whose child starts with a massless fixed-chain link was lost.',
        {
            bodies: s.robot.bodies.length,
            links: s.robot.bodies[1]?.model.links,
            joints: s.robot.joints.length
        });
        joint('turn').target = 0.3;
        s.advanceFixed(4);
        check(Math.abs(joint('turn').position - 0.3) < 0.03,
            'The massless-child fixed chain did not move through its revolute joint.',
            joint('turn').position);
        results.push({
            test: 'Massless movable child with fixed mass descendant'
        });

        const continuous = valid.replace(
            'type="revolute"', 'type="continuous"')
            .replace(
                '<limit lower="-1" upper="1" effort="5" velocity="2"/>',
                '');
        check(s.loadSource('custom', continuous, true) &&
            s.robot.joints.length === 1 &&
            s.robot.joints[0].type === 'continuous' &&
            s.robot.joints[0].passive,
        'A valid continuous joint without a limit crashed or acquired a motor.',
        continuous);
        results.push({ test: 'Continuous joint without limit' });

        const rotatedSlider = [
            '<robot name="rotated-prismatic">',
            '  <link name="base"><inertial><mass value="1"/><inertia ixx=".01" iyy=".01" izz=".01"/></inertial></link>',
            '  <link name="child"><inertial><mass value="1"/><inertia ixx=".01" iyy=".01" izz=".01"/></inertial></link>',
            '  <joint name="slide" type="prismatic">',
            '    <origin xyz="0 0 0" rpy="0 1.5707963267948966 0"/>',
            '    <parent link="base"/><child link="child"/><axis xyz="0 0 1"/>',
            '    <limit lower="-0.2" upper="0.2" effort="20" velocity="0.5"/>',
            '  </joint>',
            '</robot>'
        ].join('\n');
        check(s.loadSource('custom', rotatedSlider, true) &&
            s.robot.joints.length === 1,
        'The rotated prismatic URDF did not load.');
        joint('slide').target = 0.1;
        s.advanceFixed(5);
        const slideError = s.kinematicsError();
        check(Math.abs(joint('slide').position - 0.1) < 0.003 &&
            slideError.position < 0.003 && slideError.orientation < 0.02,
        'Parent and child prismatic frame axes did not map to the same world axis.',
        { position: joint('slide').position, error: slideError });
        results.push({
            test: 'Rotated prismatic joint frames',
            positionErrorMeters: slideError.position
        });

        check(s.showModel('scara'), 'The SCARA model did not load.');
        const compound = s.robot.bodies.some(function (entry) {
            return entry.model.collisions.length > 1 && entry.compound;
        });
        const forearm = s.robot.bodies.find(function (entry) {
            return entry.model.name === 'forearm';
        });
        const principalFrame = forearm.body.principalInertiaLocalFrame();
        check(compound &&
            Math.hypot(principalFrame.x, principalFrame.y,
                principalFrame.z) > 0.05,
        'Compound colliders or principal inertia axes are missing.',
        { compound, principalFrame });
        joint('stroke').target = 0.1;
        s.advanceFixed(5);
        check(joint('stroke').type === 'prismatic' &&
            Math.abs(joint('stroke').position - 0.1) < 0.004,
        'The prismatic stroke did not settle.', joint('stroke').position);
        const preserved = s.robot.description.name;
        check(!s.loadSource('custom', valid.replace(
            'axis xyz="0 0 1"', 'axis xyz="0 0 0"'), true) &&
            s.robot.description.name === preserved &&
            document.querySelectorAll('#messages li.error').length > 0,
        'An invalid edit replaced the working robot.');
        results.push({ test: 'Compound, prismatic and editor diagnostics' });

        s.resetSimulation();
        s.setDemo(true);
        s.showModel('scara');
        s.demoIndex = 1;
        s.demoTicks = 0;
        // The arm writes the whole text: every point of the planned strokes
        // has ink within 3 mm. With 1200 spheres at each 1 mm of line the
        // ink ended in the middle of the "o".
        const writingSeconds = s.MODELS[1].seconds - 0.5;
        s.advanceFixed(writingSeconds);
        const ink = s.robot.ink;
        const planned = s.robot.program.strokes.map(function (stroke) {
            return stroke.map(function (value) {
                const scene = s.scenePoint([value[0], value[1], 0]);
                return [scene.x, scene.z];
            });
        });
        const inkDistance = function (target) {
            let best = Infinity;
            for (const value of ink.points) {
                best = Math.min(best,
                    Math.hypot(value[0] - target[0], value[1] - target[1]));
            }
            return best;
        };
        const largestGap = function () {
            let gap = 0;
            for (const stroke of planned) {
                for (const target of stroke) {
                    gap = Math.max(gap, inkDistance(target));
                }
            }
            return gap;
        };
        const firstPass = {
            points: ink.pointEntities.length,
            strokes: ink.strokes,
            gap: largestGap()
        };
        check(planned.length === 5 && firstPass.strokes === 5 &&
            firstPass.points > 400 && firstPass.points < s.INK_MAX_POINTS &&
            firstPass.gap < 0.003,
        'The SCARA pen did not write the whole text.', firstPass);
        // A second text on top needs more ink than there are spheres: the
        // oldest spheres move to the pen, and the text is written to its end.
        s.demoTicks = 0;
        s.advanceFixed(writingSeconds);
        const lastStroke = planned[planned.length - 1];
        const textEnd = lastStroke[lastStroke.length - 1];
        const lastPoint = ink.points[
            (ink.next + ink.points.length - 1) % ink.points.length];
        const secondPass = {
            points: ink.pointEntities.length,
            recorded: ink.points.length,
            strokes: ink.strokes,
            gap: largestGap(),
            end: Math.hypot(lastPoint[0] - textEnd[0],
                lastPoint[1] - textEnd[1]),
            renderEntities: s.counts().renderEntities
        };
        check(secondPass.points === s.INK_MAX_POINTS &&
            secondPass.recorded === s.INK_MAX_POINTS &&
            secondPass.strokes === 10 && secondPass.gap < 0.003 &&
            secondPass.end < 0.003,
        'The pen ran out of ink in the second text.', secondPass);
        results.push({
            test: 'SCARA ink', points: firstPass.points,
            largestGapMillimeters: firstPass.gap * 1000,
            secondPassPoints: secondPass.points,
            secondPassLargestGapMillimeters: secondPass.gap * 1000
        });

        s.resetSimulation();
        const initial = JSON.stringify(s.counts());
        for (let index = 0; index < 3; index++) {
            s.advanceFixed(0.5);
            s.resetSimulation();
        }
        check(JSON.stringify(s.counts()) === initial,
            'Reset leaked Rhodonite entities or Rapier objects.',
            [initial, s.counts()]);
        s.resetSimulation();
        check(s.autoDemo && document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            document.getElementById('frames').checked &&
            Math.abs(s.world.gravity.y - s.GRAVITY) < 1e-6,
        'Reset did not restore the initial defaults.');
        results.push({ test: 'Reset defaults and cleanup' });

        check(document.getElementById('status').textContent.startsWith(
            s.renderer), 'The renderer status is incorrect.');
        results.push({ test: 'Graphics device', renderer: s.renderer });
        // <dynamics> and <mimic>, a loop of the Auto Demo and changes between
        // the models, with the checks that the stacks share.
        const shared = {
            TIME_STEP: s.TIME_STEP, GRAVITY: s.GRAVITY, DEG: s.DEG, MODELS: s.MODELS,
            get robot() { return s.robot; },
            get source() { return s.source; },
            get demoIndex() { return s.demoIndex; },
            updateReadouts: s.updateReadouts, kinematicsError: s.kinematicsError,
            setDemo: s.setDemo, setPhysicsShapes: s.setPhysicsShapes,
            resetSimulation: s.resetSimulation, showModel: s.showModel, counts: s.counts,
            advance: function (seconds, inspect) { s.advanceFixed(seconds, inspect); },
            load: function (text) {
                s.setDemo(false);
                s.setPhysicsShapes(false);
                check(s.loadSource('custom', text, true), 'Test robot did not load.',
                    document.getElementById('messages').textContent);
            },
            builtIn: function (key) {
                s.setDemo(false);
                s.setPhysicsShapes(false);
                check(s.showModel(key), 'Built-in model did not load.', key);
            }
        };
        const limits = { freeLossPerSwing: 0.001, follow: 0.002 };
        results.push(...runJointTests(shared, limits, check), ...runDemoLoop(shared, limits, check));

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
        s.resetSimulation();
        s.startLoop();
    }
}
