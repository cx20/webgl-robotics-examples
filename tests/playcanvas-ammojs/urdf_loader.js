import * as pc from 'playcanvas';
import { runJointTests, runDemoLoop } from '../urdf_loader_joints.js';

// Run from the PlayCanvas + Ammo.js URDF Loader page's browser console.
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
        const expected = {
            arm: { links: 10, revolute: 6 },
            scara: { links: 9, revolute: 3, prismatic: 1 },
            cart: { links: 4, continuous: 2 },
            gripper: { links: 8, revolute: 4, prismatic: 1 },
            pendulums: { links: 5, revolute: 3 }
        };
        for (const model of s.MODELS) {
            const parsed = UrdfParser.parse(model.text);
            check(parsed.robot && !parsed.errors.length &&
                !parsed.warnings.length,
                'A built-in URDF did not parse cleanly.',
                [model.key, parsed.errors, parsed.warnings]);
            const types = {};
            for (const entry of parsed.robot.joints) {
                types[entry.type] = (types[entry.type] || 0) + 1;
            }
            check(parsed.robot.links.length === expected[model.key].links &&
                Object.keys(types).every(function (type) {
                    return types[type] === expected[model.key][type] ||
                        type === 'fixed';
                }),
                'A built-in URDF has the wrong structure.',
                [model.key, types]);
        }
        results.push({
            test: 'Parser and built-in models',
            models: s.MODELS.length
        });

        const good = [
            '<robot name="test">',
            '  <link name="a"/>',
            '  <link name="b"><inertial><mass value="1"/><inertia ixx="0.01" iyy="0.01" izz="0.01"/></inertial></link>',
            '  <joint name="j" type="revolute">',
            '    <parent link="a"/><child link="b"/>',
            '    <axis xyz="0 0 1"/>',
            '    <limit lower="-1" upper="1" effort="5" velocity="2"/>',
            '  </joint>',
            '</robot>'
        ].join('\n');
        const invalid = UrdfParser.parse(good
            .replace('0 0 1', '0 0 0'));
        check(invalid.robot === null &&
            invalid.errors.some(function (entry) {
                return entry.message.includes('axis has no direction') &&
                    entry.line === 4;
            }),
            'The parser did not report an invalid axis with its line.',
            invalid.errors);
        results.push({ test: 'Parser diagnostics', passed: true });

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
        results.push({ test: 'Forward kinematics', passed: true });

        s.setDemo(false);
        check(s.showModel('arm'), 'The arm model did not load.');
        s.setPhysicsShapes(false);
        joint('shoulder_pan').target = 0.7;
        joint('shoulder_lift').target = -0.2;
        s.advanceFixed(8);
        check(Math.abs(joint('shoulder_pan').position - 0.7) < 0.01 &&
            Math.abs(joint('shoulder_lift').position + 0.2) < 0.01 &&
            s.robot.bodies.length === 7 &&
            s.kinematicsError().position < 0.005 &&
            s.kinematicsError().orientation < s.DEG,
            'Rigid links and hinge motors did not follow the URDF.',
            {
                pan: joint('shoulder_pan').position,
                lift: joint('shoulder_lift').position,
                error: s.kinematicsError()
            });
        results.push({
            test: 'Hinge bodies and motors',
            positionErrorMeters: s.kinematicsError().position
        });

        const inertial = s.robot.bodies.find(function (entry) {
            return !entry.body.fixed;
        });
        const axis = inertial.node.right.clone();
        inertial.node.rigidbody.angularVelocity.set(0, 0, 0);
        const impulse = new Ammo.btVector3(axis.x * 0.01, axis.y * 0.01,
            axis.z * 0.01);
        inertial.node.rigidbody.body.applyTorqueImpulse(impulse);
        Ammo.destroy(impulse);
        const angularSpeed = inertial.node.rigidbody.angularVelocity.dot(axis);
        const expectedSpeed = 0.01 / inertial.principalInertia[0];
        check(Math.abs(angularSpeed / expectedSpeed - 1) < 0.0001,
            'URDF principal inertia was not applied to the Ammo body.',
            [angularSpeed, expectedSpeed, inertial.principalInertia]);
        check(s.kinematicsError().position < 0.005,
            'Rebasing the rigid body at its URDF center of mass moved its links.',
            s.kinematicsError());
        s.showModel('arm');
        results.push({
            test: 'URDF mass properties in Ammo',
            inertiaResponseRatio: angularSpeed / expectedSpeed
        });

        check(s.showModel('scara'), 'The SCARA model did not load.');
        const offDiagonal = s.robot.bodies.find(function (entry) {
            return !entry.body.fixed && (
                Math.abs(entry.body.inertia[0][2]) > 1e-8 ||
                Math.abs(entry.body.inertia[0][1]) > 1e-8 ||
                Math.abs(entry.body.inertia[1][2]) > 1e-8);
        });
        const tensor = offDiagonal.body.inertia;
        const sceneTensor = [
            [tensor[0][0], tensor[0][2], -tensor[0][1]],
            [tensor[2][0], tensor[2][2], -tensor[2][1]],
            [-tensor[1][0], -tensor[1][2], tensor[1][1]]
        ];
        const expectedRotation = UrdfBodies.principalAxes(sceneTensor).rotation;
        const actualRotation = offDiagonal.frame.rotation;
        const actual = [actualRotation.x, actualRotation.y,
            actualRotation.z, actualRotation.w];
        const dot = Math.abs(actual.reduce(function (sum, value, index) {
            return sum + value * expectedRotation[index];
        }, 0));
        check(dot > 0.999999,
            'URDF principal inertia axes were converted twice.',
            { expected: expectedRotation, actual: actual });
        results.push({ test: 'Off-diagonal URDF inertia frame', quaternionDot: dot });

        s.setPhysicsShapes(false);
        joint('stroke').target = 0.1;
        s.advanceFixed(5);
        check(joint('stroke').type === 'prismatic' &&
            Math.abs(joint('stroke').position - 0.1) < 0.004 &&
            Boolean(s.robot.ink),
            'The slider joint or writing surface was not created.',
            [joint('stroke').position, !!s.robot.ink]);
        // The effort of a prismatic joint is the force of its motor. The
        // stroke carries about 10 N: 20 N hold it and 5 N let it sink to its
        // end. Passed unscaled, 5 N held it too.
        const strokeEffort = joint('stroke').effort;
        joint('stroke').effort = 5;
        s.advanceFixed(3);
        const sunk = joint('stroke').position;
        joint('stroke').effort = 20;
        s.advanceFixed(3);
        const held = joint('stroke').position;
        joint('stroke').effort = strokeEffort;
        check(sunk > 0.19 && Math.abs(held - 0.1) < 0.004,
            'The effort of the stroke does not limit the force of its motor.', [sunk, held]);
        const badLine = good.replace('0 0 1', '0 0 0');
        const current = s.source.key;
        check(!s.loadSource('custom', badLine, true) &&
            s.source.key === current && s.robot.description.name === 'scara' &&
            document.querySelectorAll('#messages li.error').length > 0,
            'An invalid edit replaced the working robot.');
        results.push({ test: 'Slider, ink and invalid edit', passed: true });

        const imports = JSON.parse(
            document.querySelector('script[type="importmap"]').textContent
        ).imports;
        check(imports.playcanvas.includes(
            'playcanvas@' + s.PLAYCANVAS_VERSION + '/'),
            'The PlayCanvas import is not pinned.', imports);
        check(Object.values(s.AMMO_URLS).every(function (url) {
            return url.includes('/engine@' + s.PLAYCANVAS_VERSION + '/');
        }), 'Ammo is not pinned to the PlayCanvas tag.');
        results.push({
            test: 'Pinned renderer and physics',
            playcanvas: s.PLAYCANVAS_VERSION
        });

        check(s.showModel('arm'), 'Could not return to the arm model.');
        const initial = JSON.stringify(s.counts());
        for (let index = 0; index < 5; index++) {
            s.setPhysicsShapes(true);
            s.advanceFixed(1);
            s.resetSimulation();
            s.setDemo(false);
            s.showModel('arm');
            s.setPhysicsShapes(false);
        }
        check(JSON.stringify(s.counts()) === initial,
            'Reset leaked URDF physics or render objects.',
            [initial, s.counts()]);
        s.resetSimulation();
        check(s.autoDemo &&
            document.getElementById('demo').checked &&
            document.getElementById('shapes').checked &&
            document.getElementById('frames').checked &&
            Math.abs(s.app.systems.rigidbody.gravity.y + s.GRAVITY) < 1e-6,
            'Reset did not restore the demo defaults.');
        results.push({ test: 'Reset cleanup', counts: s.counts() });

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
        const limits = { freeLossPerSwing: 0.001, follow: 0.003 };
        results.push(...runJointTests(shared, limits, check), ...runDemoLoop(shared, limits, check));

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
        s.resetSimulation();
        s.startLoop();
    }
}
