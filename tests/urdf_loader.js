// Run from the URDF Loader sample's browser console; no test framework or build is required.
import { runJointTests } from './urdf_loader_joints.js';

export function runUrdfLoaderTests() {
    const results = [];
    const K = UrdfKinematics;
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function advance(seconds, inspect) {
        for (let i = 0; i < Math.round(seconds / TIME_STEP); i++) {
            scene._advancePhysicsEngineStep(TIME_STEP * 1000);
            if (inspect) {
                inspect(i);
            }
        }
    }
    function near(a, b, tolerance) {
        return a.length === b.length && a.every(function (value, index) {
            return Math.abs(value - b[index]) <= tolerance;
        });
    }
    function messages(kind) {
        return Array.from(document.querySelectorAll('#messages li' + (kind ? '.' + kind : '')))
            .map(function (item) { return item.textContent; });
    }
    // Builds a robot from a text, as the Load button does for an edited text.
    function load(text) {
        if (autoDemo) {
            setDemo(false);
        }
        setPhysicsShapes(false);
        check(loadSource('custom', text, true), 'Test robot did not load.', messages());
    }
    function builtIn(key) {
        if (autoDemo) {
            setDemo(false);
        }
        setPhysicsShapes(false);
        check(showModel(key), 'Built-in model did not load.', [key, messages()]);
    }
    function joint(name) {
        return robot.joints.find(function (entry) { return entry.name === name; });
    }
    // Position of a link frame of the Havok bodies, in the URDF frame.
    function linkPoint(name) {
        kinematicsError();
        const position = robot.links.find(function (entry) { return entry.name === name; }).position;
        return [position.x, position.z, position.y];
    }
    // Havok counts the bodies, shapes and constraints that it has allocated.
    function counts() {
        return [scene.meshes.length, scene.materials.length, scene.textures.length, scene.transformNodes.length,
            scene.getPhysicsEngine().getBodies().length].concat(havok.HP_GetStatistics()[1]);
    }

    // Texts of small test robots.
    function boxLink(name, mass, size, xyz) {
        const origin = '<origin xyz="' + xyz.join(' ') + '"/>';
        const box = '<geometry><box size="' + size.join(' ') + '"/></geometry>';
        return '<link name="' + name + '"><inertial>' + origin + '<mass value="' + mass + '"/>' +
            '<inertia ixx="' + mass * (size[1] * size[1] + size[2] * size[2]) / 12 +
            '" iyy="' + mass * (size[0] * size[0] + size[2] * size[2]) / 12 +
            '" izz="' + mass * (size[0] * size[0] + size[1] * size[1]) / 12 + '"/></inertial>' +
            '<visual>' + origin + box + '</visual><collision>' + origin + box + '</collision></link>';
    }
    function jointXml(name, type, parent, child, options) {
        const limit = options.limit;
        return '<joint name="' + name + '" type="' + type + '"><parent link="' + parent + '"/><child link="' + child + '"/>' +
            '<origin xyz="' + (options.xyz || [0, 0, 0]).join(' ') + '" rpy="' + (options.rpy || [0, 0, 0]).join(' ') + '"/>' +
            (options.axis ? '<axis xyz="' + options.axis.join(' ') + '"/>' : '') +
            (limit ? '<limit lower="' + limit[0] + '" upper="' + limit[1] + '" effort="' + limit[2] +
                '" velocity="' + limit[3] + '"/>' : '') + '</joint>';
    }
    function robotXml(parts) {
        return '<robot name="test">\n' + parts.join('\n') + '\n</robot>';
    }
    // A post that is fixed to the world, with its top at `height`.
    function post(height) {
        return ['<link name="world"/>', boxLink('post', 5, [0.1, 0.1, height], [0, 0, height / 2]),
            jointXml('post_mount', 'fixed', 'world', 'post', {})];
    }
    // One joint on a post of 0.5 m, with a cube and the frame "tip" on its link.
    function oneJoint(type, tip, options) {
        return robotXml(post(0.5).concat([
            jointXml('j', type, 'post', 'arm', Object.assign({ xyz: [0, 0, 0.5] }, options)),
            boxLink('arm', 0.5, [0.08, 0.08, 0.08], tip.map(function (value) { return value / 2; })),
            jointXml('tip_mount', 'fixed', 'arm', 'tip', { xyz: tip }),
            '<link name="tip"/>'
        ]));
    }

    engine.stopRenderLoop();
    try {
        // The parser reads the built-in models without a complaint.
        {
            const expected = {
                arm: { root: 'world', links: 10, types: { revolute: 6, fixed: 3 } },
                scara: { root: 'world', links: 9, types: { revolute: 3, prismatic: 1, fixed: 4 } },
                cart: { root: 'base_link', links: 4, types: { continuous: 2, fixed: 1 } },
                gripper: { root: 'world', links: 8, types: { revolute: 4, prismatic: 1, fixed: 2 } },
                pendulums: { root: 'world', links: 5, types: { revolute: 3, fixed: 1 } }
            };
            for (const model of MODELS) {
                const result = UrdfParser.parse(model.text);
                check(result.robot && !result.errors.length && !result.warnings.length,
                    'Built-in model has errors or warnings.', [model.key, result.errors, result.warnings]);
                const types = {};
                for (const entry of result.robot.joints) {
                    types[entry.type] = (types[entry.type] || 0) + 1;
                }
                check(result.robot.root === expected[model.key].root &&
                    result.robot.links.length === expected[model.key].links &&
                    Object.keys(types).length === Object.keys(expected[model.key].types).length &&
                    Object.keys(types).every(function (type) { return types[type] === expected[model.key].types[type]; }) &&
                    result.robot.order.length === result.robot.joints.length,
                    'Built-in model was read with a wrong structure.', [model.key, result.robot.root, types]);
            }
            const cart = UrdfParser.parse(MODELS[2].text).robot;
            check(cart.linkByName.caster.friction === 0 && cart.linkByName.left_wheel.friction === null &&
                cart.jointByName.left_wheel_joint.limit.upper === Infinity &&
                near(cart.jointByName.left_wheel_joint.axis, [0, 1, 0], 0) &&
                cart.linkByName.left_wheel.collisions[0].geometry.type === 'cylinder' &&
                cart.linkByName.base_link.visuals.length === 2 &&
                near(cart.linkByName.base_link.visuals[1].color, [0.91, 0.584, 0.22, 1], 1e-9),
                'Details of the cart were read wrong.');
            const gripper = UrdfParser.parse(MODELS[3].text).robot;
            check(JSON.stringify(gripper.jointByName.rack.mimic) === '{"joint":"left_knuckle","multiplier":0.08,"offset":0.02}' &&
                JSON.stringify(gripper.jointByName.right_knuckle.mimic) === '{"joint":"left_knuckle","multiplier":1,"offset":0}' &&
                gripper.jointByName.left_knuckle.mimic === null &&
                JSON.stringify(gripper.jointByName.rack.dynamics) === '{"damping":2,"friction":1}' &&
                JSON.stringify(cart.jointByName.left_wheel_joint.dynamics) === '{"damping":0,"friction":0}',
                'The mimic joints or the joint dynamics were read wrong.');
            // Start positions: a joint that mimics a mimic is placed last.
            check(JSON.stringify(K.restPositions(gripper)) ===
                '{"left_knuckle":0,"left_finger":0,"right_knuckle":0,"right_finger":0,"rack":0.02}',
                'The start positions of the gripper are wrong.', K.restPositions(gripper));
            results.push({ test: 'Parser reads the built-in models', models: MODELS.length });
        }

        // The parser names what is wrong with a text, and where.
        {
            const good = [
                '<robot name="t">',
                '  <link name="a"/>',
                '  <link name="b"><inertial><mass value="1"/><inertia ixx="0.01" iyy="0.01" izz="0.01"/></inertial></link>',
                '  <joint name="j" type="revolute">',
                '    <parent link="a"/><child link="b"/>',
                '    <axis xyz="0 0 1"/>',
                '    <limit lower="-1" upper="1" effort="5" velocity="2"/>',
                '  </joint>',
                '</robot>'].join('\n');
            check(UrdfParser.parse(good).robot && !UrdfParser.parse(good).warnings.length, 'Reference text was rejected.');
            const inertial = '<inertial><mass value="1"/><inertia ixx="0.01" iyy="0.01" izz="0.01"/></inertial>';
            const extra = function (text) { return good.replace('</robot>', text + '\n</robot>'); };
            // A second moving joint "k" on line 10, with `inside` as an extra
            // element, and `first` as an extra element of the joint "j".
            const second = function (inside, first, limit) {
                return extra('  <link name="c">' + inertial + '</link>\n  <joint name="k" type="revolute"><parent link="b"/><child link="c"/>' +
                    (limit || '<limit lower="-1" upper="1" effort="5" velocity="2"/>') + inside + '</joint>').replace('    <axis', '    ' + (first || '') + '<axis');
            };
            const cases = [
                ['not well-formed XML', good.replace('</robot>', ''), 'not well-formed XML', true],
                ['wrong root element', good.replace(/robot/g, 'model'), 'A URDF starts with <robot>', null],
                ['empty text', '  \n', 'The text is empty', null],
                ['no link', '<robot name="t"/>', 'The robot has no <link>', null],
                ['duplicate link', extra('  <link name="b"/>'), 'link "b" is defined twice', 9],
                ['duplicate joint', extra('  <joint name="j" type="fixed"><parent link="a"/><child link="b"/></joint>'),
                    'joint "j" is defined twice', 9],
                ['undefined parent', good.replace('parent link="a"', 'parent link="x"'), 'the parent link "x" is not defined', 4],
                ['missing child', good.replace('<child link="b"/>', ''), '<child link="..."> is missing', 4],
                ['same parent and child', good.replace('child link="b"', 'child link="a"'), 'parent and child are the same link', 4],
                ['two roots', extra('  <link name="c"/>'), '2 links without a parent joint: "a", "c"', 9],
                ['loop through every link', extra('  <joint name="k" type="fixed"><parent link="b"/><child link="a"/></joint>'),
                    'the joints form a loop', null],
                ['loop beside the tree', extra('  <link name="c"/>\n  <link name="d"/>\n' +
                    '  <joint name="k" type="fixed"><parent link="c"/><child link="d"/></joint>\n' +
                    '  <joint name="l" type="fixed"><parent link="d"/><child link="c"/></joint>'),
                    'form a loop that is not connected to the root link "a"', 9],
                ['link with two parents', extra('  <link name="c"/>\n' +
                    '  <joint name="k" type="fixed"><parent link="c"/><child link="b"/></joint>'),
                    'already the child of joint "j"', 10],
                ['revolute joint without limit', good.replace(/\n.*<limit.*/, ''), 'a revolute joint needs <limit', 4],
                ['limit without effort', good.replace(' effort="5"', ''), 'the attribute effort is missing', 4],
                ['lower above upper', good.replace('lower="-1"', 'lower="2"'), 'the lower limit is above the upper limit', 4],
                ['negative effort', good.replace('effort="5"', 'effort="-5"'), 'must not be negative', 4],
                ['axis of zero length', good.replace('0 0 1', '0 0 0'), 'the axis has no direction', 4],
                ['text in a number', good.replace('0 0 1', '0 0 up'), 'xyz="0 0 up" is not 3 numbers', 4],
                ['xacro expression', good.replace('upper="1"', 'upper="${limit}"'), 'Xacro expressions are not evaluated', 4],
                ['negative damping', good.replace('<axis', '<dynamics damping="-1"/><axis'), 'damping of <dynamics> must not be negative', 4],
                ['negative friction', good.replace('<axis', '<dynamics friction="-1"/><axis'), 'friction of <dynamics> must not be negative', 4],
                ['mimic without a joint', good.replace('<axis', '<mimic multiplier="2"/><axis'), 'the attribute joint is missing', 4],
                ['mimic of an unknown joint', good.replace('<axis', '<mimic joint="x"/><axis'), 'the joint "x" is not defined', 4],
                ['mimic of itself', good.replace('<axis', '<mimic joint="j"/><axis'), 'a joint cannot mimic itself', 4],
                ['mimic of a fixed joint', extra('  <link name="c"/>\n  <joint name="k" type="fixed"><parent link="b"/><child link="c"/></joint>')
                    .replace('<axis', '<mimic joint="k"/><axis'), 'the joint "k" is fixed', 4],
                ['mimic loop', second('<mimic joint="j"/>', '<mimic joint="k"/>'), 'follow each other in a loop', 4],
                ['text as multiplier', second('<mimic joint="j" multiplier="two"/>'), 'multiplier="two" is not a number', 10],
                ['unknown joint type', good.replace('revolute', 'hinge'), '"hinge" is not a joint type', 4],
                ['floating joint', good.replace('revolute', 'floating'), 'the joint type "floating" is not supported', 4],
                ['negative mass', good.replace('mass value="1"', 'mass value="-1"'), 'the mass is negative', 3],
                ['impossible inertia', good.replace('ixx="0.01"', 'ixx="0.01" ixy="0.02"'), 'the inertia is not positive definite', 3],
                ['moved link without mass', good.replace(inertial, ''), 'is moved by joint "j" but has no mass', 3],
                ['mesh shape', good.replace(inertial, inertial + '<visual><geometry><mesh filename="b.stl"/></geometry></visual>'),
                    '<mesh> geometry is not supported', 3],
                ['box of negative size', good.replace(inertial, inertial + '<collision><geometry><box size="0.1 -0.1 0.1"/></geometry></collision>'),
                    'the size of a <box> must be positive', 3],
                ['visual without shape', good.replace(inertial, inertial + '<visual/>'), '<geometry> with a shape is missing', 3]
            ];
            for (const entry of cases) {
                const result = UrdfParser.parse(entry[1]);
                const found = result.errors.find(function (error) { return error.message.includes(entry[2]); });
                check(result.robot === null && found, 'Parser did not report: ' + entry[0], result.errors);
                check(entry[3] === true ? found.line > 0 : found.line === entry[3],
                    'Parser reported a wrong line for: ' + entry[0], [found.line, entry[3]]);
            }
            const three = UrdfParser.parse(good.replace('0 0 1', '0 0 0').replace('lower="-1"', 'lower="2"')
                .replace('mass value="1"', 'mass value="-1"'));
            check(three.errors.length === 3, 'Parser did not report every error of a text.', three.errors);
            // A commented element is not what an error points at.
            const commented = UrdfParser.parse(good.replace('<robot name="t">',
                '<robot name="t">\n<!-- <joint name="j" type="fixed"/> -->').replace('0 0 1', '0 0 0'));
            check(commented.errors[0].line === 5, 'A comment misled the line of an error.', commented.errors);
            // What a mimic joint cannot do is a warning.
            const limited = [
                ['more than its range', second('<mimic joint="j" multiplier="2"/>', '', '<limit lower="-1" upper="1" effort="5" velocity="9"/>'),
                    'asks for -2 to 2, which is more than the range of the joint'],
                ['more than its velocity', second('<mimic joint="j" multiplier="2"/>', '', '<limit lower="-3" upper="3" effort="5" velocity="2"/>'),
                    'it would need a velocity of 4'],
                ['no effort', second('<mimic joint="j"/>', '', '<limit lower="-1" upper="1" effort="0" velocity="2"/>'), 'It does not follow'],
                ['fixed mimic', extra('  <link name="c"/>\n  <joint name="k" type="fixed"><parent link="b"/><child link="c"/><mimic joint="j"/></joint>'),
                    '<mimic> of a fixed joint is ignored']
            ];
            for (const entry of limited) {
                const result = UrdfParser.parse(entry[1]);
                check(result.robot && result.warnings.length === 1 && result.warnings[0].message.includes(entry[2]) &&
                    result.warnings[0].line === 10, 'Parser did not warn about a mimic joint: ' + entry[0], [result.errors, result.warnings]);
            }
            check(!UrdfParser.parse(second('<mimic joint="j" multiplier="-1"/><dynamics damping="0.1" friction="0"/>')).warnings.length,
                'Parser warned about a correct mimic joint.');
            const tolerant = UrdfParser.parse(good
                .replace('lower="-1" upper="1"', 'lower="-4" upper="4"')
                .replace(inertial, inertial + '<visual><geometry><sphere radius="0.1"/></geometry><material name="none"/></visual>')
                .replace('</robot>', '<transmission name="t"/><transmission name="u"/></robot>'));
            const warnings = tolerant.warnings.map(function (warning) { return warning.message; }).join(' | ');
            check(tolerant.robot && !tolerant.errors.length && tolerant.warnings.length === 3 &&
                ['Ignored: <transmission> x 2',
                    'the material "none" has no colour', 'a range beyond +/-180 deg'].every(function (text) {
                    return warnings.includes(text);
                }), 'Parser did not warn about what it ignores.', tolerant.warnings);
            results.push({ test: 'Parser reports errors and warnings', rejected: cases.length, warnings: tolerant.warnings.length + limited.length });
        }

        // Kinematics against hand calculations.
        {
            const quarter = Math.PI / 2;
            check(near(K.rotate(K.fromRpy([0, 0, quarter]), [1, 0, 0]), [0, 1, 0], 1e-12) &&
                near(K.rotate(K.fromRpy([quarter, 0, 0]), [0, 1, 0]), [0, 0, 1], 1e-12) &&
                near(K.rotate(K.fromRpy([0, quarter, 0]), [1, 0, 0]), [0, 0, -1], 1e-12) &&
                // Roll is applied first and yaw last.
                near(K.rotate(K.fromRpy([quarter, 0, quarter]), [0, 1, 0]), [0, 0, 1], 1e-12) &&
                near(K.rotate(K.fromRpy([quarter, 0, quarter]), [1, 0, 0]), [0, 1, 0], 1e-12),
                'Roll, pitch and yaw are not URDF fixed-axis angles.');
            const arm = UrdfParser.parse(MODELS[0].text).robot;
            const tool = function (positions) { return K.forward(arm, positions).tool0.position; };
            check(near(tool({}), [0, 0, 3.70], 1e-9) &&
                near(tool({ shoulder_lift: quarter }), [3.10, 0, 0.60], 1e-9) &&
                near(tool({ shoulder_pan: quarter, shoulder_lift: quarter }), [0, 3.10, 0.60], 1e-9) &&
                near(tool({ elbow: quarter }), [1.90, 0, 1.80], 1e-9) &&
                near(tool({ wrist_pitch: -quarter }), [-0.62, 0, 3.08], 1e-9),
                'Forward kinematics of the arm is wrong.', tool({ shoulder_lift: quarter }));
            const scara = UrdfParser.parse(MODELS[1].text).robot;
            const plate = function (positions) { return K.forward(scara, positions).tool_plate.position; };
            check(near(plate({}), [0.75, 0, 0.68], 1e-9) &&
                near(K.forward(scara, { stroke: 0.1 }).pen_tip.position, [0.75, 0, 0.465], 1e-9) &&
                near(K.forward(scara, {}).paper.position, [0.36, -0.30, 0.45], 1e-9) &&
                near(plate({ stroke: 0.1 }), [0.75, 0, 0.58], 1e-9) &&
                near(plate({ shoulder: quarter }), [0, 0.75, 0.68], 1e-9) &&
                near(plate({ elbow: quarter }), [0.42, 0.33, 0.68], 1e-9),
                'Forward kinematics of the SCARA arm is wrong.', plate({ elbow: quarter }));
            // The mirror image keeps "rotate, then convert" equal to "convert, then rotate".
            const frames = K.leftHandedYUp;
            let mirror = 0;
            for (let i = 0; i < 20; i++) {
                const q = K.fromRpy([0.7 * i, 1.3 * i + 0.2, -0.4 * i + 1]);
                const v = [Math.sin(i), Math.cos(2 * i), 0.3 * i - 2];
                const direct = frames.point(K.rotate(q, v));
                const converted = K.rotate(frames.rotation(q), frames.point(v));
                mirror = Math.max(mirror, K.length(K.subtract(direct, converted)));
            }
            check(near(frames.point([1, 2, 3]), [1, 3, 2], 0) && mirror < 1e-12 &&
                near(K.rotate(K.fromAxisAngle(frames.rotationAxis([0, 0, 1]), quarter), frames.point([1, 0, 0])),
                    frames.point([0, 1, 0]), 1e-12),
                'Conversion to the left-handed frame is not a mirror image.', mirror);
            results.push({ test: 'Kinematics', mirrorError: mirror });
        }

        // Links that are fixed together become one body.
        {
            const arm = UrdfParser.parse(MODELS[0].text).robot;
            const model = UrdfBodies.build(arm, {});
            const last = model.bodies[6];
            check(model.bodies.length === 7 && model.joints.length === 6 && model.bodies[0].fixed &&
                model.bodies[0].links.map(function (entry) { return entry.name; }).join() === 'world,base_link' &&
                last.links.map(function (entry) { return entry.name; }).join() === 'wrist_roll_link,tool_flange,tool0' &&
                Math.abs(model.totalMass - 29.2) < 1e-9, 'Links were not grouped into bodies as expected.');
            // Hand calculation for the wrist roll link (0.5 kg cylinder) with the tool flange (0.3 kg box).
            check(Math.abs(last.mass - 0.8) < 1e-12 && near(last.centerOfMass, [0, 0, 0.18125], 1e-7) &&
                Math.abs(last.inertia[0][0] - 0.0125005) < 2e-7 && Math.abs(last.inertia[1][1] - 0.0131880) < 2e-7 &&
                Math.abs(last.inertia[2][2] - 0.0068375) < 2e-7 && Math.abs(last.inertia[0][1]) < 1e-12,
                'Mass properties of joined links are wrong.', [last.centerOfMass, last.inertia]);
            check(near(model.linkBody.tool0.transform.position, [0, 0, 0.38], 1e-12) &&
                near(model.joints[1].frame.position, [0, 0, 0.30], 1e-12),
                'Frames inside a body are wrong.');
            const cart = UrdfParser.parse(MODELS[2].text).robot;
            check(!UrdfBodies.build(cart, {}).bodies[0].fixed && UrdfBodies.build(cart, { fixedBase: true }).bodies[0].fixed &&
                UrdfBodies.build(cart, {}).bodies.length === 3, 'Root link of the cart is not free.');
            // A root link without mass is an anchor, whatever its name.
            const anchored = UrdfParser.parse(robotXml(['<link name="base"/>',
                boxLink('arm', 1, [0.1, 0.1, 0.1], [0, 0, 0]),
                jointXml('j', 'continuous', 'base', 'arm', { axis: [0, 0, 1] })])).robot;
            check(UrdfBodies.build(anchored, {}).bodies[0].fixed, 'A root link without mass is not fixed.');
            // Principal axes of a tensor that is turned by a known rotation.
            const turn = K.fromRpy([0.4, -0.7, 1.1]);
            const tensor = UrdfBodies.rotateTensor([[1, 0, 0], [0, 2, 0], [0, 0, 3.5]], turn);
            const principal = UrdfBodies.principalAxes(tensor);
            const rebuilt = UrdfBodies.rotateTensor([[principal.moments[0], 0, 0], [0, principal.moments[1], 0],
                [0, 0, principal.moments[2]]], principal.rotation);
            let difference = 0;
            for (let row = 0; row < 3; row++) {
                for (let column = 0; column < 3; column++) {
                    difference = Math.max(difference, Math.abs(rebuilt[row][column] - tensor[row][column]));
                }
            }
            check(near(principal.moments.slice().sort(), [1, 2, 3.5], 1e-12) && difference < 1e-12 &&
                Math.abs(tensor[0][1]) > 0.1, 'Principal axes of an inertia tensor are wrong.', [principal, difference]);
            results.push({ test: 'Rigid bodies from links', armBodies: model.bodies.length, principalAxesError: difference });
        }

        // The Havok bodies carry the mass properties of the URDF. As an
        // independent check, Havok calculates them itself from the collision
        // geometry at the density of each link: from box, cylinder and sphere
        // shapes, which have the volume of the URDF geometry. The shapes of
        // the sample are convex hulls, and the hull of a cylinder is a prism
        // with 16 sides, so Havok calculates up to 3% less mass and 6% less
        // inertia from those.
        {
            let worst = 0;
            let worstHull = 0;
            let bodies = 0;
            const fromPrimitives = function (record) {
                const node = new BABYLON.TransformNode('mass-check', scene);
                node.rotationQuaternion = BABYLON.Quaternion.Identity();
                const body = new BABYLON.PhysicsBody(node, BABYLON.PhysicsMotionType.DYNAMIC, false, scene);
                const container = new BABYLON.PhysicsShapeContainer(scene);
                container.filterMembershipMask = 0;
                container.filterCollideMask = 0;
                const shapes = record.body.collisions.map(function (collision, index) {
                    const center = toVector(collision.transform.position);
                    const rotation = toQuaternion(collision.transform.rotation);
                    const geometry = collision.geometry;
                    let shape;
                    if (geometry.type === 'box') {
                        shape = new BABYLON.PhysicsShapeBox(center, rotation,
                            new BABYLON.Vector3(geometry.size[0], geometry.size[2], geometry.size[1]), scene);
                    } else if (geometry.type === 'cylinder') {
                        const half = rotate(new BABYLON.Vector3(0, geometry.length / 2, 0), rotation);
                        shape = new BABYLON.PhysicsShapeCylinder(center.subtract(half), center.add(half),
                            geometry.radius, scene);
                    } else {
                        shape = new BABYLON.PhysicsShapeSphere(center, geometry.radius, scene);
                    }
                    shape.density = record.shapes[index].density;
                    container.addChild(shape);
                    return shape;
                });
                body.shape = container;
                const computed = body.computeMassProperties();
                body.dispose();
                shapes.forEach(function (shape) { shape.dispose(); });
                container.dispose();
                node.dispose();
                return computed;
            };
            const tensorOf = function (properties) {
                const result = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
                const moments = [properties.inertia.x, properties.inertia.y, properties.inertia.z];
                [BABYLON.Axis.X, BABYLON.Axis.Y, BABYLON.Axis.Z].forEach(function (axis, index) {
                    const column = rotate(axis, properties.inertiaOrientation).asArray();
                    for (let row = 0; row < 3; row++) {
                        for (let other = 0; other < 3; other++) {
                            result[row][other] += properties.mass * moments[index] * column[row] * column[other];
                        }
                    }
                });
                return result;
            };
            for (const model of MODELS) {
                builtIn(model.key);
                for (const record of robot.bodies.filter(function (entry) { return !entry.body.fixed; })) {
                    const set = record.physicsBody.getMassProperties();
                    const expected = K.leftHandedYUp.point(record.body.centerOfMass);
                    check(Math.abs(set.mass - record.body.mass) < 1e-6 &&
                        near(set.centerOfMass.asArray(), expected, 1e-6),
                        'Mass or centre of mass of a body is not that of the URDF.', [model.key, record.body.name]);
                    record.body.collisions.forEach(function (collision, index) {
                        const link = robot.description.linkByName[collision.link];
                        const volume = link.collisions.reduce(function (sum, entry) {
                            return sum + UrdfBodies.volume(entry.geometry);
                        }, 0);
                        record.shapes[index].density = link.inertial.mass / volume;
                    });
                    const computed = fromPrimitives(record);
                    const hulls = record.physicsBody.computeMassProperties();
                    const a = tensorOf(set);
                    const b = tensorOf(computed);
                    const c = tensorOf(hulls);
                    const size = Math.max(a[0][0], a[1][1], a[2][2]);
                    for (let row = 0; row < 3; row++) {
                        for (let column = 0; column < 3; column++) {
                            worst = Math.max(worst, Math.abs(a[row][column] - b[row][column]) / size);
                            worstHull = Math.max(worstHull, Math.abs(a[row][column] - c[row][column]) / size);
                        }
                    }
                    check(Math.abs(computed.mass - set.mass) < 1e-3 * set.mass &&
                        near(computed.centerOfMass.asArray(), set.centerOfMass.asArray(), 1e-4),
                        'Havok calculates another mass or centre of mass from the shapes.',
                        [model.key, record.body.name, computed.mass, computed.centerOfMass.asArray()]);
                    check(Math.abs(hulls.mass - set.mass) < 0.03 * set.mass &&
                        near(hulls.centerOfMass.asArray(), set.centerOfMass.asArray(), 2e-3),
                        'The convex hulls of the sample have another mass or centre of mass.',
                        [model.key, record.body.name, hulls.mass, hulls.centerOfMass.asArray()]);
                    bodies++;
                }
            }
            check(worst < 1e-4 && worstHull < 0.06 && bodies === 21,
                'Inertia of the URDF differs from the inertia of the shapes.', [worst, worstHull, bodies]);
            results.push({
                test: 'Mass properties in Havok', bodies: bodies, largestRelativeInertiaDifference: worst,
                largestRelativeInertiaDifferenceOfHulls: worstHull
            });
        }

        // Before the first step, every link is where the URDF puts it. The
        // meshes fill the calculated bounds, and rays find the surfaces of the
        // collision shapes where a hand calculation puts them.
        {
            const meshBounds = function () {
                const min = [Infinity, Infinity, Infinity];
                const max = [-Infinity, -Infinity, -Infinity];
                for (const record of robot.bodies) {
                    for (const mesh of record.meshes) {
                        // Corner by corner: the bounding box of a tilted
                        // cylinder is larger than the cylinder.
                        const world = mesh.computeWorldMatrix(true);
                        const corners = mesh.getVerticesData(BABYLON.VertexBuffer.PositionKind);
                        for (let index = 0; index < corners.length; index += 3) {
                            BABYLON.Vector3.TransformCoordinates(BABYLON.Vector3.FromArray(corners, index), world)
                                .asArray().forEach(function (value, k) {
                                    min[k] = Math.min(min[k], value);
                                    max[k] = Math.max(max[k], value);
                                });
                        }
                    }
                }
                return { min: min, max: max };
            };
            // First surface on the way from one point to another, all in the
            // URDF frame of the robot.
            const hit = function (from, to) {
                const result = new BABYLON.PhysicsRaycastResult();
                scene.getPhysicsEngine().raycastToRef(
                    new BABYLON.Vector3(from[0], from[2] + robot.lift, from[1]),
                    new BABYLON.Vector3(to[0], to[2] + robot.lift, to[1]), result);
                return result.hasHit ? [result.hitPointWorld.x, result.hitPointWorld.z,
                    result.hitPointWorld.y - robot.lift] : null;
            };
            // [from, to, hit]: the ray runs along one axis.
            const rays = {
                arm: [
                    [[0, 0, 10], [0, 0, 1], [0, 0, 3.70]],             // top of the tool flange
                    [[-5, 0, 1.2], [5, 0, 1.2], [-0.10, 0, 1.2]],      // upper arm, 0.20 wide in X
                    [[0, -5, 1.2], [0, 5, 1.2], [0, -0.12, 1.2]],      // upper arm, 0.24 wide in Y
                    [[-5, 0, 0.42], [5, 0, 0.42], [-0.28, 0, 0.42]],   // turntable, radius 0.28
                    [[0, 5, 3.62], [0, -5, 3.62], [0, 0.125, 3.62]],   // tool flange, 0.25 wide in Y
                    [[5, 0, 3.62], [-5, 0, 3.62], [0.15, 0, 3.62]]     // tool flange, 0.30 wide in X
                ],
                scara: [
                    [[0.75, 0, 10], [0.75, 0, 0.9], [0.75, 0, 1.10]],          // top of the quill
                    [[0.47, 0, 10], [0.47, 0, 0.9], [0.47, 0, 1.00]],          // top of the motor housing
                    [[-5, 0, 0.74], [5, 0, 0.74], [-0.07, 0, 0.74]],           // end of the upper arm box
                    [[0.21, -5, 0.74], [0.21, 5, 0.74], [0.21, -0.07, 0.74]],  // upper arm, 0.14 wide
                    [[5, 0, 0.67], [-5, 0, 0.67], [0.84, 0, 0.67]],            // tool plate, 0.18 long
                    [[0.75, -5, 0.67], [0.75, 5, 0.67], [0.75, -0.025, 0.67]], // tool plate, 0.05 wide
                    [[5, 0, 0.62], [-5, 0, 0.62], [0.759, 0, 0.62]],           // pen, radius 9 mm
                    [[0.50, 0.2, 10], [0.50, 0.2, 0.1], [0.50, 0.2, 0.45]]     // table top; the paper has no collision shape
                ],
                cart: [
                    [[0, 0.165, 10], [0, 0.165, 0.1], [0, 0.165, 0.18]],       // top of the left wheel
                    [[0, 5, 0.09], [0, -5, 0.09], [0, 0.185, 0.09]],           // outer face of the left wheel
                    [[5, 0.165, 0.09], [-5, 0.165, 0.09], [0.09, 0.165, 0.09]],// front of the left wheel
                    [[-5, 0, 0.04], [5, 0, 0.04], [-0.30, 0, 0.04]],           // caster ball
                    [[-0.10, 0, 10], [-0.10, 0, 0.1], [-0.10, 0, 0.15]],       // top of the chassis
                    [[0.06, 0, 10], [0.06, 0, 0.1], [0.06, 0, 0.15]]           // the front block has no collision shape
                ],
                gripper: [
                    [[0.03, 0.06, 10], [0.03, 0.06, 0.5], [0.03, 0.06, 0.685]],// top of the palm
                    [[0.02, 0, 10], [0.02, 0, 0.5], [0.02, 0, 0.805]],         // top of the rack, which starts 20 mm up
                    [[0, 5, 0.57], [0, -5, 0.57], [0, 0.066, 0.57]],           // outer face of the left knuckle
                    [[0, -5, 0.445], [0, 5, 0.445], [0, -0.067, 0.445]]        // outer face of the right finger
                ],
                pendulums: [
                    [[-0.06, 0, 10], [-0.06, 0, 0.1], [-0.06, 0, 0.845]],      // top of the frame
                    // Front of the middle disc: 0.36 m from the axis, 1 rad off the vertical.
                    [[5, 0.30293, 0.62549], [-5, 0.30293, 0.62549], [0.02, 0.30293, 0.62549]]
                ]
            };
            const report = {};
            let worst = 0;
            for (const model of MODELS) {
                builtIn(model.key);
                const error = kinematicsError();
                check(error.position < 1e-6 && error.orientation < 1e-6, 'Links do not start at their URDF poses.', error);
                const bounds = UrdfBodies.bounds(robot.model, K.forward(robot.description, K.restPositions(robot.description)), false);
                const lift = [0, robot.lift, 0];
                const expected = { min: K.add(K.leftHandedYUp.point(bounds.min), lift),
                    max: K.add(K.leftHandedYUp.point(bounds.max), lift) };
                const meshes = meshBounds();
                check(near(meshes.min, expected.min, 3e-4) && near(meshes.max, expected.max, 3e-4),
                    'Visual meshes are not where the URDF puts them.', [model.key, meshes, expected]);
                // One step puts the new bodies into the collision world.
                advance(TIME_STEP);
                for (const ray of rays[model.key]) {
                    const point = hit(ray[0], ray[1]);
                    check(point, 'A ray missed the collision shapes.', [model.key, ray]);
                    const miss = K.length(K.subtract(point, ray[2]));
                    worst = Math.max(worst, miss);
                    check(miss < 0.001, 'A collision shape is not where the URDF puts it.', [model.key, ray, point]);
                }
                report[model.key] = bounds.max.map(function (value, k) { return Number((value - bounds.min[k]).toFixed(3)); });
            }
            check(near(report.arm, [0.85, 0.85, 3.7], 1e-9) && near(report.cart, [0.44, 0.37, 0.2], 1e-9),
                'Size of a built-in model is not as designed.', report);
            results.push({ test: 'Start poses and shape placement', rays: Object.values(rays).flat().length, largestRayErrorMeters: worst, sizeXYZ: report });
        }

        // Joints turn and slide in the URDF sense. The expected positions of
        // the frame "tip" are hand calculations in the URDF frame. Gravity is
        // off, so that no joint yields under the weight of its link.
        {
            document.getElementById('gravity').click();
            check(scene.getPhysicsEngine().gravity.y === 0, 'The Gravity switch does not turn gravity off.');
            const third = 2 * Math.PI / 3;
            const quarter = Math.PI / 2;
            const turns = [
                ['yaw about +Z', oneJoint('revolute', [0.4, 0, 0], { axis: [0, 0, 1], limit: [-2, 2, 20, 2] }), quarter, [0, 0.4, 0.5]],
                ['pitch about +Y', oneJoint('revolute', [0, 0, 0.4], { axis: [0, 1, 0], limit: [-2, 2, 20, 2] }), quarter, [0.4, 0, 0.5]],
                ['roll about +X', oneJoint('revolute', [0, 0.4, 0], { axis: [1, 0, 0], limit: [-2, 2, 20, 2] }), quarter, [0, 0, 0.9]],
                ['negative angle about +Y', oneJoint('revolute', [0, 0, 0.4], { axis: [0, 1, 0], limit: [-2, 2, 20, 2] }), -quarter, [-0.4, 0, 0.5]],
                ['axis -Y', oneJoint('revolute', [0, 0, 0.4], { axis: [0, -1, 0], limit: [-2, 2, 20, 2] }), quarter, [-0.4, 0, 0.5]],
                ['joint frame turned by rpy', oneJoint('revolute', [0, 0, 0.4],
                    { axis: [1, 0, 0], rpy: [0, 0, quarter], limit: [-2, 2, 20, 2] }), quarter, [0.4, 0, 0.5]],
                ['oblique axis (1, 1, 1)', oneJoint('revolute', [0.3, 0, 0], { axis: [1, 1, 1], limit: [-2.5, 2.5, 20, 2] }), third, [0, 0.3, 0.5]],
                ['slide along +X', oneJoint('prismatic', [0, 0, 0.1], { axis: [1, 0, 0], limit: [-0.5, 0.5, 50, 1] }), 0.25, [0.25, 0, 0.6]],
                ['slide along +Y', oneJoint('prismatic', [0, 0, 0.1], { axis: [0, 1, 0], limit: [-0.5, 0.5, 50, 1] }), 0.25, [0, 0.25, 0.6]],
                ['slide along +Z', oneJoint('prismatic', [0, 0, 0.1], { axis: [0, 0, 1], limit: [-0.5, 0.5, 50, 1] }), 0.25, [0, 0, 0.85]],
                ['slide along -Z', oneJoint('prismatic', [0, 0, 0.1], { axis: [0, 0, -1], limit: [-0.5, 0.5, 50, 1] }), 0.25, [0, 0, 0.35]],
                ['slide in a turned frame', oneJoint('prismatic', [0, 0, 0.1],
                    { axis: [1, 0, 0], rpy: [0, -quarter, 0], limit: [-0.5, 0.5, 50, 1] }), 0.25, [-0.1, 0, 0.75]]
            ];
            let worst = 0;
            for (const entry of turns) {
                load(entry[1]);
                joint('j').target = entry[2];
                advance(4);
                const tip = linkPoint('tip');
                const miss = K.length(K.subtract(tip, entry[3]));
                worst = Math.max(worst, miss);
                check(miss < 0.001 && Math.abs(joint('j').position - entry[2]) < 0.001 && robot.error.position < 0.0005,
                    'Joint did not move in the URDF sense: ' + entry[0], [tip, entry[3], joint('j').position]);
            }
            document.getElementById('gravity').click();
            results.push({ test: 'Sense of rotation and sliding', cases: turns.length, largestErrorMeters: worst });
        }

        // The range of a joint: the command stays inside it, and Havok stops
        // a joint without a motor at it.
        {
            const report = {};
            load(oneJoint('revolute', [0.4, 0, 0], { axis: [0, 0, 1], limit: [-0.5, 1.2, 20, 2] }));
            joint('j').target = 10;
            advance(3);
            report.commandHigh = joint('j').position;
            joint('j').target = -10;
            advance(3);
            report.commandLow = joint('j').position;
            check(Math.abs(report.commandHigh - 1.2) < 0.003 && Math.abs(report.commandLow + 0.5) < 0.003,
                'Joint command left the range.', report);
            // A horizontal bar without a motor falls about +Y to its upper
            // limit, and about -Y to its lower limit.
            const bar = function (axis) {
                return robotXml(post(1).concat([
                    jointXml('j', 'revolute', 'post', 'bar', { xyz: [0, 0, 1], axis: axis, limit: [-0.35, 1.05, 0, 0] }),
                    boxLink('bar', 1, [0.4, 0.05, 0.05], [0.2, 0, 0])]));
            };
            load(bar([0, 1, 0]));
            check(joint('j').passive && !document.getElementById('joint-0-target'), 'A joint without effort has a motor.');
            advance(5);
            report.fallsToUpper = joint('j').position;
            load(bar([0, -1, 0]));
            advance(5);
            report.fallsToLower = joint('j').position;
            check(Math.abs(report.fallsToUpper - 1.05) < 0.01 && Math.abs(report.fallsToLower + 0.35) < 0.01,
                'Havok did not stop a free joint at its limit.', report);
            const slider = function (axis) {
                return robotXml(post(1).concat([
                    jointXml('j', 'prismatic', 'post', 'block', { xyz: [0.2, 0, 0.6], axis: axis, limit: [-0.3, 0.1, 0, 0] }),
                    boxLink('block', 1, [0.1, 0.1, 0.1], [0, 0, 0])]));
            };
            load(slider([0, 0, 1]));
            advance(4);
            report.slidesToLower = joint('j').position;
            load(slider([0, 0, -1]));
            advance(4);
            report.slidesToUpper = joint('j').position;
            check(Math.abs(report.slidesToLower + 0.3) < 0.002 && Math.abs(report.slidesToUpper - 0.1) < 0.002,
                'Havok did not stop a free prismatic joint at its limit.', report);
            // A range of more than one turn is kept by the command alone.
            load(oneJoint('revolute', [0.4, 0, 0], { axis: [0, 0, 1], limit: [-4.7124, 4.7124, 20, 3] }));
            check(!joint('j').engineLimit && messages('warning').length === 1, 'A wide range did not raise a warning.');
            joint('j').target = 7;
            advance(4);
            report.wideRange = joint('j').position;
            check(Math.abs(report.wideRange - 4.7124) < 0.003, 'A wide range was not kept by the command.', report);
            results.push({ test: 'Joint ranges', result: report });
        }

        // Effort and velocity of <limit>.
        {
            const report = {};
            const bar = function (effort, damping) {
                return robotXml(post(1).concat([
                    jointXml('j', 'revolute', 'post', 'bar', { xyz: [0, 0, 1], axis: [0, 1, 0], limit: [-1.4, 1.4, effort, 1] })
                        .replace('</joint>', '<dynamics damping="' + (damping || 0) + '"/></joint>'),
                    boxLink('bar', 1, [0.6, 0.05, 0.05], [0.3, 0, 0])]));
            };
            // Gravity loads the joint with 1 kg x 9.81 x 0.3 m = 2.943 N m at 0.
            load(bar(6));
            advance(4);
            report.holdsWith6Nm = joint('j').position;
            // 2 N m carry the bar where 2.943 cos(angle) = 2: at 0.823 rad.
            // Its damping lets it come to rest there.
            load(bar(2, 1));
            advance(12);
            report.sagsWith2Nm = joint('j').position;
            report.speedThere = joint('j').velocity;
            check(Math.abs(report.holdsWith6Nm) < 0.005 && Math.abs(report.speedThere) < 0.001 &&
                Math.abs(report.sagsWith2Nm - Math.acos(2 / 2.943)) < 0.03,
                'Effort of a revolute joint is not the motor torque.', report);
            const block = function (effort) {
                return robotXml(post(1).concat([
                    jointXml('j', 'prismatic', 'post', 'block', { xyz: [0.2, 0, 0.6], axis: [0, 0, 1], limit: [-0.3, 0.3, effort, 1] }),
                    boxLink('block', 2, [0.1, 0.1, 0.1], [0, 0, 0])]));
            };
            // The block weighs 19.62 N.
            load(block(30));
            advance(3);
            report.holdsWith30N = joint('j').position;
            load(block(15));
            advance(3);
            report.dropsWith15N = joint('j').position;
            check(Math.abs(report.holdsWith30N) < 0.001 && Math.abs(report.dropsWith15N + 0.3) < 0.002,
                'Effort of a prismatic joint is not the motor force.', report);
            // A move of 1.2 rad at 1 rad/s takes more than 1.2 s. The speed of
            // a Havok motor jitters by a few percent from tick to tick, so
            // the speed is taken over 0.1 s.
            load(oneJoint('revolute', [0.4, 0, 0], { axis: [0, 0, 1], limit: [-2, 2, 20, 1] }));
            joint('j').target = 1.2;
            const span = Math.round(0.1 / TIME_STEP);
            const track = [0];
            let fastest = 0;
            let arrival = null;
            advance(4, function (tick) {
                track.push(joint('j').position);
                if (track.length > span) {
                    fastest = Math.max(fastest, (track[track.length - 1] - track[track.length - 1 - span]) / 0.1);
                }
                if (arrival === null && Math.abs(joint('j').position - 1.2) < 0.01) {
                    arrival = (tick + 1) * TIME_STEP;
                }
            });
            report.fastest = fastest;
            report.arrival = arrival;
            check(fastest > 0.98 && fastest < 1.01 && arrival > 1.2 && arrival < 2.5,
                'Velocity of <limit> is not the speed limit of the joint.', report);
            results.push({ test: 'Effort and velocity limits', result: report });
        }

        // Continuous joints and a free root link: the cart.
        {
            const report = {};
            const heading = function () {
                const forward = rotate(BABYLON.Axis.X, robot.bodies[0].node.rotationQuaternion);
                // URDF Y is Babylon Z: a positive yaw turns X toward +Y.
                return Math.atan2(forward.z, forward.x);
            };
            builtIn('cart');
            advance(2);
            const rest = linkPoint('base_link');
            report.restHeight = rest[2];
            report.restDrift = Math.hypot(rest[0], rest[1]);
            check(!robot.fixed && Math.abs(rest[2]) < 0.001 && report.restDrift < 0.001 && Math.abs(heading()) < 0.002,
                'The cart does not rest on the floor.', report);
            joint('left_wheel_joint').target = 4;
            joint('right_wheel_joint').target = 4;
            advance(5);
            const straight = linkPoint('base_link');
            // 4 rad/s on 0.09 m wheels is 0.36 m/s; the speed ramps up in 0.1 s.
            report.straight = straight;
            report.wheelAngle = joint('left_wheel_joint').position;
            check(Math.abs(straight[0] - 0.36 * 4.95) < 0.04 && Math.abs(straight[1]) < 0.02 && Math.abs(heading()) < 0.02 &&
                Math.abs(report.wheelAngle - 4 * 4.95) < 0.2 && Math.abs(joint('left_wheel_joint').velocity - 4) < 0.1,
                'The cart does not roll forward on its wheels.', report);
            // Right wheel faster: the cart turns to the left, a positive yaw.
            builtIn('cart');
            advance(1);
            joint('left_wheel_joint').target = 2;
            joint('right_wheel_joint').target = 4;
            let previous = heading();
            let yaw = 0;
            advance(3, function () {
                const now = heading();
                yaw += Math.atan2(Math.sin(now - previous), Math.cos(now - previous));
                previous = now;
            });
            // Yaw rate = (4 - 2) rad/s x 0.09 m / 0.33 m track = 0.545 rad/s.
            // The wheels are 0.04 m wide and scrub in a turn, which costs
            // about 6%.
            report.yaw = yaw;
            report.left = linkPoint('base_link')[1];
            check(yaw > 0.545 * 2.95 * 0.9 && yaw < 0.545 * 2.95 * 1.02 && report.left > 0.3,
                'The cart does not turn as a differential drive.', report);
            // With the root link fixed, the wheels turn and the cart stays.
            const fix = document.getElementById('fix-root');
            check(!fix.disabled && !fix.checked, 'The root link of the cart cannot be fixed.');
            fix.click();
            check(robot.fixed && fix.checked && document.getElementById('root-state').textContent.includes('fixed'),
                'Fix Root Link did not rebuild the robot.');
            joint('left_wheel_joint').target = 4;
            joint('right_wheel_joint').target = -4;
            advance(2);
            report.fixedMove = K.length(linkPoint('base_link'));
            check(report.fixedMove === 0, 'A fixed root link moved.', report);
            results.push({ test: 'Continuous joints and a free root link', result: report });
        }

        // <dynamics> and <mimic>, with the checks that all stacks share. Havok
        // itself takes about 1.3% from every swing of a pendulum.
        results.push(...runJointTests({
            TIME_STEP: TIME_STEP, GRAVITY: GRAVITY, DEG: DEG, MODELS: MODELS,
            get robot() { return robot; },
            updateReadouts: updateReadouts, kinematicsError: kinematicsError,
            load: load, builtIn: builtIn, advance: advance
        }, { freeLossPerSwing: 0.02, follow: 0.002 }, check));

        // Links of a robot pass through each other; the floor stops them.
        {
            const report = {};
            const twoBars = function (height) {
                return robotXml(post(height).concat([
                    jointXml('j1', 'revolute', 'post', 'bar1', { xyz: [0, 0, height], axis: [0, 1, 0], limit: [-1.5, 1.5, 40, 2] }),
                    boxLink('bar1', 0.5, [0.5, 0.06, 0.06], [0.25, 0, 0]),
                    jointXml('j2', 'revolute', 'bar1', 'bar2', { xyz: [0.5, 0, 0], axis: [0, 1, 0], limit: [-3.1, 3.1, 20, 2] }),
                    boxLink('bar2', 0.3, [0.5, 0.06, 0.06], [0.25, 0, 0])]));
            };
            // Folded back, the second bar lies inside the first and ends in the post.
            load(twoBars(1));
            joint('j2').target = 3.1;
            advance(4);
            report.folded = joint('j2').position;
            check(Math.abs(report.folded - 3.1) < 0.01, 'Links of the robot collided with each other.', report);
            // On a low post the first bar comes down on the floor before its target.
            load(twoBars(0.3));
            joint('j1').target = 1.2;
            advance(4);
            report.stoppedAt = joint('j1').position;
            // Lowest corner of the second bar: its far end, 0.03 m below its axis.
            const bar = robot.bodies[2].node;
            report.lowest = Math.min(...[[0.5, 0.03, -0.03], [0.5, -0.03, -0.03], [0, 0.03, -0.03]].map(function (corner) {
                return bar.position.y + rotate(new BABYLON.Vector3(corner[0], corner[2], corner[1]), bar.rotationQuaternion).y;
            }));
            check(robot.bodies[2].body.name === 'bar2' && report.stoppedAt > 0.2 && report.stoppedAt < 0.9 &&
                report.lowest > -0.005 && report.lowest < 0.01, 'The floor did not stop the robot.', report);
            // A link without a collision element still moves.
            load(robotXml(post(0.5).concat([
                jointXml('j', 'revolute', 'post', 'ghost', { xyz: [0, 0, 0.5], axis: [0, 0, 1], limit: [-2, 2, 5, 2] }),
                '<link name="ghost"><inertial><mass value="1"/><inertia ixx="0.01" iyy="0.01" izz="0.01"/></inertial></link>'])));
            setPhysicsShapes(true);
            joint('j').target = 1;
            advance(2);
            setPhysicsShapes(false);
            report.withoutShape = joint('j').position;
            check(Math.abs(report.withoutShape - 1) < 0.005, 'A link without a shape did not move.', report);
            results.push({ test: 'Collisions', result: report });
        }

        // Editing: a text is loaded by the Load button, a wrong text leaves the robot alone.
        {
            const editor = document.getElementById('urdf');
            const select = document.getElementById('model');
            const type = function (text) {
                editor.value = text;
                editor.dispatchEvent(new Event('input', { bubbles: true }));
            };
            builtIn('arm');
            const before = robot;
            const longer = MODELS[0].text.replace('<origin xyz="0 0 1.2" rpy="0 0 0"/>', '<origin xyz="0 0 1.5" rpy="0 0 0"/>');
            check(longer !== MODELS[0].text, 'Test edit did not change the text.');
            type(longer);
            check(select.value === 'custom' && robot === before &&
                document.getElementById('source-status').textContent.includes('Edited'),
                'Typing did not mark the text as edited.');
            document.getElementById('load').click();
            check(robot !== before && source.key === 'custom' && Math.abs(linkPoint('tool0')[2] - 4.0) < 1e-6 &&
                messages('ok').length === 1, 'Load did not build the edited robot.', linkPoint('tool0'));
            const edited = robot;
            const state = counts();
            // Two mistakes: a missing limit and an unknown link.
            type(longer.replace('<child link="forearm"/>', '<child link="fore_arm"/>')
                .replace(/<limit lower="-2.61799"[^>]*>/, ''));
            document.getElementById('load').click();
            const errors = messages('error');
            check(robot === edited && errors.length === 2 &&
                errors[0].includes('Line 44: joint "shoulder_pan": a revolute joint needs <limit') &&
                errors[1].includes('Line 94: joint "elbow": the child link "fore_arm" is not defined') &&
                document.getElementById('source-status').textContent.includes('Not loaded: 2 errors') &&
                JSON.stringify(counts()) === JSON.stringify(state),
                'A wrong text was not rejected with its errors.', errors);
            // An error with a line selects that line in the editor.
            document.querySelector('#messages li.error button').click();
            const selected = editor.value.slice(editor.selectionStart, editor.selectionEnd);
            check(selected.trim() === '<joint name="shoulder_pan" type="revolute">', 'An error did not select its line.', selected);
            // Names from the text are shown as text.
            load(robotXml(['<link name="world"/>', boxLink('<img src=x>', 1, [0.1, 0.1, 0.1], [0, 0, 0.2]),
                jointXml('<b>j</b>', 'revolute', 'world', '<img src=x>', { axis: [0, 0, 1], limit: [-1, 1, 5, 1] })]
                .map(function (part) { return part.replace(/name="(<[^"]*)"/g, function (all, name) {
                    return 'name="' + name.replace(/</g, '&lt;').replace(/>/g, '&gt;') + '"';
                }).replace(/link="(<[^"]*)"/g, function (all, name) {
                    return 'link="' + name.replace(/</g, '&lt;').replace(/>/g, '&gt;') + '"';
                }); })));
            check(!document.querySelector('aside img, aside b, #source img') &&
                document.querySelector('#joints h3').textContent.includes('<b>j</b>'),
                'A name from the URDF was inserted as HTML.');
            // The custom text survives a model change and Reset.
            type(longer);
            select.value = 'scara';
            select.dispatchEvent(new Event('change', { bubbles: true }));
            check(source.key === 'scara' && editor.value === MODELS[1].text && robot.description.name === 'scara',
                'Choosing a built-in model did not load it.');
            resetSimulation();
            check(autoDemo && source.key === 'arm' && editor.readOnly && select.disabled &&
                select.querySelector('option[value="custom"]') && customText === longer,
                'Reset lost the custom text.');
            setDemo(false);
            select.value = 'custom';
            select.dispatchEvent(new Event('change', { bubbles: true }));
            check(source.key === 'custom' && editor.value === longer && Math.abs(linkPoint('tool0')[2] - 4.0) < 1e-6,
                'The custom text could not be loaded again.');
            results.push({ test: 'Editing and error reports', passed: true });
        }

        // Syntax colours of the editor.
        {
            const kinds = function (text) {
                return XmlHighlight.tokens(text).map(function (token) { return token[0] + ':' + token[1]; }).join('|');
            };
            check(kinds('<a b="1" c=\'2\'/>') === 'punctuation:<|tag:a|text: |attribute:b|punctuation:=|value:"1"|' +
                'text: |attribute:c|punctuation:=|value:\'2\'|punctuation:/|punctuation:>' &&
                kinds('<!-- <x/> --><?xml version="1.0"?></a>t') ===
                'comment:<!-- <x/> -->|meta:<?xml version="1.0"?>|punctuation:</|tag:a|punctuation:>|text:t',
                'XML text was split into wrong pieces.', kinds('<a b="1" c=\'2\'/>'));
            // While a text is typed, an open value ends before the next tag
            // and an open comment runs to the end.
            check(kinds('<a b="1<c/>') === 'punctuation:<|tag:a|text: |attribute:b|punctuation:=|value:"1|' +
                'punctuation:<|tag:c|punctuation:/|punctuation:>' &&
                kinds('<a><!-- x') === 'punctuation:<|tag:a|punctuation:>|comment:<!-- x',
                'Unfinished XML text was split into wrong pieces.', kinds('<a b="1<c/>'));
            const samples = MODELS.map(function (model) { return model.text; }).concat(
                ['', '<', '<<', '</', '<a b=', '<a b=\'', 'a & b <![CDATA[ <x> ]]> c', '<!DOCTYPE robot>\n<r/>', '<a\tb = "1"\n/>']);
            for (const text of samples) {
                check(XmlHighlight.tokens(text).map(function (token) { return token[1]; }).join('') === text,
                    'The pieces of a text do not give the text again.', text.slice(0, 40));
            }
            const editor = document.getElementById('urdf');
            const code = document.querySelector('#urdf-colors code');
            const type = function (text) {
                editor.value = text;
                editor.dispatchEvent(new Event('input', { bubbles: true }));
            };
            const color = function (kind) { return getComputedStyle(code.querySelector('.xml-' + kind)).color; };
            builtIn('scara');
            const colors = ['tag', 'attribute', 'value', 'comment', 'punctuation'].map(color);
            check(code.textContent === editor.value && code.querySelectorAll('.xml-tag').length > 100 &&
                !code.querySelector(':not(span)') && new Set(colors).size === 5 &&
                getComputedStyle(editor).color === 'rgba(0, 0, 0, 0)' &&
                !document.getElementById('editor').classList.contains('plain'),
                'The editor does not show the text in syntax colours.', colors);
            // The coloured copy lies exactly under the text: same font, same
            // padding, and it follows the scrolling.
            const metrics = function (element) {
                const style = getComputedStyle(element);
                return [style.fontFamily, style.fontSize, style.lineHeight, style.paddingLeft, style.paddingTop,
                    style.tabSize, style.letterSpacing, style.whiteSpace].join();
            };
            editor.scrollTop = 300;
            editor.scrollLeft = 20;
            scrollEditor();
            check(metrics(editor) === metrics(document.getElementById('urdf-colors')) && editor.scrollTop === 300 &&
                code.style.transform === 'translate(' + (-editor.scrollLeft) + 'px, -300px)',
                'The coloured text is not aligned with the editor.', [metrics(editor), code.style.transform]);
            // Text from the editor is never inserted as HTML.
            const saved = customText;
            type('<robot name="x"><img src=x onerror="alert(1)"><script>alert(2)</' + 'script> &amp; </robot>');
            check(code.textContent === editor.value && !code.querySelector(':not(span)'),
                'Text of the editor was inserted as HTML.');
            // A very long text is shown plain.
            type('<a/>'.repeat(HIGHLIGHT_LIMIT / 4 + 1));
            check(document.getElementById('editor').classList.contains('plain') && code.textContent === '' &&
                getComputedStyle(editor).color !== 'rgba(0, 0, 0, 0)', 'A very long text was coloured.');
            customText = saved;
            builtIn('arm');
            check(!document.getElementById('editor').classList.contains('plain') && code.textContent === MODELS[0].text,
                'The colours did not come back with a short text.');
            results.push({ test: 'Syntax colours', colors: colors });
        }

        // The SCARA arm writes with its pen.
        {
            const report = {};
            const scara = UrdfParser.parse(MODELS[1].text).robot;
            // Letters as pen strokes.
            const letters = ScaraWriting.strokes('hello', 0.2);
            let thrown = false;
            try {
                ScaraWriting.strokes('help', 0.2);
            } catch (error) {
                thrown = error.message.includes('"p"');
            }
            const points = [].concat(...letters.strokes);
            // Width: 0.46 + 0.50 + 0 + 0 + 0.50 for the letters and four gaps of
            // 0.22, in units of the letter height of 0.2 m.
            check(letters.strokes.length === 5 && Math.abs(letters.width - 0.468) < 1e-9 && thrown &&
                Math.abs(Math.min(...points.map(function (point) { return point[0]; })) + 0.234) < 1e-9 &&
                Math.abs(Math.max(...points.map(function (point) { return point[0]; })) - 0.234) < 1e-4 &&
                Math.abs(Math.min(...points.map(function (point) { return point[1]; })) + 0.1) < 1e-9 &&
                Math.abs(Math.max(...points.map(function (point) { return point[1]; })) - 0.1) < 1e-9 &&
                // The pen stops at the foot of the "h" and at the end of the bar of the "e".
                letters.strokes.map(function (stroke) { return ScaraWriting.runs(stroke, WRITING.corner).length; }).join() === '2,2,1,1,1',
                'The pen strokes of the text are wrong.', letters.width);
            // Arm lengths and heights from the URDF, and the inverse kinematics.
            const arm = ScaraWriting.geometry(scara);
            check(Math.abs(arm.upper - 0.42) < 1e-12 && Math.abs(arm.fore - 0.33) < 1e-12 &&
                Math.abs(arm.tipHeight - 0.565) < 1e-12 && Math.abs(arm.paperHeight - 0.452) < 1e-12 &&
                near(arm.paperCenter, [0.5, 0], 1e-12) && near(arm.paperSize, [0.28, 0.6], 0),
                'The geometry of the SCARA arm was read wrong.', arm);
            let roundTrip = 0;
            for (const elbow of [1, -1]) {
                for (const point of [[0.4, -0.25], [0.6, 0.25], [0.5, 0], [0.31, 0.27]]) {
                    const angles = ScaraWriting.inverse(arm, point[0], point[1], elbow);
                    const back = ScaraWriting.forward(arm, angles.shoulder, angles.elbow);
                    roundTrip = Math.max(roundTrip, Math.hypot(back[0] - point[0], back[1] - point[1]));
                    check(Math.sign(angles.elbow) === elbow, 'The elbow bends to the wrong side.');
                    // The same angles in the kinematics of the URDF.
                    const tip = K.forward(scara, { shoulder: angles.shoulder, elbow: angles.elbow }).pen_tip.position;
                    roundTrip = Math.max(roundTrip, Math.hypot(tip[0] - point[0], tip[1] - point[1]));
                }
            }
            check(roundTrip < 1e-12, 'Inverse kinematics of the SCARA arm is wrong.', roundTrip);
            // The planned motion: inside the joint ranges and speed limits, at
            // the drawing speed on the paper, and without a jump.
            const program = ScaraWriting.program(scara, 'hello', WRITING);
            const share = { shoulder: 0, elbow: 0, stroke: 0, tool_rotation: 0 };
            let fastestLine = 0;
            let jump = 0;
            let before = program.joints(0);
            let beforeTip = program.tip(WRITING.approach);
            for (let tick = 1; tick * TIME_STEP <= program.duration + 1; tick++) {
                const time = tick * TIME_STEP;
                const now = program.joints(time);
                for (const name of Object.keys(share)) {
                    const limit = scara.jointByName[name].limit;
                    check(now[name] >= limit.lower && now[name] <= limit.upper, 'The writing leaves a joint range.', [name, now[name]]);
                    share[name] = Math.max(share[name], Math.abs(now[name] - before[name]) / TIME_STEP / limit.velocity);
                }
                if (time > WRITING.approach) {
                    const tip = program.tip(time);
                    const step = Math.hypot(tip.x - beforeTip.x, tip.y - beforeTip.y);
                    jump = Math.max(jump, step);
                    if (tip.drawing && beforeTip.drawing) {
                        fastestLine = Math.max(fastestLine, step / TIME_STEP);
                        check(tip.height === -WRITING.press, 'The pen is not on the paper while it draws.');
                    }
                    beforeTip = tip;
                }
                before = now;
            }
            report.duration = program.duration;
            report.largestShareOfSpeedLimit = Math.max(...Object.keys(share).map(function (name) { return share[name]; }));
            check(report.largestShareOfSpeedLimit < 0.6 && Math.abs(fastestLine - WRITING.speed) < 1e-6 &&
                jump < WRITING.travelSpeed * TIME_STEP * 1.001 && program.strokes.length === 5 &&
                MODELS[1].seconds === Math.ceil(program.duration + WRITING_HOLD_SECONDS),
                'The planned writing motion is not as intended.', [share, fastestLine, jump]);

            // In Havok: the stage of the SCARA arm in the Auto Demo.
            const distance = function (point, a, b) {
                const dx = b[0] - a[0];
                const dy = b[1] - a[1];
                const size = dx * dx + dy * dy;
                const part = size ? clamp(((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / size, 0, 1) : 0;
                return Math.hypot(point[0] - a[0] - part * dx, point[1] - a[1] - part * dy);
            };
            resetSimulation();
            setPhysicsShapes(false);
            demoIndex = 1;
            demoTicks = 0;
            showModel('scara');
            check(robot.ink && robot.ink.strokes.length === 0 && scene.getMeshByName('ink'), 'The robot has no ink.');
            let travelLow = Infinity;
            let lowest = Infinity;
            let highest = -Infinity;
            let tracking = 0;
            advance(MODELS[1].seconds - 0.1, function (tick) {
                const time = tick * TIME_STEP;
                if (time <= WRITING.approach) {
                    return;
                }
                const tip = robot.program.tip(time);
                const pen = linkPoint('pen_tip');
                if (tip.drawing) {
                    lowest = Math.min(lowest, robot.ink.height);
                    highest = Math.max(highest, robot.ink.height);
                    tracking = Math.max(tracking, Math.hypot(pen[0] - tip.x, pen[1] - tip.y));
                } else if (tip.height === WRITING.lift) {
                    travelLow = Math.min(travelLow, robot.ink.height);
                }
            });
            const ink = robot.ink;
            const ideal = robot.program.strokes.map(function (stroke) {
                return stroke.map(function (point) { return [point[0] - arm.paperCenter[0], point[1] - arm.paperCenter[1]]; });
            });
            // Every point of the ink lies on a planned stroke ...
            let off = 0;
            ink.strokes.forEach(function (stroke, index) {
                for (const point of stroke) {
                    let best = Infinity;
                    for (let k = 1; k < ideal[index].length; k++) {
                        best = Math.min(best, distance(point, ideal[index][k - 1], ideal[index][k]));
                    }
                    off = Math.max(off, best);
                }
            });
            // ... and every planned stroke is covered with ink.
            let gap = 0;
            ideal.forEach(function (stroke, index) {
                for (const point of stroke) {
                    let best = Infinity;
                    for (let k = 1; k < ink.strokes[index].length; k++) {
                        best = Math.min(best, distance(point, ink.strokes[index][k - 1], ink.strokes[index][k]));
                    }
                    gap = Math.max(gap, best);
                }
            });
            report.inkOffPlannedLineMeters = off;
            report.plannedLineWithoutInkMeters = gap;
            report.penOffCommandMeters = tracking;
            report.tipWhileDrawingMeters = [lowest, highest];
            report.tipWhileTravellingMeters = travelLow;
            check(ink.strokes.length === 5 && !ink.down && off < 0.002 && gap < 0.002 && tracking < 0.002 &&
                highest < INK_TOUCH && lowest > -0.004 && travelLow > 0.02 && source.key === 'scara',
                'The arm did not write the text as planned.', report);
            // The texture shows the ink: blue where a line is, clear beside it.
            updateReadouts();
            const pixel = function (point) {
                const x = Math.round((point[0] / ink.size[0] + 0.5) * ink.size[0] * ink.scale);
                const y = Math.round((0.5 - point[1] / ink.size[1]) * ink.size[1] * ink.scale);
                return Array.from(ink.context.getImageData(x, y, 1, 1).data);
            };
            const onLine = pixel(ink.strokes[2][200]);
            const offLine = pixel([ink.strokes[2][200][0], ink.strokes[2][200][1] + 0.02]);
            check(ink.drawn[0] === 4 && ink.drawn[1] === ink.strokes[4].length &&
                near(onLine, [29, 63, 143, 255], 1) && offLine[3] === 0,
                'The ink was not drawn on the texture.', [onLine, offLine, ink.drawn]);

            // By hand: the pen draws wherever the sliders take it.
            setDemo(false);
            showModel('scara');
            const set = function (name, value) {
                const index = robot.joints.findIndex(function (entry) { return entry.name === name; });
                const slider = document.getElementById('joint-' + index + '-target');
                slider.value = value;
                slider.dispatchEvent(new Event('input', { bubbles: true }));
            };
            set('elbow', -75);
            set('shoulder', 10);
            advance(2.5);
            check(robot.ink.strokes.length === 0, 'The lifted pen drew a line.');
            set('stroke', 0.113);
            advance(1.5);
            set('shoulder', 40);
            advance(3);
            const drawn = robot.ink.strokes;
            // With a fixed elbow of -75 deg, the pen moves on a circle around
            // the shoulder with the radius sqrt(0.42^2 + 0.33^2 + 2 x 0.42 x 0.33 x cos 75 deg) = 0.5975 m.
            const radii = drawn.length === 1 ? drawn[0].map(function (point) {
                return Math.hypot(point[0] + arm.paperCenter[0], point[1] + arm.paperCenter[1]);
            }) : [];
            const sweep = drawn.length === 1 ? Math.atan2(drawn[0][drawn[0].length - 1][1], drawn[0][drawn[0].length - 1][0] + arm.paperCenter[0]) -
                Math.atan2(drawn[0][0][1], drawn[0][0][0] + arm.paperCenter[0]) : 0;
            report.byHand = { points: radii.length, radius: [Math.min(...radii), Math.max(...radii)], sweepDeg: sweep / DEG };
            check(drawn.length === 1 && robot.ink.down && Math.abs(sweep - 30 * DEG) < 0.5 * DEG &&
                Math.abs(Math.min(...radii) - 0.5975) < 0.0015 && Math.abs(Math.max(...radii) - 0.5975) < 0.0015,
                'The pen did not draw the arc of the shoulder joint.', report.byHand);
            set('stroke', 0.08);
            advance(1.5);
            check(!robot.ink.down, 'The lifted pen still draws.');
            // A robot without a pen has no ink.
            builtIn('arm');
            check(robot.ink === null && !scene.getMeshByName('ink'), 'A robot without a pen has ink.');
            results.push({ test: 'Writing with the SCARA arm', result: report });
        }

        // Changing models leaves nothing behind.
        {
            const first = {};
            for (let round = 0; round < 8; round++) {
                for (const model of MODELS) {
                    builtIn(model.key);
                    setPhysicsShapes(true);
                    advance(0.25);
                    const now = JSON.stringify(counts().concat(physicsViewer._numBodies));
                    first[model.key] = first[model.key] || now;
                    check(first[model.key] === now, 'Changing models leaked objects.', [model.key, round, first[model.key], now]);
                }
            }
            results.push({ test: 'Model changes', changes: 8 * MODELS.length, countsOfTheArm: JSON.parse(first.arm) });
        }

        // One loop of the Auto Demo.
        function demoLoop(seconds, watch) {
            advance(seconds, function (tick) {
                if (watch.last !== source.key) {
                    watch.changes = (watch.changes || 0) + (watch.last ? 1 : 0);
                    watch.last = source.key;
                }
                const stage = watch[source.key] = watch[source.key] ||
                    { position: 0, orientation: 0, lag: 0, slide: 0, speed: 0, far: 0, low: Infinity, inkStrokes: 0 };
                stage.inkStrokes = robot.ink ? robot.ink.strokes.length : 0;
                for (const entry of robot.joints) {
                    if (entry.passive) {
                        continue;
                    }
                    const lag = Math.abs(entry.command - entry.position);
                    if (entry.type === 'continuous') {
                        stage.speed = Math.max(stage.speed, Math.abs(entry.commandRate - entry.velocity));
                    } else if (entry.type === 'prismatic') {
                        stage.slide = Math.max(stage.slide, lag);
                    } else {
                        stage.lag = Math.max(stage.lag, lag);
                    }
                    check(entry.passive || Math.abs(entry.velocity) < entry.speed * 1.05, 'A joint moved faster than its limit.',
                        [source.key, entry.name, entry.velocity]);
                }
                if (tick % 8 === 0) {
                    const error = kinematicsError();
                    check(Number.isFinite(error.position), 'Non-finite body state.');
                    stage.position = Math.max(stage.position, error.position);
                    stage.orientation = Math.max(stage.orientation, error.orientation);
                    const root = robot.bodies[0].node.position;
                    stage.far = Math.max(stage.far, Math.hypot(root.x, root.z));
                    // Height of the lowest frame of a link that a joint moves.
                    for (const entry of robot.links) {
                        if (entry.record !== robot.bodies[0]) {
                            stage.low = Math.min(stage.low, entry.position.y);
                        }
                    }
                }
            });
        }
        const loopSeconds = MODELS.reduce(function (sum, model) { return sum + model.seconds; }, 0);
        {
            resetSimulation();
            setPhysicsShapes(false);
            check(autoDemo && source.key === 'arm' && document.getElementById('urdf').value === MODELS[0].text,
                'Auto Demo does not start with the arm.');
            const watch = {};
            const order = [];
            advance(0);
            demoLoop(loopSeconds, watch);
            for (const key of ['arm', 'scara', 'cart', 'gripper', 'pendulums']) {
                if (watch[key]) {
                    order.push(key);
                }
            }
            check(order.join() === 'arm,scara,cart,gripper,pendulums' && watch.changes === 4 && source.key === 'pendulums' && demoIndex === 4,
                'Auto Demo did not show the five models in turn.', order);
            advance(TIME_STEP * 2);
            check(source.key === 'arm' && demoIndex === 0 && document.getElementById('model').value === 'arm',
                'Auto Demo did not start its next loop.');
            // Havok joints yield a little under load; the arm is 3.7 m long.
            check(watch.arm.position < 0.02 && watch.arm.orientation < 0.015 && watch.arm.lag < 0.01 &&
                watch.scara.position < 0.006 && watch.scara.lag < 0.02 && watch.scara.slide < 0.001 &&
                watch.scara.inkStrokes === 5 &&
                watch.cart.position < 0.001 && watch.cart.speed < 1 && watch.cart.far < 1.3 &&
                watch.gripper.position < 0.0005 && watch.gripper.lag < 0.005 && watch.gripper.slide < 0.0005 &&
                watch.pendulums.position < 0.0005 && watch.gripper.low > 0.35 && watch.pendulums.low > 0.8 &&
                watch.arm.low > 0.29 && watch.scara.low > 0.445 && watch.cart.low > 0.085,
                'Auto Demo did not run as intended.', watch);
            results.push({ test: 'Auto Demo loop', seconds: loopSeconds, result: watch });
        }

        // The result does not depend on the render frame rate.
        {
            const runs = [];
            for (const fps of [30, 60, 144]) {
                resetSimulation();
                setPhysicsShapes(false);
                // 45 s: the SCARA arm has written its text. 52 s: the cart drives.
                for (let frame = 0; frame < fps * 45; frame++) {
                    scene._advancePhysicsEngineStep(1000 / fps);
                }
                const strokes = robot.ink.strokes;
                const written = [strokes.length, demoIndex].concat(strokes[strokes.length - 1][strokes[strokes.length - 1].length - 1]);
                for (let frame = 0; frame < fps * 7; frame++) {
                    scene._advancePhysicsEngineStep(1000 / fps);
                }
                const root = robot.bodies[0].node.position;
                runs.push(written.concat([physicsTicks, demoIndex, root.x, root.y, root.z],
                    robot.joints.map(function (entry) { return entry.position; })));
            }
            const frameError = Math.max(...runs.map(function (run) {
                return run.length === runs[0].length ? Math.max(...run.map(function (value, index) {
                    return Math.abs(value - runs[0][index]);
                })) : Infinity;
            }));
            check(frameError < 1e-6 && runs[0][0] === 5 && runs[0][1] === 1 && runs[0][5] === 2,
                'Physics depends on the render frame rate.', runs);
            results.push({ test: '30 / 60 / 144 FPS', maxDifference: frameError });
        }

        // Pause, single step and resume.
        {
            resetSimulation();
            advance(1);
            document.getElementById('pause').click();
            const before = physicsTicks;
            const angle = joint('shoulder_pan').position;
            scene.render();
            check(paused && physicsTicks === before, 'Paused physics advanced.');
            document.getElementById('step').click();
            check(paused && physicsTicks === before + 1 && joint('shoulder_pan').position !== angle,
                'Step did not advance one tick.');
            document.getElementById('pause').click();
            check(!paused && scene.physicsEnabled, 'Resume did not restore physics.');
            results.push({ test: 'Pause, step and resume', passed: true });
        }

        // Ten simulated minutes of Auto Demo.
        {
            resetSimulation();
            setPhysicsShapes(false);
            const start = JSON.stringify(counts());
            const watch = {};
            demoLoop(600, watch);
            const loops = Math.floor(600 / loopSeconds);
            check(watch.arm.position < 0.02 && watch.scara.position < 0.006 && watch.cart.position < 0.001 &&
                watch.arm.lag < 0.01 && watch.cart.far < 1.3 && watch.changes >= loops * MODELS.length,
                'Auto Demo did not run for ten minutes as intended.', watch);
            // The same model is in the scene as at the start: nothing was left behind.
            advance(loopSeconds * (loops + 1) - 600 + 1);
            check(source.key === 'arm' && JSON.stringify(counts()) === start, 'Ten minutes of Auto Demo leaked objects.',
                [source.key, start, counts()]);
            results.push({ test: 'Ten simulated minutes', modelChanges: watch.changes, result: watch });
        }

        // Twenty resets.
        {
            let state = null;
            for (let i = 0; i < 20; i++) {
                resetSimulation();
                advance(2);
                const now = JSON.stringify(counts().concat(physicsViewer._numBodies));
                state = state || now;
                check(state === now, 'Reset leaked objects.', [i, state, now]);
            }
            resetSimulation();
            const joints = robot.joints;
            check(autoDemo && !paused && physicsTicks === 0 && demoIndex === 0 && source.key === DEFAULT_MODEL && !fixRoot &&
                shapesVisible && physicsViewer._numBodies === robot.bodies.length + 1 &&
                ['demo', 'shapes', 'frames', 'axes', 'gravity'].every(function (id) {
                    return document.getElementById(id).checked;
                }) && document.getElementById('fix-root').checked && document.getElementById('fix-root').disabled &&
                document.getElementById('model').value === DEFAULT_MODEL &&
                scene.getPhysicsEngine().gravity.y === -GRAVITY / GRAVITY_SCALE &&
                joints.every(function (entry) { return entry.position === 0 && entry.target === 0; }) &&
                document.getElementById('joint-0-target').disabled,
                'Reset did not restore the initial state.');
            results.push({ test: 'Twenty resets', counts: JSON.parse(state) });
        }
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
        console.table(results);
        return results;
    } finally {
        resetSimulation();
        engine.runRenderLoop(function () { scene.render(); });
    }
}
