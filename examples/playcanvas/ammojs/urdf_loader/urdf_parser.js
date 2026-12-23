// Reads a URDF text into a plain robot description and checks it. It uses the
// browser's XML parser and does not depend on a rendering or physics engine.
//
// parse(text) returns { robot, errors, warnings }. `robot` is null when there
// are errors. Every error and warning has a message and, where it is known,
// the line of the element it is about.
//
// robot: {
//   name, root (name of the root link),
//   links: [{ name, line, inertial: { origin, mass, inertia } or null,
//             visuals: [{ origin, geometry, color }], collisions: [{ origin, geometry }],
//             friction (from <gazebo><mu1>, or null) }],
//   joints: [{ name, line, type, parent, child, origin, axis,
//              limit: { lower, upper, effort, velocity } or null,
//              dynamics: { damping, friction },
//              mimic: { joint, multiplier, offset } or null }],
//   order: joints sorted so that the parent link of a joint comes first,
//   linkByName, jointByName
// }
// origin: { xyz, rpy }. geometry: { type: 'box', size } or
// { type: 'cylinder', radius, length } or { type: 'sphere', radius }.
const UrdfParser = (function () {
    const MOVABLE = ['revolute', 'continuous', 'prismatic'];
    const UNSUPPORTED_JOINTS = ['floating', 'planar'];
    const IGNORED_SILENTLY = ['material', 'gazebo'];

    // Comments are blanked out, with their line breaks kept, so that a
    // commented element is not found when a line is looked up.
    function withoutComments(text) {
        return text.replace(/<!--[\s\S]*?-->/g, function (comment) {
            return comment.replace(/[^\n]/g, ' ');
        });
    }

    function escapeRegExp(text) {
        return text.replace(/[.*+?^${}()|[\]\\]/g, '\\$&');
    }

    function elements(parent, name) {
        return Array.from(parent.children).filter(function (child) { return child.localName === name; });
    }

    function element(parent, name) {
        return elements(parent, name)[0] || null;
    }

    function parse(text) {
        const errors = [];
        const warnings = [];
        const searchable = withoutComments(String(text));
        const seen = {};

        // Line of the opening tag of a named element. Repeated names are
        // found in the order of the document.
        function lineOf(tag, name) {
            if (name === null || name === undefined) {
                return null;
            }
            const key = tag + '\n' + name;
            const pattern = new RegExp('<' + tag + '\\b[^>]*\\bname\\s*=\\s*(["\'])' + escapeRegExp(name) + '\\1', 'g');
            pattern.lastIndex = seen[key] || 0;
            const match = pattern.exec(searchable);
            if (!match) {
                return null;
            }
            seen[key] = pattern.lastIndex;
            return searchable.slice(0, match.index).split('\n').length;
        }

        function fail(message, line) {
            errors.push({ message: message, line: line || null });
        }

        function warn(message, line) {
            warnings.push({ message: message, line: line || null });
        }

        function done(robot) {
            return { robot: errors.length ? null : robot, errors: errors, warnings: warnings };
        }

        if (!searchable.trim()) {
            fail('The text is empty.');
            return done(null);
        }
        const xml = new DOMParser().parseFromString(String(text), 'application/xml');
        const problem = xml.getElementsByTagName('parsererror')[0];
        if (problem) {
            const report = problem.textContent.replace(/\s+/g, ' ').trim();
            const where = /line(?: number)? (\d+)/i.exec(report);
            const detail = /column \d+: (.*?)(?: Below is a rendering.*)?$/i.exec(report);
            fail('The text is not well-formed XML' + (detail ? ': ' + detail[1].trim() : '.'),
                where ? Number(where[1]) : null);
            return done(null);
        }
        const root = xml.documentElement;
        if (root.localName !== 'robot') {
            fail('The root element is <' + root.nodeName + '>. A URDF starts with <robot>.');
            return done(null);
        }

        // Reads `count` numbers from an attribute. A missing attribute gives
        // `fallback`, or an error when there is none.
        function numbers(node, attribute, count, fallback, context, line) {
            const raw = node ? node.getAttribute(attribute) : null;
            if (raw === null || raw.trim() === '') {
                if (fallback === undefined) {
                    fail(context + ': the attribute ' + attribute + ' is missing.', line);
                    return null;
                }
                return fallback;
            }
            const parts = raw.trim().split(/\s+/);
            const values = parts.map(Number);
            if (parts.length !== count || values.some(function (value) { return !Number.isFinite(value); })) {
                fail(context + ': ' + attribute + '="' + raw + '" is not ' +
                    (count === 1 ? 'a number' : count + ' numbers') + '.' +
                    (raw.includes('${') ? ' Xacro expressions are not evaluated; convert the file to URDF first.' : ''),
                    line);
                return fallback === undefined ? null : fallback;
            }
            return values;
        }

        function number(node, attribute, fallback, context, line) {
            const values = numbers(node, attribute, 1, fallback === undefined ? undefined : [fallback], context, line);
            return values ? values[0] : null;
        }

        function origin(node, context, line) {
            const tag = node ? element(node, 'origin') : null;
            return {
                xyz: numbers(tag, 'xyz', 3, [0, 0, 0], context + ' <origin>', line),
                rpy: numbers(tag, 'rpy', 3, [0, 0, 0], context + ' <origin>', line)
            };
        }

        function geometry(node, context, line) {
            const tag = element(node, 'geometry');
            const shape = tag ? tag.children[0] : null;
            if (!shape) {
                fail(context + ': <geometry> with a shape is missing.', line);
                return null;
            }
            const positive = function (values) {
                if (values && values.some(function (value) { return value <= 0; })) {
                    fail(context + ': the size of a <' + shape.localName + '> must be positive.', line);
                    return null;
                }
                return values;
            };
            if (shape.localName === 'box') {
                const size = positive(numbers(shape, 'size', 3, undefined, context + ' <box>', line));
                return size ? { type: 'box', size: size } : null;
            }
            if (shape.localName === 'cylinder') {
                const radius = positive(numbers(shape, 'radius', 1, undefined, context + ' <cylinder>', line));
                const length = positive(numbers(shape, 'length', 1, undefined, context + ' <cylinder>', line));
                return radius && length ? { type: 'cylinder', radius: radius[0], length: length[0] } : null;
            }
            if (shape.localName === 'sphere') {
                const radius = positive(numbers(shape, 'radius', 1, undefined, context + ' <sphere>', line));
                return radius ? { type: 'sphere', radius: radius[0] } : null;
            }
            if (shape.localName === 'mesh') {
                fail(context + ': <mesh> geometry is not supported. Use <box>, <cylinder> or <sphere>.', line);
            } else {
                fail(context + ': <' + shape.localName + '> is not a URDF shape. Use <box>, <cylinder> or <sphere>.', line);
            }
            return null;
        }

        // Named colours. A material can be defined under <robot> or inside
        // the first visual that uses it.
        const colors = {};
        function color(node, context, line) {
            const tag = node ? element(node, 'color') : null;
            if (!tag) {
                return null;
            }
            const rgba = numbers(tag, 'rgba', 4, undefined, context + ' <color>', line);
            return rgba ? rgba.map(function (value) { return Math.min(Math.max(value, 0), 1); }) : null;
        }
        for (const node of Array.from(root.querySelectorAll('material[name]'))) {
            const value = color(node, 'material "' + node.getAttribute('name') + '"', null);
            if (value && !colors[node.getAttribute('name')]) {
                colors[node.getAttribute('name')] = value;
            }
        }

        // Contact friction is not part of URDF. Gazebo reads it from
        // <gazebo reference="link"><mu1>, and so does this parser.
        const friction = {};
        for (const node of elements(root, 'gazebo')) {
            const mu = element(node, 'mu1');
            const value = mu ? Number(mu.textContent) : NaN;
            if (node.getAttribute('reference') && mu) {
                if (Number.isFinite(value) && value >= 0) {
                    friction[node.getAttribute('reference')] = value;
                } else {
                    fail('gazebo reference "' + node.getAttribute('reference') + '": <mu1> is not a number of 0 or more.');
                }
            }
        }

        const links = [];
        const linkByName = {};
        for (const node of elements(root, 'link')) {
            const name = node.getAttribute('name');
            const line = lineOf('link', name);
            if (!name) {
                fail('A <link> has no name.');
                continue;
            }
            const context = 'link "' + name + '"';
            if (linkByName[name]) {
                fail(context + ' is defined twice.', line);
                continue;
            }
            const link = { name: name, line: line, inertial: null, visuals: [], collisions: [],
                friction: friction[name] === undefined ? null : friction[name] };
            const inertialNode = element(node, 'inertial');
            if (inertialNode) {
                const mass = number(element(inertialNode, 'mass'), 'value', undefined, context + ' <mass>', line);
                const tensor = element(inertialNode, 'inertia');
                const inertia = {};
                for (const key of ['ixx', 'iyy', 'izz']) {
                    inertia[key] = number(tensor, key, undefined, context + ' <inertia>', line);
                }
                for (const key of ['ixy', 'ixz', 'iyz']) {
                    inertia[key] = number(tensor, key, 0, context + ' <inertia>', line);
                }
                const frame = origin(inertialNode, context + ' <inertial>', line);
                const complete = mass !== null && Object.keys(inertia).every(function (key) { return inertia[key] !== null; });
                if (complete && mass < 0) {
                    fail(context + ': the mass is negative.', line);
                } else if (complete && mass > 0) {
                    // Sylvester's criterion for a positive definite tensor.
                    const minor = inertia.ixx * inertia.iyy - inertia.ixy * inertia.ixy;
                    const determinant = inertia.ixx * (inertia.iyy * inertia.izz - inertia.iyz * inertia.iyz) -
                        inertia.ixy * (inertia.ixy * inertia.izz - inertia.iyz * inertia.ixz) +
                        inertia.ixz * (inertia.ixy * inertia.iyz - inertia.iyy * inertia.ixz);
                    if (inertia.ixx > 0 && minor > 0 && determinant > 0) {
                        link.inertial = { origin: frame, mass: mass, inertia: inertia };
                    } else {
                        fail(context + ': the inertia is not positive definite, so no rigid body can have it.', line);
                    }
                }
            }
            for (const visualNode of elements(node, 'visual')) {
                const shape = geometry(visualNode, context + ' <visual>', line);
                const materialNode = element(visualNode, 'material');
                let rgba = color(materialNode, context + ' <material>', line);
                if (!rgba && materialNode && materialNode.getAttribute('name')) {
                    rgba = colors[materialNode.getAttribute('name')] || null;
                    if (!rgba) {
                        warn(context + ': the material "' + materialNode.getAttribute('name') +
                            '" has no colour. The default colour is used.', line);
                    }
                }
                if (shape) {
                    link.visuals.push({ origin: origin(visualNode, context + ' <visual>', line), geometry: shape, color: rgba });
                }
            }
            for (const collisionNode of elements(node, 'collision')) {
                const shape = geometry(collisionNode, context + ' <collision>', line);
                if (shape) {
                    link.collisions.push({ origin: origin(collisionNode, context + ' <collision>', line), geometry: shape });
                }
            }
            links.push(link);
            linkByName[name] = link;
        }
        if (!links.length && !errors.length) {
            fail('The robot has no <link>.');
        }

        const joints = [];
        const jointByName = {};
        const parentJoint = {};
        for (const node of elements(root, 'joint')) {
            const name = node.getAttribute('name');
            const line = lineOf('joint', name);
            if (!name) {
                fail('A <joint> has no name.');
                continue;
            }
            const context = 'joint "' + name + '"';
            if (jointByName[name]) {
                fail(context + ' is defined twice.', line);
                continue;
            }
            const type = node.getAttribute('type');
            const movable = MOVABLE.includes(type);
            if (UNSUPPORTED_JOINTS.includes(type)) {
                fail(context + ': the joint type "' + type + '" is not supported. ' +
                    'Supported types are fixed, revolute, continuous and prismatic.', line);
            } else if (type !== 'fixed' && !movable) {
                fail(context + ': ' + (type ? '"' + type + '" is not a joint type.' : 'the attribute type is missing.') +
                    ' Use fixed, revolute, continuous or prismatic.', line);
            }
            const ends = {};
            for (const end of ['parent', 'child']) {
                const tag = element(node, end);
                const target = tag ? tag.getAttribute('link') : null;
                if (!target) {
                    fail(context + ': <' + end + ' link="..."> is missing.', line);
                } else if (!linkByName[target]) {
                    fail(context + ': the ' + end + ' link "' + target + '" is not defined.', line);
                } else {
                    ends[end] = target;
                }
            }
            if (ends.parent && ends.parent === ends.child) {
                fail(context + ': parent and child are the same link.', line);
                continue;
            }
            let axis = numbers(element(node, 'axis'), 'xyz', 3, [1, 0, 0], context + ' <axis>', line);
            const size = Math.hypot(axis[0], axis[1], axis[2]);
            if (movable && size < 1e-9) {
                fail(context + ': the axis has no direction.', line);
            } else if (size >= 1e-9) {
                axis = axis.map(function (value) { return value / size; });
            }
            let limit = null;
            const limitNode = element(node, 'limit');
            if (movable && (limitNode || type !== 'continuous')) {
                if (!limitNode) {
                    fail(context + ': a ' + type + ' joint needs <limit lower upper effort velocity>.', line);
                } else {
                    limit = {
                        lower: number(limitNode, 'lower', 0, context + ' <limit>', line),
                        upper: number(limitNode, 'upper', 0, context + ' <limit>', line),
                        effort: number(limitNode, 'effort', undefined, context + ' <limit>', line),
                        velocity: number(limitNode, 'velocity', undefined, context + ' <limit>', line)
                    };
                    if (limit.effort === null || limit.velocity === null) {
                        limit = null;
                    } else if (limit.effort < 0 || limit.velocity < 0) {
                        fail(context + ': effort and velocity of <limit> must not be negative.', line);
                    } else if (type !== 'continuous' && limit.lower > limit.upper) {
                        fail(context + ': the lower limit is above the upper limit.', line);
                    }
                    if (limit && type === 'continuous') {
                        limit.lower = -Infinity;
                        limit.upper = Infinity;
                    }
                }
            }
            const dynamicsNode = element(node, 'dynamics');
            const dynamics = { damping: 0, friction: 0 };
            for (const key of ['damping', 'friction']) {
                const value = movable ? number(dynamicsNode, key, 0, context + ' <dynamics>', line) : 0;
                if (value < 0) {
                    fail(context + ': ' + key + ' of <dynamics> must not be negative.', line);
                } else {
                    dynamics[key] = value;
                }
            }
            const mimicNode = element(node, 'mimic');
            let mimic = null;
            if (mimicNode && movable) {
                mimic = {
                    joint: mimicNode.getAttribute('joint'),
                    multiplier: number(mimicNode, 'multiplier', 1, context + ' <mimic>', line),
                    offset: number(mimicNode, 'offset', 0, context + ' <mimic>', line)
                };
                if (!mimic.joint) {
                    fail(context + ' <mimic>: the attribute joint is missing.', line);
                    mimic = null;
                }
            } else if (mimicNode && type === 'fixed') {
                warn(context + ': <mimic> of a fixed joint is ignored.', line);
            }
            if (ends.child) {
                if (parentJoint[ends.child]) {
                    fail(context + ': the link "' + ends.child + '" is already the child of joint "' +
                        parentJoint[ends.child] + '". A URDF robot is a tree.', line);
                    continue;
                }
                parentJoint[ends.child] = name;
            }
            const joint = { name: name, line: line, type: type, parent: ends.parent, child: ends.child,
                origin: origin(node, context, line), axis: axis, limit: limit, dynamics: dynamics, mimic: mimic };
            joints.push(joint);
            jointByName[name] = joint;
        }

        // A mimic joint follows a joint that moves, and following the chain of
        // mimics must end at a joint that does not mimic another one.
        function checkMimics() {
            for (const joint of joints.filter(function (entry) { return entry.mimic; })) {
                const context = 'joint "' + joint.name + '" <mimic>';
                const source = jointByName[joint.mimic.joint];
                if (!source) {
                    fail(context + ': the joint "' + joint.mimic.joint + '" is not defined.', joint.line);
                    continue;
                }
                if (source === joint) {
                    fail(context + ': a joint cannot mimic itself.', joint.line);
                    continue;
                }
                if (source.type === 'fixed') {
                    fail(context + ': the joint "' + source.name + '" is fixed, so there is no motion to follow.', joint.line);
                    continue;
                }
                const visited = [joint];
                let next = source;
                while (next && next.mimic && !visited.includes(next)) {
                    visited.push(next);
                    next = jointByName[next.mimic.joint];
                }
                if (next && visited.includes(next)) {
                    // Only the joints of the loop itself are reported.
                    if (next === joint) {
                        fail(context + ': the mimic joints follow each other in a loop.', joint.line);
                    }
                    continue;
                }
                warnAboutMimic(joint, source);
            }
        }

        // What keeps a mimic joint from following its source everywhere.
        function warnAboutMimic(joint, source) {
            const context = 'joint "' + joint.name + '" <mimic>: ';
            if (!joint.limit || !(joint.limit.effort > 0 && joint.limit.velocity > 0)) {
                warn(context + 'the joint has no effort or no velocity in its <limit>, so nothing moves it. It does not follow.', joint.line);
                return;
            }
            const factor = joint.mimic.multiplier;
            if (joint.type !== 'continuous' && factor !== 0) {
                const ends = [source.limit ? source.limit.lower : -Infinity, source.limit ? source.limit.upper : Infinity]
                    .map(function (end) { return factor * end + joint.mimic.offset; });
                const slack = 1e-6;
                if (Math.min(ends[0], ends[1]) < joint.limit.lower - slack || Math.max(ends[0], ends[1]) > joint.limit.upper + slack) {
                    warn(context + 'the range of "' + source.name + '" asks for ' + Number(Math.min(ends[0], ends[1]).toPrecision(4)) +
                        ' to ' + Number(Math.max(ends[0], ends[1]).toPrecision(4)) +
                        ', which is more than the range of the joint. It stops at its own limits.', joint.line);
                }
            }
            const speed = source.limit ? Math.abs(factor) * source.limit.velocity : 0;
            if (speed > joint.limit.velocity * (1 + 1e-6)) {
                warn(context + 'at the full speed of "' + source.name + '" it would need a velocity of ' + Number(speed.toPrecision(4)) +
                    ', which is more than its own limit. It falls behind then.', joint.line);
            }
        }

        const ignored = {};
        for (const node of Array.from(root.children)) {
            if (!['link', 'joint'].concat(IGNORED_SILENTLY).includes(node.localName)) {
                ignored[node.localName] = (ignored[node.localName] || 0) + 1;
            }
        }
        const ignoredNames = Object.keys(ignored);
        if (ignoredNames.length) {
            warn('Ignored: ' + ignoredNames.map(function (name) {
                return '<' + name + '>' + (ignored[name] > 1 ? ' x ' + ignored[name] : '');
            }).join(', ') + '.');
        }
        checkMimics();
        if (errors.length) {
            return done(null);
        }

        // The links and joints must form one tree.
        const roots = links.filter(function (link) { return !parentJoint[link.name]; });
        if (roots.length === 0) {
            fail('Every link is the child of a joint, so the joints form a loop. A URDF robot is a tree with one root link.');
            return done(null);
        }
        if (roots.length > 1) {
            fail('The robot has ' + roots.length + ' links without a parent joint: ' +
                roots.map(function (link) { return '"' + link.name + '"'; }).join(', ') +
                '. A URDF robot is a tree with one root link.', roots[1].line);
            return done(null);
        }
        const order = [];
        const reached = {};
        const queue = [roots[0].name];
        reached[roots[0].name] = true;
        while (queue.length) {
            const parent = queue.shift();
            for (const joint of joints) {
                if (joint.parent === parent) {
                    order.push(joint);
                    reached[joint.child] = true;
                    queue.push(joint.child);
                }
            }
        }
        const unreached = links.filter(function (link) { return !reached[link.name]; });
        if (unreached.length) {
            fail('The joints of ' + unreached.map(function (link) { return '"' + link.name + '"'; }).join(', ') +
                ' form a loop that is not connected to the root link "' + roots[0].name + '".',
                unreached[0].line);
            return done(null);
        }

        // A link that a joint moves needs mass, its own or that of links
        // fixed to it.
        function massOf(name) {
            let mass = linkByName[name].inertial ? linkByName[name].inertial.mass : 0;
            for (const joint of joints) {
                if (joint.parent === name && joint.type === 'fixed') {
                    mass += massOf(joint.child);
                }
            }
            return mass;
        }
        for (const joint of joints) {
            if (joint.type !== 'fixed' && massOf(joint.child) === 0) {
                fail('link "' + joint.child + '" is moved by joint "' + joint.name +
                    '" but has no mass. Give it an <inertial> element.', linkByName[joint.child].line);
            }
            // The Ammo hinge constraint measures an angle inside one turn.
            if (joint.type === 'revolute' && (joint.limit.lower < -Math.PI || joint.limit.upper > Math.PI)) {
                warn('joint "' + joint.name + '": a range beyond +/-180 deg is kept by the joint controller only. ' +
                    'An outside force can push the joint past it.', joint.line);
            }
        }

        return done({
            name: root.getAttribute('name') || 'robot',
            root: roots[0].name,
            links: links,
            joints: joints,
            order: order,
            linkByName: linkByName,
            jointByName: jointByName
        });
    }

    return Object.freeze({ parse: parse });
})();
