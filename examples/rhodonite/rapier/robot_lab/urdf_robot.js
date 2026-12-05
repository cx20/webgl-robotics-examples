// URDF robot descriptions of the Robot Lab sample. The text becomes a tree of
// rigid bodies: links that a fixed joint connects are merged into one body
// with their combined mass and inertia, and every other joint connects two
// bodies. All frames are those of URDF (right-handed, Z up, m, kg, rad).
// Nothing here knows the renderer or the physics engine.
const UrdfRobot = (function () {
    const M = RobotMath;

    function kids(element, tag) {
        return element ? Array.from(element.children).filter(function (c) { return c.tagName === tag; }) : [];
    }
    function kid(element, tag) {
        return kids(element, tag)[0];
    }
    function nums(text, fallback) {
        return text ? text.trim().split(/\s+/).map(Number) : fallback;
    }
    function originOf(element) {
        const o = kid(element, 'origin');
        return M.T(M.Rrpy.apply(null, nums(o && o.getAttribute('rpy'), [0, 0, 0])), nums(o && o.getAttribute('xyz'), [0, 0, 0]));
    }
    function geometryOf(element) {
        const g = kid(element, 'geometry').firstElementChild;
        return {
            type: g.tagName, file: g.getAttribute('filename'), scale: nums(g.getAttribute('scale'), [1, 1, 1]),
            size: nums(g.getAttribute('size')), radius: Number(g.getAttribute('radius')), length: Number(g.getAttribute('length'))
        };
    }

    // options.extras: { linkName: [item] } adds shapes to a link; an item is
    // a geometry ({ type, radius, length, size }) with a frame T in the link,
    // drawn if it has a color and a collider if collide is true.
    // options.visualsFromCollision draws the collision geometry.
    function parse(text, options) {
        options = options || {};
        const doc = new DOMParser().parseFromString(text, 'application/xml').documentElement;
        if (doc.tagName !== 'robot') {
            throw new Error('Not a URDF robot description.');
        }
        const links = new Map(kids(doc, 'link').map(function (l) { return [l.getAttribute('name'), l]; }));
        const rawJoints = kids(doc, 'joint').map(function (j) {
            const limit = kid(j, 'limit');
            const attribute = function (name) { return limit && limit.hasAttribute(name) ? Number(limit.getAttribute(name)) : NaN; };
            return {
                name: j.getAttribute('name'), type: j.getAttribute('type'),
                parentLink: kid(j, 'parent').getAttribute('link'), childLink: kid(j, 'child').getAttribute('link'),
                Tp: originOf(j), axis: nums(kid(j, 'axis') && kid(j, 'axis').getAttribute('xyz'), [1, 0, 0]),
                lower: attribute('lower'), upper: attribute('upper'), velocity: attribute('velocity'), effort: attribute('effort')
            };
        });
        const rootName = Array.from(links.keys()).find(function (n) {
            return !rawJoints.some(function (j) { return j.childLink === n; });
        });
        const result = { name: doc.getAttribute('name'), rootName: rootName, bodies: [], joints: [], links: new Map(), meshFiles: [] };
        const files = new Set();

        function newBody(name, parent) {
            const body = { index: result.bodies.length, name: name, parent: parent, joint: null, links: [], parts: [], visuals: [], colliders: [] };
            result.bodies.push(body);
            return body;
        }
        function visit(name, body, rel) {
            const link = links.get(name), inertial = kid(link, 'inertial');
            result.links.set(name, { body: body.index, rel: rel });
            body.links.push(name);
            if (inertial) {
                const t = kid(inertial, 'inertia'), a = function (k) { return Number(t.getAttribute(k)); };
                body.parts.push({
                    T: M.Tmul(rel, originOf(inertial)), m: Number(kid(inertial, 'mass').getAttribute('value')),
                    I: [a('ixx'), a('ixy'), a('ixz'), a('ixy'), a('iyy'), a('iyz'), a('ixz'), a('iyz'), a('izz')]
                });
            }
            const read = function (e) { return Object.assign(geometryOf(e), { T: M.Tmul(rel, originOf(e)), link: name }); };
            const cols = kids(link, 'collision').map(read);
            const vis = options.visualsFromCollision ? cols : kids(link, 'visual').map(read);
            for (const v of vis) {
                body.visuals.push(v);
            }
            for (const c of cols) {
                body.colliders.push(c);
            }
            for (const x of (options.extras && options.extras[name]) || []) {
                const item = Object.assign({}, x, { T: M.Tmul(rel, x.T || M.T()), link: name });
                if (x.color) {
                    body.visuals.push(item);
                }
                if (x.collide) {
                    body.colliders.push(item);
                }
            }
            for (const g of vis.concat(cols)) {
                if (g.type === 'mesh' && g.file) {
                    files.add(g.file);
                }
            }
            for (const j of rawJoints.filter(function (j) { return j.parentLink === name; })) {
                if (j.type === 'fixed') {
                    visit(j.childLink, body, M.Tmul(rel, j.Tp));
                    continue;
                }
                const child = newBody(j.childLink, body.index);
                const joint = {
                    index: result.joints.length, name: j.name, type: j.type, parent: body.index, child: child.index,
                    Tp: M.Tmul(rel, j.Tp), axis: M.scl(j.axis, 1 / M.len(j.axis)),
                    lower: j.lower, upper: j.upper, velocity: j.velocity, effort: j.effort,
                    // A continuous joint, and a revolute joint whose range is a full turn, turn freely.
                    limited: j.type === 'prismatic' || (j.type === 'revolute' && j.upper - j.lower < 6.2)
                };
                result.joints.push(joint);
                child.joint = joint.index;
                visit(j.childLink, child, M.T());
            }
        }
        visit(rootName, newBody(rootName, -1), M.T());
        result.meshFiles = Array.from(files);
        for (const body of result.bodies) {
            massProperties(body);
        }
        result.mass = result.bodies.reduce(function (sum, b) { return sum + b.mass; }, 0);
        return result;
    }

    // Mass, centre of mass and inertia tensor about it (3x3 rows) of a body,
    // in the frame of the body, from the inertial elements of its links.
    function massProperties(body) {
        const m = body.parts.reduce(function (s, p) { return s + p.m; }, 0);
        let c = [0, 0, 0];
        for (const p of body.parts) {
            c = M.add(c, M.scl(p.T.p, p.m / Math.max(m, 1e-9)));
        }
        const S = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
        for (const p of body.parts) {
            const I = M.Rmul(p.T.R, M.Rmul(p.I, M.Rt(p.T.R))), d = M.sub(p.T.p, c), d2 = M.dot(d, d);
            for (let i = 0; i < 3; i++) {
                for (let j = 0; j < 3; j++) {
                    S[i][j] += I[3 * i + j] + p.m * ((i === j ? d2 : 0) - d[i] * d[j]);
                }
            }
        }
        body.mass = m;
        body.com = c;
        body.inertia = S;
    }

    // The frame of the child body of a joint in its parent body, at q.
    function jointTransform(joint, q) {
        return M.Tmul(joint.Tp, joint.type === 'prismatic'
            ? M.T(M.I3, M.scl(joint.axis, q)) : M.T(M.Raxis(joint.axis, q)));
    }

    // World frames of all bodies for the joint values q ({ name: value }).
    function place(robot, q, base) {
        const frames = [];
        for (const body of robot.bodies) {
            if (body.parent < 0) {
                frames.push(base);
            } else {
                const joint = robot.joints[body.joint];
                frames.push(M.Tmul(frames[body.parent], jointTransform(joint, q[joint.name] || 0)));
            }
        }
        return frames;
    }

    // The joints from the root to a link, and the frame of the link in the
    // body of the last joint.
    function chain(robot, linkName) {
        const entry = robot.links.get(linkName), list = [];
        for (let b = robot.bodies[entry.body]; b.parent >= 0; b = robot.bodies[b.parent]) {
            list.unshift(robot.joints[b.joint]);
        }
        return { joints: list, tip: entry.rel };
    }

    return Object.freeze({ parse: parse, place: place, chain: chain, jointTransform: jointTransform });
})();
