// Reads a glTF 2.0 file with the KHR_physics_rigid_bodies and
// KHR_implicit_shapes extensions into plain data: the node tree, the meshes,
// and the rigid bodies, colliders, triggers and joints of the physics, with
// every transform worked out. It does not depend on Babylon.js or Havok; a
// page builds its engine objects from what this returns.
//
// Vectors are [x, y, z] and quaternions [x, y, z, w], as in glTF. All poses
// are in the frame of the glTF scene (right-handed, Y up).
//
//   GltfPhysics.load(url)          fetches a .gltf and its buffers, then parse
//   GltfPhysics.parse(json, bins)  json: the parsed .gltf; bins: one
//                                  ArrayBuffer per buffer (or null)
//
// The result has `errors` (the file cannot be used) and `warnings` (a part
// of the file is ignored or approximated), each { path, message }.
const GltfPhysics = (function () {
    const RB = 'KHR_physics_rigid_bodies';
    const SHAPES = 'KHR_implicit_shapes';
    const COMBINES = ['average', 'minimum', 'maximum', 'multiply'];

    // ---- Vectors, quaternions and 4x4 matrices (column-major, as glTF) ----
    const V = {
        add: function (a, b) { return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]; },
        sub: function (a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; },
        scale: function (a, k) { return [a[0] * k, a[1] * k, a[2] * k]; },
        dot: function (a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; },
        cross: function (a, b) { return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]; },
        length: function (a) { return Math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }
    };
    const Q = {
        identity: function () { return [0, 0, 0, 1]; },
        multiply: function (a, b) {
            return [
                a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
                a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
                a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
                a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]
            ];
        },
        conjugate: function (q) { return [-q[0], -q[1], -q[2], q[3]]; },
        normalize: function (q) {
            const n = Math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]) || 1;
            return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
        },
        rotate: function (q, v) {
            // v + 2 w (u x v) + 2 u x (u x v), with u the vector part of q.
            const u = [q[0], q[1], q[2]];
            const t = V.scale(V.cross(u, v), 2);
            return V.add(V.add(v, V.scale(t, q[3])), V.cross(u, t));
        },
        axisAngle: function (axis, angle) {
            const s = Math.sin(angle / 2);
            return [axis[0] * s, axis[1] * s, axis[2] * s, Math.cos(angle / 2)];
        },
        // The rotation of a 3x3 matrix given by its columns.
        fromColumns: function (x, y, z) {
            const m00 = x[0], m10 = x[1], m20 = x[2], m01 = y[0], m11 = y[1], m21 = y[2], m02 = z[0], m12 = z[1], m22 = z[2];
            const trace = m00 + m11 + m22;
            let q;
            if (trace > 0) {
                const s = 0.5 / Math.sqrt(trace + 1);
                q = [(m21 - m12) * s, (m02 - m20) * s, (m10 - m01) * s, 0.25 / s];
            } else if (m00 > m11 && m00 > m22) {
                const s = 2 * Math.sqrt(1 + m00 - m11 - m22);
                q = [0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s];
            } else if (m11 > m22) {
                const s = 2 * Math.sqrt(1 + m11 - m00 - m22);
                q = [(m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s];
            } else {
                const s = 2 * Math.sqrt(1 + m22 - m00 - m11);
                q = [(m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s];
            }
            return Q.normalize(q);
        }
    };
    const M = {
        compose: function (t, r, s) {
            const x = r[0], y = r[1], z = r[2], w = r[3];
            const xx = x * x, yy = y * y, zz = z * z, xy = x * y, xz = x * z, yz = y * z, wx = w * x, wy = w * y, wz = w * z;
            return [
                (1 - 2 * (yy + zz)) * s[0], 2 * (xy + wz) * s[0], 2 * (xz - wy) * s[0], 0,
                2 * (xy - wz) * s[1], (1 - 2 * (xx + zz)) * s[1], 2 * (yz + wx) * s[1], 0,
                2 * (xz + wy) * s[2], 2 * (yz - wx) * s[2], (1 - 2 * (xx + yy)) * s[2], 0,
                t[0], t[1], t[2], 1
            ];
        },
        multiply: function (a, b) {
            const out = new Array(16);
            for (let c = 0; c < 4; c++) {
                for (let r = 0; r < 4; r++) {
                    let sum = 0;
                    for (let k = 0; k < 4; k++) {
                        sum += a[k * 4 + r] * b[c * 4 + k];
                    }
                    out[c * 4 + r] = sum;
                }
            }
            return out;
        },
        // Translation, rotation and scale of a matrix without shear. A
        // mirror (negative determinant) is put on the X scale.
        decompose: function (m) {
            const cx = [m[0], m[1], m[2]], cy = [m[4], m[5], m[6]], cz = [m[8], m[9], m[10]];
            const s = [V.length(cx), V.length(cy), V.length(cz)];
            if (V.dot(V.cross(cx, cy), cz) < 0) {
                s[0] = -s[0];
            }
            const r = Q.fromColumns(V.scale(cx, 1 / (s[0] || 1)), V.scale(cy, 1 / (s[1] || 1)), V.scale(cz, 1 / (s[2] || 1)));
            return { t: [m[12], m[13], m[14]], r: r, s: s };
        },
        // Inverse of a rigid motion (rotation and translation only).
        rigidInverse: function (t, r) {
            const ri = Q.conjugate(r);
            return { t: V.scale(Q.rotate(ri, t), -1), r: ri };
        },
        // How much of a matrix is not rotation, translation and scale.
        shear: function (m) {
            const cx = [m[0], m[1], m[2]], cy = [m[4], m[5], m[6]], cz = [m[8], m[9], m[10]];
            const n = function (v) { return V.scale(v, 1 / (V.length(v) || 1)); };
            return Math.max(Math.abs(V.dot(n(cx), n(cy))), Math.abs(V.dot(n(cy), n(cz))), Math.abs(V.dot(n(cz), n(cx))));
        }
    };
    // A pose { t, r } composed with another: a then b in a's frame.
    function composePose(a, b) {
        return { t: V.add(a.t, Q.rotate(a.r, b.t)), r: Q.normalize(Q.multiply(a.r, b.r)) };
    }
    // b in the frame of a.
    function relativePose(a, b) {
        const ai = M.rigidInverse(a.t, a.r);
        return composePose(ai, b);
    }

    // ---- Loading ----
    function decodeDataUri(uri) {
        const comma = uri.indexOf(',');
        const header = uri.slice(0, comma);
        if (!/;base64$/.test(header)) {
            throw new Error('A data URI of a buffer must be base64.');
        }
        const text = atob(uri.slice(comma + 1));
        const bytes = new Uint8Array(text.length);
        for (let i = 0; i < text.length; i++) {
            bytes[i] = text.charCodeAt(i);
        }
        return bytes.buffer;
    }

    async function load(url) {
        const response = await fetch(url);
        if (!response.ok) {
            throw new Error('Could not load ' + url + ': HTTP ' + response.status);
        }
        const json = await response.json();
        const bins = [];
        for (const buffer of json.buffers || []) {
            if (buffer.uri === undefined) {
                bins.push(null);
            } else if (buffer.uri.startsWith('data:')) {
                bins.push(decodeDataUri(buffer.uri));
            } else {
                const binResponse = await fetch(new URL(buffer.uri, new URL(url, location.href)).href);
                if (!binResponse.ok) {
                    throw new Error('Could not load ' + buffer.uri + ': HTTP ' + binResponse.status);
                }
                bins.push(await binResponse.arrayBuffer());
            }
        }
        const result = parse(json, bins);
        result.url = url;
        return result;
    }

    // ---- Parsing ----
    function parse(json, bins) {
        const errors = [];
        const warnings = [];
        const error = function (path, message) { errors.push({ path: path, message: message }); };
        const warn = function (path, message) { warnings.push({ path: path, message: message }); };
        const isIndex = function (value, list) { return Number.isInteger(value) && value >= 0 && list && value < list.length; };
        const isNumbers = function (value, count) {
            return Array.isArray(value) && value.length === count && value.every(function (n) { return typeof n === 'number' && isFinite(n); });
        };
        const result = {
            json: json, errors: errors, warnings: warnings, nodes: [], meshes: [], materials: [], shapes: [],
            physicsMaterials: [], filters: [], filterBits: {}, filterMismatches: [], descriptions: [],
            bodies: [], colliders: [], triggers: [], joints: [], meshNodes: []
        };
        if (!json || !json.asset || typeof json.asset.version !== 'string' || !/^2\./.test(json.asset.version)) {
            error('/asset/version', 'Not a glTF 2.0 file.');
            return result;
        }
        const required = json.extensionsRequired || [];
        for (const name of required) {
            if (name !== RB && name !== SHAPES) {
                error('/extensionsRequired', 'The file requires ' + name + ', which this reader does not support.');
            }
        }
        if (json.animations && json.animations.length) {
            warn('/animations', 'Animations are ignored: the bodies move by physics only.');
        }
        if (json.skins && json.skins.length) {
            warn('/skins', 'Skins are ignored.');
        }

        readMaterials(json, result);
        readMeshes(json, bins || [], result, error, warn);
        const rootExt = (json.extensions && json.extensions[RB]) || {};
        const shapeList = (json.extensions && json.extensions[SHAPES] && json.extensions[SHAPES].shapes) || [];
        shapeList.forEach(function (shape, i) { result.shapes.push(readShape(shape, '/extensions/' + SHAPES + '/shapes/' + i, error, warn)); });
        (rootExt.physicsMaterials || []).forEach(function (entry, i) {
            result.physicsMaterials.push(readPhysicsMaterial(entry, '/extensions/' + RB + '/physicsMaterials/' + i, error));
        });
        readFilters(rootExt.collisionFilters || [], result, error, warn);
        (rootExt.physicsJoints || []).forEach(function (entry, i) {
            result.descriptions.push(readDescription(entry, '/extensions/' + RB + '/physicsJoints/' + i, error, warn));
        });

        // The node tree and world transforms.
        const nodes = json.nodes || [];
        const parents = new Array(nodes.length).fill(-1);
        nodes.forEach(function (n, i) {
            for (const child of n.children || []) {
                if (!isIndex(child, nodes)) {
                    error('/nodes/' + i + '/children', 'A child is not a node.');
                } else if (parents[child] !== -1) {
                    error('/nodes/' + child, 'The node has two parents.');
                } else {
                    parents[child] = i;
                }
            }
        });
        const order = [];
        const state = new Array(nodes.length).fill(0);
        const visit = function (i) {
            if (state[i] === 2) {
                return;
            }
            if (state[i] === 1) {
                error('/nodes/' + i, 'The node tree has a loop.');
                return;
            }
            state[i] = 1;
            if (parents[i] !== -1) {
                visit(parents[i]);
            }
            state[i] = 2;
            order.push(i);
        };
        nodes.forEach(function (n, i) { visit(i); });
        if (errors.length) {
            return result;
        }
        const sceneIndex = json.scene !== undefined ? json.scene : 0;
        const inScene = new Array(nodes.length).fill(!json.scenes);
        if (json.scenes && json.scenes[sceneIndex]) {
            const mark = function (i) {
                inScene[i] = true;
                for (const child of nodes[i].children || []) {
                    mark(child);
                }
            };
            for (const root of json.scenes[sceneIndex].nodes || []) {
                if (isIndex(root, nodes)) {
                    mark(root);
                }
            }
        }
        for (const i of order) {
            const n = nodes[i];
            const path = '/nodes/' + i;
            let local;
            if (n.matrix) {
                if (!isNumbers(n.matrix, 16)) {
                    error(path + '/matrix', 'A matrix has 16 numbers.');
                    local = M.compose([0, 0, 0], [0, 0, 0, 1], [1, 1, 1]);
                } else {
                    local = n.matrix.slice();
                }
            } else {
                const t = n.translation || [0, 0, 0];
                const r = n.rotation || [0, 0, 0, 1];
                const s = n.scale || [1, 1, 1];
                if (!isNumbers(t, 3) || !isNumbers(r, 4) || !isNumbers(s, 3)) {
                    error(path, 'Translation, rotation or scale has the wrong size.');
                }
                local = M.compose(t, Q.normalize(r), s);
            }
            const world = parents[i] === -1 ? local : M.multiply(result.nodes[parents[i]].matrix, local);
            const parts = M.decompose(world);
            result.nodes[i] = {
                index: i, name: n.name || 'node ' + i, parent: parents[i], children: (n.children || []).slice(),
                matrix: world, pose: { t: parts.t, r: parts.r }, scale: parts.s, mesh: n.mesh, inScene: inScene[i],
                ext: n.extensions && n.extensions[RB] ? n.extensions[RB] : null,
                body: -1
            };
            if (n.mesh !== undefined && !isIndex(n.mesh, result.meshes)) {
                error(path + '/mesh', 'The mesh does not exist.');
            }
            if (n.weights || (n.mesh !== undefined && json.meshes && json.meshes[n.mesh] && json.meshes[n.mesh].weights)) {
                warn(path, 'Morph targets are ignored.');
            }
        }

        // Rigid bodies: a node with a motion, and the nodes under it up to
        // the next motion.
        for (const i of order) {
            const node = result.nodes[i];
            if (!node.inScene) {
                continue;
            }
            const parentBody = node.parent === -1 ? -1 : result.nodes[node.parent].body;
            if (node.ext && node.ext.motion) {
                node.body = result.bodies.length;
                const body = readMotion(node, '/nodes/' + i + '/extensions/' + RB + '/motion', error, warn);
                body.index = node.body;
                result.bodies.push(body);
            } else {
                node.body = parentBody;
            }
        }
        for (const i of order) {
            const node = result.nodes[i];
            if (!node.inScene) {
                continue;
            }
            const frame = node.body === -1 ? { t: [0, 0, 0], r: [0, 0, 0, 1] } : result.bodies[node.body].pose;
            const relative = relativeTransform(frame, node);
            if (node.mesh !== undefined && isIndex(node.mesh, result.meshes)) {
                result.meshNodes.push({ node: i, mesh: node.mesh, body: node.body, local: relative });
            }
            if (!node.ext) {
                continue;
            }
            const path = '/nodes/' + i + '/extensions/' + RB;
            if (node.ext.collider) {
                const collider = readGeometryUser(node.ext.collider, node, relative, path + '/collider', result, error, warn, false);
                if (collider) {
                    result.colliders.push(collider);
                }
            }
            if (node.ext.trigger) {
                readTrigger(node, relative, path + '/trigger', result, error, warn);
            }
        }
        // Joints come last: they refer to frames anywhere in the tree.
        for (const i of order) {
            const node = result.nodes[i];
            if (node.inScene && node.ext && node.ext.joint) {
                readJoint(node, '/nodes/' + i + '/extensions/' + RB + '/joint', result, error, warn);
            }
        }
        // The colliders of each body.
        result.bodies.forEach(function (body) {
            body.colliders = result.colliders.filter(function (c) { return c.body === body.index; }).map(function (c) { return c.index; });
            if (!body.colliders.length && !body.kinematic) {
                warn('/nodes/' + body.node + '/extensions/' + RB + '/motion', 'A body without colliders: it falls through everything.');
            }
        });
        return result;
    }

    // The pose of a node in `frame` and its scale there: shapes are sized
    // by the absolute scale.
    function relativeTransform(frame, node) {
        const pose = relativePose(frame, node.pose);
        return { t: pose.t, r: pose.r, s: node.scale.map(Math.abs), shear: M.shear(node.matrix), mirrored: node.scale.some(function (v) { return v < 0; }) };
    }

    function readMaterials(json, result) {
        (json.materials || []).forEach(function (m, i) {
            const pbr = m.pbrMetallicRoughness || {};
            result.materials.push({
                index: i, name: m.name || 'material ' + i,
                color: pbr.baseColorFactor || [1, 1, 1, 1],
                metallic: pbr.metallicFactor === undefined ? 1 : pbr.metallicFactor,
                roughness: pbr.roughnessFactor === undefined ? 1 : pbr.roughnessFactor,
                doubleSided: !!m.doubleSided
            });
        });
    }

    const COMPONENTS = { SCALAR: 1, VEC2: 2, VEC3: 3, VEC4: 4, MAT4: 16 };
    const COMPONENT_TYPES = {
        5120: [Int8Array, 1], 5121: [Uint8Array, 1], 5122: [Int16Array, 2], 5123: [Uint16Array, 2], 5125: [Uint32Array, 4], 5126: [Float32Array, 4]
    };

    function readAccessor(json, bins, index, path, error) {
        const accessor = (json.accessors || [])[index];
        if (!accessor) {
            error(path, 'The accessor does not exist.');
            return null;
        }
        if (accessor.sparse) {
            error('/accessors/' + index, 'Sparse accessors are not supported.');
            return null;
        }
        const size = COMPONENTS[accessor.type];
        const type = COMPONENT_TYPES[accessor.componentType];
        if (!size || !type) {
            error('/accessors/' + index, 'The type of the accessor is not known.');
            return null;
        }
        const out = new type[0](accessor.count * size);
        if (accessor.bufferView === undefined) {
            return out;
        }
        const view = (json.bufferViews || [])[accessor.bufferView];
        const bin = view ? bins[view.buffer] : null;
        if (!view || !bin) {
            error('/accessors/' + index, 'The data of the accessor is missing.');
            return null;
        }
        const stride = view.byteStride || size * type[1];
        const start = (view.byteOffset || 0) + (accessor.byteOffset || 0);
        if (start + stride * (accessor.count - 1) + size * type[1] > bin.byteLength) {
            error('/accessors/' + index, 'The accessor runs past the end of its buffer.');
            return null;
        }
        const data = new DataView(bin);
        const read = {
            5120: function (o) { return data.getInt8(o); }, 5121: function (o) { return data.getUint8(o); },
            5122: function (o) { return data.getInt16(o, true); }, 5123: function (o) { return data.getUint16(o, true); },
            5125: function (o) { return data.getUint32(o, true); }, 5126: function (o) { return data.getFloat32(o, true); }
        }[accessor.componentType];
        for (let i = 0; i < accessor.count; i++) {
            for (let k = 0; k < size; k++) {
                out[i * size + k] = read(start + i * stride + k * type[1]);
            }
        }
        return out;
    }

    function readMeshes(json, bins, result, error, warn) {
        (json.meshes || []).forEach(function (mesh, i) {
            const primitives = [];
            (mesh.primitives || []).forEach(function (p, j) {
                const path = '/meshes/' + i + '/primitives/' + j;
                const mode = p.mode === undefined ? 4 : p.mode;
                if (!p.attributes || p.attributes.POSITION === undefined) {
                    error(path, 'A primitive has no POSITION.');
                    return;
                }
                const positions = readAccessor(json, bins, p.attributes.POSITION, path + '/attributes/POSITION', error);
                const normals = p.attributes.NORMAL === undefined ? null : readAccessor(json, bins, p.attributes.NORMAL, path + '/attributes/NORMAL', error);
                let indices = p.indices === undefined ? null : readAccessor(json, bins, p.indices, path + '/indices', error);
                if (!positions) {
                    return;
                }
                const count = positions.length / 3;
                if (!indices) {
                    indices = new Uint32Array(count);
                    for (let k = 0; k < count; k++) {
                        indices[k] = k;
                    }
                }
                let triangles = null;
                if (mode === 4) {
                    triangles = Uint32Array.from(indices);
                } else if (mode === 5 || mode === 6) {
                    const list = [];
                    for (let k = 2; k < indices.length; k++) {
                        if (mode === 5) {
                            list.push.apply(list, k % 2 === 0 ? [indices[k - 2], indices[k - 1], indices[k]] : [indices[k - 1], indices[k - 2], indices[k]]);
                        } else {
                            list.push(indices[0], indices[k - 1], indices[k]);
                        }
                    }
                    triangles = Uint32Array.from(list);
                } else {
                    warn(path, 'A primitive of points or lines is not drawn.');
                }
                for (let k = 0; triangles && k < triangles.length; k++) {
                    if (triangles[k] >= count) {
                        error(path + '/indices', 'An index is out of range.');
                        triangles = null;
                        break;
                    }
                }
                primitives.push({ positions: Float32Array.from(positions), normals: normals ? Float32Array.from(normals) : null, triangles: triangles, mode: mode, material: p.material });
            });
            result.meshes.push({ index: i, name: mesh.name || 'mesh ' + i, primitives: primitives });
        });
    }

    // ---- KHR_implicit_shapes ----
    function readShape(shape, path, error, warn) {
        const out = { type: shape && shape.type, path: path };
        const positive = function (value, name) {
            if (!(typeof value === 'number' && value > 0)) {
                error(path, 'The ' + name + ' of a ' + shape.type + ' must be above zero.');
                return false;
            }
            return true;
        };
        if (!shape || typeof shape.type !== 'string') {
            error(path, 'A shape has no type.');
            return out;
        }
        const types = ['box', 'sphere', 'capsule', 'cylinder', 'plane'];
        for (const other of types) {
            if (other !== shape.type && shape[other] !== undefined) {
                error(path, 'A shape of type ' + shape.type + ' also has ' + other + ' values.');
            }
        }
        const p = shape[shape.type] || {};
        if (shape.type === 'box') {
            out.size = p.size === undefined ? [1, 1, 1] : p.size;
            if (!Array.isArray(out.size) || out.size.length !== 3 || !out.size.every(function (v) { return v > 0; })) {
                error(path, 'The size of a box has three numbers above zero.');
            }
        } else if (shape.type === 'sphere') {
            out.radius = p.radius === undefined ? 0.5 : p.radius;
            positive(out.radius, 'radius');
        } else if (shape.type === 'capsule' || shape.type === 'cylinder') {
            out.height = p.height === undefined ? 0.5 : p.height;
            out.radiusTop = p.radiusTop === undefined ? 0.25 : p.radiusTop;
            out.radiusBottom = p.radiusBottom === undefined ? 0.25 : p.radiusBottom;
            positive(out.height, 'height');
            if (!(out.radiusTop >= 0 && out.radiusBottom >= 0 && (out.radiusTop > 0 || out.radiusBottom > 0))) {
                error(path, 'The radii of a ' + shape.type + ' are not below zero, and one is above zero.');
            }
        } else if (shape.type === 'plane') {
            out.sizeX = p.sizeX;
            out.sizeZ = p.sizeZ;
            out.doubleSided = !!p.doubleSided;
            if ((p.sizeX !== undefined && !(p.sizeX > 0)) || (p.sizeZ !== undefined && !(p.sizeZ > 0))) {
                error(path, 'The sizes of a plane must be above zero.');
            }
        } else {
            warn(path, 'The shape type ' + shape.type + ' is not known; the shape is ignored.');
            out.unknown = true;
        }
        return out;
    }

    // ---- Physics materials and collision filters ----
    function readPhysicsMaterial(entry, path, error) {
        const out = {
            staticFriction: entry.staticFriction === undefined ? 0.6 : entry.staticFriction,
            dynamicFriction: entry.dynamicFriction === undefined ? 0.6 : entry.dynamicFriction,
            restitution: entry.restitution === undefined ? 0 : entry.restitution,
            frictionCombine: entry.frictionCombine,
            restitutionCombine: entry.restitutionCombine
        };
        for (const key of ['staticFriction', 'dynamicFriction', 'restitution']) {
            if (!(typeof out[key] === 'number' && out[key] >= 0)) {
                error(path + '/' + key, 'The value must be a number not below zero.');
            }
        }
        for (const key of ['frictionCombine', 'restitutionCombine']) {
            if (out[key] !== undefined && COMBINES.indexOf(out[key]) < 0) {
                error(path + '/' + key, 'Combine is one of ' + COMBINES.join(', ') + '.');
            }
        }
        return out;
    }

    // The combine rule of the specification for a pair of materials.
    function combineMode(a, b) {
        for (const mode of COMBINES) {
            if (a === mode || b === mode) {
                return mode;
            }
        }
        return undefined;
    }
    function combineValues(mode, a, b) {
        if (mode === 'minimum') return Math.min(a, b);
        if (mode === 'maximum') return Math.max(a, b);
        if (mode === 'multiply') return a * b;
        return (a + b) / 2;
    }
    // The friction and restitution of a contact between two materials, by
    // the rules of the specification (average when neither says).
    function contactValues(a, b) {
        const friction = combineMode(a.frictionCombine, b.frictionCombine);
        const restitution = combineMode(a.restitutionCombine, b.restitutionCombine);
        return {
            staticFriction: combineValues(friction, a.staticFriction, b.staticFriction),
            dynamicFriction: combineValues(friction, a.dynamicFriction, b.dynamicFriction),
            restitution: combineValues(restitution, a.restitution, b.restitution),
            frictionCombine: friction || 'average', restitutionCombine: restitution || 'average'
        };
    }

    // Collision filters become bit masks: bit 0 for colliders without a
    // filter, one bit for each system. Two colliders collide when the
    // membership of each meets the collide mask of the other. That equals the
    // rule of the specification when every collider is in one system; for
    // others, the pairs that differ are listed in `filterMismatches`.
    function readFilters(list, result, error, warn) {
        const names = [];
        list.forEach(function (entry, i) {
            const path = '/extensions/' + RB + '/collisionFilters/' + i;
            if (entry.collideWithSystems && entry.notCollideWithSystems) {
                error(path, 'A filter has both collideWithSystems and notCollideWithSystems.');
            }
            for (const key of ['collisionSystems', 'collideWithSystems', 'notCollideWithSystems']) {
                if (entry[key] !== undefined && (!Array.isArray(entry[key]) || !entry[key].every(function (s) { return typeof s === 'string'; }))) {
                    error(path + '/' + key, 'A list of system names is expected.');
                }
                for (const name of entry[key] || []) {
                    if (names.indexOf(name) < 0) {
                        names.push(name);
                    }
                }
            }
        });
        if (names.length > 31) {
            warn('/extensions/' + RB + '/collisionFilters', 'More than 31 collision systems: the rest share the last bit.');
        }
        names.forEach(function (name, i) { result.filterBits[name] = 1 << Math.min(i + 1, 31); });
        const ALL = 0xFFFFFFFF >>> 0;
        const bits = function (systems) {
            return (systems || []).reduce(function (mask, name) { return (mask | result.filterBits[name]) >>> 0; }, 0);
        };
        list.forEach(function (entry) {
            const membership = bits(entry.collisionSystems) || 1;
            let collide = ALL;
            if (entry.collideWithSystems) {
                collide = (bits(entry.collideWithSystems) | 1) >>> 0;
            } else if (entry.notCollideWithSystems) {
                collide = (ALL & ~bits(entry.notCollideWithSystems)) >>> 0;
            }
            result.filters.push({
                systems: (entry.collisionSystems || []).slice(), collideWith: entry.collideWithSystems ? entry.collideWithSystems.slice() : null,
                notCollideWith: entry.notCollideWithSystems ? entry.notCollideWithSystems.slice() : null, membership: membership, collide: collide
            });
        });
        // Check every pair of filters (and no filter, -1) against the rule.
        for (let a = -1; a < result.filters.length; a++) {
            for (let b = a; b < result.filters.length; b++) {
                const spec = filtersCollide(result, a, b);
                const fa = maskOf(result, a), fb = maskOf(result, b);
                const masks = (fa.membership & fb.collide) !== 0 && (fb.membership & fa.collide) !== 0;
                if (spec !== masks) {
                    result.filterMismatches.push({ a: a, b: b, specification: spec, masks: masks });
                }
            }
        }
        if (result.filterMismatches.length) {
            warn('/extensions/' + RB + '/collisionFilters', result.filterMismatches.length + ' pairs of filters collide differently with bit masks than by the rule of the specification.');
        }
    }

    function maskOf(result, index) {
        return index < 0 ? { membership: 1, collide: 0xFFFFFFFF >>> 0 } : result.filters[index];
    }

    // The rule of the specification: A collides with B unless A's systems
    // are not all in B's collideWithSystems, or some are in B's
    // notCollideWithSystems; and the same the other way round.
    function filtersCollide(result, a, b) {
        const one = function (x, y) {
            const fx = x < 0 ? { systems: [] } : result.filters[x];
            const fy = y < 0 ? {} : result.filters[y];
            if (fy.collideWith && !fx.systems.every(function (s) { return fy.collideWith.indexOf(s) >= 0; })) {
                return false;
            }
            if (fy.notCollideWith && fx.systems.length && fx.systems.every(function (s) { return fy.notCollideWith.indexOf(s) >= 0; })) {
                return false;
            }
            return true;
        };
        return one(a, b) && one(b, a);
    }

    // ---- Motions ----
    function readMotion(node, path, error, warn) {
        const m = node.ext.motion;
        const numbers = function (value, count, name) {
            if (value === undefined) {
                return undefined;
            }
            if (!Array.isArray(value) || value.length !== count || !value.every(function (v) { return typeof v === 'number' && isFinite(v); })) {
                error(path + '/' + name, name + ' has ' + count + ' numbers.');
                return undefined;
            }
            return value.slice();
        };
        // Zero mass or zero inertia stands for infinity.
        let mass = m.mass;
        if (mass !== undefined && !(typeof mass === 'number' && mass >= 0)) {
            error(path + '/mass', 'The mass must be a number not below zero.');
            mass = undefined;
        }
        if (mass === 0) {
            mass = Infinity;
        }
        let inertia = numbers(m.inertiaDiagonal, 3, 'inertiaDiagonal');
        if (inertia) {
            if (inertia.some(function (v) { return v < 0; })) {
                error(path + '/inertiaDiagonal', 'Moments of inertia are not below zero.');
            }
            inertia = inertia.map(function (v) { return v === 0 ? Infinity : v; });
        }
        if (inertia && mass === undefined) {
            warn(path, 'Inertia without a mass: the mass comes from the colliders.');
        }
        const scale = node.scale;
        if (Math.abs(scale[0] - 1) > 1e-6 || Math.abs(scale[1] - 1) > 1e-6 || Math.abs(scale[2] - 1) > 1e-6) {
            warn(path, 'The node of a motion is scaled: the body takes its pose, and its colliders take the scale.');
        }
        const gravityFactor = m.gravityFactor === undefined ? 1 : m.gravityFactor;
        if (typeof gravityFactor !== 'number') {
            error(path + '/gravityFactor', 'The gravity factor is a number.');
        }
        const orientation = numbers(m.inertiaOrientation, 4, 'inertiaOrientation');
        // Initial velocities are given in node space.
        const linear = numbers(m.linearVelocity, 3, 'linearVelocity') || [0, 0, 0];
        const angular = numbers(m.angularVelocity, 3, 'angularVelocity') || [0, 0, 0];
        return {
            index: -1, node: node.index, name: node.name, pose: { t: node.pose.t.slice(), r: node.pose.r.slice() },
            kinematic: !!m.isKinematic, mass: mass, centerOfMass: numbers(m.centerOfMass, 3, 'centerOfMass'),
            inertiaDiagonal: inertia, inertiaOrientation: orientation ? Q.normalize(orientation) : undefined,
            linearVelocity: Q.rotate(node.pose.r, linear), angularVelocity: Q.rotate(node.pose.r, angular),
            gravityFactor: gravityFactor, colliders: []
        };
    }

    // ---- Colliders and triggers ----
    function readGeometryUser(entry, node, relative, path, result, error, warn, trigger) {
        const geometry = entry.geometry;
        if (!geometry || (geometry.shape === undefined) === (geometry.mesh === undefined)) {
            error(path + '/geometry', 'A geometry has exactly one of shape and mesh.');
            return null;
        }
        const out = {
            index: trigger ? result.triggers.length : result.colliders.length, node: node.index, name: node.name, body: node.body,
            local: relative, convexHull: !!geometry.convexHull,
            material: entry.physicsMaterial, filter: entry.collisionFilter, trigger: trigger
        };
        if (out.material !== undefined && !(Number.isInteger(out.material) && result.physicsMaterials[out.material])) {
            error(path + '/physicsMaterial', 'The physics material does not exist.');
            out.material = undefined;
        }
        if (out.filter !== undefined && !(Number.isInteger(out.filter) && result.filters[out.filter])) {
            error(path + '/collisionFilter', 'The collision filter does not exist.');
            out.filter = undefined;
        }
        if (relative.s.every(function (v) { return v === 0; })) {
            warn(path, 'The node is scaled to zero: the ' + (trigger ? 'trigger' : 'collider') + ' is disabled.');
            return null;
        }
        if (relative.shear > 1e-6) {
            warn(path, 'The node is sheared: the shape keeps its axes.');
        }
        if (geometry.shape !== undefined) {
            const shape = result.shapes[geometry.shape];
            if (!Number.isInteger(geometry.shape) || !shape) {
                error(path + '/geometry/shape', 'The shape does not exist.');
                return null;
            }
            if (shape.unknown) {
                return null;
            }
            out.shape = scaledShape(shape, relative.s, path, warn);
        } else {
            const mesh = result.meshes[geometry.mesh];
            if (!Number.isInteger(geometry.mesh) || !mesh) {
                error(path + '/geometry/mesh', 'The mesh does not exist.');
                return null;
            }
            out.mesh = geometry.mesh;
            const triangles = mesh.primitives.some(function (p) { return p.triangles; });
            if (!out.convexHull && !triangles) {
                error(path + '/geometry/mesh', 'A mesh collider needs triangles.');
                return null;
            }
            if (!out.convexHull && node.body !== -1 && !trigger) {
                warn(path, 'A triangle mesh on a moving body: Havok and most engines collide such meshes only with convex shapes.');
            }
            out.shape = { type: out.convexHull ? 'hull' : 'mesh', scale: relative.s.slice() };
        }
        return out;
    }

    // An implicit shape with the scale of its node: sizes take the absolute
    // scale; a scale that a shape cannot take exactly is approximated.
    function scaledShape(shape, s, path, warn) {
        const out = Object.assign({}, shape);
        const uniform = Math.abs(s[0] - s[1]) < 1e-6 && Math.abs(s[1] - s[2]) < 1e-6;
        if (shape.type === 'box') {
            out.size = [shape.size[0] * s[0], shape.size[1] * s[1], shape.size[2] * s[2]];
        } else if (shape.type === 'sphere') {
            if (!uniform) {
                warn(path, 'A sphere with an uneven scale is not an ellipsoid here: it takes the largest scale.');
            }
            out.radius = shape.radius * Math.max(s[0], s[1], s[2]);
        } else if (shape.type === 'capsule' || shape.type === 'cylinder') {
            if (Math.abs(s[0] - s[2]) > 1e-6) {
                warn(path, 'A ' + shape.type + ' with different X and Z scales keeps a round section: it takes the larger.');
            }
            const r = Math.max(s[0], s[2]);
            out.height = shape.height * s[1];
            out.radiusTop = shape.radiusTop * r;
            out.radiusBottom = shape.radiusBottom * r;
        } else if (shape.type === 'plane') {
            if (shape.sizeX !== undefined) out.sizeX = shape.sizeX * s[0];
            if (shape.sizeZ !== undefined) out.sizeZ = shape.sizeZ * s[2];
        }
        return out;
    }

    function readTrigger(node, relative, path, result, error, warn) {
        const entry = node.ext.trigger;
        if (entry.geometry && entry.nodes) {
            error(path, 'A trigger has either a geometry or nodes.');
            return;
        }
        if (entry.nodes) {
            if (entry.collisionFilter !== undefined) {
                error(path + '/collisionFilter', 'A compound trigger takes the filters of its nodes.');
            }
            const parts = [];
            for (const index of entry.nodes) {
                let ancestor = result.nodes[index];
                while (ancestor && ancestor.index !== node.index) {
                    ancestor = ancestor.parent === -1 ? null : result.nodes[ancestor.parent];
                }
                if (!ancestor || index === node.index || !result.nodes[index].ext || !result.nodes[index].ext.trigger) {
                    error(path + '/nodes', 'Each node of a compound trigger is below it and has a trigger.');
                    continue;
                }
                parts.push(index);
            }
            result.triggers.push({ index: result.triggers.length, node: node.index, name: node.name, body: node.body, compound: parts, trigger: true });
            return;
        }
        if (!entry.geometry) {
            error(path, 'A trigger has a geometry or nodes.');
            return;
        }
        const trigger = readGeometryUser(entry, node, relative, path, result, error, warn, true);
        if (trigger) {
            result.triggers.push(trigger);
        }
    }

    // The compound trigger, if any, that a trigger node is a part of.
    function triggerOwner(result, triggerIndex) {
        const node = result.triggers[triggerIndex].node;
        const owner = result.triggers.find(function (t) { return t.compound && t.compound.indexOf(node) >= 0; });
        return owner ? owner.index : triggerIndex;
    }

    // ---- Joints ----
    function readDescription(entry, path, error, warn) {
        const out = { name: entry.name, limits: [], drives: [] };
        (entry.limits || []).forEach(function (limit, i) {
            const p = path + '/limits/' + i;
            const linear = limit.linearAxes, angular = limit.angularAxes;
            if ((linear === undefined) === (angular === undefined)) {
                error(p, 'A limit has either linearAxes or angularAxes.');
                return;
            }
            const axes = linear || angular;
            if (!Array.isArray(axes) || axes.length < 1 || axes.length > 3 || !axes.every(function (a) { return a === 0 || a === 1 || a === 2; })) {
                error(p, 'The axes of a limit are one to three of 0, 1 and 2.');
                return;
            }
            if (new Set(axes).size !== axes.length) {
                error(p, 'An axis is listed twice.');
                return;
            }
            if (limit.min !== undefined && limit.max !== undefined && limit.min > limit.max) {
                error(p, 'The min of a limit is above its max.');
                return;
            }
            if (limit.stiffness !== undefined && !(limit.stiffness >= 0)) {
                error(p + '/stiffness', 'The stiffness is not below zero.');
            }
            out.limits.push({
                kind: linear ? 'linear' : 'angular', axes: axes.slice().sort(), min: limit.min, max: limit.max,
                stiffness: limit.stiffness, damping: limit.damping || 0
            });
        });
        (entry.drives || []).forEach(function (drive, i) {
            const p = path + '/drives/' + i;
            if (drive.type !== 'linear' && drive.type !== 'angular') {
                warn(p, 'A drive of type ' + drive.type + ' is not known; it is ignored.');
                return;
            }
            if (drive.mode !== 'force' && drive.mode !== 'acceleration') {
                warn(p, 'A drive of mode ' + drive.mode + ' is not known; it is ignored.');
                return;
            }
            if (!(drive.axis === 0 || drive.axis === 1 || drive.axis === 2)) {
                error(p + '/axis', 'The axis of a drive is 0, 1 or 2.');
                return;
            }
            if ((drive.positionTarget === undefined) !== (drive.stiffness === undefined)) {
                error(p, 'A drive has positionTarget and stiffness together.');
            }
            if ((drive.velocityTarget === undefined) !== (drive.damping === undefined)) {
                error(p, 'A drive has velocityTarget and damping together.');
            }
            out.drives.push({
                type: drive.type, mode: drive.mode, axis: drive.axis,
                maxForce: drive.maxForce === undefined ? Infinity : drive.maxForce,
                positionTarget: drive.positionTarget || 0, velocityTarget: drive.velocityTarget || 0,
                stiffness: drive.stiffness || 0, damping: drive.damping || 0
            });
        });
        return out;
    }

    // The static colliders that the frame of a joint without a body is part
    // of: those below the nearest node, from the frame up, that has static
    // colliders in its tree (not counting the trees of moving bodies). A
    // joint with enableCollision false does not collide with them.
    function staticPiece(node, result) {
        const below = function (top, n) {
            for (let at = n; at; at = at.parent === -1 ? null : result.nodes[at.parent]) {
                if (at === top) {
                    return true;
                }
            }
            return false;
        };
        for (let top = node; top; top = top.parent === -1 ? null : result.nodes[top.parent]) {
            const found = result.colliders.filter(function (c) {
                return c.body === -1 && below(top, result.nodes[c.node]);
            }).map(function (c) { return c.index; });
            if (found.length) {
                return found;
            }
        }
        return [];
    }

    function readJoint(node, path, result, error, warn) {
        const entry = node.ext.joint;
        const other = result.nodes[entry.connectedNode];
        if (!Number.isInteger(entry.connectedNode) || !other) {
            error(path + '/connectedNode', 'The connected node does not exist.');
            return;
        }
        const description = result.descriptions[entry.joint];
        if (!Number.isInteger(entry.joint) || !description) {
            error(path + '/joint', 'The joint description does not exist.');
            return;
        }
        if (node.body === other.body) {
            warn(path, 'Both frames of the joint belong to the same body (or both to none): it does nothing.');
            return;
        }
        // Each frame in the space of its body, or of the world (-1).
        const frame = function (n) {
            const base = n.body === -1 ? { t: [0, 0, 0], r: [0, 0, 0, 1] } : result.bodies[n.body].pose;
            return relativePose(base, n.pose);
        };
        result.joints.push({
            index: result.joints.length, node: node.index, connectedNode: other.index, name: node.name,
            bodyA: node.body, bodyB: other.body, frameA: frame(node), frameB: frame(other),
            staticA: node.body === -1 ? staticPiece(node, result) : [], staticB: other.body === -1 ? staticPiece(other, result) : [],
            description: entry.joint, limits: description.limits, drives: description.drives.map(function (d) { return Object.assign({}, d); }),
            enableCollision: !!entry.enableCollision
        });
        const gap = V.length(V.sub(node.pose.t, other.pose.t));
        if (gap > 1e-4) {
            warn(path, 'The frames of the joint start ' + (gap * 1000).toFixed(1) + ' mm apart; the joint pulls them together.');
        }
    }

    const api = {
        load: load,
        parse: parse,
        filtersCollide: filtersCollide,
        contactValues: contactValues,
        triggerOwner: triggerOwner,
        relativePose: relativePose,
        composePose: composePose,
        V: V, Q: Q, M: M
    };
    return api;
})();
