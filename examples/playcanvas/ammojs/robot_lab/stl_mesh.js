// Binary STL files of the Robot Lab sample. Nothing here knows the renderer
// or the physics engine.
const StlMesh = (function () {
    // A binary STL: an 80-byte header, the triangle count, then 50 bytes per
    // triangle (normal, three corners, attribute). The file normals are not
    // used. Returns the corners as one Float32Array of x, y, z in the frame
    // of the file, three corners per triangle, unshared.
    function parse(buffer, name) {
        const view = new DataView(buffer);
        if (buffer.byteLength < 84) {
            throw new Error('Not a binary STL file: ' + name);
        }
        const count = view.getUint32(80, true);
        if (buffer.byteLength !== 84 + 50 * count) {
            throw new Error('Not a binary STL file: ' + name);
        }
        const positions = new Float32Array(count * 9);
        for (let i = 0; i < count; i++) {
            for (let v = 0; v < 9; v++) {
                positions[i * 9 + v] = view.getFloat32(84 + 50 * i + 12 + 4 * v, true);
            }
        }
        return { positions: positions, triangles: count };
    }

    // Smooth shading: each corner gets the area-weighted mean of the face
    // normals of the corners at the same place whose faces turn less than
    // about 40 degrees from its own face (cosine 0.76), so creases stay sharp.
    // flat holds the face normal at each corner.
    function smoothNormals(positions, flat) {
        const corners = positions.length / 3, triangles = corners / 3;
        const area = new Float32Array(triangles);
        for (let i = 0; i < triangles; i++) {
            const k = i * 9;
            const e1 = [positions[k + 3] - positions[k], positions[k + 4] - positions[k + 1], positions[k + 5] - positions[k + 2]];
            const e2 = [positions[k + 6] - positions[k], positions[k + 7] - positions[k + 1], positions[k + 8] - positions[k + 2]];
            area[i] = Math.hypot(e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]);
        }
        const groups = new Map();
        for (let c = 0; c < corners; c++) {
            const key = Math.round(positions[c * 3] * 2e4) + ',' + Math.round(positions[c * 3 + 1] * 2e4) + ',' +
                Math.round(positions[c * 3 + 2] * 2e4);
            if (!groups.has(key)) {
                groups.set(key, []);
            }
            groups.get(key).push(c);
        }
        const normals = new Float32Array(corners * 3);
        for (const list of groups.values()) {
            for (const c of list) {
                let x = 0, y = 0, z = 0;
                for (const d of list) {
                    if (flat[c * 3] * flat[d * 3] + flat[c * 3 + 1] * flat[d * 3 + 1] + flat[c * 3 + 2] * flat[d * 3 + 2] < 0.76) {
                        continue;
                    }
                    const w = area[(d / 3) | 0];
                    x += flat[d * 3] * w;
                    y += flat[d * 3 + 1] * w;
                    z += flat[d * 3 + 2] * w;
                }
                const l = Math.hypot(x, y, z) || 1;
                normals[c * 3] = x / l;
                normals[c * 3 + 1] = y / l;
                normals[c * 3 + 2] = z / l;
            }
        }
        return normals;
    }

    return Object.freeze({ parse: parse, smoothNormals: smoothNormals });
})();
