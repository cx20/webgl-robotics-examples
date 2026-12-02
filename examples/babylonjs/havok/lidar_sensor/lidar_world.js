// The hall of the LiDAR Sensor sample as numbers, without Babylon.js or Havok.
//
// The sample builds its Havok bodies from the shapes below. The geometry
// functions (raycast, distanceToSurface, outline) are the reference that the
// tests and the map-quality readout compare the sensor and the map with. The
// sensor itself never uses them: it casts its rays in Havok.
//
// Plan coordinates are the x and z of the scene, in metres. A heading of 0
// looks along -Z and direction(heading) is (-sin, -cos), as in the Mobile
// Robot sample. A box with yaw has its width along (cos yaw, -sin yaw), which
// is a turn of the Babylon.js mesh about Y by yaw.
const LidarWorld = (function () {
    const hall = { width: 10, depth: 9, wallThickness: 0.2, wallHeight: 1.0 };
    const halfX = hall.width / 2;
    const halfZ = hall.depth / 2;
    const t = hall.wallThickness;

    const shapes = [
        { name: 'wall-far', type: 'box', x: 0, z: -halfZ - t / 2, width: hall.width + 2 * t, depth: t, yaw: 0, height: hall.wallHeight },
        { name: 'wall-near', type: 'box', x: 0, z: halfZ + t / 2, width: hall.width + 2 * t, depth: t, yaw: 0, height: hall.wallHeight },
        { name: 'wall-left', type: 'box', x: -halfX - t / 2, z: 0, width: t, depth: hall.depth, yaw: 0, height: hall.wallHeight },
        { name: 'wall-right', type: 'box', x: halfX + t / 2, z: 0, width: t, depth: hall.depth, yaw: 0, height: hall.wallHeight },
        // A rack in the middle, which the route goes around.
        { name: 'rack', type: 'box', x: 0, z: 0, width: 1.2, depth: 0.8, yaw: 0, height: 1.0 },
        // A round pillar that stands in the way of the second leg. Its side is
        // upright from the floor to `height`; above that it ends in a dome.
        { name: 'pillar', type: 'cylinder', x: 0, z: -3.3, radius: 0.35, height: 1.0 },
        // A wall across a corner, at 45 deg to the walls of the hall.
        { name: 'corner', type: 'box', x: 4.5, z: -4.0, width: 1.7, depth: 0.2, yaw: -Math.PI / 4, height: 1.0 },
        // A crate that can be pushed. It starts beside the third leg.
        { name: 'crate', type: 'box', x: 4.55, z: 0.3, width: 0.6, depth: 0.6, yaw: 0, height: 0.8, movable: true, mass: 2 }
    ];

    // The route: once around the rack, back to the start.
    const start = { x: -3.3, z: 2.6, yaw: 0 };
    const route = [
        { x: -3.3, z: -2.6 },
        { x: 3.3, z: -2.6 },
        { x: 3.3, z: 2.6 },
        { x: -3.3, z: 2.6 }
    ];

    function direction(heading) {
        return { x: -Math.sin(heading), z: -Math.cos(heading) };
    }

    // The shapes with one of them at another place: the crate where Havok has it.
    function shapesWith(name, pose) {
        return shapes.map(function (shape) {
            return shape.name === name ? Object.assign({}, shape, pose) : shape;
        });
    }

    function toLocal(shape, x, z) {
        const cos = Math.cos(shape.yaw || 0);
        const sin = Math.sin(shape.yaw || 0);
        const dx = x - shape.x;
        const dz = z - shape.z;
        return { u: dx * cos - dz * sin, v: dx * sin + dz * cos };
    }

    function rayBox(shape, origin, dir, limit) {
        const o = toLocal(shape, origin.x, origin.z);
        const e = toLocal(shape, origin.x + dir.x, origin.z + dir.z);
        const d = { u: e.u - o.u, v: e.v - o.v };
        const half = { u: shape.width / 2, v: shape.depth / 2 };
        let enter = -Infinity;
        let leave = Infinity;
        let normal = null;
        for (const axis of ['u', 'v']) {
            if (Math.abs(d[axis]) < 1e-12) {
                if (Math.abs(o[axis]) > half[axis]) {
                    return null;
                }
                continue;
            }
            const a = (-half[axis] - o[axis]) / d[axis];
            const b = (half[axis] - o[axis]) / d[axis];
            const near = Math.min(a, b);
            if (near > enter) {
                enter = near;
                normal = axis;
            }
            leave = Math.min(leave, Math.max(a, b));
        }
        if (enter > leave || enter < 0 || enter > limit) {
            return null;
        }
        // The cosine of the angle between the ray and the normal of the face.
        return { distance: enter, cosine: Math.abs(d[normal]), name: shape.name };
    }

    function rayCylinder(shape, origin, dir, limit) {
        const ox = origin.x - shape.x;
        const oz = origin.z - shape.z;
        const b = ox * dir.x + oz * dir.z;
        const c = ox * ox + oz * oz - shape.radius * shape.radius;
        const root = b * b - c;
        if (root < 0) {
            return null;
        }
        const distance = -b - Math.sqrt(root);
        if (distance < 0 || distance > limit) {
            return null;
        }
        const nx = (ox + dir.x * distance) / shape.radius;
        const nz = (oz + dir.z * distance) / shape.radius;
        return { distance: distance, cosine: Math.abs(nx * dir.x + nz * dir.z), name: shape.name };
    }

    // The first surface that a ray from origin along the heading meets, or
    // null within the limit.
    function raycast(origin, heading, limit, list) {
        const dir = direction(heading);
        let best = null;
        for (const shape of list || shapes) {
            const hit = shape.type === 'cylinder'
                ? rayCylinder(shape, origin, dir, limit) : rayBox(shape, origin, dir, limit);
            if (hit && (!best || hit.distance < best.distance)) {
                best = hit;
            }
        }
        return best;
    }

    // The distance from a point to the nearest surface of a shape.
    function distanceToSurface(x, z, list) {
        let best = Infinity;
        for (const shape of list || shapes) {
            let distance;
            if (shape.type === 'cylinder') {
                distance = Math.abs(Math.hypot(x - shape.x, z - shape.z) - shape.radius);
            } else {
                const p = toLocal(shape, x, z);
                const du = Math.abs(p.u) - shape.width / 2;
                const dv = Math.abs(p.v) - shape.depth / 2;
                distance = du > 0 || dv > 0
                    ? Math.hypot(Math.max(du, 0), Math.max(dv, 0)) : Math.min(-du, -dv);
            }
            best = Math.min(best, distance);
        }
        return best;
    }

    function inside(shape, x, z, margin) {
        if (shape.type === 'cylinder') {
            return Math.hypot(x - shape.x, z - shape.z) < shape.radius - margin;
        }
        const p = toLocal(shape, x, z);
        return Math.abs(p.u) < shape.width / 2 - margin && Math.abs(p.v) < shape.depth / 2 - margin;
    }

    // Points on the surfaces, one every `spacing`, that a sensor on the route
    // can see: within the range, and not flatter than the grazing limit.
    function outline(spacing, range, grazing, list) {
        const all = list || shapes;
        const candidates = [];
        for (const shape of all) {
            if (shape.type === 'cylinder') {
                const count = Math.ceil(2 * Math.PI * shape.radius / spacing);
                for (let i = 0; i < count; i++) {
                    const angle = 2 * Math.PI * i / count;
                    candidates.push({ x: shape.x + shape.radius * Math.cos(angle),
                        z: shape.z + shape.radius * Math.sin(angle), name: shape.name });
                }
                continue;
            }
            const cos = Math.cos(shape.yaw || 0);
            const sin = Math.sin(shape.yaw || 0);
            const add = function (u, v) {
                candidates.push({ x: shape.x + u * cos + v * sin, z: shape.z - u * sin + v * cos, name: shape.name });
            };
            const nu = Math.ceil(shape.width / spacing);
            const nv = Math.ceil(shape.depth / spacing);
            for (let i = 0; i <= nu; i++) {
                add(-shape.width / 2 + shape.width * i / nu, -shape.depth / 2);
                add(-shape.width / 2 + shape.width * i / nu, shape.depth / 2);
            }
            for (let i = 1; i < nv; i++) {
                add(-shape.width / 2, -shape.depth / 2 + shape.depth * i / nv);
                add(shape.width / 2, -shape.depth / 2 + shape.depth * i / nv);
            }
        }
        const viewpoints = [];
        let from = start;
        for (const to of route) {
            const length = Math.hypot(to.x - from.x, to.z - from.z);
            for (let s = 0; s < length; s += 0.5) {
                viewpoints.push({ x: from.x + (to.x - from.x) * s / length, z: from.z + (to.z - from.z) * s / length });
            }
            from = to;
        }
        const limit = Math.cos(grazing);
        return candidates.filter(function (point) {
            if (Math.abs(point.x) > halfX + 1e-6 || Math.abs(point.z) > halfZ + 1e-6) {
                return false;
            }
            if (all.some(function (shape) { return inside(shape, point.x, point.z, 1e-6); })) {
                return false;
            }
            return viewpoints.some(function (view) {
                const dx = point.x - view.x;
                const dz = point.z - view.z;
                const distance = Math.hypot(dx, dz);
                if (distance > range) {
                    return false;
                }
                const hit = raycast(view, Math.atan2(-dx, -dz), range, all);
                return hit && hit.name === point.name && Math.abs(hit.distance - distance) < 0.02 &&
                    hit.cosine > limit;
            });
        });
    }

    return {
        hall: hall,
        shapes: shapes,
        start: start,
        route: route,
        direction: direction,
        shapesWith: shapesWith,
        raycast: raycast,
        distanceToSurface: distanceToSurface,
        outline: outline
    };
})();
