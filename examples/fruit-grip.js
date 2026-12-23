// The fruit and the suction cup of the Fruit Sorting Robot, shared by the four
// stacks. Nothing here depends on a physics engine: the page builds the shapes
// and applies the forces. Lengths in m, masses in kg, forces in N.
//
// 1. A fruit has the moment of inertia of a solid sphere and two shapes. For the
//    belt and the bins it is a ball with 42 flat faces: it rests on a face and
//    rolls only when it is tilted over an edge. A perfect sphere rolls away
//    whenever the belt changes its speed. For the cup and for other fruit it is
//    the sphere inside those faces: a soft lip follows a round surface, and
//    fruit with flat faces would stand on each other in towers.
// 2. The lip of the cup is a ring of small balls that the sphere seats in. A
//    flat disc touches a sphere at one point and cannot keep it from tipping.
// 3. The vacuum pulls the fruit and the cup together with equal and opposite
//    forces. No joint holds the fruit.
const FruitGrip = (function () {
    // Ring through the centres of the lip balls, and their radius.
    const LIP = { radius: 0.015, tube: 0.0025, balls: 12 };
    // The area that the vacuum acts on is that of the ring. The seal keeps
    // this share of the vacuum.
    const EFFICIENCY = 0.9;
    // The pull builds up with this time constant (s).
    const RISE = 0.03;
    // Distances (m) between the lip and the fruit, where it is largest. The
    // cup stops at `standoff` and draws the fruit up from `reach`. The fruit is
    // seated below `seated`, and after that the seal breaks above `broken`.
    const GAP = { standoff: 0.004, reach: 0.007, seated: 0.001, broken: 0.004 };

    // 30 hexagons and 12 pentagons that all touch a sphere of radius 1, which
    // lies on a hexagon. They stand on the corners and on the middles of the
    // edges of an icosahedron. Havok thins out hulls with more points than
    // these 80, and a fruit then stood on a point instead of a face.
    function createShape() {
        const golden = (1 + Math.sqrt(5)) / 2;
        const corners = [];
        for (const one of [-1, 1]) {
            for (const other of [-golden, golden]) {
                corners.push([one, other, 0], [0, one, other], [other, 0, one]);
            }
        }
        const normals = corners.map(unit);
        for (let i = 0; i < corners.length; i++) {
            for (let j = i + 1; j < corners.length; j++) {
                const [a, b] = [corners[i], corners[j]];
                if (Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]) < 2.1) {
                    normals.push(unit([a[0] + b[0], a[1] + b[1], a[2] + b[2]]));
                }
            }
        }
        // The planes of three neighbouring faces meet in a point. It belongs to
        // the shape when no other plane cuts it off.
        const points = [];
        for (let i = 0; i < normals.length; i++) {
            for (let j = i + 1; j < normals.length; j++) {
                for (let k = j + 1; k < normals.length; k++) {
                    const point = meet(normals[i], normals[j], normals[k]);
                    if (point && normals.every(function (normal) { return dot(normal, point) < 1 + 1e-9; })) {
                        points.push(point);
                    }
                }
            }
        }
        // Corners of every face in order around its normal.
        const faces = normals.map(function (normal) {
            const ring = points.map(function (point, index) { return index; }).filter(function (index) {
                return dot(normal, points[index]) > 1 - 1e-9;
            });
            const first = points[ring[0]].map(function (value, axis) { return value - normal[axis]; });
            const second = cross(normal, first);
            return ring.sort(function (a, b) {
                return Math.atan2(dot(points[a], second), dot(points[a], first)) -
                    Math.atan2(dot(points[b], second), dot(points[b], first));
            });
        });
        return { points: points, faces: faces };
    }

    function dot(a, b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    function cross(a, b) {
        return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    }

    function unit(a) {
        const length = Math.sqrt(dot(a, a));
        return a.map(function (value) { return value / length; });
    }

    // Point at a distance of 1 along each of three normals.
    function meet(a, b, c) {
        const volume = dot(a, cross(b, c));
        if (Math.abs(volume) < 1e-3) {
            return null;
        }
        const [ab, bc, ca] = [cross(a, b), cross(b, c), cross(c, a)];
        return [0, 1, 2].map(function (axis) { return (ab[axis] + bc[axis] + ca[axis]) / volume; });
    }

    // Moment of inertia of a solid sphere.
    function inertia(mass, diameter) {
        return 0.4 * mass * diameter * diameter / 4;
    }

    const shape = createShape();
    // Centres of the lip balls, from the lowest point of the cup.
    const lipBalls = [];
    for (let i = 0; i < LIP.balls; i++) {
        const angle = 2 * Math.PI * i / LIP.balls;
        lipBalls.push({ x: LIP.radius * Math.cos(angle), y: LIP.tube, z: LIP.radius * Math.sin(angle) });
    }

    // Height of the ring above the centre of a seated fruit.
    function seatHeight(diameter) {
        const reach = diameter / 2 + LIP.tube;
        return Math.sqrt(reach * reach - LIP.radius * LIP.radius);
    }

    // Height of the lowest point of the cup above the belt, before it grips.
    function graspHeight(diameter) {
        return diameter / 2 + seatHeight(diameter) - LIP.tube + GAP.standoff;
    }

    // Largest distance between the lip and a fruit with its centre at `centre`.
    // `lip` is the lowest point of the cup, which points straight down.
    function gap(lip, centre, diameter) {
        const across = Math.hypot(centre.x - lip.x, centre.z - lip.z) + LIP.radius;
        return Math.hypot(across, lip.y + LIP.tube - centre.y) - LIP.tube - diameter / 2;
    }

    // Pull of the cup at a vacuum in kPa.
    function capacity(vacuum) {
        return vacuum * 1000 * EFFICIENCY * Math.PI * LIP.radius * LIP.radius;
    }

    // Pull that keeps a fruit in the lip while the tool accelerates, by
    // statics: the load through the centre of the fruit has to pass inside the
    // ring. The page shows it next to what happens and decides nothing by it.
    function needed(mass, diameter, acceleration, gravity) {
        return Math.max(0, mass * (gravity + acceleration.y) +
            mass * Math.hypot(acceleration.x, acceleration.z) * seatHeight(diameter) / LIP.radius);
    }

    // The vacuum in the cup. The page asks for the force in every step and
    // puts it on the fruit, upward through its centre, and its opposite on the
    // robot along the same line.
    class Suction {
        constructor() {
            this.release();
        }

        release() {
            this.fruit = null;
            this.level = 0;
            this.force = 0;
            this.seated = false;
        }

        // Whether the fruit is drawn up against the lip and held.
        get holding() {
            return this.seated && this.level > 0.9;
        }

        // Takes the nearest of `fruits` in reach when the cup is free;
        // place(fruit) gives the centre. Returns 'seated', 'broken' or null.
        update(dt, lip, vacuum, on, fruits, place) {
            let event = null;
            if (!on) {
                this.release();
                return null;
            }
            if (!this.fruit) {
                let nearest = GAP.reach;
                for (const fruit of fruits) {
                    const distance = gap(lip, place(fruit), fruit.diameter);
                    if (distance < nearest) {
                        nearest = distance;
                        this.fruit = fruit;
                    }
                }
            }
            if (!this.fruit) {
                return null;
            }
            const distance = gap(lip, place(this.fruit), this.fruit.diameter);
            if (distance > (this.seated ? GAP.broken : GAP.reach)) {
                event = this.seated ? 'broken' : null;
                this.release();
                return event;
            }
            if (!this.seated && distance < GAP.seated) {
                this.seated = true;
                event = 'seated';
            }
            this.level += (1 - this.level) * (1 - Math.exp(-dt / RISE));
            this.force = capacity(vacuum) * this.level;
            return event;
        }
    }

    return { LIP: LIP, GAP: GAP, shape: shape, inertia: inertia, lipBalls: lipBalls, seatHeight: seatHeight,
        graspHeight: graspHeight, gap: gap, capacity: capacity, needed: needed, Suction: Suction };
})();
