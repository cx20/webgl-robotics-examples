// Sorting logic of the cell: fruit feed, classification, suction model and the
// pick-and-place cycle of the robot with conveyor tracking.
// Lengths are in metres, speeds in m/s, masses in kg and forces in N.
// Positions are plain { x, y, z } objects; the belt runs along +x.
const Sorting = (function () {
    const KINDS = [
        { key: 'apple', name: 'Apple', color: '#c8323c', diameter: 0.090, mass: 0.20 },
        { key: 'orange', name: 'Orange', color: '#f08c1e', diameter: 0.084, mass: 0.18 },
        { key: 'lime', name: 'Lime', color: '#6aa52d', diameter: 0.066, mass: 0.11 }
    ];
    // One fruit in four is undersized: this share of the diameter of its kind.
    const UNDERSIZED_SHARE = 0.25;
    const UNDERSIZED_DIAMETER = 0.72;
    // The camera accepts a fruit from this share of the diameter of its kind.
    const ACCEPT_DIAMETER = 0.85;
    // Largest lateral offset of a fruit from the centre line of the belt.
    const LATERAL_RANGE = 0.15;
    const SCENARIOS = [
        { key: 'normal', name: 'Normal', beltSpeed: 0.15, tracking: true, vacuum: 20 },
        { key: 'fast-belt', name: 'Fast belt', beltSpeed: 0.40, tracking: true, vacuum: 20 },
        { key: 'no-tracking', name: 'No conveyor tracking', beltSpeed: 0.15, tracking: false, vacuum: 20 },
        { key: 'weak-vacuum', name: 'Weak vacuum', beltSpeed: 0.15, tracking: true, vacuum: 5 }
    ];
    // Suction cup: lip diameter, share of the vacuum that the seal keeps, and
    // the friction that carries a load across the cup axis.
    const CUP_DIAMETER = 0.03;
    const CUP_SEAL = 0.9;
    const CUP_FRICTION = 0.8;
    // Timing of the pick-and-place cycle.
    const MOVE_MIN_SECONDS = 0.18;
    // A new move takes this long to run out the speed of the move before it.
    const BLEND_SECONDS = 0.15;
    const DESCEND_SECONDS = 0.25;
    const SEAL_SECONDS = 0.12;
    const RELEASE_SECONDS = 0.12;
    // A fruit is only started on if it can be gripped this far before the
    // end of the pick window.
    const WINDOW_MARGIN = 0.02;

    function kind(key) {
        return KINDS.find(function (entry) { return entry.key === key; });
    }

    // Deterministic sequence of fruit for a seed.
    function createFeed(seed) {
        let state = seed >>> 0;
        function random() {
            state = (1664525 * state + 1013904223) >>> 0;
            return state / 4294967296;
        }
        return function () {
            const entry = KINDS[Math.floor(random() * KINDS.length)];
            const scale = random() < UNDERSIZED_SHARE ? UNDERSIZED_DIAMETER : 1;
            return {
                kind: entry.key,
                diameter: entry.diameter * scale,
                mass: entry.mass * scale * scale * scale,
                lateral: (random() - 0.5) * 2 * LATERAL_RANGE
            };
        };
    }

    // What the camera decides from the color and the diameter of a fruit.
    function classify(kindKey, diameter) {
        return { kind: kindKey, accept: diameter >= ACCEPT_DIAMETER * kind(kindKey).diameter };
    }

    // Largest force the cup can hold at a vacuum level in kPa.
    function suctionCapacity(vacuum) {
        return vacuum * 1000 * CUP_SEAL * Math.PI * CUP_DIAMETER * CUP_DIAMETER / 4;
    }

    // Holding force that a fruit needs under the acceleration of the tool:
    // its weight and vertical inertia along the cup axis, and its horizontal
    // inertia carried by friction at the cup lip.
    function holdingForce(mass, acceleration, gravity) {
        const axial = Math.max(0, mass * (gravity + acceleration.y));
        const shear = mass * Math.hypot(acceleration.x, acceleration.z);
        return axial + shear / CUP_FRICTION;
    }

    function smootherstep(t) {
        const x = Math.min(Math.max(t, 0), 1);
        return x * x * x * (x * (6 * x - 15) + 10);
    }

    function distance(a, b) {
        return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
    }

    // Plans the motion of the platform centre. `layout` describes the cell:
    //   ready            where the robot waits for fruit
    //   windowStart/End  pick window along the belt
    //   overrun          how far past the window the cup may follow a fruit
    //   cameraX          where the camera sees a fruit
    //   hover            height above the grasp point before the descent
    //   travelHeight     height of the moves between belt and bins
    //   graspHeight(d)   platform height that puts the cup on a fruit of diameter d
    //   bins             { kind: { x, z } } drop points
    class Controller {
        constructor(layout, start) {
            this.layout = layout;
            this.position = { x: start.x, y: start.y, z: start.z };
            this.velocity = { x: 0, y: 0, z: 0 };
            this.acceleration = { x: 0, y: 0, z: 0 };
            this.peakSpeed = 1.2;
            this.tracking = true;
            this.phase = 'WAIT';
            this.vacuum = false;
            this.holding = false;
            this.queue = [];
            this.target = null;
            this.move = null;
            this.timer = 0;
            this.cycleStart = 0;
            this.time = 0;
            // Belt travel that the commanded position belongs to.
            this.travel = 0;
            this.cycleSeconds = [];
            this.goTo(layout.ready, null);
        }

        // A fruit that the camera has seen. `travel` is the belt travel at
        // the moment the fruit crossed the camera line.
        detect(id, kindKey, diameter, lateral, travel) {
            const decision = classify(kindKey, diameter);
            const entry = { id: id, kind: decision.kind, accept: decision.accept,
                diameter: diameter, lateral: lateral, travel: travel,
                status: decision.accept ? 'queued' : 'rejected' };
            this.queue.push(entry);
            return entry;
        }

        // Where a detected fruit is now, from the belt travel since the camera.
        predict(entry, travel) {
            return this.layout.cameraX + travel - entry.travel;
        }

        // Starts a quintic move to `goal`. The current velocity runs out at
        // the start of the move, so a move can follow another one without a
        // stop. With a `belt` the goal rides on it: the move is planned
        // relative to the belt, and the belt travel since the start is added.
        goTo(goal, belt, seconds) {
            const rate = { x: this.velocity.x - (belt ? belt.speed : 0),
                y: this.velocity.y, z: this.velocity.z };
            // The goal is given for the current belt travel; the commanded
            // position still belongs to the travel of the previous step.
            const lead = belt ? belt.travel - this.travel : 0;
            this.move = {
                from: { x: this.position.x, y: this.position.y, z: this.position.z },
                rate: rate,
                to: { x: goal.x - lead, y: goal.y, z: goal.z },
                seconds: seconds || Math.max(MOVE_MIN_SECONDS,
                    1.875 * distance(this.position, goal) / this.peakSpeed),
                elapsed: 0,
                frame: Boolean(belt),
                travel: this.travel
            };
        }

        get moving() {
            return this.move.elapsed < this.move.seconds;
        }

        // Platform position that puts the cup on a fruit at belt position x.
        graspPoint(entry, x, lift) {
            return { x: x, y: this.layout.graspHeight(entry.diameter) + lift, z: entry.lateral };
        }

        // Picks the next fruit: the one furthest along the belt that can
        // still be gripped inside the pick window.
        choose(belt) {
            const layout = this.layout;
            let best = null;
            for (const entry of this.queue) {
                if (entry.status !== 'queued') {
                    continue;
                }
                const x = this.predict(entry, belt.travel);
                const hover = this.graspPoint(entry, x, layout.hover);
                const seconds = Math.max(MOVE_MIN_SECONDS,
                    1.875 * distance(this.position, hover) / this.peakSpeed) +
                    DESCEND_SECONDS;
                const grasp = x + (this.tracking ? belt.speed * seconds : 0);
                if (grasp > layout.windowEnd - WINDOW_MARGIN) {
                    // Out of reach before the cup could be on it.
                    entry.status = 'missed';
                } else if (grasp >= layout.windowStart && (!best || x > best.x)) {
                    best = { entry: entry, x: x, hover: hover };
                }
            }
            if (!best) {
                return false;
            }
            this.target = best.entry;
            this.target.status = 'target';
            this.phase = 'APPROACH';
            this.cycleStart = this.time;
            this.goTo(best.hover, this.tracking ? belt : null);
            return true;
        }

        // Straight up to the travel height, letting the belt speed of the
        // tool run out.
        lift() {
            const rise = this.layout.travelHeight - this.position.y;
            const seconds = Math.max(MOVE_MIN_SECONDS, 1.875 * rise / this.peakSpeed);
            this.phase = 'LIFT';
            this.goTo({ x: this.position.x + this.velocity.x * Math.min(seconds, BLEND_SECONDS) / 2,
                y: this.layout.travelHeight, z: this.position.z }, null, seconds);
        }

        // Advances the cycle by one step.
        //   belt      { travel, speed }
        //   sealed    the cup has gripped the target fruit
        //   lost      the held fruit came off the cup
        // Returns an event name or null:
        //   'failed'    the cup found no fruit under it
        //   'abandoned' the belt carried the fruit out of reach first
        //   'dropped'   the held fruit was lost on the way
        //   'released'  the fruit was let go over its bin
        update(dt, belt, sealed, lost) {
            let event = null;
            const layout = this.layout;
            this.time += dt;
            if (this.holding && lost) {
                this.holding = false;
                this.vacuum = false;
                this.target.status = 'dropped';
                this.target = null;
                this.phase = 'WAIT';
                event = 'dropped';
            }
            // A belt that speeds up can carry the target out of reach before
            // the cup is on it.
            if (!this.holding && this.position.x > layout.windowEnd + layout.overrun &&
                ['APPROACH', 'DESCEND', 'SEAL'].includes(this.phase)) {
                this.vacuum = false;
                this.target.status = 'missed';
                this.target = null;
                event = 'abandoned';
                this.lift();
            }
            if (this.phase === 'WAIT') {
                if (!this.choose(belt) && !this.moving &&
                    distance(this.position, layout.ready) > 1e-6) {
                    this.goTo(layout.ready, null);
                }
            } else if (this.phase === 'APPROACH' && !this.moving) {
                this.phase = 'DESCEND';
                this.vacuum = true;
                // The commanded position rides on the belt already.
                this.goTo({ x: this.position.x + (this.move.frame ? belt.travel - this.travel : 0),
                    y: this.position.y - layout.hover, z: this.position.z },
                    this.move.frame ? belt : null, DESCEND_SECONDS);
            } else if (this.phase === 'DESCEND' && !this.moving) {
                this.phase = 'SEAL';
                this.timer = 0;
            } else if (this.phase === 'SEAL') {
                this.timer += dt;
                if (sealed) {
                    this.holding = true;
                    this.target.status = 'held';
                } else if (this.timer >= SEAL_SECONDS) {
                    this.vacuum = false;
                    this.target.status = 'failed';
                    this.target = null;
                    event = 'failed';
                }
                if (this.holding || event) {
                    this.lift();
                }
            } else if (this.phase === 'LIFT' && !this.moving) {
                if (this.holding) {
                    const bin = layout.bins[this.target.kind];
                    this.phase = 'CARRY';
                    this.goTo({ x: bin.x, y: layout.travelHeight, z: bin.z }, null);
                } else {
                    this.phase = 'WAIT';
                }
            } else if (this.phase === 'CARRY' && !this.moving) {
                this.phase = 'RELEASE';
                this.vacuum = false;
                this.timer = 0;
            } else if (this.phase === 'RELEASE') {
                this.timer += dt;
                if (this.timer >= RELEASE_SECONDS) {
                    this.holding = false;
                    this.target.status = 'sorted';
                    this.target = null;
                    this.cycleSeconds.push(this.time - this.cycleStart);
                    this.phase = 'WAIT';
                    event = 'released';
                }
            }
            this.advance(dt, belt);
            return event;
        }

        // Moves the commanded position along the current move.
        advance(dt, belt) {
            const move = this.move;
            const previous = this.position;
            const before = this.velocity;
            move.elapsed = Math.min(move.seconds, move.elapsed + dt);
            const progress = move.elapsed / move.seconds;
            // The initial rate decays linearly to zero at the start of the move.
            const settle = Math.min(move.seconds, BLEND_SECONDS);
            const settling = Math.min(move.elapsed, settle);
            const coast = settling * (1 - settling / (2 * settle));
            const blend = smootherstep(progress);
            const next = {};
            for (const axis of ['x', 'y', 'z']) {
                const from = move.from[axis] + move.rate[axis] * coast;
                next[axis] = from + (move.to[axis] - from) * blend;
            }
            if (move.frame) {
                next.x += belt.travel - move.travel;
            }
            this.travel = belt.travel;
            this.position = next;
            this.velocity = { x: (next.x - previous.x) / dt, y: (next.y - previous.y) / dt,
                z: (next.z - previous.z) / dt };
            this.acceleration = { x: (this.velocity.x - before.x) / dt,
                y: (this.velocity.y - before.y) / dt, z: (this.velocity.z - before.z) / dt };
        }
    }

    return {
        KINDS: KINDS,
        SCENARIOS: SCENARIOS,
        CUP_DIAMETER: CUP_DIAMETER,
        kind: kind,
        createFeed: createFeed,
        classify: classify,
        suctionCapacity: suctionCapacity,
        holdingForce: holdingForce,
        smootherstep: smootherstep,
        Controller: Controller
    };
})();
