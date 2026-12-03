// RRT-Connect (Kuffner and LaValle, 2000), without Babylon.js or Havok and
// without knowing what it plans for: a configuration is an array of numbers,
// and whether one is free is asked of a function that is handed in.
//
// Two trees grow, one from the start and one from the goal. In each turn one
// tree takes a step toward a random configuration, and the other tree then
// goes toward the new node for as long as the way is free. When it gets
// there, the two branches are a path.
const RrtPlanner = (function () {
    // options: start, goal, limits [{ min, max }], weights (one per number),
    // step (how far a tree grows at once), resolution (how far apart an edge
    // is checked), collides(configuration), random() in [0, 1), maxIterations.
    function create(options) {
        const dimensions = options.start.length;
        const weights = options.weights || new Array(dimensions).fill(1);
        const trees = [[{ q: options.start.slice(), parent: -1 }], [{ q: options.goal.slice(), parent: -1 }]];
        const planner = {
            state: 'RUNNING', iterations: 0, trees: trees, path: null,
            failure: '', growing: 0
        };

        function distance(a, b) {
            let sum = 0;
            for (let i = 0; i < dimensions; i++) {
                const d = (a[i] - b[i]) * weights[i];
                sum += d * d;
            }
            return Math.sqrt(sum);
        }
        function toward(from, to, fraction) {
            return from.map(function (value, i) { return value + (to[i] - value) * fraction; });
        }
        // Whether the straight line from a free configuration to another is free.
        function edgeFree(a, b) {
            const pieces = Math.max(1, Math.ceil(distance(a, b) / options.resolution));
            for (let i = 1; i <= pieces; i++) {
                if (options.collides(toward(a, b, i / pieces))) {
                    return false;
                }
            }
            return true;
        }
        function nearest(tree, q) {
            let best = 0;
            let bestDistance = Infinity;
            for (let i = 0; i < tree.length; i++) {
                const d = distance(tree[i].q, q);
                if (d < bestDistance) {
                    bestDistance = d;
                    best = i;
                }
            }
            return best;
        }
        // One step of a tree toward q: 'reached', 'advanced' or 'trapped'.
        // options.shares can ask for shorter steps where a whole step is not
        // free, such as [1, 0.5, 0.25]. In the scenarios of this sample that
        // made the search slower, so a tree takes whole steps only.
        function extend(tree, q) {
            const from = nearest(tree, q);
            const d = distance(tree[from].q, q);
            for (const share of options.shares || [1]) {
                const reach = options.step * share;
                const target = d <= reach ? q.slice() : toward(tree[from].q, q, reach / d);
                if (edgeFree(tree[from].q, target)) {
                    tree.push({ q: target, parent: from });
                    return d <= reach ? 'reached' : 'advanced';
                }
            }
            return 'trapped';
        }
        function branch(tree, index) {
            const list = [];
            for (let i = index; i >= 0; i = tree[i].parent) {
                list.push(tree[i].q);
            }
            return list;
        }

        if (options.collides(options.start)) {
            planner.state = 'FAILED';
            planner.failure = 'The start is not free';
        } else if (options.collides(options.goal)) {
            planner.state = 'FAILED';
            planner.failure = 'The goal is not free';
        }

        // Does up to `count` turns, and returns the state.
        planner.step = function (count) {
            for (let n = 0; n < count && planner.state === 'RUNNING'; n++) {
                planner.iterations++;
                const a = trees[planner.growing];
                const b = trees[1 - planner.growing];
                const sample = options.limits.map(function (limit) {
                    return limit.min + (limit.max - limit.min) * options.random();
                });
                if (extend(a, sample) !== 'trapped') {
                    const target = a[a.length - 1].q;
                    let result = 'advanced';
                    while (result === 'advanced') {
                        result = extend(b, target);
                    }
                    if (result === 'reached') {
                        // The branch of the start tree, then that of the goal tree.
                        const first = branch(a, a.length - 1).reverse();
                        const second = branch(b, b.length - 1).slice(1);
                        const path = first.concat(second);
                        planner.path = planner.growing === 0 ? path : path.reverse();
                        planner.state = 'FOUND';
                        return planner.state;
                    }
                }
                planner.growing = 1 - planner.growing;
                if (planner.iterations >= options.maxIterations) {
                    planner.state = 'FAILED';
                    planner.failure = 'No path found in ' + options.maxIterations + ' turns';
                }
            }
            return planner.state;
        };
        planner.distance = distance;
        planner.edgeFree = edgeFree;
        planner.nodes = function () {
            return trees[0].length + trees[1].length;
        };
        return planner;
    }

    // Random numbers that are the same in every run (mulberry32).
    function random(seed) {
        let state = seed >>> 0;
        return function () {
            state = (state + 0x6D2B79F5) >>> 0;
            let value = state;
            value = Math.imul(value ^ (value >>> 15), value | 1);
            value ^= value + Math.imul(value ^ (value >>> 7), value | 61);
            return ((value ^ (value >>> 14)) >>> 0) / 4294967296;
        };
    }

    return { create: create, random: random };
})();
