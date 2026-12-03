// Whether the arm would touch something at given joint angles, worked out
// from boxes, without Babylon.js or Havok. This is the model that the planner
// has of the arm and of what stands around it. Whether the model is right is
// a question for the physics, and the tests ask it.
const CollisionModel = (function () {
    function axis(box, i) {
        return [box.rotation[i], box.rotation[3 + i], box.rotation[6 + i]];
    }
    function dot(a, b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    // The gap between two boxes by the separating axis theorem: the largest
    // gap along the 15 axes. It is negative when the boxes overlap. Where a
    // corner of one box is nearest to a corner or an edge of the other, the
    // true distance is larger than this.
    function separation(a, b) {
        const A = [axis(a, 0), axis(a, 1), axis(a, 2)];
        const B = [axis(b, 0), axis(b, 1), axis(b, 2)];
        const t = [b.center[0] - a.center[0], b.center[1] - a.center[1], b.center[2] - a.center[2]];
        let best = -Infinity;
        const test = function (L) {
            const length = Math.hypot(L[0], L[1], L[2]);
            if (length < 1e-9) {
                return;
            }
            let reach = 0;
            for (let i = 0; i < 3; i++) {
                reach += a.half[i] * Math.abs(dot(A[i], L)) + b.half[i] * Math.abs(dot(B[i], L));
            }
            best = Math.max(best, (Math.abs(dot(t, L)) - reach) / length);
        };
        for (let i = 0; i < 3; i++) {
            test(A[i]);
            test(B[i]);
        }
        for (let i = 0; i < 3; i++) {
            for (let j = 0; j < 3; j++) {
                test([A[i][1] * B[j][2] - A[i][2] * B[j][1], A[i][2] * B[j][0] - A[i][0] * B[j][2],
                    A[i][0] * B[j][1] - A[i][1] * B[j][0]]);
            }
        }
        return best;
    }

    // An obstacle { name, center, size } as a box. Obstacles stand square to
    // the axes of the scene.
    function obstacleBox(obstacle) {
        return {
            name: obstacle.name, center: obstacle.center, rotation: [1, 0, 0, 0, 1, 0, 0, 0, 1],
            half: [obstacle.size[0] / 2, obstacle.size[1] / 2, obstacle.size[2] / 2]
        };
    }

    function radius(box) {
        return Math.hypot(box.half[0], box.half[1], box.half[2]);
    }

    // The model for a list of obstacles. A pose collides when a body of the
    // arm is nearer than `margin` to an obstacle, or nearer than `selfMargin`
    // to a body of the arm that it can touch.
    function create(obstacles, margin, selfMargin) {
        const boxes = obstacles.map(obstacleBox);
        const radii = boxes.map(radius);
        const own = selfMargin === undefined ? 0.01 : selfMargin;
        const model = { margin: margin, checks: 0 };

        // The smallest gap of a pose: to an obstacle and inside the arm.
        function gaps(angles, stopBelow) {
            const bodies = ArmModel.boxes(angles);
            const result = { obstacle: Infinity, self: Infinity, body: '', against: '' };
            for (const body of bodies) {
                if (body.group === 0) {
                    continue;
                }
                const reach = radius(body);
                for (let i = 0; i < boxes.length; i++) {
                    const box = boxes[i];
                    const apart = Math.hypot(box.center[0] - body.center[0], box.center[1] - body.center[1],
                        box.center[2] - body.center[2]) - reach - radii[i];
                    if (apart > result.obstacle || stopBelow !== undefined && apart > stopBelow) {
                        continue;
                    }
                    const gap = separation(body, box);
                    if (gap < result.obstacle) {
                        result.obstacle = gap;
                        result.body = body.name;
                        result.against = box.name;
                        if (stopBelow !== undefined && gap < stopBelow) {
                            return result;
                        }
                    }
                }
            }
            for (let i = 0; i < bodies.length; i++) {
                for (let j = i + 1; j < bodies.length; j++) {
                    if (!ArmModel.touches[bodies[i].group].includes(bodies[j].group)) {
                        continue;
                    }
                    const gap = separation(bodies[i], bodies[j]);
                    if (gap < result.self) {
                        result.self = gap;
                        if (stopBelow !== undefined && gap < own) {
                            return result;
                        }
                    }
                }
            }
            return result;
        }

        model.collides = function (angles) {
            model.checks++;
            const result = gaps(angles, model.margin);
            return result.obstacle < model.margin || result.self < own;
        };
        // The gaps of a pose, for readouts and tests.
        model.gaps = function (angles) {
            return gaps(angles);
        };
        return model;
    }

    return { separation: separation, obstacleBox: obstacleBox, create: create };
})();
