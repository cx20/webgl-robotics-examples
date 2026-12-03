// The scenarios of the RRT Motion Planning sample as numbers, without
// Babylon.js or Havok: what stands around the arm, and where the arm starts
// and where it is to go.
//
// Coordinates are those of the scene, in metres, with the arm on the origin.
// An obstacle is a box that stands square to the axes: { name, center, size }.
const PlanningWorld = (function () {
    const DEG = Math.PI / 180;
    // A point at a radius from the axis of the arm, at the base yaw `degrees`.
    function around(radius, degrees, height) {
        return [-radius * Math.cos(degrees * DEG), height, radius * Math.sin(degrees * DEG)];
    }
    function box(name, center, size) {
        return { name: name, center: center, size: size };
    }
    // The floor is an obstacle too.
    const floor = box('floor', [0, -0.5, 0], [12, 1, 12]);

    // A wall with an opening, across the reach of the arm: four boxes around
    // the opening, which is `width` (along Z) by `height`, with its middle at
    // the height `middle`.
    function wallWithWindow(x, width, height, middle) {
        const thick = 0.12;
        const span = 2.4;
        const top = 2.6;
        const low = middle - height / 2;
        const high = middle + height / 2;
        const side = (span - width) / 2;
        return [
            box('wall-below', [x, low / 2, 0], [thick, low, span]),
            box('wall-above', [x, (high + top) / 2, 0], [thick, top - high, span]),
            box('wall-left', [x, middle, -(width + side) / 2], [thick, height, side]),
            box('wall-right', [x, middle, (width + side) / 2], [thick, height, side])
        ];
    }

    const wallStart = around(1.3, -45, 1.0);
    const wallGoal = around(1.3, 45, 1.0);
    const beside = around(1.0, 60, 1.2);
    const through = [-1.45, 1.4, 0];
    const farThrough = [-1.6, 1.4, 0];
    const shelfStart = around(1.2, 30, 1.2);
    const inShelf = [0, 1.15, 1.5];

    // A shelf beside the arm, open toward it: two sides, a back and two
    // boards, with a compartment between the boards.
    function shelf(width, low, top, front, back) {
        const depth = back - front;
        const middle = (front + back) / 2;
        const height = top + 0.03;
        return [
            box('shelf-side-near', [-width / 2 - 0.03, height / 2, middle], [0.06, height, depth]),
            box('shelf-side-far', [width / 2 + 0.03, height / 2, middle], [0.06, height, depth]),
            box('shelf-back', [0, height / 2, back + 0.03], [width + 0.12, height, 0.06]),
            box('shelf-board-low', [0, low, middle], [width, 0.06, depth]),
            box('shelf-board-top', [0, top, middle], [width, 0.06, depth])
        ];
    }

    const scenarios = {
        // A wall between the start and the goal, along the reach of the arm.
        wall: {
            obstacles: [floor, box('wall', [-1.35, 0.75, 0], [1.7, 1.5, 0.12])],
            start: ArmModel.down(wallStart[0], wallStart[1], wallStart[2]),
            goal: ArmModel.down(wallGoal[0], wallGoal[1], wallGoal[2]),
            goalPoint: wallGoal, maxIterations: 20000
        },
        // A wall in front of the arm, and the goal on its far side, through a
        // window of 1.0 m by 0.9 m.
        window: {
            obstacles: [floor].concat(wallWithWindow(-1.2, 1.0, 0.9, 1.4)),
            start: ArmModel.down(beside[0], beside[1], beside[2]),
            goal: ArmModel.outward(through[0], through[1], through[2]),
            goalPoint: through, maxIterations: 20000
        },
        // A shelf beside the arm, and the goal inside it, under its top board.
        shelf: {
            obstacles: [floor].concat(shelf(1.4, 0.69, 1.65, 1.3, 2.06)),
            start: ArmModel.down(shelfStart[0], shelfStart[1], shelfStart[2]),
            goal: ArmModel.outward(inShelf[0], inShelf[1], inShelf[2]),
            goalPoint: inShelf, maxIterations: 20000
        },
        // The window is 0.35 m square: the wrist fits in it, and the hand,
        // 0.52 m wide, does not go through. The goal is free, and no path
        // leads to it.
        'no-way': {
            obstacles: [floor].concat(wallWithWindow(-1.2, 0.35, 0.35, 1.4)),
            start: ArmModel.down(beside[0], beside[1], beside[2]),
            goal: ArmModel.outward(farThrough[0], farThrough[1], farThrough[2]),
            goalPoint: farThrough, maxIterations: 6000
        }
    };
    // Without the planner the arm goes straight from the start to the goal,
    // every joint at once, past the wall of the first scenario.
    scenarios['no-planner'] = Object.assign({}, scenarios.wall, { straight: true });

    // Settings of the planner: how the joints weigh in a distance, how far a
    // tree grows at once and how far apart an edge is checked (in degrees of
    // that distance), and how near an obstacle the model lets the arm come.
    const planning = { weights: [1, 1, 1, 0.5, 0.5, 0.3], step: 15, resolution: 2, margin: 0.04,
        shortcuts: 300, longestSegment: 6 };

    return { floor: floor, scenarios: scenarios, planning: planning, around: around, wallWithWindow: wallWithWindow,
        shelf: shelf };
})();
