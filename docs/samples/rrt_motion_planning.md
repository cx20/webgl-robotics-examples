# RRT Motion Planning

[<img src="../../assets/screenshot/rrt_motion_planning.jpg" width="480" alt="RRT Motion Planning">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/rrt_motion_planning/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/rrt_motion_planning/) | [`examples/babylonjs/havok/rrt_motion_planning/`](../../examples/babylonjs/havok/rrt_motion_planning/) | [`tests/rrt_motion_planning.js`](../../tests/rrt_motion_planning.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/rrt_motion_planning/) | [`examples/threejs/physx/rrt_motion_planning/`](../../examples/threejs/physx/rrt_motion_planning/) | [`tests/threejs-physx/rrt_motion_planning.js`](../../tests/threejs-physx/rrt_motion_planning.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/rrt_motion_planning/) | [`examples/playcanvas/ammojs/rrt_motion_planning/`](../../examples/playcanvas/ammojs/rrt_motion_planning/) | [`tests/playcanvas-ammojs/rrt_motion_planning.js`](../../tests/playcanvas-ammojs/rrt_motion_planning.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/rrt_motion_planning/) | [`examples/rhodonite/rapier/rrt_motion_planning/`](../../examples/rhodonite/rapier/rrt_motion_planning/) | [`tests/rhodonite-rapier/rrt_motion_planning.js`](../../tests/rhodonite-rapier/rrt_motion_planning.js) |

The arm of the Pick and Place sample has to bring its hand past a wall,
through a window and into a shelf. A straight move of its joints would hit
them. The arm finds a way with RRT-Connect, a planner that grows two random
trees in the space of its six joint angles, and then follows that way with its
motors.

- **Search.** `rrt_planner.js` is RRT-Connect. One tree starts at the start
  pose and one at the goal pose. In each turn a tree takes a step of 15 deg
  toward a random pose, and the other tree then goes toward the new node for
  as long as the way is free. When it arrives, the two branches are a path.
  The planner does not know what it plans for: it is handed the limits, a
  function that says whether a pose is free, and random numbers with a seed.
- **Collision model.** `collision_model.js` tests boxes: the bodies of the
  arm against the obstacles and against each other, by the separating axis
  theorem. A pose is free when every body is more than a margin of 40 mm from
  every obstacle. An edge of a tree is tested every 2 deg. `arm_model.js`
  holds the bodies of the arm, and the Havok bodies are built from the same
  table.
- **Shortening.** The path as found wanders. 300 times two random points of
  it are joined by a straight line where that line is free.
- **Curve and time law.** `path_processing.js` rounds the corners with a
  cubic B-spline, tests the curve again, and gives it a time law: the speed
  along the curve is limited by the speed of each joint and, where the curve
  bends, by its acceleration, and it rises and falls within the accelerations
  (a pass forward and a pass backward).
- **Execution.** The joint motors follow the curve. No pose is written into
  the bodies.
- **The model and the physics.** The planner tests its model, and Havok says
  whether the model was right. A bumper reports what the arm touches, and the
  distance from the arm to the obstacles is asked of Havok with a shape
  query while the arm moves.
- The planner works in the ticks of the physics, 8 turns in a tick of 1/240 s,
  so a run is the same at any frame rate. The trees are drawn while they grow:
  each node where the tool point would be in that pose, blue for the tree of
  the start and orange for that of the goal.
- `arm_model.js`, `collision_model.js`, `rrt_planner.js`,
  `path_processing.js`, `planning_world.js` and `task_state_machine.js` do
  not depend on Babylon.js or Havok. This sample steps physics at **240 Hz**.

Auto Demo runs five stages in 43 s and starts again, with the seed 1:

| Stage | What happens | Result |
|:--|:--|:--|
| 1. Over a wall | The goal is on the other side of a wall of 1.5 m | The trees meet after 9 turns and 17 nodes. The path of 192 deg is shortened to 119 deg, and the way of the tool from 5.0 m to 3.3 m. The move takes 4.2 s, and the arm stays 28 mm from the wall or more |
| 2. Through a window | The goal is 0.25 m behind a wall, through an opening of 1.0 m by 0.9 m | 2160 turns, 1070 nodes and 13 343 poses tested. 186 deg are shortened to 115 deg. The move takes 6.6 s, and the hand passes 36 mm from the frame |
| 3. Into a shelf | The goal lies in a compartment of 1.4 m by 0.9 m, under a board | 641 turns and 313 nodes. 156 deg are shortened to 112 deg. The move takes 4.7 s, with 38 mm to the side of the shelf |
| 4. No planner | The wall of stage 1, and every joint goes straight to its goal angle | The palm hits the wall after 1.6 s, and the run fails |
| 5. No way | The window is 0.35 m square. The wrist fits in it; the hand, 0.52 m wide, does not go through. Both ends are free | The tree of the start grows to 2604 nodes, and the goal cannot take one step. After 6000 turns the planner gives up |

The planner is random. What other seeds give, without the physics:

| Scenario | Seeds | Found | Turns: least / median / most | Path as found |
|:--|:--|:--|:--|:--|
| Wall | 20 | 20 | 6 / 12 / 22 | 139 to 269 deg |
| Window | 12 | 12 | 1571 / 4153 / 10 014 | 186 to 614 deg |
| Shelf | 12 | 12 | 641 / 4571 / 10 027 | 156 to 849 deg |

What shows that the model of the planner is right, and what its margin buys:

| Measured | Result |
|:--|:--|
| Gap of the model against the distance of Havok, for 4500 random poses | The model never has more room than Havok: 0 poses. In 85% of the poses the two agree within 2 mm; elsewhere the model is more careful, by up to 97 mm |
| Margin of 0, 40 and 80 mm at the wall | The arm comes within 4 mm and then touches the wall; 28 mm; 63 mm |
| The curve of the three runs, tested four times as finely as when it was planned | 34 mm from the obstacles or more in the model |
| Joint and tool error on the way | 0.29 deg and 17 mm at most; the tool ends 7 to 9 mm from the goal |

With Auto Demo off, **Plan and Move** runs the chosen scenario with the seed
and the margin that are set.

Things to know:

- RRT does not look for the shortest path, and another seed gives another one.
  A planner that has found nothing has not shown that there is no path: it
  stops at a number of turns. Stage 5 stops at 6000, and a window that can be
  passed has needed more than that (see the table).
- Narrow places are hard for this planner. With a window of 0.8 m by 0.7 m and
  the goal 0.4 m behind it, three seeds needed 6500 to 11 500 turns. With a
  compartment of 0.58 m in the shelf, no path was found in 20 000 turns. Steps
  of 5 or 3 deg did not help, and neither did half steps where a whole step
  was blocked. The window and the shelf of the demo were made wider for it.
- The model is more careful than the physics in two ways. It takes the box
  around a round body, and where two corners are nearest to each other the
  axes give less than the true distance.
- Between two tests of an edge, 2 deg apart, a far part of the arm moves up to
  7 cm, and the curve cuts the corners of the tested path. With the lag of
  the arm this takes up to 12 mm of the margin of 40 mm.
- The model also tests the arm against itself, for the pairs of bodies that
  can meet, and the same pairs can touch in Havok. The fingers are fixed to
  the palm, and the gripper stays closed.
- Havok reports a collision before two bodies touch. In stage 3 its events
  came for a finger that was 47 mm from the side of the shelf, one of them
  with an impulse of 0.065 N s, and the arm went on as planned. The bumper
  therefore asks for the distance after an event and calls it a touch below
  1 mm.
- The shape query of Havok follows the collide mask of the shape that is
  asked about, so each body has a second shape whose mask holds the obstacles
  only. A filter given with the query had no effect.
- The time for planning that the page shows is that of this computer: about
  0.3 ms a turn in the tests.
- Only the floor takes shadows, and the lines of the collision shapes are
  drawn at 30%, as in the LiDAR Sensor sample.

**Pause** freezes physics and the planner, **Step** advances one 1/240 s tick,
and **Reset** restores the initial state, the seed and the margin.

```text
examples/
  babylonjs/
    havok/
      rrt_motion_planning/
        index.html
        index.js
        arm_model.js
        collision_model.js
        rrt_planner.js
        path_processing.js
        planning_world.js
        task_state_machine.js
```

## Validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Arm model | For 200 random poses the joint frames and the tool point are those of the chain of rotations of Babylon.js, within 1e-7. The closed forms put the tool point on five points, looking down or away from the base, with level fingers |
| Bodies and model | 11 bodies with 6 motor joints and 4 locks. Each body has the size of its box in the model and is within 4.3 mm of it; what may touch what is the same in the model and in the collision masks |
| Gap between boxes | Face to face 0.3 m, overlapping -0.1 m, an edge toward a face, two crossing bars, and corner to corner (0.3 m by the axes). The fingertips 0.06 m above a block; the pose collides when they come within the margin |
| Model against Havok | 1500 random poses for each of three scenarios: in none of them the model has more room than Havok. In 84 to 86% the two agree within 2 mm; the model is more careful by up to 97 mm. 322 to 432 of the poses overlap an obstacle in both |
| Planner and path on two numbers | Around a wall with a gap at its top: found in 178 turns with 109 nodes, every edge free and no longer than a step; the same seed gives the same path and another seed another one. Without the gap the planner gives up at its limit, and a start that is not free is reported. Shortening never lengthens the path and takes 21% off it; the curve starts and ends on the path and its points are equally far apart; the time law stays within the speeds and within 0.94 of the accelerations, and a straight line takes the time of the formula |
| Scenarios | Start and goal are free by more than the margin (65 to 486 mm) and within the joint limits; the straight way between them is blocked after 23 to 31% in every scenario |
| Planned runs | Wall, window and shelf end at the goal without a touch. Turns 9, 2160 and 641; the path is shortened to 62, 62 and 72% in degrees; the moves take 4.2, 6.6 and 4.7 s within the speeds and 0.96 of the accelerations; the curve keeps 34 mm or more in the model; Havok has the arm 28, 36 and 38 mm from the obstacles at least; joint error 0.29 deg and tool error 17 mm at most; the tool ends 7.4, 8.3 and 8.5 mm from the goal |
| Repeatable run, and early collision events | The shelf run again takes the same time and ends in the same place. Havok reports a collision at 47.5 mm, which the bumper does not take for a touch |
| No planner | Fails after 1.6 s with "The arm touched the wall": the palm, at a distance of 0 by Havok |
| No way | Fails with "No path found in 6000 turns" after 3.6 s. The tree of the start has 2604 nodes, that of the goal 1, and the arm has not moved |
| Seeds | Wall 20 of 20, window 12 of 12 and shelf 12 of 12 seeds find a path; every path is valid and no two are the same. Turns: 6 / 12 / 22, 1571 / 4153 / 10 014 and 641 / 4571 / 10 027 (least / median / most). The same seed gives the same search |
| Margin | 0, 40 and 80 mm at the wall: the arm comes within 4.3 mm and touches; 28.5 mm; 62.9 mm |
| Pause and Step | Paused physics did not advance; a step is one tick and 8 turns of the planner |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Auto Demo loop | The five stages in 43 s: done, done, done, the arm touched the wall, no path found |
| Physics shapes and reset | The physics viewer draws each of the 13 bodies; 10 resets through the five scenarios restored the same object counts, and Reset restores the seed, the margin and the switches |
| Real-time run | 46 s with the render loop: the five stages, and the start of the next loop, without console errors. Simulated time kept pace with the clock |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/rrt_motion_planning/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/rrt_motion_planning/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/rrt_motion_planning/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/rrt_motion_planning/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/rrt_motion_planning.js')).runRrtMotionPlanningTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/rrt_motion_planning.js')).runRrtMotionPlanningTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/rrt_motion_planning.js')).runRrtMotionPlanningTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/rrt_motion_planning.js')).runRrtMotionPlanningTests();
```

[Back to the list of samples](../../README.md#samples)
