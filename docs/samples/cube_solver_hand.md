# Cube Solver Hand (21 DOF)

[<img src="../../assets/screenshot/cube_solver_hand.jpg" width="480" alt="Cube Solver Hand (21 DOF)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/cube_solver_hand/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/cube_solver_hand/) | [`examples/babylonjs/havok/cube_solver_hand/`](../../examples/babylonjs/havok/cube_solver_hand/) | [`tests/cube_solver_hand.js`](../../tests/cube_solver_hand.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/cube_solver_hand/) | [`examples/threejs/physx/cube_solver_hand/`](../../examples/threejs/physx/cube_solver_hand/) | [`tests/threejs-physx/cube_solver_hand.js`](../../tests/threejs-physx/cube_solver_hand.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/cube_solver_hand/) | [`examples/playcanvas/ammojs/cube_solver_hand/`](../../examples/playcanvas/ammojs/cube_solver_hand/) | [`tests/playcanvas-ammojs/cube_solver_hand.js`](../../tests/playcanvas-ammojs/cube_solver_hand.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/cube_solver_hand/) | [`examples/rhodonite/rapier/cube_solver_hand/`](../../examples/rhodonite/rapier/cube_solver_hand/) | [`tests/rhodonite-rapier/cube_solver_hand.js`](../../tests/rhodonite-rapier/cube_solver_hand.js) |

A robot hand with four fingers solves a 3x3x3 cube puzzle that lies in its palm.
A solver plans about 20 face turns, and the hand carries them out with two
motions: the palm turns the bottom layer of the cube, and two fingers roll the
cube over, which brings another face to the bottom.

- **Puzzle.** A cube of 0.18 m and 0.30 kg with 26 pieces and colours of its
  own. `cube_solver.js` holds its state and its 18 moves: a quarter turn
  clockwise, a half turn or a quarter turn counterclockwise of one of the faces
  U, D, R, L, F and B. F is the face toward the viewer. The moves are those of
  the usual notation; the test compares them with the published tables.
- **Solver.** Two phases, after H. Kociemba. Phase 1 brings the puzzle into the
  set of states that U, D, R2, L2, F2 and B2 can solve, and phase 2 solves it
  with those moves. Both are iterative-deepening searches with tables of lower
  bounds, which the page builds in 0.6 s when it loads. A solution takes about
  0.1 s. The search has a budget of 300,000 positions, not of time, so a state
  gets the same solution on every computer. In the tests every state needs 22
  moves or fewer, 20 to 21 on average, and a scramble of up to six moves gets
  a solution of no more moves.
- **Hand.** The palm is a turntable with a shallow cup, which holds the bottom
  layer of the cube between four low walls. Four fingers stand around it. A
  finger has three hinges and a pad at its tip, which slides out by up to 30 mm
  and turns about the same line. That makes 21 joints: 12 hinges, 4 slides and
  4 turns of the pads, and the palm. All are torque-limited Havok motors; a
  pad pushes with 12 N. `hand_kinematics.js` gives the joint angles that hold a
  fingertip level at a place.
- **A turn.** The hand can turn one layer only: the bottom one. The four pads
  close on the upper two layers and hold them by friction, and the palm turns
  the layer in its cup by a quarter or a half turn. The cup has 1.5 mm of
  clearance, so the layer ends up to 1.9 deg out of line.
- **The mechanism of the cube.** The cube is one rigid body. While its bottom
  layer turns, it is two bodies on a hinge: the layer and the rest. The hinge
  has a dry friction of 0.02 N m and a detent of 0.05 N m toward every quarter
  turn. A layer that is in line within 4 deg locks: its pieces take their new
  places exactly, as the pieces of a real cube click into place. Only the layer
  in the cup is ever unlocked; the sample does not model a layer that slips
  somewhere else.
- **A roll.** A face that is not at the bottom comes there by a roll of the
  whole cube. Two opposite fingers pinch the cube at the middle of two faces,
  lift it by 90 mm, turn their pads by a quarter or a half turn, and put the
  cube back into the cup. The other two fingers move out of the way. The walls
  of the cup lean back at the top, which guides the cube when it comes down.
  Nothing is attached to the pads: two pads of 12 N carry 14 N by friction, and
  the cube weighs 2.9 N.
- **A move.** `cube_task.js` runs the phases of a roll and of a turn, and the
  sample plans them from where the face of the move is: a roll about X or Z if
  it is not at the bottom, then the turn. Two moves in a row never turn the same
  face, so nearly every move needs a roll.
- **What the hand knows.** The hand knows the state of the puzzle; it has no
  camera. After each move it compares the places of the pieces with the state
  that the move leads to, and it measures the layer before it locks, the slip
  between the pads and the place of the cube in the cup.
- **Failures.** An action fails when a pad does not reach the cube, when the
  layer does not turn with the palm, when the cube slips out of the pads, or
  when it does not come to rest in the cup. In the "Weak grip" scenario a pad
  pushes with 0.6 N: two pads carry 0.7 N, less than the weight of the cube, so
  the fingers rise without it and the cube stays in the cup.
- **By hand.** With Auto Demo off, **Turn Face** makes one move, **Next Move**
  makes one move of the solver, **Solve** finishes the puzzle from the present
  state, and **New Scramble** puts a new cube into the palm: any state, 8 or 4
  random moves, or a solved cube.
- `cube_solver.js`, `hand_kinematics.js` and `cube_task.js` do not depend on
  Babylon.js or Havok. The three.js, PlayCanvas and Rhodonite versions use the
  same three files (with `export` added where the stack needs ES modules), the
  same dimensions, forces, timings and panel, and the same tests.
- **Other engines.** Each needs a few things of its own; see the pages of
  [three.js + PhysX](../engines/threejs-physx.md),
  [PlayCanvas + Ammo.js](../engines/playcanvas-ammojs.md) and
  [Rhodonite + Rapier](../engines/rhodonite-rapier.md). All three
  draw the same picture as the Babylon.js sample, not its mirror image.

| Motion | Time |
|:--|--:|
| Quarter turn of the bottom layer | 1.6 s |
| Half turn of the bottom layer | 2.0 s |
| Roll by a quarter turn, then a quarter turn of the layer | 4.3 s |
| A whole solution of 18 to 22 moves | 81 to 100 s |

Auto Demo solves a scrambled cube, shows it for 3 s and starts again with a new
one. **Pause** freezes physics, **Step** advances one 1/240 s tick, and **Reset**
restores the initial state.

```text
examples/
  babylonjs/
    havok/
      cube_solver_hand/
        index.html
        index.js
        cube_solver.js
        cube_task.js
        hand_kinematics.js
```

## Validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Moves of the puzzle | The corner and edge tables of U, R and F are those of the usual notation. Every face returns after four quarter turns, and R U R' U' after six times. A swap of two corners, a twisted corner and a flipped edge are refused as states that the puzzle cannot reach |
| Solver | 40 random states solved in 19 to 22 moves, 21 at the median. 36 scrambles of one to six moves got solutions of no more moves than the scramble |
| Finger kinematics | Inverse and forward kinematics agree within 1e-9 m over the workspace. The physical fingers follow a move within 2.3 mm and rest within 1 mm of their place, with the fingertip level within 0.02 deg |
| Turns of the bottom layer | Quarter turns both ways and a half turn end in the state that the move leads to; the palm turns by 90 or 180 deg; the layer is at most 1.9 deg out of line before it locks, and the cube stays within 0.1 mm of the middle of the cup. The front face turns clockwise as the viewer sees it |
| Rolls and all 18 moves | Every face comes to the bottom, and each of the 18 moves ends in the state that the puzzle has after it. The cube slips at most 1.4 mm between the pads, lands within 0.3 mm of the middle of the cup and is level within 0.2 deg. The pieces stand within 0.1 mm and 0.05 deg of the places that the state gives |
| Friction grip | Pads of 4.0 N lift the cube and pads of 2.0 N do not: 4.8 N and 2.4 N of friction against 2.9 N of weight. With the weak grip of 0.6 N the roll is reported as failed, the cube rests in the cup, and the pads open |
| A whole solution | A random state solved in 19 moves and 82.5 s; every face shows one colour; the cube is one body again |
| Twenty solutions | 20 random states solved without a failure in 18 to 22 moves and 81 to 100 s: 406 turns and 403 rolls, the layer at most 1.9 deg out of line, at most 1.9 mm of slip |
| Manual moves | Turn Face makes the move; Next Move makes one move of the solver and Solve the rest; a scramble of four moves is solved in at most four; the buttons are disabled during a move |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Pause / Step / Resume | Paused physics did not advance; Step advanced one tick; the solution went on after Resume |
| Ten simulated minutes | Six cubes solved in 122 moves without a failure; no object was left behind between two moves |
| Reset | 20 repeats restored the same object counts and the default settings |
| Real-time run | One loop with the render loop solved a cube in 22 moves and 98.4 s. Simulated time kept pace with the clock (102.6 s of each), and the next loop started 3 s later, without console errors |
| Size of the drawn physics shapes | All 20 bodies are drawn at 96% of the size of their collision shapes or more |
| Responsive layout | No horizontal overflow in a narrow viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

The three other versions pass the same test file of their stack (headless
Chrome, WebGL 2):

| Check | three.js + PhysX | PlayCanvas + Ammo.js | Rhodonite + Rapier |
|:--|:--|:--|:--|
| Solver | 40 states in 19 to 22 moves | The same | The same |
| Quarter turn / half turn / roll and quarter turn | 1.58 / 1.98 / 4.26 s | 1.58 / 1.98 / 4.28 s | 1.59 / 1.99 / 4.28 s |
| Layer out of line before it locks | 1.65 deg | 1.72 deg | 0.57 deg |
| Slip between the pads in a roll | 0.23 mm | 0.37 mm | 1.5 mm |
| Friction grip | 4.0 N lifts, 2.0 N does not | 4.0 N lifts (the cube creeps 5 mm between the pads), 2.0 N does not | 4.0 N lifts, 2.0 N does not |
| Twenty random states | 20 solved, 18 to 22 moves, 81 to 99 s | 20 solved, 18 to 22 moves, 81 to 100 s | 20 solved, 18 to 22 moves, 81 to 100 s |
| Ten simulated minutes | 6 cubes, no failure | 6 cubes, no failure | 6 cubes, no failure |
| 30 / 60 / 144 FPS, Pause and Step, twenty resets | Identical results; no leaked objects | The same | The same |
| Physics shapes | 20 bodies drawn at their size | 67 shapes, each with its wireframe | 28 colliders (29 with an unlocked layer), each with its wireframe within 1.6 mm |
| Real-time run | One loop solved a cube and started the next. With SwiftShader the page drew 10 FPS, and the simulation ran at 0.92 of the clock | The same, at 4.4 FPS and 0.44 of the clock | The same, at 1.7 FPS and 0.16 of the clock |

In the real-time runs the shared loops of the stacks advance the physics by at
most 0.1 s per frame, so the simulation falls behind the clock when the
software renderer draws fewer than 10 frames a second. A real GPU was not used.

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/cube_solver_hand/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/cube_solver_hand/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/cube_solver_hand/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/cube_solver_hand/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/cube_solver_hand.js')).runCubeSolverHandTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/cube_solver_hand.js')).runCubeSolverHandTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/cube_solver_hand.js')).runCubeSolverHandTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/cube_solver_hand.js')).runCubeSolverHandTests();
```

[Back to the list of samples](../../README.md#samples)
