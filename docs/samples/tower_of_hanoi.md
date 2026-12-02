# Tower of Hanoi (6 DOF)

[<img src="../../assets/screenshot/tower_of_hanoi.jpg" width="480" alt="Tower of Hanoi (6 DOF)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/tower_of_hanoi/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/tower_of_hanoi/) | [`examples/babylonjs/havok/tower_of_hanoi/`](../../examples/babylonjs/havok/tower_of_hanoi/) | [`tests/tower_of_hanoi.js`](../../tests/tower_of_hanoi.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/tower_of_hanoi/) | [`examples/threejs/physx/tower_of_hanoi/`](../../examples/threejs/physx/tower_of_hanoi/) | [`tests/threejs-physx/tower_of_hanoi.js`](../../tests/threejs-physx/tower_of_hanoi.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/tower_of_hanoi/) | [`examples/playcanvas/ammojs/tower_of_hanoi/`](../../examples/playcanvas/ammojs/tower_of_hanoi/) | [`tests/playcanvas-ammojs/tower_of_hanoi.js`](../../tests/playcanvas-ammojs/tower_of_hanoi.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/tower_of_hanoi/) | [`examples/rhodonite/rapier/tower_of_hanoi/`](../../examples/rhodonite/rapier/tower_of_hanoi/) | [`tests/rhodonite-rapier/tower_of_hanoi.js`](../../tests/rhodonite-rapier/tower_of_hanoi.js) |

The six-axis arm of the Pick and Place sample solves the Tower of Hanoi. A
solver plans the moves, and the arm carries them out with a parallel gripper: it
grips a disk by friction, lifts it off its peg and threads it onto another peg.

- **Puzzle.** Three to five disks start on peg A and go to peg C, one at a time,
  and never a larger disk on a smaller one. `hanoi_solver.js` holds this rule and
  a solver that finds the shortest way from any position: 2^n - 1 moves from the
  start.
- **Disks and pegs.** A disk is a ring with a hole of 130 mm, and a peg is 60 mm
  thick. The collision shape of a disk is a ring of 24 boxes, so the hole is open
  and the peg passes through it. The disks weigh 0.16 to 1.0 kg.
- **Convex hulls.** Each box of a ring is a convex hull of its eight corners,
  as the other boxes and cylinders of the Babylon.js samples are (see
  [Physics model](robot_arm.md#physics-model)). As Havok box shapes, the boxes of a ring had
  edges rounded with a radius of 15 mm, which left grooves of some millimetres
  where two boxes meet, and a finger of 60 mm was drawn 30 mm wide.
- **Grip.** Two fingers slide toward each other and hold the rim of a disk by
  friction; nothing is attached to the gripper. Each finger pushes with 35 N. The
  fingertips grip the upper 45 mm of the rim and stay 15 mm above the disk
  underneath.
- **A move.** `hanoi_task.js` runs the phases of a move: to the source peg, down,
  close, lift, transfer, align, lower, place, release, retreat. Every motion is a
  straight line of the tool point with a quintic time law, and the inverse
  kinematics follows it.
- **Looking at the disk.** The fingers centre a disk across the row of pegs, but
  not along it, and the arm yields by some millimetres. The robot therefore uses
  the position of the disk as a camera would give it. It comes down around a disk
  where it lies, and before it lowers a disk it moves the tool until the disk is
  over the axis of the peg. Without this the errors add up from move to move:
  after 31 moves the smallest disk lay 20 mm off its peg. With it, every disk
  lands within 2.3 mm of the axis.
- **Failures.** A move fails when the fingers do not reach the disk, when the
  disk leaves the gripper, or when it does not come to rest on its peg. In the
  "Weak grip" scenario each finger pushes with 1.5 N: the fingers carry the
  smallest disk, and the second one slips out and falls back onto its peg.
- **By hand.** With Auto Demo off, **Move Disk** moves the top disk from one peg
  to another if the rule allows it, **Next Move** makes one move of the solver,
  and **Solve** finishes the puzzle from the present position.
- `hanoi_solver.js` and `hanoi_task.js` do not depend on Babylon.js or Havok.
  `kinematics.js` and `inverse_kinematics.js` are copies from the Pick and Place
  sample.

| Disks | Moves | Time to solve |
|--:|--:|--:|
| 3 | 7 | 73 s |
| 4 | 15 | 153 s |
| 5 | 31 | 312 s |

Auto Demo solves three disks, shows the tower for 3 s and starts again. **Pause**
freezes physics, **Step** advances one 1/240 s tick, and **Reset** restores the
initial state.

```text
examples/
  babylonjs/
    havok/
      tower_of_hanoi/
        index.html
        index.js
        hanoi_solver.js
        hanoi_task.js
        kinematics.js
        inverse_kinematics.js
```

## Validation

| Check | Result |
|:--|:--|
| Puzzle rule and solver | Moves against the rule are refused. From the start the solver needs 2^n - 1 moves for 1 to 8 disks. From each of the 81 positions of four disks it takes as many moves as a search over all positions finds to be the fewest |
| Phases of a move | The twelve phases follow in order; a lift needs both fingers on the disk, and the gripper leaves only a disk that rests. Six kinds of failure are reported |
| Tool poses and clearances | The closed-form joint angles put the tool point on its target within 0.0001 mm, with the gripper pointing down and its fingers across the row of pegs. Pegs, disks and fingers leave the planned gaps |
| Disks and pegs in the physics | Five disks of 0.16 to 1.0 kg. An angular impulse turns each one as a ring of its size and mass does, within 1%. A ray through the hole of the tower ends on the table, and rays find the rim, the peg top and the peg side where they belong. The top of the collision ring is flat within 0.03 mm where two of its boxes meet. The physics viewer draws the ring within 0.6 mm of its size, and each of the 21 bodies at 96% of the size of its mesh or more |
| Three disks | Solved in 7 moves and 73 s without a failure. Disks land within 1.9 mm of the peg axis and slip 0.5 mm between the fingers; the tool stays within 10.7 mm of its command |
| Five disks | Solved in 31 moves and 312 s without a failure. Disks land within 2.3 mm of the peg axis and slip 0.8 mm; the tool stays within 12.0 mm of its command; the finished tower is within 1.7 mm of the axis |
| Looking at the disk | A disk that lay 25 mm off its peg axis was put down 1.1 mm off the axis of the next peg |
| Manual moves | A move by hand is carried out; a larger disk onto a smaller one and a move from an empty peg are refused. Next Move makes the move of the solver, and Solve finishes the puzzle: together the 7 moves that the position was away from the goal |
| Weak grip | With 1.5 N the first disk is moved; the second slips out during the lift and falls back onto its peg. The move is reported as failed, and Restart Puzzle builds the tower again |
| Auto Demo loop | Three disks solved after 73.8 s; the next loop starts 3 s later with the same number of objects |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Pause / Step / Resume | Paused physics did not advance; Step advanced one tick |
| Ten simulated minutes | The puzzle was solved seven times without a failure; disks within 2.0 mm of the peg axis; no object was left behind |
| Reset | 20 repeats restored the same object counts and the default settings |
| Real-time run | One loop with the render loop solved the puzzle at the same time as the stepped test, without console errors |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/tower_of_hanoi/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/tower_of_hanoi/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/tower_of_hanoi/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/tower_of_hanoi/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/tower_of_hanoi.js')).runTowerOfHanoiTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/tower_of_hanoi.js')).runTowerOfHanoiTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/tower_of_hanoi.js')).runTowerOfHanoiTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/tower_of_hanoi.js')).runTowerOfHanoiTests();
```

[Back to the list of samples](../../README.md#samples)
