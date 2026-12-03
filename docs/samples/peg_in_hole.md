# Peg-in-Hole

[<img src="../../assets/screenshot/peg_in_hole.jpg" width="480" alt="Peg-in-Hole">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/peg_in_hole/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/peg_in_hole/) | [`examples/babylonjs/havok/peg_in_hole/`](../../examples/babylonjs/havok/peg_in_hole/) | [`tests/peg_in_hole.js`](../../tests/peg_in_hole.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/peg_in_hole/) | [`examples/threejs/physx/peg_in_hole/`](../../examples/threejs/physx/peg_in_hole/) | [`tests/threejs-physx/peg_in_hole.js`](../../tests/threejs-physx/peg_in_hole.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/peg_in_hole/) | [`examples/playcanvas/ammojs/peg_in_hole/`](../../examples/playcanvas/ammojs/peg_in_hole/) | [`tests/playcanvas-ammojs/peg_in_hole.js`](../../tests/playcanvas-ammojs/peg_in_hole.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/peg_in_hole/) | [`examples/rhodonite/rapier/peg_in_hole/`](../../examples/rhodonite/rapier/peg_in_hole/) | [`tests/rhodonite-rapier/peg_in_hole.js`](../../tests/rhodonite-rapier/peg_in_hole.js) |

The arm of the [Impedance Control](impedance_control.md) sample puts a peg of
80 mm into a hole that leaves 0.5 mm of room on every side. The arm is never
exactly over the hole, so it cannot just go down. It has no camera and no
force sensor: it knows its joint angles, and nothing else. What gets the peg
in is a chamfer around the hole, a virtual spring that gives way, a search by
touch, and a wrist that is soft.

The page draws what goes on. The block is drawn with a quarter cut away, so
that the peg is seen in the hole. A red ball is the target of the tip of the
peg and a black ball the tip, and the blue line is the axis of the hole. A
sign beside the hole says how deep the tip is, and a bar beside the block
stands for what the block weighs, with the number over it. The panel on the
picture names the stage, says in one sentence what it shows, and gives the two
numbers to watch: how deep the peg is, and the force on the block.

- **The peg** is 240 mm long and sits in a chuck on the tool flange. It is
  fixed to the hand: this sample is about the fit, not about the grasp. In
  Havok it is a prism of 16 sides whose corners are 40 mm from its axis.
- **The hole** is 120 mm deep. Its collision shape is a ring of 32 wedges,
  each a convex hull, and a floor under them. The faces of the hole are
  40.5 mm from its axis, and around its mouth there is a chamfer of 8 mm at
  45 degrees. The peg and the hole have a friction of 0.3.
- **The virtual spring.** The controller is that of the Impedance Control
  sample: joint torques that pull the tip of the peg to a target with
  1000 N/m and a damping ratio of 1, and hold the arm against gravity. The
  motors of the joints are switched off. A second spring holds the peg
  against a turn: 400 N m/rad across its axis with a stiff wrist, 30 N m/rad
  with a soft one.
- **What the arm feels.** Its virtual spring pushes the tip down with
  stiffness x how far the tip is above its target. Both come from the joint
  angles. When that push grows although the target goes on, the tip is on
  something.
- **Steps that feel their way** (`insertion_programs.js`, run by
  `task_state_machine.js`): *touch* takes the target down until the spring
  pushes with a given force, *search* takes it around on a spiral until the
  tip drops, *settle* lets the tip go sideways while it is pressed down with
  5 N, and *insert* takes the target down the hole and gives up when the
  spring pushes with more than 40 N.
- **The block** of 4 kg slides up and down on a joint, and a spring of
  40 000 N/m carries it. The spring is a force that the page puts on the
  block in every step, from how far the block is pressed down, and what the
  block weighs is the force of that spring. The controller does not get this
  number.
- **Position control**, for comparison, is that of the other samples: the
  velocity motors of Havok follow the joint angles of the target pose.
- `arm_model.js`, `arm_dynamics.js`, `impedance_controller.js`,
  `insertion_programs.js` and `task_state_machine.js` do not depend on
  Babylon.js or Havok. Physics and the controller step at **960 Hz**.

Auto Demo runs six stages in 118 s and starts again. In every stage the
target of the tip comes down at 30 mm/s, and the peg is to go 100 mm into the
hole:

| Stage | What happens | Result |
|:--|:--|:--|
| 1. Straight in | The arm is right over the hole | The peg goes 99.5 mm in and touches nothing: the block weighs 0.00 N |
| 2. 6 mm off | The arm aims 6 mm beside the hole | The tip meets the chamfer and slides down it while the spring gives way sideways. The block weighs 10.8 N at most. In the hole the tip is 0.53 mm off the axis, on the wall, and the peg rubs with 1.61 N: the friction of 0.3 x the 5.47 N that the spring pulls sideways with is 1.64 N |
| 3. Position control | The same 6 mm with the joints driven in position | The arm does not give way and forces the peg in: 99.9 N at most, and 27.9 N of rubbing all the way down. The peg is bent over by 0.41 degrees |
| 4. Search | The arm is 20 mm off, too far for the chamfer. It comes down until its spring pushes with 10 N, then goes around on a spiral with turns 8 mm apart, at 20 mm/s | The tip stops on the block, 0.0 mm deep. After 3.3 s on the spiral it drops, is let go sideways, and comes to rest 0.37 mm off the axis. The peg then goes in freely. 14.4 s in all, and never more than 11.8 N |
| 5. Leaning peg | The peg leans by 2 degrees. First a stiff wrist, then a soft one | With the stiff wrist the peg touches the hole at two points from 39.9 mm on and stops at 52.9 mm, with 42.8 N on the block: the arm gives up. It stops pushing, the wrist goes soft, and the peg comes free. With the soft wrist the peg goes 99.8 mm in with 8.7 N at most, and the hole straightens it to 0.67 degrees |
| 6. Three tries | Errors by chance: up to 6 mm off and leaning by up to 1 degree, with a soft wrist | All three go in, with 11.1 N at most |

What shows that the fit is what it says:

| Measured | Result |
|:--|:--|
| The hole, by rays from its axis | Its faces are 40.500 mm away within 0.003 mm and its corners 40.696 mm within 0.006 mm; its mouth is 48.50 mm wide to each side |
| The peg, by rays toward its axis | 39.23 mm at its flat sides and 40.0 mm at its corners |
| The room of the tip in the hole, with the target moved 5 mm to each side | 0.527 mm along X and along Z |
| How far off the chamfer still works | 8 mm goes in, with 14.3 N at most. With 10 mm the peg lands on the top of the block and the arm gives up: "The peg does not go in" |
| Where a peg that leans by 2 degrees first touches at two points | 39.9 mm deep. Twice the room over the lean, below the chamfer, is 38.4 mm |
| The search from five other sides, 20 mm away | Every one finds the hole, in 14.3 to 17.8 s. From 70 mm away the search fails with "The peg found no hole" |
| 20 more tries with errors by chance | All 20 go in, to 99.8 mm at least, with 10.3 N at most |
| The block under a force of 30 N | It weighs 30.000 N and sinks 0.750 mm |

With Auto Demo off, the sliders set how far the arm is off the hole along X
and Z (up to 12 mm), how far the peg leans (up to 3 degrees) and the stiffness
of the virtual spring (200 to 3000 N/m, 1000 N/m at first), and a box makes
the wrist soft. **Insert with these settings** runs one insert, and **Run
Program** runs the chosen scenario.

Things to know:

- **Havok makes a convex hull of many sides simpler, and larger.** A prism of
  16 or 18 sides on a circle of 40 mm is kept as it is. One of 20 sides
  reaches out to 40.99 mm, one of 32 sides to 40.53 mm and one of 64 sides to
  40.38 mm, with fewer sides than it was given. A peg of 32 sides was 0.5 mm
  too thick for its hole: it stuck at the end of the chamfer and went in with
  17 N of rubbing even when it was right over the hole. This is why the peg
  has 16 sides. The cylinder shape of Havok is a prism of 16 sides too, from
  39.31 to 40.05 mm. Each wedge of the hole is a hull of 10 corners, so the
  hole is what it says.
- The peg has its 0.5 mm of room at its corners. Between two corners it is
  39.23 mm from its axis, and the corners of the hole are 40.70 mm from
  theirs, so the tip can go 0.527 mm to each side, not 0.500 mm.
- The peg is drawn round and the block with a quarter cut away. Their
  collision shapes are the prism of 16 sides and the whole ring: **Show
  Physics Shapes** draws them. It is off at first, because the block alone is
  33 hulls.
- The arm knows how high the top of the block is, and takes the depth of the
  tip from its joint angles. With the virtual spring the two agree within
  0.1 mm. In position control the arm bends under the load: in stage 3 the
  joint angles say 99.5 mm where the tip is 98.4 mm deep.
- In position control the peg does go in. What differs is the force: 9 times
  as much on the chamfer, and 17 times as much rubbing.
- The target of the tip never goes toward the block faster than 30 mm/s. The
  tip itself is faster for a moment: 85 mm/s when it slides off the chamfer
  into the hole in stage 2, and 63 mm/s when it drops in the search. On the
  way out the target goes at up to 75 mm/s.
- The stiff wrist is not rigid: the hole straightens the peg from 2 to 1.48
  degrees before it is stuck. Twice the room over that lean is how deep it
  has got.
- A peg that is stuck with a stiff wrist stays stuck when it is pulled: it
  took 28 N to pull it out, and it came out with a jerk. So the arm first
  stops pushing and makes its wrist soft, and then the peg comes out with
  3.6 N.
- The search drags the tip over the block against a friction of 0.3 x 10 N,
  so the tip trails its target by 3 mm. The spiral ends 40 mm from where it
  began; further out the search gives up.
- The block gives: under the 10.8 N of stage 2 it sinks 0.27 mm, and under
  the 99.9 N of stage 3 it sinks 2.5 mm.
- The world of Havok has a millionth of gravity, and every body takes it a
  million times over, as in the Impedance Control sample, whose page says
  why.
- The torques against gravity come from the model, and the model is a little
  off: at rest the tip is 0.12 mm beside its target.
- The balls, the line, the bar and the signs are drawn only: none of them is
  a body of Havok. The bar is 2.5 mm high per newton and turns red above
  100 N.
- Only the floor takes shadows, and the lines of the collision shapes are
  drawn at 30%.

**Pause** freezes physics and the controller, **Step** advances one 1/960 s
tick, and **Reset** restores the initial state and the sliders.

```text
examples/
  babylonjs/
    havok/
      peg_in_hole/
        index.html
        index.js
        arm_model.js
        arm_dynamics.js
        impedance_controller.js
        insertion_programs.js
        task_state_machine.js
```

## Validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Arm dynamics | For 50 random poses the torques against gravity are the slope of the potential energy within 6e-9 N m, the Jacobian is the slope of the tool point within 2e-10, and the mass matrix is symmetric. The tool point is the tip of the peg, 50 mm over the hole at home. At home: 5.47, 3.33 and 3.32 kg, and -41.79 and -44.19 N m on joints 2 and 3 |
| Programs | A turn further the spiral is 8 mm further out, and its path is as long as asked. The errors of a seed are the same every time, within 6 mm and 1 degree |
| Arm in Havok | 10 bodies where the model has them, the tip of the peg at home, steps of 1/960 s |
| Hole and peg by rays | The faces of the hole within 0.003 mm of 40.5 mm at 96 places, its corners within 0.006 mm, its mouth 48.50 mm, its floor 120.00 mm down; the peg from 39.23 to 40.0 mm |
| Convex hulls of Havok | 16 and 18 sides: 40.0 mm. 20 sides: 40.99 mm, 32 sides: 40.53 mm, 64 sides: 40.38 mm. The cylinder: 39.31 to 40.05 mm, which is 16 sides |
| Block | 0.000 N empty; 30.000 N and 0.750 mm under 30 N |
| Straight in | 99.52 mm deep in 10.2 s; the block weighs 0.00003 N at most |
| Room in the hole | 0.527 mm along X and 0.527 mm along Z |
| 6 mm off | 100.04 mm deep; 10.77 N at most; 1.610 N of rubbing for 1.642 N of friction x force; the tip 0.528 mm off the axis |
| Reach of the chamfer | 8 mm goes in with 14.3 N at most; 10 mm fails with "The peg does not go in" |
| Position control | 99.9 N at most, 9.3 times that of the virtual spring; 27.9 N of rubbing; 0.41 degrees of lean; 98.39 mm deep for 99.50 mm by the joint angles |
| Search | Touch at 10.0 N of the spring with the tip 0.01 mm deep; the hole found and the tip 0.37 mm off the axis; 14.4 s. From five other sides 14.3 to 17.8 s. From 70 mm away "The peg found no hole" |
| Leaning peg | Stiff wrist: first touch at 39.9 mm (38.4 mm by the room and the lean), stuck at 52.9 mm with 42.8 N and 1.48 degrees. Soft wrist: 99.80 mm deep, 8.7 N at most, 0.67 degrees left |
| Tries | The three of the demo go in with 11.1 N at most. 20 more go in, to 99.76 mm at least, with 10.3 N at most |
| Sliders | 4 mm and -3 mm off, a lean of 1 degree, 1500 N/m and a soft wrist: the peg goes where the sliders say, and the insert goes 99.93 mm in with 12.3 N at most. The sliders are locked while the Auto Demo and an insert run |
| Display | In position control with the tip 15 mm deep: "15 mm" on the sign and on the panel, a bar of 79 mm for 31.6 N, the balls on the tip and on its target. The open quarter of the block is toward the camera. The panel names the stage of the Auto Demo |
| Pause and Step | Paused physics did not advance; a step is one tick of the physics and of the controller |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS, with the peg on the chamfer |
| Auto Demo loop | The six stages in 118 s, all six done |
| Physics shapes and reset | The shapes are not drawn at first. Switched on, the physics viewer draws each of the 13 bodies, and the next stage of the Auto Demo keeps them. 12 resets through the six scenarios restored the same object counts, and Reset restores the sliders and hides the shapes |
| Real-time run | 125 s with the render loop: the six stages, all done, and 6.6 s of the next loop, without console errors. Simulated time kept pace with the clock |
| Responsive layout | No horizontal overflow with the page 390 px wide, in the narrow layout |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/peg_in_hole/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/peg_in_hole/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/peg_in_hole/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/peg_in_hole/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/peg_in_hole.js')).runPegInHoleTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/peg_in_hole.js')).runPegInHoleTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/peg_in_hole.js')).runPegInHoleTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/peg_in_hole.js')).runPegInHoleTests();
```

[Back to the list of samples](../../README.md#samples)
