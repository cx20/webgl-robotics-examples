# Robot Lab

[<img src="../../assets/screenshot/robot_lab.jpg" width="480" alt="Robot Lab">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_lab/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_lab/) | [`examples/babylonjs/havok/robot_lab/`](../../examples/babylonjs/havok/robot_lab/) | [`tests/robot_lab.js`](../../tests/robot_lab.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/robot_lab/) | [`examples/threejs/physx/robot_lab/`](../../examples/threejs/physx/robot_lab/) | [`tests/threejs-physx/robot_lab.js`](../../tests/threejs-physx/robot_lab.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/robot_lab/) | [`examples/playcanvas/ammojs/robot_lab/`](../../examples/playcanvas/ammojs/robot_lab/) | [`tests/playcanvas-ammojs/robot_lab.js`](../../tests/playcanvas-ammojs/robot_lab.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/robot_lab/) | [`examples/rhodonite/rapier/robot_lab/`](../../examples/rhodonite/rapier/robot_lab/) | [`tests/rhodonite-rapier/robot_lab.js`](../../tests/rhodonite-rapier/robot_lab.js) |

Use **Camera** to orbit the cell, follow Solo12, follow the suction cup
from a short distance, or look down on the work area. **Wrist clearance**
warns when a higher cube is within 1.6 cube widths of the descent. The arm
prefers a clearer approach among equally urgent candidates. This is a geometric
estimate. **Last miss** reports measured horizontal or vertical misalignment.

A missed cube stays unavailable for eight seconds, even when it is the only
remaining candidate. The idle recovery only returns stationary cubes outside
the arm's working area. Cubes leaving the field are still recovered immediately.
The long-run table below predates this change. With the revised selection all
four stacks completed the first pyramid in 42.5 simulated seconds without a miss.

Two real robots share a floor. Both are read from URDF files with STL meshes
from [example-robot-data](../../assets/models/urdf/example-robot-data/README.md):

- **Solo12**, a quadruped of the Open Dynamic Robot Initiative with 12 joints,
  trots around a patrol route.
- **UR5**, an arm of Universal Robots with 6 joints, picks six cubes with a
  suction cup and stacks them into a pyramid of 3 + 2 + 1.

When the pyramid stands, Solo12 is called, runs through it, and the arm builds
it again. The sample is based on the Babylon.js Playground
[#NSFETD](https://playground.babylonjs.com/#NSFETD).

- **From URDF to Havok.** Links that a fixed joint connects become one rigid
  body, with the combined mass, centre of mass and inertia of their inertial
  elements. Every other joint is a 6-DOF constraint with one free axis, its
  limits, and a motor with the effort limit of the file. Each STL mesh is drawn,
  and its convex hull is the collider. The links of one robot do not collide
  with each other.
- **Solo12 walks on its joint motors.** A trot gives each foot a target in the
  frame of the body: diagonal pairs swing together for 40 % of a 0.4 s cycle,
  so all four feet are down twice a cycle. The swing path leaves and meets the
  ground with the speed of the stance feet, so a foot does not slide. Damped
  least squares IK turns the targets into joint angles. Each joint is driven
  by a velocity motor with a 3.2 N m limit, commanded with the rate of its
  target plus 45 times its angle error. Longer legs on the low side keep the
  body level. Nothing moves the body directly.
- **The UR5 plans from what it measures.** Every 0.1 s it reads the poses of
  the cubes and picks one that lies still and flat on the floor, in reach. The
  tip follows smooth paths in cylinder coordinates around the base, and 6-axis
  damped least squares IK keeps the cup pointing down. The joints use Havok's
  position motors with the effort limits of the file. The heavy links of the
  UR5 hold them without a servo loop.
- **The suction cup is a constraint.** When the cup touches the top of a cube,
  a constraint locks the cube to the wrist in the pose they have, and lets go
  above its slot. Before the cube touches down, the place is corrected for
  where the cup holds it, and an integral term takes out the sag of the arm.
- **Then it starts again.** A finished pyramid stands for 1.5 s, then Solo12
  is called to run through it. If Solo12 cannot come (manual mode or motors
  off), the arm sweeps the tower over itself after 6 s. It also does so after
  30 s without progress. With Auto Demo off, Solo12 stands and the arm goes
  home after its current move; Sweep the Tower still works.
- Click the floor to drop a ball. Click the view, then steer Solo12 with
  W A S D or the arrow keys; the Mode list switches back to the patrol.

```text
assets/
  models/
    urdf/
      example-robot-data/      Solo12 and UR5: URDF, STL meshes, LICENSE
examples/
  babylonjs/
    havok/
      robot_lab/
        index.html
        index.js               Babylon.js scene, URDF to Havok, servos, suction cup
        robot_math.js          vectors, rotations, transforms, FK, DLS IK
        stl_mesh.js            binary STL and smooth normals
        urdf_robot.js          URDF text to a tree of bodies and joints
        solo_controller.js     trot gait, leg IK and autopilot of Solo12
        stacking_task.js       pick, stack, call Solo12, sweep
```

The last five files know neither the renderer nor the physics engine.

Things to know:

- **The legs of Solo12 get more inertia than the file gives them.** A joint of
  Havok is only as stiff as the lighter of its two bodies allows (see
  [Dexterous Hand](dexterous_hand.md)). A lower leg and its
  foot weigh 38 g and turn about their length with only 2e-6 kg m^2. With the
  inertia of the file, the swing legs shook. The stance joints gave way by up
  to 8.6 degrees, and the body bounced up and down at 0.19 m/s RMS. So each
  principal moment of a leg body is raised to at least 5e-4 kg m^2, about the
  largest moment of an upper leg. The rotor of a geared motor adds inertia at
  a joint in the same way. The masses stay those of the file. On the patrol
  this took the mean error of the feet from 13.3 mm to 2.5 mm and the vertical
  speed of the body from 194 to 58 mm/s RMS. The walking speed went from 73 %
  to 100 % of the commanded speed.
- **Havok rounds the edges of box and cylinder shapes**, and the physics viewer
  draws only their core, 15 mm smaller on every side for a box. The cubes,
  floor, rails, pedestal and the cylinders of the suction tool are therefore
  convex hulls of their meshes, as in the other samples. A cube is a sharp
  90 mm box and is drawn so.
- Havok's position motor gives way under load on the light links of Solo12,
  so Solo12 uses velocity motors with its own position loop. The UR5 uses
  Havok's position motors.
- **Two things are put back by the page, not by physics.** If Solo12 lies on
  its side or belly for 1.4 s, it is put back on its feet. It never fell in
  the runs below. A cube that leaves the field, or that the arm cannot reach,
  is dropped back onto the supply place. The panel counts both.
- When the pyramid has been run through, cubes often lie close around it. A
  pick can then fail, because the wrist comes down on the cubes beside it;
  that cube is left alone for 8 s. When two cubes lie in the way of the next
  slot, the arm takes one to a free place first, so it does not put a cube
  down on the other.
- The UR5 file names COLLADA visual meshes, which are not loaded; the
  collision meshes are drawn instead.
- The robots are computed in the frames of URDF (right-handed, Z up). The scene
  is left-handed with Y up, and the point (x, y, z) of URDF is the point
  (x, z, y) of the scene. Swapping two axes is a reflection, so an axis of
  rotation changes its sign between the two (see `toQ` and the joint axes in
  `index.js`).
- Physics runs at **960 Hz**. In headless Chrome, 600 simulated seconds took
  65 s of wall time.

## On the other stacks

The three other stacks run the five modules of the Babylon.js sample byte for
byte, and the same 13 tests with the same thresholds; all of them pass. Their
scenes are right-handed with Y up, and the point (x, y, z) of URDF is the
point (x, z, -y) of the scene. That is a rotation, so no axis changes its
sign. What their engines do differently is in their notes, with the numbers.

- **Joints and drives.** PhysX makes each robot one articulation. The legs
  have velocity drives, and the UR5 has position drives of 2e5 N m/rad within
  the efforts of the file. Ammo.js uses hinge constraints, whose motors take
  an impulse per step, the effort times the step. Bullet measures their
  angles the other way round. Rapier uses impulse joints with one free axis,
  with its velocity motor on the legs and its position motor on the UR5.
  Every leg has the same velocity loop as in the Babylon.js sample: gain 45,
  3.2 N m. Every leg body has the same inertia floor of 5e-4 kg m^2. Rapier
  does not need it: with the inertia of the file the feet stay 1.5 mm from
  their targets (1.0 mm with the floor), and Solo12 does not fall.
- **Solo12 walks a little more smoothly than on Havok.** On the 20 s patrol
  the feet stay 1.2 mm (PhysX), 0.7 mm (Ammo.js) and 1.0 mm (Rapier) from
  their targets, against 2.5 mm. The body moves up and down at 33, 29 and
  29 mm/s RMS, against 58. Roll and pitch are the same as on Havok, 0.55 to
  0.74 degrees RMS.
- **Shapes.** Only Havok rounds the edges of boxes. PhysX and Rapier make the
  cubes, floor, rails and pedestal plain boxes, and Rapier makes the tool
  parts cylinders. Ammo.js makes them boxes too, with margins of 40 mm for
  the floor, 10 mm for the rails and pedestal and 1 mm for the cubes. On a
  floor that was a hull, or a box with a margin of 4 mm or less, Solo12
  walked badly in one direction only: along -X it covered 0.3 to 0.5 m of
  1.4 m in 4 s, with 4 to 5 degrees of roll. On the floor with a 40 mm margin,
  all four directions covered 1.37 to 1.41 m. The rounded edges of that floor
  lie under the rails. The STL meshes are convex hulls everywhere.
- **The suction cup** is a D6 joint with all axes locked (PhysX), a
  `btGeneric6DofConstraint` with all axes locked (Ammo.js), and a fixed
  joint (Rapier). In this build of Ammo.js, a `btFixedConstraint` whose
  frames are turned against its bodies does not hold their orientation. In a
  test with two free boxes, one component of the relative quaternion was
  0.99 off within 1 s. In the sample, the arm whipped by up to 0.56 m when it
  gripped a cube.
- **Filters.** PhysX lets two shapes collide when either one's filter lets
  them, so the pedestal leaves the arm out of its mask.
- **Balls** bounce to 176 mm (PhysX), 174 mm (Ammo.js) and 172 mm (Rapier),
  against 174 mm on Havok. Bullet finds the contact of a ball with the floor
  about 1.9 mm early and closed only that gap in the step: the ball stopped
  from 3.2 m/s without a bounce. Balls therefore have a contact processing
  threshold of 0.
- **The first pyramid takes 42.5 s on all four**, and Solo12 is called at
  44.7 s. After a run-through the cubes lie differently on each engine, so the
  long runs differ:

  | 600 simulated seconds | Havok | PhysX | Ammo.js | Rapier |
  |:--|--:|--:|--:|--:|
  | Pyramids and run-throughs | 11 | 11 | 9 | 10 |
  | Picks | 73 | 67 | 65 | 67 |
  | Missed picks | 12 | 6 | 17 | 18 |
  | Cubes moved out of the way | 13 | 3 | 4 | 12 |
  | Cubes put back | 3 | 13 | 16 | 6 |
  | Sweeps | 0 | 1 | 0 | 1 |
  | Falls of Solo12 | 0 | 0 | 0 | 0 |
  | Wall time in headless Chrome | 65 s | 84 s | 171 s | 159 s |

  - **PhysX:** 7 of the 13 cubes put back lay out of reach after a
    run-through, 0.84 to 1.03 m from the base of the arm (it reaches 0.83 m).
    The cause was not isolated. Its sweep came after a run-through left a
    cube on two others, 32 mm from its slot. The task cannot clear such a
    cube, so the arm swept the tower after 30 s without progress.
  - **Rapier:** a cube that the wrist presses into the floor sinks into it.
    After missed picks, cubes lay 10 to 21 mm too low. On a test bench, a
    cube of 0.12 kg pressed with 300 N sank 17.66 mm. The contact frequency,
    the number of substeps and the step did not change this. This probably
    causes the extra missed picks.
  - **Ammo.js:** the extra missed picks and cubes put back were not looked
    into.

  Two runs on PhysX gave the same numbers. On Ammo.js the arm started again
  12.1 to 18.2 s after the run-through in three runs of the tests.

## Validation

Validation of the Babylon.js + Havok sample on Windows / headless Chrome (WebGL 2, SwiftShader); the other
stacks are validated in their notes:

| Check | Result |
|:--|:--|
| Robot files | Solo12: 13 bodies, 12 revolute joints, 2.500 kg. UR5: 7 bodies, 6 joints, 20.994 kg. 17 STL files, 36,204 triangles. Merged bodies keep the link masses |
| IK | UR5 reached a 6-DOF goal within 0.0001 mm and 0.0001 deg; a Solo12 leg reached a foot target within 0.0001 mm |
| Masses in Havok | Every Havok body has the mass of its links (worst difference 4e-7 kg) |
| Standing | Body at 225 mm, tilt 0.0 deg, speed 0, joint errors at most 0.44 deg |
| Leg motors off / on | The body sank to 25 mm, then stood up again on its motors to 225 mm, without being put back |
| Manual walk | 1.80 m forward for 1.90 m commanded in 4 s, 0.02 m sideways; turned 215 deg for 215 deg commanded in 3 s; tilt at most 2.6 deg |
| Patrol | Over 20 s: roll / pitch 0.72 / 0.61 deg RMS, at most 2.7 deg; vertical speed 58 mm/s RMS; walked 5.63 m for 5.63 m commanded; feet 2.5 mm from their targets on average |
| Suction cup | The held cube rose 309 mm with the cup and stayed within 0.93 mm of it |
| Pyramid | Built in 42.5 s with 6 picks, no missed pick, no cube put back |
| Run through | Solo12 was called at 44.7 s and knocked the pyramid down at 52.1 s; the arm started again 13.1 s later. No fall |
| 600 s | 11 pyramids built, 11 run-throughs, 73 picks, 12 missed picks, 13 cubes moved out of the way, 3 cubes put back, no sweep, no fall |
| Balls | A ball dropped from 0.6 m bounced to 174 mm and was cleared after 14 s |
| Pause / Step | A paused frame did not advance; each Step advanced one tick |
| Reset | Four resets, with and without physics shapes, a ball and a held cube, left the same objects. Reset restored Auto Demo, the patrol, the leg motors and the hidden physics shapes |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/robot_lab/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/robot_lab/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/robot_lab/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/robot_lab/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/robot_lab.js')).runRobotLabTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/robot_lab.js')).runRobotLabTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/robot_lab.js')).runRobotLabTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/robot_lab.js')).runRobotLabTests();
```

[Back to the list of samples](../../README.md#samples)
