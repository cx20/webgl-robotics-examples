# Robot Lab

[<img src="../../assets/screenshot/robot_lab.jpg" width="480" alt="Robot Lab">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_lab/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_lab/) | [`examples/babylonjs/havok/robot_lab/`](../../examples/babylonjs/havok/robot_lab/) | [`tests/robot_lab.js`](../../tests/robot_lab.js) |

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

## Validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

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

To run the tests, open the sample, wait for the controls, then run this in the browser console:

```javascript
(await import('../../../../tests/robot_lab.js')).runRobotLabTests();
```

[Back to the list of samples](../../README.md#samples)
