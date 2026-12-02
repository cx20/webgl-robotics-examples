# Rhodonite + Rapier

The Rhodonite ports render with the engine's ESM primitives and materials while
Rapier owns every dynamic body and joint. `rhodonite-rapier-common.js` keeps
Rhodonite setup, renderer fallback, primitive creation, fixed-step stepping,
Rapier body/joint helpers, camera controls and transform synchronization in one
place.

- **Pinned modules.** Rhodonite **0.27.0** and
  `@dimforge/rapier3d-compat` **0.21.0** are imported directly from jsDelivr.
  The compat module includes its WASM binary, so there is no build step.
- **Joints and motors.** Robot and mechanism links use Rapier impulse revolute,
  prismatic, fixed, spherical or generic constraints. Revolute/prismatic
  motors use Rapier's force-based model and `setMotorMaxForce`; hard limits are
  explicitly installed with `setLimits`.
- **Rendering / physics split.** Controllers update motor commands first, then
  call `World.step()` at 1/240 s (Mobile Robot: 1/120 s). Rhodonite entity
  transforms are copied from measured Rapier body poses only after each step.
- **Coordinates.** Task targets and readouts use the Babylon.js frame. At the
  boundary to Rhodonite and Rapier, a point or force becomes `(x, y, -z)`,
  a rotation axis becomes `(-x, -y, z)`, and a quaternion becomes
  `(-x, -y, z, w)`. Meshes and colliders therefore agree: in Tower of Hanoi,
  for example, the table is in front of the arm with peg A on the left.
  The orbit camera uses the reflected Babylon.js position and target on startup
  and Reset. URDF Loader keeps its own URDF-to-scene convention and framing;
  Cube Solver Hand already converts both the cube and its camera.
- **WebGPU / WebGL 2.** Rhodonite asks for `ProcessApproach.WebGPU` first and
  retries `WebGL2` in Auto mode. `?renderer=webgpu` and `?renderer=webgl` force
  one backend. The shared orbit camera follows the responsive parent canvas.
- **Mass properties and reset.** Collider density derives the requested SI mass;
  the URDF sample applies principal inertia and center of mass explicitly.
  Reset frees the Rapier world, deletes Rhodonite entities and restores camera,
  gravity, controls and render flags without object-count growth.
- **Vacuum Gripper.** The suction is a pair of opposite forces on the payload
  and the cup, as in the Babylon.js sample; a fixed joint used to hold the
  payload. A force that is added to a Rapier body stays until it is removed,
  so each step applies the force as an impulse of force * step. The payload
  hangs by the friction of the cup, and comes to rest 5.9 mm from the target
  (0.24 mm with the joint).
- **Cube Solver Hand.** The generic joint of Rapier 0.21 has no motor, so each
  pad turns on a carrier body of 10 g that slides on a prismatic joint. Before
  every step the colliders of the cube are given their own size again, which
  makes Rapier drop the contacts of the step before: without that the cube came
  to rest on contacts that no longer existed, 11.7 mm above the floor of the
  cup, and rolls failed about half the time. The world uses 32 substeps, 4 PGS
  passes, a contact frequency of 240 Hz and a prediction distance of 2 mm. A new
  cube starts 0.5 mm above the cup. Colours are converted from sRGB, and the
  sample has its own camera and lights for a hand of 0.6 m.
- **Physics shapes.** Show Physics Shapes draws every Rapier collider as a
  wireframe of lines: the edges of a box and a diagonal of each face, the rims
  and spokes of a cylinder, meridians and parallels of a sphere. A compound
  collider is drawn as its parts, and the floor is a shape too. The lines are
  magenta, because white lines, as in the other stacks, do not show on the
  light surfaces of these samples. They are 1 mm outside the shape, so a mesh
  of the same size does not hide them. The shapes used to be translucent
  surfaces of the size of the meshes, which were not drawn at all.

```text
examples/
  rhodonite/
    rapier/
      rhodonite-rapier-common.js
      robot_arm/
      robot_arm_6dof/
      forward_kinematics/
      inverse_kinematics/
      joint_motor_control/
      payload_and_torque/
      parallel_gripper/
      pick_and_place/
      vacuum_gripper/
      tower_of_hanoi/
      delta_robot/
      mobile_robot/
      quadruped_robot/
      humanoid_robot/
      urdf_loader/
      conveyor_belt/
      fruit_sorting_robot/
```

## Samples

Each sample has a page of its own; what it says holds for this stack too, apart from the points above.

- [Robot Arm (3 DOF)](../samples/robot_arm.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/robot_arm/), [`examples/rhodonite/rapier/robot_arm/`](../../examples/rhodonite/rapier/robot_arm/)
- [Robot Arm (6 DOF)](../samples/robot_arm_6dof.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/robot_arm_6dof/), [`examples/rhodonite/rapier/robot_arm_6dof/`](../../examples/rhodonite/rapier/robot_arm_6dof/)
- [Forward Kinematics (FK)](../samples/forward_kinematics.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/forward_kinematics/), [`examples/rhodonite/rapier/forward_kinematics/`](../../examples/rhodonite/rapier/forward_kinematics/)
- [Inverse Kinematics (IK)](../samples/inverse_kinematics.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/inverse_kinematics/), [`examples/rhodonite/rapier/inverse_kinematics/`](../../examples/rhodonite/rapier/inverse_kinematics/)
- [Joint Motor Control](../samples/joint_motor_control.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/joint_motor_control/), [`examples/rhodonite/rapier/joint_motor_control/`](../../examples/rhodonite/rapier/joint_motor_control/)
- [Payload and Torque](../samples/payload_and_torque.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/payload_and_torque/), [`examples/rhodonite/rapier/payload_and_torque/`](../../examples/rhodonite/rapier/payload_and_torque/)
- [Parallel Gripper](../samples/parallel_gripper.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/parallel_gripper/), [`examples/rhodonite/rapier/parallel_gripper/`](../../examples/rhodonite/rapier/parallel_gripper/)
- [Pick and Place](../samples/pick_and_place.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/pick_and_place/), [`examples/rhodonite/rapier/pick_and_place/`](../../examples/rhodonite/rapier/pick_and_place/)
- [Vacuum Gripper](../samples/vacuum_gripper.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/vacuum_gripper/), [`examples/rhodonite/rapier/vacuum_gripper/`](../../examples/rhodonite/rapier/vacuum_gripper/)
- [Tower of Hanoi](../samples/tower_of_hanoi.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/tower_of_hanoi/), [`examples/rhodonite/rapier/tower_of_hanoi/`](../../examples/rhodonite/rapier/tower_of_hanoi/)
- [Cube Solver Hand](../samples/cube_solver_hand.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/cube_solver_hand/), [`examples/rhodonite/rapier/cube_solver_hand/`](../../examples/rhodonite/rapier/cube_solver_hand/)
- [Delta Robot](../samples/delta_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/delta_robot/), [`examples/rhodonite/rapier/delta_robot/`](../../examples/rhodonite/rapier/delta_robot/)
- [Mobile Robot](../samples/mobile_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/mobile_robot/), [`examples/rhodonite/rapier/mobile_robot/`](../../examples/rhodonite/rapier/mobile_robot/)
- [Quadruped Robot](../samples/quadruped_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/quadruped_robot/), [`examples/rhodonite/rapier/quadruped_robot/`](../../examples/rhodonite/rapier/quadruped_robot/)
- [Humanoid Robot](../samples/humanoid_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/humanoid_robot/), [`examples/rhodonite/rapier/humanoid_robot/`](../../examples/rhodonite/rapier/humanoid_robot/)
- [URDF Loader](../samples/urdf_loader.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/urdf_loader/), [`examples/rhodonite/rapier/urdf_loader/`](../../examples/rhodonite/rapier/urdf_loader/)
- [Conveyor Belt](../samples/conveyor_belt.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/conveyor_belt/), [`examples/rhodonite/rapier/conveyor_belt/`](../../examples/rhodonite/rapier/conveyor_belt/)
- [Fruit Sorting Robot](../samples/fruit_sorting_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/fruit_sorting_robot/), [`examples/rhodonite/rapier/fruit_sorting_robot/`](../../examples/rhodonite/rapier/fruit_sorting_robot/)

## Validation

The 3 DOF baseline's full regression passed on both WebGL 2 and WebGPU.
Every additional Rhodonite page initialized Rapier and rendered an actual
WebGPU device without console errors; each focused physics regression was run
on WebGL 2.

| Sample group | Validation |
|:--|:--|
| Robot Arm (3 DOF) | Four independent targets settled within 0.082 deg; all six forced stops stayed within 0.050 deg; Auto Demo lag 0.418 deg; gravity/90 N m cap behaved physically |
| 3 DOF endurance / renderer | Identical poses at simulated 30, 60 and 144 FPS; ten minutes had 0.00184 mm maximum anchor separation, 2.848 m maximum body distance and 0.909 rad/s maximum angular speed; 20 resets kept 6 bodies, 6 colliders, 3 joints and 47 render entities |
| 6 DOF arm / FK / IK / motor control / payload | 6 DOF hard limits overshot at most 0.015 deg; FK was within 0.035 mm / 0.002 deg in a ten-minute run; continuous IK stayed within 8.7 mm / 0.371 deg; sine, saturation, overload, pause/step, four payload stages and reset checks passed |
| Parallel Gripper / Pick and Place / Vacuum / Hanoi | Gripper lift slipped 1.26 mm; Pick and Place placed the object 0.72 mm from target with 0.80 mm maximum in-grip slip; with 2 N per finger, or with 8 N on the 4 kg object, the object slid out of the fingers at the lift and stayed on the Pick tray; the vacuum held the payload with 23.9 N and no joint and placed it within 5.9 mm, and with the vacuum switched off on the way the payload fell 0.34 m in 0.4 s; the 3-disk Hanoi task solved 7 moves in 73.83 s, with 1.76 mm peg-axis error and 4.29 mm slip |
| Delta / Mobile / Quadruped / Humanoid | Delta Auto Demo stayed within 1.56 mm; mobile waypoint and safety-stop modes completed. With the caster on the correct side of the axle, the low-friction preset uses the slider minimum (0.10); all four waypoints were reached with 2.97 m maximum odometry error versus 0.23 m in normal mode. Quadruped Crawl/Trot moved 2.86 m with 169 mm stance slip; humanoid completed six contact-gated steps and 1.009 m of travel with 2.74 mm slip |
| URDF / Conveyor / Sorting | Three URDF models parsed and moved with mass/COM/inertia; fixed descendants merge into movable bodies, and massless-intermediate, limitless-continuous and rotated-prismatic-frame cases were checked. SCARA wrote the whole "hello" (1.62 m of line) with 739 ink points and no gap above 1.3 mm, and a second text on top by moving the oldest of its 1200 points; conveyor delivered 6 boxes with 2.0 mm mean station error and identical 30/60/144 FPS stepping; normal sorting produced 9 correct fruit, no wrong bin, 3.7 mm platform error and physical 5.11° / 109.99° shoulder stops |
| WebGPU / responsive / cleanup | All 17 Rhodonite pages reported a real WebGPU renderer and non-empty Rapier world. Every page had no horizontal overflow at a 390 px-wide viewport, no visible error, and the focused Reset tests restored body/collider/joint/entity counts |
| Physics shapes (WebGL 2) | In all 17 samples every collider, and every part of a compound collider, has a wireframe of its size at its place: 5 to 88 shapes for each sample, the floor included. The largest difference is 1.8 mm, of which 1 mm is the distance of the lines from the shape. The switch hides all of them |

The Rhodonite Hanoi UI exposes the validated three-disk physical task; its
engine-independent solver is checked from one to five disks. The 4/5-disk
Rapier contact solve remains outside the verified scope. Ten-minute checks are
accelerated simulation time rather than wall-clock rendering soaks. Firefox,
Safari, physical mobile devices, WebGL 1-only hardware and multi-hour operation
were not verified.

## Run the tests

Open a sample of this stack, wait for the controls, then run its line in the browser console:

```javascript
(await import('../../../../tests/rhodonite-rapier/robot_arm.js')).runRobotArmTests();
(await import('../../../../tests/rhodonite-rapier/robot_arm_6dof.js')).runRobotArm6DofTests();
(await import('../../../../tests/rhodonite-rapier/forward_kinematics.js')).runForwardKinematicsTests();
(await import('../../../../tests/rhodonite-rapier/inverse_kinematics.js')).runInverseKinematicsTests();
(await import('../../../../tests/rhodonite-rapier/joint_motor_control.js')).runJointMotorControlTests();
(await import('../../../../tests/rhodonite-rapier/payload_and_torque.js')).runPayloadAndTorqueTests();
(await import('../../../../tests/rhodonite-rapier/parallel_gripper.js')).runParallelGripperTests();
(await import('../../../../tests/rhodonite-rapier/pick_and_place.js')).runPickAndPlaceTests();
(await import('../../../../tests/rhodonite-rapier/vacuum_gripper.js')).runVacuumGripperTests();
(await import('../../../../tests/rhodonite-rapier/tower_of_hanoi.js')).runTowerOfHanoiTests();
(await import('../../../../tests/rhodonite-rapier/cube_solver_hand.js')).runCubeSolverHandTests();
(await import('../../../../tests/rhodonite-rapier/delta_robot.js')).runDeltaRobotTests();
(await import('../../../../tests/rhodonite-rapier/mobile_robot.js')).runMobileRobotTests();
(await import('../../../../tests/rhodonite-rapier/quadruped_robot.js')).runQuadrupedRobotTests();
(await import('../../../../tests/rhodonite-rapier/humanoid_robot.js')).runHumanoidRobotTests();
(await import('../../../../tests/rhodonite-rapier/urdf_loader.js')).runUrdfLoaderTests();
(await import('../../../../tests/rhodonite-rapier/conveyor_belt.js')).runConveyorBeltTests();
(await import('../../../../tests/rhodonite-rapier/fruit_sorting_robot.js')).runFruitSortingRobotTests();
```

[Back to the overview](../../README.md)
