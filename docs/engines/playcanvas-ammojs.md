# PlayCanvas + Ammo.js

The PlayCanvas ports keep the primitive geometry, controls, task logic and
physics quantities of the corresponding Babylon.js / three.js samples. Their
shared `ammo-common.js` keeps PlayCanvas / Ammo setup separate from each robot
or task controller.

- **Pinned modules.** PlayCanvas is an ES module from its 2.24.3 npm release.
  Ammo is the matching `ammo.wasm.js` / `ammo.wasm.wasm` pair from the
  PlayCanvas Engine 2.24.3 tag, with the adjacent `ammo.js` fallback.
- **Physics V2 equivalent.** PlayCanvas `RigidBodyComponentSystem` and
  `JointComponentSystem` create the actual Bullet bodies and Hinge joints. The
  world runs in fixed 1/240 s steps and the auto physics update is disabled, so
  the sample controller supplies every motor command immediately before Ammo
  advances a step.
- **Mirrored Z.** Babylon.js is left-handed and PlayCanvas right-handed. As in
  the three.js ports, the PlayCanvas scenes mirror Z: kinematics, task logic and
  the numbers in the GUI stay in the left-handed frame of the Babylon.js
  samples, and points are mirrored only where they meet the scene. A turn about
  the axis (x, y, z) there is a turn about (-x, -y, z) here, by the same angle,
  so a robot takes the same pose at the same joint angles, and each camera
  starts at the mirror of the Babylon.js camera and sees the scene from the
  same side. Most ports used to take the left-handed numbers as they were and
  drew the mirror image of the Babylon.js scene.
- **Hinge motors.** J1 turns about -Y, the mirror of +Y in Babylon.js; J2 and
  J3 turn about the arm-chain Z axis. PlayCanvas reports hinge speed in degrees
  per second and scales its torque cap by the fixed timestep. The measured
  angle is unwrapped into each joint's range, because J3 spans the Ammo wrap at
  +/-180 degrees.
- **Additional constraints.** The six-axis arms and closed delta mechanism use
  Hinge and Fixed joints; grippers use Slider joints for the fingers; the
  suction of the Vacuum Gripper is a pair of opposite forces on the payload
  and the cup, as in the Babylon.js sample, and no joint; the Hanoi
  disks are compound collision rings; the mobile and legged robots use driven
  wheel or limb Hinge joints and planar guides. Direct transforms drive only
  kinematic views and static fixtures, not joint motion.
- **Conveyor belts.** A belt is a kinematic body that stays in place. Bullet
  takes the velocity of a kinematic body from where the body was one step
  before, so before every step a belt is put one step of its travel ahead and
  told that it comes from its own place, and after the step it is put back.
  The friction of the contact then carries the boxes and the fruit. A script
  used to push them toward the belt speed with a force, on belts without
  friction. Bullet multiplies the frictions of the two bodies, so a belt has
  the friction of the line and a box or a fruit has 1; contacts are solved
  with two friction directions. The infeed belt of the Conveyor Belt lies 2 mm
  above the main belt, which the other stacks do not need. With level belts
  Bullet shared the weight of a box that lay on both belts in a different way
  for each box: the boxes left the infeed belt at 0.40 to 0.69 m/s, turned by
  up to 5 deg, and their spacing varied by 5%. With the step a box lies on the
  infeed belt alone until its centre of mass has passed the end of it, and
  rides at the speed of that belt until its rear end has left it.
- **Stack timing.** Most samples run a local accumulator at 1/240 s. The Mobile
  Robot retains the 1/120 s calibration of the other stacks. The URDF loader,
  belts and fruit sorter supply controller updates immediately before each
  Ammo step so the task can be advanced deterministically in tests.
- **WebGPU / WebGL 2.** The application asks `createGraphicsDevice` for WebGPU
  first and WebGL 2 second. A forced `?renderer=webgl` request loads WebGL 2.
  The canvas follows the parent layout instead of filling the entire window.
- **Reset.** The robot entity hierarchy is destroyed and rebuilt. Counts of
  rigid bodies, collision components, joints and render components stay fixed
  across resets, and gravity, controls, display flags and camera are restored.
- **Cube Solver Hand.** This Ammo build binds no angular motor of a slider, so
  a plate of 20 g between each fingertip and its pad slides, and the pad turns
  on it. A slider takes its force limit unscaled, and this Bullet build turns
  it into F / step^2, so the sample passes F * step^2; the test measures 12.0 N
  per pad. The disks of the pads and the palm are 16-sided prisms of 8 boxes:
  on Bullet cylinders the cube crept by 1 to 2 mm. Bullet multiplies two
  frictions, so the cube has 0.6 and everything it touches 1.0. The solver uses
  100 iterations, two friction directions, split impulse for every overlap and
  a slop of 0.05 mm. The build binds neither the friction mode nor the slop:
  the sample writes them into `btContactSolverInfo` after it has checked the
  layout of that structure, and stops with an error if the layout differs.
  Without two friction directions a held cube slid down at about 4 cm/s.
  Reset makes a new Bullet world, so a run after Reset does not depend on what
  happened before it.
- **Slider motors.** PlayCanvas hands the force limit of a slider motor to
  Bullet as it is, and this build of Bullet multiplies it by the step rate
  where it should divide by it: a limit of F pushes with F / step^2. The
  samples pass F * step^2 (`sliderForceLimit()` in `ammo-common.js`). Passed
  unscaled, the 35 N of a finger were up to 2 MN. In the Tower of Hanoi the
  fingers closed through the disk to their smallest gap and pressed it out
  below their tips, and the puzzle still ended solved, because a disk that
  hung under the gripper fell onto its peg. In the Parallel Gripper a finger
  pushed with 234 N, and 5 N of effort held the stroke of the URDF SCARA,
  which carries 10 N. The limit of a hinge is a torque: PlayCanvas scales that
  one itself.
- **Finger friction.** By default Bullet solves the friction of a contact along
  one direction, and an object between two fingers crept down at about 2 cm/s
  however hard they pressed. `useTwoFrictionDirections()` in `ammo-common.js`
  sets the solver mode with friction in both directions of a contact, and
  split impulse for every overlap: without the latter two Hanoi disks shook
  for a second after one was put on the other. This build of Ammo does not
  bind the mode, so it is written into the memory of the solver settings after
  a check of their layout, and the page stops with an error if the layout
  differs. The Parallel Gripper, the Pick and Place and the Tower of Hanoi use
  it. The friction of the contacts carries the object now: the Pick and Place
  and the Tower of Hanoi no longer add a force that stood in for it, and what a
  grip can carry is 2 * grip force * friction (Bullet multiplies the friction
  of the two bodies).
- **Physics shapes.** Show Physics Shapes draws every collision shape as a
  white wireframe, as the Babylon.js and three.js samples do: a mesh of the
  size of the shape at the place of its body, drawn with
  `RENDERSTYLE_WIREFRAME`. The floor is a shape too. The materials of the
  meshes are drawn a little deeper (`depthBias`), so a mesh does not hide the
  wireframe of a shape of its own size. The shapes used to be translucent blue
  surfaces of the size of the meshes, which could not be told from the meshes.
  The Humanoid Robot has no such switch.

```text
examples/
  playcanvas/
    ammojs/
      ammo-common.js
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

Each sample directory contains its `index.html`, `index.js` and only the
engine-independent helpers it needs.

## Samples

Each sample has a page of its own; what it says holds for this stack too, apart from the points above.

- [Robot Arm (3 DOF)](../samples/robot_arm.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/robot_arm/), [`examples/playcanvas/ammojs/robot_arm/`](../../examples/playcanvas/ammojs/robot_arm/)
- [Robot Arm (6 DOF)](../samples/robot_arm_6dof.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/robot_arm_6dof/), [`examples/playcanvas/ammojs/robot_arm_6dof/`](../../examples/playcanvas/ammojs/robot_arm_6dof/)
- [Forward Kinematics (FK)](../samples/forward_kinematics.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/forward_kinematics/), [`examples/playcanvas/ammojs/forward_kinematics/`](../../examples/playcanvas/ammojs/forward_kinematics/)
- [Inverse Kinematics (IK)](../samples/inverse_kinematics.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/inverse_kinematics/), [`examples/playcanvas/ammojs/inverse_kinematics/`](../../examples/playcanvas/ammojs/inverse_kinematics/)
- [Joint Motor Control](../samples/joint_motor_control.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/joint_motor_control/), [`examples/playcanvas/ammojs/joint_motor_control/`](../../examples/playcanvas/ammojs/joint_motor_control/)
- [Payload and Torque](../samples/payload_and_torque.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/payload_and_torque/), [`examples/playcanvas/ammojs/payload_and_torque/`](../../examples/playcanvas/ammojs/payload_and_torque/)
- [Parallel Gripper](../samples/parallel_gripper.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/parallel_gripper/), [`examples/playcanvas/ammojs/parallel_gripper/`](../../examples/playcanvas/ammojs/parallel_gripper/)
- [Pick and Place](../samples/pick_and_place.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/pick_and_place/), [`examples/playcanvas/ammojs/pick_and_place/`](../../examples/playcanvas/ammojs/pick_and_place/)
- [Vacuum Gripper](../samples/vacuum_gripper.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/vacuum_gripper/), [`examples/playcanvas/ammojs/vacuum_gripper/`](../../examples/playcanvas/ammojs/vacuum_gripper/)
- [Tower of Hanoi](../samples/tower_of_hanoi.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/tower_of_hanoi/), [`examples/playcanvas/ammojs/tower_of_hanoi/`](../../examples/playcanvas/ammojs/tower_of_hanoi/)
- [Cube Solver Hand](../samples/cube_solver_hand.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/cube_solver_hand/), [`examples/playcanvas/ammojs/cube_solver_hand/`](../../examples/playcanvas/ammojs/cube_solver_hand/)
- [Delta Robot](../samples/delta_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/delta_robot/), [`examples/playcanvas/ammojs/delta_robot/`](../../examples/playcanvas/ammojs/delta_robot/)
- [Mobile Robot](../samples/mobile_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/mobile_robot/), [`examples/playcanvas/ammojs/mobile_robot/`](../../examples/playcanvas/ammojs/mobile_robot/)
- [Quadruped Robot](../samples/quadruped_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/quadruped_robot/), [`examples/playcanvas/ammojs/quadruped_robot/`](../../examples/playcanvas/ammojs/quadruped_robot/)
- [Humanoid Robot](../samples/humanoid_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/humanoid_robot/), [`examples/playcanvas/ammojs/humanoid_robot/`](../../examples/playcanvas/ammojs/humanoid_robot/)
- [URDF Loader](../samples/urdf_loader.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/urdf_loader/), [`examples/playcanvas/ammojs/urdf_loader/`](../../examples/playcanvas/ammojs/urdf_loader/)
- [Conveyor Belt](../samples/conveyor_belt.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/conveyor_belt/), [`examples/playcanvas/ammojs/conveyor_belt/`](../../examples/playcanvas/ammojs/conveyor_belt/)
- [Fruit Sorting Robot](../samples/fruit_sorting_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/fruit_sorting_robot/), [`examples/playcanvas/ammojs/fruit_sorting_robot/`](../../examples/playcanvas/ammojs/fruit_sorting_robot/)

## Validation

The Robot Arm (3 DOF) baseline passed in Windows / Chromium for both WebGL 2 and
WebGPU. PlayCanvas 2.24.3 and the matching Ammo WASM assets loaded without
console errors.

| Check | Result |
|:--|:--|
| Independent targets | Four targets across J1, J2 and J3; worst settled error 0.079 deg |
| Smooth commands | Command speed changed by 2.438 deg/s per step; Auto Demo lag 0.447 deg |
| Physical joint limits | Six controller-overridden stops; worst overshoot 0.962 deg |
| Gravity and torque | Released J2 moved 55 deg under gravity and stayed at Home without gravity; 90 N m held within 0.00003 deg |
| Frame-rate independence | Identical poses at simulated 30, 60 and 144 render FPS |
| Ten simulated minutes | Joint anchors stayed within 0.297 mm; maximum body distance 2.848 m and angular speed 0.914 rad/s; no range violation |
| Reset | Twenty repeats kept 6 rigid bodies, 6 collisions, 4 joints and 43 render components; targets, torque caps, gravity, display flags and camera were restored |
| WebGPU / fallback | The full test passed on forced WebGPU. Forced WebGL 2 passed too; with `navigator.gpu` unavailable, `renderer=auto` selected WebGL 2 |
| Responsive layout | No horizontal overflow at a 390 px-wide viewport; controls remain available below the 55 vh canvas |

The sixteen additional PlayCanvas samples passed their focused WebGL 2 browser
regressions. Every page also initialized Ammo and rendered a physical world on
WebGPU; no console errors were reported. Results include:

| Sample group | Validation |
|:--|:--|
| 6 DOF arm / FK / IK / motor control / payload | Four FK presets, six independent arm targets, physical Hinge limits, four inverse-kinematics targets, sine/saturation controls, four payload stages and ten-minute arm/FK soaks passed. 6 DOF anchor separation stayed within 5.22 mm; continuous IK tracking stayed within 4.88 mm / 0.22 deg |
| Parallel Gripper / Pick and Place / Vacuum Gripper / Tower of Hanoi | Physical slider contacts and force/friction failures ran. Parallel Gripper: with 35 N set, the fingers push with 35.1 and 34.9 N (sum of the contact impulses); a 60 N grip lifts the 1 kg object 0.25 m with 1.6 mm of slip; 8 N carry it with a friction of 1.4 and do not lift it with 0.2; a cycle of the Auto Demo takes 21.9 s, with 2.7 mm of slip in the strong lift and 60.5 mm, the hover height, in the weak grip. Pick and Place left the object on the tray within 1.1 mm with 3.0 mm worst in-grip slip; with 2 N per finger, or with 8 N on the 4 kg object, the object slid out of the fingers at the lift and stayed on the Pick tray. Vacuum: the 23.9 N of the suction hold the 1 kg payload against the cup without a joint; it moved 0.1 mm under the cup and was placed within 0.6 mm, and with the vacuum switched off on the way it fell 0.35 m in 0.4 s. The verified three-disk Hanoi mode solved all seven moves in 73.83 s with the ring threaded over real peg collision shapes: the fingers hold each disk by its rim, with 1.1 mm of slip in the grip and every disk within 1.2 mm of its peg axis. With the weak grip of 1.5 N the first disk is moved, and the second slips out during the lift and falls back onto its peg |
| Delta Robot / Mobile Robot / Quadruped / Humanoid | Closed-chain Delta tracking stayed within 3.38 mm; the mobile course finished in 20.2 s with 0.120 m odometry error; quadruped Crawl/Trot and low-friction/low-torque failures completed; the humanoid made six physical, contact-gated steps and finished a 1.055 m walk |
| URDF Loader / Conveyor Belt / Fruit Sorting | Three built-in URDF models parsed and moved, the SCARA ink/slider paths ran. The belts carry by contact friction: in 2 s a box travelled 754 mm on 756 mm of belt travel, and 8 mm, at the speed it was fed with, on belts without friction. A box crossed to the main belt at 0.405 m/s, the speed of the infeed belt, and reached 0.8 m/s 0.083 s and 18.5 mm of slip after its rear end had left the infeed belt (friction * g gives 0.067 s and 13.3 mm for a box that lies flat; the box first comes down the 2 mm step); it turned 0.07 deg. Belt spacing was 0.987 to 1.009 m (mean 0.998 m) at a 0.5 m pitch, and the boxes stopped 7.9 mm before the station on average. A fruit travelled 275.5 mm on 276.3 mm of belt travel without lateral drift, and 0.005 mm on a belt without friction; the normal fruit stage sorted 17 good fruit into the correct bins with zero wrong or lost fruit |
| Renderer / cleanup | Every one of the 16 pages reported an actual WebGPU device and a populated Ammo world. Each focused suite exercised Reset; counts returned to the initial rigid bodies, collisions, joints and render components |
| URDF Loader | The stroke of the SCARA carries about 10 N: an effort of 20 N holds it at its target and 5 N let it sink to its end. The writing of "hello" is the same as before, 5 strokes of 3427 points |
| Physics shapes (WebGL 2) | In the 16 samples with the switch, every collision shape has a wireframe of its size at its place, within 0.001 mm: 5 to 88 shapes for each sample, the floor included. The switch hides all of them. In the Tower of Hanoi the capsule of a peg was 0.06 m shorter than its mesh; it has the height of the mesh now |
| Same picture as Babylon.js | The places of meshes of the same name, at the start and while the sample runs, were compared with the Babylon.js sample. In all 18 samples they are the Babylon.js places with Z negated, not their mirror image, and the cameras of the 14 samples changed for this start at the mirror of the Babylon.js camera. Before, 12 samples were the mirror image, the Mobile Robot had its chassis and caster behind the axle, and the near and far guides of the Conveyor Belt had changed places. The boxes of the Hanoi rings used to be turned about Y the wrong way, up to 90 deg across their radius; they lie along it now. Forward Kinematics, Inverse Kinematics and Payload and Torque turn Euler angles in the order of Babylon.js now, so their panels show the pitch, yaw and roll of the Babylon.js sample |

Ammo's Bullet constraints remain softer than the PhysX articulation at some
high-load contacts. Stance-foot and carried-object slip are reported rather
than replaced by direct mesh constraints. The tests
keep contacts, gravity and motor torque caps enabled.
The PlayCanvas Hanoi UI exposes the validated three-disk physics task; the
engine-independent solver is still checked for one to five disks. The 4/5-disk
Ammo contact solve remains outside the verified scope.

The ten-minute check is accelerated simulation time, not a wall-clock rendering
soak. WebGL 1-only hardware, Firefox, Safari, physical mobile devices, multi-hour
operation and real accelerator accuracy have not been verified.

## Run the tests

Open a sample of this stack, wait for the controls, then run its line in the browser console:

```javascript
(await import('../../../../tests/playcanvas-ammojs/robot_arm.js')).runRobotArmTests();
(await import('../../../../tests/playcanvas-ammojs/robot_arm_6dof.js')).runRobotArm6DofTests();
(await import('../../../../tests/playcanvas-ammojs/forward_kinematics.js')).runForwardKinematicsTests();
(await import('../../../../tests/playcanvas-ammojs/inverse_kinematics.js')).runInverseKinematicsTests();
(await import('../../../../tests/playcanvas-ammojs/joint_motor_control.js')).runJointMotorControlTests();
(await import('../../../../tests/playcanvas-ammojs/payload_and_torque.js')).runPayloadAndTorqueTests();
(await import('../../../../tests/playcanvas-ammojs/parallel_gripper.js')).runParallelGripperTests();
(await import('../../../../tests/playcanvas-ammojs/pick_and_place.js')).runPickAndPlaceTests();
(await import('../../../../tests/playcanvas-ammojs/vacuum_gripper.js')).runVacuumGripperTests();
(await import('../../../../tests/playcanvas-ammojs/tower_of_hanoi.js')).runTowerOfHanoiTests();
(await import('../../../../tests/playcanvas-ammojs/cube_solver_hand.js')).runCubeSolverHandTests();
(await import('../../../../tests/playcanvas-ammojs/delta_robot.js')).runDeltaRobotTests();
(await import('../../../../tests/playcanvas-ammojs/mobile_robot.js')).runMobileRobotTests();
(await import('../../../../tests/playcanvas-ammojs/quadruped_robot.js')).runQuadrupedRobotTests();
(await import('../../../../tests/playcanvas-ammojs/humanoid_robot.js')).runHumanoidRobotTests();
(await import('../../../../tests/playcanvas-ammojs/urdf_loader.js')).runUrdfLoaderTests();
(await import('../../../../tests/playcanvas-ammojs/conveyor_belt.js')).runConveyorBeltTests();
(await import('../../../../tests/playcanvas-ammojs/fruit_sorting_robot.js')).runFruitSortingRobotTests();
```

[Back to the overview](../../README.md)
