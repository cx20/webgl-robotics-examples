# three.js + PhysX

The three.js + PhysX samples keep the robot dimensions, joint limits, torques,
controls and Auto Demo of the Babylon.js + Havok samples. They differ in these
points:

- **Modules.** three.js and the PhysX WASM build are published only as ES
  modules, so these pages load them through an import map and
  `<script type="module">`. There is still no build step. The pinned versions
  are three.js **0.187.0** and `physx-js-webidl` **2.9.1**, a WASM build of
  NVIDIA PhysX **5.12** under the MIT license.
- **Robot arms are articulations.** PhysX solves a chain of links as one
  reduced-coordinate articulation. Its joint positions are exact: the links do
  not drift apart, and a joint angle is read without a measurement error. Each
  joint has a velocity drive with a torque limit, the same servo as the Havok
  motor. On the 6-DOF arm in Auto Demo, a chain of PhysX D6 joints lagged its
  command by up to 1.9 deg and opened its joints by 0.6 mm at the tool; the
  articulation lagged by 0.3 deg and kept its joints closed.
- **Mirrored Z.** Babylon.js is left-handed and three.js right-handed. The
  three.js scenes mirror Z, and a turn about +Y there is a turn about -Y here,
  so a robot takes the same pose at the same joint angles and the camera sees
  it from the same side.
- **Cylinders.** PhysX has no cylinder primitive. A convex hull of two rings of
  points stands in for it. By default PhysX cooks a hull with the sides that
  lie within 0.7 mm of one plane merged, so the 64-sided hull of a small
  cylinder keeps about half of its sides. The URDF Loader cooks its cylinders
  with every side kept, so their volume is within 0.2% of the round cylinder.
- **Shared module.** `examples/threejs/physx/physx-common.js` loads PhysX, steps
  a scene at 240 Hz with an accumulator, sets up the three.js stage, draws the
  physics shapes and builds articulations. PhysX objects are not garbage
  collected, so a world releases everything it created when the sample resets.
- **Left-handed math.** Kinematics, IK and the numbers in the GUI stay in the
  left-handed frame of the Babylon.js samples. `left-handed-math.js` is a classic
  script with the few Babylon.js math classes they use, so `kinematics.js` and
  `inverse_kinematics.js` are the Babylon.js files with `BABYLON.` replaced by
  `LeftHanded.`. Poses are mirrored only where they meet the three.js scene, and
  the FK and IK numbers equal those of the Babylon.js samples.
- **Joint torque.** Joint Motor Control reads the torque of each joint from the
  articulation cache (`eLINK_INCOMING_JOINT_FORCE`) instead of from the motor.
  Its mode D uses the position drive of the articulation (a spring and damper
  with a torque limit) in place of the Havok position motor.
- **Payload.** The payload of Payload and Torque is a link of the arm's
  articulation. With the payload off it keeps a mass of 0.001 kg and does not
  feel gravity, because an articulation link cannot be removed while it runs.
- **Contacts.** The filter shader of `physx-js-webidl` lets two shapes collide
  only when the group of each is in the collision mask of the other, which is
  also the rule of Havok, and a shape without filter data collides with
  nothing. Every shape therefore gets a group and a mask; by default it is in
  every group and collides with every group, like a Babylon.js shape. Contact
  events come from a simulation event callback. A touch is reported within the
  sum of the contact offsets of two shapes (2 cm each by default), so the
  fingers, cups, objects and trays use 2 mm.
- **Friction.** PhysX combines two frictions by their average and Havok by the
  smaller one; the materials use the smaller one. By default the PGS solver of
  PhysX applies friction only in its last iterations: an object that slid down
  between two fingers drifted sideways by up to half its fall, and with
  friction in every iteration it slides straight. The TGS solver also removed
  the drift, but it made the joint servos of the arms track less closely.
- **Grippers.** A finger is a link of the arm's articulation on a prismatic
  joint whose velocity drive pushes with at most the grip force, and the joint
  position is the finger offset. A gripped object or disk gets 32 position
  iterations; with the default 4 it jittered in the grasp, and the grasp state
  flickered between `GRASPED` and `SLIPPING`. The suction of the Vacuum Gripper
  is a pair of opposite forces on the object and the cup, as in the Babylon.js
  sample.
- **Disks.** A Hanoi disk is one body with 24 box shapes around its hole, and
  its mass and moments of inertia are those of a solid ring.
- **Closed chains.** An articulation is a tree. The Delta Robot's base, upper
  arms and rods form one; six D6 joints of PhysX, outside the articulation,
  tie the rods to the free platform, and a seventh keeps the platform level
  like the orientation guide of the Babylon.js sample.
- **Vehicles and legged robots.** The Mobile Robot, Quadruped and Humanoid are
  articulations with a floating root link. Their planar guides are D6 joints
  to the world. The Mobile Robot steps at 120 Hz, as in the Babylon.js sample.
- **Calibrations of the physics.** Some values of the Babylon.js samples were
  measured on Havok, and PhysX needs its own. The wheel odometry of the Mobile
  Robot uses a rolling radius of 0.17966 m and a track width of 1.1552 m from
  a straight-line and a spin-in-place run (Havok: 0.1796 m and 1.0812 m). The
  Quadruped uses 32 solver iterations and a drive damping of 2000 N m s/rad on
  its legs: with fewer iterations the stance feet slid 0.4 m over the walk,
  and with the stiffest drive the body was kicked up when the gait settled.
  Its low-friction floor has friction 0.001, because with PhysX the slow
  crawl still walks on 0.005.
- **Conveyor belts.** A belt is a kinematic actor. Before every step it is sent
  one step of the belt travel ahead, and after the step it is put back, so
  contacts carry the boxes and the fruit by friction while the belt stays in
  place, as the animated Havok body with a teleport pre-step does in the
  Babylon.js samples. The suction cup of the Fruit Sorting Robot holds a fruit
  with a locked D6 joint.
- **URDF robots are articulations.** The URDF Loader builds one articulation
  per robot. Links that fixed joints connect form one link of it with their
  combined mass properties, as in the Babylon.js sample, and every movable
  joint of the URDF is a joint of the articulation. From the URDF frame to the
  mirrored scene is a proper rotation, (x, y, z) to (x, z, -y), so a joint
  turns and slides in the sense of the URDF about the turned axis, and its
  joint position is the URDF joint position.
- **Cube Solver Hand.** The hand is one articulation of 22 links on its base.
  PhysX has no joint that slides and turns, so a link of 5 g without a shape
  sits between each fingertip and its pad. The hand and the cube use 32
  position and 8 velocity iterations: with the default 4 and 1 the fingers did
  not reach the height of a lift. The two halves of a cube with an unlocked
  layer are joined by a D6 joint; its drive with the target 0 is the dry
  friction, with the limit given as an impulse per step. A wall of the cup is
  two boxes, upright and leaning, with the inner faces of the Babylon.js hull.
- **WebGL only.** The three.js WebGPU renderer uses another material system and
  is not used yet.

Units of PhysX that the samples rely on, measured in the browser: an inertia is
in kg m^2 (Havok takes it for a mass of 1); the force limit of a joint drive is
an impulse per step unless the constraint flag `eDRIVE_LIMITS_ARE_FORCES` is set;
and a D6 drive turns the opposite way to the sign of its target velocity.
`getGlobalPose()` returns an object that the next call overwrites, so a pose is
copied before another one is read.

Unlike the reference's development-library URLs, these URLs are versioned for
reproducibility. The GUI is plain HTML; there are no external models, textures,
GUI frameworks or bundlers. The URDF models of the URDF Loader sample are text
files of this repository, made of boxes, cylinders and spheres.

## Samples

Each sample has a page of its own; what it says holds for this stack too, apart from the points above.

- [Robot Arm (3 DOF)](../samples/robot_arm.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/robot_arm/), [`examples/threejs/physx/robot_arm/`](../../examples/threejs/physx/robot_arm/)
- [Robot Arm (6 DOF)](../samples/robot_arm_6dof.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/robot_arm_6dof/), [`examples/threejs/physx/robot_arm_6dof/`](../../examples/threejs/physx/robot_arm_6dof/)
- [Forward Kinematics (FK)](../samples/forward_kinematics.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/forward_kinematics/), [`examples/threejs/physx/forward_kinematics/`](../../examples/threejs/physx/forward_kinematics/)
- [Inverse Kinematics (IK)](../samples/inverse_kinematics.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/inverse_kinematics/), [`examples/threejs/physx/inverse_kinematics/`](../../examples/threejs/physx/inverse_kinematics/)
- [Joint Motor Control](../samples/joint_motor_control.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/joint_motor_control/), [`examples/threejs/physx/joint_motor_control/`](../../examples/threejs/physx/joint_motor_control/)
- [Payload and Torque](../samples/payload_and_torque.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/payload_and_torque/), [`examples/threejs/physx/payload_and_torque/`](../../examples/threejs/physx/payload_and_torque/)
- [Parallel Gripper](../samples/parallel_gripper.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/parallel_gripper/), [`examples/threejs/physx/parallel_gripper/`](../../examples/threejs/physx/parallel_gripper/)
- [Pick and Place](../samples/pick_and_place.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/pick_and_place/), [`examples/threejs/physx/pick_and_place/`](../../examples/threejs/physx/pick_and_place/)
- [Vacuum Gripper](../samples/vacuum_gripper.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/vacuum_gripper/), [`examples/threejs/physx/vacuum_gripper/`](../../examples/threejs/physx/vacuum_gripper/)
- [Tower of Hanoi](../samples/tower_of_hanoi.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/tower_of_hanoi/), [`examples/threejs/physx/tower_of_hanoi/`](../../examples/threejs/physx/tower_of_hanoi/)
- [Cube Solver Hand](../samples/cube_solver_hand.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/cube_solver_hand/), [`examples/threejs/physx/cube_solver_hand/`](../../examples/threejs/physx/cube_solver_hand/)
- [Delta Robot](../samples/delta_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/delta_robot/), [`examples/threejs/physx/delta_robot/`](../../examples/threejs/physx/delta_robot/)
- [Mobile Robot](../samples/mobile_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/mobile_robot/), [`examples/threejs/physx/mobile_robot/`](../../examples/threejs/physx/mobile_robot/)
- [Quadruped Robot](../samples/quadruped_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/quadruped_robot/), [`examples/threejs/physx/quadruped_robot/`](../../examples/threejs/physx/quadruped_robot/)
- [Humanoid Robot](../samples/humanoid_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/humanoid_robot/), [`examples/threejs/physx/humanoid_robot/`](../../examples/threejs/physx/humanoid_robot/)
- [URDF Loader](../samples/urdf_loader.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/urdf_loader/), [`examples/threejs/physx/urdf_loader/`](../../examples/threejs/physx/urdf_loader/)
- [Conveyor Belt](../samples/conveyor_belt.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/conveyor_belt/), [`examples/threejs/physx/conveyor_belt/`](../../examples/threejs/physx/conveyor_belt/)
- [Fruit Sorting Robot](../samples/fruit_sorting_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/fruit_sorting_robot/), [`examples/threejs/physx/fruit_sorting_robot/`](../../examples/threejs/physx/fruit_sorting_robot/)

## Validation

Headless Chrome with WebGL 2, PhysX 5.12.0.

| Check | Robot Arm (3 DOF) | Robot Arm (6 DOF) |
|:--|:--|:--|
| Smooth commands and Auto Demo | Command speed changed by at most 2.4 deg/s per step; Auto Demo lag 0.41 deg | 4.1 deg/s per step; Auto Demo lag 1.26 deg |
| Independent targets | Four targets; error at most 0.016 deg after settling | Six targets; error at most 0.060 deg |
| Pose presets | | Four presets; error at most 0.044 deg |
| Physical joint stops (controller overridden) | Six stops; overshoot 0.011 deg | Twelve stops; overshoot 0.013 deg |
| Gravity and torque caps | Released shoulder falls 55 deg with gravity and stays without it; 90 N m holds within 0.01 deg | Released elbow falls 75 deg with gravity and stays without it; 60 N m holds within 0.04 deg |
| Frame-rate independence | Identical poses at simulated 30, 60 and 144 render FPS | Identical poses |
| Ten simulated minutes | Joints within their limits; joint anchors at most 0.0009 mm apart | At most 0.0008 mm apart |
| Reset | 20 repeats; the same number of PhysX shapes, three.js meshes and wireframes | The same counts |
| Responsive layout | No horizontal overflow in a 390 px wide viewport | No overflow |

| Sample | Check | Result |
|:--|:--|:--|
| Forward Kinematics | Known poses | Zero pose = (0, 3.7, 0) m |
| | J1-J6 targets and four presets | FK and physical tool agree within 0.001 mm and 0.03 deg |
| | Ten simulated minutes of Auto Demo | At most 0.0018 mm and 0.044 deg apart (Havok: 19 mm and 0.7 deg) |
| Inverse Kinematics | Four reachable targets | Solved within 3 mm and 0.16 deg; Folded needed one restart |
| | Physical tracking | Four presets settled within 3 mm and 0.08 deg; releasing J3 moved the tool 1.43 m |
| | Ten simulated minutes of Auto Demo | Every update converged; physical tool within 9.9 mm and 0.34 deg of the target |
| Joint Motor Control | Static joint torque | Within 0.4% of the gravity torque (Havok: 5.9%) |
| | Sine tracking | B lagged 14.4 deg at gain 4 and 7.5 deg at gain 8 (prediction: 14.6 and 7.7 deg); A and C within 0.3 deg, D 0.63 deg |
| | Step response | A did not move; B and C peaked at 120 deg/s; D, a stiff spring, reached 999 deg/s |
| | Saturation and recovery | B, C and D settled at -56.3 deg (gravity equals the limit at -56.9 deg), A at -71.6 deg; without the load A kept its loss of 41.6 deg |
| | Arm inertia | Released arm gained speed as gravity torque / inertia predicts, within 0.4% |
| | Physical joint stops | Four stops; overshoot 0.0001 deg |
| Payload and Torque | Gravity torque | 5 kg gave 2.5 times the torque of 2 kg on every joint |
| | Motor saturation | 5 kg at Home asked for 1.64 times the capacity; the tool sagged 1.77 m |
| | Auto Demo stages | 2 kg lagged 0.25 deg; 10 kg pulled a joint 120 deg off its command (Havok: 120 deg); back within 0.09 deg after the payload was removed |
| | Ten simulated minutes | Finite states; joints at most 0.06 deg past their stops |
| All four | Frame-rate independence | Identical angles at simulated 30, 60 and 144 render FPS |
| | Reset | 20 repeats; the same number of PhysX shapes, three.js meshes and wireframes |
| | Responsive layout | No horizontal overflow in a 390 px wide viewport |

| Sample | Check | Result |
|:--|:--|:--|
| Parallel Gripper | Strong grasp and lift | The 1 kg object was lifted 0.25 m and swung 25 deg; it slipped 0.01 mm and the tool stayed within 1.3 mm of its command (Havok: 0.3 mm and 6 mm) |
| | Force and friction | With zero force the object slid 60 mm down the fingers onto the pedestal; an 8 N grip held with friction 1.4 (slip 0.01 mm) and slipped 60 mm with friction 0.2 |
| | Auto Demo | Grasp, lift, slip, recovery and release in 22.4 s, and the object back on the pedestal; 27 cycles in ten simulated minutes |
| | Grasp state | While the grip was strong the state stayed `GRASPED` (with 4 solver iterations it showed `SLIPPING` in 16% of the steps of the lift) |
| Pick and Place | Normal task | Done in 12.5 s; the object rests 0.02 mm from the target on the place tray (Havok: within 3 mm); tool within 3.7 mm of its command (Havok: 8 mm) |
| | Carrying | The object moved at most 0.4 mm in the grasp and tilted 0.03 deg; the 3 mm drop onto the tray at the release counts as slip in the test (3.0 mm) |
| | Failures | With 2 N per finger, or with 8 N on the 4 kg object, the object slides out of the fingers at the lift and stays on the Pick tray; friction 0.1 fails the lift |
| Vacuum Gripper | Normal task | Done in 11.5 s; the object rests 0.006 mm from the target; tool within 3.7 mm of its command; the payload moved 0.007 mm under the cup and tilted 0.004 deg |
| | Suction | 5.0 kPa, an 80 mm cup and a 95% seal give 23.9 N, all of which pulls the payload against the cup; low pressure, the 4 kg object, a developing leak and a tilted cup fail as designed |
| Tower of Hanoi | Disks and pegs | Five disks of 0.16 to 1.0 kg with the moment of inertia of a ring; rays pass the hole and find rim, peg top and peg side where they belong |
| | Three disks | 7 moves in 73 s; disks land within 0.7 mm of the peg axis and slip 0.008 mm; tool within 3.4 mm of its command (Havok: 1.9 mm, 0.5 mm, 10.7 mm) |
| | Five disks | 31 moves in 312 s; disks within 0.7 mm of the axis, slip 0.012 mm, tool within 3.4 mm (Havok: 2.3 mm, 0.8 mm, 12.0 mm) |
| | Looking at the disk | A disk 25 mm off its peg axis was put down 0.26 mm off the next one (Havok: 1.1 mm) |
| | Weak grip and Auto Demo | 1.5 N lets the second disk slip during the lift; Auto Demo solves three disks in 73.8 s and starts again 3 s later; seven solves without a failure in ten simulated minutes |
| All four | Reset | 20 repeats; the same number of PhysX shapes, three.js meshes and wireframes |
| | Responsive layout | No horizontal overflow in a 390 px wide viewport |

| Sample | Check | Result |
|:--|:--|:--|
| Delta Robot | Physical tracking | The offset target was reached within 0.004 mm, at most 0.76 mm behind the command during the move (Havok: 0.2 mm and 1 mm) |
| | Full demo | All stages in 34.5 s; the platform at most 0.74 mm behind its path, the rod joints at most 0.04 mm apart (Havok: 1 mm and 0.3 mm) |
| | Torque loss | Zero shoulder torque was reported as "Platform lost the commanded path" |
| Mobile Robot | Odometry calibration | With the PhysX calibration, odometry matched the physical motion within 0.02% straight and 0.03% in a spin |
| | Courses | The four waypoints in 20.2 s, stopping 11 mm from the goal with odometry within 0.11 m; 7 kg payload course in 20.3 s; the obstacle stop 0.549 m before the obstacle; the spin stopped on its target yaw with 12 mm of translation (Havok: 2 mm) |
| | Low friction | Wheel slip let odometry drift 1.55 m from the physical pose (Havok: 1.9 m) |
| Quadruped | Stand and walk | Four feet down with the body still (0.002 m/s); 2.76 m walked in 29.0 s for 2.71 m commanded, with 72 mm of stance-foot slip and pitch within 0.17 deg (Havok: 2.91 m, 49 mm, 0.2 deg) |
| | Failures | The low-friction floor fails the crawl after 0.58 m of slip; the low torque cannot stand |
| Humanoid | Six-step walk | 1.03 m in six alternating steps, stopped after 7.11 s, with 0.4 mm of foot slip; torso speed between -0.001 and 0.22 m/s and pitch within 0.12 deg (Havok: 1 mm, -0.02 to 0.25 m/s, 0.3 deg) |
| | Balance and failures | A 5 s stand on both feet, then 1.35 s on each foot with pitch within 0.07 deg; low friction slipped 160 mm after 1.44 s; low torque lost the posture after 0.25 s; a sole that passes through the floor does not count a step |
| All four | Reset | 20 repeats; the same number of PhysX shapes and three.js meshes |
| | Responsive layout | No horizontal overflow in a 390 px wide viewport |

| Sample | Check | Result |
|:--|:--|:--|
| Conveyor Belt | Box inertia | PhysX holds the principal moments of a solid box for 2 kg and 10 kg boxes, along the axes of the box |
| | Belt transport | Boxes rode at the belt speed (relative error 0.013%) with 3.4 mm of lateral drift; the belts did not move (Havok: 0.001% and 0.03 mm) |
| | Friction-limited start | Belt at 2 m/s^2: box at 1.99 m/s^2 with 0.08 mm of slip. Belt at 20 m/s^2: box at 5.76 m/s^2 (limit 5.89) with 86 mm of slip, for 2 kg and for 10 kg. Friction 0.15: box at 1.46 m/s^2 |
| | Spacing and station stops | A 0.5 m pitch gave 0.999 to 1.002 m and a 0.7 m pitch 1.404 to 1.409 m. Mean station error: normal 1 mm; hard stop 31 mm (predicted 30 mm); low friction 45 mm (predicted 42 mm); heavy boxes 31 mm (Havok: 1, 32, 45 and 32 mm) |
| | Auto Demo and ten minutes | Four stages in 46.4 s with 15 boxes delivered; in ten simulated minutes 228 boxes delivered, none lost, worst station error 44 mm (Havok: 46 mm) |
| Fruit Sorting Robot | Normal scenario | In 60 s: 17 fruit sorted, all into the right bin; 5 undersized fruit left on the belt. Mean cycle 2.06 s; cup at most 1.1 mm off the fruit centre at the grip (Havok: 1.9 mm) |
| | Robot motion | Platform within 3.9 mm of its command; rod joints at most 0.04 mm apart (Havok: 3.7 mm and below 1 mm) |
| | Failure scenarios | Fast belt: 17 sorted and 10 passed unsorted. No tracking: 11 grips failed. Weak vacuum: 11 fruit lost, 6 limes sorted and no apple or orange. The same counts as with Havok |
| | Auto Demo and ten minutes | Four stages in 76 s: 17 sorted, 10 passed, 5 failed grips, 3 lost; in ten simulated minutes 135 sorted, none into a wrong bin, at most 56 bodies |
| URDF Loader | Mass properties | For all 13 moving bodies, the inertia from the URDF equals the inertia that PhysX calculates from the collision shapes within 0.32%; the difference is the volume of the cylinder hulls |
| | Shape placement and joints | 20 rays hit the collision shapes within 0.17 mm of the hand-calculated surfaces; 12 joint cases reach the hand-calculated positions within 0.004 mm (Havok: 0.2 mm and 0.03 mm) |
| | Ranges, effort and velocity | The free joints stop at their limits; 2 N m let the bar sag to 46.5 deg (calculated 47.2 deg); a joint moves at its velocity limit within 0.1% |
| | Cart | With 4 rad/s on both wheels it rolls 1.78 m (calculated 1.78 m); with a faster right wheel it turns left at 91% of the calculated yaw rate (Havok: 94%); with the root link fixed it does not move |
| | Writing | The ink lies within 0.001 mm of the planned strokes and covers them within 0.08 mm; the pen tip is within 0.001 mm of the paper surface while it draws (Havok: 1.3 mm, 1.3 mm, and 1.0 to 2.6 mm below the surface). By hand, a 30 deg turn of the shoulder draws an arc of 30.0 deg at 0.5975 m |
| | Auto Demo and ten minutes | URDF frames and PhysX links differ by at most 0.002 mm and 0.00003 deg (Havok: 9.9 mm and 0.39 deg on the arm). Joints stay within 0.22 deg of their commands on the arm and within 0.33 deg and 0.65 mm on the SCARA arm; 26 model changes in ten simulated minutes leave no object behind |
| All three | Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| | Reset | 20 repeats; the same number of PhysX shapes, three.js objects and wireframes |
| | Responsive layout | No horizontal overflow in a 390 px wide viewport |

Two checks of the URDF Loader test differ from the Babylon.js test. The bar that
sags under its weight is damped at its centre of mass as well, because PhysX
damps the turn of a link about its centre of mass only, which hardly slows a
pendulum about its joint. And the pen is given 2.5 s instead of 1.5 s to come
down onto the paper: its command comes down as a critically damped motion, and
the PhysX drive follows it without sagging onto the paper as the Havok motor did.

Pick and Place, Vacuum Gripper, Tower of Hanoi and the seven samples above also
passed the pause and step checks, and Tower of Hanoi gave identical results at simulated 30,
60 and 144 render FPS. With collisions on, the results of the robot arms,
Forward Kinematics, Inverse Kinematics and Joint Motor Control stayed the same
to the last digit; in Payload and Torque the overloaded arm now collapses
further, as with Havok.

WebGPU, Firefox, Safari and mobile devices have not been validated with these
samples.

## Run the tests

Open a sample of this stack, wait for the controls, then run its line in the browser console:

```javascript
(await import('../../../../tests/threejs-physx/robot_arm.js')).runRobotArmTests();
(await import('../../../../tests/threejs-physx/robot_arm_6dof.js')).runRobotArm6DofTests();
(await import('../../../../tests/threejs-physx/forward_kinematics.js')).runForwardKinematicsTests();
(await import('../../../../tests/threejs-physx/inverse_kinematics.js')).runInverseKinematicsTests();
(await import('../../../../tests/threejs-physx/joint_motor_control.js')).runJointMotorControlTests();
(await import('../../../../tests/threejs-physx/payload_and_torque.js')).runPayloadAndTorqueTests();
(await import('../../../../tests/threejs-physx/parallel_gripper.js')).runParallelGripperTests();
(await import('../../../../tests/threejs-physx/pick_and_place.js')).runPickAndPlaceTests();
(await import('../../../../tests/threejs-physx/vacuum_gripper.js')).runVacuumGripperTests();
(await import('../../../../tests/threejs-physx/tower_of_hanoi.js')).runTowerOfHanoiTests();
(await import('../../../../tests/threejs-physx/cube_solver_hand.js')).runCubeSolverHandTests();
(await import('../../../../tests/threejs-physx/delta_robot.js')).runDeltaRobotTests();
(await import('../../../../tests/threejs-physx/mobile_robot.js')).runMobileRobotTests();
(await import('../../../../tests/threejs-physx/quadruped_robot.js')).runQuadrupedRobotTests();
(await import('../../../../tests/threejs-physx/humanoid_robot.js')).runHumanoidRobotTests();
(await import('../../../../tests/threejs-physx/urdf_loader.js')).runUrdfLoaderTests();
(await import('../../../../tests/threejs-physx/conveyor_belt.js')).runConveyorBeltTests();
(await import('../../../../tests/threejs-physx/fruit_sorting_robot.js')).runFruitSortingRobotTests();
```

[Back to the overview](../../README.md)
