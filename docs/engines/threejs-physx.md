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
  A drive holds the arm and the payload down to 0.98 to 1.00 of the torque
  calculated from their weights (Havok 0.75 to 1.8).
- **Contacts.** The filter shader of `physx-js-webidl` drops a pair of shapes
  only when neither group is in the collision mask of the other, so two
  shapes collide when either lets them (Havok asks both; the glTF Physics
  Robot Arm below found this), and a shape without filter data collides with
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
  to the world; the Quadruped and the Humanoid use theirs only when a guided
  walk is chosen. The Mobile Robot steps at 120 Hz, as in the Babylon.js
  sample.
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
  Babylon.js samples. In the Fruit Sorting Robot the suction is a pair of
  opposite forces, and a fruit has two shapes with groups of their own: a hull
  with flat faces for the belt and a sphere for the cup and other fruit. Two
  shapes collide when either of them accepts the other, so a mask names only
  the partners of its shape.
- **URDF robots are articulations.** The URDF Loader builds one articulation
  per robot. Links that fixed joints connect form one link of it with their
  combined mass properties, as in the Babylon.js sample, and every movable
  joint of the URDF is a joint of the articulation. From the URDF frame to the
  mirrored scene is a proper rotation, (x, y, z) to (x, z, -y), so a joint
  turns and slides in the sense of the URDF about the turned axis, and its
  joint position is the URDF joint position. Damping and friction of a joint are
  the friction of the PhysX joint, with a torque that is calculated before every
  step. PhysX has a viscous friction as well, but it is wrong when it would stop
  a link within about one step: with 4000 N s/m a block of 2 kg sank at 0.20 m/s
  instead of 0.0049 m/s.
- **Cube Solver Hand.** The hand is one articulation of 22 links on its base.
  PhysX has no joint that slides and turns, so a link of 5 g without a shape
  sits between each fingertip and its pad. The hand and the cube use 32
  position and 8 velocity iterations: with the default 4 and 1 the fingers did
  not reach the height of a lift. The two halves of a cube with an unlocked
  layer are joined by a D6 joint; its drive with the target 0 is the dry
  friction, with the limit given as an impulse per step. A wall of the cup is
  two boxes, upright and leaning, with the inner faces of the Babylon.js hull.
- **The nine newer samples** (SCARA Robot to Dexterous Hand) keep the
  engine-independent modules of the Babylon.js samples byte for byte; only
  `index.html` and `index.js` are their own. Two samples change a module: the
  Dual Arm Robot has `kinematics.js` and `inverse_kinematics.js` with
  `LeftHanded.` in place of `BABYLON.` (see above), and the LiDAR Sensor has
  its own calibration in `differential_drive.js`. Every robot is an
  articulation.
- **SCARA Robot.** The arm sags by less than 0.001 mm under its own weight
  (Havok: 2.8 mm), so the test accepts any sag down to zero. The parts get 32
  position iterations: with fewer they crept on each other's places. A part
  placed on the pallet lies within 0.003 mm of its target. The heavy part at
  12 kPa no longer tilts off the cup as with Havok, because the stiff arm puts
  the cup exactly over its middle: centred, it is carried up with a gap of
  4.7 mm under the cup; 2.6 mm off centre, it comes off as in the Babylon.js
  sample.
- **Stewart Platform.** The legs are prismatic joints of an articulation; six
  D6 joints of PhysX, outside the articulation, tie them to the free plate. A
  free ball on the plate tilted by 8 degrees rolls with 99.7% of the
  acceleration of a rolling sphere, and keeps 99.3% of its energy.
- **LiDAR Sensor.** The beams are PhysX ray casts. The round pillar is a
  capsule, on whose true radius a ray ends; a beam that ends more than a set
  distance away is cast again from near the surface, because PhysX solves the
  ray in single precision and a long grazing ray lost up to 0.3 mm. Beams
  agree with the shapes within 0.01 mm. On the normal lap the odometry ends
  86 mm off (Havok: 143 mm) and the map covers 86% of the hall. The odometry
  uses a rolling radius of 0.17966 m and a track width of 1.1552 m, as the
  Mobile Robot does (Havok 0.1796 and 1.0812 m).
- **Dual Arm Robot.** A velocity drive of PhysX with its usual damping does
  not give way under load, and a Havok motor does. Each drive gets a finite
  damping instead, calibrated on the Havok sample: the tool of arm B sits 8 mm
  off its command at rest (Havok 8.9 mm), and the arms give 36 mm in all when
  the grippers are pulled 60 mm apart. In stages 6 to 8 the fixed joint between
  the last link and the tool flange is the force sensor of the wrist:
  `incomingWrench()` in `physx-common.js` reads its incoming joint force and
  turns it into world axes. An empty hand of 8.829 N reads 8.827 N, and a push
  of 20 N on the bar is found within 0.01 N in the sum of the two wrists.
  `force_yielding.js` is that of the Babylon.js sample byte for byte, with the
  same settings. The weak gravity of the Babylon.js sample is not needed. With
  a twist damper of 15 or 5 N m s/rad instead of 60 a bar of 8 kg still hangs
  still within 0.04 mm, where Havok shakes at 15. The virtual inertia has less
  room: with 1 kg m^2 instead of 3 arm A lost the 8 kg bar, with 1.5 it still
  hangs still. The force of a
  single step is noisy. The contacts of the fingers jump for one or two steps,
  by up to 17 N with 8 kg while the arms give way and by about 3 N while they
  do not. Smoothed over 0.05 s it stays within 1.3 N, and the bar does not
  follow (0.02 mm). The bar goes 99.8 to 103.3 mm when the hands give way by
  100 mm (Havok 101 to 117 mm).
- **RRT Motion Planning.** The clearance is asked of PhysX with GJK distance
  queries (EPA for bodies that overlap). A contact event of PhysX comes within
  the contact offsets of two shapes, before they touch, so the bumper asks for
  the distance before it calls a contact a touch.
- **Impedance Control and Peg-in-Hole.** The velocity drives are switched off
  and the joints take the torques of the controller. PhysX does not slow down
  slow bodies in joints, so the weak gravity of the Babylon.js samples is not
  needed: a free pendulum keeps its swing of 20.47 mrad for 4 s. The
  articulation takes a virtual spring up to about 2 000 000 N/m. In Peg-in-Hole
  a stuck contact appeared at the end of the chamfer: the persistent contact
  manifold of PhysX held two corners of the peg on the plane of a chamfer face
  0.47 mm past its end, the spring built up to 29 N, and the peg then dropped
  at 0.2 m/s. Contacts there are rebuilt only after the bodies have moved by a
  part of the margin of the hull. Each of the 32 wedges of the hole is
  therefore three hulls, two of them skins of 2 mm under the chamfer and behind
  the wall, whose faces end where they really end. The peg now goes in from
  6 mm off with 11.9 N at most and drops at 0.086 m/s (Havok 10.8 N and
  0.085 m/s). The hulls are cooked with every side kept.
- **Dexterous Hand.** The hand uses the TGS solver with friction in every
  iteration: with PGS the fingers that pressed on the can kept shaking at up
  to 1.5 rad/s and the wrap never came to rest. TGS adds a little energy to a
  free pendulum (20.0 to 31.9 mrad in 4 s), which the damping of the finger
  controller, 80 to 300 1/s, far outweighs. Neighbouring pads overlap by up to
  1.2 mm at the start, and the depenetration of PhysX kicked a joint to
  58 rad/s; every link has a depenetration speed of 0.05 m/s. Of the Havok
  workarounds, the weak gravity and the larger moment of inertia of the wrist
  link are gone; the knuckles keep theirs, because the controller works out
  its torques with them. PhysX holds better: the can moves 0.01 mm in the hand
  (Havok 1.8 mm) and the ball of the tripod grasp turns by 0.6 degrees (Havok
  21). The whole turn ends at 341 degrees for the 360 planned (Havok 363),
  because the fingers go 80 to 87 degrees around the roller in each grasp, so
  the test asks for 360 within 25 degrees.
- **Collision Detection and Cart Pole** keep their engine-independent modules
  byte for byte too, and step at 960 Hz as in the Babylon.js samples. Neither
  needs the weak gravity of the Babylon.js samples.
- **Collision Detection.** The arm is an articulation whose velocity drives
  are switched off, as in Impedance Control; the post and the pads slide on D6
  joints of PhysX. In free motion the observer is off by 0.35 N m on joint 1
  at most (Havok 0.75), 5.8% of its threshold, so the false-alarm check
  lowers the thresholds to 0.04 times instead of 0.08, where PhysX gives no
  alarm. The contacts are stiffer than in Havok: the residuals and the spring
  of the post rise in the same step, so the page reads the springs before it
  looks for a detection (the Babylon.js sample reads them after, which there
  makes no difference). The post is found in the step of the touch, at 1.4 N,
  while the hand still moves at 0.77 m/s; Havok finds it two steps later, at
  1.9 N and 0.45 m/s. Without a reaction the post takes 80 N at most and 71 N
  0.3 s after the touch, but then the hand slides round it while the arm
  holds: joint 6 turns 33 degrees in 1.5 s and the post ends at 36 N (Havok
  72.7 N). With a frictionless post it stays at 51.5 N, so the test asks for
  60 N after 0.3 s and 30 N at the end. On the pad of the hand both fingers
  land together and the force passes within 3 mm of the axis of joint 5,
  which feels 2% of its threshold, so the forearm (J3) is named where Havok
  names the wrist (J5).
- **Cart Pole.** The cart and the pole are an articulation on the rail: a
  prismatic joint and a revolute joint, without friction or drives. A free
  swing of 15 degrees keeps the period of the equations (1.19507 s) and loses
  0.014, 0.007 and 0.003 degrees in 6 s at 240, 480 and 960 steps a second
  (Havok 1.15, 0.59 and 0.30), the same to the last digit with gravity put on
  as a force. The sample keeps 960 Hz for the LQR, the linear model and the
  delays, which are whole steps of 1/960 s. The articulation lets the centre
  of mass of cart and pole drift along the rail by 0.21, 0.10 and 0.05 mm in
  those 6 s, where nothing pushes it (Havok 0.0034 mm at 960 Hz). A rig of D6
  joints drifted 0.0006 mm, but lost 0.083 to 0.020 degrees of the swing and
  opened the hinge by up to 0.024 mm. Until a program starts the pole is held
  by the velocity drive of its hinge (target 0, at most 10 N m), where the
  Babylon.js sample makes it an animated body; the drive is then switched off
  and both joints are let go from rest. In balance the pole is within 0.0044
  degrees RMS of the linear model (Havok 0.0028), and after the fall in the
  delay stage the cart stops 41 mm before the left end stop (Havok 31 mm).
- **glTF Physics Robot Arm.** The five engine-independent modules are those
  of the Babylon.js sample byte for byte, and the page reads the shared file
  `assets/models/gltf/robot_arm.gltf`. glTF, the Babylon.js sample and three.js
  are all right-handed, so nothing is mirrored. The bodies are rigid bodies
  of PhysX joined by D6 joints, not an articulation, because the joints of the
  file put limits on any axis between two frames; the drives are the
  page's impulses at 960 Hz, as in the Babylon.js sample. A one-axis limit is
  a limit of the D6 joint (the turning axis is its twist), a soft limit its
  limit spring, three linear axes its distance limit. Boxes, spheres and
  capsules are the shapes of PhysX; cylinders and the tapered capsule are
  hulls cooked with every side kept, and the tray is a triangle mesh. The
  world has the gravity of the Earth: the outstretched arm sags 0.816 and
  0.443 degrees at J2 and J3, which is gravity torque / stiffness to the
  third digit (Havok 0.789 and 0.467 with its weak gravity). The bodies get 8
  position and 2 velocity iterations: the arm swings past a step of J1 by
  4.3%, 4.0% and 3.9% with 4, 8 and 32 position iterations, where one body
  would by 3.8%. PhysX takes no energy out of the chain, as Havok does (1.4%),
  so the check asks for the model within one percentage point; the step of
  1.2 rad swings past by 4.4% (model 3.5%). The joint frames stay within
  0.064 mm and 0.27 degrees of their axes in that step, and within 0.005 mm
  otherwise. The filter shader lets a pair collide when either mask lets it,
  so the bit masks of the reader would let the white ball hit the plate:
  each filter gets one bit in word0, and in word1 the bits of the filters it
  collides with by the rule of the specification, which gives that rule for
  every pair. The trigger takes the same words, sees the block and no finger,
  and reports in the step of the overlap. PhysX combines two materials by the
  later of their two modes (average, min, multiply, max), where the
  specification takes the earlier of its own (average, minimum, maximum,
  multiply); every material of the file asks for average friction and
  minimum restitution, so all 143 pairs that can touch get the values of the
  specification, and the page names any pair that would not. A ball reverses
  in the step of its impact (Havok stops it there for one step), and bounces
  to 81.7%, 36.7% and 9.6% of its drop. A joint to the world without an actor
  works as well as one to the static pedestal: J1 stops at 0.20001 rad either
  way. Both fingers at their maxForce let the block slide here too, by
  8.4 mm, so the grasp targets stay 3.5 mm inside the block.
- **Robot Lab.** The five modules are those of the Babylon.js sample byte
  for byte, and the robots come from the shared URDF and STL files. Each
  robot is one articulation, as in the URDF Loader. The legs of Solo12 have
  velocity drives with the loop of the Babylon.js sample (gain 45, 3.2 N m).
  The joints of the UR5 have position drives of 2e5 N m/rad and 2e3 N m s/rad
  within the efforts of the file, with the rate of the target fed forward:
  at home, gravity bends the shoulder by 0.12 mrad. Putting Solo12 back on its
  feet uses `setRootGlobalPose`, `setJointPosition` and `updateKinematic`.
  The suction cup is a D6 joint with every axis locked. The STL meshes are
  hulls cooked with every corner kept (164 at most); the cubes, floor, rails
  and pedestal are boxes of PhysX, which has no rounded edges. With the OR
  rule of the filter shader, a pedestal that collides with everything would
  collide with the arm, so its mask leaves the arm out. The bodies keep 4
  position and 1 velocity iterations. With 16 and 4, the standing joints were
  tighter (0.05 degrees for 0.24), but 600 simulated seconds gave 7 pyramids
  and 4 sweeps for 11 and 1. On the patrol the feet stay 1.2 mm from their
  targets (Havok 2.5 mm). Over 600 s the arm put back 13 cubes (Havok 3):
  7 of them lay out of reach after a run-through, 0.84 to 1.03 m from the
  base of the arm. The cause was not isolated (see
  [Robot Lab](../samples/robot_lab.md#on-the-other-stacks)).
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
- [SCARA Robot](../samples/scara_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/scara_robot/), [`examples/threejs/physx/scara_robot/`](../../examples/threejs/physx/scara_robot/)
- [Cartesian Robot](../samples/cartesian_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/cartesian_robot/), [`examples/threejs/physx/cartesian_robot/`](../../examples/threejs/physx/cartesian_robot/)
- [Stewart Platform](../samples/stewart_platform.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/stewart_platform/), [`examples/threejs/physx/stewart_platform/`](../../examples/threejs/physx/stewart_platform/)
- [LiDAR Sensor](../samples/lidar_sensor.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/lidar_sensor/), [`examples/threejs/physx/lidar_sensor/`](../../examples/threejs/physx/lidar_sensor/)
- [Dual Arm Robot](../samples/dual_arm_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/dual_arm_robot/), [`examples/threejs/physx/dual_arm_robot/`](../../examples/threejs/physx/dual_arm_robot/)
- [RRT Motion Planning](../samples/rrt_motion_planning.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/rrt_motion_planning/), [`examples/threejs/physx/rrt_motion_planning/`](../../examples/threejs/physx/rrt_motion_planning/)
- [Impedance Control](../samples/impedance_control.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/impedance_control/), [`examples/threejs/physx/impedance_control/`](../../examples/threejs/physx/impedance_control/)
- [Peg-in-Hole](../samples/peg_in_hole.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/peg_in_hole/), [`examples/threejs/physx/peg_in_hole/`](../../examples/threejs/physx/peg_in_hole/)
- [Dexterous Hand](../samples/dexterous_hand.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/dexterous_hand/), [`examples/threejs/physx/dexterous_hand/`](../../examples/threejs/physx/dexterous_hand/)
- [Collision Detection](../samples/collision_detection.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/collision_detection/), [`examples/threejs/physx/collision_detection/`](../../examples/threejs/physx/collision_detection/)
- [Cart Pole](../samples/cart_pole.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/cart_pole/), [`examples/threejs/physx/cart_pole/`](../../examples/threejs/physx/cart_pole/)
- [glTF Physics Robot Arm](../samples/gltf_physics_robot_arm.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/gltf_physics_robot_arm/), [`examples/threejs/physx/gltf_physics_robot_arm/`](../../examples/threejs/physx/gltf_physics_robot_arm/)
- [Robot Lab](../samples/robot_lab.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/robot_lab/), [`examples/threejs/physx/robot_lab/`](../../examples/threejs/physx/robot_lab/)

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
| Quadruped | Stand and walk | Four feet down with the body still (0.002 m/s); on the guide 2.76 m walked in 29.0 s for 2.71 m commanded, with 72 mm of stance-foot slip and pitch within 0.17 deg (Havok: 2.91 m, 49 mm, 0.2 deg); without a guide 2.54 m for 2.51 m commanded, with 0.34 m of slip and tilt within 1.3 deg (Havok with eight joints: 2.73 m, 0.74 m, 1.5 deg); after 141 of 144 pushes of 20 N s it stayed up with capture steps, after 111 without (Havok with eight joints: 133 and 80) |
| | Failures | The low-friction floor fails the crawl after 0.58 m of slip; the low torque cannot stand |
| Humanoid | Six-step walk | 1.03 m in six alternating steps, stopped after 7.11 s, with 0.4 mm of foot slip; torso speed between -0.001 and 0.22 m/s and pitch within 0.12 deg (Havok: 1 mm, -0.02 to 0.25 m/s, 0.3 deg) |
| Humanoid | Six-step walk without a guide | 1.04 m in six steps, stopped after 9.03 s, with 4 mm of foot slip; torso roll within 0.3 deg, heading within 0.03 deg (Havok: 8 mm, 0.7 deg, 2.3 deg). Of 144 pushes of 2 to 4 N s it completed the walk after 136 (Havok: 132) |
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
| Fruit Sorting Robot | Normal scenario | In 60 s: 17 fruit sorted, all into the right bin; 5 undersized fruit left on the belt. Mean cycle 2.08 s; cup at most 0.5 mm off the fruit centre when the fruit is seated (Havok: 0.9 mm) |
| | Rolling and grip | A fruit with flat faces stayed with a belt that starts, and a perfect sphere took 2/7 of its speed. The cup held at 90% of the acceleration that statics allows and lost the fruit at 110%, sideways and upwards |
| | Robot motion | Platform within 3.9 mm of its command; rod joints at most 0.04 mm apart (Havok: 3.7 mm and below 1 mm) |
| | Failure scenarios | Fast belt: 16 sorted and 11 passed unsorted. No tracking: 11 grips failed. Weak vacuum: 11 fruit lost, 6 limes sorted and no apple or orange. The same counts as with Havok |
| | Auto Demo and ten minutes | Four stages in 76 s: 17 sorted, 10 passed, 5 failed grips, 3 lost; in ten simulated minutes 135 sorted, none into a wrong bin, at most 56 bodies |
| URDF Loader | Mass properties | For all 21 moving bodies, the inertia from the URDF equals the inertia that PhysX calculates from the collision shapes within 0.32%; the difference is the volume of the cylinder hulls |
| | Shape placement and joints | 26 rays hit the collision shapes within 0.17 mm of the hand-calculated surfaces; 12 joint cases reach the hand-calculated positions within 0.004 mm (Havok: 0.2 mm and 0.03 mm) |
| | Ranges, effort and velocity | The free joints stop at their limits; 2 N m let the bar sag to 47.2 deg (calculated 47.2 deg); a joint moves at its velocity limit within 0.1% |
| | Damping and friction | A block sinks at the calculated 0.4905, 0.0491 and 0.0049 m/s against 40, 400 and 4000 N s/m. The damped pendulum stays within 0.007 rad of the calculation and the one with friction within 0.010 rad; the free one keeps its amplitude |
| | Mimic joints | They stay within 0.0034 rad and 0.4 mm of their rule (Havok: 0.001 rad and 0.1 mm). The drive of a PhysX joint is a spring, and friction stretches it |
| | Cart | With 4 rad/s on both wheels it rolls 1.78 m (calculated 1.78 m); with a faster right wheel it turns left at 91% of the calculated yaw rate (Havok: 94%); with the root link fixed it does not move |
| | Writing | The ink lies within 0.001 mm of the planned strokes and covers them within 0.08 mm; the pen tip is within 0.001 mm of the paper surface while it draws (Havok: 1.3 mm, 1.3 mm, and 1.0 to 2.6 mm below the surface). By hand, a 30 deg turn of the shoulder draws an arc of 30.0 deg at 0.5975 m |
| | Auto Demo and ten minutes | URDF frames and PhysX links differ by at most 0.002 mm and 0.00003 deg (Havok: up to 11.3 mm and 0.47 deg on the arm). Joints stay within 0.22 deg of their commands on the arm and within 0.33 deg and 0.65 mm on the SCARA arm; 31 model changes in ten simulated minutes leave no object behind |
| All three | Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| | Reset | 20 repeats; the same number of PhysX shapes, three.js objects and wireframes |
| | Responsive layout | No horizontal overflow in a 390 px wide viewport |

One check of the URDF Loader test differs from the Babylon.js test. The pen is given 2.5 s instead of 1.5 s to come
down onto the paper: its command comes down as a critically damped motion, and
the PhysX drive follows it without sagging onto the paper as the Havok motor did.

Pick and Place, Vacuum Gripper, Tower of Hanoi and the seven samples above also
passed the pause and step checks, and Tower of Hanoi gave identical results at simulated 30,
60 and 144 render FPS. With collisions on, the results of the robot arms,
Forward Kinematics, Inverse Kinematics and Joint Motor Control stayed the same
to the last digit; in Payload and Torque the overloaded arm now collapses
further, as with Havok.

The nine newer samples, each with its full suite (headless Chrome, WebGL 2, no console errors):

| Sample | Tests | Result |
|:--|:--|:--|
| SCARA Robot | 15 | PTP and LIN palletising placed every part within 0.003 mm; the standard cycle took 1.783 s for 1.773 s planned; ten simulated minutes, 107 placements, no failure |
| Cartesian Robot | 15 | The gasket was drawn within 0.008 mm of its contour; with feed-forward the circle test lags 0.03 mm (0.018 m without); ten simulated minutes, 15 loops, no alarm |
| Stewart Platform | 16 | The ride stays within 0.03 mm and 0.04 degrees of its pose; the ball is led round its circle within 9.4 mm; a free ball rolls with 99.7% of the ideal acceleration; ten simulated minutes, no failure |
| LiDAR Sensor | 22 | 170 849 beams within 0.01 mm of the shapes; the normal lap took 47.5 s, with the odometry 86 mm off and the map 53 mm off on average; with low friction the robot hits the wall after 61.7 s, and with scan matching it finishes the lap with the pose 40 mm off at most |
| Dual Arm Robot | 24 | The handover took 40.7 s with 0.5 mm of slip; the bar was carried 3.4 mm and 0.16 degrees off its plan; giving way cuts the slip behind an arm that is 0.3 s late from 47.1 to 6.1 mm, and 20 N on a spring of 200 N/m move the hands by 99.9 to 100.0 mm; a weak grip, one arm alone and letting go too early fail as they should |
| RRT Motion Planning | 16 | The three planned runs ended without a touch; without the planner the arm touches the wall; with no way open no path is found |
| Impedance Control | 20 | A free pendulum keeps its swing (20.47 mrad, period 1.286 s for 1.286 s); the plate is pressed with 14.57 N by a soft spring of 14.57 N and 82.36 N by a stiff one; 5 000 000 N/m makes the arm shake, as it should |
| Peg-in-Hole | 20 | From 6 mm off the peg goes in with 11.9 N at most and drops at 0.086 m/s; the search finds the hole 0.064 mm off its axis; the soft wrist takes a leaning peg in, the stiff one jams; 20 more tries all went in |
| Dexterous Hand | 12 | Can 0.01 mm, cube 0.02 mm and ball 0.21 mm from where they were held; the cube is lost at 0.162 N, where friction needs 0.184 N; the roller turns 44.7 degrees for 44.0 planned, and 341 degrees in the whole turn |

Collision Detection and Cart Pole, each with its full suite (headless Chrome, WebGL 2, no console errors):

| Sample | Tests | Result |
|:--|:--|:--|
| Collision Detection | 14 | No alarm in free motion, 5.8% of a threshold at most (Havok 12%), the tool at 1.97 m/s; pushes of 40 and 30 N found as 40.00 and 30.00 N, on the forearm and the wrist; the post found in the step of the touch; Stop and Retract keep it to 15.0 and 14.5 N (Havok 17.7 and 17.3); the three pads name J2, J3 and J3 (Havok J2, J3 and J5); the Auto Demo in 81 s, all done |
| Cart Pole | 15 | The free swing has the period of the equations (1.19507 s) and loses 0.003 of its 15 degrees in 6 s (Havok 0.30); balance within 0.0044 degrees RMS of the linear model; the pushes lean the pole 6.4, 13.4 and 20.3 degrees and the fourth makes it fall; the swing-up is caught after 3.18 s; delays of 20, 40 and 50 ms give 6.7, 7.5 and 10.7 degrees, and 80 ms makes it fall; the Auto Demo in 86 s, all done |

Both pages have no horizontal overflow in a 390 px wide viewport. In real
time, in headless Chrome on the GPU, the Auto Demo of Collision Detection did
its 6 stages in 78.7 s for 78.4 s of simulated time, and that of Cart Pole in
84.0 s for 82.6 s, without a failure or a console error. With SwiftShader,
which drew 10 to 13 frames a second, a frame longer than 0.1 s loses
simulated time, and the pages fell behind the clock, as Impedance Control
does.

The glTF Physics Robot Arm, with its full suite (headless Chrome, WebGL 2, no console errors):

| Check | Result |
|:--|:--|
| File, errors and warnings | The file of the sample read without a complaint (11 bodies, 18 colliders, a trigger, 6 joints); the mistakes of the Babylon.js test are errors and warnings at their places in the file |
| Materials and filters | The combine rules of the specification; in PhysX all 143 pairs of colliders that can touch get its values, and all 28 pairs of filters collide by its rule |
| Small file in PhysX | The box starts with the turned velocities and rests at 0.0500 m on a plane without a size; the kinematic body goes 0.400 m in 2 s; the tapered cylinder stands at 0.1000 m |
| Load | Mass and inertia within 8.4e-6% of the file; the block 87.69 g, as 1000 kg/m^3 times its mesh (Havok 87.58 g); a ball 2/5 m r^2 = 1.800e-5 kg m^2 |
| Drives | 4.0% past the step of 0.2 rad at 0.121 s and 4.4% past the step of 1.2 rad at 0.139 s, against 3.8% and 3.5% at the same times for one body (Havok 1.4% and 1.6%); 0.01 and 0.14 degrees RMS from that model; at maxForce for 0.034 s (model 0.034 s) |
| Gravity | J2 and J3 sag 0.816 and 0.443 degrees, as gravity torque / stiffness; the grasp point 10.6 mm low, 0.0 mm with compensation |
| Limits | The elbow stops at 2.0000 rad with its drive at 25 N m; the wrist at 2.043 rad, where the two springs balance (2.043 rad) |
| Pick and place | The fingers stop 11.5 mm in and press 2.81 N; the block moves 0.002 mm in the hand and rests 0.0 mm from the middle of the tray; the trigger reports the block only |
| Materials and filters stage | Bounces of 81.7%, 36.7% and 9.6% of the drop (e^2 = 81%, 36%, 9%); the white ball lies on the floor |
| Manual control, pause and step, 30 / 60 / 144 FPS | J1 to 30.0000 degrees and the fingers to 30.0 mm at 4 N; a step is one tick; the same state after 3840 ticks |
| Auto Demo loop | Six stages done in 71.3 s of simulated time |
| Physics shapes and reset | All 16 bodies drawn within 0.0001% of the bounds that PhysX has for their shapes; twelve resets leave the same PhysX shapes, actors, joints, materials and three.js objects |

The tests take 16 s. The page has no horizontal overflow in a 390 px wide
viewport. In real time, in headless Chrome on the GPU, the Auto Demo did its
6 stages in 69.6 s for 68.4 s of simulated time at 58 frames a second,
without a failure or a console error. With SwiftShader, at 9 frames a second,
it fell behind the clock (80.5 s for 68.3 s), as the other pages at 960 Hz do.

Robot Lab, with its full suite (headless Chrome, WebGL 2, no console errors):

| Check | Result |
|:--|:--|
| Robot files, IK and masses | Solo12 13 bodies and 2.500 kg, UR5 7 bodies and 20.994 kg, 36,204 STL triangles; IK within 0.0001 mm; the masses of PhysX within 3.5e-7 kg |
| Standing and leg motors | 225.6 mm, joint errors at most 0.24 degrees; with the motors off the body sank to 26 mm and stood up again |
| Manual walk | 1.90 m for 1.90 m commanded, 0.00 m sideways; turned 222 degrees for 215 |
| Patrol | Roll / pitch 0.73 / 0.58 degrees RMS; vertical speed 33 mm/s RMS; 5.69 m for 5.63 m; feet 1.2 mm from their targets |
| Suction cup, pyramid and run-through | The cube rose 309 mm within 0.95 mm of the cup; the pyramid was built in 42.5 s with no missed pick; Solo12 knocked it down at 51.3 s, and the arm started again 12.6 s later |
| 600 s | 11 pyramids, 67 picks, 6 missed, 13 cubes put back, 1 sweep, no fall; 84 s of wall time |
| Balls, pause, step and reset | A ball bounced to 176 mm; a step is one tick; four resets left the same PhysX shapes, actors, articulations, joints and three.js objects |

The tests take 17 s.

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
(await import('../../../../tests/threejs-physx/scara_robot.js')).runScaraRobotTests();
(await import('../../../../tests/threejs-physx/cartesian_robot.js')).runCartesianRobotTests();
(await import('../../../../tests/threejs-physx/stewart_platform.js')).runStewartPlatformTests();
(await import('../../../../tests/threejs-physx/lidar_sensor.js')).runLidarSensorTests();
(await import('../../../../tests/threejs-physx/dual_arm_robot.js')).runDualArmRobotTests();
(await import('../../../../tests/threejs-physx/rrt_motion_planning.js')).runRrtMotionPlanningTests();
(await import('../../../../tests/threejs-physx/impedance_control.js')).runImpedanceControlTests();
(await import('../../../../tests/threejs-physx/peg_in_hole.js')).runPegInHoleTests();
(await import('../../../../tests/threejs-physx/dexterous_hand.js')).runDexterousHandTests();
(await import('../../../../tests/threejs-physx/collision_detection.js')).runCollisionDetectionTests();
(await import('../../../../tests/threejs-physx/cart_pole.js')).runCartPoleTests();
(await import('../../../../tests/threejs-physx/gltf_physics_robot_arm.js')).runGltfPhysicsRobotArmTests();
(await import('../../../../tests/threejs-physx/robot_lab.js')).runRobotLabTests();
```

[Back to the overview](../../README.md)
