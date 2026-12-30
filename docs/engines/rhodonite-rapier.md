# Rhodonite + Rapier

The Rhodonite ports render with the engine's ESM primitives and materials while
Rapier owns every dynamic body and joint. `rhodonite-rapier-common.js` keeps
Rhodonite setup, renderer fallback, primitive creation, fixed-step stepping,
Rapier body/joint helpers, camera controls and transform synchronization in one
place.

- **Pinned modules.** Rhodonite **0.28.2** and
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
- **WebGPU / WebGL 2.** Rhodonite asks for `RenderBackend.WebGPU` first and
  retries `WebGL2` in Auto mode. `?renderer=webgpu` and `?renderer=webgl` force
  one backend. The shared orbit camera follows the responsive parent canvas.
- **Mass properties and reset.** Collider density derives the requested SI mass;
  the URDF sample applies principal inertia and center of mass explicitly.
  Reset frees the Rapier world, deletes Rhodonite entities and restores camera,
  gravity, controls and render flags without object-count growth.
- **URDF Loader, damping and friction.** They are the motor of a second impulse
  joint in the same place, with the target speed 0. The motor and this brake work
  against each other, and 8 internal iterations of the solver find the balance:
  with 2 a friction of 1.1 N m let a motor of 1 N m turn an arm at 0.007 rad/s,
  now at 0.001 rad/s. The bodies have no damping of their own.
- **Vacuum Gripper.** The suction is a pair of opposite forces on the payload
  and the cup, as in the Babylon.js sample; a fixed joint used to hold the
  payload. A force that is added to a Rapier body stays until it is removed,
  so each step resets it and adds it anew. An impulse of force * step, as the
  sample used before, acts in the first substep only: the payload slipped 10 mm
  under the cup on the way (27 mm at 15 kPa) and came to rest 5.9 mm from the
  target. Now it slips 0.27 mm and rests 0.5 mm from the target. A payload that
  is picked up 40 mm off its middle still slips 5 mm while the arm turns, also at
  15 kPa; the reason is not known.
- **Fruit Sorting Robot.** The suction is a pair of opposite forces here too. A
  fruit is one body with two colliders in groups of their own: a convex hull with
  flat faces for the belt and the bins, and a ball for the cup and other fruit.
  The ball has the mass and the inertia, and the hull has none.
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
- **The nine newer samples** (SCARA Robot to Dexterous Hand) keep the
  engine-independent modules of the Babylon.js samples byte for byte; only
  `index.html` and `index.js` are their own. The LiDAR Sensor changes the
  calibration in `differential_drive.js`, and the Dual Arm Robot takes
  `kinematics.js` and `inverse_kinematics.js` from the Pick and Place port of
  this stack, because the Babylon.js files need `BABYLON`. Their cylinders are
  exact Rapier cylinders and their boxes cuboids, so the hulls of the Babylon.js
  samples are not needed. In the SCARA Robot, the LiDAR Sensor and the Dual
  Arm Robot the colliders combine friction by the smaller value, as Havok
  does; Rapier takes the mean by default.
- **Forces and torques stay.** A force or torque added to a Rapier body stays
  until `resetForces` or `resetTorques`, and the two are separate.
  `addForceAtPoint` adds a torque too: in the SCARA Robot the small torque of a
  suction pull that was a little off centre grew from step to step until the
  part rocked off the cup (12 to 14 degrees). Every step resets both.
- **The velocity motor gives way.** A force-based velocity motor of Rapier
  gives way under load by about 1 / (damping x step). The Z axis of the
  Cartesian Robot sagged 0.49 mm under the 1 kg slide at a damping of 1e3 and
  0.00005 mm at 1e6, which it uses.
- **Chains of impulse joints converge slowly.** The arm of RRT Motion Planning
  sagged 0.54 degrees at the shoulder with 20 x 2 iterations, and a joint that
  was asked for 5.73 deg/s turned at 4.24; only more iterations helped (50 x 4:
  0.13 degrees). Its servo therefore adds back the speed that a joint did not
  reach, which brings the error at rest to 0.011 degrees. The legs of the
  Stewart Platform stay 0.66 mm short of their command with 8 x 2 iterations
  and 0.021 mm with 16 x 16, which it uses. The arms of the Dual Arm Robot
  sagged 72 mm with 8 x 1 and 3.2 mm with 24 x 12 and a stiffer servo; the
  multibody joints of rapier.js 0.21, which would solve a chain exactly, have
  no motors.
- **Soft contacts.** With the contact frequency of 30 Hz that Rapier takes by
  default, the fingers of the Dual Arm Robot sank 10 mm into what they held,
  those of the Parallel Gripper 8 to 26 mm and those of Pick and Place 14 mm,
  the cup of the Vacuum Gripper sank 2.9 mm, and the ball of the Stewart
  Platform sank 0.4 mm into the plate, bobbed and never came to rest. The Dual
  Arm Robot and Peg-in-Hole use 120 Hz, Impedance Control, Collision
  Detection, the Stewart Platform, the Dexterous Hand, the Parallel Gripper,
  Pick and Place, the Vacuum Gripper and Tower of Hanoi 240 Hz.
- **Contacts are used again.** Rapier keeps the contact points of two shapes
  until they have moved some way against each other (`contact_recycling`), and
  starts a contact 20 mm before the touch. In Tower of Hanoi a finger was held
  back 5 mm before a disk, or the two fingers sank 20 and 6.5 mm into it, so
  that it tilted and was pressed into the disk below at the release. The demo
  failed at move 6 after Reset, and with disks that lay some millimetres off
  their peg axis. rapier.js 0.21 has no switch for this, but the
  distance goes with `world.lengthUnit`. With 0.05, a prediction distance that
  stays at 20 mm and contacts of 240 Hz, the fingers sink 0.54 mm, and the disks
  stay within 0.05 mm of each other and 0.21 degrees of flat. Stiffer contacts
  alone were not enough. With a prediction distance of 2 to 10 mm a disk
  kept only the contacts of the side that came near first, and one that fell
  0.45 m sank up to 38 mm into the disk below; a length unit of 0.02 or
  less let the fingers sink 25 mm (both at 120 Hz). The Parallel Gripper and
  Pick and Place use the same three values; their fingers sink 0.1 to 0.6 mm.
  With 240 Hz alone one finger of the Parallel Gripper sank 18 mm into an object
  20 mm off its middle and tilted it by 4 degrees in 3 of 133 grips, and in none
  with all three. In Pick and
  Place a finger that opened 6 mm away from a turned object pushed it before the
  touch until the task ran out of time, and objects from twelve places on the
  tray were put down 3.2 to 3.8 mm off, instead of 0.5 to 2.2 mm. The Vacuum
  Gripper uses them too: a cup that passed 4 to 8 mm beside the payload tipped it
  by up to 4.3 degrees for a moment without a touch, and by up to 4.8 degrees
  with 240 Hz alone. With all three the payload stands still.
- **Contact events.** Rapier reports when a contact starts and stops, within
  its prediction distance of 2 cm, not in every step as Havok does; the
  samples keep the pairs that touch, so that a touch that goes on counts in
  every step. The planned paths of RRT Motion Planning keep 38 to 41 mm from
  everything and give no event (Havok reported one up to 47 mm away).
  `contactDist` of a contact was stale or wrong in three samples and is not
  used.
- **Quadruped Robot.** With position motors of 5000 N m/rad the steps after a push
  could drive the robot faster until it fell; velocity motors with a slow correction of
  the angle stopped that. `numContacts` of a contact pair is above 0 already up to 20 mm before a foot
  touches, so the sample asks for `contactImpulse` above 0. That works for single
  shapes only: for a compound of two boxes on a floor Rapier 0.21 gave an impulse
  of 0 and no solver contacts while its contact force event gave the full weight.
- **Parallel Gripper, Pick and Place, Vacuum Gripper and Tower of Hanoi.** A
  finger or cup touches when `contactCollider` finds the two shapes within
  0.5 mm. This also works for the disks, which are compounds of 24 boxes. The
  contact pairs that the samples asked before began up to 18 mm before the touch
  and ended up to 51 mm after it: with the cup 6 mm above the payload, the vacuum
  took hold and pulled the payload up by 5 mm.
- **SCARA Robot.** A Rapier hull of the 16-sided cup made a contact with the
  part that held four of its five points on one side, and the part tilted 12.6
  degrees; the cup is an exact cylinder. A suction impulse given before the
  step pressed the part only in the first substep (slip 5.3 mm); a force reset
  in every step gives 0.19 mm. The arm sags 0.02 mm (Havok 2.8 mm), and the
  heavy part at 12 kPa is carried up with a gap of 5.1 mm instead of tilting
  off, as with PhysX.
- **Cartesian Robot.** Rhodonite 0.27 uploads a texture pixel by pixel with
  WebGL 2, and the whole sheet took 2.6 s; the page uploads the rectangle that
  changed with `texSubImage2D` (a full redraw takes 190 ms).
- **Stewart Platform.** A generic or prismatic joint of Rapier has one axis,
  the same vector in the frames of both bodies, so the tubes and rods are made
  without a rotation and their colliders and meshes are turned onto the leg.
  On a slope of 1 degree the ball sinks 0.07 mm further into the plate while it
  speeds up, which is 8% of the height it loses in 0.4 s, so the energy there
  is checked against the height lost along the slope.
- **LiDAR Sensor.** The beams are `castRayAndGetNormal` calls, within 0.004 mm
  of the shapes. Rapier puts a new collider into its query tree only during a
  step, so the scene takes a step of zero length when it is made. The
  odometry uses a rolling radius of 0.1800 m and a track width of 1.038 m from
  a straight run and a spin in place (Havok 0.1796 and 1.0812 m); the lap ends
  49 mm off (Havok 143 mm). With low friction the robot hits the wall after
  37.7 s (Havok 60.9 s).
- **Mobile Robot.** The wheels turn the robot on a track of 1.042 m, nearly
  their separation of 1.04 m, both ways, at 0.3 to 1.0 rad/s and with the
  payload. With the 1.062 m used before, the odometry turned 1.9% too little
  and ended the waypoint course 0.23 m off; now it ends 14 mm off.
- **Dual Arm Robot.** A bar that both arms carry slides in the grippers when
  the turn passes certain poses of the arms: 12 to 15 mm with 24 x 12
  iterations, 10.53 and 11.26 mm with the current 32 x 12, and 8.6 and 6.7 mm with 24 x 24 (Havok 1.3 mm). The test allows 20
  mm in the shared carry and in the out-of-sync runs, and 6 mm in the handover
  (Babylon.js: 4 mm). The earlier 24 x 12 setting took 1.8 to 2 ms per step.
  This version has stages 1 to 5 only. Rapier has no function for the force of
  a joint; it can be read from the serialized joints, but only of the last
  substep, and that one swings with 32 x 12. In a trial with 8 x 48 a push at
  one end turned the bar by 0.073 instead of 0.120 rad, and an arm that was
  0.15 s late cost 42.8 mm of slip with giving way and 24.8 mm without. See
  [why the Rapier version stops at stage 5](../samples/dual_arm_robot.md#why-the-rapier-version-stops-at-stage-5).
- **Impedance Control and Peg-in-Hole.** The torques act on the child body of
  each impulse joint and against its parent; Rapier does not slow slow bodies
  down, so the weak gravity of the Babylon.js samples is not needed. With one
  solver pass the position control of the plate pressed with 84 N instead of
  267 N; the samples use 4 iterations of 16 passes. The arm takes a virtual
  spring up to about 150 000 N/m, so the too-stiff stage uses 500 000 N/m.
  Rapier keeps old contact points while bodies move little, and a peg that
  slid past an edge stayed on an upward normal with 5 mm of room; the peg
  rebuilds its contacts before every step. Rapier keeps a hull of any number
  of sides, but its point and ray queries miss the faces of the wedges of the
  hole by up to 3.4 mm, so the test reads the corners of the hulls back from
  the engine. At 120 Hz every stage of Peg-in-Hole behaves and all 20 tries go
  in; at 160 and 240 Hz one try in twenty caught where the chamfer meets the
  wall. Peg-in-Hole presses harder than with Havok, and its test allows it:
  230 N under position control (limit 250 N, Babylon.js 200 N), up to 34 N in
  the tries (limit 40 N, Babylon.js 20 N), and a stiff wrist that jams with
  38.4 N where the arm gives up at 40 N.
- **Dexterous Hand.** The hand runs at the real gravity, and all six stages
  run, but it holds less well than with Havok. A joint motor that a contact
  holds still pushes with less than its torque limit, and with more the more
  solver passes there are: a link of 8 g on a motor of 0.15 N m pressed on a
  ball with 0.25 N at one pass, 0.97 N at 4, 3.6 N at 16 and its full 7.0 N
  from 32. With 16 substeps of one pass the pads pressed with about 1 N (Havok
  6 to 9.6 N) and the can was lost; the hand uses 4 substeps of 8 passes and a
  contact frequency of 240 Hz, 0.39 ms for a step of 1/960 s. Adding torque
  when a joint is too slow made the fingers shake. Wrapped round the can, with
  every motor at its limit, the fingers let it creep by about 1.7 mm/s: it
  moves 7.3 mm while the wrist turns down and 14.4 mm by the time it is back
  (Havok 0.05 mm), and the test allows 10 and 20 mm. A pad on the 16-sided
  roller often touches it at one point, so the roll turns the roller by 39
  degrees where the fingers say 45 (Havok 48), it leans by 9.6 degrees, and the
  whole turn ends at 319 degrees (Havok 363); the test allows 300 to 380
  degrees and 30 from what the fingers say. The larger inertia of the wrist is
  still needed (with its own the wrist sagged 0.31 degrees and the can was
  lost); that of the knuckles is kept because `hand_model.js` uses it.
- **Collision Detection.** The arm runs at the real gravity with 4 iterations
  of 16 passes and a contact frequency of 240 Hz, as in Impedance Control.
  Free motion leaves residuals of at most 6.5% of a threshold (0.39 N m on the
  base joint; Havok 12%), so the false-alarm test lowers the thresholds to
  0.05 of their size, not 0.08, to make the observer go off without its model.
  Rapier makes the contact of the hand with a post within one step (0.34 mm
  deep at 0.78 m/s) and the residual jumps in the same step, where Havok took
  two steps; the page therefore reads the pads before it looks for a
  collision, and the reactions are found 0 ms after the touch (Havok 2.1 ms).
  The stop and the retract press 14.7 N at most (Havok 17.7 and 17.3 N), and
  the arm that does not react presses 87 N (Havok 81 N). In the Which link
  stage the touch at the hand is named forearm (J3), not wrist (J5): it loads
  the wrist joint with 0.27 N m, 14% of its threshold, and the forearm joint
  with more than its threshold. That is what Rapier does, and the test expects
  the forearm there (Babylon.js names the wrist). The joints are impulse
  joints with their motors off, as in the other samples; the controller sets
  every torque itself.
- **Cart Pole.** Rapier keeps the energy of a free pole. A 15-degree swing loses
  0.021 degrees in 6 s at 240 Hz, 0.007 degrees at 480 Hz and nothing at
  960 Hz (it gains 0.002), with the period within 6e-6 s of the equations;
  Havok loses 1.15, 0.59 and 0.30 degrees. The weak gravity of the Babylon.js
  sample is not used: with gravity scaled by 1e6 the period agrees to 1e-6 s
  and the swing to 0.0001 degrees, and a pole let go 0.1 degrees from the top
  falls to 30 degrees in 1.2115 s either way, as the model says; the test
  checks both. The cart and the pole may not sleep: with sleeping allowed, a
  pole that swung by 1 degree or less went to sleep after 0.5 s and stayed
  0.88 degrees off. The sample keeps 960 Hz, though 240 Hz would do for the
  physics, so that the LQR, the delays of the Delay stage and the pushes are
  those of the Babylon.js sample. The prismatic and revolute joints are
  impulse joints without motors, as in the other samples: the controller only
  pushes the cart. After the 80 ms delay the pole falls 0.57 s after the push
  (Havok 0.9 s). Rhodonite moves an entity only when the scene is drawn, so
  the display test draws before it reads the marks, and it allows 1e-6 for
  float32.
- **glTF Physics Robot Arm.** The page builds the Rapier world from the
  `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` of the shared file,
  with the reader and modules of the Babylon.js sample byte for byte. glTF,
  Rhodonite and Rapier are all right-handed, so this sample uses the numbers
  of the file as they are, with no Z mirroring; only the camera is given
  mirrored to `createStage`. Each joint is a generic impulse joint on the two
  frames of the file: an axis limited to zero is locked, a range is a limit of
  Rapier, and a soft limit is a spring and damper of the page outside the
  range, applied with the drives. The page applies the drives as forces that
  last the step (`addForce`, reset before every step). As impulses they acted
  in the first of the 4 substeps alone: the arm lost energy (2.0% swing past
  for a model of 3.8%), J2 sagged 0.792 degrees for 0.816, and the fingers
  held the block only in that substep: with 8 substeps it slid out of the
  hand at 16 mm/s (40 mm with contacts at 960 Hz, 6.5 mm with 16 substeps of
  16 passes), and with 4 one finger pressed 2.97 N for a spring of 2.81 N. As forces
  the step of 0.2 rad swings past by 4.19% where one body, integrated in 4
  substeps as Rapier does, swings past by 4.12%; J2 sags 0.816 degrees for
  0.816, and the block moves 0.48 mm in the hand (Havok 0.01 mm). On the step
  of 1.2 rad J1 turns at up to 18 rad/s, the arm bends out by up to 7.4
  degrees at J2 to J4 and its inertia about J1 grows from 0.0437 to
  0.0471 kg m^2, so it swings past by 4.5% for 3.7%: the check allows 0.3% on
  the small step and 1% on the big one, either way (Havok's check allows any
  swing past below the model, because Havok loses energy in the chain). The
  world uses the real gravity: with gravity scaled by 1e6 the sag is the same
  to 0.0001 degrees, and the test checks both. It steps at 960 Hz with 4
  substeps of 4 passes and a contact frequency of 240 Hz (at 30 Hz the fingers
  sank into the block; at 120 Hz they pressed 5% short of their spring).
  Masses and inertias are those of the file (density 0 on the colliders and
  `setAdditionalMassProperties`), within 4.2e-5%. Boxes, spheres, capsules and
  cylinders are Rapier's own shapes; a tapered cylinder or capsule is a convex
  hull, a plane a box 0.1 m thick, a mesh a convex hull or a triangle mesh.
  Rapier has one friction coefficient, so a collider takes the dynamic friction
  of its material. Its combine rules are those of the file, but Rapier takes
  the rule of the higher priority, Max > Multiply > Min > Average, where the
  specification has average > minimum > maximum > multiply: they agree where
  both say the same, where one says nothing, or where maximum meets multiply,
  and not where minimum meets average (0.2 for 0.4 in the test). The page
  compares every pair of colliders of the file and finds no difference. A
  filter becomes collision groups of 16 bits of membership and 16 of what it
  collides with (up to 15 systems), compared pair by pair with the rule of the
  specification. The trigger is a sensor with the filter of the trigger on a
  fixed body; it reports the block and no finger. Of the quirks of Havok,
  none shows here: Rapier gives a ball the speed of its bounce in the step of
  the impact (-2.496 m/s, then 2.247 m/s), the turret does not touch the
  pedestal even with contacts on in J1 (the joint is still made with the
  static body of the pedestal), each body has the filters of its own
  colliders, and twelve resets leave the counts of bodies, colliders, joints
  and entities as they were. Both fingers at their maxForce let the block slide
  as in Havok (the fingers ended 3.5 and 19.2 mm in, and the block 7.5 mm off
  the middle of the tray), so the 3.5 mm squeeze is kept. Bounces are 80.3%,
  35.7% and 8.9% of the drop (Havok 81.7%, 36.5% and 9.2%).

- **Robot Lab.** The five modules are those of the Babylon.js sample byte
  for byte, and the robots come from the shared URDF and STL files. Each body
  is in the frame of its URDF link, so colliders, centres of mass, inertias
  and joint frames are used as the file gives them. Each joint is a generic
  impulse joint with every axis locked but one, turned so that its X axis is
  the joint axis. The legs use Rapier's velocity motor (damping 1e6, at most
  3.2 N m) with the loop of the Babylon.js sample. On a body of 5e-4 kg m^2 it
  made 5 rad/s in one step without load, gained 2.5 rad/s per step against
  2 N m, and turned backwards against 4 N m: a true torque-limited drive at
  960 Hz, so the forces of the glTF sample are not needed here. The UR5 uses
  the position motor with the efforts of the file, and the rate of the target
  as its velocity; the tip is 1 to 2 mm off its path while it moves. Masses
  are those of the file (density 0 and `setAdditionalMassProperties`); the
  inertia floor of the legs is kept, though Rapier does not need it (feet
  1.5 mm off their targets without it, 1.0 mm with it). The cubes, floor,
  rails and pedestal are cuboids, and the tool parts cylinders. Rhodonite
  0.27 takes no canvas as a texture, so the floor becomes a PNG image first.
  A cube that the wrist presses into the floor sinks into it: on a test
  bench, a cube of 0.12 kg pressed with 300 N sank 17.66 mm. Neither the
  contact frequency (30 to 960 Hz), nor the substeps (1 to 16), nor the step
  changed this. It probably explains the 18 missed picks in 600 s (Havok
  12) and the one sweep (see
  [Robot Lab](../samples/robot_lab.md#on-the-other-stacks)).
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
      cube_solver_hand/
      delta_robot/
      mobile_robot/
      quadruped_robot/
      humanoid_robot/
      urdf_loader/
      conveyor_belt/
      fruit_sorting_robot/
      scara_robot/
      cartesian_robot/
      stewart_platform/
      lidar_sensor/
      dual_arm_robot/
      rrt_motion_planning/
      impedance_control/
      peg_in_hole/
      dexterous_hand/
      collision_detection/
      cart_pole/
      gltf_physics_robot_arm/
      robot_lab/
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
- [SCARA Robot](../samples/scara_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/scara_robot/), [`examples/rhodonite/rapier/scara_robot/`](../../examples/rhodonite/rapier/scara_robot/)
- [Cartesian Robot](../samples/cartesian_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/cartesian_robot/), [`examples/rhodonite/rapier/cartesian_robot/`](../../examples/rhodonite/rapier/cartesian_robot/)
- [Stewart Platform](../samples/stewart_platform.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/stewart_platform/), [`examples/rhodonite/rapier/stewart_platform/`](../../examples/rhodonite/rapier/stewart_platform/)
- [LiDAR Sensor](../samples/lidar_sensor.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/lidar_sensor/), [`examples/rhodonite/rapier/lidar_sensor/`](../../examples/rhodonite/rapier/lidar_sensor/)
- [Dual Arm Robot](../samples/dual_arm_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/dual_arm_robot/), [`examples/rhodonite/rapier/dual_arm_robot/`](../../examples/rhodonite/rapier/dual_arm_robot/)
- [RRT Motion Planning](../samples/rrt_motion_planning.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/rrt_motion_planning/), [`examples/rhodonite/rapier/rrt_motion_planning/`](../../examples/rhodonite/rapier/rrt_motion_planning/)
- [Impedance Control](../samples/impedance_control.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/impedance_control/), [`examples/rhodonite/rapier/impedance_control/`](../../examples/rhodonite/rapier/impedance_control/)
- [Peg-in-Hole](../samples/peg_in_hole.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/peg_in_hole/), [`examples/rhodonite/rapier/peg_in_hole/`](../../examples/rhodonite/rapier/peg_in_hole/)
- [Dexterous Hand](../samples/dexterous_hand.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/dexterous_hand/), [`examples/rhodonite/rapier/dexterous_hand/`](../../examples/rhodonite/rapier/dexterous_hand/)
- [Collision Detection](../samples/collision_detection.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/collision_detection/), [`examples/rhodonite/rapier/collision_detection/`](../../examples/rhodonite/rapier/collision_detection/)
- [Cart Pole](../samples/cart_pole.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/cart_pole/), [`examples/rhodonite/rapier/cart_pole/`](../../examples/rhodonite/rapier/cart_pole/)
- [glTF Physics Robot Arm](../samples/gltf_physics_robot_arm.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/gltf_physics_robot_arm/), [`examples/rhodonite/rapier/gltf_physics_robot_arm/`](../../examples/rhodonite/rapier/gltf_physics_robot_arm/)
- [Robot Lab](../samples/robot_lab.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/robot_lab/), [`examples/rhodonite/rapier/robot_lab/`](../../examples/rhodonite/rapier/robot_lab/)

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
| Parallel Gripper / Pick and Place / Vacuum / Hanoi | Gripper lift slipped 0.23 mm, with the fingers 0.37 mm in the object at 60 N; Pick and Place placed the object 0.59 mm from target with 0.72 mm maximum in-grip slip and the fingers 0.30 mm in the object; with 2 N per finger, or with 8 N on the 4 kg object, the object slid out of the fingers at the lift and stayed on the Pick tray; the vacuum held the payload with 23.9 N and no joint and placed it within 0.6 mm, with 0.27 mm of slip and the cup 0.2 mm in the payload at most, and with the vacuum switched off on the way the payload fell 0.34 m in 0.4 s; the 3-disk Hanoi task solved 7 moves in 73.84 s, with 1.94 mm peg-axis error and 0.33 mm slip, the same after every Reset, and also from eight starts with disks up to 21 mm off their axis; a disk that falls 0.45 m onto the tower sinks 0.4 mm at most |
| Delta / Mobile / Quadruped / Humanoid | Delta Auto Demo stayed within 1.56 mm; mobile waypoint and safety-stop modes completed. With the caster on the correct side of the axle, the low-friction preset uses the slider minimum (0.10); all four waypoints were reached with 2.97 m maximum odometry error versus 0.23 m in normal mode. Quadruped Crawl/Trot moved 2.83 m with 139 mm stance slip on the guide, and 2.65 m with 0.24 m slip without a guide, and the robot stayed up after 141 of 144 pushes of 20 N s; humanoid completed six contact-gated steps and 1.009 m of travel with 2.74 mm slip on its guide, and 1.007 m with 12.8 mm slip without a guide, where it completed the walk after 133 of 144 pushes of 2 to 4 N s |
| URDF Loader, damping and friction | A block sinks at the calculated 0.490, 0.0491 and 0.0049 m/s against 40, 400 and 4000 N s/m. The damped pendulum stays within 0.0004 rad of the calculation and the one with friction within 0.0009 rad; the free one loses 0.04% per swing. Mimic joints stay within 0.0006 rad and 0.6 mm of their rule. A cube of 8 cm on an arm of 0.2 m, which the solver finds harder than a rod, creeps at 0.03 rad/s where friction should hold it |
| URDF / Conveyor / Sorting | The URDF models parsed and moved with mass/COM/inertia; fixed descendants merge into movable bodies, and massless-intermediate, limitless-continuous and rotated-prismatic-frame cases were checked. SCARA wrote the whole "hello" (1.62 m of line) with 726 ink points and no gap above 1.8 mm (the points are 2 mm apart), and a second text on top by moving the oldest of its 1200 points; conveyor delivered 6 boxes with 2.0 mm mean station error and identical 30/60/144 FPS stepping; normal sorting produced 10 correct fruit in 40 s, no wrong bin, 3.7 mm platform error; a perfect sphere took 2/7 of the speed of a belt that starts, and the cup, which has no joint, held a fruit at 90% of the acceleration that statics allows and lost it at 110%; in ten simulated minutes 129 fruit were sorted, none into a wrong bin; and physical 5.11° / 109.99° shoulder stops |
| WebGPU / responsive / cleanup | All 17 Rhodonite pages reported a real WebGPU renderer and non-empty Rapier world. Every page had no horizontal overflow at a 390 px-wide viewport, no visible error, and the focused Reset tests restored body/collider/joint/entity counts |
| Physics shapes (WebGL 2) | In all 17 samples every collider, and every part of a compound collider, has a wireframe of its size at its place: 5 to 88 shapes for each sample, the floor included. The largest difference is 1.8 mm, of which 1 mm is the distance of the lines from the shape. The switch hides all of them |

The thirteen newer samples, each with its full suite (headless Chrome, WebGL 2, no console errors):

| Sample | Tests | Result |
|:--|:--|:--|
| SCARA Robot | 15 | PTP and LIN palletising placed the parts within 0.4 mm with 0.19 mm of slip on the cup; ten simulated minutes, 107 placements, no failure |
| Cartesian Robot | 16 | The gasket was drawn within 0.05 mm of its contour; with feed-forward the circle test lags 0.05 mm; ten simulated minutes, 15 loops, no alarm |
| Stewart Platform | 17 | The ride stays within 0.11 mm and 0.03 degrees; the ball is led round its circle within 9.8 mm; a free ball rolls with 99.9% of the ideal acceleration on 8 degrees |
| LiDAR Sensor | 22 | 171 869 beams within 0.004 mm of the shapes; the normal lap took 47.5 s, with the odometry 49 mm off and the map 25 mm off on average; with low friction and scan matching the odometry was 6.0 m off and the corrected pose 35 mm at most |
| Dual Arm Robot | 19 | The handover slipped 4.7 mm at most and the shared carry 11.3 mm (Havok 1.3 mm); one arm alone, a weak grip and letting go too early fail as they should |
| RRT Motion Planning | 17 | 1500 poses for each scene: the model is never less careful than Rapier; the three planned runs end within 0.8 mm of the goal without a touch |
| Impedance Control | 20 | A free pendulum swings with 1.2868 s for 1.2862 s; the plate is pressed with 14.57 N by a soft spring and 82.15 N by a stiff one |
| Peg-in-Hole | 20 | From 6 mm off the peg goes in with 13.2 N at most; the search finds the hole 0.28 mm off; 20 more tries all went in, with 34 N at most |
| Dexterous Hand | 12 | All six stages end DONE; the pinch presses with 3.000 and 2.985 N; the can slides 14.4 mm in the hand (Havok 0.05 mm) and the whole turn reaches 319 degrees; with a friction of 0.2, 0.3 N lose the cube and 1.5 N hold it |
| Collision Detection | 14 | Free motion leaves 6.5% of a threshold (Havok 12%); the pushes are read as 40.008 N and 30.000 N; a touch is found in the step it happens, at 1.4 N, and the stop presses 14.7 N at most (Havok 17.7 N); the hand pad is named forearm |
| Cart Pole | 15 | A free swing keeps its amplitude (Havok loses 2%) with 1.19507 s for 1.19507 s; balance within 0.009 degrees; the swing-up is caught after 3.18 s; the critical delay is 61.5 ms, as with Havok |
| glTF Physics Robot Arm | 10 | The file builds 11 bodies, 18 colliders, a trigger and 6 joints with the masses of the file within 4.2e-5%; the arm swings past a step of J1 by 4.19% for 4.12%; the arm bends out on the big step and swings past by 4.5% for 3.7%; J2 sags 0.816 degrees for 0.816; the block moves 0.48 mm in the hand (Havok 0.01 mm); bounces of 80.3%, 35.7% and 8.9% of the drop |
| Robot Lab | 13 | Solo12 stands at 225.5 mm with joint errors at most 0.33 degrees; on the patrol the feet stay 1.0 mm from their targets, and the body moves up and down at 29 mm/s RMS (Havok 58); the held cube stays within 0.53 mm of the cup; the pyramid is built in 42.5 s, as on Havok; a ball bounces to 172 mm; four resets leave 32 bodies, 39 colliders and 18 joints; in 600 simulated seconds 10 pyramids, 18 missed picks, 6 cubes put back, 1 sweep and no fall |

In real time, in headless Chrome on the GPU at 57 frames a second, the Auto
Demo of Collision Detection did its 6 stages in 78.9 s for 78.4 s of
simulated time, that of Cart Pole in 83.3 s for 83.0 s, and that of glTF
Physics Robot Arm in 69.4 s for 68.7 s, without a failure or a console
error. With SwiftShader, which draws about 2.5 frames a
second here, the loop drops the time beyond 0.1 s of each frame and falls
behind by that much, as Impedance Control does.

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
(await import('../../../../tests/rhodonite-rapier/scara_robot.js')).runScaraRobotTests();
(await import('../../../../tests/rhodonite-rapier/cartesian_robot.js')).runCartesianRobotTests();
(await import('../../../../tests/rhodonite-rapier/stewart_platform.js')).runStewartPlatformTests();
(await import('../../../../tests/rhodonite-rapier/lidar_sensor.js')).runLidarSensorTests();
(await import('../../../../tests/rhodonite-rapier/dual_arm_robot.js')).runDualArmRobotTests();
(await import('../../../../tests/rhodonite-rapier/rrt_motion_planning.js')).runRrtMotionPlanningTests();
(await import('../../../../tests/rhodonite-rapier/impedance_control.js')).runImpedanceControlTests();
(await import('../../../../tests/rhodonite-rapier/peg_in_hole.js')).runPegInHoleTests();
(await import('../../../../tests/rhodonite-rapier/dexterous_hand.js')).runDexterousHandTests();
(await import('../../../../tests/rhodonite-rapier/collision_detection.js')).runCollisionDetectionTests();
(await import('../../../../tests/rhodonite-rapier/cart_pole.js')).runCartPoleTests();
(await import('../../../../tests/rhodonite-rapier/gltf_physics_robot_arm.js')).runGltfPhysicsRobotArmTests();
(await import('../../../../tests/rhodonite-rapier/robot_lab.js')).runRobotLabTests();
```

[Back to the overview](../../README.md)
