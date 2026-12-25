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
- **Fruit Sorting Robot.** Bullet filters collisions by body and not by shape, so
  a fruit has one shape at a time: a hull with flat faces on the belt, and a
  sphere from the moment the cup takes it. A fruit that is let go over a bin
  stays a sphere, and one that comes off the cup gets its flat faces back. The
  hulls, the belt and the bins have polyhedral features, so that Bullet clips
  their faces against each other; with one contact point at a time a fruit rocked
  on the belt by 2 deg, and now by less than 1 deg. The solver makes 60 iterations
  and the shoulder servo has a gain of 20. With 10 iterations and a gain of 5 the
  cup was 4 mm away from its place at the grip, which the suction joint of before
  had hidden, and a fruit that touched one side of the lip did not seat.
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
- **URDF Loader, damping and friction.** They are the motor of a second
  constraint in the same place, with the target speed 0. The motor and this brake
  work against each other, and the solver makes 120 iterations to find the
  balance: with 20 a motor of 1 N m turned an arm at 0.16 rad/s against a
  friction of 1.1 N m, and a mimic joint stayed 0.011 rad behind. The bodies have
  no damping of their own. `getLinearPos()` of a slider is the position at the
  start of the step, so the page adds the way of the step from the velocities of
  the bodies; one step late, a damping of 4000 N s/m swung and let its load sink
  10% too fast. The angle of a hinge is up to date, but the poses of the entities
  are one step old. That is most of the orientation error that the panel shows
  while a joint turns fast, 1.2 deg on the wheels of the cart.
- **URDF Loader, camera.** The views of the models have the angles of the
  Babylon.js page, which count from the x axis. The orbit camera of this page
  counts from the z axis, so it adds 90 deg.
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
- **Finger force at the corners (Tower of Hanoi).** A finger touches the flat
  side of a disk at four corners, and nothing says how its force is shared
  between them. Bullet starts each step from the forces of the last one (warm
  starting) and solves the contacts in the same order, so nearly all of the
  force could stay on one corner of each finger. The disk then swung about
  these two points as on a hinge. In the weak grip the first disk tilted by
  more than 3 degrees or fell in about a third of the runs, and which ones
  depended on the steps before a reset: that made the test fail now and then.
  While a disk hangs in the gripper, the page now switches warm starting off
  and lets the solver take the contacts in a random order
  (`shareContactForces()`). The disk then hung within 0.4 degrees, with less
  than 1 mm of slip, in all of 39 runs. Switching only warm starting off was not
  enough, and fixed friction directions changed nothing. The random order has a
  price: the tool is up to 6 mm off its command instead of 3 mm, and a step
  with the whole tower awake takes about 10 instead of 6 ms. Left on all the time,
  the page ran 20% slower than real time.
- **Physics shapes.** Show Physics Shapes draws every collision shape as a
  white wireframe, as the Babylon.js and three.js samples do: a mesh of the
  size of the shape at the place of its body, drawn with
  `RENDERSTYLE_WIREFRAME`. The floor is a shape too. The materials of the
  meshes are drawn a little deeper (`depthBias`), so a mesh does not hide the
  wireframe of a shape of its own size. The shapes used to be translucent blue
  surfaces of the size of the meshes, which could not be told from the meshes.
  The Humanoid Robot has no such switch.
- **The nine newer samples** (SCARA Robot to Dexterous Hand) keep the
  engine-independent modules of the Babylon.js samples byte for byte; only
  `index.html` and `index.js` are their own. The LiDAR Sensor changes one
  value of `differential_drive.js` (see below), and the SCARA Robot, the Dual
  Arm Robot and the Dexterous Hand have a copy of `left-handed-math.js`. The
  `kinematics.js` and `inverse_kinematics.js` of the Dual Arm Robot are the
  Babylon.js files with `LeftHanded.` in place of `BABYLON.`.
- **Entity poses lag one step.** PlayCanvas copies the motion state of a body
  into its entity, and Bullet interpolates that state one fixed step behind
  the solved body; this build of Ammo does not bind
  `setLatencyMotionStateInterpolation`. A servo that measures the entity
  measures one step late: an axis of the Cartesian Robot that sped up at
  4 m/s^2 fell 0.7 mm behind its command, and the ball stage of the Stewart
  Platform lagged 1.62 degrees (Havok 1.19). The Cartesian Robot and the
  Stewart Platform copy the transforms of the bodies into the entities after
  every step (Stewart: 1.11 degrees); the SCARA Robot, the LiDAR Sensor and
  the Dexterous Hand read the bodies. The Dual Arm Robot still reads the
  entities: with the copy, a handover slipped 6.8 mm, more than its limit of
  4 mm.
- **Solver iterations.** A chain of Bullet constraints sags under load by
  about the inverse of the iterations. The Cartesian Robot uses 50 (with 20
  the tool stood 0.44 mm beside the axes), the SCARA Robot and the Stewart
  Platform 100, and the Dual Arm Robot and RRT Motion Planning 200 (the arm of
  RRT sagged 1.5 degrees at the shoulder with 20, 0.09 with 200; the arms of
  the Dual Arm Robot sagged 61 mm at 25 iterations and 5.5 mm at 200).
- **Warm starting.** Bullet starts a step from the impulses of the step before,
  at 0.85 of them. The ball of the Stewart Platform slipped for one step every
  few steps above about 0.4 m/s, by up to 0.17 m/s, and with no warm start it
  rolls (speed and spin agree within 0.1 mm/s). The SCARA part turned by up to
  0.69 degrees on the cup with 0.85 and by 0.10 with full warm starting, and
  the gripped bar of the Dual Arm Robot crept less with it too.
- **SCARA Robot.** The suction pulls the part through the middle of its face
  while the part lies on the cup, and through the point under the cup when
  it hangs below it. Pulled under the cup, a part 0.3 mm off centre walked off
  the cup with the tool at rest: Bullet turned the torque of the pull into a
  sideways force at the friction of the cup, and a push of 1.5 N slid the part
  9.7 mm in 0.5 s where friction should hold 3.75 N. The slider of the quill
  does not give way as the Havok motor does, so the arm sags 0.13 mm (Havok
  2.8 mm).
- **Stewart Platform.** The load is modelled as more inertia of the plate and a
  torque, so the inertia of its raised centre of mass under acceleration is
  missing. A free ball keeps rolling on a slope of 1 degree and on the level
  plate, where Havok brakes slow bodies.
- **LiDAR Sensor.** The beams are `rayTest` calls. A Bullet ray cast against a
  convex shape stops when it comes within 1 cm of it, and sometimes sooner:
  8.45 mm short at normal incidence 8.3 m away, up to 22 mm on a capsule, and a
  ray that grazed a corner within 1 cm counted as a hit up to 5 m off. The
  walls, the rack and the corner of the hall are therefore triangle meshes,
  which a ray meets within 0.003 mm, and the pillar is an upright prism of 720
  sides (0.11 mm). The crate has to stay a convex box, because it moves: its
  beams end 0.0005 mm short in the median and up to 57 mm short, 38 of 5709
  beams more than 1 cm. The odometry uses a track width of 1.04 m, from a
  spin in place (Havok 1.0812 m); the lap ends 338 mm and 3.8 degrees off
  (Havok 143 mm and 1.7 degrees). Bullet multiplies two frictions, so the
  frictions are set so that their products are the smaller ones of Havok.
- **RRT Motion Planning.** The clearance is asked of Ammo with
  `contactPairTest` on convex probes. This build reports a pair only within
  its margins plus 2 cm, and its GJK stops early beyond about two margins plus
  2 cm, giving distances 0.05 to 0.15 m too large past 0.5 m. The probes
  therefore have a margin of 0.5 m, which is added back: the distances are
  exact to 1e-7 m from 0.3 to 1 m. Bullet makes contacts between two static
  bodies, which PlayCanvas keeps active; those are skipped. Bullet keeps
  contact points only within 2 cm, so the planned runs give no contact event
  (Havok reported one 47.5 mm before a touch).
- **Dual Arm Robot.** The arms sag 3.2 and 5.5 mm at rest with 200 iterations,
  and the palms part 30 mm when the grippers are pulled 60 mm apart (the test
  allows 6 mm more than the Babylon.js one). In stages 6 to 8 the fixed joint
  between the last link and the tool flange is the force sensor of the wrist.
  Bullet writes the force and the torque of a constraint into its
  `btJointFeedback`, if it has one, and this build of Ammo does not bind that.
  `FixedJointSensor` in `ammo-common.js` reserves the 64 bytes and writes their
  address into the constraint. It checks the words around it first, and at
  every reading that the address is still there, because PlayCanvas makes a new
  constraint when a joint is changed. An empty hand of 8.829 N reads 8.829 N on
  average. Single steps are noisy (by up to 15 N with 8 kg while the arms give
  way); smoothed over 0.05 s the force stays within 0.9 N. `force_yielding.js`
  is that of the Babylon.js sample byte for byte, with the same settings, and
  the weak gravity of that sample is not needed. The contacts hold a bar less
  well than those of Havok and PhysX: pushed at one end it creeps by 4 to 5 mm a
  second in the fingers, and the test allows more slip (25 mm in the push
  program, where the Babylon.js one allows 7 mm). With a virtual inertia of
  1 kg m^2 instead of 3 a bar of 8 kg turned in the gripper of arm A.
- **Impedance Control and Peg-in-Hole.** A torque given to a Bullet body
  reaches its joint in full (0.996 to 1.001 of it), and Bullet does not slow
  slow bodies down, so the weak gravity of the Babylon.js samples is not
  needed. How stiff the arm is under its motors depends on the iterations: the
  position control of Peg-in-Hole pressed on the chamfer with 33, 59, 84 and
  110 N at 50, 100, 150 and 200 iterations, and the sample uses 150 (Havok
  about 100 N). The arm of Impedance Control takes a virtual spring up to
  1 000 000 N/m. In Peg-in-Hole the tolerances of the GJK and of the margins of
  Bullet are fixed lengths (0.01, 0.001 and 0.04 units): with one unit to a
  metre, contacts were up to 2.3 mm off, and at the end of the chamfer Ammo
  made contacts of distance 0 between bodies 3 mm apart, on which the peg
  stood 8.7 mm down with 47 N. The world of that sample is therefore 50 units
  to a metre (forces x 50, torques and inertia x 2500), and its contacts are
  then good to 1e-4 mm. Old contacts are dropped only beyond 2% of the size of
  a shape, 2.65 mm for the peg, and they pushed it; the sample sets a fixed
  threshold of 0.4 mm by writing the flag of the dispatcher into the memory of
  Ammo, which does not bind it. Split impulse is off: with it, a leaning peg
  stayed 0.4 mm inside the wall and never jammed. The wedges of the hole left
  a groove of 0.1 mm at their seams, so the hole is 32 slabs with parallel
  sides. A peg pressed on the wall rocks between two steps, by 0.03 to 0.09
  mm; its test asks for the room in the hole over the median of a wait, and
  allows a drag of 8 instead of 10 times 1.6 N under position control.
- **Dexterous Hand.** The hand runs at the real gravity: Bullet does not slow
  slow bodies down (swings of 10, 0.5 and 0.05 degrees of a 5 g pendulum were
  unchanged after 20 s). The margin of a Bullet capsule is 0.04 m whatever its
  radius, and `setMargin` makes the capsule bigger, so the pads are built with
  a radius that leaves the margin out. A capsule pad touches a face at one
  point, where Havok keeps one at each end, and a tilted pad turns its finger
  about its length: the spread joints drifted up to 19 degrees (Havok 0.3). A
  ball at each end of the pad brings that to 13 degrees, not lower. Five of
  the six stages run; **the whole turn does not**: the roller is lost when the
  fingers let go of it for the first time, in every run. The roll turns the
  roller by 23 degrees where the fingers say 31 (Havok 48 and 44), and it
  leans by 18 degrees. In the least-force stage the cube creeps, turns 5
  degrees and leans on the middle finger, and it is lost only at 0.066 N, below
  the 0.184 N that friction needs. One step of 1/960 s takes 0.63 ms at 100
  iterations and 1.41 ms at 200, and real time needs 1.04 ms, so the hand uses
  100; with 200 the first quarter of the whole turn works, and the roller is
  lost at the change of grasp all the same.
- **Collision Detection.** The arm runs at the real gravity, with 50
  iterations, and its residual stays at 16% of a threshold in free motion
  (J4; Havok 12%, J1). The momentum observer finds the forearm push as 40.11
  N down for 40 (Havok 39.91) and the tool push as 30.00 N, and it finds the
  post 1 step (1.04 ms) after the touch, at 0.67 N (Havok 2 steps, 1.9 N). The
  arm hits the post at 0.62 m/s (Havok 0.45), so Stop and Retract let the
  post take 14.9 N at most (Havok 17.7 and 17.3) and Float 18.9 N. **Two
  results differ.** Without a reaction the post takes 82 N at most, as in
  Havok, but 49 N at the end (Havok 73 N; the test asks for 40 N where the
  Babylon.js one asks for 60 N). The finger touches the post on its top
  edge, at one contact point, and as joint 4 gives way (49 degrees, Havok 48)
  the hand is pushed up that edge: the tool point rises from 1.30 m to
  1.41 m. In the stage of three links **the hand pad is named "forearm
  (J3)", not "wrist (J5)"**: both fingers come down on the pad in the same
  step, and they lie along the axis of joint 5, straight under it, so the
  touch has no lever on joint 5 (10% of its threshold) and joint 3 is the last
  joint that feels it. The test checks that. After the post hit the residual
  of joint 6 comes to 0.48 of its threshold with Stop, so "wrist (J5)" is
  named, but in the Auto Demo, which starts the program after a different
  rest, it passed 0.5 and "hand (J6)" was named (Havok "wrist (J4)"). The
  observer without the Coriolis term gives its false alarm at 8.008 N m on
  joint 2, just over the threshold of 8.
- **Cart Pole.** Bullet keeps the energy of the free swing at every step
  rate: at 240, 480 and 960 Hz the period is within 1.9e-5, 5.3e-6 and 1.4e-6
  of the equations, and 0.006, 0.0016 and 0.0003 degrees of a 15 degree swing
  are lost in 6 s (Havok at 960 Hz: 0.30 degrees, and 15.9% without its weak
  gravity). The weak gravity changes nothing in Ammo, so the world has the
  gravity of the model. The sample keeps 960 Hz, so that the LQR, computed
  for that step, the 1 ms steps of the delay and the numbers of the stages
  are those of the Babylon.js sample; a step takes about 0.02 ms. The cart
  and the pole must not sleep: with sleeping allowed, Bullet stopped the
  balanced pole in the balance stage 0.23 degrees off the top, with the motor
  still pushing 0.46 N. An impulse on the cart is shared between the cart and
  the pole over the first two steps, so the test of the masses compares the
  rates 20 steps later (within 0.02%). The getters of the mass and the
  inertia are not bound in this build, so the masses are measured that way.
- **glTF Physics Robot Arm.** The page builds Bullet bodies from the file,
  in its right-handed frame. A body is a compound in the frame of its
  centre of mass on its principal axes, as Bullet takes a diagonal inertia
  only; the mass and inertia, measured back by impulses, are those of the
  file within 1.1e-5%. A joint is a `btGeneric6DofSpringConstraint` (this
  build has no `btGeneric6DofSpring2Constraint`) with the turning axis moved
  to X; Bullet measures its angles the other way round, so a range [min, max]
  becomes [-max, -min] (before that, J2 sagged 21 degrees and the elbow
  stopped at 2.2 rad). A soft limit is a spring of the page, as the drives
  are. Bullet has one friction coefficient: a contact-added callback writes
  the static friction and the restitution of the combine modes into each
  contact, at byte offsets 84 and 92 of the contact point, which the page
  finds at start-up. The filters are the group and mask of `addRigidBody`,
  16 bits in this build. The trigger is a static body without contact
  response, read from the contact manifolds: it reports the block and no
  finger. Bullet does not slow slow bodies in joints, so the world has real
  gravity: J2 sags 0.816 degrees where gravity torque / stiffness says 0.816,
  and the wrist rests at 2.043 rad on its soft limit (Havok 2.033). It keeps
  the energy of the chain: the arm swings past a step of 0.2 rad by 3.9%
  (model 3.8%, Havok 1.4%). On the step of 1.2 rad it swings past by 4.2%
  (model 3.5%): J1 turns at 15 rad/s and J2 and J3 give way to the
  centrifugal load on their springs; with these drives ten times as stiff
  the gap is 3.6% to 3.4%. The check allows 1 point more on that step only.
  Boxes and hulls have polyhedral features, so that Bullet clips their faces
  for a contact: with one point from GJK the fingers stopped 0.3 mm short of
  the block and pressed 3.06 N where the springs say 2.81. A hull keeps a
  margin of 0.2 mm outside it. The block moves 0.29 mm in the hand while it
  is carried (Havok 0.01 mm). A ball bounces within the step of its impact
  (-2.80 to +2.52 m/s for e = 0.9), and the bounces need nothing more than
  the restitution. J1 is joined to the static body of the pedestal: with a
  separate anchor the turret rubbed on the pedestal and swung past by 1.2%,
  late. Bullet's box of a capsule is its default margin of 0.04 m larger
  than the capsule, and `setMargin` would make the capsule bigger, so the
  test of the physics shapes leaves that out. This build has `_malloc` but
  not `_free`, so the centres of the tapered capsule live in memory taken
  once. A step takes 0.25 to 0.32 ms.

- **Robot Lab.** The five modules are those of the Babylon.js sample byte
  for byte, and the robots come from the shared URDF and STL files. A joint
  is a `btHingeConstraint` with a motor whose impulse is limited to the
  effort times the step. Bullet measures the angle of a hinge the other way
  round, so speeds and limits change their sign. The STL meshes are the
  convex hulls that Bullet computes; a hull of the page's own ran out of
  memory on them. The suction cup is a `btGeneric6DofConstraint` with all six
  axes locked. A `btFixedConstraint` of this build does not hold the
  orientation of its bodies when its frames are turned against them: in a
  test with two free boxes one component of the relative quaternion was
  0.99 off within 1 s, and in the sample the arm whipped by up to 0.56 m when
  it gripped a cube. The other samples join bodies with frames along the
  axes of the world, and were not checked for this. The cubes, floor, rails
  and pedestal are `btBoxShape`s, with margins of 1, 40 and 10 mm. On a floor
  that was a hull, or a box with a margin of 4 mm or less, Solo12 walked
  badly along -X only: 0.3 to 0.5 m of 1.4 m in 4 s, with 4 to 5 degrees of
  roll and up to 31 degrees of turn. The solver iterations, ERP, CFM, split
  impulse, warm starting, friction modes and polyhedral contacts did not
  change this. On the floor with a margin of 40 mm all four directions
  covered 1.37 to 1.41 m. Bullet found the contact of a ball with the floor
  about 1.9 mm early, and the ball stopped from 3.2 m/s without a bounce;
  with a contact processing threshold of 0 it bounces to 174 mm (Havok
  174 mm). After a body is put somewhere else, `updateInertiaTensor()` gives
  it back the inertia of its new pose. A contact callback writes the smaller
  friction and the larger restitution into each contact, as Havok combines
  them. Over 600 s the arm built 9 pyramids (Havok 11) and put back 16 cubes
  (Havok 3); this was not looked into (see
  [Robot Lab](../samples/robot_lab.md#on-the-other-stacks)).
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
- [SCARA Robot](../samples/scara_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/scara_robot/), [`examples/playcanvas/ammojs/scara_robot/`](../../examples/playcanvas/ammojs/scara_robot/)
- [Cartesian Robot](../samples/cartesian_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/cartesian_robot/), [`examples/playcanvas/ammojs/cartesian_robot/`](../../examples/playcanvas/ammojs/cartesian_robot/)
- [Stewart Platform](../samples/stewart_platform.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/stewart_platform/), [`examples/playcanvas/ammojs/stewart_platform/`](../../examples/playcanvas/ammojs/stewart_platform/)
- [LiDAR Sensor](../samples/lidar_sensor.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/lidar_sensor/), [`examples/playcanvas/ammojs/lidar_sensor/`](../../examples/playcanvas/ammojs/lidar_sensor/)
- [Dual Arm Robot](../samples/dual_arm_robot.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/dual_arm_robot/), [`examples/playcanvas/ammojs/dual_arm_robot/`](../../examples/playcanvas/ammojs/dual_arm_robot/)
- [RRT Motion Planning](../samples/rrt_motion_planning.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/rrt_motion_planning/), [`examples/playcanvas/ammojs/rrt_motion_planning/`](../../examples/playcanvas/ammojs/rrt_motion_planning/)
- [Impedance Control](../samples/impedance_control.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/impedance_control/), [`examples/playcanvas/ammojs/impedance_control/`](../../examples/playcanvas/ammojs/impedance_control/)
- [Peg-in-Hole](../samples/peg_in_hole.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/peg_in_hole/), [`examples/playcanvas/ammojs/peg_in_hole/`](../../examples/playcanvas/ammojs/peg_in_hole/)
- [Dexterous Hand](../samples/dexterous_hand.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/dexterous_hand/), [`examples/playcanvas/ammojs/dexterous_hand/`](../../examples/playcanvas/ammojs/dexterous_hand/)
- [Collision Detection](../samples/collision_detection.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/collision_detection/), [`examples/playcanvas/ammojs/collision_detection/`](../../examples/playcanvas/ammojs/collision_detection/)
- [Cart Pole](../samples/cart_pole.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/cart_pole/), [`examples/playcanvas/ammojs/cart_pole/`](../../examples/playcanvas/ammojs/cart_pole/)
- [glTF Physics Robot Arm](../samples/gltf_physics_robot_arm.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/gltf_physics_robot_arm/), [`examples/playcanvas/ammojs/gltf_physics_robot_arm/`](../../examples/playcanvas/ammojs/gltf_physics_robot_arm/)
- [Robot Lab](../samples/robot_lab.md): [open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/robot_lab/), [`examples/playcanvas/ammojs/robot_lab/`](../../examples/playcanvas/ammojs/robot_lab/)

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
| Parallel Gripper / Pick and Place / Vacuum Gripper / Tower of Hanoi | Physical slider contacts and force/friction failures ran. Parallel Gripper: with 35 N set, the fingers push with 35.1 and 34.9 N (sum of the contact impulses); a 60 N grip lifts the 1 kg object 0.25 m with 1.6 mm of slip; 8 N carry it with a friction of 1.4 and do not lift it with 0.2; a cycle of the Auto Demo takes 21.9 s, with 2.7 mm of slip in the strong lift and 60.5 mm, the hover height, in the weak grip. Pick and Place left the object on the tray within 1.1 mm with 3.0 mm worst in-grip slip; with 2 N per finger, or with 8 N on the 4 kg object, the object slid out of the fingers at the lift and stayed on the Pick tray. Vacuum: the 23.9 N of the suction hold the 1 kg payload against the cup without a joint; it moved 0.1 mm under the cup and was placed within 0.6 mm, and with the vacuum switched off on the way it fell 0.35 m in 0.4 s. The verified three-disk Hanoi mode solved all seven moves in 73.8 s with the ring threaded over real peg collision shapes: the fingers hold each disk by its rim, with at most 1.0 mm of slip in the grip in four solves, and each disk is put down within 2.7 mm of its peg axis. With the weak grip of 1.5 N the first disk is moved, and the second slips out during the lift and falls back onto its peg |
| Delta Robot / Mobile Robot / Quadruped / Humanoid | Closed-chain Delta tracking stayed within 3.38 mm; the mobile course finished in 20.2 s with 0.120 m odometry error; quadruped Crawl/Trot, with and without a guide, and low-friction/low-torque failures completed, and after 142 of 144 pushes of 20 N s it stayed up with capture steps, after 91 without; the humanoid made six physical, contact-gated steps and finished a 1.055 m walk on its guide, and 1.030 m without a guide, where it completed the walk after 135 of 144 pushes of 2 to 4 N s |
| URDF Loader / Conveyor Belt / Fruit Sorting | The built-in URDF models parsed and moved, the SCARA ink/slider paths ran. The belts carry by contact friction: in 2 s a box travelled 754 mm on 756 mm of belt travel, and 8 mm, at the speed it was fed with, on belts without friction. A box crossed to the main belt at 0.405 m/s, the speed of the infeed belt, and reached 0.8 m/s 0.083 s and 18.5 mm of slip after its rear end had left the infeed belt (friction * g gives 0.067 s and 13.3 mm for a box that lies flat; the box first comes down the 2 mm step); it turned 0.07 deg. Belt spacing was 0.987 to 1.009 m (mean 0.998 m) at a 0.5 m pitch, and the boxes stopped 7.9 mm before the station on average. A fruit travelled 275.4 mm on 276.3 mm of belt travel with 0.2 mm of lateral drift, and 0.1 mm on a belt without friction; a perfect sphere took 2/7 of the speed of a belt that starts. The cup, which has no joint, held a fruit at 90% of the acceleration that statics allows and lost it at 110%. The normal fruit stage sorted 17 good fruit into the correct bins with zero wrong or lost fruit, with the platform within 3.6 mm of its command (13.7 mm before); in ten simulated minutes 134 fruit were sorted, none into a wrong bin |
| Renderer / cleanup | Every one of the 16 pages reported an actual WebGPU device and a populated Ammo world. Each focused suite exercised Reset; counts returned to the initial rigid bodies, collisions, joints and render components |
| URDF Loader | The stroke of the SCARA carries about 10 N: an effort of 20 N holds it at its target and 5 N let it sink to its end. The writing of "hello" is the same as before, 5 strokes of 3427 points |
| URDF Loader, damping and friction | A block sinks at the calculated 0.4905, 0.0491 and 0.0049 m/s against 40, 400 and 4000 N s/m. The damped pendulum stays within 0.007 rad of the calculation and the one with friction within 0.009 rad; the free one loses 0.04% per swing. Mimic joints stay within 0.0018 rad of their rule. A cube of 8 cm on an arm of 0.2 m, which the solver finds harder than a rod, creeps at 0.005 rad/s where friction should hold it |
| Physics shapes (WebGL 2) | In the 16 samples with the switch, every collision shape has a wireframe of its size at its place, within 0.001 mm: 5 to 88 shapes for each sample, the floor included. The switch hides all of them. In the Tower of Hanoi the capsule of a peg was 0.06 m shorter than its mesh; it has the height of the mesh now |
| Same picture as Babylon.js | The places of meshes of the same name, at the start and while the sample runs, were compared with the Babylon.js sample. In all 18 samples they are the Babylon.js places with Z negated, not their mirror image, and the cameras of the 14 samples changed for this start at the mirror of the Babylon.js camera. Before, 12 samples were the mirror image, the Mobile Robot had its chassis and caster behind the axle, and the near and far guides of the Conveyor Belt had changed places. The boxes of the Hanoi rings used to be turned about Y the wrong way, up to 90 deg across their radius; they lie along it now. Forward Kinematics, Inverse Kinematics and Payload and Torque turn Euler angles in the order of Babylon.js now, so their panels show the pitch, yaw and roll of the Babylon.js sample |

The thirteen newer samples, each with its full suite (headless Chrome, WebGL 2, no console errors):

| Sample | Tests | Result |
|:--|:--|:--|
| SCARA Robot | 15 | PTP and LIN palletising placed the parts within 0.19 mm with 0.002 mm of slip on the cup; ten simulated minutes, 107 placements, no failure |
| Cartesian Robot | 16 | The gasket was drawn within 0.07 mm of its contour; with feed-forward the circle test lags 0.03 mm; ten simulated minutes, 15 loops, no alarm |
| Stewart Platform | 16 | The ride stays within 0.10 mm; the ball is led round its circle within 9.3 mm; a free ball on 8 degrees rolls with 0.972 m/s^2 for 0.975 of a rolling sphere; ten simulated minutes, no failure |
| LiDAR Sensor | 22 | Beams within 0.003 mm of the walls and 0.11 mm of the pillar; the normal lap took 47.6 s, with the odometry 338 mm off and the map 76 mm off on average; with low friction and scan matching the odometry was 5.7 m off and the corrected pose 33 mm at most |
| Dual Arm Robot | 24 | The handover slipped 2.2 mm and the shared carry 2.8 mm; giving way cuts the slip of the pull from 14.0 to 2.7 mm and that behind an arm that is 0.3 s late from 42.1 to 27.5 mm, and 20 N on a spring of 200 N/m move the hands by 100.0 mm; one arm alone, a weak grip and the late arm fail as they should |
| RRT Motion Planning | 17 | 1500 poses for each scene: the model is never less careful than Ammo; the three planned runs end 3 to 5 mm from the goal without a touch |
| Impedance Control | 20 | A free pendulum swings with 1.2865 s for 1.2862 s; the plate is pressed with 14.57 N by a soft spring and 82.31 N by a stiff one |
| Peg-in-Hole | 19 | From 6 mm off the peg goes in with 9.95 N at most; the search finds the hole 0.26 mm off; 20 more tries all went in, with 11.1 N at most |
| Dexterous Hand | 12 | The first five stages run; the whole turn ends with "The hand has lost what it held" at the first change of grasp, and the test reports it |
| Collision Detection | 14 | No false alarm in free motion (16% of a threshold at most); the pushes are found as 40.11 N and 30.00 N; the post is found 1.04 ms after the touch, and Stop, Retract and Float keep it to 18.9 N at most; the hand pad is named "forearm (J3)" (see above) |
| Cart Pole | 15 | The free swing has the period of the equations within 1.4e-6 and keeps its amplitude; balance within 0.0044 degrees RMS; the swing-up is caught after 3.18 s; the pole falls at a delay of 80 ms, 0.89 s after the push |
| glTF Physics Robot Arm | 10 | Mass and inertia within 1.1e-5% of the file; the arm swings past a step of J1 by 3.9% (model 3.8%) and 4.2% (model 3.5%, see above); J2 sags 0.816 degrees for 0.816; the fingers stop 11.5 mm in and press 2.81 N; bounces of 81.2%, 36.1% and 9.0% for 81%, 36% and 9%; the Auto Demo loop takes 71.3 s; the tests take 39 s |
| Robot Lab | 13 | Solo12 stands at 226.3 mm with joint errors at most 0.01 degrees; on the patrol the feet stay 0.7 mm from their targets, and the body moves up and down at 29 mm/s RMS (Havok 58); the held cube stays within 0.92 mm of the cup; the pyramid is built in 42.5 s, as on Havok; a ball bounces to 174 mm; four resets leave the same objects; in 600 simulated seconds 9 pyramids, 17 missed picks, 16 cubes put back, no sweep and no fall; the tests take 34 s |

In real time, in headless Chrome on the GPU at 60 frames a second, the Auto
Demo of Collision Detection did its 6 stages in 78.6 s for 78.2 s of
simulated time, and that of Cart Pole in 83.2 s for 82.9 s, without a
failure or a console error. With SwiftShader, which draws 6 to 9 frames a
second, the loop drops the time beyond 0.1 s of each frame and falls behind
by that much.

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
(await import('../../../../tests/playcanvas-ammojs/scara_robot.js')).runScaraRobotTests();
(await import('../../../../tests/playcanvas-ammojs/cartesian_robot.js')).runCartesianRobotTests();
(await import('../../../../tests/playcanvas-ammojs/stewart_platform.js')).runStewartPlatformTests();
(await import('../../../../tests/playcanvas-ammojs/lidar_sensor.js')).runLidarSensorTests();
(await import('../../../../tests/playcanvas-ammojs/dual_arm_robot.js')).runDualArmRobotTests();
(await import('../../../../tests/playcanvas-ammojs/rrt_motion_planning.js')).runRrtMotionPlanningTests();
(await import('../../../../tests/playcanvas-ammojs/impedance_control.js')).runImpedanceControlTests();
(await import('../../../../tests/playcanvas-ammojs/peg_in_hole.js')).runPegInHoleTests();
(await import('../../../../tests/playcanvas-ammojs/dexterous_hand.js')).runDexterousHandTests();
(await import('../../../../tests/playcanvas-ammojs/collision_detection.js')).runCollisionDetectionTests();
(await import('../../../../tests/playcanvas-ammojs/cart_pole.js')).runCartPoleTests();
(await import('../../../../tests/playcanvas-ammojs/gltf_physics_robot_arm.js')).runGltfPhysicsRobotArmTests();
(await import('../../../../tests/playcanvas-ammojs/robot_lab.js')).runRobotLabTests();
```

[Back to the overview](../../README.md)
