# glTF Physics Robot Arm

[<img src="../../assets/screenshot/gltf_physics_robot_arm.jpg" width="480" alt="glTF Physics Robot Arm">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/gltf_physics_robot_arm/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/gltf_physics_robot_arm/) | [`examples/babylonjs/havok/gltf_physics_robot_arm/`](../../examples/babylonjs/havok/gltf_physics_robot_arm/) | [`tests/gltf_physics_robot_arm.js`](../../tests/gltf_physics_robot_arm.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/gltf_physics_robot_arm/) | [`examples/threejs/physx/gltf_physics_robot_arm/`](../../examples/threejs/physx/gltf_physics_robot_arm/) | [`tests/threejs-physx/gltf_physics_robot_arm.js`](../../tests/threejs-physx/gltf_physics_robot_arm.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/gltf_physics_robot_arm/) | [`examples/playcanvas/ammojs/gltf_physics_robot_arm/`](../../examples/playcanvas/ammojs/gltf_physics_robot_arm/) | [`tests/playcanvas-ammojs/gltf_physics_robot_arm.js`](../../tests/playcanvas-ammojs/gltf_physics_robot_arm.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/gltf_physics_robot_arm/) | [`examples/rhodonite/rapier/gltf_physics_robot_arm/`](../../examples/rhodonite/rapier/gltf_physics_robot_arm/) | [`tests/rhodonite-rapier/gltf_physics_robot_arm.js`](../../tests/rhodonite-rapier/gltf_physics_robot_arm.js) |

Everything that moves in this sample comes from one glTF file,
[`assets/models/gltf/robot_arm.gltf`](../../assets/models/gltf/robot_arm.gltf).
Its nodes and meshes are an ordinary glTF scene: a robot arm with two
fingers, a hexagonal block, a tray, a plate and four balls. Its physics is in
two extensions of the Khronos glTF physics work: `KHR_physics_rigid_bodies`
gives the bodies, colliders, joints, drives, materials, filters and a trigger,
and `KHR_implicit_shapes` gives boxes, spheres, capsules and cylinders. The
page reads the file, builds the bodies, shapes and joints in Havok, and then
checks each of them against the numbers in the file.

- **The file.** [`build_robot_arm.js`](../../assets/models/gltf/build_robot_arm.js),
  next to it, writes the file and its buffer (36 nodes, 14 meshes); run it
  with Node.js. All stacks load the same file. A viewer without the
  extensions shows the scene as it stands.
- **The reader.** Babylon.js does not read the two extensions yet, so
  `gltf_physics.js` reads the file itself: the node tree and its
  transforms, the meshes, the shapes, and the physics of every node. It
  reports a mistake with its place in the file (`/nodes/2/extensions/...`).
  A file with errors is not built; warnings are listed on the page. It does
  not depend on Babylon.js or Havok.
- **Frames.** glTF is right-handed with Y up, and so is the scene
  (`useRightHandedSystem`). The numbers of the file are used as they are,
  with nothing mirrored.
- **Bodies.** A node with a `motion` is a rigid body, and so are the nodes
  under it, up to the next `motion`. Its colliders become one Havok shape: a
  container when there are several. A collider without a body is static, and
  is a static body of its own. A mass or inertia that the file leaves out
  comes from Havok, at a density of 1000 kg/m^3.
- **The arm.** A turret of 1.5 kg turns on a pedestal (J1, about Y); an
  upper arm of 0.30 m (a capsule, 0.9 kg), a forearm of 0.28 m (0.6 kg) and a
  hand (0.3 kg) turn about horizontal axes (J2 shoulder, J3 elbow, J4 wrist).
  Two fingers of 30 g slide 30 mm toward each other. Each joint is a
  `physicsJoint` with limits on the axes of two frames, and a drive.
- **Drives.** A drive pulls its joint to a target with
  `stiffness * (positionTarget - position) + damping * (velocityTarget - velocity)`,
  cut at its `maxForce`. In `acceleration` mode that is multiplied by the
  effective mass of the axis. The four arm joints use `force` mode (60, 400,
  200 and 8 N m/rad, a damping ratio of about 0.7); the fingers use
  `acceleration` mode (40000 1/s^2 and 280 1/s, 4 N at most).
- **The program** moves the targets. `arm_kinematics.js` has the forward
  and inverse kinematics of the arm, from the frames in the file; the
  inverse kinematics keeps the hand pointing down. Gravity compensation adds
  `gravity torque / stiffness` to the targets of J2 to J4, from the mass
  properties of the file. `arm_programs.js`, `arm_kinematics.js`,
  `gltf_joint_space.js` and `task_state_machine.js` do not depend on
  Babylon.js or Havok. Physics and the drives step at **960 Hz**.
- **Materials, filters and the trigger.** The fingers have rubber pads
  (friction 1.0 on plastic 0.6, so 0.8). The plate has a restitution of 1.0,
  and the balls 0.9, 0.6 and 0.3, with `restitutionCombine: "minimum"`. A
  white ball has a collision filter that does not collide with the plate. A
  box in the tray is a trigger whose filter sees parts (the block) and not
  the arm.

| glTF content | Support |
|:--|:--|
| `motion` | `mass`, `centerOfMass`, `inertiaDiagonal`, `inertiaOrientation`, `gravityFactor`; `linearVelocity` and `angularVelocity` in the space of the node. `isKinematic` is a body that Havok moves only by its velocity (animated), and so is a mass of 0 (infinite); a moment of inertia of 0 is 1e12. What is left out comes from the shapes |
| `collider` | A shape of `KHR_implicit_shapes`, or a `mesh`: its triangles, or their convex hull with `convexHull`. `physicsMaterial` and `collisionFilter` |
| Implicit shapes | `box`, `sphere`, `capsule`, `cylinder`, `plane`. Boxes and cylinders are convex hulls (see below). A capsule with two radii is the convex hull of points around its ends. A `plane` is a box 0.1 m thick under it, 200 m wide without `sizeX` and `sizeZ` |
| `physicsMaterials` | `staticFriction`, `dynamicFriction`, `restitution`, `frictionCombine`, `restitutionCombine`, as Havok materials |
| `collisionFilters` | One bit per system and one for colliders without a filter; Havok's membership and collide masks. The reader compares every pair of filters with the rule of the specification and warns where the masks differ (none in this file) |
| `trigger` | A `geometry`, or `nodes` (a trigger made of other colliders); Havok's trigger events, with the filter of the trigger |
| `joint` | `connectedNode`, `enableCollision`. A limit on one axis is a range of Havok's 6DoF constraint, with `stiffness` and `damping` for a soft limit. A limit on three linear axes is a distance; other limits on two or three axes are a range on each axis (a box, not a cylinder or cone), with a warning |
| `drives` | `linear` and `angular`, `force` and `acceleration` mode, `positionTarget`, `velocityTarget`, `stiffness`, `damping`, `maxForce`; worked out by the page in every step |
| Animations, skins, morph targets | Ignored, with a warning. Another extension in `extensionsRequired` is an error |

Auto Demo runs six stages in about 71 s and starts again:

| Stage | What happens | Result |
|:--|:--|:--|
| 1. Load | The drives hold the pose of the file, then every joint follows its drive | 11 bodies, 18 colliders, a trigger and 6 joints. The mass and inertia in Havok are those of the file within 6.2e-6%. The block has no mass in the file: Havok gives 87.58 g, and 1000 kg/m^3 times the volume of its mesh is 87.69 g. A ball with a mass and no inertia gets 2/5 m r^2 = 1.800e-5 kg m^2 |
| 2. Drives | The target of J1 jumps by 0.2 rad, later by 1.2 rad | The arm swings past by 1.4% at 0.123 s, and 1.6% at 0.142 s; one body with the inertia of the arm about J1 (0.0437 kg m^2) and the drive of the file swings past by 3.8% at 0.121 s and 3.5% at 0.139 s (see below). The response is within 0.08 and 0.27 degrees RMS of that model. On the big step the drive is at its maxForce for 0.036 s (model 0.034 s) |
| 3. Gravity | The arm reaches straight out, first without gravity compensation | J2 sags 0.789 degrees and J3 0.467 degrees; gravity torque / stiffness is 0.816 and 0.443 degrees. The grasp point is 10.5 mm low. With the compensation, J2 and J3 are within 0.03 degrees of their targets, and the grasp point 0.2 mm |
| 4. Limits | The elbow is driven to 2.4 rad, past its limit of 2.0 rad; the wrist to 2.3 rad, past its soft limit of 1.7 rad | The elbow stops at 2.0001 rad with its drive at 25 N m (its maxForce). The wrist stops at 2.033 rad, where the drive spring of 8 N m/rad and the limit spring of 6 N m/rad balance at 2.043 rad |
| 5. Pick and place | The arm picks up the block and puts it into the tray | The fingers stop at the block, 11.5 mm in, as the file says. Their targets are 3.5 mm inside the block: they press 2.81 N, the effective mass of 20.1 g times 40000 1/s^2 times 3.5 mm. The block moves 0.01 mm in the hand while it is carried, and rests 0.1 mm from the middle of the tray. The trigger reports the block, and no finger |
| 6. Materials and filters | Three balls fall 0.40 m onto the plate; the white ball falls through it | Bounces of 81.7%, 36.5% and 9.2% of the drop; e^2 = 81%, 36% and 9%. The white ball lies on the floor |

With Auto Demo off, four sliders set the targets of J1 to J4, a box closes
the fingers (to the end of their travel, at their maxForce), another turns
gravity compensation on, and **Run Program** runs the chosen scenario. The
panel lists the counts of the file and its warnings, and shows the physics
of any node as the file has it.

Things to know:

- **The drives are the page's, not Havok's motors.** The page works out the
  force of every drive from the state before each step, and gives it to
  the two bodies as impulses, along or about the axis of the drive. So both
  modes of the specification work in the same way, and the force of every
  drive is known for the checks. The effective mass of `acceleration` mode
  is that of the two bodies of the joint alone, `1 / (J M^-1 J^T)`.
- **The world has the weak gravity of the Impedance Control sample.** Havok
  slows bodies in joints that move slowly, and an arm that holds still on
  its drives is such a body. The world has 9.81e-6 m/s^2, and every body
  takes gravity a million times over, times its `gravityFactor`. See
  [Impedance Control](impedance_control.md).
- **Havok takes energy out of a chain of joints in every step.** The arm
  swings past a step of J1 by 1.4% where one body would swing past by 3.8%.
  The same drive on one body in Havok swings past as the model says
  (3.84% against 3.83%), and so does a chain of two bodies. A chain of six
  bodies like the arm, locked together, swings past by 1.18% (model 3.74%);
  the loss comes with the hand at the end of the forearm. It shrinks with the
  step: 0.29% at 240 steps a second, 1.18% at 960 and 3.31% at 3840. The
  drives of J2 to J4 and the fingers have nothing to do with it. The check
  of stage 2 therefore asks for a swing past the target that is no larger
  than the model's, at the time of the model.
- **A joint to the world is a joint to the static collider it hangs from.**
  The frame of J1 is a node under the pedestal, which has no `motion`. The
  joint is made with the static body of the pedestal, so that
  `enableCollision: false` keeps the turret from touching it. With a joint
  to a separate anchor, the turret rubbed on the pedestal and stopped at
  0.194 rad of a step of 0.2 rad, with 0.42 N m of its drive left.
- **Both fingers at their maxForce would let the block slide.** With equal
  forces on both sides, nothing holds the fingers and the block in the
  middle. When the base turned with the block, the two fingers and the block
  slid 11.5 mm to one side, until one finger was fully open. The targets of
  a grasp therefore lie 3.5 mm inside the block, so that each finger presses
  with less than its maxForce and the two springs centre it.
- **Havok stops a ball in the step of its impact.** The step after the
  impact gives it the speed of the bounce. The bounce itself is what the
  restitution says: a ball dropped on its own in Havok bounces to within
  1.5% of its drop of e^2, for e from 1.0 down to 0.3.
- **Boxes and cylinders are convex hulls**, as in every Babylon.js + Havok
  sample: Havok rounds the edges of its own box and cylinder shapes, and the
  physics viewer draws only their core, 15 mm smaller on every side for a
  box. See [Robot Arm (3 DOF)](robot_arm.md).
- **A body takes the filter of its first collider.** Havok uses the filter
  of the outer shape of a container, not of its children. The reader names
  a body whose colliders have different filters.
- The block of the file has no mass: Havok gives it that of its convex hull,
  0.1% less than that of its mesh.
- The green dot is where the program wants the grasp point, and the box in
  the tray, green while a part is inside, is the trigger. Neither is a body.
  The moving bodies cast shadows; everything takes them.

**Pause** freezes physics and the program, **Step** advances one 1/960 s
tick, and **Reset** restores the initial state and the sliders.

```text
examples/
  babylonjs/
    havok/
      gltf_physics_robot_arm/
        index.html
        index.js
        gltf_physics.js
        gltf_joint_space.js
        arm_kinematics.js
        arm_programs.js
        task_state_machine.js
assets/
  models/
    gltf/
      build_robot_arm.js
      robot_arm.gltf
      robot_arm.bin
```

## On the other stacks

The three other stacks read the same file with the same reader, and run the
same programs and tests; what their engines do differently is in their notes,
with the numbers.

- **They keep the energy of the chain, and have real gravity.** J2 sags
  0.816 degrees on all three, as gravity torque / stiffness says, and the
  wrist rests at 2.043 rad, where the two springs balance. The arm swings
  past the step of 0.2 rad by 4.0% (PhysX), 3.9% (Ammo.js) and 4.19%
  (Rapier), against 3.8% for one body, at the time of the model. On the step
  of 1.2 rad it swings past by 4.4%, 4.2% and 4.5% (model 3.5%): J2 and J3
  give way to the centrifugal load, the arm reaches out, and its inertia
  about J1 grows. Their tests no longer ask for a swing past no larger than
  the model's: PhysX takes 1 point either way, Ammo.js up to 0.3 points more
  on the small step and 1 point more on the big one, and Rapier 0.3 and 1
  point either way. They keep 960 Hz.
- **No engine combines materials as the specification does by itself.**
  PhysX and Rapier have the four combine modes, but between two different
  modes they take the higher of maximum, multiply, minimum and average, in
  that order; the specification puts average first. Every pair of colliders
  in this file has the same modes on both sides, so the pages check each pair
  and find no difference; Rapier would differ on minimum against average.
  Bullet has no combine modes: the Ammo.js page writes the friction and
  restitution of the specification into each contact from a contact
  callback. Bullet and Rapier have one friction coefficient, so the pads
  hold with the static friction (Ammo.js) or the dynamic one (Rapier).
- **Filters.** The filter shader of PhysX lets two shapes collide when either
  accepts the other, so the page gives each filter a bit of its own and the
  bits of the filters it collides with by the rule of the specification.
  Ammo.js and Rapier have 16-bit groups and masks. The trigger reports the
  block and no finger on all three.
- **Rapier takes the drives as forces.** Rapier solves a step in four
  substeps, and an impulse acts in the first one only: the arm lost energy,
  and the block slid out of the hand. As a force that lasts the step, a
  drive acts in every substep.
- **Joints.** PhysX makes the joints D6 joints, and the soft limit of the
  wrist is a limit spring of PhysX. Rapier's limits are hard, and the build
  of Ammo.js has no `btGeneric6DofSpring2Constraint` (its joints are
  `btGeneric6DofSpringConstraint`, whose angles run the other way), so on
  both the soft limit is the page's own spring, worked out like the drives.
- **Ammo.js** needs polyhedral contact clipping on boxes and hulls; with one
  contact point the fingers stopped 0.3 mm short of the block.
- **Most Havok quirks are not there.** A ball gets the speed of its bounce
  in the step of its impact. Joined to the world instead of the pedestal,
  the turret rubs on the pedestal in Ammo.js as in Havok, but not in PhysX
  or Rapier; all three join it to the pedestal, as this page does. The
  grasp targets 3.5 mm inside the block are still needed: with both fingers
  at their maxForce, the block slid 8.35 mm in PhysX, and ended 7.5 mm off
  the middle of the tray in Rapier.
- The block moves 0.002 mm (PhysX), 0.29 mm (Ammo.js) and 0.48 mm (Rapier)
  in the hand while it is carried, and bounces are 81.7 / 36.7 / 9.6%,
  81.2 / 36.1 / 9.0% and 80.3 / 35.7 / 8.9% of the drop. On a GPU the Auto
  Demo keeps up with the clock: 69.6 s, 68.7 s and 69.4 s for 68.4 to 68.7 s
  of simulated time.

## Validation

Validation of the Babylon.js + Havok sample on Windows / headless Chrome (WebGL 2, SwiftShader); the other
stacks are validated in their notes:

| Test | Result |
|:--|:--|
| File of the sample | No error and no warning: 11 bodies, 18 colliders, a trigger and 6 joints. Every pair of collision filters collides with the bit masks as the rule of the specification says. J1 is joined to the pedestal; the trigger sees parts and not the arm |
| Errors and warnings | A shape, a physics material and a connected node that do not exist, and a filter with both lists, are errors at their places in the file. A collider scaled to zero and joint frames 10 mm apart are warnings |
| Materials and filters | Combine modes by their order: average 0.4; average before minimum 0.4; maximum before multiply 0.6; multiply 0.3. A collider without a filter collides with a filter that does not list it out |
| Small file in Havok | A box on a node turned by 90 degrees starts with the velocities of the file turned with it, and comes to rest at 0.0500 m on a plane without a size. A kinematic body goes 0.40 m in 2 s at its velocity. A cylinder with two radii stands at 0.1000 m. The page names the plane and the capsule with two radii |
| Stages | All six programs end well. The arm swings past the step of J1 by 1.39% (model 3.84%) at the time of the model. The block moves 0.005 mm in the hand. Bounces of 81.7%, 36.5% and 9.2% of the drop |
| Manual control | J1 goes to 30.0000 degrees; the fingers close at their maxForce of 4 N to 30.0 mm |
| Pause and step | Two steps are two ticks of physics and the program |
| 30 / 60 / 144 FPS | The same state after 3840 ticks (no difference) |
| Auto Demo loop | Six stages DONE in 71.3 s |
| Physics shapes and reset | All 16 bodies are drawn, at 96.5% of their size or more. Twelve resets leave nothing behind (meshes, materials, nodes, bodies and Havok objects), and Reset restores the controls |

The tests take 11 s.

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/gltf_physics_robot_arm/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/gltf_physics_robot_arm/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/gltf_physics_robot_arm/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/gltf_physics_robot_arm/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/gltf_physics_robot_arm.js')).runGltfPhysicsRobotArmTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/gltf_physics_robot_arm.js')).runGltfPhysicsRobotArmTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/gltf_physics_robot_arm.js')).runGltfPhysicsRobotArmTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/gltf_physics_robot_arm.js')).runGltfPhysicsRobotArmTests();
```

[Back to the list of samples](../../README.md#samples)
