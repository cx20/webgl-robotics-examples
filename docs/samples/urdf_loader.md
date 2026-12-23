# URDF Loader

[<img src="../../assets/screenshot/urdf_loader.jpg" width="480" alt="URDF Loader">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/urdf_loader/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/urdf_loader/) | [`examples/babylonjs/havok/urdf_loader/`](../../examples/babylonjs/havok/urdf_loader/) | [`tests/urdf_loader.js`](../../tests/urdf_loader.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/urdf_loader/) | [`examples/threejs/physx/urdf_loader/`](../../examples/threejs/physx/urdf_loader/) | [`tests/threejs-physx/urdf_loader.js`](../../tests/threejs-physx/urdf_loader.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/urdf_loader/) | [`examples/playcanvas/ammojs/urdf_loader/`](../../examples/playcanvas/ammojs/urdf_loader/) | [`tests/playcanvas-ammojs/urdf_loader.js`](../../tests/playcanvas-ammojs/urdf_loader.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/urdf_loader/) | [`examples/rhodonite/rapier/urdf_loader/`](../../examples/rhodonite/rapier/urdf_loader/) | [`tests/rhodonite-rapier/urdf_loader.js`](../../tests/rhodonite-rapier/urdf_loader.js) |

A robot description in URDF text becomes a robot in Havok: links become rigid
bodies, and joints become constraints with motors. The page holds five models
that were written for this repository, and an editor for other texts.

- **Models.** `arm_6dof.urdf` is the six-axis arm of the arm samples.
  `scara.urdf` is a SCARA arm with a pen, whose prismatic joint lifts and lowers
  the pen. `cart.urdf` has a root link that is free to move and continuous
  joints for its wheels. `gripper.urdf` is a two-finger gripper in which one
  joint is driven and four follow it. `pendulums.urdf` holds three equal
  pendulums that differ in the damping and friction of their joints only. Auto
  Demo shows them in turn. All stacks load the same files, in [`assets/models/urdf/`](../../assets/models/urdf/).
- **Writing.** In Auto Demo the SCARA arm writes "hello" on a sheet of paper.
  Every letter is a pen stroke. The pen tip follows the strokes at 0.12 m/s and
  stops where a stroke turns sharply; the inverse kinematics of the two arm
  joints turns its path into joint commands, and the tool rotation keeps the
  direction of the tool plate. The text reads upright from in front of the
  robot, so the robot writes it upside down.
- **Ink.** A link called `pen_tip` draws on a link called `paper` while its tip
  is on the paper. That is a rule of this sample, not of URDF. It also holds
  with the sliders: lower the pen with the `stroke` joint and move a joint.
- **Editing.** With Auto Demo off, the text under the view can be edited or
  replaced by a file, and **Load** builds it. A text with mistakes is not
  loaded: every mistake is listed with its line, and the robot in the scene
  stays. An edited text is kept when another model is chosen, and across Reset.
  The editor shows the text in XML syntax colours: it is a textarea with
  transparent text on top of a coloured copy of that text.
- **Frames.** URDF frames are right-handed with Z up; the Babylon.js scene is
  left-handed with Y up. The loader swaps Y and Z. That is a mirror image, so
  every rotation reverses its sense: the vector part of a quaternion is swapped
  and negated, and a revolute joint turns about the negated axis.
- **Bodies.** Links that are joined by fixed joints become one rigid body with
  their combined mass, centre of mass and inertia. An inertia tensor may have
  off-diagonal terms. The loader finds its principal axes, because Havok takes
  the principal moments, for a mass of 1, and the rotation of their axes.
- **Root link.** A robot whose root link is called `world`, or has no mass, is
  fixed to the scene. Any other robot stands free on the floor, on its lowest
  collision shape. **Fix Root Link to the World** fixes such a robot as well.
- **Joints.** A revolute or prismatic joint follows a position target inside
  its range, at no more than the `velocity` of its `<limit>`, with a motor of
  at most its `effort`. A continuous joint follows a speed target. A joint
  without effort has no motor and moves freely inside its range.
- **Coupled joints.** A joint with `<mimic>` has no slider. Its own motor, with
  its own `effort` and `velocity`, moves it to `multiplier` x position of the
  other joint + `offset`. The position is the measured one, so it also follows a
  joint that a load holds back, or one without a motor. Joints can follow each
  other in a chain, and a sliding joint can follow a turning one, as the bar on
  top of the gripper does.
- **Damping and friction.** `<dynamics>` holds a joint back with the torque
  `damping` x speed + `friction` (a force for a prismatic joint). Up to
  `friction`, it also holds a joint that stands. The motor of the joint has to
  work against it with its `effort`. The engine applies it as a second motor in
  the same place with the target speed 0; `urdf_dynamics.js` calculates its
  torque limit before every step.
- **Check.** The frame axes in the view are calculated from the URDF and the
  measured joint positions alone. The panel shows the largest difference
  between them and the bodies that Havok moves.
- `urdf_parser.js`, `urdf_kinematics.js`, `urdf_bodies.js`, `urdf_dynamics.js`,
  `scara_writing.js` and `xml_highlight.js` do not depend on Babylon.js or Havok.

| URDF content | Support |
|:--|:--|
| `<inertial>` | Mass, origin and the full inertia tensor |
| `<visual>`, `<collision>` | Any number per link, each with its origin. Shapes: `<box>`, `<cylinder>`, `<sphere>`. A `<mesh>` is an error |
| `<material>` | `<color rgba>`, by name or inside the visual. Textures are ignored |
| Joint types | `fixed`, `revolute`, `continuous`, `prismatic`. `floating` and `planar` are errors |
| `<origin>`, `<axis>` | `xyz` and `rpy`; an axis in any direction |
| `<limit>` | `lower`, `upper`, `effort`, `velocity`. A range beyond +/-180 deg is kept by the joint controller only, with a warning |
| `<gazebo reference="link">` | `<mu1>` is the contact friction of the link, as in Gazebo. It is 0.8 without it |
| `<mimic>` | `joint`, `multiplier`, `offset`. An unknown or fixed joint, or joints that follow each other in a loop, are errors. A rule beyond the range or velocity of the joint is a warning; so is a joint without effort, which does not follow |
| `<dynamics>` | `damping` and `friction`. A negative value is an error |
| `<transmission>`, other elements | Ignored, with a warning |
| Xacro | Not evaluated. A `${...}` expression is an error |

Things to know:

- The links of a robot do not collide with each other, as in Gazebo by default.
  They collide with the floor.
- The joints of Havok yield a little under load. During Auto Demo, the frames
  and the bodies differ by up to about 11 mm at the tool of the 3.7 m arm, 3 mm
  on the SCARA arm and 0.3 mm on the cart. The Forward Kinematics sample shows
  the same property with the same arm.
- The paper does not stop the pen. Pen, table and paper are links of one robot,
  and those do not collide. The SCARA arm droops by 1 to 3 mm at the pen, so the
  tip dips that far into the paper while it draws.
- A joint without `<dynamics>` has no damping. If its load exceeds its effort, it
  swings and hardly comes to rest.
- A mimic joint is a servo and not a gear. A load on it does not reach the joint
  that it follows, and it stays behind when its own effort is too small.
- The four engines differ in what they take from a swing without damping. In one
  swing the free pendulum loses 1.3% of its amplitude in Havok, 0.04% in Ammo
  and Rapier, and less than 0.001% in PhysX.
- Havok slows down every slow body in a joint, in proportion to the gravity of
  its world. While a robot is fixed to the world, the page therefore gives the
  world a millionth of gravity and every link a gravity factor of a million, so
  the links keep their weight. A free robot keeps the normal world, because its
  wheels would creep otherwise.
- The torque limit of the resistance needs an estimate of the inertia behind the
  joint. It is made from the two bodies of the joint alone.
- A chain in which a light link carries a heavy one is hard for Havok. In an
  earlier version of the gripper, with fingers of 0.6 kg on knuckles of 0.15 kg,
  the fingers shook, also with four independent motors.

Auto Demo shows the five models in 93 s. With Auto Demo off, every joint that has
a motor and does not follow another one has a slider. **Pause** freezes physics, **Step** advances one 1/240 s tick, and
**Reset** restores the initial state.

```text
examples/
  babylonjs/
    havok/
      urdf_loader/
        index.html
        index.js
        urdf_parser.js
        urdf_kinematics.js
        urdf_bodies.js
        urdf_dynamics.js
        scara_writing.js
        xml_highlight.js
assets/
  models/
    urdf/
      arm_6dof.urdf
      scara.urdf
      cart.urdf
      gripper.urdf
      pendulums.urdf
```

## Validation

| Check | Result |
|:--|:--|
| Parser, built-in models | The five models are read without errors or warnings |
| Parser, wrong texts | 36 kinds of mistake, from XML that is not well-formed to a joint loop, are each reported with a message and a line. Several mistakes in one text are all reported. Seven kinds of content that is ignored or cannot be followed raise warnings |
| Kinematics | Roll, pitch and yaw, and the link poses of the arm and the SCARA arm, match hand calculations. The frame conversion gives the same result before and after a rotation |
| Rigid bodies | The 10 links of the arm form 7 bodies. Mass, centre of mass and inertia of the wrist with the tool flange match a hand calculation |
| Mass properties in Havok | For all 21 moving bodies, the inertia from the URDF equals the inertia that Havok calculates itself from box, cylinder and sphere shapes of the collision geometry, within 0.0003%. From the convex hulls of the sample it calculates up to 5.1% less, because the hull of a cylinder is a prism with 16 sides |
| Shape placement | 26 rays hit the collision shapes within 0.2 mm of the hand-calculated surfaces. The visual meshes fill the calculated bounds |
| Sense of rotation and sliding | 12 cases: yaw, pitch, roll, negative and oblique axes, joint frames turned by rpy, slides in four directions. Each link reaches the hand-calculated position within 0.03 mm |
| Joint ranges | The command stops at both limits. Havok stops a joint without a motor at the upper limit for an axis of +Y and at the lower limit for -Y. A range of +/-270 deg is kept by the controller |
| Effort and velocity | 6 N m hold a load of 2.94 N m; 2 N m let it sag to 47.2 deg (calculated 47.2 deg). 30 N hold a block of 19.6 N; 15 N drop it. A joint moves at its velocity limit within 1% |
| Damping and friction | A block of 19.6 N on a slide stays with a friction of 20 N and falls 1.16 m in 1 s with 15 N (calculated 1.16 m). With a damping of 40, 400 and 4000 N s/m it sinks at 0.4905, 0.0491 and 0.0049 m/s, as calculated. A motor of 1 N m turns an arm at 0.5 rad/s against 2 N m s/rad, at 1 rad/s against 0.5 N m s/rad and 0.5 N m, and not at all against 1.1 N m |
| Pendulums | The damped pendulum stays within 0.010 rad of a calculation with a 20 times smaller step, and the one with friction within 0.05 rad, over 14 s. Friction takes about the same angle from every swing (0.10 to 0.12 rad), and that pendulum stops 0.04 rad beside the lowest point, where friction holds it |
| Mimic joints | While the slider opens the gripper, every joint stays within 0.001 rad and 0.1 mm of its rule. With a source too weak for its target, the others follow its real position. A wheel follows a falling pendulum without a motor within 0.03 rad, and another wheel through 9.3 turns. A mimic joint stops at its own limit |
| Cart | It rests on the floor. With 4 rad/s on both wheels it rolls 1.76 m in 5 s (calculated 1.78 m). With a faster right wheel it turns left at 94% of the calculated yaw rate. With the root link fixed it does not move |
| Collisions | Links pass through each other. The floor stops a link within 1 mm. A link without a collision shape still moves |
| Editing | Load builds an edited text. A text with two mistakes lists both with their lines and leaves the robot and all object counts unchanged. A click on an error selects its line. Names from the text are shown as text, not as HTML. The edited text survives a model change and Reset |
| Syntax colours | Tags, attributes, values, comments and punctuation have five different colours, with a contrast of at least 5:1 on the editor background. A text that is not well-formed is coloured as well. The coloured copy has the same text, font and scroll position as the editor, and text from the editor is not inserted as HTML |
| Writing, planned | "hello" is five pen strokes. The inverse kinematics agrees with the URDF kinematics. The planned motion stays inside every joint range, uses at most 46% of a joint speed limit and draws at 0.12 m/s |
| Writing, in Havok | The ink has five lines. It lies within 1.3 mm of the planned strokes, and every planned stroke has ink within 1.3 mm. The pen tip is 1.0 to 2.6 mm below the paper surface while it draws and at least 22 mm above it while it travels. The texture shows ink on a line and none 20 mm beside it |
| Drawing by hand | With the sliders, a turn of the shoulder by 30 deg with the pen down draws an arc of 29.9 deg at a radius of 0.597 m (calculated 0.5975 m). The lifted pen draws nothing |
| Model changes | After 40 changes, the counts of meshes, materials, textures, nodes, bodies, Havok shapes and Havok constraints are the same as after the first five |
| Auto Demo loop | Five models in 93 s. Frames and bodies differ by at most 9.9 mm and 0.39 deg on the arm, 2.9 mm on the SCARA arm, 0.4 mm on the cart and 0.04 mm on the gripper. Joints stay within 0.22 deg of their commands on the arm and within 0.33 deg and 0.7 mm on the SCARA arm |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Pause / Step / Resume | Paused physics did not advance; Step advanced one tick |
| Ten simulated minutes | 31 model changes, and "hello" written six times; frames and bodies differ by at most 11.3 mm on the arm; no object was left behind |
| Reset | 20 repeats restored the same object counts and the default settings |
| Real-time run | One loop of 93 s with the render loop, without console errors. Frames and bodies differ by at most 10.6 mm on the arm, 2.9 mm on the SCARA arm, 0.4 mm on the cart and 0.04 mm on the gripper |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/urdf_loader/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/urdf_loader/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/urdf_loader/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/urdf_loader/`

The checks of `<dynamics>` and `<mimic>` are the same for all four stacks, in
[`tests/urdf_loader_joints.js`](../../tests/urdf_loader_joints.js).

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/urdf_loader.js')).runUrdfLoaderTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/urdf_loader.js')).runUrdfLoaderTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/urdf_loader.js')).runUrdfLoaderTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/urdf_loader.js')).runUrdfLoaderTests();
```

[Back to the list of samples](../../README.md#samples)
