# Robot Arm (3 DOF)

[<img src="../../assets/screenshot/robot_arm.jpg" width="480" alt="Robot Arm (3 DOF)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_arm/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_arm/) | [`examples/babylonjs/havok/robot_arm/`](../../examples/babylonjs/havok/robot_arm/) | [`tests/robot_arm.js`](../../tests/robot_arm.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/robot_arm/) | [`examples/threejs/physx/robot_arm/`](../../examples/threejs/physx/robot_arm/) | [`tests/threejs-physx/robot_arm.js`](../../tests/threejs-physx/robot_arm.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/robot_arm/) | [`examples/playcanvas/ammojs/robot_arm/`](../../examples/playcanvas/ammojs/robot_arm/) | [`tests/playcanvas-ammojs/robot_arm.js`](../../tests/playcanvas-ammojs/robot_arm.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/robot_arm/) | [`examples/rhodonite/rapier/robot_arm/`](../../examples/rhodonite/rapier/robot_arm/) | [`tests/rhodonite-rapier/robot_arm.js`](../../tests/rhodonite-rapier/robot_arm.js) |

| Library | [Ammo.js](https://github.com/kripken/ammo.js/) | [Cannon.js](https://github.com/schteppe/cannon.js) / [cannon-es](https://github.com/pmndrs/cannon-es) | [Havok](https://github.com/BabylonJS/havok) | [Oimo.js](https://github.com/lo-th/Oimo.js/) / [OimoPhysics](https://github.com/saharan/OimoPhysics) | [PhysX](https://github.com/fabmax/physx-js-webidl) | [Rapier](https://github.com/dimforge/rapier) |
|:--|:--|:--|:--|:--|:--|:--|
| WebGL 1.0 | | | | | | |
| WebGL 2.0 | | | | | | |
| WebGPU | | | | | | |
| [Babylon.js](https://github.com/BabylonJS/Babylon.js) | | | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_arm/) | | | |
| [three.js](https://github.com/mrdoob/three.js/) | | | | | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/robot_arm/) | |
| [PlayCanvas](https://github.com/playcanvas/engine) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/robot_arm/) | | | | | |
| [Rhodonite](https://github.com/actnwit/RhodoniteTS) | | | | | | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/robot_arm/) |
| [Filament](https://github.com/google/filament) | | | | | | |

The WebGL / WebGPU rows reserve future native-API implementations. The
implemented Babylon.js, PlayCanvas and Rhodonite samples prefer WebGPU and fall
back to WebGL. Use `?renderer=webgl` to force WebGL, or `?renderer=webgpu` to
request WebGPU; the status reports the active backend.

## Controls

- **J1 / J2 / J3 target angle**: joint-space position commands in degrees.
  Current angles are measured from the simulated bodies, not copied from targets.
- **Max torque**: each angular motor's output cap in N m. Set to zero to release
  a joint and observe gravity. A loaded, torque-limited joint may not reach its target.
- **Gravity**, **Auto Demo**, **Show Joint Axes**, **Show Physics Shapes**.
- **Reset**: rebuild the physics world and restore the initial pose, targets,
  torque caps, gravity, camera and display options. Auto Demo and Show Physics
  Shapes start on, including after Reset, in every implemented sample.
- **Show Tool Trail**, **Show Trails** or **Show Body Trail**, in the nine
  samples that mark a point: the path of the point over the last 240 to 360
  rendered frames. The trail is a tube of eight sides, about 24 mm wide at the
  point and narrower toward its end, in one colour without shading. Each section
  of the tube is at right angles to the motion, so the trail has the same width
  from every side. Each test checks that the tube follows its point.
- Drag to orbit, scroll/pinch to zoom. The control panel supports keyboard input.

## Physics model

All distances, masses and times use **m, kg and s**; gravity is **9.81 m/s^2**.
Angles are displayed in degrees and converted as each physics API requires.

| Part | Shape / dimensions (m) | Mass (kg) |
|:--|:--|--:|
| Base | Box, 0.85 x 0.30 x 0.85 | Static |
| Rotating base | Cylinder, radius 0.28, height 0.24 | 3 |
| Upper arm | Box, 0.20 x 1.20 x 0.24 | 2 |
| Forearm | Box, 0.16 x 1.00 x 0.20 | 1.5 |
| End effector | Box, 0.30 x 0.20 x 0.25 | 0.5 |

| Joint | Axis in parent frame | Limits | Initial target | Default max torque |
|:--|:--|:--|--:|--:|
| J1: base yaw | Y | -150 to +150 deg | 0 deg | 100 N m |
| J2: shoulder pitch | Z | -80 to +80 deg | -25 deg | 90 N m |
| J3: elbow pitch | Z | -135 to +135 deg | 60 deg | 45 N m |

- Babylon.js **Physics V2** `PhysicsAggregate` bodies and three
  `Physics6DoFConstraint` joints. Each joint locks translation and two angular axes,
  limits the remaining axis, and uses a torque-limited Havok **VELOCITY** motor
  inside a closed-loop **position controller**. The outer loop commands the
  rate of the joint command plus the measured angle error times a gain
  (6 /s, capped at 2.5 rad/s).
  This avoids the rotated-frame position-target limitations of the pinned native
  position motor while still moving every link through actual constraint motors.
- Rhodonite renders primitives and Rapier owns the rigid bodies. Each Hinge is
  an impulse revolute joint with explicit physical limits and a force-based,
  torque-capped velocity motor. Rapier bodies are stepped at a fixed 240 Hz;
  measured rotations drive the GUI and no animated transform drives a link.
- The end effector is a separate rigid body attached by a fixed constraint, not a
  fourth actuated degree of freedom. Decorative joint covers add no extra mass.
- The collision shapes of boxes and cylinders are **convex hulls**, in every
  Babylon.js + Havok sample. Havok rounds the edges of a box or cylinder shape,
  and the physics viewer draws only the core of the shape, smaller by the radius
  of the edges on every side: 15 mm for a box and 5% of the smallest dimension
  for a cylinder. A link of the arm was drawn at 81% to 90% of its size, and a
  wall of 12 mm in the Fruit Sorting Robot without thickness. A convex hull has
  a radius of about 1.5% of its smallest dimension, so every body is drawn at
  96% of its size or more; each test checks this. A cylinder shape of Havok is a
  prism with 16 sides, and its hull here is the same prism, so only the edges
  change. The wheels of the Mobile Robot have 32 sides. Spheres and capsules are
  drawn at their size and stay as they are.
- Inertia and centers of mass are those of the solid boxes and cylinders, not
  of their hulls; the specified masses are supplied to the bodies.
- Collisions are disabled only between directly constrained neighbors.
  Non-neighbor and floor collisions remain enabled and can prevent a target
  from being reached.
- Fixed **240 Hz** physics substeps. Slider and Auto Demo targets pass through a
  critically damped follower limited to **45 deg/s**, so the commanded joint
  speed never jumps.
  Auto Demo uses simulation time, not render-frame counts. Rendering and GUI
  updates are separate from the physics-step controller.
- Mesh transforms are set only when constructing the initial bodies. During
  simulation Havok moves the links; no animation writes robot transforms.
- Joint limits are solver constraints, not transform clamps: small numerical
  overshoot is possible, especially at contact or insufficient motor torque.

This is an educational rigid-body simulation, not a calibrated industrial robot
or a controller for real hardware.

## Validation

Initial validation on Windows / Chromium (VS Code integrated browser):

| Check | Result |
|:--|:--|
| Independent targets and stationary tracking | All three joints; error below 0.1 deg after settling |
| Smooth commands | Commanded joint speed changed by at most 2.5 deg/s per physics step; Auto Demo lag below 0.5 deg |
| Physical joint limits (controller overridden) | All six stops; peak overshoot below 0.15 deg |
| Gravity and torque caps | Released shoulder falls with gravity, stays still without it; 90 N m holds its target |
| Auto Demo stability | 10 simulated minutes; finite states, no limit violations, anchor gap below 1 mm |
| Frame-rate independence | Identical final poses at simulated 30, 60 and 144 render FPS |
| Reset | 20 repeats, including physics-shape display; initial pose restored, no body/mesh count growth |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the motion rework |
| WebGPU fallback | Simulated unavailable API and device-initialization failure both select WebGL |
| GUI and responsive layout | Toggles, sliders, debug shapes and a 390 px viewport checked |

The ten-minute test is accelerated **simulation time**, not a ten-minute wall-clock
rendering soak. Deliberately injected WebGPU failures produce diagnostic logs;
normal WebGL / WebGPU runs do not. WebGL 1-only hardware, Firefox, Safari, physical mobile devices,
multi-hour operation and real hardware accuracy have not been verified.

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/robot_arm/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/robot_arm/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/robot_arm/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/robot_arm/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/robot_arm.js')).runRobotArmTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/robot_arm.js')).runRobotArmTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/robot_arm.js')).runRobotArmTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/robot_arm.js')).runRobotArmTests();
```

[Back to the list of samples](../../README.md#samples)
