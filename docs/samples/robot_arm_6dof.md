# Robot Arm (6 DOF)

[<img src="../../assets/screenshot/robot_arm_6dof.jpg" width="480" alt="Robot Arm (6 DOF)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_arm_6dof/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_arm_6dof/) | [`examples/babylonjs/havok/robot_arm_6dof/`](../../examples/babylonjs/havok/robot_arm_6dof/) | [`tests/robot_arm_6dof.js`](../../tests/robot_arm_6dof.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/robot_arm_6dof/) | [`examples/threejs/physx/robot_arm_6dof/`](../../examples/threejs/physx/robot_arm_6dof/) | [`tests/threejs-physx/robot_arm_6dof.js`](../../tests/threejs-physx/robot_arm_6dof.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/robot_arm_6dof/) | [`examples/playcanvas/ammojs/robot_arm_6dof/`](../../examples/playcanvas/ammojs/robot_arm_6dof/) | [`tests/playcanvas-ammojs/robot_arm_6dof.js`](../../tests/playcanvas-ammojs/robot_arm_6dof.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/robot_arm_6dof/) | [`examples/rhodonite/rapier/robot_arm_6dof/`](../../examples/rhodonite/rapier/robot_arm_6dof/) | [`tests/rhodonite-rapier/robot_arm_6dof.js`](../../tests/rhodonite-rapier/robot_arm_6dof.js) |

The 6 DOF sample extends the 3 DOF chain with wrist yaw, pitch and roll. It uses
the same primitives-only robot construction, 240 Hz Physics V2 simulation,
torque-limited velocity motors, WebGPU preference and WebGL fallback.

| Joint | Motion | Limits | Initial target | Default max torque |
|:--|:--|:--|--:|--:|
| J1 | Base yaw | -150 to +150 deg | 0 deg | 100 N m |
| J2 | Shoulder pitch | -80 to +80 deg | -25 deg | 90 N m |
| J3 | Elbow pitch | -135 to +135 deg | 60 deg | 60 N m |
| J4 | Wrist yaw | -170 to +170 deg | 20 deg | 25 N m |
| J5 | Wrist pitch | -120 to +120 deg | 25 deg | 20 N m |
| J6 | Wrist roll | -170 to +170 deg | 0 deg | 12 N m |

The GUI includes independent target/current angle and torque controls for every
joint, Home / Ready / Horizontal Tool / Folded presets, gravity, auto demo, axis
visualization, physics-shape visualization and reset. The seven physical bodies
after the static base are modeled with descending masses from 3 kg to 0.3 kg.
This keeps the root stronger than the wrist as the chain grows.

```text
examples/
  babylonjs/
    havok/
      robot_arm_6dof/
        index.html
        index.js
```

## Validation

Initial validation on Windows / Chromium (VS Code integrated browser):

| Check | Result |
|:--|:--|
| Independent J1-J6 tracking | All six targets settled with error below 0.0002 deg |
| Smooth commands | Commanded joint speed changed by at most 4.1 deg/s per physics step; Auto Demo lag below 1.3 deg |
| Physical joint limits | All twelve stops; peak overshoot below 0.3 deg |
| Pose presets | Home, Ready, Horizontal Tool and Folded each settled below 0.0001 deg |
| Gravity and torque caps | Released J3 moved 75 deg; a 90 N m motor held its target |
| Auto Demo stability | 10 simulated minutes; finite states, no limit violations, anchor gap about 0.3 mm |
| Frame-rate independence | Identical final poses at simulated 30, 60 and 144 render FPS |
| Reset | 20 repeats; 9 bodies / 16 meshes restored with no growth |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the motion rework |
| Responsive GUI | Controls, physics shapes and demo checked at a 390 px viewport |

The accelerated 6 DOF soak and regression checks use the same browser-console
test entry point described under "Run it". Physical mobile devices, WebGL 1-only hardware,
Firefox, Safari and multi-hour operation remain unverified.

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/robot_arm_6dof/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/robot_arm_6dof/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/robot_arm_6dof/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/robot_arm_6dof/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/robot_arm_6dof.js')).runRobotArm6DofTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/robot_arm_6dof.js')).runRobotArm6DofTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/robot_arm_6dof.js')).runRobotArm6DofTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/robot_arm_6dof.js')).runRobotArm6DofTests();
```

[Back to the list of samples](../../README.md#samples)
