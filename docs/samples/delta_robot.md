# Delta Robot (3 DOF)

[<img src="../../assets/screenshot/delta_robot.jpg" width="480" alt="Delta Robot (3 DOF)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/delta_robot/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/delta_robot/) | [`examples/babylonjs/havok/delta_robot/`](../../examples/babylonjs/havok/delta_robot/) | [`tests/delta_robot.js`](../../tests/delta_robot.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/delta_robot/) | [`examples/threejs/physx/delta_robot/`](../../examples/threejs/physx/delta_robot/) | [`tests/threejs-physx/delta_robot.js`](../../tests/threejs-physx/delta_robot.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/delta_robot/) | [`examples/playcanvas/ammojs/delta_robot/`](../../examples/playcanvas/ammojs/delta_robot/) | [`tests/playcanvas-ammojs/delta_robot.js`](../../tests/playcanvas-ammojs/delta_robot.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/delta_robot/) | [`examples/rhodonite/rapier/delta_robot/`](../../examples/rhodonite/rapier/delta_robot/) | [`tests/rhodonite-rapier/delta_robot.js`](../../tests/rhodonite-rapier/delta_robot.js) |

Delta Robot is a closed-chain parallel manipulator driven by three shoulder
velocity motors. Three upper arms and six paired lower rods physically position a
horizontal moving platform.

- Analytic Delta IK converts an XYZ target into three shoulder angles.
- Analytic FK reconstructs the ideal platform position from the current angles.
- Six lower-rod bodies are connected through ball joints.
- A translation-free angular constraint represents the Delta parallelogram's
  platform-orientation property.
- The platform position comes from the Havok closed chain; it is not assigned by
  a transform in the control loop.
- The platform follows a smooth Cartesian command. Demo paths start and stop at
  rest (trapezoidal speed on the circle and sweep, point-to-point moves along
  the polygon edges), and every new target is reached by a blended move, so the
  command never jumps. Pausing ramps the path speed down instead of stopping dead.
- Each shoulder is driven by the feed-forward target rate plus a low position
  gain. A high gain makes the closed chain oscillate, so the gain only removes
  the remaining error. This sample steps physics at **240 Hz**.
- Shoulder limits are expressed relative to the home pose the constraint is
  created in, so the motors never push against their own limit.
- Circle, polygon, vertical sweep and payload stages run from a task state
  machine. A stage ends when its path is traced and the platform has settled
  within 10 mm; losing the path by more than 50 mm for 1 s is a failure.
- Ideal, target and physical positions, orientation drift and rod constraint error
  are displayed independently.

```text
examples/
  babylonjs/
    havok/
      delta_robot/
        index.html
        index.js
        delta_kinematics.js
        delta_trajectory.js
        task_state_machine.js
```

## Validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Analytic IK / FK | Home and offset targets round-tripped with error below 0.001 m |
| Unreachable target | Rejected without generating invalid shoulder angles; the platform held its position |
| Reference paths | Circle, polygon, sweep and payload paths start and stop at rest |
| Physical tracking | Offset target reached within about 0.2 mm; at most about 1 mm behind the command during the move |
| Platform orientation | Orientation guide kept drift at 0.00 deg during the regression |
| Full demo | Circle, polygon, vertical sweep and 1.5 kg payload stage completed in about 34.5 s; tracking error at most about 1 mm, rod constraint error about 0.3 mm |
| Pause / Step / Resume | Paused clock remained fixed and the platform stopped smoothly; the demo resumed and completed |
| Torque loss | Zero shoulder torque was reported as "Platform lost the commanded path" |
| Ten simulated minutes | Finite bodies and bounded positions after task completion |
| Reset | 20 repeats restored 12 physics bodies / 34 meshes and HOME state |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the motion rework |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/delta_robot/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/delta_robot/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/delta_robot/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/delta_robot/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/delta_robot.js')).runDeltaRobotTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/delta_robot.js')).runDeltaRobotTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/delta_robot.js')).runDeltaRobotTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/delta_robot.js')).runDeltaRobotTests();
```

[Back to the list of samples](../../README.md#samples)
