# Parallel Gripper (6 DOF)

[<img src="../../assets/screenshot/parallel_gripper.jpg" width="480" alt="Parallel Gripper (6 DOF)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/parallel_gripper/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/parallel_gripper/) | [`examples/babylonjs/havok/parallel_gripper/`](../../examples/babylonjs/havok/parallel_gripper/) | [`tests/parallel_gripper.js`](../../tests/parallel_gripper.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/parallel_gripper/) | [`examples/threejs/physx/parallel_gripper/`](../../examples/threejs/physx/parallel_gripper/) | [`tests/threejs-physx/parallel_gripper.js`](../../tests/threejs-physx/parallel_gripper.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/parallel_gripper/) | [`examples/playcanvas/ammojs/parallel_gripper/`](../../examples/playcanvas/ammojs/parallel_gripper/) | [`tests/playcanvas-ammojs/parallel_gripper.js`](../../tests/playcanvas-ammojs/parallel_gripper.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/parallel_gripper/) | [`examples/rhodonite/rapier/parallel_gripper/`](../../examples/rhodonite/rapier/parallel_gripper/) | [`tests/rhodonite-rapier/parallel_gripper.js`](../../tests/rhodonite-rapier/parallel_gripper.js) |

The Parallel Gripper sample adds a two-finger physical hand to the 6 DOF IK arm.
The palm is fixed to the wrist, while each finger is driven by a
`Physics6DoFConstraint` **LINEAR_X velocity motor**. The opening is controlled by
one symmetric target; left and right fingers move in opposite directions.

- Yellow / cyan fingers are dynamic rigid bodies.
- The red object is a separate dynamic body. It starts on a pedestal, centered
  between the fingers. The pedestal is narrow enough to fit between the long
  fingers, so they can reach past the object while it stands there.
- The two finger motors are force limited, so their limits are biased to keep a
  squeezed object centered, like the synchronizing mechanism of a real parallel
  gripper.
- Finger force controls the `LINEAR_X` motor max force in N for each finger.
- Finger friction is applied to both physical finger shapes and affects contact.
- Object mass can be changed from 0.2 to 5 kg.
- Finger contacts and the measured speed of the object between the fingers
  drive the `GRASPED`, `SLIPPING`, `DROPPED`, `SEARCHING` and `OPEN` status,
  once per physics step. The grip force that is set does not enter it: the
  status used to show `SLIPPING` below 6 N per kg of object, whether the
  object moved or not.
- Slip distance is measured in the palm's local frame, so arm motion does not
  inflate the reported object slip. Each new grasp starts from zero.
- Auto Demo repeats a 22 s cycle with the gripper pointing straight down. It
  grasps the 1 kg object, lifts and swings it with a strong grip, then lowers it
  to 6 cm above the pedestal and ramps the finger force down. Near 5 N the
  object slides down the fingers until the pedestal catches it. The gripper then
  grips it again, lifts it once more, puts it back and opens.
- The arm moves with quintic time laws that start and stop at rest, driven by
  the command rate (feed-forward) plus a low position gain. This sample steps
  physics at **240 Hz**.
- Switching Auto Demo off stops the arm on its path. Switching it on again
  first puts a held object back on the pedestal.

```text
examples/
  babylonjs/
    havok/
      parallel_gripper/
        index.html
        index.js
        kinematics.js
        inverse_kinematics.js
```

## Validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Finger constraints | Two LINEAR_X velocity motors; initial 260 mm opening |
| Symmetric open control | Left/right centers stayed symmetric within 0.01 mm; the object stayed on the pedestal |
| Strong grasp and lift | 1 kg object lifted 0.25 m and swung 25 deg; slip about 0.3 mm, tool within 6 mm of its command |
| Force release | Zero finger force let the object slide about 57 mm down the fingers onto the pedestal (`DROPPED`) |
| Finger friction | An 8 N grip held with friction 1.4 (slip below 0.1 mm) and slipped 57 mm with friction 0.2 |
| Object mass | 0.2-5 kg physical object mass updates at runtime; a 35 N grip lifted the 4 kg object |
| Auto Demo cycle | Grasp, lift, slip (60 mm), recovery and release in about 22.4 s; the object returned to within 10 mm of its start |
| Auto Demo off / on | The arm stopped with the object held, then put it back on the pedestal and restarted |
| Ten-minute demo | 27 cycles; finite states; opening stayed within 0.26-0.50 m; the object never left the pedestal area |
| Reset | 20 repeats restored 14 physics bodies / 30 meshes and default gripper settings |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the demo rework |

The grasp state is an educational contact classifier, not a certified industrial
grasp-quality measure. Real grippers also require compliance, force sensing,
surface geometry and calibrated contact models.

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/parallel_gripper/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/parallel_gripper/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/parallel_gripper/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/parallel_gripper/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/parallel_gripper.js')).runParallelGripperTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/parallel_gripper.js')).runParallelGripperTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/parallel_gripper.js')).runParallelGripperTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/parallel_gripper.js')).runParallelGripperTests();
```

[Back to the list of samples](../../README.md#samples)
