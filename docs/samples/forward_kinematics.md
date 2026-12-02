# Forward Kinematics (6 DOF)

[<img src="../../assets/screenshot/forward_kinematics.jpg" width="480" alt="Forward Kinematics (6 DOF)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/forward_kinematics/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/forward_kinematics/) | [`examples/babylonjs/havok/forward_kinematics/`](../../examples/babylonjs/havok/forward_kinematics/) | [`tests/forward_kinematics.js`](../../tests/forward_kinematics.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/forward_kinematics/) | [`examples/threejs/physx/forward_kinematics/`](../../examples/threejs/physx/forward_kinematics/) | [`tests/threejs-physx/forward_kinematics.js`](../../tests/threejs-physx/forward_kinematics.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/forward_kinematics/) | [`examples/playcanvas/ammojs/forward_kinematics/`](../../examples/playcanvas/ammojs/forward_kinematics/) | [`tests/playcanvas-ammojs/forward_kinematics.js`](../../tests/playcanvas-ammojs/forward_kinematics.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/forward_kinematics/) | [`examples/rhodonite/rapier/forward_kinematics/`](../../examples/rhodonite/rapier/forward_kinematics/) | [`tests/rhodonite-rapier/forward_kinematics.js`](../../tests/rhodonite-rapier/forward_kinematics.js) |

The FK sample uses the same physical 6 DOF arm and computes the ideal tool pose
from the six measured joint angles. FK never drives the robot: Havok continues to
move each physical link through torque-limited constraint motors. The red marker
and coordinate frame follow the ideal calculation, while the physical tool flange
is measured separately from the rendered rigid body.

- `kinematics.js` defines the single source of truth for joint axes, base offset,
  link offsets and forward transformation. It returns the six joint frames, tool
  position and tool quaternion.
- The initial physical robot pose is built from the same FK frames, avoiding a
  second copy of link placement math.
- The panel reports ideal and physical tool position, ideal Euler X / Y / Z,
  position error in mm and quaternion orientation error in degrees.
- FK axes and tool trail can be hidden independently. Auto Demo, four poses,
  gravity, joint torque limits and physics-shape display remain available.
- A visible nonzero error is expected under gravity and at difficult poses: it
  represents finite constraint stiffness, motor torque and physical compliance,
  not an FK transform being copied into the rendering pose.

```text
examples/
  babylonjs/
    havok/
      forward_kinematics/
        index.html
        index.js
        kinematics.js
```

## Validation

Initial validation on Windows / Chromium (VS Code integrated browser):

| Check | Result |
|:--|:--|
| Known geometry | Zero pose = (0, 3.7, 0) m; six frames and identity tool orientation |
| Independent J1-J6 tracking | All six FK calculations changed consistently with measured physics joints |
| Four pose presets | FK / physical tool comparison remained below 5 mm and 0.4 deg |
| Smooth commands | Commanded joint speed changed by at most 4.1 deg/s per physics step; Auto Demo lag below 1.3 deg |
| Ten-minute Auto Demo | Maximum position difference below 0.019 m, orientation difference below 0.7 deg |
| FK visualization | Marker axes and trail toggled; the trail follows the tool point within 0.01 mm, as a tube at right angles to the motion; 390 px viewport had no horizontal overflow |
| Reset | 20 repeats with 9 bodies / 21 meshes and no visualization or memory-object growth |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the motion rework |

The position and orientation differences are useful diagnostics, not a zero-error
promise: the ideal FK model assumes perfectly rigid links and exact constraints,
while Havok enforces joints through a finite-stiffness, torque-limited simulation.

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/forward_kinematics/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/forward_kinematics/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/forward_kinematics/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/forward_kinematics/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/forward_kinematics.js')).runForwardKinematicsTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/forward_kinematics.js')).runForwardKinematicsTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/forward_kinematics.js')).runForwardKinematicsTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/forward_kinematics.js')).runForwardKinematicsTests();
```

[Back to the list of samples](../../README.md#samples)
