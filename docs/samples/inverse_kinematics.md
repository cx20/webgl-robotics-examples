# Inverse Kinematics (6 DOF)

[<img src="../../assets/screenshot/inverse_kinematics.jpg" width="480" alt="Inverse Kinematics (6 DOF)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/inverse_kinematics/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/inverse_kinematics/) | [`examples/babylonjs/havok/inverse_kinematics/`](../../examples/babylonjs/havok/inverse_kinematics/) | [`tests/inverse_kinematics.js`](../../tests/inverse_kinematics.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/inverse_kinematics/) | [`examples/threejs/physx/inverse_kinematics/`](../../examples/threejs/physx/inverse_kinematics/) | [`tests/threejs-physx/inverse_kinematics.js`](../../tests/threejs-physx/inverse_kinematics.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/inverse_kinematics/) | [`examples/playcanvas/ammojs/inverse_kinematics/`](../../examples/playcanvas/ammojs/inverse_kinematics/) | [`tests/playcanvas-ammojs/inverse_kinematics.js`](../../tests/playcanvas-ammojs/inverse_kinematics.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/inverse_kinematics/) | [`examples/rhodonite/rapier/inverse_kinematics/`](../../examples/rhodonite/rapier/inverse_kinematics/) | [`tests/rhodonite-rapier/inverse_kinematics.js`](../../tests/rhodonite-rapier/inverse_kinematics.js) |

Turn off **Auto Demo** to try three diagnostic presets. **Singular wrist**
aligns J4 and J6 by setting J5 to zero. **Joint limit** sets J1 to its upper
bound. **Beyond reach** asks for X = 4 m. The diagnostics distinguish a
singular but reachable pose from an excessive reach request. The solver checks
the final residual even when it uses the last allowed update.
[Compare the same IK motion across all four engines](../development.md#four-engine-comparison).

The IK sample reuses the FK model and solves a target tool position and orientation
for J1-J6. It uses a numerical **6x6 Jacobian** and damped least-squares
pseudoinverse. Every iteration clamps joint limits and each joint step; deterministic
multi-start retries escape common local minima without adding randomness.

- Target position: X / Y / Z in metres.
- Target orientation: Roll / Pitch / Yaw, converted to a quaternion.
- Solve IK performs an immediate solve; continuous tracking repeats at 24 Hz.
- Each solve starts from the previous joint targets, and the arm moves to a
  new solution with one smooth joint-space move.
- Ideal solver pose, physical Havok tool pose and residuals remain separate.
- The UI reports iterations, manipulability, position/orientation residuals,
  convergence state and physical tracking error.
- Solved angles are only motor targets. The sample never writes a solved pose
  directly to a robot mesh.
- Unreachable targets keep finite, bounded best-effort angles and are labeled
  as not converged. Auto Demo generates reachable FK path targets around a
  pose away from the shoulder and wrist singularities, so the joint solution
  follows the target without jumps.

```text
examples/
  babylonjs/
    havok/
      inverse_kinematics/
        index.html
        index.js
        kinematics.js
        inverse_kinematics.js
```

## Validation

Initial validation on Windows / Chromium (VS Code integrated browser):

| Check | Result |
|:--|:--|
| Reachable targets | Home, Ready, Horizontal and Folded solved below 5 mm / 0.3 deg |
| Multi-start recovery | Folded target converged from a different basin within joint limits |
| Unreachable target | Finite bounded best solution; non-converged status and residual retained |
| Havok tracking | All four target presets settled below 5 mm / 0.4 deg |
| Torque cap | Releasing J3 changed physical tracking from about 2 mm to 1.44 m |
| Ten-minute Auto Demo | All joint values finite/in-range; max physical pose lag below 0.015 m / 0.7 deg |
| Continuous tracking | Every update converged; the joint solution never jumped (commanded joint speed changed by at most 0.4 deg/s per physics step) |
| Reset and UI | 20 resets, 9 bodies / 25 meshes, target axes and trail restored; 390 px layout has no overflow |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the motion rework |

The physical error includes motor slew, torque, gravity and constraint compliance,
so it is intentionally larger than the ideal solver residual. Physical mobile
devices, WebGL 1-only hardware, Firefox, Safari and multi-hour operation remain
unverified.

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/inverse_kinematics/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/inverse_kinematics/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/inverse_kinematics/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/inverse_kinematics/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/inverse_kinematics.js')).runInverseKinematicsTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/inverse_kinematics.js')).runInverseKinematicsTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/inverse_kinematics.js')).runInverseKinematicsTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/inverse_kinematics.js')).runInverseKinematicsTests();
```

[Back to the list of samples](../../README.md#samples)
