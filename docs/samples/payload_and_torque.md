# Payload and Torque (6 DOF)

[<img src="../../assets/screenshot/payload_and_torque.jpg" width="480" alt="Payload and Torque (6 DOF)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/payload_and_torque/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/payload_and_torque/) | [`examples/babylonjs/havok/payload_and_torque/`](../../examples/babylonjs/havok/payload_and_torque/) | [`tests/payload_and_torque.js`](../../tests/payload_and_torque.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/payload_and_torque/) | [`examples/threejs/physx/payload_and_torque/`](../../examples/threejs/physx/payload_and_torque/) | [`tests/threejs-physx/payload_and_torque.js`](../../tests/threejs-physx/payload_and_torque.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/payload_and_torque/) | [`examples/playcanvas/ammojs/payload_and_torque/`](../../examples/playcanvas/ammojs/payload_and_torque/) | [`tests/playcanvas-ammojs/payload_and_torque.js`](../../tests/playcanvas-ammojs/payload_and_torque.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/payload_and_torque/) | [`examples/rhodonite/rapier/payload_and_torque/`](../../examples/rhodonite/rapier/payload_and_torque/) | [`tests/rhodonite-rapier/payload_and_torque.js`](../../tests/rhodonite-rapier/payload_and_torque.js) |

This sample extends the IK arm with a 0.36 m physical payload box connected to
the tool flange by a fixed Havok constraint. Payload mass can be changed from
0 to 10 kg. Disabling payload mode gives the attached body an effective mass of
0.001 kg and removes gravity while preserving the permanent constraint topology.

- The payload is a Havok rigid body; its mass is not a visual-only label.
- IK still solves the ideal target tool pose and sends angles through torque-limited
  motors. No solved transform is written to the robot meshes.
- Each joint reports payload gravity torque as
  `abs(axis dot (radius cross (mass * gravity)))`.
- Torque usage compares that estimate with the configured motor cap and classifies
  the state as within capacity, near saturation or over capacity.
- Auto Demo swings the joints around a compact pose and cycles the payload through
  2 / 5 / 10 / 5 / 2 / 0 kg. The arm follows its path with 2 kg. With 5 and 10 kg
  the wrist and the elbow give way and drop onto their joint stops, intentionally
  exposing tracking loss and contact-limit overshoot; the arm recovers when the
  payload is removed. The estimate counts the payload only, while the motors also
  carry the arm itself, so a joint can give way a little below 100%.
- The first panel explains the experiment and identifies the current demo stage.
  Load states are color-coded: green within capacity, amber near saturation and
  red when the estimated required payload torque exceeds a motor limit.
- Tool/payload collisions are disabled by the fixed constraint; floor and
  non-neighbor collisions remain physical.

```text
examples/
  babylonjs/
    havok/
      payload_and_torque/
        index.html
        index.js
        kinematics.js
        inverse_kinematics.js
```

## Validation

Initial validation on Windows / Chromium (VS Code integrated browser):

| Check | Result |
|:--|:--|
| Mass-to-torque relationship | 5 kg produced exactly 2.5x the estimated 2 kg joint torques |
| Gravity and payload OFF | Estimated torque became zero; effective physical mass became 0.001 kg |
| Motor saturation | 5 kg at Home exceeded capacity; physical tracking error reached about 1.81 m |
| Torque cap | Reducing J2 from 90 to 0.1 N m increased tracking error from about 0.005 to 3.27 m |
| Auto Demo stages | 2 kg was tracked within 0.2 deg; 10 kg pulled the elbow about 120 deg off its command; the arm was back within 0.1 deg after the payload was removed |
| Ten-minute load demo | Visited 0 / 2 / 5 / 10 kg; finite states, bounded positions, max contact overshoot below 4.4 deg |
| Reset | 20 repeats restored 10 bodies / 26 meshes, 2 kg and demo / shapes ON |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the motion rework |

The torque readout is an estimate of payload gravity torque. It does not claim
to expose Havok's internal actuator torque.

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/payload_and_torque/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/payload_and_torque/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/payload_and_torque/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/payload_and_torque/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/payload_and_torque.js')).runPayloadAndTorqueTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/payload_and_torque.js')).runPayloadAndTorqueTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/payload_and_torque.js')).runPayloadAndTorqueTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/payload_and_torque.js')).runPayloadAndTorqueTests();
```

[Back to the list of samples](../../README.md#samples)
