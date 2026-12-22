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
- Each joint reports the torque of the arm's own weight and that of the payload as
  `axis dot (radius cross (mass * gravity))`, summed over the links beyond the
  joint. A positive torque turns the joint toward larger angles. The two can pull
  against each other: in the Ready pose the arm takes 17 N m off the 39 N m that
  5 kg put on the shoulder.
- **Total / capacity** adds the two with their signs and compares the total with
  the configured motor cap. The load state is within capacity, near saturation
  (above 80%) or over capacity.
- Auto Demo swings the joints around a compact pose and cycles the payload through
  2 / 5 / 10 / 5 / 2 / 0 kg. The arm follows its path with 2 kg. With 5 and 10 kg
  the wrist and the elbow give way and drop onto their joint stops, intentionally
  exposing tracking loss and contact-limit overshoot; the arm recovers when the
  payload is removed. The total is for an arm at rest. A moving joint also needs
  torque to speed up, so it can give way a little below 100%.
- The first panel explains the experiment and identifies the current demo stage.
  Load states are color-coded: green within capacity, amber near saturation and
  red when the torque of the arm and the payload exceeds a motor limit.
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

## What a motor has to hold

The total was checked against the physics: with the other motors made strong, the
limit of one motor was lowered until the joint gave way. This is the limit found,
as a share of the total that the page shows (1.00 is exact):

| Joint, pose, payload | Total | Payload only | three.js + PhysX | PlayCanvas + Ammo.js | Rhodonite + Rapier | Babylon.js + Havok |
|:--|:--|:--|:--|:--|:--|:--|
| J2, Home, 2 kg | 17 N m | 18 N m | 0.98 | 0.99 | 0.99 | 0.75 |
| J5, Home, 2 kg | 17 N m | 13 N m | 1.00 | 1.00 | 1.00 | 0.97 |
| J3, Lift, 5 kg | 105 N m | 78 N m | 1.00 | 1.00 | 1.00 | 1.20 |
| J2, Ready, 5 kg | 22 N m | 39 N m | 0.99 | 0.99 | 0.99 | 1.77 |

**Havok is the exception.** With 5 kg behind the light wrist its motors need up to
1.8 times the calculated torque, so a joint can give way at 57%. A lightly loaded
shoulder holds with less than it should, because Havok slows slow bodies in joints
(see [Impedance Control](impedance_control.md)): with the weak gravity of that
sample, J2 in the Home pose gives way between 1.05 and 1.2 times the total.

The Auto Demo gives the same picture on all four stacks:

| Stage | Highest total / capacity | Payload only | What happens |
|:--|:--|:--|:--|
| 2 kg | 87% (J3) | 55 to 56% | The arm follows within 0.3 deg |
| 5 kg | 206 to 208% (J5) | 187 to 188% | The wrist gives way first, then the elbow |
| 10 kg | 303 to 336% (J3) | 237 to 274% | The arm hangs on its joint stops |
| Back to 2 kg | 113 to 127% (J3) | 58 to 70% | The fallen arm cannot lift itself and 2 kg |
| 0 kg | 68% (J3) | 0% | The arm gets up again |

The payload alone does not explain why the arm stays down with the 2 kg that it
carried at the start. In the fallen pose its own weight takes the rest of the
elbow's torque.

## Validation

Initial validation on Windows / Chromium (VS Code integrated browser):

| Check | Result |
|:--|:--|
| Mass-to-torque relationship | 5 kg produced exactly 2.5x the estimated 2 kg payload torques |
| Holding torque | J3 and J5 in the Home pose with 2 kg held at 1.1 times the total and gave way at 0.85 times; in the Ready pose the arm and the payload were added with their signs; the vertical base joint showed none |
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
