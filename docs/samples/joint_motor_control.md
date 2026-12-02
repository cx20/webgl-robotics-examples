# Joint Motor Control

[<img src="../../assets/screenshot/joint_motor_control.jpg" width="480" alt="Joint Motor Control">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/joint_motor_control/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/joint_motor_control/) | [`examples/babylonjs/havok/joint_motor_control/`](../../examples/babylonjs/havok/joint_motor_control/) | [`tests/joint_motor_control.js`](../../tests/joint_motor_control.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/joint_motor_control/) | [`examples/threejs/physx/joint_motor_control/`](../../examples/threejs/physx/joint_motor_control/) | [`tests/threejs-physx/joint_motor_control.js`](../../tests/threejs-physx/joint_motor_control.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/joint_motor_control/) | [`examples/playcanvas/ammojs/joint_motor_control/`](../../examples/playcanvas/ammojs/joint_motor_control/) | [`tests/playcanvas-ammojs/joint_motor_control.js`](../../tests/playcanvas-ammojs/joint_motor_control.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/joint_motor_control/) | [`examples/rhodonite/rapier/joint_motor_control/`](../../examples/rhodonite/rapier/joint_motor_control/) | [`tests/rhodonite-rapier/joint_motor_control.js`](../../tests/rhodonite-rapier/joint_motor_control.js) |

Four identical test stands follow one reference angle. Each stand is a 0.8 m, 1 kg
arm on a torque-limited Havok constraint motor, and the stands differ only in how
they command that motor. 0 deg is horizontal, where gravity loads the motor most.

| Stand | Command to the motor | Behaviour |
|:--|:--|:--|
| A Velocity only | Reference speed | Follows a moving reference but never corrects its angle. It does not react to a step, and it keeps any angle that it loses while the motor is saturated. |
| B Position | Gain x angle error | Reaches every target, but lags a moving reference by about speed / gain. |
| C Position + feed-forward | Reference speed + gain x angle error | Follows a moving reference without that lag and recovers after saturation. The arm samples use this law. |
| D Built-in position motor | Reference angle | Havok's own position motor holds the reference without a controller in the sample, at any speed that its torque limit allows. |

- A, B and C command a Havok **VELOCITY** motor at 240 Hz, with the speed command
  limited to 120 deg/s. D uses the Havok **POSITION** motor.
- The reference is a sine wave (40 deg amplitude, 4 s period), a quintic move, a
  move with a trapezoidal speed profile (both within 90 deg/s and 360 deg/s^2) or
  a step. A change of profile or target takes over from the current angle and speed.
- `joint_controller.js` holds the reference profiles and the control laws. It does
  not depend on Babylon.js or Havok.
- The tip load (0 to 3 kg) is part of the arm body: it changes the mass, the centre
  of mass and the inertia of the arm. The motor torque limit (0 to 40 N m), the
  position gain of B and C (1 to 30 /s) and gravity can be changed while the
  simulation runs. Equal linear and angular damping of 1 /s acts as viscous joint
  friction.
- Three charts show the last eight seconds of angle, tracking error and joint
  torque. Pointing at a chart, or focusing it and pressing the arrow keys, reads
  every series at that time. The table in the panel lists the current values.
- The joint torque is read from the impulses that Havok applied through the
  constraint. At rest it is within about 6% of the gravity torque.
- A dark needle on every stand shows the reference angle.
- Auto Demo runs a 43 s loop:
  1. Sine reference: B lags by about 10 deg, the others follow.
  2. Smooth moves: B arrives late.
  3. Steps: A has no speed to follow and stays; D moves faster than the speed limit
     of B and C.
  4. The arms move to -30 deg.
  5. A 3 kg load with a 15 N m limit saturates every motor. The arms sag to about
     -58 deg, where gravity equals the limit.
  6. The load is removed: B, C and D return, and A keeps the 41 deg that it lost.
  7. Homing returns every joint to 0 deg under position control.
- **Home Joints** runs that homing move by hand. **Pause** freezes physics,
  **Step** advances one 1/240 s tick, and **Reset** restores the initial state.

```text
examples/
  babylonjs/
    havok/
      joint_motor_control/
        index.html
        index.js
        joint_controller.js
        time_chart.js
```

## Validation

| Check | Result |
|:--|:--|
| Reference profiles | 80 deg quintic and trapezoidal moves stayed within 90 deg/s and 360 deg/s^2 and ended on the goal without overshoot; a change of profile did not make the angle jump |
| Static joint torque | For four combinations of load (0 to 3 kg) and angle, the reported torque was within 5.9% of the gravity torque |
| Sine tracking | B lagged 14.4 deg at gain 4 and 7.5 deg at gain 8 (first-order prediction: 14.6 and 7.7 deg); A, C and D stayed within 0.3 deg |
| Step response | A did not move; B and C moved identically and peaked at 131 deg/s; D peaked at 232 deg/s |
| Saturation and recovery | With 3 kg and a 15 N m limit, B, C and D settled at -55.0 deg (gravity equals the limit at -56.9 deg) and A at -71.8 deg. Without the load B, C and D returned within 0.1 deg and A kept 41.8 deg. Homing returned every joint within 0.05 deg |
| Gravity and torque limit | With a zero torque limit the arms hung at -90.4 deg; without gravity they stayed at 0 deg |
| Arm inertia | Released without motor torque, the arm gained speed at the gravity torque divided by its inertia about the joint, within 0.2%, without a load and with 3 kg |
| Physical joint stops | Four stops; peak overshoot below 0.16 deg |
| Auto Demo loop | Seven stages in 43 s, each with the behaviour listed above, then the next loop |
| Charts | 481 samples cover the last eight seconds; pointer and keyboard readouts list every series |
| Frame-rate independence | Identical final angles at simulated 30, 60 and 144 render FPS |
| Pause / Step / Resume | Paused physics did not advance; Step advanced one tick |
| Ten simulated minutes | Finite states inside the joint limits; anchor gap about 0.001 mm |
| Reset | 20 repeats restored 9 physics bodies / 30 meshes and the default settings |
| Real-time run | One 43 s loop with the render loop gave the same stage results as the stepped test |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/joint_motor_control/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/joint_motor_control/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/joint_motor_control/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/joint_motor_control/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/joint_motor_control.js')).runJointMotorControlTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/joint_motor_control.js')).runJointMotorControlTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/joint_motor_control.js')).runJointMotorControlTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/joint_motor_control.js')).runJointMotorControlTests();
```

[Back to the list of samples](../../README.md#samples)
