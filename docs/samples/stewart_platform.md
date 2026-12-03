# Stewart Platform (6 DOF)

[<img src="../../assets/screenshot/stewart_platform.jpg" width="480" alt="Stewart Platform (6 DOF)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/stewart_platform/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/stewart_platform/) | [`examples/babylonjs/havok/stewart_platform/`](../../examples/babylonjs/havok/stewart_platform/) | [`tests/stewart_platform.js`](../../tests/stewart_platform.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/stewart_platform/) | [`examples/threejs/physx/stewart_platform/`](../../examples/threejs/physx/stewart_platform/) | [`tests/threejs-physx/stewart_platform.js`](../../tests/threejs-physx/stewart_platform.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/stewart_platform/) | [`examples/playcanvas/ammojs/stewart_platform/`](../../examples/playcanvas/ammojs/stewart_platform/) | [`tests/playcanvas-ammojs/stewart_platform.js`](../../tests/playcanvas-ammojs/stewart_platform.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/stewart_platform/) | [`examples/rhodonite/rapier/stewart_platform/`](../../examples/rhodonite/rapier/stewart_platform/) | [`tests/rhodonite-rapier/stewart_platform.js`](../../tests/rhodonite-rapier/stewart_platform.js) |

A plate stands on six legs that change their length. Together the legs move it
in all six freedoms: forward, sideways and up, and roll, pitch and yaw. The
plate also leads a ball that rolls on it.

- **Mechanism.** Each leg is a tube with a rod that slides in it. A joint that
  tilts in two directions holds the tube on the base, a ball joint holds the
  rod on the plate, and a motor of 120 N drives the rod. The joints of the base
  lie on a circle of 0.55 m in three pairs, those of the plate on a circle of
  0.35 m, and at home the plate is 0.70 m above the base. A leg is 640 to 920
  mm long, 782 mm at home.
- **Closed chain.** Nothing sets the pose of the plate. The 13 moving bodies
  are held by 18 Havok joints, and the plate is where the six legs put it. This
  is the Delta Robot's kind of mechanism with six chains in place of three.
- **Inverse kinematics.** The length of a leg is the distance between its two
  joints: a formula. A pose is out of reach when a leg would be too short or
  too long, and it is refused with that leg and its length.
- **Forward kinematics.** The pose for six leg lengths has no formula.
  `stewart_kinematics.js` finds it with Newton's method: from a first guess it
  corrects the pose with the Jacobian until the lengths agree, in 4 steps at most.
  The page does this ten times a second from the measured leg lengths and
  shows how far the result is from the body of the plate. This is the reverse
  of an arm, where the forward kinematics are the formula.
- **Leg forces.** The same Jacobian gives the force along every leg that holds
  the plate, the rods and a load at rest. The page shows the largest one
  beside the 120 N of a motor.
- **Servo.** The speed command of a leg is the planned speed of the coming
  step plus 12 /s times its length error. This sample steps physics at
  **240 Hz**.
- **Ball.** The ball is a free body of Havok. Nothing sets its place or its
  speed: gravity and the contact with the plate move it, and it rolls (see
  the table below). The control sees where it is on the plate, as a camera
  would, and tilts the plate so that the ball is pushed toward its target as a
  spring with a damper would push it. The tilt stays below 7 deg. The circle
  and the yellow mark on the plate are the path and the target. In the demo
  the ball also gets a push from outside, to show that the control answers what
  happens and does not play back a motion.
- `stewart_kinematics.js`, `stewart_motion.js` and `task_state_machine.js` do
  not depend on Babylon.js or Havok.

Auto Demo runs five stages in 63 s and starts again:

| Stage | What happens | Result |
|:--|:--|:--|
| 1. Surge, sway and heave | 100 mm forward and back, 100 mm to each side, 80 mm up and down | The plate stays within 0.12 mm of its command and does not turn |
| 2. Roll, pitch and yaw | 12 deg of roll and of pitch each way, 20 deg of yaw | Within 0.04 mm and 0.05 deg |
| 3. All six freedoms at once | The plate goes around a circle, bobs, leans into the circle and turns | Within 0.08 mm and 0.05 deg, with the legs at up to 0.20 m/s. The forward kinematics need 3 steps at most and are within 0.08 mm of the body |
| 4. A ball on the plate | A ball is put 189 mm from the middle and led to the middle. There it gets a push of 0.08 N s. Then it is led twice around a circle of 120 mm | In the middle after 3.1 s. The push sends it 69 mm away, and it is back after 3.3 s. On the circle it is within 10 mm of its target |
| 5. A load that is too heavy | 45 kg on the plate: at home the legs hold them with 97 N. Then the plate goes 100 mm forward and 70 mm down, where leg 1 needs 135 N | The plate sags by 71 mm, and the program fails as it should |

What shows that the ball is moved by the physics, measured on a plate that
keeps its tilt, without the control:

| A free ball on the plate | Measured | Rolling without slipping |
|:--|:--|:--|
| Acceleration on a slope of 6 deg | 0.731 m/s^2 | 0.732 m/s^2, 5/7 g sin(6 deg) |
| Acceleration on a slope of 8 deg | 0.973 m/s^2 | 0.975 m/s^2 |
| Spin times radius, as a share of the speed | 0.9999 | 1 |
| Energy of rolling, 7/10 m v^2, as a share of the height lost | 0.997 | 1 |
| On a plate that keeps a tilt of 6 deg | The ball rolls off and falls after 1.4 s | |
| Rolling on the level plate at 0.30 and 0.11 m/s | Slows by 0.002 and 0.001 m/s^2 | 0 |
| Rolling on the level plate at 0.09 m/s | Slows by 0.21 m/s^2 until it stops | 0 |

The last row is where Havok and the theory part: see "Things to know".

With Auto Demo off:

- **Run Program** runs one of the stages, and stops it: the plate then slows
  down on its way.
- **Move Plate** moves the plate to the pose in the six fields, and **Home**
  brings it back. The line under the fields says whether the pose is in reach,
  and if not, which leg is too short or too long.
- **Load on the plate** bolts a weight of up to 60 kg to the middle of the
  plate. At home the six legs carry 57 kg; beyond that the plate sinks.

Things to know:

- The closed chain is steady with the gain of 12 /s. At rest the plate is
  within 0.04 mm of its command.
- Havok brakes a body that touches another one and is slower than 0.1 m/s. The
  ball then loses 0.21 m/s^2, as much as a slope of 1.7 deg gives, so a ball at
  rest stays on a slope of 1 deg; above 0.1 m/s it rolls as the theory says.
  The friction and the damping of the ball do not change this, and the
  functions of this Havok build have no setting for it. A real ball has a
  rolling resistance too, but a far smaller one. The control counts on the
  brake to let the ball rest within 12 mm of its target, and where the ball
  lies still farther away, it tilts the plate more and more until the ball
  starts. On the circle the ball moves at 0.17 m/s, above the limit.
- While the ball is led there is no plan to feed forward, and the plate is up
  to 1.2 deg behind its command.
- The leg forces on the page are statics, not measurements: they leave out the
  tubes and the motion.
- After the overload of stage 5 the plate goes on sinking. Auto Demo takes the
  load away and starts the next stage from where the plate is.
- The physics viewer draws white lines, and at full strength they hid the thin
  legs and the ball. Here they are drawn at 30%, and the collision shape of a
  leg is a prism of 8 sides, not 16: the legs touch nothing. The floor is
  darker than in the other samples, because the two lights together make a
  light floor plain white.

**Pause** freezes physics, **Step** advances one 1/240 s tick, and **Reset**
restores the initial state.

```text
examples/
  babylonjs/
    havok/
      stewart_platform/
        index.html
        index.js
        stewart_kinematics.js
        stewart_motion.js
        task_state_machine.js
```

## Validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Kinematics | 200 poses: roll, pitch and yaw agree with the rotation; the leg lengths are the distances of the joints; Newton's method finds each pose again from home in 4 steps at most, within 1e-10 m. The Jacobian agrees with differences within 1e-6, and the leg forces carry a weight beside the middle of the plate within 1e-13 N. At home six legs share a weight evenly. A pose too far and a pose too low are refused with the leg and its length |
| Motions | A move starts and ends at its poses. The ride starts and ends at home, stays in reach, uses all six freedoms and moves a leg at 0.20 m/s at most. All 24 moves of the programs are in reach. The circle of the ball has its radius, speed and acceleration. The tilt slopes the plate down toward the target, 4.2 deg for 50 mm, and never more than 7 deg; a ball at rest off its target is pushed more with time |
| Program runner | The steps follow in order; a move waits for the plate to rest and the circle for the ball to rest. A plate off its command, a lost ball, a refused move, and a plate or a ball that does not come to rest end the program |
| Platform at rest | Legs within 0.1 mm of their commands; the plate within 0.04 mm of home; forward kinematics within 0.03 mm of the body; every leg end within 0.04 mm of its joint. 14 bodies with 18 joints |
| Physics shapes | The physics viewer draws each of the 15 bodies, with the ball, at 96% of the size of its mesh or more |
| Single freedoms | Translations: within 0.12 mm of the command on the way, and at each end within 0.04 mm in the freedoms that were not asked for. Rotations: within 0.04 mm and 0.05 deg |
| Ride | Within 0.08 mm and 0.05 deg; a leg at most 0.8 mm from its command; forward kinematics in 3 steps at most, within 0.08 mm and 0.05 deg of the body |
| Ball on the plate | In the middle after 3.1 s, 9.5 mm from it. The push sends it 69 mm away, and it is back after 3.3 s. On the circle within 9.7 mm of its target, at a mean radius of 118 mm, with its spin times its radius at 0.99 of its speed on the plate. The plate tilts by 7.0 deg at most |
| A free ball | The body of the ball is dynamic, and the scene does not write its place into the physics. On slopes of 6 and 8 deg it gains 0.731 and 0.973 m/s^2, 0.998 of 5/7 g sin; its spin times its radius is 0.9999 of its speed, and its energy of rolling 0.997 of the height lost. On 1 deg it stays at rest. On the level plate it slows by 0.002 m/s^2 at 0.30 m/s, by 0.001 at 0.11 and by 0.21 at 0.09. On a plate that keeps 6 deg it rolls off and falls after 1.4 s |
| Load | 45 kg: 97 N a leg at home, held within 0.3 mm; leg 1 needs 135 N in the pose of stage 5, and the plate ends 71 mm below it. 30 kg are carried there and back. At home the statics give 57.7 kg: 53 kg sink the plate by 0.3 mm and 62 kg by 156 mm |
| Manual moves | Move Plate reaches a pose of six numbers within 0.3 mm and 0.05 deg. A pose out of reach is refused with its leg, and the plate stays. Home, Run Program and the load work; Stop Program brings the plate to rest in 0.30 s |
| Pause and Step | Paused physics did not advance; Step advanced one tick; the manual controls are disabled during the Auto Demo |
| Auto Demo loop | The five stages in 62.9 s without a failure other than the load; the next loop starts with the plate cleared and follows within 0.6 mm |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Ten simulated minutes | 9 loops without a failure that should not be; the ball led 9 times, within 9.7 mm of its target on the circle; no object left behind |
| Reset | 20 repeats restored the same object counts and the default settings |
| Real-time run | 80 s with the render loop: one loop and the start of the next, with the same results as the stepped test (the push 69 mm and 3.3 s, the circle within 10 mm) and without console errors. Simulated time kept pace with the clock |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/stewart_platform/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/stewart_platform/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/stewart_platform/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/stewart_platform/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/stewart_platform.js')).runStewartPlatformTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/stewart_platform.js')).runStewartPlatformTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/stewart_platform.js')).runStewartPlatformTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/stewart_platform.js')).runStewartPlatformTests();
```

[Back to the list of samples](../../README.md#samples)
