# Dual Arm Robot

[<img src="../../assets/screenshot/dual_arm_robot.jpg" width="480" alt="Dual Arm Robot">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/dual_arm_robot/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/dual_arm_robot/) | [`examples/babylonjs/havok/dual_arm_robot/`](../../examples/babylonjs/havok/dual_arm_robot/) | [`tests/dual_arm_robot.js`](../../tests/dual_arm_robot.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/dual_arm_robot/) | [`examples/threejs/physx/dual_arm_robot/`](../../examples/threejs/physx/dual_arm_robot/) | [`tests/threejs-physx/dual_arm_robot.js`](../../tests/threejs-physx/dual_arm_robot.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/dual_arm_robot/) | [`examples/playcanvas/ammojs/dual_arm_robot/`](../../examples/playcanvas/ammojs/dual_arm_robot/) | [`tests/playcanvas-ammojs/dual_arm_robot.js`](../../tests/playcanvas-ammojs/dual_arm_robot.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/dual_arm_robot/) | [`examples/rhodonite/rapier/dual_arm_robot/`](../../examples/rhodonite/rapier/dual_arm_robot/) | [`tests/rhodonite-rapier/dual_arm_robot.js`](../../tests/rhodonite-rapier/dual_arm_robot.js) |

In the Rapier shared carry, increasing the solver substeps from 24 to 32
with 12 internal iterations reduced maximum slip from 15.24 to 11.26 mm in
Chrome with WebGL. This uses more solver work per tick. All 19 checks passed,
including weak grip, timing offsets, and the one-arm failure.

Two arms of the Pick and Place sample stand face to face and do two things
that one arm cannot do: they hand a baton from one to the other in the air,
and they carry a bar together.

- **Nothing but friction holds.** The baton and the bar are free bodies of
  Havok. The fingers of a gripper hold them by the friction of their contact,
  and no joint is added when a gripper closes. What a gripper has is measured
  once per physics step: whether both fingers touch the thing, how fast it
  moves between them, and how far it has moved and turned since they took it.
- **Handover.** Arm A takes the baton from its tray from above and brings it
  between the open fingers of arm B, whose gripper is level. Arm B closes.
  Arm A opens only when the fingers of arm B have touched the baton for 0.25 s
  without it slipping. Arm B then carries the baton around itself and stands
  it on its own tray.
- **Carrying together.** A thing that two arms hold has one pose, and the two
  tool poses follow from it. `cooperative_motion.js` plans the pose of the
  bar: where its middle is, its yaw and its tilt. In every step each arm is
  given the tool pose that this plan means for its grasp, and its inverse
  kinematics follow that pose. The arms, the bar and the floor form a closed
  chain through the fingers.
- **What does not agree shows as slip.** The arms are driven in position only
  and cannot give way to each other. Where the two do not move as one, the
  fingers slide on the bar. Three stages show this: one arm alone, arm B late,
  and the two grippers pulling apart.
- **Program runner.** A program is a list of steps. A step ends when the
  sensors say so: a tool has arrived, a grip is taken, or a gripper is open
  and touches nothing. Every step is watched for what can go wrong: a thing
  that fell, a grip that was lost, a thing that turned by more than 8 deg in a
  grip, a pose out of reach, or the two arms touching.
- **The two arms.** They stand 3.2 m apart. Arm A stands turned by 180 deg, so
  that both reach toward the middle with their base yaw near zero. Each arm
  has its own joints, motors and inverse kinematics; `dual_arm_layout.js` also
  gives the distance between their centre lines, and Havok reports any touch.
- `dual_arm_layout.js`, `cooperative_motion.js` and `task_state_machine.js` do
  not depend on Babylon.js or Havok. `kinematics.js` and
  `inverse_kinematics.js` are copies from the Pick and Place sample. This
  sample steps physics at **240 Hz**.

Auto Demo runs five stages in 131 s and starts again:

| Stage | What happens | Result |
|:--|:--|:--|
| 1. Handover | The baton of 1 kg goes from the tray of arm A to the tray of arm B, 1.6 m away, without being set down | Done in 40.8 s. Between the lift and the setting down the baton is 0.17 m above the trays or more. Both grippers are on it for 0.46 s. It slips 0.6 and 0.9 mm in the two grips and stands 1.3 mm from its place |
| 2. Carry together | The bar of 3 kg is lifted 0.28 m, carried 0.30 m across, turned 20 deg to each side, tilted by 8 deg and put back on its stands | Done in 24.3 s. The bar is 4.7 mm and 0.27 deg from its plan at most, slips 1.3 mm in each gripper and lies 1.3 mm from where it lay |
| 3. One arm alone | Arm A lifts its end of the bar alone | The bar turns in its grip, with its other end still on the stand. At 8 deg, after 4.6 s, the program fails |
| 4. Out of sync | The same as stage 2 with arm B 0.3 s behind the plan | The bar slips 36 mm in the grippers. The program still comes to its end, and the bar lies on its stands |
| 5. Pull apart | Both hold the lifted bar, and their grippers are asked to be 60 mm farther apart | The grippers part by 29.7 mm, and the fingers slide 19 mm on the bar in each gripper. The other 30.3 mm are the two arms giving way: each tool is 19 mm from its command |

What a late arm costs, with the program of stage 2:

| Arm B behind the plan | 0 s | 0.15 s | 0.30 s | 0.45 s |
|:--|:--|:--|:--|:--|
| Largest slip of the bar in a gripper | 1.3 mm | 10.0 mm | 36.4 mm | 66.0 mm |

With Auto Demo off, **Run Program** runs the program of the chosen scenario.
The grip force of the fingers, the mass of the bar and the time that arm B is
late can be set. With a grip force of 5 N the fingers slide up on the bar,
and the bar stays on its stands.

Things to know:

- A velocity motor of Havok gives way under load, and the servo of a joint
  has no integral part. The tool of arm B, level and 1.55 m from its base, is
  8.9 mm from its command with an empty gripper, 15.8 mm with the baton and up
  to 23.9 mm while it carries it. When arm A lets go, the baton sinks by 17 mm.
  A tool counts as arrived within 25 mm of its command and below 0.02 m/s.
- In stage 5 each arm gives about 15 mm under the friction of its two fingers,
  which is the most that the fingers can pass on. An arm with force control
  would give way on purpose, and the fingers would not slide. That is the
  Impedance Control sample of the roadmap.
- In stage 4 the program comes to its end although the bar has slipped. The
  fingers hold a bar that has moved in them as well as before; only its place
  in the grippers is no longer the planned one.
- The elbow does not bend beyond 135 deg, so what an arm holds with a level
  gripper at the height of the handover is no nearer than about 1.65 m to the
  axis of that arm. The handover is 1.8 m in front of arm B, and arm B carries the baton
  around itself at that distance. It lifts its open gripper off the baton
  upward, because there is no room to draw it back.
- The moves of the two arms are a program written by hand. Nothing plans a
  path around the other arm; the distance between the centre lines of the arms
  is measured and stays above 0.59 m.
- Only the floor takes shadows, and the lines of the collision shapes are
  drawn at 30%, as in the LiDAR Sensor sample.

**Pause** freezes physics, **Step** advances one 1/240 s tick, and **Reset**
restores the initial state and the Auto Demo.

```text
examples/
  babylonjs/
    havok/
      dual_arm_robot/
        index.html
        index.js
        dual_arm_layout.js
        cooperative_motion.js
        task_state_machine.js
        kinematics.js
        inverse_kinematics.js
```

## Validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Layout | Distances between segments that can be worked out by hand; the two links end where the shoulder and elbow angles are meant to put them; arm A turned by 180 deg; the handover and the tray of arm B 1.8 m from arm B |
| Rotations | The quaternions of the plan are those of Babylon.js: products, rotated vectors and rotations from two axes agree within 3e-8 |
| Plan of the bar | For six poses of the bar the two grasps lie on the bar, 1.0 m apart (plus the stretch), with the fingers across it. A move starts and ends at its poses and stays within 0.25 m/s and 25 deg/s |
| Programs in reach | Every tool pose of the five programs is reached along its straight line within the joint limits: 10, 22, 2, 22 and 14 poses. Each program ends with a check, and in the handover arm A opens after arm B has gripped and after the check of both grips |
| Program runner | Steps in order; marks and checks take no time; a check that does not hold, trouble and a step of more than 15 s end the program with their reason |
| Cell at rest | Tools 3.5 and 8.9 mm from their start poses; 29 bodies and 20 joints, none of them on the baton or the bar, which are dynamic bodies of 1 and 3 kg |
| Handover | Done in 40.8 s. The baton is 0.171 m above the trays or more on its way, both grippers are on it for 0.46 s, it slips 0.6 and 0.9 mm, sinks 16.9 mm when arm A lets go and stands 1.3 mm from its place, upright. The arms do not touch and stay 0.59 m apart |
| Repeatable handover | The same program again takes the same time and ends in the same place within 0.001 mm |
| Let go too early | The same program without the grip of arm B: the baton falls, and the program fails with "The baton fell" |
| Carry together | Done in 24.3 s. Yaw -20.06 to 20.07 deg, tilt 8.01 deg. The bar is 4.7 mm and 0.27 deg from its plan at most, slips 1.3 mm in each gripper and ends 1.3 mm from its rest |
| One arm alone | Fails after 4.6 s with "The bar turned in the grip of arm A", at 8.0 deg, with the other end still on its stand |
| Weak grip | 5 N per finger: fails with "Arm A lost the bar", and the bar stays on its stands |
| Out of sync | Arm B late by 0, 0.15, 0.30 and 0.45 s: the bar slips 1.3, 10.0, 36.4 and 66.0 mm in a gripper. All four programs come to their end |
| Pull apart | Asked 60 mm: the grippers part by 29.7 mm, the fingers slide 19.2 and 19.3 mm, and the tools are 19.4 mm from their commands (5.1 mm before the pull) |
| Arms touch, and out of reach | Two tools sent to the same place: "The arms touched each other". A pose 2.8 m away: "Arm A cannot reach its pose" |
| Pause and Step | Paused physics did not advance; a step is one tick |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Auto Demo loop | The five stages in 131 s: done, done, the bar turned in the grip of arm A, done, done. The arms never touch |
| Physics shapes and reset | The physics viewer draws each of the 29 bodies; 10 resets through the five scenarios restored the same object counts, and Reset restores the default settings |
| Real-time run | 62 s with the render loop: stage 1 was done and stage 2 was 17.7 s into its program, without console errors. Simulated time kept pace with the clock |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/dual_arm_robot/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/dual_arm_robot/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/dual_arm_robot/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/dual_arm_robot/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/dual_arm_robot.js')).runDualArmRobotTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/dual_arm_robot.js')).runDualArmRobotTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/dual_arm_robot.js')).runDualArmRobotTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/dual_arm_robot.js')).runDualArmRobotTests();
```

[Back to the list of samples](../../README.md#samples)
