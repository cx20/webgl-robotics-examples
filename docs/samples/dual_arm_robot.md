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
and they carry a bar together. In the versions with Havok, PhysX and Ammo.js
they also feel the forces in their wrists and give way to them: to each other,
and to a push on the bar. The Rapier version has stages 1 to 5; why is told
[below](#why-the-rapier-version-stops-at-stage-5). The numbers on this page are
those of Havok unless it says otherwise.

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
- **What does not agree shows as slip.** In stages 1 to 5 the arms are driven
  in position only and do not give way to each other on purpose. Where the two
  do not move as one, the fingers slide on the bar. Three stages show this: one
  arm alone, arm B late, and the two grippers pulling apart.
- **Giving way (stages 6 to 8, not with Rapier).** The arms are still driven in position,
  and `force_yielding.js` moves the positions that they are given (admittance
  control). The joint between the last link and the hand is the force sensor of
  the wrist: the page reads from the engine the force and the moment that this
  joint passed on in the last step. Less the weight of the hand, that is what the arm
  puts on the bar.
  - *To each other.* Half of the difference of the two hands, less what turns
    the bar, is a pull, a shear and a twist that moves nothing. The hands give
    way to it like a mass with a damper and no spring, 4 kg and 120 N s/m for
    forces, 0.5 kg m^2 and 60 N m s/rad for moments, until it is gone.
  - *To a push.* The sum of the two hands, less the weight of the bar and what
    the plan needs to speed it up, is the push. The bar gives way like a mass
    on a spring and a damper: 200 N/m and 60 N m/rad, with a damping ratio of
    1. The spring works on where the hands are by the joint angles, not on
    where they were told to be, so it also takes out the sag of the arms.
  - *The bar is weighed.* The arms are not told its mass. After the lift the
    two wrists weigh it for 0.5 s.
  - *A push* is a force that the page puts on the body of the bar. The blue
    arrow, the pale bar where the plan has it and the signs are drawn only.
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

Auto Demo runs eight stages in 223 s and starts again (stages 1 to 5 in 131 s in the Rhodonite version):

| Stage | What happens | Result |
|:--|:--|:--|
| 1. Handover | The baton of 1 kg goes from the tray of arm A to the tray of arm B, 1.6 m away, without being set down | Done in 40.8 s. Between the lift and the setting down the baton is 0.17 m above the trays or more. Both grippers are on it for 0.46 s. It slips 0.6 and 0.9 mm in the two grips and stands 1.3 mm from its place |
| 2. Carry together | The bar of 3 kg is lifted 0.28 m, carried 0.30 m across, turned 20 deg to each side, tilted by 8 deg and put back on its stands | Done in 24.3 s. The bar is 4.7 mm and 0.27 deg from its plan at most, slips 1.3 mm in each gripper and lies 1.3 mm from where it lay |
| 3. One arm alone | Arm A lifts its end of the bar alone | The bar turns in its grip, with its other end still on the stand. At 8 deg, after 4.6 s, the program fails |
| 4. Out of sync | The same as stage 2 with arm B 0.3 s behind the plan | The bar slips 36 mm in the grippers. The program still comes to its end, and the bar lies on its stands |
| 5. Pull apart | Both hold the lifted bar, and their grippers are asked to be 60 mm farther apart | The grippers part by 29.7 mm, and the fingers slide 19 mm on the bar in each gripper. The other 30.3 mm are the two arms giving way: each tool is 19 mm from its command |
| 6. Pull apart, giving way | Stage 5 again, and the hands give way to each other | The hands pull with 18 N at most and 0.2 N at the end, against 31 N without giving way. The grippers part by 0.3 mm, and the fingers slide 4.1 mm |
| 7. Out of sync, giving way | Stage 4 again, arm B 0.3 s late, and the hands give way to each other | The bar slips 6.5 mm in the grippers, against 37 mm without giving way |
| 8. Push the bar | The bar is lifted and weighed. 20 N across, down and along, and 12 N at 0.6 m from its middle | Weighed: 2.99 kg. The hands give way by 99.98, 100.03 and 99.97 mm, which is 20 N / 200 N/m, and the bar comes back within 0.2 mm. The push at one end turns the hands by 0.1193 rad; 12 N x 0.6 m / 60 N m/rad is 0.1200 rad |

What a late arm costs, with the program of stage 2:

| Arm B behind the plan | 0 s | 0.15 s | 0.30 s | 0.45 s |
|:--|:--|:--|:--|:--|
| Largest slip of the bar in a gripper | 1.3 mm | 10.0 mm | 36.4 mm | 66.0 mm |
| The same with the weak gravity of stage 7 | | 9.2 mm | 36.8 mm | 63.5 mm |
| The same when the hands give way to each other | | 3.3 mm | 6.5 mm | 19.4 mm |

With Auto Demo off, **Run Program** runs the program of the chosen scenario.
The grip force of the fingers, the mass of the bar and the time that arm B is
late can be set. With a grip force of 5 N the fingers slide up on the bar,
and the bar stays on its stands.

In the versions with stages 6 to 8 the scenario **Push it yourself** (not in the Auto Demo)
holds the bar for 60 s, and three sliders push it with up to 20 N along each
axis. Another slider sets the spring, from 100 to 2000 N/m. The sliders push
only while the bar hangs on its spring. Bars of 1 and 8 kg on 100 and 2000 N/m,
pushed with 20 N along all axes at once in four directions one after another,
came back to their stands with Havok and PhysX. When the pushes jump like that the
bar slips up to 21 mm in the fingers with Havok and 7 mm with PhysX. The grip
of Ammo.js holds less: there a bar of 3 kg slips up to 21 mm, bars of 5 and 6 kg
slip 23 to 61 mm and come back, and a bar of 8 kg turns in the gripper of arm A, and
the program fails. With 8 kg it fails too when 20 N push along one axis at a
time, one after another, on 200 N/m.

The same control with the same settings in the three engines:

| Measured | Havok | PhysX | Ammo.js |
|:--|:--|:--|:--|
| An empty hand of 8.829 N on the wrist | 8.822 N | 8.827 N | 8.829 N |
| Bars of 1, 3 and 8 kg, weighed | 0.994, 2.987, 7.986 kg | 1.000, 3.001, 8.008 kg | 1.000, 3.000, 8.003 kg |
| Pulled 60 mm apart: slip without and with giving way | 19.8 and 4.1 mm | 13.8 and 0.2 mm | 14.0 and 2.7 mm |
| Arm B 0.15 s late: slip without and with giving way | 9.2 and 3.3 mm | 23.9 and 1.7 mm | 18.9 and 11.5 mm |
| Arm B 0.3 s late: slip without and with giving way | 36.8 and 6.5 mm | 47.1 and 6.1 mm | 42.1 and 27.5 mm |
| Arm B 0.45 s late: slip without and with giving way | 63.5 and 19.4 mm | 71.1 and 17.4 mm | 72.6 and 40.3 mm |
| 20 N across, down and along on 200 N/m (100 mm): the hands | 99.98, 100.03, 99.97 mm | 99.97, 99.92, 99.97 mm | 99.97, 99.98, 99.97 mm |
| The same: the bar | 116.7, 101.3, 111.1 mm | 103.3, 99.8, 99.8 mm | 104.0, 100.3, 100.8 mm |
| 12 N at 0.6 m from the middle (0.120 rad): the hands | 0.1193 rad | 0.1188 rad | 0.1177 rad |
| How near the bar comes back after the pushes along the axes | 0.14 mm | 0.92 mm | 0.76 mm |
| Largest slip in the whole push program | 4.0 mm | 4.7 mm | 21.1 mm |

Things to know:

- A velocity motor of Havok gives way under load, and the servo of a joint
  has no integral part. The tool of arm B, level and 1.55 m from its base, is
  8.9 mm from its command with an empty gripper, 15.8 mm with the baton and up
  to 23.9 mm while it carries it. When arm A lets go, the baton sinks by 17 mm.
  A tool counts as arrived within 25 mm of its command and below 0.02 m/s.
- In stage 5 each arm gives about 15 mm under the friction of its two fingers,
  which is the most that the fingers can pass on. Stage 6 shows the same pull
  with arms that give way on purpose.
- **The bar goes farther than the hands know (stage 8).** By the joint angles
  the hands give way by 100 mm. The bar goes 116.7 mm across, 101.3 mm down and
  111.1 mm along. The joints and links of Havok give a little in directions that
  a joint angle does not show, and the bar slips up to 4 mm in the fingers. In
  position control the same 20 N move the bar by 15, 1.3 and 6 mm.
- **Stages 6 to 8 have the weak gravity of the Impedance Control sample (Havok
  only).** Havok
  takes speed from what moves slowly in a joint or a contact, in proportion to
  the gravity of its world. A bar that was pushed stopped 7 to 8 mm short of
  its plan, and the wrists felt a push of 1 N that nobody gave. So the world has
  9.81e-6 m/s^2, and every body takes gravity a million times over. The wrists
  read better with it too: an empty hand of 8.83 N reads 8.91 to 9.06 N with the
  usual gravity and 8.82 N with the weak one. It does not decide the
  comparison: with it, but without giving way, the bar slips 36.8 mm behind the
  late arm and 19.8 mm in the pull.
- **Too little damping shakes the wrists (Havok).** The arms swing at about 5 Hz when
  the hands twist against each other. With a twist damper of 15 N m s/rad the
  lift did not come to its end, with 30 it still swung, and with 60 it rests.
  With the usual gravity 15 seemed to be enough: what Havok takes from slow
  bodies had hidden the shaking. The spring of stage 8 needs a virtual inertia
  too: with 1 kg m^2 the arms shook and the bar turned in the grippers, with
  1.5 they did not, and it has 3. PhysX has other limits; see its
  [notes](../engines/threejs-physx.md).
- **Giving way makes a heavy bar bounce longer (Havok).** After the lift the
  arms bounce at about 4.5 Hz. With a bar of 8 kg the bar goes up and down by
  1.0 mm in the first second and by 0.07 mm in the fifth, and what the two
  wrists carry, step by step, by 7.8 and 1.9 N. When the hands do not give way
  to each other it is 0.45 and 0.03 mm, and 3.1 and 0.09 N.
- **The bar creeps in the fingers of Ammo.js.** A bar of 3 kg that is pushed with
  12 N at one end slides 4 to 5 mm a second in the plane of the finger pads,
  while the fingers stand still, whether the arms give way or not. Of the
  21 mm of slip in stage 8, 14 mm come while the bar is pushed there and
  comes back. More solver iterations (400 and 800 instead of 200) or a grip
  of 60 N did not help, and the cause was not found. For the same reason
  giving way helps less in stage 7. A bar of 8 kg sinks by 0.5 mm in a second
  and slips 56 mm in the push program, which still comes to its end. The test of
  the PlayCanvas version allows more slip than the other two.
- In stage 7 the arms do not bring the late arm back in time. They only stop
  working against each other: the bar goes about halfway between the two plans.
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
        force_yielding.js      (not in the Rapier version)
        task_state_machine.js
        kinematics.js
        inverse_kinematics.js
```

### Why the Rapier version stops at stage 5

Stages 6 to 8 were tried with Rapier in a copy of the sample, with the same
`force_yielding.js` and the same settings. The wrists can be read there too,
but giving way does not work in every stage. The sample was left as it is.

- **Reading the wrist.** Rapier has no function for the force of a joint, but
  the impulses are in what it writes when the joints are serialized (0.017 ms
  each time). They are those of the last substep only, and of equations that
  the solver has made independent of each other, which has to be undone.
  10 N and 7 N m put on a hand then read 9.99 N and 7.002 N m.
- **The solver setting would have to change.** With the 32 substeps of 12
  iterations of the sample the last substep swings: an empty hand of 8.8 N
  reads -12 to 34 N. With 8 x 48 it reads 6.4 to 11.2 N, and with 4 x 96 7.9 to
  9.7 N. All 19 checks of stages 1 to 5 pass with both, but the bar slips 13.0
  and 14.1 mm in the shared carry instead of 11.3 mm.

| Measured in the trial with 8 x 48 | Without giving way | Giving way |
|:--|:--|:--|
| Bars of 1, 3 and 8 kg, weighed in stage 8 | | 0.986, 3.003, 8.010 kg |
| Pulled 60 mm apart: slip | 22.2 mm | 0.3 mm |
| 20 N across, down and along on 200 N/m (100 mm): the hands | | 99.91, 99.92, 100.00 mm |
| 12 N at 0.6 m from the middle (0.120 rad): the hands | | **0.073 rad** |
| Arm B 0.15 s late: slip | 24.8 mm | **42.8 mm** |
| Arm B 0.3 s late: slip | 46.2 mm | 42.4 mm |
| Arm B 0.45 s late: slip | 64.2 mm | 41.0 mm |

- **A push at one end turns the bar too little.** The contacts of the fingers do
  not pass on the whole moment. With a single substep of 384 iterations the
  bar stood still, only the four fingers touched it, and 5.3 of 7.2 N m came to
  the wrists. With several substeps the last one alone does not show the whole
  moment either: with the arms held in position 6.5 of 7.2 N m with 8 substeps
  and 7.1 with one.
- **Stage 7 gets worse for a small delay.** Even without any delay the hands
  move about 80 mm apart while the bar is turned and tilted, and the bar slips
  40 to 45 mm (13.0 mm without giving way). It is the same with 1 to 8 substeps. The cause was not found.

## Validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Layout | Distances between segments that can be worked out by hand; the two links end where the shoulder and elbow angles are meant to put them; arm A turned by 180 deg; the handover and the tray of arm B 1.8 m from arm B |
| Rotations | The quaternions of the plan are those of Babylon.js: products, rotated vectors and rotations from two axes agree within 3e-8 |
| Plan of the bar | For six poses of the bar the two grasps lie on the bar, 1.0 m apart (plus the stretch), with the fingers across it. A move starts and ends at its poses and stays within 0.25 m/s and 25 deg/s |
| Programs in reach | Every tool pose of the programs is reached along its straight line within the joint limits: 10, 22, 2, 22 and 14 poses for stages 1 to 5, 14, 22 and 10 for stages 6 to 8. Each program ends with a check, and in the handover arm A opens after arm B has gripped and after the check of both grips |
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
| Auto Demo loop | The eight stages in 223 s: done, done, the bar turned in the grip of arm A, and five times done. The arms never touch |
| Law of giving way | For 20 poses of the bar, pushes, moments, pulls and twists by chance are found in the readings of the wrists within 1e-14. A push on the law alone follows a mass of 14.8 kg on a spring with a damping ratio of 1 within 0.22 mm |
| Wrists as scales | An empty hand weighs 8.82 N (0.9 kg is 8.83 N). Bars of 1, 3 and 8 kg are weighed as 0.994, 2.987 and 7.986 kg. While the hands give way, and four seconds after the lift, the force stays within 0.5 N (smoothed over 0.05 s) and the bar within 0.3 mm. The level hand of arm B turns its wrist with -1.678 N m (-1.648 N m by its weight and lever) |
| Push the bar | 20 N across, down and along: 99.98, 100.03 and 99.97 mm. On the way down the hands are within 0.15 mm of a mass on a spring. The bar comes back within 0.15 mm, slips 4.0 mm at most, and turns by 6.7 degrees when it is pushed at one end |
| Giving way to each other | Pulled 60 mm apart: the grippers part by 0.3 mm instead of 29.8 mm, and the bar slips 4.1 mm instead of 19.8 mm. Arm B late by 0.15, 0.30 and 0.45 s: 3.3, 6.5 and 19.4 mm instead of 9.2, 36.8 and 63.5 mm. Both are compared in the same world |
| Soft, stiff and by hand | 20 N down on 100 and 2000 N/m: 199.3 and 10.01 mm. 20 N along all three axes at once, four ways, on 100 N/m: 200 mm along each within 0.2 mm, and the bar goes back on its stands |
| Physics shapes and reset | The physics viewer draws each of the 29 bodies; 10 resets through the scenarios restored the same object counts, and Reset restores the default settings |
| Real-time run | 45 s from the start of stage 8 with the render loop, in step with the clock: stage 8 was done and stage 1 was 3.7 s in, without console errors. An earlier run of 62 s from the start: stage 1 was done and stage 2 was 17.7 s into its program, without console errors. Simulated time kept pace with the clock |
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
