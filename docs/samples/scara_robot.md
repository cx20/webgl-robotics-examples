# SCARA Robot (4 DOF)

[<img src="../../assets/screenshot/scara_robot.jpg" width="480" alt="SCARA Robot (4 DOF)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/scara_robot/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/scara_robot/) | [`examples/babylonjs/havok/scara_robot/`](../../examples/babylonjs/havok/scara_robot/) | [`tests/scara_robot.js`](../../tests/scara_robot.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/scara_robot/) | [`examples/threejs/physx/scara_robot/`](../../examples/threejs/physx/scara_robot/) | [`tests/threejs-physx/scara_robot.js`](../../tests/threejs-physx/scara_robot.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/scara_robot/) | [`examples/playcanvas/ammojs/scara_robot/`](../../examples/playcanvas/ammojs/scara_robot/) | [`tests/playcanvas-ammojs/scara_robot.js`](../../tests/playcanvas-ammojs/scara_robot.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/scara_robot/) | [`examples/rhodonite/rapier/scara_robot/`](../../examples/rhodonite/rapier/scara_robot/) | [`tests/rhodonite-rapier/scara_robot.js`](../../tests/rhodonite-rapier/scara_robot.js) |

A SCARA arm takes parts from a feeder with a suction cup and puts them on a
pallet. Its shoulder and its elbow turn about vertical axes, a quill moves the
tool up and down, and the tool turns about the quill. The arm has the link
lengths, joint ranges, speeds and efforts of `scara.urdf` in the URDF Loader
sample. There the subject is the loader; here it is the arm.

- **Two arm forms.** The arm reaches a point with its elbow to one side or to
  the other: as a "righty", with a positive elbow angle, or as a "lefty", with a
  negative one. `scara_kinematics.js` gives both solutions in closed form. The
  lines over the table are the edges of the reach in the two forms, from 0.241
  to 0.750 m from the shoulder axis.
- **PTP and LIN.** In a PTP move every joint goes straight to its target on one
  quintic time law, the slowest joint sets the time, and the tool point follows
  a curve. In a LIN move the tool point follows a straight line, and the inverse
  kinematics gives the joints for every step. The time of a line is that of the
  tool point at 1 m/s and 8 m/s^2, made longer until no joint exceeds its speed
  or its acceleration: a line that passes the shoulder closely is slow. A LIN
  move keeps the arm form. Only a PTP move changes it, and the arm swings
  through its stretched position to do so.
- **Tool rotation.** The yaw of the tool is the sum of the shoulder, elbow and
  tool angles, so the fourth joint turns against the first two and a part keeps
  its direction on the way. The parts lie along X on the feeder and along Z on
  the pallet: the tool turns them by 90 deg while it carries them.
- **Suction cup.** The cup stops 5 mm above a part, and the vacuum draws the
  part up against it. The holding force is `pressure * cup area * efficiency`,
  5.7 N at 5 kPa with a cup of 40 mm. Havok applies it to the part and the
  opposite force to the cup. Nothing else joins the two: the friction of the cup
  carries the part sideways and turns it, and a part that needs more force than
  the vacuum has comes off.
- **Programs.** A robot program is a list of steps: a move, the vacuum on or
  off, a wait, or a mark for a measurement. `scara_programs.js` holds the cell
  and the programs, and `task_state_machine.js` runs them. A move ends when the
  tool has arrived; a step fails when the move is not possible, when the tool
  does not arrive, when the cup does not seal, or when a carried part leaves
  the cup.
- **Joints.** Each joint is a Havok velocity motor inside the effort of the
  joint. Its command is the rate of the planned move plus 20 /s times the
  position error. This sample steps physics at **240 Hz**.
- `scara_kinematics.js`, `scara_trajectory.js`, `scara_programs.js` and
  `task_state_machine.js` do not depend on Babylon.js or Havok.

Auto Demo runs five stages, 75 s in all, and starts again with the parts back
on the feeder:

| Stage | What happens | Result |
|:--|:--|:--|
| 1. Palletise with PTP moves | Six parts go from the feeder to the pallet and are turned by 90 deg | 21.2 s. The tool point is up to 119 mm beside the straight line. The parts lie within 1.5 mm and 0.01 deg of their places |
| 2. Back to the feeder on straight lines | The same six parts go back with LIN moves | 24.3 s. The tool point stays within 1.2 mm of the line. The parts lie within 0.8 mm of their places |
| 3. One point, two arm forms | The tool goes to point A as a righty and as a lefty, on a straight line to point B, and becomes a righty again | The tool points of the two forms are 2.3 mm apart |
| 4. Standard cycle 25-300-25 mm | A part of 0.15 kg is carried 25 mm up, 300 mm across and 25 mm down, and back, five times | 1.89 s a cycle, 1.77 s of it planned moves. The part slips 0.01 mm on the cup |
| 5. A part that is too heavy | The arm tries to lift a part of 1 kg: 9.8 N against 5.7 N | The part stays on the table, and the program fails as it should |

With Auto Demo off:

- **Run Program** runs one of the stages, and **Reset Parts** puts the parts
  back.
- **Move Tool** moves the tool to the target in the fields, as a PTP or a LIN
  move and in the arm form that is chosen. The line under the fields says
  whether the target is in reach, and if not, why. A move that is not possible
  is refused with its reason: a point out of reach, a straight line that leaves
  the reach on its way, or a LIN move into the other arm form.
- **Vacuum** and the pressure work at any time. 15 kPa hold with 17.0 N and
  lift the heavy part. 12 kPa hold with 13.6 N, more than its weight, and the
  part still comes off 15 mm above the table: the start of the lift needs
  1 kg * (9.81 + 5) m/s^2 = 14.8 N.

Things to know:

- The joints of Havok yield a little, as in the URDF Loader sample. The tool
  point hangs 1.4 to 3.6 mm below its command, depending on the pose, and that
  is why the same point is 2.3 mm apart in the two arm forms. During a fast
  move the tool point is up to 7.1 mm off its command.
- The robot has no camera. It takes a part where the part should be, so an
  error would add up from move to move. In one loop of the demo a part is moved
  up to three times and ends within 1.5 mm of its place.
- The table stops the cup. A move into the table ends as "The tool did not
  arrive", and the arm then holds where it is.
- The standard cycle is slow for a SCARA arm: the shoulder of `scara.urdf`
  turns at 2 rad/s at most.

**Pause** freezes physics, **Step** advances one 1/240 s tick, and **Reset**
restores the initial state.

```text
examples/
  babylonjs/
    havok/
      scara_robot/
        index.html
        index.js
        scara_kinematics.js
        scara_trajectory.js
        scara_programs.js
        task_state_machine.js
```

## Validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Kinematics | Forward and inverse kinematics agree within 1e-12 deg and m for 1680 poses in both arm forms. The reach is 0.241 to 0.750 m. A point too far, a point too near, a joint beyond its range and a tool angle in the 20 deg that the tool cannot turn to are refused with their reason |
| PTP and LIN moves | From a feeder place to a pallet place a PTP move takes 1.54 s and leaves the straight line by 145 mm; a LIN move takes 1.69 s and stays on it within 1e-15 m. Both keep every joint inside its speed and acceleration. A line of 0.5 m that passes the shoulder at 0.26 m takes 1.80 s, not the 0.94 s of the tool point alone. A line through the area that the arm cannot fold into is refused |
| Program runner | A move ends when the tool has arrived, the lift waits for a part on the cup, and the cup leaves only a part at rest. A lost part, a refused move and a tool that does not arrive end the program |
| Arm at rest and tool poses | At home the joints are within 0.02 deg of their command and the tool point hangs 2.8 mm low. Six poses in both arm forms are reached within 1.1 mm in the plan view, 2.2 mm in height and 0.001 deg of yaw |
| Physics shapes | The physics viewer draws each of the 17 bodies at 96% of the size of its mesh or more |
| Palletising | PTP: 21.2 s, tool point up to 119 mm beside the line, parts within 1.5 mm and 0.01 deg. LIN: 24.3 s, tool point within 1.2 mm of the line, parts within 0.8 mm. A part slips 0.2 mm on the cup; the tool is up to 7.1 mm off its command |
| Two arm forms | In both forms the tool is within 2 mm of points A and B in the plan view, with its yaw within 0.01 deg; the tool points of the two forms are 2.3 mm apart |
| Standard cycle | Five cycles of 1.89 s each, 1.77 s of it planned moves. The part moves up and down by 28.4 mm for a stroke of 25 mm: the arm sags by 2.0 mm at one end and 3.5 mm at the other, and the stroke overshoots by 1 mm. The part slips 0.01 mm and is put back within 2 mm of its place |
| Heavy part and vacuum | 5 kPa (5.7 N): the part of 1 kg stays within 2 mm. 12 kPa (13.6 N): it rises 15 mm and comes off. 15 kPa (17.0 N): it is lifted 78 mm and put back within 4 mm. With the vacuum off, a carried part falls |
| Manual moves | A point out of reach, a LIN move into the other arm form and a line through the middle are refused, and the arm does not move. The table stops the cup within 3 mm of its top; the move fails after 8 s, the arm holds, and it comes home again. The target fields, Move Tool and Home work |
| Buttons, Pause and Step | Run Program starts a stage and stops it; the manual controls are disabled during a program and during the Auto Demo; paused physics did not advance; Step advanced one tick |
| Auto Demo loop | The five stages in 75.4 s without a failure other than the heavy part; the next loop starts with the parts back on the feeder |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Ten simulated minutes | Seven loops and 104 parts put down without a failure; parts within 1.5 mm and 0.01 deg, 0.4 mm of slip, no object left behind |
| Reset | 20 repeats restored the same object counts and the default settings |
| Real-time run | 95 s with the render loop: one loop and the start of the next, with the same times and errors as the stepped test and without console errors. Simulated time kept pace with the clock |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/scara_robot/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/scara_robot/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/scara_robot/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/scara_robot/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/scara_robot.js')).runScaraRobotTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/scara_robot.js')).runScaraRobotTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/scara_robot.js')).runScaraRobotTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/scara_robot.js')).runScaraRobotTests();
```

[Back to the list of samples](../../README.md#samples)
