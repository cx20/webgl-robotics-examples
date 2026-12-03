# Cartesian Robot (3 DOF)

[<img src="../../assets/screenshot/cartesian_robot.jpg" width="480" alt="Cartesian Robot (3 DOF)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/cartesian_robot/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/cartesian_robot/) | [`examples/babylonjs/havok/cartesian_robot/`](../../examples/babylonjs/havok/cartesian_robot/) | [`tests/cartesian_robot.js`](../../tests/cartesian_robot.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/cartesian_robot/) | [`examples/threejs/physx/cartesian_robot/`](../../examples/threejs/physx/cartesian_robot/) | [`tests/threejs-physx/cartesian_robot.js`](../../tests/threejs-physx/cartesian_robot.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/cartesian_robot/) | [`examples/playcanvas/ammojs/cartesian_robot/`](../../examples/playcanvas/ammojs/cartesian_robot/) | [`tests/playcanvas-ammojs/cartesian_robot.js`](../../tests/playcanvas-ammojs/cartesian_robot.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/cartesian_robot/) | [`examples/rhodonite/rapier/cartesian_robot/`](../../examples/rhodonite/rapier/cartesian_robot/) | [`tests/rhodonite-rapier/cartesian_robot.js`](../../tests/rhodonite-rapier/cartesian_robot.js) |

A gantry with three linear axes runs a program in G-code and draws its path on
a plate. The kinematics of such a machine are trivial: the positions of the
axes are the position of the tool. The subject is how the tool is led along a
path, and how well it follows.

- **Machine.** The bridge runs along Y on two rails, the carriage along X on
  the bridge, and the slide with the nozzle along Z on the carriage: 600 x 400
  x 120 mm of travel. Each axis is a Havok joint with a motor of limited force.
  The Y motor moves 9 kg with 60 N, the X motor 3 kg with 30 N, and the Z motor
  lifts 1 kg with 30 N.
- **G-code.** `gcode_parser.js` reads G0, G1, G2 and G3 with I and J, G4, G61,
  G64, M3, M5, M2 and F, with comments and line numbers. A text with a mistake
  is not run: every mistake is listed with its line, such as a target beyond
  the travel, an arc whose end is not on its circle, or a move without a feed.
- **Rapid, line and arc.** In a rapid move (G0) every axis runs on its own
  trapezoid of speed, so the axes arrive one after the other and the path has a
  bend. In a line (G1) or an arc (G2, G3) the axes move together: the tool
  follows the path on one trapezoid of speed, inside the speed and the
  acceleration of every axis. An arc of the radius R is also no faster than
  sqrt(0.6 a R), for the acceleration toward its centre.
- **Corners.** Where two moves meet in one direction the tool passes at speed.
  At a corner it stops (G61), or the corner between two lines is rounded (G64 P)
  by an arc that stays within P of the two lines, and the tool passes at the
  speed of that arc. `motion_planner.js` looks ahead along the whole path, so
  the tool never enters a move faster than it can brake.
- **Servo.** The speed command of an axis is the planned speed of the coming
  step, the feed-forward, plus 20 /s times the position error. With it an axis
  follows its command within 0.12 mm. Without it an axis lags by speed / 20 /s,
  10 mm at 200 mm/s, and a circle comes out smaller.
- **Alarm.** A program stops with an alarm when an axis is more than 30 mm
  behind its command, and the axes then hold where they are.
- **Drawing.** While the valve is open (M3) and the nozzle is within 3 mm of
  the plate, the tool draws. The grey lines are the programmed path, dashed
  for rapid moves. The charts show the speed of the tool point, planned and
  measured, and how far each axis is behind its command.
- `gcode_parser.js`, `motion_planner.js` and `cartesian_programs.js` do not
  depend on Babylon.js or Havok. `time_chart.js` is a copy from the Conveyor
  Belt sample.

Auto Demo runs five stages in 40 s and starts again:

| Stage | What happens | Result |
|:--|:--|:--|
| 1. Rapid move and straight line | From X50 Y60 to X550 Y340 with G0, and back with G1 | G0: 1.13 s, up to 93 mm beside the straight line. G1: 1.25 s, within 0.03 mm of it |
| 2. A circle of 24 lines | The same polygon with a stop at every corner (G61) and as a continuous path (G64 P1) | G61: 3.55 s, within 0.13 mm of the path. G64: 1.76 s at an even 300 mm/s, within 0.72 mm |
| 3. Circle test | A circle of 60 mm at 300 mm/s, without and with feed-forward | Without: the axes lag and draw a radius of 58.35 mm, as the equation of the servo says. With: 60.00 mm |
| 4. A gasket of lines and arcs | An outline with round corners, a bore and two bolt holes | Drawn in 7.5 s within 0.14 mm of the path: 250 mm/s on the outline, 180 mm/s on the bolt holes of 18 mm |
| 5. A motor that is too weak | The Y motor has 10 N; 9 kg at 3 m/s^2 need 27 N | Alarm within half a second, with the Y axis 31 mm behind its command |

With Auto Demo off:

- The text of every program is in the editor. It can be changed or replaced,
  and **Run Program** runs it; the same button stops a program, and the tool
  then slows down on its path within 0.25 s.
- **Rapid Move to X Y Z** moves the tool, and a target beyond the travel is
  refused.
- The force of the Y motor and the feed-forward can be set. 30 N move the
  bridge, and 10 N end in the alarm.

Things to know:

- Nothing of the machine touches anything, and the nozzle stays above the
  plate. The physics are the masses on the axes, the forces of the motors, the
  weight on the Z axis and the joints. The tool point is within 0.1 mm of where
  the positions of the axes put it.
- Rounding pays where the turn is small. The polygon of 24 lines takes half the
  time as a continuous path. A square of 100 mm takes 1.68 s both ways with
  G64 P2: the small arc of a sharp corner is slow.
- G0 draws in stage 1, with the valve open, to show its path. A real program
  would not do that.
- The limit of 30 mm for the alarm is wide: a rapid move without feed-forward
  lags by 25 mm.
- Not read: G91, arcs with R, arcs that change Z, and planes other than XY.

**Pause** freezes physics, **Step** advances one 1/240 s tick, and **Reset**
restores the initial state.

```text
examples/
  babylonjs/
    havok/
      cartesian_robot/
        index.html
        index.js
        gcode_parser.js
        motion_planner.js
        cartesian_programs.js
        time_chart.js
```

## Validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| G-code | A program with every code that is read gives the moves, feeds, arcs, waits and valve states that it says, with its line numbers. 18 kinds of mistake are reported with their line, and several mistakes of one text together. The 145 lines of the demo programs have none |
| Plans | A trapezoid of speed has the time and the speeds of its equations. A rapid move of 500 x 280 mm takes 1.125 s, and its Y axis arrives 0.40 s before its X axis. The line back takes 1.255 s. A feed above the speed of an axis is cut down. An arc of 18 mm runs at 180 mm/s. A square has a stop at every corner with G61, and is rounded by 2.00 mm with G64 P2. Every demo program stays inside the speed and the acceleration of every axis (shares of 1.000) |
| Machine at rest and axes | The axes rest within 0.02 mm of home. Four rapid moves to the ends of the travel put the nozzle where X, Y and Z say, and the tool point is within 0.09 mm of the axis positions. The bodies weigh 6, 2 and 1 kg |
| Physics shapes | The physics viewer draws each of the 4 bodies at 97% of its size or more |
| Rapid move and line | G0: drawn in 1.125 s, up to 93.4 mm beside the straight line. G1: 1.254 s, within 0.03 mm of it. The axes follow within 0.02 mm. The tool draws 1 mm above the plate, and the sheet shows ink on the lines and none beside them |
| Corners | G61: a stop at every corner, 3.55 s, within 0.13 mm of the path. G64 P1: 1.76 s, never below 299 mm/s once at speed, within 0.72 mm |
| Circle test | Without feed-forward the axes draw a radius of 58.349 mm; R g / abs(exp(i w dt) - 1 + g) with g = 20 /s * dt gives 58.352 mm. With feed-forward 60.000 mm. The tool point draws 58.46 and 60.03 mm |
| Gasket | Done in 10.4 s, 7.5 s of it drawing, within 0.14 mm of the path; four closed lines; 250 mm/s on the outline and the bore, 180 mm/s on the bolt holes |
| Alarm | From home with 10 N, the Y axis is 31.4 mm behind after 0.44 s: alarm in line 3, and the axes hold. By hand the same program runs with 60 N and with 30 N, and 10 N end in an alarm that is counted |
| Editor and manual moves | A text with two mistakes is not run, and both are listed. A text of one's own runs and draws. Clear Plate, Rapid Move and its refusal work. Stop Program brings the tool to rest in 0.25 s within 0.3 mm of its path. Without feed-forward a line at 200 mm/s lags by 10.0 mm |
| Pause and Step | Paused physics did not advance; Step advanced one tick; the manual controls are disabled during the Auto Demo |
| Auto Demo loop | The eight runs of the five stages in 40.5 s, without an alarm other than the one of stage 5; the next loop starts with the motor and the feed-forward as they were |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Ten simulated minutes | 15 loops without an alarm that should not be; the tool within 0.72 mm of its paths, the axes within 0.12 mm of their commands with feed-forward; no object left behind |
| Reset | 20 repeats restored the same object counts and the default settings |
| Real-time run | 52 s with the render loop: one loop and the start of the next, with the same times as the stepped test and without console errors. Simulated time kept pace with the clock |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/cartesian_robot/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/cartesian_robot/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/cartesian_robot/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/cartesian_robot/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/cartesian_robot.js')).runCartesianRobotTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/cartesian_robot.js')).runCartesianRobotTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/cartesian_robot.js')).runCartesianRobotTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/cartesian_robot.js')).runCartesianRobotTests();
```

[Back to the list of samples](../../README.md#samples)
