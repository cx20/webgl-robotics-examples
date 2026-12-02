# Fruit Sorting Robot

[<img src="../../assets/screenshot/fruit_sorting_robot.jpg" width="480" alt="Fruit Sorting Robot">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/fruit_sorting_robot/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/fruit_sorting_robot/) | [`examples/babylonjs/havok/fruit_sorting_robot/`](../../examples/babylonjs/havok/fruit_sorting_robot/) | [`tests/fruit_sorting_robot.js`](../../tests/fruit_sorting_robot.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/fruit_sorting_robot/) | [`examples/threejs/physx/fruit_sorting_robot/`](../../examples/threejs/physx/fruit_sorting_robot/) | [`tests/threejs-physx/fruit_sorting_robot.js`](../../tests/threejs-physx/fruit_sorting_robot.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/fruit_sorting_robot/) | [`examples/playcanvas/ammojs/fruit_sorting_robot/`](../../examples/playcanvas/ammojs/fruit_sorting_robot/) | [`tests/playcanvas-ammojs/fruit_sorting_robot.js`](../../tests/playcanvas-ammojs/fruit_sorting_robot.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/fruit_sorting_robot/) | [`examples/rhodonite/rapier/fruit_sorting_robot/`](../../examples/rhodonite/rapier/fruit_sorting_robot/) | [`tests/rhodonite-rapier/fruit_sorting_robot.js`](../../tests/rhodonite-rapier/fruit_sorting_robot.js) |

Fruit travel on a belt past a camera and under a delta robot. The robot grips each
good fruit with a suction cup while it moves with the belt, and puts it into the
bin of its kind. Undersized fruit stay on the belt and leave at its end.

- **Feed.** Apples, oranges and limes arrive in a fixed pseudo-random order, up to
  0.15 m either side of the centre line. One fruit in four is undersized.
- **Camera.** For every fruit that crosses the camera line, the camera reports the
  kind, the diameter, the lateral position and the belt travel at that moment. A
  fruit is accepted from 85% of the diameter of its kind.
- **Conveyor tracking.** The position of a fruit is the camera line plus the belt
  travel since then. Approach, descent and grip are planned relative to the belt,
  so the cup moves with the fruit, and a change of belt speed does not disturb it.
  A white ring on the belt shows where the controller expects its target fruit.
- **Scheduling.** The robot takes the fruit furthest along the belt that it can
  still grip inside the pick window, which is marked green on the near guide. A
  fruit that leaves the window before the robot is free passes unsorted, and the
  robot gives up a fruit that the belt carries out of reach during the approach.
- **Suction.** The cup has no collision shape. When its lip is on a fruit, suction
  holds the fruit with a fixed joint between platform and fruit. The cup can hold
  vacuum x lip area (30 mm diameter) x 0.9. It loses the fruit when the commanded
  acceleration of the tool needs more than that: weight and vertical inertia along
  the cup axis, and horizontal inertia through a friction of 0.8 at the lip.
- **Robot.** The robot is the delta robot of the Delta Robot sample, driven faster:
  1.2 m/s peak speed by default. Every move is a quintic, and a new move runs out
  the speed of the move before it within 0.15 s.
- **Belt.** The belt is the one of the Conveyor Belt sample. Its speed range starts
  at 0.12 m/s: below about 0.11 m/s a body on the belt lags it by a few mm/s in
  Havok, which a prediction from the belt travel cannot see.
- **Fruit do not roll.** Their rotational inertia is that of their mass at a
  radius of 1 m: 0.04 to 0.2 kg m^2, more than 1000 times that of the fruit. A
  sphere that is free to spin turns on the spot when the belt speed changes,
  instead of travelling with the belt.
- `sorting_controller.js` holds the feed, the classification, the suction model and
  the pick-and-place cycle. It does not depend on Babylon.js or Havok.

| Scenario | Belt speed | Tracking | Vacuum | What happens |
|:--|--:|:--|--:|:--|
| Normal | 0.15 m/s | On | 20 kPa | Every good fruit goes into the bin of its kind, in about 2.1 s per fruit |
| Fast belt | 0.40 m/s | On | 20 kPa | Fruit arrive faster than the robot can cycle, and about a third of the good fruit pass unsorted |
| No conveyor tracking | 0.15 m/s | Off | 20 kPa | The cup comes down about 86 mm behind the fruit, and every grip fails |
| Weak vacuum | 0.15 m/s | On | 5 kPa | The cup holds 3.2 N: it loses apples and oranges when the tool lifts off, and still sorts the limes |

Auto Demo runs the four scenarios in 76 s. Belt speed, fruit pitch, robot peak
speed, vacuum and conveyor tracking can be set by hand. **Pause** freezes physics,
**Step** advances one 1/240 s tick, and **Reset** restores the initial state.

```text
examples/
  babylonjs/
    havok/
      fruit_sorting_robot/
        index.html
        index.js
        sorting_controller.js
        delta_kinematics.js
```

## Validation

| Check | Result |
|:--|:--|
| Feed, classification and suction model | The feed repeats for a seed and mixes three kinds with 28% undersized fruit; size classes and holding forces match hand calculations |
| Fruit inertia | An angular impulse turned every fruit as its mass at a radius of 1 m does: 0.07 to 0.20 kg m^2 for the fruit on the belt, at least 1200 times the inertia of a solid sphere |
| Controller cycle | Without physics, the cup is on the predicted fruit position at the grip and releases over the right bin after 2.01 s at no more than 1.2 m/s. Without tracking it is 86 mm behind the fruit. A fruit beyond the pick window is skipped |
| Normal scenario | In 60 s: 17 fruit sorted, all into the right bin; none missed, no failed grip, none lost; 5 undersized fruit left on the belt. Mean cycle 2.06 s; cup at most 1.9 mm off the fruit centre at the grip |
| Robot motion | Platform within 3.7 mm of its command; rod joint error below 1 mm; no command outside the workspace |
| Fast belt | In 40 s: 17 sorted and 10 good fruit passed unsorted; none in a wrong bin |
| No conveyor tracking | In 40 s: 11 grips failed and none succeeded |
| Weak vacuum | In 60 s: 11 fruit lost from the cup; 6 limes sorted, no apple or orange |
| Belt speed changes | 0.15, 0.25 and 0.12 m/s in one run: no failed grip, cup at most 1.9 mm off |
| Auto Demo loop | Four stages in 76 s: 17 sorted, 10 passed unsorted, 5 failed grips, 3 lost, none in a wrong bin |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Pause / Step / Resume | Paused physics did not advance; Step advanced one tick |
| Ten simulated minutes | 135 fruit sorted, none into a wrong bin; every fruit accounted for; at most 56 physics bodies; platform within 4.5 mm of its command |
| Reset | 20 repeats restored 34 physics bodies / 70 meshes and the default settings |
| Real-time run | One 76 s loop with the render loop gave the same counts as the stepped test |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/fruit_sorting_robot/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/fruit_sorting_robot/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/fruit_sorting_robot/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/fruit_sorting_robot/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/fruit_sorting_robot.js')).runFruitSortingRobotTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/fruit_sorting_robot.js')).runFruitSortingRobotTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/fruit_sorting_robot.js')).runFruitSortingRobotTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/fruit_sorting_robot.js')).runFruitSortingRobotTests();
```

[Back to the list of samples](../../README.md#samples)
