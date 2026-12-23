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
- **Suction.** No joint holds the fruit. The vacuum is a pair of opposite forces of
  vacuum x lip area (30 mm diameter) x 0.9 that pull the fruit and the platform
  together, and it builds up with a time constant of 30 ms. The cup stops 4 mm above
  the fruit, and the pull draws the fruit up into the lip. The lip is a ring of 12
  small balls that the round fruit seats in. A flat disc in its place touches a
  sphere at one point and held only an eighth of the sideways load. When the load is
  greater than the pull, the fruit tips out of the lip; the seal counts as broken
  when the gap is more than 4 mm. The panel shows the pull next to the pull that is
  needed by statics. This second number is for comparison only and decides nothing.
- **Robot.** The robot is the delta robot of the Delta Robot sample, driven faster:
  1.2 m/s peak speed by default. Every move is a quintic, and a new move runs out
  the speed of the move before it within 0.15 s.
- **Belt.** The belt is the one of the Conveyor Belt sample. Its speed can be set
  from 0.12 to 0.5 m/s.
- **Fruit can roll.** A fruit has the moment of inertia of a solid sphere and two
  collision shapes, which are drawn as one sphere:
  - For the belt and the bins it is a ball with 42 flat faces that all touch the
    sphere. It stands on a face and rolls only when it is tilted over an edge, by
    about 16 degrees. This is a model of a fruit that is not perfectly round. A
    perfect sphere rolls away on a belt that changes its speed: it takes only 2/7
    of the change.
  - For the cup and for other fruit it is the sphere. A soft lip follows a round
    surface, and fruit with flat faces stood on each other in towers of five.
- `sorting_controller.js` holds the feed, the classification and the pick-and-place
  cycle, and [`fruit-grip.js`](../../examples/fruit-grip.js) the shape of the fruit,
  the lip and the vacuum. All four stacks use the same two files, which do not depend
  on a renderer or a physics engine.

| Scenario | Belt speed | Tracking | Vacuum | What happens |
|:--|--:|:--|--:|:--|
| Normal | 0.15 m/s | On | 20 kPa | Every good fruit goes into the bin of its kind, in about 2.1 s per fruit |
| Fast belt | 0.40 m/s | On | 20 kPa | Fruit arrive faster than the robot can cycle, and about 40% of the good fruit pass unsorted |
| No conveyor tracking | 0.15 m/s | Off | 20 kPa | The cup comes down about 86 mm behind the fruit, and every grip fails |
| Weak vacuum | 0.15 m/s | On | 5 kPa | The cup holds 3.2 N: it loses apples and oranges when the tool lifts off, and still sorts the limes |

Auto Demo runs the four scenarios in 76 s. Belt speed, fruit pitch, robot peak
speed, vacuum and conveyor tracking can be set by hand. **Pause** freezes physics,
**Step** advances one 1/240 s tick, and **Reset** restores the initial state.

```text
examples/
  fruit-grip.js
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
| Feed, classification and suction model | The feed repeats for a seed and mixes three kinds with 28% undersized fruit; size classes and suction forces match hand calculations; the shape of the fruit has 42 faces that touch the sphere |
| Fruit inertia | An angular impulse turned every fruit as a solid sphere within 0.4% |
| Rolling | On a belt that starts and reaches 0.4 m/s, a fruit stayed within 0.002 mm of the belt. A perfect sphere did not follow: by mechanics it takes 2/7 of the belt speed, which PhysX, Ammo.js and Rapier give; in Havok it only spun on the spot, because Havok drops small changes of speed of a slow body |
| Grip against statics | At 5 kPa an apple and a lime stayed in the cup at 90% of the acceleration that statics allows, sideways and upwards, and came off at 110%. Without a vacuum the cup lifts nothing |
| Controller cycle | Without physics, the cup is on the predicted fruit position at the grip and releases over the right bin after 2.01 s at no more than 1.2 m/s. Without tracking it is 86 mm behind the fruit. A fruit beyond the pick window is skipped |
| Normal scenario | In 60 s: 17 fruit sorted, all into the right bin; none missed, no failed grip, none lost; 5 undersized fruit left on the belt. Mean cycle 2.07 s; cup at most 0.9 mm off the fruit centre when the fruit is seated |
| Robot motion | Platform within 3.7 mm of its command; rod joint error below 1 mm; no command outside the workspace |
| Fast belt | In 40 s: 16 sorted and 11 good fruit passed unsorted; none in a wrong bin |
| No conveyor tracking | In 40 s: 11 grips failed and none succeeded |
| Weak vacuum | In 60 s: 11 fruit lost from the cup; 6 limes sorted, no apple or orange |
| Belt speed changes | 0.15, 0.25 and 0.12 m/s in one run: no failed grip, cup at most 1.2 mm off |
| Auto Demo loop | Four stages in 76 s: 17 sorted, 10 passed unsorted, 5 failed grips, 3 lost, none in a wrong bin |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Pause / Step / Resume | Paused physics did not advance; Step advanced one tick |
| Ten simulated minutes | 135 fruit sorted, none into a wrong bin; every fruit accounted for; at most 56 physics bodies; platform within 4.5 mm of its command |
| Reset | 20 repeats restored 34 physics bodies / 71 meshes, the number of collision shapes and the default settings |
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
