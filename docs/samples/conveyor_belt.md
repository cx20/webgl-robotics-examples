# Conveyor Belt

[<img src="../../assets/screenshot/conveyor_belt.jpg" width="480" alt="Conveyor Belt">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/conveyor_belt/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/conveyor_belt/) | [`examples/babylonjs/havok/conveyor_belt/`](../../examples/babylonjs/havok/conveyor_belt/) | [`tests/conveyor_belt.js`](../../tests/conveyor_belt.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/conveyor_belt/) | [`examples/threejs/physx/conveyor_belt/`](../../examples/threejs/physx/conveyor_belt/) | [`tests/threejs-physx/conveyor_belt.js`](../../tests/threejs-physx/conveyor_belt.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/conveyor_belt/) | [`examples/playcanvas/ammojs/conveyor_belt/`](../../examples/playcanvas/ammojs/conveyor_belt/) | [`tests/playcanvas-ammojs/conveyor_belt.js`](../../tests/playcanvas-ammojs/conveyor_belt.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/conveyor_belt/) | [`examples/rhodonite/rapier/conveyor_belt/`](../../examples/rhodonite/rapier/conveyor_belt/) | [`tests/rhodonite-rapier/conveyor_belt.js`](../../tests/rhodonite-rapier/conveyor_belt.js) |

A slow infeed belt hands boxes to a faster main belt. A photo-eye sees each box,
the line stops it on a station for one second, and a chute takes it off the line.
The boxes move only through contact friction.

- Each belt is one Havok body that stays in place and carries the belt speed as
  its velocity: an **ANIMATED** body with a **TELEPORT** pre-step, whose linear
  velocity is set before every step. A box on it feels a moving surface, while the
  body itself never travels. Marks on the belts show the belt travel.
- A box cannot accelerate or brake faster than **friction x gravity**. The belts
  and the boxes get the same friction coefficient, so that value acts in their
  contact. With 0.6 the limit is 5.89 m/s^2, whatever the mass of the box.
- The main belt runs at twice the speed of the infeed belt (0.8 and 0.4 m/s by
  default), which doubles the spacing of the boxes. Both belts follow one line
  speed, so the spacing survives every stop.
- `conveyor_controller.js` holds the line controller. It limits the acceleration
  of the belts, feeds a box for every pitch of infeed travel, and brakes onto the
  station 0.35 m behind the sensor. It does not depend on Babylon.js or Havok.
- The panel compares the measured station error with the slide that friction
  predicts. A belt that brakes harder than friction can hold lets the box slide
  past the station.
- Two charts show the last eight seconds: the speed of the main belt and of the
  blue box, and the slip of that box on its belt. Pointing at a chart, or focusing
  it and pressing the arrow keys, reads the values at that time.

| Scenario | Belt acceleration limit | Friction | Box mass | Stop on the station |
|:--|--:|--:|--:|:--|
| Normal | 2 m/s^2 | 0.6 | 2 kg | Within about 3 mm |
| Hard stop | 20 m/s^2 | 0.6 | 2 kg | Slides about 32 mm past |
| Low friction | 2 m/s^2 | 0.15 | 2 kg | Slides about 45 mm past |
| Heavy boxes, hard stop | 20 m/s^2 | 0.6 | 10 kg | Slides about 32 mm past, as the 2 kg boxes do |

Auto Demo runs the four scenarios in about 46 s. A stage waits for a running stop
to finish, because a new acceleration limit in the middle of a stop would make the
belt miss the station. Belt speed, acceleration limit, friction, box mass, box
pitch and the station stop can be set by hand. **Pause** freezes physics,
**Step** advances one 1/240 s tick, and **Reset** restores the initial state.

```text
examples/
  babylonjs/
    havok/
      conveyor_belt/
        index.html
        index.js
        conveyor_controller.js
        time_chart.js
```

## Validation

| Check | Result |
|:--|:--|
| Line controller | The belt stopped 0.35 m after the sensor signal within 0.01 mm, inside the 2 m/s^2 limit. A sensor signal that came too late was braked at the limit, and the overshoot was reported |
| Box inertia | An angular impulse turned a 2 kg box and a 10 kg box about each axis at the impulse divided by the inertia of a solid box, within 0.3% |
| Belt transport | Boxes rode at the belt speed (relative error below 0.001%) with less than 0.03 mm of lateral drift; the belt bodies did not move |
| Friction-limited start | Belt at 2 m/s^2: box at 1.99 m/s^2 with 0.9 mm of slip. Belt at 20 m/s^2: box at 5.89 m/s^2 (limit 5.89) with 86 mm of slip, for 2 kg and for 10 kg. Friction 0.15: box at 1.47 m/s^2 |
| Box spacing | A 0.5 m pitch gave 0.998 to 1.002 m on the main belt; a 0.7 m pitch gave 1.399 to 1.406 m (expected 1.4 m) |
| Station stops | Mean error: normal 1 mm; hard stop 32 mm (predicted 30 mm); low friction 45 mm (predicted 42 mm); heavy boxes 32 mm |
| Auto Demo loop | Four stages in 46.4 s; 15 boxes delivered, none lost |
| Charts | 481 samples cover the last eight seconds; pointer and keyboard readouts list both series |
| Frame-rate independence | Identical box positions and station errors at simulated 30, 60 and 144 render FPS |
| Pause / Step / Resume | Paused physics did not advance; Step advanced one tick |
| Ten simulated minutes | 228 boxes delivered, none lost; at most 6 boxes on the line; worst station error 46 mm |
| Reset | 20 repeats restored 8 physics bodies / 32 meshes and the default settings |
| Real-time run | One loop with the render loop gave the same station errors as the stepped test |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/conveyor_belt/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/conveyor_belt/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/conveyor_belt/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/conveyor_belt/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/conveyor_belt.js')).runConveyorBeltTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/conveyor_belt.js')).runConveyorBeltTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/conveyor_belt.js')).runConveyorBeltTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/conveyor_belt.js')).runConveyorBeltTests();
```

[Back to the list of samples](../../README.md#samples)
