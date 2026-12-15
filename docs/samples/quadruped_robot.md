# Quadruped Robot (8 DOF)

[<img src="../../assets/screenshot/quadruped_robot.jpg" width="480" alt="Quadruped Robot (8 DOF)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/quadruped_robot/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/quadruped_robot/) | [`examples/babylonjs/havok/quadruped_robot/`](../../examples/babylonjs/havok/quadruped_robot/) | [`tests/quadruped_robot.js`](../../tests/quadruped_robot.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/quadruped_robot/) | [`examples/threejs/physx/quadruped_robot/`](../../examples/threejs/physx/quadruped_robot/) | [`tests/threejs-physx/quadruped_robot.js`](../../tests/threejs-physx/quadruped_robot.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/quadruped_robot/) | [`examples/playcanvas/ammojs/quadruped_robot/`](../../examples/playcanvas/ammojs/quadruped_robot/) | [`tests/playcanvas-ammojs/quadruped_robot.js`](../../tests/playcanvas-ammojs/quadruped_robot.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/quadruped_robot/) | [`examples/rhodonite/rapier/quadruped_robot/`](../../examples/rhodonite/rapier/quadruped_robot/) | [`tests/rhodonite-rapier/quadruped_robot.js`](../../tests/rhodonite-rapier/quadruped_robot.js) |

Choose **Terrain** to restart on a flat floor, a 4% ramp rising 40 mm,
a 20 mm step, or eight uneven slabs between 4 and 24 mm high. The raised
surfaces are static colliders. Foot contact on any of them counts as support.
The controller uses the same gait without advance terrain information.
All four stacks completed these courses in the normal Crawl and Trot scenario.

Quadruped Robot uses four physical two-link legs, with Hip and Knee velocity
motors on every leg. Analytic foot IK converts stance/swing targets into eight
joint commands. The robot walks toward +Z.

- A stateful gait generator moves every stance foot with one shared
  body-relative velocity and gives swing feet a C1-continuous path that meets
  the ground with the stance velocity and zero vertical speed. Speed ramps
  smoothly, and a gait change (Stand / Crawl / Trot) is applied only after the
  feet have returned home, so no transition makes a foot target jump.
- Crawl lifts one foot at a time (RL, FL, RR, FR); Trot alternates diagonal leg
  pairs with a short four-foot overlap.
- Each joint is driven by feed-forward target rate plus a low position gain.
  A high gain makes the heavy body resonate on the light leg links, so the
  gain only removes drift. This sample steps physics at **240 Hz**.
- Ball feet and debounced collision events distinguish contact from planned
  swing; stance-foot slip is measured and shown.
- A planar balance guide removes only roll, yaw and lateral drift. Body height,
  pitch and forward motion are free, so the legs carry the full body weight.
- All locomotion comes from joint motors and foot-ground contact; no body or leg
  transform is animated directly.
- The task passes a walking phase when the body covers at least 70 % of the
  commanded distance. A nearly frictionless floor (friction 0.01) fails by
  measured foot slip, and 4 / 3 N m joint torque limits fail to hold the stand.

```text
examples/
  babylonjs/
    havok/
      quadruped_robot/
        index.html
        index.js
        quadruped_kinematics.js
        gait_controller.js
        task_state_machine.js
```

## Validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Leg IK | Home foot target round-tripped; unreachable target rejected |
| Four-foot stand | All four contacts held; body speed settled below 0.001 m/s |
| Crawl and Trot | With a 180 mm step at 0.50 Hz, the robot advanced 2.91 m in 29.0 s for 2.71 m commanded. Stance-foot slip was 49 mm and pitch stayed within 0.2 deg. |
| Payload | 10 kg total physical body mass completed the sequence |
| Low friction | About 1.3 m of stance-foot slip caused an explicit crawl failure |
| Low torque | Body collapsed and standing failed with insufficient joint torque |
| Pause / Step | Paused clock remained fixed; Step advanced the state machine |
| Ten simulated minutes | Finite bodies and bounded positions after task completion |
| Reset | 20 repeats restored 15 physics bodies / 26 meshes and STAND state |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the gait rework |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/quadruped_robot/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/quadruped_robot/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/quadruped_robot/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/quadruped_robot/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/quadruped_robot.js')).runQuadrupedRobotTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/quadruped_robot.js')).runQuadrupedRobotTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/quadruped_robot.js')).runQuadrupedRobotTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/quadruped_robot.js')).runQuadrupedRobotTests();
```

[Back to the list of samples](../../README.md#samples)
