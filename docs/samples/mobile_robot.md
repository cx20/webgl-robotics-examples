# Mobile Robot

[<img src="../../assets/screenshot/mobile_robot.jpg" width="480" alt="Mobile Robot">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/mobile_robot/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/mobile_robot/) | [`examples/babylonjs/havok/mobile_robot/`](../../examples/babylonjs/havok/mobile_robot/) | [`tests/mobile_robot.js`](../../tests/mobile_robot.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/mobile_robot/) | [`examples/threejs/physx/mobile_robot/`](../../examples/threejs/physx/mobile_robot/) | [`tests/threejs-physx/mobile_robot.js`](../../tests/threejs-physx/mobile_robot.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/mobile_robot/) | [`examples/playcanvas/ammojs/mobile_robot/`](../../examples/playcanvas/ammojs/mobile_robot/) | [`tests/playcanvas-ammojs/mobile_robot.js`](../../tests/playcanvas-ammojs/mobile_robot.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/mobile_robot/) | [`examples/rhodonite/rapier/mobile_robot/`](../../examples/rhodonite/rapier/mobile_robot/) | [`tests/rhodonite-rapier/mobile_robot.js`](../../tests/rhodonite-rapier/mobile_robot.js) |

Mobile Robot is a differential-drive chassis whose pose is produced by Havok
wheel-ground contact rather than direct chassis transform updates.

- Two independent wheel velocity motors drive a dynamic chassis.
- `v / omega` commands are limited in acceleration and converted to left/right
  wheel speeds by differential drive kinematics, so the wheels never get a step
  in speed.
- The robot pose is the midpoint of the drive axle. Wheel encoders measure the
  spin of each wheel relative to the chassis and provide odometry for that
  point. The rolling radius and track width used for it are calibrated against
  the simulated wheel contact.
- The waypoint controller keeps its speed through the intermediate waypoints
  and brakes to a stop on the final goal.
- Normal, low-friction, payload, obstacle and spin-in-place scenarios are
  available.
- The collision shape of a wheel is a convex hull with 32 sides. A cylinder
  shape of Havok has 16 sides, and a hull with 16 sides has sharper corners
  than that shape: on it the odometry drifted 0.14 m over the waypoint course,
  against 0.10 m on 32 sides.
- Three distance rays brake the robot to rest 0.55 m before a static obstacle.
- Wheel slip, wheel speed, position/yaw error, goal progress and safety state are
  visible in the control panel.

```text
examples/
  babylonjs/
    havok/
      mobile_robot/
        index.html
        index.js
        differential_drive.js
        task_state_machine.js
```

## Validation

Initial validation on Windows / Chromium (VS Code integrated browser):

| Check | Result |
|:--|:--|
| Differential drive | Straight and spin-in-place wheel-speed conversions round-tripped |
| Odometry calibration | Odometry matched the physical motion within 0.02% over a straight run and over a spin in place |
| Normal course | Four waypoints completed in about 20.2 s; the robot stopped 11 mm from the final goal and odometry stayed within 0.10 m of the physical pose |
| Smooth commands | Wheel speed commands changed by less than 0.15 rad/s per physics step |
| Low-friction mode | Wheel slip let odometry drift about 1.9 m from the physical pose |
| Payload mode | 7 kg total chassis mass completed the waypoint course in about 20.2 s |
| Obstacle mode | Front sensor braked the robot to rest 0.55 m before the obstacle |
| Spin in place | Stopped within 0.1 deg of the 77.3 deg target, with 2 mm of translation |
| Pause / Step | Paused clock remained fixed; Step advanced the state machine |
| Ten simulated minutes | Finite bodies and bounded positions after task completion |
| Reset | 20 repeats restored 5 physics bodies / 16 meshes and HOME state |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the motion rework |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/mobile_robot/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/mobile_robot/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/mobile_robot/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/mobile_robot/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/mobile_robot.js')).runMobileRobotTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/mobile_robot.js')).runMobileRobotTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/mobile_robot.js')).runMobileRobotTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/mobile_robot.js')).runMobileRobotTests();
```

[Back to the list of samples](../../README.md#samples)
