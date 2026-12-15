# Humanoid Robot (6 DOF)

[<img src="../../assets/screenshot/humanoid_robot.jpg" width="480" alt="Humanoid Robot (6 DOF)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/humanoid_robot/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/humanoid_robot/) | [`examples/babylonjs/havok/humanoid_robot/`](../../examples/babylonjs/havok/humanoid_robot/) | [`tests/humanoid_robot.js`](../../tests/humanoid_robot.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/humanoid_robot/) | [`examples/threejs/physx/humanoid_robot/`](../../examples/threejs/physx/humanoid_robot/) | [`tests/threejs-physx/humanoid_robot.js`](../../tests/threejs-physx/humanoid_robot.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/humanoid_robot/) | [`examples/playcanvas/ammojs/humanoid_robot/`](../../examples/playcanvas/ammojs/humanoid_robot/) | [`tests/playcanvas-ammojs/humanoid_robot.js`](../../tests/playcanvas-ammojs/humanoid_robot.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/humanoid_robot/) | [`examples/rhodonite/rapier/humanoid_robot/`](../../examples/rhodonite/rapier/humanoid_robot/) | [`tests/rhodonite-rapier/humanoid_robot.js`](../../tests/rhodonite-rapier/humanoid_robot.js) |

Select **Free balance** to remove the planar guide while both feet support
the robot. Roll feedback adjusts the difference between the two commanded leg
lengths. The torso shifts left and right before a lateral push at 6 s (8 N for
0.1 s). **Push right** repeats the disturbance. Torso X and roll show the
response. In a 10 s run on each stack the torso moved about 38–42 mm to
either side and returned within 2 mm of centre. This is a standing trial.
The six-step walk and single-leg holds below retain the guide.

Two articulated legs carry a dynamic torso along a flat floor. A planar guide
constrains lateral motion, roll and yaw. The hip and knee motors track a
two-link inverse kinematics solution for each ankle. The ankle motors level
the soles and correct torso pitch while the feet are in contact.

- **Six-step walk** carries the torso forward at a steady 0.2 m/s. Each 0.20 m
  step has a 0.6 s single-support swing and a 0.4 s double-support shift. The
  stance feet move backward under the hips at the walking speed, and the swing
  foot rises, travels and descends so that it lands at rest on the floor. The
  torso speeds up during the first step and slows to rest during the last one.
  A step counts after the foot leaves the floor, moves forward at least 80 mm
  and regains double support. The demo ends after six landings and one second
  at rest on both feet.
- The joints follow the commanded joint rates with a low position gain, which
  keeps the two legs from fighting each other in double support. The rotational
  inertia of the light soles is scaled by ten, standing in for the reflected
  inertia of a geared ankle drive; without it the contact solver yields under
  ankle torque and the torso rocks on the stance foot.
- **Stand and single-leg holds** begins with five seconds of quiet standing.
  The robot then lifts and lowers each foot, holding the opposite foot in
  single support for at least half a second.
- The magenta dot projects the mass-weighted center of the seven robot bodies
  onto the floor. The green bar spans the soles currently reporting contact.
  Foot slip accumulates horizontal travel of contacting foot centers above
  35 mm/s. Low floor friction and low joint torque demonstrate different failures.
- **Pause** freezes physics while the camera remains interactive. **Step**
  advances one 1/240 s physics tick. **Reset** restarts the selected scenario.

## Validation

| Check | Result |
|:--|:--|
| Six-step walk | With 400 × 150 mm soles, the robot traveled 1.01 m in six alternating steps and completed its stop in 7.12 s, with 1 mm cumulative foot slip. |
| Walk quality | Forward torso speed stayed between -0.02 and 0.25 m/s for a 0.2 m/s command; torso pitch stayed within 0.3 deg. |
| Standing and balance | Held both feet down for 5 s, then supported the torso on each foot for about 1.45 s, with torso pitch within 0.1 deg. |
| Low friction | Detected 160 mm of foot slip after about 1.59 s. |
| Low torque | Detected loss of upright posture during the initial stand after about 0.25 s. |
| Missing touchdown | Letting the airborne sole pass through the floor prevented the first step from counting. |
| Controls and endurance | Pause and single-step checks, ten simulated minutes and twenty resets passed in headless Chrome with WebGL 2; WebGPU not re-validated after the gait rework. |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/humanoid_robot/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/humanoid_robot/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/humanoid_robot/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/humanoid_robot/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/humanoid_robot.js')).runHumanoidRobotTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/humanoid_robot.js')).runHumanoidRobotTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/humanoid_robot.js')).runHumanoidRobotTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/humanoid_robot.js')).runHumanoidRobotTests();
```

[Back to the list of samples](../../README.md#samples)
