# Humanoid Robot (10 DOF, 6 DOF on the guide)

[<img src="../../assets/screenshot/humanoid_robot.jpg" width="480" alt="Humanoid Robot">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/humanoid_robot/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/humanoid_robot/) | [`examples/babylonjs/havok/humanoid_robot/`](../../examples/babylonjs/havok/humanoid_robot/) | [`tests/humanoid_robot.js`](../../tests/humanoid_robot.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/humanoid_robot/) | [`examples/threejs/physx/humanoid_robot/`](../../examples/threejs/physx/humanoid_robot/) | [`tests/threejs-physx/humanoid_robot.js`](../../tests/threejs-physx/humanoid_robot.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/humanoid_robot/) | [`examples/playcanvas/ammojs/humanoid_robot/`](../../examples/playcanvas/ammojs/humanoid_robot/) | [`tests/playcanvas-ammojs/humanoid_robot.js`](../../tests/playcanvas-ammojs/humanoid_robot.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/humanoid_robot/) | [`examples/rhodonite/rapier/humanoid_robot/`](../../examples/rhodonite/rapier/humanoid_robot/) | [`tests/rhodonite-rapier/humanoid_robot.js`](../../tests/rhodonite-rapier/humanoid_robot.js) |

Two articulated legs carry a dynamic torso along a flat floor in six steps. The
page opens with the walk without a guide. The other scenarios lock the roll
joints, and all but **Free balance** and **No guide, roll joints locked** hold
the torso with a planar guide.

## Walk without the guide

The hips are 270 mm apart and a sole is 150 mm wide, so a sole begins 60 mm
beside the centre line. With joints that only turn forward and back the robot
cannot bring its weight over one foot. **No guide, roll joints locked** shows
it: in all four stacks the robot tips to the side on its first step. Rocking
from foot to foot with the leg lengths was tried as well. With Havok
the best three walks of a search took a step every 0.20 to 0.23 s, covered 0.3
to 0.4 m in 9 s for 0.15 m/s commanded and turned the robot by 23 to 42 deg.

The walk without the guide therefore has a roll joint in every hip and ankle,
ten joints in all. Both legs lean to one side by the same angle, so the torso
and the soles stay level while the weight moves over the standing foot.
[`humanoid-balance.js`](../../examples/humanoid-balance.js), which the four
stacks share, plans it. Only the joint motors act on the robot.

- **Sway.** The point that carries the robot has to be under the standing sole
  before the other foot leaves the floor. The plan puts it 125 mm beside the
  centre line in single support and moves it across during double support. The
  path of the centre of mass follows from an inverted pendulum, solved for the
  whole walk at once, so that the robot starts and ends at rest in the middle.
  The torso sways by about 140 mm to either side. Without the sway the robot
  fell on the first step in all four stacks.
- **Lean.** Before the first step the robot takes 1.2 s to lean over its right
  foot. The six steps then have the timing of the guided walk.
- **Levelling.** The ankles of the standing feet turn against the measured
  pitch and roll of the torso. The walk also succeeds without it; the torso
  then rolled by up to 1.2 instead of 0.8 deg with Havok (measured with the
  support point at 110 mm).

| Stack | Walked | Time | Largest roll | Largest pitch | Largest heading error | Foot slip | Weight inside the only sole, at least |
|:--|--:|--:|--:|--:|--:|--:|--:|
| Babylon.js + Havok | 1.01 m | 9.03 s | 0.6 deg | 0.2 deg | 2.3 deg | 6 mm | 2.9 mm |
| three.js + PhysX | 1.03 m | 9.02 s | 0.3 deg | 0.1 deg | 0.0 deg | 3 mm | 2.9 mm |
| PlayCanvas + Ammo.js | 1.02 m | 9.03 s | 0.5 deg | 0.2 deg | 0.5 deg | 42 mm | 0.4 mm |
| Rhodonite + Rapier | 1.01 m | 9.02 s | 0.6 deg | 0.2 deg | 0.0 deg | 7 mm | 7.5 mm |

The last column is the smallest distance of the centre of mass from the long
edge of the sole, while only one foot is on the floor. Slip without the guide
includes sideways motion.

**Limits.** The plan does not react to a push: the robot does not move a
foothold to catch itself. Of 24 pushes of 1.5 to 3 N s on the torso (0.1 s, from
the sides, the front and the back, during the first two steps) the robot
finished the walk after 13 with Havok, 19 with PhysX, 21 with Ammo.js and 22
with Rapier. It has no joint to turn, so it does not correct its heading. The
control reads the attitude of the simulated torso without sensor noise.

**Joints with two axes.** A hip or an ankle has to turn about two axes.

- With Havok one joint drives both axes. Small brackets between two hinges made
  the joints yield, and the robot fell after three steps. The ankle joint has
  the sole as its first body; with the shin first the feet slipped 35 instead
  of 8 mm.
- PhysX, Ammo.js and Rapier have two hinges with a bracket of 0.15 kg between
  them. Its mass comes out of the thigh or the shin, so the robot weighs the
  same. The inertia of a bracket is scaled by 10 (Ammo.js 40), standing in for
  the reflected inertia of the geared drives. The Ammo.js build has no motors
  for the axes of its 6-DOF constraint, and the public interface of Rapier has
  none for its generic joint.
- Ammo.js takes 200 solver iterations instead of 48 in this walk. With 48 its
  feet slipped by 160 mm, the limit of the task.

## Standing without the guide

Select **Free balance** to remove the planar guide while both feet support
the robot. Roll feedback adjusts the difference between the two commanded leg
lengths. The torso shifts left and right before a lateral push at 6 s (8 N for
0.1 s). **Push right** repeats the disturbance. Torso X and roll show the
response. In a 10 s run on each stack the torso moved about 38–42 mm to
either side and returned within 2 mm of centre. This is a standing trial.
The guided walk and the single-leg holds below retain the guide.

## Walk on the guide

The planar guide constrains lateral motion, roll and yaw. The hip and knee motors track a
two-link inverse kinematics solution for each ankle. The ankle motors level
the soles and correct torso pitch while the feet are in contact.

- **Six-step walk · planar guide** carries the torso forward at a steady
  0.2 m/s. Each 0.20 m step has a 0.6 s single-support swing and a 0.4 s double-support shift. The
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
  ankle torque and the torso rocks on the stance foot. This holds for Havok and
  PhysX. Ammo.js and Rapier use the inertia of the plain box.
- **Stand and single-leg holds** begins with five seconds of quiet standing.
  The robot then lifts and lowers each foot, holding the opposite foot in
  single support for at least half a second.
- The magenta dot projects the mass-weighted center of the robot bodies
  onto the floor. The green bar spans the soles currently reporting contact.
  Foot slip accumulates horizontal travel of contacting foot centers above
  35 mm/s. Low floor friction and low joint torque demonstrate different failures.
- **Pause** freezes physics while the camera remains interactive. **Step**
  advances one 1/240 s physics tick. **Reset** restarts the selected scenario.

## Validation

| Check | Result |
|:--|:--|
| Walk without the guide | Six alternating steps in all four stacks with a torso roll below 1.5 deg, the centre of mass over the only sole on the floor, and 20 s of standing afterwards within 4 mm. With locked roll joints the robot falls on the first step. |
| Six-step walk on the guide | With 400 × 150 mm soles, the robot traveled 1.01 m in six alternating steps and completed its stop in 7.12 s, with 1 mm cumulative foot slip. |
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
