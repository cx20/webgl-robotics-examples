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
All four stacks completed these courses in the normal Crawl and Trot scenario,
without a guide.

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
- Nothing holds the body: the robot balances on its legs alone. The balance
  control only moves the foot targets; see below.
- All locomotion comes from joint motors and foot-ground contact; no body or leg
  transform is animated directly.
- The task passes a walking phase when the body covers at least 70 % of the
  commanded distance. A nearly frictionless floor (friction 0.01) fails by
  measured foot slip, and 4 / 3 N m joint torque limits fail to hold the stand.
  A body that leans more than 0.5 rad has tipped over.

## Balance without a guide

**Balance** restarts the robot in one of three modes:

| Mode | Guide | Control |
|:--|:--|:--|
| Balance control, no guide (default) | None | Sway, levelling and steering |
| No control, no guide | None | The gait alone |
| Planar balance guide | A joint locks roll, yaw and lateral drift | The gait alone |

A leg has a hip and a knee joint for motion forward and back, and no joint for
motion to the side. A foot therefore cannot step sideways to catch the body.
[`quadruped-balance.js`](../../examples/quadruped-balance.js), which the four
stacks share, uses what is left:

- **Sway.** With one foot in the air, the weight has to lie inside the triangle
  of the other three; with a diagonal pair in the air, on the line between the
  other two. The body moves forward and back over the feet to put it there. The
  path comes from a pendulum model of the whole gait cycle. It is a path of the
  centre of mass of the whole robot: the knees point backwards, so that lies
  about 40 mm behind the middle of the body. A plan for the middle of the body
  tipped the trot backwards on every step. In 20 s of crawl the centre of mass
  was inside the triangle for all of the time that a foot was in the air, by 5 mm
  or more in all four stacks. Without the control it was outside for about half
  of it (Rapier was not measured).
- **Shorter diagonal support.** On two feet the robot tips about the line
  between them; in the pendulum model a small error grows about 13 times in
  0.8 s. The next foothold does not help, because the next line is almost at
  right angles to this one. Accelerating the body over the two feet was tried
  and made it worse: by the model, the body would have to move about four times
  as far as the error. The trot therefore stands on one pair for 0.6 s at most.
  At 0.50 Hz each foot stands for 70 % of the cycle instead of 60 %, so the
  robot walks at 0.13 m/s instead of 0.15 m/s.
- **Levelling.** The legs on the low side of the body get longer, by the
  measured tilt and its rate, up to 40 mm.
- **Steering.** The left and the right legs take steps of different length to
  hold the heading and the line of travel. In a trot of 45 s without it, the
  robot ended 43 to 114 mm off its line, and with it within 4 mm (Rapier was not
  measured).

The control reads the tilt, the turning rate, the heading and the distance from
the line of travel from the simulated body, without sensor noise. It also knows
the payload. A real robot would estimate them.

The normal scenario on the flat floor, for 2.51 m commanded (2.71 m on the guide
and without control):

| Stack | Mode | Result | Walked | Largest tilt | Stance-foot slip | Largest heading error | Farthest off line |
|:--|:--|:--|--:|--:|--:|--:|--:|
| Babylon.js + Havok | Control | Success | 2.73 m | 1.5 deg | 0.74 m | 1.2 deg | 45 mm |
| | No control | Success | 2.64 m | 6.7 deg | 2.85 m | 10.3 deg | 211 mm |
| three.js + PhysX | Control | Success | 2.54 m | 1.3 deg | 0.34 m | 0.4 deg | 29 mm |
| | No control | Feet slipped during trot | 1.70 m | 6.6 deg | 1.19 m | 3.4 deg | 126 mm |
| PlayCanvas + Ammo.js | Control | Success | 2.57 m | 1.4 deg | 0.71 m | 0.9 deg | 24 mm |
| | No control | Feet slipped during trot | 2.00 m | 6.7 deg | 2.29 m | 3.1 deg | 96 mm |
| Rhodonite + Rapier | Control | Success | 2.61 m | 1.2 deg | 0.66 m | 0.7 deg | 20 mm |
| | No control | Feet slipped during trot | 1.89 m | 6.8 deg | 2.54 m | 4.6 deg | 145 mm |

Slip is the sum over the four feet. On the guide it is 0.05 to 0.17 m, so the
free robot still slips more. The steering is not the cause: without it the slip
was about the same. With Havok, a foot that should stand also loses contact at
times: while one foot is in the air, the foot across from it lifts by 1.4 mm in
the median and 5 mm at most, and the support margin on the page is then
negative. The other three engines did not show this.

On the ramp, the step and the slabs the largest tilt was 2.7 deg and the robot
stayed within 54 mm of its line.

The damping of the simulated body (0.12 linear, 0.35 angular) is not what keeps
it upright: without that damping, the control walked the flat floor and the
slabs in all four stacks as well, with a largest tilt of 2.5 deg.

Walks of 8 to 14 s at the ends of the step length (60 and 220 mm) and the gait
frequency (0.2 and 1.0 Hz) did not fall in any stack. The largest tilt was
3.3 deg. The fastest trot has the most slip, and in Rapier it left its line by
0.28 m. Moving the frequency between 0.2 and 1.0 Hz during a trot did not make
the robot fall either; it leaned by up to 3.8 deg and left its line by up to
0.28 m (Havok).

With Ammo.js a standing robot creeps backwards by about 2 mm/s, on the guide as
well. Without the guide it also turns by 2.7 deg in two minutes.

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
  quadruped-balance.js
  walking-terrain.js
```

## Validation

Babylon.js + Havok on Windows / headless Chrome (WebGL 2):

| Check | Result |
|:--|:--|
| Leg IK | Home foot target round-tripped; unreachable target rejected |
| Four-foot stand | All four contacts held; body speed settled below 0.001 m/s |
| Balance control | The legs on the low side get longer and the steps turn the robot back to its heading |
| Walk without a guide | Success on the flat floor, the ramp, the step and the slabs; the tilt (RMS) was less than a third of that without control |
| Crawl and Trot on the guide | With a 180 mm step at 0.50 Hz, the robot advanced 2.91 m in 29.0 s for 2.71 m commanded. Stance-foot slip was 49 mm and pitch stayed within 0.2 deg. |
| Payload | 10 kg total physical body mass completed the sequence |
| Low friction | About 1.9 m of stance-foot slip caused an explicit crawl failure |
| Low torque | Body collapsed and standing failed with insufficient joint torque |
| Tipped robot | A body that has tipped over fails the task |
| Pause / Step | Paused clock remained fixed; Step advanced the state machine |
| Ten simulated minutes | Finite bodies and bounded positions after task completion |
| Reset | 20 repeats restored 15 physics bodies / 26 meshes and STAND state |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the gait rework and the balance control |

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
