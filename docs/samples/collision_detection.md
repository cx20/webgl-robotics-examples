# Collision Detection

[<img src="../../assets/screenshot/collision_detection.jpg" width="480" alt="Collision Detection">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/collision_detection/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/collision_detection/) | [`examples/babylonjs/havok/collision_detection/`](../../examples/babylonjs/havok/collision_detection/) | [`tests/collision_detection.js`](../../tests/collision_detection.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/collision_detection/) | [`examples/threejs/physx/collision_detection/`](../../examples/threejs/physx/collision_detection/) | [`tests/threejs-physx/collision_detection.js`](../../tests/threejs-physx/collision_detection.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/collision_detection/) | [`examples/playcanvas/ammojs/collision_detection/`](../../examples/playcanvas/ammojs/collision_detection/) | [`tests/playcanvas-ammojs/collision_detection.js`](../../tests/playcanvas-ammojs/collision_detection.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/collision_detection/) | [`examples/rhodonite/rapier/collision_detection/`](../../examples/rhodonite/rapier/collision_detection/) | [`tests/rhodonite-rapier/collision_detection.js`](../../tests/rhodonite-rapier/collision_detection.js) |

The arm of the Impedance Control sample, driven by joint torques, feels a
collision without a force sensor. It knows its joint angles and the torques
that it gives its joints. A momentum observer works out from these what the
motion of the arm needs. What is left over, the residual, is the torque that
something from outside puts on each joint. When a residual goes beyond its
threshold, the arm has hit something. Which joints feel it tells on which link
the touch is, and at a known point the residuals give the force.

The page draws what goes on. A link turns red when a touch is found on it or
beyond it. A push from outside is a blue arrow with its force beside it, and
the force that the observer works out is a red arrow beside the blue one. A
sign beside each post or pad gives the force on it. The panel on the picture
names the stage, says in one sentence what it shows, and gives the three
numbers to watch: the largest residual as a share of its threshold, the
collision found (link and delay), and the force on the post or pad.

- **The observer.** `collision_observer.js` keeps the momentum
  `p = M(q) q'` of the joints and the residual
  `r = K (p - p(0) - integral(tau - g + dT/dq + r) dt)`. Its rate is
  `r' = K (tau_ext - r)`: the residual follows the outside torques with a lag
  of 1 / K, and K is 40 1/s on every joint. `g` are the torques against
  gravity, and `dT/dq`, the slope of the kinetic energy, brings in the
  Coriolis and centrifugal torques. `M(q)`, `g` and `dT/dq` come from the
  model of the arm.
- **Detection.** A collision is a residual beyond its threshold: 6, 8, 6, 2,
  2 and 1 N m on joints 1 to 6. The thresholds can be scaled from 0.1 to 3
  times.
- **Which link.** A force on a link turns only the joints before it. After a
  detection the page watches the residuals for 0.1 s, and the last joint
  whose residual went beyond half of its threshold names the link: the touch
  is on that link or on one beyond it.
- **The force.** Where the point of the touch is known, as for a push, the
  force is the least-squares answer to `J_c^T F = r`, with `J_c` the
  Jacobian of that point.
- **The joints** follow their wanted angles with computed torques,
  `tau = g + M (q''_d + 2 zeta omega (q'_d - q') + omega^2 (q_d - q))`, with
  omega 20 rad/s and zeta 1, cut at the limits of the motors (160, 320, 300,
  60, 80 and 30 N m).
- **The reactions.** On detection the arm does one of four things. **None**:
  it reports and keeps to its program. **Stop**: it holds the pose that it
  has. **Retract**: it goes back in 0.5 s to where it was wanted 0.4 s
  before. **Float**: it keeps only the torques against gravity.
- **Torques in Havok** as in the Impedance Control sample: the motors of the
  joints are switched off, and each joint puts an angular impulse on the body
  beyond it and the opposite impulse on the body before it. The controller
  and the observer read the joint angles and nothing else; the rates are the
  change of the angles, behind a low-pass filter of 4 ms.
- **The post and the pads.** Each is a box of 1 kg that slides along one
  axis on a joint, on a fixed stand. A spring of 4000 N/m and a damper of
  40 N s/m hold it in place; the page puts their force on the box in every
  step, and carries the weight of the pads that slide up and down. The force
  on a post or pad is 4000 N/m x how far it was pressed. The observer does
  not get this number.
- **A push** is a force that the page puts on a point of a link.
- `arm_model.js`, `arm_dynamics.js`, `collision_observer.js`,
  `collision_programs.js` and `task_state_machine.js` do not depend on
  Babylon.js or Havok. `arm_model.js` and `arm_dynamics.js` are those of the
  Impedance Control sample. Physics, the controller and the observer step at
  **960 Hz**.

Auto Demo runs six stages in 81 s and starts again:

| Stage | What happens | Result |
|:--|:--|:--|
| 1. Free motion | Detection on. Turns of the base of 100 and 50 degrees, a reach down while the base turns back, and home | No alarm. The tool goes at 1.97 m/s at most. The largest residual is 12% of its threshold (0.75 N m on joint 1) |
| 2. A push | 40 N down on the middle of the forearm for 2 s, then 30 N on the tool toward the base | Both found, within 10 ms of the start of each push. The forearm (J3), and the wrist (J5) for the tool. The observer finds 39.91 N down and 30.00 N along X, each within 0.03 N of the push |
| 3. No reaction | The base turns 70 degrees in 3.5 s; a post on a spring is in the way of the hand | Found 2.1 ms after the touch, at 1.9 N on the post and 0.45 m/s. The arm keeps on: joint 4 is at its limit of 60 N m, the wrist gives way by 48 degrees, and the post takes 81 N at most and 73 N at the end |
| 4. Stop | The same turn | The arm holds. 17.7 N on the post at most, 0.4 N after 0.3 s |
| 5. Retract | The same turn | The arm backs off. 17.3 N at most, 0.05 N after 0.3 s, and the post is free |
| 6. Which link | The upper arm, the forearm and the hand each move toward a pad, with Retract | Upper arm (J2), forearm (J3) and wrist (J5), found 10.4, 6.3 and 2.1 ms after each touch, at 7.6, 5.7 and 2.3 N. The pads take 16.2, 16.4 and 14.5 N at most |

**Float** is a seventh scenario, not in the Auto Demo: the same turn, and on
detection the arm gives way. The post takes 19.9 N at most and 0.07 N after
0.3 s.

What shows that the observer does what its model says:

| Measured | Result |
|:--|:--|
| The arm model as a rigid-body system, with the controller of the sample, on a move of 1.5 s | The residual stays within 0.030 N m. Without the Coriolis and centrifugal torques it goes to 6.49 N m |
| Outside torques of 5, -7, 3, 1, -1.5 and 0.5 N m on the model | Found within 3e-8 N m |
| Forces at 30 random points of 30 random poses | Found within 2e-11 N from the residuals they cause |
| A push of 40 N on the forearm in Havok | The residual of joint 3 reaches 63% of its final value in 25.0 ms, which is 1 / 40 s. 39.91 N found. After the push the residuals are within 0.03 N m |
| Free motion in Havok | 12% of a threshold at most. Without the Coriolis and centrifugal torques the fast turn gives a false alarm: 8.03 N m on joint 2 against 8. With thresholds of 0.08 times the free motion gives one too: 0.55 N m on joint 1 against 0.48 |
| A faster turn into the post, with Stop | 0.16, 0.45 and 1.05 m/s (turns of 8, 3.5 and 2 s) give 8.0, 17.7 and 30.2 N on the post. Each is found within 2.1 ms |

With Auto Demo off, the sliders set the thresholds (0.1 to 3 times), the
gain of the observer (5 to 100 1/s) and how long the turn into the post
takes (2 to 8 s), and a box switches the Coriolis and centrifugal torques of
the observer off. They are taken when a program starts. **Run Program** runs
the chosen scenario.

Things to know:

- **A hard hit is found at once.** The momentum of a joint jumps when the
  arm hits something, and the residual jumps with it: an angular impulse of
  0.15 N m s moves a residual by 6 N m in the same step, with a gain of 40.
  This is why the post is found 2 steps (2.1 ms) after the touch, at 1.9 N. A
  push that grows slowly takes about 1 / gain to show.
- **The arm still presses after it has found the collision.** It moves at
  0.45 m/s when it hits the post and needs time to stop: the post takes
  17.7 N with Stop, although the collision was found at 1.9 N. The faster
  the turn, the harder the hit (30.2 N for a turn of 2 s).
- **The link that is named is the last joint that feels the touch, so it
  can be one before the link that was touched.** A force along the axis of a
  joint, or through it, turns that joint not at all. The hand presses down on
  its pad along the axis of joint 6, and the push on the tool passes through
  that axis too: both are named "wrist (J5)". When the hand turns into the
  post, the force is across the arm, and only joints 1, 4 and 6, whose axes
  stand up, feel it. With Stop and Retract joint 6 feels less than half of
  its threshold in the 0.1 s after detection, and "wrist (J4)" is named.
  Without a reaction the arm keeps pressing, joint 6 goes beyond half of its
  threshold, and "hand (J6)" is named. This is why the stage of three links
  moves each link in the plane of the arm, where the touch turns joints 2, 3
  and 5.
- **The world has the weak gravity of the Impedance Control sample.** Havok
  slows bodies in joints that move slowly, and this takes less with less
  gravity in the world. The world has 9.81e-6 m/s^2, and every body takes
  gravity a million times over (`setGravityFactor`). See
  [Impedance Control](impedance_control.md).
- **The observer is off by what Havok does differently from the model.** In
  free motion that is 0.75 N m on joint 1 at most. A joint of Havok passes a
  torque on to the rest of the arm over a few steps, not in one (see
  [Impedance Control](impedance_control.md)). The thresholds stand 8 times
  above that.
- **Detection starts after the arm rests.** Havok settles the arm in its
  first steps, and the residuals of those steps went beyond their thresholds.
  So each program waits before it arms detection.
- **Float leaves the arm to itself.** Only the torques against gravity hold
  it, and the spring of the post sends it back: it goes on turning, and
  joint 1 is at 70 degrees 3.2 s after the hit, where the turn was to end
  at 40.
- The torques of the joints are cut at their limits, and the observer gets
  the torques after the cut, so a torque at its limit is not taken for a
  collision.
- The arrows, the red links and the signs are drawn only: none of them is a
  body of Havok. An arrow is 12 mm long per newton (180 mm at least).
- Only the floor takes shadows, and the lines of the collision shapes are
  drawn at 30%, as in the LiDAR Sensor sample.

**Pause** freezes physics, the controller and the observer, **Step**
advances one 1/960 s tick, and **Reset** restores the initial state and the
sliders.

```text
examples/
  babylonjs/
    havok/
      collision_detection/
        index.html
        index.js
        arm_model.js
        arm_dynamics.js
        collision_observer.js
        collision_programs.js
        task_state_machine.js
```

## On the other stacks

The three other stacks run the same modules, programs and tests; what their
engines do differently is in their notes, with the numbers.

- **The observer is less off.** In free motion the largest residual is 5.8%
  (PhysX), 16% (Ammo.js) and 6.5% (Rapier) of a threshold, against 12% with
  Havok. So the PhysX and Rapier tests lower the thresholds to 0.04 and 0.05
  times for the false alarm, where 0.08 gives none. The pushes are found
  within 0.11 N.
- **The post is found sooner, and the hand hits it faster.** The contacts are
  stiffer than in Havok: PhysX and Rapier find the post in the step of the
  touch, Ammo.js one step later (Havok: two). The hand still moves at 0.62 to
  0.78 m/s, and Stop and Retract keep the post to 14.5 to 15.0 N (Havok 17.7
  and 17.3 N). The PhysX and Rapier pages read the springs of the pads before
  they look for a detection, so that a touch in the same step is counted.
- **The hand pad is named "forearm (J3)" on all three.** Both fingers come
  down on the pad together, along the axis of joint 5, and that joint feels
  2 to 14% of its threshold. The tests expect the forearm there.
- **Without a reaction the post ends with a different force:** 36 N with
  PhysX, where the hand slides round the post; 49 N with Ammo.js, where it
  rides up an edge of the post; 76 N with Rapier (Havok 73 N). The tests of
  PhysX and Ammo.js ask for less there.
- None of them needs the weak gravity of the Havok world.

## Validation

Validation of the Babylon.js + Havok sample on Windows / headless Chrome (WebGL 2, SwiftShader); the other
stacks are validated in their notes:

| Check | Result |
|:--|:--|
| Observer on the model | 0.030 N m of residual in free motion, 6.49 N m without the Coriolis term; outside torques found within 3e-8 N m; forces at known points within 2e-11 N. Detection and the naming of the link on known numbers. The joint controller holds gravity at rest, and cuts a torque at its limit |
| Arm in Havok | 11 bodies where the model has them, the tool point at home, joints without motors, steps of 1/960 s |
| Free motion | No alarm; 12% of a threshold at most; the tool at 1.97 m/s |
| False alarms | Without the Coriolis term one alarm, 8.03 N m on joint 2. With thresholds of 0.08 times one alarm, 0.55 N m on joint 1 |
| A push | 39.91 N found for 40 N, 30.00 N for 30 N; forearm and wrist; 63% of the residual after 25.0 ms; 0.03 N m left after each push |
| Reactions | Found 2.1 ms after the touch every time, at 0.45 m/s. None: 81.2 N at most, 72.7 N at the end, joint 4 at its limit. Stop: 17.7 N, 0.40 N after 0.3 s. Retract: 17.3 N, 0.05 N. Float: 19.9 N, 0.07 N |
| Speed of the turn | 8.0, 17.7 and 30.2 N for 0.16, 0.45 and 1.05 m/s |
| Which link | J2, J3 and J5 for the pads of the upper arm, the forearm and the hand, within 10.4 ms; 16.4 N on a pad at most |
| Settings | Thresholds of 1.5 times, a gain of 60, a turn of 5 s and no Coriolis term are taken by the next program; the settings are locked while the Auto Demo runs |
| Display | During the push: a blue and a red arrow with "40 N", the forearm red, "forearm (J3)" on the panel; the arrows go when the push ends. Against the post: its sign gives the force of its spring, and the panel the delay of the detection |
| Pause and Step | Paused physics did not advance; a step is one tick of the physics, the controller and the observer |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Auto Demo loop | The six stages in 81 s, all done |
| Physics shapes and reset | The physics viewer draws each of the 18 bodies of the last stage; 14 resets through the seven scenarios restored the same object counts, and Reset restores the sliders |
| Real-time run | 78.6 s with the render loop for the six stages, without console errors. Simulated time kept pace with the clock (78.1 s) |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/collision_detection/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/collision_detection/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/collision_detection/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/collision_detection/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/collision_detection.js')).runCollisionDetectionTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/collision_detection.js')).runCollisionDetectionTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/collision_detection.js')).runCollisionDetectionTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/collision_detection.js')).runCollisionDetectionTests();
```

[Back to the list of samples](../../README.md#samples)
