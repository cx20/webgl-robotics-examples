# Impedance Control

[<img src="../../assets/screenshot/impedance_control.jpg" width="480" alt="Impedance Control">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/impedance_control/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/impedance_control/) | [`examples/babylonjs/havok/impedance_control/`](../../examples/babylonjs/havok/impedance_control/) | [`tests/impedance_control.js`](../../tests/impedance_control.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/impedance_control/) | [`examples/threejs/physx/impedance_control/`](../../examples/threejs/physx/impedance_control/) | [`tests/threejs-physx/impedance_control.js`](../../tests/threejs-physx/impedance_control.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/impedance_control/) | [`examples/playcanvas/ammojs/impedance_control/`](../../examples/playcanvas/ammojs/impedance_control/) | [`tests/playcanvas-ammojs/impedance_control.js`](../../tests/playcanvas-ammojs/impedance_control.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/impedance_control/) | [`examples/rhodonite/rapier/impedance_control/`](../../examples/rhodonite/rapier/impedance_control/) | [`tests/rhodonite-rapier/impedance_control.js`](../../tests/rhodonite-rapier/impedance_control.js) |

The arm of the Pick and Place sample is driven by joint torques here, not by
joint angles. The torques hold the arm against gravity and make its tool
behave like a mass on a spring and a damper around a target. The arm gives
way to a push, and it presses on a plate with a force that the spring sets.
It measures no force.

The page draws what goes on. A red ball is the target of the tool and a black
ball the tool point, and the red coil between them is the spring. A push is a
blue arrow with its force beside it. A bar beside the plate stands for what
the plate weighs, with the number over it. The panel on the picture names the
stage, says in one sentence what it shows, and gives the two numbers to watch:
how far the tool is from its target, and the force on the plate.

- **The law.** `impedance_controller.js` asks for the force
  `stiffness * (target - position) + damping * (target speed - speed)` on the
  tool point, and for a torque of the same kind against a turn of the tool.
  The joint torques are `J^T` times that force and torque, plus the torques
  that hold the arm against gravity.
- **The model.** `arm_dynamics.js` works out the Jacobian, the torques
  against gravity and the mass matrix from the table of bodies in
  `arm_model.js`. The Havok bodies are built from the same table.
- **Torques in Havok.** The motors of the joints are switched off. In every
  step each joint puts an angular impulse of torque x step on the body beyond
  it, and the opposite impulse on the body before it. Havok does the rest: no
  pose and no speed is written into a body.
- **What the controller reads.** The joint angles, and nothing else. The
  joint rates are the change of the angles from step to step, behind a
  low-pass filter of 4 ms.
- **Damping.** A damping ratio of 1 is the least damping that does not swing.
  It is worked out for the mass that the tool has to move while it keeps its
  rotation: 5.3 kg along X, 3.2 kg along Y and 3.2 kg along Z at home.
- **The plate.** A plate of 2 kg slides up and down on a joint, and a spring
  of 40 000 N/m carries it. The spring is a force that the page puts on the
  plate in every step, from how far the plate is pressed down. What the plate
  weighs is the force of that spring less its own weight. The controller does
  not get this number.
- **A push** is a force that the page puts on the hand at the tool point.
- **Position control**, for comparison, is that of the other samples: the
  velocity motors of Havok follow the joint angles of the target pose.
- `arm_model.js`, `arm_dynamics.js`, `impedance_controller.js`,
  `impedance_programs.js` and `task_state_machine.js` do not depend on
  Babylon.js or Havok. This sample steps physics and the controller at
  **960 Hz**, four times as often as the other samples.

Auto Demo runs six stages in 78 s and starts again:

| Stage | What happens | Result |
|:--|:--|:--|
| 1. Float | No spring, a damper of 40 N s/m, and a push of 4 N for 2.5 s | The tool goes at 0.100 m/s, which is 4 N / 40 N s/m. It moves 0.25 m and stays there |
| 2. Spring | 200 N/m. A push of 20 N along X, along Z and down, then 2000 N/m | The tool gives way by 99.97, 100.00 and 99.90 mm, which is 20 N / 200 N/m, and comes back within 0.11 mm. With 2000 N/m it gives way by 10.00 mm |
| 3. Touch | The target goes 30 mm into the plate, with 500 N/m and with 3000 N/m | The tool stops on the plate. The plate weighs 14.55 N and 81.85 N; stiffness x the distance of the tool from its target is 14.57 N and 81.87 N |
| 4. Wipe | 1500 N/m, the target 20 mm inside the plate, and 0.3 m across it | 28.1 to 28.3 N all the way. The tool trails its target by 7.9 mm, which is a friction of 0.42 x the force |
| 5. Position control | The 30 mm of stage 3, with the joints driven in position | The plate weighs 316 N and sinks 7.9 mm |
| 6. Too stiff | 20 000 N/m with a damping ratio of 1 | The torques of joints 1 and 4 go to their limits. The program fails after 0.2 s with "The arm shakes" |

What shows that the torques do what the model says:

| Measured | Result |
|:--|:--|
| A torque on one joint that turns rigid bodies by 0.1 rad in 1 s, with gravity held and no spring | Joints 1 to 6 turn by 99.9, 100.3, 92.7, 100.7, 103.8 and 100.1% of that |
| Gravity held by the torques of the model alone, with no spring and no damper | The tool drifts 7.8 mm in 1 s. Of the 44 N m that joint 3 holds, 0.06 N m are left over |
| The way back after a push of 20 N down, 800 N/m | Within 1.1% of a mass of 3.2 kg on that spring with a damping ratio of 1. With a ratio of 0.3 within 2.0%, and the tool swings 36.4% past its target (theory 37.2%) |
| The same along X and along Z | Within 4.3% and 2.1% |
| The plate under a force of 30 N | It weighs 30.000 N and sinks 0.750 mm |
| The stiffest spring | 6000 N/m with a ratio of 1 holds, 8000 N/m shakes. It is the damping across the arm that counts: 300 N s/m holds and 350 N s/m shakes, while 900 N s/m along X or Y holds |

With Auto Demo off, the sliders set the stiffness (0 to 4000 N/m, 400 N/m at
first), the damping ratio (0 to 1.2), a push on the tool along X, Y and Z (up
to 40 N) and the height of the target (200 mm below home to 100 mm above it;
the plate is 140 mm below). **Run Program** runs the chosen scenario.

Things to know:

- **Havok slows what hangs in a joint and moves slowly.** A body in a joint
  whose centre moves slower than about 0.1 m/s loses speed step by step, at
  0.21 m/s^2, until it stands. This does not depend on its mass, on its
  damping (0 here) or on whether it may fall asleep, and a body that turns
  about its own centre is left alone. A box that hangs on a hinge 0.3 m above
  its centre and is set swinging at 0.1 rad/s should swing 20.5 mrad to each
  side; it stops at 6.2 mrad and stays there. For an arm that is driven by
  torques this is friction in every joint. A torque that should turn joint 1
  by 0.1 rad in a second turned it by 0.0033 rad, and the floating tool of
  stage 1 went at 0.06 m/s instead of 0.1 m/s.
- **This sample makes the gravity of the world a million times weaker.** What
  Havok takes from the speed goes with the gravity of its world: 4 times the
  gravity takes 4 times as much (and a world without gravity takes as much as
  one with 9.81 m/s^2). So the world has 9.81e-6 m/s^2, and every body takes
  gravity a million times over (`setGravityFactor`). The bodies weigh what
  they did. The pendulum then swings 20.45 mrad, with a period of 1.2865 s
  (theory 1.2862 s), and still 20.2 mrad after 4 s. The other samples drive
  their joints with motors and were left as they are.
- **A joint of Havok does not pass a torque on to the whole arm in one step.**
  In the step after a torque on joint 1 only the rotating base turns, 14 times
  as fast as the whole arm would; the rest follows over the next five steps.
  For joint 4 it is 7 times. The ratio is the same at 240 and at 960 Hz. A
  damper that answers the rate of single steps works against that light body
  alone. This is why the rates are filtered, why the steps are short, and why
  the damping across the arm cannot go above 300 N s/m. At 240 Hz a spring of
  800 N/m with a damper of 78 N s/m shook with filters of 8 and of 16 ms, and
  without the filter the arm shakes at 960 Hz too.
- The angular velocity that Havok has for a body was not used: for a link of
  the wrist it is 0.07 rad/s while the arm rests. The plate has 3.8 mm/s
  while it rests, so its damper takes its speed from its position too.
- The torques against gravity come from the model, and the model is off by
  0.1%. With no spring and no damper the arm therefore creeps: 0.5 mm/s with
  the damper of stage 1. A spring holds the tool a little off its target:
  0.1 mm with the 200 N/m of stage 2.
- The plate does not weigh stiffness x 30 mm in stage 3, because it gives:
  with 3000 N/m the tool is 2.6 mm below where the fingertips first met the
  plate, of which the plate sinks 2.0 mm. What holds is stiffness x the
  distance that is left between the tool and its target.
- The tool is held against a turn by a spring of 400 N m/rad across its axis
  and 20 N m/rad about it. It turns a little when it is pushed along X or Z,
  which is why those two follow the mass on a spring less closely than Y.
- The torques that speed asks for (Coriolis and centrifugal) are left out.
  The tool moves at 0.2 m/s at most.
- In position control the force is what the motors can give, not what a
  spring sets. In stage 6 the torques stay within the limits of the joints
  (160 and 60 N m for joints 1 and 4) while the arm shakes.
- The friction of the plate is 0.4 and that of the fingers 0.5.
- The balls, the coil, the arrow, the bar and the signs are drawn only: none
  of them is a body of Havok. The coil ends on the tool point and on its
  target, the arrow is 20 mm long per newton (180 mm at least), and the bar
  is 2.5 mm high per newton and turns red above 100 N.
- Only the floor takes shadows, and the lines of the collision shapes are
  drawn at 30%, as in the LiDAR Sensor sample.

**Pause** freezes physics and the controller, **Step** advances one 1/960 s
tick, and **Reset** restores the initial state and the sliders.

```text
examples/
  babylonjs/
    havok/
      impedance_control/
        index.html
        index.js
        arm_model.js
        arm_dynamics.js
        impedance_controller.js
        impedance_programs.js
        task_state_machine.js
```

## Validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Arm dynamics | For 50 random poses the torques against gravity are the slope of the potential energy within 6e-9 N m, the Jacobian is the slope of the tool point within 2e-10, and the mass matrix is symmetric. The inertia of the tool times `J M^-1 J^T` is 1. At home: 5.32, 3.16 and 3.21 kg, and -39.93 and -44.08 N m on joints 2 and 3 |
| Controller | The force of the spring and the damper, the torque against a turn about the axis of the tool and across it, and the turn between two rotations on known numbers. For 50 random poses the joint torques do the work of the force on the tool within 1e-14, and the speed of the tool is that of the model. Torques beyond a limit are cut and reported |
| Arm in Havok | 11 bodies where the model has them, the tool point at home, steps of 1/960 s |
| Slow bodies in joints | In the world as Havok has it by default the pendulum reaches 6.2 mrad instead of 20.5 and does not swing, and a torque turns joint 1 by 3.3% of what it should. In the world of this sample the pendulum reaches 20.45 mrad, still has 20.2 mrad after 4 s, and has a period of 1.2865 s (theory 1.2862 s) |
| Torque on a joint | 99.9, 100.3, 92.7, 100.7, 103.8 and 100.1% of the angle of rigid bodies |
| Gravity held | 7.8 mm of drift in 1 s without spring and damper; 0.06 N m left over on joints 2 and 3 |
| Plate | 0.000 N empty; 30.000 N and 0.750 mm under 30 N |
| Float | 0.09996 m/s for 4 N and 40 N s/m; 0.25 m; 0.5 mm/s before and after |
| Spring | 99.966, 99.996 and 99.896 mm for 20 N and 200 N/m; 9.999 mm for 2000 N/m; back within 0.11 mm; 24% of the torque of a joint at most |
| Mass on a spring | Down 1.1% and, with a ratio of 0.3, 2.0% from the theory, with 36.4% past the target (37.2%); along X 4.3%, along Z 2.1% |
| Touch | 14.55 N for 14.57 N of the spring; 81.85 N for 81.87 N; the tool goes 2.6 mm into the plate at most |
| Wipe | 28.13 to 28.26 N over 0.292 m; the tool keeps its height within 0.5 mm; drag 7.9 mm, friction 0.42 |
| Position control | 316 N, 3.9 times the stiff spring |
| Too stiff | 20 000 N/m fails with "The arm shakes" after 0.22 s, with every torque within its limit. 6000 N/m holds, with 277 N s/m across the arm. A damping of 400 N s/m across the arm shakes; 250 N s/m across with 900 N s/m along X and Y holds |
| Sliders | 1000 N/m, a ratio of 0.8, a push of 10 N along Z and a target 50 mm lower: the tool gives way by 10.000 mm and is 50 mm lower. The sliders are locked while the Auto Demo runs |
| Display | A push of 20 N along X: an arrow of 0.4 m from the tool point along X with "20 N" on its sign, a coil from the tool point to its target, and "100 mm" on the panel. After the push the arrow, its sign and the coil are gone. In position control the bar is 0.79 m high, which is 316 N x 2.5 mm, and red, with "316 N" on its sign, and there is no coil. The panel names the stage of the Auto Demo |
| Pause and Step | Paused physics did not advance; a step is one tick of the physics and of the controller |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Auto Demo loop | The six stages in 78 s: five done, and "The arm shakes" |
| Physics shapes and reset | The physics viewer draws each of the 14 bodies; 12 resets through the six scenarios restored the same object counts, and Reset restores the sliders |
| Real-time run | 84 s with the render loop: the six stages and 6.2 s of the next loop, without console errors. Simulated time kept pace with the clock |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/impedance_control/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/impedance_control/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/impedance_control/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/impedance_control/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/impedance_control.js')).runImpedanceControlTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/impedance_control.js')).runImpedanceControlTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/impedance_control.js')).runImpedanceControlTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/impedance_control.js')).runImpedanceControlTests();
```

[Back to the list of samples](../../README.md#samples)
