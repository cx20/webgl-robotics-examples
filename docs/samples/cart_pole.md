# Cart Pole

[<img src="../../assets/screenshot/cart_pole.jpg" width="480" alt="Cart Pole">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/cart_pole/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/cart_pole/) | [`examples/babylonjs/havok/cart_pole/`](../../examples/babylonjs/havok/cart_pole/) | [`tests/cart_pole.js`](../../tests/cart_pole.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/cart_pole/) | [`examples/threejs/physx/cart_pole/`](../../examples/threejs/physx/cart_pole/) | [`tests/threejs-physx/cart_pole.js`](../../tests/threejs-physx/cart_pole.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/cart_pole/) | [`examples/playcanvas/ammojs/cart_pole/`](../../examples/playcanvas/ammojs/cart_pole/) | [`tests/playcanvas-ammojs/cart_pole.js`](../../tests/playcanvas-ammojs/cart_pole.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/cart_pole/) | [`examples/rhodonite/rapier/cart_pole/`](../../examples/rhodonite/rapier/cart_pole/) | [`tests/rhodonite-rapier/cart_pole.js`](../../tests/rhodonite-rapier/cart_pole.js) |

A pole stands on a hinge on the front of a cart. Nothing holds it up: the
motor can only push the cart along its track, so the cart keeps moving under
the pole. A linear quadratic regulator (LQR) works out the force of the
motor from the equations of motion, linearized about the top. From hanging
down, the cart first swings the pole up by giving it energy, and the LQR
catches it near the top. The pole falls when a push is too big for the motor,
or when the controller sees the pole too late.

The page draws what goes on. The blue arrow over the cart is the force of
the motor, and a red arrow at the top of the pole is a push. A green mark
shows where the cart is wanted. In the stages of balance and move, a grey
cart and pole show what the linear model says should happen, next to what
Havok does. The panel on the picture names the stage, says in one sentence
what it shows, and gives the angle of the pole, the place of the cart and the
force of the motor.

- **The rig.** The cart weighs 1 kg and slides on a slider joint along the
  track; it cannot turn. The pole is a square bar 0.6 m long, 25 mm thick, of
  0.2 kg, on a hinge joint 0.1 m in front of the cart, so that it can swing
  right round under the track, which stands 1.1 m high. The cart can go 1.0 m
  either way from the middle; beyond that, fixed end stops stop it. The pole
  touches nothing, and neither joint has a motor or friction.
- **The equations.** With `x` the place of the cart, `theta` the angle of the
  pole from straight up, `l` from the hinge to the middle of the pole and `J`
  the moment of inertia of the pole about the hinge:
  `(M + m) x'' + m l cos(theta) theta'' - m l sin(theta) theta'^2 = F` and
  `m l cos(theta) x'' + J theta'' - m g l sin(theta) = 0`.
  `cart_pole_model.js` has them, the model linearized about the top, and the
  energy of the pole.
- **The LQR.** `cart_pole_lqr.js` makes the linear model discrete for one
  step of 1/960 s, and solves the discrete Riccati equation by the
  structure-preserving doubling algorithm, in 15 steps. With weights of 10,
  100, 1 and 1 on the place of the cart, the angle and their rates, and 0.1 on
  the force, the gains are `K` = -9.90, -69.86, -11.27, -12.67, and the force
  is `-K (state - wanted)`, cut at 20 N. The poles of the loop are
  -8.39 +/- 3.36i and -1.32 +/- 1.04i 1/s.
- **The swing-up.** The energy of the pole, `J theta'^2 / 2 + m g l (cos(theta) - 1)`,
  is 0 when it stands still at the top. The cart accelerates by 30 times the
  energy that the pole lacks, along the swing (Astrom and Furuta), at most
  5 m/s^2, and is held near the middle of the track; the force for that
  acceleration comes from the equations. The LQR takes over when the pole is
  within 20 degrees of the top, with no more than 0.15 J too much or too
  little.
- **The controller** reads where the cart is and the angle of the pole, and
  nothing else. The rates are the change of the readings from step to step;
  the velocities that Havok has for the bodies are not used. It can see the
  readings late: a delay keeps the readings of the last steps, and the
  controller acts on the old one.
- **A fall.** In balance, a pole that leans more than 35 degrees has fallen,
  and the cart brakes with 100 N s/m (still at most 20 N).
- **A push** is an impulse across the top of the pole, in one step.
- **The motor** is a force that the page puts on the cart in every step.
- `cart_pole_model.js`, `cart_pole_lqr.js`, `cart_pole_controller.js`,
  `cart_pole_programs.js` and `task_state_machine.js` do not depend on
  Babylon.js or Havok. Physics and the controller step at **960 Hz**.

Auto Demo runs six stages in 86 s and starts again:

| Stage | What happens | Result |
|:--|:--|:--|
| 1. Free swing | Motor off; the pole hangs 15 degrees off and swings | A period of 1.1943 s. The equations give 1.1951 s, and 1.2690 s with the cart held still: the cart swings 26 mm against the pole. The centre of mass of cart and pole moves 0.0034 mm along the track. The swing loses 0.30 of its 14.97 degrees in 6 s |
| 2. Balance | The LQR brings the pole up from 5 degrees | Within 0.0028 degrees RMS of the linear model, 0.011 degrees at most. 6.1 N at most; at the end within 0.01 degrees and 0.3 mm |
| 3. Pushes | Pushes of 0.05, 0.10 (the other way) and 0.14 N s on the top of the pole, then one of 0.3 N s | The first three are made up for: the pole leans 6.4, 13.4 and 20.3 degrees at most, and the cart runs up to 0.85 m; the motor is at its limit for 0.05 s on the second and 0.11 s on the third. The fourth is too big: the pole falls 0.11 s later, and the cart brakes |
| 4. Move | To +0.6 m, to -0.6 m and back to the middle, with the pole up | The cart first goes 26.6 mm the wrong way (the linear model: 26.7 mm), so that the pole leans the way it is going. Within 3 mm of each place, and within 0.032 degrees RMS of the linear model |
| 5. Swing-up | From hanging straight down | Caught after 3.15 s, 19.9 degrees from the top at 95 degrees/s. The cart goes 0.52 m to the left at most. Upright at the end |
| 6. Delay | The controller sees the state 20, 40, 50 and then 80 ms late, with a push of 0.05 N s each time | The pole leans 6.7, 7.5 and 10.7 degrees at most after the push. At 80 ms the swings grow and the pole falls 0.9 s after the push. The linear model stands no more than 61.5 ms |

What shows that the sample does what its model says:

| Measured | Result |
|:--|:--|
| The linear model against the full equations at the top | A and B within 9e-12 of their differences |
| The discrete model against the linear equations stepped finely | Within 2e-14 |
| The Riccati equation for the solution | Holds within 2e-16 |
| The full equations without a force, for 4 s | Energy and centre of mass kept within 1e-9; the small swing has the period of the formula within 1e-4 s |
| The free swing in Havok | The period within 0.07% of the equations |
| Balance and move in Havok | Within 0.003 and 0.032 degrees RMS of the linear model |

With Auto Demo off, the sliders set the force limit of the motor (5 to
40 N), the weight on the place of the cart (1 to 100) and the delay of the
controller (0 to 100 ms). They are taken when a program starts. **Run
Program** runs the chosen scenario, **Push the Pole** gives a push of
0.1 N s either way at any time, and a box hides the linear model.

Things to know:

- **The world has the weak gravity of the Impedance Control sample.** Havok
  slows bodies in joints that move slowly, by an amount that grows with the
  gravity of the world, and a pole that stands nearly still at the top is
  such a body. The world has 9.81e-6 m/s^2, and every body takes gravity a
  million times over (`setGravityFactor`). Without that, the free swing is
  6.7% slower (1.2757 s) and loses 15.9% of its swing in 6 s instead of 2.0%.
  See [Impedance Control](impedance_control.md).
- **Havok damps a swing a little in every step.** The free swing of 15
  degrees loses 1.15 degrees in 6 s at 240 steps a second, 0.59 at 480 and
  0.30 at 960: in proportion to the step. That is why this sample steps at
  960 Hz, where the other samples step at 240 Hz.
- **The pole is held until a program starts.** It is a body that Havok does
  not move (animated) until a program starts or Push the Pole is pressed;
  then it is let go from rest. Otherwise it would start to fall before the
  LQR is on.
- **The force of the motor is cut at 20 N, and the LQR does not know it.**
  The gains are those of the linear model without a limit. On the second
  and third pushes and in the delay stage the force stays at the limit for a
  while.
- **The longest delay of the linear model is a little optimistic.** It is
  found on the linear model without the limit of the force. In Havok a delay
  of 60 ms already makes the pole swing with growing swings for a while, with
  the motor at its limit; 50 ms is the last delay in the demo.
- **After a fall the cart brakes, but can come near an end stop.** In the
  delay stage the cart stops 31 mm before the left end stop.
- The end stops are fixed boxes, not springs. No program runs into them: a
  program fails if the cart touches one while the controller is on.
- The grey cart and pole, the arrows, the green mark and the marks on the
  track every 0.1 m are drawn only: none of them is a body of Havok. The
  arrow of the motor is 20 mm long per newton.
- Only the floor takes shadows, and the lines of the collision shapes are
  drawn at 30%, as in the LiDAR Sensor sample.

**Pause** freezes physics and the controller, **Step** advances one 1/960 s
tick, and **Reset** restores the initial state and the sliders.

```text
examples/
  babylonjs/
    havok/
      cart_pole/
        index.html
        index.js
        cart_pole_model.js
        cart_pole_lqr.js
        cart_pole_controller.js
        cart_pole_programs.js
        task_state_machine.js
```

## On the other stacks

The three other stacks run the same modules, programs and tests; what their
engines do differently is in their notes, with the numbers.

- **They keep the energy of the swing.** The free swing loses 0.003 degrees
  (PhysX) and 0.0003 degrees (Ammo.js) of its 15 degrees in 6 s, and gains
  0.0016 degrees with Rapier, against 0.30 degrees with Havok; the period
  is that of the equations, 1.19507 s. None of them needs the weak gravity.
  They keep 960 Hz all the same, so that the LQR, the delays and the pushes
  are those of this page.
- **The stages give the same numbers within a few percent:** balance within
  0.0030 to 0.0044 degrees RMS of the linear model, the swing-up caught after
  3.18 s, 26.7 mm the wrong way in the move, and the fall at a delay of 80 ms
  (0.57 s after the push with Rapier, 0.89 s with the others).
- With Ammo.js and Rapier the bodies must not sleep: a balanced pole was
  frozen 0.23 and 0.88 degrees off the top.
- PhysX builds the cart and the pole as an articulation, which lets their
  centre of mass drift 0.05 mm in 6 s, and holds the pole before a program
  with the drive of its hinge instead of an animated body.

## Validation

Validation of the Babylon.js + Havok sample on Windows / headless Chrome (WebGL 2, SwiftShader); the other
stacks are validated in their notes:

| Check | Result |
|:--|:--|
| Model and LQR | The linear model, its discrete form and the Riccati solution check out (see above); the roots of a known polynomial; the poles of the loop on the left; the full equations keep energy and centre of mass, and the force for an acceleration gives it |
| Rig in Havok | 8 bodies; the masses and the moment of inertia of the pole as the model has them; the hinge at the height of the track; steps of 1/960 s |
| Free swing | A period of 1.1943 s against 1.1951 s, 2.0% of the swing lost in 6 s, 0.0034 mm of drift of the centre of mass. Without the weak gravity: 1.2757 s and 15.9% |
| Balance | 0.0028 degrees RMS from the linear model, 0.011 degrees at most |
| Pushes | 6.4, 13.4 and 20.3 degrees at most; the motor not at its limit on the first push, at it on the third; the fourth push makes the pole fall; no end stop touched |
| Move | 26.6 mm the wrong way against 26.7 mm; within 10 mm of each place; 0.032 degrees RMS |
| Swing-up | Caught after 3.15 s at 19.9 degrees; upright and in the middle at the end |
| Delay | 6.7, 7.5 and 10.7 degrees for 20, 40 and 50 ms; the pole falls at 80 ms; 61.5 ms for the linear model |
| Settings | A limit of 12 N, a weight of 40 and a delay of 30 ms are taken by the next program; the settings are locked while the Auto Demo runs, Push the Pole is not |
| Display | The force of the motor, the linear model and the wanted place in the move; the box hides the model; the push arrow for 0.35 s |
| Push the Pole | Pushes the pole with no program running |
| Pause and Step | Paused physics did not advance; a step is one tick of the physics and the controller |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Auto Demo loop | The six stages in 86 s, all done |
| Physics shapes and reset | The physics viewer draws each of the 8 bodies; 12 resets through the six scenarios restored the same object counts, and Reset restores the sliders |
| Real-time run | 83.6 s with the render loop for the six stages, without console errors. Simulated time kept pace with the clock (82.9 s) |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/cart_pole/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/cart_pole/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/cart_pole/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/cart_pole/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/cart_pole.js')).runCartPoleTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/cart_pole.js')).runCartPoleTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/cart_pole.js')).runCartPoleTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/cart_pole.js')).runCartPoleTests();
```

[Back to the list of samples](../../README.md#samples)
