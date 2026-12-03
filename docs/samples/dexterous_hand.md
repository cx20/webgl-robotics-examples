# Dexterous Hand

[<img src="../../assets/screenshot/dexterous_hand.jpg" width="480" alt="Dexterous Hand">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/dexterous_hand/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/dexterous_hand/) | [`examples/babylonjs/havok/dexterous_hand/`](../../examples/babylonjs/havok/dexterous_hand/) | [`tests/dexterous_hand.js`](../../tests/dexterous_hand.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/dexterous_hand/) | [`examples/threejs/physx/dexterous_hand/`](../../examples/threejs/physx/dexterous_hand/) | [`tests/threejs-physx/dexterous_hand.js`](../../tests/threejs-physx/dexterous_hand.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/dexterous_hand/) | [`examples/playcanvas/ammojs/dexterous_hand/`](../../examples/playcanvas/ammojs/dexterous_hand/) | [`tests/playcanvas-ammojs/dexterous_hand.js`](../../tests/playcanvas-ammojs/dexterous_hand.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/dexterous_hand/) | [`examples/rhodonite/rapier/dexterous_hand/`](../../examples/rhodonite/rapier/dexterous_hand/) | [`tests/rhodonite-rapier/dexterous_hand.js`](../../tests/rhodonite-rapier/dexterous_hand.js) |

A hand with four fingers and a thumb holds a can, a cube and a ball, and rolls
a roller between its fingertips. Nothing is fixed to the hand: friction holds
what it holds, and when the fingers press too little, it falls. The hand has
no camera and no force sensor. It knows its joint angles, and nothing else.

There is no arm. The forearm is fixed in the air, and each thing stands on a
stand that goes down into the floor once the hand has it. The panel on the
picture names the stage, says in one sentence what it shows, and gives the two
numbers to watch. Red balls are the targets of the fingertips.

- **The hand** has 22 joints: four in each finger (one that spreads it and
  three that bend it), four in the thumb (one that turns it to face the
  fingers and three that bend it), and two in the wrist (turn and bend). It
  is 23 bodies: forearm, wrist, palm, and a knuckle and three links for each
  finger. The fingers are 86, 94, 87 and 69 mm long and 16 mm thick (the
  little finger 14 mm), the thumb is 94 mm long and 18 mm thick.
- **Joint torques.** The motors of the finger joints are switched off, except
  while the hand wraps. In every step the controller works out a torque for
  each joint and gives it to Havok, as in the
  [Impedance Control](impedance_control.md) sample. A finger that goes to a
  pose follows its joint angles, with the mass matrix of the finger.
- **A virtual spring at each fingertip** pulls the tip to a target, with
  600 N/m (the thumb 1500 N/m), and the torques hold the finger against
  gravity. The spring can have a cap along one line: then the tip presses with
  a known force there, whatever gives way, and is held by the spring across
  that line.
- **What the hand feels.** A spring that is at its cap while the tip has
  stopped is on something. This is how the fingers find a thing: they close
  with 0.3 N until all of them are on it, and press harder only then, so that
  the first finger does not push the thing over.
- **Wrapping.** For the can the velocity motors of Havok close every joint
  with no more than a small torque, until no joint moves. Nothing tells the
  fingers the shape of the can.
- **The pad of a fingertip** is a short capsule across the finger: the round
  end of the last link, drawn out by 4 mm to either side. Why it is not a
  ball is told below.
- **Friction** is 0.8 between the hand and what it holds, and 0.2 on the
  stand.
- `hand_model.js`, `finger_kinematics.js`, `finger_controller.js`,
  `grasp_programs.js` and `task_state_machine.js` do not depend on Babylon.js
  or Havok. Physics and the controller step at **960 Hz**.

Auto Demo runs six stages in 115 s and starts again:

| Stage | What happens | Result |
|:--|:--|:--|
| 1. A can in the whole hand | The fingers wrap a can of 56 mm and 150 g. The stand goes away, the wrist turns the palm down by 90 degrees, bends by 35 degrees and comes back | The can moves 1.8 mm in the hand as the stand leaves it, and 0.05 mm while the wrist turns |
| 2. A cube between two fingertips | Thumb and index pinch a cube of 30 mm and 30 g with 3 N | The springs push with 3.00 N. The cube moves 0.19 mm as the stand leaves it, and 0.00 mm after that |
| 3. A ball between three fingertips | Thumb, index and middle finger hold a ball of 45 mm and 50 g with 2 N each, and the wrist turns 40 degrees to either side | The ball stays, 2.3 mm from where it was. It has turned by 21 degrees between the fingertips: see below |
| 4. How little force holds the cube | The thumb holds the cube against the index and the middle finger, which press with 3 N together and then less and less, by 0.25 N every second | Friction on both sides has to carry the cube: m g / (2 x friction) = 0.18 N from each side. The cube begins to sink at 0.31 N and is lost at 0.15 N |
| 5. A roller rolled between the fingertips | Thumb, index, middle and ring finger hold a roller of 24 mm, 70 mm long and 30 g. The tips go around it by 22.5 degrees, by 45 degrees the other way, and back | The roller turns by 47.8 degrees, to -48.4 degrees, and back to -4.5 degrees. From their joint angles the fingers say 44.1, -47.4 and -1.4 degrees |
| 6. A whole turn, grasp by grasp | The fingers roll the roller as far as they reach, the stand comes up and takes it, and the fingers let go and take it again: four times | The roller has turned by 363 degrees, for the 360 that were planned. The fingers say 349 degrees |

How the roller is rolled:

- Seen along the roller, the thumb is on one side and three fingers are on the
  other. The middle finger is 30 degrees to one side of the point across from
  the thumb, and the index and the ring finger are 30 degrees to the other
  side. The middle finger presses with 2 N and the other two with 1 N each,
  so that nothing turns the roller over; the thumb holds against all three.
- To roll it, all four tips go around the axis of the roller. A tip of radius
  b that goes around a roller of radius r by an angle, and whose last link
  turns by another angle as the finger bends, turns the roller by
  (1 + b / r) x the first angle - (b / r) x the second. In stage 5 the index
  goes around by 21.7 degrees while its last link turns back by 16.2 degrees:
  that makes 47.0 degrees, and the roller turns by 47.5. A tip that did not
  turn would make 36.2 degrees.
- The whole turn is planned with this rule and the inverse kinematics of the
  fingers: four grasps of 22.7 degrees to either side, 90 degrees each. The
  four grasps turn the roller by 88, 94, 90 and 93 degrees.
- The roller does not stay quite where it was while it rolls. Before and
  after every roll the fingers work out where its axis is, as the point that
  is the right distance from all four tips, and bring it back: by 0.2 to 2 mm.
- The thumb is a spring of 1500 N/m, and the 3.4 N of the fingers push it
  back by 2.3 mm. Before the roll its target goes forward by as much.

What shows that the hand holds by friction:

| Measured | Result |
|:--|:--|
| The least force for the cube, friction 0.8 | m g / (2 x friction) = 0.184 N. It begins to sink (0.3 mm) at 0.31 N and is lost (5 mm) at 0.154 N, while the force goes down by 0.25 N every second |
| The pinch with a friction of 0.2, where friction needs 0.74 N | With 0.3 N the cube falls when the stand leaves: "The hand has lost what it held". With 1.5 N it stays |
| The pinch with a cube of 200 g, which needs 1.23 N | 3 N hold it |
| The hand at rest | Every fingertip is within 0.13 mm of where the joint angles say |

With Auto Demo off, **Run Program** runs the chosen grasp. Three sliders set
the force of one finger (0.3 to 4 N), the mass of the thing (10 to 300 g) and
the friction of the fingers and the thing (0.2 to 1.2). Moving a slider turns
the Auto Demo off and makes a new scene. **Reset** brings everything back.

Things to know:

- **Havok makes two contact points for a capsule, one for each end, and puts
  the friction between them.** It does so even when one end is 22 mm away
  from what the capsule touches. With the whole last link of a finger as one
  capsule, leaning on the cube at 45 degrees, the friction was 6.6 mm away
  from where the finger touched, and the cube turned between the fingertips
  by 14.6 degrees. This is why the pad is a shape of its own.
- **In Havok a thing that is held at single contact points creeps, at any
  force.** A cube between a fixed ball and a ball that a constant force
  pushes, with no hand at all, sinks by 0.25 mm/s at 0.35 N and by 0.66 mm/s
  at 1.5 N, where friction needs 0.18 N. Between two capsules of 2 mm it
  sinks by 0.001 mm in 10 s. A capsule has two contact points, and that is
  enough. This is why the pad is a capsule and not a ball.
- **The ball of stage 3 turns in the fingers** for the same reason: a ball
  touches a pad at one point. It turns by 2 to 3 degrees every second, 21
  degrees in all, and does not fall. This is Havok, and
  the sample shows it as it is.
- **The pad lies across the finger because of the roller.** Round tips touch
  a roller at one point each, and four points cannot keep a roller from
  leaning by their forces alone; the rest is friction, which creeps. With
  round tips the roller leaned by 8 degrees after one roll. A pad across the
  finger lies along the roller and touches it at two points 8 mm apart: with
  it the roller leans by less than 2 degrees. On the flat face of the cube
  the two points do what those of a pad along the finger did.
- **Two more grasps of the roller did not work**, and the reason is in the
  mechanics, not in Havok. With the fingers straight across from the thumb a
  round thing is held by friction alone sideways: it crept out by 1.4 mm in
  2 s. With the index above and the middle finger below that line, and no
  ring finger, the two push across the roller at two places 21 mm apart
  along it, and turn it over: it leaned by 32 degrees. This is why the ring
  finger takes part and the middle finger presses twice as hard.
- **A joint of Havok is only as stiff as the lighter of its two bodies
  allows.** With the knuckle as a ball of 15 g a finger hung 0.94 mm to the
  side under its own weight, and 2.1 mm when it carried the cube. The
  knuckle has the same mass and 30 times the moment of inertia now, and the
  finger hangs 0.2 mm. The wrist link has 10 times the moment of inertia of
  its box for the same reason. Both are stated in `hand_model.js`.
- **The gravity of the world is a million times weaker, and every body has a
  gravity factor of a million.** Havok slows down bodies in joints that move
  slowly, by an amount that goes with the gravity of its world; the
  [Impedance Control](impedance_control.md) page tells how this was found.
- The torques reach the joints two steps late, as in the Impedance Control
  sample, and the rates of the joints are means over two steps.
- **Stage 4 uses three fingers.** A cube that is pinched between two tips a
  little above its centre is a pendulum on the line between them, and it
  swung before it slipped. With two fingers on one side it cannot.
- **Stage 6 is not finger gaiting.** A hand that keeps the roller in the air
  needs fingers to spare while the others let go. Here the stand takes the
  roller between two grasps.
- The stand is smooth (friction 0.2) so that a thing can slide a little when
  the fingers close on it, and it is moved by Havok as an animated body.
- The fingers "say" a little less than the roller turns (349 for 363
  degrees). The tips slip a little on the roller where the four fingers do
  not agree: in stage 5 they say 47.0, 41.8 and 43.3 degrees for one roll.
- The can is a prism of 16 sides, and so is the roller: Havok keeps a convex
  hull of 16 sides as it is. They are drawn as they are.
- **Show Physics Shapes** is off at first, because the hand alone is 23
  bodies. The pad of each fingertip is drawn as the capsule that it is.

## Validation

Measured in headless Chrome with WebGL 2, at 960 Hz:

| Check | Result |
|:--|:--|
| Hand | Five fingers, 22 joints, 23 bodies |
| Finger kinematics | The Jacobian is the derivative of the tip within 5e-8; the joint angles found for 100 tips bring the tip there |
| Hand at rest | The tips are within 0.13 mm of where the joint angles say; no joint faster than 0.05 rad/s |
| Power grasp | Done in 13.4 s. The can moves 1.79 mm as the stand leaves, 0.05 mm with the wrist at -90 degrees, 0.05 mm when it is back |
| Pinch | Done in 7.6 s. Index 3.000 N, thumb 3.004 N; 0.19 mm as the stand leaves, 0.00 mm after |
| Tripod | Done in 10.7 s. The ball 2.32 mm from where it was, turned by 21.4 degrees |
| Least force | Friction needs 0.184 N; sinking from 0.307 N; lost at 0.154 N |
| Rolling | 47.8 degrees one way (the fingers say 44.1, planned 44.0), -48.4 the other way, -4.5 at the end; the roller 0.75 mm from where it was and leaning by 1.8 degrees |
| Whole turn | Four grasps of 22.7 degrees to either side; 362.8 degrees, and the roller stands on the stand |
| Sliders | Friction 0.2: 0.3 N loses the cube, 1.5 N holds it. A cube of 200 g is held with 3 N |
| No leak | The same numbers of meshes, materials, bodies, shapes and joints after new scenes |
| Physics shapes and reset | The shapes are not drawn at first. Switched on, the physics viewer draws each of the 26 bodies. Reset restores stage 1, the sliders and the Auto Demo |
| Real-time run | 122 s with the render loop: the six stages, all done, and 7 s of the next loop, without console errors. Simulated time kept pace with the clock |
| Responsive layout | No horizontal overflow with the page 390 px wide, in the narrow layout |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/dexterous_hand/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/dexterous_hand/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/dexterous_hand/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/dexterous_hand/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/dexterous_hand.js')).runDexterousHandTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/dexterous_hand.js')).runDexterousHandTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/dexterous_hand.js')).runDexterousHandTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/dexterous_hand.js')).runDexterousHandTests();
```

[Back to the list of samples](../../README.md#samples)
