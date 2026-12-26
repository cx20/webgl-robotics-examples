# Quadruped Robot

[<img src="../../assets/screenshot/quadruped_robot.jpg" width="480" alt="Quadruped Robot">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/quadruped_robot/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/quadruped_robot/) | [`examples/babylonjs/havok/quadruped_robot/`](../../examples/babylonjs/havok/quadruped_robot/) | [`tests/quadruped_robot.js`](../../tests/quadruped_robot.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/quadruped_robot/) | [`examples/threejs/physx/quadruped_robot/`](../../examples/threejs/physx/quadruped_robot/) | [`tests/threejs-physx/quadruped_robot.js`](../../tests/threejs-physx/quadruped_robot.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/quadruped_robot/) | [`examples/playcanvas/ammojs/quadruped_robot/`](../../examples/playcanvas/ammojs/quadruped_robot/) | [`tests/playcanvas-ammojs/quadruped_robot.js`](../../tests/playcanvas-ammojs/quadruped_robot.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/quadruped_robot/) | [`examples/rhodonite/rapier/quadruped_robot/`](../../examples/rhodonite/rapier/quadruped_robot/) | [`tests/rhodonite-rapier/quadruped_robot.js`](../../tests/rhodonite-rapier/quadruped_robot.js) |

With Babylon.js + Havok the robot has twelve joints: each hip also moves its leg
sideways. The other three stacks have eight joints so far. In all four stacks the
robot catches itself after a push; see
[Pushes with Havok](#pushes-babylonjs--havok), [with PhysX](#pushes-threejs--physx),
[with Ammo.js](#pushes-playcanvas--ammojs) and [with Rapier](#pushes-rhodonite--rapier).

Choose **Terrain** to restart on a flat floor, a 4% ramp rising 40 mm,
a 20 mm step, or eight uneven slabs between 4 and 24 mm high. The raised
surfaces are static colliders. Foot contact on any of them counts as support.
The controller uses the same gait without advance terrain information.
All four stacks completed these courses in the normal Crawl and Trot scenario,
without a guide.

Quadruped Robot uses four physical two-link legs, with Hip and Knee velocity
motors on every leg. Analytic foot IK converts stance/swing targets into the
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

**Balance** restarts the robot in one of these modes:

| Mode | Guide | Control |
|:--|:--|:--|
| Balance control, no guide (default) | None | Sway, levelling, steering and steps after pushes, with Havok to the side as well |
| Eight joints, no capture steps (Havok only) | None | Sway, levelling and steering |
| Balance control, no capture steps (PhysX, Ammo.js and Rapier) | None | The same |
| No control, no guide | None | The gait alone |
| Planar balance guide | A joint locks roll, yaw and lateral drift | The gait alone |

With eight joints a leg has a hip and a knee joint for motion forward and back,
and no joint for motion to the side. A foot therefore cannot step sideways to
catch the body.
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
| Babylon.js + Havok | Control, twelve joints | Success | 2.69 m | 1.2 deg | 0.75 m | 1.5 deg | 18 mm |
| | Control, eight joints | Success | 2.73 m | 1.5 deg | 0.74 m | 1.2 deg | 45 mm |
| | No control | Success | 2.64 m | 6.7 deg | 2.85 m | 10.3 deg | 211 mm |
| three.js + PhysX | Control | Success | 2.54 m | 1.3 deg | 0.34 m | 0.4 deg | 29 mm |
| | No control | Feet slipped during trot | 1.70 m | 6.6 deg | 1.19 m | 3.4 deg | 126 mm |
| PlayCanvas + Ammo.js | Control | Success | 2.57 m | 1.4 deg | 0.71 m | 0.9 deg | 24 mm |
| | No control | Feet slipped during trot | 2.00 m | 6.7 deg | 2.29 m | 3.1 deg | 96 mm |
| Rhodonite + Rapier | Control | Success | 2.65 m | 1.3 deg | 0.24 m | 0.5 deg | 25 mm |
| | No control | Trot did not make forward progress | 1.91 m | 6.6 deg | 0.59 m | 2.9 deg | 117 mm |

Slip is the sum over the four feet. On the guide it is 0.05 to 0.17 m, so the
free robot still slips more. The steering is not the cause: without it the slip
was about the same. With Havok, a foot that should stand also loses contact at
times: while one foot is in the air, the foot across from it lifts by 1.4 mm in
the median and 5 mm at most, and the support margin on the page is then
negative. With Rapier the feet that should stand are off the floor for 14 % of the time
in the crawl, by 2 mm at most, and for 21 % in the trot, by 3.5 mm in the median and 16 mm
at most. PhysX and Ammo.js did not show this.

On the ramp, the step and the slabs the largest tilt was 2.7 deg and the robot
stayed within 54 mm of its line. With twelve joints (Havok) it was 1.8, 1.7 and
3.5 deg, and 18, 20 and 56 mm. On the slabs that is worse than with eight
joints (2.7 deg and 46 mm), and the feet slip more, 1.7 m instead of 1.2 m. On the
step the tilt is slightly larger (1.4 deg with eight joints).

The damping of the simulated body (0.12 linear, 0.35 angular) is not what keeps
it upright: without that damping, the control walked the flat floor and the
slabs in all four stacks as well, with a largest tilt of 2.5 deg.

Walks of 8 to 14 s at the ends of the step length (60 and 220 mm) and the gait
frequency (0.2 and 1.0 Hz) did not fall in any stack. The largest tilt was
3.3 deg. The fastest trot has the most slip. Moving the frequency between 0.2 and 1.0 Hz during a trot did not make
the robot fall either; it leaned by up to 3.8 deg and left its line by up to
0.28 m (Havok).

The figures for the walks without damping and at the ends of the sliders are those
of the robot with eight joints. With twelve joints (Havok) walks of up to 45 s at the
ends of the sliders leaned by up to 2.9 deg and left the line by up to 0.17 m. When
the frequency swept between 0.2 and 1.0 Hz every 4 s during a trot, the robot leaned
by up to 4.3 deg, stopped once for a recovery and left its line by 0.29 m, against
2.8 deg and 0.11 m with eight joints.

With Ammo.js a standing robot creeps backwards by about 2 mm/s, on the guide as
well. Without the guide it also turns by 2.7 deg in two minutes.

## Pushes (Babylon.js + Havok)

**Left**, **Right**, **Forward** and **Back** push the middle of the body with 4 to
28 N s, as a constant force for 0.1 s. The robot weighs 10.8 kg, so 20 N s change
its speed by 1.9 m/s. The scenario **Pushed: 24 N·s to each side** pushes it to
the left during the crawl and to the right during the trot. It completes that
walk. With eight joints it falls at the first push, with or without the steps
described here.

The yellow dot is the capture point, the place over which the robot would come
to rest: the centre of mass plus its velocity times sqrt(height / g), here
0.29 s. [`quadruped-footsteps.js`](../../examples/quadruped-footsteps.js) plans
the answer. Like the balance control it only moves the foot targets.

- **Giving way.** Stiff legs skid or tip the robot over. The standing feet
  therefore let the body move on over them, all at one common speed, so that they
  do not work against each other. The point that carries the robot moves inside
  the feet on the floor and brakes the body.
- **Capture steps.** A foot in the air lands at the capture point plus its usual
  distance from the body, to the side as well as forward and back.
- **Recovery.** After a strong push the clock of the gait stops. The robot steps
  with diagonal pairs every 0.24 s until it is slow, level and back on its
  heading, usually after 2 to 3 s. The last two steps bring the feet home, and
  the walk starts from rest again. **Recovery / count** shows it.
  The limit for a recovery follows the rocking of the last two cycles, but only the
  rocking that is at least 0.1 s old; see
  [A push at the end of a half cycle](#a-push-at-the-end-of-a-half-cycle).
- **Course.** The feet also step sideways and around the body to hold the line and
  the heading. This replaces the steering by steps of different length.

The table counts the robots that were still up, on their heading and no longer
stepping 8 s after one push: twelve directions at four times, while standing, in
the crawl and in the trot, 144 pushes for each strength. These directions and
times were not the ones used to tune the control, but the choice between a few
last variants was made with them in view.

| Push | Eight joints, no capture steps | Twelve joints |
|--:|--:|--:|
| 12 N s | 143 | 144 |
| 16 N s | 133 | 144 |
| 20 N s | 68 | 140 |
| 24 N s | 17 | 124 |
| 28 N s | 3 | 80 |

What each part adds, for the same pushes. Here a robot counts that did not fall:

| Control | 20 N s | 24 N s | 24 N s to the side only (of 48) |
|:--|--:|--:|--:|
| Eight joints, no capture steps | 80 | 21 | 2 |
| Eight joints, steps forward and back | 133 | 76 | 8 |
| Twelve joints, feet land in their usual place | 120 | 55 | 27 |
| Twelve joints, no recovery | 98 | 42 | 9 |
| Twelve joints, steps forward and back only | 140 | 83 | 4 |
| All parts | 140 | 124 | 48 |

So most of the gain up to 20 N s comes from stepping at all; the legs stand 0.96 m
apart, and that is enough against such a push from the side. The sideways hips
decide the stronger pushes from the side. They do not catch every one: of 96 further
pushes exactly from the left or right during the walk, 94 of 24 N s and 95 of 20 N s
left the robot on its feet. One moment of the trot is weak: pushed to the left
4.4 to 4.5 s after the start, it fell at 20, 24 and 26 N s.

At 16 N s the largest tilt was 5 to 6 deg in the median instead of 9 to 13 deg.
The feet slip about as much as before.

**Limits.**

- Pushes from the front and the back are now the weak side: 32 of 48 at 24 N s.
- The robot ends elsewhere, by 0.4 m to the side in the median after 20 N s and 0.6
  to 0.7 m after 24 N s. On two feet it can brake only along the line between them,
  so a push to the side also sends it forward or back. In the pushed walk it
  covered 3.24 m for 1.66 m commanded.
- Strong pushes still throw it off the floor: at 24 N s all four feet were in the
  air for 0.1 s in the median and 0.2 s at most. Before a foot that lands early was
  allowed to stand there at once, with its leg stretching slowly, it was 0.28 s.
- A trot rocks the body on its own, with long steps at 0.6 Hz as much as a push of
  12 N s. Although the limit for a recovery follows that rocking, among 220 walks of
  25 s without a push, over the whole range of the sliders and on the flat floor and
  the slabs, 10 still stopped for a recovery, one of them on the flat floor and none
  with the default values. None fell.

**The hip joint.** One Havok constraint has both motors, as in the
[Humanoid Robot](humanoid_robot.md). The leg then needs a moment of inertia about
its own length of 0.01 kg m², which stands for the rotors of geared motors. With
that of a thin cylinder (0.0009 kg m²) it shook about its length at up to 15 rad/s,
and the foot was up to 0.4 m off its place in the air. With it the foot was within
2 mm.

### A push at the end of a half cycle

The limit for a recovery follows the largest rocking in each of the last half cycles. A
push that lasted across the end of a half cycle was first taken for such rocking: it
raised its own limit, and the recovery started late or not at all. The four times of the
pushes above do not meet that moment. Now rocking counts for the limit only after 0.1 s
(`confirm` in `quadruped-footsteps.js`), as long as a push lasts.

The table compares both for the same pushes: twelve directions, starting every 3 steps of
the simulation from 0.15 s before to 0.01 s after the end of two half cycles, 336 pushes
for each row. "Late" are the pushes after which the recovery started later without the
delay, or not at all. With the delay it never started later.

| Engine | Gait | Push | Late without the delay | Fallen without the delay | Fallen with it |
|:--|:--|--:|--:|--:|--:|
| Havok | Trot | 20 N s | 45 | 6 | 0 |
| Havok | Trot | 24 N s | 37 | 55 | 51 |
| Havok | Crawl | 20 N s | 42 | 0 | 0 |
| Havok | Crawl | 24 N s | 38 | 44 | 44 |
| PhysX | Trot | 20 N s | 50 | 0 | 0 |
| PhysX | Trot | 22 N s | 54 | 65 | 63 |
| PhysX | Crawl | 20 N s | 49 | 0 | 0 |
| PhysX | Crawl | 22 N s | 47 | 51 | 51 |
| Ammo.js | Trot | 20 N s | 44 | 8 | 4 |
| Ammo.js | Trot | 22 N s | 41 | 65 | 64 |
| Ammo.js | Crawl | 20 N s | 47 | 2 | 0 |
| Ammo.js | Crawl | 22 N s | 41 | 29 | 28 |
| Rapier | Trot | 20 N s | 50 | 3 | 2 |
| Rapier | Crawl | 20 N s | 50 | 4 | 2 |

One push, in the trot with PhysX, left the robot on its feet only without the delay. The
other falls that remain happen without the delay as well. The weak moment of the Havok trot
named above has another cause: the delay does not change it.

The delay has a price with Havok: 10 instead of 8 of the 220 walks without a push stopped
for a recovery. An earlier version left out the whole last half cycle for 0.2 s and caught
the same pushes, but in a similar set of 220 walks it raised the stops from 5 to 13. With
PhysX and Ammo.js none of the 220 walks stops, and with Rapier one does.

## Pushes (three.js + PhysX)

The robot has the same capture steps and recovery with the same settings, but its
eight joints let the feet step forward and back only. Pushes
[at the end of a half cycle](#a-push-at-the-end-of-a-half-cycle) were measured together with
Havok. The scenario **Pushed: 20 N·s back and forward** pushes it back during the crawl
and forward during the trot. It completes that walk; without capture steps it falls at the
first push.

The balance control steers the walk as before, and the feet turn the robot only while
it recovers. Without a push the normal scenario is therefore exactly the walk without
capture steps, on the flat floor, the ramp, the step and the slabs. Only when the body
rocks more do the feet give way a little: while the frequency swept between 0.2 and
1.0 Hz every 4 s during a trot, the robot leaned by up to 3.1 deg and left its line by
62 mm, against 3.2 deg and 64 mm.

The same 144 pushes for each strength as above. "Calm" robots were up, on their
heading and no longer stepping after 8 s:

| Push | Calm, no capture steps | Calm, capture steps | Not fallen, no capture steps | Not fallen, capture steps |
|--:|--:|--:|--:|--:|
| 12 N s | 141 | 144 | 144 | 144 |
| 16 N s | 141 | 144 | 144 | 144 |
| 20 N s | 104 | 141 | 111 | 141 |
| 24 N s | 28 | 77 | 34 | 77 |
| 28 N s | 0 | 21 | 11 | 21 |

Not fallen by the direction of the push, 48 each:

| Push | Forward and back | Diagonal | To the side |
|:--|--:|--:|--:|
| 20 N s, no capture steps | 20 | 43 | 48 |
| 20 N s, capture steps | 45 | 48 | 48 |
| 24 N s, no capture steps | 0 | 34 | 0 |
| 24 N s, capture steps | 35 | 41 | 1 |

Even without capture steps the robot stands more with PhysX than with Havok (80 and 21
of 144 not fallen at 20 and 24 N s).

**Limits.**

- The steps do not help against a push from exactly the left or right. With and
  without them the robot stays up after 20 N s (72 of 72) and falls after 22 N s (2
  and 5 of 72 stayed up). In the walk it leans about 2 deg further with them, up to
  22 deg in the median at 20 N s. Only sideways hips would help.
- A push still moves the robot off its line, by 0.2 m in the median after 20 N s.
- The stance feet slip more after a strong push: 0.3 to 0.5 m in the median after
  20 N s, against 0.1 to 0.4 m without capture steps.

None of 220 walks of 25 s without a push, over the whole range of the sliders and on the
flat floor and the slabs, stopped for a recovery. All 72 pushes of 16 and 20 N s near a
change of the gait still led to the end of the task. All 36 robots that got a second push
of 16 N s during the last two steps of a recovery stayed up.

## Pushes (PlayCanvas + Ammo.js)

This version has the same eight joints, capture steps, recovery and buttons as the PhysX
one; the table of the [pushes at the end of a half cycle](#a-push-at-the-end-of-a-half-cycle)
has its values too. Its scenario **Pushed: 20 N·s back and forward** pushes the robot back
during the crawl and forward during the trot. It completes that walk; without capture steps
it falls at the first push. Without a push the normal scenario is exactly the walk without capture
steps, on the flat floor, the ramp, the step and the slabs.

The same 144 pushes for each strength as above:

| Push | Calm, no capture steps | Calm, capture steps | Not fallen, no capture steps | Not fallen, capture steps |
|--:|--:|--:|--:|--:|
| 12 N s | 139 | 142 | 144 | 144 |
| 16 N s | 126 | 144 | 131 | 144 |
| 20 N s | 86 | 142 | 91 | 142 |
| 24 N s | 24 | 75 | 29 | 75 |
| 28 N s | 10 | 33 | 13 | 33 |

Not fallen by the direction of the push, 48 each:

| Push | Forward and back | Diagonal | To the side |
|:--|--:|--:|--:|
| 20 N s, no capture steps | 6 | 37 | 48 |
| 20 N s, capture steps | 46 | 48 | 48 |
| 24 N s, no capture steps | 0 | 23 | 6 |
| 24 N s, capture steps | 31 | 41 | 3 |

**Limits.**

- As with PhysX, the steps hardly help against a push from exactly the left or right. With
  and without them the robot stays up after 20 N s (72 of 72); after 22 N s 21 of 72
  stayed up with them and 14 without.
- A push also turns the robot, by up to 29 deg in the pushed walk. It moves the robot off
  its line, by 0.2 m in the median after 20 N s (0.3 m without capture steps).
- The stance feet slip more after a strong push: 0.5 to 0.8 m in the median after 20 N s,
  against 0.4 to 0.8 m without capture steps.
- A push of 20 N s can throw the robot off the floor: for up to 0.13 s in the 35 of 36
  pushes that it survived.
- The standing robot still creeps back, by 101 mm in a minute after a push and 105 mm
  without one.

None of 220 walks of 25 s without a push, over the whole range of the sliders and on the
flat floor and the slabs, stopped for a recovery or fell. All 72 pushes of 16 and 20 N s
near a change of the gait still led to the end of the task. All 32 robots that were pushed
twice with 16 N s stayed up; 24 of them got the second push during the last two steps of the
recovery.

## Pushes (Rhodonite + Rapier)

This version has the same eight joints, capture steps, recovery, buttons and scenario
**Pushed: 20 N·s back and forward** as the PhysX one. It completes that walk; without
capture steps it falls at the first push. Without a push the normal scenario is exactly
the walk without capture steps, on the flat floor, the ramp, the step and the slabs. The
table of the [pushes at the end of a half cycle](#a-push-at-the-end-of-a-half-cycle) has
its values for 20 N s.

The same 144 pushes for each strength as above:

| Push | Calm, no capture steps | Calm, capture steps | Not fallen, no capture steps | Not fallen, capture steps |
|--:|--:|--:|--:|--:|
| 12 N s | 140 | 144 | 144 | 144 |
| 16 N s | 139 | 144 | 143 | 144 |
| 20 N s | 104 | 141 | 109 | 141 |
| 24 N s | 26 | 76 | 34 | 76 |
| 28 N s | 0 | 19 | 8 | 19 |

Not fallen by the direction of the push, 48 each:

| Push | Forward and back | Diagonal | To the side |
|:--|--:|--:|--:|
| 20 N s, no capture steps | 18 | 43 | 48 |
| 20 N s, capture steps | 45 | 48 | 48 |
| 24 N s, no capture steps | 0 | 34 | 0 |
| 24 N s, capture steps | 34 | 41 | 1 |

Two things had to change for this:

- **Velocity motors.** A stiff spring (5000 N m/rad) held each joint at its angle. The
  motors now hold a speed and correct the angle slowly, as in the other three stacks. In
  the walk without a push the feet slip less on the slabs (0.26 m instead of 0.37 m) and
  as much as before on the flat floor. In the crawl the standing feet are off the floor
  slightly more often than with the springs (14 % instead of 8 % of the time).
- **Contacts that push.** Rapier reports a contact when a foot is still up to 20 mm
  above the floor. The page took that for standing. It now counts a contact only when it
  carries a force. The slip above therefore no longer counts feet in the air, which made
  it 0.66 m before.

Of 48 pushes of 20 N s (twelve directions at four moments), 34 ended calm before these
changes, 40 with the new contacts alone and 45 with both. With the stiff springs the
steps could drive the robot faster and faster until it fell: 6 of the 48 robots fell more
than 3.5 s after the push. With both changes none fell that late.

**Limits.**

- As with PhysX, the steps do not help against a push from exactly the left or right.
  With and without them the robot stays up after 20 N s (48 of 48) and falls after
  22 N s (2 of 48 stayed up with them and 2 without).
- A push of 20 N s can throw the robot off the floor, for up to 0.13 s; the body rises by
  up to 0.13 m.
- One of 220 walks of 25 s without a push, over the whole range of the sliders and on the
  flat floor and the slabs, stopped for a recovery: a trot with steps of 140 mm at
  0.65 Hz on the slabs. None fell. While the frequency swept between 0.2 and 1.0 Hz
  every 2, 4 or 8 s during a trot, the robot leaned by up to 4.6 deg, left its line by
  up to 77 mm and stopped once for a recovery.

All 72 pushes of 16 and 20 N s near a change of the gait still led to the end of the task.
All 32 robots that were pushed with 16 N s in the walk and, if they went into a recovery,
again during its last two steps stayed up; 18 of them got that second push.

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
  quadruped-footsteps.js
  walking-terrain.js
```

## Validation

three.js + PhysX passes the same checks of the walk and the failures, and these for the
capture steps: the walk without a push is unchanged; the pushed walk succeeds with 7.6 deg
of tilt and 98 mm off the line, and fails without capture steps; 24 of 24 pushes of 20 N s
caught (18 without); a recovery in time after pushes across the end of a half cycle; a push
between crawl and trot; a minute of standing after a push (0.03 mm); and the direction of
the four push buttons.

PlayCanvas + Ammo.js passes the same checks: the walk without a push is unchanged; the
pushed walk succeeds with 12.6 deg of tilt and 354 mm off the line, and fails without
capture steps; 23 of 24 pushes of 20 N s caught (17 without). After a push the robot creeps
no faster than without one (34 and 35 mm in 20 s). In WebGL 2 the page ran in real time;
WebGPU was not checked.

Rhodonite + Rapier passes these checks too: the walk without a push is unchanged; a foot
has contact only within 1 mm of the floor; the pushed walk succeeds with 7.4 deg of tilt
and 132 mm off the line, and fails without capture steps; 24 of 24 pushes of 20 N s caught
(17 without); a recovery within 0.11 s after pushes across the end of a half cycle;
standing after a push (0.6 mm in 20 s). In WebGL 2 the page ran in real time;
WebGPU was not checked.

Babylon.js + Havok on Windows / headless Chrome (WebGL 2):

| Check | Result |
|:--|:--|
| Leg IK | Home foot target round-tripped; unreachable target rejected |
| Four-foot stand | All four contacts held; body speed settled below 0.001 m/s |
| Balance control | The legs on the low side get longer and the steps turn the robot back to its heading |
| Walk without a guide | Success on the flat floor, the ramp, the step and the slabs; the tilt (RMS) was less than a third of that without control |
| Crawl and Trot on the guide | With a 180 mm step at 0.50 Hz, the robot advanced 2.91 m in 29.0 s for 2.71 m commanded. Stance-foot slip was 49 mm and pitch stayed within 0.2 deg. |
| Eight joints | The walk is unchanged |
| Pushed walk | Pushed with 24 N s to each side, the robot caught itself twice and completed the walk; with eight joints and no capture steps it fell |
| Pushes | 23 of 24 pushes of 20 N s caught (10 without capture steps), without a jump of more than 0.12 m; 5 of 6 pushes of 24 N s from the side caught, none without steps to the side |
| Pushes across the end of a half cycle | The recovery started within 0.08 s after all 6; without the delay of the limit it was late or missing after 3 |
| Push between crawl and trot | The task still succeeds |
| Standing after a push | Moved 0.3 mm in a minute |
| Payload | 10 kg total physical body mass completed the sequence |
| Low friction | About 1.9 m of stance-foot slip caused an explicit crawl failure |
| Low torque | Body collapsed and standing failed with insufficient joint torque |
| Tipped robot | A body that has tipped over fails the task |
| Pause / Step | Paused clock remained fixed; Step advanced the state machine |
| Ten simulated minutes | Finite bodies and bounded positions after task completion |
| Reset | 20 repeats restored 15 physics bodies / 31 meshes and STAND state |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the gait rework, the balance control and the capture steps |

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
