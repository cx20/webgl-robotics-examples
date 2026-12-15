# LiDAR Sensor

[<img src="../../assets/screenshot/lidar_sensor.jpg" width="480" alt="LiDAR Sensor">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/lidar_sensor/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/lidar_sensor/) | [`examples/babylonjs/havok/lidar_sensor/`](../../examples/babylonjs/havok/lidar_sensor/) | [`tests/lidar_sensor.js`](../../tests/lidar_sensor.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/lidar_sensor/) | [`examples/threejs/physx/lidar_sensor/`](../../examples/threejs/physx/lidar_sensor/) | [`tests/threejs-physx/lidar_sensor.js`](../../tests/threejs-physx/lidar_sensor.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/lidar_sensor/) | [`examples/playcanvas/ammojs/lidar_sensor/`](../../examples/playcanvas/ammojs/lidar_sensor/) | [`tests/playcanvas-ammojs/lidar_sensor.js`](../../tests/playcanvas-ammojs/lidar_sensor.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/lidar_sensor/) | [`examples/rhodonite/rapier/lidar_sensor/`](../../examples/rhodonite/rapier/lidar_sensor/) | [`tests/rhodonite-rapier/lidar_sensor.js`](../../tests/rhodonite-rapier/lidar_sensor.js) |

Enable **Map paths** to see the actual path in solid red and wheel
odometry in dashed green on the occupancy grid. Try low friction to make the
paths diverge. The overlay keeps up to 4096 samples and clears with the map.
Only the display reads the actual path. Turning it on has no effect on planning.

A mobile robot carries a LiDAR whose head turns ten times a second. From its
beams the robot draws a map of a hall while it drives around it, and from that
map alone it finds its way around what stands on its route.

- **Robot.** The robot is the one of the Mobile Robot sample: two wheel motors
  move it through the contact of the wheels with the floor, and wheel encoders
  give its odometry. The LiDAR stands on the middle of the chassis, 0.28 m
  ahead of the drive axle and 0.65 m above the floor. This sample steps
  physics at **120 Hz**.
- **Beams.** The head fires 360 beams in a turn, one for each degree: 3600 a
  second, 30 in a step of the physics. Each beam is a ray cast of Havok
  against the collision shapes, from where the sensor was when the beam fired,
  between its place one step ago and its place now. No mesh and no list of
  obstacles is asked. Over a lap the 170 000 distances agree with the
  distances worked out from the shapes within 0.02 mm for the walls, the rack
  and the pillar (see the table below).
- **Sensor model.** What Havok gives is the distance. The sensor is a model
  around it, in `lidar_model.js`: it reports nothing nearer than 0.15 m or
  farther than 10 m, adds noise with a standard deviation of 10 mm, and loses a
  beam that meets a surface flatter than 80 deg from its normal. No light is
  simulated.
- **Map.** `occupancy_grid.js` keeps a grid of cells of 5 cm in log odds. A
  beam that came back makes the cells that it crossed more free and the cell
  where it ended more occupied. The sums are limited, so a cell can change its
  mind: eleven beams through its cell forget a wall that has gone. A beam that
  did not come back says nothing.
- **Where the robot is.** The map is drawn from the odometry. The robot does
  not correct its pose with the scans, so the drift of the wheels goes into the
  map. **Map from the true pose** draws it from the pose that Havok has, which
  shows what the sensor alone can do.
- **Motion correction.** A turn of the head takes 0.1 s, in which the robot
  moves up to 55 mm and turns up to 5.7 deg. With the correction each beam is
  drawn from where the odometry had the robot when that beam fired. Without it
  a whole scan is drawn from the pose at its end, and the walls smear in the
  turns.
- **Avoidance.** `obstacle_avoidance.js` is the Vector Field Histogram in its
  "plus" form, with a yes or no for each of 72 directions. The robot is taken
  as a disc of 0.75 m around the sensor. Every occupied cell within 3 m closes
  the directions in which that disc, with a margin of 0.10 m, would touch it.
  Of the open directions the one is taken that is nearest to the bearing of
  the waypoint, to the heading and to the last choice. The speed is limited so
  that the robot can stop before the first cell straight ahead.
- **Bumper.** Havok reports what the robot touches. On the lap a touch ends
  the lap as a failure.
- `lidar_world.js` holds the hall as numbers. The Havok bodies are built from
  it, and its geometry is what the tests and the map readouts compare the
  beams and the map with. The sensor does not use it.
- `lidar_world.js`, `lidar_model.js`, `occupancy_grid.js`,
  `obstacle_avoidance.js` and `task_state_machine.js` do not depend on
  Babylon.js or Havok. `differential_drive.js` is a copy from the Mobile Robot
  sample.

The hall is 10 m by 9 m. The route goes once around a rack in the middle, 1.7
to 1.9 m from the walls, and back to the start. A round pillar stands on the
second leg, a wall cuts one corner at 45 deg, and a crate of 2 kg stands beside
the third leg. Auto Demo runs five stages in 240 s and starts again:

| Stage | What happens | Result |
|:--|:--|:--|
| 1. Normal | One lap. The pillar closes the route, and the map shows a way around it | The lap takes 47.5 s without a touch; the sensor stays 0.85 m from every surface. The odometry ends 143 mm and 1.7 deg off, and the occupied cells of the map are 50 mm from the true surfaces on average |
| 2. Moved crate | When the robot reaches the first waypoint, a push of 5.4 N s slides the crate 0.74 m, onto the route | The cells of the old place become free and those of the new place occupied. The robot leaves the route by 0.67 m to pass the crate, without a touch |
| 3. No motion correction | The same lap with every scan drawn from one pose | The robot drives as before, and the map is worse: its cells are 60 mm from the surfaces on average, and 77% of the visible surface is mapped, against 85% |
| 4. Low friction | Wheels and floor with a friction of 0.12 | The wheels slip, and the odometry is up to 2.3 m off. The map is drawn several times over itself, 0.35 m from the surfaces on average. After 61 s the robot touches a wall, and the lap fails |
| 5. LiDAR off | No beams, no map | The robot follows the route into the pillar after 15.3 s, and the lap fails |

What shows that a beam is a ray of the physics, and what the map owes to the
sensor and what to the odometry:

| Measured on the normal lap | Result | Expected |
|:--|:--|:--|
| Beam against the distance worked out from the shapes, without noise | Within 0.004 mm on the boxes, 0.017 mm on the pillar and 0.14 mm on the crate, for 170 909 beams | 0 |
| Beams lost on flat surfaces | 249, the same beams as the geometry gives | 249 |
| Noise of the beams, set to 10 and to 30 mm | 10.01 and 30.03 mm, with a mean of 0.01 and 0.02 mm | 10 and 30 mm, 0 |
| Map from the true pose | Cells 15 mm from the surfaces on average and 50 mm at most; 99.9% of the visible surface mapped | Within a cell of 50 mm |
| Map from the true pose, without motion correction | 39 mm on average and 300 mm at most; 2264 occupied cells against 1222 | |
| Map from the odometry | 50 mm on average; 85% of the visible surface mapped | |

With Auto Demo off the two sliders drive the robot, and the LiDAR goes on
mapping. Nothing steers for the robot then, so it can push the crate: the map
shows the crate where it now is. The range noise and the maximum range can be
set, and the LiDAR, the motion correction, the true pose for the map and the
avoidance can be switched. **Clear Map** forgets the map.

Things to know:

- A cylinder shape of Havok is a prism with 16 sides for a ray. Around a
  cylinder of 0.35 m the rays ended 343.6 to 350.3 mm from the axis. A convex
  hull of a prism with 32 sides loses corners and gave 344.9 to 351.6 mm. A
  capsule gave 350.00 mm everywhere. The round pillar is therefore a capsule:
  upright from the floor to 1 m, with a dome above and one below the floor.
- The odometry turns by 1.7 deg too little on the lap, which moves a wall 8 m
  away by 0.24 m. The track width in `differential_drive.js` comes from a spin
  on the spot, and the wheels scrub in another way in a turn that is driven.
  The robot has nothing to correct this with.
- The passage between the pillar and the rack is 2.55 m wide, and the disc of
  the robot with its margin is 1.70 m. An earlier hall had a passage of 2.15 m
  there: from 3 m away too few directions of 5 deg stayed open, and the robot
  went around the rack on the other side.
- In the low-friction stage the map holds walls in wrong places, and the
  robot ends against a wall. The stage shows a failure and is not tuned to end
  well.
- The LiDAR head and its mast are drawn and have no collision shape. The head
  turns with the beam.
- The bodies take no shadows, only the floor does: with the blurred shadow map
  of a scene of this size, a body that took shadows was shaded by itself and
  dark all over. The lights and the colours are lower than in the other
  samples, so that the pale map on the floor does not wash the scene out, and
  the lines of the collision shapes are drawn at 30%.
- The map on the floor is drawn before everything else that is not opaque.
  Babylon.js orders such meshes by distance, and from some sides the map hid
  the beams.

**Pause** freezes physics, **Step** advances one 1/120 s tick, and **Reset**
restores the initial state of the scenario.

```text
examples/
  babylonjs/
    havok/
      lidar_sensor/
        index.html
        index.js
        lidar_world.js
        lidar_model.js
        occupancy_grid.js
        obstacle_avoidance.js
        differential_drive.js
        task_state_machine.js
```

## Validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Geometry of the hall | Rays against a face, the pillar, the wall at 45 deg and a wall at 30 deg give the distances and angles of the drawing; 1795 points of the surfaces can be seen from the route, and none behind the wall across the corner |
| Sensor model | 3600 beams a second, 30 in each step, in order, each at its time within the step; also with a step of 1/144 s. Out of range, too near and too flat are reported as such. 40 000 noisy distances have a deviation of 9.98 mm for 10 mm and repeat for the same seed |
| Occupancy grid | A beam frees the cells on its line, up to 75 mm before its end, and occupies the cell at its end; a beam across 30 columns and 20 rows touches 51 cells; a cell holds 3.5 at most and is forgotten after 11 beams through it |
| Avoidance on maps made by hand | An empty map: straight to the goal. A wall ahead with an opening on one side: 42.5 deg toward the opening, and 1.15 m of room ahead. A goal nearer than the wall: straight on. A ring of cells: no open direction. A pillar straight ahead: 37.5 deg to the side that was taken last |
| Robot and sensor | The axle starts on the start of the route, and the sensor is 0.28 m ahead of it and 0.650 m above the floor; 13 bodies |
| Beams against the shapes | 170 909 beams of a lap without noise: every one is the ray cast of Havok, within 0.004 mm (boxes), 0.017 mm (pillar) and 0.14 mm (crate) of the distance worked out from the shapes. 249 beams met a surface too flat, the same ones as in the geometry, and 90 went out of range |
| Range noise | Set to 10 and 30 mm: 10.01 and 30.03 mm, with a mean of 0.01 and 0.02 mm, over 53 870 beams each |
| Normal lap | 47.5 s, no touch, the sensor never nearer than 0.85 m to a surface (the disc of the robot is 0.75 m). Odometry 143 mm and 1.7 deg off at the end. Map: cells 50 mm from the surfaces on average, 85% of the visible surface mapped |
| Repeatable lap | The same lap again takes the same time and ends in the same place within 0.001 mm |
| Map from the true pose | With the motion correction: 15 mm on average, 50 mm at most, 99.9% mapped, 1222 occupied cells. Without it: 39 mm on average, 300 mm at most, 2264 cells |
| Moved crate | The crate slides 0.74 m. Its old place is free in the map and its new place occupied. The robot leaves the route by 0.67 m and finishes the lap in 48.3 s without a touch |
| LiDAR off | No scan, no occupied cell; the lap fails with "Collision with the pillar" after 15.3 s |
| Low friction | Odometry up to 2.26 m off; cells 347 mm from the surfaces on average, 24% mapped; the lap fails with "Collision with the wall" after 60.9 s |
| Crate pushed by hand | Driven with the sliders, the robot pushes the crate 0.52 m; the bumper reports the crate, and the map shows its near face where it now is |
| Pause, Step and switches | Paused physics did not advance; a step is one tick and 30 beams; with the LiDAR off no scan is taken; a maximum range of 4 m ends every beam there; Clear Map leaves no cell |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Auto Demo loop | The five stages in 240 s: three laps that succeed, then the wall on the slippery floor and the pillar without the LiDAR |
| Physics shapes and reset | The physics viewer draws each of the 13 bodies; 10 resets through the five scenarios restored the same object counts and the default settings |
| Real-time run | 80 s with the render loop: stage 1 ended and stage 2 was 28.7 s into its lap, without console errors. Simulated time kept pace with the clock |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/lidar_sensor/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/lidar_sensor/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/lidar_sensor/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/lidar_sensor/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/lidar_sensor.js')).runLidarSensorTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/lidar_sensor.js')).runLidarSensorTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/lidar_sensor.js')).runLidarSensorTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/lidar_sensor.js')).runLidarSensorTests();
```

[Back to the list of samples](../../README.md#samples)
