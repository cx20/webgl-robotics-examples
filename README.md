# webgl-robotics-examples

Robotics examples using WebGL, WebGPU, and various physics engines.

Compare the same robot simulations across rendering libraries and physics engines.
Every sample exists for **Babylon.js + Havok**. The **three.js + PhysX** versions
are being added one group at a time. **PlayCanvas + Ammo.js** now covers the
same implemented sample table, and **Rhodonite + Rapier** covers that table too.
The seven newest samples, the SCARA Robot, the Cartesian Robot, the Stewart
Platform, the LiDAR Sensor, the Dual Arm Robot, RRT Motion Planning and
Impedance Control, exist for Babylon.js + Havok so far.
Empty cells below are unimplemented combinations, not compatibility claims.

## Implemented examples

| Sample | Screenshot | Babylon.js + Havok | three.js + PhysX | PlayCanvas + Ammo.js | Rhodonite + Rapier |
|:--|:--|:--|:--|:--|:--|
| Robot Arm (3 DOF) | [<img src="assets/screenshot/robot_arm.jpg" width="240" alt="Robot Arm (3 DOF)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_arm/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_arm/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/robot_arm/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/robot_arm/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/robot_arm/) |
| Robot Arm (6 DOF) | [<img src="assets/screenshot/robot_arm_6dof.jpg" width="240" alt="Robot Arm (6 DOF)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_arm_6dof/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_arm_6dof/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/robot_arm_6dof/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/robot_arm_6dof/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/robot_arm_6dof/) |
| Forward Kinematics (FK) | [<img src="assets/screenshot/forward_kinematics.jpg" width="240" alt="Forward Kinematics (FK)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/forward_kinematics/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/forward_kinematics/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/forward_kinematics/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/forward_kinematics/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/forward_kinematics/) |
| Inverse Kinematics (IK) | [<img src="assets/screenshot/inverse_kinematics.jpg" width="240" alt="Inverse Kinematics (IK)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/inverse_kinematics/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/inverse_kinematics/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/inverse_kinematics/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/inverse_kinematics/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/inverse_kinematics/) |
| Joint Motor Control | [<img src="assets/screenshot/joint_motor_control.jpg" width="240" alt="Joint Motor Control">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/joint_motor_control/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/joint_motor_control/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/joint_motor_control/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/joint_motor_control/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/joint_motor_control/) |
| Payload and Torque | [<img src="assets/screenshot/payload_and_torque.jpg" width="240" alt="Payload and Torque">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/payload_and_torque/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/payload_and_torque/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/payload_and_torque/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/payload_and_torque/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/payload_and_torque/) |
| Parallel Gripper | [<img src="assets/screenshot/parallel_gripper.jpg" width="240" alt="Parallel Gripper">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/parallel_gripper/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/parallel_gripper/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/parallel_gripper/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/parallel_gripper/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/parallel_gripper/) |
| Pick and Place | [<img src="assets/screenshot/pick_and_place.jpg" width="240" alt="Pick and Place">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/pick_and_place/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/pick_and_place/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/pick_and_place/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/pick_and_place/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/pick_and_place/) |
| Vacuum Gripper | [<img src="assets/screenshot/vacuum_gripper.jpg" width="240" alt="Vacuum Gripper">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/vacuum_gripper/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/vacuum_gripper/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/vacuum_gripper/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/vacuum_gripper/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/vacuum_gripper/) |
| Tower of Hanoi | [<img src="assets/screenshot/tower_of_hanoi.jpg" width="240" alt="Tower of Hanoi">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/tower_of_hanoi/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/tower_of_hanoi/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/tower_of_hanoi/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/tower_of_hanoi/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/tower_of_hanoi/) |
| Cube Solver Hand | [<img src="assets/screenshot/cube_solver_hand.jpg" width="240" alt="Cube Solver Hand">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/cube_solver_hand/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/cube_solver_hand/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/cube_solver_hand/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/cube_solver_hand/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/cube_solver_hand/) |
| Delta Robot | [<img src="assets/screenshot/delta_robot.jpg" width="240" alt="Delta Robot">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/delta_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/delta_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/delta_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/delta_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/delta_robot/) |
| Mobile Robot | [<img src="assets/screenshot/mobile_robot.jpg" width="240" alt="Mobile Robot">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/mobile_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/mobile_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/mobile_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/mobile_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/mobile_robot/) |
| Quadruped Robot | [<img src="assets/screenshot/quadruped_robot.jpg" width="240" alt="Quadruped Robot">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/quadruped_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/quadruped_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/quadruped_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/quadruped_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/quadruped_robot/) |
| Humanoid Robot | [<img src="assets/screenshot/humanoid_robot.jpg" width="240" alt="Humanoid Robot">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/humanoid_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/humanoid_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/humanoid_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/humanoid_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/humanoid_robot/) |
| URDF Loader | [<img src="assets/screenshot/urdf_loader.jpg" width="240" alt="URDF Loader">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/urdf_loader/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/urdf_loader/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/urdf_loader/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/urdf_loader/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/urdf_loader/) |
| Conveyor Belt | [<img src="assets/screenshot/conveyor_belt.jpg" width="240" alt="Conveyor Belt">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/conveyor_belt/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/conveyor_belt/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/conveyor_belt/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/conveyor_belt/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/conveyor_belt/) |
| Fruit Sorting Robot | [<img src="assets/screenshot/fruit_sorting_robot.jpg" width="240" alt="Fruit Sorting Robot">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/fruit_sorting_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/fruit_sorting_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/fruit_sorting_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/fruit_sorting_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/fruit_sorting_robot/) |
| SCARA Robot | [<img src="assets/screenshot/scara_robot.jpg" width="240" alt="SCARA Robot">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/scara_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/scara_robot/) | | | |
| Cartesian Robot | [<img src="assets/screenshot/cartesian_robot.jpg" width="240" alt="Cartesian Robot">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/cartesian_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/cartesian_robot/) | | | |
| Stewart Platform | [<img src="assets/screenshot/stewart_platform.jpg" width="240" alt="Stewart Platform">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/stewart_platform/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/stewart_platform/) | | | |
| LiDAR Sensor | [<img src="assets/screenshot/lidar_sensor.jpg" width="240" alt="LiDAR Sensor">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/lidar_sensor/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/lidar_sensor/) | | | |
| Dual Arm Robot | [<img src="assets/screenshot/dual_arm_robot.jpg" width="240" alt="Dual Arm Robot">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/dual_arm_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/dual_arm_robot/) | | | |
| RRT Motion Planning | [<img src="assets/screenshot/rrt_motion_planning.jpg" width="240" alt="RRT Motion Planning">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/rrt_motion_planning/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/rrt_motion_planning/) | | | |
| Impedance Control | [<img src="assets/screenshot/impedance_control.jpg" width="240" alt="Impedance Control">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/impedance_control/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/impedance_control/) | | | |

## Impedance Control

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

## RRT Motion Planning

The arm of the Pick and Place sample has to bring its hand past a wall,
through a window and into a shelf. A straight move of its joints would hit
them. The arm finds a way with RRT-Connect, a planner that grows two random
trees in the space of its six joint angles, and then follows that way with its
motors.

- **Search.** `rrt_planner.js` is RRT-Connect. One tree starts at the start
  pose and one at the goal pose. In each turn a tree takes a step of 15 deg
  toward a random pose, and the other tree then goes toward the new node for
  as long as the way is free. When it arrives, the two branches are a path.
  The planner does not know what it plans for: it is handed the limits, a
  function that says whether a pose is free, and random numbers with a seed.
- **Collision model.** `collision_model.js` tests boxes: the bodies of the
  arm against the obstacles and against each other, by the separating axis
  theorem. A pose is free when every body is more than a margin of 40 mm from
  every obstacle. An edge of a tree is tested every 2 deg. `arm_model.js`
  holds the bodies of the arm, and the Havok bodies are built from the same
  table.
- **Shortening.** The path as found wanders. 300 times two random points of
  it are joined by a straight line where that line is free.
- **Curve and time law.** `path_processing.js` rounds the corners with a
  cubic B-spline, tests the curve again, and gives it a time law: the speed
  along the curve is limited by the speed of each joint and, where the curve
  bends, by its acceleration, and it rises and falls within the accelerations
  (a pass forward and a pass backward).
- **Execution.** The joint motors follow the curve. No pose is written into
  the bodies.
- **The model and the physics.** The planner tests its model, and Havok says
  whether the model was right. A bumper reports what the arm touches, and the
  distance from the arm to the obstacles is asked of Havok with a shape
  query while the arm moves.
- The planner works in the ticks of the physics, 8 turns in a tick of 1/240 s,
  so a run is the same at any frame rate. The trees are drawn while they grow:
  each node where the tool point would be in that pose, blue for the tree of
  the start and orange for that of the goal.
- `arm_model.js`, `collision_model.js`, `rrt_planner.js`,
  `path_processing.js`, `planning_world.js` and `task_state_machine.js` do
  not depend on Babylon.js or Havok. This sample steps physics at **240 Hz**.

Auto Demo runs five stages in 43 s and starts again, with the seed 1:

| Stage | What happens | Result |
|:--|:--|:--|
| 1. Over a wall | The goal is on the other side of a wall of 1.5 m | The trees meet after 9 turns and 17 nodes. The path of 192 deg is shortened to 119 deg, and the way of the tool from 5.0 m to 3.3 m. The move takes 4.2 s, and the arm stays 28 mm from the wall or more |
| 2. Through a window | The goal is 0.25 m behind a wall, through an opening of 1.0 m by 0.9 m | 2160 turns, 1070 nodes and 13 343 poses tested. 186 deg are shortened to 115 deg. The move takes 6.6 s, and the hand passes 36 mm from the frame |
| 3. Into a shelf | The goal lies in a compartment of 1.4 m by 0.9 m, under a board | 641 turns and 313 nodes. 156 deg are shortened to 112 deg. The move takes 4.7 s, with 38 mm to the side of the shelf |
| 4. No planner | The wall of stage 1, and every joint goes straight to its goal angle | The palm hits the wall after 1.6 s, and the run fails |
| 5. No way | The window is 0.35 m square. The wrist fits in it; the hand, 0.52 m wide, does not go through. Both ends are free | The tree of the start grows to 2604 nodes, and the goal cannot take one step. After 6000 turns the planner gives up |

The planner is random. What other seeds give, without the physics:

| Scenario | Seeds | Found | Turns: least / median / most | Path as found |
|:--|:--|:--|:--|:--|
| Wall | 20 | 20 | 6 / 12 / 22 | 139 to 269 deg |
| Window | 12 | 12 | 1571 / 4153 / 10 014 | 186 to 614 deg |
| Shelf | 12 | 12 | 641 / 4571 / 10 027 | 156 to 849 deg |

What shows that the model of the planner is right, and what its margin buys:

| Measured | Result |
|:--|:--|
| Gap of the model against the distance of Havok, for 4500 random poses | The model never has more room than Havok: 0 poses. In 85% of the poses the two agree within 2 mm; elsewhere the model is more careful, by up to 97 mm |
| Margin of 0, 40 and 80 mm at the wall | The arm comes within 4 mm and then touches the wall; 28 mm; 63 mm |
| The curve of the three runs, tested four times as finely as when it was planned | 34 mm from the obstacles or more in the model |
| Joint and tool error on the way | 0.29 deg and 17 mm at most; the tool ends 7 to 9 mm from the goal |

With Auto Demo off, **Plan and Move** runs the chosen scenario with the seed
and the margin that are set.

Things to know:

- RRT does not look for the shortest path, and another seed gives another one.
  A planner that has found nothing has not shown that there is no path: it
  stops at a number of turns. Stage 5 stops at 6000, and a window that can be
  passed has needed more than that (see the table).
- Narrow places are hard for this planner. With a window of 0.8 m by 0.7 m and
  the goal 0.4 m behind it, three seeds needed 6500 to 11 500 turns. With a
  compartment of 0.58 m in the shelf, no path was found in 20 000 turns. Steps
  of 5 or 3 deg did not help, and neither did half steps where a whole step
  was blocked. The window and the shelf of the demo were made wider for it.
- The model is more careful than the physics in two ways. It takes the box
  around a round body, and where two corners are nearest to each other the
  axes give less than the true distance.
- Between two tests of an edge, 2 deg apart, a far part of the arm moves up to
  7 cm, and the curve cuts the corners of the tested path. With the lag of
  the arm this takes up to 12 mm of the margin of 40 mm.
- The model also tests the arm against itself, for the pairs of bodies that
  can meet, and the same pairs can touch in Havok. The fingers are fixed to
  the palm, and the gripper stays closed.
- Havok reports a collision before two bodies touch. In stage 3 its events
  came for a finger that was 47 mm from the side of the shelf, one of them
  with an impulse of 0.065 N s, and the arm went on as planned. The bumper
  therefore asks for the distance after an event and calls it a touch below
  1 mm.
- The shape query of Havok follows the collide mask of the shape that is
  asked about, so each body has a second shape whose mask holds the obstacles
  only. A filter given with the query had no effect.
- The time for planning that the page shows is that of this computer: about
  0.3 ms a turn in the tests.
- Only the floor takes shadows, and the lines of the collision shapes are
  drawn at 30%, as in the LiDAR Sensor sample.

**Pause** freezes physics and the planner, **Step** advances one 1/240 s tick,
and **Reset** restores the initial state, the seed and the margin.

```text
examples/
  babylonjs/
    havok/
      rrt_motion_planning/
        index.html
        index.js
        arm_model.js
        collision_model.js
        rrt_planner.js
        path_processing.js
        planning_world.js
        task_state_machine.js
```

## Dual Arm Robot

Two arms of the Pick and Place sample stand face to face and do two things
that one arm cannot do: they hand a baton from one to the other in the air,
and they carry a bar together.

- **Nothing but friction holds.** The baton and the bar are free bodies of
  Havok. The fingers of a gripper hold them by the friction of their contact,
  and no joint is added when a gripper closes. What a gripper has is measured
  once per physics step: whether both fingers touch the thing, how fast it
  moves between them, and how far it has moved and turned since they took it.
- **Handover.** Arm A takes the baton from its tray from above and brings it
  between the open fingers of arm B, whose gripper is level. Arm B closes.
  Arm A opens only when the fingers of arm B have touched the baton for 0.25 s
  without it slipping. Arm B then carries the baton around itself and stands
  it on its own tray.
- **Carrying together.** A thing that two arms hold has one pose, and the two
  tool poses follow from it. `cooperative_motion.js` plans the pose of the
  bar: where its middle is, its yaw and its tilt. In every step each arm is
  given the tool pose that this plan means for its grasp, and its inverse
  kinematics follow that pose. The arms, the bar and the floor form a closed
  chain through the fingers.
- **What does not agree shows as slip.** The arms are driven in position only
  and cannot give way to each other. Where the two do not move as one, the
  fingers slide on the bar. Three stages show this: one arm alone, arm B late,
  and the two grippers pulling apart.
- **Program runner.** A program is a list of steps. A step ends when the
  sensors say so: a tool has arrived, a grip is taken, or a gripper is open
  and touches nothing. Every step is watched for what can go wrong: a thing
  that fell, a grip that was lost, a thing that turned by more than 8 deg in a
  grip, a pose out of reach, or the two arms touching.
- **The two arms.** They stand 3.2 m apart. Arm A stands turned by 180 deg, so
  that both reach toward the middle with their base yaw near zero. Each arm
  has its own joints, motors and inverse kinematics; `dual_arm_layout.js` also
  gives the distance between their centre lines, and Havok reports any touch.
- `dual_arm_layout.js`, `cooperative_motion.js` and `task_state_machine.js` do
  not depend on Babylon.js or Havok. `kinematics.js` and
  `inverse_kinematics.js` are copies from the Pick and Place sample. This
  sample steps physics at **240 Hz**.

Auto Demo runs five stages in 131 s and starts again:

| Stage | What happens | Result |
|:--|:--|:--|
| 1. Handover | The baton of 1 kg goes from the tray of arm A to the tray of arm B, 1.6 m away, without being set down | Done in 40.8 s. Between the lift and the setting down the baton is 0.17 m above the trays or more. Both grippers are on it for 0.46 s. It slips 0.6 and 0.9 mm in the two grips and stands 1.3 mm from its place |
| 2. Carry together | The bar of 3 kg is lifted 0.28 m, carried 0.30 m across, turned 20 deg to each side, tilted by 8 deg and put back on its stands | Done in 24.3 s. The bar is 4.7 mm and 0.27 deg from its plan at most, slips 1.3 mm in each gripper and lies 1.3 mm from where it lay |
| 3. One arm alone | Arm A lifts its end of the bar alone | The bar turns in its grip, with its other end still on the stand. At 8 deg, after 4.6 s, the program fails |
| 4. Out of sync | The same as stage 2 with arm B 0.3 s behind the plan | The bar slips 36 mm in the grippers. The program still comes to its end, and the bar lies on its stands |
| 5. Pull apart | Both hold the lifted bar, and their grippers are asked to be 60 mm farther apart | The grippers part by 29.7 mm, and the fingers slide 19 mm on the bar in each gripper. The other 30.3 mm are the two arms giving way: each tool is 19 mm from its command |

What a late arm costs, with the program of stage 2:

| Arm B behind the plan | 0 s | 0.15 s | 0.30 s | 0.45 s |
|:--|:--|:--|:--|:--|
| Largest slip of the bar in a gripper | 1.3 mm | 10.0 mm | 36.4 mm | 66.0 mm |

With Auto Demo off, **Run Program** runs the program of the chosen scenario.
The grip force of the fingers, the mass of the bar and the time that arm B is
late can be set. With a grip force of 5 N the fingers slide up on the bar,
and the bar stays on its stands.

Things to know:

- A velocity motor of Havok gives way under load, and the servo of a joint
  has no integral part. The tool of arm B, level and 1.55 m from its base, is
  8.9 mm from its command with an empty gripper, 15.8 mm with the baton and up
  to 23.9 mm while it carries it. When arm A lets go, the baton sinks by 17 mm.
  A tool counts as arrived within 25 mm of its command and below 0.02 m/s.
- In stage 5 each arm gives about 15 mm under the friction of its two fingers,
  which is the most that the fingers can pass on. An arm with force control
  would give way on purpose, and the fingers would not slide. That is the
  Impedance Control sample of the roadmap.
- In stage 4 the program comes to its end although the bar has slipped. The
  fingers hold a bar that has moved in them as well as before; only its place
  in the grippers is no longer the planned one.
- The elbow does not bend beyond 135 deg, so what an arm holds with a level
  gripper at the height of the handover is no nearer than about 1.65 m to the
  axis of that arm. The handover is 1.8 m in front of arm B, and arm B carries the baton
  around itself at that distance. It lifts its open gripper off the baton
  upward, because there is no room to draw it back.
- The moves of the two arms are a program written by hand. Nothing plans a
  path around the other arm; the distance between the centre lines of the arms
  is measured and stays above 0.59 m.
- Only the floor takes shadows, and the lines of the collision shapes are
  drawn at 30%, as in the LiDAR Sensor sample.

**Pause** freezes physics, **Step** advances one 1/240 s tick, and **Reset**
restores the initial state and the Auto Demo.

```text
examples/
  babylonjs/
    havok/
      dual_arm_robot/
        index.html
        index.js
        dual_arm_layout.js
        cooperative_motion.js
        task_state_machine.js
        kinematics.js
        inverse_kinematics.js
```

## LiDAR Sensor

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

## Stewart Platform (6 DOF)

A plate stands on six legs that change their length. Together the legs move it
in all six freedoms: forward, sideways and up, and roll, pitch and yaw. The
plate also leads a ball that rolls on it.

- **Mechanism.** Each leg is a tube with a rod that slides in it. A joint that
  tilts in two directions holds the tube on the base, a ball joint holds the
  rod on the plate, and a motor of 120 N drives the rod. The joints of the base
  lie on a circle of 0.55 m in three pairs, those of the plate on a circle of
  0.35 m, and at home the plate is 0.70 m above the base. A leg is 640 to 920
  mm long, 782 mm at home.
- **Closed chain.** Nothing sets the pose of the plate. The 13 moving bodies
  are held by 18 Havok joints, and the plate is where the six legs put it. This
  is the Delta Robot's kind of mechanism with six chains in place of three.
- **Inverse kinematics.** The length of a leg is the distance between its two
  joints: a formula. A pose is out of reach when a leg would be too short or
  too long, and it is refused with that leg and its length.
- **Forward kinematics.** The pose for six leg lengths has no formula.
  `stewart_kinematics.js` finds it with Newton's method: from a first guess it
  corrects the pose with the Jacobian until the lengths agree, in 4 steps at most.
  The page does this ten times a second from the measured leg lengths and
  shows how far the result is from the body of the plate. This is the reverse
  of an arm, where the forward kinematics are the formula.
- **Leg forces.** The same Jacobian gives the force along every leg that holds
  the plate, the rods and a load at rest. The page shows the largest one
  beside the 120 N of a motor.
- **Servo.** The speed command of a leg is the planned speed of the coming
  step plus 12 /s times its length error. This sample steps physics at
  **240 Hz**.
- **Ball.** The ball is a free body of Havok. Nothing sets its place or its
  speed: gravity and the contact with the plate move it, and it rolls (see
  the table below). The control sees where it is on the plate, as a camera
  would, and tilts the plate so that the ball is pushed toward its target as a
  spring with a damper would push it. The tilt stays below 7 deg. The circle
  and the yellow mark on the plate are the path and the target. In the demo
  the ball also gets a push from outside, to show that the control answers what
  happens and does not play back a motion.
- `stewart_kinematics.js`, `stewart_motion.js` and `task_state_machine.js` do
  not depend on Babylon.js or Havok.

Auto Demo runs five stages in 63 s and starts again:

| Stage | What happens | Result |
|:--|:--|:--|
| 1. Surge, sway and heave | 100 mm forward and back, 100 mm to each side, 80 mm up and down | The plate stays within 0.12 mm of its command and does not turn |
| 2. Roll, pitch and yaw | 12 deg of roll and of pitch each way, 20 deg of yaw | Within 0.04 mm and 0.05 deg |
| 3. All six freedoms at once | The plate goes around a circle, bobs, leans into the circle and turns | Within 0.08 mm and 0.05 deg, with the legs at up to 0.20 m/s. The forward kinematics need 3 steps at most and are within 0.08 mm of the body |
| 4. A ball on the plate | A ball is put 189 mm from the middle and led to the middle. There it gets a push of 0.08 N s. Then it is led twice around a circle of 120 mm | In the middle after 3.1 s. The push sends it 69 mm away, and it is back after 3.3 s. On the circle it is within 10 mm of its target |
| 5. A load that is too heavy | 45 kg on the plate: at home the legs hold them with 97 N. Then the plate goes 100 mm forward and 70 mm down, where leg 1 needs 135 N | The plate sags by 71 mm, and the program fails as it should |

What shows that the ball is moved by the physics, measured on a plate that
keeps its tilt, without the control:

| A free ball on the plate | Measured | Rolling without slipping |
|:--|:--|:--|
| Acceleration on a slope of 6 deg | 0.731 m/s^2 | 0.732 m/s^2, 5/7 g sin(6 deg) |
| Acceleration on a slope of 8 deg | 0.973 m/s^2 | 0.975 m/s^2 |
| Spin times radius, as a share of the speed | 0.9999 | 1 |
| Energy of rolling, 7/10 m v^2, as a share of the height lost | 0.997 | 1 |
| On a plate that keeps a tilt of 6 deg | The ball rolls off and falls after 1.4 s | |
| Rolling on the level plate at 0.30 and 0.11 m/s | Slows by 0.002 and 0.001 m/s^2 | 0 |
| Rolling on the level plate at 0.09 m/s | Slows by 0.21 m/s^2 until it stops | 0 |

The last row is where Havok and the theory part: see "Things to know".

With Auto Demo off:

- **Run Program** runs one of the stages, and stops it: the plate then slows
  down on its way.
- **Move Plate** moves the plate to the pose in the six fields, and **Home**
  brings it back. The line under the fields says whether the pose is in reach,
  and if not, which leg is too short or too long.
- **Load on the plate** bolts a weight of up to 60 kg to the middle of the
  plate. At home the six legs carry 57 kg; beyond that the plate sinks.

Things to know:

- The closed chain is steady with the gain of 12 /s. At rest the plate is
  within 0.04 mm of its command.
- Havok brakes a body that touches another one and is slower than 0.1 m/s. The
  ball then loses 0.21 m/s^2, as much as a slope of 1.7 deg gives, so a ball at
  rest stays on a slope of 1 deg; above 0.1 m/s it rolls as the theory says.
  The friction and the damping of the ball do not change this, and the
  functions of this Havok build have no setting for it. A real ball has a
  rolling resistance too, but a far smaller one. The control counts on the
  brake to let the ball rest within 12 mm of its target, and where the ball
  lies still farther away, it tilts the plate more and more until the ball
  starts. On the circle the ball moves at 0.17 m/s, above the limit.
- While the ball is led there is no plan to feed forward, and the plate is up
  to 1.2 deg behind its command.
- The leg forces on the page are statics, not measurements: they leave out the
  tubes and the motion.
- After the overload of stage 5 the plate goes on sinking. Auto Demo takes the
  load away and starts the next stage from where the plate is.
- The physics viewer draws white lines, and at full strength they hid the thin
  legs and the ball. Here they are drawn at 30%, and the collision shape of a
  leg is a prism of 8 sides, not 16: the legs touch nothing. The floor is
  darker than in the other samples, because the two lights together make a
  light floor plain white.

**Pause** freezes physics, **Step** advances one 1/240 s tick, and **Reset**
restores the initial state.

```text
examples/
  babylonjs/
    havok/
      stewart_platform/
        index.html
        index.js
        stewart_kinematics.js
        stewart_motion.js
        task_state_machine.js
```

## Cartesian Robot (3 DOF)

A gantry with three linear axes runs a program in G-code and draws its path on
a plate. The kinematics of such a machine are trivial: the positions of the
axes are the position of the tool. The subject is how the tool is led along a
path, and how well it follows.

- **Machine.** The bridge runs along Y on two rails, the carriage along X on
  the bridge, and the slide with the nozzle along Z on the carriage: 600 x 400
  x 120 mm of travel. Each axis is a Havok joint with a motor of limited force.
  The Y motor moves 9 kg with 60 N, the X motor 3 kg with 30 N, and the Z motor
  lifts 1 kg with 30 N.
- **G-code.** `gcode_parser.js` reads G0, G1, G2 and G3 with I and J, G4, G61,
  G64, M3, M5, M2 and F, with comments and line numbers. A text with a mistake
  is not run: every mistake is listed with its line, such as a target beyond
  the travel, an arc whose end is not on its circle, or a move without a feed.
- **Rapid, line and arc.** In a rapid move (G0) every axis runs on its own
  trapezoid of speed, so the axes arrive one after the other and the path has a
  bend. In a line (G1) or an arc (G2, G3) the axes move together: the tool
  follows the path on one trapezoid of speed, inside the speed and the
  acceleration of every axis. An arc of the radius R is also no faster than
  sqrt(0.6 a R), for the acceleration toward its centre.
- **Corners.** Where two moves meet in one direction the tool passes at speed.
  At a corner it stops (G61), or the corner between two lines is rounded (G64 P)
  by an arc that stays within P of the two lines, and the tool passes at the
  speed of that arc. `motion_planner.js` looks ahead along the whole path, so
  the tool never enters a move faster than it can brake.
- **Servo.** The speed command of an axis is the planned speed of the coming
  step, the feed-forward, plus 20 /s times the position error. With it an axis
  follows its command within 0.12 mm. Without it an axis lags by speed / 20 /s,
  10 mm at 200 mm/s, and a circle comes out smaller.
- **Alarm.** A program stops with an alarm when an axis is more than 30 mm
  behind its command, and the axes then hold where they are.
- **Drawing.** While the valve is open (M3) and the nozzle is within 3 mm of
  the plate, the tool draws. The grey lines are the programmed path, dashed
  for rapid moves. The charts show the speed of the tool point, planned and
  measured, and how far each axis is behind its command.
- `gcode_parser.js`, `motion_planner.js` and `cartesian_programs.js` do not
  depend on Babylon.js or Havok. `time_chart.js` is a copy from the Conveyor
  Belt sample.

Auto Demo runs five stages in 40 s and starts again:

| Stage | What happens | Result |
|:--|:--|:--|
| 1. Rapid move and straight line | From X50 Y60 to X550 Y340 with G0, and back with G1 | G0: 1.13 s, up to 93 mm beside the straight line. G1: 1.25 s, within 0.03 mm of it |
| 2. A circle of 24 lines | The same polygon with a stop at every corner (G61) and as a continuous path (G64 P1) | G61: 3.55 s, within 0.13 mm of the path. G64: 1.76 s at an even 300 mm/s, within 0.72 mm |
| 3. Circle test | A circle of 60 mm at 300 mm/s, without and with feed-forward | Without: the axes lag and draw a radius of 58.35 mm, as the equation of the servo says. With: 60.00 mm |
| 4. A gasket of lines and arcs | An outline with round corners, a bore and two bolt holes | Drawn in 7.5 s within 0.14 mm of the path: 250 mm/s on the outline, 180 mm/s on the bolt holes of 18 mm |
| 5. A motor that is too weak | The Y motor has 10 N; 9 kg at 3 m/s^2 need 27 N | Alarm within half a second, with the Y axis 31 mm behind its command |

With Auto Demo off:

- The text of every program is in the editor. It can be changed or replaced,
  and **Run Program** runs it; the same button stops a program, and the tool
  then slows down on its path within 0.25 s.
- **Rapid Move to X Y Z** moves the tool, and a target beyond the travel is
  refused.
- The force of the Y motor and the feed-forward can be set. 30 N move the
  bridge, and 10 N end in the alarm.

Things to know:

- Nothing of the machine touches anything, and the nozzle stays above the
  plate. The physics are the masses on the axes, the forces of the motors, the
  weight on the Z axis and the joints. The tool point is within 0.1 mm of where
  the positions of the axes put it.
- Rounding pays where the turn is small. The polygon of 24 lines takes half the
  time as a continuous path. A square of 100 mm takes 1.68 s both ways with
  G64 P2: the small arc of a sharp corner is slow.
- G0 draws in stage 1, with the valve open, to show its path. A real program
  would not do that.
- The limit of 30 mm for the alarm is wide: a rapid move without feed-forward
  lags by 25 mm.
- Not read: G91, arcs with R, arcs that change Z, and planes other than XY.

**Pause** freezes physics, **Step** advances one 1/240 s tick, and **Reset**
restores the initial state.

```text
examples/
  babylonjs/
    havok/
      cartesian_robot/
        index.html
        index.js
        gcode_parser.js
        motion_planner.js
        cartesian_programs.js
        time_chart.js
```

## SCARA Robot (4 DOF)

A SCARA arm takes parts from a feeder with a suction cup and puts them on a
pallet. Its shoulder and its elbow turn about vertical axes, a quill moves the
tool up and down, and the tool turns about the quill. The arm has the link
lengths, joint ranges, speeds and efforts of `scara.urdf` in the URDF Loader
sample. There the subject is the loader; here it is the arm.

- **Two arm forms.** The arm reaches a point with its elbow to one side or to
  the other: as a "righty", with a positive elbow angle, or as a "lefty", with a
  negative one. `scara_kinematics.js` gives both solutions in closed form. The
  lines over the table are the edges of the reach in the two forms, from 0.241
  to 0.750 m from the shoulder axis.
- **PTP and LIN.** In a PTP move every joint goes straight to its target on one
  quintic time law, the slowest joint sets the time, and the tool point follows
  a curve. In a LIN move the tool point follows a straight line, and the inverse
  kinematics gives the joints for every step. The time of a line is that of the
  tool point at 1 m/s and 8 m/s^2, made longer until no joint exceeds its speed
  or its acceleration: a line that passes the shoulder closely is slow. A LIN
  move keeps the arm form. Only a PTP move changes it, and the arm swings
  through its stretched position to do so.
- **Tool rotation.** The yaw of the tool is the sum of the shoulder, elbow and
  tool angles, so the fourth joint turns against the first two and a part keeps
  its direction on the way. The parts lie along X on the feeder and along Z on
  the pallet: the tool turns them by 90 deg while it carries them.
- **Suction cup.** The cup stops 5 mm above a part, and the vacuum draws the
  part up against it. The holding force is `pressure * cup area * efficiency`,
  5.7 N at 5 kPa with a cup of 40 mm. Havok applies it to the part and the
  opposite force to the cup. Nothing else joins the two: the friction of the cup
  carries the part sideways and turns it, and a part that needs more force than
  the vacuum has comes off.
- **Programs.** A robot program is a list of steps: a move, the vacuum on or
  off, a wait, or a mark for a measurement. `scara_programs.js` holds the cell
  and the programs, and `task_state_machine.js` runs them. A move ends when the
  tool has arrived; a step fails when the move is not possible, when the tool
  does not arrive, when the cup does not seal, or when a carried part leaves
  the cup.
- **Joints.** Each joint is a Havok velocity motor inside the effort of the
  joint. Its command is the rate of the planned move plus 20 /s times the
  position error. This sample steps physics at **240 Hz**.
- `scara_kinematics.js`, `scara_trajectory.js`, `scara_programs.js` and
  `task_state_machine.js` do not depend on Babylon.js or Havok.

Auto Demo runs five stages, 75 s in all, and starts again with the parts back
on the feeder:

| Stage | What happens | Result |
|:--|:--|:--|
| 1. Palletise with PTP moves | Six parts go from the feeder to the pallet and are turned by 90 deg | 21.2 s. The tool point is up to 119 mm beside the straight line. The parts lie within 1.5 mm and 0.01 deg of their places |
| 2. Back to the feeder on straight lines | The same six parts go back with LIN moves | 24.3 s. The tool point stays within 1.2 mm of the line. The parts lie within 0.8 mm of their places |
| 3. One point, two arm forms | The tool goes to point A as a righty and as a lefty, on a straight line to point B, and becomes a righty again | The tool points of the two forms are 2.3 mm apart |
| 4. Standard cycle 25-300-25 mm | A part of 0.15 kg is carried 25 mm up, 300 mm across and 25 mm down, and back, five times | 1.89 s a cycle, 1.77 s of it planned moves. The part slips 0.01 mm on the cup |
| 5. A part that is too heavy | The arm tries to lift a part of 1 kg: 9.8 N against 5.7 N | The part stays on the table, and the program fails as it should |

With Auto Demo off:

- **Run Program** runs one of the stages, and **Reset Parts** puts the parts
  back.
- **Move Tool** moves the tool to the target in the fields, as a PTP or a LIN
  move and in the arm form that is chosen. The line under the fields says
  whether the target is in reach, and if not, why. A move that is not possible
  is refused with its reason: a point out of reach, a straight line that leaves
  the reach on its way, or a LIN move into the other arm form.
- **Vacuum** and the pressure work at any time. 15 kPa hold with 17.0 N and
  lift the heavy part. 12 kPa hold with 13.6 N, more than its weight, and the
  part still comes off 15 mm above the table: the start of the lift needs
  1 kg * (9.81 + 5) m/s^2 = 14.8 N.

Things to know:

- The joints of Havok yield a little, as in the URDF Loader sample. The tool
  point hangs 1.4 to 3.6 mm below its command, depending on the pose, and that
  is why the same point is 2.3 mm apart in the two arm forms. During a fast
  move the tool point is up to 7.1 mm off its command.
- The robot has no camera. It takes a part where the part should be, so an
  error would add up from move to move. In one loop of the demo a part is moved
  up to three times and ends within 1.5 mm of its place.
- The table stops the cup. A move into the table ends as "The tool did not
  arrive", and the arm then holds where it is.
- The standard cycle is slow for a SCARA arm: the shoulder of `scara.urdf`
  turns at 2 rad/s at most.

**Pause** freezes physics, **Step** advances one 1/240 s tick, and **Reset**
restores the initial state.

```text
examples/
  babylonjs/
    havok/
      scara_robot/
        index.html
        index.js
        scara_kinematics.js
        scara_trajectory.js
        scara_programs.js
        task_state_machine.js
```

## Cube Solver Hand (21 DOF)

A robot hand with four fingers solves a 3x3x3 cube puzzle that lies in its palm.
A solver plans about 20 face turns, and the hand carries them out with two
motions: the palm turns the bottom layer of the cube, and two fingers roll the
cube over, which brings another face to the bottom.

- **Puzzle.** A cube of 0.18 m and 0.30 kg with 26 pieces and colours of its
  own. `cube_solver.js` holds its state and its 18 moves: a quarter turn
  clockwise, a half turn or a quarter turn counterclockwise of one of the faces
  U, D, R, L, F and B. F is the face toward the viewer. The moves are those of
  the usual notation; the test compares them with the published tables.
- **Solver.** Two phases, after H. Kociemba. Phase 1 brings the puzzle into the
  set of states that U, D, R2, L2, F2 and B2 can solve, and phase 2 solves it
  with those moves. Both are iterative-deepening searches with tables of lower
  bounds, which the page builds in 0.6 s when it loads. A solution takes about
  0.1 s. The search has a budget of 300,000 positions, not of time, so a state
  gets the same solution on every computer. In the tests every state needs 22
  moves or fewer, 20 to 21 on average, and a scramble of up to six moves gets
  a solution of no more moves.
- **Hand.** The palm is a turntable with a shallow cup, which holds the bottom
  layer of the cube between four low walls. Four fingers stand around it. A
  finger has three hinges and a pad at its tip, which slides out by up to 30 mm
  and turns about the same line. That makes 21 joints: 12 hinges, 4 slides and
  4 turns of the pads, and the palm. All are torque-limited Havok motors; a
  pad pushes with 12 N. `hand_kinematics.js` gives the joint angles that hold a
  fingertip level at a place.
- **A turn.** The hand can turn one layer only: the bottom one. The four pads
  close on the upper two layers and hold them by friction, and the palm turns
  the layer in its cup by a quarter or a half turn. The cup has 1.5 mm of
  clearance, so the layer ends up to 1.9 deg out of line.
- **The mechanism of the cube.** The cube is one rigid body. While its bottom
  layer turns, it is two bodies on a hinge: the layer and the rest. The hinge
  has a dry friction of 0.02 N m and a detent of 0.05 N m toward every quarter
  turn. A layer that is in line within 4 deg locks: its pieces take their new
  places exactly, as the pieces of a real cube click into place. Only the layer
  in the cup is ever unlocked; the sample does not model a layer that slips
  somewhere else.
- **A roll.** A face that is not at the bottom comes there by a roll of the
  whole cube. Two opposite fingers pinch the cube at the middle of two faces,
  lift it by 90 mm, turn their pads by a quarter or a half turn, and put the
  cube back into the cup. The other two fingers move out of the way. The walls
  of the cup lean back at the top, which guides the cube when it comes down.
  Nothing is attached to the pads: two pads of 12 N carry 14 N by friction, and
  the cube weighs 2.9 N.
- **A move.** `cube_task.js` runs the phases of a roll and of a turn, and the
  sample plans them from where the face of the move is: a roll about X or Z if
  it is not at the bottom, then the turn. Two moves in a row never turn the same
  face, so nearly every move needs a roll.
- **What the hand knows.** The hand knows the state of the puzzle; it has no
  camera. After each move it compares the places of the pieces with the state
  that the move leads to, and it measures the layer before it locks, the slip
  between the pads and the place of the cube in the cup.
- **Failures.** An action fails when a pad does not reach the cube, when the
  layer does not turn with the palm, when the cube slips out of the pads, or
  when it does not come to rest in the cup. In the "Weak grip" scenario a pad
  pushes with 0.6 N: two pads carry 0.7 N, less than the weight of the cube, so
  the fingers rise without it and the cube stays in the cup.
- **By hand.** With Auto Demo off, **Turn Face** makes one move, **Next Move**
  makes one move of the solver, **Solve** finishes the puzzle from the present
  state, and **New Scramble** puts a new cube into the palm: any state, 8 or 4
  random moves, or a solved cube.
- `cube_solver.js`, `hand_kinematics.js` and `cube_task.js` do not depend on
  Babylon.js or Havok. The three.js, PlayCanvas and Rhodonite versions use the
  same three files (with `export` added where the stack needs ES modules), the
  same dimensions, forces, timings and panel, and the same tests.
- **Other engines.** Each needs a few things of its own; see the sections of the
  stacks under [Structure and local use](#structure-and-local-use). All three
  draw the same picture as the Babylon.js sample, not its mirror image.

| Motion | Time |
|:--|--:|
| Quarter turn of the bottom layer | 1.6 s |
| Half turn of the bottom layer | 2.0 s |
| Roll by a quarter turn, then a quarter turn of the layer | 4.3 s |
| A whole solution of 18 to 22 moves | 81 to 100 s |

Auto Demo solves a scrambled cube, shows it for 3 s and starts again with a new
one. **Pause** freezes physics, **Step** advances one 1/240 s tick, and **Reset**
restores the initial state.

```text
examples/
  babylonjs/
    havok/
      cube_solver_hand/
        index.html
        index.js
        cube_solver.js
        cube_task.js
        hand_kinematics.js
```

## Tower of Hanoi (6 DOF)

The six-axis arm of the Pick and Place sample solves the Tower of Hanoi. A
solver plans the moves, and the arm carries them out with a parallel gripper: it
grips a disk by friction, lifts it off its peg and threads it onto another peg.

- **Puzzle.** Three to five disks start on peg A and go to peg C, one at a time,
  and never a larger disk on a smaller one. `hanoi_solver.js` holds this rule and
  a solver that finds the shortest way from any position: 2^n - 1 moves from the
  start.
- **Disks and pegs.** A disk is a ring with a hole of 130 mm, and a peg is 60 mm
  thick. The collision shape of a disk is a ring of 24 boxes, so the hole is open
  and the peg passes through it. The disks weigh 0.16 to 1.0 kg.
- **Convex hulls.** Each box of a ring is a convex hull of its eight corners,
  as the other boxes and cylinders of the Babylon.js samples are (see
  [Physics model](#physics-model)). As Havok box shapes, the boxes of a ring had
  edges rounded with a radius of 15 mm, which left grooves of some millimetres
  where two boxes meet, and a finger of 60 mm was drawn 30 mm wide.
- **Grip.** Two fingers slide toward each other and hold the rim of a disk by
  friction; nothing is attached to the gripper. Each finger pushes with 35 N. The
  fingertips grip the upper 45 mm of the rim and stay 15 mm above the disk
  underneath.
- **A move.** `hanoi_task.js` runs the phases of a move: to the source peg, down,
  close, lift, transfer, align, lower, place, release, retreat. Every motion is a
  straight line of the tool point with a quintic time law, and the inverse
  kinematics follows it.
- **Looking at the disk.** The fingers centre a disk across the row of pegs, but
  not along it, and the arm yields by some millimetres. The robot therefore uses
  the position of the disk as a camera would give it. It comes down around a disk
  where it lies, and before it lowers a disk it moves the tool until the disk is
  over the axis of the peg. Without this the errors add up from move to move:
  after 31 moves the smallest disk lay 20 mm off its peg. With it, every disk
  lands within 2.3 mm of the axis.
- **Failures.** A move fails when the fingers do not reach the disk, when the
  disk leaves the gripper, or when it does not come to rest on its peg. In the
  "Weak grip" scenario each finger pushes with 1.5 N: the fingers carry the
  smallest disk, and the second one slips out and falls back onto its peg.
- **By hand.** With Auto Demo off, **Move Disk** moves the top disk from one peg
  to another if the rule allows it, **Next Move** makes one move of the solver,
  and **Solve** finishes the puzzle from the present position.
- `hanoi_solver.js` and `hanoi_task.js` do not depend on Babylon.js or Havok.
  `kinematics.js` and `inverse_kinematics.js` are copies from the Pick and Place
  sample.

| Disks | Moves | Time to solve |
|--:|--:|--:|
| 3 | 7 | 73 s |
| 4 | 15 | 153 s |
| 5 | 31 | 312 s |

Auto Demo solves three disks, shows the tower for 3 s and starts again. **Pause**
freezes physics, **Step** advances one 1/240 s tick, and **Reset** restores the
initial state.

```text
examples/
  babylonjs/
    havok/
      tower_of_hanoi/
        index.html
        index.js
        hanoi_solver.js
        hanoi_task.js
        kinematics.js
        inverse_kinematics.js
```

## URDF Loader

A robot description in URDF text becomes a robot in Havok: links become rigid
bodies, and joints become constraints with motors. The page holds three models
that were written for this repository, and an editor for other texts.

- **Models.** `arm_6dof.urdf` is the six-axis arm of the arm samples.
  `scara.urdf` is a SCARA arm with a pen, whose prismatic joint lifts and lowers
  the pen. `cart.urdf` has a root link that is free to move and continuous
  joints for its wheels. Auto Demo shows them in turn.
- **Writing.** In Auto Demo the SCARA arm writes "hello" on a sheet of paper.
  Every letter is a pen stroke. The pen tip follows the strokes at 0.12 m/s and
  stops where a stroke turns sharply; the inverse kinematics of the two arm
  joints turns its path into joint commands, and the tool rotation keeps the
  direction of the tool plate. The text reads upright from in front of the
  robot, so the robot writes it upside down.
- **Ink.** A link called `pen_tip` draws on a link called `paper` while its tip
  is on the paper. That is a rule of this sample, not of URDF. It also holds
  with the sliders: lower the pen with the `stroke` joint and move a joint.
- **Editing.** With Auto Demo off, the text under the view can be edited or
  replaced by a file, and **Load** builds it. A text with mistakes is not
  loaded: every mistake is listed with its line, and the robot in the scene
  stays. An edited text is kept when another model is chosen, and across Reset.
  The editor shows the text in XML syntax colours: it is a textarea with
  transparent text on top of a coloured copy of that text.
- **Frames.** URDF frames are right-handed with Z up; the Babylon.js scene is
  left-handed with Y up. The loader swaps Y and Z. That is a mirror image, so
  every rotation reverses its sense: the vector part of a quaternion is swapped
  and negated, and a revolute joint turns about the negated axis.
- **Bodies.** Links that are joined by fixed joints become one rigid body with
  their combined mass, centre of mass and inertia. An inertia tensor may have
  off-diagonal terms. The loader finds its principal axes, because Havok takes
  the principal moments, for a mass of 1, and the rotation of their axes.
- **Root link.** A robot whose root link is called `world`, or has no mass, is
  fixed to the scene. Any other robot stands free on the floor, on its lowest
  collision shape. **Fix Root Link to the World** fixes such a robot as well.
- **Joints.** A revolute or prismatic joint follows a position target inside
  its range, at no more than the `velocity` of its `<limit>`, with a motor of
  at most its `effort`. A continuous joint follows a speed target. A joint
  without effort has no motor and moves freely inside its range.
- **Check.** The frame axes in the view are calculated from the URDF and the
  measured joint positions alone. The panel shows the largest difference
  between them and the bodies that Havok moves.
- `urdf_parser.js`, `urdf_kinematics.js`, `urdf_bodies.js`, `scara_writing.js`
  and `xml_highlight.js` do not depend on Babylon.js or Havok.

| URDF content | Support |
|:--|:--|
| `<inertial>` | Mass, origin and the full inertia tensor |
| `<visual>`, `<collision>` | Any number per link, each with its origin. Shapes: `<box>`, `<cylinder>`, `<sphere>`. A `<mesh>` is an error |
| `<material>` | `<color rgba>`, by name or inside the visual. Textures are ignored |
| Joint types | `fixed`, `revolute`, `continuous`, `prismatic`. `floating` and `planar` are errors |
| `<origin>`, `<axis>` | `xyz` and `rpy`; an axis in any direction |
| `<limit>` | `lower`, `upper`, `effort`, `velocity`. A range beyond +/-180 deg is kept by the joint controller only, with a warning |
| `<gazebo reference="link">` | `<mu1>` is the contact friction of the link, as in Gazebo. It is 0.8 without it |
| `<mimic>`, `<dynamics>`, `<transmission>`, other elements | Ignored, with a warning |
| Xacro | Not evaluated. A `${...}` expression is an error |

Things to know:

- The links of a robot do not collide with each other, as in Gazebo by default.
  They collide with the floor.
- The joints of Havok yield a little under load. During Auto Demo, the frames
  and the bodies differ by up to about 10 mm at the tool of the 3.7 m arm, 3 mm
  on the SCARA arm and 0.3 mm on the cart. The Forward Kinematics sample shows
  the same property with the same arm.
- The paper does not stop the pen. Pen, table and paper are links of one robot,
  and those do not collide. The SCARA arm droops by 1 to 3 mm at the pen, so the
  tip dips that far into the paper while it draws.
- Nothing damps a joint, because `<dynamics>` is ignored. A joint whose load
  exceeds its effort swings and does not come to rest.

Auto Demo shows the three models in 67 s. With Auto Demo off, every joint has a
slider. **Pause** freezes physics, **Step** advances one 1/240 s tick, and
**Reset** restores the initial state.

```text
examples/
  babylonjs/
    havok/
      urdf_loader/
        index.html
        index.js
        urdf_parser.js
        urdf_kinematics.js
        urdf_bodies.js
        scara_writing.js
        xml_highlight.js
        models/
          arm_6dof.urdf
          scara.urdf
          cart.urdf
```

## Fruit Sorting Robot

Fruit travel on a belt past a camera and under a delta robot. The robot grips each
good fruit with a suction cup while it moves with the belt, and puts it into the
bin of its kind. Undersized fruit stay on the belt and leave at its end.

- **Feed.** Apples, oranges and limes arrive in a fixed pseudo-random order, up to
  0.15 m either side of the centre line. One fruit in four is undersized.
- **Camera.** For every fruit that crosses the camera line, the camera reports the
  kind, the diameter, the lateral position and the belt travel at that moment. A
  fruit is accepted from 85% of the diameter of its kind.
- **Conveyor tracking.** The position of a fruit is the camera line plus the belt
  travel since then. Approach, descent and grip are planned relative to the belt,
  so the cup moves with the fruit, and a change of belt speed does not disturb it.
  A white ring on the belt shows where the controller expects its target fruit.
- **Scheduling.** The robot takes the fruit furthest along the belt that it can
  still grip inside the pick window, which is marked green on the near guide. A
  fruit that leaves the window before the robot is free passes unsorted, and the
  robot gives up a fruit that the belt carries out of reach during the approach.
- **Suction.** The cup has no collision shape. When its lip is on a fruit, suction
  holds the fruit with a fixed joint between platform and fruit. The cup can hold
  vacuum x lip area (30 mm diameter) x 0.9. It loses the fruit when the commanded
  acceleration of the tool needs more than that: weight and vertical inertia along
  the cup axis, and horizontal inertia through a friction of 0.8 at the lip.
- **Robot.** The robot is the delta robot of the Delta Robot sample, driven faster:
  1.2 m/s peak speed by default. Every move is a quintic, and a new move runs out
  the speed of the move before it within 0.15 s.
- **Belt.** The belt is the one of the Conveyor Belt sample. Its speed range starts
  at 0.12 m/s: below about 0.11 m/s a body on the belt lags it by a few mm/s in
  Havok, which a prediction from the belt travel cannot see.
- **Fruit do not roll.** Their rotational inertia is that of their mass at a
  radius of 1 m: 0.04 to 0.2 kg m^2, more than 1000 times that of the fruit. A
  sphere that is free to spin turns on the spot when the belt speed changes,
  instead of travelling with the belt.
- `sorting_controller.js` holds the feed, the classification, the suction model and
  the pick-and-place cycle. It does not depend on Babylon.js or Havok.

| Scenario | Belt speed | Tracking | Vacuum | What happens |
|:--|--:|:--|--:|:--|
| Normal | 0.15 m/s | On | 20 kPa | Every good fruit goes into the bin of its kind, in about 2.1 s per fruit |
| Fast belt | 0.40 m/s | On | 20 kPa | Fruit arrive faster than the robot can cycle, and about a third of the good fruit pass unsorted |
| No conveyor tracking | 0.15 m/s | Off | 20 kPa | The cup comes down about 86 mm behind the fruit, and every grip fails |
| Weak vacuum | 0.15 m/s | On | 5 kPa | The cup holds 3.2 N: it loses apples and oranges when the tool lifts off, and still sorts the limes |

Auto Demo runs the four scenarios in 76 s. Belt speed, fruit pitch, robot peak
speed, vacuum and conveyor tracking can be set by hand. **Pause** freezes physics,
**Step** advances one 1/240 s tick, and **Reset** restores the initial state.

```text
examples/
  babylonjs/
    havok/
      fruit_sorting_robot/
        index.html
        index.js
        sorting_controller.js
        delta_kinematics.js
```

## Conveyor Belt

A slow infeed belt hands boxes to a faster main belt. A photo-eye sees each box,
the line stops it on a station for one second, and a chute takes it off the line.
The boxes move only through contact friction.

- Each belt is one Havok body that stays in place and carries the belt speed as
  its velocity: an **ANIMATED** body with a **TELEPORT** pre-step, whose linear
  velocity is set before every step. A box on it feels a moving surface, while the
  body itself never travels. Marks on the belts show the belt travel.
- A box cannot accelerate or brake faster than **friction x gravity**. The belts
  and the boxes get the same friction coefficient, so that value acts in their
  contact. With 0.6 the limit is 5.89 m/s^2, whatever the mass of the box.
- The main belt runs at twice the speed of the infeed belt (0.8 and 0.4 m/s by
  default), which doubles the spacing of the boxes. Both belts follow one line
  speed, so the spacing survives every stop.
- `conveyor_controller.js` holds the line controller. It limits the acceleration
  of the belts, feeds a box for every pitch of infeed travel, and brakes onto the
  station 0.35 m behind the sensor. It does not depend on Babylon.js or Havok.
- The panel compares the measured station error with the slide that friction
  predicts. A belt that brakes harder than friction can hold lets the box slide
  past the station.
- Two charts show the last eight seconds: the speed of the main belt and of the
  blue box, and the slip of that box on its belt. Pointing at a chart, or focusing
  it and pressing the arrow keys, reads the values at that time.

| Scenario | Belt acceleration limit | Friction | Box mass | Stop on the station |
|:--|--:|--:|--:|:--|
| Normal | 2 m/s^2 | 0.6 | 2 kg | Within about 3 mm |
| Hard stop | 20 m/s^2 | 0.6 | 2 kg | Slides about 32 mm past |
| Low friction | 2 m/s^2 | 0.15 | 2 kg | Slides about 45 mm past |
| Heavy boxes, hard stop | 20 m/s^2 | 0.6 | 10 kg | Slides about 32 mm past, as the 2 kg boxes do |

Auto Demo runs the four scenarios in about 46 s. A stage waits for a running stop
to finish, because a new acceleration limit in the middle of a stop would make the
belt miss the station. Belt speed, acceleration limit, friction, box mass, box
pitch and the station stop can be set by hand. **Pause** freezes physics,
**Step** advances one 1/240 s tick, and **Reset** restores the initial state.

```text
examples/
  babylonjs/
    havok/
      conveyor_belt/
        index.html
        index.js
        conveyor_controller.js
        time_chart.js
```

## Joint Motor Control

Four identical test stands follow one reference angle. Each stand is a 0.8 m, 1 kg
arm on a torque-limited Havok constraint motor, and the stands differ only in how
they command that motor. 0 deg is horizontal, where gravity loads the motor most.

| Stand | Command to the motor | Behaviour |
|:--|:--|:--|
| A Velocity only | Reference speed | Follows a moving reference but never corrects its angle. It does not react to a step, and it keeps any angle that it loses while the motor is saturated. |
| B Position | Gain x angle error | Reaches every target, but lags a moving reference by about speed / gain. |
| C Position + feed-forward | Reference speed + gain x angle error | Follows a moving reference without that lag and recovers after saturation. The arm samples use this law. |
| D Built-in position motor | Reference angle | Havok's own position motor holds the reference without a controller in the sample, at any speed that its torque limit allows. |

- A, B and C command a Havok **VELOCITY** motor at 240 Hz, with the speed command
  limited to 120 deg/s. D uses the Havok **POSITION** motor.
- The reference is a sine wave (40 deg amplitude, 4 s period), a quintic move, a
  move with a trapezoidal speed profile (both within 90 deg/s and 360 deg/s^2) or
  a step. A change of profile or target takes over from the current angle and speed.
- `joint_controller.js` holds the reference profiles and the control laws. It does
  not depend on Babylon.js or Havok.
- The tip load (0 to 3 kg) is part of the arm body: it changes the mass, the centre
  of mass and the inertia of the arm. The motor torque limit (0 to 40 N m), the
  position gain of B and C (1 to 30 /s) and gravity can be changed while the
  simulation runs. Equal linear and angular damping of 1 /s acts as viscous joint
  friction.
- Three charts show the last eight seconds of angle, tracking error and joint
  torque. Pointing at a chart, or focusing it and pressing the arrow keys, reads
  every series at that time. The table in the panel lists the current values.
- The joint torque is read from the impulses that Havok applied through the
  constraint. At rest it is within about 6% of the gravity torque.
- A dark needle on every stand shows the reference angle.
- Auto Demo runs a 43 s loop:
  1. Sine reference: B lags by about 10 deg, the others follow.
  2. Smooth moves: B arrives late.
  3. Steps: A has no speed to follow and stays; D moves faster than the speed limit
     of B and C.
  4. The arms move to -30 deg.
  5. A 3 kg load with a 15 N m limit saturates every motor. The arms sag to about
     -58 deg, where gravity equals the limit.
  6. The load is removed: B, C and D return, and A keeps the 41 deg that it lost.
  7. Homing returns every joint to 0 deg under position control.
- **Home Joints** runs that homing move by hand. **Pause** freezes physics,
  **Step** advances one 1/240 s tick, and **Reset** restores the initial state.

```text
examples/
  babylonjs/
    havok/
      joint_motor_control/
        index.html
        index.js
        joint_controller.js
        time_chart.js
```

## Delta Robot (3 DOF)

Delta Robot is a closed-chain parallel manipulator driven by three shoulder
velocity motors. Three upper arms and six paired lower rods physically position a
horizontal moving platform.

- Analytic Delta IK converts an XYZ target into three shoulder angles.
- Analytic FK reconstructs the ideal platform position from the current angles.
- Six lower-rod bodies are connected through ball joints.
- A translation-free angular constraint represents the Delta parallelogram's
  platform-orientation property.
- The platform position comes from the Havok closed chain; it is not assigned by
  a transform in the control loop.
- The platform follows a smooth Cartesian command. Demo paths start and stop at
  rest (trapezoidal speed on the circle and sweep, point-to-point moves along
  the polygon edges), and every new target is reached by a blended move, so the
  command never jumps. Pausing ramps the path speed down instead of stopping dead.
- Each shoulder is driven by the feed-forward target rate plus a low position
  gain. A high gain makes the closed chain oscillate, so the gain only removes
  the remaining error. This sample steps physics at **240 Hz**.
- Shoulder limits are expressed relative to the home pose the constraint is
  created in, so the motors never push against their own limit.
- Circle, polygon, vertical sweep and payload stages run from a task state
  machine. A stage ends when its path is traced and the platform has settled
  within 10 mm; losing the path by more than 50 mm for 1 s is a failure.
- Ideal, target and physical positions, orientation drift and rod constraint error
  are displayed independently.

```text
examples/
  babylonjs/
    havok/
      delta_robot/
        index.html
        index.js
        delta_kinematics.js
        delta_trajectory.js
        task_state_machine.js
```

## Mobile Robot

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

## Quadruped Robot (8 DOF)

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
- A planar balance guide removes only roll, yaw and lateral drift. Body height,
  pitch and forward motion are free, so the legs carry the full body weight.
- All locomotion comes from joint motors and foot-ground contact; no body or leg
  transform is animated directly.
- The task passes a walking phase when the body covers at least 70 % of the
  commanded distance. A nearly frictionless floor (friction 0.01) fails by
  measured foot slip, and 4 / 3 N m joint torque limits fail to hold the stand.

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
```

## Humanoid Robot (6 DOF)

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

## Pick and Place (6 DOF)

Pick and Place combines the 6 DOF IK arm, physical parallel gripper and contact
classification into an explicit task state machine. The task starts with the red
object in contact with the gripper above the pick tray, then closes, lifts,
transfers, descends, releases and retreats.

- States: `HOME`, `CLOSE_GRIPPER`, `LIFT`, `TRANSFER`, `APPROACH_PLACE`,
  `DESCEND_AND_PLACE`, `RELEASE`, `RETREAT`, `SUCCESS` and `FAIL`.
- The gripper points straight down in every task pose. Lift, place approach,
  descent and retreat are straight vertical tool lines tracked by the IK; the
  transfer is a joint move that swings the base, so the object stays level.
- Every move follows a quintic time law that starts and stops at rest. Joint
  moves keep all joints in step, and pausing slows the arm to a stop on its path.
- Each joint is driven by the command rate (feed-forward) plus a low position
  gain. This sample steps physics at **240 Hz**.
- A motion state ends when its move has finished and the tool has settled
  within 15 mm and 2 deg of the target. Both finger contacts and physical tray
  contact must also satisfy the transition condition before the next state starts.
- The two finger motors are force limited, so their limits are biased to keep a
  squeezed object centred, like the synchronising mechanism of a real parallel
  gripper. Without it the object drifts about 23 mm sideways during the transfer.
- The object reaches 3 cm past the fingertips, so the fingers never touch the
  0.80 m high trays.
- The gripper fully releases the object and retreats only after the object is
  resting on the blue Place tray. The grasp readout then changes to `PLACED`.
- The green Pick tray and blue Place tray are static Havok bodies. Collision filters
  allow them to support the object without pushing the robot links.
- Normal mode uses a 1 kg object and 35 N per finger.
- Low-force and heavy-object modes intentionally fail and show the reason.
- The grasp readout is measured: both fingers touch the object, and the object
  moves between them at less than 20 mm/s (smoothed over 0.05 s), or it is
  `SLIPPING`. The grip force that is set does not enter it. The readout used
  to be worked out from the force, and showed `SLIPPING` below 6 N per kg of
  object whether the object moved or not. With 2 N per finger on the 1 kg
  object, or 8 N on the 4 kg object, the object slides out of the closed
  fingers when the arm lifts, and stays on the Pick tray.
- Start/Pause/Step, cycle time, success/failure counts and last failure are visible.

```text
examples/
  babylonjs/
    havok/
      pick_and_place/
        index.html
        index.js
        kinematics.js
        inverse_kinematics.js
        task_state_machine.js
```

## Vacuum Gripper (6 DOF)

Vacuum Gripper reuses the 6 DOF IK arm and Pick and Place task flow, replacing
the mechanical fingers with a primitive suction cup and bellows.

- The suction force is `pressure * cup area * seal efficiency` in N. A vacuum
  does not know what it carries: the whole of that force pulls the payload
  against the cup, whatever the payload weighs, and the opposite force pulls
  the cup. The arm carries the payload weight, and the friction of the cup
  keeps the payload from sliding. No joint or lock constraint holds the
  payload, in any of the four stacks: with the vacuum switched off on the way
  it falls. The force used to be scaled to the weight of the payload.
- Whether the vacuum takes hold is a rule and not a simulation of air flow:
  the seal conditions below, and a suction force of more than 1.05 times the
  payload weight.
- The cup points straight down in every task pose. Lift, descent and retreat
  are straight vertical tool lines tracked by the IK; the transfer is a joint
  move that swings the base, so the payload stays level under the cup.
- Every move follows a quintic time law that starts and stops at rest, and each
  joint is driven by the command rate (feed-forward) plus a low position gain.
  This sample steps physics at **240 Hz**.
- A motion state ends when its move has finished and the tool has settled
  within 15 mm and 2 deg of the target.
- Pausing slows the arm to a stop over 0.8 s, gently enough that the payload
  does not swing on the small cup.
- A valid seal requires cup/object contact, a small gap and near-parallel faces.
- Once attached, a limited retention window lets the cup reacquire contact while
  the arm moves, without allowing unlimited distance.
- Vacuum OFF, low pressure, excess mass, growing leakage and off-angle contact
  release or prevent attachment physically. In the off-angle scenario the arm
  starts with the cup tilted 12 deg and its lower rim resting on the payload.
- The seal ring, force arrow and `SEARCHING / SEALED / LEAKING / PLACED` readout
  explain the current vacuum state.

```text
examples/
  babylonjs/
    havok/
      vacuum_gripper/
        index.html
        index.js
        kinematics.js
        inverse_kinematics.js
        task_state_machine.js
```

## Parallel Gripper (6 DOF)

The Parallel Gripper sample adds a two-finger physical hand to the 6 DOF IK arm.
The palm is fixed to the wrist, while each finger is driven by a
`Physics6DoFConstraint` **LINEAR_X velocity motor**. The opening is controlled by
one symmetric target; left and right fingers move in opposite directions.

- Yellow / cyan fingers are dynamic rigid bodies.
- The red object is a separate dynamic body. It starts on a pedestal, centered
  between the fingers. The pedestal is narrow enough to fit between the long
  fingers, so they can reach past the object while it stands there.
- The two finger motors are force limited, so their limits are biased to keep a
  squeezed object centered, like the synchronizing mechanism of a real parallel
  gripper.
- Finger force controls the `LINEAR_X` motor max force in N for each finger.
- Finger friction is applied to both physical finger shapes and affects contact.
- Object mass can be changed from 0.2 to 5 kg.
- Finger contacts and the measured speed of the object between the fingers
  drive the `GRASPED`, `SLIPPING`, `DROPPED`, `SEARCHING` and `OPEN` status,
  once per physics step. The grip force that is set does not enter it: the
  status used to show `SLIPPING` below 6 N per kg of object, whether the
  object moved or not.
- Slip distance is measured in the palm's local frame, so arm motion does not
  inflate the reported object slip. Each new grasp starts from zero.
- Auto Demo repeats a 22 s cycle with the gripper pointing straight down. It
  grasps the 1 kg object, lifts and swings it with a strong grip, then lowers it
  to 6 cm above the pedestal and ramps the finger force down. Near 5 N the
  object slides down the fingers until the pedestal catches it. The gripper then
  grips it again, lifts it once more, puts it back and opens.
- The arm moves with quintic time laws that start and stop at rest, driven by
  the command rate (feed-forward) plus a low position gain. This sample steps
  physics at **240 Hz**.
- Switching Auto Demo off stops the arm on its path. Switching it on again
  first puts a held object back on the pedestal.

```text
examples/
  babylonjs/
    havok/
      parallel_gripper/
        index.html
        index.js
        kinematics.js
        inverse_kinematics.js
```

## Payload and Torque (6 DOF)

This sample extends the IK arm with a 0.36 m physical payload box connected to
the tool flange by a fixed Havok constraint. Payload mass can be changed from
0 to 10 kg. Disabling payload mode gives the attached body an effective mass of
0.001 kg and removes gravity while preserving the permanent constraint topology.

- The payload is a Havok rigid body; its mass is not a visual-only label.
- IK still solves the ideal target tool pose and sends angles through torque-limited
  motors. No solved transform is written to the robot meshes.
- Each joint reports payload gravity torque as
  `abs(axis dot (radius cross (mass * gravity)))`.
- Torque usage compares that estimate with the configured motor cap and classifies
  the state as within capacity, near saturation or over capacity.
- Auto Demo swings the joints around a compact pose and cycles the payload through
  2 / 5 / 10 / 5 / 2 / 0 kg. The arm follows its path with 2 kg. With 5 and 10 kg
  the wrist and the elbow give way and drop onto their joint stops, intentionally
  exposing tracking loss and contact-limit overshoot; the arm recovers when the
  payload is removed. The estimate counts the payload only, while the motors also
  carry the arm itself, so a joint can give way a little below 100%.
- The first panel explains the experiment and identifies the current demo stage.
  Load states are color-coded: green within capacity, amber near saturation and
  red when the estimated required payload torque exceeds a motor limit.
- Tool/payload collisions are disabled by the fixed constraint; floor and
  non-neighbor collisions remain physical.

```text
examples/
  babylonjs/
    havok/
      payload_and_torque/
        index.html
        index.js
        kinematics.js
        inverse_kinematics.js
```

## Inverse Kinematics (6 DOF)

The IK sample reuses the FK model and solves a target tool position and orientation
for J1-J6. It uses a numerical **6x6 Jacobian** and damped least-squares
pseudoinverse. Every iteration clamps joint limits and each joint step; deterministic
multi-start retries escape common local minima without adding randomness.

- Target position: X / Y / Z in metres.
- Target orientation: Roll / Pitch / Yaw, converted to a quaternion.
- Solve IK performs an immediate solve; continuous tracking repeats at 24 Hz.
- Each solve starts from the previous joint targets, and the arm moves to a
  new solution with one smooth joint-space move.
- Ideal solver pose, physical Havok tool pose and residuals remain separate.
- The UI reports iterations, manipulability, position/orientation residuals,
  convergence state and physical tracking error.
- Solved angles are only motor targets. The sample never writes a solved pose
  directly to a robot mesh.
- Unreachable targets keep finite, bounded best-effort angles and are labeled
  as not converged. Auto Demo generates reachable FK path targets around a
  pose away from the shoulder and wrist singularities, so the joint solution
  follows the target without jumps.

```text
examples/
  babylonjs/
    havok/
      inverse_kinematics/
        index.html
        index.js
        kinematics.js
        inverse_kinematics.js
```

## Forward Kinematics (6 DOF)

The FK sample uses the same physical 6 DOF arm and computes the ideal tool pose
from the six measured joint angles. FK never drives the robot: Havok continues to
move each physical link through torque-limited constraint motors. The red marker
and coordinate frame follow the ideal calculation, while the physical tool flange
is measured separately from the rendered rigid body.

- `kinematics.js` defines the single source of truth for joint axes, base offset,
  link offsets and forward transformation. It returns the six joint frames, tool
  position and tool quaternion.
- The initial physical robot pose is built from the same FK frames, avoiding a
  second copy of link placement math.
- The panel reports ideal and physical tool position, ideal Euler X / Y / Z,
  position error in mm and quaternion orientation error in degrees.
- FK axes and tool trail can be hidden independently. Auto Demo, four poses,
  gravity, joint torque limits and physics-shape display remain available.
- A visible nonzero error is expected under gravity and at difficult poses: it
  represents finite constraint stiffness, motor torque and physical compliance,
  not an FK transform being copied into the rendering pose.

```text
examples/
  babylonjs/
    havok/
      forward_kinematics/
        index.html
        index.js
        kinematics.js
```

## Robot Arm (6 DOF)

The 6 DOF sample extends the 3 DOF chain with wrist yaw, pitch and roll. It uses
the same primitives-only robot construction, 240 Hz Physics V2 simulation,
torque-limited velocity motors, WebGPU preference and WebGL fallback.

| Joint | Motion | Limits | Initial target | Default max torque |
|:--|:--|:--|--:|--:|
| J1 | Base yaw | -150 to +150 deg | 0 deg | 100 N m |
| J2 | Shoulder pitch | -80 to +80 deg | -25 deg | 90 N m |
| J3 | Elbow pitch | -135 to +135 deg | 60 deg | 60 N m |
| J4 | Wrist yaw | -170 to +170 deg | 20 deg | 25 N m |
| J5 | Wrist pitch | -120 to +120 deg | 25 deg | 20 N m |
| J6 | Wrist roll | -170 to +170 deg | 0 deg | 12 N m |

The GUI includes independent target/current angle and torque controls for every
joint, Home / Ready / Horizontal Tool / Folded presets, gravity, auto demo, axis
visualization, physics-shape visualization and reset. The seven physical bodies
after the static base are modeled with descending masses from 3 kg to 0.3 kg.
This keeps the root stronger than the wrist as the chain grows.

```text
examples/
  babylonjs/
    havok/
      robot_arm_6dof/
        index.html
        index.js
```

## Robot Arm (3 DOF)

| Library | [Ammo.js](https://github.com/kripken/ammo.js/) | [Cannon.js](https://github.com/schteppe/cannon.js) / [cannon-es](https://github.com/pmndrs/cannon-es) | [Havok](https://github.com/BabylonJS/havok) | [Oimo.js](https://github.com/lo-th/Oimo.js/) / [OimoPhysics](https://github.com/saharan/OimoPhysics) | [PhysX](https://github.com/fabmax/physx-js-webidl) | [Rapier](https://github.com/dimforge/rapier) |
|:--|:--|:--|:--|:--|:--|:--|
| WebGL 1.0 | | | | | | |
| WebGL 2.0 | | | | | | |
| WebGPU | | | | | | |
| [Babylon.js](https://github.com/BabylonJS/Babylon.js) | | | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_arm/) | | | |
| [three.js](https://github.com/mrdoob/three.js/) | | | | | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/robot_arm/) | |
| [PlayCanvas](https://github.com/playcanvas/engine) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/robot_arm/) | | | | | |
| [Rhodonite](https://github.com/actnwit/RhodoniteTS) | | | | | | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/robot_arm/) |
| [Filament](https://github.com/google/filament) | | | | | | |

The WebGL / WebGPU rows reserve future native-API implementations. The
implemented Babylon.js, PlayCanvas and Rhodonite samples prefer WebGPU and fall
back to WebGL. Use `?renderer=webgl` to force WebGL, or `?renderer=webgpu` to
request WebGPU; the status reports the active backend.

### Controls

- **J1 / J2 / J3 target angle**: joint-space position commands in degrees.
  Current angles are measured from the simulated bodies, not copied from targets.
- **Max torque**: each angular motor's output cap in N m. Set to zero to release
  a joint and observe gravity. A loaded, torque-limited joint may not reach its target.
- **Gravity**, **Auto Demo**, **Show Joint Axes**, **Show Physics Shapes**.
- **Reset**: rebuild the physics world and restore the initial pose, targets,
  torque caps, gravity, camera and display options. Auto Demo and Show Physics
  Shapes start on, including after Reset, in every implemented sample.
- **Show Tool Trail**, **Show Trails** or **Show Body Trail**, in the nine
  samples that mark a point: the path of the point over the last 240 to 360
  rendered frames. The trail is a tube of eight sides, about 24 mm wide at the
  point and narrower toward its end, in one colour without shading. Each section
  of the tube is at right angles to the motion, so the trail has the same width
  from every side. Each test checks that the tube follows its point.
- Drag to orbit, scroll/pinch to zoom. The control panel supports keyboard input.

### Physics model

All distances, masses and times use **m, kg and s**; gravity is **9.81 m/s^2**.
Angles are displayed in degrees and converted as each physics API requires.

| Part | Shape / dimensions (m) | Mass (kg) |
|:--|:--|--:|
| Base | Box, 0.85 x 0.30 x 0.85 | Static |
| Rotating base | Cylinder, radius 0.28, height 0.24 | 3 |
| Upper arm | Box, 0.20 x 1.20 x 0.24 | 2 |
| Forearm | Box, 0.16 x 1.00 x 0.20 | 1.5 |
| End effector | Box, 0.30 x 0.20 x 0.25 | 0.5 |

| Joint | Axis in parent frame | Limits | Initial target | Default max torque |
|:--|:--|:--|--:|--:|
| J1: base yaw | Y | -150 to +150 deg | 0 deg | 100 N m |
| J2: shoulder pitch | Z | -80 to +80 deg | -25 deg | 90 N m |
| J3: elbow pitch | Z | -135 to +135 deg | 60 deg | 45 N m |

- Babylon.js **Physics V2** `PhysicsAggregate` bodies and three
  `Physics6DoFConstraint` joints. Each joint locks translation and two angular axes,
  limits the remaining axis, and uses a torque-limited Havok **VELOCITY** motor
  inside a closed-loop **position controller**. The outer loop commands the
  rate of the joint command plus the measured angle error times a gain
  (6 /s, capped at 2.5 rad/s).
  This avoids the rotated-frame position-target limitations of the pinned native
  position motor while still moving every link through actual constraint motors.
- Rhodonite renders primitives and Rapier owns the rigid bodies. Each Hinge is
  an impulse revolute joint with explicit physical limits and a force-based,
  torque-capped velocity motor. Rapier bodies are stepped at a fixed 240 Hz;
  measured rotations drive the GUI and no animated transform drives a link.
- The end effector is a separate rigid body attached by a fixed constraint, not a
  fourth actuated degree of freedom. Decorative joint covers add no extra mass.
- The collision shapes of boxes and cylinders are **convex hulls**, in every
  Babylon.js + Havok sample. Havok rounds the edges of a box or cylinder shape,
  and the physics viewer draws only the core of the shape, smaller by the radius
  of the edges on every side: 15 mm for a box and 5% of the smallest dimension
  for a cylinder. A link of the arm was drawn at 81% to 90% of its size, and a
  wall of 12 mm in the Fruit Sorting Robot without thickness. A convex hull has
  a radius of about 1.5% of its smallest dimension, so every body is drawn at
  96% of its size or more; each test checks this. A cylinder shape of Havok is a
  prism with 16 sides, and its hull here is the same prism, so only the edges
  change. The wheels of the Mobile Robot have 32 sides. Spheres and capsules are
  drawn at their size and stay as they are.
- Inertia and centers of mass are those of the solid boxes and cylinders, not
  of their hulls; the specified masses are supplied to the bodies.
- Collisions are disabled only between directly constrained neighbors.
  Non-neighbor and floor collisions remain enabled and can prevent a target
  from being reached.
- Fixed **240 Hz** physics substeps. Slider and Auto Demo targets pass through a
  critically damped follower limited to **45 deg/s**, so the commanded joint
  speed never jumps.
  Auto Demo uses simulation time, not render-frame counts. Rendering and GUI
  updates are separate from the physics-step controller.
- Mesh transforms are set only when constructing the initial bodies. During
  simulation Havok moves the links; no animation writes robot transforms.
- Joint limits are solver constraints, not transform clamps: small numerical
  overshoot is possible, especially at contact or insufficient motor torque.

This is an educational rigid-body simulation, not a calibrated industrial robot
or a controller for real hardware.

## Structure and local use

```text
examples/
  babylonjs/
    havok/
      robot_arm/
        index.html
        index.js
  threejs/
    physx/
      physx-common.js
      left-handed-math.js
      robot_arm/
        index.html
        index.js
```

The layout follows [webgl-physics-examples](https://github.com/cx20/webgl-physics-examples):
`examples/<rendering-library>/<physics-engine>/<sample>/`.
Future engines should preserve the same robot dimensions, joint conventions and
controls. Model creation, joint control and rendering are separate functions in
the sample; no common framework is required yet. Asset directories will be added
only when needed.

No build step or package installation is required. Serve the repository with any
static HTTP server (for example `python -m http.server 8000`), then open
`http://localhost:8000/examples/babylonjs/havok/robot_arm/`.
The 6 DOF sample uses
`http://localhost:8000/examples/babylonjs/havok/robot_arm_6dof/`.
The FK sample uses
`http://localhost:8000/examples/babylonjs/havok/forward_kinematics/`.
The IK sample uses
`http://localhost:8000/examples/babylonjs/havok/inverse_kinematics/`.
The Payload and Torque sample uses
`http://localhost:8000/examples/babylonjs/havok/payload_and_torque/`.
The Parallel Gripper sample uses
`http://localhost:8000/examples/babylonjs/havok/parallel_gripper/`.
The Pick and Place sample uses
`http://localhost:8000/examples/babylonjs/havok/pick_and_place/`.
The Vacuum Gripper sample uses
`http://localhost:8000/examples/babylonjs/havok/vacuum_gripper/`.
The Delta Robot sample uses
`http://localhost:8000/examples/babylonjs/havok/delta_robot/`.
The Mobile Robot sample uses
`http://localhost:8000/examples/babylonjs/havok/mobile_robot/`.
The Quadruped Robot sample uses
`http://localhost:8000/examples/babylonjs/havok/quadruped_robot/`.
The Humanoid Robot sample uses
`http://localhost:8000/examples/babylonjs/havok/humanoid_robot/`.
The Joint Motor Control sample uses
`http://localhost:8000/examples/babylonjs/havok/joint_motor_control/`.
The Conveyor Belt sample uses
`http://localhost:8000/examples/babylonjs/havok/conveyor_belt/`.
The Fruit Sorting Robot sample uses
`http://localhost:8000/examples/babylonjs/havok/fruit_sorting_robot/`.
The URDF Loader sample uses
`http://localhost:8000/examples/babylonjs/havok/urdf_loader/`.
The Tower of Hanoi sample uses
`http://localhost:8000/examples/babylonjs/havok/tower_of_hanoi/`.
The Cube Solver Hand sample uses
`http://localhost:8000/examples/babylonjs/havok/cube_solver_hand/`.
The SCARA Robot sample uses
`http://localhost:8000/examples/babylonjs/havok/scara_robot/`.
The Cartesian Robot sample uses
`http://localhost:8000/examples/babylonjs/havok/cartesian_robot/`.
The Stewart Platform sample uses
`http://localhost:8000/examples/babylonjs/havok/stewart_platform/`.
The LiDAR Sensor sample uses
`http://localhost:8000/examples/babylonjs/havok/lidar_sensor/`.
The Dual Arm Robot sample uses
`http://localhost:8000/examples/babylonjs/havok/dual_arm_robot/`.
The RRT Motion Planning sample uses
`http://localhost:8000/examples/babylonjs/havok/rrt_motion_planning/`.
The Impedance Control sample uses
`http://localhost:8000/examples/babylonjs/havok/impedance_control/`.
The three.js + PhysX samples use the same directory names under
`http://localhost:8000/examples/threejs/physx/`: `robot_arm/`,
`robot_arm_6dof/`, `forward_kinematics/`, `inverse_kinematics/`,
`joint_motor_control/`, `payload_and_torque/`, `parallel_gripper/`,
`pick_and_place/`, `vacuum_gripper/`, `tower_of_hanoi/`, `delta_robot/`,
`mobile_robot/`, `quadruped_robot/`, `humanoid_robot/`, `urdf_loader/`,
`conveyor_belt/`, `fruit_sorting_robot/` and `cube_solver_hand/`.
The PlayCanvas + Ammo.js samples use the same directory names under
`http://localhost:8000/examples/playcanvas/ammojs/`: `robot_arm/`,
`robot_arm_6dof/`, `forward_kinematics/`, `inverse_kinematics/`,
`joint_motor_control/`, `payload_and_torque/`, `parallel_gripper/`,
`pick_and_place/`, `vacuum_gripper/`, `tower_of_hanoi/`, `delta_robot/`,
`mobile_robot/`, `quadruped_robot/`, `humanoid_robot/`, `urdf_loader/`,
`conveyor_belt/`, `fruit_sorting_robot/` and `cube_solver_hand/`.
The Rhodonite + Rapier samples use the same directory names under
`http://localhost:8000/examples/rhodonite/rapier/`.
Use localhost or HTTPS for WebGPU. Opening HTML via `file:` is not supported.
An internet connection is needed for CDN JavaScript and WASM.

Pinned dependencies:

- Babylon.js **9.38.0**, loaded as a classic script from jsDelivr.
- `@babylonjs/havok` **1.3.14**, with matching UMD JavaScript and WASM URLs.
- WebGPU shader translators from the Babylon.js **9.38.0** tag, also via jsDelivr.
- PlayCanvas **2.24.3**, with its Ammo WASM glue and binary from the matching
  PlayCanvas Engine **2.24.3** tag.
- Rhodonite **0.27.0**, loaded as ESM from jsDelivr.
- `@dimforge/rapier3d-compat` **0.21.0**, including Rapier's bundled WASM.

The Babylon.js HTML script URLs are the single source of truth for its
dependency versions.
[`cdn-loader.js`](examples/babylonjs/havok/cdn-loader.js) derives the adjacent
Havok WASM URL and Babylon shader-translator URLs from the actually loaded script
URLs. Versioned query strings on that loader and each sample entry point prevent
an older cached entry script from pairing assets from a different release. The
PlayCanvas import map and `ammo-common.js` pin the corresponding engine and Ammo
asset tag. The Rhodonite / Rapier import maps and
`rhodonite-rapier-common.js` pin the remaining dependency pair.

### three.js + PhysX

The three.js + PhysX samples keep the robot dimensions, joint limits, torques,
controls and Auto Demo of the Babylon.js + Havok samples. They differ in these
points:

- **Modules.** three.js and the PhysX WASM build are published only as ES
  modules, so these pages load them through an import map and
  `<script type="module">`. There is still no build step. The pinned versions
  are three.js **0.187.0** and `physx-js-webidl` **2.9.1**, a WASM build of
  NVIDIA PhysX **5.12** under the MIT license.
- **Robot arms are articulations.** PhysX solves a chain of links as one
  reduced-coordinate articulation. Its joint positions are exact: the links do
  not drift apart, and a joint angle is read without a measurement error. Each
  joint has a velocity drive with a torque limit, the same servo as the Havok
  motor. On the 6-DOF arm in Auto Demo, a chain of PhysX D6 joints lagged its
  command by up to 1.9 deg and opened its joints by 0.6 mm at the tool; the
  articulation lagged by 0.3 deg and kept its joints closed.
- **Mirrored Z.** Babylon.js is left-handed and three.js right-handed. The
  three.js scenes mirror Z, and a turn about +Y there is a turn about -Y here,
  so a robot takes the same pose at the same joint angles and the camera sees
  it from the same side.
- **Cylinders.** PhysX has no cylinder primitive. A convex hull of two rings of
  points stands in for it. By default PhysX cooks a hull with the sides that
  lie within 0.7 mm of one plane merged, so the 64-sided hull of a small
  cylinder keeps about half of its sides. The URDF Loader cooks its cylinders
  with every side kept, so their volume is within 0.2% of the round cylinder.
- **Shared module.** `examples/threejs/physx/physx-common.js` loads PhysX, steps
  a scene at 240 Hz with an accumulator, sets up the three.js stage, draws the
  physics shapes and builds articulations. PhysX objects are not garbage
  collected, so a world releases everything it created when the sample resets.
- **Left-handed math.** Kinematics, IK and the numbers in the GUI stay in the
  left-handed frame of the Babylon.js samples. `left-handed-math.js` is a classic
  script with the few Babylon.js math classes they use, so `kinematics.js` and
  `inverse_kinematics.js` are the Babylon.js files with `BABYLON.` replaced by
  `LeftHanded.`. Poses are mirrored only where they meet the three.js scene, and
  the FK and IK numbers equal those of the Babylon.js samples.
- **Joint torque.** Joint Motor Control reads the torque of each joint from the
  articulation cache (`eLINK_INCOMING_JOINT_FORCE`) instead of from the motor.
  Its mode D uses the position drive of the articulation (a spring and damper
  with a torque limit) in place of the Havok position motor.
- **Payload.** The payload of Payload and Torque is a link of the arm's
  articulation. With the payload off it keeps a mass of 0.001 kg and does not
  feel gravity, because an articulation link cannot be removed while it runs.
- **Contacts.** The filter shader of `physx-js-webidl` lets two shapes collide
  only when the group of each is in the collision mask of the other, which is
  also the rule of Havok, and a shape without filter data collides with
  nothing. Every shape therefore gets a group and a mask; by default it is in
  every group and collides with every group, like a Babylon.js shape. Contact
  events come from a simulation event callback. A touch is reported within the
  sum of the contact offsets of two shapes (2 cm each by default), so the
  fingers, cups, objects and trays use 2 mm.
- **Friction.** PhysX combines two frictions by their average and Havok by the
  smaller one; the materials use the smaller one. By default the PGS solver of
  PhysX applies friction only in its last iterations: an object that slid down
  between two fingers drifted sideways by up to half its fall, and with
  friction in every iteration it slides straight. The TGS solver also removed
  the drift, but it made the joint servos of the arms track less closely.
- **Grippers.** A finger is a link of the arm's articulation on a prismatic
  joint whose velocity drive pushes with at most the grip force, and the joint
  position is the finger offset. A gripped object or disk gets 32 position
  iterations; with the default 4 it jittered in the grasp, and the grasp state
  flickered between `GRASPED` and `SLIPPING`. The suction of the Vacuum Gripper
  is a pair of opposite forces on the object and the cup, as in the Babylon.js
  sample.
- **Disks.** A Hanoi disk is one body with 24 box shapes around its hole, and
  its mass and moments of inertia are those of a solid ring.
- **Closed chains.** An articulation is a tree. The Delta Robot's base, upper
  arms and rods form one; six D6 joints of PhysX, outside the articulation,
  tie the rods to the free platform, and a seventh keeps the platform level
  like the orientation guide of the Babylon.js sample.
- **Vehicles and legged robots.** The Mobile Robot, Quadruped and Humanoid are
  articulations with a floating root link. Their planar guides are D6 joints
  to the world. The Mobile Robot steps at 120 Hz, as in the Babylon.js sample.
- **Calibrations of the physics.** Some values of the Babylon.js samples were
  measured on Havok, and PhysX needs its own. The wheel odometry of the Mobile
  Robot uses a rolling radius of 0.17966 m and a track width of 1.1552 m from
  a straight-line and a spin-in-place run (Havok: 0.1796 m and 1.0812 m). The
  Quadruped uses 32 solver iterations and a drive damping of 2000 N m s/rad on
  its legs: with fewer iterations the stance feet slid 0.4 m over the walk,
  and with the stiffest drive the body was kicked up when the gait settled.
  Its low-friction floor has friction 0.001, because with PhysX the slow
  crawl still walks on 0.005.
- **Conveyor belts.** A belt is a kinematic actor. Before every step it is sent
  one step of the belt travel ahead, and after the step it is put back, so
  contacts carry the boxes and the fruit by friction while the belt stays in
  place, as the animated Havok body with a teleport pre-step does in the
  Babylon.js samples. The suction cup of the Fruit Sorting Robot holds a fruit
  with a locked D6 joint.
- **URDF robots are articulations.** The URDF Loader builds one articulation
  per robot. Links that fixed joints connect form one link of it with their
  combined mass properties, as in the Babylon.js sample, and every movable
  joint of the URDF is a joint of the articulation. From the URDF frame to the
  mirrored scene is a proper rotation, (x, y, z) to (x, z, -y), so a joint
  turns and slides in the sense of the URDF about the turned axis, and its
  joint position is the URDF joint position.
- **Cube Solver Hand.** The hand is one articulation of 22 links on its base.
  PhysX has no joint that slides and turns, so a link of 5 g without a shape
  sits between each fingertip and its pad. The hand and the cube use 32
  position and 8 velocity iterations: with the default 4 and 1 the fingers did
  not reach the height of a lift. The two halves of a cube with an unlocked
  layer are joined by a D6 joint; its drive with the target 0 is the dry
  friction, with the limit given as an impulse per step. A wall of the cup is
  two boxes, upright and leaning, with the inner faces of the Babylon.js hull.
- **WebGL only.** The three.js WebGPU renderer uses another material system and
  is not used yet.

Units of PhysX that the samples rely on, measured in the browser: an inertia is
in kg m^2 (Havok takes it for a mass of 1); the force limit of a joint drive is
an impulse per step unless the constraint flag `eDRIVE_LIMITS_ARE_FORCES` is set;
and a D6 drive turns the opposite way to the sign of its target velocity.
`getGlobalPose()` returns an object that the next call overwrites, so a pose is
copied before another one is read.

Unlike the reference's development-library URLs, these URLs are versioned for
reproducibility. The GUI is plain HTML; there are no external models, textures,
GUI frameworks or bundlers. The URDF models of the URDF Loader sample are text
files of this repository, made of boxes, cylinders and spheres.

### PlayCanvas + Ammo.js

The PlayCanvas ports keep the primitive geometry, controls, task logic and
physics quantities of the corresponding Babylon.js / three.js samples. Their
shared `ammo-common.js` keeps PlayCanvas / Ammo setup separate from each robot
or task controller.

- **Pinned modules.** PlayCanvas is an ES module from its 2.24.3 npm release.
  Ammo is the matching `ammo.wasm.js` / `ammo.wasm.wasm` pair from the
  PlayCanvas Engine 2.24.3 tag, with the adjacent `ammo.js` fallback.
- **Physics V2 equivalent.** PlayCanvas `RigidBodyComponentSystem` and
  `JointComponentSystem` create the actual Bullet bodies and Hinge joints. The
  world runs in fixed 1/240 s steps and the auto physics update is disabled, so
  the sample controller supplies every motor command immediately before Ammo
  advances a step.
- **Mirrored Z.** Babylon.js is left-handed and PlayCanvas right-handed. As in
  the three.js ports, the PlayCanvas scenes mirror Z: kinematics, task logic and
  the numbers in the GUI stay in the left-handed frame of the Babylon.js
  samples, and points are mirrored only where they meet the scene. A turn about
  the axis (x, y, z) there is a turn about (-x, -y, z) here, by the same angle,
  so a robot takes the same pose at the same joint angles, and each camera
  starts at the mirror of the Babylon.js camera and sees the scene from the
  same side. Most ports used to take the left-handed numbers as they were and
  drew the mirror image of the Babylon.js scene.
- **Hinge motors.** J1 turns about -Y, the mirror of +Y in Babylon.js; J2 and
  J3 turn about the arm-chain Z axis. PlayCanvas reports hinge speed in degrees
  per second and scales its torque cap by the fixed timestep. The measured
  angle is unwrapped into each joint's range, because J3 spans the Ammo wrap at
  +/-180 degrees.
- **Additional constraints.** The six-axis arms and closed delta mechanism use
  Hinge and Fixed joints; grippers use Slider joints for the fingers; the
  suction of the Vacuum Gripper is a pair of opposite forces on the payload
  and the cup, as in the Babylon.js sample, and no joint; the Hanoi
  disks are compound collision rings; the mobile and legged robots use driven
  wheel or limb Hinge joints and planar guides. Direct transforms drive only
  kinematic views and static fixtures, not joint motion.
- **Conveyor belts.** A belt is a kinematic body that stays in place. Bullet
  takes the velocity of a kinematic body from where the body was one step
  before, so before every step a belt is put one step of its travel ahead and
  told that it comes from its own place, and after the step it is put back.
  The friction of the contact then carries the boxes and the fruit. A script
  used to push them toward the belt speed with a force, on belts without
  friction. Bullet multiplies the frictions of the two bodies, so a belt has
  the friction of the line and a box or a fruit has 1; contacts are solved
  with two friction directions. The infeed belt of the Conveyor Belt lies 2 mm
  above the main belt, which the other stacks do not need. With level belts
  Bullet shared the weight of a box that lay on both belts in a different way
  for each box: the boxes left the infeed belt at 0.40 to 0.69 m/s, turned by
  up to 5 deg, and their spacing varied by 5%. With the step a box lies on the
  infeed belt alone until its centre of mass has passed the end of it, and
  rides at the speed of that belt until its rear end has left it.
- **Stack timing.** Most samples run a local accumulator at 1/240 s. The Mobile
  Robot retains the 1/120 s calibration of the other stacks. The URDF loader,
  belts and fruit sorter supply controller updates immediately before each
  Ammo step so the task can be advanced deterministically in tests.
- **WebGPU / WebGL 2.** The application asks `createGraphicsDevice` for WebGPU
  first and WebGL 2 second. A forced `?renderer=webgl` request loads WebGL 2.
  The canvas follows the parent layout instead of filling the entire window.
- **Reset.** The robot entity hierarchy is destroyed and rebuilt. Counts of
  rigid bodies, collision components, joints and render components stay fixed
  across resets, and gravity, controls, display flags and camera are restored.
- **Cube Solver Hand.** This Ammo build binds no angular motor of a slider, so
  a plate of 20 g between each fingertip and its pad slides, and the pad turns
  on it. A slider takes its force limit unscaled, and this Bullet build turns
  it into F / step^2, so the sample passes F * step^2; the test measures 12.0 N
  per pad. The disks of the pads and the palm are 16-sided prisms of 8 boxes:
  on Bullet cylinders the cube crept by 1 to 2 mm. Bullet multiplies two
  frictions, so the cube has 0.6 and everything it touches 1.0. The solver uses
  100 iterations, two friction directions, split impulse for every overlap and
  a slop of 0.05 mm. The build binds neither the friction mode nor the slop:
  the sample writes them into `btContactSolverInfo` after it has checked the
  layout of that structure, and stops with an error if the layout differs.
  Without two friction directions a held cube slid down at about 4 cm/s.
  Reset makes a new Bullet world, so a run after Reset does not depend on what
  happened before it.
- **Slider motors.** PlayCanvas hands the force limit of a slider motor to
  Bullet as it is, and this build of Bullet multiplies it by the step rate
  where it should divide by it: a limit of F pushes with F / step^2. The
  samples pass F * step^2 (`sliderForceLimit()` in `ammo-common.js`). Passed
  unscaled, the 35 N of a finger were up to 2 MN. In the Tower of Hanoi the
  fingers closed through the disk to their smallest gap and pressed it out
  below their tips, and the puzzle still ended solved, because a disk that
  hung under the gripper fell onto its peg. In the Parallel Gripper a finger
  pushed with 234 N, and 5 N of effort held the stroke of the URDF SCARA,
  which carries 10 N. The limit of a hinge is a torque: PlayCanvas scales that
  one itself.
- **Finger friction.** By default Bullet solves the friction of a contact along
  one direction, and an object between two fingers crept down at about 2 cm/s
  however hard they pressed. `useTwoFrictionDirections()` in `ammo-common.js`
  sets the solver mode with friction in both directions of a contact, and
  split impulse for every overlap: without the latter two Hanoi disks shook
  for a second after one was put on the other. This build of Ammo does not
  bind the mode, so it is written into the memory of the solver settings after
  a check of their layout, and the page stops with an error if the layout
  differs. The Parallel Gripper, the Pick and Place and the Tower of Hanoi use
  it. The friction of the contacts carries the object now: the Pick and Place
  and the Tower of Hanoi no longer add a force that stood in for it, and what a
  grip can carry is 2 * grip force * friction (Bullet multiplies the friction
  of the two bodies).
- **Physics shapes.** Show Physics Shapes draws every collision shape as a
  white wireframe, as the Babylon.js and three.js samples do: a mesh of the
  size of the shape at the place of its body, drawn with
  `RENDERSTYLE_WIREFRAME`. The floor is a shape too. The materials of the
  meshes are drawn a little deeper (`depthBias`), so a mesh does not hide the
  wireframe of a shape of its own size. The shapes used to be translucent blue
  surfaces of the size of the meshes, which could not be told from the meshes.
  The Humanoid Robot has no such switch.

```text
examples/
  playcanvas/
    ammojs/
      ammo-common.js
      robot_arm/
      robot_arm_6dof/
      forward_kinematics/
      inverse_kinematics/
      joint_motor_control/
      payload_and_torque/
      parallel_gripper/
      pick_and_place/
      vacuum_gripper/
      tower_of_hanoi/
      delta_robot/
      mobile_robot/
      quadruped_robot/
      humanoid_robot/
      urdf_loader/
      conveyor_belt/
      fruit_sorting_robot/
```

Each sample directory contains its `index.html`, `index.js` and only the
engine-independent helpers it needs.

### Rhodonite + Rapier

The Rhodonite ports render with the engine's ESM primitives and materials while
Rapier owns every dynamic body and joint. `rhodonite-rapier-common.js` keeps
Rhodonite setup, renderer fallback, primitive creation, fixed-step stepping,
Rapier body/joint helpers, camera controls and transform synchronization in one
place.

- **Pinned modules.** Rhodonite **0.27.0** and
  `@dimforge/rapier3d-compat` **0.21.0** are imported directly from jsDelivr.
  The compat module includes its WASM binary, so there is no build step.
- **Joints and motors.** Robot and mechanism links use Rapier impulse revolute,
  prismatic, fixed, spherical or generic constraints. Revolute/prismatic
  motors use Rapier's force-based model and `setMotorMaxForce`; hard limits are
  explicitly installed with `setLimits`.
- **Rendering / physics split.** Controllers update motor commands first, then
  call `World.step()` at 1/240 s (Mobile Robot: 1/120 s). Rhodonite entity
  transforms are copied from measured Rapier body poses only after each step.
- **Coordinates.** Task targets and readouts use the Babylon.js frame. At the
  boundary to Rhodonite and Rapier, a point or force becomes `(x, y, -z)`,
  a rotation axis becomes `(-x, -y, z)`, and a quaternion becomes
  `(-x, -y, z, w)`. Meshes and colliders therefore agree: in Tower of Hanoi,
  for example, the table is in front of the arm with peg A on the left.
  The orbit camera uses the reflected Babylon.js position and target on startup
  and Reset. URDF Loader keeps its own URDF-to-scene convention and framing;
  Cube Solver Hand already converts both the cube and its camera.
- **WebGPU / WebGL 2.** Rhodonite asks for `ProcessApproach.WebGPU` first and
  retries `WebGL2` in Auto mode. `?renderer=webgpu` and `?renderer=webgl` force
  one backend. The shared orbit camera follows the responsive parent canvas.
- **Mass properties and reset.** Collider density derives the requested SI mass;
  the URDF sample applies principal inertia and center of mass explicitly.
  Reset frees the Rapier world, deletes Rhodonite entities and restores camera,
  gravity, controls and render flags without object-count growth.
- **Vacuum Gripper.** The suction is a pair of opposite forces on the payload
  and the cup, as in the Babylon.js sample; a fixed joint used to hold the
  payload. A force that is added to a Rapier body stays until it is removed,
  so each step applies the force as an impulse of force * step. The payload
  hangs by the friction of the cup, and comes to rest 5.9 mm from the target
  (0.24 mm with the joint).
- **Cube Solver Hand.** The generic joint of Rapier 0.21 has no motor, so each
  pad turns on a carrier body of 10 g that slides on a prismatic joint. Before
  every step the colliders of the cube are given their own size again, which
  makes Rapier drop the contacts of the step before: without that the cube came
  to rest on contacts that no longer existed, 11.7 mm above the floor of the
  cup, and rolls failed about half the time. The world uses 32 substeps, 4 PGS
  passes, a contact frequency of 240 Hz and a prediction distance of 2 mm. A new
  cube starts 0.5 mm above the cup. Colours are converted from sRGB, and the
  sample has its own camera and lights for a hand of 0.6 m.
- **Physics shapes.** Show Physics Shapes draws every Rapier collider as a
  wireframe of lines: the edges of a box and a diagonal of each face, the rims
  and spokes of a cylinder, meridians and parallels of a sphere. A compound
  collider is drawn as its parts, and the floor is a shape too. The lines are
  magenta, because white lines, as in the other stacks, do not show on the
  light surfaces of these samples. They are 1 mm outside the shape, so a mesh
  of the same size does not hide them. The shapes used to be translucent
  surfaces of the size of the meshes, which were not drawn at all.

```text
examples/
  rhodonite/
    rapier/
      rhodonite-rapier-common.js
      robot_arm/
      robot_arm_6dof/
      forward_kinematics/
      inverse_kinematics/
      joint_motor_control/
      payload_and_torque/
      parallel_gripper/
      pick_and_place/
      vacuum_gripper/
      tower_of_hanoi/
      delta_robot/
      mobile_robot/
      quadruped_robot/
      humanoid_robot/
      urdf_loader/
      conveyor_belt/
      fruit_sorting_robot/
```

## GitHub Pages

Publish from **Settings > Pages > Deploy from a branch > main > / (root)**.
GitHub serves the HTML and JavaScript directly, without a custom Actions workflow.
The sample URL is:

https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_arm/

The PlayCanvas + Ammo.js base URL is:

https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/

The Rhodonite + Rapier base URL is:

https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/

The 6 DOF sample URL is:

https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_arm_6dof/

The FK sample URL is:

https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/forward_kinematics/

The IK sample URL is:

https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/inverse_kinematics/

The Payload and Torque sample URL is:

https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/payload_and_torque/

The Parallel Gripper sample URL is:

https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/parallel_gripper/

The Pick and Place sample URL is:

https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/pick_and_place/

The Vacuum Gripper sample URL is:

https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/vacuum_gripper/

The Delta Robot sample URL is:

https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/delta_robot/

The Mobile Robot sample URL is:

https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/mobile_robot/

The Quadruped Robot sample URL is:

https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/quadruped_robot/

## Validation

Open the sample, wait for the controls, then run this in the browser console:

```javascript
(await import('../../../../tests/robot_arm.js')).runRobotArmTests();
```

For the 6 DOF sample:

```javascript
(await import('../../../../tests/robot_arm_6dof.js')).runRobotArm6DofTests();
```

For the FK sample:

```javascript
(await import('../../../../tests/forward_kinematics.js')).runForwardKinematicsTests();
```

For the IK sample:

```javascript
(await import('../../../../tests/inverse_kinematics.js')).runInverseKinematicsTests();
```

For the Payload and Torque sample:

```javascript
(await import('../../../../tests/payload_and_torque.js')).runPayloadAndTorqueTests();
```

For the Parallel Gripper sample:

```javascript
(await import('../../../../tests/parallel_gripper.js')).runParallelGripperTests();
```

For the Pick and Place sample:

```javascript
(await import('../../../../tests/pick_and_place.js')).runPickAndPlaceTests();
```

For the Vacuum Gripper sample:

```javascript
(await import('../../../../tests/vacuum_gripper.js')).runVacuumGripperTests();
```

For the Delta Robot sample:

```javascript
(await import('../../../../tests/delta_robot.js')).runDeltaRobotTests();
```

For the Mobile Robot sample:

```javascript
(await import('../../../../tests/mobile_robot.js')).runMobileRobotTests();
```

For the Quadruped Robot sample:

```javascript
(await import('../../../../tests/quadruped_robot.js')).runQuadrupedRobotTests();
```

For the Humanoid Robot sample:

```javascript
(await import('../../../../tests/humanoid_robot.js')).runHumanoidRobotTests();
```

For the Joint Motor Control sample:

```javascript
(await import('../../../../tests/joint_motor_control.js')).runJointMotorControlTests();
```

For the Conveyor Belt sample:

```javascript
(await import('../../../../tests/conveyor_belt.js')).runConveyorBeltTests();
```

For the Fruit Sorting Robot sample:

```javascript
(await import('../../../../tests/fruit_sorting_robot.js')).runFruitSortingRobotTests();
```

For the URDF Loader sample:

```javascript
(await import('../../../../tests/urdf_loader.js')).runUrdfLoaderTests();
```

For the Tower of Hanoi sample:

```javascript
(await import('../../../../tests/tower_of_hanoi.js')).runTowerOfHanoiTests();
```

For the Cube Solver Hand sample:

```javascript
(await import('../../../../tests/cube_solver_hand.js')).runCubeSolverHandTests();
```

For the SCARA Robot sample:

```javascript
(await import('../../../../tests/scara_robot.js')).runScaraRobotTests();
```

For the Cartesian Robot sample:

```javascript
(await import('../../../../tests/cartesian_robot.js')).runCartesianRobotTests();
```

For the Stewart Platform sample:

```javascript
(await import('../../../../tests/stewart_platform.js')).runStewartPlatformTests();
```

For the LiDAR Sensor sample:

```javascript
(await import('../../../../tests/lidar_sensor.js')).runLidarSensorTests();
```

For the Dual Arm Robot sample:

```javascript
(await import('../../../../tests/dual_arm_robot.js')).runDualArmRobotTests();
```

For the RRT Motion Planning sample:

```javascript
(await import('../../../../tests/rrt_motion_planning.js')).runRrtMotionPlanningTests();
```

For the Impedance Control sample:

```javascript
(await import('../../../../tests/impedance_control.js')).runImpedanceControlTests();
```

For the three.js + PhysX samples, from their pages:

```javascript
(await import('../../../../tests/threejs-physx/robot_arm.js')).runRobotArmTests();
(await import('../../../../tests/threejs-physx/robot_arm_6dof.js')).runRobotArm6DofTests();
(await import('../../../../tests/threejs-physx/forward_kinematics.js')).runForwardKinematicsTests();
(await import('../../../../tests/threejs-physx/inverse_kinematics.js')).runInverseKinematicsTests();
(await import('../../../../tests/threejs-physx/joint_motor_control.js')).runJointMotorControlTests();
(await import('../../../../tests/threejs-physx/payload_and_torque.js')).runPayloadAndTorqueTests();
(await import('../../../../tests/threejs-physx/parallel_gripper.js')).runParallelGripperTests();
(await import('../../../../tests/threejs-physx/pick_and_place.js')).runPickAndPlaceTests();
(await import('../../../../tests/threejs-physx/vacuum_gripper.js')).runVacuumGripperTests();
(await import('../../../../tests/threejs-physx/tower_of_hanoi.js')).runTowerOfHanoiTests();
(await import('../../../../tests/threejs-physx/cube_solver_hand.js')).runCubeSolverHandTests();
(await import('../../../../tests/threejs-physx/delta_robot.js')).runDeltaRobotTests();
(await import('../../../../tests/threejs-physx/mobile_robot.js')).runMobileRobotTests();
(await import('../../../../tests/threejs-physx/quadruped_robot.js')).runQuadrupedRobotTests();
(await import('../../../../tests/threejs-physx/humanoid_robot.js')).runHumanoidRobotTests();
(await import('../../../../tests/threejs-physx/conveyor_belt.js')).runConveyorBeltTests();
(await import('../../../../tests/threejs-physx/fruit_sorting_robot.js')).runFruitSortingRobotTests();
(await import('../../../../tests/threejs-physx/urdf_loader.js')).runUrdfLoaderTests();
```

For the PlayCanvas + Ammo.js samples, from their pages:

```javascript
(await import('../../../../tests/playcanvas-ammojs/robot_arm.js')).runRobotArmTests();
(await import('../../../../tests/playcanvas-ammojs/robot_arm_6dof.js')).runRobotArm6DofTests();
(await import('../../../../tests/playcanvas-ammojs/forward_kinematics.js')).runForwardKinematicsTests();
(await import('../../../../tests/playcanvas-ammojs/inverse_kinematics.js')).runInverseKinematicsTests();
(await import('../../../../tests/playcanvas-ammojs/joint_motor_control.js')).runJointMotorControlTests();
(await import('../../../../tests/playcanvas-ammojs/payload_and_torque.js')).runPayloadAndTorqueTests();
(await import('../../../../tests/playcanvas-ammojs/parallel_gripper.js')).runParallelGripperTests();
(await import('../../../../tests/playcanvas-ammojs/pick_and_place.js')).runPickAndPlaceTests();
(await import('../../../../tests/playcanvas-ammojs/vacuum_gripper.js')).runVacuumGripperTests();
(await import('../../../../tests/playcanvas-ammojs/tower_of_hanoi.js')).runTowerOfHanoiTests();
(await import('../../../../tests/playcanvas-ammojs/cube_solver_hand.js')).runCubeSolverHandTests();
(await import('../../../../tests/playcanvas-ammojs/delta_robot.js')).runDeltaRobotTests();
(await import('../../../../tests/playcanvas-ammojs/mobile_robot.js')).runMobileRobotTests();
(await import('../../../../tests/playcanvas-ammojs/quadruped_robot.js')).runQuadrupedRobotTests();
(await import('../../../../tests/playcanvas-ammojs/humanoid_robot.js')).runHumanoidRobotTests();
(await import('../../../../tests/playcanvas-ammojs/urdf_loader.js')).runUrdfLoaderTests();
(await import('../../../../tests/playcanvas-ammojs/conveyor_belt.js')).runConveyorBeltTests();
(await import('../../../../tests/playcanvas-ammojs/fruit_sorting_robot.js')).runFruitSortingRobotTests();
```

For the Rhodonite + Rapier samples, from their pages:

```javascript
(await import('../../../../tests/rhodonite-rapier/robot_arm.js')).runRobotArmTests();
(await import('../../../../tests/rhodonite-rapier/robot_arm_6dof.js')).runRobotArm6DofTests();
(await import('../../../../tests/rhodonite-rapier/forward_kinematics.js')).runForwardKinematicsTests();
(await import('../../../../tests/rhodonite-rapier/inverse_kinematics.js')).runInverseKinematicsTests();
(await import('../../../../tests/rhodonite-rapier/joint_motor_control.js')).runJointMotorControlTests();
(await import('../../../../tests/rhodonite-rapier/payload_and_torque.js')).runPayloadAndTorqueTests();
(await import('../../../../tests/rhodonite-rapier/parallel_gripper.js')).runParallelGripperTests();
(await import('../../../../tests/rhodonite-rapier/pick_and_place.js')).runPickAndPlaceTests();
(await import('../../../../tests/rhodonite-rapier/vacuum_gripper.js')).runVacuumGripperTests();
(await import('../../../../tests/rhodonite-rapier/tower_of_hanoi.js')).runTowerOfHanoiTests();
(await import('../../../../tests/rhodonite-rapier/cube_solver_hand.js')).runCubeSolverHandTests();
(await import('../../../../tests/rhodonite-rapier/delta_robot.js')).runDeltaRobotTests();
(await import('../../../../tests/rhodonite-rapier/mobile_robot.js')).runMobileRobotTests();
(await import('../../../../tests/rhodonite-rapier/quadruped_robot.js')).runQuadrupedRobotTests();
(await import('../../../../tests/rhodonite-rapier/humanoid_robot.js')).runHumanoidRobotTests();
(await import('../../../../tests/rhodonite-rapier/urdf_loader.js')).runUrdfLoaderTests();
(await import('../../../../tests/rhodonite-rapier/conveyor_belt.js')).runConveyorBeltTests();
(await import('../../../../tests/rhodonite-rapier/fruit_sorting_robot.js')).runFruitSortingRobotTests();
```

The dependency-free regression checks pause each sample's fixed-step loop,
exercise the actual physics world, then reset and resume the sample. A failure
throws an error. The tests directly step the selected engine only to accelerate
simulation time; production uses the normal render update.

Initial validation on Windows / Chromium (VS Code integrated browser):

| Check | Result |
|:--|:--|
| Independent targets and stationary tracking | All three joints; error below 0.1 deg after settling |
| Smooth commands | Commanded joint speed changed by at most 2.5 deg/s per physics step; Auto Demo lag below 0.5 deg |
| Physical joint limits (controller overridden) | All six stops; peak overshoot below 0.15 deg |
| Gravity and torque caps | Released shoulder falls with gravity, stays still without it; 90 N m holds its target |
| Auto Demo stability | 10 simulated minutes; finite states, no limit violations, anchor gap below 1 mm |
| Frame-rate independence | Identical final poses at simulated 30, 60 and 144 render FPS |
| Reset | 20 repeats, including physics-shape display; initial pose restored, no body/mesh count growth |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the motion rework |
| WebGPU fallback | Simulated unavailable API and device-initialization failure both select WebGL |
| GUI and responsive layout | Toggles, sliders, debug shapes and a 390 px viewport checked |

The ten-minute test is accelerated **simulation time**, not a ten-minute wall-clock
rendering soak. Deliberately injected WebGPU failures produce diagnostic logs;
normal WebGL / WebGPU runs do not. WebGL 1-only hardware, Firefox, Safari, physical mobile devices,
multi-hour operation and real hardware accuracy have not been verified.

### PlayCanvas + Ammo.js validation

The Robot Arm (3 DOF) baseline passed in Windows / Chromium for both WebGL 2 and
WebGPU. PlayCanvas 2.24.3 and the matching Ammo WASM assets loaded without
console errors.

| Check | Result |
|:--|:--|
| Independent targets | Four targets across J1, J2 and J3; worst settled error 0.079 deg |
| Smooth commands | Command speed changed by 2.438 deg/s per step; Auto Demo lag 0.447 deg |
| Physical joint limits | Six controller-overridden stops; worst overshoot 0.962 deg |
| Gravity and torque | Released J2 moved 55 deg under gravity and stayed at Home without gravity; 90 N m held within 0.00003 deg |
| Frame-rate independence | Identical poses at simulated 30, 60 and 144 render FPS |
| Ten simulated minutes | Joint anchors stayed within 0.297 mm; maximum body distance 2.848 m and angular speed 0.914 rad/s; no range violation |
| Reset | Twenty repeats kept 6 rigid bodies, 6 collisions, 4 joints and 43 render components; targets, torque caps, gravity, display flags and camera were restored |
| WebGPU / fallback | The full test passed on forced WebGPU. Forced WebGL 2 passed too; with `navigator.gpu` unavailable, `renderer=auto` selected WebGL 2 |
| Responsive layout | No horizontal overflow at a 390 px-wide viewport; controls remain available below the 55 vh canvas |

The sixteen additional PlayCanvas samples passed their focused WebGL 2 browser
regressions. Every page also initialized Ammo and rendered a physical world on
WebGPU; no console errors were reported. Results include:

| Sample group | Validation |
|:--|:--|
| 6 DOF arm / FK / IK / motor control / payload | Four FK presets, six independent arm targets, physical Hinge limits, four inverse-kinematics targets, sine/saturation controls, four payload stages and ten-minute arm/FK soaks passed. 6 DOF anchor separation stayed within 5.22 mm; continuous IK tracking stayed within 4.88 mm / 0.22 deg |
| Parallel Gripper / Pick and Place / Vacuum Gripper / Tower of Hanoi | Physical slider contacts and force/friction failures ran. Parallel Gripper: with 35 N set, the fingers push with 35.1 and 34.9 N (sum of the contact impulses); a 60 N grip lifts the 1 kg object 0.25 m with 1.6 mm of slip; 8 N carry it with a friction of 1.4 and do not lift it with 0.2; a cycle of the Auto Demo takes 21.9 s, with 2.7 mm of slip in the strong lift and 60.5 mm, the hover height, in the weak grip. Pick and Place left the object on the tray within 1.1 mm with 3.0 mm worst in-grip slip; with 2 N per finger, or with 8 N on the 4 kg object, the object slid out of the fingers at the lift and stayed on the Pick tray. Vacuum: the 23.9 N of the suction hold the 1 kg payload against the cup without a joint; it moved 0.1 mm under the cup and was placed within 0.6 mm, and with the vacuum switched off on the way it fell 0.35 m in 0.4 s. The verified three-disk Hanoi mode solved all seven moves in 73.83 s with the ring threaded over real peg collision shapes: the fingers hold each disk by its rim, with 1.1 mm of slip in the grip and every disk within 1.2 mm of its peg axis. With the weak grip of 1.5 N the first disk is moved, and the second slips out during the lift and falls back onto its peg |
| Delta Robot / Mobile Robot / Quadruped / Humanoid | Closed-chain Delta tracking stayed within 3.38 mm; the mobile course finished in 20.2 s with 0.120 m odometry error; quadruped Crawl/Trot and low-friction/low-torque failures completed; the humanoid made six physical, contact-gated steps and finished a 1.055 m walk |
| URDF Loader / Conveyor Belt / Fruit Sorting | Three built-in URDF models parsed and moved, the SCARA ink/slider paths ran. The belts carry by contact friction: in 2 s a box travelled 754 mm on 756 mm of belt travel, and 8 mm, at the speed it was fed with, on belts without friction. A box crossed to the main belt at 0.405 m/s, the speed of the infeed belt, and reached 0.8 m/s 0.083 s and 18.5 mm of slip after its rear end had left the infeed belt (friction * g gives 0.067 s and 13.3 mm for a box that lies flat; the box first comes down the 2 mm step); it turned 0.07 deg. Belt spacing was 0.987 to 1.009 m (mean 0.998 m) at a 0.5 m pitch, and the boxes stopped 7.9 mm before the station on average. A fruit travelled 275.5 mm on 276.3 mm of belt travel without lateral drift, and 0.005 mm on a belt without friction; the normal fruit stage sorted 17 good fruit into the correct bins with zero wrong or lost fruit |
| Renderer / cleanup | Every one of the 16 pages reported an actual WebGPU device and a populated Ammo world. Each focused suite exercised Reset; counts returned to the initial rigid bodies, collisions, joints and render components |
| URDF Loader | The stroke of the SCARA carries about 10 N: an effort of 20 N holds it at its target and 5 N let it sink to its end. The writing of "hello" is the same as before, 5 strokes of 3427 points |
| Physics shapes (WebGL 2) | In the 16 samples with the switch, every collision shape has a wireframe of its size at its place, within 0.001 mm: 5 to 88 shapes for each sample, the floor included. The switch hides all of them. In the Tower of Hanoi the capsule of a peg was 0.06 m shorter than its mesh; it has the height of the mesh now |
| Same picture as Babylon.js | The places of meshes of the same name, at the start and while the sample runs, were compared with the Babylon.js sample. In all 18 samples they are the Babylon.js places with Z negated, not their mirror image, and the cameras of the 14 samples changed for this start at the mirror of the Babylon.js camera. Before, 12 samples were the mirror image, the Mobile Robot had its chassis and caster behind the axle, and the near and far guides of the Conveyor Belt had changed places. The boxes of the Hanoi rings used to be turned about Y the wrong way, up to 90 deg across their radius; they lie along it now. Forward Kinematics, Inverse Kinematics and Payload and Torque turn Euler angles in the order of Babylon.js now, so their panels show the pitch, yaw and roll of the Babylon.js sample |

Ammo's Bullet constraints remain softer than the PhysX articulation at some
high-load contacts. Stance-foot and carried-object slip are reported rather
than replaced by direct mesh constraints. The tests
keep contacts, gravity and motor torque caps enabled.
The PlayCanvas Hanoi UI exposes the validated three-disk physics task; the
engine-independent solver is still checked for one to five disks. The 4/5-disk
Ammo contact solve remains outside the verified scope.

The ten-minute check is accelerated simulation time, not a wall-clock rendering
soak. WebGL 1-only hardware, Firefox, Safari, physical mobile devices, multi-hour
operation and real accelerator accuracy have not been verified.

### Rhodonite + Rapier validation

The 3 DOF baseline's full regression passed on both WebGL 2 and WebGPU.
Every additional Rhodonite page initialized Rapier and rendered an actual
WebGPU device without console errors; each focused physics regression was run
on WebGL 2.

| Sample group | Validation |
|:--|:--|
| Robot Arm (3 DOF) | Four independent targets settled within 0.082 deg; all six forced stops stayed within 0.050 deg; Auto Demo lag 0.418 deg; gravity/90 N m cap behaved physically |
| 3 DOF endurance / renderer | Identical poses at simulated 30, 60 and 144 FPS; ten minutes had 0.00184 mm maximum anchor separation, 2.848 m maximum body distance and 0.909 rad/s maximum angular speed; 20 resets kept 6 bodies, 6 colliders, 3 joints and 47 render entities |
| 6 DOF arm / FK / IK / motor control / payload | 6 DOF hard limits overshot at most 0.015 deg; FK was within 0.035 mm / 0.002 deg in a ten-minute run; continuous IK stayed within 8.7 mm / 0.371 deg; sine, saturation, overload, pause/step, four payload stages and reset checks passed |
| Parallel Gripper / Pick and Place / Vacuum / Hanoi | Gripper lift slipped 1.26 mm; Pick and Place placed the object 0.72 mm from target with 0.80 mm maximum in-grip slip; with 2 N per finger, or with 8 N on the 4 kg object, the object slid out of the fingers at the lift and stayed on the Pick tray; the vacuum held the payload with 23.9 N and no joint and placed it within 5.9 mm, and with the vacuum switched off on the way the payload fell 0.34 m in 0.4 s; the 3-disk Hanoi task solved 7 moves in 73.83 s, with 1.76 mm peg-axis error and 4.29 mm slip |
| Delta / Mobile / Quadruped / Humanoid | Delta Auto Demo stayed within 1.56 mm; mobile waypoint and safety-stop modes completed. With the caster on the correct side of the axle, the low-friction preset uses the slider minimum (0.10); all four waypoints were reached with 2.97 m maximum odometry error versus 0.23 m in normal mode. Quadruped Crawl/Trot moved 2.86 m with 169 mm stance slip; humanoid completed six contact-gated steps and 1.009 m of travel with 2.74 mm slip |
| URDF / Conveyor / Sorting | Three URDF models parsed and moved with mass/COM/inertia; fixed descendants merge into movable bodies, and massless-intermediate, limitless-continuous and rotated-prismatic-frame cases were checked. SCARA wrote the whole "hello" (1.62 m of line) with 739 ink points and no gap above 1.3 mm, and a second text on top by moving the oldest of its 1200 points; conveyor delivered 6 boxes with 2.0 mm mean station error and identical 30/60/144 FPS stepping; normal sorting produced 9 correct fruit, no wrong bin, 3.7 mm platform error and physical 5.11° / 109.99° shoulder stops |
| WebGPU / responsive / cleanup | All 17 Rhodonite pages reported a real WebGPU renderer and non-empty Rapier world. Every page had no horizontal overflow at a 390 px-wide viewport, no visible error, and the focused Reset tests restored body/collider/joint/entity counts |
| Physics shapes (WebGL 2) | In all 17 samples every collider, and every part of a compound collider, has a wireframe of its size at its place: 5 to 88 shapes for each sample, the floor included. The largest difference is 1.8 mm, of which 1 mm is the distance of the lines from the shape. The switch hides all of them |

The Rhodonite Hanoi UI exposes the validated three-disk physical task; its
engine-independent solver is checked from one to five disks. The 4/5-disk
Rapier contact solve remains outside the verified scope. Ten-minute checks are
accelerated simulation time rather than wall-clock rendering soaks. Firefox,
Safari, physical mobile devices, WebGL 1-only hardware and multi-hour operation
were not verified.

### Robot Arm (6 DOF) validation

Initial validation on Windows / Chromium (VS Code integrated browser):

| Check | Result |
|:--|:--|
| Independent J1-J6 tracking | All six targets settled with error below 0.0002 deg |
| Smooth commands | Commanded joint speed changed by at most 4.1 deg/s per physics step; Auto Demo lag below 1.3 deg |
| Physical joint limits | All twelve stops; peak overshoot below 0.3 deg |
| Pose presets | Home, Ready, Horizontal Tool and Folded each settled below 0.0001 deg |
| Gravity and torque caps | Released J3 moved 75 deg; a 90 N m motor held its target |
| Auto Demo stability | 10 simulated minutes; finite states, no limit violations, anchor gap about 0.3 mm |
| Frame-rate independence | Identical final poses at simulated 30, 60 and 144 render FPS |
| Reset | 20 repeats; 9 bodies / 16 meshes restored with no growth |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the motion rework |
| Responsive GUI | Controls, physics shapes and demo checked at a 390 px viewport |

The accelerated 6 DOF soak and regression checks use the same browser-console
test entry point described above. Physical mobile devices, WebGL 1-only hardware,
Firefox, Safari and multi-hour operation remain unverified.

### Forward Kinematics validation

Initial validation on Windows / Chromium (VS Code integrated browser):

| Check | Result |
|:--|:--|
| Known geometry | Zero pose = (0, 3.7, 0) m; six frames and identity tool orientation |
| Independent J1-J6 tracking | All six FK calculations changed consistently with measured physics joints |
| Four pose presets | FK / physical tool comparison remained below 5 mm and 0.4 deg |
| Smooth commands | Commanded joint speed changed by at most 4.1 deg/s per physics step; Auto Demo lag below 1.3 deg |
| Ten-minute Auto Demo | Maximum position difference below 0.019 m, orientation difference below 0.7 deg |
| FK visualization | Marker axes and trail toggled; the trail follows the tool point within 0.01 mm, as a tube at right angles to the motion; 390 px viewport had no horizontal overflow |
| Reset | 20 repeats with 9 bodies / 21 meshes and no visualization or memory-object growth |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the motion rework |

The position and orientation differences are useful diagnostics, not a zero-error
promise: the ideal FK model assumes perfectly rigid links and exact constraints,
while Havok enforces joints through a finite-stiffness, torque-limited simulation.

### Inverse Kinematics validation

Initial validation on Windows / Chromium (VS Code integrated browser):

| Check | Result |
|:--|:--|
| Reachable targets | Home, Ready, Horizontal and Folded solved below 5 mm / 0.3 deg |
| Multi-start recovery | Folded target converged from a different basin within joint limits |
| Unreachable target | Finite bounded best solution; non-converged status and residual retained |
| Havok tracking | All four target presets settled below 5 mm / 0.4 deg |
| Torque cap | Releasing J3 changed physical tracking from about 2 mm to 1.44 m |
| Ten-minute Auto Demo | All joint values finite/in-range; max physical pose lag below 0.015 m / 0.7 deg |
| Continuous tracking | Every update converged; the joint solution never jumped (commanded joint speed changed by at most 0.4 deg/s per physics step) |
| Reset and UI | 20 resets, 9 bodies / 25 meshes, target axes and trail restored; 390 px layout has no overflow |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the motion rework |

The physical error includes motor slew, torque, gravity and constraint compliance,
so it is intentionally larger than the ideal solver residual. Physical mobile
devices, WebGL 1-only hardware, Firefox, Safari and multi-hour operation remain
unverified.

### Payload and Torque validation

Initial validation on Windows / Chromium (VS Code integrated browser):

| Check | Result |
|:--|:--|
| Mass-to-torque relationship | 5 kg produced exactly 2.5x the estimated 2 kg joint torques |
| Gravity and payload OFF | Estimated torque became zero; effective physical mass became 0.001 kg |
| Motor saturation | 5 kg at Home exceeded capacity; physical tracking error reached about 1.81 m |
| Torque cap | Reducing J2 from 90 to 0.1 N m increased tracking error from about 0.005 to 3.27 m |
| Auto Demo stages | 2 kg was tracked within 0.2 deg; 10 kg pulled the elbow about 120 deg off its command; the arm was back within 0.1 deg after the payload was removed |
| Ten-minute load demo | Visited 0 / 2 / 5 / 10 kg; finite states, bounded positions, max contact overshoot below 4.4 deg |
| Reset | 20 repeats restored 10 bodies / 26 meshes, 2 kg and demo / shapes ON |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the motion rework |

The torque readout is an estimate of payload gravity torque. It does not claim
to expose Havok's internal actuator torque.

### Parallel Gripper validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Finger constraints | Two LINEAR_X velocity motors; initial 260 mm opening |
| Symmetric open control | Left/right centers stayed symmetric within 0.01 mm; the object stayed on the pedestal |
| Strong grasp and lift | 1 kg object lifted 0.25 m and swung 25 deg; slip about 0.3 mm, tool within 6 mm of its command |
| Force release | Zero finger force let the object slide about 57 mm down the fingers onto the pedestal (`DROPPED`) |
| Finger friction | An 8 N grip held with friction 1.4 (slip below 0.1 mm) and slipped 57 mm with friction 0.2 |
| Object mass | 0.2-5 kg physical object mass updates at runtime; a 35 N grip lifted the 4 kg object |
| Auto Demo cycle | Grasp, lift, slip (60 mm), recovery and release in about 22.4 s; the object returned to within 10 mm of its start |
| Auto Demo off / on | The arm stopped with the object held, then put it back on the pedestal and restarted |
| Ten-minute demo | 27 cycles; finite states; opening stayed within 0.26-0.50 m; the object never left the pedestal area |
| Reset | 20 repeats restored 14 physics bodies / 30 meshes and default gripper settings |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the demo rework |

The grasp state is an educational contact classifier, not a certified industrial
grasp-quality measure. Real grippers also require compliance, force sensing,
surface geometry and calibrated contact models.

### Pick and Place validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Task poses | All five poses hold the gripper vertical above the trays, at least 5 deg inside the joint limits |
| Normal task | Completed in about 12.5 s with the object resting on the Place tray, within 3 mm of the target |
| Motion quality | Tool stayed within 8 mm of its command; the object slipped less than 1 mm in the grasp and tilted less than 0.5 deg |
| Tray clearance | Palm and fingers stayed at least 29 mm above the Place tray |
| Low-force mode | 2 N per finger: the object slid out of the closed fingers at the lift and stayed on the Pick tray; FAILED with "Grip force was too low" after 3.1 s |
| Heavy-object mode | 4 kg and 8 N per finger: the object slid out of the fingers at the lift and stayed on the Pick tray; FAILED with "Object slipped during lift" |
| Low finger friction | Friction 0.1 let the object slide out; FAILED with "Object slipped during lift" |
| Pause / Step / Resume | Paused clock remained fixed and the arm stopped mid-transfer; the task resumed and completed |
| Manual pose preset | Ready pose reached with a smooth joint move |
| Ten simulated minutes | Finite bodies and bounded positions after task completion |
| Reset | 20 repeats restored 15 physics bodies / 33 meshes and HOME state |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the motion rework |

### Vacuum Gripper validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Task poses | Pick, carry and place poses hold the cup vertical, at least 5 deg inside the joint limits; the off-angle pose tilts it 12 deg |
| Normal task | Completed in about 11.5 s with the object resting on the Place tray, within 3 mm of the target |
| Motion quality | Tool stayed within 7 mm of its command; the payload slipped 0.03 mm under the cup and tilted 0.06 deg (0.4 deg while the force was scaled to its weight) |
| Suction model | 5.0 kPa, 80 mm cup and 95% seal give 23.9 N, and all of it pulls the 1 kg payload (9.8 N of weight) against the cup |
| Low pressure | FAILED with insufficient suction force |
| Heavy object | 4 kg case FAILED at the holding-capacity check |
| Developing leak | Sealed first, then released the payload during lift |
| Off-angle approach | FAILED seal validation without entering the lift state; the tilted cup rested on the payload without moving it |
| Pause / Step / Resume | Paused clock remained fixed and the arm stopped mid-transfer with the payload still attached; the task resumed and completed |
| Manual pose preset | Ready pose reached with a smooth joint move |
| Ten simulated minutes | Finite bodies and bounded positions after task completion |
| Reset | 20 repeats restored 13 physics bodies / 34 meshes and HOME state |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the motion rework |

### Delta Robot validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Analytic IK / FK | Home and offset targets round-tripped with error below 0.001 m |
| Unreachable target | Rejected without generating invalid shoulder angles; the platform held its position |
| Reference paths | Circle, polygon, sweep and payload paths start and stop at rest |
| Physical tracking | Offset target reached within about 0.2 mm; at most about 1 mm behind the command during the move |
| Platform orientation | Orientation guide kept drift at 0.00 deg during the regression |
| Full demo | Circle, polygon, vertical sweep and 1.5 kg payload stage completed in about 34.5 s; tracking error at most about 1 mm, rod constraint error about 0.3 mm |
| Pause / Step / Resume | Paused clock remained fixed and the platform stopped smoothly; the demo resumed and completed |
| Torque loss | Zero shoulder torque was reported as "Platform lost the commanded path" |
| Ten simulated minutes | Finite bodies and bounded positions after task completion |
| Reset | 20 repeats restored 12 physics bodies / 34 meshes and HOME state |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the motion rework |

### Mobile Robot validation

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

### Quadruped Robot validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Leg IK | Home foot target round-tripped; unreachable target rejected |
| Four-foot stand | All four contacts held; body speed settled below 0.001 m/s |
| Crawl and Trot | With a 180 mm step at 0.50 Hz, the robot advanced 2.91 m in 29.0 s for 2.71 m commanded. Stance-foot slip was 49 mm and pitch stayed within 0.2 deg. |
| Payload | 10 kg total physical body mass completed the sequence |
| Low friction | About 1.3 m of stance-foot slip caused an explicit crawl failure |
| Low torque | Body collapsed and standing failed with insufficient joint torque |
| Pause / Step | Paused clock remained fixed; Step advanced the state machine |
| Ten simulated minutes | Finite bodies and bounded positions after task completion |
| Reset | 20 repeats restored 15 physics bodies / 26 meshes and STAND state |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the gait rework |

### Humanoid Robot validation

| Check | Result |
|:--|:--|
| Six-step walk | With 400 × 150 mm soles, the robot traveled 1.01 m in six alternating steps and completed its stop in 7.12 s, with 1 mm cumulative foot slip. |
| Walk quality | Forward torso speed stayed between -0.02 and 0.25 m/s for a 0.2 m/s command; torso pitch stayed within 0.3 deg. |
| Standing and balance | Held both feet down for 5 s, then supported the torso on each foot for about 1.45 s, with torso pitch within 0.1 deg. |
| Low friction | Detected 160 mm of foot slip after about 1.59 s. |
| Low torque | Detected loss of upright posture during the initial stand after about 0.25 s. |
| Missing touchdown | Letting the airborne sole pass through the floor prevented the first step from counting. |
| Controls and endurance | Pause and single-step checks, ten simulated minutes and twenty resets passed in headless Chrome with WebGL 2; WebGPU not re-validated after the gait rework. |

### Joint Motor Control validation

| Check | Result |
|:--|:--|
| Reference profiles | 80 deg quintic and trapezoidal moves stayed within 90 deg/s and 360 deg/s^2 and ended on the goal without overshoot; a change of profile did not make the angle jump |
| Static joint torque | For four combinations of load (0 to 3 kg) and angle, the reported torque was within 5.9% of the gravity torque |
| Sine tracking | B lagged 14.4 deg at gain 4 and 7.5 deg at gain 8 (first-order prediction: 14.6 and 7.7 deg); A, C and D stayed within 0.3 deg |
| Step response | A did not move; B and C moved identically and peaked at 131 deg/s; D peaked at 232 deg/s |
| Saturation and recovery | With 3 kg and a 15 N m limit, B, C and D settled at -55.0 deg (gravity equals the limit at -56.9 deg) and A at -71.8 deg. Without the load B, C and D returned within 0.1 deg and A kept 41.8 deg. Homing returned every joint within 0.05 deg |
| Gravity and torque limit | With a zero torque limit the arms hung at -90.4 deg; without gravity they stayed at 0 deg |
| Arm inertia | Released without motor torque, the arm gained speed at the gravity torque divided by its inertia about the joint, within 0.2%, without a load and with 3 kg |
| Physical joint stops | Four stops; peak overshoot below 0.16 deg |
| Auto Demo loop | Seven stages in 43 s, each with the behaviour listed above, then the next loop |
| Charts | 481 samples cover the last eight seconds; pointer and keyboard readouts list every series |
| Frame-rate independence | Identical final angles at simulated 30, 60 and 144 render FPS |
| Pause / Step / Resume | Paused physics did not advance; Step advanced one tick |
| Ten simulated minutes | Finite states inside the joint limits; anchor gap about 0.001 mm |
| Reset | 20 repeats restored 9 physics bodies / 30 meshes and the default settings |
| Real-time run | One 43 s loop with the render loop gave the same stage results as the stepped test |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

### Conveyor Belt validation

| Check | Result |
|:--|:--|
| Line controller | The belt stopped 0.35 m after the sensor signal within 0.01 mm, inside the 2 m/s^2 limit. A sensor signal that came too late was braked at the limit, and the overshoot was reported |
| Box inertia | An angular impulse turned a 2 kg box and a 10 kg box about each axis at the impulse divided by the inertia of a solid box, within 0.3% |
| Belt transport | Boxes rode at the belt speed (relative error below 0.001%) with less than 0.03 mm of lateral drift; the belt bodies did not move |
| Friction-limited start | Belt at 2 m/s^2: box at 1.99 m/s^2 with 0.9 mm of slip. Belt at 20 m/s^2: box at 5.89 m/s^2 (limit 5.89) with 86 mm of slip, for 2 kg and for 10 kg. Friction 0.15: box at 1.47 m/s^2 |
| Box spacing | A 0.5 m pitch gave 0.998 to 1.002 m on the main belt; a 0.7 m pitch gave 1.399 to 1.406 m (expected 1.4 m) |
| Station stops | Mean error: normal 1 mm; hard stop 32 mm (predicted 30 mm); low friction 45 mm (predicted 42 mm); heavy boxes 32 mm |
| Auto Demo loop | Four stages in 46.4 s; 15 boxes delivered, none lost |
| Charts | 481 samples cover the last eight seconds; pointer and keyboard readouts list both series |
| Frame-rate independence | Identical box positions and station errors at simulated 30, 60 and 144 render FPS |
| Pause / Step / Resume | Paused physics did not advance; Step advanced one tick |
| Ten simulated minutes | 228 boxes delivered, none lost; at most 6 boxes on the line; worst station error 46 mm |
| Reset | 20 repeats restored 8 physics bodies / 32 meshes and the default settings |
| Real-time run | One loop with the render loop gave the same station errors as the stepped test |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

### Fruit Sorting Robot validation

| Check | Result |
|:--|:--|
| Feed, classification and suction model | The feed repeats for a seed and mixes three kinds with 28% undersized fruit; size classes and holding forces match hand calculations |
| Fruit inertia | An angular impulse turned every fruit as its mass at a radius of 1 m does: 0.07 to 0.20 kg m^2 for the fruit on the belt, at least 1200 times the inertia of a solid sphere |
| Controller cycle | Without physics, the cup is on the predicted fruit position at the grip and releases over the right bin after 2.01 s at no more than 1.2 m/s. Without tracking it is 86 mm behind the fruit. A fruit beyond the pick window is skipped |
| Normal scenario | In 60 s: 17 fruit sorted, all into the right bin; none missed, no failed grip, none lost; 5 undersized fruit left on the belt. Mean cycle 2.06 s; cup at most 1.9 mm off the fruit centre at the grip |
| Robot motion | Platform within 3.7 mm of its command; rod joint error below 1 mm; no command outside the workspace |
| Fast belt | In 40 s: 17 sorted and 10 good fruit passed unsorted; none in a wrong bin |
| No conveyor tracking | In 40 s: 11 grips failed and none succeeded |
| Weak vacuum | In 60 s: 11 fruit lost from the cup; 6 limes sorted, no apple or orange |
| Belt speed changes | 0.15, 0.25 and 0.12 m/s in one run: no failed grip, cup at most 1.9 mm off |
| Auto Demo loop | Four stages in 76 s: 17 sorted, 10 passed unsorted, 5 failed grips, 3 lost, none in a wrong bin |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Pause / Step / Resume | Paused physics did not advance; Step advanced one tick |
| Ten simulated minutes | 135 fruit sorted, none into a wrong bin; every fruit accounted for; at most 56 physics bodies; platform within 4.5 mm of its command |
| Reset | 20 repeats restored 34 physics bodies / 70 meshes and the default settings |
| Real-time run | One 76 s loop with the render loop gave the same counts as the stepped test |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

### URDF Loader validation

| Check | Result |
|:--|:--|
| Parser, built-in models | The three models are read without errors or warnings |
| Parser, wrong texts | 28 kinds of mistake, from XML that is not well-formed to a joint loop, are each reported with a message and a line. Several mistakes in one text are all reported. Five kinds of ignored content raise warnings |
| Kinematics | Roll, pitch and yaw, and the link poses of the arm and the SCARA arm, match hand calculations. The frame conversion gives the same result before and after a rotation |
| Rigid bodies | The 10 links of the arm form 7 bodies. Mass, centre of mass and inertia of the wrist with the tool flange match a hand calculation |
| Mass properties in Havok | For all 13 moving bodies, the inertia from the URDF equals the inertia that Havok calculates itself from box, cylinder and sphere shapes of the collision geometry, within 0.0003%. From the convex hulls of the sample it calculates up to 5.1% less, because the hull of a cylinder is a prism with 16 sides |
| Shape placement | 20 rays hit the collision shapes within 0.2 mm of the hand-calculated surfaces. The visual meshes fill the calculated bounds |
| Sense of rotation and sliding | 12 cases: yaw, pitch, roll, negative and oblique axes, joint frames turned by rpy, slides in four directions. Each link reaches the hand-calculated position within 0.03 mm |
| Joint ranges | The command stops at both limits. Havok stops a joint without a motor at the upper limit for an axis of +Y and at the lower limit for -Y. A range of +/-270 deg is kept by the controller |
| Effort and velocity | 6 N m hold a load of 2.94 N m; 2 N m let it sag to 46.5 deg (calculated 47.2 deg). 30 N hold a block of 19.6 N; 15 N drop it. A joint moves at its velocity limit within 1% |
| Cart | It rests on the floor. With 4 rad/s on both wheels it rolls 1.76 m in 5 s (calculated 1.78 m). With a faster right wheel it turns left at 94% of the calculated yaw rate. With the root link fixed it does not move |
| Collisions | Links pass through each other. The floor stops a link within 1 mm. A link without a collision shape still moves |
| Editing | Load builds an edited text. A text with two mistakes lists both with their lines and leaves the robot and all object counts unchanged. A click on an error selects its line. Names from the text are shown as text, not as HTML. The edited text survives a model change and Reset |
| Syntax colours | Tags, attributes, values, comments and punctuation have five different colours, with a contrast of at least 5:1 on the editor background. A text that is not well-formed is coloured as well. The coloured copy has the same text, font and scroll position as the editor, and text from the editor is not inserted as HTML |
| Writing, planned | "hello" is five pen strokes. The inverse kinematics agrees with the URDF kinematics. The planned motion stays inside every joint range, uses at most 46% of a joint speed limit and draws at 0.12 m/s |
| Writing, in Havok | The ink has five lines. It lies within 1.3 mm of the planned strokes, and every planned stroke has ink within 1.3 mm. The pen tip is 1.0 to 2.6 mm below the paper surface while it draws and at least 22 mm above it while it travels. The texture shows ink on a line and none 20 mm beside it |
| Drawing by hand | With the sliders, a turn of the shoulder by 30 deg with the pen down draws an arc of 29.9 deg at a radius of 0.597 m (calculated 0.5975 m). The lifted pen draws nothing |
| Model changes | After 24 changes, the counts of meshes, materials, textures, nodes, bodies, Havok shapes and Havok constraints are the same as after the first three |
| Auto Demo loop | Three models in 67 s. Frames and bodies differ by at most 9.9 mm and 0.39 deg on the arm, 2.9 mm on the SCARA arm and 0.4 mm on the cart. Joints stay within 0.22 deg of their commands on the arm and within 0.33 deg and 0.7 mm on the SCARA arm |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Pause / Step / Resume | Paused physics did not advance; Step advanced one tick |
| Ten simulated minutes | 26 model changes, and "hello" written nine times; frames and bodies differ by at most 9.9 mm on the arm; no object was left behind |
| Reset | 20 repeats restored the same object counts and the default settings |
| Real-time run | One 67 s loop with the render loop gave the same differences as the stepped test, without console errors |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

### Tower of Hanoi validation

| Check | Result |
|:--|:--|
| Puzzle rule and solver | Moves against the rule are refused. From the start the solver needs 2^n - 1 moves for 1 to 8 disks. From each of the 81 positions of four disks it takes as many moves as a search over all positions finds to be the fewest |
| Phases of a move | The twelve phases follow in order; a lift needs both fingers on the disk, and the gripper leaves only a disk that rests. Six kinds of failure are reported |
| Tool poses and clearances | The closed-form joint angles put the tool point on its target within 0.0001 mm, with the gripper pointing down and its fingers across the row of pegs. Pegs, disks and fingers leave the planned gaps |
| Disks and pegs in the physics | Five disks of 0.16 to 1.0 kg. An angular impulse turns each one as a ring of its size and mass does, within 1%. A ray through the hole of the tower ends on the table, and rays find the rim, the peg top and the peg side where they belong. The top of the collision ring is flat within 0.03 mm where two of its boxes meet. The physics viewer draws the ring within 0.6 mm of its size, and each of the 21 bodies at 96% of the size of its mesh or more |
| Three disks | Solved in 7 moves and 73 s without a failure. Disks land within 1.9 mm of the peg axis and slip 0.5 mm between the fingers; the tool stays within 10.7 mm of its command |
| Five disks | Solved in 31 moves and 312 s without a failure. Disks land within 2.3 mm of the peg axis and slip 0.8 mm; the tool stays within 12.0 mm of its command; the finished tower is within 1.7 mm of the axis |
| Looking at the disk | A disk that lay 25 mm off its peg axis was put down 1.1 mm off the axis of the next peg |
| Manual moves | A move by hand is carried out; a larger disk onto a smaller one and a move from an empty peg are refused. Next Move makes the move of the solver, and Solve finishes the puzzle: together the 7 moves that the position was away from the goal |
| Weak grip | With 1.5 N the first disk is moved; the second slips out during the lift and falls back onto its peg. The move is reported as failed, and Restart Puzzle builds the tower again |
| Auto Demo loop | Three disks solved after 73.8 s; the next loop starts 3 s later with the same number of objects |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Pause / Step / Resume | Paused physics did not advance; Step advanced one tick |
| Ten simulated minutes | The puzzle was solved seven times without a failure; disks within 2.0 mm of the peg axis; no object was left behind |
| Reset | 20 repeats restored the same object counts and the default settings |
| Real-time run | One loop with the render loop solved the puzzle at the same time as the stepped test, without console errors |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

### Cube Solver Hand validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Moves of the puzzle | The corner and edge tables of U, R and F are those of the usual notation. Every face returns after four quarter turns, and R U R' U' after six times. A swap of two corners, a twisted corner and a flipped edge are refused as states that the puzzle cannot reach |
| Solver | 40 random states solved in 19 to 22 moves, 21 at the median. 36 scrambles of one to six moves got solutions of no more moves than the scramble |
| Finger kinematics | Inverse and forward kinematics agree within 1e-9 m over the workspace. The physical fingers follow a move within 2.3 mm and rest within 1 mm of their place, with the fingertip level within 0.02 deg |
| Turns of the bottom layer | Quarter turns both ways and a half turn end in the state that the move leads to; the palm turns by 90 or 180 deg; the layer is at most 1.9 deg out of line before it locks, and the cube stays within 0.1 mm of the middle of the cup. The front face turns clockwise as the viewer sees it |
| Rolls and all 18 moves | Every face comes to the bottom, and each of the 18 moves ends in the state that the puzzle has after it. The cube slips at most 1.4 mm between the pads, lands within 0.3 mm of the middle of the cup and is level within 0.2 deg. The pieces stand within 0.1 mm and 0.05 deg of the places that the state gives |
| Friction grip | Pads of 4.0 N lift the cube and pads of 2.0 N do not: 4.8 N and 2.4 N of friction against 2.9 N of weight. With the weak grip of 0.6 N the roll is reported as failed, the cube rests in the cup, and the pads open |
| A whole solution | A random state solved in 19 moves and 82.5 s; every face shows one colour; the cube is one body again |
| Twenty solutions | 20 random states solved without a failure in 18 to 22 moves and 81 to 100 s: 406 turns and 403 rolls, the layer at most 1.9 deg out of line, at most 1.9 mm of slip |
| Manual moves | Turn Face makes the move; Next Move makes one move of the solver and Solve the rest; a scramble of four moves is solved in at most four; the buttons are disabled during a move |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Pause / Step / Resume | Paused physics did not advance; Step advanced one tick; the solution went on after Resume |
| Ten simulated minutes | Six cubes solved in 122 moves without a failure; no object was left behind between two moves |
| Reset | 20 repeats restored the same object counts and the default settings |
| Real-time run | One loop with the render loop solved a cube in 22 moves and 98.4 s. Simulated time kept pace with the clock (102.6 s of each), and the next loop started 3 s later, without console errors |
| Size of the drawn physics shapes | All 20 bodies are drawn at 96% of the size of their collision shapes or more |
| Responsive layout | No horizontal overflow in a narrow viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

The three other versions pass the same test file of their stack (headless
Chrome, WebGL 2):

| Check | three.js + PhysX | PlayCanvas + Ammo.js | Rhodonite + Rapier |
|:--|:--|:--|:--|
| Solver | 40 states in 19 to 22 moves | The same | The same |
| Quarter turn / half turn / roll and quarter turn | 1.58 / 1.98 / 4.26 s | 1.58 / 1.98 / 4.28 s | 1.59 / 1.99 / 4.28 s |
| Layer out of line before it locks | 1.65 deg | 1.72 deg | 0.57 deg |
| Slip between the pads in a roll | 0.23 mm | 0.37 mm | 1.5 mm |
| Friction grip | 4.0 N lifts, 2.0 N does not | 4.0 N lifts (the cube creeps 5 mm between the pads), 2.0 N does not | 4.0 N lifts, 2.0 N does not |
| Twenty random states | 20 solved, 18 to 22 moves, 81 to 99 s | 20 solved, 18 to 22 moves, 81 to 100 s | 20 solved, 18 to 22 moves, 81 to 100 s |
| Ten simulated minutes | 6 cubes, no failure | 6 cubes, no failure | 6 cubes, no failure |
| 30 / 60 / 144 FPS, Pause and Step, twenty resets | Identical results; no leaked objects | The same | The same |
| Physics shapes | 20 bodies drawn at their size | 67 shapes, each with its wireframe | 28 colliders (29 with an unlocked layer), each with its wireframe within 1.6 mm |
| Real-time run | One loop solved a cube and started the next. With SwiftShader the page drew 10 FPS, and the simulation ran at 0.92 of the clock | The same, at 4.4 FPS and 0.44 of the clock | The same, at 1.7 FPS and 0.16 of the clock |

In the real-time runs the shared loops of the stacks advance the physics by at
most 0.1 s per frame, so the simulation falls behind the clock when the
software renderer draws fewer than 10 frames a second. A real GPU was not used.

### SCARA Robot validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Kinematics | Forward and inverse kinematics agree within 1e-12 deg and m for 1680 poses in both arm forms. The reach is 0.241 to 0.750 m. A point too far, a point too near, a joint beyond its range and a tool angle in the 20 deg that the tool cannot turn to are refused with their reason |
| PTP and LIN moves | From a feeder place to a pallet place a PTP move takes 1.54 s and leaves the straight line by 145 mm; a LIN move takes 1.69 s and stays on it within 1e-15 m. Both keep every joint inside its speed and acceleration. A line of 0.5 m that passes the shoulder at 0.26 m takes 1.80 s, not the 0.94 s of the tool point alone. A line through the area that the arm cannot fold into is refused |
| Program runner | A move ends when the tool has arrived, the lift waits for a part on the cup, and the cup leaves only a part at rest. A lost part, a refused move and a tool that does not arrive end the program |
| Arm at rest and tool poses | At home the joints are within 0.02 deg of their command and the tool point hangs 2.8 mm low. Six poses in both arm forms are reached within 1.1 mm in the plan view, 2.2 mm in height and 0.001 deg of yaw |
| Physics shapes | The physics viewer draws each of the 17 bodies at 96% of the size of its mesh or more |
| Palletising | PTP: 21.2 s, tool point up to 119 mm beside the line, parts within 1.5 mm and 0.01 deg. LIN: 24.3 s, tool point within 1.2 mm of the line, parts within 0.8 mm. A part slips 0.2 mm on the cup; the tool is up to 7.1 mm off its command |
| Two arm forms | In both forms the tool is within 2 mm of points A and B in the plan view, with its yaw within 0.01 deg; the tool points of the two forms are 2.3 mm apart |
| Standard cycle | Five cycles of 1.89 s each, 1.77 s of it planned moves. The part moves up and down by 28.4 mm for a stroke of 25 mm: the arm sags by 2.0 mm at one end and 3.5 mm at the other, and the stroke overshoots by 1 mm. The part slips 0.01 mm and is put back within 2 mm of its place |
| Heavy part and vacuum | 5 kPa (5.7 N): the part of 1 kg stays within 2 mm. 12 kPa (13.6 N): it rises 15 mm and comes off. 15 kPa (17.0 N): it is lifted 78 mm and put back within 4 mm. With the vacuum off, a carried part falls |
| Manual moves | A point out of reach, a LIN move into the other arm form and a line through the middle are refused, and the arm does not move. The table stops the cup within 3 mm of its top; the move fails after 8 s, the arm holds, and it comes home again. The target fields, Move Tool and Home work |
| Buttons, Pause and Step | Run Program starts a stage and stops it; the manual controls are disabled during a program and during the Auto Demo; paused physics did not advance; Step advanced one tick |
| Auto Demo loop | The five stages in 75.4 s without a failure other than the heavy part; the next loop starts with the parts back on the feeder |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Ten simulated minutes | Seven loops and 104 parts put down without a failure; parts within 1.5 mm and 0.01 deg, 0.4 mm of slip, no object left behind |
| Reset | 20 repeats restored the same object counts and the default settings |
| Real-time run | 95 s with the render loop: one loop and the start of the next, with the same times and errors as the stepped test and without console errors. Simulated time kept pace with the clock |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

### Cartesian Robot validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| G-code | A program with every code that is read gives the moves, feeds, arcs, waits and valve states that it says, with its line numbers. 18 kinds of mistake are reported with their line, and several mistakes of one text together. The 145 lines of the demo programs have none |
| Plans | A trapezoid of speed has the time and the speeds of its equations. A rapid move of 500 x 280 mm takes 1.125 s, and its Y axis arrives 0.40 s before its X axis. The line back takes 1.255 s. A feed above the speed of an axis is cut down. An arc of 18 mm runs at 180 mm/s. A square has a stop at every corner with G61, and is rounded by 2.00 mm with G64 P2. Every demo program stays inside the speed and the acceleration of every axis (shares of 1.000) |
| Machine at rest and axes | The axes rest within 0.02 mm of home. Four rapid moves to the ends of the travel put the nozzle where X, Y and Z say, and the tool point is within 0.09 mm of the axis positions. The bodies weigh 6, 2 and 1 kg |
| Physics shapes | The physics viewer draws each of the 4 bodies at 97% of its size or more |
| Rapid move and line | G0: drawn in 1.125 s, up to 93.4 mm beside the straight line. G1: 1.254 s, within 0.03 mm of it. The axes follow within 0.02 mm. The tool draws 1 mm above the plate, and the sheet shows ink on the lines and none beside them |
| Corners | G61: a stop at every corner, 3.55 s, within 0.13 mm of the path. G64 P1: 1.76 s, never below 299 mm/s once at speed, within 0.72 mm |
| Circle test | Without feed-forward the axes draw a radius of 58.349 mm; R g / abs(exp(i w dt) - 1 + g) with g = 20 /s * dt gives 58.352 mm. With feed-forward 60.000 mm. The tool point draws 58.46 and 60.03 mm |
| Gasket | Done in 10.4 s, 7.5 s of it drawing, within 0.14 mm of the path; four closed lines; 250 mm/s on the outline and the bore, 180 mm/s on the bolt holes |
| Alarm | From home with 10 N, the Y axis is 31.4 mm behind after 0.44 s: alarm in line 3, and the axes hold. By hand the same program runs with 60 N and with 30 N, and 10 N end in an alarm that is counted |
| Editor and manual moves | A text with two mistakes is not run, and both are listed. A text of one's own runs and draws. Clear Plate, Rapid Move and its refusal work. Stop Program brings the tool to rest in 0.25 s within 0.3 mm of its path. Without feed-forward a line at 200 mm/s lags by 10.0 mm |
| Pause and Step | Paused physics did not advance; Step advanced one tick; the manual controls are disabled during the Auto Demo |
| Auto Demo loop | The eight runs of the five stages in 40.5 s, without an alarm other than the one of stage 5; the next loop starts with the motor and the feed-forward as they were |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Ten simulated minutes | 15 loops without an alarm that should not be; the tool within 0.72 mm of its paths, the axes within 0.12 mm of their commands with feed-forward; no object left behind |
| Reset | 20 repeats restored the same object counts and the default settings |
| Real-time run | 52 s with the render loop: one loop and the start of the next, with the same times as the stepped test and without console errors. Simulated time kept pace with the clock |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

### Stewart Platform validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Kinematics | 200 poses: roll, pitch and yaw agree with the rotation; the leg lengths are the distances of the joints; Newton's method finds each pose again from home in 4 steps at most, within 1e-10 m. The Jacobian agrees with differences within 1e-6, and the leg forces carry a weight beside the middle of the plate within 1e-13 N. At home six legs share a weight evenly. A pose too far and a pose too low are refused with the leg and its length |
| Motions | A move starts and ends at its poses. The ride starts and ends at home, stays in reach, uses all six freedoms and moves a leg at 0.20 m/s at most. All 24 moves of the programs are in reach. The circle of the ball has its radius, speed and acceleration. The tilt slopes the plate down toward the target, 4.2 deg for 50 mm, and never more than 7 deg; a ball at rest off its target is pushed more with time |
| Program runner | The steps follow in order; a move waits for the plate to rest and the circle for the ball to rest. A plate off its command, a lost ball, a refused move, and a plate or a ball that does not come to rest end the program |
| Platform at rest | Legs within 0.1 mm of their commands; the plate within 0.04 mm of home; forward kinematics within 0.03 mm of the body; every leg end within 0.04 mm of its joint. 14 bodies with 18 joints |
| Physics shapes | The physics viewer draws each of the 15 bodies, with the ball, at 96% of the size of its mesh or more |
| Single freedoms | Translations: within 0.12 mm of the command on the way, and at each end within 0.04 mm in the freedoms that were not asked for. Rotations: within 0.04 mm and 0.05 deg |
| Ride | Within 0.08 mm and 0.05 deg; a leg at most 0.8 mm from its command; forward kinematics in 3 steps at most, within 0.08 mm and 0.05 deg of the body |
| Ball on the plate | In the middle after 3.1 s, 9.5 mm from it. The push sends it 69 mm away, and it is back after 3.3 s. On the circle within 9.7 mm of its target, at a mean radius of 118 mm, with its spin times its radius at 0.99 of its speed on the plate. The plate tilts by 7.0 deg at most |
| A free ball | The body of the ball is dynamic, and the scene does not write its place into the physics. On slopes of 6 and 8 deg it gains 0.731 and 0.973 m/s^2, 0.998 of 5/7 g sin; its spin times its radius is 0.9999 of its speed, and its energy of rolling 0.997 of the height lost. On 1 deg it stays at rest. On the level plate it slows by 0.002 m/s^2 at 0.30 m/s, by 0.001 at 0.11 and by 0.21 at 0.09. On a plate that keeps 6 deg it rolls off and falls after 1.4 s |
| Load | 45 kg: 97 N a leg at home, held within 0.3 mm; leg 1 needs 135 N in the pose of stage 5, and the plate ends 71 mm below it. 30 kg are carried there and back. At home the statics give 57.7 kg: 53 kg sink the plate by 0.3 mm and 62 kg by 156 mm |
| Manual moves | Move Plate reaches a pose of six numbers within 0.3 mm and 0.05 deg. A pose out of reach is refused with its leg, and the plate stays. Home, Run Program and the load work; Stop Program brings the plate to rest in 0.30 s |
| Pause and Step | Paused physics did not advance; Step advanced one tick; the manual controls are disabled during the Auto Demo |
| Auto Demo loop | The five stages in 62.9 s without a failure other than the load; the next loop starts with the plate cleared and follows within 0.6 mm |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Ten simulated minutes | 9 loops without a failure that should not be; the ball led 9 times, within 9.7 mm of its target on the circle; no object left behind |
| Reset | 20 repeats restored the same object counts and the default settings |
| Real-time run | 80 s with the render loop: one loop and the start of the next, with the same results as the stepped test (the push 69 mm and 3.3 s, the circle within 10 mm) and without console errors. Simulated time kept pace with the clock |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

### LiDAR Sensor validation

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

### Dual Arm Robot validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Layout | Distances between segments that can be worked out by hand; the two links end where the shoulder and elbow angles are meant to put them; arm A turned by 180 deg; the handover and the tray of arm B 1.8 m from arm B |
| Rotations | The quaternions of the plan are those of Babylon.js: products, rotated vectors and rotations from two axes agree within 3e-8 |
| Plan of the bar | For six poses of the bar the two grasps lie on the bar, 1.0 m apart (plus the stretch), with the fingers across it. A move starts and ends at its poses and stays within 0.25 m/s and 25 deg/s |
| Programs in reach | Every tool pose of the five programs is reached along its straight line within the joint limits: 10, 22, 2, 22 and 14 poses. Each program ends with a check, and in the handover arm A opens after arm B has gripped and after the check of both grips |
| Program runner | Steps in order; marks and checks take no time; a check that does not hold, trouble and a step of more than 15 s end the program with their reason |
| Cell at rest | Tools 3.5 and 8.9 mm from their start poses; 29 bodies and 20 joints, none of them on the baton or the bar, which are dynamic bodies of 1 and 3 kg |
| Handover | Done in 40.8 s. The baton is 0.171 m above the trays or more on its way, both grippers are on it for 0.46 s, it slips 0.6 and 0.9 mm, sinks 16.9 mm when arm A lets go and stands 1.3 mm from its place, upright. The arms do not touch and stay 0.59 m apart |
| Repeatable handover | The same program again takes the same time and ends in the same place within 0.001 mm |
| Let go too early | The same program without the grip of arm B: the baton falls, and the program fails with "The baton fell" |
| Carry together | Done in 24.3 s. Yaw -20.06 to 20.07 deg, tilt 8.01 deg. The bar is 4.7 mm and 0.27 deg from its plan at most, slips 1.3 mm in each gripper and ends 1.3 mm from its rest |
| One arm alone | Fails after 4.6 s with "The bar turned in the grip of arm A", at 8.0 deg, with the other end still on its stand |
| Weak grip | 5 N per finger: fails with "Arm A lost the bar", and the bar stays on its stands |
| Out of sync | Arm B late by 0, 0.15, 0.30 and 0.45 s: the bar slips 1.3, 10.0, 36.4 and 66.0 mm in a gripper. All four programs come to their end |
| Pull apart | Asked 60 mm: the grippers part by 29.7 mm, the fingers slide 19.2 and 19.3 mm, and the tools are 19.4 mm from their commands (5.1 mm before the pull) |
| Arms touch, and out of reach | Two tools sent to the same place: "The arms touched each other". A pose 2.8 m away: "Arm A cannot reach its pose" |
| Pause and Step | Paused physics did not advance; a step is one tick |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Auto Demo loop | The five stages in 131 s: done, done, the bar turned in the grip of arm A, done, done. The arms never touch |
| Physics shapes and reset | The physics viewer draws each of the 29 bodies; 10 resets through the five scenarios restored the same object counts, and Reset restores the default settings |
| Real-time run | 62 s with the render loop: stage 1 was done and stage 2 was 17.7 s into its program, without console errors. Simulated time kept pace with the clock |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

### RRT Motion Planning validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Arm model | For 200 random poses the joint frames and the tool point are those of the chain of rotations of Babylon.js, within 1e-7. The closed forms put the tool point on five points, looking down or away from the base, with level fingers |
| Bodies and model | 11 bodies with 6 motor joints and 4 locks. Each body has the size of its box in the model and is within 4.3 mm of it; what may touch what is the same in the model and in the collision masks |
| Gap between boxes | Face to face 0.3 m, overlapping -0.1 m, an edge toward a face, two crossing bars, and corner to corner (0.3 m by the axes). The fingertips 0.06 m above a block; the pose collides when they come within the margin |
| Model against Havok | 1500 random poses for each of three scenarios: in none of them the model has more room than Havok. In 84 to 86% the two agree within 2 mm; the model is more careful by up to 97 mm. 322 to 432 of the poses overlap an obstacle in both |
| Planner and path on two numbers | Around a wall with a gap at its top: found in 178 turns with 109 nodes, every edge free and no longer than a step; the same seed gives the same path and another seed another one. Without the gap the planner gives up at its limit, and a start that is not free is reported. Shortening never lengthens the path and takes 21% off it; the curve starts and ends on the path and its points are equally far apart; the time law stays within the speeds and within 0.94 of the accelerations, and a straight line takes the time of the formula |
| Scenarios | Start and goal are free by more than the margin (65 to 486 mm) and within the joint limits; the straight way between them is blocked after 23 to 31% in every scenario |
| Planned runs | Wall, window and shelf end at the goal without a touch. Turns 9, 2160 and 641; the path is shortened to 62, 62 and 72% in degrees; the moves take 4.2, 6.6 and 4.7 s within the speeds and 0.96 of the accelerations; the curve keeps 34 mm or more in the model; Havok has the arm 28, 36 and 38 mm from the obstacles at least; joint error 0.29 deg and tool error 17 mm at most; the tool ends 7.4, 8.3 and 8.5 mm from the goal |
| Repeatable run, and early collision events | The shelf run again takes the same time and ends in the same place. Havok reports a collision at 47.5 mm, which the bumper does not take for a touch |
| No planner | Fails after 1.6 s with "The arm touched the wall": the palm, at a distance of 0 by Havok |
| No way | Fails with "No path found in 6000 turns" after 3.6 s. The tree of the start has 2604 nodes, that of the goal 1, and the arm has not moved |
| Seeds | Wall 20 of 20, window 12 of 12 and shelf 12 of 12 seeds find a path; every path is valid and no two are the same. Turns: 6 / 12 / 22, 1571 / 4153 / 10 014 and 641 / 4571 / 10 027 (least / median / most). The same seed gives the same search |
| Margin | 0, 40 and 80 mm at the wall: the arm comes within 4.3 mm and touches; 28.5 mm; 62.9 mm |
| Pause and Step | Paused physics did not advance; a step is one tick and 8 turns of the planner |
| Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| Auto Demo loop | The five stages in 43 s: done, done, done, the arm touched the wall, no path found |
| Physics shapes and reset | The physics viewer draws each of the 13 bodies; 10 resets through the five scenarios restored the same object counts, and Reset restores the seed, the margin and the switches |
| Real-time run | 46 s with the render loop: the five stages, and the start of the next loop, without console errors. Simulated time kept pace with the clock |
| Responsive layout | No horizontal overflow in a 390 px wide viewport |
| WebGL 2 | Full regression passed without console errors; WebGPU not validated |

### Impedance Control validation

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

### three.js + PhysX validation

Headless Chrome with WebGL 2, PhysX 5.12.0.

| Check | Robot Arm (3 DOF) | Robot Arm (6 DOF) |
|:--|:--|:--|
| Smooth commands and Auto Demo | Command speed changed by at most 2.4 deg/s per step; Auto Demo lag 0.41 deg | 4.1 deg/s per step; Auto Demo lag 1.26 deg |
| Independent targets | Four targets; error at most 0.016 deg after settling | Six targets; error at most 0.060 deg |
| Pose presets | | Four presets; error at most 0.044 deg |
| Physical joint stops (controller overridden) | Six stops; overshoot 0.011 deg | Twelve stops; overshoot 0.013 deg |
| Gravity and torque caps | Released shoulder falls 55 deg with gravity and stays without it; 90 N m holds within 0.01 deg | Released elbow falls 75 deg with gravity and stays without it; 60 N m holds within 0.04 deg |
| Frame-rate independence | Identical poses at simulated 30, 60 and 144 render FPS | Identical poses |
| Ten simulated minutes | Joints within their limits; joint anchors at most 0.0009 mm apart | At most 0.0008 mm apart |
| Reset | 20 repeats; the same number of PhysX shapes, three.js meshes and wireframes | The same counts |
| Responsive layout | No horizontal overflow in a 390 px wide viewport | No overflow |

| Sample | Check | Result |
|:--|:--|:--|
| Forward Kinematics | Known poses | Zero pose = (0, 3.7, 0) m |
| | J1-J6 targets and four presets | FK and physical tool agree within 0.001 mm and 0.03 deg |
| | Ten simulated minutes of Auto Demo | At most 0.0018 mm and 0.044 deg apart (Havok: 19 mm and 0.7 deg) |
| Inverse Kinematics | Four reachable targets | Solved within 3 mm and 0.16 deg; Folded needed one restart |
| | Physical tracking | Four presets settled within 3 mm and 0.08 deg; releasing J3 moved the tool 1.43 m |
| | Ten simulated minutes of Auto Demo | Every update converged; physical tool within 9.9 mm and 0.34 deg of the target |
| Joint Motor Control | Static joint torque | Within 0.4% of the gravity torque (Havok: 5.9%) |
| | Sine tracking | B lagged 14.4 deg at gain 4 and 7.5 deg at gain 8 (prediction: 14.6 and 7.7 deg); A and C within 0.3 deg, D 0.63 deg |
| | Step response | A did not move; B and C peaked at 120 deg/s; D, a stiff spring, reached 999 deg/s |
| | Saturation and recovery | B, C and D settled at -56.3 deg (gravity equals the limit at -56.9 deg), A at -71.6 deg; without the load A kept its loss of 41.6 deg |
| | Arm inertia | Released arm gained speed as gravity torque / inertia predicts, within 0.4% |
| | Physical joint stops | Four stops; overshoot 0.0001 deg |
| Payload and Torque | Gravity torque | 5 kg gave 2.5 times the torque of 2 kg on every joint |
| | Motor saturation | 5 kg at Home asked for 1.64 times the capacity; the tool sagged 1.77 m |
| | Auto Demo stages | 2 kg lagged 0.25 deg; 10 kg pulled a joint 120 deg off its command (Havok: 120 deg); back within 0.09 deg after the payload was removed |
| | Ten simulated minutes | Finite states; joints at most 0.06 deg past their stops |
| All four | Frame-rate independence | Identical angles at simulated 30, 60 and 144 render FPS |
| | Reset | 20 repeats; the same number of PhysX shapes, three.js meshes and wireframes |
| | Responsive layout | No horizontal overflow in a 390 px wide viewport |

| Sample | Check | Result |
|:--|:--|:--|
| Parallel Gripper | Strong grasp and lift | The 1 kg object was lifted 0.25 m and swung 25 deg; it slipped 0.01 mm and the tool stayed within 1.3 mm of its command (Havok: 0.3 mm and 6 mm) |
| | Force and friction | With zero force the object slid 60 mm down the fingers onto the pedestal; an 8 N grip held with friction 1.4 (slip 0.01 mm) and slipped 60 mm with friction 0.2 |
| | Auto Demo | Grasp, lift, slip, recovery and release in 22.4 s, and the object back on the pedestal; 27 cycles in ten simulated minutes |
| | Grasp state | While the grip was strong the state stayed `GRASPED` (with 4 solver iterations it showed `SLIPPING` in 16% of the steps of the lift) |
| Pick and Place | Normal task | Done in 12.5 s; the object rests 0.02 mm from the target on the place tray (Havok: within 3 mm); tool within 3.7 mm of its command (Havok: 8 mm) |
| | Carrying | The object moved at most 0.4 mm in the grasp and tilted 0.03 deg; the 3 mm drop onto the tray at the release counts as slip in the test (3.0 mm) |
| | Failures | With 2 N per finger, or with 8 N on the 4 kg object, the object slides out of the fingers at the lift and stays on the Pick tray; friction 0.1 fails the lift |
| Vacuum Gripper | Normal task | Done in 11.5 s; the object rests 0.006 mm from the target; tool within 3.7 mm of its command; the payload moved 0.007 mm under the cup and tilted 0.004 deg |
| | Suction | 5.0 kPa, an 80 mm cup and a 95% seal give 23.9 N, all of which pulls the payload against the cup; low pressure, the 4 kg object, a developing leak and a tilted cup fail as designed |
| Tower of Hanoi | Disks and pegs | Five disks of 0.16 to 1.0 kg with the moment of inertia of a ring; rays pass the hole and find rim, peg top and peg side where they belong |
| | Three disks | 7 moves in 73 s; disks land within 0.7 mm of the peg axis and slip 0.008 mm; tool within 3.4 mm of its command (Havok: 1.9 mm, 0.5 mm, 10.7 mm) |
| | Five disks | 31 moves in 312 s; disks within 0.7 mm of the axis, slip 0.012 mm, tool within 3.4 mm (Havok: 2.3 mm, 0.8 mm, 12.0 mm) |
| | Looking at the disk | A disk 25 mm off its peg axis was put down 0.26 mm off the next one (Havok: 1.1 mm) |
| | Weak grip and Auto Demo | 1.5 N lets the second disk slip during the lift; Auto Demo solves three disks in 73.8 s and starts again 3 s later; seven solves without a failure in ten simulated minutes |
| All four | Reset | 20 repeats; the same number of PhysX shapes, three.js meshes and wireframes |
| | Responsive layout | No horizontal overflow in a 390 px wide viewport |

| Sample | Check | Result |
|:--|:--|:--|
| Delta Robot | Physical tracking | The offset target was reached within 0.004 mm, at most 0.76 mm behind the command during the move (Havok: 0.2 mm and 1 mm) |
| | Full demo | All stages in 34.5 s; the platform at most 0.74 mm behind its path, the rod joints at most 0.04 mm apart (Havok: 1 mm and 0.3 mm) |
| | Torque loss | Zero shoulder torque was reported as "Platform lost the commanded path" |
| Mobile Robot | Odometry calibration | With the PhysX calibration, odometry matched the physical motion within 0.02% straight and 0.03% in a spin |
| | Courses | The four waypoints in 20.2 s, stopping 11 mm from the goal with odometry within 0.11 m; 7 kg payload course in 20.3 s; the obstacle stop 0.549 m before the obstacle; the spin stopped on its target yaw with 12 mm of translation (Havok: 2 mm) |
| | Low friction | Wheel slip let odometry drift 1.55 m from the physical pose (Havok: 1.9 m) |
| Quadruped | Stand and walk | Four feet down with the body still (0.002 m/s); 2.76 m walked in 29.0 s for 2.71 m commanded, with 72 mm of stance-foot slip and pitch within 0.17 deg (Havok: 2.91 m, 49 mm, 0.2 deg) |
| | Failures | The low-friction floor fails the crawl after 0.58 m of slip; the low torque cannot stand |
| Humanoid | Six-step walk | 1.03 m in six alternating steps, stopped after 7.11 s, with 0.4 mm of foot slip; torso speed between -0.001 and 0.22 m/s and pitch within 0.12 deg (Havok: 1 mm, -0.02 to 0.25 m/s, 0.3 deg) |
| | Balance and failures | A 5 s stand on both feet, then 1.35 s on each foot with pitch within 0.07 deg; low friction slipped 160 mm after 1.44 s; low torque lost the posture after 0.25 s; a sole that passes through the floor does not count a step |
| All four | Reset | 20 repeats; the same number of PhysX shapes and three.js meshes |
| | Responsive layout | No horizontal overflow in a 390 px wide viewport |

| Sample | Check | Result |
|:--|:--|:--|
| Conveyor Belt | Box inertia | PhysX holds the principal moments of a solid box for 2 kg and 10 kg boxes, along the axes of the box |
| | Belt transport | Boxes rode at the belt speed (relative error 0.013%) with 3.4 mm of lateral drift; the belts did not move (Havok: 0.001% and 0.03 mm) |
| | Friction-limited start | Belt at 2 m/s^2: box at 1.99 m/s^2 with 0.08 mm of slip. Belt at 20 m/s^2: box at 5.76 m/s^2 (limit 5.89) with 86 mm of slip, for 2 kg and for 10 kg. Friction 0.15: box at 1.46 m/s^2 |
| | Spacing and station stops | A 0.5 m pitch gave 0.999 to 1.002 m and a 0.7 m pitch 1.404 to 1.409 m. Mean station error: normal 1 mm; hard stop 31 mm (predicted 30 mm); low friction 45 mm (predicted 42 mm); heavy boxes 31 mm (Havok: 1, 32, 45 and 32 mm) |
| | Auto Demo and ten minutes | Four stages in 46.4 s with 15 boxes delivered; in ten simulated minutes 228 boxes delivered, none lost, worst station error 44 mm (Havok: 46 mm) |
| Fruit Sorting Robot | Normal scenario | In 60 s: 17 fruit sorted, all into the right bin; 5 undersized fruit left on the belt. Mean cycle 2.06 s; cup at most 1.1 mm off the fruit centre at the grip (Havok: 1.9 mm) |
| | Robot motion | Platform within 3.9 mm of its command; rod joints at most 0.04 mm apart (Havok: 3.7 mm and below 1 mm) |
| | Failure scenarios | Fast belt: 17 sorted and 10 passed unsorted. No tracking: 11 grips failed. Weak vacuum: 11 fruit lost, 6 limes sorted and no apple or orange. The same counts as with Havok |
| | Auto Demo and ten minutes | Four stages in 76 s: 17 sorted, 10 passed, 5 failed grips, 3 lost; in ten simulated minutes 135 sorted, none into a wrong bin, at most 56 bodies |
| URDF Loader | Mass properties | For all 13 moving bodies, the inertia from the URDF equals the inertia that PhysX calculates from the collision shapes within 0.32%; the difference is the volume of the cylinder hulls |
| | Shape placement and joints | 20 rays hit the collision shapes within 0.17 mm of the hand-calculated surfaces; 12 joint cases reach the hand-calculated positions within 0.004 mm (Havok: 0.2 mm and 0.03 mm) |
| | Ranges, effort and velocity | The free joints stop at their limits; 2 N m let the bar sag to 46.5 deg (calculated 47.2 deg); a joint moves at its velocity limit within 0.1% |
| | Cart | With 4 rad/s on both wheels it rolls 1.78 m (calculated 1.78 m); with a faster right wheel it turns left at 91% of the calculated yaw rate (Havok: 94%); with the root link fixed it does not move |
| | Writing | The ink lies within 0.001 mm of the planned strokes and covers them within 0.08 mm; the pen tip is within 0.001 mm of the paper surface while it draws (Havok: 1.3 mm, 1.3 mm, and 1.0 to 2.6 mm below the surface). By hand, a 30 deg turn of the shoulder draws an arc of 30.0 deg at 0.5975 m |
| | Auto Demo and ten minutes | URDF frames and PhysX links differ by at most 0.002 mm and 0.00003 deg (Havok: 9.9 mm and 0.39 deg on the arm). Joints stay within 0.22 deg of their commands on the arm and within 0.33 deg and 0.65 mm on the SCARA arm; 26 model changes in ten simulated minutes leave no object behind |
| All three | Frame-rate independence | Identical results at simulated 30, 60 and 144 render FPS |
| | Reset | 20 repeats; the same number of PhysX shapes, three.js objects and wireframes |
| | Responsive layout | No horizontal overflow in a 390 px wide viewport |

Two checks of the URDF Loader test differ from the Babylon.js test. The bar that
sags under its weight is damped at its centre of mass as well, because PhysX
damps the turn of a link about its centre of mass only, which hardly slows a
pendulum about its joint. And the pen is given 2.5 s instead of 1.5 s to come
down onto the paper: its command comes down as a critically damped motion, and
the PhysX drive follows it without sagging onto the paper as the Havok motor did.

Pick and Place, Vacuum Gripper, Tower of Hanoi and the seven samples above also
passed the pause and step checks, and Tower of Hanoi gave identical results at simulated 30,
60 and 144 render FPS. With collisions on, the results of the robot arms,
Forward Kinematics, Inverse Kinematics and Joint Motor Control stayed the same
to the last digit; in Payload and Torque the overloaded arm now collapses
further, as with Havok.

WebGPU, Firefox, Safari and mobile devices have not been validated with these
samples.

## Roadmap

- [x] Robot Arm (3 DOF) - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Robot Arm (6 DOF) - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Forward Kinematics (FK) - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Inverse Kinematics (IK) - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Joint Motor Control - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Payload and Torque - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Parallel Gripper - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Pick and Place - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Vacuum Gripper - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Tower of Hanoi - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Cube Solver Hand - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Delta Robot - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Mobile Robot - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Quadruped Robot - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Humanoid Robot - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] URDF Loader - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [ ] glTF Physics Robot Arm
- [x] Conveyor Belt - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Fruit Sorting Robot - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] SCARA Robot - Babylon.js + Havok
- [x] Cartesian Robot - Babylon.js + Havok
- [x] Stewart Platform - Babylon.js + Havok
- [x] LiDAR Sensor - Babylon.js + Havok
- [x] Dual Arm Robot - Babylon.js + Havok
- [x] RRT Motion Planning - Babylon.js + Havok
- [x] Impedance Control - Babylon.js + Havok
- [ ] Peg-in-Hole (`peg_in_hole`)
- [ ] Dexterous Hand (`dexterous_hand`)
- [ ] Cart Pole (`cart_pole`)
- [ ] Robot Control API
- [ ] Physical AI

## Related Projects

- [webgl-physics-examples](https://github.com/cx20/webgl-physics-examples)

## License

[MIT](LICENSE). External libraries retain their respective licenses.
