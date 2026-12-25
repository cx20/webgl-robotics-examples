# webgl-robotics-examples

Robotics examples using WebGL, WebGPU, and various physics engines.

Compare the same robot simulations across rendering libraries and physics engines.
The samples exist for four stacks: **Babylon.js + Havok**,
**three.js + PhysX**, **PlayCanvas + Ammo.js** and **Rhodonite + Rapier**.
All of them run on all four.

**[Browse the samples](https://cx20.github.io/webgl-robotics-examples/)** ·
Pictures of all samples by topic, with links to each engine.

**[Compare four engines side by side](https://cx20.github.io/webgl-robotics-examples/examples/compare/)** ·
Run the same six-axis IK trajectory in four synchronized views. Pause, step a single
physics tick, or reset all four arms and compare tool errors and time per step.
[Local setup and measurement notes](docs/development.md#four-engine-comparison).

## Implemented examples

| Sample | Screenshot | Babylon.js + Havok | three.js + PhysX | PlayCanvas + Ammo.js | Rhodonite + Rapier |
|:--|:--|:--|:--|:--|:--|
| [Robot Arm (3 DOF)](docs/samples/robot_arm.md) | [<img src="assets/screenshot/robot_arm.jpg" width="240" alt="Robot Arm (3 DOF)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_arm/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_arm/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/robot_arm/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/robot_arm/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/robot_arm/) |
| [Robot Arm (6 DOF)](docs/samples/robot_arm_6dof.md) | [<img src="assets/screenshot/robot_arm_6dof.jpg" width="240" alt="Robot Arm (6 DOF)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_arm_6dof/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_arm_6dof/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/robot_arm_6dof/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/robot_arm_6dof/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/robot_arm_6dof/) |
| [Forward Kinematics (FK)](docs/samples/forward_kinematics.md) | [<img src="assets/screenshot/forward_kinematics.jpg" width="240" alt="Forward Kinematics (FK)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/forward_kinematics/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/forward_kinematics/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/forward_kinematics/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/forward_kinematics/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/forward_kinematics/) |
| [Inverse Kinematics (IK)](docs/samples/inverse_kinematics.md) | [<img src="assets/screenshot/inverse_kinematics.jpg" width="240" alt="Inverse Kinematics (IK)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/inverse_kinematics/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/inverse_kinematics/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/inverse_kinematics/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/inverse_kinematics/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/inverse_kinematics/) |
| [Joint Motor Control](docs/samples/joint_motor_control.md) | [<img src="assets/screenshot/joint_motor_control.jpg" width="240" alt="Joint Motor Control">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/joint_motor_control/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/joint_motor_control/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/joint_motor_control/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/joint_motor_control/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/joint_motor_control/) |
| [Payload and Torque](docs/samples/payload_and_torque.md) | [<img src="assets/screenshot/payload_and_torque.jpg" width="240" alt="Payload and Torque">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/payload_and_torque/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/payload_and_torque/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/payload_and_torque/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/payload_and_torque/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/payload_and_torque/) |
| [Parallel Gripper](docs/samples/parallel_gripper.md) | [<img src="assets/screenshot/parallel_gripper.jpg" width="240" alt="Parallel Gripper">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/parallel_gripper/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/parallel_gripper/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/parallel_gripper/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/parallel_gripper/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/parallel_gripper/) |
| [Pick and Place](docs/samples/pick_and_place.md) | [<img src="assets/screenshot/pick_and_place.jpg" width="240" alt="Pick and Place">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/pick_and_place/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/pick_and_place/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/pick_and_place/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/pick_and_place/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/pick_and_place/) |
| [Vacuum Gripper](docs/samples/vacuum_gripper.md) | [<img src="assets/screenshot/vacuum_gripper.jpg" width="240" alt="Vacuum Gripper">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/vacuum_gripper/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/vacuum_gripper/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/vacuum_gripper/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/vacuum_gripper/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/vacuum_gripper/) |
| [Tower of Hanoi](docs/samples/tower_of_hanoi.md) | [<img src="assets/screenshot/tower_of_hanoi.jpg" width="240" alt="Tower of Hanoi">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/tower_of_hanoi/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/tower_of_hanoi/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/tower_of_hanoi/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/tower_of_hanoi/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/tower_of_hanoi/) |
| [Cube Solver Hand](docs/samples/cube_solver_hand.md) | [<img src="assets/screenshot/cube_solver_hand.jpg" width="240" alt="Cube Solver Hand">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/cube_solver_hand/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/cube_solver_hand/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/cube_solver_hand/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/cube_solver_hand/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/cube_solver_hand/) |
| [Delta Robot](docs/samples/delta_robot.md) | [<img src="assets/screenshot/delta_robot.jpg" width="240" alt="Delta Robot">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/delta_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/delta_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/delta_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/delta_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/delta_robot/) |
| [Mobile Robot](docs/samples/mobile_robot.md) | [<img src="assets/screenshot/mobile_robot.jpg" width="240" alt="Mobile Robot">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/mobile_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/mobile_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/mobile_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/mobile_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/mobile_robot/) |
| [Quadruped Robot](docs/samples/quadruped_robot.md) | [<img src="assets/screenshot/quadruped_robot.jpg" width="240" alt="Quadruped Robot">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/quadruped_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/quadruped_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/quadruped_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/quadruped_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/quadruped_robot/) |
| [Humanoid Robot](docs/samples/humanoid_robot.md) | [<img src="assets/screenshot/humanoid_robot.jpg" width="240" alt="Humanoid Robot">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/humanoid_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/humanoid_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/humanoid_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/humanoid_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/humanoid_robot/) |
| [URDF Loader](docs/samples/urdf_loader.md) | [<img src="assets/screenshot/urdf_loader.jpg" width="240" alt="URDF Loader">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/urdf_loader/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/urdf_loader/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/urdf_loader/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/urdf_loader/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/urdf_loader/) |
| [Conveyor Belt](docs/samples/conveyor_belt.md) | [<img src="assets/screenshot/conveyor_belt.jpg" width="240" alt="Conveyor Belt">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/conveyor_belt/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/conveyor_belt/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/conveyor_belt/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/conveyor_belt/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/conveyor_belt/) |
| [Fruit Sorting Robot](docs/samples/fruit_sorting_robot.md) | [<img src="assets/screenshot/fruit_sorting_robot.jpg" width="240" alt="Fruit Sorting Robot">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/fruit_sorting_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/fruit_sorting_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/fruit_sorting_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/fruit_sorting_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/fruit_sorting_robot/) |
| [SCARA Robot](docs/samples/scara_robot.md) | [<img src="assets/screenshot/scara_robot.jpg" width="240" alt="SCARA Robot">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/scara_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/scara_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/scara_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/scara_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/scara_robot/) |
| [Cartesian Robot](docs/samples/cartesian_robot.md) | [<img src="assets/screenshot/cartesian_robot.jpg" width="240" alt="Cartesian Robot">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/cartesian_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/cartesian_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/cartesian_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/cartesian_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/cartesian_robot/) |
| [Stewart Platform](docs/samples/stewart_platform.md) | [<img src="assets/screenshot/stewart_platform.jpg" width="240" alt="Stewart Platform">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/stewart_platform/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/stewart_platform/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/stewart_platform/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/stewart_platform/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/stewart_platform/) |
| [LiDAR Sensor](docs/samples/lidar_sensor.md) | [<img src="assets/screenshot/lidar_sensor.jpg" width="240" alt="LiDAR Sensor">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/lidar_sensor/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/lidar_sensor/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/lidar_sensor/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/lidar_sensor/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/lidar_sensor/) |
| [Dual Arm Robot](docs/samples/dual_arm_robot.md) | [<img src="assets/screenshot/dual_arm_robot.jpg" width="240" alt="Dual Arm Robot">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/dual_arm_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/dual_arm_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/dual_arm_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/dual_arm_robot/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/dual_arm_robot/) |
| [RRT Motion Planning](docs/samples/rrt_motion_planning.md) | [<img src="assets/screenshot/rrt_motion_planning.jpg" width="240" alt="RRT Motion Planning">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/rrt_motion_planning/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/rrt_motion_planning/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/rrt_motion_planning/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/rrt_motion_planning/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/rrt_motion_planning/) |
| [Impedance Control](docs/samples/impedance_control.md) | [<img src="assets/screenshot/impedance_control.jpg" width="240" alt="Impedance Control">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/impedance_control/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/impedance_control/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/impedance_control/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/impedance_control/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/impedance_control/) |
| [Peg-in-Hole](docs/samples/peg_in_hole.md) | [<img src="assets/screenshot/peg_in_hole.jpg" width="240" alt="Peg-in-Hole">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/peg_in_hole/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/peg_in_hole/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/peg_in_hole/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/peg_in_hole/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/peg_in_hole/) |
| [Dexterous Hand](docs/samples/dexterous_hand.md) | [<img src="assets/screenshot/dexterous_hand.jpg" width="240" alt="Dexterous Hand">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/dexterous_hand/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/dexterous_hand/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/dexterous_hand/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/dexterous_hand/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/dexterous_hand/) |
| [Collision Detection](docs/samples/collision_detection.md) | [<img src="assets/screenshot/collision_detection.jpg" width="240" alt="Collision Detection">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/collision_detection/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/collision_detection/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/collision_detection/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/collision_detection/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/collision_detection/) |
| [Cart Pole](docs/samples/cart_pole.md) | [<img src="assets/screenshot/cart_pole.jpg" width="240" alt="Cart Pole">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/cart_pole/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/cart_pole/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/cart_pole/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/cart_pole/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/cart_pole/) |
| [glTF Physics Robot Arm](docs/samples/gltf_physics_robot_arm.md) | [<img src="assets/screenshot/gltf_physics_robot_arm.jpg" width="240" alt="glTF Physics Robot Arm">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/gltf_physics_robot_arm/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/gltf_physics_robot_arm/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/gltf_physics_robot_arm/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/gltf_physics_robot_arm/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/gltf_physics_robot_arm/) |
| [Robot Lab](docs/samples/robot_lab.md) | [<img src="assets/screenshot/robot_lab.jpg" width="240" alt="Robot Lab">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_lab/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_lab/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/robot_lab/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/robot_lab/) | [Link](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/robot_lab/) |

The name of a sample leads to its page, with what it does, how it is built, what was measured and how to test it.

## Samples

- **[Robot Arm (3 DOF)](docs/samples/robot_arm.md)**: A three-joint arm of rigid bodies: base yaw, shoulder and elbow, each a constraint with a torque-limited motor. Its page describes the controls and the physics model that the other samples share.
- **[Robot Arm (6 DOF)](docs/samples/robot_arm_6dof.md)**: The 3 DOF chain with wrist yaw, pitch and roll.
- **[Forward Kinematics (FK)](docs/samples/forward_kinematics.md)**: The ideal tool pose worked out from the six measured joint angles, beside the tool of the simulated arm.
- **[Inverse Kinematics (IK)](docs/samples/inverse_kinematics.md)**: Joint angles for a target position and orientation of the tool, from a numerical 6x6 Jacobian and damped least squares.
- **[Joint Motor Control](docs/samples/joint_motor_control.md)**: Four identical test stands follow one reference angle and differ only in how they command their motor: velocity, position, position with feed-forward, and the built-in position motor.
- **[Payload and Torque](docs/samples/payload_and_torque.md)**: The IK arm with a payload of 0 to 10 kg on its tool flange. Each joint shows the torque that the arm and the payload ask for against the limit of its motor.
- **[Parallel Gripper](docs/samples/parallel_gripper.md)**: A hand with two fingers on the IK arm. Each finger is driven by a linear motor, and the object is held by friction.
- **[Pick and Place](docs/samples/pick_and_place.md)**: The IK arm, the parallel gripper and the classification of contacts in a task state machine: close, lift, transfer, descend, release and retreat.
- **[Vacuum Gripper](docs/samples/vacuum_gripper.md)**: The Pick and Place task with a suction cup and bellows in place of the fingers.
- **[Tower of Hanoi](docs/samples/tower_of_hanoi.md)**: The arm solves the Tower of Hanoi: it grips a disk by friction, lifts it off its peg and threads it onto another peg.
- **[Cube Solver Hand](docs/samples/cube_solver_hand.md)**: A robot hand with four fingers solves a 3x3x3 cube puzzle that lies in its palm, in about 20 face turns.
- **[Delta Robot](docs/samples/delta_robot.md)**: A closed-chain parallel manipulator: three shoulder motors, three upper arms and six lower rods position a moving platform.
- **[Mobile Robot](docs/samples/mobile_robot.md)**: A differential-drive chassis whose pose comes from the contact of its wheels with the ground.
- **[Quadruped Robot](docs/samples/quadruped_robot.md)**: Four legs of two links with hip and knee motors. Foot IK turns stance and swing targets into joint commands, and the robot balances without a guide. With Havok, PhysX and Ammo.js the robot catches itself with a few steps after a push; with Havok the hips also move sideways.
- **[Humanoid Robot](docs/samples/humanoid_robot.md)**: Two articulated legs carry a torso along a flat floor in six steps, without a guide or on a planar guide for comparison. Pushed on the way, it steps to where it can catch itself.
- **[URDF Loader](docs/samples/urdf_loader.md)**: A robot description in URDF text becomes a robot in the physics engine: links become rigid bodies, and joints become constraints with motors.
- **[Conveyor Belt](docs/samples/conveyor_belt.md)**: A slow infeed belt hands boxes to a faster main belt, with a photo-eye, a station and a chute. The boxes move only through contact friction.
- **[Fruit Sorting Robot](docs/samples/fruit_sorting_robot.md)**: Fruit travel on a belt past a camera and under a delta robot, which picks each good fruit while it moves and puts it into the bin of its kind.
- **[SCARA Robot](docs/samples/scara_robot.md)**: A SCARA arm takes parts from a feeder with a suction cup and puts them on a pallet.
- **[Cartesian Robot](docs/samples/cartesian_robot.md)**: A gantry with three linear axes runs a program in G-code and draws its path on a plate.
- **[Stewart Platform](docs/samples/stewart_platform.md)**: A plate on six legs that change their length moves in all six freedoms, and leads a ball that rolls on it.
- **[LiDAR Sensor](docs/samples/lidar_sensor.md)**: A mobile robot with a turning LiDAR draws a map of a hall while it drives, and finds its way around obstacles from that map alone. With scan matching it corrects its own pose, also where the wheels slip.
- **[Dual Arm Robot](docs/samples/dual_arm_robot.md)**: Two arms hand a baton from one to the other in the air, and carry a bar together. With Havok, PhysX and Ammo.js they also feel forces in their wrists and give way to them.
- **[RRT Motion Planning](docs/samples/rrt_motion_planning.md)**: The arm brings its hand past a wall, through a window and into a shelf, along a path that RRT-Connect finds in the space of its joint angles.
- **[Impedance Control](docs/samples/impedance_control.md)**: The arm is driven by joint torques that make its tool behave like a mass on a spring and a damper: it gives way to a push, and it presses on a plate with the force that the spring sets.
- **[Peg-in-Hole](docs/samples/peg_in_hole.md)**: The arm puts a peg into a hole that leaves 0.5 mm of room, although it is never exactly over it: a chamfer, a virtual spring, a search by touch and a soft wrist get the peg in.
- **[Dexterous Hand](docs/samples/dexterous_hand.md)**: A hand with five fingers and 22 joints holds a can, a cube and a ball by friction alone, and rolls a roller between its fingertips once around, grasp by grasp. It knows its joint angles, and nothing else.
- **[Collision Detection](docs/samples/collision_detection.md)**: The arm feels a collision without a force sensor: a momentum observer compares the torques that the arm gets with those that its motion needs, and the difference says that something touches it, on which link, and how hard. On a collision the arm goes on, stops, gives way or backs off.
- **[Cart Pole](docs/samples/cart_pole.md)**: A cart keeps a pole upright on a hinge by pushing itself to and fro: an LQR works out the force from the equations of motion, and an energy controller swings the pole up from hanging down. A push that is too big, or a controller that sees the pole too late, and the pole falls.
- **[glTF Physics Robot Arm](docs/samples/gltf_physics_robot_arm.md)**: An arm, a block, a tray and bouncing balls come from one glTF file with the physics extensions KHR_physics_rigid_bodies and KHR_implicit_shapes: the page reads its bodies, shapes, joints, drives, materials, filters and trigger and builds them in the physics engine, then measures each against the numbers of the file.
- **[Robot Lab](docs/samples/robot_lab.md)**: A Solo12 quadruped and a UR5 arm, both read from URDF files with STL meshes. Solo12 trots on its twelve joint motors; the UR5 stacks a pyramid of cubes with a suction cup, and Solo12 runs through it.

## What the samples share

- **Real physics.** The robots are rigid bodies and constraints of the physics engine, and its motors and
  forces move them, not an animation. Where a sample models something in a simpler way, its page says so.
- **Units.** m, kg and s, with a gravity of 9.81 m/s^2. Most samples step physics at a fixed 240 Hz.
- **Controls.** Auto Demo, sliders, Show Physics Shapes and Reset; most samples have Pause and Step too.
  Drag to orbit, scroll or pinch to zoom.
- **Renderer.** The Babylon.js, PlayCanvas and Rhodonite samples prefer WebGPU and fall back to WebGL.
  `?renderer=webgl` forces WebGL and `?renderer=webgpu` asks for WebGPU.
- **Tests.** Every sample has a regression test that runs in the browser console, and its page lists the results.

The page of the [Robot Arm (3 DOF)](docs/samples/robot_arm.md) has the controls and the physics model in full.
These are educational rigid-body simulations, not calibrated industrial robots or controllers for real hardware.

## Documentation

| Page | What it has |
|:--|:--|
| [docs/samples/](docs/samples/) | One page for each sample: what it does, how it is built, what was measured, and how to test it |
| [docs/engines/threejs-physx.md](docs/engines/threejs-physx.md) | What differs in the three.js + PhysX samples, and their validation |
| [docs/engines/playcanvas-ammojs.md](docs/engines/playcanvas-ammojs.md) | What differs in the PlayCanvas + Ammo.js samples, and their validation |
| [docs/engines/rhodonite-rapier.md](docs/engines/rhodonite-rapier.md) | What differs in the Rhodonite + Rapier samples, and their validation |
| [docs/development.md](docs/development.md) | The structure of the repository, local use, pinned dependencies, GitHub Pages and the tests |

## Kinematics-only example

- [Revo2 Index Finger](docs/samples/revo2_mimic.md): Explore a URDF mimic joint with an adjustable multiplier, local angle arcs and an optional schematic hand.

## Local use

No build step or package installation is required. Serve the repository with any static HTTP server and open a sample:

```text
python -m http.server 8000
http://localhost:8000/examples/babylonjs/havok/robot_arm/
```

Opening the HTML via `file:` is not supported, and an internet connection is needed for the JavaScript and
WASM from the CDN. See [docs/development.md](docs/development.md).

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
- [x] glTF Physics Robot Arm - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Conveyor Belt - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Fruit Sorting Robot - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] SCARA Robot - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Cartesian Robot - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Stewart Platform - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] LiDAR Sensor - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Dual Arm Robot - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] RRT Motion Planning - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Impedance Control - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Peg-in-Hole - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Dexterous Hand - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Collision Detection - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Cart Pole - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [x] Robot Lab - Babylon.js + Havok, three.js + PhysX, PlayCanvas + Ammo.js, Rhodonite + Rapier
- [ ] Robot Control API
- [ ] Physical AI

## Related Projects

- [webgl-physics-examples](https://github.com/cx20/webgl-physics-examples)

## License

[MIT](LICENSE). External libraries retain their respective licenses.
