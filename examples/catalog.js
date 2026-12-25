// The samples of the overview page (index.html). To add a sample, add a line
// here; its folder, its picture and its page in docs/samples/ use the same id.
export const STACKS = [
    { path: 'babylonjs/havok', renderer: 'Babylon.js', physics: 'Havok' },
    { path: 'threejs/physx', renderer: 'three.js', physics: 'PhysX' },
    { path: 'playcanvas/ammojs', renderer: 'PlayCanvas', physics: 'Ammo.js' },
    { path: 'rhodonite/rapier', renderer: 'Rhodonite', physics: 'Rapier' }
];

export const CATEGORIES = [
    { name: 'Arms and joints', samples: [
        ['robot_arm', 'Robot Arm (3 DOF)', 'Three joints with torque-limited motors: the place to start.'],
        ['robot_arm_6dof', 'Robot Arm (6 DOF)', 'The same arm with a wrist that yaws, pitches and rolls.'],
        ['forward_kinematics', 'Forward Kinematics (FK)', 'From six joint angles to the pose of the tool.'],
        ['inverse_kinematics', 'Inverse Kinematics (IK)', 'From a target for the tool back to the joint angles.'],
        ['joint_motor_control', 'Joint Motor Control', 'Four ways to command a motor, side by side.'],
        ['payload_and_torque', 'Payload and Torque', 'What a load of up to 10 kg asks of each joint.']
    ] },
    { name: 'Grippers and hands', samples: [
        ['parallel_gripper', 'Parallel Gripper', 'Two fingers hold an object by friction alone.'],
        ['pick_and_place', 'Pick and Place', 'Grip a block, carry it over and set it down.'],
        ['vacuum_gripper', 'Vacuum Gripper', 'The same task with a suction cup.'],
        ['tower_of_hanoi', 'Tower of Hanoi', 'The arm solves the puzzle, disk by disk.'],
        ['cube_solver_hand', 'Cube Solver Hand', 'Four fingers solve a 3x3x3 cube in the palm.'],
        ['dexterous_hand', 'Dexterous Hand', 'Five fingers and 22 joints hold and roll objects.'],
        ['dual_arm_robot', 'Dual Arm Robot', 'Two arms pass a baton and carry a bar together.']
    ] },
    { name: 'Force, contact and planning', samples: [
        ['impedance_control', 'Impedance Control', 'A tool that gives way like a spring and a damper.'],
        ['peg_in_hole', 'Peg-in-Hole', 'A peg finds a hole with 0.5 mm of room by touch.'],
        ['collision_detection', 'Collision Detection', 'The arm feels a collision without a force sensor.'],
        ['rrt_motion_planning', 'RRT Motion Planning', 'A path past a wall, through a window, into a shelf.']
    ] },
    { name: 'Factory machines', samples: [
        ['scara_robot', 'SCARA Robot', 'Takes parts from a feeder and fills a pallet.'],
        ['cartesian_robot', 'Cartesian Robot', 'A gantry draws what a G-code program says.'],
        ['delta_robot', 'Delta Robot', 'Three motors move one platform in parallel.'],
        ['stewart_platform', 'Stewart Platform', 'Six legs tilt a plate and lead a rolling ball.'],
        ['conveyor_belt', 'Conveyor Belt', 'Boxes ride two belts past a photo-eye.'],
        ['fruit_sorting_robot', 'Fruit Sorting Robot', 'A delta robot picks good fruit off a moving belt.']
    ] },
    { name: 'Moving and balancing', samples: [
        ['mobile_robot', 'Mobile Robot', 'Two driven wheels, and the drift of their odometry.'],
        ['lidar_sensor', 'LiDAR Sensor', 'A robot maps a hall and finds its way around it.'],
        ['quadruped_robot', 'Quadruped Robot', 'Four legs crawl, trot and keep their balance.'],
        ['humanoid_robot', 'Humanoid Robot', 'Two legs walk, and step to catch a push.'],
        ['cart_pole', 'Cart Pole', 'A cart swings a pole up and keeps it upright.']
    ] },
    { name: 'Robots from files', samples: [
        ['urdf_loader', 'URDF Loader', 'A robot description in text becomes a robot.'],
        ['gltf_physics_robot_arm', 'glTF Physics Robot Arm', 'Bodies, joints and drives from one glTF file.'],
        ['robot_lab', 'Robot Lab', 'A Solo12 trots while a UR5 stacks cubes.']
    ] }
];
