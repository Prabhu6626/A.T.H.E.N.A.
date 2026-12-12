# ROS interface contract

All names are global in the single-robot lab launch. Distances are metres, angles radians and message timestamps use simulated time. Inputs arrive through the command service, mission action, velocity hints or stamped navigation goals.

| Interface | ROS type | Producer → consumer |
|---|---|---|
| `/athena/command` | `athena_interfaces/srv/Command` | Console, keyboard or CLI → supervisor. Returns admission and detail |
| `/athena/mission` | `athena_interfaces/action/Mission` | Task client → supervisor. Goal task, feedback stage/progress, result completed/detail |
| `/athena/cmd_vel` | `geometry_msgs/msg/Twist` | Keyboard or external driver → timed velocity request |
| `/athena/goal` | `geometry_msgs/msg/PoseStamped` | RViz goal arrow or external planner → supervisor, goal in odom or a TF-resolvable map frame |
| `/athena/status` | `std_msgs/msg/String` | Supervisor → console, JSON posture, fault, task, stage, completion fraction, destination, latch, tilt, contact and approximate margin |
| `/athena/path` | `nav_msgs/msg/Path` | Navigator → RViz, odom-frame grid path |
| `/athena/com`, `/athena/target` | `geometry_msgs/msg/PointStamped` | Supervisor → RViz, mass centre in pelvis and requested wrist target in pelvis or odom |
| `/athena/support_polygon` | `geometry_msgs/msg/PolygonStamped` | Supervisor → RViz, support hull in pelvis coordinates |
| `/athena/carrier`, `/athena/guide`, `/athena/worktop` | `geometry_msgs/msg/PointStamped` | Detector → supervisor and RViz, stamped optical-frame observations |
| `/joint_states` | `sensor_msgs/msg/JointState` | Joint state broadcaster → supervisor, TF, planning and operator displays |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | Odometry, RSP and optional mapper → TF listeners |
| `/robot_description` | `std_msgs/msg/String` | Robot State Publisher → spawner, RViz and control integration |
| `/vision/image`, `/vision/depth_image` | `sensor_msgs/msg/Image` | RGB-D sensor → bridge → detector and displays |
| `/vision/camera_info` | `sensor_msgs/msg/CameraInfo` | RGB-D calibration → detector |
| `/imu` / `/scan` | `sensor_msgs/msg/Imu` / `sensor_msgs/msg/LaserScan` | Pelvis sensors → balance / navigation and SLAM |
| `/contacts/{left,right}_{sole,palm}` | `ros_gz_interfaces/msg/Contacts` | Collision contacts → ROS. Soles gate locomotion. Palm collision data also feeds the Gazebo plugin internally |
| `/odom` | `nav_msgs/msg/Odometry` | Pelvis odometry node → supervisor and operator |
| `/sim/reference/pelvis`, `/sim/reference/carrier` | `nav_msgs/msg/Odometry` | Independent Gazebo measurements in `sim_world` → commissioning. The default odometry mode also uses the pelvis reference |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo → ROS time source |
| `/latch/request` / `/latch/engaged` | `std_msgs/msg/Bool` | Supervisor → discrete physics request / physics → retained joint and bounded relative motion |
| `/latch/carrier_contact` | `std_msgs/msg/Bool` | Gazebo → supervisor, designated carrier touching the right palm |
| `/latch/wrist_to_carrier`, `/latch/carrier_pose` | `geometry_msgs/msg/PoseStamped` | Retention plugin → supervisor while engaged. Frames are `right_wrist_pitch_link` and `sim_world` respectively. Raw world height verifies lift |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Optional mapper → RViz |
| `/move_action` | `moveit_msgs/action/MoveGroup` | Supervisor → MoveIt planning |
| `/display_planned_path` | `moveit_msgs/msg/DisplayTrajectory` | MoveIt → RViz, arm-plan preview |
| `/<group>_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | Supervisor → controller |
| `/<group>_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | Native JTC diagnostic action for controller clients |
| `/controller_manager/list_controllers` | `controller_manager_msgs/srv/ListControllers` | Operator or tests → controller manager |
| `/slam_toolbox/serialize_map` | `slam_toolbox/srv/SerializePoseGraph` | Operator → optional mapper |

The six controller groups are `head`, `legs`, `left_arm`, `right_arm`, `left_hand` and `right_hand`. Each expects its full command group in a trajectory. The normal operator entry points perform arbitration, support checks and cancellation. Direct controller and latch topics are commissioning interfaces that bypass this arbitration.

The odometry node is the single ROS authority for `odom → pelvis`. The separate `sim_world` frame labels simulator measurements. Foot odometry can drift relative to it. RSP publishes the torso, neck, optical, scan, arm, hand, leg and tool frames. When enabled, SLAM adds `map → odom`. The `camera_optical` frame uses forward Z, right X and down Y. The monitor uses reliable command/status endpoints and sensor-compatible best-effort subscriptions for high-rate state.
