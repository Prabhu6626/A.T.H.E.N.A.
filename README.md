# A.T.H.E.N.A.

**Autonomous Technological Humanoid for Exploration, Navigation and Assistance**

*Intelligent Movement. Dexterous Interaction. Autonomous Assistance.*

ATHENA is a ROS 2 Jazzy research simulation of a free-standing humanoid laboratory assistant. Its benchmark task is to collect a measured sample carrier from a metrology bench, walk it to an assembly station and verify its placement. Each stage has a physical or sensor-based completion condition. A missed contact, failed plan or expired observation can stop the task.

![Static CAD illustration of ATHENA with chest and articulated hand details](docs/media/assembly.png)

*Static illustration from the repository's link geometry and meshes. Runtime commissioning on Ubuntu 24.04 remains pending.*

## Platform

| Property | Design |
|---|---|
| Anatomy | 1.704 m nominal extended height, 55.05 kg modeled mass, 62 links |
| Driven axes | 2 neck, 12 arm, 30 hand, 12 leg |
| End effectors | Two independent five-finger hands, one contact-gated right-palm carrier latch |
| Locomotion | Floating pelvis, frictional soles, stance-anchored foot targets, analytical leg IK, measured unloading and touchdown checks |
| Sensing | Registered RGB-D, waist lidar, pelvis IMU, joint feedback, sole and palm contacts |
| Planning | MoveIt 2 arm planning, inflated floor-plan A*, live scan obstacles, optional SLAM Toolbox mapping |
| Target | Ubuntu 24.04 LTS, ROS 2 Jazzy, Gazebo Harmonic, Python 3.12, C++17 |

## What is implemented

The repository contains the industrial body meshes, physics model, laboratory, sensor bridges, controllers, gait and balance logic, manipulation planner, carrier latch, perception, navigation, handlers for seven mission families, keyboard, dashboard and RViz configuration. Mission status and joint state can be observed independently of the operator UI.

**Runtime validation is pending** for the Noble build, standing and stepping under gravity, goal accuracy, arm tracking and end-to-end delivery. **Partial capabilities** include balance recovery, single-carrier grasping and marked-object perception. Navigation offers Gazebo reference odometry and an encoder/IMU/sole-contact estimator seeded at home. Dynamic whole-body control, global relocalization, general dexterous manipulation and voice input are **planned**. [Detailed capability matrix](docs/LIMITATIONS.md)

## Architecture

~~~mermaid
flowchart LR
  Operator[Keyboard / dashboard / ROS client] --> Supervisor[Task and motion supervisor]
  Gazebo[Gazebo rigid-body laboratory] --> Sensors[RGB-D / lidar / contacts / IMU / odometry]
  Sensors --> Perception[Marker and worktop detector]
  Perception --> Supervisor
  Sensors --> Supervisor
  Sensors --> Mapper[Optional SLAM Toolbox]
  Supervisor --> Route[Grid path and gait adapter]
  Route --> Gait[Footstep phase and leg IK]
  Supervisor --> MoveIt[MoveIt planning]
  MoveIt --> Supervisor
  Gait --> JTC[Joint trajectory controllers]
  Supervisor --> JTC
  JTC --> Gazebo
  Supervisor --> Latch[Contact-gated carrier joint]
  Latch --> Gazebo
~~~

| Package | Responsibility |
|---|---|
| `athena_description` | Xacro assembly, COLLADA assets, controller and joint inventory |
| `athena_simulation` | SDF laboratory, surveyed layout, ros_gz bridge and C++ physics plugin |
| `athena_interfaces` | Command service and cancelable mission action |
| `athena_moveit_config` | Planning groups, kinematics, OMPL and acceleration limits |
| `athena_runtime` | Gait, support geometry, odometry, perception, navigation, arm planning, missions and operator nodes |
| `athena_bringup` | Coordinated launch, mapping and RViz |
| `athena_tests` | Target-side description, controller, behavior and live acceptance tests |

## Engineering guides

- [Mechanical design](docs/ROBOT_DESIGN.md) · [Joint inventory](docs/KINEMATICS.md) · [Locomotion](docs/LOCOMOTION.md) · [Balance and fault handling](docs/BALANCE_CONTROL.md)
- [Arm manipulation](docs/ARM_MANIPULATION.md) · [Hand control](docs/HAND_CONTROL.md) · [Perception](docs/PERCEPTION.md)
- [Navigation](docs/NAVIGATION.md) · [Autonomous tasks](docs/AUTONOMOUS_TASKS.md) · [ROS interfaces](docs/ROS_INTERFACES.md)
- [Simulation and troubleshooting](docs/SIMULATION_GUIDE.md) · [Standalone command reference](docs/COMMAND_REFERENCE.md) · [Demo sequence](docs/DEMO_GUIDE.md)
- [Acceptance plan](docs/TESTING.md) · [Known limitations and research extensions](docs/LIMITATIONS.md) · [Changelog](CHANGELOG.md)

## Ubuntu setup and bring-up

These commands target a Bash shell on **Ubuntu 24.04 Noble**. Use a separate checkout of this repository, with `src/athena_description` visible from the current directory. On a fresh host, enable Ubuntu Universe and configure the official ROS 2 apt source for Noble using the Jazzy installation guide. [Jazzy Debian installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) · [ROS apt source package](https://github.com/ros-infrastructure/ros-apt-source)

On a fresh Noble host, the following prepares the package source. Use a UTF-8 locale. Skip this block when the official ROS 2 repository is already configured.

~~~bash
sudo apt update
sudo apt install curl software-properties-common
sudo add-apt-repository -y universe
athena_source_url=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest)
athena_source_tag=${athena_source_url##*/}
curl -fL "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${athena_source_tag}/ros2-apt-source_${athena_source_tag}.noble_all.deb" -o /tmp/athena-ros2-source.deb
sudo apt install /tmp/athena-ros2-source.deb
~~~

~~~bash
sudo apt update
sudo apt install ros-jazzy-desktop ros-dev-tools
source /opt/ros/jazzy/setup.bash
# First use of rosdep on this Ubuntu host only
sudo rosdep init
rosdep update
# From the repository root
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
~~~

Rosdep resolves the Gazebo vendor libraries, ros_gz, ros2_control, MoveIt, SLAM Toolbox and Python dependencies declared by the packages. The build generates the custom service and action, compiles the C++17 latch and installs the nodes and assets. In every additional terminal, source the Jazzy underlay and this checkout's `install/setup.bash`.

Choose one launch variant per simulation instance.

~~~bash
ros2 launch athena_bringup lab.launch.py
ros2 launch athena_bringup lab.launch.py rviz:=true dashboard:=true
ros2 launch athena_bringup lab.launch.py gui:=false
ros2 launch athena_bringup lab.launch.py slam:=true rviz:=true
ros2 launch athena_bringup lab.launch.py odometry:=feet slam:=true rviz:=true
~~~

The default opens the laboratory in Gazebo. The second variant adds the operator console and RViz. Server-only mode still requires working Ogre2 sensor rendering. The SLAM variant adds scan mapping. The last variant uses contact-aided leg odometry for navigation and mapping. Start it from the supplied home spawn. Initial double support seeds the estimator. Slip can accumulate into position error. For a running instance, use these tools in separate terminals.

~~~bash
ros2 run athena_runtime keyboard --ros-args -p use_sim_time:=true
ros2 run athena_runtime dashboard --ros-args -p use_sim_time:=true
rviz2 -d "$(ros2 pkg prefix --share athena_bringup)/config/lab.rviz" --ros-args -p use_sim_time:=true
ros2 control list_controllers
ros2 topic echo /athena/status
~~~

Wait for seven active controllers, `posture=standing`, fresh joint data and two supporting soles. RViz opens with the robot, lidar, RGB camera and pelvis IMU enabled. Use the goal arrow to send a navigation target. Enable Depth, Frames, SLAM or Planned arm trajectory in Displays when needed. The dashboard shows measured joints, attachment state and mission progress. [Gazebo and RViz setup](docs/SIMULATION_GUIDE.md#gazebo-and-rviz-on-ubuntu)

## Operator commands

Define the following Bash helper once per terminal. It calls the supervisor service using a single command string. A successful response reports acceptance. Follow `/athena/status` for physical progress, completion or a fault. Use one command at a time. A new operation can be rejected while a previous one is active.

~~~bash
athena() { ros2 service call /athena/command athena_interfaces/srv/Command "{text: '$*'}"; }
athena stand
~~~

| Copyable command | When to use it and expected response |
|---|---|
| `athena stand` or `athena stop` | Cancel active work, hold the upper body and finish the closing step. A fall requires recovery outside this command. |
| `athena speed 0.030` | Set the speed for subsequent forward/back commands, between 0.008 and 0.045 m/s. |
| `athena walk` / `athena back` | Start a 3.2 s forward or backward request, followed by double support. |
| `athena left` / `athena right` | Request a 3.2 s turning sequence on level ground. |
| `athena stride 0.025 0.035 6` | Request linear speed, yaw rate and duration. Limits are ±0.045 m/s, ±0.095 rad/s and 0.2–60 s. |
| `athena head -0.4 0.8` | While standing, turn right and look down. Arguments are yaw and pitch in radians. |
| `athena joint neck_pitch 0.15` | Move one neck or finger joint to an absolute angle using the other measured positions. |
| `athena joint left_elbow_pitch -0.7` | Plan a single arm joint change in the complete arm configuration. Requires MoveIt. |
| `athena arm left ready` / `athena arm right home` / `athena arm both home` | Select left, right or both arms and a named `ready` or `home` posture. Requires MoveIt and standing support. |
| `athena reach right .28 -.20 .28` | Request a wrist position in pelvis coordinates with a fixed side-grasp orientation. Substitute `left` for the other wrist. An unreachable or colliding plan aborts. |
| `athena hand left open` / `athena hand right fist` | Command all 15 joints on the selected hand. Styles are `open`, `fist`, `power`, `pinch`, `precision` and `release`. |
| `athena hand right pinch` / `athena hand left precision` | Exercise thumb/index opposition and a three-finger posture. |
| `athena grasp right` | From physical palm-to-carrier contact, close the thumb and fingers and request retention. Missing contact aborts the grasp. Loaded walking requires a verified lift. |
| `athena hand right release` | Detach the carrier and open the hand. Position it at a supported destination first. |
| `athena go pickup` | Walk to a named station. Choose `home`, `pickup`, `delivery`, `corridor` or `storage`. |
| `athena pick` / `athena place` | Pick and hold the carrier, or place a held carrier at the nearest designated bench. Start `place` within wrist reach. |
| `athena pickup` | Pick, lift and reposition the carrier on the first bench. |
| `athena deliver` / `athena assist` | Transfer the carrier to the assembly bench. Assistance also returns home. Start with the carrier at pickup. |
| `athena patrol` / `athena home` | Visit the stations and return to the patrol origin, or navigate straight to home. |
| `athena follow` | Track the visible magenta guide, stop advancing on loss and resume on reacquisition. Use `athena stop` to finish. |
| `athena estop` | Cancel work, request a measured-position hold and latch the supervisor. |
| `athena reset` | Clear a latch when upright with fresh sensors and both soles supporting the body. |
| `athena shutdown` | Cancel, close the current step and latch in double support. Use Ctrl-C in the launch terminal to terminate the processes. |

The dispatcher also accepts `stand up`, `walk forward`, `turn left`, `turn right`, `move your left arm`, `open your right hand`, `pick up the object`, `place the object on the table`, `go to the workstation`, `return to home`, `grasp`, `release` and `safe shutdown`. It accepts uppercase and trailing periods. Voice recognition is planned.

## Keyboard

The keyboard node uses an interactive terminal. Hold or repeat a walking key to renew its 400 ms velocity lease. A missing renewal requests a closing step.

| Keys | Operation |
|---|---|
| W / S | Forward / backward |
| A or Q / D or E | Turn left / right |
| + / − (ASCII minus) | Change keyboard speed by 0.005 m/s |
| X / T | Stop / stand |
| Space / U / Z | Emergency hold / upright reset / shutdown hold |
| Arrows | Left/right yaw and up/down pitch |
| Page Up / Page Down | Pitch up / down |
| 1 / 2 | Select left / right arm |
| [ / ] | Previous / next arm joint |
| , / . | Jog selected arm joint by −0.10 / +0.10 rad through MoveIt |
| R / B | Selected arm ready / both arms home |
| O / P | Left hand open / fist |
| K / L / G | Release and open right / right fist / contact grasp |
| H / Ctrl-C | Return home / exit keyboard |

## Programmatic operation

Stream a velocity hint for a bounded interval during standing or walking. Stop the publisher with Ctrl-C. The watchdog removes expired requests. A mission owns its velocity commands while active.

~~~bash
ros2 topic pub -r 8 /athena/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.025}, angular: {z: 0.0}}"
~~~

Send a destination in `odom` using a normalized orientation. With `slam:=true` and an available map transform, `frame_id: map` selects map coordinates. The supervisor converts the goal at admission and replans around scan hits. On arrival the gait finishes the heading and returns to double support.

~~~bash
ros2 topic pub --once /athena/goal geometry_msgs/msg/PoseStamped "{header: {frame_id: odom}, pose: {position: {x: 0.0, y: 2.2}, orientation: {w: 1.0}}}"
~~~

Use the action when a caller needs feedback, cancellation and an explicit result. The same task names work through the service. An action client can cancel its goal. The stop service interrupts an active mission from another terminal.

~~~bash
ros2 action send_goal /athena/mission athena_interfaces/action/Mission "{task: deliver}" --feedback
ros2 action send_goal /athena/mission athena_interfaces/action/Mission "{task: patrol}" --feedback
ros2 action send_goal /athena/mission athena_interfaces/action/Mission "{task: home}" --feedback
athena stop
~~~

With `slam:=true`, move through the lab and inspect the occupancy grid. Save the serialized scan graph under a writable Ubuntu path. Serialization requires the running mapper and at least one processed scan.

~~~bash
ros2 topic info /map
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '/tmp/athena_lab'}"
~~~

## Inspection and acceptance

~~~bash
ros2 topic list -t
ros2 service list -t
ros2 action list -t
ros2 topic echo --once /joint_states
ros2 topic echo --once /contacts/left_sole
ros2 topic echo --once /imu
ros2 run tf2_ros tf2_echo odom right_grasp
ros2 topic echo --once /latch/engaged
ros2 topic echo --once /latch/carrier_contact
ros2 topic echo --once /latch/wrist_to_carrier
ros2 topic echo --once /athena/support_polygon
ros2 topic echo --once /sim/reference/carrier
ros2 topic echo --once /sim/reference/pelvis
colcon test --packages-select athena_tests --event-handlers console_direct+
colcon test-result --verbose
~~~

The three graph commands inventory message types. Joint and contact echoes check feedback. The TF query checks the moving root-to-tool chain. The latch and contact topics distinguish retained geometry from palm contact. The wrist-relative pose publishes only while retained, so its echo waits for a grasp. RViz shows the support hull. Compare the two independent Gazebo reference topics to the robot's odometry and the visually reported placement. Default package tests exercise description, gait, support, payload transforms, odometry and navigation contracts on Ubuntu. Opt-in live commissioning requires a fresh lab in a separate terminal.

~~~bash
# In a fresh running lab, check 60 s of standing, motion, stopping and carrier delivery.
ATHENA_LIVE=1 colcon test --packages-select athena_tests --event-handlers console_direct+
colcon test-result --verbose
~~~

## Demonstration sequence

Start with two-foot standing, head motion and hand postures. Exercise a bounded unloaded stride and confirm the direction using odometry. Test stop and upright reset before the first carrier trial. On a fresh world, send the `deliver` action and follow the stages from observed carrier to visually verified placement. Each trial has explicit evidence requirements in the acceptance plan.

## Troubleshooting and graph expectations

- **Waiting for standing.** Check `/clock`, `/imu`, `/odom`, `/joint_states` and the two sole contact streams. A stalled simulator clock or missing touch signal prevents arming.
- **No arm motion.** Inspect `/move_action` and `/athena/status`. A standing-support interlock, collision, unsolved IK target or planning timeout can abort the stage.
- **Carrier remains on the bench.** Check `/athena/carrier`, `/athena/worktop`, `/latch/carrier_contact` and `/latch/engaged`. Transport requires a carrier rise of at least 75 mm sustained for 150 ms. The simulation acceptance run independently measures the final resting position.
- **Goal accepted but robot waits.** Inspect `/scan`, `/athena/path` and odometry. An inflated obstacle can occupy the goal or eliminate the route.
- **Runtime graph.** Expect `/athena/command`, `/athena/mission`, six controller trajectory action servers and MoveIt's planning action. Mapping adds `/map` and the SLAM services. The interface contract lists topic types, frames and owners. [ROS interface inventory](docs/ROS_INTERFACES.md)

Follow the failure-specific checks before retrying a mission. [Simulation guide](docs/SIMULATION_GUIDE.md)
