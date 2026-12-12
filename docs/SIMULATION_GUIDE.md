# Laboratory simulation

The world is a 10 × 9 m lab with metrology and assembly benches, a computer desk, operator chair, storage shelving, tool vaults, a charger enclosure and an open passage into the storage bay. Bench tops stand 1.01 m above the floor. The home spawn is at (−0.72, 0, 0.860) with yaw zero. The carrier begins at (0.355, −0.21, 1.061). The guide is a distinct movable column. A second movable service case sits by the tool vaults. Fixtures include a parked sliding door, a six-module instrument rack and benchtop instruments.

The world specifies gravity at 9.81 m/s² and a 1 ms nominal physics step. The position interfaces seed a bent-knee stance matching the nominal 778 mm hip-to-ankle distance. The robot is free to fall from startup. The description and simulation package manifests export the installed mesh and plugin paths to the Gazebo launcher. Launch expands the Xacro description and Robot State Publisher provides it to the spawner. After entity creation, graphical launch asks the Gazebo GUI to frame the home pose from the aisle. Controller startup proceeds independently of the camera.

## Gazebo and RViz on Ubuntu

From an updated checkout on Ubuntu 24.04, run these commands in a fresh terminal. Close a previous lab launch before starting the new one. Opening the world SDF directly loads the laboratory fixtures. The launch file also spawns ATHENA and starts the ROS nodes.

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
ros2 launch athena_bringup lab.launch.py rviz:=true slam:=true dashboard:=true
```

Gazebo should show the body panels, hands and feet. If the opening view misses the robot, select **athena** in the Entity Tree and choose **Move To** from its context menu. In RViz, **ATHENA** should show an articulated model and the RGB panel should show the head camera. The orbit view follows the pelvis. Use **2D Goal Pose** (the goal arrow) on open floor and drag to set the final heading. The supervisor receives the goal on `/athena/goal`.

In **Displays**, enable **Depth** for the depth image, **Frames** for the TF tree, and **SLAM** for the map after the mapper has received scans. Enable **Planned arm trajectory** before requesting an arm posture from the dashboard to see the MoveIt plan alongside the measured robot. Detection points appear when the corresponding object or worktop is visible.

If either view is empty, inspect the same running instance from another sourced terminal.

```bash
gz model --list
ros2 pkg prefix --share athena_description
ros2 topic info -v /robot_description
ros2 topic echo --once /joint_states --field name
ros2 run tf2_ros tf2_echo odom pelvis
```

If `athena` is absent from the Gazebo model list, inspect the first error from `ros_gz_sim create`. If it is present with missing surfaces, check the first mesh URI error and ensure the package prefix points to the updated checkout. In RViz, expand **ATHENA → Status**. A description error points to the model topic or installed mesh files. A transform error points to joint states or pelvis odometry. Stop the continuous TF query with Ctrl-C.

## Checks on Ubuntu

1. Use the launch and environment commands in the command reference. Inspect the Gazebo log for resource and plugin load errors.
2. Look for one odom-to-pelvis transform authority, a full joint vector and two floor contact streams. Repeat with `odometry:=feet` and compare the estimate against `/sim/reference/pelvis` from the same simulated motion.
3. Compare the visual and collision displays. The simple collision boxes should stay inside or close to the detailed shells, with the bottom planes of the feet aligned to the sole tread.
4. Verify RGB and depth change with head pose. Look down at the carrier and compare the detector point in RViz with the rendered object.
5. Complete unloaded standing and slow-step trials before attempting a loaded delivery.

## Troubleshooting

| Symptom | Inspect and correct |
|---|---|
| Mesh or latch library missing | Source the install overlay. Check the installed description share directory, simulation library and Gazebo package exports. The `gazebo_meshes` Ubuntu test loads the installed DAE files using Gazebo's mesh library. |
| Supervisor stays waiting | Inspect controller activity, simulation clock, `/imu`, all joint names, odometry and both soles. Gazebo publishes contact messages when contact exists. |
| Gazebo reports an unknown contact collision | Expand the URDF and inspect the target-side SDFormat output. Match the sensor reference to the converted link collision. Harmonic reads the contact-system topic inside the contact element. |
| Sensors visible in Gazebo only | Compare Gazebo topics with `athena_simulation/config/bridge.yaml`, exact message pairs, QoS and clock. Verify Ogre2 works on the Ubuntu graphics device. |
| MoveIt rejects a request | Read the error code, inspect robot and scene clearance, verify TF and joint state freshness, then reduce the requested reach. |
| Carrier disappears during the approach | Check camera exposure, head angle, mask thresholds and registration. Confirm `/latch/carrier_contact`, then inspect the wrist-relative carrier pose and the status field `lift_verified`. The carrier and worktop must return to view after release. |
| Route stays empty | Inspect inflated start and goal cells, blocking scans, footprint clearance and the map layout. Moving a fixed bench requires editing both world and layout. |
| Frequent fall or touchdown faults | Inspect sole contacts, commanded and measured angles, ankle corrections, physics step size, real-time factor and torso motion. Restore a fresh upright spawn before retrying. |

[Gazebo ROS bridge](https://gazebosim.org/docs/harmonic/ros2_integration/) · [Harmonic contact implementation](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/contact/Contact.cc) · [SDFormat URDF conversion](https://github.com/gazebosim/sdformat/blob/sdf14/src/parser_urdf.cc)
