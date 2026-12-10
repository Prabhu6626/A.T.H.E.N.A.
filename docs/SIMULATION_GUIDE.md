# Laboratory simulation

The world is a 10 × 9 m lab with metrology and assembly benches, a computer desk, operator chair, storage shelving, tool vaults, a charger enclosure and an open passage into the storage bay. Bench tops stand 1.01 m above the floor. The home spawn is at (−0.72, 0, 0.860) with yaw zero. The carrier begins at (0.355, −0.21, 1.061). The guide is a distinct movable column. A second movable service case sits by the tool vaults. Fixtures include a parked sliding door, a six-module instrument rack and benchtop instruments.

The world specifies gravity at 9.81 m/s² and a 1 ms nominal physics step. The position interfaces seed a bent-knee stance matching the nominal 778 mm hip-to-ankle distance. The robot is free to fall from startup. Models and materials ship locally. The launch sets resource and system plugin paths before launching Gazebo. The C++ latch lives in the simulation package's installed library directory. Launch expands the Xacro description and Robot State Publisher provides it to the spawner. The controller spawner starts after entity creation exits successfully, and the supervisor starts only after controller loading succeeds.

## Checks on Ubuntu

1. Use the launch and environment commands in the command reference. Inspect the Gazebo log for resource and plugin load errors.
2. Look for one odom-to-pelvis transform authority, a full joint vector and two floor contact streams. Repeat with `odometry:=feet` and compare the estimate against `/sim/reference/pelvis` from the same simulated motion.
3. Compare the visual and collision displays. The simple collision boxes should stay inside or close to the detailed shells, with the bottom planes of the feet aligned to the sole tread.
4. Verify RGB and depth change with head pose. Look down at the carrier and compare the detector point in RViz with the rendered object.
5. Complete unloaded standing and slow-step trials before attempting a loaded delivery.

## Troubleshooting

| Symptom | Inspect and correct |
|---|---|
| Mesh or latch library missing | Source the install overlay. Check the installed description share directory and simulation library, then check the launch environment paths. |
| Supervisor stays waiting | Inspect controller activity, simulation clock, `/imu`, all joint names, odometry and both soles. Gazebo publishes contact messages when contact exists. |
| Gazebo reports an unknown contact collision | Expand the URDF and inspect the target-side SDFormat output. Match the sensor reference to the converted link collision. Harmonic reads the contact-system topic inside the contact element. |
| Sensors visible in Gazebo only | Compare Gazebo topics with `athena_simulation/config/bridge.yaml`, exact message pairs, QoS and clock. Verify Ogre2 works on the Ubuntu graphics device. |
| MoveIt rejects a request | Read the error code, inspect robot and scene clearance, verify TF and joint state freshness, then reduce the requested reach. |
| Carrier disappears during the approach | Check camera exposure, head angle, mask thresholds and registration. Confirm `/latch/carrier_contact`, then inspect the wrist-relative carrier pose and the status field `lift_verified`. The carrier and worktop must return to view after release. |
| Route stays empty | Inspect inflated start and goal cells, blocking scans, footprint clearance and the map layout. Moving a fixed bench requires editing both world and layout. |
| Frequent fall or touchdown faults | Inspect sole contacts, commanded and measured angles, ankle corrections, physics step size, real-time factor and torso motion. Restore a fresh upright spawn before retrying. |

[Gazebo ROS bridge](https://gazebosim.org/docs/harmonic/ros2_integration/) · [Harmonic contact implementation](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/contact/Contact.cc) · [SDFormat URDF conversion](https://github.com/gazebosim/sdformat/blob/sdf14/src/parser_urdf.cc)
