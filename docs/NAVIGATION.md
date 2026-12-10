# Navigation

A* searches a four-connected, 100 mm grid built from the lab fixture boxes. Obstacles are inflated by 280 mm. Each fresh waist scan contributes a temporary inflated obstacle layer. Replanning runs about every 220 ms. The controller turns toward the next path cell and requests forward steps only inside a 0.30 rad heading window. It uses the measured midpoint of the ankles to reduce errors from pelvic sway. The gait supervisor owns double-support stops and contact faults. Forward speed tapers on the final approach.

## Pelvis odometry

The `odometry` launch argument selects the single publisher of `/odom` and the `odom → pelvis` transform.

| Source | Inputs and behavior |
|---|---|
| `gazebo` (default) | Relays the stamped 3-D simulator pelvis pose. Use for physics commissioning and as the reference for estimator trials. |
| `feet` | Pairs joint encoders with pelvis IMU orientation within 22 ms. At initial floor contact on both soles, it uses the surveyed home XY and sole height to initialize the pelvis. Each planted sole anchors a world point. As the legs move, the estimator solves pelvis translation from the persistent anchors and adopts the new foot at support exchange. |

The feet estimator publishes up to approximately 50 Hz. It needs fresh floor contact and suspends output when support continuity is lost. It can reseed in double support using the last estimated XY and the floor height. The supervisor independently monitors pose age and latches prolonged loss. Slip, initial placement away from the home spawn and IMU heading errors can accumulate into navigation error. The odometry covariance is uncalibrated. Compare `/odom` to the separate `/sim/reference/pelvis` topic during trials.

A goal supplies X, Y and final yaw in `odom` or `map`. A map goal requires a live TF and is converted once at admission. Named stations stay in the surveyed odometry coordinates. The goal tolerance is 65 mm and 0.075 rad. Missing scans or odometry suspend navigation. An obstructed start or goal yields zero motion and the node retries until the stage deadline. The single scan plane and circular footprint need clearance validation while carrying an object.

| Station | X (m) | Y (m) | Heading (rad) |
|---|---:|---:|---:|
| home | −0.72 | 0 | 0 |
| pickup | 0 | 0 | 0 |
| delivery | 0 | 2.2 | 0 |
| corridor | −2.7 | −0.35 | π |
| storage | −3.25 | 1.6 | π |

Optional SLAM Toolbox consumes `/scan` and TF, publishes `/map` and the map-to-odom transform. The surveyed grid remains the planner's global obstacle source in both modes. Unknown-building planning against a live SLAM map, terrain-aware foothold search and Nav2 lifecycle integration remain research extensions. [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox) · [Gazebo Harmonic odometry publisher](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/odometry_publisher/OdometryPublisher.cc)
