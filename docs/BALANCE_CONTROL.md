# Balance and posture

The supervisor enters standing control after receiving fresh IMU, odometry, a complete finite joint vector and contact on both soles. It computes forward kinematics from the description and transforms every modeled link's inertial centre into the pelvis frame. The mass-weighted mean is published on `/athena/com`.

Forward kinematics places the four bottom corners of each sole collision box in space. IMU roll and pitch rotate them into a gravity-aligned plane. The controller computes the convex hull of the feet touching the named laboratory floor. Its margin is the smallest signed distance from the projected mass centre to a supporting edge, in metres. Positive values are inside the hull. Separate margins gate transfer onto each foot. During a verified attachment the mass estimate includes the 120 g carrier at its measured wrist-relative position.

RViz can show the hull from `/athena/support_polygon` alongside `/athena/com`. Clearance compares the lowest modeled corner of each foot against the lower of the two feet. The polygon uses nominal sole geometry. Partial toe contact, sole deformation, pressure distribution and inertial forces can all reduce physical stability relative to this estimate.

| Condition | Supervisor response |
|---|---|
| Fresh double support, margin above 12 mm and tilt at most 0.17 rad | Permit a stationary operation |
| Both soles supporting, margin at least 12 mm and tilt at most 0.16 rad | Permit the first step |
| Stationary operation with a missing sole, margin below 8 mm or tilt above 0.17 rad | Hold commanded joints and abort the operation |
| IMU, odometry or joint feedback older than 350 ms after arming | Latch motion hold |
| Both feet lose floor contact, stance contact disappears, the swing foot fails its unloading check, touchdown times out or tilt exceeds 0.43 rad | Latch motion hold |
| Attached carrier state becomes stale or disengages unexpectedly | Interrupt the mission and latch |
| Operator reset with both feet, fresh state and tilt below 0.14 rad | Resume standing control |

An emergency hold sends each controller its positions from the last complete, finite joint measurement. A missing joint, duplicate name, mismatched vector length or nonfinite driven position invalidates joint feedback until a valid sample arrives. After a fall, a position hold cannot support a body already outside its support region. Restart the simulation if upright reset conditions cannot be restored. This software stop is intended for simulation. Controller-level ROS interfaces are externally accessible.
