# Balance and posture

The supervisor enters standing control after receiving fresh IMU, odometry, a complete finite joint vector and contact on both soles. It computes forward kinematics from the description and transforms every modeled link's inertial centre into the pelvis frame. The mass-weighted mean is published on `/athena/com`.

The support estimate uses the measured foot locations, dimensions of the soles and roll/pitch gravity projection. Its output is a signed distance to an axis-aligned support envelope in metres. It approximates double support and ignores payload mass, sole rotation and pressure distribution. Treat this quantity as a posture indicator. It is unsuitable as a dynamic stability certificate.

| Condition | Supervisor response |
|---|---|
| Fresh double support and positive onset margin above 12 mm | Permit a stationary operation or the first step |
| Stationary operation with a missing sole, margin below 8 mm or tilt above 0.17 rad | Hold commanded joints and abort the operation |
| IMU, odometry or joint feedback older than 350 ms after arming | Latch motion hold |
| Both feet lose recent contact, stance foot is lost in swing, touchdown times out or tilt exceeds 0.43 rad | Latch motion hold |
| Attached carrier state becomes stale or disengages unexpectedly | Interrupt the mission and latch |
| Operator reset with both feet, fresh state and tilt below 0.14 rad | Resume standing control |

An emergency hold sends measured positions to each joint controller. After a fall, a position hold cannot support a body already outside its support region. Restart the simulation if upright reset conditions cannot be restored. This software stop is intended for simulation. Controller-level ROS interfaces are externally accessible.
