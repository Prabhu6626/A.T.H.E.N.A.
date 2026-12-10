# Navigation

The baseline localizes with the simulated model's 3-D ground-truth odometry. A* searches a four-connected, 100 mm grid built from the lab fixture boxes. Obstacles are inflated by 280 mm. Each fresh waist scan contributes a temporary inflated obstacle layer. Replanning runs about every 220 ms. The controller turns toward the next path cell and requests forward steps only inside a 0.30 rad heading window. It uses the measured midpoint of the ankles to reduce errors from pelvic sway. The gait supervisor owns double-support stops and contact faults.

A goal is an odom-frame X, Y and final yaw. The goal tolerance is 65 mm and 0.075 rad. Missing scans or odometry suspend navigation. An obstructed start or goal yields zero motion and the node retries until the stage deadline. The single scan plane and circular footprint need clearance validation while carrying an object.

| Station | X (m) | Y (m) | Heading (rad) |
|---|---:|---:|---:|
| home | −0.72 | 0 | 0 |
| pickup | 0 | 0 | 0 |
| delivery | 0 | 2.2 | 0 |
| corridor | −2.7 | −0.35 | π |
| storage | −3.25 | 1.6 | π |

Optional SLAM Toolbox consumes `/scan` and TF, publishes `/map` and the map-to-odom transform. This supports mapping experiments alongside the known-layout planner. Navigation in an unknown building using SLAM localization, terrain-aware foothold search and Nav2 lifecycle integration are planned. [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox)
