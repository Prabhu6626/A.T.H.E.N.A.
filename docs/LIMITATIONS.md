# Capability and validation status

| Capability | Classification | Boundary |
|---|---|---|
| Mechanical description, meshes, joint inventory, controllers, TF and world | Implemented | 13 editable mesh assets with material groups, 56 driven joints and collision proxies |
| ROS command service, mission action, operator tools and RViz | Implemented | Static interface review complete, target integration pending |
| Standing, forward/back stepping, yaw and double-support stop | Requires runtime validation | Analytic IK and contact/IMU feedback are implemented. Physical stability, slip, tracking and payload envelope remain unmeasured |
| Balance and disturbance response | Partially implemented | Tilt feedback, payload-aware mass centre, gravity-projected sole hull and unloading checks. Pressure distribution and recovery from pushes remain unmeasured |
| Arm planning, trajectories and articulated hand postures | Requires runtime validation | MoveIt planning scene and controller handoff implemented. Reachability and clearances require target trials |
| Object contact, transport and release | Partially implemented | One right-palm contact-gated carrier, measured retention and lift, and visually observed settling. Force-closure dexterity and arbitrary objects are planned |
| Perception and workspace recognition | Partially implemented | Calibrated registered depth, colored markers and fitted worktop surface. Semantic classification and general scene reconstruction are planned |
| Navigation and SLAM | Partially implemented | Known lab A*, scan obstacles, selectable simulation or stance-foot/IMU odometry and optional SLAM mapping. Drift, slip and end-to-end goal accuracy require Ubuntu measurement. Unknown-layout route planning is planned |
| Patrol, pickup, delivery, assistance, home and follow | Requires runtime validation | Executable stage logic with checks and deadlines. End-to-end results pending |
| Safety | Partially implemented | Supervisory hold and fault latching. Direct low-level ROS publishers can bypass the supervisor; no hardware safety rating |
| Advanced research | Planned | Torque control, MPC/ZMP preview, support polygons from forces, dynamic push recovery, general dexterity, moving-arm manipulation during gait, speech input, charging behavior |

The simulator uses idealized servos and diagonal box inertia approximations. The solver ignores sole compliance, thermal constraints, actuator bandwidth and battery drain. Navigation assumes surveyed fixtures and a level floor. The hand model has no fingertip force calibration. Perception depends on visible color separation, head pose and local lighting. Plan execution checks end positions and live posture. It does not continually rebuild the collision scene from moving clutter.
