# Kinematics and joint inventory

The root is `pelvis`. X points forward, Y left and Z up. Odometry supplies its six-degree-of-freedom world transform. Robot State Publisher owns all descendants. The torso is rigidly mounted 100 mm above the pelvis. Shoulder pitch, roll and yaw precede elbow pitch and forearm rotation. Wrist pitch carries the palm. Hip yaw and roll precede the planar hip–knee–ankle pitch chain. Ankle roll carries the complete foot.

The 56 command joints appear below in their trajectory group order. Axes are expressed in the joint frame, limits in radians, rated efforts in N·m and velocities in rad/s. The thumb bases have a fixed compound mounting rotation. The sole and palm collisions sit on the final actuated links. Optical and grasp frames have fixed mounting transforms.

| Joint | Group | Axis | Min | Max | Effort | Velocity |
|---|---|---|---:|---:|---:|---:|
| `neck_yaw` | head | 0 0 1 | -1.35 | 1.35 | 15 | 2 |
| `neck_pitch` | head | 0 1 0 | -0.63 | 1.29 | 16 | 1.7 |
| `left_shoulder_pitch` | left_arm | 0 1 0 | -2.6 | 1.8 | 60 | 2 |
| `left_shoulder_roll` | left_arm | 1 0 0 | -0.4 | 2.5 | 50 | 2 |
| `left_shoulder_yaw` | left_arm | 0 0 1 | -2.3 | 2.3 | 38 | 2 |
| `left_elbow_pitch` | left_arm | 0 1 0 | -2.48 | 0.06 | 43 | 2.5 |
| `left_wrist_roll` | left_arm | 0 0 1 | -2.8 | 2.8 | 10 | 3 |
| `left_wrist_pitch` | left_arm | 0 1 0 | -1.4 | 1.4 | 12 | 2.5 |
| `left_thumb_base` | left_hand | -1 0 0 | 0 | 1.48 | 2 | 3 |
| `left_thumb_middle` | left_hand | -1 0 0 | 0 | 1.48 | 2 | 3 |
| `left_thumb_tip` | left_hand | -1 0 0 | 0 | 1.48 | 2 | 3 |
| `left_index_base` | left_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `left_index_middle` | left_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `left_index_tip` | left_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `left_middle_base` | left_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `left_middle_middle` | left_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `left_middle_tip` | left_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `left_ring_base` | left_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `left_ring_middle` | left_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `left_ring_tip` | left_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `left_little_base` | left_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `left_little_middle` | left_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `left_little_tip` | left_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `left_hip_yaw` | legs | 0 0 1 | -0.65 | 0.65 | 115 | 2 |
| `left_hip_roll` | legs | 1 0 0 | -0.54 | 0.54 | 145 | 2 |
| `left_hip_pitch` | legs | 0 1 0 | -1.52 | 1 | 175 | 2.5 |
| `left_knee_pitch` | legs | 0 1 0 | 0 | 2.18 | 175 | 2.8 |
| `left_ankle_pitch` | legs | 0 1 0 | -0.9 | 0.72 | 105 | 2.2 |
| `left_ankle_roll` | legs | 1 0 0 | -0.46 | 0.46 | 85 | 2 |
| `right_shoulder_pitch` | right_arm | 0 1 0 | -2.6 | 1.8 | 60 | 2 |
| `right_shoulder_roll` | right_arm | 1 0 0 | -2.5 | 0.4 | 50 | 2 |
| `right_shoulder_yaw` | right_arm | 0 0 1 | -2.3 | 2.3 | 38 | 2 |
| `right_elbow_pitch` | right_arm | 0 1 0 | -2.48 | 0.06 | 43 | 2.5 |
| `right_wrist_roll` | right_arm | 0 0 1 | -2.8 | 2.8 | 10 | 3 |
| `right_wrist_pitch` | right_arm | 0 1 0 | -1.4 | 1.4 | 12 | 2.5 |
| `right_thumb_base` | right_hand | 1 0 0 | 0 | 1.48 | 2 | 3 |
| `right_thumb_middle` | right_hand | 1 0 0 | 0 | 1.48 | 2 | 3 |
| `right_thumb_tip` | right_hand | 1 0 0 | 0 | 1.48 | 2 | 3 |
| `right_index_base` | right_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `right_index_middle` | right_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `right_index_tip` | right_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `right_middle_base` | right_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `right_middle_middle` | right_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `right_middle_tip` | right_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `right_ring_base` | right_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `right_ring_middle` | right_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `right_ring_tip` | right_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `right_little_base` | right_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `right_little_middle` | right_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `right_little_tip` | right_hand | 0 -1 0 | 0 | 1.48 | 2 | 3 |
| `right_hip_yaw` | legs | 0 0 1 | -0.65 | 0.65 | 115 | 2 |
| `right_hip_roll` | legs | 1 0 0 | -0.54 | 0.54 | 145 | 2 |
| `right_hip_pitch` | legs | 0 1 0 | -1.52 | 1 | 175 | 2.5 |
| `right_knee_pitch` | legs | 0 1 0 | 0 | 2.18 | 175 | 2.8 |
| `right_ankle_pitch` | legs | 0 1 0 | -0.9 | 0.72 | 105 | 2.2 |
| `right_ankle_roll` | legs | 1 0 0 | -0.46 | 0.46 | 85 | 2 |

Position state and velocity state are exposed for every command joint. The model has 62 links. Massless frames carry coordinate transforms only. MoveIt uses a floating virtual joint from `odom` and its arm chains start at `torso`. Wrist targets from the command interface are expressed in `pelvis`. Head pitch increases downward.
