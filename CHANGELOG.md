# Changelog

## Unreleased

- Added Gazebo package resource exports and an opening camera view of the home pose. Restored the RViz toolbar and connected its goal tool and arm-trajectory display to the deployed ROS interfaces.
- Buffered timestamped camera observations through short TF delays. Automatic placement now checks measured carrier position and tilt at the drop site before requesting release.
- Preserved the last complete joint measurement for emergency holds and enforced tilt and sole-contact checks before starting motion.
- Added Ubuntu regression cases for invalid feedback and motion admission. The live acceptance sequence now measures one minute of standing and a stop during single support.
- Reworked foot targets around the planted sole and added clearance and support-hull measurements for straight, backward and turning steps.
- Added encoder/IMU/contact odometry, a shared odom-to-pelvis publisher, optional map-frame goals and independent commissioning references.
- Added measured carrier contact, retention, lift and visual settling checks. Placement and planning use the measured wrist-to-carrier transform.
- Extended the Ubuntu regression and live acceptance sources to measure gait direction, support exchange and the physical delivery outcome. Target execution is pending.

## 0.1.0 · Initial simulation source

- Established A.T.H.E.N.A., Autonomous Technological Humanoid for Exploration, Navigation and Assistance.
- Added the 56-axis robot, industrial body meshes, laboratory world and sensor/control configuration.
- Added contact-aware gait and posture control, plan-only MoveIt integration, a Gazebo carrier latch, RGB-D perception, grid navigation, staged missions and operator tools.
- Added Ubuntu acceptance tests, command documentation and a static assembly illustration. Runtime commissioning remains pending.
