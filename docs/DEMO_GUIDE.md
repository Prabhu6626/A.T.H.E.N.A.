# First Ubuntu demonstration

1. Launch the lab with RViz and the dashboard. Open the command reference in a second terminal and define its `athena` helper. Wait for standing mode and double support.
2. Send `athena head -0.35 0.35`. Watch the actual image move and compare the joint state with the command. Return to `athena head 0 0` after completion.
3. Exercise `athena hand left pinch`, `athena hand left open` and `athena arm both ready` one at a time. Return with `athena arm both home`.
4. Run `athena stride 0.025 0 4`. Watch sole contacts, the support hull, body tilt and measured odometry. On a separate run select `odometry:=feet` and compare against `/sim/reference/pelvis`. Repeat with a negative speed and then with pure yaw. Confirm normal stop and emergency hold/reset separately.
5. On a fresh world, use the delivery action with feedback. Watch the worktop observation, reach, palm contact, wrist-relative retention, measured height gain, loaded walk, release and visual settling. Compare `/sim/reference/carrier` against the delivery site after release. If a stage times out, retain that result for commissioning.
6. Try patrol, followed by the guide and loss/reacquisition experiment. Return home and use `athena shutdown` before terminating bring-up.

Record the ROS bag and Gazebo viewport on Ubuntu for publication after acceptance. The included assembly illustration was generated directly from mesh geometry.
