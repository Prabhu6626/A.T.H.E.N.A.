# Standing manipulation

MoveIt receives the complete robot, a floating odometry root, SRDF chains, KDL solvers, joint acceleration limits and an OMPL planning pipeline. The operator can request joint-space goals for one arm or both arms, or a six-axis wrist pose with fixed side-grasp orientation. Each planning request includes a planning scene diff with the laboratory fixture boxes. Held-carrier plans include an attached collision box and permitted touching links. Unmodeled clutter remains a collision risk.

The supervisor sends plan-only MoveGroup actions and checks the returned error code. It partitions the returned time-parameterized trajectory by controller while preserving joint order, times, velocities and accelerations. A new stationary stage requires double support. The supervisor watches posture during execution and measures convergence at the final joint vector. A generation counter discards late planning responses after cancellation. A planning or execution timeout aborts the stage.

## Carrier operation

At pickup the robot turns its head toward the near edge of the metrology bench, opens the right hand and waits for a measured carrier above a detected work surface. The visual point lies on the visible face. The next two wrist targets approach that face with the fingers rotated sideways, keeping them above the table. Power closure precedes the latch request. The Gazebo plugin samples right-palm collision data and permits a fixed joint only when that palm is touching the designated carrier. Acknowledgement comes back from the simulation.

Lift and carry targets precede navigation. A placement target above the selected bench leads into a lower drop target. The latch opens, fingers open, the arm withdraws and the camera must reacquire the carrier within 85 mm of the intended location. The benchmark uses one 120 g carrier. Reachability near joint limits, approach tolerances and successful contact acquisition require Ubuntu trials.
