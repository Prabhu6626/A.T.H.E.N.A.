# Standing manipulation

MoveIt receives the complete robot, a floating odometry root, SRDF chains, KDL solvers, joint acceleration limits and an OMPL planning pipeline. The operator can request joint-space goals for one arm or both arms, or a six-axis wrist pose with fixed side-grasp orientation. Each planning request includes a planning scene diff with the laboratory fixture boxes. Held-carrier plans include an attached collision box and permitted touching links. Unmodeled clutter remains a collision risk.

The supervisor uses plan-only MoveGroup actions. It checks the returned joint set, all point dimensions and limits, monotonic times and agreement between the measured arm and the first waypoint. A two-arm plan uses one future controller start stamp. A new stationary stage requires double support. The supervisor watches posture during execution and measures convergence at the final joint vector. Cancellation discards late planner replies.

## Carrier operation

1. The robot opens the right hand and looks for an orange carrier above the observed worktop. It plans a side-on approach to the visible face. Up to four wrist targets span a 22 mm contact-search window. Contact with the designated carrier stops the approach.
2. Power closure must produce measured flexion of the thumb and at least two other digits while the palm is in contact. Gazebo then requests a fixed joint at the existing relative pose. Relative position and rotation are monitored. A separation over 20 mm or rotation over 0.24 rad from the attachment pose revokes retention.
3. The lift target raises the observed grasp by 140 mm. Transport requires a measured carrier rise of at least 75 mm sustained for 150 ms. The scene uses the carrier's physical dimensions and measured wrist-relative transform. The limb trajectory and the payload height are separate completion checks.
4. The drop planner solves for a wrist pose that puts the carrier upright at the surveyed site. It approaches from above and releases with a nominal 12 mm settling gap. The hand opens and retreats. After release the camera must reacquire the object over the worktop within 85 mm of its intended centre. Observations must remain within an 18 mm neighborhood for at least 300 ms.

The simulated latch instruments a single 120 g benchmark carrier. Collision clearance at takeoff, tracking at the table edge, occlusion and the thresholds above require Ubuntu trials. Independent carrier odometry records the physical outcome for the live test. [Gazebo Harmonic physics implementation](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/physics/Physics.cc)
