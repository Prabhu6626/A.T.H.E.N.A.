# Target acceptance plan

**Execution record: pending Ubuntu 24.04 / Jazzy.** Mac-side review covered source text, XML, mesh data, graph declarations, command mappings and configurations. Build, launch, timing, tracking, visual rendering in Ogre2 and physical performance require the target system.

The default `athena_tests` suite expands Xacro, checks tree reachability and single parents, enforces controller membership and limit parity, resolves mesh URIs and runs Harmonic URDF-to-SDF conversion for all four contact sensors. Pure logic tests cover an obstructed goal, station routes, gait limits, closing steps and invalid operator requests. The opt-in live test drives an already running fresh simulation. It changes robot and carrier state. Run the commands in [the command reference](COMMAND_REFERENCE.md).

## Acceptance sequence

Record package versions, Git revision, physics engine, sensor rate, real-time factor, joint trajectories and simulation time for each run. The numbers below are proposed acceptance thresholds. Start each physical run in a fresh world.

| Gate | Experiment | Evidence required |
|---|---|---|
| Description, TF and limits | Expand, convert, load in RViz, inspect TF through both ankles and wrists | One pelvis root, 56 revolute joints, resolved geometry, finite inertia, no duplicate TF authority |
| Controllers | Inspect list_controllers and the complete joint vector | Seven active controllers, one position owner per driven joint |
| Standing and balance | Observe for 60 simulation seconds, arms at rest | Two supporting feet, finite positive standing margin, pelvis tilt under 0.14 rad, no fall |
| Head, arms and hands | Jog neck, move each arm separately and both together, cycle every grasp style | Correct sign of motion, final error below 0.09 rad per requested joint, no balance latch |
| Forward, reverse, yaw | Run short bounded strides in each direction | Measured pelvis displacement and yaw in requested directions, alternating foot lift and contact; compare stance sole displacement against the floor |
| Stop | Request stop at weight transfer, mid-swing and after touchdown | Foot closes, both soles support the body, standing mode returns within two cycles plus touchdown delay |
| Small disturbance | Use Gazebo force tool on the torso during standing, increase impulse incrementally | Record tilt, settling time, foot slip and whether the latch triggers. Report the measured envelope |
| Perception | Turn across carrier, bench and guide, then occlude each | Registered 3-D points coincide with the fixtures; stale measurements cease to drive actions |
| Grasp rejection | Close away from the carrier, then contact a different object | No latch engagement, command stage times out |
| Pickup and place | Execute pickup from a reset world | Palm contact precedes latch; object lifts above the table, moves with wrist, settles at drop site and is visually verified |
| Navigation and obstacle | Run each station, place the guide across a corridor, then clear it | Route avoids the inflated blocker or the robot stops, resumes when clear, finishes near the goal |
| Missions | Execute deliver, assist, patrol, home in separate trials | Action succeeds, carrier retained during walking, measured release at destination, patrol returns to origin |
| Follow | Move a visible guide, hide it, restore it, cancel | Velocity requests stop on loss, closing step completes, tracking resumes, action cancels |
| E-stop and restart | Latch during arm execution, locomotion and loaded carry | No further supervisory motion, new requests rejected, upright reset required; log attachment state |
| Fault injection | Interrupt IMU or contact feedback, force a planning failure or block a station | Fault or timeout with a reason, no spurious success, late plans cannot restart motion |
| SLAM | Traverse two rooms and revisit the doorway | Fresh map, coherent map-to-odom transform, inspect loop closure and save graph |

The opt-in test automates the initial controller check, a subset of posture movements, forward progress, standing after walking, latch/reset and a full delivery action. The table includes additional interactive trials. Keep bags of previous failures as regression fixtures. Raw physics contacts and simulation odometry provide independent evidence for motion and attachment.
