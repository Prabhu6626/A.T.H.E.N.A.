# Target acceptance plan

**Execution record: pending Ubuntu 24.04 / Jazzy.** Mac-side review covered source text, XML, mesh data, graph declarations, command mappings and configurations. Build, launch, timing, tracking, visual rendering in Ogre2 and physical performance require the target system.

The default `athena_tests` suite expands Xacro, checks tree reachability and single parents, enforces controller membership and limit parity, resolves mesh URIs and runs Harmonic URDF-to-SDF conversion for all four contact sensors. Logic tests compare successive straight, reverse and curved footprints against independent joint FK. They exercise failed transfer, lost stance, sliding or stuck swing, missed landing, closing steps, rotated hull margins, a known payload transform, foot-odometry support exchange, blocked routes and invalid commands. The opt-in live test drives an already running fresh simulation. It changes robot and carrier state. Run the commands in [the command reference](COMMAND_REFERENCE.md).

## Acceptance sequence

The `gazebo_meshes` test imports each installed COLLADA file with the Harmonic mesh library and checks materials, normals and triangle indices. The RViz contract checks installed plugin manifests, the goal tool topic and the MoveIt trajectory display topic. The Ubuntu visual check covers actual rendering, toolbar interaction, live images and arm-plan playback. [Gazebo and RViz checks](SIMULATION_GUIDE.md#gazebo-and-rviz-on-ubuntu)

The supervisor regression cases check the hold trajectory sent to each motion controller after invalid joint feedback. They also check that excessive tilt delays a stationary command and that one supporting foot prevents a new stride.

Perception cases delay optical-frame TF across multiple camera frames and check that observations expire after 350 ms. Placement cases place the measured carrier beside, above and below the drop site, tilt it, and delay wrist TF. Only an upright carrier within the release tolerances should produce a detach request. A later latch report must confirm release before the hand opens.

The opt-in live test observes 60 seconds of simulation time before the first motion command. It checks pelvis height and tilt against the Gazebo reference and requires fresh status, two supporting soles and a positive support margin. After the directional strides it issues a stop during single support and allows up to two more footfalls and 4.5 simulation seconds to regain standing. Over the next half-second the measured pelvis must stay within 25 mm horizontally and 0.05 rad in yaw of its stopped pose.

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
| Grasp rejection | Close away from the carrier, then contact a different object | No latch engagement. A supervised grasp without contact aborts, and a direct request away from the object stays disengaged |
| Pickup and place | Execute pickup from a reset world | Palm contact precedes latch; object lifts above the table, moves with wrist, settles at drop site and is visually verified |
| Navigation and obstacle | Run each station, place the guide across a corridor, then clear it | Route avoids the inflated blocker or the robot stops, resumes when clear, finishes near the goal |
| Missions | Execute deliver, assist, patrol, home in separate trials | Action succeeds, carrier retained during walking, measured release at destination, patrol returns to origin |
| Follow | Move a visible guide, hide it, restore it, cancel | Velocity requests stop on loss, closing step completes, tracking resumes, action cancels |
| E-stop and restart | Latch during arm execution, locomotion and loaded carry | No further supervisory motion, new requests rejected, upright reset required; log attachment state |
| Fault injection | Interrupt IMU or contact feedback, force a planning failure or block a station | Fault or timeout with a reason, no spurious success, late plans cannot restart motion |
| Foot odometry | Repeat the four stride directions with `odometry:=feet`, then briefly remove floor contact | One odom-to-pelvis authority, fresh encoder/IMU estimate, finite reference drift, stale estimate held on loss, new overlapping support before reseeding |
| SLAM | Traverse two rooms and revisit the doorway | Fresh map, coherent map-to-odom transform, inspect loop closure and save graph |

The opt-in run requests forward, backward and both yaw directions. It compares physical displacement from `/sim/reference/pelvis` with alternating contacts and the reported step count. It tests a latch request away from the carrier, e-stop/reset and a delivery action. Independently of the task result it checks carrier height at pickup, passage between stations and at least 550 ms of settling at the destination. Final reference bounds are 65 mm horizontally, 18 mm vertically and 25 mm/s linear speed. Repeat on a fresh world for each odometry mode. The table includes additional interactive trials.
