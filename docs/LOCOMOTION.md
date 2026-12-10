# Locomotion

The baseline targets slow stepping on level floors. A 40 Hz supervisor publishes 65 ms position trajectory segments to the 12-axis leg controller. Gazebo integrates a floating body and two frictional soles. Forward displacement and yaw can arise only through joint motion and ground reaction.

## Step cycle

1. With both soles in contact, shift the pelvis laterally toward the stance foot. The first 27% of the 1.56 s cycle interpolates toward an 88 mm offset. At the lift boundary, hold the transfer until the projected measured mass centre is at least 4 mm inside the stance sole envelope. Abort if transfer fails for one second.
2. Keep the stance foot level while advancing and raising the swing foot. A smoothstep progression drives a squared-sine clearance profile up to 35 mm. Fore–aft travel and yaw scale with the command sampled at the step boundary.
3. Require measured stance contact during swing. At 80% phase, wait for double support. A missing touchdown for 450 ms latches a fault.
4. Alternate feet. On a stop request, finish the current step and take a closing step that brings the offsets and lateral shift to zero.

For a sagittal target with straight-line reach `d`, the knee flexion is `2 acos(d/0.8)`. Hip pitch combines the target direction and half the knee angle. Ankle pitch cancels their sum. Hip roll places the foot laterally. Bounded ankle corrections respond to measured body tilt. Stance height is 778 mm from hip to ankle. The solver clamps inverse trigonometric inputs at the reach boundary.

Commands are capped at 45 mm/s and 0.095 rad/s. A latched payload reduces these to 21 mm/s and 0.05 rad/s. These are requested rates. Measure achieved rates using odometry. Small instantaneous speed changes take effect at step boundaries. The gait uses joint position servos and an approximate level-foot solution. Loaded trials, tracking error, foot slip and dynamic stability remain open acceptance items.

A ZMP preview controller or a torque-based whole-body controller would require a dynamics model, force calibration and different actuator interfaces. [Preview control background](https://mzucker.github.io/swarthmore/e91_s2013/readings/kajita2003preview.pdf)
