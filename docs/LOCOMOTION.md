# Locomotion

The baseline targets slow stepping on level floors. A 40 Hz supervisor publishes 65 ms position trajectory segments to the 12-axis leg controller. Gazebo integrates a floating body and two frictional soles. Forward displacement and yaw can arise only through joint motion and ground reaction.

## Step cycle

1. With both soles in contact, shift the pelvis laterally toward the stance foot. The first 27% of the 1.56 s cycle interpolates toward an 88 mm offset. At the lift boundary, hold the transfer until the projected measured mass centre is at least 4 mm inside the stance sole envelope. Abort if transfer fails for one second.
2. Keep the stance foot at its planar pose. Advance the next support centreline by integrating the requested linear and yaw rates over one step. The ankle target includes the 103 mm lateral hip offset rotated to the new heading. The pelvis passes between the two centrelines, so the first and closing steps each contribute half a nominal stride. A smoothstep drives a squared-sine swing clearance up to 35 mm.
3. Require named floor contact on the stance sole. Before the 80% touchdown checkpoint, the swing sole must lose floor contact and its lowest corner must rise at least 8 mm relative to the opposite sole. Failure latches the supervisor. At touchdown, allow up to 450 ms for both contacts to return.
4. Alternate feet. On a stop request, finish the current step and take a closing step that brings the offsets and lateral shift to zero.

For a sagittal target with straight-line reach `d`, the knee flexion is `2 acos(d/0.8)`. Hip pitch combines the target direction and half the knee angle. Ankle pitch cancels their sum. Hip roll places the foot laterally. Bounded ankle corrections respond to measured body tilt. Stance height is 778 mm from hip to ankle. The solver clamps inverse trigonometric inputs at the reach boundary.

Commands are capped at 45 mm/s and 0.095 rad/s. Loaded walking requires a measured lift and reduces these limits to 21 mm/s and 0.05 rad/s. The status topic gives the number of completed footfalls since arming or fault reset and both estimated sole clearances. Compare displacement with independent pelvis reference odometry. Speed changes take effect at step boundaries. Loaded tracking, slip and dynamic stability remain open acceptance items.

A ZMP preview controller or a torque-based whole-body controller would require a dynamics model, force calibration and different actuator interfaces. [Preview control background](https://mzucker.github.io/swarthmore/e91_s2013/readings/kajita2003preview.pdf)
