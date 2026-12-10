# Perception

The head RGB-D sensor produces registered RGB, metric depth and camera intrinsics. The detector pairs images with a maximum 50 ms time difference. It thresholds HSV colors and takes the largest connected region with at least 18 pixels. Median finite depth over the region and the calibrated focal lengths give a 3-D point in the optical frame. The orange carrier and magenta guide have separate outputs. Missing observations expire during task execution.

Bench recognition segments the worktop finish, subsamples registered depth and fits a plane by random three-point hypotheses. It requires at least 20 inliers and a majority consensus within 12 mm. The published point represents the median position of the supporting samples. The pickup stage checks carrier height and horizontal distance relative to this surface. Fixture identity and destination geometry come from the lab layout.

Robot State Publisher and model odometry connect the optical frame to odom. A short pending queue per class allows TF samples to catch up with image stamps. Points that cannot transform within 350 ms expire. The 360-sample waist scan supplies live obstacle hits. Sole contacts and the IMU supply separate posture feedback. Illumination, occlusion, thin surfaces and depth registration need calibration in Harmonic. Microphone and speaker covers are modeled. Speech capture is planned.
