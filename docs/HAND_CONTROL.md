# Hand control

Each hand has a rigid palm, five articulated proximal links, five intermediate links and five distal links. The thumb uses a rotated base frame and mirrored curl axis to oppose the finger bank. The other fingers curl about local negative Y. Each segment has a pad visual, a collision box and its own position interface. Independent commands use `joint JOINT ANGLE` while standing.

A hand posture is a 15-element target. For each digit the synergy multiplies its commanded amplitude by 0.87, 1.24 and 0.96 radians from base to tip. Open and release use zero amplitudes. Fist closes every digit. Power applies graded finger closure, pinch emphasizes thumb and index, and precision adds the middle finger. State comes from joint feedback. Select individual digit angles to study other shapes.

The right-hand latch uses the collision entity IDs of the palm and the benchmark carrier. After target contact and measured partial closure, a one-shot request creates a Gazebo detachable fixed joint. Telemetry becomes eligible after 100 ms of retained geometry. The plugin samples relative pose at 20 Hz and releases a joint that exceeds its drift limits. Walking with a load also requires a measured lift. The left hand supports articulated postures and physical contact. Left-handed retention, force-controlled fingertips and in-hand reorientation are research extensions.
