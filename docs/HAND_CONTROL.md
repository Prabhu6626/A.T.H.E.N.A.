# Hand control

Each hand has a rigid palm, five articulated proximal links, five intermediate links and five distal links. The thumb uses a rotated base frame and mirrored curl axis to oppose the finger bank. The other fingers curl about local negative Y. Each segment has a pad visual, a collision box and its own position interface. Independent commands use `joint JOINT ANGLE` while standing.

A hand posture is a 15-element target. For each digit the synergy multiplies its commanded amplitude by 0.87, 1.24 and 0.96 radians from base to tip. Open and release use zero amplitudes. Fist closes every digit. Power applies graded finger closure, pinch emphasizes thumb and index, and precision adds the middle finger. State comes from joint feedback. Select individual digit angles to study other shapes.

The single right-hand contact latch retains the carrier through a Gazebo detachable fixed joint. It starts disengaged, accepts discrete requests in physics updates and reports the joint state periodically. A missed request cannot attach to a remote object later. The left hand supports articulated postures and physical contact. Reliable left-handed retention, force-controlled fingertips, slip estimation and in-hand reorientation are research extensions.
