# Autonomous laboratory tasks

The mission action runs one request at a time. Feedback reports the current stage and fraction of stages already completed. Cancellation invalidates outstanding plans, holds the upper body and requests a contact-aware stop. A service acknowledgement means that the supervisor accepted a command. The mission action result carries its final outcome.

| Task | Stages and completion evidence |
|---|---|
| `pick` | Navigate to pickup, scan the worktop, search for carrier contact, close, confirm retention, measure a sustained lift and assume carry posture |
| `place` | From a bench stance with a held carrier, lower the carrier upright at the nearest site, detach, open, retreat and observe it settling over the target worktop |
| `pickup` | Pick and reposition the carrier on the pickup bench |
| `deliver` | Pick at metrology, walk with fixed arms to assembly, place and verify |
| `assist` | Deliver and then return home |
| `patrol` | Visit pickup, delivery, corridor and storage, then return to the recorded starting pose |
| `home` | Navigate to the nominal home pose and finish in double support |
| `follow` | Aim the head forward, track the magenta guide, request bounded routes to a one-metre offset and stop advancing inside 1.15 m |

Move the guide using Gazebo's transform tool in the running lab. Loss of observations for 480 ms removes the velocity request and the gait closes its step. Reacquisition resumes pursuit. Cancel follow to finish the activity. Set up a new lab instance to repeat a delivery from the initial placement.

Walking stages have a 420 s simulation-time deadline. Most stationary stages allow 16 s, with final trajectory tracking time derived from the planned duration. A stopped, failed or canceled delivery can leave the payload attached. Read the latch and joint states before resuming or using release.
