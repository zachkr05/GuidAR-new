# What each method makes of the corrections a person gave in the AR app, side by side: SCULPT and the baselines,
# each with its boundaries and its trajectory. Sent, latched, once an edit (modifyTrajectory.srv) has stood
# still for a second, before the robot runs; again as each method answers; and again when an obstacle moves: the
# boundaries move with it, the trajectories stay those of the room the edit was made in. Every message holds all
# of the methods as they are then, so the newest message is all there is to draw.
std_msgs/Header header              # when it was sent; frame_id is the frame of every point in it
uint32 corrections                  # how many corrections they were inferred from, the newest edit among them
GuidAR/LabeledBoundaries[] methods  # SCULPT, Bayes, Astra and Qwen; empty once the corrections are forgotten
