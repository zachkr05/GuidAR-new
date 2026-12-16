# What one method made of the corrections a person gave in the AR app: its label, the boundary it found round
# each obstacle, and the path it would now have the robot take. InferredBoundaries.msg holds one of these for
# each method.
string SCULPT=SCULPT
string BAYES=Bayes
string ASTRA=Astra
string QWEN=Qwen

uint8 WAITING=0  # asked, no answer yet
uint8 DONE=1     # answered: `boundaries` and `trajectory` are what it found
uint8 FAILED=2   # no answer, or not set up: `message` says why

string label                  # which method: one of the four names above
GuidAR/Boundary[] boundaries  # one for each obstacle it found a boundary round (none for one the corrections say nothing of)
uint8 state                   # WAITING, DONE or FAILED
string message                # for a person to read: how long it took, or why there is no answer

# Its path from the start to the goal of the trajectory that was edited, in the room as it was then, as
# generateTraj.srv answers with one: each point's positions are [x, y] in Vicon metres, its time_from_start the
# metres along the path so far. No points while there is none. It is for drawing: the robot is not sent it.
trajectory_msgs/JointTrajectory trajectory

# True: a stand-in, not the method's answer (Astra and Qwen until each is connected): the same distance all
# round every obstacle, whatever the corrections say, and a path that keeps it. DONE, so that it is drawn as an
# answer will be; show that it is a placeholder.
bool placeholder
