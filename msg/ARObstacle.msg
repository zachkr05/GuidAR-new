geometry_msgs/Transform transform
float32 radius
float32 sigma
float32 amplitude
string id
# The margin SCULPT's model has learned round its kind (the robot's page's newest read), as N dots:
# dot k at k * 360 / N degrees counter-clockwise from the thing's front. N is the arrays' length, the
# same for both: 32 from a run made at 128 x 32, 8 from one made at 32 x 8 or with vicon_scene.py's
# --margin-dots 8 (8 was always sent until 2026-12-10). Both empty while none is learned for its kind.
float32[] margin                     # how far each dot is out from its footprint, metres
geometry_msgs/Point[] margin_points  # where each dot is: Vicon metres, the world frame, z 0 (the floor)
# The thing itself: its footprint on the floor, which no path may cross. Its corners in order round it
# (a rectangle: 4 of them, counter-clockwise seen from above, starting at its front left), Vicon metres,
# the world frame, z 0 (the floor). It is the rectangle SCULPT plans the robot's path round (the thing's
# size and facing as ros/vicon_scene.py has them: --size, --yaw-offset), so it can stand a little off
# what `transform` alone would give. Empty from a sender that does not know it.
geometry_msgs/Point[] footprint
