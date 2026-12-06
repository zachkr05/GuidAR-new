geometry_msgs/Transform transform
float32 radius
float32 sigma
float32 amplitude
string id
# The boundary kept round it on SCULPT's robot's page (the person's margin): its 8 dots, dot k at
# k * 45 degrees counter-clockwise from the thing's front; both empty while none is kept for its kind.
float32[] margin                     # how far each dot is out from its footprint, metres
geometry_msgs/Point[] margin_points  # where each dot is: Vicon metres, the world frame, z 0 (the floor)
