# A boundary round one obstacle, as SPOKES dots: one the user drew in the AR app (generateTraj.srv), or one
# a method inferred from their corrections (LabeledBoundaries.msg). It has the same form as the margin SCULPT
# sends the app round each obstacle (ARObstacle.msg's margin and margin_points). Dot k is on spoke k, the ray
# from the obstacle's centre k * 360 / SPOKES (k * 11.25) degrees counter-clockwise from its front. Both
# arrays hold SPOKES entries, entry k for dot k.
uint8 SPOKES=32

string obstacle_id                   # the obstacle it is round: its ARObstacle id (Chair_1, Table_1)
float32[] margin                     # how far each dot is out from the obstacle's footprint, metres
geometry_msgs/Point[] margin_points  # where each dot is: Vicon metres, the world frame, z 0 (the floor)
