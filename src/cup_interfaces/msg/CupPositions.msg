# Position of each cup, one field per cup color.
# x and y are the center of the cup's lip, in the robot base_link frame, in
# meters. The planner does not use z: it works from the measured cup height.
# A cup that was not seen has NaN in x, y and z.
#
# The field names here are the single source of truth for the color list:
# the planner reads them at runtime, and recipes.yaml may only use these names.

geometry_msgs/Vector3 red
geometry_msgs/Vector3 green
geometry_msgs/Vector3 blue
geometry_msgs/Vector3 yellow
geometry_msgs/Vector3 purple
