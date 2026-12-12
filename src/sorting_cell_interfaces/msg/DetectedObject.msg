# Object found on the table.

string UNKNOWN=unknown

string RED=red
string GREEN=green
string BLUE=blue
string YELLOW=yellow

string CUBE=cube
string CYLINDER=cylinder

string color
string shape

# Center of the object, with z pointing up. For cubes, x is aligned with a side.
geometry_msgs/Pose pose

# Bounding box in the object frame, in meters.
geometry_msgs/Vector3 size
