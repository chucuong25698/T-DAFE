uint8 OBSERVED=0
uint8 INVALIDATED=1

std_msgs/Header header
string robot_id
string frontier_id
string detector_local_id
uint8 observation_type
geometry_msgs/Point centroid
geometry_msgs/Point[] boundary
float32 size_m
float32 information_gain
float32 detector_cost
float32 confidence
bool ambiguous
