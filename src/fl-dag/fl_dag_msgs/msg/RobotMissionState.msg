uint8 INITIALIZING=0
uint8 EXPLORING=1
uint8 EXPLORATION_COMPLETE=2
uint8 RETURNING=3
uint8 RETURNED=4
uint8 RETURN_FAILED=5

string run_id
string robot_id
builtin_interfaces/Time timestamp
uint8 state
geometry_msgs/PoseStamped initial_pose
float64 distance_to_start
uint32 return_attempt
string detail
