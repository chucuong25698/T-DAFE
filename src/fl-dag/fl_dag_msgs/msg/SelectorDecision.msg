uint8 SELECTED=0
uint8 STARTED=1
uint8 COMPLETED=2
uint8 FAILED=3
uint8 RELEASED=4
uint8 CANCELLED_STALE=5

string robot_id
builtin_interfaces/Time timestamp
uint8 decision_type
string frontier_id
geometry_msgs/PoseStamped goal_pose
string cause_event_id
string cause_block_id
string detail
