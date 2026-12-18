# 规划器当前行为状态与目标速度。
std_msgs/Header header
string behavior               # DRIVE | LANE_CHANGE_AVOIDANCE | STOP_SIGNAL | YIELD_UNSIGNALIZED | YIELD_PEDESTRIAN | STOP_GOAL | GOAL_REACHED
string reason
float64 progress_s
float64 target_velocity
bool yield_pedestrian
bool stop_active
float64 stop_s
