# world 节点发布的仿真级状态。
std_msgs/Header header
string phase                  # RUNNING | GOAL_REACHED | COLLISION
float64 sim_time
float64 ego_s
float64 ego_speed
uint32 lap
bool goal_reached
bool collision
bool pedestrian_triggered
