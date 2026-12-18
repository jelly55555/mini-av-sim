# 一个交通参与者或感知目标（车辆/行人）。
# 坐标系为 header.frame_id（本工程固定为 map）。
std_msgs/Header header
string id
string classification          # vehicle | pedestrian | unknown
geometry_msgs/Pose pose        # 目标几何中心位姿
geometry_msgs/Twist twist      # 世界系速度；linear.x/y 为速度分量
geometry_msgs/Vector3 dimensions  # x=length, y=width, z=height [m]
float32 confidence
