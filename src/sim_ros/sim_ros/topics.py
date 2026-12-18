"""集中定义 ROS 话题名，避免节点与 launch/RViz 配置出现字符串漂移。"""

from __future__ import annotations

# World -> all
ODOM = "/sim/odom"
GROUND_TRUTH_OBJECTS = "/sim/ground_truth/objects"
SIM_STATUS = "/sim/status"
WORLD_MARKERS = "/sim/world/markers"
ACTOR_MARKERS = "/sim/world/actor_markers"

# Control -> world
CONTROL = "/sim/control"

# Perception
PERCEPTION_OBJECTS = "/perception/objects"
PERCEPTION_MARKERS = "/perception/markers"

# Planning
TRAJECTORY = "/planning/trajectory"
PATH = "/planning/trajectory/path"
PLANNING_STATUS = "/planning/status"
PLANNING_MARKERS = "/planning/markers"
GLOBAL_PATH = "/planning/global_path"
