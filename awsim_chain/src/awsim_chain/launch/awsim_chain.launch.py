"""启动自建 AWSIM 连通链路。

用法（先完成 scripts/build.sh 且 AWSIM 已启动）：
  ros2 launch awsim_chain awsim_chain.launch.py

默认四个节点（camera_view:=true 时额外启动一个 RViz 窗口）：
  awsim_bridge   AWSIM 定位真值 → /sim/odom；/sim/control → actuation/gear/emergency
  awsim_planning 自研 Lanelet2 A* + 车道跟随轨迹
  awsim_actor_visual 独立进程高频发布 actor 位姿/视觉桥状态
                     （wall timer + 最新 /clock，避免 sim-time timer 调度瓶颈）
  awsim_control  自研 pure pursuit 控制器

RViz 中显示 AWSIM 相机图像、Shinjuku Lanelet2 地图、自研路线/轨迹和自车
Marker；这些仅用于观察，不参与规划/控制，也不接感知。
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory("awsim_chain")
    default_config = os.path.join(share, "config", "awsim_chain.yaml")
    camera_rviz_config = os.path.join(share, "rviz", "awsim_camera.rviz")
    default_vehicle = os.path.join(
        get_package_share_directory("sim_core"), "config", "vehicle_info.param.yaml"
    )

    arguments = [
        DeclareLaunchArgument(
            "chain_config_file",
            default_value=default_config,
            description="自建 AWSIM 链路 YAML",
        ),
        DeclareLaunchArgument(
            "vehicle_file",
            default_value=default_vehicle,
            description="车辆几何 YAML（复用主工程 sim_core 的车辆描述）",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            description="AWSIM /clock 为仿真时间源，必须为 true",
        ),
        DeclareLaunchArgument(
            "camera_view",
            default_value="false",
            description="是否启动 RViz，显示 AWSIM 相机 + 地图/路线/信号/场景参与者（不接感知）",
        ),
    ]

    use_sim_time = ParameterValue(
        LaunchConfiguration("use_sim_time"), value_type=bool
    )
    chain_common = {
        "chain_config_file": LaunchConfiguration("chain_config_file"),
        "use_sim_time": use_sim_time,
    }

    bridge = Node(
        package="awsim_chain",
        executable="awsim_bridge",
        name="awsim_bridge",
        output="screen",
        parameters=[chain_common],
    )
    planning = Node(
        package="awsim_chain",
        executable="awsim_planning",
        name="awsim_planning",
        output="screen",
        parameters=[chain_common],
    )
    actor_visual = Node(
        package="awsim_chain",
        executable="awsim_actor_visual",
        name="awsim_actor_visual",
        output="screen",
        parameters=[
            {
                "chain_config_file": LaunchConfiguration("chain_config_file"),
                # 可视化节点用 wall timer 自主刷新，但位姿时刻取 /clock。
                "use_sim_time": False,
            }
        ],
    )
    control = Node(
        package="awsim_chain",
        executable="awsim_control",
        name="awsim_control",
        output="screen",
        parameters=[
            chain_common,
            {"vehicle_file": LaunchConfiguration("vehicle_file")},
        ],
    )
    camera_rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="awsim_camera_rviz",
        output="screen",
        arguments=["-d", camera_rviz_config],
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(LaunchConfiguration("camera_view")),
    )

    return LaunchDescription(
        arguments + [bridge, planning, actor_visual, control, camera_rviz]
    )
