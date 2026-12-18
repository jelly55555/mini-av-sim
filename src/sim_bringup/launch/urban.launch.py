"""启动城市路网富场景的实时 ROS/RViz 闭环。

用法：
  ros2 launch sim_bringup urban.launch.py
  ros2 launch sim_bringup urban.launch.py rviz:=false
  ros2 launch sim_bringup urban.launch.py scenario_file:=/abs/path.yaml

节点：
  robot_state_publisher  车辆 URDF/网格
  sim_urban              一个节点内运行城市闭环，并发布 odom/TF/感知/规划/标记
  rviz2                  rviz:=true 时打开城市路网视图

城市路网使用单节点闭环；节点内部复用同一套目标级感知、PurePursuit
控制器和运动学自行车模型，数值仍然可由 headless 回归验证。
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    sim_core_share = get_package_share_directory("sim_core")
    vehicle_share = get_package_share_directory("sim_vehicle_description")
    bringup_share = get_package_share_directory("sim_bringup")

    default_scenario = os.path.join(
        sim_core_share, "config", "scenario_urban_network.yaml"
    )
    default_vehicle = os.path.join(
        sim_core_share, "config", "vehicle_info.param.yaml"
    )
    xacro_file = os.path.join(vehicle_share, "urdf", "vehicle.urdf.xacro")
    rviz_config = os.path.join(bringup_share, "rviz", "urban.rviz")

    declare_arguments = [
        DeclareLaunchArgument(
            "rviz",
            default_value="true",
            description="是否启动 RViz（false 时只运行城市路网节点）",
        ),
        DeclareLaunchArgument(
            "scenario_file",
            default_value=default_scenario,
            description="城市路网场景 YAML",
        ),
        DeclareLaunchArgument(
            "vehicle_file",
            default_value=default_vehicle,
            description="车辆参数 YAML",
        ),
    ]

    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", xacro_file]), value_type=str
    )
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": robot_description,
                "use_sim_time": False,
            }
        ],
    )
    urban = Node(
        package="sim_ros",
        executable="sim_urban",
        name="sim_urban",
        output="screen",
        parameters=[
            {"scenario_file": LaunchConfiguration("scenario_file")},
            {"vehicle_file": LaunchConfiguration("vehicle_file")},
        ],
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )
    return LaunchDescription(
        declare_arguments + [robot_state_publisher, urban, rviz]
    )
