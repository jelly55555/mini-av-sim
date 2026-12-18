#!/usr/bin/env python3
"""AWSIM 链路中的自研控制节点。

复用主工程 `sim_core.controller.PurePursuitController`（纯跟踪 + 速度
前馈/反馈），从 `/planning/trajectory` 与 `/sim/odom` 计算加速度和前轮转角，
发布 `/sim/control`。自建 bridge 再把它转为 AWSIM 的 actuation_cmd。

该节点没有引入 Autoware control / vehicle_cmd_gate / raw_vehicle_cmd_converter。
"""

from __future__ import annotations

import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sim_msgs.msg import (
    ControlCommand as ControlCommandMsg,
    Trajectory as TrajectoryMsg,
)

from sim_core.controller import PurePursuitController
from sim_core.types import ControlCommand, EgoState, Trajectory, VehicleParams

from .config import load_chain_config
from .conversions import (
    control_to_msg,
    odom_to_ego,
    trajectory_from_msg,
)


class AwsimControlNode(Node):
    def __init__(self) -> None:
        super().__init__("awsim_control")
        default_share = get_package_share_directory("awsim_chain")
        self.declare_parameter(
            "chain_config_file", os.path.join(default_share, "config", "awsim_chain.yaml")
        )
        self.declare_parameter("vehicle_file", "")
        config_file = self.get_parameter("chain_config_file").get_parameter_value().string_value
        vehicle_file = self.get_parameter("vehicle_file").get_parameter_value().string_value
        self.chain_config = load_chain_config(config_file)
        if not vehicle_file:
            vehicle_file = os.path.join(
                get_package_share_directory("sim_core"), "config", "vehicle_info.param.yaml"
            )
        self.vehicle = VehicleParams.from_yaml(vehicle_file)
        self.controller = PurePursuitController(
            self.vehicle,
            self.chain_config.controller,
            self.chain_config.simulation,
        )

        self.ego: EgoState | None = None
        self.trajectory = Trajectory()
        self.create_subscription(
            Odometry, self.chain_config.awsim.internal_odom_topic, self._on_odom, 20
        )
        self.create_subscription(
            TrajectoryMsg, "/planning/trajectory", self._on_trajectory, 10
        )
        self.control_pub = self.create_publisher(
            ControlCommandMsg, self.chain_config.awsim.internal_control_topic, 10
        )
        self.timer = self.create_timer(
            self.chain_config.simulation.dt, self._on_timer
        )
        self.get_logger().info(
            "awsim_control started: "
            f"lookahead=({self.chain_config.controller.lookahead_time}*v, "
            f"{self.chain_config.controller.lookahead_min}..{self.chain_config.controller.lookahead_max})"
        )

    def _on_odom(self, msg: Odometry) -> None:
        self.ego = odom_to_ego(msg)

    def _on_trajectory(self, msg: TrajectoryMsg) -> None:
        self.trajectory = trajectory_from_msg(msg)

    def _on_timer(self) -> None:
        if self.ego is None:
            return
        command: ControlCommand = self.controller.compute(self.trajectory, self.ego)
        stamp = self.get_clock().now().to_msg()
        self.control_pub.publish(control_to_msg(command, stamp))


def main() -> None:
    rclpy.init()
    node = AwsimControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
