#!/usr/bin/env python3
"""自建 AWSIM I/O 桥：自研控制 ⇄ AWSIM 的接口边界。

上行（AWSIM → 自研）：
  /awsim/ground_truth/localization/kinematic_state (nav_msgs/Odometry,
  BEST_EFFORT) → 改成 /sim/odom、广播 map→base_link TF。

下行（自研 → AWSIM）：
  /sim/control (自研加速度/前轮转角) → 
    /control/command/actuation_cmd (tier4_vehicle_msgs/ActuationCommandStamped)
    /control/command/control_cmd (autoware_control_msgs/Control)
  /control/command/gear_cmd → DRIVE
  /control/command/emergency_cmd → 非紧急

重要实测结论：
  - 在 AWSIM Labs v1.6.1 中，/control/command/control_cmd 单独发纵向指令
    不会让车动，/control/command/actuation_cmd 单独发 accel/brake 会让车
    纵向运动，但其 steer_cmd 不改变转向状态；
  - 实测转向来自 /control/command/control_cmd 的 lateral.steering_tire_angle；
  - 因此桥接层同时发送两个接口：actuation_cmd 负责油门/制动，control_cmd
    负责转向，gear_cmd/emergency_cmd 负责档位与紧急状态；
  - 官方完整链路把 control_cmd 与 actuation_cmd 分由不同 Autoware 节点
    发布；本链路不启动这些节点，由本桥一次性完成；
  - 不依赖 Autoware vehicle interface / raw_vehicle_cmd_converter 节点；
  - 加速度 → 油门/制动踏板的标定是本桥自研车辆接口的一部分。外层自研
    控制器仍通过速度反馈闭环修正踏板与真实加速度之间的偏差。

安全边界：
  - 超过 command_timeout 没有新控制指令时，桥主动施加制动；
  - 油门/制动/转角均在此按配置做最后一项限幅；
  - 不实现倒车与档位切换策略（固定 DRIVE）。
"""

from __future__ import annotations

import os
from copy import deepcopy

import rclpy
from ament_index_python.packages import get_package_share_directory
from autoware_control_msgs.msg import Control as ControlCmd
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sim_msgs.msg import ControlCommand as ControlCommandMsg
from tf2_ros import TransformBroadcaster
from tier4_vehicle_msgs.msg import (
    ActuationCommandStamped,
    VehicleEmergencyStamped,
)
from autoware_vehicle_msgs.msg import GearCommand

from sim_core.types import ControlCommand

from .config import AwsimIoConfig, load_chain_config
from .conversions import make_tf, yaw_from_quaternion


class AwsimBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("awsim_bridge")
        default_share = get_package_share_directory("awsim_chain")
        self.declare_parameter(
            "chain_config_file", os.path.join(default_share, "config", "awsim_chain.yaml")
        )
        config_file = self.get_parameter("chain_config_file").get_parameter_value().string_value
        self.chain_config = load_chain_config(config_file)
        self.io: AwsimIoConfig = self.chain_config.awsim
        self.control_timeout_ns = int(
            self.io.command_timeout * 1e9
        )

        self.latest_control: ControlCommand | None = None
        self.latest_control_stamp = None
        self.have_odom = False
        self._step_count = 0
        self._last_gear_log_second = -1.0

        localization_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        gear_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            Odometry,
            self.io.localization_topic,
            self._on_localization,
            localization_qos,
        )
        self.create_subscription(
            ControlCommandMsg,
            self.io.internal_control_topic,
            self._on_control,
            10,
        )
        self.odom_pub = self.create_publisher(
            Odometry, self.io.internal_odom_topic, 10
        )
        self.actuation_pub = self.create_publisher(
            ActuationCommandStamped, self.io.actuation_topic, 10
        )
        self.control_cmd_pub = self.create_publisher(
            ControlCmd, self.io.control_cmd_topic, gear_qos
        )
        self.gear_pub = self.create_publisher(GearCommand, self.io.gear_topic, gear_qos)
        self.emergency_pub = self.create_publisher(
            VehicleEmergencyStamped, self.io.emergency_topic, gear_qos
        )
        self.tf_broadcaster = TransformBroadcaster(self)

        self.timer = self.create_timer(
            self.chain_config.simulation.dt, self._on_timer
        )
        self.get_logger().info(
            "awsim_bridge started: "
            f"{self.io.localization_topic} -> {self.io.internal_odom_topic}, "
            f"{self.io.internal_control_topic} -> {self.io.actuation_topic} + "
            f"{self.io.control_cmd_topic}; "
            f"accel_gain={self.io.accel_gain}, brake_gain={self.io.brake_gain}"
        )

    # ------------------------------------------------------------------
    # 上行：AWSIM → 自研
    # ------------------------------------------------------------------
    def _on_localization(self, msg: Odometry) -> None:
        stamp = msg.header.stamp
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "map"
        odom.child_frame_id = "base_link"
        odom.pose = deepcopy(msg.pose)
        odom.twist = deepcopy(msg.twist)
        self.odom_pub.publish(odom)
        self.tf_broadcaster.sendTransform(
            make_tf(stamp, msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)
        )
        self.have_odom = True

    # ------------------------------------------------------------------
    # 下行：自研 → AWSIM
    # ------------------------------------------------------------------
    def _on_control(self, msg: ControlCommandMsg) -> None:
        self.latest_control = ControlCommand(
            acceleration=float(msg.acceleration),
            steering_angle=float(msg.steering_angle),
            target_velocity=float(msg.target_velocity),
        )
        self.latest_control_stamp = self.get_clock().now()

    def _control_fresh(self, now) -> bool:
        if self.latest_control is None or self.latest_control_stamp is None:
            return False
        age_ns = (now - self.latest_control_stamp).nanoseconds
        return age_ns <= self.control_timeout_ns

    def _pedals(self, command: ControlCommand | None) -> tuple[float, float, float]:
        """加速度指令 → (accel_cmd, brake_cmd, steer_cmd)。

        这里的 gain 是初始标定：accel_cmd=0.35 在 AWSIM 上约产生 0.5m/s²
        的初始加速度。后续可通过 /sim/control 的速度反馈闭环修正。
        """
        if command is None:
            return 0.0, 0.35, 0.0
        accel = float(command.acceleration)
        steer = max(-self.io.max_steering, min(self.io.max_steering, command.steering_angle))
        if accel > 0.02:
            return (
                min(self.io.max_accel_pedal, accel / self.io.accel_gain),
                0.0,
                steer,
            )
        if accel < -0.02:
            return (
                0.0,
                min(self.io.max_brake_pedal, -accel / self.io.brake_gain),
                steer,
            )
        return 0.0, 0.0, steer

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        stamp = now.to_msg()
        fresh = self._control_fresh(now)
        command = self.latest_control if fresh else None
        accel_cmd, brake_cmd, steer_cmd = self._pedals(command)

        actuation = ActuationCommandStamped()
        actuation.header.stamp = stamp
        actuation.header.frame_id = "map"
        actuation.actuation.accel_cmd = float(accel_cmd)
        actuation.actuation.brake_cmd = float(brake_cmd)
        actuation.actuation.steer_cmd = float(steer_cmd)
        self.actuation_pub.publish(actuation)

        # AWSIM v1.6.1 的 VPP 集成只从 actuation_cmd 读取油门/制动，
        # 转向来自 /control/command/control_cmd（实测 steer_cmd 不会改变
        # /vehicle/status/steering_status）。因此这里同时发送 Control。
        control_cmd = ControlCmd()
        control_cmd.stamp = stamp
        control_cmd.control_time = stamp
        control_cmd.lateral.stamp = stamp
        control_cmd.lateral.control_time = stamp
        control_cmd.lateral.steering_tire_angle = float(steer_cmd)
        control_cmd.longitudinal.stamp = stamp
        control_cmd.longitudinal.control_time = stamp
        control_cmd.longitudinal.velocity = float(
            command.target_velocity if command is not None else 0.0
        )
        control_cmd.longitudinal.acceleration = float(
            command.acceleration if command is not None else -1.0
        )
        control_cmd.longitudinal.is_defined_acceleration = True
        self.control_cmd_pub.publish(control_cmd)

        if self._step_count % 5 == 0:
            gear = GearCommand()
            gear.stamp = stamp
            gear.command = GearCommand.DRIVE
            self.gear_pub.publish(gear)

            emergency = VehicleEmergencyStamped()
            emergency.stamp = stamp
            emergency.emergency = False
            self.emergency_pub.publish(emergency)

        if self._step_count % 25 == 0 and not self.have_odom:
            self.get_logger().warn(
                f"waiting for AWSIM localization on {self.io.localization_topic}"
            )
        if self._step_count % 25 == 0:
            now_sec = now.nanoseconds / 1e9
            if self.latest_control is None and now_sec - self._last_gear_log_second > 2.0:
                self._last_gear_log_second = now_sec
                self.get_logger().info("no control command yet: holding brake")
        self._step_count += 1


def main() -> None:
    rclpy.init()
    node = AwsimBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
