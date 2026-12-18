#!/usr/bin/env python3
"""独立的 actor 高频可视化节点。

规划节点在 10Hz 完成触发、让行约束和规划；本节点只接收触发时间表，
在独立的 Python 进程里按更高频率发布 RViz actor Marker 并写 AWSIM
视觉状态文件。这样高频刷新不会被规划回调/全局解释器锁拖慢，同时
RViz 与 AWSIM 3D 仍然读取同一份自研 actor 路径和同一份状态。
"""

from __future__ import annotations

import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time as TimeMsg
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from visualization_msgs.msg import MarkerArray

from .actor_schedule import read_actor_schedule
from .config import load_chain_config
from .lanelet_route import LaneletRouter
from .scenario_actors import ActorManager
from .traffic_signals import SignalScheduler, extract_route_signals
from .visual_bridge import VisualBridgeWriter


class AwsimActorVisualNode(Node):
    def __init__(self) -> None:
        super().__init__("awsim_actor_visual")
        default_share = get_package_share_directory("awsim_chain")
        self.declare_parameter(
            "chain_config_file",
            os.path.join(default_share, "config", "awsim_chain.yaml"),
        )
        config_file = (
            self.get_parameter("chain_config_file")
            .get_parameter_value()
            .string_value
        )
        cfg = load_chain_config(config_file)
        self.chain_config = cfg
        self.actor_update_period_s = cfg.visual_bridge.actor_update_period_s

        router = LaneletRouter(cfg.map.lanelet2_map, cfg.map.mgrs_origin)
        route = router.plan_from_config(
            cfg.route,
            cfg.lane_follow,
            cfg.overtake,
        )
        self.actor_manager = ActorManager(
            cfg.actors,
            router.lanelet_map,
            route.path,
        )
        self.traffic_signals = (
            extract_route_signals(router, route)
            if cfg.traffic_signals.enabled
            else ()
        )
        self.signal_scheduler = (
            SignalScheduler(cfg.traffic_signals, self.traffic_signals)
            if cfg.traffic_signals.enabled
            else None
        )

        self.schedule_path = os.environ.get("AWSIM_CHAIN_ACTOR_SCHEDULE") or ""
        self._activated: set[str] = set()
        self.visual_bridge: VisualBridgeWriter | None = None
        if cfg.visual_bridge.enabled:
            state_path = os.environ.get("AWSIM_CHAIN_VISUAL_STATE")
            if state_path:
                self.visual_bridge = VisualBridgeWriter(state_path)
            else:
                self.get_logger().warning(
                    "visual_bridge 已启用，但未设置 AWSIM_CHAIN_VISUAL_STATE；"
                    "Unity 侧不会收到自研 actor 状态"
                )
        self._visual_bridge_error_logged = False

        self.actor_markers_pub = self.create_publisher(
            MarkerArray, "/awsim_chain/actor_markers", 5
        )
        # 本节点用 wall timer 主动生成视觉位姿，避免 sim-time timer 受
        # ROS 时钟回调调度的限制；位姿时刻仍取 /clock 的最新仿真时间。
        self.sim_time: float | None = None
        self.create_subscription(
            Clock,
            "/clock",
            self._on_clock,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        # 读取累计触发时间表；时间表在规划节点每次有新 actor 触发时原子更新。
        self.schedule_timer = self.create_timer(
            0.02,
            self._on_schedule_timer,
        )
        self.visual_timer = self.create_timer(
            self.actor_update_period_s,
            self._on_visual_timer,
        )
        self.get_logger().info(
            "awsim_actor_visual started: "
            f"actors={len(cfg.actors)}, "
            f"update_period={self.actor_update_period_s:.3f}s, "
            f"schedule={self.schedule_path}, "
            f"visual_bridge={self.visual_bridge is not None}"
        )

    def _on_clock(self, msg: Clock) -> None:
        self.sim_time = (
            float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
        )

    def _on_schedule_timer(self) -> None:
        if not self.schedule_path:
            return
        for actor_id, spawn_time in read_actor_schedule(self.schedule_path):
            if actor_id in self._activated:
                continue
            if self.actor_manager.activate_scheduled_actor(
                actor_id, spawn_time
            ):
                self._activated.add(actor_id)

    def _on_visual_timer(self) -> None:
        if self.sim_time is None:
            return
        sim_time = self.sim_time
        stamp = TimeMsg()
        stamp.sec = int(sim_time)
        stamp.nanosec = int((sim_time - int(sim_time)) * 1e9)
        signal_state: str | None = None
        if self.signal_scheduler is not None and self.traffic_signals:
            signal_state, _ = self.signal_scheduler.phase_and_remaining(sim_time)
        markers = self.actor_manager.markers(sim_time, stamp)
        states = self.actor_manager.visual_actor_states(sim_time)
        self.actor_markers_pub.publish(markers)
        if self.visual_bridge is None:
            self._visual_bridge_error_logged = False
            return
        try:
            self.visual_bridge.write(
                sim_time,
                self.traffic_signals,
                signal_state,
                states,
            )
            self._visual_bridge_error_logged = False
        except Exception as exc:  # noqa: BLE001 - 桥接状态不应让可视化节点退出
            if not self._visual_bridge_error_logged:
                self.get_logger().error(f"写入视觉桥状态失败: {exc}")
                self._visual_bridge_error_logged = True


def main() -> None:
    rclpy.init()
    node = AwsimActorVisualNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.visual_bridge is not None:
            node.visual_bridge.remove()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
