#!/usr/bin/env python3
"""AWSIM 链路中的自研规划节点。

启动时：
  1. 用自研 A* 在 Lanelet2 路由图上找 start_lanelet → goal_lanelet；
  2. 把 lanelet 中心线转为 ReferencePath。

运行时：
  - 订阅 /sim/odom（由自建 AWSIM 桥转发的 AWSIM 定位真值）；
  - 10Hz 计算速度包络、终点停车与车道跟随轨迹；
  - 生成 actor 触发时间表，由独立 awsim_actor_visual 节点做高频可视化；
  - 用目标级感知仿真跟踪脚本 actor，行人让行只使用感知到的目标；
  - 复用主工程的 sim_msgs 接口发布 /planning/trajectory、/planning/status；
  - 自研信号相位/actor 状态由 awsim_actor_visual 写入视觉桥 JSON，
    供 AWSIM 内 AwsimChainBridge 严格同步 3D 场景。

这不是 Autoware planning 的包装：地图读取、A*、ReferencePath、速度包络、
轨迹都在本项目和 sim_core 中实现。
"""

from __future__ import annotations

import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sim_msgs.msg import (
    PlanningStatus,
    Trajectory as TrajectoryMsg,
)
from tier4_simulation_msgs.msg import DummyObject
from visualization_msgs.msg import MarkerArray

from sim_core.perception import ObjectPerception
from sim_core.types import EgoState

from .config import load_chain_config
from .actor_schedule import ActorScheduleWriter
from .conversions import odom_to_ego, trajectory_to_msg
from .lane_follow_planner import LaneFollowPlanner, StopConstraint
from .lanelet_route import LaneletRouter
from .map_markers import (
    build_lanelet_map_markers,
    build_planning_markers,
    refresh_marker_stamp,
)
from .perception_markers import build_perception_markers
from .scenario_actors import ActorManager
from .traffic_signals import (
    SignalScheduler,
    build_signal_markers,
    extract_route_signals,
)


class AwsimPlanningNode(Node):
    def __init__(self) -> None:
        super().__init__("awsim_planning")
        default_share = get_package_share_directory("awsim_chain")
        self.declare_parameter(
            "chain_config_file", os.path.join(default_share, "config", "awsim_chain.yaml")
        )
        config_file = self.get_parameter("chain_config_file").get_parameter_value().string_value
        self.chain_config = load_chain_config(config_file)
        cfg = self.chain_config

        router = LaneletRouter(cfg.map.lanelet2_map, cfg.map.mgrs_origin)
        self.route = router.plan_from_config(
            cfg.route,
            cfg.lane_follow,
            cfg.overtake,
        )
        self.planner = LaneFollowPlanner(self.route.path, cfg.lane_follow)
        self.router = router
        self.traffic_signals = (
            extract_route_signals(router, self.route)
            if cfg.traffic_signals.enabled
            else ()
        )
        self.signal_scheduler = (
            SignalScheduler(cfg.traffic_signals, self.traffic_signals)
            if cfg.traffic_signals.enabled
            else None
        )
        self.actor_manager = ActorManager(
            cfg.actors, router.lanelet_map, self.route.path
        )
        self.perception = ObjectPerception(cfg.sensor)
        self.last_tracks = []
        self._last_perceived_ids: tuple[str, ...] = ()
        schedule_path = os.environ.get("AWSIM_CHAIN_ACTOR_SCHEDULE")
        if not schedule_path:
            state_path = os.environ.get("AWSIM_CHAIN_VISUAL_STATE")
            if state_path:
                schedule_path = os.path.join(
                    os.path.dirname(state_path),
                    "awsim_actor_schedule.json",
                )
        self.actor_schedule = (
            ActorScheduleWriter(schedule_path) if schedule_path else None
        )
        self._written_actor_schedule: list[tuple[str, float]] = []
        if self.actor_schedule is None:
            self.get_logger().warning(
                "未设置 AWSIM_CHAIN_ACTOR_SCHEDULE；独立 actor 可视化节点"
                "将收不到触发事件"
            )
        else:
            # 清掉上一轮残留；后续只在触发集合变化时原子更新。
            self.actor_schedule.write([])

        self.ego: EgoState | None = None
        self.last_behavior: str | None = None
        self.last_signal_state: str | None = None
        self._marker_tick = 0

        self.create_subscription(
            Odometry, cfg.awsim.internal_odom_topic, self._on_odom, 20
        )
        self.trajectory_pub = self.create_publisher(
            TrajectoryMsg, "/planning/trajectory", 10
        )
        self.status_pub = self.create_publisher(
            PlanningStatus, "/planning/status", 10
        )
        self.map_markers_pub = self.create_publisher(
            MarkerArray, "/awsim_chain/map_markers", 5
        )
        self.planning_markers_pub = self.create_publisher(
            MarkerArray, "/awsim_chain/planning_markers", 5
        )
        self.signal_markers_pub = self.create_publisher(
            MarkerArray, "/awsim_chain/signal_markers", 5
        )
        self.perception_markers_pub = self.create_publisher(
            MarkerArray, "/awsim_chain/perception_markers", 5
        )
        self.dummy_object_pub = None
        if cfg.visual_bridge.publish_dummy_objects:
            self.dummy_object_pub = self.create_publisher(
                DummyObject, "/simulation/dummy_perception_publisher/object_info", 10
            )
        self.map_markers = build_lanelet_map_markers(
            self.router.lanelet_map,
            self.route.lanelet_ids,
            self.get_clock().now().to_msg(),
        )
        self.timer = self.create_timer(
            cfg.simulation.planning_period,
            self._on_timer,
        )

        path = self.route.path
        self.get_logger().info(
            "awsim_planning started: "
            f"lanelets={self.route.lanelet_ids}, path_length={self.route.length:.2f}m, "
            f"A*_expansions={self.route.expansions}, "
            f"map_speed_limit_min={self.route.map_speed_limit_mps}, "
            f"target_speed_max={path.base_speed_limit.max():.2f}m/s, "
            f"samples={len(path.s)}, kappa=[{path.kappa.min():.3f},{path.kappa.max():.3f}]"
        )
        if self.traffic_signals:
            self.get_logger().info(
                "traffic signals on route: "
                + ", ".join(
                    f"id={signal.signal_id}@s={signal.stop_s:.2f}m"
                    for signal in self.traffic_signals
                )
            )
        if cfg.overtake.enabled:
            self.get_logger().info(
                "overtake enabled: "
                f"lead={cfg.overtake.lead_actor_id}, "
                f"out=[{cfg.overtake.out_start_s:.1f},"
                f"{cfg.overtake.out_end_s:.1f}], "
                f"return=[{cfg.overtake.return_start_s:.1f},"
                f"{cfg.overtake.return_end_s:.1f}]"
            )
        elif cfg.traffic_signals.enabled:
            self.get_logger().warning("traffic_signals 已启用，但路线 lanelet 未找到交通灯")
        if cfg.actors:
            self.get_logger().info(
            "scenario actors: "
                + ", ".join(
                    f"{actor.id}@{actor.lanelet_id}/{actor.trigger}"
                    for actor in cfg.actors
                )
            )
        self.get_logger().info(
            "target-level perception enabled: "
            f"range={cfg.sensor.max_range:.1f}m, "
            f"fov={cfg.sensor.horizontal_fov_deg:.0f}deg, "
            f"detection_probability={cfg.sensor.detection_probability:.2f}, "
            f"position_sigma={cfg.sensor.position_sigma:.2f}m"
        )
        self.get_logger().info(
            f"visual_bridge enabled={cfg.visual_bridge.enabled}, "
            f"actor_schedule="
            f"{'' if self.actor_schedule is None else self.actor_schedule.path}, "
            f"dummy_objects={cfg.visual_bridge.publish_dummy_objects}"
        )

    def _write_actor_schedule(self) -> None:
        if self.actor_schedule is None:
            return
        entries = self.actor_manager.triggered_schedule()
        if entries == self._written_actor_schedule:
            return
        self.actor_schedule.write(entries)
        self._written_actor_schedule = entries

    def _on_odom(self, msg: Odometry) -> None:
        self.ego = odom_to_ego(msg)

    def _on_timer(self) -> None:
        if self.ego is None:
            return
        stamp = self.get_clock().now().to_msg()
        sim_time = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        self.planner.update_progress(self.ego)
        stop_constraints: tuple[StopConstraint, ...] = ()
        signal_state: str | None = None
        signal_remaining: float | None = None
        if self.signal_scheduler is not None and self.traffic_signals:
            signal_state, signal_remaining = (
                self.signal_scheduler.phase_and_remaining(sim_time)
            )
            signal_stops = self.signal_scheduler.active_stops(
                sim_time,
                self.planner.progress_s,
                self.ego.velocity,
                self.chain_config.lane_follow.plan_decel,
            )
            stop_constraints = tuple(
                StopConstraint(
                    stop_s=stop.stop_s,
                    behavior="STOP_SIGNAL",
                    reason=stop.reason,
                )
                for stop in signal_stops
            )
        actor_messages, actor_events = self.actor_manager.update(
            sim_time,
            self.planner.progress_s,
            signal_state,
            signal_remaining,
            stamp,
        )
        self._write_actor_schedule()
        if self.dummy_object_pub is not None:
            for message in actor_messages:
                self.dummy_object_pub.publish(message)
        for event in actor_events:
            if self.dummy_object_pub is None and "DummyObject" in event:
                continue
            self.get_logger().info(event)
        # 目标级感知：先用脚本 actor 的世界状态生成带噪声观测并跟踪，
        # 后续让行停止线只允许被感知到的 actor 触发。
        self.last_tracks = self.perception.update(
            self.chain_config.simulation.planning_period,
            self.actor_manager.object_states(sim_time),
            self.ego.x,
            self.ego.y,
            self.ego.yaw,
        )
        perceived_ids = {track.id for track in self.last_tracks}
        track_ids = tuple(sorted(perceived_ids))
        if track_ids != self._last_perceived_ids:
            self._last_perceived_ids = track_ids
            self.get_logger().info(
                "perception tracks: "
                + (", ".join(track_ids) if track_ids else "(none)")
            )
        actor_stops = self.actor_manager.stop_constraints(perceived_ids)
        if actor_stops:
            stop_constraints = tuple(
                list(stop_constraints)
                + [
                    StopConstraint(
                        stop_s=stop.stop_s,
                        behavior=stop.behavior,
                        reason=stop.reason,
                    )
                    for stop in actor_stops
                ]
            )
        plan = self.planner.plan(self.ego, stop_constraints)

        trajectory_msg = trajectory_to_msg(plan.trajectory, stamp)
        self.trajectory_pub.publish(trajectory_msg)

        status = PlanningStatus()
        status.header.stamp = stamp
        status.header.frame_id = "map"
        status.behavior = plan.behavior
        status.reason = plan.reason
        status.progress_s = float(plan.progress_s)
        status.target_velocity = float(plan.target_velocity)
        status.yield_pedestrian = bool(plan.yield_pedestrian)
        status.stop_active = plan.stop_s is not None
        status.stop_s = 0.0 if plan.stop_s is None else float(plan.stop_s)
        self.status_pub.publish(status)

        self.planning_markers_pub.publish(
            build_planning_markers(
                self.route, plan.trajectory, self.ego, stamp
            )
        )
        self.perception_markers_pub.publish(
            build_perception_markers(self.last_tracks, stamp)
        )
        if self._marker_tick % 10 == 0:
            refresh_marker_stamp(self.map_markers, stamp)
            self.map_markers_pub.publish(self.map_markers)
        self._marker_tick += 1
        if signal_state is not None:
            self.signal_markers_pub.publish(
                build_signal_markers(self.traffic_signals, signal_state, stamp)
            )
            if signal_state != self.last_signal_state:
                self.last_signal_state = signal_state
                self.get_logger().info(f"traffic signal state -> {signal_state}")
        if plan.behavior != self.last_behavior:
            self.get_logger().info(
                f"behavior -> {plan.behavior}: {plan.reason} "
                f"(progress={plan.progress_s:.1f}/{self.planner.goal_s:.1f}m, "
                f"v={self.ego.velocity:.2f}m/s)"
            )
            self.last_behavior = plan.behavior

def main() -> None:
    rclpy.init()
    node = AwsimPlanningNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
