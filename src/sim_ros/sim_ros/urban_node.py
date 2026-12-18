#!/usr/bin/env python3
"""sim_urban 节点：城市路网闭环与 RViz 实时显示。

用途：
  - 在一个 ROS 节点里运行 ``sim_core.urban.UrbanClosedLoopSimulator``；
  - 发布 odom/TF、真值/感知目标、规划轨迹/状态、世界/规划 Marker；
  - 让 ``ros2 launch sim_bringup urban.launch.py`` 在 RViz 中实时看到车在
    城市路网（信号灯、绕行支线、无信号路口、横道行人）中行驶。

为什么单独成节点：
  - 旧 ``sim_world/sim_perception/sim_planning/sim_control`` 对旧环线场景
    （StadiumRoad / WorldModel / LocalPlanner）强耦合；为了不破坏旧回归，
    城市子包使用自己的闭环调度器和 Marker；这里只做 ROS 消息适配。
  - 单节点在内部直接复用旧感知、控制器与动力学，保证 RViz 显示和 headless
    数值回归使用同一套行为。

使用：
  ros2 launch sim_bringup urban.launch.py             # RViz 实时观察
  ros2 launch sim_bringup urban.launch.py rviz:=false # 只跑节点
"""

from __future__ import annotations

import math
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sim_msgs.msg import (
    ControlCommand as ControlCommandMsg,
    ObjectArray,
    PlanningStatus,
    SimulationStatus,
    Trajectory as TrajectoryMsg,
)
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import MarkerArray

from sim_core.types import VehicleParams
from sim_core.urban.scenario import build_urban_scene, load_urban_scenario
from sim_core.urban.simulator import UrbanClosedLoopSimulator

from . import topics
from .conversions import (
    control_command_to_msg,
    make_tf_map_to_base_link,
    object_to_msg,
    quaternion_from_yaw,
    trajectory_to_msg,
)
from .markers import perception_markers
from .urban_markers import (
    urban_actor_markers,
    urban_planning_markers,
    urban_road_markers,
)


class SimUrbanNode(Node):
    def __init__(self) -> None:
        super().__init__("sim_urban")
        default_share = get_package_share_directory("sim_core")
        self.declare_parameter(
            "scenario_file",
            os.path.join(default_share, "config", "scenario_urban_network.yaml"),
        )
        self.declare_parameter(
            "vehicle_file",
            os.path.join(default_share, "config", "vehicle_info.param.yaml"),
        )
        scenario_file = self.get_parameter("scenario_file").get_parameter_value().string_value
        vehicle_file = self.get_parameter("vehicle_file").get_parameter_value().string_value

        self.scenario = load_urban_scenario(scenario_file)
        self.vehicle = VehicleParams.from_yaml(vehicle_file)
        self.scene = build_urban_scene(self.scenario, self.vehicle)
        self.sim = UrbanClosedLoopSimulator(self.scene, self.vehicle)
        self.dt = float(self.scenario.simulation.dt)
        self.marker_period = max(1, int(round(self.scenario.simulation.log_period / self.dt)))
        self.perception_period = max(
            1, int(round(self.scenario.simulation.perception_period / self.dt))
        )
        self.path_period = max(1, int(round(1.0 / self.dt)))
        self.tick = 0
        self._previous_phase = self.sim.phase
        self._event_cursor = 0

        self.odom_pub = self.create_publisher(Odometry, topics.ODOM, 10)
        self.truth_pub = self.create_publisher(
            ObjectArray, topics.GROUND_TRUTH_OBJECTS, 10
        )
        self.control_pub = self.create_publisher(
            ControlCommandMsg, topics.CONTROL, 10
        )
        self.status_pub = self.create_publisher(
            SimulationStatus, topics.SIM_STATUS, 5
        )
        static_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.world_markers_pub = self.create_publisher(
            MarkerArray, topics.WORLD_MARKERS, static_qos
        )
        self.actor_markers_pub = self.create_publisher(
            MarkerArray, topics.ACTOR_MARKERS, 5
        )
        self.perception_pub = self.create_publisher(
            ObjectArray, topics.PERCEPTION_OBJECTS, 10
        )
        self.perception_markers_pub = self.create_publisher(
            MarkerArray, topics.PERCEPTION_MARKERS, 5
        )
        self.trajectory_pub = self.create_publisher(
            TrajectoryMsg, topics.TRAJECTORY, 10
        )
        self.planning_status_pub = self.create_publisher(
            PlanningStatus, topics.PLANNING_STATUS, 10
        )
        self.planning_markers_pub = self.create_publisher(
            MarkerArray, topics.PLANNING_MARKERS, 5
        )
        self.global_path_pub = self.create_publisher(Path, topics.GLOBAL_PATH, 2)
        self.tf_broadcaster = TransformBroadcaster(self)
        self._last_signal_snapshot: dict | None = None
        self._camera_pose = (
            float(self.sim.ego.x),
            float(self.sim.ego.y),
            float(self.sim.ego.yaw),
        )
        self._last_camera_stamp: float | None = None

        self._path_poses = self._build_global_path_poses()
        self._drain_events()
        self.timer = self.create_timer(self.dt, self._on_timer)
        self.get_logger().info(
            "sim_urban started: scenario="
            f"{self.scenario.name}, route={list(self.scene.route.lane_ids)}, "
            f"blocked={list(self.scene.blocked_lanes)}, dt={self.dt}s"
        )

    def _build_global_path_poses(self) -> list[tuple[float, float, float]]:
        path = self.scene.route.path
        poses = [
            (float(path.x[index]), float(path.y[index]), float(path.yaw[index]))
            for index in range(0, len(path.s), 3)
        ]
        if not poses or (len(path.s) - 1) % 3 != 0:
            poses.append(
                (float(path.x[-1]), float(path.y[-1]), float(path.yaw[-1]))
            )
        return poses

    def _drain_events(self) -> None:
        while self._event_cursor < len(self.sim.events):
            event = self.sim.events[self._event_cursor]
            self._event_cursor += 1
            self.get_logger().info(
                f"[{event['type']}] {event['message']}"
            )

    def _on_timer(self) -> None:
        if self.sim.phase == "RUNNING":
            self.sim.step()
            self._drain_events()
            if self.sim.phase != self._previous_phase:
                if self.sim.phase == "GOAL_REACHED":
                    self.get_logger().info(
                        f"goal reached: sim_time={self.sim.time:.2f}s, "
                        f"speed={self.sim.ego.velocity:.2f}m/s"
                    )
                elif self.sim.phase == "COLLISION":
                    self.get_logger().error(
                        f"collision detected at sim_time={self.sim.time:.2f}s"
                    )
                else:
                    self.get_logger().info(
                        f"simulation phase -> {self.sim.phase} "
                        f"at sim_time={self.sim.time:.2f}s"
                    )
                self._previous_phase = self.sim.phase

        stamp = self.get_clock().now().to_msg()
        self._publish_odom(stamp)
        self._publish_camera_tf(stamp)
        self._publish_truth(stamp)
        self._publish_control(stamp)
        self._publish_actor_markers(stamp)
        if self.tick % self.perception_period == 0:
            self._publish_perception(stamp)
        if self.tick % self.marker_period == 0:
            self._publish_planning(stamp)
            self._publish_status(stamp)
        signal_snapshot = self.sim.world.signal_states()
        if (
            self._last_signal_snapshot is None
            or signal_snapshot != self._last_signal_snapshot
            or self.tick % 50 == 0
        ):
            self._publish_world(stamp)
            self._last_signal_snapshot = signal_snapshot
        if self.tick % self.path_period == 0:
            self._publish_global_path(stamp)
        self.tick += 1

    def _publish_odom(self, stamp) -> None:
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = "map"
        msg.child_frame_id = "base_link"
        ego = self.sim.ego
        msg.pose.pose.position.x = float(ego.x)
        msg.pose.pose.position.y = float(ego.y)
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.z = math.sin(0.5 * ego.yaw)
        msg.pose.pose.orientation.w = math.cos(0.5 * ego.yaw)
        msg.twist.twist.linear.x = float(ego.velocity)
        msg.twist.twist.angular.z = (
            float(ego.velocity)
            * math.tan(ego.steering)
            / self.vehicle.wheel_base
        )
        for index in (0, 7, 14, 21, 28, 35):
            msg.pose.covariance[index] = 1e-4
            msg.twist.covariance[index] = 1e-4
        self.odom_pub.publish(msg)
        self.tf_broadcaster.sendTransform(
            make_tf_map_to_base_link(stamp, ego.x, ego.y, ego.yaw)
        )

    def _publish_camera_tf(self, stamp) -> None:
        """发布仅用于 RViz 跟随相机的平滑参考帧。

        真实车辆位置仍由 base_link TF 精确发布；这个 sim_camera 帧只对
        相机目标做低通，避免墙钟定时器抖动直接把整个视图带得一跳一跳。
        """
        stamp_s = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        target = self.sim.ego
        cx, cy, cyaw = self._camera_pose
        if self._last_camera_stamp is not None:
            elapsed = max(0.0, min(0.2, stamp_s - self._last_camera_stamp))
            alpha = 1.0 - math.exp(-elapsed / 0.10)
            cx += alpha * (target.x - cx)
            cy += alpha * (target.y - cy)
            yaw_delta = math.atan2(
                math.sin(target.yaw - cyaw),
                math.cos(target.yaw - cyaw),
            )
            cyaw += alpha * yaw_delta
        else:
            cx, cy, cyaw = target.x, target.y, target.yaw
        self._camera_pose = (cx, cy, cyaw)
        self._last_camera_stamp = stamp_s
        transform = make_tf_map_to_base_link(stamp, cx, cy, cyaw)
        transform.child_frame_id = "sim_camera"
        self.tf_broadcaster.sendTransform(transform)

    def _publish_truth(self, stamp) -> None:
        array = ObjectArray()
        array.header.stamp = stamp
        array.header.frame_id = "map"
        for actor in self.sim.world.actors:
            array.objects.append(object_to_msg(actor, stamp))
        self.truth_pub.publish(array)

    def _publish_control(self, stamp) -> None:
        if self.sim.last_control is not None:
            self.control_pub.publish(
                control_command_to_msg(self.sim.last_control, stamp)
            )

    def _publish_perception(self, stamp) -> None:
        tracks = list(self.sim.last_tracks)
        array = ObjectArray()
        array.header.stamp = stamp
        array.header.frame_id = "map"
        for track in tracks:
            array.objects.append(object_to_msg(track, stamp))
        self.perception_pub.publish(array)
        self.perception_markers_pub.publish(perception_markers(tracks, stamp))

    def _publish_world(self, stamp) -> None:
        self.world_markers_pub.publish(
            urban_road_markers(self.scene, self.sim.world.signal_states(), stamp)
        )

    def _publish_actor_markers(self, stamp) -> None:
        self.actor_markers_pub.publish(
            urban_actor_markers(self.sim.world.actors, stamp)
        )

    def _publish_planning(self, stamp) -> None:
        plan = self.sim.latest_plan
        if plan is None:
            return
        self.trajectory_pub.publish(trajectory_to_msg(plan.trajectory, stamp))
        status = PlanningStatus()
        status.header.stamp = stamp
        status.header.frame_id = "map"
        status.behavior = plan.behavior
        status.reason = plan.reason
        status.progress_s = float(plan.progress_s)
        status.target_velocity = float(plan.target_velocity)
        status.yield_pedestrian = bool(plan.yield_pedestrian)
        status.stop_active = plan.stop_s is not None
        status.stop_s = float(plan.stop_s) if plan.stop_s is not None else 0.0
        self.planning_status_pub.publish(status)
        self.planning_markers_pub.publish(
            urban_planning_markers(self.scene, plan, self.sim.ego, stamp)
        )

    def _publish_global_path(self, stamp) -> None:
        path = Path()
        path.header.stamp = stamp
        path.header.frame_id = "map"
        for x, y, yaw in self._path_poses:
            pose = PoseStamped()
            pose.header.stamp = stamp
            pose.header.frame_id = "map"
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation = quaternion_from_yaw(yaw)
            path.poses.append(pose)
        self.global_path_pub.publish(path)

    def _publish_status(self, stamp) -> None:
        msg = SimulationStatus()
        msg.header.stamp = stamp
        msg.header.frame_id = "map"
        msg.phase = self.sim.phase
        msg.sim_time = float(self.sim.time)
        msg.ego_s = float(self.sim.latest_plan.progress_s)
        msg.ego_speed = float(self.sim.ego.velocity)
        msg.lap = 0
        msg.goal_reached = self.sim.phase == "GOAL_REACHED"
        msg.collision = self.sim.phase == "COLLISION"
        msg.pedestrian_triggered = any(
            event["type"] == "pedestrian_triggered"
            for event in self.sim.events
        )
        self.status_pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = SimUrbanNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
