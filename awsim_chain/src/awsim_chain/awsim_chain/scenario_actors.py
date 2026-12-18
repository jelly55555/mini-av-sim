"""自研场景参与者：状态生成、自车规划约束与 DummyObject 回退。

参与者全部来自自研配置；规划器不读取 AWSIM 相机或官方感知输出，而是
先经过目标级感知仿真模块的检测/跟踪，再用跟踪结果做让行判断。
默认情况下，``visual_bridge`` 把同一份 actor 状态写给 AWSIM 内的
``AwsimChainBridge``，由它对 3D 车辆/行人做精确创建、位姿更新和销毁。
旧的 DummyObject 注入保留为回退路径，受 ``visual_bridge.publish_dummy_objects``
控制；参与者采用恒定速度。单 lanelet actor 保持直行模型，配置了
``path_lanelets`` 的车辆则沿连续中心线行驶并自动跟随弯道。
"""

from __future__ import annotations

import math
import uuid
from dataclasses import dataclass

import numpy as np
from autoware_perception_msgs.msg import ObjectClassification, Shape
from geometry_msgs.msg import Pose
from tier4_simulation_msgs.msg import DummyObject
from unique_identifier_msgs.msg import UUID
from visualization_msgs.msg import Marker, MarkerArray

from sim_core.types import ObjectState

from .config import ActorConfig
from .conversions import quaternion_from_yaw
from .lane_follow_planner import StopConstraint


def _cross(a: np.ndarray, b: np.ndarray) -> float:
    return float(a[0] * b[1] - a[1] * b[0])


def _route_crossing_s(
    route_path,
    start: tuple[float, float],
    end: tuple[float, float],
) -> float | None:
    """直线参与者路径与参考路线的首个交点对应的路线 s。"""
    path = np.column_stack([route_path.x, route_path.y])
    a = np.array(start, dtype=float)
    b = np.array(end, dtype=float)
    ray = b - a
    for index in range(len(path) - 1):
        c = path[index]
        d = path[index + 1]
        seg = d - c
        denominator = _cross(ray, seg)
        if abs(denominator) < 1e-10:
            continue
        diff = c - a
        t = _cross(diff, seg) / denominator
        u = _cross(diff, ray) / denominator
        if -1e-6 <= t <= 1.0 + 1e-6 and -1e-6 <= u <= 1.0 + 1e-6:
            return float(
                route_path.s[index]
                + u * (route_path.s[index + 1] - route_path.s[index])
            )
    return None


def _route_crossing_s_path(
    route_path,
    path_points: np.ndarray,
) -> float | None:
    """多段中心线路径与参考路线的首个交点（按 actor 行进顺序搜索）。"""
    path = np.column_stack([route_path.x, route_path.y])
    for index in range(len(path_points) - 1):
        a = path_points[index, :2]
        b = path_points[index + 1, :2]
        ray = b - a
        for route_index in range(len(path) - 1):
            c = path[route_index]
            d = path[route_index + 1]
            seg = d - c
            denominator = _cross(ray, seg)
            if abs(denominator) < 1e-10:
                continue
            diff = c - a
            t = _cross(diff, seg) / denominator
            u = _cross(diff, ray) / denominator
            if -1e-6 <= t <= 1.0 + 1e-6 and -1e-6 <= u <= 1.0 + 1e-6:
                return float(
                    route_path.s[route_index]
                    + u
                    * (
                        route_path.s[route_index + 1]
                        - route_path.s[route_index]
                    )
                )
    return None


@dataclass
class _ActorRuntime:
    config: ActorConfig
    actor_uuid: bytes
    start: tuple[float, float]
    end: tuple[float, float]
    yaw: float
    unit: np.ndarray
    length: float
    duration: float
    crossing_s: float | None
    profile_distance: np.ndarray
    profile_z: np.ndarray
    profile_length: float
    follow_path: bool = False
    path_points: np.ndarray | None = None
    path_distance: np.ndarray | None = None
    path_yaw: np.ndarray | None = None
    triggered: bool = False
    spawn_time: float | None = None
    added: bool = False
    done: bool = False
    last_elapsed: float | None = None


class ActorManager:
    def __init__(self, configs: tuple[ActorConfig, ...], lanelet_map, route_path) -> None:
        self.runtimes: list[_ActorRuntime] = []
        self._npcs_maybe_alive = False
        for config in configs:
            path_ids = (
                config.path_lanelets
                if config.path_lanelets
                else (config.lanelet_id,)
            )
            lanelets = []
            for lanelet_id in path_ids:
                lanelet = lanelet_map.laneletLayer.get(lanelet_id)
                if lanelet is None:
                    raise KeyError(
                        f"actor {config.id} 引用的 lanelet 不存在: {lanelet_id}"
                    )
                if len(list(lanelet.centerline)) < 2:
                    raise ValueError(
                        f"actor {config.id} 的 lanelet {lanelet_id} 中心线点不足"
                    )
                lanelets.append(lanelet)

            follow_path = len(path_ids) > 1
            if follow_path:
                raw_points = [
                    (float(point.x), float(point.y), float(point.z))
                    for lanelet in lanelets
                    for point in lanelet.centerline
                ]
                if config.direction == "reverse":
                    raw_points = list(reversed(raw_points))
                points: list[tuple[float, float, float]] = [raw_points[0]]
                for point in raw_points[1:]:
                    if (
                        math.hypot(
                            point[0] - points[-1][0],
                            point[1] - points[-1][1],
                        )
                        > 1e-3
                    ):
                        points.append(point)
                if len(points) < 2:
                    raise ValueError(f"actor {config.id} 的路径点不足")
                start = (points[0][0], points[0][1])
                end = (points[-1][0], points[-1][1])
                chord = np.array(
                    [end[0] - start[0], end[1] - start[1]], dtype=float
                )
                chord_length = float(np.linalg.norm(chord))
                point_array = np.asarray(points, dtype=float)
                profile_distance = np.concatenate(
                    [
                        [0.0],
                        np.cumsum(
                            np.linalg.norm(
                                np.diff(point_array[:, :2], axis=0),
                                axis=1,
                            )
                        ),
                    ]
                )
                path_yaw = np.arctan2(
                    np.diff(point_array[:, 1]),
                    np.diff(point_array[:, 0]),
                )
                length = float(profile_distance[-1])
                if chord_length > 1e-6:
                    yaw = float(math.atan2(chord[1], chord[0]))
                    unit = chord / chord_length
                else:
                    yaw = float(path_yaw[0])
                    unit = np.array(
                        [math.cos(yaw), math.sin(yaw)], dtype=float
                    )
                crossing_s = _route_crossing_s_path(
                    route_path, point_array
                )
            else:
                lanelet = lanelets[0]
                points = list(lanelet.centerline)
                if config.direction == "reverse":
                    points = list(reversed(points))
                start = (float(points[0].x), float(points[0].y))
                end = (float(points[-1].x), float(points[-1].y))
                chord = np.array(
                    [end[0] - start[0], end[1] - start[1]], dtype=float
                )
                length = float(np.linalg.norm(chord))
                if length <= 1e-6:
                    raise ValueError(f"actor {config.id} 的路径长度为 0")
                yaw = float(math.atan2(chord[1], chord[0]))
                unit = chord / length
                point_array = np.array(
                    [
                        (float(point.x), float(point.y), float(point.z))
                        for point in points
                    ],
                    dtype=float,
                )
                profile_distance = np.concatenate(
                    [
                        [0.0],
                        np.cumsum(
                            np.linalg.norm(
                                np.diff(point_array[:, :2], axis=0), axis=1
                            )
                        ),
                    ]
                )
                path_yaw = None
                crossing_s = _route_crossing_s(route_path, start, end)
            profile_z = point_array[:, 2]
            self.runtimes.append(
                _ActorRuntime(
                    config=config,
                    actor_uuid=uuid.uuid4().bytes,
                    start=start,
                    end=end,
                    yaw=yaw,
                    unit=unit,
                    length=length,
                    duration=length / config.speed,
                    crossing_s=crossing_s,
                    profile_distance=profile_distance,
                    profile_z=profile_z,
                    profile_length=float(profile_distance[-1]),
                    follow_path=follow_path,
                    path_points=point_array if follow_path else None,
                    path_distance=(
                        profile_distance if follow_path else None
                    ),
                    path_yaw=path_yaw,
                )
            )

    def update(
        self,
        sim_time: float,
        ego_progress_s: float,
        signal_state: str | None,
        signal_remaining_s: float | None,
        stamp,
    ) -> tuple[list[DummyObject], list[str]]:
        messages: list[DummyObject] = []
        events: list[str] = []
        for runtime in self.runtimes:
            if runtime.done:
                continue
            config = runtime.config
            if not runtime.triggered:
                if (
                    config.trigger_max_progress_s is not None
                    and ego_progress_s > config.trigger_max_progress_s
                ):
                    runtime.done = True
                    events.append(
                        f"actor {config.id} skipped: progress "
                        f"{ego_progress_s:.1f} > {config.trigger_max_progress_s:.1f}"
                    )
                    continue
                fire = False
                if config.trigger == "ego_progress":
                    fire = ego_progress_s >= config.trigger_progress_s
                elif (
                    config.trigger == "signal_red"
                    and signal_state == "red"
                    and signal_remaining_s is not None
                ):
                    clear_time_s = (
                        config.signal_red_clear_s
                        if config.signal_red_clear_s is not None
                        else runtime.duration
                    )
                    needed = (
                        config.trigger_delay_s
                        + clear_time_s
                        + config.clearance_margin_s
                    )
                    fire = signal_remaining_s >= needed
                if fire:
                    runtime.triggered = True
                    runtime.spawn_time = sim_time + config.trigger_delay_s
                    events.append(
                        f"actor {config.id} triggered (delay={config.trigger_delay_s:.1f}s)"
                    )
            if not runtime.triggered:
                continue
            elapsed = sim_time - float(runtime.spawn_time)
            runtime.last_elapsed = elapsed
            if elapsed < 0.0:
                continue
            if not runtime.added:
                runtime.added = True
                self._npcs_maybe_alive = True
                messages.append(self._dummy_object(runtime, stamp, DummyObject.ADD))
                events.append(
                    f"actor {config.id} DummyObject ADD "
                    f"({config.kind}, speed={config.speed:.1f}m/s)"
                )
            if elapsed >= runtime.duration:
                if not runtime.done:
                    runtime.done = True
                    events.append(f"actor {config.id} finished its crossing event")

        # AWSIM 自带 RVIZNPCSpawner 的普通 NPC 不支持按 UUID 删除，
        # 其 DELETE 消息按 classification.label 解释（label=0 = 删除全部）。
        # 因此不能在单个 actor 结束时发 DELETE（会误删仍在活动的其他 actor），
        # 也无需发无效的单体 DELETE。等这一批自研 actor 都不再活动时，
        # 统一清理一次；更早的单个 NPC 由 AWSIM 30s 自动回收。
        if self._npcs_maybe_alive and not any(
            runtime.triggered and not runtime.done for runtime in self.runtimes
        ):
            cleanup = DummyObject()
            cleanup.header.stamp = stamp
            cleanup.header.frame_id = "map"
            cleanup.id.uuid = list(uuid.uuid4().bytes)
            cleanup.action = DummyObject.DELETE
            # label 保持默认 0；AWSIM RVIZNPCSpawner 会把 label=0 当成删除全部。
            messages.append(cleanup)
            self._npcs_maybe_alive = False
            events.append("DummyObject DELETEALL (no active self-dev actors)")
        return messages, events

    def _dummy_object(
        self, runtime: _ActorRuntime, stamp, action: int
    ) -> DummyObject:
        config = runtime.config
        message = DummyObject()
        message.header.stamp = stamp
        message.header.frame_id = "map"
        message.id.uuid = list(runtime.actor_uuid)
        message.action = action
        if action == DummyObject.DELETE:
            return message
        message.initial_state.pose_covariance.pose = self.pose_at(runtime, 0.0)
        # AWSIM 的 NPC 以地面为原点；Z 只由 DummyObject 的初始位置决定。
        message.initial_state.pose_covariance.pose.position.z = 0.0
        message.initial_state.twist_covariance.twist.linear.x = float(config.speed)
        message.initial_state.accel_covariance.accel.linear.x = 0.0
        message.classification.label = (
            ObjectClassification.CAR
            if config.kind == "vehicle"
            else ObjectClassification.PEDESTRIAN
        )
        message.classification.probability = 1.0
        message.shape.type = (
            Shape.BOUNDING_BOX if config.kind == "vehicle" else Shape.CYLINDER
        )
        message.shape.dimensions.x = float(config.length)
        message.shape.dimensions.y = float(config.width)
        message.shape.dimensions.z = float(config.height)
        message.max_velocity = max(config.speed + 1.0, 30.0)
        message.min_velocity = -message.max_velocity
        return message

    def pose_at(self, runtime: _ActorRuntime, elapsed: float) -> Pose:
        configuration = runtime.config
        distance = max(0.0, min(elapsed, runtime.duration)) * configuration.speed
        if runtime.follow_path and runtime.path_points is not None:
            path_distance = runtime.path_distance
            assert path_distance is not None
            x = float(
                np.interp(
                    distance,
                    path_distance,
                    runtime.path_points[:, 0],
                )
            )
            y = float(
                np.interp(
                    distance,
                    path_distance,
                    runtime.path_points[:, 1],
                )
            )
            yaw = self.yaw_at(runtime, elapsed)
        else:
            x = runtime.start[0] + runtime.unit[0] * distance
            y = runtime.start[1] + runtime.unit[1] * distance
            yaw = runtime.yaw
        pose = Pose()
        pose.position.x = float(x)
        pose.position.y = float(y)
        pose.position.z = float(configuration.height * 0.5)
        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        pose.orientation.x = qx
        pose.orientation.y = qy
        pose.orientation.z = qz
        pose.orientation.w = qw
        return pose

    def yaw_at(self, runtime: _ActorRuntime, elapsed: float) -> float:
        """返回 actor 当前路径切线方向；单 lanelet 时保持原直线朝向。"""
        if (
            runtime.follow_path
            and runtime.path_points is not None
            and runtime.path_distance is not None
            and runtime.path_yaw is not None
        ):
            distance = (
                max(0.0, min(elapsed, runtime.duration))
                * runtime.config.speed
            )
            segment = int(
                np.clip(
                    np.searchsorted(
                        runtime.path_distance, distance, side="right"
                    )
                    - 1,
                    0,
                    len(runtime.path_yaw) - 1,
                )
            )
            return float(runtime.path_yaw[segment])
        return float(runtime.yaw)

    def z_at(self, runtime: _ActorRuntime, elapsed: float) -> float:
        """按 lanelet 中心线高程插值 actor 当前 z（m，地图/MGRS 高程）。"""
        fraction = 0.0
        if runtime.duration > 1e-6:
            fraction = max(0.0, min(elapsed / runtime.duration, 1.0))
        target_distance = fraction * runtime.profile_length
        return float(
            np.interp(target_distance, runtime.profile_distance, runtime.profile_z)
        )

    def stop_constraints(
        self, visible_actor_ids: set[str] | None = None
    ) -> list[StopConstraint]:
        """返回让行停止线。

        visible_actor_ids 是目标级感知当前跟踪到的 actor id 集合；提供时
        只有被感知到的 actor 才能触发让行，避免规划器绕过感知直接使用真值。
        """
        constraints: list[StopConstraint] = []
        for runtime in self.runtimes:
            config = runtime.config
            if (
                not config.yield_behavior
                or not runtime.triggered
                or runtime.done
                or runtime.crossing_s is None
                or runtime.last_elapsed is None
                or runtime.last_elapsed < 0.0
            ):
                continue
            if (
                visible_actor_ids is not None
                and config.id not in visible_actor_ids
            ):
                continue
            stop_s = runtime.crossing_s - config.stop_offset_s
            if stop_s < 0.0:
                continue
            constraints.append(
                StopConstraint(
                    stop_s=stop_s,
                    behavior=config.yield_behavior,
                    reason=(
                        f"{config.kind} {config.id} 正在通过，"
                        f"停止线 s={stop_s:.1f}m"
                    ),
                )
            )
        constraints.sort(key=lambda item: item.stop_s)
        return constraints

    def object_states(self, sim_time: float) -> list[ObjectState]:
        """把当前活动的脚本 actor 转成目标级感知的输入真值。"""
        states: list[ObjectState] = []
        for runtime in self.runtimes:
            elapsed = self._visual_elapsed_at(runtime, sim_time)
            if elapsed is None:
                continue
            pose = self.pose_at(runtime, elapsed)
            yaw = float(self.yaw_at(runtime, elapsed))
            speed = float(runtime.config.speed)
            states.append(
                ObjectState(
                    id=runtime.config.id,
                    classification=runtime.config.kind,
                    x=float(pose.position.x),
                    y=float(pose.position.y),
                    yaw=yaw,
                    vx=math.cos(yaw) * speed,
                    vy=math.sin(yaw) * speed,
                    length=float(runtime.config.length),
                    width=float(runtime.config.width),
                    confidence=1.0,
                )
            )
        return states

    def triggered_schedule(self) -> list[tuple[str, float]]:
        """返回所有已触发 actor 的 id/spawn_time，供独立视觉进程追平。"""
        return [
            (runtime.config.id, float(runtime.spawn_time))
            for runtime in self.runtimes
            if runtime.triggered and runtime.spawn_time is not None
        ]

    def activate_scheduled_actor(self, actor_id: str, spawn_time: float) -> bool:
        """按规划节点给出的触发时间激活 actor；不会重新运行触发规则。"""
        for runtime in self.runtimes:
            if runtime.config.id != actor_id:
                continue
            if runtime.triggered:
                return False
            runtime.triggered = True
            runtime.spawn_time = float(spawn_time)
            # 实际可见性仍由 sim_time - spawn_time 和 duration 决定。
            runtime.added = True
            runtime.done = False
            return True
        return False

    def markers(self, sim_time: float, stamp) -> MarkerArray:
        array = MarkerArray()
        # 用 runtime 列表位置作为稳定 id；actor 结束后不再发布该 id，
        # 依赖有限的 lifetime 让 RViz 自动清除，避免车辆/行人变成幽灵标记。
        for marker_id, runtime in enumerate(self.runtimes):
            elapsed = self._visual_elapsed_at(runtime, sim_time)
            if elapsed is None:
                continue
            config = runtime.config
            marker = Marker()
            marker.header.frame_id = "map"
            marker.header.stamp = stamp
            marker.ns = "scenario_actors"
            marker.id = marker_id
            marker.action = Marker.ADD
            marker.type = (
                Marker.CUBE if config.kind == "vehicle" else Marker.CYLINDER
            )
            marker.pose = self.pose_at(runtime, elapsed)
            marker.lifetime.sec = 0
            marker.lifetime.nanosec = 500_000_000
            if config.kind == "vehicle":
                marker.scale.x = float(config.length)
                marker.scale.y = float(config.width)
                marker.scale.z = float(config.height)
                marker.color.r = 0.22
                marker.color.g = 0.55
                marker.color.b = 1.0
                marker.color.a = 0.9
            else:
                marker.scale.x = float(config.width)
                marker.scale.y = float(config.width)
                marker.scale.z = float(config.height)
                marker.color.r = 1.0
                marker.color.g = 0.55
                marker.color.b = 0.12
                marker.color.a = 0.95
            array.markers.append(marker)
        return array

    @staticmethod
    def _visual_active(runtime: _ActorRuntime) -> bool:
        return (
            runtime.triggered
            and not runtime.done
            and runtime.added
            and runtime.last_elapsed is not None
            and runtime.last_elapsed >= 0.0
        )

    @staticmethod
    def _visual_elapsed_at(
        runtime: _ActorRuntime, sim_time: float
    ) -> float | None:
        """按当前仿真时间取 actor 位姿时刻，供高频视觉刷新使用。"""
        if (
            not runtime.triggered
            or not runtime.added
            or runtime.done
            or runtime.spawn_time is None
        ):
            return None
        elapsed = float(sim_time) - runtime.spawn_time
        if elapsed < 0.0 or elapsed >= runtime.duration:
            return None
        return elapsed

    def visual_actor_states(
        self, sim_time: float | None = None
    ) -> list[dict]:
        """当前活动 actor 的位姿，供 Unity 3D 桥接与 RViz marker 共用。"""
        states: list[dict] = []
        for runtime in self.runtimes:
            if sim_time is None:
                if not self._visual_active(runtime):
                    continue
                elapsed = float(runtime.last_elapsed)
            else:
                elapsed_at = self._visual_elapsed_at(runtime, sim_time)
                if elapsed_at is None:
                    continue
                elapsed = elapsed_at
            pose = self.pose_at(runtime, elapsed)
            config = runtime.config
            states.append(
                {
                    "id": config.id,
                    "kind": config.kind,
                    "x": float(pose.position.x),
                    "y": float(pose.position.y),
                    "z": float(self.z_at(runtime, elapsed)),
                    "yaw": float(self.yaw_at(runtime, elapsed)),
                    "length": float(config.length),
                    "width": float(config.width),
                    "height": float(config.height),
                }
            )
        return states
