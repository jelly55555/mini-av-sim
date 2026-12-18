"""AWSIM 链路的车道跟随局部规划。

用途：
  - 在自研 Lanelet2 路线生成的 ReferencePath 上做进度跟踪、终点停车速度
    包络和 30m 前视轨迹；
  - 输出与主工程同构的 PlanResult / Trajectory，可复用自研纯跟踪控制器。

为什么单独实现而不是直接套用环线 LocalPlanner：
  - 环线 LocalPlanner 的职责包含横道让行、车道换道与固定 StadiumRoad 几何；
    AWSIM 第一版路线是真实 lanelet 路网上的车道跟随，没有横道/固定环线；
  - 两者共享算法思想（反向减速传播、行为状态、轨迹字段），但配置与地图
    语义不同。保持各自清晰，避免在 2D 环线代码里堆叠地图分支。

本版处理：
  - 沿路线车道跟随（路线由自研 A* 给定）；
  - 终点减速与停稳；
  - 速度包络（地图限速/弯道/终点）；
  - 外部传入的停止线约束（当前用于自研交通信号，后续可复用于让行）。
不处理：
  - 横道行人、动态车辆、换道、停车标志。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from sim_core.route_planner import ReferencePath
from sim_core.types import EgoState, PlanResult, Trajectory, TrajectoryPoint

from .config import LaneFollowConfig


@dataclass(frozen=True)
class StopConstraint:
    stop_s: float
    behavior: str
    reason: str


class LaneFollowPlanner:
    def __init__(self, path: ReferencePath, config: LaneFollowConfig) -> None:
        self.path = path
        self.config = config
        self.goal_s = float(path.s[-1])
        self.goal_idx = len(path.s) - 1
        self.progress_hint = 0
        self.progress_s = float(path.s[0])
        self.cross_track_error = 0.0

    def _update_progress(self, ego: EgoState) -> int:
        index, distance = self.path.nearest_index(
            ego.x, ego.y, hint=self.progress_hint
        )
        self.progress_hint = index
        self.progress_s = float(self.path.s[index])
        self.cross_track_error = float(distance)
        return index

    def update_progress(self, ego: EgoState) -> int:
        return self._update_progress(ego)

    def _speed_profile(self, stop_constraints: tuple[StopConstraint, ...]) -> np.ndarray:
        profile = self.path.base_speed_limit.copy()
        profile[self.goal_idx :] = 0.0
        for constraint in stop_constraints:
            index = self.path.index_of_s(constraint.stop_s)
            profile[index:] = 0.0
        for index in range(len(profile) - 2, -1, -1):
            ds = float(self.path.s[index + 1] - self.path.s[index])
            allowed = math.sqrt(
                max(profile[index + 1], 0.0) ** 2
                + 2.0 * self.config.plan_decel * ds
            )
            if allowed < profile[index]:
                profile[index] = allowed
        return profile

    def _trajectory(
        self, profile: np.ndarray, start_index: int, end_index: int
    ) -> Trajectory:
        path = self.path
        points: list[TrajectoryPoint] = []
        elapsed = 0.0
        previous_speed = float(profile[start_index])
        for index in range(start_index, end_index + 1):
            speed = float(profile[index])
            if index > start_index:
                ds = float(path.s[index] - path.s[index - 1])
                elapsed += ds / max(0.5 * (speed + previous_speed), 0.3)
            if index + 1 < len(profile):
                ds_next = max(float(path.s[index + 1] - path.s[index]), 1e-6)
                acceleration = (
                    float(profile[index + 1]) ** 2 - speed * speed
                ) / (2.0 * ds_next)
            else:
                acceleration = 0.0
            acceleration = max(-1.5, min(1.0, acceleration))
            points.append(
                TrajectoryPoint(
                    x=float(path.x[index]),
                    y=float(path.y[index]),
                    yaw=float(path.yaw[index]),
                    curvature=float(path.kappa[index]),
                    velocity=speed,
                    acceleration=acceleration,
                    path_s=float(path.s[index]),
                    time_from_start=elapsed,
                )
            )
            previous_speed = speed
        return Trajectory(points=points)

    def plan(
        self,
        ego: EgoState,
        stop_constraints: tuple[StopConstraint, ...] = (),
    ) -> PlanResult:
        current_index = self._update_progress(ego)
        active = tuple(
            sorted(
                (
                    item
                    for item in stop_constraints
                    if item.stop_s >= self.progress_s - 0.5
                ),
                key=lambda item: item.stop_s,
            )
        )
        profile = self._speed_profile(active)
        nearest = active[0] if active else None

        horizon_s = min(self.goal_s, self.progress_s + self.config.horizon)
        if nearest is not None:
            horizon_s = max(self.progress_s, min(horizon_s, nearest.stop_s))
            if self.progress_s >= nearest.stop_s - 0.2:
                profile[current_index:] = 0.0
                horizon_s = self.progress_s
        end_index = max(current_index, self.path.index_of_s(horizon_s))
        trajectory = self._trajectory(profile, current_index, end_index)

        remaining = self.goal_s - self.progress_s
        if (
            self.progress_s >= self.goal_s - self.config.goal_position_tolerance
            and ego.velocity <= self.config.goal_speed_tolerance
        ):
            behavior = "GOAL_REACHED"
            reason = f"已在目标 lanelet 末端停稳（剩余 {remaining:.2f}m）"
            stop_s = None
        elif nearest is not None:
            behavior = nearest.behavior
            reason = nearest.reason
            stop_s = nearest.stop_s
        elif remaining <= max(
            3.0,
            ego.velocity * ego.velocity / (2.0 * max(self.config.plan_decel, 0.1)) + 2.0,
        ):
            behavior = "STOP_GOAL"
            reason = f"终点制动，剩余 {remaining:.1f}m"
            stop_s = None
        else:
            behavior = "DRIVE"
            reason = "沿 Lanelet2 参考路径行驶"
            stop_s = None
        return PlanResult(
            trajectory=trajectory,
            behavior=behavior,
            reason=reason,
            progress_s=float(self.progress_s),
            target_velocity=float(profile[current_index]),
            yield_pedestrian=behavior == "YIELD_PEDESTRIAN",
            stop_s=stop_s,
        )
