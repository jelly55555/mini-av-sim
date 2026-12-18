"""前馈 + 反馈的速度控制 + 纯跟踪转向控制。

用途：
  - 接收规划轨迹与自车状态，输出加速度/前轮转角控制量；
  - 供 headless 闭环和 ROS control 节点共同使用。

为什么控制这样设计：
  - 横向：pure pursuit 只用后轴到前视点的几何关系，参数少、易解释，
    适合中低速城市工况；前视距离随车速增大，避免高速时转向振荡。
  - 纵向：规划轨迹给出沿路径的速度包络，控制器取加速度前馈并叠加
    速度误差比例反馈；同时显式限制加减速度，保证执行器可实现。
  - 本工程没有做轮胎侧偏/悬架等动力学，因此控制器不与复杂车辆模型耦合。

边界：
  - 这是一个几何跟踪控制器，不保证任意路径/任意速度下的稳定性；
  - 对规划路径突然跳变、急弯高速等极端情况，参数需要重新整定。
"""

from __future__ import annotations

import math

import numpy as np

from .geometry import wrap_angle
from .scenario import ControllerConfig, SimulationConfig
from .types import ControlCommand, EgoState, Trajectory, TrajectoryPoint, VehicleParams


class PurePursuitController:
    def __init__(
        self,
        vehicle: VehicleParams,
        controller: ControllerConfig,
        simulation: SimulationConfig,
    ) -> None:
        self.vehicle = vehicle
        self.controller = controller
        self.simulation = simulation

    def _nearest_index(self, trajectory: Trajectory, ego: EgoState) -> int:
        xs = np.array([point.x for point in trajectory.points])
        ys = np.array([point.y for point in trajectory.points])
        distances = (xs - ego.x) ** 2 + (ys - ego.y) ** 2
        return int(np.argmin(distances))

    @staticmethod
    def _point_at_path_s(
        points: list[TrajectoryPoint], target_s: float
    ) -> TrajectoryPoint:
        for point in points:
            if point.path_s >= target_s:
                return point
        return points[-1]

    def compute(self, trajectory: Trajectory, ego: EgoState) -> ControlCommand:
        points = trajectory.points
        if not points:
            # 没有轨迹时给保守制动而不是保持上一帧转向。
            return ControlCommand(
                acceleration=max(-self.simulation.max_brake, -1.0),
                steering_angle=ego.steering,
                target_velocity=0.0,
            )

        nearest_idx = self._nearest_index(trajectory, ego)
        nearest = points[nearest_idx]

        # 纯跟踪：沿轨迹向前取 Ld，越近越稳定，越远越平顺。
        lookahead = min(
            self.controller.lookahead_max,
            max(
                self.controller.lookahead_min,
                self.controller.lookahead_time * max(ego.velocity, 0.0),
            ),
        )
        lookahead_point = self._point_at_path_s(points, nearest.path_s + lookahead)
        dx = lookahead_point.x - ego.x
        dy = lookahead_point.y - ego.y
        distance = max(math.hypot(dx, dy), 1e-3)
        alpha = wrap_angle(math.atan2(dy, dx) - ego.yaw)
        steering = math.atan(
            2.0 * self.vehicle.wheel_base * math.sin(alpha) / max(distance, 0.5)
        )
        steering = max(
            -self.vehicle.max_steer_angle,
            min(self.vehicle.max_steer_angle, steering),
        )

        # 纵向：取前方 preview 距离处的目标速度及其规划加速度作为前馈。
        preview_distance = max(
            self.controller.speed_preview_min,
            self.controller.speed_preview_time * max(ego.velocity, 0.0),
        )
        speed_point = self._point_at_path_s(points, nearest.path_s + preview_distance)
        target_velocity = max(0.0, speed_point.velocity)
        feedback = self.controller.speed_gain * (target_velocity - ego.velocity)
        # 轨迹末端代表停车点（终点或让行停止线）。接近末端时逐渐撤掉
        # 运动学减速度前馈，只用速度误差反馈收敛到静止；否则在停车点前
        # 1m 左右会出现“前馈认为还在减速、反馈认为应起步”的指令抵消，
        # 导致车辆停在离停车点一个前视距离的位置。
        remaining_to_end = max(0.0, points[-1].path_s - nearest.path_s)
        feedforward_scale = min(1.0, max(0.0, (remaining_to_end - 1.0) / 5.0))
        acceleration = feedback + feedforward_scale * speed_point.acceleration

        if target_velocity <= 0.02 and ego.velocity < 0.5:
            # 在停车点/让行线/终点明确保持制动，避免执行器残余漂移。
            acceleration = min(acceleration, self.controller.stop_hold_accel)

        acceleration = max(
            -self.simulation.max_brake,
            min(self.simulation.max_accel, acceleration),
        )
        return ControlCommand(
            acceleration=acceleration,
            steering_angle=steering,
            target_velocity=target_velocity,
        )
