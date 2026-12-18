"""共享场景配置 dataclass。

这些配置由城市路网和 AWSIM 自建链路共用；旧 2D 环线的场景解析器已移除。
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class PlanningConfig:
    lane_change_length: float = 24.0
    route_block_margin: float = 25.0
    lane_change_cost: float = 8.0
    left_lane_bias_per_m: float = 0.03
    cruise_speed: float = 8.5
    max_lateral_accel: float = 1.5
    lane_change_speed_limit: float = 5.5
    plan_decel: float = 1.5
    path_step: float = 0.25
    horizon: float = 55.0
    yield_enter_lateral: float = 5.5
    yield_exit_lateral: float = 5.8
    yield_crosswalk_margin: float = 1.0


@dataclass(frozen=True)
class ControllerConfig:
    lookahead_time: float = 0.8
    lookahead_min: float = 2.5
    lookahead_max: float = 10.0
    speed_preview_time: float = 0.6
    speed_preview_min: float = 0.3
    speed_gain: float = 1.0
    stop_hold_accel: float = -1.0


@dataclass(frozen=True)
class SensorConfig:
    max_range: float = 80.0
    horizontal_fov_deg: float = 360.0
    position_sigma: float = 0.05
    yaw_sigma: float = 0.03
    velocity_sigma: float = 0.12
    detection_probability: float = 0.98
    tracker_alpha: float = 0.65
    tracker_beta: float = 0.06
    track_timeout: float = 0.8
    seed: int = 42


@dataclass(frozen=True)
class SimulationConfig:
    dt: float = 0.02
    perception_period: float = 0.05
    planning_period: float = 0.1
    log_period: float = 0.1
    max_time: float = 140.0
    goal_hold_time: float = 1.0
    max_accel: float = 2.0
    max_brake: float = 4.0
    max_steer_rate: float = 1.5
    goal_position_tolerance: float = 0.6
    goal_speed_tolerance: float = 0.12
