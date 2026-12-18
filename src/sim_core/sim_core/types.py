"""公共数据类型与车辆参数加载。

用途：
  - 为仿真世界、感知、规划、控制、评估提供统一的 Python 数据结构。
  - 车辆几何尺寸直接读取 Autoware 风格的 vehicle_info.param.yaml。

为什么需要：
  每个模块都依赖同一套单位/坐标约定，集中定义可以避免 ROS 消息转换和
  离线算法之间出现字段含义不一致。本模块不依赖 ROS，保证离线运行可用。

坐标约定：
  x 向前、y 向左；yaw 逆时针为正；速度单位为 m/s；角度单位为 rad。
  车辆参考点（base_link）位于后轴中心，与 Autoware 的 base_link 约定一致。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable

import yaml


# ---------------------------------------------------------------------------
# 车辆参数
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class VehicleParams:
    """车辆几何与执行器参数，字段名与 Autoware vehicle_info 参数保持一致。"""

    wheel_radius: float
    wheel_width: float
    wheel_base: float
    wheel_tread: float
    front_overhang: float
    rear_overhang: float
    left_overhang: float
    right_overhang: float
    vehicle_height: float
    max_steer_angle: float

    @property
    def length(self) -> float:
        return self.wheel_base + self.front_overhang + self.rear_overhang

    @property
    def width(self) -> float:
        return self.wheel_tread + self.left_overhang + self.right_overhang

    @property
    def front_from_rear(self) -> float:
        """后轴中心到车头的纵向距离，用于停车线/让行线计算。"""
        return self.wheel_base + self.front_overhang

    @property
    def center_from_rear(self) -> float:
        """后轴中心到车身几何中心的纵向距离，用于 OBB 碰撞检测。"""
        return 0.5 * (self.front_from_rear - self.rear_overhang)

    @classmethod
    def from_yaml(cls, path: str | Path) -> "VehicleParams":
        data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        # Autoware 的车辆参数文件使用 /** 通配节点包住 ros__parameters。
        node = data.get("/**", data)
        params = node.get("ros__parameters", node)
        keys = [
            "wheel_radius",
            "wheel_width",
            "wheel_base",
            "wheel_tread",
            "front_overhang",
            "rear_overhang",
            "left_overhang",
            "right_overhang",
            "vehicle_height",
            "max_steer_angle",
        ]
        missing = [key for key in keys if key not in params]
        if missing:
            raise ValueError(f"车辆参数文件缺少字段: {missing} ({path})")
        return cls(**{key: float(params[key]) for key in keys})


# ---------------------------------------------------------------------------
# 运行时状态
# ---------------------------------------------------------------------------
@dataclass
class EgoState:
    """自车状态。参考点为后轴中心。"""

    x: float
    y: float
    yaw: float
    velocity: float
    steering: float = 0.0
    acceleration: float = 0.0


@dataclass
class ObjectState:
    """场景中某个交通参与者的状态。

    对真实参与者和感知输出使用同一个结构：真实参与者 confidence=1.0，
    感知节点会降低 confidence，并可用 vx/vy 估计目标速度。
    """

    id: str
    classification: str
    x: float
    y: float
    yaw: float
    vx: float = 0.0
    vy: float = 0.0
    length: float = 0.0
    width: float = 0.0
    confidence: float = 1.0
    # 以下为便于分析与可视化附加的语义字段，不参与运动学计算。
    s: float | None = None
    lane: int | None = None
    d: float | None = None

    @property
    def speed(self) -> float:
        return math.hypot(self.vx, self.vy)


@dataclass
class TrajectoryPoint:
    """轨迹采样点，速度和路径坐标均可供控制器使用。"""

    x: float
    y: float
    yaw: float
    curvature: float
    velocity: float
    acceleration: float
    path_s: float
    time_from_start: float


@dataclass
class Trajectory:
    points: list[TrajectoryPoint] = field(default_factory=list)


@dataclass
class ControlCommand:
    """控制接口：纵向加速度 + 前轮转角，形式与线控底盘接口类似。"""

    acceleration: float = 0.0
    steering_angle: float = 0.0
    target_velocity: float = 0.0


@dataclass
class PlanResult:
    """一次局部规划的输出，包含给控制器的轨迹和行为状态。"""

    trajectory: Trajectory
    behavior: str
    reason: str
    progress_s: float
    target_velocity: float
    yield_pedestrian: bool = False
    stop_s: float | None = None


def iter_ids(objects: Iterable[ObjectState]) -> list[str]:
    return [obj.id for obj in objects]
