"""目标级感知接口：视场/距离筛选 + 加噪观测 + alpha-beta 跟踪。

用途：
  - 把仿真真值转换为规划可用的“感知输出”；
  - 在离线闭环和 ROS 感知节点中使用同一套实现。

为什么这样做：
  - 本工程重点是自研仿真框架、路径规划和闭环控制，不训练视觉模型；
  - 目标级感知保留了真实系统里“观测有噪声、漏检、需要滤波/跟踪”的关键
    特性，同时让实验可复现、易解释。

明确边界：
  - 分类结果直接继承自仿真真值的 classification，属于 oracle 分类；
  - 没有遮挡、误检、点云聚类与真实 LiDAR 模型。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .geometry import wrap_angle
from .scenario import SensorConfig
from .types import ObjectState


@dataclass
class _Track:
    id: str
    classification: str
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    length: float
    width: float
    age: int = 0
    misses: int = 0
    confidence: float = 0.9


class ObjectPerception:
    """目标级传感器 + 最近邻关联 + 常速度 alpha-beta 跟踪器。"""

    def __init__(self, config: SensorConfig) -> None:
        self.config = config
        self.rng = np.random.default_rng(config.seed)
        self._tracks: list[_Track] = []
        self._id_counter = 0

    def _in_sensor_view(self, obj: ObjectState, ego_x: float, ego_y: float, ego_yaw: float) -> bool:
        dx, dy = obj.x - ego_x, obj.y - ego_y
        distance = math.hypot(dx, dy)
        if distance > self.config.max_range:
            return False
        half_fov = 0.5 * math.radians(self.config.horizontal_fov_deg)
        if half_fov < math.pi:
            bearing = math.atan2(dy, dx)
            if abs(wrap_angle(bearing - ego_yaw)) > half_fov:
                return False
        return True

    def _measure(self, obj: ObjectState) -> ObjectState | None:
        c = self.config
        if self.rng.random() > c.detection_probability:
            return None
        # 观测到的只是几何/运动量；不把真值的 s/d/lane 语义字段带入感知。
        return ObjectState(
            id=obj.id,
            classification=obj.classification,
            x=obj.x + float(self.rng.normal(0.0, c.position_sigma)),
            y=obj.y + float(self.rng.normal(0.0, c.position_sigma)),
            yaw=wrap_angle(obj.yaw + float(self.rng.normal(0.0, c.yaw_sigma))),
            vx=obj.vx + float(self.rng.normal(0.0, c.velocity_sigma)),
            vy=obj.vy + float(self.rng.normal(0.0, c.velocity_sigma)),
            length=obj.length,
            width=obj.width,
            confidence=0.9,
        )

    def update(
        self,
        dt: float,
        actors: list[ObjectState],
        ego_x: float,
        ego_y: float,
        ego_yaw: float,
    ) -> list[ObjectState]:
        """输入真值参与者，返回当前时刻的跟踪结果。"""
        measurements: list[ObjectState] = []
        for obj in actors:
            if not self._in_sensor_view(obj, ego_x, ego_y, ego_yaw):
                continue
            measured = self._measure(obj)
            if measured is not None:
                measurements.append(measured)

        # 先对已有轨迹做预测，再按类别最近邻关联。
        for track in self._tracks:
            track.x += track.vx * dt
            track.y += track.vy * dt
            track.yaw = wrap_angle(track.yaw)
            track.age += 1

        used_tracks: set[int] = set()
        for measurement in measurements:
            best_index = -1
            best_distance = 2.5  # 关联门限 [m]
            for idx, track in enumerate(self._tracks):
                if idx in used_tracks or track.classification != measurement.classification:
                    continue
                # 最近邻应使用预测后的轨迹位置（上方已预测）。
                dist = math.hypot(track.x - measurement.x, track.y - measurement.y)
                if dist < best_distance:
                    best_distance = dist
                    best_index = idx
            if best_index < 0:
                self._id_counter += 1
                self._tracks.append(
                    _Track(
                        id=measurement.id,
                        classification=measurement.classification,
                        x=measurement.x,
                        y=measurement.y,
                        yaw=measurement.yaw,
                        vx=measurement.vx,
                        vy=measurement.vy,
                        length=measurement.length,
                        width=measurement.width,
                        confidence=measurement.confidence,
                    )
                )
                used_tracks.add(len(self._tracks) - 1)
            else:
                track = self._tracks[best_index]
                used_tracks.add(best_index)
                residual_x = measurement.x - track.x
                residual_y = measurement.y - track.y
                alpha = self.config.tracker_alpha
                beta = self.config.tracker_beta
                track.x += alpha * residual_x
                track.y += alpha * residual_y
                if dt > 1e-6:
                    track.vx += beta / dt * residual_x
                    track.vy += beta / dt * residual_y
                track.yaw = measurement.yaw
                track.length = measurement.length
                track.width = measurement.width
                track.confidence = measurement.confidence
                track.misses = 0

        # 未关联轨迹累计漏检；超时后删除。
        keep: list[_Track] = []
        for idx, track in enumerate(self._tracks):
            if idx in used_tracks:
                keep.append(track)
                continue
            track.misses += 1
            if track.misses * dt <= self.config.track_timeout:
                keep.append(track)
        self._tracks = keep

        return [
            ObjectState(
                id=track.id,
                classification=track.classification,
                x=track.x,
                y=track.y,
                yaw=track.yaw,
                vx=track.vx,
                vy=track.vy,
                length=track.length,
                width=track.width,
                confidence=track.confidence,
            )
            for track in self._tracks
        ]
