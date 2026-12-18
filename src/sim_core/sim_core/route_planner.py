"""自研 ReferencePath 数据结构。

城市路网和 AWSIM 自建链路共用这份参考路径；旧 2D 环线的车道图 A* 已移除。
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass(frozen=True)
class LaneChangeEvent:
    """在路线累计 s 处由 from_lane 换到 to_lane。"""

    s: float
    from_lane: int
    to_lane: int


@dataclass
class ReferencePath:
    """从起点到目标点的参考路径，采样点按路线累计 s 单调递增。"""

    s: np.ndarray
    x: np.ndarray
    y: np.ndarray
    yaw: np.ndarray
    kappa: np.ndarray
    d: np.ndarray
    lane: np.ndarray
    base_speed_limit: np.ndarray
    lane_changes: list[LaneChangeEvent] = field(default_factory=list)
    lane_change_length: float = 24.0

    def index_of_s(self, s: float) -> int:
        if s <= self.s[0]:
            return 0
        if s >= self.s[-1]:
            return len(self.s) - 1
        idx = int(np.searchsorted(self.s, s))
        if idx <= 0:
            return 0
        if idx >= len(self.s):
            return len(self.s) - 1
        return idx if abs(self.s[idx] - s) < abs(self.s[idx - 1] - s) else idx - 1

    def nearest_index(self, x: float, y: float, hint: int | None = None) -> tuple[int, float]:
        from .geometry import project_point_to_polyline

        points = np.column_stack([self.x, self.y])
        return project_point_to_polyline(points, np.array([x, y]), hint=hint)

    def lane_change_at(self, s: float) -> LaneChangeEvent | None:
        half = 0.5 * self.lane_change_length
        for event in self.lane_changes:
            if event.s - half <= s <= event.s + half:
                return event
        return None

    def lane_change_window(self, event: LaneChangeEvent) -> tuple[float, float]:
        half = 0.5 * self.lane_change_length
        return event.s - half, event.s + half

    def lane_at(self, s: float) -> int:
        idx = self.index_of_s(s)
        return int(self.lane[idx])
