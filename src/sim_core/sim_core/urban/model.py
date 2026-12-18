"""城市路网几何、车道图与自研 A* 路线。

这一模块把旧 ``StadiumRoad`` 的单一 s/d 环线推广为“有向车道图 + 折线几何”：
每条车道是一条有宽度、限速、后继的有向折线，路口/支路/绕行支线都是
不同的车道。自研 A* 直接在车道图上搜索，路线拼接后仍生成旧框架可以
使用的 ``ReferencePath``（位置、yaw、曲率、限速、路径 s）。
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field

import numpy as np

from sim_core.geometry import wrap_angle
from sim_core.route_planner import ReferencePath


def _polyline_lengths(points: np.ndarray) -> tuple[np.ndarray, np.ndarray, float]:
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2 or len(points) < 2:
        raise ValueError("车道中心线至少需要两个二维点")
    segments = np.linalg.norm(np.diff(points, axis=0), axis=1)
    cumulative = np.concatenate([[0.0], np.cumsum(segments)])
    total = float(cumulative[-1])
    if total <= 1e-6:
        raise ValueError("车道长度必须为正")
    return segments, cumulative, total


def sample_polyline(points: np.ndarray, s: float) -> tuple[float, float, float]:
    """在折线上按弧长采样，返回 x/y/yaw。"""
    points = np.asarray(points, dtype=float)
    _, cumulative, total = _polyline_lengths(points)
    s = max(0.0, min(total, float(s)))
    index = int(np.searchsorted(cumulative, s, side="right") - 1)
    index = max(0, min(index, len(points) - 2))
    start, end = points[index], points[index + 1]
    length = max(float(cumulative[index + 1] - cumulative[index]), 1e-9)
    ratio = max(0.0, min(1.0, (s - cumulative[index]) / length))
    x = float(start[0] + ratio * (end[0] - start[0]))
    y = float(start[1] + ratio * (end[1] - start[1]))
    yaw = math.atan2(float(end[1] - start[1]), float(end[0] - start[0]))
    return x, y, yaw


@dataclass
class Lane:
    """一条有向车道。后继关系由场景构造器填入。"""

    id: str
    points: np.ndarray
    width: float
    speed_limit: float
    successors: tuple[str, ...] = ()
    length: float = field(init=False)
    cumulative: np.ndarray = field(init=False)

    def __post_init__(self) -> None:
        self.points = np.asarray(self.points, dtype=float)
        _, self.cumulative, self.length = _polyline_lengths(self.points)
        self.width = float(self.width)
        self.speed_limit = float(self.speed_limit)
        self.successors = tuple(self.successors)

    def sample(self, s: float) -> tuple[float, float, float]:
        return sample_polyline(self.points, s)


@dataclass
class UrbanRoute:
    """一条从起点车道入口到终点车道出口的路线。"""

    path: ReferencePath
    lane_ids: tuple[str, ...]
    lane_spans: tuple[tuple[str, float, float], ...]
    cost: float
    expansions: int
    blocked_lanes: tuple[str, ...]

    def path_s_for_lane_s(self, lane_id: str, local_s: float) -> float | None:
        for name, start, end in self.lane_spans:
            if name == lane_id and -1e-6 <= local_s <= (end - start) + 1e-6:
                return float(start + local_s)
        return None

    def lane_local_s_for_path_s(self, path_s: float) -> tuple[str, float] | None:
        for name, start, end in self.lane_spans:
            if start - 1e-6 <= path_s <= end + 1e-6:
                return name, float(path_s - start)
        return None


class UrbanNetwork:
    def __init__(self) -> None:
        self.lanes: dict[str, Lane] = {}
        # (intersection_id, "north"|"south") -> lane_id
        self.cross_lane_ids: dict[tuple[str, str], str] = {}
        self.lane_aliases: dict[str, str] = {}

    def add_lane(self, lane: Lane) -> None:
        if lane.id in self.lanes:
            raise ValueError(f"重复车道 id: {lane.id}")
        self.lanes[lane.id] = lane

    def get(self, lane_id: str) -> Lane:
        if lane_id not in self.lanes:
            raise KeyError(f"未知车道: {lane_id}")
        return self.lanes[lane_id]

    def plan_lane_route(
        self, start_lane: str, goal_lane: str, blocked_lanes: set[str] | None = None
    ) -> tuple[list[str], float, int]:
        """自研 A*：节点是车道入口，边权是当前车道长度。

        启发式 = 当前车道入口到目标车道出口的欧氏距离，可采纳且一致。
        """
        blocked = set(blocked_lanes or ())
        start = self.get(start_lane)
        goal = self.get(goal_lane)
        if start_lane in blocked:
            raise RuntimeError(f"起点车道被阻塞: {start_lane}")
        if goal_lane in blocked:
            raise RuntimeError(f"目标车道被阻塞: {goal_lane}")
        goal_end = goal.points[-1]

        def heuristic(lane: Lane) -> float:
            return float(math.hypot(lane.points[0, 0] - goal_end[0], lane.points[0, 1] - goal_end[1]))

        open_heap: list[tuple[float, float, str]] = [
            (heuristic(start), 0.0, start_lane)
        ]
        best: dict[str, float] = {start_lane: 0.0}
        came_from: dict[str, str] = {}
        closed: set[str] = set()
        expansions = 0
        reached = False
        while open_heap:
            _, cost, current_id = heapq.heappop(open_heap)
            if current_id in closed:
                continue
            if cost > best.get(current_id, float("inf")) + 1e-9:
                continue
            closed.add(current_id)
            expansions += 1
            if current_id == goal_lane:
                reached = True
                break
            current = self.get(current_id)
            step = current.length
            for successor_id in current.successors:
                if successor_id in blocked or successor_id in closed:
                    continue
                if successor_id not in self.lanes:
                    raise KeyError(
                        f"车道 {current_id} 的后继 {successor_id} 不存在"
                    )
                tentative = cost + step
                if tentative + 1e-9 >= best.get(successor_id, float("inf")):
                    continue
                best[successor_id] = tentative
                came_from[successor_id] = current_id
                heapq.heappush(
                    open_heap,
                    (tentative + heuristic(self.get(successor_id)), tentative, successor_id),
                )
        if not reached:
            raise RuntimeError(
                f"车道图找不到路线: {start_lane} -> {goal_lane}（blocked={sorted(blocked)}）"
            )
        route_ids = [goal_lane]
        while route_ids[-1] != start_lane:
            route_ids.append(came_from[route_ids[-1]])
        route_ids.reverse()
        cost = best[goal_lane] + goal.length
        return route_ids, float(cost), expansions

    @staticmethod
    def _resample(points: np.ndarray, step: float) -> tuple[np.ndarray, np.ndarray]:
        points = np.asarray(points, dtype=float)
        segments = np.linalg.norm(np.diff(points, axis=0), axis=1)
        cumulative = np.concatenate([[0.0], np.cumsum(segments)])
        total = float(cumulative[-1])
        if total <= 1e-6:
            raise ValueError("路线长度必须为正")
        s = np.arange(0.0, total, float(step))
        if s.size == 0 or total - s[-1] > 1e-9:
            s = np.append(s, total)
        x = np.interp(s, cumulative, points[:, 0])
        y = np.interp(s, cumulative, points[:, 1])
        return np.column_stack([x, y]), s

    def build_route(
        self,
        start_lane: str,
        goal_lane: str,
        blocked_lanes: set[str] | None = None,
        *,
        path_step: float,
        cruise_speed: float,
        max_lateral_accel: float,
        min_speed: float,
    ) -> UrbanRoute:
        route_ids, cost, expansions = self.plan_lane_route(
            start_lane, goal_lane, blocked_lanes
        )

        raw_points: list[np.ndarray] = []
        spans: list[tuple[str, float, float]] = []
        path_s = 0.0
        lane_lengths: list[float] = []
        for lane_id in route_ids:
            lane = self.get(lane_id)
            for point in lane.points:
                if not raw_points or np.linalg.norm(point - raw_points[-1]) > 1e-6:
                    raw_points.append(point)
            spans.append((lane_id, path_s, path_s + lane.length))
            lane_lengths.append(lane.length)
            path_s += lane.length

        resampled, s = self._resample(np.asarray(raw_points), float(path_step))
        x = resampled[:, 0]
        y = resampled[:, 1]
        dx = np.gradient(x, s, edge_order=2)
        dy = np.gradient(y, s, edge_order=2)
        ddx = np.gradient(dx, s, edge_order=2)
        ddy = np.gradient(dy, s, edge_order=2)
        yaw = np.array([wrap_angle(float(value)) for value in np.arctan2(dy, dx)])
        kappa = (dx * ddy - dy * ddx) / np.maximum(
            (dx * dx + dy * dy) ** 1.5, 1e-9
        )

        lane_ends = np.cumsum(lane_lengths)
        base_speed = np.full_like(s, float(cruise_speed), dtype=float)
        lane_index_for_sample = np.zeros(len(s), dtype=int)
        for i, s_value in enumerate(s):
            lane_index = int(np.searchsorted(lane_ends, s_value, side="left"))
            lane_index = min(lane_index, len(route_ids) - 1)
            lane_index_for_sample[i] = lane_index
            lane = self.get(route_ids[lane_index])
            speed = min(float(cruise_speed), float(lane.speed_limit))
            base_speed[i] = speed
        curvature_speed = np.sqrt(
            float(max_lateral_accel) / np.maximum(np.abs(kappa), 1e-6)
        )
        base_speed = np.minimum(base_speed, curvature_speed)
        base_speed = np.clip(base_speed, float(min_speed), float(cruise_speed))

        path = ReferencePath(
            s=s,
            x=x,
            y=y,
            yaw=yaw,
            kappa=kappa,
            d=np.zeros_like(s),
            lane=lane_index_for_sample,
            base_speed_limit=base_speed,
            lane_changes=[],
            lane_change_length=0.0,
        )
        return UrbanRoute(
            path=path,
            lane_ids=tuple(route_ids),
            lane_spans=tuple(spans),
            cost=cost,
            expansions=expansions,
            blocked_lanes=tuple(sorted(blocked_lanes or ())),
        )
