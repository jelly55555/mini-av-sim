"""自研 Lanelet2 地图路线规划（AWSIM Shinjuku 链路）。

用途：
  - 用 Lanelet2 读取真实地图的 lanelet、中心线和路由后继关系；
  - 用自研 A* 在 lanelet 图上搜索起点→目标路线；
  - 将路线中心线重采样/轻平滑为现有 `sim_core.route_planner.ReferencePath`，
    供后续自研控制器直接使用。

复用边界：
  - 仅把 Lanelet2 / autoware_lanelet2_extension_python 当作“地图文件格式与
    拓扑查询库”：读取 OSM、查询后继/换道候选；
  - 搜索（A*）、路径构造、平滑、曲率与速度包络全部在本模块实现；
  - 不调用 Autoware mission planner、behavior planner、A* 或场景仿真器。

坐标：
  - 本链路针对 AWSIM 的 nishishinjuku 场景。该地图没有 map_projector_info，
    与 AWSIM 地图坐标对齐的加载方式是 MGRS 投影、原点 (0,0,0)；
  - 如果换地图，需在配置中给出该地图的投影参数。当前只实现 MGRS 投影。

已知限制：
  - 第一版 A* 只使用 lanelet 后继边，不自动生成侧向换道边；因此要求
    起终点位于同一连续车道链上；
  - 不解析红绿灯/停车标志/限速 reg element，只读取 lanelet 的
    `speed_limit` 属性作为上限；
  - 真实交叉口的转向按 lanelet 后继进入，速度由曲率包络自动降低。
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from sim_core.geometry import smootherstep, wrap_angle
from sim_core.route_planner import LaneChangeEvent, ReferencePath

from .config import OvertakeConfig

# 先注册 Autoware lanelet2 自定义规则元素，再加载 OSM；否则 road_marking
# 等 primitive 会在 lanelet2 解析阶段大量报错。
import autoware_lanelet2_extension_python.regulatory_elements  # noqa: F401
import lanelet2
from autoware_lanelet2_extension_python.projection import MGRSProjector
from lanelet2.io import Origin, load


@dataclass
class LaneletRoute:
    path: ReferencePath
    lanelet_ids: list[int]
    length: float
    map_speed_limit_mps: float | None
    expansions: int
    cost: float


class LaneletRouter:
    """加载 Lanelet2 地图并执行自研 A* 路线搜索。"""

    def __init__(self, map_path: str | Path, mgrs_origin=(0.0, 0.0, 0.0)) -> None:
        self.map_path = Path(map_path)
        self.origin = Origin(
            float(mgrs_origin[0]), float(mgrs_origin[1]), float(mgrs_origin[2])
        )
        self.projector = MGRSProjector(self.origin)
        self.lanelet_map = load(str(self.map_path), self.projector)
        rules = lanelet2.traffic_rules.create(
            lanelet2.traffic_rules.Locations.Germany,
            lanelet2.traffic_rules.Participants.Vehicle,
        )
        self.routing_graph = lanelet2.routing.RoutingGraph(self.lanelet_map, rules)
        self._centerline_cache: dict[int, np.ndarray] = {}
        self._length_cache: dict[int, float] = {}

    # ------------------------------------------------------------------
    # 地图几何工具
    # ------------------------------------------------------------------
    def _centerline(self, lanelet_id: int) -> np.ndarray:
        """返回清洗后的 lanelet 中心线 (N,2)；相邻重复点会被去掉。"""
        if lanelet_id in self._centerline_cache:
            return self._centerline_cache[lanelet_id]
        lanelet = self.lanelet_map.laneletLayer.get(lanelet_id)
        if lanelet is None:
            raise KeyError(f"lanelet 不存在: {lanelet_id}")
        raw = np.array([[point.x, point.y] for point in lanelet.centerline], dtype=float)
        kept = [raw[0]]
        for point in raw[1:]:
            if math.hypot(point[0] - kept[-1][0], point[1] - kept[-1][1]) > 1e-3:
                kept.append(point)
        cleaned = np.asarray(kept, dtype=float)
        self._centerline_cache[lanelet_id] = cleaned
        return cleaned

    def _lanelet_length(self, lanelet_id: int) -> float:
        if lanelet_id not in self._length_cache:
            points = self._centerline(lanelet_id)
            self._length_cache[lanelet_id] = float(
                np.linalg.norm(np.diff(points, axis=0), axis=1).sum()
            )
        return self._length_cache[lanelet_id]

    def _speed_limit(self, lanelet_id: int) -> float | None:
        lanelet = self.lanelet_map.laneletLayer.get(lanelet_id)
        attributes = dict(lanelet.attributes)
        raw = attributes.get("speed_limit")
        if raw is None:
            return None
        value = float(raw)
        # Autoware 的 lanelet speed_limit 约定单位是 km/h。
        return value / 3.6

    def _per_lanelet_speed_limit(
        self, lanelet_ids: list[int], s: np.ndarray
    ) -> np.ndarray:
        """按路线累计 s 为每个采样点取所在 lanelet 的限速。

        speed_limit 是 lanelet 的局部属性，不能拿整条路线的最小值覆盖
        全程；否则起点一段 40km/h 的 lanelet 会把后续 50/60km/h 路段
        也压到 40。路段长度使用同一条中心线的二维累计长度，与 A*
        拼接/裁剪和 ReferencePath 的 s 对齐。
        """
        limits = np.full(len(s), np.inf)
        cursor = 0.0
        for lanelet_id in lanelet_ids:
            length = self._lanelet_length(lanelet_id)
            limit = self._speed_limit(lanelet_id)
            if limit is not None and length > 1e-9:
                mask = (s >= cursor - 1e-6) & (s < cursor + length - 1e-6)
                limits[mask] = np.minimum(limits[mask], limit)
            cursor += length
        return limits

    def _point_at_progress(self, lanelet_id: int, progress: float) -> np.ndarray:
        points = self._centerline(lanelet_id)
        lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
        cumulative = np.concatenate([[0.0], np.cumsum(lengths)])
        progress = min(max(progress, 0.0), float(cumulative[-1]))
        x = np.interp(progress, cumulative, points[:, 0])
        y = np.interp(progress, cumulative, points[:, 1])
        return np.array([x, y])

    # ------------------------------------------------------------------
    # 自研 A*
    # ------------------------------------------------------------------
    def _search(
        self,
        start_lanelet_id: int,
        goal_lanelet_id: int,
        goal_point: np.ndarray,
    ) -> tuple[list[int], float, int]:
        """在 lanelet 后继图上做 A*。

        代价：
          每条后继边的代价 = 当前 lanelet 中心线长度；
          启发式 = 当前 lanelet 入口到目标点的欧氏距离（≤ 沿车道长度，
          且与边代价满足三角不等式）。
        为了可追溯，结果同时返回展开节点数和累计中心线长度。
        """
        start = self.lanelet_map.laneletLayer.get(start_lanelet_id)
        goal = self.lanelet_map.laneletLayer.get(goal_lanelet_id)
        if start is None or goal is None:
            raise KeyError("起点或目标 lanelet 不在当前地图中")

        def heuristic(lanelet_id: int) -> float:
            entry = self._centerline(lanelet_id)[0]
            return float(math.hypot(entry[0] - goal_point[0], entry[1] - goal_point[1]))

        open_heap = [(heuristic(start_lanelet_id), 0.0, start_lanelet_id)]
        best_cost: dict[int, float] = {start_lanelet_id: 0.0}
        came_from: dict[int, int] = {}
        closed: set[int] = set()
        expansions = 0

        while open_heap:
            _, cost_to_node, current_id = heapq.heappop(open_heap)
            if current_id in closed:
                continue
            if cost_to_node > best_cost.get(current_id, float("inf")) + 1e-9:
                continue
            closed.add(current_id)
            expansions += 1
            if current_id == goal_lanelet_id:
                break

            current = self.lanelet_map.laneletLayer.get(current_id)
            step_cost = self._lanelet_length(current_id)
            for successor in self.routing_graph.following(current):
                successor_id = int(successor.id)
                if successor_id in closed:
                    continue
                tentative = cost_to_node + step_cost
                if tentative + 1e-9 >= best_cost.get(successor_id, float("inf")):
                    continue
                best_cost[successor_id] = tentative
                came_from[successor_id] = current_id
                heapq.heappush(
                    open_heap,
                    (
                        tentative + heuristic(successor_id),
                        tentative,
                        successor_id,
                    ),
                )

        if goal_lanelet_id != start_lanelet_id and goal_lanelet_id not in came_from:
            raise RuntimeError(
                f"在 lanelet 后继图中找不到 {start_lanelet_id} -> {goal_lanelet_id} 的路线"
            )
        route_ids = [goal_lanelet_id]
        while route_ids[-1] != start_lanelet_id:
            route_ids.append(came_from[route_ids[-1]])
        route_ids.reverse()
        # 回到入口的累计长度；路径实际长度 = 该值 + 目标 lanelet 内进度。
        cost = sum(self._lanelet_length(lanelet_id) for lanelet_id in route_ids[:-1])
        return route_ids, float(cost), expansions

    # ------------------------------------------------------------------
    # 路径生成
    # ------------------------------------------------------------------
    def _resample_polyline(self, points: np.ndarray, step: float) -> tuple[np.ndarray, np.ndarray]:
        segment_lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
        cumulative = np.concatenate([[0.0], np.cumsum(segment_lengths)])
        total = float(cumulative[-1])
        if total < 1e-6:
            raise ValueError("lanelet 中心线长度过短")
        samples = np.arange(0.0, total, step)
        if samples.size == 0 or total - samples[-1] > 1e-9:
            samples = np.append(samples, total)
        x = np.interp(samples, cumulative, points[:, 0])
        y = np.interp(samples, cumulative, points[:, 1])
        return np.column_stack([x, y]), samples

    @staticmethod
    def _smooth(values: np.ndarray, window: int, passes: int) -> np.ndarray:
        if passes <= 0 or window <= 1:
            return values
        kernel = np.ones(window, dtype=float) / float(window)
        radius = window // 2
        smoothed = values
        for _ in range(passes):
            smoothed = np.convolve(
                np.pad(smoothed, (radius, radius), mode="edge"), kernel, mode="valid"
            )
        return smoothed

    def plan(
        self,
        start_lanelet_id: int,
        goal_lanelet_id: int,
        goal_progress: float | None,
        *,
        cruise_speed: float,
        max_lateral_accel: float,
        path_step: float,
        smoothing_window: int,
        smoothing_passes: int,
        min_speed: float,
    ) -> LaneletRoute:
        goal_length = self._lanelet_length(goal_lanelet_id)
        if goal_progress is None:
            goal_progress = goal_length
        goal_progress = float(np.clip(goal_progress, 0.0, goal_length))
        goal_point = self._point_at_progress(goal_lanelet_id, goal_progress)

        lanelet_ids, entrance_cost, expansions = self._search(
            start_lanelet_id, goal_lanelet_id, goal_point
        )
        if goal_progress <= 1e-6:
            raise ValueError("goal_progress 必须大于 0")
        target_length = entrance_cost + goal_progress

        # 拼接路线中心线，丢弃 lanelet 接缝处重复点，再裁剪到目标长度。
        raw_points: list[np.ndarray] = []
        for lanelet_id in lanelet_ids:
            for point in self._centerline(lanelet_id):
                if not raw_points or np.linalg.norm(point - raw_points[-1]) > 1e-6:
                    raw_points.append(point)
        raw = np.asarray(raw_points, dtype=float)
        segment_lengths = np.linalg.norm(np.diff(raw, axis=0), axis=1)
        cumulative = np.concatenate([[0.0], np.cumsum(segment_lengths)])
        total_raw = float(cumulative[-1])
        if target_length > total_raw + 1e-3:
            raise RuntimeError(
                f"目标进度超过路线几何长度: {goal_progress:.2f} > {goal_length:.2f}"
            )
        if target_length < total_raw - 1e-6:
            x_end = np.interp(target_length, cumulative, raw[:, 0])
            y_end = np.interp(target_length, cumulative, raw[:, 1])
            keep = cumulative < target_length - 1e-9
            raw = np.vstack([raw[keep], [x_end, y_end]])

        resampled, s = self._resample_polyline(raw, path_step)
        x = self._smooth(resampled[:, 0], smoothing_window, smoothing_passes)
        y = self._smooth(resampled[:, 1], smoothing_window, smoothing_passes)

        dx = np.gradient(x, s, edge_order=2)
        dy = np.gradient(y, s, edge_order=2)
        ddx = np.gradient(dx, s, edge_order=2)
        ddy = np.gradient(dy, s, edge_order=2)
        yaw = np.array([wrap_angle(float(value)) for value in np.arctan2(dy, dx)])
        kappa = (dx * ddy - dy * ddx) / np.maximum((dx * dx + dy * dy) ** 1.5, 1e-9)

        speed_limits = [
            value
            for value in (self._speed_limit(lanelet_id) for lanelet_id in lanelet_ids)
            if value is not None
        ]
        map_speed_limit = min(speed_limits) if speed_limits else None
        curvature_speed = np.sqrt(
            max_lateral_accel / np.maximum(np.abs(kappa), 1e-6)
        )
        base_speed = np.minimum(cruise_speed, curvature_speed)
        base_speed = np.minimum(
            base_speed,
            self._per_lanelet_speed_limit(lanelet_ids, s),
        )
        base_speed = np.clip(base_speed, min(min_speed, cruise_speed), cruise_speed)

        path = ReferencePath(
            s=s,
            x=x,
            y=y,
            yaw=yaw,
            kappa=kappa,
            d=np.zeros_like(s),
            lane=np.zeros(len(s), dtype=int),
            base_speed_limit=base_speed,
            lane_changes=[],
            lane_change_length=0.0,
        )
        return LaneletRoute(
            path=path,
            lanelet_ids=lanelet_ids,
            length=float(s[-1]),
            map_speed_limit_mps=map_speed_limit,
            expansions=expansions,
            cost=entrance_cost + goal_progress,
        )

    def plan_from_config(
        self,
        route_cfg,
        lane_follow_cfg,
        overtake_cfg: OvertakeConfig | None = None,
    ) -> LaneletRoute:
        """按链路配置规划路线；支持起点换道和后半程超车弯道。"""
        kwargs = {
            "cruise_speed": lane_follow_cfg.cruise_speed,
            "max_lateral_accel": lane_follow_cfg.max_lateral_accel,
            "path_step": lane_follow_cfg.path_step,
            "smoothing_window": lane_follow_cfg.smoothing_window,
            "smoothing_passes": lane_follow_cfg.smoothing_passes,
            "min_speed": lane_follow_cfg.min_speed,
        }
        if route_cfg.initial_lane_change_to is None:
            route = self.plan(
                route_cfg.start_lanelet,
                route_cfg.goal_lanelet,
                route_cfg.goal_progress,
                **kwargs,
            )
            base_lanelet_ids = route.lanelet_ids
        else:
            route = self.plan_with_initial_lane_change(
                route_cfg.start_lanelet,
                route_cfg.initial_lane_change_to,
                route_cfg.initial_lane_change_start_s,
                route_cfg.initial_lane_change_length_s,
                route_cfg.goal_lanelet,
                route_cfg.goal_progress,
                **kwargs,
            )
            # plan_with_initial_lane_change 把 start_lanelet 额外放在
            # lanelet_ids 首位；ReferencePath 的 s 仍从换道目标 lanelet
            # 起点计数，超车窗口映射要使用换道后的基础 lanelet 序列。
            base_lanelet_ids = route.lanelet_ids[1:]
        if overtake_cfg is not None and overtake_cfg.enabled:
            route = self._apply_overtake_lane_change(
                route,
                base_lanelet_ids,
                overtake_cfg,
                lane_follow_cfg.max_lateral_accel,
                lane_follow_cfg.cruise_speed,
                lane_follow_cfg.min_speed,
            )
        return route

    def _apply_overtake_lane_change(
        self,
        route: LaneletRoute,
        base_lanelet_ids: list[int],
        overtake_cfg: OvertakeConfig,
        max_lateral_accel: float,
        cruise_speed: float,
        min_speed: float,
    ) -> LaneletRoute:
        """把后半程路径临时偏移到右侧相邻车道，再回到原车道。

        只改变 x/y/yaw/kappa 和速度包络，不改变 A* 的 lanelet 链与信号
        停止线。右侧相邻 lanelet 由 RoutingGraph 的 ``right`` 查询自动
        选取，因此跨 136→3001047→3001077 的连续右车道也能正确处理。
        """
        path = route.path
        s = path.s
        out_start = float(overtake_cfg.out_start_s)
        out_end = float(overtake_cfg.out_end_s)
        return_start = float(overtake_cfg.return_start_s)
        return_end = float(overtake_cfg.return_end_s)
        if (
            out_start < 0.0
            or out_end <= out_start
            or return_start <= out_end
            or return_end <= return_start
        ):
            raise ValueError("overtake 窗口参数无效")
        if return_end > float(s[-1]) + 1e-6:
            raise ValueError(
                f"overtake.return_end_s={return_end:.2f} 超出路线长度 {s[-1]:.2f}"
            )
        active_indices = np.flatnonzero(
            (s >= out_start - 1e-9) & (s <= return_end + 1e-9)
        )
        if len(active_indices) == 0:
            raise ValueError("overtake 窗口内没有路线采样点")

        base_lengths = np.array(
            [self._lanelet_length(lanelet_id) for lanelet_id in base_lanelet_ids],
            dtype=float,
        )
        boundaries = np.concatenate([[0.0], np.cumsum(base_lengths)])
        new_x = path.x.copy()
        new_y = path.y.copy()
        neighbor_cache: dict[int, tuple[np.ndarray, np.ndarray]] = {}

        for sample_index in active_indices:
            sample_s = float(s[sample_index])
            lanelet_index = int(
                np.clip(
                    np.searchsorted(boundaries, sample_s, side="right") - 1,
                    0,
                    len(base_lanelet_ids) - 1,
                )
            )
            route_lanelet_id = int(base_lanelet_ids[lanelet_index])
            route_lanelet = self.lanelet_map.laneletLayer.get(route_lanelet_id)
            neighbor = None
            for method_name in ("right", "adjacentRight"):
                try:
                    candidate = getattr(self.routing_graph, method_name)(
                        route_lanelet
                    )
                except Exception:
                    candidate = None
                if candidate is not None:
                    neighbor = candidate
                    break
            if neighbor is None:
                raise ValueError(
                    f"overtake 需要 lanelet {route_lanelet_id} 的右侧相邻车道，"
                    "但 RoutingGraph 未返回 right 邻居"
                )
            neighbor_id = int(neighbor.id)
            if neighbor_id not in neighbor_cache:
                neighbor_points = self._centerline(neighbor_id)
                neighbor_lengths = np.linalg.norm(
                    np.diff(neighbor_points, axis=0), axis=1
                )
                neighbor_cumulative = np.concatenate(
                    [[0.0], np.cumsum(neighbor_lengths)]
                )
                neighbor_cache[neighbor_id] = (
                    neighbor_points,
                    neighbor_cumulative,
                )
            neighbor_points, neighbor_cumulative = neighbor_cache[neighbor_id]
            fraction = (
                (sample_s - boundaries[lanelet_index])
                / max(base_lengths[lanelet_index], 1e-6)
            )
            target_distance = float(
                np.clip(fraction, 0.0, 1.0) * neighbor_cumulative[-1]
            )
            target_x = float(
                np.interp(
                    target_distance,
                    neighbor_cumulative,
                    neighbor_points[:, 0],
                )
            )
            target_y = float(
                np.interp(
                    target_distance,
                    neighbor_cumulative,
                    neighbor_points[:, 1],
                )
            )

            if sample_s < out_end:
                alpha = smootherstep(
                    (sample_s - out_start) / (out_end - out_start)
                )
            elif sample_s <= return_start:
                alpha = 1.0
            else:
                alpha = 1.0 - smootherstep(
                    (sample_s - return_start)
                    / (return_end - return_start)
                )
            alpha = min(max(float(alpha), 0.0), 1.0)
            new_x[sample_index] = (
                path.x[sample_index]
                + alpha * (target_x - path.x[sample_index])
            )
            new_y[sample_index] = (
                path.y[sample_index]
                + alpha * (target_y - path.y[sample_index])
            )

        dx = np.gradient(new_x, s, edge_order=2)
        dy = np.gradient(new_y, s, edge_order=2)
        ddx = np.gradient(dx, s, edge_order=2)
        ddy = np.gradient(dy, s, edge_order=2)
        yaw = np.array(
            [wrap_angle(float(value)) for value in np.arctan2(dy, dx)]
        )
        kappa = (dx * ddy - dy * ddx) / np.maximum(
            (dx * dx + dy * dy) ** 1.5, 1e-9
        )
        curvature_speed = np.sqrt(
            max_lateral_accel / np.maximum(np.abs(kappa), 1e-6)
        )
        base_speed_limit = np.minimum(
            path.base_speed_limit,
            curvature_speed,
        )
        base_speed_limit = np.clip(
            base_speed_limit,
            min(min_speed, cruise_speed),
            cruise_speed,
        )
        path.x = new_x
        path.y = new_y
        path.yaw = yaw
        path.kappa = kappa
        path.base_speed_limit = base_speed_limit
        return route

    def plan_with_initial_lane_change(
        self,
        start_lanelet_id: int,
        lane_change_lanelet_id: int,
        lane_change_start_s: float,
        lane_change_length_s: float,
        goal_lanelet_id: int,
        goal_progress: float | None,
        *,
        cruise_speed: float,
        max_lateral_accel: float,
        path_step: float,
        smoothing_window: int,
        smoothing_passes: int,
        min_speed: float,
    ) -> LaneletRoute:
        """起点处自 256 换到相邻车道 255，再沿用自研 A* 到目标。

        当前只实现起点相邻车道换道：两条 lanelet 必须侧向相邻，换道窗口
        必须同时落在两条 lanelet 的纵向范围内。换道后的其余路线仍由
        ``self.plan(lane_change_lanelet_id, ...)`` 的自研 A* 生成。
        """
        start_lanelet = self.lanelet_map.laneletLayer.get(start_lanelet_id)
        change_lanelet = self.lanelet_map.laneletLayer.get(lane_change_lanelet_id)
        if start_lanelet is None or change_lanelet is None:
            raise KeyError("起点或初始换道 lanelet 不存在")
        if start_lanelet_id == lane_change_lanelet_id:
            raise ValueError("初始换道目标不能与起点 lanelet 相同")
        adjacent_ids: set[int] = set()
        for method_name in ("adjacentLeft", "adjacentRight", "left", "right"):
            try:
                neighbor = getattr(self.routing_graph, method_name)(start_lanelet)
            except Exception:
                neighbor = None
            if neighbor is not None:
                adjacent_ids.add(int(neighbor.id))
        if int(lane_change_lanelet_id) not in adjacent_ids:
            raise ValueError(
                f"lanelet {start_lanelet_id} 与 {lane_change_lanelet_id} 不是相邻车道"
            )
        start_length = self._lanelet_length(start_lanelet_id)
        change_length = self._lanelet_length(lane_change_lanelet_id)
        change_end_s = lane_change_start_s + lane_change_length_s
        if lane_change_start_s < 0.0 or lane_change_length_s <= 0.0:
            raise ValueError("初始换道窗口参数无效")
        if change_end_s > min(start_length, change_length) + 1e-6:
            raise ValueError(
                "初始换道窗口超出 lanelet 纵向范围: "
                f"end={change_end_s:.2f}, start_len={start_length:.2f}, "
                f"target_len={change_length:.2f}"
            )

        base = self.plan(
            lane_change_lanelet_id,
            goal_lanelet_id,
            goal_progress,
            cruise_speed=cruise_speed,
            max_lateral_accel=max_lateral_accel,
            path_step=path_step,
            smoothing_window=smoothing_window,
            smoothing_passes=smoothing_passes,
            min_speed=min_speed,
        )
        s = base.path.s.copy()
        start_points = self._centerline(start_lanelet_id)
        start_cumulative = np.concatenate(
            [
                [0.0],
                np.cumsum(
                    np.linalg.norm(
                        np.diff(start_points, axis=0), axis=1
                    )
                ),
            ]
        )
        x = base.path.x.copy()
        y = base.path.y.copy()
        window = s <= change_end_s + 1e-9
        if np.any(window):
            x_start = np.interp(
                s[window], start_cumulative, start_points[:, 0]
            )
            y_start = np.interp(
                s[window], start_cumulative, start_points[:, 1]
            )
            progress = np.clip(
                (s[window] - lane_change_start_s) / lane_change_length_s,
                0.0,
                1.0,
            )
            alpha = np.array([smootherstep(float(value)) for value in progress])
            x[window] = x_start + (x[window] - x_start) * alpha
            y[window] = y_start + (y[window] - y_start) * alpha

        dx = np.gradient(x, s, edge_order=2)
        dy = np.gradient(y, s, edge_order=2)
        ddx = np.gradient(dx, s, edge_order=2)
        ddy = np.gradient(dy, s, edge_order=2)
        yaw = np.array(
            [wrap_angle(float(value)) for value in np.arctan2(dy, dx)]
        )
        kappa = (dx * ddy - dy * ddx) / np.maximum(
            (dx * dx + dy * dy) ** 1.5, 1e-9
        )
        speed_limits = [
            value
            for value in (
                self._speed_limit(lanelet_id)
                for lanelet_id in [start_lanelet_id, *base.lanelet_ids]
            )
            if value is not None
        ]
        map_speed_limit = min(speed_limits) if speed_limits else None
        curvature_speed = np.sqrt(
            max_lateral_accel / np.maximum(np.abs(kappa), 1e-6)
        )
        base_speed = np.minimum(cruise_speed, curvature_speed)
        base_speed = np.minimum(
            base_speed,
            self._per_lanelet_speed_limit(base.lanelet_ids, s),
        )
        start_limit = self._speed_limit(start_lanelet_id)
        if start_limit is not None:
            base_speed = np.where(
                s <= change_end_s + 1e-9,
                np.minimum(base_speed, start_limit),
                base_speed,
            )
        base_speed = np.clip(
            base_speed, min(min_speed, cruise_speed), cruise_speed
        )
        lane_change_event = LaneChangeEvent(
            s=float(lane_change_start_s + 0.5 * lane_change_length_s),
            from_lane=0,
            to_lane=1,
        )
        path = ReferencePath(
            s=s,
            x=x,
            y=y,
            yaw=yaw,
            kappa=kappa,
            d=base.path.d,
            lane=base.path.lane,
            base_speed_limit=base_speed,
            lane_changes=[lane_change_event],
            lane_change_length=float(lane_change_length_s),
        )
        return LaneletRoute(
            path=path,
            lanelet_ids=[start_lanelet_id, *base.lanelet_ids],
            length=float(s[-1]),
            map_speed_limit_mps=map_speed_limit,
            expansions=base.expansions,
            cost=base.cost,
        )
