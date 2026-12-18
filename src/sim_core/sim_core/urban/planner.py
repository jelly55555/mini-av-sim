"""城市路网局部规划：信号灯、停车让行、行人让行、终点停车。

保持旧工程的分层：全局路线由车道图 A* 生成；本模块只做速度包络、
停止线约束、行为状态和局部前视轨迹。交通灯状态由 world 提供；横向
车辆/行人使用感知跟踪结果，不读取真值语义字段。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from sim_core.geometry import smootherstep
from sim_core.types import (
    EgoState,
    ObjectState,
    Trajectory,
    TrajectoryPoint,
    VehicleParams,
)

from .scenario import UrbanScene


@dataclass
class UrbanPlanResult:
    trajectory: Trajectory
    behavior: str
    reason: str
    progress_s: float
    target_velocity: float
    stop_s: float | None = None
    signal_stop: bool = False
    yield_unsignalized: bool = False
    yield_pedestrian: bool = False
    active_signal_ids: tuple[str, ...] = ()
    active_unsignalized_ids: tuple[str, ...] = ()
    active_crosswalk_ids: tuple[str, ...] = ()
    lane_change_active: bool = False
    lane_change_direction: str = ""
    lane_change_reason: str = ""


@dataclass(frozen=True)
class _StopConstraint:
    kind: str  # signal | unsignalized | crosswalk
    identifier: str
    stop_s: float


@dataclass
class _LaneChange:
    from_lane: int
    to_lane: int
    start_s: float
    end_s: float
    from_offset: float
    to_offset: float
    reason: str


class UrbanLocalPlanner:
    def __init__(self, scene: UrbanScene, vehicle: VehicleParams) -> None:
        self.scene = scene
        self.vehicle = vehicle
        self.path = scene.route.path
        self.goal_s = float(self.path.s[-1])
        self.goal_idx = len(self.path.s) - 1
        self.planning = scene.scenario.planning
        self.simulation = scene.scenario.simulation
        self.progress_hint = 0
        self.progress_s = float(self.path.s[0])
        self.cross_track_error = 0.0
        self._crosswalk_active: dict[str, bool] = {
            item.config.id: False for item in scene.crosswalks
        }
        self._unsignalized_stop_start: dict[str, float | None] = {
            item.config.id: None for item in scene.intersections
        }
        self._unsignalized_stop_complete: dict[str, bool] = {
            item.config.id: False for item in scene.intersections
        }
        self.base_lane_id = str(scene.route.lane_ids[-1])
        self.base_lane = scene.network.get(self.base_lane_id)
        self.alternate_lane_id = scene.scenario.ego.lane_change_lane
        self.alternate_lane = (
            scene.network.get(self.alternate_lane_id)
            if self.alternate_lane_id is not None
            else None
        )
        self.lane_ids = (
            (self.base_lane_id, str(self.alternate_lane_id))
            if self.alternate_lane_id is not None
            else (self.base_lane_id,)
        )
        self.base_lane_y = float(self.base_lane.points[0, 1])
        self.lane_offsets = (
            (0.0,)
            if self.alternate_lane is None
            else (
                0.0,
                float(self.alternate_lane.points[0, 1]) - self.base_lane_y,
            )
        )
        self.current_lane = 0
        self._lane_change: _LaneChange | None = None
        self._lane_change_ready_s = float("-inf")

    def _update_progress(self, ego: EgoState) -> int:
        index, distance = self.path.nearest_index(
            ego.x, ego.y, hint=self.progress_hint
        )
        self.progress_hint = index
        self.progress_s = float(self.path.s[index])
        self.cross_track_error = float(distance)
        return index

    @staticmethod
    def _is_vehicle_near(
        objects: list[ObjectState], x: float, y: float, radius: float
    ) -> bool:
        for obj in objects:
            if obj.classification != "vehicle":
                continue
            if obj.speed <= 0.3:
                continue
            if math.hypot(obj.x - x, obj.y - y) <= radius:
                return True
        return False

    def _update_crosswalk_states(
        self, objects: list[ObjectState]
    ) -> tuple[set[str], set[str]]:
        """返回 active_crosswalk 与 relevant_crosswalk 集合。"""
        entry_y = float(self.planning.yield_enter_lateral)
        exit_y = float(self.planning.yield_exit_lateral)
        pedestrians = [obj for obj in objects if obj.classification == "pedestrian"]
        active: set[str] = set()
        relevant: set[str] = set()
        for runtime in self.scene.crosswalks:
            cw = runtime.config
            tracks = [
                obj
                for obj in pedestrians
                if abs(obj.x - cw.x) <= cw.half_length + 1.0
            ]
            if tracks:
                relevant.add(cw.id)
            currently_active = self._crosswalk_active.get(cw.id, False)
            if tracks:
                if currently_active:
                    if any(
                        abs(obj.y - self.base_lane_y) <= exit_y
                        for obj in tracks
                    ):
                        active.add(cw.id)
                        self._crosswalk_active[cw.id] = True
                    else:
                        self._crosswalk_active[cw.id] = False
                elif any(
                    abs(obj.y - self.base_lane_y) <= entry_y
                    for obj in tracks
                ):
                    active.add(cw.id)
                    self._crosswalk_active[cw.id] = True
            elif currently_active:
                # 感知短暂漏检时保持让行；行人到对侧后仍是可见目标，
                # 会走 tracks 分支按 exit_y 释放。
                active.add(cw.id)
            else:
                self._crosswalk_active[cw.id] = False
        return active, relevant

    @staticmethod
    def _is_crossing_vehicle(obj: ObjectState) -> bool:
        return (
            obj.speed > 0.5
            and abs(obj.vy) > abs(obj.vx) + 0.5
        )

    def _lane_center_y(self, lane_index: int) -> float:
        return self.base_lane_y + self.lane_offsets[lane_index]

    def _blocker_in_lane(
        self,
        objects: list[ObjectState],
        lane_index: int,
        ego: EgoState,
    ) -> ObjectState | None:
        """返回当前车道前方最近的需要避让车辆。"""
        lane_y = self._lane_center_y(lane_index)
        lane_width = self.scene.scenario.layout.lane_width
        lookahead = float(self.scene.scenario.ego.lane_change_lookahead)
        for obj in objects:
            if obj.classification != "vehicle":
                continue
            if abs(obj.y - lane_y) > 0.70 * lane_width:
                continue
            dx = obj.x - ego.x
            if dx <= 1.0 or dx > lookahead:
                continue
            if self._is_crossing_vehicle(obj):
                continue
            if obj.vx < -0.5:
                continue
            if obj.speed < 0.2:
                return obj
            if obj.vx > 0.5 and (
                ego.velocity - obj.speed > 0.8 or dx < 8.0
            ):
                return obj
        return None

    def _lane_clear(
        self,
        objects: list[ObjectState],
        lane_index: int,
        ego: EgoState,
        ignore_ids: set[str] | None = None,
    ) -> bool:
        lane_y = self._lane_center_y(lane_index)
        lane_width = self.scene.scenario.layout.lane_width
        behind = float(self.scene.scenario.ego.lane_change_clearance_behind)
        ahead = float(self.scene.scenario.ego.lane_change_clearance_ahead)
        for obj in objects:
            if ignore_ids is not None and obj.id in ignore_ids:
                continue
            if obj.classification != "vehicle":
                continue
            if abs(obj.y - lane_y) > 0.70 * lane_width:
                continue
            dx = obj.x - ego.x
            if dx < -behind or dx > ahead:
                continue
            if self._is_crossing_vehicle(obj):
                continue
            if obj.vx < -0.5:
                continue
            return False
        return True

    def _impending_intruder(
        self,
        objects: list[ObjectState],
        lane_index: int,
        ego: EgoState,
    ) -> ObjectState | None:
        """检测相邻车道中正在朝本车道切入的车辆。"""
        if len(self.lane_offsets) < 2:
            return None
        lane_y = self._lane_center_y(lane_index)
        other_y = self._lane_center_y(1 - lane_index)
        lane_width = self.scene.scenario.layout.lane_width
        lookahead = float(self.scene.scenario.ego.lane_change_lookahead)
        candidates: list[ObjectState] = []
        for obj in objects:
            if obj.classification != "vehicle":
                continue
            dx = obj.x - ego.x
            if dx <= 1.0 or dx > lookahead:
                continue
            if self._is_crossing_vehicle(obj):
                continue
            if obj.vx <= 0.5 or abs(obj.vy) <= 0.15:
                continue
            if abs(obj.y - lane_y) > 1.5 * lane_width:
                continue
            if abs(obj.y - other_y) > 1.5 * lane_width and abs(obj.y - lane_y) > 0.7 * lane_width:
                continue
            if (lane_y - obj.y) * obj.vy <= 0.05:
                continue
            candidates.append(obj)
        if not candidates:
            return None
        return min(candidates, key=lambda item: item.x - ego.x)

    def _advance_lane_change(self) -> None:
        if self._lane_change is None:
            return
        if self.progress_s >= self._lane_change.end_s - 1e-9:
            self.current_lane = self._lane_change.to_lane
            self._lane_change_ready_s = (
                self.progress_s
                + float(self.scene.scenario.ego.lane_change_cooldown)
            )
            self._lane_change = None

    def _maybe_start_lane_change(
        self,
        ego: EgoState,
        objects: list[ObjectState],
        constraints: list[_StopConstraint],
    ) -> None:
        ego_cfg = self.scene.scenario.ego
        if (
            self.alternate_lane_id is None
            or self._lane_change is not None
            or ego.velocity < 1.0
            or self.progress_s < self._lane_change_ready_s
            or self.goal_s - self.progress_s
            < ego_cfg.lane_change_length + 10.0
        ):
            return
        for constraint in constraints:
            if constraint.stop_s - self.progress_s <= ego_cfg.lane_change_length + 5.0:
                return

        current = self.current_lane
        target: int | None = None
        reason = ""
        if current == 0 and self.alternate_lane_id is not None:
            blocker = self._blocker_in_lane(objects, 0, ego)
            if blocker is None:
                blocker = self._impending_intruder(objects, 0, ego)
            ignore_ids = {blocker.id} if blocker is not None else None
            if blocker is not None and self._lane_clear(
                objects, 1, ego, ignore_ids
            ):
                target = 1
                direction = "左" if self.lane_offsets[1] > self.lane_offsets[0] else "右"
                reason = (
                    f"目标级感知检测到本车道前方 {blocker.id}，"
                    f"向{direction}变道"
                )
        elif current == 1:
            if self._lane_clear(objects, 0, ego):
                target = 0
                direction = "左" if self.lane_offsets[0] > self.lane_offsets[1] else "右"
                reason = f"目标车道已清空，向{direction}返回原车道"

        if target is None:
            return
        start_s = self.progress_s + 1.0
        self._lane_change = _LaneChange(
            from_lane=current,
            to_lane=target,
            start_s=start_s,
            end_s=start_s + float(ego_cfg.lane_change_length),
            from_offset=self.lane_offsets[current],
            to_offset=self.lane_offsets[target],
            reason=reason,
        )

    def _lateral_offset_at(self, s: float) -> float:
        if self._lane_change is None:
            return self.lane_offsets[self.current_lane]
        change = self._lane_change
        if s <= change.start_s:
            return change.from_offset
        if s >= change.end_s:
            return change.to_offset
        u = smootherstep((s - change.start_s) / (change.end_s - change.start_s))
        return change.from_offset + u * (change.to_offset - change.from_offset)

    def _constraints(
        self,
        ego: EgoState,
        objects: list[ObjectState],
        signals: dict[str, str],
        sim_time: float,
    ) -> tuple[list[_StopConstraint], dict[str, str]]:
        """计算当前所有有效的停止线约束与诊断信息。"""
        constraints: list[_StopConstraint] = []
        diagnostics: dict[str, str] = {}
        pass_margin = 0.5
        approach_window = max(float(self.planning.horizon), 20.0)

        for runtime in self.scene.intersections:
            inter = runtime.config
            stop_s = runtime.ego_stop_path_s
            if stop_s is None or self.progress_s > stop_s + pass_margin:
                if inter.kind == "unsignalized":
                    self._unsignalized_stop_start[inter.id] = None
                    self._unsignalized_stop_complete[inter.id] = False
                continue
            if stop_s - self.progress_s > approach_window:
                continue
            if inter.kind == "signalized":
                state = signals.get(inter.id, "red")
                should_stop = state == "red"
                if state == "yellow":
                    distance = max(stop_s - self.progress_s, 0.0)
                    stopping_distance = (
                        ego.velocity * ego.velocity
                        / (2.0 * max(self.planning.plan_decel, 0.1))
                    )
                    should_stop = distance > stopping_distance + 1.5
                if should_stop:
                    constraints.append(
                        _StopConstraint("signal", inter.id, stop_s)
                    )
                diagnostics[f"signal:{inter.id}"] = state
            else:
                near_stop = abs(self.progress_s - stop_s) <= 1.0
                low_speed = ego.velocity <= 0.15
                if (
                    not self._unsignalized_stop_complete[inter.id]
                    and near_stop
                    and low_speed
                ):
                    if self._unsignalized_stop_start[inter.id] is None:
                        self._unsignalized_stop_start[inter.id] = sim_time
                    if (
                        sim_time - self._unsignalized_stop_start[inter.id]
                        >= inter.stop_duration - 1e-9
                    ):
                        self._unsignalized_stop_complete[inter.id] = True
                conflict = self._is_vehicle_near(
                    objects,
                    inter.x,
                    0.0,
                    max(inter.conflict_radius, 0.1),
                )
                if not self._unsignalized_stop_complete[inter.id]:
                    active = True
                    reason = "完成无信号路口停车让行"
                elif conflict:
                    active = True
                    reason = "横向车辆仍在冲突区"
                else:
                    active = False
                    reason = "无信号路口已停稳且冲突区清空"
                if active:
                    constraints.append(
                        _StopConstraint("unsignalized", inter.id, stop_s)
                    )
                diagnostics[f"unsignalized:{inter.id}"] = reason

        active_crosswalk_ids, relevant_ids = self._update_crosswalk_states(objects)
        for runtime in self.scene.crosswalks:
            cw = runtime.config
            if runtime.stop_path_s is None:
                continue
            if self.progress_s > runtime.stop_path_s + 0.5:
                continue
            if cw.id in active_crosswalk_ids:
                constraints.append(
                    _StopConstraint("crosswalk", cw.id, runtime.stop_path_s)
                )
        diagnostics["crosswalk_relevant"] = ",".join(sorted(relevant_ids))
        return constraints, diagnostics

    def _speed_profile(self, active_stops: list[_StopConstraint]) -> np.ndarray:
        profile = self.path.base_speed_limit.copy()
        profile[self.goal_idx :] = 0.0
        for constraint in active_stops:
            index = self.path.index_of_s(constraint.stop_s)
            profile[index:] = 0.0
        for index in range(len(profile) - 2, -1, -1):
            ds = float(self.path.s[index + 1] - self.path.s[index])
            allowed = math.sqrt(
                max(profile[index + 1], 0.0) ** 2
                + 2.0 * self.planning.plan_decel * ds
            )
            if allowed < profile[index]:
                profile[index] = allowed
        return profile

    def _make_trajectory(
        self, profile: np.ndarray, start_idx: int, end_idx: int
    ) -> Trajectory:
        path = self.path
        points: list[TrajectoryPoint] = []
        elapsed = 0.0
        previous_speed = float(profile[start_idx])
        for index in range(start_idx, end_idx + 1):
            speed = float(profile[index])
            if index > start_idx:
                ds = float(path.s[index] - path.s[index - 1])
                elapsed += ds / max(0.5 * (speed + previous_speed), 0.3)
            if index + 1 < len(profile):
                ds_next = max(float(path.s[index + 1] - path.s[index]), 1e-6)
                acceleration = (
                    float(profile[index + 1]) ** 2 - speed * speed
                ) / (2.0 * ds_next)
            else:
                acceleration = 0.0
            acceleration = max(
                -self.simulation.max_brake,
                min(self.simulation.max_accel, acceleration),
            )
            points.append(
                TrajectoryPoint(
                    x=float(path.x[index]),
                    y=float(path.y[index])
                    + self._lateral_offset_at(float(path.s[index])),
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
        objects: list[ObjectState],
        signals: dict[str, str],
        sim_time: float,
    ) -> UrbanPlanResult:
        current_idx = self._update_progress(ego)
        self._advance_lane_change()
        constraints, diagnostics = self._constraints(
            ego, objects, signals, sim_time
        )
        self._maybe_start_lane_change(ego, objects, constraints)
        constraints.sort(key=lambda item: item.stop_s)
        active = [
            item
            for item in constraints
            if item.stop_s >= self.progress_s - 0.5
        ]
        profile = self._speed_profile(active)

        nearest = active[0] if active else None
        horizon_s = min(self.goal_s, self.progress_s + self.planning.horizon)
        if nearest is not None:
            horizon_s = max(self.progress_s, min(horizon_s, nearest.stop_s))
            # 已到停止线附近时把当前点也锁死，避免小速度向前蠕动。
            if self.progress_s >= nearest.stop_s - 0.2:
                profile[current_idx:] = 0.0
                horizon_s = self.progress_s
        end_idx = max(
            current_idx, self.path.index_of_s(horizon_s)
        )
        trajectory = self._make_trajectory(profile, current_idx, end_idx)

        active_signal_ids = tuple(
            item.identifier for item in active if item.kind == "signal"
        )
        active_unsignalized_ids = tuple(
            item.identifier for item in active if item.kind == "unsignalized"
        )
        active_crosswalk_ids = tuple(
            item.identifier for item in active if item.kind == "crosswalk"
        )

        goal_reached = (
            self.progress_s >= self.goal_s - self.simulation.goal_position_tolerance
            and ego.velocity <= self.simulation.goal_speed_tolerance
            and self.current_lane == 0
            and self._lane_change is None
        )
        if goal_reached:
            behavior = "GOAL_REACHED"
            reason = "已在目标点停稳"
            stop_s = None
        elif nearest is not None:
            if nearest.kind == "signal":
                state = diagnostics.get(f"signal:{nearest.identifier}", "red")
                behavior = "STOP_SIGNAL"
                reason = f"信号灯 {state}，停止线 s={nearest.stop_s:.1f}m"
            elif nearest.kind == "unsignalized":
                behavior = "YIELD_UNSIGNALIZED"
                reason = diagnostics.get(
                    f"unsignalized:{nearest.identifier}",
                    "无信号路口停车让行",
                )
            else:
                behavior = "YIELD_PEDESTRIAN"
                reason = f"人行横道 {nearest.identifier} 有行人，停止线 s={nearest.stop_s:.1f}m"
            stop_s = nearest.stop_s
        else:
            remaining = self.goal_s - self.progress_s
            braking_distance = ego.velocity * ego.velocity / (
                2.0 * max(self.planning.plan_decel, 0.1)
            )
            if remaining <= max(4.0, braking_distance + 3.0):
                behavior = "STOP_GOAL"
                reason = f"终点制动，距离 {remaining:.1f}m"
                stop_s = None
            else:
                behavior = "DRIVE"
                reason = (
                    self._lane_change.reason
                    if self._lane_change is not None
                    else "沿城市路网参考路径行驶"
                )
                stop_s = None

        lane_change_direction = ""
        if self._lane_change is not None:
            lane_change_direction = (
                "left"
                if self._lane_change.to_offset > self._lane_change.from_offset
                else "right"
            )

        return UrbanPlanResult(
            trajectory=trajectory,
            behavior=behavior,
            reason=reason,
            progress_s=float(self.progress_s),
            target_velocity=float(profile[current_idx]),
            stop_s=stop_s,
            signal_stop=behavior == "STOP_SIGNAL",
            yield_unsignalized=behavior == "YIELD_UNSIGNALIZED",
            yield_pedestrian=behavior == "YIELD_PEDESTRIAN",
            active_signal_ids=active_signal_ids,
            active_unsignalized_ids=active_unsignalized_ids,
            active_crosswalk_ids=active_crosswalk_ids,
            lane_change_active=self._lane_change is not None,
            lane_change_direction=lane_change_direction,
            lane_change_reason=(
                "" if self._lane_change is None else self._lane_change.reason
            ),
        )
