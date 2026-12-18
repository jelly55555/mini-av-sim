"""城市路网世界：信号灯、横向动态车辆、静态车辆和过街行人。

所有参与者同时以 ``ObjectState`` 暴露给感知/规划/可视化；触发器和
信号灯由本模块按固定步长推进，保证 headless 回归可复现。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from sim_core.geometry import smootherstep, wrap_angle
from sim_core.types import ObjectState

from .model import Lane
from .scenario import CrossVehicleRuntime, RoadVehicleConfig, UrbanScene


@dataclass
class SignalSchedule:
    phases: tuple
    elapsed: float = 0.0
    index: int = 0
    total: float = field(init=False)

    def __post_init__(self) -> None:
        self.total = sum(float(item.duration) for item in self.phases)
        if self.total <= 0.0:
            raise ValueError("信号灯周期必须为正")

    @property
    def phase(self):
        return self.phases[self.index]

    @property
    def ew(self) -> str:
        return self.phase.ew

    @property
    def ns(self) -> str:
        return self.phase.ns

    def update(self, dt: float) -> list[tuple[int, int]]:
        """推进时间，返回 (旧相位, 新相位) 切换列表。"""
        transitions: list[tuple[int, int]] = []
        self.elapsed += float(dt)
        while self.elapsed >= float(self.phase.duration) - 1e-12:
            old = self.index
            self.elapsed -= float(self.phase.duration)
            self.index = (self.index + 1) % len(self.phases)
            transitions.append((old, self.index))
            if self.elapsed < 0.0:
                self.elapsed = 0.0
        return transitions


@dataclass
class _CrossEntry:
    runtime: CrossVehicleRuntime
    lane: Lane
    actor: ObjectState
    s: float
    speed: float = 0.0
    triggered: bool = True


@dataclass
class _PedestrianEntry:
    crosswalk: object
    actor: ObjectState
    start_y: float
    end_y: float
    speed: float
    progress: float = 0.0
    triggered: bool = False

    @property
    def sign(self) -> float:
        return 1.0 if self.end_y > self.start_y else -1.0

    @property
    def span(self) -> float:
        return abs(self.end_y - self.start_y)


@dataclass
class _RoadVehicleEntry:
    config: RoadVehicleConfig
    lane: Lane
    target_lane: Lane | None
    actor: ObjectState
    s: float
    speed: float = 0.0
    triggered: bool = False
    direction_sign: float = 1.0
    initial_side: int | None = None
    overtake_logged: bool = False
    lane_change_started: bool = False
    lane_change_completed: bool = False
    waiting_reason: str | None = None
    exited: bool = False


class UrbanWorld:
    def __init__(self, scene: UrbanScene) -> None:
        self.scene = scene
        self.scenario = scene.scenario
        self.time = 0.0
        self.pending_events: list[tuple[str, str]] = []
        self._actors: list[ObjectState] = []
        self._static_actors: list[ObjectState] = []
        self._cross_entries: list[_CrossEntry] = []
        self._road_entries: list[_RoadVehicleEntry] = []
        self._pedestrian_entries: list[_PedestrianEntry] = []
        self._signals: dict[str, SignalSchedule] = {}

        for item in self.scenario.static_vehicles:
            lane = scene.network.get(item.lane_id)
            x, y, yaw = lane.sample(item.s)
            actor = ObjectState(
                id=item.id,
                classification=item.classification,
                x=x,
                y=y,
                yaw=yaw,
                length=item.length,
                width=item.width,
                s=item.s,
            )
            self._static_actors.append(actor)
            self._actors.append(actor)

        for runtime in scene.cross_vehicles:
            lane = scene.network.get(runtime.lane_id)
            x, y, yaw = lane.sample(runtime.config.start_s)
            actor = ObjectState(
                id=runtime.config.id,
                classification=runtime.config.classification,
                x=x,
                y=y,
                yaw=yaw,
                length=runtime.config.length,
                width=runtime.config.width,
                s=runtime.config.start_s,
            )
            entry = _CrossEntry(
                runtime=runtime,
                lane=lane,
                actor=actor,
                s=runtime.config.start_s,
                triggered=runtime.config.mode != "triggered",
            )
            self._cross_entries.append(entry)
            self._actors.append(actor)

        for config in scene.road_vehicles:
            lane = scene.network.get(config.lane_id)
            target_lane = (
                scene.network.get(config.lane_change_to)
                if config.lane_change_to is not None
                else None
            )
            x, y, yaw = lane.sample(config.start_s)
            actor = ObjectState(
                id=config.id,
                classification=config.classification,
                x=x,
                y=y,
                yaw=yaw,
                length=config.length,
                width=config.width,
                s=config.start_s,
            )
            direction_sign = (
                1.0
                if float(lane.points[-1, 0] - lane.points[0, 0]) >= 0.0
                else -1.0
            )
            entry = _RoadVehicleEntry(
                config=config,
                lane=lane,
                target_lane=target_lane,
                actor=actor,
                s=float(config.start_s),
                triggered=config.trigger == "continuous",
                direction_sign=direction_sign,
            )
            self._road_entries.append(entry)
            if entry.triggered:
                self._actors.append(actor)

        for runtime in scene.crosswalks:
            cfg = runtime.config
            start_y = float(cfg.start_y)
            x = cfg.x
            actor = ObjectState(
                id=f"pedestrian_{cfg.id}",
                classification="pedestrian",
                x=x,
                y=start_y,
                yaw=wrap_angle(0.5 * math.pi if cfg.end_y > cfg.start_y else -0.5 * math.pi),
                length=cfg.length,
                width=cfg.width,
            )
            entry = _PedestrianEntry(
                crosswalk=runtime,
                actor=actor,
                start_y=start_y,
                end_y=float(cfg.end_y),
                speed=float(cfg.speed),
            )
            self._pedestrian_entries.append(entry)
            self._actors.append(actor)

        for intersection in self.scenario.intersections:
            if intersection.kind != "signalized":
                continue
            schedule = SignalSchedule(
                phases=intersection.phases,
                elapsed=0.0,
                index=0,
            )
            # phase_offset 允许配置从周期中间开始，便于调整自车到达时的灯色。
            total = schedule.total
            offset = float(intersection.phase_offset) % total
            remaining = offset
            for index, phase in enumerate(schedule.phases):
                if remaining < float(phase.duration):
                    schedule.index = index
                    schedule.elapsed = remaining
                    break
                remaining -= float(phase.duration)
            self._signals[intersection.id] = schedule

    @property
    def actors(self) -> list[ObjectState]:
        return list(self._actors)

    def signal_states_for_ego(self) -> dict[str, str]:
        return {signal_id: schedule.ew for signal_id, schedule in self._signals.items()}

    def signal_states(self) -> dict[str, dict[str, str]]:
        return {
            signal_id: {"ew": schedule.ew, "ns": schedule.ns}
            for signal_id, schedule in self._signals.items()
        }

    def _log(self, kind: str, message: str) -> None:
        self.pending_events.append((kind, message))

    def _update_signals(self, dt: float) -> None:
        for signal_id, schedule in self._signals.items():
            transitions = schedule.update(dt)
            for old, new in transitions:
                old_phase = schedule.phases[old]
                new_phase = schedule.phases[new]
                self._log(
                    "signal_phase_change",
                    f"{signal_id}: ew={old_phase.ew}->{new_phase.ew}, "
                    f"ns={old_phase.ns}->{new_phase.ns}",
                )

    def _update_cross_vehicles(self, dt: float) -> None:
        accel = max(0.5, min(3.0, self.scenario.simulation.max_accel))
        decel = max(1.0, min(4.0, self.scenario.simulation.max_brake))
        for entry in self._cross_entries:
            cfg = entry.runtime.config
            lane = entry.lane
            if not entry.triggered:
                target = 0.0
            else:
                target = min(float(cfg.speed), float(lane.speed_limit))
                if entry.s >= lane.length - 1e-6:
                    target = 0.0
                if entry.runtime.signal_stop_s is not None:
                    schedule = self._signals.get(cfg.intersection_id)
                    if schedule is None:
                        raise KeyError(
                            f"{cfg.id}: 信号车辆引用了不存在的信号灯 {cfg.intersection_id}"
                        )
                    stop_s = entry.runtime.signal_stop_s
                    if schedule.ns != "green" and entry.s < stop_s - 1e-6:
                        distance = max(stop_s - entry.s, 0.0)
                        target = min(
                            target,
                            math.sqrt(max(0.0, 2.0 * decel * distance)),
                        )
                        if distance <= 0.05:
                            target = 0.0
            if entry.speed < target:
                entry.speed = min(target, entry.speed + accel * dt)
            else:
                entry.speed = max(target, entry.speed - decel * dt)
            entry.s += entry.speed * dt
            if (
                entry.runtime.signal_stop_s is not None
                and self._signals[cfg.intersection_id].ns != "green"
                and entry.s > entry.runtime.signal_stop_s
                and entry.s - entry.speed * dt <= entry.runtime.signal_stop_s + 1e-6
            ):
                # 不允许在红灯时越过横街停止线。
                entry.s = min(entry.s, entry.runtime.signal_stop_s)
                entry.speed = 0.0
            if entry.s >= lane.length:
                entry.s = lane.length
                entry.speed = 0.0
            x, y, yaw = lane.sample(entry.s)
            entry.actor.x = x
            entry.actor.y = y
            entry.actor.yaw = yaw
            entry.actor.vx = math.cos(yaw) * entry.speed
            entry.actor.vy = math.sin(yaw) * entry.speed
            entry.actor.s = entry.s

    def _update_road_vehicle_triggers(
        self, ego_progress_s: float
    ) -> None:
        for entry in self._road_entries:
            if entry.triggered:
                continue
            cfg = entry.config
            if cfg.trigger == "ego_progress" and ego_progress_s >= cfg.trigger_progress_s:
                entry.triggered = True
                if entry.actor not in self._actors:
                    self._actors.append(entry.actor)
                self._log(
                    "road_vehicle_triggered",
                    f"{cfg.id}: 自车接近双向路段，车辆开始行驶",
                )

    @staticmethod
    def _road_pose(entry: _RoadVehicleEntry) -> tuple[float, float, float]:
        x, y, yaw = entry.lane.sample(entry.s)
        cfg = entry.config
        if (
            entry.target_lane is None
            or not entry.triggered
            or cfg.lane_change_length_s <= 1e-6
        ):
            return x, y, yaw
        if entry.s < cfg.lane_change_start_s:
            return x, y, yaw
        target_x, target_y, target_yaw = entry.target_lane.sample(entry.s)
        u = smootherstep(
            (entry.s - cfg.lane_change_start_s) / cfg.lane_change_length_s
        )
        yaw = wrap_angle(yaw + u * wrap_angle(target_yaw - yaw))
        return (1.0 - u) * x + u * target_x, (1.0 - u) * y + u * target_y, yaw

    def _road_signal_target(
        self, entry: _RoadVehicleEntry
    ) -> tuple[float, str] | None:
        """返回前方最近的信号灯停止线 s 和当前 EW 灯色。"""
        lane = entry.lane
        lane_width = float(self.scenario.layout.lane_width)
        direction = entry.direction_sign
        if abs(direction) < 0.5:
            return None
        start_x = float(lane.points[0, 0])
        candidates: list[tuple[float, float, str]] = []
        for intersection in self.scenario.intersections:
            if intersection.kind != "signalized":
                continue
            schedule = self._signals.get(intersection.id)
            if schedule is None:
                continue
            if direction > 0.0:
                stop_center_x = (
                    intersection.x
                    - lane_width
                    - 0.5
                    - 0.5 * entry.config.length
                )
                distance = stop_center_x - entry.actor.x
            else:
                stop_center_x = (
                    intersection.x
                    + lane_width
                    + 0.5
                    + 0.5 * entry.config.length
                )
                distance = entry.actor.x - stop_center_x
            if distance < 0.0:
                continue
            stop_s = (stop_center_x - start_x) / direction
            if stop_s < 0.0:
                continue
            candidates.append((max(distance, 0.0), stop_s, schedule.ew))
        if not candidates:
            return None
        _, stop_s, state = min(candidates, key=lambda item: item[0])
        return stop_s, state

    def _road_pedestrian_target(
        self, entry: _RoadVehicleEntry
    ) -> float | None:
        """行人正在横穿时，返回道路车辆前方最近横道的停车进度 s。"""
        lane = entry.lane
        lane_width = float(self.scenario.layout.lane_width)
        corridor_centers = [
            abs(float(self.scene.network.get(lane_id).points[0, 1]))
            for lane_id in ("east_right", "east_left", "west_inner", "west_outer")
            if lane_id in self.scene.network.lanes
        ]
        road_half = (max(corridor_centers) if corridor_centers else 0.0) + (
            0.5 * lane_width
        )
        direction = entry.direction_sign
        if abs(direction) < 0.5:
            return None
        start_x = float(lane.points[0, 0])
        candidates: list[tuple[float, float]] = []
        for crosswalk in self.scene.crosswalks:
            cfg = crosswalk.config
            if not any(
                abs(pedestrian.actor.x - cfg.x) <= cfg.half_length + 0.6
                and abs(pedestrian.actor.y) <= road_half + 0.4
                for pedestrian in self._pedestrian_entries
            ):
                continue
            if direction > 0.0:
                stop_center_x = (
                    cfg.x
                    - cfg.half_length
                    - cfg.yield_gap
                    - 0.5 * entry.config.length
                )
                distance = stop_center_x - entry.actor.x
            else:
                stop_center_x = (
                    cfg.x
                    + cfg.half_length
                    + cfg.yield_gap
                    + 0.5 * entry.config.length
                )
                distance = entry.actor.x - stop_center_x
            if distance < 0.0:
                continue
            stop_s = (stop_center_x - start_x) / direction
            if stop_s < 0.0:
                continue
            candidates.append((distance, stop_s))
        if not candidates:
            return None
        _, stop_s = min(candidates, key=lambda item: item[0])
        return stop_s

    def _update_road_vehicles(self, dt: float) -> None:
        accel = max(0.5, min(3.0, self.scenario.simulation.max_accel))
        decel = max(1.0, min(4.0, self.scenario.simulation.max_brake))
        for entry in self._road_entries:
            if entry.exited:
                continue
            cfg = entry.config
            lane = entry.lane
            signal_target = self._road_signal_target(entry) if entry.triggered else None
            signal_stop_s = signal_target[0] if signal_target is not None else None
            signal_state = signal_target[1] if signal_target is not None else None
            pedestrian_stop_s = (
                self._road_pedestrian_target(entry) if entry.triggered else None
            )
            stop_candidates: list[tuple[float, str]] = []
            if (
                signal_target is not None
                and signal_state != "green"
                and signal_stop_s is not None
            ):
                stop_candidates.append((signal_stop_s, "signal"))
            if pedestrian_stop_s is not None:
                stop_candidates.append((pedestrian_stop_s, "pedestrian"))
            active_stop_s: float | None = None
            active_stop_kind: str | None = None
            if stop_candidates:
                active_stop_s, active_stop_kind = min(
                    stop_candidates, key=lambda item: item[0] - entry.s
                )
            target = 0.0
            if entry.triggered:
                target = min(float(cfg.speed), float(lane.speed_limit))
                if entry.s >= lane.length - 1e-6:
                    target = 0.0
                if active_stop_s is not None:
                    distance = max(active_stop_s - entry.s, 0.0)
                    target = min(
                        target,
                        math.sqrt(max(0.0, 2.0 * decel * distance)),
                    )
                    if distance <= 0.05:
                        target = 0.0
            previous_s = entry.s
            if entry.speed < target:
                entry.speed = min(target, entry.speed + accel * dt)
            else:
                entry.speed = max(target, entry.speed - decel * dt)
            entry.s += entry.speed * dt
            if (
                entry.triggered
                and active_stop_s is not None
                and previous_s <= active_stop_s + 1e-6
                and entry.s > active_stop_s
            ):
                entry.s = active_stop_s
                entry.speed = 0.0
            if entry.s >= lane.length:
                entry.s = lane.length
                entry.speed = 0.0
                self._log(
                    "road_vehicle_exited",
                    f"{cfg.id}: 到达道路终点后驶出场景",
                )
                if entry.actor in self._actors:
                    self._actors.remove(entry.actor)
                entry.exited = True
                continue
            x, y, yaw = self._road_pose(entry)
            entry.actor.x = x
            entry.actor.y = y
            entry.actor.yaw = yaw
            entry.actor.vx = math.cos(yaw) * entry.speed
            entry.actor.vy = math.sin(yaw) * entry.speed
            entry.actor.s = entry.s
            stopped_at_stop = (
                entry.triggered
                and active_stop_s is not None
                and abs(entry.s - active_stop_s) <= 0.15
                and entry.speed <= 0.1
            )
            if stopped_at_stop and entry.waiting_reason is None:
                entry.waiting_reason = active_stop_kind
                event_type = (
                    "road_vehicle_signal_stop"
                    if active_stop_kind == "signal"
                    else "road_vehicle_pedestrian_stop"
                )
                self._log(
                    event_type,
                    f"{cfg.id}: "
                    + (
                        "红灯/黄灯前停车等待"
                        if active_stop_kind == "signal"
                        else "横道行人前停车让行"
                    ),
                )
            elif not stopped_at_stop and entry.waiting_reason is not None:
                previous_reason = entry.waiting_reason
                entry.waiting_reason = None
                event_type = (
                    "road_vehicle_signal_go"
                    if previous_reason == "signal"
                    else "road_vehicle_pedestrian_go"
                )
                self._log(
                    event_type,
                    f"{cfg.id}: "
                    + (
                        "信号放行，继续行驶"
                        if previous_reason == "signal"
                        else "行人通过，继续行驶"
                    ),
                )
            if entry.target_lane is not None and entry.triggered:
                cfg = entry.config
                if (
                    entry.s >= cfg.lane_change_start_s
                    and not entry.lane_change_started
                ):
                    entry.lane_change_started = True
                    self._log(
                        "road_vehicle_lane_change_start",
                        f"{cfg.id}: 开始从 {cfg.lane_id} 变道到 {cfg.lane_change_to}",
                    )
                if (
                    entry.s >= cfg.lane_change_start_s + cfg.lane_change_length_s
                    and not entry.lane_change_completed
                ):
                    entry.lane_change_completed = True
                    self._log(
                        "road_vehicle_lane_change_end",
                        f"{cfg.id}: 完成变道到 {cfg.lane_change_to}",
                    )

    def _update_overtake_events(self, ego_x: float | None) -> None:
        """记录同向道路车辆与自车的相对超车关系。

        双向路段的车道都是东西向平行直线；东向车道用 x 比较前后关系，
        足够判断“谁超过谁”。西向车道不参与该事件。
        """
        if ego_x is None:
            return
        for entry in self._road_entries:
            if (
                not entry.triggered
                or entry.overtake_logged
                or entry.direction_sign < 0.0
            ):
                continue
            side = 1 if entry.actor.x > ego_x else -1
            if entry.initial_side is None:
                # 等车辆真正进入活动区后再确定初始前后关系，避免触发瞬间误判。
                if entry.actor.s > 0.0 or entry.triggered:
                    entry.initial_side = side
                continue
            if side == entry.initial_side:
                continue
            if entry.initial_side > 0:
                self._log(
                    "ego_overtakes_vehicle",
                    f"{entry.actor.id}: 自车超过同向车辆",
                )
            else:
                self._log(
                    "vehicle_overtakes_ego",
                    f"{entry.actor.id}: 同向车辆超过自车",
                )
            entry.overtake_logged = True

    def _update_pedestrians(self, dt: float, ego_progress_s: float) -> None:
        for entry in self._pedestrian_entries:
            runtime = entry.crosswalk
            cfg = runtime.config
            if not entry.triggered and runtime.center_path_s is not None:
                if ego_progress_s >= runtime.center_path_s - cfg.trigger_distance:
                    entry.triggered = True
                    self._log(
                        "pedestrian_triggered",
                        f"{entry.actor.id}: 自车接近 {cfg.id}，行人开始过街",
                    )
            if not entry.triggered:
                continue
            if entry.progress < entry.span:
                entry.progress = min(entry.span, entry.progress + entry.speed * dt)
                entry.actor.y = entry.start_y + entry.sign * entry.progress
                entry.actor.vy = entry.sign * entry.speed
                if entry.progress >= entry.span:
                    entry.actor.vy = 0.0
                    self._log(
                        "pedestrian_finished_crossing",
                        f"{entry.actor.id}: 已到达横道对侧",
                    )
            else:
                entry.actor.vy = 0.0

    def update(
        self,
        dt: float,
        ego_progress_s: float,
        ego_x: float | None = None,
    ) -> None:
        self.time += float(dt)
        self._update_signals(dt)
        for entry in self._cross_entries:
            cfg = entry.runtime.config
            if entry.triggered:
                continue
            if entry.runtime.trigger_ego_s is None:
                continue
            if ego_progress_s >= entry.runtime.trigger_ego_s:
                entry.triggered = True
                self._log(
                    "cross_vehicle_triggered",
                    f"{cfg.id}: 自车接近无信号路口，横向车辆启动",
                )
        self._update_cross_vehicles(dt)
        self._update_road_vehicle_triggers(ego_progress_s)
        self._update_road_vehicles(dt)
        self._update_overtake_events(ego_x)
        self._update_pedestrians(dt, ego_progress_s)
