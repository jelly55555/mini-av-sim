"""城市路网场景配置与几何构建。

场景由“多车道有向车道图 + 交叉口 + 人行横道 + 其他车辆/行人”组成。
本版是演示场景：整条主走廊是双向四车道（每方向两车道），包含一个信号灯
路口、一个无信号/停车让行路口、两个过街行人斑马线、静态故障车以及会
动态变道的同向车辆；对向车道也有车辆行驶。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, fields
from pathlib import Path

import numpy as np
import yaml

from sim_core.scenario import (
    ControllerConfig,
    PlanningConfig,
    SensorConfig,
    SimulationConfig,
)
from sim_core.types import VehicleParams

from .model import Lane, UrbanNetwork, UrbanRoute


@dataclass(frozen=True)
class SignalPhase:
    ew: str
    ns: str
    duration: float


@dataclass(frozen=True)
class IntersectionConfig:
    id: str
    x: float
    kind: str  # signalized | unsignalized
    phases: tuple[SignalPhase, ...] = ()
    phase_offset: float = 0.0
    conflict_radius: float = 22.0
    stop_duration: float = 1.0


@dataclass(frozen=True)
class CrosswalkConfig:
    id: str
    x: float
    half_length: float
    yield_gap: float
    start_y: float
    end_y: float
    speed: float
    trigger_distance: float
    length: float = 0.6
    width: float = 0.6


@dataclass(frozen=True)
class StaticVehicleConfig:
    id: str
    lane_id: str
    s: float
    length: float
    width: float
    classification: str = "vehicle"


@dataclass(frozen=True)
class CrossVehicleConfig:
    id: str
    intersection_id: str
    direction: str  # north | south
    start_s: float
    speed: float
    mode: str  # signal | triggered | continuous
    trigger_distance: float = 0.0
    length: float = 4.4
    width: float = 1.8
    classification: str = "vehicle"


@dataclass(frozen=True)
class RoadVehicleConfig:
    """沿指定车道行驶的同向/对向车辆。

    与 cross_vehicles 不同，这类车辆不横穿路口，而是沿一条车道持续行驶，
    可按 ego_progress 触发；用于双向道路、同向慢车和对向车流。
    """

    id: str
    lane_id: str
    start_s: float
    speed: float
    trigger: str = "continuous"  # continuous | ego_progress
    trigger_progress_s: float = 0.0
    # 可选：沿初始车道行驶到 lane_change_start_s 后，用
    # lane_change_length_s 纵向距离平移到目标车道。
    lane_change_to: str | None = None
    lane_change_start_s: float = 0.0
    lane_change_length_s: float = 36.0
    length: float = 4.6
    width: float = 1.9
    classification: str = "vehicle"


@dataclass(frozen=True)
class CorridorConfig:
    start_x: float
    goal_x: float
    east_speed_limit: float
    west_speed_limit: float
    lane_gap: float = 0.4


@dataclass(frozen=True)
class CrossStreetConfig:
    half_length: float
    speed_limit: float


@dataclass(frozen=True)
class LayoutConfig:
    lane_width: float
    corridor: CorridorConfig
    cross_street: CrossStreetConfig


@dataclass(frozen=True)
class UrbanEgoConfig:
    start_lane: str
    goal_lane: str
    initial_velocity: float = 0.0
    # 自车另一条同向可用车道；自车在两条东向车道之间做感知触发变道。
    lane_change_lane: str | None = None
    lane_change_length: float = 36.0
    lane_change_lookahead: float = 36.0
    lane_change_clearance_behind: float = 14.0
    lane_change_clearance_ahead: float = 32.0
    lane_change_cooldown: float = 28.0


@dataclass(frozen=True)
class UrbanScenarioConfig:
    name: str
    description: str
    layout: LayoutConfig
    ego: UrbanEgoConfig
    intersections: tuple[IntersectionConfig, ...]
    crosswalks: tuple[CrosswalkConfig, ...]
    static_vehicles: tuple[StaticVehicleConfig, ...]
    cross_vehicles: tuple[CrossVehicleConfig, ...]
    planning: PlanningConfig
    controller: ControllerConfig
    sensor: SensorConfig
    simulation: SimulationConfig
    source_path: str = ""
    road_vehicles: tuple[RoadVehicleConfig, ...] = ()


@dataclass(frozen=True)
class IntersectionRuntime:
    config: IntersectionConfig
    north_lane_id: str
    south_lane_id: str
    ego_stop_path_s: float | None
    ego_center_path_s: float | None


@dataclass(frozen=True)
class CrosswalkRuntime:
    config: CrosswalkConfig
    center_path_s: float | None
    stop_path_s: float | None


@dataclass(frozen=True)
class CrossVehicleRuntime:
    config: CrossVehicleConfig
    lane_id: str
    signal_stop_s: float | None
    trigger_ego_s: float | None


@dataclass(frozen=True)
class UrbanScene:
    scenario: UrbanScenarioConfig
    vehicle: VehicleParams
    network: UrbanNetwork
    route: UrbanRoute
    intersections: tuple[IntersectionRuntime, ...]
    crosswalks: tuple[CrosswalkRuntime, ...]
    cross_vehicles: tuple[CrossVehicleRuntime, ...]
    blocked_lanes: tuple[str, ...]
    road_vehicles: tuple[RoadVehicleConfig, ...] = ()


def _section(raw: dict, key: str) -> dict:
    value = raw.get(key)
    if not isinstance(value, dict):
        raise ValueError(f"缺少配置段 {key}")
    return value


def _filtered(dataclass_type, data: dict, section_name: str):
    allowed = {item.name for item in fields(dataclass_type)}
    unknown = set(data) - allowed
    if unknown:
        raise ValueError(f"{section_name} 包含未知字段: {sorted(unknown)}")
    return dataclass_type(**data)


def _tuple_section(data: dict, key: str) -> list[dict]:
    value = data.get(key, [])
    if value is None:
        return []
    if not isinstance(value, list):
        raise ValueError(f"{key} 必须是列表")
    return value


def _signal_states_ok(phases: tuple[SignalPhase, ...]) -> bool:
    for phase in phases:
        if phase.ew not in {"green", "yellow", "red"}:
            return False
        if phase.ns not in {"green", "yellow", "red"}:
            return False
        if phase.duration <= 0.0:
            return False
    return bool(phases)


def load_urban_scenario(path: str | Path) -> UrbanScenarioConfig:
    source = Path(path).expanduser().resolve()
    raw = yaml.safe_load(source.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise ValueError("场景文件顶层必须是映射")

    layout_raw = _section(raw, "layout")
    corridor_raw = _section(layout_raw, "corridor")
    corridor = _filtered(CorridorConfig, corridor_raw, "layout.corridor")
    cross_street = _filtered(
        CrossStreetConfig, _section(layout_raw, "cross_street"), "layout.cross_street"
    )
    layout = LayoutConfig(
        lane_width=float(layout_raw["lane_width"]),
        corridor=corridor,
        cross_street=cross_street,
    )
    ego = _filtered(UrbanEgoConfig, _section(raw, "ego"), "ego")
    planning = _filtered(PlanningConfig, _section(raw, "planning"), "planning")
    controller = _filtered(ControllerConfig, _section(raw, "controller"), "controller")
    sensor = _filtered(SensorConfig, _section(raw, "sensor"), "sensor")
    simulation = _filtered(SimulationConfig, _section(raw, "simulation"), "simulation")

    intersections: list[IntersectionConfig] = []
    for item in _tuple_section(raw, "intersections"):
        phases = tuple(
            SignalPhase(
                ew=str(phase["ew"]),
                ns=str(phase["ns"]),
                duration=float(phase["duration"]),
            )
            for phase in item.get("phases", [])
        )
        config = IntersectionConfig(
            id=str(item["id"]),
            x=float(item["x"]),
            kind=str(item["kind"]),
            phases=phases,
            phase_offset=float(item.get("phase_offset", 0.0)),
            conflict_radius=float(item.get("conflict_radius", 22.0)),
            stop_duration=float(item.get("stop_duration", 1.0)),
        )
        if config.kind not in {"signalized", "unsignalized"}:
            raise ValueError(f"路口类型未知: {config.kind}")
        if config.kind == "signalized" and not _signal_states_ok(config.phases):
            raise ValueError(f"信号灯路口 {config.id} 的 phases 不合法")
        if config.kind == "unsignalized" and config.phases:
            raise ValueError(f"无信号路口 {config.id} 不应配置 phases")
        intersections.append(config)
    if len({item.id for item in intersections}) != len(intersections):
        raise ValueError("路口 id 重复")

    crosswalks = [
        _filtered(CrosswalkConfig, item, "crosswalks")
        for item in _tuple_section(raw, "crosswalks")
    ]
    static_vehicles = [
        _filtered(StaticVehicleConfig, item, "static_vehicles")
        for item in _tuple_section(raw, "static_vehicles")
    ]
    cross_vehicles = [
        _filtered(CrossVehicleConfig, item, "cross_vehicles")
        for item in _tuple_section(raw, "cross_vehicles")
    ]
    road_vehicles = [
        _filtered(RoadVehicleConfig, item, "road_vehicles")
        for item in _tuple_section(raw, "road_vehicles")
    ]

    corridor_cfg = corridor
    if not (0.0 <= corridor_cfg.start_x < corridor_cfg.goal_x):
        raise ValueError("corridor 的 start_x 必须小于 goal_x")
    if corridor_cfg.east_speed_limit <= 0.0 or corridor_cfg.west_speed_limit <= 0.0:
        raise ValueError("corridor 东西向限速必须为正")
    if corridor_cfg.lane_gap < 0.0:
        raise ValueError("corridor.lane_gap 不能为负")
    if layout.lane_width <= 0.0 or cross_street.half_length <= layout.lane_width:
        raise ValueError("车道宽度/横街半长不合法")
    for config in static_vehicles:
        if config.length <= 0 or config.width <= 0:
            raise ValueError(f"{config.id}: 车辆尺寸必须为正")
    for config in cross_vehicles:
        if config.mode not in {"signal", "triggered", "continuous"}:
            raise ValueError(f"{config.id}: 未知 mode {config.mode}")
        if config.mode == "triggered" and config.trigger_distance <= 0.0:
            raise ValueError(f"{config.id}: triggered 模式需要正的 trigger_distance")
        if config.speed <= 0.0 or config.length <= 0 or config.width <= 0:
            raise ValueError(f"{config.id}: 速度/尺寸必须为正")
    for config in road_vehicles:
        if config.trigger not in {"continuous", "ego_progress"}:
            raise ValueError(f"{config.id}: 未知触发模式 {config.trigger}")
        if config.trigger_progress_s < 0.0:
            raise ValueError(f"{config.id}: 触发进度不能为负")
        if config.start_s < 0.0:
            raise ValueError(f"{config.id}: start_s 不能为负")
        if config.speed <= 0.0 or config.length <= 0 or config.width <= 0:
            raise ValueError(f"{config.id}: 速度/尺寸必须为正")
        if config.lane_change_to is not None:
            if config.lane_change_to == config.lane_id:
                raise ValueError(f"{config.id}: lane_change_to 不能等于 lane_id")
            if config.lane_change_start_s < 0.0:
                raise ValueError(f"{config.id}: lane_change_start_s 不能为负")
            if config.lane_change_length_s <= 2.0:
                raise ValueError(f"{config.id}: lane_change_length_s 必须大于 2m")
    if not intersections:
        raise ValueError("至少需要一个路口")
    if any(i.x <= corridor_cfg.start_x or i.x >= corridor_cfg.goal_x for i in intersections):
        raise ValueError("路口 x 必须位于主走廊内")
    for cw in crosswalks:
        if cw.x <= corridor_cfg.start_x or cw.x >= corridor_cfg.goal_x:
            raise ValueError(f"{cw.id}: 人行横道必须位于主走廊内")
        if cw.half_length <= 0 or cw.yield_gap < 0 or cw.speed <= 0:
            raise ValueError(f"{cw.id}: 人行横道参数不合法")
        if min(cw.start_y, cw.end_y) >= 0.0 or max(cw.start_y, cw.end_y) <= 0.0:
            raise ValueError(f"{cw.id}: 行人路径必须跨越 y=0 车行道")
    if ego.start_lane not in {"east_right", "east_left"}:
        raise ValueError("ego.start_lane 必须是 east_right 或 east_left")
    if ego.goal_lane not in {"east_right", "east_left"}:
        raise ValueError("ego.goal_lane 必须是 east_right 或 east_left")
    if ego.lane_change_lane is not None:
        if ego.lane_change_lane not in {"east_right", "east_left"}:
            raise ValueError("ego.lane_change_lane 必须是 east_right/east_left")
        if ego.lane_change_lane == ego.goal_lane:
            raise ValueError("ego.lane_change_lane 不能等于 ego.goal_lane")
        if ego.lane_change_length <= 2.0:
            raise ValueError("ego.lane_change_length 必须大于 2m")
        if ego.lane_change_lookahead <= 0.0:
            raise ValueError("ego.lane_change_lookahead 必须为正")
        if ego.lane_change_clearance_behind < 0.0 or ego.lane_change_clearance_ahead < 0.0:
            raise ValueError("变道前后安全距离不能为负")
        if ego.lane_change_cooldown < 0.0:
            raise ValueError("变道冷却距离不能为负")

    return UrbanScenarioConfig(
        name=str(raw.get("name", source.stem)),
        description=str(raw.get("description", "")),
        layout=layout,
        ego=ego,
        intersections=tuple(intersections),
        crosswalks=tuple(crosswalks),
        static_vehicles=tuple(static_vehicles),
        cross_vehicles=tuple(cross_vehicles),
        planning=planning,
        controller=controller,
        sensor=sensor,
        simulation=simulation,
        source_path=str(source),
        road_vehicles=tuple(road_vehicles),
    )


def _make_cross_lane(
    lane_id: str, intersection_x: float, direction: str, layout: LayoutConfig
) -> Lane:
    half = layout.cross_street.half_length
    x = intersection_x + (0.5 * layout.lane_width if direction == "north" else -0.5 * layout.lane_width)
    if direction == "north":
        points = np.array([[x, -half], [x, half]], dtype=float)
    else:
        points = np.array([[x, half], [x, -half]], dtype=float)
    return Lane(
        id=lane_id,
        points=points,
        width=layout.lane_width,
        speed_limit=layout.cross_street.speed_limit,
    )


def build_urban_scene(scenario: UrbanScenarioConfig, vehicle: VehicleParams) -> UrbanScene:
    layout = scenario.layout
    corridor = layout.corridor
    network = UrbanNetwork()
    lane_width = layout.lane_width
    lane_step = lane_width + float(corridor.lane_gap)
    inner_y = 0.5 * lane_step
    outer_y = 1.5 * lane_step

    # 主走廊全段双向四车道。东向两条车道供自车和同向车辆使用；西向两条
    # 车道从终点向起点行驶。所有车道都是同一条东西向直线。
    network.add_lane(
        Lane(
            "east_right",
            np.array([[corridor.start_x, inner_y], [corridor.goal_x, inner_y]]),
            lane_width,
            corridor.east_speed_limit,
        )
    )
    network.add_lane(
        Lane(
            "east_left",
            np.array([[corridor.start_x, outer_y], [corridor.goal_x, outer_y]]),
            lane_width,
            corridor.east_speed_limit,
        )
    )
    network.add_lane(
        Lane(
            "west_inner",
            np.array([[corridor.goal_x, -inner_y], [corridor.start_x, -inner_y]]),
            lane_width,
            corridor.west_speed_limit,
        )
    )
    network.add_lane(
        Lane(
            "west_outer",
            np.array([[corridor.goal_x, -outer_y], [corridor.start_x, -outer_y]]),
            lane_width,
            corridor.west_speed_limit,
        )
    )

    for intersection in scenario.intersections:
        for direction in ("north", "south"):
            suffix = "nb" if direction == "north" else "sb"
            lane_id = f"{intersection.id}_{suffix}"
            network.add_lane(
                _make_cross_lane(lane_id, intersection.x, direction, layout)
            )
            network.cross_lane_ids[(intersection.id, direction)] = lane_id

    blocked_lanes = tuple(sorted({item.lane_id for item in scenario.static_vehicles}))
    for lane_id in blocked_lanes:
        network.get(lane_id)
    for item in scenario.road_vehicles:
        lane = network.get(item.lane_id)
        if not 0.0 <= item.start_s <= lane.length:
            raise ValueError(f"{item.id}: start_s 超出道路车辆车道")
        if item.lane_change_to is not None:
            target = network.get(item.lane_change_to)
            if abs(lane.length - target.length) > 1e-3:
                raise ValueError(f"{item.id}: 变道前后车道长度必须一致")
            lane_direction = float(lane.points[-1, 0] - lane.points[0, 0])
            target_direction = float(target.points[-1, 0] - target.points[0, 0])
            if lane_direction * target_direction <= 0.0:
                raise ValueError(f"{item.id}: 只能变道到同向车道")
            if item.lane_change_start_s + item.lane_change_length_s > lane.length + 1e-6:
                raise ValueError(f"{item.id}: 变道区间超出车道")

    route = network.build_route(
        scenario.ego.start_lane,
        scenario.ego.goal_lane,
        set(blocked_lanes),
        path_step=scenario.planning.path_step,
        cruise_speed=scenario.planning.cruise_speed,
        max_lateral_accel=scenario.planning.max_lateral_accel,
        min_speed=1.0,
    )
    if scenario.ego.lane_change_lane is not None:
        alternate_lane = network.get(scenario.ego.lane_change_lane)
        base_lane = network.get(route.lane_ids[-1])
        if (
            float(base_lane.points[-1, 0] - base_lane.points[0, 0])
            * float(alternate_lane.points[-1, 0] - alternate_lane.points[0, 0])
            <= 0.0
        ):
            raise ValueError("ego.lane_change_lane 必须与自车路线同向")

    base_lane_id = route.lane_ids[-1]
    base_lane = network.get(base_lane_id)
    base_start_x = float(base_lane.points[0, 0])
    ego_front = vehicle.front_from_rear

    intersection_runtimes: list[IntersectionRuntime] = []
    for intersection in scenario.intersections:
        stop_front_x = intersection.x - lane_width - 0.5
        stop_local_s = stop_front_x - ego_front - base_start_x
        center_local_s = intersection.x - base_start_x
        intersection_runtimes.append(
            IntersectionRuntime(
                config=intersection,
                north_lane_id=network.cross_lane_ids[(intersection.id, "north")],
                south_lane_id=network.cross_lane_ids[(intersection.id, "south")],
                ego_stop_path_s=route.path_s_for_lane_s(base_lane_id, stop_local_s),
                ego_center_path_s=route.path_s_for_lane_s(base_lane_id, center_local_s),
            )
        )

    crosswalk_runtimes: list[CrosswalkRuntime] = []
    for crosswalk in scenario.crosswalks:
        stop_front_x = crosswalk.x - crosswalk.half_length - crosswalk.yield_gap
        stop_local_s = stop_front_x - ego_front - base_start_x
        center_local_s = crosswalk.x - base_start_x
        crosswalk_runtimes.append(
            CrosswalkRuntime(
                config=crosswalk,
                center_path_s=route.path_s_for_lane_s(base_lane_id, center_local_s),
                stop_path_s=route.path_s_for_lane_s(base_lane_id, stop_local_s),
            )
        )

    intersection_by_id = {item.id: item for item in scenario.intersections}
    runtime_by_intersection = {item.config.id: item for item in intersection_runtimes}
    cross_vehicle_runtimes: list[CrossVehicleRuntime] = []
    for config in scenario.cross_vehicles:
        if config.intersection_id not in intersection_by_id:
            raise ValueError(f"{config.id}: 未知 intersection_id {config.intersection_id}")
        lane_id = network.cross_lane_ids[(config.intersection_id, config.direction)]
        lane = network.get(lane_id)
        if not 0.0 <= config.start_s <= lane.length:
            raise ValueError(f"{config.id}: start_s 超出横街车道")
        signal_stop_s: float | None = None
        if config.mode == "signal":
            # 车辆中心停在横街停止线外，车头不进入东西向车行道。
            road_half_width = 2.0 * lane_width + 1.5 * float(corridor.lane_gap)
            signal_stop_s = (
                layout.cross_street.half_length
                - road_half_width
                - 0.5
                - 0.5 * config.length
            )
        trigger_ego_s: float | None = None
        if config.mode == "triggered":
            runtime = runtime_by_intersection[config.intersection_id]
            if runtime.ego_stop_path_s is None:
                raise RuntimeError(f"{config.id}: 自车路线未经过 {config.intersection_id}")
            trigger_ego_s = max(0.0, runtime.ego_stop_path_s - config.trigger_distance)
        cross_vehicle_runtimes.append(
            CrossVehicleRuntime(
                config=config,
                lane_id=lane_id,
                signal_stop_s=signal_stop_s,
                trigger_ego_s=trigger_ego_s,
            )
        )

    return UrbanScene(
        scenario=scenario,
        vehicle=vehicle,
        network=network,
        route=route,
        intersections=tuple(intersection_runtimes),
        crosswalks=tuple(crosswalk_runtimes),
        cross_vehicles=tuple(cross_vehicle_runtimes),
        blocked_lanes=blocked_lanes,
        road_vehicles=tuple(scenario.road_vehicles),
    )
