"""AWSIM 自建链路的配置加载。

本链路有自己的配置语义：地图源、lanelet 路线、车道跟随参数、AWSIM 接口参数。
车辆几何继续复用主工程的 `sim_core` 配置；控制器与仿真限幅复用
`sim_core.scenario` 的 dataclass，这样自研控制器不需要复制一份参数定义。

为什么单独一套配置：
  - 原 2D 环线场景有固定道路、横道与 a0 指标，不适合描述 AWSIM 的
    Lanelet2 地图、真实 lanelet ID 和 actuation 接口；
  - 任何“换地图/换目标 lanelet/换 pedal 标定”都应该只改 YAML。
"""

from __future__ import annotations

from dataclasses import dataclass, fields
from pathlib import Path

import yaml

from sim_core.scenario import ControllerConfig, SensorConfig, SimulationConfig


@dataclass(frozen=True)
class MapConfig:
    lanelet2_map: Path
    mgrs_origin: tuple[float, float, float]


@dataclass(frozen=True)
class RouteConfig:
    start_lanelet: int
    goal_lanelet: int
    goal_progress: float | None
    initial_lane_change_to: int | None = None
    initial_lane_change_start_s: float = 0.0
    initial_lane_change_length_s: float = 24.0


@dataclass(frozen=True)
class LaneFollowConfig:
    cruise_speed: float
    max_lateral_accel: float
    plan_decel: float
    horizon: float
    path_step: float
    smoothing_window: int
    smoothing_passes: int
    min_speed: float
    goal_position_tolerance: float
    goal_speed_tolerance: float


@dataclass(frozen=True)
class SignalPhaseConfig:
    color: str
    duration: float


@dataclass(frozen=True)
class TrafficSignalConfig:
    enabled: bool = False
    phases: tuple[SignalPhaseConfig, ...] = ()
    phase_offset: float = 0.0
    approach_distance: float = 80.0
    stop_margin: float = 0.5
    yellow_stop_margin: float = 1.5


@dataclass(frozen=True)
class ActorConfig:
    id: str
    kind: str
    lanelet_id: int
    direction: str
    speed: float
    trigger: str
    trigger_progress_s: float
    trigger_delay_s: float
    trigger_max_progress_s: float | None
    clearance_margin_s: float
    length: float
    width: float
    height: float
    stop_offset_s: float
    yield_behavior: str
    # 可选：车辆沿多个连续 lanelet 行驶，轨迹不止一个 lanelet。
    # 若提供，第一项必须与 lanelet_id 相同；未提供时沿用单 lanelet 路径。
    path_lanelets: tuple[int, ...] = ()
    # 可选：signal_red actor 清空冲突区所需时间；长路径车辆用它避免
    # 把驶离路口的剩余路程计入触发等待。
    signal_red_clear_s: float | None = None


@dataclass(frozen=True)
class AwsimIoConfig:
    localization_topic: str
    internal_odom_topic: str
    internal_control_topic: str
    actuation_topic: str
    control_cmd_topic: str
    gear_topic: str
    emergency_topic: str
    command_timeout: float
    accel_gain: float
    max_accel_pedal: float
    brake_gain: float
    max_brake_pedal: float
    max_steering: float


@dataclass(frozen=True)
class VisualBridgeConfig:
    enabled: bool = True
    publish_dummy_objects: bool = False
    # 独立 actor 可视化节点的 wall timer 周期（wall 秒）；位姿的
    # sim_time 仍取最新 /clock，10Hz 规划与它完全解耦。
    actor_update_period_s: float = 0.01


@dataclass(frozen=True)
class OvertakeConfig:
    enabled: bool = False
    lead_actor_id: str | None = None
    out_start_s: float = 0.0
    out_end_s: float = 0.0
    return_start_s: float = 0.0
    return_end_s: float = 0.0


@dataclass(frozen=True)
class ChainConfig:
    map: MapConfig
    route: RouteConfig
    lane_follow: LaneFollowConfig
    controller: ControllerConfig
    simulation: SimulationConfig
    sensor: SensorConfig
    traffic_signals: TrafficSignalConfig
    actors: tuple[ActorConfig, ...]
    overtake: OvertakeConfig
    visual_bridge: VisualBridgeConfig
    awsim: AwsimIoConfig
    source_path: Path


def _require_section(data: dict, name: str) -> dict:
    section = data.get(name)
    if not isinstance(section, dict):
        raise ValueError(f"缺少配置段 {name}")
    return section


def _filter_dataclass(dataclass_type, data: dict, name: str):
    allowed = {item.name for item in fields(dataclass_type)}
    unknown = set(data) - allowed
    if unknown:
        raise ValueError(f"{name} 包含未知字段: {sorted(unknown)}")
    return dataclass_type(**data)


def load_chain_config(path: str | Path) -> ChainConfig:
    config_path = Path(path).expanduser().resolve()
    data = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("链路配置顶层必须是映射")

    map_raw = _require_section(data, "map")
    lanelet2_map = Path(map_raw["lanelet2_map"]).expanduser()
    if not lanelet2_map.is_absolute():
        lanelet2_map = (config_path.parent / lanelet2_map).resolve()
    origin = tuple(float(value) for value in map_raw.get("mgrs_origin", [0.0, 0.0, 0.0]))
    if len(origin) != 3:
        raise ValueError("map.mgrs_origin 必须是 [x, y, z]")
    map_cfg = MapConfig(lanelet2_map=lanelet2_map, mgrs_origin=origin)  # type: ignore[arg-type]

    route_raw = _require_section(data, "route")
    goal_progress = route_raw.get("goal_progress")
    route_cfg = RouteConfig(
        start_lanelet=int(route_raw["start_lanelet"]),
        goal_lanelet=int(route_raw["goal_lanelet"]),
        goal_progress=None if goal_progress is None else float(goal_progress),
        initial_lane_change_to=(
            None
            if route_raw.get("initial_lane_change_to") is None
            else int(route_raw["initial_lane_change_to"])
        ),
        initial_lane_change_start_s=float(
            route_raw.get("initial_lane_change_start_s", 0.0)
        ),
        initial_lane_change_length_s=float(
            route_raw.get("initial_lane_change_length_s", 24.0)
        ),
    )

    follow_cfg = _filter_dataclass(
        LaneFollowConfig, _require_section(data, "lane_follow"), "lane_follow"
    )
    controller_cfg = _filter_dataclass(
        ControllerConfig, _require_section(data, "controller"), "controller"
    )
    simulation_cfg = _filter_dataclass(
        SimulationConfig, _require_section(data, "simulation"), "simulation"
    )
    sensor_cfg = _filter_dataclass(
        SensorConfig, _require_section(data, "sensor"), "sensor"
    )
    awsim_cfg = _filter_dataclass(
        AwsimIoConfig, _require_section(data, "awsim"), "awsim"
    )
    traffic_signal_cfg = _load_traffic_signals(data)
    actor_cfgs = _load_actors(data)
    overtake_raw = data.get("overtake", {})
    if not isinstance(overtake_raw, dict):
        raise ValueError("overtake 必须是映射")
    overtake_cfg = _filter_dataclass(OvertakeConfig, overtake_raw, "overtake")
    visual_bridge_raw = data.get("visual_bridge", {})
    if not isinstance(visual_bridge_raw, dict):
        raise ValueError("visual_bridge 必须是映射")
    visual_bridge_cfg = _filter_dataclass(
        VisualBridgeConfig, visual_bridge_raw, "visual_bridge"
    )
    if visual_bridge_cfg.enabled and visual_bridge_cfg.publish_dummy_objects:
        raise ValueError(
            "visual_bridge.enabled=true 时不能同时 publish_dummy_objects=true，"
            "否则会同时出现自研 Unity 桥接和 AWSIM 自带 RVIZNPCSpawner 的重复 actor"
        )
    if visual_bridge_cfg.actor_update_period_s <= 0.0:
        raise ValueError("visual_bridge.actor_update_period_s 必须为正")

    if not map_cfg.lanelet2_map.is_file():
        raise FileNotFoundError(f"lanelet2 地图不存在: {map_cfg.lanelet2_map}")
    if follow_cfg.cruise_speed <= 0.0:
        raise ValueError("lane_follow.cruise_speed 必须为正")
    if follow_cfg.path_step <= 0.0:
        raise ValueError("lane_follow.path_step 必须为正")
    if follow_cfg.smoothing_window < 3 or follow_cfg.smoothing_window % 2 == 0:
        raise ValueError("lane_follow.smoothing_window 必须是 >=3 的奇数")
    if follow_cfg.smoothing_passes < 0:
        raise ValueError("lane_follow.smoothing_passes 不能为负")
    if route_cfg.goal_progress is not None and route_cfg.goal_progress < 0.0:
        raise ValueError("route.goal_progress 不能为负")
    if route_cfg.initial_lane_change_to is not None:
        if route_cfg.initial_lane_change_start_s < 0.0:
            raise ValueError("route.initial_lane_change_start_s 不能为负")
        if route_cfg.initial_lane_change_length_s <= 0.0:
            raise ValueError("route.initial_lane_change_length_s 必须为正")
    if awsim_cfg.command_timeout <= 0.0:
        raise ValueError("awsim.command_timeout 必须为正")
    if traffic_signal_cfg.enabled and not traffic_signal_cfg.phases:
        raise ValueError("traffic_signals.enabled=true 时必须提供 phases")
    if traffic_signal_cfg.enabled:
        if any(
            phase.color not in {"green", "yellow", "red"}
            for phase in traffic_signal_cfg.phases
        ):
            raise ValueError("traffic_signals.phases[].color 必须是 green/yellow/red")
        if any(phase.duration <= 0.0 for phase in traffic_signal_cfg.phases):
            raise ValueError("traffic_signals.phases[].duration 必须为正")
        if traffic_signal_cfg.approach_distance <= 0.0:
            raise ValueError("traffic_signals.approach_distance 必须为正")
        if traffic_signal_cfg.stop_margin < 0.0:
            raise ValueError("traffic_signals.stop_margin 不能为负")
        if traffic_signal_cfg.yellow_stop_margin < 0.0:
            raise ValueError("traffic_signals.yellow_stop_margin 不能为负")
    if overtake_cfg.enabled:
        if not overtake_cfg.lead_actor_id:
            raise ValueError("overtake.enabled=true 时必须提供 lead_actor_id")
        if overtake_cfg.out_start_s < 0.0:
            raise ValueError("overtake.out_start_s 不能为负")
        if overtake_cfg.out_end_s <= overtake_cfg.out_start_s:
            raise ValueError("overtake.out_end_s 必须大于 out_start_s")
        if overtake_cfg.return_start_s <= overtake_cfg.out_end_s:
            raise ValueError("overtake.return_start_s 必须大于 out_end_s")
        if overtake_cfg.return_end_s <= overtake_cfg.return_start_s:
            raise ValueError("overtake.return_end_s 必须大于 return_start_s")
        lead = next(
            (actor for actor in actor_cfgs if actor.id == overtake_cfg.lead_actor_id),
            None,
        )
        if lead is None:
            raise ValueError(
                f"overtake.lead_actor_id 不存在: {overtake_cfg.lead_actor_id}"
            )
        if lead.kind != "vehicle":
            raise ValueError("overtake.lead_actor_id 必须指向 vehicle actor")

    return ChainConfig(
        map=map_cfg,
        route=route_cfg,
        lane_follow=follow_cfg,
        controller=controller_cfg,
        simulation=simulation_cfg,
        sensor=sensor_cfg,
        traffic_signals=traffic_signal_cfg,
        actors=actor_cfgs,
        overtake=overtake_cfg,
        visual_bridge=visual_bridge_cfg,
        awsim=awsim_cfg,
        source_path=config_path,
    )


def _load_traffic_signals(data: dict) -> TrafficSignalConfig:
    """读取可选的交通信号配置；缺省关闭，兼容旧配置。"""
    raw = data.get("traffic_signals")
    if raw is None:
        return TrafficSignalConfig()
    if not isinstance(raw, dict):
        raise ValueError("traffic_signals 必须是映射")
    allowed = {
        "enabled",
        "phases",
        "phase_offset",
        "approach_distance",
        "stop_margin",
        "yellow_stop_margin",
    }
    unknown = set(raw) - allowed
    if unknown:
        raise ValueError(f"traffic_signals 包含未知字段: {sorted(unknown)}")
    phases_raw = raw.get("phases", [])
    if not isinstance(phases_raw, list):
        raise ValueError("traffic_signals.phases 必须是列表")
    phases: list[SignalPhaseConfig] = []
    for item in phases_raw:
        if not isinstance(item, dict):
            raise ValueError("traffic_signals.phases[] 必须是映射")
        unknown_phase = set(item) - {"color", "duration"}
        if unknown_phase:
            raise ValueError(
                f"traffic_signals.phases[] 包含未知字段: {sorted(unknown_phase)}"
            )
        phases.append(
            SignalPhaseConfig(
                color=str(item["color"]),
                duration=float(item["duration"]),
            )
        )
    return TrafficSignalConfig(
        enabled=bool(raw.get("enabled", False)),
        phases=tuple(phases),
        phase_offset=float(raw.get("phase_offset", 0.0)),
        approach_distance=float(raw.get("approach_distance", 80.0)),
        stop_margin=float(raw.get("stop_margin", 0.5)),
        yellow_stop_margin=float(raw.get("yellow_stop_margin", 1.5)),
    )


def _load_actors(data: dict) -> tuple[ActorConfig, ...]:
    """读取可选的自研场景参与者（DummyObject 注入）。"""
    raw = data.get("actors")
    if raw is None:
        return ()
    if not isinstance(raw, list):
        raise ValueError("actors 必须是列表")
    allowed = {
        "id",
        "kind",
        "lanelet_id",
        "direction",
        "speed",
        "trigger",
        "trigger_progress_s",
        "trigger_delay_s",
        "trigger_max_progress_s",
        "clearance_margin_s",
        "length",
        "width",
        "height",
        "stop_offset_s",
        "yield_behavior",
        "path_lanelets",
        "signal_red_clear_s",
    }
    actors: list[ActorConfig] = []
    seen_ids: set[str] = set()
    for item in raw:
        if not isinstance(item, dict):
            raise ValueError("actors[] 必须是映射")
        unknown = set(item) - allowed
        if unknown:
            raise ValueError(f"actors[] 包含未知字段: {sorted(unknown)}")
        actor_id = str(item["id"])
        if not actor_id:
            raise ValueError("actors[].id 不能为空")
        if actor_id in seen_ids:
            raise ValueError(f"actors[].id 重复: {actor_id}")
        seen_ids.add(actor_id)
        kind = str(item["kind"])
        if kind not in {"vehicle", "pedestrian"}:
            raise ValueError(f"actor {actor_id}: kind 必须是 vehicle/pedestrian")
        direction = str(item.get("direction", "forward"))
        if direction not in {"forward", "reverse"}:
            raise ValueError(f"actor {actor_id}: direction 必须是 forward/reverse")
        trigger = str(item["trigger"])
        if trigger not in {"signal_red", "ego_progress"}:
            raise ValueError(f"actor {actor_id}: trigger 必须是 signal_red/ego_progress")
        speed = float(item["speed"])
        if speed <= 0.0:
            raise ValueError(f"actor {actor_id}: speed 必须为正")
        default_dims = (
            (4.6, 1.9, 1.5) if kind == "vehicle" else (0.6, 0.6, 2.0)
        )
        length = float(item.get("length", default_dims[0]))
        width = float(item.get("width", default_dims[1]))
        height = float(item.get("height", default_dims[2]))
        if min(length, width, height) <= 0.0:
            raise ValueError(f"actor {actor_id}: 尺寸必须为正")
        trigger_progress_s = float(item.get("trigger_progress_s", 0.0))
        if trigger_progress_s < 0.0:
            raise ValueError(f"actor {actor_id}: trigger_progress_s 不能为负")
        trigger_max_raw = item.get("trigger_max_progress_s")
        trigger_max = (
            None if trigger_max_raw is None else float(trigger_max_raw)
        )
        if trigger_max is not None and trigger_max < 0.0:
            raise ValueError(f"actor {actor_id}: trigger_max_progress_s 不能为负")
        trigger_delay_s = float(item.get("trigger_delay_s", 0.0))
        clearance_margin_s = float(item.get("clearance_margin_s", 1.0))
        stop_offset_s = float(item.get("stop_offset_s", 2.5))
        yield_behavior = str(item.get("yield_behavior", ""))
        if trigger_delay_s < 0.0:
            raise ValueError(f"actor {actor_id}: trigger_delay_s 不能为负")
        if clearance_margin_s < 0.0:
            raise ValueError(f"actor {actor_id}: clearance_margin_s 不能为负")
        if stop_offset_s < 0.0:
            raise ValueError(f"actor {actor_id}: stop_offset_s 不能为负")
        if yield_behavior not in {
            "",
            "YIELD_PEDESTRIAN",
            "YIELD_UNSIGNALIZED",
        }:
            raise ValueError(
                f"actor {actor_id}: yield_behavior 必须是空/YIELD_PEDESTRIAN/YIELD_UNSIGNALIZED"
            )
        lanelet_id = int(item["lanelet_id"])
        path_lanelets_raw = item.get("path_lanelets")
        path_lanelets: tuple[int, ...] = ()
        if path_lanelets_raw is not None:
            if not isinstance(path_lanelets_raw, list) or not path_lanelets_raw:
                raise ValueError(
                    f"actor {actor_id}: path_lanelets 必须是非空 lanelet 列表"
                )
            path_lanelets = tuple(int(value) for value in path_lanelets_raw)
            if path_lanelets[0] != lanelet_id:
                raise ValueError(
                    f"actor {actor_id}: path_lanelets 首项必须等于 lanelet_id"
                )
        signal_red_clear_raw = item.get("signal_red_clear_s")
        signal_red_clear_s = (
            None
            if signal_red_clear_raw is None
            else float(signal_red_clear_raw)
        )
        if signal_red_clear_s is not None:
            if trigger != "signal_red":
                raise ValueError(
                    f"actor {actor_id}: signal_red_clear_s 仅适用于 signal_red"
                )
            if signal_red_clear_s <= 0.0:
                raise ValueError(
                    f"actor {actor_id}: signal_red_clear_s 必须为正"
                )
        actors.append(
            ActorConfig(
                id=actor_id,
                kind=kind,
                lanelet_id=lanelet_id,
                direction=direction,
                speed=speed,
                trigger=trigger,
                trigger_progress_s=trigger_progress_s,
                trigger_delay_s=trigger_delay_s,
                trigger_max_progress_s=trigger_max,
                clearance_margin_s=clearance_margin_s,
                length=length,
                width=width,
                height=height,
                stop_offset_s=stop_offset_s,
                yield_behavior=yield_behavior,
                path_lanelets=path_lanelets,
                signal_red_clear_s=signal_red_clear_s,
            )
        )
    return tuple(actors)
