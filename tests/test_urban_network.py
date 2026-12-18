"""城市路网富场景的回归测试。

场景覆盖：
  - 全段双向四车道和两条东向车道；
  - 静态故障车占用 east_left 时 A* 仍走清空的 east_right；
  - 信号灯路口红灯停车/绿灯通行；
  - 无信号路口停车让行并等待横向车辆；
  - 两个横道行人的触发与让行；
  - 障碍车辆真实变道、自车感知后动态变道并回到原车道；
  - 自车超车、被超车事件；
  - 闭环完成度、安全指标和确定性。
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from sim_core.types import VehicleParams
from sim_core.urban.scenario import build_urban_scene, load_urban_scenario
from sim_core.urban.simulator import UrbanClosedLoopSimulator

ROOT = Path(__file__).resolve().parents[1]
SCENARIO = ROOT / "src" / "sim_core" / "config" / "scenario_urban_network.yaml"
VEHICLE = ROOT / "src" / "sim_core" / "config" / "vehicle_info.param.yaml"


@pytest.fixture(scope="session")
def vehicle():
    return VehicleParams.from_yaml(VEHICLE)


@pytest.fixture(scope="session")
def urban_scenario():
    return load_urban_scenario(SCENARIO)


@pytest.fixture(scope="session")
def urban_scene(urban_scenario, vehicle):
    return build_urban_scene(urban_scenario, vehicle)


@pytest.fixture(scope="session")
def urban_run(urban_scene, vehicle):
    return UrbanClosedLoopSimulator(urban_scene, vehicle).run()


def test_urban_route_uses_clear_east_lane_beside_stalled_car(urban_scene):
    route = urban_scene.route
    assert route.lane_ids == ("east_right",)
    assert "east_left" in urban_scene.blocked_lanes
    assert "west_outer" in urban_scene.blocked_lanes
    assert route.path.s[-1] > 500.0
    assert "bypass" not in urban_scene.network.lanes

    east_right = urban_scene.network.get("east_right")
    east_left = urban_scene.network.get("east_left")
    west_inner = urban_scene.network.get("west_inner")
    west_outer = urban_scene.network.get("west_outer")
    assert east_right.points[-1, 0] > east_right.points[0, 0]
    assert east_left.points[-1, 0] > east_left.points[0, 0]
    assert west_inner.points[-1, 0] < west_inner.points[0, 0]
    assert west_outer.points[-1, 0] < west_outer.points[0, 0]


def test_urban_signalized_intersection_obeys_red_light(urban_run):
    metrics = urban_run.metrics
    assert metrics["passed_signalized_intersections"] == 1
    assert metrics["signal_stop_behavior_time_s"] > 5.0
    assert metrics["signal_stopped_time_s"] > 1.0
    assert metrics["red_light_violation"] is False


def test_urban_unsignalized_intersection_stops_and_yields(urban_run):
    metrics = urban_run.metrics
    events = [event["type"] for event in urban_run.events]
    assert metrics["passed_unsignalized_intersections"] == 1
    assert metrics["unsignalized_stopped_time_s"] > 1.0
    assert "unsignalized_yield_start" in events
    assert "unsignalized_yield_end" in events
    assert "cross_vehicle_triggered" in events


def test_urban_pedestrians_are_triggered_and_yielded(urban_run):
    metrics = urban_run.metrics
    events = [event["type"] for event in urban_run.events]
    assert metrics["crosswalk_count"] == 2
    assert metrics["passed_crosswalks"] == 2
    assert metrics["pedestrian_yield_behavior_time_s"] > 10.0
    assert metrics["pedestrian_stopped_time_s"] > 2.0
    assert metrics["crosswalk_violation"] is False
    assert events.count("pedestrian_triggered") >= 2
    assert events.count("pedestrian_finished_crossing") >= 2


def test_urban_other_vehicles_exist_and_move(urban_run):
    frames = urban_run.frames
    initial = {actor["id"]: actor for actor in frames[0]["actors"]}
    stalled_initial = initial["stalled_east_left_car"]
    stalled_final = next(
        a for a in frames[-1]["actors"] if a["id"] == "stalled_east_left_car"
    )
    assert math.hypot(
        stalled_final["x"] - stalled_initial["x"],
        stalled_final["y"] - stalled_initial["y"],
    ) < 1e-6

    for vehicle_id in ("signal_cross_car", "unsignalized_cross_car"):
        start = initial[vehicle_id]
        final = next(a for a in frames[-1]["actors"] if a["id"] == vehicle_id)
        assert final["y"] > start["y"] + 20.0


def test_urban_two_way_full_road_and_lane_change_traffic(urban_scene, urban_run):
    metrics = urban_run.metrics
    assert metrics["two_way_road"] is True
    assert metrics["eastbound_lane_count"] == 2
    assert metrics["westbound_lane_count"] == 2
    assert urban_scene.scenario.layout.lane_width == 4.0
    assert urban_scene.scenario.layout.corridor.lane_gap == 0.0
    assert metrics["road_vehicle_count"] >= 4
    assert metrics["oncoming_road_vehicle_count"] >= 2
    assert metrics["road_vehicle_lane_change_count"] >= 2
    assert metrics["ego_overtake_count"] >= 1
    assert metrics["vehicle_overtake_ego_count"] >= 1
    event_types = [event["type"] for event in urban_run.events]
    assert "road_vehicle_triggered" in event_types
    assert "road_vehicle_lane_change_start" in event_types
    assert "road_vehicle_exited" in event_types
    assert "ego_overtakes_vehicle" in event_types
    assert "vehicle_overtakes_ego" in event_types
    assert all(
        actor["id"] != "two_way_fast_car"
        for actor in urban_run.frames[-1]["actors"]
    )

    # 障碍车确实横向移动：快车从 east_right 进入 east_left，慢车反向切入。
    fast_ys = [
        float(actor["y"])
        for frame in urban_run.frames
        for actor in frame["actors"]
        if actor["id"] == "two_way_fast_car"
    ]
    slow_ys = [
        float(actor["y"])
        for frame in urban_run.frames
        for actor in frame["actors"]
        if actor["id"] == "two_way_slow_car"
    ]
    assert max(fast_ys) - min(fast_ys) >= 4.0 - 1e-6
    assert max(slow_ys) - min(slow_ys) >= 4.0 - 1e-6


def test_urban_moving_vehicles_obey_lights_and_yield_pedestrians(
    urban_scene, urban_run
):
    metrics = urban_run.metrics
    events = urban_run.events
    event_types = [event["type"] for event in events]
    assert metrics["road_vehicle_signal_stop_count"] >= 1
    assert "signal_stop_start" in event_types
    assert "signal_stop_end" in event_types
    stops = [
        event for event in events if event["type"] == "road_vehicle_signal_stop"
    ]
    goes = [
        event for event in events if event["type"] == "road_vehicle_signal_go"
    ]
    assert any("two_way_fast_car" in event["message"] for event in stops)
    assert any("two_way_fast_car" in event["message"] for event in goes)
    assert metrics["road_vehicle_pedestrian_stop_count"] >= 1
    assert "road_vehicle_pedestrian_stop" in event_types
    assert "road_vehicle_pedestrian_go" in event_types


def test_urban_ego_lane_change_reacts_to_obstacle_lane_change(
    urban_scene, urban_run
):
    events = urban_run.events
    obstacle_change = next(
        event
        for event in events
        if event["type"] == "road_vehicle_lane_change_start"
        and "two_way_slow_car" in event["message"]
    )
    ego_change = next(
        event
        for event in events
        if event["type"] == "lane_change_start"
        and "two_way_slow_car" in event["message"]
    )
    assert ego_change["t"] > obstacle_change["t"]
    assert "目标级感知" in ego_change["message"]

    ego_lanes = [frame["ego_lane"] for frame in urban_run.frames]
    assert ego_lanes[0] == "east_right"
    assert "east_left" in ego_lanes
    assert ego_lanes[-1] == "east_right"
    assert urban_run.metrics["ego_lane_change_count"] >= 2


def test_urban_closed_loop_success_and_safety(urban_run):
    metrics = urban_run.metrics
    assert urban_run.phase == "GOAL_REACHED"
    assert metrics["success"] is True
    assert metrics["collision"] is False
    assert metrics["red_light_violation"] is False
    assert metrics["crosswalk_violation"] is False
    assert metrics["completion_time_s"] is not None
    assert 80.0 < metrics["completion_time_s"] < 160.0
    assert metrics["final_speed_mps"] <= metrics["goal_speed_tolerance_mps"]
    assert metrics["goal_position_error_m"] < metrics["goal_position_tolerance_m"]
    assert metrics["min_clearance_vehicle_m"] > 2.0
    assert metrics["min_clearance_pedestrian_m"] > 1.5
    assert metrics["route_uses_bypass"] is False


def test_urban_closed_loop_is_deterministic(urban_scene, vehicle, urban_run):
    again = UrbanClosedLoopSimulator(urban_scene, vehicle).run()
    assert again.phase == urban_run.phase
    assert again.metrics["completion_time_s"] == urban_run.metrics["completion_time_s"]
    assert again.timeline[-1] == urban_run.timeline[-1]
    assert again.events == urban_run.events
    assert len(again.frames) == len(urban_run.frames)
