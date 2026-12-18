"""城市路网场景的验收指标。"""

from __future__ import annotations

import math

from .scenario import UrbanScene


def _duration_where(records: list[dict], predicate) -> float:
    total = 0.0
    for previous, current in zip(records, records[1:]):
        if predicate(current):
            total += float(current["t"] - previous["t"])
    return total


def _behavior_durations(records: list[dict]) -> dict[str, float]:
    durations: dict[str, float] = {}
    for previous, current in zip(records, records[1:]):
        dt = float(current["t"] - previous["t"])
        name = str(current["behavior"])
        durations[name] = durations.get(name, 0.0) + dt
    return {key: round(value, 4) for key, value in sorted(durations.items())}


def compute_metrics(
    timeline: list[dict],
    events: list[dict],
    phase: str,
    scene: UrbanScene,
    sim_time: float,
) -> dict:
    if not timeline:
        return {"success": False, "phase": phase, "error": "empty timeline"}
    final = timeline[-1]
    route = scene.route
    sim_cfg = scene.scenario.simulation
    goal_x, goal_y = float(route.path.x[-1]), float(route.path.y[-1])
    goal_s = float(route.path.s[-1])
    final_s = float(final["s"])

    goal_error = math.hypot(final["x"] - goal_x, final["y"] - goal_y)
    goal_progress_error = abs(goal_s - final_s)
    final_speed = float(final["velocity"])
    collisions = [
        event for event in events if event["type"] == "collision"
    ] + [record for record in timeline if record["collision"]]
    collision = phase == "COLLISION" or bool(collisions)
    red_light_events = [
        event for event in events if event["type"] == "red_light_violation"
    ]
    crosswalk_events = [
        event for event in events if event["type"] == "crosswalk_violation"
    ]
    red_light_violation = bool(red_light_events)
    crosswalk_violation = bool(crosswalk_events)

    completed = phase == "GOAL_REACHED"
    goal_position_ok = goal_error <= sim_cfg.goal_position_tolerance
    goal_speed_ok = final_speed <= sim_cfg.goal_speed_tolerance
    success = bool(
        completed
        and not collision
        and not red_light_violation
        and not crosswalk_violation
        and goal_position_ok
        and goal_speed_ok
    )

    signal_stop_behavior_time = _duration_where(
        timeline, lambda r: r["behavior"] == "STOP_SIGNAL"
    )
    signal_stopped_time = _duration_where(
        timeline,
        lambda r: r["behavior"] == "STOP_SIGNAL" and float(r["velocity"]) < 0.1,
    )
    unsignalized_behavior_time = _duration_where(
        timeline, lambda r: r["behavior"] == "YIELD_UNSIGNALIZED"
    )
    unsignalized_stopped_time = _duration_where(
        timeline,
        lambda r: r["behavior"] == "YIELD_UNSIGNALIZED"
        and float(r["velocity"]) < 0.1,
    )
    pedestrian_behavior_time = _duration_where(
        timeline, lambda r: r["behavior"] == "YIELD_PEDESTRIAN"
    )
    pedestrian_stopped_time = _duration_where(
        timeline,
        lambda r: r["behavior"] == "YIELD_PEDESTRIAN"
        and float(r["velocity"]) < 0.1,
    )

    signalized = [i for i in scene.intersections if i.config.kind == "signalized"]
    unsignalized = [i for i in scene.intersections if i.config.kind == "unsignalized"]
    passed_signals = [
        i for i in signalized if i.ego_stop_path_s is not None and final_s >= i.ego_stop_path_s
    ]
    passed_unsignalized = [
        i for i in unsignalized if i.ego_stop_path_s is not None and final_s >= i.ego_stop_path_s
    ]
    passed_crosswalks = [
        i
        for i in scene.crosswalks
        if i.center_path_s is not None and final_s >= i.center_path_s
    ]
    ego_overtake_events = [
        event for event in events if event["type"] == "ego_overtakes_vehicle"
    ]
    vehicle_overtake_ego_events = [
        event for event in events if event["type"] == "vehicle_overtakes_ego"
    ]
    ego_lane_change_events = [
        event for event in events if event["type"] == "lane_change_start"
    ]
    road_vehicle_lane_change_events = [
        event
        for event in events
        if event["type"] == "road_vehicle_lane_change_start"
    ]
    road_vehicle_signal_stop_events = [
        event
        for event in events
        if event["type"] == "road_vehicle_signal_stop"
    ]
    road_vehicle_pedestrian_stop_events = [
        event
        for event in events
        if event["type"] == "road_vehicle_pedestrian_stop"
    ]
    road_vehicle_exited_events = [
        event
        for event in events
        if event["type"] == "road_vehicle_exited"
    ]
    road_vehicles = list(scene.scenario.road_vehicles)
    oncoming_road_vehicles = 0
    for item in road_vehicles:
        lane = scene.network.get(item.lane_id)
        if float(lane.points[-1, 0] - lane.points[0, 0]) < 0.0:
            oncoming_road_vehicles += 1

    metrics = {
        "success": success,
        "phase": phase,
        "completion_time_s": round(float(final["t"]), 3) if completed else None,
        "sim_time_s": round(float(sim_time), 3),
        "collision": bool(collision),
        "red_light_violation": bool(red_light_violation),
        "crosswalk_violation": bool(crosswalk_violation),
        "red_light_violation_count": len(red_light_events),
        "crosswalk_violation_count": len(crosswalk_events),
        "final_speed_mps": round(final_speed, 3),
        "final_route_s_m": round(final_s, 3),
        "goal_route_s_m": round(goal_s, 3),
        "goal_progress_error_m": round(goal_progress_error, 3),
        "goal_position_error_m": round(goal_error, 3),
        "goal_position_tolerance_m": sim_cfg.goal_position_tolerance,
        "goal_speed_tolerance_mps": sim_cfg.goal_speed_tolerance,
        "route_lane_ids": list(route.lane_ids),
        "route_uses_bypass": False,
        "blocked_lanes": list(scene.blocked_lanes),
        "two_way_road": all(
            lane_id in scene.network.lanes
            for lane_id in (
                "east_right",
                "east_left",
                "west_inner",
                "west_outer",
            )
        ),
        "eastbound_lane_count": sum(
            1
            for lane_id in ("east_right", "east_left")
            if lane_id in scene.network.lanes
        ),
        "westbound_lane_count": sum(
            1
            for lane_id in ("west_inner", "west_outer")
            if lane_id in scene.network.lanes
        ),
        "road_vehicle_count": len(road_vehicles),
        "oncoming_road_vehicle_count": oncoming_road_vehicles,
        "ego_overtake_count": len(ego_overtake_events),
        "vehicle_overtake_ego_count": len(vehicle_overtake_ego_events),
        "ego_lane_change_count": len(ego_lane_change_events),
        "road_vehicle_lane_change_count": len(road_vehicle_lane_change_events),
        "road_vehicle_signal_stop_count": len(road_vehicle_signal_stop_events),
        "road_vehicle_pedestrian_stop_count": len(road_vehicle_pedestrian_stop_events),
        "road_vehicle_exited_count": len(road_vehicle_exited_events),
        "route_length_m": round(float(route.path.s[-1] - route.path.s[0]), 3),
        "route_cost": round(float(route.cost), 3),
        "astar_expansions": int(route.expansions),
        "max_speed_mps": round(max(float(r["velocity"]) for r in timeline), 3),
        "max_abs_acceleration_cmd_mps2": round(
            max(abs(float(r["acceleration_cmd"])) for r in timeline), 3
        ),
        "max_abs_acceleration_mps2": round(
            max(abs(float(r["acceleration_actual"])) for r in timeline), 3
        ),
        "max_abs_steering_rad": round(
            max(abs(float(r["steering_actual"])) for r in timeline), 3
        ),
        "max_abs_lateral_accel_mps2": round(
            max(abs(float(r["lateral_accel"])) for r in timeline), 3
        ),
        "min_clearance_vehicle_m": round(
            min(float(r["clearance_vehicle"]) for r in timeline), 3
        ),
        "min_clearance_pedestrian_m": round(
            min(float(r["clearance_pedestrian"]) for r in timeline), 3
        ),
        "signal_stop_behavior_time_s": round(signal_stop_behavior_time, 3),
        "signal_stopped_time_s": round(signal_stopped_time, 3),
        "unsignalized_yield_behavior_time_s": round(unsignalized_behavior_time, 3),
        "unsignalized_stopped_time_s": round(unsignalized_stopped_time, 3),
        "pedestrian_yield_behavior_time_s": round(pedestrian_behavior_time, 3),
        "pedestrian_stopped_time_s": round(pedestrian_stopped_time, 3),
        "behavior_durations_s": _behavior_durations(timeline),
        "signalized_intersection_count": len(signalized),
        "unsignalized_intersection_count": len(unsignalized),
        "crosswalk_count": len(scene.crosswalks),
        "passed_signalized_intersections": len(passed_signals),
        "passed_unsignalized_intersections": len(passed_unsignalized),
        "passed_crosswalks": len(passed_crosswalks),
        "max_cross_track_error_m": round(
            max(float(r["cross_track_error"]) for r in timeline), 3
        ),
        "events": events,
    }
    return metrics
