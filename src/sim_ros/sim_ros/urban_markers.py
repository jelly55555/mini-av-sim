"""城市路网场景的 RViz MarkerArray 生成。

用途：
  - 把 ``sim_core.urban`` 的车道图、信号灯、横道、动态参与者、A* 路线和
    局部轨迹转换成 RViz 可直接显示的 Marker；
  - 供新的 ``sim_urban`` 单节点发布，实时显示城市路网闭环。

为什么不复用旧的 ``markers.py``：
  旧模块的 road_markers 明确以 StadiumRoad / ScenarioConfig 为输入，无法表达
  多车道图和横街。这里按城市子包的身体数据重新生成；感知 Marker 仍复用
  旧的通用实现。
"""

from __future__ import annotations

import math

import numpy as np
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

from sim_core.types import EgoState, ObjectState
from sim_core.urban.planner import UrbanPlanResult
from sim_core.urban.scenario import UrbanScene

from .conversions import make_pose


def _rgba(r: float, g: float, b: float, a: float = 1.0):
    return (r, g, b, a)


def _common(ns: str, marker_id: int, stamp, marker_type: int) -> Marker:
    marker = Marker()
    marker.header.frame_id = "map"
    marker.header.stamp = stamp
    marker.ns = ns
    marker.id = int(marker_id)
    marker.type = marker_type
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    marker.lifetime.sec = 0
    marker.lifetime.nanosec = 0
    return marker


def _line(
    ns: str,
    marker_id: int,
    points: list[tuple[float, float]],
    z: float,
    color,
    width: float,
    stamp,
) -> Marker:
    marker = _common(ns, marker_id, stamp, Marker.LINE_STRIP)
    marker.scale.x = float(width)
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
    for x, y in points:
        marker.points.append(Point(x=float(x), y=float(y), z=float(z)))
    return marker


def _box(
    ns: str,
    marker_id: int,
    x: float,
    y: float,
    yaw: float,
    z: float,
    sx: float,
    sy: float,
    sz: float,
    color,
    stamp,
    marker_type: int = Marker.CUBE,
) -> Marker:
    marker = _common(ns, marker_id, stamp, marker_type)
    marker.pose = make_pose(x, y, yaw, z)
    marker.scale.x = float(sx)
    marker.scale.y = float(sy)
    marker.scale.z = float(sz)
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
    return marker


def _text(
    ns: str,
    marker_id: int,
    x: float,
    y: float,
    z: float,
    text: str,
    color,
    size: float,
    stamp,
) -> Marker:
    marker = _common(ns, marker_id, stamp, Marker.TEXT_VIEW_FACING)
    marker.pose = make_pose(x, y, 0.0, z)
    marker.scale.z = float(size)
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
    marker.text = text
    return marker


def _offset_polyline(points: np.ndarray, offset: float) -> np.ndarray:
    points = np.asarray(points, dtype=float)
    tangents = np.zeros_like(points)
    if len(points) < 2:
        return points.copy()
    tangents[1:-1] = points[2:] - points[:-2]
    tangents[0] = points[1] - points[0]
    tangents[-1] = points[-1] - points[-2]
    lengths = np.linalg.norm(tangents, axis=1)
    lengths[lengths < 1e-9] = 1.0
    tangents /= lengths[:, None]
    normals = np.column_stack([-tangents[:, 1], tangents[:, 0]])
    return points + normals * offset


def _strip_marker(
    ns: str,
    marker_id: int,
    points: np.ndarray,
    width: float,
    z: float,
    color,
    stamp,
) -> Marker:
    marker = _common(ns, marker_id, stamp, Marker.TRIANGLE_LIST)
    marker.scale.x = 1.0
    marker.scale.y = 1.0
    marker.scale.z = 1.0
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
    # 与旧环线路面面片保持相同绕序：法向朝上，RViz 不背面剔除。
    left = _offset_polyline(points, -0.5 * width)
    right = _offset_polyline(points, 0.5 * width)
    for index in range(len(points) - 1):
        a = left[index]
        b = right[index]
        c = left[index + 1]
        d = right[index + 1]
        # 顺时针绕序，使三角形法向朝上，避免 RViz 背面剔除。
        for p0, p1, p2 in ((a, c, b), (b, c, d)):
            marker.points.append(Point(x=float(p0[0]), y=float(p0[1]), z=z))
            marker.points.append(Point(x=float(p1[0]), y=float(p1[1]), z=z))
            marker.points.append(Point(x=float(p2[0]), y=float(p2[1]), z=z))
    return marker


def _color(r: float, g: float, b: float, a: float = 1.0):
    return (r, g, b, a)


WHITE = _color(1.0, 1.0, 1.0, 1.0)
DIM = _color(0.64, 0.72, 0.82, 0.32)
YELLOW = _color(1.0, 0.84, 0.35, 0.9)
ROAD_BASE = _color(0.10, 0.13, 0.16, 1.0)
ROAD_SURFACE = _color(0.18, 0.21, 0.25, 1.0)
ROUTE = _color(0.22, 0.74, 1.0, 0.75)
TRAJECTORY = _color(1.0, 0.73, 0.05, 0.97)
PEDESTRIAN = _color(0.98, 0.57, 0.24, 0.95)
STALLED = _color(0.94, 0.27, 0.27, 0.95)
CROSS_SIGNAL = _color(0.98, 0.58, 0.16, 0.95)
CROSS_UNSIGNALIZED = _color(0.66, 0.36, 0.95, 0.95)
BLOCKED = _color(0.94, 0.27, 0.27, 0.35)
SIGNAL_COLORS = {
    "red": _color(0.95, 0.17, 0.17, 1.0),
    "yellow": _color(0.98, 0.75, 0.10, 1.0),
    "green": _color(0.18, 0.86, 0.32, 1.0),
}


def urban_road_markers(
    scene: UrbanScene,
    signal_states: dict[str, dict[str, str]],
    stamp,
) -> MarkerArray:
    """发布城市路网底图、静态标志与信号灯。"""
    array = MarkerArray()
    scenario = scene.scenario
    lane_width = float(scenario.layout.lane_width)
    corridor_ids = (
        "east_right",
        "east_left",
        "west_inner",
        "west_outer",
    )
    corridor_centers = [
        float(scene.network.get(lane_id).points[0, 1])
        for lane_id in corridor_ids
        if lane_id in scene.network.lanes
    ]
    east_centers = [
        float(scene.network.get(lane_id).points[0, 1])
        for lane_id in ("east_right", "east_left")
        if lane_id in scene.network.lanes
    ]
    road_half = max((abs(value) for value in corridor_centers), default=0.0) + (
        0.5 * lane_width
    )
    east_band = (
        (min(east_centers) - 0.5 * lane_width, max(east_centers) + 0.5 * lane_width)
        if east_centers
        else (-0.5 * lane_width, 0.5 * lane_width)
    )

    for index, lane in enumerate(scene.network.lanes.values()):
        points = np.asarray(lane.points, dtype=float)
        if len(points) < 2:
            continue
        array.markers.append(
            _strip_marker(
                "urban_road_base",
                index,
                points,
                lane.width + 2.8,
                0.0005,
                ROAD_BASE,
                stamp,
            )
        )
        array.markers.append(
            _strip_marker(
                "urban_road_surface",
                index,
                points,
                lane.width,
                0.001,
                ROAD_SURFACE,
                stamp,
            )
        )
        for side_index, offset in enumerate((-0.5 * lane_width, 0.5 * lane_width)):
            edge = _offset_polyline(points, offset)
            # 用实心窄带画白色边线，而不是透明的 LINE_STRIP：
            # RViz 对透明 Marker 的排序容易让线被路面盖住，看起来像“未加载”。
            array.markers.append(
                _strip_marker(
                    "urban_lane_edges",
                    100 + index * 2 + side_index,
                    edge,
                    0.16,
                    0.03,
                    WHITE,
                    stamp,
                )
            )
        array.markers.append(
            _line(
                "urban_lane_centers",
                300 + index,
                [(float(x), float(y)) for x, y in points],
                0.018,
                _color(0.86, 0.91, 0.96, 0.55),
                0.035,
                stamp,
            )
        )

    # 静态障碍只由车辆本体和 STALLED 标签表示，不再把整条车道染红。
    for static_index, static_vehicle in enumerate(scenario.static_vehicles[:1]):
        lane = scene.network.lanes.get(static_vehicle.lane_id)
        if lane is None:
            continue
        x, y, _ = lane.sample(static_vehicle.s)
        array.markers.append(
            _text(
                "urban_map_labels",
                2 + static_index,
                x,
                y,
                2.0,
                "STALLED",
                _color(1.0, 0.64, 0.64, 0.95),
                0.95,
                stamp,
            )
        )

    array.markers.append(
        _text(
            "urban_map_labels",
            0,
            float(scene.route.path.x[0]),
            -road_half - 3.8,
            1.7,
            "START",
            WHITE,
            0.9,
            stamp,
        )
    )
    array.markers.append(
        _text(
            "urban_map_labels",
            1,
            float(scene.route.path.x[-1]),
            -road_half - 3.8,
            1.7,
            "GOAL",
            _color(0.52, 0.94, 0.60, 0.95),
            0.9,
            stamp,
        )
    )

    # Crosswalks and ego-approach stop lines.
    for cw_index, runtime in enumerate(scene.crosswalks):
        crosswalk = runtime.config
        for bar_index, offset in enumerate(np.linspace(
            -crosswalk.half_length * 0.85,
            crosswalk.half_length * 0.85,
            4,
        )):
            array.markers.append(
                _box(
                    "urban_crosswalk",
                    cw_index * 4 + bar_index,
                    crosswalk.x + float(offset),
                    0.0,
                    0.0,
                    0.03,
                    0.36,
                    2.0 * road_half,
                    0.025,
                    WHITE,
                    stamp,
                )
            )
        stop_x = crosswalk.x - crosswalk.half_length - crosswalk.yield_gap
        array.markers.append(
            _box(
                "urban_stop_lines",
                cw_index,
                stop_x,
                0.5 * (east_band[0] + east_band[1]),
                0.0,
                0.03,
                0.22,
                east_band[1] - east_band[0],
                0.02,
                WHITE,
                stamp,
            )
        )
        array.markers.append(
            _text(
                "urban_map_labels",
                10 + cw_index,
                crosswalk.x,
                -road_half - 3.8,
                1.3,
                "CROSSWALK",
                _color(0.80, 0.87, 0.95, 0.9),
                0.75,
                stamp,
            )
        )

    for inter_index, runtime in enumerate(scene.intersections):
        intersection = runtime.config
        stop_x = intersection.x - lane_width - 0.5
        array.markers.append(
            _box(
                "urban_stop_lines",
                100 + inter_index,
                stop_x,
                0.5 * (east_band[0] + east_band[1]),
                0.0,
                0.03,
                0.22,
                east_band[1] - east_band[0],
                0.02,
                WHITE,
                stamp,
            )
        )
        if intersection.kind == "signalized":
            states = signal_states.get(intersection.id, {})
            label = (
                f"EW {str(states.get('ew', '-')).upper()} "
                f"/ NS {str(states.get('ns', '-')).upper()}"
            )
            array.markers.append(
                _text(
                    "urban_signal_text",
                    inter_index,
                    intersection.x,
                    road_half + 7.2,
                    2.8,
                    label,
                    _color(0.92, 0.95, 0.98, 0.95),
                    0.9,
                    stamp,
                )
            )
            for group_index, (group, marker_x) in enumerate(
                (
                    ("EW", intersection.x - lane_width - 2.4),
                    ("NS", intersection.x + lane_width + 2.4),
                )
            ):
                marker_y = road_half + 4.4
                array.markers.append(
                    _box(
                        "urban_signal_bases",
                        inter_index * 2 + group_index,
                        marker_x,
                        marker_y,
                        0.0,
                        0.95,
                        0.55,
                        0.55,
                        1.15,
                        _color(0.05, 0.07, 0.09, 0.95),
                        stamp,
                        Marker.CYLINDER,
                    )
                )
                state = states.get(group.lower(), "red")
                array.markers.append(
                    _box(
                        "urban_signals",
                        inter_index * 4 + group_index,
                        marker_x,
                        marker_y,
                        0.0,
                        1.45,
                        0.9,
                        0.9,
                        0.9,
                        SIGNAL_COLORS.get(str(state), _color(0.4, 0.45, 0.5, 1.0)),
                        stamp,
                        Marker.SPHERE,
                    )
                )
                array.markers.append(
                    _text(
                        "urban_signal_groups",
                        inter_index * 2 + group_index,
                        marker_x,
                        marker_y + 1.3,
                        2.7,
                        group,
                        _color(0.75, 0.82, 0.9, 0.95),
                        0.6,
                        stamp,
                    )
                )
        else:
            array.markers.append(
                _text(
                    "urban_map_labels",
                    20 + inter_index,
                    intersection.x,
                    road_half + 6.0,
                    2.3,
                    "UNSIGNALIZED",
                    _color(0.80, 0.87, 0.95, 0.95),
                    0.75,
                    stamp,
                )
            )
            sign_x = intersection.x - lane_width - 2.4
            sign_y = -road_half - 1.8
            array.markers.append(
                _box(
                    "urban_stop_signs",
                    inter_index,
                    sign_x,
                    sign_y,
                    0.0,
                    1.0,
                    0.85,
                    0.85,
                    0.85,
                    _color(0.85, 0.12, 0.12, 0.95),
                    stamp,
                    Marker.CYLINDER,
                )
            )
            array.markers.append(
                _text(
                    "urban_stop_sign_text",
                    inter_index,
                    sign_x,
                    sign_y,
                    1.75,
                    "STOP",
                    _color(1.0, 0.96, 0.96, 1.0),
                    0.6,
                    stamp,
                )
            )
    return array


def _actor_style(actor: ObjectState):
    if actor.id == "stalled_east_left_car":
        return STALLED
    if "signal_cross" in actor.id:
        return CROSS_SIGNAL
    if "unsignalized_cross" in actor.id:
        return CROSS_UNSIGNALIZED
    if actor.classification == "pedestrian":
        return PEDESTRIAN
    return _color(0.55, 0.62, 0.72, 0.95)


def urban_actor_markers(actors: list[ObjectState], stamp) -> MarkerArray:
    array = MarkerArray()
    for index, actor in enumerate(actors):
        color = _actor_style(actor)
        if actor.classification == "pedestrian":
            array.markers.append(
                _box(
                    "urban_actors",
                    index,
                    actor.x,
                    actor.y,
                    actor.yaw,
                    0.65,
                    max(actor.width, 0.5),
                    max(actor.length, 0.5),
                    1.6,
                    color,
                    stamp,
                    Marker.CYLINDER,
                )
            )
        else:
            array.markers.append(
                _box(
                    "urban_actors",
                    index,
                    actor.x,
                    actor.y,
                    actor.yaw,
                    0.75,
                    actor.length,
                    actor.width,
                    1.5,
                    color,
                    stamp,
                )
            )
            array.markers.append(
                _box(
                    "urban_actor_cabins",
                    index,
                    actor.x,
                    actor.y,
                    actor.yaw,
                    1.5,
                    actor.length * 0.55,
                    actor.width * 0.55,
                    0.45,
                    _color(color[0] * 0.6, color[1] * 0.6, color[2] * 0.6, 0.95),
                    stamp,
                )
            )
        array.markers.append(
            _text(
                "urban_actor_labels",
                100 + index,
                actor.x,
                actor.y,
                2.2,
                actor.id.replace("_", " "),
                _color(0.94, 0.96, 0.98, 0.9),
                0.55,
                stamp,
            )
        )
    return array


def urban_planning_markers(
    scene: UrbanScene,
    plan: UrbanPlanResult,
    ego: EgoState,
    stamp,
) -> MarkerArray:
    array = MarkerArray()
    path = scene.route.path
    step = max(1, len(path.s) // 400)
    route_points = [
        (float(path.x[index]), float(path.y[index]))
        for index in range(0, len(path.s), step)
    ]
    if not route_points or route_points[-1] != (float(path.x[-1]), float(path.y[-1])):
        route_points.append((float(path.x[-1]), float(path.y[-1])))
    array.markers.append(
        _line("global_route", 0, route_points, 0.06, ROUTE, 0.10, stamp)
    )

    if plan.trajectory.points:
        points = [(point.x, point.y) for point in plan.trajectory.points]
        array.markers.append(
            _line(
                "local_trajectory",
                1,
                points,
                0.10,
                TRAJECTORY,
                0.16,
                stamp,
            )
        )
        point_marker = _common(
            "local_trajectory_points", 2, stamp, Marker.POINTS
        )
        point_marker.scale.x = 0.2
        point_marker.scale.y = 0.2
        point_marker.color.r, point_marker.color.g, point_marker.color.b, point_marker.color.a = (
            1.0,
            0.83,
            0.25,
            0.95,
        )
        for x, y in points:
            point_marker.points.append(Point(x=float(x), y=float(y), z=0.11))
        array.markers.append(point_marker)

    array.markers.append(
        _text(
            "planning_status",
            20,
            ego.x,
            ego.y + 2.4,
            2.7,
            plan.behavior,
            _color(0.95, 0.97, 1.0, 0.95),
            1.05,
            stamp,
        )
    )
    return array
