"""Lanelet2 地图与车辆/轨迹的 RViz Marker 生成。

用途：
  - 为自建 AWSIM 链路的 RViz 主视图提供 Shinjuku Lanelet2 地图显示；
  - 在同一个 3D 视图里叠加 A* 路线、局部轨迹和自车位置；
  - 让 RViz 不至于只有相机 Image 面板、主 3D 视图为空。

边界：
  - 只是可视化；不改变规划/控制；
  - 不调用官方 map loader/perception/RViz 插件，直接读取已有 Lanelet2 对象；
  - 相机 Image 由 awsim_camera.rviz 单独显示，与此模块无关。
"""

from __future__ import annotations

from geometry_msgs.msg import Point, Pose
from visualization_msgs.msg import Marker, MarkerArray

from sim_core.types import EgoState, Trajectory

from .conversions import quaternion_from_yaw
from .lanelet_route import LaneletRoute


def _marker(
    namespace: str,
    marker_id: int,
    marker_type: int,
    stamp,
) -> Marker:
    marker = Marker()
    marker.header.frame_id = "map"
    marker.header.stamp = stamp
    marker.ns = namespace
    marker.id = marker_id
    marker.action = Marker.ADD
    marker.type = marker_type
    marker.pose.orientation.w = 1.0
    marker.lifetime.sec = 0
    marker.lifetime.nanosec = 0
    return marker


def _line_list(
    namespace: str,
    marker_id: int,
    color: tuple[float, float, float, float],
    width: float,
    stamp,
) -> Marker:
    marker = _marker(namespace, marker_id, Marker.LINE_LIST, stamp)
    marker.scale.x = float(width)
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
    return marker


def _append_segments(marker: Marker, points, z: float) -> None:
    points = list(points)
    for start, end in zip(points, points[1:]):
        marker.points.append(Point(x=float(start.x), y=float(start.y), z=z))
        marker.points.append(Point(x=float(end.x), y=float(end.y), z=z))


def build_lanelet_map_markers(
    lanelet_map,
    route_lanelet_ids: list[int],
    stamp,
) -> MarkerArray:
    """把 Lanelet2 边界/中心线画成 RViz 线要素。"""
    boundaries = _line_list(
        "lanelet_boundaries",
        0,
        (0.48, 0.53, 0.60, 0.85),
        0.10,
        stamp,
    )
    centers = _line_list(
        "lanelet_centers",
        1,
        (0.62, 0.62, 0.32, 0.28),
        0.055,
        stamp,
    )
    route_ids = {int(item) for item in route_lanelet_ids}
    route_boundaries = _line_list(
        "route_lanelets",
        2,
        (0.16, 0.72, 1.0, 0.9),
        0.16,
        stamp,
    )
    for lanelet in lanelet_map.laneletLayer:
        for bound in (lanelet.leftBound, lanelet.rightBound):
            _append_segments(boundaries, bound, 0.02)
            if int(lanelet.id) in route_ids:
                _append_segments(route_boundaries, bound, 0.035)
        _append_segments(centers, lanelet.centerline, 0.03)

    array = MarkerArray()
    array.markers.extend([boundaries, centers, route_boundaries])
    return array


def build_planning_markers(
    route: LaneletRoute,
    trajectory: Trajectory,
    ego: EgoState,
    stamp,
) -> MarkerArray:
    """A* 路线 + 局部轨迹 + 自车箭头。"""
    array = MarkerArray()

    route_marker = _marker("planning_route", 0, Marker.LINE_STRIP, stamp)
    route_marker.scale.x = 0.28
    route_marker.color.r = 0.15
    route_marker.color.g = 0.72
    route_marker.color.b = 1.0
    route_marker.color.a = 0.95
    path = route.path
    for x, y in zip(path.x, path.y):
        route_marker.points.append(Point(x=float(x), y=float(y), z=0.10))
    array.markers.append(route_marker)

    if trajectory.points:
        trajectory_marker = _marker(
            "planning_trajectory", 1, Marker.LINE_STRIP, stamp
        )
        trajectory_marker.scale.x = 0.18
        trajectory_marker.color.r = 1.0
        trajectory_marker.color.g = 0.72
        trajectory_marker.color.b = 0.08
        trajectory_marker.color.a = 0.95
        for point in trajectory.points:
            trajectory_marker.points.append(
                Point(x=float(point.x), y=float(point.y), z=0.13)
            )
        array.markers.append(trajectory_marker)

    ego_marker = _marker("ego_vehicle", 2, Marker.ARROW, stamp)
    ego_pose = Pose()
    ego_pose.position.x = float(ego.x)
    ego_pose.position.y = float(ego.y)
    ego_pose.position.z = 0.65
    qx, qy, qz, qw = quaternion_from_yaw(ego.yaw)
    ego_pose.orientation.x = qx
    ego_pose.orientation.y = qy
    ego_pose.orientation.z = qz
    ego_pose.orientation.w = qw
    ego_marker.pose = ego_pose
    ego_marker.scale.x = 3.0
    ego_marker.scale.y = 0.70
    ego_marker.scale.z = 0.70
    ego_marker.color.r = 0.17
    ego_marker.color.g = 0.86
    ego_marker.color.b = 0.79
    ego_marker.color.a = 0.98
    array.markers.append(ego_marker)

    return array


def refresh_marker_stamp(markers: MarkerArray, stamp) -> None:
    for marker in markers.markers:
        marker.header.stamp = stamp
