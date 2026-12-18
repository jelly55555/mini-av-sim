"""共享 RViz Marker 工具：城市路网节点使用的感知目标检测框。

旧 2D 环线的道路/参与者/规划 Marker 已随环线一起移除。
"""

from __future__ import annotations

from visualization_msgs.msg import Marker, MarkerArray

from sim_core.types import ObjectState

from .conversions import make_pose


def _color(r: float, g: float, b: float, a: float) -> tuple[float, float, float, float]:
    return (r, g, b, a)


def _set_common(marker: Marker, ns: str, marker_id: int, stamp) -> None:
    marker.header.frame_id = "map"
    marker.header.stamp = stamp
    marker.ns = ns
    marker.id = marker_id
    marker.action = Marker.ADD
    marker.lifetime.sec = 0
    marker.lifetime.nanosec = 0


def _small_box(
    ns: str,
    marker_id: int,
    x: float,
    y: float,
    yaw: float,
    z: float,
    sx: float,
    sy: float,
    sz: float,
    color: tuple[float, float, float, float],
    stamp,
    marker_type: int = Marker.CUBE,
) -> Marker:
    marker = Marker()
    _set_common(marker, ns, marker_id, stamp)
    marker.type = marker_type
    marker.pose = make_pose(x, y, yaw, z)
    marker.scale.x = sx
    marker.scale.y = sy
    marker.scale.z = sz
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
    return marker


def perception_markers(tracks: list[ObjectState], stamp) -> MarkerArray:
    array = MarkerArray()
    for index, track in enumerate(tracks):
        array.markers.append(
            _small_box(
                "perception",
                index,
                track.x,
                track.y,
                track.yaw,
                0.55,
                max(track.length, 0.4),
                max(track.width, 0.4),
                1.1,
                _color(0.76, 0.52, 0.98, 0.42),
                stamp,
            )
        )
    return array
