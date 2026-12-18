"""目标级感知跟踪结果的 RViz Marker。

这些 Marker 只显示感知模块当前输出的目标框和 ID/置信度，用来与场景真值
（actor markers）区分；不参与规划和控制。
"""

from __future__ import annotations

from visualization_msgs.msg import Marker, MarkerArray

from sim_core.types import ObjectState

from .conversions import quaternion_from_yaw


def build_perception_markers(
    tracks: list[ObjectState], stamp
) -> MarkerArray:
    array = MarkerArray()
    for index, track in enumerate(tracks):
        box = Marker()
        box.header.frame_id = "map"
        box.header.stamp = stamp
        box.ns = "perception_tracks"
        box.id = index
        box.action = Marker.ADD
        box.type = Marker.CUBE
        box.pose.position.x = float(track.x)
        box.pose.position.y = float(track.y)
        box.pose.position.z = 0.9
        qx, qy, qz, qw = quaternion_from_yaw(float(track.yaw))
        box.pose.orientation.x = qx
        box.pose.orientation.y = qy
        box.pose.orientation.z = qz
        box.pose.orientation.w = qw
        box.scale.x = max(float(track.length), 0.4)
        box.scale.y = max(float(track.width), 0.4)
        box.scale.z = 2.0 if track.classification == "pedestrian" else 1.5
        box.color.r = 0.75
        box.color.g = 0.45
        box.color.b = 0.98
        box.color.a = 0.35
        box.lifetime.sec = 0
        box.lifetime.nanosec = 250_000_000
        array.markers.append(box)

        label = Marker()
        label.header = box.header
        label.ns = "perception_labels"
        label.id = 1000 + index
        label.action = Marker.ADD
        label.type = Marker.TEXT_VIEW_FACING
        label.pose.position.x = float(track.x)
        label.pose.position.y = float(track.y)
        label.pose.position.z = 3.0
        label.pose.orientation.w = 1.0
        label.scale.z = 0.55
        label.color.r = 0.95
        label.color.g = 0.85
        label.color.b = 1.0
        label.color.a = 1.0
        label.text = f"{track.id} {track.confidence:.2f}"
        label.lifetime.sec = 0
        label.lifetime.nanosec = 250_000_000
        array.markers.append(label)
    return array
