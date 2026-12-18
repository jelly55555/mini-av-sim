"""sim_core Python 数据结构与 sim_msgs ROS 消息的相互转换。

用途：
  - 所有 ROS 节点统一通过本模块读写消息，避免重复手写四元数/字段映射；
  - 核心算法保持不依赖 ROS，节点只做薄薄一层消息适配。

关键约定：
  - 所有位姿都在 map 坐标系，车辆参考点为后轴中心（base_link）；
  - 目标 msg 的 twist.linear.x/y 存的是世界系速度分量，维度 z 仅用于标记。
"""

from __future__ import annotations

import math

from geometry_msgs.msg import Point, Pose, Quaternion, TransformStamped
from sim_msgs.msg import (
    ControlCommand as ControlCommandMsg,
    Object as ObjectMsg,
    Trajectory as TrajectoryMsg,
    TrajectoryPoint as TrajectoryPointMsg,
)

from sim_core.types import (
    ControlCommand,
    ObjectState,
    Trajectory,
    TrajectoryPoint,
)


def quaternion_from_yaw(yaw: float) -> Quaternion:
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(0.5 * yaw)
    q.w = math.cos(0.5 * yaw)
    return q


def yaw_from_quaternion(q: Quaternion) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def make_pose(x: float, y: float, yaw: float, z: float = 0.0) -> Pose:
    pose = Pose()
    pose.position.x = float(x)
    pose.position.y = float(y)
    pose.position.z = float(z)
    pose.orientation = quaternion_from_yaw(yaw)
    return pose


def object_to_msg(obj: ObjectState, stamp) -> ObjectMsg:
    msg = ObjectMsg()
    msg.header.stamp = stamp
    msg.header.frame_id = "map"
    msg.id = obj.id
    msg.classification = obj.classification
    msg.pose = make_pose(obj.x, obj.y, obj.yaw)
    msg.twist.linear.x = float(obj.vx)
    msg.twist.linear.y = float(obj.vy)
    msg.dimensions.x = float(obj.length)
    msg.dimensions.y = float(obj.width)
    if obj.classification == "pedestrian":
        msg.dimensions.z = 1.7
    else:
        msg.dimensions.z = 1.5
    msg.confidence = float(obj.confidence)
    return msg


def object_msg_to_state(msg: ObjectMsg) -> ObjectState:
    return ObjectState(
        id=msg.id,
        classification=msg.classification,
        x=float(msg.pose.position.x),
        y=float(msg.pose.position.y),
        yaw=yaw_from_quaternion(msg.pose.orientation),
        vx=float(msg.twist.linear.x),
        vy=float(msg.twist.linear.y),
        length=float(msg.dimensions.x),
        width=float(msg.dimensions.y),
        confidence=float(msg.confidence),
    )


def trajectory_to_msg(trajectory: Trajectory, stamp) -> TrajectoryMsg:
    msg = TrajectoryMsg()
    msg.header.stamp = stamp
    msg.header.frame_id = "map"
    for point in trajectory.points:
        item = TrajectoryPointMsg()
        item.position = Point(x=float(point.x), y=float(point.y), z=0.0)
        item.yaw = float(point.yaw)
        item.curvature = float(point.curvature)
        item.velocity = float(point.velocity)
        item.acceleration = float(point.acceleration)
        item.path_s = float(point.path_s)
        item.time_from_start = float(point.time_from_start)
        msg.points.append(item)
    return msg


def trajectory_from_msg(msg: TrajectoryMsg) -> Trajectory:
    points = []
    for item in msg.points:
        points.append(
            TrajectoryPoint(
                x=float(item.position.x),
                y=float(item.position.y),
                yaw=float(item.yaw),
                curvature=float(item.curvature),
                velocity=float(item.velocity),
                acceleration=float(item.acceleration),
                path_s=float(item.path_s),
                time_from_start=float(item.time_from_start),
            )
        )
    return Trajectory(points=points)


def control_command_to_msg(command: ControlCommand, stamp) -> ControlCommandMsg:
    msg = ControlCommandMsg()
    msg.header.stamp = stamp
    msg.header.frame_id = "map"
    msg.acceleration = float(command.acceleration)
    msg.steering_angle = float(command.steering_angle)
    msg.target_velocity = float(command.target_velocity)
    return msg


def make_tf_map_to_base_link(stamp, x: float, y: float, yaw: float) -> TransformStamped:
    transform = TransformStamped()
    transform.header.stamp = stamp
    transform.header.frame_id = "map"
    transform.child_frame_id = "base_link"
    transform.transform.translation.x = float(x)
    transform.transform.translation.y = float(y)
    transform.transform.translation.z = 0.0
    transform.transform.rotation = quaternion_from_yaw(yaw)
    return transform


def make_odom_pose(x: float, y: float, yaw: float, z: float = 0.0) -> Pose:
    return make_pose(x, y, yaw, z)
