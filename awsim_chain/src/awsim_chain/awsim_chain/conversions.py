"""自研 AWSIM 链路内的 ROS 消息转换。

与主工程 `sim_ros/conversions.py` 保持相同约定，但只保留本链路用到的
轨迹/控制/位姿转换，避免 AWSIM 工作区必须依赖主工程全部节点包。
"""

from __future__ import annotations

import math

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sim_core.types import ControlCommand, EgoState, Trajectory
from sim_msgs.msg import (
    ControlCommand as ControlCommandMsg,
    Trajectory as TrajectoryMsg,
    TrajectoryPoint as TrajectoryPointMsg,
)


def quaternion_from_yaw(yaw: float) -> tuple[float, float, float, float]:
    return 0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw)


def yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def odom_to_ego(msg: Odometry) -> EgoState:
    return EgoState(
        x=float(msg.pose.pose.position.x),
        y=float(msg.pose.pose.position.y),
        yaw=yaw_from_quaternion(msg.pose.pose.orientation),
        velocity=float(msg.twist.twist.linear.x),
    )


def make_tf(stamp, x: float, y: float, yaw: float) -> TransformStamped:
    transform = TransformStamped()
    transform.header.stamp = stamp
    transform.header.frame_id = "map"
    transform.child_frame_id = "base_link"
    transform.transform.translation.x = float(x)
    transform.transform.translation.y = float(y)
    transform.transform.translation.z = 0.0
    transform.transform.rotation.z = math.sin(0.5 * yaw)
    transform.transform.rotation.w = math.cos(0.5 * yaw)
    return transform


def trajectory_to_msg(trajectory: Trajectory, stamp) -> TrajectoryMsg:
    msg = TrajectoryMsg()
    msg.header.stamp = stamp
    msg.header.frame_id = "map"
    for point in trajectory.points:
        item = TrajectoryPointMsg()
        item.position.x = float(point.x)
        item.position.y = float(point.y)
        item.position.z = 0.0
        item.yaw = float(point.yaw)
        item.curvature = float(point.curvature)
        item.velocity = float(point.velocity)
        item.acceleration = float(point.acceleration)
        item.path_s = float(point.path_s)
        item.time_from_start = float(point.time_from_start)
        msg.points.append(item)
    return msg


def trajectory_from_msg(msg: TrajectoryMsg) -> Trajectory:
    trajectory = Trajectory()
    for item in msg.points:
        from sim_core.types import TrajectoryPoint

        trajectory.points.append(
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
    return trajectory


def control_to_msg(command: ControlCommand, stamp) -> ControlCommandMsg:
    msg = ControlCommandMsg()
    msg.header.stamp = stamp
    msg.header.frame_id = "map"
    msg.acceleration = float(command.acceleration)
    msg.steering_angle = float(command.steering_angle)
    msg.target_velocity = float(command.target_velocity)
    return msg
