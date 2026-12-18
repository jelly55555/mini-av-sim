#!/usr/bin/env python3
"""监视自建 AWSIM 链路：自研规划状态 + AWSIM 定位真值。

用途：
  - 作为自建链路的端到端验收器；
  - 等待 /planning/status 进入 GOAL_REACHED，并确认 AWSIM 定位速度确实接近 0；
  - 输出机器可读的 CHAIN_RESULT 和人类可读的进度日志。

为什么需要：
  “能发命令”不等于“车真的按自研规划到了终点”。本工具同时检查规划状态和
  AWSIM 的定位真值（位移、终态速度），避免只看某一个 topic 造成误判。
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sim_msgs.msg import PlanningStatus


class ChainMonitor(Node):
    def __init__(self) -> None:
        super().__init__("awsim_chain_monitor")
        self.planning: PlanningStatus | None = None
        self.odom: Odometry | None = None
        self.first_odom: tuple[float, float] | None = None
        self.behavior: str | None = None
        self.goal_seen: float | None = None
        self.hold_ok_since: float | None = None
        self.odom_rows: list[dict] = []
        self.start = time.monotonic()
        self.last_report = 0.0
        self.odom_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(PlanningStatus, "/planning/status", self._on_planning, 10)
        self.create_subscription(
            Odometry,
            "/awsim/ground_truth/localization/kinematic_state",
            self._on_odom,
            self.odom_qos,
        )
        self.get_logger().info("waiting for self-built planning status and AWSIM localization")

    def _on_planning(self, msg: PlanningStatus) -> None:
        self.planning = msg
        if msg.behavior != self.behavior:
            self.behavior = msg.behavior
            self.get_logger().info(
                f"planning: {msg.behavior} | progress={msg.progress_s:.2f}m | "
                f"target_v={msg.target_velocity:.2f}m/s | {msg.reason}"
            )
            if msg.behavior == "GOAL_REACHED" and self.goal_seen is None:
                self.goal_seen = time.monotonic()

    def _on_odom(self, msg: Odometry) -> None:
        self.odom = msg
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        if self.first_odom is None:
            self.first_odom = (x, y)
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        stamp = msg.header.stamp
        self.odom_rows.append(
            {
                "sim_time": stamp.sec + stamp.nanosec * 1e-9,
                "x": x,
                "y": y,
                "z": float(msg.pose.pose.position.z),
                "yaw": yaw,
                "velocity": float(msg.twist.twist.linear.x),
                "behavior": "" if self.planning is None else self.planning.behavior,
                "progress_s": ""
                if self.planning is None
                else float(self.planning.progress_s),
            }
        )

    def _speed(self) -> float:
        if self.odom is None:
            return 0.0
        return float(self.odom.twist.twist.linear.x)

    def report(self, force: bool = False) -> None:
        now = time.monotonic()
        if not force and now - self.last_report < 5.0:
            return
        self.last_report = now
        if self.odom is None:
            self.get_logger().info(f"t={now-self.start:.1f}s waiting for AWSIM localization")
            return
        p = self.odom.pose.pose.position
        progress = self.planning.progress_s if self.planning is not None else float("nan")
        self.get_logger().info(
            f"t={now-self.start:.1f}s pose=({p.x:.2f},{p.y:.2f}) "
            f"v={self._speed():.2f}m/s behavior={self.behavior} progress={progress:.1f}m"
        )

    def succeeded(self, required_hold: float) -> bool:
        if self.planning is None or self.planning.behavior != "GOAL_REACHED":
            self.hold_ok_since = None
            return False
        if abs(self._speed()) > 0.15:
            self.hold_ok_since = None
            return False
        if self.goal_seen is None:
            return False
        if self.hold_ok_since is None:
            self.hold_ok_since = time.monotonic()
        return (time.monotonic() - self.hold_ok_since) >= required_hold and (
            time.monotonic() - self.goal_seen
        ) >= required_hold

    def odom_moved(self) -> float:
        if self.odom is None or self.first_odom is None:
            return 0.0
        x = float(self.odom.pose.pose.position.x)
        y = float(self.odom.pose.pose.position.y)
        return math.hypot(x - self.first_odom[0], y - self.first_odom[1])


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--timeout", type=float, default=150.0)
    parser.add_argument("--goal-hold", type=float, default=1.0)
    parser.add_argument("--min-travel", type=float, default=20.0)
    parser.add_argument("--csv", type=str, default="")
    args = parser.parse_args()

    rclpy.init()
    node = ChainMonitor()
    try:
        while time.monotonic() - node.start < args.timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
            node.report()
            if node.succeeded(args.goal_hold):
                break
        node.report(force=True)
        planning = node.planning
        odom = node.odom
        moved = node.odom_moved()
        success = bool(
            planning is not None
            and planning.behavior == "GOAL_REACHED"
            and odom is not None
            and abs(node._speed()) <= 0.15
            and moved >= args.min_travel
            and node.succeeded(args.goal_hold)
        )
        result = {
            "success": success,
            "planning_behavior": None if planning is None else planning.behavior,
            "planning_reason": None if planning is None else planning.reason,
            "progress_s": None if planning is None else round(float(planning.progress_s), 3),
            "target_velocity": None if planning is None else round(float(planning.target_velocity), 3),
            "awsim_speed_mps": round(node._speed(), 3),
            "odom_displacement_m": round(moved, 3),
            "wall_time_s": round(time.monotonic() - node.start, 2),
            "final_pose": None
            if odom is None
            else {
                "x": round(float(odom.pose.pose.position.x), 3),
                "y": round(float(odom.pose.pose.position.y), 3),
            },
        }
        if args.csv:
            with open(args.csv, "w", encoding="utf-8", newline="") as handle:
                fieldnames = [
                    "sim_time",
                    "x",
                    "y",
                    "z",
                    "yaw",
                    "velocity",
                    "behavior",
                    "progress_s",
                ]
                writer = csv.DictWriter(handle, fieldnames=fieldnames)
                writer.writeheader()
                writer.writerows(node.odom_rows)
            result["csv"] = args.csv
        print("CHAIN_RESULT: " + json.dumps(result, ensure_ascii=False))
        return 0 if success else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
