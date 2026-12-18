#!/usr/bin/env python3
"""把一次自建 AWSIM 链路的运行结果画成 2D 对照图。

输入：
  - 同一份 chain YAML（重算 Lanelet2 A* 路线与计划路径）；
  - chain_monitor 写出的 AWSIM 定位轨迹 CSV。

输出：
  - 全路线图（Lanelet 边界 + 计划路径 + AWSIM 实际轨迹 + 起终点）；
  - 交叉口/弯道局部放大图；
  - 标题栏中的链路验收摘要。

用途：
  AWSIM 是 3D Vulkan 窗口；在无 GPU/无法抓取 Unity swapchain 的 CI 环境中，
  本图使用 AWSIM 自身发布的定位真值证明自车确实沿计划路线到达目标。
"""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from awsim_chain.config import load_chain_config  # noqa: E402
from awsim_chain.lanelet_route import LaneletRouter  # noqa: E402

BG = "#0b1016"
TEXT = "#e6edf3"
MUTED = "#8b98a9"
LANE = "#3d4b5c"
ROUTE_LANE = "#38bdf8"
PLANNED = "#22d3ee"
ACTUAL = "#fb923c"
START = "#22c55e"
GOAL = "#facc15"
FINAL = "#c084fc"


def read_trace(path: Path) -> dict[str, np.ndarray]:
    rows = []
    with path.open(encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            rows.append(
                {
                    "sim_time": float(row["sim_time"]),
                    "x": float(row["x"]),
                    "y": float(row["y"]),
                    "yaw": float(row["yaw"]),
                    "velocity": float(row["velocity"]),
                }
            )
    return {key: np.array([row[key] for row in rows]) for key in rows[0]}


def _lanelet_points(lanelet):
    return np.array([[p.x, p.y] for p in lanelet.centerline])


def _extent(points: np.ndarray, pad: float) -> tuple[float, float, float, float]:
    return (
        float(points[:, 0].min() - pad),
        float(points[:, 0].max() + pad),
        float(points[:, 1].min() - pad),
        float(points[:, 1].max() + pad),
    )


def draw_lanelets(ax, router: LaneletRouter, route_ids: set[int], bounds) -> None:
    x0, x1, y0, y1 = bounds
    for lanelet in router.lanelet_map.laneletLayer:
        center = _lanelet_points(lanelet)
        if center[:, 0].max() < x0 or center[:, 0].min() > x1:
            continue
        if center[:, 1].max() < y0 or center[:, 1].min() > y1:
            continue
        if lanelet.id in route_ids:
            color, lw, alpha = ROUTE_LANE, 0.9, 0.8
        else:
            color, lw, alpha = LANE, 0.7, 0.6
        try:
            left = np.array([[p.x, p.y] for p in lanelet.leftBound])
            right = np.array([[p.x, p.y] for p in lanelet.rightBound])
            ax.plot(left[:, 0], left[:, 1], color=color, lw=lw, alpha=alpha, zorder=1)
            ax.plot(right[:, 0], right[:, 1], color=color, lw=lw, alpha=alpha, zorder=1)
        except Exception:
            pass
        ax.plot(center[:, 0], center[:, 1], color=LANE, lw=0.45, ls=":", alpha=0.7, zorder=1.2)
        if lanelet.id in route_ids:
            mid = center[len(center) // 2]
            ax.text(mid[0], mid[1], str(lanelet.id), color=ROUTE_LANE, fontsize=7, alpha=0.9, zorder=5)


def draw_vehicle(ax, x: float, y: float, yaw: float, color: str, label: str | None = None) -> None:
    hl, hw = 2.3, 0.95
    corners = np.array(
        [(hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw), (hl, hw)], dtype=float
    )
    c, s = math.cos(yaw), math.sin(yaw)
    rotated = np.column_stack(
        [x + c * corners[:, 0] - s * corners[:, 1], y + s * corners[:, 0] + c * corners[:, 1]]
    )
    ax.fill(
        rotated[:, 0],
        rotated[:, 1],
        color=color,
        alpha=0.9,
        zorder=8,
        label=label,
    )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("config", type=Path)
    parser.add_argument("csv", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    cfg = load_chain_config(args.config)
    router = LaneletRouter(cfg.map.lanelet2_map, cfg.map.mgrs_origin)
    route = router.plan_from_config(cfg.route, cfg.lane_follow, cfg.overtake)
    trace = read_trace(args.csv)
    path = route.path
    route_ids = set(route.lanelet_ids)

    goal_error = math.hypot(trace["x"][-1] - path.x[-1], trace["y"][-1] - path.y[-1])
    trace_length = float(
        np.linalg.norm(
            np.column_stack(
                [np.diff(trace["x"]), np.diff(trace["y"])]
            ),
            axis=1,
        ).sum()
    )
    duration = float(trace["sim_time"][-1] - trace["sim_time"][0])

    fig = plt.figure(figsize=(15.5, 7.6), dpi=125, facecolor=BG)
    gs = fig.add_gridspec(
        1, 2, width_ratios=[1.25, 1.0], left=0.035, right=0.985, top=0.80, bottom=0.055, wspace=0.10
    )
    ax_main = fig.add_subplot(gs[0, 0])
    ax_zoom = fig.add_subplot(gs[0, 1])

    full_bounds = _extent(np.column_stack([path.x, path.y]), 16.0)
    zoom_mask = (path.s >= 8.0) & (path.s <= 100.0)
    zoom_points = np.column_stack([path.x[zoom_mask], path.y[zoom_mask]])
    zoom_bounds = _extent(zoom_points, 9.0)

    for ax, bounds, title in (
        (ax_main, full_bounds, "FULL ROUTE"),
        (ax_zoom, zoom_bounds, "START LANE CHANGE / FIRST JUNCTION (ZOOM)"),
    ):
        ax.set_facecolor(BG)
        draw_lanelets(ax, router, route_ids, bounds)
        ax.plot(path.x, path.y, color=PLANNED, lw=1.7, label="self-built planned path", zorder=4)
        ax.plot(
            trace["x"],
            trace["y"],
            color=ACTUAL,
            lw=2.1,
            ls=(0, (5, 3)),
            alpha=0.95,
            label="AWSIM localization truth",
            zorder=6,
        )
        ax.scatter([trace["x"][0]], [trace["y"][0]], s=55, color=START, zorder=9, label="start")
        ax.scatter([path.x[-1]], [path.y[-1]], s=170, marker="*", color=GOAL, zorder=7, label="goal")
        draw_vehicle(
            ax, trace["x"][-1], trace["y"][-1], trace["yaw"][-1], FINAL, "final ego bbox"
        )
        ax.set_xlim(bounds[0], bounds[1])
        ax.set_ylim(bounds[2], bounds[3])
        ax.set_aspect("equal", adjustable="box")
        ax.set_xticks([])
        ax.set_yticks([])
        for spine in ax.spines.values():
            spine.set_color("#1f2937")
        ax.set_title(title, loc="left", color=TEXT, fontsize=10, fontweight="bold", pad=8)
        ax.legend(
            loc="lower left",
            facecolor="#0b1219",
            edgecolor="#1f2937",
            labelcolor=TEXT,
            fontsize=7.2,
            framealpha=0.9,
        )

    # 最终朝向使用 CSV 末行的最后若干点估计。
    fig.text(
        0.035,
        0.955,
        "SELF-BUILT AWSIM CHAIN  /  SHINJUKU",
        color=TEXT,
        fontsize=18,
        fontweight="bold",
    )
    summary = (
        f"lanelets {route.lanelet_ids}    path {route.length:.2f} m    "
        f"trace {trace_length:.2f} m    goal error {goal_error:.2f} m    "
        f"final v {trace['velocity'][-1]:.2f} m/s    sim duration {duration:.1f} s    "
        f"A* expansions {route.expansions}"
    )
    fig.text(0.035, 0.905, summary, color="#cbd5e1", fontsize=9.5)
    fig.text(
        0.035,
        0.865,
        "No official Autoware nodes: own Lanelet2 A*, own lane-follow planner, own controller, own AWSIM I/O bridge. "
        "Orange trace is AWSIM's ground-truth localization.",
        color=MUTED,
        fontsize=8.2,
    )
    fig.savefig(args.output, dpi=125, facecolor=BG)
    plt.close(fig)


if __name__ == "__main__":
    main()
