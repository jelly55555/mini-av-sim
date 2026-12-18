#!/usr/bin/env python3
"""Render the urban-network headless run into overview/keyframes/video.

Outputs (in the input directory):
  - overview.png: full bidirectional road with A* route, stalled/blocked lanes,
    signalized/unsignalized intersections and crosswalks.
  - keyframes.png: key moments (route switch, signal, crosswalk, yield,
    bidirectional-road overtaking and being overtaken).
  - final_frame.png: final state with the full route visible.
  - demo.mp4 / demo.gif: follow-camera animation with a behavior HUD.

The renderer consumes only ``replay.json`` and ``metrics.json`` produced by
``scripts/run_urban_network.py``; it does not read simulator internals.
"""

from __future__ import annotations

import argparse
import json
import math
import shutil
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.animation import FFMpegWriter, FuncAnimation  # noqa: E402
from matplotlib.patches import Polygon, RegularPolygon  # noqa: E402

# ---------------------------------------------------------------------------
# Theme
# ---------------------------------------------------------------------------
BG = "#0b1016"
PANEL = "#0f1720"
HUD_BG = "#0b1219"
TEXT = "#e6edf3"
MUTED = "#8b98a9"
ROUTE = "#38bdf8"
TRAJ = "#fbbf24"
EGO = "#2dd4bf"
EGO_CABIN = "#0b4b55"
PED = "#fb923c"
ROAD_BASE = "#1f2831"
ROAD_SURFACE = "#2c3540"
ROAD_EDGE = "#99a4b3"
LANE_LINE = "#cbd5e1"
CROSSWALK = "#f8fafc"
STOP_SIGN = "#dc2626"
STALLED = "#ef4444"
CROSS_SIGNAL = "#f97316"
CROSS_UNSIGNALIZED = "#a855f7"
DEFAULT_ACTOR = "#64748b"
SIGNAL_COLORS = {"red": "#ef4444", "yellow": "#eab308", "green": "#22c55e"}

BEHAVIOR_STYLE = {
    "DRIVE": ("#166534", "DRIVE"),
    "STOP_SIGNAL": ("#b91c1c", "SIGNAL RED"),
    "YIELD_UNSIGNALIZED": ("#7c3aed", "UNSIGNALIZED YIELD"),
    "YIELD_PEDESTRIAN": ("#c2410c", "PEDESTRIAN YIELD"),
    "STOP_GOAL": ("#a16207", "STOPPING AT GOAL"),
    "GOAL_REACHED": ("#15803d", "GOAL REACHED"),
}


# ---------------------------------------------------------------------------
# Geometry helpers
# ---------------------------------------------------------------------------
def _offset_polyline(points: np.ndarray, offset: float) -> np.ndarray:
    points = np.asarray(points, dtype=float)
    tangents = np.zeros_like(points)
    if len(points) == 1:
        return points + offset
    tangents[1:-1] = points[2:] - points[:-2]
    tangents[0] = points[1] - points[0]
    tangents[-1] = points[-1] - points[-2]
    lengths = np.linalg.norm(tangents, axis=1)
    lengths[lengths < 1e-9] = 1.0
    tangents /= lengths[:, None]
    normals = np.column_stack([-tangents[:, 1], tangents[:, 0]])
    return points + normals * offset


def _strip(points: np.ndarray, width: float) -> np.ndarray:
    points = np.asarray(points, dtype=float)
    left = _offset_polyline(points, 0.5 * width)
    right = _offset_polyline(points, -0.5 * width)
    return np.vstack([left, right[::-1]])


def _transform(points: np.ndarray, x: float, y: float, yaw: float) -> np.ndarray:
    points = np.asarray(points, dtype=float)
    c, s = math.cos(yaw), math.sin(yaw)
    return np.column_stack(
        [x + c * points[:, 0] - s * points[:, 1], y + s * points[:, 0] + c * points[:, 1]]
    )


def _vehicle_outline(length: float, width: float) -> np.ndarray:
    hl, hw = 0.5 * length, 0.5 * width
    return np.array(
        [
            (hl, 0.70 * hw),
            (hl - 0.22, hw),
            (-hl + 0.22, hw),
            (-hl, 0.70 * hw),
            (-hl, -0.70 * hw),
            (-hl + 0.22, -hw),
            (hl - 0.22, -hw),
            (hl, -0.70 * hw),
        ]
    )


def _vehicle_cabin(length: float, width: float) -> np.ndarray:
    hl, hw = 0.5 * length, 0.5 * width
    return np.array(
        [
            (-0.10 * hl, 0.54 * hw),
            (0.34 * hl, 0.46 * hw),
            (0.52 * hl, 0.22 * hw),
            (0.52 * hl, -0.22 * hw),
            (0.34 * hl, -0.46 * hw),
            (-0.10 * hl, -0.54 * hw),
        ]
    )


def _ego_outline(vehicle: dict) -> np.ndarray:
    front = vehicle["wheel_base"] + vehicle["front_overhang"]
    rear = -vehicle["rear_overhang"]
    hw = 0.5 * _ego_width(vehicle)
    return np.array(
        [
            (front, 0.68 * hw),
            (front - 0.28, hw),
            (rear + 0.25, hw),
            (rear, 0.68 * hw),
            (rear, -0.68 * hw),
            (rear + 0.25, -hw),
            (front - 0.28, -hw),
            (front, -0.68 * hw),
        ]
    )


def _ego_cabin(vehicle: dict) -> np.ndarray:
    front = vehicle["wheel_base"] + vehicle["front_overhang"]
    rear = -vehicle["rear_overhang"]
    hw = 0.5 * _ego_width(vehicle)
    return np.array(
        [
            (front - 1.15, 0.52 * hw),
            (front - 0.45, 0.40 * hw),
            (front - 0.35, 0.20 * hw),
            (front - 0.35, -0.20 * hw),
            (front - 0.45, -0.40 * hw),
            (front - 1.15, -0.52 * hw),
            (rear + 0.55, -0.55 * hw),
            (rear + 0.55, 0.55 * hw),
        ]
    )


def _ego_width(vehicle: dict) -> float:
    if "width" in vehicle:
        return float(vehicle["width"])
    return float(
        vehicle["wheel_tread"] + vehicle["left_overhang"] + vehicle["right_overhang"]
    )


def _lane_centerline(meta: dict, lane_id: str) -> np.ndarray:
    lane = meta["network_lanes"][lane_id]
    return np.asarray(lane["points"], dtype=float)


def _sample_polyline(points: np.ndarray, s: float) -> tuple[float, float, float]:
    points = np.asarray(points, dtype=float)
    if len(points) == 1:
        return float(points[0, 0]), float(points[0, 1]), 0.0
    segment = points[1:] - points[:-1]
    lengths = np.linalg.norm(segment, axis=1)
    cumulative = np.concatenate([[0.0], np.cumsum(lengths)])
    s = max(0.0, min(float(s), float(cumulative[-1])))
    index = int(np.searchsorted(cumulative, s, side="right") - 1)
    index = max(0, min(index, len(segment) - 1))
    local = (s - cumulative[index]) / max(float(lengths[index]), 1e-9)
    point = points[index] + local * segment[index]
    yaw = math.atan2(segment[index, 1], segment[index, 0])
    return float(point[0]), float(point[1]), yaw


def _world_bounds(meta: dict, margin: float = 10.0) -> tuple[float, float, float, float]:
    all_points = np.vstack(
        [np.asarray(lane["points"], dtype=float) for lane in meta["network_lanes"].values()]
    )
    return (
        float(all_points[:, 0].min() - margin),
        float(all_points[:, 0].max() + margin),
        float(all_points[:, 1].min() - margin),
        float(all_points[:, 1].max() + margin),
    )


# ---------------------------------------------------------------------------
# Static map
# ---------------------------------------------------------------------------
def _arrow(ax, x: float, y: float, yaw: float, color: str, size: float = 1.0) -> None:
    points = np.array(
        [
            (size, 0.0),
            (-0.45 * size, 0.35 * size),
            (-0.45 * size, -0.35 * size),
        ]
    )
    ax.add_patch(
        Polygon(
            _transform(points, x, y, yaw),
            closed=True,
            facecolor=color,
            edgecolor="none",
            alpha=0.8,
            zorder=3.2,
        )
    )


def draw_static_map(ax, meta: dict, show_labels: bool = True) -> None:
    """Draw roads, lane markings, A* route, blocked lane and crosswalks."""
    scenario = meta["scenario"]
    lane_width = float(scenario["layout"]["lane_width"])
    lanes = meta["network_lanes"]
    corridor_ids = [
        lane_id
        for lane_id in ("east_right", "east_left", "west_inner", "west_outer")
        if lane_id in lanes
    ]
    cross_ids = [key for key in lanes if key not in corridor_ids]
    corridor_centers = [
        float(np.asarray(lanes[lane_id]["points"], dtype=float)[0, 1])
        for lane_id in corridor_ids
    ]
    east_centers = [
        float(np.asarray(lanes[lane_id]["points"], dtype=float)[0, 1])
        for lane_id in ("east_right", "east_left")
        if lane_id in lanes
    ]
    road_half = max((abs(value) for value in corridor_centers), default=0.0) + (
        0.5 * lane_width
    )
    east_band = (
        (min(east_centers) - 0.5 * lane_width, max(east_centers) + 0.5 * lane_width)
        if east_centers
        else (-0.5 * lane_width, 0.5 * lane_width)
    )

    # Road bases: corridor lane strips plus one rectangle per cross street.
    for lane_id in corridor_ids:
        if lane_id not in lanes:
            continue
        points = _lane_centerline(meta, lane_id)
        ax.add_patch(
            Polygon(
                _strip(points, lane_width + 2.8),
                closed=True,
                facecolor=ROAD_BASE,
                edgecolor="none",
                zorder=1.0,
            )
        )
    for intersection in scenario["intersections"]:
        x = float(intersection["x"])
        half = float(scenario["layout"]["cross_street"]["half_length"])
        width = 2.0 * lane_width + 2.8
        ax.add_patch(
            Polygon(
                np.array(
                    [
                        (x - 0.5 * width, -half),
                        (x + 0.5 * width, -half),
                        (x + 0.5 * width, half),
                        (x - 0.5 * width, half),
                    ]
                ),
                closed=True,
                facecolor=ROAD_BASE,
                edgecolor="none",
                zorder=1.1,
            )
        )

    # Lane surfaces.
    for lane_id in corridor_ids:
        if lane_id not in lanes:
            continue
        points = _lane_centerline(meta, lane_id)
        ax.add_patch(
            Polygon(
                _strip(points, lane_width),
                closed=True,
                facecolor=ROAD_SURFACE,
                edgecolor="none",
                zorder=1.2,
            )
        )
    for lane_id in cross_ids:
        points = _lane_centerline(meta, lane_id)
        ax.add_patch(
            Polygon(
                _strip(points, lane_width),
                closed=True,
                facecolor=ROAD_SURFACE,
                edgecolor="none",
                zorder=1.2,
            )
        )

    # Lane edges and center guides.
    for lane_id, lane in lanes.items():
        points = np.asarray(lane["points"], dtype=float)
        if len(points) < 2:
            continue
        for side in (-0.5 * lane_width, 0.5 * lane_width):
            edge = _offset_polyline(points, side)
            ax.plot(
                edge[:, 0],
                edge[:, 1],
                color=ROAD_EDGE,
                lw=0.8,
                alpha=0.55,
                zorder=2.0,
            )
        ax.plot(
            points[:, 0],
            points[:, 1],
            color=LANE_LINE,
            lw=0.75,
            ls=(0, (4.0, 4.0)),
            alpha=0.32,
            zorder=2.0,
        )

    # Intersection edge lines for the ego corridor.
    for intersection in scenario["intersections"]:
        x = float(intersection["x"])
        for side in (-0.5 * lane_width, 0.5 * lane_width):
            ax.plot(
                [x - lane_width, x + lane_width],
                [side, side],
                color=ROAD_EDGE,
                lw=0.8,
                alpha=0.55,
                zorder=2.1,
            )
        for edge_x in (x - lane_width, x + lane_width):
            ax.plot(
                [edge_x, edge_x],
                [-lane_width, lane_width],
                color=ROAD_EDGE,
                lw=0.8,
                alpha=0.55,
                zorder=2.1,
            )

    # A* route.
    path = np.asarray(meta["global_path"], dtype=float)
    ax.plot(
        path[:, 0],
        path[:, 1],
        color=ROUTE,
        lw=1.9,
        alpha=0.9,
        solid_capstyle="round",
        zorder=2.8,
    )
    segment_lengths = np.linalg.norm(np.diff(path, axis=0), axis=1)
    cumulative = np.concatenate([[0.0], np.cumsum(segment_lengths)])
    for s in np.arange(12.0, float(cumulative[-1]), 42.0):
        x, y, yaw = _sample_polyline(path, float(s))
        _arrow(ax, x, y, yaw, ROUTE, size=1.15)

    # Crosswalk zebra bars and the yield lines.
    for crosswalk in scenario["crosswalks"]:
        x = float(crosswalk["x"])
        half_length = float(crosswalk["half_length"])
        y_half = road_half
        for offset in np.linspace(-half_length * 0.85, half_length * 0.85, 4):
            ax.add_patch(
                Polygon(
                    np.array(
                        [
                            (x + offset - 0.18, -y_half),
                            (x + offset + 0.18, -y_half),
                            (x + offset + 0.18, y_half),
                            (x + offset - 0.18, y_half),
                        ]
                    ),
                    closed=True,
                    facecolor=CROSSWALK,
                    edgecolor="none",
                    alpha=0.82,
                    zorder=2.6,
                )
            )
        stop_x = x - half_length - float(crosswalk["yield_gap"])
        ax.plot(
            [stop_x, stop_x],
            [east_band[0], east_band[1]],
            color=CROSSWALK,
            lw=1.8,
            alpha=0.9,
            zorder=2.7,
        )

    # Intersection stop lines.
    for intersection in scenario["intersections"]:
        x = float(intersection["x"]) - lane_width - 0.5
        ax.plot(
            [x, x],
            [east_band[0], east_band[1]],
            color=CROSSWALK,
            lw=1.8,
            alpha=0.9,
            zorder=2.7,
        )

    # Unsignalized stop sign.
    for intersection in scenario["intersections"]:
        if intersection["kind"] != "unsignalized":
            continue
        x = float(intersection["x"])
        sign_x = x - lane_width - 2.4
        sign_y = -road_half - 1.6
        ax.add_patch(
            RegularPolygon(
                (sign_x, sign_y),
                numVertices=8,
                radius=0.75,
                orientation=math.pi / 8.0,
                facecolor=STOP_SIGN,
                edgecolor="white",
                lw=0.8,
                zorder=4.2,
            )
        )
        ax.text(
            sign_x,
            sign_y,
            "STOP",
            ha="center",
            va="center",
            color="white",
            fontsize=5.5,
            fontweight="bold",
            zorder=4.3,
        )

    # Static annotations.
    if show_labels:
        for intersection in scenario["intersections"]:
            x = float(intersection["x"])
            kind = "SIGNALIZED" if intersection["kind"] == "signalized" else "UNSIGNALIZED"
            ax.text(
                x,
                road_half + 3.0,
                kind,
                ha="center",
                va="center",
                color=MUTED,
                fontsize=6.5,
                bbox=dict(facecolor=BG, edgecolor="none", alpha=0.65, pad=1.6),
                zorder=5.0,
            )
            if intersection["kind"] == "signalized":
                for group, marker_x in (
                    ("EW", x - lane_width - 2.4),
                    ("NS", x + lane_width + 2.4),
                ):
                    ax.text(
                        marker_x,
                        road_half + 1.6,
                        group,
                        ha="center",
                        va="center",
                        color=MUTED,
                        fontsize=5.5,
                        zorder=5.0,
                    )
        for label, player_x, color in (
            ("START", meta["start_pose"][0], "#cbd5e1"),
            ("GOAL", meta["goal_pose"][0], "#86efac"),
        ):
            ax.text(
                float(player_x),
                -road_half - 3.8,
                label,
                ha="center",
                va="center",
                color=color,
                fontsize=7.0,
                fontweight="bold",
                bbox=dict(facecolor=BG, edgecolor="none", alpha=0.65, pad=1.6),
                zorder=5.0,
            )
    ax.set_facecolor(BG)
    ax.set_xticks([])
    ax.set_yticks([])
    for spine in ax.spines.values():
        spine.set_visible(False)


# ---------------------------------------------------------------------------
# Per-frame scene panel
# ---------------------------------------------------------------------------
def _actor_color(actor: dict) -> str:
    identifier = str(actor["id"])
    if identifier == "stalled_east_left_car":
        return STALLED
    if "signal_cross" in identifier:
        return CROSS_SIGNAL
    if "unsignalized_cross" in identifier:
        return CROSS_UNSIGNALIZED
    if actor["classification"] == "pedestrian":
        return PED
    return DEFAULT_ACTOR


def _actor_edge(actor: dict) -> str:
    if actor["classification"] == "pedestrian":
        return "#fff7ed"
    return "#e2e8f0"


def _signal_color(state: str | None) -> str:
    return SIGNAL_COLORS.get(str(state), "#64748b")


def _route_lane_at_progress(meta: dict, progress_s: float) -> str:
    for span in meta.get("route_lane_spans", []):
        if float(span["s_start"]) <= progress_s < float(span["s_end"]):
            return str(span["lane_id"])
    if meta.get("route_lane_spans"):
        return str(meta["route_lane_spans"][-1]["lane_id"])
    return "-"


def _format_signals(frame: dict) -> str:
    chunks = []
    for signal_id, states in sorted(frame.get("signals", {}).items()):
        label = signal_id.upper().replace("_", " ")
        chunks.append(
            f"{label} EW {str(states.get('ew', '-')).upper()} / NS {str(states.get('ns', '-')).upper()}"
        )
    return "   ".join(chunks) if chunks else "NO SIGNALIZED INTERSECTION IN RANGE"


class ScenePanel:
    def __init__(
        self,
        ax,
        meta: dict,
        frames: list[dict],
        follow: bool = False,
        hud: bool = False,
        view: tuple[float, float, float] | None = None,
    ) -> None:
        self.ax = ax
        self.meta = meta
        self.frames = frames
        self.vehicle = meta["vehicle"]
        self.follow = follow
        self.hud_enabled = hud
        self.view = view
        ax.set_facecolor(BG)
        # Keep the axes box at its grid cell size; with fixed panels this
        # avoids matplotlib shrinking the map to a thin horizontal strip.
        ax.set_aspect("equal", adjustable="datalim")
        draw_static_map(ax, meta)
        self._setup_dynamic()
        if self.view is not None:
            self._set_view(*self.view)
        if follow:
            self._follow_view(0)
        if hud:
            self._setup_hud()
        self.update(0)

    def _setup_dynamic(self) -> None:
        first = self.frames[0]
        ax = self.ax
        self._vehicle_artists: dict[str, tuple[Polygon, Polygon]] = {}
        all_actors: dict[str, dict] = {}
        for frame in self.frames:
            for actor in frame["actors"]:
                all_actors.setdefault(str(actor["id"]), actor)
        for actor in all_actors.values():
            if actor["classification"] == "pedestrian":
                continue
            color = _actor_color(actor)
            body = Polygon(
                np.zeros((0, 2)),
                closed=True,
                facecolor=color,
                edgecolor=_actor_edge(actor),
                lw=0.7,
                zorder=4.5,
            )
            cabin = Polygon(
                np.zeros((0, 2)),
                closed=True,
                facecolor=color,
                edgecolor="none",
                alpha=0.55,
                zorder=4.6,
            )
            ax.add_patch(body)
            ax.add_patch(cabin)
            self._vehicle_artists[str(actor["id"])] = (body, cabin)
        self._pedestrian_ids = [
            str(actor["id"])
            for actor in all_actors.values()
            if actor["classification"] == "pedestrian"
        ]
        self._pedestrian_scatter = ax.scatter(
            [],
            [],
            s=55,
            marker="o",
            facecolors=PED,
            edgecolors="#fff7ed",
            lw=0.9,
            zorder=7.5,
        )

        self._ego_body = Polygon(
            np.zeros((0, 2)),
            closed=True,
            facecolor=EGO,
            edgecolor="#ecfeff",
            lw=0.9,
            zorder=8.5,
        )
        self._ego_cabin = Polygon(
            np.zeros((0, 2)),
            closed=True,
            facecolor=EGO_CABIN,
            edgecolor="#0f172a",
            lw=0.5,
            zorder=8.6,
        )
        ax.add_patch(self._ego_body)
        ax.add_patch(self._ego_cabin)

        (self._trajectory,) = ax.plot(
            [],
            [],
            color=TRAJ,
            lw=1.5,
            marker="o",
            markersize=2.2,
            alpha=0.95,
            zorder=6.8,
        )

        self._signal_markers: list[tuple[str, str, object]] = []
        for intersection in self.meta["scenario"]["intersections"]:
            if intersection["kind"] != "signalized":
                continue
            x = float(intersection["x"])
            lane_width = float(self.meta["scenario"]["layout"]["lane_width"])
            for group, marker_x in (
                ("ew", x - lane_width - 2.4),
                ("ns", x + lane_width + 2.4),
            ):
                marker = ax.scatter(
                    [marker_x],
                    [0.5 * lane_width + 3.6],
                    s=70,
                    marker="o",
                    facecolors=["#64748b"],
                    edgecolors="#f8fafc",
                    lw=0.8,
                    zorder=9.0,
                )
                self._signal_markers.append((str(intersection["id"]), group, marker))

    def _update_actor_artists(self, frame: dict) -> None:
        lane_width = float(self.meta["scenario"]["layout"]["lane_width"])
        frame_actors = {str(actor["id"]): actor for actor in frame["actors"]}
        for actor_id, (body, cabin) in self._vehicle_artists.items():
            actor = frame_actors.get(actor_id)
            if actor is None:
                body.set_xy(np.zeros((0, 2)))
                cabin.set_xy(np.zeros((0, 2)))
                continue
            body.set_xy(
                _transform(
                    _vehicle_outline(actor["length"], actor["width"]),
                    actor["x"],
                    actor["y"],
                    actor["yaw"],
                )
            )
            cabin.set_xy(
                _transform(
                    _vehicle_cabin(actor["length"], actor["width"]),
                    actor["x"],
                    actor["y"],
                    actor["yaw"],
                )
            )
        pedestrian_offsets = []
        for actor_id in self._pedestrian_ids:
            actor = frame_actors.get(actor_id)
            if actor is not None:
                pedestrian_offsets.append([actor["x"], actor["y"]])
        self._pedestrian_scatter.set_offsets(
            np.asarray(pedestrian_offsets, dtype=float)
            if pedestrian_offsets
            else np.zeros((0, 2))
        )
        self._signal_markers: list[tuple[str, str, object]]
        for signal_id, group, marker in self._signal_markers:
            state = frame.get("signals", {}).get(signal_id, {}).get(group, "red")
            marker.set_facecolor([_signal_color(state)])

    def _update_ego(self, frame: dict) -> None:
        ego = frame["ego"]
        self._ego_body.set_xy(
            _transform(
                _ego_outline(self.vehicle), ego["x"], ego["y"], ego["yaw"]
            )
        )
        self._ego_cabin.set_xy(
            _transform(_ego_cabin(self.vehicle), ego["x"], ego["y"], ego["yaw"])
        )

    def _update_trajectory(self, frame: dict) -> None:
        trajectory = np.asarray(frame.get("trajectory", []), dtype=float)
        if trajectory.size:
            self._trajectory.set_data(trajectory[:, 0], trajectory[:, 1])
        else:
            self._trajectory.set_data([], [])

    def _set_view(self, center_x: float, center_y: float, x_span: float) -> None:
        # view = (center_x, center_y, x_span); y span follows the axes aspect.
        position = self.ax.get_position()
        figure = self.ax.figure
        aspect = (
            figure.get_figwidth() * position.width
        ) / max(figure.get_figheight() * position.height, 1e-9)
        y_span = x_span / max(aspect, 1e-6)
        self.ax.set_xlim(center_x - 0.5 * x_span, center_x + 0.5 * x_span)
        self.ax.set_ylim(center_y - 0.5 * y_span, center_y + 0.5 * y_span)

    def _follow_view(self, frame_index: int) -> None:
        ego = self.frames[frame_index]["ego"]
        x_span = 80.0
        position = self.ax.get_position()
        aspect = (
            self.ax.figure.get_figwidth() * position.width
        ) / max(self.ax.figure.get_figheight() * position.height, 1e-9)
        y_span = x_span / max(aspect, 1e-6)
        x_center = float(ego["x"]) + 20.0
        y_center = float(ego["y"]) * 0.7 + 2.0
        self.ax.set_xlim(x_center - 0.5 * x_span, x_center + 0.5 * x_span)
        self.ax.set_ylim(y_center - 0.5 * y_span, y_center + 0.5 * y_span)

    def _setup_hud(self) -> None:
        ax = self.ax
        box = dict(facecolor=HUD_BG, edgecolor="none", alpha=0.72, pad=3.5)
        ax.text(
            0.012,
            0.982,
            "MINI AV SIM / URBAN NETWORK",
            transform=ax.transAxes,
            ha="left",
            va="top",
            color=TEXT,
            fontsize=13.0,
            fontweight="bold",
            zorder=30,
            bbox=box,
        )
        route = " -> ".join(str(item) for item in self.meta.get("route_lane_ids", []))
        blocked = ", ".join(str(item) for item in self.meta.get("blocked_lanes", []))
        ax.text(
            0.012,
            0.938,
            f"route: {route}   |   blocked: {blocked}",
            transform=ax.transAxes,
            ha="left",
            va="top",
            color="#7dd3fc",
            fontsize=8.0,
            zorder=30,
            bbox=box,
        )
        self._hud_time = ax.text(
            0.988,
            0.982,
            "",
            transform=ax.transAxes,
            ha="right",
            va="top",
            color=TEXT,
            fontsize=9.0,
            zorder=30,
            bbox=box,
        )
        self._hud_behavior = ax.text(
            0.988,
            0.942,
            "",
            transform=ax.transAxes,
            ha="right",
            va="top",
            color="white",
            fontsize=9.5,
            fontweight="bold",
            zorder=31,
            bbox=dict(
                facecolor="#166534", edgecolor="none", alpha=0.88, pad=3.5
            ),
        )
        self._hud_speed = ax.text(
            0.988,
            0.895,
            "",
            transform=ax.transAxes,
            ha="right",
            va="top",
            color=TEXT,
            fontsize=8.2,
            zorder=30,
            bbox=box,
        )
        self._hud_signals = ax.text(
            0.012,
            0.022,
            "",
            transform=ax.transAxes,
            ha="left",
            va="bottom",
            color=TEXT,
            fontsize=7.8,
            zorder=30,
            bbox=box,
        )
        self._hud_gap = ax.text(
            0.988,
            0.022,
            "",
            transform=ax.transAxes,
            ha="right",
            va="bottom",
            color=TEXT,
            fontsize=7.8,
            zorder=30,
            bbox=box,
        )

    def _update_hud(self, frame: dict) -> None:
        if not self.hud_enabled:
            return
        ego = frame["ego"]
        behavior = str(frame["behavior"])
        color, label = BEHAVIOR_STYLE.get(behavior, ("#334155", behavior))
        self._hud_time.set_text(f"t = {float(frame['t']):6.2f} s")
        self._hud_behavior.set_text(label)
        self._hud_behavior.get_bbox_patch().set_facecolor(color)
        self._hud_speed.set_text(
            f"v {float(ego['velocity']):5.2f} m/s   target {float(frame.get('target_velocity', 0.0)):5.2f}"
        )
        signals = _format_signals(frame)
        lane = _route_lane_at_progress(self.meta, float(frame.get("progress_s", 0.0)))
        self._hud_signals.set_text(f"{signals}   |   lane {lane}")
        self._hud_gap.set_text(
            f"gap veh {float(frame.get('clearance_vehicle', 0.0)):4.1f} m / "
            f"ped {float(frame.get('clearance_pedestrian', 0.0)):4.1f} m"
        )

    def update(self, frame_index: int) -> None:
        self.frame_index = int(frame_index)
        frame = self.frames[self.frame_index]
        self._update_actor_artists(frame)
        self._update_ego(frame)
        self._update_trajectory(frame)
        if self.follow:
            self._follow_view(self.frame_index)
        if self.hud_enabled:
            self._update_hud(frame)


# ---------------------------------------------------------------------------
# Keyframe selection
# ---------------------------------------------------------------------------
@dataclass
class Keyframe:
    title: str
    subtitle: str
    frame_index: int
    frame: dict
    center_x: float
    center_y: float
    span: float


def _segments(frames: list[dict], predicate) -> list[tuple[int, int]]:
    result: list[tuple[int, int]] = []
    start: int | None = None
    for index, frame in enumerate(frames):
        if predicate(frame):
            if start is None:
                start = index
        elif start is not None:
            result.append((start, index - 1))
            start = None
    if start is not None:
        result.append((start, len(frames) - 1))
    return result


def _frame_with_actor(frame: dict, actor_id: str) -> dict | None:
    for actor in frame["actors"]:
        if actor["id"] == actor_id:
            return actor
    return None


def _intervals_to_frames(intervals: list[tuple[int, int]]) -> list[int]:
    return [index for start, end in intervals for index in range(start, end + 1)]


def _select_keyframes(meta: dict, frames: list[dict]) -> list[Keyframe]:
    scenario = meta["scenario"]
    lane_width = float(scenario["layout"]["lane_width"])
    main_car_id = scenario["static_vehicles"][0]["id"]
    main_car_x = 75.0
    first_main = _frame_with_actor(frames[0], main_car_id)
    if first_main is not None:
        main_car_x = float(first_main["x"])

    route_index = min(
        range(len(frames)),
        key=lambda i: abs(float(frames[i]["ego"]["x"]) - main_car_x),
    )

    signal_low = _segments(
        frames,
        lambda f: f["behavior"] == "STOP_SIGNAL" and float(f["ego"]["velocity"]) < 0.1,
    )
    if signal_low:
        start, end = max(signal_low, key=lambda item: item[1] - item[0])
        signal_index = (start + end) // 2
    else:
        candidates = _intervals_to_frames(
            _segments(frames, lambda f: f["behavior"] == "STOP_SIGNAL")
        )
        signal_index = candidates[len(candidates) // 2] if candidates else route_index

    ped_low = _segments(
        frames,
        lambda f: f["behavior"] == "YIELD_PEDESTRIAN"
        and float(f["ego"]["velocity"]) < 0.1,
    )
    if ped_low:
        start, end = ped_low[0]
        ped_index = (start + end) // 2
    else:
        candidates = _intervals_to_frames(
            _segments(frames, lambda f: f["behavior"] == "YIELD_PEDESTRIAN")
        )
        ped_index = candidates[len(candidates) // 2] if candidates else signal_index

    unsig_low = _segments(
        frames,
        lambda f: f["behavior"] == "YIELD_UNSIGNALIZED"
        and float(f["ego"]["velocity"]) < 0.1,
    )
    unsig_index = unsig_low[0][0] if unsig_low else route_index
    if unsig_low:
        start, end = max(unsig_low, key=lambda item: item[1] - item[0])
        unsig_cross_id = None
        for item in scenario["cross_vehicles"]:
            for intersection in scenario["intersections"]:
                if (
                    intersection["kind"] == "unsignalized"
                    and item["intersection_id"] == intersection["id"]
                ):
                    unsig_cross_id = item["id"]
                    break
            if unsig_cross_id:
                break
        candidates = list(range(start, end + 1))
        if unsig_cross_id:
            def cross_distance(index: int) -> float:
                actor = _frame_with_actor(frames[index], unsig_cross_id)
                if actor is None:
                    return 1e9
                return abs(float(actor["y"]))
            unsig_index = min(candidates, key=cross_distance)
        else:
            unsig_index = (start + end) // 2

    # Locate the pedestrian crosswalk used by the selected pedestrian frame.
    ped_ego_x = float(frames[ped_index]["ego"]["x"])
    ped_crosswalk = min(
        scenario["crosswalks"],
        key=lambda item: abs(float(item["x"]) - ped_ego_x),
    )
    signal_intersection = min(
        [i for i in scenario["intersections"] if i["kind"] == "signalized"],
        key=lambda item: abs(float(item["x"]) - float(frames[signal_index]["ego"]["x"])),
    )
    unsig_intersection = min(
        [i for i in scenario["intersections"] if i["kind"] == "unsignalized"],
        key=lambda item: abs(float(item["x"]) - float(frames[unsig_index]["ego"]["x"])),
    )

    road_vehicle_ids = {item["id"] for item in scenario.get("road_vehicles", [])}
    lane_change_index = None
    left_change_segments = _segments(
        frames,
        lambda f: bool(f.get("lane_change_active"))
        and f.get("lane_change_direction") == "left",
    )
    if left_change_segments:
        start, end = left_change_segments[0]
        candidates = list(range(start, end + 1))
        lane_change_index = candidates[len(candidates) // 2]
        for index in candidates:
            if _frame_with_actor(frames[index], "two_way_slow_car") is not None:
                lane_change_index = index
                break
    fast_pass_index = None
    for index, frame in enumerate(frames):
        ego_x = float(frame["ego"]["x"])
        if fast_pass_index is None:
            fast = _frame_with_actor(frame, "two_way_fast_car")
            if (
                fast is not None
                and "two_way_fast_car" in road_vehicle_ids
                and float(fast["x"]) > ego_x
            ):
                fast_pass_index = index
        if fast_pass_index is not None:
            break

    keyframes = [
        Keyframe(
            title="1  FULL TWO-WAY ROAD / STALLED VEHICLE",
            subtitle="Static fault car occupies east_left; A* route uses east_right",
            frame_index=route_index,
            frame=frames[route_index],
            center_x=main_car_x,
            center_y=0.0,
            span=75.0,
        ),
        Keyframe(
            title="2  SIGNALIZED INTERSECTION / STOP AT RED",
            subtitle="Ego waits at the stop line and resumes on the EW green phase",
            frame_index=signal_index,
            frame=frames[signal_index],
            center_x=float(signal_intersection["x"]),
            center_y=0.0,
            span=52.0,
        ),
        Keyframe(
            title="3  CROSSWALK / PEDESTRIAN YIELD",
            subtitle="Pedestrian starts on ego approach; vehicle yields before the stripes",
            frame_index=ped_index,
            frame=frames[ped_index],
            center_x=float(ped_crosswalk["x"]),
            center_y=0.0,
            span=44.0,
        ),
        Keyframe(
            title="4  UNSIGNALIZED INTERSECTION / YIELD",
            subtitle="Full stop, then wait for cross traffic in the conflict zone",
            frame_index=unsig_index,
            frame=frames[unsig_index],
            center_x=float(unsig_intersection["x"]),
            center_y=0.0,
            span=52.0,
        ),
    ]
    if lane_change_index is not None:
        lane_change_center_x = float(frames[lane_change_index]["ego"]["x"]) - 12.0
        slow_actor = _frame_with_actor(
            frames[lane_change_index], "two_way_slow_car"
        )
        if slow_actor is not None:
            lane_change_center_x = 0.5 * (
                float(frames[lane_change_index]["ego"]["x"])
                + float(slow_actor["x"])
            )
        keyframes.append(
            Keyframe(
                title="5  OBSTACLE CUT-IN / EGO LANE CHANGE",
                subtitle="Perceived slow car enters ego lane; ego changes left",
                frame_index=lane_change_index,
                frame=frames[lane_change_index],
                center_x=lane_change_center_x,
                center_y=0.0,
                span=70.0,
            )
        )
    if fast_pass_index is not None:
        keyframes.append(
            Keyframe(
                title="6  FAST VEHICLE OVERTAKES EGO",
                subtitle="Same-direction fast car passes the ego from behind",
                frame_index=fast_pass_index,
                frame=frames[fast_pass_index],
                center_x=float(frames[fast_pass_index]["ego"]["x"]) + 6.0,
                center_y=0.0,
                span=60.0,
            )
        )
    return keyframes


# ---------------------------------------------------------------------------
# Figures
# ---------------------------------------------------------------------------
def _add_panel_label(ax, frame: dict, keyframe: Keyframe) -> None:
    ax.text(
        0.0,
        1.095,
        keyframe.title,
        transform=ax.transAxes,
        ha="left",
        va="bottom",
        color=TEXT,
        fontsize=11.5,
        fontweight="bold",
        zorder=20,
    )
    ax.text(
        0.0,
        1.035,
        keyframe.subtitle,
        transform=ax.transAxes,
        ha="left",
        va="bottom",
        color=MUTED,
        fontsize=7.4,
        zorder=20,
    )
    ax.text(
        0.985,
        0.98,
        f"t = {float(frame['t']):.1f} s",
        transform=ax.transAxes,
        ha="right",
        va="top",
        color=TEXT,
        fontsize=8.0,
        zorder=20,
        bbox=dict(facecolor=HUD_BG, edgecolor="none", alpha=0.75, pad=2.5),
    )


def render_keyframes(meta: dict, frames: list[dict], output: Path) -> None:
    specs = _select_keyframes(meta, frames)
    columns = 3 if len(specs) > 4 else 2
    rows = max(2, (len(specs) + columns - 1) // columns)
    fig = plt.figure(figsize=(22.0 if columns == 3 else 16.0, 10.2), facecolor=BG)
    grid = fig.add_gridspec(
        rows,
        columns,
        left=0.022,
        right=0.982,
        bottom=0.045,
        top=0.825,
        wspace=0.045,
        hspace=0.30,
    )
    fig.text(
        0.022,
        0.955,
        "MINI AV SIM / URBAN NETWORK KEY MOMENTS",
        ha="left",
        va="center",
        color=TEXT,
        fontsize=19.0,
        fontweight="bold",
    )
    fig.text(
        0.022,
        0.915,
        "two-way four-lane road  |  signals  |  unsignalized yield  |  pedestrian crossings  |  obstacle cut-in / ego lane change",
        ha="left",
        va="center",
        color=MUTED,
        fontsize=9.2,
    )
    for index, spec in enumerate(specs):
        ax = fig.add_subplot(grid[index // columns, index % columns])
        ax.set_facecolor(BG)
        panel = ScenePanel(ax, meta, frames, view=(spec.center_x, spec.center_y, spec.span))
        panel.update(spec.frame_index)
        _add_panel_label(ax, spec.frame, spec)
    fig.savefig(output / "keyframes.png", dpi=130, facecolor=BG)
    plt.close(fig)


def render_overview(meta: dict, frames: list[dict], output: Path) -> None:
    fig = plt.figure(figsize=(16.0, 6.2), facecolor=BG)
    ax = fig.add_axes([0.012, 0.045, 0.975, 0.795])
    x_min, x_max, y_min, y_max = _world_bounds(meta, margin=9.0)
    panel = ScenePanel(ax, meta, frames)
    ax.set_xlim(x_min, x_max)
    ax.set_ylim(y_min, y_max)
    panel.update(0)
    fig.text(
        0.018,
        0.945,
        "URBAN NETWORK SCENARIO OVERVIEW",
        ha="left",
        va="center",
        color=TEXT,
        fontsize=18.0,
        fontweight="bold",
    )
    fig.text(
        0.018,
        0.882,
        f"A* route: {' -> '.join(meta.get('route_lane_ids', []))}   |   blocked lane: "
        f"{', '.join(meta.get('blocked_lanes', []))}   |   "
        f"route length: {float(meta.get('route_length_m', 0.0)):.2f} m",
        ha="left",
        va="center",
        color="#7dd3fc",
        fontsize=8.8,
    )
    fig.text(
        0.982,
        0.882,
        "full two-way four-lane road  |  signals  |  crosswalks  |  stalled vehicle  |  lane-change traffic",
        ha="right",
        va="center",
        color=MUTED,
        fontsize=8.0,
    )
    fig.savefig(output / "overview.png", dpi=130, facecolor=BG)
    plt.close(fig)


def make_gif(video_path: Path, gif_path: Path, width: int, fps: int) -> None:
    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg is None:
        print("ffmpeg not found; skip GIF")
        return
    subprocess.run(
        [
            ffmpeg,
            "-y",
            "-loglevel",
            "error",
            "-i",
            str(video_path),
            "-vf",
            f"fps={fps},scale={width}:-1:flags=lanczos",
            "-loop",
            "0",
            str(gif_path),
        ],
        check=True,
    )


def render_video(
    meta: dict,
    frames: list[dict],
    output: Path,
    fps: int = 10,
    step: int = 1,
) -> None:
    used_frames = frames[:: max(1, step)]
    fig = plt.figure(figsize=(16.0, 9.0), facecolor=BG)
    ax = fig.add_axes([0.0, 0.0, 1.0, 1.0])
    panel = ScenePanel(ax, meta, frames, follow=True, hud=True)

    def update(index: int) -> None:
        frame_index = min(index * step, len(frames) - 1)
        panel.update(frame_index)

    animation = FuncAnimation(
        fig,
        update,
        frames=range(len(used_frames)),
        interval=1000.0 / fps,
        blit=False,
        repeat=False,
    )
    writer = FFMpegWriter(
        fps=fps,
        metadata={"title": "mini_av_sim urban network", "artist": "mini_av_sim"},
        bitrate=3800,
        codec="libx264",
        extra_args=["-pix_fmt", "yuv420p"],
    )
    video_path = output / "demo.mp4"
    animation.save(str(video_path), writer=writer, dpi=100)
    animation._stop()  # type: ignore[attr-defined]
    plt.close(fig)
    print(f"wrote {video_path}")


def render_final(meta: dict, frames: list[dict], output: Path) -> None:
    final_index = len(frames) - 1
    fig = plt.figure(figsize=(16.0, 9.0), facecolor=BG)
    ax = fig.add_axes([0.012, 0.05, 0.976, 0.84])
    panel = ScenePanel(ax, meta, frames, follow=False, hud=False)
    x_min, x_max, y_min, y_max = _world_bounds(meta, margin=9.0)
    ax.set_xlim(x_min, x_max)
    ax.set_ylim(y_min, y_max)
    panel.update(final_index)
    fig.text(
        0.018,
        0.955,
        "URBAN NETWORK / FINAL STATE",
        ha="left",
        va="center",
        color=TEXT,
        fontsize=18.0,
        fontweight="bold",
    )
    fig.text(
        0.018,
        0.20,
        f"GOAL REACHED at t = {float(frames[-1]['t']):.2f} s",
        ha="left",
        va="center",
        color="#86efac",
        fontsize=14.0,
        fontweight="bold",
    )
    fig.savefig(output / "final_frame.png", dpi=130, facecolor=BG)
    plt.close(fig)


def read_replay(path: Path) -> tuple[dict, list[dict]]:
    with path.open(encoding="utf-8") as handle:
        replay = json.load(handle)
    return replay["meta"], replay["frames"]


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Render urban network replay")
    parser.add_argument(
        "--input-dir", type=Path, default=Path("results/urban_network")
    )
    parser.add_argument("--skip-video", action="store_true")
    parser.add_argument("--skip-gif", action="store_true")
    parser.add_argument("--video-fps", type=int, default=10)
    parser.add_argument(
        "--video-step",
        type=int,
        default=1,
        help="render every Nth logged frame (use 2 for 5 fps)",
    )
    parser.add_argument("--gif-width", type=int, default=960)
    parser.add_argument("--gif-fps", type=int, default=8)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    input_dir = args.input_dir
    output = input_dir
    meta, frames = read_replay(input_dir / "replay.json")
    render_overview(meta, frames, output)
    print(f"wrote {output / 'overview.png'}")
    render_keyframes(meta, frames, output)
    print(f"wrote {output / 'keyframes.png'}")
    if not args.skip_video:
        render_video(
            meta,
            frames,
            output,
            fps=args.video_fps,
            step=args.video_step,
        )
        if not args.skip_gif:
            video_path = output / "demo.mp4"
            gif_path = output / "demo.gif"
            make_gif(video_path, gif_path, args.gif_width, args.gif_fps)
            print(f"wrote {gif_path}")
        render_final(meta, frames, output)
        print(f"wrote {output / 'final_frame.png'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
