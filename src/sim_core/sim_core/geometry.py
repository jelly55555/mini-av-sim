"""二维几何工具：角度归一化、平滑插值、有向包围盒 (OBB) 重叠与距离。

用途：
  - 轨迹平滑、碰撞检测、最小间距评估都依赖这里的函数。
为什么自己实现：
  - 工程只依赖 numpy/标准库，不引入 Shapely 等额外依赖；
  - 需要的几何量很明确（2D OBB / 线段距离），自研便于阅读和测试。
"""

from __future__ import annotations

import math
from typing import Sequence

import numpy as np

Point = tuple[float, float]
Polygon = Sequence[Point]


def wrap_angle(angle: float) -> float:
    """把角度归一化到 [-pi, pi)。"""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def smootherstep(x: float) -> float:
    """五次平滑插值 0->1，端点一阶、二阶导数均为 0。"""
    x = max(0.0, min(1.0, x))
    return x * x * x * (x * (x * 6.0 - 15.0) + 10.0)


def rect_corners(cx: float, cy: float, yaw: float, length: float, width: float) -> list[Point]:
    """以 (cx, cy) 为中心、车头朝 yaw 的矩形四角，顺序为逆时针。"""
    c, s = math.cos(yaw), math.sin(yaw)
    hl, hw = 0.5 * length, 0.5 * width
    local = [(hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw)]
    return [(cx + c * lx - s * ly, cy + s * lx + c * ly) for lx, ly in local]


def ego_rect_corners(state, vehicle) -> list[Point]:
    """自车 OBB：状态参考点在后轴，转换到车身几何中心。"""
    c, s = math.cos(state.yaw), math.sin(state.yaw)
    cx = state.x + c * vehicle.center_from_rear
    cy = state.y + s * vehicle.center_from_rear
    return rect_corners(cx, cy, state.yaw, vehicle.length, vehicle.width)


def object_rect_corners(obj) -> list[Point]:
    return rect_corners(obj.x, obj.y, obj.yaw, obj.length, obj.width)


def _cross(ax: float, ay: float, bx: float, by: float) -> float:
    return ax * by - ay * bx


def _segments_intersect(a: Point, b: Point, c: Point, d: Point) -> bool:
    def orient(p: Point, q: Point, r: Point) -> float:
        return _cross(q[0] - p[0], q[1] - p[1], r[0] - p[0], r[1] - p[1])

    eps = 1e-12
    o1, o2 = orient(a, b, c), orient(a, b, d)
    o3, o4 = orient(c, d, a), orient(c, d, b)
    if ((o1 > eps and o2 < -eps) or (o1 < -eps and o2 > eps)) and (
        (o3 > eps and o4 < -eps) or (o3 < -eps and o4 > eps)
    ):
        return True

    def on_segment(p: Point, q: Point, r: Point) -> bool:
        return (
            min(p[0], q[0]) - eps <= r[0] <= max(p[0], q[0]) + eps
            and min(p[1], q[1]) - eps <= r[1] <= max(p[1], q[1]) + eps
        )

    if abs(o1) <= eps and on_segment(a, b, c):
        return True
    if abs(o2) <= eps and on_segment(a, b, d):
        return True
    if abs(o3) <= eps and on_segment(c, d, a):
        return True
    if abs(o4) <= eps and on_segment(c, d, b):
        return True
    return False


def _point_segment_distance(p: Point, a: Point, b: Point) -> float:
    vx, vy = b[0] - a[0], b[1] - a[1]
    denom = vx * vx + vy * vy
    if denom < 1e-18:
        return math.hypot(p[0] - a[0], p[1] - a[1])
    t = max(0.0, min(1.0, ((p[0] - a[0]) * vx + (p[1] - a[1]) * vy) / denom))
    return math.hypot(p[0] - (a[0] + t * vx), p[1] - (a[1] + t * vy))


def segment_distance(a: Point, b: Point, c: Point, d: Point) -> float:
    """两条线段的最近距离，相交时为 0。"""
    if _segments_intersect(a, b, c, d):
        return 0.0
    return min(
        _point_segment_distance(a, c, d),
        _point_segment_distance(b, c, d),
        _point_segment_distance(c, a, b),
        _point_segment_distance(d, a, b),
    )


def polygons_overlap(poly_a: Polygon, poly_b: Polygon) -> bool:
    """分离轴定理 (SAT) 判断两个凸多边形是否重叠或相接。"""
    for poly in (poly_a, poly_b):
        n = len(poly)
        for i in range(n):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % n]
            nx, ny = -(y2 - y1), x2 - x1
            norm = math.hypot(nx, ny)
            if norm < 1e-15:
                continue
            nx, ny = nx / norm, ny / norm
            a_proj = [p[0] * nx + p[1] * ny for p in poly_a]
            b_proj = [p[0] * nx + p[1] * ny for p in poly_b]
            if max(a_proj) < min(b_proj) or max(b_proj) < min(a_proj):
                return False
    return True


def polygon_distance(poly_a: Polygon, poly_b: Polygon) -> float:
    """两个凸多边形的最近距离；重叠时为 0。"""
    if polygons_overlap(poly_a, poly_b):
        return 0.0
    best = float("inf")
    for i in range(len(poly_a)):
        a = poly_a[i]
        b = poly_a[(i + 1) % len(poly_a)]
        for j in range(len(poly_b)):
            c = poly_b[j]
            d = poly_b[(j + 1) % len(poly_b)]
            best = min(best, segment_distance(a, b, c, d))
    return best


def project_point_to_polyline(
    points: np.ndarray,
    xy: np.ndarray,
    hint: int | None = None,
    back: int = 20,
    ahead: int = 400,
) -> tuple[int, float]:
    """把点投影到折线，返回最近点索引与距离。

    hint 给定时只搜索 [hint-back, hint+ahead]，这样可以避免闭合赛道
    “空间上重合、参数上相距一圈”的起点/终点被错误匹配。
    """
    if hint is None:
        lo, hi = 0, len(points) - 1
    else:
        lo = max(0, hint - back)
        hi = min(len(points) - 1, hint + ahead)
    diffs = points[lo : hi + 1] - xy[None, :]
    dist2 = np.einsum("ij,ij->i", diffs, diffs)
    offset = int(np.argmin(dist2))
    return lo + offset, float(math.sqrt(dist2[offset]))
