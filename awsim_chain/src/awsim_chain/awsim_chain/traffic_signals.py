"""自研交通信号相位、Lanelet2 停止线与 RViz 标记。

本链路不接 AWSIM 的 V2I/相机感知交通灯状态：信号相位由本场景的配置时钟
驱动。地图中路线 lanelet 上的 ``AutowareTrafficLight`` 提供停止线和信号灯
位置；规划器只根据自研相位与停止线停车。
"""

from __future__ import annotations

from dataclasses import dataclass

from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

from .config import TrafficSignalConfig


@dataclass(frozen=True)
class RouteSignal:
    signal_id: int
    lanelet_id: int
    stop_s: float
    stop_line: tuple[tuple[float, float], ...]
    light_positions: tuple[tuple[float, float], ...]


@dataclass(frozen=True)
class SignalStop:
    stop_s: float
    state: str
    reason: str


def extract_route_signals(router, route) -> tuple[RouteSignal, ...]:
    """从路线 lanelet 的 regulatory elements 提取交通灯。"""
    seen: set[int] = set()
    signals: list[RouteSignal] = []
    for lanelet_id in route.lanelet_ids:
        lanelet = router.lanelet_map.laneletLayer.get(int(lanelet_id))
        if lanelet is None:
            continue
        for element in lanelet.regulatoryElements:
            if type(element).__name__ != "AutowareTrafficLight":
                continue
            signal_id = int(getattr(element, "id", 0))
            if signal_id in seen:
                continue
            stop_line = getattr(element, "stopLine", None)
            if stop_line is None:
                continue
            stop_points = tuple(
                (float(point.x), float(point.y)) for point in stop_line
            )
            if not stop_points:
                continue
            stop_x = sum(point[0] for point in stop_points) / len(stop_points)
            stop_y = sum(point[1] for point in stop_points) / len(stop_points)
            index, _ = route.path.nearest_index(stop_x, stop_y)
            light_positions: list[tuple[float, float]] = []
            for light in getattr(element, "trafficLights", ()):
                points = list(light)
                if not points:
                    continue
                light_positions.append(
                    (
                        sum(float(point.x) for point in points) / len(points),
                        sum(float(point.y) for point in points) / len(points),
                    )
                )
            seen.add(signal_id)
            signals.append(
                RouteSignal(
                    signal_id=signal_id,
                    lanelet_id=int(lanelet.id),
                    stop_s=float(route.path.s[index]),
                    stop_line=stop_points,
                    light_positions=tuple(light_positions),
                )
            )
    signals.sort(key=lambda item: item.stop_s)
    return tuple(signals)


class SignalScheduler:
    def __init__(
        self,
        config: TrafficSignalConfig,
        signals: tuple[RouteSignal, ...],
    ) -> None:
        self.config = config
        self.signals = signals
        self.cycle = sum(phase.duration for phase in config.phases)

    def phase_and_remaining(self, sim_time: float) -> tuple[str, float]:
        """返回当前颜色和本相位剩余时间。"""
        if not self.config.phases:
            return "green", float("inf")
        if self.cycle <= 0.0:
            return self.config.phases[0].color, 0.0
        elapsed = (float(sim_time) + self.config.phase_offset) % self.cycle
        cursor = 0.0
        for phase in self.config.phases:
            phase_end = cursor + phase.duration
            if elapsed < phase_end:
                return phase.color, phase_end - elapsed
            cursor = phase_end
        last = self.config.phases[-1]
        return last.color, max(0.0, self.cycle - elapsed)

    def state_at(self, sim_time: float) -> str:
        return self.phase_and_remaining(sim_time)[0]

    def active_stops(
        self,
        sim_time: float,
        progress_s: float,
        velocity: float,
        plan_decel: float,
    ) -> list[SignalStop]:
        state = self.state_at(sim_time)
        stops: list[SignalStop] = []
        for signal in self.signals:
            distance = signal.stop_s - progress_s
            if distance < -self.config.stop_margin:
                continue
            if distance > self.config.approach_distance:
                continue
            should_stop = state == "red"
            if state == "yellow":
                stopping_distance = velocity * velocity / (
                    2.0 * max(plan_decel, 0.1)
                )
                should_stop = (
                    distance > stopping_distance + self.config.yellow_stop_margin
                )
            if should_stop:
                stops.append(
                    SignalStop(
                        stop_s=signal.stop_s,
                        state=state,
                        reason=(
                            f"交通灯 {signal.signal_id} {state}，"
                            f"停车于停止线 s={signal.stop_s:.1f}m"
                        ),
                    )
                )
        return stops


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
    marker.lifetime.nanosec = 1_000_000_000
    return marker


def build_signal_markers(
    signals: tuple[RouteSignal, ...],
    state: str,
    stamp,
) -> MarkerArray:
    """显示停止线和信号灯当前颜色。"""
    colors = {
        "green": (0.10, 0.86, 0.22, 1.0),
        "yellow": (1.0, 0.78, 0.08, 1.0),
        "red": (1.0, 0.10, 0.08, 1.0),
    }
    color = colors.get(state, (0.8, 0.8, 0.8, 1.0))
    array = MarkerArray()
    next_id = 100
    for signal in signals:
        stop_marker = _marker("stop_lines", next_id, Marker.LINE_LIST, stamp)
        next_id += 1
        stop_marker.scale.x = 0.22
        stop_marker.color.r = 0.9
        stop_marker.color.g = 0.9
        stop_marker.color.b = 0.9
        stop_marker.color.a = 0.75
        for start, end in zip(signal.stop_line, signal.stop_line[1:]):
            stop_marker.points.append(Point(x=start[0], y=start[1], z=0.06))
            stop_marker.points.append(Point(x=end[0], y=end[1], z=0.06))
        array.markers.append(stop_marker)

        for x, y in signal.light_positions:
            head = _marker("traffic_light_heads", next_id, Marker.SPHERE, stamp)
            next_id += 1
            head.pose.position.x = x
            head.pose.position.y = y
            head.pose.position.z = 4.0
            head.scale.x = 0.55
            head.scale.y = 0.55
            head.scale.z = 0.55
            head.color.r, head.color.g, head.color.b, head.color.a = color
            array.markers.append(head)

        label = _marker("traffic_light_labels", next_id, Marker.TEXT_VIEW_FACING, stamp)
        next_id += 1
        label.pose.position.x = signal.stop_line[0][0]
        label.pose.position.y = signal.stop_line[0][1]
        label.pose.position.z = 5.2
        label.scale.z = 0.5
        label.color.r = 1.0
        label.color.g = 1.0
        label.color.b = 1.0
        label.color.a = 0.9
        label.text = f"SELF-DEV {signal.signal_id}: {state.upper()}"
        array.markers.append(label)
    return array
