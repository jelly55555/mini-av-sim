"""城市路网闭环仿真调度、事件记录与数据导出准备。

调度节奏与旧环线一致：物理 50Hz、感知 20Hz、规划 10Hz、日志 10Hz。
控制器和车辆动力学直接复用 ``sim_core`` 的既有实现。
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass

from sim_core.controller import PurePursuitController
from sim_core.dynamics import KinematicBicycleModel
from sim_core.geometry import ego_rect_corners, object_rect_corners, polygon_distance
from sim_core.perception import ObjectPerception
from sim_core.types import ControlCommand, ObjectState, VehicleParams

from .planner import UrbanLocalPlanner, UrbanPlanResult
from .scenario import UrbanScene
from .world import UrbanWorld


@dataclass
class UrbanSimulationResult:
    phase: str
    sim_time: float
    timeline: list[dict]
    events: list[dict]
    frames: list[dict]
    meta: dict
    metrics: dict


class UrbanClosedLoopSimulator:
    def __init__(self, scene: UrbanScene, vehicle: VehicleParams) -> None:
        self.scene = scene
        self.vehicle = vehicle
        self.scenario = scene.scenario
        self.world = UrbanWorld(scene)
        self.perception = ObjectPerception(self.scenario.sensor)
        self.planner = UrbanLocalPlanner(scene, vehicle)
        self.controller = PurePursuitController(
            vehicle, self.scenario.controller, self.scenario.simulation
        )
        self.dynamics = KinematicBicycleModel(vehicle, self.scenario.simulation)

        path = scene.route.path
        self.dynamics.reset(
            float(path.x[0]),
            float(path.y[0]),
            float(path.yaw[0]),
            float(self.scenario.ego.initial_velocity),
        )
        self.ego = self.dynamics.state
        self.time = 0.0
        self.phase = "RUNNING"
        self.timeline: list[dict] = []
        self.frames: list[dict] = []
        self.events: list[dict] = []
        self.last_tracks: list[ObjectState] = []
        self.latest_plan: UrbanPlanResult | None = None
        self.last_control = ControlCommand()
        self._perception_accumulator = 0.0
        self._planning_accumulator = 0.0
        self._log_accumulator = 0.0
        self._last_logged_t: float | None = None
        self._previous_behavior: str | None = None
        self._previous_lane_change: bool = False
        self._lane_change_direction: str = ""
        self._previous_flags: dict[str, bool] = {
            "signal_stop": False,
            "yield_unsignalized": False,
            "yield_pedestrian": False,
        }
        self._goal_reached_logged = False
        self._goal_hold_start: float | None = None
        self._previous_progress = 0.0
        self._red_light_reported: set[str] = set()
        self._crosswalk_reported: set[str] = set()
        lane_half = 0.5 * float(self.scenario.layout.lane_width)
        lane_centers = [
            float(self.scene.network.get(lane_id).points[0, 1])
            for lane_id in ("east_right", "east_left")
            if lane_id in self.scene.network.lanes
        ]
        self._east_lane_band = (
            min(lane_centers) - lane_half,
            max(lane_centers) + lane_half,
        )
        self._meta = self._build_meta()
        self._event(
            "route_selected",
            f"自研 A* 路线：{list(scene.route.lane_ids)}；阻塞车道：{list(scene.blocked_lanes)}",
        )
        self.latest_plan = self._plan()
        self._previous_progress = self.latest_plan.progress_s
        self._handle_new_plan(self.latest_plan)

    # ------------------------------------------------------------------
    # 记录/事件辅助
    # ------------------------------------------------------------------
    def _event(self, kind: str, message: str) -> None:
        self.events.append(
            {"t": round(self.time, 3), "type": kind, "message": message}
        )

    def _drain_world_events(self) -> None:
        for kind, message in self.world.pending_events:
            self._event(kind, message)
        self.world.pending_events.clear()

    def _plan(self) -> UrbanPlanResult:
        signals = self.world.signal_states_for_ego()
        plan = self.planner.plan(
            self.ego, self.last_tracks, signals, self.time
        )
        self._check_red_light_and_crosswalk(plan)
        return plan

    def _check_red_light_and_crosswalk(self, plan: UrbanPlanResult) -> None:
        current_progress = plan.progress_s
        previous = self._previous_progress
        signals = self.world.signal_states_for_ego()
        for runtime in self.scene.intersections:
            if runtime.config.kind != "signalized":
                continue
            stop_s = runtime.ego_stop_path_s
            if stop_s is None or runtime.config.id in self._red_light_reported:
                continue
            # 控制器的极小过冲不应算作闯红灯；停止线前预留了 0.5m 停车
            # 余量，只有真正越过该余量（到达路口边界）才记为红灯越线。
            crossing_threshold = stop_s + 0.5
            if previous < crossing_threshold <= current_progress:
                state = signals.get(runtime.config.id, "red")
                if state == "red":
                    self._red_light_reported.add(runtime.config.id)
                    self._event(
                        "red_light_violation",
                        f"自车在红灯时越过 {runtime.config.id} 停止线",
                    )
        for runtime in self.scene.crosswalks:
            if runtime.center_path_s is None or runtime.config.id in self._crosswalk_reported:
                continue
            front_s = current_progress + self.vehicle.front_from_rear
            rear_s = current_progress - self.vehicle.rear_overhang
            overlaps = (
                front_s > runtime.center_path_s - runtime.config.half_length
                and rear_s < runtime.center_path_s + runtime.config.half_length
            )
            if not overlaps:
                continue
            pedestrian_on_road = any(
                actor.classification == "pedestrian"
                and abs(actor.x - runtime.config.x) <= runtime.config.half_length + 1.0
                and self._east_lane_band[0]
                <= float(actor.y)
                <= self._east_lane_band[1]
                for actor in self.world.actors
            )
            if pedestrian_on_road:
                self._crosswalk_reported.add(runtime.config.id)
                self._event(
                    "crosswalk_violation",
                    f"自车在 {runtime.config.id} 行人在车行道内时驶入横道",
                )
        self._previous_progress = current_progress

    def _handle_new_plan(self, plan: UrbanPlanResult) -> None:
        flags = {
            "signal_stop": bool(plan.signal_stop),
            "yield_unsignalized": bool(plan.yield_unsignalized),
            "yield_pedestrian": bool(plan.yield_pedestrian),
        }
        labels = {
            "signal_stop": ("signal_stop_start", "signal_stop_end", "信号灯停车"),
            "yield_unsignalized": (
                "unsignalized_yield_start",
                "unsignalized_yield_end",
                "无信号路口让行",
            ),
            "yield_pedestrian": (
                "pedestrian_yield_start",
                "pedestrian_yield_end",
                "行人让行",
            ),
        }
        for key, value in flags.items():
            previous = self._previous_flags.get(key, False)
            if value and not previous:
                start_event, _, label = labels[key]
                self._event(start_event, f"进入{label}：{plan.reason}")
            elif previous and not value:
                _, end_event, label = labels[key]
                self._event(end_event, f"退出{label}")
            self._previous_flags[key] = value

        if plan.lane_change_active and not self._previous_lane_change:
            self._lane_change_direction = plan.lane_change_direction
            self._event(
                "lane_change_start",
                plan.lane_change_reason or "自车开始变道",
            )
        elif not plan.lane_change_active and self._previous_lane_change:
            self._event("lane_change_end", "自车完成变道")
        self._previous_lane_change = bool(plan.lane_change_active)

        if plan.behavior == "GOAL_REACHED" and not self._goal_reached_logged:
            self._goal_reached_logged = True
            self._event("goal_reached", "规划器判定自车已在目标点停稳")
        if plan.behavior != self._previous_behavior:
            self._previous_behavior = plan.behavior

    # ------------------------------------------------------------------
    # 仿真步进
    # ------------------------------------------------------------------
    def _geometry(self) -> tuple[bool, float, float]:
        ego_corners = ego_rect_corners(self.ego, self.vehicle)
        vehicle_clearances: list[float] = []
        pedestrian_clearances: list[float] = []
        for actor in self.world.actors:
            distance = polygon_distance(ego_corners, object_rect_corners(actor))
            if actor.classification == "pedestrian":
                pedestrian_clearances.append(distance)
            else:
                vehicle_clearances.append(distance)
        min_vehicle = min(vehicle_clearances, default=float("inf"))
        min_pedestrian = min(pedestrian_clearances, default=float("inf"))
        collision = min(min_vehicle, min_pedestrian) <= 0.0
        return collision, float(min_vehicle), float(min_pedestrian)

    def _lateral_accel(self) -> float:
        return (
            self.ego.velocity
            * self.ego.velocity
            * math.tan(self.ego.steering)
            / max(self.vehicle.wheel_base, 1e-6)
        )

    def _lane_at_progress(self, progress_s: float) -> str | None:
        item = self.scene.route.lane_local_s_for_path_s(progress_s)
        return None if item is None else item[0]

    def _timeline_record(
        self, collision: bool, clearance_vehicle: float, clearance_pedestrian: float
    ) -> dict:
        plan = self.latest_plan
        control = self.last_control
        return {
            "t": round(self.time, 4),
            "x": round(self.ego.x, 4),
            "y": round(self.ego.y, 4),
            "yaw": round(self.ego.yaw, 5),
            "velocity": round(self.ego.velocity, 4),
            "acceleration_actual": round(self.ego.acceleration, 4),
            "steering_actual": round(self.ego.steering, 5),
            "acceleration_cmd": round(float(control.acceleration), 4),
            "steering_cmd": round(float(control.steering_angle), 5),
            "target_velocity": round(float(control.target_velocity), 4),
            "s": round(plan.progress_s, 4),
            "behavior": plan.behavior,
            "reason": plan.reason,
            "signal_stop": bool(plan.signal_stop),
            "yield_unsignalized": bool(plan.yield_unsignalized),
            "yield_pedestrian": bool(plan.yield_pedestrian),
            "lane_change_active": bool(plan.lane_change_active),
            "lane_change_direction": plan.lane_change_direction,
            "ego_lane": self.planner.lane_ids[self.planner.current_lane],
            "lane_id": self._lane_at_progress(plan.progress_s),
            "collision": bool(collision),
            "clearance_vehicle": round(clearance_vehicle, 4),
            "clearance_pedestrian": round(clearance_pedestrian, 4),
            "cross_track_error": round(self.planner.cross_track_error, 4),
            "lateral_accel": round(self._lateral_accel(), 4),
        }

    def _frame(
        self, collision: bool, clearance_vehicle: float, clearance_pedestrian: float
    ) -> dict:
        plan = self.latest_plan
        return {
            "t": round(self.time, 4),
            "ego": {
                "x": round(self.ego.x, 4),
                "y": round(self.ego.y, 4),
                "yaw": round(self.ego.yaw, 5),
                "velocity": round(self.ego.velocity, 4),
                "steering": round(self.ego.steering, 5),
                "acceleration": round(self.ego.acceleration, 4),
            },
            "behavior": plan.behavior,
            "reason": plan.reason,
            "progress_s": round(plan.progress_s, 4),
            "lane_change_active": bool(plan.lane_change_active),
            "lane_change_direction": plan.lane_change_direction,
            "ego_lane": self.planner.lane_ids[self.planner.current_lane],
            "target_velocity": round(plan.target_velocity, 4),
            "trajectory": [
                [round(point.x, 4), round(point.y, 4), round(point.velocity, 3)]
                for point in plan.trajectory.points
            ],
            "actors": [
                {
                    "id": actor.id,
                    "classification": actor.classification,
                    "x": round(actor.x, 4),
                    "y": round(actor.y, 4),
                    "yaw": round(actor.yaw, 5),
                    "vx": round(actor.vx, 3),
                    "vy": round(actor.vy, 3),
                    "length": actor.length,
                    "width": actor.width,
                }
                for actor in self.world.actors
            ],
            "signals": self.world.signal_states(),
            "collision": bool(collision),
            "clearance_vehicle": round(clearance_vehicle, 3),
            "clearance_pedestrian": round(clearance_pedestrian, 3),
        }

    def _log_sample(
        self,
        collision: bool | None = None,
        clearance_vehicle: float | None = None,
        clearance_pedestrian: float | None = None,
        force: bool = False,
    ) -> None:
        if self._last_logged_t is not None and abs(self._last_logged_t - self.time) < 1e-9:
            return
        if not force and self._log_accumulator < self.scenario.simulation.log_period - 1e-9:
            return
        if collision is None or clearance_vehicle is None or clearance_pedestrian is None:
            collision, clearance_vehicle, clearance_pedestrian = self._geometry()
        self.timeline.append(
            self._timeline_record(collision, clearance_vehicle, clearance_pedestrian)
        )
        self.frames.append(self._frame(collision, clearance_vehicle, clearance_pedestrian))
        self._last_logged_t = self.time
        self._log_accumulator = 0.0

    def _build_meta(self) -> dict:
        scene = self.scene
        route = scene.route
        return {
            "scenario": asdict(self.scenario),
            "vehicle": asdict(self.vehicle),
            "route_lane_ids": list(route.lane_ids),
            "route_lane_spans": [
                {"lane_id": lane_id, "s_start": round(s0, 3), "s_end": round(s1, 3)}
                for lane_id, s0, s1 in route.lane_spans
            ],
            "blocked_lanes": list(scene.blocked_lanes),
            "route_length_m": round(float(route.path.s[-1] - route.path.s[0]), 3),
            "route_cost": round(float(route.cost), 3),
            "astar_expansions": int(route.expansions),
            "global_path": [
                [round(float(x), 4), round(float(y), 4)]
                for x, y in zip(route.path.x, route.path.y)
            ],
            "start_pose": [float(route.path.x[0]), float(route.path.y[0]), float(route.path.yaw[0])],
            "goal_pose": [float(route.path.x[-1]), float(route.path.y[-1])],
            "network_lanes": {
                lane_id: {
                    "points": [[round(float(x), 4), round(float(y), 4)] for x, y in lane.points],
                    "width": lane.width,
                    "speed_limit": lane.speed_limit,
                    "successors": list(lane.successors),
                }
                for lane_id, lane in scene.network.lanes.items()
            },
        }

    def step(self) -> None:
        sim = self.scenario.simulation
        dt = sim.dt
        self.world.update(dt, self.planner.progress_s, self.ego.x)
        self._drain_world_events()

        self._perception_accumulator += dt
        while self._perception_accumulator + 1e-12 >= sim.perception_period:
            self._perception_accumulator -= sim.perception_period
            self.last_tracks = self.perception.update(
                sim.perception_period,
                self.world.actors,
                self.ego.x,
                self.ego.y,
                self.ego.yaw,
            )

        self._planning_accumulator += dt
        while self._planning_accumulator + 1e-12 >= sim.planning_period:
            self._planning_accumulator -= sim.planning_period
            self.latest_plan = self._plan()
            self._handle_new_plan(self.latest_plan)

        self.last_control = self.controller.compute(
            self.latest_plan.trajectory, self.ego
        )
        self.ego = self.dynamics.step(self.last_control, dt)
        self.time += dt
        self._log_accumulator += dt

        collision, clearance_vehicle, clearance_pedestrian = self._geometry()
        if collision and self.phase == "RUNNING":
            self.phase = "COLLISION"
            self._event("collision", "自车与场景参与者 OBB 发生重叠")

        if self.phase == "RUNNING" and self.latest_plan.behavior == "GOAL_REACHED":
            if self._goal_hold_start is None:
                self._goal_hold_start = self.time
            if self.time - self._goal_hold_start >= sim.goal_hold_time:
                self.phase = "GOAL_REACHED"
                self._event("goal_hold_complete", "在目标点保持停稳，任务完成")
        elif self.phase == "RUNNING":
            self._goal_hold_start = None

        if self.phase == "RUNNING" and self.time >= sim.max_time:
            self.phase = "TIMEOUT"
            self._event("timeout", "超过最大仿真时间仍未完成")

        if self.phase != "RUNNING":
            self._log_sample(
                collision, clearance_vehicle, clearance_pedestrian, force=True
            )
        else:
            self._log_sample(collision, clearance_vehicle, clearance_pedestrian)

    def run(self) -> UrbanSimulationResult:
        self._log_sample(force=True)
        while (
            self.phase == "RUNNING"
            and self.time < self.scenario.simulation.max_time - 1e-9
        ):
            self.step()
        if self._last_logged_t is None or abs(self._last_logged_t - self.time) > 1e-9:
            self._log_sample(force=True)
        from .metrics import compute_metrics

        metrics = compute_metrics(
            self.timeline, self.events, self.phase, self.scene, self.time
        )
        return UrbanSimulationResult(
            phase=self.phase,
            sim_time=float(self.time),
            timeline=self.timeline,
            events=self.events,
            frames=self.frames,
            meta=self._meta,
            metrics=metrics,
        )
