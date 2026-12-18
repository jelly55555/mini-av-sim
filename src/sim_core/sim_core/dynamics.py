"""自研二维车辆动力学：后轴参考点的运动学自行车模型。

用途：
  - 根据控制指令推进自车位置、朝向、速度与前轮转角；
  - 供 headless 闭环与 ROS world 节点复用。

模型：
  x_dot = v * cos(yaw)
  y_dot = v * sin(yaw)
  yaw_dot = v * tan(delta) / L
  v_dot = a
  delta_dot 受最大转向速率限制

边界：
  - 没有轮胎侧偏、车身侧倾和悬架；不适用于高速极限操控验证；
  - base_link 在后轴中心，与 Autoware sample vehicle 的坐标约定一致；
  - 加速度指令直接限幅，没有建模传动/制动延迟。这个简化让“控制是否
    正确”与“车辆执行器延迟”解耦，代价是仿真结果偏理想。

为什么复用 Autoware 车辆参数：
  轴距、前/后悬、轮距、最大转向角直接使用 sample vehicle 的参数，车辆
  尺寸同时用于 OBB 碰撞检测、停车线计算与换道裕量。
"""

from __future__ import annotations

import math

from .geometry import wrap_angle
from .scenario import SimulationConfig
from .types import ControlCommand, EgoState, VehicleParams


class KinematicBicycleModel:
    def __init__(self, vehicle: VehicleParams, simulation: SimulationConfig) -> None:
        self.vehicle = vehicle
        self.simulation = simulation
        self.state = EgoState(0.0, 0.0, 0.0, 0.0)

    def reset(self, x: float, y: float, yaw: float, velocity: float = 0.0) -> None:
        self.state = EgoState(
            x=float(x),
            y=float(y),
            yaw=wrap_angle(float(yaw)),
            velocity=max(0.0, float(velocity)),
            steering=0.0,
            acceleration=0.0,
        )

    def step(self, command: ControlCommand, dt: float) -> EgoState:
        if dt <= 0.0:
            return self.state
        target_steer = max(
            -self.vehicle.max_steer_angle,
            min(self.vehicle.max_steer_angle, command.steering_angle),
        )
        steer_step = self.simulation.max_steer_rate * dt
        steering = self.state.steering + max(
            -steer_step, min(steer_step, target_steer - self.state.steering)
        )
        acceleration = max(
            -self.simulation.max_brake,
            min(self.simulation.max_accel, command.acceleration),
        )

        previous_velocity = self.state.velocity
        velocity = previous_velocity + acceleration * dt
        if velocity <= 1e-4:
            velocity = 0.0
        actual_acceleration = (velocity - previous_velocity) / dt

        yaw_rate = velocity * math.tan(steering) / self.vehicle.wheel_base
        yaw_midpoint = self.state.yaw + 0.5 * yaw_rate * dt
        x = self.state.x + velocity * math.cos(yaw_midpoint) * dt
        y = self.state.y + velocity * math.sin(yaw_midpoint) * dt
        yaw = wrap_angle(self.state.yaw + yaw_rate * dt)

        self.state = EgoState(
            x=x,
            y=y,
            yaw=yaw,
            velocity=velocity,
            steering=steering,
            acceleration=actual_acceleration,
        )
        return self.state
