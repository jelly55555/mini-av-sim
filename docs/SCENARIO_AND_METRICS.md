# 场景与指标说明

> 旧 2D 环线场景的代码、配置和结果已移除。本文件第 1–7 节是
> `urban_loop_overtake_and_yield` 的历史设计记录；当前可运行的是第 8 节
> 的城市路网场景 `urban_network_signals_and_yield`。

## 1. 任务定义

场景名：`urban_loop_overtake_and_yield`。

自车从环线主直道出发，完成一次完整绕行后，在出发侧直道前方 40m 处停车。
任务过程中必须：

1. 在 lane 0 行驶时绕过一辆抛锚的静态车辆（换到 lane 1 再换回 lane 0）；
2. 在斑马线前给横穿的行人让行；
3. 回到目标点后停稳。

场景由 `src/sim_core/config/scenario_urban_loop.yaml` 描述。改场景参数不需要
改算法代码。

---

## 2. 场景参数与取值理由

### 2.1 道路

| 参数 | 值 | 说明/理由 |
|---|---|---|
| 直道长度 `straight_length` | 70m | 足够容纳两次换道（各 24m）+ 起终点 + 故障车 |
| 弯道半径 `curve_radius` | 25m | 中低速城市弯，可产生明显曲率限速 |
| 车道宽度 `lane_width` | 3.6m | 标准城市车道宽度 |
| 车道数 `num_lanes` | 2 | 最小可验证换道绕行的配置；当前算法强制 2 车道 |
| 分段数 `num_segments` | 20 | 约 14.85m/段，足够让 A* 在阻塞前安排换道 |
| 路肩/人行道宽度 `shoulder_width` | 3.0m | 仅用于可视化和行人等待区；不参与碰撞判定 |

道路中心线总长：

```text
L = 2 * 70 + 2 * pi * 25 = 297.0796 m
```

车道中心：lane 0 = `d=-1.8m`（右车道），lane 1 = `d=+1.8m`（左车道）。

### 2.2 自车任务

| 参数 | 值 | 说明 |
|---|---|---|
| `start_s`, `start_lane` | 6.0m, 0 | 起始后轴中心 |
| `initial_velocity` | 0.0m/s | 从静止起步 |
| `goal_lap` | 1 | 完成一整圈 |
| `goal_s_in_lap` | 40.0m | 第 2 圈主直道上的目标点 |
| `goal_lane` | 0 | 目标车道 |

目标点绝对路径坐标 `s_goal = 1 * 297.0796 + 40.0 = 337.0796m`。
之所以用“完整一圈后的前方点”，是为了让任务包含完整的弯道、静态绕行与
行人横道，并最终停在直道上。`goal_lap=1, goal_s_in_lap=40` 的目标点在地图
空间上靠近起点（地图里起点和终点标签也在附近），但路径累计 s 完全分开；
局部规划器用“向前搜索窗口”防止把两圈的同坐标点错误匹配。

### 2.3 静态故障车

| 参数 | 值 | 说明 |
|---|---|---|
| lane | 0 | 与自车同车道 |
| s | 58.0m | 在第一个直道上 |
| 尺寸 | 4.6m × 1.9m | 静态车辆 |
| route_block_margin | 25.0m | 换道/回位裕量 |

A* 的阻塞半径 = `车长/2 + margin = 27.3m`，因此阻塞中心约在 `[30.7, 85.3]m`。
任务路线在 `s=29.708` 换到 lane 1、在 `s=89.124` 回到 lane 0，过渡段各 24m：

```text
lane 0->1 transition: [17.708, 41.708] m
lane 1->0 transition: [77.124, 101.124] m
```

### 2.4 行人与横道

| 参数 | 值/公式 | 说明 |
|---|---|---|
| 横道中心 `s` | 155.0m | 位于上直道靠右弯道一侧 |
| 横道半宽 `half_length` | 1.5m | 沿 s 方向 |
| 停车间距 `yield_gap` | 0.8m | 车头到斑马线边缘 |
| 行人横道速度 | 1.0m/s | 横穿 13m，约 13s |
| 横向起终点 | `d=-6.5m -> +6.5m` | 右人行道到左人行道 |
| 触发距离 | 30.0m | 当自车到横道中心距离减到 30m 时开始过街 |
| 让行进入阈值 | `|d|<=5.5m` | 行人进入这一横向范围后开始让行 |
| 让行解除阈值 | `|d|>5.8m` | 带迟滞解除，避免噪声抖动 |
| 停止线（后轴） | `155 - 1.5 - 0.8 - 3.79 = 148.91m` | 以车头为基准，保证车头不压斑马线 |

行人触发在 `s=125.4m` 左右被唤醒；之后行人位置只通过感知接口进入规划器。
让行判断发生在斑马线附近，停止线固定为 148.91m。

---

## 3. 实际执行事件

以下时间来自 `results/events.json`（headless，固定步长）。时间舍入到 0.01s。

| t (s) | 事件 | 说明 |
|---:|---|---|
| 0.04 | `perception_acquired` | 感知首次跟踪到车辆目标 |
| 1.68 | `perception_acquired` | 感知首次跟踪到行人目标（进入 80m 范围） |
| 3.78 | `lane_change_start` | 第一次换道（lane 0→1）过渡段开始，s=17.71m |
| 8.28 | `lane_change_end` | 第一次换道结束，s=41.71m |
| 13.48 | `lane_change_start` | 第二次换道（lane 1→0）开始，s=77.12m |
| 18.18 | `lane_change_end` | 第二次换道结束，s=101.12m |
| 22.30 | `pedestrian_triggered` | 自车 s=125.4m，行人开始过街 |
| 23.28 | `pedestrian_yield_start` | 规划器进入行人让行状态 |
| 29.86 | `ego_stopped_for_pedestrian` | 自车在停止线前停稳等待 |
| 34.68 | `pedestrian_yield_end` | 行人离开行车道，规划器恢复行驶 |
| 35.30 | `pedestrian_finished_crossing` | 行人到达 d=6.50m（人行道） |
| 67.88 | `goal_reached` | 规划器判定已在目标点停稳 |
| 68.92 | `goal_hold_complete` | 保持 1s 后任务完成 |

时间线要点：

- 感知在 t≈1.68s 即看到行人，但此时行人尚未开始过街，不构成让行；
- 从触发（22.30s）到自车停稳（29.86s）约 7.6s，期间车辆正常减速而不是
  急刹；
- 自车让行停稳约 4.8s，直到行人横向位置越过 5.8m；
- 自车进入斑马线区域的时间为 35.70s，晚于行人让行解除（34.68s），没有
  与行人在横道上同时占用。

---

## 4. 指标定义

完整指标保存在 `results/metrics.json`，由 `sim_core.metrics.compute_metrics()`
从时间线、事件、场景、车辆参数与路线计算。

| 指标 | 定义 | 验收/解释 |
|---|---|---|
| `success` | `GOAL_REACHED` 且不碰撞、不违反横道让行、终点位置/速度容差内 | 总验收 |
| `phase` | `GOAL_REACHED` / `COLLISION` / `TIMEOUT` | 仿真终态 |
| `completion_time_s` | 到达 `GOAL_REACHED` 保持后最后一帧时刻 | headless 含 1s 保持 |
| `goal_position_error_m` | 最终后轴位置到目标路径终点的欧氏距离 | 需 ≤ 0.6m |
| `goal_route_s_m` | 目标点路线累计 s | 337.0796m |
| `final_speed_mps` | 最终车速 | 需 ≤ 0.12m/s |
| `collision` | 任一步 OBB 重叠（50Hz 检测） | 必须为 false |
| `min_clearance_static_m` | 自车与故障车 OBB 最小间距 | 越大越安全 |
| `min_clearance_pedestrian_m` | 自车与行人 OBB 最小间距 | 越大越安全 |
| `crosswalk_violation` | 自车与斑马线重叠时，行人中心仍距车行道边缘 <0.5m | 必须为 false |
| `crosswalk_entry_time_s` | 首次车身与斑马线区域重叠的时刻 | 应晚于行人离开 |
| `yield_stopped_time_s` | `YIELD_PEDESTRIAN` 且 v<0.1m/s 的累计时长 | 衡量是否真正让行 |
| `max_speed_mps` | 全程最大速度 | 巡航上限附近 |
| `max_abs_acceleration_cmd_mps2` | |加速度指令| 最大值 | 检查饱和 |
| `max_abs_lateral_accel_mps2` | `|v² tan(δ) / L|` 最大值 | 舒适性 |
| `max_abs_steering_rad` | |前轮转角| 最大值 | 执行器范围 |
| `min_*_clearance_m` | 置信障碍/OBB 最小间距分别报告 | 安全距离证据 |
| `cross_track_error_max_m` | 实际后轴到参考路径的最大横向偏差 | 跟踪质量 |
| `lane_change_count` | 路线中换道事件数 | 本场景应为 2 |
| `behavior_durations_s` | 每个行为状态累计时长 | 解释状态机运行 |
| `lane_changes` | 换道中心 s 与车道 | 可追溯的路径决策 |
| `blocked_lane_graph_nodes` | A* 阻塞节点清单 | 解释全局路径为什么绕行 |

### 成功判定公式

```text
success =
    phase == GOAL_REACHED
    and not collision
    and not crosswalk_violation
    and goal_position_error_m <= goal_position_tolerance (0.6m)
    and final_speed_mps <= goal_speed_tolerance (0.12m/s)
```

`collision` 在每次 50Hz 物理步的 world 闭环中检查；headless 通过最终阶段
与时间线记录，ROS 由 `sim_world` 独立检查并在 `/sim/status` 中发布。

### 关于“横道违规”的判定

只有以下两件事同时发生才记为违规：

1. 自车包围盒沿路径方向与横道区域 `[s_cw - 1.5, s_cw + 1.5]` 有重叠；
2. 行人的横向中心仍在 `|d| <= 3.6 + 0.5 = 4.1m` 内（车行道边缘外 0.5m 余量）。

这比“行人只要在人行道上就完全禁止通过”更贴近通行规则，也能检测真正的
抢行。本次指标 `crosswalk_violation=false`。

---

## 5. 本次实测指标（headless，固定步长）

| 指标 | 结果 |
|---|---|
| success | `true` |
| phase | `GOAL_REACHED` |
| completion_time_s | 68.92s |
| goal_position_error_m | 0.026m |
| final_speed_mps | 0.0 |
| collision | false |
| crosswalk_violation | false |
| crosswalk_entry_time_s | 35.70s |
| min_clearance_static_m | 1.696m |
| min_clearance_pedestrian_m | 2.484m |
| yield_stopped_time_s | 4.80s |
| max_speed_mps | 8.491m/s |
| max_abs_acceleration_cmd_mps2 | 2.0 |
| max_abs_steering_rad | 0.186rad |
| max_abs_lateral_accel_mps2 | 1.887m/s² |
| max_cross_track_error_m | 0.176m |
| mean_cross_track_error_m | 0.072m |
| lane_change_count | 2 |
| route_length_m | 331.08m |
| route_cost（A*） | 348.862 |
| astar_expansions | 42 |

行为时长（由时间线统计）：

| 行为 | 时长 |
|---|---:|
| DRIVE | 43.2s |
| YIELD_PEDESTRIAN | 11.4s（含减速接近, 不等于停稳时长） |
| LANE_CHANGE_AVOIDANCE | 9.2s |
| STOP_GOAL | 4.0s |
| GOAL_REACHED | 1.12s |

说明：

- `yield_stopped_time_s=4.80s` 是真正速度小于 0.1m/s 的让行等待时间；
  `YIELD_PEDESTRIAN` 行为从 23.28s 持续到 34.68s（约 11.4s），其中包含
  减速过程，所以大于 4.80s；
- `STOP_GOAL` 在 4s 内完成，速度曲线平滑，最大指令加速度 2.0m/s²、最大
  侧向加速度 1.887m/s²；
- 目前没有单独统计“最大减速度指令”，可由 `timeline.csv` 的
  `acceleration_cmd` 列直接复核。

---

## 6. 覆盖的验证与敏感点

- 全局路径绕行：`blocked_lane_graph_nodes` 包含三个 lane 0 节点，路线从
  lane 1 绕行；静态故障车间距 1.696m > 车宽之外的可用侧向余量。
- 行人让行：pipeline 从真值经过带噪声的感知再进入规划；让行决策只使用感知。
- 终点停车：终点误差 0.026m，明显小于 0.6m 容差。
- 重复性：固定随机种子、固定步长；同样输入两次运行的指标与事件一致。
- 和 ROS 的差异：ROS 端 `/sim/status` 在速度阈值处即报 `GOAL_REACHED`，
  不含 1s 保持，所以监视器观测到约 67.9s 而不是 68.92s；这是定义差异，
  见 [ARCHITECTURE.md](ARCHITECTURE.md)。

---

## 7. 修改场景时要注意

- 增加故障车长度/增大阻塞裕量时，A* 阻塞范围会变化，可能导致换道位置提前；
  需要确认换道过渡段仍在起点之后，且两次换道间隔大于换道长度（当前实现
  不支持连续变道，若重叠会抛出明确错误）。
- 减少行人触发距离可能造成自车进入让行时距停止线过近，推荐用 headless
  回归检查 `crosswalk_violation=false` 并观察最大减速度。
- 修改车辆前悬会影响停止线公式；修改车宽/车长会影响 OBB 间距和碰撞判定；
- 修改 `planning.path_step` 时需保持足够采样密度（建议 ≤0.5m）；
- 若修改 `sensor` 的漏检率较高，现有 alpha-beta 跟踪器的跟丢与重关联策略
  仍能工作，但让行解除可能延迟，需要重新评估。

---

## 8. 双向四车道城市路网与动态变道（headless + RViz）

场景名：`urban_network_twoway_lane_change`，配置在
`src/sim_core/config/scenario_urban_network.yaml`，实现位于
`src/sim_core/sim_core/urban/`；headless 入口是
`scripts/run_urban_network.sh`，实时 RViz 入口是
`scripts/run_urban_ros.sh`。

### 8.1 全段双向道路与静态故障车

```text
x=0  ────────────────────────────────────────────────────────── x=570
      east_left  (y=+6.0, 东向，自车动态变道目标车道；x=45 有静态故障车)
      east_right (y=+2.0, 东向，A* 基准路径/自车初始车道)
      west_inner (y=-2.0, 西向，对向交通)
      west_outer (y=-6.0, 西向，两辆停靠障碍车)
```

| 参数 | 值 |
|---|---|
| 道路 | `x=0~570m`，全段双向四车道 |
| 东向/西向车道 | 各 2 条 |
| 车道宽/间隔 | 4.0m / 0m（相邻车道无空隙） |
| 东向/西向限速 | 8.0m/s / 12.0m/s |
| 静态故障车 | `stalled_east_left_car`，`east_left`，`s=45m` |
| 西向停靠车 | `parked_west_car_1/2`，`west_outer`，`s=60/150m` |
| 全局路径 | `east_right`，570.00m |
| 静态阻塞车道 | `east_left`、`west_outer` |
| 信号灯/无信号路口 | `x=170m` / `x=270m` |
| 人行横道 | `x=215m` / `x=300m` |

`east_left` 被静态故障车占用，所以 A* 的全局路径走清空的 `east_right`。
不再有拱形 bypass；静态车只是 `east_left` 上的障碍，自车后续可以用
感知变道临时进入 `east_left` 绕过其他动态车辆。

### 8.2 信号灯与无信号路口

信号灯路口仍在 `x=170m`，固定周期 40s（EW green 12s / yellow 3s /
red 22s / yellow 3s）；自车按 EW 相位在停止线前停车。无信号路口仍在
`x=270m`，先停稳满足 `stop_duration`，再检查 `conflict_radius=22m`
内是否有横向车辆。

行驶中的 `road_vehicles` 也遵守 EW 信号：接近红灯/黄灯时减速并在自己的
停止线前停车，绿灯后继续；非绿灯时不越过停止线。横向 `signal` 模式车辆
继续遵守 NS 信号；无信号路口仍是脚本化横穿、自车停车让行。

同时，`road_vehicles` 会在横道有行人进入车行道时停在自己的横道停止线前，
行人通过后继续；本场景 `two_way_fast_car` 在第一个横道前停了一次。

停止线仍由路口/横道 x 和自车前端转换到路径 s；横道与信号灯只约束
纵向进度，不因为自车换道而改变。

### 8.3 人行横道

两处横道都在 `x=215m` 和 `x=300m`，行人从 `y=+10m` 横穿到 `y=-10m`，
覆盖整条双向道路。自车基准车道中心为 `y=+2m`；规划器以相对基准车道
的横向阈值判断行人：

```text
进入让行：abs(pedestrian.y - 2.0) <= 7.5m
退出让行：abs(pedestrian.y - 2.0) > 8.0m
```

进入阈值小于退出阈值，形成迟滞；行人从横道一侧接近时提前触发，直到
行人越过东向车道后才释放。实测两次横道合计停稳 9.70s，没有横道违规。

### 8.4 动态车道变化

#### 障碍车辆变道

`road_vehicles` 中每辆车可以配置：

```yaml
lane_change_to: east_left       # 目标车道
lane_change_start_s: 120.0      # 在本车道累计进度
lane_change_length_s: 36.0      # 变道纵向长度
```

`UrbanWorld` 在车辆自己的进度到达 `lane_change_start_s` 后，用
smootherstep 在两条同向车道中心线之间做横向插值；车辆到达目标车道后
继续行驶，并输出 `road_vehicle_lane_change_start/end` 事件。到达道路终点
后车辆驶出场景并输出 `road_vehicle_exited`，不再停在终点。

本场景：

- `two_way_fast_car`：从 `east_right` 变到 `east_left`，随后超过自车；
- `two_way_slow_car`：从 `east_left` 变入 `east_right`，迫使自车避让。

#### 自车感知变道

`UrbanLocalPlanner` 使用目标级感知的 `last_tracks`，不读取世界真值：

1. 计算本车道前方是否有慢车/静止车；同时检查相邻车道是否有
   `vy` 指向本车道的车辆，识别“正在切入”的障碍车；
2. 如果本车道被占用，检查目标车道前后安全距离内是否有车；
3. 排除信号灯/横道/无信号路口的停止线过近、车辆速度过低、终点过近、
   变道冷却期未结束等情况；
4. 用 33m 的 smootherstep 横向偏移轨迹完成变道，同时保持原纵向速度
   包络和控制逻辑；变道完成后记录新车道；
5. 在目标车道通过障碍车、基准车道清空且冷却距离满足后，向基准车道
   返回。终点到达要求自车回到 `east_right`。

自车变道过程会输出 `lane_change_start/end`，帧数据中记录
`lane_change_active`、`lane_change_direction` 和 `ego_lane`。

关键参数在 `ego` 段：

| 参数 | 值 |
|---|---:|
| `lane_change_lane` | `east_left` |
| `lane_change_length` | 33m |
| `lane_change_lookahead` | 36m |
| `lane_change_clearance_behind` | 8m |
| `lane_change_clearance_ahead` | 32m |
| `lane_change_cooldown` | 28m |

### 8.5 实际事件（headless）

| t (s) | 事件 | 说明 |
|---:|---|---|
| 0.00 | `route_selected` | A* 选择 `east_right`，阻塞 `east_left/west_outer` |
| 4.60 | `road_vehicle_triggered` | 快车从自车后方出发 |
| 15.48 | `signal_stop_start` | 信号灯红灯停车 |
| 21.58 | `road_vehicle_lane_change_start` | 快车 `east_right→east_left` |
| 27.12 | `vehicle_overtakes_ego` | 快车超过自车 |
| 27.80 | `road_vehicle_signal_stop` | 快车在红灯前停车等待 |
| 39.98 | `signal_stop_end` | EW 绿灯释放 |
| 39.98 | `road_vehicle_signal_go` | 快车信号放行，继续行驶 |
| 44.18 | `pedestrian_yield_start` | 第一个横道让行 |
| 48.68 | `road_vehicle_pedestrian_stop` | 快车在第一个横道前礼让行人 |
| 57.08 | `pedestrian_yield_end` | 第一个横道让行结束 |
| 59.04 | `road_vehicle_pedestrian_go` | 行人离开车行道，快车继续 |
| 76.48 | `pedestrian_yield_start` | 第二个横道让行 |
| 89.38 | `pedestrian_yield_end` | 第二个横道让行结束 |
| 100.38 | `road_vehicle_lane_change_start` | 慢车 `east_left→east_right` |
| 102.68 | `lane_change_start` | 自车感知到慢车切入，向左变道 |
| 103.88 | `road_vehicle_exited` | 对向车到达终点后驶出 |
| 105.96 | `road_vehicle_exited` | 快车到达终点后驶出 |
| 106.98 | `lane_change_end` | 自车完成向左变道 |
| 111.70 | `ego_overtakes_vehicle` | 自车超过慢车 |
| 113.78 | `lane_change_start` | 自车返回 `east_right` |
| 118.08 | `lane_change_end` | 自车完成返回 |
| 130.18 | `goal_reached` | 目标点停稳 |
| 131.20 | `goal_hold_complete` | 保持 1s，任务完成 |

### 8.6 指标与实测

| 指标 | 定义 | 结果 |
|---|---|---:|
| `success` | `GOAL_REACHED`、无碰撞、无红灯/横道违规、终点误差在容差内 | `true` |
| `completion_time_s` | 目标点保持后的完成时刻 | 131.20s |
| `route_length_m` | 路线长度 | 570.00m |
| `astar_expansions` | A* 展开车道入口数 | 1 |
| `signal_stopped_time_s` | 信号灯行为中 v<0.1m/s 的累计时长 | 13.50s |
| `unsignalized_stopped_time_s` | 无信号路口行为中 v<0.1m/s 的累计时长 | 4.30s |
| `pedestrian_stopped_time_s` | 行人让行中 v<0.1m/s 的累计时长 | 9.70s |
| `ego_lane_change_count` | 自车变道开始事件数 | 2 |
| `road_vehicle_lane_change_count` | 障碍车变道开始事件数 | 2 |
| `road_vehicle_signal_stop_count` | 障碍车红灯/黄灯停车事件数 | 1 |
| `road_vehicle_pedestrian_stop_count` | 障碍车横道礼让行人停车事件数 | 1 |
| `road_vehicle_exited_count` | 障碍车驶出道路终点事件数 | 2 |
| `ego_overtake_count` / `vehicle_overtake_ego_count` | 自车超车 / 被超车事件数 | 1 / 1 |
| `min_clearance_vehicle_m` | 与所有车辆 OBB 的最小间距 | 2.100m |
| `min_clearance_pedestrian_m` | 与所有行人 OBB 的最小间距 | 2.062m |
| `goal_position_error_m` | 终点位置误差（容差 0.6m） | 0.012m |

行为累计时长：`DRIVE 58.7s`、`STOP_SIGNAL 24.5s`、
`YIELD_PEDESTRIAN 25.8s`、`YIELD_UNSIGNALIZED 17.1s`、
`STOP_GOAL 4.0s`、`GOAL_REACHED 1.1s`。

### 8.7 修改场景时的检查点

- 修改 `lane_change_length`、`lane_change_lookahead` 或安全距离后，必须
  重新检查 `collision=false`、`min_clearance_vehicle_m > 2.0` 和
  `ego_lane_change_count`；变道窗口过短会让自车在终点前无法返回基准车道。
- 修改信号相位/周期后，要同时检查自车和 `road_vehicles` 的停止线行为：
  `road_vehicle_signal_stop_count` 应大于 0，且不能出现道路车辆或自车闯红灯。
- 修改横道触发/行人速度后，要检查 `road_vehicle_pedestrian_stop_count > 0`
  和行人离开后车辆能恢复（`road_vehicle_pedestrian_go`），避免他车永久停住。
- 修改道路长度或道路车辆速度后，普通行驶车辆应在终点前
  `road_vehicle_exited` 并离开 actor 列表，不能停在终点冒充静态障碍。
- 修改车道宽度或 `lane_gap` 时，保持相邻车道无缝（当前 4.0m/0m），并重新
  检查横道/路口/相机视野和最小车辆间距。
- 修改静态故障车所在车道时，要确认 A* 的全局路径和动态变道目标车道仍然
  可行；当前全局路径固定为 `east_right`，`east_left` 为变道目标。
- 修改道路车辆触发进度、变道起点或速度时，要同步确认障碍车切入时间与
  自车感知反应时间匹配，避免触发过晚导致碰撞。
- 修改行人起终点 y 或 `yield_enter_lateral`/`yield_exit_lateral` 时，必须
  确认 `pedestrian_stopped_time_s` 足够且没有 `crosswalk_violation`。
- 静态障碍车、动态车辆和行人触发进度要配合横道/信号灯时刻调整；
  每次修改后运行 `bash scripts/run_urban_network.sh` 和 `run_tests.sh`。
