# 架构与实现说明

本文回答三个问题：

1. 这个工程**自研了哪些任务和框架**，哪些东西只是复用；
2. 离线闭环、ROS 节点、RViz 和评估数据之间如何连接；
3. 关键算法为什么这样设计，边界在哪里。

逐文件的“用途 / 为什么被用到 / 被谁使用”见 [`FILES.md`](FILES.md)。

> 旧 2D 环线的代码已移除；本文中涉及它的章节保留为历史设计说明。
> 当前可运行的是 2D 城市路网（`sim_urban`）和 AWSIM 连通链路
> `awsim_chain/`（自研 Lanelet2 A*、车道跟随、控制器 + 自建 AWSIM I/O 桥，
> 不启动官方 Autoware 节点），见 [`awsim_chain/README.md`](../awsim_chain/README.md)。
> 如需官方 Autoware Universe 全栈 + RViz，见
> [`awsim_universe_chain/README.md`](../awsim_universe_chain/README.md)。
> 新增的 2D 城市路网富场景（`sim_core/urban/`，headless + RViz）见第 10 节和
> 主 [`README.md`](../README.md) 第 2 节。

---

## 1. 工程定位

`mini_av_sim` 是一个轻量、可复现、可扩展的 2D 自动驾驶仿真工程。它没有把
Autoware 的任务栈当作黑盒调用，而是自己实现了：

- 场景与道路模型、参与者世界；
- 车道图 A* 全局路径规划与换道安排；
- 基于感知目标的局部行为/速度规划；
- 纯跟踪 + 前馈/反馈纵向控制；
- 运动学自行车车辆模型；
- 目标级感知接口（筛选、加噪、漏检、alpha-beta 跟踪）；
- 闭环调度、指标评估、离线回放渲染；
- ROS 2 节点、自定义消息和 RViz Marker 可视化。

复用的部分被刻意限制在“资源和运行时”：

| 类别 | 是否使用 | 说明 |
|---|---|---|
| ROS 2 Humble、rclpy、标准消息、TF、RViz | 是 | 作为通信和可视化基础设施 |
| Autoware sample vehicle 外观网格与几何参数 | 是 | 只在车辆外观和尺寸上复用，见 [`AUTOWARE_RESOURCE_USAGE.md`](AUTOWARE_RESOURCE_USAGE.md) |
| Autoware planning / control / perception / localization 算法 | 否 | 本工程要求主要任务与框架自研 |
| Autoware simple planning simulator 动力学 | 否 | 使用自研运动学模型 |
| Lanelet2 地图与任务规划 | 否 | 道路由解析参数自研生成 |
| Autoware 消息定义 | 否 | 自定义 `sim_msgs`，接口更小、更透明 |

> 说明：本机安装中对应的车辆资源包在
> `src/core/autoware_core/description/autoware_sample_vehicle_description`，
> 不在 `src/universe/autoware_universe` 目录下。它属于 Autoware 官方
> sample vehicle 资源，用途与“在 Universe 中使用车辆模型”一致；本工程
> 没有复用 Universe 的任务框架算法。详见
> [`AUTOWARE_RESOURCE_USAGE.md`](AUTOWARE_RESOURCE_USAGE.md)。

---

## 2. 坐标、单位与数据约定

- **地图坐标系**：`map`，2D，`x` 向前、`y` 向左；单位 m/rad。
- **车辆参考点**：后轴中心，即 `base_link`，与 Autoware sample vehicle 约定一致。
- **航向**：`yaw` 逆时针为正，内部使用 `wrap_angle()` 归一化到 `[-pi, pi)`。
- **道路坐标**：`(s, d)`：
  - `s` 为沿道路中心线逆时针累计的弧长；
  - `d` 为相对中心线向左的横向偏移；右车道 `d=-1.8m`，左车道 `d=+1.8m`。
- **车辆几何**：`length=4.89m`、`width=1.896m`、`wheel_base=2.79m`、
  前悬 1.0m、后悬 1.1m、最大前轮转角 0.70rad（来自车辆参数文件）。
- **停车/让行距离基准**：车头最前端，`wheel_base + front_overhang = 3.79m`。
- **时间**：headless 使用固定步长 0.02s；ROS 节点使用 `rclpy` 墙钟定时器，
  没有启用 `/clock` 或 `use_sim_time`。因此 ROS 的一次运行时长会受 CPU、
  DDS 调度轻微影响，数值验收以 headless 为准。

---

## 3. 总体数据流

### 3.1 离线闭环

```mermaid
flowchart LR
  A[scenario.yaml] --> R[StadiumRoad]
  A --> W[WorldModel]
  B[vehicle_info.yaml] --> V[KinematicBicycleModel]
  A --> G[Lane graph A*]
  R --> G
  G --> P[ReferencePath]
  W -->|真值参与者| Q[ObjectPerception]
  Q -->|noisy tracks| L[LocalPlanner]
  P --> L
  L -->|Trajectory + behavior| C[PurePursuitController]
  C -->|ControlCommand| V
  V -->|EgoState| W
  V -->|EgoState| L
  L --> M[Metrics / timeline / frames]
  W --> M
  M --> O[results/*]
  O --> Z[REPLAY renderer]
```

`ClosedLoopSimulator` 是调度器，不包含算法本身；算法都在独立、可单测的模块里。

### 3.2 ROS 闭环

```mermaid
flowchart LR
  Y[场景/车辆 YAML] --> SW[sim_world]
  Y --> SP[sim_perception]
  Y --> SL[sim_planning]
  Y --> SC[sim_control]
  SW -->|/sim/odom, TF| SP
  SW -->|/sim/ground_truth/objects| SP
  SP -->|/perception/objects| SL
  SW -->|/sim/odom| SL
  SL -->|/planning/trajectory| SC
  SW -->|/sim/odom| SC
  SC -->|/sim/control| SW
  RSP[robot_state_publisher] -->|/robot_description, TF| RV[rviz2]
  SW -->|markers, odom, TF| RV
  SL -->|markers| RV
  SP -->|markers| RV
  SW -->|/sim/status| MON[ros_e2e_check]
  SL -->|/planning/status| MON
```

离线与 ROS **共享同一套算法类**，只是调度方式不同：

- headless 用固定步长顺序调用；
- ROS 由 4 个独立节点和墙钟定时器组成，topic 是异步的。

图节点/话题的精确字段见第 6 节和 [FILES.md](FILES.md)。

---

## 4. 场景、道路与世界

### 4.1 道路模型

`StadiumRoad` 由两段直道 + 两段半圆组成：

- 直道长度 `straight_length=70m`，弯道中心线半径 `curve_radius=25m`；
- 每个车道宽 3.6m，共 2 条车道，按右侧通行，lane 0 为最右车道；
- 道路中心线总长：

```text
L = 2 * 70 + 2 * pi * 25 = 297.0796 m
```

- 解析 `base_pose(s)` 给出 `(x, y, yaw, curvature)`；
- `offset_pose(s, d)` 沿左法向偏移 `d`，偏移曲线的切向与中心线相同，
  曲率按 `kappa / (1 - d*kappa)` 缩放；
- `project(x, y)` 对四段解析曲线分别求最近点再比较，避免采样误差；
- 图像和 RViz 中左右半圆的外扩区域也包含在坐标范围内，因此 x 范围约为
  `[-35.6, 105.6]`，而不是只看直道。

### 4.2 场景中的参与者

| 参与者 | 初值/行为 | 是否被感知 |
|---|---|---|
| 自车 | 起点 `s=6.0m, lane0`，初速 0，目标 `s=L+40.0m, lane0` | 定位使用仿真真值；ROS 中为 `/sim/odom` |
| 静态故障车 | `s=58.0m, lane0`，长 4.6m、宽 1.9m，静止 | 是 |
| 过街行人 | 斑马线 `s=155m`，从人行道 `d=-6.5m` 横向走到 `d=+6.5m`，速度 1.0m/s | 是 |

- 故障车位置提前告知全局路径规划器（等价于“已知车道阻塞”），用于安排
  车道级绕行；它仍然作为世界参与者被感知节点检测，以便 RViz 展示与
  假定期末 OBB 间距评估。
- 行人由 **场景脚本** 在自车接近到 `trigger_distance=30m` 时触发；触发后
  以 1.0m/s 横穿。触发条件由 world 端维护，规划器并不知道这个触发器，
  只使用感知得到的行人位置。

---

## 5. 自研算法细节

### 5.1 全局路径：车道图 A*

实现文件：`src/sim_core/sim_core/route_planner.py`。

**车道图**：

- 沿任务路线（起点到目标点，含回绕）在每 14.854m 的边界 `s` 上建立节点；
- 每个节点包含 `(s, lane)`；另外有 start 节点与 goal 节点；
- 前向边：沿当前车道到下一个边界，代价为 `ds * (1 + lane_bias * lane)`；
- 换道边：在同一 `s` 处切到相邻车道，代价 `lane_change_cost=8.0`；
- 换道过渡段必须完全位于 `[start_s, goal_s]` 内；
- 启发式为到目标的剩余弧长，是可采纳且一致的；
- 左车道附加每米 `0.03` 的小代价，使同代价路线“尽量晚换、尽早回”。

**静态阻塞**：

对标记为 `known_to_route_planner` 的障碍，阻塞条件为：

```text
|s_node - (lap * L + s_obstacle)| <= length/2 + route_block_margin
```

本场景中 `route_block_margin=25m`，故障车长 4.6m，因此阻塞
`s ∈ [58 - 27.3, 58 + 27.3]`。任务路线上的三条 lane 0 节点
`s=44.562 / 59.416 / 74.270` 被阻塞。A* 因此：

- 在 `s=29.708`（边界，仍在阻塞区外）从 lane 0 换到 lane 1；
- 在阻塞区之后的 `s=89.124` 换回 lane 0；
- 总代价 348.862，扩展 42 个节点。

**参考路径**：

- 沿路线每 0.25m 采样，得到 1326 个点；
- 车道横向偏移使用五次平滑插值 `smootherstep`，换道过渡长 24m，中心在
  换道边界；
- 用中心差分从采样坐标计算实际路径的 `yaw` 与曲率，自动包含换道产生的
  附加曲率和弯道上的车道偏移曲率；
- 基础速度包络：

```text
v_limit = min(cruise_speed, sqrt(max_lateral_accel / |kappa|))
```

  并在换道窗口内限制到 `lane_change_speed_limit=5.5m/s`。

数值结果（本场景）：

```text
route start s = 6.0m
route goal  s = 337.0796m (= 297.0796 + 40.0)
lane changes = (0->1 @ 29.708m), (1->0 @ 89.124m)
transition windows = [17.708, 41.708], [77.124, 101.124]
```

### 5.2 局部规划与行为状态

实现文件：`src/sim_core/sim_core/local_planner.py`。

**进度跟踪**：

- 自车投影到参考路径；为避免闭环“空间重合但相差一圈”的误匹配，投影搜索
  只在上一次索引附近的一个向前窗口内进行；
- 本场景中的目标点在地图空间上与起点附近重合，但参考路径按 s 单调延伸到
  `L+40m`，因此窗口 + 路径 s 能正确区分第 1 圈与第 2 圈。

**行人让行**：

- 在 `s=155m` 斑马线处求行人的横向坐标（感知坐标，不是真值）；
- 进入让行状态阈值 `|d| <= 5.5m`，解除阈值 `|d| > 5.8m`，带迟滞避免抖动；
- 停止线按车头最前端计算：

```text
stop_s = s_crosswalk - crosswalk_half_length - yield_gap - front_from_rear
       = 155 - 1.5 - 0.8 - 3.79 = 148.91 m
```

- 规划只捕获“停止线前方是否有行人占用横道”，具体到车停在停止线前；
- 若行人暂时未被观测到，保持当前让行泊位，不立即起步；行人到达终点后仍在
  横道附近，因此能被观察到并正常解除，不会形成死锁。

**速度包络**：

1. 复制全局基础限速；
2. 终点置 0；
3. 若正在让行，以停止线索引为界把之后速度全部置 0；
4. 从终点向前按舒适减速度 `plan_decel=1.5m/s²` 做反向传播：

```text
v[i] = min(v[i], sqrt(v[i+1]^2 + 2 * plan_decel * ds))
```

这样曲线、终点和行人停止线共用同一个速度数组，约束不会互相矛盾。

**行为状态优先级**：

1. `YIELD_PEDESTRIAN`：行人占道且未越过停止线；
2. `GOAL_REACHED`：位置误差 ≤ 0.6m 且速度 ≤ 0.12m/s；
3. `STOP_GOAL`：进入终点制动区（剩余距离在制动距离 + 3m 内）；
4. `LANE_CHANGE_AVOIDANCE`：处于任一换道过渡窗口；
5. `DRIVE`：其他情况。

**轨迹**：

- 从当前进度开始，覆盖向前 55m，步行 0.25m 采样；
- 让行时截断到停止线，避免出现“已停在停止线但轨迹仍向前”的误导；
- 每个点包含 `(x, y, yaw, curvature, velocity, acceleration, path_s,
  time_from_start)`；
- `acceleration` 由速度包络的 `v^2` 差分得到，并截断到车辆可实现范围。

### 5.3 控制器

实现文件：`src/sim_core/sim_core/controller.py`。

**横向**：纯跟踪。

```text
Ld = clamp(0.8 * v, 2.5, 10.0)
delta = atan(2 * L * sin(alpha) / max(distance_to_lookahead, 0.5))
```

- 前视点选在当前最近轨迹点前方 `Ld` 处；
- 前视距离随速度增大，低速时更紧、高速时更平顺；
- 转向角受 `max_steer_angle=0.70rad` 限制，动力学模型再施加转向速率限制。

**纵向**：速度前馈 + 比例反馈。

- 取前方 `max(0.3, 0.6*v)` 处的期望速度 `v_ref` 与轨迹前馈加速度 `a_ff`；
- `a_cmd = k_v*(v_ref - v) + feedforward_scale * a_ff`，`k_v=1.0`；
- 当 `v_ref<=0.02` 且 `v<0.5` 时输出 `-1.0m/s²` 的停车保持制动，防止静止漂移；
- 指令限幅到 `[-4.0, +2.0]m/s²`。

**一个实际踩过的坑**：

最初版本在终点前 `1.0m` 处停车卡死。原因是速度前视的最小距离为 1.0m，
而轨迹在终点速度已归零；同时速度前馈 `a_ff<0` 被静态施加，反馈却想让车
继续走，二者抵消。最终做了两处修正：

1. 最小速度前视距离降到 0.3m；
2. 用 `feedforward_scale = clip((remaining_to_end - 1.0)/5.0, 0, 1)` 在
   接近轨迹末端时撤掉运动学前馈，交给反馈收敛到静止。

回归结果终点位置误差 0.026m，且没有再次卡死。这个例子也说明了为什么
控制器和规划器需要一起做闭环数值回归，而不能只看轨迹形状。

### 5.4 车辆动力学

实现文件：`src/sim_core/sim_core/dynamics.py`。

后轴参考点的运动学自行车模型：

```text
x_dot   = v * cos(yaw)
y_dot   = v * sin(yaw)
yaw_dot = v * tan(delta) / wheel_base
v_dot   = a
```

- 前轮转角限幅 ±0.70rad，转向变化率限速 1.5rad/s；
- 加速度限幅 `[-4.0, +2.0]m/s²`；
- 速度不会变负；
- 50Hz 欧拉积分，位置用半步步长的航向中点；
- 没有轮胎侧偏、悬架、驱动/制动延迟；这是为了把规划控制问题和执行器
  建模解耦的主动选择。

几何参数都由车辆 YAML 提供。OBB 碰撞检测使用同一组尺寸，因此视觉、运动学
与安全间距口径一致。

### 5.5 感知接口

实现文件：`src/sim_core/sim_core/perception.py`。

- 范围 80m、全向视场（360°）；
- 每个周期对进入视场的真值加高斯噪声：位置 0.05m、航向 0.03rad、速度
  0.12m/s；
- 以 0.98 的概率产生检测，模拟漏检；
- 最近邻关联门限 2.5m；
- 常速度 `alpha-beta` 跟踪：`alpha=0.65`，`beta=0.06`；
- 目标丢失超过 0.8s 后删除。

**明确边界**：

- 分类是 oracle：直接沿用真值类别；
- 未模拟遮挡、误检、点云聚类、相机识别；
- 这是刻意的：本工程要验证“自研框架 + 路径规划 + 行为 + 控制闭环”，
  而不是训练感知模型。接口被设计为目标级，后续可以用真实感知替换。

### 5.6 评估

实现文件：`src/sim_core/sim_core/metrics.py`。

- 使用 OBB/分离轴计算自车与参与者之间的碰撞与最小间距；
- 碰撞：任一 0.02s 物理步的 OBB 重叠即判定；
- 横道违规：车身为覆盖横道区域时，行人中心仍距车行道边缘不足 0.5m；
- 停车让行时间：行为为 `YIELD_PEDESTRIAN` 且速度 <0.1m/s 的累计时间；
- 成功条件：阶段为 `GOAL_REACHED`、无碰撞、无横道违规、终点位置误差 ≤
  0.6m、终点速度 ≤ 0.12m/s。

完整指标定义和实测结果在
[`SCENARIO_AND_METRICS.md`](SCENARIO_AND_METRICS.md)。

---

## 6. ROS 2 集成

实现包：`src/sim_ros`。节点是薄封装，业务逻辑都在 `sim_core`。

| 节点 | 主要职责 | 定时/触发 | 关键发布 |
|---|---|---|---|
| `sim_world` | 世界、参与者、自车运动学、真值、状态 | 50Hz | `/sim/odom`, `/sim/ground_truth/objects`, `/sim/status`, `/sim/world/markers`, TF |
| `sim_perception` | 视场筛选、噪声、跟踪 | 20Hz | `/perception/objects`, `/perception/markers` |
| `sim_planning` | A* 初始化 + 10Hz 局部规划 | 10Hz | `/planning/trajectory`, `/planning/status`, `/planning/markers`, `/planning/global_path` |
| `sim_control` | 纯跟踪与纵向控制 | 50Hz | `/sim/control` |
| `robot_state_publisher` | 加载车辆 URDF、发布 `/robot_description` | 启动 | `/robot_description`, TF |
| `rviz2` | 订阅 marker、robot description、TF | 可选 | — |

### 话题表

| 话题 | 类型 | 方向 | 频率 | 说明 |
|---|---|---|---|---|
| `/sim/odom` | `nav_msgs/Odometry` | world → 其他节点 | 50Hz | 地图系自车位姿与速度；同时发布 `map→base_link` TF |
| `/sim/ground_truth/objects` | `sim_msgs/ObjectArray` | world → perception | 50Hz | 参与者真值，供感知加噪/漏检 |
| `/perception/objects` | `sim_msgs/ObjectArray` | perception → planning | 20Hz | 跟踪后的目标，分类为 oracle |
| `/planning/trajectory` | `sim_msgs/Trajectory` | planning → control | 10Hz | 前视轨迹 |
| `/planning/status` | `sim_msgs/PlanningStatus` | planning → 监视器 | 10Hz | 行为、原因、进度、停止线状态 |
| `/planning/global_path` | `nav_msgs/Path` | planning → 调试工具 | 1Hz | 完整全局参考路径 |
| `/planning/markers` | `visualization_msgs/MarkerArray` | planning → RViz | 10Hz | 全局路径、局部轨迹、行为文字 |
| `/sim/control` | `sim_msgs/ControlCommand` | control → world | 50Hz | 加速度、前轮转角 |
| `/sim/status` | `sim_msgs/SimulationStatus` | world → 监视器 | 10Hz | 阶段、进度、圈数、目标/碰撞标志 |
| `/sim/world/markers` | `visualization_msgs/MarkerArray` | world → RViz | 10Hz | 道路填充、车道线、斑马线、参与者、起终点 |
| `/perception/markers` | `visualization_msgs/MarkerArray` | perception → RViz | 20Hz | 检测框 |
| `/robot_description` | `std_msgs/String` | robot_state_publisher → RViz | transient local | 车辆 URDF |
| `map→base_link` TF | `tf2_msgs/TFMessage` | world → 所有订阅者 | 50Hz | 车辆位姿 |

### 消息

自定义消息在 `src/sim_msgs/msg/`：

- `Object` / `ObjectArray`：几何中心位姿、尺寸、速度、分类、置信度；
- `TrajectoryPoint` / `Trajectory`：位置、yaw、曲率、速度、加速度、`path_s`；
- `ControlCommand`：加速度、前轮转角、目标速度；
- `PlanningStatus`：行为、文本原因、进度、目标速度、让行/停止线状态；
- `SimulationStatus`：阶段、仿真时间、任务路径 s、速度、圈数、目标/碰撞/行人触发标志。

**为什么自定义**：接口正好服务于这个工程的任务，字段更少；也把“主要框架
自研”的边界看清楚。消息定义本身不含算法。

### 与 headless 的差异

- ROS world 的 `/sim/status` 在两个条件都满足时标记 `GOAL_REACHED`：
  `ego_s >= 目标s - 0.6m` 且速度 ≤ 0.12m/s。它不等同于 headless 的“保持 1s”。
  因此 ROS 端到端监视器看到的 goal 时间约 67.9s，而 headless 指标中的
  `completion_time_s=68.92s` 包含 1s 停稳保持。二者定义不同，不是数值矛盾。
- ROS 使用墙钟，运行时略受调度影响；headless 是固定步长回归基准。
- ROS 的 world 使用道路投影 s 触发行人；headless 使用路径累计 s。首次
  触发都发生在回绕之前，行为一致。

---

## 7. 可视化设计

### 7.1 RViz

`src/sim_bringup/rviz/sim.rviz` 中配置了：

- `RobotModel`：显示复用自 Autoware 的车辆网格；
- 三个 `MarkerArray`：世界、规划、感知；
- 固定帧 `map`，俯视视角，深色背景。

世界 marker 包含道路/人行道三角面片填充、道路边缘、车道中心辅助线、分道线、
斑马线条纹、起终点标记、故障车/行人几何体和标签。规划 marker 包含全局路径、
局部轨迹、轨迹点、行为文字。感知 marker 是半透明检测框。

RobotModel 的 `/robot_description` 订阅使用 `Transient Local` 持久性，确保
RViz 晚于 `robot_state_publisher` 启动时仍能拿到描述。

### 7.2 离线渲染

`tools/render_replay.py` 读取 `results/replay.json`，生成：

- `demo.mp4` / `demo.gif`：全赛道俯视 + 自车、轨迹、目标、HUD；
- `summary.png`：速度、路径进度、行人横向位置、OBB 间距 4 联图；
- `keyframes.png`：换道 / 回右车道 / 让行 / 到达目标四个时刻的快照。

离线渲染不依赖 GPU 或显示会话，它使用同一份 headless 数据，因此可以稳定地
放进文档和 CI。RViz 用于交互观察，两者不是替代关系。

---

## 8. 关键设计决策与原因

1. **静态绕行放在全局路径，行人让行放在局部规划**
   - 故障车是已知静态阻塞，适合用图搜索表达“走哪条车道、在哪里换道”；
   - 行人是动态、需要反应的目标，用停止线+速度包络处理更自然。
   - 这样能把任务级决策和反应式纵向决策分开验证。

2. **全局路径采样后用差分计算曲率**
   - 速度包络需要对换道过渡段的附加曲率敏感；
   - 在生成的坐标上计算 `yaw`/`kappa` 比只看道路解析曲率更一致。

3. **行为状态优先级明确**
   - 当让行和换道窗口同时出现时，让行优先；
   - 终点减速和换道窗口重叠时，终点制动优先于换道标签；
   - 状态机标签用于解释和可视化，不参与控制本身的安全逻辑。

4. **感知为“目标级 + oracle 分类”**
   - 保留噪声、漏检、跟踪与 FOV/距离筛选；
   - 不把工程目标变成大模型训练；后续可替换为真实感知而无须改规划/控制。

5. **headless 与 ROS 双入口**
   - headless 确定性、快、易回归；
   - ROS 验证消息、TSP、RViz 与异步时序；
   - 两者共用算法类，避免“离线能过、在线另一套逻辑”的割裂。

6. **所有文件用途集中登记**
   - 每个源文件顶部有中文 docstring 说明“用途 / 为什么”；
   - [`FILES.md`](FILES.md) 登记逐文件职责和使用方，并用测试检查清单是否漏项。

---

## 9. 适用范围与已知限制

以下条目主要针对原环线主栈；新增城市路网子包的覆盖与边界另见第 10 节。

### 适用

- 自动驾驶任务级路径/行为/控制框架的教学、原型验证和回归测试；
- 单车道/双车道环线或封闭园区道路上的静态障碍绕行、行人让行、终点停车；
- 需要确定性指标和可复现可视化产物的开发流程。

### 不适用 / 未覆盖

- 多车道（当前配置强制 2 条车道）、交叉口、红绿灯、无保护左转、环岛；
- 动态车辆跟驰/超车（静态车辆之外没有移动车辆，局部规划也没有通用的动态
  障碍物避让/预测）；
- 真实传感器、点云、相机、遮挡、误检；
- 高速动力学、轮胎侧偏、悬架与执行器延迟；
- 定位误差、规划失败/恢复、急停诊断、安全冗余；
- 多场景批量管理与随机交通流生成。

### 扩展建议

- 将 `RoadConfig` 扩展为多段/多车道图，或接入 Lanelet2 作为可选地图源；
- 把 `LocalPlanner` 的行为逻辑抽象成纵向策略接口，增加跟驰/停车标志；
- 将 `ObjectPerception` 替换为真实感知适配层，保留输出合同；
- 增加参数化场景批量运行与指标对比脚本；
- 在 CI 中调用 `scripts/run_tests.sh`、`scripts/run_headless.sh` 并归档
  `results/metrics.json`、视频和关键帧。

---

## 10. 城市路网扩展（headless + RViz）

`src/sim_core/sim_core/urban/` 是一个独立子包，入口是
`scenario_urban_network.yaml` 与 `scripts/run_urban_network.sh`。它与原环线
并存，不改变旧场景的规划器/世界/调度器，只复用以下父包组件：

- `ReferencePath` 的路径采样、曲率、速度包络语义；
- `ObjectPerception` 的带噪目标跟踪；
- `PurePursuitController` 与 `KinematicBicycleModel`；
- OBB 间距/碰撞几何和车辆参数。

数据流如下：

```text
scenario_urban_network.yaml
  -> urban.scenario（校验、停止线/触发点）
       -> urban.model.UrbanNetwork / A* -> UrbanRoute + ReferencePath
       -> urban.world（信号相位、横向车、行人）
            -> ObjectState（真值） -> ObjectPerception（带噪跟踪）
            -> EW/NS 信号相位（直接来自场景状态）
                 -> urban.planner.UrbanLocalPlanner (10Hz)
                      -> Trajectory -> PurePursuitController -> dynamics
                           -> urban.simulator（50Hz 闭环 + 指标 + 回放）
                                -> urban.metrics / render_urban_network.py
```

分层职责：

- `model.py`：`Lane` 有向车道图、A* 选路、把多条车道拼成一个
  `ReferencePath`；被静态车阻塞的 lane 在 A* 中整体移除；
- `scenario.py`：解析 YAML、构建车道图与静态车/路口/横道/横向车运行时数据，
  计算自车在 `shared` 车道上的停止线、冲突中心与触发点；
- `world.py`：固定相位信号状态机、横向车启动/停车/通过、横道行人触发；
- `planner.py`：把信号灯、无信号路口和横道行为转成停止线约束，复用旧
  速度包络的从约束点反向传播；无信号路口还维护“停稳计时”和冲突检查；
- `simulator.py`：按 50/20/10/10Hz 复用父包感知/控制器/动力学，并记录
  新场景事件、时间线与帧回放；
- `metrics.py`：目标、碰撞、红灯/横道违规、各类停稳时间和 A* 信息。

重要边界：

- A* 只在起点按当前阻塞求解一次；本扩展没有“运行中检测新阻塞后在线
  重规划”的循环；
- 信号灯状态来自固定相位表，不来自交通灯感知/官方 Universe 模块；
  横道让行和横向车检测经过父包感知，但分类仍是目标级 oracle 分类；
- 横向车辆是预先放置的两辆脚本化车辆，没有跟驰、变道或任意交通流生成；
- 实时模式通过 `sim_ros/urban_node.py` + `sim_bringup/launch/urban.launch.py`
  + `sim_bringup/rviz/urban.rviz` 接入 RViz；它包装同一个
  `UrbanClosedLoopSimulator`，是单节点，不是旧四节点拆分。原来的
  `sim_world/sim_perception/sim_planning/sim_control` 仍只运行旧环线。
