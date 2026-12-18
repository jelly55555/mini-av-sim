# awsim_chain — 自建 AWSIM 连通链路

这个目录是一个**独立的自建 colcon 工作区**，用来把 AWSIM Labs v1.6.1 接到
自研自动驾驶栈上。它不是官方 demo 的包装：

> 需要官方 Autoware Universe 全栈 + RViz 时，请使用相邻的
> [`awsim_universe_chain/`](../awsim_universe_chain/README.md)；本目录的自研
> 链路仍保留用于轻量调试和对比。

- 不启动 `autoware_launch e2e_simulator.launch.xml`；
- 不启动 Autoware localization / perception / planning / control /
  vehicle interface 节点；
- 不使用官方 `vehicle_model` / `sensor_model` 的运行链路；
- 只把 Autoware 的**消息定义**（`autoware_control_msgs`、
  `autoware_vehicle_msgs`、`tier4_vehicle_msgs`、`tier4_simulation_msgs`、
  `autoware_perception_msgs`）和 Lanelet2 地图格式库当作接口/格式依赖；
- 地图使用已有的 `nishishinjuku_autoware_map`，AWSIM 使用原有的 Shinjuku
  场景和默认自车起点，不另造地图。

主要环节全部在本项目和主工程 `sim_core` 中实现：

```text
Lanelet2 地图
  → lanelet 256 起点 + 自研初始换道到 255
  → 自研 A*（255 → 493 → 279 → 282 → 381 → 225 → 228 → 451 → 136 → 3001047 → 3001077）
  → 自研 ReferencePath / 车道跟随规划 + 自研信号相位/横道让行
  → 自研 pure pursuit 控制器
  → 自建 AWSIM I/O 桥
  → AWSIM（3D 世界、车辆动力学、定位真值、/clock）
       ├─ 自建 I/O 桥：控制指令 / 定位真值闭环
       └─ AwsimChainBridge：3D 信号灯色 + 车辆/行人，与 RViz 同一份状态
```

![自建 AWSIM 链路实测轨迹](results/awsim_chain_trace.png)

> 橙色虚线是 **AWSIM 自己发布的定位真值**，青色是自研规划路径；两者
> 在起点换道、路口弯道和长直道上基本重合。此图由 `tools/plot_chain_run.py` 从一次真实
> AWSIM 运行的 `results/awsim_trace.csv` 生成。

---

## 1. 实测结果（本机，2026-12-18；已安装 AwsimChainBridge）

| 项目 | 结果 |
|---|---|
| 路线 lanelet | `256 → 255 → 493 → 279 → 282 → 381 → 225 → 228 → 451 → 136 → 3001047 → 3001077`（256 先在起点换道到相邻 255；原有 Nishishinjuku 地图） |
| 自研 A* 展开节点 | 35（从 255 开始搜索） |
| 参考路径长度 | 571.26m |
| 初始路径进度 | 自车起点位于 lanelet 256 内，约 13.0m 处 |
| 最终进度 | 571.00m（距末端约 0.26m，在 0.6m 容差内） |
| 终点位置误差（到路径末端） | 0.23m |
| 最大速度 / 最终速度 | 13.11m/s（47.2km/h，巡航目标 50km/h）/ 0.00m/s |
| 最终行为 | `GOAL_REACHED` |
| 仿真时长 / 墙钟时长 | 123.50s / 200.96s（AWSIM `timeScale=0.6`） |
| 场景行为 | 三个自研信号灯均触发 `STOP_SIGNAL`；横道触发 `YIELD_PEDESTRIAN`；最终 `GOAL_REACHED` |
| 后半程超车 | `lead_vehicle` 从 lanelet 136 慢行并继续到 3001047；自车在 s=420~455 借右侧相邻车道，s=530~560 回到原车道后到达终点 |
| 车辆轨迹 | 车辆可沿多条连续 lanelet 中心线行驶；横向车驶离、相邻车道车辆多 lanelet 行驶 |
| 场景参与者 | 配置 8 个 self-dev actor；本次 e2e 全部触发，RViz 与 Unity 均按同一状态 spawn/remove |
| actor 视觉刷新 | 独立 `awsim_actor_visual` 进程 wall timer 100Hz 输出 marker/桥状态；AWSIM 桥每帧读取 |
| 目标级感知 | 脚本 actor 状态经视场/距离/检测概率/噪声/alpha-beta 跟踪后进入规划；`PERCEPTION_CHECK: PASS`，两名横道行人均被感知 |
| 行人让行停止线 | 两名行人 `stop_offset_s` 从 2.5m 提前到 8.0m（以自车中心计，车头前悬另有余量） |
| 3D 场景同步 | `AwsimChainBridge` 把路线信号 1489/1514 各 3 个、1530 的 2 个 3D 灯头切到自研相位；车辆/行人按同一状态 spawn/update/remove |
| 官方 Autoware 节点 | **0 个**（仅自建 4 节点 + AWSIM 本身） |

日志与证据文件：

- `results/chain_monitor.log`：同时检查自研 `/planning/status` 与 AWSIM
  定位真值，末行 `CHAIN_RESULT: {"success": true, ...}`；
- `results/chain.log`：自建 4 节点启动、A* 路线、行为变化；
- `results/awsim_trace.csv`：本次运行的 AWSIM 定位真值轨迹（含行为状态）；
- `results/awsim_unity.log`：AWSIM 自身 Unity 日志（本机无 GPU，软件 Vulkan
  下有大量渲染/相机警告，但 `/clock`、定位和车辆控制正常）；其中
  `[AwsimChainBridge]` 行记录 3D 灯色、车辆/行人 spawn/remove；
- `results/awsim_chain_trace.png`：计划路径与 AWSIM 实际轨迹对照图。
- `results/chain_e2e_console.log`：一键端到端运行的控制台收尾输出。

运行命令：

```bash
# 终端 1：AWSIM（自动检测 GPU，无 NVIDIA 时回退 lavapipe 软件渲染）
bash scripts/start_awsim.sh

# 终端 2：自建 bridge + planning + control
bash scripts/run_chain.sh

# 或者：启动自研节点并在 RViz 中显示相机 + 地图/信号/参与者（相机只显示）
bash scripts/run_chain_camera.sh

# 或者一条命令完成启动、行驶验收、绘图和清理：
bash scripts/run_chain_e2e.sh
```

前置条件：

1. 主工程已经构建：`mini_av_sim/install` 中有 `sim_core`、`sim_msgs`；
2. 外层 Autoware overlay 中有消息定义与 Lanelet2 扩展（路径固定为
   `/home/your-user/autoware_core_ws/install`，见 `scripts/awsim_env.sh`）；
3. AWSIM 可执行文件存在（默认 `/home/your-user/AWSIM/awsim_labs_v1.6.1/awsim_labs.x86_64`，
   可用 `AWSIM_BIN` 覆盖）；
4. 构建本工作区：

```bash
cd /home/your-user/autoware_core_ws/mini_av_sim/awsim_chain
bash scripts/build.sh
```

5. 安装 AWSIM 侧视觉桥（只追加两个 Unity 注册 JSON 并复制 DLL，可回滚）：

```bash
bash unity_bridge/install.sh install
```

本链路使用 **CycloneDDS + ROS_DOMAIN_ID=42**，与官方 demo 常用的 domain 0
隔离；AWSIM 和自建节点都由本目录脚本设置为同一套 DDS 环境。

---

## 2. 为什么不是“官方 demo 直接跑”

官方 AWSIM + Autoware demo 的链路大致是：

```text
AWSIM
  ⇄ Autoware localization / perception / planning / control /
    vehicle interface / raw_vehicle_cmd_converter
```

本目录的链路是：

```text
AWSIM
  ⇄ awsim_bridge（自建 I/O 桥）
  ⇄ awsim_control（自研 pure pursuit）
  ⇄ awsim_planning（自研 Lanelet2 A* + 车道跟随）
  ⇄ awsim_bridge（自建 I/O 桥、自研踏板映射）
```

| 环节 | 官方 demo | 本目录 |
|---|---|---|
| 启动入口 | `autoware_launch e2e_simulator.launch.xml` | `awsim_chain/launch/awsim_chain.launch.py` |
| 地图路线 | Autoware mission planner / Lanelet2 | 自研 `lanelet_route.py` A* |
| 车辆模型/传感器模型 | AWF 官方 launch 配置 | 不使用；只读取车辆几何参数用于控制器，运动由 AWSIM 提供 |
| 定位 | Autoware localization | AWSIM 定位真值 → 自研桥 |
| 感知 | Autoware perception | 未接官方感知；增加自研目标级感知仿真（噪声/漏检/跟踪），仍不接相机/LiDAR |
| 规划 | Autoware planning | 自研 `lane_follow_planner.py` |
| 控制 | Autoware control / vehicle_cmd_gate | 自研 `PurePursuitController` |
| 车辆接口 | `raw_vehicle_cmd_converter` 等 | 自研 `bridge_node.py` 的加速度→踏板映射 |
| RViz | 官方 RViz 配置 | 自研 RViz 相机/地图/信号/车辆行人 marker；3D 场景由 `AwsimChainBridge` 同步 |

本版不接入相机/LiDAR 感知，也没有使用 AWSIM 的检测真值；规划器使用
`sim_core.perception.ObjectPerception` 对自研 actor 世界状态生成的目标级
感知跟踪结果（检测概率、视场/距离、噪声、alpha-beta 跟踪）。行人让行
只允许由感知到的 actor 触发；交通灯相位仍是自研配置，不是视觉识别。
自研红绿灯相位、自研车辆/行人场景和后半程变道超车均已实现；旧的无信号
侧路横向车已按需求移除，`YIELD_UNSIGNALIZED` 代码保留但本场景不再触发。
AWSIM 的 3D 场景通过 `AwsimChainBridge` 镜像同一份自研状态。

---

## 3. 目录结构

```text
awsim_chain/
├── README.md                       # 本文件
├── config/
│   ├── awsim_config.json           # 自建 AWSIM 场景配置（Shinjuku，默认自车起点）
│   └── cyclonedds.xml              # 两端共用的 CycloneDDS 配置
├── scripts/
│   ├── awsim_env.sh                # 运行时环境：ROS/message overlay/主工程/domain 42
│   ├── build.sh                    # 构建本工作区
│   ├── start_awsim.sh              # 启动 AWSIM（自动软件渲染兜底）
│   ├── run_chain.sh                # 只启自建 4 节点
│   ├── run_chain_camera.sh         # 启动自研节点 + RViz 相机/地图显示
│   └── run_chain_e2e.sh            # 启动两端 + 验收 + 绘图 + 清理
├── unity_bridge/
│   ├── src/Bootstrap.cs            # Unity 侧 managed DLL 源码
│   ├── build.sh                    # 用 .NET SDK/Roslyn 重新编译
│   ├── install.sh                  # 安装/卸载到 AWSIM（自动备份）
│   ├── build/AwsimChainBridge.dll  # 已构建 DLL
│   └── README.md                   # 桥协议、安装、验证和边界
├── tools/
│   ├── chain_monitor.py            # 验收器：规划状态 + AWSIM 定位真值 + CSV
│   ├── check_visual_bridge.py      # 自研日志 vs Unity 桥日志严格同步检查
│   ├── check_perception.py         # 目标级感知日志验收
│   └── plot_chain_run.py           # 2D 计划/实际轨迹对照图
├── src/awsim_chain/                # 自建 ROS 2 包（唯一的功能包）
│   ├── config/awsim_chain.yaml     # 地图/路线/规划/控制/AWSIM 接口参数
│   ├── launch/awsim_chain.launch.py
│   ├── rviz/awsim_camera.rviz      # RViz 相机 + 地图/路线/自车配置
│   └── awsim_chain/
│       ├── lanelet_route.py        # Lanelet2 加载 + 自研 A* + ReferencePath
│       ├── lane_follow_planner.py  # 速度包络 + 前视轨迹 + 终点停车
│       ├── visual_bridge.py        # 自研信号/actor 状态 JSON 写入
│       ├── actor_schedule.py       # 规划节点 → 独立可视化节点的触发时间表
│       ├── actor_visual_node.py    # 独立进程 100Hz actor 视觉/桥状态输出
│       ├── map_markers.py          # Lanelet 地图/路线/轨迹/自车 Marker
│       ├── traffic_signals.py      # 自研信号相位 + 停止线 + RViz 灯位
│       ├── perception_markers.py   # 目标级感知框/ID/置信度 Marker
│       ├── scenario_actors.py      # 自研车辆/行人状态 + DummyObject 回退
│       ├── control_node.py         # 自研控制器 → /sim/control
│       ├── bridge_node.py          # AWSIM ⇄ 自研接口
│       ├── config.py               # 链路配置 dataclass/校验
│       └── conversions.py          # 消息转换
└── results/                        # 最近一次运行的日志、CSV、对照图
```

每个文件的**用途、为什么需要、谁消费**记录在
[主工程 `docs/FILES.md`](../docs/FILES.md#15-awsim-自建链路awsim_chain)
中，与主工程文件共用同一份清单和文档检查规则。

---

## 4. AWSIM 接口实测记录

本版针对本机 `AWSIM Labs v1.6.1`，通过实测得到如下接口事实（对以后升级
AWSIM 或替换桥接层很重要）：

| 方向 | 话题 | 类型 | QoS（实测） | 本链路的用法 |
|---|---|---|---|---|
| AWSIM 发布 | `/awsim/ground_truth/localization/kinematic_state` | `nav_msgs/Odometry` | BEST_EFFORT / VOLATILE | 取地图系位姿/速度，转 `/sim/odom` |
| AWSIM 发布 | `/clock` | `rosgraph_msgs/Clock` | — | 自建节点全部 `use_sim_time=true` |
| AWSIM 订阅 | `/control/command/control_cmd` | `autoware_control_msgs/Control` | RELIABLE / TRANSIENT_LOCAL | **转向**（横向指令） |
| AWSIM 订阅 | `/control/command/actuation_cmd` | `tier4_vehicle_msgs/ActuationCommandStamped` | RELIABLE / VOLATILE | **油门/制动**（纵向指令） |
| AWSIM 订阅 | `/control/command/gear_cmd` | `autoware_vehicle_msgs/GearCommand` | RELIABLE / TRANSIENT_LOCAL | 固定发 `DRIVE` |
| AWSIM 订阅 | `/control/command/emergency_cmd` | `tier4_vehicle_msgs/VehicleEmergencyStamped` | RELIABLE / TRANSIENT_LOCAL | 固定发 `emergency=false` |
| AWSIM 订阅 | `/simulation/dummy_perception_publisher/object_info` | `tier4_simulation_msgs/DummyObject` | RELIABLE | **回退路径**：未安装 `AwsimChainBridge` 时可选的近似车辆/行人注入（默认关闭） |
| AWSIM 发布 | `/vehicle/status/steering_status`、`/vehicle/status/velocity_status`、`/vehicle/status/control_mode` | 对应车辆状态消息 | 默认 | 只用于验证；例如转向状态从 0 跟到约 -0.26rad |
| AWSIM 发布（仅显示） | `/sensing/camera/traffic_light/image_raw`、`/sensing/camera/traffic_light/camera_info` | `sensor_msgs/Image` / `CameraInfo` | Image：BEST_EFFORT / VOLATILE | 只供 RViz 显示；不进入感知/规划/控制 |
| AWSIM 发布（未使用） | `/perception/traffic_light_recognition/external/traffic_signals` | `autoware_perception_msgs/TrafficLightGroupArray` | — | 本版本实测为 `[]`；不依赖它，改用自研信号相位，并由 Unity 桥驱动 3D 灯色 |
| AWSIM 发布（未使用） | 其他传感器话题、`/awsim/ground_truth/perception/...` | — | — | 不接 AWSIM 检测真值；目标级感知仿真输入来自自研 actor 状态 |

**一个容易踩的坑**：单独发布 `/control/command/control_cmd` 的纵向指令不能
让车辆运动；只发 `/control/command/actuation_cmd` 能让车辆直行，但其中
`steer_cmd` 不会让 `/vehicle/status/steering_status` 变化。必须同时发：

- `actuation_cmd`：油门/制动；
- `control_cmd`：前轮转角。

本自建桥由同一个节点同时发布两者，不依赖官方 `vehicle_cmd_gate` 或
`raw_vehicle_cmd_converter`。这一行为与官方完整链路中两个话题分别由
Autoware 控制链和车辆接口节点发布的结构一致。

### 自研加速度 → 踏板映射

桥接层当前使用简单标定：

```text
accel_cmd = clip(accel / 1.4, 0, 0.85)     # 当 accel > 0
brake_cmd = clip(-accel / 2.0, 0, 0.85)    # 当 accel < 0
steer_cmd = clip(steering_angle, -0.70, 0.70)
```

外层 `PurePursuitController` 的速度反馈闭环会修正踏板与真实加速度之间的
偏差。如果换 AWSIM 版本/车辆，建议重新做一次油门-加速度标定并调
`awsim.accel_gain/brake_gain`。

---

## 5. 自研规划与控制

### 5.1 地图与 A*

`lanelet_route.py`：

1. 用 Lanelet2 读取 `lanelet2_map.osm`，使用 Autoware lanelet2 扩展注册
   自定义 regulatory elements；
2. 用 MGRS 投影、原点 `[0,0,0]`，与 AWSIM Shinjuku 场景坐标一致；
3. 将 RoutingGraph 仅用于**查询 lanelet 后继关系**；
4. 本模块自己维护 A* 的开表/闭表、代价、启发式、路径回溯；
5. 将 lanelet 中心线拼接、裁到目标进度、0.25m 重采样，经过 4 遍 5 点
   平滑后计算 `yaw`/`kappa`；
6. 生成与主工程相同结构 `ReferencePath`；地图限速按路线累计距离逐
   lanelet 应用（km/h 转 m/s），起点短 40km/h 路段不会把后面的
   50/60km/h 路段全程压到 40。

本场景：起点 `start_lanelet=256`，在 12~22m 处换道到相邻 lanelet 255；
目标 `goal_lanelet=3001077`、`goal_progress=60m`。从 255 出发的自研 A*
展开 35 个节点，完整路径（含起点换道）571.26m。巡航目标 50km/h
（13.9m/s），地图限速按 lanelet 生效；弯道/换道按
`sqrt(1.5/|kappa|)` 降速，规划减速度 1.5m/s²。实测最高速度
13.11m/s（47.2km/h）。

### 5.2 车道跟随

`lane_follow_planner.py` 从主工程环线 `LocalPlanner` 中抽出了本版需要的
部分：进度投影、反向减速传播、终点零速、前视轨迹（30m）；此外支持由
场景层传入的停止线约束。当前行为包括：

- `DRIVE`：沿路线行驶；
- `STOP_SIGNAL`：自研交通灯红灯/可停的黄灯前停车；
- `YIELD_PEDESTRIAN`：目标级感知检测到横道行人时停车让行；
- `STOP_GOAL`：终点前制动；
- `GOAL_REACHED`：进入 0.6m / 0.12m/s 容差。

控制直接复用主工程的 `sim_core.controller.PurePursuitController`（前视
随速度变化、速度前馈+反馈、末端停车保持）。车辆运动由 AWSIM 的 3D
车辆物理提供；主工程的 2D 自行车模型不在这条链路里。

### 5.3 目标级感知仿真

`awsim_chain.yaml` 的 `sensor` 段配置目标级感知参数；`planning_node.py`
在每个规划 tick 中执行：

```text
ActorManager.object_states(sim_time)   # 当前活动脚本 actor 的世界状态
  → sim_core.perception.ObjectPerception.update()
      - 80m 最大距离、360° FOV
      - 0.98 检测概率、位置/朝向/速度噪声
      - 最近邻关联、alpha-beta 跟踪、track_timeout
  → last_tracks
  → perceived_ids
  → ActorManager.stop_constraints(perceived_ids)
  → YIELD_PEDESTRIAN 等让行约束
```

也就是说，行人让行不再是“规划器直接读 actor 真值”，而是只有感知模块
跟踪到的 actor 才允许触发停止线。`YIELD_PEDESTRIAN` 仍由自研行为器执行，
但目前只用于横道行人；车辆 actor 也被感知并显示，但不作为当前场景的
避障约束。

RViz 中新增两个 Marker 命名空间：

- `/awsim_chain/perception_markers`：紫色目标框、目标 ID 和置信度；
- `/awsim_chain/actor_markers`：场景真值 actor，仍由独立视觉节点发布。

边界：

- 分类仍继承 actor 的 `kind`，是 oracle 分类；
- 输入是自研 actor 状态，不是 AWSIM 相机/激光雷达或 `ground_truth/perception`；
- 交通信号仍是地图/自研相位，不是视觉识别；
- 规划只把感知结果用于当前行人让行约束，没有做真实动态障碍物换道；
- 端到端脚本用 [tools/check_perception.py](../awsim_chain/tools/check_perception.py)
  检查初始化日志、两名横道行人被感知以及 `YIELD_PEDESTRIAN` 行为。

---

## 6. RViz 相机与地图显示（相机只显示，不进入感知）

当前 AWSIM 样本自车配置暴露一路相机：

```text
/sensing/camera/traffic_light/image_raw     sensor_msgs/Image，BEST_EFFORT
/sensing/camera/traffic_light/camera_info   sensor_msgs/CameraInfo
```

这只是把 AWSIM 相机图像显示在 RViz 中。自研 planning/control 仍只使用
AWSIM 定位真值和 Lanelet2 地图，**不读取相机图像，也没有目标检测或
交通灯识别**。

一键启动（若检测到 domain 42 已有 `/clock` 就复用现有 AWSIM，否则先启动
AWSIM；随后启动自研 4 节点并打开 RViz（相机 + 地图）：

```bash
cd /home/your-user/autoware_core_ws/mini_av_sim/awsim_chain
bash scripts/run_chain_camera.sh
```

> AWSIM 的 `--config` 自动加载和 `ros2-for-unity` 初始化存在竞态：在 GPU
> 上场景加载较快时，偶尔会先创建 Publisher，导致所有话题报
> `topic name is invalid`、没有 `/clock`，脚本因此不会启动 RViz。
> `start_awsim.sh` 现已用配置 FIFO 将配置读取延迟 3s，避免场景抢在 ROS 2
> 初始化前加载；`run_chain_camera.sh` 还会在检测到该错误时自动重试一次。
> 若两次都失败，可先手动执行 `bash scripts/start_awsim.sh`，确认 `/clock`
> 出现后再运行相机/地图链路。

也可以手动分两个终端：

```bash
# 终端 1
bash scripts/start_awsim.sh
# 终端 2
bash scripts/run_chain.sh camera_view:=true
```

`camera_view:=true` 是可选参数，默认 false；旧的自建链路行为不变。
RViz 配置 `rviz/awsim_camera.rviz` 使用 `BEST_EFFORT / KEEP_LAST / VOLATILE`
订阅图像，与 AWSIM 相机发布者匹配；相机画面不经过任何感知节点。

RViz 主 3D 视图还会显示 Shinjuku Lanelet2 地图和自研规划结果。自研
`awsim_planning` 节点额外发布：

| 话题 | 类型 | 频率 | 内容 |
|---|---|---|---|
| `/awsim_chain/map_markers` | `visualization_msgs/MarkerArray` | 1Hz | 全图 lanelet 边界/中心线，路线 lanelet 高亮 |
| `/awsim_chain/planning_markers` | `visualization_msgs/MarkerArray` | 10Hz | 自研 A* 路线、局部轨迹、自车箭头 |

这些 Marker 只是可视化：地图来自自研链路的 Lanelet2 加载结果，路线来自
自研 A*，自车位置来自 AWSIM 定位经自建桥转出的 `/sim/odom`。地图显示是
**lanelet 矢量地图**，不是官方 pointcloud map，也不会启动官方 map
loader/感知。RViz 的 fixed frame 是 `map`，当前视图跟随 `base_link`。
如果更新代码前已有 RViz 在运行，需要先按 Ctrl+C 结束原来的链路，再重新
执行上面的命令，新的地图/路线 Marker 才会出现。

![RViz 相机 + lanelet 地图/路线/自车预览](results/awsim_map_rviz.png)

验证边界：

- 本机 AWSIM 自车只发布了这一路相机；若换车辆/传感器配置，话题名可能需要
  更新 `awsim_camera.rviz`。
- 相机画面取决于 AWSIM 启动时是否有可正常渲染的 GPU/渲染器；无 GPU 时
  AWSIM 可能出现 URP shader/CameraSensor 错误，`/sensing/camera/...` 即使
  有发布者也不一定有有效图像。地图/路线/自车 Marker 不受相机渲染影响。
- 如果 RViz 一直显示 `No Image`，先在桌面终端确认 AWSIM 相机话题有帧，
  而不是先改自研规划。

---

## 7. 起点换道、自研场景与 AWSIM 3D 严格同步

本轮扩展在自研链路内加入了起点换道、交通信号、动态参与者和后半程变道超车，并由 AWSIM 侧
`AwsimChainBridge` 把这些自研状态严格同步到 3D 场景；
相机仍只用于显示，不接官方 Autoware 感知。

### 起点换道

- 自车起点仍是 AWSIM 默认位置的 lanelet 256；
- 规划器在起点 12~22m 的窗口内，用 `smootherstep` 从 lanelet 256 中心线
  过渡到相邻 lanelet 255 中心线，然后从 255 开始自研 A* 到目标 lanelet 3001077；
- 这段换道是自研 `ReferencePath` 的一部分，轨迹上会同时体现速度/曲率限制。

### 交通信号

- 当前 AWSIM v1.6.1 的 Shinjuku 场景虽然会在 `useTraffic=true` 时发布
  `/perception/traffic_light_recognition/external/traffic_signals`，但实测
  该话题持续为 `[]`，不能作为信号灯状态来源；
- 因此信号灯采用**自研相位**：从路线 lanelet 的 `AutowareTrafficLight`
  读取停止线和灯位，按 `awsim_chain.yaml` 的 `traffic_signals` 周期驱动
  红/黄/绿；
- 规划器在红灯时把停止线作为停止约束；黄灯按制动距离判断能否停在停止线前；
- RViz 中发布 `/awsim_chain/signal_markers`，显示停止线和灯位当前颜色。
- 默认 `visual_bridge.enabled=true` 时，`AwsimChainBridge` 按
  `TrafficLightLaneletID.relationID` 找到路线信号对应的 AWSIM 3D 灯头
  （当前 1489/1514 各 3 个、1530 为 2 个），并用同一相位调用
  `TrafficLight.SetBulbData()` 设置红/黄/绿；不再依赖 V2I。

当前配置把红相位放在启动时刻（`green 8s / yellow 2s / red 20s`,
`phase_offset: 10s`），用来演示红灯停车和路口横向交通。

### 场景参与者

`scenario_actors.py` 生成自研参与者状态。默认由 `visual_bridge` 写入 JSON，
再由 `AwsimChainBridge` 在 AWSIM 3D 场景中创建/更新/移除对应车辆、行人：

- 红灯期间横穿第一个路口并继续沿 463→245→248 驶离的 2 辆自研车辆；
- 红灯期间过街的 1 名行人（横道 lanelet 593）；
- 自车前进到 s≈30m 后触发的 1 名中段横道行人（横道 lanelet 595，交叉于
  s≈67.7m）；
- 前半程相邻车道 280→283→382 上的 1 辆日常车辆（11.0m/s，自车进度
  s=80m 触发）；
- 相邻车道 226→229→360→108 / 227→230→361→109 上同向行驶的 2 辆日常
  车辆（13.0m/s / 10.5m/s），分别在自车进度 s=225m / 230m 触发；
- 后半程从 lanelet 136 开始、经 3001047 慢行的 1 辆前车 `lead_vehicle`
  （4.0m/s，自车进度 s=372m 触发），自车在它后方借右侧相邻车道超越。

旧的无信号侧路横向车 `unsignalized_cross_car` 不再出现在当前场景。

车辆 actor 可配置 `path_lanelets`：当路径跨多条连续 lanelet 时，
`ActorManager` 会拼接 lanelet 中心线并按当前路段切线更新航向，不再用
起点到终点的直线弦；这样车辆能跟随路口弯曲继续行驶，而不是在单条
lanelet 末端消失。`signal_red` 车辆可用 `signal_red_clear_s` 单独指定
穿越冲突区所需时间，驶离路口的剩余路程不再拖长红灯触发等待。

参与者有两种触发方式：

- `signal_red`：在红灯且剩余时间足够（触发延迟 + 通过时间 + 清空余量）时
  触发，保证在绿灯前离开冲突区；
- `ego_progress`：自车规划进度到达阈值时触发。

自研 ActorManager 使用“匀速直行”模型。`AwsimChainBridge` 用同一份姿态直接
驱动 AWSIM 的车辆/行人 prefab（禁用 prefab 自身的移动/物理脚本），并在
actor 结束时立即销毁 3D 对象，不再让 DummyObject 的 30s 自动回收参与
生命周期。旧的 DummyObject 注入保留为 fallback：只有
`visual_bridge.enabled=false` 时才会按 `publish_dummy_objects` 注入。
规划器使用自研脚本中的参与者状态生成 `YIELD_PEDESTRIAN` 或
`YIELD_UNSIGNALIZED` 约束，不读取相机检测结果；当前场景只配置了行人让行，
所以只产生 `YIELD_PEDESTRIAN`。两名行人的 `stop_offset_s` 均设为 8.0m
（原来 2.5m）；停止线按自车中心计算，车头前悬还会额外留出安全距离。
RViz 中发布 `/awsim_chain/actor_markers` 用于观察。

### 后半程变道超车

- `lead_vehicle` 从 lanelet 136 开始、继续进入 3001047，以 4.0m/s 向前
  行驶，由自车进度 s=372m 触发；轨迹从原来的 69m 延长到 117m；
- 自研 `ReferencePath` 的 x/y 在 s=420~455m 平滑移到右侧相邻 lanelet
  （136 的右邻 137 → 3001047 的右邻 3001052 → 3001077 的右邻 3001082）；
- 超越后于 s=530~560m 平滑回到原车道，再继续到目标；A* lanelet 链、
  三个信号灯、目标 lanelet 都不变；
- 这段只修改路径的 x/y/yaw/kappa 与曲率速度包络，编程入口是
  `lanelet_route.py` 的 `_apply_overtake_lane_change`，右侧相邻 lanelet 由
  RoutingGraph 的 `right` 查询；
- 这是当前场景的配置化变道超车（前车、触发进度和变道窗口都在 YAML 中），
  不是通用动态障碍物换道决策。

本次端到端实测（2026-12-18，`run_chain_e2e.sh`，已安装 `AwsimChainBridge`）：

- `STOP_SIGNAL` 和 `YIELD_PEDESTRIAN` 在实际轨迹中触发；自研信号灯共 3 处
  （1489@s=22.8m、1514@s=176.0m、1530@s=368.2m）；中段行人让行停止线从
  s=65.2m 提前到 s=59.7m；
- 路线延长到 571.26m；巡航目标 50km/h，实测最高速度 13.11m/s
  （47.2km/h）；仿真时长 123.50s，墙钟时长 200.96s（AWSIM `timeScale=0.6`）；
- 8 个 actor 的活动时长验证：横向车 463→245→248、相邻车道车辆多 lanelet
  路径和 lead_vehicle 136→3001047 都在目标到达前自然结束并被桥接移除；
- 后半程 `lead_vehicle` 触发并在右侧相邻车道被自车超越，自车随后在
  s=530~560m 回到原车道；`VISUAL_BRIDGE_CHECK` 中 8 个 actor 均完成
  spawn/remove；
- 最终仍为 `GOAL_REACHED`，`chain_monitor` 输出 `success: true`；
- 桥接验收：`VISUAL_BRIDGE_CHECK: PASS`；1489/1514 各映射 3 个、1530 映射
  2 个 3D 灯头，三个路线信号各 13 次状态切换与自研完全一致；8 个实际触发
  actor 的 spawn/remove 与自研日志一致；
- 目标级感知验收：`PERCEPTION_CHECK: PASS`；`signal_crosswalk_ped` 与
  `midblock_crosswalk_ped` 均被跟踪，中段行人让行由感知轨迹触发；
- 官方 Autoware 节点仍为 0 个。

### 与 AWSIM 3D 的严格同步

默认配置下，3D 场景和 RViz 读取的是自研场景的同一份状态，不再是两套近似：

- `awsim_planning` 仍以 10Hz 做规划/触发/让行约束；actor 触发后把
  id/spawn_time 原子写入触发时间表。独立的 `awsim_actor_visual` 进程
  读取该时间表，以 wall timer 100Hz 从同一条自研 lanelet 中心线路径上
  取位姿，发布 RViz marker 并写入 `${AWSIM_CHAIN_VISUAL_STATE}`
  （默认 `results/awsim_visual_state.json`）。因此 10Hz 规划 tick 不再
  限制 actor 的视觉更新率，RViz 与 AWSIM 3D 仍使用同一份状态。
- `AwsimChainBridge` 通过 AWSIM 的 Unity managed DLL 加载：
  - 信号：用 `TrafficLightLaneletID.relationID` 映射到
    `AWSIM.TrafficLight`，调 `SetBulbData()` 设置红/黄/绿灯；当前
    signal 1489/1514 各映射 3 个、1530 映射 2 个 3D 灯头；
  - 车辆/行人：按 state 创建 AWSIM prefab，按最新 state 更新位置/朝向；
    actor 从 state 消失即销毁。z 由 lanelet 中心线高程插值，桥接按 prefab
    可见几何的最低点自动对齐路面，不再使用 RVIZNPCSpawner 的
    `ground + 1.33m` 偏移。prefab 的脚本/刚体/碰撞体会被禁用，避免
    它们在物理世界里自行移动或干扰自车；
  - state 文件超过 5s 未更新时清空自研 actor，并把已控制的路线信号置红。
- 桥接每 10ms 尝试读取状态（尽量每 Unity 帧更新）；信号仅在变化时
  立即设置，并每 0.5s 重新断言一次，避免高频反射设置拖慢车辆更新。
- `run_chain_e2e.sh` 会调用 `tools/check_visual_bridge.py`，核对
  `chain.log` 与 Unity 日志中的信号状态序列，以及 actor 的
  spawn/remove 集合；不一致则端到端验收失败。
- 桥接范围是**自研场景建模的对象**：当前为路线上的三个信号、自研车辆/行人。
  AWSIM 中其它路口的信号不在自研模型里，桥接不会改动它们。
- RViz actor marker 使用稳定 id 和 0.5s lifetime，自研事件结束即消失。
- 3D 车辆/行人使用 AWSIM prefab 网格，RViz 中仍是方块/圆柱 marker；
  两者共享 id、位姿、朝向、出现/消失时刻，但 mesh 外观不是同一种表示。
- 自研信号相位仍不读取 AWSIM V2I（v1.6.1 上实测为 `[]`），规划也不读取
  相机图像；同步方向是自研 → AWSIM。

已知边界：

- 3D 同步是显示/状态同步，不是物理复制；actor 不参与车辆碰撞，自车运动
  仍由自研控制指令驱动 AWSIM 动力学。
- 当前只控制自研路线信号；其它 3D 路口信号保持 AWSIM 场景状态。
- 3D 车辆/行人的外观来自 AWSIM prefab，与 RViz 的基础形状 marker 不同；
  语义、id、位姿、朝向和生命周期来自同一份状态。
- 桥接依赖本机 AWSIM v1.6.1 的 `TrafficLight`、`TrafficLightLaneletID`
  和 prefab 结构；升级 AWSIM 后需要重新安装并跑
  `check_visual_bridge.py` 验证。
- 当前换道包括起点 256→255 和后半程配置化的右侧相邻车道超车；通用 A*
  侧向换道边、实时动态障碍物重规划尚未实现；
- 背景车辆/行人仍为定速脚本 actor（可沿多 lanelet 中心线、按触发进度
  出现，但不读取信号相位停车、不做跟车/变道决策）；多 lanelet 车辆路径
  当前由配置静态指定；
- 无信号让行逻辑仍在 `scenario_actors.py` 中保留，但当前场景已移除
  `unsignalized_cross_car`，因此不再触发 `YIELD_UNSIGNALIZED`；它不是完整的
  地图让行规则解析（没有对向/右方所有交通的通用推导）。

---

## 8. 修改路线 / 换地图

编辑 `src/awsim_chain/config/awsim_chain.yaml`：

```yaml
map:
  lanelet2_map: /path/to/lanelet2_map.osm
  mgrs_origin: [0.0, 0.0, 0.0]
route:
  start_lanelet: 256
  goal_lanelet: 3001077
  goal_progress: 60.0
  initial_lane_change_to: 255       # 可选：起点相邻车道换道
  initial_lane_change_start_s: 12.0
  initial_lane_change_length_s: 10.0
lane_follow:
  cruise_speed: 13.9                # 50km/h 巡航目标；地图限速仍按 lanelet 生效
overtake:
  enabled: true
  lead_actor_id: lead_vehicle
  out_start_s: 420.0                # 后半程右车道变道窗口
  out_end_s: 455.0
  return_start_s: 530.0
  return_end_s: 560.0
visual_bridge:
  enabled: true                     # 默认由 AWSIM 侧 AwsimChainBridge 严格同步 3D
  publish_dummy_objects: false      # 不能和 bridge 同时启用，否则 3D 会重复
```

同时修改 AWSIM 的 `config/awsim_config.json`（场景名、自车起点）和
`scripts/start_awsim.sh` 中的地图/二进制路径（如需换场景）。本版假定：
起点 lanelet 位于 AWSIM 自车起点附近，目标沿后继图可达，投影参数与
AWSIM 场景坐标一致。换图后先执行：

```bash
bash scripts/build.sh   # 只有代码/配置安装需要
# 重新启动 AWSIM 和 chain，再运行：
bash scripts/run_chain_e2e.sh
```

已知限制：

- 当前只调用 RoutingGraph 的后继关系，不自动生成侧向换道边；
- 当前支持自研交通信号、起点换道、后半程配置化右侧超车、脚本车辆和
  横道行人让行；无信号路口车辆让行代码保留但当前场景不启用横向车；
  未接入官方随机交通/感知，`useTraffic=false`；通用侧向换道边、动态
  多路线重规划和地图级让行规则尚未接入；
- 地图 lanelet 中心线在个别路口可能有很紧的转弯，依赖路径平滑和低速
  通过；当前 256→255→493→279→282→381→225→228→451→136→3001047→3001077
  路线实测可通过；
- 终点停车在 0.6m 容差内，本次停稳时距末端约 0.26m；
- 本版有的是目标级感知仿真，不是 AWSIM 相机/LiDAR 感知，也没有使用
  AWSIM 的检测真值；RViz 相机视图仍只显示图像，不参与控制。传感器的
  LiDAR 在本机无 CUDA 的软件渲染环境中不可用，但本链路不需要它；
- 3D 严格同步依赖已安装的 `AwsimChainBridge`；未安装时 `start_awsim.sh`
  会警告，3D 信号和车辆/行人不会跟随 RViz。回退到旧的 DummyObject 模式
  需显式设置 `visual_bridge.enabled=false`、
  `visual_bridge.publish_dummy_objects=true`；
- 本机没有可用 NVIDIA 驱动，`start_awsim.sh` 会自动回退 Mesa lavapipe，
  此时 AWSIM Unity 自身会打印大量相机/渲染错误；这会影响相机图像和
  3D 画面质量，但不影响 `/clock`、车辆运动和定位。相机显示需要在 GPU
  桌面验证；
- 官方 Autoware overlay 仅用于提供消息定义/Lanelet2 库；启动时的
  `autoware_tensorrt_plugins` local_setup 缺失提示来自外层安装，不影响本链路。

下一步如果继续完善，优先级建议：

1. 把当前配置化的后半程超车扩展为通用 A* 侧向换道边、动态障碍物重规划
   和多路线绕行；
2. 增加地图级无信号路口让行规则与更多自研场景参与者；
3. 升级 AWSIM 或更换场景时，重新确认 `relationID` 映射和
   `tools/check_visual_bridge.py`，避免桥接和旧版 Unity 结构失配；
4. 已加入 RViz 相机 + lanelet 地图/路线/自车/信号/参与者 Marker；后续可
   再做更贴近官方风格的地图渲染或更多调试显示；
5. 根据实际车辆重新标定踏板映射，并把终点停车误差收紧到 0.1m 量级。
