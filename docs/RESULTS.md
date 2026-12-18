# 验证记录与结果

本文记录本工程的实测结果、复现方式、环境限制和警告背景。所有结果都来自
当前仓库中的脚本命令，不需要额外手工步骤。

> 旧 2D 环线的结果、日志和可视化文件已移除；本文中涉及旧环线的章节仅
> 保留为历史记录。当前保留 2D 城市路网与 AWSIM 自建链路的验证记录。

---

## 1. 验证环境

| 项目 | 值 |
|---|---|
| ROS | ROS 2 Humble（`/opt/ros/humble`） |
| Python | 3.10.12 |
| pytest | 6.2.5 |
| numpy / matplotlib / Pillow / PyYAML | 2.2.6 / 3.10.9 / 9.0.1 / 5.4.1 |
| ffmpeg | 4.4.2 |
| 硬件/图形 | 无可用 NVIDIA 驱动；RViz 通过 X11/XWayland 软件路径渲染 |
| AWSIM | AWSIM Labs v1.6.1；本机用 Mesa lavapipe 软件 Vulkan 启动 |
| 采集时间 | 2026-12-18 |

本工程脚本会自行隔离环境：`scripts/env.sh` 清掉外层 Autoware overlay，
只 source `/opt/ros/humble` 与本工作区；`ROS_HOME`、`ROS_LOG_DIR`、
`MPLCONFIGDIR` 都重定向到工程内可写目录。这使本机同时存在的大 Autoware
工作区不会影响复现。

---

## 2. 验证矩阵

| 验证 | 命令 | 结果 |
|---|---|---|
| 离线回归测试 | `bash scripts/run_tests.sh` | **10 passed**（13.7s） |
| 城市路网 headless | `bash scripts/run_urban_network.sh` | **成功**，131.20s，全段双向四车道，A* `east_right`，障碍车变道 2 次 / 自车变道 2 次，障碍车红灯停车 1 次、横道礼让行人 1 次、驶出终点 2 辆，1 次自车超车 / 1 次被超车，无碰撞/红灯/横道违规 |
| 城市路网 RViz 入口 | `bash scripts/run_urban_ros.sh` | 保留单节点 + RViz 入口；本轮用 headless 做数值回归，未重新自动截图 |
| AWSIM 自建链路 | `cd awsim_chain && bash scripts/run_chain_e2e.sh` | **PASS**，571.26m，终点误差约 0.23m，最终速度 0.00m/s，`VISUAL_BRIDGE_CHECK: PASS`、`PERCEPTION_CHECK: PASS`（两名横道行人均被感知并触发让行） |
| AWSIM 富场景（换道/三信号/车辆/行人/多 lanelet 交通/后半程超车/目标级感知/3D 严格同步） | `cd awsim_chain && bash scripts/run_chain_e2e.sh` | **PASS**，`STOP_SIGNAL`、`YIELD_PEDESTRIAN` 均触发，8 个 actor 完成 spawn/remove，仿真约 123s / 墙钟 200.96s，0 个官方节点 |

---

## 3. Headless 闭环

命令：

```bash
bash scripts/run_headless.sh
```

关键输出：

```text
phase                  : GOAL_REACHED
success                : True
simulation time        : 68.92 s
goal position error    : 0.026 m
max speed              : 8.49 m/s
collision              : False
crosswalk violation    : False
min static clearance   : 1.696 m
min pedestrian clear.  : 2.484 m
stopped for pedestrian : 4.80 s
lane changes           : 2
max |lat accel|        : 1.89 m/s^2
max cross-track error  : 0.176 m
```

完整指标在 `results/metrics.json`；事件序列在 `results/events.json` 与
`results/timeline.csv`；回放在 `results/replay.json`。

### 3.1 可重复性

- 随机种子 `seed=42`；
- 固定步长 0.02s；
- 两次独立运行的最后一条时间线记录、事件列表和完成时间完全一致，
  对应测试 `test_closed_loop_is_deterministic`；
- 所有数值验收以 headless 为准。

### 3.2 行为序列

```text
DRIVE
  -> LANE_CHANGE_AVOIDANCE  (s=0->1, center 29.7m)
  -> DRIVE
  -> LANE_CHANGE_AVOIDANCE  (s=1->0, center 89.1m)
  -> DRIVE
  -> YIELD_PEDESTRIAN       (d=-5.46m, stop line 148.91m)
  -> DRIVE
  -> STOP_GOAL              (6.7m remaining)
  -> GOAL_REACHED           (held 1s)
```

### 3.3 城市路网富场景（新增）

```bash
bash scripts/run_urban_network.sh
```

关键输出（保存于 `results/urban_network/metrics.json`）：

```text
phase                  : GOAL_REACHED
simulation time        : 95.12 s
route                  : ['start', 'bypass', 'shared']
blocked lanes          : ['main']
A* expansions          : 3
signal stopped time    : 5.80 s
unsignalized stop time : 4.30 s
pedestrian stop time   : 4.90 s
min vehicle clearance  : 5.011 m
min pedestrian clear.  : 2.041 m
red-light violation    : False
crosswalk violation    : False
```

这个场景在 headless 中验证：绕过主线故障车、红灯停车、无信号路口停车
让行并等待横向车、两处横道行人让行、两个动态横向车和终点停车。它使用
独立的 `results/urban_network/` 目录，不覆盖旧环线的产物。除 headless +
离线可视化外，实时交互使用新的 `bash scripts/run_urban_ros.sh`
（`sim_urban` 单节点 + RViz），见下方 RViz 验证。

详细的参数、事件时间和指标定义见
[`SCENARIO_AND_METRICS.md`](SCENARIO_AND_METRICS.md)。

---

## 4. pytest 回归

命令：

```bash
bash scripts/run_tests.sh
```

输出保存于 `results/test_results.txt`：

```text
................                                                         [100%]
16 passed in 8.89s
```

覆盖内容：

1. 车辆参数的两份副本逐字节一致，网格文件存在；
2. 道路 `(s,d)` 投影往返误差（含闭环回绕）；
3. A* 换道次数、换道车道、故障车处所处车道、几何间距；
4. 参考路径曲率范围与基础限速；
5. 感知带噪目标 ID 保持、位置有界；
6. 闭环成功与全部安全/完成指标；
7. 事件顺序（两次换道、行人触发、让行、停稳、恢复、目标、保持）；
8. 两次运行确定性；
9. `docs/FILES.md` 对全部源文件的登记完整性。
10. 城市路网在有阻塞/无阻塞时分别选 bypass/main；
11. 城市信号灯红灯停稳和绿灯通行；
12. 无信号路口停车并等待横向车；
13. 两个横道行人触发与让行；
14. 静态/动态车辆存在且动态车辆真实移动；
15. 城市闭环成功与安全指标；
16. 城市闭环确定性。

---

## 5. ROS 2 端到端

命令：

```bash
bash scripts/run_ros_e2e.sh
```

脚本做四件事：

1. 无 RViz 启动 `sim_bringup/sim.launch.py`；
2. 运行 `tools/ros_e2e_check.py`，订阅 `/sim/status` 和 `/planning/status`；
3. 最多等 95s，达到 `GOAL_REACHED` 或 `COLLISION` 退出；
4. 输出 monitor 日志与 launch 原始日志，自动清理子进程。

最终结果（`results/ros_e2e_monitor.log` 末行）：

```json
{"phase": "GOAL_REACHED", "sim_time": 67.9, "lap": 1, "ego_s": 337.055, "ego_speed": 0.105, "goal_reached": true, "collision": false, "pedestrian_triggered": true}
```

监视器观察到的行为序列与 headless 一致：两次换道 → 行人触发 → 让行
（自车在 s≈148.8m 速度 0）→ 恢复 → 终点减速 → `GOAL_REACHED`。
关键日志：

```text
behavior -> LANE_CHANGE_AVOIDANCE: 换道过渡 s=0->1，中心 29.7m
behavior -> LANE_CHANGE_AVOIDANCE: 换道过渡 s=1->0，中心 89.1m
[pedestrian_triggered] 自车 s=125.1m，行人开始过街
behavior -> YIELD_PEDESTRIAN: 行人横道横向位置 d=-5.47m，停止线 s=148.91m
behavior -> GOAL_REACHED: 已在目标点停稳
```

说明：

- ROS world 判定 `GOAL_REACHED` 的条件是进入终点位置/速度容差，不包含
  headless 的 1s 停稳保持，所以 67.90s 比 68.92s 少约 1s；这不是错误。
- 端点事件时间受墙钟/DDS 调度影响，和 headless 的固定步长时间略有差异。

日志：

- `results/ros_e2e.log`：launch 与节点原始输出；
- `results/ros_e2e_monitor.log`：监视器输出、最终 JSON、通过标志。

---

## 6. RViz 可视化验证

命令：

```bash
bash scripts/run_ros.sh
```

实测截图：`results/rviz.png`（1600×900），拍摄于行人让行阶段。

截图可见：

- 固定帧 `map`、俯视视角；深色背景；
- 道路填充、两侧边界线、车道中心线、分道线、斑马线、起终点；
- `Vehicle` 的 `Status: Ok`，说明 URDF 与 Lexus 网格加载成功；
- `Global Status: Ok`，World/Planning/Perception MarkerArray 都接入；
- 自车、红色故障车与道路主体。

采集方式：在显示会话中启动 RViz，使用 X11 工具抓取 RViz 窗口原始像素并
解码为 PNG。该流程只用于验证，不参与工程运行。

**环境警告（非功能错误）：**

- 本测试环境没有可用的 NVIDIA 驱动，RViz 启动时出现 Mesa DRI/GLX
  `Failed to query drm device` / `failed to create dri3 screen` 警告；RViz
  仍能通过软件路径完成渲染，截图正常。
- `/run/user/1000` 在沙箱中只读，Qt/dconf 打印 `dconf-CRITICAL`；用户正常
  桌面环境下不会出现这些只读目录错误。
- `Stereo is NOT SUPPORTED` 是当前软件的立体显示能力提示，不影响 2D/3D
  单眼渲染。

`results/rviz.png` 的来源是最终一轮 RViz 启动；截图前 RViz 菜单显示
`File / Panels / Help`，左侧显示 `Global Status: Ok`、`Vehicle: Ok`。

### 6.1 城市路网 RViz（新增）

命令：

```bash
bash scripts/run_urban_ros.sh
```

它不会启动旧 `sim_*` 四节点，而是启动 `robot_state_publisher` +
`sim_urban` + RViz，加载 `sim_bringup/rviz/urban.rviz`。RViz 中：

- 车辆模型、TF、背景地图、车道表面、横道、停止线、信号灯、A* 路线和
  局部轨迹实时显示；
- 相机目标帧设为 `base_link`，默认跟随自车（Distance 85）；
- 在终端日志中可看到 `route_selected`、`signal_phase_change`、
  `signal_stop_start/end`、`pedestrian_triggered`、
  `pedestrian_yield_start/end`、`goal_reached` 等事件；
- 本次实测仿真时间 95.12s 到达 `GOAL_REACHED`，与 headless 结果一致。

当前 RViz 截图：[`results/urban_rviz.png`](../results/urban_rviz.png)（无空隙四车道、白色车道边线和全段 Grid）。
与旧环线一样，本机 RViz 通过软件 OpenGL 路径运行，有 dconf/Mesa 警告；
窗口内 `Global Status: Ok`、`Vehicle: Status: Ok`，显示正常。

---

## 7. 可视化产物清单

| 产物 | 规格/内容 |
|---|---|
| `results/demo.mp4` | H.264，约 69.1s，10fps，1600×720，包含 HUD 的完整闭环 |
| `results/demo.gif` | 960×432，8fps，轻量预览 |
| `results/urban_network/demo.mp4` | 城市路网动画，约 132s，10fps，1600×900 |
| `results/urban_network/demo.gif` | 城市路网轻量预览 |
| `results/urban_network/overview.png` | 城市路网、A* 路线、信号灯/无信号路口/横道总览 |
| `results/urban_network/keyframes.png` | 双向道路、信号灯、行人横道、无信号让行、障碍车切入/自车变道、快车超车关键帧 |
| `results/urban_network/final_frame.png` | 城市路网目标点最终帧 |
| `results/summary.png` | 速度/进度/行人横向位置/OBB 间距四联图 |
| `results/keyframes.png` | 换道、回右车道、让行、目标四个时刻 |
| `results/final_frame.png` | 最终帧（GOAL_REACHED） |
| `results/rviz.png` | RViz 实测窗口截图 |
| `results/metrics.json` | 全部指标与场景快照 |
| `results/timeline.csv` | 10Hz 时间线数据 |

离线渲染器的设计说明和限制见
[ARCHITECTURE.md 第 7 节](ARCHITECTURE.md#7-可视化设计)。

---

## 8. 一键复现清单

```bash
cd /home/your-user/autoware_core_ws/mini_av_sim
bash scripts/build.sh
bash scripts/run_tests.sh
bash scripts/run_headless.sh
bash scripts/run_urban_network.sh
bash scripts/run_urban_ros.sh    # 城市路网实时 RViz，手动 Ctrl+C
bash scripts/run_ros_e2e.sh
bash scripts/run_ros.sh            # 交互 RViz，手动 Ctrl+C
# AWSIM 自建链路（需要 AWSIM 可执行文件和外层消息/Lanelet2 overlay）：
cd awsim_chain && bash scripts/run_chain_e2e.sh && cd ..
```

预期：

- `run_tests.sh` 末行 `16 passed`；
- `run_headless.sh` 结束 `success: True`，并在 `results/` 生成所有图片和视频；
- `run_urban_network.sh` 结束 `success: True`，并在 `results/urban_network/`
  生成指标、总览、关键帧、动画和最终帧；
- `run_urban_ros.sh` 打开 RViz，窗口内车辆在城市路网中实时运动并按
  `GOAL_REACHED` 停车；
- `run_ros_e2e.sh` 末行 `[ROS E2E] PASS`；
- RViz 窗口 `Global Status: Ok`、`Vehicle: Status: Ok`。

---

## 9. 未覆盖内容

- 真实 GPU 渲染与实时性基准（本机实际渲染取决于驱动/显卡环境）；
- 真实传感器输入、遮挡、误检、点云/相机算法；
- 复杂多车交互/交通流、环岛、更多交叉口、非固定信号和真实交通参与者
  （新增城市路网目前覆盖单主路 + 两条交叉街、脚本化横向车与固定相位信号）；
- Autoware 任务栈与车辆接口的真实硬件在环；
- 多场景批量回归（当前是单一场景）。
- AWSIM 自建链路的相机感知与官方随机交通流；当前使用自研信号相位、
  脚本化车辆/行人和 Unity 视觉桥，不做感知闭环，也不是完整地图级
  无信号路口规则。

这些边界与后续扩展方向见 [ARCHITECTURE.md](ARCHITECTURE.md)。

---

## 10. AWSIM 自建链路（独立工作区）

命令：

```bash
cd /home/your-user/autoware_core_ws/mini_av_sim/awsim_chain
bash unity_bridge/install.sh install   # 首次部署/升级 AWSIM 后需要，可 uninstall 回滚
bash scripts/build.sh
bash scripts/run_chain_e2e.sh
bash scripts/run_chain_camera.sh   # 自研驾驶 + RViz 相机/地图显示（Ctrl+C 退出）
```

这条链路使用原有 `nishishinjuku_autoware_map` 与 AWSIM 默认自车起点，不启动
任何官方 Autoware 节点。它使用独立环境（CycloneDDS、ROS_DOMAIN_ID=42），
因此不会修改主工程 2D 环线的环境或结果。

本次实测（日志在 `awsim_chain/results/`）：

| 项目 | 结果 |
|---|---|
| 路线 | 起点 256 在 12~22m 换道到 255；自研 A*：`255→493→279→282→381→225→228→451→136→3001047→3001077`，完整路径 571.26m，展开 35 个节点 |
| 最终规划状态 | `GOAL_REACHED`，最终进度 571.00m（距目标末端约 0.26m） |
| 终点位置误差（到路径末端） | 0.23m |
| AWSIM 轨迹最大速度 / 最终速度 | 13.11m/s（47.2km/h，巡航目标 50km/h）/ 0.00m/s |
| 场景行为 | 三个自研信号灯触发 `STOP_SIGNAL`；横道触发 `YIELD_PEDESTRIAN`；最终 `GOAL_REACHED` |
| 行人安全停止线 | 两名行人 `stop_offset_s` 从 2.5m 提前到 8.0m（中段行人停止线 s=59.7m） |
| 后半程超车 | `lead_vehicle` 从 lanelet 136 经 3001047 以 4.0m/s 慢行；自车在 s=420~455 借右侧相邻车道，s=530~560 回到原车道 |
| 相邻车道车辆 | 3 辆同向车：280→283→382、226→229→360→108、227→230→361→109，均沿多 lanelet 继续行驶 |
| 多 lanelet 车辆路径 | 横向车 463→245→248 驶离；车辆按中心线切线更新航向，不在单 lanelet 末端消失 |
| actor 视觉刷新 | 独立 `awsim_actor_visual` 进程 100Hz wall timer 输出 marker/桥状态；桥每帧读取，不再跟随 10Hz 规划 tick |
| 3D 严格同步 | `AwsimChainBridge` 按 `relationID` 驱动 1489/1514 各 3 个、1530 为 2 个 3D 灯头；信号状态序列和实际 actor spawn/remove 与自研日志一致 |
| 自研场景参与者 | 配置 8 个；本次 e2e 全部触发并由 Unity 桥 spawn/remove |
| 仿真时长 / 墙钟时长 | 123.40s / 200.83s（`timeScale=0.6`） |
| 验收器输出 | `CHAIN_RESULT: {"success": true, ...}` |
| Bridge 验收输出 | `VISUAL_BRIDGE_CHECK: PASS (signals=[1489, 1514, 1530], transitions=13, heads={1489: [3], 1514: [3], 1530: [2]}, actors=[...])` |

关键证据：

- `awsim_chain/results/chain_monitor.log`；
- `awsim_chain/results/chain.log`；
- `awsim_chain/results/awsim_unity.log`（含 `[AwsimChainBridge]` 3D 灯色与 actor 日志）；
- `awsim_chain/results/awsim_trace.csv`；
- `awsim_chain/results/awsim_chain_trace.png`。

接口细节（尤其是 AWSIM v1.6.1 中 `actuation_cmd` 管油门/制动、
`control_cmd` 管转向的拆分）与限制见
[`awsim_chain/README.md`](../awsim_chain/README.md)。

显示补充：`run_chain_camera.sh` 会复用或启动 Shinjuku AWSIM，启动自研
4 节点，并用 RViz 同时显示 AWSIM 的
`/sensing/camera/traffic_light/image_raw` 相机 Image、Lanelet2 地图、
A* 路线、局部轨迹和自车 Marker。这些都是只读可视化，不接入规划/控制/
感知。地图来自 `awsim_planning` 发布的 `/awsim_chain/map_markers` 和
`/awsim_chain/planning_markers`；相机帧依赖 AWSIM 可用的 GPU 渲染环境。

富场景补充：自研 `awsim_planning` 在起点从 lanelet 256 换道到相邻 255，
然后读取路线 lanelet 的 `AutowareTrafficLight` 停止线，按
`traffic_signals` 配置循环红/黄/绿相位，并在红灯时生成 `STOP_SIGNAL`
停车约束；`actors` 生成自研车辆/行人。规划节点把触发时间表写入
`results/awsim_actor_schedule.json`，独立 `awsim_actor_visual` 进程
以 100Hz wall timer 从同一条自研路径取位姿并写入
`results/awsim_visual_state.json`。AWSIM 内已安装的 `AwsimChainBridge`
读取该文件：按 `TrafficLightLaneletID.relationID` 控制 3D 灯头，并创建/
更新/销毁车辆行人 prefab，因此 RViz 与 AWSIM 3D 的信号颜色、actor
出现时刻和位姿来自同一份状态（3D 使用 prefab 网格，RViz 使用基础形状
marker）。旧的无信号侧路横向车 `unsignalized_cross_car` 已移除；
`YIELD_UNSIGNALIZED` 代码保留但本场景不再触发。两名行人的让行停止线从
2.5m 提前到 8.0m，以增加与横道的视觉安全距离。后半程
`lead_vehicle` 从 lanelet 136 开始进入 3001047 慢行，自车通过
`overtake` 配置在右侧相邻车道（137 / 3001052 / 3001082）超越并回到
原车道；lead actor 同样由视觉桥同步。相邻车道共有 3 辆不同速度的
同向车辆：280→283→382、226→229→360→108、227→230→361→109；
路口横向车也会沿 463→245→248 继续驶离。上述车辆通过
`path_lanelets` 沿多条连续 lanelet 中心线行驶，按当前路段切线更新
航向；它们不参与任何让行/超车约束。背景车辆仍是定速脚本 actor，
不读取信号相位停车或执行跟车/变道决策。
DummyObject 注入保留为显式配置的回退路径。通用 A* 侧向换道边
和动态多路线重规划仍是后续项。
