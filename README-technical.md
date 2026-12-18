# mini_av_sim

> 当前工程保留两个自研小 demo：
>
> 1. **2D 城市路网富场景**（`sim_urban`）：车道图 A*、信号灯、无信号路口、
>    横道行人、静态障碍车、全段双向四车道、障碍车变道和自车感知触发变道，
>    行驶车辆遵守红绿灯，支持 headless + RViz；
> 2. **AWSIM 自建连通链路**（`awsim_chain/`）：Lanelet2 路线、自研车道跟随、
>    自研控制、目标级感知、自研信号/actor 与 AWSIM 3D 严格同步。
>
> 旧 2D 环线的代码、入口、配置、测试和结果已移除。另有官方
> Autoware Universe + RViz 链路作为可选入口，详见第 3 节。

**一键运行（在 `mini_av_sim/` 根目录）：**

```bash
bash scripts/build.sh                # 独立 colcon 构建
bash scripts/run_urban_network.sh    # 2D 城市路网 headless + 指标/视频
bash scripts/run_urban_ros.sh        # 2D 城市路网 ROS/RViz 实时观察
bash scripts/run_tests.sh            # pytest 回归（当前 10 项）

# AWSIM 自建链路（主工程 build 完成、AWSIM 可运行后）
(cd awsim_chain && bash scripts/build.sh)
(cd awsim_chain && bash scripts/run_chain_e2e.sh)
(cd awsim_chain && bash scripts/run_chain_camera.sh)

# 可选：官方 Autoware Universe + RViz（需要 GPU 桌面环境）
(cd awsim_universe_chain && bash scripts/run_official_rviz.sh)
```

两套自研 demo 的详细入口分别见：
[2D 城市路网](#1-2d-城市路网富场景sim_urban) 与
[AWSIM 自建链路](#2-awsim-自建链路awsim_chain)。

---

## 1. 2D 城市路网富场景（`sim_urban`）

离线/headless 入口：

```bash
bash scripts/run_urban_network.sh
# 主要产物：results/urban_network/
#   metrics.json events.json timeline.csv replay.json summary.txt
#   overview.png keyframes.png final_frame.png demo.mp4 demo.gif
```

这个场景位于独立子包 `sim_core/urban/`，复用共享的控制器、运动学自行车模型、目标级感知和 `ReferencePath`。
它有两种运行方式：headless + 离线可视化，以及 `sim_urban` 单节点 +
RViz 实时观察。该阶段保持 `sim_core` 自包含，没有调用 Autoware Universe 任务栈。

![城市路网关键帧](results/urban_network/keyframes.png)

场景要素：

1. **全段双向四车道**：`east_right/east_left` 是两条东向车道，
   `west_inner/west_outer` 是两条西向车道，共同覆盖 `x=0~570m`；不再有
   拱形 bypass；车道宽 4m、相邻车道无空隙，原来 0.4m 的空隙已去掉；
2. **静态故障车**：停在 `east_left` 的 `stalled_east_left_car` 被 A* 标记为
   阻塞车道，自车全局路径走清空的 `east_right`；西向最外侧还有两辆停靠车；
3. **交通信号灯**：`x=170m` 的南北/东西向信号灯路口，自车按 EW 相位在
   停止线前等红灯；横向车辆按 NS 相位通过；
4. **无信号路口**：`x=270m` 处自车先完成停车让行，再观察冲突区内的横向
   车辆，清空后才通过；
5. **人行横道**：`x=215m` 与 `x=300m` 两处斑马线，行人由自车接近触发，
   在行人进入车行道前激活让行并在离开后释放；
6. **动态变道交通**：`two_way_fast_car` 从 `east_right` 变到 `east_left`
   并超过自车；`two_way_slow_car` 从 `east_left` 变入 `east_right`；
   两辆对向车沿 `west_inner` 行驶，西向最外侧有两辆静止障碍车；
   道路行驶的车辆到达终点后驶出场景，不会停在终点；
7. **自车感知变道**：自车用目标级感知跟踪道路车辆，检测到慢车进入本车道
   后从 `east_right` 向左变到 `east_left`，通过后再返回 `east_right`；
8. **移动车辆遵守信号灯**：东西向车辆在 EW 红灯/黄灯时停在自己的停止线
   前，绿灯后继续；横道有行人进入车行道时同样停车礼让，通过后再行驶。
   `two_way_fast_car` 本场景在红灯前停了一次、在第一个横道前为行人停了一次；
9. **终点停车**：在 `x=570m` 目标点停稳并保持 1s。

固定步长 headless 实测：

| 项目 | 结果 |
|---|---:|
| 任务成功 | `true`（131.20s） |
| A* 路线 / 展开节点 | `east_right` / 1 |
| 路线长度 | 570.00m |
| 信号灯前停稳时间 | 13.50s |
| 无信号路口停稳时间 | 4.30s |
| 行人让行停稳时间 | 9.70s（两次横道合计） |
| 障碍车变道 / 自车变道 | 2 次 / 2 次 |
| 障碍车红灯停车 | 1 次 |
| 障碍车横道礼让行人 | 1 次 |
| 障碍车到达终点后驶出场景 | 2 辆 |
| 自车超车 / 被超车事件 | 1 次 / 1 次 |
| 最小车辆间距 / 最小行人间距 | 2.100m / 2.062m |
| 碰撞 / 闯红灯 / 横道违规 | 无 / 无 / 无 |
| 终点位置误差 / 终点速度 | 0.012m / 0.0m/s |

完整几何、信号相位、停止线公式和指标口径见
[`docs/SCENARIO_AND_METRICS.md`](docs/SCENARIO_AND_METRICS.md)；实测日志见
[`docs/RESULTS.md`](docs/RESULTS.md)。

![城市路网总览](results/urban_network/overview.png)

- 完整动画：[`demo.mp4`](results/urban_network/demo.mp4)（132s，10fps，1600×900）、
  [`demo.gif`](results/urban_network/demo.gif)
- 场景总览：[`overview.png`](results/urban_network/overview.png)
- 关键帧：[`keyframes.png`](results/urban_network/keyframes.png)
- 数据与指标：[`results/urban_network/`](results/urban_network/)

### RViz 实时观察（新增）

```bash
bash scripts/run_urban_ros.sh
# 只跑节点、不打开 RViz：
bash scripts/run_urban_ros.sh rviz:=false
```

它启动 `robot_state_publisher`、城市路网单节点 `sim_urban` 和 RViz，
加载 [`urban.rviz`](src/sim_bringup/rviz/urban.rviz)。相机目标帧设为
平滑的 `sim_camera`，默认跟随自车；RViz 中可直接看到车辆模型在车道图中行驶、
过信号灯、停让横道行人和无信号路口，观察障碍车变道与自车感知变道，
以及 A* 路线、局部轨迹、信号灯颜色和动态车辆。

实时节点使用与 headless 相同的自研感知/控制器/动力学和城市规划器；

RViz 显示补充：

- 四条车道无空隙；静态故障车本体用红色，并标注 `STALLED`，不再把整条
  `east_left` 染红；
- 车道白色边线改成不透明实心窄带，不再使用容易在透明排序中被路面盖住
  的 `LINE_STRIP`；左右边线在 RViz 中连续可见；
- Grid 改为浅白色并扩大到整条 0~570m 道路；
- 静态道路 Marker 只在启动、信号变化或 1Hz 时刷新，动态 actor Marker
  以 50Hz 发布，避免把大地图反复重建；
- 相机跟随使用低通平滑的 `sim_camera` 参考帧；真实车辆位置仍由
  `base_link` 精确发布；

![城市路网 RViz 实时截图](results/urban_rviz.png)

---

---

## 2. AWSIM 自建链路（`awsim_chain/`）

`awsim_chain/` 是一个独立的工作区，目标是把 AWSIM Labs v1.6.1 接到自研栈，
而不是调用官方 e2e demo：

```text
原有 Nishishinjuku Lanelet2 地图
  └─ 起点 lanelet 256 + 自研初始换道到 255
       └─ 自研 A*（255 → 493 → 279 → 282 → 381 → 225 → 228 → 451 → 136 → 3001047 → 3001077）
            └─ 自研车道跟随 + 自研 pure pursuit
                 ├─ 自建 I/O 桥（自研加速度→踏板映射）→ AWSIM 动力学
                 └─ visual state JSON → AwsimChainBridge
                      └─ AWSIM 3D 信号灯/车辆/行人（与 RViz 同一状态）
```

![AWSIM 自建链路实测轨迹](awsim_chain/results/awsim_chain_trace.png)

实测（使用原有地图和 AWSIM 默认自车起点）：

| 项目 | 结果 |
|---|---:|
| 路线 | `256（换道至 255）→ 493 → 279 → 282 → 381 → 225 → 228 → 451 → 136 → 3001047 → 3001077`，571.26m |
| 自研 A* 展开节点 | 35 |
| 最终进度 / 终点位置误差 | 571.00m / 0.23m |
| 最大速度 / 最终速度 | 13.11m/s（47.2km/h，巡航目标 50km/h）/ 0.00m/s |
| 仿真时长 / 墙钟时长 | 123.50s / 200.96s（含三个信号灯、横道让行和后半程超车） |
| 自研场景行为 | `STOP_SIGNAL` / `YIELD_PEDESTRIAN` 均触发，最终 `GOAL_REACHED` |
| 行人安全停止线 | 两名行人的 `stop_offset_s` 从 2.5m 提前到 8.0m |
| 后半程超车 | `lead_vehicle` 从 lanelet 136 开始慢行并继续到 3001047；自车在 s=420~455 借右邻车道、s=530~560 回原车道后到达终点 |
| 相邻车道车辆 | 3 辆同向车：280→283→382、226→229→360→108、227→230→361→109；沿多 lanelet 继续行驶 |
| 3D 严格同步 | `AwsimChainBridge` 日志核对 PASS：路线信号状态序列 + actor spawn/remove 与自研一致；1489/1514 各 3 个、1530 为 2 个 3D 灯头 |
| 场景参与者 | 连接配置包含 8 个 self-dev actor；本次 e2e 全部触发并在 RViz/Unity 两侧 spawn/remove |
| actor 视觉刷新 | 独立 `awsim_actor_visual` 进程以 wall timer 100Hz 发布 actor marker 与桥状态；AWSIM 桥每帧读取 |
| 目标级感知 | 脚本 actor 状态 → 视场/距离/检测概率/噪声/alpha-beta 跟踪 → 规划让行；范围 80m、FOV 360°、检测率 0.98 |
| 官方 Autoware 任务节点 | 0 个 |

启用 AWSIM 3D 严格同步前（首次部署或升级 AWSIM 后）安装 Unity 侧 bridge：

```bash
cd /home/your-user/autoware_core_ws/mini_av_sim/awsim_chain
bash unity_bridge/install.sh install
```

链路实现要点和实测接口：

- 起点、路线和目标都来自原有地图；配置在
  [`awsim_chain/src/awsim_chain/config/awsim_chain.yaml`](awsim_chain/src/awsim_chain/config/awsim_chain.yaml)；
- AWSIM 定位真值从 `/awsim/ground_truth/localization/kinematic_state`
  进入自建桥，`/clock` 驱动所有节点用仿真时间；
- 实测 AWSIM v1.6.1 的纵向执行来自 `actuation_cmd`（油门/制动），
  转向必须同时通过 `control_cmd` 下发；只发其中一个会出现“只直行”或
  “不走”的假象；
- 自建桥自己发布 `actuation_cmd`、`control_cmd`、`gear_cmd`、
  `emergency_cmd`，不需要官方 `vehicle_cmd_gate` /
  `raw_vehicle_cmd_converter`；
- 本机没有可用 NVIDIA 驱动，AWSIM 通过 Mesa lavapipe 软件 Vulkan 启动；
  因此它的 3D 窗口抓取不到（X11 抓取为空白），验收证据使用 AWSIM 自己
  发布的定位真值轨迹、节点日志和 2D 对照图；正常 GPU 桌面直接看 AWSIM
  3D 窗口即可。
- 已新增 **AWSIM 相机 + Shinjuku Lanelet 地图显示（只显示，不接感知）**：
  `bash scripts/run_chain_camera.sh` 会复用或启动 Shinjuku AWSIM，启动自研
  4 节点，并用 RViz 显示 `/sensing/camera/traffic_light/image_raw` 相机
  Image、lanelet 矢量地图、自研 A* 路线、局部轨迹和自车 Marker。相机/
  地图都不进入规划/控制；相机画面取决于 AWSIM 可用的 GPU 渲染环境，地图
  不依赖相机渲染。详见
  [`awsim_chain/README.md`](awsim_chain/README.md) 第 6 节。
- 已加入 **自研交通信号相位、横向车辆与横道行人**：
  `traffic_signals.enabled` 控制自研红黄绿相位和红灯停车；`actors` 通过
  自研 `ActorManager` 生成车辆/行人；路线从起点 lanelet 256 换道到 255，
  经过三个自研信号灯，横道行人触发 `YIELD_PEDESTRIAN`；旧的无信号侧路
  横向车已按要求移除；
- 规划器现在接入 **目标级感知仿真**：`ObjectPerception` 对脚本 actor 状态
  做检测概率、视场/距离、高斯噪声和 alpha-beta 跟踪，行人让行只允许由
  感知到的 actor 触发；RViz 新话题 `/awsim_chain/perception_markers`
  显示感知目标框、跟踪 ID 和置信度。它仍不是相机/LiDAR 感知，交通灯相位
  与定位仍来自自研配置和 AWSIM 定位真值；
- 后半程新增 **慢速前车 + 变道超车**：`lead_vehicle` 从 lanelet 136 开始
  沿 3001047 以 4m/s 行驶（轨迹延长）；自车路径在 s=420~455
  平滑借右侧相邻车道，超越后在
  s=530~560 回到原车道。lead_vehicle 与自车都在 RViz/Unity 中同步；
- 车辆 actor 支持**沿多条连续 lanelet 的中心线行驶**：相邻车道日常车辆
  延长为 280→283→382、226→229→360→108、227→230→361→109，两个路口
  横向车也继续沿 463→245→248 驶离；它们不影响现有信号、行人、超车
  和路径约束；
- 已安装 **AWSIM 侧 `AwsimChainBridge`**：规划节点以 10Hz 生成 actor
  触发时间表，独立 `awsim_actor_visual` 进程以 100Hz wall timer 发布
  同一份 marker/桥状态；Bridge 尽量每帧读取 JSON，按
  `TrafficLightLaneletID.relationID` 驱动 AWSIM 真实 3D 灯头，并创建/更新/
  销毁车辆/行人 prefab，使 RViz 与 AWSIM 3D 使用同一份状态；actor 的 z
  来自 lanelet 高程并按 prefab 可见几何贴地，不再使用
  RVIZNPCSpawner 的固定 1.33m 根节点抬升。安装脚本在
  [`awsim_chain/unity_bridge/install.sh`](awsim_chain/unity_bridge/install.sh)，
  端到端会跑 `tools/check_visual_bridge.py` 核对信号状态序列和 actor
  集合，并跑 `tools/check_perception.py` 核对目标级感知日志。规划不接
  相机/LiDAR。实测 2026-12-18 端到端通过。详见
  [`awsim_chain/README.md`](awsim_chain/README.md) 第 7 节。

完整实现、接口表、运行步骤和限制见
[`awsim_chain/README.md`](awsim_chain/README.md)；文件用途见
[`docs/FILES.md`](docs/FILES.md) 第 15 节。

---

---

## 3. 官方 Autoware Universe + RViz 链路（可选）

这一节使用**官方 Autoware Universe 全栈**，不是第 9 节的自研
bridge/planning/control：

- 启动入口：官方 `autoware_launch e2e_simulator.launch.xml`；
- 车辆/传感器：`awsim_labs_vehicle` + `awsim_labs_sensor_kit`；
- 地图：继续使用原有的
  `/home/your-user/autoware_map/nishishinjuku_autoware_map`；
- 定位/感知/规划/控制/车辆接口：官方 Universe/Core 节点；
- RViz：官方 launch 的 `rviz:=true`（默认也是 true）自动启动
  `autoware.rviz`；
- DDS：CycloneDDS + `ROS_DOMAIN_ID=0`，AWSIM 和 Autoware 必须一致。

新增的工作区入口：

[`awsim_universe_chain/`](awsim_universe_chain/README.md)

```bash
cd /home/your-user/autoware_core_ws/mini_av_sim/awsim_universe_chain
bash scripts/run_official_rviz.sh
```

脚本会先用本目录的原有地图 AWSIM 配置启动 AWSIM，等 `/clock` 后启动官方
`e2e_simulator`（含 RViz）。官方链路的关键参数是：

```bash
ros2 launch autoware_launch e2e_simulator.launch.xml \
  vehicle_model:=awsim_labs_vehicle \
  sensor_model:=awsim_labs_sensor_kit \
  map_path:=/home/your-user/autoware_map/nishishinjuku_autoware_map \
  launch_vehicle_interface:=true \
  perception:=true \
  enable_all_modules_auto_mode:=true \
  rviz:=true
```

需要 RViz 地图/点云/定位/感知/规划数据显示时，RViz 由官方 launch 自动
启动，不需要额外再起一个 rviz2。RViz 中依次等地图和定位加载完成，用
**2D Goal Pose** 设置 100–200m 外目标，另开终端：

```bash
source /home/your-user/autoware_core_ws/mini_av_sim/awsim_universe_chain/scripts/official_env.sh
bash /home/your-user/autoware_core_ws/tools/engage.sh
```

车辆会在 AWSIM 中行驶，RViz 同时显示路线、轨迹和车辆状态。注意：

- RViz 显示的是 ROS 话题（地图、点云、定位、感知、规划、控制、系统），
  不是 AWSIM 的 Unity 3D 画面；3D 画面仍在 AWSIM 窗口；
- 官方全链路需要 GPU/TensorRT 和感知模型。本 agent 沙箱看不到
  `/dev/nvidia*`，所以只能在带 GPU 的桌面终端验证完整链路；
- 本机官方 runbook
  [`tools/RUNBOOK_rosbag_awsim.md`](/home/your-user/autoware_core_ws/tools/RUNBOOK_rosbag_awsim.md)
  已记录 2026-11-22 的官方无 RViz 全链路实测结果；本节新增入口已通过
  `bash scripts/run_official_rviz.sh --check` 预检。

完整说明（RViz 操作、手动两终端启动、定位/engage 重试、已知坑）见
[`awsim_universe_chain/README.md`](awsim_universe_chain/README.md)；文件用途见
[`docs/FILES.md`](docs/FILES.md) 第 16 节。

---

---

## 4. 已知限制

- 城市路网场景使用自研 lane graph 和固定相位表，不接入官方
  Autoware Universe 任务栈；
- 城市路网场景的信号灯是固定相位表，没有黄灯困境区判断、感应控制或
  多路口协调；横向车辆只实现单车道脚本化运动，没有通用多车交互；
- 城市路网的 A* 只在启动时按静态阻塞求解一次，运行中没有在线重规划；
- 城市路网局部规划使用规则化停止线和脚本化交通，没有通用动态障碍物
  预测/避让；
- 目标级感知的分类采用 oracle 分类，不含真实点云/图像、遮挡和误检；
- 车辆是 2D 运动学模型，不含轮胎侧偏、悬架和执行器延迟；
- ROS 使用墙钟定时器，性能验收以 headless 固定步长为准；
- 本工程定位是“自研仿真框架原型 + 可复现可视化”，不是量产自动驾驶软件。
- AWSIM 自建链路已接入自研信号相位、脚本化车辆/行人、后半程超车和
  **目标级感知仿真**，但不接相机/激光雷达，分类仍使用 oracle；actor
  是配置化定速脚本，感知/规划/控制仍复用 AWSIM 定位真值而非自研定位。
- 官方 Autoware Universe + RViz 链路依赖外层 Universe 安装、GPU/TensorRT
  和 AWSIM LiDAR；本 agent 沙箱无法替代带 GPU 的桌面环境做完整验证。

适合作为课程/研究原型、规划控制算法回归底座，以及继续扩展多车道、真实
感知接口或批量场景的起点。

---

## 5. 文档索引

- [awsim_chain/README.md](awsim_chain/README.md)：AWSIM 自建链路完整说明
- [awsim_chain/unity_bridge/README.md](awsim_chain/unity_bridge/README.md)：Unity 侧视觉桥协议与安装
- [docs/FILES.md](docs/FILES.md)：逐文件索引（旧环线条目为历史资料；当前代码以本 README 为准）
- [docs/RESULTS.md](docs/RESULTS.md)：历史与当前验证记录
- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)、[docs/SCENARIO_AND_METRICS.md](docs/SCENARIO_AND_METRICS.md)：历史设计说明，旧环线部分已不作为当前入口
