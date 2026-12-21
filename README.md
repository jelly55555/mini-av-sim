# Mini AV Sim · 无人车自主导航仿真与验证

**三人课程项目 · 路径规划与仿真 · Python / ROS 2 Humble / AWSIM Labs / RViz**

前车突然并入本车道，自车什么时候开始变道，又如何判断可以返回？二维实验用可重复的交通事件检查决策顺序，三维实验则把规划、控制与仿真器接入同一个 ROS 2 闭环。

**我的职责**　我是董子墨（Zimo Dong），主要负责路径规划与场景仿真，参与二维 A* 全局规划、Pure Pursuit 轨迹跟踪、三维联调和实验数据分析。系统设计、环境搭建、两个 Demo 和技术报告由三人协作完成。下文数据为团队课程实验记录。

## 两个实验分别验证什么

| 项目 | Demo 1 · 二维城市路网 | Demo 2 · AWSIM 三维闭环 |
| --- | --- | --- |
| 主要问题 | 车辆是否按交通事件停车、让行和变道 | 地图、信号、交通参与者和控制指令能否同步 |
| 路线 | 570.00 m | 571.26 m |
| 终点位置误差 | 0.012 m | 约 0.23 m |
| 验证记录 | 10 项回归测试通过，仿真时长 131.20 s | 3 组信号、8 个交通参与者通过同步检查 |
| 超车触发方式 | 根据目标级感知动态决策 | 预设路线区间 |

两组实验的环境和触发条件不同，终点误差仅描述各自场景。实验使用目标级信息，三维闭环使用定位真值。结果不能推断真实道路表现、原始传感器感知能力或官方 Autoware 全栈验收情况。

## Demo 1 · 从事件记录复核一次变道

![二维路网中的红灯停车场景](docs/screenshots/demo1-02-red-light-stop.webp)

A* 在车道图中选择全局路线。局部规划根据目标和交通规则生成轨迹，Pure Pursuit 结合运动学自行车模型完成跟踪。测试覆盖红灯停车、无信号路口让行、行人过街和动态变道。

### 慢车并入后，自车做了什么？

以下时间取自[原始事件记录](results/urban_network/summary.txt)，单位为仿真秒。

| 时刻 | 事件 | 复核要点 |
| ---: | --- | --- |
| 100.38 | 慢车开始从左侧并入右侧车道 | 先出现外部交通事件 |
| 102.68 | 自车检测到本车道前方慢车，开始向左变道 | 变道由目标级感知触发 |
| 106.98 | 自车完成向左变道 | 自车已进入左侧车道 |
| 111.70 | 自车超过慢车 | 超车发生在回到右侧之前 |
| 113.78 – 118.08 | 目标车道清空，自车向右返回并完成变道 | 最终回到初始车道 |

[回归测试](tests/test_urban_network.py)中的 `test_urban_ego_lane_change_reacts_to_obstacle_lane_change` 检查慢车与自车的变道顺序、感知触发信息、车道序列和变道次数。确定性测试会再次运行相同场景，比较事件、完成时间、末尾状态和帧数。

本次记录中，车辆最小间距为 2.100 m，行人最小间距为 2.062 m，分别高于测试设定的 2.0 m 和 1.5 m 阈值。仿真到达终点，未记录碰撞、闯红灯或横道违规。

[变道判定流程](docs/diagrams/demo1-lane-change.svg) · [场景与指标](docs/SCENARIO_AND_METRICS.md)

![二维规划、控制与仿真架构](docs/diagrams/demo1-architecture.svg)

## Demo 2 · 将规划与控制接入 AWSIM

![AWSIM 行人过街场景](docs/screenshots/demo2-08-pedestrian-crossing.webp)

- 使用 Lanelet2 地图构建参考路线，规划节点以 10 Hz 更新，控制节点以 50 Hz 输出指令。
- 通过 ROS 2 桥接节点与 AWSIM Labs v1.6.1 同步交通参与者、信号灯和车辆控制。
- 联调重点是检查场景状态与控制响应的一致性。此处的超车按路线区间触发，动态变道请查看二维实验。

![AWSIM 三维闭环数据流](docs/diagrams/demo2-closed-loop.svg)

## 如何复核

先对照[二维运行摘要](results/urban_network/summary.txt)和[对应测试](tests/test_urban_network.py)。安装 Python、PyYAML、pytest、matplotlib 及所需 Python 依赖后，在仓库根目录执行二维测试，无需启动 ROS。

```bash
PYTHONPATH=src/sim_core python3 -m pytest -q tests/test_urban_network.py
```

### 目录

| 路径 | 用途 |
| --- | --- |
| `src/` | Demo 1 核心算法、ROS 消息、节点、launch 配置 |
| `awsim_chain/` | Demo 2 桥接、路线规划、控制、Unity 同步相关源码 |
| `awsim_universe_chain/` | 可选官方链路启动探索 |
| `scripts/` · `tests/` | 构建、运行、回归测试 |
| `results/` | 结构化实验指标与事件 |
| `docs/` | 架构、流程图、截图、匿名化技术报告 |

### 完整测试与仿真运行

在 Ubuntu + ROS 2 Humble 环境安装 Python、PyYAML、pytest、matplotlib、colcon 及项目 ROS 依赖后，在仓库根目录运行：

```bash
# Pure Python unit/regression tests (no ROS runtime required)
PYTHONPATH=src/sim_core python3 -m pytest -q tests
# ROS workspace
bash scripts/build.sh
bash scripts/run_urban_network.sh
bash scripts/run_urban_ros.sh
```

Demo 2 需要另行安装 AWSIM Labs v1.6.1、Autoware 消息依赖、地图和 Cyclone DDS。请根据本机目录修改 `awsim_chain/src/awsim_chain/config/awsim_chain.yaml` 的 Lanelet2 路径，必要时设置 `AWSIM_BIN` / `AWSIM_LABS_DIR`，参见 [详细运行说明](README-technical.md) 和 [AWSIM 子项目](awsim_chain/README.md)。

原先的车辆外观网格未分发，本仓库用简化方盒替代 RViz 外观。不改变算法中的车辆几何参数。原实验截图保留实际实验的显示外观。构建缓存、Unity 二进制、地图、生成视频及原始系统日志不随仓库分发。

## 报告与技术资料

- [匿名化技术报告（PDF）](docs/technical-report.pdf)
- [全部实验截图](docs/screenshots/)
- [技术原始说明](README-technical.md)
- [设计文档](docs/ARCHITECTURE.md)
- [实验指标与场景](docs/SCENARIO_AND_METRICS.md)
- [第三方资源说明](docs/AUTOWARE_RESOURCE_USAGE.md)

本仓库来源于协作完成的课程项目，保留原有许可文件与上游说明。报告已移除封面及个人姓名、学号等信息。仓库暂设为私有，公开前应与组员确认共享权限并复核第三方许可。截图是原实验画面裁去桌面边缘后的版本。
