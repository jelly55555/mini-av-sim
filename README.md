# Mini AV Sim | 无人车自主导航仿真与验证

**Dong Zimo · Personal Project Portfolio / 个人项目作品集**

ROS 2 Humble · Ubuntu Linux · Python · AWSIM Labs · RViz · Lanelet2

My portfolio project showcases work from a collaborative university course project implementing and evaluating two autonomous-vehicle simulation demos, from deterministic 2D behavior planning to a 3D closed-loop AWSIM integration.

这是我的个人项目作品集，展示从二维城市路网规则决策到 AWSIM 三维闭环的开发、测试与分析。仓库并非官方 Autoware 全栈实现。

## 我的工作 / My contributions

项目为 **3 人协作完成的大学课程项目**，我的主要职责是 **无人车路径规划与仿真**。

- 围绕二维城市路网路径规划开展方案实现、场景仿真及结果验证，结合 A* 全局规划和 Pure Pursuit 轨迹跟踪理解规划-控制流程。
- 参与 ROS 2 / AWSIM 三维闭环仿真联调、路径规划相关场景验证和实验数据分析。
- 与两位组员共同完成系统设计、环境搭建、两个 Demo 开发调试及技术报告。下方指标为团队实验成果，而非个人独立完成的全部工作。

**My role:** Path planning and autonomous-vehicle simulation in a three-person university team. The project results below are collaborative outcomes.

## Highlights / 项目概览

| 实验成果 | 团队实测记录 |
| --- | --- |
| 二维仿真回归测试 | 10 项通过 |
| 二维仿真终点位置误差 | 0.012 m |
| 三维闭环参考路线 | 571.26 m |
| 三维同步检查 | 3 组交通信号、8 个交通参与者 |

环境：Ubuntu / ROS 2 Humble / Python / AWSIM Labs / RViz / Lanelet2。

## Demo 1 · 二维城市路网

![红灯停车](docs/screenshots/demo1-02-red-light-stop.webp)

- A* 车道图全局规划，结合自研目标级感知、局部轨迹规划及车辆动力学。
- 红灯停车、无信号路口让行、行人过街、感知触发变道和返回。
- Pure Pursuit 前视跟踪与运动学自行车模型。

![Demo 1 architecture](docs/diagrams/demo1-architecture.svg)

[变道判定流程](docs/diagrams/demo1-lane-change.svg) · [原始指标](results/urban_network/summary.txt) · [测试代码](tests/test_urban_network.py)

## Demo 2 · AWSIM 三维闭环

![AWSIM 行人过街](docs/screenshots/demo2-08-pedestrian-crossing.webp)

- Lanelet2 地图路线，自研规划节点（10 Hz）及控制节点（50 Hz）。
- 自建 ROS 2 桥接节点与 AWSIM Labs v1.6.1 仿真同步。
- 交通参与者、信号灯和车辆控制联动，使用定位真值及目标级感知。
- 超车由路线区间预先设定，不等同于 Demo 1 的动态决策，也不等同于真实视觉或激光雷达感知。

![Demo 2 closed loop](docs/diagrams/demo2-closed-loop.svg)

## 实验结果 / Results

| 指标 | Demo 1 | Demo 2 |
| --- | --- | --- |
| 参考路线长度 | 570.00 m | 571.26 m |
| 终点位置误差 | 0.012 m | 约 0.23 m |
| 仿真任务时长 | 131.20 s | 见原实验记录 |
| 验证 | 10 项回归通过；配置场景无碰撞、红灯与横道违规 | 3 组信号、8 个交通参与者通过同步检查 |

以上为课程实验记录中的结果，不代表真实道路安全性或所有场景的泛化性能。官方 Autoware 链路作为额外探索，不能宣称已完成全部官方全栈验收。

## Repository / 目录

| 路径 | 用途 |
| --- | --- |
| `src/` | Demo 1 核心算法、ROS 消息、节点、launch 配置 |
| `awsim_chain/` | Demo 2 桥接、路线规划、控制、Unity 同步相关源码 |
| `awsim_universe_chain/` | 可选官方链路启动探索 |
| `scripts/` · `tests/` | 构建、运行、回归测试 |
| `results/` | 结构化实验指标与事件 |
| `docs/` | 架构、流程图、截图、匿名化技术报告 |

## Quick start / 运行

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

原先的车辆外观网格未分发，本仓库用简化方盒替代 RViz 外观；不改变算法中的车辆几何参数。原实验截图保留实际实验的显示外观。构建缓存、Unity 二进制、地图、生成视频及原始系统日志不随仓库分发。

## Documentation / 展示资料

- [匿名化技术报告（PDF）](docs/technical-report.pdf)
- [全部实验截图](docs/screenshots/)
- [技术原始说明](README-technical.md)
- [设计文档](docs/ARCHITECTURE.md)
- [实验指标与场景](docs/SCENARIO_AND_METRICS.md)
- [第三方资源说明](docs/AUTOWARE_RESOURCE_USAGE.md)

本仓库来源于协作完成的课程项目，保留原有许可文件与上游说明。报告已移除封面及个人姓名、学号等信息；仓库暂设为私有，公开前应与组员确认共享权限并复核第三方许可。截图是原实验画面裁去桌面边缘后的版本。
