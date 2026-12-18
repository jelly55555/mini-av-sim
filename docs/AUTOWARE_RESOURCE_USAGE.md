# Autoware 资源复用记录

本工程遵循“适度复用车辆等资源，主要任务和框架自研”的边界。本文精确记录：

- 复用了哪些 Autoware 文件；
- 它们在工程中被用到哪里；
- 为什么没有复用 Autoware 的规划/控制/感知/车辆动力学；
- 如何保证复用资源的同步与许可合规。

> 范围说明：本文第 1–7 节对应主工程 2D 环线和自建 AWSIM 链路；如果要使用
> 官方 Autoware Universe 全栈 + RViz，见第 8 节。那个模式会**有意使用**
> Autoware 官方任务栈，这是与主工程 2D / 自建链路不同的运行模式。
>
> 旧 2D 环线的代码已移除；其中车辆资源复用、许可和来源记录仍然有效，
> 旧环线场景本身只作为历史说明保留。

---

## 1. 来源与版本

| 项目 | 值 |
|---|---|
| 来源包 | `autoware_sample_vehicle_description` |
| 本机源码路径 | `/home/your-user/autoware_core_ws/src/core/autoware_core/description/autoware_sample_vehicle_description` |
| 包版本 | `1.10.0`（见来源 `package.xml`） |
| 许可证 | Apache 2.0 |
| 来源文件 | `config/vehicle_info.param.yaml`、`urdf/vehicle.xacro`、`mesh/lexus.dae`、`mesh/lexus.jpg` |
| 目标包 | `src/sim_vehicle_description`（可视化）与 `src/sim_core/config`（算法参数副本） |

**关于“Universe”**：在本次使用的本机安装中，`src/universe/autoware_universe`
下没有 sample vehicle 包；上述包位于 `autoware_core/description`。它是 Autoware
官方 sample vehicle 资源，外观、参数与在 Autoware 仿真中常见的 Lexus 模型
相同。工程没有复用 `autoware_universe` 的任务或仿真器代码，因此不能声称
“复用了 Universe 的规划框架”。本工程的核心框架全部自研。

---

## 2. 逐文件复用清单

### 2.1 `vehicle_info.param.yaml`

- 来源：`.../autoware_sample_vehicle_description/config/vehicle_info.param.yaml`
- 目标（两份完全相同的副本）：
  - `src/sim_core/config/vehicle_info.param.yaml`
  - `src/sim_vehicle_description/config/vehicle_info.param.yaml`
- SHA-256：`7f3d7661c23a976819d5dd52cb9a71e2e65b1dfb7140f4c37bae6e1686bf616d`
- 字段与使用位置：

| 参数 | 值 | 使用位置 | 用途 |
|---|---|---|---|
| `wheel_base` | 2.79m | `KinematicBicycleModel`, `PurePursuitController`, URDF 视觉原点 | 运动学、纯跟踪、模型定位 |
| `front_overhang` | 1.0m | `VehicleParams`, 停车线计算 | 车头到前轴/停止线裕量 |
| `rear_overhang` | 1.1m | `VehicleParams`, OBB 中心换算 | 车尾边界、碰撞盒中心 |
| `wheel_tread` | 1.64m | `VehicleParams.width` | 车辆宽度 |
| `left_overhang` / `right_overhang` | 0.128m | `VehicleParams.width` | 车身总宽 |
| `vehicle_height` | 2.5m | 仅作车辆参数保留 | RViz 展示/后续扩展；物理模型为 2D |
| `max_steer_angle` | 0.70rad | 控制器输出限幅、动力学输入限幅 | 前轮转角上限 |
| `wheel_radius` / `wheel_width` | 0.383m / 0.235m | 车辆参数保留 | 后续可扩展轮速/里程计，当前 2D 模型不用 |

- 为什么有两份副本：
  - `sim_core` 不依赖 ROS 包或消息，因此 headless 运行需要自己的一份；
  - Xacro 需要就在车辆描述包内加载参数文件；
  - 测试 `test_vehicle_asset_copies_are_identical` 会检查两份内容一致，防止
    只改一边导致 URDF 尺寸与动力学尺寸分叉。

### 2.2 `mesh/lexus.dae`、`mesh/lexus.jpg`

- 目标：`src/sim_vehicle_description/mesh/`
- SHA-256：
  - `lexus.dae`: `fccd51c2dc92a8215fbddc5006724f527484190065e6a0a43d0632ed15a458b4`
  - `lexus.jpg`: `ae5addb7b0129661cea728ffd6547a0575724bc5b8e54cea3dfc7eceace22df4`
- 用途：**仅用于 RViz RobotModel 显示**；不参与离线动力学和碰撞计算。
- 为什么不自己建车模：3D 车辆外观不是本工程要验证的任务；复用成熟资源可以
  让 RViz 中的尺寸、轮距、车头方向与真实车辆一致。

### 2.3 `urdf/vehicle.xacro`

- 来源：`.../autoware_sample_vehicle_description/urdf/vehicle.xacro`
- 目标：`src/sim_vehicle_description/urdf/vehicle.urdf.xacro`
- 复用内容：
  - 只包含一个 `base_link` 与一个 Lexus 网格 visual；
  - visual origin 保持与 Autoware 一致的 `xyz=(wheel_base/2, 0, 0)`、
    `rpy=(pi/2, 0, pi)`；
  - `base_link` 位于后轴中心的约定不变。
- 修改内容（全部是工程适配）：
  1. 参数与网格路径改为 `sim_vehicle_description`；
  2. 根节点增加 `name="sim_vehicle"`，因为 `robot_state_publisher` 的 URDF
     解析器要求机器人有名字；
  3. 增加中文注释说明来源和许可。
- 没有修改车辆几何、朝向、网格缩放。

---

## 3. 复用的边界：哪些没有用

以下 Autoware 模块在主工程 **2D 环线模式**中**未被调用、未被链接、未被
source**（AWSIM 自建链路另行记录在第 7 节；它也只复用消息定义与 Lanelet2
地图库，不启动 Autoware 任务节点）：

- `autoware_simple_planning_simulator` / `planning_simulator`：不用于车辆动力学；
- `autoware_*` 的 planning、behavior、motion velocity、control、vehicle_cmd_gate；
- Autoware localization / NDT / EKF；
- Autoware perception / tracking / traffic light 模块；
- Lanelet2 地图、mission planner、ADAPI；
- Autoware Universe 的任何任务调度或场景仿真器。

原因：

1. 用户要求“主要任务、框架自己搭建”，如果复用 planning simulator 或
   Autoware 规划栈，这一要求就失去意义；
2. 自研的 2D 模型能够把道路、A*、换道、行人让行和控制放在同一个可解释、
   可单测、可复现的闭环里；
3. 本工程需要的是轻量无 Autoware 运行时依赖，`source /opt/ros/humble` 加本
   工作区即可运行。这样出问题时不会被庞大的诊断图和 DDS 拓扑干扰。

也因此，主工程 2D 环线使用自定义 `sim_msgs`，而不是 Autoware 的消息定义。
ROS 2 的 `rclpy`、`tf2`、标准 `nav_msgs`/`visualization_msgs` 等属于基础
设施，不算“复用 Autoware 任务框架”。AWSIM 自建链路为了和 AWSIM 的原生
接口对接，使用 `autoware_control_msgs`、`autoware_vehicle_msgs`、
`tier4_vehicle_msgs` 的消息定义以及 Lanelet2/autoware_lanelet2_extension
的格式与投影库；这仍属于跨系统接口/格式复用，不是复用 Autoware 的
planning/control/车辆接口节点。

---

## 4. 许可与归属

- 来源包 `package.xml` 声明许可证为 Apache 2.0。
- 顶层 `LICENSE` 与 `src/sim_vehicle_description/LICENSE` 均为 Apache 2.0 文本；
- 车辆参数/网格/URDF 保留来源与修改说明在文件注释和本文档中；
- 工程自研代码同样以 Apache-2.0 发布，便于与复用资源保持许可一致。

---

## 5. 维护流程（升级车辆资源时）

1. 从 Autoware 来源更新 `vehicle_info.param.yaml` 时，**同时更新两份副本**：
   - `src/sim_core/config/vehicle_info.param.yaml`
   - `src/sim_vehicle_description/config/vehicle_info.param.yaml`
2. 如替换网格，同步更新 `src/sim_vehicle_description/urdf/vehicle.urdf.xacro`
   的 `filename` 和本文档中的哈希；
3. 执行：
   ```bash
   bash scripts/build.sh
   bash scripts/run_tests.sh
   bash scripts/run_headless.sh
   ```
4. 检查测试 `test_vehicle_asset_copies_are_identical`、静态间距指标与 RViz
   截图是否仍合理；
5. 如果车辆尺寸变化较大，需要重新评估：
   - 停止线计算（`front_from_rear`）；
   - 全局阻塞裕量（`route_block_margin`）；
   - 换道过渡长度与最小静态间距；
   - 终点停车容差。

---

## 6. 本次复用的验收证据

- `rg`/文件对比：来源的 `vehicle_info.param.yaml` 与工程两份副本逐字节相同；
- 哈希：见上文；
- RViz 实际启动截图：`results/rviz.png`（截图左侧 Global Status 与 Vehicle
  显示 `Status: Ok`，证明 URDF/网格可被 RViz 正常加载）；
- `bash scripts/run_tests.sh`：包含车辆资源副本一致性测试；
- 车辆参数驱动的运动学/几何行为在 headless 闭环指标中体现：静态故障车间距
  约 1.70m、终点误差 0.026m。

> 注：`results/rviz.png` 是最终 RViz 验收截图；生成方式见
> [`RESULTS.md`](RESULTS.md)。

---

## 7. AWSIM 自建链路对 Autoware 的使用（独立工作区）

`awsim_chain/` 是为了和 AWSIM Labs v1.6.1 连通而另加的独立工作区。它不启动
任何 Autoware 节点、不使用 Autoware planning/control/localization/perception
任务栈，也不使用 Autoware 车辆仿真器。实际从外层 Autoware overlay 取的只有：

| 取用内容 | 用途 | 具体文件/接口 |
|---|---|---|
| `autoware_control_msgs` | AWSIM 转向接口消息定义 | `/control/command/control_cmd` 的 `autoware_control_msgs/msg/Control` |
| `autoware_vehicle_msgs` | AWSIM 档位接口消息定义 | `/control/command/gear_cmd` 的 `GearCommand` |
| `tier4_vehicle_msgs` | AWSIM 纵向执行和紧急接口消息定义 | `ActuationCommandStamped`、`VehicleEmergencyStamped` |
| Lanelet2 / `autoware_lanelet2_extension_python` | 读取原有 Nishishinjuku 地图，注册 Autoware 自定义 regulatory elements，MGRS 投影 | `lanelet2_map.osm`、`MGRSProjector` |
| 车辆几何参数 | 只给自研 `PurePursuitController` 提供轴距/转向几何 | 主工程已有的 `vehicle_info.param.yaml` |

自研部分：lanelet 后继图上的 A*、ReferencePath 生成与平滑、车道跟随速度
包络、终点停车、pure pursuit 控制器、AWSIM 定位/控制桥、加速度→踏板
映射、超时制动、自研信号相位/场景参与者、Unity 视觉桥与验收工具。详细接口表和实测见
[`awsim_chain/README.md`](../awsim_chain/README.md)。

后续新增的 RViz 相机预览只消费 AWSIM 发布的
`/sensing/camera/traffic_light/image_raw`（`sensor_msgs/Image`）；RViz 的
lanelet 地图、路线和自车 Marker 来自自研 `awsim_planning` 的 Marker 发布。
它们都只用于观察，不接入自研规划/控制，也不引入 Autoware 感知任务节点。
自研交通信号相位只使用 Lanelet2 的交通灯停止线/几何；场景车辆/行人通过
AWSIM 内的 `AwsimChainBridge`（自研 Unity managed DLL，读取自研
`awsim_visual_state.json`）驱动真实 3D 灯头并创建/更新/销毁 prefab；
`tier4_simulation_msgs/DummyObject` 注入保留为显式回退路径。画面/相机
不参与规划，也不启动官方感知。

因此，本工程的主工程 2D 环线和 AWSIM 链路在“复用 Autoware 什么”上有明确
边界：

- 2D 环线：只复用车辆外观/几何资源；
- AWSIM 链路：额外复用接口消息定义与 Lanelet2 地图格式库；
- 两者都不复用 Autoware 的规划、控制、感知、定位或车辆接口任务节点。

---

## 8. 官方 Autoware Universe + RViz 链路（`awsim_universe_chain/`）

当目标明确是“像官方 AWSIM demo 一样使用 Autoware Universe 全栈，并在
RViz 中显示”时，`awsim_universe_chain/` 直接启动外层官方安装中的：

- `autoware_launch` 的 `e2e_simulator.launch.xml`；
- 官方 `sensing`、`localization`、`perception`、`planning`、`control` 和
  `vehicle_interface`（`launch_vehicle_interface:=true`）；
- 官方 `autoware.rviz`。

这时的复用边界与第 7 节的自建 AWSIM 链路不同：官方链路模式**不是自研**
规划/控制链路，只是复用了原有 Nishishinjuku 地图和 AWSIM，并沿用官方
Universe 任务栈。`awsim_universe_chain/` 自己只提供 AWSIM 场景配置、
环境切换脚本和一键启动封装，不实现任务算法。

地图仍为 `nishishinjuku_autoware_map`。运行环境使用 CycloneDDS +
domain 0，和官方 runbook 的 AWSIM 轮一致；完整说明和已知限制见
[`awsim_universe_chain/README.md`](../awsim_universe_chain/README.md)。

---

## 9. 城市路网富场景（新增，仅复用车辆资源）

新增的 2D 城市路网场景（`sim_core/urban/`，headless + RViz）沿用主环线的复用
边界：**没有新增 Autoware Universe 任务算法复用**，只继续使用工程已有的
车辆几何/外观资源与基础库。信号灯相位、无信号路口让行、横向车辆和横道
行人均在 `sim_core/urban/` 中自研；交通灯状态来自场景相位表，而不是
Autoware 的交通灯识别或官方路口规划模块。

本次用户允许按需调用 Autoware Universe 代码；该场景当前保持
`sim_core` 自包含，实现边界与验证结果记录在 README 第 2 节“城市路网富
场景”和 `docs/SCENARIO_AND_METRICS.md` 第 8 节。若后续把新场景接入
Autoware Universe/AWSIM，需要另行增加外部 bridge/launch，且应在带 GPU 的
桌面环境重新验证，不能把当前 headless 或自研 RViz 节点当作官方任务栈验收。
