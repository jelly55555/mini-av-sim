# 文件用途清单（逐文件）

这份清单回答每个文件的三个问题：

- **它是什么**：文件的作用；
- **为什么需要它 / 谁在用**：上游输入与下游消费者；
- **关键内容**：读代码时先看什么。

> 旧 2D 环线的源码、场景配置、入口脚本、测试、渲染工具和结果已移除；
> 本清单中涉及旧环线的条目只保留为历史资料。当前可运行的自研 demo 是
> 2D 城市路网（`sim_urban`）和 AWSIM 自建链路（`awsim_chain/`）。

同时，每个源码文件的开头都有中文 docstring，写明“用途 / 为什么 / 边界”；
本文件把这些信息集中成可搜索的索引。

---

## 1. 根目录

| 文件 | 作用 | 为什么需要 / 谁在用 | 关键内容 |
|---|---|---|---|
| `README.md` | 工程入口说明 | 给第一次打开工程的人：定位、快速开始、结果、话题、文档索引；所有后续文档从这里进入 | 启动命令、指标摘要、图与视频链接 |
| `LICENSE` | 工程许可证 | Apache-2.0；与复用的 Autoware 车辆资源许可一致 | 标准 Apache-2.0 文本 |
| `.gitignore` | 忽略构建/缓存产物 | 避免把 `build/`、`install/`、`log/`、`.ros/`、`.cache/`、`__pycache__/` 等提交进版本库 | 目录与文件模式 |

## 2. 文档（`docs/`）

| 文件 | 作用 | 为什么需要 / 谁在用 | 关键内容 |
|---|---|---|---|
| `docs/ARCHITECTURE.md` | 架构、数据流、算法、ROS 集成、设计决策、限制 | 维护者理解“为什么这样写”；评审时只需要读这一份 + FILES | 道路参数化、A*、局部规划、控制器、感知、调度和消息表 |
| `docs/AUTOWARE_RESOURCE_USAGE.md` | Autoware 资源的精确复用记录 | 回答“复用了什么、没用什麼、许可如何、升级怎么同步” | 来源包/版本、文件哈希、字段用途、未使用模块、维护流程 |
| `docs/FILES.md` | 本文件 | 文件级索引；新增文件时同步维护 | 本表、修改影响矩阵、排除项 |
| `docs/SCENARIO_AND_METRICS.md` | 场景定义、事件、指标定义与实测结果 | 解释指标的口径；调参和换场景时用于回归判断 | 参数理由、停止线公式、实际事件表、指标表、成功公式 |
| `docs/RESULTS.md` | 验证记录与环境说明 | 记录实测命令、测试/ROS 端到端/RViz 证据、失败与警告背景 | headless、pytest、ROS e2e、RViz 截图、可视化产物清单 |

## 3. 脚本（`scripts/`）

| 文件 | 作用 | 为什么需要 / 谁在用 | 关键内容 |
|---|---|---|---|
| `scripts/env.sh` | 统一运行环境（被 source） | 清掉外层 Autoware overlay、source `/opt/ros/humble` 与本工作区、把日志/缓存重定向到工程内 | 为什么必须隔离环境、`ROS_HOME`/`ROS_LOG_DIR`/`MPLCONFIGDIR`、domain 77 |
| `scripts/build.sh` | 独立 colcon 构建 | 不污染外层 Autoware 工作区；构建 5 个包 | `colcon build --symlink-install`、清理环境 |
| `scripts/run_headless.sh` | headless 一键入口 | 先用固定步长得到可复现数值，再生成视频/图表 | 调用 `run_headless.py` 与 `render_replay.py` |
| `scripts/run_headless.py` | 离线闭环 CLI | 写 `metrics.json`/`events.json`/`timeline.csv`/`replay.json`/`summary.txt`；测试、文档、渲染共用的输入 | 结果序列化、退出码（成功 0/失败 1） |
| `scripts/run_urban_network.sh` | 城市路网场景一键入口 | 固定步长运行新场景，再生成该场景的图/视频；不覆盖旧环线 `results/` | 调用 `run_urban_network.py` 与 `render_urban_network.py` |
| `scripts/run_urban_network.py` | 城市路网离线 CLI | 写 `results/urban_network/` 的指标、事件、时间线、回放与文本摘要 | 场景加载、闭环、JSON/CSV 序列化、成功退出码 |
| `scripts/run_urban_ros.sh` | 城市路网实时 ROS/RViz 入口 | 让用户在 RViz 里实时看城市网闭环；旧 `run_ros.sh` 仍运行旧环线 | source `env.sh`、`ros2 launch sim_bringup urban.launch.py` |
| `scripts/run_ros.sh` | 启动 ROS 闭环 + 可选 RViz | 交互观察节点和车辆 | 透传 launch 参数（如 `rviz:=false`） |
| `scripts/run_ros_e2e.sh` | ROS 端到端验收 | 无 RViz 启动全套节点并等待 `/sim/status`；写入证据日志 | 启动/清理进程、监控超时、日志落盘 |
| `scripts/run_tests.sh` | 运行 pytest | CI/本地一条命令检查几何、规划、闭环和文档清单 | source `env.sh`、`pytest -q tests` |

## 4. 工具（`tools/`）

| 文件 | 作用 | 为什么需要 / 谁在用 | 关键内容 |
|---|---|---|---|
| `tools/render_replay.py` | 回放渲染器 | 把 `replay.json` 变成 MP4/GIF/指标图/关键帧；文档和汇报的主要视觉来源 | 地图/车辆/行人绘制、HUD、FFmpeg 写入、GIF 转换、summary/keyframes |
| `tools/render_urban_network.py` | 城市路网回放渲染器 | 生成总览、关键帧、跟随镜头视频/GIF、最终帧；文档与演示的视觉来源 | 双向四车道/信号灯/横道绘制、多车辆/行人、障碍车切入/自车变道、HUD、跟拍相机 |
| `tools/ros_e2e_check.py` | ROS 端到端监视器 | 订阅强类型消息直到 `GOAL_REACHED` 或超时，返回可脚本判断的退出码 | 订阅 `/sim/status` 与 `/planning/status`、最终 JSON 行、超时机制 |

## 5. 测试（`tests/`）

| 文件 | 作用 | 为什么需要 / 谁在用 | 关键内容 |
|---|---|---|---|
| `tests/test_sim.py` | 单元/回归测试 | 道路投影、A* 绕行、感知跟踪、闭环成功、事件顺序、重复性、车辆资源一致、文档清单 | 9 项测试；`ClosedLoopSimulator` 作为数值回归基准 |
| `tests/test_urban_network.py` | 城市路网回归测试 | 全段双向四车道、A* 静态车避让、信号灯/无信号让行、横道行人、障碍车变道、障碍车遵守红绿灯与礼让行人、终点驶出、自车感知变道、成功与确定性 | 10 项测试；`UrbanClosedLoopSimulator` 作为数值回归基准 |

## 6. 核心库 `sim_core`

### 6.1 配置

| 文件 | 作用 | 为什么需要 / 谁在用 | 关键内容 |
|---|---|---|---|
| `src/sim_core/config/scenario_urban_loop.yaml` | 原环线场景定义 | 道路/车辆任务/故障车/行人/规划/控制/感知/仿真参数都从这里进入；headless、ROS 节点、渲染器共享 | 事件顺序注释、所有可调参数、触发距离 |
| `src/sim_core/config/scenario_urban_network.yaml` | 城市路网富场景定义 | 全段双向四车道/静态车/交叉口/信号相位/横道/动态车辆/自车变道/规划/控制/感知/仿真参数 | `east_right/east_left/west_inner/west_outer`、静态故障车、横道触发距离、`lane_change_*` 与 `road_vehicles` 变道参数 |
| `src/sim_core/config/vehicle_info.param.yaml` | 车辆参数（与车辆描述包副本一致） | headless 无 ROS 运行时也能加载；动力学、OBB、停车线、换道裕量都依赖它 | Autoware `vehicle_info` 字段；来源见 AUTOWARE_RESOURCE_USAGE.md |

### 6.2 包元数据

| 文件 | 作用 | 为什么需要 / 谁在用 | 关键内容 |
|---|---|---|---|
| `src/sim_core/package.xml` | ament_python 包清单 | colcon/ros2 发现包与依赖 | 依赖 numpy、PyYAML；不依赖 Autoware 包 |
| `src/sim_core/setup.py` | 安装 Python 包与配置数据 | 把 `sim_core` 和三个 YAML 安装到 share，供节点/脚本找到 | `data_files` 里的 scenario_urban_loop / scenario_urban_network / vehicle YAML |
| `src/sim_core/setup.cfg` | ament_python 脚本目录 | ROS 2 Python 包约定 | `develop/install` 节 |
| `src/sim_core/resource/sim_core` | ament 资源索引标记 | `ament_index` 能找到包 | 包名字符串 |

### 6.3 Python 模块

| 文件 | 作用 | 为什么需要 / 谁在用 | 关键内容 |
|---|---|---|---|
| `src/sim_core/sim_core/__init__.py` | 包初始化与版本 | Python 包入口 | `__version__` |
| `src/sim_core/sim_core/types.py` | 运行时 dataclass 与车辆参数加载 | 所有模块共用的 `EgoState`、`ObjectState`、`Trajectory`、`ControlCommand`、`PlanResult` | 坐标约定、`VehicleParams.from_yaml`、前后悬几何属性 |
| `src/sim_core/sim_core/scenario.py` | YAML → dataclass 并校验 | 把任务参数化；启动时尽早发现错误配置 | 车道数、任务目标、行人横道、规划/控制/感知/仿真配置 |
| `src/sim_core/sim_core/geometry.py` | 2D 几何工具 | 轨迹平滑、OBB 碰撞/距离、路径投影；被规划、评估、渲染共用 | `wrap_angle`、`smootherstep`、SAT、`polygon_distance`、带 hint 的折线投影 |
| `src/sim_core/sim_core/road.py` | 解析环形道路 | 生成参考几何、曲率、车道偏移与 `(s,d)` 投影 | `StadiumRoad.base_pose/offset_pose/lane_pose/project` |
| `src/sim_core/sim_core/world.py` | 非自车参与者 | 静态故障车、行人触发与横穿动画；真值供感知与评估 | `WorldModel.update`、触发事件、几何中心对齐 |
| `src/sim_core/sim_core/perception.py` | 目标级感知 + alpha-beta 跟踪 | 把真值变成带噪轨迹；规划器只吃感知输出 | FOV/距离筛选、漏检、噪声、关联门限、跟踪寿命 |
| `src/sim_core/sim_core/route_planner.py` | 全局路径（A*）与参考路径 | 任务级车道决策；`ReferencePath` 是局部规划与速度包络的基础 | 节点/边代价、阻塞、`smootherstep` 换道、曲率/限速 |
| `src/sim_core/sim_core/local_planner.py` | 局部行为/速度/轨迹 | 行人让行、终点停车、换道行为标签与 55m 前视轨迹 | 停止线、迟滞、反向速度传播、行为优先级、轨迹截断 |
| `src/sim_core/sim_core/controller.py` | 纯跟踪 + 纵向控制 | 把轨迹变成可执行加速度/转角；供 headless 与 ROS control 复用 | 横向前视、速度预览、末端前馈衰减、停车保持、限幅 |
| `src/sim_core/sim_core/dynamics.py` | 运动学自行车车辆 | 闭环物理步；被 world 节点和 headless 调度器调用 | 后轴参考点、转向率/加速度限幅、50Hz 积分 |
| `src/sim_core/sim_core/simulator.py` | 离线闭环调度与日志 | 数值回归主入口；按固定周期调用组件并生成 frame/timeline/events | 世界/感知/规划/控制调度，碰撞与目标保持，日志字段 |
| `src/sim_core/sim_core/metrics.py` | 指标计算 | 把运行结果变成可验收 JSON；测试、渲染、文档读取同一口径 | 碰撞、横道违规、间距、进度、行为时长、成功条件 |

### 6.4 城市路网子包 `src/sim_core/sim_core/urban/`

该子包与旧环线并存，入口是 `scenario_urban_network.yaml` 和
`scripts/run_urban_network.sh`。它复用父包的 `ReferencePath`、感知、
控制器和车辆动力学，但使用自己的车道图、世界与调度器。

| 文件 | 作用 | 为什么需要 / 谁在用 | 关键内容 |
|---|---|---|---|
| `src/sim_core/sim_core/urban/__init__.py` | 子包初始化 | Python 导入入口；声明模块集合 | 模块列表 |
| `src/sim_core/sim_core/urban/model.py` | 有向车道图、A* 与通用 `ReferencePath` | 把多条车道/支线连成图，支持阻塞边；输出局部规划可用的路径和速度 | `Lane.sample`、A*、路径拼接/重采样/曲率/限速 |
| `src/sim_core/sim_core/urban/scenario.py` | 城市配置 dataclass、YAML 加载与临时世界数据 | 校验场景，并计算信号灯/横道/横向车的路线进度和停止线；构造整条双向四车道路网 | 静态车阻塞、路口/横道运行时、横向车启动点、车道变道校验、`road_vehicles` |
| `src/sim_core/sim_core/urban/world.py` | 城市参与者世界 | 信号相位、动态横向车辆、静态车辆、道路车辆和多横道行人；输出统一 `ObjectState` | 信号状态机、停车让行/冲突区、行人触发、障碍车真实变道、红绿灯/横道礼让、终点驶出、超车/被超车事件 |
| `src/sim_core/sim_core/urban/planner.py` | 城市局部规划 | 信号红/黄停止、无信号停车让行、横道让行、终点停车、速度包络和感知触发变道 | 停止线约束、横道迟滞、障碍车切入检测、目标车道安全距离、smootherstep 变道、返回基准车道 |
| `src/sim_core/sim_core/urban/simulator.py` | 城市闭环调度与日志 | 复用共享感知/控制/动力学；生成该场景的 timeline/frame/events/meta | 50/20/10/10Hz 调度、事件检查、变道状态记录、回放导出 |
| `src/sim_core/sim_core/urban/metrics.py` | 城市验收指标 | 统计目标、碰撞、红灯/横道违规、停车时长和 A* 信息 | 信号/无信号/行人停稳时间、通过数、间距 |

## 7. 自定义消息 `sim_msgs`

| 文件 | 作用 | 为什么需要 / 谁在用 | 关键内容 |
|---|---|---|---|
| `src/sim_msgs/CMakeLists.txt` | 接口生成构建文件 | 把 7 个 `.msg` 编译成 Python/C++/ROS 接口 | `rosidl_generate_interfaces`、依赖 |
| `src/sim_msgs/package.xml` | 消息包清单 | colcon 依赖排序与 rosidl 运行时 | `rosidl_default_generators/runtime`、`std_msgs`、`geometry_msgs` |
| `src/sim_msgs/msg/Object.msg` | 单个目标 | 世界真值与感知输出共用；被 perception/planning/RViz marker 消费 | `pose`、`twist`、`dimensions`、`confidence` |
| `src/sim_msgs/msg/ObjectArray.msg` | 目标数组 | 一次传输同帧目标；真值和感知话题 | `header` + `Object[]` |
| `src/sim_msgs/msg/TrajectoryPoint.msg` | 轨迹点 | 规划→控制的消息合同 | 位置、yaw、曲率、速度、加速度、`path_s`、时间 |
| `src/sim_msgs/msg/Trajectory.msg` | 轨迹 | `/planning/trajectory` | `header` + `TrajectoryPoint[]` |
| `src/sim_msgs/msg/ControlCommand.msg` | 控制指令 | 控制→world 的消息合同 | 加速度、前轮转角、目标速度 |
| `src/sim_msgs/msg/PlanningStatus.msg` | 规划状态 | 调试、RViz/监视器、端到端验收 | 行为、原因、进度、目标速度、让行/停止线标志 |
| `src/sim_msgs/msg/SimulationStatus.msg` | 仿真状态 | `/sim/status` | phase、sim_time、lap、ego_s、速度、目标/碰撞/行人标志 |

## 8. ROS 2 节点 `sim_ros`

### 8.1 包文件

| 文件 | 作用 | 为什么需要 / 谁在用 | 关键内容 |
|---|---|---|---|
| `src/sim_ros/package.xml` | 节点包清单 | 声明 rclpy、sim_core、sim_msgs、消息/TF 依赖 | 运行依赖列表 |
| `src/sim_ros/setup.py` | 安装可执行 console scripts | 让 launch 能启动 `sim_world`/`sim_perception`/`sim_planning`/`sim_control` 和城市网络的 `sim_urban` | entry points |
| `src/sim_ros/setup.cfg` | ament_python 约定 | 安装脚本目录 | `develop/install` |
| `src/sim_ros/resource/sim_ros` | ament 索引标记 | `ament_index` 能发现节点包 | 包名 |
| `src/sim_ros/sim_ros/__init__.py` | 包初始化 | Python 导入根 | 版本 |

### 8.2 公共辅助

| 文件 | 作用 | 为什么需要 / 谁在用 | 关键内容 |
|---|---|---|---|
| `src/sim_ros/sim_ros/topics.py` | 话题名集中定义 | 防止 launch、节点、RViz、测试出现字符串漂移 | ODOM/TRUTH/PLANNING/CONTROL、静态 `WORLD_MARKERS` 与高频 `ACTOR_MARKERS` 等常量 |
| `src/sim_ros/sim_ros/conversions.py` | core ↔ ROS 消息转换 | 四元数、目标准确字段映射；所有节点复用 | `object_to_msg/object_msg_to_state`、轨迹/控制转换、TF |
| `src/sim_ros/sim_ros/markers.py` | MarkerArray 生成 | RViz 世界/规划/感知显示；包括路面三角面片、检测框、文字标记 | `road_markers`、`actor_markers`、`planning_markers`、`perception_markers` |
| `src/sim_ros/sim_ros/world_node.py` | sim_world 节点 | 50Hz 步进、发布真值/odom/status/marker、圈数与目标检测 | 订阅控制、TF broadcast、碰撞、道路投影触发 |
| `src/sim_ros/sim_ros/perception_node.py` | sim_perception 节点 | 20Hz 消费真值，输出跟踪与检测框 | 视场/加噪/漏检、ObjectPerception 调用 |
| `src/sim_ros/sim_ros/planning_node.py` | sim_planning 节点 | 启动时 A*，10Hz 局部规划，发布轨迹/状态/marker/全局 Path | 行为变化日志、LocalPlanner 调用、1Hz 全局 Path |
| `src/sim_ros/sim_ros/control_node.py` | sim_control 节点 | 50Hz 读取最新轨迹与 odom，发布控制指令 | 纯跟踪 + 纵向控制器、无轨迹时制动 |
| `src/sim_ros/sim_ros/urban_node.py` | sim_urban 节点 | 实时运行城市路网闭环，发布 odom/TF/目标/轨迹/状态/Marker，供 RViz 观察；静态道路/动态 actor 分开刷新，并发布平滑相机参考帧 | `UrbanClosedLoopSimulator.step()`、与 headless 同一套感知/控制/动力学、`sim_camera` 低通 TF |
| `src/sim_ros/sim_ros/urban_markers.py` | 城市路网 Marker 生成 | 旧 `markers.py` 绑定 StadiumRoad；这里为城市车道图、信号灯、横道和动态车生成 RViz Marker | 不透明路面/白色实心边线、横道/停止线、信号灯/文字、参与者、路线与局部轨迹 |

## 9. 启动与可视化 `sim_bringup`

| 文件 | 作用 | 为什么需要 / 谁在用 | 关键内容 |
|---|---|---|---|
| `src/sim_bringup/launch/sim.launch.py` | 启动全部节点（可选 RViz） | 一条命令搭建闭环；也支持 `rviz:=false` 做无界面验收 | 参数声明、xacro → robot_state_publisher、节点参数 |
| `src/sim_bringup/rviz/sim.rviz` | RViz 配置 | 固定帧、俯视相机、RobotModel、三个 MarkerArray、Transient Local robot_description | 视角 Yaw -90°、Distance 135、Marker 主题、背景色 |
| `src/sim_bringup/launch/urban.launch.py` | 启动城市路网实时视图 | 城市场景不是旧四节点模式；这里启 `robot_state_publisher` + `sim_urban` + 可选 RViz | `rviz:=false` 可纯节点运行，默认加载 `urban.rviz` |
| `src/sim_bringup/rviz/urban.rviz` | 城市路网 RViz 配置 | 相机跟随平滑的 `sim_camera`，显示 RobotModel、静态道路和 50Hz actor Marker；Grid 为浅白色并覆盖全段 | Target Frame sim_camera、Distance 85、白色 Grid、道路/车辆/规划/感知 Marker |
| `src/sim_bringup/package.xml` | bringup 包清单 | 声明 launch/RViz/车辆/节点运行时依赖 | exec_depend |
| `src/sim_bringup/CMakeLists.txt` | 安装 launch/rviz | 让 `ros2 launch sim_bringup` 找到文件 | `install(DIRECTORY ...)` |

## 10. 车辆描述 `sim_vehicle_description`

| 文件 | 作用 | 为什么需要 / 谁在用 | 关键内容 |
|---|---|---|---|
| `src/sim_vehicle_description/package.xml` | 车辆描述包清单 | 供 xacro/rviz 查找 | xacro 依赖 |
| `src/sim_vehicle_description/CMakeLists.txt` | 安装 urdf/mesh/config/LICENSE | 让 `package://sim_vehicle_description/...` 可解析 | 安装目录 |
| `src/sim_vehicle_description/urdf/vehicle.urdf.xacro` | RViz 车辆 URDF | `/robot_description` 来源；只含 base_link 可视化 | 复用 Lexus 网格、base_link 后轴中心、加入 `name=sim_vehicle` |
| `src/sim_vehicle_description/config/vehicle_info.param.yaml` | URDF 使用的车辆参数 | xacro 加载 wheel_base；与 sim_core 副本一致 | 与 Autoware 原文件逐字节相同 |
| `src/sim_vehicle_description/mesh/lexus.dae` | Lexus 3D 网格 | RViz RobotModel 的外观；不参与离线计算 | 15MB Collada 模型 |
| `src/sim_vehicle_description/mesh/lexus.jpg` | 车辆纹理 | 与 `.dae` 配套 | JPEG 纹理 |
| `src/sim_vehicle_description/LICENSE` | 车辆资源许可证副本 | 与来源包 Apache-2.0 许可一致 | Apache-2.0 |

## 11. 结果（`results/`，由脚本生成）

| 文件 | 作用 | 为什么需要 / 谁在用 | 关键内容 |
|---|---|---|---|
| `results/metrics.json` | 离线运行完整指标 | 验收、测试、summary 图、文档数字来源 | 成功标志、间距、时长、行为、事件、场景快照 |
| `results/events.json` | 事件列表 | 人工阅读/时间线复核；内容也在 metrics.json 中 | 换道、行人触发、停稳、目标、保持完成 |
| `results/timeline.csv` | 10Hz 时间线 | 定量分析、summary 图输入；可按任意列复核指标 | ego、命令、行为、行人 d、间距、轨迹误差、侧向加速度 |
| `results/replay.json` | 回放帧与元数据 | `render_replay.py` 的唯一动画输入；也可重新做视觉 | 场景/车辆/道路元数据、global path、逐帧 ego/actors/tracks/trajectory |
| `results/summary.txt` | 人读文本摘要 | 日志归档/快速查看 | 关键指标 + 事件表 |
| `results/summary.png` | 指标四联图 | 文档与汇报 | 速度、路径进度、行人横向位置、OBB 间距 |
| `results/keyframes.png` | 四个关键时刻快照 | 文档与汇报 | 换道、回右车道、让行、到达目标 |
| `results/demo.mp4` | 离线动画（H.264） | 可播放的完整闭环演示 | 10fps、约 69s、1600×720 |
| `results/demo.gif` | 轻量动画 | 文档/聊天中快速展示 | 960×432、8fps，由 mp4 转码 |
| `results/final_frame.png` | 最终状态静帧 | 文档、汇报结尾页 | GOAL_REACHED + HUD |
| `results/urban_rviz.png` | 当前城市路网 RViz 实时截图 | 验证无空隙四车道、白色车道边线、Grid、Actor/Planning Marker | Grid 全段显示、车辆/信号灯/横道/障碍车 |
| `results/rviz.png` | RViz 实测截图 | 证明 URDF/车辆网格、三个 MarkerArray、TF、节点都接入成功 | 车辆模型状态 Ok、道路/参与者、规划/感知显示 |
| `results/test_results.txt` | pytest 输出 | 回归证据 | 通过测试数量与耗时 |
| `results/ros_e2e.log` | ROS 端到端原始 launch 日志 | 节点启动、行为变化、goal 到达证据 | 含 dconf/GL 环境警告（非功能错误） |
| `results/ros_e2e_monitor.log` | 端到端监视器输出 | `/sim/status` 与 `/planning/status` 的到达证据 | phase 变化、进度、E2E_RESULT JSON |

城市路网场景使用独立目录 `results/urban_network/`，由
`scripts/run_urban_network.sh` 与 `tools/render_urban_network.py` 生成；
不覆盖上表旧环线文件。包含：

- `metrics.json`、`events.json`、`timeline.csv`、`replay.json`、`summary.txt`；
- `overview.png`（全线总览）、`keyframes.png`（路线切换/信号灯/横道/无信号让行）；
- `final_frame.png`、`demo.mp4`、`demo.gif`（跟拍相机 + HUD）。

## 12. 不登记的文件（构建/运行缓存）

以下目录/文件不是工程源文件，不应该手工编辑，也不逐项登记：

- `build/`、`install/`、`log/`：colcon/ROS 构建产物；
- `.ros/`：本工程被 `env.sh` 重定向后的 ROS 日志与运行数据；
- `.cache/`、`__pycache__/`、`.pytest_cache/`：Python/Matplotlib/pytest 缓存；
- `awsim_chain/` 下同样有独立的 `build/`、`install/`、`log/`、`.ros/`、
  `.cache/`，以及运行结果目录 `awsim_chain/results/`；这些也不是源文件；
- `awsim_universe_chain/` 下的 `.ros/`、`results/` 是官方链路运行日志/产物，
  同样不作为源文件登记；
- IDE/编辑器临时文件。

`LICENSE`、`.gitignore` 已登记。`docs/` 与各包目录下的 `package.xml` 都已登记。
任何新增源文件必须同步更新本表，否则测试会失败。

---

## 13. 修改影响矩阵（改一处会影响哪里）

| 改动 | 必须同步 | 受影响行为/验证 |
|---|---|---|
| `scenario_urban_loop.yaml` | 如有数值结论变化，更新 `docs/SCENARIO_AND_METRICS.md`、`docs/RESULTS.md`、README 摘要 | A* 路径、让行/触发、目标点、视觉和指标都可能变化；重跑 `scripts/run_headless.sh` |
| `vehicle_info.param.yaml` 任一副本 | 同步两份副本；必要时更新 URDF | 动力学尺寸、停车线、OBB、换道裕量、RViz 车辆外观；跑 `run_tests.sh` |
| `vehicle.urdf.xacro`/mesh | 不涉及算法；检查 `rviz` | RViz 车辆外观；跑 RViz 验收 |
| `sim_msgs/msg/*` 字段 | `sim_ros/conversions.py` 和各节点；`docs/FILES.md` | ROS 话题兼容性；重跑端到端 |
| 话题名 `topics.py` | launch（如有）、RViz 配置、工具/文档 | 订阅关系断裂；重跑 ROS e2e |
| 行为字符串（DRIVE/YIELD…） | `sim_msgs/PlanningStatus` 注释、`render_replay.py` 的 `BEHAVIOR_STYLE`、文档 | 状态显示与统计；headless 回归 |
| 道路/规划算法 | `route_planner.py` 数字说明、场景文档、测试 | A* 指标、换道清理、速度曲线、可视化 |
| `render_replay.py` 视觉布局 | 重新生成 results/*.png/mp4/gif | 文档图片和最终交付物 |
| `awsim_chain` 的路线/地图参数 | `awsim_chain/config/awsim_chain.yaml`、`awsim_chain/README.md`、本节第 15 节 | A* 路径、轨迹、目标点、AWSIM 是否真的到达；重跑 `awsim_chain/scripts/run_chain_e2e.sh` |
| `awsim_chain` 控车/踏板映射 | `awsim_chain/README.md` 接口记录、本文档第 15 节 | AWSIM 车辆速度/停稳/转向；重跑 AWSIM 端到端 |
| AWSIM 版本/接口变化 | `awsim_chain/src/awsim_chain/awsim_chain/bridge_node.py` 与 README 接口表 | control_cmd/actuation_cmd 的拆分可能变化；先做最小接口探测，再跑完整链路 |
| `awsim_universe_chain` 的官方启动参数 | 本目录 README、`docs/FILES.md` 第 16 节 | 官方 Universe 链路的 RViz/车辆接口/感知开关；重跑官方 `run_official_rviz.sh` |
| 官方 map/vehicle/sensor 配置 | 外层 `autoware_launch`/`awsim_labs_*` 与旧 JSON 配置 | 地图、传感器和 RViz 显示可能变化；在带 GPU 的桌面终端重跑官方 e2e |
| 新增文件 | 本文件（FILES.md）对应表格 | `test_file_guide_mentions_all_source_files` |

## 14. 主要调用关系

```text
run_headless.sh
  ├─ run_headless.py
  │    ├─ scenario.load_scenario
  │    ├─ types.VehicleParams.from_yaml
  │    ├─ simulator.ClosedLoopSimulator
  │    │    ├─ road.StadiumRoad
  │    │    ├─ world.WorldModel
  │    │    ├─ perception.ObjectPerception
  │    │    ├─ route_planner.plan_route
  │    │    ├─ local_planner.LocalPlanner
  │    │    ├─ controller.PurePursuitController
  │    │    ├─ dynamics.KinematicBicycleModel
  │    │    └─ metrics.compute_metrics
  │    └─ results 写出
  └─ render_replay.py（读 results/* → mp4/gif/png）

run_urban_network.sh
  ├─ run_urban_network.py
  │    ├─ urban.scenario.load_urban_scenario / build_urban_scene
  │    ├─ urban.simulator.UrbanClosedLoopSimulator
  │    │    ├─ urban.world.UrbanWorld（信号/横向车/行人）
  │    │    ├─ sim_core.perception.ObjectPerception
  │    │    ├─ urban.planner.UrbanLocalPlanner
  │    │    ├─ sim_core.controller.PurePursuitController
  │    │    ├─ sim_core.dynamics.KinematicBicycleModel
  │    │    └─ urban.metrics.compute_metrics
  │    └─ results/urban_network/{metrics,events,timeline,replay,summary}
  └─ render_urban_network.py（读 replay → overview/keyframes/final/mp4/gif）

run_urban_ros.sh
  └─ ros2 launch sim_bringup urban.launch.py
       ├─ robot_state_publisher + sim_vehicle_description/urdf
       ├─ sim_urban（urban_node.py）
       │    ├─ urban.scenario / urban.simulator
       │    ├─ ObjectPerception / PurePursuitController / KinematicBicycleModel
       │    ├─ /sim/odom、/sim/status、/planning/trajectory、/planning/status
       │    └─ /sim/world/markers、/planning/markers、/perception/markers
       └─ rviz2（sim_bringup/rviz/urban.rviz）

run_ros.sh
  └─ ros2 launch sim_bringup sim.launch.py
       ├─ robot_state_publisher + sim_vehicle_description/urdf
       ├─ sim_world（sim_core.world + dynamics + geometry）
       ├─ sim_perception（sim_core.perception）
       ├─ sim_planning（sim_core.route_planner + local_planner）
       ├─ sim_control（sim_core.controller）
       └─ rviz2（sim_bringup/rviz/sim.rviz + markers）

awsim_chain/scripts/run_chain_e2e.sh
  ├─ scripts/start_awsim.sh（AWSIM 本体，独立进程）
  ├─ scripts/run_chain.sh
  │    └─ ros2 launch awsim_chain awsim_chain.launch.py
  │         ├─ awsim_bridge（bridge_node.py）
  │         │    ├─ AWSIM 定位真值 → /sim/odom + TF
  │         │    └─ /sim/control → actuation_cmd + control_cmd + gear + emergency
  │         ├─ awsim_planning（lanelet_route.py + lane_follow_planner.py）
  │         │    ├─ 自研 Lanelet2 A*
  │         │    └─ /planning/trajectory + /planning/status
  │         └─ awsim_control（sim_core.controller.PurePursuitController）
  │              └─ /sim/control
  └─ tools/chain_monitor.py + tools/check_visual_bridge.py + tools/plot_chain_run.py

awsim_chain/scripts/run_chain_camera.sh
  ├─ scripts/start_awsim.sh（若没有现有 /clock）
  └─ ros2 launch awsim_chain awsim_chain.launch.py camera_view:=true
       ├─ awsim_bridge / awsim_planning / awsim_control
       └─ rviz2 -d awsim_chain/src/awsim_chain/rviz/awsim_camera.rviz
            ├─ 相机 Image
            └─ lanelet 地图 + 路线/轨迹/自车 + 自研信号/场景参与者 MarkerArray

AWSIM 进程内：
  awsim_planning ──results/awsim_visual_state.json──▶ AwsimChainBridge.dll
       ├─ 3D 交通灯（relationID → AWSIM.TrafficLight.SetBulbData）
       └─ 3D 车辆/行人 prefab（state → spawn/update/remove）

awsim_universe_chain/scripts/run_official_rviz.sh
  ├─ scripts/official_env.sh（CycloneDDS / domain 0 / 官方安装）
  ├─ tools/run_awsim.sh（外层官方 AWSIM 辅助启动，干净环境）
  └─ ros2 launch autoware_launch e2e_simulator.launch.xml
       ├─ official sensing / localization / perception / planning / control / vehicle interface
       └─ rviz2 -d autoware_launch/rviz/autoware.rviz
```

## 15. AWSIM 自建链路（`awsim_chain/`）

`awsim_chain/` 是**独立 colcon 工作区**，有自己的构建、环境（CycloneDDS +
domain 42）、配置和结果目录，不参与主工程 5 个包的 2D 环线构建。它用
自研 Lanelet2 A*、车道跟随、pure pursuit 控制器和自建 AWSIM I/O 桥与
AWSIM Labs v1.6.1 连通；不启动官方 Autoware 任务节点。机制、接口实测、
运行命令和限制见 [`awsim_chain/README.md`](../awsim_chain/README.md)。

### 15.1 根目录与配置

| 文件 | 作用 | 为什么需要 / 谁在用 | 关键内容 |
|---|---|---|---|
| `awsim_chain/README.md` | AWSIM 自建链路入口说明 | 第一次看这条链路的人：目标、与官方 demo 的边界、架构、接口实测、运行命令、结果和限制 | 起点 256 换道到 255、`255→493→279→282→381→225→228→451→136→3001047→3001077`、三信号/八个 actor、行人安全停止线、多 lanelet 相邻车道交通、后半程变道超车、AwsimChainBridge 严格 3D 同步、接口注意事项、运行步骤 |
| `awsim_chain/config/awsim_config.json` | 自建 AWSIM 场景配置 | 由 `start_awsim.sh` 传给 AWSIM；决定场景、自车起点、交通/时间倍率 | Shinjuku、默认 Lexus 自车位置、`useTraffic=false`、`timeScale=0.6` |
| `awsim_chain/config/cyclonedds.xml` | 两端共用的 CycloneDDS 配置 | 自建节点和 AWSIM 必须使用同一 DDS 配置；随链路自包含，不依赖用户家目录 | domain、网络接口/multicast 配置 |

### 15.2 脚本与工具

| 文件 | 作用 | 为什么需要 / 谁在用 | 关键内容 |
|---|---|---|---|
| `awsim_chain/scripts/awsim_env.sh` | 自建链路的 ROS 运行环境（被 source） | 给自建节点/工具提供主工程 `sim_core`、`sim_msgs`、Autoware 接口消息和 Lanelet2 扩展；设置 domain 42 和 CycloneDDS | 与主工程 `scripts/env.sh` 的隔离差异、ROS_HOME/日志/缓存目录、`AWSIM_CHAIN_VISUAL_STATE`/`AWSIM_CHAIN_ACTOR_SCHEDULE` |
| `awsim_chain/scripts/build.sh` | 构建 `awsim_chain` 工作区 | 开发者在主工程（2D）构建之外单独构建 AWSIM 链；避免把外层 Autoware 依赖混进主工程 | source 三层 underlay、`colcon build --symlink-install` |
| `awsim_chain/scripts/start_awsim.sh` | 启动 AWSIM 本体 | 用户/端到端脚本启动 3D 仿真；必须清掉 ROS 库环境，避免 AWSIM 的 ROS2 For Unity 被系统库顶掉 | `env -u LD_LIBRARY_PATH/AMENT_PREFIX_PATH...`、config FIFO 延迟自动加载、CycloneDDS、无 NVIDIA 时 lavapipe 回退 |
| `awsim_chain/scripts/run_chain.sh` | 启动自建 4 节点 | 交互运行入口；不启动 AWSIM、不启动官方 Autoware | source `awsim_env.sh` 后 `ros2 launch awsim_chain awsim_chain.launch.py`；启动前清空 actor 触发时间表 |
| `awsim_chain/scripts/run_chain_camera.sh` | 自建链路 + RViz 相机/地图显示 | 一条命令让 AWSIM、自研 4 节点和 RViz 预览同时运行；相机和地图只用于观察，不进入感知 | 复用已有 `/clock` 或启动 AWSIM（自动重试 ROS 初始化竞态），`camera_view:=true`，Ctrl+C 清理 |
| `awsim_chain/scripts/run_chain_e2e.sh` | 自建链路端到端验收 | 一次完成启动 AWSIM、启动自建节点、监视目标到达、生成 CSV/图、检查视觉桥与目标级感知、清理进程；本机复现结果用 | 进程/超时清理、日志落盘、失败时打印原因 |
| `awsim_chain/tools/chain_monitor.py` | 链路验收器 | 同时读取 `/planning/status` 和 AWSIM 定位真值，防止只看一个话题误判；输出 `CHAIN_RESULT` 和轨迹 CSV | 目标到达/停稳检查、位移检查、CSV 字段、超时 |
| `awsim_chain/tools/check_visual_bridge.py` | Visual bridge 严格同步检查 | 端到端验收时比较 `chain.log` 与 Unity 日志：路线信号状态序列、actor spawn/remove 集合必须一致，防止只验收“车到了”而 3D 场景不同步 | 解析两段日志、校验路线信号（当前 1489/1514/1530）状态序列、校验 actor 集合 |
| `awsim_chain/tools/check_perception.py` | 目标级感知验收 | 检查链路日志中的感知初始化、两名横道行人被跟踪和行人让行行为 | `perception tracks`、`YIELD_PEDESTRIAN`、`PERCEPTION_CHECK` |
| `awsim_chain/tools/plot_chain_run.py` | 运行结果 2D 可视化 | 把 Lanelet 边界、计划路径、AWSIM 实际轨迹和终点误差画到一张图；在抓不到 Unity Vulkan 窗口时作为可复现证据 | 全路线/局部放大、Lanelet 标签、摘要标题、等比例坐标 |

### 15.3 ROS 2 包 `src/awsim_chain`

包元数据与启动：

| 文件 | 作用 | 为什么需要 / 谁在用 | 关键内容 |
|---|---|---|---|
| `awsim_chain/src/awsim_chain/package.xml` | `awsim_chain` 包清单 | colcon/ament 发现包和依赖；运行时消息/地图库依赖都登记在这里 | `sim_core`、`sim_msgs`、`autoware_control_msgs`、`autoware_vehicle_msgs`、`tier4_vehicle_msgs`、`tier4_simulation_msgs`、`autoware_perception_msgs`、`visualization_msgs`、Lanelet2 |
| `awsim_chain/src/awsim_chain/setup.py` | ament_python 安装/入口定义 | 安装四个可执行节点、YAML、launch 和 RViz 相机配置 | `awsim_bridge`/`awsim_planning`/`awsim_actor_visual`/`awsim_control`；`rviz/awsim_camera.rviz` |
| `awsim_chain/src/awsim_chain/setup.cfg` | 脚本安装目录配置 | ament_python 把 console scripts 装到包可执行目录 | `lib/awsim_chain` |
| `awsim_chain/src/awsim_chain/resource/awsim_chain` | ament 资源标记 | 让 `ros2 launch`/`get_package_share_directory` 能找到包 | 空资源标记文件 |
| `awsim_chain/src/awsim_chain/launch/awsim_chain.launch.py` | 自建链路 launch | 启动 bridge/planning/actor_visual/control 四节点；`camera_view:=true` 时额外启动 RViz 相机 + 地图观察；不出现任何官方 Autoware 任务节点 | 参数：配置、车辆几何、仿真时间、camera_view；actor_visual 使用 wall timer + /clock，RViz 使用仿真时间 |
| `awsim_chain/src/awsim_chain/rviz/awsim_camera.rviz` | RViz 相机 + 地图/信号/场景参与者/感知框配置 | 用户想同时观察 AWSIM 相机和自研规划状态时使用；只做可视化，不给规划/感知提供数据 | Image display（BEST_EFFORT） + MarkerArray display：地图、路线、感知框、信号灯、车辆/行人 |
| `awsim_chain/src/awsim_chain/config/awsim_chain.yaml` | 链路业务配置 | 地图/路线/lanelet ID、A*/平滑/速度/停车参数、控制器参数、自研信号相位与场景参与者、目标级感知、超车窗口、visual bridge 开关、AWSIM 接口与踏板标定 | 起终点 lanelet、MGRS 原点、接口话题名、增益/限幅、信号相位、actor 触发、`sensor`、`path_lanelets`、`signal_red_clear_s`、`overtake`、`visual_bridge.actor_update_period_s` |

实现模块：

| 文件 | 作用 | 为什么需要 / 谁在用 | 关键内容 |
|---|---|---|---|
| `awsim_chain/src/awsim_chain/awsim_chain/__init__.py` | 包初始化 | Python 包元数据/版本 | 版本号 |
| `awsim_chain/src/awsim_chain/awsim_chain/config.py` | 链路配置 dataclass 与校验 | 把 YAML 变成强类型配置；复用 `sim_core.scenario` 的控制器/仿真参数定义，避免复制 | Map/Route/LaneFollow/AwsimIo 配置、未知字段校验、文件存在性检查 |
| `awsim_chain/src/awsim_chain/awsim_chain/lanelet_route.py` | Lanelet2 地图加载 + 自研 A* + ReferencePath + 起点换道 + 后半程超车 | 把真实 lanelet 图接到自研规划器；只复用 Lanelet2/RoutingGraph 的文件与后继/相邻查询，不调用 Autoware mission planner | MGRS 投影、后继边 A*、路径裁剪/重采样/平滑、逐 lanelet 地图限速、起点换道、按配置窗口借右侧相邻 lanelet 并返回 |
| `awsim_chain/src/awsim_chain/awsim_chain/lane_follow_planner.py` | 车道跟随局部规划 | 在 lanelet ReferencePath 上做进度、反向减速、终点停车和 30m 前视轨迹；它不处理行人/横道/换道 | `DRIVE`/`STOP_GOAL`/`GOAL_REACHED`、速度包络、轨迹点 |
| `awsim_chain/src/awsim_chain/awsim_chain/map_markers.py` | Lanelet 地图与路线 Marker 生成 | 只给 RViz 提供 Shinjuku lanelet 边界/中心线、路线高亮、A* 路线、局部轨迹和自车标记；不改变规划 | `/awsim_chain/map_markers`、`/awsim_chain/planning_markers` |
| `awsim_chain/src/awsim_chain/awsim_chain/traffic_signals.py` | 自研交通信号相位与地图停止线 | 从路线 lanelet 读取 `AutowareTrafficLight` 停止线/灯位，按自研周期产生红黄绿和停车约束；不接相机/AWSIM V2I | `SignalScheduler`、`/awsim_chain/signal_markers`、红灯停车、`SELF-DEV` 标签 |
| `awsim_chain/src/awsim_chain/awsim_chain/scenario_actors.py` | 自研车辆/行人场景参与者 | 按自研触发条件生成横穿/过街事件；车辆可沿多 lanelet 中心线继续行驶；向目标级感知提供活动 actor 世界状态，并按感知到的 ID 过滤让行约束 | `ActorManager`、多 lanelet 中心线跟随/航向、`signal_red_clear_s`、`object_states`、按 `visible_actor_ids` 过滤的横道让行约束、稳定 id/有限 lifetime 的 `/awsim_chain/actor_markers`、DummyObject fallback |
| `awsim_chain/src/awsim_chain/awsim_chain/visual_bridge.py` | 自研场景 → Unity 状态文件 | 把 RViz 使用的同一份信号相位/actor 位姿和高程原子写入 JSON，供 AWSIM 内 `AwsimChainBridge` 重放；不涉及感知 | 版本/序号/wall_time、信号状态/灯位、活动 actor 的 id/kind/x/y/z/yaw/尺寸 |
| `awsim_chain/src/awsim_chain/awsim_chain/actor_schedule.py` | 规划 → 可视化的触发时间表 | 传递 actor id 和 spawn_time；由独立进程追平可视状态，避免丢失 10Hz 触发 | 原子写入、累计触发 entries、容错读取 |
| `awsim_chain/src/awsim_chain/awsim_chain/actor_visual_node.py` | 独立 actor 高频可视化节点 | 读取触发时间表，以 100Hz wall timer 从同一份 ActorManager 路径取位姿，发布 marker 并写桥状态；避免规划进程/GIL 限制可视化刷新 | actor markers、视觉桥 JSON、最新 /clock 的 sim_time、wall timer、独立进程 |
| `awsim_chain/src/awsim_chain/awsim_chain/control_node.py` | 自研控制 ROS 节点 | 读取自研轨迹 + AWSIM 位姿，调用主工程 `PurePursuitController`，发布内部 `/sim/control` | 50Hz 定时、odom/trajectory 订阅、命令发布 |
| `awsim_chain/src/awsim_chain/awsim_chain/bridge_node.py` | 自建 AWSIM I/O 桥 | 上行转发 AWSIM 定位真值；下行把自研控制变成 AWSIM 实际接受的接口组合：actuation 油门/制动 + control_cmd 转向 + gear/emergency | BEST_EFFORT 定位订阅、TF、QoS、超时制动、踏板/转角映射 |
| `awsim_chain/src/awsim_chain/awsim_chain/planning_node.py` | 自研规划 ROS 节点 | 启动时规划路线；运行时 10Hz 发布 `/planning/trajectory`、`/planning/status`，驱动自研信号相位/场景参与者，更新目标级感知并写 actor 触发时间表 | A* 结果日志、信号/行为切换日志、地图限速、感知跟踪日志、actor 触发时间表、信号/规划/感知 Marker |
| `awsim_chain/src/awsim_chain/awsim_chain/perception_markers.py` | 目标级感知 Marker | 在 RViz 中显示感知框、目标 ID 和置信度，与场景真值 actor 区分 | `/awsim_chain/perception_markers`、紫色框、文本标签 |
| `awsim_chain/src/awsim_chain/awsim_chain/conversions.py` | 本链路 ROS 消息转换 | 轨迹/控制/odom/TF 在自有的 numpy dataclass 与 ROS 消息间转换；复用主工程消息但保持链内自包含 | `trajectory_to/from_msg`、四元数、`ControlCommand` 转换 |

### 15.4 生成结果（`awsim_chain/results/`）

以下由 `run_chain_e2e.sh` 或 node 运行产生，不手工编辑；测试不把它们当
源文件登记：

| 文件 | 作用 | 为什么需要 / 谁在用 | 关键内容 |
|---|---|---|---|
| `awsim_chain/results/awsim_trace.csv` | AWSIM 定位真值轨迹 | 画图、定量复核、后续离线分析 | sim_time/x/y/z/yaw/velocity/behavior/progress |
| `awsim_chain/results/awsim_chain_trace.png` | 计划路径与 AWSIM 实际轨迹对照图 | 文档和演示；证明自车确实沿自研路线到达目标 | 全路线 + 右转放大 + 终点误差摘要 |
| `awsim_chain/results/awsim_map_rviz.png` | RViz 相机 + Lanelet 地图/路线/自车预览截图 | 说明 `awsim_camera.rviz` 除了 Image 之外还会显示自研地图 Marker | Image 面板 + lanelet 边界/中心线 + A* 路线 + 自车箭头 |
| `awsim_chain/results/chain_monitor.log` | 链路监视器输出 | 目标到达/停稳的主要验收证据 | 行为变化、进度、`CHAIN_RESULT` JSON |
| `awsim_chain/results/chain.log` | 自建节点 launch 日志 | 复核节点启动、A* 路线、动作切换 | bridge/planning/control 日志 |
| `awsim_chain/results/awsim_start.log` | AWSIM 启动脚本输出 | 复核使用的配置、DDS 环境、软件渲染回退 | 启动命令与日志路径 |
| `awsim_chain/results/awsim_unity.log` | AWSIM Unity 原始日志 | 排查渲染/传感器/接口问题；本机无 GPU 时含大量相机/渲染异常；桥接安装后还记录 3D 同步 | `ROS2 version...`、`Loading scene Shinjuku`、渲染警告、`[AwsimChainBridge] signal/spawn/remove` |
| `awsim_chain/results/chain_e2e_console.log` | 本次端到端控制台输出 | 快速查看一键运行最终 PASS/FAIL | 面向人的收尾信息 |

注意：官方 Autoware Universe + RViz 链路见第 16 节；这些 AWSIM 模式不改变
2D 城市路网的默认入口和 pytest 回归（当前 10 项）。

### 15.5 AWSIM 侧严格视觉桥（`awsim_chain/unity_bridge/`）

| 文件 | 作用 | 为什么需要 / 谁在用 | 关键内容 |
|---|---|---|---|
| `awsim_chain/unity_bridge/README.md` | 桥接协议与维护说明 | 解释 strict 同步如何工作、如何安装/回滚、怎么重新编译 | 数据流、安装/卸载、验证日志、边界 |
| `awsim_chain/unity_bridge/src/Bootstrap.cs` | Unity 侧桥接实现 | 加载到 AWSIM 内，读取 `awsim_visual_state.json`，设置 3D 灯色并按 state 创建/更新/销毁车辆行人；这是 RViz 与 AWSIM 严格一致的关键 | 反射访问 AWSIM 类型、`TrafficLight.SetBulbData`、`relationID` 映射、actor prefab 与 lanelet 高程/可见几何落地、stale 清理 |
| `awsim_chain/unity_bridge/build.sh` | 重新编译桥 DLL | 修改 C# 后需要用 Roslyn 重新产出 Unity managed DLL | 引用 AWSIM `Managed/` 的 mscorlib/System/UnityEngine；输出 `build/AwsimChainBridge.dll` |
| `awsim_chain/unity_bridge/install.sh` | 安装/卸载桥 | 把 DLL/配置写入 AWSIM，并备份/追加/恢复两个 Unity 注册 JSON；可回滚 | `Managed/AwsimChainBridge.dll`、`ScriptingAssemblies.json`、`RuntimeInitializeOnLoads.json`、`.awsim_chain_bridge_backup` |
| `awsim_chain/unity_bridge/build/AwsimChainBridge.dll` | 已构建的桥接 DLL | 用户无需本机 C# 工具链即可安装；`install.sh` 复制的产物 | 基于本次 `Bootstrap.cs` 编译，需与 AWSIM v1.6.1 配套 |

## 16. AWSIM + Autoware Universe + RViz（官方链路，`awsim_universe_chain/`）

这是另一种 AWSIM 运行模式：直接使用外层官方 Autoware Core/Universe/Launch
的全栈和 RViz，不启动自研 `awsim_chain` 节点。它继续使用原有的
`nishishinjuku_autoware_map`；差异、完整命令、RViz 操作和已知限制见
[`awsim_universe_chain/README.md`](../awsim_universe_chain/README.md)。

| 文件 | 作用 | 为什么需要 / 谁在用 | 关键内容 |
|---|---|---|---|
| `awsim_universe_chain/README.md` | 官方 Universe + RViz 模式入口 | 说明它与自研链路的区别、官方启动参数、RViz 使用、GPU/环境限制 | 官方 e2e_simulator、CycloneDDS、2D Goal Pose、engage、预检命令 |
| `awsim_universe_chain/config/awsim_config.json` | 官方链路使用的 AWSIM 配置 | 由官方 `run_awsim.sh` 读取；确保使用 Shinjuku 和原有自车起点 | mapName、原始 egoPosition、useTraffic=true、timeScale=0.6 |
| `awsim_universe_chain/config/cyclonedds.xml` | 官方链路两端共用的 CycloneDDS 配置 | AWSIM 与官方 Autoware 必须同 DDS；自包含于本工作区 | domain、multicast、缓冲区 |
| `awsim_universe_chain/scripts/official_env.sh` | 官方链路环境（被 source） | 在用户终端或 wrapper 中切换到外层官方安装；设置 CycloneDDS/domain 0；避免误用 2D 的 FastDDS/domain 77 | `AUTOWARE_UNIVERSE_WS`、地图路径、`ROS_HOME/ROS_LOG_DIR` 重定向 |
| `awsim_universe_chain/scripts/run_official_rviz.sh` | 官方链路一键入口 | 启动 AWSIM、官方 `e2e_simulator`（含 RViz）、等待 `/clock`、Ctrl+C 清理；也支持 `--no-awsim` 与 `--check` | 预检、进程清理、官方 launch 参数、RViz 操作提示 |

运行时生成（未由 agent 沙箱全量验证；需要有 GPU 的桌面终端）：

- `awsim_universe_chain/results/official_preflight.log`：路径、官方包、地图、
  RViz 配置和 GPU 可见性预检结果；
- `awsim_universe_chain/results/rviz_standalone.log`：官方 `autoware.rviz`
  在本机沙箱单独打开的日志（有 dconf 只读告警，但窗口正常出现）；
- `awsim_universe_chain/results/awsim.log`：AWSIM 日志；
- `awsim_universe_chain/results/awsim_start.log`：AWSIM 启动器输出；
- `awsim_universe_chain/results/official_e2e_launch.log`：官方 launch 控制台；
- `awsim_universe_chain/.ros/`：本链路 ROS 日志。

> 当前 agent 沙箱看不到 `/dev/nvidia*`；已通过 `--check` 和官方
> `ros2 launch ... -s` 参数解析，但完整 GPU/TensorRT 感知链路需在用户的
> 桌面终端运行。外层官方 runbook（`tools/RUNBOOK_rosbag_awsim.md`）记录了
> 2026-11-22 的无 RViz 官方全链路实测结果。

## 17. 这份清单的维护规则

1. 新增/重命名/删除任何 `src/`、`docs/`、`scripts/`、`tools/`、`tests/` 或
   `awsim_chain/`、`awsim_universe_chain/` 下的源文件时，在同一提交里修改
   本文件；
2. 新文件的“为什么需要”必须写明上游输入、下游消费者和它解决的问题，不能只
   写文件名；
3. 结果文件由脚本生成，不要手工编辑数值；修改算法或场景后重新生成并在
   `docs/RESULTS.md` 记录；
4. 本表由测试自动检查覆盖情况；如果测试失败，先补表，再排查是否真的有
   文件没被登记。
