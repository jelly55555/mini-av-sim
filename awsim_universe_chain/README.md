# awsim_universe_chain — AWSIM + Autoware Universe + RViz（官方链路）

这个目录不是 `awsim_chain/` 的自研替代，而是另一条模式：

- **Autoware 侧**直接使用外层 workspace 的官方 `autoware_launch`
  `e2e_simulator.launch.xml`；
- **AWSIM 侧**直接使用 `awsim_labs_vehicle` + `awsim_labs_sensor_kit`
  和官方 `tools/run_awsim.sh`；
- **RViz** 使用官方 `autoware.rviz`（由 `e2e_simulator.launch.xml` 的
  `rviz:=true` 自动启动）；
- 地图继续用已有的 `nishishinjuku_autoware_map`，自车起点沿用原有 AWSIM
  配置，不新建地图、不修改地图投影。

`awsim_chain/` 的自研链路仍保留，用于轻量调试和对比；要官方
localization / perception / planning / control / vehicle interface 全栈和
RViz，就用本目录。

---

## 1. 链路结构

```text
AWSIM（Unity 3D / 车辆动力学校验）
  ├─ /clock
  ├─ /sensing/lidar/top/pointcloud_raw_ex
  ├─ /sensing/imu/..., /sensing/gnss/...（以及相机等）
  ├─ /vehicle/status/...
  └─ /awsim/ground_truth/localization/kinematic_state
            │
            ▼
官方 autoware_launch e2e_simulator.launch.xml
  ├─ sensing
  ├─ localization（NDT + EKF/GNSS）
  ├─ perception（LiDAR CenterPoint、traffic light 等）
  ├─ planning / scenario_planning
  ├─ control
  ├─ vehicle_interface（launch_vehicle_interface:=true）
  └─ rviz2（autoware.rviz，rviz:=true）
            │
            ▼
      AWSIM 的车辆被控制；RViz 显示同一 ROS 图里的数据
```

RViz 显示的是 **ROS 话题**，不是把 AWSIM 的 Unity 画面镜像进 RViz：

- `Map`：lanelet2/vector map、pointcloud map；
- `Sensing`：LiDAR 点云等传感器数据；
- `Localization`：定位位姿与 TF；
- `Perception`：检测/跟踪目标、交通灯等；
- `Planning`：路线、场景规划轨迹；
- `Control`：控制指令/状态；
- `System` / `Debug`：系统与调试项。

因此运行时同时开着两个窗口：

1. **AWSIM**：3D 街景、车辆、传感器效果；
2. **RViz**：地图、点云、定位、感知、规划、控制、诊断。

---

## 2. 开始之前

这台机器上的主要资源：

| 资源 | 位置 |
|---|---|
| Autoware Universe/Core/Launch 安装 | `/home/your-user/autoware_core_ws/install` |
| 地图（**继续使用原有地图**） | `/home/your-user/autoware_map/nishishinjuku_autoware_map` |
| AWSIM v1.6.1 | `/home/your-user/AWSIM/awsim_labs_v1.6.1/awsim_labs.x86_64` |
| 官方 AWSIM 启动封装 | `/home/your-user/autoware_core_ws/tools/run_awsim.sh` |
| 官方 RViz 配置 | `autoware_launch` 的 `rviz/autoware.rviz` |
| 感知模型 | `/home/your-user/autoware_data/ml_models` |

必须满足：

1. **在能访问 GPU 的桌面终端运行**：官方链路的 `perception:=true` 需要
   TensorRT/CUDA，AWSIM 的 LiDAR 也会用到 GPU。当前 agent 沙箱里
   `nvidia-smi` 看不到 GPU、也没有 `/dev/nvidia*`，所以只能做环境预检，
   不能替代你的桌面终端做完整验证；
2. 官方 `e2e_simulator.launch.xml` 依赖的 516 个包已安装；
3. 地图、AWSIM、`/home/your-user/autoware_data/ml_models` 已存在；
4. 本模式使用 **CycloneDDS + ROS_DOMAIN_ID=0**，与主工程 2D 的
   FastDDS/domain 77 以及自建 `awsim_chain` 的 domain 42 完全隔离。
   **不要**在本模式里 source `mini_av_sim/scripts/env.sh`。

---

## 3. 快速开始（一条命令）

```bash
cd /home/your-user/autoware_core_ws/mini_av_sim/awsim_universe_chain
bash scripts/run_official_rviz.sh
```

脚本会：

1. source 官方 Autoware 环境（CycloneDDS + domain 0）；
2. 用本目录的 `config/awsim_config.json` 启动 AWSIM；
3. 等到 AWSIM 发布 `/clock`；
4. 启动官方：
   `autoware_launch e2e_simulator.launch.xml`，并传入
   `vehicle_model:=awsim_labs_vehicle`、
   `sensor_model:=awsim_labs_sensor_kit`、
   `map_path:=/home/your-user/autoware_map/nishishinjuku_autoware_map`、
   `launch_vehicle_interface:=true`、`perception:=true`、`rviz:=true`。

RViz 会自动打开。AWSIM 窗口与 RViz 都起来后：

```bash
# 另一个终端。先使用同一官方环境，再切 AUTONOMOUS：
source /home/your-user/autoware_core_ws/mini_av_sim/awsim_universe_chain/scripts/official_env.sh
bash /home/your-user/autoware_core_ws/tools/engage.sh
```

注意：`engage.sh` 本身没有设置 RMW；上面先 source 了 `official_env.sh`，
所以它继承的是 CycloneDDS + domain 0。不要在没 source 官方环境的普通终端里
直接调用它。

其他用法：

```bash
bash scripts/run_official_rviz.sh --check      # 只做路径/环境预检
bash scripts/run_official_rviz.sh --no-awsim   # AWSIM 已在别的终端启动，复用它
```

启动脚本结束时（Ctrl+C）会自动关闭它启动的 AWSIM。需要无 RViz 的自动
验收，继续使用外层官方脚本
`/home/your-user/autoware_core_ws/tools/run_awsim_e2e.sh`。

---

## 4. 两个终端手动启动（与官方 runbook 等价）

### 终端 A：AWSIM

AWSIM 必须在干净环境启动，官方封装已处理 `LD_LIBRARY_PATH` 等变量：

```bash
# 默认使用 $HOME/awsim_config.json；本目录也有一份同样的 config。
bash /home/your-user/autoware_core_ws/tools/run_awsim.sh
```

如果想让 AWSIM 用本目录的配置：

```bash
AWSIM_CONFIG=/home/your-user/autoware_core_ws/mini_av_sim/awsim_universe_chain/config/awsim_config.json \
  bash /home/your-user/autoware_core_ws/tools/run_awsim.sh
```

等 AWSIM 窗口出现、地图加载完（约 10–20 s）后再继续。

### 终端 B：官方 Autoware Universe + RViz

```bash
source /home/your-user/autoware_core_ws/mini_av_sim/awsim_universe_chain/scripts/official_env.sh
ros2 daemon stop

ros2 launch autoware_launch e2e_simulator.launch.xml \
  vehicle_model:=awsim_labs_vehicle \
  sensor_model:=awsim_labs_sensor_kit \
  map_path:=/home/your-user/autoware_map/nishishinjuku_autoware_map \
  launch_vehicle_interface:=true \
  perception:=true \
  enable_all_modules_auto_mode:=true \
  rviz:=true
```

- `rviz:=true` 是官方默认值；这里显式写出，便于确认 RViz 一定启动。
- 也可以额外写 `rviz_config_name:=autoware.rviz`；默认就是这个官方配置。
- **不要加** `rviz:=false`（那是 headless 验收脚本的用法）。
- `launch_vehicle_interface:=true` 很重要：否则 planning/control 命令不会
  通过车辆接口送到 AWSIM。
- `perception:=true` 很重要：当前 behavior planner 依赖感知对象话题；关掉
  感知会让行为规划卡在等待对象，生成不出轨迹。
- `map_path` 必须是绝对路径；这里用的就是**原有 Nishishinjuku 地图**。

---

## 5. 在 RViz 里怎么让车动起来

官方 `e2e_simulator` 启动后，节点和地图加载需要时间（第一次 TensorRT
建 engine 还可能更久）。等 RViz 里地图、点云、定位/车辆出现后：

1. 在 RViz 工具栏点 **2D Goal Pose**，在车道中心线上选一个 100–200 m
   外的目标；
2. 等 `/planning/mission_planning/route` 和
   `/planning/scenario_planning/trajectory` 出现（路线约 12 s 后才发布，
   不要看到几秒没动静就判失败）；
3. 用同环境的终端切 AUTONOMOUS：

   ```bash
   source /home/your-user/autoware_core_ws/mini_av_sim/awsim_universe_chain/scripts/official_env.sh
   bash /home/your-user/autoware_core_ws/tools/engage.sh
   ```

   启动前 30–60 s 诊断未收敛时切换失败是正常现象；`engage.sh` 会自动重试；
4. 车辆开始在 AWSIM 里行驶，RViz 同时显示规划/轨迹/控制等状态。

不想在 RViz 里手点目标时，可以用官方工具在终端里按当前位置自动选前方
车道并设置路线：

```bash
source /home/your-user/autoware_core_ws/mini_av_sim/awsim_universe_chain/scripts/official_env.sh
python3 /home/your-user/autoware_core_ws/tools/plan_route_ahead.py 60 160
bash /home/your-user/autoware_core_ws/tools/engage.sh
```

### 定位没有自动初始化时

`e2e` 模式会等车辆停稳后使用 GNSS 自动初始化。如果长时间没有定位：

```bash
source /home/your-user/autoware_core_ws/mini_av_sim/awsim_universe_chain/scripts/official_env.sh
ros2 service call /api/localization/initialize \
  autoware_adapi_v1_msgs/srv/InitializeLocalization "{pose: []}"
```

RViz 里也可以点 **2D Pose Estimate**。

---

## 6. 为什么使用原有地图没问题

本模式使用的就是：

```text
/home/your-user/autoware_map/nishishinjuku_autoware_map/
  ├─ lanelet2_map.osm
  └─ pointcloud_map.pcd
```

这个地图没有 `map_projector_info.yaml`，但本机这版 Autoware 的
`map_projection_loader` 有 backward-compat 兜底，会从 lanelet2 推断 MGRS，
能正常加载。官方 runbook 也按这个地图跑通了链路：

- AWSIM 默认自车位置在 `x≈81382.75, y≈49918.79`；
- AWSIM 侧 `awsim_labs_vehicle` / `awsim_labs_sensor_kit` 与该地图匹配。

不需要重建地图，也不要把地图改成 mini_av_sim 的 2D 环形道路。

---

## 7. 和自建 `awsim_chain/` 的区别

| 项目 | `awsim_chain/` | 本目录 `awsim_universe_chain/` |
|---|---|---|
| 启动入口 | 自研 `awsim_chain.launch.py` | 官方 `autoware_launch e2e_simulator.launch.xml` |
| 规划/控制 | 自研 Lanelet2 A* + pure pursuit | 官方 Universe planning/control（MPC 等） |
| 感知/定位 | 未接入；使用 AWSIM 定位真值 | 官方 sensing（LiDAR 等）+ 感知 + NDT/EKF/GNSS |
| 车辆接口 | 自研 bridge | 官方 `launch_vehicle_interface` / `raw_vehicle_cmd_converter` 链路 |
| RViz | 本版无官方 RViz 插件数据 | **官方 `autoware.rviz` 自动启动** |
| DDS / domain | CycloneDDS + 42 | CycloneDDS + 0 |
| 运行依赖 | 本机无 GPU 的软件 Vulkan 也能做基本验证 | **需要 GPU/TensorRT/感知模型与 AWSIM LiDAR** |
| 地图 | 原有 Nishishinjuku | **同样是原有 Nishishinjuku** |

两条链路不能同时占用同一个 AWSIM 进程；切换前先关掉当前模式。

---

## 8. 环境、预检与已知限制

已验证（本机 agent 沙箱内）：

```bash
bash scripts/run_official_rviz.sh --check
# 预检通过
ros2 launch autoware_launch e2e_simulator.launch.xml -s
# 官方 launch 参数解析正常
# 官方 autoware.rviz 可单独打开（窗口出现；沙箱内仅有 dconf 只读警告）
timeout 25 rviz2 -d \
  "$(ros2 pkg prefix autoware_launch)/share/autoware_launch/rviz/autoware.rviz"
```

预检与官方 RViz 启动测试的原始日志：

- [`results/official_preflight.log`](results/official_preflight.log)
- [`results/rviz_standalone.log`](results/rviz_standalone.log)

未能由 agent 沙箱完成：

- `nvidia-smi` 看不到 GPU、没有 `/dev/nvidia*`，因此无法在本沙箱内验证
  TensorRT 感知和完整 AWSIM LiDAR 链路；
- 完整官方链路需要你在带 GPU 的桌面终端运行。本机官方 runbook
  （`/home/your-user/autoware_core_ws/tools/RUNBOOK_rosbag_awsim.md`）记录了
  2026-11-22 的无 RViz 全链路实测结果（感知开启、166 节点、车辆速度从
  0.23 到 2.90 m/s、30 s 位移 32.90 m）。

已知注意事项（详见官方 runbook）：

1. AWSIM 必须在不带 ROS 库环境的子进程中启动；不要直接在当前已 source
   Autoware 的终端里运行裸二进制，使用 `tools/run_awsim.sh`；
2. 两边必须使用同一 DDS（CycloneDDS）和同一 domain；
3. 必须同时设置 `launch_vehicle_interface:=true` 与 `perception:=true`；
4. `enable_all_modules_auto_mode:=true` 要保留（官方 e2e launch 已默认）；
5. e2e 启动时关闭感知会让行为规划等待对象、无法生成路径；
6. 第一次建 TensorRT engine 会慢几分钟，之后有缓存；
7. `$HOME/.ros` 在受限环境中可能不可写；本目录的 `official_env.sh` 已把
   `ROS_HOME/ROS_LOG_DIR` 重定向到 `awsim_universe_chain/.ros`。

官方完整 runbook：
[`/home/your-user/autoware_core_ws/tools/RUNBOOK_rosbag_awsim.md`](/home/your-user/autoware_core_ws/tools/RUNBOOK_rosbag_awsim.md)

文件用途见主工程
[`docs/FILES.md`](/home/your-user/autoware_core_ws/mini_av_sim/docs/FILES.md)
第 16 节。
