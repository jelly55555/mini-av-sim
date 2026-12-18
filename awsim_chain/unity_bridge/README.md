# AWSIM 侧严格视觉桥（`AwsimChainBridge`）

这个目录把 RViz 中看到的自研场景状态**原样**同步到 AWSIM 的 Unity 3D 场景，
不是用 DummyObject 的 30s 生命周期做近似。

## 数据流

```text
awsim_planning（10Hz 触发/让行约束/信号相位）
  └─ 写 actor 触发时间表
       └─ awsim_actor_visual（独立进程，100Hz wall timer）
            └─ 写 results/awsim_visual_state.json
                 ├─ signals: id, state, stop line 对应灯位
                 └─ actors:  id, kind, x, y, z, yaw, 尺寸（当前只有活动 actor）
                      └─ AwsimChainBridge.dll（AWSIM 内）
                           ├─ 按 TrafficLightLaneletID.relationID 找到 3D 灯头
                           │    └─ 调 TrafficLight.SetBulbData() 设置红/黄/绿
                           └─ Instantiate 车辆/行人 prefab
                                └─ 按同一 state 更新位姿；actor 结束立即销毁
```

- 信号相位来自 `awsim_chain` 的自研 `SignalScheduler`，不读取 AWSIM V2I
  或相机感知；桥接只是把同一份状态写进 3D 场景。
- 当前 Shinjuku 场景中：
  - signal `1489` 映射到 3 个 3D 灯头；
  - signal `1514` 映射到 3 个 3D 灯头；
  - signal `1530` 映射到 2 个 3D 灯头；
  - 映射依据是 AWSIM prefab 里的 `TrafficLightLaneletID.relationID`，
    不是按位置猜测。启动日志会打印
    `mapped relations=... traffic_lights=...` 和每个信号实际控制的灯头数。
- 只控制自研场景中建模的路线信号；其它路口的 AWSIM 信号不在自研场景
  状态里，桥接不会改动它们。
- 车辆/行人模型使用 AWSIM 自带的 RVIZNPC prefab；桥接在实例化后禁用
  prefab 上的脚本、Rigidbody 和碰撞体，避免它们自行移动或影响自车物理。
  位置、朝向、出现/消失时刻与 RViz marker 使用同一个 ActorManager 状态。
- actor 的 `z` 来自 ActorManager 按 lanelet 中心线插值的高程。桥接用
  `z - MGRS offset.z` 定位，并按 prefab 所有可见 Renderer 的最低点自动
  补偿根节点高度，使车轮/脚落在路面上；不再使用 RVIZNPCSpawner 的
  `ground + 1.33m` 根节点偏移，也不再用会击中立交/顶棚的向下 raycast
  决定高度。
- 若状态文件缺失或超过 5s 未更新，桥接会清空自研 3D actors，并把已控制
  的路线信号置红，避免链路退出后留下幽灵车辆/绿灯。
- 这是单向自研→AWSIM 的显示同步；自研规划/控制仍只读取 AWSIM 定位真值，
  不读取 Unity 内部状态或相机图像。

## 安装与回滚

安装只做两件事：向 AWSIM 的 `ScriptingAssemblies.json` /
`RuntimeInitializeOnLoads.json` 追加桥接条目，并复制 DLL 到 `Managed/`。
不会修改 `awsim_labs.x86_64`、`UnityPlayer.so`、`Assembly-CSharp.dll`
或 Unity 场景资产。

```bash
cd /home/your-user/autoware_core_ws/mini_av_sim/awsim_chain
bash unity_bridge/install.sh install
# 重启 AWSIM，然后运行 run_chain_camera.sh

# 回滚：
bash unity_bridge/install.sh uninstall
```

安装时会在 `awsim_labs_Data/.awsim_chain_bridge_backup/` 保存原始注册
JSON；卸载会恢复它们并删除桥 DLL 与桥配置文件。安装还会生成
`awsim_labs_Data/AwsimChainBridge.config.json`，把状态文件写到链路
`results/awsim_visual_state.json`（也可用 `AWSIM_CHAIN_VISUAL_STATE`
环境变量覆盖）。默认 AWSIM 目录可用 `AWSIM_LABS_DIR` 覆盖。

> 桥接默认启用时，`awsim_chain.yaml` 的
> `visual_bridge.publish_dummy_objects` 必须为 `false`，否则 AWSIM 自带的
> RVIZNPCSpawner 会和桥接同时创建一份“近似 actor”。如果卸载了桥接、
> 想回到旧模式，设置 `visual_bridge.enabled: false` 和
> `visual_bridge.publish_dummy_objects: true`。

## 重新编译

交付物已包含 `unity_bridge/build/AwsimChainBridge.dll`，日常不需要重编。
需要修改 C# 时，在带 .NET SDK（`DOTNET_ROOT` 或 PATH 中有 `dotnet`）和
AWSIM 安装目录的机器上运行：

```bash
AWSIM_LABS_DIR=/home/your-user/AWSIM/awsim_labs_v1.6.1 \
  bash unity_bridge/build.sh
```

本机验证使用 .NET SDK 8.0 的 Roslyn csc，直接引用 AWSIM `Managed/` 下的
Unity/Mono 程序集编译；目标是 Unity 2022.3 Mono 可加载的 managed DLL。
桥接代码全部通过反射访问 `AWSIM.*` 类型，所以不需要把 `Assembly-CSharp`
或其他 AWSIM 依赖链接进桥接 DLL。

## 验证要点

`awsim_unity.log` 中应出现：

```text
[AwsimChainBridge] bootstrap loaded
[AwsimChainBridge] mapped relations=105, traffic_lights=156
[AwsimChainBridge] first state received: seq=...
[AwsimChainBridge] signal 1489 -> red on 3 3D heads
[AwsimChainBridge] signal 1514 -> red on 3 3D heads
[AwsimChainBridge] signal 1530 -> red on 2 3D heads
[AwsimChainBridge] spawned actor signal_cross_car_1 (vehicle, z=41.295, lift=0.434)
[AwsimChainBridge] spawned actor signal_crosswalk_ped (pedestrian, z=41.218, lift=0.073)
[AwsimChainBridge] removed actor ...
[AwsimChainBridge] signal 1489 -> green on 3 3D heads
```

其中 `signal -> state` 应与 `chain.log` 的自研相位切换、`actor` 的
ADD/结束时刻对应，且不再依赖 DummyObject。

边界：

- 严格一致的范围是自研场景建模的对象（当前为三个路线信号、自研车辆/行人）。
- 车辆/行人的三维外观使用 AWSIM prefab，和 RViz 的方块/柱体 marker 不是
  同一种 mesh，但位姿、朝向、生命周期和 id 来自同一份状态。
- 状态文件由独立 `awsim_actor_visual` 节点以 wall timer 100Hz 更新；
  Unity 侧每 10ms 尝试读取（约每帧更新），仍不做外推；RViz marker 与
  桥接读取同一份最新状态。信号仅在状态变化时立即设置，并每 0.5s
  重新断言一次，避免高频反射设置占用渲染时间。
