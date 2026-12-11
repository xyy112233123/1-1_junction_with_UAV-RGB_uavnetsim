# CCSP ↔ UavNetSim 联合仿真操作教程

已接入原 `junction-comm` 多车协同循环：车辆状态、无人机图像观测、信号状态、控制指令及应用 ACK 均经过 UavNetSim 的 Greedy 路由、CSMA/CA 和在线 Sionna RT。车辆状态现在同时发往 RSU 和无人机；无人机保存收到的车辆状态并向车辆回传 `vehicle.state.ack`，RSU 继续负责原有协调策略。TCP 负责传递消息载荷，只有无线仿真判定送达后才向应用投递；故障时停止，不直接放行。

独立的无人机悬停 RGB 逐车测速入口见 [HOVER_SPEED.md](HOVER_SPEED.md)，包含 YOLO + ByteTrack、路面标定、视频和误差评估。

## 1. 工作区、环境与 Git

- UavNetSim 源码：`/ssd/xyy/for_uavnetsim/UavNetSim`，分支 `feature/ccsp-bridge`。
- 网络进程环境：`/ssd/xyy/for_uavnetsim/.venv`，Python 3.12；它不是 conda 环境。
- CCSP 进程环境：`/home/xyy/miniconda3/envs/carlaAir`，Python 3.10 conda 环境。
- `for_carla/custom_maps/ccsp/integrations/uavnetsim` 是指向本目录的符号链接。
- `for_carla` 根目录不是有效 Git 仓库。此次修改的 `j353_cooperative.py`、`junction353_comm_count.py` 以 [补丁](patches/cooperative.patch) 和前后文件 SHA256 保存在本仓库。没有改动 `j353_network.py` 或原控制策略。

本机已安装接入补丁。检查安装状态：

```bash
cd /ssd/xyy/for_uavnetsim/UavNetSim
python3 integrations/ccsp/install_cooperative.py --check
```

在相同基线的 CCSP 副本上安装时去掉 `--check`。文件与基线不一致会拒绝覆盖，需要人工合并。适配器、导出器、补丁和精简验收记录随 Git 保存；`artifacts/` 中的大网格、图像、日志被忽略，可从原 CCSP 数据重新生成。

## 2. CCSP 无线场景

本机已导出：`artifacts/ccsp-scene/scene.xml`。覆盖路口中心周围 800 × 800 m，116 个网格、2,356,925 个三角面。

重新导出时指定新的输出目录：

```bash
cd /ssd/xyy/for_uavnetsim/UavNetSim
../.venv/bin/python integrations/ccsp/export_scene.py --output artifacts/my-ccsp-scene
../.venv/bin/python integrations/ccsp/validate_geometry.py --scene artifacts/my-ccsp-scene
```

输入为 CCSP 原始 3D Tiles、Cesium 地理原点和重建 Asphalt 网格。导出保留瓦片变换与 glTF 坐标轴变换，CARLA 到无线坐标使用：

```text
radio_x = carla_x - origin_x
radio_y = origin_y - carla_y
radio_z = carla_z
origin = [-316.82090759277344, 448.3212242126465, 0]
```

原点随 `--radius` 改变，由 `ccsp_manifest.json` 自动读取。验证脚本抽查路口中心和四个进口车道的路面高度；它不验证每栋建筑，也不属于独立测绘标定。

**材料均假设为 ITU concrete，包括道路；未实测介电参数、天线、发射功率或路径损耗。** 原始摄影测量网格可能有孔洞；不添加虚构的完整地面。当前场景的 `scene.json` 仅提供范围元数据，只有 online 射线追踪使用这些完整网格，不可将其当作已包含建筑的 A2A 简化模型。

## 3. 启动三车＋无人机完整实验

终端一启动专用空闲场景：

```bash
cd /ssd/xyy/for_carla
./run_ccsp_carlaair.sh headless
```

等待场景初始化后，终端二运行：

```bash
cd /ssd/xyy/for_carla
./run_ccsp_carlaair.sh junction-comm \
  --traffic --traffic-count 3 \
  --comm-backend uavnetsim \
  --comm-scene /ssd/xyy/for_uavnetsim/UavNetSim/artifacts/ccsp-scene/scene.xml \
  --comm-samples 1000 --duration 180 \
  --out /ssd/xyy/for_uavnetsim/UavNetSim/artifacts/my-ccsp-cooperative-01
```

每次使用新的输出目录。该入口会让无人机飞到路口上方，启动交通流、图像计数及协同通信，结束后清理车辆、恢复信号设置和世界时钟，并执行返航。需要网页画面时增加原有 `--preview` 参数。完成后在终端一按 Ctrl+C 关闭场景。

默认 `--comm-backend application` 仍可运行原应用层基线。无线模式不能同时设置应用层 `--comm-delay-ms` 或 `--comm-loss`，也不能与另一个 tick 控制者并行运行。`--comm-passive` 可关闭车辆调速和信号配时操作用于对照。

`--duration` 是墙钟时间，包含准备时间，不是仿真秒数。射线追踪较慢：通信线程每次推进 CARLA 50 ms，再完成对应网络计算。工作进程会自动使用 UavNetSim 的 `.venv`，无需同时激活两个环境。本次完整验收使用 1000 samples/source、最大反射深度 2；增加采样数会增加耗时。

## 4. 节点和运行边界

- 从同一 CARLA snapshot 读取车辆与注册的 AirSim 无人机；车辆天线取 actor z + 1.5 m，无人机取 z + 0.3 m。
- RSU 和信号控制器为两个虚拟固定无线节点，位置相对路口中心分别为 `[35,35,6]`、`[25,-25,6]` m；不是对实物设备位置的测量。
- 车辆动态加入/退出；离场节点编号不重用，未完成的相关报文标记 `node_departed`。新节点仍需要通过路由 Hello 建立邻居关系。
- 网络接口上限为 64 个活动节点、256 个累计节点身份、100000 条提交消息。原交通流仍最多 50 车；达到会话上限应结束后重启实验。**实测规模为 3 辆活动车，尚未验证 50 车性能或长时间稳定性。**
- 节点越出导出范围、时钟倒退、工作进程故障均明确停止；不采用另一种链路直接投递。
- 禁用了外部节点自主移动、随机业务和飞行能耗；仍保留原 PHY 发射能量扣减，不代表已建立车辆/无人机真实能耗模型。
- 退出恢复世界设置、TrafficManager 异步模式和受控参数。强制杀进程无法保证执行清理，应重启专用场景。

## 5. 读取结果

完整实验输出目录中：

| 文件 | 内容 |
| --- | --- |
| `report.json` | 图像、车流和 `communication_network` 协同/无线指标 |
| `communication.jsonl` | 应用发送、无线提交、无线结果和实际应用投递 |
| `uavnetsim_worker.log` | 工作进程诊断 |
| `messages.jsonl` | 原单向遥测流，未替换为无线网络 |

`communication_network.application_acks` 查看车辆调速、信号配时和无人机任务的执行回执；`network_metrics` 查看网络层数据包统计。广播会为每个接收节点生成一份数据包，因此应用发送次数与网络生成数量不同。

`network_result.ccsp_sim_time_s` 是无线送达时间；`delivered.sim_time_s` 是应用投递时间，后者受 50 ms 步长影响且再次检查 TTL。底层送达率不等于应用送达率。`network_pending_at_shutdown` 表示结束时尚未完成的网络报文，关闭会话不会补投递它们。

当前记录：[验收说明](ACCEPTANCE.md)、[第二阶段机器可读记录](stage2_acceptance.json)。这些指标证明接入有效，不能作为实测无线传播预测精度或控制收益的结论。

## 6. 重复验收与旧双节点入口

在专用空闲场景中验证真实车辆进入、退出和补车（不生成伪造图像观测）：

```bash
cd /ssd/xyy/for_uavnetsim/UavNetSim
/home/xyy/miniconda3/envs/carlaAir/bin/python integrations/ccsp/cooperative_acceptance.py \
  --scene artifacts/ccsp-scene/scene.xml --output artifacts/my-membership-01
```

断链对照：在第 3 节完整命令中增加 `--comm-tx-power-w 0`，使用新的输出目录，预期应用投递和执行回执均为 0。

独立双节点接口实验仍保留，无需启动 CARLA：

```bash
/home/xyy/miniconda3/envs/carlaAir/bin/python integrations/ccsp/run_bridge.py \
  --channel online --output artifacts/my-two-node-01
```

该旧入口默认使用示例无线场景，发送 5 条 `uav.notice` 并等待车辆 ACK；不修改车辆控制。旧 `live_acceptance.py` 同样默认使用示例几何，只验证一车一无人机的位置/时钟接口。它们不能替代第 3 节的 CCSP 地图实验。

代码测试：

```bash
../.venv/bin/python -m pytest -q
/home/xyy/miniconda3/envs/carlaAir/bin/python -m unittest discover \
  -s /ssd/xyy/for_carla/custom_maps/ccsp/scripts -p test_j353_network.py
```

下一步研究应在固定交通需求和随机种子下比较基线/无线/失联，再增加车辆规模；材料标定和多随机种子统计应独立进行。

## 7. 批量对照和扩容

使用 [通信对照与扩容教程](BENCHMARK.md) 在相同仿真时长、种子和交通配置下比较原应用后端、无线后端与零功率断链。工具会保存逐帧记录、自动汇总，并审计无线门控、TTL 和清理状态；这组通信基准不采集图像。

## 8. 固定轨迹重放与控制收益评估

已提供固定轨迹/报文重放，以及拒绝自动换路线或补车的固定需求闭环实验。完整命令、统计口径和本机结果见 [REPLAY.md](REPLAY.md)。本轮已排除输入车流差异并测得网络性能；控制实验未观察到通行数量或截断平均系统时间改善，不能仅凭 ACK 或停驶减少宣称收益。

## 9. 车辆直连无人机与回执重放

车辆每次采样将同一份 `vehicle.state` 单独发给 `rsu_353` 和 `drone_1`。无人机业务进程保存每辆车最新收到的状态，记录 `app_vehicle_state_received`，再向源车辆发送带 `ack_for` 原消息 ID 的 `vehicle.state.ack`。车辆收到回执后记录 `app_vehicle_state_ack_received` 和往返时延。`communication_network` 中的 `direct_state_sent`、`direct_state_received`、`direct_ack_received`、`direct_state_missing_ack` 与 `drone_vehicle_states` 可用于核对闭环。缺少 ACK 仅表示未完成确认，须查看网络结果及业务接收日志才能判断丢在哪一段。

在专用 CARLA 场景启动后，可用 [BENCHMARK.md](BENCHMARK.md) 的 `run_benchmark.py` 采集含 `radio_positions` 的逐帧记录，再生成离线 HTML：

```bash
python3 integrations/ccsp/visualize_direct.py \
  artifacts/my-benchmark-01/3cars-seed353-uavnetsim \
  --output artifacts/my-direct-replay.html
```

打开 `my-direct-replay.html`，可逐帧播放、筛选车辆和点击报文查看完整状态载荷。表格分别列出车→机业务延迟、车辆收到 ACK 的往返延迟、状态和 ACK 的无线结果。既有阶段 3/4 记录生成于直连功能之前，页面会显示 0 条直连状态；需要重新采集才能观察新闭环。
