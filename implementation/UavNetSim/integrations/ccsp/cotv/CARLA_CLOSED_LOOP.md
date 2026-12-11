# CCSP 353 真实 CARLA 无学习闭环

本阶段使用固定信号和 IDM，不接 PPO，也不做通信时延实验。进口车道沿用 45 m 视觉观测区、40 m CAV 选车区；低速目标 6 m/s。`run_carla.py` 是唯一的 `world.tick()` 所有者，必须独占一个没有车辆、没有其他同步客户端的 CCSP_Rebuilt 场景。它不启动 `hover_traffic.py` 或 Traffic Manager。车辆的转向来自原有 `RouteDriver` 的 LocalPlanner，纵向控制由同一个循环写入一次 `VehicleControl`。

## 数据边界

无人机 RGB 同步帧经原有 YOLO、视觉轨迹、速度估计和 `ObservationAdapter`，得到车道、距停止线、前车、净间距、速度及有效性。CAV 的自身位置广播在同一帧由模拟车辆采样，**只进入 `CAVAssociator`**；连续三帧唯一匹配才输出逻辑身份。重复身份、旧序号、过期、歧义、丢包或换轨会撤销关联。未验证的视觉轨迹为 `UNKNOWN`，不能被每车道选择器授予 CAV 控制会话。当前广播为显式 `ideal_instant_simulation_only`，尚未验证无线通信或时延。

受控 CAV 的目标加速度由视觉控制字段及固定信号状态生成。视觉命令每个物理 tick 只在身份仍有效、会话存在且图像年龄不超过 0.15 s 时使用。其余车辆及失效后的 CAV 使用 CARLA 状态算 IDM 回退，执行层还用真实前车间距和红灯制动距离施加紧急减速约束。CARLA 真值不进入视觉选车或 CAV 规则目标。过线释放需要车头越过静态停止线且车身所在 OpenDRIVE 连接 road/lane；然后下一个合格 CAV 才能接管车道会话。

## 运行顺序

在有 GPU 的宿主机终端启动场景：

```bash
cd /ssd/xyy/for_carla
./run_ccsp_carlaair.sh headless
```

在另一终端运行单车道（一辆 CAV、一辆 HDV）。默认在仿真第 5–6 秒屏蔽广播、第 7–8 秒屏蔽视觉发布，检验失效回退；红灯持续 12 秒后转绿。

```bash
cd /ssd/xyy/for_uavnetsim/UavNetSim/integrations/ccsp
/home/xyy/miniconda3/envs/carlaAir/bin/python -m cotv.run_carla --scenario single --seconds 60 --output /ssd/xyy/for_uavnetsim/UavNetSim/artifacts/cotv-single-001
```

只有 `audit.json` 的全部检查通过，再运行两车道、多 CAV（每车道一辆 HDV、两辆 CAV），验证释放后交接：

```bash
/home/xyy/miniconda3/envs/carlaAir/bin/python -m cotv.run_carla --scenario multi --seconds 90 --output /ssd/xyy/for_uavnetsim/UavNetSim/artifacts/cotv-multi-001
```

`frames.jsonl` 按物理 tick 记录灯态、每车控制模式/油门/刹车/方向、视觉观测、关联、选车事件、连接段确认及碰撞。`manifest.json` 记录车辆与清理状态。`audit.json` 检查真实选中和控制、红灯停车、无闯灯碰撞、过线释放、两种失效回退以及多车道交接。可对已有结果重新运行 `python -m cotv.audit_run RUN_DIRECTORY`。失败时保留日志；不要把回放测试当成实体闭环验收。

## 当前进度

2026-10-26：代码语法检查、10 项单元测试通过。历史录像 seed562 的五 CAV 回放共 3000 帧，确认关联 12411 轨迹帧；其中 5 帧缺少旧 `SPEED_SAMPLES.csv` 真值配对，事后检查这 5 帧最近的 CARLA 车辆均是所关联的 CAV。

首次实体连接因沙箱禁止本地 socket 而超时；在允许本地访问的执行环境中启动了 CCSP headless 场景。单车道第一次运行暴露了日志 tuple 键序列化问题，修复后 `artifacts/cotv-single-20261026-retry2/` 的 60 秒、1200 tick 验收通过：CAV 受控 272 tick，两车红灯停车、过线释放、失效回退、零碰撞。两车道第一次运行发现车辆在规划路线终点后继续加油，与静态场景发生碰撞；修复为终点制动并移除完成车辆。随后 `artifacts/cotv-multi-20261026-retry2/` 的 90 秒、1800 tick 验收通过：两条车道的四辆 CAV 均完成选中、控制、过线释放和交接，六辆车红灯停车，零碰撞、清理无错误。`audit.json` 的全部检查均为 true。此结果限于低速、固定信号、同进程理想广播和两条直行车道。PPO 和时延实验尚未开始。
