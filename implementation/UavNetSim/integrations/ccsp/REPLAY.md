# 固定轨迹重放与固定需求控制评估

## 第一、二阶段：现在如何启动和查看

**第一阶段的实时通信功能已实现。** 已有真实无线/零功率对照、逐条业务日志核对和监控快照测试。当前页面包含位置与连线、发送→业务接收→ACK、延迟/失败/超时/待确认、逐车统计与状态有效期。监控独立读取日志，不参与仿真 tick。

### 推荐：一条命令同时启动仿真和页面

1. CARLA 场景已经打开且空闲时，直接继续下一步；否则在另一个终端启动 GUI：

   ```bash
   cd /ssd/xyy/for_carla
   ./run_ccsp_carlaair.sh gui
   ```

   等待场景就绪，将无人机飞到需要测试的位置。`2000` 被占用时先确认是否已有 CARLA；不要重复启动。运行中不要同时启动其他车辆流或 tick 控制程序。

2. 新开终端执行：

   ```bash
   cd /ssd/xyy/for_uavnetsim/UavNetSim
   python3 integrations/ccsp/run_live.py --cars 3 --seconds 20
   ```

   打开终端打印的 **“实时页面”** 地址，通常是 `http://127.0.0.1:18766/`。如果端口已有服务，程序自动选空闲端口并打印实际地址；每次自动生成新记录目录。默认使用已安装的 `carlaAir` Python 运行仿真，无需切换 Conda 环境。

3. 点击车辆或下方逐车表格，查看无人机最近收到的状态、采样/接收时间和是否仍有效；已退出车辆的记录也可查看。结束后页面保留最终记录；Ctrl+C 关闭本次启动器。仿真时间可能比现实时间慢很多。

**`live_direct.py --case ...` 只打开指定目录的监控，不会启动仿真或重新发送消息。** 无人机移动后，需要重新运行 `run_live.py` 产生新案例；旧案例页面不会随当前 GUI 中的无人机变化。页面现在显示完整案例路径，便于确认看的是哪次运行。

`8765` 是 CARLA 地图文件服务，显示目录列表是正常的，不能当作通信页面。端口号不是进程号，不要对端口号执行 `kill`。远程 IDE 连接服务器时，转发启动器打印的那个端口，再从本地浏览器访问转发地址。

### 第二阶段：3 车 → 6 车递增长测

```bash
cd /ssd/xyy/for_uavnetsim/UavNetSim
python3 integrations/ccsp/run_live.py --suite --include-shadow
```

依次运行 3 车 20/60 秒、6 车 30/90 秒，再运行 6 车 20 秒遮挡补测。两个长案例分别在 20–28 秒和 30–40 秒关闭无线功率并恢复，并定期替换车辆。页面自动切换到当前案例。**`--include-shadow` 需要 GUI：最后一例会临时移动无人机到偏置位置测试点，结束时恢复原位置；不要在此期间用键盘移动无人机。** 不带此参数只运行四个原位案例，不能保证覆盖遮挡。

这套测试在本机可能需要数十分钟，运行时长均指仿真秒。结束后在终端给出的目录查看：

- `STABILITY_REPORT.md`：逐案例和逐车辆的送达率、延迟与异常。
- `PER_VEHICLE.csv`：逐车辆统计，包含 ACK 过期、超时、退出取消等。
- `DIRECT_AUDIT.json`：串车、ACK 因果关系、有效期、重复应用和积压审计。
- `GEOMETRY.md` / `LINK_GEOMETRY.csv`：实际网格直线遮挡与距离分组。

完整口径、验收证据和复现说明见 [STABILITY.md](STABILITY.md)。 运行时保持 CARLA 窗口打开；`--suite` 前两轮只有 3 车，第三轮才是 6 车。端口、车辆数量和超时排查见该文档对应章节。

单独运行 6 车长案例：

```bash
python3 integrations/ccsp/run_live.py --cars 6 --seconds 90 \
  --outage 30 40 --recycle-every 20
```


本阶段已实际运行：6 车记录的三后端固定重放，以及 3 车、2 个种子、4 种控制条件共 8 个闭环案例。机器可读验收见 [stage4_acceptance.json](stage4_acceptance.json)。

## 两类实验的区别

| 实验 | 固定输入 | 允许变化 | 能回答的问题 |
| --- | --- | --- | --- |
| 离线重放 | 每帧无线节点位置、每条消息、收件人、长度、发送时刻和期限 | 网络送达与延迟 | 相同业务和运动条件下的网络性能 |
| 固定需求闭环 | 车辆模型、路线、初始位置/姿态、基础速度参数、生成时刻、种子和观测时长 | 控制导致的实际轨迹、消息、车辆驶出时间 | 当前控制策略在给定窗口内的效果 |

固定轨迹时，控制消息不再改变车辆运动，因此无法用它证明交通收益。重放中包含原记录里的 ACK 报文，但这些 ACK 是固定业务负载，不代表本次重放真的执行过命令，也不根据重放结果重新生成 ACK。

## 1. 导出并重放轨迹（不需要启动 CARLA）

```bash
cd /ssd/xyy/for_uavnetsim/UavNetSim
python3 integrations/ccsp/replay.py export \
  --source artifacts/ccsp-stage3-scale-pass/6cars-seed353-application \
  --output artifacts/my-fixed-trace

python3 integrations/ccsp/replay.py run \
  --trace artifacts/my-fixed-trace \
  --scene artifacts/ccsp-scene/scene.xml \
  --seeds 353 --samples 1000 \
  --output artifacts/my-fixed-replay

python3 integrations/ccsp/audit_replay.py artifacts/my-fixed-replay
```

输出目录必须不存在。父程序使用标准库；无线工作进程由 `bridge.Worker` 启动，固定使用 `/ssd/xyy/for_uavnetsim/.venv/bin/python`。无需新建或切换 Conda 环境。

`trace.jsonl` 保存完整输入，`manifest.json` 保存源记录和轨迹 SHA256。广播按发送时实际注册节点展开为独立接收者报文。每组输出 `events.jsonl`、`result.json`；`audit.json` 独立检查所有收件人报文是否恰好有一个终态、输入哈希是否相同、TTL 和控制期限是否满足。

本次源于上一阶段 12 秒记录：车辆轨迹真实采样，无人机固定在记录的初始位置，RSU/信号天线沿用虚拟布置。这一坐标构造写在 manifest 中。今后的 `run_benchmark.py` 会直接记录每帧 `radio_positions`，导出时优先使用它，包含真实无人机采样。

### 网络指标口径

- `offered` 是展开广播后的接收者报文总数；`delivery_ratio = delivered / offered`，各后端分母相同。
- `application` 是零延迟、零丢包的理想参考，不运行原 TCP 调度，因此它的 0 延迟不能作为原应用程序的实测延迟。
- 无线保留 Greedy、CSMA_CA、PHY 与在线 Sionna RT，位置按上一采样值保持至下一帧。结果在 50 ms 采样点暴露给应用；延迟和 TTL 按此可见时刻判断。
- `timely_command_opportunities` 仅指原控制消息在 TTL、命令期限和轨迹窗口内及时可见；不检查信号是否仍为红灯，不声称命令执行成功。
- 轨迹结束后停止产生消息，保持末帧位置直至剩余消息到期，避免把未决报文漏掉。`tail_deliveries` 单独计数；尾部位置是假设，不能解释为继续采集的运动轨迹。

### 本机结果

记录目录：`artifacts/ccsp-stage4-trace-6cars`、`artifacts/ccsp-stage4-replay-6cars`。

| 后端 | 相同接收者报文数 | 送达 | 送达比例 | 平均可见延迟 | p95 | 及时控制消息机会 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 理想 application | 821 | 821 | 100% | 0 ms | 0 ms | 60/60 |
| UavNetSim | 821 | 816 | 99.39% | 58.70 ms | 50 ms | 60/60 |
| 零功率 outage | 821 | 0 | 0% | 无送达 | 无送达 | 0/60 |

无线最大可见延迟 650 ms，5 份报文过期，尾部送达 0。三组输入与提交序列 SHA256 一致，逐条审计通过。这是一个固定记录、一个无线种子的结果，不是置信区间或实测无线可靠性承诺。

## 2. 固定需求闭环实验

终端一：

```bash
cd /ssd/xyy/for_carla
./run_ccsp_carlaair.sh headless
```

等待 `CCSP_JUNCTION_CONFIGURED`，确保没有车辆及其他 tick 控制者。终端二：

```bash
cd /ssd/xyy/for_uavnetsim/UavNetSim
run_dir="artifacts/my-control-$(date +%Y%m%d-%H%M%S)"
/home/xyy/miniconda3/envs/carlaAir/bin/python integrations/ccsp/run_benchmark.py \
  --fixed-demand --cars 3 --seeds 353 354 --seconds 60 \
  --backends passive application uavnetsim outage \
  --scene artifacts/ccsp-scene/scene.xml --samples 1000 \
  --timeout 900 --output "$run_dir" &&
python3 integrations/ccsp/audit_benchmark.py "$run_dir" &&
python3 integrations/ccsp/evaluate_control.py "$run_dir"
```

这三步用 `&&` 串联：运行中断或完整性检查失败时，不继续生成控制评估。`--output` 必须指向尚不存在的目录，上面的 `run_dir` 为每次运行生成新目录。中断目录可按下文恢复；若决定从头重跑，重新生成 `run_dir`。若出现 CARLA RPC 超时，先确认场景进程已输出 `CCSP_JUNCTION_CONFIGURED` 且能响应客户端；仅有 2000 端口监听不代表场景已就绪。

如果基准在中途被 CARLA 超时或进程中止打断，先恢复一个可响应、无车辆的场景，再保留原目录继续运行：

```bash
python3 integrations/ccsp/resume_benchmark.py artifacts/my-control-02 --check
/home/xyy/miniconda3/envs/carlaAir/bin/python integrations/ccsp/resume_benchmark.py artifacts/my-control-02 &&
python3 integrations/ccsp/evaluate_control.py artifacts/my-control-02
```

恢复脚本核对 `request.json` 所记录的源码哈希，重新审计已有案例，只跳过完整通过的案例；中断案例移至 `_interrupted/` 留档后重跑。`--timeout 900` 是单案例墙钟上限；CARLA 客户端 RPC 另有超时，不能通过增大 `--timeout` 解决 RPC 卡顿。

结束后在终端一 Ctrl+C 关闭场景。每个案例独立恢复世界同步设置、信号时长、冻结设置并清理车辆；程序不启动无人机飞行或采集图像。

- `passive`：接收状态消息，但不生成车辆调速/信号配时建议；无人机任务通信仍保留。
- `application`：原应用 TCP 通信下的主动控制。
- `uavnetsim`：原控制器经实际无线网络收发状态、控制与 ACK。
- `outage`：主动控制程序仍运行，但发射功率为 0，没有成功控制。

`fixed_demand.py` 保存有限需求计划，不补车、不自动换路线。计划生成位置被占用、生成失败、错过生成时刻或车辆错误驶出区域会导致案例失败。不要把默认循环补车实验与此模式混用。增加车辆数可能出现计划冲突，需要另行设计合法需求，不能跳过失败案例。

评估要求四组完整，且实际生成记录（排除 actor ID）完全一致，包括模型、路线、初始位置/姿态、基础速度和生成时刻。匹配通过后才生成 `CONTROL_EVALUATION.md` 与 `control_evaluation.json`。这不保证 CARLA 物理运动逐位确定；无控制的 passive/outage 也可能有微小运行差异。

### 本机控制结果

记录目录：`artifacts/ccsp-stage4-control`。每组 3 辆车、60 秒/1200 帧；8 例通信、清理、固定需求配对检查全部通过。

| 种子 | 被动停驶车辆秒 | 无线停驶车辆秒 | 无线减少量 | 被动/无线完成通行 | 被动/无线截断平均系统时间 |
| --- | ---: | ---: | ---: | --- | --- |
| 353 | 104.50 | 102.10 | 2.40 | 1/3 → 1/3 | 48.28 s → 48.28 s |
| 354 | 154.65 | 151.15 | 3.50 | 0/3 → 0/3 | 59.00 s → 59.00 s |

“停驶车辆秒”累加速度低于 1 m/s 的车辆帧时长；截断平均系统时间对已驶出车辆使用实际时长，对未驶出车辆使用生成至窗口结束的时长，然后除以全部车辆数。未完成车辆不能按零耗时处理，也不能从分母中剔除。完成标准为已进入指定出口道路且距路口中心超过 80 m。

理想通信的停驶减少量为 2.50/3.50 车辆秒；零功率相对被动也有 0.20/0.05 车辆秒差异。无线实际执行调速 143/175 次、信号配时 2/3 次；零功率均为 0。

**结论：链路与控制执行已经验证；当前有限窗口内停驶略少，但未观察到更多通行或更短的截断平均系统时间，不能宣称交通效率收益。** 提前减速本身也可能减少低速停驶采样，须联合行程时间和通过量判断。

本次只有两个种子、有限三车需求，60 秒未覆盖全部信号轮转，未采集图像，未评估碰撞安全、长期稳定性或感知收益。无线运行 60 仿真秒约需 383–455 秒。场景材料/天线未实测标定，原资产缺件问题沿用既有记录。

后续研究应扩大种子与观测窗口、覆盖完整信号周期，并加入真实图像观测；先检验控制策略是否改善通行，再考虑扩大交通规模。不能仅以 ACK 数或停驶采样下降作为控制收益证据。

## 3. 车辆→无人机→ACK 通信可视化

此处重放的是一次**实际闭环运行的记录**，与第 1 节固定轨迹下把 ACK 当作外生报文的网络对照不同。运行 [BENCHMARK.md](BENCHMARK.md) 中的基准命令，选择新生成的 `uavnetsim` 案例目录：

```bash
python3 integrations/ccsp/visualize_direct.py \
  artifacts/my-benchmark-01/3cars-seed353-uavnetsim \
  --output artifacts/my-direct-replay.html
```

HTML 可离线打开，包含逐帧无线坐标、车辆筛选、状态消息详情和时间轴。绿色表示车辆已收到 ACK，黄色表示无人机业务已收到状态但车辆尚未收到 ACK，红色表示未确认。表格中的“车→机业务延迟”从状态发送算到 `app_vehicle_state_received`；“往返延迟”从发送算到 `app_vehicle_state_ack_received`。无线层 `delivered` 只说明包到达网关；无人机实际收到以业务日志为准。`dropped`/`expired` 是无线失败，缺 ACK 不能单独证明状态包丢失，可能是返回链路或应用期限导致。

脚本要求案例的 `frames.jsonl` 含 `radio_positions`，并读取同目录的 `communication.jsonl`。阶段 3/4 的旧记录没有直连消息，不能用来证明新功能运行结果；应在更新后的 CCSP 上重新采集。该页面只展示通信闭环，不作为控制效果或真实无线可靠性结论。

### 运行时实时监控

监控进程只读取同一案例的 `frames.jsonl` 和 `communication.jsonl`，通过本机页面每 500 ms 拉取一次快照，不连接 CARLA 或无线工作进程。先确定案例目录名；目录尚未创建时也能启动监控。例如在已经准备好的 CCSP 场景中，两个终端分别运行：

```bash
python3 integrations/ccsp/live_direct.py \
  --case artifacts/live-01/3cars-seed353-uavnetsim --port 18766
```

打开 `http://127.0.0.1:18766/`，再运行（CARLA 场景另占用 8765 作为地图文件服务）：

```bash
/home/xyy/miniconda3/envs/carlaAir/bin/python integrations/ccsp/run_benchmark.py \
  --scene artifacts/ccsp-scene/scene.xml --output artifacts/live-01 \
  --cars 3 --seeds 353 --backends uavnetsim --seconds 20 --samples 1000
```

`artifacts/live-01` 必须尚不存在。监控页面随仿真帧更新；仿真运行速度可能低于墙钟。点击地图车辆或表格行会显示无人机**最近实际业务接收**的状态载荷、接收仿真时间和距当前帧的仿真时长。发送量、业务接收量、车辆 ACK 量、状态/ACK 无线失败、过期、超时和待确认量来自原始业务日志；单向与往返延迟只统计已完成的对应阶段。`待确认` 是尚未收到 ACK 且未判定失败或超时的状态消息。页面连接中断会显式提示；零功率断链时可看到状态报文过期与接收/ACK 为零。浏览器和监控进程独立于仿真，关闭页面不会停止案例。服务仅监听本机 `127.0.0.1`，结束后在监控终端按 Ctrl+C。

### 本机短时验证（2026-10-14）

专用 CCSP 场景中将无人机飞至路口上方 105 m，运行 1 车、种子 353、8 仿真秒、1000 samples/source 的无线与零功率对照。`artifacts/ccsp-direct-airborne-20261014` 的两组案例均通过 `audit_benchmark.py`：无线组 40 条车辆直发状态全部进入无人机业务逻辑，车辆收到 39 条 ACK，平均往返延迟约 227 ms；最后 1 条在记录结束时仍待回执。零功率组同样发送 40 条，业务接收与 ACK 均为 0。可打开该目录的 `direct-replay.html` 查看每条状态与回执。先前无人机停在地面附近的 5 秒记录中，直连状态无线报文过期，说明节点位置会直接影响闭环结果。这些短时结果只证明当前配置下的通信行为，不代表一般可靠性或控制收益。
