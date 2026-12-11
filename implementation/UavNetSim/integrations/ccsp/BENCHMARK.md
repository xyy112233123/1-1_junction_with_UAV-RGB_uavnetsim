# 下一阶段：通信对照与扩容基准

本阶段提供 `run_benchmark.py` 和 `audit_benchmark.py`，用原 CCSP `CooperativeSession`/`TrafficFlow` 比较三种后端：

| 后端 | 行为 |
| --- | --- |
| `application` | 原 TCP 应用通信，零附加延迟/丢包；使用与无线组相同的同步时钟 |
| `uavnetsim` | CCSP 网格、在线 Sionna RT、Greedy/CSMA_CA/PHY |
| `outage` | 同一无线配置，发射功率设为 0 |

## 运行

先在终端一运行 `cd /ssd/xyy/for_carla && ./run_ccsp_carlaair.sh headless`，等待 `CCSP_JUNCTION_CONFIGURED` 输出。场景必须没有车辆和其他 tick 控制者。

终端二：

```bash
cd /ssd/xyy/for_uavnetsim/UavNetSim
/home/xyy/miniconda3/envs/carlaAir/bin/python integrations/ccsp/run_benchmark.py \
  --scene artifacts/ccsp-scene/scene.xml \
  --cars 3 --seeds 353 354 --seconds 12 --samples 1000 \
  --output artifacts/my-benchmark-01
python3 integrations/ccsp/audit_benchmark.py artifacts/my-benchmark-01
```

共运行 6 个案例，每个恰好 240 帧、50 ms/帧；`--seconds` 是仿真时长。输出目录必须不存在。用 `--cars 3 6` 扩为两种车辆目标，使用新的输出目录。默认单案例墙钟上限为 600 秒，可通过 `--timeout` 修改；出错后停止剩余案例并保留结果。实验期间不要同时运行 `junction-comm`。结束后可在终端一 Ctrl+C 关闭场景。

本工具不启动引擎、不执行起飞，不采集相机图像，不制造图像观测。它保留当前注册无人机的真实位置并记录初始坐标。因此是车辆状态/信号/控制通信实验；完整无人机飞行和图像流程仍按 [README 第 3 节](README.md) 运行。

## 对照条件

- 相同交通目标、随机种子、1 秒生成间隔、信号灯初始配时与 50 ms 同步步长。
- 车流更新发生在仿真线程推进每一帧之前，不受主线程墙钟轮询频率影响。
- 信号设置在首帧统一重置；网络工作进程加载期间冻结路口信号。
- 每个案例创建独立网络会话，重新设置 TrafficManager 种子，结束后清理车辆并恢复 world settings、灯时长及冻结设置。
- 各组业务仍形成闭环；通信差异可能改变车辆轨迹和后续业务量。相同种子不是逐字节相同流量重放。审计另外比较实际生成记录，排除 actor ID 后检查是否一致。
- 样本包括车辆陆续加入与邻居发现阶段，没有另设预热窗口。短时间基准不包含完整路口信号周期，不能得出吞吐提升或交通控制收益结论。

## 输出与审计

| 文件 | 用途 |
| --- | --- |
| `request.json` | 参数及关键源码/交通配置 SHA256 |
| `SUMMARY.md`、`summary.json` | 已完成案例汇总；中途也会更新，最终完整性须看审计 |
| `audit.json` | `passed` 表示案例完整性；`paired_comparison_ready` 还要求生成记录一致。检查案例是否齐全、帧数/步长、逐条 TTL 和无线门控、断链零控制、清理、生成条件比较 |
| 每个案例 `result.json` | 网络与应用计数、成功回执、速度/停驶样本、运行耗时、错误和清理结果 |
| 每个案例 `frames.jsonl` | 每帧真实车辆位置/速度，用于核对实验；不额外输入控制器 |
| 每个案例 `communication.jsonl` | 发送、网络判定和应用投递的原始证据 |
| `failure.json` | 建连等早期异常；该文件不代表存在有效测量 |

实时率定义为仿真秒 / 运行墙钟秒。运行墙钟从首帧准备计至通信线程结束，包含记录和线程清理；总耗时另包含首帧之前的准备。首次射线追踪/JIT 若发生在计时窗口内，也计入运行耗时。不要与原 `junction-comm --duration` 的墙钟时长混淆。

应用广播按接收者投递计数，不能用 `delivered / sent` 当送达率。无线层 PDR、应用过期量、关机时未完成报文是不同统计量。速度按车辆帧样本平均，停驶比例阈值为 1 m/s，均只是描述性指标。

## 本机记录

本轮有效记录保存在 `artifacts/ccsp-stage3-small-pass` 和 `artifacts/ccsp-stage3-scale-pass`；精简统计纳入 `stage3_acceptance.json`。首次启动因 CARLA RPC 未就绪退出，未纳入有效样本。

建议后续顺序：先确认审计通过，再逐级增加车辆目标与仿真时长；只有完成多种子、完整信号周期和真实图像观测的实验后，才评估控制收益。无线材料与天线仍为既有假设，增加实验次数不会使它们自动成为实测标定参数。

### 已完成的 9 个案例（2026-10-12）

每例 12 仿真秒、240 帧、1000 samples/source。9 例通信完整性及清理检查均通过；所有零功率案例均为零应用投递、零成功控制 ACK。

| 车辆目标 | 种子 | application 投递 | RF 投递 | RF 运行秒 | RF 实时率 | 生成记录配对 |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| 3 | 353 | 534 | 526 | 51.11 | 0.235 | 一致 |
| 3 | 354 | 534 | 525 | 59.62 | 0.201 | 一致 |
| 6 | 353 | 821 | 809 | 84.20 | 0.143 | 不一致，仅作容量/功能检查 |

6 车案例的第 5、6 辆车生成路线不同。现有车流会检查生成点周围 10 m 内的车辆并跳过占用路线；闭环轨迹变化可能影响后续生成，因此同种子不保证同生成需求。此结果不能作为严格配对的控制收益证据；需要独立的固定需求/轨迹重放实验才能隔离网络影响。审计会显式保留这个失败的配对条件，不将其隐藏在案例通过状态中。

上述 RF 配置未达到实时运行速度，尚未验证 50 车或长时间稳定性。测试通过：UavNetSim 39 项、CCSP 网络总线 7 项。源码和精简验收记录可加入 Git；大体积原始日志保留在本机 artifacts 目录。

## 固定输入的后续阶段已完成

严格网络对照请使用 [REPLAY.md](REPLAY.md) 中的 `replay.py`，它给三个后端提供相同位置与报文。评估控制时使用 `--fixed-demand` 加上 passive/application/uavnetsim/outage 四组，随后运行 `evaluate_control.py`。本轮 8 个闭环案例生成条件一致，但尚无通行效率改善证据；详见新教程。
