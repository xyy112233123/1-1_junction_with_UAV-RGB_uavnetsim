# CCSP353 信号 PPO 训练入口

本入口复用 `run_carla.py` 的单一 CARLA tick 所有者、真实 RGB 无人机观测、路线驾驶和 IDM 执行保护。信号策略动作每 1 s 选择 `0=继续绿灯` 或 `1=请求下一相位`；仍按配置的 12 个 movement 顺序。`SignalActuator` 强制最短绿灯 10 s、最长绿灯 30 s、黄灯 3 s、全红 29 s。请求在最短绿灯前暂存；红灯和黄灯期间的请求不改变当前安全过渡。

`SignalEnv.reset(seed)` 清理上一回合后启动新世界回合，`step(action)` 推进到下一决策边界并返回 `(observation, reward, done, info)`。策略向量仅由无人机 `ObservationAdapter` 的 16 车道车辆数、队列数、有效速度及各自有效掩码，加上当前相位、阶段、计时构成。无新观测、覆盖缺失或视觉黑屏时，数值位置填 0，**对应有效位也必须为 0**；不能把它解释成没有车。CARLA 真值只用于 IDM、安全执行、入场计数和奖励。

持续需求采用每车道独立、按给定车道小时到达率采样的 Poisson 到达，需求清单和 SHA256 在开始前写入 manifest。受阻车辆按车道顺序保留在待入场队列，每秒重试。结束时 `pending_demand_ids`、未生成和未完成车辆单独计数。训练和评估种子必须互不重合；比较固定信号和 PPO 时须使用完全相同的需求哈希、车辆控制模式、黄灯/全红及执行保护。

### 29 s 全红配时审查

固定信号每相位为绿 18 s、黄 3 s、全红 29 s；12 相位完整周期 600 s 中，全红累计 **348 s（58%）**。这是较大的无放行时间，可能主导通行效率。当前证据证明该配时下的路线和安全运行，并未证明必须保留 29 s，也未确定可安全缩短到多少。第一轮 PPO 对照应把 29 s 固定在两组；缩短全红需另设配时实验，在相同需求、随机种子、驾驶模式及合流保护下比较，并逐帧复查冲突区清空、碰撞和闯红灯，不能把配时变化计为学习收益。

区间奖励为每完成一辆路线 `+5`、每辆已入场车在进口且速度低于 1 m/s 的每秒等待 `-1`、每辆已到达但因生成受阻仍在待入场队列的车每秒 `-1`、每次碰撞或闯红灯 `-100`。回合末对每辆未生成或已生成但未完成需求再惩罚 `-5`。未来尚未到达的需求不产生逐秒惩罚。奖励由物理步累计到下一次 `step`；时限结束作为时间截断，PPO 优势计算使用末态价值。`audit_training.py` 独立重算逐帧奖励、入口外等待及终端惩罚。短程试训仅检查采样、参数更新、模型存取和可重复运行，**不用于证明策略优于固定信号**。

## 运行

先在独占空闲世界启动 `cd /ssd/xyy/for_carla && ./run_ccsp_carlaair.sh headless`。

```bash
cd /ssd/xyy/for_uavnetsim/UavNetSim/integrations/ccsp
PY=/home/xyy/miniconda3/envs/carlaAir/bin/python
$PY -m unittest cotv.test_signal_env cotv.test_full_protocol
$PY -m cotv.smoke_signal_env --output /ssd/xyy/for_uavnetsim/UavNetSim/artifacts/new-signal-smoke --seconds 12
$PY -m cotv.train_signal_ppo --output /ssd/xyy/for_uavnetsim/UavNetSim/artifacts/new-signal-trial --train-seeds 701 702 --eval-seed 901 --seconds 60 --flow-veh-h-lane 120
```

输出目录必须不存在。每回合保存需求、逐帧信号/观测/执行日志和训练审计；试训保存 `signal_ppo.pt`、`summary.json`。持续需求固定信号对照用 `cotv.run_carla --scenario full --policy idm --demand-mode continuous --cav-ratio 0 --seed 901 --seconds 60 --flow-veh-h-lane 120 --output <新目录>`，审计由入口自动调用。正式比较应加长到多个完整周期、覆盖不同流量和训练外种子，并逐对检查需求哈希与安全参数。

多周期验证与正式训练入口：

```bash
$PY -m cotv.validate_signal_long --output /ssd/xyy/for_uavnetsim/UavNetSim/artifacts/new-signal-long-validation --seconds 1800 --seed 801 --flow-veh-h-lane 120
$PY -m cotv.train_signal_multicycle --output /ssd/xyy/for_uavnetsim/UavNetSim/artifacts/new-signal-multicycle --validation-summary /ssd/xyy/for_uavnetsim/UavNetSim/artifacts/new-signal-long-validation/validation_summary.json --seconds 1800 --flows 10 30 --train-seeds 1101 1102 --validation-seeds 1201 --test-seeds 1301 1302
```

训练脚本只在 1800 s 长回合覆盖 12 相位、至少两次周期回绕、积压、奖励重算、安全检查及第二次 reset 清理全部通过后启动。训练、验证、最终测试种子互斥。最终测试的每个流量和种子都运行 PPO 与固定信号两组，保持全车 IDM、1920×1920 视觉、45/40 m 区域、3 s 黄灯、29 s 全红及相同的入口间距与合流执行保护；逐对核对需求哈希和安全参数。`summary.json` 保留各组原始审计指标与 PPO 减固定信号差值，不用单一总分掩盖入口积压或未完成需求。

多回合实验若因服务器或进程中断，可用相同参数和输出目录加 `--resume` 继续。每次训练参数更新后保存模型、优化器和随机状态；恢复时跳过已完成训练、验证及配对评估回合。恢复不改变训练、验证和最终测试的种子分配。

### 2026-10-27 续跑状态

`artifacts/cotv-signal-multicycle-20261027` 的首次进程在第二个训练回合中断；`summary.json` 只记录了种子 1101、流量 10 的首回合，`training_state_001.pt` 已保存并通过环境审计。种子 1101、流量 30 的原 `episode_002` 只有未完成日志，不计入训练。核对主机无 CARLA 或训练进程后，重新启动单个 headless CARLA，并以原参数、原输出目录和 `--resume` 启动训练；恢复代码从首回合模型、优化器及 Torch 随机状态读取，新回合写入 `episode_003`。训练和全部四组配对现已完成，结果见下。

串行复验脚本在 [post_signal_cav_recheck.sh](../../../artifacts/cotv-signal-multicycle-20261027/post_signal_cav_recheck.sh)。它等待信号训练进程退出，并要求 `summary.json` 为 `complete` 且有四组最终配对结果，之后才依次运行 `26:straight` CAV 短测与种子 712 的 1200 s 全路口复验。CAV PPO 仍须等待全路口 `training_readiness` 门槛通过。

局部 `26:straight` 短测使用每车道 2 辆，以便在 60 s 窗口内核查目标路线和合流；正式全路口复验保持每车道 3 辆、CAV 比例 0.67、1200 s、第二右转出口和 `26/5` 延迟 5 s。短测结果不会替代全路口后车接管门槛。

2026-10-28 更新：四个训练回合与两个冻结模型验证回合已完成。首个测试种子 1301、流量 10 的 PPO 与固定信号都完成了 1800 s；固定信号的首个绿灯因累计浮点时间落在切换阈值前，日志为 18.05 s。原审计对固定绿灯上界无物理步容差，因此将该安全的一个物理步延长误判为失败并使进程停止。`audit_training.py` 现允许绿灯上界多一个 0.05 s 物理步，最短绿灯下界仍严格执行；重审现有固定日志通过。首组配对条件全通过，两组均零碰撞、零闯红灯；PPO 比固定信号少完成 3 辆、总等待多 1128.75 车秒、未完成需求多 3 辆。`--resume` 现在复用已完整审计的 PPO 测试回合和固定信号日志，首组已写入 `summary.json`，其余三组配对已继续运行。完整四组结果出来之前不作总体收益判断。

种子 1301、流量 30 的第二组配对也已通过全部条件与安全审计。PPO 减固定信号：完成车辆 −21、进口等待 +17,832.45 车秒、待入场等待 +4,756.7 车秒、待入场峰值 +7、未生成需求 +7、未完成需求 +14。两组均零碰撞、零闯红灯。

种子 1302、流量 10 的第三组配对已通过全部条件与安全审计，双方需求 SHA256 均为 `9824fadafdccc99b3ec841e187a3c00ea08374e991780510d3a3413bc2580da4`。PPO 减固定信号：完成车辆 −2（55 对 57）、进口等待 +3,708.15 车秒、未完成需求 +2；双方无待入场需求、零碰撞、零闯红灯。

### 四组最终配对结果（2026-10-28）

[summary.json](../../../artifacts/cotv-signal-multicycle-20261027/summary.json) 状态为 `complete`，含四个训练回合、两个冻结模型验证回合和四个测试配对。验证回合均通过审计；训练脚本从 `signal_ppo.pt` 重新加载模型进行验证和测试。下表为 **PPO 减固定信号**，每组均为 1800 s、全车 IDM、相同测试种子及需求 SHA256，1920×1920 视觉、45/40 m 区域、29 s 全红和相同安全执行约束；所有配对条件及双方审计均通过，双方均零碰撞、零闯红灯。

| 测试种子 | 流量（辆/小时/车道） | 完成车辆 | 进口等待（车秒） | 待入场等待（车秒） | 待入场峰值 | 未生成需求 | 未完成需求 | 终端未解决需求 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 1301 | 10 | −3 | +1,128.75 | 0 | 0 | 0 | +3 | +3 |
| 1302 | 10 | −2 | +3,708.15 | 0 | 0 | 0 | +2 | +2 |
| 1301 | 30 | −21 | +17,832.45 | +4,756.70 | +7 | +7 | +14 | +21 |
| 1302 | 30 | −32 | +17,818.70 | +9,321.50 | +14 | +17 | +15 | +32 |

流量 10 的两种子平均差值为完成车辆 −2.5、进口等待 +2,418.45 车秒；流量 30 为完成车辆 −26.5、进口等待 +17,825.58 车秒、待入场等待 +7,039.10 车秒。四组均未显示 PPO 收益，当前模型不应作为改善通行效率的策略使用。该结论限定于这两个流量、两个测试种子和当前 29 s 全红配时。训练进程在保存 `complete` 后因末行 `print` 将 `flush` 误传给 `json.dumps` 而退出码为 1；此终端输出错误已修复，按原参数对完成目录执行 `--resume` 返回退出码 0 和 `paired_tests: 4`，未重跑 CARLA。

四对需求 SHA256 分别为：1301/10 `02fafb73f5de41b353e74451e57f9e464b814289e83eb3c18810143b927dd024`、1302/10 `9824fadafdccc99b3ec841e187a3c00ea08374e991780510d3a3413bc2580da4`、1301/30 `69c84ae8d2bc7941d261d3b93aa5d02e93c19b5c2b5784eb4326140121f27832`、1302/30 `99bb4e79593fa15d87f8a10d9e381a3075751689f68752e8aa54149082a5cad9`。每对双方 manifest 中的哈希一致。

首次 1800 s、每车道 120 辆/小时的压力验证完成了 12 相位和两次回绕，需求及奖励逐帧核算通过，第二次 reset 清理通过，但出现碰撞，因此[首次结果](../../../artifacts/cotv-signal-long-validation-20261027/validation_summary.json)为 **不通过**。最早的一起是连续需求在同车道已有车约 4.8 m 后方生成导致接触；另有 `26/4` 与 `26/5` 共用出口的后续车辆在同一绿灯后段碰撞，证明原 8 s 延迟不足以覆盖高到达率。随后增加连续需求同车道 8 m 生成间距；合流相位由 `26/4` 在前 8 s 放行、两道在 8–13 s 清空、`26/5` 在 13 s 后放行，保留原 `26/5` 前 8 s 停车约束。两组使用相同保护，并在 manifest 中单独记录。

修正后的[第二轮 1800 s 压力验证](../../../artifacts/cotv-signal-long-validation-guarded-20261027/validation_summary.json)已通过：种子 801、每车道 120 辆/小时、36,000 物理步，覆盖 12 相位和两次回绕，零碰撞、零闯红灯；种子 802 的独立 30 s reset 回合也通过，两个回合清理均无错误。长回合共计划 942 辆，393 辆入场、297 辆完成、549 辆未入场、96 辆入场后未完成；待入场累计等待 427,704.6 车秒，奖励 −578,871.65 与逐帧独立重算一致。该结果只验证环境、安全保护和奖励记账；多种子性能比较见上面的四组最终配对结果。

## CAV 复验入口

`cotv.audit_full` 新增控制区回退原因、分车辆明细、全车道交接和合流早期过线检查。全路口后车接管可用 `--vehicles-per-lane 3 --cav-ratio 0.67 --seconds 1200` 复验。`--route-variant 1` 选 `3/6` 第二右转出口，`--merge-arrival-offset-s` 延迟 `26/5` 需求以测试不同合流到达。小范围路线与合流复验可配合 `--smoke --smoke-movement`，再用 `cotv.audit_targeted` 检查目标路线；小范围运行不能替代完整周期验收。CAV PPO 的暂定门槛为 16 车道都证明后车交接、**前线候选 CAV** 规则覆盖率至少 95%、任一辆车连续回退不超过 1 s，且全路口安全/路线审计通过。已占用槽位后方的 CAV 等待属于正常排队，原始全车控制区覆盖率仍单列显示。门槛单列在 `training_readiness`，不会改写原固定实验的验收结论。


### 与 2026-10-29 CAV 验收的关系

信号 PPO 四组公平配对结果保持不变，均未显示相对固定信号的收益，未重跑。独立的 CAV 连续控制[1200 s 全路口验收](FULL_JUNCTION_ACCEPTANCE.md#2026-10-29-cav-连续控制全路口验收)现已通过其控制、安全和路线门槛；本次未启动 CAV PPO。两项结论对应不同控制对象，不能把 CAV 控制验收当作信号 PPO 的性能收益证据。
