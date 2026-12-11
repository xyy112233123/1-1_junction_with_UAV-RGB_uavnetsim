# CoTV 1×1: frozen dual PPO with UAV/RGB and UAVNetSim

本仓库冻结 **R80 三个初始化**的双PPO、场景、需求、评估脚本、原始结果及依赖。目标是让其他人下载后复现同一场景并重新评估已有权重。没有为此次发布重新训练。

## 冻结结果

[已验证] 原实验120/120回合完成：70辆直行、70辆左/直/右 **10:80:10** 两种需求；每种需求3个R80初始化、10个开发种子，分别运行仅TL+IDM（B）和双PPO（D）。另保留同种子A30/A40基线40回合。

| 双PPO | TT (s) | 延误 (s) | 油耗 (L/100km) | CO₂ (g/km) | 原版TTC≤3累计 |
|---|---:|---:|---:|---:|---:|
| 70辆直行 |49.103–49.362|7.323–7.582|9.287–9.324|216.056–216.896|0.4–4.0|
| 70辆10:80:10 |50.116–50.211|8.452–8.547|9.475–9.499|220.430–220.969|5.2–9.9|

范围为三个初始化各自10种子均值。相对A30，TT下降5.34–5.60秒；相对A40下降8.79–9.05秒。全部回合70/70、零碰撞、零teleport。详细结果以 [原始报告](results/reference/REPORT.md)、[五指标CSV](results/reference/five_metrics_summary.csv)、[配对区间](results/reference/paired_intervals.csv) 为准。

**结果属于开发证据，未做多重比较校正。** 收益主要来自TL，尚未证明CAV相对同一TL+IDM有额外收益。无线是无建筑、良好信道条件，平均约3.78ms，不能代表严重丢包环境。

[已验证] 本次发布已在新目录完成4个720秒搬迁核验回合，48项数值均与原始同种子结果匹配；详见 [冻结与核验报告](docs/FREEZE_REPORT.md)。尚未在第二台干净机器验证安装。

## 快速复现

要求Linux x86_64；推荐Ubuntu24.04。需要三个隔离Python环境（TF1/RLlib旧环境、RGB渲染环境、UAVNetSim环境），不能把依赖混装在同一个环境。安装步骤见 [REPRODUCTION.md](docs/REPRODUCTION.md)。

```bash
git clone https://github.com/xyy112233123/1-1_junction_with_UAV-RGB_uavnetsim.git
cd 1-1_junction_with_UAV-RGB_uavnetsim
python3 scripts/verify_artifacts.py
python3 scripts/unpack_native.py
# 按 docs/REPRODUCTION.md 配置三个环境后：
python3 scripts/reproduce.py --profile smoke --workers 4 --output "$PWD/outputs/smoke_01"
# 完整重新评估160回合（120 B/D +40 A30/A40）：
python3 scripts/reproduce.py --profile full --workers 4 --output "$PWD/outputs/full_01"
```

输出目录必须不存在；失败时保留现场，不覆盖参考结果。`compare_reference.py` 自动与同场景、同种子、同初始化的冻结结果逐项比较。预训练权重用于主复现；从头训练代码与说明单独保留在 [TRAINING.md](docs/TRAINING.md)。

## 场景与实现

- 四岔单路口，每方向双车道，道路300m，限速15m/s；SUMO负责换道/转向/冲突让行，CAV只给纵向加速度。
- 70辆、720秒；四方向24/16/10/20辆，从45/60/1/1秒起各300秒内周期性发车。20张逐车表已冻结在 `demands/`。
- 训练：SUMO真值、物理步1s、TL/CAV各1Hz；联合PPO，3个初始化，80轮，每轮18回合。
- 本次完整链路评估：物理步0.01s，RGB/TL/CAV各1Hz；UAVNetSim实际消息送达驱动决策，非固定30ms替代。
- RGB是TransSimHub/Panda3D生成图像及配套颜色检测/跟踪器，并非实飞视频上的神经网络检测器。
- UAV位置(300,300,450)m；无建筑；链路使用UavNetSim ExternalSession A2A模型。真实车速/加速度作为车端本地量，其他策略信息经UAV/TL消息；定位信标用于身份关联。
- TL52维、CAV9维；随机采样为主评估；无最短绿灯、无黄灯动作掩码，黄灯3秒自动切相。车辆accel/decel均3/3，speedMode25。
- 原版TTC累计是**每1秒网格的有向低TTC样本数（≤3秒）**，不是去重事件数；严格<3、去重事件、暴露时间另列。延误为 `duration-routeLength/15`，SUMO timeLoss另列。

## 文件导航与来源

| 目录 | 内容 |
|---|---|
| `implementation/` | 完整RGB+UAVNetSim冻结评估代码、编译路网、标定、第三方快照 |
| `training/` | 1Hz真值联合训练快照、超参、种子表 |
| `checkpoints/replica_{1,2,3}/` | R0和R80权重，含Adam状态 |
| `demands/` | 两场景×10种子的逐车计划时刻、路线、车道 |
| `native/` | 指定SUMO压缩二进制、SSM补丁、对应源码、构建证据及许可证 |
| `environment/` | 三环境实际Python版本、完整依赖记录、可安装约束 |
| `results/reference/` | 120回合原始报告/CSV/逐车tripinfo/SSM/动作/通信日志 |
| `results/baselines/` | 40回合A30/A40基线及原始日志 |
| `results/fixed30ms/` | 固定30ms RGB对照资料 |
| `docs/` | 复现说明、训练说明、搬迁核验报告、示例图像 |

原始RGB逐回合720张PNG未全部分发；保留示例帧，重跑会重新生成。原始文件内部的服务器绝对路径保留为溯源信息；执行入口已改为仓库相对路径。`SOURCE_MANIFEST.csv`记录复制前的来源SHA；`ARTIFACT_SHA256.csv`记录本次分发字节；差异见 `docs/PORTABILITY_CHANGES.patch`。

## 许可证与复现范围

第三方代码保留各自许可证，见 [THIRD_PARTY.md](licenses/THIRD_PARTY.md)。SUMO附对应源码及SSM补丁；无需用系统SUMO替换。自带二进制SHA被执行器强制校验。重新编译可能产生不同二进制，不能宣称与此冻结版本逐位等价。不同OS、图形驱动和依赖会影响渲染/浮点结果；本仓库说明已实际核验的范围，不保证任意机器逐位一致。未运行封存种子。
