# 原始训练配置与代码

发布操作未训练。主复现请使用三个R80权重。`training/`保存训练时的联合PPO实现及配置，训练为直行、1s物理步、真值观测、无通信；部署完整RGB/无线的0.01s评估位于 `implementation/`。二者时间步不同是有意保留的历史协议。

`training/training_config.json`为早期冻结设计原文，包含过时的 `SPECIFICATION_ONLY_NOT_IMPLEMENTED`、`execution_authorized=false` 和最初10/30轮预算；这些标签不描述最终执行状态。实际已完成三个初始化各R80；实际行为由 `training/engine.py`、`trainer.py`、`policy.py`及种子表决定，发布时未改动这些算法。另见 `docs/RESOLVED_PROTOCOL.json`。

| 项 | 实际设置 |
|---|---|
| 算法 | RLlib0.8.0 PPOTFPolicy，TL/CAV独立策略、同时联合更新 |
| 轮次 | 每初始化80轮，每轮18个完整720s回合，三个初始化顺序运行 |
| 网络 | 32×32×32 tanh，actor/critic共享层，TL52维、CAV9维 |
| PPO | lr5e-5，gamma0.999，lambda0.97，clip0.3，value1，value clip10 |
| 优化 | 每策略整轮优势标准化；10epoch；minibatch128；自适应KL初始0.2、target0.02 |
| 采样 | TL categorical；CAV Gaussian原始采样，执行裁剪[-3,3]，无tanh/残差 |
| 授权 | 每入口车道最近1车、最多8车，每秒重选，失选交还IDM |
| 片段 | 失选后用同车下一状态价值bootstrap；到达/720s结束为terminal |
| 信号 | 保持/切换；无最短绿、无黄灯动作掩码，黄灯自动3s |
| 种子 | `training/seed_schedule.csv`固定表，三初始化独立 |
| 保存 | 每轮checkpoint包含全部TF全局变量、Adam slots、beta powers、KL系数和采样RNG |

历史训练分段恢复至R10/R30/R50/R80；本仓库含R0/R80，未分发中间全部训练日志/批次。用训练器重训具有相同算法和种子配置，但尚未重新完成一次80轮端到端逐位验证。不能把R80冻结评估的搬迁核验称为从头训练复现。

显式从头训练示例（非评估命令，不会被 `reproduce.py` 调用）：

```bash
scripts/run_training_episode.sh --mode train --authorize-training --replica 1 --start-round 1 --rounds 80 --output "$PWD/outputs/train_rep1"
```

使用前核对 `training/entry.py --help` 的选项。训练阶段的开发评估用真值1Hz路径；最终完整链路指标必须再用本仓库 `implementation/entry.py` 运行，不能混淆两种评估。
