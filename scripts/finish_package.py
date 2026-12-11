from pathlib import Path
import json,csv,hashlib,shutil,subprocess
R=Path(__file__).resolve().parents[1]
def put(name,text):
 p=R/name;p.parent.mkdir(parents=True,exist_ok=True);p.write_text(text,encoding='utf8')
# Remove unrelated demonstration datasets from the new distribution only.
for name in ['examples','docs','benchmark','test']:
 p=R/'implementation/TransSimHub'/name
 if p.exists():shutil.rmtree(p)
put('README.md','''# CoTV 1×1: frozen dual PPO with UAV/RGB and UAVNetSim

本仓库冻结 **R80 三个初始化**的双PPO、场景、需求、评估脚本、原始结果及依赖。目标是让其他人下载后复现同一场景并重新评估已有权重。没有为此次发布重新训练。

## 冻结结果

[已验证] 原实验120/120回合完成：70辆直行、70辆左/直/右 **10:80:10** 两种需求；每种需求3个R80初始化、10个开发种子，分别运行仅TL+IDM（B）和双PPO（D）。另保留同种子A30/A40基线40回合。

| 双PPO | TT (s) | 延误 (s) | 油耗 (L/100km) | CO₂ (g/km) | 原版TTC≤3累计 |
|---|---:|---:|---:|---:|---:|
| 70辆直行 |49.103–49.362|7.323–7.582|9.287–9.324|216.056–216.896|0.4–4.0|
| 70辆10:80:10 |50.116–50.211|8.452–8.547|9.475–9.499|220.430–220.969|5.2–9.9|

范围为三个初始化各自10种子均值。相对A30，TT下降5.34–5.60秒；相对A40下降8.79–9.05秒。全部回合70/70、零碰撞、零teleport。详细结果以 [原始报告](results/reference/REPORT.md)、[五指标CSV](results/reference/five_metrics_summary.csv)、[配对区间](results/reference/paired_intervals.csv) 为准。

**结果属于开发证据，未做多重比较校正。** 收益主要来自TL，尚未证明CAV相对同一TL+IDM有额外收益。无线是无建筑、良好信道条件，平均约3.78ms，不能代表严重丢包环境。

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
''')
put('docs/REPRODUCTION.md','''# 安装与冻结评估

## 1. 系统依赖

推荐Ubuntu24.04 x86_64，64位CPU、建议16GB以上内存、多个CPU核心。渲染采用Panda3D离屏渲染，需要可用的EGL/OpenGL软件或硬件渲染环境。

```bash
sudo apt-get update
sudo apt-get install -y libxerces-c3.2 libcurl3-gnutls libicu74 zlib1g libgl1 libegl1 libgl1-mesa-dri libglib2.0-0 libxrender1 libxext6 libsm6
python3 scripts/unpack_native.py
ldd native/bin/sumo
```

不得存在 `not found`。`native/native_manifest.json`保留构建时完整ldd列表。评估使用编译好的网络，不需要netconvert；重新编译网络需要另装SUMO/netconvert并记录版本。

## 2. 三个Python环境

使用已有conda/micromamba，或其他能创建指定Python版本的工具。以下以conda为例；在仓库根目录执行。

```bash
conda create -y -p "$PWD/.runtime/policy" python=3.7.3 pip=23.1.2
conda create -y -p "$PWD/.runtime/render" python=3.10.20 pip
conda create -y -p "$PWD/.runtime/radio" python=3.12.3 pip
.runtime/policy/bin/python -m pip install -r environment/policy-requirements.txt
.runtime/render/bin/python -m pip install -r environment/render-requirements.txt
.runtime/radio/bin/python -m pip install -r environment/radio-requirements.txt
python3 scripts/preflight.py
```

`*-observed-freeze.txt`为原机器全环境证据，不宜直接安装（包含无关包与本地editable路径）；`*-requirements.txt`去掉本地路径/无关Flow安装，保留执行所需版本。Flow、TransSimHub和UavNetSim源码已包含，入口优先使用本仓库快照。当前无线A2A路径不调用Sionna射线追踪；不需要安装完整Sionna/TensorFlow2，避免破坏TF1环境。

如已有兼容环境，可不创建`.runtime`，而设置：

```bash
export COTV_POLICY_PYTHON=/absolute/path/to/python3.7
export COTV_RENDER_PYTHON=/absolute/path/to/python3.10
export COTV_RADIO_PYTHON=/absolute/path/to/python3.12
python3 scripts/preflight.py
```

安装流程在发布机器上使用三个既有固定环境验证；尚未在第二台全新机器从空环境安装验证。旧版依赖可能需要兼容的PyPI镜像或wheel。出现安装/预检错误时先解决依赖，不应修改控制或指标定义。

## 3. 运行与核对

```bash
python3 scripts/verify_artifacts.py
python3 scripts/reproduce.py --profile smoke --workers 4 --output "$PWD/outputs/smoke_01"
# 全量：两场景×10种子×(A30/A40/B三个初始化/D三个初始化)=160回合
python3 scripts/reproduce.py --profile full --workers 4 --output "$PWD/outputs/full_01"
```

默认两个worker，可根据内存/CPU调整。每个回合跑满720秒，物理步0.01秒；不会更新权重。输出包含PROGRESS.json、episode.json、tripinfo.xml、ssm.xml、actions/messages/radio日志、RGB帧和运行时依赖/模块路径。冻结权重与Adam变量运行前后逐项一致才算成功。

全部结束后自动生成 `REFERENCE_COMPARISON.csv/json`，检查同种子冻结参考的各数值，绝对容差1e-7、相对容差1e-9。比较失败不删除现场。历史报告统计120个B/D回合时重用已完成的40个A30/A40基线；本全量入口明确重新跑齐160个。

```bash
cat outputs/smoke_01/STATUS.json
cat outputs/smoke_01/REFERENCE_COMPARISON.json
cat outputs/smoke_01/straight_seed01_D_rep1/PROGRESS.json
```

原始结果JSON内部旧 `path` 仅用于溯源。对应分发日志位于 `results/{reference,baselines,fixed30ms}/episodes/<旧目录名>/`，jsonl采用gzip压缩。未分发全部历史RGB帧；不影响按冻结场景重渲染。

## 4. 原生SUMO源码

首选解压自带二进制：SHA `7b39fe78f8d117ccceeae4a527ddec3d00d306fc9fb155eb0d982a085e6da744`。

`native/sumo-v1_18_0.tar.gz`为对应原始源码，`ssm_fix.patch`为原生SSM断言修复，`MSDevice_SSM.fixed.cpp`为修改后完整文件。`native/build_native.sh`是历史构建命令证据，含原服务器路径；移植构建入口为 `scripts/build_native_from_source.sh`。编译产物与预编译二进制不保证同SHA，默认评估器拒绝不同SHA，因此仅重编译并不等于已通过本冻结复现。
''')
put('docs/TRAINING.md','''# 原始训练配置与代码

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
''')
# Installable freeze: remove nonportable direct references and unrelated development/doc tools.
for role in ['policy','render','radio']:
 lines=(R/('environment/'+role+'-observed-freeze.txt')).read_text().splitlines()
 wanted={'policy': ['absl-py','astor','attrs','click','cloudpickle','colorama','cycler','decorator','dill','filelock','funcsigs','future','gast','google-pasta','grpcio','gym','h5py','importlib-metadata','importlib-resources','joblib','jsonschema','Keras-Applications','Keras-Preprocessing','kiwisolver','lz4','Markdown','matplotlib','numpy','opencv-python','opt-einsum','packaging','pandas','protobuf','psutil','pyglet','pyparsing','pyrsistent','python-dateutil','PyYAML','ray','redis','requests','scipy','setproctitle','six','sumolib','tabulate','tensorboard','tensorflow','tensorflow-estimator','termcolor','traci','typing_extensions','Werkzeug','wrapt','zipp'], 'render':['numpy','scipy','opencv-python','panda3d','panda3d-gltf','panda3d-simplepbr','pillow','rtree','shapely','trimesh','matplotlib','loguru','traci','sumolib','scienceplots'], 'radio':['numpy','scipy','simpy','shapely','pydantic','scikit-opt','matplotlib','trimesh','pillow','fastapi','networkx','pyyaml']}[role]
 selected=[x for x in lines if '==' in x and x.split('==')[0].lower() in {y.lower() for y in wanted}]
 put('environment/'+role+'-requirements.txt','\n'.join(selected)+'\n')
put('licenses/THIRD_PARTY.md','''# Third-party notices

- CoTV / copied Flow snapshot: original CoTV MIT text in `CoTV-MIT.txt`. Upstream https://github.com/Guojyjy/CoTV ; project adaptation snapshot and origin hashes are in SOURCE_MANIFEST.csv.
- TransSimHub: license and notices retained in `implementation/TransSimHub/`. Unrelated example-city datasets excluded; runtime assets retained.
- Eclipse SUMO1.18.0: EPL-2.0 OR GPL-2.0-or-later; see `native/LICENSE`, `native/NOTICE.md`, `native/AUTHORS`. Corresponding source archive, original/fixed SSM source and modification patch accompany the binary.
- UavNetSim: project-local modified snapshot in `implementation/UavNetSim/`; no standalone LICENSE file was present in the supplied snapshot. No new third-party license is asserted for it here; original notices remain. Redistributors should establish applicable upstream terms.
- Python dependencies retain their respective licenses. No broad new license is applied over bundled third-party components.
''')
protocol=dict(scope='R80 frozen real RGB + UAVNetSim evaluation; no training during release',scenarios=['70 straight','70 left/straight/right10:80:10'],evaluation_physical_dt_s=.01,training_physical_dt_s=1,policy_hz=1,rgb_hz=1,wireless='UavNetSim.ExternalSession A2A dynamic; no fixed30ms substitution',sumo_sha256='7b39fe78f8d117ccceeae4a527ddec3d00d306fc9fb155eb0d982a085e6da744',weights='three R80 checkpoints including Adam; primary stochastic TL/CAV',training_rounds=80,episodes_per_round=18,obs_ttl_s=1.7,grant_ttl_s=2,development_only=True,multiple_comparison_correction=False,legacy_config_note='Design-stage flags and early budget retained as original evidence, not runtime authority')
put('docs/RESOLVED_PROTOCOL.json',json.dumps(protocol,indent=2)+'\n')
# Provenance of code-only relocation edits. Pruned examples are not a behavior modification.
patch=[]
for dest in ['implementation','training']:
 src=Path('/ssd/xyy/for_sumo/outputs/cav_ppo')/('cotv_r80_real_rgb_uavnetsim_20261210_01' if dest=='implementation' else 'cotv_2lane70_joint_resume_r80_20261210_01')/'implementation'
 for p in (R/dest).glob('*.py'):
  old=src/p.name
  if old.exists() and old.read_bytes()!=p.read_bytes():
   cp=subprocess.run(['diff','-u','--label','original/'+dest+'/'+p.name,'--label','portable/'+dest+'/'+p.name,str(old),str(p)],capture_output=True,text=True);patch.append(cp.stdout)
put('docs/PORTABILITY_CHANGES.patch',''.join(patch))
print('documentation and install constraints written')
