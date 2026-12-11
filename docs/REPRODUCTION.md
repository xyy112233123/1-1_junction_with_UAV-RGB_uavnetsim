# 安装与冻结评估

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

`*-observed-freeze.txt`为原机器全环境证据，不宜直接安装（包含无关包与本地editable路径）；`*-requirements.txt`去掉本地路径/无关Flow安装，保留执行所需版本，并用同目录 `*-constraints.txt` 固定间接依赖版本。Flow、TransSimHub和UavNetSim源码已包含，入口优先使用本仓库快照。当前无线A2A路径不调用Sionna射线追踪；不需要安装完整Sionna/TensorFlow2，避免破坏TF1环境。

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

`native/sumo-patched-source.tar.gz`为实际编译用的完整已修复源码，该归档已包含修复；`ssm_fix.patch`为原生SSM断言修复，`MSDevice_SSM.fixed.cpp`为修改后完整文件。历史下载压缩包曾截断，原样保留为 `native/historical-truncated-source.tar.gz`，不可用于构建；本次从实际编译源目录重建归档，2703个文件逐文件SHA核对通过。

`native/build_native.sh`是历史构建命令证据，含原服务器路径；移植构建入口为 `scripts/build_native_from_source.sh`。编译产物与预编译二进制不保证同SHA，默认评估器拒绝不同SHA，因此仅重编译并不等于已通过本冻结复现。
