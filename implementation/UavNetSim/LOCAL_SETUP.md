# Ubuntu 24.04 本机部署与 Git 使用

部署日期：2026-10-11。上游基线：`c2703f2`（完整 SHA 可用 `git rev-parse upstream-baseline-20261011` 查看）。

## 工作区与环境

- 独立工作区：`/ssd/xyy/for_uavnetsim`
- Git 仓库：`/ssd/xyy/for_uavnetsim/UavNetSim`
- Python 环境：`/ssd/xyy/for_uavnetsim/.venv`，Python 3.12.3
- IDE 配置：打开仓库内的 `UavNetSim.code-workspace`；已指定上述解释器。
- Ubuntu 24.04.4 / i9-14900K / 约 64GB 内存 / RTX 4090 24GB / NVIDIA 驱动 595.84。
- Node.js 24.19.0、npm 11.17.0。前端实际使用 Vite 7，Node 版本需符合其要求（20.19+ 或 22.12+ 的受支持版本），不要仅按上游 README 的 Node 18 安装。
- 核心版本：UavNetSim 2.0.0、Sionna RT 2.0.1、Mitsuba 3.8.0、Dr.Jit 1.3.1。

虚拟环境放在源码仓库旁边，源码可以独立管理；环境重建使用 `requirements-ubuntu24.lock`。现有 `for_carla` 与 `carlaAir` 环境不参与本项目运行。

## 日常启动与停止

```bash
cd /ssd/xyy/for_uavnetsim/UavNetSim
./scripts/local.sh start
./scripts/local.sh status
```

浏览器打开 <http://127.0.0.1:8000>。服务只监听本机。已运行时无需再次 start。

```bash
./scripts/local.sh logs
./scripts/local.sh stop
```

`start` 创建名为 `uavnetsim-local.service` 的用户级临时 systemd 服务，关闭启动终端后可以继续运行；没有设置开机自启，重启机器或用户会话结束后可能需要再次 start。若当前终端没有用户 systemd 会话，使用前台模式：

```bash
./scripts/local.sh serve
```

前台模式按 Ctrl+C 停止。默认端口 8000，可用 `./scripts/local.sh start --port 8001` 或 `./scripts/local.sh serve --port 8001` 改端口。切换前先停止已有服务。

网页可选择场景和仿真参数后启动。首次建议 4 个节点、5 秒、online 信道模式、10000 条采样射线/源，确认运行后逐步增加规模。此建议用于检查功能，不构成信道精度或实时性能保证。

## 场景与命令行

默认场景为上游 `scenarios/default_scene.json`，名称 Riverside Research District。编译输出在 `artifacts/scene/`。

```bash
# 重新生成默认场景：会覆盖当前 artifacts/scene，先停止正在运行的仿真实验。
./scripts/local.sh compile

# 直接运行命令行实验：与网页仿真分别安排，避免抢占 GPU。
./scripts/local.sh run --nodes 4 --duration 5 --samples 10000

# 上游测试
./scripts/local.sh test -q
```

启动时若没有编译场景，脚本会自动编译默认场景；已有场景会保留。`compile` 显式使用 `--no-osm2world`，使用内置几何外观和 Sionna 场景。OSM2World 精细建筑外观、DRL 训练依赖均未安装或验收；它们不影响本次核心部署。CCSP 双节点消息桥接已增加独立入口，见 [CCSP 联合仿真教程](integrations/ccsp/README.md)；真实 CCSP 无线几何导入和原协同控制循环接入仍待完成。

## 重建环境

本机已部署完成，无需重复安装。以后在 Ubuntu 24.04 x86_64 / Python 3.12 下重建：

```bash
cd /ssd/xyy/for_uavnetsim/UavNetSim
./scripts/setup_ubuntu.sh
```

该脚本创建/复用仓库旁的 `.venv`，安装已记录版本、可编辑项目包，执行 `npm ci`、前端构建并重新编译默认场景。运行前停止仿真并保留需要的自定义场景文件。系统需要 Python 3.12 的 venv 支持、合适的 Node.js/npm 与可用 NVIDIA 驱动。

可用 `PYTHON_BOOTSTRAP=/path/to/python3.12` 和 `UAVNETSIM_VENV=/path/to/venv` 覆盖安装路径；运行时对应设置 `UAVNETSIM_PYTHON=/path/to/venv/bin/python`。

## Git 管理

- 部署基线分支：`local/ubuntu24-deploy`；CCSP 接入开发分支：`feature/ccsp-bridge`。
- `master`：保留克隆时的上游分支。
- `upstream`：`https://github.com/Zihao-Felix-Zhou/UavNetSim.git`，原作者仓库。
- 基线标签：`upstream-baseline-20261011`。
- 尚未设置自己的远程仓库 `origin`，没有上传任何代码。
- 已设置仓库级 `user.useConfigOnly=true`，提交时必须有明确的姓名和邮箱。
- 已将上游误跟踪的 12 个 Python 字节码缓存从索引移除，磁盘缓存保留并被忽略。环境、node_modules、前端构建产物、场景、运行日志和 Python 安装元数据均不进入提交。

部署基线已提交为 `a172706`（由用户完成）。后续日常改动：

```bash
git status
git diff
git add 具体文件路径
git commit -m "说明本次修改"
git log --oneline -8
```

CCSP 接入分支已创建；以后可用下面命令切换：

```bash
git switch feature/ccsp-bridge
```

查看上游更新（只获取并比较）：

```bash
git fetch upstream
git log --oneline HEAD..upstream/master
git diff HEAD...upstream/master
```

需要把代码备份到自己的 GitHub 时，先创建自己的 Fork 或仓库，再设置 `origin`；不要把原作者仓库当作自己的推送目标：

```bash
git remote add origin https://github.com/YOUR_ACCOUNT/UavNetSim.git
git push -u origin local/ubuntu24-deploy
```

## 验收记录

- Sionna RT 可加载，Mitsuba 选择 `cuda_ad_mono_polarized`，GPU 数组计算成功。
- `pip check`：无依赖冲突。
- 上游测试：28 passed。
- 前端：`npm ci` 和 `npm run build` 成功。
- 默认场景：编译得到 scene.xml、场景 JSON 和相关网格。
- 网页首页、引用的 JS/CSS 资源、场景 API、状态 API 均成功返回；WebSocket 握手成功。
- 通过网页 API 完成 4 节点、5 仿真秒、online 信道、10000 samples/source、最大反射深度 2 的实验。
- 实验生成 96 个数据包、送达 63 个，记录 222 次 channel_snapshot；状态 completed，error 为 null。约 12.12 秒墙钟时间，包含本次初始化成本；这是功能验收，非性能基准。
- 没有可连接的自动化浏览器，未进行可视界面验收；HTTP/API 验收不能替代浏览器中的 3D 画面检查。

详细原始记录位于 `artifacts/local/`（本地保留，Git 忽略）：

- `smoke_request.json`：实验参数。
- `smoke_state.json`：最终状态和指标。
- `smoke_events.json`：完整事件。
- `deployment_verification.json`：部署验收汇总。

独立部署已完成。后续 CCSP 接入已支持地图网格导出、外部同步时钟、动态多车节点和原协同业务无线投递，操作见 [CCSP 联合仿真教程](integrations/ccsp/README.md)。原始部署记录保留如上；接入阶段验收见 [验收记录](integrations/ccsp/ACCEPTANCE.md)。
