# CCSP353 控制字段审计（2026-10-26）

本表区分已有原始输出、此次补齐的派生输出和真实闭环所需的外部输入。视觉观测均不读取 CARLA actor 位置或速度。`hover_live.py` 现在在原有 `observations.jsonl` 和 `VISUAL_SPEED.csv` 之外写出 `control_fields.jsonl`。

| 字段 | 原有输出及证据 | 当前控制字段 | 有效性/限制 |
| --- | --- | --- | --- |
| 位置 | `hover_speed.py` 每轨迹 `world_xy_m` | 原样复用 | 仅检测到的轨迹；采样时间见记录 |
| 车道 | 原视觉轨迹没有；`junction353.json` 有车道参考点与方向 | `lane_key=(road,section,lane,movement)`，由视觉坐标投影到 OpenDRIVE 核验的进口车道 | `lane_valid`；交叠或区域外为 `null` |
| 沿车道距停止线 | 原视觉轨迹没有；通信演示中的距离来自 actor，不可用于策略 | `distance_to_stop_m`，沿进口车道方向量到 `junction353.json` 中的参考停止线 | `distance_valid`；中心点约定，车头停止距离再减估计半车长；转弯后不使用进口距离 |
| 区域内当前车辆数 | 已有 `ImageCounter` 为过线事件，不能代表当前数 | 每条车道固定 45 m 观测区的 `vehicle_count` | `count_valid` 与 `coverage_valid`；区不完整可见时输出 `null`，不把空画面当零车 |
| 车辆类型及身份关联 | 视觉 track ID 有；在线 CAV/HDV 与逻辑 ID 的可靠对应未见 | 显式 `logical_vehicle_id`, `vehicle_type`, `association_valid`, `association_method`, `association_confidence` 输入接口 | 未验证一律 `UNKNOWN`；只有已关联 CAV 可占控制槽；回放不能凭 actor 真值冒充在线关联 |
| 前车关系 | 原视觉输出没有 | 同一完整可见进口车道按距离排序的 `leader_track_id`, `leader_exists` | `leader_relation_valid`；无前车与覆盖不全分别编码；连接路段关系未接入 |
| 净间距 | 原视觉输出没有 | 同车道中心距离差减车长估计 `4.7 m` | `net_gap_valid`；重叠、覆盖不全或转弯后无效；车长是固定估计，不是 HDV 真值 |
| 速度 | `hover_speed.py` 的 `speed_m_s`、`velocity_xy_m_s` 与 `status` | 复用并加 `speed_valid`；沿车道投影另给 `longitudinal_speed_m_s` | 暖机、跳变、不可靠或整个测量失效时为 `null`；纵向速度另有 `longitudinal_speed_valid` |
| HDV 加速度 | 原卡尔曼 `acceleration_std_m_s2` 是噪声参数，不是输出 | 相隔约 0.2–0.5 s 的同轨迹有效视觉纵向速度差分 | `acceleration_valid`，超过 8 m/s² 或车道改变无效；尚未独立验收误差，PPO 训练前应固定观测版本 |
| 区域排队数 | 原视觉输出没有 | 区内低于 1 m/s 的轨迹数 `queue_count` | `queue_valid` 要求完整覆盖及所有区内速度有效 |

控制范围暂设每道 `L_obs=45 m`、`L_control=40 m`、`L_lock=8 m`。16 条进口车道和 OpenDRIVE section 由 `map_adapter.py` 加载并验证；目前 section 为 road 3/23/26 的 0，以及 road 20 的 1。具体停止线、各连接路线和相位安全仍须在实时 CARLA 中验证，45 m 也未证明足以满足所有制动与队列条件。

已实现无学习控制逻辑：每车道最近合格 CAV 占槽并持续控制；车头越线且外部确认进入连接路段后释放；车道/身份/观测失效时释放；新车使用新会话 ID。`driver.py` 输出固定信号下的 IDM 加速度目标，红/黄灯作为停止线约束。它还没有 CARLA 转向、油门/刹车执行器或统一 tick 主循环，因此**不能把单元测试或记录回放称作实体车辆闭环验收**。

对已验收的 seed562、300 秒移动视觉记录执行 `python -m cotv.replay_audit`：3000 帧，48,000 个可能的车道帧中 45,078 个完整可见；142,019 条轨迹行中 122,991 条匹配进口车道，141,081 条速度有效，60,911 条纵向加速度有效，75,522 条净间距有效。这些是字段覆盖统计，非准确率、独立 HDV 加速度验收或 CAV 控制结果。该记录不含在线身份关联，故没有合法 CAV 控制资格。

真实闭环前仍需接入：经验证的 CAV 广播 ID↔视觉 track 关联、连接路段过线确认、固定信号状态读取、固定需求及统一 CARLA 驾驶执行器。当前机器未见运行中的 CARLA/AirSim 服务，本轮未做实体闭环与 PPO 训练。
