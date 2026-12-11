"""Audit an actual live hover capture; never infer simulator timing from replay."""
import argparse
import csv
import json
from pathlib import Path
from collections import Counter, defaultdict
import numpy as np
import cv2
from hover_speed import RoadProjector


def records(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def audit(capture, analysis='vision'):
    vision=capture/analysis
    manifest=json.loads((capture/'capture.json').read_text())
    request=json.loads((vision/'request.json').read_text())
    performance=json.loads((vision/'PERFORMANCE.json').read_text())
    metrics=json.loads((vision/'metrics.json').read_text())
    frames=records(capture/'frames.jsonl');truth=records(capture/'truth.jsonl')
    observations=records(vision/'observations.jsonl')
    traffic=list(csv.DictReader((capture/'TRAFFIC.csv').open()))
    timings=list(csv.DictReader((vision/'TIMING.csv').open()))
    samples=list(csv.DictReader((vision/'SPEED_SAMPLES.csv').open()))
    streams={'frames':frames,'truth':truth,'observations':observations,'traffic':traffic,'timings':timings}
    ids={name:[int(r['frame']) for r in rows] for name,rows in streams.items()}
    aligned=all(v==ids['frames'] for v in ids.values())
    time_aligned=aligned and all(abs(a['sim_time_s']-b['sim_time_s'])<1e-6 and
        abs(a['sim_time_s']-c['sim_time_s'])<1e-6 for a,b,c in zip(frames,truth,observations))
    time_aligned = time_aligned and all(abs(float(f['elapsed_s'])-float(r['elapsed_s']))<1e-6
        for rows in (traffic,timings) for f,r in zip(frames,rows))
    dt=np.diff([f['sim_time_s'] for f in frames])
    population=np.array([int(r['actual_active']) for r in traffic])
    target=manifest['cars_requested'];full=np.flatnonzero(population==target)
    first_full=int(full[0]) if len(full) else None
    signals=defaultdict(list)
    for frame in truth:
        for signal in frame.get('signals',[]):
            values=signals[signal['opendrive_id']]
            if not values or values[-1]['state']!=signal['state']:
                values.append({'frame':frame['frame'],'state':signal['state']})
    cycles={}
    for name,values in signals.items():
        states=[v['state'].split('.')[-1] for v in values]
        # A cycle must traverse all three colours and return to the starting colour.
        count=sum(len(set(states[i:i+3]))==3 and set(states[i:i+3])=={'Red','Yellow','Green'}
                  and states[i]==states[i+3] for i in range(max(0,len(states)-3)))
        cycles[name]={'states_seen':sorted(set(states)),'transitions':len(states)-1,
                      'complete_cycle_observed':count>0,'changes':values}
    # Same geometric visibility definition as evaluate_hover_speed; not occlusion-aware recall.
    matched={(int(r['frame']),int(r['actor_id'])):r for r in samples}
    visible_by_actor=defaultdict(list)
    for f,t in zip(frames,truth):
        p=RoadProjector(manifest['width'],manifest['height'],manifest['fov_deg'],f['camera_to_world'],manifest['road_plane'])
        for v in t['vehicles']:
            uv=[p.world_to_pixel(x) for x in v['bbox_world']]
            if any(x is None for x in uv):continue
            x1,y1=np.min(uv,axis=0);x2,y2=np.max(uv,axis=0)
            if x1<2 or y1<2 or x2>manifest['width']-2 or y2>manifest['height']-2 or (x2-x1)*(y2-y1)<16:continue
            visible_by_actor[v['actor_id']].append((f,matched.get((f['frame'],v['actor_id']))))
    gaps=[]
    for actor,sequence in visible_by_actor.items():
        before=None;missing=[];previous=None
        for f,row in sequence:
            if previous is not None and f['sim_time_s']-previous>.15:
                before=None;missing=[]
            previous=f['sim_time_s']
            if row is None:
                if before is not None:missing.append(f)
            else:
                if before is not None and missing:
                    gaps.append({'actor_id':actor,'first_missing_frame':missing[0]['frame'],
                        'recovered_frame':f['frame'],'missing_samples':len(missing),
                        'missing_duration_s':len(missing)/manifest['capture_hz'],
                        'same_id':before['track_id']==row['track_id'],
                        'old_id':int(before['track_id']),'new_id':int(row['track_id'])})
                before=row;missing=[]
    expected=round(manifest['seconds_requested']*manifest['capture_hz'])
    accounted = all(int(r['spawned'])-int(r['despawned']) == int(r['actual_active']) for r in traffic)
    departures = [e for e in manifest['traffic']['events'] if e['type']=='despawn']
    departure_ids = [e['actor_id'] for e in departures]
    ledger = manifest['traffic']
    final_balanced = ledger['spawned']-ledger['despawned'] == int(traffic[-1]['actual_active'])
    video=cv2.VideoCapture(str(vision/'annotated.mp4'))
    recorded_video_frames=int(video.get(cv2.CAP_PROP_FRAME_COUNT)) if video.isOpened() else 0
    video.release()
    saved_images=all((capture/f['image']).is_file() and (capture/f['image']).stat().st_size>0 for f in frames)
    gates={'saved_rgb_frames_complete':saved_images,
        'recorded_video_frames_complete':recorded_video_frames==expected,
        'traffic_accounted_each_frame':accounted,
        'traffic_final_balanced':final_balanced,
        'departures_logged_exactly_once':len(departure_ids)==len(set(departure_ids))==ledger['despawned'],
        'actual_output_at_least_10fps':performance['actual_output_fps']>=10,
        'actual_live_kalman':request['mode']=='live' and request['speed_estimator']=='kalman',
        'capture_complete_without_errors':manifest['status']=='complete' and not manifest['errors'],
        'requested_300_seconds':manifest['seconds_requested']==300,
        'expected_frame_count':all(len(v)==expected for v in streams.values()) and performance['processed_frames']==expected and manifest['captured_frames']==expected,
        'streams_frame_and_time_aligned':time_aligned,
        'source_sampling_10hz':len(dt)>0 and bool(np.allclose(dt,1/manifest['capture_hz'],atol=1e-5,rtol=0)),
        'target_50_reached_without_exceeding':target==50 and len(full)>0 and int(population.max())==50,
        'all_logged_signals_complete_cycle':bool(cycles) and all(v['complete_cycle_observed'] for v in cycles.values()),
        'cleanup_restored':manifest['cleanup']['remaining_vehicles']==0 and manifest['cleanup']['world_settings_restored'],
        **metrics['quality_gates']}
    result={'capture':str(capture.resolve()),'scope':'One real live simulator run; finite same-map validation, not generalization or repeated-run confidence.',
        'gates':{k:bool(v) for k,v in gates.items()},'passed':all(gates.values()),
        'realtime_10fps_met':performance['actual_output_fps']>=10,
        'realtime_scope':'10 Hz source sampling and >=10 FPS wall throughput are separate gates; actual output includes recording drain.',
        'capture_seconds':manifest['seconds_requested'],'frames':len(frames),
        'traffic':{'target':target,'peak':int(population.max()),'first_target_elapsed_s':float(traffic[first_full]['elapsed_s']) if first_full is not None else None,
            'mean_active_after_first_target':float(population[first_full:].mean()) if first_full is not None else None,
            'fraction_at_target_after_first_target':float(np.mean(population[first_full:]==target)) if first_full is not None else None,
            'spawned':manifest['traffic']['spawned'],'despawned':manifest['traffic']['despawned'],
            'explicit_departures':ledger.get('explicit_departures'),
            'externally_removed':ledger.get('externally_removed'),
            'final_active':int(traffic[-1]['actual_active']),
            'accounting_balanced':accounted and final_balanced},
        'performance':performance,'accuracy':metrics['overall'],
        'visual_status_counts':dict(Counter(t['status'] for o in observations for t in o['tracks'])),
        'recovered_visible_gaps':{'count':len(gaps),'same_id':sum(g['same_id'] for g in gaps),
            'changed_id':sum(not g['same_id'] for g in gaps),'max_missing_s':max((g['missing_duration_s'] for g in gaps),default=0),'events':gaps},
        'signal_cycles':cycles,'cleanup':manifest['cleanup']}
    if first_full is not None:
        subset=timings[first_full:];wall=sum(float(r['output_interval_ms']) for r in subset)/1000
        result['performance_after_first_target']={'frames':len(subset),'wall_s':wall,'output_fps':len(subset)/wall,
            'callback_to_publish_p95_ms':float(np.percentile([float(r['callback_to_publish_ms']) for r in subset],95))}
    result['gates']['sustained_output_after_first_50_at_least_10fps'] = (
        result.get('performance_after_first_target',{}).get('output_fps',0) >= 10)
    result['passed'] = all(result['gates'].values())
    (vision/'ONLINE_ACCEPTANCE.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    a=metrics['overall']; perf=performance; t=result['traffic']; gap=result['recovered_visible_gaps']
    lines=['# 50 车 × 300 秒卡尔曼在线验收','',
        f"验收门槛：{'通过' if result['passed'] else '未全部通过，见下方门槛'}。实际墙钟 10 FPS：{'达到' if result['realtime_10fps_met'] else '未达到'}。",'',
        f"采集目录：`{capture.resolve()}`",'',
        '| 指标 | 实测 |','| --- | ---: |',
        f"| 采集帧数 | {len(frames)} |",
        f"| 在线处理墙钟时间（不含模型预热、起飞、返航） | {perf['active_wall_s']:.2f} s |",
        f"| 实际输出 | {perf['actual_output_fps']:.2f} FPS |",
        f"| 仿真 / 真实时间 | {perf['simulation_realtime_factor']:.3f}× |",
        f"| 推理、跟踪及测速 P50 / P95 | {perf['inference_tracking_ms']['p50']:.2f} / {perf['inference_tracking_ms']['p95']:.2f} ms |",
        f"| 回调至发布 P50 / P95 | {perf['callback_to_publish_ms']['p50']:.2f} / {perf['callback_to_publish_ms']['p95']:.2f} ms |",
        f"| 含采样周期物理 tick 与渲染等待 P95 | {perf['tick_to_publish_ms']['p95']:.2f} ms |",
        f"| 当前速度 MAE / P95 | {a['current']['mae_m_s']:.4f} / {a['current']['p95_abs_m_s']:.4f} m/s |",
        f"| 行驶速度 MAE | {a['moving_current']['mae_m_s']:.4f} m/s |",
        f"| 停车速度 MAE | {a['stopped_current']['mae_m_s']:.4f} m/s |",
        f"| 跟踪 / 有效测速覆盖 | {a['tracking_coverage']:.3%} / {a['speed_coverage']:.3%} |",
        f"| 视觉 ID 跨车辆切换 / 车辆轨迹碎片 | {a['track_to_actor_switches']} / {a['vehicle_track_fragmentations']} |",
        f"| 峰值在场车辆 / 首次达到目标的仿真时间 | {t['peak']} / {t['first_target_elapsed_s']} s |",
        f"| 达到目标后平均在场车辆 | {t['mean_active_after_first_target']:.3f} |",
        f"| 达到目标后在场 50 辆的采样占比 | {t['fraction_at_target_after_first_target']:.3%} |",
        f"| 累计生成 / 离场车辆 | {t['spawned']} / {t['despawned']} |",
        f"| 主动离场 / 外部移除 / 最终在场 | {t['explicit_departures']} / {t['externally_removed']} / {t['final_active']} |",
        f"| 逐帧车辆账目守恒 | {t['accounting_balanced']} |",
        f"| 可见区域内漏检后恢复事件 / 保持 ID / 更换 ID | {gap['count']} / {gap['same_id']} / {gap['changed_id']} |",
        f"| 恢复事件中最长连续缺失 | {gap['max_missing_s']:.2f} s |",'',
        '## 验收门槛','',
        *[f"- {'PASS' if v else 'FAIL'} `{k}`" for k,v in result['gates'].items()], '',
        '## 解释与边界','',
        '- 使用在线结果直接评估，真值仅参与事后统计；预览显示视觉 ID。信号灯状态只记录到真值日志。',
        '- 车辆从空场逐步加入，50 是同时在场目标，不是从第 0 秒起全程 50 辆；离场后按现有策略补充。',
        '- 精度门槛沿用现有评估器（总体 MAE ≤1 m/s、P95 ≤2.5 m/s、跟踪覆盖 ≥80%、无跨车切换/碎片等），不以仿真采样率代替真实帧率。',
        '- FPS 包含在线循环中的等待、处理和写盘；发布延迟不包含浏览器网络/绘制及滤波运动响应滞后。',
        '- 共享 GPU 下的一次运行，未提供重复运行置信区间。覆盖率采用完整入画的几何框，不等于遮挡标注后的检测召回率。',
        '- 漏检恢复事件仅统计持续几何可见、且缺失前后都匹配到车辆的片段；不包含首次出现及最终消失。', '',
        '## 文件','',
        '- [检测录像和逐车评估](REPORT.html)',
        '- [完整在线验收数据](ONLINE_ACCEPTANCE.json)',
        '- [逐帧性能](TIMING.csv)',
        '- [性能汇总](PERFORMANCE.json)',
        '- [运行环境](../RUN_CONTEXT.json)']
    (vision/'ONLINE_ACCEPTANCE.md').write_text('\n'.join(lines)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ('signal_cycles','recovered_visible_gaps')},ensure_ascii=False,indent=2))
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--capture',type=Path,required=True);p.add_argument('--analysis',default='vision')
    args=p.parse_args();audit(args.capture,args.analysis)
