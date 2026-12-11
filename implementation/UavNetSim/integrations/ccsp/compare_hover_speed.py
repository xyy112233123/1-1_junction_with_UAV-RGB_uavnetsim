"""Compare causal speed estimators on exactly the same saved boxes and IDs."""
import argparse
import csv
import hashlib
import html
import json
from pathlib import Path
import sys
import time

import numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'artifacts/vision-deps'))
from hover_speed import RoadProjector, make_speed_estimator, speed_config
from evaluate_hover_speed import evaluate, write_report, error_stats


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_samples(path):
    rows={}
    for r in csv.DictReader(path.open()):
        if r['status']=='valid':
            rows[int(r['frame']),int(r['actor_id'])]={**r,**{k:float(r[k]) for k in
                ('sim_time_s','speed_m_s','truth_current_m_s','error_current_m_s')}}
    return rows


def compare(capture, source, output, position_std=.2, acceleration_std=4.):
    output.mkdir(parents=True,exist_ok=False)
    manifest=json.loads((capture/'capture.json').read_text())
    frames={f['frame']:f for f in map(json.loads,(capture/'frames.jsonl').read_text().splitlines())}
    records=list(map(json.loads,(source/'observations.jsonl').read_text().splitlines()))
    prior=json.loads((source/'request.json').read_text())
    config=dict(position_std_m=position_std,acceleration_std_m_s2=acceleration_std)
    estimators={m:make_speed_estimator(m,window_s=prior['window_s'],**config) for m in ('regression','kalman')}
    observations={m:[] for m in estimators}; timings={m:[] for m in estimators}
    # Strip previous speed fields. No detector/tracker runs and no truth is read here.
    for record in records:
        frame=frames[record['frame']]
        projector=RoadProjector(manifest['width'],manifest['height'],manifest['fov_deg'],frame['camera_to_world'],manifest['road_plane'])
        tracks=[{k:v for k,v in t.items() if k in
            ('bbox','track_id','raw_track_id','confidence','class_id','identity_recovered')} for t in record['tracks']]
        for mode,estimator in estimators.items():
            start=time.perf_counter()
            rows=estimator.update(record['sim_time_s'],tracks,projector)
            timings[mode].append((time.perf_counter()-start)*1000)
            observations[mode].append({**record,'tracks':rows})
    results={}
    for mode in estimators:
        directory=output/mode;directory.mkdir()
        request={**prior,**config,'speed_estimator':mode,'mode':'fixed_tracks_speed_comparison',
                 'source_observations':str((source/'observations.jsonl').resolve()),
                 'source_observations_sha256':sha(source/'observations.jsonl'),
                 'speed_source_sha256':sha(Path(__file__).with_name('hover_speed.py')),
                 'comparison_source_sha256':sha(Path(__file__)),
                 'timing_scope':'CPU estimator update only; excludes projection setup, YOLO, rendering, disk and simulator'}
        (directory/'request.json').write_text(json.dumps(request,indent=2))
        with (directory/'observations.jsonl').open('w') as f:
            for r in observations[mode]:f.write(json.dumps(r,allow_nan=False)+'\n')
        results[mode]=evaluate(capture,directory,observations[mode])
        write_report(capture,directory,results[mode])
    # Motion subsets use truth ONLY after both causal inference passes finish.
    truth=list(map(json.loads,(capture/'truth.jsonl').read_text().splitlines()))
    categories={};last={}
    for frame in truth:
        for v in frame['vehicles']:
            key=(frame['frame'],v['actor_id']); tags=[]
            speed=v['speed_m_s'];velocity=np.asarray(v['velocity_xy_m_s'])
            if speed>=1:tags.append('moving')
            if speed<.2:tags.append('stopped')
            old=last.get(v['actor_id'])
            if old:
                dt=frame['sim_time_s']-old[0]
                if 0<dt<=.25:
                    acceleration=(speed-old[1])/dt
                    if acceleration>1:tags.append('accelerating')
                    if acceleration < -1:tags.append('braking')
                    if speed>=1 and old[1]>=1:
                        angle=np.arctan2(old[2][0]*velocity[1]-old[2][1]*velocity[0],old[2]@velocity)
                        if abs(angle)/dt>np.deg2rad(10):tags.append('turning')
            categories[key]=tags
            last[v['actor_id']]=(frame['sim_time_s'],speed,velocity)
    samples={m:load_samples(output/m/'SPEED_SAMPLES.csv') for m in estimators}
    common=sorted(samples['regression'].keys() & samples['kalman'].keys())
    summary={'capture':str(capture),'source':str(source),'config':config,'paired_valid_samples':len(common),
             'scope':'Fixed boxes/IDs, source timestamps, no truth in estimators. Historical validation, not new online FPS.',
             'subset_definitions':{'moving':'truth speed >=1 m/s','stopped':'truth speed <0.2 m/s',
                'accelerating':'truth speed derivative >1 m/s^2','braking':'< -1 m/s^2',
                'turning':'both truth speeds >=1 m/s and heading rate >10 deg/s; dt <=0.25 s'},'methods':{}}
    for mode in estimators:
        paired={}
        for subset in ('all','moving','stopped','accelerating','braking','turning'):
            subset_rows=[samples[mode][key] for key in common if subset=='all' or subset in categories.get(key,[])]
            paired[subset]=error_stats(subset_rows,'error_current_m_s')
        differences=[];previous={}
        for key in common:
            row=samples[mode][key];actor=key[1]
            if 'stopped' not in categories.get(key,[]):previous.pop(actor,None);continue
            old=previous.get(actor)
            if old and 0<row['sim_time_s']-old['sim_time_s']<=.15:
                differences.append(row['speed_m_s']-old['speed_m_s'])
            previous[actor]=row
        summary['methods'][mode]={'overall':results[mode]['overall'],'paired_current':paired,
            'stopped_adjacent_speed_delta_rms_m_s':float(np.sqrt(np.mean(np.square(differences)))) if differences else None,
            'stopped_adjacent_pairs':len(differences),
            'estimator_update_ms':{'mean':float(np.mean(timings[mode])),'p95':float(np.percentile(timings[mode],95))}}
    (output/'COMPARISON.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False))
    lines=['# 同轨迹测速对照','',f'采集：{capture}',f'固定轨迹：{source}',
           f'共同有效测速样本：{len(common)}；参数：{config}','',
           '| 共同样本分组 | 样本数 | 拟合 MAE m/s | 卡尔曼 MAE m/s |','| --- | ---: | ---: | ---: |']
    for subset in ('all','moving','stopped','accelerating','braking','turning'):
        a=summary['methods']['regression']['paired_current'][subset];b=summary['methods']['kalman']['paired_current'][subset]
        lines.append(f"| {subset} | {a['samples']} | {a['mae_m_s']} | {b['mae_m_s']} |")
    lines+=['','完整样本覆盖率、P95、停车抖动、仅测速器 CPU 耗时见 COMPARISON.json。',
            '不将滤波预测当作检测；漏检无输出，间隔超过 0.25 秒重新暖机。卡尔曼不计算窗口真值误差。',
            '比较使用两方法都有效的同帧同车样本；同时保留各方法全部有效样本指标，防止掩盖拒绝样本。',
            '本报告未运行仿真，不代表实际在线 FPS，也没有独立重复运行的统计置信区间。']
    (output/'COMPARISON.md').write_text('\n'.join(lines)+'\n')
    page='<html lang="zh-CN"><meta charset="utf-8"><title>测速对照</title><style>body{font:16px system-ui;margin:30px}pre{white-space:pre-wrap}</style><pre>'+html.escape('\n'.join(lines))+'</pre>'
    page+='<p><a href="regression/REPORT.html">拟合报告</a> · <a href="kalman/REPORT.html">卡尔曼报告</a> · <a href="COMPARISON.json">完整对照指标</a></p></html>'
    (output/'COMPARISON.html').write_text(page)
    print(json.dumps({m:summary['methods'][m]['paired_current'] for m in estimators},indent=2))
    return summary


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('capture','source','output'):p.add_argument('--'+name,type=Path,required=True)
    p.set_defaults(speed_estimator='kalman')  # Always compare both methods.
    p.add_argument('--kalman-position-std',type=float,default=.2)
    p.add_argument('--kalman-acceleration-std',type=float,default=4.)
    args=p.parse_args()
    try:speed_config(args)
    except ValueError as exc:p.error(str(exc))
    compare(args.capture,args.source,args.output,args.kalman_position_std,args.kalman_acceleration_std)
