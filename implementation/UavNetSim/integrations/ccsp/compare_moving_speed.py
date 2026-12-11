"""Same detections, IDs, clock and Kalman settings; ablate only camera pose."""
import argparse
import json
from pathlib import Path
import numpy as np
from compare_hover_speed import sha, load_samples
from hover_speed import RoadProjector, make_speed_estimator
from evaluate_hover_speed import evaluate, write_report, error_stats


def compare(capture, source, output):
    output.mkdir(parents=True, exist_ok=False)
    manifest=json.loads((capture/'capture.json').read_text())
    frames={r['frame']:r for r in map(json.loads,(capture/'frames.jsonl').read_text().splitlines())}
    records=list(map(json.loads,(source/'observations.jsonl').read_text().splitlines()))
    prior=json.loads((source/'request.json').read_text())
    if prior.get('speed_estimator') != 'kalman':
        raise ValueError('Pose ablation requires source Kalman observations')
    if len(records)!=len(frames) or any(r['frame'] not in frames for r in records):
        raise ValueError('Capture and observations must have matching complete frames')
    config={k:prior[k] for k in ('window_s','position_std_m','acceleration_std_m_s2')}
    initial=next(iter(frames.values()))['camera_to_world']
    modes=('pose_compensated','fixed_initial_pose')
    estimates={m:make_speed_estimator('kalman',**config) for m in modes}
    outputs={m:[] for m in modes}
    # No truth access before both passes complete.
    for record in records:
        tracks=[{k:v for k,v in t.items() if k in ('bbox','track_id','raw_track_id','confidence','class_id','identity_recovered')} for t in record['tracks']]
        for mode in modes:
            pose=frames[record['frame']]['camera_to_world'] if mode=='pose_compensated' else initial
            projector=RoadProjector(manifest['width'],manifest['height'],manifest['fov_deg'],pose,manifest['road_plane'])
            outputs[mode].append({**record,'tracks':estimates[mode].update(record['sim_time_s'],tracks,projector)})
    differences=[];status_equal=True
    for online,replayed in zip(records,outputs['pose_compensated']):
        status_equal &= len(online['tracks'])==len(replayed['tracks'])
        for a,b in zip(online['tracks'],replayed['tracks']):
            status_equal &= a['status']==b['status'] and a['track_id']==b['track_id']
            status_equal &= (a['speed_m_s'] is None)==(b['speed_m_s'] is None)
            if a['speed_m_s'] is not None and b['speed_m_s'] is not None:
                differences.append(abs(a['speed_m_s']-b['speed_m_s']))
    results={}
    for mode in modes:
        directory=output/mode;directory.mkdir()
        request={**prior,'mode':'fixed_tracks_pose_ablation','pose_compensation':mode,
            'source_observations_sha256':sha(source/'observations.jsonl'),
            'source_frames_sha256':sha(capture/'frames.jsonl'),
            'speed_source_sha256':sha(Path(__file__).with_name('hover_speed.py')),
            'comparison_source_sha256':sha(Path(__file__))}
        (directory/'request.json').write_text(json.dumps(request,indent=2))
        (directory/'observations.jsonl').write_text(''.join(json.dumps(r,allow_nan=False)+'\n' for r in outputs[mode]))
        results[mode]=evaluate(capture,directory,outputs[mode]);write_report(capture,directory,results[mode])
    samples={m:load_samples(output/m/'SPEED_SAMPLES.csv') for m in modes}
    common=sorted(samples[modes[0]].keys() & samples[modes[1]].keys())
    summary={'capture':str(capture.resolve()),'paired_valid_samples':len(common),
        'scope':'Same online detections and identities, same Kalman settings and timestamps; only projection pose changes. Ground truth used only for evaluation. Offline timing is not online FPS.',
        'online_reproduction':{'statuses_equal':bool(status_equal),'max_speed_difference_m_s':max(differences,default=None)},
        'methods':{}}
    for mode in modes:
        paired={}
        for subset in ('all','moving','stopped'):
            rows=[samples[mode][k] for k in common if subset=='all' or (samples[mode][k]['truth_current_m_s']>=1 if subset=='moving' else samples[mode][k]['truth_current_m_s']<.2)]
            paired[subset]=error_stats(rows,'error_current_m_s')
        summary['methods'][mode]={'overall':results[mode]['overall'],'paired_current':paired}
    a=summary['methods'][modes[0]]['paired_current'];b=summary['methods'][modes[1]]['paired_current']
    summary['stopped_mae_reduction_fraction']=1-a['stopped']['mae_m_s']/b['stopped']['mae_m_s'] if b['stopped']['mae_m_s'] else None
    (output/'COMPARISON.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
    lines=['# 移动相机位姿补偿对照','','同一批在线检测框、ID、卡尔曼参数和时间戳，仅改变投影使用的相机位姿。','',
        '| 共同有效样本 | 数量 | 逐帧位姿 MAE m/s | 固定首帧位姿 MAE m/s |','| --- | ---: | ---: | ---: |']
    for group in ('all','moving','stopped'):
        lines.append(f"| {group} | {a[group]['samples']} | {a[group]['mae_m_s']:.4f} | {b[group]['mae_m_s']:.4f} |")
    lines+=['','完整覆盖率与误差分位数见 COMPARISON.json；固定首帧位姿仅为消融实验。',
        '该对照隔离测速投影的影响，不评估取消位姿补偿对跟踪身份关联的影响。模拟器精确位姿不代表真实 GNSS/IMU 的误差水平。',
        '同轨迹离线对照不用于计算在线帧率。']
    (output/'COMPARISON.md').write_text('\n'.join(lines)+'\n')
    import html
    (output/'COMPARISON.html').write_text('<meta charset="utf-8"><title>移动测速对照</title><pre>'+html.escape('\n'.join(lines))+'</pre><a href="pose_compensated/REPORT.html">补偿结果</a> · <a href="fixed_initial_pose/REPORT.html">固定首帧对照</a>')
    print(json.dumps(summary,ensure_ascii=False,indent=2));return summary

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('capture','source','output'):p.add_argument('--'+name,type=Path,required=True)
    a=p.parse_args();compare(a.capture,a.source,a.output)
