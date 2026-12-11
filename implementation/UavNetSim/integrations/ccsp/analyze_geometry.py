#!/usr/bin/env python3
"""Classify recorded direct links using the exact exported radio scene meshes.

Run with the UavNetSim .venv interpreter. Straight-segment obstruction is a
geometric diagnostic; it is not equivalent to absence of reflected RF paths.
"""
import argparse
import bisect
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path
import numpy as np
from sionna.rt import load_scene
import mitsuba as mi


def analyze(root, scene_path):
    scene=load_scene(str(scene_path));reports=[];detail=[]
    scene_hash=hashlib.sha256(scene_path.with_name('ccsp_manifest.json').read_bytes()).hexdigest()
    for path in sorted(root.rglob('result.json')):
        case=path.parent
        if not (case/'communication.jsonl').exists():continue
        result=json.loads(path.read_text())
        if result['scene_manifest_sha256']!=scene_hash:raise ValueError(f'Case scene does not match geometry: {case}')
        frames=[json.loads(s) for s in (case/'frames.jsonl').read_text().splitlines()]
        times=[f['world_s'] for f in frames];origin=times[0]-frames[0]['elapsed_s']
        events=[json.loads(s) for s in (case/'communication.jsonl').read_text().splitlines()]
        messages=[e['message'] for e in events if e['event']=='sent' and e['message']['type']=='vehicle.state' and e['message']['destination']=='drone_1']
        received={e['message_id'] for e in events if e['event']=='app_vehicle_state_received'}
        acked={e['ack_for'] for e in events if e['event']=='app_vehicle_state_ack_received'}
        pairs=[]
        for m in messages:
            points=frames[max(0,bisect.bisect_right(times,m['send_sim_time_s']+.001)-1)]['radio_positions']
            pairs.append((points[m['source']],points['drone_1']))
        a=np.array([p[0] for p in pairs]);b=np.array([p[1] for p in pairs]);d=np.linalg.norm(b-a,axis=1);unit=(b-a)/d[:,None]
        ray=mi.Ray3f(mi.Point3f((a+.01*unit).T),mi.Vector3f(unit.T));ray.maxt=mi.Float(d-.02)
        blocked=np.array(scene.mi_scene.ray_test(ray),dtype=bool)
        groups={};outage=result.get('scenario',{}).get('outage')
        for m,distance,obstructed in zip(messages,d,blocked):
            elapsed=m['send_sim_time_s']-origin
            phase='outage_or_transition' if outage and outage[0]-.1<=elapsed<=outage[1]+2 else 'normal_power'
            band='<75m' if distance<75 else ('75-125m' if distance<125 else '>=125m')
            visibility='blocked' if obstructed else 'LOS'
            key=(visibility,band,phase)
            r=groups.setdefault(key,Counter());r['sent']+=1;r['received']+=m['message_id'] in received;r['ack']+=m['message_id'] in acked
            detail.append({'case':str(case.relative_to(root)),'vehicle':m['source'],'message_id':m['message_id'],
                           'sim_s':round(elapsed,3),'distance_m':round(float(distance),3),'visibility':visibility,
                           'phase':phase,'received':int(m['message_id'] in received),'ack':int(m['message_id'] in acked)})
        reports.append({'case':str(case.relative_to(root)),'sent':len(messages),'blocked':int(blocked.sum()),
                        'distance_min_m':float(d.min()),'distance_max_m':float(d.max()),
                        'groups':[dict(visibility=k[0],distance_band=k[1],phase=k[2],**v) for k,v in sorted(groups.items())]})
    data={'scene':str(scene_path.resolve()),'scene_manifest_sha256':scene_hash,'method':'Segment intersection with exported Sionna/Mitsuba meshes at state send time; 1 cm endpoint inset; geometry only, not RF path availability.',
          'blocked_total':sum(r['blocked'] for r in reports),'LOS_total':sum(r['sent']-r['blocked'] for r in reports),'cases':reports}
    (root/'GEOMETRY.json').write_text(json.dumps(data,indent=2)+'\n')
    with (root/'LINK_GEOMETRY.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(detail[0]));writer.writeheader();writer.writerows(detail)
    lines=['# 距离与遮挡覆盖','','以发送帧的实际车辆/无人机天线坐标，向同一个无线场景网格发射直线检测射线。`blocked` 表示直线被网格挡住；反射路径仍可能送达，不能把遮挡直接等同于断网。',
           '车辆本身没有加入静态导出网格；此处验证环境网格遮挡，不声称覆盖动态车辆遮挡。', '',
           '| 案例 | 直线 | 距离 | 功率阶段 | 发送 | 收到 | ACK | 送达率 |',
           '| --- | --- | --- | --- | ---: | ---: | ---: | ---: |']
    for case in reports:
        for g in case['groups']:
            lines.append(f"| {case['case']} | {g['visibility']} | {g['distance_band']} | {g['phase']} | {g['sent']} | {g['received']} | {g['ack']} | {100*g['received']/g['sent']:.2f}% |")
    lines+=['',f"总计 LOS {data['LOS_total']} 条，遮挡 {data['blocked_total']} 条。逐消息/逐车辆映射见 LINK_GEOMETRY.csv。",'正常功率结果与断网及恢复边界分别列出；这些分组只描述实测记录，不用于推断遮挡的独立因果效应。']
    (root/'GEOMETRY.md').write_text('\n'.join(lines)+'\n')
    print(json.dumps({k:data[k] for k in ('blocked_total','LOS_total')}))
    return data

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root',type=Path);p.add_argument('--scene',type=Path,required=True);args=p.parse_args();analyze(args.root,args.scene)
