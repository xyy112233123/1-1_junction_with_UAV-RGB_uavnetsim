#!/usr/bin/env python3
"""Descriptive paired control evaluation; finite horizon with censored trips."""
import argparse
import json
from pathlib import Path
from audit_benchmark import audit
from replay import dump


def evaluate(directory):
    checks=audit(directory)
    if not checks['paired_comparison_ready']:
        raise ValueError('Case integrity or matched spawn records failed; cannot evaluate benefit')
    results=[json.loads(p.read_text()) for p in sorted(directory.glob('*/result.json'))]
    if not all(r.get('fixed_demand') for r in results):raise ValueError('Requires finite fixed demand')
    paired=[]
    for cars,seed in sorted({(r['cars'],r['seed']) for r in results}):
        group={r['backend']:r for r in results if (r['cars'],r['seed'])==(cars,seed)}
        if set(group)!={'passive','application','uavnetsim','outage'}:raise ValueError('Four control arms required')
        if len({r['traffic']['demand_sha256'] for r in group.values()})!=1:raise ValueError('Demand plans differ')
        baseline=group['passive'];arms={}
        for backend,r in group.items():
            trips=r['traffic']['completed_trips'];spawn=[e for e in r['traffic']['events'] if e['type']=='spawn']
            completed={t['actor_id']:t for t in trips}
            restricted=sum(completed[e['actor_id']]['travel_s'] if e['actor_id'] in completed else r['simulated_s']-e['spawn_sim_time_s'] for e in spawn)/cars
            arms[backend]={'completed':len(trips),'censored':cars-len(trips),'restricted_mean_time_in_system_s':restricted,
                'stopped_vehicle_s':r['stopped_vehicle_s'],'stopped_s_per_entrant':r['stopped_vehicle_s']/cars,
                'stopped_s_reduction_vs_passive':baseline['stopped_vehicle_s']-r['stopped_vehicle_s'],
                'completed_delta_vs_passive':len(trips)-len(baseline['traffic']['completed_trips']),
                'vehicle_speed_applied':r['communication']['vehicle_speed_applied'],
                'signal_timing_applied':r['communication']['signal_timing_applied'],'wall_s':r['compute_wall_s']}
        paired.append({'cars':cars,'seed':seed,'horizon_s':baseline['simulated_s'],'arms':arms})
    result={'paired':paired,'audit_passed':True,
        'scope':'Descriptive finite-horizon vehicle-state control evaluation, no image input. Positive stopped_s_reduction means less stopping; not statistical evidence or an uncensored travel-time estimate.',
        'limitations':['Limited seeds and fixed cohort; no ongoing arrivals','Right-censored trips remain in denominator',
            'Trajectories/messages may differ under closed-loop control; only demand is fixed',
            'Collision safety and perception benefits not evaluated','Radio geometry/materials not calibrated to measurements']}
    dump(directory/'control_evaluation.json',result)
    lines=['# 固定需求闭环控制评估','','配对检查通过；数值为有限观测窗口的描述统计，不表示统计显著收益。停驶减少为正才表示改善。','',
        '| 车辆 | 种子 | 后端 | 完成/总数 | 停驶车辆秒 | 相对被动减少秒 | 截断平均系统时间秒 |',
        '| ---: | ---: | --- | --- | ---: | ---: | ---: |']
    for g in paired:
        for backend,a in g['arms'].items():
            lines.append(f"| {g['cars']} | {g['seed']} | {backend} | {a['completed']}/{g['cars']} | {a['stopped_vehicle_s']:.2f} | {a['stopped_s_reduction_vs_passive']:.2f} | {a['restricted_mean_time_in_system_s']:.2f} |")
    lines+=['','未完成车辆按窗口终点删失；不能把只完成的车辆平均行程时间当作全体收益。车辆状态参与控制，本轮没有无人机图像观测。']
    (directory/'CONTROL_EVALUATION.md').write_text('\n'.join(lines)+'\n')
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);args=p.parse_args()
    print(json.dumps(evaluate(args.directory),ensure_ascii=False,indent=2))
